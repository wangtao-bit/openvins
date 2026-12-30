/*
 * OpenVINS: An Open Platform for Visual-Inertial Research
 * Copyright (C) 2018-2023 Patrick Geneva
 * Copyright (C) 2018-2023 Guoquan Huang
 * Copyright (C) 2018-2023 OpenVINS Contributors
 * Copyright (C) 2018-2019 Kevin Eckenhoff
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * Modified for Xingji VIO, 2026-12-29. See NOTICE.md for provenance.
 */

#include "xingji/support/console_language.hpp"
#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/tracking/optical_flow_tracker.hpp"
#include "xingji/tracking/contrast_controller.hpp"
#include "xingji/tracking/temporal_stereo_merge.hpp"
#include <unordered_set>
#include "xingji/support/single_worker.hpp"
#include <future>
#include <optional>
#include <thread>
#include "xingji/tracking/keypoint_rays.hpp"
#include "xingji/tracking/rotation_patch.hpp"
#include "xingji/tracking/sparse_flow.hpp"
#include "xingji/tracking/gray_pyramid.hpp"
#ifdef XINGJI_REPLAY
#include "xingji/diagnostics/match_probe.hpp"
#endif

#include "xingji/tracking/fast_grid_detector.hpp"
#include "xingji/tracking/cell_detector.hpp"
#include "xingji/camera/camera_model.hpp"
#include "xingji/tracking/track_history.hpp"
#include "xingji/tracking/track_store.hpp"
#include "xingji/support/opencv_lambda_body.hpp"
#include "xingji/diagnostics/logger.hpp"

using namespace xingji::sensing;

namespace {
// One reusable partner for the ordered estimator. No frame queue here: each
// invocation joins both temporal LK jobs before feature IDs or state are updated.
class StereoPartner : public xingji::SingleWorker<void> {
public:
    template <typename Fn> void both(Fn&& run) {
        auto done = submit(std::packaged_task<void()>([&] { run(cv::Range(1, 2)); }));
        try {
            run(cv::Range(0, 1));
        } catch (...) {
            done.wait();
            throw;
        }
        done.get();
    }
};

double epipolar_px(const Eigen::Matrix3d& E, const cv::Matx33d& K, cv::Point2f left, cv::Point2f right) {
    const Eigen::Vector3d line = E * Eigen::Vector3d(left.x, left.y, 1.0);
    const double den = std::hypot(line.x() / K(0, 0), line.y() / K(1, 1));
    if (!(den > 1e-12) || !std::isfinite(den))
        return NAN;
    return std::abs(line.dot(Eigen::Vector3d(right.x, right.y, 1.0))) / den;
}

// Sample inverse depth on the calibrated ray, not horizontal disparity in the raw image.
// The peak is only an LK seed. Require texture and an unambiguous second-best margin.
bool stereo_seed(const Eigen::Matrix3d& R, const Eigen::Vector3d& t, CameraModel& cl, CameraModel& cr,
                 const cv::Mat& left, const cv::Mat& right, cv::Point2f p, cv::Point2f& seed) {
    constexpr int radius = 5, width = 2 * radius + 1, area = width * width;
    auto inside = [](const cv::Mat& im, cv::Point2f pt) {
        return pt.x >= radius && pt.y >= radius && pt.x < im.cols - radius - 1 && pt.y < im.rows - radius - 1;
    };
    if (!inside(left, p))
        return false;
    const cv::Point center(cvRound(p.x), cvRound(p.y));
    int sum = 0, sq = 0;
    for (int y = -radius; y <= radius; ++y) {
        const auto* a = left.ptr<uchar>(center.y + y) + center.x;
        for (int x = -radius; x <= radius; ++x) {
            sum += a[x];
            sq += a[x] * a[x];
        }
    }
    const double var = sq - double(sum) * sum / area;
    if (var < 16 * area)
        return false;
    const auto uv = cl.undistort_cv(p);
    const Eigen::Vector3d ray = R * Eigen::Vector3d(uv.x, uv.y, 1);
    const auto& K = cr.get_K();
    const double scale = t.norm() * std::max(K(0, 0), K(1, 1));
    if (!(scale > 0))
        return false;
    struct Peak {
        cv::Point2f pt;
        double score;
    };
    std::vector<Peak> peaks;
    peaks.reserve(161);
    double best = -1;
    for (int i = 0; i <= 160 && i <= 4 * scale; ++i) {
        const Eigen::Vector3d v = ray + (i / scale) * t;
        if (!(v.z() > 1e-6))
            continue;
        const auto q = cr.distort_cv({float(v.x() / v.z()), float(v.y() / v.z())});
        if (!inside(right, q))
            continue;
        const cv::Point c(cvRound(q.x), cvRound(q.y));
        int s = 0, ss = 0, ab = 0;
        for (int y = -radius; y <= radius; ++y) {
            const auto* a = left.ptr<uchar>(center.y + y) + center.x;
            const auto* b = right.ptr<uchar>(c.y + y) + c.x;
            for (int x = -radius; x <= radius; ++x) {
                s += b[x];
                ss += b[x] * b[x];
                ab += a[x] * b[x];
            }
        }
        const double var_b = ss - double(s) * s / area;
        if (var_b < 16 * area)
            continue;
        const double score = (ab - double(s) * sum / area) / std::sqrt(var * var_b);
        if (score > best) {
            seed = q;
            best = score;
        }
        peaks.push_back({q, score});
    }
    if (best < 0.80)
        return false;
    for (const auto& other : peaks)
        if (other.score > best - 0.05 && cv::norm(other.pt - seed) > 3)
            return false;
    return true;
}

// The ordered pipeline permits filtering only with fixed camera models.
struct StereoDetector {
    int base_features, grid_x, grid_y, base_threshold, min_px_dist, pyr_levels;
    cv::Size win_size;
    std::shared_ptr<CameraModel> left, right;
    Eigen::Matrix3d E = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t = Eigen::Vector3d::Zero();
    bool guided = false;
    void run(const std::vector<cv::Mat>& img0pyr, const std::vector<cv::Mat>& img1pyr, const cv::Mat& mask0,
             const cv::Mat& mask1, std::vector<cv::KeyPoint>& pts0, std::vector<cv::KeyPoint>& pts1,
             std::vector<size_t>& ids0, std::vector<size_t>& ids1, std::atomic<size_t>& id_counter,
             FramePerformance* timing) const;
};

struct ReplenishResult {
    double stamp;
    size_t left, right, first_id, last_id;
    int quota;
    bool profiled, filtered, guided, reduced;
    std::vector<size_t> source_left, source_right, left_ids, right_ids;
    std::vector<cv::KeyPoint> left_pts, right_pts;
    FramePerformance timing;
};
} // namespace

struct OpticalFlowTracker::ReplenishLane {
    std::shared_ptr<ReplenishResult> result;
    std::future<void> done;
    StereoPartner worker; // joins before other members are destroyed; tasks own their data
};

void OpticalFlowTracker::prepare(const ImageBatch& message, PreparedStereoFrame& out, bool parallel_stereo,
                                 ContrastController* equalization) const {
    const size_t count = message.images.size();
    // A reused frame may still hold shallow raw-image headers from a NONE pass.
    out.gray.clear();
    out.gray.resize(count);
    out.pyramids.resize(count);
    // Each eye owns its output. Only the caller records wall time and publishes the completed pair.
    StereoPartner* partner = nullptr;
    if (parallel_stereo && count == 2) {
        static thread_local StereoPartner prep_partner;
        partner = &prep_partner;
    }
    auto for_each_eye = [&](auto process) {
        if (partner) {
            partner->both([&](const cv::Range& range) { process(static_cast<size_t>(range.start)); });
        } else {
            for (size_t i = 0; i < count; ++i)
                process(i);
        }
    };
    FrameTimer prep(FramePerformance::current(), &FramePerformance::preprocess_ms, "preprocess");
    std::array<std::optional<GrayHistogram>, 2> hist;
    out.raw_weight = 0;
    if (equalization && histogram_method == HistogramMethod::HISTOGRAM) {
        if (count == 2) {
            for_each_eye([&](size_t i) { hist[i].emplace(message.images[i]); });
            out.raw_weight = equalization->weight(message.timestamp, *hist[0], *hist[1]);
        } else {
            equalization->update(message.timestamp, message.images);
        }
    }
    for_each_eye([&](size_t i) {
        auto& img = out.gray[i];
        if (histogram_method == HistogramMethod::HISTOGRAM) {
            const auto& raw = message.images[i];
            if (out.raw_weight == 1.) {
                raw.copyTo(img);
            } else {
                if (count == 2 && hist[i])
                    hist[i]->equalize(raw, img);
                else
                    cv::equalizeHist(raw, img);
                if (out.raw_weight > 0)
                    cv::addWeighted(raw, out.raw_weight, img, 1. - out.raw_weight, 0, img);
            }
        } else if (histogram_method == HistogramMethod::CLAHE)
            cv::createCLAHE(10.0, cv::Size(8, 8))->apply(message.images[i], img);
        else
            img = message.images[i];
    });
    prep.stop();
    FrameTimer pyramid(FramePerformance::current(), &FramePerformance::pyramid_ms, "pyramid");
    for_each_eye([&](size_t i) { detail::gray_pyramid(out.gray[i], out.pyramids[i], win_size, pyr_levels); });
    pyramid.stop();
}

void OpticalFlowTracker::track_images(const ImageBatch& message, bool filter_failed_lk,
                                      PreparedStereoFrame* prepared) {

    // Error check that we have all the data
    if (message.sensor_ids.empty() || message.sensor_ids.size() != message.images.size() ||
        message.images.size() != message.masks.size()) {
        PRINT_ERROR(RED "[ERROR]: MESSAGE DATA SIZES DO NOT MATCH OR EMPTY!!!\n" RESET);
        PRINT_ERROR(RED "[ERROR]:   - message.sensor_ids.size() = %zu\n" RESET, message.sensor_ids.size());
        PRINT_ERROR(RED "[ERROR]:   - message.images.size() = %zu\n" RESET, message.images.size());
        PRINT_ERROR(RED "[ERROR]:   - message.masks.size() = %zu\n" RESET, message.masks.size());
        std::exit(EXIT_FAILURE);
    }

    rT1 = boost::posix_time::microsec_clock::local_time();
    const size_t num_images = message.images.size();
    const bool ordered_pipeline = prepared != nullptr;
    PreparedStereoFrame local;
    if (!prepared) {
        prepare(message, local);
        prepared = &local;
    }
    for (size_t i = 0; i < num_images; ++i) {
        size_t id = message.sensor_ids.at(i);
        std::lock_guard<std::mutex> lock(mtx_feeds.at(id));
        img_curr[id] = std::move(prepared->gray.at(i));
        img_pyramid_curr[id] = std::move(prepared->pyramids.at(i));
    }

    // Either call our stereo or monocular version
    // If we are doing binocular tracking, then we should parallize our tracking
    if (num_images == 1) {
        track_mono(message, 0, filter_failed_lk);
    } else if (num_images == 2 && use_stereo) {
        track_pair(message, 0, 1, filter_failed_lk, *prepared, ordered_pipeline);
    } else if (!use_stereo) {
        parallel_for_(cv::Range(0, (int)num_images), LambdaBody([&](const cv::Range& range) {
                          for (int i = range.start; i < range.end; i++) {
                              track_mono(message, i, filter_failed_lk);
                          }
                      }));
    } else {
        PRINT_ERROR(RED
                    "[ERROR]: invalid number of images passed %zu, we only support mono or stereo tracking",
                    num_images);
        std::exit(EXIT_FAILURE);
    }
}

void OpticalFlowTracker::track_mono(const ImageBatch& message, size_t msg_id, bool filter_failed_lk) {

    // Lock this data feed for this camera
    size_t cam_id = message.sensor_ids.at(msg_id);
    std::lock_guard<std::mutex> lck(mtx_feeds.at(cam_id));

    // Get our image objects for this image
    cv::Mat img = img_curr.at(cam_id);
    std::vector<cv::Mat> imgpyr = img_pyramid_curr.at(cam_id);
    cv::Mat mask = message.masks.at(msg_id);
    rT2 = boost::posix_time::microsec_clock::local_time();

    // If we didn't have any successful tracks last time, just extract this time
    // This also handles, the tracking initalization on the first call to this extractor
    if (pts_last[cam_id].empty()) {
        // Detect new features
        std::vector<cv::KeyPoint> good_left;
        std::vector<size_t> good_ids_left;
        replenish_mono(imgpyr, mask, good_left, good_ids_left);
        // Save the current image and pyramid
        std::lock_guard<std::mutex> lckv(mtx_last_vars);
        img_last[cam_id] = img;
        img_pyramid_last[cam_id] = imgpyr;
        img_mask_last[cam_id] = mask;
        pts_last[cam_id] = good_left;
        ids_last[cam_id] = good_ids_left;
        return;
    }

    // First we should make that the last images have enough features so we can do KLT
    // This will "top-off" our number of tracks so always have a constant number
    int pts_before_detect = (int)pts_last[cam_id].size();
    auto pts_left_old = pts_last[cam_id];
    auto ids_left_old = ids_last[cam_id];
    replenish_mono(img_pyramid_last[cam_id], img_mask_last[cam_id], pts_left_old, ids_left_old);
    rT3 = boost::posix_time::microsec_clock::local_time();

    // Our return success masks, and predicted new features
    std::vector<uchar> mask_ll;
    std::vector<cv::KeyPoint> pts_left_new = pts_left_old;

    // Lets track temporally
    match_tracks(img_pyramid_last[cam_id], imgpyr, pts_left_old, pts_left_new, cam_id, cam_id, mask_ll,
                 filter_failed_lk);
    assert(pts_left_new.size() == ids_left_old.size());
    rT4 = boost::posix_time::microsec_clock::local_time();

    // If any of our mask is empty, that means we didn't have enough to do ransac, so just return
    if (mask_ll.empty()) {
        std::lock_guard<std::mutex> lckv(mtx_last_vars);
        img_last[cam_id] = img;
        img_pyramid_last[cam_id] = imgpyr;
        img_mask_last[cam_id] = mask;
        pts_last[cam_id].clear();
        ids_last[cam_id].clear();
        PRINT_ERROR(XINGJI_TEXT(
            RED "[KLT-EXTRACTOR]: Failed to get enough points to do RANSAC, resetting.....\n" RESET,
            RED "【特征跟踪】几何检验所需的特征点不足，正在重置跟踪。\n" RESET));
        return;
    }

    // Get our "good tracks"
    std::vector<cv::KeyPoint> good_left;
    std::vector<size_t> good_ids_left;

    // Loop through all left points
    for (size_t i = 0; i < pts_left_new.size(); i++) {
        // Ensure we do not have any bad KLT tracks (i.e., points are negative)
        if (pts_left_new.at(i).pt.x < 0 || pts_left_new.at(i).pt.y < 0 ||
            (int)pts_left_new.at(i).pt.x >= img.cols || (int)pts_left_new.at(i).pt.y >= img.rows)
            continue;
        // Check if it is in the mask
        // NOTE: mask has max value of 255 (white) if it should be
        if ((int)message.masks.at(msg_id).at<uint8_t>((int)pts_left_new.at(i).pt.y,
                                                      (int)pts_left_new.at(i).pt.x) > 127)
            continue;
        // If it is a good track, and also tracked from left to right
        if (mask_ll[i]) {
            good_left.push_back(pts_left_new[i]);
            good_ids_left.push_back(ids_left_old[i]);
        }
    }

    // Update our feature database, with theses new observations
    for (size_t i = 0; i < good_left.size(); i++) {
        cv::Point2f npt_l = camera_calib.at(cam_id)->undistort_cv(good_left.at(i).pt);
        database->append_observation(good_ids_left.at(i), message.timestamp, cam_id, good_left.at(i).pt.x,
                                     good_left.at(i).pt.y, npt_l.x, npt_l.y);
    }

    // Move forward in time
    {
        std::lock_guard<std::mutex> lckv(mtx_last_vars);
        img_last[cam_id] = img;
        img_pyramid_last[cam_id] = imgpyr;
        img_mask_last[cam_id] = mask;
        pts_last[cam_id] = good_left;
        ids_last[cam_id] = good_ids_left;
    }
    rT5 = boost::posix_time::microsec_clock::local_time();

    // Timing information
    PRINT_ALL("[TIME-KLT]: %.4f seconds for pyramid\n", (rT2 - rT1).total_microseconds() * 1e-6);
    PRINT_ALL("[TIME-KLT]: %.4f seconds for detection (%zu detected)\n",
              (rT3 - rT2).total_microseconds() * 1e-6, (int)pts_last[cam_id].size() - pts_before_detect);
    PRINT_ALL("[TIME-KLT]: %.4f seconds for temporal klt\n", (rT4 - rT3).total_microseconds() * 1e-6);
    PRINT_ALL("[TIME-KLT]: %.4f seconds for feature DB update (%d features)\n",
              (rT5 - rT4).total_microseconds() * 1e-6, (int)good_left.size());
    PRINT_ALL("[TIME-KLT]: %.4f seconds for total\n", (rT5 - rT1).total_microseconds() * 1e-6);
}

void OpticalFlowTracker::track_pair(const ImageBatch& message, size_t msg_id_left, size_t msg_id_right,
                                    bool filter_failed_lk, PreparedStereoFrame& prepared,
                                    bool ordered_pipeline) {
    const auto& rotations = prepared.rotations;
    const auto* essential = prepared.have_stereo_geometry ? &prepared.essential : nullptr;
    const bool filter_stereo = prepared.filter_stereo;

    // Lock this data feed for this camera
    size_t cam_id_left = message.sensor_ids.at(msg_id_left);
    size_t cam_id_right = message.sensor_ids.at(msg_id_right);
    std::lock_guard<std::mutex> lck1(mtx_feeds.at(cam_id_left));
    std::lock_guard<std::mutex> lck2(mtx_feeds.at(cam_id_right));

    // Get our image objects for this image
    cv::Mat img_left = img_curr.at(cam_id_left);
    cv::Mat img_right = img_curr.at(cam_id_right);
    std::vector<cv::Mat> imgpyr_left = img_pyramid_curr.at(cam_id_left);
    std::vector<cv::Mat> imgpyr_right = img_pyramid_curr.at(cam_id_right);
    cv::Mat mask_left = message.masks.at(msg_id_left);
    cv::Mat mask_right = message.masks.at(msg_id_right);
    rT2 = boost::posix_time::microsec_clock::local_time();

#ifdef XINGJI_REPLAY
    // Score only consumed batches, synchronously on the replay thread.
    const bool ahead = false;
#else
    const bool ahead = ordered_pipeline && filter_failed_lk && camera_calib.size() == 2;
#endif
    // The ordered estimator owns one thread. Count only regular top-offs; cold
    // starts detect on the current image and have no previous result to consume.
    struct ReplenishWindow {
        unsigned frames = 0, reused = 0, joined = 0;
        double sum_ms = 0, max_ms = 0;
    };
    static thread_local ReplenishWindow window;
    if (ordered_pipeline && last_ordered_stereo_time < 0) {
        window = {};
        PRINT_INFO(XINGJI_TEXT("replenish: ahead_policy=%s cold_start=sync window=30 regular_topoffs\n",
                               "【特征补点】后台补点：%s；冷启动同步找点，每 30 次常规补点报告一次。\n"),
                   ahead ? XINGJI_TEXT("on", "开启") : XINGJI_TEXT("off", "关闭"));
    }
    const double previous_time = last_ordered_stereo_time;
    if (ordered_pipeline)
        last_ordered_stereo_time = message.timestamp;
    const bool enable_recovery = ordered_pipeline && prepared.recover_stereo && filter_stereo && essential;
    prepared.turn_quota = 0;
    prepared.stereo_pairs = 0;
    const bool monitor_turn = enable_recovery && prepared.turn_recovery && prepared.rotation_patch;
    const bool turning = monitor_turn && rotations.size() == 2 && detail::rapid_patch_rotation(rotations[0]);
    if (!monitor_turn || rotations.size() != 2 ||
        !(message.timestamp > previous_time && message.timestamp - previous_time <= .05))
        sparse_turns = turn_hold = 0;
    auto reset_recovery = [&] {
        recovery_tracks.clear();
        recovery_frame = 0;
        previous_pairs = 0;
        sparse_turns = turn_hold = 0;
        recovering = false;
    };
    if (ordered_pipeline && !enable_recovery && recovery_frame)
        reset_recovery();
    // The normal replenishment pass uses the previous pyramid; cold start uses the current one.
    auto* profile = FramePerformance::current();
    auto* trace = TrackingStats::current();
    StereoDetector detector{num_features, grid_x,   grid_y, threshold, min_px_dist,
                            pyr_levels,   win_size, {},     {}};
    if (filter_stereo) {
        detector.left = camera_calib.at(cam_id_left);
        detector.right = camera_calib.at(cam_id_right);
        detector.E = *essential;
        detector.guided = enable_recovery && prepared.guided_recovery;
        if (detector.guided) {
            detector.R = prepared.R_left_to_right;
            detector.t = prepared.t_left_to_right;
        }
        if (profile)
            profile->stereo_filter_active = 1;
    }
    std::unordered_set<size_t> previous;
    if (profile) {
        for (const auto id : {cam_id_left, cam_id_right})
            previous.insert(ids_last[id].begin(), ids_last[id].end());
        profile->previous_features = previous.size();
        profile->lost_features = previous.size(); // also correct for the tracking reset path
    }
    if (trace && profile) {
        // Empty/reset path: all previous IDs have ended and both images are empty of retained tracks.
        trace->active = trace->left.cells = trace->right.cells = 0;
        trace->terminated = static_cast<int>(previous.size());
    }
    auto count_survivors = [&](const std::vector<size_t>& left, const std::vector<size_t>& right) {
        if (!profile)
            return;
        std::unordered_set<size_t> active(left.begin(), left.end());
        active.insert(right.begin(), right.end());
        profile->active_features = active.size();
        for (auto id : active) {
            if (previous.count(id))
                ++profile->tracked_features;
            else
                ++profile->newly_added_features;
        }
        profile->lost_features = previous.size() - profile->tracked_features;
        if (trace) {
            trace->active = static_cast<int>(active.size());
            trace->terminated = static_cast<int>(profile->lost_features);
        }
    };

    // If we didn't have any successful tracks last time, just extract this time
    // This also handles, the tracking initalization on the first call to this extractor
    if (pts_last[cam_id_left].empty() && pts_last[cam_id_right].empty()) {
        if (enable_recovery)
            reset_recovery();
        // Track into the new image
        std::vector<cv::KeyPoint> good_left, good_right;
        std::vector<size_t> good_ids_left, good_ids_right;
        detector.run(imgpyr_left, imgpyr_right, mask_left, mask_right, good_left, good_right, good_ids_left,
                     good_ids_right, currid, profile);
        count_survivors(good_ids_left, good_ids_right);
        if (trace) {
            trace->left.coverage(good_left, img_left.cols, img_left.rows);
            trace->right.coverage(good_right, img_right.cols, img_right.rows);
        }
        // Save the current image and pyramid
        std::lock_guard<std::mutex> lckv(mtx_last_vars);
        img_last[cam_id_left] = img_left;
        img_last[cam_id_right] = img_right;
        img_pyramid_last[cam_id_left] = imgpyr_left;
        img_pyramid_last[cam_id_right] = imgpyr_right;
        img_mask_last[cam_id_left] = mask_left;
        img_mask_last[cam_id_right] = mask_right;
        pts_last[cam_id_left] = good_left;
        pts_last[cam_id_right] = good_right;
        ids_last[cam_id_left] = good_ids_left;
        ids_last[cam_id_right] = good_ids_right;
        return;
    }

    // First we should make that the last images have enough features so we can do KLT
    // This will "top-off" our number of tracks so always have a constant number
    int pts_before_detect = (int)pts_last[cam_id_left].size();
    auto pts_left_old = pts_last[cam_id_left];
    auto pts_right_old = pts_last[cam_id_right];
    auto ids_left_old = ids_last[cam_id_left];
    auto ids_right_old = ids_last[cam_id_right];
    const size_t before_topoff = currid.load();
    // Do not repeat an already scheduled top-off on a load transition.
    // Only the quota is elastic. Source IDs, exposure and geometry still
    // have to match exactly before adopting any background measurements.
    const int reduced_quota = std::min(num_features, std::max(40, num_features * 2 / 3));
    if (prepared.catch_up)
        detector.base_features = reduced_quota;
    else if (turning && turn_hold > 0) {
        detector.base_features = num_features + std::min(30, num_features);
        prepared.turn_quota = detector.base_features;
    }
    // Replenishment uses only the *previous* exposure and the tracks that survived
    // it. Its result is consumed in exactly the same place as the synchronous call.
    bool reused = false;
    if (ordered_pipeline && replenish_lane && replenish_lane->done.valid()) {
        const auto work = std::move(replenish_lane->result);
        const auto start = FramePerformance::Clock::now();
        replenish_lane->done.get();
        const double join_ms = FramePerformance::ms(start, FramePerformance::Clock::now());
        ++window.joined;
        window.sum_ms += join_ms;
        window.max_ms = std::max(window.max_ms, join_ms);
        auto expected = work->first_id;
        if (ahead && work->stamp == previous_time && work->left == cam_id_left &&
            work->right == cam_id_right &&
            (work->quota == detector.base_features || work->reduced || prepared.catch_up) &&
            work->profiled == (profile != nullptr) && work->filtered == filter_stereo &&
            work->guided == detector.guided && work->source_left == ids_left_old &&
            work->source_right == ids_right_old && currid.compare_exchange_strong(expected, work->last_id)) {
            prepared.turn_quota = work->quota > num_features ? work->quota : 0;
            pts_left_old.swap(work->left_pts);
            pts_right_old.swap(work->right_pts);
            ids_left_old.swap(work->left_ids);
            ids_right_old.swap(work->right_ids);
            if (profile) {
                profile->spans.push_back({"replenish_join", start, FramePerformance::Clock::now()});
                const auto& t = work->timing;
                profile->detected_features += t.detected_features;
                profile->replenish_ms += t.replenish_ms; // lane wall time; overlaps previous frame
                profile->stereo_match_ms += t.stereo_match_ms;
                profile->stereo_new_checked += t.stereo_new_checked;
                profile->stereo_new_rejected += t.stereo_new_rejected;
                profile->spans.insert(profile->spans.end(), t.spans.begin(), t.spans.end());
            }
            reused = true;
        }
    }
    if (ordered_pipeline) {
        window.reused += reused;
        if (++window.frames == 30) {
            PRINT_INFO(
                XINGJI_TEXT(
                    "replenish: stamp=%.6f topoffs=%u reused=%u sync=%u joined=%u avg_join_ms=%.2f max_join_ms=%.2f\n",
                    "【特征补点】图像时间=%.6f 秒，补点=%u 次，复用后台结果=%u 次，同步补点=%u 次，取后台结果=%u 次，取结果平均耗时=%.2f 毫秒，最长=%.2f 毫秒\n"),
                message.timestamp, window.frames, window.reused, window.frames - window.reused, window.joined,
                window.joined ? window.sum_ms / window.joined : 0., window.max_ms);
            window = {};
        }
    }
    if (!reused)
        detector.run(img_pyramid_last[cam_id_left], img_pyramid_last[cam_id_right],
                     img_mask_last[cam_id_left], img_mask_last[cam_id_right], pts_left_old, pts_right_old,
                     ids_left_old, ids_right_old, currid, profile);
    rT3 = boost::posix_time::microsec_clock::local_time();

    // Our return success masks, and predicted new features
    std::vector<uchar> mask_ll, mask_rr;
    std::vector<cv::KeyPoint> pts_left_new = pts_left_old;
    std::vector<cv::KeyPoint> pts_right_new = pts_right_old;

    // Rotation is a search seed, not an observation. LK and geometry still decide
    // acceptance. Keep the original seed if the ray leaves the image or camera plane.
    if (rotations.size() == message.sensor_ids.size() &&
        rotations[0].trace() < 1. + 2. * std::cos(.0174532925199433)) {
        auto seed = [&](size_t eye, std::vector<cv::KeyPoint>& points) {
            auto& model = camera_calib.at(message.sensor_ids.at(eye));
            const auto normalized = detail::keypoint_rays(*model, points);
            for (size_t j = 0; j < points.size(); ++j) {
                auto& kp = points[j];
                const auto& uv = normalized[j];
                Eigen::Vector3d ray = rotations[eye] * Eigen::Vector3d(uv.x, uv.y, 1);
                if (!(ray.z() > 0))
                    continue;
                auto xy = model->distort_cv(cv::Point2f(ray.x() / ray.z(), ray.y() / ray.z()));
                if (xy.x >= 0 && xy.x < message.images[eye].cols && xy.y >= 0 &&
                    xy.y < message.images[eye].rows)
                    kp.pt = xy;
            }
        };
        seed(msg_id_left, pts_left_new);
        seed(msg_id_right, pts_right_new);
    }

    // Both lanes use the same switch. No IMU seed, bootstrap or long gap: keep the original LK.
    const bool warp_patch = prepared.rotation_patch && filter_stereo && essential && filter_failed_lk &&
                            !detector.guided && rotations.size() == 2 &&
                            detail::rapid_patch_rotation(rotations[0]) && rotations[1].allFinite();
    // Lets track temporally
    xingji::sensing::FrameTimer klt(xingji::sensing::FramePerformance::current(),
                                    &xingji::sensing::FramePerformance::klt_wall_ms, "klt_wall");
    bool persistently_weak = false;
    if (ordered_pipeline) {
        const size_t survivors = pts_last.at(cam_id_left).size() + pts_last.at(cam_id_right).size();
        weak_stereo_frames = filter_failed_lk && survivors < static_cast<size_t>(num_features)
                                 ? std::min(2u, weak_stereo_frames + 1)
                                 : 0;
        persistently_weak = weak_stereo_frames == 2;
    }
    auto temporal = [&](const cv::Range& range) {
        for (int i = range.start; i < range.end; i++) {
            bool is_left = (i == 0);
            xingji::sensing::FrameTimer side(profile, is_left
                                                          ? &xingji::sensing::FramePerformance::left_klt_ms
                                                          : &xingji::sensing::FramePerformance::right_klt_ms);
            if (profile) {
                (is_left ? profile->left_tid : profile->right_tid) = FramePerformance::tid();
                (is_left ? profile->left_cpu : profile->right_cpu) = FramePerformance::cpu();
            }
            match_tracks(
                img_pyramid_last[is_left ? cam_id_left : cam_id_right], is_left ? imgpyr_left : imgpyr_right,
                is_left ? pts_left_old : pts_right_old, is_left ? pts_left_new : pts_right_new,
                is_left ? cam_id_left : cam_id_right, is_left ? cam_id_left : cam_id_right,
                is_left ? mask_ll : mask_rr, filter_failed_lk,
                rotations.empty() ? nullptr : &rotations[is_left ? msg_id_left : msg_id_right],
                profile ? (is_left ? &profile->left_rotation_verified : &profile->right_rotation_verified)
                        : nullptr,
                profile ? (is_left ? &profile->left_flow_ms : &profile->right_flow_ms) : nullptr,
                profile ? (is_left ? &profile->left_geometry_ms : &profile->right_geometry_ms) : nullptr,
                persistently_weak, trace ? (is_left ? &trace->left : &trace->right) : nullptr,
                detector.guided, warp_patch, prepared.startup_backlog);
        }
    };
    if (ordered_pipeline) {
        static thread_local StereoPartner partner;
        partner.both(temporal);
    } else {
        parallel_for_(cv::Range(0, 2), LambdaBody(temporal));
    }
    klt.stop();
    if (profile) {
        profile->stereo_klt_wall_ms = profile->klt_wall_ms;
        profile->klt_threads = profile->left_tid == profile->right_tid ? 1 : 2;
    }
    xingji::sensing::FrameTimer merge(xingji::sensing::FramePerformance::current(),
                                      &xingji::sensing::FramePerformance::track_merge_ms, "track_merge");
    rT4 = boost::posix_time::microsec_clock::local_time();

    //===================================================================================
    //===================================================================================

    // left to right matching
    // TODO: we should probably still do this to reject outliers
    // TODO: maybe we should collect all tracks that are in both frames and make they pass this?
    // std::vector<uchar> mask_lr;
    // match_tracks(imgpyr_left, imgpyr_right, pts_left_new, pts_right_new, cam_id_left, cam_id_right, mask_lr);
    rT5 = boost::posix_time::microsec_clock::local_time();

    //===================================================================================
    //===================================================================================

    // If any of our masks are empty, that means we didn't have enough to do ransac, so just return
    if (mask_ll.empty() && mask_rr.empty()) {
        if (enable_recovery)
            reset_recovery();
        std::lock_guard<std::mutex> lckv(mtx_last_vars);
        img_last[cam_id_left] = img_left;
        img_last[cam_id_right] = img_right;
        img_pyramid_last[cam_id_left] = imgpyr_left;
        img_pyramid_last[cam_id_right] = imgpyr_right;
        img_mask_last[cam_id_left] = mask_left;
        img_mask_last[cam_id_right] = mask_right;
        pts_last[cam_id_left].clear();
        pts_last[cam_id_right].clear();
        ids_last[cam_id_left].clear();
        ids_last[cam_id_right].clear();
        PRINT_ERROR(XINGJI_TEXT(
            RED "[KLT-EXTRACTOR]: Failed to get enough points to do RANSAC, resetting.....\n" RESET,
            RED "【特征跟踪】几何检验所需的特征点不足，正在重置跟踪。\n" RESET));
        return;
    }

    // Get our "good tracks"
    std::vector<cv::KeyPoint> good_left, good_right;
    std::vector<size_t> good_ids_left, good_ids_right;

    detail::merge_temporal_stereo(pts_left_new, ids_left_old, mask_ll, img_left.size(), pts_right_new,
                                  ids_right_old, mask_rr, img_right.size(), good_left, good_ids_left,
                                  good_right, good_ids_right);

    // A top-off is detected on the previous exposure. Preserve that actual first
    // measurement for new IDs that survived into this frame, never for old tracks.
    if (detector.guided && previous_time >= 0 && previous_time < message.timestamp) {
        std::unordered_set<size_t> live(good_ids_left.begin(), good_ids_left.end());
        live.insert(good_ids_right.begin(), good_ids_right.end());
        auto record_seed = [&](size_t eye, const auto& ids, const auto& pts) {
            for (size_t i = 0; i < ids.size(); ++i) {
                if (ids[i] <= before_topoff || !live.count(ids[i]))
                    continue;
                const auto p = pts[i].pt, uv = camera_calib.at(eye)->undistort_cv(p);
                database->append_observation(ids[i], previous_time, eye, p.x, p.y, uv.x, uv.y);
            }
        };
        record_seed(cam_id_left, ids_left_old, pts_left_old);
        record_seed(cam_id_right, ids_right_old, pts_right_old);
    }

    const bool check_pairs = essential && (profile || filter_stereo);
    std::unordered_map<size_t, cv::Point2f> left_rays;
    if (check_pairs)
        left_rays.reserve(good_left.size());
    const auto normalized_left = detail::keypoint_rays(*camera_calib.at(cam_id_left), good_left);
    const auto normalized_right = detail::keypoint_rays(*camera_calib.at(cam_id_right), good_right);
    // Only restore top-offs observed in all four images. The detector filtered the old pair,
    // both temporal lanes passed RANSAC, and the current right pixel must pass the normal D gate.
    // Insert before the current pixels in the usual left-ID order, never into a live track's history.
    std::unordered_map<size_t, size_t> seed_left, seed_right, current_right;
    if (warp_patch && previous_time >= 0 && previous_time < message.timestamp) {
        for (size_t i = 0; i < ids_left_old.size(); ++i)
            if (ids_left_old[i] > before_topoff)
                seed_left.emplace(ids_left_old[i], i);
        for (size_t i = 0; i < ids_right_old.size(); ++i)
            if (ids_right_old[i] > before_topoff)
                seed_right.emplace(ids_right_old[i], i);
        for (size_t i = 0; i < good_ids_right.size(); ++i)
            if (good_ids_right[i] > before_topoff)
                current_right.emplace(good_ids_right[i], i);
    }
    for (size_t i = 0; i < good_left.size(); i++) {
        const auto id = good_ids_left[i];
        if (warp_patch && seed_left.count(id) && seed_right.count(id) && current_right.count(id) &&
            epipolar_px(*essential, camera_calib.at(cam_id_right)->get_K(), normalized_left[i],
                        normalized_right[current_right.at(id)]) <= 2.) {
            auto add_seed = [&](size_t eye, const cv::Point2f& p) {
                const auto uv = camera_calib.at(eye)->undistort_cv(p);
                database->append_observation(id, previous_time, eye, p.x, p.y, uv.x, uv.y);
            };
            add_seed(cam_id_left, pts_left_old[seed_left.at(id)].pt);
            add_seed(cam_id_right, pts_right_old[seed_right.at(id)].pt);
        }
        const auto& npt_l = normalized_left[i];
        if (check_pairs)
            left_rays.emplace(good_ids_left[i], npt_l);
        database->append_observation(good_ids_left.at(i), message.timestamp, cam_id_left,
                                     good_left.at(i).pt.x, good_left.at(i).pt.y, npt_l.x, npt_l.y);
    }
    size_t kept_right = 0;
    for (size_t i = 0; i < good_right.size(); i++) {
        const auto& npt_r = normalized_right[i];
        if (check_pairs) {
            const auto it = left_rays.find(good_ids_right[i]);
            if (it != left_rays.end()) {
                const double px =
                    epipolar_px(*essential, camera_calib.at(cam_id_right)->get_K(), it->second, npt_r);
                if (filter_stereo && !(px <= 2.0)) {
                    if (profile)
                        ++profile->stereo_tracked_rejected;
                    continue;
                }
                if (profile) {
                    ++profile->stereo_observed_pairs;
                    if (std::isfinite(px)) {
                        profile->stereo_epipolar_over2px += px > 2.0;
                        profile->stereo_epipolar_max_px = std::max(px, profile->stereo_epipolar_max_px);
                    } else {
                        ++profile->stereo_epipolar_undefined;
                    }
                }
            }
        }
        database->append_observation(good_ids_right.at(i), message.timestamp, cam_id_right,
                                     good_right.at(i).pt.x, good_right.at(i).pt.y, npt_r.x, npt_r.y);
        // A rejected right observation must not seed the next LK pass either.
        if (kept_right != i) {
            good_right[kept_right] = good_right[i];
            good_ids_right[kept_right] = good_ids_right[i];
        }
        ++kept_right;
    }
    good_right.resize(kept_right);
    good_ids_right.resize(kept_right);
    if (enable_recovery) {
        recover_stereo(message, prepared, good_left, good_ids_left, good_right, good_ids_right);
        prepared.stereo_pairs = previous_pairs;
    }

    if (monitor_turn) {
        sparse_turns = turning && previous_pairs < 4 ? std::min(sparse_turns + 1, 3) : 0;
        turn_hold = sparse_turns >= 3 ? 12 : std::max(0, turn_hold - 1);
    }

    // Move forward in time
    {
        std::lock_guard<std::mutex> lckv(mtx_last_vars);
        img_last[cam_id_left] = img_left;
        img_last[cam_id_right] = img_right;
        img_pyramid_last[cam_id_left] = imgpyr_left;
        img_pyramid_last[cam_id_right] = imgpyr_right;
        img_mask_last[cam_id_left] = mask_left;
        img_mask_last[cam_id_right] = mask_right;
        pts_last[cam_id_left] = good_left;
        pts_last[cam_id_right] = good_right;
        ids_last[cam_id_left] = good_ids_left;
        ids_last[cam_id_right] = good_ids_right;
    }
    count_survivors(good_ids_left, good_ids_right);
    if (trace) {
        trace->left.coverage(good_left, img_left.cols, img_left.rows);
        trace->right.coverage(good_right, img_right.cols, img_right.rows);
    }
    merge.stop();
    if (profile) {
        profile->tracked_left = good_left.size();
        profile->tracked_right = good_right.size();
    }
    if (ahead && (!good_left.empty() || !good_right.empty())) {
        // One bounded job, not a frame queue. Never read mutable calibration, advance
        // the shared feature ID, or publish observations from the background lane.
        if (!replenish_lane)
            replenish_lane = std::make_shared<ReplenishLane>();
        auto w = std::make_shared<ReplenishResult>();
        w->stamp = message.timestamp;
        w->left = cam_id_left;
        w->right = cam_id_right;
        // Predict the next quota with the latest gyro. The serial consumer
        // checks it again against the next measurement before accepting IDs.
        w->reduced = prepared.catch_up;
        detector.base_features =
            w->reduced ? reduced_quota
                       : num_features + (turning && turn_hold > 0 ? std::min(30, num_features) : 0);
        w->quota = detector.base_features;
        w->first_id = currid.load();
        w->profiled = profile != nullptr;
        w->source_left = good_ids_left;
        w->source_right = good_ids_right;
        w->left_pts.swap(good_left);
        w->right_pts.swap(good_right);
        w->left_ids.swap(good_ids_left);
        w->right_ids.swap(good_ids_right);
        w->filtered = filter_stereo;
        w->guided = detector.guided;
        replenish_lane->result = w;
        replenish_lane->done = replenish_lane->worker.submit(
            std::packaged_task<void()>([w, detector, imgpyr_left, imgpyr_right, mask_left, mask_right] {
                std::atomic<size_t> next{w->first_id};
                detector.run(imgpyr_left, imgpyr_right, mask_left, mask_right, w->left_pts, w->right_pts,
                             w->left_ids, w->right_ids, next, w->profiled ? &w->timing : nullptr);
                w->last_id = next.load();
            }));
    }
    rT6 = boost::posix_time::microsec_clock::local_time();

    //  // Timing information
    PRINT_ALL("[TIME-KLT]: %.4f seconds for pyramid\n", (rT2 - rT1).total_microseconds() * 1e-6);
    PRINT_ALL("[TIME-KLT]: %.4f seconds for detection (%d detected)\n",
              (rT3 - rT2).total_microseconds() * 1e-6, (int)pts_last[cam_id_left].size() - pts_before_detect);
    PRINT_ALL("[TIME-KLT]: %.4f seconds for temporal klt\n", (rT4 - rT3).total_microseconds() * 1e-6);
    PRINT_ALL("[TIME-KLT]: %.4f seconds for stereo klt\n", (rT5 - rT4).total_microseconds() * 1e-6);
    PRINT_ALL("[TIME-KLT]: %.4f seconds for feature DB update (%d features)\n",
              (rT6 - rT5).total_microseconds() * 1e-6, (int)good_left.size());
    PRINT_ALL("[TIME-KLT]: %.4f seconds for total\n", (rT6 - rT1).total_microseconds() * 1e-6);
}

void OpticalFlowTracker::recover_stereo(const ImageBatch& message, const PreparedStereoFrame& prepared,
                                        std::vector<cv::KeyPoint>& left, std::vector<size_t>& left_ids,
                                        std::vector<cv::KeyPoint>& right, std::vector<size_t>& right_ids) {
    constexpr size_t trigger = 10, target = 20;
    const size_t budget = prepared.catch_up ? 4 : (prepared.guided_repair ? 10 : 15);
    auto* profile = FramePerformance::current();
    FrameTimer timer(profile, &FramePerformance::stereo_recovery_ms, "stereo_recovery");
    ++recovery_frame;
    std::unordered_set<size_t> paired(right_ids.begin(), right_ids.end());
    decltype(recovery_tracks) current;
    current.reserve(left_ids.size());
    struct Candidate {
        size_t eye, index, id;
    };
    std::vector<Candidate> candidates;
    size_t pairs = 0;
    auto consider = [&](size_t eye, size_t i, size_t id, cv::Point2f p, bool stereo) {
        const auto old = recovery_tracks.find(id);
        auto& track = current[id];
        if (old != recovery_tracks.end())
            track = old->second;
        ++track.age;
        if (stereo) {
            ++pairs;
            return;
        }
        const auto& mask = message.masks[eye];
        if ((prepared.guided_repair || prepared.guided_recovery || track.age >= 3) &&
            detail::measured_pixel(p, message.images[eye].size()) &&
            (mask.empty() || mask.at<uchar>(int(p.y), int(p.x)) <= 127))
            candidates.push_back({eye, i, id});
    };
    for (size_t i = 0; i < left.size(); ++i)
        consider(0, i, left_ids[i], left[i].pt, paired.count(left_ids[i]));
    // On a first dip from healthy stereo, preserve left-track priority if the
    // left candidates alone can fill the target. Otherwise search both ways now.
    const bool transient = previous_pairs >= target && pairs < trigger && pairs + candidates.size() >= target;
    if (prepared.guided_repair || (prepared.bidirectional_recovery && !transient)) {
        for (size_t i = 0; i < right.size(); ++i)
            if (!current.count(right_ids[i]))
                consider(1, i, right_ids[i], right[i].pt, false);
    }
    recovery_tracks.swap(current);
    previous_pairs = pairs;
    if (pairs < trigger)
        recovering = true;
    if (pairs >= target)
        recovering = false;
    if (!recovering || candidates.empty())
        return;

    // Rotate through failed candidates so a few persistent mismatches cannot starve the rest.
    std::stable_sort(candidates.begin(), candidates.end(), [&](const Candidate& a, const Candidate& b) {
        const auto &x = recovery_tracks.at(a.id), &y = recovery_tracks.at(b.id);
        return x.last_attempt != y.last_attempt ? x.last_attempt < y.last_attempt : x.age > y.age;
    });
    // Share the cap between directions, even when the left eye alone fills it.
    if (prepared.guided_repair && candidates.size() > budget) {
        const auto middle = std::stable_partition(candidates.begin(), candidates.end(),
                                                  [](const Candidate& c) { return c.eye == 0; });
        const size_t left_count = middle - candidates.begin();
        const size_t right_count = candidates.end() - middle;
        const size_t take_left = std::min(left_count, budget - std::min(budget / 2, right_count));
        std::rotate(candidates.begin() + take_left, middle, middle + (budget - take_left));
    }
    candidates.resize(std::min(budget, candidates.size()));
    std::vector<size_t> indices[2];
    for (auto c : candidates)
        indices[c.eye].push_back(c.index);
    recover_eye(message, prepared, 0, left, left_ids, right, right_ids, indices[0], pairs, target);
    recover_eye(message, prepared, 1, right, right_ids, left, left_ids, indices[1], pairs, target);
    previous_pairs = pairs;
    if (pairs >= target)
        recovering = false;
}

void OpticalFlowTracker::recover_eye(const ImageBatch& message, const PreparedStereoFrame& prepared,
                                     size_t source, const std::vector<cv::KeyPoint>& left,
                                     const std::vector<size_t>& left_ids, std::vector<cv::KeyPoint>& right,
                                     std::vector<size_t>& right_ids, const std::vector<size_t>& candidates,
                                     size_t& pairs, size_t target) {
    if (candidates.empty() || pairs >= target)
        return;
    const auto l = message.sensor_ids[source], r = message.sensor_ids[1 - source];
    const auto &lp = img_pyramid_curr.at(l), &rp = img_pyramid_curr.at(r);
    auto* profile = FramePerformance::current();
    const auto allowed = [&](size_t eye, cv::Point2f p) {
        const auto& mask = message.masks[eye];
        return detail::measured_pixel(p, message.images[eye].size()) &&
               (mask.empty() || mask.at<uchar>(int(p.y), int(p.x)) <= 127);
    };
    Eigen::Matrix3d R = prepared.R_left_to_right;
    Eigen::Vector3d t = prepared.t_left_to_right;
    if (source) {
        R.transposeInPlace();
        t = (-R * t).eval();
    }
    auto &cam_l = *camera_calib.at(l), &cam_r = *camera_calib.at(r);
    const bool guided = prepared.guided_recovery || prepared.guided_repair;
    if (profile)
        profile->stereo_recovery_attempted += candidates.size();
    std::vector<cv::Point2f> from, to, reverse_from, back;
    std::vector<size_t> selected;
    for (auto i : candidates) {
        recovery_tracks.at(left_ids[i]).last_attempt = recovery_frame;
        if (guided) {
            cv::Point2f seed;
            if (!stereo_seed(R, t, cam_l, cam_r, lp.front(), rp.front(), left[i].pt, seed))
                continue;
            to.push_back(seed);
        }
        from.push_back(left[i].pt);
        selected.push_back(i);
    }
    if (from.empty())
        return;
    const auto seeds = to;
    const int levels = guided ? 1 : pyr_levels, flags = guided ? cv::OPTFLOW_USE_INITIAL_FLOW : 0;
    const cv::TermCriteria criteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
    std::vector<uchar> ok;
    detail::sparse_flow(lp, rp, from, to, ok, cv::noArray(), win_size, levels, criteria, flags);
    std::vector<size_t> reverse_indices;
    for (size_t j = 0; j < to.size(); ++j) {
        if (!ok[j] || !allowed(1 - source, to[j]) || (guided && cv::norm(to[j] - seeds[j]) > 3))
            continue;
        reverse_indices.push_back(j);
        reverse_from.push_back(to[j]);
        if (guided)
            back.push_back(from[j]);
    }
    if (reverse_from.empty())
        return;
    detail::sparse_flow(rp, lp, reverse_from, back, ok, cv::noArray(), win_size, levels, criteria, flags);
    for (size_t k = 0; k < back.size() && pairs < target; ++k) {
        const size_t j = reverse_indices[k], i = selected[j];
        if (!ok[k] || !allowed(source, back[k]) || cv::norm(back[k] - from[j]) > 1.0)
            continue;
        const auto x = cam_l.undistort_cv(from[j]), y = cam_r.undistort_cv(to[j]);
        const double px = source ? epipolar_px(prepared.essential, cam_l.get_K(), y, x)
                                 : epipolar_px(prepared.essential, cam_r.get_K(), x, y);
        if (!(px <= 1.0))
            continue;
        // Solve z_l R x + t = z_r y by closest approach of the two rays.
        const Eigen::Vector3d a = R * Eigen::Vector3d(x.x, x.y, 1), b(y.x, y.y, 1);
        const Eigen::Vector3d n = a.cross(b);
        if (!(n.squaredNorm() > 1e-12 && b.cross(t).dot(n) > 0 && a.cross(t).dot(n) > 0))
            continue;
        if (std::any_of(right.begin(), right.end(),
                        [&](const cv::KeyPoint& p) { return cv::norm(p.pt - to[j]) < min_px_dist; }))
            continue;
        right.push_back(left[i]);
        right.back().pt = to[j];
        right_ids.push_back(left_ids[i]);
        database->append_observation(left_ids[i], message.timestamp, r, to[j].x, to[j].y, y.x, y.y);
        ++pairs;
        if (profile) {
            ++profile->stereo_recovered;
            ++profile->stereo_observed_pairs;
            profile->stereo_epipolar_max_px = std::max(px, profile->stereo_epipolar_max_px);
        }
    }
}

void OpticalFlowTracker::replenish_mono(const std::vector<cv::Mat>& img0pyr, const cv::Mat& mask0,
                                        std::vector<cv::KeyPoint>& pts0, std::vector<size_t>& ids0) {

    // Create a 2D occupancy grid for this current image
    // Note that we scale this down, so that each grid point is equal to a set of pixels
    // This means that we will reject points that less than grid_px_size points away then existing features
    cv::Size size_close((int)((float)img0pyr.at(0).cols / (float)min_px_dist),
                        (int)((float)img0pyr.at(0).rows / (float)min_px_dist)); // width x height
    cv::Mat grid_2d_close = cv::Mat::zeros(size_close, CV_8UC1);
    float size_x = (float)img0pyr.at(0).cols / (float)grid_x;
    float size_y = (float)img0pyr.at(0).rows / (float)grid_y;
    cv::Size size_grid(grid_x, grid_y); // width x height
    cv::Mat grid_2d_grid = cv::Mat::zeros(size_grid, CV_8UC1);
    cv::Mat mask0_updated = mask0.clone();
    auto it0 = pts0.begin();
    auto it1 = ids0.begin();
    while (it0 != pts0.end()) {
        // Get current left keypoint, check that it is in bounds
        cv::KeyPoint kpt = *it0;
        int x = (int)kpt.pt.x;
        int y = (int)kpt.pt.y;
        int edge = 10;
        if (x < edge || x >= img0pyr.at(0).cols - edge || y < edge || y >= img0pyr.at(0).rows - edge) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Calculate mask coordinates for close points
        int x_close = (int)(kpt.pt.x / (float)min_px_dist);
        int y_close = (int)(kpt.pt.y / (float)min_px_dist);
        if (x_close < 0 || x_close >= size_close.width || y_close < 0 || y_close >= size_close.height) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Calculate what grid cell this feature is in
        int x_grid = std::floor(kpt.pt.x / size_x);
        int y_grid = std::floor(kpt.pt.y / size_y);
        if (x_grid < 0 || x_grid >= size_grid.width || y_grid < 0 || y_grid >= size_grid.height) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Check if this keypoint is near another point
        if (grid_2d_close.at<uint8_t>(y_close, x_close) > 127) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Now check if it is in a mask area or not
        // NOTE: mask has max value of 255 (white) if it should be
        if (mask0.at<uint8_t>(y, x) > 127) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Else we are good, move forward to the next point
        grid_2d_close.at<uint8_t>(y_close, x_close) = 255;
        if (grid_2d_grid.at<uint8_t>(y_grid, x_grid) < 255) {
            grid_2d_grid.at<uint8_t>(y_grid, x_grid) += 1;
        }
        // Append this to the local mask of the image
        if (x - min_px_dist >= 0 && x + min_px_dist < img0pyr.at(0).cols && y - min_px_dist >= 0 &&
            y + min_px_dist < img0pyr.at(0).rows) {
            cv::Point pt1(x - min_px_dist, y - min_px_dist);
            cv::Point pt2(x + min_px_dist, y + min_px_dist);
            cv::rectangle(mask0_updated, pt1, pt2, cv::Scalar(255), -1);
        }
        it0++;
        it1++;
    }

    // First compute how many more features we need to extract from this image
    // If we don't need any features, just return
    double min_feat_percent = 0.50;
    int num_featsneeded = num_features - (int)pts0.size();
    if (num_featsneeded < std::min(20, (int)(min_feat_percent * num_features)))
        return;

    // This is old extraction code that would extract from the whole image
    // This can be slow as this will recompute extractions for grid areas that we have max features already
    // std::vector<cv::KeyPoint> pts0_ext;
    // FastGridDetector::perform_griding(img0pyr.at(0), mask0_updated, pts0_ext, num_features, grid_x, grid_y, threshold, true);

    // We also check a downsampled mask such that we don't extract in areas where it is all masked!
    cv::Mat mask0_grid;
    cv::resize(mask0, mask0_grid, size_grid, 0.0, 0.0, cv::INTER_NEAREST);

    // Create grids we need to extract from and then extract our features (use fast with griding)
    int num_features_grid = (int)((double)num_features / (double)(grid_x * grid_y)) + 1;
    int num_features_grid_req = std::max(1, (int)(min_feat_percent * num_features_grid));
    std::vector<std::pair<int, int>> valid_locs;
    for (int x = 0; x < grid_2d_grid.cols; x++) {
        for (int y = 0; y < grid_2d_grid.rows; y++) {
            if ((int)grid_2d_grid.at<uint8_t>(y, x) < num_features_grid_req &&
                (int)mask0_grid.at<uint8_t>(y, x) != 255) {
                valid_locs.emplace_back(x, y);
            }
        }
    }
    std::vector<cv::KeyPoint> pts0_ext;
    CellDetector::perform_griding(img0pyr.at(0), mask0_updated, valid_locs, pts0_ext, num_features, grid_x,
                                  grid_y, threshold, true);

    // Now, reject features that are close a current feature
    std::vector<cv::KeyPoint> kpts0_new;
    std::vector<cv::Point2f> pts0_new;
    for (auto& kpt : pts0_ext) {
        // Check that it is in bounds
        int x_grid = (int)(kpt.pt.x / (float)min_px_dist);
        int y_grid = (int)(kpt.pt.y / (float)min_px_dist);
        if (x_grid < 0 || x_grid >= size_close.width || y_grid < 0 || y_grid >= size_close.height)
            continue;
        // See if there is a point at this location
        if (grid_2d_close.at<uint8_t>(y_grid, x_grid) > 127)
            continue;
        // Else lets add it!
        kpts0_new.push_back(kpt);
        pts0_new.push_back(kpt.pt);
        grid_2d_close.at<uint8_t>(y_grid, x_grid) = 255;
    }

    // Loop through and record only ones that are valid
    // NOTE: if we multi-thread this atomic can cause some randomness due to multiple thread detecting features
    // NOTE: this is due to the fact that we select update features based on feat id
    // NOTE: thus the order will matter since we try to select oldest (smallest id) to update with
    // NOTE: not sure how to remove... maybe a better way?
    for (size_t i = 0; i < pts0_new.size(); i++) {
        // update the uv coordinates
        kpts0_new.at(i).pt = pts0_new.at(i);
        // append the new uv coordinate
        pts0.push_back(kpts0_new.at(i));
        // move id foward and append this new point
        size_t temp = ++currid;
        ids0.push_back(temp);
    }
}

void StereoDetector::run(const std::vector<cv::Mat>& img0pyr, const std::vector<cv::Mat>& img1pyr,
                         const cv::Mat& mask0, const cv::Mat& mask1, std::vector<cv::KeyPoint>& pts0,
                         std::vector<cv::KeyPoint>& pts1, std::vector<size_t>& ids0,
                         std::vector<size_t>& ids1, std::atomic<size_t>& id_counter,
                         FramePerformance* timing) const {
    xingji::sensing::FrameTimer replenish(timing, &xingji::sensing::FramePerformance::replenish_ms,
                                          "replenish");
    // Use survivors from the exposure being replenished, also in the async lane.
    const bool sparse = guided && pts0.size() < size_t(base_features / 2);
    const int num_features = sparse ? 2 * base_features : base_features;
    const int threshold = sparse ? std::min(base_threshold, 12) : base_threshold;

    // Create a 2D occupancy grid for this current image
    // Note that we scale this down, so that each grid point is equal to a set of pixels
    // This means that we will reject points that less then grid_px_size points away then existing features
    cv::Size size_close0((int)((float)img0pyr.at(0).cols / (float)min_px_dist),
                         (int)((float)img0pyr.at(0).rows / (float)min_px_dist)); // width x height
    cv::Mat grid_2d_close0 = cv::Mat::zeros(size_close0, CV_8UC1);
    float size_x0 = (float)img0pyr.at(0).cols / (float)grid_x;
    float size_y0 = (float)img0pyr.at(0).rows / (float)grid_y;
    cv::Size size_grid0(grid_x, grid_y); // width x height
    cv::Mat grid_2d_grid0 = cv::Mat::zeros(size_grid0, CV_8UC1);
    cv::Mat mask0_updated = mask0.clone();
    auto it0 = pts0.begin();
    auto it1 = ids0.begin();
    while (it0 != pts0.end()) {
        // Get current left keypoint, check that it is in bounds
        cv::KeyPoint kpt = *it0;
        int x = (int)kpt.pt.x;
        int y = (int)kpt.pt.y;
        int edge = 10;
        if (x < edge || x >= img0pyr.at(0).cols - edge || y < edge || y >= img0pyr.at(0).rows - edge) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Calculate mask coordinates for close points
        int x_close = (int)(kpt.pt.x / (float)min_px_dist);
        int y_close = (int)(kpt.pt.y / (float)min_px_dist);
        if (x_close < 0 || x_close >= size_close0.width || y_close < 0 || y_close >= size_close0.height) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Calculate what grid cell this feature is in
        int x_grid = std::floor(kpt.pt.x / size_x0);
        int y_grid = std::floor(kpt.pt.y / size_y0);
        if (x_grid < 0 || x_grid >= size_grid0.width || y_grid < 0 || y_grid >= size_grid0.height) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Check if this keypoint is near another point
        if (grid_2d_close0.at<uint8_t>(y_close, x_close) > 127) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Now check if it is in a mask area or not
        // NOTE: mask has max value of 255 (white) if it should be
        if (mask0.at<uint8_t>(y, x) > 127) {
            it0 = pts0.erase(it0);
            it1 = ids0.erase(it1);
            continue;
        }
        // Else we are good, move forward to the next point
        grid_2d_close0.at<uint8_t>(y_close, x_close) = 255;
        if (grid_2d_grid0.at<uint8_t>(y_grid, x_grid) < 255) {
            grid_2d_grid0.at<uint8_t>(y_grid, x_grid) += 1;
        }
        // Append this to the local mask of the image
        if (x - min_px_dist >= 0 && x + min_px_dist < img0pyr.at(0).cols && y - min_px_dist >= 0 &&
            y + min_px_dist < img0pyr.at(0).rows) {
            cv::Point pt1(x - min_px_dist, y - min_px_dist);
            cv::Point pt2(x + min_px_dist, y + min_px_dist);
            cv::rectangle(mask0_updated, pt1, pt2, cv::Scalar(255), -1);
        }
        it0++;
        it1++;
    }

    // First compute how many more features we need to extract from this image
    double min_feat_percent = 0.50;
    int num_featsneeded_0 = num_features - (int)pts0.size();

    // LEFT: if we need features we should extract them in the current frame
    // LEFT: we will also try to track them from this frame over to the right frame
    // LEFT: in the case that we have two features that are the same, then we should merge them
    if (num_featsneeded_0 > std::min(20, (int)(min_feat_percent * num_features))) {

        // This is old extraction code that would extract from the whole image
        // This can be slow as this will recompute extractions for grid areas that we have max features already
        // std::vector<cv::KeyPoint> pts0_ext;
        // FastGridDetector::perform_griding(img0pyr.at(0), mask0_updated, pts0_ext, num_features, grid_x, grid_y, threshold, true);

        // We also check a downsampled mask such that we don't extract in areas where it is all masked!
        cv::Mat mask0_grid;
        cv::resize(mask0, mask0_grid, size_grid0, 0.0, 0.0, cv::INTER_NEAREST);

        // Create grids we need to extract from and then extract our features (use fast with griding)
        int num_features_grid = (int)((double)num_features / (double)(grid_x * grid_y)) + 1;
        int num_features_grid_req = std::max(1, (int)(min_feat_percent * num_features_grid));
        std::vector<std::pair<int, int>> valid_locs;
        for (int x = 0; x < grid_2d_grid0.cols; x++) {
            for (int y = 0; y < grid_2d_grid0.rows; y++) {
                if ((int)grid_2d_grid0.at<uint8_t>(y, x) < num_features_grid_req &&
                    (int)mask0_grid.at<uint8_t>(y, x) != 255) {
                    valid_locs.emplace_back(x, y);
                }
            }
        }
        std::vector<cv::KeyPoint> pts0_ext;
        CellDetector::perform_griding(img0pyr.at(0), mask0_updated, valid_locs, pts0_ext, num_features,
                                      grid_x, grid_y, threshold, true);
        if (timing)
            timing->detected_features += pts0_ext.size();

        // Now, reject features that are close a current feature
        std::vector<cv::KeyPoint> kpts0_new;
        std::vector<cv::Point2f> pts0_new;
        for (auto& kpt : pts0_ext) {
            // Check that it is in bounds
            int x_grid = (int)(kpt.pt.x / (float)min_px_dist);
            int y_grid = (int)(kpt.pt.y / (float)min_px_dist);
            if (x_grid < 0 || x_grid >= size_close0.width || y_grid < 0 || y_grid >= size_close0.height)
                continue;
            // See if there is a point at this location
            if (grid_2d_close0.at<uint8_t>(y_grid, x_grid) > 127)
                continue;
            // Else lets add it!
            grid_2d_close0.at<uint8_t>(y_grid, x_grid) = 255;
            kpts0_new.push_back(kpt);
            pts0_new.push_back(kpt.pt);
        }

        std::vector<cv::KeyPoint> kpts1_new;
        std::vector<cv::Point2f> pts1_new;
        kpts1_new = kpts0_new;
        pts1_new = pts0_new;

        // If we have points, do KLT tracking to get the valid projections into the right image
        if (!pts0_new.empty()) {

            // Do our KLT tracking from the left to the right frame of reference
            // NOTE: we have a pretty big window size here since our projection might be bad
            // NOTE: but this might cause failure in cases of repeated textures (eg. checkerboard)
            std::vector<uchar> mask;
            cv::TermCriteria term_crit =
                cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
            xingji::sensing::FrameTimer match(timing, &xingji::sensing::FramePerformance::stereo_match_ms,
                                              "stereo_match");
            if (guided) {
                std::vector<size_t> indices;
                std::vector<cv::Point2f> src, dst;
                mask.assign(pts0_new.size(), 0);
                for (size_t i = 0; i < pts0_new.size(); ++i) {
                    cv::Point2f seed;
                    if (!stereo_seed(R, t, *left, *right, img0pyr.front(), img1pyr.front(), pts0_new[i],
                                     seed))
                        continue;
                    indices.push_back(i);
                    src.push_back(pts0_new[i]);
                    dst.push_back(seed);
                }
                if (!src.empty()) {
                    const auto seeds = dst;
                    std::vector<uchar> valid;
                    detail::sparse_flow(img0pyr, img1pyr, src, dst, valid, cv::noArray(), win_size, 1,
                                        term_crit, cv::OPTFLOW_USE_INITIAL_FLOW);
                    for (size_t j = 0; j < indices.size(); ++j) {
                        pts1_new[indices[j]] = dst[j];
                        mask[indices[j]] = valid[j] && cv::norm(dst[j] - seeds[j]) <= 3;
                    }
                }
            } else {
                detail::sparse_flow(img0pyr, img1pyr, pts0_new, pts1_new, mask, cv::noArray(), win_size,
                                    pyr_levels, term_crit, cv::OPTFLOW_USE_INITIAL_FLOW);
            }
            match.stop();
#ifdef XINGJI_REPLAY
            xingji::diagnostics::MatchProbe::current().observe(img0pyr, img1pyr, pts0_new, pts1_new, mask,
                                                               win_size, pyr_levels, term_crit);
#endif

            // Loop through and record only ones that are valid
            for (size_t i = 0; i < pts0_new.size(); i++) {

                // Check to see if the feature is out of bounds (oob) in either image
                bool oob_left = ((int)pts0_new.at(i).x < 0 || (int)pts0_new.at(i).x >= img0pyr.at(0).cols ||
                                 (int)pts0_new.at(i).y < 0 || (int)pts0_new.at(i).y >= img0pyr.at(0).rows);
                bool oob_right = ((int)pts1_new.at(i).x < 0 || (int)pts1_new.at(i).x >= img1pyr.at(0).cols ||
                                  (int)pts1_new.at(i).y < 0 || (int)pts1_new.at(i).y >= img1pyr.at(0).rows);

                // Check to see if it there is already a feature in the right image at this location
                //  1) If this is not already in the right image, then we should treat it as a stereo
                //  2) Otherwise we will treat this as just a monocular track of the feature
                // TODO: we should check to see if we can combine this new feature and the one in the right
                // TODO: seems if reject features which overlay with right features already we have very poor tracking perf
                bool stereo_ok = !oob_left && !oob_right && mask[i] == 1;
                if (stereo_ok && left) {
                    const double px = epipolar_px(E, right->get_K(), left->undistort_cv(pts0_new[i]),
                                                  right->undistort_cv(pts1_new[i]));
                    stereo_ok = px <= 2.0;
                    if (timing) {
                        ++timing->stereo_new_checked;
                        timing->stereo_new_rejected += !stereo_ok;
                    }
                }
                if (stereo_ok) {
                    // update the uv coordinates
                    kpts0_new.at(i).pt = pts0_new.at(i);
                    kpts1_new.at(i).pt = pts1_new.at(i);
                    // append the new uv coordinate
                    pts0.push_back(kpts0_new.at(i));
                    pts1.push_back(kpts1_new.at(i));
                    // move id forward and append this new point
                    size_t temp = ++id_counter;
                    ids0.push_back(temp);
                    ids1.push_back(temp);
                } else if (!oob_left) {
                    // update the uv coordinates
                    kpts0_new.at(i).pt = pts0_new.at(i);
                    // append the new uv coordinate
                    pts0.push_back(kpts0_new.at(i));
                    // move id forward and append this new point
                    size_t temp = ++id_counter;
                    ids0.push_back(temp);
                }
            }
        }
    }

    // RIGHT: Now summarise the number of tracks in the right image
    // RIGHT: We will try to extract some monocular features if we have the room
    // RIGHT: This will also remove features if there are multiple in the same location
    cv::Size size_close1((int)((float)img1pyr.at(0).cols / (float)min_px_dist),
                         (int)((float)img1pyr.at(0).rows / (float)min_px_dist));
    cv::Mat grid_2d_close1 = cv::Mat::zeros(size_close1, CV_8UC1);
    float size_x1 = (float)img1pyr.at(0).cols / (float)grid_x;
    float size_y1 = (float)img1pyr.at(0).rows / (float)grid_y;
    cv::Size size_grid1(grid_x, grid_y); // width x height
    cv::Mat grid_2d_grid1 = cv::Mat::zeros(size_grid1, CV_8UC1);
    cv::Mat mask1_updated = mask0.clone();
    it0 = pts1.begin();
    it1 = ids1.begin();
    while (it0 != pts1.end()) {
        // Get current left keypoint, check that it is in bounds
        cv::KeyPoint kpt = *it0;
        int x = (int)kpt.pt.x;
        int y = (int)kpt.pt.y;
        int edge = 10;
        if (x < edge || x >= img1pyr.at(0).cols - edge || y < edge || y >= img1pyr.at(0).rows - edge) {
            it0 = pts1.erase(it0);
            it1 = ids1.erase(it1);
            continue;
        }
        // Calculate mask coordinates for close points
        int x_close = (int)(kpt.pt.x / (float)min_px_dist);
        int y_close = (int)(kpt.pt.y / (float)min_px_dist);
        if (x_close < 0 || x_close >= size_close1.width || y_close < 0 || y_close >= size_close1.height) {
            it0 = pts1.erase(it0);
            it1 = ids1.erase(it1);
            continue;
        }
        // Calculate what grid cell this feature is in
        int x_grid = std::floor(kpt.pt.x / size_x1);
        int y_grid = std::floor(kpt.pt.y / size_y1);
        if (x_grid < 0 || x_grid >= size_grid1.width || y_grid < 0 || y_grid >= size_grid1.height) {
            it0 = pts1.erase(it0);
            it1 = ids1.erase(it1);
            continue;
        }
        // Check if this keypoint is near another point
        // NOTE: if it is *not* a stereo point, then we will not delete the feature
        // NOTE: this means we might have a mono and stereo feature near each other, but that is ok
        bool is_stereo = (std::find(ids0.begin(), ids0.end(), *it1) != ids0.end());
        if (grid_2d_close1.at<uint8_t>(y_close, x_close) > 127 && !is_stereo) {
            it0 = pts1.erase(it0);
            it1 = ids1.erase(it1);
            continue;
        }
        // Now check if it is in a mask area or not
        // NOTE: mask has max value of 255 (white) if it should be
        if (mask1.at<uint8_t>(y, x) > 127) {
            it0 = pts1.erase(it0);
            it1 = ids1.erase(it1);
            continue;
        }
        // Else we are good, move forward to the next point
        grid_2d_close1.at<uint8_t>(y_close, x_close) = 255;
        if (grid_2d_grid1.at<uint8_t>(y_grid, x_grid) < 255) {
            grid_2d_grid1.at<uint8_t>(y_grid, x_grid) += 1;
        }
        // Append this to the local mask of the image
        if (x - min_px_dist >= 0 && x + min_px_dist < img1pyr.at(0).cols && y - min_px_dist >= 0 &&
            y + min_px_dist < img1pyr.at(0).rows) {
            cv::Point pt1(x - min_px_dist, y - min_px_dist);
            cv::Point pt2(x + min_px_dist, y + min_px_dist);
            cv::rectangle(mask1_updated, pt1, pt2, cv::Scalar(255), -1);
        }
        it0++;
        it1++;
    }

    // RIGHT: if we need features we should extract them in the current frame
    // RIGHT: note that we don't track them to the left as we already did left->right tracking above
    int num_featsneeded_1 = num_features - (int)pts1.size();
    if (num_featsneeded_1 > std::min(20, (int)(min_feat_percent * num_features))) {

        // This is old extraction code that would extract from the whole image
        // This can be slow as this will recompute extractions for grid areas that we have max features already
        // std::vector<cv::KeyPoint> pts1_ext;
        // FastGridDetector::perform_griding(img1pyr.at(0), mask1_updated, pts1_ext, num_features, grid_x, grid_y, threshold, true);

        // We also check a downsampled mask such that we don't extract in areas where it is all masked!
        cv::Mat mask1_grid;
        cv::resize(mask1, mask1_grid, size_grid1, 0.0, 0.0, cv::INTER_NEAREST);

        // Create grids we need to extract from and then extract our features (use fast with griding)
        int num_features_grid = (int)((double)num_features / (double)(grid_x * grid_y)) + 1;
        int num_features_grid_req = std::max(1, (int)(min_feat_percent * num_features_grid));
        std::vector<std::pair<int, int>> valid_locs;
        for (int x = 0; x < grid_2d_grid1.cols; x++) {
            for (int y = 0; y < grid_2d_grid1.rows; y++) {
                if ((int)grid_2d_grid1.at<uint8_t>(y, x) < num_features_grid_req &&
                    (int)mask1_grid.at<uint8_t>(y, x) != 255) {
                    valid_locs.emplace_back(x, y);
                }
            }
        }
        std::vector<cv::KeyPoint> pts1_ext;
        CellDetector::perform_griding(img1pyr.at(0), mask1_updated, valid_locs, pts1_ext, num_features,
                                      grid_x, grid_y, threshold, true);
        if (timing)
            timing->detected_features += pts1_ext.size();

        // Now, reject features that are close a current feature
        for (auto& kpt : pts1_ext) {
            // Check that it is in bounds
            int x_grid = (int)(kpt.pt.x / (float)min_px_dist);
            int y_grid = (int)(kpt.pt.y / (float)min_px_dist);
            if (x_grid < 0 || x_grid >= size_close1.width || y_grid < 0 || y_grid >= size_close1.height)
                continue;
            // See if there is a point at this location
            if (grid_2d_close1.at<uint8_t>(y_grid, x_grid) > 127)
                continue;
            // Else lets add it!
            pts1.push_back(kpt);
            size_t temp = ++id_counter;
            ids1.push_back(temp);
            grid_2d_close1.at<uint8_t>(y_grid, x_grid) = 255;
        }
    }
}

void OpticalFlowTracker::match_tracks(const std::vector<cv::Mat>& img0pyr,
                                      const std::vector<cv::Mat>& img1pyr, std::vector<cv::KeyPoint>& kpts0,
                                      std::vector<cv::KeyPoint>& kpts1, size_t id0, size_t id1,
                                      std::vector<uchar>& mask_out, bool filter_failed_lk,
                                      const Eigen::Matrix3d* rotation, double* rotation_gate,
                                      double* lane_flow_ms, double* lane_geometry_ms, bool persistently_weak,
                                      TrackingStats::Eye* trace, bool guided, bool warp_patch,
                                      bool startup_backlog) {

    // We must have equal vectors
    assert(kpts0.size() == kpts1.size());

    // Return if we don't have any points
    if (kpts0.empty() || kpts1.empty())
        return;

    // Convert keypoints into points (stupid opencv stuff)
    std::vector<cv::Point2f> pts0, pts1;
    for (size_t i = 0; i < kpts0.size(); i++) {
        pts0.push_back(kpts0.at(i).pt);
        pts1.push_back(kpts1.at(i).pt);
    }

    // If we don't have enough points for ransac just return empty
    // We set the mask to be all zeros since all points failed RANSAC
    if (pts0.size() < 10) {
        for (size_t i = 0; i < pts0.size(); i++)
            mask_out.push_back((uchar)0);
        return;
    }

    // Now do KLT tracking to get the valid new points
    std::vector<uchar> mask_klt;
    // The manager supplies a short-horizon gyro seed. Without it the unmodelled
    // translation and search displacement can be larger, so retain full LK support.
    const bool has_rotation = rotation && filter_failed_lk;
    const auto window = has_rotation && !guided ? cv::Size(9, 9) : win_size;
    const int levels = has_rotation ? std::min(3, pyr_levels) : pyr_levels;
    cv::TermCriteria term_crit(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, has_rotation ? 12 : 30,
                               has_rotation ? 0.03 : 0.01);
    const auto flow_start = lane_flow_ms ? FramePerformance::Clock::now() : FramePerformance::Time{};
    if (warp_patch && has_rotation) {
        mask_klt.resize(pts0.size());
        auto& camera = *camera_calib.at(id0);
        // Fixed intrinsics and immutable pyramids. Each eye owns its worker and
        // writes disjoint point/mask entries. Join before compacting for RANSAC.
        auto patches = [&](size_t first, size_t end) {
            for (size_t i = first; i < end; ++i)
                mask_klt[i] = detail::track_rotation_patch(camera, *rotation, img0pyr, img1pyr, pts0[i],
                                                           pts1[i], levels);
        };
        if (pts0.size() >= 32 && cv::getNumThreads() >= 4) {
            static thread_local StereoPartner patch_worker;
            const size_t mid = pts0.size() / 2;
            patch_worker.both([&](const cv::Range& part) {
                if (part.start == 0)
                    patches(0, mid);
                else
                    patches(mid, pts0.size());
            });
        } else {
            patches(0, pts0.size());
        }
    } else {
        detail::sparse_flow(img0pyr, img1pyr, pts0, pts1, mask_klt, cv::noArray(), window, levels, term_crit,
                            cv::OPTFLOW_USE_INITIAL_FLOW);
    }
    if (guided) {
        auto back = pts0;
        std::vector<uchar> reverse;
        detail::sparse_flow(img1pyr, img0pyr, pts1, back, reverse, cv::noArray(), window, 1, term_crit,
                            cv::OPTFLOW_USE_INITIAL_FLOW);
        for (size_t i = 0; i < pts0.size(); ++i)
            mask_klt[i] = mask_klt[i] && reverse[i] && cv::norm(back[i] - pts0[i]) <= 1.5;
    }

    if (trace)
        trace->lk =
            static_cast<int>(std::count_if(mask_klt.begin(), mask_klt.end(), [](uchar x) { return x != 0; }));
    if (lane_flow_ms)
        *lane_flow_ms = FramePerformance::ms(flow_start, std::chrono::steady_clock::now());
    // Preserve the original bootstrap samples when caught up. During a startup
    // backlog spend the smaller RANSAC budget on LK survivors only. Failed LK
    // matches can never be accepted, including on the original bootstrap path.
    const bool catch_up = !filter_failed_lk && startup_backlog;
    std::vector<size_t> valid_indices;
    std::vector<cv::Point2f> pts0_n, pts1_n;
    valid_indices.reserve(pts0.size());
    pts0_n.reserve(pts0.size());
    pts1_n.reserve(pts0.size());
    for (size_t i = 0; i < mask_klt.size(); ++i) {
        if ((filter_failed_lk || catch_up) && !mask_klt[i])
            continue;
        valid_indices.push_back(i);
        pts0_n.push_back(pts0[i]);
        pts1_n.push_back(pts1[i]);
    }

    const size_t offset = mask_out.size();
    mask_out.resize(offset + pts0.size(), 0);
    if (valid_indices.size() >= 10) {
        detail::normalize_points(*camera_calib.at(id0), pts0_n);
        detail::normalize_points(*camera_calib.at(id1), pts1_n);
        const auto& K0 = camera_calib.at(id0)->get_K();
        const auto& K1 = camera_calib.at(id1)->get_K();
        const double max_focallength = std::max(std::max(K0(0, 0), K0(1, 1)), std::max(K1(0, 0), K1(1, 1)));
        // In static/rotation-dominated views translation is poorly constrained. If
        // EVERY LK survivor agrees with the independently integrated gyro rotation
        // to half a focal-scaled pixel, there is no need to fit a fundamental matrix.
        // A single inconsistent ray forces the usual robust fit for the entire set.
        bool rotation_verified = filter_failed_lk && rotation;
        const double tol2 = 0.25 / (max_focallength * max_focallength);
        for (size_t j = 0; rotation_verified && j < valid_indices.size(); ++j) {
            Eigen::Vector3d ray = (*rotation) * Eigen::Vector3d(pts0_n[j].x, pts0_n[j].y, 1.);
            rotation_verified =
                ray.z() > 0 &&
                (ray.hnormalized() - Eigen::Vector2d(pts1_n[j].x, pts1_n[j].y)).squaredNorm() <= tol2;
        }
        if (rotation_verified) {
            for (auto i : valid_indices)
                mask_out[offset + i] = 1;
            if (rotation_gate)
                *rotation_gate = 1.;
        } else {
            std::vector<uchar> mask_rsc;
            int method = cv::FM_RANSAC;
            double threshold = 2.0 / max_focallength;
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 5
            if (filter_failed_lk) {
                // USAC's numerical checks expect image-scale coordinates. Isotropic scaling preserves the epipolar geometry.
                for (auto& p : pts0_n)
                    p *= static_cast<float>(max_focallength);
                for (auto& p : pts1_n)
                    p *= static_cast<float>(max_focallength);
                method = cv::USAC_FAST;
                threshold = 2.0;
            }
#endif
            const auto geometry_start =
                lane_geometry_ms ? FramePerformance::Clock::now() : FramePerformance::Time{};
            const bool many_lk_failures =
                3 * (mask_klt.size() - valid_indices.size()) >= valid_indices.size();
            const int iterations =
                catch_up ? 64 : (has_rotation && (persistently_weak || many_lk_failures) ? 128 : 1000);
            const cv::Mat model =
                cv::findFundamentalMat(pts0_n, pts1_n, method, threshold, 0.999, iterations, mask_rsc);
            if (lane_geometry_ms)
                *lane_geometry_ms = FramePerformance::ms(geometry_start, std::chrono::steady_clock::now());
            if (trace)
                trace->ransac = 0; // A fit was attempted; missing model is not a bypass.
            if (!model.empty() && mask_rsc.size() == valid_indices.size()) {
                for (size_t j = 0; j < valid_indices.size(); ++j)
                    mask_out[offset + valid_indices[j]] = mask_klt[valid_indices[j]] && mask_rsc[j];
                if (trace)
                    trace->ransac = static_cast<int>(std::count_if(mask_out.begin() + offset, mask_out.end(),
                                                                   [](uchar x) { return x != 0; }));
            }
        }
    }

    // Copy back the updated positions
    for (size_t i = 0; i < pts0.size(); i++) {
        kpts0.at(i).pt = pts0.at(i);
        kpts1.at(i).pt = pts1.at(i);
    }
}
