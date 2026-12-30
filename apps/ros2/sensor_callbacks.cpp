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
#include "xingji/ros2/ros_bridge.hpp"
#include <iomanip>
#include "xingji/tracking/optical_flow_tracker.hpp"

#include "xingji/pipeline/fusion_engine.hpp"
#include "xingji/filter/imu_integrator.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/diagnostics/frame_console.hpp"
#include "xingji/ros2/drift_console.hpp"
#include <cstdlib>
#include "xingji/model/samples.hpp"

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::fusion;

namespace {
// Match the replay reader's single conversion from integer nanoseconds.
// Adding fractional seconds to an epoch-sized double can change a frame boundary.
double sensor_seconds(const std_msgs::msg::Header& header) {
    return rclcpp::Time(header.stamp).nanoseconds() * 1e-9;
}
} // namespace

void RosBridge::callback_inertial(const sensor_msgs::msg::Imu::SharedPtr msg) {

    const auto start = profile_enabled ? Perf::Clock::now() : Perf::Time{};
    // convert into correct format
    xingji::sensing::InertialSample message;
    message.timestamp = sensor_seconds(msg->header);
    message.wm << msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z;
    message.am << msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z;

    process_inertial(message);
    if (profile_enabled)
        finish_imu_callback(start);
}

void RosBridge::finish_imu_callback(Perf::Time start) {
    std::lock_guard<std::mutex> lock(camera_queue_mtx);
    max_imu_callback_ms = std::max(max_imu_callback_ms, Perf::ms(start, Perf::Clock::now()));
    if (last_imu_start != Perf::Time{})
        max_imu_interarrival_ms = std::max(max_imu_interarrival_ms, Perf::ms(last_imu_start, start));
    last_imu_start = start;
    ++imu_callbacks;
}

void RosBridge::process_inertial(const xingji::sensing::InertialSample& message) {
    if (ordered) {
        std::lock_guard<std::mutex> lock(camera_queue_mtx);
        if (ordered_stop)
            return;
        if (!incident_dir.empty()) {
            if (incident_imu.size() == 2048)
                incident_imu.pop_front();
            incident_imu.push_back(message);
        }
        if (message.timestamp <= newest_imu)
            return ordered_fault("non-increasing IMU timestamp");
        if (newest_imu >= 0) {
            largest_imu_gap = std::max(largest_imu_gap, message.timestamp - newest_imu);
            if (cam_count > 0 && message.timestamp - newest_imu > 0.020)
                return ordered_fault("IMU gap above 20 ms");
        }
        const bool first_imu = newest_imu < 0;
        newest_imu = message.timestamp;
        if (profile_enabled) {
            for (auto& p : pending_profile) {
                if (p.timestamp + coverage_offset > newest_imu)
                    break;
                if (p.covered == Perf::Time{})
                    p.covered = Perf::Clock::now();
            }
        }
        if (imu_queue.size() >= 2048) {
            if (cam_count != 0)
                return ordered_fault("IMU buffer full; camera stalled");
            if (profile_enabled)
                imu_arrivals.pop_front();
            imu_queue.pop_front(); // bounded pre-roll before camera startup
        }
        ++imu_count;
        imu_queue.push_back(message);
        if (first_imu && pipeline_preparation) {
            // The prep worker waits for first IMU, so it cannot own this FIFO head yet.
            // Only remove exposures strictly older than all available IMU measurements.
            size_t uncovered = 0;
            while (!camera_queue.empty() &&
                   camera_queue.front().timestamp + coverage_offset < message.timestamp) {
                camera_queue.pop_front();
                if (profile_enabled)
                    pending_profile.pop_front();
                ++uncovered;
            }
            if (uncovered)
                RCLCPP_INFO(_node->get_logger(),
                            XINGJI_TEXT("ordered: %zu startup pairs before first IMU stamp",
                                        "【启动】有 %zu 对图像早于首条惯性数据。"),
                            uncovered);
            prepare_ready.notify_one();
        }
        if (profile_enabled)
            imu_arrivals.push_back(Perf::Clock::now());
        ready.notify_one();
        return;
    }
    // send it to our VIO system
    _app->ingest_imu(message);

    // If the processing queue is currently active / running just return so we can keep getting measurements
    // Otherwise create a second thread to do our update in an async manor
    if (thread_update_running)
        return;
    thread_update_running = true;
    std::thread thread([this, timestamp = message.timestamp] {
        // Lock on the queue (prevents new images from appending)
        std::lock_guard<std::mutex> lck(camera_queue_mtx);

        // Count how many unique image streams
        std::map<int, bool> unique_cam_ids;
        for (const auto& cam_msg : camera_queue) {
            unique_cam_ids[cam_msg.sensor_ids.at(0)] = true;
        }

        // If we do not have enough unique cameras then we need to wait
        // We should wait till we have one of each camera to ensure we propagate in the correct order
        auto params = _app->get_params();
        size_t num_unique_cameras =
            (params.state_options.num_cameras == 2) ? 1 : params.state_options.num_cameras;
        if (unique_cam_ids.size() == num_unique_cameras) {

            // Loop through our queue and see if we are able to process any of our camera measurements
            // We are able to process if we have at least one IMU measurement greater than the camera time
            double timestamp_imu_inC = timestamp - _app->get_state()->_calib_dt_CAMtoIMU->value()(0);
            while (!camera_queue.empty() && camera_queue.at(0).timestamp < timestamp_imu_inC) {
                auto rT0_1 = boost::posix_time::microsec_clock::local_time();
                double update_dt = 100.0 * (timestamp_imu_inC - camera_queue.at(0).timestamp);
                _app->process_images(camera_queue.at(0));
                if (_app->initialized()) {
                    const double stamp = camera_queue.front().timestamp;
                    publish_state(stamp, stamp + _app->get_state()->_calib_dt_CAMtoIMU->value()(0));
                }
                camera_queue.pop_front();
                auto rT0_2 = boost::posix_time::microsec_clock::local_time();
                double time_total = (rT0_2 - rT0_1).total_microseconds() * 1e-6;
                PRINT_INFO(BLUE "[TIME]: %.4f seconds total (%.1f hz, %.2f ms behind)\n" RESET, time_total,
                           1.0 / time_total, update_dt);
            }
        }
        thread_update_running = false;
    });

    // If we are single threaded, then run single threaded
    // Otherwise detach this thread so it runs in the background!
    if (!_app->get_params().use_multi_threading_subs) {
        thread.join();
    } else {
        thread.detach();
    }
}

void RosBridge::callback_monocular(const sensor_msgs::msg::Image::SharedPtr msg0, int cam_id0) {

    // Check if we should drop this image
    const double timestamp = sensor_seconds(msg0->header);
    double time_delta = 1.0 / _app->get_params().track_frequency;
    if (camera_last_timestamp.find(cam_id0) != camera_last_timestamp.end() &&
        timestamp < camera_last_timestamp.at(cam_id0) + time_delta) {
        return;
    }
    camera_last_timestamp[cam_id0] = timestamp;

    // Get the image
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
        cv_ptr = cv_bridge::toCvShare(msg0, sensor_msgs::image_encodings::MONO8);
    } catch (cv_bridge::Exception& e) {
        PRINT_ERROR(XINGJI_TEXT("cv_bridge exception: %s", "图像格式转换异常：%s"), e.what());
        return;
    }

    // Create the measurement
    xingji::sensing::ImageBatch message;
    message.timestamp = timestamp;
    message.sensor_ids.push_back(cam_id0);
    message.images.push_back(cv_ptr->image.clone());

    // Load the mask if we are using it, else it is empty
    // TODO: in the future we should get this from external pixel segmentation
    if (_app->get_params().use_mask) {
        message.masks.push_back(_app->get_params().masks.at(cam_id0));
    } else {
        message.masks.push_back(cv::Mat::zeros(cv_ptr->image.rows, cv_ptr->image.cols, CV_8UC1));
    }

    // append it to our queue of images
    std::lock_guard<std::mutex> lck(camera_queue_mtx);
    camera_queue.push_back(message);
    std::sort(camera_queue.begin(), camera_queue.end());
}

void RosBridge::callback_stereo(const sensor_msgs::msg::Image::ConstSharedPtr msg0,
                                const sensor_msgs::msg::Image::ConstSharedPtr msg1, int cam_id0,
                                int cam_id1) {

    const auto pair_callback = profile_enabled ? Perf::Clock::now() : Perf::Time{};

    // Check if we should drop this image
    const double timestamp = sensor_seconds(msg0->header);
    if (ordered) {
        if (ordered_stop.load(std::memory_order_relaxed))
            return;
        // Full-rate X5 mode: all valid pairs proceed to the bounded FIFO. Keep the
        // original token budget only for explicitly sub-30-Hz configurations.
        const double target = _app->get_params().track_frequency;
        const double right = sensor_seconds(msg1->header);
        if (std::abs(right - timestamp) > 0.001) {
            ++skew_skips;
            return;
        }
        if (prev_pair_time >= 0) {
            if (timestamp <= prev_pair_time) {
                std::lock_guard<std::mutex> lock(camera_queue_mtx);
                return ordered_fault("non-increasing stereo stamp");
            }
            if (target < 30.)
                cam_tokens = std::min(3., cam_tokens + (timestamp - prev_pair_time) * target);
        }
        prev_pair_time = timestamp;
        if (target < 30.) {
            if (cam_tokens < 1.) {
                ++rate_skips;
                return;
            }
            cam_tokens -= 1.;
        }
    } else {
        double time_delta = 1.0 / _app->get_params().track_frequency;
        if (camera_last_timestamp.find(cam_id0) != camera_last_timestamp.end() &&
            timestamp < camera_last_timestamp.at(cam_id0) + time_delta)
            return;
        camera_last_timestamp[cam_id0] = timestamp;
    }

    Perf row;
    auto* profile = profile_enabled ? &row : nullptr;
    if (profile) {
        auto receipt = [&](int eye, int64_t ns) {
            const auto& recent = eye_input[eye].receipts;
            const auto found = std::find_if(recent.rbegin(), recent.rend(),
                                            [&](const auto& entry) { return entry.first == ns; });
            return found == recent.rend() ? Perf::Time{} : found->second;
        };
        const auto left = receipt(0, rclcpp::Time(msg0->header.stamp).nanoseconds());
        const auto right = receipt(1, rclcpp::Time(msg1->header.stamp).nanoseconds());
        auto seconds = [](Perf::Time time) {
            return time == Perf::Time{} ? -1.0
                                        : std::chrono::duration<double>(time.time_since_epoch()).count();
        };
        row.left_callback_mono_s = seconds(left);
        row.right_callback_mono_s = seconds(right);
        row.pair_callback_mono_s = seconds(pair_callback);
        row.stereo_sync_wait_ms = left == Perf::Time{} || right == Perf::Time{}
                                      ? -1.0
                                      : Perf::ms(std::max(left, right), pair_callback);
        row.stereo_arrival_skew_ms =
            left == Perf::Time{} || right == Perf::Time{} ? -1.0 : std::abs(Perf::ms(left, right));
    }
    xingji::sensing::FrameTimer convert(profile, &Perf::convert_ms);
    // Get the image
    cv_bridge::CvImageConstPtr cv_ptr0;
    try {
        cv_ptr0 = cv_bridge::toCvShare(msg0, sensor_msgs::image_encodings::MONO8);
    } catch (cv_bridge::Exception& e) {
        PRINT_ERROR(XINGJI_TEXT("cv_bridge exception: %s", "图像格式转换异常：%s"), e.what());
        return;
    }

    // Get the image
    cv_bridge::CvImageConstPtr cv_ptr1;
    try {
        cv_ptr1 = cv_bridge::toCvShare(msg1, sensor_msgs::image_encodings::MONO8);
    } catch (cv_bridge::Exception& e) {
        PRINT_ERROR(XINGJI_TEXT("cv_bridge exception: %s", "图像格式转换异常：%s"), e.what());
        return;
    }

    convert.stop();
    xingji::sensing::FrameTimer copy(profile, &Perf::copy_ms);
    // Create the measurement
    xingji::sensing::ImageBatch message;
    message.timestamp = timestamp;
    message.sensor_ids.push_back(cam_id0);
    message.sensor_ids.push_back(cam_id1);
    // BGR8 -> MONO8 conversion allocated an OpenCV-owned output. Its Mat
    // reference keeps those pixels alive. Shared MONO8 may alias the ROS message
    // instead, so keep the owning clone for it and all other source encodings.
    auto own_gray = [](const auto& src, const cv_bridge::CvImageConstPtr& gray) -> cv::Mat {
        if (src->encoding == sensor_msgs::image_encodings::BGR8 && gray->image.u)
            return gray->image;
        return gray->image.clone();
    };
    message.images.push_back(own_gray(msg0, cv_ptr0));
    message.images.push_back(own_gray(msg1, cv_ptr1));

    copy.stop();
    // Load the mask if we are using it, else it is empty
    // TODO: in the future we should get this from external pixel segmentation
    if (_app->get_params().use_mask) {
        message.masks.push_back(_app->get_params().masks.at(cam_id0));
        message.masks.push_back(_app->get_params().masks.at(cam_id1));
    } else {
        for (int eye = 0; eye < 2; ++eye) {
            const auto size = message.images[eye].size();
            if (unmasked_eye[eye].size() != size)
                unmasked_eye[eye] = cv::Mat::zeros(size, CV_8U);
            message.masks.push_back(unmasked_eye[eye]);
        }
    }

    // append it to our queue of images
    std::lock_guard<std::mutex> lck(camera_queue_mtx);
    if (ordered) {
        if (ordered_stop)
            return;
        if (!incident_dir.empty()) {
            if (incident_pairs.size() == 96)
                incident_pairs.pop_front();
            incident_pairs.push_back({rclcpp::Time(msg0->header.stamp).nanoseconds(),
                                      rclcpp::Time(msg1->header.stamp).nanoseconds(), message.images[0],
                                      message.images[1]});
        }
        // DDS discovery can bring the camera online before the first IMU sample.
        // Hold a bounded startup window until its measurement-time coverage is known.
        if (!camera_queue.empty() && backlog_policy.expired(timestamp - camera_queue.front().timestamp))
            return ordered_fault("stereo backlog exceeded time limit");
        // The IMU FIFO is untouched. The estimator consumes the complete
        // interval through the next retained image, including skipped times.
        if (const auto i = backlog_policy.redundant(camera_queue, newest_imu - coverage_offset)) {
            camera_queue.erase(camera_queue.begin() + i);
            if (profile_enabled)
                pending_profile.erase(pending_profile.begin() + i);
            backlog_policy.dropped();
        }
        if (newest_imu < 0) {
            if (camera_queue.size() >= 64)
                return ordered_fault("no IMU during stereo startup");
        } else {
            const double span = camera_queue.empty() ? 0. : timestamp - camera_queue.front().timestamp;
            if (!backlog_policy.can_enqueue(camera_queue.size(), span, timestamp + coverage_offset - newest_imu))
                return ordered_fault("stereo queue full; worker overloaded");
        }
        if (profile_enabled) {
            row.rx_tid = Perf::tid();
            row.rx_cpu = Perf::cpu();
            row.timestamp = timestamp;
            row.enqueued = Perf::Clock::now();
            if (timestamp + coverage_offset <= newest_imu)
                row.covered = row.enqueued;
            pending_profile.push_back(row);
        }
        newest_cam = timestamp;
        ++cam_count;
        camera_queue.emplace_back(std::move(message));
        max_depth = std::max(max_depth, camera_queue.size());
        prepare_ready.notify_one();
        ready.notify_one();
        return;
    }
    camera_queue.push_back(message);
    std::sort(camera_queue.begin(), camera_queue.end());
}

RosBridge::~RosBridge() {
    stop_ordered();
}
