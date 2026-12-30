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

#pragma once

#include <chrono>
#include "xingji/tracking/image_tracker.hpp"
#include "xingji/diagnostics/tracking_stats.hpp"

namespace xingji::sensing {

class ContrastController;

// Private to a single FIFO camera measurement; never contains filter or track state.
struct PreparedStereoFrame {
    std::vector<Eigen::Matrix3d> rotations; // optional previous-to-current camera bearing rotations
    Eigen::Matrix3d essential =
        Eigen::Matrix3d::Zero(); // left-to-right stereo geometry in normalized coordinates
    bool have_stereo_geometry = false;
    bool startup_backlog = false;
    // Only the live worker has a deadline. Offline replay uses sensor time alone.
    std::chrono::steady_clock::time_point deadline{};
    bool guided_repair = false, catch_up = false;
    size_t stereo_pairs = 0;
    bool filter_stereo = false;
    bool recover_stereo = false;
    bool rotation_patch = false;
    bool turn_recovery = false;
    int turn_quota = 0;
    bool guided_recovery = false;
    bool bidirectional_recovery = false;
    Eigen::Matrix3d R_left_to_right = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t_left_to_right = Eigen::Vector3d::Zero();
    double raw_weight = 0;
    std::vector<cv::Mat> gray;
    std::vector<std::vector<cv::Mat>> pyramids;
};

/**
 * @brief KLT tracking of features.
 *
 * This is the implementation of a KLT visual frontend for tracking sparse features.
 * We can track either monocular cameras across time (temporally) along with
 * stereo cameras which we also track across time (temporally) but track from left to right
 * to find the stereo correspondence information also.
 * This uses the [calcOpticalFlowPyrLK](https://github.com/opencv/opencv/blob/master/modules/video/src/lkpyramid.cpp)
 * OpenCV function to do the KLT tracking.
 */
class OpticalFlowTracker : public ImageTracker {

public:
    /**
   * @brief Public constructor with configuration variables
   * @param cameras camera calibration object which has all camera intrinsics in it
   * @param numfeats number of features we want want to track (i.e. track 200 points from frame to frame)
   * @param numaruco the max id of the arucotags, so we ensure that we start our non-auroc features above this value
   * @param stereo if we should do stereo feature tracking or binocular
   * @param histmethod what type of histogram pre-processing should be done (histogram eq?)
   * @param fast_threshold FAST detection threshold
   * @param gridx size of grid in the x-direction / u-direction
   * @param gridy size of grid in the y-direction / v-direction
   * @param minpxdist features need to be at least this number pixels away from each other
   */
    explicit OpticalFlowTracker(std::unordered_map<size_t, std::shared_ptr<CameraModel>> cameras,
                                int numfeats, int numaruco, bool stereo, HistogramMethod histmethod,
                                int fast_threshold, int gridx, int gridy, int minpxdist)
        : ImageTracker(cameras, numfeats, numaruco, stereo, histmethod), threshold(fast_threshold),
          grid_x(gridx), grid_y(gridy), min_px_dist(minpxdist) {}

    /**
   * @brief Process a new image
   * @param message Contains our timestamp, images, and camera ids
   */
    void track_images(const ImageBatch& message) override { track_images(message, false); }

    /// Use the original full-set geometric fit during bootstrap; the mode is local to this frame.
    void prepare(const ImageBatch& message, PreparedStereoFrame& out, bool parallel_stereo = false,
                 ContrastController* equalization = nullptr) const;
    void track_images(const ImageBatch& message, bool filter_failed_lk,
                      PreparedStereoFrame* prepared = nullptr);

protected:
    struct ReplenishLane;
    std::shared_ptr<ReplenishLane> replenish_lane; // ordered, single stereo pair only
    unsigned int weak_stereo_frames = 0;           // updated only by the serial stereo tracker
    struct RecoveryTrack {
        size_t age = 0, last_attempt = 0;
    };
    std::unordered_map<size_t, RecoveryTrack> recovery_tracks;
    size_t recovery_frame = 0;
    size_t previous_pairs = 0;
    bool recovering = false;
    int sparse_turns = 0, turn_hold = 0;
    /**
   * @brief Process a new monocular image
   * @param message Contains our timestamp, images, and camera ids
   * @param msg_id the camera index in message data vector
   */
    void track_mono(const ImageBatch& message, size_t msg_id, bool filter_failed_lk);

    /**
   * @brief Process new stereo pair of images
   * @param message Contains our timestamp, images, and camera ids
   * @param msg_id_left first image index in message data vector
   * @param msg_id_right second image index in message data vector
   */
    double last_ordered_stereo_time = -1.0;
    void track_pair(const ImageBatch& message, size_t msg_id_left, size_t msg_id_right, bool filter_failed_lk,
                    PreparedStereoFrame& prepared, bool ordered_pipeline);
    void recover_stereo(const ImageBatch& message, const PreparedStereoFrame& prepared,
                        std::vector<cv::KeyPoint>& left, std::vector<size_t>& left_ids,
                        std::vector<cv::KeyPoint>& right, std::vector<size_t>& right_ids);
    void recover_eye(const ImageBatch& message, const PreparedStereoFrame& prepared, size_t source,
                     const std::vector<cv::KeyPoint>& src, const std::vector<size_t>& src_ids,
                     std::vector<cv::KeyPoint>& dst, std::vector<size_t>& dst_ids,
                     const std::vector<size_t>& candidates, size_t& pairs, size_t target);

    /**
   * @brief Detects new features in the current image
   * @param img0pyr image we will detect features on (first level of pyramid)
   * @param mask0 mask which has what ROI we do not want features in
   * @param pts0 vector of currently extracted keypoints in this image
   * @param ids0 vector of feature ids for each currently extracted keypoint
   *
   * Given an image and its currently extracted features, this will try to add new features if needed.
   * Will try to always have the "max_features" being tracked through KLT at each timestep.
   * Passed images should already be grayscaled.
   */
    void replenish_mono(const std::vector<cv::Mat>& img0pyr, const cv::Mat& mask0,
                        std::vector<cv::KeyPoint>& pts0, std::vector<size_t>& ids0);

    /**
   * @brief KLT track between two images, and do RANSAC afterwards
   * @param img0pyr starting image pyramid
   * @param img1pyr image pyramid we want to track too
   * @param pts0 starting points
   * @param pts1 points we have tracked
   * @param id0 id of the first camera
   * @param id1 id of the second camera
   * @param mask_out what points had valid tracks
   *
   * This will track features from the first image into the second image.
   * The two point vectors will be of equal size, but the mask_out variable will specify which points are good or bad.
   * If the second vector is non-empty, it will be used as an initial guess of where the keypoints are in the second image.
   */
    void match_tracks(const std::vector<cv::Mat>& img0pyr, const std::vector<cv::Mat>& img1pyr,
                      std::vector<cv::KeyPoint>& pts0, std::vector<cv::KeyPoint>& pts1, size_t id0,
                      size_t id1, std::vector<uchar>& mask_out, bool filter_failed_lk,
                      const Eigen::Matrix3d* rotation = nullptr, double* rotation_gate = nullptr,
                      double* lane_flow_ms = nullptr, double* lane_geometry_ms = nullptr,
                      bool persistently_weak = false, TrackingStats::Eye* trace = nullptr,
                      bool guided = false, bool warp_patch = false, bool startup_backlog = false);

    // Parameters for our FAST grid detector
    int threshold;
    int grid_x;
    int grid_y;

    // Minimum pixel distance to be "far away enough" to be a different extracted feature
    int min_px_dist;

    // How many pyramid levels to track
    int pyr_levels = 5;
    cv::Size win_size = cv::Size(15, 15);

    // Last set of image pyramids
    std::map<size_t, std::vector<cv::Mat>> img_pyramid_last;
    std::map<size_t, cv::Mat> img_curr;
    std::map<size_t, std::vector<cv::Mat>> img_pyramid_curr;
};

} // namespace xingji::sensing
