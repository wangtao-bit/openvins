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

#include <Eigen/StdVector>
#include <algorithm>
#include <atomic>
#include <boost/filesystem.hpp>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>

#include "xingji/pipeline/pipeline_config.hpp"
#include "xingji/motion/stereo_displacement.hpp"
#include "xingji/motion/local_pose_tracker.hpp"
#include "xingji/tracking/contrast_controller.hpp"
#include "xingji/motion/rotation_consistency.hpp"
#include "xingji/motion/observation_monitor.hpp"
#include "xingji/bootstrap/initial_bias_guard.hpp"

namespace xingji::sensing {
struct InertialSample;
struct ImageBatch;
struct PreparedStereoFrame;
class ImageTracker;
class Triangulator;
} // namespace xingji::sensing
namespace xingji::bootstrap {
class Bootstrapper;
} // namespace xingji::bootstrap

namespace xingji::fusion {

class FilterState;
class FilterMath;
class ConstraintUpdate;
class LandmarkUpdate;
class RestUpdate;
class ImuIntegrator;

struct TrackPreview {
    std::map<size_t, cv::Mat> images;
    std::unordered_map<size_t, std::vector<cv::KeyPoint>> points;
    std::unordered_map<size_t, std::vector<size_t>> ids;
    std::string overlay;
    int64_t stamp_ns;
};

/**
 * @brief Core class that manages the entire system
 *
 * This class contains the state and other algorithms needed for the MSCKF to work.
 * We feed in measurements into this class and send them to their respective algorithms.
 * If we have measurements to propagate or update with, this class will call on our state to do that.
 */
class FusionEngine {

public:
    /**
   * @brief Default constructor, will load all configuration variables
   * @param params_ Parameters loaded from either ROS or CMDLINE
   */
    FusionEngine(PipelineConfig& params_);

    /**
   * @brief Feed function for inertial data
   * @param message Contains our timestamp and inertial information
   */
    void ingest_imu(const xingji::sensing::InertialSample& message);

    /**
   * @brief Feed function for camera measurements
   * @param message Contains our timestamp, images, and camera ids
   */
    void process_images(const xingji::sensing::ImageBatch& message,
                        xingji::sensing::PreparedStereoFrame* prepared = nullptr, size_t pending_pairs = 0) {
        process_frontend(message, prepared, pending_pairs);
        if (params.stereo_local_pose && prepared)
            update_local_pose(message, *prepared);
    }

    /// Read by the ordered estimator thread before handing off the immutable pose snapshot.
    const LocalPoseTracker::Output& local_pose() const { return local_tracker.output(); }
    const MotionPoseTracker::Output& travel_pose() const { return travel_tracker.output(); }
    Eigen::Vector4d travel_quaternion() const;
    void prepare_stereo(const xingji::sensing::ImageBatch& message,
                        xingji::sensing::PreparedStereoFrame& out);

    /**
   * @brief Feed function for a synchronized simulated cameras
   * @param timestamp Time that this image was collected
   * @param camids Camera ids that we have simulated measurements for
   * @param feats Raw uv simulated measurements
   */
    void process_simulation(double timestamp, const std::vector<int>& camids,
                            const std::vector<std::vector<std::pair<size_t, Eigen::VectorXf>>>& feats);

    /**
   * @brief Given a state, this will initialize our IMU state.
   * @param imustate State in the MSCKF ordering: [time(sec),q_GtoI,p_IinG,v_IinG,b_gyro,b_accel]
   */
    void seed_inertial_state(Eigen::Matrix<double, 17, 1> imustate);

    /// If we are initialized or not
    bool initialized() { return bootstrap_complete && last_update_time != -1; }

    /// Read between ordered estimator updates only.
    const InitialBiasGuard& startup_bias_report() const { return startup_bias; }
    const StartupBiasRegularization& startup_regularization_report() const { return startup_regularization; }

    /// A stationary update can precede the first multi-clone visual update.
    bool stationary_update_accepted() const { return bootstrap_complete && rest_applied; }

    /// The ordered publisher must not expose a suspended state, even after propagation succeeds.
    int recovery_kind() const { return stationary.recovery_kind(); }
    double prior_speed() const { return propagated_speed; }
    bool pose_valid() const { return stationary.valid(); }

    /// Timestamp that the system was initialized at
    double initialized_time() { return startup_time; }

    /// Accessor for current system parameters
    PipelineConfig get_params() { return params; }

    /// Disable work used only to export loop-closure keyframes (not the MSCKF/SLAM update).
    void disable_loop_export() { export_loop_tracks = false; }

    /// Accessor to get the current state
    std::shared_ptr<FilterState> get_state() { return state; }

    /// Accessor to get the current propagator
    std::shared_ptr<ImuIntegrator> get_propagator() { return propagator; }

    /// Get a nice visualization image of what tracks we have
    cv::Mat render_track_history();

    // Taken between updates by the ordered estimator. Pixels are immutable and shared.
    TrackPreview snapshot_track_preview(int64_t stamp_ns);

    /// Returns 3d SLAM features in the global frame
    std::vector<Eigen::Vector3d> active_landmarks();

    /// Returns 3d ARUCO features in the global frame
    std::vector<Eigen::Vector3d> active_fiducials();

    /// Returns 3d features used in the last update in global frame
    std::vector<Eigen::Vector3d> get_good_features_MSCKF() { return constraint_points; }

    /// Return the image used when projecting the active tracks
    void get_active_image(double& timestamp, cv::Mat& image) {
        timestamp = active_tracks_time;
        image = active_image;
    }

    /// Returns active tracked features in the current frame
    void get_active_tracks(double& timestamp, std::unordered_map<size_t, Eigen::Vector3d>& feat_posinG,
                           std::unordered_map<size_t, Eigen::Vector3d>& feat_tracks_uvd) {
        timestamp = active_tracks_time;
        feat_posinG = active_tracks_posinG;
        feat_tracks_uvd = active_tracks_uvd;
    }

protected:
    bool export_loop_tracks = true;
    /**
   * @brief Given a new set of camera images, this will track them.
   *
   * If we are having stereo tracking, we should call stereo tracking functions.
   * Otherwise we will try to track on each of the images passed.
   *
   * @param message Contains our timestamp, images, and camera ids
   */
    void process_frontend(const xingji::sensing::ImageBatch& message,
                          xingji::sensing::PreparedStereoFrame* prepared, size_t pending_pairs);

    /**
   * @brief This will do the propagation and feature updates to the state
   * @param message Contains our timestamp, images, and camera ids
   */
    void correct_from_tracks(const xingji::sensing::ImageBatch& message, bool filtered_stereo = false);

    /**
   * @brief This function will try to initialize the state.
   *
   * This should call on our initializer and try to init the state.
   * In the future we should call the structure-from-motion code from here.
   * This function could also be repurposed to re-initialize the system after failure.
   *
   * @param message Contains our timestamp, images, and camera ids
   * @return True if we have successfully initialized
   */
    bool attempt_start(const xingji::sensing::ImageBatch& message, size_t pending_pairs);

    /**
   * @brief This function will will re-triangulate all features in the current frame
   *
   * For all features that are currently being tracked by the system, this will re-triangulate them.
   * This is useful for downstream applications which need the current pointcloud of points (e.g. loop closure).
   * This will try to triangulate *all* points, not just ones that have been used in the update.
   *
   * @param message Contains our timestamp, images, and camera ids
   */
    void refresh_track_depths(const xingji::sensing::ImageBatch& message);

    /// Manager parameters
    PipelineConfig params;
    xingji::sensing::ContrastController stereo_equalization;

    /// Our master state object :D
    std::shared_ptr<FilterState> state;

    /// ImuIntegrator of our state
    std::shared_ptr<ImuIntegrator> propagator;

    /// Our sparse feature tracker (klt or descriptor)
    std::shared_ptr<xingji::sensing::ImageTracker> feature_tracker;
    double last_ordered_klt_stamp = -1;
    bool startup_tracking_recovery = false;

    /// Our aruoc tracker
    std::shared_ptr<xingji::sensing::ImageTracker> marker_tracker;

    /// State initializer
    std::shared_ptr<xingji::bootstrap::Bootstrapper> initializer;

    /// Boolean if we are initialized or not
    bool bootstrap_complete = false;
    InitialBiasGuard startup_bias;
    StartupBiasRegularization startup_regularization;

    /// Our MSCKF feature updater
    std::shared_ptr<ConstraintUpdate> constraint_update;

    /// Our SLAM/ARUCO feature updater
    std::shared_ptr<LandmarkUpdate> landmark_update;

    /// Our zero velocity tracker
    std::shared_ptr<RestUpdate> rest_update;

    /// This is the queue of measurement times that have come in since we starting doing initialization
    /// After we initialize, we will want to prop & update to the latest timestamp quickly
    std::vector<double> camera_queue_init;
    std::mutex camera_queue_init_mtx;

    // Timing statistic file and variables
    std::ofstream of_statistics;
    boost::posix_time::ptime rT1, rT2, rT3, rT4, rT5, rT6, rT7;

    // Track how much distance we have traveled
    double last_update_time = -1;
    double distance = 0;

    // Startup time of the filter
    double startup_time = -1;

    // Threads and their atomics
    std::atomic<bool> bootstrap_running, bootstrap_succeeded;

    // If we did a zero velocity update
    bool rest_applied = false;
    bool left_rest = false;

    // Count established constraints only: newly inserted landmarks cannot certify recovery.
    double weak_vision_since = -1;
    int supported_frames = 0;
    bool recovering_vision = false;
    bool need_stereo_support = false;
    VelocityRecovery motion_recovery;
    void update_local_pose(const xingji::sensing::ImageBatch& message,
                           const xingji::sensing::PreparedStereoFrame& prepared);
    MotionPoseTracker travel_tracker;
    LocalPoseTracker::Rig local_rig;
    LocalPoseTracker local_tracker;
    RotationConsistency rotation_check;
    ObservationMonitor stationary;
    LocalPoseTracker recovery_tracker;
    double propagated_speed = -1;
    int recovery_streak = 0;
    void finish_stationary_check(const xingji::sensing::ImageBatch& message, bool zupt);

    // Good features that where used in the last update (used in visualization)
    std::vector<Eigen::Vector3d> constraint_points;

    // Re-triangulated features 3d positions seen from the current frame (used in visualization)
    // For each feature we have a linear system A * p_FinG = b we create and increment their costs
    double active_tracks_time = -1;
    std::unordered_map<size_t, Eigen::Vector3d> active_tracks_posinG;
    std::unordered_map<size_t, Eigen::Vector3d> active_tracks_uvd;
    cv::Mat active_image;
    std::map<size_t, Eigen::Matrix3d> active_feat_linsys_A;
    std::map<size_t, Eigen::Vector3d> active_feat_linsys_b;
    std::map<size_t, int> active_feat_linsys_count;
};

} // namespace xingji::fusion
