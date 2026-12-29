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

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <image_transport/image_transport.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/transform_datatypes.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "xingji/model/samples.hpp"
#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/diagnostics/filter_trace.hpp"
#include <array>
#include <condition_variable>
#include <thread>
#include <atomic>
#include <fstream>
#include <memory>
#include <mutex>

#include <Eigen/Eigen>
#include <boost/date_time/posix_time/posix_time.hpp>
#include <boost/filesystem.hpp>
#include <cv_bridge/cv_bridge.h>

namespace xingji::sensing {
class ConfigReader;
struct ImageBatch;
struct PreparedStereoFrame;
struct InertialSample;
} // namespace xingji::sensing

namespace xingji::fusion {

struct TrackPreview;
class FusionEngine;
class Simulator;

/**
 * @brief Helper class that will publish results onto the ROS framework.
 *
 * Also save to file the current total state and covariance along with the groundtruth if we are simulating.
 * We visualize the following things:
 * - State of the system on TF, pose message, and path
 * - Image of our tracker
 * - Our different features (SLAM, MSCKF, ARUCO)
 * - Groundtruth trajectory if we have it
 */
class RosBridge {

public:
    /**
   * @brief Default constructor
   * @param node ROS node pointer
   * @param app Core estimator manager
   * @param sim Simulator if we are simulating
   */
    RosBridge(std::shared_ptr<rclcpp::Node> node, std::shared_ptr<FusionEngine> app,
              std::shared_ptr<Simulator> sim = nullptr);

    /**
   * @brief Will setup ROS subscribers and callbacks
   * @param parser Configuration file parser
   */
    void setup_subscribers(std::shared_ptr<xingji::sensing::ConfigReader> parser);

    /**
   * @brief Will visualize the system if we have new things
   */
    void visualize();

    /**
   * @brief Will publish our odometry message for the current timestep.
   * This will take the current state estimate and get the propagated pose to the desired time.
   * This can be used to get pose estimates on systems which require high frequency pose estimates.
   */
    void visualize_odometry(double timestamp);

    /**
   * @brief After the run has ended, print results
   */
    void visualize_final();
    ~RosBridge();
    void stop_ordered();

    /// Callback for inertial information
    void callback_inertial(const sensor_msgs::msg::Imu::SharedPtr msg);

    /// Callback for monocular cameras information
    void callback_monocular(const sensor_msgs::msg::Image::SharedPtr msg0, int cam_id0);

    /// Callback for synchronized stereo camera information
    void callback_stereo(const sensor_msgs::msg::Image::ConstSharedPtr msg0,
                         const sensor_msgs::msg::Image::ConstSharedPtr msg1, int cam_id0, int cam_id1);

protected:
    void process_inertial(const xingji::sensing::InertialSample& message);

    /// Publish the current state
    void publish_state();

    /// Publish the active tracking image
    void publish_images();

    /// Publish current features
    void publish_features();

    /// Publish groundtruth (if we have it)
    void publish_groundtruth();

    /// Publish loop-closure information of current pose and active track information
    void publish_loopclosure_information();

    /// Global node handler
    std::shared_ptr<rclcpp::Node> _node;

    /// Core application of the filter system
    std::shared_ptr<FusionEngine> _app;

    /// Simulator (is nullptr if we are not sim'ing)
    std::shared_ptr<Simulator> _sim;

    // Our publishers
    image_transport::Publisher it_pub_tracks, it_pub_loop_img_depth, it_pub_loop_img_depth_color;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_poseimu;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_local_pose, pub_travel_pose;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odomimu;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_pathimu;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_points_msckf, pub_points_slam,
        pub_points_aruco, pub_points_sim;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_loop_pose, pub_loop_extrinsic;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_loop_point;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_loop_intrinsics;
    std::shared_ptr<tf2_ros::TransformBroadcaster> mTfBr;

    // Our subscribers and camera synchronizers
    rclcpp::SubscriptionBase::SharedPtr sub_imu;
    std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> subs_cam;
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image>
        sync_pol;
    std::vector<std::shared_ptr<message_filters::Synchronizer<sync_pol>>> sync_cam;
    std::vector<std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>>> sync_subs_cam;

    // For path viz
    std::vector<geometry_msgs::msg::PoseStamped> poses_imu;

    // The ordered worker owns this bounded, sampled trail for real-time RViz.
    std::deque<geometry_msgs::msg::PoseStamped> live_path;
    double last_path_sample = -1;

    // Groundtruth infomation
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_pathgt;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_posegt;
    double summed_mse_ori = 0.0;
    double summed_mse_pos = 0.0;
    double summed_nees_ori = 0.0;
    double summed_nees_pos = 0.0;
    size_t summed_number = 0;

    // Start and end timestamps
    bool start_time_set = false;
    boost::posix_time::ptime rT1, rT2;

    // Thread atomics
    std::atomic<bool> thread_update_running;

    /// Queue up camera measurements sorted by time and trigger once we have
    /// exactly one IMU measurement with timestamp newer than the camera measurement
    /// This also handles out-of-order camera measurements, which is rare, but
    /// a nice feature to have for general robustness to bad camera drivers.
    std::deque<xingji::sensing::ImageBatch> camera_queue;
    std::mutex camera_queue_mtx;

    // Opt-in single estimator owner. The ROS callbacks only enqueue measurements.
    // The fault recorder holds references to the estimator's already-owned mono images.
    struct IncidentPair {
        int64_t left_ns, right_ns;
        cv::Mat left, right;
    };
    std::deque<IncidentPair> incident_pairs;
    std::deque<xingji::sensing::InertialSample> incident_imu;
    std::string incident_dir, incident_reason;
    void write_incident();
    void ordered_loop();
    void ordered_fault(const char* reason); // caller holds camera_queue_mtx
    bool ordered = false;
    std::atomic<bool> ordered_stop{false}; // also read before converting stereo images
    enum class WorkerPhase { Waiting, FeedingImu, Estimating, Publishing, Diagnostics };
    // Atomic pair (steady-clock microseconds, phase) sampled only on a fault.
    std::atomic<uint64_t> worker_progress{0};
    void mark_worker_phase(WorkerPhase phase);
    rclcpp::CallbackGroup::SharedPtr imu_rx_group;
    std::thread ordered_worker, preparation_worker;
    void preview_loop();
    std::thread preview_worker;
    std::atomic<bool> preview_requested{false};
    std::mutex preview_mutex;
    std::condition_variable preview_ready;
    std::unique_ptr<TrackPreview> preview_frame;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr preview_raw;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr preview_jpeg;
    // Only the output worker queries DDS. The estimator snapshots requested data
    // while it owns the state, never sharing mutable tracks with the publisher.
    enum OutputInterest : unsigned { Odom = 1, Path = 2, Msckf = 4, Slam = 8, Aruco = 16, Sim = 32 };
    std::atomic<unsigned> output_interest{0};
    struct PoseOutput {
        geometry_msgs::msg::PoseWithCovarianceStamped pose;
        std::unique_ptr<geometry_msgs::msg::PoseStamped> local_pose, travel_pose;
        nav_msgs::msg::Path path;
        std::unique_ptr<nav_msgs::msg::Odometry> odom;
        std::vector<geometry_msgs::msg::TransformStamped> transforms;
        unsigned interest = 0;
        std::vector<Eigen::Vector3d> msckf, slam, aruco, sim;
    };
    std::thread pose_worker;
    std::mutex pose_mutex;
    std::condition_variable pose_ready;
    std::unique_ptr<PoseOutput> pending_pose;
    std::ofstream pose_profile;
    bool pose_done = false;
    size_t pose_replaced = 0, pose_sent = 0, output_errors = 0;
    void pose_output_loop();
    void prepare_loop();
    bool pipeline_preparation = false;
    std::condition_variable prepare_ready;
    std::unique_ptr<xingji::sensing::PreparedStereoFrame> prepared_front;
    xingji::sensing::FramePerformance prepared_timing;
    std::condition_variable ready;
    using Perf = xingji::sensing::FramePerformance;
    std::ofstream performance_file, stage_file;
    // Protected by camera_queue_mtx. Callback statistics cover the interval between dequeues.
    std::deque<Perf::Time> imu_arrivals;
    Perf::Time last_imu_start{};
    double max_imu_callback_ms = 0, max_imu_interarrival_ms = 0;
    size_t imu_callbacks = 0;
    void finish_imu_callback(Perf::Time start);
    // The two image subscriptions share the default mutually exclusive callback group.
    struct EyeInputStats {
        int64_t first_ns = 0, last_ns = 0, max_gap_ns = 0;
        size_t messages = 0, long_gaps = 0;
        // Diagnostic only; bounded independently of the estimator image FIFO.
        std::deque<std::pair<int64_t, Perf::Time>> receipts;
    };
    EyeInputStats eye_input[2];
    cv::Mat unmasked_eye[2];
    bool profile_enabled = false, drift_enabled = false;
    std::ofstream drift_file, drift_log;
    std::ofstream trajectory_file;
    // Estimator thread only. Valid when the current row has a pose timestamp.
    std::array<double, 7> ordered_pose_values{};
    std::deque<Perf> pending_profile; // one per queued stereo pair, guarded by camera_queue_mtx
    struct DiagnosticJob {
        Perf row;
        size_t number, trail_points, skips;
        double est, viz, backlog;
        std::string console;
        std::unique_ptr<FilterTrace> drift;
        std::array<double, 7> pose_values;
    };
    std::thread diagnostics_worker;
    std::mutex diagnostics_mtx;
    std::condition_variable diagnostics_ready;
    std::deque<DiagnosticJob> diagnostics_queue;
    bool diagnostics_done = false;
    size_t diagnostics_dropped = 0;
    size_t console_write_failures = 0; // writer only; inspected after join
    void diagnostics_loop();
    std::deque<xingji::sensing::InertialSample> imu_queue;
    // Next exposure coverage, guarded by camera_queue_mtx after startup.
    double ordered_state_imu_time =
        -1; // Estimator thread only: propagation endpoint of the current exposure.
    double coverage_offset = 0, newest_imu = -1, newest_cam = -1;
    size_t imu_count = 0, cam_count = 0, frames_done = 0, imu_fed = 0, max_depth = 0, overload_skips = 0;
    double largest_imu_gap = 0, cam_tokens = 3, prev_pair_time = -1;
    size_t rate_skips = 0, skew_skips = 0;

    // Last camera message timestamps we have received (mapped by cam id)
    std::map<int, double> camera_last_timestamp;

    // Last timestamp we visualized at
    // Only the ordered worker reads/writes these after a completed camera update.
    bool ordered_pose_started = false;
    bool ordered_pose_current = false;
    double last_visualization_timestamp = 0;
    double last_visualization_timestamp_image = 0;

    // Our groundtruth states
    std::map<double, Eigen::Matrix<double, 17, 1>> gt_states;

    // For path viz
    std::vector<geometry_msgs::msg::PoseStamped> poses_gt;
    bool publish_global2imu_tf = true;
    bool publish_calibration_tf = true;

    // Files and if we should save total state
    bool save_total_state = false;
    std::ofstream of_state_est, of_state_std, of_state_gt;
};

} // namespace xingji::fusion
