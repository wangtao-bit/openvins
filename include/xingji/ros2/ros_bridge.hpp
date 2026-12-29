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
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/time_synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "xingji/model/samples.hpp"
#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/diagnostics/filter_trace.hpp"
#include "xingji/motion/odometry.hpp"
#include "xingji/ros2/stereo_backlog.hpp"
#include "xingji/ros2/start_offset.hpp"
#include <deque>
#include <array>
#include <condition_variable>
#include <thread>
#include <atomic>
#include <fstream>
#include <memory>
#include <mutex>

#include <Eigen/Eigen>
#include <boost/date_time/posix_time/posix_time.hpp>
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

class RosBridge {
public:
    RosBridge(std::shared_ptr<rclcpp::Node> node, std::shared_ptr<FusionEngine> app, bool ordered);

    /**
   * @brief Will setup ROS subscribers and callbacks
   * @param parser Configuration file parser
   */
    void setup_subscribers(std::shared_ptr<xingji::sensing::ConfigReader> parser);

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

    void publish_state(double camera_time, double imu_time, bool live = true);

    /// Global node handler
    std::shared_ptr<rclcpp::Node> _node;

    /// Core application of the filter system
    std::shared_ptr<FusionEngine> _app;

    enum class PoseSource { Filter, Local, Travel };
    PoseSource source = PoseSource::Filter;
    OdometryComposer composer;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odomimu;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_pathimu;
    std::shared_ptr<tf2_ros::TransformBroadcaster> mTfBr;

    // Our subscribers and camera synchronizers
    rclcpp::SubscriptionBase::SharedPtr sub_imu;
    std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> subs_cam;
    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image>
        sync_pol;
    std::vector<std::shared_ptr<message_filters::Synchronizer<sync_pol>>> sync_cam;
    std::vector<std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>>> sync_subs_cam;

    std::deque<geometry_msgs::msg::PoseStamped> live_path;
    double last_path_sample = -1;

    // Thread atomics
    std::atomic<bool> thread_update_running;

    /// Queue up camera measurements sorted by time and trigger once we have
    /// exactly one IMU measurement with timestamp newer than the camera measurement
    /// This also handles out-of-order camera measurements, which is rare, but
    /// a nice feature to have for general robustness to bad camera drivers.
    std::deque<xingji::sensing::ImageBatch> camera_queue;
    std::mutex camera_queue_mtx;
    StereoBacklog backlog_policy;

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
    const bool ordered;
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
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr preview_jpeg;
    struct PoseOutput {
        nav_msgs::msg::Odometry odom;
        nav_msgs::msg::Path path;
        std::vector<geometry_msgs::msg::TransformStamped> transforms;
    };
    void send_output(const PoseOutput& output);
    // Sole writer: the same output lane that publishes odomimu.
    void publish_start_offset(const nav_msgs::msg::Odometry& odom);
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_start_offset;
    StartOffset start_offset;
    int64_t last_offset_ns = -1;
    std::atomic<bool> path_requested{false};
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
    double coverage_offset = 0, newest_imu = -1, newest_cam = -1;
    size_t imu_count = 0, cam_count = 0, frames_done = 0, imu_fed = 0, max_depth = 0;
    double largest_imu_gap = 0, cam_tokens = 3, prev_pair_time = -1;
    size_t rate_skips = 0, skew_skips = 0;

    // Last camera message timestamps we have received (mapped by cam id)
    std::map<int, double> camera_last_timestamp;

    bool ordered_pose_started = false;
    bool publish_global2imu_tf = true;
    bool publish_calibration_tf = true;
};

} // namespace xingji::fusion
