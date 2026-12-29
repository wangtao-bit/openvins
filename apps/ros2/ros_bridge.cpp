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

#ifdef XINGJI_PX4
#include <px4_msgs/msg/sensor_combined.hpp>
#endif

#include "xingji/pipeline/fusion_engine.hpp"
#include "xingji/ros2/ros_conversions.hpp"
#include "xingji/simulation/simulator.hpp"
#include "xingji/filter/imu_integrator.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/simulation/dataset_reader.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/diagnostics/frame_console.hpp"
#include "xingji/ros2/drift_console.hpp"
#include <cstdlib>
#include "xingji/model/samples.hpp"

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::fusion;

RosBridge::RosBridge(std::shared_ptr<rclcpp::Node> node, std::shared_ptr<FusionEngine> app,
                     std::shared_ptr<Simulator> sim)
    : _node(node), _app(app), _sim(sim), thread_update_running(false) {

    // Setup our transform broadcaster
    mTfBr = std::make_shared<tf2_ros::TransformBroadcaster>(node);

    // Create image transport
    image_transport::ImageTransport it(node);

    // Setup pose and path publisher
    pub_poseimu = node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("poseimu", 2);
    PRINT_DEBUG("Publishing: %s\n", pub_poseimu->get_topic_name());
    pub_odomimu = node->create_publisher<nav_msgs::msg::Odometry>("odomimu", 2);
    PRINT_DEBUG("Publishing: %s\n", pub_odomimu->get_topic_name());
    pub_pathimu = node->create_publisher<nav_msgs::msg::Path>("pathimu", 2);
    PRINT_DEBUG("Publishing: %s\n", pub_pathimu->get_topic_name());

    // 3D points publishing
    pub_points_msckf = node->create_publisher<sensor_msgs::msg::PointCloud2>("points_msckf", 2);
    PRINT_DEBUG("Publishing: %s\n", pub_points_msckf->get_topic_name());
    pub_points_slam = node->create_publisher<sensor_msgs::msg::PointCloud2>("points_slam", 2);
    PRINT_DEBUG("Publishing: %s\n", pub_points_msckf->get_topic_name());
    pub_points_aruco = node->create_publisher<sensor_msgs::msg::PointCloud2>("points_aruco", 2);
    PRINT_DEBUG("Publishing: %s\n", pub_points_aruco->get_topic_name());
    pub_points_sim = node->create_publisher<sensor_msgs::msg::PointCloud2>("points_sim", 2);
    PRINT_DEBUG("Publishing: %s\n", pub_points_sim->get_topic_name());

    // Our tracking image
    _node->get_parameter_or("ordered_stereo", ordered, false);
    if (ordered) {
        if (_app->get_params().stereo_travel_pose)
            pub_travel_pose = node->create_publisher<geometry_msgs::msg::PoseStamped>("pose_travel", 2);
        if (_app->get_params().stereo_local_pose)
            pub_local_pose = node->create_publisher<geometry_msgs::msg::PoseStamped>("pose_local", 2);
        preview_raw = node->create_publisher<sensor_msgs::msg::Image>("trackhist", 1);
        preview_jpeg = node->create_publisher<sensor_msgs::msg::CompressedImage>(
            "trackhist/compressed", rclcpp::SensorDataQoS().keep_last(1));
    } else {
        it_pub_tracks = it.advertise("trackhist", 2);
    }

    // Groundtruth publishers
    pub_posegt = node->create_publisher<geometry_msgs::msg::PoseStamped>("posegt", 2);
    PRINT_DEBUG("Publishing: %s\n", pub_posegt->get_topic_name());
    pub_pathgt = node->create_publisher<nav_msgs::msg::Path>("pathgt", 2);
    PRINT_DEBUG("Publishing: %s\n", pub_pathgt->get_topic_name());

    // Loop closure publishers
    pub_loop_pose = node->create_publisher<nav_msgs::msg::Odometry>("loop_pose", 2);
    pub_loop_point = node->create_publisher<sensor_msgs::msg::PointCloud>("loop_feats", 2);
    pub_loop_extrinsic = node->create_publisher<nav_msgs::msg::Odometry>("loop_extrinsic", 2);
    pub_loop_intrinsics = node->create_publisher<sensor_msgs::msg::CameraInfo>("loop_intrinsics", 2);
    it_pub_loop_img_depth = it.advertise("loop_depth", 2);
    it_pub_loop_img_depth_color = it.advertise("loop_depth_colored", 2);

    // option to enable publishing of global to IMU transformation
    if (node->has_parameter("publish_global_to_imu_tf")) {
        node->get_parameter<bool>("publish_global_to_imu_tf", publish_global2imu_tf);
    }
    if (node->has_parameter("publish_calibration_tf")) {
        node->get_parameter<bool>("publish_calibration_tf", publish_calibration_tf);
    }

    // Load groundtruth if we have it and are not doing simulation
    // NOTE: needs to be a csv ASL format file
    std::string path_to_gt;
    bool has_gt = node->get_parameter("path_gt", path_to_gt);
    if (has_gt && _sim == nullptr && !path_to_gt.empty()) {
        DatasetReader::load_gt_file(path_to_gt, gt_states);
        PRINT_DEBUG("gt file path is: %s\n", path_to_gt.c_str());
    }

    // Load if we should save the total state to file
    // If so, then open the file and create folders as needed
    if (node->has_parameter("save_total_state")) {
        node->get_parameter<bool>("save_total_state", save_total_state);
    }
    if (save_total_state) {

        // files we will open
        std::string filepath_est = "state_estimate.txt";
        std::string filepath_std = "state_deviation.txt";
        std::string filepath_gt = "state_groundtruth.txt";
        if (node->has_parameter("filepath_est")) {
            node->get_parameter<std::string>("filepath_est", filepath_est);
        }
        if (node->has_parameter("filepath_std")) {
            node->get_parameter<std::string>("filepath_std", filepath_std);
        }
        if (node->has_parameter("filepath_gt")) {
            node->get_parameter<std::string>("filepath_gt", filepath_gt);
        }

        // If it exists, then delete it
        if (boost::filesystem::exists(filepath_est))
            boost::filesystem::remove(filepath_est);
        if (boost::filesystem::exists(filepath_std))
            boost::filesystem::remove(filepath_std);

        // Create folder path to this location if not exists
        boost::filesystem::create_directories(boost::filesystem::path(filepath_est.c_str()).parent_path());
        boost::filesystem::create_directories(boost::filesystem::path(filepath_std.c_str()).parent_path());

        // Open the files
        of_state_est.open(filepath_est.c_str());
        of_state_std.open(filepath_std.c_str());
        of_state_est
            << "# timestamp(s) q p v bg ba cam_imu_dt num_cam cam0_k cam0_d cam0_rot cam0_trans ... imu_model dw da tg wtoI atoI etc"
            << std::endl;
        of_state_std
            << "# timestamp(s) q p v bg ba cam_imu_dt num_cam cam0_k cam0_d cam0_rot cam0_trans ... imu_model dw da tg wtoI atoI etc"
            << std::endl;

        // Groundtruth if we are simulating
        if (_sim != nullptr) {
            if (boost::filesystem::exists(filepath_gt))
                boost::filesystem::remove(filepath_gt);
            boost::filesystem::create_directories(boost::filesystem::path(filepath_gt.c_str()).parent_path());
            of_state_gt.open(filepath_gt.c_str());
            of_state_gt
                << "# timestamp(s) q p v bg ba cam_imu_dt num_cam cam0_k cam0_d cam0_rot cam0_trans ... imu_model dw da tg wtoI atoI etc"
                << std::endl;
        }
    }

    // Start thread for the image publishing
    if (_app->get_params().use_multi_threading_pubs) {
        std::thread thread([&] {
            rclcpp::Rate loop_rate(20);
            while (rclcpp::ok()) {
                publish_images();
                loop_rate.sleep();
            }
        });
        thread.detach();
    }
}

void RosBridge::setup_subscribers(std::shared_ptr<xingji::sensing::ConfigReader> parser) {

    // We need a valid parser
    assert(parser != nullptr);

    if (ordered)
        _node->get_parameter_or("incident_dir", incident_dir, std::string{});
    bool use_px4_imu = false;
    _node->get_parameter_or("use_px4_imu", use_px4_imu, false);
    if (use_px4_imu) {
#ifdef XINGJI_PX4
        using SensorCombined = px4_msgs::msg::SensorCombined;
        rclcpp::SubscriptionOptions options;
        if (ordered) {
            imu_rx_group = _node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            options.callback_group = imu_rx_group;
        }
        sub_imu = _node->create_subscription<SensorCombined>(
            "/fmu/out/sensor_combined", rclcpp::SensorDataQoS().keep_last(128),
            [this](SensorCombined::ConstSharedPtr msg) {
                const auto start = profile_enabled ? Perf::Clock::now() : Perf::Time{};
                if (msg->timestamp == 0 ||
                    msg->accelerometer_timestamp_relative == SensorCombined::RELATIVE_TIMESTAMP_INVALID) {
                    RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000,
                                         XINGJI_TEXT("Skipping PX4 IMU sample with invalid timestamp",
                                                     "已跳过时间戳无效的 PX4 惯性数据。"));
                    if (profile_enabled)
                        finish_imu_callback(start);
                    return;
                }
                // The stereo pipeline uses one timestamp for the pair. The X5 feed has coincident gyro and accel measurements.
                if (msg->accelerometer_timestamp_relative != 0) {
                    RCLCPP_WARN_THROTTLE(
                        _node->get_logger(), *_node->get_clock(), 5000,
                        XINGJI_TEXT("PX4 accel offset %d us; using gyro timestamp for the pair",
                                    "PX4 加速度计时间偏移 %d 微秒，本组测量使用陀螺仪时间戳。"),
                        msg->accelerometer_timestamp_relative);
                }
                xingji::sensing::InertialSample sample;
                sample.timestamp = static_cast<double>(msg->timestamp) * 1e-6;
                sample.wm = Eigen::Map<const Eigen::Vector3f>(msg->gyro_rad.data()).cast<double>();
                sample.am = Eigen::Map<const Eigen::Vector3f>(msg->accelerometer_m_s2.data()).cast<double>();
                sample.gyro_dt_us = msg->gyro_integral_dt;
                sample.accel_dt_us = msg->accelerometer_integral_dt;
                sample.gyro_cal = msg->gyro_calibration_count;
                sample.accel_cal = msg->accel_calibration_count;
                process_inertial(sample);
                RCLCPP_INFO_ONCE(_node->get_logger(),
                                 XINGJI_TEXT("Received first PX4 IMU sample at %.6f s (FRD)",
                                             "已收到首条 PX4 惯性数据，时间 %.6f 秒（前、右、下坐标系）。"),
                                 sample.timestamp);
                if (profile_enabled)
                    finish_imu_callback(start);
            },
            options);
#else
        throw std::runtime_error("use_px4_imu requires Xingji VIO built with px4_msgs");
#endif
    } else {
        std::string topic_imu;
        _node->declare_parameter<std::string>("topic_imu", "/imu0");
        _node->get_parameter("topic_imu", topic_imu);
        parser->parse_external("relative_config_imu", "imu0", "rostopic", topic_imu);
        sub_imu = _node->create_subscription<sensor_msgs::msg::Imu>(
            topic_imu, rclcpp::SensorDataQoS(),
            std::bind(&RosBridge::callback_inertial, this, std::placeholders::_1));
    }
    PRINT_INFO(XINGJI_TEXT("subscribing to IMU: %s\n", "已订阅惯性数据：%s\n"), sub_imu->get_topic_name());

    if (ordered) {
        coverage_offset = _app->get_params().calib_camimu_dt;
        std::string filename;
        _node->get_parameter_or("frame_profile_path", filename, std::string());
        if (!filename.empty()) {
            performance_file.open(filename);
            if (!performance_file)
                throw std::runtime_error("cannot open frame profile: " + filename);
            stage_file.open(filename + ".stages.csv");
            if (!stage_file)
                throw std::runtime_error("cannot open stage profile for " + filename);
            stage_file.precision(17);
            stage_file << "timestamp,stage,start_mono_s,end_mono_s\n";
            pose_profile.open(filename + ".publish.csv");
            if (!pose_profile)
                throw std::runtime_error("cannot open pose publication profile for " + filename);
            pose_profile << "pose_stamp_ns,begin_mono_s,pose_end_mono_s,path_end_mono_s\n"
                         << std::setprecision(17);
            profile_enabled = true;
            std::string trajectory_path;
            _node->get_parameter_or("trajectory_path", trajectory_path, std::string());
            if (!trajectory_path.empty()) {
                trajectory_file.open(trajectory_path, std::ios::binary);
                trajectory_file.write("OVTRAJ01", 8).flush();
                if (!trajectory_file)
                    throw std::runtime_error("无法创建轨迹文件：" + trajectory_path);
            }
            performance_file.precision(17);
            Perf::header(performance_file);
            const char* flag = std::getenv("XINGJI_DRIFT_TRACE");
            if (!flag)
                flag = std::getenv("OV_DRIFT_TRACE");
            drift_enabled = flag && std::strcmp(flag, "1") == 0;
            if (drift_enabled) {
                drift_file.open(filename + ".drift.csv");
                drift_log.open(filename + ".drift.log");
                if (!drift_file || !drift_log)
                    throw std::runtime_error("无法打开漂移记录文件：" + filename);
                drift_file.precision(17);
                FilterTrace::header(drift_file);
            }
        }
        auto params = _app->get_params();
        pipeline_preparation =
            params.use_klt && !params.downsample_cameras && params.state_options.num_cameras == 2;
        diagnostics_worker = std::thread(&RosBridge::diagnostics_loop, this);
        if (pipeline_preparation)
            preparation_worker = std::thread(&RosBridge::prepare_loop, this);
        pose_worker = std::thread(&RosBridge::pose_output_loop, this);
        ordered_worker = std::thread(&RosBridge::ordered_loop, this);
        preview_worker = std::thread(&RosBridge::preview_loop, this);
    }

    // Logic for sync stereo subscriber
    // https://answers.ros.org/question/96346/subscribe-to-two-image_raws-with-one-function/?answer=96491#post-id-96491
    if (_app->get_params().state_options.num_cameras == 2) {
        // Read in the topics
        std::string cam_topic0, cam_topic1;
        _node->declare_parameter<std::string>("topic_camera" + std::to_string(0),
                                              "/cam" + std::to_string(0) + "/image_raw");
        _node->get_parameter("topic_camera" + std::to_string(0), cam_topic0);
        _node->declare_parameter<std::string>("topic_camera" + std::to_string(1),
                                              "/cam" + std::to_string(1) + "/image_raw");
        _node->get_parameter("topic_camera" + std::to_string(1), cam_topic1);
        parser->parse_external("relative_config_imucam", "cam" + std::to_string(0), "rostopic", cam_topic0);
        parser->parse_external("relative_config_imucam", "cam" + std::to_string(1), "rostopic", cam_topic1);
        // Create sync filter (they have unique pointers internally, so we have to use move logic here...)
        auto image_sub0 =
            std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(_node, cam_topic0);
        auto image_sub1 =
            std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(_node, cam_topic1);
        if (profile_enabled) {
            auto measure = [this](int eye, const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
                auto& stats = eye_input[eye];
                const int64_t ns = rclcpp::Time(msg->header.stamp).nanoseconds();
                if (stats.messages++) {
                    const auto gap = ns - stats.last_ns;
                    stats.long_gaps += gap > 50000000;
                    stats.max_gap_ns = std::max(stats.max_gap_ns, gap);
                } else {
                    stats.first_ns = ns;
                }
                stats.last_ns = ns;
                stats.receipts.emplace_back(ns, Perf::Clock::now());
                if (stats.receipts.size() > 32)
                    stats.receipts.pop_front();
            };
            using ImagePtr = sensor_msgs::msg::Image::ConstSharedPtr;
            image_sub0->registerCallback(
                std::function<void(const ImagePtr&)>([measure](const ImagePtr& msg) { measure(0, msg); }));
            image_sub1->registerCallback(
                std::function<void(const ImagePtr&)>([measure](const ImagePtr& msg) { measure(1, msg); }));
        }
        sync_pol policy(10);
        if (ordered && use_px4_imu) {
            // X5 delivers each eye at 30 Hz. A conservative minimum stamp spacing
            // lets ApproximateTime finalize a sub-ms pair as soon as both eyes arrive.
            const rclcpp::Duration min_spacing(0, 3000000);
            policy.setInterMessageLowerBound(0, min_spacing);
            policy.setInterMessageLowerBound(1, min_spacing);
        }
        auto sync = std::make_shared<message_filters::Synchronizer<sync_pol>>(std::move(policy), *image_sub0,
                                                                              *image_sub1);
        sync->registerCallback(
            std::bind(&RosBridge::callback_stereo, this, std::placeholders::_1, std::placeholders::_2, 0, 1));
        // sync->registerCallback([](const sensor_msgs::msg::Image::SharedPtr msg0, const sensor_msgs::msg::Image::SharedPtr msg1)
        // {callback_stereo(msg0, msg1, 0, 1);});
        // sync->registerCallback(&callback_stereo2); // since the above two alternatives fail to compile for some reason
        // Append to our vector of subscribers
        sync_cam.push_back(sync);
        sync_subs_cam.push_back(image_sub0);
        sync_subs_cam.push_back(image_sub1);
        PRINT_INFO(XINGJI_TEXT("subscribing to cam (stereo): %s\n", "已订阅双目图像话题：%s\n"),
                   cam_topic0.c_str());
        PRINT_INFO(XINGJI_TEXT("subscribing to cam (stereo): %s\n", "已订阅双目图像话题：%s\n"),
                   cam_topic1.c_str());
    } else {
        // Now we should add any non-stereo callbacks here
        for (int i = 0; i < _app->get_params().state_options.num_cameras; i++) {
            // read in the topic
            std::string cam_topic;
            _node->declare_parameter<std::string>("topic_camera" + std::to_string(i),
                                                  "/cam" + std::to_string(i) + "/image_raw");
            _node->get_parameter("topic_camera" + std::to_string(i), cam_topic);
            parser->parse_external("relative_config_imucam", "cam" + std::to_string(i), "rostopic",
                                   cam_topic);
            // create subscriber
            // auto sub = _node->create_subscription<sensor_msgs::msg::Image>(
            //    cam_topic, rclcpp::SensorDataQoS(), std::bind(&RosBridge::callback_monocular, this, std::placeholders::_1, i));
            auto sub = _node->create_subscription<sensor_msgs::msg::Image>(
                cam_topic, 10,
                [this, i](const sensor_msgs::msg::Image::SharedPtr msg0) { callback_monocular(msg0, i); });
            subs_cam.push_back(sub);
            PRINT_INFO(XINGJI_TEXT("subscribing to cam (mono): %s\n", "已订阅单目图像话题：%s\n"),
                       cam_topic.c_str());
        }
    }
}
