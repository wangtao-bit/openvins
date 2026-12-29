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
 */

#include "utils/ConsoleLanguage.h"
#include "ROS2Visualizer.h"
#include <iomanip>
#include "track/TrackKLT.h"

#ifdef OV_HAVE_PX4_MSGS
#include <px4_msgs/msg/sensor_combined.hpp>
#endif

#include "core/VioManager.h"
#include "ros/ROSVisualizerHelper.h"
#include "sim/Simulator.h"
#include "state/Propagator.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "utils/dataset_reader.h"
#include "utils/print.h"
#include "utils/FrameConsole.h"
#include "DriftConsole.h"
#include <cstdlib>
#include "utils/sensor_data.h"

using namespace ov_core;
using namespace ov_type;
using namespace ov_msckf;

ROS2Visualizer::ROS2Visualizer(std::shared_ptr<rclcpp::Node> node, std::shared_ptr<VioManager> app, std::shared_ptr<Simulator> sim)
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
    preview_jpeg = node->create_publisher<sensor_msgs::msg::CompressedImage>("trackhist/compressed", rclcpp::SensorDataQoS().keep_last(1));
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
    of_state_est << "# timestamp(s) q p v bg ba cam_imu_dt num_cam cam0_k cam0_d cam0_rot cam0_trans ... imu_model dw da tg wtoI atoI etc"
                 << std::endl;
    of_state_std << "# timestamp(s) q p v bg ba cam_imu_dt num_cam cam0_k cam0_d cam0_rot cam0_trans ... imu_model dw da tg wtoI atoI etc"
                 << std::endl;

    // Groundtruth if we are simulating
    if (_sim != nullptr) {
      if (boost::filesystem::exists(filepath_gt))
        boost::filesystem::remove(filepath_gt);
      boost::filesystem::create_directories(boost::filesystem::path(filepath_gt.c_str()).parent_path());
      of_state_gt.open(filepath_gt.c_str());
      of_state_gt << "# timestamp(s) q p v bg ba cam_imu_dt num_cam cam0_k cam0_d cam0_rot cam0_trans ... imu_model dw da tg wtoI atoI etc"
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

void ROS2Visualizer::setup_subscribers(std::shared_ptr<ov_core::YamlParser> parser) {

  // We need a valid parser
  assert(parser != nullptr);

  if (ordered) _node->get_parameter_or("incident_dir", incident_dir, std::string{});
  bool use_px4_imu = false;
  _node->get_parameter_or("use_px4_imu", use_px4_imu, false);
  if (use_px4_imu) {
#ifdef OV_HAVE_PX4_MSGS
    using SensorCombined = px4_msgs::msg::SensorCombined;
    rclcpp::SubscriptionOptions options;
    if (ordered) {
      imu_rx_group = _node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      options.callback_group = imu_rx_group;
    }
    sub_imu = _node->create_subscription<SensorCombined>(
        "/fmu/out/sensor_combined", rclcpp::SensorDataQoS().keep_last(128), [this](SensorCombined::ConstSharedPtr msg) {
          const auto start = profile_enabled ? Perf::Clock::now() : Perf::Time{};
          if (msg->timestamp == 0 || msg->accelerometer_timestamp_relative == SensorCombined::RELATIVE_TIMESTAMP_INVALID) {
            RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000, OV_CONSOLE_TEXT("Skipping PX4 IMU sample with invalid timestamp",
            "已跳过时间戳无效的 PX4 惯性数据。"));
            if (profile_enabled) finish_imu_callback(start);
            return;
          }
          // OpenVINS takes one stamp for the pair. The X5 feed has coincident gyro and accel measurements.
          if (msg->accelerometer_timestamp_relative != 0) {
            RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000,
                                 OV_CONSOLE_TEXT("PX4 accel offset %d us; using gyro timestamp for the pair",
            "PX4 加速度计时间偏移 %d 微秒，本组测量使用陀螺仪时间戳。"), msg->accelerometer_timestamp_relative);
          }
          ov_core::ImuData sample;
          sample.timestamp = static_cast<double>(msg->timestamp) * 1e-6;
          sample.wm = Eigen::Map<const Eigen::Vector3f>(msg->gyro_rad.data()).cast<double>();
          sample.am = Eigen::Map<const Eigen::Vector3f>(msg->accelerometer_m_s2.data()).cast<double>();
          sample.gyro_dt_us = msg->gyro_integral_dt;
          sample.accel_dt_us = msg->accelerometer_integral_dt;
          sample.gyro_cal = msg->gyro_calibration_count;
          sample.accel_cal = msg->accel_calibration_count;
          process_inertial(sample);
          RCLCPP_INFO_ONCE(_node->get_logger(), OV_CONSOLE_TEXT("Received first PX4 IMU sample at %.6f s (FRD)",
            "已收到首条 PX4 惯性数据，时间 %.6f 秒（前、右、下坐标系）。"), sample.timestamp);
          if (profile_enabled) finish_imu_callback(start);
        }, options);
#else
    throw std::runtime_error("use_px4_imu requires OpenVINS built with px4_msgs");
#endif
  } else {
    std::string topic_imu;
    _node->declare_parameter<std::string>("topic_imu", "/imu0");
    _node->get_parameter("topic_imu", topic_imu);
    parser->parse_external("relative_config_imu", "imu0", "rostopic", topic_imu);
    sub_imu = _node->create_subscription<sensor_msgs::msg::Imu>(topic_imu, rclcpp::SensorDataQoS(),
                                                                std::bind(&ROS2Visualizer::callback_inertial, this, std::placeholders::_1));
  }
  PRINT_INFO(OV_CONSOLE_TEXT("subscribing to IMU: %s\n",
            "已订阅惯性数据：%s\n"), sub_imu->get_topic_name());

  if (ordered) {
    coverage_offset = _app->get_params().calib_camimu_dt;
    std::string filename;
    _node->get_parameter_or("frame_profile_path", filename, std::string());
    if (!filename.empty()) {
      performance_file.open(filename);
      if (!performance_file) throw std::runtime_error("cannot open frame profile: " + filename);
      stage_file.open(filename + ".stages.csv");
      if (!stage_file) throw std::runtime_error("cannot open stage profile for " + filename);
      stage_file.precision(17);
      stage_file << "timestamp,stage,start_mono_s,end_mono_s\n";
      pose_profile.open(filename + ".publish.csv");
      if (!pose_profile) throw std::runtime_error("cannot open pose publication profile for " + filename);
      pose_profile << "pose_stamp_ns,begin_mono_s,pose_end_mono_s,path_end_mono_s\n" << std::setprecision(17);
      profile_enabled = true;
      std::string trajectory_path;
      _node->get_parameter_or("trajectory_path", trajectory_path, std::string());
      if (!trajectory_path.empty()) {
        trajectory_file.open(trajectory_path, std::ios::binary);
        trajectory_file.write("OVTRAJ01", 8).flush();
        if (!trajectory_file) throw std::runtime_error("无法创建轨迹文件：" + trajectory_path);
      }
      performance_file.precision(17);
      Perf::header(performance_file);
      const char *flag = std::getenv("OV_DRIFT_TRACE");
      drift_enabled = flag && std::strcmp(flag, "1") == 0;
      if (drift_enabled) {
        drift_file.open(filename + ".drift.csv");
        drift_log.open(filename + ".drift.log");
        if (!drift_file || !drift_log) throw std::runtime_error("无法打开漂移记录文件：" + filename);
        drift_file.precision(17);
        DriftTrace::header(drift_file);
      }

    }
    auto params = _app->get_params();
    pipeline_preparation = params.use_klt && !params.downsample_cameras && params.state_options.num_cameras == 2;
    diagnostics_worker = std::thread(&ROS2Visualizer::diagnostics_loop, this);
    if (pipeline_preparation) preparation_worker = std::thread(&ROS2Visualizer::prepare_loop, this);
    pose_worker = std::thread(&ROS2Visualizer::pose_output_loop, this);
    ordered_worker = std::thread(&ROS2Visualizer::ordered_loop, this);
    preview_worker = std::thread(&ROS2Visualizer::preview_loop, this);
  }

  // Logic for sync stereo subscriber
  // https://answers.ros.org/question/96346/subscribe-to-two-image_raws-with-one-function/?answer=96491#post-id-96491
  if (_app->get_params().state_options.num_cameras == 2) {
    // Read in the topics
    std::string cam_topic0, cam_topic1;
    _node->declare_parameter<std::string>("topic_camera" + std::to_string(0), "/cam" + std::to_string(0) + "/image_raw");
    _node->get_parameter("topic_camera" + std::to_string(0), cam_topic0);
    _node->declare_parameter<std::string>("topic_camera" + std::to_string(1), "/cam" + std::to_string(1) + "/image_raw");
    _node->get_parameter("topic_camera" + std::to_string(1), cam_topic1);
    parser->parse_external("relative_config_imucam", "cam" + std::to_string(0), "rostopic", cam_topic0);
    parser->parse_external("relative_config_imucam", "cam" + std::to_string(1), "rostopic", cam_topic1);
    // Create sync filter (they have unique pointers internally, so we have to use move logic here...)
    auto image_sub0 = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(_node, cam_topic0);
    auto image_sub1 = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(_node, cam_topic1);
    if (profile_enabled) {
      auto measure = [this](int eye, const sensor_msgs::msg::Image::ConstSharedPtr &msg) {
        auto &stats = eye_input[eye];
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
        if (stats.receipts.size() > 32) stats.receipts.pop_front();
      };
      using ImagePtr = sensor_msgs::msg::Image::ConstSharedPtr;
      image_sub0->registerCallback(std::function<void(const ImagePtr &)>([measure](const ImagePtr &msg) { measure(0, msg); }));
      image_sub1->registerCallback(std::function<void(const ImagePtr &)>([measure](const ImagePtr &msg) { measure(1, msg); }));
    }
    sync_pol policy(10);
    if (ordered && use_px4_imu) {
      // X5 delivers each eye at 30 Hz. A conservative minimum stamp spacing
      // lets ApproximateTime finalize a sub-ms pair as soon as both eyes arrive.
      const rclcpp::Duration min_spacing(0, 3000000);
      policy.setInterMessageLowerBound(0, min_spacing);
      policy.setInterMessageLowerBound(1, min_spacing);
    }
    auto sync = std::make_shared<message_filters::Synchronizer<sync_pol>>(std::move(policy), *image_sub0, *image_sub1);
    sync->registerCallback(std::bind(&ROS2Visualizer::callback_stereo, this, std::placeholders::_1, std::placeholders::_2, 0, 1));
    // sync->registerCallback([](const sensor_msgs::msg::Image::SharedPtr msg0, const sensor_msgs::msg::Image::SharedPtr msg1)
    // {callback_stereo(msg0, msg1, 0, 1);});
    // sync->registerCallback(&callback_stereo2); // since the above two alternatives fail to compile for some reason
    // Append to our vector of subscribers
    sync_cam.push_back(sync);
    sync_subs_cam.push_back(image_sub0);
    sync_subs_cam.push_back(image_sub1);
    PRINT_INFO(OV_CONSOLE_TEXT("subscribing to cam (stereo): %s\n",
            "已订阅双目图像话题：%s\n"), cam_topic0.c_str());
    PRINT_INFO(OV_CONSOLE_TEXT("subscribing to cam (stereo): %s\n",
            "已订阅双目图像话题：%s\n"), cam_topic1.c_str());
  } else {
    // Now we should add any non-stereo callbacks here
    for (int i = 0; i < _app->get_params().state_options.num_cameras; i++) {
      // read in the topic
      std::string cam_topic;
      _node->declare_parameter<std::string>("topic_camera" + std::to_string(i), "/cam" + std::to_string(i) + "/image_raw");
      _node->get_parameter("topic_camera" + std::to_string(i), cam_topic);
      parser->parse_external("relative_config_imucam", "cam" + std::to_string(i), "rostopic", cam_topic);
      // create subscriber
      // auto sub = _node->create_subscription<sensor_msgs::msg::Image>(
      //    cam_topic, rclcpp::SensorDataQoS(), std::bind(&ROS2Visualizer::callback_monocular, this, std::placeholders::_1, i));
      auto sub = _node->create_subscription<sensor_msgs::msg::Image>(
          cam_topic, 10, [this, i](const sensor_msgs::msg::Image::SharedPtr msg0) { callback_monocular(msg0, i); });
      subs_cam.push_back(sub);
      PRINT_INFO(OV_CONSOLE_TEXT("subscribing to cam (mono): %s\n",
            "已订阅单目图像话题：%s\n"), cam_topic.c_str());
    }
  }
}

void ROS2Visualizer::visualize() {

  // Return if we have already visualized
  const bool pose_ready = ordered ? ordered_pose_current : _app->initialized();
  if (last_visualization_timestamp == _app->get_state()->_timestamp && pose_ready)
    return;
  last_visualization_timestamp = _app->get_state()->_timestamp;

  // Start timing
  // boost::posix_time::ptime rT0_1, rT0_2;
  // rT0_1 = boost::posix_time::microsec_clock::local_time();

  // publish current image (only if not multi-threaded)
  if (!ordered && !_app->get_params().use_multi_threading_pubs)
    publish_images();

  // Return if we have not inited
  if (!pose_ready)
    return;

  // Save the start time of this dataset
  if (!start_time_set) {
    rT1 = boost::posix_time::microsec_clock::local_time();
    start_time_set = true;
  }

  // publish state
  publish_state();

  // Ordered mode sends points with the exposure snapshot on the output worker.
  if (!ordered) publish_features();

  // Publish gt if we have it
  publish_groundtruth();

  // Publish keyframe information
  if (!ordered) publish_loopclosure_information();

  // Save total state
  if (save_total_state) {
    ROSVisualizerHelper::sim_save_total_state_to_file(_app->get_state(), _sim, of_state_est, of_state_std, of_state_gt);
  }

  // Print how much time it took to publish / displaying things
  // rT0_2 = boost::posix_time::microsec_clock::local_time();
  // double time_total = (rT0_2 - rT0_1).total_microseconds() * 1e-6;
  // PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for visualization\n" RESET, time_total);
}

void ROS2Visualizer::visualize_odometry(double timestamp) {

  // Return if we have not inited and a second has passes
  if (!(ordered ? ordered_pose_current : _app->initialized()) || (timestamp - _app->initialized_time()) < 1)
    return;

  // Get fast propagate state at the desired timestamp
  std::shared_ptr<State> state = _app->get_state();
  Eigen::Matrix<double, 13, 1> state_plus = Eigen::Matrix<double, 13, 1>::Zero();
  Eigen::Matrix<double, 12, 12> cov_plus = Eigen::Matrix<double, 12, 12>::Zero();
  if (!_app->get_propagator()->fast_state_propagate(state, timestamp, state_plus, cov_plus))
    return;

  // Publish our odometry message if requested
  if (pub_odomimu->get_subscription_count() != 0) {

    // Our odometry message
    nav_msgs::msg::Odometry odomIinM;
    odomIinM.header.stamp = ROSVisualizerHelper::get_time_from_seconds(timestamp);
    odomIinM.header.frame_id = "global";

    // The POSE component (orientation and position)
    odomIinM.pose.pose.orientation.x = state_plus(0);
    odomIinM.pose.pose.orientation.y = state_plus(1);
    odomIinM.pose.pose.orientation.z = state_plus(2);
    odomIinM.pose.pose.orientation.w = state_plus(3);
    odomIinM.pose.pose.position.x = state_plus(4);
    odomIinM.pose.pose.position.y = state_plus(5);
    odomIinM.pose.pose.position.z = state_plus(6);

    // The TWIST component (angular and linear velocities)
    odomIinM.child_frame_id = "imu";
    odomIinM.twist.twist.linear.x = state_plus(7);   // vel in local frame
    odomIinM.twist.twist.linear.y = state_plus(8);   // vel in local frame
    odomIinM.twist.twist.linear.z = state_plus(9);   // vel in local frame
    odomIinM.twist.twist.angular.x = state_plus(10); // we do not estimate this...
    odomIinM.twist.twist.angular.y = state_plus(11); // we do not estimate this...
    odomIinM.twist.twist.angular.z = state_plus(12); // we do not estimate this...

    // Finally set the covariance in the message (in the order position then orientation as per ros convention)
    Eigen::Matrix<double, 12, 12> Phi = Eigen::Matrix<double, 12, 12>::Zero();
    Phi.block(0, 3, 3, 3).setIdentity();
    Phi.block(3, 0, 3, 3).setIdentity();
    Phi.block(6, 6, 6, 6).setIdentity();
    cov_plus = Phi * cov_plus * Phi.transpose();
    for (int r = 0; r < 6; r++) {
      for (int c = 0; c < 6; c++) {
        odomIinM.pose.covariance[6 * r + c] = cov_plus(r, c);
      }
    }
    for (int r = 0; r < 6; r++) {
      for (int c = 0; c < 6; c++) {
        odomIinM.twist.covariance[6 * r + c] = cov_plus(r + 6, c + 6);
      }
    }
    {
      ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
      pub_odomimu->publish(odomIinM);
    }
  }

  // Publish our transform on TF
  // NOTE: since we use JPL we have an implicit conversion to Hamilton when we publish
  // NOTE: a rotation from GtoI in JPL has the same xyzw as a ItoG Hamilton rotation
  auto odom_pose = std::make_shared<ov_type::PoseJPL>();
  odom_pose->set_value(state_plus.block(0, 0, 7, 1));
  geometry_msgs::msg::TransformStamped trans = ROSVisualizerHelper::get_stamped_transform_from_pose(_node, odom_pose, false);
  trans.header.stamp = _node->now();
  trans.header.frame_id = "global";
  trans.child_frame_id = "imu";
  if (publish_global2imu_tf) {
    {
      ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
      mTfBr->sendTransform(trans);
    }
  }

  // Loop through each camera calibration and publish it
  for (const auto &calib : state->_calib_IMUtoCAM) {
    geometry_msgs::msg::TransformStamped trans_calib = ROSVisualizerHelper::get_stamped_transform_from_pose(_node, calib.second, true);
    trans_calib.header.stamp = _node->now();
    trans_calib.header.frame_id = "imu";
    trans_calib.child_frame_id = "cam" + std::to_string(calib.first);
    if (publish_calibration_tf) {
      {
        ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
        mTfBr->sendTransform(trans_calib);
      }
    }
  }
}

void ROS2Visualizer::visualize_final() {

  // Final time offset value
  if (_app->get_state()->_options.do_calib_camera_timeoffset) {
    PRINT_INFO(REDPURPLE "camera-imu timeoffset = %.5f\n\n" RESET, _app->get_state()->_calib_dt_CAMtoIMU->value()(0));
  }

  // Final camera intrinsics
  if (_app->get_state()->_options.do_calib_camera_intrinsics) {
    for (int i = 0; i < _app->get_state()->_options.num_cameras; i++) {
      std::shared_ptr<Vec> calib = _app->get_state()->_cam_intrinsics.at(i);
      PRINT_INFO(REDPURPLE "cam%d intrinsics:\n" RESET, (int)i);
      PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f\n" RESET, calib->value()(0), calib->value()(1), calib->value()(2), calib->value()(3));
      PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,%.5f\n\n" RESET, calib->value()(4), calib->value()(5), calib->value()(6), calib->value()(7));
    }
  }

  // Final camera extrinsics
  if (_app->get_state()->_options.do_calib_camera_pose) {
    for (int i = 0; i < _app->get_state()->_options.num_cameras; i++) {
      std::shared_ptr<PoseJPL> calib = _app->get_state()->_calib_IMUtoCAM.at(i);
      Eigen::Matrix4d T_CtoI = Eigen::Matrix4d::Identity();
      T_CtoI.block(0, 0, 3, 3) = quat_2_Rot(calib->quat()).transpose();
      T_CtoI.block(0, 3, 3, 1) = -T_CtoI.block(0, 0, 3, 3) * calib->pos();
      PRINT_INFO(REDPURPLE "T_C%dtoI:\n" RESET, i);
      PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f,\n" RESET, T_CtoI(0, 0), T_CtoI(0, 1), T_CtoI(0, 2), T_CtoI(0, 3));
      PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f,\n" RESET, T_CtoI(1, 0), T_CtoI(1, 1), T_CtoI(1, 2), T_CtoI(1, 3));
      PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f,\n" RESET, T_CtoI(2, 0), T_CtoI(2, 1), T_CtoI(2, 2), T_CtoI(2, 3));
      PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f\n\n" RESET, T_CtoI(3, 0), T_CtoI(3, 1), T_CtoI(3, 2), T_CtoI(3, 3));
    }
  }

  // IMU intrinsics
  if (_app->get_state()->_options.do_calib_imu_intrinsics) {
    Eigen::Matrix3d Dw = State::Dm(_app->get_state()->_options.imu_model, _app->get_state()->_calib_imu_dw->value());
    Eigen::Matrix3d Da = State::Dm(_app->get_state()->_options.imu_model, _app->get_state()->_calib_imu_da->value());
    Eigen::Matrix3d Tw = Dw.colPivHouseholderQr().solve(Eigen::Matrix3d::Identity());
    Eigen::Matrix3d Ta = Da.colPivHouseholderQr().solve(Eigen::Matrix3d::Identity());
    Eigen::Matrix3d R_IMUtoACC = _app->get_state()->_calib_imu_ACCtoIMU->Rot().transpose();
    Eigen::Matrix3d R_IMUtoGYRO = _app->get_state()->_calib_imu_GYROtoIMU->Rot().transpose();
    PRINT_INFO(REDPURPLE "Tw:\n" RESET);
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, Tw(0, 0), Tw(0, 1), Tw(0, 2));
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, Tw(1, 0), Tw(1, 1), Tw(1, 2));
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f\n\n" RESET, Tw(2, 0), Tw(2, 1), Tw(2, 2));
    PRINT_INFO(REDPURPLE "Ta:\n" RESET);
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, Ta(0, 0), Ta(0, 1), Ta(0, 2));
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, Ta(1, 0), Ta(1, 1), Ta(1, 2));
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f\n\n" RESET, Ta(2, 0), Ta(2, 1), Ta(2, 2));
    PRINT_INFO(REDPURPLE "R_IMUtoACC:\n" RESET);
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, R_IMUtoACC(0, 0), R_IMUtoACC(0, 1), R_IMUtoACC(0, 2));
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, R_IMUtoACC(1, 0), R_IMUtoACC(1, 1), R_IMUtoACC(1, 2));
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f\n\n" RESET, R_IMUtoACC(2, 0), R_IMUtoACC(2, 1), R_IMUtoACC(2, 2));
    PRINT_INFO(REDPURPLE "R_IMUtoGYRO:\n" RESET);
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, R_IMUtoGYRO(0, 0), R_IMUtoGYRO(0, 1), R_IMUtoGYRO(0, 2));
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, R_IMUtoGYRO(1, 0), R_IMUtoGYRO(1, 1), R_IMUtoGYRO(1, 2));
    PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f\n\n" RESET, R_IMUtoGYRO(2, 0), R_IMUtoGYRO(2, 1), R_IMUtoGYRO(2, 2));
  }

  // IMU intrinsics gravity sensitivity
  if (_app->get_state()->_options.do_calib_imu_g_sensitivity) {
    Eigen::Matrix3d Tg = State::Tg(_app->get_state()->_calib_imu_tg->value());
    PRINT_INFO(REDPURPLE "Tg:\n" RESET);
    PRINT_INFO(REDPURPLE "%.6f,%.6f,%.6f,\n" RESET, Tg(0, 0), Tg(0, 1), Tg(0, 2));
    PRINT_INFO(REDPURPLE "%.6f,%.6f,%.6f,\n" RESET, Tg(1, 0), Tg(1, 1), Tg(1, 2));
    PRINT_INFO(REDPURPLE "%.6f,%.6f,%.6f\n\n" RESET, Tg(2, 0), Tg(2, 1), Tg(2, 2));
  }

  // Publish RMSE if we have it
  if (!gt_states.empty()) {
    PRINT_INFO(REDPURPLE "RMSE: %.3f (deg) orientation\n" RESET, std::sqrt(summed_mse_ori / summed_number));
    PRINT_INFO(REDPURPLE "RMSE: %.3f (m) position\n\n" RESET, std::sqrt(summed_mse_pos / summed_number));
  }

  // Publish RMSE and NEES if doing simulation
  if (_sim != nullptr) {
    PRINT_INFO(REDPURPLE "RMSE: %.3f (deg) orientation\n" RESET, std::sqrt(summed_mse_ori / summed_number));
    PRINT_INFO(REDPURPLE "RMSE: %.3f (m) position\n\n" RESET, std::sqrt(summed_mse_pos / summed_number));
    PRINT_INFO(REDPURPLE "NEES: %.3f (deg) orientation\n" RESET, summed_nees_ori / summed_number);
    PRINT_INFO(REDPURPLE "NEES: %.3f (m) position\n\n" RESET, summed_nees_pos / summed_number);
  }

  // No pose was published if the node stopped before initialization.
  if (!start_time_set) return;
  // Print the total time
  rT2 = boost::posix_time::microsec_clock::local_time();
  PRINT_INFO(OV_CONSOLE_TEXT(REDPURPLE "TIME: %.3f seconds\n\n" RESET,
            REDPURPLE "运行总时长：%.3f 秒\n\n" RESET), (rT2 - rT1).total_microseconds() * 1e-6);
}

void ROS2Visualizer::callback_inertial(const sensor_msgs::msg::Imu::SharedPtr msg) {

  const auto start = profile_enabled ? Perf::Clock::now() : Perf::Time{};
  // convert into correct format
  ov_core::ImuData message;
  message.timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
  message.wm << msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z;
  message.am << msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z;

  process_inertial(message);
  if (profile_enabled) finish_imu_callback(start);
}

void ROS2Visualizer::finish_imu_callback(Perf::Time start) {
  std::lock_guard<std::mutex> lock(camera_queue_mtx);
  max_imu_callback_ms = std::max(max_imu_callback_ms, Perf::ms(start, Perf::Clock::now()));
  if (last_imu_start != Perf::Time{})
    max_imu_interarrival_ms = std::max(max_imu_interarrival_ms, Perf::ms(last_imu_start, start));
  last_imu_start = start;
  ++imu_callbacks;
}

void ROS2Visualizer::process_inertial(const ov_core::ImuData &message) {
  if (ordered) {
    std::lock_guard<std::mutex> lock(camera_queue_mtx);
    if (ordered_stop) return;
    if (!incident_dir.empty()) {
      if (incident_imu.size() == 2048) incident_imu.pop_front();
      incident_imu.push_back(message);
    }
    if (message.timestamp <= newest_imu) return ordered_fault("non-increasing IMU timestamp");
    if (newest_imu >= 0) {
      largest_imu_gap = std::max(largest_imu_gap, message.timestamp - newest_imu);
      if (cam_count > 0 && message.timestamp - newest_imu > 0.020) return ordered_fault("IMU gap above 20 ms");
    }
    const bool first_imu = newest_imu < 0;
    newest_imu = message.timestamp;
    if (profile_enabled) {
      for (auto &p : pending_profile) {
        if (p.timestamp + coverage_offset > newest_imu) break;
        if (p.covered == Perf::Time{}) p.covered = Perf::Clock::now();
      }
    }
    if (imu_queue.size() >= 2048) {
      if (cam_count != 0) return ordered_fault("IMU buffer full; camera stalled");
      if (profile_enabled) imu_arrivals.pop_front();
      imu_queue.pop_front(); // bounded pre-roll before camera startup
    }
    ++imu_count;
    imu_queue.push_back(message);
    if (first_imu && pipeline_preparation) {
      // The prep worker waits for first IMU, so it cannot own this FIFO head yet.
      // Only remove exposures strictly older than all available IMU measurements.
      size_t uncovered = 0;
      while (!camera_queue.empty() && camera_queue.front().timestamp + coverage_offset < message.timestamp) {
        camera_queue.pop_front();
        if (profile_enabled) pending_profile.pop_front();
        ++uncovered;
      }
      if (uncovered) RCLCPP_INFO(_node->get_logger(), OV_CONSOLE_TEXT("ordered: %zu startup pairs before first IMU stamp",
            "【启动】有 %zu 对图像早于首条惯性数据。"), uncovered);
      prepare_ready.notify_one();
    }
    if (profile_enabled) imu_arrivals.push_back(Perf::Clock::now());
    ready.notify_one();
    return;
  }
  // send it to our VIO system
  _app->feed_measurement_imu(message);
  visualize_odometry(message.timestamp);

  // If the processing queue is currently active / running just return so we can keep getting measurements
  // Otherwise create a second thread to do our update in an async manor
  // The visualization of the state, images, and features will be synchronous with the update!
  if (thread_update_running)
    return;
  thread_update_running = true;
  std::thread thread([this, timestamp = message.timestamp] {
    // Lock on the queue (prevents new images from appending)
    std::lock_guard<std::mutex> lck(camera_queue_mtx);

    // Count how many unique image streams
    std::map<int, bool> unique_cam_ids;
    for (const auto &cam_msg : camera_queue) {
      unique_cam_ids[cam_msg.sensor_ids.at(0)] = true;
    }

    // If we do not have enough unique cameras then we need to wait
    // We should wait till we have one of each camera to ensure we propagate in the correct order
    auto params = _app->get_params();
    size_t num_unique_cameras = (params.state_options.num_cameras == 2) ? 1 : params.state_options.num_cameras;
    if (unique_cam_ids.size() == num_unique_cameras) {

      // Loop through our queue and see if we are able to process any of our camera measurements
      // We are able to process if we have at least one IMU measurement greater than the camera time
      double timestamp_imu_inC = timestamp - _app->get_state()->_calib_dt_CAMtoIMU->value()(0);
      while (!camera_queue.empty() && camera_queue.at(0).timestamp < timestamp_imu_inC) {
        auto rT0_1 = boost::posix_time::microsec_clock::local_time();
        double update_dt = 100.0 * (timestamp_imu_inC - camera_queue.at(0).timestamp);
        _app->feed_measurement_camera(camera_queue.at(0));
        visualize();
        camera_queue.pop_front();
        auto rT0_2 = boost::posix_time::microsec_clock::local_time();
        double time_total = (rT0_2 - rT0_1).total_microseconds() * 1e-6;
        PRINT_INFO(BLUE "[TIME]: %.4f seconds total (%.1f hz, %.2f ms behind)\n" RESET, time_total, 1.0 / time_total, update_dt);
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

void ROS2Visualizer::callback_monocular(const sensor_msgs::msg::Image::SharedPtr msg0, int cam_id0) {

  // Check if we should drop this image
  double timestamp = msg0->header.stamp.sec + msg0->header.stamp.nanosec * 1e-9;
  double time_delta = 1.0 / _app->get_params().track_frequency;
  if (camera_last_timestamp.find(cam_id0) != camera_last_timestamp.end() && timestamp < camera_last_timestamp.at(cam_id0) + time_delta) {
    return;
  }
  camera_last_timestamp[cam_id0] = timestamp;

  // Get the image
  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvShare(msg0, sensor_msgs::image_encodings::MONO8);
  } catch (cv_bridge::Exception &e) {
    PRINT_ERROR(OV_CONSOLE_TEXT("cv_bridge exception: %s",
            "图像格式转换异常：%s"), e.what());
    return;
  }

  // Create the measurement
  ov_core::CameraData message;
  message.timestamp = cv_ptr->header.stamp.sec + cv_ptr->header.stamp.nanosec * 1e-9;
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

void ROS2Visualizer::callback_stereo(const sensor_msgs::msg::Image::ConstSharedPtr msg0, const sensor_msgs::msg::Image::ConstSharedPtr msg1,
                                     int cam_id0, int cam_id1) {

  const auto pair_callback = profile_enabled ? Perf::Clock::now() : Perf::Time{};

  // Check if we should drop this image
  double timestamp = msg0->header.stamp.sec + msg0->header.stamp.nanosec * 1e-9;
  if (ordered) {
    if (ordered_stop.load(std::memory_order_relaxed)) return;
    // Full-rate X5 mode: all valid pairs proceed to the bounded FIFO. Keep the
    // original token budget only for explicitly sub-30-Hz configurations.
    const double target = _app->get_params().track_frequency;
    const double right = msg1->header.stamp.sec + msg1->header.stamp.nanosec * 1e-9;
    if (std::abs(right - timestamp) > 0.001) { ++skew_skips; return; }
    if (prev_pair_time >= 0) {
      if (timestamp <= prev_pair_time) {
        std::lock_guard<std::mutex> lock(camera_queue_mtx);
        return ordered_fault("non-increasing stereo stamp");
      }
      if (target < 30.) cam_tokens = std::min(3., cam_tokens + (timestamp - prev_pair_time) * target);
    }
    prev_pair_time = timestamp;
    if (target < 30.) {
      if (cam_tokens < 1.) { ++rate_skips; return; }
      cam_tokens -= 1.;
    }
  } else {
    double time_delta = 1.0 / _app->get_params().track_frequency;
    if (camera_last_timestamp.find(cam_id0) != camera_last_timestamp.end() && timestamp < camera_last_timestamp.at(cam_id0) + time_delta)
      return;
    camera_last_timestamp[cam_id0] = timestamp;
  }

  Perf row;
  auto *profile = profile_enabled ? &row : nullptr;
  if (profile) {
    auto receipt = [&](int eye, int64_t ns) {
      const auto &recent = eye_input[eye].receipts;
      const auto found = std::find_if(recent.rbegin(), recent.rend(),
                                      [&](const auto &entry) { return entry.first == ns; });
      return found == recent.rend() ? Perf::Time{} : found->second;
    };
    const auto left = receipt(0, rclcpp::Time(msg0->header.stamp).nanoseconds());
    const auto right = receipt(1, rclcpp::Time(msg1->header.stamp).nanoseconds());
    auto seconds = [](Perf::Time time) {
      return time == Perf::Time{} ? -1.0 : std::chrono::duration<double>(time.time_since_epoch()).count();
    };
    row.left_callback_mono_s = seconds(left);
    row.right_callback_mono_s = seconds(right);
    row.pair_callback_mono_s = seconds(pair_callback);
    row.stereo_sync_wait_ms = left == Perf::Time{} || right == Perf::Time{}
                                ? -1.0 : Perf::ms(std::max(left, right), pair_callback);
    row.stereo_arrival_skew_ms = left == Perf::Time{} || right == Perf::Time{}
                                  ? -1.0 : std::abs(Perf::ms(left, right));
  }
  ov_core::FrameTimer convert(profile, &Perf::convert_ms);
  // Get the image
  cv_bridge::CvImageConstPtr cv_ptr0;
  try {
    cv_ptr0 = cv_bridge::toCvShare(msg0, sensor_msgs::image_encodings::MONO8);
  } catch (cv_bridge::Exception &e) {
    PRINT_ERROR(OV_CONSOLE_TEXT("cv_bridge exception: %s",
            "图像格式转换异常：%s"), e.what());
    return;
  }

  // Get the image
  cv_bridge::CvImageConstPtr cv_ptr1;
  try {
    cv_ptr1 = cv_bridge::toCvShare(msg1, sensor_msgs::image_encodings::MONO8);
  } catch (cv_bridge::Exception &e) {
    PRINT_ERROR(OV_CONSOLE_TEXT("cv_bridge exception: %s",
            "图像格式转换异常：%s"), e.what());
    return;
  }

  convert.stop();
  ov_core::FrameTimer copy(profile, &Perf::copy_ms);
  // Create the measurement
  ov_core::CameraData message;
  message.timestamp = cv_ptr0->header.stamp.sec + cv_ptr0->header.stamp.nanosec * 1e-9;
  message.sensor_ids.push_back(cam_id0);
  message.sensor_ids.push_back(cam_id1);
  // BGR8 -> MONO8 conversion allocated an OpenCV-owned output. Its Mat
  // reference keeps those pixels alive. Shared MONO8 may alias the ROS message
  // instead, so keep the owning clone for it and all other source encodings.
  auto own_gray = [](const auto &src, const cv_bridge::CvImageConstPtr &gray) -> cv::Mat {
    if (src->encoding == sensor_msgs::image_encodings::BGR8 && gray->image.u) return gray->image;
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
      if (unmasked_eye[eye].size() != size) unmasked_eye[eye] = cv::Mat::zeros(size, CV_8U);
      message.masks.push_back(unmasked_eye[eye]);
    }
  }

  // append it to our queue of images
  std::lock_guard<std::mutex> lck(camera_queue_mtx);
  if (ordered) {
    if (ordered_stop) return;
    if (!incident_dir.empty()) {
      if (incident_pairs.size() == 96) incident_pairs.pop_front();
      incident_pairs.push_back({rclcpp::Time(msg0->header.stamp).nanoseconds(), rclcpp::Time(msg1->header.stamp).nanoseconds(),
                                message.images[0], message.images[1]});
    }
    // DDS discovery can bring the camera online before the first IMU sample.
    // Hold a bounded startup window until its measurement-time coverage is known.
    if (camera_queue.size() >= (newest_imu < 0 ? 64u : 24u))
      return ordered_fault(newest_imu < 0 ? "no IMU during stereo startup" : "stereo queue full; worker overloaded");
    if (profile_enabled) {
      row.rx_tid = Perf::tid();
      row.rx_cpu = Perf::cpu();
      row.timestamp = timestamp;
      row.enqueued = Perf::Clock::now();
      if (timestamp + coverage_offset <= newest_imu) row.covered = row.enqueued;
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

ROS2Visualizer::~ROS2Visualizer() { stop_ordered(); }

void ROS2Visualizer::stop_ordered() {
  if (!ordered_worker.joinable()) return;
  {
    std::lock_guard<std::mutex> lock(camera_queue_mtx);
    ordered_stop = true;
  }
  ready.notify_one();
  prepare_ready.notify_one();
  ordered_worker.join();
  preview_ready.notify_one();
  {
    std::lock_guard<std::mutex> lock(pose_mutex);
    pose_done = true;
  }
  pose_ready.notify_one();
  if (preparation_worker.joinable()) preparation_worker.join();
  {
    std::lock_guard<std::mutex> lock(diagnostics_mtx);
    diagnostics_done = true;
  }
  diagnostics_ready.notify_one();
  diagnostics_worker.join();
  if (trajectory_file.is_open()) {
    trajectory_file.close();
    if (!trajectory_file || diagnostics_dropped)
      RCLCPP_WARN(_node->get_logger(), "轨迹可能不完整，诊断队列丢弃=%zu 帧。", diagnostics_dropped);
  }
  // Flush the local recording before waiting on potentially slow DDS calls.
  if (preview_worker.joinable()) preview_worker.join();
  pose_worker.join();
  RCLCPP_INFO(_node->get_logger(), OV_CONSOLE_TEXT("ordered: pose_sent=%zu live_replaced=%zu output_errors=%zu",
            "【退出统计】已发送位姿=%zu 条，跳过过期实时帧=%zu 帧，发布异常=%zu 次"), pose_sent, pose_replaced, output_errors);
  if (drift_enabled) {
    drift_log << "【记录结束】诊断队列丢弃=" << diagnostics_dropped << " 帧\n";
    drift_file.close(); drift_log.close();
    if (!drift_file || !drift_log) RCLCPP_ERROR(_node->get_logger(), "漂移记录未完整写入，请检查磁盘空间。");
  }
  if (console_write_failures) RCLCPP_WARN(_node->get_logger(), OV_CONSOLE_TEXT("console frame logs not fully written=%zu (output sink unavailable)",
            "【日志】有 %zu 帧的日志未完整写入（输出端不可用）。"), console_write_failures);
  if (diagnostics_dropped) RCLCPP_WARN(_node->get_logger(), OV_CONSOLE_TEXT("diagnostic jobs omitted (profile or console)=%zu",
            "【日志】未写入的诊断任务（逐帧统计或终端日志）=%zu 个"), diagnostics_dropped);
  for (int eye = 0; eye < 2; ++eye) {
    const auto &s = eye_input[eye];
    if (s.messages > 1 && s.last_ns > s.first_ns)
      RCLCPP_INFO(_node->get_logger(), OV_CONSOLE_TEXT("ordered: raw_eye=%d messages=%zu source_hz=%.3f gaps_above_50ms=%zu max_gap_ms=%.3f",
            "【相机输入】相机编号=%d，收到=%zu 张，输入频率=%.3f 赫兹，超过 50 毫秒的间隔=%zu 次，最大间隔=%.3f 毫秒"), eye,
                  s.messages, (s.messages - 1) * 1e9 / (s.last_ns - s.first_ns), s.long_gaps, s.max_gap_ns * 1e-6);
  }
  if (!incident_reason.empty() && !incident_dir.empty()) write_incident();
  RCLCPP_INFO(_node->get_logger(), OV_CONSOLE_TEXT("ordered: imu_rx=%zu imu_fed=%zu max_imu_gap_ms=%.3f cam_accepted=%zu frames_done=%zu queue_peak=%zu rate_skips=%zu skew_skips=%zu overload_skips_total=%zu",
            "【退出统计】惯性数据：收到=%zu 条，送入估计器=%zu 条，最大间隔=%.3f 毫秒；双目图像：接收=%zu 对，处理完成=%zu 对，队列峰值=%zu 对；按频率跳过=%zu 对，时间不同步跳过=%zu 对，累计过载跳帧=%zu 对"),
              imu_count, imu_fed, largest_imu_gap * 1000, cam_count, frames_done, max_depth, rate_skips, skew_skips, overload_skips);
}

namespace {
uint64_t steady_microseconds() {
  return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
} // namespace

void ROS2Visualizer::mark_worker_phase(WorkerPhase phase) {
  worker_progress.store((steady_microseconds() << 3) | static_cast<uint64_t>(phase), std::memory_order_relaxed);
}

void ROS2Visualizer::ordered_fault(const char *reason) {
  if (incident_reason.empty()) incident_reason = reason;
  const auto snapshot = worker_progress.load(std::memory_order_relaxed);
  static const char *const names[] = {OV_CONSOLE_TEXT("waiting", "等待"), OV_CONSOLE_TEXT("imu_feed", "送入惯性数据"), OV_CONSOLE_TEXT("estimate", "估计"), OV_CONSOLE_TEXT("publish", "发布"), OV_CONSOLE_TEXT("profile_or_log", "统计或日志")};
  const auto phase_age_ms = snapshot ? (steady_microseconds() - (snapshot >> 3)) * .001 : 0.;
  const char *display_reason = reason;
  if (ov_core::chinese_console()) {
    static const struct { const char *id, *text; } reasons[] = {
      {"non-increasing IMU timestamp", "惯性数据时间戳未递增"},
      {"IMU gap above 20 ms", "惯性数据间隔超过 20 毫秒"},
      {"IMU buffer full; camera stalled", "惯性缓冲区已满，相机输入停滞"},
      {"non-increasing stereo stamp", "双目图像时间戳未递增"},
      {"no IMU during stereo startup", "启动双目处理时未收到惯性数据"},
      {"stereo queue full; worker overloaded", "双目图像队列已满，估计线程处理不过来"},
      {"non-increasing calibrated camera to IMU time boundary", "校准后的相机到惯性时间边界未递增"},
      {"invalid calibrated camera to IMU time boundary", "校准后的相机到惯性时间边界无效"},
    };
    for (const auto &r : reasons) if (std::strcmp(r.id, reason) == 0) { display_reason = r.text; break; }
  }
  RCLCPP_ERROR(_node->get_logger(), OV_CONSOLE_TEXT("ordered: %s; stopping estimator output, restart after checking inputs "
                                   "(stereo_pending=%zu imu_pending=%zu latest_imu_minus_front_cam_ms=%.1f "
                                   "prepared_head=%s worker_phase=%s phase_wall_ms=%.1f)",
            "【定位故障】%s；已停止输出位姿，请检查输入后重启。待处理双目=%zu 对，待处理惯性数据=%zu 条，最新惯性数据与队首图像的时间差=%.1f 毫秒，队首已预处理=%s，估计线程阶段=%s，该阶段已用=%.1f 毫秒"),
               display_reason, camera_queue.size(), imu_queue.size(),
               camera_queue.empty() ? 0.0 : 1000 * (newest_imu - camera_queue.front().timestamp - coverage_offset),
               !pipeline_preparation ? OV_CONSOLE_TEXT("disabled", "未启用") : (prepared_front ? OV_CONSOLE_TEXT("yes", "是") : OV_CONSOLE_TEXT("no", "否")),
               snapshot ? names[snapshot & 7] : OV_CONSOLE_TEXT("startup", "启动"), phase_age_ms);
  ordered_stop = true;
  prepare_ready.notify_one();
  ready.notify_one();
}

// Called after the executor and both workers have stopped. No I/O on acquisition threads.
void ROS2Visualizer::write_incident() {
  try {
    auto output = [&](const std::string &name) {
      std::ofstream file;
      file.exceptions(std::ios::badbit | std::ios::failbit);
      file.open(incident_dir + "/" + name, std::ios::binary);
      return file;
    };
    auto pairs = output("pairs.csv");
    pairs << "index,left_ns,right_ns\n";
    size_t i = 0;
    for (const auto &pair : incident_pairs) {
      for (int eye = 0; eye < 2; ++eye) {
        const auto &img = eye ? pair.right : pair.left;
        auto file = output(std::to_string(i) + (eye ? "-right.pgm" : "-left.pgm"));
        file << "P5\n" << img.cols << ' ' << img.rows << "\n255\n";
        for (int y = 0; y < img.rows; ++y) file.write(img.ptr<char>(y), img.cols);
        file.close();
      }
      pairs << i++ << ',' << pair.left_ns << ',' << pair.right_ns << '\n';
    }
    pairs.close();
    auto imu = output("imu0.csv");
    imu << "stamp_ns,wx,wy,wz,ax,ay,az,gyro_dt_us,accel_dt_us,gyro_cal,accel_cal\n" << std::setprecision(17);
    for (const auto &m : incident_imu) {
      imu << std::llround(m.timestamp * 1e9);
      for (const auto &v : {m.wm, m.am}) imu << ',' << v.x() << ',' << v.y() << ',' << v.z();
      imu << ',' << m.gyro_dt_us << ',' << m.accel_dt_us << ',' << m.gyro_cal << ',' << m.accel_cal << '\n';
    }
    imu.close();
    auto done = output("complete.txt");
    done << incident_reason << '\n' << i << " stereo pairs, " << incident_imu.size() << " IMU samples\n";
    done.close();
    RCLCPP_INFO(_node->get_logger(), OV_CONSOLE_TEXT("Saved fault window to %s",
            "【现场记录】故障窗口已保存至 %s"), incident_dir.c_str());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(_node->get_logger(), OV_CONSOLE_TEXT("Incomplete fault window in %s: %s",
            "【现场记录】%s 中的故障窗口未保存完整：%s"), incident_dir.c_str(), e.what());
  }
}

// Slow output devices must not hold the frame FIFO. Only diagnostic records
// may be lost if the writer stays blocked; counted and reported at shutdown.
void ROS2Visualizer::diagnostics_loop() {
  std::string last_zero;
  size_t last_print = 0;
  bool write_error = false;
  for (;;) {
    std::deque<DiagnosticJob> batch;
    {
      std::unique_lock<std::mutex> lock(diagnostics_mtx);
      diagnostics_ready.wait(lock, [&] { return diagnostics_done || !diagnostics_queue.empty(); });
      if (diagnostics_queue.empty()) return;
      batch.swap(diagnostics_queue);
    }
    // X5 little-endian: int64 IMU nanoseconds, then float64 x y z qx qy qz qw.
    // Flush before terminal output; an interrupted session needs no file footer.
    if (trajectory_file.is_open()) {
      static_assert(sizeof(double) == 8, "OVTRAJ01 requires binary64");
      for (const auto &job : batch) {
        if (job.row.pose_stamp_ns < 0) continue;
        trajectory_file.write(reinterpret_cast<const char *>(&job.row.pose_stamp_ns), 8);
        trajectory_file.write(reinterpret_cast<const char *>(job.pose_values.data()), 7 * sizeof(double));
      }
      if (!trajectory_file.flush()) {
        trajectory_file.close();
        RCLCPP_ERROR(_node->get_logger(), "轨迹写入失败，已停止记录轨迹。请检查磁盘空间。");
      }
    }
    for (const auto &job : batch) {
      if (!job.console.empty()) {
        // Do not retry a partial log: stdout can be a permanently full pipe.
        const auto n = std::fwrite(job.console.data(), 1, job.console.size(), stdout);
        const auto flushed = std::fflush(stdout);
        if (flushed != 0 || n != job.console.size() || std::ferror(stdout)) {
          ++console_write_failures;
          std::clearerr(stdout);
        }
      }
      const auto &row = job.row;
      if (profile_enabled) {
        row.write(performance_file);
        for (const auto &span : row.spans)
          stage_file << row.timestamp << ',' << span.name << ',' << std::chrono::duration<double>(span.begin.time_since_epoch()).count()
                     << ',' << std::chrono::duration<double>(span.end.time_since_epoch()).count() << '\n';
      }
      if (job.drift) {
        const auto &t = *job.drift;
        t.write(drift_file, job.number, row.timestamp, row.pose_stamp_ns);
        if (last_print == 0 || job.number - last_print >= 30 || (last_zero != t.zero && job.number - last_print >= 8)) {
          const auto text = drift_summary(t, row, job.number);
          drift_log << text << '\n';
          drift_log.flush(); drift_file.flush();
          RCLCPP_INFO(_node->get_logger(), "%s", text.c_str());
          last_zero = t.zero; last_print = job.number;
        }
        if (!write_error && (!drift_log || !drift_file)) {
          write_error = true;
          RCLCPP_ERROR(_node->get_logger(), "漂移记录写入失败，本次数据可能不完整。请检查磁盘空间。");
        }
      }
      if (profile_enabled && job.number % 30 == 0)
        RCLCPP_INFO(_node->get_logger(), OV_CONSOLE_TEXT("profile stamp=%.6f %s compute=%.2f queue=%.2f imu_wait=%.2f klt_wall=%.2f "
                    "msckf=%.2f slam=%.2f publish=%.2f log=%.2f ms tracks=%.0f/%.0f inliers=%.0f/%.0f "
                    "total=%.2f imu_q=%.0f imu_cb_max=%.3f imu_arrival_max=%.2f new/lost=%.0f/%.0f klt_tids=%.0f cpu_rx/est=%.0f/%.0f",
            "【逐帧诊断】图像时间=%.6f 秒，阶段=%s；耗时（毫秒）：计算=%.2f，排队=%.2f，等待惯性数据=%.2f，光流跟踪=%.2f，多状态约束更新=%.2f，地标更新=%.2f，发布=%.2f，日志=%.2f；左右跟踪点=%.0f/%.0f，内点/候选=%.0f/%.0f，总耗时=%.2f 毫秒，惯性队列=%.0f 条，惯性回调最长=%.3f 毫秒，到达间隔最长=%.2f 毫秒，新增/丢失点=%.0f/%.0f，光流线程数=%.0f，接收/估计所用核=%.0f/%.0f"),
                    row.timestamp, (ov_core::chinese_console() ? (std::strcmp(row.phase, "track") == 0 ? "跟踪" : "初始化") : row.phase), row.frame_compute_ms, row.queue_wait_ms, row.imu_wait_ms, row.klt_wall_ms,
                    row.msckf_total_ms, row.slam_update_ms, row.publish_ms, row.log_ms, row.tracked_left, row.tracked_right,
                    row.msckf_inliers, row.msckf_candidates, row.frame_total_ms, row.imu_queue_size, row.imu_callback_ms,
                    row.imu_interarrival_ms, row.newly_added_features, row.lost_features, row.klt_threads, row.rx_cpu, row.est_cpu);
      if (job.number % 120 == 0) {
        RCLCPP_INFO(_node->get_logger(), OV_CONSOLE_TEXT("ordered: frames=%zu window_max_est_ms=%.1f window_max_viz_ms=%.1f "
                                        "window_max_cam_backlog_ms=%.1f trail_points=%zu overload_skips_total=%zu",
            "【实时处理】累计处理=%zu 对；最近 120 对：估计最长=%.1f 毫秒，可视化发布最长=%.1f 毫秒，取图时最大积压时间差=%.1f 毫秒；显示轨迹点=%zu，累计过载跳帧=%zu 对"),
                    job.number, job.est, job.viz, job.backlog, job.trail_points, job.skips);
      }
    }
  }
}

// Prepare only the head of the existing bounded FIFO. The estimator cannot pop
// it until prepared_front is committed under the same lock. The next frame's
// pixels can be processed while the estimator updates this frame's state.
void ROS2Visualizer::prepare_loop() {
  for (;;) {
    ov_core::CameraData cam;
    {
      std::unique_lock<std::mutex> lock(camera_queue_mtx);
      prepare_ready.wait(lock, [&] { return ordered_stop || (newest_imu >= 0 && !camera_queue.empty() && !prepared_front); });
      if (ordered_stop) return;
      cam = camera_queue.front(); // owning cv::Mat headers, not a new image copy
    }
    Perf timing;
    auto prepared = std::make_unique<ov_core::PreparedKltFrame>();
    // Build pyramids ahead; detect FAST only in cells requested by the tracker.
    try {
      Perf::current() = profile_enabled ? &timing : nullptr;
      _app->prepare_ordered_camera(cam, *prepared);
      Perf::current() = nullptr;
    } catch (const std::exception &e) {
      Perf::current() = nullptr;
      std::lock_guard<std::mutex> lock(camera_queue_mtx);
      ordered_fault(e.what());
      return;
    }
    std::lock_guard<std::mutex> lock(camera_queue_mtx);
    if (ordered_stop) return;
    prepared_timing = std::move(timing);
    prepared_front = std::move(prepared);
    ready.notify_one();
  }
}

void ROS2Visualizer::ordered_loop() {
  using Clock = std::chrono::steady_clock;
  using Milliseconds = std::chrono::duration<double, std::milli>;
  double fed_until = -1;
  double previous_end = -1;
  double max_est_ms = 0, max_viz_ms = 0, max_backlog_ms = 0;
  while (true) {
    mark_worker_phase(WorkerPhase::Waiting);
    ov_core::CameraData cam;
    std::vector<ov_core::ImuData> batch;
    Perf row;
    std::unique_ptr<ov_core::PreparedKltFrame> prepared;
    Perf::Time dequeued;
    size_t pending_pairs = 0;
    {
      std::unique_lock<std::mutex> lock(camera_queue_mtx);
      ready.wait(lock, [&] { return ordered_stop || (!camera_queue.empty() && (!pipeline_preparation || prepared_front) && newest_imu >= camera_queue.front().timestamp + coverage_offset); });
      if (ordered_stop) return;
      const double backlog = newest_cam - camera_queue.front().timestamp;
      max_backlog_ms = std::max(max_backlog_ms, 1000 * backlog);
      const auto queue_depth = camera_queue.size();
      pending_pairs = queue_depth - 1;
      // Measurement-time span can grow during burst delivery even when the oldest
      // frame has spent little wall time in the queue. Consume every admitted
      // stereo pair in FIFO order; the bounded admission fault exposes overload.
      if (profile_enabled) {
        row = pending_profile.front();
        pending_profile.pop_front();
        row.phase = ordered_pose_started ? "track" : "init";
        row.queue_size = queue_depth;
        row.queue_span_ms = backlog * 1000;
        dequeued = Clock::now();
        row.dequeue_mono_s = std::chrono::duration<double>(dequeued.time_since_epoch()).count();
        row.est_tid = Perf::tid();
        row.est_cpu = Perf::cpu();
        row.opencv_threads = cv::getNumThreads();
        row.imu_queue_size = imu_queue.size();
        if (!imu_queue.empty()) {
          row.imu_oldest_age_ms = Perf::ms(imu_arrivals.front(), dequeued);
          row.imu_queue_span_ms = 1000 * (newest_imu - imu_queue.front().timestamp);
        }
        row.imu_callbacks = imu_callbacks;
        row.imu_interarrival_ms = max_imu_interarrival_ms;
        row.imu_callback_ms = max_imu_callback_ms;
        imu_callbacks = 0;
        max_imu_interarrival_ms = max_imu_callback_ms = 0;
        row.queue_wait_ms = Perf::ms(row.enqueued, dequeued);
        row.imu_wait_ms = Perf::ms(row.enqueued, row.covered);
        row.ready_wait_ms = row.queue_wait_ms - row.imu_wait_ms;
      }
      cam = std::move(camera_queue.front());
      camera_queue.pop_front();
      if (pipeline_preparation) {
        prepared = std::move(prepared_front);
        if (profile_enabled) {
          row.preprocess_ms = prepared_timing.preprocess_ms;
          row.pyramid_ms = prepared_timing.pyramid_ms;
          row.spans = std::move(prepared_timing.spans);
        }
        prepare_ready.notify_one();
      }
      const double end = cam.timestamp + coverage_offset;
      if (end <= previous_end) return ordered_fault("non-increasing calibrated camera to IMU time boundary");
      previous_end = end;
      if (fed_until < 0 && (imu_queue.empty() || imu_queue.front().timestamp > end)) continue;
      while (fed_until < end && !imu_queue.empty()) {
        batch.push_back(imu_queue.front());
        fed_until = batch.back().timestamp;
        imu_queue.pop_front();
        if (profile_enabled) imu_arrivals.pop_front();
      }
    }
    FrameConsole console;
    row.imu_batch_samples = batch.size();
    Perf::current() = profile_enabled ? &row : nullptr;
    const auto begin = Clock::now();
    mark_worker_phase(WorkerPhase::FeedingImu);
    for (const auto &imu : batch) _app->feed_measurement_imu(imu);
    imu_fed += batch.size();
    mark_worker_phase(WorkerPhase::Estimating);
    auto drift = drift_enabled ? std::make_unique<DriftTrace>() : nullptr;
    if (drift) {
      DriftTrace::Scope scope(drift.get());
      _app->feed_measurement_camera(cam, prepared.get(), pending_pairs);
    } else {
      _app->feed_measurement_camera(cam, prepared.get(), pending_pairs);
    }
    if (_app->get_state()->_options.do_calib_camera_timeoffset) {
      // Only this worker reads EKF state. Hand the post-update time shift to
      // ingress under the FIFO lock before it is used for the next exposure.
      const double next_offset = _app->get_state()->_calib_dt_CAMtoIMU->value()(0);
      std::lock_guard<std::mutex> lock(camera_queue_mtx);
      if (!std::isfinite(next_offset)) {
        Perf::current() = nullptr;
        return ordered_fault("invalid calibrated camera to IMU time boundary");
      }
      if (profile_enabled && next_offset != coverage_offset) {
        for (auto &pending : pending_profile) {
          if (pending.timestamp + next_offset > newest_imu) pending.covered = Perf::Time{};
          else if (pending.covered == Perf::Time{}) pending.covered = Perf::Clock::now();
        }
      }
      coverage_offset = next_offset;
    }
    ++frames_done;
    if (!rclcpp::ok() || ordered_stop.load(std::memory_order_relaxed)) { Perf::current() = nullptr; return; }
    const auto after_est = Clock::now();
    mark_worker_phase(WorkerPhase::Publishing);
    // A successful ZUPT also advances the real state and its covariance. Once
    // ready, publish only states actually propagated to this camera stamp.
    ordered_pose_started = ordered_pose_started || _app->initialized() || _app->stationary_update_accepted();
    ordered_pose_current = ordered_pose_started && _app->pose_valid() && _app->get_state()->_timestamp == cam.timestamp;
    if (!_app->pose_valid()) {
      std::lock_guard<std::mutex> lock(pose_mutex);
      if (pending_pose) ++pose_replaced;
      pending_pose.reset();
    }
    ordered_state_imu_time = previous_end;
    visualize();
    if (preview_requested.load(std::memory_order_relaxed)) {
      std::unique_lock<std::mutex> lock(preview_mutex, std::try_to_lock);
      if (lock && preview_requested.exchange(false)) {
        preview_frame = std::make_unique<TrackPreview>(_app->snapshot_track_preview(std::llround(cam.timestamp * 1e9)));
        preview_ready.notify_one();
      }
    }
    // Ordered pose, odometry and TF share the completed exposure snapshot.
    const auto finished = Clock::now();
    mark_worker_phase(WorkerPhase::Diagnostics);
    Perf::current() = nullptr;
    max_est_ms = std::max(max_est_ms, Milliseconds(after_est - begin).count());
    max_viz_ms = std::max(max_viz_ms, Milliseconds(Clock::now() - after_est).count());
    if (profile_enabled) {
      row.frame_total_ms = Perf::ms(row.enqueued, finished);
      row.frame_compute_ms = Perf::ms(dequeued, finished) - row.publish_ms - row.log_ms;
    }
    if (profile_enabled || !console.text.empty() || frames_done % 120 == 0) {
      {
        std::lock_guard<std::mutex> lock(diagnostics_mtx);
        if (diagnostics_queue.size() < 512)
          diagnostics_queue.push_back({std::move(row), frames_done, live_path.size(), overload_skips, max_est_ms, max_viz_ms,
                                       max_backlog_ms, std::move(console.text), std::move(drift), ordered_pose_values});
        else
          ++diagnostics_dropped;
      }
      diagnostics_ready.notify_one();
    }
    if (frames_done % 120 == 0) {
      max_est_ms = max_viz_ms = max_backlog_ms = 0;
    }
  }
}

void ROS2Visualizer::pose_output_loop() {
  for (;;) {
    std::unique_ptr<PoseOutput> snapshot;
    {
      std::unique_lock<std::mutex> lock(pose_mutex);
      pose_ready.wait(lock, [this] { return pose_done || pending_pose; });
      if (!pending_pose) return;
      snapshot = std::move(pending_pose);
    }
    const auto &output = *snapshot;
    try {
      const auto begin = Perf::Clock::now();
      pub_poseimu->publish(output.pose);
      const auto sent = Perf::Clock::now();
      ++pose_sent;
      if (!output.path.poses.empty()) pub_pathimu->publish(output.path);
      const auto path_end = Perf::Clock::now();
      if (output.odom) pub_odomimu->publish(*output.odom);
      if (!output.transforms.empty()) mTfBr->sendTransform(output.transforms);
      if (output.local_pose) pub_local_pose->publish(*output.local_pose);
      if (output.travel_pose) pub_travel_pose->publish(*output.travel_pose);
      if (profile_enabled) {
        using Seconds = std::chrono::duration<double>;
        pose_profile << rclcpp::Time(output.pose.header.stamp).nanoseconds() << ',' << Seconds(begin.time_since_epoch()).count()
                     << ',' << Seconds(sent.time_since_epoch()).count() << ',' << Seconds(path_end.time_since_epoch()).count() << '\n';
      }
      auto send_cloud = [&](const auto &pub, const auto &points) {
        auto cloud = ROSVisualizerHelper::get_ros_pointcloud(_node, points);
        cloud.header.stamp = output.pose.header.stamp;
        pub->publish(cloud);
      };
      if (output.interest & Msckf) send_cloud(pub_points_msckf, output.msckf);
      if (output.interest & Slam) send_cloud(pub_points_slam, output.slam);
      if (output.interest & Aruco) send_cloud(pub_points_aruco, output.aruco);
      if (output.interest & Sim) send_cloud(pub_points_sim, output.sim);
      unsigned interest = 0;
      if (pub_odomimu->get_subscription_count()) interest |= Odom;
      if (pub_pathimu->get_subscription_count()) interest |= Path;
      if (pub_points_msckf->get_subscription_count()) interest |= Msckf;
      if (pub_points_slam->get_subscription_count()) interest |= Slam;
      if (pub_points_aruco->get_subscription_count()) interest |= Aruco;
      if (_sim && pub_points_sim->get_subscription_count()) interest |= Sim;
      output_interest.store(interest, std::memory_order_relaxed);
    } catch (const std::exception &e) {
      ++output_errors;
      RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000,
                           OV_CONSOLE_TEXT("Live output failed: %s", "实时发布失败，继续板端定位：%s"), e.what());
    }
  }
}

void ROS2Visualizer::publish_state() {

  // Get the current state
  std::shared_ptr<State> state = _app->get_state();

  // We want to publish in the IMU clock frame
  // The timestamp in the state will be the last camera time
  double t_ItoC = state->_calib_dt_CAMtoIMU->value()(0);
  // The visual update can change dt after propagation. The new dt applies to
  // the next interval; it must not re-date this state beyond its IMU coverage.
  const double timestamp_inI = ordered ? ordered_state_imu_time : state->_timestamp + t_ItoC;

  // Create pose of IMU (note we use the bag time)
  geometry_msgs::msg::PoseWithCovarianceStamped poseIinM;
  poseIinM.header.stamp = ROSVisualizerHelper::get_time_from_seconds(timestamp_inI);
  poseIinM.header.frame_id = "global";
  poseIinM.pose.pose.orientation.x = state->_imu->quat()(0);
  poseIinM.pose.pose.orientation.y = state->_imu->quat()(1);
  poseIinM.pose.pose.orientation.z = state->_imu->quat()(2);
  poseIinM.pose.pose.orientation.w = state->_imu->quat()(3);
  poseIinM.pose.pose.position.x = state->_imu->pos()(0);
  poseIinM.pose.pose.position.y = state->_imu->pos()(1);
  poseIinM.pose.pose.position.z = state->_imu->pos()(2);

  // Finally set the covariance in the message (in the order position then orientation as per ros convention)
  std::vector<std::shared_ptr<Type>> statevars;
  statevars.push_back(state->_imu->pose()->p());
  statevars.push_back(state->_imu->pose()->q());
  Eigen::Matrix<double, 6, 6> covariance_posori = StateHelper::get_marginal_covariance(_app->get_state(), statevars);
  for (int r = 0; r < 6; r++) {
    for (int c = 0; c < 6; c++) {
      poseIinM.pose.covariance[6 * r + c] = covariance_posori(r, c);
    }
  }
  geometry_msgs::msg::PoseStamped posetemp;
  posetemp.header = poseIinM.header;
  posetemp.pose = poseIinM.pose.pose;
  if (ordered) {
    if (auto *row = Perf::current()) {
      row->pose_stamp_ns = rclcpp::Time(posetemp.header.stamp).nanoseconds();
      const auto &p = posetemp.pose.position;
      const auto &q = posetemp.pose.orientation;
      ordered_pose_values = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
    }
    auto snapshot = std::make_unique<PoseOutput>();
    auto &output = *snapshot;
    output.interest = output_interest.load(std::memory_order_relaxed);
    if (output.interest & Msckf) output.msckf = _app->get_good_features_MSCKF();
    if (output.interest & Slam) output.slam = _app->get_features_SLAM();
    if (output.interest & Aruco) output.aruco = _app->get_features_ARUCO();
    if (output.interest & Sim) output.sim = _sim->get_map_vec();
    // This estimate has its own translation history, not the EKF covariance or TF.
    if (pub_local_pose && _app->local_pose().stamp == state->_timestamp) {
      const auto &p = _app->local_pose().position;
      output.local_pose = std::make_unique<geometry_msgs::msg::PoseStamped>(posetemp);
      output.local_pose->header.frame_id = "vio_local";
      output.local_pose->pose.position.x = p[0];
      output.local_pose->pose.position.y = p[1];
      output.local_pose->pose.position.z = p[2];
    }
    if (pub_travel_pose && _app->travel_pose().stamp == state->_timestamp) {
      const auto &p = _app->travel_pose().position;
      const auto q = _app->travel_quaternion();
      output.travel_pose = std::make_unique<geometry_msgs::msg::PoseStamped>(posetemp);
      output.travel_pose->header.frame_id = "vio_travel";
      auto &pose = output.travel_pose->pose;
      pose.position.x = p[0];
      pose.position.y = p[1];
      pose.position.z = p[2];
      pose.orientation.x = q[0];
      pose.orientation.y = q[1];
      pose.orientation.z = q[2];
      pose.orientation.w = q[3];
    }
    output.pose = std::move(poseIinM);
    // No DDS send and no forward extrapolation here. In particular, fed_until
    // is an IMU timestamp, not another camera time to shift by t_ItoC.
    if (publish_global2imu_tf) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = posetemp.header;
      tf.child_frame_id = "imu";
      tf.transform.rotation = posetemp.pose.orientation;
      tf.transform.translation.x = posetemp.pose.position.x;
      tf.transform.translation.y = posetemp.pose.position.y;
      tf.transform.translation.z = posetemp.pose.position.z;
      output.transforms.push_back(std::move(tf));
    }
    if (publish_calibration_tf) {
      for (const auto &calib : state->_calib_IMUtoCAM) {
        auto tf = ROSVisualizerHelper::get_stamped_transform_from_pose(_node, calib.second, true);
        tf.header.stamp = posetemp.header.stamp;
        tf.header.frame_id = "imu";
        tf.child_frame_id = "cam" + std::to_string(calib.first);
        output.transforms.push_back(std::move(tf));
      }
    }
    if (output.interest & Odom) {
      Eigen::Vector3d w;
      double angular_variance;
      if (_app->get_propagator()->measured_angular_rate(state, timestamp_inI, w, angular_variance)) {
        output.odom = std::make_unique<nav_msgs::msg::Odometry>();
        auto &odom = *output.odom;
        odom.header = posetemp.header;
        odom.child_frame_id = "imu";
        odom.pose = output.pose.pose;
        const Eigen::Matrix3d r = state->_imu->Rot();
        const Eigen::Vector3d v = r * state->_imu->vel();
        odom.twist.twist.linear.x = v.x();
        odom.twist.twist.linear.y = v.y();
        odom.twist.twist.linear.z = v.z();
        odom.twist.twist.angular.x = w.x();
        odom.twist.twist.angular.y = w.y();
        odom.twist.twist.angular.z = w.z();
        const Eigen::Matrix3d velocity_cov = r * StateHelper::get_marginal_covariance(state, {state->_imu->v()}) * r.transpose();
        for (int k = 0; k < 3; ++k) {
          for (int j = 0; j < 3; ++j) odom.twist.covariance[k * 6 + j] = velocity_cov(k, j);
          odom.twist.covariance[(k + 3) * 6 + k + 3] = angular_variance;
        }
      } else {
        RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000, OV_CONSOLE_TEXT("ordered: odometry unavailable: no bracketing gyro sample",
            "【里程计】缺少覆盖当前时刻的陀螺仪样本，暂不能输出里程计。"));
      }
    }
    if (last_path_sample < 0 || timestamp_inI - last_path_sample >= 0.25) {
      last_path_sample = timestamp_inI;
      if (live_path.size() == 256) live_path.pop_front();
      live_path.push_back(posetemp);
      if (output.interest & Path) {
        output.path.header = posetemp.header;
        output.path.poses.assign(live_path.begin(), live_path.end());
      }
    }
    {
      // Replace stale live data, never drop a measurement or a local record.
      std::lock_guard<std::mutex> lock(pose_mutex);
      if (pending_pose) ++pose_replaced;
      pending_pose.swap(snapshot);
    }
    pose_ready.notify_one();
    return;
  }
  pub_poseimu->publish(poseIinM);
  poses_imu.push_back(posetemp);

  // Create our path (imu)
  // NOTE: We downsample the number of poses as needed to prevent rviz crashes
  // NOTE: https://github.com/ros-visualization/rviz/issues/1107
  nav_msgs::msg::Path arrIMU;
  arrIMU.header.stamp = _node->now();
  arrIMU.header.frame_id = "global";
  for (size_t i = 0; i < poses_imu.size(); i += std::floor((double)poses_imu.size() / 16384.0) + 1) {
    arrIMU.poses.push_back(poses_imu.at(i));
  }
  {
    ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
    pub_pathimu->publish(arrIMU);
  }
}

namespace {
using FeaturePixels = std::unordered_map<size_t, cv::Point>;

cv::Mat render_preview(const TrackPreview &frame, std::map<size_t, FeaturePixels> &previous) {
  std::vector<cv::Mat> views;
  int width = 0, height = 0;
  for (const auto &eye : frame.images) {
    const auto id = eye.first;
    const cv::Mat &image = eye.second;
    if (image.empty()) continue;
    const double scale = std::min(1.0, 480.0 / image.cols);
    cv::Mat small, view;
    cv::resize(image, small, {}, scale, scale, cv::INTER_AREA);
    cv::cvtColor(small, view, cv::COLOR_GRAY2BGR);
    const auto &points = frame.points.at(id);
    const auto &ids = frame.ids.at(id);
    auto &last = previous[id];
    FeaturePixels current;
    for (size_t i = 0; i < points.size(); ++i) {
      const cv::Point pos = points[i].pt * scale;
      const auto feature = ids.at(i);
      auto old = last.find(feature);
      if (old != last.end()) cv::line(view, old->second, pos, {0, 200, 255}, 1);
      cv::circle(view, pos, 2, {0, 255, 0}, -1);
      current.emplace(feature, pos);
    }
    last = std::move(current);
    if (!frame.overlay.empty()) cv::putText(view, frame.overlay, {5, 18}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 0, 255}, 1);
    views.push_back(view);
    width += view.cols;
    height = std::max(height, view.rows);
  }
  cv::Mat mosaic = cv::Mat::zeros(height, width, CV_8UC3);
  int x = 0;
  for (const auto &eye : views) {
    eye.copyTo(mosaic(cv::Rect(x, 0, eye.cols, eye.rows)));
    x += eye.cols;
  }
  return mosaic;
}
} // namespace

void ROS2Visualizer::preview_loop() {
  using Clock = std::chrono::steady_clock;
  std::map<size_t, FeaturePixels> previous;
  int64_t last_stamp = 0;
  while (!ordered_stop) {
    const auto next = Clock::now() + std::chrono::milliseconds(100);
    try {
      const bool jpeg = preview_jpeg->get_subscription_count() > 0;
      const bool raw = preview_raw->get_subscription_count() > 0;
      if (!jpeg && !raw) {
        std::this_thread::sleep_until(next);
        continue;
      }
      std::unique_ptr<TrackPreview> frame;
      {
        std::unique_lock<std::mutex> lock(preview_mutex);
        preview_requested = true;
        preview_ready.wait_until(lock, next, [&] { return ordered_stop || preview_frame; });
        preview_requested = false;
        if (ordered_stop) return;
        frame = std::move(preview_frame);
      }
      if (!frame) continue;
      if (frame->stamp_ns - last_stamp > 500000000) previous.clear();
      last_stamp = frame->stamp_ns;
      const cv::Mat mosaic = render_preview(*frame, previous);
      std_msgs::msg::Header header;
      header.frame_id = "cam0";
      header.stamp = rclcpp::Time(frame->stamp_ns);
      if (!mosaic.empty() && jpeg) {
        sensor_msgs::msg::CompressedImage msg;
        msg.header = header;
        msg.format = "bgr8; jpeg compressed bgr8";
        if (cv::imencode(".jpg", mosaic, msg.data, {cv::IMWRITE_JPEG_QUALITY, 75})) preview_jpeg->publish(msg);
      }
      if (!mosaic.empty() && raw) preview_raw->publish(*cv_bridge::CvImage(header, "bgr8", mosaic).toImageMsg());
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000, "跳过特征预览帧：%s", e.what());
    }
    std::this_thread::sleep_until(next);
  }
}

void ROS2Visualizer::publish_images() {

  // Return if we have already visualized
  if (_app->get_state() == nullptr)
    return;
  if (last_visualization_timestamp_image == _app->get_state()->_timestamp && _app->initialized())
    return;
  last_visualization_timestamp_image = _app->get_state()->_timestamp;

  // Check if we have subscribers
  if (it_pub_tracks.getNumSubscribers() == 0)
    return;

  // Get our image of history tracks
  cv::Mat img_history = _app->get_historical_viz_image();
  if (img_history.empty())
    return;

  // Create our message
  std_msgs::msg::Header header;
  header.stamp = _node->now();
  header.frame_id = "cam0";
  sensor_msgs::msg::Image::SharedPtr exl_msg = cv_bridge::CvImage(header, "bgr8", img_history).toImageMsg();

  // Publish
  {
    ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
    it_pub_tracks.publish(exl_msg);
  }
}

void ROS2Visualizer::publish_features() {

  // Check if we have subscribers
  if (pub_points_msckf->get_subscription_count() == 0 && pub_points_slam->get_subscription_count() == 0 &&
      pub_points_aruco->get_subscription_count() == 0 && pub_points_sim->get_subscription_count() == 0)
    return;

  // Get our good MSCKF features
  std::vector<Eigen::Vector3d> feats_msckf = _app->get_good_features_MSCKF();
  sensor_msgs::msg::PointCloud2 cloud = ROSVisualizerHelper::get_ros_pointcloud(_node, feats_msckf);
  {
    ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
    pub_points_msckf->publish(cloud);
  }

  // Get our good SLAM features
  std::vector<Eigen::Vector3d> feats_slam = _app->get_features_SLAM();
  sensor_msgs::msg::PointCloud2 cloud_SLAM = ROSVisualizerHelper::get_ros_pointcloud(_node, feats_slam);
  {
    ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
    pub_points_slam->publish(cloud_SLAM);
  }

  // Get our good ARUCO features
  std::vector<Eigen::Vector3d> feats_aruco = _app->get_features_ARUCO();
  sensor_msgs::msg::PointCloud2 cloud_ARUCO = ROSVisualizerHelper::get_ros_pointcloud(_node, feats_aruco);
  {
    ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
    pub_points_aruco->publish(cloud_ARUCO);
  }

  // Skip the rest of we are not doing simulation
  if (_sim == nullptr)
    return;

  // Get our good SIMULATION features
  std::vector<Eigen::Vector3d> feats_sim = _sim->get_map_vec();
  sensor_msgs::msg::PointCloud2 cloud_SIM = ROSVisualizerHelper::get_ros_pointcloud(_node, feats_sim);
  {
    ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
    pub_points_sim->publish(cloud_SIM);
  }
}

void ROS2Visualizer::publish_groundtruth() {

  // Our groundtruth state
  Eigen::Matrix<double, 17, 1> state_gt;

  // We want to publish in the IMU clock frame
  // The timestamp in the state will be the last camera time
  double t_ItoC = _app->get_state()->_calib_dt_CAMtoIMU->value()(0);
  double timestamp_inI = _app->get_state()->_timestamp + t_ItoC;

  // Check that we have the timestamp in our GT file [time(sec),q_GtoI,p_IinG,v_IinG,b_gyro,b_accel]
  if (_sim == nullptr && (gt_states.empty() || !DatasetReader::get_gt_state(timestamp_inI, state_gt, gt_states))) {
    return;
  }

  // Get the simulated groundtruth
  // NOTE: we get the true time in the IMU clock frame
  if (_sim != nullptr) {
    timestamp_inI = _app->get_state()->_timestamp + _sim->get_true_parameters().calib_camimu_dt;
    if (!_sim->get_state(timestamp_inI, state_gt))
      return;
  }

  // Get the GT and system state state
  Eigen::Matrix<double, 16, 1> state_ekf = _app->get_state()->_imu->value();

  // Create pose of IMU
  geometry_msgs::msg::PoseStamped poseIinM;
  poseIinM.header.stamp = ROSVisualizerHelper::get_time_from_seconds(timestamp_inI);
  poseIinM.header.frame_id = "global";
  poseIinM.pose.orientation.x = state_gt(1, 0);
  poseIinM.pose.orientation.y = state_gt(2, 0);
  poseIinM.pose.orientation.z = state_gt(3, 0);
  poseIinM.pose.orientation.w = state_gt(4, 0);
  poseIinM.pose.position.x = state_gt(5, 0);
  poseIinM.pose.position.y = state_gt(6, 0);
  poseIinM.pose.position.z = state_gt(7, 0);
  {
    ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
    pub_posegt->publish(poseIinM);
  }

  // Append to our pose vector
  poses_gt.push_back(poseIinM);

  // Create our path (imu)
  // NOTE: We downsample the number of poses as needed to prevent rviz crashes
  // NOTE: https://github.com/ros-visualization/rviz/issues/1107
  nav_msgs::msg::Path arrIMU;
  arrIMU.header.stamp = _node->now();
  arrIMU.header.frame_id = "global";
  for (size_t i = 0; i < poses_gt.size(); i += std::floor((double)poses_gt.size() / 16384.0) + 1) {
    arrIMU.poses.push_back(poses_gt.at(i));
  }
  {
    ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
    pub_pathgt->publish(arrIMU);
  }

  // Publish our transform on TF
  geometry_msgs::msg::TransformStamped trans;
  trans.header.stamp = _node->now();
  trans.header.frame_id = "global";
  trans.child_frame_id = "truth";
  trans.transform.rotation.x = state_gt(1, 0);
  trans.transform.rotation.y = state_gt(2, 0);
  trans.transform.rotation.z = state_gt(3, 0);
  trans.transform.rotation.w = state_gt(4, 0);
  trans.transform.translation.x = state_gt(5, 0);
  trans.transform.translation.y = state_gt(6, 0);
  trans.transform.translation.z = state_gt(7, 0);
  if (publish_global2imu_tf) {
    {
      ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
      mTfBr->sendTransform(trans);
    }
  }

  //==========================================================================
  //==========================================================================

  // Difference between positions
  double dx = state_ekf(4, 0) - state_gt(5, 0);
  double dy = state_ekf(5, 0) - state_gt(6, 0);
  double dz = state_ekf(6, 0) - state_gt(7, 0);
  double err_pos = std::sqrt(dx * dx + dy * dy + dz * dz);

  // Quaternion error
  Eigen::Matrix<double, 4, 1> quat_gt, quat_st, quat_diff;
  quat_gt << state_gt(1, 0), state_gt(2, 0), state_gt(3, 0), state_gt(4, 0);
  quat_st << state_ekf(0, 0), state_ekf(1, 0), state_ekf(2, 0), state_ekf(3, 0);
  quat_diff = quat_multiply(quat_st, Inv(quat_gt));
  double err_ori = (180 / M_PI) * 2 * quat_diff.block(0, 0, 3, 1).norm();

  //==========================================================================
  //==========================================================================

  // Get covariance of pose
  std::vector<std::shared_ptr<Type>> statevars;
  statevars.push_back(_app->get_state()->_imu->q());
  statevars.push_back(_app->get_state()->_imu->p());
  Eigen::Matrix<double, 6, 6> covariance = StateHelper::get_marginal_covariance(_app->get_state(), statevars);

  // Calculate NEES values
  // NOTE: need to manually multiply things out to make static asserts work
  // NOTE: https://github.com/rpng/open_vins/pull/226
  // NOTE: https://github.com/rpng/open_vins/issues/236
  // NOTE: https://gitlab.com/libeigen/eigen/-/issues/1664
  Eigen::Vector3d quat_diff_vec = quat_diff.block(0, 0, 3, 1);
  Eigen::Vector3d cov_vec = covariance.block(0, 0, 3, 3).inverse() * 2 * quat_diff.block(0, 0, 3, 1);
  double ori_nees = 2 * quat_diff_vec.dot(cov_vec);
  Eigen::Vector3d errpos = state_ekf.block(4, 0, 3, 1) - state_gt.block(5, 0, 3, 1);
  double pos_nees = errpos.transpose() * covariance.block(3, 3, 3, 3).inverse() * errpos;

  //==========================================================================
  //==========================================================================

  // Update our average variables
  if (!std::isnan(ori_nees) && !std::isnan(pos_nees)) {
    summed_mse_ori += err_ori * err_ori;
    summed_mse_pos += err_pos * err_pos;
    summed_nees_ori += ori_nees;
    summed_nees_pos += pos_nees;
    summed_number++;
  }

  // Nice display for the user
  PRINT_INFO(REDPURPLE "error to gt => %.3f, %.3f (deg,m) | rmse => %.3f, %.3f (deg,m) | called %d times\n" RESET, err_ori, err_pos,
             std::sqrt(summed_mse_ori / summed_number), std::sqrt(summed_mse_pos / summed_number), (int)summed_number);
  PRINT_INFO(REDPURPLE "nees => %.1f, %.1f (ori,pos) | avg nees = %.1f, %.1f (ori,pos)\n" RESET, ori_nees, pos_nees,
             summed_nees_ori / summed_number, summed_nees_pos / summed_number);

  //==========================================================================
  //==========================================================================
}

void ROS2Visualizer::publish_loopclosure_information() {

  // Get the current tracks in this frame
  double active_tracks_time1 = -1;
  double active_tracks_time2 = -1;
  std::unordered_map<size_t, Eigen::Vector3d> active_tracks_posinG;
  std::unordered_map<size_t, Eigen::Vector3d> active_tracks_uvd;
  cv::Mat active_cam0_image;
  _app->get_active_tracks(active_tracks_time1, active_tracks_posinG, active_tracks_uvd);
  _app->get_active_image(active_tracks_time2, active_cam0_image);
  if (active_tracks_time1 == -1)
    return;
  if (_app->get_state()->_clones_IMU.find(active_tracks_time1) == _app->get_state()->_clones_IMU.end())
    return;
  if (active_tracks_time1 != active_tracks_time2)
    return;

  // Default header
  std_msgs::msg::Header header;
  header.stamp = ROSVisualizerHelper::get_time_from_seconds(active_tracks_time1);

  //======================================================
  // Check if we have subscribers for the pose odometry, camera intrinsics, or extrinsics
  if (pub_loop_pose->get_subscription_count() != 0 || pub_loop_extrinsic->get_subscription_count() != 0 ||
      pub_loop_intrinsics->get_subscription_count() != 0) {

    // PUBLISH HISTORICAL POSE ESTIMATE
    nav_msgs::msg::Odometry odometry_pose;
    odometry_pose.header = header;
    odometry_pose.header.frame_id = "global";
    odometry_pose.pose.pose.position.x = _app->get_state()->_clones_IMU.at(active_tracks_time1)->pos()(0);
    odometry_pose.pose.pose.position.y = _app->get_state()->_clones_IMU.at(active_tracks_time1)->pos()(1);
    odometry_pose.pose.pose.position.z = _app->get_state()->_clones_IMU.at(active_tracks_time1)->pos()(2);
    odometry_pose.pose.pose.orientation.x = _app->get_state()->_clones_IMU.at(active_tracks_time1)->quat()(0);
    odometry_pose.pose.pose.orientation.y = _app->get_state()->_clones_IMU.at(active_tracks_time1)->quat()(1);
    odometry_pose.pose.pose.orientation.z = _app->get_state()->_clones_IMU.at(active_tracks_time1)->quat()(2);
    odometry_pose.pose.pose.orientation.w = _app->get_state()->_clones_IMU.at(active_tracks_time1)->quat()(3);
    {
      ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
      pub_loop_pose->publish(odometry_pose);
    }

    // PUBLISH IMU TO CAMERA0 EXTRINSIC
    // need to flip the transform to the IMU frame
    Eigen::Vector4d q_ItoC = _app->get_state()->_calib_IMUtoCAM.at(0)->quat();
    Eigen::Vector3d p_CinI = -_app->get_state()->_calib_IMUtoCAM.at(0)->Rot().transpose() * _app->get_state()->_calib_IMUtoCAM.at(0)->pos();
    nav_msgs::msg::Odometry odometry_calib;
    odometry_calib.header = header;
    odometry_calib.header.frame_id = "imu";
    odometry_calib.pose.pose.position.x = p_CinI(0);
    odometry_calib.pose.pose.position.y = p_CinI(1);
    odometry_calib.pose.pose.position.z = p_CinI(2);
    odometry_calib.pose.pose.orientation.x = q_ItoC(0);
    odometry_calib.pose.pose.orientation.y = q_ItoC(1);
    odometry_calib.pose.pose.orientation.z = q_ItoC(2);
    odometry_calib.pose.pose.orientation.w = q_ItoC(3);
    {
      ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
      pub_loop_extrinsic->publish(odometry_calib);
    }

    // PUBLISH CAMERA0 INTRINSICS
    bool is_fisheye = (std::dynamic_pointer_cast<ov_core::CamEqui>(_app->get_params().camera_intrinsics.at(0)) != nullptr);
    sensor_msgs::msg::CameraInfo cameraparams;
    cameraparams.header = header;
    cameraparams.header.frame_id = "cam0";
    cameraparams.distortion_model = is_fisheye ? "equidistant" : "plumb_bob";
    Eigen::VectorXd cparams = _app->get_state()->_cam_intrinsics.at(0)->value();
    cameraparams.d = {cparams(4), cparams(5), cparams(6), cparams(7)};
    cameraparams.k = {cparams(0), 0, cparams(2), 0, cparams(1), cparams(3), 0, 0, 1};
    {
      ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
      pub_loop_intrinsics->publish(cameraparams);
    }
  }

  //======================================================
  // PUBLISH FEATURE TRACKS IN THE GLOBAL FRAME OF REFERENCE
  if (pub_loop_point->get_subscription_count() != 0) {

    // Construct the message
    sensor_msgs::msg::PointCloud point_cloud;
    point_cloud.header = header;
    point_cloud.header.frame_id = "global";
    for (const auto &feattimes : active_tracks_posinG) {

      // Get this feature information
      size_t featid = feattimes.first;
      Eigen::Vector3d uvd = Eigen::Vector3d::Zero();
      if (active_tracks_uvd.find(featid) != active_tracks_uvd.end()) {
        uvd = active_tracks_uvd.at(featid);
      }
      Eigen::Vector3d pFinG = active_tracks_posinG.at(featid);

      // Push back 3d point
      geometry_msgs::msg::Point32 p;
      p.x = pFinG(0);
      p.y = pFinG(1);
      p.z = pFinG(2);
      point_cloud.points.push_back(p);

      // Push back the uv_norm, uv_raw, and feature id
      // NOTE: we don't use the normalized coordinates to save time here
      // NOTE: they will have to be re-normalized in the loop closure code
      sensor_msgs::msg::ChannelFloat32 p_2d;
      p_2d.values.push_back(0);
      p_2d.values.push_back(0);
      p_2d.values.push_back(uvd(0));
      p_2d.values.push_back(uvd(1));
      p_2d.values.push_back(featid);
      point_cloud.channels.push_back(p_2d);
    }
    {
      ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
      pub_loop_point->publish(point_cloud);
    }
  }

  //======================================================
  // Depth images of sparse points and its colorized version
  if (it_pub_loop_img_depth.getNumSubscribers() != 0 || it_pub_loop_img_depth_color.getNumSubscribers() != 0) {

    // Create the images we will populate with the depths
    std::pair<int, int> wh_pair = {active_cam0_image.cols, active_cam0_image.rows};
    cv::Mat depthmap = cv::Mat::zeros(wh_pair.second, wh_pair.first, CV_16UC1);
    cv::Mat depthmap_viz = active_cam0_image;

    // Loop through all points and append
    for (const auto &feattimes : active_tracks_uvd) {

      // Get this feature information
      size_t featid = feattimes.first;
      Eigen::Vector3d uvd = active_tracks_uvd.at(featid);

      // Skip invalid points
      double dw = 4;
      if (uvd(0) < dw || uvd(0) > wh_pair.first - dw || uvd(1) < dw || uvd(1) > wh_pair.second - dw) {
        continue;
      }

      // Append the depth
      // NOTE: scaled by 1000 to fit the 16U
      // NOTE: access order is y,x (stupid opencv convention stuff)
      depthmap.at<uint16_t>((int)uvd(1), (int)uvd(0)) = (uint16_t)(1000 * uvd(2));

      // Taken from LSD-SLAM codebase segment into 0-4 meter segments:
      // https://github.com/tum-vision/lsd_slam/blob/d1e6f0e1a027889985d2e6b4c0fe7a90b0c75067/lsd_slam_core/src/util/globalFuncs.cpp#L87-L96
      float id = 1.0f / (float)uvd(2);
      float r = (0.0f - id) * 255 / 1.0f;
      if (r < 0)
        r = -r;
      float g = (1.0f - id) * 255 / 1.0f;
      if (g < 0)
        g = -g;
      float b = (2.0f - id) * 255 / 1.0f;
      if (b < 0)
        b = -b;
      uchar rc = r < 0 ? 0 : (r > 255 ? 255 : r);
      uchar gc = g < 0 ? 0 : (g > 255 ? 255 : g);
      uchar bc = b < 0 ? 0 : (b > 255 ? 255 : b);
      cv::Scalar color(255 - rc, 255 - gc, 255 - bc);

      // Small square around the point (note the above bound check needs to take into account this width)
      cv::Point p0(uvd(0) - dw, uvd(1) - dw);
      cv::Point p1(uvd(0) + dw, uvd(1) + dw);
      cv::rectangle(depthmap_viz, p0, p1, color, -1);
    }

    // Create our messages
    header.frame_id = "cam0";
    sensor_msgs::msg::Image::SharedPtr exl_msg1 =
        cv_bridge::CvImage(header, sensor_msgs::image_encodings::TYPE_16UC1, depthmap).toImageMsg();
    {
      ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
      it_pub_loop_img_depth.publish(exl_msg1);
    }
    header.stamp = _node->now();
    header.frame_id = "cam0";
    sensor_msgs::msg::Image::SharedPtr exl_msg2 = cv_bridge::CvImage(header, "bgr8", depthmap_viz).toImageMsg();
    {
      ov_core::FrameTimer transport(Perf::current(), &Perf::publish_ms);
      it_pub_loop_img_depth_color.publish(exl_msg2);
    }
  }
}
