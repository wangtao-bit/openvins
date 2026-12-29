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

void RosBridge::pose_output_loop() {
    for (;;) {
        std::unique_ptr<PoseOutput> snapshot;
        {
            std::unique_lock<std::mutex> lock(pose_mutex);
            pose_ready.wait(lock, [this] { return pose_done || pending_pose; });
            if (!pending_pose)
                return;
            snapshot = std::move(pending_pose);
        }
        const auto& output = *snapshot;
        try {
            const auto begin = Perf::Clock::now();
            pub_poseimu->publish(output.pose);
            const auto sent = Perf::Clock::now();
            ++pose_sent;
            if (!output.path.poses.empty())
                pub_pathimu->publish(output.path);
            const auto path_end = Perf::Clock::now();
            if (output.odom)
                pub_odomimu->publish(*output.odom);
            if (!output.transforms.empty())
                mTfBr->sendTransform(output.transforms);
            if (output.local_pose)
                pub_local_pose->publish(*output.local_pose);
            if (output.travel_pose)
                pub_travel_pose->publish(*output.travel_pose);
            if (profile_enabled) {
                using Seconds = std::chrono::duration<double>;
                pose_profile << rclcpp::Time(output.pose.header.stamp).nanoseconds() << ','
                             << Seconds(begin.time_since_epoch()).count() << ','
                             << Seconds(sent.time_since_epoch()).count() << ','
                             << Seconds(path_end.time_since_epoch()).count() << '\n';
            }
            auto send_cloud = [&](const auto& pub, const auto& points) {
                auto cloud = RosConversions::get_ros_pointcloud(_node, points);
                cloud.header.stamp = output.pose.header.stamp;
                pub->publish(cloud);
            };
            if (output.interest & Msckf)
                send_cloud(pub_points_msckf, output.msckf);
            if (output.interest & Slam)
                send_cloud(pub_points_slam, output.slam);
            if (output.interest & Aruco)
                send_cloud(pub_points_aruco, output.aruco);
            if (output.interest & Sim)
                send_cloud(pub_points_sim, output.sim);
            unsigned interest = 0;
            if (pub_odomimu->get_subscription_count())
                interest |= Odom;
            if (pub_pathimu->get_subscription_count())
                interest |= Path;
            if (pub_points_msckf->get_subscription_count())
                interest |= Msckf;
            if (pub_points_slam->get_subscription_count())
                interest |= Slam;
            if (pub_points_aruco->get_subscription_count())
                interest |= Aruco;
            if (_sim && pub_points_sim->get_subscription_count())
                interest |= Sim;
            output_interest.store(interest, std::memory_order_relaxed);
        } catch (const std::exception& e) {
            ++output_errors;
            RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000,
                                 XINGJI_TEXT("Live output failed: %s", "实时发布失败，继续板端定位：%s"),
                                 e.what());
        }
    }
}

void RosBridge::publish_state() {

    // Get the current state
    std::shared_ptr<FilterState> state = _app->get_state();

    // We want to publish in the IMU clock frame
    // The timestamp in the state will be the last camera time
    double t_ItoC = state->_calib_dt_CAMtoIMU->value()(0);
    // The visual update can change dt after propagation. The new dt applies to
    // the next interval; it must not re-date this state beyond its IMU coverage.
    const double timestamp_inI = ordered ? ordered_state_imu_time : state->_timestamp + t_ItoC;

    // Create pose of IMU (note we use the bag time)
    geometry_msgs::msg::PoseWithCovarianceStamped poseIinM;
    poseIinM.header.stamp = RosConversions::get_time_from_seconds(timestamp_inI);
    poseIinM.header.frame_id = "global";
    poseIinM.pose.pose.orientation.x = state->_imu->quat()(0);
    poseIinM.pose.pose.orientation.y = state->_imu->quat()(1);
    poseIinM.pose.pose.orientation.z = state->_imu->quat()(2);
    poseIinM.pose.pose.orientation.w = state->_imu->quat()(3);
    poseIinM.pose.pose.position.x = state->_imu->pos()(0);
    poseIinM.pose.pose.position.y = state->_imu->pos()(1);
    poseIinM.pose.pose.position.z = state->_imu->pos()(2);

    // Finally set the covariance in the message (in the order position then orientation as per ros convention)
    std::vector<std::shared_ptr<StateBlock>> statevars;
    statevars.push_back(state->_imu->pose()->p());
    statevars.push_back(state->_imu->pose()->q());
    Eigen::Matrix<double, 6, 6> covariance_posori =
        FilterMath::marginal_covariance(_app->get_state(), statevars);
    for (int r = 0; r < 6; r++) {
        for (int c = 0; c < 6; c++) {
            poseIinM.pose.covariance[6 * r + c] = covariance_posori(r, c);
        }
    }
    geometry_msgs::msg::PoseStamped posetemp;
    posetemp.header = poseIinM.header;
    posetemp.pose = poseIinM.pose.pose;
    if (ordered) {
        if (auto* row = Perf::current()) {
            row->pose_stamp_ns = rclcpp::Time(posetemp.header.stamp).nanoseconds();
            const auto& p = posetemp.pose.position;
            const auto& q = posetemp.pose.orientation;
            ordered_pose_values = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
        }
        auto snapshot = std::make_unique<PoseOutput>();
        auto& output = *snapshot;
        output.interest = output_interest.load(std::memory_order_relaxed);
        if (output.interest & Msckf)
            output.msckf = _app->get_good_features_MSCKF();
        if (output.interest & Slam)
            output.slam = _app->active_landmarks();
        if (output.interest & Aruco)
            output.aruco = _app->active_fiducials();
        if (output.interest & Sim)
            output.sim = _sim->get_map_vec();
        // This estimate has its own translation history, not the EKF covariance or TF.
        if (pub_local_pose && _app->local_pose().stamp == state->_timestamp) {
            const auto& p = _app->local_pose().position;
            output.local_pose = std::make_unique<geometry_msgs::msg::PoseStamped>(posetemp);
            output.local_pose->header.frame_id = "vio_local";
            output.local_pose->pose.position.x = p[0];
            output.local_pose->pose.position.y = p[1];
            output.local_pose->pose.position.z = p[2];
        }
        if (pub_travel_pose && _app->travel_pose().stamp == state->_timestamp) {
            const auto& p = _app->travel_pose().position;
            const auto q = _app->travel_quaternion();
            output.travel_pose = std::make_unique<geometry_msgs::msg::PoseStamped>(posetemp);
            output.travel_pose->header.frame_id = "vio_travel";
            auto& pose = output.travel_pose->pose;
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
            for (const auto& calib : state->_calib_IMUtoCAM) {
                auto tf = RosConversions::get_stamped_transform_from_pose(_node, calib.second, true);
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
                auto& odom = *output.odom;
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
                const Eigen::Matrix3d velocity_cov =
                    r * FilterMath::marginal_covariance(state, {state->_imu->v()}) * r.transpose();
                for (int k = 0; k < 3; ++k) {
                    for (int j = 0; j < 3; ++j)
                        odom.twist.covariance[k * 6 + j] = velocity_cov(k, j);
                    odom.twist.covariance[(k + 3) * 6 + k + 3] = angular_variance;
                }
            } else {
                RCLCPP_WARN_THROTTLE(
                    _node->get_logger(), *_node->get_clock(), 5000,
                    XINGJI_TEXT("ordered: odometry unavailable: no bracketing gyro sample",
                                "【里程计】缺少覆盖当前时刻的陀螺仪样本，暂不能输出里程计。"));
            }
        }
        if (last_path_sample < 0 || timestamp_inI - last_path_sample >= 0.25) {
            last_path_sample = timestamp_inI;
            if (live_path.size() == 256)
                live_path.pop_front();
            live_path.push_back(posetemp);
            if (output.interest & Path) {
                output.path.header = posetemp.header;
                output.path.poses.assign(live_path.begin(), live_path.end());
            }
        }
        {
            // Replace stale live data, never drop a measurement or a local record.
            std::lock_guard<std::mutex> lock(pose_mutex);
            if (pending_pose)
                ++pose_replaced;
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
        xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
        pub_pathimu->publish(arrIMU);
    }
}
