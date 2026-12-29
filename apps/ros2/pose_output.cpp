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

#include "xingji/ros2/ros_bridge.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/imu_integrator.hpp"
#include "xingji/pipeline/fusion_engine.hpp"
#include "xingji/support/console_language.hpp"

namespace xingji::fusion {
namespace {
template <typename Message> void set_xyz(Message& msg, const Eigen::Vector3d& v) {
    msg.x = v.x();
    msg.y = v.y();
    msg.z = v.z();
}

void set_rotation(geometry_msgs::msg::Quaternion& msg, const Eigen::Quaterniond& q) {
    msg.x = q.x();
    msg.y = q.y();
    msg.z = q.z();
    msg.w = q.w();
}
} // namespace

void RosBridge::send_output(const PoseOutput& output) {
    try {
        const auto begin = Perf::Clock::now();
        pub_odomimu->publish(output.odom);
        const auto sent = Perf::Clock::now();
        ++pose_sent;
        if (!output.path.poses.empty())
            pub_pathimu->publish(output.path);
        const auto path_end = Perf::Clock::now();
        if (!output.transforms.empty())
            mTfBr->sendTransform(output.transforms);
        path_requested = pub_pathimu->get_subscription_count() > 0;
        if (profile_enabled) {
            using Seconds = std::chrono::duration<double>;
            pose_profile << rclcpp::Time(output.odom.header.stamp).nanoseconds() << ','
                         << Seconds(begin.time_since_epoch()).count() << ','
                         << Seconds(sent.time_since_epoch()).count() << ','
                         << Seconds(path_end.time_since_epoch()).count() << '\n';
        }
        publish_start_offset(output.odom);
    } catch (const std::exception& e) {
        ++output_errors;
        RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000,
                             XINGJI_TEXT("Live output failed: %s", "实时发布失败，继续板端定位：%s"),
                             e.what());
    }
}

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
        send_output(*snapshot);
    }
}

void RosBridge::publish_state(double camera_time, double imu_time, bool live) {
    const auto state = _app->get_state();
    const auto imu = state->_imu;
    auto clear_output = [this] {
        composer.reset();
        live_path.clear();
        last_path_sample = -1;
        std::lock_guard<std::mutex> lock(pose_mutex);
        if (pending_pose)
            ++pose_replaced;
        pending_pose.reset();
    };
    const bool unavailable = !_app->pose_valid() || state->_timestamp != camera_time ||
                             (source == PoseSource::Travel && _app->travel_pose().stamp != camera_time) ||
                             (source == PoseSource::Local && _app->local_pose().stamp != camera_time);
    if (unavailable || _app->pose_reset_at(camera_time))
        clear_output();
    if (unavailable)
        return;

    // Use the actual propagation endpoint, before any visual time-offset update.
    InertialReference reference;
    if (!_app->get_propagator()->measured_angular_rate(state, imu_time, reference.gyro,
                                                       reference.gyro_variance)) {
        clear_output();
        RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000,
                             XINGJI_TEXT("No bracketing gyro sample for odometry",
                                         "缺少覆盖当前时刻的陀螺仪样本，跳过此帧里程计。"));
        return;
    }
    reference.pose = {imu->pos(), Eigen::Quaterniond(imu->quat())};
    reference.velocity_world = imu->vel();
    reference.covariance =
        FilterMath::marginal_covariance(state, {imu->pose()->p(), imu->pose()->q(), imu->v(), imu->bg()});

    WorldPose corrected;
    if (source == PoseSource::Travel) {
        corrected.position = Eigen::Map<const Eigen::Vector3d>(_app->travel_pose().position.val);
        corrected.orientation = Eigen::Quaterniond(_app->travel_quaternion());
    } else if (source == PoseSource::Local) {
        corrected.position = Eigen::Map<const Eigen::Vector3d>(_app->local_pose().position.val);
        corrected.orientation = reference.pose.orientation;
    }
    const auto sample =
        composer.update(imu_time, reference, source == PoseSource::Filter ? nullptr : &corrected);
    if (!sample) {
        clear_output();
        return;
    }

    auto snapshot = std::make_unique<PoseOutput>();
    auto& odom = snapshot->odom;
    odom.header.stamp = rclcpp::Time(std::llround(imu_time * 1e9));
    odom.header.frame_id = "global";
    odom.child_frame_id = "imu";
    auto& pose = odom.pose.pose;
    set_xyz(pose.position, sample->pose.position);
    set_rotation(pose.orientation, sample->pose.orientation);
    set_xyz(odom.twist.twist.linear, sample->linear);
    set_xyz(odom.twist.twist.angular, sample->angular);
    using RosMatrix = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
    Eigen::Map<RosMatrix>(odom.pose.covariance.data()) = sample->pose_covariance;
    Eigen::Map<RosMatrix>(odom.twist.covariance.data()) = sample->twist_covariance;

    if (publish_global2imu_tf) {
        auto& tf = snapshot->transforms.emplace_back();
        tf.header = odom.header;
        tf.child_frame_id = odom.child_frame_id;
        tf.transform.rotation = pose.orientation;
        tf.transform.translation.x = pose.position.x;
        tf.transform.translation.y = pose.position.y;
        tf.transform.translation.z = pose.position.z;
    }
    if (publish_calibration_tf) {
        for (const auto& [id, calib] : state->_calib_IMUtoCAM) {
            auto& tf = snapshot->transforms.emplace_back();
            tf.header.stamp = odom.header.stamp;
            tf.header.frame_id = odom.child_frame_id;
            tf.child_frame_id = "cam" + std::to_string(id);
            set_xyz(tf.transform.translation, -calib->Rot().transpose() * calib->pos());
            set_rotation(tf.transform.rotation, Eigen::Quaterniond(calib->quat()));
        }
    }
    if (live && ordered && (last_path_sample < 0 || frames_done % 30 == 0)) {
        PRINT_INFO(XINGJI_TEXT("[odomimu] %.6f position (m) = %.3f, %.3f, %.3f | speed = %.3f m/s\n",
                               "【里程计】%.6f 秒，位置（米）= %.3f, %.3f, %.3f，速度 = %.3f 米/秒\n"),
                   imu_time, pose.position.x, pose.position.y, pose.position.z, sample->linear.norm());
    }
    if (last_path_sample < 0 || imu_time - last_path_sample >= .25) {
        last_path_sample = imu_time;
        if (live_path.size() == 256)
            live_path.pop_front();
        auto& point = live_path.emplace_back();
        point.header = odom.header;
        point.pose = pose;
        if (live && path_requested) {
            snapshot->path.header = odom.header;
            snapshot->path.poses.assign(live_path.begin(), live_path.end());
        }
    }
    if (!ordered) {
        send_output(*snapshot);
        return;
    }
    if (auto* row = Perf::current()) {
        row->pose_stamp_ns = rclcpp::Time(odom.header.stamp).nanoseconds();
        const auto& p = pose.position;
        const auto& q = pose.orientation;
        ordered_pose_values = {p.x, p.y, p.z, q.x, q.y, q.z, q.w};
    }
    {
        // DDS may replace stale snapshots without dropping the local record.
        std::lock_guard<std::mutex> lock(pose_mutex);
        if (pending_pose)
            ++pose_replaced;
        if (!live) {
            // Keep the local trajectory, but never stream a backlog of stale poses.
            ++pose_replaced;
            pending_pose.reset();
            return;
        }
        pending_pose.swap(snapshot);
    }
    pose_ready.notify_one();
}
} // namespace xingji::fusion
