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

void RosBridge::visualize() {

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
    if (!ordered)
        publish_features();

    // Publish gt if we have it
    publish_groundtruth();

    // Publish keyframe information
    if (!ordered)
        publish_loopclosure_information();

    // Save total state
    if (save_total_state) {
        RosConversions::sim_save_total_state_to_file(_app->get_state(), _sim, of_state_est, of_state_std,
                                                     of_state_gt);
    }

    // Print how much time it took to publish / displaying things
    // rT0_2 = boost::posix_time::microsec_clock::local_time();
    // double time_total = (rT0_2 - rT0_1).total_microseconds() * 1e-6;
    // PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for visualization\n" RESET, time_total);
}

void RosBridge::visualize_odometry(double timestamp) {

    // Return if we have not inited and a second has passes
    if (!(ordered ? ordered_pose_current : _app->initialized()) || (timestamp - _app->initialized_time()) < 1)
        return;

    // Get fast propagate state at the desired timestamp
    std::shared_ptr<FilterState> state = _app->get_state();
    Eigen::Matrix<double, 13, 1> state_plus = Eigen::Matrix<double, 13, 1>::Zero();
    Eigen::Matrix<double, 12, 12> cov_plus = Eigen::Matrix<double, 12, 12>::Zero();
    if (!_app->get_propagator()->fast_state_propagate(state, timestamp, state_plus, cov_plus))
        return;

    // Publish our odometry message if requested
    if (pub_odomimu->get_subscription_count() != 0) {

        // Our odometry message
        nav_msgs::msg::Odometry odomIinM;
        odomIinM.header.stamp = RosConversions::get_time_from_seconds(timestamp);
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
            xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
            pub_odomimu->publish(odomIinM);
        }
    }

    // Publish our transform on TF
    // NOTE: since we use JPL we have an implicit conversion to Hamilton when we publish
    // NOTE: a rotation from GtoI in JPL has the same xyzw as a ItoG Hamilton rotation
    auto odom_pose = std::make_shared<xingji::model::RigidPose>();
    odom_pose->set_value(state_plus.block(0, 0, 7, 1));
    geometry_msgs::msg::TransformStamped trans =
        RosConversions::get_stamped_transform_from_pose(_node, odom_pose, false);
    trans.header.stamp = _node->now();
    trans.header.frame_id = "global";
    trans.child_frame_id = "imu";
    if (publish_global2imu_tf) {
        {
            xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
            mTfBr->sendTransform(trans);
        }
    }

    // Loop through each camera calibration and publish it
    for (const auto& calib : state->_calib_IMUtoCAM) {
        geometry_msgs::msg::TransformStamped trans_calib =
            RosConversions::get_stamped_transform_from_pose(_node, calib.second, true);
        trans_calib.header.stamp = _node->now();
        trans_calib.header.frame_id = "imu";
        trans_calib.child_frame_id = "cam" + std::to_string(calib.first);
        if (publish_calibration_tf) {
            {
                xingji::sensing::FrameTimer transport(Perf::current(), &Perf::publish_ms);
                mTfBr->sendTransform(trans_calib);
            }
        }
    }
}

void RosBridge::visualize_final() {

    // Final time offset value
    if (_app->get_state()->_options.do_calib_camera_timeoffset) {
        PRINT_INFO(REDPURPLE "camera-imu timeoffset = %.5f\n\n" RESET,
                   _app->get_state()->_calib_dt_CAMtoIMU->value()(0));
    }

    // Final camera intrinsics
    if (_app->get_state()->_options.do_calib_camera_intrinsics) {
        for (int i = 0; i < _app->get_state()->_options.num_cameras; i++) {
            std::shared_ptr<VectorBlock> calib = _app->get_state()->_cam_intrinsics.at(i);
            PRINT_INFO(REDPURPLE "cam%d intrinsics:\n" RESET, (int)i);
            PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f\n" RESET, calib->value()(0), calib->value()(1),
                       calib->value()(2), calib->value()(3));
            PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,%.5f\n\n" RESET, calib->value()(4), calib->value()(5),
                       calib->value()(6), calib->value()(7));
        }
    }

    // Final camera extrinsics
    if (_app->get_state()->_options.do_calib_camera_pose) {
        for (int i = 0; i < _app->get_state()->_options.num_cameras; i++) {
            std::shared_ptr<RigidPose> calib = _app->get_state()->_calib_IMUtoCAM.at(i);
            Eigen::Matrix4d T_CtoI = Eigen::Matrix4d::Identity();
            T_CtoI.block(0, 0, 3, 3) = quat_2_Rot(calib->quat()).transpose();
            T_CtoI.block(0, 3, 3, 1) = -T_CtoI.block(0, 0, 3, 3) * calib->pos();
            PRINT_INFO(REDPURPLE "T_C%dtoI:\n" RESET, i);
            PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f,\n" RESET, T_CtoI(0, 0), T_CtoI(0, 1), T_CtoI(0, 2),
                       T_CtoI(0, 3));
            PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f,\n" RESET, T_CtoI(1, 0), T_CtoI(1, 1), T_CtoI(1, 2),
                       T_CtoI(1, 3));
            PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f,\n" RESET, T_CtoI(2, 0), T_CtoI(2, 1), T_CtoI(2, 2),
                       T_CtoI(2, 3));
            PRINT_INFO(REDPURPLE "%.3f,%.3f,%.3f,%.3f\n\n" RESET, T_CtoI(3, 0), T_CtoI(3, 1), T_CtoI(3, 2),
                       T_CtoI(3, 3));
        }
    }

    // IMU intrinsics
    if (_app->get_state()->_options.do_calib_imu_intrinsics) {
        Eigen::Matrix3d Dw =
            FilterState::Dm(_app->get_state()->_options.imu_model, _app->get_state()->_calib_imu_dw->value());
        Eigen::Matrix3d Da =
            FilterState::Dm(_app->get_state()->_options.imu_model, _app->get_state()->_calib_imu_da->value());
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
        PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f\n\n" RESET, R_IMUtoACC(2, 0), R_IMUtoACC(2, 1),
                   R_IMUtoACC(2, 2));
        PRINT_INFO(REDPURPLE "R_IMUtoGYRO:\n" RESET);
        PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, R_IMUtoGYRO(0, 0), R_IMUtoGYRO(0, 1),
                   R_IMUtoGYRO(0, 2));
        PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f,\n" RESET, R_IMUtoGYRO(1, 0), R_IMUtoGYRO(1, 1),
                   R_IMUtoGYRO(1, 2));
        PRINT_INFO(REDPURPLE "%.5f,%.5f,%.5f\n\n" RESET, R_IMUtoGYRO(2, 0), R_IMUtoGYRO(2, 1),
                   R_IMUtoGYRO(2, 2));
    }

    // IMU intrinsics gravity sensitivity
    if (_app->get_state()->_options.do_calib_imu_g_sensitivity) {
        Eigen::Matrix3d Tg = FilterState::Tg(_app->get_state()->_calib_imu_tg->value());
        PRINT_INFO(REDPURPLE "Tg:\n" RESET);
        PRINT_INFO(REDPURPLE "%.6f,%.6f,%.6f,\n" RESET, Tg(0, 0), Tg(0, 1), Tg(0, 2));
        PRINT_INFO(REDPURPLE "%.6f,%.6f,%.6f,\n" RESET, Tg(1, 0), Tg(1, 1), Tg(1, 2));
        PRINT_INFO(REDPURPLE "%.6f,%.6f,%.6f\n\n" RESET, Tg(2, 0), Tg(2, 1), Tg(2, 2));
    }

    // Publish RMSE if we have it
    if (!gt_states.empty()) {
        PRINT_INFO(REDPURPLE "RMSE: %.3f (deg) orientation\n" RESET,
                   std::sqrt(summed_mse_ori / summed_number));
        PRINT_INFO(REDPURPLE "RMSE: %.3f (m) position\n\n" RESET, std::sqrt(summed_mse_pos / summed_number));
    }

    // Publish RMSE and NEES if doing simulation
    if (_sim != nullptr) {
        PRINT_INFO(REDPURPLE "RMSE: %.3f (deg) orientation\n" RESET,
                   std::sqrt(summed_mse_ori / summed_number));
        PRINT_INFO(REDPURPLE "RMSE: %.3f (m) position\n\n" RESET, std::sqrt(summed_mse_pos / summed_number));
        PRINT_INFO(REDPURPLE "NEES: %.3f (deg) orientation\n" RESET, summed_nees_ori / summed_number);
        PRINT_INFO(REDPURPLE "NEES: %.3f (m) position\n\n" RESET, summed_nees_pos / summed_number);
    }

    // No pose was published if the node stopped before initialization.
    if (!start_time_set)
        return;
    // Print the total time
    rT2 = boost::posix_time::microsec_clock::local_time();
    PRINT_INFO(
        XINGJI_TEXT(REDPURPLE "TIME: %.3f seconds\n\n" RESET, REDPURPLE "运行总时长：%.3f 秒\n\n" RESET),
        (rT2 - rT1).total_microseconds() * 1e-6);
}
