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
#include "xingji/pipeline/fusion_engine.hpp"

#include "xingji/tracking/track_history.hpp"
#include "xingji/tracking/track_store.hpp"
#include "xingji/tracking/triangulator.hpp"
#include "xingji/model/point_parameterization.hpp"
#include "xingji/diagnostics/logger.hpp"

#include "xingji/bootstrap/bootstrapper.hpp"

#include "xingji/filter/imu_integrator.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::fusion;

void FusionEngine::seed_inertial_state(Eigen::Matrix<double, 17, 1> imustate) {

    // Initialize the system
    state->_imu->set_value(imustate.block(1, 0, 16, 1));
    state->_imu->set_fej(imustate.block(1, 0, 16, 1));

    // Fix the global yaw and position gauge freedoms
    // TODO: Why does this break out simulation consistency metrics?
    std::vector<std::shared_ptr<xingji::model::StateBlock>> order = {state->_imu};
    Eigen::MatrixXd Cov =
        std::pow(0.02, 2) * Eigen::MatrixXd::Identity(state->_imu->size(), state->_imu->size());
    Cov.block(0, 0, 3, 3) = std::pow(0.017, 2) * Eigen::Matrix3d::Identity(); // q
    Cov.block(3, 3, 3, 3) = std::pow(0.05, 2) * Eigen::Matrix3d::Identity();  // p
    Cov.block(6, 6, 3, 3) = std::pow(0.01, 2) * Eigen::Matrix3d::Identity();  // v (static)
    FilterMath::set_initial_covariance(state, Cov, order);

    // Set the state time
    state->_timestamp = imustate(0, 0);
    startup_time = imustate(0, 0);
    bootstrap_complete = true;

    // Cleanup any features older then the initialization time
    feature_tracker->track_store()->cleanup_measurements(state->_timestamp);
    if (marker_tracker != nullptr) {
        marker_tracker->track_store()->cleanup_measurements(state->_timestamp);
    }

    // Print what we init'ed with
    PRINT_DEBUG(GREEN "[INIT]: INITIALIZED FROM GROUNDTRUTH FILE!!!!!\n" RESET);
    PRINT_DEBUG(GREEN "[INIT]: orientation = %.4f, %.4f, %.4f, %.4f\n" RESET, state->_imu->quat()(0),
                state->_imu->quat()(1), state->_imu->quat()(2), state->_imu->quat()(3));
    PRINT_DEBUG(GREEN "[INIT]: bias gyro = %.4f, %.4f, %.4f\n" RESET, state->_imu->bias_g()(0),
                state->_imu->bias_g()(1), state->_imu->bias_g()(2));
    PRINT_DEBUG(GREEN "[INIT]: velocity = %.4f, %.4f, %.4f\n" RESET, state->_imu->vel()(0),
                state->_imu->vel()(1), state->_imu->vel()(2));
    PRINT_DEBUG(GREEN "[INIT]: bias accel = %.4f, %.4f, %.4f\n" RESET, state->_imu->bias_a()(0),
                state->_imu->bias_a()(1), state->_imu->bias_a()(2));
    PRINT_DEBUG(GREEN "[INIT]: position = %.4f, %.4f, %.4f\n" RESET, state->_imu->pos()(0),
                state->_imu->pos()(1), state->_imu->pos()(2));
}

bool FusionEngine::attempt_start(const xingji::sensing::ImageBatch& message, size_t pending_pairs) {

    // Directly return if the initialization thread is running
    // Note that we lock on the queue since we could have finished an update
    // And are using this queue to propagate the state forward. We should wait in this case
    if (bootstrap_running) {
        std::lock_guard<std::mutex> lck(camera_queue_init_mtx);
        camera_queue_init.push_back(message.timestamp);
        return false;
    }

    // If the thread was a success, then return success!
    if (bootstrap_succeeded) {
        return true;
    }

    // Run the initialization in a second thread so it can go as slow as it desires
    bootstrap_running = true;
    std::thread thread([&, pending_pairs] {
        // Returns from our initializer
        double timestamp;
        Eigen::MatrixXd covariance;
        std::vector<std::shared_ptr<xingji::model::StateBlock>> order;
        auto init_rT1 = boost::posix_time::microsec_clock::local_time();

        // Try to initialize the system
        // We will wait for a jerk if we do not have the zero velocity update enabled
        // Otherwise we can initialize right away as the zero velocity will handle the stationary case
        bool wait_for_jerk = (rest_update == nullptr);
        bool success =
            initializer->initialize(timestamp, covariance, order, state->_imu, wait_for_jerk, pending_pairs);

        // If we have initialized successfully we will set the covariance and state elements as needed
        // TODO: set the clones and SLAM features here so we can start updating right away...
        if (success) {

            // Set our covariance (state should already be set in the initializer)
            FilterMath::set_initial_covariance(state, covariance, order);

            // Set the state time
            state->_timestamp = timestamp;
            startup_time = timestamp;

            // Cleanup any features older than the initialization time
            // Also increase the number of features to the desired amount during estimation
            // NOTE: we will split the total number of features over all cameras uniformly
            feature_tracker->track_store()->cleanup_measurements(state->_timestamp);
            feature_tracker->set_num_features(
                std::floor((double)params.num_pts / (double)params.state_options.num_cameras));
            if (marker_tracker != nullptr) {
                marker_tracker->track_store()->cleanup_measurements(state->_timestamp);
            }

            // If we are moving then don't do zero velocity update4
            if (state->_imu->vel().norm() > params.zupt_max_velocity) {
                left_rest = true;
            }

            // Else we are good to go, print out our stats
            auto init_rT2 = boost::posix_time::microsec_clock::local_time();
            PRINT_INFO(XINGJI_TEXT(GREEN "[init]: successful initialization in %.4f seconds\n" RESET,
                                   GREEN "【初始化】定位初始化成功，耗时 %.4f 秒。\n" RESET),
                       (init_rT2 - init_rT1).total_microseconds() * 1e-6);
            PRINT_INFO(XINGJI_TEXT(GREEN "[init]: orientation = %.4f, %.4f, %.4f, %.4f\n" RESET,
                                   GREEN "【初始化】姿态四元数 = %.4f, %.4f, %.4f, %.4f\n" RESET),
                       state->_imu->quat()(0), state->_imu->quat()(1), state->_imu->quat()(2),
                       state->_imu->quat()(3));
            PRINT_INFO(XINGJI_TEXT(GREEN "[init]: bias gyro = %.4f, %.4f, %.4f\n" RESET,
                                   GREEN "【初始化】陀螺仪零偏（弧度/秒）= %.4f, %.4f, %.4f\n" RESET),
                       state->_imu->bias_g()(0), state->_imu->bias_g()(1), state->_imu->bias_g()(2));
            PRINT_INFO(XINGJI_TEXT(GREEN "[init]: velocity = %.4f, %.4f, %.4f\n" RESET,
                                   GREEN "【初始化】速度（米/秒）= %.4f, %.4f, %.4f\n" RESET),
                       state->_imu->vel()(0), state->_imu->vel()(1), state->_imu->vel()(2));
            PRINT_INFO(XINGJI_TEXT(GREEN "[init]: bias accel = %.4f, %.4f, %.4f\n" RESET,
                                   GREEN "【初始化】加速度计零偏（米/秒²）= %.4f, %.4f, %.4f\n" RESET),
                       state->_imu->bias_a()(0), state->_imu->bias_a()(1), state->_imu->bias_a()(2));
            PRINT_INFO(XINGJI_TEXT(GREEN "[init]: position = %.4f, %.4f, %.4f\n" RESET,
                                   GREEN "【初始化】位置（米）= %.4f, %.4f, %.4f\n" RESET),
                       state->_imu->pos()(0), state->_imu->pos()(1), state->_imu->pos()(2));

            // Remove any camera times that are order then the initialized time
            // This can happen if the initialization has taken a while to perform
            std::lock_guard<std::mutex> lck(camera_queue_init_mtx);
            std::vector<double> camera_timestamps_to_init;
            for (size_t i = 0; i < camera_queue_init.size(); i++) {
                if (camera_queue_init.at(i) > timestamp) {
                    camera_timestamps_to_init.push_back(camera_queue_init.at(i));
                }
            }

            // Now we have initialized we will propagate the state to the current timestep
            // In general this should be ok as long as the initialization didn't take too long to perform
            // Propagating over multiple seconds will become an issue if the initial biases are bad
            size_t clone_rate = (size_t)((double)camera_timestamps_to_init.size() /
                                         (double)params.state_options.max_clone_size) +
                                1;
            for (size_t i = 0; i < camera_timestamps_to_init.size(); i += clone_rate) {
                propagator->advance_and_clone(state, camera_timestamps_to_init.at(i));
                FilterMath::marginalize_old_clone(state);
            }
            PRINT_DEBUG(YELLOW "[init]: moved the state forward %.2f seconds\n" RESET,
                        state->_timestamp - timestamp);
            bootstrap_succeeded = true;
            camera_queue_init.clear();

        } else {
            auto init_rT2 = boost::posix_time::microsec_clock::local_time();
            PRINT_DEBUG(XINGJI_TEXT(YELLOW "[init]: failed initialization in %.4f seconds\n" RESET,
                                    YELLOW "【初始化】本次初始化未成功，耗时 %.4f 秒。\n" RESET),
                        (init_rT2 - init_rT1).total_microseconds() * 1e-6);
            bootstrap_succeeded = false;
            std::lock_guard<std::mutex> lck(camera_queue_init_mtx);
            camera_queue_init.clear();
        }

        // Finally, mark that the thread has finished running
        bootstrap_running = false;
    });

    // If we are single threaded, then run single threaded
    // Otherwise detach this thread so it runs in the background!
    if (!params.use_multi_threading_subs) {
        thread.join();
    } else {
        thread.detach();
    }
    return false;
}

TrackPreview FusionEngine::snapshot_track_preview(int64_t stamp_ns) {
    return {feature_tracker->get_last_images(), feature_tracker->get_last_obs(),
            feature_tracker->get_last_ids(),
            !bootstrap_complete ? "init"
            : rest_applied      ? "zvupt"
                                : "",
            stamp_ns};
}
