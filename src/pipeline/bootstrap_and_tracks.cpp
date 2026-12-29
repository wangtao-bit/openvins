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

void FusionEngine::refresh_track_depths(const xingji::sensing::ImageBatch& message) {

    // Start timing
    boost::posix_time::ptime retri_rT1, retri_rT2, retri_rT3;
    retri_rT1 = boost::posix_time::microsec_clock::local_time();

    // Clear old active track data
    assert(state->_clones_IMU.find(message.timestamp) != state->_clones_IMU.end());
    active_tracks_time = message.timestamp;
    active_image = cv::Mat();
    feature_tracker->display_active(active_image, 255, 255, 255, 255, 255, 255, " ");
    if (!active_image.empty()) {
        active_image = active_image(cv::Rect(0, 0, message.images.at(0).cols, message.images.at(0).rows));
    }
    active_tracks_posinG.clear();
    active_tracks_uvd.clear();

    // Current active tracks in our frontend
    // TODO: should probably assert here that these are at the message time...
    auto last_obs = feature_tracker->get_last_obs();
    auto last_ids = feature_tracker->get_last_ids();

    // New set of linear systems that only contain the latest track info
    std::map<size_t, Eigen::Matrix3d> active_feat_linsys_A_new;
    std::map<size_t, Eigen::Vector3d> active_feat_linsys_b_new;
    std::map<size_t, int> active_feat_linsys_count_new;
    std::unordered_map<size_t, Eigen::Vector3d> active_tracks_posinG_new;

    // Append our new observations for each camera
    std::map<size_t, cv::Point2f> feat_uvs_in_cam0;
    for (auto const& cam_id : message.sensor_ids) {

        // IMU historical clone
        Eigen::Matrix3d R_GtoI = state->_clones_IMU.at(active_tracks_time)->Rot();
        Eigen::Vector3d p_IinG = state->_clones_IMU.at(active_tracks_time)->pos();

        // Calibration for this cam_id
        Eigen::Matrix3d R_ItoC = state->_calib_IMUtoCAM.at(cam_id)->Rot();
        Eigen::Vector3d p_IinC = state->_calib_IMUtoCAM.at(cam_id)->pos();

        // Convert current CAMERA position relative to global
        Eigen::Matrix3d R_GtoCi = R_ItoC * R_GtoI;
        Eigen::Vector3d p_CiinG = p_IinG - R_GtoCi.transpose() * p_IinC;

        // Loop through each measurement
        assert(last_obs.find(cam_id) != last_obs.end());
        assert(last_ids.find(cam_id) != last_ids.end());
        for (size_t i = 0; i < last_obs.at(cam_id).size(); i++) {

            // Record this feature uv if is seen from cam0
            size_t featid = last_ids.at(cam_id).at(i);
            cv::Point2f pt_d = last_obs.at(cam_id).at(i).pt;
            if (cam_id == 0) {
                feat_uvs_in_cam0[featid] = pt_d;
            }

            // Skip this feature if it is a SLAM feature (the state estimate takes priority)
            if (state->_features_SLAM.find(featid) != state->_features_SLAM.end()) {
                continue;
            }

            // Get the UV coordinate normal
            cv::Point2f pt_n = state->_cam_intrinsics_cameras.at(cam_id)->undistort_cv(pt_d);
            Eigen::Matrix<double, 3, 1> b_i;
            b_i << pt_n.x, pt_n.y, 1;
            b_i = R_GtoCi.transpose() * b_i;
            b_i = b_i / b_i.norm();
            Eigen::Matrix3d Bperp = skew_x(b_i);

            // Append to our linear system
            Eigen::Matrix3d Ai = Bperp.transpose() * Bperp;
            Eigen::Vector3d bi = Ai * p_CiinG;
            if (active_feat_linsys_A.find(featid) == active_feat_linsys_A.end()) {
                active_feat_linsys_A_new.insert({featid, Ai});
                active_feat_linsys_b_new.insert({featid, bi});
                active_feat_linsys_count_new.insert({featid, 1});
            } else {
                active_feat_linsys_A_new[featid] = Ai + active_feat_linsys_A[featid];
                active_feat_linsys_b_new[featid] = bi + active_feat_linsys_b[featid];
                active_feat_linsys_count_new[featid] = 1 + active_feat_linsys_count[featid];
            }

            // For this feature, recover its 3d position if we have enough observations!
            if (active_feat_linsys_count_new.at(featid) > 3) {

                // Recover feature estimate
                Eigen::Matrix3d A = active_feat_linsys_A_new[featid];
                Eigen::Vector3d b = active_feat_linsys_b_new[featid];
                Eigen::MatrixXd p_FinG = A.colPivHouseholderQr().solve(b);
                Eigen::MatrixXd p_FinCi = R_GtoCi * (p_FinG - p_CiinG);

                // Check A and p_FinCi
                Eigen::JacobiSVD<Eigen::Matrix3d> svd(A);
                Eigen::MatrixXd singularValues;
                singularValues.resize(svd.singularValues().rows(), 1);
                singularValues = svd.singularValues();
                double condA = singularValues(0, 0) / singularValues(singularValues.rows() - 1, 0);

                // If we have a bad condition number, or it is too close
                // Then set the flag for bad (i.e. set z-axis to nan)
                if (std::abs(condA) <= params.featinit_options.max_cond_number &&
                    p_FinCi(2, 0) >= params.featinit_options.min_dist &&
                    p_FinCi(2, 0) <= params.featinit_options.max_dist && !std::isnan(p_FinCi.norm())) {
                    active_tracks_posinG_new[featid] = p_FinG;
                }
            }
        }
    }
    size_t total_triangulated = active_tracks_posinG.size();

    // Update active set of linear systems
    active_feat_linsys_A = active_feat_linsys_A_new;
    active_feat_linsys_b = active_feat_linsys_b_new;
    active_feat_linsys_count = active_feat_linsys_count_new;
    active_tracks_posinG = active_tracks_posinG_new;
    retri_rT2 = boost::posix_time::microsec_clock::local_time();

    // Return if no features
    if (active_tracks_posinG.empty() && state->_features_SLAM.empty())
        return;

    // Append our SLAM features we have
    for (const auto& feat : state->_features_SLAM) {
        Eigen::Vector3d p_FinG = feat.second->get_xyz(false);
        if (PointParameterization::is_relative_representation(feat.second->_feat_representation)) {
            // Assert that we have an anchor pose for this feature
            assert(feat.second->_anchor_cam_id != -1);
            // Get calibration for our anchor camera
            Eigen::Matrix3d R_ItoC = state->_calib_IMUtoCAM.at(feat.second->_anchor_cam_id)->Rot();
            Eigen::Vector3d p_IinC = state->_calib_IMUtoCAM.at(feat.second->_anchor_cam_id)->pos();
            // Anchor pose orientation and position
            Eigen::Matrix3d R_GtoI = state->_clones_IMU.at(feat.second->_anchor_clone_timestamp)->Rot();
            Eigen::Vector3d p_IinG = state->_clones_IMU.at(feat.second->_anchor_clone_timestamp)->pos();
            // Feature in the global frame
            p_FinG =
                R_GtoI.transpose() * R_ItoC.transpose() * (feat.second->get_xyz(false) - p_IinC) + p_IinG;
        }
        active_tracks_posinG[feat.second->_featid] = p_FinG;
    }

    // Calibration of the first camera (cam0)
    std::shared_ptr<VectorBlock> distortion = state->_cam_intrinsics.at(0);
    std::shared_ptr<RigidPose> calibration = state->_calib_IMUtoCAM.at(0);
    Eigen::Matrix<double, 3, 3> R_ItoC = calibration->Rot();
    Eigen::Matrix<double, 3, 1> p_IinC = calibration->pos();

    // Get current IMU clone state
    std::shared_ptr<RigidPose> clone_Ii = state->_clones_IMU.at(active_tracks_time);
    Eigen::Matrix3d R_GtoIi = clone_Ii->Rot();
    Eigen::Vector3d p_IiinG = clone_Ii->pos();

    // 4. Next we can update our variable with the global position
    //    We also will project the features into the current frame
    for (const auto& feat : active_tracks_posinG) {

        // For now skip features not seen from current frame
        // TODO: should we publish other features not tracked in cam0??
        if (feat_uvs_in_cam0.find(feat.first) == feat_uvs_in_cam0.end())
            continue;

        // Calculate the depth of the feature in the current frame
        // Project SLAM feature and non-cam0 features into the current frame of reference
        Eigen::Vector3d p_FinIi = R_GtoIi * (feat.second - p_IiinG);
        Eigen::Vector3d p_FinCi = R_ItoC * p_FinIi + p_IinC;
        double depth = p_FinCi(2);
        Eigen::Vector2d uv_dist;
        if (feat_uvs_in_cam0.find(feat.first) != feat_uvs_in_cam0.end()) {
            uv_dist << (double)feat_uvs_in_cam0.at(feat.first).x, (double)feat_uvs_in_cam0.at(feat.first).y;
        } else {
            Eigen::Vector2d uv_norm;
            uv_norm << p_FinCi(0) / depth, p_FinCi(1) / depth;
            uv_dist = state->_cam_intrinsics_cameras.at(0)->distort_d(uv_norm);
        }

        // Skip if not valid (i.e. negative depth, or outside of image)
        if (depth < 0.1) {
            continue;
        }

        // Skip if not valid (i.e. negative depth, or outside of image)
        int width = state->_cam_intrinsics_cameras.at(0)->w();
        int height = state->_cam_intrinsics_cameras.at(0)->h();
        if (uv_dist(0) < 0 || (int)uv_dist(0) >= width || uv_dist(1) < 0 || (int)uv_dist(1) >= height) {
            // PRINT_DEBUG("feat %zu -> depth = %.2f | u_d = %.2f | v_d = %.2f\n",(*it2)->featid,depth,uv_dist(0),uv_dist(1));
            continue;
        }

        // Finally construct the uv and depth
        Eigen::Vector3d uvd;
        uvd << uv_dist, depth;
        active_tracks_uvd.insert({feat.first, uvd});
    }
    retri_rT3 = boost::posix_time::microsec_clock::local_time();

    // Timing information
    PRINT_ALL(CYAN "[RETRI-TIME]: %.4f seconds for triangulation (%zu tri of %zu active)\n" RESET,
              (retri_rT2 - retri_rT1).total_microseconds() * 1e-6, total_triangulated,
              active_feat_linsys_A.size());
    PRINT_ALL(CYAN "[RETRI-TIME]: %.4f seconds for re-projection into current\n" RESET,
              (retri_rT3 - retri_rT2).total_microseconds() * 1e-6);
    PRINT_ALL(CYAN "[RETRI-TIME]: %.4f seconds total\n" RESET,
              (retri_rT3 - retri_rT1).total_microseconds() * 1e-6);
}

TrackPreview FusionEngine::snapshot_track_preview(int64_t stamp_ns) {
    return {feature_tracker->get_last_images(), feature_tracker->get_last_obs(),
            feature_tracker->get_last_ids(),
            !bootstrap_complete ? "init"
            : rest_applied      ? "zvupt"
                                : "",
            stamp_ns};
}

cv::Mat FusionEngine::render_track_history() {

    // Return if not ready yet
    if (state == nullptr || feature_tracker == nullptr)
        return cv::Mat();

    // Build an id-list of what features we should highlight (i.e. SLAM)
    std::vector<size_t> highlighted_ids;
    for (const auto& feat : state->_features_SLAM) {
        highlighted_ids.push_back(feat.first);
    }

    // Text we will overlay if needed
    std::string overlay = (rest_applied) ? "zvupt" : "";
    overlay = (!bootstrap_complete) ? "init" : overlay;

    // Get the current active tracks
    cv::Mat img_history;
    feature_tracker->display_history(img_history, 255, 255, 0, 255, 255, 255, highlighted_ids, overlay);
    if (marker_tracker != nullptr) {
        marker_tracker->display_history(img_history, 0, 255, 255, 255, 255, 255, highlighted_ids, overlay);
        // marker_tracker->display_active(img_history, 0, 255, 255, 255, 255, 255, overlay);
    }

    // Finally return the image
    return img_history;
}

std::vector<Eigen::Vector3d> FusionEngine::active_landmarks() {
    std::vector<Eigen::Vector3d> slam_feats;
    for (auto& f : state->_features_SLAM) {
        if ((int)f.first <= 4 * state->_options.max_aruco_features)
            continue;
        if (xingji::model::PointParameterization::is_relative_representation(
                f.second->_feat_representation)) {
            // Assert that we have an anchor pose for this feature
            assert(f.second->_anchor_cam_id != -1);
            // Get calibration for our anchor camera
            Eigen::Matrix<double, 3, 3> R_ItoC = state->_calib_IMUtoCAM.at(f.second->_anchor_cam_id)->Rot();
            Eigen::Matrix<double, 3, 1> p_IinC = state->_calib_IMUtoCAM.at(f.second->_anchor_cam_id)->pos();
            // Anchor pose orientation and position
            Eigen::Matrix<double, 3, 3> R_GtoI =
                state->_clones_IMU.at(f.second->_anchor_clone_timestamp)->Rot();
            Eigen::Matrix<double, 3, 1> p_IinG =
                state->_clones_IMU.at(f.second->_anchor_clone_timestamp)->pos();
            // Feature in the global frame
            slam_feats.push_back(
                R_GtoI.transpose() * R_ItoC.transpose() * (f.second->get_xyz(false) - p_IinC) + p_IinG);
        } else {
            slam_feats.push_back(f.second->get_xyz(false));
        }
    }
    return slam_feats;
}

std::vector<Eigen::Vector3d> FusionEngine::active_fiducials() {
    std::vector<Eigen::Vector3d> aruco_feats;
    for (auto& f : state->_features_SLAM) {
        if ((int)f.first > 4 * state->_options.max_aruco_features)
            continue;
        if (xingji::model::PointParameterization::is_relative_representation(
                f.second->_feat_representation)) {
            // Assert that we have an anchor pose for this feature
            assert(f.second->_anchor_cam_id != -1);
            // Get calibration for our anchor camera
            Eigen::Matrix<double, 3, 3> R_ItoC = state->_calib_IMUtoCAM.at(f.second->_anchor_cam_id)->Rot();
            Eigen::Matrix<double, 3, 1> p_IinC = state->_calib_IMUtoCAM.at(f.second->_anchor_cam_id)->pos();
            // Anchor pose orientation and position
            Eigen::Matrix<double, 3, 3> R_GtoI =
                state->_clones_IMU.at(f.second->_anchor_clone_timestamp)->Rot();
            Eigen::Matrix<double, 3, 1> p_IinG =
                state->_clones_IMU.at(f.second->_anchor_clone_timestamp)->pos();
            // Feature in the global frame
            aruco_feats.push_back(
                R_GtoI.transpose() * R_ItoC.transpose() * (f.second->get_xyz(false) - p_IinC) + p_IinG);
        } else {
            aruco_feats.push_back(f.second->get_xyz(false));
        }
    }
    return aruco_feats;
}
