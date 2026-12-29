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
#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/pipeline/fusion_engine.hpp"
#include <opencv2/core/eigen.hpp>
#include "xingji/diagnostics/filter_trace.hpp"
#include "xingji/observation/short_track_update.hpp"
#include "xingji/motion/stereo_displacement.hpp"

#include "xingji/tracking/track_history.hpp"
#include "xingji/tracking/track_store.hpp"
#include "xingji/tracking/triangulator.hpp"
#include "xingji/tracking/fiducial_tracker.hpp"
#include "xingji/tracking/descriptor_tracker.hpp"
#include "xingji/tracking/optical_flow_tracker.hpp"
#include "xingji/tracking/synthetic_tracker.hpp"
#include "xingji/model/map_point.hpp"
#include "xingji/model/point_parameterization.hpp"
#include "xingji/support/opencv_lambda_body.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/model/samples.hpp"

#include "xingji/bootstrap/bootstrapper.hpp"
#include "xingji/bootstrap/initialization_policy.hpp"

#include "xingji/filter/imu_integrator.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/observation/constraint_update.hpp"
#include "xingji/observation/landmark_update.hpp"
#include "xingji/observation/rest_update.hpp"

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::fusion;

FusionEngine::FusionEngine(PipelineConfig& params_) : bootstrap_running(false), bootstrap_succeeded(false) {

    // Nice startup message
    PRINT_DEBUG("=======================================\n");
    PRINT_DEBUG("Xingji VIO | starting fusion engine\n");
    PRINT_DEBUG("=======================================\n");

    // Nice debug
    this->params = params_;
    params.print_and_load_estimator();
    params.print_and_load_noise();
    params.print_and_load_state();
    params.print_and_load_trackers();

    // This will globally set the thread count we will use
    // -1 will reset to the system default threading (usually the num of cores)
    cv::setNumThreads(params.num_opencv_threads);
    cv::setRNGSeed(0);

    // Create the state!!
    state = std::make_shared<FilterState>(params.state_options);

    // Set the IMU intrinsics
    state->_calib_imu_dw->set_value(params.vec_dw);
    state->_calib_imu_dw->set_fej(params.vec_dw);
    state->_calib_imu_da->set_value(params.vec_da);
    state->_calib_imu_da->set_fej(params.vec_da);
    state->_calib_imu_tg->set_value(params.vec_tg);
    state->_calib_imu_tg->set_fej(params.vec_tg);
    state->_calib_imu_GYROtoIMU->set_value(params.q_GYROtoIMU);
    state->_calib_imu_GYROtoIMU->set_fej(params.q_GYROtoIMU);
    state->_calib_imu_ACCtoIMU->set_value(params.q_ACCtoIMU);
    state->_calib_imu_ACCtoIMU->set_fej(params.q_ACCtoIMU);

    stationary.enable_adaptive(params.stereo_adaptive_motion);
    if (params.stationary_recovery) {
        // Rest uses raw sensor axes and rebuilds the IMU-only state after
        // removing clones and landmarks. Online calibration must stay disabled.
        const auto& o = state->_options;
        if (o.num_cameras != 2 || !params.use_klt || !params.use_stereo || !params.stereo_epipolar_filter ||
            params.use_aruco || o.do_calib_camera_pose || o.do_calib_camera_intrinsics ||
            o.do_calib_camera_timeoffset || o.do_calib_imu_intrinsics || o.do_calib_imu_g_sensitivity ||
            !FilterState::Dm(o.imu_model, params.vec_dw).isIdentity() ||
            !FilterState::Dm(o.imu_model, params.vec_da).isIdentity() ||
            !FilterState::Tg(params.vec_tg).isZero() || !state->_calib_imu_GYROtoIMU->Rot().isIdentity() ||
            !state->_calib_imu_ACCtoIMU->Rot().isIdentity())
            throw std::runtime_error(
                "stationary_recovery requires fixed stereo KLT, no ArUco and identity IMU intrinsics");
    }

    // Timeoffset from camera to IMU
    Eigen::VectorXd temp_camimu_dt;
    temp_camimu_dt.resize(1);
    temp_camimu_dt(0) = params.calib_camimu_dt;
    state->_calib_dt_CAMtoIMU->set_value(temp_camimu_dt);
    state->_calib_dt_CAMtoIMU->set_fej(temp_camimu_dt);

    // Loop through and load each of the cameras
    state->_cam_intrinsics_cameras = params.camera_intrinsics;
    for (int i = 0; i < state->_options.num_cameras; i++) {
        state->_cam_intrinsics.at(i)->set_value(params.camera_intrinsics.at(i)->get_value());
        state->_cam_intrinsics.at(i)->set_fej(params.camera_intrinsics.at(i)->get_value());
        state->_calib_IMUtoCAM.at(i)->set_value(params.camera_extrinsics.at(i));
        state->_calib_IMUtoCAM.at(i)->set_fej(params.camera_extrinsics.at(i));
    }
    //===================================================================================

    // The local tracker works in camera 0 coordinates, with a fixed radtan rig.
    if (params.stereo_local_pose) {
        if (params.use_mask)
            throw std::runtime_error("stereo_local_pose does not support masked cameras");
        for (size_t i : {0, 1}) {
            const auto& model = state->_cam_intrinsics_cameras.at(i);
            if (!dynamic_cast<PinholeCamera*>(model.get()))
                throw std::runtime_error("stereo_local_pose requires radtan cameras");
            local_rig.K[i] = model->get_K();
            local_rig.D[i] = model->get_D();
        }
        const auto& left = state->_calib_IMUtoCAM.at(0);
        const auto& right = state->_calib_IMUtoCAM.at(1);
        const Eigen::Matrix3d R = right->Rot() * left->Rot().transpose();
        const Eigen::Vector3d baseline = right->pos() - R * left->pos();
        if (!(baseline.norm() > 1.e-6))
            throw std::runtime_error("stereo_local_pose requires a nonzero baseline");
        cv::eigen2cv(left->Rot(), local_rig.R_ci);
        cv::eigen2cv(left->pos(), local_rig.t_ci);
        cv::eigen2cv(R, local_rig.R_rl);
        cv::eigen2cv(baseline, local_rig.t_rl);
    }

    // If we are recording statistics, then open our file
    if (params.record_timing_information) {
        // If the file exists, then delete it
        if (boost::filesystem::exists(params.record_timing_filepath)) {
            boost::filesystem::remove(params.record_timing_filepath);
            PRINT_INFO(YELLOW "[STATS]: found old file found, deleted...\n" RESET);
        }
        // Create the directory that we will open the file in
        boost::filesystem::path p(params.record_timing_filepath);
        boost::filesystem::create_directories(p.parent_path());
        // Open our statistics file!
        of_statistics.open(params.record_timing_filepath, std::ofstream::out | std::ofstream::app);
        // Write the header information into it
        of_statistics << "# timestamp (sec),tracking,propagation,msckf update,";
        if (state->_options.max_slam_features > 0) {
            of_statistics << "slam update,slam delayed,";
        }
        of_statistics << "re-tri & marg,total" << std::endl;
    }
    //===================================================================================

    // Let's make a feature extractor
    // NOTE: after we initialize we will increase the total number of feature tracks
    // NOTE: we will split the total number of features over all cameras uniformly
    int init_max_features =
        std::floor((double)params.init_options.init_max_features / (double)params.state_options.num_cameras);
    if (params.use_klt) {
        feature_tracker = std::shared_ptr<ImageTracker>(new OpticalFlowTracker(
            state->_cam_intrinsics_cameras, init_max_features, state->_options.max_aruco_features,
            params.use_stereo, params.histogram_method, params.fast_threshold, params.grid_x, params.grid_y,
            params.min_px_dist));
    } else {
        feature_tracker = std::shared_ptr<ImageTracker>(new DescriptorTracker(
            state->_cam_intrinsics_cameras, init_max_features, state->_options.max_aruco_features,
            params.use_stereo, params.histogram_method, params.fast_threshold, params.grid_x, params.grid_y,
            params.min_px_dist, params.knn_ratio));
    }

    // Initialize our aruco tag extractor
    if (params.use_aruco) {
        marker_tracker = std::shared_ptr<ImageTracker>(
            new FiducialTracker(state->_cam_intrinsics_cameras, state->_options.max_aruco_features,
                                params.use_stereo, params.histogram_method, params.downsize_aruco));
    }

    // Initialize our state propagator
    propagator = std::make_shared<ImuIntegrator>(params.imu_noises, params.gravity_mag);

    // Our state initialize
    initializer = std::make_shared<xingji::bootstrap::Bootstrapper>(params.init_options,
                                                                    feature_tracker->track_store());

    // Make the updater!
    constraint_update = std::make_shared<ConstraintUpdate>(params.msckf_options, params.featinit_options);
    landmark_update =
        std::make_shared<LandmarkUpdate>(params.slam_options, params.aruco_options, params.featinit_options);

    // If we are using zero velocity updates, then create the updater
    if (params.try_zupt) {
        rest_update = std::make_shared<RestUpdate>(params.zupt_options, params.imu_noises,
                                                   feature_tracker->track_store(), propagator,
                                                   params.gravity_mag, params.zupt_max_velocity,
                                                   params.zupt_noise_multiplier, params.zupt_max_disparity);
    }
}
