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

void FusionEngine::ingest_imu(const xingji::sensing::InertialSample& message) {

    if (params.stationary_recovery && bootstrap_complete)
        stationary.feed(message);

    // The oldest time we need IMU with is the last clone
    // We shouldn't really need the whole window, but if we go backwards in time we will
    double oldest_time = state->margtimestep();
    if (oldest_time > state->_timestamp) {
        oldest_time = -1;
    }
    if (!bootstrap_complete) {
        oldest_time = message.timestamp - params.init_options.init_window_time +
                      state->_calib_dt_CAMtoIMU->value()(0) - 0.10;
    }
    propagator->feed_imu(message, oldest_time);

    // Push back to our initializer
    if (!bootstrap_complete) {
        initializer->feed_imu(message, oldest_time);
    }

    // Push back to the zero velocity updater if it is enabled
    // No need to push back if we are just doing the zv-update at the begining and we have moved
    if (bootstrap_complete && rest_update != nullptr && (!params.zupt_only_at_beginning || !left_rest)) {
        rest_update->feed_imu(message, oldest_time);
    }
}

void FusionEngine::process_simulation(
    double timestamp, const std::vector<int>& camids,
    const std::vector<std::vector<std::pair<size_t, Eigen::VectorXf>>>& feats) {

    // Start timing
    rT1 = boost::posix_time::microsec_clock::local_time();

    // Check if we actually have a simulated tracker
    // If not, recreate and re-cast the tracker to our simulation tracker
    std::shared_ptr<SyntheticTracker> trackSIM = std::dynamic_pointer_cast<SyntheticTracker>(feature_tracker);
    if (trackSIM == nullptr) {
        // Replace with the simulated tracker
        trackSIM = std::make_shared<SyntheticTracker>(state->_cam_intrinsics_cameras,
                                                      state->_options.max_aruco_features);
        feature_tracker = trackSIM;
        // Need to also replace it in init and zv-upt since it points to the feature_tracker db pointer
        initializer = std::make_shared<xingji::bootstrap::Bootstrapper>(params.init_options,
                                                                        feature_tracker->track_store());
        if (params.try_zupt) {
            rest_update = std::make_shared<RestUpdate>(
                params.zupt_options, params.imu_noises, feature_tracker->track_store(), propagator,
                params.gravity_mag, params.zupt_max_velocity, params.zupt_noise_multiplier,
                params.zupt_max_disparity);
        }
        PRINT_WARNING(RED "[SIM]: casting our tracker to a TrackSIM object!\n" RESET);
    }

    // Feed our simulation tracker
    trackSIM->process_simulation(timestamp, camids, feats);
    rT2 = boost::posix_time::microsec_clock::local_time();

    // Check if we should do zero-velocity, if so update the state with it
    // Note that in the case that we only use in the beginning initialization phase
    // If we have since moved, then we should never try to do a zero velocity update!
    if (bootstrap_complete && rest_update != nullptr && (!params.zupt_only_at_beginning || !left_rest)) {
        // If the same state time, use the previous timestep decision
        if (state->_timestamp != timestamp) {
            rest_applied = rest_update->try_update(state, timestamp);
        }
        if (rest_applied) {
            assert(state->_timestamp == timestamp);
            propagator->clean_old_imu_measurements(timestamp + state->_calib_dt_CAMtoIMU->value()(0) - 0.10);
            rest_update->clean_old_imu_measurements(timestamp + state->_calib_dt_CAMtoIMU->value()(0) - 0.10);
            propagator->invalidate_cache();
            return;
        }
    }

    // If we do not have VIO initialization, then return an error
    if (!bootstrap_complete) {
        PRINT_ERROR(
            RED "[SIM]: your vio system should already be initialized before simulating features!!!\n" RESET);
        PRINT_ERROR(RED
                    "[SIM]: initialize your system first before calling process_simulation()!!!!\n" RESET);
        std::exit(EXIT_FAILURE);
    }

    // Call on our propagate and update function
    // Simulation is either all sync, or single camera...
    xingji::sensing::ImageBatch message;
    message.timestamp = timestamp;
    for (auto const& camid : camids) {
        int width = state->_cam_intrinsics_cameras.at(camid)->w();
        int height = state->_cam_intrinsics_cameras.at(camid)->h();
        message.sensor_ids.push_back(camid);
        message.images.push_back(cv::Mat::zeros(cv::Size(width, height), CV_8UC1));
        message.masks.push_back(cv::Mat::zeros(cv::Size(width, height), CV_8UC1));
    }
    correct_from_tracks(message);
}

void FusionEngine::prepare_stereo(const xingji::sensing::ImageBatch& message, PreparedStereoFrame& out) {
    // Only used by the ordered real-camera KLT pipeline (no simulated tracker replacement).
    auto* equalization = params.stereo_adaptive_equalization ? &stereo_equalization : nullptr;
    std::static_pointer_cast<OpticalFlowTracker>(feature_tracker)->prepare(message, out, true, equalization);
}
