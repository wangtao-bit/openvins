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

void FusionEngine::process_frontend(const xingji::sensing::ImageBatch& message_const,
                                    PreparedStereoFrame* prepared, size_t pending_pairs) {
    // Keep the complete initialization identical to the baseline. Check once,
    // before predicting tracks or propagating the next image.
    if (params.startup_bias_guard && initialized() && !startup_bias.checked &&
        startup_bias.apply_once(state, initializer->initialized_dynamically(),
                                params.init_options.init_dyn_bias_a)) {
        propagator->invalidate_cache();
    }

    auto* trace = FilterTrace::current();
    if (trace && bootstrap_complete) {
        trace->capture(FilterTrace::Start, state);
        trace->zero = !rest_update
                          ? "未启用"
                          : (params.zupt_only_at_beginning && left_rest ? "仅启动时检查" : "沿用同刻判定");
    }
    // Start timing
    rT1 = boost::posix_time::microsec_clock::local_time();

    // Assert we have valid measurement data and ids
    assert(!message_const.sensor_ids.empty());
    assert(message_const.sensor_ids.size() == message_const.images.size());
    for (size_t i = 0; i < message_const.sensor_ids.size() - 1; i++) {
        assert(message_const.sensor_ids.at(i) != message_const.sensor_ids.at(i + 1));
    }

    // Downsample if we are downsampling
    xingji::sensing::ImageBatch message = message_const;
    for (size_t i = 0; i < message.sensor_ids.size() && params.downsample_cameras; i++) {
        cv::Mat img = message.images.at(i);
        cv::Mat mask = message.masks.at(i);
        cv::Mat img_temp, mask_temp;
        cv::pyrDown(img, img_temp, cv::Size(img.cols / 2.0, img.rows / 2.0));
        message.images.at(i) = img_temp;
        cv::pyrDown(mask, mask_temp, cv::Size(mask.cols / 2.0, mask.rows / 2.0));
        message.masks.at(i) = mask_temp;
    }

    // Rotation-only initialization omits translational flow. Use the wider,
    // unseeded search after a long exposure interval, regardless of arrival jitter.
    constexpr double rotation_seed_horizon_s = 0.05;
    if (prepared && bootstrap_complete && state->_timestamp == last_ordered_klt_stamp &&
        message.timestamp - last_ordered_klt_stamp <= rotation_seed_horizon_s) {
        Eigen::Matrix3d relative;
        if (propagator->predict_klt_rotation(state, message.timestamp, relative)) {
            for (int id : message.sensor_ids) {
                const Eigen::Matrix3d R = state->_calib_IMUtoCAM.at(id)->Rot();
                prepared->rotations.emplace_back(R * relative * R.transpose());
            }
        }
    }
    if (prepared && message.sensor_ids.size() == 2) {
        startup_tracking_recovery = xingji::bootstrap::startup_tracking_limited(
            bootstrap_complete, bootstrap_succeeded.load(), startup_tracking_recovery, pending_pairs);
        prepared->startup_backlog = startup_tracking_recovery;
        prepared->filter_stereo = params.stereo_epipolar_filter && params.use_stereo && initialized();
        const auto& left = state->_calib_IMUtoCAM.at(message.sensor_ids[0]);
        const auto& right = state->_calib_IMUtoCAM.at(message.sensor_ids[1]);
        const Eigen::Matrix3d R = right->Rot() * left->Rot().transpose();
        const Eigen::Vector3d baseline = right->pos() - R * left->pos();
        prepared->essential = skew_x(baseline) * R;
        prepared->rotation_patch = prepared->filter_stereo && params.stereo_rotation_patch;
        prepared->turn_recovery = prepared->rotation_patch && params.stereo_turn_recovery;
        prepared->recover_stereo = prepared->filter_stereo && params.stereo_recovery;
        prepared->catch_up = params.stereo_budgeted_recovery && prepared->recover_stereo && pending_pairs > 0;
        prepared->guided_repair =
            params.stereo_budgeted_recovery && prepared->recover_stereo && stationary.needs_stereo_repair();
        prepared->guided_recovery = prepared->recover_stereo && params.stereo_guided_recovery;
        prepared->bidirectional_recovery = prepared->guided_recovery && params.stereo_bidirectional_recovery;
        if (prepared->recover_stereo) {
            prepared->R_left_to_right = R;
            prepared->t_left_to_right = baseline;
        }
        prepared->have_stereo_geometry = baseline.norm() > 1e-9;
        if (prepared->filter_stereo &&
            (!prepared->have_stereo_geometry || state->_options.do_calib_camera_intrinsics ||
             state->_options.do_calib_camera_pose))
            throw std::runtime_error(
                "stereo_epipolar_filter requires a fixed, nonzero stereo baseline and fixed intrinsics");
    }
    if (prepared)
        last_ordered_klt_stamp = message.timestamp;
    const bool monitor =
        params.stationary_recovery && prepared && prepared->filter_stereo && message.sensor_ids.size() == 2;
    if (monitor) {
        const auto event = stationary.begin_frame(message.timestamp + state->_calib_dt_CAMtoIMU->value()(0),
                                                  pending_pairs > 0);
        if (event != ObservationMonitor::None) {
            FilterMath::add_bias_uncertainty(state, .01, .15);
            propagator->invalidate_cache();
            PRINT_WARNING(
                XINGJI_TEXT("[IMU] %.6f %s, increased bias uncertainty once.\n",
                            "【惯性监测】%.6f 秒%s，已一次性增加零偏不确定度。\n"),
                message.timestamp,
                event == ObservationMonitor::Timing
                    ? XINGJI_TEXT("timing change, possible source switch", "积分周期变化，疑似来源切换")
                    : XINGJI_TEXT("calibration count changed", "标定计数变化"));
        }
    }
    propagated_speed = -1;
    // Perform our feature tracking!
    if (auto klt = std::dynamic_pointer_cast<OpticalFlowTracker>(feature_tracker))
        klt->track_images(message, bootstrap_complete, prepared);
    else
        feature_tracker->track_images(message);

    if (monitor && params.stereo_budgeted_recovery)
        stationary.set_stereo_quality(prepared->stereo_pairs, prepared->deadline);

    // Test only an adjacent, gyro-seeded pair in the ordered stereo pipeline.
    // Reading the existing normalized observations leaves the MSCKF tracks intact.
    if (params.stereo_rotation_check && params.rapid_rotation_noise && bootstrap_complete) {
        RotationConsistency::Observation obs;
        bool active = false;
        const double dt = message.timestamp - state->_timestamp;
        if (stationary.valid() && prepared && prepared->recover_stereo && message.sensor_ids.size() == 2 &&
            prepared->rotations.size() == 2 && dt >= .01 && dt <= rotation_seed_horizon_s) {
            const auto& predicted = prepared->rotations.front();
            if (predicted.trace() < 1. + 2. * std::cos(4. * dt)) {
                const auto live =
                    feature_tracker->track_store()->at_timestamp(message.timestamp, false, true);
                const auto& cam = state->_cam_intrinsics_cameras.at(message.sensor_ids[0]);
                const auto K = cam->get_K();
                obs = RotationConsistency::estimate(live, message.sensor_ids[0], message.sensor_ids[1],
                                                    state->_timestamp, message.timestamp, predicted,
                                                    prepared->R_left_to_right, prepared->t_left_to_right,
                                                    Eigen::Vector2d(K(0, 0), K(1, 1)), cam->w(), cam->h());
            }
            active = rotation_check.observe(message.timestamp, obs);
        } else {
            rotation_check = {};
        }
        propagator->set_rotation_disagreement(active,
                                              message.timestamp + state->_calib_dt_CAMtoIMU->value()(0));
        if (trace) {
            trace->rotation_points = obs.points;
            trace->rotation_inliers = obs.inliers;
            trace->rotation_cells = obs.cells;
            trace->rotation_residual_deg = obs.angle_deg;
            trace->rotation_disagreement = active;
        }
    }

    // If the aruco tracker is available, the also pass to it
    // NOTE: binocular tracking for aruco doesn't make sense as we by default have the ids
    // NOTE: thus we just call the stereo tracking if we are doing binocular!
    if (bootstrap_complete && marker_tracker != nullptr) {
        marker_tracker->track_images(message);
    }
    rT2 = boost::posix_time::microsec_clock::local_time();

    // Check if we should do zero-velocity, if so update the state with it
    // Note that in the case that we only use in the beginning initialization phase
    // If we have since moved, then we should never try to do a zero velocity update!
    if (bootstrap_complete && rest_update != nullptr && (!params.zupt_only_at_beginning || !left_rest)) {
        // If the same state time, use the previous timestep decision
        if (state->_timestamp != message.timestamp) {
            rest_applied = rest_update->try_update(state, message.timestamp);
            if (trace)
                trace->capture(FilterTrace::Zupt, state);
        }
        if (rest_applied) {
            assert(state->_timestamp == message.timestamp);
            if (monitor)
                finish_stationary_check(message, true);
            if (trace) {
                trace->route = "零速分支";
                trace->capture(FilterTrace::End, state);
            }
            weak_vision_since = -1;
            supported_frames = 0;
            recovering_vision = false;
            need_stereo_support = false;
            motion_recovery = {};
            if (params.rotation_recovery_noise)
                propagator->set_rotation_support(0, 0);
            propagator->clean_old_imu_measurements(message.timestamp + state->_calib_dt_CAMtoIMU->value()(0) -
                                                   0.10);
            rest_update->clean_old_imu_measurements(message.timestamp +
                                                    state->_calib_dt_CAMtoIMU->value()(0) - 0.10);
            propagator->invalidate_cache();
            return;
        }
    }

    // If we do not have VIO initialization, then try to initialize
    // TODO: Or if we are trying to reset the system, then do that here!
    if (!bootstrap_complete) {
        bootstrap_complete = attempt_start(message, pending_pairs);
        if (!bootstrap_complete) {
            double time_track = (rT2 - rT1).total_microseconds() * 1e-6;
            PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for tracking\n" RESET, time_track);
            return;
        }
    }

    // Call on our propagate and update function
    if (trace && std::isnan(trace->snap[FilterTrace::Start].stamp))
        trace->capture(FilterTrace::Start, state);
    correct_from_tracks(message, prepared && prepared->filter_stereo && message.sensor_ids.size() == 2);
    if (trace)
        trace->capture(FilterTrace::End, state);
}
