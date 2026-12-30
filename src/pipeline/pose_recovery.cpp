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

Eigen::Vector4d FusionEngine::travel_quaternion() const {
    const Eigen::Quaterniond yaw(Eigen::AngleAxisd(travel_pose().yaw, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond attitude(state->_imu->quat());
    return (yaw * attitude).coeffs();
}

void FusionEngine::update_local_pose(const ImageBatch& message, const PreparedStereoFrame& prepared,
                                     size_t pending_pairs) {
    if ((!initialized() && !stationary_update_accepted()) || !pose_valid() ||
        state->_timestamp != message.timestamp || message.sensor_ids.size() != 2 ||
        message.sensor_ids[0] != 0 || message.sensor_ids[1] != 1 || message.images.size() != 2 ||
        !state->_imu->value().allFinite()) {
        local_tracker.reset();
        travel_tracker.reset();
        recovery_tracker.reset();
        recovery_streak = 0;
        return;
    }
    cv::Matx33d R_wi;
    cv::Vec3d position;
    cv::eigen2cv(state->_imu->Rot().transpose().eval(), R_wi);
    cv::eigen2cv(state->_imu->pos(), position);
    local_tracker.update(local_rig, message.timestamp, R_wi, position, state->_imu->vel().norm(),
                         message.images[0], message.images[1]);
    if (params.stereo_travel_pose) {
        MotionPoseTracker::Sample sample;
        sample.R_wi = R_wi;
        sample.robust = params.stereo_travel_robust;
        sample.turn_recovery = params.stereo_turn_recovery;
        sample.compact_revisit = params.stereo_budgeted_recovery;
        sample.async_revisit = sample.compact_revisit && prepared.deadline != FramePerformance::Time{};
        sample.defer_revisit = pending_pairs > 0 || !stationary.has_budget(16);
        sample.adaptive = params.stereo_adaptive_motion;
        sample.propagated_speed = propagated_speed;
        sample.support = stationary.support;
        cv::eigen2cv(state->_imu->vel(), sample.velocity);
        cv::eigen2cv(state->_imu->bias_g(), sample.bias);
        cv::Matx33d gyro;
        if (prepared.rotations.size() == 2) {
            cv::Matx33d relative;
            cv::eigen2cv(prepared.rotations.front(), relative);
            gyro = local_rig.R_ci.t() * relative.t() * local_rig.R_ci;
        }
        travel_tracker.update(local_rig, local_pose(), sample,
                              prepared.rotations.size() == 2 ? &gyro : nullptr, message.images[0],
                              message.images[1]);
    }
}

void FusionEngine::finish_stationary_check(const ImageBatch& message, bool zupt) {
    const bool was_valid = stationary.valid();
    Eigen::Vector3d visual_velocity;
    bool measured = false;
    // Reacquire metric visual motion with fresh corners when normal
    // temporal updates have failed, including after leaving a stop.
    const bool small_turn =
        params.stereo_adaptive_motion && state->_clones_IMU.size() >= 2 &&
        (state->_imu->Rot() * std::next(state->_clones_IMU.rbegin())->second->Rot().transpose()).trace() >
            1. + 2. * std::cos(.12);
    const bool limited = params.stereo_budgeted_recovery;
    const bool weak = params.stereo_adaptive_motion && was_valid && !zupt && !stationary.reliable() &&
                      small_turn && stationary.unsupported_time() > .25 &&
                      state->_timestamp == message.timestamp && state->_imu->vel().norm() < 3. &&
                      state->_imu->value().allFinite() && message.images.size() == 2;
    if (weak && !stationary.defer_recovery() && stationary.has_budget(16)) {
        auto* timing = FramePerformance::current();
        const auto begin = timing ? FramePerformance::Clock::now() : FramePerformance::Time{};
        const auto old = recovery_tracker.output();
        cv::Matx33d rotation;
        cv::Vec3d xyz;
        cv::eigen2cv(state->_imu->Rot().transpose().eval(), rotation);
        cv::eigen2cv(state->_imu->pos(), xyz);
        cv::Mat left = message.images[0], right = message.images[1];
        const auto rig = limited ? LocalPoseTracker::recovery_pair(local_rig, left, right) : local_rig;
        recovery_tracker.request_recovery(message.timestamp, limited);
        const auto& cur = recovery_tracker.update(rig, message.timestamp, rotation, xyz,
                                                  state->_imu->vel().norm(), left, right);
        if (timing)
            timing->spans.push_back({"recovery_stereo", begin, FramePerformance::Clock::now()});
        const double dt = cur.stamp - old.stamp;
        recovery_streak = LocalPoseTracker::confirmed_matches(recovery_streak, cur, dt, limited);
        // Weak accepted tracks can maintain the reference, but never double
        // count a velocity correction on a frame with a temporal update.
        if (recovery_streak >= 4 && stationary.support == 0) {
            const cv::Vec3d vel = (cur.position - old.position) / dt;
            cv::cv2eigen(vel, visual_velocity);
            measured = true;
        }
    } else if (!limited || !weak ||
               !LocalPoseTracker::can_bridge(message.timestamp - recovery_tracker.output().stamp)) {
        recovery_streak = 0;
        recovery_tracker.reset();
    }
    if (stationary.update(state, *feature_tracker, message, zupt, params.gravity_mag,
                          measured ? &visual_velocity : nullptr)) {
        local_tracker.reset();
        travel_tracker.reset();
        recovery_tracker.reset();
        recovery_streak = 0;
        feature_tracker->track_store()->cleanup_measurements(message.timestamp);
        weak_vision_since = -1;
        recovering_vision = need_stereo_support = false;
        supported_frames = 0;
        motion_recovery = {};
        rotation_check = {};
        propagator->set_rotation_disagreement(false);
        propagator->invalidate_cache();
        if (params.rotation_recovery_noise)
            propagator->set_rotation_support(0, 0);
        if (rest_update)
            rest_update->reset_history();
        PRINT_WARNING(
            XINGJI_TEXT(
                "[VIO] Verified stereo/IMU rest at %.6f, restarted local estimation. Global drift remains unknown.\n",
                "【定位恢复】%.6f 秒双目和惯性数据持续静止，已恢复相对定位，无法校正此前的全局漂移。\n"),
            message.timestamp);
    } else if (stationary.recovery_kind()) {
        propagator->invalidate_cache();
    } else if (was_valid && !stationary.valid()) {
        rotation_check = {};
        propagator->set_rotation_disagreement(false);
        PRINT_WARNING(
            XINGJI_TEXT(
                "[VIO] Suspended pose at %.6f, waiting for verified stereo/IMU rest.\n",
                "【定位保护】%.6f 秒约束不足或速度与静止证据冲突，已停发位姿，等待双目及惯性数据共同确认静止。\n"),
            message.timestamp);
    }
}
