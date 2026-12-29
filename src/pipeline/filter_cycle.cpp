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

void FusionEngine::correct_from_tracks(const xingji::sensing::ImageBatch& message, bool filtered_stereo) {
    // State propagation, and clone augmentation

    // Return if the camera measurement is out of order
    auto* trace = FilterTrace::current();
    const bool monitor = filtered_stereo && params.stationary_recovery;
    if (state->_timestamp > message.timestamp) {
        if (trace)
            trace->route = "图像时间倒退";
        if (monitor)
            finish_stationary_check(message, false);
        PRINT_WARNING(
            XINGJI_TEXT(YELLOW "image received out of order, unable to do anything (prop dt = %3f)\n" RESET,
                        YELLOW "图像时间倒退，无法处理（传播时间差 %3f 秒）。\n" RESET),
            (message.timestamp - state->_timestamp));
        return;
    }

    // Propagate the state forward to the current update time
    // Also augment it with a new clone!
    // NOTE: if the state is already at the given time (can happen in sim)
    // NOTE: then no need to prop since we already are at the desired timestep
    if (state->_timestamp != message.timestamp) {
        xingji::sensing::FrameTimer prop(xingji::sensing::FramePerformance::current(),
                                         &xingji::sensing::FramePerformance::imu_propagation_ms,
                                         "imu_propagation");
        propagator->advance_and_clone(state, message.timestamp);
        if (params.stereo_adaptive_motion)
            propagated_speed = state->_imu->vel().norm();
        if (trace)
            trace->capture(FilterTrace::Prop, state);
    }
    rT3 = boost::posix_time::microsec_clock::local_time();
    xingji::sensing::FrameTimer select(xingji::sensing::FramePerformance::current(),
                                       &xingji::sensing::FramePerformance::feature_select_ms,
                                       "feature_select");

    // If we have not reached max clones, we should just return...
    // This isn't super ideal, but it keeps the logic after this easier...
    // We can start processing things when we have at least 5 clones since we can start triangulating things...
    if ((int)state->_clones_IMU.size() < std::min(state->_options.max_clone_size, 5)) {
        if (trace)
            trace->route = "等待历史位姿";
        if (monitor)
            finish_stationary_check(message, false);
        PRINT_DEBUG("waiting for enough clone states (%d of %d)....\n", (int)state->_clones_IMU.size(),
                    std::min(state->_options.max_clone_size, 5));
        return;
    }

    // Return if we where unable to propagate
    if (state->_timestamp != message.timestamp) {
        if (trace)
            trace->route = "传播未到图像时刻";
        if (monitor)
            finish_stationary_check(message, false);
        PRINT_WARNING(XINGJI_TEXT(RED
                                  "[PROP]: Propagator unable to propagate the state forward in time!\n" RESET,
                                  RED "【状态传播】无法将状态向前传播。\n" RESET));
        PRINT_WARNING(XINGJI_TEXT(RED "[PROP]: It has been %.3f since last time we propagated\n" RESET,
                                  RED "【状态传播】距上次传播已过 %.3f 秒。\n" RESET),
                      message.timestamp - state->_timestamp);
        return;
    }
    left_rest = true;
    // MSCKF features and KLT tracks that are SLAM features

    // Now, lets get all features that should be used for an update that are lost in the newest frame
    // We explicitly request features that have not been deleted (used) in another update step
    std::vector<std::shared_ptr<TrackHistory>> feats_lost, feats_marg, feats_slam;
    feats_lost = feature_tracker->track_store()->ended_before(state->_timestamp, false, true);

    // Don't need to get the oldest features until we reach our max number of clones
    if ((int)state->_clones_IMU.size() > state->_options.max_clone_size ||
        (int)state->_clones_IMU.size() > 5) {
        feats_marg = feature_tracker->track_store()->at_timestamp(state->margtimestep(), false, true);
        if (marker_tracker != nullptr && message.timestamp - startup_time >= params.dt_slam_delay) {
            feats_slam = marker_tracker->track_store()->at_timestamp(state->margtimestep(), false, true);
        }
    }

    // Remove any lost features that were from other image streams
    // E.g: if we are cam1 and cam0 has not processed yet, we don't want to try to use those in the update yet
    // E.g: thus we wait until cam0 process its newest image to remove features which were seen from that camera
    auto it1 = feats_lost.begin();
    while (it1 != feats_lost.end()) {
        bool found_current_message_camid = false;
        for (const auto& camuvpair : (*it1)->uvs) {
            if (std::find(message.sensor_ids.begin(), message.sensor_ids.end(), camuvpair.first) !=
                message.sensor_ids.end()) {
                found_current_message_camid = true;
                break;
            }
        }
        if (found_current_message_camid) {
            it1++;
        } else {
            it1 = feats_lost.erase(it1);
        }
    }

    // We also need to make sure that the max tracks does not contain any lost features
    // This could happen if the feature was lost in the last frame, but has a measurement at the marg timestep
    it1 = feats_lost.begin();
    while (it1 != feats_lost.end()) {
        if (std::find(feats_marg.begin(), feats_marg.end(), (*it1)) != feats_marg.end()) {
            // PRINT_WARNING(YELLOW "FOUND FEATURE THAT WAS IN BOTH feats_lost and feats_marg!!!!!!\n" RESET);
            it1 = feats_lost.erase(it1);
        } else {
            it1++;
        }
    }

    // Find tracks that have reached max length, these can be made into SLAM features
    std::vector<std::shared_ptr<TrackHistory>> feats_maxtracks;
    auto it2 = feats_marg.begin();
    while (it2 != feats_marg.end()) {
        // See if any of our camera's reached max track
        bool reached_max = false;
        for (const auto& cams : (*it2)->timestamps) {
            if ((int)cams.second.size() > state->_options.max_clone_size) {
                reached_max = true;
                break;
            }
        }
        // If max track, then add it to our possible slam feature list
        if (reached_max) {
            feats_maxtracks.push_back(*it2);
            it2 = feats_marg.erase(it2);
        } else {
            it2++;
        }
    }

    // Count how many aruco tags we have in our state
    int curr_aruco_tags = 0;
    auto it0 = state->_features_SLAM.begin();
    while (it0 != state->_features_SLAM.end()) {
        if ((int)(*it0).second->_featid <= 4 * state->_options.max_aruco_features)
            curr_aruco_tags++;
        it0++;
    }

    // Append a new SLAM feature if we have the room to do so
    // Also check that we have waited our delay amount (normally prevents bad first set of slam points)
    if (state->_options.max_slam_features > 0 && message.timestamp - startup_time >= params.dt_slam_delay &&
        (int)state->_features_SLAM.size() < state->_options.max_slam_features + curr_aruco_tags) {
        // Get the total amount to add, then the max amount that we can add given our marginalize feature array
        int amount_to_add =
            (state->_options.max_slam_features + curr_aruco_tags) - (int)state->_features_SLAM.size();
        int valid_amount =
            (amount_to_add > (int)feats_maxtracks.size()) ? (int)feats_maxtracks.size() : amount_to_add;
        // If we have at least 1 that we can add, lets add it!
        // Note: we remove them from the feat_marg array since we don't want to reuse information...
        if (valid_amount > 0) {
            feats_slam.insert(feats_slam.end(), feats_maxtracks.end() - valid_amount, feats_maxtracks.end());
            feats_maxtracks.erase(feats_maxtracks.end() - valid_amount, feats_maxtracks.end());
        }
    }

    // Loop through current SLAM features, we have tracks of them, grab them for this update!
    // NOTE: if we have a slam feature that has lost tracking, then we should marginalize it out
    // NOTE: we only enforce this if the current camera message is where the feature was seen from
    // NOTE: if you do not use FEJ, these types of slam features *degrade* the estimator performance....
    // NOTE: we will also marginalize SLAM features if they have failed their update a couple times in a row
    for (std::pair<const size_t, std::shared_ptr<MapPoint>>& landmark : state->_features_SLAM) {
        if (marker_tracker != nullptr) {
            std::shared_ptr<TrackHistory> feat1 =
                marker_tracker->track_store()->get_feature(landmark.second->_featid);
            if (feat1 != nullptr)
                feats_slam.push_back(feat1);
        }
        std::shared_ptr<TrackHistory> feat2 =
            feature_tracker->track_store()->get_feature(landmark.second->_featid);
        if (feat2 != nullptr)
            feats_slam.push_back(feat2);
        assert(landmark.second->_unique_camera_id != -1);
        bool current_unique_cam = std::find(message.sensor_ids.begin(), message.sensor_ids.end(),
                                            landmark.second->_unique_camera_id) != message.sensor_ids.end();
        if (feat2 == nullptr && current_unique_cam)
            landmark.second->should_marg = true;
        if (landmark.second->update_fail_count > 1)
            landmark.second->should_marg = true;
    }

    // Lets marginalize out all old SLAM features here
    // These are ones that where not successfully tracked into the current frame
    // We do *NOT* marginalize out our aruco tags landmarks
    FilterMath::marginalize_slam(state);

    // Separate our SLAM features into new ones, and old ones
    std::vector<std::shared_ptr<TrackHistory>> new_map_tracks, existing_map_tracks;
    for (size_t i = 0; i < feats_slam.size(); i++) {
        if (state->_features_SLAM.find(feats_slam.at(i)->featid) != state->_features_SLAM.end()) {
            existing_map_tracks.push_back(feats_slam.at(i));
            // PRINT_DEBUG("[UPDATE-SLAM]: found old feature %d (%d
            // measurements)\n",(int)feats_slam.at(i)->featid,(int)feats_slam.at(i)->timestamps_left.size());
        } else {
            new_map_tracks.push_back(feats_slam.at(i));
            // PRINT_DEBUG("[UPDATE-SLAM]: new feature ready %d (%d
            // measurements)\n",(int)feats_slam.at(i)->featid,(int)feats_slam.at(i)->timestamps_left.size());
        }
    }

    // Concatenate our MSCKF feature arrays (i.e., ones not being used for slam updates)
    std::vector<std::shared_ptr<TrackHistory>> constraint_tracks = feats_lost;
    constraint_tracks.insert(constraint_tracks.end(), feats_marg.begin(), feats_marg.end());
    constraint_tracks.insert(constraint_tracks.end(), feats_maxtracks.begin(), feats_maxtracks.end());
    // Now that we have a list of features, lets do the EKF update for MSCKF and SLAM!

    // Sort based on track length
    // TODO: we should have better selection logic here (i.e. even feature distribution in the FOV etc..)
    // TODO: right now features that are "lost" are at the front of this vector, while ones at the end are long-tracks
    auto compare_feat = [](const std::shared_ptr<TrackHistory>& a,
                           const std::shared_ptr<TrackHistory>& b) -> bool {
        size_t asize = 0;
        size_t bsize = 0;
        for (const auto& pair : a->timestamps)
            asize += pair.second.size();
        for (const auto& pair : b->timestamps)
            bsize += pair.second.size();
        return asize < bsize;
    };
    std::sort(constraint_tracks.begin(), constraint_tracks.end(), compare_feat);

    // Pass them to our MSCKF updater
    // NOTE: if we have more then the max, we select the "best" ones (i.e. max tracks) for this update
    // NOTE: this should only really be used if you want to track a lot of features, or have limited computational resources
    if ((int)constraint_tracks.size() > state->_options.max_msckf_in_update)
        constraint_tracks.erase(constraint_tracks.begin(),
                                constraint_tracks.end() - state->_options.max_msckf_in_update);
    ShortTrackUpdate early;
    StereoDisplacement motion, slow_motion;
    double velocity_sigma = 0;
    const bool can_append =
        need_stereo_support && int(constraint_tracks.size()) < state->_options.max_msckf_in_update;
    if (filtered_stereo && params.stereo_early_update && (can_append || motion_recovery.pending()) &&
        state->_clones_IMU.size() >= 2) {
        const double prev = std::next(state->_clones_IMU.rbegin())->first;
        const auto live = feature_tracker->track_store()->at_timestamp(message.timestamp, false, true);
        if (can_append)
            early.append(live, feats_slam, constraint_tracks, state->_options.max_msckf_in_update,
                         message.sensor_ids[0], message.sensor_ids[1], prev, message.timestamp);
        if (trace)
            trace->early_candidates = early.size();
        if (params.stereo_motion_recovery) {
            motion = StereoDisplacement::estimate(*state, live, message.sensor_ids[0], message.sensor_ids[1]);
            if (params.stereo_slow_recovery && stationary.valid() && early.size() >= 6)
                slow_motion = StereoDisplacement::estimate(*state, live, message.sensor_ids[0],
                                                           message.sensor_ids[1], true);
            velocity_sigma =
                std::sqrt(FilterMath::marginal_covariance(state, {state->_imu->v()}).diagonal().maxCoeff());
            if (trace) {
                trace->motion_points = motion.points;
                trace->motion_inliers = motion.inliers;
                trace->motion_cells = motion.cells;
                trace->motion_range = motion.depth_ratio;
                trace->velocity_sigma = velocity_sigma;
                if (motion.inliers) {
                    trace->motion_speed = motion.velocity.norm();
                    trace->motion_error = motion.disagreement.norm();
                }
            }
        }
    }
    select.stop();
    if (auto* p = xingji::sensing::FramePerformance::current())
        p->msckf_candidates = constraint_tracks.size();
#ifdef XINGJI_REPLAY
    if (last_update_time == -1 && trace && trace->before_first_update)
        trace->before_first_update();
#endif
    StartupBiasRegularization* startup = nullptr;
    if (params.startup_bias_regularization && !startup_regularization.checked) {
        startup_regularization.sigma = params.startup_bias_sigma;
        startup_regularization.min_step = params.startup_bias_min_step;
        startup_regularization.dynamic = initializer->initialized_dynamically();
        startup = &startup_regularization;
    }
    xingji::sensing::FrameTimer msckf(xingji::sensing::FramePerformance::current(),
                                      &xingji::sensing::FramePerformance::msckf_total_ms, "msckf_total");
    constraint_update->update(state, constraint_tracks, early.size() ? &early : nullptr, startup,
                              last_update_time == -1 ? 0.0 : params.single_track_step_m);
    if (startup && startup->applied) {
        PRINT_INFO(XINGJI_TEXT("[MSCKF]: startup accel bias guard: %zu inliers, step %.4f -> %.4f m/s^2\n",
                               "【启动零偏保护】MSCKF 内点 %zu，加速度计零偏修正量 %.4f -> %.4f m/s^2\n"),
                   startup->inliers, startup->proposed, startup->used);
    }
    const int early_used = early.consume(constraint_tracks);
    if (trace) {
        trace->early_used = early_used;
        trace->early_gate = early.rejected;
        trace->early_gate_peak = early.peak_rejected_ratio;
    }
    if (trace) {
        trace->route = "视觉分支";
        trace->capture(FilterTrace::Msckf, state);
    }
    msckf.stop();
    propagator->invalidate_cache();
    rT4 = boost::posix_time::microsec_clock::local_time();

    // Perform SLAM delay init and update
    // NOTE: that we provide the option here to do a *sequential* update
    // NOTE: this will be a lot faster but won't be as accurate.
    std::vector<std::shared_ptr<TrackHistory>> accepted_map_tracks;
    if (trace)
        trace->slam_input = existing_map_tracks.size();
    while (!existing_map_tracks.empty()) {
        // Get sub vector of the features we will update with
        std::vector<std::shared_ptr<TrackHistory>> featsup_TEMP;
        featsup_TEMP.insert(featsup_TEMP.begin(), existing_map_tracks.begin(),
                            existing_map_tracks.begin() + std::min(state->_options.max_slam_in_update,
                                                                   (int)existing_map_tracks.size()));
        existing_map_tracks.erase(existing_map_tracks.begin(),
                                  existing_map_tracks.begin() + std::min(state->_options.max_slam_in_update,
                                                                         (int)existing_map_tracks.size()));
        // Do the update
        xingji::sensing::FrameTimer slam(xingji::sensing::FramePerformance::current(),
                                         &xingji::sensing::FramePerformance::slam_update_ms, "slam_update");
        landmark_update->update(state, featsup_TEMP);
        accepted_map_tracks.insert(accepted_map_tracks.end(), featsup_TEMP.begin(), featsup_TEMP.end());
        propagator->invalidate_cache();
    }
    if (trace && trace->slam_input)
        trace->capture(FilterTrace::Slam, state);
    existing_map_tracks = accepted_map_tracks;
    rT5 = boost::posix_time::microsec_clock::local_time();
    xingji::sensing::FrameTimer delay(xingji::sensing::FramePerformance::current(),
                                      &xingji::sensing::FramePerformance::delayed_init_ms, "delayed_init");
    const bool trace_delay = trace && !new_map_tracks.empty();
    // Limit early consumption of live tracks. Count multi-clone inliers separately
    // for diagnosis: a same-clone stereo pair need not constrain motion.
    if (trace || params.rotation_recovery_noise || (filtered_stereo && params.stationary_recovery)) {
        const auto temporal =
            std::count_if(constraint_tracks.begin(), constraint_tracks.end(), ShortTrackUpdate::spans_clones);
        if (trace)
            trace->temporal_msckf = temporal;
        if (filtered_stereo && params.stationary_recovery)
            stationary.support = temporal + existing_map_tracks.size();
        if (params.rotation_recovery_noise) {
            const double imu_time = state->_timestamp + state->_calib_dt_CAMtoIMU->value()(0);
            propagator->set_rotation_support(imu_time,
                                             filtered_stereo ? temporal + existing_map_tracks.size() : 0);
        }
    }
    need_stereo_support = filtered_stereo && params.stereo_early_update &&
                          constraint_tracks.size() + existing_map_tracks.size() < 3;
    if (params.slam_recovery_budget_m > 0) {
        const auto support = constraint_tracks.size() + existing_map_tracks.size();
        // With stereo motion monitoring, arm the guard only on a confirmed
        // recovery. A brief occlusion alone need not invalidate the next landmark.
        if (!params.stereo_motion_recovery && weak_vision_since >= 0 &&
            message.timestamp - weak_vision_since >= 0.20)
            recovering_vision = true;
        if (support == 0 || (recovering_vision && support < 3)) {
            supported_frames = 0;
            if (weak_vision_since < 0)
                weak_vision_since = message.timestamp;
        } else {
            weak_vision_since = -1;
            // Keep the guard until weak frames have aged out of the clone window.
            if (recovering_vision && ++supported_frames > state->_options.max_clone_size)
                recovering_vision = false;
        }
    }
    if (trace)
        trace->guarded = recovering_vision;
    landmark_update->delayed_init(state, new_map_tracks,
                                  recovering_vision ? params.slam_recovery_budget_m : 0);
    if (trace_delay) {
        trace->new_used = new_map_tracks.size();
        trace->capture(FilterTrace::NewLandmarks, state);
    }
    if (params.stereo_motion_recovery) {
        const int support = constraint_tracks.size() + existing_map_tracks.size() + new_map_tracks.size();
        Eigen::Vector3d extra = motion_recovery.consider(message.timestamp, motion, velocity_sigma,
                                                         early.size(), early.rejected, support);
        const bool correct_speed =
            params.stereo_slow_recovery &&
            motion_recovery.confirm_slow(message.timestamp, slow_motion, velocity_sigma, early.size(),
                                         early.rejected, support);
        if (correct_speed)
            extra =
                std::min(.6, .5 * slow_motion.disagreement.norm()) * slow_motion.disagreement.normalized();
        if (trace && params.stereo_slow_recovery) {
            trace->slow_frames = correct_speed ? 5 : motion_recovery.slow_count();
            if (slow_motion.inliers) {
                trace->slow_speed = slow_motion.velocity.norm();
                trace->slow_difference = slow_motion.disagreement.norm();
            }
        }
        if (extra.squaredNorm() > 0) {
            if (params.slam_recovery_budget_m > 0) {
                recovering_vision = true;
                supported_frames = 0;
            }
            FilterMath::add_velocity_uncertainty(state, extra);
            if (correct_speed) {
                // The image pair measures mean velocity over the last interval.
                // Apply its signed residual only along the disagreement direction.
                // The state and covariance are updated together; do not assume zero speed.
                const Eigen::MatrixXd H = extra.normalized().transpose();
                const Eigen::VectorXd residual =
                    Eigen::VectorXd::Constant(1, -slow_motion.disagreement.norm());
                const Eigen::MatrixXd R = Eigen::MatrixXd::Constant(1, 1, .20 * .20);
                FilterMath::correct(state, {state->_imu->v()}, H, residual, R);
                if (trace)
                    trace->slow_sigma = extra.norm();
            } else if (trace) {
                trace->recovery_sigma = extra.norm();
            }
            propagator->invalidate_cache();
        }
    }
    delay.stop();
    xingji::sensing::FrameTimer marg(xingji::sensing::FramePerformance::current(),
                                     &xingji::sensing::FramePerformance::marginalization_ms,
                                     "marginalization");
    rT6 = boost::posix_time::microsec_clock::local_time();
    // Update our visualization feature set, and clean up the old features

    // Re-triangulate all current tracks in the current frame
    if (message.sensor_ids.at(0) == 0) {

        // Re-triangulate features
        if (export_loop_tracks)
            refresh_track_depths(message);

        // Clear the MSCKF features only on the base camera
        // Thus we should be able to visualize the other unique camera stream
        // MSCKF features as they will also be appended to the vector
        constraint_points.clear();
    }

    // Save all the MSCKF features used in the update
    for (auto const& feat : constraint_tracks) {
        constraint_points.push_back(feat->p_FinG);
        feat->to_delete = true;
    }
    // Cleanup, marginalize out what we don't need any more...

    // Remove features that where used for the update from our extractors at the last timestep
    // This allows for measurements to be used in the future if they failed to be used this time
    // Note we need to do this before we feed a new image, as we want all new measurements to NOT be deleted
    feature_tracker->track_store()->cleanup();
    if (marker_tracker != nullptr) {
        marker_tracker->track_store()->cleanup();
    }

    // First do anchor change if we are about to lose an anchor pose
    landmark_update->change_anchors(state);

    // Cleanup any features older than the marginalization time
    if ((int)state->_clones_IMU.size() > state->_options.max_clone_size) {
        feature_tracker->track_store()->cleanup_measurements(state->margtimestep());
        if (marker_tracker != nullptr) {
            marker_tracker->track_store()->cleanup_measurements(state->margtimestep());
        }
    }

    // Finally marginalize the oldest clone if needed
    FilterMath::marginalize_old_clone(state);
    marg.stop();
    rT7 = boost::posix_time::microsec_clock::local_time();
    // Debug info, and stats tracking

    // Get timing statitics information
    double time_track = (rT2 - rT1).total_microseconds() * 1e-6;
    double time_prop = (rT3 - rT2).total_microseconds() * 1e-6;
    double time_msckf = (rT4 - rT3).total_microseconds() * 1e-6;
    double time_slam_update = (rT5 - rT4).total_microseconds() * 1e-6;
    double time_slam_delay = (rT6 - rT5).total_microseconds() * 1e-6;
    double time_marg = (rT7 - rT6).total_microseconds() * 1e-6;
    double time_total = (rT7 - rT1).total_microseconds() * 1e-6;

    // Timing information
    PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for tracking\n" RESET, time_track);
    PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for propagation\n" RESET, time_prop);
    PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for MSCKF update (%d feats)\n" RESET, time_msckf,
                (int)constraint_tracks.size());
    if (state->_options.max_slam_features > 0) {
        PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for SLAM update (%d feats)\n" RESET, time_slam_update,
                    (int)state->_features_SLAM.size());
        PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for SLAM delayed init (%d feats)\n" RESET, time_slam_delay,
                    (int)new_map_tracks.size());
    }
    PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for re-tri & marg (%d clones in state)\n" RESET, time_marg,
                (int)state->_clones_IMU.size());

    std::stringstream ss;
    ss << "[TIME]: " << std::setprecision(4) << time_total << " seconds for total (camera";
    for (const auto& id : message.sensor_ids) {
        ss << " " << id;
    }
    ss << ")" << std::endl;
    PRINT_DEBUG(BLUE "%s" RESET, ss.str().c_str());

    // Finally if we are saving stats to file, lets save it to file
    if (params.record_timing_information && of_statistics.is_open()) {
        // We want to publish in the IMU clock frame
        // The timestamp in the state will be the last camera time
        double t_ItoC = state->_calib_dt_CAMtoIMU->value()(0);
        double timestamp_inI = state->_timestamp + t_ItoC;
        // Append to the file
        of_statistics << std::fixed << std::setprecision(15) << timestamp_inI << "," << std::fixed
                      << std::setprecision(5) << time_track << "," << time_prop << "," << time_msckf << ",";
        if (state->_options.max_slam_features > 0) {
            of_statistics << time_slam_update << "," << time_slam_delay << ",";
        }
        of_statistics << time_marg << "," << time_total << std::endl;
        of_statistics.flush();
    }

    if (monitor)
        finish_stationary_check(message, false);
    if (!pose_valid())
        return;

    // Update our distance traveled
    if (last_update_time != -1 && state->_clones_IMU.find(last_update_time) != state->_clones_IMU.end()) {
        Eigen::Matrix<double, 3, 1> dx = state->_imu->pos() - state->_clones_IMU.at(last_update_time)->pos();
        distance += dx.norm();
    }
    if (last_update_time == -1 && params.rapid_rotation_noise)
        propagator->enable_rapid_rotation_noise(params.rotation_recovery_noise);
    last_update_time = message.timestamp;

    // Debug, print our current state
    PRINT_INFO(
        XINGJI_TEXT(
            "q_GtoI = %.3f,%.3f,%.3f,%.3f | p_IinG = %.3f,%.3f,%.3f | dist = %.2f (meters)\n",
            "【位姿】姿态四元数（世界系到惯性系，x,y,z,w）= %.3f,%.3f,%.3f,%.3f | 位置（世界系，米）= %.3f,%.3f,%.3f | 累计估计路程=%.2f 米\n"),
        state->_imu->quat()(0), state->_imu->quat()(1), state->_imu->quat()(2), state->_imu->quat()(3),
        state->_imu->pos()(0), state->_imu->pos()(1), state->_imu->pos()(2), distance);
    PRINT_INFO(
        XINGJI_TEXT(
            "bg = %.4f,%.4f,%.4f | ba = %.4f,%.4f,%.4f\n",
            "【惯性传感器零偏】陀螺仪（弧度/秒）= %.4f,%.4f,%.4f | 加速度计（米/秒²）= %.4f,%.4f,%.4f\n"),
        state->_imu->bias_g()(0), state->_imu->bias_g()(1), state->_imu->bias_g()(2),
        state->_imu->bias_a()(0), state->_imu->bias_a()(1), state->_imu->bias_a()(2));

    // Debug for camera imu offset
    if (state->_options.do_calib_camera_timeoffset) {
        PRINT_INFO("camera-imu timeoffset = %.5f\n", state->_calib_dt_CAMtoIMU->value()(0));
    }

    // Debug for camera intrinsics
    if (state->_options.do_calib_camera_intrinsics) {
        for (int i = 0; i < state->_options.num_cameras; i++) {
            std::shared_ptr<VectorBlock> calib = state->_cam_intrinsics.at(i);
            PRINT_INFO("cam%d intrinsics = %.3f,%.3f,%.3f,%.3f | %.3f,%.3f,%.3f,%.3f\n", (int)i,
                       calib->value()(0), calib->value()(1), calib->value()(2), calib->value()(3),
                       calib->value()(4), calib->value()(5), calib->value()(6), calib->value()(7));
        }
    }

    // Debug for camera extrinsics
    if (state->_options.do_calib_camera_pose) {
        for (int i = 0; i < state->_options.num_cameras; i++) {
            std::shared_ptr<RigidPose> calib = state->_calib_IMUtoCAM.at(i);
            PRINT_INFO("cam%d extrinsics = %.3f,%.3f,%.3f,%.3f | %.3f,%.3f,%.3f\n", (int)i, calib->quat()(0),
                       calib->quat()(1), calib->quat()(2), calib->quat()(3), calib->pos()(0), calib->pos()(1),
                       calib->pos()(2));
        }
    }

    // Debug for imu intrinsics
    if (state->_options.do_calib_imu_intrinsics &&
        state->_options.imu_model == FilterConfig::ImuModel::KALIBR) {
        PRINT_INFO("q_GYROtoI = %.3f,%.3f,%.3f,%.3f\n", state->_calib_imu_GYROtoIMU->value()(0),
                   state->_calib_imu_GYROtoIMU->value()(1), state->_calib_imu_GYROtoIMU->value()(2),
                   state->_calib_imu_GYROtoIMU->value()(3));
    }
    if (state->_options.do_calib_imu_intrinsics &&
        state->_options.imu_model == FilterConfig::ImuModel::RPNG) {
        PRINT_INFO("q_ACCtoI = %.3f,%.3f,%.3f,%.3f\n", state->_calib_imu_ACCtoIMU->value()(0),
                   state->_calib_imu_ACCtoIMU->value()(1), state->_calib_imu_ACCtoIMU->value()(2),
                   state->_calib_imu_ACCtoIMU->value()(3));
    }
    if (state->_options.do_calib_imu_intrinsics &&
        state->_options.imu_model == FilterConfig::ImuModel::KALIBR) {
        PRINT_INFO("Dw = | %.4f,%.4f,%.4f | %.4f,%.4f | %.4f |\n", state->_calib_imu_dw->value()(0),
                   state->_calib_imu_dw->value()(1), state->_calib_imu_dw->value()(2),
                   state->_calib_imu_dw->value()(3), state->_calib_imu_dw->value()(4),
                   state->_calib_imu_dw->value()(5));
        PRINT_INFO("Da = | %.4f,%.4f,%.4f | %.4f,%.4f | %.4f |\n", state->_calib_imu_da->value()(0),
                   state->_calib_imu_da->value()(1), state->_calib_imu_da->value()(2),
                   state->_calib_imu_da->value()(3), state->_calib_imu_da->value()(4),
                   state->_calib_imu_da->value()(5));
    }
    if (state->_options.do_calib_imu_intrinsics &&
        state->_options.imu_model == FilterConfig::ImuModel::RPNG) {
        PRINT_INFO("Dw = | %.4f | %.4f,%.4f | %.4f,%.4f,%.4f |\n", state->_calib_imu_dw->value()(0),
                   state->_calib_imu_dw->value()(1), state->_calib_imu_dw->value()(2),
                   state->_calib_imu_dw->value()(3), state->_calib_imu_dw->value()(4),
                   state->_calib_imu_dw->value()(5));
        PRINT_INFO("Da = | %.4f | %.4f,%.4f | %.4f,%.4f,%.4f |\n", state->_calib_imu_da->value()(0),
                   state->_calib_imu_da->value()(1), state->_calib_imu_da->value()(2),
                   state->_calib_imu_da->value()(3), state->_calib_imu_da->value()(4),
                   state->_calib_imu_da->value()(5));
    }
    if (state->_options.do_calib_imu_intrinsics && state->_options.do_calib_imu_g_sensitivity) {
        PRINT_INFO("Tg = | %.4f,%.4f,%.4f |  %.4f,%.4f,%.4f | %.4f,%.4f,%.4f |\n",
                   state->_calib_imu_tg->value()(0), state->_calib_imu_tg->value()(1),
                   state->_calib_imu_tg->value()(2), state->_calib_imu_tg->value()(3),
                   state->_calib_imu_tg->value()(4), state->_calib_imu_tg->value()(5),
                   state->_calib_imu_tg->value()(6), state->_calib_imu_tg->value()(7),
                   state->_calib_imu_tg->value()(8));
    }
}
