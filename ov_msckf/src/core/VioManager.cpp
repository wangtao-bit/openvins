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
 */

#include "utils/ConsoleLanguage.h"
#include "utils/FramePerformance.h"
#include "VioManager.h"
#include <opencv2/core/eigen.hpp>
#include "core/DriftTrace.h"
#include "core/StereoEarlyUpdate.h"
#include "core/StereoMotion.h"

#include "feat/Feature.h"
#include "feat/FeatureDatabase.h"
#include "feat/FeatureInitializer.h"
#include "track/TrackAruco.h"
#include "track/TrackDescriptor.h"
#include "track/TrackKLT.h"
#include "track/TrackSIM.h"
#include "types/Landmark.h"
#include "types/LandmarkRepresentation.h"
#include "utils/opencv_lambda_body.h"
#include "utils/print.h"
#include "utils/sensor_data.h"

#include "init/InertialInitializer.h"
#include "init/InitializationPolicy.h"

#include "state/Propagator.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "update/UpdaterMSCKF.h"
#include "update/UpdaterSLAM.h"
#include "update/UpdaterZeroVelocity.h"

using namespace ov_core;
using namespace ov_type;
using namespace ov_msckf;

VioManager::VioManager(VioManagerOptions &params_) : thread_init_running(false), thread_init_success(false) {

  // Nice startup message
  PRINT_DEBUG("=======================================\n");
  PRINT_DEBUG("OPENVINS ON-MANIFOLD EKF IS STARTING\n");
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
  state = std::make_shared<State>(params.state_options);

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
    const auto &o = state->_options;
    if (o.num_cameras != 2 || !params.use_klt || !params.use_stereo || !params.stereo_epipolar_filter || params.use_aruco ||
        o.do_calib_camera_pose || o.do_calib_camera_intrinsics || o.do_calib_camera_timeoffset || o.do_calib_imu_intrinsics ||
        o.do_calib_imu_g_sensitivity || !State::Dm(o.imu_model, params.vec_dw).isIdentity() ||
        !State::Dm(o.imu_model, params.vec_da).isIdentity() || !State::Tg(params.vec_tg).isZero() ||
        !state->_calib_imu_GYROtoIMU->Rot().isIdentity() || !state->_calib_imu_ACCtoIMU->Rot().isIdentity())
      throw std::runtime_error("stationary_recovery requires fixed stereo KLT, no ArUco and identity IMU intrinsics");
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
  //===================================================================================
  //===================================================================================

  // The local tracker works in camera 0 coordinates, with a fixed radtan rig.
  if (params.stereo_local_pose) {
    if (params.use_mask) throw std::runtime_error("stereo_local_pose does not support masked cameras");
    for (size_t i : {0, 1}) {
      const auto &model = state->_cam_intrinsics_cameras.at(i);
      if (!dynamic_cast<CamRadtan *>(model.get())) throw std::runtime_error("stereo_local_pose requires radtan cameras");
      local_rig.K[i] = model->get_K();
      local_rig.D[i] = model->get_D();
    }
    const auto &left = state->_calib_IMUtoCAM.at(0);
    const auto &right = state->_calib_IMUtoCAM.at(1);
    const Eigen::Matrix3d R = right->Rot() * left->Rot().transpose();
    const Eigen::Vector3d baseline = right->pos() - R * left->pos();
    if (!(baseline.norm() > 1.e-6)) throw std::runtime_error("stereo_local_pose requires a nonzero baseline");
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
  //===================================================================================
  //===================================================================================

  // Let's make a feature extractor
  // NOTE: after we initialize we will increase the total number of feature tracks
  // NOTE: we will split the total number of features over all cameras uniformly
  int init_max_features = std::floor((double)params.init_options.init_max_features / (double)params.state_options.num_cameras);
  if (params.use_klt) {
    trackFEATS = std::shared_ptr<TrackBase>(new TrackKLT(state->_cam_intrinsics_cameras, init_max_features,
                                                         state->_options.max_aruco_features, params.use_stereo, params.histogram_method,
                                                         params.fast_threshold, params.grid_x, params.grid_y, params.min_px_dist));
  } else {
    trackFEATS = std::shared_ptr<TrackBase>(new TrackDescriptor(
        state->_cam_intrinsics_cameras, init_max_features, state->_options.max_aruco_features, params.use_stereo, params.histogram_method,
        params.fast_threshold, params.grid_x, params.grid_y, params.min_px_dist, params.knn_ratio));
  }

  // Initialize our aruco tag extractor
  if (params.use_aruco) {
    trackARUCO = std::shared_ptr<TrackBase>(new TrackAruco(state->_cam_intrinsics_cameras, state->_options.max_aruco_features,
                                                           params.use_stereo, params.histogram_method, params.downsize_aruco));
  }

  // Initialize our state propagator
  propagator = std::make_shared<Propagator>(params.imu_noises, params.gravity_mag);

  // Our state initialize
  initializer = std::make_shared<ov_init::InertialInitializer>(params.init_options, trackFEATS->get_feature_database());

  // Make the updater!
  updaterMSCKF = std::make_shared<UpdaterMSCKF>(params.msckf_options, params.featinit_options);
  updaterSLAM = std::make_shared<UpdaterSLAM>(params.slam_options, params.aruco_options, params.featinit_options);

  // If we are using zero velocity updates, then create the updater
  if (params.try_zupt) {
    updaterZUPT = std::make_shared<UpdaterZeroVelocity>(params.zupt_options, params.imu_noises, trackFEATS->get_feature_database(),
                                                        propagator, params.gravity_mag, params.zupt_max_velocity,
                                                        params.zupt_noise_multiplier, params.zupt_max_disparity);
  }
}

void VioManager::feed_measurement_imu(const ov_core::ImuData &message) {

  if (params.stationary_recovery && is_initialized_vio) stationary.feed(message);

  // The oldest time we need IMU with is the last clone
  // We shouldn't really need the whole window, but if we go backwards in time we will
  double oldest_time = state->margtimestep();
  if (oldest_time > state->_timestamp) {
    oldest_time = -1;
  }
  if (!is_initialized_vio) {
    oldest_time = message.timestamp - params.init_options.init_window_time + state->_calib_dt_CAMtoIMU->value()(0) - 0.10;
  }
  propagator->feed_imu(message, oldest_time);

  // Push back to our initializer
  if (!is_initialized_vio) {
    initializer->feed_imu(message, oldest_time);
  }

  // Push back to the zero velocity updater if it is enabled
  // No need to push back if we are just doing the zv-update at the begining and we have moved
  if (is_initialized_vio && updaterZUPT != nullptr && (!params.zupt_only_at_beginning || !has_moved_since_zupt)) {
    updaterZUPT->feed_imu(message, oldest_time);
  }
}

void VioManager::feed_measurement_simulation(double timestamp, const std::vector<int> &camids,
                                             const std::vector<std::vector<std::pair<size_t, Eigen::VectorXf>>> &feats) {

  // Start timing
  rT1 = boost::posix_time::microsec_clock::local_time();

  // Check if we actually have a simulated tracker
  // If not, recreate and re-cast the tracker to our simulation tracker
  std::shared_ptr<TrackSIM> trackSIM = std::dynamic_pointer_cast<TrackSIM>(trackFEATS);
  if (trackSIM == nullptr) {
    // Replace with the simulated tracker
    trackSIM = std::make_shared<TrackSIM>(state->_cam_intrinsics_cameras, state->_options.max_aruco_features);
    trackFEATS = trackSIM;
    // Need to also replace it in init and zv-upt since it points to the trackFEATS db pointer
    initializer = std::make_shared<ov_init::InertialInitializer>(params.init_options, trackFEATS->get_feature_database());
    if (params.try_zupt) {
      updaterZUPT = std::make_shared<UpdaterZeroVelocity>(params.zupt_options, params.imu_noises, trackFEATS->get_feature_database(),
                                                          propagator, params.gravity_mag, params.zupt_max_velocity,
                                                          params.zupt_noise_multiplier, params.zupt_max_disparity);
    }
    PRINT_WARNING(RED "[SIM]: casting our tracker to a TrackSIM object!\n" RESET);
  }

  // Feed our simulation tracker
  trackSIM->feed_measurement_simulation(timestamp, camids, feats);
  rT2 = boost::posix_time::microsec_clock::local_time();

  // Check if we should do zero-velocity, if so update the state with it
  // Note that in the case that we only use in the beginning initialization phase
  // If we have since moved, then we should never try to do a zero velocity update!
  if (is_initialized_vio && updaterZUPT != nullptr && (!params.zupt_only_at_beginning || !has_moved_since_zupt)) {
    // If the same state time, use the previous timestep decision
    if (state->_timestamp != timestamp) {
      did_zupt_update = updaterZUPT->try_update(state, timestamp);
    }
    if (did_zupt_update) {
      assert(state->_timestamp == timestamp);
      propagator->clean_old_imu_measurements(timestamp + state->_calib_dt_CAMtoIMU->value()(0) - 0.10);
      updaterZUPT->clean_old_imu_measurements(timestamp + state->_calib_dt_CAMtoIMU->value()(0) - 0.10);
      propagator->invalidate_cache();
      return;
    }
  }

  // If we do not have VIO initialization, then return an error
  if (!is_initialized_vio) {
    PRINT_ERROR(RED "[SIM]: your vio system should already be initialized before simulating features!!!\n" RESET);
    PRINT_ERROR(RED "[SIM]: initialize your system first before calling feed_measurement_simulation()!!!!\n" RESET);
    std::exit(EXIT_FAILURE);
  }

  // Call on our propagate and update function
  // Simulation is either all sync, or single camera...
  ov_core::CameraData message;
  message.timestamp = timestamp;
  for (auto const &camid : camids) {
    int width = state->_cam_intrinsics_cameras.at(camid)->w();
    int height = state->_cam_intrinsics_cameras.at(camid)->h();
    message.sensor_ids.push_back(camid);
    message.images.push_back(cv::Mat::zeros(cv::Size(width, height), CV_8UC1));
    message.masks.push_back(cv::Mat::zeros(cv::Size(width, height), CV_8UC1));
  }
  do_feature_propagate_update(message);
}

void VioManager::prepare_ordered_camera(const ov_core::CameraData &message, PreparedKltFrame &out) {
  // Only used by the ordered real-camera KLT pipeline (no simulated tracker replacement).
  auto *equalization = params.stereo_adaptive_equalization ? &stereo_equalization : nullptr;
  std::static_pointer_cast<TrackKLT>(trackFEATS)->prepare(message, out, true, equalization);
}

Eigen::Vector4d VioManager::travel_quaternion() const {
  const Eigen::Quaterniond yaw(Eigen::AngleAxisd(travel_pose().yaw, Eigen::Vector3d::UnitZ()));
  const Eigen::Quaterniond attitude(state->_imu->quat());
  return (yaw * attitude).coeffs();
}

void VioManager::update_local_pose(const CameraData &message, const PreparedKltFrame &prepared) {
  if ((!initialized() && !stationary_update_accepted()) || !pose_valid() || state->_timestamp != message.timestamp ||
      message.sensor_ids.size() != 2 || message.sensor_ids[0] != 0 || message.sensor_ids[1] != 1 || message.images.size() != 2 ||
      !state->_imu->value().allFinite()) {
    local_tracker.reset();
    travel_tracker.reset();
    recovery_tracker.reset();
    recovery_streak=0;
    return;
  }
  cv::Matx33d R_wi;
  cv::Vec3d position;
  cv::eigen2cv(state->_imu->Rot().transpose().eval(), R_wi);
  cv::eigen2cv(state->_imu->pos(), position);
  local_tracker.update(local_rig, message.timestamp, R_wi, position, state->_imu->vel().norm(), message.images[0], message.images[1]);
  if (params.stereo_travel_pose) {
    StereoTravelPose::Sample sample;
    sample.R_wi = R_wi;
    sample.robust = params.stereo_travel_robust;
    sample.turn_recovery = params.stereo_turn_recovery;
    sample.adaptive=params.stereo_adaptive_motion;
    sample.propagated_speed=propagated_speed;
    sample.support=stationary.support;
    cv::eigen2cv(state->_imu->vel(), sample.velocity);
    cv::eigen2cv(state->_imu->bias_g(), sample.bias);
    cv::Matx33d gyro;
    if (prepared.rotations.size() == 2) {
      cv::Matx33d relative;
      cv::eigen2cv(prepared.rotations.front(), relative);
      gyro = local_rig.R_ci.t() * relative.t() * local_rig.R_ci;
    }
    travel_tracker.update(local_rig, local_pose(), sample, prepared.rotations.size() == 2 ? &gyro : nullptr, message.images[0],
                          message.images[1]);
  }
}

void VioManager::finish_stationary_check(const CameraData &message, bool zupt) {
  const bool was_valid = stationary.valid();
  Eigen::Vector3d visual_velocity;
  bool measured = false;
  // Reacquire metric visual motion with fresh corners when normal
  // temporal updates have failed, including after leaving a stop.
  const bool small_turn =
      params.stereo_adaptive_motion && state->_clones_IMU.size() >= 2 &&
      (state->_imu->Rot() * std::next(state->_clones_IMU.rbegin())->second->Rot().transpose()).trace() > 1. + 2. * std::cos(.12);
  if (params.stereo_adaptive_motion && was_valid && !zupt && stationary.support == 0 && small_turn && stationary.unsupported_time() > .25 &&
      state->_timestamp == message.timestamp && state->_imu->vel().norm() < 3. && state->_imu->value().allFinite() &&
      message.images.size() == 2) {
    const auto old = recovery_tracker.output();
    cv::Matx33d rotation;
    cv::Vec3d xyz;
    cv::eigen2cv(state->_imu->Rot().transpose().eval(), rotation);
    cv::eigen2cv(state->_imu->pos(), xyz);
    recovery_tracker.request_recovery(message.timestamp);
    const auto &cur = recovery_tracker.update(local_rig, message.timestamp, rotation, xyz, state->_imu->vel().norm(), message.images[0],
                                              message.images[1]);
    const double dt = cur.stamp - old.stamp;
    recovery_streak = cur.matched && cur.inliers >= 20 && dt > .01 && dt <= .05 ? std::min(recovery_streak + 1, 4) : 0;
    if (recovery_streak >= 4) {
      const cv::Vec3d vel = (cur.position - old.position) / dt;
      cv::cv2eigen(vel, visual_velocity);
      measured = true;
    }
  } else {
    recovery_streak = 0;
    recovery_tracker.reset();
  }
  if (stationary.update(state, *trackFEATS, message, zupt, params.gravity_mag, measured ? &visual_velocity : nullptr)) {
    local_tracker.reset();
    travel_tracker.reset();
    recovery_tracker.reset();
    recovery_streak = 0;
    trackFEATS->get_feature_database()->cleanup_measurements(message.timestamp);
    good_features_MSCKF.clear();
    active_tracks_posinG.clear();
    active_tracks_uvd.clear();
    active_feat_linsys_A.clear();
    active_feat_linsys_b.clear();
    active_feat_linsys_count.clear();
    active_tracks_time = -1;
    weak_vision_since = -1;
    recovering_vision = need_stereo_support = false;
    supported_frames = 0;
    motion_recovery = {};
    rotation_check = {};
    propagator->set_rotation_disagreement(false);
    propagator->invalidate_cache();
    if (params.rotation_recovery_noise)
      propagator->set_rotation_support(0, 0);
    if (updaterZUPT)
      updaterZUPT->reset_history();
    PRINT_WARNING(OV_CONSOLE_TEXT("[VIO] Verified stereo/IMU rest at %.6f, restarted local estimation. Global drift remains unknown.\n",
                                  "【定位恢复】%.6f 秒双目和惯性数据持续静止，已恢复相对定位，无法校正此前的全局漂移。\n"),
                  message.timestamp);
  } else if (stationary.recovery_kind()) {
    propagator->invalidate_cache();
  } else if (was_valid && !stationary.valid()) {
    rotation_check = {};
    propagator->set_rotation_disagreement(false);
    PRINT_WARNING(OV_CONSOLE_TEXT("[VIO] Suspended pose at %.6f, waiting for verified stereo/IMU rest.\n",
                  "【定位保护】%.6f 秒约束不足或速度与静止证据冲突，已停发位姿，等待双目及惯性数据共同确认静止。\n"), message.timestamp);
  }
}

void VioManager::track_image_and_update(const ov_core::CameraData &message_const, PreparedKltFrame *prepared, size_t pending_pairs) {
  // Keep the complete initialization identical to the baseline. Check once,
  // before predicting tracks or propagating the next image.
  if (params.startup_bias_guard && initialized() && !startup_bias.checked &&
      startup_bias.apply_once(state, initializer->initialized_dynamically(), params.init_options.init_dyn_bias_a)) {
    propagator->invalidate_cache();
  }

  auto *trace = DriftTrace::current();
  if (trace && is_initialized_vio) {
    trace->capture(DriftTrace::Start, state);
    trace->zero = !updaterZUPT ? "未启用" : (params.zupt_only_at_beginning && has_moved_since_zupt ? "仅启动时检查" : "沿用同刻判定");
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
  ov_core::CameraData message = message_const;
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
  if (prepared && is_initialized_vio && state->_timestamp == last_ordered_klt_stamp &&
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
    startup_tracking_recovery = ov_init::startup_tracking_limited(is_initialized_vio, thread_init_success.load(),
                                                                 startup_tracking_recovery, pending_pairs);
    prepared->startup_backlog = startup_tracking_recovery;
    prepared->filter_stereo = params.stereo_epipolar_filter && params.use_stereo && initialized();
    const auto &left = state->_calib_IMUtoCAM.at(message.sensor_ids[0]);
    const auto &right = state->_calib_IMUtoCAM.at(message.sensor_ids[1]);
    const Eigen::Matrix3d R = right->Rot() * left->Rot().transpose();
    const Eigen::Vector3d baseline = right->pos() - R * left->pos();
    prepared->essential = skew_x(baseline) * R;
    prepared->rotation_patch = prepared->filter_stereo && params.stereo_rotation_patch;
    prepared->turn_recovery = prepared->rotation_patch && params.stereo_turn_recovery;
    prepared->recover_stereo = prepared->filter_stereo && params.stereo_recovery;
    prepared->guided_recovery = prepared->recover_stereo && params.stereo_guided_recovery;
    prepared->bidirectional_recovery = prepared->guided_recovery && params.stereo_bidirectional_recovery;
    if (prepared->recover_stereo) {
      prepared->R_left_to_right = R;
      prepared->t_left_to_right = baseline;
    }
    prepared->have_stereo_geometry = baseline.norm() > 1e-9;
    if (prepared->filter_stereo && (!prepared->have_stereo_geometry || state->_options.do_calib_camera_intrinsics ||
                                    state->_options.do_calib_camera_pose))
      throw std::runtime_error("stereo_epipolar_filter requires a fixed, nonzero stereo baseline and fixed intrinsics");
  }
  if (prepared) last_ordered_klt_stamp = message.timestamp;
  const bool monitor = params.stationary_recovery && prepared && prepared->filter_stereo && message.sensor_ids.size() == 2;
  if (monitor) {
    const auto event = stationary.begin_frame(message.timestamp + state->_calib_dt_CAMtoIMU->value()(0));
    if (event != StationaryRecovery::None) {
      StateHelper::add_bias_uncertainty(state, .01, .15);
      propagator->invalidate_cache();
      PRINT_WARNING(OV_CONSOLE_TEXT("[IMU] %.6f %s, increased bias uncertainty once.\n",
                    "【惯性监测】%.6f 秒%s，已一次性增加零偏不确定度。\n"), message.timestamp,
                    event == StationaryRecovery::Timing ? OV_CONSOLE_TEXT("timing change, possible source switch", "积分周期变化，疑似来源切换")
                                                        : OV_CONSOLE_TEXT("calibration count changed", "标定计数变化"));
    }
  }
  propagated_speed=-1;
  // Perform our feature tracking!
  if (auto klt = std::dynamic_pointer_cast<TrackKLT>(trackFEATS))
    klt->feed_new_camera(message, is_initialized_vio, prepared);
  else
    trackFEATS->feed_new_camera(message);

  // Test only an adjacent, gyro-seeded pair in the ordered stereo pipeline.
  // Reading the existing normalized observations leaves the MSCKF tracks intact.
  if (params.stereo_rotation_check && params.rapid_rotation_noise && is_initialized_vio) {
    StereoRotationCheck::Observation obs;
    bool active = false;
    const double dt = message.timestamp - state->_timestamp;
    if (stationary.valid() && prepared && prepared->recover_stereo && message.sensor_ids.size() == 2 &&
        prepared->rotations.size() == 2 && dt >= .01 && dt <= rotation_seed_horizon_s) {
      const auto &predicted = prepared->rotations.front();
      if (predicted.trace() < 1. + 2. * std::cos(4. * dt)) {
        const auto live = trackFEATS->get_feature_database()->features_containing(message.timestamp, false, true);
        const auto &cam = state->_cam_intrinsics_cameras.at(message.sensor_ids[0]);
        const auto K = cam->get_K();
        obs = StereoRotationCheck::estimate(live, message.sensor_ids[0], message.sensor_ids[1], state->_timestamp, message.timestamp,
                                            predicted, prepared->R_left_to_right, prepared->t_left_to_right,
                                            Eigen::Vector2d(K(0, 0), K(1, 1)), cam->w(), cam->h());
      }
      active = rotation_check.observe(message.timestamp, obs);
    } else {
      rotation_check = {};
    }
    propagator->set_rotation_disagreement(active, message.timestamp + state->_calib_dt_CAMtoIMU->value()(0));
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
  if (is_initialized_vio && trackARUCO != nullptr) {
    trackARUCO->feed_new_camera(message);
  }
  rT2 = boost::posix_time::microsec_clock::local_time();

  // Check if we should do zero-velocity, if so update the state with it
  // Note that in the case that we only use in the beginning initialization phase
  // If we have since moved, then we should never try to do a zero velocity update!
  if (is_initialized_vio && updaterZUPT != nullptr && (!params.zupt_only_at_beginning || !has_moved_since_zupt)) {
    // If the same state time, use the previous timestep decision
    if (state->_timestamp != message.timestamp) {
      did_zupt_update = updaterZUPT->try_update(state, message.timestamp);
      if (trace) trace->capture(DriftTrace::Zupt, state);
    }
    if (did_zupt_update) {
      assert(state->_timestamp == message.timestamp);
      if (monitor) finish_stationary_check(message, true);
      if (trace) { trace->route = "零速分支"; trace->capture(DriftTrace::End, state); }
      weak_vision_since = -1;
      supported_frames = 0;
      recovering_vision = false;
      need_stereo_support = false;
      motion_recovery = {};
      if (params.rotation_recovery_noise) propagator->set_rotation_support(0, 0);
      propagator->clean_old_imu_measurements(message.timestamp + state->_calib_dt_CAMtoIMU->value()(0) - 0.10);
      updaterZUPT->clean_old_imu_measurements(message.timestamp + state->_calib_dt_CAMtoIMU->value()(0) - 0.10);
      propagator->invalidate_cache();
      return;
    }
  }

  // If we do not have VIO initialization, then try to initialize
  // TODO: Or if we are trying to reset the system, then do that here!
  if (!is_initialized_vio) {
    is_initialized_vio = try_to_initialize(message, pending_pairs);
    if (!is_initialized_vio) {
      double time_track = (rT2 - rT1).total_microseconds() * 1e-6;
      PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for tracking\n" RESET, time_track);
      return;
    }
  }

  // Call on our propagate and update function
  if (trace && std::isnan(trace->snap[DriftTrace::Start].stamp)) trace->capture(DriftTrace::Start, state);
  do_feature_propagate_update(message, prepared && prepared->filter_stereo && message.sensor_ids.size() == 2);
  if (trace) trace->capture(DriftTrace::End, state);
}

void VioManager::do_feature_propagate_update(const ov_core::CameraData &message, bool filtered_stereo) {

  //===================================================================================
  // State propagation, and clone augmentation
  //===================================================================================

  // Return if the camera measurement is out of order
  auto *trace = DriftTrace::current();
  const bool monitor = filtered_stereo && params.stationary_recovery;
  if (state->_timestamp > message.timestamp) {
    if (trace) trace->route = "图像时间倒退";
    if (monitor) finish_stationary_check(message, false);
    PRINT_WARNING(OV_CONSOLE_TEXT(YELLOW "image received out of order, unable to do anything (prop dt = %3f)\n" RESET,
            YELLOW "图像时间倒退，无法处理（传播时间差 %3f 秒）。\n" RESET),
                  (message.timestamp - state->_timestamp));
    return;
  }

  // Propagate the state forward to the current update time
  // Also augment it with a new clone!
  // NOTE: if the state is already at the given time (can happen in sim)
  // NOTE: then no need to prop since we already are at the desired timestep
  if (state->_timestamp != message.timestamp) {
    ov_core::FrameTimer prop(ov_core::FramePerformance::current(), &ov_core::FramePerformance::imu_propagation_ms, "imu_propagation");
    propagator->propagate_and_clone(state, message.timestamp);
    if(params.stereo_adaptive_motion)propagated_speed=state->_imu->vel().norm();
    if (trace) trace->capture(DriftTrace::Prop, state);
  }
  rT3 = boost::posix_time::microsec_clock::local_time();
  ov_core::FrameTimer select(ov_core::FramePerformance::current(), &ov_core::FramePerformance::feature_select_ms, "feature_select");


  // If we have not reached max clones, we should just return...
  // This isn't super ideal, but it keeps the logic after this easier...
  // We can start processing things when we have at least 5 clones since we can start triangulating things...
  if ((int)state->_clones_IMU.size() < std::min(state->_options.max_clone_size, 5)) {
    if (trace) trace->route = "等待历史位姿";
    if (monitor) finish_stationary_check(message, false);
    PRINT_DEBUG("waiting for enough clone states (%d of %d)....\n", (int)state->_clones_IMU.size(),
                std::min(state->_options.max_clone_size, 5));
    return;
  }

  // Return if we where unable to propagate
  if (state->_timestamp != message.timestamp) {
    if (trace) trace->route = "传播未到图像时刻";
    if (monitor) finish_stationary_check(message, false);
    PRINT_WARNING(OV_CONSOLE_TEXT(RED "[PROP]: Propagator unable to propagate the state forward in time!\n" RESET,
            RED "【状态传播】无法将状态向前传播。\n" RESET));
    PRINT_WARNING(OV_CONSOLE_TEXT(RED "[PROP]: It has been %.3f since last time we propagated\n" RESET,
            RED "【状态传播】距上次传播已过 %.3f 秒。\n" RESET), message.timestamp - state->_timestamp);
    return;
  }
  has_moved_since_zupt = true;

  //===================================================================================
  // MSCKF features and KLT tracks that are SLAM features
  //===================================================================================

  // Now, lets get all features that should be used for an update that are lost in the newest frame
  // We explicitly request features that have not been deleted (used) in another update step
  std::vector<std::shared_ptr<Feature>> feats_lost, feats_marg, feats_slam;
  feats_lost = trackFEATS->get_feature_database()->features_not_containing_newer(state->_timestamp, false, true);

  // Don't need to get the oldest features until we reach our max number of clones
  if ((int)state->_clones_IMU.size() > state->_options.max_clone_size || (int)state->_clones_IMU.size() > 5) {
    feats_marg = trackFEATS->get_feature_database()->features_containing(state->margtimestep(), false, true);
    if (trackARUCO != nullptr && message.timestamp - startup_time >= params.dt_slam_delay) {
      feats_slam = trackARUCO->get_feature_database()->features_containing(state->margtimestep(), false, true);
    }
  }

  // Remove any lost features that were from other image streams
  // E.g: if we are cam1 and cam0 has not processed yet, we don't want to try to use those in the update yet
  // E.g: thus we wait until cam0 process its newest image to remove features which were seen from that camera
  auto it1 = feats_lost.begin();
  while (it1 != feats_lost.end()) {
    bool found_current_message_camid = false;
    for (const auto &camuvpair : (*it1)->uvs) {
      if (std::find(message.sensor_ids.begin(), message.sensor_ids.end(), camuvpair.first) != message.sensor_ids.end()) {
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
  std::vector<std::shared_ptr<Feature>> feats_maxtracks;
  auto it2 = feats_marg.begin();
  while (it2 != feats_marg.end()) {
    // See if any of our camera's reached max track
    bool reached_max = false;
    for (const auto &cams : (*it2)->timestamps) {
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
    int amount_to_add = (state->_options.max_slam_features + curr_aruco_tags) - (int)state->_features_SLAM.size();
    int valid_amount = (amount_to_add > (int)feats_maxtracks.size()) ? (int)feats_maxtracks.size() : amount_to_add;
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
  for (std::pair<const size_t, std::shared_ptr<Landmark>> &landmark : state->_features_SLAM) {
    if (trackARUCO != nullptr) {
      std::shared_ptr<Feature> feat1 = trackARUCO->get_feature_database()->get_feature(landmark.second->_featid);
      if (feat1 != nullptr)
        feats_slam.push_back(feat1);
    }
    std::shared_ptr<Feature> feat2 = trackFEATS->get_feature_database()->get_feature(landmark.second->_featid);
    if (feat2 != nullptr)
      feats_slam.push_back(feat2);
    assert(landmark.second->_unique_camera_id != -1);
    bool current_unique_cam =
        std::find(message.sensor_ids.begin(), message.sensor_ids.end(), landmark.second->_unique_camera_id) != message.sensor_ids.end();
    if (feat2 == nullptr && current_unique_cam)
      landmark.second->should_marg = true;
    if (landmark.second->update_fail_count > 1)
      landmark.second->should_marg = true;
  }

  // Lets marginalize out all old SLAM features here
  // These are ones that where not successfully tracked into the current frame
  // We do *NOT* marginalize out our aruco tags landmarks
  StateHelper::marginalize_slam(state);

  // Separate our SLAM features into new ones, and old ones
  std::vector<std::shared_ptr<Feature>> feats_slam_DELAYED, feats_slam_UPDATE;
  for (size_t i = 0; i < feats_slam.size(); i++) {
    if (state->_features_SLAM.find(feats_slam.at(i)->featid) != state->_features_SLAM.end()) {
      feats_slam_UPDATE.push_back(feats_slam.at(i));
      // PRINT_DEBUG("[UPDATE-SLAM]: found old feature %d (%d
      // measurements)\n",(int)feats_slam.at(i)->featid,(int)feats_slam.at(i)->timestamps_left.size());
    } else {
      feats_slam_DELAYED.push_back(feats_slam.at(i));
      // PRINT_DEBUG("[UPDATE-SLAM]: new feature ready %d (%d
      // measurements)\n",(int)feats_slam.at(i)->featid,(int)feats_slam.at(i)->timestamps_left.size());
    }
  }

  // Concatenate our MSCKF feature arrays (i.e., ones not being used for slam updates)
  std::vector<std::shared_ptr<Feature>> featsup_MSCKF = feats_lost;
  featsup_MSCKF.insert(featsup_MSCKF.end(), feats_marg.begin(), feats_marg.end());
  featsup_MSCKF.insert(featsup_MSCKF.end(), feats_maxtracks.begin(), feats_maxtracks.end());

  //===================================================================================
  // Now that we have a list of features, lets do the EKF update for MSCKF and SLAM!
  //===================================================================================

  // Sort based on track length
  // TODO: we should have better selection logic here (i.e. even feature distribution in the FOV etc..)
  // TODO: right now features that are "lost" are at the front of this vector, while ones at the end are long-tracks
  auto compare_feat = [](const std::shared_ptr<Feature> &a, const std::shared_ptr<Feature> &b) -> bool {
    size_t asize = 0;
    size_t bsize = 0;
    for (const auto &pair : a->timestamps)
      asize += pair.second.size();
    for (const auto &pair : b->timestamps)
      bsize += pair.second.size();
    return asize < bsize;
  };
  std::sort(featsup_MSCKF.begin(), featsup_MSCKF.end(), compare_feat);

  // Pass them to our MSCKF updater
  // NOTE: if we have more then the max, we select the "best" ones (i.e. max tracks) for this update
  // NOTE: this should only really be used if you want to track a lot of features, or have limited computational resources
  if ((int)featsup_MSCKF.size() > state->_options.max_msckf_in_update)
    featsup_MSCKF.erase(featsup_MSCKF.begin(), featsup_MSCKF.end() - state->_options.max_msckf_in_update);
  StereoEarlyUpdate early;
  StereoMotion motion, slow_motion;
  double velocity_sigma = 0;
  const bool can_append = need_stereo_support && int(featsup_MSCKF.size()) < state->_options.max_msckf_in_update;
  if (filtered_stereo && params.stereo_early_update && (can_append || motion_recovery.pending()) && state->_clones_IMU.size() >= 2) {
    const double prev = std::next(state->_clones_IMU.rbegin())->first;
    const auto live = trackFEATS->get_feature_database()->features_containing(message.timestamp, false, true);
    if (can_append)
      early.append(live, feats_slam, featsup_MSCKF, state->_options.max_msckf_in_update, message.sensor_ids[0], message.sensor_ids[1],
                   prev, message.timestamp);
    if (trace) trace->early_candidates = early.size();
    if (params.stereo_motion_recovery) {
      motion = StereoMotion::estimate(*state, live, message.sensor_ids[0], message.sensor_ids[1]);
      if (params.stereo_slow_recovery && stationary.valid() && early.size() >= 6)
        slow_motion = StereoMotion::estimate(*state, live, message.sensor_ids[0], message.sensor_ids[1], true);
      velocity_sigma = std::sqrt(StateHelper::get_marginal_covariance(state, {state->_imu->v()}).diagonal().maxCoeff());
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
  if (auto *p = ov_core::FramePerformance::current()) p->msckf_candidates = featsup_MSCKF.size();
#ifdef OV_STEREO_AB
  if (timelastupdate == -1 && trace && trace->before_first_update) trace->before_first_update();
#endif
  StartupBiasRegularization *startup = nullptr;
  if (params.startup_bias_regularization && !startup_regularization.checked) {
    startup_regularization.sigma = params.startup_bias_sigma;
    startup_regularization.min_step = params.startup_bias_min_step;
    startup_regularization.dynamic = initializer->initialized_dynamically();
    startup = &startup_regularization;
  }
  ov_core::FrameTimer msckf(ov_core::FramePerformance::current(), &ov_core::FramePerformance::msckf_total_ms, "msckf_total");
  updaterMSCKF->update(state, featsup_MSCKF, early.size() ? &early : nullptr, startup,
                        timelastupdate == -1 ? 0.0 : params.single_track_step_m);
  if (startup && startup->applied) {
    PRINT_INFO(OV_CONSOLE_TEXT("[MSCKF]: startup accel bias guard: %zu inliers, step %.4f -> %.4f m/s^2\n",
                               "【启动零偏保护】MSCKF 内点 %zu，加速度计零偏修正量 %.4f -> %.4f m/s^2\n"),
               startup->inliers, startup->proposed, startup->used);
  }
  const int early_used = early.consume(featsup_MSCKF);
  if (trace) {
    trace->early_used = early_used;
    trace->early_gate = early.rejected;
    trace->early_gate_peak = early.peak_rejected_ratio;
  }
  if (trace) { trace->route = "视觉分支"; trace->capture(DriftTrace::Msckf, state); }
  msckf.stop();
  propagator->invalidate_cache();
  rT4 = boost::posix_time::microsec_clock::local_time();

  // Perform SLAM delay init and update
  // NOTE: that we provide the option here to do a *sequential* update
  // NOTE: this will be a lot faster but won't be as accurate.
  std::vector<std::shared_ptr<Feature>> feats_slam_UPDATE_TEMP;
  if (trace) trace->slam_input = feats_slam_UPDATE.size();
  while (!feats_slam_UPDATE.empty()) {
    // Get sub vector of the features we will update with
    std::vector<std::shared_ptr<Feature>> featsup_TEMP;
    featsup_TEMP.insert(featsup_TEMP.begin(), feats_slam_UPDATE.begin(),
                        feats_slam_UPDATE.begin() + std::min(state->_options.max_slam_in_update, (int)feats_slam_UPDATE.size()));
    feats_slam_UPDATE.erase(feats_slam_UPDATE.begin(),
                            feats_slam_UPDATE.begin() + std::min(state->_options.max_slam_in_update, (int)feats_slam_UPDATE.size()));
    // Do the update
    ov_core::FrameTimer slam(ov_core::FramePerformance::current(), &ov_core::FramePerformance::slam_update_ms, "slam_update");
    updaterSLAM->update(state, featsup_TEMP);
    feats_slam_UPDATE_TEMP.insert(feats_slam_UPDATE_TEMP.end(), featsup_TEMP.begin(), featsup_TEMP.end());
    propagator->invalidate_cache();
  }
  if (trace && trace->slam_input) trace->capture(DriftTrace::Slam, state);
  feats_slam_UPDATE = feats_slam_UPDATE_TEMP;
  rT5 = boost::posix_time::microsec_clock::local_time();
  ov_core::FrameTimer delay(ov_core::FramePerformance::current(), &ov_core::FramePerformance::delayed_init_ms, "delayed_init");
  const bool trace_delay = trace && !feats_slam_DELAYED.empty();
  // Limit early consumption of live tracks. Count multi-clone inliers separately
  // for diagnosis: a same-clone stereo pair need not constrain motion.
  if (trace || params.rotation_recovery_noise || (filtered_stereo && params.stationary_recovery)) {
    const auto temporal = std::count_if(featsup_MSCKF.begin(), featsup_MSCKF.end(), StereoEarlyUpdate::spans_clones);
    if (trace) trace->temporal_msckf = temporal;
    if (filtered_stereo && params.stationary_recovery) stationary.support = temporal + feats_slam_UPDATE.size();
    if (params.rotation_recovery_noise) {
      const double imu_time = state->_timestamp + state->_calib_dt_CAMtoIMU->value()(0);
      propagator->set_rotation_support(imu_time, filtered_stereo ? temporal + feats_slam_UPDATE.size() : 0);
    }
  }
  need_stereo_support = filtered_stereo && params.stereo_early_update && featsup_MSCKF.size() + feats_slam_UPDATE.size() < 3;
  if (params.slam_recovery_budget_m > 0) {
    const auto support = featsup_MSCKF.size() + feats_slam_UPDATE.size();
    // With stereo motion monitoring, arm the guard only on a confirmed
    // recovery. A brief occlusion alone need not invalidate the next landmark.
    if (!params.stereo_motion_recovery && weak_vision_since >= 0 && message.timestamp - weak_vision_since >= 0.20)
      recovering_vision = true;
    if (support == 0 || (recovering_vision && support < 3)) {
      supported_frames = 0;
      if (weak_vision_since < 0) weak_vision_since = message.timestamp;
    } else {
      weak_vision_since = -1;
      // Keep the guard until weak frames have aged out of the clone window.
      if (recovering_vision && ++supported_frames > state->_options.max_clone_size) recovering_vision = false;
    }
  }
  if (trace) trace->guarded = recovering_vision;
  updaterSLAM->delayed_init(state, feats_slam_DELAYED, recovering_vision ? params.slam_recovery_budget_m : 0);
  if (trace_delay) { trace->new_used = feats_slam_DELAYED.size(); trace->capture(DriftTrace::NewLandmarks, state); }
  if (params.stereo_motion_recovery) {
    const int support = featsup_MSCKF.size() + feats_slam_UPDATE.size() + feats_slam_DELAYED.size();
    Eigen::Vector3d extra = motion_recovery.consider(message.timestamp, motion, velocity_sigma, early.size(), early.rejected, support);
    const bool correct_speed = params.stereo_slow_recovery &&
        motion_recovery.confirm_slow(message.timestamp, slow_motion, velocity_sigma, early.size(), early.rejected, support);
    if (correct_speed)
      extra = std::min(.6, .5 * slow_motion.disagreement.norm()) * slow_motion.disagreement.normalized();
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
      StateHelper::add_velocity_uncertainty(state, extra);
      if (correct_speed) {
        // The image pair measures mean velocity over the last interval.
        // Apply its signed residual only along the disagreement direction.
        // The state and covariance are updated together; do not assume zero speed.
        const Eigen::MatrixXd H = extra.normalized().transpose();
        const Eigen::VectorXd residual = Eigen::VectorXd::Constant(1, -slow_motion.disagreement.norm());
        const Eigen::MatrixXd R = Eigen::MatrixXd::Constant(1, 1, .20 * .20);
        StateHelper::EKFUpdate(state, {state->_imu->v()}, H, residual, R);
        if (trace) trace->slow_sigma = extra.norm();
      } else if (trace) {
        trace->recovery_sigma = extra.norm();
      }
      propagator->invalidate_cache();
    }
  }
  delay.stop();
  ov_core::FrameTimer marg(ov_core::FramePerformance::current(), &ov_core::FramePerformance::marginalization_ms, "marginalization");
  rT6 = boost::posix_time::microsec_clock::local_time();

  //===================================================================================
  // Update our visualization feature set, and clean up the old features
  //===================================================================================

  // Re-triangulate all current tracks in the current frame
  if (message.sensor_ids.at(0) == 0) {

    // Re-triangulate features
    if (export_loop_tracks) retriangulate_active_tracks(message);

    // Clear the MSCKF features only on the base camera
    // Thus we should be able to visualize the other unique camera stream
    // MSCKF features as they will also be appended to the vector
    good_features_MSCKF.clear();
  }

  // Save all the MSCKF features used in the update
  for (auto const &feat : featsup_MSCKF) {
    good_features_MSCKF.push_back(feat->p_FinG);
    feat->to_delete = true;
  }

  //===================================================================================
  // Cleanup, marginalize out what we don't need any more...
  //===================================================================================

  // Remove features that where used for the update from our extractors at the last timestep
  // This allows for measurements to be used in the future if they failed to be used this time
  // Note we need to do this before we feed a new image, as we want all new measurements to NOT be deleted
  trackFEATS->get_feature_database()->cleanup();
  if (trackARUCO != nullptr) {
    trackARUCO->get_feature_database()->cleanup();
  }

  // First do anchor change if we are about to lose an anchor pose
  updaterSLAM->change_anchors(state);

  // Cleanup any features older than the marginalization time
  if ((int)state->_clones_IMU.size() > state->_options.max_clone_size) {
    trackFEATS->get_feature_database()->cleanup_measurements(state->margtimestep());
    if (trackARUCO != nullptr) {
      trackARUCO->get_feature_database()->cleanup_measurements(state->margtimestep());
    }
  }

  // Finally marginalize the oldest clone if needed
  StateHelper::marginalize_old_clone(state);
  marg.stop();
  rT7 = boost::posix_time::microsec_clock::local_time();

  //===================================================================================
  // Debug info, and stats tracking
  //===================================================================================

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
  PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for MSCKF update (%d feats)\n" RESET, time_msckf, (int)featsup_MSCKF.size());
  if (state->_options.max_slam_features > 0) {
    PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for SLAM update (%d feats)\n" RESET, time_slam_update, (int)state->_features_SLAM.size());
    PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for SLAM delayed init (%d feats)\n" RESET, time_slam_delay, (int)feats_slam_DELAYED.size());
  }
  PRINT_DEBUG(BLUE "[TIME]: %.4f seconds for re-tri & marg (%d clones in state)\n" RESET, time_marg, (int)state->_clones_IMU.size());

  std::stringstream ss;
  ss << "[TIME]: " << std::setprecision(4) << time_total << " seconds for total (camera";
  for (const auto &id : message.sensor_ids) {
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
    of_statistics << std::fixed << std::setprecision(15) << timestamp_inI << "," << std::fixed << std::setprecision(5) << time_track << ","
                  << time_prop << "," << time_msckf << ",";
    if (state->_options.max_slam_features > 0) {
      of_statistics << time_slam_update << "," << time_slam_delay << ",";
    }
    of_statistics << time_marg << "," << time_total << std::endl;
    of_statistics.flush();
  }

  if (monitor) finish_stationary_check(message, false);
  if (!pose_valid()) return;

  // Update our distance traveled
  if (timelastupdate != -1 && state->_clones_IMU.find(timelastupdate) != state->_clones_IMU.end()) {
    Eigen::Matrix<double, 3, 1> dx = state->_imu->pos() - state->_clones_IMU.at(timelastupdate)->pos();
    distance += dx.norm();
  }
  if (timelastupdate == -1 && params.rapid_rotation_noise) propagator->enable_rapid_rotation_noise(params.rotation_recovery_noise);
  timelastupdate = message.timestamp;

  // Debug, print our current state
  PRINT_INFO(OV_CONSOLE_TEXT("q_GtoI = %.3f,%.3f,%.3f,%.3f | p_IinG = %.3f,%.3f,%.3f | dist = %.2f (meters)\n",
            "【位姿】姿态四元数（世界系到惯性系，x,y,z,w）= %.3f,%.3f,%.3f,%.3f | 位置（世界系，米）= %.3f,%.3f,%.3f | 累计估计路程=%.2f 米\n"), state->_imu->quat()(0),
             state->_imu->quat()(1), state->_imu->quat()(2), state->_imu->quat()(3), state->_imu->pos()(0), state->_imu->pos()(1),
             state->_imu->pos()(2), distance);
  PRINT_INFO(OV_CONSOLE_TEXT("bg = %.4f,%.4f,%.4f | ba = %.4f,%.4f,%.4f\n",
            "【惯性传感器零偏】陀螺仪（弧度/秒）= %.4f,%.4f,%.4f | 加速度计（米/秒²）= %.4f,%.4f,%.4f\n"), state->_imu->bias_g()(0), state->_imu->bias_g()(1), state->_imu->bias_g()(2),
             state->_imu->bias_a()(0), state->_imu->bias_a()(1), state->_imu->bias_a()(2));

  // Debug for camera imu offset
  if (state->_options.do_calib_camera_timeoffset) {
    PRINT_INFO("camera-imu timeoffset = %.5f\n", state->_calib_dt_CAMtoIMU->value()(0));
  }

  // Debug for camera intrinsics
  if (state->_options.do_calib_camera_intrinsics) {
    for (int i = 0; i < state->_options.num_cameras; i++) {
      std::shared_ptr<Vec> calib = state->_cam_intrinsics.at(i);
      PRINT_INFO("cam%d intrinsics = %.3f,%.3f,%.3f,%.3f | %.3f,%.3f,%.3f,%.3f\n", (int)i, calib->value()(0), calib->value()(1),
                 calib->value()(2), calib->value()(3), calib->value()(4), calib->value()(5), calib->value()(6), calib->value()(7));
    }
  }

  // Debug for camera extrinsics
  if (state->_options.do_calib_camera_pose) {
    for (int i = 0; i < state->_options.num_cameras; i++) {
      std::shared_ptr<PoseJPL> calib = state->_calib_IMUtoCAM.at(i);
      PRINT_INFO("cam%d extrinsics = %.3f,%.3f,%.3f,%.3f | %.3f,%.3f,%.3f\n", (int)i, calib->quat()(0), calib->quat()(1), calib->quat()(2),
                 calib->quat()(3), calib->pos()(0), calib->pos()(1), calib->pos()(2));
    }
  }

  // Debug for imu intrinsics
  if (state->_options.do_calib_imu_intrinsics && state->_options.imu_model == StateOptions::ImuModel::KALIBR) {
    PRINT_INFO("q_GYROtoI = %.3f,%.3f,%.3f,%.3f\n", state->_calib_imu_GYROtoIMU->value()(0), state->_calib_imu_GYROtoIMU->value()(1),
               state->_calib_imu_GYROtoIMU->value()(2), state->_calib_imu_GYROtoIMU->value()(3));
  }
  if (state->_options.do_calib_imu_intrinsics && state->_options.imu_model == StateOptions::ImuModel::RPNG) {
    PRINT_INFO("q_ACCtoI = %.3f,%.3f,%.3f,%.3f\n", state->_calib_imu_ACCtoIMU->value()(0), state->_calib_imu_ACCtoIMU->value()(1),
               state->_calib_imu_ACCtoIMU->value()(2), state->_calib_imu_ACCtoIMU->value()(3));
  }
  if (state->_options.do_calib_imu_intrinsics && state->_options.imu_model == StateOptions::ImuModel::KALIBR) {
    PRINT_INFO("Dw = | %.4f,%.4f,%.4f | %.4f,%.4f | %.4f |\n", state->_calib_imu_dw->value()(0), state->_calib_imu_dw->value()(1),
               state->_calib_imu_dw->value()(2), state->_calib_imu_dw->value()(3), state->_calib_imu_dw->value()(4),
               state->_calib_imu_dw->value()(5));
    PRINT_INFO("Da = | %.4f,%.4f,%.4f | %.4f,%.4f | %.4f |\n", state->_calib_imu_da->value()(0), state->_calib_imu_da->value()(1),
               state->_calib_imu_da->value()(2), state->_calib_imu_da->value()(3), state->_calib_imu_da->value()(4),
               state->_calib_imu_da->value()(5));
  }
  if (state->_options.do_calib_imu_intrinsics && state->_options.imu_model == StateOptions::ImuModel::RPNG) {
    PRINT_INFO("Dw = | %.4f | %.4f,%.4f | %.4f,%.4f,%.4f |\n", state->_calib_imu_dw->value()(0), state->_calib_imu_dw->value()(1),
               state->_calib_imu_dw->value()(2), state->_calib_imu_dw->value()(3), state->_calib_imu_dw->value()(4),
               state->_calib_imu_dw->value()(5));
    PRINT_INFO("Da = | %.4f | %.4f,%.4f | %.4f,%.4f,%.4f |\n", state->_calib_imu_da->value()(0), state->_calib_imu_da->value()(1),
               state->_calib_imu_da->value()(2), state->_calib_imu_da->value()(3), state->_calib_imu_da->value()(4),
               state->_calib_imu_da->value()(5));
  }
  if (state->_options.do_calib_imu_intrinsics && state->_options.do_calib_imu_g_sensitivity) {
    PRINT_INFO("Tg = | %.4f,%.4f,%.4f |  %.4f,%.4f,%.4f | %.4f,%.4f,%.4f |\n", state->_calib_imu_tg->value()(0),
               state->_calib_imu_tg->value()(1), state->_calib_imu_tg->value()(2), state->_calib_imu_tg->value()(3),
               state->_calib_imu_tg->value()(4), state->_calib_imu_tg->value()(5), state->_calib_imu_tg->value()(6),
               state->_calib_imu_tg->value()(7), state->_calib_imu_tg->value()(8));
  }
}
