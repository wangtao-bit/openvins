#include "StationaryRecovery.h"
#include "DriftTrace.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "track/TrackBase.h"
#include "types/Landmark.h"
#include "utils/quat_ops.h"
#include <algorithm>
#include <cmath>
#include <numeric>

using namespace ov_msckf;
using namespace ov_core;

void StationaryRecovery::feed(const ImuData &m) {
  std::lock_guard<std::mutex> lock(mutex);
  pending.push_back(m);
  while (pending.size() > 800)
    pending.pop_front();
}

// SensorCombined carries no device IDs. Require a fractional-period discontinuity
// AND a persistent change in the integrated period on both sensors. A missing
// packet, jitter alone or a single unusual integration interval is insufficient.
StationaryRecovery::Change StationaryRecovery::classify(const ImuData &m) {
  constexpr size_t count = 128;
  const double elapsed = (m.timestamp - previous_time) * 1e6;
  const bool have_previous = previous_time >= 0;
  const bool calibration = have_previous && (gyro_cal != m.gyro_cal || accel_cal != m.accel_cal);
  previous_time = m.timestamp;
  gyro_cal = m.gyro_cal;
  accel_cal = m.accel_cal;
  if (!m.gyro_dt_us || !m.accel_dt_us) {
    previous_time = -1;
    periods.clear();
    before_us = 0;
    return None;
  }
  if (calibration || m.gyro_dt_us != m.accel_dt_us || m.gyro_dt_us < 2200 || m.gyro_dt_us > 2800) {
    periods.clear();
    before_us = 0;
    return calibration ? Calibration : None;
  }
  // Both halves must agree. Even a single long integration can move the
  // 128-sample average by more than the difference between these clocks.
  auto stable_period = [&] {
    const auto mid = periods.begin() + count / 2;
    const double a = std::accumulate(periods.begin(), mid, 0.0) / (count / 2);
    const double b = std::accumulate(mid, periods.end(), 0.0) / (count / 2);
    return std::abs(a - b) < .6 ? (a + b) / 2 : 0.;
  };
  if (have_previous && std::abs(elapsed - m.gyro_dt_us) > 50) {
    const double ratio = elapsed / m.gyro_dt_us;
    before_us = periods.size() == count && ratio > 1.2 && ratio < 1.8 ? stable_period() : 0;
    periods.clear();
  }
  periods.push_back(m.gyro_dt_us);
  if (periods.size() > count)
    periods.pop_front();
  if (before_us && periods.size() == count) {
    const double after_us = stable_period();
    const double difference = std::abs(after_us - before_us);
    before_us = 0;
    if (after_us && difference >= 1.2)
      return Timing;
  }
  return None;
}

StationaryRecovery::Change StationaryRecovery::begin_frame(double imu_end) {
  support = 0;
  end = imu_end;
  Change change = None;
  std::lock_guard<std::mutex> lock(mutex);
  while (!pending.empty() && pending.front().timestamp <= end) {
    const auto &m = pending.front();
    const Change event = classify(m);
    if (event != None || (!window.empty() && (m.timestamp <= window.back().timestamp || m.timestamp - window.back().timestamp > .004))) {
      window.clear();
      anchor_time = -1;
    }
    change = std::max(change, event);
    window.push_back(m);
    pending.pop_front();
  }
  while (!window.empty() && window.front().timestamp < end - 1.2)
    window.pop_front();
  if (change != None)
    changed = true;
  if (auto *trace = DriftTrace::current())
    trace->imu_change = change;
  return change;
}

bool StationaryRecovery::quiet(double gravity) {
  if (window.size() < 90 || end - window.back().timestamp > .004 || end - window.front().timestamp < .24)
    return false;
  mean_w.setZero();
  mean_a.setZero();
  double w2 = 0, a2 = 0;
  size_t n = 0;
  const double span = anchor_time < 0 ? .25 : std::min(1.1, std::max(.25, previous_frame - anchor_time + .04));
  for (auto it = window.rbegin(); it != window.rend() && it->timestamp >= end - span; ++it) {
    mean_w += it->wm;
    mean_a += it->am;
    w2 += it->wm.squaredNorm();
    a2 += it->am.squaredNorm();
    ++n;
  }
  if (n < 90)
    return false;
  mean_w /= n;
  mean_a /= n;
  return mean_w.norm() < .025 && std::abs(mean_a.norm() - gravity) < .35 && w2 / n - mean_w.squaredNorm() < .012 * .012 &&
         a2 / n - mean_a.squaredNorm() < .15 * .15;
}

// Measure displacement from one fixed frame, not just adjacent-frame flow.
// New tracks and same-frame stereo matches provide no evidence of rest.
static bool stationary_tracks(const std::unordered_map<size_t, cv::Point2f> &anchor, const std::unordered_map<size_t, cv::Point2f> &now,
                              cv::Size size) {
  if (size.empty())
    return false;
  std::array<bool, 12> occupied{};
  size_t total = 0, small = 0, close = 0;
  for (const auto &point : now) {
    const auto ref = anchor.find(point.first);
    if (ref == anchor.end())
      continue;
    const auto &p = point.second;
    if (!(p.x >= 0 && p.y >= 0 && p.x < size.width && p.y < size.height))
      continue;
    ++total;
    const auto dp = p - ref->second;
    if (dp.dot(dp) > 1.2f * 1.2f)
      continue;
    ++close;
    small += dp.dot(dp) <= .55f * .55f;
    occupied[4 * int(3 * p.y / size.height) + int(4 * p.x / size.width)] = true;
  }
  return close >= 16 && small * 2 >= total && close * 5 >= total * 4 && std::count(occupied.begin(), occupied.end(), true) >= 5;
}

bool StationaryRecovery::observe(double stamp, TrackBase &tracker, const CameraData &frame, double gravity) {
  still = 0;
  if (stamp <= previous_frame || stamp - previous_frame > .075)
    anchor_time = -1;
  previous_frame = stamp;
  if (!quiet(gravity)) {
    anchor_time = -1;
    return false;
  }
  const auto ids = tracker.get_last_ids();
  const auto obs = tracker.get_last_obs();
  Points points;
  for (size_t i = 0; i < 2; ++i) {
    const auto id = frame.sensor_ids[i];
    if (!ids.count(id) || !obs.count(id) || ids.at(id).size() != obs.at(id).size())
      continue;
    for (size_t j = 0; j < ids.at(id).size(); ++j)
      points[i].emplace(ids.at(id)[j], obs.at(id)[j].pt);
  }
  if (points[0].size() < 16 || points[1].size() < 16) {
    anchor_time = -1;
    return false;
  }
  if (anchor_time < 0 || !stationary_tracks(anchor[0], points[0], frame.images[0].size()) ||
      !stationary_tracks(anchor[1], points[1], frame.images[1].size())) {
    anchor = std::move(points);
    anchor_time = stamp;
    return false;
  }
  still = stamp - anchor_time;
  return still >= .8;
}

void StationaryRecovery::check_support(double stamp, bool zupt, double speed) {
  if (last_support < 0 || zupt || support > 0)
    last_support = stamp;
  unsupported = stamp - last_support;
  // Leave room for the clone window and brief high-rate turns. Never resume
  // from a single accepted landmark after extended blind propagation.
  if (unsupported >= 1.5 || (still >= .35 && speed > .25))
    suspended = true;
}

bool StationaryRecovery::update(const std::shared_ptr<State> &state, TrackBase &tracker, const CameraData &frame, bool zupt,
                                double gravity) {
  const double stamp = frame.timestamp;
  auto imu = state->_imu;
  const double speed = imu->vel().norm();
  const bool rest = observe(stamp, tracker, frame, gravity);
  // Avoid saving the result of an extended blind propagation as a new origin.
  if (!imu->value().allFinite())
    suspended = true;
  if (!suspended && (!have_position || (still == 0 && (zupt || support > 0)))) {
    anchor_position = imu->pos();
    have_position = true;
  }
  check_support(stamp, zupt, speed);
  bool reset = false;
  if (rest && have_position && stamp - last_reset > 2 && state->_timestamp == stamp && imu->value().allFinite()) {
    const double gyro_error = (mean_w - imu->bias_g()).norm();
    const double accel_error = (mean_a - imu->bias_a() - gravity * imu->Rot().col(2)).norm();
    // Once a verified quiet window agrees with the running filter, later
    // discrepancies must be evaluated on their own evidence.
    if (!suspended && gyro_error <= .002 && accel_error <= .08 && speed <= .04)
      changed = false;
    if (suspended || (changed && (gyro_error > .002 || accel_error > .08 || speed > .04)) || (gyro_error > .005 && speed > .05)) {
      // Local restart at verified rest. Keep the last position before suspension
      // and apply the shortest tilt correction. Rest cannot observe global yaw,
      // absolute position or independent accelerometer biases on all three axes.
      Eigen::VectorXd x = imu->value();
      const Eigen::Vector3d prior = changed ? Eigen::Vector3d::Zero().eval() : imu->bias_a();
      const Eigen::Vector3d corrected = mean_a - prior;
      const Eigen::Vector3d up = (std::abs(corrected.norm() - gravity) < 1.0 ? corrected : mean_a).normalized();
      const auto tilt = Eigen::Quaterniond::FromTwoVectors(imu->Rot().col(2), up);
      x.head<4>() = rot_2_quat(tilt.toRotationMatrix() * imu->Rot());
      x.segment<3>(4) = anchor_position;
      x.segment<3>(7).setZero();
      x.segment<3>(10) = mean_w;
      x.segment<3>(13) = mean_a - gravity * up;
      for (const auto &entry : state->_features_SLAM)
        StateHelper::marginalize(state, entry.second);
      state->_features_SLAM.clear();
      for (const auto &entry : state->_clones_IMU)
        StateHelper::marginalize(state, entry.second);
      state->_clones_IMU.clear();
      Eigen::MatrixXd cov = StateHelper::get_marginal_covariance(state, {imu});
      // Retain uncertainty in unobservable position and heading, discarding
      // stale correlations with the old tilt, velocity and sensor biases.
      const Eigen::Vector3d old_up = imu->Rot().col(2);
      const double yaw_var = old_up.dot(cov.topLeftCorner<3, 3>() * old_up);
      const Eigen::Matrix3d position_cov = cov.block<3, 3>(3, 3);
      cov.setZero();
      cov.topLeftCorner<3, 3>() = .02 * .02 * Eigen::Matrix3d::Identity() + yaw_var * up * up.transpose();
      cov.block<3, 3>(3, 3) = position_cov;
      cov.diagonal().segment<3>(3).array() += .05 * .05;
      cov.diagonal().segment<3>(6).setConstant(.01 * .01);
      cov.diagonal().segment<3>(9).setConstant(.002 * .002);
      cov.diagonal().segment<3>(12).setConstant(.08 * .08);
      imu->set_value(x);
      imu->set_fej(x);
      StateHelper::set_initial_covariance(state, cov, {imu});
      reset = true;
      suspended = changed = false;
      last_support = last_reset = stamp;
      anchor_time = -1;
    }
  }
  if (auto *trace = DriftTrace::current()) {
    trace->pose_valid = valid();
    trace->unsupported_s = unsupported;
    trace->still_s = still;
    trace->stationary_reset = reset;
  }
  return reset;
}
