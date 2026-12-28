#include "StereoExperiment.h"
#include "core/DriftTrace.h"
#include "core/StationaryRecovery.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "track/TrackBase.h"
#include "utils/quat_ops.h"
#include <stdexcept>

using namespace ov_msckf;
using namespace Eigen;
using Monitor = StationaryRecovery;

void stereo_ab::filter(const std::vector<cv::Mat> &, const std::vector<cv::Mat> &, const std::vector<cv::Point2f> &,
                       const std::vector<cv::Point2f> &, std::vector<uchar> &, cv::Size, int, cv::TermCriteria) {
  throw std::logic_error("unexpected image input");
}

static void check(bool ok, const char *why) {
  if (!ok)
    throw std::runtime_error(why);
}

static ov_core::ImuData sample(double t, unsigned dt = 2500) {
  ov_core::ImuData m;
  m.timestamp = t;
  m.wm << .001, -.006, -.001;
  m.am << 0, 0, 9.89;
  m.gyro_dt_us = m.accel_dt_us = dt;
  return m;
}

static void timing(unsigned gap, unsigned after, Monitor::Change expected, bool spike = false) {
  Monitor monitor;
  double t = 10;
  for (int i = 0; i < 128; ++i)
    monitor.feed(sample(t += .002502, 2502));
  for (int i = 0; i < 128; ++i) {
    const unsigned dt = spike && i == 32 ? 2700 : after;
    monitor.feed(sample(t += 1e-6 * (i ? dt : gap), dt));
  }
  check(monitor.begin_frame(t - .0001) == Monitor::None, "read IMU past frame cutoff");
  check(monitor.begin_frame(t) == expected, "wrong period change classification");
  check(monitor.begin_frame(t + .01) == Monitor::None, "period change counted twice");
}

class Tracks : public ov_core::TrackBase {
public:
  Tracks() : TrackBase({}, 50, 0, true, NONE) {}
  void feed_new_camera(const ov_core::CameraData &) override {}
  void fill(int frame, const std::string &mode) {
    ids_last.clear();
    pts_last.clear();
    for (int eye = 0; eye < 2; ++eye) {
      if (eye == 1 && mode == "mono")
        continue;
      for (int j = 0; j < 24; ++j) {
        ids_last[eye].push_back(j + (mode == "new" ? 30 * frame : 0));
        float x = 30 + 100 * (j % 6) - eye * 5 + (mode == "slow" ? frame * .08f : 0);
        float y = 30 + 110 * (j / 6);
        if (mode == "cluster")
          x = y = 30 + j;
        pts_last[eye].emplace_back(x, y, 3);
      }
    }
  }
};

struct Fixture {
  Tracks tracks;
  Monitor monitor;
  StateOptions options;
  std::shared_ptr<State> state = std::make_shared<State>(options);
  ov_core::CameraData frame;
  int tick = 0, camera = 0;
  Fixture() {
    frame.sensor_ids = {0, 1};
    frame.images.assign(2, cv::Mat(480, 640, CV_8U));
    auto imu = state->_imu;
    VectorXd x = VectorXd::Zero(16);
    x.head<4>() = ov_core::rot_2_quat(AngleAxisd(.3, Vector3d::UnitX()).toRotationMatrix());
    x.segment<3>(4) << 1, 2, 3;
    x(7) = .8;
    imu->set_value(x);
    imu->set_fej(x);
    state->_timestamp = 9.99;
    StateHelper::augment_clone(state, Vector3d::Zero());
  }
  bool step(const std::string &mode, bool support = true, bool zupt = false) {
    frame.timestamp = state->_timestamp = 10 + camera / 30.;
    for (; tick * 3 <= camera * 40; ++tick) {
      auto m = sample(10 + tick / 400.);
      if (mode == "gap" && tick % 60 == 0)
        continue;
      if (mode == "vibration")
        m.am(0) += tick % 2 ? .4 : -.4;
      if (mode == "rotation")
        m.wm(2) = .1;
      monitor.feed(m);
    }
    tracks.fill(camera++, mode);
    monitor.begin_frame(frame.timestamp);
    monitor.support = support;
    return monitor.update(state, tracks, frame, zupt, 9.81);
  }
};

static void recovery(bool traced) {
  Fixture f;
  DriftTrace trace;
  DriftTrace::Scope scope(traced ? &trace : nullptr);
  auto imu = f.state->_imu;
  const auto previous = StateHelper::get_full_covariance(f.state);
  const VectorXd mean = imu->value();
  StateHelper::add_bias_uncertainty(f.state, .01, .15);
  MatrixXd diff = StateHelper::get_full_covariance(f.state) - previous;
  diff.diagonal().segment<3>(9).array() -= .01 * .01;
  diff.diagonal().segment<3>(12).array() -= .15 * .15;
  check(diff.isZero(1e-12) && mean == imu->value(), "bias event altered mean, clones or other covariance");
  for (int i = 0; i < 45; ++i) {
    check(!f.step("mono", false) && f.monitor.valid(), "premature blind suspension");
    VectorXd x = imu->value();
    x(4) += 1;
    imu->set_value(x);
  }
  check(!f.step("mono", false) && !f.monitor.valid(), "blind propagation did not suspend");
  check(!f.step("mono") && !f.monitor.valid(), "one inlier incorrectly resumed outputs");
  int resets = 0;
  for (int i = 0; i < 40; ++i) {
    const bool reset = f.step("still");
    if (traced)
      check(trace.pose_valid == f.monitor.valid() && trace.stationary_reset == reset, "trace mismatch");
    resets += reset;
  }
  check(resets == 1 && f.monitor.valid(), "verified rest did not resume exactly once");
  check(imu->pos().isApprox(Vector3d(1, 2, 3)) && imu->vel().isZero(), "lost last supported position or velocity reset");
  check(imu->bias_g().isApprox(sample(0).wm) && (imu->Rot().col(2) * 9.81 + imu->bias_a()).isApprox(sample(0).am), "bad gravity or bias");
  check(imu->value() == imu->fej() && f.state->_clones_IMU.empty() && f.state->max_covariance_size() == 15, "stale state after recovery");
  check(StateHelper::get_full_covariance(f.state).llt().info() == Success, "non-positive recovery covariance");
}

int main() {
  timing(3780, 2500, Monitor::Timing);
  timing(5000, 2500, Monitor::None);
  timing(2500, 2500, Monitor::None);
  timing(3780, 2502, Monitor::None);
  timing(3780, 2502, Monitor::None, true);
  Monitor m;
  m.feed(sample(1));
  auto next = sample(1.0025);
  ++next.accel_cal;
  m.feed(next);
  check(m.begin_frame(1) == Monitor::None && m.begin_frame(1.003) == Monitor::Calibration, "calibration count change");
  next.timestamp += .0025;
  m.feed(next);
  check(m.begin_frame(1.006) == Monitor::None, "duplicate calibration event");
  for (const auto &mode : {"mono", "new", "cluster", "slow", "vibration", "gap", "rotation"}) {
    Fixture f;
    for (int i = 0; i < 65; ++i)
      check(!f.step(mode) && f.monitor.valid(), mode);
  }
  Fixture stationary;
  for (int i = 0; i < 24; ++i)
    check(!stationary.step("still"), "too early reset");
  check(!stationary.monitor.valid(), "velocity inconsistent with static evidence");
  Fixture zupt;
  for (int i = 0; i < 55; ++i)
    check(!zupt.step("mono", false, true) && zupt.monitor.valid(), "ignored ZUPT");
  recovery(false);
  recovery(true);
}
