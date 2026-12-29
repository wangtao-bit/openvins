// SPDX-License-Identifier: GPL-3.0-or-later
#include "core/StereoLocalPose.h"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

using namespace cv;
using ov_msckf::StereoLocalPose;

static void check(bool condition, const char *why) {
  if (!condition)
    throw std::runtime_error(why);
}

namespace ov_msckf {
struct TravelTest {
  static void run() {
    StereoTravelPose estimator;
    StereoTravelPose::Sample sample{Matx33d::eye(), Vec3d(3, 0, 0), Vec3d()};
    StereoLocalPose::Output base;
    base.stamp = 1.;
    const auto I = Matx33d::eye();
    auto step = [&](double dx, int n, const Matx33d *gyro, double dt = .03) {
      base.stamp += dt;
      base.position += Vec3d(.09, 0., .02);
      const auto previous = estimator.output().position;
      estimator.integrate(base, sample, gyro, {Vec3d(dx, 0, .01), n});
      check(estimator.output().position[2] == base.position[2], "changed gravity-axis position");
      return estimator.output().position - previous;
    };
    estimator.integrate(base, sample, nullptr, {});
    for (int k = 0; k < 4; ++k)
      step(0, 0, &I);
    check(std::abs(step(-.04, 30, &I)[0] - .09) < 1.e-9, "accepted isolated gross inconsistency");
    check(std::abs(step(.06, 24, &I)[0] - .06) < 1.e-9, "missed stereo step");
    check(std::abs(step(.05, 11, &I)[0] - .09) < 1.e-9, "single sample started bridge");
    step(.06, 24, &I);
    step(.06, 24, &I);
    const double coast = step(0, 0, &I)[0];
    check(coast > .06 && coast < .09, "missing decay on short measurement gap");
    for (int k = 0; k < 20; ++k)
      step(0, 0, &I);
    check(estimator.output().source == StereoTravelPose::Output::Base, "unbounded extrapolation");
    step(.06, 24, &I);
    step(.06, 24, &I);
    base.matched = true;
    check(std::abs(step(.04, 24, &I)[0] - .09) < 1.e-9, "overrode a braking constraint");
    base.matched = false;
    check(std::abs(step(.04, 24, nullptr)[0] - .09) < 1.e-9, "used missing gyro");
    check(std::abs(step(.04, 24, &I, .07)[0] - .09) < 1.e-9, "crossed long gap");
    for (int k = 0; k < 4; ++k)
      step(0, 0, &I);
    Matx33d spin;
    Rodrigues(Vec3d(0, 0, .02), spin);
    step(0, 0, &spin);
    check(std::abs(estimator.output().yaw - .02) < 1.e-7, "yaw sign");
    auto turned = step(0, 0, &I);
    check(turned[1] > 0 && std::abs(turned[0] - .09 * std::cos(.02)) < 1.e-7, "wrong horizontal rotation");
    for (int k = 0; k < 50; ++k)
      step(0, 0, &spin);
    check(std::abs(estimator.output().yaw - .26) < 1.e-7, "yaw bound");
    estimator.reset();
    check(estimator.output().stamp < 0 && estimator.output().yaw == 0, "travel reset");
  }
};
} // namespace ov_msckf

int main() {
  ov_msckf::TravelTest::run();
  setNumThreads(1);
  StereoLocalPose::Rig rig;
  rig.K[0] = rig.K[1] = Matx33d(240, 0, 160, 0, 240, 120, 0, 0, 1);
  rig.D[0] = rig.D[1] = Vec4d();
  rig.R_ci = rig.R_rl = Matx33d::eye();
  rig.t_ci = Vec3d();
  rig.t_rl = Vec3d(-.08, 0, 0);
  Mat left(240, 320, CV_8UC1), right;
  RNG(37).fill(left, RNG::UNIFORM, 0, 255);
  GaussianBlur(left, left, Size(3, 3), .9);
  // Three metres away, 6.4 pixels of stereo disparity, one pixel of
  // temporal displacement corresponds to 1.25 cm of physical translation.
  auto translate = [](const Mat &a, double dx) {
    Mat result;
    warpAffine(a, result, Matx23d(1, 0, dx, 0, 1, 0), a.size(), INTER_LINEAR, BORDER_REFLECT_101);
    return result;
  };
  right = translate(left, -6.4);
  StereoLocalPose tracker;
  auto feed = [&](double stamp, double x, double speed, const Mat &l, const Mat &r) {
    return tracker.update(rig, stamp, Matx33d::eye(), Vec3d(x, 0, 0), speed, l, r);
  };
  auto a = feed(1., 0., .1, left, right);
  check(!a.matched && a.stamp == 1., "uninitialized anchor");
  a = feed(1.03, .01, .1, left, right);
  check(!a.matched && a.position[0] == .01, "must not change ordinary motion");
  a = feed(1.06, .1, 4., left, right);
  check(!a.matched, "steady speed armed tracking");
  a = feed(1.09, .15, 1., left, right);
  check(!a.matched, "first braking frame must establish anchor");
  a = feed(1.12, .24, .2, left, right);
  check(a.matched && a.inliers >= 16 && norm(a.position - Vec3d(.15, 0, 0)) < .003, "stationary scene drift");
  a = feed(1.15, .33, .2, translate(left, -1.), translate(right, -1.));
  check(a.matched && norm(a.position - Vec3d(.1625, 0, 0)) < .004, "real motion was lost");
  const Vec3d expected = a.position;
  a = feed(1.18, .35, .2, left, Mat::zeros(left.size(), left.type()));
  check(!a.matched && norm(a.position - expected - Vec3d(.02, 0, 0)) < 1e-8, "right blackout or offset discontinuity");
  a = feed(1.21, .36, .2, left, right);
  check(!a.matched, "accepted a black reference");
  a = feed(1.33, .4, .2, left, right);
  check(!a.matched && a.anchor_age == 0, "gap kept stale anchor");
  a = feed(1.36, .43, .2, left, right);
  check(!a.matched, "gap kept peak speed");
  tracker.reset();
  check(tracker.output().stamp < 0, "reset retained output");
  a = feed(1.4, .8, 5., left, right);
  check(!a.matched && a.position[0] == .8, "reset retained correction");
  a = feed(1.2, .9, .1, left, right);
  check(!a.matched && a.position[0] == .9, "backward time");
  a = feed(1.23, 1., .1, left, right);
  check(!a.matched, "reordered input kept old speed");
  check(feed(NAN, .5, .2, left, right).stamp < 0, "invalid time");
  // Weak contrast, a forward optical expansion and a simultaneous
  // camera rotation. The injected lateral velocity is spurious.
  ov_msckf::StereoTravelPose fast;
  using Travel = ov_msckf::StereoTravelPose;
  const Matx33d I = Matx33d::eye();
  Mat dim;
  left.convertTo(dim, CV_8U, .28, 5.);
  Matx33d turn;
  Rodrigues(Vec3d(.01, -.025, .02), turn);
  Mat zoom;
  const Matx33d plane(1., 0., 0., 0., 1., 0., 0., 0., .92);
  warpPerspective(dim, zoom, rig.K[0] * turn.t() * plane * rig.K[0].inv(), dim.size());
  Travel::Sample sample{I, Vec3d(2., 0., 14.), Vec3d(), true};
  StereoLocalPose::Output base;
  base.stamp = 2.;
  auto step = [&](const Mat &image, const Matx33d *gyro, double dt = .03) {
    base.stamp += dt;
    base.position += sample.velocity * dt;
    return fast.update(rig, base, sample, gyro, image, right);
  };
  for (int j = 0; j < 6; ++j)
    step(dim, &I);
  sample.R_wi = turn;
  auto result = step(zoom, &turn);
  check(result.source == Travel::Output::Bearing && result.flow_inliers >= 12 && result.flow_cells >= 4, "lost gyro-compensated expansion");
  check(std::abs(base.position[0] - result.position[0] - .06) < .012 && result.position[2] == base.position[2],
        "wrong lateral correction or height");
  check(step(dim, nullptr).source == Travel::Output::Base && step(zoom, &turn).flow_tracks == 0, "stale bearing after gyro gap");
  fast.reset();
  sample.R_wi = I;
  for (int j = 0; j < 6; ++j)
    step(dim, &I);
  Mat rotated;
  warpPerspective(dim, rotated, rig.K[0] * turn.t() * rig.K[0].inv(), dim.size());
  sample.R_wi = turn;
  check(step(rotated, &turn).source == Travel::Output::Base, "pure rotation yielded a translation");
  Mat dark = Mat::zeros(dim.size(), dim.type());
  check(step(dark, &I).source == Travel::Output::Base && step(dark, &I).flow_tracks == 0, "blackout produced evidence");
  fast.reset();
  sample.R_wi = I;
  sample.velocity = Vec3d();
  sample.bias = Vec3d(.04, 0, 0);
  check(std::abs(step(dark, &I).heading_bias[0] - .006) < 1.e-9, "startup bias bound");
  sample.bias = Vec3d(.002, 0, 0);
  for (int j = 0; j < 8; ++j)
    check(!step(dark, &I).updating_bias, "premature quiet update");
  check(!step(dark, &turn).updating_bias, "turn admitted as quiet");
  for (int j = 0; j < 8; ++j)
    check(!step(dark, &I).updating_bias, "quiet timer crossed a turn");
  for (int j = 0; j < 300; ++j)
    result = step(dark, &I);
  check(result.updating_bias && std::abs(result.heading_bias[0] - .002) < .00025, "quiet bias did not converge");
  sample.velocity = {3, 0, 0};
  sample.bias = {.02, 0, 0};
  const auto held = result.heading_bias;
  for (int j = 0; j < 20; ++j)
    result = step(dark, &I);
  check(!result.updating_bias && result.heading_bias == held, "motion contaminated bias");
  fast.reset();
  check(fast.output().heading_bias == Vec3d(), "bias survived reset");
}
