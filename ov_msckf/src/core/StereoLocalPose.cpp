// SPDX-License-Identifier: GPL-3.0-or-later
#include "StereoLocalPose.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ov_msckf {
namespace {
using namespace cv;
using Rig = StereoLocalPose::Rig;
using Pixels = std::vector<Point2f>;
using Points = std::vector<Point3d>;
using Pyramid = std::vector<Mat>;
constexpr int anchor_minimum = 16;
const Size patch(17, 17);

std::vector<uchar> follow(const Pyramid &a, const Pyramid &b, const Pixels &x, Pixels &y, int levels) {
  auto back = x;
  std::vector<uchar> ok, rev;
  std::vector<float> err;
  const TermCriteria criteria(TermCriteria::COUNT | TermCriteria::EPS, 18, .02);
  calcOpticalFlowPyrLK(a, b, x, y, ok, err, patch, levels, criteria, OPTFLOW_USE_INITIAL_FLOW);
  calcOpticalFlowPyrLK(b, a, y, back, rev, noArray(), patch, levels, criteria, OPTFLOW_USE_INITIAL_FLOW);
  for (size_t i = 0; i < x.size(); ++i) {
    const Point2f p = y[i];
    ok[i] =
        ok[i] && rev[i] && err[i] < 24 && norm(back[i] - x[i]) < .65 && p.x >= 8 && p.y >= 8 && p.x < b[0].cols - 8 && p.y < b[0].rows - 8;
  }
  return ok;
}

// Gyro maps the current camera into the previous camera. For each
// correspondence the normal of the two bearing rays is perpendicular
// to the translation. No stereo depths or motion scale are inferred.
struct Flow {
  Vec3d direction{};
  int tracked = 0, inliers = 0, cells = 0;
  double spread = 0, median = 0, angle = 0;
};
Flow bearingFlow(const Rig &rig, const Mat &prev, const Mat &image, const Matx33d &gyro, Vec3d expected) {
  Flow result;
  Pixels pixels;
  goodFeaturesToTrack(prev, pixels, 240, .002, 10, noArray(), 5);
  if (pixels.size() < 12)
    return result;
  Pixels rays, initial;
  undistortPoints(pixels, rays, rig.K[0], rig.D[0]);
  Points seed;
  for (auto x : rays)
    seed.push_back(Point3d(gyro.t() * Vec3d(x.x, x.y, 1.)));
  std::vector<Point2d> projected;
  projectPoints(seed, Vec3d(), Vec3d(), rig.K[0], rig.D[0], projected);
  initial.assign(projected.begin(), projected.end());
  Pyramid l, r;
  buildOpticalFlowPyramid(prev, l, patch, 3, false, BORDER_REFLECT_101, BORDER_CONSTANT, false);
  buildOpticalFlowPyramid(image, r, patch, 3, false, BORDER_REFLECT_101, BORDER_CONSTANT, false);
  const auto ok = follow(l, r, pixels, initial, 3);
  Pixels end;
  undistortPoints(initial, end, rig.K[0], rig.D[0]);
  struct Line {
    Vec3d a, n;
    int cell;
  };
  std::vector<Line> lines;
  for (size_t i = 0; i < pixels.size(); ++i) {
    if (!ok[i])
      continue;
    ++result.tracked;
    Vec3d a = normalize(Vec3d(rays[i].x, rays[i].y, 1.));
    Vec3d b = normalize(gyro * Vec3d(end[i].x, end[i].y, 1.));
    Vec3d n = a.cross(b);
    if (!(norm(n) >= .012 && norm(n) <= .42 && a.dot(b) > 0))
      continue;
    lines.push_back({a, n, 4 * int(3 * pixels[i].y / prev.rows) + int(4 * pixels[i].x / prev.cols)});
  }
  if (lines.size() < 12)
    return result;
  expected = normalize(expected);
  Vec3d dir = expected;
  auto err = [](const Line &f, const Vec3d &d) { return std::abs(f.n.dot(d)) / std::max(.12, norm(f.a.cross(d))); };
  // Iteratively downweight inconsistent epipolar planes. Use the
  // predicted motion for initialization and sign, never as a match.
  for (double width : {.022, .012, .007, .005}) {
    Matx33d H = Matx33d::zeros();
    for (auto &f : lines) {
      const double e = err(f, dir) / width;
      const double s = std::max(.12, norm(f.a.cross(dir)));
      const Vec3d v = f.n / (s * (1 + e * e));
      H += v * v.t();
    }
    Vec3d eval;
    Matx33d V;
    if (!eigen(H, eval, V) || !(eval[1] > 1.e-6))
      return result;
    result.spread = eval[1] / eval[0];
    dir = Vec3d(V(2, 0), V(2, 1), V(2, 2));
    if (dir.dot(expected) < 0)
      dir = -dir;
  }
  // A point in front of both cameras must flow away from the
  // translation direction after removing camera rotation.
  std::vector<double> residuals;
  std::array<bool, 12> grid{};
  for (auto &f : lines) {
    const double e = err(f, dir);
    if (!(e <= .008 && f.n.dot(dir.cross(f.a)) > 0))
      continue;
    residuals.push_back(e);
    grid[f.cell] = true;
  }
  result.inliers = residuals.size();
  result.cells = std::count(grid.begin(), grid.end(), true);
  result.direction = dir;
  result.angle = norm(dir - expected);
  if (!residuals.empty()) {
    std::sort(residuals.begin(), residuals.end());
    result.median = residuals[residuals.size() / 2];
  }
  return result;
}

Vec3d limited(const Vec3d &v, double max_norm) {
  const double n = norm(v);
  return n > max_norm ? v * (max_norm / n) : v;
}

// Stereo rays are not assumed to be parallel or rectified. Solve for the
// closest point and reject weak parallax and poor two-eye reprojection.
Points depths(const Rig &rig, const Pyramid &a, const Pyramid &b, const Pixels &x, bool adjacent) {
  Pixels u, v, y;
  undistortPoints(x, u, rig.K[0], rig.D[0]);
  std::vector<Point3f> seeds;
  for (auto p : u)
    seeds.emplace_back(3 * p.x, 3 * p.y, 3);
  projectPoints(seeds, rig.R_rl, rig.t_rl, rig.K[1], rig.D[1], y);
  auto ok = follow(a, b, x, y, adjacent ? 3 : 2);
  undistortPoints(y, v, rig.K[1], rig.D[1]);
  Points out(x.size());
  for (size_t k = 0; k < x.size(); ++k) {
    if (!ok[k])
      continue;
    const Vec3d ray(u[k].x, u[k].y, 1.), r(v[k].x, v[k].y, 1.);
    const Vec3d l = rig.R_rl * ray, n = l.cross(r);
    const double den = n.dot(n);
    if (!(den > 1e-8))
      continue;
    const double z = r.cross(rig.t_rl).dot(n) / den;
    const Vec3d p = z * l + rig.t_rl;
    if (!(z > 1.5 && z < 14 && p[2] > .1))
      continue;
    const double dx = (p[0] / p[2] - r[0]) * rig.K[1](0, 0), dy = (p[1] / p[2] - r[1]) * rig.K[1](1, 1);
    if (dx * dx + dy * dy < .75 * .75)
      out[k] = Point3d(ray * z);
  }
  return out;
}

struct Fit {
  Matx33d R;
  Vec3d t;
  std::vector<Point2d> projected;
};
bool solve(const Rig &rig, const Points &x, const Pixels &y, Fit &result, int minimum) {
  Vec3d r;
  std::vector<int> ids;
  if (!solvePnPRansac(x, y, rig.K[0], rig.D[0], r, result.t, false, 80, 1.5, .999, ids, SOLVEPNP_EPNP) || ids.size() < minimum ||
      ids.size() * 5 < x.size() * 3)
    return false;
  Points pts;
  std::vector<Point2d> obs;
  for (int i : ids) {
    pts.push_back(x[i]);
    obs.push_back(y[i]);
  }
  solvePnPRefineLM(pts, obs, rig.K[0], rig.D[0], r, result.t);
  Rodrigues(r, result.R);
  projectPoints(x, r, result.t, rig.K[0], rig.D[0], result.projected);
  return checkRange(result.R) && checkRange(result.t);
}

bool near_identity(const Matx33d &a, double angle) { return trace(a) >= 1. + 2. * std::cos(angle); }
} // namespace
using namespace cv;

void StereoLocalPose::reset() {
  current = {};
  anchor = {};
  shift = {};
  speed_envelope = 0;
  active_until = -1;
  recent_left.clear();
  recent_right.clear();
}

void StereoLocalPose::start(const Output &origin, const Rig &rig, const Matx33d &R_wi, const Pyramid &left, const Pyramid &right) {
  anchor = {};
  const int minimum = adjacent ? 12 : anchor_minimum;
  Pixels corners;
  goodFeaturesToTrack(left[0], corners, adjacent ? 280 : 240, .005, 11, noArray(), 5);
  if (corners.size() < minimum)
    return;
  const auto cloud = depths(rig, left, right, corners, adjacent);
  for (size_t i = 0; i < corners.size(); ++i) {
    if (cloud[i].z <= 0)
      continue;
    anchor.points.push_back(cloud[i]);
    anchor.pixels.push_back(corners[i]);
  }
  if (anchor.points.size() < minimum)
    return;
  anchor.stamp = origin.stamp;
  anchor.position = origin.position;
  anchor.R_wi = R_wi;
  anchor.pyramid = left;
}

bool StereoLocalPose::measure(const Rig &rig, const Matx33d &R_wi, const Pyramid &left, const Pyramid &right, Vec3d &position,
                              Matx33d *relative) {
  const int minimum = adjacent ? 12 : anchor_minimum;
  if (anchor.pyramid.empty() || anchor.pyramid[0].size() != left[0].size())
    return false;
  // For adjacent travel, search without seeding from filter motion.
  // Check the resulting visual rotation against the gyro independently.
  const Matx33d prior = adjacent ? Matx33d::eye() : rig.R_ci * R_wi.t() * anchor.R_wi * rig.R_ci.t();
  if (!near_identity(prior, .28))
    return false;
  std::vector<Point2d> initial;
  projectPoints(anchor.points, prior, Vec3d(), rig.K[0], rig.D[0], initial);
  Pixels tracked(initial.begin(), initial.end());
  auto ok = follow(anchor.pyramid, left, anchor.pixels, tracked, adjacent ? 3 : 2);
  Pixels xy;
  std::vector<int> indices;
  for (size_t i = 0; i < ok.size(); ++i) {
    if (ok[i]) {
      xy.push_back(tracked[i]);
      indices.push_back(int(i));
    }
  }
  if (xy.size() < minimum)
    return false;
  const auto cloud = depths(rig, left, right, xy, adjacent);
  Points A, B;
  Pixels a, b;
  for (size_t k = 0; k < xy.size(); ++k) {
    if (cloud[k].z <= 0)
      continue;
    A.push_back(anchor.points[indices[k]]);
    a.push_back(anchor.pixels[indices[k]]);
    B.push_back(cloud[k]);
    b.push_back(xy[k]);
  }
  Fit f, g;
  if (A.size() < minimum || !solve(rig, A, b, f, minimum) || !solve(rig, B, a, g, minimum) ||
      !near_identity(g.R * f.R, adjacent ? .012 : .009) || (!adjacent && !near_identity(f.R * prior.t(), .025)) ||
      norm(g.R * f.t + g.t) > (adjacent ? .065 : .035))
    return false;
  std::array<bool, 12> cells{};
  std::vector<double> errors;
  for (size_t i = 0; i < A.size(); ++i) {
    double err = std::max(norm(f.projected[i] - Point2d(b[i])), norm(g.projected[i] - Point2d(a[i])));
    if (!(err < 1.6))
      continue;
    cells[4 * int(b[i].y * 3 / left[0].rows) + int(b[i].x * 4 / left[0].cols)] = true;
    errors.push_back(err);
  }
  if (errors.size() < minimum || errors.size() * 5 < A.size() * 3 || std::count(cells.begin(), cells.end(), true) < 5)
    return false;
  auto mid = errors.begin() + errors.size() / 2;
  std::nth_element(errors.begin(), mid, errors.end());
  if (!(*mid < .8))
    return false;
  // Convert both camera motions to the IMU origin before averaging.
  const Vec3d delta = .5 * (f.R.t() * (rig.t_ci - f.t) + g.R * rig.t_ci + g.t) - rig.t_ci;
  position = anchor.position + anchor.R_wi * rig.R_ci.t() * delta;
  if (relative)
    *relative = rig.R_ci.t() * f.R.t() * rig.R_ci;
  current.inliers = int(errors.size());
  return checkRange(position);
}

const StereoLocalPose::Output &StereoLocalPose::update(const Rig &rig, double stamp, const Matx33d &R_wi, const Vec3d &p, double speed,
                                                       const Mat &left, const Mat &right) {
  const auto begin = getTickCount();
  if (!(stamp >= 0) || !std::isfinite(stamp) || !checkRange(p) || !checkRange(R_wi)) {
    reset();
    return current;
  }
  if (stamp <= current.stamp)
    reset();
  const double dt = stamp - current.stamp;
  if (!(dt > 0 && dt <= .075) || !std::isfinite(speed)) {
    speed_envelope = 0;
    active_until = -1;
    anchor = {};
    recent_left.clear();
    recent_right.clear();
  }
  const auto previous = current;
  current = {stamp, p + shift};
  // A second stereo pass is only warranted after substantial deceleration.
  // Decay the peak by 1 m/s each second. Use sensor time, not arrival time.
  // The envelope arms the search; a small *measured* step is still required.
  speed_envelope = std::isfinite(speed) ? std::max(speed, speed_envelope - dt) : 0.;
  if (speed_envelope >= 2. && speed_envelope - speed >= 1.)
    active_until = stamp + 5.;
  if (stamp >= active_until || !(speed >= 0 && speed < 6.) || left.empty() || left.size() != right.size() || left.type() != CV_8UC1 ||
      right.type() != CV_8UC1) {
    anchor = {};
    recent_left.clear();
    recent_right.clear();
    return current;
  }
  // Use raw, timestamp-matched stereo only. Preserve the offset on
  // fallback so a missing match cannot undo earlier corrections.
  Pyramid l, r;
  buildOpticalFlowPyramid(left, l, patch, 2, false, BORDER_REFLECT_101, BORDER_CONSTANT, false);
  buildOpticalFlowPyramid(right, r, patch, 2, false, BORDER_REFLECT_101, BORDER_CONSTANT, false);
  // This is a slow-motion channel. Keep the VIO increment on
  // geometric disagreement, large steps, or insufficient image coverage.
  auto try_anchor = [&] {
    current.inliers = 0;
    current.anchor_age = 0;
    if (anchor.stamp < 0 || stamp - anchor.stamp > .5)
      return false;
    Vec3d candidate;
    current.anchor_age = stamp - anchor.stamp;
    if (!measure(rig, R_wi, l, r, candidate) || norm(candidate - previous.position) > 1.5 * dt + .015)
      return false;
    current.matched = true;
    current.position = candidate;
    shift = candidate - p;
    return true;
  };
  if (!try_anchor() && anchor.stamp >= 0 && !recent_left.empty() && anchor.stamp != previous.stamp) {
    // The old anchor may have left the field of view. Retry once
    // against the previous local estimate, never a future frame.
    start(previous, rig, last_rotation, recent_left, recent_right);
    try_anchor();
  }
  if (!current.matched || norm(current.position - anchor.position) >= .10)
    start(current, rig, R_wi, l, r);
  last_rotation = R_wi;
  recent_left = l;
  recent_right = r;
  current.elapsed_ms = 1000. * (getTickCount() - begin) / getTickFrequency();
  return current;
}

void StereoTravelPose::observe_bearing(const StereoLocalPose::Rig &rig, const Sample &sample, const Matx33d &gyro, const Mat &left,
                                       double dt, Observation &obs) {
  Mat filtered;
  GaussianBlur(left, filtered, Size(5, 5), 1.);
  if (last_flow_image.size() == filtered.size() && !obs.inliers && agreements < 2) {
    // Account for motion of the camera relative to the IMU in turns.
    const Vec3d center = -(rig.R_ci.t() * rig.t_ci);
    const Vec3d velocity = .5 * (previous.velocity + sample.velocity) + previous.R_wi * (gyro * center - center) / dt;
    const Vec3d expected = rig.R_ci * (previous.R_wi.t() * velocity);
    const auto f = bearingFlow(rig, last_flow_image, filtered, rig.R_ci * gyro * rig.R_ci.t(), expected);
    current.flow_tracks = f.tracked;
    current.flow_inliers = f.inliers;
    current.flow_cells = f.cells;
    if (norm(velocity) > 1. && f.inliers >= 12 && f.cells >= 4 && f.spread > .05 && f.median < .005 && f.angle < .45) {
      const Vec3d dir = previous.R_wi * (rig.R_ci.t() * f.direction);
      obs.transverse = limited(dir * velocity.dot(dir) - velocity, 4.);
      obs.bearing = true;
    }
  }
  last_flow_image = filtered;
}

void StereoTravelPose::reset() {
  last_flow_image.release();
  quiet_duration = 0;
  vision.reset();
  current = {};
  moving = agreements = 0;
  last_match = -1;
}

const StereoTravelPose::Output &StereoTravelPose::update(const StereoLocalPose::Rig &rig, const StereoLocalPose::Output &base,
                                                         const Sample &sample, const Matx33d *gyro, const Mat &left, const Mat &right) {
  const auto start = getTickCount();
  Observation obs;
  const double dt = base.stamp - current.stamp;
  const double speed = norm(sample.velocity);
  // Do not extend an old anchor across an invalid exposure, a lost IMU
  // bracket, or a successful slow-motion constraint from the parent channel.
  if (moving >= 4 && gyro && dt >= .01 && dt <= .05 && !base.matched && speed > .45 && speed < 12. && !left.empty() &&
      left.size() == right.size() && left.type() == CV_8UC1 && right.type() == CV_8UC1) {
    Pyramid l, r;
    buildOpticalFlowPyramid(left, l, patch, 3, false, BORDER_REFLECT_101, BORDER_CONSTANT, false);
    buildOpticalFlowPyramid(right, r, patch, 3, false, BORDER_REFLECT_101, BORDER_CONSTANT, false);
    vision.adjacent = true;
    Matx33d R;
    if (vision.anchor.stamp == current.stamp && current.stamp >= 0 && vision.measure(rig, sample.R_wi, l, r, obs.delta, &R) &&
        near_identity(R * gyro->t(), .025) && norm(obs.delta) < 8. * dt)
      obs.inliers = vision.current.inliers;
    // Express the next displacement in world axes, relative to zero.
    StereoLocalPose::Output origin;
    origin.stamp = base.stamp;
    vision.start(origin, rig, sample.R_wi, l, r);
  } else {
    vision.reset();
  }
  current.flow_tracks = current.flow_inliers = current.flow_cells = 0;
  if (sample.robust && moving >= 4 && gyro && dt >= .01 && dt <= .05 && !base.matched && speed >= 8. &&
      !left.empty() && left.type() == CV_8UC1 && right.size() == left.size() && right.type() == CV_8UC1)
    observe_bearing(rig, sample, *gyro, left, dt, obs);
  else
    last_flow_image.release();
  integrate(base, sample, gyro, obs);
  current.elapsed_ms = 1000. * (getTickCount() - start) / getTickFrequency();
  return current;
}

void StereoTravelPose::integrate(const StereoLocalPose::Output &base, const Sample &sample, const Matx33d *gyro, const Observation &obs) {
  const double dt = base.stamp - current.stamp;
  if (current.stamp < 0 || !(dt > 0)) {
    reset();
    current.stamp = base.stamp;
    current.position = last_position = base.position;
    if (sample.robust)
      current.heading_bias = limited(sample.bias, .006);
    previous = sample;
    return;
  }
  Vec3d dp = base.position - last_position;
  current.source = Output::Base;
  current.inliers = 0;
  current.transverse_mps = 0;
  current.updating_bias = false;
  const double old_yaw = current.yaw;
  const double speed = norm(sample.velocity);
  if (!gyro || dt < .01 || dt > .05) {
    moving = agreements = 0;
    quiet_duration = 0;
  } else {
    // Update the heading channel's gyro bias only during sustained
    // low dynamics. This uses the existing filter's bias posterior;
    // it does not impose zero angular rate on the carrier.
    if (sample.robust) {
      const bool quiet = speed < .25 && norm(previous.velocity) < .25 && near_identity(*gyro, .30 * dt);
      quiet_duration = quiet ? quiet_duration + dt : 0.;
      if (quiet_duration >= .25) {
        current.heading_bias += (1. - std::exp(-dt / 3.)) * (limited(previous.bias, .006) - current.heading_bias);
        current.updating_bias = true;
      }
    }
    if (moving < 4)
      moving = (speed > 2. && norm(previous.velocity) > 2.) ? moving + 1 : 0;
    if (moving >= 4) {
      // Bound the effect of uncertain startup bias in the heading observer
      // only. Neither the EKF bias nor the calibrated gyro is modified.
      const double bias = norm(previous.bias);
      Vec3d adjustment{};
      if (sample.robust)
        adjustment = (previous.bias - current.heading_bias) * dt;
      else if (bias > .008)
        adjustment = previous.bias * ((1. - .008 / bias) * dt);
      Matx33d bias_rotation;
      Rodrigues(adjustment, bias_rotation);
      Vec3d error;
      Rodrigues(previous.R_wi * (*gyro) * bias_rotation * sample.R_wi.t(), error);
      if (norm(error) < .1)
        current.yaw = std::clamp((sample.robust ? 1. : std::exp(-dt / 180.)) * current.yaw + error[2], -.26, .26);

      // The gravity axis stays on VIO: small vertical stereo biases would
      // otherwise be integrated over the entire run.
      const Vec3d velocity = .5 * (previous.velocity + sample.velocity);
      if (base.matched || speed <= .45 || speed >= 12.) {
        agreements = 0;
      } else if (obs.inliers >= 12 && checkRange(obs.delta) && norm(obs.delta) < 8. * dt) {
        const Vec3d difference = obs.delta / dt - velocity;
        if (!agreements || base.stamp - last_match > .15 || norm(difference - velocity_error) > 1.5) {
          agreements = 1;
          velocity_error = difference;
        } else {
          agreements = std::min(agreements + 1, 2);
          velocity_error = .65 * velocity_error + .35 * difference;
        }
        last_match = base.stamp;
        // Do not admit a single large inconsistent step without confirmation.
        if (agreements >= 2 || norm(difference) < 3.) {
          dp[0] = obs.delta[0];
          dp[1] = obs.delta[1];
          current.source = Output::Stereo;
          current.inliers = obs.inliers;
        }
      } else if (agreements >= 2 && base.stamp - last_match < .5) {
        const double gain = 1. - (base.stamp - last_match) / .5;
        for (int k = 0; k < 2; ++k)
          dp[k] += gain * ((velocity[k] + velocity_error[k]) * dt - dp[k]);
        current.source = Output::Bridge;
      } else {
        agreements = 0;
      }
      // Preserve the estimator's position updates and its along-track
      // velocity. A bearing alone cannot determine scale or height.
      if (sample.robust && current.source == Output::Base && !base.matched && speed >= 8. && obs.bearing) {
        dp[0] += obs.transverse[0] * dt;
        dp[1] += obs.transverse[1] * dt;
        current.transverse_mps = norm(obs.transverse);
        current.source = Output::Bearing;
      }
    }
  }
  const double c = std::cos(old_yaw), s = std::sin(old_yaw);
  current.position += Vec3d(c * dp[0] - s * dp[1], s * dp[0] + c * dp[1], 0.);
  current.position[2] = base.position[2];
  current.stamp = base.stamp;
  last_position = base.position;
  previous = sample;
}
} // namespace ov_msckf
