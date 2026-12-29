// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <opencv2/core.hpp>
#include <vector>

namespace ov_msckf {

// Causal, camera-rate local position in the original VIO world axes.
// Does not feed vision back into the EKF or reuse the EKF covariance.
class StereoLocalPose {
public:
  struct Rig {
    cv::Matx33d K[2], R_ci, R_rl;
    cv::Vec4d D[2];
    cv::Vec3d t_ci, t_rl;
  };
  struct Output {
    double stamp = -1;
    cv::Vec3d position{};
    int inliers = 0;
    double anchor_age = 0, elapsed_ms = 0;
    bool matched = false;
  };
  void reset();
  const Output &update(const Rig &rig, double stamp, const cv::Matx33d &R_wi, const cv::Vec3d &p, double speed, const cv::Mat &left,
                       const cv::Mat &right);
  const Output &output() const { return current; }

private:
  friend class StereoTravelPose;
  struct Anchor {
    double stamp = -1;
    cv::Matx33d R_wi;
    cv::Vec3d position;
    std::vector<cv::Mat> pyramid;
    std::vector<cv::Point2f> pixels;
    std::vector<cv::Point3d> points;
  };
  // The travel channel owns a separate adjacent-frame reference.
  bool adjacent = false;
  void start(const Output &origin, const Rig &rig, const cv::Matx33d &R_wi, const std::vector<cv::Mat> &left,
             const std::vector<cv::Mat> &right);
  bool measure(const Rig &rig, const cv::Matx33d &R_wi, const std::vector<cv::Mat> &left, const std::vector<cv::Mat> &right,
               cv::Vec3d &position, cv::Matx33d *relative = nullptr);
  Anchor anchor;
  std::vector<cv::Mat> recent_left, recent_right;
  cv::Matx33d last_rotation;
  Output current;
  cv::Vec3d shift{};
  double speed_envelope = 0;
  double active_until = -1;
};

// Additional output only. Never feeds correlated observations into the EKF.
// R_wi maps IMU to world, gyro maps the current IMU into the previous one.
class StereoTravelPose {
public:
  struct Output {
    double stamp = -1, yaw = 0, elapsed_ms = 0;
    cv::Vec3d position{};
    int inliers = 0;
    cv::Vec3d heading_bias{};
    double transverse_mps = 0;
    int flow_tracks = 0, flow_inliers = 0, flow_cells = 0;
    bool updating_bias = false;
    enum Source { Base = 0, Stereo = 1, Bridge = 2, Bearing = 3 } source = Base;
  };
  struct Sample {
    cv::Matx33d R_wi;
    cv::Vec3d velocity, bias;
    bool robust = false;
  };
  struct Observation {
    cv::Vec3d delta{};
    int inliers = 0;
    cv::Vec3d transverse{};
    bool bearing = false;
  };
  void reset();
  const Output &output() const { return current; }
  const Output &update(const StereoLocalPose::Rig &rig, const StereoLocalPose::Output &base, const Sample &sample, const cv::Matx33d *gyro,
                       const cv::Mat &left, const cv::Mat &right);

private:
  friend struct TravelTest;
  void integrate(const StereoLocalPose::Output &base, const Sample &sample, const cv::Matx33d *gyro, const Observation &obs);
  void observe_bearing(const StereoLocalPose::Rig &rig, const Sample &sample, const cv::Matx33d &gyro,
                       const cv::Mat &left, double dt, Observation &obs);
  cv::Mat last_flow_image;
  double quiet_duration = 0;
  StereoLocalPose vision;
  Output current;
  Sample previous;
  cv::Vec3d last_position{}, velocity_error{};
  double last_match = -1;
  int moving = 0, agreements = 0;
};
} // namespace ov_msckf
