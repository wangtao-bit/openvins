#ifndef OV_MSCKF_STEREO_MOTION_H
#define OV_MSCKF_STEREO_MOTION_H

#include <Eigen/Core>
#include <cstddef>
#include <memory>
#include <vector>

namespace ov_core { class Feature; }
namespace ov_msckf {
class State;

// Estimate translation independently of the propagated positions. Rotation
// comes from the adjacent IMU clones, so this is not independent of the gyro.
struct StereoMotion {
  int points = 0, inliers = 0, cells = 0;
  double depth_ratio = 0;
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero(), disagreement = Eigen::Vector3d::Zero();
  bool inconsistent(double velocity_sigma) const;
  static StereoMotion estimate(const State &state, const std::vector<std::shared_ptr<ov_core::Feature>> &live,
                               size_t left, size_t right);
};

class StereoMotionRecovery {
public:
  bool pending() const { return consecutive > 0; }
  // Zero means keep the nominal covariance. Never set the mean from stereo.
  Eigen::Vector3d consider(double stamp, const StereoMotion &motion, double velocity_sigma, int tried, int rejected, int support);

private:
  int consecutive = 0, support_sum = 0, rejected_frames = 0;
  double last = -1, cooldown_until = -1;
  Eigen::Vector3d reference = Eigen::Vector3d::Zero();
};
} // namespace ov_msckf
#endif
