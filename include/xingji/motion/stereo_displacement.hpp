#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <memory>
#include <vector>

namespace xingji::sensing {
class TrackHistory;
}
namespace xingji::fusion {
class FilterState;

// Estimate translation independently of the propagated positions. Rotation
// comes from the adjacent IMU clones, so this is not independent of the gyro.
struct StereoDisplacement {
    int points = 0, inliers = 0, cells = 0;
    double depth_ratio = 0;
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero(), disagreement = Eigen::Vector3d::Zero();
    bool inconsistent(double velocity_sigma) const;
    static StereoDisplacement
    estimate(const FilterState& state,
             const std::vector<std::shared_ptr<xingji::sensing::TrackHistory>>& live, size_t left,
             size_t right, bool extended_range = false);
};

class VelocityRecovery {
public:
    bool pending() const { return consecutive > 0; }
    // Called after the regular recovery check. Only the new branch can request
    // a velocity observation. It shares the cooldown but not the evidence count.
    bool confirm_slow(double stamp, const StereoDisplacement& motion, double velocity_sigma, int tried,
                      int rejected, int support);
    int slow_count() const { return slow_frames; }
    // Zero means keep the nominal covariance. Never set the mean from stereo.
    Eigen::Vector3d consider(double stamp, const StereoDisplacement& motion, double velocity_sigma, int tried,
                             int rejected, int support);

private:
    int slow_frames = 0;
    double last_slow = -1;
    Eigen::Vector3d slow_reference = Eigen::Vector3d::Zero();
    int consecutive = 0, support_sum = 0, rejected_frames = 0;
    double last = -1, cooldown_until = -1;
    Eigen::Vector3d reference = Eigen::Vector3d::Zero();
};
} // namespace xingji::fusion
