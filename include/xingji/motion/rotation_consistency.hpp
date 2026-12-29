#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <deque>
#include <memory>
#include <vector>

namespace xingji::sensing {
class TrackHistory;
}
namespace xingji::fusion {
// Ordered, fixed stereo only. The visual fit is a consistency test. Its pose
// never enters the filter as a measurement or replaces the IMU prediction.
class RotationConsistency {
public:
    struct Observation {
        int points = 0, inliers = 0, cells = 0;
        double angle_deg = 0;
        bool disagrees() const;
    };

    static Observation estimate(const std::vector<std::shared_ptr<xingji::sensing::TrackHistory>>& tracks,
                                size_t left, size_t right, double previous, double stamp,
                                const Eigen::Matrix3d& predicted, const Eigen::Matrix3d& left_to_right,
                                const Eigen::Vector3d& translation, const Eigen::Vector2d& focal, int width,
                                int height);
    bool observe(double stamp, const Observation& observation);

private:
    std::deque<double> votes;
    double last = -1, until = -1;
};
} // namespace xingji::fusion
