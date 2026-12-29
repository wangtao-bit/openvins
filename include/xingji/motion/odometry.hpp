// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Eigen/Geometry>
#include <optional>

namespace xingji::fusion {

// Hamilton world-from-IMU. The EKF stores the same xyzw coefficients in JPL convention.
struct WorldPose {
    Eigen::Vector3d position;
    Eigen::Quaterniond orientation;
};

struct InertialReference {
    WorldPose pose;
    Eigen::Vector3d velocity_world, gyro;
    double gyro_variance;
    // Marginal in order [world position, IMU attitude error, world velocity, gyro bias].
    Eigen::Matrix<double, 12, 12> covariance;
};

struct OdometrySample {
    WorldPose pose;
    Eigen::Vector3d linear, angular; // Both expressed in the current IMU frame.
    Eigen::Matrix<double, 6, 6> pose_covariance, twist_covariance;
};

class OdometryComposer {
public:
    std::optional<OdometrySample> update(double stamp, const InertialReference& reference,
                                         const WorldPose* corrected);
    void reset() { previous.reset(); }

private:
    struct History {
        double stamp;
        WorldPose pose;
    };
    std::optional<History> previous;
};
} // namespace xingji::fusion
