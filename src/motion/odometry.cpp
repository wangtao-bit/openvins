// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/motion/odometry.hpp"
#include "xingji/math/rotation_math.hpp"

namespace xingji::fusion {
namespace {
Eigen::Vector3d rotation_vector(const Eigen::Quaterniond& delta) {
    const Eigen::AngleAxisd rotation(delta);
    return rotation.angle() * rotation.axis();
}

bool valid(const WorldPose& pose) {
    return pose.position.allFinite() && std::abs(pose.orientation.squaredNorm() - 1.) < 1e-5;
}
} // namespace

std::optional<OdometrySample> OdometryComposer::update(double stamp, const InertialReference& ref,
                                                       const WorldPose* corrected) {
    if (!std::isfinite(stamp) || stamp < 0 || !valid(ref.pose) || (corrected && !valid(*corrected)) ||
        !ref.velocity_world.allFinite() || !ref.gyro.allFinite() || !std::isfinite(ref.gyro_variance) ||
        ref.gyro_variance < 0 || !ref.covariance.allFinite()) {
        reset();
        return std::nullopt;
    }
    if (previous && stamp <= previous->stamp)
        return std::nullopt;

    OdometrySample out;
    out.pose = corrected ? *corrected : ref.pose;
    const Eigen::Matrix3d body = ref.pose.orientation.toRotationMatrix().transpose();
    const Eigen::Vector3d velocity = body * ref.velocity_world;
    out.linear = velocity;
    out.angular = ref.gyro;
    // A discontinuity has no reliable pose derivative. Seed with the measured
    // inertial twist, never differentiate across a suspension or long gap.
    if (corrected && previous) {
        const double dt = stamp - previous->stamp;
        if (dt >= .001 && dt <= .075) {
            out.linear =
                out.pose.orientation.conjugate() * (out.pose.position - previous->pose.position) / dt;
            out.angular = rotation_vector(previous->pose.orientation.conjugate() * out.pose.orientation) / dt;
        }
    }

    // Project the EKF reference uncertainty into ROS fixed axes for pose and
    // child axes for twist. Keep orientation/velocity/bias cross correlations.
    Eigen::Matrix<double, 6, 6> pose_j = Eigen::Matrix<double, 6, 6>::Identity();
    pose_j.bottomRightCorner<3, 3>() = body.transpose();
    out.pose_covariance = pose_j * ref.covariance.topLeftCorner<6, 6>() * pose_j.transpose();
    Eigen::Matrix<double, 6, 9> twist_j = Eigen::Matrix<double, 6, 9>::Zero();
    twist_j.topLeftCorner<3, 3>() = sensing::skew_x(velocity);
    twist_j.block<3, 3>(0, 3) = body;
    twist_j.bottomRightCorner<3, 3>() = -Eigen::Matrix3d::Identity();
    out.twist_covariance = twist_j * ref.covariance.bottomRightCorner<9, 9>() * twist_j.transpose();
    out.twist_covariance.bottomRightCorner<3, 3>().diagonal().array() += ref.gyro_variance;
    if (corrected) {
        // Second moment of the EKF reference about the published estimate.
        // The correlated stereo corrections have no independent posterior.
        Eigen::Matrix<double, 6, 1> dp, dv;
        dp << out.pose.position - ref.pose.position,
            rotation_vector(out.pose.orientation * ref.pose.orientation.conjugate());
        dv << out.linear - velocity, out.angular - ref.gyro;
        out.pose_covariance += dp * dp.transpose();
        out.twist_covariance += dv * dv.transpose();
    }
    if (!out.pose_covariance.allFinite() || !out.twist_covariance.allFinite()) {
        reset();
        return std::nullopt;
    }
    previous = History{stamp, out.pose};
    return out;
}
} // namespace xingji::fusion
