// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/motion/odometry.hpp"
#include <limits>
#include <stdexcept>

using namespace xingji::fusion;
using namespace Eigen;

static void check(bool ok, const char* reason) {
    if (!ok)
        throw std::runtime_error(reason);
}

int main() {
    const Quaterniond quarter_turn(AngleAxisd(std::acos(-1.) / 2, Vector3d::UnitZ()));
    InertialReference ref;
    ref.pose = {Vector3d::Zero(), quarter_turn};
    ref.velocity_world = Vector3d::UnitY();
    ref.gyro = Vector3d(0, 0, .2);
    ref.gyro_variance = .01;
    ref.covariance.setIdentity();
    ref.covariance(3, 3) = 2;
    ref.covariance(0, 3) = ref.covariance(3, 0) = .3;
    ref.covariance(7, 9) = ref.covariance(9, 7) = .2;
    OdometryComposer output;
    const auto raw = output.update(1, ref, nullptr);
    check(raw && raw->linear.isApprox(Vector3d::UnitX()) && raw->angular == ref.gyro, "child axes");
    check(std::abs(raw->pose_covariance(4, 4) - 2) < 1e-12 &&
              std::abs(raw->pose_covariance(0, 4) - .3) < 1e-12,
          "world attitude covariance");
    check(std::abs(raw->twist_covariance(0, 3) + .2) < 1e-12 &&
              std::abs(raw->twist_covariance(3, 3) - 1.01) < 1e-12,
          "bias covariance");
    output.reset();
    WorldPose corrected{Vector3d(3, 0, 0), quarter_turn};
    auto start = output.update(2, ref, &corrected);
    check(start && start->linear.isApprox(raw->linear) && start->pose_covariance(0, 0) == 10,
          "first frame must include the position correction");
    corrected.position.y() += .04;
    corrected.orientation *= Quaterniond(AngleAxisd(.01, Vector3d::UnitZ()));
    corrected.orientation.coeffs() *= -1;
    check(!output.update(2, ref, &corrected) && !output.update(1.9, ref, &corrected), "reject stale data");
    const auto moved = output.update(2.02, ref, &corrected);
    check(moved && (moved->pose.orientation * moved->linear).isApprox(Vector3d(0, 2, 0)) &&
              moved->angular.isApprox(Vector3d(0, 0, .5)),
          "corrected derivative and quaternion sign");
    check(moved->pose_covariance.isApprox(moved->pose_covariance.transpose()) &&
              moved->twist_covariance.isApprox(moved->twist_covariance.transpose()) &&
              std::abs(moved->twist_covariance(5, 5) - 1.10) < 1e-12,
          "twist correction uncertainty");
    corrected.position.x() += 30;
    auto gap = output.update(2.4, ref, &corrected);
    check(gap && gap->linear.isApprox(raw->linear) && gap->angular == ref.gyro, "time gap");
    output.reset();
    corrected.position.x() -= 30;
    check(output.update(2.43, ref, &corrected)->linear.isApprox(raw->linear), "suspended pose");
    corrected.orientation.coeffs().setZero();
    check(!output.update(2.46, ref, &corrected), "reject invalid rotation");
    ref.gyro.x() = std::numeric_limits<double>::quiet_NaN();
    check(!output.update(2.49, ref, nullptr), "reject invalid measurement");
}
