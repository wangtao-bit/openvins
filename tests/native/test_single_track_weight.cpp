// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/observation/single_track_weight.hpp"
#include <limits>
#include <stdexcept>

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

int main() {
    using xingji::fusion::detail::weight_single_track;
    Eigen::MatrixXd joint = Eigen::Matrix4d::Identity();
    joint(0, 1) = joint(1, 0) = .5;
    Eigen::MatrixXd H = Eigen::MatrixXd::Ones(1, 1), noise = H;
    check(weight_single_track(joint, H, Eigen::VectorXd::Constant(1, .1), .05, noise) && noise(0, 0) == 1.,
          "small update");
    check(weight_single_track(joint, H, Eigen::VectorXd::Ones(1), .05, noise) && noise(0, 0) == 16.,
          "single track weight");
    noise.setOnes();
    check(!weight_single_track(joint, H, Eigen::VectorXd::Constant(1, 1e9), .05, noise),
          "unbounded increment");
    check(noise(0, 0) == 4096., "six variance increases at most");
    noise.setOnes();
    check(!weight_single_track(
              joint, H, Eigen::VectorXd::Constant(1, std::numeric_limits<double>::quiet_NaN()), .05, noise),
          "non-finite increment");
    noise(0, 0) = -1.;
    check(!weight_single_track(joint, H, Eigen::VectorXd::Ones(1), .05, noise),
          "singular innovation covariance");
    // A two-dimensional residual can move more than one IMU axis. Limit its Euclidean norm.
    joint = Eigen::MatrixXd::Identity(5, 5);
    joint.block<2, 2>(2, 0) = .5 * Eigen::Matrix2d::Identity();
    joint.block<2, 2>(0, 2) = joint.block<2, 2>(2, 0);
    H = noise = Eigen::Matrix2d::Identity();
    check(weight_single_track(joint, H, Eigen::Vector2d(.16, .16), .05, noise) &&
              noise == 4. * Eigen::Matrix2d::Identity(),
          "position increment norm");
}
