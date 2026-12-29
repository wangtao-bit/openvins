// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <Eigen/Cholesky>
#include <cmath>

namespace xingji::fusion {
namespace detail {
// A single feature can pass the innovation test after a tracking gap because P is large.
// Estimate the IMU position increment before injection. Inflate the measurement variance
// for both mean and covariance, without clipping the position or changing propagation.
inline bool weight_single_track(const Eigen::MatrixXd& joint, const Eigen::MatrixXd& H,
                                const Eigen::VectorXd& res, double threshold_m, Eigen::MatrixXd& noise) {
    const int n = H.cols(); // joint ordering: variables in H, then IMU position
    const Eigen::MatrixXd cross = joint.bottomLeftCorner(3, n) * H.transpose();
    const Eigen::MatrixXd pred = H * joint.topLeftCorner(n, n) * H.transpose();
    for (int i = 0; i <= 6; ++i) {
        const Eigen::LLT<Eigen::MatrixXd> llt(pred + noise);
        if (llt.info() != Eigen::Success)
            return false;
        const double step = (cross * llt.solve(res)).norm();
        if (!std::isfinite(step))
            return false;
        if (step <= threshold_m)
            return true;
        if (i < 6)
            noise *= 4.;
    }
    return false;
}
} // namespace detail
} // namespace xingji::fusion
