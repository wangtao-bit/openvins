// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <Eigen/Core>
#include <vector>

namespace xingji::bootstrap {

// Eliminate one 3-D point per track and the common velocity from the
// initialization problem. Each observation contributes two consecutive rows
// of [point Jacobian | velocity Jacobian | gravity Jacobian | RHS].
struct GravityProjection {
    Eigen::MatrixXd D, d;
    bool compute(const Eigen::MatrixXd& observations, const std::vector<int>& track_rows);

    // Given gravity, recover [point_0, ..., point_N-1, velocity].
    Eigen::VectorXd recover(const Eigen::Vector3d& gravity) const;

private:
    Eigen::MatrixXd point_solve, velocity_solve;
};

} // namespace xingji::bootstrap
