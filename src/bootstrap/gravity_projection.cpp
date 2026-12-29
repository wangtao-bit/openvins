// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/bootstrap/gravity_projection.hpp"
#include <Eigen/QR>
#include <limits>

namespace xingji::bootstrap {
namespace {
// Eliminate the first three columns of [F | H] using F P = Q [R; 0].
// The lower rows of Q^T H contain all constraints on the remaining states.
// The top three rows give a small triangular solve for back substitution.
bool eliminate(const Eigen::Ref<const Eigen::MatrixXd>& block, Eigen::MatrixXd& rhs, Eigen::MatrixXd& solve) {
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(block.leftCols(3));
    if (qr.rank() != 3)
        return false;
    rhs = block.rightCols(block.cols() - 3);
    rhs.applyOnTheLeft(qr.householderQ().adjoint());
    qr.matrixR().topLeftCorner(3, 3).triangularView<Eigen::Upper>().solveInPlace(rhs.topRows(3));
    solve = qr.colsPermutation() * rhs.topRows(3);
    return solve.allFinite() && rhs.allFinite();
}
} // namespace

bool GravityProjection::compute(const Eigen::MatrixXd& observations, const std::vector<int>& track_rows) {
    const Eigen::Index m = observations.rows();
    const Eigen::Index points = 3 * static_cast<Eigen::Index>(track_rows.size());
    if (points == 0 || observations.cols() != 10 || m < points + 6 || !observations.allFinite())
        return false;

    // Each observation sees just one point. Project it locally, so the largest
    // remaining matrix has seven columns regardless of the number of points.
    Eigen::MatrixXd common(m - points, 7), rhs, solve;
    point_solve.resize(points, 7);
    Eigen::Index row = 0, offset = 0;
    for (const int rows : track_rows) {
        if (rows < 3 || rows > m - row || rows - 3 > common.rows() - (row - offset))
            return false;
        if (!eliminate(observations.middleRows(row, rows), rhs, solve))
            return false;
        common.middleRows(row - offset, rows - 3) = rhs.bottomRows(rows - 3);
        point_solve.middleRows(offset, 3) = solve;
        row += rows;
        offset += 3;
    }
    if (row != m)
        return false;

    // Purely constant time within each track can cancel every velocity row.
    // In that case roundoff alone must not be mistaken for a rank-three signal.
    const double scale = observations.middleCols(3, 3).norm();
    if (common.leftCols(3).norm() <= std::numeric_limits<double>::epsilon() * m * scale ||
        !eliminate(common, rhs, velocity_solve))
        return false;
    const auto reduced = rhs.bottomRows(rhs.rows() - 3);
    D = reduced.leftCols(3).transpose() * reduced.leftCols(3);
    d = reduced.leftCols(3).transpose() * reduced.col(3);
    return D.allFinite() && d.allFinite();
}

Eigen::VectorXd GravityProjection::recover(const Eigen::Vector3d& gravity) const {
    Eigen::VectorXd x(point_solve.rows() + 3);
    x.tail<3>() = velocity_solve.col(3) - velocity_solve.leftCols(3) * gravity;
    Eigen::Matrix<double, 6, 1> motion;
    motion << x.tail<3>(), gravity;
    x.head(point_solve.rows()) = point_solve.col(6) - point_solve.leftCols(6) * motion;
    return x;
}

} // namespace xingji::bootstrap
