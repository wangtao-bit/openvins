// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/bootstrap/gravity_projection.hpp"
#include <Eigen/QR>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>

using Eigen::MatrixXd;
using Eigen::Vector3d;
using xingji::bootstrap::GravityProjection;

static void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

static MatrixXd observations(const std::vector<int>& counts, unsigned seed) {
    std::mt19937 random(seed);
    std::normal_distribution<double> draw;
    MatrixXd a = MatrixXd::NullaryExpr(std::accumulate(counts.begin(), counts.end(), 0), 10,
                                       [&]() { return draw(random); });
    // Exercise nontrivial column pivoting. Use the same time dependence as the
    // initializer, with a pair of image rows per observation.
    a.col(0) *= 0.01;
    int row = 0;
    for (int n : counts) {
        for (int i = 0; i < n; i += 2) {
            const double dt = 2.0 * i / n;
            a.block<2, 3>(row, 3) = -dt * a.block<2, 3>(row, 0);
            a.block<2, 3>(row, 6) = 0.5 * dt * dt * a.block<2, 3>(row, 0);
            row += 2;
        }
    }
    return a;
}

static void compare_dense(GravityProjection& projection, const std::vector<int>& counts, unsigned seed) {
    const MatrixXd a = observations(counts, seed);
    check(projection.compute(a, counts), "valid tracks rejected");
    MatrixXd f = MatrixXd::Zero(a.rows(), 3 * counts.size() + 3);
    int row = 0, col = 0;
    for (int n : counts) {
        f.block(row, col, n, 3) = a.block(row, 0, n, 3);
        row += n;
        col += 3;
    }
    f.rightCols(3) = a.middleCols(3, 3);
    // Independent full least-squares solves, without using the block factors.
    const Eigen::ColPivHouseholderQR<MatrixXd> qr(f);
    check(qr.rank() == f.cols(), "test fixture is singular");
    const MatrixXd residual = a.rightCols(4) - f * qr.solve(a.rightCols(4));
    const MatrixXd gram = residual.leftCols(3).transpose() * residual;
    check(projection.D.isApprox(gram.leftCols(3), 1e-10), "incorrect gravity quadratic");
    check(projection.d.isApprox(gram.rightCols(1), 1e-10), "incorrect gravity RHS");
    const Vector3d gravity(0.1, -1.2, 9.73);
    const Eigen::VectorXd expected = qr.solve(a.col(9) - a.middleCols(6, 3) * gravity);
    check(projection.recover(gravity).isApprox(expected, 1e-10),
          "incorrect feature/velocity back substitution");
}

int main() {
    GravityProjection projection;
    compare_dense(projection, {4, 6, 10, 14, 8}, 71);
    compare_dense(projection, std::vector<int>(35, 18), 83);
    const std::vector<int> counts{6, 8, 10};
    const MatrixXd a = observations(counts, 91);
    check(!projection.compute(a, {}), "empty track list");
    check(!projection.compute(a.leftCols(9), counts), "incorrect column count");
    check(!projection.compute(a.topRows(12), {4, 4, 4}), "underdetermined system");
    check(!projection.compute(a, {2, 10, 12}), "short track");
    check(!projection.compute(a, {6, 8, 8}), "unclaimed rows");
    check(!projection.compute(a, {6, 8, 12}), "too many rows");
    check(!projection.compute(a, {22, 2}), "overrun reduced buffer");
    MatrixXd invalid = a;
    invalid(0, 9) = std::numeric_limits<double>::quiet_NaN();
    check(!projection.compute(invalid, counts), "non-finite measurement");
    invalid = a;
    invalid.block(6, 0, 8, 1) = invalid.block(6, 1, 8, 1);
    check(!projection.compute(invalid, counts), "rank-deficient point");
    invalid = a;
    invalid.col(3) = invalid.col(4);
    check(!projection.compute(invalid, counts), "rank-deficient velocity");
    invalid = a;
    int row = 0;
    for (int n : counts) {
        invalid.block(row, 3, n, 3) = -0.1 * n * a.block(row, 0, n, 3);
        row += n;
    }
    check(!projection.compute(invalid, counts), "velocity from roundoff at constant track times");
    compare_dense(projection, counts, 91);
}
