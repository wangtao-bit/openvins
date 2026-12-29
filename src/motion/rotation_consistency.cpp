#include "xingji/motion/rotation_consistency.hpp"
#include "xingji/observation/short_track_update.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <bitset>
#include <cmath>

namespace xingji::fusion {
using namespace Eigen;

bool RotationConsistency::Observation::disagrees() const {
    // Around 3 px at fx = 493. Reject gross mismatches and clustered tracks.
    return inliers >= 10 && cells >= 5 && 3 * inliers >= 2 * points && angle_deg >= .35 && angle_deg <= 2.;
}

bool RotationConsistency::observe(double stamp, const Observation& observation) {
    if (!std::isfinite(stamp) || stamp <= last || (last >= 0 && stamp - last > .05)) {
        *this = {};
        return false;
    }
    last = stamp;
    while (!votes.empty() && stamp - votes.front() > .30)
        votes.pop_front();
    // Four distinct observations in 300 ms. Bridge brief reversals and weak
    // tracking, but only a new qualifying observation can extend the deadline.
    if (observation.disagrees()) {
        votes.push_back(stamp);
        if (votes.size() >= 4) {
            until = stamp + 2.;
            votes.pop_front();
        }
    }
    return stamp < until;
}

RotationConsistency::Observation
RotationConsistency::estimate(const std::vector<std::shared_ptr<xingji::sensing::TrackHistory>>& tracks,
                              size_t left, size_t right, double previous, double stamp,
                              const Matrix3d& predicted, const Matrix3d& left_to_right,
                              const Vector3d& translation, const Vector2d& focal, int width, int height) {
    Observation out;
    const double dt = stamp - previous;
    if (left == right || !(dt >= .01 && dt <= .05) || !(focal.minCoeff() > 0) || !predicted.allFinite())
        return out;
    struct Point {
        Vector3d xyz;
        Vector2d uv;
        int cell;
    };
    std::vector<Point> data;
    data.reserve(tracks.size());
    // Triangulate in the previous left camera. Keep only paired, adjacent
    // tracks with enough parallax and finite positive depth in both cameras.
    const Vector3d base = -left_to_right.transpose() * translation;
    for (const auto& f : tracks) {
        if (!f || f->to_delete || !ShortTrackUpdate::paired(f, left, previous, stamp) ||
            !ShortTrackUpdate::paired(f, right, previous, stamp))
            continue;
        const auto &l = f->uvs_norm.at(left), &r = f->uvs_norm.at(right);
        const Vector3d a = l[l.size() - 2].cast<double>().homogeneous().normalized();
        const Vector3d b =
            left_to_right.transpose() * r[r.size() - 2].cast<double>().homogeneous().normalized();
        const double cosine = a.dot(b), sin2 = 1. - cosine * cosine;
        if (!(sin2 > 1.e-4))
            continue;
        const double d = (a - cosine * b).dot(base) / sin2;
        if (!(d > .15 && d < 10. && (cosine * a - b).dot(base) > 0.))
            continue;
        const auto& uv = f->uvs.at(left).back();
        if (!(uv.x() >= 0 && uv.y() >= 0 && uv.x() < width && uv.y() < height) || !l.back().allFinite())
            continue;
        data.push_back({predicted * (a * d), l.back().cast<double>(),
                        int(4 * uv.x() / width) + 4 * int(3 * uv.y() / height)});
    }
    out.points = int(data.size());
    if (data.size() < 10)
        return out;

    // Fit a small rotation about the gyro seed jointly with free translation
    // to avoid interpreting translational flow as rotation. Three robust
    // reweightings, then count 2 px inliers in a 4 x 3 image grid.
    using Vec6 = Matrix<double, 6, 1>;
    Vec6 x = Vec6::Zero();
    for (int k = 0; k <= 3; ++k) {
        Matrix<double, 6, 6> H = Matrix<double, 6, 6>::Zero();
        Vec6 rhs = Vec6::Zero();
        std::bitset<12> cells;
        int n = 0;
        for (const auto& p : data) {
            const auto& q = p.xyz;
            const Vector3d v = q + x.head<3>().cross(q) + x.tail<3>();
            if (!(v.z() > .10))
                continue;
            const Vector2d e = focal.cwiseProduct(p.uv - v.hnormalized());
            if (!e.allFinite())
                continue;
            const double error = e.squaredNorm();
            if (k == 3) {
                if (error <= 4.) {
                    cells.set(p.cell);
                    ++n;
                }
                continue;
            }
            Matrix<double, 2, 3> A;
            A << 1., 0., -v.x() / v.z(), 0., 1., -v.y() / v.z();
            A = (focal.asDiagonal() * A / v.z()).eval();
            Matrix<double, 2, 6> J;
            J.rightCols<3>() = A;
            for (int i = 0; i < 2; ++i)
                J.row(i).head<3>() = q.cross(A.row(i).transpose()).transpose();
            const double weight = 1. / (1. + error / (k ? 4. : 64.));
            H.noalias() += weight * J.transpose() * J;
            rhs.noalias() += weight * J.transpose() * e;
        }
        if (k == 3) {
            out.inliers = n;
            out.cells = int(cells.count());
            out.angle_deg = x.head<3>().norm() * 180. / M_PI;
            return out;
        }
        const auto ldlt = H.ldlt();
        if (ldlt.info() != Success || !(ldlt.vectorD().minCoeff() > ldlt.vectorD().maxCoeff() * 1.e-6))
            return out;
        x += ldlt.solve(rhs);
        if (!x.allFinite() || x.head<3>().norm() > .1 || x.tail<3>().norm() > .5)
            return out;
    }
    return out;
}
} // namespace xingji::fusion
