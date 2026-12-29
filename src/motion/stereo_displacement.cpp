#include "xingji/motion/stereo_displacement.hpp"
#include "xingji/observation/short_track_update.hpp"
#include "xingji/camera/camera_model.hpp"
#include "xingji/filter/filter_state.hpp"
#include <Eigen/Cholesky>
#include <array>
#include <bitset>
#include <cmath>
#include <random>

namespace xingji::fusion {
namespace {
using namespace Eigen;
struct View {
    Matrix3d R;
    Vector3d center;
    Vector2d focal;
};
using Rig = std::array<View, 2>;
struct Point {
    Vector2d uv[2][2]; // undistorted, normalized [time][eye]
    Vector3d x[2];     // relative to IMU origin at each time, in world axes
    int cell;
    double depth;
    Matrix3d H = Matrix3d::Zero();
    Vector3d b = Vector3d::Zero();
};

bool triangulate(const Rig& rig, const Vector2d uv[2], Vector3d& x, bool extended) {
    const Vector3d a = rig[0].R.transpose() * uv[0].homogeneous().normalized();
    const Vector3d b = rig[1].R.transpose() * uv[1].homogeneous().normalized();
    const Vector3d baseline = rig[1].center - rig[0].center;
    const double cos = a.dot(b), sin2 = 1 - cos * cos;
    // For low-speed checks only, admit more distant structure. Both views
    // must still pass the same forward and reverse reprojection checks.
    if (!(sin2 > (extended ? 2.5e-5 : 1e-4)))
        return false;
    const double max_range = extended ? 15. : 10.;
    const double l = (a - cos * b).dot(baseline) / sin2;
    const double r = (cos * a - b).dot(baseline) / sin2;
    if (!(l > 0.1 && r > 0.1 && l < max_range && r < max_range))
        return false;
    x = 0.5 * (rig[0].center + l * a + rig[1].center + r * b);
    return x.allFinite();
}

// Reproject both ways into both eyes; a good left-eye fit alone can hide an
// inconsistent stereo depth. Use each axis' own focal length in pixel units.
bool agrees(const Point& p, const Rig rig[2], const Vector3d& dp) {
    for (int t = 0; t < 2; ++t) {
        const Vector3d x = p.x[1 - t] + (t ? -1.0 : 1.0) * dp;
        for (int e = 0; e < 2; ++e) {
            const auto& v = rig[t][e];
            const Vector3d y = v.R * (x - v.center);
            if (!(y.z() > 0.1 && v.focal.cwiseProduct(y.hnormalized() - p.uv[t][e]).squaredNorm() <= 6.25))
                return false;
        }
    }
    return true;
}
} // namespace

StereoDisplacement
StereoDisplacement::estimate(const FilterState& s,
                             const std::vector<std::shared_ptr<xingji::sensing::TrackHistory>>& live,
                             size_t left, size_t right, bool extended_range) {
    StereoDisplacement result;
    if (s._clones_IMU.size() < 2 || left == right)
        return result;
    const auto now = s._clones_IMU.rbegin(), prev = std::next(now);
    const double dt = now->first - prev->first;
    if (!(dt >= 0.01 && dt <= 0.05) || now->first != s._timestamp ||
        (now->second->Rot() * prev->second->Rot().transpose()).trace() < 1 + 2 * std::cos(0.12))
        return result;
    const size_t ids[] = {left, right};
    Rig rig[2];
    for (int e = 0; e < 2; ++e) {
        const auto& calib = s._calib_IMUtoCAM.at(ids[e]);
        const auto K = s._cam_intrinsics_cameras.at(ids[e])->get_K();
        for (int t = 0; t < 2; ++t) {
            auto& v = rig[t][e];
            v.R = calib->Rot() * (t ? now : prev)->second->Rot();
            v.center = -v.R.transpose() * calib->pos();
            v.focal << K(0, 0), K(1, 1);
        }
    }
    const auto& cam = s._cam_intrinsics_cameras.at(left);
    std::vector<Point> points;
    for (const auto& f : live) {
        if (f->to_delete || !ShortTrackUpdate::paired(f, left, prev->first, now->first) ||
            !ShortTrackUpdate::paired(f, right, prev->first, now->first))
            continue;
        Point p;
        for (int e = 0; e < 2; ++e) {
            const auto& norm = f->uvs_norm.at(ids[e]);
            for (int t = 0; t < 2; ++t)
                p.uv[t][e] = norm[norm.size() - 2 + t].cast<double>();
        }
        if (!triangulate(rig[0], p.uv[0], p.x[0], extended_range) ||
            !triangulate(rig[1], p.uv[1], p.x[1], extended_range))
            continue;
        const auto& uv = f->uvs.at(left).back();
        if (!(uv.x() >= 0 && uv.x() < cam->w() && uv.y() >= 0 && uv.y() < cam->h()))
            continue;
        p.cell = int(4 * uv.x() / cam->w()) + 4 * int(3 * uv.y() / cam->h());
        p.depth = (p.x[1] - rig[1][0].center).norm();
        // Linear bearing constraints on dp: in frame t=1 the previous point
        // moves by -dp, and in frame t=0 the current point moves by +dp.
        for (int t = 0; t < 2; ++t) {
            for (int e = 0; e < 2; ++e) {
                const auto& v = rig[t][e];
                const double z = v.R.row(2).dot(p.x[t] - v.center);
                if (!(z > 0.1))
                    continue;
                const Matrix<double, 2, 3> A =
                    v.focal.asDiagonal() * (v.R.topRows<2>() - p.uv[t][e] * v.R.row(2)) / z;
                const Matrix3d H = A.transpose() * A;
                p.H += H;
                p.b += (t ? 1.0 : -1.0) * H * (p.x[1 - t] - v.center);
            }
        }
        points.push_back(p);
    }
    result.points = int(points.size());
    if (result.points < 6)
        return result;
    // Fixed local seed: no impact on the tracker RANSAC or OpenCV RNG.
    std::minstd_rand rng(17);
    int best = 0;
    Vector3d dp = Vector3d::Zero();
    for (int k = 0; k < 24; ++k) {
        const auto &a = points[rng() % points.size()], &b = points[rng() % points.size()];
        if (a.cell == b.cell)
            continue;
        const Vector3d d = (a.H + b.H).ldlt().solve(a.b + b.b);
        int votes = 0;
        for (const auto& p : points)
            votes += agrees(p, rig, d);
        if (votes > best) {
            best = votes;
            dp = d;
        }
    }
    if (best < 4)
        return result;
    Matrix3d H = Matrix3d::Zero();
    Vector3d b = Vector3d::Zero();
    for (const auto& p : points)
        if (agrees(p, rig, dp)) {
            H += p.H;
            b += p.b;
        }
    const auto solver = H.ldlt();
    if (solver.info() != Success || !(solver.rcond() > 0.01))
        return result;
    dp = solver.solve(b);
    if (!dp.allFinite())
        return result;
    std::bitset<12> cells;
    std::vector<double> ranges;
    for (const auto& p : points)
        if (agrees(p, rig, dp)) {
            cells.set(p.cell);
            ranges.push_back(p.depth);
        }
    result.inliers = int(ranges.size());
    result.cells = int(cells.count());
    if (!ranges.empty()) {
        std::sort(ranges.begin(), ranges.end());
        const size_t tail = ranges.size() / 5;
        result.depth_ratio = ranges[ranges.size() - 1 - tail] / ranges[tail];
    }
    result.velocity = dp / dt;
    result.disagreement = (now->second->pos() - prev->second->pos() - dp) / dt;
    return result;
}

bool StereoDisplacement::inconsistent(double sigma) const {
    const double error = disagreement.norm();
    return inliers >= 6 && inliers <= points && 10 * inliers >= 7 * points && cells >= 4 &&
           std::isfinite(depth_ratio) && depth_ratio >= 1.25 && velocity.allFinite() && sigma >= 0 &&
           error > std::max(0.30, 4 * sigma) && error < 4.0;
}

Eigen::Vector3d VelocityRecovery::consider(double stamp, const StereoDisplacement& m, double sigma, int tried,
                                           int rejected, int support) {
    if (!std::isfinite(stamp)) {
        consecutive = 0;
        return Eigen::Vector3d::Zero();
    }
    if (!(stamp > last && stamp - last <= 0.05))
        consecutive = 0;
    last = stamp;
    // A few passing tracks may suppress early selection for one frame. Still
    // require good stereo geometry on that frame, without consuming more IDs.
    const bool gate_failure = rejected >= 3 && rejected <= tried && 2 * rejected >= tried;
    if (stamp < cooldown_until || support >= 6 || !m.inconsistent(sigma) ||
        (!gate_failure && (tried || support >= 3))) {
        consecutive = 0;
        return Eigen::Vector3d::Zero();
    }
    if (consecutive == 0 || (m.disagreement - reference).norm() > 0.30 * reference.norm()) {
        reference = m.disagreement;
        consecutive = gate_failure ? 1 : 0;
        support_sum = support;
        rejected_frames = gate_failure;
        return Eigen::Vector3d::Zero();
    }
    support_sum += support;
    rejected_frames += gate_failure;
    if (++consecutive < 3)
        return Eigen::Vector3d::Zero();
    consecutive = 0;
    if (support_sum >= 9 || rejected_frames < 2)
        return Eigen::Vector3d::Zero();
    cooldown_until = stamp + 0.33;
    return std::min(0.6, m.disagreement.norm() * 0.5) * m.disagreement.normalized();
}

bool VelocityRecovery::confirm_slow(double stamp, const StereoDisplacement& m, double sigma, int tried,
                                    int rejected, int support) {
    // At a stop most short tracks can fail triangulation before reaching the
    // chi-square gate. Require persistent, spatially distributed stereo evidence
    // and a consistent signed velocity residual, not just weak visual support.
    if (!std::isfinite(stamp) || stamp < cooldown_until || support < 0 || support > 1 || tried < 6 ||
        rejected < 1 || rejected > 2 || !m.inconsistent(sigma) || m.velocity.norm() >= .20 ||
        m.disagreement.norm() <= .60) {
        slow_frames = 0;
        return false;
    }
    if (slow_frames == 0 || stamp <= last_slow || stamp - last_slow > .05 ||
        (m.disagreement - slow_reference).norm() > .25 * slow_reference.norm()) {
        slow_frames = 0;
        slow_reference = m.disagreement;
    }
    last_slow = stamp;
    slow_frames = std::min(5, slow_frames + 1);
    if (slow_frames < 5 || support != 0)
        return false;
    consecutive = slow_frames = 0;
    cooldown_until = stamp + .33;
    return true;
}
} // namespace xingji::fusion
