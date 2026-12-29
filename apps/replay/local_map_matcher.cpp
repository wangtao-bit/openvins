#include "xingji/replay/local_map_matcher.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/video/tracking.hpp>
#include <algorithm>
#include <cmath>

namespace xingji::replay {
namespace {
using namespace cv;
constexpr int min_points = 70;

bool close_rotation(const Matx33d& R, double degrees) {
    return trace(R) >= 1 + 2 * std::cos(degrees * CV_PI / 180);
}

std::vector<uchar> refine(const Mat& from, const Mat& to, const std::vector<Point2f>& src,
                          std::vector<Point2f>& dst, bool stereo) {
    const auto seed = dst;
    auto back = src;
    const int width = stereo ? 17 : 13, levels = stereo ? 3 : 1;
    const TermCriteria stop(TermCriteria::COUNT | TermCriteria::EPS, 25, 0.01);
    std::vector<uchar> ok, reverse;
    std::vector<float> error;
    calcOpticalFlowPyrLK(from, to, src, dst, ok, error, Size(width, width), levels, stop,
                         OPTFLOW_USE_INITIAL_FLOW);
    calcOpticalFlowPyrLK(to, from, dst, back, reverse, noArray(), Size(width, width), levels, stop,
                         OPTFLOW_USE_INITIAL_FLOW);
    for (size_t i = 0; i < src.size(); ++i) {
        ok[i] = ok[i] && reverse[i] && dst[i].x >= 0 && dst[i].y >= 0 && dst[i].x < to.cols &&
                dst[i].y < to.rows && error[i] < (stereo ? 19 : 22) &&
                norm(back[i] - src[i]) < (stereo ? 0.8 : 0.75) && (stereo || norm(dst[i] - seed[i]) < 4);
    }
    return ok;
}

bool projects(const Vec3d& p, Point2f uv, const Matx33d& K) {
    return p[2] > 0.55 && p[2] < 7 &&
           std::hypot(K(0, 0) * (p[0] / p[2] - uv.x), K(1, 1) * (p[1] / p[2] - uv.y)) < 0.5;
}

struct Fit {
    Matx33d R;
    Vec3d t;
    int inliers = 0;
};

// Require a well-spread, non-collinear consensus at multiple depths, not
// just a large count of appearances of a single corner at different scales.
Fit solve(const StereoRig& rig, const std::vector<Point3d>& points, const std::vector<Point2f>& uv) {
    Vec3d rotation, translation;
    std::vector<int> ids;
    if (uv.size() < min_points ||
        !solvePnPRansac(points, uv, rig.K[0], rig.D[0], rotation, translation, false, 300, 2.2, 0.999, ids,
                        SOLVEPNP_EPNP) ||
        ids.size() < min_points || 10 * ids.size() < 7 * uv.size())
        return {};
    std::vector<Point3d> X;
    std::vector<Point2d> image;
    std::vector<double> depth;
    Vec2d mean(0, 0);
    Matx22d covariance = Matx22d::zeros();
    for (int i : ids) {
        X.push_back(points[i]);
        image.emplace_back(uv[i]);
        depth.push_back(points[i].z);
        const Vec2d v(uv[i].x, uv[i].y);
        mean += v;
        covariance += v * v.t();
    }
    mean *= 1.0 / ids.size();
    covariance = covariance * (1.0 / ids.size()) - mean * mean.t();
    std::sort(depth.begin(), depth.end());
    const double spread2 = trace(covariance);
    if (!(spread2 >= 65 * 65 && determinant(covariance) >= 0.025 * spread2 * spread2 &&
          depth[4 * depth.size() / 5] > 1.1 * depth[depth.size() / 5]))
        return {};

    solvePnPRefineLM(X, image, rig.K[0], rig.D[0], rotation, translation);
    Matx33d R;
    Rodrigues(rotation, R);
    std::vector<Point2d> predicted;
    projectPoints(X, rotation, translation, rig.K[0], rig.D[0], predicted);
    std::vector<double> errors;
    for (size_t i = 0; i < X.size(); ++i) {
        const double e = norm(predicted[i] - image[i]);
        if (!std::isfinite(e) || !((R * Vec3d(X[i]) + translation)[2] > 0))
            return {};
        errors.push_back(e);
    }
    auto mid = errors.begin() + errors.size() / 2;
    std::nth_element(errors.begin(), mid, errors.end());
    if (*mid > 0.8)
        return {};
    return {R, translation, int(ids.size())};
}
} // namespace

bool LocalMapMatcher::prepare(Frame& f) const {
    if (f.right.empty())
        return f.valid >= min_points;
    std::vector<cv::KeyPoint> keys;
    auto orb = cv::ORB::create(1200);
    orb->setFastThreshold(10);
    orb->detectAndCompute(f.left, cv::noArray(), keys, f.descriptors);
    if (keys.size() < min_points) {
        f.right.release();
        return false;
    }
    cv::KeyPoint::convert(keys, f.pixels);
    std::vector<Point2f> x, y;
    undistortPoints(f.pixels, x, rig.K[0], rig.D[0]);
    // Seed LK by projecting a nominal 2.5 m point through the raw stereo rig.
    std::vector<Point3f> seeds;
    for (const auto& p : x)
        seeds.emplace_back(2.5f * p.x, 2.5f * p.y, 2.5f);
    std::vector<Point2f> right;
    projectPoints(seeds, rig.R_rl, rig.t_rl, rig.K[1], rig.D[1], right);
    const auto ok = refine(f.left, f.right, f.pixels, right, true);
    f.right.release();
    undistortPoints(right, y, rig.K[1], rig.D[1]);
    Matx34d P;
    for (int j = 0; j < 3; ++j) {
        for (int k = 0; k < 3; ++k)
            P(j, k) = rig.R_rl(j, k);
        P(j, 3) = rig.t_rl[j];
    }
    Mat h;
    triangulatePoints(Matx34d::eye(), P, x, y, h);
    f.points.resize(keys.size());
    for (size_t i = 0; i < keys.size(); ++i) {
        if (!ok[i] || !(std::abs(h.at<float>(3, i)) > 1e-8))
            continue;
        const Vec3d p = Vec3d(h.at<float>(0, i), h.at<float>(1, i), h.at<float>(2, i)) / h.at<float>(3, i);
        if (projects(p, x[i], rig.K[0]) && projects(rig.R_rl * p + rig.t_rl, y[i], rig.K[1])) {
            f.points[i] = Point3d(p);
            ++f.valid;
        }
    }
    return f.valid >= min_points;
}

int LocalMapMatcher::match(const Frame& a, const Frame& b, Vec3d& offset) const {
    BFMatcher matcher(NORM_HAMMING);
    std::vector<std::vector<DMatch>> forward;
    std::vector<DMatch> reverse;
    matcher.knnMatch(a.descriptors, b.descriptors, forward, 2);
    matcher.match(b.descriptors, a.descriptors, reverse);
    std::vector<DMatch> pairs;
    for (const auto& m : forward) {
        if (m.size() == 2 && m[0].distance < 0.78 * m[1].distance &&
            reverse[m[0].trainIdx].trainIdx == m[0].queryIdx)
            pairs.push_back(m[0]);
    }
    auto estimate = [&](const Frame& src, const Frame& dst, bool backward) -> Fit {
        std::vector<Point2f> p, q;
        std::vector<Point3d> X;
        for (const auto& m : pairs) {
            const int i = backward ? m.trainIdx : m.queryIdx, j = backward ? m.queryIdx : m.trainIdx;
            if (src.points[i].z <= 0)
                continue;
            p.push_back(src.pixels[i]);
            q.push_back(dst.pixels[j]);
            X.push_back(src.points[i]);
        }
        if (p.size() < min_points)
            return {};
        const auto ok = refine(src.left, dst.left, p, q, false);
        size_t n = 0;
        for (size_t i = 0; i < p.size(); ++i)
            if (ok[i]) {
                X[n] = X[i];
                q[n++] = q[i];
            }
        X.resize(n);
        q.resize(n);
        return solve(rig, X, q);
    };
    const Fit f = estimate(a, b, false);
    if (!f.inliers)
        return 0;
    const Fit r = estimate(b, a, true);
    const Matx33d predicted = rig.R_ci * b.pose.R_wi.t() * a.pose.R_wi * rig.R_ci.t();
    if (!r.inliers || !close_rotation(f.R * r.R, 0.35) || !close_rotation(f.R * predicted.t(), 3) ||
        !close_rotation(r.R * predicted, 3))
        return 0;
    // PnP transforms points, not camera centres. Transform both estimates of
    // the current IMU origin into the historical IMU frame, including lever arm.
    const Vec3d df = rig.R_ci.t() * (f.R.t() * (rig.t_ci - f.t) - rig.t_ci);
    const Vec3d db = rig.R_ci.t() * (r.R * rig.t_ci + r.t - rig.t_ci);
    if (!(norm(df - db) < 0.02))
        return 0;
    offset = a.pose.p + a.pose.R_wi * (0.5 * (df + db)) - b.pose.p;
    return std::min(f.inliers, r.inliers);
}

MapUpdate MapCorrection::hold(const char* reason) {
    last_match = -1;
    target.reset();
    return {shift, 0, reason};
}

MapUpdate MapCorrection::advance(double time, double dt,
                                 const std::optional<std::vector<Vec3d>>& observations) {
    if (!(dt > 0 && dt <= 0.1) || !std::isfinite(time))
        return hold("gap");
    if (last_match >= 0 && !(time > last_match && time - last_match <= 0.27))
        hold("expired");
    if (observations) {
        const auto& offsets = *observations;
        if (offsets.size() < 2)
            return hold("insufficient_matches");
        Vec3d mean(0, 0, 0);
        for (size_t i = 0; i < offsets.size(); ++i) {
            if (!(norm(offsets[i]) <= 0.15))
                return hold("large_offset");
            for (size_t j = 0; j < i; ++j)
                if (!(norm(offsets[i] - offsets[j]) < 0.03))
                    return hold("anchor_conflict");
            mean += offsets[i];
        }
        mean *= 1.0 / offsets.size();
        const bool confirmed = last_match >= 0 && norm(mean - previous) < 0.03;
        target.reset();
        // The two matches reuse the same anchors. Give the original odometry
        // one vote and each time sample one, without feeding back our last step.
        if (confirmed)
            target = (prior + mean + previous) / 3.0;
        previous = mean;
        last_match = time;
        if (!confirmed)
            return {shift, 0, "confirming"};
    }
    if (!target)
        return {shift, 0, "waiting"};
    const Vec3d delta = *target - shift;
    const double distance = norm(delta);
    if (distance < 0.001)
        return {shift, 0, "aligned"};
    const double step = std::min({distance, 0.005, 0.08 * dt});
    shift += delta * (step / distance);
    return {shift, step, "correcting"};
}

MapUpdate LocalMapMatcher::update(MapPose pose, double gyro, double speed, bool stopped, bool visible,
                                  const Mat& left, const Mat& right) {
    const double t = pose.time, dt = t - last_frame;
    if (last_frame >= 0 && !(dt > 0 && dt <= 0.1)) {
        anchors.clear();
        last_fast = last_sample = -1;
        correction.hold("gap");
    }
    last_frame = t;
    if (last_fast >= 0 && t - last_fast > 4) {
        anchors.clear();
        last_fast = last_sample = -1;
    }
    if (gyro > 4) {
        if (last_fast < 0)
            correction.beginEpisode();
        last_fast = t;
        return correction.hold("fast");
    }
    if (!visible || left.empty() || right.empty())
        return correction.hold("no_stereo");
    if (last_fast < 0) {
        // Keep a bounded cache of immutable images. No ORB or PnP on ordinary runs.
        while (!anchors.empty() && t - anchors.front().pose.time > 2)
            anchors.pop_front();
        if ((stopped || gyro < 0.9) && (anchors.empty() || t - anchors.back().pose.time >= 0.095)) {
            pose.p += correction.offset();
            anchors.push_back({pose, left.clone(), right.clone()});
            if (anchors.size() > 4)
                anchors.pop_front();
        }
        return correction.hold("idle");
    }
    if (stopped || (gyro < 0.08 && speed < 0.03))
        return correction.hold("stationary");
    if (!(gyro < 1.0 && t - last_fast >= 0.2))
        return correction.hold("settling");
    if (anchors.size() < 2 || t - anchors.back().pose.time > 12)
        return correction.hold("no_history");
    if (!countNonZero(left) || !countNonZero(right))
        return correction.hold("no_stereo");
    if (last_sample >= 0 && t - last_sample < 0.19)
        return correction.advance(t, dt, std::nullopt);
    last_sample = t;
    // Do not let map RANSAC perturb the tracker's random sequence.
    const auto rng_state = theRNG().state;
    Frame current{pose, left, right};
    std::vector<Vec3d> offsets;
    int minimum = 0;
    if (prepare(current)) {
        for (auto& anchor : anchors) {
            if (!close_rotation(pose.R_wi.t() * anchor.pose.R_wi, 20) || !prepare(anchor))
                continue;
            Vec3d offset;
            const int n = match(anchor, current, offset);
            if (!n)
                continue;
            offsets.push_back(offset);
            minimum = minimum ? std::min(minimum, n) : n;
        }
    }
    theRNG().state = rng_state;
    auto result = correction.advance(t, dt, offsets);
    result.accepted = int(offsets.size());
    result.min_inliers = minimum;
    return result;
}
} // namespace xingji::replay
