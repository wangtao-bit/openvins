// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/motion/local_pose_tracker.hpp"
#include "xingji/motion/recovery_corners.hpp"
#include "xingji/tracking/gray_pyramid.hpp"
#include "xingji/tracking/sparse_flow.hpp"
#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/support/console_language.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace xingji::fusion {
namespace {
using namespace cv;
using Rig = LocalPoseTracker::Rig;
using Pixels = std::vector<Point2f>;
using Points = std::vector<Point3d>;
using Pyramid = std::vector<Mat>;
constexpr int anchor_minimum = 16;
const Size patch(17, 17);

std::vector<uchar> follow(const Pyramid& a, const Pyramid& b, const Pixels& x, Pixels& y, int levels) {
    auto back = x;
    std::vector<uchar> ok, rev;
    std::vector<float> err;
    const TermCriteria criteria(TermCriteria::COUNT | TermCriteria::EPS, 18, .02);
    xingji::sensing::detail::sparse_flow(a, b, x, y, ok, err, patch, levels, criteria,
                                         OPTFLOW_USE_INITIAL_FLOW);
    xingji::sensing::detail::sparse_flow(b, a, y, back, rev, noArray(), patch, levels, criteria,
                                         OPTFLOW_USE_INITIAL_FLOW);
    for (size_t i = 0; i < x.size(); ++i) {
        const Point2f p = y[i];
        ok[i] = ok[i] && rev[i] && err[i] < 24 && norm(back[i] - x[i]) < .65 && p.x >= 8 && p.y >= 8 &&
                p.x < b[0].cols - 8 && p.y < b[0].rows - 8;
    }
    return ok;
}

// Gyro maps the current camera into the previous camera. For each
// correspondence the normal of the two bearing rays is perpendicular
// to the translation. No stereo depths or motion scale are inferred.
struct Flow {
    Vec3d direction{};
    int tracked = 0, inliers = 0, cells = 0;
    double spread = 0, median = 0, angle = 0;
};
Flow bearingFlow(const Rig& rig, const Mat& prev, const Mat& image, const Matx33d& gyro, Vec3d expected) {
    Flow result;
    Pixels pixels;
    goodFeaturesToTrack(prev, pixels, 240, .002, 10, noArray(), 5);
    if (pixels.size() < 12)
        return result;
    Pixels rays, initial;
    undistortPoints(pixels, rays, rig.K[0], rig.D[0]);
    Points seed;
    for (auto x : rays)
        seed.push_back(Point3d(gyro.t() * Vec3d(x.x, x.y, 1.)));
    std::vector<Point2d> projected;
    projectPoints(seed, Vec3d(), Vec3d(), rig.K[0], rig.D[0], projected);
    initial.assign(projected.begin(), projected.end());
    Pyramid l, r;
    xingji::sensing::detail::gray_pyramid(prev, l, patch, 3);
    xingji::sensing::detail::gray_pyramid(image, r, patch, 3);
    const auto ok = follow(l, r, pixels, initial, 3);
    Pixels end;
    undistortPoints(initial, end, rig.K[0], rig.D[0]);
    struct Line {
        Vec3d a, n;
        int cell;
    };
    std::vector<Line> lines;
    for (size_t i = 0; i < pixels.size(); ++i) {
        if (!ok[i])
            continue;
        ++result.tracked;
        Vec3d a = normalize(Vec3d(rays[i].x, rays[i].y, 1.));
        Vec3d b = normalize(gyro * Vec3d(end[i].x, end[i].y, 1.));
        Vec3d n = a.cross(b);
        if (!(norm(n) >= .012 && norm(n) <= .42 && a.dot(b) > 0))
            continue;
        lines.push_back({a, n, 4 * int(3 * pixels[i].y / prev.rows) + int(4 * pixels[i].x / prev.cols)});
    }
    if (lines.size() < 12)
        return result;
    expected = normalize(expected);
    Vec3d dir = expected;
    auto err = [](const Line& f, const Vec3d& d) {
        return std::abs(f.n.dot(d)) / std::max(.12, norm(f.a.cross(d)));
    };
    // Iteratively downweight inconsistent epipolar planes. Use the
    // predicted motion for initialization and sign, never as a match.
    for (double width : {.022, .012, .007, .005}) {
        Matx33d H = Matx33d::zeros();
        for (auto& f : lines) {
            const double e = err(f, dir) / width;
            const double s = std::max(.12, norm(f.a.cross(dir)));
            const Vec3d v = f.n / (s * (1 + e * e));
            H += v * v.t();
        }
        Vec3d eval;
        Matx33d V;
        if (!eigen(H, eval, V) || !(eval[1] > 1.e-6))
            return result;
        result.spread = eval[1] / eval[0];
        dir = Vec3d(V(2, 0), V(2, 1), V(2, 2));
        if (dir.dot(expected) < 0)
            dir = -dir;
    }
    // A point in front of both cameras must flow away from the
    // translation direction after removing camera rotation.
    std::vector<double> residuals;
    std::array<bool, 12> grid{};
    for (auto& f : lines) {
        const double e = err(f, dir);
        if (!(e <= .008 && f.n.dot(dir.cross(f.a)) > 0))
            continue;
        residuals.push_back(e);
        grid[f.cell] = true;
    }
    result.inliers = residuals.size();
    result.cells = std::count(grid.begin(), grid.end(), true);
    result.direction = dir;
    result.angle = norm(dir - expected);
    if (!residuals.empty()) {
        std::sort(residuals.begin(), residuals.end());
        result.median = residuals[residuals.size() / 2];
    }
    return result;
}

Vec3d limited(const Vec3d& v, double max_norm) {
    const double n = norm(v);
    return n > max_norm ? v * (max_norm / n) : v;
}

// Stereo rays are not assumed to be parallel or rectified. Solve for the
// closest point and reject weak parallax and poor two-eye reprojection.
Points depths(const Rig& rig, const Pyramid& a, const Pyramid& b, const Pixels& x, bool adjacent,
              bool revisit = false) {
    Pixels u, v, y;
    undistortPoints(x, u, rig.K[0], rig.D[0]);
    std::vector<Point3f> seeds;
    for (auto p : u)
        seeds.emplace_back(3 * p.x, 3 * p.y, 3);
    projectPoints(seeds, rig.R_rl, rig.t_rl, rig.K[1], rig.D[1], y);
    auto ok = follow(a, b, x, y, adjacent ? 3 : 2);
    undistortPoints(y, v, rig.K[1], rig.D[1]);
    Points out(x.size());
    for (size_t k = 0; k < x.size(); ++k) {
        if (!ok[k])
            continue;
        const Vec3d ray(u[k].x, u[k].y, 1.), r(v[k].x, v[k].y, 1.);
        const Vec3d l = rig.R_rl * ray, n = l.cross(r);
        const double den = n.dot(n);
        if (!(den > 1e-8))
            continue;
        const double z = r.cross(rig.t_rl).dot(n) / den;
        const Vec3d p = z * l + rig.t_rl;
        if (!(z > (revisit ? .55 : 1.5) && z < 14 && p[2] > .1))
            continue;
        const double dx = (p[0] / p[2] - r[0]) * rig.K[1](0, 0), dy = (p[1] / p[2] - r[1]) * rig.K[1](1, 1);
        if (dx * dx + dy * dy < .75 * .75)
            out[k] = Point3d(ray * z);
    }
    return out;
}

struct Fit {
    Matx33d R;
    Vec3d t;
    std::vector<Point2d> projected;
};
bool solve(const Rig& rig, const Points& x, const Pixels& y, Fit& result, int minimum) {
    Vec3d r;
    std::vector<int> ids;
    if (!solvePnPRansac(x, y, rig.K[0], rig.D[0], r, result.t, false, 80, 1.5, .999, ids, SOLVEPNP_EPNP) ||
        ids.size() < minimum || ids.size() * 5 < x.size() * 3)
        return false;
    Points pts;
    std::vector<Point2d> obs;
    for (int i : ids) {
        pts.push_back(x[i]);
        obs.push_back(y[i]);
    }
    solvePnPRefineLM(pts, obs, rig.K[0], rig.D[0], r, result.t);
    Rodrigues(r, result.R);
    projectPoints(x, r, result.t, rig.K[0], rig.D[0], result.projected);
    return checkRange(result.R) && checkRange(result.t);
}

bool near_identity(const Matx33d& a, double angle) {
    return trace(a) >= 1. + 2. * std::cos(angle);
}
} // namespace
using namespace cv;

LocalPoseTracker::Rig LocalPoseTracker::recovery_pair(const Rig& rig, Mat& left, Mat& right) {
    if (left.cols < 1280 || left.rows < 640 || left.size() != right.size() || left.cols % 2 || left.rows % 2)
        return rig;
    // INTER_AREA averages two pixel centres. Distortion and metric baseline stay fixed.
    const Matx33d scale(.5, 0, -.25, 0, .5, -.25, 0, 0, 1);
    Rig result = rig;
    for (auto& K : result.K)
        K = scale * K;
    resize(left, left, {}, .5, .5, INTER_AREA);
    resize(right, right, {}, .5, .5, INTER_AREA);
    return result;
}

void LocalPoseTracker::reset() {
    current = {};
    coarse_detection = compact = false;
    anchor = {};
    shift = {};
    speed_envelope = 0;
    active_until = -1;
    recent_left.clear();
    recent_right.clear();
}

void LocalPoseTracker::start(const Output& origin, const Rig& rig, const Matx33d& R_wi, const Pyramid& left,
                             const Pyramid& right) {
    anchor = {};
    const int minimum = adjacent ? 12 : anchor_minimum;
    Pixels corners;
    const int count = revisit ? (compact ? 180 : 400) : (compact ? 96 : (adjacent ? 280 : 240));
    const double quality = revisit ? .004 : .005;
    const double spacing = revisit ? 14 : 11;
    if (coarse_detection)
        recovery_corners(left[0], corners, count, spacing, &left, quality);
    else
        goodFeaturesToTrack(left[0], corners, count, quality, spacing, noArray(), 5);
    if (corners.size() < minimum)
        return;
    const auto cloud = depths(rig, left, right, corners, adjacent || revisit, revisit);
    for (size_t i = 0; i < corners.size(); ++i) {
        if (cloud[i].z <= 0)
            continue;
        anchor.points.push_back(cloud[i]);
        anchor.pixels.push_back(corners[i]);
    }
    if (anchor.points.size() < minimum)
        return;
    anchor.stamp = origin.stamp;
    anchor.position = origin.position;
    anchor.R_wi = R_wi;
    anchor.pyramid = left;
}

bool LocalPoseTracker::measure(const Rig& rig, const Matx33d& R_wi, const Pyramid& left, const Pyramid& right,
                               Vec3d& position, Matx33d* relative) {
    const int minimum = adjacent ? 12 : anchor_minimum;
    if (anchor.pyramid.empty() || anchor.pyramid[0].size() != left[0].size())
        return false;
    // For adjacent travel, search without seeding from filter motion.
    // Check the resulting visual rotation against the gyro independently.
    const Matx33d prior = adjacent ? Matx33d::eye() : rig.R_ci * R_wi.t() * anchor.R_wi * rig.R_ci.t();
    if (!near_identity(prior, revisit ? .72 : .28))
        return false;
    std::vector<Point2d> initial;
    Vec3d translation{};
    if (revisit) {
        // Convert the current IMU pose prediction into the camera frame.
        translation = rig.t_ci - prior * rig.t_ci - rig.R_ci * R_wi.t() * (position - anchor.position);
    }
    projectPoints(anchor.points, prior, translation, rig.K[0], rig.D[0], initial);
    // At large roll/pitch, merely predicting feature centers is inadequate.
    // Align the patch appearance for optical flow only. Undo this image warp
    // before the physical stereo depth and PnP checks on the original images.
    const bool align = revisit && !near_identity(prior, .18);
    Pyramid aligned;
    Matx33d H;
    if (align) {
        H = rig.K[0] * prior * rig.K[0].inv();
        Mat image;
        warpPerspective(left[0], image, H, left[0].size(), INTER_LINEAR | WARP_INVERSE_MAP);
        xingji::sensing::detail::gray_pyramid(image, aligned, patch, 3);
        perspectiveTransform(initial, initial, H.inv());
    }
    Pixels tracked(initial.begin(), initial.end());
    auto ok =
        follow(anchor.pyramid, align ? aligned : left, anchor.pixels, tracked, adjacent || revisit ? 3 : 2);
    if (align)
        perspectiveTransform(tracked, tracked, H);
    Pixels xy;
    std::vector<int> indices;
    for (size_t i = 0; i < ok.size(); ++i) {
        if (ok[i] && (!align || (tracked[i].x >= 8 && tracked[i].y >= 8 && tracked[i].x < left[0].cols - 8 &&
                                 tracked[i].y < left[0].rows - 8))) {
            xy.push_back(tracked[i]);
            indices.push_back(int(i));
        }
    }
    if (xy.size() < minimum)
        return false;
    const auto cloud = depths(rig, left, right, xy, adjacent || revisit, revisit);
    Points A, B;
    Pixels a, b;
    for (size_t k = 0; k < xy.size(); ++k) {
        if (cloud[k].z <= 0)
            continue;
        A.push_back(anchor.points[indices[k]]);
        a.push_back(anchor.pixels[indices[k]]);
        B.push_back(cloud[k]);
        b.push_back(xy[k]);
    }
    Fit f, g;
    if (A.size() < minimum || !solve(rig, A, b, f, minimum) || !solve(rig, B, a, g, minimum) ||
        !near_identity(g.R * f.R, adjacent || revisit ? .012 : .009) ||
        (!adjacent && !near_identity(f.R * prior.t(), revisit ? .055 : .025)) ||
        norm(g.R * f.t + g.t) > (adjacent ? .065 : .035))
        return false;
    std::array<bool, 12> cells{};
    std::vector<double> errors;
    Vec2d center{};
    Matx22d scatter = Matx22d::zeros();
    for (size_t i = 0; i < A.size(); ++i) {
        double err = std::max(norm(f.projected[i] - Point2d(b[i])), norm(g.projected[i] - Point2d(a[i])));
        if (!(err < (revisit ? 2. : 1.6)))
            continue;
        cells[4 * int(b[i].y * 3 / left[0].rows) + int(b[i].x * 4 / left[0].cols)] = true;
        if (revisit) {
            const Vec2d xy(b[i].x / left[0].cols, b[i].y / left[0].rows);
            center += xy;
            scatter += xy * xy.t();
        }
        errors.push_back(err);
    }
    if (errors.size() < minimum || errors.size() * 5 < A.size() * 3 ||
        std::count(cells.begin(), cells.end(), true) < (revisit ? 3 : 5))
        return false;
    if (revisit) {
        // Reject features confined to a small patch or one line.
        center *= 1. / errors.size();
        scatter = scatter * (1. / errors.size()) - center * center.t();
        const double spread = trace(scatter);
        if (!(spread > .004 && determinant(scatter) > .02 * spread * spread))
            return false;
    }
    auto mid = errors.begin() + errors.size() / 2;
    std::nth_element(errors.begin(), mid, errors.end());
    if (!(*mid < (revisit ? 1.05 : .8)))
        return false;
    // Convert both camera motions to the IMU origin before averaging.
    const Vec3d delta = .5 * (f.R.t() * (rig.t_ci - f.t) + g.R * rig.t_ci + g.t) - rig.t_ci;
    position = anchor.position + anchor.R_wi * rig.R_ci.t() * delta;
    if (relative)
        *relative = rig.R_ci.t() * f.R.t() * rig.R_ci;
    current.inliers = int(errors.size());
    return checkRange(position);
}

const LocalPoseTracker::Output& LocalPoseTracker::update(const Rig& rig, double stamp, const Matx33d& R_wi,
                                                         const Vec3d& p, double speed, const Mat& left,
                                                         const Mat& right) {
    const auto begin = getTickCount();
    if (!(stamp >= 0) || !std::isfinite(stamp) || !checkRange(p) || !checkRange(R_wi)) {
        reset();
        return current;
    }
    if (stamp <= current.stamp)
        reset();
    const double dt = stamp - current.stamp;
    if (!(dt > 0 && dt <= .075) || !std::isfinite(speed)) {
        speed_envelope = 0;
        // The compact tracker is explicitly armed on each selected exposure.
        // A new reference must not spend its first frame resetting that request.
        if (!compact)
            active_until = -1;
        anchor = {};
        recent_left.clear();
        recent_right.clear();
    }
    const auto previous = current;
    current = {stamp, p + shift};
    // A second stereo pass is only warranted after substantial deceleration.
    // Decay the peak by 1 m/s each second. Use sensor time, not arrival time.
    // The envelope arms the search; a small *measured* step is still required.
    speed_envelope = std::isfinite(speed) ? std::max(speed, speed_envelope - dt) : 0.;
    if (speed_envelope >= 2. && speed_envelope - speed >= 1.)
        active_until = stamp + 5.;
    if (stamp >= active_until || !(speed >= 0 && speed < 6.) || left.empty() || left.size() != right.size() ||
        left.type() != CV_8UC1 || right.type() != CV_8UC1) {
        anchor = {};
        recent_left.clear();
        recent_right.clear();
        return current;
    }
    // Use raw, timestamp-matched stereo only. Preserve the offset on
    // fallback so a missing match cannot undo earlier corrections.
    Pyramid l, r;
    xingji::sensing::detail::gray_pyramid(left, l, patch, 2);
    xingji::sensing::detail::gray_pyramid(right, r, patch, 2);
    // This is a slow-motion channel. Keep the VIO increment on
    // geometric disagreement, large steps, or insufficient image coverage.
    auto try_anchor = [&] {
        current.inliers = 0;
        current.anchor_age = 0;
        if (anchor.stamp < 0 || stamp - anchor.stamp > .5)
            return false;
        Vec3d candidate;
        current.anchor_age = stamp - anchor.stamp;
        if (!measure(rig, R_wi, l, r, candidate) || norm(candidate - previous.position) > 1.5 * dt + .015)
            return false;
        current.matched = true;
        current.position = candidate;
        shift = candidate - p;
        return true;
    };
    if (!try_anchor() && !compact && anchor.stamp >= 0 && !recent_left.empty() &&
        anchor.stamp != previous.stamp) {
        // The old anchor may have left the field of view. Retry once
        // against the previous local estimate, never a future frame.
        start(previous, rig, last_rotation, recent_left, recent_right);
        try_anchor();
    }
    // In budgeted mode a failed measurement cannot trigger a second
    // full solve. Seed the next exposure instead of retrying old images.
    if (compact && anchor.stamp >= 0 && !current.matched)
        anchor = {};
    else if (!current.matched || norm(current.position - anchor.position) >= .10)
        start(current, rig, R_wi, l, r);
    last_rotation = R_wi;
    recent_left = l;
    recent_right = r;
    current.elapsed_ms = 1000. * (getTickCount() - begin) / getTickFrequency();
    return current;
}

void MotionPoseTracker::observe_bearing(const LocalPoseTracker::Rig& rig, const Sample& sample,
                                        const Matx33d& gyro, const Mat& left, double dt, Observation& obs) {
    Mat filtered;
    GaussianBlur(left, filtered, Size(5, 5), 1.);
    if (last_flow_image.size() == filtered.size() && !obs.inliers && agreements < 2) {
        // Account for motion of the camera relative to the IMU in turns.
        const Vec3d center = -(rig.R_ci.t() * rig.t_ci);
        const Vec3d velocity =
            .5 * (previous.velocity + sample.velocity) + previous.R_wi * (gyro * center - center) / dt;
        const Vec3d expected = rig.R_ci * (previous.R_wi.t() * velocity);
        const auto f = bearingFlow(rig, last_flow_image, filtered, rig.R_ci * gyro * rig.R_ci.t(), expected);
        current.flow_tracks = f.tracked;
        current.flow_inliers = f.inliers;
        current.flow_cells = f.cells;
        if (norm(velocity) > 1. && f.inliers >= 12 && f.cells >= 4 && f.spread > .05 && f.median < .005 &&
            f.angle < .45) {
            const Vec3d dir = previous.R_wi * (rig.R_ci.t() * f.direction);
            obs.transverse = limited(dir * velocity.dot(dir) - velocity, 4.);
            obs.bearing = true;
        }
    }
    last_flow_image = filtered;
}

// A correction is a world-frame offset at the original observation time.
// Keep both confirmation and expiry on sensor time, even for background work.
void MotionPoseTracker::accept_revisit(const TurnResult& match) {
    if (!match.inliers || match.reference != turn.key.anchor.stamp || norm(match.shift - turn.shift) >= .45 ||
        !(match.stamp > turn.candidate))
        return;
    corrected.turn_inliers = match.inliers;
    if (turn.candidate >= 0 && match.stamp - turn.candidate < .28 &&
        norm(match.shift - turn.proposed) < .045 && std::abs(match.yaw - turn.proposed_yaw) < .012) {
        const Vec3d target = .5 * (match.shift + turn.proposed);
        const double angle = .5 * (match.yaw + turn.proposed_yaw);
        turn.target = (norm(target - turn.shift) > .04 || norm(turn.shift) > .01) ? target : turn.shift;
        turn.target_yaw =
            (std::abs(angle - turn.yaw) > .010 || std::abs(turn.yaw) > .003) ? .5 * angle : turn.yaw;
        turn.confirmed = match.stamp;
        corrected.turn_confirmed = true;
    }
    turn.candidate = match.stamp;
    turn.proposed = match.shift;
    turn.proposed_yaw = match.yaw;
}

// Re-observe a quiet stereo keyframe after rapid, predominantly rotational
// motion. The predicted pose only seeds LK. Both directions are independently
// triangulated and solved, and two exposures must agree before moving the output.
void MotionPoseTracker::recover_turn(const LocalPoseTracker::Rig& rig, const Sample& sample,
                                     const Matx33d* gyro, double dt, const Mat& left, const Mat& right) {
    const double t = current.stamp;
    corrected = current;
    auto& key = turn.key;
    using Perf = xingji::sensing::FramePerformance;
    auto* timing = Perf::current();
    TurnResult completed;
    if (turn_job.valid() && turn_job.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        try {
            auto result = turn_job.get();
            const bool anchor = result.reference < 0;
            if (timing)
                timing->spans.push_back(
                    {anchor ? "turn_anchor_background" : "turn_match_background", result.begin, result.end});
            const double age = t - result.stamp;
            if (turn.awaiting_result && result.stamp == turn.last_check && age > 0) {
                if (anchor && age <= .15)
                    key = std::move(result.tracker);
                else if (!anchor && age <= .075)
                    completed = std::move(result);
            }
        } catch (const std::exception& e) {
            PRINT_WARNING(XINGJI_TEXT("Skipping turn observation: %s\n", "跳过转动观测：%s\n"), e.what());
        }
        turn.awaiting_result = false;
    }
    if (sample.defer_revisit)
        turn.last_backlog = t;
    const bool continuous = gyro && dt >= .01 && dt <= .05 && !left.empty() && left.size() == right.size() &&
                            left.type() == CV_8UC1 && right.type() == CV_8UC1;
    const double speed = norm(sample.velocity);
    Matx33d yaw;
    Rodrigues(Vec3d(0., 0., turn.yaw), yaw);
    const Vec3d prior_position = turn.last_position;
    const Vec3d before = turn.shift;
    if (continuous)
        turn.shift += (yaw - Matx33d::eye()) * (current.position - prior_position);
    turn.last_position = current.position;
    if (!continuous || speed >= 2. || moving >= 4 ||
        (key.anchor.stamp >= 0 &&
         (t - key.anchor.stamp > 90. || norm(current.position - key.anchor.position) > 5.))) {
        key.reset();
        turn.awaiting_result = false;
        turn.still = 0;
        turn.last_turn = turn.last_check = turn.candidate = turn.confirmed = -1;
        turn.target = turn.shift;
        turn.target_yaw = turn.yaw;
    } else {
        const bool quiet = speed < .10 && near_identity(*gyro, .25 * dt);
        turn.still = quiet ? turn.still + dt : 0.;
        if (!near_identity(*gyro, .13) && key.anchor.stamp >= 0)
            turn.last_turn = t;
        const bool eligible = key.anchor.stamp >= 0 && turn.last_turn >= 0 && t - turn.last_turn < 5. &&
                              norm(current.position - key.anchor.position) < .85 && speed < .8 &&
                              near_identity(*gyro, .26) &&
                              near_identity(sample.R_wi.t() * key.anchor.R_wi, .7);
        if (eligible && completed.inliers && completed.stamp >= turn.last_turn)
            accept_revisit(completed);

        const bool store =
            key.anchor.stamp < 0 && turn.still >= .18 && (turn.last_check < 0 || t - turn.last_check >= .5);
        const bool check =
            eligible && t - turn.last_check >= (turn.confirmed >= 0 && t - turn.confirmed < .8 ? .10 : .03);
        if ((store || check) && !sample.defer_revisit && !turn_job.valid()) {
            const auto begin = timing ? Perf::Clock::now() : Perf::Time{};
            turn.last_check = t;
            const bool compact = sample.compact_revisit;
            const bool coarse = compact || (turn.last_backlog >= 0 && t - turn.last_backlog < 1.);
            // A worker may read only the captured exposure, calibration and
            // anchor. All confirmation, invalidation and output stay ordered.
            auto work = [store, rig, left, right, compact, coarse, t, attitude = sample.R_wi,
                         rotation = yaw * sample.R_wi, position = current.position, shift = turn.shift,
                         reference = key]() mutable {
                TurnResult result;
                result.begin = Perf::Clock::now();
                result.stamp = t;
                Mat a = left, b = right;
                const auto model = compact ? LocalPoseTracker::recovery_pair(rig, a, b) : rig;
                Pyramid l, r;
                xingji::sensing::detail::gray_pyramid(a, l, patch, 3);
                xingji::sensing::detail::gray_pyramid(b, r, patch, 3);
                if (store) {
                    LocalPoseTracker::Output origin;
                    origin.stamp = t;
                    origin.position = position + shift;
                    auto& tracker = result.tracker;
                    tracker.revisit = true;
                    tracker.compact = compact;
                    tracker.coarse_detection = coarse;
                    tracker.start(origin, model, rotation, l, r);
                } else {
                    result.reference = reference.anchor.stamp;
                    Vec3d estimate = position + shift;
                    Matx33d relative;
                    if (reference.measure(model, rotation, l, r, estimate, &relative)) {
                        const Vec3d diff = estimate - position;
                        Vec3d residual;
                        Rodrigues(reference.anchor.R_wi * relative * attitude.t(), residual);
                        if (norm(diff - shift) < .45 && norm(residual) < .055) {
                            result.inliers = reference.current.inliers;
                            result.shift = diff;
                            result.yaw = residual[2];
                        }
                    }
                }
                result.end = Perf::Clock::now();
                return result;
            };
            const bool background = sample.async_revisit && left.u && right.u;
            if (background) {
                try {
                    if (!turn_worker)
                        turn_worker = std::make_unique<SingleWorker<TurnResult>>();
                    turn_job = turn_worker->submit(std::packaged_task<TurnResult()>(std::move(work)));
                    turn.awaiting_result = true;
                } catch (const std::system_error& e) {
                    PRINT_WARNING(
                        XINGJI_TEXT("Cannot queue turn observation: %s\n", "无法启动转动观测任务：%s\n"),
                        e.what());
                }
            } else {
                auto result = work();
                if (store)
                    key = std::move(result.tracker);
                else
                    accept_revisit(result);
            }
            if (timing) {
                const char* name = store ? (background ? "turn_anchor_submit" : "turn_anchor")
                                         : (background ? "turn_match_submit" : "turn_match");
                timing->spans.push_back({name, begin, Perf::Clock::now()});
            }
        }
        // Apply a short-lived target at a bounded rate. Strong rotation
        // suspends the correction, and a timing gap drops its history.
        if (turn.confirmed >= 0 && near_identity(*gyro, .26) && t - turn.confirmed < .32 && speed < .8) {
            turn.pending = Vec3d();
            turn.shift += limited(turn.target - turn.shift, .9 * dt);
            turn.yaw += std::clamp(turn.target_yaw - turn.yaw, -.10 * dt, .10 * dt);
        }
    }
    if (continuous && turn.last_turn >= 0 && t - turn.last_turn < 5. && speed < 1.5) {
        // A delayed landmark update may relocate the whole filter state.
        // Carry excess to later samples until superseded by a confirmed revisit.
        const Vec3d expected = yaw * sample.velocity * dt;
        const Vec3d step = current.position - prior_position + turn.shift - before + turn.pending;
        const Vec3d bounded =
            norm(step - expected) > .75 * dt ? expected + limited(step - expected, .75 * dt) : step;
        turn.shift += turn.pending + (bounded - step);
        turn.pending = step - bounded;
    } else if (continuous && norm(turn.pending) > 0.) {
        const Vec3d release = limited(turn.pending, .75 * dt);
        turn.shift += release;
        turn.pending -= release;
    } else {
        turn.pending = Vec3d();
    }
    corrected.position += turn.shift;
    corrected.yaw += turn.yaw;
    corrected.turn_shift = turn.shift;
    corrected.turn_yaw = turn.yaw;
}

void MotionPoseTracker::reset() {
    turn = {};
    corrected = {};
    last_flow_image.release();
    quiet_duration = 0;
    speed_error = fast_time = 0;
    vision.reset();
    current = {};
    moving = agreements = 0;
    last_match = -1;
}

const MotionPoseTracker::Output& MotionPoseTracker::update(const LocalPoseTracker::Rig& rig,
                                                           const LocalPoseTracker::Output& base,
                                                           const Sample& sample, const Matx33d* gyro,
                                                           const Mat& left, const Mat& right) {
    const auto start = getTickCount();
    Observation obs;
    const double dt = base.stamp - current.stamp;
    const double speed = norm(sample.velocity);
    // Do not extend an old anchor across an invalid exposure, a lost IMU
    // bracket, or a successful slow-motion constraint from the parent channel.
    if (moving >= 4 && gyro && dt >= .01 && dt <= .05 && !base.matched && speed > .45 && speed < 12. &&
        !left.empty() && left.size() == right.size() && left.type() == CV_8UC1 && right.type() == CV_8UC1) {
        Pyramid l, r;
        xingji::sensing::detail::gray_pyramid(left, l, patch, 3);
        xingji::sensing::detail::gray_pyramid(right, r, patch, 3);
        vision.adjacent = true;
        Matx33d R;
        if (vision.anchor.stamp == current.stamp && current.stamp >= 0 &&
            vision.measure(rig, sample.R_wi, l, r, obs.delta, &R) && near_identity(R * gyro->t(), .025) &&
            norm(obs.delta) < 8. * dt)
            obs.inliers = vision.current.inliers;
        // Express the next displacement in world axes, relative to zero.
        LocalPoseTracker::Output origin;
        origin.stamp = base.stamp;
        vision.start(origin, rig, sample.R_wi, l, r);
    } else {
        vision.reset();
    }
    current.flow_tracks = current.flow_inliers = current.flow_cells = 0;
    if (sample.robust && moving >= 4 && gyro && dt >= .01 && dt <= .05 && !base.matched && speed >= 8. &&
        !left.empty() && left.type() == CV_8UC1 && right.size() == left.size() && right.type() == CV_8UC1)
        observe_bearing(rig, sample, *gyro, left, dt, obs);
    else
        last_flow_image.release();
    integrate(base, sample, gyro, obs);
    if (sample.turn_recovery)
        recover_turn(rig, sample, gyro, dt, left, right);
    else
        corrected = {};
    current.elapsed_ms = 1000. * (getTickCount() - start) / getTickFrequency();
    corrected.elapsed_ms = current.elapsed_ms;
    return output();
}

void MotionPoseTracker::integrate(const LocalPoseTracker::Output& base, const Sample& sample,
                                  const Matx33d* gyro, const Observation& obs) {
    const double dt = base.stamp - current.stamp;
    if (current.stamp < 0 || !(dt > 0)) {
        reset();
        current.stamp = base.stamp;
        current.position = last_position = base.position;
        if (sample.robust)
            current.heading_bias = limited(sample.bias, .006);
        previous = sample;
        return;
    }
    Vec3d dp = base.position - last_position;
    current.source = Output::Base;
    current.inliers = 0;
    current.transverse_mps = 0;
    current.updating_bias = false;
    const double old_yaw = current.yaw;
    const double speed = norm(sample.velocity);
    if (!gyro || dt < .01 || dt > .05) {
        moving = agreements = 0;
        quiet_duration = 0;
    } else {
        // Update the heading channel's gyro bias only during sustained
        // low dynamics. This uses the existing filter's bias posterior;
        // it does not impose zero angular rate on the carrier.
        if (sample.robust) {
            const bool quiet = speed < .25 && norm(previous.velocity) < .25 && near_identity(*gyro, .30 * dt);
            quiet_duration = quiet ? quiet_duration + dt : 0.;
            if (quiet_duration >= .25) {
                current.heading_bias +=
                    (1. - std::exp(-dt / 3.)) * (limited(previous.bias, .006) - current.heading_bias);
                current.updating_bias = true;
            }
        }
        if (moving < 4)
            moving = (speed > 2. && norm(previous.velocity) > 2.) ? moving + 1 : 0;
        if (moving >= 4) {
            // Bound the effect of uncertain startup bias in the heading observer
            // only. Neither the EKF bias nor the calibrated gyro is modified.
            const double bias = norm(previous.bias);
            Vec3d adjustment{};
            if (sample.robust)
                adjustment = (previous.bias - current.heading_bias) * dt;
            else if (bias > .008)
                adjustment = previous.bias * ((1. - .008 / bias) * dt);
            Matx33d bias_rotation;
            Rodrigues(adjustment, bias_rotation);
            Vec3d error;
            Rodrigues(previous.R_wi * (*gyro) * bias_rotation * sample.R_wi.t(), error);
            if (norm(error) < .1)
                current.yaw = std::clamp((sample.robust ? 1. : std::exp(-dt / 180.)) * current.yaw + error[2],
                                         -.26, .26);

            // The gravity axis stays on VIO: small vertical stereo biases would
            // otherwise be integrated over the entire run.
            const Vec3d velocity = .5 * (previous.velocity + sample.velocity);
            if (base.matched || speed <= .45 || speed >= 12.) {
                agreements = 0;
            } else if (obs.inliers >= 12 && checkRange(obs.delta) && norm(obs.delta) < 8. * dt) {
                const Vec3d difference = obs.delta / dt - velocity;
                if (!agreements || base.stamp - last_match > .15 || norm(difference - velocity_error) > 1.5) {
                    agreements = 1;
                    velocity_error = difference;
                } else {
                    agreements = std::min(agreements + 1, 2);
                    velocity_error = .65 * velocity_error + .35 * difference;
                }
                last_match = base.stamp;
                // Do not admit a single large inconsistent step without confirmation.
                if (agreements >= 2 || norm(difference) < 3.) {
                    dp[0] = obs.delta[0];
                    dp[1] = obs.delta[1];
                    current.source = Output::Stereo;
                    current.inliers = obs.inliers;
                }
            } else if (agreements >= 2 && base.stamp - last_match < .5) {
                const double gain = 1. - (base.stamp - last_match) / .5;
                for (int k = 0; k < 2; ++k)
                    dp[k] += gain * ((velocity[k] + velocity_error[k]) * dt - dp[k]);
                current.source = Output::Bridge;
            } else {
                agreements = 0;
            }
            // Preserve the estimator's position updates and its along-track
            // velocity. A bearing alone cannot determine scale or height.
            if (sample.robust && current.source == Output::Base && !base.matched && speed >= 8. &&
                obs.bearing) {
                dp[0] += obs.transverse[0] * dt;
                dp[1] += obs.transverse[1] * dt;
                current.transverse_mps = norm(obs.transverse);
                current.source = Output::Bearing;
            }
        }
    }
    // Short-horizon along-track speed from IMU propagation, reconciled
    // gradually with the corrected EKF speed. Retain lateral corrections.
    current.speed_adjustment = 0;
    if (sample.adaptive && moving >= 4 && gyro && dt >= .01 && dt <= .05 && speed >= 12. &&
        norm(previous.velocity) > 11.5 && sample.propagated_speed >= 0. &&
        std::isfinite(sample.propagated_speed) && !base.matched) {
        fast_time += dt;
        // Decay stale innovations on a short time scale. When temporal
        // support is sparse, keep their history but reduce the applied gain.
        const double tau = sample.support >= 2 ? 3. : 4.5;
        const double gain = sample.support >= 2 ? .7 : .3;
        speed_error =
            std::clamp((speed_error + sample.propagated_speed - speed) * std::exp(-dt / tau), -1.5, 1.5);
        const Vec3d along = normalize(previous.velocity + sample.velocity);
        current.speed_adjustment = std::clamp(fast_time - .5, 0., 1.) * gain * speed_error;
        for (int i = 0; i < 2; ++i)
            dp[i] += along[i] * current.speed_adjustment * dt;
    } else {
        fast_time = speed_error = 0;
    }
    const double c = std::cos(old_yaw), s = std::sin(old_yaw);
    current.position += Vec3d(c * dp[0] - s * dp[1], s * dp[0] + c * dp[1], 0.);
    current.position[2] = base.position[2];
    current.stamp = base.stamp;
    last_position = base.position;
    previous = sample;
}
} // namespace xingji::fusion
