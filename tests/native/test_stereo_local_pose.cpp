// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/motion/local_pose_tracker.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

using namespace cv;
using xingji::fusion::LocalPoseTracker;

static void check(bool condition, const char* why) {
    if (!condition)
        throw std::runtime_error(why);
}

namespace xingji::fusion {
struct TravelTest {
    static void background(const LocalPoseTracker::Rig& rig, const Mat& left, const Mat& right) {
        using Tracker = MotionPoseTracker;
        const auto I = Matx33d::eye();
        Tracker tracker;
        Tracker::Sample sample{I, Vec3d(), Vec3d(), true, true};
        sample.async_revisit = true;
        auto step = [&](double t, const Matx33d* gyro) {
            tracker.current.stamp = t;
            tracker.recover_turn(rig, sample, gyro, .033, left, right);
        };
        tracker.turn.still = .17;
        step(10., &I);
        check(tracker.turn_job.valid() && tracker.turn.awaiting_result, "no background anchor");
        tracker.turn_job.wait();
        step(10.033, &I);
        check(!tracker.turn_job.valid() && !tracker.turn.awaiting_result, "anchor was not consumed");
        // Only two distinct exposures may confirm a turn, even when
        // observations are collected a camera period after dispatch.
        Matx33d spin;
        Rodrigues(Vec3d(0, 0, .2), spin);
        step(10.066, &spin);
        check(tracker.turn_job.valid(), "revisit was not scheduled");
        tracker.turn_job.wait();
        step(10.099, &I);
        check(!tracker.output().turn_confirmed && tracker.output().turn_inliers >= 16 &&
                  tracker.turn.candidate == 10.066 && tracker.turn_job.valid(),
              "first measurement was lost, retimed or confirmed too early");
        tracker.turn_job.wait();
        step(10.132, &I);
        check(tracker.output().turn_confirmed && tracker.turn.confirmed == 10.099,
              "missed consistent observations or used delivery time");
        const auto last = tracker.turn.candidate;
        Tracker::TurnResult invalid;
        invalid.stamp = 10.15;
        invalid.reference = 9.9;
        invalid.inliers = 32;
        tracker.accept_revisit(invalid);
        check(tracker.turn.candidate == last, "observation from a different anchor accepted");
        sample.defer_revisit = true;
        std::promise<Tracker::TurnResult> delayed;
        tracker.turn_job = delayed.get_future();
        tracker.turn.last_check = 10.15;
        tracker.turn.awaiting_result = true;
        invalid.reference = 10.;
        delayed.set_value(std::move(invalid));
        step(10.24, &I);
        check(tracker.turn.candidate == last && !tracker.output().turn_confirmed,
              "late observation applied after its freshness limit");
        sample.defer_revisit = false;
        // Simulate a slow worker. Neither waiting for a pose nor resetting
        // the tracker may block on an unfinished future.
        for (int action = 0; action < 3; ++action) {
            tracker.reset();
            std::promise<Tracker::TurnResult> work;
            tracker.turn_job = work.get_future();
            tracker.turn.awaiting_result = true;
            tracker.turn.last_check = 15.;
            step(15.033, action == 1 ? nullptr : &I);
            check(tracker.turn_job.valid(), "outstanding job replaced");
            if (action == 0)
                tracker.reset();
            Tracker::TurnResult stale;
            stale.stamp = 15.;
            stale.tracker.update(rig, 15., I, {}, .01, left, right);
            work.set_value(std::move(stale));
            step(action == 2 ? 15.3 : 15.066, &I);
            check(!tracker.turn_job.valid() && tracker.turn.key.output().stamp < 0,
                  "stale anchor survived reset, missing gyro or timeout");
        }
    }

    static void run() {
        MotionPoseTracker estimator;
        MotionPoseTracker::Sample sample{Matx33d::eye(), Vec3d(3, 0, 0), Vec3d()};
        LocalPoseTracker::Output base;
        base.stamp = 1.;
        const auto I = Matx33d::eye();
        auto step = [&](double dx, int n, const Matx33d* gyro, double dt = .03) {
            base.stamp += dt;
            base.position += Vec3d(.09, 0., .02);
            const auto previous = estimator.output().position;
            estimator.integrate(base, sample, gyro, {Vec3d(dx, 0, .01), n});
            check(estimator.output().position[2] == base.position[2], "changed gravity-axis position");
            return estimator.output().position - previous;
        };
        estimator.integrate(base, sample, nullptr, {});
        for (int k = 0; k < 4; ++k)
            step(0, 0, &I);
        check(std::abs(step(-.04, 30, &I)[0] - .09) < 1.e-9, "accepted isolated gross inconsistency");
        check(std::abs(step(.06, 24, &I)[0] - .06) < 1.e-9, "missed stereo step");
        check(std::abs(step(.05, 11, &I)[0] - .09) < 1.e-9, "single sample started bridge");
        step(.06, 24, &I);
        step(.06, 24, &I);
        const double coast = step(0, 0, &I)[0];
        check(coast > .06 && coast < .09, "missing decay on short measurement gap");
        for (int k = 0; k < 20; ++k)
            step(0, 0, &I);
        check(estimator.output().source == MotionPoseTracker::Output::Base, "unbounded extrapolation");
        step(.06, 24, &I);
        step(.06, 24, &I);
        base.matched = true;
        check(std::abs(step(.04, 24, &I)[0] - .09) < 1.e-9, "overrode a braking constraint");
        base.matched = false;
        check(std::abs(step(.04, 24, nullptr)[0] - .09) < 1.e-9, "used missing gyro");
        check(std::abs(step(.04, 24, &I, .07)[0] - .09) < 1.e-9, "crossed long gap");
        for (int k = 0; k < 4; ++k)
            step(0, 0, &I);
        Matx33d spin;
        Rodrigues(Vec3d(0, 0, .02), spin);
        step(0, 0, &spin);
        check(std::abs(estimator.output().yaw - .02) < 1.e-7, "yaw sign");
        auto turned = step(0, 0, &I);
        check(turned[1] > 0 && std::abs(turned[0] - .09 * std::cos(.02)) < 1.e-7,
              "wrong horizontal rotation");
        for (int k = 0; k < 50; ++k)
            step(0, 0, &spin);
        check(std::abs(estimator.output().yaw - .26) < 1.e-7, "yaw bound");
        estimator.reset();
        check(estimator.output().stamp < 0 && estimator.output().yaw == 0, "travel reset");
        // A constant speed with matching propagation must not move the scale.
        estimator.reset();
        base = {};
        base.stamp = 10.;
        sample = {I, Vec3d(16, 0, 0), Vec3d(), true, true, true, 16., 4};
        for (int i = 0; i < 70; ++i)
            step(0, 0, &I);
        check(estimator.output().speed_adjustment == 0., "false speed correction");
        sample.propagated_speed = 16.1;
        for (int i = 0; i < 30; ++i)
            step(0, 0, &I);
        check(estimator.output().speed_adjustment > 0 && estimator.output().speed_adjustment <= 1.5,
              "speed sign or bound");
        step(0, 0, nullptr);
        check(estimator.output().speed_adjustment == 0., "speed estimate crossed gyro gap");
        sample.velocity = Vec3d(2., 0., 0.);
        for (int i = 0; i < 65; ++i)
            step(0, 0, &I);
        check(estimator.output().speed_adjustment == 0., "fast observer active at low speed");
    }
};
} // namespace xingji::fusion

int main() {
    xingji::fusion::TravelTest::run();
    setNumThreads(0);
    LocalPoseTracker::Rig rig;
    rig.K[0] = rig.K[1] = Matx33d(240, 0, 160, 0, 240, 120, 0, 0, 1);
    rig.D[0] = rig.D[1] = Vec4d();
    rig.R_ci = rig.R_rl = Matx33d::eye();
    rig.t_ci = Vec3d();
    rig.t_rl = Vec3d(-.08, 0, 0);
    Mat left(240, 320, CV_8UC1), right;
    RNG(37).fill(left, RNG::UNIFORM, 0, 255);
    GaussianBlur(left, left, Size(3, 3), .9);
    // Three metres away, 6.4 pixels of stereo disparity, one pixel of
    // temporal displacement corresponds to 1.25 cm of physical translation.
    auto translate = [](const Mat& a, double dx) {
        Mat result;
        warpAffine(a, result, Matx23d(1, 0, dx, 0, 1, 0), a.size(), INTER_LINEAR, BORDER_REFLECT_101);
        return result;
    };
    right = translate(left, -6.4);
    xingji::fusion::TravelTest::background(rig, left, right);
    Mat large(640, 1280, CV_8U, Scalar(80)), small_left = large, small_right = large;
    const auto scaled = LocalPoseTracker::recovery_pair(rig, small_left, small_right);
    check(large.size() == Size(1280, 640) && small_left.size() == Size(640, 320) &&
              small_right.size() == small_left.size() && scaled.K[0](0, 0) == 120 &&
              scaled.K[1](0, 2) == 79.75 && scaled.t_rl == rig.t_rl,
          "wrong recovery calibration");
    LocalPoseTracker compact;
    int streak = 0;
    double stamp = 10.;
    for (int i = 0; i < 5; ++i) {
        const double dt = (i == 3 ? 2. : 1.) / 30.;
        stamp += dt;
        compact.request_recovery(stamp, true);
        const auto& cur = compact.update(rig, stamp, Matx33d::eye(), Vec3d(), .2, left, right);
        streak = LocalPoseTracker::confirmed_matches(streak, cur, dt, true);
        if (i == 3)
            check(!LocalPoseTracker::confirmed_matches(2, cur, dt, false), "legacy timing changed");
    }
    check(streak == 4, "lost short-gap visual recovery");
    check(!LocalPoseTracker::confirmed_matches(streak, compact.output(), .10, true), "stale observation");
    LocalPoseTracker tracker;
    auto feed = [&](double stamp, double x, double speed, const Mat& l, const Mat& r) {
        return tracker.update(rig, stamp, Matx33d::eye(), Vec3d(x, 0, 0), speed, l, r);
    };
    auto a = feed(1., 0., .1, left, right);
    check(!a.matched && a.stamp == 1., "uninitialized anchor");
    a = feed(1.03, .01, .1, left, right);
    check(!a.matched && a.position[0] == .01, "must not change ordinary motion");
    a = feed(1.06, .1, 4., left, right);
    check(!a.matched, "steady speed armed tracking");
    a = feed(1.09, .15, 1., left, right);
    check(!a.matched, "first braking frame must establish anchor");
    a = feed(1.12, .24, .2, left, right);
    check(a.matched && a.inliers >= 16 && norm(a.position - Vec3d(.15, 0, 0)) < .003,
          "stationary scene drift");
    a = feed(1.15, .33, .2, translate(left, -1.), translate(right, -1.));
    check(a.matched && norm(a.position - Vec3d(.1625, 0, 0)) < .004, "real motion was lost");
    const Vec3d expected = a.position;
    a = feed(1.18, .35, .2, left, Mat::zeros(left.size(), left.type()));
    check(!a.matched && norm(a.position - expected - Vec3d(.02, 0, 0)) < 1e-8,
          "right blackout or offset discontinuity");
    a = feed(1.21, .36, .2, left, right);
    check(!a.matched, "accepted a black reference");
    a = feed(1.33, .4, .2, left, right);
    check(!a.matched && a.anchor_age == 0, "gap kept stale anchor");
    a = feed(1.36, .43, .2, left, right);
    check(!a.matched, "gap kept peak speed");
    tracker.reset();
    check(tracker.output().stamp < 0, "reset retained output");
    a = feed(1.4, .8, 5., left, right);
    check(!a.matched && a.position[0] == .8, "reset retained correction");
    a = feed(1.2, .9, .1, left, right);
    check(!a.matched && a.position[0] == .9, "backward time");
    a = feed(1.23, 1., .1, left, right);
    check(!a.matched, "reordered input kept old speed");
    check(feed(NAN, .5, .2, left, right).stamp < 0, "invalid time");
    // Weak contrast, a forward optical expansion and a simultaneous
    // camera rotation. The injected lateral velocity is spurious.
    xingji::fusion::MotionPoseTracker fast;
    using Travel = xingji::fusion::MotionPoseTracker;
    const Matx33d I = Matx33d::eye();
    Mat dim;
    left.convertTo(dim, CV_8U, .28, 5.);
    Matx33d turn;
    Rodrigues(Vec3d(.01, -.025, .02), turn);
    Mat zoom;
    const Matx33d plane(1., 0., 0., 0., 1., 0., 0., 0., .92);
    warpPerspective(dim, zoom, rig.K[0] * turn.t() * plane * rig.K[0].inv(), dim.size());
    Travel::Sample sample{I, Vec3d(2., 0., 14.), Vec3d(), true};
    LocalPoseTracker::Output base;
    base.stamp = 2.;
    auto step = [&](const Mat& image, const Matx33d* gyro, double dt = .03) {
        base.stamp += dt;
        base.position += sample.velocity * dt;
        return fast.update(rig, base, sample, gyro, image, right);
    };
    for (int j = 0; j < 6; ++j)
        step(dim, &I);
    sample.R_wi = turn;
    auto result = step(zoom, &turn);
    check(result.source == Travel::Output::Bearing && result.flow_inliers >= 12 && result.flow_cells >= 4,
          "lost gyro-compensated expansion");
    check(std::abs(base.position[0] - result.position[0] - .06) < .012 &&
              result.position[2] == base.position[2],
          "wrong lateral correction or height");
    check(step(dim, nullptr).source == Travel::Output::Base && step(zoom, &turn).flow_tracks == 0,
          "stale bearing after gyro gap");
    fast.reset();
    sample.R_wi = I;
    for (int j = 0; j < 6; ++j)
        step(dim, &I);
    Mat rotated;
    warpPerspective(dim, rotated, rig.K[0] * turn.t() * rig.K[0].inv(), dim.size());
    sample.R_wi = turn;
    check(step(rotated, &turn).source == Travel::Output::Base, "pure rotation yielded a translation");
    Mat dark = Mat::zeros(dim.size(), dim.type());
    check(step(dark, &I).source == Travel::Output::Base && step(dark, &I).flow_tracks == 0,
          "blackout produced evidence");
    fast.reset();
    sample.R_wi = I;
    sample.velocity = Vec3d();
    sample.bias = Vec3d(.04, 0, 0);
    check(std::abs(step(dark, &I).heading_bias[0] - .006) < 1.e-9, "startup bias bound");
    sample.bias = Vec3d(.002, 0, 0);
    for (int j = 0; j < 8; ++j)
        check(!step(dark, &I).updating_bias, "premature quiet update");
    check(!step(dark, &turn).updating_bias, "turn admitted as quiet");
    for (int j = 0; j < 8; ++j)
        check(!step(dark, &I).updating_bias, "quiet timer crossed a turn");
    for (int j = 0; j < 300; ++j)
        result = step(dark, &I);
    check(result.updating_bias && std::abs(result.heading_bias[0] - .002) < .00025,
          "quiet bias did not converge");
    sample.velocity = {3, 0, 0};
    sample.bias = {.02, 0, 0};
    const auto held = result.heading_bias;
    for (int j = 0; j < 20; ++j)
        result = step(dark, &I);
    check(!result.updating_bias && result.heading_bias == held, "motion contaminated bias");
    fast.reset();
    check(fast.output().heading_bias == Vec3d(), "bias survived reset");
    // A physically stationary stereo view, with an erroneous translation
    // and yaw in the input pose after a turn. One match is not sufficient.
    sample = {I, Vec3d(), Vec3d(), true, true};
    base = {};
    base.stamp = 10;
    for (int j = 0; j < 10; ++j)
        step(left, &I);
    Matx33d spin;
    Rodrigues(Vec3d(0, 0, .20), spin);
    sample.R_wi = spin;
    step(dark, &spin);
    const auto undo = spin.t();
    Rodrigues(Vec3d(0, 0, .018), sample.R_wi);
    base.position = {0.09, 0, 0};
    // Let the simulated delayed state jump propagate with no valid
    // visual observations, then present the original stereo pair.
    for (int k = 0; k < 6; ++k) {
        const auto prev = fast.output().position;
        const auto during = step(dark, &I);
        check(!during.turn_confirmed && !during.turn_inliers &&
                  norm(during.position - prev) <= .75 * .03 + 1.e-8,
              "blackout yielded visual evidence or a pose jump");
    }
    result = step(left, &undo, .035);
    check(!result.turn_confirmed && result.turn_inliers >= 16, "expected a single unconfirmed return");
    check(result.turn_yaw == 0 && norm(result.turn_shift) < 1e-10, "corrected an unconfirmed return");
    sample.defer_revisit = true;
    result = step(left, &I, .035);
    check(!result.turn_confirmed && !result.turn_inliers, "ran an optional search under load");
    sample.defer_revisit = false;
    result = step(left, &I, .035);
    check(result.turn_confirmed && result.turn_yaw < 0 && result.turn_shift[0] < 0,
          "wrong sign on confirmed revisit");
    for (int j = 0; j < 16; ++j)
        result = step(left, &I);
    check(norm(result.position) < .01 && std::abs(.009 + result.yaw) < .003,
          "inaccurate stereo or yaw recovery");
    const auto shift = result.turn_shift;
    result = step(left, nullptr, .12);
    check(!result.turn_confirmed && !result.turn_inliers && norm(result.turn_shift - shift) < 1e-7,
          "correction jumped across gap");
    fast.reset();
    check(!fast.output().turn_confirmed && norm(fast.output().turn_shift) == 0, "turn survived reset");
}
