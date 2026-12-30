#include "xingji/motion/observation_monitor.hpp"
#include "xingji/motion/recovery_corners.hpp"
#include "xingji/diagnostics/filter_trace.hpp"
#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/tracking/image_tracker.hpp"
#include "xingji/tracking/gray_pyramid.hpp"
#include "xingji/tracking/sparse_flow.hpp"
#include "xingji/model/map_point.hpp"
#include "xingji/math/rotation_math.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

using namespace xingji::fusion;
using namespace xingji::sensing;

void ObservationMonitor::feed(const InertialSample& m) {
    std::lock_guard<std::mutex> lock(mutex);
    pending.push_back(m);
    while (pending.size() > 800)
        pending.pop_front();
}

// SensorCombined carries no device IDs. Require a fractional-period discontinuity
// AND a persistent change in the integrated period on both sensors. A missing
// packet, jitter alone or a single unusual integration interval is insufficient.
ObservationMonitor::Change ObservationMonitor::classify(const InertialSample& m) {
    constexpr size_t count = 128;
    const double elapsed = (m.timestamp - previous_time) * 1e6;
    const bool have_previous = previous_time >= 0;
    const bool calibration = have_previous && (gyro_cal != m.gyro_cal || accel_cal != m.accel_cal);
    previous_time = m.timestamp;
    gyro_cal = m.gyro_cal;
    accel_cal = m.accel_cal;
    if (!m.gyro_dt_us || !m.accel_dt_us) {
        previous_time = -1;
        periods.clear();
        before_us = 0;
        return None;
    }
    if (calibration || m.gyro_dt_us != m.accel_dt_us || m.gyro_dt_us < 2200 || m.gyro_dt_us > 2800) {
        periods.clear();
        before_us = 0;
        return calibration ? Calibration : None;
    }
    // Both halves must agree. Even a single long integration can move the
    // 128-sample average by more than the difference between these clocks.
    auto stable_period = [&] {
        const auto mid = periods.begin() + count / 2;
        const double a = std::accumulate(periods.begin(), mid, 0.0) / (count / 2);
        const double b = std::accumulate(mid, periods.end(), 0.0) / (count / 2);
        return std::abs(a - b) < .6 ? (a + b) / 2 : 0.;
    };
    if (have_previous && std::abs(elapsed - m.gyro_dt_us) > 50) {
        const double ratio = elapsed / m.gyro_dt_us;
        before_us = periods.size() == count && ratio > 1.2 && ratio < 1.8 ? stable_period() : 0;
        periods.clear();
    }
    periods.push_back(m.gyro_dt_us);
    if (periods.size() > count)
        periods.pop_front();
    if (before_us && periods.size() == count) {
        const double after_us = stable_period();
        const double difference = std::abs(after_us - before_us);
        before_us = 0;
        if (after_us && difference >= 1.2)
            return Timing;
    }
    return None;
}

ObservationMonitor::Change ObservationMonitor::begin_frame(double imu_end, bool backlogged) {
    backlogged_ = backlogged;
    budgeted = false;
    deadline = {};
    support = 0;
    end = imu_end;
    Change change = None;
    std::lock_guard<std::mutex> lock(mutex);
    while (!pending.empty() && pending.front().timestamp <= end) {
        const auto& m = pending.front();
        const Change event = classify(m);
        // PX4 integration metadata keeps the original 400 Hz gap check.
        // For timestamp-only IMUs allow a continuous 100 Hz cadence.
        const double gap_limit = adaptive && !m.gyro_dt_us && !m.accel_dt_us ? .014 : .004;
        if (event != None || (!window.empty() && (m.timestamp <= window.back().timestamp ||
                                                  m.timestamp - window.back().timestamp > gap_limit))) {
            history.clear();
            consistent = 0;
            verified_since = -1;
            window.clear();
            anchor_time = -1;
        }
        change = std::max(change, event);
        window.push_back(m);
        pending.pop_front();
    }
    while (!window.empty() && window.front().timestamp < end - 1.2)
        window.pop_front();
    if (change != None)
        changed = true;
    if (auto* trace = FilterTrace::current())
        trace->imu_change = change;
    return change;
}

bool ObservationMonitor::quiet(double gravity) {
    if (window.size() < 90 || end - window.back().timestamp > .004 || end - window.front().timestamp < .24)
        return false;
    mean_w.setZero();
    mean_a.setZero();
    double w2 = 0, a2 = 0;
    size_t n = 0;
    const double span =
        anchor_time < 0 ? .25 : std::min(1.1, std::max(.25, previous_frame - anchor_time + .04));
    for (auto it = window.rbegin(); it != window.rend() && it->timestamp >= end - span; ++it) {
        mean_w += it->wm;
        mean_a += it->am;
        w2 += it->wm.squaredNorm();
        a2 += it->am.squaredNorm();
        ++n;
    }
    if (n < 90)
        return false;
    mean_w /= n;
    mean_a /= n;
    return mean_w.norm() < .025 && std::abs(mean_a.norm() - gravity) < .35 &&
           w2 / n - mean_w.squaredNorm() < .012 * .012 && a2 / n - mean_a.squaredNorm() < .15 * .15;
}

// Measure displacement from one fixed frame, not just adjacent-frame flow.
// New tracks and same-frame stereo matches provide no evidence of rest.
static bool stationary_tracks(const std::unordered_map<size_t, cv::Point2f>& anchor,
                              const std::unordered_map<size_t, cv::Point2f>& now, cv::Size size) {
    if (size.empty())
        return false;
    std::array<bool, 12> occupied{};
    size_t total = 0, small = 0, close = 0;
    for (const auto& point : now) {
        const auto ref = anchor.find(point.first);
        if (ref == anchor.end())
            continue;
        const auto& p = point.second;
        if (!(p.x >= 0 && p.y >= 0 && p.x < size.width && p.y < size.height))
            continue;
        ++total;
        const auto dp = p - ref->second;
        if (dp.dot(dp) > 1.2f * 1.2f)
            continue;
        ++close;
        small += dp.dot(dp) <= .55f * .55f;
        occupied[4 * int(3 * p.y / size.height) + int(4 * p.x / size.width)] = true;
    }
    return close >= 16 && small * 2 >= total && close * 5 >= total * 4 &&
           std::count(occupied.begin(), occupied.end(), true) >= 5;
}

bool ObservationMonitor::observe(double stamp, ImageTracker& tracker, const ImageBatch& frame,
                                 double gravity) {
    still = 0;
    if (stamp <= previous_frame || stamp - previous_frame > .075)
        anchor_time = -1;
    previous_frame = stamp;
    if (!quiet(gravity)) {
        anchor_time = -1;
        return false;
    }
    const auto ids = tracker.get_last_ids();
    const auto obs = tracker.get_last_obs();
    Points points;
    for (size_t i = 0; i < 2; ++i) {
        const auto id = frame.sensor_ids[i];
        if (!ids.count(id) || !obs.count(id) || ids.at(id).size() != obs.at(id).size())
            continue;
        for (size_t j = 0; j < ids.at(id).size(); ++j)
            points[i].emplace(ids.at(id)[j], obs.at(id)[j].pt);
    }
    if (points[0].size() < 16 || points[1].size() < 16) {
        anchor_time = -1;
        return false;
    }
    if (anchor_time < 0 || !stationary_tracks(anchor[0], points[0], frame.images[0].size()) ||
        !stationary_tracks(anchor[1], points[1], frame.images[1].size())) {
        anchor = std::move(points);
        anchor_time = stamp;
        return false;
    }
    still = stamp - anchor_time;
    return still >= .8;
}

void ObservationMonitor::check_support(double stamp, bool zupt, double speed) {
    if (last_support < 0 || zupt || reliable())
        last_support = stamp;
    unsupported = stamp - last_support;
    // Leave room for the clone window and brief high-rate turns. Never resume
    // from a single accepted landmark after extended blind propagation.
    if (unsupported >= 1.5 || (still >= .35 && speed > .25))
        suspended = true;
}

static bool lowMotion(const cv::Mat& ref, const cv::Mat& now) {
    using namespace cv;
    if (ref.empty() || ref.size() != now.size() || ref.type() != CV_8UC1 || now.type() != CV_8UC1)
        return false;
    std::vector<Point2f> x, y, back;
    recovery_corners(ref, x, 140, 12);
    if (x.size() < 40)
        return false;
    std::vector<uchar> fwd, rev;
    std::vector<float> err;
    // Both directions use the same two immutable intensity pyramids.
    const Size window(15, 15);
    const TermCriteria criteria(TermCriteria::COUNT | TermCriteria::EPS, 30, .01);
    std::vector<Mat> a, b;
    xingji::sensing::detail::gray_pyramid(ref, a, window, 2);
    xingji::sensing::detail::gray_pyramid(now, b, window, 2);
    xingji::sensing::detail::sparse_flow(a, b, x, y, fwd, err, window, 2, criteria, 0);
    xingji::sensing::detail::sparse_flow(b, a, y, back, rev, noArray(), window, 2, criteria, 0);
    int ok = 0, small = 0;
    std::array<bool, 12> cells{};
    for (size_t i = 0; i < x.size(); ++i) {
        if (!fwd[i] || !rev[i] || err[i] > 18 || norm(back[i] - x[i]) > .6 || norm(y[i] - x[i]) > 1.6)
            continue;
        ++ok;
        small += norm(y[i] - x[i]) <= .8;
        cells[4 * int(x[i].y * 3 / ref.rows) + int(x[i].x * 4 / ref.cols)] = true;
    }
    return ok >= 36 && ok * 10 >= 7 * int(x.size()) && small * 2 >= int(x.size()) &&
           std::count(cells.begin(), cells.end(), true) >= 6;
}
bool ObservationMonitor::verify_low_motion(const ImageBatch& frame, double gravity, bool zupt) {
    const double t = frame.timestamp;
    if (!history.empty() && (!(t > history.back().stamp) || t - history.back().stamp > .075)) {
        history.clear();
        consistent = 0;
    }
    // Fixed time spacing in measurement time, irrespective of callback rate.
    while (!history.empty() && t - history.front().stamp > .49)
        history.pop_front();
    if (frame.images.size() != 2 || frame.images[0].empty() ||
        frame.images[0].size() != frame.images[1].size()) {
        history.clear();
        return false;
    }
    history.push_back({t, {frame.images[0].clone(), frame.images[1].clone()}});
    while (history.size() > 50)
        history.pop_front();
    // Do not evaluate an extra velocity observation on a frame already
    // constrained by ZUPT, or while the estimator is catching up. Keep
    // the time baseline and always allow verified rest after suspension.
    if (!suspended && (zupt || backlogged_ || !has_budget(12) || unsupported <= .18))
        return false;
    if (t - history.front().stamp < .42 || window.size() < 40 || end - window.back().timestamp > .014 ||
        end - window.front().timestamp < .45)
        return false;
    Eigen::Vector3d g = Eigen::Vector3d::Zero(), a = g;
    double gg = 0, aa = 0;
    int count = 0;
    for (auto it = window.rbegin(); it != window.rend() && it->timestamp >= end - .47; ++it) {
        g += it->wm;
        a += it->am;
        gg += it->wm.squaredNorm();
        aa += it->am.squaredNorm();
        ++count;
    }
    if (count < 40)
        return false;
    g /= count;
    a /= count;
    // Only a candidate for a small velocity measurement. Vibration alone
    // must not reset biases, clear landmarks, or authorize publication.
    const double rate_var = gg / count - g.squaredNorm();
    if (!(g.norm() < .02 && std::abs(a.norm() - gravity) < .25 && rate_var < .10 * .10 &&
          aa / count - a.squaredNorm() < .55 * .55))
        return false;
    if (!lowMotion(history.front().images[0], frame.images[0]) ||
        !lowMotion(history.front().images[1], frame.images[1]))
        return false;
    // During vibration, a small endpoint flow alone may be a coincidental
    // return. Verify a second baseline in each eye and require inertial
    // coverage throughout. Never use the vibration exception for a reset.
    if (rate_var >= .08 * .08) {
        const auto& earlier = history[history.size() / 3];
        if (suspended || t - earlier.stamp < .24 || !lowMotion(earlier.images[0], frame.images[0]) ||
            !lowMotion(earlier.images[1], frame.images[1]))
            return false;
    }
    mean_w = g;
    mean_a = a;
    return true;
}

bool ObservationMonitor::update(const std::shared_ptr<FilterState>& state, ImageTracker& tracker,
                                const ImageBatch& frame, bool zupt, double gravity,
                                const Eigen::Vector3d* visual_velocity) {
    const double stamp = frame.timestamp;
    auto imu = state->_imu;
    const double speed = imu->vel().norm();
    bool rest = observe(stamp, tracker, frame, gravity);
    evidence = 0;
    // A normal ZUPT can occur between two unsupported images. Keep their
    // baseline until real temporal tracks return, but never update twice.
    auto* timing = FramePerformance::current();
    const auto begin = timing ? FramePerformance::Clock::now() : FramePerformance::Time{};
    bool visual_rest = false;
    if (adaptive && (suspended || (!reliable() && ((!zupt && unsupported > .18) || !history.empty()))) &&
        state->_timestamp == stamp && imu->value().allFinite() && (speed < 1.25 || suspended)) {
        visual_rest = verify_low_motion(frame, gravity, zupt);
    } else {
        history.clear();
    }
    // Keep the fixed-time baseline through successive weak frames. Require
    // a second temporal comparison when the previous test did not pass.
    bool corroborated = false;
    if (visual_rest && !consistent && history.size() >= 8 && !suspended && unsupported > .4) {
        const auto& mid = history[history.size() / 2];
        corroborated = stamp - mid.stamp > .15 && lowMotion(mid.images[0], frame.images[0]) &&
                       lowMotion(mid.images[1], frame.images[1]);
    }
    if (timing && !history.empty())
        timing->spans.push_back({"recovery_rest", begin, FramePerformance::Clock::now()});
    consistent = visual_rest ? std::min(consistent + 1, 2) : 0;
    if (!visual_rest)
        verified_since = -1;
    else if (verified_since < 0)
        verified_since = stamp;
    // A brief visual dropout with a finite state can be corrected in place.
    // The EKF uses the measurement only when normal motion updates are absent.
    if (adaptive && !suspended && !zupt && support == 0 && state->_timestamp == stamp &&
        imu->value().allFinite()) {
        const bool metric =
            visual_velocity && visual_velocity->allFinite() && visual_velocity->norm() < 1.5 && speed < 3.;
        if (((consistent >= 2 || corroborated) && unsupported > .4) || metric) {
            const bool anchored = consistent >= 2 || corroborated;
            Eigen::Vector3d innovation = -imu->vel();
            if (!anchored)
                innovation += *visual_velocity;
            // Increase uncertainty only in the direction of the conflict.
            if (innovation.norm() > .06)
                FilterMath::add_velocity_uncertainty(state,
                                                     innovation * std::min(.65, .6 / innovation.norm()));
            const double sigma = anchored ? .035 : .12;
            const Eigen::MatrixXd H = Eigen::Matrix3d::Identity(),
                                  noise = Eigen::Matrix3d::Identity() * sigma * sigma;
            FilterMath::correct(state, {imu->v()}, H, innovation, noise);
            evidence = anchored ? 1 : 2;
        }
    }
    // After a real suspension, require additional sustained rest before
    // the original local-restart path may reinitialize the filter.
    if (suspended && visual_rest && verified_since >= 0 && stamp - verified_since >= .8) {
        still = stamp - verified_since;
        rest = true;
    }

    // Avoid saving the result of an extended blind propagation as a new origin.
    if (!imu->value().allFinite())
        suspended = true;
    if (!suspended && (!have_position || (still == 0 && (zupt || reliable())))) {
        anchor_position = imu->pos();
        have_position = true;
    }
    check_support(stamp, zupt || evidence != 0, imu->vel().norm());
    bool reset = false;
    if (rest && have_position && stamp - last_reset > 2 && state->_timestamp == stamp &&
        imu->value().allFinite()) {
        const double gyro_error = (mean_w - imu->bias_g()).norm();
        const double accel_error = (mean_a - imu->bias_a() - gravity * imu->Rot().col(2)).norm();
        // Once a verified quiet window agrees with the running filter, later
        // discrepancies must be evaluated on their own evidence.
        if (!suspended && gyro_error <= .002 && accel_error <= .08 && speed <= .04)
            changed = false;
        if (suspended || (changed && (gyro_error > .002 || accel_error > .08 || speed > .04)) ||
            (gyro_error > .005 && speed > .05)) {
            // Local restart at verified rest. Keep the last position before suspension
            // and apply the shortest tilt correction. Rest cannot observe global yaw,
            // absolute position or independent accelerometer biases on all three axes.
            Eigen::VectorXd x = imu->value();
            const Eigen::Vector3d prior = changed ? Eigen::Vector3d::Zero().eval() : imu->bias_a();
            const Eigen::Vector3d corrected = mean_a - prior;
            const Eigen::Vector3d up =
                (std::abs(corrected.norm() - gravity) < 1.0 ? corrected : mean_a).normalized();
            const auto tilt = Eigen::Quaterniond::FromTwoVectors(imu->Rot().col(2), up);
            x.head<4>() = rot_2_quat(tilt.toRotationMatrix() * imu->Rot());
            x.segment<3>(4) = anchor_position;
            x.segment<3>(7).setZero();
            x.segment<3>(10) = mean_w;
            x.segment<3>(13) = mean_a - gravity * up;
            for (const auto& entry : state->_features_SLAM)
                FilterMath::marginalize(state, entry.second);
            state->_features_SLAM.clear();
            for (const auto& entry : state->_clones_IMU)
                FilterMath::marginalize(state, entry.second);
            state->_clones_IMU.clear();
            Eigen::MatrixXd cov = FilterMath::marginal_covariance(state, {imu});
            // Retain uncertainty in unobservable position and heading, discarding
            // stale correlations with the old tilt, velocity and sensor biases.
            const Eigen::Vector3d old_up = imu->Rot().col(2);
            const double yaw_var = old_up.dot(cov.topLeftCorner<3, 3>() * old_up);
            const Eigen::Matrix3d position_cov = cov.block<3, 3>(3, 3);
            cov.setZero();
            cov.topLeftCorner<3, 3>() =
                .02 * .02 * Eigen::Matrix3d::Identity() + yaw_var * up * up.transpose();
            cov.block<3, 3>(3, 3) = position_cov;
            cov.diagonal().segment<3>(3).array() += .05 * .05;
            cov.diagonal().segment<3>(6).setConstant(.01 * .01);
            cov.diagonal().segment<3>(9).setConstant(.002 * .002);
            cov.diagonal().segment<3>(12).setConstant(.08 * .08);
            imu->set_value(x);
            imu->set_fej(x);
            FilterMath::set_initial_covariance(state, cov, {imu});
            history.clear();
            consistent = 0;
            verified_since = -1;
            reset = true;
            suspended = changed = false;
            last_support = last_reset = stamp;
            anchor_time = -1;
        }
    }
    if (auto* trace = FilterTrace::current()) {
        trace->pose_valid = valid();
        trace->unsupported_s = unsupported;
        trace->still_s = still;
        trace->stationary_reset = reset;
    }
    return reset;
}
