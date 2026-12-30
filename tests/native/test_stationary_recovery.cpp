#include "xingji/diagnostics/filter_trace.hpp"
#include "xingji/motion/observation_monitor.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/tracking/image_tracker.hpp"
#include "xingji/math/rotation_math.hpp"
#include <stdexcept>
#include <opencv2/imgproc.hpp>

using namespace xingji::fusion;
using namespace Eigen;
using Monitor = ObservationMonitor;

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

static xingji::sensing::InertialSample sample(double t, unsigned dt = 2500) {
    xingji::sensing::InertialSample m;
    m.timestamp = t;
    m.wm << .001, -.006, -.001;
    m.am << 0, 0, 9.89;
    m.gyro_dt_us = m.accel_dt_us = dt;
    return m;
}

static void timing(unsigned gap, unsigned after, Monitor::Change expected, bool spike = false) {
    Monitor monitor;
    double t = 10;
    for (int i = 0; i < 128; ++i)
        monitor.feed(sample(t += .002502, 2502));
    for (int i = 0; i < 128; ++i) {
        const unsigned dt = spike && i == 32 ? 2700 : after;
        monitor.feed(sample(t += 1e-6 * (i ? dt : gap), dt));
    }
    check(monitor.begin_frame(t - .0001) == Monitor::None, "read IMU past frame cutoff");
    check(monitor.begin_frame(t) == expected, "wrong period change classification");
    check(monitor.begin_frame(t + .01) == Monitor::None, "period change counted twice");
}

class Tracks : public xingji::sensing::ImageTracker {
public:
    Tracks() : ImageTracker({}, 50, 0, true, NONE) {}
    void track_images(const xingji::sensing::ImageBatch&) override {}
    void fill(int frame, const std::string& mode) {
        ids_last.clear();
        pts_last.clear();
        for (int eye = 0; eye < 2; ++eye) {
            if (eye == 1 && mode == "mono")
                continue;
            for (int j = 0; j < 24; ++j) {
                ids_last[eye].push_back(j + (mode == "new" ? 30 * frame : 0));
                float x = 30 + 100 * (j % 6) - eye * 5 + (mode == "slow" ? frame * .08f : 0);
                float y = 30 + 110 * (j / 6);
                if (mode == "cluster")
                    x = y = 30 + j;
                pts_last[eye].emplace_back(x, y, 3);
            }
        }
    }
};

struct Fixture {
    Tracks tracks;
    Monitor monitor;
    FilterConfig options;
    std::shared_ptr<FilterState> state = std::make_shared<FilterState>(options);
    xingji::sensing::ImageBatch frame;
    int tick = 0, camera = 0;
    Fixture() {
        frame.sensor_ids = {0, 1};
        frame.images.assign(2, cv::Mat(480, 640, CV_8U));
        auto imu = state->_imu;
        VectorXd x = VectorXd::Zero(16);
        x.head<4>() = xingji::sensing::rot_2_quat(AngleAxisd(.3, Vector3d::UnitX()).toRotationMatrix());
        x.segment<3>(4) << 1, 2, 3;
        x(7) = .8;
        imu->set_value(x);
        imu->set_fej(x);
        state->_timestamp = 9.99;
        FilterMath::augment_clone(state, Vector3d::Zero());
    }
    bool step(const std::string& mode, bool support = true, bool zupt = false) {
        frame.timestamp = state->_timestamp = 10 + camera / 30.;
        for (; tick * 3 <= camera * 40; ++tick) {
            auto m = sample(10 + tick / 400.);
            if (mode == "gap" && tick % 60 == 0)
                continue;
            if (mode == "vibration")
                m.am(0) += tick % 2 ? .4 : -.4;
            if (mode == "rotation")
                m.wm(2) = .1;
            monitor.feed(m);
        }
        tracks.fill(camera++, mode);
        monitor.begin_frame(frame.timestamp);
        monitor.support = support;
        return monitor.update(state, tracks, frame, zupt, 9.81);
    }
};

static void recovery(bool traced) {
    Fixture f;
    FilterTrace trace;
    FilterTrace::Scope scope(traced ? &trace : nullptr);
    auto imu = f.state->_imu;
    const auto previous = FilterMath::full_covariance(f.state);
    const VectorXd mean = imu->value();
    FilterMath::add_bias_uncertainty(f.state, .01, .15);
    MatrixXd diff = FilterMath::full_covariance(f.state) - previous;
    diff.diagonal().segment<3>(9).array() -= .01 * .01;
    diff.diagonal().segment<3>(12).array() -= .15 * .15;
    check(diff.isZero(1e-12) && mean == imu->value(), "bias event altered mean, clones or other covariance");
    for (int i = 0; i < 45; ++i) {
        check(!f.step("mono", false) && f.monitor.valid(), "premature blind suspension");
        VectorXd x = imu->value();
        x(4) += 1;
        imu->set_value(x);
    }
    check(!f.step("mono", false) && !f.monitor.valid(), "blind propagation did not suspend");
    check(!f.step("mono") && !f.monitor.valid(), "one inlier incorrectly resumed outputs");
    int resets = 0;
    for (int i = 0; i < 40; ++i) {
        const bool reset = f.step("still");
        if (traced)
            check(trace.pose_valid == f.monitor.valid() && trace.stationary_reset == reset, "trace mismatch");
        resets += reset;
    }
    check(resets == 1 && f.monitor.valid(), "verified rest did not resume exactly once");
    check(imu->pos().isApprox(Vector3d(1, 2, 3)) && imu->vel().isZero(),
          "lost last supported position or velocity reset");
    check(imu->bias_g().isApprox(sample(0).wm) &&
              (imu->Rot().col(2) * 9.81 + imu->bias_a()).isApprox(sample(0).am),
          "bad gravity or bias");
    check(imu->value() == imu->fej() && f.state->_clones_IMU.empty() && f.state->max_covariance_size() == 15,
          "stale state after recovery");
    check(FilterMath::full_covariance(f.state).llt().info() == Success, "non-positive recovery covariance");
}

static void adaptive_recovery(bool x5_resolution = false) {
    // 100 Hz raw IMU without PX4 integral counters. The original 400 Hz
    // detector cannot supply rest evidence on this input.
    Fixture f;
    f.monitor.enable_adaptive(true);
    const cv::Size size = x5_resolution ? cv::Size(1280, 640) : cv::Size(320, 240);
    cv::Mat texture(size, CV_8U), right, black = cv::Mat::zeros(size, CV_8U);
    cv::RNG(73).fill(texture, cv::RNG::UNIFORM, 0, 255);
    cv::warpAffine(texture, right, cv::Matx23d(1, 0, -6, 0, 1, 0), texture.size());
    auto step = [&](const cv::Mat& left, const cv::Mat& second, bool vibration = false,
                    bool supported = false, bool zupt = false, bool backlogged = false) {
        f.frame.timestamp = f.state->_timestamp = 10. + f.camera / 30.;
        for (; f.tick * 3 <= f.camera * 10; ++f.tick) {
            auto m = sample(10. + f.tick / 100., 0);
            if (vibration)
                m.am.x() += f.tick % 2 ? 1. : -1.;
            f.monitor.feed(m);
        }
        f.frame.images = {left, second};
        f.tracks.fill(f.camera++, "new");
        f.monitor.begin_frame(f.frame.timestamp, backlogged);
        f.monitor.support = supported ? 1 : 0;
        return f.monitor.update(f.state, f.tracks, f.frame, zupt, 9.81);
    };
    for (int i = 0; i < 32; ++i) {
        step(texture, black);
        check(!f.monitor.recovery_kind(), "one eye authorized rest");
    }
    for (int i = 0; i < 8; ++i)
        step(black, black);
    for (int i = 0; i < 8; ++i)
        step(texture, right, true);
    check(!f.monitor.valid(), "unverified vision bypassed suspension");
    step(texture, right, false, true);
    check(!f.monitor.valid(), "single visual update resumed suspended pose");
    int resets = 0;
    for (int i = 0; i < 65; ++i)
        resets += step(texture, right);
    check(resets == 1 && f.monitor.valid(), "sustained 100 Hz stereo rest did not resume");
    check(f.state->_imu->vel().norm() < .02, "stationary velocity not restored");
    auto value = f.state->_imu->value();
    value(7) = .4;
    f.state->_imu->set_value(value);
    // An intervening standard zero-velocity update must not consume the
    // image baseline, or cause a second velocity measurement at this stamp.
    step(texture, right, false, false, true);
    check(!f.monitor.recovery_kind(), "double update on standard ZUPT");
    if (x5_resolution) {
        for (int i = 0; i < 23; ++i) {
            step(texture, right, false, false, false, true);
            check(f.monitor.defer_recovery() && !f.monitor.recovery_kind(),
                  "backlogged frames supplied velocity evidence");
        }
        check(f.monitor.valid(), "short backlog caused premature suspension");
        step(texture, right);
        check(!f.monitor.defer_recovery() && f.monitor.recovery_kind() == 1,
              "recovery did not reuse the image baseline on catch-up");
    }
    bool observed = false;
    for (int i = 0; i < 35; ++i) {
        step(texture, right);
        observed |= f.monitor.recovery_kind() == 1;
    }
    check(observed && f.monitor.valid() && f.state->_imu->vel().norm() < .03,
          "missed low-motion velocity correction");
    for (int i = 0; i < 18; ++i) {
        cv::Mat moving;
        cv::warpAffine(texture, moving, cv::Matx23d(1, 0, (i + 1) * 2, 0, 1, 0), texture.size(),
                       cv::INTER_LINEAR, cv::BORDER_REFLECT_101);
        step(moving, right);
        check(!f.monitor.recovery_kind(), "moving texture accepted as rest");
    }
    // A valid measured nonzero speed must remain a motion observation.
    const Vector3d velocity(.28, 0, 0);
    check(f.monitor.valid(), "premature suspension before visual correction");
    f.frame.timestamp = f.state->_timestamp = 10. + f.camera / 30.;
    f.monitor.begin_frame(f.frame.timestamp);
    f.monitor.update(f.state, f.tracks, f.frame, false, 9.81, &velocity);
    check(f.monitor.recovery_kind() == 2 && f.state->_imu->vel().x() > .1, "ignored metric visual velocity");
}

int main() {
    cv::setNumThreads(1);
    Fixture weak;
    for (int i = 0; i < 14; ++i) {
        weak.frame.timestamp = weak.state->_timestamp = 10 + i / 30.;
        weak.monitor.begin_frame(weak.frame.timestamp, i % 3 == 2);
        weak.monitor.set_stereo_quality(0, {});
        weak.monitor.support = i % 3;
        weak.monitor.update(weak.state, weak.tracks, weak.frame, false, 9.81);
    }
    check(weak.monitor.unsupported_time() > .4 && weak.monitor.needs_stereo_repair(),
          "isolated inliers hid a persistent stereo outage");
    weak.monitor.support = 3;
    check(!weak.monitor.reliable(), "marginal temporal evidence without stereo");
    weak.monitor.set_stereo_quality(5, Monitor::Clock::now() - std::chrono::milliseconds(1));
    check(weak.monitor.reliable() && !weak.monitor.has_budget(16), "missed deadline or stereo evidence");
    weak.monitor.begin_frame(11.);
    check(weak.monitor.has_budget(16), "replay inherited a stale deadline");
    adaptive_recovery();
    adaptive_recovery(true);
    timing(3780, 2500, Monitor::Timing);
    timing(5000, 2500, Monitor::None);
    timing(2500, 2500, Monitor::None);
    timing(3780, 2502, Monitor::None);
    timing(3780, 2502, Monitor::None, true);
    Monitor m;
    m.feed(sample(1));
    auto next = sample(1.0025);
    ++next.accel_cal;
    m.feed(next);
    check(m.begin_frame(1) == Monitor::None && m.begin_frame(1.003) == Monitor::Calibration,
          "calibration count change");
    next.timestamp += .0025;
    m.feed(next);
    check(m.begin_frame(1.006) == Monitor::None, "duplicate calibration event");
    for (const auto& mode : {"mono", "new", "cluster", "slow", "vibration", "gap", "rotation"}) {
        Fixture f;
        for (int i = 0; i < 65; ++i)
            check(!f.step(mode) && f.monitor.valid(), mode);
    }
    Fixture stationary;
    for (int i = 0; i < 24; ++i)
        check(!stationary.step("still"), "too early reset");
    check(!stationary.monitor.valid(), "velocity inconsistent with static evidence");
    Fixture zupt;
    for (int i = 0; i < 55; ++i)
        check(!zupt.step("mono", false, true) && zupt.monitor.valid(), "ignored ZUPT");
    recovery(false);
    recovery(true);
}
