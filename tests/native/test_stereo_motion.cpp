#include "xingji/camera/pinhole_camera.hpp"
#include "xingji/motion/stereo_displacement.hpp"
#include "xingji/tracking/track_history.hpp"
#include "xingji/filter/imu_integrator.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/math/rotation_math.hpp"
#include <limits>
#include <stdexcept>

using namespace xingji::fusion;
using namespace Eigen;

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

// Project a stationary scene from two different IMU origins. The position
// stored in the second clone is deliberately wrong; it must not drive the fit.
static StereoDisplacement scene(Vector3d v, double dt = 0.033, double angle = 0.08, int count = 20,
                                int outliers = 0, bool mono = false) {
    FilterConfig options;
    options.num_cameras = 2;
    FilterState s(options);
    s._timestamp = 1 + dt;
    const Vector3d bias(0.6, -0.2, 0.1);
    for (int e : {0, 1}) {
        auto cam = std::make_shared<xingji::sensing::PinholeCamera>(640, 480);
        Matrix<double, 8, 1> K;
        K << 410 + 40 * e, 435 - 25 * e, 320, 240, 0, 0, 0, 0;
        cam->set_value(K);
        s._cam_intrinsics_cameras[e] = cam;
        const Matrix3d R = AngleAxisd(0.04 - e * 0.025, Vector3d::UnitY()).toRotationMatrix();
        Matrix<double, 7, 1> ext;
        ext << xingji::sensing::rot_2_quat(R), -R * Vector3d(0.09 + 0.075 * e, -0.03, 0.02);
        s._calib_IMUtoCAM.at(e)->set_value(ext);
    }
    std::vector<std::shared_ptr<xingji::sensing::TrackHistory>> live;
    for (int t : {0, 1}) {
        const double stamp = 1 + t * dt;
        const Matrix3d R = AngleAxisd(t * angle, Vector3d(1, 2, 3).normalized()).toRotationMatrix();
        auto clone = std::make_shared<xingji::model::RigidPose>();
        Matrix<double, 7, 1> pose;
        pose << xingji::sensing::rot_2_quat(R), t * dt * (v + bias);
        clone->set_value(pose);
        s._clones_IMU[stamp] = clone;
        for (int i = 0; i < count; ++i) {
            if (!t)
                live.push_back(std::make_shared<xingji::sensing::TrackHistory>());
            auto& f = *live[i];
            f.featid = i;
            const double z = 1.2 + 0.55 * (i % 4);
            Vector3d p(z * (i % 5 - 2) * 0.24, z * (i / 5 - 1.5) * 0.22, z);
            if (i < outliers && t)
                p.x() += 0.30;
            for (int e = 0; e < (mono ? 1 : 2); ++e) {
                const auto& ext = s._calib_IMUtoCAM.at(e);
                const Vector3d x = ext->Rot() * R * (p - t * dt * v) + ext->pos();
                const Vector2f u = x.hnormalized().cast<float>();
                f.timestamps[e].push_back(stamp);
                f.uvs_norm[e].push_back(u);
                f.uvs[e].push_back(s._cam_intrinsics_cameras.at(e)->distort_f(u));
            }
        }
    }
    return StereoDisplacement::estimate(s, live, 0, 1);
}

static void test_geometry() {
    const auto rot = scene(Vector3d::Zero());
    check(rot.inliers == 20 && rot.velocity.norm() < 1e-4, "lever arm rotation became translation");
    const Vector3d v(0.4, -0.3, 0.25);
    auto m = scene(v, 0.033, 0.08, 20, 3);
    check(m.points == 20 && m.inliers == 17 && (m.velocity - v).norm() < 1e-4 && m.inconsistent(0.02) &&
              (m.disagreement - Vector3d(0.6, -0.2, 0.1)).norm() < 1e-4,
          "incorrect stereo fit or outlier consensus");
    check(!scene(v, 0.06).inliers && !scene(v, 0.001).inliers && !scene(v, 0.033, 0.2).inliers &&
              !scene(v, 0.033, 0, 5).inliers && !scene(v, 0.033, 0, 20, 0, true).inliers,
          "invalid stereo evidence");
    check(!m.inconsistent(0.3), "uncertainty already covers motion");
    m.cells = 3;
    check(!m.inconsistent(0.01), "localized motion");
    m.cells = 7;
    m.depth_ratio = 1.12;
    check(!m.inconsistent(0.01), "single range layer");
    m.depth_ratio = 2;
    m.inliers = 12;
    check(!m.inconsistent(0.01), "weak consensus");
}

static void test_trigger() {
    auto m = scene(Vector3d::Zero());
    m.disagreement = Vector3d(0.8, 0, 0);
    VelocityRecovery r;
    auto step = [&](double t, int support = 0, int tried = 8, int rejected = 6) {
        return r.consider(t, m, 0.02, tried, rejected, support);
    };
    check(step(1).isZero() && step(1.03).isZero() && step(1.06).isApprox(Vector3d(0.4, 0, 0)),
          "three-frame trigger");
    check(step(1.09).isZero() && step(1.12).isZero() && step(1.15).isZero() && !r.pending(), "cooldown");
    check(step(2, 4, 8, 4).isZero() && step(2.03, 0, 0, 0).isZero() && step(2.06, 3, 8, 5).norm() > 0,
          "intermittent support broke stereo monitoring");
    check(step(3).isZero() && step(3.03, 0, 0, 0).isZero() && step(3.06, 0, 0, 0).isZero(),
          "only one rejection frame");
    check(step(4, 3).isZero() && step(4.03, 3).isZero() && step(4.06, 3).isZero(), "healthy visual support");
    check(step(5).isZero() && step(5.03, 0, 8, 3).isZero() && !r.pending(), "minority rejection");
    check(step(6).isZero() && step(6.03).isZero() && step(6.1).isZero(), "stale evidence");
    m.disagreement *= -1;
    check(step(6.13).isZero() && step(6.16).isZero(), "direction reversal");
    const double nan = std::numeric_limits<double>::quiet_NaN();
    check(step(nan).isZero() && !r.pending(), "invalid timestamp");
    m.disagreement.x() = nan;
    check(step(7).isZero() && !r.pending(), "invalid motion");
}

static void test_uncertainty() {
    FilterConfig opts;
    auto s = std::make_shared<FilterState>(opts);
    s->_timestamp = 1;
    FilterMath::augment_clone(s, Vector3d::Zero());
    const auto clone = s->_clones_IMU.at(1);
    const auto x = s->_imu->value(), fej = s->_imu->fej(), old = clone->value(), old_fej = clone->fej();
    auto expected = FilterMath::full_covariance(s);
    const Vector3d sigma(0.3, -0.1, 0.2);
    const int id = s->_imu->v()->id();
    expected.block<3, 3>(id, id) += sigma * sigma.transpose();
    FilterMath::add_velocity_uncertainty(s, sigma);
    check(FilterMath::full_covariance(s) == expected && s->_imu->value() == x && s->_imu->fej() == fej &&
              clone->value() == old && clone->fej() == old_fej,
          "expected a rank-one velocity covariance increment only");
}

static void test_rotation_noise(double rate, double force, double gyro_sigma, double accel_sigma,
                                double disagreement_until = 0) {
    // One interval, with rotation and specific force along z. On this axis the
    // gyro and accelerometer variance increments are exactly sigma^2 * dt.
    constexpr double dt = 1.0 / 400;
    MatrixXd cov[2], fast_cov[2], mean[2], fast_mean[2];
    for (int enabled : {0, 1}) {
        FilterConfig opts;
        auto s = std::make_shared<FilterState>(opts);
        s->_timestamp = 1;
        ImuIntegrator prop(InertialNoise{}, 9.81);
        for (int i : {0, 1, 2}) {
            xingji::sensing::InertialSample imu;
            imu.timestamp = 1 + i * dt;
            imu.wm = Vector3d(0, 0, rate);
            imu.am = Vector3d(0, 0, force);
            prop.feed_imu(imu);
        }
        Matrix<double, 13, 1> x;
        Matrix<double, 12, 12> p;
        if (enabled) {
            check(prop.fast_state_propagate(s, 1 + dt, x, p), "priming prediction cache");
            prop.enable_rapid_rotation_noise();
            if (disagreement_until > 0)
                prop.set_rotation_disagreement(true, disagreement_until);
        }
        check(prop.fast_state_propagate(s, 1 + dt, x, p), "fast propagation");
        fast_mean[enabled] = x;
        fast_cov[enabled] = p;
        prop.advance_and_clone(s, 1 + dt);
        mean[enabled] = s->_imu->value();
        cov[enabled] = FilterMath::full_covariance(s);
    }
    check(mean[0] == mean[1] && fast_mean[0] == fast_mean[1], "noise changed propagated mean");
    check(cov[0].middleRows(9, 6) == cov[1].middleRows(9, 6), "noise changed bias walks");
    check(fast_cov[0].bottomRows(3) == fast_cov[1].bottomRows(3), "noise changed measured rate variance");
    for (const auto& pair : {cov, fast_cov}) {
        MatrixXd delta = pair[1] - pair[0];
        if (gyro_sigma == 0)
            check(delta.isZero(0), "low-rate propagation changed");
        check(std::abs(delta(2, 2) - gyro_sigma * gyro_sigma * dt) < 1e-13 &&
                  std::abs(delta(8, 8) - accel_sigma * accel_sigma * dt) < 1e-13,
              "rotation noise scaling or bounds");
    }
}

static void test_rotation_recovery(int steps, int support, double lag, bool turn, bool active,
                                   int initial_support = 6) {
    // Binary-exact timestamps. Only the first interval exceeds 4 rad/s.
    constexpr double dt = 1.0 / 128;
    const double start = 1 + steps * dt, end = start + dt;
    MatrixXd cov[2], fast_cov[2], mean[2], fast_mean[2];
    for (int enabled : {0, 1}) {
        FilterConfig opts;
        auto s = std::make_shared<FilterState>(opts);
        s->_timestamp = 1;
        ImuIntegrator prop(InertialNoise{}, 9.81);
        prop.enable_rapid_rotation_noise(enabled);
        for (int i = 0; i <= steps + 4; ++i) {
            xingji::sensing::InertialSample imu;
            imu.timestamp = 1 + i * dt;
            imu.wm = Vector3d(0, 0, ((i == 0 && turn) || i == steps + 2) ? 12 : 0);
            imu.am = Vector3d(0, 0, 9.81);
            prop.feed_imu(imu);
        }
        prop.advance_and_clone(s, 1 + dt);
        prop.set_rotation_support(1 + dt, initial_support);
        prop.advance_and_clone(s, start);
        prop.set_rotation_support(start - lag, support);
        Matrix<double, 13, 1> x;
        Matrix<double, 12, 12> p;
        check(prop.fast_state_propagate(s, end, x, p), "post-turn fast propagation");
        fast_mean[enabled] = x;
        fast_cov[enabled] = p;
        // Preview another turn. Its timestamp must not replace the real one.
        check(prop.fast_state_propagate(s, end + dt, x, p), "speculative second turn");
        prop.advance_and_clone(s, end);
        cov[enabled] = FilterMath::full_covariance(s);
        mean[enabled] = s->_imu->value();
    }
    check(mean[0] == mean[1] && fast_mean[0] == fast_mean[1], "recovery changed propagated mean");
    check(cov[0].middleRows(9, 6) == cov[1].middleRows(9, 6), "recovery changed bias walks");
    const double sigma = active ? 0.03 * (1 - steps * dt / 3) : 0;
    for (const auto& pair : {cov, fast_cov}) {
        const MatrixXd delta = pair[1] - pair[0];
        if (!active)
            check(delta.isZero(0), "unexpected post-turn noise");
        check(delta.topRows(3).isZero(0) && std::abs(delta(8, 8) - sigma * sigma * dt) < 1e-13,
              "post-turn noise scaling or prediction cache isolation");
    }
}

static void test_slow_recovery() {
    VelocityRecovery r;
    auto m = scene(Vector3d(0.04, -0.03, 0.01));
    m.disagreement = Vector3d(1.8, 0.0, 0.0);
    double stamp = 1.;
    auto step = [&](int support = 0, int tried = 6, int rejected = 1, double sigma = .05) {
        stamp += .033;
        check(r.consider(stamp, m, sigma, tried, rejected, support).isZero(), "ordinary recovery fired");
        return r.confirm_slow(stamp, m, sigma, tried, rejected, support);
    };
    for (int i = 0; i < 4; ++i)
        check(!step(), "premature low-speed recovery");
    check(!step(1) && step(), "must wait for an unsupported frame");
    for (int i = 0; i < 8; ++i)
        check(!step() && !r.slow_count(), "slow cooldown");
    stamp += .4;
    check(!step() && !step() && !step(), "startup");
    stamp += .06;
    check(!step() && r.slow_count() == 1, "did not clear after frame gap");
    m.disagreement *= -1;
    check(!step() && r.slow_count() == 1, "direction reversal");
    check(!step(2) && !r.slow_count(), "accepted with multiple inliers");
    check(!step(0, 5) && !step(0, 7, 0) && !step(0, 8, 1, .6) && !r.slow_count(), "invalid evidence");
    m.velocity.x() = .3;
    check(!step() && !r.slow_count(), "accepted moving scene");
    m.velocity.setZero();
    m.cells = 3;
    check(!step() && !r.slow_count(), "poor coverage");
    m.cells = 8;
    check(!step() && !r.confirm_slow(NAN, m, .05, 6, 1, 0) && !r.slow_count(), "invalid timestamp");
}

int main() {
    test_slow_recovery();
    test_geometry();
    test_trigger();
    test_uncertainty();
    test_rotation_noise(0, 9.81, 0, 0);
    test_rotation_noise(4, 40, 0, 0);
    test_rotation_noise(-10, 12, 0.006, 0.036);
    test_rotation_noise(30, 80, 0.016, 0.32);
    test_rotation_noise(-10, 12, 0.021, 0.036, 1.0);
    test_rotation_noise(4, 40, 0, 0, 1.0);
    test_rotation_noise(30, 80, 0.056, 0.32, 1.0);
    test_rotation_noise(-10, 12, 0.006, 0.036, 0.9); // No camera refresh for 100 ms.
    test_rotation_recovery(16, 3, 0, false, false);
    test_rotation_recovery(15, 3, 0, true, false);
    test_rotation_recovery(16, 3, 0, true, true);
    test_rotation_recovery(192, 3, 0, true, true);
    test_rotation_recovery(384, 3, 0, true, false);
    test_rotation_recovery(16, 2, 0, true, false);
    test_rotation_recovery(16, 3, 0.1, true, false);
    test_rotation_recovery(32, 8, 0, true, false, 5);
}
