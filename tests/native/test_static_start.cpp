// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/diagnostics/filter_trace.hpp"
#include "xingji/tracking/track_store.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/bootstrap/static_start.hpp"
#include "xingji/observation/rest_update.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

using namespace xingji::fusion;

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

static void stationary_start(double offset, bool jerk) {
    xingji::bootstrap::BootstrapConfig params;
    params.init_window_time = 2.0;
    params.init_imu_thresh = 1.5;
    params.gravity_mag = 9.81;
    params.calib_camimu_dt = offset;
    params.init_max_disparity = 10.;
    if (jerk)
        params.init_static_gyro_sigma = .002;
    auto data = std::make_shared<std::vector<xingji::sensing::InertialSample>>();
    const Eigen::Vector3d gyro(.001, -.002, .0004);
    for (int i = 0; i <= 800; ++i) {
        xingji::sensing::InertialSample m;
        m.timestamp = 1.0 + i / 400.0;
        m.wm = gyro;
        m.am << 0, 0, 9.91;
        if (jerk && i > 400) {
            m.wm.x() = 1;
            m.am.x() = i % 2 == 0 ? 3 : -3;
        }
        data->push_back(m);
    }
    auto imu = std::make_shared<xingji::model::InertialState>();
    xingji::bootstrap::StaticStart init(params, nullptr, data);
    Eigen::MatrixXd cov;
    std::vector<std::shared_ptr<xingji::model::StateBlock>> order;
    double stamp = 0;
    check(init.initialize(stamp, cov, order, imu, jerk), "static start failed");
    check(std::abs(stamp + offset - 2.0) < 1e-12, "incorrect camera/IMU clock conversion");
    check(imu->vel().isZero() && (imu->bias_g() - gyro).norm() < 1e-12,
          "incorrect static velocity or gyro bias");
    check((imu->bias_a() - Eigen::Vector3d(0, 0, .1)).norm() < 1e-10, "gravity compensation");
    check(std::abs(cov(9, 9) - .0004) < 1e-12, "unexpected pooled prior in original or jerk path");
    check(order.size() == 1 && order.front() == imu && cov.rows() == 15 && cov.cols() == 15 &&
              cov.allFinite() && (cov.diagonal().array() > 0).all(),
          "invalid covariance");
}

static void pooled_start() {
    xingji::bootstrap::BootstrapConfig params;
    params.init_window_time = 2.;
    params.init_imu_thresh = 1.5;
    params.gravity_mag = 9.81;
    params.init_max_disparity = 10.;
    params.init_static_gyro_sigma = .002;
    params.calib_camimu_dt = -.001;
    std::vector<xingji::sensing::InertialSample> samples;
    for (int i = 0; i <= 800; ++i) {
        xingji::sensing::InertialSample m;
        m.timestamp = 1. + i / 400.;
        m.wm << (i <= 400 ? .001 : .005), -.002, 0;
        m.am << 0, 0, (i <= 400 ? 9.91 : 9.83);
        samples.push_back(m);
    }
    auto verify = [&](const std::vector<xingji::sensing::InertialSample>& input, bool pooled,
                      bool valid = true) {
        auto imu = std::make_shared<xingji::model::InertialState>();
        xingji::bootstrap::StaticStart init(
            params, nullptr, std::make_shared<std::vector<xingji::sensing::InertialSample>>(input));
        Eigen::MatrixXd cov;
        std::vector<std::shared_ptr<xingji::model::StateBlock>> order;
        double stamp = -1.;
        check(init.initialize(stamp, cov, order, imu, false) == valid, "stationary window validity");
        if (!valid) {
            check(stamp == -1. && order.empty() && cov.size() == 0,
                  "invalid data changed initialization outputs");
            return;
        }
        check(std::abs(stamp - 2.001) < 1e-12, "pooled window changed propagation epoch");
        check((imu->bias_g() - Eigen::Vector3d(pooled ? .003 : .001, -.002, 0.)).norm() < 1e-12,
              "wrong gyro window");
        check((imu->bias_a() - Eigen::Vector3d(0., 0., pooled ? .06 : .10)).norm() < 1e-10,
              "wrong accelerometer window");
        check(cov.block<3, 3>(9, 9).isApprox((pooled ? 4e-6 : 4e-4) * Eigen::Matrix3d::Identity()),
              "wrong gyro prior");
        check(std::abs(cov(12, 12) - .0004) < 1e-12, "accelerometer prior changed");
    };
    verify(samples, true);
    auto changed = samples;
    changed.erase(changed.begin() + 520, changed.begin() + 535);
    verify(changed, false);
    changed = samples;
    for (size_t i = 401; i < changed.size(); ++i)
        changed[i].wm.x() = .018;
    verify(changed, false);
    changed = samples;
    for (size_t i = 401; i < changed.size(); ++i)
        changed[i].wm.x() = (i % 2 ? .1 : -.1);
    verify(changed, false);
    changed = samples;
    changed[590].am.y() = std::numeric_limits<double>::quiet_NaN();
    verify(changed, false, false);
    changed = samples;
    for (auto& m : changed)
        m.am.setZero();
    verify(changed, false, false);
    params.init_max_disparity = 0.;
    verify(samples, false);
    params.init_max_disparity = 10.;
    params.init_static_gyro_sigma = 0.;
    verify(samples, false);
}

static void check_update(double gyro, bool accept, double limit = .03) {
    FilterConfig options;
    auto state = std::make_shared<FilterState>(options);
    state->_timestamp = 1.;
    Eigen::MatrixXd cov = 1e-4 * Eigen::MatrixXd::Identity(15, 15);
    // Positive definite (correlation 0.8). A small gyro residual passes the
    // innovation test but transfers a large correction to velocity via P_v,bg.
    cov(6, 6) = .01;
    cov(6, 9) = cov(9, 6) = .0008;
    FilterMath::set_initial_covariance(state, cov, {state->_imu});
    const Eigen::MatrixXd before = FilterMath::full_covariance(state);
    const Eigen::VectorXd value = state->_imu->value();
    InertialNoise noise;
    ObservationNoise update;
    update.chi2_multipler = 1;
    RestUpdate zupt(update, noise, std::make_shared<xingji::sensing::TrackStore>(), nullptr, 9.81, limit, 1.,
                    0.);
    for (int i = 0; i <= 16; ++i) {
        xingji::sensing::InertialSample m;
        m.timestamp = 1.0 + i / 400.0;
        m.wm << gyro, 0, 0;
        m.am << 0, 0, 9.81;
        zupt.feed_imu(m);
    }
    FilterTrace trace;
    FilterTrace::Scope scope(&trace);
    check(zupt.try_update(state, 1.03) == accept, "unexpected ZUPT result");
    if (std::isfinite(gyro))
        check(trace.chi < trace.chi_limit && trace.speed < trace.speed_limit,
              "fixture failed the original gate");
    if (accept) {
        check(state->_timestamp == 1.03 && state->_imu->vel().norm() <= limit, "accepted invalid velocity");
        if (gyro != 0)
            check(state->_imu->vel().norm() > .03, "control must reproduce original overshoot");
    } else {
        if (std::isfinite(gyro))
            check(std::string(trace.zero) == "拒绝：更新后速度超限", "wrong rejection reason");
        check(state->_timestamp == 1. && state->_imu->value() == value &&
                  FilterMath::full_covariance(state) == before,
              "rejected ZUPT mutated filter");
    }
}

int main() {
    pooled_start();
    for (double offset : {-.003, 0., .0013063565060863664}) {
        stationary_start(offset, false);
        stationary_start(offset, true);
    }
    check_update(.01, true, .3);
    check_update(.01, false);
    check_update(0., true);
    check_update(std::numeric_limits<double>::quiet_NaN(), false);
}
