/*
 * OpenVINS: An Open Platform for Visual-Inertial Research
 * Copyright (C) 2018-2023 Patrick Geneva
 * Copyright (C) 2018-2023 Guoquan Huang
 * Copyright (C) 2018-2023 OpenVINS Contributors
 * Copyright (C) 2018-2019 Kevin Eckenhoff
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * Modified for Xingji VIO, 2026-12-29. See NOTICE.md for provenance.
 */

#include "xingji/support/console_language.hpp"
#include "xingji/observation/rest_update.hpp"
#include "xingji/diagnostics/filter_trace.hpp"

#include "xingji/observation/observation_math.hpp"

#include "xingji/tracking/track_store.hpp"
#include "xingji/tracking/track_geometry.hpp"
#include "xingji/filter/imu_integrator.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/support/colors.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/math/rotation_math.hpp"

#include <boost/date_time/posix_time/posix_time.hpp>
#include <boost/math/distributions/chi_squared.hpp>

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::fusion;

RestUpdate::RestUpdate(ObservationNoise& options, InertialNoise& noises,
                       std::shared_ptr<xingji::sensing::TrackStore> db, std::shared_ptr<ImuIntegrator> prop,
                       double gravity_mag, double zupt_max_velocity, double zupt_noise_multiplier,
                       double zupt_max_disparity)
    : _options(options), _noises(noises), _db(db), _prop(prop), _zupt_max_velocity(zupt_max_velocity),
      _zupt_noise_multiplier(zupt_noise_multiplier), _zupt_max_disparity(zupt_max_disparity) {

    // Gravity
    _gravity << 0.0, 0.0, gravity_mag;

    // Save our raw pixel noise squared
    _noises.sigma_w_2 = std::pow(_noises.sigma_w, 2);
    _noises.sigma_a_2 = std::pow(_noises.sigma_a, 2);
    _noises.sigma_wb_2 = std::pow(_noises.sigma_wb, 2);
    _noises.sigma_ab_2 = std::pow(_noises.sigma_ab, 2);

    // Initialize the chi squared test table with confidence level 0.95
    // https://github.com/KumarRobotics/msckf_vio/blob/050c50defa5a7fd9a04c1eed5687b405f02919b5/src/msckf_vio.cpp#L215-L221
    for (int i = 1; i < 1000; i++) {
        boost::math::chi_squared chi_squared_dist(i);
        chi_squared_table[i] = boost::math::quantile(chi_squared_dist, 0.95);
    }
}

bool RestUpdate::try_update(std::shared_ptr<FilterState> state, double timestamp) {

    auto* trace = FilterTrace::current();
    // Return if we don't have any imu data yet
    if (imu_data.empty()) {
        if (trace)
            trace->zero = "无惯性数据";
        last_zupt_state_timestamp = 0.0;
        return false;
    }

    // Return if the state is already at the desired time
    if (state->_timestamp == timestamp) {
        if (trace)
            trace->zero = "同一时刻";
        last_zupt_state_timestamp = 0.0;
        return false;
    }

    // Set the last time offset value if we have just started the system up
    if (!have_last_prop_time_offset) {
        last_prop_time_offset = state->_calib_dt_CAMtoIMU->value()(0);
        have_last_prop_time_offset = true;
    }

    // assert that the time we are requesting is in the future
    // assert(timestamp > state->_timestamp);

    // Get what our IMU-camera offset should be (t_imu = t_cam + calib_dt)
    double t_off_new = state->_calib_dt_CAMtoIMU->value()(0);

    // First lets construct an IMU vector of measurements we need
    // double time0 = state->_timestamp+t_off_new;
    double time0 = state->_timestamp + last_prop_time_offset;
    double time1 = timestamp + t_off_new;

    // Select bounding inertial measurements
    std::vector<xingji::sensing::InertialSample> imu_recent =
        ImuIntegrator::slice_imu_interval(imu_data, time0, time1);

    // Move forward in time
    last_prop_time_offset = t_off_new;

    // Check that we have at least one measurement to propagate with
    if (imu_recent.size() < 2) {
        if (trace)
            trace->zero = "惯性样本不足";
        PRINT_WARNING(XINGJI_TEXT(RED
                                  "[ZUPT]: There are no IMU data to check for zero velocity with!!\n" RESET,
                                  RED "【零速更新】无惯性数据，无法判断是否静止。\n" RESET));
        last_zupt_state_timestamp = 0.0;
        return false;
    }

    // If we should integrate the acceleration and say the velocity should be zero
    // Also if we should still inflate the bias based on their random walk noises
    bool integrated_accel_constraint = false; // untested
    bool model_time_varying_bias = true;
    bool override_with_disparity_check = true;
    bool explicitly_enforce_zero_motion = false;

    // Order of our Jacobian
    std::vector<std::shared_ptr<StateBlock>> Hx_order;
    Hx_order.push_back(state->_imu->q());
    Hx_order.push_back(state->_imu->bg());
    Hx_order.push_back(state->_imu->ba());
    if (integrated_accel_constraint) {
        Hx_order.push_back(state->_imu->v());
    }

    // Large final matrices used for update (we will compress these)
    int h_size = (integrated_accel_constraint) ? 12 : 9;
    int m_size = 6 * ((int)imu_recent.size() - 1);
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m_size, h_size);
    Eigen::VectorXd res = Eigen::VectorXd::Zero(m_size);

    // IMU intrinsic calibration estimates (static)
    Eigen::Matrix3d Dw = FilterState::Dm(state->_options.imu_model, state->_calib_imu_dw->value());
    Eigen::Matrix3d Da = FilterState::Dm(state->_options.imu_model, state->_calib_imu_da->value());
    Eigen::Matrix3d Tg = FilterState::Tg(state->_calib_imu_tg->value());

    // Loop through all our IMU and construct the residual and Jacobian
    // TODO: should add jacobians here in respect to IMU intrinsics!!
    // State order is: [q_GtoI, bg, ba, v_IinG]
    // Measurement order is: [w_true = 0, a_true = 0 or v_k+1 = 0]
    // w_true = w_m - bw - nw
    // a_true = a_m - ba - R*g - na
    // v_true = v_k - g*dt + R^T*(a_m - ba - na)*dt
    double dt_summed = 0;
    for (size_t i = 0; i < imu_recent.size() - 1; i++) {

        // Precomputed values
        double dt = imu_recent.at(i + 1).timestamp - imu_recent.at(i).timestamp;
        Eigen::Vector3d a_hat =
            state->_calib_imu_ACCtoIMU->Rot() * Da * (imu_recent.at(i).am - state->_imu->bias_a());
        Eigen::Vector3d w_hat = state->_calib_imu_GYROtoIMU->Rot() * Dw *
                                (imu_recent.at(i).wm - state->_imu->bias_g() - Tg * a_hat);

        // Measurement noise (convert from continuous to discrete)
        // NOTE: The dt time might be different if we have "cut" any imu measurements
        // NOTE: We are performing "whittening" thus, we will decompose R_meas^-1 = L*L^t
        // NOTE: This is then multiplied to the residual and Jacobian (equivalent to just updating with R_meas)
        // NOTE: See Maybeck Stochastic Models, Estimation, and Control Vol. 1 Equations (7-21a)-(7-21c)
        double w_omega = std::sqrt(dt) / _noises.sigma_w;
        double w_accel = std::sqrt(dt) / _noises.sigma_a;
        double w_accel_v = 1.0 / (std::sqrt(dt) * _noises.sigma_a);

        // Measurement residual (true value is zero)
        res.block(6 * i + 0, 0, 3, 1) = -w_omega * w_hat;
        if (!integrated_accel_constraint) {
            res.block(6 * i + 3, 0, 3, 1) = -w_accel * (a_hat - state->_imu->Rot() * _gravity);
        } else {
            res.block(6 * i + 3, 0, 3, 1) = -w_accel_v * (state->_imu->vel() - _gravity * dt +
                                                          state->_imu->Rot().transpose() * a_hat * dt);
        }

        // Measurement Jacobian
        Eigen::Matrix3d R_GtoI_jacob = (state->_options.do_fej) ? state->_imu->Rot_fej() : state->_imu->Rot();
        H.block(6 * i + 0, 3, 3, 3) = -w_omega * Eigen::Matrix3d::Identity();
        if (!integrated_accel_constraint) {
            H.block(6 * i + 3, 0, 3, 3) = -w_accel * skew_x(R_GtoI_jacob * _gravity);
            H.block(6 * i + 3, 6, 3, 3) = -w_accel * Eigen::Matrix3d::Identity();
        } else {
            H.block(6 * i + 3, 0, 3, 3) = -w_accel_v * R_GtoI_jacob.transpose() * skew_x(a_hat) * dt;
            H.block(6 * i + 3, 6, 3, 3) = -w_accel_v * R_GtoI_jacob.transpose() * dt;
            H.block(6 * i + 3, 9, 3, 3) = w_accel_v * Eigen::Matrix3d::Identity();
        }
        dt_summed += dt;
    }

    // Compress the system (we should be over determined)
    ObservationMath::measurement_compress_inplace(H, res);
    if (H.rows() < 1) {
        if (trace)
            trace->zero = "无有效约束";
        return false;
    }

    // Multiply our noise matrix by a fixed amount
    // We typically need to treat the IMU as being "worst" to detect / not become overconfident
    Eigen::MatrixXd R = _zupt_noise_multiplier * Eigen::MatrixXd::Identity(res.rows(), res.rows());

    // Next propagate the biases forward in time
    // NOTE: G*Qd*G^t = dt*Qd*dt = dt*(1/dt*Qc)*dt = dt*Qc
    Eigen::MatrixXd Q_bias = Eigen::MatrixXd::Identity(6, 6);
    Q_bias.block(0, 0, 3, 3) *= dt_summed * _noises.sigma_wb_2;
    Q_bias.block(3, 3, 3, 3) *= dt_summed * _noises.sigma_ab_2;

    // Chi2 distance check
    // NOTE: we also append the propagation we "would do before the update" if this was to be accepted (just the bias evolution)
    // NOTE: we don't propagate first since if we fail the chi2 then we just want to return and do normal logic
    Eigen::MatrixXd P_marg = FilterMath::marginal_covariance(state, Hx_order);
    if (model_time_varying_bias) {
        P_marg.block(3, 3, 6, 6) += Q_bias;
    }
    Eigen::MatrixXd S = H * P_marg * H.transpose() + R;
    const Eigen::LLT<Eigen::MatrixXd> factor(S);
    if (factor.info() != Eigen::Success || !res.allFinite()) {
        last_zupt_state_timestamp = 0.0;
        last_zupt_count = 0;
        if (trace)
            trace->zero = "拒绝：无效零速残差或协方差";
        return false;
    }
    const Eigen::VectorXd innovation = factor.solve(res);
    const double chi2 = res.dot(innovation);
    if (!std::isfinite(chi2)) {
        last_zupt_state_timestamp = 0.0;
        last_zupt_count = 0;
        if (trace)
            trace->zero = "拒绝：无效零速卡方值";
        return false;
    }

    // Get our threshold (we precompute up to 1000 but handle the case that it is more)
    double chi2_check;
    if (res.rows() < 1000) {
        chi2_check = chi_squared_table[res.rows()];
    } else {
        boost::math::chi_squared chi_squared_dist(res.rows());
        chi2_check = boost::math::quantile(chi_squared_dist, 0.95);
        PRINT_WARNING(XINGJI_TEXT(YELLOW "[ZUPT]: chi2_check over the residual limit - %d\n" RESET,
                                  YELLOW "【零速更新】残差维数超出卡方查表范围：%d\n" RESET),
                      (int)res.rows());
    }

    // Check if the image disparity
    bool disparity_passed = false;
    if (override_with_disparity_check) {

        // Get the disparity statistics from this image to the previous
        double time0_cam = state->_timestamp;
        double time1_cam = timestamp;
        int num_features = 0;
        double disp_avg = 0.0;
        double disp_var = 0.0;
        TrackGeometry::compute_disparity(_db, time0_cam, time1_cam, disp_avg, disp_var, num_features);

        // Check if this disparity is enough to be classified as moving
        disparity_passed = (disp_avg < _zupt_max_disparity && num_features > 20);
        if (trace) {
            trace->disp = disp_avg;
            trace->disp_limit = _zupt_max_disparity;
            trace->disp_n = num_features;
            trace->disp_pass = disparity_passed;
        }
        if (disparity_passed) {
            PRINT_INFO(XINGJI_TEXT(CYAN "[ZUPT]: passed disparity (%.3f < %.3f, %d features)\n" RESET, CYAN
                                   "【零速更新】图像位移检验通过：%.3f < %.3f 像素，特征点 %d 个\n" RESET),
                       disp_avg, _zupt_max_disparity, (int)num_features);
        } else {
            PRINT_DEBUG(
                XINGJI_TEXT(
                    YELLOW "[ZUPT]: failed disparity (%.3f > %.3f, %d features)\n" RESET, YELLOW
                    "【零速更新】图像位移检验未通过：平均位移 %.3f 像素，门限 %.3f 像素，特征点 %d 个\n" RESET),
                disp_avg, _zupt_max_disparity, (int)num_features);
        }
    }

    if (trace) {
        trace->chi = chi2;
        trace->chi_limit = _options.chi2_multipler * chi2_check;
        trace->speed = state->_imu->vel().norm();
        trace->speed_limit = _zupt_max_velocity;
    }
    // Check if we are currently zero velocity
    // We need to pass the chi2 and not be above our velocity threshold
    if (!disparity_passed &&
        (chi2 > _options.chi2_multipler * chi2_check || state->_imu->vel().norm() > _zupt_max_velocity)) {
        last_zupt_state_timestamp = 0.0;
        last_zupt_count = 0;
        if (trace)
            trace->zero = trace->speed > trace->speed_limit
                              ? (chi2 > trace->chi_limit ? "拒绝：速度和卡方超限" : "拒绝：速度超限")
                              : "拒绝：卡方超限";
        PRINT_DEBUG(
            XINGJI_TEXT(YELLOW "[ZUPT]: rejected |v_IinG| = %.3f (chi2 %.3f > %.3f)\n" RESET, YELLOW
                        "【零速更新】未接受静止判断：估计速度=%.3f 米/秒，卡方值=%.3f，门限=%.3f\n" RESET),
            state->_imu->vel().norm(), chi2, _options.chi2_multipler * chi2_check);
        return false;
    }
    // The IMU-only update constrains attitude and biases, but their cross
    // covariance with velocity can imply a large speed after a static start.
    // Test that velocity before touching the feature database or the filter.
    // The random walk added to S does not change the velocity cross block.
    // Preserve the explicitly configured visual disparity override.
    if (!disparity_passed && !integrated_accel_constraint && !explicitly_enforce_zero_motion) {
        auto order = Hx_order;
        order.push_back(state->_imu->v());
        const Eigen::MatrixXd joint = FilterMath::marginal_covariance(state, order);
        const Eigen::Vector3d predicted =
            state->_imu->vel() + joint.bottomLeftCorner(3, H.cols()) * (H.transpose() * innovation);
        if (!predicted.allFinite() || predicted.norm() > _zupt_max_velocity) {
            last_zupt_state_timestamp = 0.0;
            last_zupt_count = 0;
            if (trace)
                trace->zero = "拒绝：更新后速度超限";
            PRINT_DEBUG("[ZUPT]: predicted speed %.4f m/s exceeds stationary limit %.4f m/s\n",
                        predicted.norm(), _zupt_max_velocity);
            return false;
        }
    }
    PRINT_INFO(XINGJI_TEXT(CYAN "[ZUPT]: accepted |v_IinG| = %.3f (chi2 %.3f < %.3f)\n" RESET, CYAN
                           "【零速更新】接受静止判断：估计速度=%.3f 米/秒，卡方值=%.3f，门限=%.3f\n" RESET),
               state->_imu->vel().norm(), chi2, _options.chi2_multipler * chi2_check);

    // Do our update, only do this update if we have previously detected
    // If we have succeeded, then we should remove the current timestamp feature tracks
    // This is because we will not clone at this timestep and instead do our zero velocity update
    // NOTE: We want to keep the tracks from the second time we have called the zv-upt since this won't have a clone
    // NOTE: All future times after the second call to this function will also *not* have a clone, so we can remove those
    if (last_zupt_count >= 2) {
        _db->cleanup_measurements_exact(last_zupt_state_timestamp);
    }

    // Else we are good, update the system
    // 1) update with our IMU measurements directly
    // 2) propagate and then explicitly say that our ori, pos, and vel should be zero
    if (!explicitly_enforce_zero_motion) {

        // Next propagate the biases forward in time
        // NOTE: G*Qd*G^t = dt*Qd*dt = dt*Qc
        if (model_time_varying_bias) {
            Eigen::MatrixXd Phi_bias = Eigen::MatrixXd::Identity(6, 6);
            std::vector<std::shared_ptr<StateBlock>> Phi_order;
            Phi_order.push_back(state->_imu->bg());
            Phi_order.push_back(state->_imu->ba());
            FilterMath::predict(state, Phi_order, Phi_order, Phi_bias, Q_bias);
        }

        // Finally move the state time forward
        FilterMath::correct(state, Hx_order, H, res, R);
        state->_timestamp = timestamp;

    } else {

        // Propagate the state forward in time
        double time0_cam = last_zupt_state_timestamp;
        double time1_cam = timestamp;
        _prop->advance_and_clone(state, time1_cam);

        // Create the update system!
        H = Eigen::MatrixXd::Zero(9, 15);
        res = Eigen::VectorXd::Zero(9);
        R = Eigen::MatrixXd::Identity(9, 9);

        // residual (order is ori, pos, vel)
        Eigen::Matrix3d R_GtoI0 = state->_clones_IMU.at(time0_cam)->Rot();
        Eigen::Vector3d p_I0inG = state->_clones_IMU.at(time0_cam)->pos();
        Eigen::Matrix3d R_GtoI1 = state->_clones_IMU.at(time1_cam)->Rot();
        Eigen::Vector3d p_I1inG = state->_clones_IMU.at(time1_cam)->pos();
        res.block(0, 0, 3, 1) = -log_so3(R_GtoI0 * R_GtoI1.transpose());
        res.block(3, 0, 3, 1) = p_I1inG - p_I0inG;
        res.block(6, 0, 3, 1) = state->_imu->vel();
        res *= -1;

        // jacobian (order is q0, p0, q1, p1, v0)
        Hx_order.clear();
        Hx_order.push_back(state->_clones_IMU.at(time0_cam));
        Hx_order.push_back(state->_clones_IMU.at(time1_cam));
        Hx_order.push_back(state->_imu->v());
        if (state->_options.do_fej) {
            R_GtoI0 = state->_clones_IMU.at(time0_cam)->Rot_fej();
        }
        H.block(0, 0, 3, 3) = Eigen::Matrix3d::Identity();
        H.block(0, 6, 3, 3) = -R_GtoI0;
        H.block(3, 3, 3, 3) = -Eigen::Matrix3d::Identity();
        H.block(3, 9, 3, 3) = Eigen::Matrix3d::Identity();
        H.block(6, 12, 3, 3) = Eigen::Matrix3d::Identity();

        // noise (order is ori, pos, vel)
        R.block(0, 0, 3, 3) *= std::pow(1e-2, 2);
        R.block(3, 3, 3, 3) *= std::pow(1e-1, 2);
        R.block(6, 6, 3, 3) *= std::pow(1e-1, 2);

        // finally update and remove the old clone
        FilterMath::correct(state, Hx_order, H, res, R);
        FilterMath::marginalize(state, state->_clones_IMU.at(time1_cam));
        state->_clones_IMU.erase(time1_cam);
    }

    // Finally return
    last_zupt_state_timestamp = timestamp;
    last_zupt_count++;
    if (trace)
        trace->zero = disparity_passed ? "接受：图像判据通过" : "接受：惯性与速度判据通过";
    return true;
}
