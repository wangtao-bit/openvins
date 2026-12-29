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
#include "xingji/bootstrap/static_start.hpp"

#include "xingji/bootstrap/bootstrap_math.hpp"

#include "xingji/tracking/track_geometry.hpp"
#include "xingji/model/inertial_state.hpp"
#include "xingji/support/colors.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/math/rotation_math.hpp"
#include "xingji/model/samples.hpp"
#include <cmath>

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::bootstrap;

bool StaticStart::initialize(double& timestamp, Eigen::MatrixXd& covariance,
                             std::vector<std::shared_ptr<StateBlock>>& order,
                             std::shared_ptr<InertialState> t_imu, bool wait_for_jerk) {

    // Return if we don't have any measurements
    if (imu_data->size() < 2) {
        return false;
    }

    // Newest and oldest imu timestamp
    double newesttime = imu_data->at(imu_data->size() - 1).timestamp;
    double oldesttime = imu_data->at(0).timestamp;

    // Return if we don't have enough for two windows
    if (!std::isfinite(newesttime - oldesttime) || newesttime - oldesttime < params.init_window_time) {
        PRINT_INFO(XINGJI_TEXT(
            YELLOW "[init-s]: unable to select window of IMU readings, not enough readings\n" RESET,
            YELLOW "【静态初始化】惯性数据不足，等待积累到完整时间窗。\n" RESET));
        return false;
    }

    // First lets collect a window of IMU readings from the newest measurement to the oldest
    std::vector<InertialSample> window_1to0, window_2to1;
    for (const InertialSample& data : *imu_data) {
        if (!std::isfinite(data.timestamp) || !data.wm.allFinite() || !data.am.allFinite())
            return false;
        if (data.timestamp > newesttime - 0.5 * params.init_window_time &&
            data.timestamp <= newesttime - 0.0 * params.init_window_time) {
            window_1to0.push_back(data);
        }
        if (data.timestamp > newesttime - 1.0 * params.init_window_time &&
            data.timestamp <= newesttime - 0.5 * params.init_window_time) {
            window_2to1.push_back(data);
        }
    }

    // Return if both of these failed
    if (window_1to0.size() < 2 || window_2to1.size() < 2) {
        PRINT_INFO(XINGJI_TEXT(
            YELLOW "[init-s]: unable to select window of IMU readings, not enough readings\n" RESET,
            YELLOW "【静态初始化】惯性数据不足，等待积累到完整时间窗。\n" RESET));
        return false;
    }

    // Calculate the sample variance for the newest window from 1 to 0
    Eigen::Vector3d a_avg_1to0 = Eigen::Vector3d::Zero();
    for (const InertialSample& data : window_1to0) {
        a_avg_1to0 += data.am;
    }
    a_avg_1to0 /= (int)window_1to0.size();
    double a_var_1to0 = 0;
    for (const InertialSample& data : window_1to0) {
        a_var_1to0 += (data.am - a_avg_1to0).dot(data.am - a_avg_1to0);
    }
    a_var_1to0 = std::sqrt(a_var_1to0 / ((int)window_1to0.size() - 1));

    // Calculate the sample variance for the second newest window from 2 to 1
    Eigen::Vector3d a_avg_2to1 = Eigen::Vector3d::Zero();
    Eigen::Vector3d w_avg_2to1 = Eigen::Vector3d::Zero();
    for (const InertialSample& data : window_2to1) {
        a_avg_2to1 += data.am;
        w_avg_2to1 += data.wm;
    }
    a_avg_2to1 = a_avg_2to1 / window_2to1.size();
    w_avg_2to1 = w_avg_2to1 / window_2to1.size();
    double a_var_2to1 = 0;
    for (const InertialSample& data : window_2to1) {
        a_var_2to1 += (data.am - a_avg_2to1).dot(data.am - a_avg_2to1);
    }
    a_var_2to1 = std::sqrt(a_var_2to1 / ((int)window_2to1.size() - 1));
    PRINT_DEBUG(YELLOW "[init-s]: IMU excitation stats: %.3f,%.3f\n" RESET, a_var_2to1, a_var_1to0);

    // If it is below the threshold and we want to wait till we detect a jerk
    if (a_var_1to0 < params.init_imu_thresh && wait_for_jerk) {
        PRINT_INFO(XINGJI_TEXT(YELLOW "[init-s]: no IMU excitation, below threshold %.3f < %.3f\n" RESET,
                               YELLOW "【静态初始化】惯性测量变化不足：%.3f < %.3f\n" RESET),
                   a_var_1to0, params.init_imu_thresh);
        return false;
    }

    // We should also check that the old state was below the threshold!
    // This is the case when we have started up moving, and thus we need to wait for a period of stationary motion
    if (a_var_2to1 > params.init_imu_thresh && wait_for_jerk) {
        PRINT_INFO(XINGJI_TEXT(YELLOW "[init-s]: to much IMU excitation, above threshold %.3f > %.3f\n" RESET,
                               YELLOW "【静态初始化】惯性测量变化过大：%.3f > %.3f\n" RESET),
                   a_var_2to1, params.init_imu_thresh);
        return false;
    }

    // If it is above the threshold and we are not waiting for a jerk
    // Then we are not stationary (i.e. moving) so we should wait till we are
    if ((a_var_1to0 > params.init_imu_thresh || a_var_2to1 > params.init_imu_thresh) && !wait_for_jerk) {
        PRINT_INFO(XINGJI_TEXT(YELLOW
                               "[init-s]: to much IMU excitation, above threshold %.3f,%.3f > %.3f\n" RESET,
                               YELLOW "【静态初始化】惯性测量变化过大：%.3f、%.3f，门限 %.3f\n" RESET),
                   a_var_2to1, a_var_1to0, params.init_imu_thresh);
        return false;
    }

    // With ZUPT enabled both image halves must already have passed the stillness test.
    // Pool them only for small, consistent rates on a continuous time grid. Keep
    // the original epoch so the first propagation covers the same observations.
    // During jerk initialization the second half contains motion by definition.
    const double gyro_sigma = params.init_static_gyro_sigma;
    bool pooled = false;
    if (!wait_for_jerk && params.init_max_disparity > 0 && gyro_sigma >= 1e-4 && gyro_sigma < 0.02 &&
        window_2to1.size() >= 20 && window_1to0.size() >= 20 && a_var_2to1 < 0.5 && a_var_1to0 < 0.5 &&
        (a_avg_2to1 - a_avg_1to0).norm() < 0.2 && std::abs(a_avg_2to1.norm() - params.gravity_mag) < 0.3) {
        const size_t count = window_2to1.size() + window_1to0.size();
        const double period = params.init_window_time / count;
        double previous = newesttime - params.init_window_time;
        auto quiet = [&](const std::vector<InertialSample>& window) {
            double rate_sq = 0.0;
            for (const auto& sample : window) {
                const double dt = sample.timestamp - previous;
                if (dt <= 0 || dt > 2.5 * period)
                    return false;
                previous = sample.timestamp;
                rate_sq += sample.wm.squaredNorm();
            }
            return rate_sq / window.size() < 0.06 * 0.06;
        };
        Eigen::Vector3d w_sum = Eigen::Vector3d::Zero();
        for (const auto& sample : window_1to0)
            w_sum += sample.wm;
        const Eigen::Vector3d w_recent = w_sum / window_1to0.size();
        if (quiet(window_2to1) && quiet(window_1to0) && w_recent.norm() < 0.02 && w_avg_2to1.norm() < 0.02 &&
            (w_recent - w_avg_2to1).norm() < 0.01) {
            a_avg_2to1 = (window_2to1.size() * a_avg_2to1 + window_1to0.size() * a_avg_1to0) / count;
            w_avg_2to1 = (window_2to1.size() * w_avg_2to1 + w_sum) / count;
            pooled = true;
        }
    }
    if (!a_avg_2to1.allFinite() || a_avg_2to1.norm() < 1e-6 || !w_avg_2to1.allFinite())
        return false;

    // Get rotation with z axis aligned with -g (z_in_G=0,0,1)
    Eigen::Vector3d z_axis = a_avg_2to1 / a_avg_2to1.norm();
    Eigen::Matrix3d Ro;
    BootstrapMath::gram_schmidt(z_axis, Ro);
    Eigen::Vector4d q_GtoI = rot_2_quat(Ro);

    // Set our biases equal to our noise (subtract our gravity from accelerometer bias)
    Eigen::Vector3d gravity_inG;
    gravity_inG << 0.0, 0.0, params.gravity_mag;
    Eigen::Vector3d bg = w_avg_2to1;
    Eigen::Vector3d ba = a_avg_2to1 - quat_2_Rot(q_GtoI) * gravity_inG;

    // Set our state variables
    // Both initializers return camera time. Propagation adds the calibrated
    // offset when it looks up the first IMU sample (t_imu = t_cam + dt).
    timestamp = window_2to1.back().timestamp - params.calib_camimu_dt;
    Eigen::VectorXd imu_state = Eigen::VectorXd::Zero(16);
    imu_state.block(0, 0, 4, 1) = q_GtoI;
    imu_state.block(10, 0, 3, 1) = bg;
    imu_state.block(13, 0, 3, 1) = ba;
    assert(t_imu != nullptr);
    t_imu->set_value(imu_state);
    t_imu->set_fej(imu_state);

    // Create base covariance and its covariance ordering
    order.clear();
    order.push_back(t_imu);
    covariance = std::pow(0.02, 2) * Eigen::MatrixXd::Identity(t_imu->size(), t_imu->size());
    covariance.block(0, 0, 3, 3) = std::pow(0.02, 2) * Eigen::Matrix3d::Identity(); // q
    covariance.block(3, 3, 3, 3) = std::pow(0.05, 2) * Eigen::Matrix3d::Identity(); // p
    covariance.block(6, 6, 3, 3) = std::pow(0.01, 2) * Eigen::Matrix3d::Identity(); // v (static)

    if (pooled) {
        covariance.block<3, 3>(9, 9) = (gyro_sigma * gyro_sigma) * Eigen::Matrix3d::Identity();
        PRINT_INFO("[init-s]: pooled stationary gyro prior, sigma = %.5f rad/s\n", gyro_sigma);
    }

    // A VIO system has 4dof unobservable directions which can be arbitrarily picked.
    // This means that on startup, we can fix the yaw and position to be 100 percent known.
    // TODO: why can't we set these to zero and get a good NEES realworld result?
    // Thus, after determining the global to current IMU orientation after initialization, we can propagate the global error
    // into the new IMU pose. In this case the position is directly equivalent, but the orientation needs to be propagated.
    // We propagate the global orientation into the current local IMU frame
    // R_GtoI = R_GtoI*R_GtoG -> H = R_GtoI
    // Eigen::Matrix3d R_GtoI = quat_2_Rot(q_GtoI);
    // covariance(2, 2) = std::pow(1e-4, 2);
    // covariance.block(0, 0, 3, 3) = R_GtoI * covariance.block(0, 0, 3, 3) * R_GtoI.transpose();
    // covariance.block(3, 3, 3, 3) = std::pow(1e-3, 2) * Eigen::Matrix3d::Identity();

    // Return :D
    return true;
}
