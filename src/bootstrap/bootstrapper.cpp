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
#include "xingji/bootstrap/bootstrapper.hpp"
#include "xingji/bootstrap/initialization_policy.hpp"

#ifndef __ANDROID__
#include "xingji/bootstrap/moving_start.hpp"
#endif
#include "xingji/bootstrap/static_start.hpp"

#include "xingji/tracking/track_geometry.hpp"
#include "xingji/model/state_block.hpp"
#include "xingji/support/colors.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/math/rotation_math.hpp"
#include "xingji/model/samples.hpp"

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::bootstrap;

Bootstrapper::Bootstrapper(BootstrapConfig& params_, std::shared_ptr<xingji::sensing::TrackStore> db)
    : params(params_), _db(db) {

    // Vector of our IMU data
    imu_data = std::make_shared<std::vector<xingji::sensing::InertialSample>>();

    // Create initializers
    init_static = std::make_shared<StaticStart>(params, _db, imu_data);
#ifndef __ANDROID__
    init_dynamic = std::make_shared<MovingStart>(params, _db, imu_data);
#else
    init_dynamic = nullptr;
#endif
}

void Bootstrapper::feed_imu(const xingji::sensing::InertialSample& message, double oldest_time) {

    // Append it to our vector
    imu_data->emplace_back(message);

    // Sort our imu data (handles any out of order measurements)
    // std::sort(imu_data->begin(), imu_data->end(), [](const IMUDATA i, const IMUDATA j) {
    //    return i.timestamp < j.timestamp;
    //});

    // Loop through and delete imu messages that are older than our requested time
    // std::cout << "INIT: imu_data.size() " << imu_data->size() << std::endl;
    if (oldest_time != -1) {
        auto it0 = imu_data->begin();
        while (it0 != imu_data->end()) {
            if (it0->timestamp < oldest_time) {
                it0 = imu_data->erase(it0);
            } else {
                it0++;
            }
        }
    }
}

bool Bootstrapper::initialize(double& timestamp, Eigen::MatrixXd& covariance,
                              std::vector<std::shared_ptr<xingji::model::StateBlock>>& order,
                              std::shared_ptr<xingji::model::InertialState> t_imu, bool wait_for_jerk,
                              size_t pending_pairs) {
    dynamic_success = false;

    // Get the newest and oldest timestamps we will try to initialize between!
    double newest_cam_time = -1;
    for (auto const& feat : _db->get_internal_data()) {
        for (auto const& camtimepair : feat.second->timestamps) {
            for (auto const& time : camtimepair.second) {
                newest_cam_time = std::max(newest_cam_time, time);
            }
        }
    }
    double oldest_time = newest_cam_time - params.init_window_time - 0.10;
    if (newest_cam_time < 0 || oldest_time < 0) {
        return false;
    }

    // Remove all measurements that are older then our initialization window
    // Then we will try to use all features that are in the feature database!
    _db->cleanup_measurements(oldest_time);
    auto it_imu = imu_data->begin();
    while (it_imu != imu_data->end() && it_imu->timestamp < oldest_time + params.calib_camimu_dt) {
        it_imu = imu_data->erase(it_imu);
    }

    // Compute the disparity of the system at the current timestep
    // If disparity is zero or negative we will always use the static initializer
    bool disparity_detected_moving_1to0 = false;
    bool disparity_detected_moving_2to1 = false;
    if (params.init_max_disparity > 0) {

        // Get the disparity statistics from this image to the previous
        // Only compute the disparity for the oldest half of the initialization period
        double newest_time_allowed = newest_cam_time - 0.5 * params.init_window_time;
        int num_features0 = 0;
        int num_features1 = 0;
        double avg_disp0, avg_disp1;
        double var_disp0, var_disp1;
        TrackGeometry::compute_disparity(_db, avg_disp0, var_disp0, num_features0, newest_time_allowed);
        TrackGeometry::compute_disparity(_db, avg_disp1, var_disp1, num_features1, newest_cam_time,
                                         newest_time_allowed);

        // Return if we can't compute the disparity
        int feat_thresh = 15;
        if (num_features0 < feat_thresh || num_features1 < feat_thresh) {
            PRINT_WARNING(
                XINGJI_TEXT(
                    YELLOW "[init]: not enough feats to compute disp: %d,%d < %d\n" RESET, YELLOW
                    "【初始化】两段图像的有效特征点数为 %d、%d；每段至少需要 %d 个，暂不能计算图像位移。\n" RESET),
                num_features0, num_features1, feat_thresh);
            return false;
        }

        // Check if it passed our check!
        PRINT_INFO(XINGJI_TEXT(YELLOW "[init]: disparity is %.3f,%.3f (%.2f thresh)\n" RESET, YELLOW
                               "【初始化】两段平均图像位移：%.3f、%.3f 像素（门限 %.2f 像素）\n" RESET),
                   avg_disp0, avg_disp1, params.init_max_disparity);
        disparity_detected_moving_1to0 = (avg_disp0 > params.init_max_disparity);
        disparity_detected_moving_2to1 = (avg_disp1 > params.init_max_disparity);
    }

    // Use our static initializer!
    // CASE1: if our disparity says we were static in last window and have moved in the newest, we have a jerk
    // CASE2: if both disparities are below the threshold, then the platform has been stationary during both periods
    bool has_jerk = (!disparity_detected_moving_1to0 && disparity_detected_moving_2to1);
    bool is_still = (!disparity_detected_moving_1to0 && !disparity_detected_moving_2to1);
    const auto path = initialization_path(has_jerk, is_still, wait_for_jerk, params.init_imu_thresh > 0.0,
                                          params.init_dyn_use, pending_pairs);
    if (path == InitPath::Static) {
        PRINT_DEBUG(GREEN "[init]: USING STATIC INITIALIZER METHOD!\n" RESET);
        return init_static->initialize(timestamp, covariance, order, t_imu, wait_for_jerk);
    } else if (path == InitPath::Dynamic) {
#ifndef __ANDROID__
        PRINT_DEBUG(GREEN "[init]: USING DYNAMIC INITIALIZER METHOD!\n" RESET);
        std::map<double, std::shared_ptr<xingji::model::RigidPose>> _clones_IMU;
        std::unordered_map<size_t, std::shared_ptr<xingji::model::MapPoint>> _features_SLAM;
        if (init_dynamic) {
            dynamic_success =
                init_dynamic->initialize(timestamp, covariance, order, t_imu, _clones_IMU, _features_SLAM);
            return dynamic_success;
        }
#else
        PRINT_ERROR(
            RED "[init]: DYNAMIC INITIALIZER not available on Android (Ceres Solver not included)\n" RESET);
#endif
    } else {
        if (params.init_dyn_use && !is_still) {
            PRINT_DEBUG("[init]: deferring dynamic solve while draining %zu queued stereo pairs\n",
                        pending_pairs);
            return false;
        }
        std::string msg = (has_jerk) ? "" : XINGJI_TEXT("no accel jerk detected", "未检测到加速度突变");
        msg += (has_jerk || is_still) ? "" : ", ";
        msg += (is_still) ? "" : XINGJI_TEXT("platform moving too much", "设备运动过大");
        PRINT_INFO(XINGJI_TEXT(YELLOW "[init]: failed static init: %s\n" RESET,
                               YELLOW "【初始化】静态初始化未通过：%s\n" RESET),
                   msg.c_str());
    }
    return false;
}
