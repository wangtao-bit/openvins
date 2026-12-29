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

#pragma once

#include "xingji/bootstrap/bootstrap_config.hpp"

namespace xingji::sensing {
class TrackStore;
struct InertialSample;
} // namespace xingji::sensing
namespace xingji::model {
class StateBlock;
class InertialState;
} // namespace xingji::model

namespace xingji::bootstrap {

/**
 * @brief Initializer for a static visual-inertial system.
 *
 * This implementation that assumes that the imu starts from standing still.
 * To initialize from standstill:
 * 1. Collect all inertial measurements
 * 2. See if within the last window there was a jump in acceleration
 * 3. If the jump is past our threshold we should init (i.e. we have started moving)
 * 4. Use the *previous* window, which should have been stationary to initialize orientation
 * 5. Return a roll and pitch aligned with gravity and biases.
 *
 */
class StaticStart {

public:
    /**
   * @brief Default constructor
   * @param params_ Parameters loaded from either ROS or CMDLINE
   * @param db Feature tracker database with all features in it
   * @param imu_data_ Shared pointer to our IMU vector of historical information
   */
    explicit StaticStart(BootstrapConfig& params_, std::shared_ptr<xingji::sensing::TrackStore> db,
                         std::shared_ptr<std::vector<xingji::sensing::InertialSample>> imu_data_)
        : params(params_), _db(db), imu_data(imu_data_) {}

    /**
   * @brief Try to get the initialized system using just the imu
   *
   * This will check if we have had a large enough jump in our acceleration.
   * If we have then we will use the period of time before this jump to initialize the state.
   * This assumes that our imu is sitting still and is not moving (so this would fail if we are experiencing constant acceleration).
   *
   * In the case that we do not wait for a jump (i.e. `wait_for_jerk` is false), then the system will try to initialize as soon as possible.
   * This is only recommended if you have zero velocity update enabled to handle the stationary cases.
   * Both halves must pass the accelerometer test. With init_static_gyro_sigma enabled, consistent low-rate halves
   * can contribute jointly to the initial means and gyro prior. The state epoch remains at the end of the older half.
   *
   * @param[out] timestamp Camera time corresponding to the last IMU sample of the stationary half-window
   * @param[out] covariance Calculated covariance of the returned state
   * @param[out] order Order of the covariance matrix
   * @param[out] t_imu Our imu type element
   * @param wait_for_jerk If true we will wait for a "jerk"
   * @return True if we have successfully initialized our system
   */
    bool initialize(double& timestamp, Eigen::MatrixXd& covariance,
                    std::vector<std::shared_ptr<xingji::model::StateBlock>>& order,
                    std::shared_ptr<xingji::model::InertialState> t_imu, bool wait_for_jerk = true);

private:
    /// Initialization parameters
    BootstrapConfig params;

    /// Feature tracker database with all features in it
    std::shared_ptr<xingji::sensing::TrackStore> _db;

    /// Our history of IMU messages (time, angular, linear)
    std::shared_ptr<std::vector<xingji::sensing::InertialSample>> imu_data;
};

} // namespace xingji::bootstrap
