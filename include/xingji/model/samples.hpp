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

#include <Eigen/Eigen>
#include <opencv2/opencv.hpp>
#include <vector>

namespace xingji::sensing {

/**
 * @brief Struct for a single imu measurement (time, wm, am)
 */
struct InertialSample {

    /// Timestamp of the reading
    double timestamp;

    /// Gyroscope reading, angular velocity (rad/s)
    Eigen::Matrix<double, 3, 1> wm;

    /// Accelerometer reading, linear acceleration (m/s^2)
    Eigen::Matrix<double, 3, 1> am;

    /// Optional PX4 SensorCombined metadata. Zero integration times mean unavailable.
    unsigned gyro_dt_us = 0, accel_dt_us = 0;
    unsigned gyro_cal = 0, accel_cal = 0;

    /// Sort function to allow for using of STL containers
    bool operator<(const InertialSample& other) const { return timestamp < other.timestamp; }
};

/**
 * @brief Struct for a collection of camera measurements.
 *
 * For each image we have a camera id and timestamp that it occured at.
 * If there are multiple cameras we will treat it as pair-wise stereo tracking.
 */
struct ImageBatch {

    /// Timestamp of the reading
    double timestamp;

    /// Camera ids for each of the images collected
    std::vector<int> sensor_ids;

    /// Raw image we have collected for each camera
    std::vector<cv::Mat> images;

    /// Tracking masks for each camera we have
    std::vector<cv::Mat> masks;

    /// Sort function to allow for using of STL containers
    bool operator<(const ImageBatch& other) const {
        if (timestamp == other.timestamp) {
            int id = *std::min_element(sensor_ids.begin(), sensor_ids.end());
            int id_other = *std::min_element(other.sensor_ids.begin(), other.sensor_ids.end());
            return id < id_other;
        } else {
            return timestamp < other.timestamp;
        }
    }
};

} // namespace xingji::sensing
