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

#include "xingji/tracking/image_tracker.hpp"

namespace xingji::sensing {

/**
 * @brief Simulated tracker for when we already have uv measurements!
 *
 * This class should be used when we are using the @ref xingji::fusion::Simulator class to generate measurements.
 * It simply takes the resulting simulation data and appends it to the internal feature database.
 */
class SyntheticTracker : public ImageTracker {

public:
    /**
   * @brief Public constructor with configuration variables
   * @param cameras camera calibration object which has all camera intrinsics in it
   * @param numaruco the max id of the arucotags, so we ensure that we start our non-auroc features above this value
   */
    SyntheticTracker(std::unordered_map<size_t, std::shared_ptr<CameraModel>> cameras, int numaruco)
        : ImageTracker(cameras, 0, numaruco, false, HistogramMethod::NONE) {}

    /**
   * @brief Process a new image
   * @warning This function should not be used!! Use @ref process_simulation() instead.
   * @param message Contains our timestamp, images, and camera ids
   */
    void track_images(const ImageBatch& message) override {
        PRINT_ERROR(RED "[SIM]: SIM TRACKER FEED NEW CAMERA CALLED!!!\n" RESET);
        PRINT_ERROR(RED "[SIM]: THIS SHOULD NEVER HAPPEN!\n" RESET);
        std::exit(EXIT_FAILURE);
    }

    /**
   * @brief Feed function for a synchronized simulated cameras
   * @param timestamp Time that this image was collected
   * @param camids Camera ids that we have simulated measurements for
   * @param feats Raw uv simulated measurements
   */
    void process_simulation(double timestamp, const std::vector<int>& camids,
                            const std::vector<std::vector<std::pair<size_t, Eigen::VectorXf>>>& feats);
};

} // namespace xingji::sensing
