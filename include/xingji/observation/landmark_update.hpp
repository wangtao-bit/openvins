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
#include <memory>

#include "xingji/tracking/triangulation_config.hpp"

#include "xingji/observation/observation_noise.hpp"

namespace xingji::sensing {
class TrackHistory;
class Triangulator;
} // namespace xingji::sensing
namespace xingji::model {
class MapPoint;
} // namespace xingji::model

namespace xingji::fusion {

class FilterState;

/**
 * @brief Will compute the system for our sparse SLAM features and update the filter.
 *
 * This class is responsible for performing delayed feature initialization, SLAM update, and
 * SLAM anchor change for anchored feature representations.
 */
class LandmarkUpdate {

public:
    /**
   * @brief Default constructor for our SLAM updater
   *
   * Our updater has a feature initializer which we use to initialize features as needed.
   * Also the options allow for one to tune the different parameters for update.
   *
   * @param options_slam Updater options (include measurement noise value) for SLAM features
   * @param options_aruco Updater options (include measurement noise value) for ARUCO features
   * @param feat_init_options Feature initializer options
   */
    LandmarkUpdate(ObservationNoise& options_slam, ObservationNoise& options_aruco,
                   xingji::sensing::TriangulationConfig& feat_init_options);

    /**
   * @brief Given tracked SLAM features, this will try to use them to update the state.
   * @param state State of the filter
   * @param feature_vec Features that can be used for update
   */
    void update(std::shared_ptr<FilterState> state,
                std::vector<std::shared_ptr<xingji::sensing::TrackHistory>>& feature_vec);

    /**
   * @brief Given max track features, this will try to use them to initialize them in the state.
   * @param state State of the filter
   * @param feature_vec Features that can be used for update
   */
    void delayed_init(std::shared_ptr<FilterState> state,
                      std::vector<std::shared_ptr<xingji::sensing::TrackHistory>>& feature_vec,
                      double position_budget_m = 0);

    /**
   * @brief Will change SLAM feature anchors if it will be marginalized
   *
   * Makes sure that if any clone is about to be marginalized, it changes anchor representation.
   * By default, this will shift the anchor into the newest IMU clone and keep the camera calibration anchor the same.
   *
   * @param state State of the filter
   */
    void change_anchors(std::shared_ptr<FilterState> state);

protected:
    /**
   * @brief Shifts landmark anchor to new clone
   * @param state State of filter
   * @param landmark landmark whose anchor is being shifter
   * @param new_anchor_timestamp Clone timestamp we want to move to
   * @param new_cam_id Which camera frame we want to move to
   */
    void perform_anchor_change(std::shared_ptr<FilterState> state,
                               std::shared_ptr<xingji::model::MapPoint> landmark, double new_anchor_timestamp,
                               size_t new_cam_id);

    /// Options used during update for slam features
    ObservationNoise _options_slam;

    /// Options used during update for aruco features
    ObservationNoise _options_aruco;

    /// Feature initializer class object
    std::shared_ptr<xingji::sensing::Triangulator> initializer_feat;

    /// Chi squared 95th percentile table (lookup would be size of residual)
    std::map<int, double> chi_squared_table;
};

} // namespace xingji::fusion
