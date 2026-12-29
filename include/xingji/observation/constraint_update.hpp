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

namespace xingji::fusion {

class FilterState;
class ShortTrackUpdate;
struct StartupBiasRegularization;

/**
 * @brief Will compute the system for our sparse features and update the filter.
 *
 * This class is responsible for computing the entire linear system for all features that are going to be used in an update.
 * This follows the original MSCKF, where we first triangulate features, we then nullspace project the feature Jacobian.
 * After this we compress all the measurements to have an efficient update and update the state.
 */
class ConstraintUpdate {

public:
    /**
   * @brief Default constructor for our MSCKF updater
   *
   * Our updater has a feature initializer which we use to initialize features as needed.
   * Also the options allow for one to tune the different parameters for update.
   *
   * @param options Updater options (include measurement noise value)
   * @param feat_init_options Feature initializer options
   */
    ConstraintUpdate(ObservationNoise& options, xingji::sensing::TriangulationConfig& feat_init_options);

    /**
   * @brief Given tracked features, this will try to use them to update the state.
   *
   * @param state State of the filter
   * @param feature_vec Features that can be used for update
   */
    void update(std::shared_ptr<FilterState> state,
                std::vector<std::shared_ptr<xingji::sensing::TrackHistory>>& feature_vec,
                ShortTrackUpdate* early = nullptr, StartupBiasRegularization* startup = nullptr,
                double single_track_step_m = 0);

protected:
    /// Options used during update
    ObservationNoise _options;

    /// Feature initializer class object
    std::shared_ptr<xingji::sensing::Triangulator> initializer_feat;

    /// Chi squared 95th percentile table (lookup would be size of residual)
    std::map<int, double> chi_squared_table;
};

} // namespace xingji::fusion
