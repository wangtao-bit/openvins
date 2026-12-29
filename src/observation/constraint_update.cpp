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

#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/observation/constraint_update.hpp"
#include "xingji/bootstrap/initial_bias_guard.hpp"
#include "xingji/observation/single_track_weight.hpp"
#include "xingji/diagnostics/filter_trace.hpp"
#include "xingji/observation/short_track_update.hpp"

#include "xingji/observation/observation_math.hpp"

#include "xingji/tracking/track_history.hpp"
#include "xingji/tracking/triangulator.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/model/point_parameterization.hpp"
#include "xingji/support/colors.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/math/rotation_math.hpp"

#include <boost/date_time/posix_time/posix_time.hpp>
#include <boost/math/distributions/chi_squared.hpp>

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::fusion;

ConstraintUpdate::ConstraintUpdate(ObservationNoise& options,
                                   xingji::sensing::TriangulationConfig& feat_init_options)
    : _options(options) {

    // Save our raw pixel noise squared
    _options.sigma_pix_sq = std::pow(_options.sigma_pix, 2);

    // Save our feature initializer
    initializer_feat =
        std::shared_ptr<xingji::sensing::Triangulator>(new xingji::sensing::Triangulator(feat_init_options));

    // Initialize the chi squared test table with confidence level 0.95
    // https://github.com/KumarRobotics/msckf_vio/blob/050c50defa5a7fd9a04c1eed5687b405f02919b5/src/msckf_vio.cpp#L215-L221
    for (int i = 1; i < 500; i++) {
        boost::math::chi_squared chi_squared_dist(i);
        chi_squared_table[i] = boost::math::quantile(chi_squared_dist, 0.95);
    }
}

void ConstraintUpdate::update(std::shared_ptr<FilterState> state,
                              std::vector<std::shared_ptr<TrackHistory>>& feature_vec,
                              ShortTrackUpdate* early, StartupBiasRegularization* startup,
                              double single_track_step_m) {

    // Return if no features
    if (feature_vec.empty())
        return;

    // Start timing
    boost::posix_time::ptime rT0, rT1, rT2, rT3, rT4, rT5;
    rT0 = boost::posix_time::microsec_clock::local_time();

    // 0. Get all timestamps our clones are at (and thus valid measurement times)
    std::vector<double> clonetimes;
    for (const auto& clone_imu : state->_clones_IMU) {
        clonetimes.emplace_back(clone_imu.first);
    }

    // 1. Clean all feature measurements and make sure they all have valid clone times
    auto* profile = xingji::sensing::FramePerformance::current();
    const auto sample_count = [](const TrackHistory& feat) {
        size_t count = 0;
        for (const auto& entry : feat.timestamps)
            count += entry.second.size();
        return count;
    };
    auto it0 = feature_vec.begin();
    while (it0 != feature_vec.end()) {

        const bool short_on_entry = profile && sample_count(**it0) < 2;
        // Clean the feature
        (*it0)->clean_old_measurements(clonetimes);

        // Count how many measurements
        const auto ct_meas = sample_count(**it0);

        // Remove if we don't have enough
        if (ct_meas < 2) {
            (*it0)->to_delete = true;
            if (profile) {
                ++profile->msckf_short;
                if (short_on_entry)
                    ++profile->msckf_short_input;
                else
                    ++profile->msckf_short_after_clone_cleanup;
            }
            it0 = feature_vec.erase(it0);
        } else {
            it0++;
        }
    }
    rT1 = boost::posix_time::microsec_clock::local_time();

    // 2. Create vector of cloned *CAMERA* poses at each of our clone timesteps
    std::unordered_map<size_t, std::unordered_map<double, Triangulator::ClonePose>> clones_cam;
    for (const auto& clone_calib : state->_calib_IMUtoCAM) {

        // For this camera, create the vector of camera poses
        std::unordered_map<double, Triangulator::ClonePose> clones_cami;
        for (const auto& clone_imu : state->_clones_IMU) {

            // Get current camera pose
            Eigen::Matrix<double, 3, 3> R_GtoCi = clone_calib.second->Rot() * clone_imu.second->Rot();
            Eigen::Matrix<double, 3, 1> p_CioinG =
                clone_imu.second->pos() - R_GtoCi.transpose() * clone_calib.second->pos();

            // Append to our map
            clones_cami.insert({clone_imu.first, Triangulator::ClonePose(R_GtoCi, p_CioinG)});
        }

        // Append to our map
        clones_cam.insert({clone_calib.first, clones_cami});
    }

    // 3. Try to triangulate all MSCKF or new SLAM features that have measurements
    auto it1 = feature_vec.begin();
    while (it1 != feature_vec.end()) {

        // Triangulate the feature and remove if it fails
        auto* trace = FilterTrace::current();
        bool success_tri = true;
        if (initializer_feat->config().triangulate_1d) {
            success_tri = initializer_feat->triangulate_depth(*it1, clones_cam);
        } else {
            bool bad_condition = false;
            double angle_deg = 0;
            success_tri = initializer_feat->triangulate(*it1, clones_cam, trace ? &bad_condition : nullptr,
                                                        trace ? &angle_deg : nullptr);
            if (trace && std::isfinite(angle_deg)) {
                trace->angle_sum += angle_deg;
                ++trace->angle_count;
            }
            if (trace && bad_condition) {
                ++trace->ill_conditioned;
                // Split ill-conditioned tracks by observed, rotation-compensated parallax.
                // This diagnostic threshold is not a new acceptance gate.
                if (angle_deg < 1.0) {
                    ++trace->weak_angle;
                    size_t eyes = 0;
                    for (const auto& eye : (*it1)->timestamps)
                        eyes += !eye.second.empty();
                    if (eyes == 1)
                        ++trace->weak_angle_mono;
                }
            } else if (trace && !success_tri)
                ++trace->bad_depth;
        }
        if (trace && !success_tri && initializer_feat->config().triangulate_1d)
            ++trace->bad_depth;

        if (trace && success_tri)
            ++trace->triangulated;

        // Refinement requires the depth seed written by successful triangulation.
        bool success_refine = true;
        if (success_tri && initializer_feat->config().refine_features) {
            bool weak_baseline = false;
            success_refine =
                initializer_feat->refine_depth(*it1, clones_cam, trace ? &weak_baseline : nullptr);
            if (trace && !success_refine) {
                if (weak_baseline)
                    ++trace->refine_baseline;
                else
                    ++trace->refine_depth;
            }
        }

        // Remove the feature if not a success
        if (!success_tri || !success_refine) {
            (*it1)->to_delete = true;
            if (profile) {
                ++profile->msckf_geometry_reject;
                if (!success_tri)
                    ++profile->msckf_triangulation_reject;
                else
                    ++profile->msckf_refinement_reject;
            }
            it1 = feature_vec.erase(it1);
            continue;
        }
        it1++;
    }
    rT2 = boost::posix_time::microsec_clock::local_time();

    // Calculate the max possible measurement size
    size_t max_meas_size = 0;
    for (size_t i = 0; i < feature_vec.size(); i++) {
        for (const auto& pair : feature_vec.at(i)->timestamps) {
            max_meas_size += 2 * feature_vec.at(i)->timestamps[pair.first].size();
        }
    }

    // Calculate max possible state size (i.e. the size of our covariance)
    // NOTE: that when we have the single inverse depth representations, those are only 1dof in size
    size_t max_hx_size = state->max_covariance_size();
    for (auto& landmark : state->_features_SLAM) {
        max_hx_size -= landmark.second->size();
    }

    // Large Jacobian and residual of *all* features for this update
    Eigen::VectorXd res_big = Eigen::VectorXd::Zero(max_meas_size);
    Eigen::MatrixXd Hx_big = Eigen::MatrixXd::Zero(max_meas_size, max_hx_size);
    std::unordered_map<std::shared_ptr<StateBlock>, size_t> Hx_mapping;
    std::vector<std::shared_ptr<StateBlock>> Hx_order_big;
    size_t ct_jacob = 0;
    size_t ct_meas = 0;

    // 4. Compute linear system for each feature, nullspace project, and reject
    auto it2 = feature_vec.begin();
    while (it2 != feature_vec.end()) {

        // Convert our feature into our current format
        ObservationMath::LinearizedTrack feat;
        feat.featid = (*it2)->featid;
        feat.uvs = (*it2)->uvs;
        feat.uvs_norm = (*it2)->uvs_norm;
        feat.timestamps = (*it2)->timestamps;

        // If we are using single inverse depth, then it is equivalent to using the msckf inverse depth
        feat.feat_representation = state->_options.feat_rep_msckf;
        if (state->_options.feat_rep_msckf ==
            PointParameterization::Representation::ANCHORED_INVERSE_DEPTH_SINGLE) {
            feat.feat_representation = PointParameterization::Representation::ANCHORED_MSCKF_INVERSE_DEPTH;
        }

        // Save the position and its fej value
        if (PointParameterization::is_relative_representation(feat.feat_representation)) {
            feat.anchor_cam_id = (*it2)->anchor_cam_id;
            feat.anchor_clone_timestamp = (*it2)->anchor_clone_timestamp;
            feat.p_FinA = (*it2)->p_FinA;
            feat.p_FinA_fej = (*it2)->p_FinA;
        } else {
            feat.p_FinG = (*it2)->p_FinG;
            feat.p_FinG_fej = (*it2)->p_FinG;
        }

        // Our return values (feature jacobian, state jacobian, residual, and order of state jacobian)
        Eigen::MatrixXd H_f;
        Eigen::MatrixXd H_x;
        Eigen::VectorXd res;
        std::vector<std::shared_ptr<StateBlock>> Hx_order;

        // Get the Jacobian for this feature
        xingji::sensing::FrameTimer jac(xingji::sensing::FramePerformance::current(),
                                        &xingji::sensing::FramePerformance::msckf_jacobian_ms);
        ObservationMath::get_feature_jacobian_full(state, feat, H_f, H_x, res, Hx_order);

        if (auto* t = FilterTrace::current())
            t->reprojection(res.squaredNorm(), res.rows());

        // Nullspace project
        jac.stop();
        xingji::sensing::FrameTimer projection(xingji::sensing::FramePerformance::current(),
                                               &xingji::sensing::FramePerformance::msckf_projection_ms);
        ObservationMath::nullspace_project_inplace(H_f, H_x, res);

        /// Chi2 distance check
        projection.stop();
        xingji::sensing::FrameTimer gate(xingji::sensing::FramePerformance::current(),
                                         &xingji::sensing::FramePerformance::msckf_gate_ms);
        Eigen::MatrixXd P_marg = FilterMath::marginal_covariance(state, Hx_order);
        Eigen::MatrixXd S = H_x * P_marg * H_x.transpose();
        S.diagonal() += _options.sigma_pix_sq * Eigen::VectorXd::Ones(S.rows());
        double chi2 = res.dot(S.llt().solve(res));

        // Get our threshold (we precompute up to 500 but handle the case that it is more)
        double chi2_check;
        if (res.rows() < 500) {
            chi2_check = chi_squared_table[res.rows()];
        } else {
            boost::math::chi_squared chi_squared_dist(res.rows());
            chi2_check = boost::math::quantile(chi_squared_dist, 0.95);
            PRINT_WARNING(YELLOW "chi2_check over the residual limit - %d\n" RESET, (int)res.rows());
        }

        gate.stop();
        // Check if we should delete or not
        if (!std::isfinite(chi2) || chi2 > _options.chi2_multipler * chi2_check) {
            if (early)
                early->gate_reject(feat.featid, chi2 / (_options.chi2_multipler * chi2_check));
            if (auto* t = FilterTrace::current())
                ++t->gate_rejected;
            (*it2)->to_delete = true;
            if (auto* p = xingji::sensing::FramePerformance::current())
                ++p->msckf_gate_reject;
            it2 = feature_vec.erase(it2);
            // PRINT_DEBUG("featid = %d\n", feat.featid);
            // PRINT_DEBUG("chi2 = %f > %f\n", chi2, _options.chi2_multipler*chi2_check);
            // std::stringstream ss;
            // ss << "res = " << std::endl << res.transpose() << std::endl;
            // PRINT_DEBUG(ss.str().c_str());
            continue;
        }

        if (auto* t = FilterTrace::current())
            t->ms_gate.observe(feat.featid, chi2, _options.chi2_multipler * chi2_check);
        if (auto* p = xingji::sensing::FramePerformance::current())
            ++p->msckf_inliers;
        // We are good!!! Append to our large H vector
        size_t ct_hx = 0;
        for (const auto& var : Hx_order) {

            // Ensure that this variable is in our Jacobian
            if (Hx_mapping.find(var) == Hx_mapping.end()) {
                Hx_mapping.insert({var, ct_jacob});
                Hx_order_big.push_back(var);
                ct_jacob += var->size();
            }

            // Append to our large Jacobian
            Hx_big.block(ct_meas, Hx_mapping[var], H_x.rows(), var->size()) =
                H_x.block(0, ct_hx, H_x.rows(), var->size());
            ct_hx += var->size();
        }

        // Append our residual and move forward
        res_big.block(ct_meas, 0, res.rows(), 1) = res;
        ct_meas += res.rows();
        it2++;
    }
    rT3 = boost::posix_time::microsec_clock::local_time();

    // We have appended all features to our Hx_big, res_big
    // Delete it so we do not reuse information
    for (size_t f = 0; f < feature_vec.size(); f++) {
        feature_vec[f]->to_delete = true;
    }

    // Return if we don't have anything and resize our matrices
    if (ct_meas < 1) {
        return;
    }
    assert(ct_meas <= max_meas_size);
    assert(ct_jacob <= max_hx_size);
    res_big.conservativeResize(ct_meas, 1);
    Hx_big.conservativeResize(ct_meas, ct_jacob);

    // 5. Perform measurement compression
    xingji::sensing::FrameTimer compress(xingji::sensing::FramePerformance::current(),
                                         &xingji::sensing::FramePerformance::msckf_compress_ms);
    ObservationMath::measurement_compress_inplace(Hx_big, res_big);
    compress.stop();
    if (Hx_big.rows() < 1) {
        return;
    }
    rT4 = boost::posix_time::microsec_clock::local_time();

    // Our noise is isotropic, so make it here after our compression
    Eigen::MatrixXd R_big = _options.sigma_pix_sq * Eigen::MatrixXd::Identity(res_big.rows(), res_big.rows());

    // 6. With all good features update the state
    xingji::sensing::FrameTimer ekf(xingji::sensing::FramePerformance::current(),
                                    &xingji::sensing::FramePerformance::msckf_update_ms);
    if (!startup && single_track_step_m > 0 && feature_vec.size() == 1) {
        auto vars = Hx_order_big;
        vars.push_back(state->_imu->p());
        const auto joint = FilterMath::marginal_covariance(state, vars);
        if (!xingji::fusion::detail::weight_single_track(joint, Hx_big, res_big, single_track_step_m,
                                                         R_big)) {
            if (auto* p = xingji::sensing::FramePerformance::current())
                --p->msckf_inliers;
            feature_vec.clear();
            return;
        }
    }
    if (startup)
        startup->inliers = feature_vec.size();
    FilterMath::correct(state, Hx_order_big, Hx_big, res_big, R_big, startup);
    if (auto* t = FilterTrace::current()) {
        t->ms_used += feature_vec.size();
        t->update_dim += res_big.rows();
    }
    ekf.stop();
    rT5 = boost::posix_time::microsec_clock::local_time();

    // Debug print timing information
    PRINT_ALL("[MSCKF-UP]: %.4f seconds to clean\n", (rT1 - rT0).total_microseconds() * 1e-6);
    PRINT_ALL("[MSCKF-UP]: %.4f seconds to triangulate\n", (rT2 - rT1).total_microseconds() * 1e-6);
    PRINT_ALL("[MSCKF-UP]: %.4f seconds create system (%d features)\n",
              (rT3 - rT2).total_microseconds() * 1e-6, (int)feature_vec.size());
    PRINT_ALL("[MSCKF-UP]: %.4f seconds compress system\n", (rT4 - rT3).total_microseconds() * 1e-6);
    PRINT_ALL("[MSCKF-UP]: %.4f seconds update state (%d size)\n", (rT5 - rT4).total_microseconds() * 1e-6,
              (int)res_big.rows());
    PRINT_ALL("[MSCKF-UP]: %.4f seconds total\n", (rT5 - rT1).total_microseconds() * 1e-6);
}
