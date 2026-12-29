#pragma once

#include "xingji/diagnostics/tracking_stats.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <ostream>
#ifdef XINGJI_REPLAY
#include <functional>
#endif

namespace xingji::fusion {
// Scoped to a single ordered-camera invocation; never read mutable state on the output thread.
struct FilterTrace {
#ifdef XINGJI_REPLAY
    std::function<void()> before_first_update;
#endif
    static constexpr double na = std::numeric_limits<double>::quiet_NaN();
    enum Step { Start, Zupt, Prop, Msckf, Slam, NewLandmarks, End, Count };
    struct Snapshot {
        double stamp = na;
        std::array<double, 3> p{na, na, na}, v{na, na, na};
    };
    std::array<Snapshot, Count> snap;
    std::array<double, 4> q{na, na, na, na};
    std::array<double, 3> bg{na, na, na}, ba{na, na, na};
    const char *route = "等初始化", *zero = "未尝试";
    int disp_n = -1, disp_pass = -1, ms_used = 0, slam_input = 0, slam_used = 0, new_used = 0;
    double chi = na, chi_limit = na, speed = na, speed_limit = na, disp = na, disp_limit = na;
    double imu_gap_ms = na, imu_w = na, imu_a = na;
    // Highest normalized innovation among tracks passing each gate, not proof the track was wrong.
    struct GatePeak {
        long long id = -1;
        double ratio = na;
        void observe(size_t feature, double chi2, double limit) {
            if (limit <= 0 || !std::isfinite(chi2 / limit))
                return;
            if (id < 0 || chi2 / limit > ratio) {
                id = feature;
                ratio = chi2 / limit;
            }
        }
    } ms_gate, slam_gate;
    xingji::sensing::TrackingStats stereo;
    int triangulated = 0, ill_conditioned = 0, reproj_tested = 0, reproj_passed = 0, update_dim = 0;
    int weak_angle = 0, weak_angle_mono = 0, bad_depth = 0, refine_depth = 0, refine_baseline = 0,
        gate_rejected = 0;
    int guarded = 0, limited = 0, rejected_jump = 0;
    int early_candidates = 0, early_used = 0, temporal_msckf = 0;
    int early_gate = 0, motion_points = 0, motion_inliers = 0, motion_cells = 0;
    double early_gate_peak = 0, motion_speed = na, motion_error = na, velocity_sigma = na, motion_range = na,
           recovery_sigma = 0;
    int slow_frames = 0;
    double slow_sigma = 0, slow_speed = na, slow_difference = na;
    double peak_new_step = 0;
    int pose_valid = 1, imu_change = 0, stationary_reset = 0;
    double unsupported_s = 0, still_s = 0;
    int rotation_points = 0, rotation_inliers = 0, rotation_cells = 0, rotation_disagreement = 0;
    double rotation_residual_deg = 0;
    int angle_count = 0;
    double angle_sum = 0;
    double mean_anchor_angle() const {
        return angle_count ? angle_sum / angle_count : na;
    }
    // Pixel reprojection RMS per 2D observation, before nullspace projection.
    // Diagnostic only: this is not the estimator's innovation gate.
    double reproj_sum_sq = 0;
    int reproj_observations = 0;
    void reprojection(double squared_pixel_error, int components) {
        if (components < 2)
            return;
        reproj_sum_sq += squared_pixel_error;
        reproj_observations += components / 2;
        ++reproj_tested;
        if (squared_pixel_error <= 4.0 * (components / 2))
            ++reproj_passed;
    }
    static FilterTrace*& current() {
        static thread_local FilterTrace* trace = nullptr;
        return trace;
    }
    struct Scope {
        FilterTrace* previous;
        xingji::sensing::TrackingStats* previous_stereo;
        explicit Scope(FilterTrace* trace)
            : previous(current()), previous_stereo(xingji::sensing::TrackingStats::current()) {
            current() = trace;
            xingji::sensing::TrackingStats::current() = trace ? &trace->stereo : nullptr;
        }
        ~Scope() {
            current() = previous;
            xingji::sensing::TrackingStats::current() = previous_stereo;
        }
    };
    template <class StatePtr> void capture(Step step, const StatePtr& s) {
        auto& x = snap[step];
        x.stamp = s->_timestamp;
        const auto p = s->_imu->pos(), v = s->_imu->vel();
        std::copy_n(p.data(), 3, x.p.begin());
        std::copy_n(v.data(), 3, x.v.begin());
        if (step == End) {
            const auto quat = s->_imu->quat();
            const auto g = s->_imu->bias_g(), a = s->_imu->bias_a();
            std::copy_n(quat.data(), 4, q.begin());
            std::copy_n(g.data(), 3, bg.begin());
            std::copy_n(a.data(), 3, ba.begin());
        }
    }
    // Raw (uncorrected) interpolated/bounding measurements selected for normal propagation, not the ZUPT window.
    template <class Samples> void propagation_input(const Samples& data) {
        if (data.empty())
            return;
        imu_w = imu_a = 0;
        if (data.size() > 1)
            imu_gap_ms = 0;
        for (size_t i = 0; i < data.size(); ++i) {
            imu_w = std::max(imu_w, data[i].wm.norm());
            imu_a = std::max(imu_a, data[i].am.norm());
            if (i)
                imu_gap_ms = std::max(imu_gap_ms, 1000 * (data[i].timestamp - data[i - 1].timestamp));
        }
    }
    static void header(std::ostream& o) {
        o << "frame,cam_s,pose_stamp_ns,route,zupt,chi2,chi2_limit,gate_speed_mps,speed_limit_mps,disparity_px,disparity_limit_px,disparity_n,disparity_pass,msckf_used,slam_candidates,slam_used,landmarks_added,prop_max_gap_ms,prop_max_gyro_radps,prop_max_accel_mps2,ms_pass_peak_id,ms_pass_peak_chi2_ratio,slam_pass_peak_id,slam_pass_peak_chi2_ratio";
        for (auto name : {"start", "zupt", "prop", "msckf", "slam", "new_landmarks", "end"})
            for (auto field : {"state_s", "px_m", "py_m", "pz_m", "vx_mps", "vy_mps", "vz_mps"})
                o << ',' << name << '_' << field;
        o << ",end_qx,end_qy,end_qz,end_qw,end_bgx_radps,end_bgy_radps,end_bgz_radps,end_bax_mps2,end_bay_mps2,end_baz_mps2";
        o << ",tracked_count_left,tracked_count_right,geometric_inliers_left,geometric_inliers_right,active_tracks,terminated_tracks"
             ",occupied_cells_left,occupied_cells_right,triangulated_count,triangulation_bad_condition,reprojection_tested,reprojection_passed,msckf_update_count,update_dimension,anchor_angle_n,mean_max_anchor_angle_deg"
             ",tri_low_angle,tri_low_angle_mono,tri_bad_depth,refine_bad_depth,refine_low_baseline,ms_gate_rejected,slam_guard,slam_limited,slam_jump_rejected,slam_peak_proposed_m"
             ",early_candidates,early_used,temporal_msckf,early_gate_rejected,early_reject_peak_ratio,motion_points,motion_inliers,motion_cells"
             ",motion_speed_mps,motion_disagreement_mps,velocity_sigma_mps,motion_depth_ratio,recovery_sigma_mps,pose_valid,imu_change,stationary_reset,unsupported_s,still_s"
             ",rotation_points,rotation_inliers,rotation_cells,rotation_residual_deg,rotation_disagreement\n";
    }
    void write(std::ostream& o, size_t frame, double cam, long long pose_ns) const {
        o << frame << ',' << cam << ',' << pose_ns << ',' << route << ',' << zero << ',' << chi << ','
          << chi_limit << ',' << speed << ',' << speed_limit << ',' << disp << ',' << disp_limit << ','
          << disp_n << ',' << disp_pass << ',' << ms_used << ',' << slam_input << ',' << slam_used << ','
          << new_used << ',' << imu_gap_ms << ',' << imu_w << ',' << imu_a << ',' << ms_gate.id << ','
          << ms_gate.ratio << ',' << slam_gate.id << ',' << slam_gate.ratio;
        for (const auto& s : snap) {
            o << ',' << s.stamp;
            for (auto x : s.p)
                o << ',' << x;
            for (auto x : s.v)
                o << ',' << x;
        }
        for (auto x : q)
            o << ',' << x;
        for (auto x : bg)
            o << ',' << x;
        for (auto x : ba)
            o << ',' << x;
        o << ',' << stereo.left.lk << ',' << stereo.right.lk << ',' << stereo.left.ransac << ','
          << stereo.right.ransac << ',' << stereo.active << ',' << stereo.terminated << ','
          << stereo.left.cells << ',' << stereo.right.cells << ',' << triangulated << ',' << ill_conditioned
          << ',' << reproj_tested << ',' << reproj_passed << ',' << ms_used << ',' << update_dim << ','
          << angle_count << ',' << mean_anchor_angle() << ',' << weak_angle << ',' << weak_angle_mono << ','
          << bad_depth << ',' << refine_depth << ',' << refine_baseline << ',' << gate_rejected << ','
          << guarded << ',' << limited << ',' << rejected_jump << ',' << peak_new_step << ','
          << early_candidates << ',' << early_used << ',' << temporal_msckf << ',' << early_gate << ','
          << early_gate_peak << ',' << motion_points << ',' << motion_inliers << ',' << motion_cells << ','
          << motion_speed << ',' << motion_error << ',' << velocity_sigma << ',' << motion_range << ','
          << recovery_sigma << ',' << pose_valid << ',' << imu_change << ',' << stationary_reset << ','
          << unsupported_s << ',' << still_s << ',' << rotation_points << ',' << rotation_inliers << ','
          << rotation_cells << ',' << rotation_residual_deg << ',' << rotation_disagreement << '\n';
    }
};
} // namespace xingji::fusion
