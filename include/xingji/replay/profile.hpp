// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <charconv>
#include <stdexcept>
#include <string>
#include <string_view>

namespace xingji::replay {
// Experiment numbers describe incremental capabilities. E16/E17 were
// deployment releases using E15 settings and are not replay profiles.
class Profile {
public:
    static Profile parse(std::string_view id) {
        if (id.size() == 1 && id.front() >= 'A' && id.front() <= 'D')
            return {id.front(), 0, false};
        if (id == "E1G")
            return {'E', 1, true};
        int n = 0;
        if (id.size() >= 2 && id.front() == 'E' && id[1] != '0') {
            auto end = id.data() + id.size();
            auto result = std::from_chars(id.data() + 1, end, n);
            if (result.ec == std::errc{} && result.ptr == end &&
                ((n >= 1 && n <= 15) || (n >= 18 && n <= 27)))
                return {'E', n, false};
        }
        throw std::invalid_argument("Unknown replay profile: " + std::string(id));
    }

    char mode() const { return family_; }
    bool has(int stage) const { return revision_ >= stage; }

    template <class Config> void configure(Config& cfg) const {
        cfg.use_multi_threading_subs = false;
        cfg.init_options.init_dyn_mle_max_threads = 1;
        cfg.num_opencv_threads = 1;
        cfg.stereo_epipolar_filter = family_ == 'D' || has(1);
        cfg.stereo_recovery = has(1);
        cfg.stereo_guided_recovery = has(2) && !has(7) && revision_ != 5;
        cfg.stereo_bidirectional_recovery = revision_ == 3 || revision_ == 4 || revision_ == 6;
        cfg.stereo_early_update = has(5);
        cfg.stereo_motion_recovery = has(7);
        cfg.slam_recovery_budget_m = revision_ == 4 || has(6) ? .02 : 0.;
        cfg.rapid_rotation_noise = has(8);
        cfg.startup_bias_guard = revision_ == 9;
        cfg.startup_bias_regularization = regularized_ || has(10);
        cfg.rotation_recovery_noise = revision_ == 11;
        cfg.stereo_rotation_patch = has(12);
        cfg.startup_bias_sigma = has(13) ? .04 : .10;
        cfg.single_track_step_m = has(14) ? .05 : 0.;
        cfg.startup_bias_min_step = has(15) ? .40 : .60;

        // Preserve the three switches that remain controlled by calibration YAML.
        cfg.stationary_recovery = has(18) && cfg.stationary_recovery;
        cfg.stereo_rotation_check = has(19) && cfg.stereo_rotation_check;
        cfg.stereo_adaptive_equalization = has(20) && cfg.stereo_adaptive_equalization;
        cfg.stereo_slow_recovery = has(21);
        cfg.stereo_local_pose = has(22);
        cfg.stereo_travel_pose = has(23);
        cfg.stereo_travel_robust = has(24);
        cfg.stereo_turn_recovery = has(25);
        cfg.stereo_adaptive_motion = has(26);
        cfg.stereo_budgeted_recovery = has(27);
    }

private:
    Profile(char family, int revision, bool regularized)
        : family_(family), revision_(revision), regularized_(regularized) {}
    char family_;
    int revision_;
    bool regularized_;
};
} // namespace xingji::replay
