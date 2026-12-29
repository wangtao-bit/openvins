// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/pipeline/pipeline_config.hpp"
#include "xingji/replay/profile.hpp"
#include <stdexcept>
#include <string>

using xingji::fusion::PipelineConfig;
using xingji::replay::Profile;

static void require(bool value, const std::string& label) {
    if (!value)
        throw std::logic_error(label);
}

int main() {
    for (const auto* label : {"", "E", "e26", "E01", "E+1", "E16", "E17", "E27", "E1G2", "D2", "E18 "}) {
        try {
            Profile::parse(label);
        } catch (const std::invalid_argument&) {
            continue;
        }
        throw std::logic_error(std::string("Accepted invalid profile ") + label);
    }
    for (char mode : std::string("ABCD")) {
        const auto profile = Profile::parse(std::string(1, mode));
        PipelineConfig cfg;
        profile.configure(cfg);
        require(profile.mode() == mode && !cfg.stereo_recovery && cfg.stereo_epipolar_filter == (mode == 'D'),
                "baseline changed");
    }
    PipelineConfig cfg;
    Profile::parse("E1G").configure(cfg);
    require(cfg.startup_bias_regularization && !cfg.stereo_guided_recovery, "E1G");
    for (int stage = 1; stage <= 26; ++stage) {
        if (stage == 16 || stage == 17)
            continue;
        const auto label = "E" + std::to_string(stage);
        const auto profile = Profile::parse(label);
        cfg.stationary_recovery = cfg.stereo_rotation_check = cfg.stereo_adaptive_equalization = true;
        profile.configure(cfg);
        require(profile.mode() == 'E' && cfg.stereo_recovery, label);
        require(cfg.stereo_guided_recovery == (stage == 2 || stage == 3 || stage == 4 || stage == 6), label);
        require(cfg.stereo_bidirectional_recovery == (stage == 3 || stage == 4 || stage == 6), label);
        require(cfg.stereo_motion_recovery == (stage >= 7) &&
                    cfg.startup_bias_regularization == (stage >= 10),
                label);
        require(cfg.stationary_recovery == (stage >= 18) && cfg.stereo_rotation_check == (stage >= 19) &&
                    cfg.stereo_adaptive_equalization == (stage >= 20),
                label);
        require(cfg.stereo_slow_recovery == (stage >= 21) && cfg.stereo_local_pose == (stage >= 22) &&
                    cfg.stereo_travel_pose == (stage >= 23) && cfg.stereo_travel_robust == (stage >= 24) &&
                    cfg.stereo_turn_recovery == (stage >= 25) && cfg.stereo_adaptive_motion == (stage >= 26),
                label);
    }
    cfg.stationary_recovery = cfg.stereo_rotation_check = cfg.stereo_adaptive_equalization = false;
    Profile::parse("E26").configure(cfg);
    require(!cfg.stationary_recovery && !cfg.stereo_rotation_check && !cfg.stereo_adaptive_equalization,
            "configuration switches overridden");
}
