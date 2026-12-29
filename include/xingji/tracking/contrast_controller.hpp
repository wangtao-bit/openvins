// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <algorithm>
#include <cmath>
#include <opencv2/core.hpp>
#include <vector>

namespace xingji::sensing {

// Owned exclusively by the ordered image preparation lane, before the two eyes
// are processed in parallel. The returned raw-image weight is shared by both eyes.
class ContrastController {
public:
    double update(double stamp, const std::vector<cv::Mat>& images) {
        if (images.size() != 2 || !std::isfinite(stamp)) {
            reset();
            return 0;
        }
        double dark = 0, bright = 0;
        bool both_lit = true;
        for (const auto& image : images) {
            if (image.empty() || image.type() != CV_8UC1) {
                reset();
                return 0;
            }
            dark += 0.5 * cv::countNonZero(image < 32) / image.total();
            const double lit = double(cv::countNonZero(image >= 96)) / image.total();
            bright += 0.5 * lit;
            both_lit = both_lit && lit >= 0.05;
        }

        // Global equalization can spend most of its contrast on a dark foreground.
        // Require a brighter region to track and ignore brief changes during motion.
        const bool mixed = both_lit && dark >= 0.40 && bright >= 0.10;
        if (last < 0 || stamp <= last || stamp - last > 0.10) {
            // A new stream has no previous pyramid to preserve.
            active = mixed;
            since = -1;
        }
        last = stamp;
        if (!mixed)
            since = -1;
        else if (since < 0)
            since = stamp;
        else if (stamp - since >= 1.0)
            active = true;

        // Hysteresis avoids switching the photometric model on every threshold crossing.
        if (dark <= 0.20)
            active = false;
        return active ? std::clamp((dark - 0.20) / 0.20, 0., 1.) : 0.;
    }

private:
    void reset() {
        last = since = -1;
        active = false;
    }
    double last = -1, since = -1;
    bool active = false;
};

} // namespace xingji::sensing
