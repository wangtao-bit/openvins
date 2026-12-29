// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <Eigen/Core>
#include <cmath>
#include <iomanip>
#include <locale>
#include <optional>
#include <sstream>
#include <string>

namespace xingji::fusion {

// One instance per estimator run. Neither RViz connections nor the sliding
// path buffer define the origin. Both positions are in the global frame.
class StartOffset {
public:
    bool observe(const Eigen::Vector3d& position) {
        if (!position.allFinite())
            return false;
        if (!start_)
            start_ = position;
        current_ = position;
        return true;
    }

    const Eigen::Vector3d& start() const { return start_.value(); }
    Eigen::Vector3d delta() const { return current_ - start(); }

    // Humble's TEXT_VIEW_FACING renders spaces as world-sized gaps.
    std::string axis_text(int axis) const {
        const double cm = delta()[axis] * 100.;
        std::ostringstream text;
        text.imbue(std::locale::classic());
        text << "XYZ"[axis] << ':' << std::fixed << std::setprecision(1) << std::showpos
             << (std::abs(cm) < .05 ? 0. : cm) << "cm";
        return text.str();
    }

    std::string distance_text() const {
        std::ostringstream text;
        text.imbue(std::locale::classic());
        text << "3D:" << std::fixed << std::setprecision(1) << delta().norm() * 100. << "cm";
        return text.str();
    }

private:
    std::optional<Eigen::Vector3d> start_;
    Eigen::Vector3d current_ = Eigen::Vector3d::Zero();
};
} // namespace xingji::fusion
