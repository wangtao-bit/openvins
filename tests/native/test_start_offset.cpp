// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/ros2/start_offset.hpp"
#include <limits>
#include <stdexcept>

using xingji::fusion::StartOffset;

static void check(bool ok, const char* reason) {
    if (!ok)
        throw std::runtime_error(reason);
}

int main() {
    StartOffset offset;
    const Eigen::Vector3d first(1.3, -2.1, .4);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    check(!offset.observe({nan, 0., 0.}), "nonfinite sample cannot define origin");
    check(offset.observe(first) && offset.delta().isZero(), "first valid odometry must read zero");
    // More than a complete RViz path history, with no display attached.
    for (int i = 1; i <= 300; ++i)
        offset.observe(first + Eigen::Vector3d(i, 2., 3.));
    check(offset.start() == first, "origin moved with path");
    const Eigen::Vector3d displacement(.03, -.04, .12);
    offset.observe(first + displacement);
    check(offset.delta().isApprox(displacement), "signed global axes");
    check(offset.axis_text(0) == "X:+3.0cm" && offset.axis_text(1) == "Y:-4.0cm" &&
              offset.axis_text(2) == "Z:+12.0cm",
          "centimetres and signs");
    check(offset.distance_text() == "3D:13.0cm", "Euclidean distance");
    check(!offset.observe({0., nan, 1.}) && offset.delta().isApprox(displacement), "invalid measurement");
    offset.observe(first - Eigen::Vector3d(.0001, 0., 0.));
    check(offset.axis_text(0).find("-0.0") == std::string::npos, "avoid negative zero");
    offset.observe(first);
    check(offset.distance_text() == "3D:0.0cm", "back at origin");
    StartOffset next_run;
    check(next_run.observe(first + displacement) && next_run.delta().isZero(), "new run, new origin");
}
