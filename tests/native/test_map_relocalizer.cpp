#include "xingji/replay/local_map_matcher.hpp"
#include <cmath>
#include <stdexcept>

using namespace xingji::replay;
using cv::Vec3d;
using Offsets = std::vector<Vec3d>;

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

static void check_consensus() {
    const Vec3d a(0.12, 0, 0), b(0.118, 0, 0);
    const Offsets good{a, b};
    MapCorrection c;
    check(c.advance(1, 0.03, Offsets{a}).step == 0, "single anchor");
    check(c.advance(1.2, 0.03, good).step == 0, "unconfirmed match");
    check(c.advance(1.4, 0.03, Offsets{a, -b}).step == 0, "anchor disagreement");
    check(c.advance(1.6, 0.03, good).step == 0, "stale match after rejection");
    check(c.advance(1.8, 0.03, Offsets{-a, -b}).step == 0, "temporal disagreement");
    check(c.advance(2, 0.03, good).step == 0, "temporal reversal");
    check(c.advance(2.2, 0.03, good).step > 0, "consistent matches ignored");
    check(c.advance(2.23, 0.03, Offsets{}).step == 0, "continued through failed match");
    check(c.advance(2.26, 0.03, std::nullopt).step == 0, "continued after failed match");
    check(c.advance(2.4, 0.03, Offsets{a * 2, b * 2}).step == 0, "large correction");
    c.advance(2.6, 0.03, good);
    check(c.advance(2.9, 0.03, good).step == 0, "expired match");
    check(c.advance(3.1, 0.08, good).step == 0.005, "per-frame limit");
    for (int k = 1; k <= 60; ++k) {
        const auto r = c.advance(3.1 + 0.03 * k, 0.03, good);
        check(r.step <= 0.08 * 0.03 && r.offset[0] <= 0.08, "rate or fixed prior violated");
    }
    check(norm(c.offset() - (a + b) / 3.) < 0.001, "incorrect converged value");
    c.hold("stationary");
    check(c.advance(4.93, 0.03, good).step == 0, "reused confirmation across stop");
    check(c.advance(5.2, 0.27, good).step == 0, "frame gap");
}

static void check_images() {
    cv::setNumThreads(1);
    StereoRig rig{};
    rig.K[0] = rig.K[1] = cv::Matx33d(400, 0, 320, 0, 400, 240, 0, 0, 1);
    rig.R_ci = rig.R_rl = cv::Matx33d::eye();
    rig.t_rl = Vec3d(-0.08, 0, 0);
    rig.t_ci = Vec3d(0.03, 0.02, -0.1);
    LocalMapMatcher map(rig);
    cv::Mat left(480, 640, CV_8UC1), right = cv::Mat::zeros(left.size(), left.type());
    const cv::Mat black = right.clone();
    cv::RNG rng(43);
    rng.fill(left, cv::RNG::UNIFORM, 0, 256);
    // A static scene with two different depths and perfect rectification.
    for (int i = 0; i < 2; ++i) {
        const int disparity = 12 + i * 8;
        left(cv::Rect(disparity, 240 * i, 640 - disparity, 240))
            .copyTo(right(cv::Rect(0, 240 * i, 640 - disparity, 240)));
    }
    const Vec3d drift(0.06, -0.03, 0.015);
    auto feed = [&](int k, double gyro, bool stop, const cv::Mat& image, bool visible = true) {
        const MapPose pose{k * 0.04, cv::Matx33d::eye(), k >= 10 ? drift : Vec3d(0, 0, 0)};
        return map.update(pose, gyro, stop ? 0 : 0.1, stop, visible, left, image);
    };
    for (int k = 0; k < 10; ++k)
        check(norm(feed(k, 0.1, false, right).offset) == 0, "ordinary motion");
    for (int k = 10; k <= 12; ++k)
        check(feed(k, 5, false, right).step == 0, "fast motion");
    int samples = 0;
    MapUpdate r;
    for (int k = 13; k < 28; ++k) {
        r = feed(k, 0.2, false, right);
        if (r.accepted >= 2)
            ++samples;
        if (samples < 2)
            check(r.step == 0, "corrected without two observations");
    }
    check(r.step > 0 && r.offset.dot(drift) < 0, "missed or reversed a known bias");
    check(feed(28, 0.2, false, black).step == 0, "black image");
    for (int k = 29; k < 55; ++k)
        r = feed(k, 0.2, false, right);
    check(norm(r.offset + (2.0 / 3) * drift) < 0.002, "failed to recover the known offset");
    check(feed(55, 0, true, right).offset == r.offset, "corrected during ZUPT");
    check(feed(56, 0.2, false, right, false).offset == r.offset, "corrected during blackout");
}

int main() {
    check_consensus();
    check_images();
}
