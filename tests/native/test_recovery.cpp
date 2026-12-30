#include "xingji/camera/pinhole_camera.hpp"
#include "xingji/tracking/track_history.hpp"
#include "xingji/tracking/track_store.hpp"
#include "xingji/tracking/optical_flow_tracker.hpp"
#include "xingji/tracking/contrast_controller.hpp"
#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/math/rotation_math.hpp"
#include <opencv2/imgproc.hpp>
#include <stdexcept>

using namespace xingji::sensing;

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

struct Fixture : OpticalFlowTracker {
    ImageBatch frame;
    PreparedStereoFrame geom;
    std::vector<cv::KeyPoint> left, right;
    std::vector<size_t> lid, rid;

    Fixture(int dx, int dy, int count = 1)
        : OpticalFlowTracker({{0, std::make_shared<PinholeCamera>(320, 240)},
                              {1, std::make_shared<PinholeCamera>(320, 240)}},
                             60, 0, true, NONE, 20, 5, 5, 10) {
        for (auto& c : camera_calib)
            c.second->set_value((Eigen::Matrix<double, 8, 1>() << 200, 200, 160, 120, 0, 0, 0, 0).finished());
        frame.sensor_ids = {0, 1};
        frame.timestamp = 0;
        frame.images = {cv::Mat(240, 320, CV_8U), cv::Mat()};
        frame.masks = {cv::Mat::zeros(240, 320, CV_8U), cv::Mat::zeros(240, 320, CV_8U)};
        cv::RNG(7).fill(frame.images[0], cv::RNG::UNIFORM, 0, 256);
        cv::warpAffine(frame.images[0], frame.images[1], cv::Matx23d(1, 0, dx, 0, 1, dy),
                       frame.images[0].size());
        refresh_pyramids();
        geom.t_left_to_right << -0.1, 0, 0;
        geom.essential = skew_x(geom.t_left_to_right);
        for (int i = 0; i < count; ++i) {
            left.emplace_back(60 + 35 * (i % 6), 60 + 30 * (i / 6), 7);
            lid.push_back(100 + i);
        }
    }

    void refresh_pyramids() {
        prepare(frame, geom);
        for (int id : frame.sensor_ids)
            img_pyramid_curr[id] = std::move(geom.pyramids[id]);
    }

    FramePerformance step() {
        ++frame.timestamp;
        FramePerformance perf;
        FramePerformance::current() = &perf;
        recover_stereo(frame, geom, left, lid, right, rid);
        FramePerformance::current() = nullptr;
        return perf;
    }

    void test_sparse_turn() {
        geom.have_stereo_geometry = geom.filter_stereo = geom.rotation_patch = geom.recover_stereo =
            geom.turn_recovery = true;
        const Eigen::Matrix3d R = Eigen::AngleAxisd(.18, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        geom.rotations.assign(2, R);
        // Use different textures in the two eyes, preserving trackable
        // motion in each while preventing real stereo correspondences.
        cv::RNG(55).fill(frame.images[1], cv::RNG::UNIFORM, 0, 256);
        for (int k = 1; k <= 7; ++k) {
            if (k > 1 && k < 6) {
                for (int i : {0, 1}) {
                    cv::Mat tmp;
                    cv::warpAffine(frame.images[i], tmp,
                                   cv::getRotationMatrix2D({160, 120}, -.18 * 180. / CV_PI, 1.),
                                   frame.images[i].size());
                    frame.images[i] = tmp;
                }
            }
            frame.timestamp = k / 30.;
            if (k == 6)
                geom.rotations.assign(2, Eigen::Matrix3d::Identity());
            if (k == 7)
                geom.rotations.clear();
            prepare(frame, geom);
            track_images(frame, true, &geom);
            if (k <= 4 || k >= 6)
                check(geom.turn_quota == 0, "unexpected turn quota");
            if (k == 5)
                check(geom.turn_quota > num_features, "sparse rapid sequence missed");
        }
        check(sparse_turns == 0 && turn_hold == 0, "gap did not clear turn history");
    }

    void test_rotation_topoff(bool blackout) {
        geom.have_stereo_geometry = geom.filter_stereo = geom.rotation_patch = true;
        const double angle = .18;
        const Eigen::Matrix3d R = Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        geom.rotations.assign(2, R);
        size_t before = 0;
        for (int k = 1; k <= 3; ++k) {
            frame.timestamp = k;
            if (k > 1) {
                cv::Mat rotated;
                cv::warpAffine(frame.images[0], rotated,
                               cv::getRotationMatrix2D({160, 120}, -angle * 180. / CV_PI, 1.),
                               frame.images[0].size());
                // Replace half of the view so the worker has to replenish for frame 3.
                if (k == 2)
                    cv::RNG(112).fill(rotated.colRange(0, 160), cv::RNG::UNIFORM, 0, 256);
                frame.images[0] = rotated;
                cv::warpAffine(rotated, frame.images[1], cv::Matx23d(1, 0, -8, 0, 1, 0), rotated.size());
                if (blackout && k == 3)
                    frame.images[1].setTo(0);
            }
            if (k == 3)
                before = currid.load();
            prepare(frame, geom);
            track_images(frame, true, &geom);
        }
        check(replenish_lane != nullptr, "background top-off disabled");
        size_t paired = 0, unpaired = 0;
        for (const auto& entry : track_store()->get_internal_data()) {
            const auto& times = entry.second->timestamps;
            for (const auto& eye : times)
                check(std::adjacent_find(eye.second.begin(), eye.second.end(),
                                         std::greater_equal<double>()) == eye.second.end(),
                      "duplicate rotation observation");
            if (entry.first <= before)
                continue;
            if (times.size() == 2 && times.at(0) == std::vector<double>{2, 3} && times.at(1) == times.at(0))
                ++paired;
            if (times.size() == 1) {
                ++unpaired;
                check(times.begin()->second == std::vector<double>{3}, "invented seed on one eye");
            }
        }
        check(blackout ? (paired == 0 && unpaired > 0) : paired > 0, "four-image seed acceptance");
    }

    void test_equalized_pixels() {
        histogram_method = HISTOGRAM;
        ContrastController policy;
        for (int k = 0; k < 3; ++k) {
            frame.timestamp = k / 30.;
            for (int i = 0; i < 2; ++i) {
                frame.images[i].setTo(144 + 20 * i);
                frame.images[i].colRange(0, (k == 0 ? 160 : k == 1 ? 96 : 32) + (i ? 16 : -16)).setTo(16);
            }
            const auto left_copy = frame.images[0].clone(), right_copy = frame.images[1].clone();
            prepare(frame, geom, true, &policy);
            check(std::abs(geom.raw_weight - (1. - k * .5)) < 1e-10, "shared raw weight");
            for (int i = 0; i < 2; ++i) {
                cv::Mat expected;
                cv::equalizeHist(frame.images[i], expected);
                cv::addWeighted(frame.images[i], geom.raw_weight, expected, 1 - geom.raw_weight, 0, expected);
                check(!cv::countNonZero(expected != geom.gray[i]), "wrong stereo blend");
            }
            check(!cv::countNonZero(frame.images[0] != left_copy) &&
                      !cv::countNonZero(frame.images[1] != right_copy),
                  "input modified");
        }
        prepare(frame, geom);
        check(geom.raw_weight == 0, "disabled equalization retained weight");
    }

    void test_topoff() {
        geom.have_stereo_geometry = geom.filter_stereo = geom.recover_stereo = geom.guided_recovery = true;
        geom.rotations.assign(2, Eigen::Matrix3d::Identity());
        for (int k = 1; k <= 4; ++k) {
            frame.timestamp = k;
            prepare(frame, geom);
            track_images(frame, true, &geom);
            // On the second call, replenish from the first exposure before tracking to the second.
            if (k == 1) {
                for (int id : frame.sensor_ids) {
                    check(pts_last[id].size() >= 12 && ids_last[id].size() == pts_last[id].size(),
                          "insufficient initial tracks");
                    pts_last[id].resize(12);
                    ids_last[id].resize(12);
                }
            }
        }
        check(replenish_lane != nullptr, "async replenishment not exercised");
        bool found = false;
        for (const auto& entry : track_store()->get_internal_data()) {
            for (const auto& eye : entry.second->timestamps) {
                const auto& stamps = eye.second;
                check(std::adjacent_find(stamps.begin(), stamps.end(), std::greater_equal<double>()) ==
                          stamps.end(),
                      "duplicate or unordered timestamp");
                if (stamps == std::vector<double>{1, 2, 3, 4})
                    found = true;
            }
        }
        check(found, "missing observation from previous exposure");
    }
};

static void test_stereo_equalization() {
    auto image = [](int dark) {
        cv::Mat m(240, 320, CV_8U, cv::Scalar(120));
        if (dark)
            m.colRange(0, dark).setTo(16);
        return m;
    };
    const auto normal = image(32), dark = image(160), mid = image(96), black = image(320);
    ContrastController policy;
    check(policy.update(0, {normal, normal}) == 0, "bright start");
    for (int i = 1; i <= 30; ++i)
        check(policy.update(i / 30., {dark, dark}) == 0, "short occlusion switched equalization");
    check(policy.update(31 / 30., {dark, dark}) == 1, "persistent shadows did not switch");
    check(std::abs(policy.update(1.06, {mid, mid}) - 0.5) < 1e-10, "release ramp");
    check(policy.update(1.09, {normal, normal}) == 0 && policy.update(1.12, {mid, mid}) == 0,
          "release hysteresis");
    check(policy.update(2, {black, normal}) == 0 && policy.update(3, {black, black}) == 0,
          "blackout armed policy");
    check(policy.update(4, {dark, dark}) == 1 && policy.update(3, {mid, mid}) == 0, "discontinuous clock");
    check(policy.update(5, {dark, dark}) == 1 && policy.update(5.04, {normal}) == 0 &&
              policy.update(5.08, {mid, mid}) == 0,
          "non-stereo reset");
}

int main() {
    test_stereo_equalization();
    cv::setNumThreads(1);
    Fixture(-8, 0).test_equalized_pixels();
    Fixture(-8, 0).test_sparse_turn();
    Fixture(-8, 0).test_topoff();
    Fixture(-8, 0).test_rotation_topoff(false);
    Fixture(-8, 0).test_rotation_topoff(true);
    for (bool busy : {false, true}) {
        Fixture repair(-8, 0, 24);
        repair.geom.guided_repair = true;
        repair.geom.catch_up = busy;
        repair.right.assign(repair.left.begin() + 12, repair.left.end());
        repair.rid.assign(repair.lid.begin() + 12, repair.lid.end());
        repair.left.resize(12);
        repair.lid.resize(12);
        auto perf = repair.step();
        check(perf.stereo_recovery_attempted == (busy ? 4 : 10), "repair exceeded shared budget");
        check(repair.left.size() > 12 && repair.right.size() > 12, "repair starved one direction");
    }
    Fixture reverse(-8, 0);
    reverse.geom.guided_recovery = reverse.geom.bidirectional_recovery = true;
    reverse.right.swap(reverse.left);
    reverse.rid.swap(reverse.lid);
    check(reverse.step().stereo_recovered == 1 && reverse.lid == reverse.rid &&
              cv::norm(reverse.left.front().pt - cv::Point2f(68, 60)) < 0.1 &&
              reverse.track_store()->get_feature(100)->timestamps.at(0) == std::vector<double>{1},
          "right-only track did not recover its left measurement");
    check(!reverse.step().stereo_recovery_attempted, "already paired ID reconsidered");
    Fixture mixed(-8, 0, 24);
    mixed.geom.guided_recovery = mixed.geom.bidirectional_recovery = true;
    mixed.right.assign(mixed.left.begin() + 10, mixed.left.end());
    mixed.rid.assign(mixed.lid.begin() + 10, mixed.lid.end());
    mixed.left.resize(10);
    mixed.lid.resize(10);
    mixed.frame.masks[0].rowRange(120, 240).setTo(255);
    mixed.frame.masks[1].setTo(255);
    check(!mixed.step().stereo_recovered, "masked first frame recovered a match");
    mixed.frame.masks[1].setTo(0);
    auto result = mixed.step();
    check(result.stereo_recovery_attempted == 15 && mixed.left.size() == 12,
          "shared budget or reverse mask failed");
    Fixture good(-4, 0, 30);
    check(!good.step().stereo_recovery_attempted && !good.step().stereo_recovery_attempted,
          "track too young");
    auto third = good.step();
    check(third.stereo_recovery_attempted == 15 && third.stereo_recovered > 0,
          "attempt budget or recovery failed");
    for (size_t i = 0; i < good.rid.size(); ++i) {
        const auto id = good.rid[i];
        const auto feat = good.track_store()->get_feature(id);
        check(feat && feat->timestamps.at(1) == std::vector<double>{3},
              "missing or duplicate database observation");
        check(cv::norm(good.right[i].pt - good.left.at(id - 100).pt + cv::Point2f(4, 0)) < 0.1,
              "wrong ID or pixel");
    }
    good.step();
    check(good.rid.size() == 20 && !good.step().stereo_recovery_attempted, "did not stop at target");
    good.rid.resize(10);
    good.right.resize(10);
    check(!good.step().stereo_recovery_attempted, "restarted before dropping below trigger");
    good.rid.pop_back();
    good.right.pop_back();
    check(good.step().stereo_recovery_attempted > 0, "did not restart after loss");

    Fixture negative(4, 0), vertical(-4, 4), masked(-4, 0), occupied(-4, 0);
    masked.frame.masks[1].setTo(255);
    occupied.rid.push_back(999);
    occupied.right.emplace_back(56, 60, 7);
    for (auto* test : {&negative, &vertical, &masked, &occupied}) {
        test->step();
        test->step();
        auto p = test->step();
        check(p.stereo_recovery_attempted == 1 && !p.stereo_recovered &&
                  !test->track_store()->get_feature(100),
              "accepted invalid match");
    }

    Fixture wide(-40, 0);
    wide.geom.guided_recovery = true;
    check(wide.step().stereo_recovered == 1 && wide.rid.front() == 100 &&
              cv::norm(wide.right.front().pt - cv::Point2f(20, 60)) < 0.1,
          "guided recovery missed large disparity");
    check(!wide.step().stereo_recovered &&
              wide.track_store()->get_feature(100)->timestamps.at(1) == std::vector<double>{1},
          "guided recovery duplicated an existing observation");

    Fixture black(-4, 0), ambiguous(-4, 0);
    black.frame.images[1].setTo(0);
    auto& im = ambiguous.frame.images[1];
    im(cv::Rect(45, 49, 23, 23)).copyTo(im(cv::Rect(15, 49, 23, 23)));
    for (auto* test : {&negative, &vertical, &masked, &occupied, &black, &ambiguous}) {
        test->geom.guided_recovery = true;
        test->refresh_pyramids();
        auto p = test->step();
        check(p.stereo_recovery_attempted == 1 && !p.stereo_recovered &&
                  !test->track_store()->get_feature(100),
              "guided recovery accepted invalid or ambiguous match");
    }
}
