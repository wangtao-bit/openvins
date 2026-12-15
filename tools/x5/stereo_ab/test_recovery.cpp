#include "cam/CamRadtan.h"
#include "feat/Feature.h"
#include "feat/FeatureDatabase.h"
#include "track/TrackKLT.h"
#include "utils/FramePerformance.h"
#include "utils/quat_ops.h"
#include <opencv2/imgproc.hpp>
#include <stdexcept>

using namespace ov_core;

static void check(bool ok, const char *why) {
  if (!ok) throw std::runtime_error(why);
}

struct Fixture : TrackKLT {
  CameraData frame;
  PreparedKltFrame geom;
  std::vector<cv::KeyPoint> left, right;
  std::vector<size_t> lid, rid;

  Fixture(int dx, int dy, int count = 1)
      : TrackKLT({{0, std::make_shared<CamRadtan>(320, 240)}, {1, std::make_shared<CamRadtan>(320, 240)}},
                 60, 0, true, NONE, 20, 5, 5, 10) {
    for (auto &c : camera_calib)
      c.second->set_value((Eigen::Matrix<double, 8, 1>() << 200, 200, 160, 120, 0, 0, 0, 0).finished());
    frame.sensor_ids = {0, 1};
    frame.timestamp = 0;
    frame.images = {cv::Mat(240, 320, CV_8U), cv::Mat()};
    frame.masks = {cv::Mat::zeros(240, 320, CV_8U), cv::Mat::zeros(240, 320, CV_8U)};
    cv::RNG(7).fill(frame.images[0], cv::RNG::UNIFORM, 0, 256);
    cv::warpAffine(frame.images[0], frame.images[1], cv::Matx23d(1, 0, dx, 0, 1, dy), frame.images[0].size());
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
    for (int id : frame.sensor_ids) img_pyramid_curr[id] = std::move(geom.pyramids[id]);
  }

  FramePerformance step() {
    ++frame.timestamp;
    FramePerformance perf;
    FramePerformance::current() = &perf;
    recover_stereo(frame, geom, left, lid, right, rid);
    FramePerformance::current() = nullptr;
    return perf;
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
        cv::warpAffine(frame.images[0], rotated, cv::getRotationMatrix2D({160, 120}, -angle * 180. / CV_PI, 1.), frame.images[0].size());
        // Replace half of the view so the worker has to replenish for frame 3.
        if (k == 2) cv::RNG(112).fill(rotated.colRange(0, 160), cv::RNG::UNIFORM, 0, 256);
        frame.images[0] = rotated;
        cv::warpAffine(rotated, frame.images[1], cv::Matx23d(1, 0, -8, 0, 1, 0), rotated.size());
        if (blackout && k == 3) frame.images[1].setTo(0);
      }
      if (k == 3) before = currid.load();
      prepare(frame, geom);
      feed_new_camera(frame, true, &geom);
    }
    check(replenish_lane != nullptr, "background top-off disabled");
    size_t paired = 0, unpaired = 0;
    for (const auto &entry : get_feature_database()->get_internal_data()) {
      const auto &times = entry.second->timestamps;
      for (const auto &eye : times)
        check(std::adjacent_find(eye.second.begin(), eye.second.end(), std::greater_equal<double>()) == eye.second.end(),
              "duplicate rotation observation");
      if (entry.first <= before) continue;
      if (times.size() == 2 && times.at(0) == std::vector<double>{2, 3} && times.at(1) == times.at(0)) ++paired;
      if (times.size() == 1) {
        ++unpaired;
        check(times.begin()->second == std::vector<double>{3}, "invented seed on one eye");
      }
    }
    check(blackout ? (paired == 0 && unpaired > 0) : paired > 0, "four-image seed acceptance");
  }

  void test_topoff() {
    geom.have_stereo_geometry = geom.filter_stereo = geom.recover_stereo = geom.guided_recovery = true;
    geom.rotations.assign(2, Eigen::Matrix3d::Identity());
    for (int k = 1; k <= 4; ++k) {
      frame.timestamp = k;
      prepare(frame, geom);
      feed_new_camera(frame, true, &geom);
      // On the second call, replenish from the first exposure before tracking to the second.
      if (k == 1) {
        for (int id : frame.sensor_ids) {
          check(pts_last[id].size() >= 12 && ids_last[id].size() == pts_last[id].size(), "insufficient initial tracks");
          pts_last[id].resize(12);
          ids_last[id].resize(12);
        }
      }
    }
    check(replenish_lane != nullptr, "async replenishment not exercised");
    bool found = false;
    for (const auto &entry : get_feature_database()->get_internal_data()) {
      for (const auto &eye : entry.second->timestamps) {
        const auto &stamps = eye.second;
        check(std::adjacent_find(stamps.begin(), stamps.end(), std::greater_equal<double>()) == stamps.end(),
              "duplicate or unordered timestamp");
        if (stamps == std::vector<double>{1, 2, 3, 4}) found = true;
      }
    }
    check(found, "missing observation from previous exposure");
  }
};

int main() {
  cv::setNumThreads(1);
  Fixture(-8, 0).test_topoff();
  Fixture(-8, 0).test_rotation_topoff(false);
  Fixture(-8, 0).test_rotation_topoff(true);
  Fixture reverse(-8, 0);
  reverse.geom.guided_recovery = reverse.geom.bidirectional_recovery = true;
  reverse.right.swap(reverse.left);
  reverse.rid.swap(reverse.lid);
  check(reverse.step().stereo_recovered == 1 && reverse.lid == reverse.rid &&
        cv::norm(reverse.left.front().pt - cv::Point2f(68, 60)) < 0.1 &&
        reverse.get_feature_database()->get_feature(100)->timestamps.at(0) == std::vector<double>{1},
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
  check(result.stereo_recovery_attempted == 15 && mixed.left.size() == 12, "shared budget or reverse mask failed");
  Fixture good(-4, 0, 30);
  check(!good.step().stereo_recovery_attempted && !good.step().stereo_recovery_attempted, "track too young");
  auto third = good.step();
  check(third.stereo_recovery_attempted == 15 && third.stereo_recovered > 0, "attempt budget or recovery failed");
  for (size_t i = 0; i < good.rid.size(); ++i) {
    const auto id = good.rid[i];
    const auto feat = good.get_feature_database()->get_feature(id);
    check(feat && feat->timestamps.at(1) == std::vector<double>{3}, "missing or duplicate database observation");
    check(cv::norm(good.right[i].pt - good.left.at(id - 100).pt + cv::Point2f(4, 0)) < 0.1, "wrong ID or pixel");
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
  for (auto *test : {&negative, &vertical, &masked, &occupied}) {
    test->step();
    test->step();
    auto p = test->step();
    check(p.stereo_recovery_attempted == 1 && !p.stereo_recovered && !test->get_feature_database()->get_feature(100),
          "accepted invalid match");
  }

  Fixture wide(-40, 0);
  wide.geom.guided_recovery = true;
  check(wide.step().stereo_recovered == 1 && wide.rid.front() == 100 &&
            cv::norm(wide.right.front().pt - cv::Point2f(20, 60)) < 0.1,
        "guided recovery missed large disparity");
  check(!wide.step().stereo_recovered && wide.get_feature_database()->get_feature(100)->timestamps.at(1) == std::vector<double>{1},
        "guided recovery duplicated an existing observation");

  Fixture black(-4, 0), ambiguous(-4, 0);
  black.frame.images[1].setTo(0);
  auto &im = ambiguous.frame.images[1];
  im(cv::Rect(45, 49, 23, 23)).copyTo(im(cv::Rect(15, 49, 23, 23)));
  for (auto *test : {&negative, &vertical, &masked, &occupied, &black, &ambiguous}) {
    test->geom.guided_recovery = true;
    test->refresh_pyramids();
    auto p = test->step();
    check(p.stereo_recovery_attempted == 1 && !p.stereo_recovered && !test->get_feature_database()->get_feature(100),
          "guided recovery accepted invalid or ambiguous match");
  }
}
