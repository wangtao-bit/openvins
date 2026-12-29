#pragma once

#include <opencv2/core.hpp>
#include <deque>
#include <optional>
#include <vector>

namespace xingji::replay {

// All rotations map from the second frame in the subscript to the first.
struct StereoRig {
    cv::Matx33d K[2], R_ci, R_rl;
    cv::Vec4d D[2];
    cv::Vec3d t_ci, t_rl;
};

struct MapPose {
    double time;
    cv::Matx33d R_wi;
    cv::Vec3d p;
};

struct MapUpdate {
    cv::Vec3d offset{0, 0, 0};
    double step = 0;
    const char* reason = "idle";
    int accepted = 0, min_inliers = 0;
};

// Only the transform from odometry into the map changes. No state feedback.
class MapCorrection {
public:
    void beginEpisode() { prior = shift; }
    MapUpdate hold(const char* reason);
    MapUpdate advance(double time, double dt, const std::optional<std::vector<cv::Vec3d>>& observations);
    cv::Vec3d offset() const { return shift; }

private:
    cv::Vec3d shift{0, 0, 0}, previous{0, 0, 0}, prior{0, 0, 0};
    std::optional<cv::Vec3d> target;
    double last_match = -1;
};

class LocalMapMatcher {
public:
    explicit LocalMapMatcher(StereoRig calibration) : rig(calibration) {}
    MapUpdate update(MapPose pose, double gyro, double speed, bool stopped, bool visible, const cv::Mat& left,
                     const cv::Mat& right);

private:
    struct Frame {
        MapPose pose;
        cv::Mat left, right, descriptors;
        std::vector<cv::Point2f> pixels;
        std::vector<cv::Point3d> points;
        int valid = 0;
    };
    bool prepare(Frame& frame) const;
    int match(const Frame& anchor, const Frame& current, cv::Vec3d& offset) const;

    StereoRig rig;
    MapCorrection correction;
    std::deque<Frame> anchors;
    double last_frame = -1, last_fast = -1, last_sample = -1;
};
} // namespace xingji::replay
