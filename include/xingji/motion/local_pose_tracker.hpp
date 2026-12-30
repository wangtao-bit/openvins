// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "xingji/support/single_worker.hpp"
#include <chrono>
#include <memory>
#include <future>
#include <opencv2/core.hpp>
#include <vector>

namespace xingji::fusion {

// Causal, camera-rate local position in the original VIO world axes.
// Does not feed vision back into the EKF or reuse the EKF covariance.
class LocalPoseTracker {
public:
    struct Rig {
        cv::Matx33d K[2], R_ci, R_rl;
        cv::Vec4d D[2];
        cv::Vec3d t_ci, t_rl;
    };
    // Scale only auxiliary recovery work. The main filter always sees the original calibration.
    static Rig recovery_pair(const Rig& rig, cv::Mat& left, cv::Mat& right);
    struct Output {
        double stamp = -1;
        cv::Vec3d position{};
        int inliers = 0;
        double anchor_age = 0, elapsed_ms = 0;
        bool matched = false;
    };
    void reset();
    const Output& update(const Rig& rig, double stamp, const cv::Matx33d& R_wi, const cv::Vec3d& p,
                         double speed, const cv::Mat& left, const cv::Mat& right);
    const Output& output() const { return current; }
    // A single skipped 30 Hz exposure may be bridged. Never count a skip
    // as an observation or reuse a velocity at a newer timestamp.
    static bool can_bridge(double dt) { return dt > .01 && dt <= .075; }
    static int confirmed_matches(int streak, const Output& cur, double dt, bool budgeted) {
        return cur.matched && cur.inliers >= 20 && can_bridge(dt) && (budgeted || dt <= .05)
                   ? std::min(streak + 1, 4)
                   : 0;
    }
    void request_recovery(double stamp, bool limited = false) {
        compact = limited;
        coarse_detection = true;
        active_until = std::max(active_until, stamp + .35);
    }

private:
    friend class MotionPoseTracker;
    struct Anchor {
        double stamp = -1;
        cv::Matx33d R_wi;
        cv::Vec3d position;
        std::vector<cv::Mat> pyramid;
        std::vector<cv::Point2f> pixels;
        std::vector<cv::Point3d> points;
    };
    // The travel channel owns a separate adjacent-frame reference.
    bool coarse_detection = false, compact = false;
    bool adjacent = false;
    bool revisit = false;
    void start(const Output& origin, const Rig& rig, const cv::Matx33d& R_wi,
               const std::vector<cv::Mat>& left, const std::vector<cv::Mat>& right);
    bool measure(const Rig& rig, const cv::Matx33d& R_wi, const std::vector<cv::Mat>& left,
                 const std::vector<cv::Mat>& right, cv::Vec3d& position, cv::Matx33d* relative = nullptr);
    Anchor anchor;
    std::vector<cv::Mat> recent_left, recent_right;
    cv::Matx33d last_rotation;
    Output current;
    cv::Vec3d shift{};
    double speed_envelope = 0;
    double active_until = -1;
};

// Additional output only. Never feeds correlated observations into the EKF.
// R_wi maps IMU to world, gyro maps the current IMU into the previous one.
class MotionPoseTracker {
public:
    struct Output {
        double stamp = -1, yaw = 0, elapsed_ms = 0;
        cv::Vec3d position{};
        int inliers = 0;
        cv::Vec3d heading_bias{};
        double transverse_mps = 0;
        int flow_tracks = 0, flow_inliers = 0, flow_cells = 0;
        bool updating_bias = false;
        int turn_inliers = 0;
        bool turn_confirmed = false;
        cv::Vec3d turn_shift{};
        double turn_yaw = 0;
        double speed_adjustment = 0;
        enum Source { Base = 0, Stereo = 1, Bridge = 2, Bearing = 3 } source = Base;
    };
    struct Sample {
        cv::Matx33d R_wi;
        cv::Vec3d velocity, bias;
        bool robust = false;
        bool turn_recovery = false;
        bool adaptive = false;
        double propagated_speed = -1;
        int support = 0;
        bool defer_revisit = false;
        bool compact_revisit = false;
        bool async_revisit = false;
    };
    struct Observation {
        cv::Vec3d delta{};
        int inliers = 0;
        cv::Vec3d transverse{};
        bool bearing = false;
    };
    void reset();
    const Output& output() const { return corrected.stamp >= 0 ? corrected : current; }
    const Output& update(const LocalPoseTracker::Rig& rig, const LocalPoseTracker::Output& base,
                         const Sample& sample, const cv::Matx33d* gyro, const cv::Mat& left,
                         const cv::Mat& right);

private:
    friend struct TravelTest;
    void integrate(const LocalPoseTracker::Output& base, const Sample& sample, const cv::Matx33d* gyro,
                   const Observation& obs);
    void observe_bearing(const LocalPoseTracker::Rig& rig, const Sample& sample, const cv::Matx33d& gyro,
                         const cv::Mat& left, double dt, Observation& obs);
    cv::Mat last_flow_image;
    double quiet_duration = 0;
    double speed_error = 0, fast_time = 0;
    // Keep this transform separate from the inertial propagation and
    // short-baseline tracker. A revisit never becomes a second EKF update.
    struct TurnState {
        LocalPoseTracker key;
        bool awaiting_result = false;
        double last_backlog = -1;
        double still = 0, last_turn = -1, last_check = -1, candidate = -1, confirmed = -1;
        cv::Vec3d shift{}, target{}, proposed{}, pending{}, last_position{};
        double yaw = 0, target_yaw = 0, proposed_yaw = 0;
    } turn;
    // One optional job with value-owned input, never a queue. Reset invalidates
    // the result without waiting for the worker or freeing its images.
    struct TurnResult {
        LocalPoseTracker tracker;
        double stamp = -1, reference = -1, yaw = 0;
        cv::Vec3d shift{};
        int inliers = 0;
        std::chrono::steady_clock::time_point begin, end;
    };
    std::future<TurnResult> turn_job;
    std::unique_ptr<SingleWorker<TurnResult>> turn_worker;
    void accept_revisit(const TurnResult& match);
    void recover_turn(const LocalPoseTracker::Rig& rig, const Sample& sample, const cv::Matx33d* gyro,
                      double dt, const cv::Mat& left, const cv::Mat& right);
    Output corrected;
    LocalPoseTracker vision;
    Output current;
    Sample previous;
    cv::Vec3d last_position{}, velocity_error{};
    double last_match = -1;
    int moving = 0, agreements = 0;
};
} // namespace xingji::fusion
