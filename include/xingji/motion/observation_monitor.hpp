#pragma once

#include "xingji/model/samples.hpp"
#include <array>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <unordered_map>

namespace xingji::sensing {
class ImageTracker;
}
namespace xingji::fusion {
class FilterState;

// Sensor time governs evidence. A live deadline only gates optional work.
class ObservationMonitor {
public:
    enum Change { None = 0, Timing = 1, Calibration = 2 };
    void feed(const xingji::sensing::InertialSample& sample);
    Change begin_frame(double imu_end, bool backlogged = false);
    bool defer_recovery() const { return backlogged_; }
    bool update(const std::shared_ptr<FilterState>& state, xingji::sensing::ImageTracker& tracker,
                const xingji::sensing::ImageBatch& frame, bool zupt, double gravity,
                const Eigen::Vector3d* visual_velocity = nullptr);
    void enable_adaptive(bool enabled) { adaptive = enabled; }
    double unsupported_time() const { return unsupported; }
    int recovery_kind() const { return evidence; }
    bool reset_at(double stamp) const { return last_reset == stamp; }
    bool valid() const { return !suspended; }
    int support = 0;
    using Clock = std::chrono::steady_clock;
    void set_stereo_quality(size_t pairs, Clock::time_point frame_deadline) {
        stereo_pairs = pairs;
        deadline = frame_deadline;
        budgeted = true;
    }
    bool needs_stereo_repair() const { return budgeted && stereo_pairs < 3 && unsupported >= .12; }
    bool reliable() const {
        // Only accepted temporal tracks and established map points count.
        // With no stereo depth, require stronger temporal evidence.
        return budgeted ? support >= (stereo_pairs >= 3 ? 3 : 6) : support > 0;
    }
    bool has_budget(int reserve_ms) const {
        return deadline == Clock::time_point{} ||
               Clock::now() + std::chrono::milliseconds(reserve_ms) < deadline;
    }

private:
    using Points = std::array<std::unordered_map<size_t, cv::Point2f>, 2>;
    bool observe(double stamp, xingji::sensing::ImageTracker& tracker,
                 const xingji::sensing::ImageBatch& frame, double gravity);
    void check_support(double stamp, bool zupt, double speed);
    double unsupported = 0, still = 0;

    Change classify(const xingji::sensing::InertialSample& sample);
    bool quiet(double gravity);
    bool verify_low_motion(const xingji::sensing::ImageBatch& frame, double gravity, bool zupt);
    bool adaptive = false;
    bool backlogged_ = false, budgeted = false;
    size_t stereo_pairs = 0;
    Clock::time_point deadline{};
    int evidence = 0, consistent = 0;
    struct Capture {
        double stamp;
        std::array<cv::Mat, 2> images;
    };
    std::deque<Capture> history;
    double verified_since = -1;
    std::mutex mutex;
    std::deque<xingji::sensing::InertialSample> pending, window;
    std::deque<unsigned> periods;
    double previous_time = -1, before_us = 0, end = -1;
    unsigned gyro_cal = 0, accel_cal = 0;
    double anchor_time = -1, previous_frame = -1, last_support = -1, last_reset = -1;
    bool changed = false, suspended = false, have_position = false;
    Points anchor;
    Eigen::Vector3d mean_w, mean_a, anchor_position;
};
} // namespace xingji::fusion
