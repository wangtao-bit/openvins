#pragma once

#include "xingji/model/samples.hpp"
#include <array>
#include <deque>
#include <memory>
#include <mutex>
#include <unordered_map>

namespace xingji::sensing {
class ImageTracker;
}
namespace xingji::fusion {
class FilterState;

// All decisions use sensor time. Only the ordered stereo worker consumes samples.
class ObservationMonitor {
public:
    enum Change { None = 0, Timing = 1, Calibration = 2 };
    void feed(const xingji::sensing::InertialSample& sample);
    Change begin_frame(double imu_end);
    bool update(const std::shared_ptr<FilterState>& state, xingji::sensing::ImageTracker& tracker,
                const xingji::sensing::ImageBatch& frame, bool zupt, double gravity,
                const Eigen::Vector3d* visual_velocity = nullptr);
    void enable_adaptive(bool enabled) { adaptive = enabled; }
    double unsupported_time() const { return unsupported; }
    int recovery_kind() const { return evidence; }
    bool reset_at(double stamp) const { return last_reset == stamp; }
    bool valid() const { return !suspended; }
    int support = 0;

private:
    using Points = std::array<std::unordered_map<size_t, cv::Point2f>, 2>;
    bool observe(double stamp, xingji::sensing::ImageTracker& tracker,
                 const xingji::sensing::ImageBatch& frame, double gravity);
    void check_support(double stamp, bool zupt, double speed);
    double unsupported = 0, still = 0;

    Change classify(const xingji::sensing::InertialSample& sample);
    bool quiet(double gravity);
    bool verify_low_motion(const xingji::sensing::ImageBatch& frame, double gravity);
    bool adaptive = false;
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
