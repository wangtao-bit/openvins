// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstddef>

namespace xingji::fusion {

// Access only under the sensor FIFO lock. All times are exposure timestamps.
class StereoBacklog {
public:
    static constexpr std::size_t limit = 24;
    static constexpr double max_lag = 1.2;
    static constexpr std::size_t startup_limit = 36; // 1.2 s at 30 Hz
    bool expired(double span) const { return (catching_up_ || draining_startup_) && span > max_lag; }

    // A cold worker may take longer than the 24-pair tracking queue to start.
    // Keep all bootstrap measurements, only while IMU is arriving on time.
    // Bound this one-time reserve by both exposure count and sensor time.
    bool can_enqueue(std::size_t queued, double span, double imu_lag) {
        if (queued < limit) {
            draining_startup_ = false;
            return true;
        }
        if ((started_ && !draining_startup_) || queued >= startup_limit || span > max_lag || imu_lag > .075)
            return false;
        draining_startup_ = true;
        return true;
    }

    // A valid stationary update can supply odometry before the first visual update.
    // Don't thin the bootstrap window, or a suspended estimator's input.
    bool completed(bool tracking, double stamp, double newest) {
        tracking_ = tracking;
        const double lag = newest - stamp;
        started_ |= tracking;
        if (started_ && !tracking)
            draining_startup_ = false;
        // The first frame after an IMU callback stall can be stale even
        // when the camera FIFO has not yet dropped any exposures.
        if (tracking && lag > .150)
            catching_up_ = true;
        if (lag <= .075)
            catching_up_ = false;
        return lag <= .150;
    }

    // Zero means keep all. Never change the head: it can already be in preparation.
    // Only remove a middle exposure when its retained successor is covered by
    // the IMU and the resulting step remains within the tracker's 75 ms window.
    template <class Queue> std::size_t redundant(const Queue& frames, double covered_until) const {
        // Hysteresis: start at six pairs but keep thinning down to two.
        // Otherwise the queue can hover at its high watermark indefinitely.
        if (!tracking_ || frames.size() < (catching_up_ ? 3u : 6u))
            return 0;
        for (std::size_t i = 1; i + 1 < frames.size(); ++i) {
            const double next = frames[i + 1].timestamp;
            if (next > covered_until)
                break;
            if (next - frames[i - 1].timestamp <= .070)
                return i;
        }
        return 0;
    }

    void dropped() {
        ++skips_;
        catching_up_ = true;
    }
    std::size_t skips() const { return skips_; }

private:
    bool started_ = false, draining_startup_ = false;
    bool tracking_ = false, catching_up_ = false;
    std::size_t skips_ = 0;
};

} // namespace xingji::fusion
