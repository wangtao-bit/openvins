// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstddef>

namespace xingji::fusion {

// Access only under the sensor FIFO lock. All times are exposure timestamps.
class StereoBacklog {
public:
    static constexpr std::size_t limit = 24;
    bool expired(double span) const { return catching_up_ && span > 1.2; }

    // A valid stationary update can supply odometry before the first visual update.
    // Don't thin the bootstrap window, or a suspended estimator's input.
    bool completed(bool tracking, double stamp, double newest) {
        tracking_ = tracking;
        const double lag = newest - stamp;
        if (lag <= .075)
            catching_up_ = false;
        return !catching_up_ || lag <= .150;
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
    bool tracking_ = false, catching_up_ = false;
    std::size_t skips_ = 0;
};

} // namespace xingji::fusion
