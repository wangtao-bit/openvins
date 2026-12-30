// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/ros2/stereo_backlog.hpp"
#include <cmath>
#include <deque>
#include <stdexcept>

using xingji::fusion::StereoBacklog;

namespace {
struct Exposure {
    double timestamp;
};

void check(bool ok, const char* reason) {
    if (!ok)
        throw std::logic_error(reason);
}
} // namespace

int main() {
    StereoBacklog cold;
    check(!cold.can_enqueue(24, .8, .20), "no startup reserve during IMU starvation");
    check(cold.can_enqueue(24, .8, .01) && cold.can_enqueue(35, 1.17, .01), "cold start rejected");
    check(!cold.can_enqueue(36, 1.2, .01) && cold.expired(1.21), "unbounded startup reserve");
    check(!cold.completed(true, 1., 1.9), "stale first pose published");
    check(cold.can_enqueue(25, .85, .02), "could not drain startup reserve");
    check(cold.can_enqueue(5, .16, .01) && cold.completed(true, 2., 2.06), "failed to catch up");
    check(!cold.can_enqueue(24, .8, .01), "tracking inherited the startup reserve");
    cold.completed(false, 3., 3.);
    check(!cold.can_enqueue(24, .8, .01), "suspension reopened startup reserve");

    StereoBacklog paused;
    check(paused.completed(true, 5., 5.) && !paused.completed(true, 5.1, 5.55),
          "stale pose escaped after delayed IMU coverage");
    check(paused.skips() == 0 && paused.completed(true, 5.5, 5.55), "recovery required dropping frames");

    StereoBacklog policy;
    std::deque<Exposure> frames;
    for (int i = 1; i <= 8; ++i)
        frames.push_back({i / 30.});
    check(policy.redundant(frames, 1.) == 0, "do not thin startup frames");
    check(policy.completed(true, 0., 0.), "live output before overload");
    check(policy.redundant(frames, .099) == 0, "IMU must cover retained successor");
    check(policy.redundant(frames, .101) == 1, "never drop a prepared head");
    check(policy.completed(false, 0., 0.), "suspension");
    check(!policy.redundant(frames, 1.), "do not thin suspended estimator input");

    policy.completed(true, 0., 0.);
    frames.clear();
    for (int i = 1; i <= 26; ++i) {
        const auto j = policy.redundant(frames, i / 30.);
        if (i <= 6)
            check(!j, "normal backlog must be retained");
        if (j) {
            check(j + 1 < frames.size(), "keep both bracketing images");
            frames.erase(frames.begin() + j);
            policy.dropped();
        }
        check(frames.size() < StereoBacklog::limit, "850 ms pause should be recoverable");
        frames.push_back({i / 30.});
    }
    check(frames.size() + policy.skips() == 26 && policy.skips() > 0, "queue accounting");
    check(frames.front().timestamp == 1. / 30., "prepared head was displaced");
    check(policy.expired(1.21) && !policy.expired(.850), "hard time limit during overload");
    std::deque<Exposure> short_queue{{.1}, {.133}, {.167}};
    check(!policy.completed(true, 1., 1.2), "do not forward a stale estimate");
    check(policy.completed(true, 1., 1.12), "resume live output as latency decreases");
    check(policy.redundant(short_queue, 1.) == 1, "keep draining below high watermark");
    double prev = 0.;
    for (auto frame : frames) {
        double step = frame.timestamp - prev;
        check(step > 0. && step <= .070, "oversized visual interval");
        const double lag = frames.back().timestamp - frame.timestamp;
        check(policy.completed(true, frame.timestamp, frames.back().timestamp) == (lag <= .150),
              "do not stream stale poses while catching up");
        prev = frame.timestamp;
    }
    check(!policy.redundant(short_queue, 1.), "exit recovery after catching up");
    frames.clear();
    for (int i = 1; i <= 24; ++i)
        frames.push_back({i / 20.});
    check(!policy.redundant(frames, 2.), "20 Hz exposures cannot be combined");
}
