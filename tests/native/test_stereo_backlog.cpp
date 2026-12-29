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
