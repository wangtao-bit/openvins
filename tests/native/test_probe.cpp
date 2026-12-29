// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/diagnostics/match_probe.hpp"
#include <stdexcept>
#include <future>

using xingji::diagnostics::MatchProbe;

struct Probe final : MatchProbe {
    void observe(const std::vector<cv::Mat>&, const std::vector<cv::Mat>&,
                 const std::vector<cv::Point2f>&, const std::vector<cv::Point2f>&,
                 std::vector<uchar>&, cv::Size, int, cv::TermCriteria) override {}
};

static bool no_session() {
    try {
        MatchProbe::current();
        return false;
    } catch (const std::logic_error&) {
        return true;
    }
}

int main() {
    if (!no_session())
        return 1;
    {
        Probe outer;
        try {
            Probe nested;
            return 2;
        } catch (const std::logic_error&) {
        }
        if (&MatchProbe::current() != &outer || !std::async(std::launch::async, no_session).get())
            return 3;
    }
    return no_session() ? 0 : 4;
}
