// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <opencv2/core.hpp>
#include <stdexcept>
#include <vector>

namespace xingji::diagnostics {
// Replay only. The live asynchronous top-off worker does not dispatch
// probes, so no diagnostic state crosses a worker or session boundary.
class MatchProbe {
public:
    static MatchProbe& current() {
        if (!active_)
            throw std::logic_error("Stereo probe outside replay session");
        return *active_;
    }

    MatchProbe(const MatchProbe&) = delete;
    MatchProbe& operator=(const MatchProbe&) = delete;
    virtual void observe(const std::vector<cv::Mat>& left, const std::vector<cv::Mat>& right,
                         const std::vector<cv::Point2f>& from, const std::vector<cv::Point2f>& to,
                         std::vector<uchar>& mask, cv::Size window, int levels, cv::TermCriteria criteria) = 0;

protected:
    MatchProbe() {
        if (active_)
            throw std::logic_error("Replay session already active on this thread");
        active_ = this;
    }
    virtual ~MatchProbe() { active_ = nullptr; }

private:
    inline static thread_local MatchProbe* active_ = nullptr;
};
} // namespace xingji::diagnostics
