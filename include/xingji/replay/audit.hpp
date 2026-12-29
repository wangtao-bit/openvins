// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "xingji/diagnostics/match_probe.hpp"
#include <cstdint>
#include <fstream>
#include <memory>
namespace xingji::fusion {
class FilterState;
}
namespace xingji::replay {
// The detector runs synchronously in replay mode. Bind its diagnostic
// callback to one session, rather than persisting state across runs.
struct MatchAudit final : diagnostics::MatchProbe {
    MatchAudit(const std::shared_ptr<fusion::FilterState>& filter_state);
    void observe(const std::vector<cv::Mat>&, const std::vector<cv::Mat>&, const std::vector<cv::Point2f>&,
                 const std::vector<cv::Point2f>&, std::vector<uchar>&, cv::Size, int,
                 cv::TermCriteria) override;
    MatchAudit(const MatchAudit&) = delete;
    MatchAudit& operator=(const MatchAudit&) = delete;
    void begin_frame(int64_t timestamp) {
        frame = timestamp;
        checked = rejected = 0;
    }
    char mode = 0;
    const std::shared_ptr<fusion::FilterState> state;
    std::ofstream matches;
    int64_t frame = 0;
    size_t checked = 0, rejected = 0;
};
} // namespace xingji::replay
