/* OpenVINS: An Open Platform for Visual-Inertial Research (GPL-3.0-or-later). */
#pragma once

#include <algorithm>
#include <opencv2/core.hpp>
#include <vector>

namespace xingji::sensing {
namespace detail {
// LK may report success on a border-extended pyramid. Its prediction is a
// measurement only when the pixel is in the original image. Positive tests
// reject NaNs too, without converting a nonfinite float to an integer.
inline bool measured_pixel(const cv::Point2f& p, const cv::Size& s) {
    return p.x >= 0 && p.y >= 0 && p.x < s.width && p.y < s.height;
}

// Preserve each valid eye independently, but retain the original database
// insertion order: paired rights first (in left order), then unmatched rights.
inline void merge_temporal_stereo(const std::vector<cv::KeyPoint>& left, const std::vector<size_t>& lid,
                                  const std::vector<uchar>& lok, cv::Size ls,
                                  const std::vector<cv::KeyPoint>& right, const std::vector<size_t>& rid,
                                  const std::vector<uchar>& rok, cv::Size rs, std::vector<cv::KeyPoint>& gl,
                                  std::vector<size_t>& il, std::vector<cv::KeyPoint>& gr,
                                  std::vector<size_t>& ir) {
    CV_Assert(left.size() == lid.size() && left.size() == lok.size() && right.size() == rid.size() &&
              right.size() == rok.size());
    auto append_right = [&](size_t i) {
        gr.push_back(right[i]);
        ir.push_back(rid[i]);
    };
    for (size_t i = 0; i < left.size(); ++i) {
        if (!lok[i] || !measured_pixel(left[i].pt, ls))
            continue;
        gl.push_back(left[i]);
        il.push_back(lid[i]);
        const auto match = std::find(rid.begin(), rid.end(), lid[i]);
        if (match == rid.end())
            continue;
        const size_t j = static_cast<size_t>(match - rid.begin());
        if (rok[j] && measured_pixel(right[j].pt, rs))
            append_right(j);
    }
    for (size_t j = 0; j < right.size(); ++j) {
        if (rok[j] && measured_pixel(right[j].pt, rs) && std::find(ir.begin(), ir.end(), rid[j]) == ir.end())
            append_right(j);
    }
}
} // namespace detail
} // namespace xingji::sensing
