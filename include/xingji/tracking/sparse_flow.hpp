// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <algorithm>
#include <opencv2/core/hal/intrin.hpp>
#include <opencv2/video/tracking.hpp>

namespace xingji::sensing::detail {

// LK samples the source at a fixed location on each level. Only the target
// moves during iteration. Supply the same Scharr derivatives as OpenCV on
// the source windows, including the extra row/column for interpolation.
inline void scharr_row(const uchar* top, const uchar* mid, const uchar* bottom, short* out, int begin,
                       int end, int cols) {
    int x = begin;
    // REFLECT_101 makes the horizontal derivative zero at the left edge.
    if (x == 0 && end > 0) {
        out[0] = 0;
        out[1] = 6 * (bottom[1] - top[1]) + 10 * (bottom[0] - top[0]);
        ++x;
    }
#if CV_SIMD128
    const auto load = [](const uchar* p) { return cv::v_reinterpret_as_s16(cv::v_load_expand(p)); };
    for (; x + 8 <= end && x + 8 < cols; x += 8) {
        const auto tl = load(top + x - 1), tr = load(top + x + 1);
        const auto bl = load(bottom + x - 1), br = load(bottom + x + 1);
        const auto dx = load(mid + x + 1) - load(mid + x - 1);
        const auto dy = load(bottom + x) - load(top + x);
        const auto a = br - tl, b = tr - bl;
        const auto three = cv::v_setall_s16(3), ten = cv::v_setall_s16(10);
        cv::v_store_interleave(out + 2 * x, (a + b) * three + dx * ten, (a - b) * three + dy * ten);
    }
#endif
    for (; x < end; ++x) {
        const int l = x - 1;
        const int r = x + 1 < cols ? x + 1 : cols - 2;
        const int a = bottom[r] - top[l], b = top[r] - bottom[l];
        out[2 * x] = 3 * (a + b) + 10 * (mid[r] - mid[l]);
        out[2 * x + 1] = 3 * (a - b) + 10 * (bottom[x] - top[x]);
    }
}

inline void source_gradients(const cv::Mat& image, cv::Mat& gradients, const std::vector<cv::Point2f>& points,
                             cv::Size window, int level) {
    const float scale = 1.f / (1 << level);
    const cv::Point2f half((window.width - 1) * .5f, (window.height - 1) * .5f);
    const int w = image.cols, h = image.rows;
    auto fill = [&](int left, int top, int right, int bottom) {
        for (int y = top; y < bottom; ++y) {
            const int a = y ? y - 1 : 1, b = y + 1 < h ? y + 1 : h - 2;
            scharr_row(image.ptr(a), image.ptr(y), image.ptr(b), gradients.ptr<short>(y), left, right, w);
        }
    };
    // On small levels it is cheaper to compute a row once than to revisit
    // overlapping windows. Both paths have identical values at LK samples.
    const int patch_w = window.width + 1, patch_h = window.height + 1;
    if (points.size() * patch_w * patch_h >= image.total()) {
        fill(0, 0, w, h);
        return;
    }
    for (auto p : points) {
        const auto start = p * scale - half;
        if (!(start.x >= -window.width && start.x < w && start.y >= -window.height && start.y < h))
            continue;
        const int x = cvFloor(start.x), y = cvFloor(start.y);
        fill(std::max(0, x), std::max(0, y), std::min(w, x + patch_w), std::min(h, y + patch_h));
    }
}

// Only call with image-only pyramids produced by buildOpticalFlowPyramid.
// Workers share immutable images. Each has private, bounded derivative
// storage reused across calls. Only the outer zero border persists as data.
inline void sparse_flow(const std::vector<cv::Mat>& src, const std::vector<cv::Mat>& dst,
                        const std::vector<cv::Point2f>& points, std::vector<cv::Point2f>& next,
                        std::vector<uchar>& status, cv::OutputArray error, cv::Size window, int levels,
                        cv::TermCriteria criteria, int flags) {
    CV_Assert(!src.empty() && !dst.empty() && levels >= 0);
    constexpr int pad = 17; // largest window used by the motion trackers
    if (window.width > pad || window.height > pad) {
        cv::calcOpticalFlowPyrLK(src, dst, points, next, status, error, window, levels, criteria, flags);
        return;
    }
    levels = std::min(levels, int(std::min(src.size(), dst.size())) - 1);
    // Avoid reallocating full-sized scratch whenever the smaller recovery
    // images are processed on the same worker. Neither cache holds input images.
    static thread_local std::vector<cv::Mat> primary, compact;
    auto& scratch = src[0].cols <= 640 ? compact : primary;
    if (scratch.size() <= size_t(levels))
        scratch.resize(levels + 1);
    std::vector<cv::Mat> with_gradients;
    with_gradients.reserve(2 * (levels + 1));
    for (int level = 0; level <= levels; ++level) {
        const auto& image = src[level];
        CV_Assert(image.type() == CV_8UC1 && image.rows > 1 && image.cols > 1);
        auto& buffer = scratch[level];
        const auto size = image.size() + cv::Size(2 * pad, 2 * pad);
        if (buffer.size() != size)
            buffer = cv::Mat::zeros(size, CV_16SC2);
        cv::Mat roi = buffer(cv::Rect(pad, pad, image.cols, image.rows));
        source_gradients(image, roi, points, window, level);
        with_gradients.push_back(image);
        with_gradients.push_back(roi);
    }
    cv::calcOpticalFlowPyrLK(with_gradients, dst, points, next, status, error, window, levels, criteria,
                             flags);
}

} // namespace xingji::sensing::detail
