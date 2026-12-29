// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <algorithm>
#include <cstddef>
#include <vector>

#include <opencv2/core/hal/intrin.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

namespace xingji::sensing {
namespace detail {

#if CV_SIMD128 && (defined(__GNUC__) || defined(__clang__))
// Compute the FAST-9 response for 16 adjacent centers. A bright arc is
// limited by its darkest pixel, and a dark arc by its brightest pixel.
inline cv::v_uint8x16 fast9_score(const uchar* p, std::ptrdiff_t stride) {
    using V = cv::v_uint8x16;
    const V ring[] = {cv::v_load(p - 3 * stride),
                      cv::v_load(p - 3 * stride + 1),
                      cv::v_load(p - 2 * stride + 2),
                      cv::v_load(p - stride + 3),
                      cv::v_load(p + 3),
                      cv::v_load(p + stride + 3),
                      cv::v_load(p + 2 * stride + 2),
                      cv::v_load(p + 3 * stride + 1),
                      cv::v_load(p + 3 * stride),
                      cv::v_load(p + 3 * stride - 1),
                      cv::v_load(p + 2 * stride - 2),
                      cv::v_load(p + stride - 3),
                      cv::v_load(p - 3),
                      cv::v_load(p - stride - 3),
                      cv::v_load(p - 2 * stride - 2),
                      cv::v_load(p - 3 * stride - 1)};
    // Each 9-pixel arc contains an even-aligned block of eight pixels
    // and one of its two neighbors. Test both extensions together.
    V lo[8], hi[8], lo4[8], hi4[8];
    for (int i = 0; i < 8; ++i) {
        lo[i] = cv::v_min(ring[2 * i], ring[2 * i + 1]);
        hi[i] = cv::v_max(ring[2 * i], ring[2 * i + 1]);
    }
    for (int i = 0; i < 8; ++i) {
        lo4[i] = cv::v_min(lo[i], lo[(i + 1) % 8]);
        hi4[i] = cv::v_max(hi[i], hi[(i + 1) % 8]);
    }
    V bright = cv::v_setzero_u8(), dark = cv::v_setall_u8(255);
    for (int i = 0; i < 8; ++i) {
        const V before = ring[(2 * i + 15) % 16], after = ring[(2 * i + 8) % 16];
        const V lo8 = cv::v_min(lo4[i], lo4[(i + 2) % 8]), hi8 = cv::v_max(hi4[i], hi4[(i + 2) % 8]);
        bright = cv::v_max(bright, cv::v_min(lo8, cv::v_max(before, after)));
        dark = cv::v_min(dark, cv::v_max(hi8, cv::v_min(before, after)));
    }
    const V center = cv::v_load(p);
    // Unsigned vector subtraction saturates at zero. FAST uses a strict
    // difference > threshold, so the last passing threshold is one less.
    return cv::v_max(bright - center, center - dark) - cv::v_setall_u8(1);
}
#endif

// Keep the detector's raster order, including equal scores. The existing
// per-cell sort and mask apply after this step, just as for cv::FAST.
inline void grid_fast(const cv::Mat& tile, std::vector<cv::KeyPoint>& points, int threshold, bool nonmax) {
#if CV_SIMD128 && (defined(__GNUC__) || defined(__clang__))
    if (nonmax && threshold > 0 && threshold <= 255 && tile.type() == CV_8UC1 && tile.cols >= 22 &&
        tile.rows >= 7) {
        points.clear();
        const int last = tile.cols - 3;
        const auto limit = cv::v_setall_u8(threshold);
        // Below-threshold scores cannot suppress a passing candidate.
        cv::Mat scores = cv::Mat::zeros(tile.size(), CV_8U);
        // Overlap the last vector so every radius-three neighborhood is in the ROI.
        for (int y = 3; y < tile.rows - 3; ++y) {
            for (int x = 3; x < last; x += 16) {
                const int start = std::min(x, last - 16);
                cv::v_store(scores.ptr(y) + start, fast9_score(tile.ptr(y) + start, tile.step));
            }
        }
        auto max3 = [](const uchar* q) {
            return cv::v_max(cv::v_load(q), cv::v_max(cv::v_load(q - 1), cv::v_load(q + 1)));
        };
        for (int y = 3; y < tile.rows - 3; ++y) {
            for (int x = 3; x < last; x += 16) {
                const int start = std::min(x, last - 16);
                const uchar* p = scores.ptr(y) + start;
                const auto adjacent =
                    cv::v_max(max3(scores.ptr(y - 1) + start), max3(scores.ptr(y + 1) + start));
                const auto side = cv::v_max(cv::v_load(p + 1), cv::v_load(p - 1));
                const auto score = cv::v_load(p);
                unsigned mask = cv::v_signmask((score >= limit) & (score > cv::v_max(side, adjacent)));
                mask &= 0xffffu << (x - start); // omit lanes already emitted by the preceding vector
                while (mask) {
                    const int i = __builtin_ctz(mask);
                    points.emplace_back(start + i, y, 7.f, -1.f, p[i]);
                    mask &= mask - 1;
                }
            }
        }
        return;
    }
#endif
    cv::FAST(tile, points, threshold, nonmax);
}

// Each point is refined independently against the full image, including
// pixels across cell boundaries. Keep the output in its original order.
inline void refine_grid_points(const cv::Mat& image, std::vector<cv::Point2f>& points, cv::Size window,
                               cv::Size zero_zone, const cv::TermCriteria& criteria) {
    cv::Mat rows(points, false);
    cv::parallel_for_(
        cv::Range(0, rows.rows),
        [&](const cv::Range& range) {
            cv::Mat block = rows.rowRange(range);
            cv::cornerSubPix(image, block, window, zero_zone, criteria);
        },
        4);
}
} // namespace detail
} // namespace xingji::sensing
