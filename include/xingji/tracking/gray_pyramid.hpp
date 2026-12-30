// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace xingji::sensing::detail {
#if defined(__aarch64__) && defined(__ARM_NEON)
// Apply the same separable [1 4 6 4 1] kernel as pyrDown. Work on even
// and odd columns separately, retaining all 16 bits until the last shift.
// Each vector yields eight output pixels. Loads can reach 14 pixels past
// the right edge, within the reflected LK border of the source level.
inline void half_gray(const cv::Mat& src, cv::Mat& dst) {
    const auto stride = src.step[0];
    auto col = [stride](const uchar* p) {
        const auto a = vld2_u8(p - 2 * stride), b = vld2_u8(p - stride), c = vld2_u8(p);
        const auto d = vld2_u8(p + stride), e = vld2_u8(p + 2 * stride);
        uint16x8x2_t r;
        for (int i = 0; i < 2; ++i) {
            auto v = vaddl_u8(a.val[i], e.val[i]);
            v = vmlaq_n_u16(v, vaddl_u8(b.val[i], d.val[i]), 4);
            r.val[i] = vmlal_u8(v, c.val[i], vdup_n_u8(6));
        }
        return r;
    };
    for (int y = 0; y < dst.rows; ++y) {
        const auto* p = src.ptr<uchar>(2 * y) - 2;
        auto* out = dst.ptr<uchar>(y);
        auto prev = col(p);
        for (int x = 0; x < dst.cols; x += 8) {
            p += 16;
            const auto cur = col(p);
            const auto center = vextq_u16(prev.val[0], cur.val[0], 1);
            const auto r = vextq_u16(prev.val[0], cur.val[0], 2);
            const auto near_r = vextq_u16(prev.val[1], cur.val[1], 1);
            const auto sum = vmlaq_n_u16(vaddq_u16(prev.val[0], r), vaddq_u16(prev.val[1], near_r), 4);
            vst1_u8(out + x, vrshrn_n_u16(vmlaq_n_u16(sum, center, 6), 8));
            prev = cur;
        }
    }
}
#endif

inline void gray_pyramid(const cv::Mat& image, std::vector<cv::Mat>& out, cv::Size window, int levels) {
#if defined(__aarch64__) && defined(__ARM_NEON)
    const int x = window.width, y = window.height;
    if (image.type() == CV_8UC1 && !image.isSubmatrix() && x >= 15 && y >= 2 && levels >= 1 && levels <= 5 &&
        image.cols % (8 << levels) == 0 && image.rows % (1 << levels) == 0 && (image.cols >> levels) > x &&
        (image.rows >> levels) > y) {
        out.resize(levels + 1);
        cv::Mat padded;
        cv::copyMakeBorder(image, padded, y, y, x, x, cv::BORDER_REFLECT_101);
        out[0] = padded(cv::Rect(x, y, image.cols, image.rows));
        for (int level = 1; level <= levels; ++level) {
            const auto& prev = out[level - 1];
            cv::Mat buffer(prev.rows / 2 + 2 * y, prev.cols / 2 + 2 * x, CV_8U);
            auto& small = out[level];
            small = buffer(cv::Rect(x, y, prev.cols / 2, prev.rows / 2));
            half_gray(prev, small);
            cv::copyMakeBorder(small, buffer, y, y, x, x, cv::BORDER_REFLECT_101 | cv::BORDER_ISOLATED);
        }
        return;
    }
#endif
    cv::buildOpticalFlowPyramid(image, out, window, levels, false);
}
} // namespace xingji::sensing::detail
