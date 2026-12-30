// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <opencv2/imgproc.hpp>

namespace xingji::fusion {

// Preview only. Each group of eight source pixels spans exactly three
// equal areas. Keep unrounded sums through both axes and round ties to even.
inline cv::Mat preview_image(const cv::Mat& image, double scale) {
    if (image.type() != CV_8UC1 || image.cols != 1280 || image.rows % 8 != 0 || scale != 3. / 8.) {
        cv::Mat dst;
        cv::resize(image, dst, {}, scale, scale, cv::INTER_AREA);
        return dst;
    }
    cv::Mat dst(image.rows / 8 * 3, 480, CV_8U);
    auto rounded = [](unsigned sum) { return (sum + 31 + ((sum >> 6) & 1)) >> 6; };
    for (int y = 0; y < image.rows; y += 8) {
        unsigned short rows[8][480];
        for (int k = 0; k < 8; ++k) {
            const auto* p = image.ptr<uchar>(y + k);
            for (int x = 0; x < 480; x += 3, p += 8) {
                rows[k][x] = 3 * (p[0] + p[1]) + 2 * p[2];
                rows[k][x + 1] = p[2] + 3 * (p[3] + p[4]) + p[5];
                rows[k][x + 2] = 2 * p[5] + 3 * (p[6] + p[7]);
            }
        }
        auto* a = dst.ptr<uchar>(y / 8 * 3);
        auto* b = a + dst.step[0];
        auto* c = b + dst.step[0];
        for (int x = 0; x < 480; ++x) {
            a[x] = rounded(3 * (rows[0][x] + rows[1][x]) + 2 * rows[2][x]);
            b[x] = rounded(rows[2][x] + 3 * (rows[3][x] + rows[4][x]) + rows[5][x]);
            c[x] = rounded(2 * rows[5][x] + 3 * (rows[6][x] + rows[7][x]));
        }
    }
    return dst;
}

} // namespace xingji::fusion
