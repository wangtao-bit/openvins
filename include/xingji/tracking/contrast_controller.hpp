// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <algorithm>
#include <array>
#include <climits>
#include <numeric>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <vector>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

namespace xingji::sensing {

// One pass per eye supplies both the stereo exposure policy and the
// equalization LUT. Counts are summed before applying any intensity mapping.
class GrayHistogram {
    friend class ContrastController;
    std::array<int, 256> bins{};
    int pixels;

#if defined(__aarch64__) && defined(__ARM_NEON)
    // Four 64-entry tables cover all 8-bit inputs. Each TBX keeps the
    // previous result for indices outside its own interval.
    static void lookup(const cv::Mat& image, cv::Mat& dst, const uchar* lut) {
        dst.create(image.size(), CV_8U);
        const auto a = vld1q_u8_x4(lut), b = vld1q_u8_x4(lut + 64);
        const auto c = vld1q_u8_x4(lut + 128), d = vld1q_u8_x4(lut + 192);
        const auto run = [&](uint8x16_t x) {
            auto v = vqtbl4q_u8(a, x);
            v = vqtbx4q_u8(v, b, vsubq_u8(x, vdupq_n_u8(64)));
            v = vqtbx4q_u8(v, c, vsubq_u8(x, vdupq_n_u8(128)));
            return vqtbx4q_u8(v, d, vaddq_u8(x, vdupq_n_u8(64)));
        };
        for (int y = 0; y < image.rows; ++y) {
            const auto* src = image.ptr<uchar>(y);
            auto* out = dst.ptr<uchar>(y);
            int x = 0;
            for (; x <= image.cols - 32; x += 32) {
                auto p = vld1q_u8(src + x), q = vld1q_u8(src + x + 16);
                vst1q_u8(out + x, run(p));
                vst1q_u8(out + x + 16, run(q));
            }
            for (; x < image.cols; ++x)
                out[x] = lut[src[x]];
        }
    }
#endif

public:
    explicit GrayHistogram(const cv::Mat& image) {
        CV_Assert(image.type() == CV_8UC1 && !image.empty() && image.total() <= INT_MAX);
        pixels = static_cast<int>(image.total());
        // calcHist returns floating-point counts. Keep exact bins for
        // larger images too, where a bin can exceed float integer precision.
        if (pixels > (1 << 24)) {
            for (int y = 0; y < image.rows; ++y) {
                const auto* row = image.ptr<uchar>(y);
                for (int x = 0; x < image.cols; ++x)
                    ++bins[row[x]];
            }
            return;
        }
        const int channel = 0, count = 256;
        const float range[] = {0.f, 256.f};
        const float* ranges[] = {range};
        cv::Mat hist;
        cv::calcHist(&image, 1, &channel, cv::noArray(), hist, 1, &count, ranges);
        for (int i = 0; i < count; ++i)
            bins[i] = static_cast<int>(hist.at<float>(i));
    }

    void equalize(const cv::Mat& input, cv::Mat& output) const {
        int first = 0;
        while (bins[first] == 0)
            ++first;
        if (bins[first] == pixels) {
            input.copyTo(output);
            return;
        }
        // Match equalizeHist's exclusion of the first occupied bin, single
        // precision CDF scale and round-to-nearest conversion.
        const float scale = 255.f / (pixels - bins[first]);
        uchar lut[256] = {};
        int sum = 0;
        for (int i = first + 1; i < 256; ++i) {
            sum += bins[i];
            lut[i] = cv::saturate_cast<uchar>(sum * scale);
        }
#if defined(__aarch64__) && defined(__ARM_NEON)
        lookup(input, output, lut);
#else
        cv::LUT(input, cv::Mat(1, 256, CV_8U, lut), output);
#endif
    }
};

// The ordered preparation lane makes a single decision for both eyes.
class ContrastController {
public:
    double update(double stamp, const std::vector<cv::Mat>& images) {
        if (images.size() != 2 || images[0].empty() || images[1].empty() || images[0].type() != CV_8UC1 ||
            images[1].type() != CV_8UC1) {
            reset();
            return 0;
        }
        return weight(stamp, GrayHistogram(images[0]), GrayHistogram(images[1]));
    }

    double weight(double stamp, const GrayHistogram& left, const GrayHistogram& right) {
        if (!std::isfinite(stamp)) {
            reset();
            return 0;
        }
        double dark = 0, bright = 0;
        bool both_lit = true;
        for (const auto* h : {&left, &right}) {
            const auto first = h->bins.begin();
            dark += 0.5 * std::accumulate(first, first + 32, 0) / h->pixels;
            const double lit = double(std::accumulate(first + 96, h->bins.end(), 0)) / h->pixels;
            bright += 0.5 * lit;
            both_lit = both_lit && lit >= 0.05;
        }

        // Global equalization can spend most of its contrast on a dark foreground.
        // Require a brighter region to track and ignore brief changes during motion.
        const bool mixed = both_lit && dark >= 0.40 && bright >= 0.10;
        if (last < 0 || stamp <= last || stamp - last > 0.10) {
            // A new stream has no previous pyramid to preserve.
            active = mixed;
            since = -1;
        }
        last = stamp;
        if (!mixed)
            since = -1;
        else if (since < 0)
            since = stamp;
        else if (stamp - since >= 1.0)
            active = true;

        // Hysteresis avoids switching the photometric model on every threshold crossing.
        if (dark <= 0.20)
            active = false;
        return active ? std::clamp((dark - 0.20) / 0.20, 0., 1.) : 0.;
    }

private:
    void reset() {
        last = since = -1;
        active = false;
    }
    double last = -1, since = -1;
    bool active = false;
};

} // namespace xingji::sensing
