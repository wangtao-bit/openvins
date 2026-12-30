// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/tracking/contrast_controller.hpp"
#include "xingji/ros2/preview_image.hpp"
#include "xingji/tracking/sparse_flow.hpp"
#include "xingji/tracking/gray_pyramid.hpp"
#include <future>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

using namespace xingji::sensing;

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

static void contrast(cv::RNG& rng) {
    // Include odd widths, non-contiguous rows, dark/bright thresholds and
    // constant exposures. The reference operation is cv::equalizeHist.
    for (int width : {1, 5, 127, 640, 1280}) {
        cv::Mat backing(640, width + 7, CV_8U);
        auto src = backing.colRange(3, 3 + width);
        for (int value : {0, 31, 32, 95, 96, 255, -1, -2}) {
            if (value >= 0)
                src.setTo(value);
            else
                rng.fill(src, cv::RNG::UNIFORM, 0, value == -1 ? 256 : 7);
            cv::Mat expected, actual;
            cv::equalizeHist(src, expected);
            GrayHistogram(src).equalize(src, actual);
            const double scale = std::min(1., 480. / width);
            cv::Mat preview;
            cv::resize(src, preview, {}, scale, scale, cv::INTER_AREA);
            check(cv::norm(preview, xingji::fusion::preview_image(src, scale), cv::NORM_INF) == 0,
                  "preview changed");
            check(cv::norm(expected, actual, cv::NORM_INF) == 0, "histogram pixels changed");
        }
    }
}

static void pyramids(cv::RNG& rng) {
    for (auto size : {cv::Size(1280, 640), cv::Size(640, 320), cv::Size(751, 479), cv::Size(80, 56)}) {
        for (int w : {15, 17}) {
            const cv::Size win(w, w);
            cv::Mat input(size, CV_8U);
            rng.fill(input, cv::RNG::UNIFORM, 0, 256);
            std::vector<cv::Mat> reference, result;
            cv::buildOpticalFlowPyramid(input, reference, win, 5, false);
            detail::gray_pyramid(input, result, win, 5);
            check(result.size() == reference.size(), "wrong number of pyramid levels");
            for (size_t i = 0; i < result.size(); ++i) {
                auto a = reference[i], b = result[i];
                check(a.size() == b.size(), "pyramid shape changed");
                a.adjustROI(w, w, w, w);
                b.adjustROI(w, w, w, w);
                check(cv::norm(a, b, cv::NORM_INF) == 0, "pyramid or reflected border changed");
            }
        }
    }
}

static void flow(unsigned seed) {
    cv::RNG rng(seed);
    using Pyramid = std::vector<cv::Mat>;
    for (cv::Size size : {cv::Size(127, 91), cv::Size(1280, 640), cv::Size(321, 243)}) {
        cv::Mat backing(size.height + 1, size.width + 4, CV_8U), dst;
        cv::Mat src = backing(cv::Rect(3, 1, size.width, size.height));
        for (int width : {9, 15, 17, 9}) {
            cv::Size win(width, width);
            rng.fill(src, cv::RNG::UNIFORM, 0, 256);
            cv::warpAffine(src, dst, cv::Matx23d(1, 0, -2.25, 0, 1, 1.5), size, cv::INTER_LINEAR,
                           cv::BORDER_REFLECT_101);
            Pyramid dense, dense_dst, images, other;
            cv::buildOpticalFlowPyramid(src, dense, win, 5);
            cv::buildOpticalFlowPyramid(dst, dense_dst, win, 5);
            detail::gray_pyramid(src, images, win, 5);
            detail::gray_pyramid(dst, other, win, 5);
            std::vector<cv::Point2f> points{{0, 0},
                                            {.49f, 1},
                                            {-2, 1},
                                            {-25, 0},
                                            {float(size.width) - .5f, float(size.height) - .5f},
                                            {float(size.width) + 1, 0}};
            for (int i = 0; i < 100; ++i)
                points.emplace_back(rng.uniform(0.f, float(size.width)),
                                    rng.uniform(0.f, float(size.height)));
            for (int levels : {0, 1, 3, 5}) {
                const auto flags = levels % 2 ? cv::OPTFLOW_USE_INITIAL_FLOW : 0;
                const cv::TermCriteria criteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 15, .03);
                auto ref = points, test = points;
                std::vector<float> ref_error, test_error;
                std::vector<uchar> ref_ok, test_ok;
                cv::calcOpticalFlowPyrLK(dense, dense_dst, points, ref, ref_ok, ref_error, win, levels,
                                         criteria, flags);
                detail::sparse_flow(images, other, points, test, test_ok, test_error, win, levels, criteria,
                                    flags);
                check(ref_ok == test_ok && test.size() == ref.size(), "LK acceptance changed");
                for (size_t i = 0; i < test.size(); ++i)
                    if (ref_ok[i])
                        check(test[i] == ref[i] && ref_error[i] == test_error[i], "LK solution changed");
            }
        }
    }
}

int main() {
    cv::setNumThreads(0);
    cv::RNG rng(381);
    contrast(rng);
    pyramids(rng);
    auto partner = std::async(std::launch::async, flow, 53);
    flow(17);
    partner.get();
}
