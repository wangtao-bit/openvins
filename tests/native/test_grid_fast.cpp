// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/tracking/grid_fast.hpp"
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

static void compare(const cv::Mat& tile, int threshold, bool nonmax = true) {
    std::vector<cv::KeyPoint> expected, actual(1);
    cv::FAST(tile, expected, threshold, nonmax);
    xingji::sensing::detail::grid_fast(tile, actual, threshold, nonmax);
    auto same = [](const cv::KeyPoint& a, const cv::KeyPoint& b) {
        return a.pt == b.pt && a.response == b.response && a.size == b.size && a.angle == b.angle &&
               a.octave == b.octave && a.class_id == b.class_id;
    };
    if (expected.size() != actual.size() ||
        !std::equal(expected.begin(), expected.end(), actual.begin(), same)) {
        std::cerr << "FAST mismatch on " << tile.size() << " threshold=" << threshold << " nonmax=" << nonmax
                  << " expected=" << expected.size() << " actual=" << actual.size() << '\n';
        throw std::runtime_error("grid FAST changed the ordered keypoints");
    }
}

static void compare_refinement(const cv::Mat& image, int count, cv::RNG& rng) {
    std::vector<cv::Point2f> expected;
    for (int i = 0; i < count; ++i)
        expected.emplace_back(rng.uniform(0, image.cols), rng.uniform(0, image.rows));
    auto actual = expected;
    const cv::TermCriteria criteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 20, 0.001);
    cv::cornerSubPix(image, expected, {5, 5}, {-1, -1}, criteria);
    xingji::sensing::detail::refine_grid_points(image, actual, {5, 5}, {-1, -1}, criteria);
    if (expected != actual)
        throw std::runtime_error("parallel refinement changed point positions or order");
}

int main(int argc, char** argv) {
    cv::setNumThreads(4);
    cv::RNG rng(1234);
    for (int w = 5; w <= 55; ++w) {
        for (int h : {5, 7, 8, 33}) {
            cv::Mat parent(h + 3, w + 11, CV_8U);
            rng.fill(parent, cv::RNG::UNIFORM, 0, 256);
            const cv::Mat roi = parent(cv::Rect(5, 1, w, h));
            for (int threshold : {0, 1, 12, 20, 254, 255, rng.uniform(2, 254)})
                compare(roi, threshold);
            compare(roi, 20, false);
        }
    }
    cv::Mat tile = cv::Mat::zeros(128, 256, CV_8U);
    compare(tile, 20);
    for (int y = 0; y < tile.rows; ++y)
        for (int x = 0; x < tile.cols; ++x)
            tile.at<uchar>(y, x) = ((x / 6 + y / 6) % 2) * 255;
    compare(tile, 20);
    rng.fill(tile, cv::RNG::UNIFORM, 0, 2);
    tile *= 255;
    compare(tile, 254);
    cv::GaussianBlur(tile, tile, cv::Size(5, 5), 1);
    compare(tile, 20);

    for (int n : {1, 2, 3, 4, 5, 70, 75, 140})
        compare_refinement(tile, n, rng);

    // Optionally compare the X5's 5x5 grid on recorded grayscale frames.
    for (int i = 1; i < argc; ++i) {
        cv::Mat image = cv::imread(argv[i], cv::IMREAD_GRAYSCALE);
        if (image.empty())
            throw std::runtime_error(argv[i]);
        cv::equalizeHist(image, image);
        compare_refinement(image, 75, rng);
        const int w = image.cols / 5, h = image.rows / 5;
        for (int y = 0; y < 5; ++y)
            for (int x = 0; x < 5; ++x)
                compare(image(cv::Rect(x * w, y * h, w, h)), 20);
    }
    std::cout << "FAST comparison passed including " << argc - 1 << " recorded images\n";
}
