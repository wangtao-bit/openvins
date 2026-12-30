// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <opencv2/imgproc.hpp>

namespace xingji::fusion {

// Bound corner selection for the secondary recovery searches. Keep LK,
// triangulation, cell coverage and motion thresholds in original pixels.
inline void recovery_corners(const cv::Mat& image, std::vector<cv::Point2f>& points, int count,
                             double spacing, const std::vector<cv::Mat>* pyramid = nullptr,
                             double quality = .005) {
    int level = 0;
    while (level < 2 && (image.cols >> level) >= 640 && (image.rows >> level) >= 320)
        ++level;
    const int scale = 1 << level;
    cv::Mat small;
    const bool from_pyramid = pyramid && pyramid->size() > static_cast<size_t>(level);
    if (level == 0)
        small = image;
    else if (from_pyramid)
        small = (*pyramid)[level]; // built without derivatives
    else
        cv::resize(image, small, {}, 1. / scale, 1. / scale, cv::INTER_AREA);
    cv::goodFeaturesToTrack(small, points, count, quality, spacing / scale, cv::noArray(), level ? 3 : 5);
    if (!level || points.empty())
        return;
    for (auto& point : points) {
        point *= scale;
        if (!from_pyramid)
            point += cv::Point2f(.5f * (scale - 1), .5f * (scale - 1));
    }
    cv::cornerSubPix(image, points, cv::Size(4, 4), cv::Size(-1, -1),
                     {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 8, .03});
}
} // namespace xingji::fusion
