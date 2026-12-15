#pragma once
#include <opencv2/core.hpp>

namespace stereo_ab {
void filter(const std::vector<cv::Mat> &left, const std::vector<cv::Mat> &right,
            const std::vector<cv::Point2f> &p, const std::vector<cv::Point2f> &q,
            std::vector<uchar> &mask, cv::Size win, int levels, cv::TermCriteria criteria);
}
