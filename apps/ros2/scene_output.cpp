/*
 * OpenVINS: An Open Platform for Visual-Inertial Research
 * Copyright (C) 2018-2023 Patrick Geneva
 * Copyright (C) 2018-2023 Guoquan Huang
 * Copyright (C) 2018-2023 OpenVINS Contributors
 * Copyright (C) 2018-2019 Kevin Eckenhoff
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 * Modified for Xingji VIO, 2026-12-29. See NOTICE.md for provenance.
 */

#include "xingji/ros2/ros_bridge.hpp"
#include "xingji/ros2/preview_image.hpp"
#include "xingji/pipeline/fusion_engine.hpp"
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

using namespace xingji::fusion;

namespace {
using FeaturePixels = std::unordered_map<size_t, cv::Point>;

cv::Mat render_preview(const TrackPreview& frame, std::map<size_t, FeaturePixels>& previous) {
    std::vector<cv::Mat> views;
    int width = 0, height = 0;
    for (const auto& eye : frame.images) {
        const auto id = eye.first;
        const cv::Mat& image = eye.second;
        if (image.empty())
            continue;
        const double scale = std::min(1.0, 480.0 / image.cols);
        const cv::Mat small = preview_image(image, scale);
        cv::Mat view;
        cv::cvtColor(small, view, cv::COLOR_GRAY2BGR);
        const auto& points = frame.points.at(id);
        const auto& ids = frame.ids.at(id);
        auto& last = previous[id];
        FeaturePixels current;
        for (size_t i = 0; i < points.size(); ++i) {
            const cv::Point pos = points[i].pt * scale;
            const auto feature = ids.at(i);
            auto old = last.find(feature);
            if (old != last.end())
                cv::line(view, old->second, pos, {0, 200, 255}, 1);
            cv::circle(view, pos, 2, {0, 255, 0}, -1);
            current.emplace(feature, pos);
        }
        last = std::move(current);
        if (!frame.overlay.empty())
            cv::putText(view, frame.overlay, {5, 18}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 0, 255}, 1);
        views.push_back(view);
        width += view.cols;
        height = std::max(height, view.rows);
    }
    cv::Mat mosaic = cv::Mat::zeros(height, width, CV_8UC3);
    int x = 0;
    for (const auto& eye : views) {
        eye.copyTo(mosaic(cv::Rect(x, 0, eye.cols, eye.rows)));
        x += eye.cols;
    }
    return mosaic;
}
} // namespace

void RosBridge::preview_loop() {
    using Clock = std::chrono::steady_clock;
    std::map<size_t, FeaturePixels> previous;
    int64_t last_stamp = 0;
    while (!ordered_stop) {
        const auto next = Clock::now() + std::chrono::milliseconds(100);
        try {
            if (!preview_jpeg->get_subscription_count()) {
                std::this_thread::sleep_until(next);
                continue;
            }
            std::unique_ptr<TrackPreview> frame;
            {
                std::unique_lock<std::mutex> lock(preview_mutex);
                preview_requested = true;
                preview_ready.wait_until(lock, next, [&] { return ordered_stop || preview_frame; });
                preview_requested = false;
                if (ordered_stop)
                    return;
                frame = std::move(preview_frame);
            }
            if (!frame)
                continue;
            if (frame->stamp_ns - last_stamp > 500000000)
                previous.clear();
            last_stamp = frame->stamp_ns;
            const cv::Mat mosaic = render_preview(*frame, previous);
            std_msgs::msg::Header header;
            header.frame_id = "cam0";
            header.stamp = rclcpp::Time(frame->stamp_ns);
            if (!mosaic.empty()) {
                sensor_msgs::msg::CompressedImage msg;
                msg.header = header;
                msg.format = "bgr8; jpeg compressed bgr8";
                if (cv::imencode(".jpg", mosaic, msg.data, {cv::IMWRITE_JPEG_QUALITY, 75}))
                    preview_jpeg->publish(msg);
            }
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(_node->get_logger(), *_node->get_clock(), 5000, "跳过特征预览帧：%s",
                                 e.what());
        }
        std::this_thread::sleep_until(next);
    }
}
