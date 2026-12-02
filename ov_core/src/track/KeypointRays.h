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
 */

#ifndef OV_CORE_KEYPOINT_RAYS_H
#define OV_CORE_KEYPOINT_RAYS_H

#include "cam/CamRadtan.h"
#include <opencv2/features2d.hpp>
#include <typeinfo>
#include <vector>

namespace ov_core {
namespace detail {
// CamRadtan's scalar undistort_f calls OpenCV once per point. Use the
// identical CV_32FC2 model in one call per eye; preserve other models' own
// dispatch (including fisheye) and the order of the RANSAC population.
inline void normalize_points(CamBase &camera, std::vector<cv::Point2f> &points) {
  if (points.empty()) return;
  if (typeid(camera) == typeid(CamRadtan)) {
    cv::undistortPoints(points, points, camera.get_K(), camera.get_D());
  } else {
    for (auto &point : points) point = camera.undistort_cv(point);
  }
}

// Preserve feature-index order and leave the measured pixels untouched.
inline std::vector<cv::Point2f> keypoint_rays(CamBase &camera, const std::vector<cv::KeyPoint> &keypoints) {
  std::vector<cv::Point2f> rays;
  rays.reserve(keypoints.size());
  for (const auto &keypoint : keypoints) rays.push_back(keypoint.pt);
  normalize_points(camera, rays);
  return rays;
}
} // namespace detail
} // namespace ov_core
#endif
