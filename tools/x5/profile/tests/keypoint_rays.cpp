// Compile as C++14 with ov_core/src, Eigen and OpenCV. Check scalar equivalence, including dynamic dispatch.
#include "track/KeypointRays.h"
#include "cam/CamEqui.h"
#include <cstring>

struct OffsetModel : ov_core::CamRadtan {
  using CamRadtan::CamRadtan;
  Eigen::Vector2f undistort_f(const Eigen::Vector2f &p) override { return p + Eigen::Vector2f(5.f, -2.f); }
};

int main() {
  ov_core::CamRadtan radtan(1280, 640);
  ov_core::CamEqui equi(1280, 640);
  OffsetModel custom(1280, 640);
  for (ov_core::CamBase *cam : std::vector<ov_core::CamBase *>{&radtan, &equi, &custom}) {
    for (double fx : {490., 513.}) { // No stale intrinsics across frames.
      Eigen::Matrix<double,8,1> params;
      params << fx, 290., 640., 313., .004, -.0008, .001, -.002;
      cam->set_value(params);
      std::vector<cv::KeyPoint> keys;
      for (int n : {0,1,2,70,139}) {
        for (int i = keys.size(); i < n; ++i)
          keys.emplace_back(cv::Point2f((i*311)%1280 + .125f, (i*223)%640 + .25f), 1.f);
        const auto pixels = keys;
        const auto rays = ov_core::detail::keypoint_rays(*cam, keys);
        CV_Assert(rays.size() == keys.size());
        for (size_t i=0; i<keys.size(); ++i) {
          auto expected = cam->undistort_cv(pixels[i].pt);
          CV_Assert(std::memcmp(&expected.x,&rays[i].x,sizeof(float)) == 0 &&
                    std::memcmp(&expected.y,&rays[i].y,sizeof(float)) == 0 && keys[i].pt == pixels[i].pt);
        }
      }
    }
  }
}
