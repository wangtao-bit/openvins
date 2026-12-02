// Compile as C++14 with ov_core/src on the include path and OpenCV 4.
#include "track/TemporalStereoMerge.h"
#include <limits>

int main() {
  using namespace ov_core::detail;
  const cv::Size ls(100, 50), rs(80, 40);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  CV_Assert(measured_pixel({99.9f, 49.9f}, ls) && measured_pixel({0, 0}, ls));
  CV_Assert(!measured_pixel({100.f, 0}, ls) && !measured_pixel({0.f, 50}, ls));
  CV_Assert(!measured_pixel({-.1f, 0}, ls) && !measured_pixel({nan, 2}, ls));
  // 1: right outside but LK said OK; 2: left boundary; 3: right NaN;
  // 4/7: both valid, reversed right order; 5: left failed LK; 6: right only.
  std::vector<cv::KeyPoint> l, r, gl, gr;
  for (auto p : std::vector<cv::Point2f>{{1, 1}, {100, 1}, {2, 2}, {4, 4}, {5, 5}, {7, 7}})
    l.emplace_back(p, 1.f);
  for (auto p : std::vector<cv::Point2f>{{6, 6}, {80, 1}, {7, 7}, {5, 5}, {1, 2}, {nan, 2}, {4, 4}})
    r.emplace_back(p, 1.f);
  std::vector<size_t> il, ir;
  merge_temporal_stereo(l, {1, 2, 3, 4, 5, 7}, {1, 1, 1, 1, 0, 1}, ls, r, {6, 1, 7, 5, 2, 3, 4}, {1, 1, 1, 1, 1, 1, 1}, rs, gl, il, gr, ir);
  CV_Assert(il == (std::vector<size_t>{1, 3, 4, 7}) && ir == (std::vector<size_t>{4, 7, 6, 5, 2}));
  CV_Assert(gl[0].pt == l[0].pt && gr[0].pt == r.back().pt);
  gl.clear();
  gr.clear();
  il.clear();
  ir.clear();
  merge_temporal_stereo({}, {}, {}, ls, r, {6, 1, 7, 5, 2, 3, 4}, {0, 0, 0, 0, 0, 0, 0}, rs, gl, il, gr, ir);
  CV_Assert(gl.empty() && gr.empty());
}
