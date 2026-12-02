#ifndef OV_CORE_STEREO_TRACK_TRACE_H
#define OV_CORE_STEREO_TRACK_TRACE_H

#include <bitset>

namespace ov_core {
// Only the ordered diagnostic invocation installs this pointer. The two temporal
// LK lanes receive disjoint Eye pointers explicitly and join before publication.
struct StereoTrackTrace {
  struct Eye {
    int lk = -1, ransac = -1, cells = -1; // -1: not measured, not zero survivors
    template<class Points> void coverage(const Points &points, int w, int h) {
      std::bitset<16> occupied;
      for (const auto &kp : points) {
        const auto &p = kp.pt;
        if (p.x >= 0 && p.x < w && p.y >= 0 && p.y < h)
          occupied.set(4 * int(4.0 * p.y / h) + int(4.0 * p.x / w));
      }
      cells = static_cast<int>(occupied.count());
    }
  } left, right;
  int active = -1, terminated = -1;
  static StereoTrackTrace *&current() { static thread_local StereoTrackTrace *p = nullptr; return p; }
};
} // namespace ov_core
#endif
