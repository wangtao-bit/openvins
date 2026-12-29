#ifndef OV_MSCKF_STATIONARY_RECOVERY_H
#define OV_MSCKF_STATIONARY_RECOVERY_H

#include "utils/sensor_data.h"
#include <array>
#include <deque>
#include <memory>
#include <mutex>
#include <unordered_map>

namespace ov_core {
class TrackBase;
}
namespace ov_msckf {
class State;

// All decisions use sensor time. Only the ordered stereo worker consumes samples.
class StationaryRecovery {
public:
  enum Change { None = 0, Timing = 1, Calibration = 2 };
  void feed(const ov_core::ImuData &sample);
  Change begin_frame(double imu_end);
  bool update(const std::shared_ptr<State> &state, ov_core::TrackBase &tracker, const ov_core::CameraData &frame, bool zupt,
              double gravity, const Eigen::Vector3d *visual_velocity = nullptr);
  void enable_adaptive(bool enabled) { adaptive = enabled; }
  double unsupported_time() const { return unsupported; }
  int recovery_kind() const { return evidence; }
  bool valid() const { return !suspended; }
  int support = 0;

private:
  using Points = std::array<std::unordered_map<size_t, cv::Point2f>, 2>;
  bool observe(double stamp, ov_core::TrackBase &tracker, const ov_core::CameraData &frame, double gravity);
  void check_support(double stamp, bool zupt, double speed);
  double unsupported = 0, still = 0;

  Change classify(const ov_core::ImuData &sample);
  bool quiet(double gravity);
  bool verify_low_motion(const ov_core::CameraData &frame, double gravity);
  bool adaptive = false;
  int evidence = 0, consistent = 0;
  struct Capture {
    double stamp;
    std::array<cv::Mat,2> images;
  };
  std::deque<Capture> history;
  double verified_since = -1;
  std::mutex mutex;
  std::deque<ov_core::ImuData> pending, window;
  std::deque<unsigned> periods;
  double previous_time = -1, before_us = 0, end = -1;
  unsigned gyro_cal = 0, accel_cal = 0;
  double anchor_time = -1, previous_frame = -1, last_support = -1, last_reset = -1;
  bool changed = false, suspended = false, have_position = false;
  Points anchor;
  Eigen::Vector3d mean_w, mean_a, anchor_position;
};
} // namespace ov_msckf
#endif
