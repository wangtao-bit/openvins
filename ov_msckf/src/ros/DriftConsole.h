#ifndef OV_MSCKF_DRIFT_CONSOLE_H
#define OV_MSCKF_DRIFT_CONSOLE_H

#include "core/DriftTrace.h"
#include "utils/FramePerformance.h"
#include <iomanip>
#include <sstream>
#include <string>

namespace ov_msckf {
inline std::string drift_summary(const DriftTrace &t, const ov_core::FramePerformance &r, size_t frame) {
  std::ostringstream o;
  o << std::fixed << "【漂移诊断】帧=" << frame << " 图像时间=" << std::setprecision(6) << r.timestamp << " 秒 " << t.route
    << "；图像队列=" << static_cast<size_t>(r.queue_size) << " 对，排队=" << std::setprecision(1) << r.queue_wait_ms << " 毫秒";
  const auto &s = t.snap[DriftTrace::End];
  if (!std::isnan(s.stamp)) {
    o << std::setprecision(3) << "；位置=(" << s.p[0] << ',' << s.p[1] << ',' << s.p[2] << ") 米，速度="
      << std::hypot(std::hypot(s.v[0], s.v[1]), s.v[2]) << " 米/秒";
    o << "；各阶段位置变化：";
    const auto *prev = &t.snap[DriftTrace::Start];
    for (const auto &entry : {std::make_pair(DriftTrace::Zupt,"零速"), {DriftTrace::Prop,"惯性预测"}, {DriftTrace::Msckf,"短轨迹更新"},
                              {DriftTrace::Slam,"地标更新"}, {DriftTrace::NewLandmarks,"地标初始化"}}) {
      const auto &x = t.snap[entry.first];
      if (std::isnan(x.stamp)) continue;
      o << entry.second << '=' << std::setprecision(2) << 1000 * std::hypot(std::hypot(x.p[0]-prev->p[0], x.p[1]-prev->p[1]), x.p[2]-prev->p[2]) << "毫米 ";
      prev = &x;
    }
  }
  o << "；零速=" << t.zero;
  if (t.disp_n >= 0) o << std::setprecision(2) << "（图像位移=" << t.disp << '/' << t.disp_limit << " 像素，共同观测=" << t.disp_n << "）";
  if (!std::isnan(t.chi)) o << std::setprecision(3) << " 判定速度/门限=" << t.speed << '/' << t.speed_limit << " 米/秒，卡方/门限=" << t.chi << '/' << t.chi_limit;
  o << "；实际更新点/候选：短轨迹=" << t.ms_used << '/' << int(r.msckf_candidates) << "，地标=" << t.slam_used << '/' << t.slam_input << "，新建地标=" << t.new_used;
  return o.str();
}
} // namespace ov_msckf
#endif
