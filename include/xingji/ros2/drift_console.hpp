#pragma once

#include "xingji/diagnostics/filter_trace.hpp"
#include "xingji/diagnostics/frame_performance.hpp"
#include <iomanip>
#include <sstream>
#include <string>

namespace xingji::fusion {
inline std::string drift_summary(const FilterTrace& t, const xingji::sensing::FramePerformance& r,
                                 size_t frame) {
    std::ostringstream o;
    o << std::fixed << "【漂移诊断】帧=" << frame << " 图像时间=" << std::setprecision(6) << r.timestamp
      << " 秒 " << t.route << "；图像队列=" << static_cast<size_t>(r.queue_size)
      << " 对，排队=" << std::setprecision(1) << r.queue_wait_ms << " 毫秒";
    if (t.imu_change == 1)
        o << "，IMU 积分周期变化（来源待核实）";
    if (t.imu_change == 2)
        o << "，IMU 标定计数变化";
    if (!t.pose_valid)
        o << "，已停发位姿，以下仅为内部估计";
    if (t.stationary_reset)
        o << "，双目与 IMU 确认静止后恢复相对定位";
    const auto& s = t.snap[FilterTrace::End];
    if (!std::isnan(s.stamp)) {
        o << std::setprecision(3) << "；位置=(" << s.p[0] << ',' << s.p[1] << ',' << s.p[2]
          << ") 米，速度=" << std::hypot(std::hypot(s.v[0], s.v[1]), s.v[2]) << " 米/秒";
        o << "；各阶段位置变化：";
        const auto* prev = &t.snap[FilterTrace::Start];
        for (const auto& entry : {std::make_pair(FilterTrace::Zupt, "零速"),
                                  {FilterTrace::Prop, "惯性预测"},
                                  {FilterTrace::Msckf, "短轨迹更新"},
                                  {FilterTrace::Slam, "地标更新"},
                                  {FilterTrace::NewLandmarks, "地标初始化"}}) {
            const auto& x = t.snap[entry.first];
            if (std::isnan(x.stamp))
                continue;
            o << entry.second << '=' << std::setprecision(2)
              << 1000 * std::hypot(std::hypot(x.p[0] - prev->p[0], x.p[1] - prev->p[1]), x.p[2] - prev->p[2])
              << "毫米 ";
            prev = &x;
        }
    }
    o << "；零速=" << t.zero;
    if (t.disp_n >= 0)
        o << std::setprecision(2) << "（图像位移=" << t.disp << '/' << t.disp_limit
          << " 像素，共同观测=" << t.disp_n << "）";
    if (!std::isnan(t.chi))
        o << std::setprecision(3) << " 判定速度/门限=" << t.speed << '/' << t.speed_limit
          << " 米/秒，卡方/门限=" << t.chi << '/' << t.chi_limit;
    o << "；实际更新点/候选：短轨迹=" << t.ms_used << '/' << int(r.msckf_candidates)
      << "，地标=" << t.slam_used << '/' << t.slam_input << "，新建地标=" << t.new_used;
    auto count = [](int x) { return x < 0 ? std::string("未执行") : std::to_string(x); };
    const auto& f = t.stereo;
    o << "；【视觉约束】光流成功(左/右)=" << count(f.left.lk) << '/' << count(f.right.lk)
      << "，几何内点(左/右)=" << count(f.left.ransac) << '/' << count(f.right.ransac)
      << "，活跃/结束轨迹=" << count(f.active) << '/' << count(f.terminated)
      << "，覆盖格(左/右，各16格)=" << count(f.left.cells) << '/' << count(f.right.cells);
    if (!std::isnan(t.snap[FilterTrace::Msckf].stamp)) {
        o << "；短轨迹候选=" << int(r.msckf_candidates) << "，观测不足=" << int(r.msckf_short)
          << "，三角化成功/失败=" << t.triangulated << '/' << int(r.msckf_triangulation_reject)
          << "（其中条件数超限=" << t.ill_conditioned << "），细化失败=" << int(r.msckf_refinement_reject)
          << "，重投影误差≤2像素(仅诊断，通过/检查)=" << t.reproj_passed << '/' << t.reproj_tested
          << "，卡方拒绝=" << int(r.msckf_gate_reject) << "，实际更新点=" << t.ms_used
          << "，滤波观测维度=" << t.update_dim;
        if (t.angle_count)
            o << "，去旋转后视差角(各轨迹相对锚点最大角的均值)=" << std::setprecision(3)
              << t.mean_anchor_angle() << "度";
    } else {
        o << "；本帧未执行短轨迹更新流程";
    }
    return o.str();
}
} // namespace xingji::fusion
