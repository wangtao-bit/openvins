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

#include "xingji/support/console_language.hpp"
#include "xingji/ros2/ros_bridge.hpp"
#include <iomanip>
#include "xingji/tracking/optical_flow_tracker.hpp"

#include "xingji/pipeline/fusion_engine.hpp"
#include "xingji/ros2/ros_conversions.hpp"
#include "xingji/simulation/simulator.hpp"
#include "xingji/filter/imu_integrator.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/simulation/dataset_reader.hpp"
#include "xingji/diagnostics/logger.hpp"
#include "xingji/diagnostics/frame_console.hpp"
#include "xingji/ros2/drift_console.hpp"
#include <cstdlib>
#include "xingji/model/samples.hpp"

using namespace xingji::sensing;
using namespace xingji::model;
using namespace xingji::fusion;

void RosBridge::stop_ordered() {
    if (!ordered_worker.joinable())
        return;
    {
        std::lock_guard<std::mutex> lock(camera_queue_mtx);
        ordered_stop = true;
    }
    ready.notify_one();
    prepare_ready.notify_one();
    ordered_worker.join();
    preview_ready.notify_one();
    {
        std::lock_guard<std::mutex> lock(pose_mutex);
        pose_done = true;
    }
    pose_ready.notify_one();
    if (preparation_worker.joinable())
        preparation_worker.join();
    {
        std::lock_guard<std::mutex> lock(diagnostics_mtx);
        diagnostics_done = true;
    }
    diagnostics_ready.notify_one();
    diagnostics_worker.join();
    if (trajectory_file.is_open()) {
        trajectory_file.close();
        if (!trajectory_file || diagnostics_dropped)
            RCLCPP_WARN(_node->get_logger(), "轨迹可能不完整，诊断队列丢弃=%zu 帧。", diagnostics_dropped);
    }
    // Flush the local recording before waiting on potentially slow DDS calls.
    if (preview_worker.joinable())
        preview_worker.join();
    pose_worker.join();
    RCLCPP_INFO(_node->get_logger(),
                XINGJI_TEXT("ordered: pose_sent=%zu live_replaced=%zu output_errors=%zu",
                            "【退出统计】已发送位姿=%zu 条，跳过过期实时帧=%zu 帧，发布异常=%zu 次"),
                pose_sent, pose_replaced, output_errors);
    if (drift_enabled) {
        drift_log << "【记录结束】诊断队列丢弃=" << diagnostics_dropped << " 帧\n";
        drift_file.close();
        drift_log.close();
        if (!drift_file || !drift_log)
            RCLCPP_ERROR(_node->get_logger(), "漂移记录未完整写入，请检查磁盘空间。");
    }
    if (console_write_failures)
        RCLCPP_WARN(_node->get_logger(),
                    XINGJI_TEXT("console frame logs not fully written=%zu (output sink unavailable)",
                                "【日志】有 %zu 帧的日志未完整写入（输出端不可用）。"),
                    console_write_failures);
    if (diagnostics_dropped)
        RCLCPP_WARN(_node->get_logger(),
                    XINGJI_TEXT("diagnostic jobs omitted (profile or console)=%zu",
                                "【日志】未写入的诊断任务（逐帧统计或终端日志）=%zu 个"),
                    diagnostics_dropped);
    for (int eye = 0; eye < 2; ++eye) {
        const auto& s = eye_input[eye];
        if (s.messages > 1 && s.last_ns > s.first_ns)
            RCLCPP_INFO(
                _node->get_logger(),
                XINGJI_TEXT(
                    "ordered: raw_eye=%d messages=%zu source_hz=%.3f gaps_above_50ms=%zu max_gap_ms=%.3f",
                    "【相机输入】相机编号=%d，收到=%zu 张，输入频率=%.3f 赫兹，超过 50 毫秒的间隔=%zu 次，最大间隔=%.3f 毫秒"),
                eye, s.messages, (s.messages - 1) * 1e9 / (s.last_ns - s.first_ns), s.long_gaps,
                s.max_gap_ns * 1e-6);
    }
    if (!incident_reason.empty() && !incident_dir.empty())
        write_incident();
    RCLCPP_INFO(
        _node->get_logger(),
        XINGJI_TEXT(
            "ordered: imu_rx=%zu imu_fed=%zu max_imu_gap_ms=%.3f cam_accepted=%zu frames_done=%zu queue_peak=%zu rate_skips=%zu skew_skips=%zu overload_skips_total=%zu",
            "【退出统计】惯性数据：收到=%zu 条，送入估计器=%zu 条，最大间隔=%.3f 毫秒；双目图像：接收=%zu 对，处理完成=%zu 对，队列峰值=%zu 对；按频率跳过=%zu 对，时间不同步跳过=%zu 对，累计过载跳帧=%zu 对"),
        imu_count, imu_fed, largest_imu_gap * 1000, cam_count, frames_done, max_depth, rate_skips, skew_skips,
        overload_skips);
}

namespace {
uint64_t steady_microseconds() {
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}
} // namespace

void RosBridge::mark_worker_phase(WorkerPhase phase) {
    worker_progress.store((steady_microseconds() << 3) | static_cast<uint64_t>(phase),
                          std::memory_order_relaxed);
}

void RosBridge::ordered_fault(const char* reason) {
    if (incident_reason.empty())
        incident_reason = reason;
    const auto snapshot = worker_progress.load(std::memory_order_relaxed);
    static const char* const names[] = {XINGJI_TEXT("waiting", "等待"),
                                        XINGJI_TEXT("imu_feed", "送入惯性数据"),
                                        XINGJI_TEXT("estimate", "估计"), XINGJI_TEXT("publish", "发布"),
                                        XINGJI_TEXT("profile_or_log", "统计或日志")};
    const auto phase_age_ms = snapshot ? (steady_microseconds() - (snapshot >> 3)) * .001 : 0.;
    const char* display_reason = reason;
    if (xingji::sensing::chinese_console()) {
        static const struct {
            const char *id, *text;
        } reasons[] = {
            {"non-increasing IMU timestamp", "惯性数据时间戳未递增"},
            {"IMU gap above 20 ms", "惯性数据间隔超过 20 毫秒"},
            {"IMU buffer full; camera stalled", "惯性缓冲区已满，相机输入停滞"},
            {"non-increasing stereo stamp", "双目图像时间戳未递增"},
            {"no IMU during stereo startup", "启动双目处理时未收到惯性数据"},
            {"stereo queue full; worker overloaded", "双目图像队列已满，估计线程处理不过来"},
            {"non-increasing calibrated camera to IMU time boundary", "校准后的相机到惯性时间边界未递增"},
            {"invalid calibrated camera to IMU time boundary", "校准后的相机到惯性时间边界无效"},
        };
        for (const auto& r : reasons)
            if (std::strcmp(r.id, reason) == 0) {
                display_reason = r.text;
                break;
            }
    }
    RCLCPP_ERROR(
        _node->get_logger(),
        XINGJI_TEXT(
            "ordered: %s; stopping estimator output, restart after checking inputs "
            "(stereo_pending=%zu imu_pending=%zu latest_imu_minus_front_cam_ms=%.1f "
            "prepared_head=%s worker_phase=%s phase_wall_ms=%.1f)",
            "【定位故障】%s；已停止输出位姿，请检查输入后重启。待处理双目=%zu 对，待处理惯性数据=%zu 条，最新惯性数据与队首图像的时间差=%.1f 毫秒，队首已预处理=%s，估计线程阶段=%s，该阶段已用=%.1f 毫秒"),
        display_reason, camera_queue.size(), imu_queue.size(),
        camera_queue.empty() ? 0.0 : 1000 * (newest_imu - camera_queue.front().timestamp - coverage_offset),
        !pipeline_preparation ? XINGJI_TEXT("disabled", "未启用")
                              : (prepared_front ? XINGJI_TEXT("yes", "是") : XINGJI_TEXT("no", "否")),
        snapshot ? names[snapshot & 7] : XINGJI_TEXT("startup", "启动"), phase_age_ms);
    ordered_stop = true;
    prepare_ready.notify_one();
    ready.notify_one();
}

// Called after the executor and both workers have stopped. No I/O on acquisition threads.
void RosBridge::write_incident() {
    try {
        auto output = [&](const std::string& name) {
            std::ofstream file;
            file.exceptions(std::ios::badbit | std::ios::failbit);
            file.open(incident_dir + "/" + name, std::ios::binary);
            return file;
        };
        auto pairs = output("pairs.csv");
        pairs << "index,left_ns,right_ns\n";
        size_t i = 0;
        for (const auto& pair : incident_pairs) {
            for (int eye = 0; eye < 2; ++eye) {
                const auto& img = eye ? pair.right : pair.left;
                auto file = output(std::to_string(i) + (eye ? "-right.pgm" : "-left.pgm"));
                file << "P5\n" << img.cols << ' ' << img.rows << "\n255\n";
                for (int y = 0; y < img.rows; ++y)
                    file.write(img.ptr<char>(y), img.cols);
                file.close();
            }
            pairs << i++ << ',' << pair.left_ns << ',' << pair.right_ns << '\n';
        }
        pairs.close();
        auto imu = output("imu0.csv");
        imu << "stamp_ns,wx,wy,wz,ax,ay,az,gyro_dt_us,accel_dt_us,gyro_cal,accel_cal\n"
            << std::setprecision(17);
        for (const auto& m : incident_imu) {
            imu << std::llround(m.timestamp * 1e9);
            for (const auto& v : {m.wm, m.am})
                imu << ',' << v.x() << ',' << v.y() << ',' << v.z();
            imu << ',' << m.gyro_dt_us << ',' << m.accel_dt_us << ',' << m.gyro_cal << ',' << m.accel_cal
                << '\n';
        }
        imu.close();
        auto done = output("complete.txt");
        done << incident_reason << '\n' << i << " stereo pairs, " << incident_imu.size() << " IMU samples\n";
        done.close();
        RCLCPP_INFO(_node->get_logger(),
                    XINGJI_TEXT("Saved fault window to %s", "【现场记录】故障窗口已保存至 %s"),
                    incident_dir.c_str());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(
            _node->get_logger(),
            XINGJI_TEXT("Incomplete fault window in %s: %s", "【现场记录】%s 中的故障窗口未保存完整：%s"),
            incident_dir.c_str(), e.what());
    }
}

// Slow output devices must not hold the frame FIFO. Only diagnostic records
// may be lost if the writer stays blocked; counted and reported at shutdown.
void RosBridge::diagnostics_loop() {
    std::string last_zero;
    size_t last_print = 0;
    bool write_error = false;
    for (;;) {
        std::deque<DiagnosticJob> batch;
        {
            std::unique_lock<std::mutex> lock(diagnostics_mtx);
            diagnostics_ready.wait(lock, [&] { return diagnostics_done || !diagnostics_queue.empty(); });
            if (diagnostics_queue.empty())
                return;
            batch.swap(diagnostics_queue);
        }
        // X5 little-endian: int64 IMU nanoseconds, then float64 x y z qx qy qz qw.
        // Flush before terminal output; an interrupted session needs no file footer.
        if (trajectory_file.is_open()) {
            static_assert(sizeof(double) == 8, "OVTRAJ01 requires binary64");
            for (const auto& job : batch) {
                if (job.row.pose_stamp_ns < 0)
                    continue;
                trajectory_file.write(reinterpret_cast<const char*>(&job.row.pose_stamp_ns), 8);
                trajectory_file.write(reinterpret_cast<const char*>(job.pose_values.data()),
                                      7 * sizeof(double));
            }
            if (!trajectory_file.flush()) {
                trajectory_file.close();
                RCLCPP_ERROR(_node->get_logger(), "轨迹写入失败，已停止记录轨迹。请检查磁盘空间。");
            }
        }
        for (const auto& job : batch) {
            if (!job.console.empty()) {
                // Do not retry a partial log: stdout can be a permanently full pipe.
                const auto n = std::fwrite(job.console.data(), 1, job.console.size(), stdout);
                const auto flushed = std::fflush(stdout);
                if (flushed != 0 || n != job.console.size() || std::ferror(stdout)) {
                    ++console_write_failures;
                    std::clearerr(stdout);
                }
            }
            const auto& row = job.row;
            if (profile_enabled) {
                row.write(performance_file);
                for (const auto& span : row.spans)
                    stage_file << row.timestamp << ',' << span.name << ','
                               << std::chrono::duration<double>(span.begin.time_since_epoch()).count() << ','
                               << std::chrono::duration<double>(span.end.time_since_epoch()).count() << '\n';
            }
            if (job.drift) {
                const auto& t = *job.drift;
                t.write(drift_file, job.number, row.timestamp, row.pose_stamp_ns);
                if (last_print == 0 || job.number - last_print >= 30 ||
                    (last_zero != t.zero && job.number - last_print >= 8)) {
                    const auto text = drift_summary(t, row, job.number);
                    drift_log << text << '\n';
                    drift_log.flush();
                    drift_file.flush();
                    RCLCPP_INFO(_node->get_logger(), "%s", text.c_str());
                    last_zero = t.zero;
                    last_print = job.number;
                }
                if (!write_error && (!drift_log || !drift_file)) {
                    write_error = true;
                    RCLCPP_ERROR(_node->get_logger(),
                                 "漂移记录写入失败，本次数据可能不完整。请检查磁盘空间。");
                }
            }
            if (profile_enabled && job.number % 30 == 0)
                RCLCPP_INFO(
                    _node->get_logger(),
                    XINGJI_TEXT(
                        "profile stamp=%.6f %s compute=%.2f queue=%.2f imu_wait=%.2f klt_wall=%.2f "
                        "msckf=%.2f slam=%.2f publish=%.2f log=%.2f ms tracks=%.0f/%.0f inliers=%.0f/%.0f "
                        "total=%.2f imu_q=%.0f imu_cb_max=%.3f imu_arrival_max=%.2f new/lost=%.0f/%.0f klt_tids=%.0f cpu_rx/est=%.0f/%.0f",
                        "【逐帧诊断】图像时间=%.6f 秒，阶段=%s；耗时（毫秒）：计算=%.2f，排队=%.2f，等待惯性数据=%.2f，光流跟踪=%.2f，多状态约束更新=%.2f，地标更新=%.2f，发布=%.2f，日志=%.2f；左右跟踪点=%.0f/%.0f，内点/候选=%.0f/%.0f，总耗时=%.2f 毫秒，惯性队列=%.0f 条，惯性回调最长=%.3f 毫秒，到达间隔最长=%.2f 毫秒，新增/丢失点=%.0f/%.0f，光流线程数=%.0f，接收/估计所用核=%.0f/%.0f"),
                    row.timestamp,
                    (xingji::sensing::chinese_console()
                         ? (std::strcmp(row.phase, "track") == 0 ? "跟踪" : "初始化")
                         : row.phase),
                    row.frame_compute_ms, row.queue_wait_ms, row.imu_wait_ms, row.klt_wall_ms,
                    row.msckf_total_ms, row.slam_update_ms, row.publish_ms, row.log_ms, row.tracked_left,
                    row.tracked_right, row.msckf_inliers, row.msckf_candidates, row.frame_total_ms,
                    row.imu_queue_size, row.imu_callback_ms, row.imu_interarrival_ms,
                    row.newly_added_features, row.lost_features, row.klt_threads, row.rx_cpu, row.est_cpu);
            if (job.number % 120 == 0) {
                RCLCPP_INFO(
                    _node->get_logger(),
                    XINGJI_TEXT(
                        "ordered: frames=%zu window_max_est_ms=%.1f window_max_viz_ms=%.1f "
                        "window_max_cam_backlog_ms=%.1f trail_points=%zu overload_skips_total=%zu",
                        "【实时处理】累计处理=%zu 对；最近 120 对：估计最长=%.1f 毫秒，可视化发布最长=%.1f 毫秒，取图时最大积压时间差=%.1f 毫秒；显示轨迹点=%zu，累计过载跳帧=%zu 对"),
                    job.number, job.est, job.viz, job.backlog, job.trail_points, job.skips);
            }
        }
    }
}

// Prepare only the head of the existing bounded FIFO. The estimator cannot pop
// it until prepared_front is committed under the same lock. The next frame's
// pixels can be processed while the estimator updates this frame's state.
