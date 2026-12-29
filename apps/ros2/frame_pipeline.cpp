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

void RosBridge::prepare_loop() {
    for (;;) {
        xingji::sensing::ImageBatch cam;
        {
            std::unique_lock<std::mutex> lock(camera_queue_mtx);
            prepare_ready.wait(lock, [&] {
                return ordered_stop || (newest_imu >= 0 && !camera_queue.empty() && !prepared_front);
            });
            if (ordered_stop)
                return;
            cam = camera_queue.front(); // owning cv::Mat headers, not a new image copy
        }
        Perf timing;
        auto prepared = std::make_unique<xingji::sensing::PreparedStereoFrame>();
        // Build pyramids ahead; detect FAST only in cells requested by the tracker.
        try {
            Perf::current() = profile_enabled ? &timing : nullptr;
            _app->prepare_stereo(cam, *prepared);
            Perf::current() = nullptr;
        } catch (const std::exception& e) {
            Perf::current() = nullptr;
            std::lock_guard<std::mutex> lock(camera_queue_mtx);
            ordered_fault(e.what());
            return;
        }
        std::lock_guard<std::mutex> lock(camera_queue_mtx);
        if (ordered_stop)
            return;
        prepared_timing = std::move(timing);
        prepared_front = std::move(prepared);
        ready.notify_one();
    }
}

void RosBridge::ordered_loop() {
    using Clock = std::chrono::steady_clock;
    using Milliseconds = std::chrono::duration<double, std::milli>;
    double fed_until = -1;
    double previous_end = -1;
    double max_est_ms = 0, max_viz_ms = 0, max_backlog_ms = 0;
    while (true) {
        mark_worker_phase(WorkerPhase::Waiting);
        xingji::sensing::ImageBatch cam;
        std::vector<xingji::sensing::InertialSample> batch;
        Perf row;
        std::unique_ptr<xingji::sensing::PreparedStereoFrame> prepared;
        Perf::Time dequeued;
        size_t pending_pairs = 0;
        {
            std::unique_lock<std::mutex> lock(camera_queue_mtx);
            ready.wait(lock, [&] {
                return ordered_stop || (!camera_queue.empty() && (!pipeline_preparation || prepared_front) &&
                                        newest_imu >= camera_queue.front().timestamp + coverage_offset);
            });
            if (ordered_stop)
                return;
            const double backlog = newest_cam - camera_queue.front().timestamp;
            max_backlog_ms = std::max(max_backlog_ms, 1000 * backlog);
            const auto queue_depth = camera_queue.size();
            pending_pairs = queue_depth - 1;
            // Measurement-time span can grow during burst delivery even when the oldest
            // frame has spent little wall time in the queue. Consume every admitted
            // stereo pair in FIFO order; the bounded admission fault exposes overload.
            if (profile_enabled) {
                row = pending_profile.front();
                pending_profile.pop_front();
                row.phase = ordered_pose_started ? "track" : "init";
                row.queue_size = queue_depth;
                row.queue_span_ms = backlog * 1000;
                dequeued = Clock::now();
                row.dequeue_mono_s = std::chrono::duration<double>(dequeued.time_since_epoch()).count();
                row.est_tid = Perf::tid();
                row.est_cpu = Perf::cpu();
                row.opencv_threads = cv::getNumThreads();
                row.imu_queue_size = imu_queue.size();
                if (!imu_queue.empty()) {
                    row.imu_oldest_age_ms = Perf::ms(imu_arrivals.front(), dequeued);
                    row.imu_queue_span_ms = 1000 * (newest_imu - imu_queue.front().timestamp);
                }
                row.imu_callbacks = imu_callbacks;
                row.imu_interarrival_ms = max_imu_interarrival_ms;
                row.imu_callback_ms = max_imu_callback_ms;
                imu_callbacks = 0;
                max_imu_interarrival_ms = max_imu_callback_ms = 0;
                row.queue_wait_ms = Perf::ms(row.enqueued, dequeued);
                row.imu_wait_ms = Perf::ms(row.enqueued, row.covered);
                row.ready_wait_ms = row.queue_wait_ms - row.imu_wait_ms;
            }
            cam = std::move(camera_queue.front());
            camera_queue.pop_front();
            if (pipeline_preparation) {
                prepared = std::move(prepared_front);
                if (profile_enabled) {
                    row.preprocess_ms = prepared_timing.preprocess_ms;
                    row.pyramid_ms = prepared_timing.pyramid_ms;
                    row.spans = std::move(prepared_timing.spans);
                }
                prepare_ready.notify_one();
            }
            const double end = cam.timestamp + coverage_offset;
            if (end <= previous_end)
                return ordered_fault("non-increasing calibrated camera to IMU time boundary");
            previous_end = end;
            if (fed_until < 0 && (imu_queue.empty() || imu_queue.front().timestamp > end))
                continue;
            while (fed_until < end && !imu_queue.empty()) {
                batch.push_back(imu_queue.front());
                fed_until = batch.back().timestamp;
                imu_queue.pop_front();
                if (profile_enabled)
                    imu_arrivals.pop_front();
            }
        }
        FrameConsole console;
        row.imu_batch_samples = batch.size();
        Perf::current() = profile_enabled ? &row : nullptr;
        const auto begin = Clock::now();
        mark_worker_phase(WorkerPhase::FeedingImu);
        for (const auto& imu : batch)
            _app->ingest_imu(imu);
        imu_fed += batch.size();
        mark_worker_phase(WorkerPhase::Estimating);
        auto drift = drift_enabled ? std::make_unique<FilterTrace>() : nullptr;
        if (drift) {
            FilterTrace::Scope scope(drift.get());
            _app->process_images(cam, prepared.get(), pending_pairs);
        } else {
            _app->process_images(cam, prepared.get(), pending_pairs);
        }
        if (_app->get_state()->_options.do_calib_camera_timeoffset) {
            // Only this worker reads EKF state. Hand the post-update time shift to
            // ingress under the FIFO lock before it is used for the next exposure.
            const double next_offset = _app->get_state()->_calib_dt_CAMtoIMU->value()(0);
            std::lock_guard<std::mutex> lock(camera_queue_mtx);
            if (!std::isfinite(next_offset)) {
                Perf::current() = nullptr;
                return ordered_fault("invalid calibrated camera to IMU time boundary");
            }
            if (profile_enabled && next_offset != coverage_offset) {
                for (auto& pending : pending_profile) {
                    if (pending.timestamp + next_offset > newest_imu)
                        pending.covered = Perf::Time{};
                    else if (pending.covered == Perf::Time{})
                        pending.covered = Perf::Clock::now();
                }
            }
            coverage_offset = next_offset;
        }
        ++frames_done;
        if (!rclcpp::ok() || ordered_stop.load(std::memory_order_relaxed)) {
            Perf::current() = nullptr;
            return;
        }
        const auto after_est = Clock::now();
        mark_worker_phase(WorkerPhase::Publishing);
        // A successful ZUPT also advances the real state and its covariance. Once
        // ready, publish only states actually propagated to this camera stamp.
        ordered_pose_started =
            ordered_pose_started || _app->initialized() || _app->stationary_update_accepted();
        ordered_pose_current =
            ordered_pose_started && _app->pose_valid() && _app->get_state()->_timestamp == cam.timestamp;
        if (!_app->pose_valid()) {
            std::lock_guard<std::mutex> lock(pose_mutex);
            if (pending_pose)
                ++pose_replaced;
            pending_pose.reset();
        }
        ordered_state_imu_time = previous_end;
        visualize();
        if (preview_requested.load(std::memory_order_relaxed)) {
            std::unique_lock<std::mutex> lock(preview_mutex, std::try_to_lock);
            if (lock && preview_requested.exchange(false)) {
                preview_frame = std::make_unique<TrackPreview>(
                    _app->snapshot_track_preview(std::llround(cam.timestamp * 1e9)));
                preview_ready.notify_one();
            }
        }
        // Ordered pose, odometry and TF share the completed exposure snapshot.
        const auto finished = Clock::now();
        mark_worker_phase(WorkerPhase::Diagnostics);
        Perf::current() = nullptr;
        max_est_ms = std::max(max_est_ms, Milliseconds(after_est - begin).count());
        max_viz_ms = std::max(max_viz_ms, Milliseconds(Clock::now() - after_est).count());
        if (profile_enabled) {
            row.frame_total_ms = Perf::ms(row.enqueued, finished);
            row.frame_compute_ms = Perf::ms(dequeued, finished) - row.publish_ms - row.log_ms;
        }
        if (profile_enabled || !console.text.empty() || frames_done % 120 == 0) {
            {
                std::lock_guard<std::mutex> lock(diagnostics_mtx);
                if (diagnostics_queue.size() < 512)
                    diagnostics_queue.push_back({std::move(row), frames_done, live_path.size(),
                                                 overload_skips, max_est_ms, max_viz_ms, max_backlog_ms,
                                                 std::move(console.text), std::move(drift),
                                                 ordered_pose_values});
                else
                    ++diagnostics_dropped;
            }
            diagnostics_ready.notify_one();
        }
        if (frames_done % 120 == 0) {
            max_est_ms = max_viz_ms = max_backlog_ms = 0;
        }
    }
}
