#pragma once

#include <chrono>
#include <cstdint>
#include <ostream>
#include <vector>
#ifdef __linux__
#include <sched.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace xingji::sensing {
// A row belongs to one estimator invocation. OpenCV workers receive its pointer
// explicitly and write different scalar members before the parallel join.
struct FramePerformance {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    Time enqueued{}, covered{};
    struct Span {
        const char* name;
        Time begin, end;
    };
    std::vector<Span> spans; // estimator thread only, written in batches
    static long tid() {
#ifdef __linux__
        return syscall(SYS_gettid);
#else
        return -1;
#endif
    }
    static int cpu() {
#ifdef __linux__
        return sched_getcpu();
#else
        return -1;
#endif
    }
    double timestamp = 0;
    std::int64_t pose_stamp_ns = -1;
    const char *phase = "init", *event = "frame";
#define XINGJI_FRAME_METRICS(X)                                                                              \
    X(queue_wait_ms)                                                                                         \
    X(imu_wait_ms) X(ready_wait_ms) X(queue_span_ms) X(queue_size) X(left_callback_mono_s) X(                \
        right_callback_mono_s) X(pair_callback_mono_s) X(stereo_sync_wait_ms) X(stereo_arrival_skew_ms)      \
        X(convert_ms) X(copy_ms) X(preprocess_ms) X(pyramid_ms) X(replenish_ms) X(stereo_match_ms) X(        \
            left_klt_ms) X(right_klt_ms) X(klt_wall_ms) X(track_merge_ms) X(imu_propagation_ms)              \
            X(feature_select_ms) X(msckf_total_ms) X(msckf_jacobian_ms) X(msckf_projection_ms) X(            \
                msckf_gate_ms) X(msckf_compress_ms) X(msckf_update_ms) X(slam_update_ms) X(delayed_init_ms)  \
                X(marginalization_ms) X(dequeue_mono_s) X(frame_total_ms) X(imu_queue_size) X(               \
                    imu_callback_ms) X(imu_interarrival_ms) X(imu_callbacks) X(imu_oldest_age_ms)            \
                    X(imu_queue_span_ms) X(imu_batch_samples) X(imu_propagation_samples) X(rx_tid) X(rx_cpu) \
                        X(est_tid) X(est_cpu) X(left_tid) X(left_cpu) X(right_tid) X(right_cpu)              \
                            X(klt_threads) X(opencv_threads) X(left_flow_ms) X(right_flow_ms) X(             \
                                left_geometry_ms) X(right_geometry_ms) X(left_rotation_verified)             \
                                X(right_rotation_verified) X(stereo_klt_wall_ms) X(previous_features) X(     \
                                    detected_features) X(newly_added_features) X(tracked_features)           \
                                    X(lost_features) X(active_features) X(stereo_observed_pairs) X(          \
                                        stereo_epipolar_over2px) X(stereo_epipolar_undefined)                \
                                        X(stereo_epipolar_max_px) X(msckf_short_input) X(                    \
                                            msckf_short_after_clone_cleanup) X(msckf_triangulation_reject)   \
                                            X(msckf_refinement_reject) X(msckf_short)                        \
                                                X(msckf_geometry_reject) X(msckf_gate_reject) X(publish_ms)  \
                                                    X(log_ms) X(frame_compute_ms) X(tracked_left)            \
                                                        X(tracked_right) X(msckf_candidates)                 \
                                                            X(msckf_inliers) X(stereo_filter_active)         \
                                                                X(stereo_new_checked) X(stereo_new_rejected) \
                                                                    X(stereo_tracked_rejected)               \
                                                                        X(stereo_recovery_attempted)         \
                                                                            X(stereo_recovered)              \
                                                                                X(stereo_recovery_ms)
#define XINGJI_FIELD(n) double n = 0;
    XINGJI_FRAME_METRICS(XINGJI_FIELD)
#undef XINGJI_FIELD
    static void header(std::ostream& out) {
        out << "timestamp,phase,event,pose_stamp_ns";
#define XINGJI_NAME(n) out << "," #n;
        XINGJI_FRAME_METRICS(XINGJI_NAME)
#undef XINGJI_NAME
        out << '\n';
    }
    void write(std::ostream& out) const {
        out << timestamp << ',' << phase << ',' << event << ',' << pose_stamp_ns;
#define XINGJI_VALUE(n) out << ',' << n;
        XINGJI_FRAME_METRICS(XINGJI_VALUE)
#undef XINGJI_VALUE
        out << '\n';
    }
#undef XINGJI_FRAME_METRICS
    static double ms(Time from, Time to) {
        return std::chrono::duration<double, std::milli>(to - from).count();
    }
    static FramePerformance*& current() {
        static thread_local FramePerformance* p = nullptr;
        return p;
    }
};

class FrameTimer {
public:
    FrameTimer(FramePerformance* p, double FramePerformance::*field, const char* stage = nullptr)
        : row(p), name(stage), value(p ? &(p->*field) : nullptr) {
        if (value)
            start = FramePerformance::Clock::now();
    }
    void stop() {
        if (!value)
            return;
        const auto end = FramePerformance::Clock::now();
        *value += FramePerformance::ms(start, end);
        if (name)
            row->spans.push_back({name, start, end});
        value = nullptr;
    }
    ~FrameTimer() { stop(); }

private:
    FramePerformance* row;
    const char* name;
    double* value;
    FramePerformance::Time start;
};
} // namespace xingji::sensing
