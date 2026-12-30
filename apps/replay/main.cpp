// SPDX-License-Identifier: GPL-3.0-or-later
#include "xingji/replay/profile.hpp"
#include "xingji/replay/recording.hpp"
#include "xingji/replay/audit.hpp"
#include "xingji/pipeline/fusion_engine.hpp"
#include "xingji/diagnostics/filter_trace.hpp"
#include "xingji/filter/filter_state.hpp"
#include "xingji/filter/filter_math.hpp"
#include "xingji/tracking/optical_flow_tracker.hpp"
#include "xingji/model/inertial_state.hpp"
#include "xingji/diagnostics/frame_performance.hpp"
#include "xingji/math/rotation_math.hpp"
#include "xingji/camera/pinhole_camera.hpp"
#include "xingji/replay/local_map_matcher.hpp"
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/video/tracking.hpp>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <sstream>

namespace fs = std::filesystem;
namespace xingji::replay {
static StereoRig map_rig(const xingji::fusion::FilterState& s) {
    StereoRig rig;
    for (size_t i = 0; i < 2; ++i) {
        const auto& cam = s._cam_intrinsics_cameras.at(i);
        if (!dynamic_cast<xingji::sensing::PinholeCamera*>(cam.get()))
            throw std::runtime_error("Map relocalization requires radtan cameras");
        rig.K[i] = cam->get_K();
        rig.D[i] = cam->get_D();
    }
    const auto &a = s._calib_IMUtoCAM.at(0), &b = s._calib_IMUtoCAM.at(1);
    const Eigen::Matrix3d R = b->Rot() * a->Rot().transpose();
    cv::eigen2cv(a->Rot(), rig.R_ci);
    cv::eigen2cv(a->pos(), rig.t_ci);
    cv::eigen2cv(R, rig.R_rl);
    cv::eigen2cv(Eigen::Vector3d(b->pos() - R * a->pos()), rig.t_rl);
    return rig;
}

} // namespace xingji::replay

int main(int argc, char** argv) try {
    constexpr auto usage =
        "Xingji VIO | ordered stereo replay\n"
        "Usage: xingji_replay CONFIG DATASET PROFILE OUTPUT [--rotate180] [--right-blackout] "
        "[--initial-state FILE | --start-frame INDEX] [--map-relocalization]\n"
        "Profiles: A-D, E1G, E1-E15, E18-E27";
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        std::cout << usage << '\n';
        return 0;
    }
    if (argc < 5)
        throw std::invalid_argument(usage);
    bool rotate = false, blackout = false, map_enabled = false;
    std::optional<size_t> start_frame;
    fs::path initial_state;
    for (int i = 5; i < argc; ++i) {
        const std::string option(argv[i]);
        if (option == "--rotate180")
            rotate = true;
        else if (option == "--right-blackout")
            blackout = true;
        else if (option == "--map-relocalization")
            map_enabled = true;
        else if (option == "--start-frame" && i + 1 < argc && !start_frame) {
            const std::string value(argv[++i]);
            const auto end = value.data() + value.size();
            const auto parsed = std::from_chars(value.data(), end, start_frame.emplace());
            if (parsed.ec != std::errc{} || parsed.ptr != end)
                throw std::runtime_error("Invalid --start-frame");
        } else if (option == "--initial-state" && i + 1 < argc)
            initial_state = argv[++i];
        else
            throw std::runtime_error("Unknown option: " + option);
    }
    const auto profile = xingji::replay::Profile::parse(argv[3]);
    const fs::path root(argv[2]), out(argv[4]);
    auto yaml = std::make_shared<xingji::sensing::ConfigReader>(argv[1]);
    xingji::sensing::Logger::set_level("WARNING");
    xingji::fusion::PipelineConfig op;
    op.print_and_load(yaml);
    const auto& s = op.state_options;
    if (!yaml->successful() || !op.use_klt || !op.use_stereo || s.num_cameras != 2 || op.use_mask ||
        op.downsample_cameras || s.do_calib_camera_pose || s.do_calib_camera_intrinsics ||
        s.do_calib_camera_timeoffset)
        throw std::runtime_error("Expected fixed-calibration, full-size unmasked stereo KLT");
    profile.configure(op);
    // seed_inertial_state bypasses the initializer's switch to the steady-state tracking budget.
    if (!initial_state.empty())
        op.init_options.init_max_features = op.num_pts;
    cv::setRNGSeed(1);
    xingji::fusion::FusionEngine sys(op);
    xingji::replay::MatchAudit audit(sys.get_state());
    const auto imu = xingji::replay::read_imu(root / "imu0.csv");
    const auto l = xingji::replay::stamps(root / "cam0"), r = xingji::replay::stamps(root / "cam1");
    if (l.size() != r.size())
        throw std::runtime_error("Unequal camera counts");
    if (start_frame && (*start_frame >= l.size() || !initial_state.empty()))
        throw std::runtime_error("--start-frame requires an in-range stereo index and no --initial-state");
    fs::create_directories(out);
    if (!op.startup_bias_guard && fs::exists(out / "startup.csv"))
        throw std::runtime_error("Use a fresh output directory to avoid stale startup results");
    std::ofstream bias;
    if (op.startup_bias_regularization) {
        bias.open(out / "bias.csv");
        bias << "update_ns,dynamic,inliers,applied,prior_sigma_dir_mps2,proposed_step_mps2,used_step_mps2\n"
             << std::setprecision(17);
    } else if (fs::exists(out / "bias.csv")) {
        throw std::runtime_error("Use a fresh output directory to avoid stale bias results");
    }
    std::ofstream travel, travel_tum;
    if (op.stereo_travel_pose) {
        travel.open(out / "travel.csv");
        travel_tum.open(out / "travel.tum");
        if (!travel || !travel_tum)
            throw std::runtime_error("Cannot open travel outputs");
        travel << "frame,cam_s,pose_stamp_ns,x,y,z,qx,qy,qz,qw,source,inliers,yaw_rad,ms";
        if (op.stereo_travel_robust)
            travel << ",flow_tracks,flow_inliers,flow_cells,transverse_mps,bgx,bgy,bgz,updating_bias";
        if (op.stereo_turn_recovery)
            travel << ",turn_quota,turn_inliers,turn_confirmed,shift_x,shift_y,shift_z,turn_yaw";
        if (op.stereo_adaptive_motion)
            travel << ",speed_adjustment_mps,propagated_speed_mps,recovery_kind";
        travel << '\n' << std::setprecision(17);
        travel_tum << std::setprecision(17);
    } else if (fs::exists(out / "travel.csv") || fs::exists(out / "travel.tum")) {
        throw std::runtime_error("Use a fresh output directory to avoid stale travel poses");
    }
    std::ofstream local, local_tum;
    if (op.stereo_local_pose) {
        local.open(out / "local.csv");
        local_tum.open(out / "local.tum");
        if (!local || !local_tum)
            throw std::runtime_error("Cannot open local pose output");
        local << "frame,cam_s,pose_stamp_ns,x,y,z,qx,qy,qz,qw,age,n,used,ms\n" << std::setprecision(17);
        local_tum << std::setprecision(17);
    } else if (fs::exists(out / "local.csv") || fs::exists(out / "local.tum")) {
        throw std::runtime_error("Use a fresh output directory to avoid stale local poses");
    }
    std::optional<xingji::replay::LocalMapMatcher> map;
    std::ofstream map_csv, map_tum;
    if (map_enabled) {
        map.emplace(xingji::replay::map_rig(*audit.state));
        map_csv.open(out / "map.csv");
        map_tum.open(out / "map.tum");
        if (!map_csv || !map_tum)
            throw std::runtime_error("Cannot open map output");
        map_csv
            << "update_ns,right_ns,pose_stamp_ns,odom_x,odom_y,odom_z,map_x,map_y,map_z,offset_x,offset_y,offset_z,step_m,reason,accepted_anchors,min_inliers,elapsed_ms\n"
            << std::setprecision(17);
        map_tum << std::setprecision(17);
    } else if (fs::exists(out / "map.csv") || fs::exists(out / "map.tum")) {
        throw std::runtime_error("Use a fresh output directory to avoid stale map results");
    }
    std::ofstream frames(out / "frames.csv"), init(out / "init.txt"), drift(out / "drift.csv");
    std::ofstream pre(out / "pre_update.txt");
    xingji::fusion::FilterTrace::header(drift);
    drift << std::setprecision(17);
    audit.matches.open(out / "matches.csv");
    audit.matches << "update_ns,epi_px,fb_px,keep,reproj_px\n" << std::setprecision(17);
    frames
        << "update_ns,right_ns,imu_count,observed,over2,undefined,tri_ok,tri_fail,sse,obs,inliers,x,y,z,tracked_rejected,attempted,recovered,recovery_ms,slam_used,added,route,blackout,msckf_candidates,msckf_limit,select_ms,msckf_ms,camera_ms,klt_ms,raw_weight";
    if (op.stereo_slow_recovery)
        frames << ",slow_frames,slow_speed_mps,slow_difference_mps,slow_sigma_mps";
    frames << '\n' << std::setprecision(17);
    size_t j = 0, measured = 0, begin = start_frame.value_or(0);
    if (!initial_state.empty()) {
        std::ifstream input(initial_state);
        size_t index;
        Eigen::Matrix<double, 17, 1> seed;
        input >> index;
        for (int i = 0; i < seed.size(); ++i)
            input >> seed(i);
        if (!input || index >= l.size() || !seed.allFinite() ||
            std::abs(seed.segment<4>(1).norm() - 1) > 1e-5 || std::abs(l[index] * 1e-9 - seed(0)) > 1e-6)
            throw std::runtime_error("Invalid initial IMU state");
        seed(0) = l[index] * 1e-9;
        sys.seed_inertial_state(seed); // IMU estimate only, not historical landmarks or ground truth.
        begin = index + 1;
    }
    for (size_t k = begin; k < l.size(); ++k) {
        if (std::abs(l[k] - r[k]) > 1000000)
            throw std::runtime_error("Stereo skew > 1 ms");
        xingji::sensing::ImageBatch d;
        d.timestamp = l[k] * 1e-9;
        const double end = d.timestamp + op.calib_camimu_dt;
        if (end < imu.front().timestamp || end > imu.back().timestamp)
            continue;
        while (j < imu.size() && (!j || imu[j - 1].timestamp < end))
            sys.ingest_imu(imu[j++]);
        d.sensor_ids = {0, 1};
        for (int id : d.sensor_ids) {
            const auto path =
                root / ("cam" + std::to_string(id)) / (std::to_string(id ? r[k] : l[k]) + ".bmp");
            auto img = cv::imread(path, cv::IMREAD_GRAYSCALE);
            const auto& cam = op.camera_intrinsics.at(id);
            if (img.empty() || img.size() != cv::Size(cam->w(), cam->h()))
                throw std::runtime_error(path.string());
            if (rotate)
                cv::rotate(img, img, cv::ROTATE_180);
            d.images.push_back(img);
            d.masks.push_back(cv::Mat::zeros(img.size(), CV_8UC1));
        }
        // Five missing right images per 100 measured frames. Never alter initialization or files on disk.
        const bool drop_right = blackout && audit.mode && measured % 100 >= 50 && measured % 100 < 55;
        if (drop_right)
            d.images[1].setTo(0);
        audit.begin_frame(l[k]);
        xingji::sensing::FramePerformance perf{};
        xingji::sensing::FramePerformance::current() = &perf;
        xingji::fusion::FilterTrace trace;
        const auto& st = audit.state;
        auto snapshot = [&](std::ostream& stream) {
            stream << std::setprecision(17) << k << ' ' << l[k] << ' ' << j << ' ' << st->_timestamp << ' '
                   << rotate << '\n'
                   << st->_imu->value() << '\n';
            for (const auto& clone : st->_clones_IMU)
                stream << clone.first << ' ' << clone.second->value().transpose() << '\n';
            stream << xingji::fusion::FilterMath::full_covariance(st) << std::endl;
        };
        if (!audit.mode)
            trace.before_first_update = [&] { snapshot(pre); };
        const auto& reg = sys.startup_regularization_report();
        const bool already_checked = reg.checked;
        xingji::fusion::FilterTrace::Scope scope(&trace);
        xingji::sensing::PreparedStereoFrame prepared;
        const auto camera_start = xingji::sensing::FramePerformance::Clock::now();
        sys.prepare_stereo(d, prepared);
        sys.process_images(d, &prepared);
        const double camera_ms = xingji::sensing::FramePerformance::ms(
            camera_start, xingji::sensing::FramePerformance::Clock::now());
        xingji::sensing::FramePerformance::current() = nullptr;
        if (!already_checked && op.startup_bias_regularization && reg.checked != (trace.ms_used > 0))
            throw std::runtime_error("Unexpected first MSCKF bias check timing");
        if (!already_checked && reg.checked) {
            if (!op.startup_bias_regularization || reg.inliers != static_cast<size_t>(trace.ms_used))
                throw std::runtime_error("Unexpected first MSCKF support");
            bias << l[k] << ',' << reg.dynamic << ',' << reg.inliers << ',' << reg.applied << ','
                 << reg.sigma_dir << ',' << reg.proposed << ',' << reg.used << '\n';
        }
        const auto& guard = sys.startup_bias_report();
        if (guard.checked != (op.startup_bias_guard && audit.mode != 0))
            throw std::runtime_error("Unexpected startup bias check timing");
        if (guard.checked && measured == 0) {
            std::ofstream startup(out / "startup.csv");
            startup
                << "update_ns,dynamic,applied,before_mps2,sigma_dir_mps2,after_mps2,proposed_dp_m,proposed_dv_mps,proposed_dtheta_rad\n"
                << std::setprecision(17) << l[k] << ',' << guard.dynamic << ',' << guard.applied << ','
                << guard.before << ',' << guard.sigma_dir << ',' << guard.after << ',' << guard.dp << ','
                << guard.dv << ',' << guard.dtheta << '\n';
            if (!startup.flush())
                throw std::runtime_error("Startup report failed");
        }
        if (!st->_imu->value().allFinite())
            throw std::runtime_error("Nonfinite state");
        if (!audit.mode) {
            if (sys.initialized()) {
                snapshot(init);
                audit.mode = profile.mode();
            }
            continue;
        }
        if (perf.stereo_filter_active != op.stereo_epipolar_filter ||
            perf.stereo_new_checked != audit.checked || perf.stereo_new_rejected != audit.rejected)
            throw std::runtime_error("Stereo gate disagrees with reference");
        const auto p = st->_imu->pos();
        trace.capture(xingji::fusion::FilterTrace::End, st);
        const auto pose_ns = sys.pose_valid() && st->_timestamp == d.timestamp ? std::llround(end * 1e9) : -1;
        trace.write(drift, k, d.timestamp, pose_ns);
        if (op.stereo_travel_pose && pose_ns >= 0) {
            const auto& u = sys.travel_pose();
            const auto q = sys.travel_quaternion();
            if (u.stamp != d.timestamp || !cv::checkRange(u.position) || !q.allFinite())
                throw std::runtime_error("Invalid travel estimate");
            travel << k << ',' << u.stamp << ',' << pose_ns;
            travel_tum << pose_ns / 1000000000 << '.' << std::setfill('0') << std::setw(9)
                       << pose_ns % 1000000000;
            for (double x : u.position.val) {
                travel << ',' << x;
                travel_tum << ' ' << x;
            }
            for (int i = 0; i < 4; ++i) {
                travel << ',' << q[i];
                travel_tum << ' ' << q[i];
            }
            travel << ',' << u.source << ',' << u.inliers << ',' << u.yaw << ',' << u.elapsed_ms;
            if (op.stereo_travel_robust) {
                travel << ',' << u.flow_tracks << ',' << u.flow_inliers << ',' << u.flow_cells << ','
                       << u.transverse_mps;
                for (double x : u.heading_bias.val)
                    travel << ',' << x;
                travel << ',' << u.updating_bias;
            }
            if (op.stereo_turn_recovery) {
                travel << ',' << prepared.turn_quota << ',' << u.turn_inliers << ',' << u.turn_confirmed;
                for (double x : u.turn_shift.val)
                    travel << ',' << x;
                travel << ',' << u.turn_yaw;
            }
            if (op.stereo_adaptive_motion)
                travel << ',' << u.speed_adjustment << ',' << sys.prior_speed() << ',' << sys.recovery_kind();
            travel << '\n';
            travel_tum << '\n';
        }
        if (op.stereo_local_pose && pose_ns >= 0) {
            const auto& u = sys.local_pose();
            if (u.stamp != d.timestamp || !cv::checkRange(u.position))
                throw std::runtime_error("Missing or stale local pose");
            local << k << ',' << u.stamp << ',' << pose_ns;
            local_tum << pose_ns / 1000000000 << '.' << std::setfill('0') << std::setw(9)
                      << pose_ns % 1000000000;
            for (double value : u.position.val) {
                local << ',' << value;
                local_tum << ' ' << value;
            }
            for (double value : trace.q) {
                local << ',' << value;
                local_tum << ' ' << value;
            }
            local << ',' << u.anchor_age << ',' << u.inliers << ',' << u.matched << ',' << u.elapsed_ms
                  << '\n';
            local_tum << '\n';
        }
        frames << l[k] << ',' << r[k] << ',' << j << ',' << perf.stereo_observed_pairs << ','
               << perf.stereo_epipolar_over2px << ',' << perf.stereo_epipolar_undefined << ','
               << trace.triangulated << ',' << perf.msckf_triangulation_reject << ',' << trace.reproj_sum_sq
               << ',' << trace.reproj_observations << ',' << perf.msckf_inliers << ',' << p.x() << ','
               << p.y() << ',' << p.z() << ',' << perf.stereo_tracked_rejected << ','
               << perf.stereo_recovery_attempted << ',' << perf.stereo_recovered << ','
               << perf.stereo_recovery_ms << ',' << trace.slam_used << ',' << trace.new_used << ','
               << trace.route << ',' << drop_right << ',' << perf.msckf_candidates << ','
               << s.max_msckf_in_update << ',' << perf.feature_select_ms << ',' << perf.msckf_total_ms << ','
               << camera_ms << ',' << perf.klt_wall_ms << ',' << prepared.raw_weight;
        if (op.stereo_slow_recovery)
            frames << ',' << trace.slow_frames << ',' << trace.slow_speed << ',' << trace.slow_difference
                   << ',' << trace.slow_sigma;
        frames << '\n';
        if (map && pose_ns >= 0) {
            const auto start = cv::getTickCount();
            xingji::replay::MapPose pose{d.timestamp};
            cv::eigen2cv(Eigen::Matrix3d(st->_imu->Rot().transpose()), pose.R_wi);
            cv::eigen2cv(p, pose.p);
            const auto result =
                map->update(pose, trace.imu_w, st->_imu->vel().norm(), std::string(trace.route) == "零速分支",
                            !drop_right && perf.stereo_observed_pairs >= 6, d.images[0], d.images[1]);
            const double elapsed = 1000.0 * (cv::getTickCount() - start) / cv::getTickFrequency();
            const auto position = pose.p + result.offset;
            map_csv << l[k] << ',' << r[k] << ',' << pose_ns;
            for (auto vec : {pose.p, position, result.offset})
                for (double x : vec.val)
                    map_csv << ',' << x;
            map_csv << ',' << result.step << ',' << result.reason << ',' << result.accepted << ','
                    << result.min_inliers << ',' << elapsed << '\n';
            map_tum << pose_ns / 1000000000 << '.' << std::setfill('0') << std::setw(9)
                    << pose_ns % 1000000000;
            for (double x : position.val)
                map_tum << ' ' << x;
            for (double x : trace.q)
                map_tum << ' ' << x;
            map_tum << '\n';
        }
        ++measured;
    }
    if (op.stereo_travel_pose && (!travel.flush() || !travel_tum.flush()))
        throw std::runtime_error("Travel pose output failed");
    if (op.stereo_local_pose && (!local.flush() || !local_tum.flush()))
        throw std::runtime_error("Local pose output failed");
    if (map && (!map_csv.flush() || !map_tum.flush()))
        throw std::runtime_error("Map output failed");
    if (!pre.flush() || pre.tellp() <= 0 || (op.startup_bias_regularization && !bias.flush()))
        throw std::runtime_error("Missing startup snapshot or bias report");
    if (!measured || !frames.flush() || !init.flush() || !drift.flush() || !audit.matches.flush())
        throw std::runtime_error("No valid output");
    std::cout << measured << " measured frames, " << j << " IMU samples\n";
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
