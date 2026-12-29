#include "core/VioManager.h"
#include "core/DriftTrace.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "track/TrackKLT.h"
#include "types/IMU.h"
#include "utils/FramePerformance.h"
#include "utils/quat_ops.h"
#include "cam/CamRadtan.h"
#include "MapRelocalizer.h"
#include "StereoExperiment.h"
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
namespace stereo_ab {
// One ordered estimator per process. Switch frontend groups after the first public update.
static char mode = 0;
static std::shared_ptr<ov_msckf::State> state;
static std::ofstream matches;
static int64_t frame;
static size_t checked = 0, rejected = 0;

static StereoRig map_rig(const ov_msckf::State &s) {
  StereoRig rig;
  for (size_t i = 0; i < 2; ++i) {
    const auto &cam = s._cam_intrinsics_cameras.at(i);
    if (!dynamic_cast<ov_core::CamRadtan *>(cam.get())) throw std::runtime_error("Map relocalization requires radtan cameras");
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

static double distance_px(const Eigen::Matrix3d &E, const cv::Matx33d &K, cv::Point2f x, cv::Point2f y) {
  const Eigen::Vector3d line = E * Eigen::Vector3d(x.x, x.y, 1);
  const double den = std::hypot(line.x() / K(0, 0), line.y() / K(1, 1));
  if (!(den > 1e-12) || !std::isfinite(den)) return NAN;
  return std::abs(line.dot(Eigen::Vector3d(y.x, y.y, 1))) / den;
}

void filter(const std::vector<cv::Mat> &left, const std::vector<cv::Mat> &right,
            const std::vector<cv::Point2f> &p, const std::vector<cv::Point2f> &q,
            std::vector<uchar> &mask, cv::Size win, int levels, cv::TermCriteria criteria) {
  if (!mode) return;
  auto &c0 = *state->_cam_intrinsics_cameras.at(0), &c1 = *state->_cam_intrinsics_cameras.at(1);
  const auto &a = state->_calib_IMUtoCAM.at(0), &b = state->_calib_IMUtoCAM.at(1);
  const Eigen::Matrix3d R = b->Rot() * a->Rot().transpose();
  const Eigen::Vector3d t = b->pos() - R * a->pos();
  const Eigen::Matrix3d E = ov_core::skew_x(t) * R;
  const auto &K = c1.get_K();
  std::vector<size_t> candidates, reverse;
  std::vector<cv::Point2f> seeds, back;
  std::vector<double> epi(p.size(), NAN), fb(p.size(), NAN), reproj(p.size(), NAN);
  auto inside = [](const cv::Point2f &v, const cv::Mat &img) {
    // Match the original integer bounds check, including subpixel border points.
    return std::isfinite(v.x) && std::isfinite(v.y) && int(v.x) >= 0 && int(v.y) >= 0 &&
           int(v.x) < img.cols && int(v.y) < img.rows;
  };
  Eigen::Matrix<double, 3, 4> P;
  P << R, t;
  for (size_t i = 0; i < p.size(); ++i) {
    if (mask[i] != 1 || !inside(p[i], left.front()) || !inside(q[i], right.front())) continue;
    candidates.push_back(i);
    const auto x = c0.undistort_cv(p[i]), y = c1.undistort_cv(q[i]);
    epi[i] = distance_px(E, K, x, y);
    if (mode == 'D' || mode == 'E') {
      // Leave LK untouched: the production detector performs D's actual filtering.
      ++checked;
      rejected += !(epi[i] <= 2.0);
    } else if (mode != 'A' && !(epi[i] <= 2.0)) mask[i] = 0;
    if (mode == 'C' && mask[i]) {
      reverse.push_back(i);
      seeds.push_back(q[i]);
    }
    // Two-view DLT is diagnostic only. Never reject a proposal using its measured outcome.
    if (!std::isfinite(epi[i])) continue;
    Eigen::Matrix4d M;
    M.topRows<2>() << -1, 0, x.x, 0, 0, -1, x.y, 0;
    M.row(2) = y.x * P.row(2) - P.row(0);
    M.row(3) = y.y * P.row(2) - P.row(1);
    const Eigen::Vector4d h = M.jacobiSvd(Eigen::ComputeFullV).matrixV().col(3);
    if (std::abs(h.w()) < 1e-12) continue;
    const Eigen::Vector3d X = h.hnormalized(), Y = R * X + t;
    if (!(X.z() > 0 && Y.z() > 0)) continue;
    auto project = [](ov_core::CamBase &cam, Eigen::Vector3d v) {
      return cam.distort_cv(cv::Point2f(v.x() / v.z(), v.y() / v.z()));
    };
    const auto dl = project(c0, X) - p[i], dr = project(c1, Y) - q[i];
    reproj[i] = std::sqrt((dl.dot(dl) + dr.dot(dr)) / 2.0);
  }
  if (!reverse.empty()) {
    std::vector<uchar> ok;
    cv::calcOpticalFlowPyrLK(right, left, seeds, back, ok, cv::noArray(), win, levels, criteria);
    for (size_t j = 0; j < reverse.size(); ++j) {
      const size_t i = reverse[j];
      if (ok[j] && inside(back[j], left.front())) fb[i] = cv::norm(back[j] - p[i]);
      if (!(fb[i] <= 1.0)) mask[i] = 0;
    }
  }
  for (auto i : candidates)
    matches << frame << ',' << epi[i] << ',' << fb[i] << ',' << ((mode == 'D' || mode == 'E') ? int(epi[i] <= 2.0) : int(mask[i])) << ',' << reproj[i] << '\n';
}
} // namespace stereo_ab

std::vector<ov_core::ImuData> read_imu(const fs::path &path) {
  std::ifstream in(path);
  std::string line;
  std::getline(in, line);
  const bool metadata = line.find(",gyro_dt_us,accel_dt_us,gyro_cal,accel_cal") != std::string::npos;
  std::vector<ov_core::ImuData> data;
  while (std::getline(in, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    int64_t ns;
    ov_core::ImuData d;
    if (!(row >> ns >> d.wm.x() >> d.wm.y() >> d.wm.z() >> d.am.x() >> d.am.y() >> d.am.z()))
      throw std::runtime_error("Invalid IMU sample");
    if (metadata && !(row >> d.gyro_dt_us >> d.accel_dt_us >> d.gyro_cal >> d.accel_cal))
      throw std::runtime_error("Invalid PX4 IMU metadata");
    d.timestamp = ns * 1e-9;
    if (!data.empty() && d.timestamp <= data.back().timestamp) throw std::runtime_error("Unordered IMU");
    data.push_back(d);
  }
  if (data.empty()) throw std::runtime_error("Missing IMU");
  return data;
}

std::vector<int64_t> stamps(const fs::path &dir) {
  std::vector<int64_t> ns;
  for (const auto &f : fs::directory_iterator(dir))
    if (f.path().extension() == ".bmp") ns.push_back(std::stoll(f.path().stem()));
  std::sort(ns.begin(), ns.end());
  return ns;
}

int main(int argc, char **argv) try {
  bool rotate = false, blackout = false, map_enabled = false;
  std::optional<size_t> start_frame;
  fs::path initial_state;
  for (int i = 5; i < argc; ++i) {
    const std::string option(argv[i]);
    if (option == "--rotate180") rotate = true;
    else if (option == "--right-blackout") blackout = true;
    else if (option == "--map-relocalization") map_enabled = true;
    else if (option == "--start-frame" && i + 1 < argc && !start_frame) {
      const std::string value(argv[++i]);
      const auto end = value.data() + value.size();
      const auto parsed = std::from_chars(value.data(), end, start_frame.emplace());
      if (parsed.ec != std::errc{} || parsed.ptr != end) throw std::runtime_error("Invalid --start-frame");
    }
    else if (option == "--initial-state" && i + 1 < argc) initial_state = argv[++i];
    else throw std::runtime_error("Unknown option: " + option);
  }
  const bool e26 = argc >= 4 && std::string(argv[3]) == "E26";
  const bool e25 = e26 || (argc >= 4 && std::string(argv[3]) == "E25");
  const bool e24 = e25 || (argc >= 4 && std::string(argv[3]) == "E24");
  const bool e23 = e24 || (argc >= 4 && std::string(argv[3]) == "E23");
  const bool e22 = e23 || (argc >= 4 && std::string(argv[3]) == "E22");
  const bool e21 = e22 || (argc >= 4 && std::string(argv[3]) == "E21");
  const bool e20 = e21 || (argc >= 4 && std::string(argv[3]) == "E20");
  const bool e19 = e20 || (argc >= 4 && std::string(argv[3]) == "E19");
  const bool stationary = e19 || (argc >= 4 && std::string(argv[3]) == "E18");
  const std::string group = stationary ? "E15" : (argc >= 4 ? argv[3] : "");
  const bool regularized = group == "E10" || group == "E11" || group == "E12" || group == "E13" || group == "E14" || group == "E15";
  const bool rapid = group == "E8" || group == "E9" || regularized;
  const bool motion = group == "E7" || rapid;
  const bool early = group == "E5" || group == "E6" || motion;
  const bool basic = group == "E1" || group == "E1G";
  const bool recovery = basic || group == "E2" || group == "E3" || group == "E4" || early;
  if (argc < 5 || (!recovery && (group.size() != 1 || std::string("ABCD").find(group[0]) == std::string::npos)))
    throw std::runtime_error("Usage: stereo_ab estimator_config.yaml dataset A|B|C|D|E1|E1G|E2|E3|E4|E5|E6|E7|E8|E9|E10|E11|E12|E13|E14|E15|E18|E19|E20|E21|E22|E23|E24|E25|E26 output_dir [--rotate180] [--right-blackout] [--initial-state file | --start-frame index] [--map-relocalization]");
  const fs::path root(argv[2]), out(argv[4]);
  auto yaml = std::make_shared<ov_core::YamlParser>(argv[1]);
  ov_core::Printer::setPrintLevel("WARNING");
  ov_msckf::VioManagerOptions op;
  op.print_and_load(yaml);
  const auto &s = op.state_options;
  if (!yaml->successful() || !op.use_klt || !op.use_stereo || s.num_cameras != 2 || op.use_mask || op.downsample_cameras ||
      s.do_calib_camera_pose || s.do_calib_camera_intrinsics || s.do_calib_camera_timeoffset)
    throw std::runtime_error("Expected fixed-calibration, full-size unmasked stereo KLT");
  op.use_multi_threading_pubs = op.use_multi_threading_subs = false;
  op.stationary_recovery = stationary && op.stationary_recovery;
  op.stereo_rotation_check = e19 && op.stereo_rotation_check;
  op.stereo_adaptive_equalization = e20 && op.stereo_adaptive_equalization;
  op.stereo_epipolar_filter = group == "D" || recovery;
  op.stereo_recovery = recovery;
  op.stereo_early_update = early;
  op.stereo_motion_recovery = motion;
  op.stereo_slow_recovery = e21;
  op.stereo_local_pose = e22;
  op.stereo_travel_pose = e23;
  op.stereo_travel_robust = e24;
  op.stereo_turn_recovery = e25;
  op.stereo_adaptive_motion = e26;
  op.rapid_rotation_noise = rapid;
  op.stereo_rotation_patch = group == "E12" || group == "E13" || group == "E14" || group == "E15";
  op.startup_bias_sigma = (group == "E13" || group == "E14" || group == "E15") ? 0.04 : 0.10;
  op.startup_bias_min_step = group == "E15" ? 0.40 : 0.60;
  op.single_track_step_m = (group == "E14" || group == "E15") ? 0.05 : 0.;
  op.rotation_recovery_noise = group == "E11";
  op.startup_bias_guard = group == "E9";
  op.startup_bias_regularization = group == "E1G" || regularized;
  op.stereo_guided_recovery = recovery && !basic && group != "E5" && !motion;
  op.stereo_bidirectional_recovery = group == "E3" || group == "E4" || group == "E6";
  op.slam_recovery_budget_m = group == "E4" || group == "E6" || motion ? 0.02 : 0;
  op.init_options.init_dyn_mle_max_threads = op.num_opencv_threads = 1;
  // initialize_with_gt bypasses the initializer's switch to the steady-state tracking budget.
  if (!initial_state.empty()) op.init_options.init_max_features = op.num_pts;
  cv::setRNGSeed(1);
  ov_msckf::VioManager sys(op);
  stereo_ab::state = sys.get_state();
  const auto imu = read_imu(root / "imu0.csv");
  const auto l = stamps(root / "cam0"), r = stamps(root / "cam1");
  if (l.size() != r.size()) throw std::runtime_error("Unequal camera counts");
  if (start_frame && (*start_frame >= l.size() || !initial_state.empty()))
    throw std::runtime_error("--start-frame requires an in-range stereo index and no --initial-state");
  fs::create_directories(out);
  if (!op.startup_bias_guard && fs::exists(out / "startup.csv"))
    throw std::runtime_error("Use a fresh output directory to avoid stale startup results");
  std::ofstream bias;
  if (op.startup_bias_regularization) {
    bias.open(out / "bias.csv");
    bias << "update_ns,dynamic,inliers,applied,prior_sigma_dir_mps2,proposed_step_mps2,used_step_mps2\n" << std::setprecision(17);
  } else if (fs::exists(out / "bias.csv")) {
    throw std::runtime_error("Use a fresh output directory to avoid stale bias results");
  }
  std::ofstream travel, travel_tum;
  if (e23) {
    travel.open(out / "travel.csv");
    travel_tum.open(out / "travel.tum");
    if (!travel || !travel_tum) throw std::runtime_error("Cannot open travel outputs");
    travel << "frame,cam_s,pose_stamp_ns,x,y,z,qx,qy,qz,qw,source,inliers,yaw_rad,ms";
    if (e24) travel << ",flow_tracks,flow_inliers,flow_cells,transverse_mps,bgx,bgy,bgz,updating_bias";
    if (e25) travel << ",turn_quota,turn_inliers,turn_confirmed,shift_x,shift_y,shift_z,turn_yaw";
    if (e26) travel << ",speed_adjustment_mps,propagated_speed_mps,recovery_kind";
    travel << '\n' << std::setprecision(17);
    travel_tum << std::setprecision(17);
  } else if (fs::exists(out / "travel.csv") || fs::exists(out / "travel.tum")) {
    throw std::runtime_error("Use a fresh output directory to avoid stale travel poses");
  }
  std::ofstream local, local_tum;
  if (e22) {
    local.open(out / "local.csv");
    local_tum.open(out / "local.tum");
    if (!local || !local_tum) throw std::runtime_error("Cannot open local pose output");
    local << "frame,cam_s,pose_stamp_ns,x,y,z,qx,qy,qz,qw,age,n,used,ms\n" << std::setprecision(17);
    local_tum << std::setprecision(17);
  } else if (fs::exists(out / "local.csv") || fs::exists(out / "local.tum")) {
    throw std::runtime_error("Use a fresh output directory to avoid stale local poses");
  }
  std::optional<stereo_ab::MapRelocalizer> map;
  std::ofstream map_csv, map_tum;
  if (map_enabled) {
    map.emplace(stereo_ab::map_rig(*stereo_ab::state));
    map_csv.open(out / "map.csv");
    map_tum.open(out / "map.tum");
    if (!map_csv || !map_tum) throw std::runtime_error("Cannot open map output");
    map_csv << "update_ns,right_ns,pose_stamp_ns,odom_x,odom_y,odom_z,map_x,map_y,map_z,offset_x,offset_y,offset_z,step_m,reason,accepted_anchors,min_inliers,elapsed_ms\n"
            << std::setprecision(17);
    map_tum << std::setprecision(17);
  } else if (fs::exists(out / "map.csv") || fs::exists(out / "map.tum")) {
    throw std::runtime_error("Use a fresh output directory to avoid stale map results");
  }
  std::ofstream frames(out / "frames.csv"), init(out / "init.txt"), drift(out / "drift.csv");
  std::ofstream pre(out / "pre_update.txt");
  ov_msckf::DriftTrace::header(drift);
  drift << std::setprecision(17);
  stereo_ab::matches.open(out / "matches.csv");
  stereo_ab::matches << "update_ns,epi_px,fb_px,keep,reproj_px\n" << std::setprecision(17);
  frames << "update_ns,right_ns,imu_count,observed,over2,undefined,tri_ok,tri_fail,sse,obs,inliers,x,y,z,tracked_rejected,attempted,recovered,recovery_ms,slam_used,added,route,blackout,msckf_candidates,msckf_limit,select_ms,msckf_ms,camera_ms,klt_ms,raw_weight";
  if (e21) frames << ",slow_frames,slow_speed_mps,slow_difference_mps,slow_sigma_mps";
  frames << '\n' << std::setprecision(17);
  size_t j = 0, measured = 0, begin = start_frame.value_or(0);
  if (!initial_state.empty()) {
    std::ifstream input(initial_state);
    size_t index;
    Eigen::Matrix<double, 17, 1> seed;
    input >> index;
    for (int i = 0; i < seed.size(); ++i) input >> seed(i);
    if (!input || index >= l.size() || !seed.allFinite() || std::abs(seed.segment<4>(1).norm() - 1) > 1e-5 ||
        std::abs(l[index] * 1e-9 - seed(0)) > 1e-6) throw std::runtime_error("Invalid initial IMU state");
    seed(0) = l[index] * 1e-9;
    sys.initialize_with_gt(seed); // IMU estimate only, not historical landmarks or ground truth.
    begin = index + 1;
  }
  for (size_t k = begin; k < l.size(); ++k) {
    if (std::abs(l[k] - r[k]) > 1000000) throw std::runtime_error("Stereo skew > 1 ms");
    ov_core::CameraData d;
    d.timestamp = l[k] * 1e-9;
    const double end = d.timestamp + op.calib_camimu_dt;
    if (end < imu.front().timestamp || end > imu.back().timestamp) continue;
    while (j < imu.size() && (!j || imu[j-1].timestamp < end)) sys.feed_measurement_imu(imu[j++]);
    d.sensor_ids = {0, 1};
    for (int id : d.sensor_ids) {
      const auto path = root / ("cam" + std::to_string(id)) / (std::to_string(id ? r[k] : l[k]) + ".bmp");
      auto img = cv::imread(path, cv::IMREAD_GRAYSCALE);
      const auto &cam = op.camera_intrinsics.at(id);
      if (img.empty() || img.size() != cv::Size(cam->w(), cam->h())) throw std::runtime_error(path.string());
      if (rotate) cv::rotate(img, img, cv::ROTATE_180);
      d.images.push_back(img);
      d.masks.push_back(cv::Mat::zeros(img.size(), CV_8UC1));
    }
    // Five missing right images per 100 measured frames. Never alter initialization or files on disk.
    const bool drop_right = blackout && stereo_ab::mode && measured % 100 >= 50 && measured % 100 < 55;
    if (drop_right) d.images[1].setTo(0);
    stereo_ab::frame = l[k];
    stereo_ab::checked = stereo_ab::rejected = 0;
    ov_core::FramePerformance perf{};
    ov_core::FramePerformance::current() = &perf;
    ov_msckf::DriftTrace trace;
    const auto &st = stereo_ab::state;
    auto snapshot = [&](std::ostream &stream) {
      stream << std::setprecision(17) << k << ' ' << l[k] << ' ' << j << ' ' << st->_timestamp << ' ' << rotate << '\n'
             << st->_imu->value() << '\n';
      for (const auto &clone : st->_clones_IMU) stream << clone.first << ' ' << clone.second->value().transpose() << '\n';
      stream << ov_msckf::StateHelper::get_full_covariance(st) << std::endl;
    };
    if (!stereo_ab::mode) trace.before_first_update = [&] { snapshot(pre); };
    const auto &reg = sys.startup_regularization_report();
    const bool already_checked = reg.checked;
    ov_msckf::DriftTrace::Scope scope(&trace);
    ov_core::PreparedKltFrame prepared;
    const auto camera_start = ov_core::FramePerformance::Clock::now();
    sys.prepare_ordered_camera(d, prepared);
    sys.feed_measurement_camera(d, &prepared);
    const double camera_ms = ov_core::FramePerformance::ms(camera_start, ov_core::FramePerformance::Clock::now());
    ov_core::FramePerformance::current() = nullptr;
    if (!already_checked && op.startup_bias_regularization && reg.checked != (trace.ms_used > 0))
      throw std::runtime_error("Unexpected first MSCKF bias check timing");
    if (!already_checked && reg.checked) {
      if (!op.startup_bias_regularization || reg.inliers != static_cast<size_t>(trace.ms_used))
        throw std::runtime_error("Unexpected first MSCKF support");
      bias << l[k] << ',' << reg.dynamic << ',' << reg.inliers << ',' << reg.applied << ',' << reg.sigma_dir << ','
           << reg.proposed << ',' << reg.used << '\n';
    }
    const auto &guard = sys.startup_bias_report();
    if (guard.checked != (op.startup_bias_guard && stereo_ab::mode != 0))
      throw std::runtime_error("Unexpected startup bias check timing");
    if (guard.checked && measured == 0) {
      std::ofstream startup(out / "startup.csv");
      startup << "update_ns,dynamic,applied,before_mps2,sigma_dir_mps2,after_mps2,proposed_dp_m,proposed_dv_mps,proposed_dtheta_rad\n"
              << std::setprecision(17) << l[k] << ',' << guard.dynamic << ',' << guard.applied << ',' << guard.before << ','
              << guard.sigma_dir << ',' << guard.after << ',' << guard.dp << ',' << guard.dv << ',' << guard.dtheta << '\n';
      if (!startup.flush()) throw std::runtime_error("Startup report failed");
    }
    if (!st->_imu->value().allFinite()) throw std::runtime_error("Nonfinite state");
    if (!stereo_ab::mode) {
      if (sys.initialized()) {
        snapshot(init);
        stereo_ab::mode = argv[3][0];
      }
      continue;
    }
    if (perf.stereo_filter_active != op.stereo_epipolar_filter || perf.stereo_new_checked != stereo_ab::checked ||
        perf.stereo_new_rejected != stereo_ab::rejected)
      throw std::runtime_error("Stereo gate disagrees with reference");
    const auto p = st->_imu->pos();
    trace.capture(ov_msckf::DriftTrace::End, st);
    const auto pose_ns = sys.pose_valid() && st->_timestamp == d.timestamp ? std::llround(end * 1e9) : -1;
    trace.write(drift, k, d.timestamp, pose_ns);
    if (e23 && pose_ns >= 0) {
      const auto &u = sys.travel_pose();
      const auto q = sys.travel_quaternion();
      if (u.stamp != d.timestamp || !cv::checkRange(u.position) || !q.allFinite())
        throw std::runtime_error("Invalid travel estimate");
      travel << k << ',' << u.stamp << ',' << pose_ns;
      travel_tum << pose_ns / 1000000000 << '.' << std::setfill('0') << std::setw(9) << pose_ns % 1000000000;
      for (double x : u.position.val) { travel << ',' << x; travel_tum << ' ' << x; }
      for (int i=0;i<4;++i) { travel << ',' << q[i]; travel_tum << ' ' << q[i]; }
      travel << ',' << u.source << ',' << u.inliers << ',' << u.yaw << ',' << u.elapsed_ms;
      if (e24) {
        travel << ',' << u.flow_tracks << ',' << u.flow_inliers << ',' << u.flow_cells << ',' << u.transverse_mps;
        for (double x : u.heading_bias.val) travel << ',' << x;
        travel << ',' << u.updating_bias;
      }
      if (e25) {
        travel << ',' << prepared.turn_quota << ',' << u.turn_inliers << ',' << u.turn_confirmed;
        for (double x : u.turn_shift.val) travel << ',' << x;
        travel << ',' << u.turn_yaw;
      }
      if (e26) travel << ',' << u.speed_adjustment << ',' << sys.prior_speed() << ',' << sys.recovery_kind();
      travel << '\n';
      travel_tum << '\n';
    }
    if (e22 && pose_ns >= 0) {
      const auto &u = sys.local_pose();
      if (u.stamp != d.timestamp || !cv::checkRange(u.position)) throw std::runtime_error("Missing or stale local pose");
      local << k << ',' << u.stamp << ',' << pose_ns;
      local_tum << pose_ns / 1000000000 << '.' << std::setfill('0') << std::setw(9) << pose_ns % 1000000000;
      for (double value : u.position.val) {
        local << ',' << value;
        local_tum << ' ' << value;
      }
      for (double value : trace.q) {
        local << ',' << value;
        local_tum << ' ' << value;
      }
      local << ',' << u.anchor_age << ',' << u.inliers << ',' << u.matched << ',' << u.elapsed_ms << '\n';
      local_tum << '\n';
    }
    frames << l[k] << ',' << r[k] << ',' << j << ',' << perf.stereo_observed_pairs << ',' << perf.stereo_epipolar_over2px
           << ',' << perf.stereo_epipolar_undefined << ',' << trace.triangulated << ',' << perf.msckf_triangulation_reject
           << ',' << trace.reproj_sum_sq << ',' << trace.reproj_observations << ',' << perf.msckf_inliers
           << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << perf.stereo_tracked_rejected
           << ',' << perf.stereo_recovery_attempted << ',' << perf.stereo_recovered << ',' << perf.stereo_recovery_ms
           << ',' << trace.slam_used << ',' << trace.new_used << ',' << trace.route << ',' << drop_right
           << ',' << perf.msckf_candidates << ',' << s.max_msckf_in_update << ',' << perf.feature_select_ms << ',' << perf.msckf_total_ms
           << ',' << camera_ms << ',' << perf.klt_wall_ms << ',' << prepared.raw_weight;
    if (e21) frames << ',' << trace.slow_frames << ',' << trace.slow_speed << ',' << trace.slow_difference << ',' << trace.slow_sigma;
    frames << '\n';
    if (map && pose_ns >= 0) {
      const auto start = cv::getTickCount();
      stereo_ab::MapPose pose{d.timestamp};
      cv::eigen2cv(Eigen::Matrix3d(st->_imu->Rot().transpose()), pose.R_wi);
      cv::eigen2cv(p, pose.p);
      const auto result = map->update(pose, trace.imu_w, st->_imu->vel().norm(), std::string(trace.route) == "零速分支",
                                      !drop_right && perf.stereo_observed_pairs >= 6, d.images[0], d.images[1]);
      const double elapsed = 1000.0 * (cv::getTickCount() - start) / cv::getTickFrequency();
      const auto position = pose.p + result.offset;
      map_csv << l[k] << ',' << r[k] << ',' << pose_ns;
      for (auto vec : {pose.p, position, result.offset}) for (double x : vec.val) map_csv << ',' << x;
      map_csv << ',' << result.step << ',' << result.reason << ',' << result.accepted << ',' << result.min_inliers << ',' << elapsed << '\n';
      map_tum << pose_ns / 1000000000 << '.' << std::setfill('0') << std::setw(9) << pose_ns % 1000000000;
      for (double x : position.val) map_tum << ' ' << x;
      for (double x : trace.q) map_tum << ' ' << x;
      map_tum << '\n';
    }
    ++measured;
  }
  if (e23 && (!travel.flush() || !travel_tum.flush())) throw std::runtime_error("Travel pose output failed");
  if (e22 && (!local.flush() || !local_tum.flush())) throw std::runtime_error("Local pose output failed");
  if (map && (!map_csv.flush() || !map_tum.flush())) throw std::runtime_error("Map output failed");
  if (!pre.flush() || pre.tellp() <= 0 || (op.startup_bias_regularization && !bias.flush()))
    throw std::runtime_error("Missing startup snapshot or bias report");
  if (!measured || !frames.flush() || !init.flush() || !drift.flush() || !stereo_ab::matches.flush()) throw std::runtime_error("No valid output");
  std::cout << measured << " measured frames, " << j << " IMU samples\n";
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
