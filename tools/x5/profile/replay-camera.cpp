// Diagnostic camera publisher for the generated 30 Hz PNG pairs. Same ROS Image
// transport and deadlines as player-1x.py; no Python pixel-array conversions.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <stdexcept>
#include <sys/stat.h>
#include <thread>
#include <time.h>
#include <vector>
namespace fs = std::filesystem;
using Image = sensor_msgs::msg::Image;
double now() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}
std::vector<int64_t> stamps(const fs::path &dir) {
  std::vector<int64_t> result;
  for (auto &entry : fs::directory_iterator(dir))
    if (entry.path().extension() == ".png")
      result.push_back(std::stoll(entry.path().stem().string()));
  std::sort(result.begin(), result.end());
  return result;
}
// Synthetic checker/corner scenes contain large constant areas. Store literal
// spans (not JPEG) when requested, and verify an exact round trip at preload.
struct CachedImage {
  int rows = 0, cols = 0;
  uchar background = 0;
  cv::Mat raw;
  std::vector<std::pair<int,int>> spans;
  std::vector<uchar> bytes;
  cv::Mat unpack(cv::Mat &scratch) const {
    if (!raw.empty()) return raw;
    scratch.create(rows, cols, CV_8UC1);
    std::memset(scratch.data, background, scratch.total());
    size_t offset = 0;
    for (const auto &s : spans) {
      std::memcpy(scratch.data+s.first, bytes.data()+offset, s.second);
      offset += s.second;
    }
    return scratch;
  }
  size_t load(const std::string &path, bool compact) {
    raw = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (raw.empty() || !raw.isContinuous()) throw std::runtime_error("invalid replay image: "+path);
    rows = raw.rows; cols = raw.cols;
    if (!compact) return raw.total();
    background = raw.data[0];
    int end = static_cast<int>(raw.total());
    for (int i = 0; i < end;) {
      if (raw.data[i] == background) { ++i; continue; }
      int begin = i++;
      while (i < end && raw.data[i] != background) ++i;
      spans.emplace_back(begin, i-begin);
      bytes.insert(bytes.end(), raw.data+begin, raw.data+i);
    }
    size_t size = bytes.capacity()+sizeof(spans[0])*spans.capacity();
    if (size >= raw.total()) {
      decltype(spans){}.swap(spans); decltype(bytes){}.swap(bytes); return raw.total();
    }
    cv::Mat original = std::move(raw), scratch;
    if (std::memcmp(unpack(scratch).data, original.data, original.total()) != 0)
      throw std::runtime_error("non-lossless synthetic replay cache");
    return size;
  }
};
int main(int argc, char **argv) {
  if (argc != 3 || !std::getenv("OV_REPLAY_ROOT"))
    return 2;
  const fs::path root(std::getenv("OV_REPLAY_ROOT")), out(argv[1]);
  const std::string enc = std::getenv("OV_REPLAY_ENCODING") ? std::getenv("OV_REPLAY_ENCODING") : "mono8";
  if (enc != "bgr8" && enc != "mono8")
    return 2;
  auto ts = stamps(root / "cam0");
  const auto right_ts = stamps(root / "cam1");
  if (ts.empty() || ts.size() != right_ts.size())
    throw std::runtime_error("incomplete stereo recording");
  for (size_t i = 0; i < ts.size(); ++i)
    if (std::llabs(ts[i] - right_ts[i]) >= 1000000)
      throw std::runtime_error("stereo skew exceeds tolerance");
  rclcpp::init(0, nullptr);
  auto node = rclcpp::Node::make_shared("replay_cam_cpp");
  auto qs = rclcpp::QoS(5).reliable();
  auto left = node->create_publisher<Image>("/audit_drift_01/left", qs), right = node->create_publisher<Image>("/audit_drift_01/right", qs);
  cv::setNumThreads(1);
  // Decode before the common epoch. Repeated synthetic views are hard links;
  // retain one grayscale buffer per unique file, not one BGR image per stamp.
  const bool compact = std::getenv("OV_REPLAY_COMPACT") && std::string(std::getenv("OV_REPLAY_COMPACT")) == "1";
  std::map<std::pair<dev_t, ino_t>, CachedImage> cache;
  std::vector<std::array<const CachedImage *, 2>> images(ts.size());
  size_t cached_bytes = 0;
  for (size_t j = 0; j < ts.size(); ++j)
    for (int eye = 0; eye < 2; ++eye) {
      auto path = root / (eye ? "cam1" : "cam0") / (std::to_string(eye ? right_ts[j] : ts[j]) + ".png");
      struct stat st {};
      if (::stat(path.c_str(), &st))
        throw std::runtime_error("stat failed: " + path.string());
      auto &mat = cache[{st.st_dev, st.st_ino}];
      if (!mat.rows) {
        cached_bytes += mat.load(path.string(), compact);
        if (cached_bytes > 512U * 1024 * 1024)
          throw std::runtime_error("synthetic replay cache exceeds 512 MiB");
      }
      images[j][eye] = &mat;
    }
  std::cerr << "synthetic cache bytes=" << cached_bytes << " compact=" << compact << std::endl;
  while (left->get_subscription_count() != 1 || right->get_subscription_count() != 1)
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  std::ofstream(out / "cam.ready").close();
  double epoch = 0;
  while (!(std::ifstream(out / "epoch") >> epoch))
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  struct SendTimes {
    double due, prepare_begin, prepare_end, left_begin, left_end, right_end;
  };
  std::vector<SendTimes> timings;
  timings.reserve(ts.size());
  Image msg[2];
  cv::Mat scratch;
  for (size_t j = 0; j < ts.size(); ++j) {
    const auto t = ts[j];
    const double prepare_begin = now();
    for (int i = 0; i < 2; ++i) {
      const auto dir = i ? "cam1" : "cam0";
      const auto mat = images[j][i]->unpack(scratch);
      auto &m = msg[i];
      m.header.frame_id = dir;
      const auto stamp = i ? right_ts[j] : t;
      m.header.stamp.sec = stamp / 1000000000;
      m.header.stamp.nanosec = stamp % 1000000000;
      m.height = mat.rows;
      m.width = mat.cols;
      m.encoding = enc;
      m.is_bigendian = 0;
      m.step = mat.cols * (enc == "bgr8" ? 3 : 1);
      if (enc == "bgr8") {
        m.data.resize(size_t(m.step) * m.height);
        cv::Mat dst(mat.size(), CV_8UC3, m.data.data());
        cv::cvtColor(mat, dst, cv::COLOR_GRAY2BGR);
      } else
        m.data.assign(mat.datastart, mat.dataend);
    }
    const double prepare_end = now();
    const double due = epoch + (std::max(t, right_ts[j]) - ts.front()) * 1e-9, remaining = due - prepare_end;
    if (remaining > 0)
      std::this_thread::sleep_for(std::chrono::duration<double>(remaining));
    const double left_begin = now();
    left->publish(msg[0]);
    const double left_end = now();
    right->publish(msg[1]);
    timings.push_back({due, prepare_begin, prepare_end, left_begin, left_end, now()});
  }
  std::ofstream log(out / "cam-send.csv");
  log << std::setprecision(16);
  std::ofstream stages(out / "cam-dds.csv");
  stages << "stamp_ns,due,prepare_begin,prepare_end,left_begin,left_end,right_end\n" << std::setprecision(16);
  for (size_t i = 0; i < ts.size(); ++i) {
    const auto &t = timings[i];
    log << ts[i] << ',' << t.right_end - t.due << '\n';
    stages << ts[i] << ',' << t.due << ',' << t.prepare_begin << ',' << t.prepare_end << ',' << t.left_begin << ','
           << t.left_end << ',' << t.right_end << '\n';
  }
  // Exiting immediately after publish can tear down the DDS writer before its
  // final reliable images are delivered. Drain only *after* the last deadline;
  // the independent subscriber/estimator checks still verify actual processing.
  if (!left->wait_for_all_acked(std::chrono::seconds(5)) || !right->wait_for_all_acked(std::chrono::seconds(5))) {
    std::cerr << "Final stereo DDS writes were not acknowledged" << std::endl;
    return 1;
  }
  std::cout << "cam " << ts.size() << '\n';
  rclcpp::shutdown();
  return log && stages ? 0 : 1;
}
