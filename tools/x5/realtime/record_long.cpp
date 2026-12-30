// X5 ROS 2 Humble recorder. Keep disk stalls and JPEG work off the DDS executor.
#include <nav_msgs/msg/odometry.hpp>
#include <opencv2/imgcodecs.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <condition_variable>
#include <csignal>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <mutex>
#include <poll.h>
#include <system_error>
#include <thread>
#include <type_traits>
#include <unistd.h>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Image = sensor_msgs::msg::Image;
using Imu = px4_msgs::msg::SensorCombined;
using Odom = nav_msgs::msg::Odometry;
namespace fs = std::filesystem;
constexpr size_t MiB = 1024 * 1024;
constexpr size_t raw_capacity = 96 * MiB;
constexpr size_t compressed_capacity = 64 * MiB;
constexpr size_t reserve = 3072 * MiB;
// Wire order must match record_to_pc.py. Odometry can start after initialization.
constexpr size_t odom_index = 3;
const std::array<std::string, 4> topics = {
    "/image_left_raw", "/image_right_raw", "/fmu/out/sensor_combined", "/xingji/odomimu"};
volatile std::sig_atomic_t interrupted = 0;
void stop(int) { interrupted = 1; }

// For PC capture send the original CDRs with board reception timestamps over
// the SSH channel. No TCP listener or temporary bag on the system card.
void send_bytes(const void *buffer, size_t size) {
  auto data = static_cast<const uint8_t *>(buffer);
  while (size) {
    auto n = ::write(STDOUT_FILENO, data, size);
    if (n < 0 && errno == EINTR)
      continue;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      pollfd output{STDOUT_FILENO, POLLOUT, 0};
      int state = ::poll(&output, 1, 5000);
      if (state > 0 || (state < 0 && errno == EINTR))
        continue;
      if (state == 0)
        throw std::runtime_error("SSH 发送阻塞超过 5 秒");
    }
    if (n <= 0)
      throw std::system_error(errno, std::generic_category(), "SSH 传输中断");
    size -= n;
    data += n;
  }
}

class Destination {
  std::unique_ptr<rosbag2_cpp::Writer> bag;

public:
  explicit Destination(const fs::path &folder) {
    if (folder == "-")
      return;
    bag = std::make_unique<rosbag2_cpp::Writer>();
    rosbag2_storage::StorageOptions options;
    options.uri = folder.string();
    options.storage_id = "sqlite3";
    options.max_bagfile_size = 512 * MiB;
    options.max_cache_size = 0;
    bag->open(options);
  }
  template <typename T> void write(const T &msg, uint8_t index, const rclcpp::Time &time) {
    if (bag) {
      auto topic = topics[index];
      if constexpr (std::is_same_v<T, sensor_msgs::msg::CompressedImage>)
        topic += "/compressed";
      return bag->write(msg, topic, time);
    }
    rclcpp::SerializedMessage serialized;
    rclcpp::Serialization<T>().serialize_message(&msg, &serialized);
    // X5 little endian: topic index, CDR length, reception time in ns.
    const uint32_t size = serialized.size();
    const int64_t stamp = time.nanoseconds();
    uint8_t header[13];
    header[0] = index;
    std::memcpy(header + 1, &size, 4);
    std::memcpy(header + 5, &stamp, 8);
    send_bytes(header, sizeof(header));
    send_bytes(serialized.get_rcl_serialized_message().buffer, size);
  }
  void close() {
    if (bag)
      bag->close();
  }
};

struct Sample {
  size_t bytes;
  std::function<void()> save;
};

// One producer and one consumer. Fail explicitly instead of silently overwriting
// the beginning of the run or blocking a subscription on a slow filesystem.
class Pipeline {
  const size_t capacity;
  const std::string name;
  std::mutex mutex;
  std::condition_variable changed;
  std::deque<Sample> pending;
  size_t used = 0, peak = 0;
  bool done = false;
  std::exception_ptr failure;
  std::thread worker;

public:
  Pipeline(size_t limit, const char *stage)
      : capacity(limit), name(stage), worker([this] {
          try {
            for (;;) {
              std::unique_lock lock(mutex);
              changed.wait(lock, [&] { return done || !pending.empty(); });
              if (pending.empty())
                return;
              auto msg = std::move(pending.front());
              pending.pop_front();
              used -= msg.bytes;
              lock.unlock();
              msg.save();
            }
          } catch (...) {
            std::lock_guard lock(mutex);
            failure = std::current_exception();
          }
        }) {}
  void push(Sample sample) {
    std::lock_guard lock(mutex);
    if (failure)
      std::rethrow_exception(failure);
    if (sample.bytes > capacity - used || pending.size() >= 8192)
      throw std::runtime_error(name + "队列已满，录包不完整");
    used += sample.bytes;
    peak = std::max(peak, used);
    pending.push_back(std::move(sample));
    changed.notify_one();
  }
  void check(bool report = false) {
    std::lock_guard lock(mutex);
    if (failure)
      std::rethrow_exception(failure);
    if (report)
      std::cerr << "，" << name << "队列当前/峰值 " << used / MiB << '/' << (peak + MiB - 1) / MiB << " MiB";
  }
  void drain() {
    if (!worker.joinable())
      return;
    {
      std::lock_guard lock(mutex);
      done = true;
    }
    changed.notify_one();
    worker.join();
  }
  ~Pipeline() { drain(); }
};

struct Stream {
  uint64_t count = 0, gaps = 0;
  int64_t previous = 0, peak = 0;
  Clock::time_point last;
  void observe(int64_t stamp, int64_t limit) {
    if (count++) {
      auto gap = stamp - previous;
      peak = std::max(peak, gap);
      if (gap <= 0 || gap > limit)
        ++gaps;
    }
    previous = stamp;
    last = Clock::now();
  }
};

void check_space(const fs::path &folder) {
  if (fs::space(folder).available < reserve + 160 * MiB)
    throw std::runtime_error("已到磁盘保护线，保留约 3 GiB，停止录包");
}

void record(const fs::path &folder, bool jpeg, const fs::path &ready) {
  const bool stream = folder == "-";
  if (stream) {
    // Bound shutdown time even when the other end stops reading mid-frame.
    int flags = ::fcntl(STDOUT_FILENO, F_GETFL);
    if (flags < 0 || ::fcntl(STDOUT_FILENO, F_SETFL, flags | O_NONBLOCK) < 0)
      throw std::system_error(errno, std::generic_category(), "无法设置 SSH 输出");
  } else {
    check_space(folder.parent_path());
  }
  Destination bag(folder);
  // Keep encoding through short disk/network stalls. All four streams use
  // the same FIFO so their relative order is preserved.
  Pipeline output(jpeg ? compressed_capacity : raw_capacity, stream ? "发送" : "写盘");
  auto encoder = jpeg ? std::make_unique<Pipeline>(raw_capacity, "编码") : nullptr;
  auto queue_message = [&](size_t size, std::function<void()> write) {
    if (!encoder)
      return output.push({size, std::move(write)});
    encoder->push({size, [size, write = std::move(write), &output]() mutable { output.push({size, std::move(write)}); }});
  };
  auto node = std::make_shared<rclcpp::Node>("x5_long_capture");
  rclcpp::Clock wall(RCL_SYSTEM_TIME);
  std::array<Stream, topics.size()> stats{};
  std::array<rclcpp::SubscriptionBase::SharedPtr, topics.size()> subs;
  for (size_t i : {0, 1}) {
    subs[i] = node->create_subscription<Image>(topics[i], rclcpp::QoS(24), [&, i](Image::ConstSharedPtr msg) {
      auto received = wall.now();
      if (msg->width != 1280 || msg->height != 640 || msg->step < msg->width || msg->data.size() != size_t(msg->step) * msg->height ||
          (msg->encoding != "mono8" && msg->encoding != "8UC1"))
        throw std::runtime_error("双目图像格式不符");
      stats[i].observe(rclcpp::Time(msg->header.stamp).nanoseconds(), 50000000);
      if (!encoder)
        return queue_message(msg->data.size(), [=, &bag] { bag.write(*msg, i, received); });
      encoder->push({msg->data.size(), [=, &bag, &output] {
                       sensor_msgs::msg::CompressedImage out;
                       out.header = msg->header;
                       out.format = "mono8; jpeg compressed mono8";
                       cv::Mat gray(msg->height, msg->width, CV_8UC1, const_cast<uint8_t *>(msg->data.data()), msg->step);
                       if (!cv::imencode(".jpg", gray, out.data, {cv::IMWRITE_JPEG_QUALITY, 90}))
                         throw std::runtime_error("JPEG 编码失败");
                       const auto bytes = out.data.capacity();
                       output.push({bytes, [i, received, &bag, out = std::move(out)] { bag.write(out, i, received); }});
                     }});
    });
  }
  subs[2] = node->create_subscription<Imu>(topics[2], rclcpp::SensorDataQoS().keep_last(256), [&](Imu::ConstSharedPtr msg) {
    auto received = wall.now();
    stats[2].observe(msg->timestamp * 1000, 4000000);
    queue_message(sizeof(Imu), [=, &bag] { bag.write(*msg, 2, received); });
  });
  subs[odom_index] = node->create_subscription<Odom>(topics[odom_index], rclcpp::QoS(64), [&](Odom::ConstSharedPtr msg) {
    const auto received = wall.now();
    stats[odom_index].observe(rclcpp::Time(msg->header.stamp).nanoseconds(), 50000000);
    const auto bytes = sizeof(Odom) + msg->header.frame_id.size() + msg->child_frame_id.size();
    queue_message(bytes, [=, &bag] { bag.write(*msg, odom_index, received); });
  });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::cerr << "已订阅双目、IMU 和 /xingji/odomimu，收到即" << (stream ? "传送到电脑" : "录制到 " + folder.string()) << (jpeg ? " JPEG 90" : " 原图")
            << std::endl;
  if (stream) {
    send_bytes("X5BAG03\n", 8);
  } else {
    std::ofstream marker;
    marker.exceptions(std::ios::failbit | std::ios::badbit);
    marker.open(ready);
    marker << folder.string() << '\n';
    marker.close();
  }
  auto check = Clock::now(), report = check + 10s;
  bool sensors_seen = false, odom_seen = false, odom_stale = false;
  auto status = [&] {
    std::cerr << "已接收左/右/IMU/里程计";
    for (auto &s : stats)
      std::cerr << ' ' << s.count;
    std::cerr << "，异常间隔次数";
    for (auto &s : stats)
      std::cerr << ' ' << s.gaps;
    std::cerr << "，最大间隔(ms)";
    for (auto &s : stats)
      std::cerr << ' ' << s.peak / 1e6;
    if (encoder)
      encoder->check(true);
    output.check(true);
    if (!stream)
      std::cerr << "，可用 " << fs::space(folder).available / MiB << " MiB";
    for (size_t i = 0; i < stats.size(); ++i)
      if (!stats[i].count)
        std::cerr << "，尚未收到 " << topics[i];
    std::cerr << std::endl;
  };
  // Do not let a late or interrupted VIO stream disable the sensor watchdog
  // or lose the raw measurements needed to diagnose that interruption.
  while (!interrupted && rclcpp::ok()) {
    executor.spin_once(50ms);
    auto now = Clock::now();
    if (now < check)
      continue;
    check = now + 250ms;
    if (stream) {
      pollfd input{STDIN_FILENO, POLLIN, 0};
      if (::poll(&input, 1, 0) > 0)
        break; // PC requests close or SSH disconnects.
    } else
      check_space(folder);
    if (encoder)
      encoder->check();
    output.check();
    if (now >= report) {
      status();
      report = now + 10s;
    }
    const auto &odom = stats[odom_index];
    if (odom.count) {
      const bool stale = now - odom.last > 5s;
      if (!odom_seen || stale != odom_stale)
        std::cerr << (stale ? "警告：里程计中断超过 5 秒，继续录制双目和 IMU。" : "正在录制 /xingji/odomimu。") << std::endl;
      odom_stale = stale;
      odom_seen = true;
    }
    if (!sensors_seen) {
      sensors_seen = std::all_of(stats.begin(), stats.begin() + odom_index, [](const Stream &s) { return s.count != 0; });
      if (!sensors_seen)
        continue;
      std::cerr << "左目、右目和 IMU 均已收到数据。" << std::endl;
    }
    for (size_t i = 0; i < odom_index; ++i)
      if (now - stats[i].last > 5s)
        throw std::runtime_error(topics[i] + " 中断超过 5 秒，停止录制");
  }
  if (encoder)
    encoder->drain();
  output.drain();
  bag.close();
  status();
  std::cerr << (stream ? "板端传输已结束" : "录包已关闭 " + folder.string()) << std::endl;
  if (!stats[odom_index].count)
    std::cerr << "警告：本次未录到 /xingji/odomimu，请检查定位是否启动并初始化。" << std::endl;
  for (size_t i = 0; i < odom_index; ++i)
    if (!stats[i].count)
      throw std::runtime_error(topics[i] + " 未录到数据");
  if (!stream)
    fs::copy_file(ready, ready.string() + ".closed", fs::copy_options::overwrite_existing);
}
} // namespace

int main(int argc, char **argv) {
  if (argc != 4 || (std::string(argv[2]) != "jpeg" && std::string(argv[2]) != "raw"))
    return 2;
  rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop);
  std::signal(SIGTERM, stop);
  std::signal(SIGPIPE, SIG_IGN);
  cv::setNumThreads(1);
  int code = 0;
  try {
    record(argv[1], std::string(argv[2]) == "jpeg", argv[3]);
  } catch (const std::exception &e) {
    std::cerr << "录制异常，请检查已写入的数据 " << argv[1] << " — " << e.what() << std::endl;
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
