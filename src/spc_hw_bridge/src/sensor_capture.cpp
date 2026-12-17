#include "spc_hw_bridge/camera.hpp"
#include "linux_devices.hpp"
#include "spc_hw_bridge/imu.hpp"

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <exception>
#include <functional>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <vector>

#include <poll.h>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include <rmw/rmw.h>

using namespace std::chrono_literals;

namespace
{
constexpr char front_topic[] = "/camera/cam1/image_raw";
constexpr char rear_topic[] = "/camera/sync/cam2/image_raw";
constexpr char imu_topic[] = "/imu/data";

void check_graph(rclcpp::Node & node, size_t expected_sensor_writers)
{
  for (auto topic : {"/cmd_vel", "/pv_hw/base/cmd_vel", "/pv_hw/mcu/command",
    "/spc/cmd_candidate", "/spc/cmd_safe"})
  {
    if (node.count_publishers(topic)) {
      throw std::runtime_error(std::string("Command publisher detected on ") + topic);
    }
  }
  for (auto topic : {front_topic, rear_topic, imu_topic}) {
    if (node.count_publishers(topic) > expected_sensor_writers) {
      throw std::runtime_error(std::string("Competing sensor publisher on ") + topic);
    }
  }
}

template<class Message>
auto sensor_publisher(rclcpp::Node & node, const char * topic, size_t depth)
{
  auto pub = node.create_publisher<Message>(
    topic, rclcpp::QoS(depth).best_effort().durability_volatile());
  const auto actual = pub->get_actual_qos().get_rmw_qos_profile();
  if (actual.history != RMW_QOS_POLICY_HISTORY_KEEP_LAST || actual.depth != depth ||
    actual.reliability != RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT ||
    actual.durability != RMW_QOS_POLICY_DURABILITY_VOLATILE)
  {
    throw std::runtime_error(std::string("Publisher QoS mismatch on ") + topic);
  }
  return pub;
}

class Readers
{
public:
  ~Readers()
  {
    stopped = true;
    for (auto & thread : threads_) {thread.join();}
  }

  void start(const char * name, int fd, std::function<bool()> read)
  {
    threads_.emplace_back([this, name, fd, read]() {
      try {
        auto last = std::chrono::steady_clock::now();
        pollfd descriptor{fd, POLLIN, 0};
        while (!stopped && rclcpp::ok()) {
          const auto ready = poll(&descriptor, 1, 100);
          if (ready < 0 && errno == EINTR) {continue;}
          if (ready < 0) {throw std::system_error(errno, std::generic_category(), "poll");}
          if (descriptor.revents & (POLLHUP | POLLERR | POLLNVAL)) {
            throw std::runtime_error("sensor disconnected or stream failed");
          }
          if ((descriptor.revents & POLLIN) && read()) {last = std::chrono::steady_clock::now();}
          if (std::chrono::steady_clock::now() - last > 3s) {
            throw std::runtime_error("no valid sensor sample for 3 seconds");
          }
        }
      } catch (const std::exception & e) {
        if (rclcpp::ok()) {
          RCLCPP_ERROR(rclcpp::get_logger("sensor_capture"), "%s: %s", name, e.what());
          failed = true;
        }
        stopped = true;
      }
    });
  }

  std::atomic<bool> stopped{false}, failed{false};

private:
  std::vector<std::thread> threads_;
};

int capture()
{
  auto options = rclcpp::NodeOptions().start_parameter_services(false)
    .start_parameter_event_publisher(false).use_global_arguments(false);
  auto node = std::make_shared<rclcpp::Node>("spc_sensor_capture", options);
  spc_hw_bridge::require_capture_domain(node->get_node_base_interface()->get_context()->get_domain_id());
  if (std::string(rmw_get_implementation_identifier()) != "rmw_fastrtps_cpp") {
    throw std::runtime_error("Set RMW_IMPLEMENTATION=rmw_fastrtps_cpp for Stage 0");
  }
  // Allow DDS discovery before claiming any device. The field audit precedes startup.
  for (int i = 0; i < 20 && rclcpp::ok(); ++i) {
    check_graph(*node, 0);
    std::this_thread::sleep_for(100ms);
  }
  if (!rclcpp::ok()) {return 0;}
  check_graph(*node, 0);

  spc_hw_bridge::Camera front(true), rear(false);
  spc_hw_bridge::ImuPort port;
  spc_hw_bridge::ImuParser parser;
  spc_hw_bridge::ImuClock clock;
  auto front_pub = sensor_publisher<sensor_msgs::msg::Image>(*node, front_topic, 1);
  auto rear_pub = sensor_publisher<sensor_msgs::msg::Image>(*node, rear_topic, 1);
  auto imu_pub = sensor_publisher<sensor_msgs::msg::Imu>(*node, imu_topic, 10);
  std::optional<bool> using_sample_time;
  std::array<uint8_t, 4096> bytes{};
  Readers readers;
  auto start_camera = [&](const char * name, auto & camera, auto & publisher) {
    readers.start(name, camera.fd(), [&camera, &publisher]() {
      auto image = camera.read_frame();
      if (!image) {return false;}
      publisher->publish(*image);
      return true;
    });
  };
  start_camera("front_cam", front, front_pub);
  start_camera("rear_cam", rear, rear_pub);
  readers.start("imu760", port.fd(), [&]() {
    const auto n = read(port.fd(), bytes.data(), bytes.size());
    if (n < 0 && (errno == EAGAIN || errno == EINTR)) {return false;}
    if (n < 0) {throw std::system_error(errno, std::generic_category(), "read IMU");}
    if (n == 0) {throw std::runtime_error("end of IMU stream");}
    const auto arrival = node->now().nanoseconds();
    const auto before = parser.rejected();
    const auto missed = parser.missed();
    auto samples = parser.feed(bytes.data(), static_cast<size_t>(n));
    if (parser.rejected() != before || parser.missed() != missed) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
        "IMU rejected frames=%zu, sequence gaps=%llu", parser.rejected(),
        static_cast<unsigned long long>(parser.missed()));
    }
    if (clock.stamp(samples, arrival)) {
      RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 5000,
        "Dropped IMU samples overlapping previous host-aligned timestamps");
    }
    for (auto & sample : samples) {
      const bool device_time = sample.sample_us.has_value();
      if (using_sample_time != device_time) {
        RCLCPP_INFO(node->get_logger(), "IMU stamp source: %s",
          device_time ? "device sample ticks, host-anchored" : "host read completion");
        using_sample_time = device_time;
      }
      imu_pub->publish(sample.message);
    }
    return !samples.empty();
  });

  while (rclcpp::ok() && !readers.stopped) {
    check_graph(*node, 1);
    std::this_thread::sleep_for(100ms);
  }
  return readers.failed ? 1 : 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 1;
  try {
    result = capture();
  } catch (const std::exception & e) {
    std::fprintf(stderr, "Sensor capture: %s\n", e.what());
  }
  rclcpp::shutdown();
  return result;
}
