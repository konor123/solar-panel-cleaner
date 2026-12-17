#include <chrono>
#include <exception>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "spc_bringup/monitor.hpp"

namespace spc_bringup
{

class ShadowMonitor : public rclcpp::Node
{
public:
  explicit ShadowMonitor(const rclcpp::NodeOptions & options)
  : Node("spc_shadow_monitor", options)
  {
    watch_sensor<sensor_msgs::msg::Image>("/camera/cam1/image_raw", 1);
    watch_sensor<sensor_msgs::msg::Image>("/camera/sync/cam2/image_raw", 1);
    watch_sensor<sensor_msgs::msg::Imu>("/imu/data", 10);
    watch_tf("/tf", rclcpp::QoS(100).best_effort(), false);
    watch_tf("/tf_static", rclcpp::QoS(100).transient_local().reliable(), true);
    // Also detect live writers whose volatile QoS cannot deliver retained transforms.
    watch_tf("/tf_static", rclcpp::QoS(100).best_effort().durability_volatile(), true);
    report_ = create_wall_timer(std::chrono::seconds(5), [this]() {report();});
  }

private:
  struct Sensor
  {
    rclcpp::SubscriptionBase::SharedPtr subscription;
    Reception reception;
  };

  template<class Message>
  void watch_sensor(const std::string & topic, size_t depth)
  {
    const size_t index = sensors_.size();
    auto sub = create_subscription<Message>(
      topic, rclcpp::QoS(depth).best_effort().durability_volatile(),
      [this, index](typename Message::ConstSharedPtr) {
        sensors_[index].reception.record(Reception::Clock::now());
      });
    sensors_.push_back({sub, Reception(Reception::Clock::now())});
  }

  void watch_tf(const std::string & topic, const rclcpp::QoS & qos, bool is_static)
  {
    using TF = tf2_msgs::msg::TFMessage;
    tf_.push_back(create_subscription<TF>(
      topic, qos,
      [this, is_static](TF::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        const auto & gid = info.get_rmw_message_info().publisher_gid.data;
        const TfOwners::Gid publisher(std::begin(gid), std::end(gid));
        for (const auto & transform : msg->transforms) {
          owners_.observe(
            transform.header.frame_id, transform.child_frame_id, is_static, publisher);
        }
      }));
  }

  void report()
  {
    const auto now = Reception::Clock::now();
    for (const auto & sensor : sensors_) {
      const auto topic = sensor.subscription->get_topic_name();
      const auto pubs = get_publishers_info_by_topic(topic);
      const auto & rx = sensor.reception;
      const auto qos = sensor.subscription->get_actual_qos();
      const char * status = "unknown";
      if (pubs.size() == 1) {
        const auto result = rclcpp::qos_check_compatible(pubs.front().qos_profile(), qos);
        if (result.compatibility == rclcpp::QoSCompatibility::Ok &&
          sensor.subscription->get_publisher_count() == 1) {
          status = "compatible";
        } else if (result.compatibility == rclcpp::QoSCompatibility::Error) {
          status = "incompatible";
        }
      }
      RCLCPP_INFO(
        get_logger(), "%s publishers=%zu qos=%s samples=%llu rx_hz=%.2f max_gap_s=%.4f",
        topic, pubs.size(), status, static_cast<unsigned long long>(rx.count()),
        rx.hz(now), rx.max_gap_s(now));
    }
    const auto missing = owners_.missing();
    if (!missing.empty()) {
      RCLCPP_WARN(get_logger(), "TF not yet observed: %s", missing.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "All expected TF edges observed");
    }
  }

  TfOwners owners_;
  std::vector<Sensor> sensors_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> tf_;
  rclcpp::TimerBase::SharedPtr report_;
};

}  // namespace spc_bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::NodeOptions options;
    options.start_parameter_services(false).start_parameter_event_publisher(false);
    rclcpp::spin(std::make_shared<spc_bringup::ShadowMonitor>(options));
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("spc_shadow_monitor"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
