// DUPE-Sim topic rate checker (C++, no deserialisation).
//
// Counts messages on any topic for a fixed wall-clock duration and reports rate, largest
// gap and bandwidth. Unlike `ros2 topic hz` (Python), it keeps up with large point clouds,
// so it measures what the bridge actually delivers.
//
//   ros2 run dupe_sim_evaluation topic_rate --ros-args
//     -p topic:=/ugv_01/scan/points -p type:=sensor_msgs/msg/PointCloud2 -p duration:=20.0

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialized_message.hpp"

class TopicRate : public rclcpp::Node
{
public:
  TopicRate()
  : Node("topic_rate")
  {
    topic_ = declare_parameter<std::string>("topic", "/ugv_01/scan/points");
    const std::string type = declare_parameter<std::string>("type", "sensor_msgs/msg/PointCloud2");
    const double duration = declare_parameter<double>("duration", 20.0);

    sub_ = create_generic_subscription(
      topic_, type, rclcpp::SensorDataQoS(),
      [this](std::shared_ptr<rclcpp::SerializedMessage> msg) {
        const auto now = std::chrono::steady_clock::now();
        if (count_ == 0) {
          first_ = now;
        } else {
          max_gap_ = std::max(max_gap_, std::chrono::duration<double>(now - last_).count());
        }
        last_ = now;
        ++count_;
        bytes_ += msg->size();
      });

    RCLCPP_INFO(get_logger(), "listening on %s (%s) for %.0f s", topic_.c_str(), type.c_str(),
      duration);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(duration), [this]() {
        report();
        rclcpp::shutdown();
      });
  }

private:
  void report()
  {
    if (count_ < 2) {
      RCLCPP_ERROR(get_logger(), "received %zu messages on %s", count_, topic_.c_str());
      return;
    }
    const double span = std::chrono::duration<double>(last_ - first_).count();
    RCLCPP_INFO(get_logger(),
      "%s: %zu msgs, %.2f Hz, max gap %.3f s, %.1f MB/s, %.0f kB/msg",
      topic_.c_str(), count_, (count_ - 1) / span, max_gap_, bytes_ / span / 1e6,
      static_cast<double>(bytes_) / count_ / 1e3);
  }

  std::string topic_;
  size_t count_{0};
  size_t bytes_{0};
  double max_gap_{0.0};
  std::chrono::steady_clock::time_point first_;
  std::chrono::steady_clock::time_point last_;
  rclcpp::GenericSubscription::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TopicRate>());
  return 0;
}
