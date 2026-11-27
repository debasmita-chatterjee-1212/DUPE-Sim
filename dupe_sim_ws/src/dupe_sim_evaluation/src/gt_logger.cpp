// DUPE-Sim ground-truth logger.
//
// Writes one CSV row per ground-truth odometry message (50 Hz) with the robot's true 3D
// pose (incl. roll and pitch), its wheel odometry, the active command, the odometry drift
// and a longitudinal slip estimate. Evaluator-side tool: it reads ground truth, which no
// robot-facing node is allowed to do.
//
// Parameters: robot (ugv_01), output (CSV path; empty = ~/dupe_sim_logs/run_<time>.csv)

#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct Rpy
{
  double roll;
  double pitch;
  double yaw;
};

Rpy to_rpy(const geometry_msgs::msg::Quaternion & q)
{
  Rpy r{};
  const double sinr = 2.0 * (q.w * q.x + q.y * q.z);
  const double cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  r.roll = std::atan2(sinr, cosr);
  const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
  r.pitch = std::abs(sinp) >= 1.0 ? std::copysign(M_PI / 2.0, sinp) : std::asin(sinp);
  const double siny = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  r.yaw = std::atan2(siny, cosy);
  return r;
}

std::string default_path()
{
  const char * home = std::getenv("HOME");
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
  localtime_r(&now, &tm);
  std::ostringstream ss;
  ss << (home ? home : ".") << "/dupe_sim_logs/run_" << std::put_time(&tm, "%Y%m%d_%H%M%S")
     << ".csv";
  return ss.str();
}

}  // namespace

class GroundTruthLogger : public rclcpp::Node
{
public:
  GroundTruthLogger()
  : Node("gt_logger")
  {
    const std::string robot = declare_parameter<std::string>("robot", "ugv_01");
    std::string path = declare_parameter<std::string>("output", "");
    if (path.empty()) {
      path = default_path();
    }
    const auto parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) {
      std::filesystem::create_directories(parent);
    }
    out_.open(path);
    if (!out_) {
      throw std::runtime_error("cannot open " + path);
    }
    out_ << "t,gt_x,gt_y,gt_z,gt_roll,gt_pitch,gt_yaw,gt_vx,gt_wz,"
            "odom_x,odom_y,odom_yaw,odom_vx,cmd_v,cmd_w,odom_err_xy,slip_long\n";
    out_ << std::fixed << std::setprecision(5);
    RCLCPP_INFO(get_logger(), "logging '%s' to %s", robot.c_str(), path.c_str());

    const auto sensor_qos = rclcpp::SensorDataQoS();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/" + robot + "/odom", sensor_qos,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        odom_ = *msg;
        have_odom_ = true;
      });
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/" + robot + "/cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {cmd_ = *msg;});
    gt_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/dupe_sim/ground_truth/" + robot + "/odom", sensor_qos,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {on_ground_truth(*msg);});
  }

  ~GroundTruthLogger() override
  {
    out_.flush();
    RCLCPP_INFO(get_logger(), "wrote %zu rows", rows_);
  }

private:
  void on_ground_truth(const nav_msgs::msg::Odometry & gt)
  {
    const auto & p = gt.pose.pose.position;
    const Rpy r = to_rpy(gt.pose.pose.orientation);
    if (!have_origin_) {
      // Wheel odometry starts at (0, 0) where the robot spawned; align the two frames.
      x0_ = p.x;
      y0_ = p.y;
      have_origin_ = true;
    }

    double ox = kNaN, oy = kNaN, oyaw = kNaN, ovx = kNaN, err = kNaN;
    if (have_odom_) {
      ox = odom_.pose.pose.position.x;
      oy = odom_.pose.pose.position.y;
      oyaw = to_rpy(odom_.pose.pose.orientation).yaw;
      ovx = odom_.twist.twist.linear.x;
      err = std::hypot(ox - (p.x - x0_), oy - (p.y - y0_));
    }

    // Longitudinal slip against the command: 0 = no slip, 1 = wheels spin without moving.
    // Includes acceleration transients; meaningful during constant-command segments.
    const double v_cmd = cmd_.linear.x;
    const double slip = std::abs(v_cmd) > 0.05 ? 1.0 - gt.twist.twist.linear.x / v_cmd : kNaN;

    out_ << rclcpp::Time(gt.header.stamp).seconds() << ',' << p.x << ',' << p.y << ',' << p.z
         << ',' << r.roll << ',' << r.pitch << ',' << r.yaw << ','
         << gt.twist.twist.linear.x << ',' << gt.twist.twist.angular.z << ','
         << ox << ',' << oy << ',' << oyaw << ',' << ovx << ','
         << v_cmd << ',' << cmd_.angular.z << ',' << err << ',' << slip << '\n';
    if (++rows_ % 50 == 0) {
      out_.flush();
    }
  }

  std::ofstream out_;
  size_t rows_{0};
  nav_msgs::msg::Odometry odom_;
  geometry_msgs::msg::Twist cmd_;
  bool have_odom_{false};
  bool have_origin_{false};
  double x0_{0.0};
  double y0_{0.0};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gt_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundTruthLogger>());
  rclcpp::shutdown();
  return 0;
}
