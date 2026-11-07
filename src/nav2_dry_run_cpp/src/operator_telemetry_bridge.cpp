#include <cmath>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "nav2_dry_run_msgs/msg/stable_gps_path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

class OperatorTelemetryBridge final : public rclcpp::Node {
 public:
  OperatorTelemetryBridge() : Node("ogaca_operator_telemetry") {
    const char *root_env = std::getenv("OGACA_ROOT");
    const auto default_path = std::filesystem::path(root_env ? root_env : ".") /
        "arayuz" / "ros_telemetry.csv";
    output_path_ = declare_parameter<std::string>("output_file", default_path.string());
    gps_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        "/mavros/global_position/raw/fix", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
          if (msg->status.status < 0 || !std::isfinite(msg->latitude) ||
              !std::isfinite(msg->longitude) || !std::isfinite(msg->altitude)) return;
          gps_ = {msg->latitude, msg->longitude, msg->altitude};
          have_gps_ = true;
        });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/nav2_dry_run/odometry", rclcpp::QoS(10).reliable(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          const auto &q = msg->pose.pose.orientation;
          const double yaw = std::atan2(2.0 * (q.w*q.z + q.x*q.y),
              1.0 - 2.0 * (q.y*q.y + q.z*q.z));
          heading_deg_ = std::fmod(90.0 - yaw * 180.0 / kPi + 720.0, 360.0);
          have_heading_ = std::isfinite(heading_deg_);
        });
    stable_sub_ = create_subscription<nav2_dry_run_msgs::msg::StableGpsPath>(
        "/nav2_dry_run/stable_gps_path", rclcpp::QoS(1).reliable().transient_local(),
        [this](nav2_dry_run_msgs::msg::StableGpsPath::ConstSharedPtr msg) {
          stable_.clear();
          for (const auto &point : msg->points) {
            if (std::isfinite(point.latitude) && std::isfinite(point.longitude))
              stable_.push_back({point.latitude, point.longitude, std::isfinite(point.altitude) ? point.altitude : 0.0});
          }
        });
    escape_sub_ = create_subscription<nav2_dry_run_msgs::msg::StableGpsPath>(
        "/nav2_avoidance/escape_gps_path", rclcpp::QoS(1).reliable().transient_local(),
        [this](nav2_dry_run_msgs::msg::StableGpsPath::ConstSharedPtr msg) {
          escape_.clear();
          for (const auto &point : msg->points) {
            if (std::isfinite(point.latitude) && std::isfinite(point.longitude))
              escape_.push_back({point.latitude, point.longitude, std::isfinite(point.altitude) ? point.altitude : 0.0});
          }
        });
    nav_state_sub_ = create_subscription<std_msgs::msg::String>("/nav2_avoidance/state", 10,
        [this](std_msgs::msg::String::ConstSharedPtr msg) { nav_state_ = clean(msg->data); });
    safety_state_sub_ = create_subscription<std_msgs::msg::String>("/guvenlik/durum", 10,
        [this](std_msgs::msg::String::ConstSharedPtr msg) { safety_state_ = clean(msg->data); });
    stop_sub_ = create_subscription<std_msgs::msg::Bool>("/guvenlik/dur", 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr msg) { safety_stop_ = msg->data; });
    timer_ = create_wall_timer(std::chrono::milliseconds(250),
        std::bind(&OperatorTelemetryBridge::write_snapshot, this));
    RCLCPP_INFO(get_logger(), "Read-only operator telemetry bridge writing %s", output_path_.c_str());
  }

 private:
  struct GpsPoint { double lat, lon, alt; };
  static constexpr double kPi = 3.14159265358979323846;
  static std::string clean(std::string text) {
    for (char &c : text) if (c == ',' || c == '\n' || c == '\r') c = ' ';
    return text;
  }
  void write_snapshot() {
    const std::filesystem::path path(output_path_);
    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    const auto temporary = path.string() + ".tmp";
    {
      std::ofstream out(temporary, std::ios::trunc);
      if (!out) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cannot write telemetry snapshot: %s", temporary.c_str());
        return;
      }
      out.precision(12);
      out << "M," << have_gps_ << ',' << (have_gps_ ? gps_.lat : 0.0) << ','
          << (have_gps_ ? gps_.lon : 0.0) << ',' << (have_gps_ ? gps_.alt : 0.0) << ','
          << (have_heading_ ? heading_deg_ : -1.0) << ',' << nav_state_ << ','
          << safety_state_ << ',' << safety_stop_ << '\n';
      for (const auto &point : stable_) out << "S," << point.lat << ',' << point.lon << ',' << point.alt << '\n';
      for (const auto &point : escape_) out << "E," << point.lat << ',' << point.lon << ',' << point.alt << '\n';
      out.flush();
      if (!out) return;
    }
    std::filesystem::rename(temporary, path, error);
    if (error) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Cannot publish telemetry snapshot: %s", error.message().c_str());
  }

  std::string output_path_, nav_state_{"WAITING"}, safety_state_{"VERI_YOK"};
  GpsPoint gps_{};
  bool have_gps_{false}, have_heading_{false}, safety_stop_{true};
  double heading_deg_{-1.0};
  std::vector<GpsPoint> stable_, escape_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav2_dry_run_msgs::msg::StableGpsPath>::SharedPtr stable_sub_, escape_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr nav_state_sub_, safety_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OperatorTelemetryBridge>());
  rclcpp::shutdown();
  return 0;
}
