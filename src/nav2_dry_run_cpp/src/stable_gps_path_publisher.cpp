#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <array>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav2_dry_run_msgs/msg/stable_gps_path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "ogaca_ui_core.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/time.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "tf2_ros/buffer.h"
#include "tf2/time.h"
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"

class StableGpsPathPublisher final : public rclcpp::Node {
 public:
  StableGpsPathPublisher()
      : Node("stable_gps_path_publisher"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this, false) {
    plan_topic_ = declare_parameter<std::string>("plan_topic", "/plan");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/nav2_dry_run/odometry");
    gps_topic_ = declare_parameter<std::string>("gps_topic", "/mavros/global_position/raw/fix");
    stable_plan_topic_ = declare_parameter<std::string>("stable_plan_topic", "/nav2_dry_run/stable_plan");
    stable_gps_topic_ = declare_parameter<std::string>("stable_gps_path_topic", "/nav2_dry_run/stable_gps_path");
    stable_wait_s_ = declare_parameter<double>("stable_wait_s", 0.40);
    shape_tolerance_m_ = declare_parameter<double>("shape_tolerance_m", 0.35);
    endpoint_tolerance_m_ = declare_parameter<double>("endpoint_tolerance_m", 0.35);
    length_tolerance_m_ = declare_parameter<double>("length_tolerance_m", 0.75);
    comparison_samples_ = static_cast<size_t>(std::max<int64_t>(5, declare_parameter<int64_t>("comparison_samples", 50)));
    min_plan_points_ = static_cast<size_t>(std::max<int64_t>(2, declare_parameter<int64_t>("min_plan_points", 2)));
    const double rate = std::max(1.0, declare_parameter<double>("check_rate_hz", 10.0));
    gps_max_age_s_ = std::max(0.1, declare_parameter<double>("gps_max_age_s", 1.0));
    odom_max_age_s_ = std::max(0.1, declare_parameter<double>("odom_max_age_s", 1.0));
    tf_timeout_s_ = std::max(0.01, declare_parameter<double>("tf_timeout_s", 0.15));
    gps_to_base_x_ = declare_parameter<double>("gps_to_base_x_m", 0.0);
    gps_to_base_y_ = declare_parameter<double>("gps_to_base_y_m", 0.0);
    (void)declare_parameter<double>("gps_route_rotation_deg", 0.0);
    (void)declare_parameter<bool>("gps_route_mirror_lateral", false);
    use_path_z_ = declare_parameter<bool>("use_path_z_for_altitude", false);
    if (stable_wait_s_ < 0.0) throw std::invalid_argument("stable_wait_s must be >= 0");

    auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(20)).best_effort().durability_volatile();
    auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable().durability_volatile();
    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    plan_sub_ = create_subscription<nav_msgs::msg::Path>(plan_topic_, 10,
        std::bind(&StableGpsPathPublisher::on_plan, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic_, odom_qos,
        std::bind(&StableGpsPathPublisher::on_odom, this, std::placeholders::_1));
    gps_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(gps_topic_, sensor_qos,
        std::bind(&StableGpsPathPublisher::on_gps, this, std::placeholders::_1));
    stable_plan_pub_ = create_publisher<nav_msgs::msg::Path>(stable_plan_topic_, latched_qos);
    stable_gps_pub_ = create_publisher<nav2_dry_run_msgs::msg::StableGpsPath>(stable_gps_topic_, latched_qos);
    timer_ = create_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / rate)), std::bind(&StableGpsPathPublisher::on_timer, this));
    RCLCPP_INFO(get_logger(), "Stable GPS path publisher started: plan=%s stable GPS=%s wait=%.2fs",
        plan_topic_.c_str(), stable_gps_topic_.c_str(), stable_wait_s_);
  }

 private:
  using PathPtr = nav_msgs::msg::Path::ConstSharedPtr;
  using OdomPtr = nav_msgs::msg::Odometry::ConstSharedPtr;
  using FixPtr = sensor_msgs::msg::NavSatFix::ConstSharedPtr;

  rclcpp::Time now() const { return get_clock()->now(); }

  static std::string frame_or(const std::string &frame, const char *fallback) {
    return frame.empty() ? fallback : frame;
  }

  void on_odom(OdomPtr msg) { latest_odom_ = std::move(msg); latest_odom_rx_ = now(); }
  void on_gps(FixPtr msg) {
    if (!gps_valid(*msg)) return;
    latest_gps_ = std::move(msg);
    latest_gps_rx_ = now();
  }

  void on_plan(PathPtr msg) {
    if (msg->poses.size() < min_plan_points_) return;
    const auto current = now();
    if (!candidate_) {
      candidate_ = std::make_shared<nav_msgs::msg::Path>(*msg);
      candidate_since_ = current;
      ++candidate_generation_;
      RCLCPP_INFO(get_logger(), "New plan candidate: %zu points; stability wait %.2fs",
          msg->poses.size(), stable_wait_s_);
      return;
    }
    if (plans_equivalent(*candidate_, *msg)) {
      candidate_ = std::make_shared<nav_msgs::msg::Path>(*msg);
      return;
    }
    candidate_ = std::make_shared<nav_msgs::msg::Path>(*msg);
    candidate_since_ = current;
    ++candidate_generation_;
    RCLCPP_INFO(get_logger(), "Plan materially changed: %zu points; stability timer restarted",
        msg->poses.size());
  }

  bool plans_equivalent(const nav_msgs::msg::Path &a, const nav_msgs::msg::Path &b) const {
    if (a.poses.size() < 2 || b.poses.size() < 2 ||
        frame_or(a.header.frame_id, "map") != frame_or(b.header.frame_id, "map")) return false;
    std::vector<double> ax, bx;
    ax.reserve(a.poses.size() * 2); bx.reserve(b.poses.size() * 2);
    for (const auto &pose : a.poses) { ax.push_back(pose.pose.position.x); ax.push_back(pose.pose.position.y); }
    for (const auto &pose : b.poses) { bx.push_back(pose.pose.position.x); bx.push_back(pose.pose.position.y); }
    bool equivalent = false;
    return ogaca_plans_equivalent_xy(ax.data(), a.poses.size(), bx.data(), b.poses.size(),
        comparison_samples_, shape_tolerance_m_, endpoint_tolerance_m_, length_tolerance_m_,
        &equivalent) == 0 && equivalent;
  }

  bool anchors_fresh(const rclcpp::Time &current) {
    if (!latest_odom_ || !latest_odom_rx_ || !latest_gps_ || !latest_gps_rx_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "Stable plan ready; waiting for current odometry + GPS anchor.");
      return false;
    }
    const double odom_age = (current - *latest_odom_rx_).seconds();
    const double gps_age = (current - *latest_gps_rx_).seconds();
    if (odom_age > odom_max_age_s_ || gps_age > gps_max_age_s_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Stable plan ready but anchor is stale: odom=%.2fs gps=%.2fs", odom_age, gps_age);
      return false;
    }
    return true;
  }

  std::optional<std::array<double, 3>> robot_anchor(const nav_msgs::msg::Path &plan) {
    const auto &position = latest_odom_->pose.pose.position;
    std::array<double, 3> point{position.x, position.y, position.z};
    const auto plan_frame = frame_or(plan.header.frame_id, "map");
    const auto odom_frame = frame_or(latest_odom_->header.frame_id, "odom");
    if (plan_frame == odom_frame) return point;
    try {
      // Dinleyici ayrı iş parçacığında çalışmıyor; zaman aşımlı lookupTransform her
      // seferinde boşuna bekleyip hata verir. Zaman aşımsız en son dönüşüm alınır.
      const auto transform = tf_buffer_.lookupTransform(plan_frame, odom_frame, tf2::TimePointZero);
      const auto &t = transform.transform.translation;
      const auto &q = transform.transform.rotation;
      double input[3]{point[0], point[1], point[2]};
      double output[3]{};
      if (ogaca_transform_point3d(input, t.x, t.y, t.z, q.x, q.y, q.z, q.w, output) != 0) return std::nullopt;
      return std::array<double, 3>{output[0], output[1], output[2]};
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "Stable plan ready but TF %s <- %s unavailable: %s",
          plan_frame.c_str(), odom_frame.c_str(), ex.what());
      return std::nullopt;
    }
  }

  void on_timer() {
    if (!candidate_ || !candidate_since_ || published_generation_ == candidate_generation_) return;
    const auto current = now();
    if ((current - *candidate_since_).seconds() < stable_wait_s_ || !anchors_fresh(current)) return;
    const auto anchor = robot_anchor(*candidate_);
    if (!anchor) return;
    const auto gps_path = convert_to_gps(*candidate_, *anchor, *latest_gps_);
    if (!gps_path) return;
    auto stable_path = *candidate_;
    stable_path.header.stamp = current;
    stable_plan_pub_->publish(stable_path);
    stable_gps_pub_->publish(*gps_path);
    published_generation_ = candidate_generation_;
    route_id_ = gps_path->route_id;
    RCLCPP_INFO(get_logger(), "STABLE ROUTE PUBLISHED | route_id=%u | points=%zu | length=%.2fm | topic=%s",
        gps_path->route_id, gps_path->points.size(), gps_path->total_length_m, stable_gps_topic_.c_str());
  }

  std::optional<nav2_dry_run_msgs::msg::StableGpsPath> convert_to_gps(
      const nav_msgs::msg::Path &plan, const std::array<double, 3> &anchor, const sensor_msgs::msg::NavSatFix &gps) {
    if (!gps_valid(gps)) return std::nullopt;
    nav2_dry_run_msgs::msg::StableGpsPath result;
    result.header.stamp = now();
    result.header.frame_id = "wgs84";
    result.route_id = route_id_ + 1;
    result.source_frame = frame_or(plan.header.frame_id, "map");
    std::vector<double> xy;
    xy.reserve(plan.poses.size() * 2);
    for (const auto &pose : plan.poses) { xy.push_back(pose.pose.position.x); xy.push_back(pose.pose.position.y); }
    if (ogaca_path_length_xy(xy.data(), plan.poses.size(), &result.total_length_m) != 0) return std::nullopt;

    const auto &orientation = latest_odom_->pose.pose.orientation;
    const double yaw = ogaca_yaw_from_quaternion(orientation.x, orientation.y, orientation.z, orientation.w);
    const double east = gps_to_base_x_ * std::cos(yaw) - gps_to_base_y_ * std::sin(yaw);
    const double north = gps_to_base_x_ * std::sin(yaw) + gps_to_base_y_ * std::cos(yaw);
    const double raw_origin[3]{gps.latitude, gps.longitude, gps.altitude};
    double gps_anchor[3]{};
    if (ogaca_enu_offset_to_lla(east, north, 0.0, raw_origin, gps_anchor) != 0) return std::nullopt;

    result.points.reserve(plan.poses.size());
    const auto stamp = now();
    for (const auto &pose : plan.poses) {
      const auto &p = pose.pose.position;
      const double up = use_path_z_ ? p.z - anchor[2] : 0.0;
      double lla[3]{};
      if (ogaca_enu_offset_to_lla(p.x - anchor[0], p.y - anchor[1], up, gps_anchor, lla) != 0) return std::nullopt;
      sensor_msgs::msg::NavSatFix fix;
      fix.header.stamp = stamp;
      fix.header.frame_id = "wgs84";
      fix.status = gps.status;
      fix.latitude = lla[0];
      fix.longitude = lla[1];
      fix.altitude = lla[2];
      fix.position_covariance = gps.position_covariance;
      fix.position_covariance_type = gps.position_covariance_type;
      result.points.push_back(std::move(fix));
    }
    return result;
  }

  static bool gps_valid(const sensor_msgs::msg::NavSatFix &msg) {
    return msg.status.status >= 0 && std::isfinite(msg.latitude) &&
        std::isfinite(msg.longitude) && std::isfinite(msg.altitude);
  }

  std::string plan_topic_, odom_topic_, gps_topic_, stable_plan_topic_, stable_gps_topic_;
  double stable_wait_s_{0.4}, shape_tolerance_m_{0.35}, endpoint_tolerance_m_{0.35};
  double length_tolerance_m_{0.75}, gps_max_age_s_{1.0}, odom_max_age_s_{1.0};
  double tf_timeout_s_{0.15}, gps_to_base_x_{0.0}, gps_to_base_y_{0.0};
  size_t comparison_samples_{50}, min_plan_points_{2};
  bool use_path_z_{false};
  uint64_t candidate_generation_{0}, published_generation_{UINT64_MAX};
  uint32_t route_id_{0};
  std::optional<rclcpp::Time> candidate_since_, latest_odom_rx_, latest_gps_rx_;
  std::shared_ptr<nav_msgs::msg::Path> candidate_;
  OdomPtr latest_odom_;
  FixPtr latest_gps_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr stable_plan_pub_;
  rclcpp::Publisher<nav2_dry_run_msgs::msg::StableGpsPath>::SharedPtr stable_gps_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<StableGpsPathPublisher>());
  rclcpp::shutdown();
  return 0;
}
