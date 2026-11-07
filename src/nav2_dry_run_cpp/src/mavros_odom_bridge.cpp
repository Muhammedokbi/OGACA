#include <array>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "nav_msgs/msg/odometry.hpp"
#include "ogaca_ui_core.h"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

class MavrosOdomBridge final : public rclcpp::Node {
 public:
  MavrosOdomBridge() : Node("mavros_odom_bridge"), broadcaster_(*this) {
    const auto input_topic = declare_parameter<std::string>("input_odom_topic", "/mavros/local_position/odom");
    const auto output_topic = declare_parameter<std::string>("output_odom_topic", "/nav2_dry_run/odometry");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    child_frame_ = declare_parameter<std::string>("output_child_frame", "nav2_base_link");
    zero_xy_ = declare_parameter<bool>("zero_xy_on_start", true);
    zero_z_ = declare_parameter<bool>("zero_z_on_start", true);
    flatten_z_ = declare_parameter<bool>("flatten_z", true);
    flatten_roll_pitch_ = declare_parameter<bool>("flatten_roll_pitch", true);
    yaw_offset_ = declare_parameter<double>("yaw_offset_deg", 0.0) * kPi / 180.0;
    source_to_base_[0] = declare_parameter<double>("source_to_base_x", 0.0);
    source_to_base_[1] = declare_parameter<double>("source_to_base_y", 0.0);
    source_to_base_[2] = declare_parameter<double>("source_to_base_z", 0.0);

    publisher_ = create_publisher<nav_msgs::msg::Odometry>(
        output_topic, rclcpp::QoS(rclcpp::KeepLast(20)).reliable().durability_volatile());
    subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        input_topic, rclcpp::QoS(rclcpp::KeepLast(20)).best_effort().durability_volatile(),
        std::bind(&MavrosOdomBridge::on_odometry, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "MAVROS odometry bridge: %s -> %s; TF %s -> %s; IMU subscription: none",
        input_topic.c_str(), output_topic.c_str(), odom_frame_.c_str(), child_frame_.c_str());
  }

 private:
  void on_odometry(nav_msgs::msg::Odometry::ConstSharedPtr message) {
    const auto &p = message->pose.pose.position;
    const auto &q = message->pose.pose.orientation;
    std::array<double, 7> source{p.x, p.y, p.z, q.x, q.y, q.z, q.w};
    for (const auto value : source) {
      if (!std::isfinite(value)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Ignoring MAVROS odometry with non-finite pose.");
        return;
      }
    }
    if (!origin_) {
      origin_ = std::array<double, 3>{p.x, p.y, p.z};
      RCLCPP_INFO(get_logger(), "RTK/MAVROS local origin captured: x=%.3f, y=%.3f, z=%.3f", p.x, p.y, p.z);
    }
    std::array<double, 7> transformed{};
    if (ogaca_mavros_odom_pose(source.data(), origin_->data(), zero_xy_, zero_z_,
        yaw_offset_, source_to_base_.data(), flatten_z_, flatten_roll_pitch_, transformed.data()) != 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Rust odometry pose transform rejected input.");
      return;
    }

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = message->header.stamp;
    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = child_frame_;
    transform.transform.translation.x = transformed[0];
    transform.transform.translation.y = transformed[1];
    transform.transform.translation.z = transformed[2];
    transform.transform.rotation.x = transformed[3];
    transform.transform.rotation.y = transformed[4];
    transform.transform.rotation.z = transformed[5];
    transform.transform.rotation.w = transformed[6];
    broadcaster_.sendTransform(transform);

    nav_msgs::msg::Odometry output;
    output.header.stamp = message->header.stamp;
    output.header.frame_id = odom_frame_;
    output.child_frame_id = child_frame_;
    output.pose.pose.position.x = transformed[0];
    output.pose.pose.position.y = transformed[1];
    output.pose.pose.position.z = transformed[2];
    output.pose.pose.orientation.x = transformed[3];
    output.pose.pose.orientation.y = transformed[4];
    output.pose.pose.orientation.z = transformed[5];
    output.pose.pose.orientation.w = transformed[6];
    output.pose.covariance = message->pose.covariance;
    output.twist.twist = message->twist.twist;
    output.twist.covariance = message->twist.covariance;
    if (flatten_z_) {
      output.twist.twist.linear.z = 0.0;
      output.twist.twist.angular.x = 0.0;
      output.twist.twist.angular.y = 0.0;
    }
    publisher_->publish(output);
  }

  static constexpr double kPi = 3.14159265358979323846;
  std::string odom_frame_, child_frame_;
  bool zero_xy_{true}, zero_z_{true}, flatten_z_{true}, flatten_roll_pitch_{true};
  double yaw_offset_{0.0};
  std::array<double, 3> source_to_base_{};
  std::optional<std::array<double, 3>> origin_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MavrosOdomBridge>());
  rclcpp::shutdown();
  return 0;
}
