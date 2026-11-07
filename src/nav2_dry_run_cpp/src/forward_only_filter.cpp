#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "ogaca_ui_core.h"
#include "rclcpp/rclcpp.hpp"

class ForwardOnlyFilter final : public rclcpp::Node {
 public:
  ForwardOnlyFilter() : Node("nav2_forward_only_filter") {
    const auto input_topic = declare_parameter<std::string>(
        "input_topic", "/nav2_dry_run/cmd_vel_unfiltered");
    const auto output_topic = declare_parameter<std::string>(
        "output_topic", "/nav2_dry_run/cmd_vel_raw");
    minimum_turning_radius_m_ = std::max(
        0.01, declare_parameter<double>("minimum_turning_radius_m", 1.8));

    publisher_ = create_publisher<geometry_msgs::msg::Twist>(output_topic, 20);
    subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        input_topic, 20,
        std::bind(&ForwardOnlyFilter::on_command, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "FORWARD ONLY FILTER: %s -> %s, Rmin=%.2fm",
                input_topic.c_str(), output_topic.c_str(),
                minimum_turning_radius_m_);
  }

 private:
  void on_command(const geometry_msgs::msg::Twist::SharedPtr message) {
    auto output = *message;
    const double requested_yaw_rate = message->angular.z;
    double filtered[2]{};
    if (ogaca_filter_forward_command(message->linear.x, requested_yaw_rate,
                                     minimum_turning_radius_m_, filtered) != 0) {
      RCLCPP_ERROR(get_logger(), "Rust velocity filter call failed.");
      return;
    }
    output.linear.x = filtered[0];
    output.angular.z = filtered[1];
    if (message->linear.x < -1.0e-4) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Negatif linear.x engellendi.");
    }
    if (output.linear.x > 1.0e-4 &&
        std::abs(requested_yaw_rate) >
            output.linear.x / minimum_turning_radius_m_ + 1.0e-6) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "Yaw rate Rmin=%.2fm sinirina clamp edildi.",
          minimum_turning_radius_m_);
    }
    publisher_->publish(output);
  }

  double minimum_turning_radius_m_{1.8};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ForwardOnlyFilter>());
  rclcpp::shutdown();
  return 0;
}
