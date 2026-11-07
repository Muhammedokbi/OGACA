#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <utility>

#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

class RemainingPlanPublisher final : public rclcpp::Node {
 public:
  RemainingPlanPublisher() : Node("nav2_remaining_plan") {
    const auto plan_topic = declare_parameter<std::string>("plan_topic", "/plan");
    const auto odom_topic = declare_parameter<std::string>(
        "odom_topic", "/nav2_dry_run/odometry");
    const auto output_topic = declare_parameter<std::string>(
        "output_topic", "/nav2_dry_run/plan_remaining");
    const double publish_rate =
        std::max(1.0, declare_parameter<double>("publish_rate_hz", 5.0));
    keep_behind_m_ = declare_parameter<double>("keep_behind_m", 0.15);
    goal_clear_distance_m_ =
        declare_parameter<double>("goal_clear_distance_m", 0.30);

    const auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(10))
                                  .reliable()
                                  .durability_volatile();
    plan_subscription_ = create_subscription<nav_msgs::msg::Path>(
        plan_topic, 10,
        std::bind(&RemainingPlanPublisher::on_plan, this,
                  std::placeholders::_1));
    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, reliable_qos,
        std::bind(&RemainingPlanPublisher::on_odometry, this,
                  std::placeholders::_1));
    publisher_ = create_publisher<nav_msgs::msg::Path>(output_topic, 10);
    const auto timer_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / publish_rate));
    timer_ = create_timer(
        timer_period,
        std::bind(&RemainingPlanPublisher::publish_remaining, this));

    RCLCPP_INFO(get_logger(), "Remaining-plan publisher: %s -> %s",
                plan_topic.c_str(), output_topic.c_str());
  }

 private:
  void on_plan(nav_msgs::msg::Path::SharedPtr message) {
    latest_plan_ = std::move(message);
    last_closest_index_ = 0;
  }

  void on_odometry(nav_msgs::msg::Odometry::SharedPtr message) {
    latest_odometry_ = std::move(message);
  }

  void publish_remaining() {
    if (!latest_plan_) return;
    nav_msgs::msg::Path output;
    output.header = latest_plan_->header;
    output.header.stamp = get_clock()->now();
    const auto &poses = latest_plan_->poses;
    if (poses.empty()) {
      publisher_->publish(output);
      return;
    }
    if (!latest_odometry_) {
      output.poses = poses;
      publisher_->publish(output);
      return;
    }

    const double robot_x = latest_odometry_->pose.pose.position.x;
    const double robot_y = latest_odometry_->pose.pose.position.y;
    const size_t search_start = last_closest_index_ > 8
                                    ? last_closest_index_ - 8
                                    : 0;
    size_t best_index = search_start;
    double best_distance_squared = std::numeric_limits<double>::infinity();
    for (size_t i = search_start; i < poses.size(); ++i) {
      const auto &position = poses[i].pose.position;
      const double dx = position.x - robot_x;
      const double dy = position.y - robot_y;
      const double distance_squared = dx * dx + dy * dy;
      if (distance_squared < best_distance_squared) {
        best_distance_squared = distance_squared;
        best_index = i;
      }
    }
    last_closest_index_ = std::max(last_closest_index_, best_index);

    const auto &goal = poses.back().pose.position;
    if (std::hypot(goal.x - robot_x, goal.y - robot_y) <=
        goal_clear_distance_m_) {
      publisher_->publish(output);
      return;
    }

    size_t start_index = last_closest_index_;
    double accumulated = 0.0;
    while (start_index > 0 && accumulated < keep_behind_m_) {
      const auto &a = poses[start_index].pose.position;
      const auto &b = poses[start_index - 1].pose.position;
      accumulated += std::hypot(a.x - b.x, a.y - b.y);
      --start_index;
    }
    output.poses.assign(poses.begin() + start_index, poses.end());
    publisher_->publish(output);
  }

  double keep_behind_m_{0.15};
  double goal_clear_distance_m_{0.30};
  size_t last_closest_index_{0};
  nav_msgs::msg::Path::SharedPtr latest_plan_;
  nav_msgs::msg::Odometry::SharedPtr latest_odometry_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RemainingPlanPublisher>());
  rclcpp::shutdown();
  return 0;
}
