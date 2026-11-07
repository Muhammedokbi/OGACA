#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "ogaca_ui_core.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class CommandReporter final : public rclcpp::Node {
 public:
  CommandReporter() : Node("nav2_command_reporter") {
    input_topic_ = declare_parameter<std::string>(
        "input_topic", "/nav2_dry_run/cmd_vel");
    fallback_input_topic_ = declare_parameter<std::string>(
        "fallback_input_topic", "/nav2_dry_run/cmd_vel_raw");
    const auto instruction_topic = declare_parameter<std::string>(
        "instruction_topic", "/nav2_dry_run/instruction");
    const auto plan_topic = declare_parameter<std::string>("plan_topic", "/plan");
    const auto summary_topic = declare_parameter<std::string>(
        "plan_summary_topic", "/nav2_dry_run/plan_summary");
    wheelbase_m_ = declare_parameter<double>("wheelbase_m", 1.74);
    const double rate = declare_parameter<double>("report_rate_hz", 2.0);
    stale_timeout_s_ = declare_parameter<double>("stale_timeout_s", 1.0);
    linear_deadband_mps_ =
        declare_parameter<double>("linear_deadband_mps", 0.01);
    angular_deadband_radps_ =
        declare_parameter<double>("angular_deadband_radps", 0.01);
    if (wheelbase_m_ <= 0.0) throw std::invalid_argument("wheelbase_m must be greater than zero");
    if (rate <= 0.0) throw std::invalid_argument("report_rate_hz must be greater than zero");

    instruction_publisher_ =
        create_publisher<std_msgs::msg::String>(instruction_topic, 10);
    summary_publisher_ = create_publisher<std_msgs::msg::String>(summary_topic, 10);
    primary_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        input_topic_, 20,
        std::bind(&CommandReporter::on_primary_command, this,
                  std::placeholders::_1));
    fallback_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        fallback_input_topic_, 20,
        std::bind(&CommandReporter::on_fallback_command, this,
                  std::placeholders::_1));
    plan_subscription_ = create_subscription<nav_msgs::msg::Path>(
        plan_topic, 10,
        std::bind(&CommandReporter::on_plan, this, std::placeholders::_1));
    timer_ = create_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / rate)),
        std::bind(&CommandReporter::report, this));
    RCLCPP_INFO(get_logger(),
                "Nav2 dry-run command reporter started. Primary: %s; raw fallback: %s; wheelbase: %.3f m. Does not publish Twist.",
                input_topic_.c_str(), fallback_input_topic_.c_str(), wheelbase_m_);
  }

 private:
  using TwistPtr = geometry_msgs::msg::Twist::SharedPtr;
  using Timestamp = rclcpp::Time;

  void on_primary_command(TwistPtr message) {
    latest_command_ = std::move(message);
    latest_command_time_ = get_clock()->now();
  }
  void on_fallback_command(TwistPtr message) {
    latest_fallback_command_ = std::move(message);
    latest_fallback_time_ = get_clock()->now();
  }

  struct SelectedCommand {
    TwistPtr command;
    Timestamp timestamp;
    const char *source;
  };

  std::optional<SelectedCommand> select_fresh_command() const {
    const auto now = get_clock()->now();
    if (latest_command_ && latest_command_time_ &&
        (now - *latest_command_time_).seconds() <= stale_timeout_s_) {
      return SelectedCommand{latest_command_, *latest_command_time_, "SMOOTHED"};
    }
    if (latest_fallback_command_ && latest_fallback_time_ &&
        (now - *latest_fallback_time_).seconds() <= stale_timeout_s_) {
      return SelectedCommand{latest_fallback_command_, *latest_fallback_time_, "RAW_FALLBACK"};
    }
    return std::nullopt;
  }

  void report() {
    const auto selected = select_fresh_command();
    if (!selected) {
      const bool ever_received = latest_command_time_.has_value() || latest_fallback_time_.has_value();
      const std::string text = ever_received
          ? "DUR | Yeni Nav2 komutu yok; araç duruyor."
          : "NAV2 KOMUTU BEKLENİYOR | Araç komutu üretilmedi.";
      publish_instruction(text);
      return;
    }

    const double v = selected->command->linear.x;
    const double w = selected->command->angular.z;
    const bool v_zero = std::abs(v) < linear_deadband_mps_;
    const bool w_zero = std::abs(w) < angular_deadband_radps_;
    if (v_zero && w_zero) {
      publish_instruction("DUR | Hız: 0.00 m/s | Direksiyon: 0.0°");
      return;
    }
    if (v_zero && !w_zero) {
      const std::string side = w > 0.0 ? "SOLA" : "SAĞA";
      std::ostringstream text;
      text << "GEÇERSİZ ACKERMANN İSTEĞİ | Yerinde " << side
           << " dönme | Yaw hızı: " << std::fixed << std::setprecision(1)
           << radians_to_degrees(w) << "°/s | Araç yerinde dönememeli.";
      publish_instruction(text.str());
      return;
    }

    const std::string motion = v > 0.0 ? "İLERİ" : "GERİ";
    const double speed = std::abs(v);
    if (w_zero) {
      std::ostringstream text;
      text << motion << " DÜZ | Hız: " << std::fixed << std::setprecision(2)
           << speed << " m/s | Direksiyon: 0.0° | Dönüş yarıçapı: sonsuz";
      publish_instruction(text.str());
      return;
    }

    const double steering_deg = std::atan(wheelbase_m_ * w / v) * 180.0 / kPi;
    const double turn_radius = std::abs(v / w);
    const std::string steering_side = steering_deg > 0.0 ? "SOLA" : "SAĞA";
    const std::string yaw_side = w > 0.0 ? "SOLA" : "SAĞA";
    std::ostringstream text;
    text << motion << " | Hız: " << std::fixed << std::setprecision(2) << speed
         << " m/s | Direksiyon: " << steering_side << ' ' << std::setprecision(1)
         << std::abs(steering_deg) << "° | Araç yönelimi: " << yaw_side << ' '
         << std::abs(radians_to_degrees(w)) << "°/s | Dönüş yarıçapı: "
         << std::setprecision(2) << turn_radius << " m";
    publish_instruction(text.str());
  }

  static double radians_to_degrees(double value) { return value * 180.0 / kPi; }

  void publish_instruction(const std::string &text) {
    std_msgs::msg::String message;
    message.data = text;
    instruction_publisher_->publish(message);
    if (text != last_instruction_) {
      RCLCPP_INFO(get_logger(), "%s", text.c_str());
      last_instruction_ = text;
    }
  }

  void on_plan(const nav_msgs::msg::Path::SharedPtr message) {
    const auto &poses = message->poses;
    if (poses.size() < 2) {
      std::ostringstream summary;
      summary << "PLAN | Frame: " << message->header.frame_id << " | Nokta sayısı: "
              << poses.size() << " | Yetersiz plan verisi";
      publish_summary(summary.str());
      return;
    }

    std::vector<double> packed_poses;
    packed_poses.reserve(poses.size() * 6);
    for (const auto &stamped_pose : poses) {
      const auto &pose = stamped_pose.pose;
      packed_poses.insert(packed_poses.end(), {
          pose.position.x, pose.position.y, pose.orientation.x,
          pose.orientation.y, pose.orientation.z, pose.orientation.w});
    }
    double metrics[4]{};
    if (ogaca_path_summary_metrics(packed_poses.data(), poses.size(), metrics) != 0) {
      RCLCPP_ERROR(get_logger(), "Rust plan metrics call failed.");
      return;
    }
    const auto &start = poses.front().pose.position;
    const auto &goal = poses.back().pose.position;
    std::ostringstream summary;
    summary << "PLAN | Frame: " << message->header.frame_id << " | Uzunluk: "
            << std::fixed << std::setprecision(2) << metrics[0] << " m | Nokta: "
            << poses.size() << " | İleri segment: " << static_cast<size_t>(metrics[1])
            << " | Geri segment: " << static_cast<size_t>(metrics[2]) << " | Yön değişimi: "
            << static_cast<size_t>(metrics[3]) << " | Başlangıç: (" << start.x << ", " << start.y
            << ") | Hedef: (" << goal.x << ", " << goal.y << ')';
    publish_summary(summary.str());
  }

  void publish_summary(const std::string &text) {
    std_msgs::msg::String message;
    message.data = text;
    summary_publisher_->publish(message);
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  std::string input_topic_;
  std::string fallback_input_topic_;
  double wheelbase_m_{1.74};
  double stale_timeout_s_{1.0};
  double linear_deadband_mps_{0.01};
  double angular_deadband_radps_{0.01};
  TwistPtr latest_command_;
  TwistPtr latest_fallback_command_;
  std::optional<Timestamp> latest_command_time_;
  std::optional<Timestamp> latest_fallback_time_;
  std::string last_instruction_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr instruction_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr summary_publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr primary_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr fallback_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CommandReporter>());
  rclcpp::shutdown();
  return 0;
}
