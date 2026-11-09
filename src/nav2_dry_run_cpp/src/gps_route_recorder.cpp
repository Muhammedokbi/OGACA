#include <chrono>
#include <cstddef>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "ogaca_ui_core.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

class GpsRouteRecorder final : public rclcpp::Node {
 public:
  GpsRouteRecorder() : Node("gps_route_recorder") {
    const auto default_base = [] {
      const char *configured = std::getenv("OGACA_ROUTE_OUTPUT");
      return configured ? std::string(configured) : std::string("gps_log.csv");
    }();
    const auto base = declare_parameter<std::string>("output_base", default_base);
    output_path_ = next_filename(base);
    output_.open(output_path_, std::ios::out | std::ios::trunc);
    if (!output_) throw std::runtime_error("cannot create route CSV: " + output_path_);
    output_ << "timestamp,lat,lon,alt_m,heading\n";
    output_.flush();

    velocity_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/mavros/global_position/raw/gps_vel", rclcpp::SensorDataQoS(),
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
          const double east = msg->twist.linear.x;
          const double north = msg->twist.linear.y;
          double speed = 0.0;
          double course = 0.0;
          bool has_course = false;
          const int status = ogaca_enu_velocity_to_speed_course(
              east, north, 0.4, &speed, &course, &has_course);
          if (status != 0) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                "Rust GPS velocity calculation failed (%d)", status);
            return;
          }
          speed_ = speed;
          course_ = has_course ? std::optional<double>(course) : std::nullopt;
        });
    fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        "/mavros/global_position/raw/fix", rclcpp::SensorDataQoS(),
        std::bind(&GpsRouteRecorder::on_fix, this, std::placeholders::_1));
    timeout_ = create_wall_timer(std::chrono::seconds(10), [this] {
      if (count_ == 0) {
        RCLCPP_ERROR(get_logger(), "No valid GPS fix received; check /mavros/global_position/raw/fix");
        rclcpp::shutdown();
      }
    });
    RCLCPP_INFO(get_logger(), "Waiting for GPS fix; recording to %s", output_path_.c_str());
  }

 private:
  static std::string next_filename(const std::string &base) {
    const std::filesystem::path path(base);
    const auto stem = path.stem().string();
    const auto extension = path.extension().string();
    const auto parent = path.parent_path();
    for (std::size_t index = 1;; ++index) {
      const auto candidate = parent / (stem + std::to_string(index) + extension);
      if (!std::filesystem::exists(candidate)) return candidate.string();
    }
  }

  void on_fix(sensor_msgs::msg::NavSatFix::ConstSharedPtr fix) {
    if (fix->status.status < 0 || std::abs(fix->latitude) < 1.0 ||
        std::abs(fix->longitude) < 1.0) return;
    if (previous_) {
      const double distance = ogaca_haversine_m(
          previous_->first, previous_->second, fix->latitude, fix->longitude);
      if (distance < 0.5) {
        ++skipped_;
        const auto now = std::chrono::steady_clock::now();
        if (now - last_notice_ > std::chrono::seconds(2)) {
          RCLCPP_INFO(get_logger(), "Waiting for 0.5 m movement (%zu fixes skipped)", skipped_);
          last_notice_ = now;
        }
        return;
      }
      total_distance_ += distance;
    }

    const auto epoch = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    output_ << std::fixed << std::setprecision(2) << epoch << ','
            << std::setprecision(7) << fix->latitude << ',' << fix->longitude
            << ",0.00," << std::setprecision(2) << course_.value_or(0.0) << '\n';
    output_.flush();
    if (!output_) {
      RCLCPP_ERROR(get_logger(), "Route CSV write failed");
      rclcpp::shutdown();
      return;
    }
    previous_ = std::pair{fix->latitude, fix->longitude};
    ++count_;
    skipped_ = 0;
    RCLCPP_INFO(get_logger(), "[%zu] %.7f, %.7f heading %.2f speed %.2f m/s total %.1f m",
        count_, fix->latitude, fix->longitude, course_.value_or(0.0), speed_, total_distance_);
  }

  std::string output_path_;
  std::ofstream output_;
  std::optional<std::pair<double, double>> previous_;
  std::optional<double> course_;
  double speed_{0.0};
  double total_distance_{0.0};
  std::size_t count_{0};
  std::size_t skipped_{0};
  std::chrono::steady_clock::time_point last_notice_{std::chrono::steady_clock::now()};
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
  rclcpp::TimerBase::SharedPtr timeout_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<GpsRouteRecorder>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("gps_route_recorder"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
