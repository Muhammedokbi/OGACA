#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <cctype>
#include <vector>

#include "action_msgs/msg/goal_status.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ogaca_ui_core.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

namespace {
using Navigate = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Navigate>;

double number(std::string value) {
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) throw std::invalid_argument("gecersiz sayi: " + value);
  const auto last = value.find_last_not_of(" \t\r\n");
  value = value.substr(first, last - first + 1);
  std::replace(value.begin(), value.end(), ',', '.');
  std::size_t used = 0;
  const double result = std::stod(value, &used);
  if (used != value.size() || !std::isfinite(result)) throw std::invalid_argument("gecersiz sayi: " + value);
  return result;
}

double angle(std::string value) {
  std::replace(value.begin(), value.end(), ',', '.');
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (value.size() >= 3 && value.substr(value.size() - 3) == "deg")
    return number(value.substr(0, value.size() - 3)) * 3.14159265358979323846 / 180.0;
  if (value.size() >= 3 && value.substr(value.size() - 3) == "rad")
    return number(value.substr(0, value.size() - 3));
  return number(value);
}

std::vector<std::string> fields(const std::string &row) {
  std::vector<std::string> result;
  std::stringstream input(row);
  std::string field;
  while (std::getline(input, field, ',')) result.push_back(field);
  return result;
}

std::pair<double, double> last_csv_point(const std::string &path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("CSV acilamadi: " + path);
  std::string row;
  std::getline(file, row);  // header
  std::pair<double, double> last{};
  bool found = false;
  while (std::getline(file, row)) {
    const auto columns = fields(row);
    try {
      const auto lat = number(columns.at(columns.size() >= 5 ? 1 : 0));
      const auto lon = number(columns.at(columns.size() >= 5 ? 2 : 1));
      if (std::abs(lat) < 1.0 || std::abs(lon) < 1.0) continue;
      last = {lat, lon};
      found = true;
    } catch (const std::exception &) {
      continue;
    }
  }
  if (!found) throw std::runtime_error("CSV icinde gecerli GPS noktasi yok: " + path);
  return last;
}

class GoalClient final : public rclcpp::Node {
 public:
  GoalClient() : Node("navgoal_client") {
    client_ = rclcpp_action::create_client<Navigate>(this, "/navigate_to_pose");
  }

  int send(double x, double y, double yaw) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (rclcpp::ok() && !client_->wait_for_action_server(std::chrono::milliseconds(250))) {
      if (std::chrono::steady_clock::now() >= deadline) {
        std::cerr << "HATA: /navigate_to_pose bulunamadi. Nav2 aktif olmali.\n";
        return 2;
      }
    }
    Navigate::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.position.z = 0.0;
    double quaternion[4]{};
    if (ogaca_quaternion_from_yaw(yaw, quaternion) != 0) return 4;
    goal.pose.pose.orientation.x = quaternion[0];
    goal.pose.pose.orientation.y = quaternion[1];
    goal.pose.pose.orientation.z = quaternion[2];
    goal.pose.pose.orientation.w = quaternion[3];
    std::cout << "GOAL -> frame=map | x=" << x << " | y=" << y << " | theta=" << yaw << " rad\n";

    auto last_feedback = std::chrono::steady_clock::time_point{};
    rclcpp_action::Client<Navigate>::SendGoalOptions options;
    options.feedback_callback = [&last_feedback](GoalHandle::SharedPtr,
        const std::shared_ptr<const Navigate::Feedback> feedback) {
      const auto now = std::chrono::steady_clock::now();
      if (now - last_feedback < std::chrono::milliseconds(500)) return;
      last_feedback = now;
      const auto &position = feedback->current_pose.pose.position;
      std::cout << "NAV2 | kalan=" << feedback->distance_remaining << " m | konum=("
                << position.x << ", " << position.y << ")\n";
    };
    auto sent = client_->async_send_goal(goal, options);
    if (rclcpp::spin_until_future_complete(shared_from_this(), sent) !=
        rclcpp::FutureReturnCode::SUCCESS) return 4;
    const auto handle = sent.get();
    if (!handle) {
      std::cerr << "HATA: Nav2 goal'i reddetti.\n";
      return 3;
    }
    auto result_future = client_->async_get_result(handle);
    if (rclcpp::spin_until_future_complete(shared_from_this(), result_future) !=
        rclcpp::FutureReturnCode::SUCCESS) {
      (void)client_->async_cancel_goal(handle);
      return 130;
    }
    const auto wrapped = result_future.get();
    const auto status = wrapped.code == rclcpp_action::ResultCode::SUCCEEDED ? "SUCCEEDED" :
                        wrapped.code == rclcpp_action::ResultCode::CANCELED ? "CANCELED" : "ABORTED";
    std::cout << "SONUC -> " << status << " | error_code=" << wrapped.result->error_code
              << " | " << wrapped.result->error_msg << '\n';
    return wrapped.code == rclcpp_action::ResultCode::SUCCEEDED ? 0 : 5;
  }
 private:
  rclcpp_action::Client<Navigate>::SharedPtr client_;
};

class PoseReader final : public rclcpp::Node {
 public:
  explicit PoseReader(bool with_fix) : Node("navgoal_position_reader") {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/nav2_dry_run/odometry", qos,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { odom_ = std::move(msg); });
    if (with_fix) {
      auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile();
      fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
          "/mavros/global_position/raw/fix", sensor_qos,
          [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) { fix_ = std::move(msg); });
    }
  }

  bool wait(bool with_fix) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(with_fix ? 10 : 5);
    while (rclcpp::ok() && (!odom_ || (with_fix && !fix_))) {
      rclcpp::spin_some(shared_from_this());
      if (std::chrono::steady_clock::now() >= deadline) return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return static_cast<bool>(odom_) && (!with_fix || static_cast<bool>(fix_));
  }
  nav_msgs::msg::Odometry::ConstSharedPtr odom() const { return odom_; }
  sensor_msgs::msg::NavSatFix::ConstSharedPtr fix() const { return fix_; }
 private:
  nav_msgs::msg::Odometry::ConstSharedPtr odom_;
  sensor_msgs::msg::NavSatFix::ConstSharedPtr fix_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
};

int run(const std::vector<std::string> &args, const std::string &mode) {
  if (mode == "navgoal_abs") {
    if (args.size() != 3) { std::cerr << "Kullanim: navgoal_abs X Y THETA (rad, 30deg)\n"; return 1; }
    const auto x = number(args[0]), y = number(args[1]);
    const auto yaw = ogaca_normalize_angle(angle(args[2]));
    auto node = std::make_shared<GoalClient>();
    return node->send(x, y, yaw);
  }
  if (mode == "navgoal_rel") {
    if (args.size() != 3) { std::cerr << "Kullanim: navgoal_rel DX DY DTHETA\n"; return 1; }
    const auto dx = number(args[0]), dy = number(args[1]), dtheta = angle(args[2]);
    auto reader = std::make_shared<PoseReader>(false);
    if (!reader->wait(false)) { std::cerr << "HATA: /nav2_dry_run/odometry gelmedi.\n"; return 2; }
    const auto &pose = reader->odom()->pose.pose;
    const double yaw0 = ogaca_yaw_from_quaternion(pose.orientation.x, pose.orientation.y,
        pose.orientation.z, pose.orientation.w);
    double target[3]{};
    if (ogaca_relative_to_global(pose.position.x, pose.position.y, yaw0, dx, dy, dtheta, target) != 0) return 4;
    reader.reset();
    auto node = std::make_shared<GoalClient>();
    return node->send(target[0], target[1], target[2]);
  }
  if (mode == "navgoal_gps") {
    double target_lat = 0, target_lon = 0;
    if (args.size() == 2 && args[0] == "--csv") {
      const auto point = last_csv_point(args[1]);
      target_lat = point.first; target_lon = point.second;
    } else if (args.size() == 2) {
      target_lat = number(args[0]); target_lon = number(args[1]);
    } else { std::cerr << "Kullanim: navgoal_gps LAT LON | navgoal_gps --csv rota.csv\n"; return 1; }
    auto reader = std::make_shared<PoseReader>(true);
    std::cout << "[INFO] GPS fix + /nav2_dry_run/odometry bekleniyor...\n";
    if (!reader->wait(true)) { std::cerr << "HATA: GPS fix / odometry gelmedi (10s).\n"; return 2; }
    const auto &odom = *reader->odom();
    double en[2]{};
    const auto &fix = *reader->fix();
    if (ogaca_gps_offset_east_north(fix.latitude, fix.longitude, target_lat, target_lon, en) != 0) return 4;
    const auto &pose = odom.pose.pose;
    const double yaw = ogaca_yaw_from_quaternion(pose.orientation.x, pose.orientation.y,
        pose.orientation.z, pose.orientation.w);
    const double target_x = pose.position.x + en[0], target_y = pose.position.y + en[1];
    std::cout << "[INFO] GPS hedef (" << target_lat << ',' << target_lon << ") -> map ("
              << target_x << ',' << target_y << ") mesafe=" << std::hypot(en[0], en[1]) << " m\n";
    reader.reset();
    auto node = std::make_shared<GoalClient>();
    return node->send(target_x, target_y, yaw);
  }
  return 1;
}
}  // namespace

int main(int argc, char **argv) {
  const std::string mode = std::filesystem::path(argv[0]).filename().string();
  std::vector<std::string> args;
  for (int i = 1; i < argc; ++i) args.emplace_back(argv[i]);
  try {
    rclcpp::init(argc, argv);
    const int result = run(args, mode);
    rclcpp::shutdown();
    return result;
  } catch (const std::exception &ex) {
    std::cerr << "HATA: " << ex.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
