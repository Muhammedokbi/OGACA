#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "mavros_msgs/msg/gpsraw.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ogaca_ui_core.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_broadcaster.h"

class GpsFixOdomBridge final : public rclcpp::Node {
 public:
  GpsFixOdomBridge() : Node("gps_fix_odom_bridge"), broadcaster_(*this) {
    fix_topic_ = declare_parameter<std::string>("fix_topic", "/mavros/global_position/raw/fix");
    heading_topic_ = declare_parameter<std::string>("heading_topic", "/mavros/global_position/compass_hdg");
    heading_source_ = declare_parameter<std::string>("heading_source", "compass");
    const auto first = heading_source_.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) heading_source_.clear();
    else heading_source_ = heading_source_.substr(first, heading_source_.find_last_not_of(" \t\r\n") - first + 1);
    std::transform(heading_source_.begin(), heading_source_.end(), heading_source_.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    local_position_topic_ = declare_parameter<std::string>("local_position_topic", "/mavros/local_position/pose");
    cog_min_speed_ = std::max(0.05, declare_parameter<double>("cog_min_speed_mps", 0.4));
    avoidance_state_topic_ = declare_parameter<std::string>("avoidance_state_topic", "/nav2_avoidance/state");
    cog_min_speed_avoidance_ = std::max(0.02, declare_parameter<double>("cog_min_speed_mps_avoidance", 0.10));
    heading_gain_avoidance_ = std::clamp(declare_parameter<double>("heading_filter_gain_avoidance", 0.5), 0.01, 1.0);
    gps1_raw_topic_ = declare_parameter<std::string>("gps1_raw_topic", "/mavros/gpsstatus/gps1/raw");
    gps2_raw_topic_ = declare_parameter<std::string>("gps2_raw_topic", "/mavros/gpsstatus/gps2/raw");
    gps1_is_right_ = declare_parameter<bool>("gps1_is_right", true);
    dual_min_baseline_ = std::max(0.05, declare_parameter<double>("dual_gps_min_baseline_m", 0.50));
    dual_max_age_ = std::max(0.1, declare_parameter<double>("dual_gps_max_age_s", 1.0));
    dual_yaw_offset_ = declare_parameter<double>("dual_gps_yaw_offset_deg", -90.0) * kPi / 180.0;
    dual_compass_fallback_ = declare_parameter<bool>("dual_gps_compass_fallback", true);
    dual_max_baseline_ = std::max(dual_min_baseline_, declare_parameter<double>("dual_gps_max_baseline_m", 1.50));
    dual_pair_max_dt_ = std::max(0.01, declare_parameter<double>("dual_gps_pair_max_dt_s", 0.35));
    dual_lock_samples_ = static_cast<size_t>(std::max<int64_t>(5, declare_parameter<int64_t>("dual_compass_lock_samples", 15)));
    (void)declare_parameter<double>("dual_compass_lock_max_spread_deg", 12.0);
    dual_average_samples_ = static_cast<size_t>(std::max<int64_t>(1, declare_parameter<int64_t>("dual_gps_average_samples", 5)));
    velocity_topic_ = declare_parameter<std::string>("velocity_topic", "/mavros/global_position/raw/gps_vel");
    output_topic_ = declare_parameter<std::string>("output_odom_topic", "/nav2_dry_run/odometry");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    child_frame_ = declare_parameter<std::string>("output_child_frame", "nav2_base_link");
    yaw_offset_ = declare_parameter<double>("yaw_offset_deg", 0.0) * kPi / 180.0;
    flatten_z_ = declare_parameter<bool>("flatten_z", true);
    fix_to_base_x_ = declare_parameter<double>("fix_to_base_x_m", 0.0);
    fix_to_base_y_ = declare_parameter<double>("fix_to_base_y_m", 0.0);
    publish_rate_ = std::max(5.0, declare_parameter<double>("publish_rate_hz", 30.0));
    origin_settle_s_ = std::max(0.0, declare_parameter<double>("origin_settle_s", 2.0));
    origin_min_samples_ = static_cast<size_t>(std::max<int64_t>(1, declare_parameter<int64_t>("origin_min_samples", 6)));
    position_gain_ = std::clamp(declare_parameter<double>("position_correction_gain", 0.35), 0.01, 1.0);
    heading_gain_ = std::clamp(declare_parameter<double>("heading_filter_gain", 0.12), 0.01, 1.0);
    fix_timeout_ = declare_parameter<double>("fix_timeout_s", 2.0);
    heading_timeout_ = declare_parameter<double>("heading_timeout_s", 2.0);
    velocity_timeout_ = declare_parameter<double>("velocity_timeout_s", 1.0);
    use_velocity_prediction_ = declare_parameter<bool>("use_velocity_prediction", true);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(output_topic_, 20);
    dual_heading_pub_ = create_publisher<std_msgs::msg::Float64>("/nav2_gps/dual_heading_deg", 10);
    baseline_heading_pub_ = create_publisher<std_msgs::msg::Float64>("/nav2_gps/baseline_heading_deg", 10);
    dual_baseline_pub_ = create_publisher<std_msgs::msg::Float64>("/nav2_gps/dual_baseline_m", 10);
    heading_diff_pub_ = create_publisher<std_msgs::msg::Float64>("/nav2_gps/dual_vs_compass_deg", 10);
    heading_source_pub_ = create_publisher<std_msgs::msg::String>("/nav2_gps/heading_source", 10);
    auto sensor_qos = rclcpp::SensorDataQoS();
    auto string_qos = rclcpp::QoS(10).reliable();
    avoidance_sub_ = create_subscription<std_msgs::msg::String>(avoidance_state_topic_, string_qos,
        std::bind(&GpsFixOdomBridge::on_avoidance_state, this, std::placeholders::_1));
    fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(fix_topic_, sensor_qos,
        std::bind(&GpsFixOdomBridge::on_fix, this, std::placeholders::_1));
    heading_sub_ = create_subscription<std_msgs::msg::Float64>(heading_topic_, sensor_qos,
        std::bind(&GpsFixOdomBridge::on_heading, this, std::placeholders::_1));
    local_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(local_position_topic_, sensor_qos,
        std::bind(&GpsFixOdomBridge::on_local_pose, this, std::placeholders::_1));
    gps1_sub_ = create_subscription<mavros_msgs::msg::GPSRAW>(gps1_raw_topic_, sensor_qos,
        std::bind(&GpsFixOdomBridge::on_gps1, this, std::placeholders::_1));
    gps2_sub_ = create_subscription<mavros_msgs::msg::GPSRAW>(gps2_raw_topic_, sensor_qos,
        std::bind(&GpsFixOdomBridge::on_gps2, this, std::placeholders::_1));
    velocity_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(velocity_topic_, sensor_qos,
        std::bind(&GpsFixOdomBridge::on_velocity, this, std::placeholders::_1));
    timer_ = create_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / publish_rate_)), std::bind(&GpsFixOdomBridge::publish_tick, this));
    RCLCPP_INFO(get_logger(), "GPS/RTK odometry bridge v2: fix=%s heading_source=%s output=%s TF=%.1fHz",
        fix_topic_.c_str(), heading_source_.c_str(), output_topic_.c_str(), publish_rate_);
  }

 private:
  using Clock = rclcpp::Clock;
  using FixPtr = sensor_msgs::msg::NavSatFix::ConstSharedPtr;
  using GpsRawPtr = mavros_msgs::msg::GPSRAW::ConstSharedPtr;
  using VelocityPtr = geometry_msgs::msg::TwistStamped::ConstSharedPtr;
  rclcpp::Time now() const { return get_clock()->now(); }
  static double normalize(double value) { return ogaca_normalize_angle(value); }
  static double age(const rclcpp::Time &current, const std::optional<rclcpp::Time> &stamp) {
    return stamp ? (current - *stamp).seconds() : INFINITY;
  }
  void publish_heading_source(const std::string &source) {
    std_msgs::msg::String msg; msg.data = source; heading_source_pub_->publish(msg);
  }

  void apply_heading(double measured, const std::string &source) {
    const auto current = now();
    measured = normalize(measured);
    if (!filtered_yaw_) { filtered_yaw_ = measured; yaw_rate_ = 0.0; }
    else {
      const double previous = *filtered_yaw_;
      const double delta = normalize(measured - previous);
      filtered_yaw_ = normalize(previous + heading_gain_ * delta);
      if (last_heading_update_) {
        const double dt = (current - *last_heading_update_).seconds();
        if (dt > 1e-3) yaw_rate_ = normalize(*filtered_yaw_ - previous) / dt;
      }
    }
    last_heading_update_ = current;
    last_heading_rx_ = current;
    last_heading_source_ = source;
    publish_heading_source(source);
  }

  double compass_to_yaw(double degrees) const {
    return normalize(degrees * kPi / 180.0 * -1.0 + kPi / 2.0 + yaw_offset_);
  }

  void on_local_pose(geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
    if (heading_source_ != "mavros_ekf") return;
    const auto &q = msg->pose.orientation;
    const double yaw = normalize(ogaca_yaw_from_quaternion(q.x, q.y, q.z, q.w) + yaw_offset_);
    if (std::isfinite(yaw)) apply_heading(yaw, "mavros_ekf");
  }

  void on_heading(std_msgs::msg::Float64::ConstSharedPtr msg) {
    if (!std::isfinite(msg->data)) return;
    const auto current = now();
    const double measured = compass_to_yaw(msg->data);
    last_compass_yaw_ = measured;
    last_compass_rx_ = current;
    if (heading_source_ == "gps_cog" && filtered_yaw_) return;
    if (heading_source_ == "dual_gps_debug") {
      const bool dual_fresh = last_dual_heading_rx_ && age(current, last_dual_heading_rx_) <= dual_max_age_;
      if (dual_fresh || !dual_compass_fallback_) return;
    }
    apply_heading(measured, "compass_hdg");
  }

  static bool gpsraw_valid(const GpsRawPtr &msg) {
    return msg && msg->fix_type >= 3 && msg->lat != 0 && msg->lon != 0;
  }
  void on_gps1(GpsRawPtr msg) { gps1_ = std::move(msg); gps1_rx_ = now(); gps1_fresh_ = true; try_dual_heading(); }
  void on_gps2(GpsRawPtr msg) { gps2_ = std::move(msg); gps2_rx_ = now(); gps2_fresh_ = true; try_dual_heading(); }
  static double stamp_seconds(const builtin_interfaces::msg::Time &stamp) {
    return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
  }
  static std::optional<double> circular_mean(const std::deque<double> &angles) {
    if (angles.empty()) return std::nullopt;
    double x = 0.0, y = 0.0;
    for (double angle : angles) { x += std::cos(angle); y += std::sin(angle); }
    if (std::abs(x) < 1e-12 && std::abs(y) < 1e-12) return std::nullopt;
    return std::atan2(y, x);
  }

  void try_dual_heading() {
    if (heading_source_ != "dual_gps_debug" || !gps1_fresh_ || !gps2_fresh_) return;
    auto g1 = gps1_; auto g2 = gps2_; const auto rx1 = gps1_rx_; const auto rx2 = gps2_rx_;
    gps1_fresh_ = false; gps2_fresh_ = false;
    if (!gpsraw_valid(g1) || !gpsraw_valid(g2) || !rx1 || !rx2) return;
    const auto current = now();
    const double age1 = age(current, rx1), age2 = age(current, rx2);
    if (age1 > dual_max_age_ || age2 > dual_max_age_) return;
    const double st1 = stamp_seconds(g1->header.stamp), st2 = stamp_seconds(g2->header.stamp);
    const double pair_dt = st1 > 0.0 && st2 > 0.0 ? std::abs(st1 - st2) : std::abs(age1 - age2);
    if (pair_dt > dual_pair_max_dt_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "Dual GPS pair rejected: dt=%.3fs > %.2fs", pair_dt, dual_pair_max_dt_); return;
    }
    const double lat1 = static_cast<double>(g1->lat) * 1e-7, lon1 = static_cast<double>(g1->lon) * 1e-7;
    const double lat2 = static_cast<double>(g2->lat) * 1e-7, lon2 = static_cast<double>(g2->lon) * 1e-7;
    const double right_lat = gps1_is_right_ ? lat1 : lat2, right_lon = gps1_is_right_ ? lon1 : lon2;
    const double left_lat = gps1_is_right_ ? lat2 : lat1, left_lon = gps1_is_right_ ? lon2 : lon1;
    const double earth = 6378137.0, mean_lat = 0.5 * (right_lat + left_lat) * kPi / 180.0;
    const double dn = (left_lat - right_lat) * kPi / 180.0 * earth;
    const double de = (left_lon - right_lon) * kPi / 180.0 * earth * std::cos(mean_lat);
    const double baseline = std::hypot(de, dn);
    if (!std::isfinite(baseline) || baseline < dual_min_baseline_ || baseline > dual_max_baseline_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "Dual GPS baseline rejected: %.3fm (allowed %.2f-%.2fm)", baseline, dual_min_baseline_, dual_max_baseline_); return;
    }
    const double sample_yaw = normalize(std::atan2(dn, de) + dual_yaw_offset_);
    dual_yaw_window_.push_back(sample_yaw);
    dual_yaw_sum_sin_ += std::sin(sample_yaw); dual_yaw_sum_cos_ += std::cos(sample_yaw);
    if (dual_yaw_window_.size() > dual_average_samples_) {
      const double old = dual_yaw_window_.front(); dual_yaw_window_.pop_front();
      dual_yaw_sum_sin_ -= std::sin(old); dual_yaw_sum_cos_ -= std::cos(old);
    }
    if (std::abs(dual_yaw_sum_sin_) < 1.0e-12 && std::abs(dual_yaw_sum_cos_) < 1.0e-12) return;
    const double smooth = std::atan2(dual_yaw_sum_sin_, dual_yaw_sum_cos_);
    const double old_gain = heading_gain_; heading_gain_ = 1.0;
    apply_heading(smooth, "dual_gps_debug"); heading_gain_ = old_gain;
    last_dual_heading_rx_ = current;
    const double baseline_deg = std::fmod(std::atan2(de, dn) * 180.0 / kPi + 360.0, 360.0);
    const double vehicle_deg = std::fmod(90.0 - smooth * 180.0 / kPi + 360.0, 360.0);
    std_msgs::msg::Float64 bh; bh.data = baseline_deg; baseline_heading_pub_->publish(bh);
    std_msgs::msg::Float64 h; h.data = vehicle_deg; dual_heading_pub_->publish(h);
    std_msgs::msg::Float64 b; b.data = baseline; dual_baseline_pub_->publish(b);
    if (last_compass_yaw_) {
      std_msgs::msg::Float64 diff; diff.data = normalize(smooth - *last_compass_yaw_) * 180.0 / kPi;
      heading_diff_pub_->publish(diff);
    }
    publish_heading_source("dual_gps_debug");
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "DUAL GPS HEADING | vehicle=%.2f deg | baseline=%.3fm | dt=%.3fs | avg=%zu/%zu",
        vehicle_deg, baseline, pair_dt, dual_yaw_window_.size(), dual_average_samples_);
  }

  void on_avoidance_state(std_msgs::msg::String::ConstSharedPtr msg) { avoidance_active_ = msg->data == "NAVIGATING"; }
  void on_velocity(VelocityPtr msg) {
    velocity_ = std::move(msg); velocity_rx_ = now();
    if (heading_source_ != "gps_cog") return;
    const double ve = velocity_->twist.linear.x, vn = velocity_->twist.linear.y;
    if (!std::isfinite(ve) || !std::isfinite(vn) || std::hypot(ve, vn) <
        (avoidance_active_ ? cog_min_speed_avoidance_ : cog_min_speed_)) return;
    const double old_gain = heading_gain_;
    if (avoidance_active_) heading_gain_ = heading_gain_avoidance_;
    apply_heading(std::atan2(vn, ve), "gps_cog");
    heading_gain_ = old_gain;
  }

  void on_fix(FixPtr msg) {
    if (msg->status.status < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "GPS fix invalid; ignoring fix."); return;
    }
    const double lat = msg->latitude, lon = msg->longitude, alt = msg->altitude;
    if (!std::isfinite(lat) || !std::isfinite(lon) || !std::isfinite(alt)) return;
    const auto current = now(); last_fix_rx_ = current;
    std::copy(msg->position_covariance.begin(), msg->position_covariance.end(), last_fix_covariance_.begin());
    if (!origin_lla_) {
      if (!first_valid_fix_time_) first_valid_fix_time_ = current;
      origin_candidates_.push_back({lat, lon, alt});
      const size_t keep = std::max(origin_min_samples_ * 2, size_t{12});
      while (origin_candidates_.size() > keep) origin_candidates_.erase(origin_candidates_.begin());
      const double elapsed = (current - *first_valid_fix_time_).seconds();
      if (elapsed < origin_settle_s_ || origin_candidates_.size() < origin_min_samples_) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "GPS origin settling %.1f/%.1fs, %zu/%zu samples", elapsed, origin_settle_s_, origin_candidates_.size(), origin_min_samples_);
        return;
      }
      std::vector<double> lats, lons, alts;
      for (size_t i = origin_candidates_.size() - origin_min_samples_; i < origin_candidates_.size(); ++i) {
        lats.push_back(origin_candidates_[i][0]); lons.push_back(origin_candidates_[i][1]); alts.push_back(origin_candidates_[i][2]);
      }
      auto median = [](std::vector<double> values) {
        const size_t n = values.size(); std::sort(values.begin(), values.end());
        return n % 2 ? values[n / 2] : 0.5 * (values[n / 2 - 1] + values[n / 2]);
      };
      origin_lla_ = std::array<double, 3>{median(lats), median(lons), median(alts)};
      double ecef[3]{};
      if (ogaca_lla_to_ecef((*origin_lla_)[0], (*origin_lla_)[1], (*origin_lla_)[2], ecef) != 0) { origin_lla_.reset(); return; }
      origin_ecef_ = std::array<double, 3>{ecef[0], ecef[1], ecef[2]};
      state_x_ = 0.0; state_y_ = 0.0; state_z_ = 0.0;
      RCLCPP_INFO(get_logger(), "GPS ENU origin LOCKED: lat=%.9f lon=%.9f alt=%.3f", (*origin_lla_)[0], (*origin_lla_)[1], (*origin_lla_)[2]);
    }
    double enu[3]{};
    if (ogaca_lla_to_enu(lat, lon, alt, origin_lla_->data(), enu) != 0) return;
    const double mx = enu[0], my = enu[1], mz = flatten_z_ ? 0.0 : enu[2];
    if (!state_x_ || !state_y_) { state_x_ = mx; state_y_ = my; state_z_ = mz; }
    else {
      *state_x_ += position_gain_ * (mx - *state_x_);
      *state_y_ += position_gain_ * (my - *state_y_);
      state_z_ += position_gain_ * (mz - state_z_);
    }
  }

  bool velocity_fresh(const rclcpp::Time &current) const {
    return velocity_ && velocity_rx_ && age(current, velocity_rx_) <= velocity_timeout_;
  }

  void publish_tick() {
    const auto current = now();
    if (!origin_lla_ || !state_x_ || !state_y_) return;
    if (!filtered_yaw_) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Heading unavailable; publishing valid-position odometry with yaw=0.");
    if (last_publish_time_) {
      const double dt = std::clamp((current - *last_publish_time_).seconds(), 0.0, 0.2);
      if (use_velocity_prediction_ && dt > 0.0 && velocity_fresh(current)) {
        const double ve = velocity_->twist.linear.x, vn = velocity_->twist.linear.y;
        if (std::isfinite(ve) && std::isfinite(vn)) { *state_x_ += ve * dt; *state_y_ += vn * dt; }
      }
    }
    last_publish_time_ = current;
    const double fix_age = age(current, last_fix_rx_), heading_age = age(current, last_heading_rx_);
    if (fix_age > fix_timeout_) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "GPS fix stale (%.2fs); holding last pose.", fix_age);
    if (heading_age > heading_timeout_) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Heading stale (%.2fs); holding last heading.", heading_age);
    const double yaw = filtered_yaw_.value_or(0.0);
    double quaternion[4]{};
    if (ogaca_quaternion_from_yaw(yaw, quaternion) != 0) return;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double base_x = *state_x_ + fix_to_base_x_ * c - fix_to_base_y_ * s;
    const double base_y = *state_y_ + fix_to_base_x_ * s + fix_to_base_y_ * c;
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = current; odom.header.frame_id = odom_frame_; odom.child_frame_id = child_frame_;
    odom.pose.pose.position.x = base_x; odom.pose.pose.position.y = base_y;
    odom.pose.pose.position.z = flatten_z_ ? 0.0 : state_z_;
    odom.pose.pose.orientation.x = quaternion[0]; odom.pose.pose.orientation.y = quaternion[1];
    odom.pose.pose.orientation.z = quaternion[2]; odom.pose.pose.orientation.w = quaternion[3];
    odom.pose.covariance[0] = last_fix_covariance_[0]; odom.pose.covariance[1] = last_fix_covariance_[1];
    odom.pose.covariance[6] = last_fix_covariance_[3]; odom.pose.covariance[7] = last_fix_covariance_[4];
    odom.pose.covariance[14] = last_fix_covariance_[8];
    odom.pose.covariance[35] = filtered_yaw_ ? std::pow(3.0 * kPi / 180.0, 2) : std::pow(kPi, 2);
    if (velocity_fresh(current)) {
      const double ve = velocity_->twist.linear.x, vn = velocity_->twist.linear.y, vu = velocity_->twist.linear.z;
      if (std::isfinite(ve) && std::isfinite(vn)) {
        const double vx = c * ve + s * vn, vy = -s * ve + c * vn;
        const double omega = heading_age <= heading_timeout_ ? yaw_rate_ : 0.0;
        odom.twist.twist.linear.x = vx - omega * fix_to_base_y_;
        odom.twist.twist.linear.y = vy + omega * fix_to_base_x_;
      }
      odom.twist.twist.linear.z = flatten_z_ ? 0.0 : vu;
    }
    odom.twist.twist.angular.z = heading_age <= heading_timeout_ ? yaw_rate_ : 0.0;
    odom_pub_->publish(odom);
    geometry_msgs::msg::TransformStamped tf;
    tf.header = odom.header; tf.child_frame_id = child_frame_;
    tf.transform.translation.x = base_x; tf.transform.translation.y = base_y; tf.transform.translation.z = odom.pose.pose.position.z;
    tf.transform.rotation = odom.pose.pose.orientation;
    broadcaster_.sendTransform(tf);
  }

  static constexpr double kPi = 3.14159265358979323846;
  std::string fix_topic_, heading_topic_, heading_source_, local_position_topic_, avoidance_state_topic_;
  std::string gps1_raw_topic_, gps2_raw_topic_, velocity_topic_, output_topic_, odom_frame_, child_frame_;
  double cog_min_speed_{0.4}, cog_min_speed_avoidance_{0.1}, heading_gain_avoidance_{0.5};
  double dual_min_baseline_{0.5}, dual_max_age_{1.0}, dual_yaw_offset_{-kPi/2}, dual_max_baseline_{1.5}, dual_pair_max_dt_{0.35};
  double yaw_offset_{0.0}, fix_to_base_x_{0.0}, fix_to_base_y_{0.0}, publish_rate_{30.0};
  double origin_settle_s_{2.0}, position_gain_{0.35}, heading_gain_{0.12};
  double fix_timeout_{2.0}, heading_timeout_{2.0}, velocity_timeout_{1.0};
  size_t origin_min_samples_{6}, dual_lock_samples_{15}, dual_average_samples_{5};
  bool gps1_is_right_{true}, dual_compass_fallback_{true}, flatten_z_{true}, use_velocity_prediction_{true};
  bool avoidance_active_{false}, gps1_fresh_{false}, gps2_fresh_{false};
  std::optional<std::array<double, 3>> origin_lla_, origin_ecef_;
  std::vector<std::array<double, 3>> origin_candidates_;
  std::optional<rclcpp::Time> first_valid_fix_time_, last_fix_rx_, last_heading_rx_, last_heading_update_;
  std::optional<rclcpp::Time> velocity_rx_, last_publish_time_, gps1_rx_, gps2_rx_, last_dual_heading_rx_, last_compass_rx_;
  std::optional<double> state_x_, state_y_, filtered_yaw_, last_compass_yaw_;
  double state_z_{0.0}, yaw_rate_{0.0};
  std::array<double, 9> last_fix_covariance_{};
  std::string last_heading_source_{"none"};
  GpsRawPtr gps1_, gps2_;
  VelocityPtr velocity_;
  std::deque<double> dual_yaw_window_;
  double dual_yaw_sum_sin_{0.0}, dual_yaw_sum_cos_{0.0};
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr dual_heading_pub_, baseline_heading_pub_, dual_baseline_pub_, heading_diff_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr heading_source_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr avoidance_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr heading_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr local_pose_sub_;
  rclcpp::Subscription<mavros_msgs::msg::GPSRAW>::SharedPtr gps1_sub_, gps2_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GpsFixOdomBridge>());
  rclcpp::shutdown();
  return 0;
}
