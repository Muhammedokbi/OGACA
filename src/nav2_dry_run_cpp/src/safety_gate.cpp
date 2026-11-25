#include <algorithm>
#include <chrono>
#include <functional>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "ogaca_ui_core.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

class SafetyGateNode final : public rclcpp::Node {
 public:
  SafetyGateNode() : Node("guvenlik_kapisi") {
    const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "/rslidar_points");
    front_x_ = declare_parameter<double>("front_x_m", 0.44);
    half_width_ = declare_parameter<double>("half_width_m", 0.61);
    horizon_ = declare_parameter<double>("horizon_m", 2.0);
    padding_ = declare_parameter<double>("padding_m", 0.05);
    min_height_ = declare_parameter<double>("min_height_m", -0.4);
    max_height_ = declare_parameter<double>("max_height_m", 0.3);
    tx_ = declare_parameter<double>("scan_to_base_x", 0.0);
    ty_ = declare_parameter<double>("scan_to_base_y", 0.0);
    const double yaw = declare_parameter<double>("scan_to_base_yaw", 0.0);
    cos_yaw_ = std::cos(yaw);
    sin_yaw_ = std::sin(yaw);
    const double trigger = declare_parameter<double>("trigger_confirm_s", 0.15);
    release_margin_ = declare_parameter<double>("release_margin_m", 0.3);
    const double release_margin = release_margin_;
    const double release_hold = declare_parameter<double>("release_hold_s", 0.5);
    scan_timeout_ = declare_parameter<double>("scan_timeout_s", 0.5);
    const double rate = declare_parameter<double>("publish_rate_hz", 20.0);
    if (rate <= 0.0 || scan_timeout_ < 0.0) throw std::invalid_argument("invalid safety gate rate/timeout");
    gate_ = ogaca_safety_gate_create(horizon_, trigger, release_margin, release_hold);
    if (!gate_) throw std::runtime_error("failed to create Rust safety gate");

    const auto reliable = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    stop_pub_ = create_publisher<std_msgs::msg::Bool>("/guvenlik/dur", reliable);
    distance_pub_ = create_publisher<std_msgs::msg::Float32>("/guvenlik/mesafe", reliable);
    point_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/guvenlik/nokta", reliable);
    state_pub_ = create_publisher<std_msgs::msg::String>("/guvenlik/durum", reliable);
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic, rclcpp::SensorDataQoS(),
        std::bind(&SafetyGateNode::on_cloud, this, std::placeholders::_1));
    timer_ = create_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(std::max(0.01, 1.0 / std::max(rate, 1.0)))),
        std::bind(&SafetyGateNode::tick, this));
    // Kapanırken son bir "dur" yayımla. Bu, ROS bağlamı kapanmadan ÖNCE
    // yapılmalı: rclcpp::shutdown() sonrasında yıkıcıdan publish() istisna
    // fırlatır ve noexcept yıkıcıda süreci std::terminate ile çökertirdi.
    pre_shutdown_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
        [this]() { publish_stop(true); });
    RCLCPP_INFO(get_logger(), "Independent LiDAR safety gate active: cloud=%s corridor=%.2fm horizon=%.2fm",
                cloud_topic.c_str(), 2.0 * half_width_, horizon_);
  }

  ~SafetyGateNode() override {
    try {
      get_node_base_interface()->get_context()->remove_pre_shutdown_callback(pre_shutdown_);
      if (rclcpp::ok()) publish_stop(true);
    } catch (...) {
      // Yıkıcıdan istisna kaçmamalı; "dur" zaten pre-shutdown'da yayımlandı.
    }
    ogaca_safety_gate_free(gate_);
  }

 private:
  using Clock = std::chrono::steady_clock;
  double monotonic_s() const {
    return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
  }

  void on_cloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    std::optional<double> nearest;
    double nearest_x = 0.0, nearest_y = 0.0;
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x_it(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> y_it(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> z_it(*msg, "z");
      for (; x_it != x_it.end(); ++x_it, ++y_it, ++z_it) {
        const double xl = *x_it, yl = *y_it, zl = *z_it;
        if (!std::isfinite(xl) || !std::isfinite(yl) || !std::isfinite(zl) ||
            zl < min_height_ || zl > max_height_) continue;
        const double x = tx_ + cos_yaw_ * xl - sin_yaw_ * yl;
        const double y = ty_ + sin_yaw_ * xl + cos_yaw_ * yl;
        const double forward = x - front_x_;
        if (forward < -padding_ || forward > horizon_ + release_margin_ + 1.0 ||
            std::abs(y) > half_width_ + padding_) continue;
        if (!nearest || forward < *nearest) {
          nearest = forward;
          nearest_x = x;
          nearest_y = y;
        }
      }
    } catch (const std::exception &ex) {
      RCLCPP_WARN(get_logger(), "Could not read point cloud: %s", ex.what());
      return;
    }
    latest_distance_ = nearest;
    if (nearest) latest_point_ = std::make_pair(nearest_x, nearest_y);
    else latest_point_.reset();
    latest_cloud_time_ = Clock::now();
  }

  void publish_stop(bool stopped) {
    std_msgs::msg::Bool out;
    out.data = stopped;
    stop_pub_->publish(out);
  }

  void tick() {
    const double now = monotonic_s();
    const bool fresh = latest_cloud_time_.has_value() &&
        std::chrono::duration<double>(Clock::now() - *latest_cloud_time_).count() <= scan_timeout_;
    const bool stopped = ogaca_safety_gate_update(gate_, now, fresh,
        latest_distance_.has_value(), latest_distance_.value_or(-1.0));
    publish_stop(stopped);
    std_msgs::msg::Float32 distance;
    distance.data = fresh && latest_distance_ ? static_cast<float>(*latest_distance_) : -1.0F;
    distance_pub_->publish(distance);
    std_msgs::msg::String state;
    state.data = fresh ? (stopped ? "ENGEL" : "TEMIZ") : "VERI_YOK";
    state_pub_->publish(state);
    if (fresh && latest_point_) {
      geometry_msgs::msg::PointStamped point;
      point.header.frame_id = "nav2_base_link";
      point.header.stamp = get_clock()->now();
      point.point.x = latest_point_->first;
      point.point.y = latest_point_->second;
      point.point.z = 0.0;
      point_pub_->publish(point);
    }
  }

  SafetyGateHandle *gate_{nullptr};
  double front_x_{0.44}, half_width_{0.61}, horizon_{2.0}, padding_{0.05};
  double min_height_{-0.4}, max_height_{0.3}, tx_{0.0}, ty_{0.0};
  double cos_yaw_{1.0}, sin_yaw_{0.0}, scan_timeout_{0.5}, release_margin_{0.3};
  std::optional<Clock::time_point> latest_cloud_time_;
  std::optional<double> latest_distance_;
  std::optional<std::pair<double, double>> latest_point_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stop_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr distance_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr point_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::PreShutdownCallbackHandle pre_shutdown_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyGateNode>());
  rclcpp::shutdown();
  return 0;
}
