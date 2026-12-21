// OGACA operatör telemetri köprüsü (salt okunur).
//
// ROS 2 topic'lerini dinler, hiçbir şey yayımlamaz ve servis çağırmaz.
// İki çıktı biçimi vardır:
//   json_stdout:=true  -> her yayin_araligi_s'de bir satır JSON (araç ekranı,
//                          ogaca_ekran bunu okur; eski ros_kopru.py ile aynı alanlar)
//   output_file:=<yol> -> eski CSV anlık görüntüsü (boş verilirse yazılmaz)
//
// mavros ve LIO-SAM BEST_EFFORT yayımlar; bu yüzden sensör abonelikleri
// SensorDataQoS kullanır (RELIABLE abonelik hiç mesaj almaz).

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <unordered_set>
#include <string>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "mavros_msgs/msg/gpsraw.hpp"
#include "nav2_dry_run_msgs/msg/ogaca_command.hpp"
#include "nav2_dry_run_msgs/msg/stable_gps_path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ogaca_ui_core.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace {

using Clock = std::chrono::steady_clock;

// Kayan pencereli yayın frekansı ölçer.
class HzCounter {
 public:
  explicit HzCounter(double window_s = 3.0) : window_(window_s) {}

  void hit() {
    const auto now = Clock::now();
    stamps_.push_back(now);
    ++total_;
    trim(now);
  }

  double hz() {
    trim(Clock::now());
    if (stamps_.size() < 2) return 0.0;
    const double span = seconds(stamps_.back() - stamps_.front());
    return span > 0.0 ? static_cast<double>(stamps_.size() - 1) / span : 0.0;
  }

  double age_s() const {
    if (stamps_.empty()) return std::numeric_limits<double>::infinity();
    return seconds(Clock::now() - stamps_.back());
  }

  std::uint64_t total() const { return total_; }

 private:
  static double seconds(Clock::duration d) { return std::chrono::duration<double>(d).count(); }
  void trim(Clock::time_point now) {
    while (!stamps_.empty() && seconds(now - stamps_.front()) > window_) stamps_.pop_front();
  }
  double window_;
  std::deque<Clock::time_point> stamps_;
  std::uint64_t total_{0};
};

struct GpsPoint {
  double lat, lon, alt;
};

// JSON yardımcıları ------------------------------------------------------
std::string json_string(const std::string &text) {
  std::string out;
  out.reserve(text.size() + 2);
  out.push_back('"');
  for (const unsigned char c : text) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out.push_back(static_cast<char>(c));  // UTF-8 baytları olduğu gibi
        }
    }
  }
  out.push_back('"');
  return out;
}

std::string json_number(double value, int decimals) {
  if (!std::isfinite(value)) return "null";
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", decimals, value);
  return buf;
}

std::string json_optional(const std::optional<double> &value, int decimals) {
  return value ? json_number(*value, decimals) : "null";
}

std::string json_points(const std::vector<GpsPoint> &points) {
  std::string out = "[";
  for (std::size_t i = 0; i < points.size(); ++i) {
    if (i) out += ',';
    out += '[' + json_number(points[i].lat, 8) + ',' + json_number(points[i].lon, 8) + ']';
  }
  out += ']';
  return out;
}

std::string csv_clean(std::string text) {
  for (char &c : text) if (c == ',' || c == '\n' || c == '\r') c = ' ';
  return text;
}

}  // namespace

class OperatorTelemetryBridge final : public rclcpp::Node {
 public:
  OperatorTelemetryBridge() : Node("ogaca_operator_telemetry") {
    const char *root_env = std::getenv("OGACA_ROOT");
    const auto default_csv = std::filesystem::path(root_env ? root_env : ".") /
        "operator_ui" / "ros_telemetry.csv";
    csv_path_ = declare_parameter<std::string>("output_file", default_csv.string());
    json_stdout_ = declare_parameter<bool>("json_stdout", false);
    stale_s_ = declare_parameter<double>("stale_s", 2.0);
    const double period_s = declare_parameter<double>("publish_period_s", 0.25);

    const auto sensor_qos = rclcpp::SensorDataQoS();
    const auto latched_qos = rclcpp::QoS(1).reliable().transient_local();

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/mavros/imu/data", sensor_qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr) { std::lock_guard<std::mutex> l(m_); imu_hz_.hit(); });

    fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        "/mavros/global_position/raw/fix", sensor_qos,
        [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) { on_fix(*msg); });

    vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/mavros/global_position/raw/gps_vel", sensor_qos,
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> l(m_);
          const double ve = msg->twist.linear.x, vn = msg->twist.linear.y;
          speed_mps_ = std::hypot(ve, vn);
          // 0.4 m/s altında yer yönü (COG) gürültüdür
          cog_deg_ = speed_mps_ >= 0.4
              ? std::optional<double>(std::fmod(std::atan2(ve, vn) * 180.0 / M_PI + 360.0, 360.0))
              : std::nullopt;
        });

    gpsraw_sub_ = create_subscription<mavros_msgs::msg::GPSRAW>(
        "/mavros/gpsstatus/gps1/raw", sensor_qos,
        [this](mavros_msgs::msg::GPSRAW::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> l(m_);
          fix_type_ = msg->fix_type;
          satellites_ = msg->satellites_visible;
        });

    // LIDAR odometrisi yönü (araç ekranındaki yön): LIO-SAM ya da GLIM.
    // İkisi aynı anda çalıştırılmaz; hangisi açıksa o sayılır.
    auto lio_geldi = [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> l(m_);
      lio_hz_.hit();
      double heading = 0.0;
      const auto &q = msg->pose.pose.orientation;
      if (ogaca_quaternion_to_compass_degrees(q.x, q.y, q.z, q.w, &heading) == 0) lio_heading_ = heading;
    };
    lio_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/lio_sam/mapping/odometry", sensor_qos, lio_geldi);
    glim_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/glim_ros/odom", sensor_qos, lio_geldi);

    // Nav2 GPS odometrisi: CSV çıktısının eski yön kaynağı
    nav_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/nav2_dry_run/odometry", rclcpp::QoS(10).reliable(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> l(m_);
          double heading = 0.0;
          const auto &q = msg->pose.pose.orientation;
          if (ogaca_quaternion_to_compass_degrees(q.x, q.y, q.z, q.w, &heading) == 0) nav_heading_ = heading;
        });

    ogaca_sub_ = create_subscription<nav2_dry_run_msgs::msg::OgacaCommand>(
        "/ogaca", 10,
        [this](nav2_dry_run_msgs::msg::OgacaCommand::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> l(m_);
          ogaca_hz_.hit();
          ogaca_ = *msg;
        });

    stable_sub_ = create_subscription<nav2_dry_run_msgs::msg::StableGpsPath>(
        "/nav2_dry_run/stable_gps_path", latched_qos,
        [this](nav2_dry_run_msgs::msg::StableGpsPath::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> l(m_);
          stable_id_ = msg->route_id;
          stable_ = to_points(*msg);
        });
    escape_sub_ = create_subscription<nav2_dry_run_msgs::msg::StableGpsPath>(
        "/nav2_avoidance/escape_gps_path", latched_qos,
        [this](nav2_dry_run_msgs::msg::StableGpsPath::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> l(m_);
          escape_id_ = msg->route_id;
          escape_ = to_points(*msg);
        });

    // Ekranda aracın etrafında gösterilecek seyreltilmiş LiDAR bulutu.
    // Araç gövdesi çerçevesinde (x ileri, y sol, z yukarı) 0,25 m ızgarayla seyreltilir.
    lidar_topic_ = declare_parameter<std::string>("lidar_topic", "/rslidar_points");
    lidar_x_ = declare_parameter<double>("lidar_to_base_x", 0.0);
    lidar_y_ = declare_parameter<double>("lidar_to_base_y", 0.0);
    lidar_yaw_ = declare_parameter<double>("lidar_to_base_yaw", 0.0);
    lidar_menzil_ = declare_parameter<double>("lidar_range_m", 25.0);
    lidar_hucre_ = std::max(0.05, declare_parameter<double>("lidar_cell_m", 0.25));
    lidar_en_cok_ = static_cast<std::size_t>(std::max<int64_t>(100, declare_parameter<int64_t>("lidar_max_points", 2500)));
    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_cloud(*msg); });

    // Nav2'nin engel olarak gördüğü noktalar: Nav2 engel katmanını besleyen /scan
    // (nav2_base_link çerçevesi, x ileri, y sol). Ekranda kırmızı gösterilir.
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        declare_parameter<std::string>("scan_topic", "/scan"), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { on_scan(*msg); });

    avoidance_sub_ = create_subscription<std_msgs::msg::String>(
        "/nav2_avoidance/state", 10,
        [this](std_msgs::msg::String::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> l(m_);
          avoidance_ = msg->data;
          avoidance_time_ = Clock::now();
        });
    safety_state_sub_ = create_subscription<std_msgs::msg::String>(
        "/guvenlik/durum", 10,
        [this](std_msgs::msg::String::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> l(m_);
          safety_state_ = msg->data;
        });
    stop_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/guvenlik/dur", 10,
        [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> l(m_);
          safety_stop_ = msg->data;
        });

    timer_ = create_wall_timer(std::chrono::duration<double>(period_s), [this] { publish(); });
    RCLCPP_INFO(get_logger(), "Salt okunur telemetri köprüsü (json_stdout=%s, csv=%s)",
                json_stdout_ ? "evet" : "hayır", csv_path_.empty() ? "-" : csv_path_.c_str());
  }

 private:
  static std::vector<GpsPoint> to_points(const nav2_dry_run_msgs::msg::StableGpsPath &msg) {
    std::vector<GpsPoint> points;
    points.reserve(msg.points.size());
    for (const auto &p : msg.points) {
      if (std::isfinite(p.latitude) && std::isfinite(p.longitude))
        points.push_back({p.latitude, p.longitude, std::isfinite(p.altitude) ? p.altitude : 0.0});
    }
    return points;
  }

  // Bulut 2 Hz'e kadar işlenir; ekran için bu yeterli ve CPU'yu yormaz.
  void on_cloud(const sensor_msgs::msg::PointCloud2 &msg) {
    const auto simdi = Clock::now();
    if (lidar_son_islem_ && std::chrono::duration<double>(simdi - *lidar_son_islem_).count() < 0.5) return;
    lidar_son_islem_ = simdi;
    std::vector<std::array<float, 3>> noktalar;
    std::unordered_set<std::int64_t> dolu;
    const double c = std::cos(lidar_yaw_), s = std::sin(lidar_yaw_);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x_it(msg, "x"), y_it(msg, "y"), z_it(msg, "z");
      for (; x_it != x_it.end(); ++x_it, ++y_it, ++z_it) {
        const double xl = *x_it, yl = *y_it, zl = *z_it;
        if (!std::isfinite(xl) || !std::isfinite(yl) || !std::isfinite(zl)) continue;
        const double x = lidar_x_ + c * xl - s * yl;
        const double y = lidar_y_ + s * xl + c * yl;
        if (std::hypot(x, y) > lidar_menzil_ || zl < -3.0 || zl > 3.0) continue;
        const auto ix = static_cast<std::int64_t>(std::floor(x / lidar_hucre_));
        const auto iy = static_cast<std::int64_t>(std::floor(y / lidar_hucre_));
        if (!dolu.insert((ix << 32) ^ (iy & 0xffffffff)).second) continue;
        noktalar.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(zl)});
        if (noktalar.size() >= lidar_en_cok_) break;
      }
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "LiDAR bulutu okunamadı: %s", e.what());
      return;
    }
    std::lock_guard<std::mutex> l(m_);
    lidar_ = std::move(noktalar);
    lidar_zaman_ = simdi;
  }

  void on_scan(const sensor_msgs::msg::LaserScan &msg) {
    const auto simdi = Clock::now();
    if (scan_son_islem_ && std::chrono::duration<double>(simdi - *scan_son_islem_).count() < 0.3) return;
    scan_son_islem_ = simdi;
    std::vector<std::array<float, 2>> noktalar;
    std::unordered_set<std::int64_t> dolu;
    constexpr double hucre = 0.2;
    for (std::size_t i = 0; i < msg.ranges.size(); ++i) {
      const double r = msg.ranges[i];
      if (!std::isfinite(r) || r < msg.range_min || r > std::min<double>(msg.range_max, lidar_menzil_)) continue;
      const double a = msg.angle_min + static_cast<double>(i) * msg.angle_increment;
      const double x = r * std::cos(a), y = r * std::sin(a);
      const auto ix = static_cast<std::int64_t>(std::floor(x / hucre));
      const auto iy = static_cast<std::int64_t>(std::floor(y / hucre));
      if (!dolu.insert((ix << 32) ^ (iy & 0xffffffff)).second) continue;
      noktalar.push_back({static_cast<float>(x), static_cast<float>(y)});
      if (noktalar.size() >= 1500) break;
    }
    std::lock_guard<std::mutex> l(m_);
    engel_ = std::move(noktalar);
    engel_zaman_ = simdi;
  }

  void on_fix(const sensor_msgs::msg::NavSatFix &msg) {
    std::lock_guard<std::mutex> l(m_);
    fix_hz_.hit();
    if (!std::isfinite(msg.latitude) || !std::isfinite(msg.longitude)) return;
    gps_ = {msg.latitude, msg.longitude, std::isfinite(msg.altitude) ? msg.altitude : 0.0};
    // (0,0) civarı = alıcının "konum yok" değeri
    fix_valid_ = msg.status.status >= 0 && !(std::fabs(msg.latitude) < 1.0 && std::fabs(msg.longitude) < 1.0);
    const double var = msg.position_covariance[0];
    sigma_ = (std::isfinite(var) && var > 0.0) ? std::optional<double>(std::max(0.05, std::sqrt(var)))
                                                : std::nullopt;
  }

  void publish() {
    std::lock_guard<std::mutex> l(m_);
    if (json_stdout_) write_json();
    if (!csv_path_.empty()) write_csv();
  }

  void write_json() {
    const bool gps_fresh = fix_hz_.age_s() < stale_s_;
    const bool lio_fresh = lio_hz_.age_s() < stale_s_;
    const bool ogaca_fresh = ogaca_ && ogaca_hz_.age_s() < stale_s_;
    const bool avoidance_fresh = avoidance_ &&
        std::chrono::duration<double>(Clock::now() - *avoidance_time_).count() < 5.0;
    const double now = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();

    std::ostringstream o;
    o << "{\"t\":" << json_number(now, 3)
      << ",\"imu_hz\":" << json_number(imu_hz_.hz(), 1)
      << ",\"gps_hz\":" << json_number(fix_hz_.hz(), 1)
      << ",\"lio_hz\":" << json_number(lio_hz_.hz(), 1)
      << ",\"imu_toplam\":" << imu_hz_.total()
      << ",\"lat\":" << (gps_fresh && gps_ ? json_number(gps_->lat, 8) : "null")
      << ",\"lon\":" << (gps_fresh && gps_ ? json_number(gps_->lon, 8) : "null")
      << ",\"fix_var\":" << ((gps_fresh && fix_valid_) ? "true" : "false")
      << ",\"sigma\":" << json_optional(sigma_, 2)
      << ",\"hiz\":" << json_number(speed_mps_, 2)
      << ",\"cog\":" << json_optional(cog_deg_, 1)
      << ",\"yon\":" << (lio_fresh ? json_optional(lio_heading_, 1) : "null")
      << ",\"fix_type\":" << (fix_type_ ? std::to_string(*fix_type_) : "null")
      << ",\"uydu\":" << (satellites_ ? std::to_string(*satellites_) : "null")
      << ",\"ogaca\":";
    if (ogaca_fresh) {
      const auto &c = *ogaca_;
      o << "{\"durum\":" << json_string(c.state)
        << ",\"yon\":" << json_string(c.direction)
        << ",\"hiz\":" << json_number(c.speed_mps, 2)
        << ",\"direksiyon\":" << json_string(c.steering_direction)
        << ",\"aci\":" << json_number(c.steering_angle_deg, 1)
        << ",\"gecerli\":" << (c.ackermann_valid ? "true" : "false")
        << ",\"komut_var\":" << (c.has_command ? "true" : "false") << '}';
    } else {
      o << "null";
    }
    o << ",\"ogaca_hz\":" << json_number(ogaca_hz_.hz(), 1)
      << ",\"stable_gps\":" << json_points(stable_)
      << ",\"stable_gps_id\":" << (stable_id_ ? std::to_string(*stable_id_) : "null")
      << ",\"escape_gps\":" << json_points(escape_)
      << ",\"escape_gps_id\":" << (escape_id_ ? std::to_string(*escape_id_) : "null")
      << ",\"kacinma\":" << (avoidance_fresh ? json_string(*avoidance_) : "null")
      << ",\"guvenlik\":" << json_string(safety_state_)
      << ",\"guvenlik_dur\":" << (safety_stop_ ? "true" : "false")
      << ",\"lidar\":" << lidar_json()
      << ",\"engel\":" << engel_json()
      << "}\n";
    const std::string line = o.str();
    std::fwrite(line.data(), 1, line.size(), stdout);
    std::fflush(stdout);
  }

  // [[x,y], ...] Nav2'nin gördüğü engel noktaları (m, araç çerçevesi); bayatsa boş
  std::string engel_json() const {
    if (!engel_zaman_ || std::chrono::duration<double>(Clock::now() - *engel_zaman_).count() > 2.0) return "[]";
    std::string out = "[";
    char buf[48];
    for (std::size_t i = 0; i < engel_.size(); ++i) {
      std::snprintf(buf, sizeof(buf), "%s[%.2f,%.2f]", i ? "," : "", engel_[i][0], engel_[i][1]);
      out += buf;
    }
    out += ']';
    return out;
  }

  // [[x,y,z], ...] (m, araç çerçevesi); bayatsa boş
  std::string lidar_json() const {
    if (!lidar_zaman_ || std::chrono::duration<double>(Clock::now() - *lidar_zaman_).count() > 2.0) return "[]";
    std::string out;
    out.reserve(lidar_.size() * 20 + 2);
    out += '[';
    char buf[64];
    for (std::size_t i = 0; i < lidar_.size(); ++i) {
      std::snprintf(buf, sizeof(buf), "%s[%.2f,%.2f,%.2f]", i ? "," : "",
                    lidar_[i][0], lidar_[i][1], lidar_[i][2]);
      out += buf;
    }
    out += ']';
    return out;
  }

  // Eski CSV anlık görüntüsü (atomik: önce .tmp, sonra rename)
  void write_csv() {
    const std::filesystem::path path(csv_path_);
    std::error_code error;
    std::filesystem::create_directories(path.parent_path(), error);
    const auto temporary = path.string() + ".tmp";
    {
      std::ofstream out(temporary, std::ios::trunc);
      if (!out) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Telemetri dosyası yazılamıyor: %s",
                             temporary.c_str());
        return;
      }
      out.precision(12);
      const bool have_gps = gps_ && fix_valid_;
      out << "M," << have_gps << ',' << (have_gps ? gps_->lat : 0.0) << ','
          << (have_gps ? gps_->lon : 0.0) << ',' << (have_gps ? gps_->alt : 0.0) << ','
          << (nav_heading_ ? *nav_heading_ : -1.0) << ',' << csv_clean(avoidance_.value_or("WAITING")) << ','
          << csv_clean(safety_state_) << ',' << safety_stop_ << '\n';
      for (const auto &p : stable_) out << "S," << p.lat << ',' << p.lon << ',' << p.alt << '\n';
      for (const auto &p : escape_) out << "E," << p.lat << ',' << p.lon << ',' << p.alt << '\n';
      out.flush();
      if (!out) return;
    }
    std::filesystem::rename(temporary, path, error);
    if (error) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                    "Telemetri dosyası taşınamadı: %s", error.message().c_str());
  }

  std::mutex m_;
  std::string csv_path_;
  bool json_stdout_{false};
  double stale_s_{2.0};

  HzCounter imu_hz_, fix_hz_, lio_hz_, ogaca_hz_;
  std::optional<GpsPoint> gps_;
  bool fix_valid_{false};
  std::optional<double> sigma_, cog_deg_, lio_heading_, nav_heading_;
  double speed_mps_{0.0};
  std::optional<int> fix_type_, satellites_;
  std::optional<nav2_dry_run_msgs::msg::OgacaCommand> ogaca_;
  std::optional<std::uint32_t> stable_id_, escape_id_;
  std::vector<GpsPoint> stable_, escape_;
  std::optional<std::string> avoidance_;
  std::optional<Clock::time_point> avoidance_time_;
  std::string safety_state_{"VERI_YOK"};
  std::string lidar_topic_;
  double lidar_x_{0.0}, lidar_y_{0.0}, lidar_yaw_{0.0}, lidar_menzil_{25.0}, lidar_hucre_{0.25};
  std::size_t lidar_en_cok_{2500};
  std::vector<std::array<float, 3>> lidar_;
  std::vector<std::array<float, 2>> engel_;
  std::optional<Clock::time_point> engel_zaman_, scan_son_islem_;
  std::optional<Clock::time_point> lidar_zaman_, lidar_son_islem_;
  bool safety_stop_{true};  // veri yoksa güvenli taraf: dur

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_sub_;
  rclcpp::Subscription<mavros_msgs::msg::GPSRAW>::SharedPtr gpsraw_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lio_sub_, glim_sub_, nav_odom_sub_;
  rclcpp::Subscription<nav2_dry_run_msgs::msg::OgacaCommand>::SharedPtr ogaca_sub_;
  rclcpp::Subscription<nav2_dry_run_msgs::msg::StableGpsPath>::SharedPtr stable_sub_, escape_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr avoidance_sub_, safety_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  // stdout satır satır okunur; JSON dışındaki ROS logları stderr'e gider
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OperatorTelemetryBridge>());
  rclcpp::shutdown();
  return 0;
}
