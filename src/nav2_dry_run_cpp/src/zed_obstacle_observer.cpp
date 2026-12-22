#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <array>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "ogaca_traffic_sign_core.h"
#include "ogaca_ui_core.h"

extern "C" {
void *ogaca_zed_camera_create();
int ogaca_zed_camera_open(void *camera, std::uint32_t serial, int resolution,
                          int fps, int enable_depth);
int ogaca_zed_camera_grab(void *camera, int with_image);
std::uint32_t ogaca_zed_camera_width(const void *camera);
std::uint32_t ogaca_zed_camera_height(const void *camera);
const float *ogaca_zed_camera_depth(const void *camera);
const std::uint8_t *ogaca_zed_camera_bgr(const void *camera);
void ogaca_zed_camera_close(void *camera);
void ogaca_zed_camera_destroy(void *camera);
}

namespace {

/// Durma mesafesi: araç ekranı Ayarlar kartı (navigation/ogaca_ayarlar.env → OGACA_ZED_DURMA_M).
float zed_durma_m() {
  static const float esik = [] {
    const char *d = std::getenv("OGACA_ZED_DURMA_M");
    char *son = nullptr;
    const float v = d ? std::strtof(d, &son) : 0.0f;
    return (d && son != d && v > 0.05f && v < 20.0f) ? v : 1.5f;
  }();
  return esik;
}
constexpr std::uint16_t kTablePort = 5003;
constexpr std::uint16_t kStopPort = 5008;
constexpr std::uint32_t kDefaultCameraSerial = 14913510;
constexpr int kCameraFps = 60;
constexpr int kCaptureIntervalMs = 100;
constexpr double kRoiXStart = 0.15;
constexpr double kRoiXEnd = 0.85;
constexpr double kRoiYStart = 0.40;
constexpr double kRoiYEnd = 0.85;
constexpr int kSampleStepPx = 40;
constexpr int kPatchRadiusPx = 4;
constexpr auto kDetectionWarmup = std::chrono::seconds(5);
constexpr auto kDetectionWatch = std::chrono::seconds(30);
// Kamera yoksa ya da koptuysa bu aralıkla yeniden açmayı dener (kablo sonradan takılabilir).
constexpr auto kCameraRetryInterval = std::chrono::seconds(5);
// Bu kadar kare art arda alınamazsa (~10 s) kamera kapatılıp yeniden açılır.
constexpr unsigned kReopenAfterFailedGrabs = 100;
constexpr auto kLogImageWidth = 480;
constexpr auto kLogImageHeight = 270;

volatile std::sig_atomic_t running = 1;

void handle_signal(int) { running = 0; }

std::uint32_t camera_serial() {
  const char *value = std::getenv("OGACA_ZED_SERIAL");
  if (value == nullptr || *value == '\0') return kDefaultCameraSerial;
  try {
    const auto parsed = std::stoul(value);
    if (parsed <= UINT32_MAX) return static_cast<std::uint32_t>(parsed);
  } catch (...) {
  }
  std::cerr << "[ZED-ENGEL] OGACA_ZED_SERIAL geçersiz; varsayılan kamera seçiliyor.\n";
  return kDefaultCameraSerial;
}

std::filesystem::path project_root() {
  const char *value = std::getenv("OGACA_ROOT");
  return value == nullptr || *value == '\0' ? std::filesystem::current_path()
                                             : std::filesystem::path(value);
}

void write_text_atomically(const std::filesystem::path &path,
                           const std::string &text) {
  std::error_code error;
  std::filesystem::create_directories(path.parent_path(), error);
  if (error) return;
  const auto temporary = path.string() + ".tmp";
  {
    std::ofstream output(temporary, std::ios::trunc);
    if (!output) return;
    output << text;
    output.flush();
    if (!output) return;
  }
  std::filesystem::rename(temporary, path, error);
}

bool publish_stop(const StopBroadcasterHandle *handle,
                 const std::string &reason, bool active) {
  std::uint32_t transition = 0;
  std::array<char, 4096> joined{};
  const int status = ogaca_stop_broadcaster_set(
      handle, reason.c_str(), active, &transition, joined.data(), joined.size());
  if (status != 0) {
    std::cerr << "[ZED-ENGEL] Rust DUR/SERBEST güncellenemedi: " << status << '\n';
    return false;
  }
  if (transition != 0) {
    std::cout << "[ZED-ENGEL] " << (transition == 2 ? "SERBEST: " : "DUR: ")
              << joined.data() << '\n';
  }
  return true;
}

void draw_obstacle_overlay(cv::Mat &image, bool detected) {
  const int x0 = static_cast<int>(image.cols * kRoiXStart);
  const int x1 = static_cast<int>(image.cols * kRoiXEnd);
  const int y0 = static_cast<int>(image.rows * kRoiYStart);
  const int y1 = static_cast<int>(image.rows * kRoiYEnd);
  const cv::Scalar cyan(255, 255, 0);
  cv::rectangle(image, {x0, y0}, {x1, y1}, cyan, 1);
  for (int y = y0; y < y1; y += kSampleStepPx) {
    for (int x = x0; x < x1; x += kSampleStepPx) {
      cv::circle(image, {x, y}, kPatchRadiusPx, cyan, 1);
    }
  }
  const auto color = detected ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 255, 0);
  cv::putText(image, detected ? "ENGEL VAR" : "engel yok", {10, 30},
              cv::FONT_HERSHEY_SIMPLEX, 0.9, color, 2);
  char esik_metni[48];
  std::snprintf(esik_metni, sizeof esik_metni, "esik: %.1fm  min nokta: 3", zed_durma_m());
  cv::putText(image, esik_metni, {10, 55},
              cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(200, 200, 200), 1);
}

bool write_camera_image(const std::uint8_t *pixels, std::uint32_t width,
                        std::uint32_t height, bool detected,
                        const std::filesystem::path &path) {
  if (pixels == nullptr || width == 0 || height == 0) return false;
  cv::Mat source(static_cast<int>(height), static_cast<int>(width), CV_8UC3,
                 const_cast<std::uint8_t *>(pixels));
  cv::Mat resized;
  cv::resize(source, resized, {kLogImageWidth, kLogImageHeight});
  draw_obstacle_overlay(resized, detected);
  std::error_code error;
  std::filesystem::create_directories(path.parent_path(), error);
  if (error) return false;
  const auto temporary = path.parent_path() /
      (path.stem().string() + ".tmp" + path.extension().string());
  if (!cv::imwrite(temporary.string(), resized)) return false;
  std::filesystem::rename(temporary, path, error);
  return !error;
}

struct TableListenerDeleter {
  void operator()(TableListenerHandle *handle) const {
    if (handle != nullptr) ogaca_table_listener_stop(handle);
  }
};
struct StopBroadcasterDeleter {
  void operator()(StopBroadcasterHandle *handle) const {
    if (handle != nullptr) ogaca_stop_broadcaster_stop(handle);
  }
};
struct CameraDeleter {
  void operator()(void *camera) const {
    if (camera != nullptr) {
      ogaca_zed_camera_close(camera);
      ogaca_zed_camera_destroy(camera);
    }
  }
};

int run() {
  const auto root = project_root();
  const auto image_path = root / "navigation" / "logs" / "engel_zed_goruntu.jpg";
  const auto sign_path = root / "navigation" / "logs" / "tabela_durum.txt";
  // Araç ekranı bu dosyayı okuyup ZED durma çizgisini çizer (yalnız kamera kare verirken yazılır).
  const auto obstacle_state_path =
      root / "navigation" / "logs" / "engel_zed_durum.txt";

  int error = 0;
  const std::string allowed_signs =
      "yaya_gecidi\nengel_tabelasi\ntrafik_isigi_kirmizi\ntrafik_isigi_yesil";
  std::unique_ptr<TableListenerHandle, TableListenerDeleter> table(
      ogaca_table_listener_start("0.0.0.0", kTablePort, allowed_signs.c_str(),
                                3.0, &error));
  if (!table) {
    std::cerr << "[ZED-ENGEL] Tabela dinleyicisi açılamadı (" << error
              << "); kamera gözlemi devam ediyor.\n";
  }

  std::unique_ptr<StopBroadcasterHandle, StopBroadcasterDeleter> stop(
      ogaca_stop_broadcaster_start("127.0.0.1", kStopPort, 2.0, 1.0, &error));
  if (!stop) {
    std::cerr << "[ZED-ENGEL] Rust DUR/SERBEST kanalı başlatılamadı ("
              << error << ").\n";
    return 1;
  }

  std::unique_ptr<void, CameraDeleter> camera(ogaca_zed_camera_create());
  const auto serial = camera_serial();
  bool camera_open = false;
  bool open_failure_logged = false;
  auto next_open_try = std::chrono::steady_clock::now();
  // Kamerayı açmayı dener; ilk başarısızlık bir kez yazılır, sonraki denemeler sessizdir.
  auto try_open_camera = [&]() {
    next_open_try = std::chrono::steady_clock::now() + kCameraRetryInterval;
    const int camera_status = camera
        ? ogaca_zed_camera_open(camera.get(), serial, 0, kCameraFps, 1)
        : -1;
    camera_open = camera_status == 0;
    if (camera_open) {
      open_failure_logged = false;
      std::cout << "[ZED-ENGEL] Kamera açıldı (seri " << serial << ").\n";
    } else if (!open_failure_logged) {
      open_failure_logged = true;
      std::cerr << "[ZED-ENGEL] Kamera açılamadı (" << camera_status
                << "); yalnız tabela akışı çalışıyor, kamera 5 s'de bir"
                   " yeniden deneniyor.\n";
    }
  };
  try_open_camera();

  struct TimedStop {
    std::chrono::steady_clock::time_point show_watch_status;
    std::chrono::steady_clock::time_point deadline;
    bool watch_status_shown{false};
  };
  std::map<std::string, TimedStop> timed_stops;
  bool obstacle_detected = false;
  unsigned failed_grabs = 0;
  std::string sign_status = "ZED gözlemi başladı";

  while (running != 0) {
    const auto tick_start = std::chrono::steady_clock::now();
    if (!camera_open && camera && tick_start >= next_open_try) {
      ogaca_zed_camera_close(camera.get());
      try_open_camera();
    }
    if (camera_open) {
      const int grab_status = ogaca_zed_camera_grab(camera.get(), 1);
      if (grab_status == 0) {
        failed_grabs = 0;
        const auto width = ogaca_zed_camera_width(camera.get());
        const auto height = ogaca_zed_camera_height(camera.get());
        std::uint8_t detected = 0;
        const int detect_status = ogaca_obstacle_detected_in_depth_roi_threshold(
            ogaca_zed_camera_depth(camera.get()), width, height, zed_durma_m(), &detected);
        if (detect_status == 0) {
          obstacle_detected = detected != 0;
          write_text_atomically(obstacle_state_path,
                                obstacle_detected ? "1\n" : "0\n");
        } else {
          std::cerr << "[ZED-ENGEL] Rust derinlik hesabı hata verdi: "
                    << detect_status << '\n';
        }
        if (!write_camera_image(ogaca_zed_camera_bgr(camera.get()), width,
                                height, obstacle_detected, image_path)) {
          std::cerr << "[ZED-ENGEL] Görüntü dosyası yazılamadı.\n";
        }
      } else {
        obstacle_detected = false;
        ++failed_grabs;
        if (failed_grabs == 25 || failed_grabs == 100 || failed_grabs == 250 ||
            failed_grabs % 500 == 0) {
          std::cerr << "[ZED-ENGEL] " << failed_grabs
                    << " kare art arda alınamadı (durum " << grab_status << ").\n";
        }
        if (failed_grabs >= kReopenAfterFailedGrabs) {
          std::cerr << "[ZED-ENGEL] Kamera yanıt vermiyor; kapatılıp yeniden açılacak.\n";
          failed_grabs = 0;
          camera_open = false;
          next_open_try = tick_start;
        }
      }
      char sebep[32];
      std::snprintf(sebep, sizeof sebep, "mesafe<%.1fm", zed_durma_m());   // "mesafe<" öneki DUR kuralı için şart
      publish_stop(stop.get(), sebep, obstacle_detected);
    }

    if (table) {
      bool has_event = false;
      std::array<char, 4096> name{};
      double timestamp = 0.0;
      const int status = ogaca_table_listener_take(
          table.get(), &has_event, name.data(), name.size(), &timestamp);
      (void)timestamp;
      if (status == 0 && has_event) {
        const std::string sign(name.data());
        if (sign == "trafik_isigi_yesil") {
          publish_stop(stop.get(), "kirmizi_isik", false);
          sign_status = "Yeşil ışık - geçiliyor";
          std::cout << "[ZED-ENGEL] Yeşil ışık görüldü.\n";
        } else if (sign == "trafik_isigi_kirmizi") {
          publish_stop(stop.get(), "kirmizi_isik", true);
          sign_status = "Kırmızı ışık - bekleniyor";
          std::cout << "[ZED-ENGEL] Kırmızı ışık - yeşil ışık bekleniyor.\n";
        } else {
          publish_stop(stop.get(), sign, true);
          if (camera_open) {
            const auto now = std::chrono::steady_clock::now();
            timed_stops[sign] = {now + kDetectionWarmup,
                                 now + kDetectionWarmup + kDetectionWatch,
                                 false};
            sign_status = sign + " - duruluyor";
          } else {
            publish_stop(stop.get(), sign, false);
            sign_status = sign + " - ZED yok, geçildi";
          }
          std::cout << "[ZED-ENGEL] Tabela algılandı: " << sign << '\n';
        }
        write_text_atomically(sign_path, sign_status);
      } else if (status != 0) {
        std::cerr << "[ZED-ENGEL] Tabela olayı okunamadı: " << status << '\n';
      }
    }

    const auto now = std::chrono::steady_clock::now();
    for (auto it = timed_stops.begin(); it != timed_stops.end();) {
      if (now >= it->second.deadline) {
        publish_stop(stop.get(), it->first, false);
        sign_status = it->first + " - tamamlandı";
        write_text_atomically(sign_path, sign_status);
        std::cout << "[ZED-ENGEL] Tabela DUR süresi tamamlandı: " << it->first << '\n';
        it = timed_stops.erase(it);
      } else {
        if (!it->second.watch_status_shown && now >= it->second.show_watch_status) {
          it->second.watch_status_shown = true;
          sign_status = it->first + " - ZED ile izleniyor";
          write_text_atomically(sign_path, sign_status);
          std::cout << "[ZED-ENGEL] 30 saniye ZED engel izlemesi başladı.\n";
        }
        ++it;
      }
    }
    const auto elapsed = std::chrono::steady_clock::now() - tick_start;
    if (elapsed < std::chrono::milliseconds(kCaptureIntervalMs)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(kCaptureIntervalMs) - elapsed);
    }
  }

  std::cout << "[ZED-ENGEL] Gözlemci kapatıldı.\n";
  return 0;
}
}  // namespace

int main() {
  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);
  try {
    return run();
  } catch (const std::exception &error) {
    std::cerr << "[ZED-ENGEL] Beklenmeyen hata: " << error.what() << '\n';
    return 1;
  }
}
