// OGACA GPS rota takibi (araç sürüş döngüsü) — navigation/main.py'nin C++ karşılığı.
//
// Aracı SÜRER: ESP32 servo köprüsüne MQTT ile 10 Hz "SN####" komutu yollar.
// Karar hesapları Rust çekirdeğindedir (libogaca_ui_core, rust/include/ogaca_ui_core.h):
// GPS Kalman filtresi, pencere yön kestirici, rota takibi, direksiyon, GPS+şerit
// birleştirme, görev noktaları, DUR kararı. Bu dosya yalnız G/Ç ve durum makinesidir.
//
// Girdiler
//   ROS 2  : /mavros/global_position/raw/fix, /mavros/global_position/raw/gps_vel,
//            /mavros/gpsstatus/gps1/raw, /nav2_avoidance/escape_gps_path,
//            /nav2_avoidance/state
//   TCP    : 127.0.0.1:5008 engel/tabela DUR-SERBEST (Rust durum sunucusu),
//            127.0.0.1:5009 şerit {"offset","guven"} satırları (serit_zed_gozlemci.py)
//   UDP    : 0.0.0.0:5005 herhangi bir paket = DUR
//   Dosya  : logs/otonom_basla (başlat), logs/otonom_dur (bitir) — araç ekranı yazar
// Çıktılar
//   MQTT   : /oGaca/surus (hız ve direksiyon), /oGaca/geri-bildirim/mod okunur
//   CSV    : $OGACA_GPS_LOG_DIR (yoksa logs/) gps_YYYYMMDD_HHMMSS.csv karar günlüğü
//   UDP    : 192.168.1.116:5006 LLM dinleyicisine karar telemetrisi
//
// Ortam: OGACA_OTOMATIK_BASLA=1 (tetik beklemeden başla), OGACA_ENGEL_KAPALI (varsayılan 1),
//        OGACA_ROUTE_CSV (varsayılan gps_log.csv), OGACA_MQTT_BROKER (varsayılan 192.168.3.100).
// Çalışma dizini navigation/ olmalıdır (rota ve davranış CSV'leri oradadır).

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <deque>
#include <fstream>
#include <limits>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "mavros_msgs/msg/gpsraw.hpp"
#include "mavros_msgs/srv/message_interval.hpp"
#include "nav2_dry_run_msgs/msg/stable_gps_path.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/string.hpp"

extern "C" {
#include "ogaca_ui_core.h"
}

extern char **environ;

namespace {

// ------------------------------------------------------------------ ayarlar (main.py ile aynı)
constexpr double PUB_INTERVAL_S = 0.1;            // 10 Hz; ana kart 1000 ms komutsuz kalırsa durur
constexpr double GPS_MAX_JUMP_M = 2.5;
constexpr double GPS_STALE_S = 2.0;
constexpr double YON_PENCERE_M = 1.5;
constexpr double STEER_MAX_ANGLE = 40.0, STEER_MAX_DEVIATION = 90.0, STEER_DEADBAND_DEG = 7.0;
constexpr double SERIT_GUVEN_ESIK = 0.5, SERIT_AGIRLIK_MAKS = 0.30, SERIT_DUZELTME_MAKS_PX = 90.0;
constexpr double DIREKSIYON_SAPMA_MAKS = 100.0, SERIT_TEK_MAKS_S = 8.0, SERIT_TEK_HIZ = 0.6;
constexpr double ROTA_VIRAJ_ESIK_DERECE = 8.0, ROTA_VIRAJ_ILERI_BAKIS_M = 8.0;
constexpr double LOOKAHEAD_M = 3.0, NAV2_LOOKAHEAD_M = 1.0;
constexpr double SERIDE_DONUS_LOOKAHEAD_M = 6.0, SERIDE_DONUS_SURE_S = 4.0;
constexpr double KACIS_SONRASI_DUR_YOKSAY_S = 5.0;
constexpr double FINISH_DIST_M = 1.0;
constexpr size_t ARAMA_PENCERESI = 200;
constexpr double BEKLEME_ESIK_M = 1.0, AKSIYON_ESIK_M = 1.0, AKSIYON_YAKIN_GECIS_M = 6.0;
constexpr double LIDAR_TOGGLE_COOLDOWN_S = 2.0;
constexpr double ROTA_DOSYASI_KONTROL_ARALIGI_S = 1.0;
constexpr double AVOIDANCE_STALE_S = 2.0;
constexpr int SPEED_FORWARD = 600, SPEED_REVERSE = 400, SPEED_STOP = 500, STEER_CENTER = 1301;
constexpr uint16_t UDP_STOP_PORT = 5005, ENGEL_DURUM_PORT = 5008, SERIT_DURUM_PORT = 5009;
constexpr uint16_t TABELA_GOZLEMCI_PORT = 5003, MQTT_PORT = 1883, LLM_PORT = 5006;
constexpr const char *LLM_IP = "192.168.1.116";
constexpr const char *MQTT_SURUS_TOPIC = "/oGaca/surus";
constexpr const char *MQTT_GB_MOD_TOPIC = "/oGaca/geri-bildirim/mod";
constexpr const char *GPS_KILIT_DOSYA = "/tmp/ogaca_gps_otonom.lock";
constexpr const char *SURUS_MOD_ADI[] = {"GPS+SERIT", "GPS", "SADECE SERIT", "DUR"};
constexpr int SURUS_SERIT = 2, SURUS_DUR = 3;

std::atomic<bool> g_cikis{false};
void sinyal_yakala(int) { g_cikis = true; }

double mono_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
double duvar_s() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}
void uyu_ms(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
std::string ortam(const char *ad, const char *varsayilan) {
  const char *d = std::getenv(ad);
  return d ? std::string(d) : std::string(varsayilan);
}
/// Tek seferlik tetik: dosya varsa siler ve true döner.
bool komut_al(const std::string &y) { return ::unlink(y.c_str()) == 0; }
double mtime(const std::string &y) {
  struct stat s;
  if (::stat(y.c_str(), &s) != 0) return -1.0;
  return static_cast<double>(s.st_mtim.tv_sec) + s.st_mtim.tv_nsec * 1e-9;
}

struct Nokta { double lat, lon, ek; };
using Rota = std::vector<Nokta>;

std::vector<double> ciftler(const Rota &r) {
  std::vector<double> c;
  c.reserve(r.size() * 2);
  for (const auto &p : r) { c.push_back(p.lat); c.push_back(p.lon); }
  return c;
}

/// Rust CSV okuyucusu (main.py read_waypoints_csv). nullopt: dosya yok/okunamadı.
std::optional<Rota> rota_oku(const std::string &yol) {
  for (int deneme = 0; deneme < 3; ++deneme) {
    size_t sayi = 0;
    int durum = ogaca_read_waypoints_csv(yol.c_str(), nullptr, 0, &sayi);
    if (durum == -3) return std::nullopt;
    if (durum == 0) return Rota{};
    if (durum != 2) return std::nullopt;
    std::vector<double> cikti(sayi * 3);
    durum = ogaca_read_waypoints_csv(yol.c_str(), cikti.data(), sayi, &sayi);
    if (durum == 0) {
      Rota r;
      for (size_t i = 0; i < sayi; ++i) r.push_back({cikti[i * 3], cikti[i * 3 + 1], cikti[i * 3 + 2]});
      return r;
    }
    if (durum != 2) return std::nullopt;
  }
  return std::nullopt;
}

/// bekleme_noktalari.csv (lat,lon,saniye) / aksiyon CSV'leri (lat,lon,tür): başlık atlanır.
template <typename F>
void csv_satirlari(const std::string &yol, F &&isle) {
  std::ifstream d(yol);
  std::string satir;
  bool ilk = true;
  while (std::getline(d, satir)) {
    if (ilk) { ilk = false; continue; }
    std::vector<std::string> a;
    std::stringstream ss(satir);
    std::string p;
    while (std::getline(ss, p, ',')) a.push_back(p);
    isle(a);
  }
}

std::string kirp(const std::string &s) {
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) return "";
  return s.substr(b, s.find_last_not_of(" \t\r\n") - b + 1);
}

/// Ayrı süreç başlatır (çocuğu beklemez). Döner: pid ya da -1.
pid_t calistir(const std::vector<std::string> &argv, bool sessiz = true) {
  std::vector<char *> a;
  for (const auto &s : argv) a.push_back(const_cast<char *>(s.c_str()));
  a.push_back(nullptr);
  posix_spawn_file_actions_t eylem;
  posix_spawn_file_actions_init(&eylem);
  if (sessiz) {
    posix_spawn_file_actions_addopen(&eylem, STDOUT_FILENO, "/dev/null", O_WRONLY, 0);
    posix_spawn_file_actions_addopen(&eylem, STDERR_FILENO, "/dev/null", O_WRONLY, 0);
  }
  pid_t pid = -1;
  const int r = posix_spawnp(&pid, a[0], &eylem, nullptr, a.data(), environ);
  posix_spawn_file_actions_destroy(&eylem);
  return r == 0 ? pid : -1;
}

/// Çocuk süreçleri bekleyip zombi bırakmaz (pkill gibi kısa komutlar için).
void calistir_bekle(const std::vector<std::string> &argv) {
  const pid_t pid = calistir(argv);
  if (pid > 0) { int d; waitpid(pid, &d, 0); }
}

std::string proje_koku() {
  char *c = ::getcwd(nullptr, 0);
  std::string k = c ? c : ".";
  std::free(c);
  const auto i = k.find_last_of('/');
  return i == std::string::npos ? std::string("..") : k.substr(0, i);   // navigation/..
}

void nav2_tam_kapat() {
  calistir_bekle({"pkill", "-f", "nav2_gps/tf"});
  std::puts("[UYARI] Nav2/kacinma yigini ve RViz2 tamamen kapatildi (GPS surus devam ediyor).");
}
void lidar_kapat() {
  calistir_bekle({"pkill", "-f", "rslidar_sdk"});
  std::puts("[UYARI] Viraja girildi -> RSLidar SDK kapatildi (false-positive engel tetiklemeyi onlemek icin).");
}
void lidar_ac() {
  if (calistir({proje_koku() + "/rust/target/release/ogaca_lidar_launcher"}) > 0)
    std::puts("[INFO] Viraj bitti -> RSLidar SDK yeniden baslatiliyor.");
  else
    std::puts("[WARN] RSLidar SDK baslatilamadi.");
}

// ------------------------------------------------------------------ MQTT (3.1.1, yalnız QoS 0)
// Komutlar 10 Hz akar ve her yenisi öncekini geçersiz kılar: QoS 0 bilinçli tercih
// (QoS 1 kopukluktan sonra bayat direksiyon komutlarını kuyruktan basıyordu).
class Mqtt {
 public:
  Mqtt(std::string host, uint16_t port) : host_(std::move(host)), port_(port) {}
  ~Mqtt() { durdur(); }

  void baslat() { calisiyor_ = true; is_ = std::thread([this] { dongu(); }); }
  void durdur() {
    calisiyor_ = false;
    kapat_soket();
    if (is_.joinable()) is_.join();
  }
  bool bagli() const { return bagli_; }
  std::string mod() {
    std::lock_guard<std::mutex> l(mod_kilit_);
    return mod_;
  }
  void yayinla(const std::string &konu, const std::string &yuk) {
    std::vector<uint8_t> p;
    dize(p, konu);
    p.insert(p.end(), yuk.begin(), yuk.end());
    gonder(0x30, p);
  }

 private:
  static void dize(std::vector<uint8_t> &p, const std::string &s) {
    p.push_back(static_cast<uint8_t>(s.size() >> 8));
    p.push_back(static_cast<uint8_t>(s.size() & 0xff));
    p.insert(p.end(), s.begin(), s.end());
  }
  bool gonder(uint8_t tip, const std::vector<uint8_t> &govde) {
    std::vector<uint8_t> paket{tip};
    size_t n = govde.size();
    do {
      uint8_t b = n % 128;
      n /= 128;
      if (n) b |= 0x80;
      paket.push_back(b);
    } while (n);
    paket.insert(paket.end(), govde.begin(), govde.end());
    std::lock_guard<std::mutex> l(yaz_kilit_);
    if (soket_ < 0 || !bagli_) return false;
    size_t yazilan = 0;
    while (yazilan < paket.size()) {
      const ssize_t r = ::send(soket_, paket.data() + yazilan, paket.size() - yazilan, MSG_NOSIGNAL);
      if (r <= 0) return false;
      yazilan += static_cast<size_t>(r);
    }
    return true;
  }
  bool oku_tam(uint8_t *b, size_t n) {
    size_t alinan = 0;
    while (alinan < n && calisiyor_) {
      const ssize_t r = ::recv(soket_, b + alinan, n - alinan, 0);
      if (r == 0) return false;
      if (r < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
          ping_gerekirse();
          continue;
        }
        return false;
      }
      alinan += static_cast<size_t>(r);
    }
    return alinan == n;
  }
  void ping_gerekirse() {
    if (mono_s() - son_ping_ > 30.0) {
      son_ping_ = mono_s();
      gonder(0xC0, {});
    }
  }
  void kapat_soket() {
    std::lock_guard<std::mutex> l(yaz_kilit_);
    if (soket_ >= 0) { ::shutdown(soket_, SHUT_RDWR); ::close(soket_); soket_ = -1; }
    bagli_ = false;
  }
  bool baglan() {
    const int s = ::socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return false;
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port_);
    if (inet_pton(AF_INET, host_.c_str(), &a.sin_addr) != 1) { ::close(s); return false; }
    timeval z{2, 0};
    setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &z, sizeof z);
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &z, sizeof z);
    if (::connect(s, reinterpret_cast<sockaddr *>(&a), sizeof a) != 0) { ::close(s); return false; }
    int bir = 1;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &bir, sizeof bir);
    timeval kisa{1, 0};
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &kisa, sizeof kisa);
    {
      std::lock_guard<std::mutex> l(yaz_kilit_);
      soket_ = s;
      bagli_ = true;   // CONNECT gönderilebilsin; CONNACK gelmezse aşağıda kapanır
    }
    std::vector<uint8_t> c{0x00, 0x04, 'M', 'Q', 'T', 'T', 0x04, 0x02, 0x00, 60};
    dize(c, "ogaca-gps-surus-" + std::to_string(::getpid()));
    if (!gonder(0x10, c)) { kapat_soket(); return false; }
    uint8_t ack[4];
    if (!oku_tam(ack, 4) || ack[0] != 0x20 || ack[3] != 0) { kapat_soket(); return false; }
    std::vector<uint8_t> abone{0x00, 0x01};
    dize(abone, MQTT_GB_MOD_TOPIC);
    abone.push_back(0x00);
    gonder(0x82, abone);
    son_ping_ = mono_s();
    return true;
  }
  void dongu() {
    int kopma = 0;
    double son_kopma = 0;
    while (calisiyor_) {
      if (!baglan()) {
        for (int i = 0; i < 10 && calisiyor_; ++i) uyu_ms(100);   // 1 sn sonra yeniden dene
        continue;
      }
      if (kopma) std::printf("[INFO] MQTT yeniden baglandi (%.1f sn sonra).\n", mono_s() - son_kopma);
      else std::printf("[INFO] MQTT baglantisi kuruldu (%s:%u).\n", host_.c_str(), port_);
      std::fflush(stdout);
      while (calisiyor_) {
        uint8_t ust;
        if (!oku_tam(&ust, 1)) break;
        size_t uzunluk = 0, carpan = 1;
        uint8_t b = 0;
        bool tamam = true;
        for (int i = 0; i < 4; ++i) {
          if (!oku_tam(&b, 1)) { tamam = false; break; }
          uzunluk += (b & 0x7f) * carpan;
          carpan *= 128;
          if (!(b & 0x80)) break;
        }
        if (!tamam || uzunluk > (1u << 20)) break;
        std::vector<uint8_t> g(uzunluk);
        if (uzunluk && !oku_tam(g.data(), uzunluk)) break;
        if ((ust & 0xF0) == 0x30 && g.size() >= 2) {
          const size_t kl = (static_cast<size_t>(g[0]) << 8) | g[1];
          if (2 + kl > g.size()) continue;
          const std::string konu(g.begin() + 2, g.begin() + 2 + static_cast<long>(kl));
          size_t bas = 2 + kl + (((ust >> 1) & 3) ? 2 : 0);
          if (bas > g.size()) continue;
          if (konu == MQTT_GB_MOD_TOPIC) {
            std::lock_guard<std::mutex> l(mod_kilit_);
            mod_ = kirp(std::string(g.begin() + static_cast<long>(bas), g.end()));
          }
        }
        ping_gerekirse();
      }
      kapat_soket();
      if (calisiyor_) {
        ++kopma;
        son_kopma = mono_s();
        std::printf("[UYARI] MQTT baglantisi KOPTU (%d. kez). Ana kart 500 ms icinde araci durduracak.\n", kopma);
        std::fflush(stdout);
      }
    }
  }

  std::string host_;
  uint16_t port_;
  std::atomic<bool> calisiyor_{false}, bagli_{false};
  int soket_ = -1;
  std::mutex yaz_kilit_, mod_kilit_;
  std::string mod_;
  double son_ping_ = 0;
  std::thread is_;
};

std::string sn(int deger) {
  char b[16];
  std::snprintf(b, sizeof b, "SN%04d", deger);
  return b;
}
int direksiyon_sn(double d) { return std::clamp(static_cast<int>(d), 1201, 1401); }

// ------------------------------------------------------------------ şerit durumu (TCP 5009)
// serit_zed_gozlemci.py satır başına {"offset": f, "guven": f} yollar; son 5 değerin
// medyanı kullanılır, 1 sn'den eski veri "yok" sayılır (serit_durum_kanali.py ile aynı).
class SeritSunucusu {
 public:
  explicit SeritSunucusu(uint16_t port) : port_(port) {}
  ~SeritSunucusu() { calisiyor_ = false; if (is_.joinable()) is_.join(); }
  void baslat() { is_ = std::thread([this] { dongu(); }); }
  std::pair<double, double> son() {
    std::lock_guard<std::mutex> l(kilit_);
    if (mono_s() - zaman_ > 1.0) return {0.0, 0.0};
    return {offset_, guven_};
  }

 private:
  static std::optional<double> alan(const std::string &s, const char *ad) {
    const std::string anahtar = std::string("\"") + ad + "\"";
    auto i = s.find(anahtar);
    if (i == std::string::npos) return std::nullopt;
    i = s.find(':', i + anahtar.size());
    if (i == std::string::npos) return std::nullopt;
    char *son = nullptr;
    const double d = std::strtod(s.c_str() + i + 1, &son);
    if (son == s.c_str() + i + 1 || !std::isfinite(d)) return std::nullopt;
    return d;
  }
  static double medyan(std::deque<double> v) {
    std::sort(v.begin(), v.end());
    return v[v.size() / 2];
  }
  void satir(const std::string &s) {
    const auto o = alan(s, "offset"), g = alan(s, "guven");
    if (!o || !g) return;
    std::lock_guard<std::mutex> l(kilit_);
    if (mono_s() - zaman_ > 1.0) { offsetler_.clear(); guvenler_.clear(); }
    offsetler_.push_back(std::clamp(*o, -1.0, 1.0));
    guvenler_.push_back(std::clamp(*g, 0.0, 1.0));
    while (offsetler_.size() > 5) offsetler_.pop_front();
    while (guvenler_.size() > 5) guvenler_.pop_front();
    offset_ = medyan(offsetler_);
    guven_ = medyan(guvenler_);
    zaman_ = mono_s();
  }
  void dongu() {
    const int s = ::socket(AF_INET, SOCK_STREAM, 0);
    int bir = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &bir, sizeof bir);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port_);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(s, reinterpret_cast<sockaddr *>(&a), sizeof a) != 0 || ::listen(s, 1) != 0) {
      std::printf("[SERIT-DURUM] [HATA] dinleyici 127.0.0.1:%u uzerinde acilamadi. Serit-ZED verisi ALINAMAYACAK.\n", port_);
      ::close(s);
      return;
    }
    timeval z{1, 0};
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &z, sizeof z);
    std::printf("[SERIT-DURUM] dinleyici hazir (port %u).\n", port_);
    while (calisiyor_) {
      const int c = ::accept(s, nullptr, nullptr);
      if (c < 0) continue;
      setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &z, sizeof z);
      std::string tampon;
      char b[4096];
      while (calisiyor_) {
        const ssize_t r = ::recv(c, b, sizeof b, 0);
        if (r == 0) break;
        if (r < 0) { if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue; break; }
        tampon.append(b, static_cast<size_t>(r));
        if (tampon.size() > 65536) tampon.clear();
        size_t n;
        while ((n = tampon.find('\n')) != std::string::npos) {
          satir(tampon.substr(0, n));
          tampon.erase(0, n + 1);
        }
      }
      ::close(c);
    }
    ::close(s);
  }
  uint16_t port_;
  std::atomic<bool> calisiyor_{true};
  std::mutex kilit_;
  std::deque<double> offsetler_, guvenler_;
  double offset_ = 0, guven_ = 0, zaman_ = -1e9;
  std::thread is_;
};

// ------------------------------------------------------------------ karar günlüğü (CSV)
// Satırlar kuyruğa atılır, diske ayrı iş parçacığında yazılır (ana döngü beklemez).
class KararGunlugu {
 public:
  void baslat() {
    const std::string dizin = ortam("OGACA_GPS_LOG_DIR", "logs");
    calistir_bekle({"mkdir", "-p", dizin});
    char ad[64];
    const std::time_t t = std::time(nullptr);
    std::strftime(ad, sizeof ad, "gps_%Y%m%d_%H%M%S.csv", std::localtime(&t));
    dosya_.open(dizin + "/" + ad, std::ios::app);
    dosya_ << "timestamp_ms,lat,lon,heading,hiz,hedef_idx,xte,yon_kaynak,gps_pwm,mod,nihai_SN,"
              "rota_duz,serit_offset,serit_guven,serit_agirlik\n";
    dosya_.flush();
    calisiyor_ = true;
    is_ = std::thread([this] { dongu(); });
  }
  void yaz(std::string satir) {
    if (!calisiyor_) return;
    std::lock_guard<std::mutex> l(kilit_);
    kuyruk_.push_back(std::move(satir));
    kosul_.notify_one();
  }
  void kapat() {
    calisiyor_ = false;
    kosul_.notify_one();
    if (is_.joinable()) is_.join();
  }

 private:
  void dongu() {
    std::unique_lock<std::mutex> l(kilit_);
    while (calisiyor_ || !kuyruk_.empty()) {
      kosul_.wait_for(l, std::chrono::milliseconds(200), [this] { return !kuyruk_.empty() || !calisiyor_; });
      while (!kuyruk_.empty()) {
        dosya_ << kuyruk_.front() << '\n';
        kuyruk_.pop_front();
      }
      dosya_.flush();
    }
  }
  std::ofstream dosya_;
  std::atomic<bool> calisiyor_{false};
  std::mutex kilit_;
  std::condition_variable kosul_;
  std::deque<std::string> kuyruk_;
  std::thread is_;
};

std::string opt(double d, int basamak) {
  if (!std::isfinite(d)) return "";
  char b[48];
  std::snprintf(b, sizeof b, "%.*f", basamak, d);
  return b;
}

// ------------------------------------------------------------------ ROS 2 kaynağı (ros_kaynak.py)
struct GpsOlcum {
  double lat, lon, t, sigma;
  bool fix_var;
};

class RosKaynak : public rclcpp::Node {
 public:
  RosKaynak() : Node("ogaca_gps_surus") {
    auto en_iyi_caba = rclcpp::QoS(10).best_effort().durability_volatile();
    fix_ = create_subscription<sensor_msgs::msg::NavSatFix>(
        "/mavros/global_position/raw/fix", en_iyi_caba, [this](sensor_msgs::msg::NavSatFix::ConstSharedPtr m) {
          std::lock_guard<std::mutex> l(kilit_);
          fix_var_ = m->status.status >= 0 && !(std::fabs(m->latitude) < 1.0 && std::fabs(m->longitude) < 1.0);
          lat_ = m->latitude;
          lon_ = m->longitude;
          gps_t_ = mono_s();
          const double var = m->position_covariance[0];
          if (std::isfinite(var) && var > 0) sigma_ = std::max(0.05, std::sqrt(var));
          ++gps_sayisi_;
        });
    vel_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/mavros/global_position/raw/gps_vel", en_iyi_caba,
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr) { ++vel_sayisi_; });
    raw_ = create_subscription<mavros_msgs::msg::GPSRAW>(
        "/mavros/gpsstatus/gps1/raw", en_iyi_caba, [this](mavros_msgs::msg::GPSRAW::ConstSharedPtr m) {
          std::lock_guard<std::mutex> l(kilit_);
          fix_type_ = m->fix_type;
          if (m->fix_type >= 6) sigma_ = std::min(sigma_, 0.10);
          else if (m->fix_type == 5) sigma_ = std::min(sigma_, 0.40);
        });
    auto kacis_qos = rclcpp::QoS(1).reliable().transient_local();
    kacis_abone_ = create_subscription<nav2_dry_run_msgs::msg::StableGpsPath>(
        "/nav2_avoidance/escape_gps_path", kacis_qos,
        [this](nav2_dry_run_msgs::msg::StableGpsPath::ConstSharedPtr m) {
          std::lock_guard<std::mutex> l(kilit_);
          kacis_id_ = m->route_id;
          kacis_.clear();
          for (const auto &p : m->points) kacis_.push_back({p.latitude, p.longitude, 0.0});
        });
    durum_ = create_subscription<std_msgs::msg::String>(
        "/nav2_avoidance/state", rclcpp::QoS(10).reliable(), [this](std_msgs::msg::String::ConstSharedPtr m) {
          std::lock_guard<std::mutex> l(kilit_);
          kacinma_ = m->data;
          kacinma_t_ = mono_s();
        });
    aralik_ = create_client<mavros_msgs::srv::MessageInterval>("/mavros/set_message_interval");
  }

  /// MAVLink GPS_RAW_INT (24) ve GLOBAL_POSITION_INT (33) için 5 Hz ister (yoksa ~1-2 Hz).
  void yayin_hizi_iste(double hz) {
    if (!aralik_->wait_for_service(std::chrono::seconds(8))) {
      std::puts("[WARN] /mavros/set_message_interval bulunamadi; GPS yayin hizi yukseltilemedi.");
      return;
    }
    for (const auto &[id, ad] : {std::pair<uint32_t, const char *>{24, "GPS_RAW_INT"}, {33, "GLOBAL_POSITION_INT"}}) {
      auto istek = std::make_shared<mavros_msgs::srv::MessageInterval::Request>();
      istek->message_id = id;
      istek->message_rate = static_cast<float>(hz);
      auto f = aralik_->async_send_request(istek);
      const bool ok = f.wait_for(std::chrono::seconds(3)) == std::future_status::ready && f.get()->success;
      std::printf("[INFO] %s (id %u) -> %.0f Hz istendi: %s\n", ad, id, hz, ok ? "tamam" : "BASARISIZ");
    }
  }

  std::optional<GpsOlcum> gps() {
    std::lock_guard<std::mutex> l(kilit_);
    if (!lat_) return std::nullopt;
    return GpsOlcum{*lat_, *lon_, gps_t_, sigma_, fix_var_};
  }
  /// Yeni ölçüm varsa döner (aynı ölçüm iki kez işlenmez).
  std::optional<GpsOlcum> yeni_gps() {
    std::lock_guard<std::mutex> l(kilit_);
    if (!lat_ || gps_t_ <= son_gps_t_) return std::nullopt;
    son_gps_t_ = gps_t_;
    return GpsOlcum{*lat_, *lon_, gps_t_, sigma_, fix_var_};
  }
  std::optional<int> fix_type() { std::lock_guard<std::mutex> l(kilit_); return fix_type_; }
  uint64_t vel_sayisi() const { return vel_sayisi_; }
  std::pair<std::optional<uint32_t>, Rota> kacis() {
    std::lock_guard<std::mutex> l(kilit_);
    return {kacis_id_, kacis_};
  }
  /// Kaçınma denetçisi şu an engel görüyor mu? Bayatsa (denetçi yok) false.
  bool engel_var_mi() {
    std::lock_guard<std::mutex> l(kilit_);
    if (mono_s() - kacinma_t_ > AVOIDANCE_STALE_S) return false;
    return !(kacinma_.empty() || kacinma_ == "NORMAL" || kacinma_ == "COOLDOWN");
  }

 private:
  std::mutex kilit_;
  std::optional<double> lat_, lon_;
  double gps_t_ = 0, son_gps_t_ = 0, sigma_ = 0.5, kacinma_t_ = -1e9;
  bool fix_var_ = false;
  std::optional<int> fix_type_;
  std::atomic<uint64_t> gps_sayisi_{0}, vel_sayisi_{0};
  std::optional<uint32_t> kacis_id_;
  Rota kacis_;
  std::string kacinma_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr fix_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_;
  rclcpp::Subscription<mavros_msgs::msg::GPSRAW>::SharedPtr raw_;
  rclcpp::Subscription<nav2_dry_run_msgs::msg::StableGpsPath>::SharedPtr kacis_abone_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr durum_;
  rclcpp::Client<mavros_msgs::srv::MessageInterval>::SharedPtr aralik_;
};

// Rust GPS Kalman filtresi (gps_filter.py GpsKalman).
struct FiltreSonucu {
  bool kabul, yeniden;
  double lat, lon, hiz, rota, sicrama, d2;
  int sebep;
};
class GpsKalman {
 public:
  GpsKalman() : h_(ogaca_gps_filter_create(1.5, 0.35, GPS_MAX_JUMP_M, 13.8, 8.0, 3.0, 15)) {}
  ~GpsKalman() { ogaca_gps_filter_free(h_); }
  GpsKalman(const GpsKalman &) = delete;
  GpsKalman &operator=(const GpsKalman &) = delete;
  void tahmin(double t) { ogaca_gps_filter_predict_to(h_, t); }
  FiltreSonucu guncelle(double lat, double lon, double t, double sigma) {
    double r[8];
    int32_t sebep = 0;
    ogaca_gps_filter_update(h_, lat, lon, t, sigma, r, &sebep);
    return {r[0] != 0, r[7] != 0, r[1], r[2], r[3], r[4], r[5], r[6], sebep};
  }
  size_t kabul_sayisi() {
    double s[7];
    return ogaca_gps_filter_state(h_, s) == 0 ? static_cast<size_t>(s[6]) : 0;
  }

 private:
  GpsFilterHandle *h_;
};

// Rust pencere yön kestiricisi (drive_math.py WindowHeadingEstimator).
class YonKestirici {
 public:
  explicit YonKestirici(double baslangic) : h_(ogaca_window_heading_create(baslangic, YON_PENCERE_M)) {}
  ~YonKestirici() { ogaca_window_heading_free(h_); }
  YonKestirici(const YonKestirici &) = delete;
  YonKestirici &operator=(const YonKestirici &) = delete;
  /// (yön derece ya da NaN, kaynak: 0 başlangıç, 1 konum, 2 son bilinen)
  std::pair<double, uint32_t> guncelle(double lat, double lon) {
    double yon = std::nan("");
    uint32_t kaynak = 0;
    if (ogaca_window_heading_update(h_, lat, lon, &yon, &kaynak) != 0) return {std::nan(""), 2};
    return {yon, kaynak};
  }

 private:
  WindowHeadingHandle *h_;
};

size_t en_yakin(const Rota &r, double lat, double lon, size_t bas, size_t pencere) {
  const auto c = ciftler(r);
  double sonuc[2] = {0, 0};
  if (ogaca_find_closest_idx(c.data(), r.size(), lat, lon, bas, pencere, sonuc) != 0) return 0;
  return static_cast<size_t>(sonuc[0]);
}

/// Nav2 kaçış rotası: yumuşatılır, sonu orijinal rotaya yaklaştırılır (main.py ile aynı).
Rota kacis_rotasi_hazirla(const Rota &kacis, const Rota &orijinal) {
  const auto c = ciftler(kacis);
  std::vector<double> yumusak(c.size());
  size_t n = 0;
  if (ogaca_smooth_route(c.data(), kacis.size(), 5, yumusak.data(), kacis.size(), &n) != 0) return {};
  yumusak.resize(n * 2);
  const auto o = ciftler(orijinal);
  std::vector<double> son(n * 2);
  size_t m = 0;
  if (ogaca_blend_route_end(yumusak.data(), n, o.data(), orijinal.size(), 3, 0.5, son.data(), n, &m) != 0) return {};
  Rota r;
  for (size_t i = 0; i < m; ++i) r.push_back({son[i * 2], son[i * 2 + 1], 0.0});
  return r;
}

long ilk_ulasilan(const std::vector<double> &c, const std::vector<uint8_t> &ziyaret, double lat, double lon, double esik) {
  if (ziyaret.empty()) return -1;
  return static_cast<long>(ogaca_mission_first_reached_point(c.data(), ziyaret.data(), ziyaret.size(), lat, lon, esik));
}

bool port_dolu(uint16_t port) {
  const int s = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  const bool dolu = ::connect(s, reinterpret_cast<sockaddr *>(&a), sizeof a) == 0;
  ::close(s);
  return dolu;
}

std::string calisan_dizin() {
  char b[4096];
  const ssize_t n = ::readlink("/proc/self/exe", b, sizeof b - 1);
  if (n <= 0) return ".";
  b[n] = 0;
  std::string y(b);
  return y.substr(0, y.find_last_of('/'));
}

}  // namespace

int main(int argc, char **argv) {
  setvbuf(stdout, nullptr, _IOLBF, 0);
  // Sinyalleri biz yakalarız: çıkışta araç önce durdurulmalı (rclcpp'nin kendi işleyicisi kapalı).
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  signal(SIGINT, sinyal_yakala);
  signal(SIGTERM, sinyal_yakala);
  signal(SIGHUP, sinyal_yakala);
  signal(SIGPIPE, SIG_IGN);

  const std::string komut_dizin = "logs";
  const std::string basla_dosya = komut_dizin + "/otonom_basla", dur_dosya = komut_dizin + "/otonom_dur";
  calistir_bekle({"mkdir", "-p", komut_dizin});
  // Eski oturumdan kalan tetikler yanlışlıkla aracı kaldırmasın
  komut_al(basla_dosya);
  komut_al(dur_dosya);
  const bool engel_kapali = ortam("OGACA_ENGEL_KAPALI", "1") == "1";
  const std::string rota_csv = ortam("OGACA_ROUTE_CSV", "gps_log.csv");

  auto rota_ok = rota_oku(rota_csv);
  if (!rota_ok) {
    std::printf("[ERROR] Rota dosyasi bulunamadi: %s\n        Once 'Rota olustur' araciyla bu dosyayi olusturun.\n", rota_csv.c_str());
    rclcpp::shutdown();
    return 1;
  }
  Rota waypoints = *rota_ok;
  if (waypoints.empty()) {
    std::puts("[ERROR] Waypoints bos veya bulunamadi.");
    rclcpp::shutdown();
    return 1;
  }

  std::vector<Nokta> bekleme;
  csv_satirlari("bekleme_noktalari.csv", [&](const std::vector<std::string> &a) {
    if (a.size() < 3) return;
    try { bekleme.push_back({std::stod(a[0]), std::stod(a[1]), std::stod(a[2])}); } catch (...) {}
  });
  std::vector<uint8_t> bekleme_ziyaret(bekleme.size(), 0);
  std::vector<double> bekleme_c;
  for (const auto &b : bekleme) { bekleme_c.push_back(b.lat); bekleme_c.push_back(b.lon); }
  if (!bekleme.empty()) std::printf("[INFO] %zu bekleme noktasi yuklendi.\n", bekleme.size());

  struct Aksiyon { double lat, lon; std::string tur; };
  std::vector<Aksiyon> aksiyon;
  for (const char *dosya : {"aksiyon_noktalari.csv", "viraj_davranislari.csv"}) {
    csv_satirlari(dosya, [&](const std::vector<std::string> &a) {
      if (a.size() < 3 || kirp(a[0]).empty() || kirp(a[0])[0] == '#') return;
      try { aksiyon.push_back({std::stod(a[0]), std::stod(a[1]), kirp(a[2])}); } catch (...) {}
    });
  }
  std::vector<uint8_t> aksiyon_ziyaret(aksiyon.size(), 0);
  std::vector<double> aksiyon_c, aksiyon_en_yakin(aksiyon.size(), std::numeric_limits<double>::infinity());
  for (const auto &a : aksiyon) { aksiyon_c.push_back(a.lat); aksiyon_c.push_back(a.lon); }
  bool engel_devre_disi = engel_kapali;   // true iken mesafe-tabanlı ENGEL DUR'lar yok sayılır
  bool lidar_manuel = false;              // true iken otomatik düz/viraj LiDAR geçişi kapalı
  if (!aksiyon.empty()) std::printf("[INFO] %zu aksiyon noktasi yuklendi.\n", aksiyon.size());

  auto ros = std::make_shared<RosKaynak>();
  rclcpp::executors::SingleThreadedExecutor yurutucu;
  yurutucu.add_node(ros);
  std::thread ros_is([&] { while (!g_cikis && rclcpp::ok()) yurutucu.spin_some(std::chrono::milliseconds(100)); });
  ros->yayin_hizi_iste(5.0);

  auto kapanis = [&](int kod) {
    g_cikis = true;
    if (ros_is.joinable()) ros_is.join();
    rclcpp::shutdown();
    return kod;
  };

  // GPS bekle (10 sn)
  for (int i = 0; i < 100 && !ros->gps() && !g_cikis; ++i) uyu_ms(100);
  if (!ros->gps()) {
    std::puts("[ERROR] mavros GPS mesaji gelmedi (10s).\n        Kontrol: ros2 topic hz /mavros/global_position/raw/fix");
    return kapanis(1);
  }
  std::printf("[INFO] mavros GPS hazir. (fix tipi %s)\n", ros->fix_type() ? std::to_string(*ros->fix_type()).c_str() : "?");
  if (ros->vel_sayisi() == 0) std::puts("[WARN] GPS hiz topic'i gelmiyor (/mavros/global_position/raw/gps_vel).");

  Mqtt mqtt(ortam("OGACA_MQTT_BROKER", "192.168.3.100"), MQTT_PORT);
  mqtt.baslat();
  for (int i = 0; i < 50 && !mqtt.bagli() && !g_cikis; ++i) uyu_ms(100);
  if (!mqtt.bagli()) std::puts("[ERROR] MQTT brokerina baglanilamadi, komutlar gitmeyecek! (arka planda denemeye devam ediliyor)");

  // İlk konum ve başlangıç yönü (aracın ilk hedefe baktığı kabul edilir)
  size_t idx = 0;
  double baslangic_yonu = std::nan("");
  std::optional<GpsOlcum> ilk;
  for (int i = 0; i < 150 && !g_cikis; ++i) {
    auto f = ros->gps();
    if (f && f->fix_var) { ilk = f; break; }
    uyu_ms(100);
  }
  if (ilk) {
    double en = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < waypoints.size(); ++i) {
      const double d = ogaca_haversine_m(ilk->lat, ilk->lon, waypoints[i].lat, waypoints[i].lon);
      if (d < en) { en = d; idx = i; }
    }
    std::printf("[INFO] En yakin noktadan (%zu. nokta) baslaniyor. (Mesafe: %.2fm)\n", idx + 1, en);
    const auto c = ciftler(waypoints);
    size_t hedef = idx;
    ogaca_find_lookahead_target(c.data(), waypoints.size(), idx, LOOKAHEAD_M, &hedef);
    baslangic_yonu = ogaca_bearing_degrees(ilk->lat, ilk->lon, waypoints[hedef].lat, waypoints[hedef].lon);
    std::printf("[INFO] Arac hedefe bakiyor kabul edildi -> gercek yon %.1f derece (%zu. noktaya dogru).\n",
                baslangic_yonu, hedef + 1);
  } else {
    std::puts("[WARN] Ilk GPS verisi alinamadi, mecburen 1. noktadan baslaniyor.");
  }
  YonKestirici yon_kestirici(baslangic_yonu);

  // Başlama kapısı: araç ekranındaki "Otonom sür" (logs/otonom_basla) ya da OGACA_OTOMATIK_BASLA=1
  if (ortam("OGACA_OTOMATIK_BASLA", "0") != "1") {
    std::printf("[EKRANSIZ] Baslamak icin arac ekranindan 'Otonom başlat'a basin (ya da %s dosyasini olusturun).\n",
                basla_dosya.c_str());
    while (!g_cikis) {
      if (komut_al(dur_dosya)) { g_cikis = true; break; }
      if (komut_al(basla_dosya)) break;
      uyu_ms(100);
    }
    if (g_cikis) {
      std::puts("[INFO] Kullanici baslatmadan cikti.");
      mqtt.durdur();
      return kapanis(0);
    }
  }

  KararGunlugu gunluk;
  gunluk.baslat();

  const int udp = ::socket(AF_INET, SOCK_DGRAM, 0);
  {
    int bir = 1;
    setsockopt(udp, SOL_SOCKET, SO_REUSEADDR, &bir, sizeof bir);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(UDP_STOP_PORT);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (::bind(udp, reinterpret_cast<sockaddr *>(&a), sizeof a) == 0) {
      fcntl(udp, F_SETFL, O_NONBLOCK);
      std::printf("[INFO] UDP DUR dinleyicisi hazir (port %u).\n", UDP_STOP_PORT);
    } else {
      std::printf("[HATA] UDP DUR portu (%u) acilamadi: %s\n", UDP_STOP_PORT, std::strerror(errno));
    }
  }
  auto udp_dur_geldi = [&]() {
    char b[1024];
    sockaddr_in kim{};
    socklen_t kl = sizeof kim;
    const ssize_t n = ::recvfrom(udp, b, sizeof b, 0, reinterpret_cast<sockaddr *>(&kim), &kl);
    if (n < 0) return false;
    char ip[INET_ADDRSTRLEN] = "?";
    inet_ntop(AF_INET, &kim.sin_addr, ip, sizeof ip);
    std::printf("[INFO] UDP DUR mesaji alindi (%s) -> ARAC DURDURULUYOR!\n", ip);
    return true;
  };

  const int llm = ::socket(AF_INET, SOCK_DGRAM, 0);
  sockaddr_in llm_adres{};
  llm_adres.sin_family = AF_INET;
  llm_adres.sin_port = htons(LLM_PORT);
  inet_pton(AF_INET, LLM_IP, &llm_adres.sin_addr);

  int hata = 0;
  StatusServerHandle *engel = ogaca_status_server_start("127.0.0.1", ENGEL_DURUM_PORT, 3.0, &hata);
  if (engel) std::printf("[ENGEL-DURUM] Rust dinleyicisi hazir (port %u).\n", ENGEL_DURUM_PORT);
  else std::printf("[ENGEL-DURUM] Rust dinleyicisi acilamadi: %s\n", hata > 0 ? std::strerror(hata) : "bilinmeyen hata");
  SeritSunucusu serit(SERIT_DURUM_PORT);
  serit.baslat();

  pid_t engel_zed = -1;
  if (engel_kapali) {
    std::puts("[UYARI] ZED engel gozlemcisi KAPALI (OGACA_ENGEL_KAPALI=1): mesafe-tabanli engel durusu yok!");
  } else if (port_dolu(TABELA_GOZLEMCI_PORT)) {
    std::puts("[INFO] C++ ZED engel gozlemcisi zaten calisiyor gibi gorunuyor (port 5003 dolu) -> ikinci bir kopya baslatilmiyor.");
  } else {
    engel_zed = calistir({calisan_dizin() + "/zed_obstacle_observer"}, false);
    std::printf("[INFO] C++ ZED engel gozlemcisi arka planda baslatildi (pid %d).\n", engel_zed);
  }

  ros->yeni_gps();   // başlama kapısında birikmiş eski ölçümü at

  std::atomic<int> hiz{SPEED_STOP}, direksiyon{STEER_CENTER};
  bool geri_vites = false;
  {
    std::ofstream k(GPS_KILIT_DOSYA);
    k << ::getpid();
  }
  std::atomic<bool> yayin_acik{true};
  std::thread yayinci([&] {
    while (yayin_acik) {
      mqtt.yayinla(MQTT_SURUS_TOPIC, sn(hiz));
      uyu_ms(static_cast<int>(PUB_INTERVAL_S * 500));
      if (!yayin_acik) break;
      mqtt.yayinla(MQTT_SURUS_TOPIC, sn(direksiyon_sn(direksiyon)));
      uyu_ms(static_cast<int>(PUB_INTERVAL_S * 500));
    }
  });
  std::puts("[INFO] Baslatildi, arac hareket ediyor (komut yayini 10 Hz).");

  // ------------------------------------------------------------------ sürüş döngüsü
  std::optional<int> serit_kayip_mod;
  auto serit_kayip_surusu = [&](double gps_kayip_s) {
    const auto [off, guv] = serit.son();
    int32_t mod = SURUS_DUR, pwm = STEER_CENTER;
    double hiz_carpani = 0, agirlik = 0;
    ogaca_fuse_drive(false, STEER_CENTER, false, off, guv, gps_kayip_s, SERIT_GUVEN_ESIK, SERIT_AGIRLIK_MAKS,
                     SERIT_DUZELTME_MAKS_PX, DIREKSIYON_SAPMA_MAKS, SERIT_TEK_MAKS_S, SERIT_TEK_HIZ, &mod, &pwm,
                     &hiz_carpani, &agirlik);
    if (geri_vites || mod != SURUS_SERIT) mod = SURUS_DUR;
    if (mod == SURUS_DUR) {
      hiz = SPEED_STOP;
      direksiyon = STEER_CENTER;
    } else {
      direksiyon = pwm;
      hiz = static_cast<int>(std::lround(SPEED_STOP + (SPEED_FORWARD - SPEED_STOP) * hiz_carpani));
    }
    if (serit_kayip_mod != mod) {
      serit_kayip_mod = mod;
      std::printf("[SURUS] GPS yok (%.1f sn) -> %s\n", gps_kayip_s, SURUS_MOD_ADI[mod]);
    }
  };
  // ESC karşılığı: araç ekranındaki "Sürüşü bitir" (logs/otonom_dur) ya da sinyal
  auto bitir_istendi = [&]() { return g_cikis.load() || komut_al(dur_dosya); };

  bool bitti = false, udp_dur = false;
  size_t son_wp = waypoints.size() - 1;
  GpsKalman kf;
  double cur_lat = std::nan(""), cur_lon = std::nan(""), cur_yon = std::nan("");
  double son_iyi = duvar_s(), son_uyari = 0, son_mod_uyari = 0;
  size_t red_toplam = 0;
  Rota orijinal = waypoints;
  size_t orijinal_son = son_wp;
  double rota_mtime = mtime(rota_csv), rota_kontrol = 0;
  bool nav2_rotada = false;
  std::optional<uint32_t> son_nav2_id;
  int kacis_sayaci = 0;
  std::optional<double> nav2_kapatma, seride_donus_bitis;
  double kacis_sonrasi_bitis = 0;
  bool onceki_rota_duz = true;
  double son_lidar_toggle = 0;
  bool engel_dur_aktif = false;
  std::vector<double> rota_c = ciftler(waypoints);
  // Araç DUR'da ya da bekleme noktasında dururken de GPS filtreye verilir. Eskiden
  // (main.py dahil) bu sürede filtre güncellenmiyor, durmadan önceki hızla aracı ileri
  // tahmin ediyordu; araç kalkınca gerçek konum "sıçrama" diye reddedilip 2 sn sonra
  // "GPS yok -> DUR" ile ikinci kez duruluyordu (benzetimde her DUR'dan sonra ~3 sn).
  auto filtreyi_besle = [&]() {
    const auto f = ros->yeni_gps();
    if (!f) { kf.tahmin(mono_s()); return; }
    if (!f->fix_var) return;
    const FiltreSonucu r = kf.guncelle(f->lat, f->lon, f->t, f->sigma);
    if (r.kabul || r.yeniden) {
      son_iyi = duvar_s();
      cur_lat = r.lat;
      cur_lon = r.lon;
    }
  };
  auto rota_kur = [&](Rota r) {
    waypoints = std::move(r);
    rota_c = ciftler(waypoints);
    son_wp = waypoints.empty() ? 0 : waypoints.size() - 1;
  };

  while (!g_cikis) {
    if (udp_dur_geldi()) { hiz = SPEED_STOP; direksiyon = STEER_CENTER; udp_dur = true; break; }

    // Engel/tabela DUR: C++ ZED gözlemcisi bildirir. Nav2 kaçış manevrasında (ya da
    // engel_kapat bölgesinde) yalnız mesafe kaynaklı DUR'lar yok sayılır; tabela/yaya
    // DUR'u her zaman geçerlidir (Rust ogaca_mission_stop_required).
    bool engel_dur = false;
    char sebep[4096] = {0};
    if (engel) ogaca_status_server_current(engel, &engel_dur, sebep, sizeof sebep);
    const bool dur_gerekli = ogaca_mission_stop_required(
        engel_dur, sebep, nav2_rotada || duvar_s() < kacis_sonrasi_bitis, engel_devre_disi);
    if (dur_gerekli) {
      hiz = SPEED_STOP;
      direksiyon = STEER_CENTER;
      if (!engel_dur_aktif) {
        engel_dur_aktif = true;
        std::printf("[UYARI] ENGEL DUR sinyali (%s) -> arac duruyor (nav2 acik kaliyor).\n", sebep);
      }
      filtreyi_besle();
      uyu_ms(20);
      if (bitir_istendi()) { udp_dur = true; break; }
      continue;
    } else if (engel_dur_aktif) {
      engel_dur_aktif = false;
      std::puts("[INFO] ENGEL DUR sinyali kalkti -> surus devam ediyor.");
    }

    // Rota dosyası arayüzden değiştiyse yeniden yükle (kaçış manevrasında değil)
    if (!nav2_rotada) {
      const double yeni_mtime = mtime(rota_csv);
      if (yeni_mtime != rota_mtime && duvar_s() - rota_kontrol > ROTA_DOSYASI_KONTROL_ARALIGI_S) {
        rota_kontrol = duvar_s();
        auto yeni = rota_oku(rota_csv);
        if (!yeni) {
          std::printf("[ROTA] %s yeniden okunamadi, eski rotada kaliniyor.\n", rota_csv.c_str());
        } else if (!yeni->empty() && std::isfinite(cur_lat)) {
          rota_kur(*yeni);
          orijinal = waypoints;
          orijinal_son = son_wp;
          idx = en_yakin(waypoints, cur_lat, cur_lon, 0, ARAMA_PENCERESI);
          std::printf("[ROTA] %s disk uzerinde degismis, yeniden yuklendi (%zu nokta, baslangic index %zu).\n",
                      rota_csv.c_str(), waypoints.size(), idx);
        }
        rota_mtime = yeni_mtime;
      }
    }

    // Engel var ve Nav2 yeni bir kaçış rotası yayınladıysa ona geç
    if (!nav2_rotada && ros->engel_var_mi()) {
      auto [kid, kacis] = ros->kacis();
      if (kid && kid != son_nav2_id && !kacis.empty() && std::isfinite(cur_lat) && std::isfinite(cur_yon)) {
        Rota aday = kacis_rotasi_hazirla(kacis, orijinal);
        son_nav2_id = kid;
        if (!aday.empty()) {
          ++kacis_sayaci;
          rota_kur(std::move(aday));
          idx = 0;
          nav2_rotada = true;
          if (kacis_sayaci > 1) nav2_kapatma = duvar_s() + 2.0;
          std::printf("[UYARI] NAV2 ROTASI ALINDI (route_id=%u, %zu nokta, %d. kacis) -> bu rota takip edilecek%s\n",
                      *kid, waypoints.size(), kacis_sayaci,
                      kacis_sayaci > 1 ? ", Nav2/RViz2 2 sn sonra kapatilacak." : ".");
        }
      }
    }
    if (nav2_kapatma && duvar_s() >= *nav2_kapatma) {
      nav2_kapatma.reset();
      nav2_tam_kapat();
    }

    const auto fix = ros->yeni_gps();
    const double simdi = duvar_s();
    if (!fix) {
      kf.tahmin(mono_s());
      if (simdi - son_iyi > GPS_STALE_S) serit_kayip_surusu(simdi - son_iyi);
      uyu_ms(20);
      if (bitir_istendi()) { hiz = SPEED_STOP; direksiyon = STEER_CENTER; break; }
      continue;
    }
    if (!fix->fix_var) {
      if (simdi - son_uyari > 1.0) { std::puts("[WARN] GPS fix gecersiz, veri atlaniyor."); son_uyari = simdi; }
      serit_kayip_surusu(simdi - son_iyi);
      continue;
    }
    const FiltreSonucu res = kf.guncelle(fix->lat, fix->lon, fix->t, fix->sigma);
    if (res.yeniden && kf.kabul_sayisi() > 1) {
      std::printf("[WARN] Ust uste red -> filtre son olcumle sifirlandi (sapma %.2fm).\n", res.sicrama);
      son_iyi = simdi;
    } else if (!res.kabul) {
      ++red_toplam;
      if (simdi - son_uyari > 0.5) {
        std::printf("[WARN] GPS sicramasi reddedildi (sapma %.2fm, toplam %zu). Tahminle devam ediliyor.\n",
                    res.sicrama, red_toplam);
        son_uyari = simdi;
      }
      if (simdi - son_iyi > GPS_STALE_S) serit_kayip_surusu(simdi - son_iyi);
    } else {
      son_iyi = simdi;
      const int hedef_hiz = geri_vites ? SPEED_REVERSE : SPEED_FORWARD;
      if (hiz != hedef_hiz) {
        hiz = hedef_hiz;
        std::printf("[INFO] GPS geri geldi -> arac %s viteste devam ediyor.\n", geri_vites ? "geri" : "ileri");
      }
    }
    cur_lat = res.lat;
    cur_lon = res.lon;
    const auto [yon, yon_kaynagi] = yon_kestirici.guncelle(cur_lat, cur_lon);
    const char *yon_kaynak = yon_kaynagi == 0 ? "baslangic-yonu" : yon_kaynagi == 1 ? "konum" : yon_kaynagi == 2 ? "son-bilinen" : "bilinmiyor";
    if (!std::isfinite(yon)) {
      if (simdi - son_mod_uyari > 2.0) { std::puts("[WARN] Hicbir yon kaynagi yok; direksiyon son degerinde tutuluyor."); son_mod_uyari = simdi; }
      continue;
    }
    cur_yon = yon;

    // Bekleme noktaları (kaçış manevrasında değil)
    if (!nav2_rotada) {
      const long bi = ilk_ulasilan(bekleme_c, bekleme_ziyaret, cur_lat, cur_lon, BEKLEME_ESIK_M);
      if (bi >= 0) {
        const auto &b = bekleme[static_cast<size_t>(bi)];
        bekleme_ziyaret[static_cast<size_t>(bi)] = 1;
        std::printf("[UYARI] BEKLEME NOKTASI (%.7f,%.7f) -> %g sn bekleniyor.\n", b.lat, b.lon, b.ek);
        direksiyon = STEER_CENTER;
        hiz = SPEED_STOP;
        const double bitis = duvar_s() + b.ek;
        while (duvar_s() < bitis) {
          if (udp_dur_geldi() || bitir_istendi()) { udp_dur = true; break; }
          filtreyi_besle();
          uyu_ms(20);
        }
        if (!udp_dur) std::puts("[INFO] Bekleme bitti, surus devam ediyor.");
      }
    }
    if (udp_dur) break;

    // Aksiyon noktaları: noktaya 1 m girince ya da ≤6 m yaklaşıp uzaklaşmaya başlayınca tetiklenir
    if (!nav2_rotada) {
      long ai = ilk_ulasilan(aksiyon_c, aksiyon_ziyaret, cur_lat, cur_lon, AKSIYON_ESIK_M);
      if (ai < 0) {
        for (size_t k = 0; k < aksiyon.size(); ++k) {
          if (aksiyon_ziyaret[k]) continue;
          const double d = ogaca_haversine_m(cur_lat, cur_lon, aksiyon[k].lat, aksiyon[k].lon);
          aksiyon_en_yakin[k] = std::min(aksiyon_en_yakin[k], d);
          if (aksiyon_en_yakin[k] <= AKSIYON_YAKIN_GECIS_M && d > aksiyon_en_yakin[k] + 0.5) { ai = static_cast<long>(k); break; }
        }
      }
      if (ai >= 0) {
        const auto &a = aksiyon[static_cast<size_t>(ai)];
        aksiyon_ziyaret[static_cast<size_t>(ai)] = 1;
        if (a.tur == "engel_kapat") {
          engel_devre_disi = true;
          std::printf("[AKSIYON] (%.7f,%.7f) -> ENGEL KAPAT (mesafe-tabanli ENGEL DUR'lar yoksayilir).\n", a.lat, a.lon);
        } else if (a.tur == "engel_ac") {
          engel_devre_disi = engel_kapali;
          std::printf("[AKSIYON] (%.7f,%.7f) -> ENGEL AC.\n", a.lat, a.lon);
        } else if (a.tur == "lidar_kapat") {
          lidar_manuel = true;
          lidar_kapat();
          std::printf("[AKSIYON] (%.7f,%.7f) -> LIDAR KAPAT (otomatik duz/viraj toggle'i devre disi).\n", a.lat, a.lon);
        } else if (a.tur == "lidar_ac") {
          lidar_manuel = false;
          lidar_ac();
          std::printf("[AKSIYON] (%.7f,%.7f) -> LIDAR AC (otomatik duz/viraj toggle'i geri devrede).\n", a.lat, a.lon);
        } else if (a.tur == "geri_vites") {
          geri_vites = true;
          hiz = SPEED_REVERSE;
          std::printf("[AKSIYON] (%.7f,%.7f) -> GERI VITES (SN%04d); Ileri vites noktasina kadar etkin.\n", a.lat, a.lon, SPEED_REVERSE);
        } else if (a.tur == "ileri_vites") {
          geri_vites = false;
          hiz = SPEED_FORWARD;
          std::printf("[AKSIYON] (%.7f,%.7f) -> ILERI VITES (SN%04d).\n", a.lat, a.lon, SPEED_FORWARD);
        } else {
          std::printf("[AKSIYON] (%.7f,%.7f) -> bilinmeyen tur '%s', yoksayildi.\n", a.lat, a.lon, a.tur.c_str());
        }
      }
    }

    double lookahead = LOOKAHEAD_M;
    if (nav2_rotada) lookahead = NAV2_LOOKAHEAD_M;
    else if (seride_donus_bitis && duvar_s() < *seride_donus_bitis) lookahead = SERIDE_DONUS_LOOKAHEAD_M;
    else seride_donus_bitis.reset();

    size_t yeni_idx = idx, hedef_idx = idx;
    double xte = 0, hedef_m = 0, bitis_m = 0;
    bool duz = true;
    if (ogaca_route_follow_step(rota_c.data(), waypoints.size(), cur_lat, cur_lon, idx, ARAMA_PENCERESI, lookahead,
                                ROTA_VIRAJ_ILERI_BAKIS_M, ROTA_VIRAJ_ESIK_DERECE, &yeni_idx, &xte, &hedef_idx,
                                &hedef_m, &duz, &bitis_m) != 0) {
      std::puts("[HATA] Rota takibi hesaplanamadi; arac duruyor.");
      hiz = SPEED_STOP;
      direksiyon = STEER_CENTER;
      uyu_ms(20);
      continue;
    }
    idx = yeni_idx;
    const bool rota_duz = !nav2_rotada && duz;

    // Virajda LiDAR kapanır (gövde/dönüş yanlış engel üretiyordu), düzlükte açılır
    if (!lidar_manuel && rota_duz != onceki_rota_duz && duvar_s() - son_lidar_toggle > LIDAR_TOGGLE_COOLDOWN_S) {
      if (rota_duz) lidar_ac(); else lidar_kapat();
      son_lidar_toggle = duvar_s();
      onceki_rota_duz = rota_duz;
    }

    double s_off = std::nan(""), s_guv = std::nan(""), s_agirlik = std::nan("");
    if (rota_duz) {
      const auto [o, g] = serit.son();
      s_off = o;
      s_guv = g;
      if (g >= SERIT_GUVEN_ESIK) s_agirlik = std::min(SERIT_AGIRLIK_MAKS, g);
    }

    const Nokta hedef = waypoints[hedef_idx];
    const size_t kacis_bitis_esigi = son_wp >= 9 ? son_wp - 9 : 0;
    const bool rota_bitiyor = (nav2_rotada && idx >= kacis_bitis_esigi) ||
                              (!nav2_rotada && idx + 2 >= son_wp && bitis_m < FINISH_DIST_M);
    if (rota_bitiyor) {
      if (nav2_rotada) {
        rota_kur(orijinal);
        son_wp = orijinal_son;
        idx = en_yakin(waypoints, cur_lat, cur_lon, 0, waypoints.size());
        nav2_rotada = false;
        kacis_sonrasi_bitis = duvar_s() + KACIS_SONRASI_DUR_YOKSAY_S;
        seride_donus_bitis = duvar_s() + SERIDE_DONUS_SURE_S;
        std::printf("[INFO] %d. kacis rotasi tamamlandi -> orijinal GPS rotasina donuluyor.\n", kacis_sayaci);
      } else {
        std::puts("[INFO] Rota tamamlandi. Direksiyon ortalaniyor, arac duruyor.");
        direksiyon = STEER_CENTER;
        hiz = SPEED_STOP;
        bitti = true;
        break;
      }
    }

    if (bitir_istendi()) { direksiyon = STEER_CENTER; hiz = SPEED_STOP; break; }

    const int gps_pwm = ogaca_calculate_steering(cur_lat, cur_lon, cur_yon, hedef.lat, hedef.lon,
                                                 STEER_MAX_ANGLE, STEER_MAX_DEVIATION, STEER_DEADBAND_DEG);
    int32_t mod = 1, nihai = gps_pwm;
    double hiz_carpani = 1, agirlik = 0;
    ogaca_fuse_drive(true, gps_pwm, !rota_duz, std::isfinite(s_off) ? s_off : 0.0, std::isfinite(s_guv) ? s_guv : 0.0,
                     0.0, SERIT_GUVEN_ESIK, SERIT_AGIRLIK_MAKS, SERIT_DUZELTME_MAKS_PX, DIREKSIYON_SAPMA_MAKS,
                     SERIT_TEK_MAKS_S, SERIT_TEK_HIZ, &mod, &nihai, &hiz_carpani, &agirlik);
    direksiyon = nihai;

    const std::string kart_modu = mqtt.mod();
    const long long ts = static_cast<long long>(duvar_s() * 1000);
    std::ostringstream satir;
    satir << ts << ',' << opt(cur_lat, 8) << ',' << opt(cur_lon, 8) << ',' << opt(cur_yon, 3) << ',' << hiz << ','
          << hedef_idx << ',' << opt(xte, 3) << ',' << yon_kaynak << ',' << nihai << ','
          << (kart_modu.empty() ? "?" : kart_modu) << ',' << nihai << ',' << (rota_duz ? "True" : "False") << ','
          << opt(s_off, 3) << ',' << opt(s_guv, 3) << ',' << opt(s_agirlik, 3);
    gunluk.yaz(satir.str());

    if (!kart_modu.empty() && kart_modu != "otonom") {
      if (simdi - son_mod_uyari > 2.0) {
        std::printf("[UYARI] Ana kart '%s' modunda! Direksiyon/hiz komutlari UYGULANMIYOR. Araci otonom moda al.\n", kart_modu.c_str());
        son_mod_uyari = simdi;
      }
    } else if (kart_modu.empty() && simdi - son_mod_uyari > 10.0) {
      std::printf("[WARN] Ana karttan mod geri bildirimi gelmiyor (%s); komutlarin uygulanip uygulanmadigi bilinmiyor.\n", MQTT_GB_MOD_TOPIC);
      son_mod_uyari = simdi;
    }
    std::printf("[DEBUG] Konum: (%.7f,%.7f), Heading: %.1f [%s], Idx: %zu, Hedef idx: %zu, RotayaUzaklik: %.2fm, "
                "HedefeUzaklik: %.2fm, Direksiyon: %d, Mod: %s\n",
                cur_lat, cur_lon, cur_yon, yon_kaynak, idx, hedef_idx, xte, hedef_m, nihai,
                SURUS_MOD_ADI[std::clamp(mod, 0, 3)]);

    char json[512];
    std::snprintf(json, sizeof json,
                  "{\"timestamp_ms\": %lld, \"lat\": %.8f, \"lon\": %.8f, \"heading\": %.3f, \"hiz\": %d, \"hedef_idx\": %zu, "
                  "\"xte\": %.3f, \"yon_kaynak\": \"%s\", \"gps_pwm\": %d, \"mod\": \"%s\", \"nihai_SN\": %d}",
                  ts, cur_lat, cur_lon, cur_yon, hiz.load(), hedef_idx, xte, yon_kaynak, nihai,
                  kart_modu.empty() ? "?" : kart_modu.c_str(), nihai);
    ::sendto(llm, json, std::strlen(json), 0, reinterpret_cast<sockaddr *>(&llm_adres), sizeof llm_adres);
    uyu_ms(1);
  }

  // Rota bitti ya da DUR: araç durur ama süreç "Sürüşü bitir"e kadar dur komutunu yayınlamaya devam eder
  if (bitti || udp_dur) {
    hiz = SPEED_STOP;
    direksiyon = STEER_CENTER;
    std::puts(bitti ? "[INFO] ROTA TAMAMLANDI. Cikmak icin arac ekranindan 'Sürüşü bitir'e basin."
                    : "[INFO] ARAC DUR ALGILANDI. Cikmak icin arac ekranindan 'Sürüşü bitir'e basin.");
    while (!bitir_istendi()) uyu_ms(50);
  }

  // Kapanış: önce araç durur
  ::unlink(GPS_KILIT_DOSYA);
  hiz = SPEED_STOP;
  direksiyon = STEER_CENTER;
  yayin_acik = false;
  if (yayinci.joinable()) yayinci.join();
  mqtt.yayinla(MQTT_SURUS_TOPIC, sn(STEER_CENTER));
  uyu_ms(50);
  mqtt.yayinla(MQTT_SURUS_TOPIC, sn(SPEED_STOP));
  uyu_ms(200);
  gunluk.kapat();
  ::close(udp);
  ::close(llm);
  if (engel) ogaca_status_server_stop(engel);
  if (engel_zed > 0) {
    ::kill(engel_zed, SIGTERM);
    for (int i = 0; i < 30; ++i) {
      int d;
      if (waitpid(engel_zed, &d, WNOHANG) == engel_zed) { engel_zed = -1; break; }
      uyu_ms(100);
    }
    if (engel_zed > 0) { ::kill(engel_zed, SIGKILL); waitpid(engel_zed, nullptr, 0); }
  }
  mqtt.durdur();
  std::puts("[INFO] Surus bitti.");
  return kapanis(0);
}
