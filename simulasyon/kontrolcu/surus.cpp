// OGACA simülasyon kontrolcüsü (Gazebo gz-transport).
//
// Gerçek aracın karar kodunu kullanır: Rust çekirdeği (libogaca_ui_core.so)
//   - ogaca_route_follow_step  : rotada ilerleme + hedef nokta
//   - ogaca_calculate_steering : GPS'e göre direksiyon (PWM, 1301 merkez)
//   - ogaca_fuse_drive         : GPS + şerit birleştirme
// Girdiler: /ogaca/gps (NavSat), /world/<dünya>/dynamic_pose/info, /ogaca/kamera_serit (renk) ve /ogaca/kamera_engel (renk + derinlik).
// Çıktı: /ogaca/cmd_vel.
//
// İki kullanım:
//   - tek seferlik (varsayılan): hemen sürer, rota bitince sonuç yazıp çıkar (baslat.sh)
//   - --sunucu: araç ekranı başlatır (ogaca_ekran). Ekranın "Otonom sür" düğmesini
//     (navigation/logs/otonom_basla dosyası) bekler, "Sürüşü bitir"i (otonom_dur) dinler.
//     stdout'a ekranın okuduğu telemetri JSON'unu (operator_telemetry_bridge ile aynı
//     alanlar) basar ve ön kamerayı navigation/logs/*_zed_goruntu.jpg dosyalarına yazar.
//
// ŞERİT: şerit sapması yer gerçeğinden hesaplanır (kusursuz algılayıcı yerine).
// Kamera görüntüsünden gerçek şerit algılama bağlanana kadar böyle.
#include <gz/msgs/image.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/material_color.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/msgs/navsat.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/twist.pb.h>
#include <gz/transport/Node.hh>

#include <arpa/inet.h>
#include <jpeglib.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <array>
#include <deque>
#include <unordered_set>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

extern "C" {
int32_t ogaca_route_follow_step(const double *coordinates, size_t point_count, double latitude,
    double longitude, size_t start_index, size_t search_window, double lookahead_m,
    double straight_lookahead_m, double straight_threshold_deg, size_t *output_index,
    double *output_cross_track_m, size_t *output_target_index, double *output_target_distance_m,
    bool *output_straight, double *output_finish_distance_m);
int32_t ogaca_smooth_route(const double *coordinates, size_t point_count, size_t window, double *output_coordinates,
    size_t output_capacity, size_t *output_count);
int32_t ogaca_blend_route_end(const double *escape_coordinates, size_t escape_count, const double *original_coordinates,
    size_t original_count, size_t blend_count, double max_weight, double *output_coordinates, size_t output_capacity,
    size_t *output_count);
bool ogaca_mission_stop_required(bool stop_active, const char *reason, bool nav2_maneuver, bool distance_disabled);
int32_t ogaca_calculate_steering(double lat, double lon, double heading, double tlat, double tlon,
    double max_angle, double max_deviation, double deadband_deg);
int32_t ogaca_fuse_drive(bool gps_valid, double gps_steering, bool on_turn, double lane_offset,
    double lane_confidence, double gps_lost_s, double lane_threshold, double lane_weight_max,
    double lane_correction_max_px, double steering_max_deviation, double lane_only_max_s,
    double lane_only_speed, int32_t *output_mode, int32_t *output_steering_pwm,
    double *output_speed_scale, double *output_lane_weight);
}

// ogaca_sim ve main.py ile aynı sabitler
static const double STEER_MAX_ANGLE = 40.0, STEER_MAX_DEVIATION = 90.0, STEER_DEADBAND_DEG = 7.0;
static const double NAV2_LOOKAHEAD_M = 1.0, SERIDE_DONUS_LOOKAHEAD_M = 6.0, SERIDE_DONUS_SURE_S = 4.0;   // navigation/main.py ile aynı
static const double LOOKAHEAD_M = 3.0, VIRAJ_ILERI_BAKIS_M = 8.0, VIRAJ_ESIK_DERECE = 8.0;
static const double TEKER_ACISI_MAKS_DEG = 44.0;  // ±100 PWM; Nav2 minimum_turning_radius 1.8 m + dingil 1.74 m ile tutarlı (atan(1.74/1.8))
static const double DINGIL_MESAFESI_M = 1.74;   // auto_avoidance.yaml wheelbase_m
static const double HIZ_MPS = 1.2;
static const double SERIT_YARIM_GENISLIK_M = 1.75;
// navigation/main.py ile AYNI: şerit güvenilir değil, GPS ağırlıklı
static const double SERIT_GUVEN_ESIK = 0.5, SERIT_AGIRLIK_MAKS = 0.30;
static const double FINISH_DIST_M = 1.0;
static const double R_ENLEM = 111132.92, R_BOYLAM = 111412.84;
// Yaya geçidi (park girişinin 6 m öncesi) — rust/crates/ogaca_sim/src/bin/dunya_uret.rs ile AYNI değerler
static const double CW_CX = 20.700, CW_CY = -19.027, CW_YAW_DEG = 43.6;   // merkez (m) ve yol yönü
static const double CW_BASLANGIC_T = -3.82, CW_BITIS_T = 4.0;         // yaya başlangıç (kullanıcı konumu: X 23.3339, Y -21.7933) / karşı kaldırım (yola dik, sol +)
static const double YAYA_YURUME_MPS = 1.5;                            // yaya geçitten bu hızla düz geçer
static const double YAYA_KAMERA_ONU_M = 1.21, YAYA_ALGI_M = 1.5;      // engel kamerası araç merkezinin 1.21 m önünde; engel algısı 1.5 m
static const double LAT0 = 40.7903189, LON0 = 29.5089511;  // dünya orijini (gebze.csv ilk nokta)

static std::mutex kilit;
static double g_lat = 0, g_lon = 0, g_x = 0, g_y = 0, g_yaw = 0;
static std::chrono::steady_clock::time_point g_gps_t{};
static bool g_gps_var = false, g_poz_var = false;

static double now_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
static bool dosya_var(const std::string &yol) { struct stat st; return stat(yol.c_str(), &st) == 0; }
// Arayüzün bıraktığı komut dosyasını tüketir (main.py'deki _komut_al ile aynı)
static bool komut_al(const std::string &yol) { return dosya_var(yol) && unlink(yol.c_str()) == 0; }

// ---- ön kamera → JPEG (arayüzün Kameralar bölümü navigation/logs/*_zed_goruntu.jpg okur)
static std::string g_goruntu_dizin;

// RGB kareyi bellekte JPEG'e kodlar (1280x720 için iki kez kodlamak gereksizdi)
static std::vector<unsigned char> jpeg_kodla(const unsigned char *rgb, int w, int h) {
  unsigned char *cikti = nullptr; unsigned long boyut = 0;
  jpeg_compress_struct c; jpeg_error_mgr e;
  c.err = jpeg_std_error(&e);
  jpeg_create_compress(&c);
  jpeg_mem_dest(&c, &cikti, &boyut);
  c.image_width = w; c.image_height = h; c.input_components = 3; c.in_color_space = JCS_RGB;
  jpeg_set_defaults(&c); jpeg_set_quality(&c, 75, TRUE);
  jpeg_start_compress(&c, TRUE);
  while (c.next_scanline < c.image_height) {
    JSAMPROW satir = const_cast<unsigned char *>(rgb + (size_t)c.next_scanline * w * 3);
    jpeg_write_scanlines(&c, &satir, 1);
  }
  jpeg_finish_compress(&c);
  std::vector<unsigned char> v(cikti, cikti + boyut);
  jpeg_destroy_compress(&c); free(cikti);
  return v;
}

// Arayüzün okuduğu dosyaya atomik yaz (yarım dosya okunmasın)
static void dosyaya_yaz(const std::string &yol, const std::vector<unsigned char> &veri) {
  const std::string gecici = yol + ".tmp";
  FILE *f = fopen(gecici.c_str(), "wb");
  if (!f) return;
  fwrite(veri.data(), 1, veri.size(), f);
  fclose(f);
  rename(gecici.c_str(), yol.c_str());
}

// Şerit gözlemcisi (serit_zed_gozlemci.py) sonucu
static std::mutex g_serit_kilit;
static double g_serit_offset = 0, g_serit_guven = 0;
static double g_serit_zaman = -1e9;
static const double SERIT_BAYAT_S = 1.0;  // serit_durum_kanali.py DURUM_STALE_S ile aynı

// Her kamera için son kare (BGR) ve sıra numarası: kare sunucusu istemcilere gönderir
struct KareKaynagi {
  std::mutex kilit;
  std::vector<unsigned char> bgr;
  uint32_t w = 0, h = 0;
  std::atomic<uint64_t> sira{0};
  std::atomic<int> istemci{0};
  std::vector<float> derinlik;          // yalnız engel kamerası: son derinlik karesi (m)
  std::atomic<double> son{0};           // son işlenen kare zamanı (10 kare/sn sınırı)
};
static KareKaynagi g_serit_kamera, g_engel_kamera;

// Engel gözlemcisi (zed_obstacle_observer) DUR/SERBEST gönderir; 3 sn bayatsa yok sayılır
static std::mutex g_engel_kilit;
static bool g_engel_dur = false;
static std::string g_engel_sebep;
static double g_engel_zaman = -1e9;
static const double ENGEL_BAYAT_S = 3.0;

// Gazebo'da ↻ (sıfırla) basılırsa benzetim saati geriye gider: kontrolcü de sıfırlanır
static std::atomic<bool> g_dunya_sifirlandi{false};
static double g_sim_t = 0;

// Sensör hızları (gerçek köprüdeki HzCounter gibi: son 1 saniyedeki mesaj sayısı)
struct HzSayac {
  std::mutex kilit;
  std::deque<double> zamanlar;
  void vur() { std::lock_guard<std::mutex> l(kilit); const double t = now_s_(); zamanlar.push_back(t); while (!zamanlar.empty() && t - zamanlar.front() > 1.0) zamanlar.pop_front(); }
  double hz() { std::lock_guard<std::mutex> l(kilit); const double t = now_s_(); while (!zamanlar.empty() && t - zamanlar.front() > 1.0) zamanlar.pop_front(); return (double)zamanlar.size(); }
  static double now_s_() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
};
static HzSayac g_imu_hz, g_gps_hz;

// RS-LiDAR 16: araç çerçevesinde nokta listesi (operator_telemetry_bridge ile aynı süzgeç: 25 m menzil, 0.25 m hücre, en çok 2500, 2 Hz).
// Sürücü kapalıyken (lidar_kapat davranışı ya da arayüzden durdur) bulut gelmez; açılınca ~3 sn sonra (sensör başlatma) gelir.
static std::mutex g_lidar_kilit;
static std::vector<std::array<float, 3>> g_lidar_noktalar;
static double g_lidar_zaman = -1e9, g_lidar_son_islem = 0;
static std::atomic<bool> g_lidar_surucu{true};
static std::atomic<double> g_lidar_hazir_zaman{0};     // bu zamandan önce (açılış gecikmesi) bulut yok sayılır
static const double LIDAR_X = 1.21, LIDAR_Y = 0.02;   // araç merkezine göre (model.sdf)
static const double LIDAR_MENZIL_M = 25.0, LIDAR_HUCRE_M = 0.25;
static const size_t LIDAR_EN_COK = 2500;
static const double LIDAR_ACILIS_GECIKME_S = 3.0;

// ---- Nav2 köprüsü (TCP 5603): Docker içindeki sim_ros_koprusu.py bağlanır; GPS/LiDAR gerçek ROS topic'lerine dönüşür,
// auto_avoidance_supervisor'un kaçış rotası ve durumu geri gelir. Çerçeve: uint8 tür, uint32 uzunluk, yük.
static std::mutex g_kopru_kilit;
static int g_kopru_fd = -1;
static std::mutex g_kacis_kilit;
static int g_kacis_id = -1;
static std::vector<double> g_kacis_nokta;   // [lat, lon, ...]
static std::string g_av_durum;
static double g_av_zaman = -1e9;
static bool kopru_bagli() { std::lock_guard<std::mutex> l(g_kopru_kilit); return g_kopru_fd >= 0; }
static void kopru_gonder(uint8_t tur, const void *yuk, uint32_t n) {
  std::lock_guard<std::mutex> l(g_kopru_kilit);
  if (g_kopru_fd < 0) return;
  std::vector<char> b(5 + n);
  b[0] = (char)tur; memcpy(&b[1], &n, 4); if (n) memcpy(&b[5], yuk, n);
  size_t g = 0;
  while (g < b.size()) {
    ssize_t r = send(g_kopru_fd, b.data() + g, b.size() - g, MSG_NOSIGNAL);
    if (r <= 0) { close(g_kopru_fd); g_kopru_fd = -1; return; }
    g += (size_t)r;
  }
}
static double g_lidar_ros_son = 0;

static void lidar_surucu_ayarla(bool acik) {
  if (g_lidar_surucu.exchange(acik) == acik) return;
  if (acik) g_lidar_hazir_zaman = now_s() + LIDAR_ACILIS_GECIKME_S;
  else { std::lock_guard<std::mutex> l(g_lidar_kilit); g_lidar_noktalar.clear(); }
}

static void lidar_geldi(const gz::msgs::PointCloudPacked &m) {
  const double t = now_s();
  if (!g_lidar_surucu.load() || t < g_lidar_hazir_zaman.load()) return;
  int ox = -1, oy = -1, oz = -1;
  for (const auto &f : m.field()) { if (f.name() == "x") ox = (int)f.offset(); else if (f.name() == "y") oy = (int)f.offset(); else if (f.name() == "z") oz = (int)f.offset(); }
  if (ox < 0 || oy < 0 || oz < 0 || m.point_step() == 0) return;
  if (t - g_lidar_ros_son >= 0.1 && kopru_bagli()) {   // Nav2 için ham bulut (sensör çerçevesi, kendi gövdesi süzülmüş), 10 Hz
    g_lidar_ros_son = t;
    const size_t n = m.data().size() / m.point_step();
    const char *d = m.data().data();
    std::vector<float> f; f.reserve(n * 3);
    for (size_t i = 0; i < n; ++i) {
      float xl, yl, zl;
      memcpy(&xl, d + i * m.point_step() + ox, 4); memcpy(&yl, d + i * m.point_step() + oy, 4); memcpy(&zl, d + i * m.point_step() + oz, 4);
      if (!std::isfinite(xl) || !std::isfinite(yl) || !std::isfinite(zl)) continue;
      const double x = LIDAR_X + xl, y = LIDAR_Y + yl;
      if (x > -1.30 && x < 1.30 && std::fabs(y) < 0.75 && zl > -1.25 && zl < 0.30) continue;
      f.push_back(xl); f.push_back(yl); f.push_back(zl);
    }
    kopru_gonder(2, f.data(), (uint32_t)(f.size() * 4));
  }
  if (t - g_lidar_son_islem < 0.5) return;                 // 2 Hz
  g_lidar_son_islem = t;
  const size_t adet = m.data().size() / m.point_step();
  const char *d = m.data().data();
  std::vector<std::array<float, 3>> noktalar;
  std::unordered_set<int64_t> dolu;
  for (size_t i = 0; i < adet && noktalar.size() < LIDAR_EN_COK; ++i) {
    float xl, yl, zl;
    memcpy(&xl, d + i * m.point_step() + ox, 4); memcpy(&yl, d + i * m.point_step() + oy, 4); memcpy(&zl, d + i * m.point_step() + oz, 4);
    if (!std::isfinite(xl) || !std::isfinite(yl) || !std::isfinite(zl)) continue;
    const double x = LIDAR_X + xl, y = LIDAR_Y + yl;
    // Aracın kendi gövdesi (gerçek sürücüdeki lidarMinRange gibi): araç dikdörtgeninin içindekileri ele
    if (x > -1.30 && x < 1.30 && std::fabs(y) < 0.75 && zl > -1.25 && zl < 0.30) continue;
    if (std::hypot(x, y) > LIDAR_MENZIL_M || zl < -3.0 || zl > 3.0) continue;
    const int64_t ix = (int64_t)std::floor(x / LIDAR_HUCRE_M), iy = (int64_t)std::floor(y / LIDAR_HUCRE_M);
    if (!dolu.insert((ix << 32) ^ (iy & 0xffffffff)).second) continue;
    noktalar.push_back({(float)x, (float)y, zl});
  }
  std::lock_guard<std::mutex> l(g_lidar_kilit);
  g_lidar_noktalar = std::move(noktalar);
  g_lidar_zaman = t;
}

// Yaya (Gazebo modeli "yaya") konumu
static double g_yx = 0, g_yy = 0, g_yyaw = 0;
static bool g_yaya_var = false;

static void kamera_isle(KareKaynagi &k, bool serit, const gz::msgs::Image &m) {
  if (m.pixel_format_type() != gz::msgs::PixelFormatType::RGB_INT8) return;
  const double t = now_s();
  if (t - k.son.load() < 0.1) return;  // en çok 10 görüntü/sn
  k.son = t;
  const auto *v = reinterpret_cast<const unsigned char *>(m.data().data());
  const size_t n = (size_t)m.width() * m.height();
  if (k.istemci.load() > 0) {  // gözlemci bağlıysa BGR kareyi sun
    std::lock_guard<std::mutex> l(k.kilit);
    k.bgr.resize(n * 3);
    for (size_t i = 0; i < n; ++i) { k.bgr[i * 3] = v[i * 3 + 2]; k.bgr[i * 3 + 1] = v[i * 3 + 1]; k.bgr[i * 3 + 2] = v[i * 3]; }
    k.w = m.width(); k.h = m.height();
    ++k.sira;
  }
  if (g_goruntu_dizin.empty()) return;
  // İlgili gözlemci (şerit: YOLOPv2, engel: zed_obstacle_observer) çizimli görüntüyü yazıyorsa ona dokunma
  bool gozlemci_var;
  if (serit) { std::lock_guard<std::mutex> l(g_serit_kilit); gozlemci_var = t - g_serit_zaman < 3.0; }
  else { std::lock_guard<std::mutex> l(g_engel_kilit); gozlemci_var = t - g_engel_zaman < 3.0; }
  if (gozlemci_var) return;
  dosyaya_yaz(g_goruntu_dizin + (serit ? "/serit_zed_goruntu.jpg" : "/engel_zed_goruntu.jpg"), jpeg_kodla(v, m.width(), m.height()));
}

static void derinlik_geldi(const gz::msgs::Image &m) {
  if (m.pixel_format_type() != gz::msgs::PixelFormatType::R_FLOAT32 || g_engel_kamera.istemci.load() == 0) return;
  const size_t n = (size_t)m.width() * m.height();
  if (m.data().size() != n * 4) return;
  std::lock_guard<std::mutex> l(g_engel_kamera.kilit);
  g_engel_kamera.derinlik.resize(n);
  memcpy(g_engel_kamera.derinlik.data(), m.data().data(), n * 4);
}

static void saat_geldi(const gz::msgs::Clock &m) {
  const double t = m.sim().sec() + m.sim().nsec() * 1e-9;
  if (t < g_sim_t - 0.5) g_dunya_sifirlandi = true;   // zaman geri sardı: dünya sıfırlandı
  g_sim_t = t;
}

// Trafik ışıkları: dunya_uret'in yazdığı <dünya>_isiklar.txt (model adı + faz kayması s).
// Döngü 40 s (dunya_uret ISIK_DONGU_S): kırmızı 17 s, kırmızı+sarı 2 s, yeşil 18 s, sarı 3 s.
// Yanan lamba Gazebo'da /world/<dünya>/material_color ile parlatılır; durum /ogaca/isiklar'a
// JSON olarak yayınlanır (ör. {"isik0":"kirmizi","isik1":"yesil"}).
static void isik_dongusu(gz::transport::Node *node, std::string dunya, std::string dosya) {
  std::ifstream f(dosya);
  if (!f) return;
  std::vector<std::pair<std::string, double>> isiklar;
  for (std::string satir; std::getline(f, satir);) {
    if (satir.empty() || satir[0] == '#') continue;
    char ad[64]; double faz = 0;
    if (sscanf(satir.c_str(), "%63s %lf", ad, &faz) == 2) isiklar.emplace_back(ad, faz);
  }
  if (isiklar.empty()) return;
  printf("Trafik ışıkları: %zu ışık, 40 s döngü\n", isiklar.size());
  auto renk_pub = node->Advertise<gz::msgs::MaterialColor>("/world/" + dunya + "/material_color");
  auto durum_pub = node->Advertise<gz::msgs::StringMsg>("/ogaca/isiklar");
  struct Lamba { const char *ad; float r, g, b; };
  const Lamba lambalar[3] = {{"kirmizi", 1.0f, 0.08f, 0.05f}, {"sari", 1.0f, 0.75f, 0.05f}, {"yesil", 0.1f, 1.0f, 0.3f}};
  auto evre = [](double t) {  // yanan lambalar: bit 0 kırmızı, 1 sarı, 2 yeşil
    t = std::fmod(t, 40.0); if (t < 0) t += 40.0;
    if (t < 17.0) return 1; if (t < 19.0) return 3; if (t < 37.0) return 4; return 2;
  };
  std::vector<int> onceki(isiklar.size(), -1);
  double son_tam = -1e9, son_durum = -1e9;
  while (true) {
    const double t = g_sim_t;
    const bool tazele = t - son_tam > 5.0 || t < son_tam;  // Gazebo geç açılır/sıfırlanırsa yeniden gönder
    if (tazele) son_tam = t;
    std::string json = "{";
    for (size_t i = 0; i < isiklar.size(); ++i) {
      const int e = evre(t + isiklar[i].second);
      json += (i ? ",\"" : "\"") + isiklar[i].first + "\":\"" + (e == 1 ? "kirmizi" : e == 3 ? "kirmizi_sari" : e == 4 ? "yesil" : "sari") + "\"";
      if (e == onceki[i] && !tazele) continue;
      onceki[i] = e;
      for (int k = 0; k < 3; ++k) {
        const Lamba &l = lambalar[k];
        const bool yanik = e & (1 << k);
        const float c = yanik ? 1.0f : 0.22f;
        gz::msgs::MaterialColor m;
        m.mutable_entity()->set_name(isiklar[i].first + "::link::" + l.ad);
        m.mutable_entity()->set_type(gz::msgs::Entity::VISUAL);
        for (auto *col : {m.mutable_ambient(), m.mutable_diffuse()}) { col->set_r(l.r * c); col->set_g(l.g * c); col->set_b(l.b * c); col->set_a(1); }
        auto *em = m.mutable_emissive();
        em->set_r(yanik ? l.r : 0); em->set_g(yanik ? l.g : 0); em->set_b(yanik ? l.b : 0); em->set_a(1);
        m.set_entity_match(gz::msgs::MaterialColor::FIRST);
        renk_pub.Publish(m);
      }
    }
    json += "}";
    if (t - son_durum >= 0.5 || t < son_durum) {
      son_durum = t;
      gz::msgs::StringMsg d; d.set_data(json); durum_pub.Publish(d);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
}

static int dinle(int port) {
  int s = socket(AF_INET, SOCK_STREAM, 0);
  int bir = 1; setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &bir, sizeof bir);
  sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons((uint16_t)port); inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
  if (bind(s, (sockaddr *)&a, sizeof a) != 0 || listen(s, 4) != 0) { close(s); return -1; }
  return s;
}

// 5603: Nav2 köprüsü (Docker içi ROS 2 düğümü). Gelen: 10 = kaçış rotası JSON, 11 = avoidance durumu
static void kopru_sunucusu(int sunucu_fd) {
  while (true) {
    int fd = accept(sunucu_fd, nullptr, nullptr);
    if (fd < 0) continue;
    int bir = 1; setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &bir, sizeof bir);
    timeval tv{1, 0}; setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    { std::lock_guard<std::mutex> l(g_kopru_kilit); if (g_kopru_fd >= 0) close(g_kopru_fd); g_kopru_fd = fd; }
    printf("Nav2 köprüsü bağlandı.\n");
    std::thread([fd] {
      auto oku = [&](void *p, size_t n) { size_t g = 0; while (g < n) { ssize_t r = recv(fd, (char *)p + g, n - g, 0); if (r <= 0) return false; g += (size_t)r; } return true; };
      while (true) {
        uint8_t baslik[5];
        if (!oku(baslik, 5)) break;
        uint32_t n; memcpy(&n, baslik + 1, 4);
        if (n > (16u << 20)) break;
        std::string yuk(n, '\0');
        if (n && !oku(&yuk[0], n)) break;
        if (baslik[0] == 11) { std::lock_guard<std::mutex> l(g_kacis_kilit); g_av_durum = yuk; g_av_zaman = now_s(); }
        else if (baslik[0] == 10) {
          // {"id":N,"noktalar":[[lat,lon],...]}
          std::vector<double> nk; int id = -1;
          const size_t a = yuk.find("\"id\":"); if (a != std::string::npos) id = atoi(yuk.c_str() + a + 5);
          const size_t b = yuk.find("[[");
          if (b != std::string::npos) {
            const char *p = yuk.c_str() + b + 1;
            while ((p = strchr(p, '[')) != nullptr) { double la, lo; if (sscanf(p, "[%lf,%lf]", &la, &lo) == 2) { nk.push_back(la); nk.push_back(lo); } ++p; }
          }
          std::lock_guard<std::mutex> l(g_kacis_kilit); g_kacis_id = id; g_kacis_nokta = std::move(nk);
        }
      }
      std::lock_guard<std::mutex> l(g_kopru_kilit);
      if (g_kopru_fd == fd) { close(fd); g_kopru_fd = -1; printf("Nav2 köprüsü koptu.\n"); }
    }).detach();
  }
}

// 5601: şerit kamerası renk, 5602: engel kamerası renk + derinlik (simulasyon/zed_kamera_sim kütüphanesi bağlanır)
static void kare_sunucusu(int sunucu_fd, bool derinlikli) {
  KareKaynagi &k = derinlikli ? g_engel_kamera : g_serit_kamera;
  while (true) {
    int fd = accept(sunucu_fd, nullptr, nullptr);
    if (fd < 0) continue;
    std::thread([fd, derinlikli, &k] {
      int bir = 1; setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &bir, sizeof bir);
      ++k.istemci;
      uint64_t gorulen = k.sira.load();
      while (true) {
        if (k.sira.load() == gorulen) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); continue; }
        std::vector<unsigned char> kopya; uint32_t w, h;
        {
          std::lock_guard<std::mutex> l(k.kilit); kopya = k.bgr; w = k.w; h = k.h; gorulen = k.sira.load();
          if (derinlikli) {  // derinlik de aynı mesajda: BGR'nin ardından w*h float32 (m)
            if (k.derinlik.size() != (size_t)w * h) continue;
            const unsigned char *d = reinterpret_cast<const unsigned char *>(k.derinlik.data());
            kopya.insert(kopya.end(), d, d + k.derinlik.size() * 4);
          }
        }
        uint32_t baslik[2] = {w, h};
        if (send(fd, baslik, sizeof baslik, MSG_NOSIGNAL) != (ssize_t)sizeof baslik) break;
        size_t gonderilen = 0; bool hata = false;
        while (gonderilen < kopya.size()) {
          ssize_t r = send(fd, kopya.data() + gonderilen, kopya.size() - gonderilen, MSG_NOSIGNAL);
          if (r <= 0) { hata = true; break; }
          gonderilen += (size_t)r;
        }
        if (hata) break;
      }
      --k.istemci; close(fd);
    }).detach();
  }
}

// 5008: engel gözlemcisinin DUR/SERBEST durumu; satır satır {"durum":"DUR","sebep":"mesafe<1.5m"}
// (rust/crates/ogaca_ui_core/src/status_channel.rs ile aynı protokol)
static void engel_sunucusu(int sunucu_fd) {
  while (true) {
    int fd = accept(sunucu_fd, nullptr, nullptr);
    if (fd < 0) continue;
    std::thread([fd] {
      std::string tampon; char b[512];
      while (true) {
        ssize_t r = recv(fd, b, sizeof b, 0);
        if (r <= 0) break;
        tampon.append(b, (size_t)r);
        size_t p;
        while ((p = tampon.find('\n')) != std::string::npos) {
          const std::string satir = tampon.substr(0, p); tampon.erase(0, p + 1);
          const bool dur = satir.find("\"DUR\"") != std::string::npos;
          if (!dur && satir.find("\"SERBEST\"") == std::string::npos) continue;
          std::string sebep;
          const size_t k = satir.find("\"sebep\"");
          if (k != std::string::npos) {
            const size_t q1 = satir.find('"', satir.find(':', k) + 1);
            const size_t q2 = q1 == std::string::npos ? q1 : satir.find('"', q1 + 1);
            if (q2 != std::string::npos) sebep = satir.substr(q1 + 1, q2 - q1 - 1);
          }
          std::lock_guard<std::mutex> l(g_engel_kilit);
          g_engel_dur = dur; g_engel_sebep = sebep; g_engel_zaman = now_s();
        }
      }
      close(fd);
    }).detach();
  }
}

// 5009: şerit gözlemcisinin sonucu; satır satır {"offset":..,"guven":..}
// (navigation/serit_durum_kanali.py ile aynı protokol)
static void serit_sunucusu(int sunucu_fd) {
  while (true) {
    int fd = accept(sunucu_fd, nullptr, nullptr);
    if (fd < 0) continue;
    std::thread([fd] {
      std::string tampon; char b[512];
      while (true) {
        ssize_t r = recv(fd, b, sizeof b, 0);
        if (r <= 0) break;
        tampon.append(b, (size_t)r);
        size_t p;
        while ((p = tampon.find('\n')) != std::string::npos) {
          const std::string satir = tampon.substr(0, p); tampon.erase(0, p + 1);
          const size_t o = satir.find("\"offset\""), g = satir.find("\"guven\"");
          if (o == std::string::npos || g == std::string::npos) continue;
          const double off = atof(satir.c_str() + satir.find(':', o) + 1), gv = atof(satir.c_str() + satir.find(':', g) + 1);
          std::lock_guard<std::mutex> l(g_serit_kilit);
          // navigation/serit_durum_kanali.py ile aynı: son 5 ölçümün ortancası (tek karelik sıçramaları eler)
          static std::vector<double> offs, guvs;
          if (now_s() - g_serit_zaman > 1.0) { offs.clear(); guvs.clear(); }
          offs.push_back(std::fmax(-1.0, std::fmin(1.0, off))); guvs.push_back(std::fmax(0.0, std::fmin(1.0, gv)));
          if (offs.size() > 5) { offs.erase(offs.begin()); guvs.erase(guvs.begin()); }
          auto medyan = [](std::vector<double> v) { std::sort(v.begin(), v.end()); return v[v.size() / 2]; };
          g_serit_offset = medyan(offs); g_serit_guven = medyan(guvs);
          g_serit_zaman = now_s();
        }
      }
      close(fd);
    }).detach();
  }
}

// ---- davranış (aksiyon) noktaları: navigation/aksiyon_noktalari.csv (lat,lon,tur), arayüzden (Rota → Davranışlar) kaydedilir.
// navigation/main.py ile aynı kural: araç noktaya 1 m yaklaşınca bir kez uygulanır.
// Burada yalnız engel_kapat / engel_ac uygulanır (viraj davranışları bunlar).
struct Aksiyon { double x, y; std::string tur; bool ziyaret; double en_yakin = 1e18; };
static const double AKSIYON_ESIK_M = 1.0;

static std::vector<Aksiyon> aksiyonlari_oku(const std::string &dosya) {
  std::vector<Aksiyon> v;
  std::ifstream f(dosya);
  std::string satir; std::getline(f, satir);   // başlık
  const double r_boylam = R_BOYLAM * std::cos(LAT0 * M_PI / 180.0);
  while (std::getline(f, satir)) {
    std::vector<std::string> a; std::stringstream ss(satir); std::string h;
    while (std::getline(ss, h, ',')) a.push_back(h);
    if (a.size() < 3) continue;
    v.push_back({(atof(a[1].c_str()) - LON0) * r_boylam, (atof(a[0].c_str()) - LAT0) * R_ENLEM, a[2], false});
  }
  return v;
}

// ---- rota
struct Rota {
  std::vector<double> latlon;  // [lat, lon, lat, lon...]
  std::vector<double> xy;      // yerel düzlem (m)
  double uzunluk = 0;
  size_t nokta() const { return latlon.size() / 2; }
};

static void rota_xy_hesapla(Rota &r) {
  const double r_boylam = R_BOYLAM * std::cos(LAT0 * M_PI / 180.0);
  r.xy.clear(); r.uzunluk = 0;
  for (size_t i = 0; i < r.nokta(); ++i) {
    r.xy.push_back((r.latlon[i * 2 + 1] - LON0) * r_boylam);
    r.xy.push_back((r.latlon[i * 2] - LAT0) * R_ENLEM);
    if (i) r.uzunluk += std::hypot(r.xy[i * 2] - r.xy[i * 2 - 2], r.xy[i * 2 + 1] - r.xy[i * 2 - 1]);
  }
}

static bool rota_duz(Rota &r, double metre) {
  const double r_boylam = R_BOYLAM * std::cos(LAT0 * M_PI / 180.0);
  r.latlon.clear();
  for (double x = 0; x <= metre; x += 1.0) { r.latlon.push_back(LAT0); r.latlon.push_back(LON0 + x / r_boylam); }
  rota_xy_hesapla(r);
  return true;
}

// CSV: enlem/boylam sütunları başlıktan bulunur (latitude,longitude | lat,lon)
static bool rota_csv(Rota &r, const std::string &dosya, std::string &hata) {
  std::ifstream f(dosya);
  if (!f) { hata = "rota dosyası açılamadı: " + dosya; return false; }
  std::string satir; std::getline(f, satir);
  std::vector<std::string> bas; { std::stringstream ss(satir); std::string h; while (std::getline(ss, h, ',')) bas.push_back(h); }
  int la = -1, lo = -1;
  for (size_t i = 0; i < bas.size(); ++i) {
    if (bas[i] == "lat" || bas[i] == "latitude") la = (int)i;
    if (bas[i] == "lon" || bas[i] == "longitude") lo = (int)i;
  }
  if (la < 0 || lo < 0) { hata = "rota dosyasında enlem/boylam sütunu yok"; return false; }
  r.latlon.clear();
  while (std::getline(f, satir)) {
    std::vector<std::string> a; std::stringstream ss(satir); std::string h;
    while (std::getline(ss, h, ',')) a.push_back(h);
    if ((int)a.size() <= std::max(la, lo)) continue;
    r.latlon.push_back(atof(a[la].c_str())); r.latlon.push_back(atof(a[lo].c_str()));
  }
  if (r.nokta() < 2) { hata = "rotada yeterli nokta yok"; return false; }
  rota_xy_hesapla(r);
  return true;
}

static std::string json_sayi(double v, int n) {
  if (!std::isfinite(v)) return "null";
  char b[48]; snprintf(b, sizeof b, "%.*f", n, v); return b;
}

int main(int argc, char **argv) {
  double gps_sapma_m = 0.0;   // GPS'e eklenen yanal hata (şeridin etkisini görmek için)
  bool serit_acik = true, sunucu = false;
  bool serit_yer_gercegi = false;  // gözlemci yerine yer gerçeği (tek seferlik testte)
  double sure_s = 90.0, rota_m = 100.0;
  std::string rota_dosya;                 // boşsa düz hat
  std::string dunya = "duz_yol";          // Gazebo dünya adı (poz konusu buradan)
  std::string kok;                        // proje kökü (--sunucu için)
  for (int i = 1; i < argc; ++i) {
    if (!strcmp(argv[i], "--gps-sapma") && i + 1 < argc) gps_sapma_m = atof(argv[++i]);
    else if (!strcmp(argv[i], "--serit-kapali")) serit_acik = false;
    else if (!strcmp(argv[i], "--sure") && i + 1 < argc) sure_s = atof(argv[++i]);
    else if (!strcmp(argv[i], "--rota-m") && i + 1 < argc) rota_m = atof(argv[++i]);
    else if (!strcmp(argv[i], "--rota") && i + 1 < argc) rota_dosya = argv[++i];
    else if (!strcmp(argv[i], "--dunya") && i + 1 < argc) dunya = argv[++i];
    else if (!strcmp(argv[i], "--kok") && i + 1 < argc) kok = argv[++i];
    else if (!strcmp(argv[i], "--sunucu")) sunucu = true;
    else if (!strcmp(argv[i], "--serit-yer-gercegi")) serit_yer_gercegi = true;
    else {
      fprintf(stderr, "kullanım: surus [--gps-sapma m] [--serit-kapali] [--sure s] [--rota-m m] "
                      "[--rota dosya.csv] [--dunya ad] [--serit-yer-gercegi] [--sunucu --kok dizin]\n");
      return 2;
    }
  }
  if (sunucu && kok.empty()) { fprintf(stderr, "HATA: --sunucu için --kok gerekli\n"); return 2; }
  const std::string komut_dizin = kok + "/navigation/logs";
  if (sunucu) { g_goruntu_dizin = komut_dizin; mkdir(komut_dizin.c_str(), 0755); }
  else serit_yer_gercegi = true;  // tek seferlik testte gözlemci yok
  if (sunucu) {  // kare ve şerit sunucuları: Docker'daki mevcut şerit gözlemcisi buraya bağlanır
    const int kare_fd = dinle(5601), serit_fd = dinle(5009), derinlik_fd = dinle(5602), engel_fd = dinle(5008);
    if (kare_fd < 0 || serit_fd < 0 || derinlik_fd < 0 || engel_fd < 0) { fprintf(stderr, "HATA: 5601/5602/5008/5009 portları açılamadı (başka bir kontrolcü açık olabilir)\n"); return 1; }
    std::thread(kare_sunucusu, kare_fd, false).detach();     // 5601: renk (şerit gözlemcisi)
    std::thread(kare_sunucusu, derinlik_fd, true).detach();  // 5602: renk + derinlik (engel gözlemcisi)
    std::thread(engel_sunucusu, engel_fd).detach();
    std::thread(serit_sunucusu, serit_fd).detach();
    const int kopru_fd = dinle(5603);
    if (kopru_fd >= 0) std::thread(kopru_sunucusu, kopru_fd).detach(); else fprintf(stderr, "UYARI: 5603 açılamadı, Nav2 köprüsü yok\n");
  }
  setvbuf(stdout, nullptr, _IOLBF, 0);

  gz::transport::Node node;
  std::function<void(const gz::msgs::NavSat &)> gps_cb = [](const gz::msgs::NavSat &m) {
    std::lock_guard<std::mutex> l(kilit);
    g_lat = m.latitude_deg(); g_lon = m.longitude_deg();
    g_gps_t = std::chrono::steady_clock::now(); g_gps_var = true;
    g_gps_hz.vur();
  };
  node.Subscribe("/ogaca/gps", gps_cb);
  std::function<void(const gz::msgs::IMU &)> imu_cb = [](const gz::msgs::IMU &) { g_imu_hz.vur(); };
  std::function<void(const gz::msgs::PointCloudPacked &)> lidar_cb = lidar_geldi;
  if (sunucu) { node.Subscribe("/ogaca/imu", imu_cb); node.Subscribe("/ogaca/lidar/points", lidar_cb); }
  std::function<void(const gz::msgs::Pose_V &)> poz_cb = [](const gz::msgs::Pose_V &m) {
    for (const auto &p : m.pose()) {
      if (p.name() == "yaya") {
        const auto &q = p.orientation();
        std::lock_guard<std::mutex> l(kilit);
        g_yx = p.position().x(); g_yy = p.position().y();
        g_yyaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()), 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
        g_yaya_var = true;
        continue;
      }
      if (p.name() != "ogaca") continue;
      const auto &q = p.orientation();
      std::lock_guard<std::mutex> l(kilit);
      g_x = p.position().x(); g_y = p.position().y();
      g_yaw = std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()), 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
      g_poz_var = true;
    }
  };
  node.Subscribe("/world/" + dunya + "/dynamic_pose/info", poz_cb);
  std::function<void(const gz::msgs::Image &)> serit_cb = [](const gz::msgs::Image &m) { kamera_isle(g_serit_kamera, true, m); };
  std::function<void(const gz::msgs::Image &)> engel_cb = [](const gz::msgs::Image &m) { kamera_isle(g_engel_kamera, false, m); };
  std::function<void(const gz::msgs::Image &)> der_cb = derinlik_geldi;
  if (sunucu) {
    node.Subscribe("/ogaca/kamera_serit", serit_cb);
    node.Subscribe("/ogaca/kamera_engel/image", engel_cb);
    node.Subscribe("/ogaca/kamera_engel/depth_image", der_cb);
  }
  auto yaya_cmd = node.Advertise<gz::msgs::Twist>("/yaya/cmd_vel");
  std::function<void(const gz::msgs::Clock &)> saat_cb = saat_geldi;
  node.Subscribe("/clock", saat_cb);
  auto cmd = node.Advertise<gz::msgs::Twist>("/ogaca/cmd_vel");
  if (sunucu) std::thread(isik_dongusu, &node, dunya, kok + "/simulasyon/worlds/" + dunya + "_isiklar.txt").detach();
  auto gonder = [&](double v, double w) {
    gz::msgs::Twist t; t.mutable_linear()->set_x(v); t.mutable_angular()->set_z(w); cmd.Publish(t);
  };

  // Gazebo'dan veri bekle (sunucu modunda Gazebo birkaç saniye geç açılabilir)
  printf("Gazebo'dan veri bekleniyor...\n");
  const double bekleme_s = sunucu ? 120.0 : 15.0;
  for (double t0 = now_s(); now_s() - t0 < bekleme_s;) {
    { std::lock_guard<std::mutex> l(kilit); if (g_gps_var && g_poz_var) break; }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (!sunucu) {
    // Tek seferlik mod eski Gazebo oturumlarında poz konusunu hareketle tetikler
    for (double t0 = now_s(); now_s() - t0 < 5.0;) {
      { std::lock_guard<std::mutex> l(kilit); if (g_poz_var) break; }
      gonder(0.2, 0.0);
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
  { std::lock_guard<std::mutex> l(kilit);
    if (!g_gps_var || !g_poz_var) { fprintf(stderr, "HATA: GPS/poz verisi yok. Gazebo çalışıyor mu?\n"); return 1; } }
  printf("Gazebo bağlandı.\n");

  Rota rota;
  size_t idx = 0;
  bool suruyor = false;
  double son_gps = now_s(), max_hata = 0.0, toplam_hata = 0.0, son_sol = 0.0;
  long n = 0;
  double son_yaz = 0, son_tele = 0, bas = 0;
  double v_kom = 0, teker_deg = 0;
  int32_t son_mod = 3;
  std::vector<Aksiyon> aksiyonlar;       // sürüş başlarken okunur
  bool nav2_rotada = false;              // Nav2 kaçış rotası takip ediliyor (navigation/main.py ile aynı mantık)
  Rota orijinal_rota;
  int son_kacis_id = -1;
  int kacis_say = 0;
  double son_kopru_gps = 0;
  double seride_donus_bitis = 0;
  double kacis_sonrasi_bitis = 0;       // kaçıştan sonra rotaya hizalanana kadar mesafe-DUR'ları yok sayılır (navigation/main.py ile aynı)
  const double KACIS_SONRASI_DUR_YOKSAY_S = 5.0;
  bool engel_devre_disi = false;         // engel_kapat davranışından sonra engel DUR'ları yok sayılır
  // Yaya: 0 bekliyor, 1 araca atıldı, 2 karşıya geçiyor, 3 geçti
  int yaya_durum = 0;
  double engel_baslangic = -1;     // aracın engel yüzünden durduğu an
  bool engel_durdu = false;
  std::string engel_sebep_son;
  const double CW_UX = std::cos(CW_YAW_DEG * M_PI / 180), CW_UY = std::sin(CW_YAW_DEG * M_PI / 180);
  const double CW_VX = -CW_UY, CW_VY = CW_UX;  // yola dik (sol)
  int cikis = 1;

  auto yaya_komut = [&](double v, double w) {
    gz::msgs::Twist t; t.mutable_linear()->set_x(v); t.mutable_angular()->set_z(w); yaya_cmd.Publish(t);
  };
  auto yaya_sifirla = [&]() {  // yayayı kaldırıma geri koy
    yaya_durum = 0; yaya_komut(0, 0);
    const double yaw = (CW_YAW_DEG + 90.0) * M_PI / 180;
    gz::msgs::Pose p; p.set_name("yaya");
    p.mutable_position()->set_x(CW_CX + CW_VX * CW_BASLANGIC_T); p.mutable_position()->set_y(CW_CY + CW_VY * CW_BASLANGIC_T);
    p.mutable_position()->set_z(0.02);
    p.mutable_orientation()->set_z(std::sin(yaw / 2)); p.mutable_orientation()->set_w(std::cos(yaw / 2));
    gz::msgs::Boolean cevap; bool ok = false;
    node.Request("/world/" + dunya + "/set_pose", p, 1000, cevap, ok);
  };
  auto surus_baslat = [&]() -> bool {
    std::string hata;
    rota = Rota();
    if (rota_dosya.empty()) rota_duz(rota, rota_m);
    else if (!rota_csv(rota, rota_dosya, hata)) { printf("Sürüş başlatılamadı: %s\n", hata.c_str()); return false; }
    idx = 0; max_hata = toplam_hata = 0; n = 0; bas = now_s(); son_yaz = 0;
    nav2_rotada = false; kacis_say = 0; kacis_sonrasi_bitis = 0;
    if (sunucu) {
      yaya_sifirla();
      aksiyonlar = aksiyonlari_oku(kok + "/navigation/aksiyon_noktalari.csv");       // elle eklenenler
      for (auto &a : aksiyonlari_oku(kok + "/navigation/viraj_davranislari.csv")) aksiyonlar.push_back(a);  // virajlardan otomatik
      engel_devre_disi = false;
      printf("%zu davranış noktası yüklendi.\n", aksiyonlar.size());
    }
    printf("Sürüş başladı: rota %.0f m (%zu nokta)%s, şerit %s, GPS sapması %.2f m\n", rota.uzunluk, rota.nokta(),
           rota_dosya.empty() ? "" : " [dosya]", serit_acik ? "açık" : "kapalı", gps_sapma_m);
    return true;
  };
  auto surus_durdur = [&](const char *neden) {
    suruyor = false; v_kom = 0; teker_deg = 0; gonder(0, 0);
    const double x = [&] { std::lock_guard<std::mutex> l(kilit); return g_x; }();
    printf("%s: x=%.1f m, rotaya son sapma=%+.2f m, ortalama |yanal|=%.2f m, en büyük |yanal|=%.2f m\n",
           neden, x, son_sol, n ? toplam_hata / n : 0.0, max_hata);
  };

  if (!sunucu) { suruyor = surus_baslat(); if (!suruyor) return 1; }
  else {  // eski komut dosyalarını temizle: açılışta kendiliğinden sürmesin
    komut_al(komut_dizin + "/otonom_basla"); komut_al(komut_dizin + "/otonom_dur");
    printf("Hazır: arayüzden \"Otonom sür\" ile başlatın.\n");
  }

  while (true) {
    double lat, lon, x, y, yaw; bool gps_taze;
    {
      std::lock_guard<std::mutex> l(kilit);
      lat = g_lat; lon = g_lon; x = g_x; y = g_y; yaw = g_yaw;
      gps_taze = std::chrono::duration<double>(std::chrono::steady_clock::now() - g_gps_t).count() < 2.0;
    }
    if (gps_taze) son_gps = now_s();
    if (sunucu && gps_taze && now_s() - son_kopru_gps >= 0.2 && kopru_bagli()) {   // Nav2: /mavros/... topic'leri için konum, hız, yön
      son_kopru_gps = now_s();
      const double v = suruyor ? v_kom : 0.0;
      char b[320];
      const int len = snprintf(b, sizeof b, "{\"lat\":%.9f,\"lon\":%.9f,\"ve\":%.3f,\"vn\":%.3f,\"yon\":%.2f,\"x\":%.3f,\"y\":%.3f,\"yaw\":%.5f}",
                               lat, lon, v * std::cos(yaw), v * std::sin(yaw), std::fmod(std::fmod(90.0 - yaw * 180.0 / M_PI, 360.0) + 360.0, 360.0), x, y, yaw);
      kopru_gonder(1, b, (uint32_t)len);
    }
    const double yon = std::fmod(std::fmod(90.0 - yaw * 180.0 / M_PI, 360.0) + 360.0, 360.0);  // pusula

    if (g_dunya_sifirlandi.exchange(false)) {
      // Gazebo dünyayı başa aldı: araç/yaya ilk konumda ama eski hız komutları (VelocityControl) ve sürüş durumu takılı kalır
      printf("Gazebo sıfırlandı: kontrolcü başa alındı\n");
      suruyor = false; v_kom = 0; teker_deg = 0; engel_durdu = false; yaya_durum = 0; idx = 0; nav2_rotada = false;
      gonder(0, 0); yaya_komut(0, 0);
      { std::lock_guard<std::mutex> l(g_engel_kilit); g_engel_dur = false; g_engel_zaman = -1e9; }
    }
    if (sunucu) {
      // Arayüzde Servisler → RSLidar durdur/başlat (sim_lidar_kapat / sim_lidar_ac komut dosyaları)
      if (komut_al(komut_dizin + "/sim_lidar_kapat")) { lidar_surucu_ayarla(false); printf("RSLidar sürücüsü durduruldu (arayüz).\n"); }
      if (komut_al(komut_dizin + "/sim_lidar_ac")) { lidar_surucu_ayarla(true); printf("RSLidar sürücüsü başlatılıyor (arayüz).\n"); }
      if (komut_al(komut_dizin + "/otonom_dur") && suruyor) surus_durdur("Sürüş bitirildi");
      else if (komut_al(komut_dizin + "/otonom_basla") && !suruyor) suruyor = surus_baslat();
    } else if (now_s() - bas > sure_s) { surus_durdur("SÜRE DOLDU"); return cikis; }

    if (suruyor) {
      const double glat = lat + gps_sapma_m / R_ENLEM;  // GPS'e yanal hata (kuzey = +y)
      size_t yeni_idx, hedef_i; double capraz, hedef_mesafe, bitis; bool duz;
      if (sunucu && !nav2_rotada) {   // auto_avoidance_supervisor gerçek bir engel için devredeyse (ros_kaynak.engel_var_mi) ve yeni kaçış rotası varsa onu al
        bool engel_var; int kid; std::vector<double> kp;
        { std::lock_guard<std::mutex> l(g_kacis_kilit);
          engel_var = now_s() - g_av_zaman < 2.0 && g_av_durum != "" && g_av_durum != "NORMAL" && g_av_durum != "COOLDOWN";
          kid = g_kacis_id; kp = g_kacis_nokta; }
        if (engel_var && kid >= 0 && kid != son_kacis_id && kp.size() >= 4) {
          const size_t sn = kp.size() / 2;
          std::vector<double> yumusak(kp.size()), son(kp.size() * 1 + 2);
          size_t c1 = 0, c2 = 0;
          if (ogaca_smooth_route(kp.data(), sn, 5, yumusak.data(), sn, &c1) == 0 && c1 >= 2 &&
              ogaca_blend_route_end(yumusak.data(), c1, rota.latlon.data(), rota.nokta(), 3, 0.5, son.data(), sn, &c2) == 0 && c2 >= 2) {
            orijinal_rota = rota;
            rota.latlon.assign(son.begin(), son.begin() + c2 * 2);
            rota_xy_hesapla(rota);
            idx = 0; nav2_rotada = true; son_kacis_id = kid; ++kacis_say;
            { std::string d; for (size_t i = 0; i < rota.nokta(); i += 8) { char b[64]; snprintf(b, sizeof b, " (%.1f,%.1f)", rota.xy[i * 2], rota.xy[i * 2 + 1]); d += b; }
              printf("[KAÇIŞ ROTASI]%s\n", d.c_str()); }
            printf("[UYARI] NAV2 ROTASI ALINDI (route_id=%d, %zu nokta, %d. kaçış) → kaçış rotası takip ediliyor\n", kid, c2, kacis_say);
          }
        }
      }
      if (ogaca_route_follow_step(rota.latlon.data(), rota.nokta(), glat, lon, idx, 200, nav2_rotada ? NAV2_LOOKAHEAD_M : (now_s() < seride_donus_bitis ? SERIDE_DONUS_LOOKAHEAD_M : LOOKAHEAD_M),
                                  VIRAJ_ILERI_BAKIS_M, VIRAJ_ESIK_DERECE, &yeni_idx, &capraz, &hedef_i,
                                  &hedef_mesafe, &duz, &bitis) != 0) {
        fprintf(stderr, "route_follow_step hata\n"); suruyor = false; continue;
      }
      idx = yeni_idx;
      if (nav2_rotada && idx >= (rota.nokta() > 9 ? rota.nokta() - 9 : 0)) {
        // Kaçış rotası bitti (son ~9 nokta): orijinal rotaya en yakın noktadan dönülür, Nav2'ye "bitti" denir
        rota = orijinal_rota; nav2_rotada = false;
        double en = 1e18; size_t ei = 0;
        for (size_t i = 0; i < rota.nokta(); ++i) { const double d = std::hypot(x - rota.xy[i * 2], y - rota.xy[i * 2 + 1]); if (d < en) { en = d; ei = i; } }
        idx = ei; kacis_sonrasi_bitis = now_s() + KACIS_SONRASI_DUR_YOKSAY_S; seride_donus_bitis = now_s() + SERIDE_DONUS_SURE_S;
        const char *reset = "{\"reset\":true}"; kopru_gonder(20, reset, (uint32_t)strlen(reset));
        printf("[INFO] %d. kaçış rotası tamamlandı → orijinal GPS rotasına dönülüyor (idx %zu)\n", kacis_say, idx);
        continue;
      }
      if (!nav2_rotada && bitis < FINISH_DIST_M && idx + 2 >= rota.nokta() - 1) {
        cikis = 0; engel_durdu = false; surus_durdur("BİTTİ");
        if (!sunucu) return 0;
        continue;
      }
      const int gps_pwm = ogaca_calculate_steering(glat, lon, yon, rota.latlon[hedef_i * 2], rota.latlon[hedef_i * 2 + 1],
                                                    STEER_MAX_ANGLE, STEER_MAX_DEVIATION, STEER_DEADBAND_DEG);
      // Şerit: aracın rota eksenine göre yanal sapması (solda kalırsa +) → sağa düzeltme (+)
      double sol_m = 0, en_yakin = 1e18;
      for (size_t i = 0; i + 1 < rota.nokta(); ++i) {
        const double ax = rota.xy[i * 2], ay = rota.xy[i * 2 + 1], bx = rota.xy[i * 2 + 2], by = rota.xy[i * 2 + 3];
        const double dx = bx - ax, dy = by - ay, u2 = dx * dx + dy * dy;
        if (u2 < 1e-9) continue;
        const double t = std::fmax(0.0, std::fmin(1.0, ((x - ax) * dx + (y - ay) * dy) / u2));
        const double mesafe = std::hypot(x - (ax + t * dx), y - (ay + t * dy));
        if (mesafe < en_yakin) { en_yakin = mesafe; sol_m = (dx * (y - ay) - dy * (x - ax)) / std::sqrt(u2); }
      }
      son_sol = sol_m;
      double serit_ofset = std::fmax(-1.0, std::fmin(1.0, sol_m / SERIT_YARIM_GENISLIK_M));
      double serit_guven = serit_acik ? 0.9 : 0.0;
      if (!serit_yer_gercegi) {
        // Mevcut şerit gözlemcisinin (YOLOPv2) sonucu; bayatsa güven 0 → yalnız GPS (main.py ile aynı)
        std::lock_guard<std::mutex> l(g_serit_kilit);
        const bool taze = now_s() - g_serit_zaman < SERIT_BAYAT_S;
        serit_ofset = taze ? g_serit_offset : 0.0;
        serit_guven = (taze && serit_acik) ? g_serit_guven : 0.0;
      }
      if (nav2_rotada) serit_guven = 0.0;   // kaçış rotasında tamamen GPS (main.py: nav2_rotada → şerit güveni yok)
      int32_t mod = 0, pwm = 1301; double hiz_c = 0, w = 0;
      ogaca_fuse_drive(gps_taze, gps_pwm, !duz, serit_ofset, serit_guven, gps_taze ? 0.0 : now_s() - son_gps,
                       SERIT_GUVEN_ESIK, SERIT_AGIRLIK_MAKS, 90.0, STEER_MAX_DEVIATION, 8.0, 0.6, &mod, &pwm, &hiz_c, &w);
      son_mod = mod;
      // PWM → teker açısı (sağa +) → bisiklet modeli: angular.z = -v·tan(δ)/L (sol +)
      const double delta = (pwm - 1301) / 100.0 * TEKER_ACISI_MAKS_DEG * M_PI / 180.0;
      v_kom = HIZ_MPS * hiz_c; teker_deg = delta * 180.0 / M_PI;
      // Davranış noktaları (viraj öncesi "engel kapat", viraj sonrası "engel aç"): araç 1 m yaklaşınca bir kez uygulanır
      for (auto &a : aksiyonlar) {
        if (a.ziyaret) continue;
        // 1 m içine girince VEYA 6 m içinden en yakın geçiş yapılıp uzaklaşmaya başlayınca (yanal sapma >1 m'de kaçırılmasın)
        const double d = std::hypot(x - a.x, y - a.y);
        a.en_yakin = std::fmin(a.en_yakin, d);
        if (!(d <= AKSIYON_ESIK_M || (a.en_yakin <= 6.0 && d > a.en_yakin + 0.5))) continue;
        a.ziyaret = true;
        if (a.tur == "engel_kapat") { engel_devre_disi = true; printf("[DAVRANIŞ] ENGEL KAPALI (engel DUR'ları yok sayılır)\n"); }
        else if (a.tur == "engel_ac") { engel_devre_disi = false; printf("[DAVRANIŞ] ENGEL AÇIK\n"); }
        else if (a.tur == "lidar_kapat") { lidar_surucu_ayarla(false); printf("[DAVRANIŞ] LiDAR KAPALI (sürücü durduruldu)\n"); }
        else if (a.tur == "lidar_ac") { lidar_surucu_ayarla(true); printf("[DAVRANIŞ] LiDAR AÇIK (sürücü başlatılıyor)\n"); }
      }
      // Engel gözlemcisi (zed_obstacle_observer, derinlik) DUR derse dur; SERBEST/bayatsa devam (main.py ile aynı).
      // engel_kapat davranışıyla kapatılmışsa DUR yok sayılır.
      bool e_dur; std::string e_sebep;
      { std::lock_guard<std::mutex> l(g_engel_kilit); e_dur = now_s() - g_engel_zaman < ENGEL_BAYAT_S && g_engel_dur; e_sebep = g_engel_sebep; }
      e_dur = ogaca_mission_stop_required(e_dur, e_sebep.c_str(), nav2_rotada || now_s() < kacis_sonrasi_bitis, engel_devre_disi);
      if (e_dur && !engel_durdu) { engel_baslangic = now_s(); printf("ENGEL: araç durdu (%s)\n", e_sebep.c_str()); }
      if (!e_dur && engel_durdu) printf("ENGEL kalktı: araç devam ediyor\n");
      engel_durdu = e_dur; engel_sebep_son = e_sebep;
      if (e_dur) v_kom = 0;
      gonder(v_kom, -v_kom * std::tan(delta) / DINGIL_MESAFESI_M);

      max_hata = std::fmax(max_hata, en_yakin); toplam_hata += en_yakin; ++n;
      if (now_s() - son_yaz >= 2.0) {
        static const char *ad[] = {"GPS+şerit", "yalnız GPS", "yalnız şerit", "DUR"};
        printf("x=%6.1f y=%6.1f  yanal=%+.2f m  yön=%5.1f°  mod=%s  direksiyon=%d\n", x, y, sol_m, yon, ad[mod & 3], pwm);
        son_yaz = now_s();
      }
    }

    // Yaya: araç yaya geçidine yaklaşınca geçitten düz ve tek yönde karşıya geçer, araca doğru gelmez.
    // Araç (ZED engel algısıyla) yayayı görüp durursa yaya yine geçmeye devam eder, geçince araç yola koyulur
    double yx, yy, yyaw; bool yaya_var;
    { std::lock_guard<std::mutex> l(kilit); yx = g_yx; yy = g_yy; yyaw = g_yyaw; yaya_var = g_yaya_var; }
    if (sunucu && yaya_var) {
      auto yaya_git = [&](double hedef_yaw, double hiz) {
        double e = std::fmod(hedef_yaw - yyaw + 3 * M_PI, 2 * M_PI) - M_PI;
        yaya_komut(std::fabs(e) < 0.6 ? hiz : 0.0, std::fmax(-6.0, std::fmin(6.0, 5.0 * e)));
      };
      const double a = (x - CW_CX) * CW_UX + (y - CW_CY) * CW_UY, l = (x - CW_CX) * CW_VX + (y - CW_CY) * CW_VY;
      const double yl = (yx - CW_CX) * CW_VX + (yy - CW_CY) * CW_VY;
      if (yaya_durum == 0) {
        yaya_komut(0, 0);
        // Yaya araca doğru gelmez: yaya geçidinden DÜZ geçer. Başlama anı, yayanın aracın şeridine tam araç
        // engeli görecek mesafeye yaklaştığında varacağı şekilde ayarlanır (araç görür, durur, yaya geçmeye devam eder).
        const double yaya_varis_s = std::fabs(l - CW_BASLANGIC_T) / YAYA_YURUME_MPS;                       // yayanın aracın şeridine varışı
        const double arac_varis_s = std::fmax(0.0, -(a + YAYA_KAMERA_ONU_M + YAYA_ALGI_M)) / HIZ_MPS;      // aracın algı mesafesine varışı
        if (suruyor && a < -0.5 && a > -20.0 && l > CW_BASLANGIC_T - 0.5 && l < CW_BITIS_T + 0.5 && arac_varis_s <= yaya_varis_s) {
          yaya_durum = 2; printf("YAYA: yaya geçidinden geçmeye başladı\n");
        }
      } else if (yaya_durum == 2) {
        // Geçit boyunca düz, tek yönde (sağdan sola, yola dik). Araç yayayı görüp dursa da yaya geçmeye devam eder.
        static double son_yaya_log = 0;
        if (now_s() - son_yaya_log > 0.5) {
          son_yaya_log = now_s();
          const double ya = (yx - CW_CX) * CW_UX + (yy - CW_CY) * CW_UY;
          printf("YAYA: araç a=%.1f l=%.1f | yaya a=%.1f l=%.1f | uzaklık %.1f m | araç engelde=%d\n", a, l, ya, yl, std::hypot(x - yx, y - yy), engel_durdu ? 1 : 0);
        }
        if (yl >= CW_BITIS_T - 0.1) { yaya_durum = 3; yaya_komut(0, 0); printf("YAYA: karşıya geçti\n"); }
        else yaya_git(std::atan2(CW_VY, CW_VX), YAYA_YURUME_MPS);
      } else {
        yaya_komut(0, 0);
        if (std::hypot(x - CW_CX, y - CW_CY) > 45.0) yaya_sifirla();
      }
    }

    // Arayüz telemetrisi (operator_telemetry_bridge ile aynı alanlar), 5 Hz
    if (sunucu && now_s() - son_tele >= 0.2) {
      son_tele = now_s();
      // GPS yolu: aracın önündeki rota parçası (arayüz bunu "Nav2 sabit yol" katmanı olarak çizer)
      // LiDAR nokta bulutu (sürücü açıksa ve bulut tazeyse; gerçek köprüde de 2 sn bayatsa boş)
      std::string lidar_json = "[";
      {
        std::lock_guard<std::mutex> l(g_lidar_kilit);
        if (g_lidar_surucu.load() && now_s() - g_lidar_zaman < 2.0) {
          char b[64]; bool ilk = true;
          for (const auto &n : g_lidar_noktalar) { snprintf(b, sizeof b, "%s[%.2f,%.2f,%.2f]", ilk ? "" : ",", n[0], n[1], n[2]); lidar_json += b; ilk = false; }
        }
      }
      lidar_json += "]";
      // Aracın ~10 m önündeki yaya: araç çerçevesinde [ileri, sol] (arayüz engel noktası olarak çizer)
      std::string engel_json = "[";
      if (yaya_var) {
        const double dx = yx - x, dy = yy - y, ileri = dx * std::cos(yaw) + dy * std::sin(yaw), sol = -dx * std::sin(yaw) + dy * std::cos(yaw);
        if (ileri > 0 && ileri < 10 && std::fabs(sol) < 6) { char b[64]; snprintf(b, sizeof b, "[%.2f,%.2f]", ileri, sol); engel_json += b; }
      }
      engel_json += "]";
      std::string gps_yolu = "[";
      if (suruyor && rota.nokta() > idx) {
        const size_t son = std::min(rota.nokta(), idx + 60);
        for (size_t i = idx; i < son; ++i) {
          char b[64]; snprintf(b, sizeof b, "%s[%.7f,%.7f]", i == idx ? "" : ",", rota.latlon[i * 2], rota.latlon[i * 2 + 1]);
          gps_yolu += b;
        }
      }
      gps_yolu += "]";
      const char *yon_ad = teker_deg > 3 ? "sağ" : (teker_deg < -3 ? "sol" : "düz");
      // Nav2 kaçınma durumu ve kaçış rotası (köprüden): ekran Nav2 çizgisini ve kaçış yolunu çizsin
      std::string kacinma_json = "null", kacis_json = "[]", kacis_id_json = "null";
      {
        std::lock_guard<std::mutex> l(g_kacis_kilit);
        if (now_s() - g_av_zaman < 2.0 && !g_av_durum.empty()) {
          kacinma_json = "\"";
          for (char c : g_av_durum) if (std::isalnum(static_cast<unsigned char>(c)) || c == '_') kacinma_json += c;
          kacinma_json += "\"";
        }
        if (g_kacis_id >= 0 && g_kacis_nokta.size() >= 4) {
          kacis_id_json = std::to_string(g_kacis_id);
          kacis_json = "[";
          for (size_t i = 0; i + 1 < g_kacis_nokta.size(); i += 2) {
            char b[64]; snprintf(b, sizeof b, "%s[%.7f,%.7f]", i ? "," : "", g_kacis_nokta[i], g_kacis_nokta[i + 1]);
            kacis_json += b;
          }
          kacis_json += "]";
        }
      }
      std::ostringstream o;
      o << "{\"t\":" << json_sayi(std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(), 3)
        << ",\"imu_hz\":" << json_sayi(g_imu_hz.hz(), 1) << ",\"gps_hz\":" << json_sayi(g_gps_hz.hz(), 1) << ",\"lio_hz\":0.0,\"imu_toplam\":0"
        << ",\"lat\":" << (gps_taze ? json_sayi(lat, 8) : "null") << ",\"lon\":" << (gps_taze ? json_sayi(lon, 8) : "null")
        << ",\"fix_var\":" << (gps_taze ? "true" : "false") << ",\"sigma\":0.02"
        << ",\"hiz\":" << json_sayi(v_kom, 2) << ",\"cog\":" << json_sayi(yon, 1) << ",\"yon\":" << json_sayi(yon, 1)
        << ",\"fix_type\":4,\"uydu\":20,\"ogaca\":{\"durum\":\"" << (suruyor ? "ACTIVE" : "BEKLIYOR")
        << "\",\"yon\":\"ileri\",\"hiz\":" << json_sayi(v_kom, 2) << ",\"direksiyon\":\"" << yon_ad
        << "\",\"aci\":" << json_sayi(teker_deg, 1) << ",\"gecerli\":true,\"komut_var\":" << (suruyor ? "true" : "false") << "}"
        << ",\"ogaca_hz\":10.0,\"stable_gps\":" << gps_yolu << ",\"stable_gps_id\":" << (suruyor ? std::to_string(idx / 4) : "null")
        << ",\"escape_gps\":" << kacis_json << ",\"escape_gps_id\":" << kacis_id_json
        << ",\"kacinma\":" << kacinma_json << ",\"guvenlik\":\"" << (engel_durdu ? "ENGEL" : (engel_devre_disi ? "ENGEL_KAPALI" : "SERBEST")) << "\",\"guvenlik_dur\":" << (engel_durdu ? "true" : "false")
        << ",\"lidar\":" << lidar_json << ",\"lidar_surucu\":" << (g_lidar_surucu.load() ? "true" : "false")
        << ",\"engel\":" << engel_json << "}";
      (void)son_mod;
      printf("%s\n", o.str().c_str());
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}
