// merve_surus_koprusu.cpp
//
// /merve -> MQTT (/oGaca/surus) surus koprusu (C++ surumu).
//
// Terminal gibi acilir ve hic kapanmaz. Calisma duzeni:
//   1. Acilista once direksiyonu ortalar, direksiyon oturana kadar arac durur.
//   2. Ortalandiktan sonra DUZ ILERI gider (SN0600).
//   3. /merve gecerli Nav2 komutu uretince onu uygular.
//   4. Kalkistan once direksiyon gonderilir; giderken direksiyon durmadan
//      takip edilir, sadece buyuk aci degisiminde ve en az --min-surus-sure
//      yol alindiysa durup cevrilir.
//
// Gomulu komut formati (Robotaksi_2025_mDNS_11x1.ino basligindan):
//     500 -  755  ileri hiz       (500 = dur, +1..255 pwm)
//     800 -  950  geri hiz        (800 = dur, +1..150 pwm)
//    1201 - 1401  double ackerman (on + arka BIRLIKTE, ayna simetrik):
//                 komut-1201 = on birim (0..200, 100=orta); arka bunun
//                 aynasi olarak firmware icinde otomatik hesaplanir.
//                 Tek Ackermann'a gore daha dar donus yaricapi verir.
// Komutlar "SN" + 4 hane olarak yayinlanir: SN0500, SN0600, SN1301 ...
//
// Ana kart son komuttan 500 ms gecerse durur (ESP_NOW_KOMUT_ZAMAN_ASIMI_MS),
// bu yuzden direksiyon beklerken bile komut akisi kesilmez.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "nav2_dry_run_msgs/msg/ackermann_now.hpp"
#include "nav2_dry_run_msgs/msg/merve_command.hpp"

namespace
{

// ------------------------------------------------------------ gomulu limitler
constexpr int ON_DIREKSIYON_MIN = 0;
constexpr int ON_DIREKSIYON_ORTA = 100;
constexpr int ON_DIREKSIYON_MAX = 200;

// double ackerman modu: on birimi (0..200) + bu taban = gomulu karta gonderilen
// gercek SN komutu (1201..1401). Firmware on'un aynasini arkaya otomatik uygular.
constexpr int DOUBLE_ACKERMAN_TABAN = 1201;

constexpr int ILERI_TABAN = 500;      // 500 = dur, 500+pwm = ileri
constexpr int ILERI_PWM_TAVAN = 255;  // komut 755
constexpr int GERI_TABAN = 800;       // 800 = dur, 800+pwm = geri
constexpr int GERI_PWM_TAVAN = 150;   // komut 950

// /merve yon alanlari UTF-8 geliyor
const std::string YON_ILERI = "İLERİ";
const std::string YON_GERI = "GERİ";

using Saat = std::chrono::steady_clock;
using Saniye = std::chrono::duration<double>;

double simdi()
{
  static const auto t0 = Saat::now();
  return Saniye(Saat::now() - t0).count();
}

template <typename T>
T kirp(T deger, T alt, T ust)
{
  return std::max(alt, std::min(ust, deger));
}

std::string sn_komut(int deger)
{
  char tampon[16];
  std::snprintf(tampon, sizeof(tampon), "SN%04d", deger);
  return tampon;
}

// gps/main.py bu dosyayi calisirken birakir (bkz. GPS_KILIT_DOSYA orada).
// Ikisi (GPS + kopru) AYNI ANDA MQTT_SURUS_TOPIC'e yazarsa komutlar
// cakisiyordu (orn. SN0500 ve SN0600 art arda gelip arac kararsiz kaliyordu,
// hic gitmiyordu) - bu yuzden dosya var oldugu surece kopru HICBIR SEY
// yayinlamaz, GPS'e tam oncelik verir.
constexpr const char * GPS_KILIT_DOSYA = "/tmp/merve_gps_otonom.lock";

bool gpsAktifMi()
{
  return access(GPS_KILIT_DOSYA, F_OK) == 0;
}

// ------------------------------------------------------------------ mini MQTT
// paho kurulu olmadigi icin QoS 0 yayin yapan kucuk bir MQTT 3.1.1 istemcisi.
class MiniMqtt
{
public:
  MiniMqtt(std::string sunucu, int port, std::string istemci_kimligi)
  : sunucu_(std::move(sunucu)), port_(port), kimlik_(std::move(istemci_kimligi))
  {
  }

  ~MiniMqtt() { kapat(); }

  bool bagli() const { return soket_ >= 0; }

  // Bagli degilse en fazla 2 saniyede bir yeniden dener.
  // Durum degistiyse true doner (cagiran taraf ekrana yazsin).
  bool bakim(std::string * olay)
  {
    const double t = simdi();
    if (soket_ < 0) {
      if (t - son_deneme_ < 2.0) {
        return false;
      }
      son_deneme_ = t;
      if (baglan()) {
        if (olay) {*olay = "MQTT baglandi -> " + sunucu_ + ":" + std::to_string(port_);}
        return true;
      }
      return false;
    }

    if (t - son_ping_ > 20.0) {
      son_ping_ = t;
      const unsigned char ping[2] = {0xC0, 0x00};
      if (!gonder(ping, 2)) {
        kapat();
        if (olay) {*olay = "MQTT baglantisi koptu, yeniden deneniyor";}
        return true;
      }
    }
    return false;
  }

  bool yayinla(const std::string & konu, const std::string & yuk)
  {
    if (soket_ < 0) {
      return false;
    }
    std::vector<unsigned char> govde;
    uzunluk_yaz(govde, konu);
    govde.insert(govde.end(), yuk.begin(), yuk.end());

    std::vector<unsigned char> paket;
    paket.push_back(0x30);  // PUBLISH, QoS 0
    kalan_uzunluk_yaz(paket, govde.size());
    paket.insert(paket.end(), govde.begin(), govde.end());

    if (!gonder(paket.data(), paket.size())) {
      kapat();
      return false;
    }
    return true;
  }

  void kapat()
  {
    if (soket_ >= 0) {
      ::close(soket_);
      soket_ = -1;
    }
  }

private:
  static void uzunluk_yaz(std::vector<unsigned char> & hedef, const std::string & metin)
  {
    hedef.push_back(static_cast<unsigned char>((metin.size() >> 8) & 0xFF));
    hedef.push_back(static_cast<unsigned char>(metin.size() & 0xFF));
    hedef.insert(hedef.end(), metin.begin(), metin.end());
  }

  static void kalan_uzunluk_yaz(std::vector<unsigned char> & hedef, size_t uzunluk)
  {
    do {
      unsigned char bayt = uzunluk % 128;
      uzunluk /= 128;
      if (uzunluk > 0) {
        bayt |= 0x80;
      }
      hedef.push_back(bayt);
    } while (uzunluk > 0);
  }

  bool gonder(const unsigned char * veri, size_t uzunluk)
  {
    size_t yazilan = 0;
    while (yazilan < uzunluk) {
      const ssize_t n = ::send(soket_, veri + yazilan, uzunluk - yazilan, MSG_NOSIGNAL);
      if (n <= 0) {
        return false;
      }
      yazilan += static_cast<size_t>(n);
    }
    return true;
  }

  bool baglan()
  {
    kapat();
    const int s = ::socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) {
      return false;
    }

    sockaddr_in adres{};
    adres.sin_family = AF_INET;
    adres.sin_port = htons(static_cast<uint16_t>(port_));
    if (::inet_pton(AF_INET, sunucu_.c_str(), &adres.sin_addr) != 1) {
      ::close(s);
      return false;
    }

    timeval zaman_asimi{};
    zaman_asimi.tv_sec = 1;
    ::setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &zaman_asimi, sizeof(zaman_asimi));
    ::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &zaman_asimi, sizeof(zaman_asimi));
    const int acik = 1;
    ::setsockopt(s, IPPROTO_TCP, TCP_NODELAY, &acik, sizeof(acik));

    if (::connect(s, reinterpret_cast<sockaddr *>(&adres), sizeof(adres)) != 0) {
      ::close(s);
      return false;
    }

    std::vector<unsigned char> govde;
    uzunluk_yaz(govde, "MQTT");
    govde.push_back(0x04);  // protokol seviyesi 3.1.1
    govde.push_back(0x02);  // clean session
    govde.push_back(0x00);  // keepalive = 60 sn
    govde.push_back(0x3C);
    uzunluk_yaz(govde, kimlik_);

    std::vector<unsigned char> paket;
    paket.push_back(0x10);  // CONNECT
    kalan_uzunluk_yaz(paket, govde.size());
    paket.insert(paket.end(), govde.begin(), govde.end());

    soket_ = s;
    if (!gonder(paket.data(), paket.size())) {
      kapat();
      return false;
    }

    unsigned char yanit[4] = {0};
    const ssize_t n = ::recv(soket_, yanit, sizeof(yanit), 0);
    if (n < 4 || yanit[0] != 0x20 || yanit[3] != 0x00) {
      kapat();
      return false;
    }

    son_ping_ = simdi();
    return true;
  }

  std::string sunucu_;
  int port_;
  std::string kimlik_;
  int soket_ = -1;
  double son_deneme_ = -1e9;
  double son_ping_ = 0.0;
};

// --------------------------------------------------------------------- ayarlar
struct Ayarlar
{
  std::string broker = "192.168.3.100";
  int port = 1883;
  std::string surus_topic = "/oGaca/surus";
  std::string merve_topic = "/merve";
  std::string kapi_topic = "/nav2_avoidance/state";
  std::string dur_topic = "/nav2_avoidance/stop_request";
  std::string ackermann_topic = "/ackerman_now";

  // EK GUVENLIK: guvenlik_kapisi.py'den gelen bagimsiz LiDAR dur karari.
  // --kapi-modu ne olursa olsun (supervizor/merve/yok) KOSULSUZ uygulanir.
  std::string guvenlik_topic = "/guvenlik/dur";
  bool guvenlik_kapali = false;      // true ise bu katman devre disi (dikkat)
  double guvenlik_zaman_asimi = 1.0; // topic bu kadar sessiz kalirsa da DUR

  // supervizor | merve | yok
  // "merve" modunda stop_request/engel durumu HIC kontrol edilmez; Nav2
  // henuz aktif /merve komutu uretmeden once (STOPPING/PLANNING penceresi)
  // arac duz ileri gitmeye devam eder. Varsayilan bu yuzden "supervizor".
  std::string kapi_modu = "supervizor";

  double hz = 10.0;
  int ileri_pwm = 100;             // SN0600

  double max_hiz = 0.5;
  double max_direksiyon = 40.0;
  int ileri_pwm_min = 30;
  int ileri_pwm_max = 110;
  int geri_pwm_min = 30;
  int geri_pwm_max = 90;
  double hiz_olu_bant = 0.02;
  double merve_zaman_asimi = 0.8;

  int direksiyon_esik = 45;        // ~18 derece
  double min_surus_sure = 3.0;
  double direksiyon_hizi = 80.0;   // komut birimi / saniye
  double direksiyon_min_sure = 0.4;
  double direksiyon_max_sure = 2.5;
  int direksiyon_tolerans = 8;
  double ackermann_zaman_asimi = 0.75;

  double kapi_zaman_asimi = 2.0;
  double kapi_stabil = 1.5;

  bool direksiyon_ters = false;
  bool geri_izin = true;
  bool kuru = false;
};

bool ayarlari_oku(int argc, char ** argv, Ayarlar & a, std::vector<std::string> & ros_argv)
{
  auto deger = [&](int & i) -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "HATA: %s icin deger verilmedi\n", argv[i]);
        std::exit(2);
      }
      return argv[++i];
    };

  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (k == "--broker") {a.broker = deger(i);} else if (k == "--port") {
      a.port = std::stoi(deger(i));
    } else if (k == "--surus-topic") {a.surus_topic = deger(i);} else if (k == "--merve-topic") {
      a.merve_topic = deger(i);
    } else if (k == "--kapi-topic") {a.kapi_topic = deger(i);} else if (k == "--dur-topic") {
      a.dur_topic = deger(i);
    } else if (k == "--ackermann-topic") {a.ackermann_topic = deger(i);} else if (k == "--guvenlik-topic") {
      a.guvenlik_topic = deger(i);
    } else if (k == "--guvenlik-kapali") {a.guvenlik_kapali = true;} else if (k == "--guvenlik-zaman-asimi") {
      a.guvenlik_zaman_asimi = std::stod(deger(i));
    } else if (k == "--kapi-modu") {
      a.kapi_modu = deger(i);
      if (a.kapi_modu != "supervizor" && a.kapi_modu != "merve" && a.kapi_modu != "yok") {
        std::fprintf(stderr, "HATA: --kapi-modu supervizor|merve|yok olmali\n");
        return false;
      }
    } else if (k == "--kapi-yok") {a.kapi_modu = "yok";} else if (k == "--hz") {
      a.hz = std::stod(deger(i));
    } else if (k == "--ileri-pwm") {a.ileri_pwm = std::stoi(deger(i));
    } else if (k == "--max-hiz") {a.max_hiz = std::stod(deger(i));} else if (k == "--max-direksiyon") {
      a.max_direksiyon = std::stod(deger(i));
    } else if (k == "--ileri-pwm-min") {a.ileri_pwm_min = std::stoi(deger(i));} else if (k == "--ileri-pwm-max") {
      a.ileri_pwm_max = std::stoi(deger(i));
    } else if (k == "--geri-pwm-min") {a.geri_pwm_min = std::stoi(deger(i));} else if (k == "--geri-pwm-max") {
      a.geri_pwm_max = std::stoi(deger(i));
    } else if (k == "--hiz-olu-bant") {a.hiz_olu_bant = std::stod(deger(i));} else if (k == "--merve-zaman-asimi") {
      a.merve_zaman_asimi = std::stod(deger(i));
    } else if (k == "--direksiyon-esik") {a.direksiyon_esik = std::stoi(deger(i));} else if (k == "--min-surus-sure") {
      a.min_surus_sure = std::stod(deger(i));
    } else if (k == "--direksiyon-hizi") {a.direksiyon_hizi = std::stod(deger(i));} else if (k == "--direksiyon-min-sure") {
      a.direksiyon_min_sure = std::stod(deger(i));
    } else if (k == "--direksiyon-max-sure") {a.direksiyon_max_sure = std::stod(deger(i));} else if (k == "--direksiyon-tolerans") {
      a.direksiyon_tolerans = std::stoi(deger(i));
    } else if (k == "--kapi-zaman-asimi") {a.kapi_zaman_asimi = std::stod(deger(i));} else if (k == "--kapi-stabil") {
      a.kapi_stabil = std::stod(deger(i));
    } else if (k == "--direksiyon-ters") {a.direksiyon_ters = true;} else if (k == "--geri-kapali") {
      a.geri_izin = false;
    } else if (k == "--kuru") {a.kuru = true;} else if (k == "-h" || k == "--help") {
      std::printf(
        "Kullanim: merve_surus_koprusu [secenekler] [--ros-args ...]\n"
        "  --kapi-modu supervizor|merve|yok  (varsayilan: supervizor)\n"
        "  --guvenlik-kapali      EK GUVENLIK katmanini kapat (DIKKAT, onerilmez)\n"
        "  --guvenlik-topic T     /guvenlik/dur (varsayilan)\n"
        "  --kuru                MQTT'ye basma, sadece ekrana yaz\n"
        "  --ileri-pwm N         duz seyir pwm (varsayilan 100 = SN0600)\n"
        "  --direksiyon-esik N   durup cevirme esigi (varsayilan 45 ~ 18 deg)\n"
        "  --min-surus-sure S    durmadan once en az bu kadar sur (3.0)\n"
        "  --direksiyon-ters     direksiyon yonunu ters cevir\n"
        "  --geri-kapali         GERI komutlarini uygulama\n"
        "  --broker IP --port N --max-hiz M ...\n");
      std::exit(0);
    } else if (k == "--ros-args") {
      for (; i < argc; ++i) {
        ros_argv.push_back(argv[i]);
      }
    } else {
      std::fprintf(stderr, "HATA: bilinmeyen secenek: %s  (--help)\n", k.c_str());
      return false;
    }
  }
  return true;
}

// ---------------------------------------------------------------------- dugum
class SurusKoprusu : public rclcpp::Node
{
public:
  explicit SurusKoprusu(const Ayarlar & ayar)
  : Node("merve_surus_koprusu"), ayar_(ayar),
    mqtt_(ayar.broker, ayar.port, "merve_surus_koprusu")
  {
    using std::placeholders::_1;

    merve_abone_ = create_subscription<nav2_dry_run_msgs::msg::MerveCommand>(
      ayar_.merve_topic, 20, std::bind(&SurusKoprusu::merveGeldi, this, _1));
    kapi_abone_ = create_subscription<std_msgs::msg::String>(
      ayar_.kapi_topic, 10, std::bind(&SurusKoprusu::kapiGeldi, this, _1));
    dur_abone_ = create_subscription<std_msgs::msg::Bool>(
      ayar_.dur_topic, 10, std::bind(&SurusKoprusu::durGeldi, this, _1));
    ackermann_abone_ = create_subscription<nav2_dry_run_msgs::msg::AckermannNow>(
      ayar_.ackermann_topic, 10, std::bind(&SurusKoprusu::ackermannGeldi, this, _1));
    if (!ayar_.guvenlik_kapali) {
      guvenlik_abone_ = create_subscription<std_msgs::msg::Bool>(
        ayar_.guvenlik_topic, 10, std::bind(&SurusKoprusu::guvenlikGeldi, this, _1));
    }

    acilisKomutlari();

    const auto periyot = std::chrono::duration<double>(1.0 / ayar_.hz);
    dongu_zamanlayici_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(periyot),
      std::bind(&SurusKoprusu::dongu, this));
    ekran_zamanlayici_ = create_wall_timer(
      std::chrono::milliseconds(200), std::bind(&SurusKoprusu::ekranYaz, this));
    yayinci_zamanlayici_ = create_wall_timer(
      std::chrono::seconds(5), std::bind(&SurusKoprusu::yayinciKontrol, this));
  }

  // Cikarken araci mutlaka durdur.
  void kapat()
  {
    for (int i = 0; i < 5; ++i) {
      yolla(ILERI_TABAN, "hiz");
      yolla(direksiyonSN(ON_DIREKSIYON_ORTA), "on");
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    mqtt_.kapat();
    std::printf("\n[KAPANIS] Dur komutu gonderildi (SN0500).\n");
    std::fflush(stdout);
  }

private:
  // ------------------------------------------------------------- abonelikler
  void merveGeldi(const nav2_dry_run_msgs::msg::MerveCommand::SharedPtr msg)
  {
    merve_ = msg;
    merve_zamani_ = simdi();
  }

  void kapiGeldi(const std_msgs::msg::String::SharedPtr msg)
  {
    const std::string onceki = kapi_durumu_;
    kapi_durumu_ = msg->data;
    kapi_zamani_ = simdi();
    kapi_gecmisi_.emplace_back(kapi_zamani_, msg->data);
    while (!kapi_gecmisi_.empty() &&
      kapi_gecmisi_.front().first < kapi_zamani_ - ayar_.kapi_stabil)
    {
      kapi_gecmisi_.pop_front();
    }
    if (onceki != msg->data) {
      olayYaz("ENGEL SUPERVIZORU: " + (onceki.empty() ? std::string("-") : onceki) +
        " -> " + msg->data);
    }
  }

  void durGeldi(const std_msgs::msg::Bool::SharedPtr msg) {dur_istegi_ = msg->data;}

  void guvenlikGeldi(const std_msgs::msg::Bool::SharedPtr msg)
  {
    const bool onceki = guvenlik_dur_;
    guvenlik_dur_ = msg->data;
    guvenlik_zamani_ = simdi();
    if (onceki != guvenlik_dur_) {
      olayYaz(std::string("EK GUVENLIK: ") + (guvenlik_dur_ ? "ENGEL - DURULUYOR" : "yol acik"));
    }
  }

  void ackermannGeldi(const nav2_dry_run_msgs::msg::AckermannNow::SharedPtr msg)
  {
    ackermann_ = msg;
    ackermann_zamani_ = simdi();
  }

  // ------------------------------------------------------------------- MQTT
  void yolla(int komut_no, const std::string & tur)
  {
    const std::string yuk = sn_komut(komut_no);
    son_komutlar_[tur] = yuk;
    if (ayar_.kuru) {
      return;
    }
    mqtt_.yayinla(ayar_.surus_topic, yuk);
  }

  void acilisKomutlari()
  {
    yolla(direksiyonSN(ON_DIREKSIYON_ORTA), "on");
    yolla(ILERI_TABAN, "hiz");
  }

  // ------------------------------------------------------------- donusumler
  // on birim (0..200, 100=orta) -> gomulu karta gonderilen double ackerman
  // SN komutu (1201..1401). Firmware arka direksiyonu bunun aynasi olarak
  // otomatik hesaplar (bkz. dosya basindaki komut formati notu).
  static int direksiyonSN(int on_birim)
  {
    return on_birim + DOUBLE_ACKERMAN_TABAN;
  }

  int direksiyonKomutu(double aci_deg) const
  {
    const double aci = kirp(aci_deg, -ayar_.max_direksiyon, ayar_.max_direksiyon);
    double oran = aci / ayar_.max_direksiyon;   // -1 (sag) .. +1 (sol)
    if (ayar_.direksiyon_ters) {
      oran = -oran;
    }
    const double komut = ON_DIREKSIYON_ORTA - oran * 100.0;
    return static_cast<int>(std::lround(
             kirp(komut, static_cast<double>(ON_DIREKSIYON_MIN),
             static_cast<double>(ON_DIREKSIYON_MAX))));
  }

  // {komut, pwm}; pwm 0 ise arac durmali
  std::pair<int, int> hizKomutu(const std::string & yon, double hiz_mps) const
  {
    const double hiz = std::fabs(hiz_mps);
    int taban, pwm_min, pwm_max;
    if (yon == YON_ILERI) {
      taban = ILERI_TABAN;
      pwm_min = ayar_.ileri_pwm_min;
      pwm_max = std::min(ayar_.ileri_pwm_max, ILERI_PWM_TAVAN);
    } else if (yon == YON_GERI) {
      taban = GERI_TABAN;
      pwm_min = ayar_.geri_pwm_min;
      pwm_max = std::min(ayar_.geri_pwm_max, GERI_PWM_TAVAN);
    } else {
      return {ILERI_TABAN, 0};
    }

    if (hiz < ayar_.hiz_olu_bant) {
      return {ILERI_TABAN, 0};
    }

    const double oran = kirp(hiz / ayar_.max_hiz, 0.0, 1.0);
    int pwm = static_cast<int>(std::lround(pwm_min + oran * (pwm_max - pwm_min)));
    pwm = kirp(pwm, pwm_min, pwm_max);
    return {taban + pwm, pwm};
  }

  // --------------------------------------------------------------- /merve
  struct Hedef
  {
    int on;
    int hiz;
    std::string aciklama;
  };

  bool merveTaze() const
  {
    return merve_ && (simdi() - merve_zamani_) <= ayar_.merve_zaman_asimi &&
           merve_->state == "ACTIVE" && merve_->has_command;
  }

  Hedef merveHedefi() const
  {
    if (!merve_) {
      return {ON_DIREKSIYON_ORTA, ILERI_TABAN, "/merve bekleniyor"};
    }
    const double yas = simdi() - merve_zamani_;
    if (yas > ayar_.merve_zaman_asimi) {
      char tampon[64];
      std::snprintf(tampon, sizeof(tampon), "/merve %.1f sn sessiz", yas);
      return {ON_DIREKSIYON_ORTA, ILERI_TABAN, tampon};
    }
    if (merve_->state != "ACTIVE" || !merve_->has_command) {
      return {ON_DIREKSIYON_ORTA, ILERI_TABAN, "Nav2 durumu: " + merve_->state};
    }
    if (!merve_->ackermann_valid) {
      return {ON_DIREKSIYON_ORTA, ILERI_TABAN, "Ackermann disi istek (yerinde donme)"};
    }
    if (merve_->direction == YON_GERI && !ayar_.geri_izin) {
      return {ON_DIREKSIYON_ORTA, ILERI_TABAN, "GERI komut geldi (--geri-kapali)"};
    }
    if (merve_->direction != YON_ILERI && merve_->direction != YON_GERI) {
      return {ON_DIREKSIYON_ORTA, ILERI_TABAN, "Yon: " + merve_->direction};
    }

    const int on = direksiyonKomutu(merve_->steering_angle_deg);
    const auto [hiz_komut, pwm] = hizKomutu(merve_->direction, merve_->speed_mps);
    if (pwm == 0) {
      return {on, ILERI_TABAN, "Hiz olu bant altinda"};
    }

    char tampon[192];
    std::snprintf(
      tampon, sizeof(tampon), "%s %.2f m/s | direksiyon %s %.1fdeg",
      merve_->direction.c_str(), merve_->speed_mps,
      merve_->steering_direction.c_str(), std::fabs(merve_->steering_angle_deg));
    return {on, hiz_komut, tampon};
  }

  // ----------------------------------------------------------------- kapi
  enum class Kapi { ILERI, MANEVRA, DUR };

  std::pair<Kapi, std::string> kapi() const
  {
    if (ayar_.kapi_modu == "yok") {
      return {Kapi::ILERI, "kapi devre disi (--kapi-modu yok)"};
    }

    if (ayar_.kapi_modu == "merve") {
      if (merveTaze()) {
        return {Kapi::MANEVRA, "merve modu: Nav2 komutu var"};
      }
      return {Kapi::ILERI, "merve modu: Nav2 komutu yok -> duz ileri"};
    }

    if (kapi_durumu_.empty()) {
      return {Kapi::DUR, ayar_.kapi_topic + " yok - supervizor calismiyor"};
    }
    const double yas = simdi() - kapi_zamani_;
    if (yas > ayar_.kapi_zaman_asimi) {
      char tampon[128];
      std::snprintf(tampon, sizeof(tampon), "%s %.1f sn sessiz",
        ayar_.kapi_topic.c_str(), yas);
      return {Kapi::DUR, tampon};
    }
    if (dur_istegi_) {
      return {Kapi::DUR, "stop_request = true (engel)"};
    }

    // ONEMLI: gecmise (kapi_gecmisi_) degil, GUNCEL duruma bak.
    // Eskiden son --kapi-stabil saniyedeki TUM gecmis durumlar taraniyordu;
    // STOPPING/PLANNING NAVIGATING'den hemen once HER ZAMAN olustugu icin
    // arac NAVIGATING'e gecince bile ~kapi-stabil saniye boyunca "engelli"
    // sayilip DUR'da kaliyordu (Nav2 gercek manevra komutu uretse bile arac
    // hareket etmiyordu). dur_istegi_ zaten STOPPING/PLANNING/BLOCKED
    // sirasinda supervizor tarafindan anlik olarak true yayinlaniyor, bu
    // yuzden gecmis taramasina hic gerek yok.
    if (kapi_durumu_ == "NAVIGATING") {
      return {Kapi::MANEVRA, "manevra (" + kapi_durumu_ + ")"};
    }
    if (kapi_durumu_ == "NORMAL" || kapi_durumu_ == "COOLDOWN") {
      return {Kapi::ILERI, "engel yok (" + kapi_durumu_ + ")"};
    }
    // STOPPING / PLANNING / BLOCKED: dur_istegi_ burada zaten true olmali,
    // garanti olsun diye yine de DUR.
    return {Kapi::DUR, "durum: " + kapi_durumu_};
  }

  // ------------------------------------------------------- ek guvenlik
  // Bagimsiz LiDAR hard-stop katmani. --kapi-modu ne olursa olsun (supervizor
  // / merve / yok) KOSULSUZ uygulanir; kapi() sonucunun UZERINE yazar.
  // Topic hic gelmediyse ya da bayatladiysa da GUVENLI TARAF secilir (dur).
  std::pair<bool, std::string> ekGuvenlik() const
  {
    if (ayar_.guvenlik_kapali) {
      return {false, "ek guvenlik kapali (--guvenlik-kapali, DIKKAT)"};
    }
    if (guvenlik_zamani_ < 0.0) {
      return {true, ayar_.guvenlik_topic + " henuz gelmedi - guvenli tarafta dur"};
    }
    const double yas = simdi() - guvenlik_zamani_;
    if (yas > ayar_.guvenlik_zaman_asimi) {
      char tampon[128];
      std::snprintf(tampon, sizeof(tampon), "%s %.1f sn sessiz - guvenli tarafta dur",
        ayar_.guvenlik_topic.c_str(), yas);
      return {true, tampon};
    }
    if (guvenlik_dur_) {
      return {true, "engel <= 2m (guvenlik_kapisi)"};
    }
    return {false, "yol acik"};
  }

  // ----------------------------------------------------------- direksiyon
  // /ackerman_now varsa fiziksel direksiyonu komut birimine cevirir.
  bool olculenDireksiyon(int & sonuc) const
  {
    if (!ackermann_ || (simdi() - ackermann_zamani_) > ayar_.ackermann_zaman_asimi) {
      return false;
    }
    const double aci_deg =
      (ackermann_->left_wheel_angle + ackermann_->right_wheel_angle) / 2.0 * 180.0 / M_PI;
    sonuc = direksiyonKomutu(aci_deg);
    return true;
  }

  // true donerse arac beklemeli.
  bool direksiyonFazi(int istenen_on)
  {
    const double t = simdi();
    const int fark = uygulanan_var_ ? std::abs(istenen_on - uygulanan_on_) : ON_DIREKSIYON_MAX;

    bool durma_hakki = true;
    if (faz_ != "DIREKSIYON" && aktif_mi_) {
      durma_hakki = (t - surus_baslangici_) >= ayar_.min_surus_sure;
    }

    if (faz_ != "DIREKSIYON" && fark > ayar_.direksiyon_esik && durma_hakki) {
      const int baslangic = uygulanan_var_ ? uygulanan_on_ : ON_DIREKSIYON_ORTA;
      const double sure = kirp(
        std::abs(istenen_on - baslangic) / ayar_.direksiyon_hizi,
        ayar_.direksiyon_min_sure, ayar_.direksiyon_max_sure);
      hedef_on_ = istenen_on;
      direksiyon_bitis_ = t + sure;
      faz_ = "DIREKSIYON";
      char tampon[160];
      std::snprintf(
        tampon, sizeof(tampon), "DIREKSIYON: hedef %s (%d -> %d, ~%.1f sn) - arac duruyor",
        sn_komut(direksiyonSN(istenen_on)).c_str(), baslangic, istenen_on, sure);
      olayYaz(tampon);
      return true;
    }

    if (faz_ == "DIREKSIYON") {
      int olculen = 0;
      const bool geri_besleme = olculenDireksiyon(olculen);
      const bool oturdu = geri_besleme &&
        std::abs(olculen - hedef_on_) <= ayar_.direksiyon_tolerans;
      if (oturdu || t >= direksiyon_bitis_) {
        uygulanan_on_ = hedef_on_;
        uygulanan_var_ = true;
        faz_ = "SURUS";
        olayYaz(
          "DIREKSIYON TAMAM (" + sn_komut(direksiyonSN(hedef_on_)) + ", " +
          (oturdu ? "/ackerman_now" : "sure doldu") + ") - hareket serbest");
        return false;
      }
      return true;
    }

    // Durmadan takip: kucuk duzeltmeler ve yeni kalkmisken gelen degisimler.
    hedef_on_ = istenen_on;
    uygulanan_on_ = istenen_on;
    uygulanan_var_ = true;
    return false;
  }

  // ---------------------------------------------------------------- dongu
  void dongu()
  {
    std::string mqtt_olay;
    if (!ayar_.kuru && mqtt_.bakim(&mqtt_olay)) {
      olayYaz(mqtt_olay);
    }

    // GPS otonom surus (gps/main.py) calisiyorsa kopru MQTT'ye HICBIR SEY
    // yazmaz - araci tek bir kaynak sursun, ikisi ayni anda yazip
    // cakismasin (SN0500/SN0600 birbirinin ustune binip arac gitmiyordu).
    const bool gps_aktif = gpsAktifMi();
    if (gps_aktif != gps_aktif_onceki_) {
      gps_aktif_onceki_ = gps_aktif;
      olayYaz(gps_aktif
        ? "GPS OTONOM SURUS AKTIF -> kopru SESSIZE ALINDI (MQTT'ye yazmiyor)"
        : "GPS otonom surus durdu -> kopru tekrar surmeye basliyor");
    }
    if (gps_aktif) {
      aciklama_ = "GPS AKTIF - kopru bekliyor (yazmiyor)";
      return;
    }

    const auto [kapi_karari, kapi_aciklama] = kapi();

    int istenen_on, istenen_hiz;
    std::string aciklama;
    if (kapi_karari == Kapi::ILERI) {
      istenen_on = ON_DIREKSIYON_ORTA;
      istenen_hiz = ILERI_TABAN + ayar_.ileri_pwm;
      aciklama = "ILERI seyir pwm " + std::to_string(ayar_.ileri_pwm) + " | " + kapi_aciklama;
    } else if (kapi_karari == Kapi::MANEVRA) {
      const Hedef h = merveHedefi();
      istenen_on = h.on;
      istenen_hiz = h.hiz;
      aciklama = "MANEVRA | " + h.aciklama;
    } else {
      istenen_on = ON_DIREKSIYON_ORTA;
      istenen_hiz = ILERI_TABAN;
      aciklama = "DUR | " + kapi_aciklama;
    }

    // EK GUVENLIK her zaman en son soz sahibi: yukaridaki karar ne olursa
    // olsun, LiDAR 2 m icinde engel gorursen ustune yazar.
    const auto [guvenlik_durmali, guvenlik_aciklama] = ekGuvenlik();
    ek_guvenlik_durum_ = guvenlik_durmali;
    if (guvenlik_durmali) {
      istenen_on = ON_DIREKSIYON_ORTA;
      istenen_hiz = ILERI_TABAN;
      aciklama = "EK GUVENLIK DUR | " + guvenlik_aciklama;
    }

    const bool bekle = direksiyonFazi(istenen_on);

    int gonderilecek_hiz;
    if (bekle) {
      gonderilecek_hiz = ILERI_TABAN;   // SN0500 = dur
      aciklama = "DIREKSIYON BEKLENIYOR | " + aciklama;
    } else {
      gonderilecek_hiz = istenen_hiz;
      if (istenen_hiz == ILERI_TABAN && faz_ == "SURUS") {
        faz_ = "DUR";
      } else if (istenen_hiz != ILERI_TABAN) {
        faz_ = "SURUS";
      }
    }

    aciklama_ = aciklama;

    const bool suruyor = gonderilecek_hiz != ILERI_TABAN;
    if (suruyor != aktif_mi_) {
      aktif_mi_ = suruyor;
      if (suruyor) {
        surus_baslangici_ = simdi();
      }
      olayYaz((suruyor ? "HAREKET BASLADI: " : "DURDU: ") + aciklama);
    }

    siraliYolla(hedef_on_, gonderilecek_hiz);
  }

  // Tek SN komutu tek alan tasidigi icin komutlar sirayla yollanir:
  // hiz, direksiyon (double ackerman, on+arka birlikte) -> 10 Hz'de her biri 5 Hz tazelenir.
  void siraliYolla(int on_komut, int hiz_komut)
  {
    if (sira_ % 2 == 0) {
      yolla(hiz_komut, "hiz");
    } else {
      yolla(direksiyonSN(on_komut), "on");
    }
    ++sira_;
  }

  // ---------------------------------------------------------------- ekran
  void ekranYaz()
  {
    char merve_metni[64];
    if (merve_) {
      std::snprintf(
        merve_metni, sizeof(merve_metni), "/merve:%s(%.1fs)",
        merve_->state.c_str(), simdi() - merve_zamani_);
    } else {
      std::snprintf(merve_metni, sizeof(merve_metni), "/merve:yok");
    }

    const char * mqtt_durum = ayar_.kuru ? "KURU" : (mqtt_.bagli() ? "MQTT-OK" : "MQTT-YOK");

    const char * guvenlik_metni = ayar_.guvenlik_kapali
      ? "KAPALI" : (ek_guvenlik_durum_ ? "DUR" : "acik");

    char satir[640];
    std::snprintf(
      satir, sizeof(satir),
      "[%-10s] %-24s engel:%-12s guvenlik:%-6s %-8s | direksiyon=%s hiz=%s | %s",
      faz_.c_str(), merve_metni,
      kapi_durumu_.empty() ? "-" : kapi_durumu_.c_str(), guvenlik_metni, mqtt_durum,
      son_komutlar_["on"].empty() ? "------" : son_komutlar_["on"].c_str(),
      son_komutlar_["hiz"].empty() ? "------" : son_komutlar_["hiz"].c_str(),
      aciklama_.c_str());

    if (son_satir_ != satir) {
      son_satir_ = satir;
      std::printf("\r\033[K%s", satir);
      std::fflush(stdout);
    }
  }

  void olayYaz(const std::string & metin)
  {
    const std::time_t simdi_ts = std::time(nullptr);
    char damga[16];
    std::strftime(damga, sizeof(damga), "%H:%M:%S", std::localtime(&simdi_ts));
    std::printf("\r\033[K[%s] %s\n", damga, metin.c_str());
    std::fflush(stdout);
    son_satir_.clear();
  }

  void yayinciKontrol()
  {
    if (ayar_.kapi_modu != "supervizor") {
      return;
    }
    const size_t sayi = count_publishers(ayar_.kapi_topic);
    if (sayi > 1 && !yayinci_uyarisi_) {
      yayinci_uyarisi_ = true;
      olayYaz(
        "UYARI: " + ayar_.kapi_topic + " icin " + std::to_string(sayi) +
        " yayinci var! Birden fazla auto_avoidance_supervisor calisiyor, "
        "durumlar birbirine karisiyor - fazlasini kapat.");
    } else if (sayi <= 1) {
      yayinci_uyarisi_ = false;
    }
  }

  // ------------------------------------------------------------- durumlar
  Ayarlar ayar_;
  MiniMqtt mqtt_;

  rclcpp::Subscription<nav2_dry_run_msgs::msg::MerveCommand>::SharedPtr merve_abone_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr kapi_abone_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr dur_abone_;
  rclcpp::Subscription<nav2_dry_run_msgs::msg::AckermannNow>::SharedPtr ackermann_abone_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr guvenlik_abone_;
  rclcpp::TimerBase::SharedPtr dongu_zamanlayici_, ekran_zamanlayici_, yayinci_zamanlayici_;

  nav2_dry_run_msgs::msg::MerveCommand::SharedPtr merve_;
  double merve_zamani_ = 0.0;
  nav2_dry_run_msgs::msg::AckermannNow::SharedPtr ackermann_;
  double ackermann_zamani_ = 0.0;

  std::string kapi_durumu_;
  double kapi_zamani_ = 0.0;
  std::deque<std::pair<double, std::string>> kapi_gecmisi_;
  bool dur_istegi_ = false;

  bool guvenlik_dur_ = true;   // ilk mesaj gelene kadar GUVENLI TARAF: dur
  double guvenlik_zamani_ = -1.0;  // -1 = hic mesaj gelmedi
  bool ek_guvenlik_durum_ = true;  // son dongu()'de uygulanan karar (ekran icin)

  std::string faz_ = "BASLIYOR";
  int hedef_on_ = ON_DIREKSIYON_ORTA;
  int uygulanan_on_ = ON_DIREKSIYON_ORTA;
  bool uygulanan_var_ = false;
  double direksiyon_bitis_ = 0.0;
  bool aktif_mi_ = false;
  double surus_baslangici_ = 0.0;
  bool gps_aktif_onceki_ = false;

  unsigned long sira_ = 0;
  std::string son_satir_, aciklama_ = "baslatiliyor";
  std::map<std::string, std::string> son_komutlar_{{"on", ""}, {"hiz", ""}};
  bool yayinci_uyarisi_ = false;
};

}  // namespace

int main(int argc, char ** argv)
{
  Ayarlar ayar;
  std::vector<std::string> ros_argv{argv[0]};
  if (!ayarlari_oku(argc, argv, ayar, ros_argv)) {
    return 2;
  }

  std::printf("%s\n", std::string(78, '=').c_str());
  std::printf(" MERVE SURUS KOPRUSU (C++)  |  /merve  ->  MQTT /oGaca/surus  ->  arac\n");
  std::printf("%s\n", std::string(78, '=').c_str());
  std::printf("  Broker         : %s:%d%s\n", ayar.broker.c_str(), ayar.port,
    ayar.kuru ? "   [KURU CALISMA]" : "");
  std::printf("  Komut kaynagi  : %s\n", ayar.merve_topic.c_str());
  if (ayar.kapi_modu == "supervizor") {
    std::printf("  Engel kapisi   : %s\n", ayar.kapi_topic.c_str());
  } else if (ayar.kapi_modu == "merve") {
    std::printf("  Engel kapisi   : %s (supervizor yok sayiliyor)\n", ayar.merve_topic.c_str());
  } else {
    std::printf("  Engel kapisi   : YOK - her zaman duz ileri (DIKKAT)\n");
  }
  if (ayar.guvenlik_kapali) {
    std::printf("  EK GUVENLIK    : KAPALI (--guvenlik-kapali) - ONERILMEZ\n");
  } else {
    std::printf("  EK GUVENLIK    : %s (bagimsiz LiDAR, engel <=2m -> KOSULSUZ dur)\n",
      ayar.guvenlik_topic.c_str());
  }
  std::printf("  Normal seyir   : DUZ ILERI, %s (pwm %d)\n",
    sn_komut(ILERI_TABAN + ayar.ileri_pwm).c_str(), ayar.ileri_pwm);
  std::printf("  Manevra hizi   : %.2f m/s -> ileri pwm %d / geri pwm %d\n",
    ayar.max_hiz, ayar.ileri_pwm_max, ayar.geri_pwm_max);
  std::printf("  Direksiyon     : +-%.0f deg -> double ackerman %s..%s, esik %d birim%s\n",
    ayar.max_direksiyon, sn_komut(DOUBLE_ACKERMAN_TABAN).c_str(),
    sn_komut(DOUBLE_ACKERMAN_TABAN + ON_DIREKSIYON_MAX).c_str(),
    ayar.direksiyon_esik, ayar.direksiyon_ters ? "  (TERS)" : "");
  std::printf("  Duzen          : kalkistan once direksiyon; giderken en az %.1f sn "
    "yol alinmadan durulmaz\n", ayar.min_surus_sure);
  std::printf("  Cikis: Ctrl+C  (cikarken SN0500 dur komutu gonderilir)\n");
  std::printf("%s\n", std::string(78, '-').c_str());
  std::fflush(stdout);

  std::vector<char *> ros_c_argv;
  for (auto & s : ros_argv) {
    ros_c_argv.push_back(s.data());
  }
  rclcpp::init(static_cast<int>(ros_c_argv.size()), ros_c_argv.data());

  auto dugum = std::make_shared<SurusKoprusu>(ayar);
  rclcpp::spin(dugum);
  dugum->kapat();
  rclcpp::shutdown();
  return 0;
}
