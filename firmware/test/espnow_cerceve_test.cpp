// PC'de ESP-NOW cerceve mantigi testi (donanim gerektirmez):
//   g++ -std=c++17 -Wall -Wextra -I../gateway_queue espnow_cerceve_test.cpp -lcrypto -o /tmp/t && /tmp/t
#include "ogaca_espnow.h"

#include <cstdio>
#include <cstring>

static int hata = 0;
#define KONTROL(kosul) do { if (!(kosul)) { std::printf("HATA satir %d: %s\n", __LINE__, #kosul); hata++; } } while (0)

static const uint8_t MAC_GATEWAY[6] = {0x24, 0x6F, 0x28, 0x01, 0x02, 0x03};
static const uint8_t MAC_YABANCI[6] = {0x24, 0x6F, 0x28, 0xAA, 0xBB, 0xCC};

int main() {
  uint8_t c[OGACA_CERCEVE_MAX];
  char yuk[OGACA_YUK_MAX + 1];

  OgacaAlici ana;  // ana kart: komut bekler, MAC ogrenir
  ogaca_alici_hazirla(&ana, OGACA_TIP_KOMUT, nullptr);

  // 1) Saldiri/karisma senaryosu: baska takimin duz metin yayini.
  const char *duz = "SN0700";
  KONTROL(ogaca_cerceve_coz(&ana, MAC_YABANCI, (const uint8_t *)duz, 6, yuk) == OGACA_RED_BOY);
  char uzun_duz[40] = "SN0700SN0700SN0700SN0700SN0700SN07";
  KONTROL(ogaca_cerceve_coz(&ana, MAC_YABANCI, (const uint8_t *)uzun_duz, 34, yuk) == OGACA_RED_SIHIR);
  KONTROL(!ana.karsi_mac_var);

  // 2) Gecerli komut kabul edilir, yuk dogru, gonderen MAC ogrenilir.
  size_t n = ogaca_cerceve_olustur(c, OGACA_TIP_KOMUT, 111, 1, "SN0500", 6);
  KONTROL(n == OGACA_BASLIK_BOYU + 6 + OGACA_ETIKET_BOYU);
  KONTROL(ogaca_cerceve_coz(&ana, MAC_GATEWAY, c, (int)n, yuk) == OGACA_KABUL);
  KONTROL(std::strcmp(yuk, "SN0500") == 0);
  KONTROL(ana.karsi_mac_var && std::memcmp(ana.karsi_mac, MAC_GATEWAY, 6) == 0);

  // 3) Ayni paket tekrar oynatilirsa reddedilir.
  KONTROL(ogaca_cerceve_coz(&ana, MAC_GATEWAY, c, (int)n, yuk) == OGACA_RED_TEKRAR);

  // 4) Tek bit degisirse imza tutmaz (yuk "SN0500" -> "SN0900").
  n = ogaca_cerceve_olustur(c, OGACA_TIP_KOMUT, 111, 2, "SN0500", 6);
  c[OGACA_BASLIK_BOYU + 3] = '9';
  KONTROL(ogaca_cerceve_coz(&ana, MAC_GATEWAY, c, (int)n, yuk) == OGACA_RED_IMZA);

  // 5) Yanlis tip (ana kartin kendi geri bildiriminin yansimasi) reddedilir.
  n = ogaca_cerceve_olustur(c, OGACA_TIP_GERI_BILDIRIM, 111, 3, "FB,1,0,0,0,1,0,0", 16);
  KONTROL(ogaca_cerceve_coz(&ana, MAC_GATEWAY, c, (int)n, yuk) == OGACA_RED_TIP);

  // 6) Gateway yeniden basladi: yeni oturum, sayac 1'den -> kabul.
  n = ogaca_cerceve_olustur(c, OGACA_TIP_KOMUT, 222, 1, "DF1", 3);
  KONTROL(ogaca_cerceve_coz(&ana, MAC_GATEWAY, c, (int)n, yuk) == OGACA_KABUL);
  KONTROL(std::strcmp(yuk, "DF1") == 0);

  // 7) Sabit MAC tanimliysa baska MAC'ten gelen (imzasi dogru olsa bile) reddedilir.
  OgacaAlici sabit;
  ogaca_alici_hazirla(&sabit, OGACA_TIP_KOMUT, MAC_GATEWAY);
  n = ogaca_cerceve_olustur(c, OGACA_TIP_KOMUT, 333, 1, "SN0500", 6);
  KONTROL(ogaca_cerceve_coz(&sabit, MAC_YABANCI, c, (int)n, yuk) == OGACA_RED_MAC);
  KONTROL(ogaca_cerceve_coz(&sabit, MAC_GATEWAY, c, (int)n, yuk) == OGACA_KABUL);

  // 8) Bozuk uzunluk alani / kesik paket.
  n = ogaca_cerceve_olustur(c, OGACA_TIP_KOMUT, 111, 10, "SN0500", 6);
  KONTROL(ogaca_cerceve_coz(&ana, MAC_GATEWAY, c, (int)n - 1, yuk) == OGACA_RED_BOY);
  c[5] = 200;
  KONTROL(ogaca_cerceve_coz(&ana, MAC_GATEWAY, c, (int)n, yuk) == OGACA_RED_BOY);

  // 9) Yuk siniri.
  char buyuk[OGACA_YUK_MAX + 1];
  std::memset(buyuk, 'A', sizeof(buyuk));
  KONTROL(ogaca_cerceve_olustur(c, OGACA_TIP_KOMUT, 1, 1, buyuk, OGACA_YUK_MAX) != 0);
  KONTROL(ogaca_cerceve_olustur(c, OGACA_TIP_KOMUT, 1, 1, buyuk, OGACA_YUK_MAX + 1) == 0);
  KONTROL(ogaca_cerceve_olustur(c, OGACA_TIP_KOMUT, 1, 1, buyuk, 0) == 0);
  KONTROL(OGACA_CERCEVE_MAX <= 250);  // ESP-NOW v1 paket siniri

  KONTROL(ana.reddedilen == 7);

  std::printf(hata ? "%d HATA\n" : "TUM TESTLER GECTI\n", hata);
  return hata ? 1 : 0;
}
