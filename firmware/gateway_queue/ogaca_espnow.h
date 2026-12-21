// OGACA ESP-NOW cercevesi - gateway_queue ve main_board'da BIREBIR AYNI olmali.
// (Arduino IDE eskiz klasoru disindan #include yapamadigi icin iki kopya var;
//  birini degistirirsen digerine de kopyala: firmware/README.md)
//
// NEDEN: Eskiden iki kart da FF:FF:FF:FF:FF:FF yayin adresine duz metin
// ("SN0500", "DF1", ...) gonderiyordu ve alici gondereni HIC kontrol etmiyordu.
// Ayni kanaldaki baska bir ESP (baska takim, ayni ornek kod) "SN...." yayinlayinca
// bizim arac o komutla hareket etti. Artik her paket:
//   - "OGC1" sihirli baslik + paket tipi (komut / geri bildirim) tasir,
//   - takima ozel anahtarla HMAC-SHA256 (16 bayt) imzalanir,
//   - acilis kimligi + artan sayac ile eski paketin tekrar oynatilmasi elenir,
//   - (istege bagli) yalnizca sabitlenmis MAC adresinden kabul edilir.
// Ilk dogrulanmis paketten sonra karsi kartin MAC'i ogrenilir ve gonderim
// yayin yerine o MAC'e (unicast) yapilir: boylece MAC katmani ACK + yeniden
// deneme de devreye girer (yayinda ACK yoktur, paket sessizce kaybolur).
#pragma once

#include <stdint.h>
#include <string.h>

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
  #define OGACA_ESP32 1
#endif

#if defined(OGACA_ESP32)
  #include <esp_now.h>
  #include <esp_random.h>
  #include <freertos/FreeRTOS.h>
  #include <mbedtls/md.h>
#else
  // Yalnizca PC'deki birim testi icin (firmware/test/).
  #include <openssl/hmac.h>
  #include <openssl/evp.h>
#endif

// Takima ozel anahtar. ogaca_anahtar.h git'e girmez (.gitignore); iki kartin
// klasorune de AYNI dosyayi koy. Ornek: ogaca_anahtar.h.ornek
#if defined(__has_include)
  #if __has_include("ogaca_anahtar.h")
    #include "ogaca_anahtar.h"
  #endif
#endif
#ifndef OGACA_ESPNOW_ANAHTAR
  #warning "ogaca_anahtar.h yok: varsayilan (herkese acik) ESP-NOW anahtari kullaniliyor"
  #define OGACA_ESPNOW_ANAHTAR "OGACA-varsayilan-anahtar-DEGISTIR"
#endif

#define OGACA_SIHIR0 'O'
#define OGACA_SIHIR1 'G'
#define OGACA_SIHIR2 'C'
#define OGACA_SIHIR3 '1'

#define OGACA_TIP_KOMUT        'K'  // gateway -> ana kart
#define OGACA_TIP_GERI_BILDIRIM 'F' // ana kart -> gateway

#define OGACA_BASLIK_BOYU 14        // sihir(4) tip(1) uzunluk(1) oturum(4) sayac(4)
#define OGACA_ETIKET_BOYU 16        // kesilmis HMAC-SHA256
#define OGACA_YUK_MAX     96
#define OGACA_CERCEVE_MAX (OGACA_BASLIK_BOYU + OGACA_YUK_MAX + OGACA_ETIKET_BOYU)

static inline void ogaca_u32_yaz(uint8_t *p, uint32_t d) {
  p[0] = (uint8_t)d; p[1] = (uint8_t)(d >> 8); p[2] = (uint8_t)(d >> 16); p[3] = (uint8_t)(d >> 24);
}
static inline uint32_t ogaca_u32_oku(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline bool ogaca_hmac(const uint8_t *veri, size_t uzunluk, uint8_t cikti[32]) {
  const uint8_t *anahtar = (const uint8_t *)OGACA_ESPNOW_ANAHTAR;
  const size_t anahtar_boyu = sizeof(OGACA_ESPNOW_ANAHTAR) - 1;
#if defined(OGACA_ESP32)
  const mbedtls_md_info_t *bilgi = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  return bilgi != nullptr &&
         mbedtls_md_hmac(bilgi, anahtar, anahtar_boyu, veri, uzunluk, cikti) == 0;
#else
  unsigned int n = 32;
  return HMAC(EVP_sha256(), anahtar, (int)anahtar_boyu, veri, uzunluk, cikti, &n) != nullptr;
#endif
}

// Paketi olusturur, toplam bayt sayisini dondurur (hata: 0).
static inline size_t ogaca_cerceve_olustur(uint8_t *cikti, uint8_t tip, uint32_t oturum,
                                           uint32_t sayac, const char *yuk, size_t yuk_boyu) {
  if (cikti == nullptr || yuk == nullptr || yuk_boyu == 0 || yuk_boyu > OGACA_YUK_MAX) return 0;
  cikti[0] = OGACA_SIHIR0; cikti[1] = OGACA_SIHIR1; cikti[2] = OGACA_SIHIR2; cikti[3] = OGACA_SIHIR3;
  cikti[4] = tip;
  cikti[5] = (uint8_t)yuk_boyu;
  ogaca_u32_yaz(cikti + 6, oturum);
  ogaca_u32_yaz(cikti + 10, sayac);
  memcpy(cikti + OGACA_BASLIK_BOYU, yuk, yuk_boyu);
  uint8_t ozet[32];
  const size_t imzali = OGACA_BASLIK_BOYU + yuk_boyu;
  if (!ogaca_hmac(cikti, imzali, ozet)) return 0;
  memcpy(cikti + imzali, ozet, OGACA_ETIKET_BOYU);
  return imzali + OGACA_ETIKET_BOYU;
}

// Alici durumu: karsi kartin son oturumu/sayaci ve MAC'i.
struct OgacaAlici {
  uint8_t beklenen_tip;
  uint8_t sabit_mac[6];      // hepsi 0 ise ilk dogrulanmis gondericiden ogrenilir
  bool    oturum_var;
  uint32_t oturum;
  uint32_t son_sayac;
  uint8_t karsi_mac[6];
  bool    karsi_mac_var;
  uint32_t reddedilen;       // tani icin: elenen paket sayisi
};

enum OgacaSonuc {
  OGACA_KABUL = 0,
  OGACA_RED_BOY,
  OGACA_RED_SIHIR,
  OGACA_RED_TIP,
  OGACA_RED_IMZA,
  OGACA_RED_MAC,
  OGACA_RED_TEKRAR,
};

static inline void ogaca_alici_hazirla(OgacaAlici *a, uint8_t beklenen_tip, const uint8_t sabit_mac[6]) {
  memset(a, 0, sizeof(*a));
  a->beklenen_tip = beklenen_tip;
  if (sabit_mac != nullptr) memcpy(a->sabit_mac, sabit_mac, 6);
}

static inline bool ogaca_mac_sifir(const uint8_t m[6]) {
  return (m[0] | m[1] | m[2] | m[3] | m[4] | m[5]) == 0;
}

// 1. adim, durumsuz: boy, baslik, tip, MAC, imza. Kilit GEREKTIRMEZ (HMAC bellek
// ayirir; kritik bolumde cagrilmamali). a'nin yalnizca sabit alanlarini okur.
static inline OgacaSonuc ogaca_cerceve_dogrula(const OgacaAlici *a, const uint8_t gonderen_mac[6],
                                               const uint8_t *veri, int uzunluk) {
  OgacaSonuc s = OGACA_KABUL;
  if (veri == nullptr || uzunluk < OGACA_BASLIK_BOYU + 1 + OGACA_ETIKET_BOYU ||
      uzunluk > OGACA_CERCEVE_MAX) {
    s = OGACA_RED_BOY;
  } else if (veri[0] != OGACA_SIHIR0 || veri[1] != OGACA_SIHIR1 ||
             veri[2] != OGACA_SIHIR2 || veri[3] != OGACA_SIHIR3) {
    s = OGACA_RED_SIHIR;
  } else if (veri[4] != a->beklenen_tip) {
    s = OGACA_RED_TIP;     // kendi yayinimizin yansimasi / yanlis yon
  } else if ((int)veri[5] + OGACA_BASLIK_BOYU + OGACA_ETIKET_BOYU != uzunluk || veri[5] == 0) {
    s = OGACA_RED_BOY;
  } else if (!ogaca_mac_sifir(a->sabit_mac) &&
             (gonderen_mac == nullptr || memcmp(gonderen_mac, a->sabit_mac, 6) != 0)) {
    s = OGACA_RED_MAC;
  }

  if (s == OGACA_KABUL) {
    const size_t imzali = OGACA_BASLIK_BOYU + veri[5];
    uint8_t ozet[32];
    if (!ogaca_hmac(veri, imzali, ozet)) {
      s = OGACA_RED_IMZA;
    } else {
      uint8_t fark = 0;  // sabit zamanli karsilastirma
      for (int i = 0; i < OGACA_ETIKET_BOYU; i++) fark |= (uint8_t)(ozet[i] ^ veri[imzali + i]);
      if (fark != 0) s = OGACA_RED_IMZA;
    }
  }
  return s;
}

// 2. adim, durumlu: tekrar (replay) kontrolu + karsi MAC'i ogrenme. Dogrulanmis
// paketle cagrilir; ESP32'de kisa kritik bolum icinde calisir.
static inline OgacaSonuc ogaca_durum_guncelle(OgacaAlici *a, OgacaSonuc s, const uint8_t gonderen_mac[6],
                                              const uint8_t *veri, char *yuk_cikti) {
  if (s == OGACA_KABUL) {
    const uint32_t oturum = ogaca_u32_oku(veri + 6);
    const uint32_t sayac = ogaca_u32_oku(veri + 10);
    // Ayni oturumda sayac artmali. Oturum degisti = karsi kart yeniden basladi.
    if (a->oturum_var && oturum == a->oturum && sayac <= a->son_sayac) {
      s = OGACA_RED_TEKRAR;
    } else {
      a->oturum_var = true;
      a->oturum = oturum;
      a->son_sayac = sayac;
      if (gonderen_mac != nullptr) {
        memcpy(a->karsi_mac, gonderen_mac, 6);
        a->karsi_mac_var = true;
      }
      memcpy(yuk_cikti, veri + OGACA_BASLIK_BOYU, veri[5]);
      yuk_cikti[veri[5]] = '\0';
    }
  }

  if (s != OGACA_KABUL) a->reddedilen++;
  return s;
}

// Tek parca kullanim (PC testi / tek gorevli alici).
// Dogrulanirsa yuk'u (sonu '\0') yuk_cikti'ya yazar. yuk_cikti >= OGACA_YUK_MAX+1 olmali.
static inline OgacaSonuc ogaca_cerceve_coz(OgacaAlici *a, const uint8_t gonderen_mac[6],
                                           const uint8_t *veri, int uzunluk, char *yuk_cikti) {
  return ogaca_durum_guncelle(a, ogaca_cerceve_dogrula(a, gonderen_mac, veri, uzunluk),
                              gonderen_mac, veri, yuk_cikti);
}

#if defined(OGACA_ESP32)
// ---------------- ESP32 tarafi: gonderici + ogrenilen MAC'e unicast ----------------
// Alma geri cagirmasi Wi-Fi gorevinde, gonderim ana dongude calisir; paylasilan
// alanlar kilitle korunur. esp_now_add_peer geri cagirmada degil gonderirken yapilir.
struct OgacaBaglanti {
  OgacaAlici alici;
  uint8_t gonderim_tipi;
  uint32_t oturum;
  uint32_t sayac;
  uint8_t peer_mac[6];
  bool peer_ekli;
  portMUX_TYPE kilit;
};

static const uint8_t OGACA_YAYIN_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// esp_now_init() SONRASI, her yeniden baslatmada cagir (deinit peer listesini siler).
static inline bool ogaca_baglanti_baslat(OgacaBaglanti *b, uint8_t gonderim_tipi,
                                         uint8_t beklenen_tip, const uint8_t sabit_mac[6],
                                         bool ilk_kez) {
  if (ilk_kez) {
    portMUX_INITIALIZE(&b->kilit);
    ogaca_alici_hazirla(&b->alici, beklenen_tip, sabit_mac);
    b->oturum = esp_random();
    b->sayac = 0;
  }
  b->gonderim_tipi = gonderim_tipi;
  b->peer_ekli = false;
  // Karsi MAC bilinene kadar yayin peer'i gerekli.
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, OGACA_YAYIN_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_err_t e = esp_now_add_peer(&peer);
  return e == ESP_OK || e == ESP_ERR_ESPNOW_EXIST;
}

// Geri cagirmadan cagir. Kabulde yuk'u yazar.
static inline OgacaSonuc ogaca_baglanti_al(OgacaBaglanti *b, const esp_now_recv_info_t *bilgi,
                                           const uint8_t *veri, int uzunluk, char *yuk_cikti) {
  const uint8_t *mac = bilgi ? bilgi->src_addr : nullptr;
  OgacaSonuc s = ogaca_cerceve_dogrula(&b->alici, mac, veri, uzunluk);  // kilitsiz (HMAC)
  portENTER_CRITICAL(&b->kilit);
  s = ogaca_durum_guncelle(&b->alici, s, mac, veri, yuk_cikti);
  portEXIT_CRITICAL(&b->kilit);
  return s;
}

static inline esp_err_t ogaca_baglanti_gonder(OgacaBaglanti *b, const char *yuk, size_t yuk_boyu) {
  uint8_t hedef[6];
  bool biliniyor;
  portENTER_CRITICAL(&b->kilit);
  biliniyor = b->alici.karsi_mac_var;
  if (biliniyor) memcpy(hedef, b->alici.karsi_mac, 6);
  portEXIT_CRITICAL(&b->kilit);

  if (biliniyor && (!b->peer_ekli || memcmp(hedef, b->peer_mac, 6) != 0)) {
    if (b->peer_ekli) esp_now_del_peer(b->peer_mac);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, hedef, 6);
    peer.channel = 0;
    peer.encrypt = false;
    esp_err_t e = esp_now_add_peer(&peer);
    b->peer_ekli = (e == ESP_OK || e == ESP_ERR_ESPNOW_EXIST);
    if (b->peer_ekli) memcpy(b->peer_mac, hedef, 6);
  }

  uint8_t cerceve[OGACA_CERCEVE_MAX];
  size_t n = ogaca_cerceve_olustur(cerceve, b->gonderim_tipi, b->oturum, ++b->sayac, yuk, yuk_boyu);
  if (n == 0) return ESP_ERR_INVALID_ARG;
  return esp_now_send(b->peer_ekli ? b->peer_mac : OGACA_YAYIN_MAC, cerceve, n);
}
#endif  // OGACA_ESP32
