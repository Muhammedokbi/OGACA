#include <ESP32Servo.h>
#include <ESP32Encoder.h>
#include <ETH.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <esp_now.h>
#include <stdlib.h>

// ======================= Ekran Ayarları =======================
#define EKRAN_GENISLIK 128
#define EKRAN_YUKSEKLIK 32
#define OLED_RESET     -1
#define I2C_SDA 16
#define I2C_SCL 17
#define DAHILI_LED_PIN 2

Adafruit_SSD1306 ekran(EKRAN_GENISLIK, EKRAN_YUKSEKLIK, &Wire, OLED_RESET);

// ======================= W5500 Ethernet Ayarları =======================
// ESP32 VSPI pinleri. Fiziksel bağlantınız farklıysa yalnızca bu pinleri değiştirin.
#define W5500_SCK_PIN   18
#define W5500_MISO_PIN  19
#define W5500_MOSI_PIN  23
#define W5500_CS_PIN     5
#define W5500_INT_PIN    4
#define W5500_RST_PIN   22

typedef struct {
  char msgData[128];
  int msgLen;
} EspNowMsg;

QueueHandle_t esp_now_queue;

// PC: 192.168.3.100/24, ESP32: 192.168.3.101/24
const IPAddress KART_IP(192, 168, 3, 101);
const IPAddress AG_GECIDI(192, 168, 3, 1);
const IPAddress ALT_AG_MASKESI(255, 255, 255, 0);

// ESP32 çekirdek numaraları 0 ve 1'dir.
#define HABERLESME_CEKIRDEGI 0
#define ENKODER_CEKIRDEGI    1
#define ENCODER_AKTIF

volatile bool ethernet_bagli = false;
bool ekran_hazir = false;
bool esp_now_hazir = false;

// ======================= MQTT Ayarları =======================
// Broker'i baska bir cihazda calistiriyorsan (orn. PC 192.168.3.100) bu IP'yi degistir.
const IPAddress MQTT_BROKER_IP(192, 168, 3, 100);
const uint16_t MQTT_PORT = 1883;
const char *MQTT_ISTEMCI_ID = "robotaksi-servo";

// Komut gonder, yanit/telemetri al: hepsi /oGaca altinda.
const char *MQTT_KOMUT_TOPIC       = "/oGaca/komut";        // publish: "S3,1500", "ENC" ...
const char *MQTT_YANIT_TOPIC       = "/oGaca/yanit";        // komutun sonucu buraya publish edilir
const char *MQTT_SOL_ENCODER_TOPIC = "/oGaca/sol-encoder";  // sol enkoder sayaci, periyodik yayinlanir
const char *MQTT_SAG_ENCODER_TOPIC = "/oGaca/sag-encoder";  // sag enkoder sayaci, periyodik yayinlanir
#define MQTT_YAYIN_PERIYODU_MS 100

NetworkClient mqtt_ag_istemcisi;
PubSubClient mqtt(mqtt_ag_istemcisi);

// PC'den MQTT ile gelen komutlar bu topic'lere dusunce ESP-NOW ile ana karta
// (motor) iletilir. Ana kart WiFi router'a baglanmadan bu komutlari alabilir.
const char *MQTT_SURUS_KOMUT_TOPIC       = "/oGaca/surus";         // "SN0500" - direksiyon/hiz
const char *MQTT_DIFERANSIYEL_KOMUT_TOPIC = "/oGaca/diferansiyel";  // "1" / "0"
const char *MQTT_SINYAL_KOMUT_TOPIC       = "/oGaca/sinyal";        // "sol" / "sag" / "kapali"
const char *MQTT_FARLAR_KOMUT_TOPIC       = "/oGaca/farlar";        // "1" / "0"

// Ana karttan ESP-NOW ile gelen durum, ayri ayri topic'lere dagitilir.
const char *MQTT_GB_MOD_TOPIC          = "/oGaca/geri-bildirim/mod";           // "otonom" / "manuel"
const char *MQTT_GB_HIZ_SOL_TOPIC      = "/oGaca/geri-bildirim/hiz-sol";
const char *MQTT_GB_HIZ_SAG_TOPIC      = "/oGaca/geri-bildirim/hiz-sag";
const char *MQTT_GB_SON_KOMUT_TOPIC    = "/oGaca/geri-bildirim/son-komut-ms";
const char *MQTT_GB_DIFERANSIYEL_TOPIC = "/oGaca/geri-bildirim/diferansiyel"; // "acik" / "kapali"
const char *MQTT_GB_SINYAL_TOPIC       = "/oGaca/geri-bildirim/sinyal";       // "sol" / "sag" / "kapali"
const char *MQTT_GB_FARLAR_TOPIC       = "/oGaca/geri-bildirim/farlar";       // "acik" / "kapali"
// Elenen (imzasiz/yabanci/tekrar) ESP-NOW paket sayisi, saniyede bir. Artiyorsa
// cevrede ayni kanalda baska ESP'ler yayin yapiyor demektir.
const char *MQTT_ESPNOW_RED_TOPIC      = "/oGaca/geri-bildirim/espnow-reddedilen";

// ======================= ESP-NOW (Ana Karta Koprulenme) =======================
// Paketler imzali (ogaca_espnow.h). Ana kartin MAC'i ilk dogrulanmis geri
// bildirimden ogrenilir ve komutlar o MAC'e (unicast) gider. MAC'i elle
// sabitlemek istersen ana kartin seri ekraninda yazan adresi buraya yaz;
// hepsi 0 kalirsa otomatik ogrenilir (imza zaten yabanci paketleri eler).
#include "ogaca_espnow.h"
const uint8_t ANA_KART_MAC[6] = {0, 0, 0, 0, 0, 0};
OgacaBaglanti esp_now_baglanti;
bool esp_now_baglanti_kuruldu = false;

// Ana karttan gelen: FB,<mod>,<hizSol>,<hizSag>,<sonKomutMs>,<dif>,<sinyal>,<far>
void esp_now_veri_geldi(const esp_now_recv_info_t *bilgi, const uint8_t *veri, int uzunluk) {
  // Callback Wi-Fi görevinde çalışır; ISR kuyruğu yerine beklemesiz normal
  // kuyruk API'si kullanılır.
  EspNowMsg mesaj;
  if (esp_now_queue == nullptr) {
    return;
  }
  // Imzasiz/yabanci/tekrar paketler burada elenir (sayi: alici.reddedilen).
  if (ogaca_baglanti_al(&esp_now_baglanti, bilgi, veri, uzunluk, mesaj.msgData) != OGACA_KABUL) {
    return;
  }
  mesaj.msgLen = strlen(mesaj.msgData);
  xQueueSend(esp_now_queue, &mesaj, 0);
}

void esp_now_baslat() {
  WiFi.mode(WIFI_STA);

  // WiFi.mode() dönünce radyo her zaman hemen hazır olmuyor; MAC adresi
  // sıfır (00:00:00:00:00:00) geliyorsa esp_now_send() sessizce başarısız
  // oluyordu. Radyo gerçekten hazır olana kadar (en fazla 1 sn) bekleriz.
  uint8_t mac[6] = {0};
  int denenen = 0;
  do {
    WiFi.macAddress(mac);
    if (mac[0] || mac[1] || mac[2] || mac[3] || mac[4] || mac[5]) {
      break;
    }
    delay(50);
    denenen++;
  } while (denenen < 20);

  if (mac[0] == 0 && mac[1] == 0 && mac[2] == 0 && mac[3] == 0 && mac[4] == 0 && mac[5] == 0) {
    Serial.println("[ESPNOW] HATA: 1 sn sonra hala MAC adresi 00:00:00:00:00:00! "
                    "WiFi radyosu baslamadi, ESP-NOW calismayacak.");
    esp_now_hazir = false;
    return;
  }

  if (esp_now_init() != ESP_OK) {
    Serial.println("[ESPNOW] Baslatilamadi!");
    esp_now_hazir = false;
    return;
  }

  if (!ogaca_baglanti_baslat(&esp_now_baglanti, OGACA_TIP_KOMUT, OGACA_TIP_GERI_BILDIRIM,
                             ANA_KART_MAC, !esp_now_baglanti_kuruldu)) {
    Serial.println("[ESPNOW] Yayin peer'i eklenemedi");
    esp_now_deinit();
    esp_now_hazir = false;
    return;
  }
  esp_now_baglanti_kuruldu = true;
  esp_err_t callback_sonucu = esp_now_register_recv_cb(esp_now_veri_geldi);
  if (callback_sonucu != ESP_OK) {
    Serial.printf("[ESPNOW] Alici callback'i kaydedilemedi, hata=%d\n", callback_sonucu);
    esp_now_deinit();
    esp_now_hazir = false;
    return;
  }
  esp_now_hazir = true;

  Serial.print("[ESPNOW] Bu kartin MAC adresi: ");
  Serial.println(WiFi.macAddress());
}

void esp_now_surus_komutu_gonder(const String &komut) {
  if (!esp_now_hazir) {
    Serial.println("[ESPNOW] Komut gonderilemedi: ESP-NOW hazir degil.");
    return;
  }

  esp_err_t sonuc = ogaca_baglanti_gonder(&esp_now_baglanti, komut.c_str(), komut.length());
  if (sonuc != ESP_OK) {
    Serial.print("[ESPNOW] Gonderim HATASI (");
    Serial.print(sonuc);
    Serial.print("): ");
    Serial.println(komut);
  }
}

// ======================= Servo Pinleri =======================

#define SERVO1_PIN 13  // Şemadaki SERVO1
#define SERVO2_PIN 14  // Şemadaki SERVO2
#define SERVO3_PIN 27  // Şemadaki SERVO3
#define SERVO4_PIN 26  // Şemadaki SERVO4
#define SERVO5_PIN 25  // Şemadaki SERVO5
#define SERVO6_PIN 33  // Şemadaki SERVO6

Servo motor1; // serit servo 1
Servo motor2; // serit servo 2
Servo motor3; // tabela servo 3
Servo motor4; // tabela servo 4
Servo motor5; // engel servo 5ysü
Servo motor6; // engel servo 6
Servo *servo_motorlari[] = {&motor1, &motor2, &motor3, &motor4, &motor5, &motor6};

// ESP-NOW gelince farkli bir gorev/cekirdekten de servo yazilacak;
// ayni servoya es zamanli erisimi bu kilit onluyor.
SemaphoreHandle_t servo_kilidi;

// ======================= Enkoder Pinleri =======================
#define SOL_ENCODER_A_PIN 32  // LENC1
#define SOL_ENCODER_B_PIN 35  // LENC2
#define SAG_ENCODER_A_PIN 34  // RENC1
#define SAG_ENCODER_B_PIN 39  // RENC2 / ESP32 VN

ESP32Encoder sol_encoder;
ESP32Encoder sag_encoder;

volatile int64_t sol_encoder_sayaci = 0;
volatile int64_t sag_encoder_sayaci = 0;

portMUX_TYPE encoder_kilidi = portMUX_INITIALIZER_UNLOCKED;

// Acilista uygulanacak servo konumlari (darbe suresi, mikrosaniye).
int servo1 = 1507; // Şerit servo 1
int servo2 = 1967; // Şerit servo 2
int servo3 = 1527; // Tabela servo 3
int servo4 = 1977; // Tabela servo 4
int servo5 = 1500; // Engel servo 5
int servo6 = 1546; // Engel servo 6

// ─────────────────────────────────────────────────────────────

void encoder_baslat() {
  // Harici 10K pull-up'lar bulunduğu için dahili direnç kullanılmaz.
  ESP32Encoder::useInternalWeakPullResistors = puType::none;
  ESP32Encoder::isrServiceCpuCore = ENKODER_CEKIRDEGI;

  // PCNT çevre birimi darbeleri donanımda sayar; GPIO ISR servisi kullanılmaz.
  sol_encoder.attachFullQuad(SOL_ENCODER_A_PIN, SOL_ENCODER_B_PIN);
  sag_encoder.attachFullQuad(SAG_ENCODER_A_PIN, SAG_ENCODER_B_PIN);
  sol_encoder.setCount(0);
  sag_encoder.setCount(0);
}

void encoder_sayaclarini_oku(int64_t &sol, int64_t &sag) {
  portENTER_CRITICAL(&encoder_kilidi);
  sol = sol_encoder_sayaci;
  sag = sag_encoder_sayaci;
  portEXIT_CRITICAL(&encoder_kilidi);
}

void servo_yaz(uint8_t index, int darbe_us) {
  if (index >= (sizeof(servo_motorlari) / sizeof(servo_motorlari[0]))) {
    return;
  }

  if (servo_kilidi != nullptr) {
    xSemaphoreTake(servo_kilidi, portMAX_DELAY);
  }
  servo_motorlari[index]->writeMicroseconds(darbe_us);
  if (servo_kilidi != nullptr) {
    xSemaphoreGive(servo_kilidi);
  }
}

// Komutu işler, gönderilecek yanıtı döner. MQTT tarafından kullanılır.
String komutu_calistir(const String &komut) {
  if (komut == "ENC") {
    int64_t sol_sayac;
    int64_t sag_sayac;
    encoder_sayaclarini_oku(sol_sayac, sag_sayac);

    char tampon[48];
    snprintf(tampon, sizeof(tampon), "ENC,%lld,%lld\n",
             static_cast<long long>(sol_sayac), static_cast<long long>(sag_sayac));
    return String(tampon);
  }

  // Komut: S<servo_no>,<darbe_us>  Örnek: S3,1500
  if (komut.startsWith("S")) {
    int virgul = komut.indexOf(',');
    if (virgul < 2) {
      return "HATA,bilinmeyen komut\n";
    }

    int servo_no = komut.substring(1, virgul).toInt();
    int darbe_us = komut.substring(virgul + 1).toInt();

    if (servo_no < 1 || servo_no > 6 || darbe_us < 500 || darbe_us > 2500) {
      return "HATA,servo komutu S1-S6 ve 500-2500 us olmali\n";
    }

    servo_yaz(servo_no - 1, darbe_us);

    Serial.print("[SERVO] S");
    Serial.print(servo_no);
    Serial.print(" = ");
    Serial.print(darbe_us);
    Serial.println(" us");
    return "bitti\n";
  }

  return "HATA,bilinmeyen komut\n";
}

void servo_baslat() {
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  motor1.setPeriodHertz(50);
  motor2.setPeriodHertz(50);
  motor3.setPeriodHertz(50);
  motor4.setPeriodHertz(50);
  motor5.setPeriodHertz(50);
  motor6.setPeriodHertz(50);

  motor1.attach(SERVO1_PIN, 500, 2500);
  motor2.attach(SERVO2_PIN, 500, 2500);
  motor3.attach(SERVO3_PIN, 500, 2500);
  motor4.attach(SERVO4_PIN, 500, 2500);
  motor5.attach(SERVO5_PIN, 500, 2500);
  motor6.attach(SERVO6_PIN, 500, 2500);

  // Yeni başlangıç değerleri yükleniyor
  servo_yaz(0, servo1);
  servo_yaz(1, servo2);
  servo_yaz(2, servo3);
  servo_yaz(3, servo4);
  servo_yaz(4, servo5);
  servo_yaz(5, servo6);
}

void ekrana_yaz(String satir1, String satir2) {
  if (!ekran_hazir) {
    return;
  }

  ekran.clearDisplay();
  ekran.setTextSize(1);
  ekran.setTextColor(SSD1306_WHITE);
  ekran.setCursor(0, 0);
  ekran.println(satir1);
  ekran.setCursor(0, 16);
  ekran.println(satir2);
  ekran.display();
}

uint8_t oled_adresini_bul() {
  uint8_t oled_adresi = 0;

  Serial.println("[I2C] Cihazlar taraniyor...");
  for (uint8_t adres = 1; adres < 127; adres++) {
    Wire.beginTransmission(adres);
    uint8_t hata = Wire.endTransmission();

    if (hata == 0) {
      Serial.printf("[I2C] Cihaz bulundu: 0x%02X\n", adres);
      if (adres == 0x3C || adres == 0x3D) {
        oled_adresi = adres;
      }
    }
  }

  return oled_adresi;
}

void oled_baslat() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  delay(200);

  uint8_t oled_adresi = oled_adresini_bul();
  if (oled_adresi == 0) {
    Serial.println("[HATA] OLED 0x3C veya 0x3D adresinde bulunamadi!");
    Serial.printf("[HATA] SDA=GPIO%d, SCL=GPIO%d ve beslemeyi kontrol et.\n",
                  I2C_SDA, I2C_SCL);
    return;
  }

  if (!ekran.begin(SSD1306_SWITCHCAPVCC, oled_adresi)) {
    Serial.println("[HATA] OLED bellek/SSD1306 baslatma hatasi!");
    return;
  }

  ekran_hazir = true;
  Serial.printf("[OLED] Hazir, adres: 0x%02X\n", oled_adresi);

  // Açılışta ekranın çalıştığını kolayca görmek için kısa test görüntüsü.
  ekran.clearDisplay();
  ekran.drawRect(0, 0, EKRAN_GENISLIK, EKRAN_YUKSEKLIK, SSD1306_WHITE);
  ekran.setTextSize(1);
  ekran.setTextColor(SSD1306_WHITE);
  ekran.setCursor(18, 12);
  ekran.print("OLED TEST OK");
  ekran.display();
  delay(1200);

  ekrana_yaz("Sistem Basliyor...", "Gorevler Basliyor");
}

String ethernet_ip() {
  return ETH.localIP().toString();
}

void ethernet_olayi(arduino_event_id_t olay, arduino_event_info_t bilgi) {
  (void)bilgi;

  switch (olay) {
    case ARDUINO_EVENT_ETH_START:
      ETH.setHostname("robotaksi-servo");
      Serial.println("[ETH] W5500 baslatildi");
      break;

    case ARDUINO_EVENT_ETH_CONNECTED:
      Serial.println("[ETH] Kablo baglandi");
      break;

    case ARDUINO_EVENT_ETH_GOT_IP:
      ethernet_bagli = true;
      Serial.print("[ETH] IP: ");
      Serial.println(ETH.localIP());
      break;

    case ARDUINO_EVENT_ETH_LOST_IP:
    case ARDUINO_EVENT_ETH_DISCONNECTED:
    case ARDUINO_EVENT_ETH_STOP:
      ethernet_bagli = false;
      Serial.println("[ETH] Baglanti kesildi");
      break;

    default:
      break;
  }
}

void ethernet_baslat() {
  Network.onEvent(ethernet_olayi);
  SPI.begin(W5500_SCK_PIN, W5500_MISO_PIN, W5500_MOSI_PIN, W5500_CS_PIN);

  if (!ETH.begin(ETH_PHY_W5500, 1, W5500_CS_PIN, W5500_INT_PIN,
                 W5500_RST_PIN, SPI)) {
    Serial.println("[HATA] W5500 baslatilamadi!");
    ekrana_yaz("W5500 HATASI", "Pinleri kontrol et");
    return;
  }

  if (!ETH.config(KART_IP, AG_GECIDI, ALT_AG_MASKESI)) {
    Serial.println("[HATA] Ethernet sabit IP ayarlanamadi!");
    ekrana_yaz("ETH IP HATASI", "Ayarlari kontrol et");
  }
}

// MQTT'den gelen mesajlari isler. /oGaca/surus -> ESP-NOW ile ana karta
// iletilir; /oGaca/komut -> bu kartin kendi servolarini calistirir.
void mqtt_mesaj_geldi(char *topic, byte *payload, unsigned int uzunluk) {
  String icerik;
  icerik.reserve(uzunluk);
  for (unsigned int i = 0; i < uzunluk; i++) {
    icerik += (char)payload[i];
  }
  icerik.trim();

  if (strcmp(topic, MQTT_SURUS_KOMUT_TOPIC) == 0) {
    esp_now_surus_komutu_gonder(icerik);
    return;
  }

  if (strcmp(topic, MQTT_DIFERANSIYEL_KOMUT_TOPIC) == 0) {
    if (icerik == "1") {
      esp_now_surus_komutu_gonder("DF1");
    } else if (icerik == "0") {
      esp_now_surus_komutu_gonder("DF0");
    } else {
      mqtt.publish(MQTT_YANIT_TOPIC, "HATA,diferansiyel komutu 1 veya 0 olmali");
    }
    return;
  }

  if (strcmp(topic, MQTT_SINYAL_KOMUT_TOPIC) == 0) {
    if (icerik == "sol") {
      esp_now_surus_komutu_gonder("SG1");
    } else if (icerik == "sag") {
      esp_now_surus_komutu_gonder("SG2");
    } else if (icerik == "kapali") {
      esp_now_surus_komutu_gonder("SG0");
    } else {
      mqtt.publish(MQTT_YANIT_TOPIC, "HATA,sinyal komutu sol sag veya kapali olmali");
    }
    return;
  }

  if (strcmp(topic, MQTT_FARLAR_KOMUT_TOPIC) == 0) {
    if (icerik == "1") {
      esp_now_surus_komutu_gonder("FR1");
    } else if (icerik == "0") {
      esp_now_surus_komutu_gonder("FR0");
    } else {
      mqtt.publish(MQTT_YANIT_TOPIC, "HATA,far komutu 1 veya 0 olmali");
    }
    return;
  }

  String yanit = komutu_calistir(icerik);
  yanit.trim();
  mqtt.publish(MQTT_YANIT_TOPIC, yanit.c_str());
}

// Baglanti kopmuşsa 5 saniyede bir yeniden dener; her dongude denemez ki
// haberlesme gorevini bloklamasin.
void mqtt_baglan() {
  static unsigned long son_deneme = 0;

  if (mqtt.connected()) {
    return;
  }
  if (millis() - son_deneme < 5000) {
    return;
  }
  son_deneme = millis();

  Serial.println("[MQTT] Broker'a baglaniliyor...");
  if (mqtt.connect(MQTT_ISTEMCI_ID)) {
    mqtt.subscribe(MQTT_KOMUT_TOPIC);
    mqtt.subscribe(MQTT_SURUS_KOMUT_TOPIC);
    mqtt.subscribe(MQTT_DIFERANSIYEL_KOMUT_TOPIC);
    mqtt.subscribe(MQTT_SINYAL_KOMUT_TOPIC);
    mqtt.subscribe(MQTT_FARLAR_KOMUT_TOPIC);
    Serial.println("[MQTT] Baglandi, komut topic'lerine abone olundu");
  } else {
    Serial.printf("[MQTT] Baglanti hatasi, rc=%d\n", mqtt.state());
  }
}

void mqtt_encoder_yayinla() {
  int64_t sol_sayac;
  int64_t sag_sayac;
  encoder_sayaclarini_oku(sol_sayac, sag_sayac);

  char tampon[24];
  snprintf(tampon, sizeof(tampon), "%lld", static_cast<long long>(sol_sayac));
  mqtt.publish(MQTT_SOL_ENCODER_TOPIC, tampon);
  snprintf(tampon, sizeof(tampon), "%lld", static_cast<long long>(sag_sayac));
  mqtt.publish(MQTT_SAG_ENCODER_TOPIC, tampon);
}

void mqtt_geri_bildirimi_yayinla(const EspNowMsg &mesaj) {
  char paket[sizeof(mesaj.msgData) + 1];
  memcpy(paket, mesaj.msgData, mesaj.msgLen);
  paket[mesaj.msgLen] = '\0';
  if (strncmp(paket, "FB,", 3) != 0) {
    return;
  }

  long long alanlar[7];
  char *alanBaslangici = paket + 3;
  for (int i = 0; i < 7; ++i) {
    char *alanSonu = nullptr;
    alanlar[i] = strtoll(alanBaslangici, &alanSonu, 10);
    if (alanBaslangici == alanSonu ||
        (i < 6 && *alanSonu != ',') ||
        (i == 6 && *alanSonu != '\0')) {
      Serial.println("[ESPNOW] Gecersiz geri bildirim paketi atlandi.");
      return;
    }
    if (i < 6) {
      alanBaslangici = alanSonu + 1;
    }
  }

  char sayi[24];
  mqtt.publish(MQTT_GB_MOD_TOPIC, alanlar[0] ? "otonom" : "manuel");
  snprintf(sayi, sizeof(sayi), "%lld", alanlar[1]);
  mqtt.publish(MQTT_GB_HIZ_SOL_TOPIC, sayi);
  snprintf(sayi, sizeof(sayi), "%lld", alanlar[2]);
  mqtt.publish(MQTT_GB_HIZ_SAG_TOPIC, sayi);
  snprintf(sayi, sizeof(sayi), "%lld", alanlar[3]);
  mqtt.publish(MQTT_GB_SON_KOMUT_TOPIC, sayi);
  mqtt.publish(MQTT_GB_DIFERANSIYEL_TOPIC, alanlar[4] ? "acik" : "kapali");
  const char *sinyal_metni = alanlar[5] == 1 ? "sol" : (alanlar[5] == 2 ? "sag" : "kapali");
  mqtt.publish(MQTT_GB_SINYAL_TOPIC, sinyal_metni);
  mqtt.publish(MQTT_GB_FARLAR_TOPIC, alanlar[6] ? "acik" : "kapali");
}

void haberlesme_gorevi(void *parametre) {
  (void)parametre;
  Serial.printf("[GOREV] Ethernet/MQTT Core %d uzerinde\n", xPortGetCoreID());
  ethernet_baslat();

  mqtt.setServer(MQTT_BROKER_IP, MQTT_PORT);
  mqtt.setCallback(mqtt_mesaj_geldi);

  unsigned long son_yayin = 0;
  bool onceki_baglanti = false;

  for (;;) {
    if (ethernet_bagli) {
      if (!onceki_baglanti) {
        ekrana_yaz("Ethernet Baglandi", "IP: " + ethernet_ip());
      }

      mqtt_baglan();
      mqtt.loop();

      // --- YENİ EKLENEN KUYRUK OKUMA VE MQTT YAYINLAMA KISMI ---
      EspNowMsg gelen_mesaj;
      // Kuyrukta bekleyen mesaj varsa al (bekleme süresi 0, bloklamaz)
      if (esp_now_queue != nullptr &&
          xQueueReceive(esp_now_queue, &gelen_mesaj, 0) == pdPASS) {
        mqtt_geri_bildirimi_yayinla(gelen_mesaj);
      }
      // ---------------------------------------------------------

      if (millis() - son_yayin >= MQTT_YAYIN_PERIYODU_MS) {
        son_yayin = millis();
        mqtt_encoder_yayinla();
      }

      static unsigned long son_red_yayini = 0;
      if (esp_now_hazir && millis() - son_red_yayini >= 1000) {
        son_red_yayini = millis();
        char sayi[12];
        snprintf(sayi, sizeof(sayi), "%lu",
                 static_cast<unsigned long>(esp_now_baglanti.alici.reddedilen));
        mqtt.publish(MQTT_ESPNOW_RED_TOPIC, sayi);
      }
    }
    onceki_baglanti = ethernet_bagli;

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

void encoder_gorevi(void *parametre) {
  (void)parametre;
  Serial.printf("[GOREV] Enkoderler Core %d uzerinde\n", xPortGetCoreID());

  // PCNT kurulumu ve sayaçların yazılıma aktarılması Core 1'de yapılır.
  encoder_baslat();

  for (;;) {
    int64_t yeni_sol = sol_encoder.getCount();
    int64_t yeni_sag = sag_encoder.getCount();

    portENTER_CRITICAL(&encoder_kilidi);
    sol_encoder_sayaci = yeni_sol;
    sag_encoder_sayaci = yeni_sag;
    portEXIT_CRITICAL(&encoder_kilidi);

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ─────────────────────────────────────────────────────────────

void setup() {
  Serial.begin(115200);

  servo_kilidi = xSemaphoreCreateMutex();
  if (servo_kilidi == nullptr) {
    Serial.println("[HATA] Servo kilidi olusturulamadi; servo komutlari kilitsiz calisacak.");
  }

  // Callback kaydedilmeden önce kuyruk hazır olmalı.
  esp_now_queue = xQueueCreate(10, sizeof(EspNowMsg));
  if (esp_now_queue == nullptr) {
    Serial.println("[HATA] ESP-NOW geri bildirim kuyrugu olusturulamadi!");
  }

  pinMode(DAHILI_LED_PIN, OUTPUT);
  digitalWrite(DAHILI_LED_PIN, LOW);

  oled_baslat();
  servo_baslat();
  esp_now_baslat();

  BaseType_t haberlesme_sonucu = xTaskCreatePinnedToCore(
      haberlesme_gorevi, "HaberlesmeGorevi", 8192, nullptr, 2, nullptr,
      HABERLESME_CEKIRDEGI);
  if (haberlesme_sonucu != pdPASS) {
    Serial.println("[HATA] FreeRTOS gorevleri olusturulamadi!");
    ekrana_yaz("GOREV HATASI", "ESP32 yeniden baslat");
  }

  #ifdef ENCODER_AKTIF
  BaseType_t encoder_sonucu = xTaskCreatePinnedToCore(
      encoder_gorevi, "EnkoderGorevi", 4096, nullptr, 3, nullptr,
      ENKODER_CEKIRDEGI);
  if (encoder_sonucu != pdPASS) {
    Serial.println("[HATA] FreeRTOS gorevleri olusturulamadi!");
    ekrana_yaz("GOREV HATASI", "ESP32 yeniden baslat");
  }
  #endif
}

void loop() {
  // Kartın yazılımının çalıştığını gösteren gömülü LED kalp atışı.
  static bool led_acik = false;
  led_acik = !led_acik;
  digitalWrite(DAHILI_LED_PIN, led_acik);
  vTaskDelay(pdMS_TO_TICKS(500));
}
