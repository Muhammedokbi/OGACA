// Robotaksi 2025 - ESP32-S3 uyumlu tam kod
// el kumandası çalışıyor.
// wifi ile adc2 çakıştığından el kumandası kullanıldığında wifi kapatılıyor (ESP-NOW manuel modda calismaz).
// elektronik diferansiyel tamam.
// nextion LCD eklentisi
// suruş komutları artik WiFi/TCP degil, ESP-NOW ile servo karttan geliyor.

#include <WiFi.h>
#include <EEPROM.h>
#include <esp_now.h>
#include "EasyNextionLibrary.h"

EasyNex nextion(Serial2);

#define RXD2 16
#define TXD2 17
#define RXD1 3
#define TXD1 1

#define ums_start 35
#define ums_stop 34

#define on_direksiyon_kumanda_pin 4
#define arka_direksiyon_kumanda_pin 12
#define hiz_kumanda_pin 15
#define otonom_manuel_buton_pin 22
#define reset_led_pin 21
#define Led 2

#define direksiyon_konum_pot_on 39
#define direksiyon_konum_pot_arka 36

#define direksiyon_on_sag_pwm 32
#define direksiyon_on_sol_pwm 33
#define direksiyon_arka_sag_pwm 27
#define direksiyon_arka_sol_pwm 14

#define ileri_geri_role 13

#define fren_lamba 5
#define sol_sinyal 18
#define sag_sinyal 19
#define oto_manual_led 23

#define DAC1 25   // ESP32-S3'te PWM olarak kullanılıyor
#define DAC2 26

#define WINDOW_SIZE_D 1000
#define WINDOW_SIZE_AD 1000

int INDEX_D = 0;
int SUM_D = 0;
int READINGS_D[WINDOW_SIZE_D];
int AVERAGED_D = 0;

int INDEX_AD = 0;
int SUM_AD = 0;
int READINGS_AD[WINDOW_SIZE_AD];
int AVERAGED_AD = 0;

int OD_pot_ham = 0;
int OD_konum_deger = 0;
int OD_pot_min = 1584;
int OD_pot_max = 2406;
int OD_pot_tolerans = 5;

int AD_pot_ham = 0;
int AD_konum_deger = 0;
int AD_pot_min = 1549;
int AD_pot_max = 2635;
int AD_pot_tolerans = 5;

int Kumanda_pot_OD = 0;
int Kumanda_deger_OD = 0;
int Kumanda_pot_OD_min = 1;
int Kumanda_pot_OD_max = 4095;
int Kumanda_pot_OD_tolerans = 5;

int Kumanda_pot_HZ = 0;
int Kumanda_deger_HZ = 0;
int Kumanda_pot_HZ_min = 1;
int Kumanda_pot_HZ_max = 4095;
int Kumanda_pot_HZ_tolerans = 5;

int Kumanda_pot_AD = 0;
int Kumanda_deger_AD = 0;
int Kumanda_pot_AD_min = 1;
int Kumanda_pot_AD_max = 4095;
int Kumanda_pot_AD_tolerans = 5;

int hiz_direksiyon_sag_OD = 0;
int hiz_direksiyon_sol_OD = 0;
int hiz_direksiyon_sag_AD = 0;
int hiz_direksiyon_sol_AD = 0;

int hiz_sol = 0;
int hiz_sag = 0;

int hiz_sol_ileri = 0;
int hiz_sol_geri = 0;
int hiz_sag_ileri = 0;
int hiz_sag_geri = 0;

int Sinyal_fren = 1;
int Sinyal_sol = 0;
int Sinyal_sag = 0;
int motor_ilerix = 0;
int motor_gerix = 0;
int motor_ileri = 0;
int motor_geri = 0;

int Min_direksiyon_orta_oto_OD = 90;
int Max_direksiyon_orta_oto_OD = 110;
int Min_direksiyon_orta_oto_AD = 90;
int Max_direksiyon_orta_oto_AD = 110;

int komut = 10000;
int komut_ileri_geri_oto = 500;
bool ums_state = false;
bool otonomMod = false;
int arka_direksiyon_komut, on_direksiyon_komut, hiz_komut = 0;
bool firstCycle = true;

const int min_hiz_kumanda_val = 2800;
const int max_hiz_kumanda_val = 2200;

bool last_otonom_manuel_buton_state, otonom_manuel_buton_state;

int ledState;
unsigned long previousMillis = 0;

const float tekerCapi = 34.0;
const float tekerArasi = 122.0;
const float arabaUzunlugu = 170.0;

int direksiyon = 0;
float direksiyonAcisi;
float radyanAci;
float donusYaricapi;
float icYaricap;
float disYaricap;
float icTekerHizi, disTekerHizi;
int solMotorHizi, sagMotorHizi;
int hiz = 0;

// Nextion değişkenleri
int NOD_pot_ham = 0;
int NOD_konum_deger = 0;
int NOD_pot_min = OD_pot_min;
int NOD_pot_max = OD_pot_max;
int NOD_pot_tolerans = 5;

int NAD_pot_ham = 0;
int NAD_konum_deger = 0;
int NAD_pot_min = AD_pot_min;
int NAD_pot_max = AD_pot_max;
int NAD_pot_tolerans = 5;

int NKumanda_pot_OD = 0;
int NKumanda_deger_OD = 0;
int NKumanda_pot_OD_min = Kumanda_pot_OD_min;
int NKumanda_pot_OD_max = Kumanda_pot_OD_max;
int NKumanda_pot_OD_tolerans = 5;

int NKumanda_pot_HZ = 0;
int NKumanda_deger_HZ = 0;
int NKumanda_pot_HZ_min = Kumanda_pot_HZ_min;
int NKumanda_pot_HZ_max = Kumanda_pot_HZ_max;
int NKumanda_pot_HZ_tolerans = 5;

int NKumanda_pot_AD = 0;
int NKumanda_deger_AD = 0;
int NKumanda_pot_AD_min = Kumanda_pot_AD_min;
int NKumanda_pot_AD_max = Kumanda_pot_AD_max;
int NKumanda_pot_AD_tolerans = 5;

int NPwm_sol = 0;
int NPwm_sag = 0;
int NRpm_sol = 0;
int NRpm_sag = 0;
int Nhiz_sol = 0;
int Nhiz_sag = 0;

String oto_man_durum;
int oto_man_bco;
int Diferansiyel = 1;
String EkranVeri = "0,0,0,0,0,0,0";
int engel_izin = 2000;

// ESP-NOW: paketler imzali (ogaca_espnow.h). Eskiden FF:FF:FF:FF:FF:FF'ten gelen
// HER "SN...." metni kabul ediliyordu; ayni kanaldaki baska ESP'ler araci surdu.
// Gateway MAC'ini elle sabitlemek istersen gateway'in seri ekraninda yazan
// adresi buraya yaz; hepsi 0 kalirsa ilk dogrulanmis komuttan ogrenilir.
#include "ogaca_espnow.h"
const uint8_t GATEWAY_MAC[6] = {0, 0, 0, 0, 0, 0};
OgacaBaglanti esp_now_baglanti;
bool esp_now_baglanti_kuruldu = false;

int esp_now_komut = 500;
unsigned long esp_now_son_alinma_ms = 0;
unsigned long son_komut_alinma_ms = 0;
#define ESP_NOW_KOMUT_ZAMAN_ASIMI_MS 1000

int manuel_sinyal_override = 0;

#define FAR_PIN -1
bool far_acik = false;
bool esp_now_hazir = false;

void far_ayarla(bool acik) {
  far_acik = acik;
#if FAR_PIN >= 0
  digitalWrite(FAR_PIN, acik ? HIGH : LOW);
#endif
}

void esp_now_veri_geldi(const esp_now_recv_info_t *bilgi, const uint8_t *veri, int uzunluk) {
  char yuk[OGACA_YUK_MAX + 1];
  // Imzasiz / yabanci MAC / tekrar oynatilan paket: yok say, komut tazelenmez.
  if (ogaca_baglanti_al(&esp_now_baglanti, bilgi, veri, uzunluk, yuk) != OGACA_KABUL) return;
  String gelen(yuk);
  gelen.trim();

  if (gelen.length() == 6 && gelen.startsWith("SN") &&
      isDigit(gelen[2]) && isDigit(gelen[3]) && isDigit(gelen[4]) && isDigit(gelen[5])) {
    // Tam olarak SN + 4 rakam. Eskiden "SNxx" gibi bozuk metin toInt() ile 0
    // olup tam sol direksiyon komutu oluyordu.
    esp_now_komut = gelen.substring(2, 6).toInt();
    esp_now_son_alinma_ms = millis();
    son_komut_alinma_ms = esp_now_son_alinma_ms;
  } else if (gelen == "DF1") {
    Diferansiyel = 1;
  } else if (gelen == "DF0") {
    Diferansiyel = 0;
  } else if (gelen == "SG0") {
    manuel_sinyal_override = 0;
  } else if (gelen == "SG1") {
    manuel_sinyal_override = 1;
  } else if (gelen == "SG2") {
    manuel_sinyal_override = 2;
  } else if (gelen == "FR1") {
    far_ayarla(true);
  } else if (gelen == "FR0") {
    far_ayarla(false);
  }
}

void esp_now_baslat() {
#if FAR_PIN >= 0
  pinMode(FAR_PIN, OUTPUT);
#endif

  WiFi.mode(WIFI_STA);

  uint8_t mac[6] = {0};
  int denenen = 0;
  do {
    WiFi.macAddress(mac);
    if (mac[0] || mac[1] || mac[2] || mac[3] || mac[4] || mac[5]) break;
    delay(50);
    denenen++;
  } while (denenen < 20);

  if (mac[0] == 0 && mac[1] == 0 && mac[2] == 0 && mac[3] == 0 && mac[4] == 0 && mac[5] == 0) {
    Serial.println("ESP-NOW HATA: MAC adresi sifir!");
  }

  esp_now_deinit();

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW baslatilamadi!");
    esp_now_hazir = false;
    return;
  }
  // Durum (oturum, sayac, ogrenilen gateway MAC'i) yalniz ilk seferde sifirlanir;
  // manuel->otonom gecisindeki yeniden baslatmada korunur.
  if (!ogaca_baglanti_baslat(&esp_now_baglanti, OGACA_TIP_GERI_BILDIRIM, OGACA_TIP_KOMUT,
                             GATEWAY_MAC, !esp_now_baglanti_kuruldu)) {
    Serial.println("ESP-NOW yayin peer'i eklenemedi!");
  }
  esp_now_baglanti_kuruldu = true;
  esp_now_register_recv_cb(esp_now_veri_geldi);

  esp_now_hazir = true;
  Serial.print("Bu kartin MAC adresi: ");
  Serial.println(WiFi.macAddress());
}

bool esp_now_komut_taze() {
  return (millis() - esp_now_son_alinma_ms) < ESP_NOW_KOMUT_ZAMAN_ASIMI_MS;
}

unsigned long son_geri_bildirim_ms = 0;
#define GERI_BILDIRIM_PERIYODU_MS 200

void esp_now_geri_bildirim_gonder() {
  if (millis() - son_geri_bildirim_ms < GERI_BILDIRIM_PERIYODU_MS) return;
  son_geri_bildirim_ms = millis();

  char paket[80];
  snprintf(paket, sizeof(paket), "FB,%d,%d,%d,%lu,%d,%d,%d",
           otonomMod ? 1 : 0,
           hiz_sol, hiz_sag,
           son_komut_alinma_ms,
           Diferansiyel,
           Sinyal_sag ? 2 : (Sinyal_sol ? 1 : 0),
           far_acik ? 1 : 0);

  if (!esp_now_hazir) return;   // manuelde WiFi kapali
  ogaca_baglanti_gonder(&esp_now_baglanti, paket, strlen(paket));
}

unsigned long son_led_kalp_ms = 0;
bool led_kalp_durumu = false;

void led_kalp_atisi() {
  if (millis() - son_led_kalp_ms < 500) return;
  son_led_kalp_ms = millis();
  led_kalp_durumu = !led_kalp_durumu;
  digitalWrite(Led, led_kalp_durumu);
}

//--------------------------------------------------------------------------------------------------------
void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(1);

  Serial2.begin(512000, SERIAL_8N1, RXD2, TXD2);
  nextion.begin(512000);
  Serial2.setTimeout(1);

  pinMode(ileri_geri_role, OUTPUT);
  pinMode(direksiyon_on_sol_pwm, OUTPUT);
  pinMode(direksiyon_on_sag_pwm, OUTPUT);
  pinMode(direksiyon_arka_sag_pwm, OUTPUT);
  pinMode(direksiyon_arka_sol_pwm, OUTPUT);
  pinMode(fren_lamba, OUTPUT);
  pinMode(sol_sinyal, OUTPUT);
  pinMode(sag_sinyal, OUTPUT);
  pinMode(oto_manual_led, OUTPUT);
  pinMode(reset_led_pin, OUTPUT);
  pinMode(ums_start, INPUT);
  pinMode(ums_stop, INPUT);
  pinMode(on_direksiyon_kumanda_pin, INPUT);
  pinMode(arka_direksiyon_kumanda_pin, INPUT);
  pinMode(hiz_kumanda_pin, INPUT);
  pinMode(otonom_manuel_buton_pin, INPUT_PULLDOWN);
  pinMode(Led, OUTPUT);
  pinMode(DAC1, OUTPUT);
  pinMode(DAC2, OUTPUT);
  pinMode(RXD1, INPUT);

  // ESP32-S3 PWM ayarı
  ledcAttach(DAC1, 5000, 8);
  ledcAttach(DAC2, 5000, 8);

  hiz_sag_ileri = 0;
  hiz_sol_ileri = 0;
  analogWrite(DAC1, 0);
  analogWrite(DAC2, 0);
  digitalWrite(reset_led_pin, LOW);

  Serial2.print("rest");
  Serial2.write(0xFF);
  Serial2.write(0xFF);
  Serial2.write(0xFF);

  esp_now_baslat();
}

//--------------------------------------------------------------------------------------------------------
void loop()
{
  otonom_manuel_gecis();

  while (ums_state)
  {
    digitalWrite(oto_manual_led, otonomMod);

    if (!otonomMod) {
      WiFi.mode(WIFI_OFF);
      esp_now_hazir = false;
      digitalWrite(Led, LOW);
      manual();
    }

    if (otonomMod) {
      otonom();
    }
  }

  Serial.println("car off, blink");
  blink_oto_manual_led();
  car_off();
  ekran_oku();
  esp_now_geri_bildirim_gonder();
  led_kalp_atisi();
}

//--------------------------------------------------------------------------------------------------------
void nextionYaz()
{
  nextion.writeNum("n0.val",  NOD_konum_deger);
  nextion.writeNum("n1.val",  NAD_konum_deger);
  nextion.writeNum("n2.val",  NKumanda_deger_OD);
  nextion.writeNum("n3.val",  NKumanda_deger_HZ);
  nextion.writeNum("n4.val",  NKumanda_deger_AD);

  nextion.writeNum("n5.val",  NOD_pot_ham);
  nextion.writeNum("n6.val",  NAD_pot_ham);
  nextion.writeNum("n7.val",  NKumanda_pot_OD);
  nextion.writeNum("n8.val",  NKumanda_pot_HZ);
  nextion.writeNum("n9.val",  NKumanda_pot_AD);

  nextion.writeNum("n10.val", NOD_pot_min);
  nextion.writeNum("n11.val", NAD_pot_min);
  nextion.writeNum("n12.val", NKumanda_pot_OD_min);
  nextion.writeNum("n13.val", NKumanda_pot_HZ_min);
  nextion.writeNum("n14.val", NKumanda_pot_AD_min);

  nextion.writeNum("n15.val", NOD_pot_max);
  nextion.writeNum("n16.val", NAD_pot_max);
  nextion.writeNum("n17.val", NKumanda_pot_OD_max);
  nextion.writeNum("n18.val", NKumanda_pot_HZ_max);
  nextion.writeNum("n19.val", NKumanda_pot_AD_max);

  nextion.writeNum("n29.val", NPwm_sol);
  nextion.writeNum("n31.val", NPwm_sag);

  nextion.writeStr("t18.txt", oto_man_durum);
  nextion.writeNum("t18.bco", oto_man_bco);
  nextion.writeNum("t23.bco", oto_man_bco);

  // Araç hızı
  nextion.writeStr("araçHiz.txt", String((hiz_sol + hiz_sag) / 2));
}

//--------------------------------------------------------------------------------------------------------
void diferansiyel_hesapla()
{
  direksiyon = OD_konum_deger;
  float direksiyonAcisi = map(direksiyon, 0, 200, -40, 40);

  if (abs(direksiyonAcisi) < 1.0) {
    hiz_sol = hiz;
    hiz_sag = hiz;
  } else {
    float absAci = abs(direksiyonAcisi);
    float radyanAci = absAci * M_PI / 180.0;

    float donusYaricapi = arabaUzunlugu / tan(radyanAci);
    float icYaricap = donusYaricapi - (tekerArasi / 2.0);
    float disYaricap = donusYaricapi + (tekerArasi / 2.0);

    if (icYaricap < 1.0) icYaricap = 1.0;

    float icOran = icYaricap / donusYaricapi;
    float disOran = disYaricap / donusYaricapi;

    if (direksiyonAcisi > 0) {          // Sağa dönüş → sağ teker içte
      hiz_sag = hiz * icOran;
      hiz_sol = hiz * disOran;
    } else {                            // Sola dönüş → sol teker içte
      hiz_sol = hiz * icOran;
      hiz_sag = hiz * disOran;
    }
  }

  hiz_sol = constrain(hiz_sol, 0, 255);
  hiz_sag = constrain(hiz_sag, 0, 255);

  NPwm_sol = hiz_sol;
  NPwm_sag = hiz_sag;
}

//-----------------------------------------------------------------
void manual()
{
  nextion.writeStr("t29.txt", "----------");
  nextion.writeStr("t34.txt", "----------");
  nextion.writeStr("t35.txt", "----------");

  while (!otonomMod)
  {
    otonom_manuel_gecis();
    ilk_start_kontrol();

    on_direksiyon_komut = map(analogRead(on_direksiyon_kumanda_pin), 0, 4095, 0, 200);
    arka_direksiyon_komut = map(analogRead(arka_direksiyon_kumanda_pin), 0, 4095, 201, 401);

    int rawHiz = analogRead(hiz_kumanda_pin);
    if (rawHiz >= min_hiz_kumanda_val) {
      hiz_komut = map(rawHiz, min_hiz_kumanda_val, 4095, 850, 950);
    } else if (rawHiz <= max_hiz_kumanda_val) {
      hiz_komut = map(rawHiz, max_hiz_kumanda_val, 0, 550, 700);
    } else {
      hiz_komut = 500;
    }

    if (on_direksiyon_komut >= 0 && on_direksiyon_komut <= 200) {
      Min_direksiyon_orta_oto_OD = on_direksiyon_komut - OD_pot_tolerans;
      Max_direksiyon_orta_oto_OD = on_direksiyon_komut + OD_pot_tolerans;
    }

    if (arka_direksiyon_komut >= 201 && arka_direksiyon_komut <= 401) {
      Min_direksiyon_orta_oto_AD = (arka_direksiyon_komut - 201) - AD_pot_tolerans;
      Max_direksiyon_orta_oto_AD = (arka_direksiyon_komut - 201) + AD_pot_tolerans;
    }

    if (hiz_komut >= 500 && hiz_komut <= 950) {
      komut_ileri_geri_oto = hiz_komut - 500;
    }

    NKumanda_pot_OD = analogRead(on_direksiyon_kumanda_pin);
    NKumanda_pot_HZ = analogRead(hiz_kumanda_pin);
    NKumanda_pot_AD = analogRead(arka_direksiyon_kumanda_pin);
    NKumanda_deger_OD = on_direksiyon_komut;
    NKumanda_deger_HZ = hiz_komut;
    NKumanda_deger_AD = arka_direksiyon_komut;
    oto_man_durum = "MANUAL";
    oto_man_bco = 63488;

    Direksiyon_oku();
    Direksiyon_ortala_oto_OD();
    Direksiyon_ortala_oto_AD();
    calculate_oto();
    if (Diferansiyel == 1) diferansiyel_hesapla();
    if (manuel_sinyal_override == 1) { Sinyal_sol = 1; Sinyal_sag = 0; }
    else if (manuel_sinyal_override == 2) { Sinyal_sol = 0; Sinyal_sag = 1; }
    nextionYaz();
    action_oto();
    esp_now_geri_bildirim_gonder();
    led_kalp_atisi();
  }
  car_off();
  firstCycle = true;
}

//----------------------------------------------------------------------------------------------------------------
void otonom()
{
  otonom_manuel_gecis();

  if (!esp_now_hazir) {
    esp_now_baslat();
  } else {
    WiFi.mode(WIFI_STA);
  }

  oto_man_durum = "OTONOM";
  oto_man_bco = 1024;
  nextion.writeStr("t18.txt", oto_man_durum);
  nextion.writeNum("t18.bco", oto_man_bco);
  nextion.writeNum("t16.bco", oto_man_bco);
  nextion.writeNum("t23.bco", oto_man_bco);
  nextion.writeNum("t38.bco", oto_man_bco);

  if (esp_now_komut_taze())
  {
    Serial.println("ESP-NOW ile suruluyor");
    nextion.writeStr("t34.txt", "ESP-NOW");

    while (esp_now_komut_taze())
    {
      otonom_manuel_gecis();
      if (!otonomMod) break;

      komut = esp_now_komut;
      Serial.print("Komut:"); Serial.print(komut); Serial.println(":");
      nextion.writeStr("t23.txt", String(komut));

      KomutOku();
      if (digitalRead(RXD1) == 1 && engel_izin == 2001) komut = 500;

      Direksiyon_oku();
      Direksiyon_ortala_oto_OD();
      Direksiyon_ortala_oto_AD();
      calculate_oto();
      if (Diferansiyel == 1) diferansiyel_hesapla();
      if (manuel_sinyal_override == 1) { Sinyal_sol = 1; Sinyal_sag = 0; }
      else if (manuel_sinyal_override == 2) { Sinyal_sol = 0; Sinyal_sag = 1; }
      nextionYaz();
      action_oto();
      esp_now_geri_bildirim_gonder();
      led_kalp_atisi();
    }

    Serial.println("ESP-NOW komut zaman asimi, duruluyor");
    nextion.writeStr("t34.txt", "----------");
  }
  car_off();
  firstCycle = true;
}

//-----------------------------------------------------------------------------------------------------------------
void Direksiyon_ortala_oto_OD()   // Ön direksiyon + Sinyaller
{
  if (OD_konum_deger >= Min_direksiyon_orta_oto_OD && OD_konum_deger <= Max_direksiyon_orta_oto_OD) {
    hiz_direksiyon_sag_OD = 0;
    hiz_direksiyon_sol_OD = 0;
    Sinyal_sol = 0;
    Sinyal_sag = 0;
  }

  if (OD_konum_deger < Min_direksiyon_orta_oto_OD) {
    hiz_direksiyon_sag_OD = 0;
    hiz_direksiyon_sol_OD = 255;
    Sinyal_sol = 0;
    Sinyal_sag = 1;
  }

  if (OD_konum_deger > Max_direksiyon_orta_oto_OD) {
    hiz_direksiyon_sag_OD = 255;
    hiz_direksiyon_sol_OD = 0;
    Sinyal_sol = 1;
    Sinyal_sag = 0;
  }
}

//-----------------------------------------------------------------------------------------------------------------
void Direksiyon_ortala_oto_AD()   // Arka direksiyon (sinyal yok)
{
  if (AD_konum_deger >= Min_direksiyon_orta_oto_AD && AD_konum_deger <= Max_direksiyon_orta_oto_AD) {
    hiz_direksiyon_sag_AD = 0;
    hiz_direksiyon_sol_AD = 0;
  }

  if (AD_konum_deger < Min_direksiyon_orta_oto_AD) {
    hiz_direksiyon_sag_AD = 0;
    hiz_direksiyon_sol_AD = 255;
  }

  if (AD_konum_deger > Max_direksiyon_orta_oto_AD) {
    hiz_direksiyon_sag_AD = 255;
    hiz_direksiyon_sol_AD = 0;
  }
}

//--------------------------------------------------------------------------------------------------
void action_oto()
{
  analogWrite(direksiyon_on_sag_pwm, hiz_direksiyon_sag_OD);
  analogWrite(direksiyon_on_sol_pwm, hiz_direksiyon_sol_OD);
  analogWrite(direksiyon_arka_sag_pwm, hiz_direksiyon_sag_AD);
  analogWrite(direksiyon_arka_sol_pwm, hiz_direksiyon_sol_AD);

  digitalWrite(sol_sinyal, Sinyal_sol);
  digitalWrite(sag_sinyal, Sinyal_sag);

  hiz_sol = constrain(hiz_sol, 0, 255);
  hiz_sag = constrain(hiz_sag, 0, 255);

  // Basit filtre (oynaklığı ciddi azaltır)
  static float filt_sol = 0;
  static float filt_sag = 0;

  filt_sol = filt_sol * 0.85 + hiz_sol * 0.15;
  filt_sag = filt_sag * 0.85 + hiz_sag * 0.15;

  analogWrite(DAC1, (int)filt_sag);
  analogWrite(DAC2, (int)filt_sol);
}

//--------------------------------------------------------------------------------------------------------
void Direksiyon_oku()
{
  for (int i = 0; i <= WINDOW_SIZE_D; i++) {
    OD_pot_ham = analogRead(direksiyon_konum_pot_on);
    SUM_D = SUM_D - READINGS_D[INDEX_D];
    READINGS_D[INDEX_D] = OD_pot_ham;
    SUM_D = SUM_D + OD_pot_ham;
    INDEX_D = (INDEX_D + 1) % WINDOW_SIZE_D;
    AVERAGED_D = SUM_D / WINDOW_SIZE_D;
  }

  for (int i = 0; i <= WINDOW_SIZE_AD; i++) {
    AD_pot_ham = analogRead(direksiyon_konum_pot_arka);
    SUM_AD = SUM_AD - READINGS_AD[INDEX_AD];
    READINGS_AD[INDEX_AD] = AD_pot_ham;
    SUM_AD = SUM_AD + AD_pot_ham;
    INDEX_AD = (INDEX_AD + 1) % WINDOW_SIZE_AD;
    AVERAGED_AD = SUM_AD / WINDOW_SIZE_AD;
  }

  OD_konum_deger = constrain(map(AVERAGED_D, OD_pot_min, OD_pot_max, 0, 200), 0, 200);
  AD_konum_deger = constrain(map(AVERAGED_AD, AD_pot_min, AD_pot_max, 0, 200), 0, 200);

  NOD_pot_ham = AVERAGED_D;
  NAD_pot_ham = AVERAGED_AD;
  NOD_konum_deger = OD_konum_deger;
  NAD_konum_deger = AD_konum_deger;
}

//-----------------------------------------------------------------------------------------------------------------
void calculate_oto()
{
  if (komut_ileri_geri_oto == 0)
  {
    motor_ilerix = 0;
    motor_gerix = 0;
    hiz = 0;
    hiz_sol = 0;
    hiz_sag = 0;
    digitalWrite(fren_lamba, LOW);
    Sinyal_fren = 1;
    komut_ileri_geri_oto = 9999;
  }

  if (komut_ileri_geri_oto >= 1 && komut_ileri_geri_oto <= 255)
  {
    if (motor_gerix == 1) {
      analogWrite(DAC1, 0);
      analogWrite(DAC2, 0);
      delay(2000);
    }
    motor_ilerix = 1;
    motor_gerix = 0;
    hiz = komut_ileri_geri_oto;
    hiz_sol = komut_ileri_geri_oto;
    hiz_sag = komut_ileri_geri_oto;
    digitalWrite(fren_lamba, HIGH);
    digitalWrite(ileri_geri_role, LOW);
    Sinyal_fren = 0;
    komut_ileri_geri_oto = 9999;
  }

  if (komut_ileri_geri_oto >= 300 && komut_ileri_geri_oto <= 450)
  {
    if (motor_ilerix == 1) {
      analogWrite(DAC1, 0);
      analogWrite(DAC2, 0);
      delay(2000);
    }
    motor_ilerix = 0;
    motor_gerix = 1;
    int komut_geri = komut_ileri_geri_oto - 300;
    hiz = komut_geri;
    hiz_sol = komut_geri;
    hiz_sag = komut_geri;
    digitalWrite(fren_lamba, LOW);
    digitalWrite(ileri_geri_role, HIGH);
    Sinyal_fren = 0;
    komut_ileri_geri_oto = 9999;
  }

  NPwm_sol = hiz_sol;
  NPwm_sag = hiz_sag;
}

//-------------------------------------------------------------------------------------------------------
void KomutOku()
{
  if (komut >= 0 && komut <= 200) {
    Min_direksiyon_orta_oto_OD = komut - OD_pot_tolerans;
    Max_direksiyon_orta_oto_OD = komut + OD_pot_tolerans;
  }

  if (komut >= 201 && komut <= 401) {
    Min_direksiyon_orta_oto_AD = (komut - 201) - AD_pot_tolerans;
    Max_direksiyon_orta_oto_AD = (komut - 201) + AD_pot_tolerans;
  }

  if (komut >= 500 && komut <= 950) {
    komut_ileri_geri_oto = komut - 500;
  }

  if (komut >= 1000 && komut <= 1200) {
    Min_direksiyon_orta_oto_OD = (komut - 1000) - OD_pot_tolerans;
    Max_direksiyon_orta_oto_OD = (komut - 1000) + OD_pot_tolerans;
    Min_direksiyon_orta_oto_AD = (komut - 1000) - AD_pot_tolerans;
    Max_direksiyon_orta_oto_AD = (komut - 1000) + AD_pot_tolerans;
  }

  if (komut >= 1201 && komut <= 1401) {
    Min_direksiyon_orta_oto_OD = (komut - 1201) - OD_pot_tolerans;
    Max_direksiyon_orta_oto_OD = (komut - 1201) + OD_pot_tolerans;
    Min_direksiyon_orta_oto_AD = (200 - (komut - 1201)) - AD_pot_tolerans;
    Max_direksiyon_orta_oto_AD = (200 - (komut - 1201)) + AD_pot_tolerans;
  }
}

//--------------------------------------------------------------------------------------------------
void car_off()
{
  analogWrite(direksiyon_on_sag_pwm, 0);
  analogWrite(direksiyon_on_sol_pwm, 0);
  analogWrite(direksiyon_arka_sag_pwm, 0);
  analogWrite(direksiyon_arka_sol_pwm, 0);

  digitalWrite(sol_sinyal, LOW);
  digitalWrite(sag_sinyal, LOW);
  digitalWrite(fren_lamba, LOW);

  analogWrite(DAC1, 0);
  analogWrite(DAC2, 0);

  OD_pot_ham = 0;
  AD_pot_ham = 0;
  OD_konum_deger = 0;
  AD_konum_deger = 0;

  hiz_direksiyon_sag_OD = 0;
  hiz_direksiyon_sol_OD = 0;
  hiz_direksiyon_sag_AD = 0;
  hiz_direksiyon_sol_AD = 0;

  hiz_sol = 0;
  hiz_sag = 0;
  hiz_sol_ileri = 0;
  hiz_sol_geri = 0;
  hiz_sag_ileri = 0;
  hiz_sag_geri = 0;

  Sinyal_fren = 1;
  Sinyal_sol = 0;
  Sinyal_sag = 0;

  Min_direksiyon_orta_oto_OD = 90;
  Max_direksiyon_orta_oto_OD = 110;
  Min_direksiyon_orta_oto_AD = 90;
  Max_direksiyon_orta_oto_AD = 110;

  komut = 10000;
  komut_ileri_geri_oto = 500;
  motor_ileri = 0;
  motor_geri = 0;
}

//-----------------------------------------------------------------------------------------------
void ilk_start_kontrol()
{
  if (firstCycle && (analogRead(hiz_kumanda_pin) >= min_hiz_kumanda_val || analogRead(hiz_kumanda_pin) <= max_hiz_kumanda_val)) {
    Serial.println("Hızı sıfırla ve kartı resetle!");
    nextion.writeStr("t23.txt", "Tehlike!");
    nextion.writeNum("t18.bco", 0);
    nextion.writeNum("t18.pco", 63488);
    nextion.writeStr("t18.txt", "HIZ POTUNU SIFIRLA VE KARTI RESETLE!");
    nextion.writeNum("t23.bco", 0);
    nextion.writeNum("t23.pco", 63488);
    digitalWrite(reset_led_pin, HIGH);
    while (1) {
      nextion.writeNum("t18.bco", 0);
      nextion.writeNum("t23.bco", 0);
      delay(500);
      nextion.writeNum("t18.bco", 65535);
      nextion.writeNum("t23.bco", 65535);
      delay(500);
    }
  } else {
    firstCycle = false;
  }
}

//--------------------------------------------------------------------------------------------------------
void otonom_manuel_gecis() {
  otonom_manuel_buton_state = digitalRead(otonom_manuel_buton_pin);
  if (last_otonom_manuel_buton_state == HIGH && otonom_manuel_buton_state == LOW) {
    otonomMod = !otonomMod;
    ums_state = true;
  }
  last_otonom_manuel_buton_state = otonom_manuel_buton_state;
}

//--------------------------------------------------------------------------------------------------------
void UMS() {
  if (digitalRead(ums_start)) {
    ums_state = true;
    otonomMod = true;
  }
  if (digitalRead(ums_stop)) {
    ums_state = false;
    otonomMod = false;
  }
}

//--------------------------------------------------------------------------------------------------------
void blink_oto_manual_led() {
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillis >= 1000) {
    previousMillis = currentMillis;
    ledState = !ledState;
    digitalWrite(oto_manual_led, ledState);
  }
}

//-------------------------------------------------------------------------------
void ekran_oku()
{
  if (Serial2.available() > 0)
  {
    EkranVeri = Serial2.readString();
    EkranVeri.trim();

    if (EkranVeri == "DF1" || EkranVeri == "b16") {
      Diferansiyel = 1;
      nextion.writeStr("EDF.txt", "ON");
    }
    if (EkranVeri == "DF0" || EkranVeri == "b17") {
      Diferansiyel = 0;
      nextion.writeStr("EDF.txt", "OFF");
    }
  }
}
