import atexit
import os
import socket
import subprocess
import sys
import csv
import time
import random
import threading
from pathlib import Path

import cv2
import numpy as np

# --- EKRANSIZ SURUS (arayuz/pencere olmadan) ---
# OGACA_EKRANSIZ=1 ile calisinca hicbir OpenCV penceresi acilmaz:
#  - "BASLAMAK ICIN TUSA BAS" kapisi, logs/otonom_basla dosyasini bekler
#    (arac ekranindaki "Otonom başlat" dugmesi bu dosyayi yazar).
#    OGACA_OTOMATIK_BASLA=1 verilirse beklemeden baslar.
#  - Surus sirasinda logs/otonom_dur dosyasi gorulurse ESC'ye basilmis gibi
#    arac durur ve surus biter ("Otonom durdur" dugmesi).
# Diger tum guvenlik yollari (UDP DUR, engel/tabela DUR, GPS kaybi) aynen calisir.
EKRANSIZ = os.environ.get("OGACA_EKRANSIZ") == "1"
# ZED derinlik engel gozlemcisi yanlis alarm verdigi icin varsayilan KAPALI:
# gozlemci baslatilmaz, mesafe-tabanli ENGEL DUR yoktur. Acmak icin
# OGACA_ENGEL_KAPALI=0 verin.
ENGEL_KAPALI = os.environ.get("OGACA_ENGEL_KAPALI", "1") == "1"
_KOMUT_DIZIN = Path(__file__).resolve().parent / "logs"
OTONOM_BASLA_DOSYA = _KOMUT_DIZIN / "otonom_basla"
OTONOM_DUR_DOSYA = _KOMUT_DIZIN / "otonom_dur"


def _komut_al(dosya):
    """Komut dosyasi varsa siler ve True doner (tek seferlik tetik)."""
    try:
        dosya.unlink()
        return True
    except FileNotFoundError:
        return False


if EKRANSIZ:
    _KOMUT_DIZIN.mkdir(parents=True, exist_ok=True)
    # Eski bir oturumdan kalan tetikler yanlislikla aracı kaldirmasin
    _komut_al(OTONOM_BASLA_DOSYA)
    _komut_al(OTONOM_DUR_DOSYA)

    def _ekransiz_waitkey(ms=0):
        if ms <= 0:
            # Baslama kapisi: tetik ya da iptal bekle
            if os.environ.get("OGACA_OTOMATIK_BASLA") == "1":
                return ord(" ")
            print("[EKRANSIZ] Baslamak icin arac ekranindan 'Otonom başlat'a basin "
                  f"(ya da {OTONOM_BASLA_DOSYA} dosyasini olusturun).")
            while True:
                if _komut_al(OTONOM_DUR_DOSYA):
                    return 27
                if _komut_al(OTONOM_BASLA_DOSYA):
                    return ord(" ")
                time.sleep(0.1)
        time.sleep(ms / 1000.0)
        return 27 if _komut_al(OTONOM_DUR_DOSYA) else -1

    cv2.imshow = lambda *a, **k: None
    cv2.namedWindow = lambda *a, **k: None
    cv2.moveWindow = lambda *a, **k: None
    cv2.destroyAllWindows = lambda *a, **k: None
    cv2.waitKey = _ekransiz_waitkey
import paho.mqtt.client as mqtt

import json
import karar_gunlugu
from gps_filter import GpsKalman
from drive_math import (
    HeadingEstimator,
    WindowHeadingEstimator,
    pure_pursuit_direksiyon,
    bearing_hesapla,
    calculate_steering_smooth,
    find_closest_idx,
    find_lookahead_target,
    haversine,
    rota_aynala,
    rota_duz_mu,
    rota_sonunu_yaklastir,
    rota_yumusat,
    dur_gerekli_mi,
    ilk_ulasilan_nokta,
    read_waypoints_csv,
    map_latlon_to_pixel,
    heading_pixel_endpoint,
    mix_lane_steering,
    route_follow_step,
    surus_birlestir,
    SURUS_DUR,
    SURUS_SERIT,
    SURUS_MOD_ADI,
)
from engel_durum_kanali import EngelDurumSunucusu
from serit_durum_kanali import SeritDurumSunucusu

try:
    from ros_kaynak import RosKaynak
except Exception as _e:
    RosKaynak = None
    print(f"[HATA] ros_kaynak yuklenemedi: {_e}")
    print("       ROS2 ortamini source ettin mi?  source /opt/ros/jazzy/setup.bash")

# Surus komutlari ethernet uzerinden MQTT ile servo koprusune gider.
MQTT_BROKER = "192.168.3.100"   # servo/servo.ino icindeki MQTT_BROKER_IP ile ayni olmali
MQTT_PORT = 1883
MQTT_SURUS_TOPIC = "/oGaca/surus"
# Ana karttan gelen geri bildirim. MOD kritik: kart manuel moddayken
#   otonom_manuel_gecis(); if (!otonomMod) { break; }
# satiri yuzunden gonderdigimiz direksiyon/hiz komutlari HIC UYGULANMAZ.
MQTT_GB_MOD_TOPIC = "/oGaca/geri-bildirim/mod"            # "otonom" / "manuel"

# --- "Arac ve Rota" penceresinin arayuz.py'ye gomulu aynasi ---
# BASLAMAK ICIN TUSA BAS / ESC ile iptal onay kapisi (asagida cv2.waitKey(0)
# ile) KASITLI OLARAK bu dosyada DEGISTIRILMEDI - klavye odagi gereken
# GERCEK bir pencere olarak KALIYOR. Sadece o onaydan SONRAKI canli surus
# HUD'u (durum_img/img/end_img/stop_img) - ayni cv2.imshow("Arac ve Rota", ..)
# cagrilarinin yaninda - arayuz.py'nin "ROTA HUD" panelinin okudugu bu
# dosyaya da AYRICA yaziliyor; var olan pencere/cv2.imshow davranisina
# DOKUNULMADI.
ROTA_GORUNTU_DOSYASI = Path(__file__).resolve().parent / "logs" / "rota_hud.jpg"
ROTA_PANEL_GENISLIK = 480
ROTA_PANEL_YUKSEKLIK = 360


def rota_hud_yaz(frame):
    try:
        os.makedirs(ROTA_GORUNTU_DOSYASI.parent, exist_ok=True)
        kucuk = cv2.resize(frame, (ROTA_PANEL_GENISLIK, ROTA_PANEL_YUKSEKLIK))
        gecici = str(ROTA_GORUNTU_DOSYASI) + ".tmp"
        cv2.imwrite(gecici, kucuk)
        os.replace(gecici, ROTA_GORUNTU_DOSYASI)
    except Exception:
        pass

# Bu dosya var oldugu ve icindeki PID yasadigi surece ogaca_surus_koprusu
# (C++ Nav2 koprusu) ayni MQTT_SURUS_TOPIC'e YAZMAZ. Ikisi ayni anda
# calisirsa (GPS + kopru) komutlar cakisiyordu (500 vs 675); bu kilit GPS'e
# oncelik veriyor.
GPS_KILIT_DOSYA = "/tmp/ogaca_gps_otonom.lock"

# C++ ZED gozlemcisinin SUREKLI mesafe kontrolunun (ENGEL_MESAFE_ESIGI_M,
# oradaki MESAFE_SEBEP = "mesafe<{esik}m") DUR sebebi bu onekle baslar.
# Nav2 kendi kacis manevrasini (nav2_rotada) yaparken engele YAKLASMASI zaten
# BEKLENEN/ISTENEN bir seydir - sadece bu genel mesafe sinyaline gore onu
# KESMEK istemiyoruz (Nav2 zaten LiDAR ile engeli hesaba katiyor). Yaya
# gecidi/engel tabelasi/trafik isigi gibi TABELA kaynakli DUR'lar ise
# manevra sirasinda bile HER ZAMAN mutlak oncelikli kalir - bkz. ana
# dongudeki engel_durumu kontrolu.

# ANA KART GUVENLIK ZAMAN ASIMI:
# Robotaksi_2025_mDNS_11x1.ino icinde ESP_NOW_KOMUT_ZAMAN_ASIMI_MS = 1000.
# 1000 ms boyunca YENI bir SN komutu gelmezse kart car_off() cagirip araci
# durduruyor. Bu yuzden komutlar ARKA PLANDA sabit hizla yayinlanmali;
# GPS mesaji gecikirse/reddedilirse bile yayin kesilmemeli.
PUB_INTERVAL = 0.1              # saniye (10 Hz) - zaman asiminin cok altinda

# --- GPS filtre ayarlari ---
GPS_MAX_JUMP_M = 2.5            # tahminden bu kadar uzaga atlayan olcum reddedilir
GPS_STALE_S = 2.0               # bu sure gecerli GPS yoksa arac guvenlik icin durur

# --- Yon (heading) ayarlari ---
COG_MIN_SPEED = 0.4             # m/s, bu hizin ustunde COG guvenilir sayilir
                                # (arac ~0.8 m/s gidiyor; esik yuksek olursa yon kaynagi surekli kaybolur)
# Nav2 kacis rotasini takip ederken (donus/serit degisimi) arac yavaslayinca
# COG (0.4 esigi) gecersiz oluyor, yon "son bilinen"de donup kaliyordu -
# "pusula hep ayni yone bakiyor" sikayetinin sebebi buydu. SADECE nav2_rotada
# aktifken bu dusuk esik kullanilir, normal surus ETKILENMEZ.
COG_MIN_SPEED_KACINMA = 0.10
# YON KESTIRICI: "pencere" = son YON_PENCERE_M metrelik yolun dogrultusu
# (dusuk gecikme; ogaca_sim'de duzlukteki yilan gibi salinimi ortalama
# 0,71 m -> 0,49 m sapmaya indirdi). "ussel" = eski 0,5 m'de bir olcup
# HEADING_ALPHA ile yumusatan kestirici. Sahada sorun olursa "ussel" yapin.
YON_KESTIRICI = "pencere"
YON_PENCERE_M = 1.5

# DIREKSIYON YONTEMI: "oransal" = mevcut (aci farki / STEER_MAX_ANGLE).
# "pure_pursuit" = teker acisi atan(2*L*sin(a)/Ld); simde en iyi sonucu
# verdi (0,18 m) ama DINGIL_MESAFESI_M ve TEKER_ACISI_MAKS_DEG aracta
# OLCULMEDEN acmayin - yanlis deger direksiyonu fazla/az kirar.
DIREKSIYON_YONTEMI = "oransal"
DINGIL_MESAFESI_M = 1.57          # OGACA v2 modelinden (on-arka teker merkezleri)
TEKER_ACISI_MAKS_DEG = 28.0       # +-100 PWM'de on teker acisi - OLCULUP guncellenmeli

HEADING_ALPHA = 0.2             # yon yumusatma katsayisi (0.4 -> 0.2: konum/pusula gurultusune
                                # daha yavas tepki, direksiyon daha az savruluyor)
# Nav2 kacis rotasinda (aktif donus) 0.2 COK YAVAS kalip yon gercek
# donusun GERISINDE surunuyordu -> direksiyon hep "yetismeye calisiyor",
# kararsiz/tereddutlu goruntu bundandi. SADECE donus sirasinda daha hizli
# tepki kullanilir. 0.4 COK hizliydi - tek bir gurultulu COG olcumu
# "duz gidiyorum" sandiriyordu (halbuki hala saga donmesi gerekiyordu,
# manevranin sonuna dogru). 0.3'e cekildi.
HEADING_ALPHA_KACINMA = 0.3
# Pusula/COG/EKF gibi sensor kaynaklarinin hepsinde eksen/ofset sorunu
# cikti (LIO keyfi cerceve, GPS-COG/EKF donanima bagli ters cikabiliyor).
# Bunun yerine yon DOGRUDAN konum degisiminden hesaplanir: arac bir onceki
# "yon referansi" noktasindan bu kadar metre uzaklasinca, o iki nokta
# arasindaki gercek yeryuzu yonu (bearing_hesapla) kullanilir. Sensore
# BAGIMSIZ, sadece filtrelenmis lat/lon'a dayanir.
POS_HDG_MIN_DIST_M = 0.5         # metre - bu kadar hareket etmeden yon guncellenmez


# --- Direksiyon agresifligi (duz yolda savrulma olursa buradan ayarla) ---
# STEER_MAX_ANGLE: bu aci farkinda direksiyon tam kilide gider.
#   kucuk (18) = cok agresif, gurultuye savrulur
#   buyuk (35) = yumusak, viraji genis alir
# LOOKAHEAD_M ile birlikte calisir: lookahead'i buyutmek de savrulmayi azaltir.
STEER_MAX_ANGLE = 40

# STEER_DEADBAND_DEG: hedef yon farki bu acinin altindaysa direksiyon
# ortalanir (1301), kucuk GPS/pusula gurultusu direksiyonu kirmaz.
STEER_DEADBAND_DEG = 7

# STEER_MAX_DEVIATION: direksiyon komutu merkezden (1301) bu kadar sapabilir.
# Tam kilit +-100'dur; +-90 ile direksiyon hicbir zaman uca kadar kirilmaz.
STEER_MAX_DEVIATION = 90

# --- SERIT-ZED ile GPS'e ek gorsel merkezleme (serit_zed_gozlemci.py) ---
# Ayri bir surec (serit_zed_gozlemci.py) YOLOPv2 ile suruleblir-alanin
# merkezini hesaplayip (offset, guven) olarak buraya bildirir. SADECE
# rota DUZ iken (viraj/kacis rotasi degilken) ve guven yeterince yuksekken
# GPS direksiyonuna EK bir duzeltme olarak karistirilir - virajlarda /
# nav2 kacis rotasinda tamamen GPS'e guvenilir (bkz. rota_duz_mu()).
SERIT_DURUM_PORT = 5009            # serit_zed_gozlemci.py'deki SERIT_DURUM_PORT ile AYNI olmali
SERIT_GUVEN_ESIK = 0.5             # bu guvenin altindaki vizyon verisi yok sayilir (belirsiz/tek cizgi guven<0.5 verir; serit tek basina guvenilir degildir)
# GPS AGIRLIKLIDIR: sürüsün ana kaynagi GPS rotasidir. Sert algilama (YOLOPv2) golge, parlama,
# cizgisiz yol, ada kenari gibi durumlarda yaniliyor; gercek araçta da simülasyonda da vizyon
# GPS'i ezmemeli, yalnizca hafifce duzeltmeli. (Eskiden 0.85'ti: sahada serit yanlis okununca arac
# rotadan 2-3 m sapiyordu.) GPS payi her zaman en az %70'tir.
SERIT_AGIRLIK_MAKS = 0.30          # guven=1.0 iken vizyonun alabilecegi EN FAZLA agirlik (GPS agirlikli)
SERIT_DUZELTME_MAKS_PX = 90        # STEER_MAX_DEVIATION ile AYNI - guven yuksekken vizyon da tam kilide kadar duzeltebilsin

# Rota DUZ mu VIRAJ mi: ileri_bakis_m boyunca rotanin baslangic ve bitis
# segmentlerinin yon farkina bakilir. Bu esigin ustunde VIRAJ kabul edilir.
ROTA_VIRAJ_ESIK_DERECE = 8.0
ROTA_VIRAJ_ILERI_BAKIS_M = 8.0

# --- KAYNAKLAR: her sey ROS2 uzerinden ---
# LIO-SAM / pusula fuzyonu kaldirildi. Yon SADECE GPS gidis yonunden (COG)
# geliyor: mavcros'un gps_vel (Doppler) topic'inden hesapladigi gercek
# hareket yonu. Arac dururken COG gecersiz olur, bu durumda son bilinen
# yon korunur (bkz. ana donguddeki src_hdg secimi).
# GPS ROS'tan aliniyor: mavros /dev/ttyACM0'i tuttugu icin pymavlink ile
# ayni portu acmak mumkun degil.
#   konum : /mavros/global_position/raw/fix
#   hiz   : /mavros/global_position/raw/gps_vel   (COG bundan gelir, Doppler)

def read_bekleme_noktalari(csv_path):
    """operator_ui/harita.py'nin yazdigi [(lat, lon, saniye), ...] listesini okur.
    Dosya yoksa (hic nokta eklenmemis) bos liste doner."""
    noktalar = []
    try:
        with open(csv_path, newline='') as csvfile:
            reader = csv.reader(csvfile)
            next(reader, None)
            for row in reader:
                try:
                    noktalar.append((float(row[0]), float(row[1]), float(row[2])))
                except (ValueError, IndexError):
                    pass
    except FileNotFoundError:
        pass
    return noktalar

def read_aksiyon_noktalari(csv_path):
    """operator_ui/harita.py'nin yazdigi [(lat, lon, tur), ...] listesini okur -
    tur "engel_kapat"/"engel_ac"/"lidar_kapat"/"lidar_ac". bekleme_noktalari
    ile AYNI dosya deseni, dosya yoksa bos liste doner."""
    noktalar = []
    try:
        with open(csv_path, newline='') as csvfile:
            reader = csv.reader(csvfile)
            next(reader, None)
            for row in reader:
                try:
                    noktalar.append((float(row[0]), float(row[1]), row[2].strip()))
                except (ValueError, IndexError):
                    pass
    except FileNotFoundError:
        pass
    return noktalar

def _publish(client, value):
    """Ethernet/MQTT uzerinden tek bir SN komutu yollar.

    Ana kart komutu `gelen.substring(2, 6).toInt()` ile okudugu icin deger
    HER ZAMAN 4 haneli ve sifir dolgulu olmali (SN0600 gibi)."""
    cmd = f"SN{int(value):04d}"
    try:
        # qos=0 (fire-and-forget) BILINCLI TERCIH:
        # Bu komutlar 10 Hz akiyor ve her yenisi oncekini gecersiz kiliyor.
        # qos=1 kullanilinca (a) her mesaj icin ack bekleniyor, (b) baglanti
        # kopunca mesajlar KUYRUGA ALINIYOR ve yeniden baglaninca BAYAT
        # direksiyon komutlari arka arkaya karta basiliyor. Ikisi de zararli.
        client.publish(MQTT_SURUS_TOPIC, cmd, qos=0)
    except Exception as e:
        print(f"[WARN] MQTT gonderim hatasi: {e}")

def direksiyon_sn_donustur(steering_1301):
    """Ic hesaplarin HEPSI 1201-1401 (merkez 1301) uzayinda kalir - bu
    fonksiyon SADECE telden CIKARKEN, gercek SN degerine cevirir.

    Ana kart double-ackerman ACIK: SN 1201-1401 dogrudan gonderilir (1201=tam
    sol, 1301=orta, 1401=tam sag), firmware arkayi bunun aynasi olarak
    otomatik surer - on+arka birlikte, dar donus icin 4 tekerlek direksiyon."""
    return max(1201, min(1401, int(steering_1301)))


def send_steering(sock, steering):
    if abs(steering - 1301) < 2:
        steering += random.choice([-1, 0, 1])
        steering = max(1201, min(1401, steering))
    _publish(sock, direksiyon_sn_donustur(steering))
    time.sleep(0.05)
    return steering  # karar_gunlugu icin: gercekten gonderilen nihai SN degeri

def send_speed(sock, speed):
    _publish(sock, speed)
    time.sleep(0.05)

MAP_MARGIN = 40  # haritanin kenarlardan bosluk payi (piksel)

def latlon_to_xy(lat, lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h):
    return map_latlon_to_pixel(lat, lon, (lat_min, lat_max, lon_min, lon_max),
                               img_w, img_h, MAP_MARGIN)

def nav2_tam_kapat():
    """TUM Nav2/kacinma yigini + RViz2'yi oldurur - launch dosyasindaki
    (nav2_dry_run.launch.py common_remappings) "nav2_gps/tf" remap'ini
    tasiyan HER node (gps_fix_odom_bridge, controller_server,
    planner_server, bt_navigator, auto_avoidance_supervisor, RViz2, ...).

    Her kacis rotasi ALINIR ALINMAZ (manevra baslamadan) cagrilir: Nav2'nin
    ayni engelde art arda NavigateToPose basarisiz/BLOCKED durumuna dustugu
    (sahada dogrulandi - araç planlama sirasinda hic yavaslamadigi icin kendi
    konumu "occupied" oluyor) gorulduyu icin Nav2'ye guvenmek yerine rota
    alinir alinmaz devre disi birakilir - manevranin kendisi navigation/main.py'nin
    yerel waypoint takibiyle Nav2'ye ihtiyac duymadan devam eder. GPS surus
    DURMAZ, orijinal rotada devam eder - sadece Nav2 tabanli kacinma bundan
    sonra calismaz."""
    try:
        subprocess.run(["pkill", "-f", "nav2_gps/tf"], timeout=3)
        print("[UYARI] Nav2/kacinma yigini ve RViz2 tamamen kapatildi (GPS surus devam ediyor).")
    except Exception as e:
        print(f"[WARN] Nav2 yigini kapatilamadi: {e}")


LIDAR_SURUCU_ESLESME = "rslidar_sdk"  # pkill -f eslesme deseni


def lidar_kapat():
    """RSLidar SDK surucusunu (fiziksel LiDAR node'u) oldurur. Virajda
    aracin govdesi/donusu LiDAR'a yanlis engel gibi gorunup false-positive
    tetiklemeye sebep oluyordu - viraj boyunca /scan/costmap/engel tetikleme
    tamamen kor kalir (bilerek kabul edilen odun), viraj bitince
    lidar_ac() ile yeniden baslatilir."""
    try:
        subprocess.run(["pkill", "-f", LIDAR_SURUCU_ESLESME], timeout=3)
        print("[UYARI] Viraja girildi -> RSLidar SDK kapatildi "
              "(false-positive engel tetiklemeyi onlemek icin).")
    except Exception as e:
        print(f"[WARN] RSLidar SDK kapatilamadi: {e}")


def lidar_ac():
    """RSLidar SDK'yi yeniden baslatir (bkz. lidar_kapat()). Baslamasi
    (sensor init) birkac saniye surebilir - bu sure boyunca /scan/costmap
    hala bayat/bos kalir."""
    try:
        proje_koku = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        baslatici = os.path.join(
            proje_koku, "rust", "target", "release", "ogaca_lidar_launcher"
        )
        subprocess.Popen(
            [baslatici],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        print("[INFO] Viraj bitti -> RSLidar SDK yeniden baslatiliyor.")
    except Exception as e:
        print(f"[WARN] RSLidar SDK baslatilamadi: {e}")


def draw_route_map(waypoints, coords, img_w, img_h, pist_points=None):
    """Rotayi oldugu gibi cizer.

    pist_points: QGIS'ten alinan PIST kenar noktalari; sadece arka plan
    olarak gri cizilir, direksiyon hesabina HICBIR etkisi yoktur."""
    lat_min, lat_max, lon_min, lon_max = coords
    img = np.zeros((img_h, img_w, 3), dtype=np.uint8)
    img[:] = (30, 30, 30)

    # --- PIST (arka plan, gri) ---
    if pist_points:
        for (plat, plon) in pist_points:
            x, y = latlon_to_xy(plat, plon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
            cv2.circle(img, (x, y), 2, (140, 140, 140), -1)

    for (lat, lon, _) in waypoints:
        x, y = latlon_to_xy(lat, lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
        cv2.circle(img, (x, y), 3, (0, 255, 255), -1)

    return img


def main():
    UDP_LLM_IP = "192.168.1.116"
    UDP_LLM_PORT = 5006
    llm_udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    # --- AYAR: donuslerin ne kadar genis/erken alinacagini belirleyen en
    # kritik parametre. Hedef nokta ne kadar ileride secilirse arac virajа o
    # kadar erken/genis girer (pure-pursuit mantigi). 1.0m -> 3.0m yapildi:
    # arac artik donuslerde rotayi daha genis kavisle, daha uzaga atarak
    # aliyor (once dar donus icin 1.0'a cekilmisti).
    LOOKAHEAD_M = 3.0

    # 2.0m'di -> kacis rotasinin sonundaki keskin kirilmayi (hedefin TAM
    # tetiklenme yonuyle bitmeye zorlanmasindan kaynaklaniyor) arac genis
    # kavisle "kesiyor", donusu daha da sert hissettiriyordu. 1.0'a
    # dusurulerek arac rotayi (kirilma dahil) daha siki takip eder.
    NAV2_LOOKAHEAD_M = 1.0

    # Kacis rotasi bitip orijinal rotaya donulunce, en yakin noktaya
    # ATLAYIP hemen normal (3m) lookahead ile devam etmek sert bir donus
    # gibi hissettirebiliyordu ("soft/yumusak gecis yapsin" istegi). Donus
    # sonrasi birkac saniye lookahead'i buyuterek (pure-pursuit'te daha
    # genis kavisle rotaya girer) gecisi yumusatir.
    SERIDE_DONUS_LOOKAHEAD_M = 6.0
    SERIDE_DONUS_SURE_S = 4.0
    # Kacis bitince arac rotaya hizalanirken yandaki bariyer ZED mesafe-DUR'unu tetikleyip aracı kilitlemesin
    KACIS_SONRASI_DUR_YOKSAY_S = 5.0
    kacis_sonrasi_bitis = 0.0

    # Rotanin bittigini kabul etmek icin son noktaya uzaklik esigi
    FINISH_DIST = 1.0

    # --- AYAR: UDP DUR dinleyicisi ---
    # Bu porta herhangi bir UDP mesaji gelirse arac SORGUSUZ durdurulur.
    UDP_STOP_PORT = 5005

    # --- AYAR: Engel/tabela DUR-SERBEST kanali ---
    # Tabela dinleme + ZED kamera kontrolu artik AYRI bir surecte
    # (C++ ZED gozlemcisi, arayuzden baslatilir) calisiyor - main.py'nin
    # surus dongusunu ZED kare islemesiyle yavaslatmamak icin. Burada sadece
    # o surecin bildirdigi DUR/SERBEST durumu localhost'tan dinlenir.
    ENGEL_DURUM_PORT = 5008

    # HEDEF ROTA: arac gps_log.csv dosyasini takip eder.
    # Arayuzde secilen harita/yarış rotasi surus hedefi olarak aktarilir.
    # Elle calistirma ve eski akis icin varsayilan gps_log.csv olarak kalir.
    ROUTE_CSV = os.environ.get("OGACA_ROUTE_CSV", "gps_log.csv")
    # PIST: QGIS'te duzenlenen pist kenarlari, SADECE haritada gorunur,
    # direksiyon hesabina karismaz
    PIST_CSV = "duzenlenmis_gps_verisi.csv"

    try:
        waypoints = read_waypoints_csv(ROUTE_CSV)
    except FileNotFoundError:
        print(f"[ERROR] Rota dosyasi bulunamadi: {ROUTE_CSV}")
        print("        Once 'Rota olustur' araciyla bu dosyayi olusturun.")
        return
    if not waypoints:
        print("[ERROR] Waypoints bos veya bulunamadi.")
        return

    try:
        pist_points = [(p[0], p[1]) for p in read_waypoints_csv(PIST_CSV)]
        print(f"[INFO] Pist haritasi yuklendi: {len(pist_points)} nokta.")
    except FileNotFoundError:
        pist_points = []
        print(f"[WARN] {PIST_CSV} bulunamadi, pist arka plani cizilmeyecek.")

    # Arayuzden ("Bekleme noktasi ekle") eklenen [(lat, lon, saniye), ...]
    # ROUTE_CSV/PIST_CSV gibi duz dosya adi - calisma dizini zaten navigation/
    # (adimlar.py GPS_DIZIN'i "dizin" olarak veriyor), boylece hangi
    # kopyadan (~/OGACA, ~/Videos/OGACA...) calistirilirsa o kopyanin
    # dosyasi kullanilir.
    BEKLEME_CSV = "bekleme_noktalari.csv"
    bekleme_noktalari = read_bekleme_noktalari(BEKLEME_CSV)
    bekleme_ziyaret = [False] * len(bekleme_noktalari)
    BEKLEME_ESIK_M = 1.0   # bu mesafeye girince bekleme tetiklenir
    if bekleme_noktalari:
        print(f"[INFO] {len(bekleme_noktalari)} bekleme noktasi yuklendi.")

    # ZED-engel / rslidar KAPAT-AC noktalari (arayuz.py "Aksiyon noktasi
    # ekle" ile eklenir) - bekleme noktalariyla AYNI dosya deseni.
    AKSIYON_CSV = "aksiyon_noktalari.csv"
    # Elle eklenen davranislara ek olarak, arayuz sunucusunun rotadaki virajlar icin OTOMATIK urettigi
    # engel_kapat (viraj oncesi) / engel_ac (viraj sonrasi) noktalari da okunur (ayri dosya).
    aksiyon_noktalari = (read_aksiyon_noktalari(AKSIYON_CSV)
                         + read_aksiyon_noktalari("viraj_davranislari.csv"))
    aksiyon_ziyaret = [False] * len(aksiyon_noktalari)
    AKSIYON_ESIK_M = 1.0
    # Yanal sapma 1 m'yi asarsa nokta kacmasin: 6 m icinden en yakin gecis yapilip
    # uzaklasmaya baslaninca da tetiklenir (simulasyon kontrolcusu ile ayni kural).
    AKSIYON_YAKIN_GECIS_M = 6.0
    aksiyon_en_yakin = [float("inf")] * len(aksiyon_noktalari)
    engel_devre_disi = ENGEL_KAPALI   # True iken mesafe-tabanli ENGEL DUR'lar yoksayilir
    lidar_manuel_kontrol = False  # True iken asagidaki OTOMATIK duz/viraj lidar toggle'i devre disi
    if aksiyon_noktalari:
        print(f"[INFO] {len(aksiyon_noktalari)} aksiyon noktasi yuklendi.")

    # Harita sinirlari ROTA + PIST birlikte hesaplanir ki hepsi ekrana sigsin
    all_pts = [(wp[0], wp[1]) for wp in waypoints] + pist_points
    lats = [p[0] for p in all_pts]
    lons = [p[1] for p in all_pts]
    lat_min, lat_max = min(lats), max(lats)
    lon_min, lon_max = min(lons), max(lons)
    coords = (lat_min, lat_max, lon_min, lon_max)

    img_w, img_h = 800, 600

    # --- ROS2 KAYNAGI: konum (mavros GPS) + yon (LIO-SAM) ---
    if RosKaynak is None:
        print("[ERROR] ROS2 kaynagi yuklenemedi, devam edilemiyor.")
        return
    rk = RosKaynak(cog_min_hiz=COG_MIN_SPEED).baslat()

    if not rk.bekle_gps(10.0):
        print("[ERROR] mavros GPS mesaji gelmedi (10s).")
        print("        Kontrol: ros2 topic hz /mavros/global_position/raw/fix")
        rk.kapat()
        return
    print(f"[INFO] mavros GPS hazir. (fix tipi {rk.fix_type})")
    if rk.vel_mesaj_sayisi == 0:
        print("[WARN] GPS hiz topic'i gelmiyor -> gidis yonu (COG) hesaplanamaz.")
        print(f"       Kontrol: ros2 topic hz {rk.__class__.__module__}.VEL_TOPIC")
        print("       LIO-SAM calismiyorsa yon kaynagi kalmaz!")

    # --- Ethernet / MQTT baglantisi (eski TCP soketinin yerine) ---
    sock = mqtt.Client()

    # --- Ana kart geri bildirimi: komutlarimiz gercekten uygulaniyor mu? ---
    geri = {"mod": None, "t": 0.0}

    def _gb_geldi(client, userdata, msg):
        try:
            icerik = msg.payload.decode(errors="ignore").strip()
        except Exception:
            return
        if msg.topic == MQTT_GB_MOD_TOPIC:
            geri["mod"] = icerik
            geri["t"] = time.time()

    sock.on_message = _gb_geldi

    # Baglanti kopunca ana kart 500 ms sonra araci durduruyor (guvenlik).
    # Engelleyemeyiz ama GORMEK ve hizla geri donmek zorundayiz.
    baglanti = {"acik": False, "kopma_sayisi": 0, "son_kopma": 0.0}

    def _on_connect(client, userdata, flags, rc):
        baglanti["acik"] = (rc == 0)
        if rc == 0:
            client.subscribe(MQTT_GB_MOD_TOPIC)
            if baglanti["kopma_sayisi"]:
                print(f"[INFO] MQTT yeniden baglandi "
                      f"({time.time() - baglanti['son_kopma']:.1f} sn sonra).")

    def _on_disconnect(client, userdata, rc):
        baglanti["acik"] = False
        baglanti["kopma_sayisi"] += 1
        baglanti["son_kopma"] = time.time()
        print(f"[UYARI] MQTT baglantisi KOPTU (rc={rc}, {baglanti['kopma_sayisi']}. kez). "
              f"Ana kart 500 ms icinde araci durduracak.")

    sock.on_connect = _on_connect
    sock.on_disconnect = _on_disconnect
    sock.reconnect_delay_set(min_delay=1, max_delay=2)   # hizli geri don
    connected = False
    try:
        sock.connect(MQTT_BROKER, MQTT_PORT, 60)
        sock.loop_start()
        sock.subscribe(MQTT_GB_MOD_TOPIC)
        connected = True
        print(f"[INFO] MQTT baglantisi kuruldu ({MQTT_BROKER}:{MQTT_PORT}).")
    except Exception as e:
        print(f"[WARN] MQTT'ye baglanilamadi ({e}), yeniden deneniyor...")
        for _ in range(10):
            try:
                sock.reconnect()
                sock.loop_start()
                connected = True
                print("[INFO] MQTT yeniden baglandi.")
                break
            except Exception:
                time.sleep(0.5)
    if not connected:
        print("[ERROR] MQTT brokerina baglanilamadi, komutlar gitmeyecek!")

    idx = 0

    # --- Ilk Konuma Bakip En Yakin Hedefi Bulma ---
    print("[INFO] Ilk konum belirleniyor, lutfen bekleyin...")
    init_msg_received = False
    _son = time.time() + 15.0
    while time.time() < _son:
        _fix = rk.gps
        if _fix is not None and _fix.fix_var:
            init_lat, init_lon = _fix.lat, _fix.lon
            init_msg_received = True
            break
        time.sleep(0.1)

    if init_msg_received:
        min_dist = float('inf')
        for i, wp in enumerate(waypoints):
            d = haversine(init_lat, init_lon, wp[0], wp[1])
            if d < min_dist:
                min_dist = d
                idx = i
        print(f"[INFO] En yakin noktadan ({idx+1}. nokta) baslaniyor. (Mesafe: {min_dist:.2f}m)")
    else:
        print("[WARN] Ilk GPS verisi alinamadi, mecburen 1. noktadan baslaniyor.")

    # =====================================================================
    # ACILIS YONU
    # Arac HER ZAMAN gitmesi gereken noktaya bakacak sekilde park ediliyor.
    # Bu yon, arac hareket edip COG olusana kadar tohum olarak kullanilir.
    # =====================================================================
    baslangic_yonu = None
    if init_msg_received:
        _hedef_i = find_lookahead_target(waypoints, idx, LOOKAHEAD_M)
        baslangic_yonu = bearing_hesapla(init_lat, init_lon,
                                         waypoints[_hedef_i][0], waypoints[_hedef_i][1])
        print(f"[INFO] Arac hedefe bakiyor kabul edildi -> gercek yon {baslangic_yonu:.1f} derece "
              f"({_hedef_i+1}. noktaya dogru).")
    if YON_KESTIRICI == "pencere":
        heading_estimator = WindowHeadingEstimator(baslangic_yonu, YON_PENCERE_M)
    else:
        heading_estimator = HeadingEstimator(baslangic_yonu, POS_HDG_MIN_DIST_M)

    # =====================================================================
    # BASLAMADAN ONCE TUS BEKLE
    # Rota gosterilir, bir tusa basilana kadar arac hareket ETMEZ.
    # ESC ile cikilir.
    # =====================================================================
    # Pencere HER ACILISTA AYNI, sabit yerde acilsin (arayuzun 1360x820'lik
    # penceresinin sagina) - varsayilan (WM'e gore rastgele) konum aray uzun
    # panelinin ustune biniyordu.
    cv2.namedWindow("Arac ve Rota")
    cv2.moveWindow("Arac ve Rota", 1370, 0)

    start_img = draw_route_map(waypoints, coords, img_w, img_h, pist_points)
    cv2.putText(start_img, "BASLAMAK ICIN BIR TUSA BASIN", (120, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
    cv2.putText(start_img, "(ESC: Iptal)", (330, 70),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (180, 180, 180), 1)
    cv2.imshow("Arac ve Rota", start_img)
    print("[INFO] Baslamak icin pencere aktifken bir tusa basin...")
    key = cv2.waitKey(0) & 0xFF
    if key == 27:
        print("[INFO] Kullanici baslatmadan cikti.")
        try:
            sock.loop_stop()
            sock.disconnect()
        except Exception:
            pass
        rk.kapat()
        cv2.destroyAllWindows()
        return

    karar_gunlugu.baslat()  # logs/gps_YYYYMMDD_HHMMSS.csv

    # UDP DUR dinleyicisi: bu porta HERHANGI bir mesaj gelirse arac durur
    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_sock.bind(("0.0.0.0", UDP_STOP_PORT))
    udp_sock.setblocking(False)
    print(f"[INFO] UDP DUR dinleyicisi hazir (port {UDP_STOP_PORT}).")

    engel_durum = EngelDurumSunucusu(ENGEL_DURUM_PORT).basla()
    serit_durum = SeritDurumSunucusu(SERIT_DURUM_PORT).basla()

    # C++ ZED engel gozlemcisini elle ayrica baslatmaya gerek kalmasin diye
    # main.py kendisi arka planda baslatir. Zaten calisiyorsa (orn. arayuzden
    # ayrica baslatilmis) port 5003 dolu bulunur ve IKINCI bir kopya
    # baslatilmaz - iki surec ayni porta BIRDEN baglanmaya calisirsa cakisir.
    _tabela_port_dolu = False
    _test_soket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    _test_soket.settimeout(0.3)
    try:
        _tabela_port_dolu = _test_soket.connect_ex(("127.0.0.1", 5003)) == 0
    finally:
        _test_soket.close()

    engel_zed_proc = None
    if ENGEL_KAPALI:
        print("[UYARI] ZED engel gozlemcisi KAPALI (OGACA_ENGEL_KAPALI=1): "
              "mesafe-tabanli engel durusu yok!")
    elif _tabela_port_dolu:
        print("[INFO] C++ ZED engel gozlemcisi zaten calisiyor gibi gorunuyor "
              "(port 5003 dolu) -> ikinci bir kopya baslatilmiyor.")
    else:
        engel_zed_proc = subprocess.Popen(
            [os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                "install", "nav2_dry_run_cpp", "lib", "nav2_dry_run_cpp",
                "zed_obstacle_observer",
            )],
            cwd=os.path.dirname(os.path.abspath(__file__)),
        )
        print(f"[INFO] C++ ZED engel gozlemcisi arka planda baslatildi "
              f"(pid {engel_zed_proc.pid}).")

    # Baslangic ekraninda beklerken gelen BAYAT fix'i tuket ki dongu
    # eski bir konumla ise baslamasin (ROS'ta yalnizca EN SON fix tutulur)
    rk.yeni_gps()

    # Kart protokolu: ileri komutunda 500+PWM, geri komutunda 300+PWM.
    # 600 ileri ve 400 geri motora ayni 100 PWM degerini verir.
    speed_forward = 600
    speed_reverse = 400
    geri_vites_aktif = False

    # =====================================================================
    # YAYIN THREAD'I
    # Ana kart 500 ms komut gormezse araci durduruyordu. Eskiden hiz sadece
    # basta 3 kez yollaniyor, sonra her dongude YALNIZ direksiyon gidiyordu;
    # GPS mesaji gecikince (recv_match timeout=1s) ya da bir olcum reddedilince
    # hicbir komut gitmiyor ve arac duruyordu. Artik hem hiz hem direksiyon
    # arka planda 10 Hz ile kesintisiz yayinlaniyor.
    # =====================================================================
    publisher_running = True
    # GUVENLIK: baslangic degeri DUR (500) olmali, speed_forward DEGIL.
    # publisher_loop() asagida HEMEN yayina baslar ama ana surus dongusu
    # henuz TEK BIR TUR bile donmedi. Ilk gercek deger ana dongunun ilk
    # turunde hesaplanir; bu nedenle ilk komut durus olmali.
    current_speed = 500
    current_steering = 1301

    def kilit_yaz():
        with open(GPS_KILIT_DOSYA, "w") as f:
            f.write(str(os.getpid()))

    def kilit_sil():
        if os.path.exists(GPS_KILIT_DOSYA):
            os.remove(GPS_KILIT_DOSYA)

    serit_kayip = {"mod": None}

    def serit_kayip_surusu(gps_kayip_s):
        """GPS gecersiz/bayatken: serit guvenilirse kisa sure yavas ve yalniz
        seritle devam, degilse DUR. Karari Rust surus_birlestir verir."""
        nonlocal current_speed, current_steering
        serit = serit_durum.son_durum()
        mod, pwm, hiz_carpani, _ = surus_birlestir(
            False, 1301.0, False, serit["offset"], serit["guven"], gps_kayip_s,
            SERIT_GUVEN_ESIK, SERIT_AGIRLIK_MAKS, SERIT_DUZELTME_MAKS_PX,
        )
        if geri_vites_aktif or mod != SURUS_SERIT:
            mod = SURUS_DUR
        if mod == SURUS_DUR:
            current_speed = 500
            current_steering = 1301
        else:
            current_steering = pwm
            current_speed = int(round(500 + (speed_forward - 500) * hiz_carpani))
        if serit_kayip["mod"] != mod:
            serit_kayip["mod"] = mod
            print(f"[SURUS] GPS yok ({gps_kayip_s:.1f} sn) -> {SURUS_MOD_ADI[mod]}")

    def publisher_loop():
        # DIKKAT: hiz ve direksiyon ARKA ARKAYA (aralıksiz) gonderilmemeli!
        # servo.ino her MQTT mesajinda hemen esp_now_send cagiriyor ve bu
        # fonksiyon asenkron; onceki gonderim bitmeden ikincisi cagrilirsa
        # ESP_ERR_ESPNOW_NO_MEM ile PAKET DUSUYOR. Ikisini pespese basinca
        # ikinci paket (direksiyon) sistematik olarak kayboluyordu: arac sabit
        # hizla gidiyor ama viraja gelince direksiyon hic donmuyordu.
        # Cozum: ikisini yariyar araliklarla SIRAYLA gonder.
        yari = PUB_INTERVAL / 2.0
        while publisher_running:
            _publish(sock, current_speed)
            time.sleep(yari)
            if not publisher_running:
                break
            _publish(sock, direksiyon_sn_donustur(current_steering))
            time.sleep(yari)

    kilit_yaz()
    atexit.register(kilit_sil)

    pub_thread = threading.Thread(target=publisher_loop, daemon=True)
    pub_thread.start()
    print("[INFO] Baslatildi, arac hareket ediyor (komut yayini 10 Hz). "
          "ogaca_surus_koprusu MQTT'ye yazmayi durduracak.")

    try:
        last_wp_i = len(waypoints) - 1
        finished = False        # rota tamamlandiysa True -> sonda ESC beklenir
        stopped_by_udp = False  # UDP DUR mesaji geldiyse True -> sonda ESC beklenir

        # --- GPS filtresi ve yon durumu ---
        kf = GpsKalman(max_jump_m=GPS_MAX_JUMP_M)
        current_lat = current_lon = current_heading = None
        last_good_t = time.time()
        last_warn_t = 0.0
        last_hdg_warn_t = 0.0
        last_mod_warn_t = 0.0
        rejected_total = 0
        hdg_kaynak = "-"

        # auto_avoidance_supervisor'un kendiliginden (uzak bir Nav2 hedefine
        # ihtiyac DUYMADAN, /scan'de engel gorunce) hesapladigi kacis rotasi:
        # alinir, waypoints'e YAZILIR, rota bitince orijinal (CSV) rotaya
        # GERI DONULUR - "rota tamamlandi" DEMEK DEGILDIR. Nav2'nin canli
        # STOPPING/PLANNING/NAVIGATING/BLOCKED durumu SADECE "engel var mi"
        # sorusu icin okunur, DUR KOMUTU URETMEK ICIN DEGIL.
        orijinal_waypoints = waypoints    # CSV'den yuklenen tam rota (referans, hic degismez)
        orijinal_last_wp_i = last_wp_i

        # Arayuz hedef degisikligi gps_log.csv'yi guncellerse rotayi
        # yeniden yuklemek icin dosya degisim bilgisi.
        try:
            route_mtime = os.path.getmtime(ROUTE_CSV)
        except OSError:
            route_mtime = 0.0
        route_kontrol_zamani = 0.0
        ROTA_DOSYASI_KONTROL_ARALIGI_S = 1.0
        nav2_rotada = False               # su an aktif `waypoints` nav2'nin rotasi mi
        son_nav2_route_id = None          # ayni nav2 rotasini tekrar tekrar almamak icin
        kacis_sayaci = 0                  # kacinci kacis rotasi (bilgi/log amacli)
        nav2_kapatma_zamani = None        # dolunca nav2_tam_kapat() cagrilir (gecikmeli kapatma)
        seride_donus_bitis = None         # orijinal rotaya yumusak gecis penceresi bitis zamani

        # Viraja girince/cikinca RSLidar SDK kapat/ac (bkz. lidar_kapat/
        # lidar_ac) - hizli DUZ/VIRAJ salinmasinda surucuyu surekli
        # oldurup baslatmamak icin kisa bir bekleme (cooldown) var.
        onceki_rota_duz = True
        son_lidar_toggle_t = 0.0
        LIDAR_TOGGLE_COOLDOWN_S = 2.0

        # Ekranin kosesinde gosterilecek son engel-durum bilgisi
        son_engel_sebep = None
        son_engel_zaman_wall = 0.0
        ENGEL_GOSTERIM_SURESI_S = 30.0   # DUR bitse de bu kadar sure kosede kalsin
        engel_dur_aktif = False

        # Filtre zaman tabani: fix.t (ROS callback'inde alinan time.monotonic).
        # Tek saat kullanildigi icin dt tutarli.

        while True:
            # --- UDP DUR kontrolu: mesaj geldiyse SORGUSUZ dur ---
            try:
                data, addr = udp_sock.recvfrom(1024)
                print(f"[INFO] UDP DUR mesaji alindi {addr}: {data!r} -> ARAC DURDURULUYOR!")
                current_steering = 1301
                current_speed = 500
                stopped_by_udp = True
                break
            except BlockingIOError:
                pass

            # --- Engel/tabela DUR-SERBEST kontrolu: C++ ZED gozlemcisi
            # (ayri surec) tabelayi gorup ZED ile dogruladiginda DUR
            # bildirir; burada sadece bu bayrak okunur ve arac durdurulur.
            # Nav2 kacis rotasi takip edilirken de kontrol edilir - guvenlik
            # onceligi manevradan yuksek. ---
            engel_durumu = engel_durum.son_durum()
            # Nav2 kacis manevrasi (nav2_rotada) SIRASINDA, sebep(ler) SADECE
            # surekli mesafe kontroluyse (yaya/tabela/isik KARISMAMISSA) bu
            # DUR yok sayilir - Nav2 zaten LiDAR ile engeli hesaba katarak
            # maneuvra yapiyor, engele yaklasmasi beklenen bir sey. Tabela
            # kaynakli herhangi bir sebep varsa (tek basina veya mesafeyle
            # birlikte) DUR HER ZAMAN gecerli kalir - guvenlik oncelikli.
            sebep_ham = engel_durumu.get("sebep") or ""
            dur_gerekli = dur_gerekli_mi(
                engel_durumu["durum"] == "DUR", sebep_ham,
                nav2_rotada or time.time() < kacis_sonrasi_bitis, engel_devre_disi,
            )
            if dur_gerekli:
                # DUR komutu HER SEYDEN once, ayri thread beklemeden uygulanir.
                current_steering = 1301
                current_speed = 500
                if not engel_dur_aktif:
                    engel_dur_aktif = True
                    # Nav2 ARTIK bu DUR'da kapatilmiyor. Nav2'yi tam kapatip
                    # yeniden acmak (pkill + "ros2 launch") gps_fix_odom_bridge'i
                    # de olduruyordu - o da TF'i yayinlayan node; nav2 olunce TF
                    # dondugu icin, DUR bitene kadar hala calisan ham LiDAR
                    # verisi RViz'de "kaymis/bozuk" gorunuyordu (donuk TF'e
                    # gore ciziliyordu) ve arayuzde nav2 adimi yanlislikla
                    # "hata -15" (SIGTERM) gosteriyordu. Onu terk etmeye GEREK
                    # YOK: main.py zaten DUR aktifken (asagidaki `continue`)
                    # YENI bir kacis rotasi ASLA almiyor, ve kacma manevrasi
                    # SIRASINDA gelen DUR waypoints/nav2_rotada'ya dokunmuyor -
                    # yani nav2 acik kalsa da gercek surusu ASLA etkilemiyor,
                    # sadece TF/lokalizasyon surekli dogru kalmis oluyor.
                    print(f"[UYARI] ENGEL DUR sinyali ({engel_durumu.get('sebep')}) "
                          "-> arac duruyor (nav2 acik kaliyor, TF/lokalizasyon "
                          "kesintisiz devam ediyor).")
                son_engel_sebep = engel_durumu.get("sebep")
                son_engel_zaman_wall = time.time()

                durum_img = np.zeros((img_h, img_w, 3), dtype=np.uint8)
                cv2.putText(durum_img, f"ENGEL DUR: {son_engel_sebep or '?'}",
                            (img_w // 2 - 220, img_h // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                cv2.imshow("Arac ve Rota", durum_img)
                rota_hud_yaz(durum_img)
                if (cv2.waitKey(20) & 0xFF) == 27:
                    stopped_by_udp = True
                    break
                continue
            elif engel_dur_aktif:
                engel_dur_aktif = False
                print("[INFO] ENGEL DUR sinyali kalkti -> surus devam ediyor.")

            # Rota dosyasi hedef secimi gibi bir arayuz islemiyle degismisse
            # guncel rotayi yukle. Nav2 kacis manevrasi sirasinda rota
            # degistirilmez.
            if not nav2_rotada:
                try:
                    yeni_mtime = os.path.getmtime(ROUTE_CSV)
                except OSError:
                    yeni_mtime = route_mtime
                if (yeni_mtime != route_mtime
                        and time.time() - route_kontrol_zamani > ROTA_DOSYASI_KONTROL_ARALIGI_S):
                    route_kontrol_zamani = time.time()
                    try:
                        yeni_waypoints = read_waypoints_csv(ROUTE_CSV)
                    except (FileNotFoundError, ValueError) as e:
                        print(f"[ROTA] {ROUTE_CSV} yeniden okunamadi, eski rotada kaliniyor: {e}")
                        yeni_waypoints = None
                    if yeni_waypoints and current_lat is not None and current_lon is not None:
                        yeni_idx, _ = find_closest_idx(yeni_waypoints, current_lat, current_lon, 0)
                        waypoints = yeni_waypoints
                        orijinal_waypoints = yeni_waypoints
                        idx = yeni_idx
                        last_wp_i = len(waypoints) - 1
                        orijinal_last_wp_i = last_wp_i
                        print(f"[ROTA] {ROUTE_CSV} disk uzerinde degismis, "
                              f"yeniden yuklendi ({len(waypoints)} nokta, "
                              f"baslangic index {idx}).")
                    route_mtime = yeni_mtime

            # --- auto_avoidance_supervisor'un kacis rotasi: SADECE gercek
            # bir engel varken al. Engel yokken (rk.engel_var_mi False) hic
            # kontrol edilmez - araç hep orijinal (CSV) rotada kalir.
            if not nav2_rotada and rk.engel_var_mi:
                escape_route_id, escape_noktalar = rk.escape_gps_path
                if (escape_route_id is not None and escape_route_id != son_nav2_route_id
                        and escape_noktalar and current_lat is not None
                        and current_heading is not None):
                    # NOT: rota_aynala() + rota_sonunu_yaklastir() sahada
                    # denendi ve GERI ALINDI - ikisi ust uste binince rota
                    # keskin/garip bir sekle donustu ("cok berbat ve keskin"
                    # sikayeti). Nav2'nin (artik REEDS_SHEPP ile) verdigi rota
                    # sadece rota_yumusat() ile (guvenli, kanitlanmis hareketli
                    # ortalama) kullaniliyor.
                    #
                    # NOT: rota_kirp(..., KACIS_MAKS_MESAFE_M) da sahada
                    # denendi ve GERI ALINDI - sabit 6m tahmini gercek engel
                    # mesafesini bilmeden atilmisti, gercekte engele varmadan
                    # rotayi kesip geri donmeye sebep oldu (tam istenenin
                    # tersi).
                    aday_waypoints = [(lat, lon, 0.0)
                                      for lat, lon in rota_sonunu_yaklastir(
                                          rota_yumusat(escape_noktalar),
                                          orijinal_waypoints)]

                    # coords (harita sinirlari) SADECE basta orijinal CSV
                    # rotasindan hesaplaniyordu (sabit) - genis kavisli kacis
                    # rotalari (ozellikle rota_aynala sonrasi) bu sinirlarin
                    # disina tastiginda o noktalar ekranda HIC gorunmuyordu
                    # ("bazen hic rota cizmiyor" sikayeti). Gerekirse sinirlar
                    # kacis rotasini da kapsayacak sekilde genisletilir.
                    kacis_lats = [p[0] for p in aday_waypoints]
                    kacis_lons = [p[1] for p in aday_waypoints]
                    if kacis_lats:
                        pay = 0.00005   # ~5m kenar payi
                        lat_min = min(lat_min, min(kacis_lats) - pay)
                        lat_max = max(lat_max, max(kacis_lats) + pay)
                        lon_min = min(lon_min, min(kacis_lons) - pay)
                        lon_max = max(lon_max, max(kacis_lons) + pay)
                        coords = (lat_min, lat_max, lon_min, lon_max)

                    # Sag/geri reddetme filtresi kaldirildi (sebep olup olmadigi
                    # belirsizdi, once bunsuz test edilecek) - Nav2 ne verirse
                    # dogrudan kabul ediliyor.
                    son_nav2_route_id = escape_route_id   # ayni rotayi tekrar tekrar degerlendirme
                    kacis_sayaci += 1

                    waypoints = aday_waypoints
                    last_wp_i = len(waypoints) - 1
                    idx = 0
                    nav2_rotada = True
                    # Tek seferlik: manevra BASLAMADAN Nav2/RViz2 TAMAMEN
                    # kapatilacak - manevranin kendisi navigation/main.py'nin yerel
                    # waypoint takibiyle Nav2'ye ihtiyac duymadan devam eder.
                    # Nav2'nin ayni engelde art arda NavigateToPose basarisiz/
                    # BLOCKED verdigi sahada gorulduyu icin (arac planlama
                    # sirasinda hic yavaslamiyor, kendi konumu "occupied"
                    # oluyor) ikinci bir denemeye guvenilmiyor. KAPATMA ANINDA
                    # DEGIL 2 sn GECIKMELI yapilir (asagida dongude kontrol
                    # edilir) - hemen kapatinca RViz2 rotayi gorsellestirmeye
                    # firsat bulamadan olduruluyordu ("rota cizmedi" sikayeti).
                    # Ilk kacista Nav2/RViz2 kapatilmiyor - sadece
                    # 2. kacistan itibaren (kacis_sayaci > 1) kapatma
                    # zamanlanir.
                    if kacis_sayaci > 1:
                        nav2_kapatma_zamani = time.time() + 2.0
                        print(f"[UYARI] NAV2 ROTASI ALINDI (route_id={escape_route_id}, "
                              f"{len(waypoints)} nokta, {kacis_sayaci}. kacis) -> "
                              "bu rota takip edilecek, Nav2/RViz2 2 sn sonra kapatilacak.")
                    else:
                        print(f"[UYARI] NAV2 ROTASI ALINDI (route_id={escape_route_id}, "
                              f"{len(waypoints)} nokta, {kacis_sayaci}. kacis) -> "
                              "bu rota takip edilecek, Nav2/RViz2 KAPATILMAYACAK "
                              f"(ilk kacis, {kacis_sayaci}.).")

            if nav2_kapatma_zamani is not None and time.time() >= nav2_kapatma_zamani:
                nav2_kapatma_zamani = None
                nav2_tam_kapat()

            # Nav2 kacis rotasi takip edilirken (donus) yon kaynaginin (COG)
            # dusuk hizda kaybolmamasi icin esik gecici olarak dusurulur.
            rk.cog_min_hiz = COG_MIN_SPEED_KACINMA if nav2_rotada else COG_MIN_SPEED

            # ROS'tan YENI bir fix var mi? (ayni olcum iki kez islenmez)
            fix = rk.yeni_gps()
            now = time.time()

            if fix is None:
                # Olcum yok: filtreyi ilerlet. Komut yayini thread'de devam
                # ettigi icin arac durmaz; ama uzun surerse guvenlik icin durur.
                kf.predict_to(time.monotonic())
                if now - last_good_t > GPS_STALE_S:
                    # GPS hic gelmiyor: serit guvenilirse kisa sure yavas
                    # seritle devam, degilse DUR (Rust surus_birlestir).
                    serit_kayip_surusu(now - last_good_t)
                # Pencere donmasin, ESC calissin diye olay dongusunu besle
                if (cv2.waitKey(20) & 0xFF) == 27:
                    current_steering = 1301
                    current_speed = 500
                    break
                continue

            raw_lat, raw_lon = fix.lat, fix.lon

            if not fix.fix_var:
                if now - last_warn_t > 1.0:
                    print("[WARN] GPS fix gecersiz, veri atlaniyor.")
                    last_warn_t = now
                serit_kayip_surusu(now - last_good_t)
                continue

            # --- KALMAN FILTRESI: sicramalari reddet, konumu yumusat ---
            # sigma dogrudan mavros kovaryansindan/fix tipinden geliyor
            res = kf.update(raw_lat, raw_lon, fix.t, fix.sigma)

            if res.reinitialized and kf.accepted_count > 1:
                print(f"[WARN] Ust uste red -> filtre son olcumle sifirlandi "
                      f"(sapma {res.jump_m:.2f}m).")
                last_good_t = now
            elif not res.accepted:
                rejected_total += 1
                if now - last_warn_t > 0.5:
                    print(f"[WARN] GPS sicramasi reddedildi: {res.reason} "
                          f"(toplam {rejected_total}). Tahminle devam ediliyor.")
                    last_warn_t = now
                if now - last_good_t > GPS_STALE_S:
                    # GPS uzun suredir yok: serit guvenilirse kisa sure yavas
                    # seritle devam, degilse DUR (Rust surus_birlestir karar verir).
                    serit_kayip_surusu(now - last_good_t)
            else:
                last_good_t = now
                hedef_hiz = speed_reverse if geri_vites_aktif else speed_forward
                if current_speed != hedef_hiz:
                    current_speed = hedef_hiz
                    yon_metni = "geri" if geri_vites_aktif else "ileri"
                    print(f"[INFO] GPS geri geldi -> arac {yon_metni} viteste devam ediyor.")

            # Kontrol ve cizim her zaman FILTRELENMIS konumla yapilir
            current_lat, current_lon = res.lat, res.lon

            # ---------------------------------------------------------------
            # YON (HEADING) - KONUM DEGISIMINDEN (sensore bagimsiz)
            # LIO-SAM/pusula, GPS-COG (Doppler) ve EKF (ArduPilot) hepsi
            # sahada eksen/ofset/donanim kaynakli ters yon uretti. Bunlarin
            # hicbirine guvenmek yerine yon DOGRUDAN iki filtrelenmis GPS
            # konumu arasindaki gercek yeryuzu yonunden (bearing_hesapla)
            # hesaplanir: onceki "yon referansi" noktasindan POS_HDG_MIN_DIST_M
            # kadar uzaklasilinca yon guncellenir, referans o noktaya tasinir.
            # ---------------------------------------------------------------
            # NOT: konum-tabanli yon gurultulu ama gercek rotanin 20-40 derece
            # GERISINDE kaliyor; ek yumusatma gecikmeyi buyutup viraji daha da
            # kacirtir.
            aktif_alpha = HEADING_ALPHA_KACINMA if nav2_rotada else HEADING_ALPHA
            filtered_heading, heading_source = heading_estimator.update(
                current_lat, current_lon, aktif_alpha
            )
            hdg_kaynak = {
                0: "baslangic-yonu",
                1: "konum",
                2: "son-bilinen",
            }.get(heading_source, "bilinmiyor")
            src_hdg = None if heading_source == 2 or baslangic_yonu is None and heading_source == 0 else filtered_heading
            # Hicbir yon kaynagi yoksa (konum hareketi + baslangic yonu yok) sahte 0
            # derece ile direksiyon KIRMA - son direksiyonu koru. Bu "bekleme"
            # degil; pratikte olusmaz cunku baslangic yonu hep var.
            if filtered_heading is None:
                if now - last_hdg_warn_t > 2.0:
                    print("[WARN] Hicbir yon kaynagi yok; direksiyon son degerinde tutuluyor.")
                    last_hdg_warn_t = now
                continue
            current_heading = filtered_heading

            # --- Bekleme noktalari (arayuzden "Bekleme noktasi ekle" ile
            # eklenen). Nav2 kacis rotasi TAKIP EDILIRKEN kontrol edilmez -
            # maneuvrayi bolmesin. ---
            if not nav2_rotada:
                bi = ilk_ulasilan_nokta(
                    bekleme_noktalari, bekleme_ziyaret,
                    (current_lat, current_lon), BEKLEME_ESIK_M,
                )
                if bi is not None:
                    b_lat, b_lon, b_saniye = bekleme_noktalari[bi]
                    bekleme_ziyaret[bi] = True
                    print(f"[UYARI] BEKLEME NOKTASI ({b_lat:.7f},{b_lon:.7f}) -> "
                          f"{b_saniye:g} sn bekleniyor.")
                    current_steering = 1301
                    current_speed = 500
                    bekleme_bitis = time.time() + b_saniye
                    while time.time() < bekleme_bitis:
                        # UDP DUR bekleme sirasinda da dinlenmeli - yoksa
                        # "SORGUSUZ durdurulur" guvence, bekleme suresi
                        # boyunca (dakikalarca surebilir) ertelenmis olur.
                        try:
                            data, addr = udp_sock.recvfrom(1024)
                            print(f"[INFO] UDP DUR mesaji alindi {addr}: {data!r} "
                                  "-> ARAC DURDURULUYOR!")
                            stopped_by_udp = True
                        except BlockingIOError:
                            pass
                        if (cv2.waitKey(20) & 0xFF) == 27:
                            stopped_by_udp = True
                        if stopped_by_udp:
                            break
                    if not stopped_by_udp:
                        print("[INFO] Bekleme bitti, surus devam ediyor.")
            if stopped_by_udp:
                break

            # --- Aksiyon noktalari (arayuzden "Aksiyon noktasi ekle" ile
            # eklenen ZED-engel/rslidar KAPAT-AC noktalari). Bekleme
            # noktalari gibi Nav2 kacis rotasi SIRASINDA kontrol edilmez. ---
            if not nav2_rotada:
                ai = ilk_ulasilan_nokta(
                    aksiyon_noktalari, aksiyon_ziyaret,
                    (current_lat, current_lon), AKSIYON_ESIK_M,
                )
                if ai is None:
                    for _k, (_la, _lo, _t) in enumerate(aksiyon_noktalari):
                        if aksiyon_ziyaret[_k]:
                            continue
                        _d = haversine(current_lat, current_lon, _la, _lo)
                        aksiyon_en_yakin[_k] = min(aksiyon_en_yakin[_k], _d)
                        if (aksiyon_en_yakin[_k] <= AKSIYON_YAKIN_GECIS_M
                                and _d > aksiyon_en_yakin[_k] + 0.5):
                            ai = _k
                            break
                if ai is not None:
                    a_lat, a_lon, a_tur = aksiyon_noktalari[ai]
                    aksiyon_ziyaret[ai] = True
                    if a_tur == "engel_kapat":
                        engel_devre_disi = True
                        print(f"[AKSIYON] ({a_lat:.7f},{a_lon:.7f}) -> ENGEL KAPAT "
                              "(mesafe-tabanli ENGEL DUR'lar bu noktadan sonra yoksayilir).")
                    elif a_tur == "engel_ac":
                        engel_devre_disi = ENGEL_KAPALI
                        print(f"[AKSIYON] ({a_lat:.7f},{a_lon:.7f}) -> ENGEL AC.")
                    elif a_tur == "lidar_kapat":
                        lidar_manuel_kontrol = True
                        lidar_kapat()
                        print(f"[AKSIYON] ({a_lat:.7f},{a_lon:.7f}) -> LIDAR KAPAT "
                              "(otomatik duz/viraj toggle'i devre disi).")
                    elif a_tur == "lidar_ac":
                        lidar_manuel_kontrol = False
                        lidar_ac()
                        print(f"[AKSIYON] ({a_lat:.7f},{a_lon:.7f}) -> LIDAR AC "
                              "(otomatik duz/viraj toggle'i geri devrede).")
                    elif a_tur == "geri_vites":
                        geri_vites_aktif = True
                        current_speed = speed_reverse
                        print(f"[AKSIYON] ({a_lat:.7f},{a_lon:.7f}) -> GERI VITES "
                              f"(SN{speed_reverse:04d}); İleri vites noktasına kadar etkin.")
                    elif a_tur == "ileri_vites":
                        geri_vites_aktif = False
                        current_speed = speed_forward
                        print(f"[AKSIYON] ({a_lat:.7f},{a_lon:.7f}) -> ILERI VITES "
                              f"(SN{speed_forward:04d}).")
                    else:
                        print(f"[AKSIYON] ({a_lat:.7f},{a_lon:.7f}) -> bilinmeyen tur {a_tur!r}, yoksayildi.")

            if nav2_rotada:
                aktif_lookahead = NAV2_LOOKAHEAD_M
            elif seride_donus_bitis is not None and time.time() < seride_donus_bitis:
                aktif_lookahead = SERIDE_DONUS_LOOKAHEAD_M
            else:
                seride_donus_bitis = None
                aktif_lookahead = LOOKAHEAD_M
            (idx, cross_track, target_idx, dist, rota_duz_hesap,
             finish_dist) = route_follow_step(
                waypoints, current_lat, current_lon, idx, aktif_lookahead,
                ROTA_VIRAJ_ILERI_BAKIS_M, ROTA_VIRAJ_ESIK_DERECE,
            )

            # SERIT-ZED modu/guveni: ekranda GOSTERMEK ve asagidaki
            # direksiyon karisimida KULLANMAK icin TEK yerde hesaplanir -
            # "hangi anda hangi sistem soz sahibiydi" sorusu boylece hem
            # canli ekranda hem karar_gunlugu logunda AYNI degerle cevaplanir.
            rota_duz_log = not nav2_rotada and rota_duz_hesap
            # "lidar_kapat" aksiyon noktasindan gecildiyse (lidar_manuel_kontrol)
            # OTOMATIK duz/viraj toggle'i devreden cikar - "lidar_ac" noktasina
            # kadar lidar KAPALI kalir, otomatik mantik onu geri ACAMAZ.
            if (not lidar_manuel_kontrol and rota_duz_log != onceki_rota_duz
                    and (time.time() - son_lidar_toggle_t) > LIDAR_TOGGLE_COOLDOWN_S):
                if rota_duz_log:
                    lidar_ac()
                else:
                    lidar_kapat()
                son_lidar_toggle_t = time.time()
                onceki_rota_duz = rota_duz_log
            serit_offset_log = serit_guven_log = serit_agirlik_log = None
            if rota_duz_log:
                serit_simdi = serit_durum.son_durum()
                serit_offset_log = serit_simdi["offset"]
                serit_guven_log = serit_simdi["guven"]
                if serit_guven_log >= SERIT_GUVEN_ESIK:
                    serit_agirlik_log = min(SERIT_AGIRLIK_MAKS, serit_guven_log)

            # Rust yukarida rota hedefini ve mesafeleri tek geciste hesaplar.
            target_lat, target_lon, _ = waypoints[target_idx]
            # Kacis rotasinin (nav2_rotada) SON birkac noktasi, hedefi TAM
            # tetiklenme yonuyle bitirmeye zorlanan Nav2 planlayicisinin
            # keskin/ani donus yapabildigi kisim - araç oraya HIC girmeden,
            # son 5 noktaya gelmeden orijinal GPS rotasina donulur. Normal
            # (nav2_rotada olmayan) misyon bitisi bundan ETKILENMEZ, o hala
            # eski siki esikle (son 2 nokta + FINISH_DIST) calisir.
            kacis_bitis_esigi = max(0, last_wp_i - 9)
            rota_bitiyor = (
                (nav2_rotada and idx >= kacis_bitis_esigi)
                or (not nav2_rotada and idx >= last_wp_i - 2 and finish_dist < FINISH_DIST)
            )
            if rota_bitiyor:
                if nav2_rotada:
                    # Nav2 rotasi bitti - MISYON BITMEDI, orijinal GPS
                    # rotasina en yakin noktadan geri donulur. Nav2'ye de
                    # "bitti" denir ki bir sonraki engel icin temiz baslasin.
                    waypoints = orijinal_waypoints
                    last_wp_i = orijinal_last_wp_i
                    idx, _ = find_closest_idx(waypoints, current_lat, current_lon, 0,
                                              search_window=len(waypoints))
                    nav2_rotada = False
                    kacis_sonrasi_bitis = time.time() + KACIS_SONRASI_DUR_YOKSAY_S
                    seride_donus_bitis = time.time() + SERIDE_DONUS_SURE_S
                    # Nav2/RViz2 zaten rota ALINIR ALINMAZ kapatilmisti
                    # (yukarida) - tekrar kapatmaya/reset istegi gondermeye
                    # gerek yok, Nav2 zaten olu.
                    print(f"[INFO] {kacis_sayaci}. kacis rotasi tamamlandi -> orijinal GPS "
                          "rotasina donuluyor (Nav2/RViz2 zaten kapaliydi, GPS surus devam ediyor).")
                else:
                    print("[INFO] Rota tamamlandi. Direksiyon ortalaniyor, arac duruyor.")
                    current_steering = 1301
                    current_speed = 500
                    finished = True
                    break

            # --- Cizim --- (waypoints kacis rotasi alinca yerinde degisir,
            # bu yuzden nav2 rotasi ayrica cizilmez - ayni sari cizgi odur)
            img = draw_route_map(waypoints, coords, img_w, img_h, pist_points)

            car_x, car_y = latlon_to_xy(current_lat, current_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
            tgt_x, tgt_y = latlon_to_xy(target_lat, target_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)

            cv2.circle(img, (car_x, car_y), 8, (0, 0, 255), -1)
            cv2.circle(img, (tgt_x, tgt_y), 8, (0, 255, 0), 2)

            # Ham GPS (mavi): filtrelenmisten ayrilirsa sicrama var demektir
            rx, ry = latlon_to_xy(raw_lat, raw_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
            cv2.circle(img, (rx, ry), 3, (255, 160, 0), -1)

            # Kullanilan yon (kirmizi ok)
            heading_len = 30
            hx, hy = heading_pixel_endpoint(car_x, car_y, current_heading, heading_len)
            cv2.line(img, (car_x, car_y), (hx, hy), (0, 0, 255), 2)

            cog_txt = f"{res.course:.0f}" if res.course is not None else "-"
            cv2.putText(img, f"konum {current_lat:.7f}, {current_lon:.7f}",
                        (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
            cv2.putText(img, f"yon {current_heading:.0f} ({hdg_kaynak})  direkrota {cog_txt}",
                        (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
            if not baglanti["acik"]:
                cv2.putText(img, "MQTT BAGLANTISI YOK", (10, img_h - 65),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            mod_txt = geri["mod"] if geri["mod"] else "?"
            cv2.putText(img, f"hiz {res.speed:.1f}m/s  komut {current_speed}/{current_steering}  "
                             f"red {rejected_total}  kart-modu {mod_txt}",
                        (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
            if geri["mod"] is not None and geri["mod"] != "otonom":
                cv2.putText(img, f"ANA KART '{geri['mod'].upper()}' MODUNDA - KOMUTLAR UYGULANMIYOR",
                            (10, img_h - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            if src_hdg is None:
                cv2.putText(img, "YON KAYNAGI YOK", (10, img_h - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
            if nav2_rotada:
                cv2.putText(img, f"MOD: LIDAR/NAV2 KACIS ROTASI ({kacis_sayaci}. ENGEL, "
                                 "GPS rota gecici birakildi)", (10, 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 140, 255), 2)
            elif not rota_duz_log:
                cv2.putText(img, "MOD: SADECE GPS (viraj/kacis rotasi)", (10, 80),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)
            elif serit_agirlik_log is not None:
                cv2.putText(img,
                            f"MOD: GPS+SERIT (agirlik {serit_agirlik_log:.2f}, "
                            f"guven {serit_guven_log:.2f}, offset {serit_offset_log:+.2f})",
                            (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 220, 0), 2)
            else:
                guven_txt = f"{serit_guven_log:.2f}" if serit_guven_log is not None else "veri yok"
                cv2.putText(img, f"MOD: SADECE GPS (serit guveni dusuk: {guven_txt})",
                            (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 165, 255), 2)
            if son_engel_sebep and time.time() - son_engel_zaman_wall < ENGEL_GOSTERIM_SURESI_S:
                onceki_sn = time.time() - son_engel_zaman_wall
                cv2.putText(img, f"tabela/engel: {son_engel_sebep} ({onceki_sn:0.0f} sn once)",
                            (10, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1)

            cv2.imshow("Arac ve Rota", img)
            rota_hud_yaz(img)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                current_steering = 1301
                current_speed = 500
                break

            if DIREKSIYON_YONTEMI == "pure_pursuit":
                steering = pure_pursuit_direksiyon(
                    current_lat, current_lon, current_heading, target_lat, target_lon,
                    DINGIL_MESAFESI_M, TEKER_ACISI_MAKS_DEG, STEER_MAX_DEVIATION,
                )
            else:
                steering = calculate_steering_smooth(
                    current_lat, current_lon, current_heading, target_lat, target_lon,
                    STEER_MAX_ANGLE, STEER_MAX_DEVIATION, STEER_DEADBAND_DEG,
                )

            # GPS gecerli: duz yolda GPS+serit, virajda yalniz GPS (Rust).
            _mod, nihai_sn, _hiz, _agirlik = surus_birlestir(
                True, steering, not rota_duz_log,
                serit_offset_log or 0.0, serit_guven_log or 0.0, 0.0,
                SERIT_GUVEN_ESIK, SERIT_AGIRLIK_MAKS, SERIT_DUZELTME_MAKS_PX,
            )
            steering = float(nihai_sn)

            # NOT: Buraya direksiyon yumusatmasi KOYMA. Sahada komut zaten
            # tutarli sekilde tam kilitteydi (23 karenin 19'u 1401) ve arac
            # yine donmedi; yumusatma donme yetkisini azaltip durumu kotulestirir.
            current_steering = nihai_sn

            # NOT: Nav2 STOPPING/PLANNING penceresinde araci durdurma denendi
            # ve GERI ALINDI - "durmamasi lazim" istegi acik, arac Nav2 rota
            # uretene kadar duraksamadan devam eder.

            karar_gunlugu.yaz(
                timestamp_ms=int(time.time() * 1000),
                lat=current_lat,
                lon=current_lon,
                heading=current_heading,
                hiz=current_speed,
                hedef_idx=target_idx,
                xte=cross_track,
                yon_kaynak=hdg_kaynak,
                gps_pwm=steering,
                mod=geri["mod"] or "?",
                nihai_SN=nihai_sn,
                rota_duz=rota_duz_log,
                serit_offset=serit_offset_log,
                serit_guven=serit_guven_log,
                serit_agirlik=serit_agirlik_log,
            )


            # Ana kart otonom modda degilse komutlarimiz UYGULANMIYOR demektir.
            if geri["mod"] is not None and geri["mod"] != "otonom":
                if now - last_mod_warn_t > 2.0:
                    print(f"[UYARI] Ana kart '{geri['mod']}' modunda! Direksiyon/hiz "
                          f"komutlari UYGULANMIYOR. Araci otonom moda al.")
                    last_mod_warn_t = now
            elif geri["mod"] is None and now - last_mod_warn_t > 10.0:
                print("[WARN] Ana karttan mod geri bildirimi gelmiyor "
                      f"({MQTT_GB_MOD_TOPIC}); komutlarin uygulanip uygulanmadigi bilinmiyor.")
                last_mod_warn_t = now

            print(f"[DEBUG] Konum: ({current_lat:.7f},{current_lon:.7f}), "
                  f"Heading: {current_heading:.1f} [{hdg_kaynak}], "
                  f"Idx: {idx}, Hedef idx: {target_idx}, "
                  f"RotayaUzaklik: {cross_track:.2f}m, "
                  f"HedefeUzaklik: {dist:.2f}m, Direksiyon: {steering}")

            # Karar verilerini sözlük (dict) yapıp JSON string'e çeviriyoruz
            telemetri_verisi = {
                "timestamp_ms": int(time.time() * 1000),
                "lat": current_lat,
                "lon": current_lon,
                "heading": current_heading,
                "hiz": current_speed,
                "hedef_idx": target_idx,
                "xte": cross_track,
                "yon_kaynak": hdg_kaynak,
                "gps_pwm": steering,
                "mod": geri["mod"] or "?",
                "nihai_SN": nihai_sn,
            }

            try:
                # Karşıdaki LLM Dinleyici bilgisayarına UDP paketini gönder
                packet_data = json.dumps(telemetri_verisi).encode('utf-8')
                llm_udp_sock.sendto(packet_data, (UDP_LLM_IP, UDP_LLM_PORT))
            except Exception as e:
                print(f"[WARN] LLM Dinleyicisine UDP gönderim hatası: {e}")

        # Rota bittiyse pencereyi hemen kapatma:
        # "ROTA TAMAMLANDI" goster ve ESC'ye basilana kadar bekle
        if finished:
            end_img = draw_route_map(waypoints, coords, img_w, img_h, pist_points)
            cv2.putText(end_img, "ROTA TAMAMLANDI", (200, img_h // 2 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.3, (0, 255, 0), 3)
            cv2.putText(end_img, "(Cikmak icin ESC'ye basin)", (250, img_h // 2 + 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
            rota_hud_yaz(end_img)
            while True:
                cv2.imshow("Arac ve Rota", end_img)
                if (cv2.waitKey(50) & 0xFF) == 27:
                    break

        # UDP DUR ile durdurulduysa da pencereyi hemen kapatma:
        # "ARAC DURDURULDU" goster ve ESC'ye basilana kadar bekle
        if stopped_by_udp:
            stop_img = draw_route_map(waypoints, coords, img_w, img_h, pist_points)
            cv2.putText(stop_img, "ARAC DUR ALGILANDI", (140, img_h // 2 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 255), 3)
            cv2.putText(stop_img, "(Cikmak icin ESC'ye basin)", (250, img_h // 2 + 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
            rota_hud_yaz(stop_img)
            while True:
                cv2.imshow("Arac ve Rota", stop_img)
                if (cv2.waitKey(50) & 0xFF) == 27:
                    break

    except KeyboardInterrupt:
        print("[INFO] Program kullanici tarafindan durduruldu.")

    finally:
        if os.path.exists(GPS_KILIT_DOSYA):
            try:
                os.remove(GPS_KILIT_DOSYA)
            except OSError:
                pass
        # Cikarken direksiyonu ortala ve DUR komutunu yolla
        current_steering = 1301
        current_speed = 500
        publisher_running = False
        try:
            pub_thread.join(timeout=1)
        except Exception:
            pass
        send_steering(sock, 1301)
        send_speed(sock, 500)
        time.sleep(0.2)   # MQTT kuyrugu bosalsin, sonra baglantiyi kapat
        karar_gunlugu.kapat()
        udp_sock.close()
        llm_udp_sock.close()
        engel_durum.kapat()
        if engel_zed_proc is not None and engel_zed_proc.poll() is None:
            engel_zed_proc.terminate()
            try:
                engel_zed_proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                engel_zed_proc.kill()
        try:
            sock.loop_stop()
            sock.disconnect()
        except Exception:
            pass
        try:
            rk.kapat()
        except Exception:
            pass
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
