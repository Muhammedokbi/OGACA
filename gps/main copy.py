import atexit
import os
import socket
import subprocess
import csv
import math
import time
import random
import threading
import cv2
import numpy as np
import paho.mqtt.client as mqtt

import json
import karar_gunlugu
from gps_filter import GpsKalman, smooth_heading, LocalFrame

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

# guvenlik_kapisi: rslidar_sdk'nin HAM nokta bulutundan (Nav2/LIO-SAM/TF
# GEREKMEZ) bagimsiz e-stop. main.py ile birlikte otomatik baslatilir; tek
# on kosul rslidar_sdk'nin (lidar SDK) zaten calisiyor olmasi.
# NOT: gps/ klasoru MERVE workspace'inin ICINDE DEGIL (Desktop/gps), bu
# yuzden "bir ust dizin" varsayimi calismiyordu -> guvenlik_kapisi hic
# baslamiyor, engel algilama sessizce devre disi kaliyordu. Gercek ROS2
# workspace'i sabit olarak burada belirtiliyor.
_WORKSPACE_ROOT = "/home/lagaca/MERVE"
GUVENLIK_PARAMS_YAML = os.path.join(_WORKSPACE_ROOT, "src", "nav2_dry_run", "config", "guvenlik.yaml")
# 'ros2 run nav2_dry_run ...' bu overlay sourcelanmadan paketi BULAMAZ ve
# sessizce basarisiz olur (~/.bashrc sadece /opt/ros/jazzy/setup.bash'i
# sourcluyor, workspace overlay'ini DEGIL). Bu yuzden alt process kendi
# icinde ayrica sourcluyor - ana process'in kendi ortamini degistirmeden.
_WORKSPACE_INSTALL_SETUP = os.path.join(_WORKSPACE_ROOT, "install", "setup.bash")
GUVENLIK_HORIZON_M = 5.0   # guvenlik.yaml -> horizon_m ile AYNI TUTULMALI (harita gorsellestirmesi icin)
# Sahada 1.80m yetersizdi: arac engelin (gorulen govdesinin, koselerinin
# degil) ON noktasindan itibaren olculen bu mesafeye ulasinca hemen SAGA
# donmeye basliyor, ama engelin/duvarin ARKA kosesi hala yanindayken bu
# donus ona CARPIYORDU. 3.0'a cikarilmisti (guvenli), sonra "daha erken
# manevra yapsin" istendigi icin 2.0'a dusuruldu. Ama 2.0 sahada donusu
# HALA engele/duvara cok yakinken baslatiyor -> SAGA donus keskin/sert
# oluyordu (yumusak giremiyordu). 3.0'a GERI ALINDI (belgelenmis guvenli deger).
GUVENLIK_GECIS_ILERI_M = 3.0   # engelin bu kadar ilerisine gecince SAG seride donulur (algilama esiginden BAGIMSIZ)

# SAG seride donunce, henuz gecilen AYNI engel/duvar sensorde bir sure daha
# gorunebilir - bu sinyalle HEMEN yeni bir kacinma tetiklenirse (ayni engel
# icin ikinci kez SOL'a gecmeye calisir) sahada duvara carpmaya sebep oldu.
# Donusten sonra bu sure boyunca yeni GUVENLIK engeli YOK SAYILIR.
GUVENLIK_SOGUMA_S = 3.0

# Bu dosya var oldugu ve icindeki PID yasadigi surece merve_surus_koprusu
# (C++ Nav2 koprusu) ayni MQTT_SURUS_TOPIC'e YAZMAZ. Ikisi ayni anda
# calisirsa (GPS + kopru) komutlar cakisiyordu (500 vs 675); bu kilit GPS'e
# oncelik veriyor.
GPS_KILIT_DOSYA = "/tmp/merve_gps_otonom.lock"

# ANA KART GUVENLIK ZAMAN ASIMI:
# Robotaksi_2025_mDNS_11x1.ino icinde ESP_NOW_KOMUT_ZAMAN_ASIMI_MS = 1000.
# 1000 ms boyunca YENI bir SN komutu gelmezse kart car_off() cagirip araci
# durduruyor. Bu yuzden komutlar ARKA PLANDA sabit hizla yayinlanmali;
# GPS mesaji gecikirse/reddedilirse bile yayin kesilmemeli.
PUB_INTERVAL = 0.1              # saniye (10 Hz) - zaman asiminin cok altinda

# --- GPS filtre ayarlari ---
GPS_MAX_JUMP_M = 2.5            # tahminden bu kadar uzaga atlayan olcum reddedilir
GPS_STALE_S = 2.0               # bu sure gecerli GPS yoksa arac guvenlik icin durur

# Nav2 engelden kacinma bitince GPS rotaya donerken normalde "double ackerman"
# (1201-1401, on+arka BIRLIKTE, arka ters yonde) kullanilir. Bu, kacinmadan
# hemen sonra arka tekeri de agresifce cevirip savurma yapiyordu. Bu yuzden
# kacinma bitince ON_DUZELTME_SURE_S kadar SADECE ON direksiyon (0-200,
# arka sabit/merkezde kalir) ile duzeltilir, sonra normal moda donulur.
ON_DUZELTME_SURE_S = 3.0

# --- Yon (heading) ayarlari ---
COG_MIN_SPEED = 0.4             # m/s, bu hizin ustunde COG guvenilir sayilir
                                # (arac ~0.8 m/s gidiyor; esik yuksek olursa yon kaynagi surekli kaybolur)

# Kacinma/donus sirasinda double ackerman ile arac neredeyse YERINDE
# donebiliyor (cok dar donus yaricapi) - GPS hizi COG_MIN_SPEED'in altina
# dusunce yon DONUYOR (bkz. asagidaki src_hdg secimi: "DURAN ARAC DONMEZ"),
# direksiyon hep AYNI (artik guncellenmeyen) komutu tekrarlayip arac
# yerinde donmeye devam ediyordu (sahada gozlemlendi). Bu DAR pencerede
# (serit=="SOL" veya donus_gecisinde) daha DUSUK bir esik kullanilir ki
# yon yavas donuslerde de guncellenmeye devam etsin. Normal surus DISINDA
# hicbir zaman kullanilmaz - o eski "duran aracta yon sicradi" hatasinin
# gorulduguu senaryo bu degildi.
COG_MIN_SPEED_KACINMA = 0.15    # m/s, SADECE kacinma/donus sirasinda kullanilir
HEADING_ALPHA = 0.2             # yon yumusatma katsayisi (0.4 -> 0.2: konum/pusula gurultusune
                                # daha yavas tepki, direksiyon daha az savruluyor)

# --- Direksiyon agresifligi (duz yolda savrulma olursa buradan ayarla) ---
# STEER_MAX_ANGLE: bu aci farkinda direksiyon tam kilide gider.
#   kucuk (18) = cok agresif, gurultuye savrulur
#   buyuk (35) = yumusak, viraji genis alir
# LOOKAHEAD_M ile birlikte calisir: lookahead'i buyutmek de savrulmayi azaltir.
STEER_MAX_ANGLE = 35

# STEER_DEADBAND_DEG: hedef yon farki bu acinin altindaysa direksiyon
# ortalanir (1301), kucuk GPS/pusula gurultusu direksiyonu kirmaz.
STEER_DEADBAND_DEG = 5

# STEER_MAX_DEVIATION: direksiyon komutu merkezden (1301) bu kadar sapabilir.
# Tam kilit +-100'dur; +-80 ile direksiyon hicbir zaman uca kadar kirilmaz.
STEER_MAX_DEVIATION = 80

# SOL->SAG DONUS icin AYRI (daha yumusak) direksiyon kazanci.
# DONUS_LOOKAHEAD_M'i (2.75 -> 4.0) buyutmek hedefe olan ACI farkini
# azaltti ama sahada donus HALA keskin hissettirdi (arac line'a basmadi,
# pozisyon iyi, ama direksiyon komutu yine de neredeyse tam sapmaya
# gidiyordu): SOL seritten donerken arac heniz rota yonune tam donmemis
# oluyor, bu yuzden aci farki (diff) STEER_MAX_ANGLE'i (35) hala kolayca
# asip direksiyonu satüre ediyor. Bu iki deger SADECE donus_gecisinde
# penceresinde kullanilir - normal surusu/GIRIS (SAG->SOL) manevrasini
# ETKILEMEZ (STEER_MAX_ANGLE=18 agresifligi orada hala gerekli olabilir).
STEER_MAX_ANGLE_DONUS = 55        # ayni aci farki icin daha az sert tepki
STEER_MAX_DEVIATION_DONUS = 50    # direksiyon fiziksel olarak da daha az kirilsin

# --- KAYNAKLAR: her sey ROS2 uzerinden ---
# LIO-SAM / pusula fuzyonu kaldirildi. Yon SADECE GPS gidis yonunden (COG)
# geliyor: mavcros'un gps_vel (Doppler) topic'inden hesapladigi gercek
# hareket yonu. Arac dururken COG gecersiz olur, bu durumda son bilinen
# yon korunur (bkz. ana donguddeki src_hdg secimi).
# GPS ROS'tan aliniyor: mavros /dev/ttyACM0'i tuttugu icin pymavlink ile
# ayni portu acmak mumkun degil.
#   konum : /mavros/global_position/raw/fix
#   hiz   : /mavros/global_position/raw/gps_vel   (COG bundan gelir, Doppler)

def haversine(lat1, lon1, lat2, lon2):
    R = 6371000
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lambda = math.radians(lon2 - lon1)
    a = math.sin(d_phi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(d_lambda/2)**2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
    return R * c

def latlon_metre_ofset(lat, lon, dogu_m, kuzey_m):
    """lat/lon'dan doguya/kuzeye (metre) kaydirilmis yeni lat/lon.
    Kisa mesafeler (birkac metre, guvenlik katmani gorsellestirmesi) icin
    duz-dunya yaklasimi yeterlidir."""
    R = 6371000.0
    dlat = kuzey_m / R
    dlon = dogu_m / (R * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


def govde_noktasi_latlon(lat, lon, heading_deg, x_on_m, y_sol_m):
    """Arac govde cercevesindeki bir noktayi (x=on, y=sol; guvenlik_kapisi
    ile AYNI kural) GPS lat/lon'a cevirir. heading_deg: pusula acisi,
    kuzeyden saat yonunde (main.py'nin current_heading'i ile ayni)."""
    h = math.radians(heading_deg)
    dogu = x_on_m * math.sin(h) - y_sol_m * math.cos(h)
    kuzey = x_on_m * math.cos(h) + y_sol_m * math.sin(h)
    return latlon_metre_ofset(lat, lon, dogu, kuzey)


def read_waypoints(csv_path):
    """Iki formati da destekler:
    - QGIS'ten duzenlenmis CSV: lat,lon            (2 sutun)
    - Eski gps_log.csv: timestamp,lat,lon,alt,hdg  (5 sutun)
    Bozuk satirlar (0,0 gibi) otomatik atlanir."""
    waypoints = []
    with open(csv_path, newline='') as csvfile:
        reader = csv.reader(csvfile)
        next(reader)  # baslik satiri
        for row in reader:
            try:
                if len(row) >= 5:
                    lat, lon, heading = float(row[1]), float(row[2]), float(row[4])
                else:
                    lat, lon = float(row[0]), float(row[1])
                    heading = 0.0  # QGIS CSV'sinde heading yok; kullanilmiyor zaten
                # 0,0 veya sacma koordinatlari ele (pist Zonguldak civari)
                if abs(lat) < 1.0 or abs(lon) < 1.0:
                    continue
                waypoints.append((lat, lon, heading))
            except (ValueError, IndexError):
                pass
    return waypoints

def calculate_steering_smooth(current_lat, current_lon, current_heading, target_lat, target_lon,
                               max_angle=STEER_MAX_ANGLE, max_deviation=STEER_MAX_DEVIATION):
    y = math.sin(math.radians(target_lon - current_lon)) * math.cos(math.radians(target_lat))
    x = math.cos(math.radians(current_lat)) * math.sin(math.radians(target_lat)) - \
        math.sin(math.radians(current_lat)) * math.cos(math.radians(target_lat)) * math.cos(math.radians(target_lon - current_lon))
    target_bearing = (math.degrees(math.atan2(y, x)) + 360) % 360

    diff = target_bearing - current_heading
    if diff > 180:
        diff -= 360
    if diff < -180:
        diff += 360

    if abs(diff) < STEER_DEADBAND_DEG:
        return 1301

    # Bu acidan buyuk fark = TAM KILIT. Kucultmek daha agresif, buyutmek daha
    # yumusak yapar. 18 cok agresifti: duz yolda +-10 derecelik yon gurultusu
    # bile direksiyonu %55 kirdirip araci saga sola savuruyordu.
    # (max_angle/max_deviation caginin donus_gecisinde penceresinde daha
    # yumusak STEER_MAX_ANGLE_DONUS/STEER_MAX_DEVIATION_DONUS ile
    # gecilebilir - bkz. main() icindeki cagri.)
    angle_ratio = max(-1, min(1, diff / max_angle))
    # Direksiyon araligi 1201 - 1401 (Merkez 1301), ama max_deviation
    # ile uca kadar kirilmasi engellenir.
    steering_val = int(1301 + angle_ratio * max_deviation)
    return max(1301 - max_deviation, min(1301 + max_deviation, steering_val))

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

def send_steering(sock, steering):
    if abs(steering - 1301) < 2:
        steering += random.choice([-1, 0, 1])
        steering = max(1201, min(1401, steering))
    _publish(sock, steering)
    time.sleep(0.05)
    return steering  # karar_gunlugu icin: gercekten gonderilen nihai SN degeri

def send_speed(sock, speed):
    _publish(sock, speed)
    time.sleep(0.05)

MAP_MARGIN = 40  # haritanin kenarlardan bosluk payi (piksel)

def latlon_to_xy(lat, lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h):
    """Lat/lon -> ekran pikseli. QGIS'teki gibi en-boy orani KORUNUR:
    enlem/boylam metre karsiliklari cos(lat) ile duzeltilir, pist
    deforme olmadan ekrana sigdirilir ve ortalanir."""
    lat_mid = math.radians((lat_min + lat_max) / 2)
    # 1 derece boylam, cos(enlem) kadar kisadir
    span_x = (lon_max - lon_min) * math.cos(lat_mid)
    span_y = (lat_max - lat_min)
    if span_x <= 0: span_x = 1e-9
    if span_y <= 0: span_y = 1e-9

    avail_w = img_w - 2 * MAP_MARGIN
    avail_h = img_h - 2 * MAP_MARGIN
    scale = min(avail_w / span_x, avail_h / span_y)  # ayni olcek -> oran korunur

    # ortalamak icin ofset
    off_x = (img_w - span_x * scale) / 2
    off_y = (img_h - span_y * scale) / 2

    x = int(off_x + (lon - lon_min) * math.cos(lat_mid) * scale)
    y = int(off_y + (lat_max - lat) * scale)
    return x, y

def bearing_hesapla(lat1, lon1, lat2, lon2):
    """1. noktadan 2. noktaya bakis yonu (derece, kuzeyden saat yonunde)."""
    y = math.sin(math.radians(lon2 - lon1)) * math.cos(math.radians(lat2))
    x = (math.cos(math.radians(lat1)) * math.sin(math.radians(lat2))
         - math.sin(math.radians(lat1)) * math.cos(math.radians(lat2))
           * math.cos(math.radians(lon2 - lon1)))
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def find_closest_idx(waypoints, lat, lon, start_idx, search_window=200):
    """Aracin rotadaki en yakin noktasini bulur.
    Sadece start_idx'ten ileriye bakar, boylece rota geriye sarmaz."""
    end = min(start_idx + search_window, len(waypoints))
    best_i = start_idx
    best_d = float('inf')
    for i in range(start_idx, end):
        d = haversine(lat, lon, waypoints[i][0], waypoints[i][1])
        if d < best_d:
            best_d = d
            best_i = i
    return best_i, best_d

def find_lookahead_target(waypoints, start_idx, lookahead_m):
    """start_idx'ten itibaren rota UZERINDE lookahead_m metre yuruyup
    hedef noktayi secer. Nokta sayisina degil gercek mesafeye dayanir."""
    acc = 0.0
    i = start_idx
    while i < len(waypoints) - 1:
        d = haversine(waypoints[i][0], waypoints[i][1],
                      waypoints[i+1][0], waypoints[i+1][1])
        acc += d
        i += 1
        if acc >= lookahead_m:
            break
    return i

def draw_route_map(waypoints, coords, img_w, img_h, pist_points=None, sol_waypoints=None):
    """Rotayi oldugu gibi cizer.

    pist_points: QGIS'ten alinan PIST kenar noktalari; sadece arka plan
    olarak gri cizilir, direksiyon hesabina HICBIR etkisi yoktur.
    sol_waypoints: engelden kacinmak icin kullanilan sol serit rotasi;
    sag serit (sari) noktalarinin yanina turuncu olarak cizilir."""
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

    # --- SOL SERIT (turuncu) ---
    if sol_waypoints:
        for (lat, lon, _) in sol_waypoints:
            x, y = latlon_to_xy(lat, lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
            cv2.circle(img, (x, y), 3, (0, 140, 255), -1)

    return img


def guvenlik_kapisi_baslat():
    """guvenlik_kapisi ROS dugumunu ayri process olarak baslatir.

    Bu dugum rslidar_sdk'nin HAM nokta bulutunu (/rslidar_points) okur ve
    aracin onunde 3 m icinde nesne gorunce /guvenlik/dur=True yayinlar
    (bkz. ros_kaynak.engel_aktif). Nav2/LIO-SAM'e ihtiyaci yok; tek on
    kosul rslidar_sdk'nin (lidar SDK) zaten calisiyor olmasi. Zaten calisan bir kopyasi
    varsa (orn. tam Nav2 launch'i ile) ikinci kez baslatilmaz.
    """
    try:
        mevcut = subprocess.run(
            ["ros2", "node", "list"], capture_output=True, text=True, timeout=5.0
        )
        if "/guvenlik_kapisi" in mevcut.stdout:
            print("[INFO] guvenlik_kapisi zaten calisiyor, tekrar baslatilmadi.")
            return None
    except Exception:
        pass  # 'ros2 node list' basarisiz olursa yine de baslatmayi dene

    if not os.path.isfile(_WORKSPACE_INSTALL_SETUP):
        print(f"[HATA] {_WORKSPACE_INSTALL_SETUP} yok -> guvenlik_kapisi "
              "baslatilamadi (engel algilama DEVRE DISI). colcon build yapildi mi?")
        return None

    komut = (
        f"source '{_WORKSPACE_INSTALL_SETUP}' && "
        f"exec ros2 run nav2_dry_run guvenlik_kapisi "
        f"--ros-args --params-file '{GUVENLIK_PARAMS_YAML}'"
    )
    try:
        # stdout/stderr BILEREK ana terminale birakiliyor (DEVNULL DEGIL):
        # paket/param hatasi sessizce yutulup engel algilama fark edilmeden
        # devre disi kalmasin.
        proc = subprocess.Popen(["bash", "-c", komut])
    except FileNotFoundError:
        print("[HATA] 'bash' bulunamadi -> guvenlik_kapisi baslatilamadi "
              "(engel algilama DEVRE DISI).")
        return None

    time.sleep(1.0)
    if proc.poll() is not None:
        print(f"[HATA] guvenlik_kapisi hemen kapandi (exit {proc.returncode}) -> "
              "engel algilama DEVRE DISI. Yukaridaki hataya bak (paket/param/"
              "rslidar_sdk sorunu olabilir).")
        return None

    print(f"[INFO] guvenlik_kapisi baslatildi (pid {proc.pid}, esik 3.0 m). "
          "rslidar_sdk'nin calisir durumda oldugundan emin ol.")
    return proc


def main():
    UDP_LLM_IP = "192.168.1.116"
    UDP_LLM_PORT = 5006
    llm_udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    # --- AYAR: Dar donus icin en kritik parametre ---
    LOOKAHEAD_M = 1.0

    # --- AYAR: Serit gecisi (engelden kacinma) icin lookahead ---
    # LOOKAHEAD_M (1 m) normal rota takibinde dar donusler icin iyi ama serit
    # degistirirken (SAG<->SOL) hedef nokta cok yakinda ve genelde yanal
    # olarak kaydirilmis oluyor -> direksiyon aninda tam kilide gidip cok
    # agresif ve yanlis zamanda donuyordu. Gecis sirasinda daha uzak bir
    # hedefe bakmak donusu yumusatir, normal surus (LOOKAHEAD_M) etkilenmez.
    # NOT: 5.0 pure-pursuit'te rotanin kosesini kesip dubalara carpmaya
    # sebep olmustu; 2.0'a dusuruldu ama bu da "cok cok kotu" bulundu.
    # SADECE GIRISTE (SAG->SOL) kullanilir, giris sahada iyi calisiyor.
    # ~16 nokta ileri (rota noktalari ortalama ~0.55m arayla, bkz. gps_log.csv)
    GECIS_LOOKAHEAD_M = 8.8
    GECIS_SURE_S = 3.0       # serit degisiminden sonra bu sure uzun lookahead kullanilir

    # --- AYAR: DONUSTE (SOL->SAG) kullanilan AYRI lookahead ---
    # Sahada donus hala keskin/sertti (engele cok yakinken tam kilide
    # yakin kiriyordu, hedef noktaya neredeyse DIK giriyordu) ve pencere
    # bitince COG_MIN_SPEED_KACINMA esigi de kalkiyor - donusun hemen
    # ardindan hiz dusunce COG gecersiz olup yon (kirmizi ok) donmeyi
    # birakip AYNI degerde takili kaliyordu.
    # OrnekKacmaPusulaVerisi.csv (elle surulmus referans kacinma) SADECE
    # pusula/zaman deseni icin incelendi (konumlari KULLANILMADI - engel
    # her sahada farkli yerde olacak). O kayitta SAG'a donus ani bir
    # sicrama degil: yon donus sirasinda rotayi ASIP (asiri duzeltme)
    # sonra birkac saniyede yavas yavas rotaya sonup merkeze oturuyor -
    # yani noktaya DIK degil, genis bir yayla yumusak giriliyor. Ayni
    # yumusak-yay davranisini elde etmek icin lookahead buyutuldu ve
    # pencere, o dogal sonme suresini kapsayacak kadar uzatildi.
    DONUS_LOOKAHEAD_M = 4.0
    DONUS_SURE_S = 6.0

    # Rotanin bittigini kabul etmek icin son noktaya uzaklik esigi
    FINISH_DIST = 1.0

    # --- AYAR: UDP DUR dinleyicisi ---
    # Bu porta herhangi bir UDP mesaji gelirse arac SORGUSUZ durdurulur.
    UDP_STOP_PORT = 5005

    # HEDEF ROTA: arac BUNU takip eder (pist ortasindaki cizgi)
    ROUTE_CSV = "gps_log.csv"
    # PIST: QGIS'te duzenlenen pist kenarlari, SADECE haritada gorunur,
    # direksiyon hesabina karismaz
    PIST_CSV = "duzenlenmis_gps_verisi.csv"
    # SOL SERIT: engelden kacinmak icin gecilecek alternatif rota (bkz.
    # guvenlik_kapisi kaynakli engel islenmesi asagida).
    SOL_CSV = "sol.csv"

    waypoints = read_waypoints(ROUTE_CSV)
    if not waypoints:
        print("[ERROR] Waypoints bos veya bulunamadi.")
        return

    try:
        pist_points = [(p[0], p[1]) for p in read_waypoints(PIST_CSV)]
        print(f"[INFO] Pist haritasi yuklendi: {len(pist_points)} nokta.")
    except FileNotFoundError:
        pist_points = []
        print(f"[WARN] {PIST_CSV} bulunamadi, pist arka plani cizilmeyecek.")

    try:
        sol_waypoints = read_waypoints(SOL_CSV)
        print(f"[INFO] Sol serit rotasi yuklendi: {len(sol_waypoints)} nokta.")
    except FileNotFoundError:
        sol_waypoints = []
        print(f"[WARN] {SOL_CSV} bulunamadi -> engelden sol seride kacis DEVRE DISI "
              "(guvenlik engeli klasik tam-dur davranisina duser).")

    # Harita sinirlari ROTA + PIST + SOL SERIT birlikte hesaplanir ki hepsi ekrana sigsin
    all_pts = [(wp[0], wp[1]) for wp in waypoints] + pist_points + [(wp[0], wp[1]) for wp in sol_waypoints]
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

    guvenlik_proc = guvenlik_kapisi_baslat()
    if guvenlik_proc is not None:
        atexit.register(lambda: guvenlik_proc.poll() is None and guvenlik_proc.terminate())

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
        if msg.topic.endswith("/mod"):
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

    # --- Serit durumu: guvenlik_kapisi engeli sol seride kacarak asar ---
    serit = "SAG"                    # "SAG" | "SOL"
    sag_idx = idx                    # yukaridaki en-yakin-nokta aramasi SAG icindi
    sol_idx = 0
    engel_lat = engel_lon = None     # SOL'a gecerken kaydedilen engelin GPS konumu
    engel_yon = None                 # o anki heading (ilerleme izdusumu icin)
    sol_seritte_yok = (len(sol_waypoints) == 0)
    # Pistte tek engel var ve GUVENLIK_SOGUMA_S (3s) sonrasi ayni engel/duvar
    # sensorde HALA gorunuyorsa kacinma TEKRAR tetikleniyordu (ikinci kez
    # SOL'a gecmeye calisiyordu). Bu bayrak kacinmayi TUM kosu boyunca SADECE
    # BIR KEZ tetikler; ilk tetiklendigi anda True olur, bir daha asla
    # sifirlanmaz.
    engel_bir_kez_tetiklendi = False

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

    # =====================================================================
    # BASLAMADAN ONCE TUS BEKLE
    # Rota gosterilir, bir tusa basilana kadar arac hareket ETMEZ.
    # ESC ile cikilir.
    # =====================================================================
    start_img = draw_route_map(waypoints, coords, img_w, img_h, pist_points, sol_waypoints)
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

    # Baslangic ekraninda beklerken gelen BAYAT fix'i tuket ki dongu
    # eski bir konumla ise baslamasin (ROS'ta yalnizca EN SON fix tutulur)
    rk.yeni_gps()

    # HIZ SABIT 600 - hicbir yerde yavaslama yapilmiyor
    speed_forward = 600

    # =====================================================================
    # YAYIN THREAD'I
    # Ana kart 500 ms komut gormezse araci durduruyordu. Eskiden hiz sadece
    # basta 3 kez yollaniyor, sonra her dongude YALNIZ direksiyon gidiyordu;
    # GPS mesaji gecikince (recv_match timeout=1s) ya da bir olcum reddedilince
    # hicbir komut gitmiyor ve arac duruyordu. Artik hem hiz hem direksiyon
    # arka planda 10 Hz ile kesintisiz yayinlaniyor.
    # =====================================================================
    publisher_running = True
    current_speed = speed_forward
    current_steering = 1301

    # Nav2 auto_avoidance_supervisor bir engel icin devredeyken GPS burada
    # DURUR ve MQTT'ye YAZMAYI KESER (kilit dosyasini birakir) ki
    # merve_surus_koprusu Nav2'nin kacinma rotasini uygulayabilsin. Engel
    # gecince kilit geri alinir, GPS surusune kaldigi yerden devam edilir.
    engel_durumu = {"aktif": False}

    def kilit_yaz():
        with open(GPS_KILIT_DOSYA, "w") as f:
            f.write(str(os.getpid()))

    def kilit_sil():
        if os.path.exists(GPS_KILIT_DOSYA):
            os.remove(GPS_KILIT_DOSYA)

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
            if not engel_durumu["aktif"]:
                _publish(sock, current_speed)
            time.sleep(yari)
            if not publisher_running:
                break
            if not engel_durumu["aktif"]:
                _publish(sock, current_steering)
            time.sleep(yari)

    kilit_yaz()
    atexit.register(kilit_sil)

    pub_thread = threading.Thread(target=publisher_loop, daemon=True)
    pub_thread.start()
    print("[INFO] Baslatildi, arac hareket ediyor (komut yayini 10 Hz). "
          "merve_surus_koprusu MQTT'ye yazmayi durduracak.")

    try:
        last_wp_i = len(waypoints) - 1
        finished = False        # rota tamamlandiysa True -> sonda ESC beklenir
        stopped_by_udp = False  # UDP DUR mesaji geldiyse True -> sonda ESC beklenir

        # --- GPS filtresi ve yon durumu ---
        kf = GpsKalman(max_jump_m=GPS_MAX_JUMP_M)
        filtered_heading = None
        # Engel-isleme blogu (asagida) ilk GPS/yon olusmadan calisabilir;
        # None kontrolleri bu yuzden gerekli.
        current_lat = current_lon = current_heading = None
        last_good_t = time.time()
        last_warn_t = 0.0
        last_hdg_warn_t = 0.0
        last_mod_warn_t = 0.0
        rejected_total = 0
        hdg_kaynak = "-"
        on_duzeltme_bitis = 0.0   # engelden kacinma sonrasi "sadece on direksiyon" penceresi
        serit_gecis_bitis = 0.0  # serit degisiminden sonra uzun lookahead (yumusak donus) penceresi
        donus_gecis_bitis = 0.0  # SOL->SAG donus icin AYRI kisa/orta lookahead penceresi
        guvenlik_yoksay_bitis = 0.0  # SAG'a donus sonrasi ayni engeli yeniden tetiklememe penceresi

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

            # --- Nav2 engel kacinma kontrolu ---
            # Aktif olunca: GPS'in kendi MQTT yayini durur (publisher_loop),
            # kilit dosyasi birakilir -> merve_surus_koprusu Nav2'nin kacinma
            # rotasini uygular. Engel gecince kilit geri alinir, GPS rotaya
            # kaldigi yerden (en yakin nokta) devam eder. Bu davranis SADECE
            # NAV2 kaynakli engel icin (tam Nav2 stack'i calisiyorsa).
            simdi_engel = rk.engel_aktif
            kaynak = rk.engel_kaynagi if simdi_engel else ""
            nav2_engel = simdi_engel and kaynak == "NAV2"
            guvenlik_engel = simdi_engel and kaynak == "GUVENLIK"

            if nav2_engel != engel_durumu["aktif"]:
                engel_durumu["aktif"] = nav2_engel
                if nav2_engel:
                    current_steering = 1301
                    current_speed = 500
                    kilit_sil()
                    print("[UYARI] ENGEL ALGILANDI (NAV2) -> GPS durdu, kilit birakildi.")
                else:
                    kilit_yaz()
                    on_duzeltme_bitis = time.time() + ON_DUZELTME_SURE_S
                    print(f"[INFO] Engel gecti -> GPS otonom surus devam ediyor "
                          f"({ON_DUZELTME_SURE_S:.0f} sn sadece on direksiyonla duzeltme).")
            if engel_durumu["aktif"]:
                if (cv2.waitKey(20) & 0xFF) == 27:
                    current_steering = 1301
                    current_speed = 500
                    break
                continue

            # --- GUVENLIK (ham lidar) kaynakli engel: SOL SERIDE GECILIR, DUR YOK ---
            if sol_seritte_yok:
                # sol.csv yoksa kacacak rota yok -> klasik tam-dur davranisina duser.
                if guvenlik_engel != engel_durumu.get("guvenlik_dur", False):
                    engel_durumu["guvenlik_dur"] = guvenlik_engel
                    if guvenlik_engel:
                        current_steering = 1301
                        current_speed = 500
                        print("[UYARI] ENGEL (GUVENLIK) ama sol.csv yok -> GPS durdu.")
                    else:
                        print("[INFO] Engel gecti -> GPS otonom surus devam ediyor.")
                if guvenlik_engel:
                    if (cv2.waitKey(20) & 0xFF) == 27:
                        current_steering = 1301
                        current_speed = 500
                        break
                    continue
            elif (serit == "SAG" and guvenlik_engel and time.time() >= guvenlik_yoksay_bitis
                  and not engel_bir_kez_tetiklendi
                  and current_lat is not None and current_heading is not None):
                engel_bir_kez_tetiklendi = True   # bu kosuda BIR DAHA tetiklenmez
                nokta = rk.guvenlik_nokta
                nx_m, ny_m = nokta if nokta is not None else (GUVENLIK_HORIZON_M, 0.0)
                engel_lat, engel_lon = govde_noktasi_latlon(
                    current_lat, current_lon, current_heading, nx_m, ny_m)
                engel_yon = current_heading
                sol_idx, _ = find_closest_idx(sol_waypoints, current_lat, current_lon, 0,
                                               search_window=len(sol_waypoints))
                serit = "SOL"
                serit_gecis_bitis = time.time() + GECIS_SURE_S
                print(f"[UYARI] ENGEL ALGILANDI (GUVENLIK) -> SOL SERIDE GECILIYOR "
                      f"(engel {engel_lat:.7f},{engel_lon:.7f}). Bu kosuda son kacinma "
                      f"olacak (tek seferlik tepki).")
            elif serit == "SOL" and engel_lat is not None and current_lat is not None:
                # Sensor sinyaline BAKILMAZ (boylece manevra sirasinda gecici/
                # gurultulu ENGEL sinyalleriyle "takilmaz"): sadece kaydedilen
                # engel noktasinin GERCEKTEN ne kadar ilerisinde oldugumuza
                # gore karar verilir (bkz. auto_avoidance._check_early_completion
                # ile ayni ilerleme-izdusumu deseni, burada lat/lon uzerinde).
                lf = LocalFrame(engel_lat, engel_lon)
                dogu, kuzey = lf.to_en(current_lat, current_lon)
                h = math.radians(engel_yon)
                ilerleme = dogu * math.sin(h) + kuzey * math.cos(h)
                sol_bitti = sol_idx >= len(sol_waypoints) - 1
                if ilerleme >= GUVENLIK_GECIS_ILERI_M or sol_bitti:
                    sag_idx, _ = find_closest_idx(waypoints, current_lat, current_lon, sag_idx)
                    serit = "SAG"
                    guvenlik_yoksay_bitis = time.time() + GUVENLIK_SOGUMA_S
                    # DONUS_LOOKAHEAD_M/DONUS_SURE_S kullanilir (bkz. asagida
                    # aktif_lookahead secimi) - GECIS_LOOKAHEAD_M (giris icin,
                    # genis) DEGIL: rota kavis yaparken hedefi hep "ilerideki
                    # kavisli nokta"ya kilitleyip direksiyonun HICBIR ZAMAN
                    # duzelip merkeze donmemesine sebep oluyordu. LOOKAHEAD_M
                    # (1m, normal surus) de DEGIL: arac hala ~3m yanaldayken
                    # cok dik aciya (tam kilit) sebep oluyordu. Ikisi arasi,
                    # KISA sureli bir deger kullanilir.
                    donus_gecis_bitis = time.time() + DONUS_SURE_S
                    # DIKKAT: burada on_duzeltme_bitis KURULMUYOR - donuste
                    # (SAG seride gecerken) arka direksiyon da devrede kalsin
                    # (double ackerman) diye "sadece on" moduna GECILMEZ;
                    # bu mod SADECE kacinma AKTIFKEN (serit=="SOL") uygulanir.
                    sebep = ("sol rota bitti" if sol_bitti and ilerleme < GUVENLIK_GECIS_ILERI_M
                             else f"{ilerleme:.1f}m ilerisine gecildi")
                    engel_lat = engel_lon = engel_yon = None
                    print(f"[INFO] Engelin {sebep} -> SAG SERIDE DONULUYOR "
                          f"({GUVENLIK_SOGUMA_S:.0f} sn yeni engel algilama yok sayilacak).")

            # Kacinma/donus sirasinda (serit=="SOL" ya da donus penceresi)
            # yon COG esigini dusur ki yavas donuslerde yon donmaya devam
            # etsin - RosKaynak bunu her yeni hiz mesajinda CANLI okur,
            # dogrudan atamak yeterli (bkz. yukaridaki COG_MIN_SPEED_KACINMA).
            rk.cog_min_hiz = (COG_MIN_SPEED_KACINMA if (serit == "SOL" or time.time() < donus_gecis_bitis)
                              else COG_MIN_SPEED)

            # ROS'tan YENI bir fix var mi? (ayni olcum iki kez islenmez)
            fix = rk.yeni_gps()
            now = time.time()
            # "sadece on direksiyon" (SN 0-200) modu kacinma sirasinda
            # KALDIRILDI - kacinma da ARTIK double ackerman (on+arka
            # BIRLIKTE, tam guc) kullaniyor, NAV2 donusu haric normal
            # surusle aynen ayni mod.
            on_duzeltmede = now < on_duzeltme_bitis

            if fix is None:
                # Olcum yok: filtreyi ilerlet. Komut yayini thread'de devam
                # ettigi icin arac durmaz; ama uzun surerse guvenlik icin durur.
                kf.predict_to(time.monotonic())
                if now - last_good_t > GPS_STALE_S and current_speed != 500:
                    current_speed = 500
                    print(f"[WARN] {GPS_STALE_S}s'dir GPS yok -> arac durduruluyor.")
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
                if now - last_good_t > GPS_STALE_S and current_speed != 500:
                    current_speed = 500
                    print("[WARN] Uzun suredir gecerli GPS yok -> arac durduruluyor.")
            else:
                last_good_t = now
                if current_speed != speed_forward:
                    current_speed = speed_forward
                    print("[INFO] GPS geri geldi -> arac tekrar hareket ediyor.")

            # Kontrol ve cizim her zaman FILTRELENMIS konumla yapilir
            current_lat, current_lon = res.lat, res.lon

            # ---------------------------------------------------------------
            # YON (HEADING) - SADECE GPS GIDIS YONU (COG)
            # LIO-SAM/pusula fuzyonu kaldirildi. COG, mavros'un gps_vel
            # (Doppler) topic'inden gelen gercek hareket yonudur.
            # ---------------------------------------------------------------
            # Kalman'in hiz tahmini KAYNAK OLARAK KULLANILMIYOR: arac durunca
            # tahmin sifira inerken ters yone salinip 180 derece donmus bir yon
            # uretebiliyor (olculdu: duran aracta yon 267 -> 88 derece atladi,
            # direksiyon ters kilide vururdu). Doppler durdugunu soyluyorsa
            # gecerli bir gidis yonu YOKTUR; son bilinen yon korunur.
            cog = fix.cog

            if cog is not None:
                src_hdg = cog                       # hareket varsa COG gercek yondur
                hdg_kaynak = "GPS-COG"
            elif filtered_heading is not None:
                # Arac duruyor (COG yok). DURAN ARAC DONMEZ: son bilinen yonu
                # koru. Baslangic yonuna geri donmek YANLIS - o aci sadece
                # acilis aninda gecerliydi. (Sahada olculdu: arac yol ortasinda
                # durunca yon acilis degerine geri donup direksiyon tam kilide
                # sariliyordu.)
                src_hdg = None              # smooth_heading onceki degeri korur
                hdg_kaynak = "son-bilinen"
            else:
                # Henuz hic yon olusmadi (ilk kareler). Arac hedefe bakacak
                # sekilde park edildigi icin baslangic yonunu varsayiyoruz.
                src_hdg = baslangic_yonu
                hdg_kaynak = "baslangic-yonu"

            # NOT: COG gurultulu ama yon zaten gercek rotanin 20-40 derece
            # GERISINDE kaliyor; ek yumusatma gecikmeyi buyutup viraji daha da
            # kacirtir.
            filtered_heading = smooth_heading(filtered_heading, src_hdg, HEADING_ALPHA)
            # Hicbir yon kaynagi yoksa (COG yok + baslangic yonu yok) sahte 0
            # derece ile direksiyon KIRMA - son direksiyonu koru. Bu "bekleme"
            # degil; pratikte olusmaz cunku baslangic yonu hep var.
            if filtered_heading is None:
                if now - last_hdg_warn_t > 2.0:
                    print("[WARN] Hicbir yon kaynagi yok; direksiyon son degerinde tutuluyor.")
                    last_hdg_warn_t = now
                continue
            current_heading = filtered_heading

            # 1) Aracin rotadaki EN YAKIN noktasini bul (aktif seride gore).
            if serit == "SAG":
                idx, cross_track = find_closest_idx(waypoints, current_lat, current_lon, sag_idx)
                sag_idx = idx
                aktif_waypoints = waypoints
            else:
                idx, cross_track = find_closest_idx(sol_waypoints, current_lat, current_lon, sol_idx)
                sol_idx = idx
                aktif_waypoints = sol_waypoints

            # 2) Rota uzerinde ilerideki noktayi hedef al (normalde LOOKAHEAD_M,
            #    girise gecince GECIS_LOOKAHEAD_M, donuse gecince kisa sureli
            #    DONUS_LOOKAHEAD_M -> ikisi de kendi yonunde yumusatir).
            #    DIKKAT: Hedef her zaman GERCEK rotadan secilir; ekrandaki
            #    duzlestirme sadece gorsel efekttir.
            serit_gecisinde = now < serit_gecis_bitis
            donus_gecisinde = now < donus_gecis_bitis
            if serit_gecisinde:
                aktif_lookahead = GECIS_LOOKAHEAD_M
            elif donus_gecisinde:
                aktif_lookahead = DONUS_LOOKAHEAD_M
            else:
                aktif_lookahead = LOOKAHEAD_M
            target_idx = find_lookahead_target(aktif_waypoints, idx, aktif_lookahead)
            target_lat, target_lon, _ = aktif_waypoints[target_idx]

            dist = haversine(current_lat, current_lon, target_lat, target_lon)

            # Bitis kontrolu: sadece SAG seritteyken anlamli (sol serit gecici kacinma rotasi).
            if serit == "SAG":
                finish_dist = haversine(current_lat, current_lon,
                                        waypoints[last_wp_i][0], waypoints[last_wp_i][1])
                if idx >= last_wp_i - 2 and finish_dist < FINISH_DIST:
                    print("[INFO] Rota tamamlandi. Direksiyon ortalaniyor, arac duruyor.")
                    current_steering = 1301
                    current_speed = 500
                    finished = True
                    break

            # --- Cizim ---
            img = draw_route_map(waypoints, coords, img_w, img_h, pist_points, sol_waypoints)

            car_x, car_y = latlon_to_xy(current_lat, current_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
            tgt_x, tgt_y = latlon_to_xy(target_lat, target_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)

            cv2.circle(img, (car_x, car_y), 8, (0, 0, 255), -1)
            cv2.circle(img, (tgt_x, tgt_y), 8, (0, 255, 0), 2)

            # Ham GPS (mavi): filtrelenmisten ayrilirsa sicrama var demektir
            rx, ry = latlon_to_xy(raw_lat, raw_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
            cv2.circle(img, (rx, ry), 3, (255, 160, 0), -1)

            # Kullanilan yon (kirmizi ok)
            heading_len = 30
            heading_rad = math.radians(current_heading)
            hx = int(car_x + heading_len * math.sin(heading_rad))
            hy = int(car_y - heading_len * math.cos(heading_rad))
            cv2.line(img, (car_x, car_y), (hx, hy), (0, 0, 255), 2)

            # --- Guvenlik katmani (ham lidar nokta bulutu) gorsellestirme ---
            guvenlik_durum = rk.guvenlik_durum
            if guvenlik_durum and serit == "SAG":
                # 3 m ileri esik: arac onunde izlenen bolgenin siniri.
                esik_lat, esik_lon = govde_noktasi_latlon(
                    current_lat, current_lon, current_heading, GUVENLIK_HORIZON_M, 0.0)
                esik_x, esik_y = latlon_to_xy(esik_lat, esik_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
                cv2.circle(img, (esik_x, esik_y), 6, (0, 0, 255), 1)

                guvenlik_nokta = rk.guvenlik_nokta
                if guvenlik_nokta is not None:
                    nx_m, ny_m = guvenlik_nokta
                    n_lat, n_lon = govde_noktasi_latlon(
                        current_lat, current_lon, current_heading, nx_m, ny_m)
                    nx, ny = latlon_to_xy(n_lat, n_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
                    cv2.circle(img, (nx, ny), 10, (0, 0, 255), -1)
                    cv2.putText(img, f"ENGEL {math.hypot(nx_m, ny_m):.1f}m",
                                (nx + 12, ny + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

                cv2.putText(img, f"guvenlik: {guvenlik_durum}", (10, img_h - 90),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            (0, 0, 255) if guvenlik_durum != "TEMIZ" else (0, 200, 0), 1)

            # SOL seritte manevra sirasinda: canli sensor yerine, gecise sebep
            # olan SABIT engel konumu cizilir (donus karari da buna gore veriliyor).
            if serit == "SOL" and engel_lat is not None:
                ex, ey = latlon_to_xy(engel_lat, engel_lon, lat_min, lat_max, lon_min, lon_max, img_w, img_h)
                cv2.drawMarker(img, (ex, ey), (0, 0, 255), cv2.MARKER_TILTED_CROSS, 16, 2)
                cv2.putText(img, "ENGEL (gecidi)", (ex + 12, ey + 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

            # Aktif serit
            cv2.putText(img, f"serit: {serit}", (650, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 140, 255) if serit == "SOL" else (0, 200, 0), 2)

            cog_txt = f"{res.course:.0f}" if res.course is not None else "-"
            cv2.putText(img, f"yon {current_heading:.0f} ({hdg_kaynak})  direkrota {cog_txt}",
                        (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
            if not baglanti["acik"]:
                cv2.putText(img, "MQTT BAGLANTISI YOK", (10, img_h - 65),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            mod_txt = geri["mod"] if geri["mod"] else "?"
            cv2.putText(img, f"hiz {res.speed:.1f}m/s  komut {current_speed}/{current_steering}  "
                             f"red {rejected_total}  kart-modu {mod_txt}",
                        (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
            if geri["mod"] is not None and geri["mod"] != "otonom":
                cv2.putText(img, f"ANA KART '{geri['mod'].upper()}' MODUNDA - KOMUTLAR UYGULANMIYOR",
                            (10, img_h - 40), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            if src_hdg is None:
                cv2.putText(img, "YON KAYNAGI YOK", (10, img_h - 15),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
            if on_duzeltmede:
                cv2.putText(img, "ENGELDEN SONRA DUZELTME (sadece on direksiyon)",
                            (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
            if serit_gecisinde:
                cv2.putText(img, f"SERIT GECISI (yumusak donus, lookahead {aktif_lookahead:.0f}m)",
                            (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)
            elif donus_gecisinde:
                cv2.putText(img, f"SAG'A DONUS (lookahead {aktif_lookahead:.0f}m)",
                            (10, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 200, 255), 2)

            cv2.imshow("Arac ve Rota", img)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                current_steering = 1301
                current_speed = 500
                break

            if donus_gecisinde:
                steering = calculate_steering_smooth(
                    current_lat, current_lon, current_heading, target_lat, target_lon,
                    max_angle=STEER_MAX_ANGLE_DONUS, max_deviation=STEER_MAX_DEVIATION_DONUS)
            else:
                steering = calculate_steering_smooth(current_lat, current_lon, current_heading, target_lat, target_lon)

            # NOT: Buraya direksiyon yumusatmasi KOYMA. Sahada komut zaten
            # tutarli sekilde tam kilitteydi (23 karenin 19'u 1401) ve arac
            # yine donmedi; yumusatma donme yetkisini azaltip durumu kotulestirir.
            nihai_sn = max(1201, min(1401, int(steering)))
            if on_duzeltmede:
                # Kacinmadan yeni cikildi: arka tekeri karistirmadan (sabit/
                # merkezde kalir), SADECE on direksiyonla rotaya donuluyor.
                current_steering = max(0, min(200, nihai_sn - 1201))
            else:
                current_steering = nihai_sn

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
                  f"Idx: {idx}, Hedef idx: {target_idx}, RotayaUzaklik: {cross_track:.2f}m, "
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
            end_img = draw_route_map(waypoints, coords, img_w, img_h, pist_points, sol_waypoints)
            cv2.putText(end_img, "ROTA TAMAMLANDI", (200, img_h // 2 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.3, (0, 255, 0), 3)
            cv2.putText(end_img, "(Cikmak icin ESC'ye basin)", (250, img_h // 2 + 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
            while True:
                cv2.imshow("Arac ve Rota", end_img)
                if (cv2.waitKey(50) & 0xFF) == 27:
                    break

        # UDP DUR ile durdurulduysa da pencereyi hemen kapatma:
        # "ARAC DURDURULDU" goster ve ESC'ye basilana kadar bekle
        if stopped_by_udp:
            stop_img = draw_route_map(waypoints, coords, img_w, img_h, pist_points, sol_waypoints)
            cv2.putText(stop_img, "ARAC DUR ALGILANDI", (140, img_h // 2 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 0, 255), 3)
            cv2.putText(stop_img, "(Cikmak icin ESC'ye basin)", (250, img_h // 2 + 35),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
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
