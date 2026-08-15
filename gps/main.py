import atexit
import os
import socket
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
from gps_filter import GpsKalman, smooth_heading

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

# Bu dosya var oldugu ve icindeki PID yasadigi surece merve_surus_koprusu
# (C++ Nav2 koprusu) ayni MQTT_SURUS_TOPIC'e YAZMAZ. Ikisi ayni anda
# calisirsa (GPS + kopru) komutlar cakisiyordu (500 vs 600); bu kilit GPS'e
# oncelik veriyor.
GPS_KILIT_DOSYA = "/tmp/merve_gps_otonom.lock"

# ANA KART GUVENLIK ZAMAN ASIMI:
# Robotaksi_2025_mDNS_11x1.ino icinde ESP_NOW_KOMUT_ZAMAN_ASIMI_MS = 500.
# 500 ms boyunca YENI bir SN komutu gelmezse kart car_off() cagirip araci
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
HEADING_ALPHA = 0.4             # yon yumusatma katsayisi

# --- Direksiyon agresifligi (duz yolda savrulma olursa buradan ayarla) ---
# STEER_MAX_ANGLE: bu aci farkinda direksiyon tam kilide gider.
#   kucuk (18) = cok agresif, gurultuye savrulur
#   buyuk (35) = yumusak, viraji genis alir
# LOOKAHEAD_M ile birlikte calisir: lookahead'i buyutmek de savrulmayi azaltir.
STEER_MAX_ANGLE = 25

# --- KAYNAKLAR: her sey ROS2 uzerinden ---
# Manyetik pusula tamamen birakildi (donuk monteli + gurultulu).
# Yon artik /lio_sam/mapping/odometry quaternion'undan geliyor (bkz. ros_kaynak.py).
# LIO-SAM gelmezse yon icin sadece GPS gidis yonu (COG) kullanilir.
# GPS de ROS'tan aliniyor: mavros /dev/ttyACM0'i tuttugu icin pymavlink ile
# ayni portu acmak mumkun degil (LIO-SAM da IMU icin mavros'a muhtac).
#   konum : /mavros/global_position/raw/fix
#   hiz   : /mavros/global_position/raw/gps_vel   (COG bundan gelir, Doppler)
YON_KAYNAGI = "lio"             # "lio" veya "pusula"
LIO_MAX_YAS = 1.5               # saniye; LIO mesaji bundan eskiyse kullanilmaz
UNUT = 0.98                     # ofset olcumu unutma katsayisi (~son 15 sn agirlikli)

# DIKKAT: LIO cercevesinin sifir yonu, LIO-SAM'in baslatildigi andaki arac
# yonudur; kuzey DEGILDIR. Ofset her calistirmada farkli cikar, bu yuzden
# elle sabitlenemez - kosarken GPS gidis yonune (COG) karsi olculur.

def haversine(lat1, lon1, lat2, lon2):
    R = 6371000
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lambda = math.radians(lon2 - lon1)
    a = math.sin(d_phi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(d_lambda/2)**2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
    return R * c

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

def calculate_steering_smooth(current_lat, current_lon, current_heading, target_lat, target_lon):
    y = math.sin(math.radians(target_lon - current_lon)) * math.cos(math.radians(target_lat))
    x = math.cos(math.radians(current_lat)) * math.sin(math.radians(target_lat)) - \
        math.sin(math.radians(current_lat)) * math.cos(math.radians(target_lat)) * math.cos(math.radians(target_lon - current_lon))
    target_bearing = (math.degrees(math.atan2(y, x)) + 360) % 360

    diff = target_bearing - current_heading
    if diff > 180:
        diff -= 360
    if diff < -180:
        diff += 360

    # Bu acidan buyuk fark = TAM KILIT. Kucultmek daha agresif, buyutmek daha
    # yumusak yapar. 18 cok agresifti: duz yolda +-10 derecelik yon gurultusu
    # bile direksiyonu %55 kirdirip araci saga sola savuruyordu.
    max_angle = STEER_MAX_ANGLE

    angle_ratio = max(-1, min(1, diff / max_angle))
    # Direksiyon araligi 1201 - 1401 (Merkez 1301)
    steering_val = int(1301 + angle_ratio * 100)
    return max(1201, min(1401, steering_val))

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

    # --- AYAR: Dar donus icin en kritik parametre ---
    LOOKAHEAD_M = 1.0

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

    # Harita sinirlari ROTA + PIST birlikte hesaplanir ki ikisi de ekrana sigsin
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

    yon_kaynagi = None
    if YON_KAYNAGI == "lio":
        _ilk = rk.yon[0] if rk.bekle_yon(5.0) else None
        if _ilk is not None:
            yon_kaynagi = rk
            print(f"[INFO] LIO-SAM yon kaynagi hazir (ilk aci {_ilk:.1f} derece).")
        else:
            print("[WARN] LIO-SAM'dan mesaj gelmedi (5s). LIO-SAM calisiyor mu?")
            print("       Kontrol: ros2 topic hz /lio_sam/mapping/odometry")
            print("       Yon icin sadece GPS gidis yonu (COG) kullanilacak.")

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

    # =====================================================================
    # ACILIS YON KALIBRASYONU
    # Arac HER ZAMAN gitmesi gereken noktaya bakacak sekilde park ediliyor.
    # Yani aracin gercek yonu = ilerideki hedefin yonu. LIO ham acisini
    # bundan cikarinca ofset ANINDA bulunur; surup COG'un olusmasini
    # beklemeye gerek yok (eski "once duz git" asamasi bu yuzden kaldirildi).
    # =====================================================================
    baslangic_yonu = None
    baslangic_ofseti = None
    if init_msg_received:
        _hedef_i = find_lookahead_target(waypoints, idx, LOOKAHEAD_M)
        baslangic_yonu = bearing_hesapla(init_lat, init_lon,
                                         waypoints[_hedef_i][0], waypoints[_hedef_i][1])
        print(f"[INFO] Arac hedefe bakiyor kabul edildi -> gercek yon {baslangic_yonu:.1f} derece "
              f"({_hedef_i+1}. noktaya dogru).")
        _lio0 = rk.yon[0] if yon_kaynagi is not None else None
        if _lio0 is not None:
            baslangic_ofseti = (baslangic_yonu - _lio0) % 360.0
            print(f"[INFO] KALIBRE EDILDI: LIO ham aci {_lio0:.1f} -> ofset "
                  f"{baslangic_ofseti:.1f} derece. Yon ilk kareden itibaren hazir.")
        else:
            print("[WARN] LIO acisi yok; yon icin baslangic yonu + GPS rotasi kullanilacak.")

    # =====================================================================
    # BASLAMADAN ONCE TUS BEKLE
    # Rota gosterilir, bir tusa basilana kadar arac hareket ETMEZ.
    # ESC ile cikilir.
    # =====================================================================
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
        if yon_kaynagi is not None:
            try:
                yon_kaynagi.kapat()
            except Exception:
                pass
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
        last_good_t = time.time()
        last_warn_t = 0.0
        last_ofset_print_t = 0.0
        last_hdg_warn_t = 0.0
        last_mod_warn_t = 0.0
        rejected_total = 0
        # pusula ofseti icin dairesel toplamlar
        ofset_sin = 0.0
        ofset_cos = 0.0
        ofset_n = 0
        hdg_kaynak = "-"
        son_anormal_t = 0.0
        on_duzeltme_bitis = 0.0   # engelden kacinma sonrasi "sadece on direksiyon" penceresi

        # Acilis kalibrasyonunu birikime TOHUM olarak koy. Agirligi kucuk
        # tutuluyor ki birkac saniyelik gercek COG olcumu bunu duzeltebilsin.
        TOHUM_AGIRLIK = 5.0
        pusula_ofset = baslangic_ofseti
        if baslangic_ofseti is not None:
            ofset_sin = math.sin(math.radians(baslangic_ofseti)) * TOHUM_AGIRLIK
            ofset_cos = math.cos(math.radians(baslangic_ofseti)) * TOHUM_AGIRLIK
            ofset_n = TOHUM_AGIRLIK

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
            # kaldigi yerden (en yakin nokta) devam eder.
            simdi_engel = rk.engel_aktif
            if simdi_engel != engel_durumu["aktif"]:
                engel_durumu["aktif"] = simdi_engel
                if simdi_engel:
                    current_steering = 1301
                    current_speed = 500
                    kilit_sil()
                    print("[UYARI] NAV2 ENGEL ALGILADI -> GPS durdu, kacinma "
                          "surus koprusune birakildi.")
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

            # ROS'tan YENI bir fix var mi? (ayni olcum iki kez islenmez)
            fix = rk.yeni_gps()
            now = time.time()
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
            raw_hdg = None          # manyetik pusula artik kullanilmiyor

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
            # YON (HEADING)
            # Ofset ACILISTA belirlendi (arac hedefe bakacak sekilde park
            # edildigi icin). Yani yon ILK KAREDEN itibaren hazir; "once duz
            # git de ogrenelim" asamasi YOK. Surerken GPS gidis yonu (COG) ile
            # olculen deger bu ofseti rafine eder, gerekirse duzeltir.
            # ---------------------------------------------------------------
            # COG YALNIZCA GPS'in kendi Doppler hizindan alinir.
            # Kalman'in hiz tahmini KAYNAK OLARAK KULLANILMIYOR: arac durunca
            # tahmin sifira inerken ters yone salinip 180 derece donmus bir yon
            # uretebiliyor (olculdu: duran aracta yon 267 -> 88 derece atladi,
            # direksiyon ters kilide vururdu). Doppler durdugunu soyluyorsa
            # gecerli bir gidis yonu YOKTUR; son bilinen yon korunur.
            cog = fix.cog

            # Ham yon kaynagi: LIO-SAM yaw'i (yoksa manyetik pusulaya duser)
            if yon_kaynagi is not None:
                lio_yon, lio_yas = yon_kaynagi.yon
                if lio_yon is not None and lio_yas > LIO_MAX_YAS:
                    lio_yon = None          # bayat, kullanma
                # LIO-SAM yeniden basladi ya da sicradiysa ESKI OFSET GECERSIZ.
                # Bu sirada arac hareket halinde oldugu icin acilis varsayimi
                # (hedefe bakiyor) artik gecerli degil; COG'dan yeniden olculur.
                if yon_kaynagi.anormal_t > son_anormal_t:
                    son_anormal_t = yon_kaynagi.anormal_t
                    ofset_sin = ofset_cos = ofset_n = 0.0
                    pusula_ofset = None
                    print("[WARN] LIO-SAM sicrama/restart algilandi -> yon ofseti sifirlandi, "
                          "GPS rotasindan yeniden olculuyor.")
            else:
                lio_yon, lio_yas = None, float('inf')

            ham_yon = lio_yon if lio_yon is not None else raw_hdg
            ham_ad = "LIO" if lio_yon is not None else "pusula"

            # --- OFSET RAFINE ETME ---
            # Baslangic degeri acilista kondu (tohum). Arac hareket ettikce
            # gercek COG olcumleri birikip bunu duzeltir. UNUT katsayisi ile
            # son ~15 saniye agirlikli tutulur.
            if cog is not None and ham_yon is not None:
                fark = (cog - ham_yon + 540.0) % 360.0 - 180.0     # -180..180
                ofset_sin = ofset_sin * UNUT + math.sin(math.radians(fark))
                ofset_cos = ofset_cos * UNUT + math.cos(math.radians(fark))
                ofset_n = ofset_n * UNUT + 1.0

            if ofset_n >= 8:
                tutarlilik = math.hypot(ofset_sin, ofset_cos) / ofset_n
                if tutarlilik > 0.85:
                    pusula_ofset = (math.degrees(math.atan2(ofset_sin, ofset_cos)) + 360.0) % 360.0

            # Kaynak sirasi. Hicbir asamada "bekle/duz git" yok; her durumda
            # kullanilabilir bir yon uretilir.
            if ham_yon is not None and pusula_ofset is not None:
                # Ana kaynak: LIO acisi + ofset. Arac DURURKEN de gecerli.
                src_hdg = (ham_yon + pusula_ofset) % 360.0
                hdg_kaynak = f"{ham_ad}+ofset"
            elif cog is not None:
                src_hdg = cog                       # hareket varsa COG gercek yondur
                hdg_kaynak = "GPS-COG"
            elif filtered_heading is not None:
                # LIO yok + arac duruyor (COG yok). DURAN ARAC DONMEZ:
                # son bilinen yonu koru. Baslangic yonuna geri donmek YANLIS -
                # o aci sadece acilis aninda gecerliydi. (Sahada olculdu: arac
                # yol ortasinda durunca yon 265'e -acilis degeri- geri donuyor,
                # gercek yon ~274 iken direksiyon tam kilide sariliyordu.)
                src_hdg = None              # smooth_heading onceki degeri korur
                hdg_kaynak = "son-bilinen"
            else:
                # Henuz hic yon olusmadi (ilk kareler). Arac hedefe bakacak
                # sekilde park edildigi icin baslangic yonunu varsayiyoruz.
                src_hdg = baslangic_yonu
                hdg_kaynak = "baslangic-yonu"

            # NOT: COG gurultulu ama yon zaten gercek rotanin 20-40 derece
            # GERISINDE kaliyor; ek yumusatma gecikmeyi buyutup viraji daha da
            # kacirtir. Cozum yumusatma degil, LIO-SAM'i calistirmak.
            filtered_heading = smooth_heading(filtered_heading, src_hdg, HEADING_ALPHA)
            # Hicbir yon kaynagi yoksa (LIO yok + COG yok + baslangic yonu yok)
            # sahte 0 derece ile direksiyon KIRMA - son direksiyonu koru.
            # Bu "bekleme" degil; pratikte olusmaz cunku baslangic yonu hep var.
            if filtered_heading is None:
                if now - last_hdg_warn_t > 2.0:
                    print("[WARN] Hicbir yon kaynagi yok; direksiyon son degerinde tutuluyor.")
                    last_hdg_warn_t = now
                continue
            current_heading = filtered_heading

            if now - last_ofset_print_t > 3.0 and pusula_ofset is not None:
                print(f"[KALIBRE] {ham_ad} ofseti = {pusula_ofset:.1f} derece "
                      f"(agirlik {ofset_n:.0f}, tutarlilik {math.hypot(ofset_sin, ofset_cos)/ofset_n:.2f})")
                last_ofset_print_t = now

            # 1) Aracin rotadaki EN YAKIN noktasini bul.
            idx, cross_track = find_closest_idx(waypoints, current_lat, current_lon, idx)

            # 2) Rota uzerinde LOOKAHEAD_M metre ilerideki noktayi hedef al.
            #    DIKKAT: Hedef her zaman GERCEK rotadan secilir; ekrandaki
            #    duzlestirme sadece gorsel efekttir.
            target_idx = find_lookahead_target(waypoints, idx, LOOKAHEAD_M)
            target_lat, target_lon, _ = waypoints[target_idx]

            dist = haversine(current_lat, current_lon, target_lat, target_lon)

            # Bitis kontrolu
            finish_dist = haversine(current_lat, current_lon,
                                    waypoints[last_wp_i][0], waypoints[last_wp_i][1])
            if idx >= last_wp_i - 2 and finish_dist < FINISH_DIST:
                print("[INFO] Rota tamamlandi. Direksiyon ortalaniyor, arac duruyor.")
                current_steering = 1301
                current_speed = 500
                finished = True
                break

            # --- Cizim ---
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
            heading_rad = math.radians(current_heading)
            hx = int(car_x + heading_len * math.sin(heading_rad))
            hy = int(car_y - heading_len * math.cos(heading_rad))
            cv2.line(img, (car_x, car_y), (hx, hy), (0, 0, 255), 2)

            # HAM PUSULA yonu (gri, kesikli gibi kisa): duzeltmenin ne kadar
            # dondurdugu ekranda net gorunsun diye ayrica ciziliyor
            if ham_yon is not None:
                prad = math.radians(ham_yon)
                px = int(car_x + 22 * math.sin(prad))
                py = int(car_y - 22 * math.cos(prad))
                cv2.line(img, (car_x, car_y), (px, py), (150, 150, 150), 1)

            ofs_txt = f"{pusula_ofset:.1f}" if pusula_ofset is not None else "olculuyor"
            ham_txt = f"{ham_yon:.0f}" if ham_yon is not None else "-"
            cog_txt = f"{res.course:.0f}" if res.course is not None else "-"
            cv2.putText(img, f"yon {current_heading:.0f} ({hdg_kaynak})  {ham_ad} {ham_txt}  "
                             f"GPS-rota {cog_txt}  ofset {ofs_txt}",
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

            cv2.imshow("Arac ve Rota", img)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                current_steering = 1301
                current_speed = 500
                break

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
            end_img = draw_route_map(waypoints, coords, img_w, img_h, pist_points)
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
            stop_img = draw_route_map(waypoints, coords, img_w, img_h, pist_points)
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