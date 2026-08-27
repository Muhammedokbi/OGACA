"""main.py'nin AYNI rotayi/mantigi kullanan, GERCEK ARACA HICBIR SEY
GONDERMEYEN onizleme simulasyonu.

main.py'yi DEGISTIRMEDEN, oradaki fonksiyonlari (read_waypoints,
draw_route_map, find_lookahead_target, ...) DOGRUDAN import edip kullanir -
rota cizimi/mantigi iki dosyada birbirinden SAPMASIN diye. Sadece:
  - GPS/MQTT/ROS'a hic ihtiyaci yok - arac SENTETIK olarak rota uzerinde
    sabit bir hizla ilerletilir (gercek GPS/Kalman/heading YOK).
  - main.py'nin ZATEN OKUDUGU ayni dosyalari okur: gps_log.csv,
    bekleme_noktalari.csv, aksiyon_noktalari.csv.
  - main.py'nin GERCEK DUR/SERBEST kanalina (port 5008) GERCEK bir sunucu
    acar - yani zed_tabela.py/engel_zed_gozlemci.py CALIŞIYORSA (gercek
    kameraya bakarak) kirmizi isik/yaya gecidi gibi GERCEK tespitler bu
    simulasyonu da GERCEKTEN durdurur/baslatir - "nasil tepki verecek"
    sorusu CANLI test edilebilir.
  - ENGEL KAPAT/AC ve LIDAR KAPAT/AC aksiyon noktalari sadece EKRANDA
    GOSTERILIR - main.py'deki gibi GERCEKTEN rslidar_sdk surecini
    kapatip/acmaz (bu bir onizleme, gercek donanima DOKUNMAZ).

DIKKAT: main.py GERCEKTEN calisiyorsa port 5008'i O tutuyor olur - bu
script o zaman ACILMAZ (asagida kontrol edilip acikca soylenir). Yani bu
scripti ya main.py YERINE (onizleme icin) ya da main.py hic CALISMAZKEN
kullan.

Calistirma:
    cd gps && python3 main_simulasyon.py [rota.csv]
Cikis: ESC (pencere aktifken) ya da Ctrl+C.
"""
import socket
import sys
import time

import cv2
import numpy as np

from main import (ENGEL_MESAFE_SEBEP_ONEKI, draw_route_map,
                  find_lookahead_target, haversine,
                  latlon_to_xy, read_aksiyon_noktalari,
                  read_bekleme_noktalari, read_waypoints, rota_duz_mu)
from engel_durum_kanali import EngelDurumSunucusu

ENGEL_DURUM_PORT = 5008          # main.py'deki ile AYNI
SIM_HIZ_MS = 1.3                 # sentetik arac hizi (m/s) - gercekci bir yuruyus/yavas surus hizi
LOOKAHEAD_M = 3.0                # main.py'deki LOOKAHEAD_M ile AYNI (sadece hedef/cizim icin)
FINISH_DIST = 1.0
BEKLEME_ESIK_M = 1.0
AKSIYON_ESIK_M = 1.0
KARE_ARALIGI_S = 0.05            # ~20 fps ekran guncelleme

PENCERE_ADI = "SIMULASYON - main.py onizleme (GERCEGE GONDERILMEZ)"

# arayuz/harita.py'deki AKSIYON_RENK/AKSIYON_KISA_AD ile AYNI (BGR'a
# cevrilmis) - haritadaki gorunum ile bu pencere ayni olsun diye.
AKSIYON_RENK_BGR = {
    "engel_kapat": (77, 77, 255),
    "engel_ac": (136, 255, 77),
    "lidar_kapat": (77, 184, 255),
    "lidar_ac": (255, 210, 77),
}
AKSIYON_KISA_AD = {
    "engel_kapat": "ENGEL KAPAT",
    "engel_ac": "ENGEL AC",
    "lidar_kapat": "LIDAR KAPAT",
    "lidar_ac": "LIDAR AC",
}
BEKLEME_RENK_BGR = (241, 111, 188)


def _noktalari_isaretle(img, coords, img_w, img_h,
                        bekleme_noktalari, aksiyon_noktalari):
    """bekleme/aksiyon noktalarini haritadaki (arayuz/harita.py) GIBI
    isaretler - boylece bu pencere ile arayuzdeki harita gorunumu ayni
    noktalari gosterir."""
    for (lat, lon, saniye) in bekleme_noktalari:
        x, y = latlon_to_xy(lat, lon, *coords, img_w, img_h)
        cv2.circle(img, (x, y), 6, BEKLEME_RENK_BGR, 2)
        cv2.putText(img, f"{saniye:g}s", (x + 8, y - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, BEKLEME_RENK_BGR, 1)
    for (lat, lon, tur) in aksiyon_noktalari:
        x, y = latlon_to_xy(lat, lon, *coords, img_w, img_h)
        renk = AKSIYON_RENK_BGR.get(tur, (255, 255, 255))
        cv2.rectangle(img, (x - 6, y - 6), (x + 6, y + 6), renk, 2)
        cv2.putText(img, AKSIYON_KISA_AD.get(tur, tur), (x + 8, y + 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, renk, 1)


def _arac_konumu(waypoints, idx, seg_ilerleme_m):
    """idx (mevcut segmentin baslangic noktasi) + o segment uzerinde simdiye
    kadar alinan mesafeden (seg_ilerleme_m) ARACIN GERCEK ara-nokta konumunu
    (lat, lon) ve o segmentin uzunlugunu dondurur. Onceki surum sadece
    waypoint'ten waypoint'e ZIPLIYORDU (adim mesafesi genelde iki nokta
    arasindaki mesafeden kucuk oldugu icin arac HIC ilerlemiyormus gibi
    goruniyordu) - burada segment icinde DOGRUSAL interpolasyon yapilir."""
    if idx >= len(waypoints) - 1:
        lat, lon, _ = waypoints[-1]
        return lat, lon, 0.0
    lat1, lon1, _ = waypoints[idx]
    lat2, lon2, _ = waypoints[idx + 1]
    seg_len = haversine(lat1, lon1, lat2, lon2)
    frac = min(1.0, seg_ilerleme_m / seg_len) if seg_len > 1e-6 else 0.0
    return lat1 + (lat2 - lat1) * frac, lon1 + (lon2 - lon1) * frac, seg_len


def _port_dolu_mu(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.settimeout(0.3)
    try:
        return s.connect_ex(("127.0.0.1", port)) == 0
    finally:
        s.close()


def main():
    route_csv = sys.argv[1] if len(sys.argv) > 1 else "gps_log.csv"
    pist_csv = "duzenlenmis_gps_verisi.csv"

    if _port_dolu_mu(ENGEL_DURUM_PORT):
        print(f"[SIM][HATA] Port {ENGEL_DURUM_PORT} zaten dolu - main.py GERCEKTEN "
              "calisiyor olabilir. Bu simulasyonu ya main.py'yi durdurup ya da "
              "main.py hic calismazken calistir (ikisi AYNI ANDA olmaz).")
        return

    try:
        waypoints = read_waypoints(route_csv)
    except FileNotFoundError:
        print(f"[SIM][HATA] Rota dosyasi bulunamadi: {route_csv}")
        return
    if not waypoints:
        print("[SIM][HATA] Waypoints bos.")
        return

    try:
        pist_points = [(p[0], p[1]) for p in read_waypoints(pist_csv)]
    except FileNotFoundError:
        # main.py'nin okudugu duzenlenmis_gps_verisi.csv su an diskte yok -
        # arayuz/harita.py'nin "kayit" haritasindaki arka plan dosyasi olan
        # gebze.csv'ye dusuluyor (adimlar.py: harita_bul("kayit")["arka"]),
        # boylece bu pencere ile arayuzdeki harita AYNI arka plani gosterir.
        try:
            pist_points = [(p[0], p[1]) for p in read_waypoints("gebze.csv")]
        except FileNotFoundError:
            pist_points = []

    bekleme_noktalari = read_bekleme_noktalari("bekleme_noktalari.csv")
    bekleme_ziyaret = [False] * len(bekleme_noktalari)
    aksiyon_noktalari = read_aksiyon_noktalari("aksiyon_noktalari.csv")
    aksiyon_ziyaret = [False] * len(aksiyon_noktalari)
    print(f"[SIM] Rota: {route_csv} ({len(waypoints)} nokta) | "
          f"{len(bekleme_noktalari)} bekleme noktasi | "
          f"{len(aksiyon_noktalari)} aksiyon noktasi")

    all_pts = [(wp[0], wp[1]) for wp in waypoints] + pist_points
    lats = [p[0] for p in all_pts]
    lons = [p[1] for p in all_pts]
    coords = (min(lats), max(lats), min(lons), max(lons))
    img_w, img_h = 800, 600

    engel_durum = EngelDurumSunucusu(ENGEL_DURUM_PORT).basla()
    print(f"[SIM] {ENGEL_DURUM_PORT} portunda DUR/SERBEST dinleniyor - "
          "zed_tabela.py/engel_zed_gozlemci.py GERCEKTEN calisiyorsa "
          "gercek tespitler bu simulasyonu da durdurur/baslatir.")

    cv2.namedWindow(PENCERE_ADI)

    idx = 0
    seg_ilerleme_m = 0.0
    engel_devre_disi = False
    son_engel_sebep = None
    son_engel_zaman_wall = 0.0
    son_durum_metni = ""
    tamamlandi = False

    try:
        while True:
            car_lat, car_lon, seg_len = _arac_konumu(waypoints, idx, seg_ilerleme_m)

            # --- Aksiyon noktalari (SADECE GOSTERIM - gercek rslidar/engel
            # surecine DOKUNULMAZ) ---
            for ai, (a_lat, a_lon, a_tur) in enumerate(aksiyon_noktalari):
                if aksiyon_ziyaret[ai]:
                    continue
                if haversine(car_lat, car_lon, a_lat, a_lon) > AKSIYON_ESIK_M:
                    continue
                aksiyon_ziyaret[ai] = True
                if a_tur == "engel_kapat":
                    engel_devre_disi = True
                elif a_tur == "engel_ac":
                    engel_devre_disi = False
                son_durum_metni = f"AKSIYON: {a_tur} (yalnizca onizleme, gercek surece dokunulmadi)"
                print(f"[SIM] {son_durum_metni}")

            # --- Bekleme noktalari - main.py'deki GIBI gercekten bekler ---
            for bi, (b_lat, b_lon, b_saniye) in enumerate(bekleme_noktalari):
                if bekleme_ziyaret[bi]:
                    continue
                if haversine(car_lat, car_lon, b_lat, b_lon) > BEKLEME_ESIK_M:
                    continue
                bekleme_ziyaret[bi] = True
                print(f"[SIM] BEKLEME NOKTASI -> {b_saniye:g} sn bekleniyor.")
                bekleme_bitis = time.time() + b_saniye
                while time.time() < bekleme_bitis:
                    img = draw_route_map(waypoints, coords, img_w, img_h, pist_points)
                    _noktalari_isaretle(img, coords, img_w, img_h,
                                       bekleme_noktalari, aksiyon_noktalari)
                    cv2.putText(img, f"BEKLIYOR ({bekleme_bitis - time.time():0.1f} sn)",
                                (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
                    cv2.imshow(PENCERE_ADI, img)
                    if (cv2.waitKey(20) & 0xFF) == 27:
                        raise KeyboardInterrupt

            # --- Gercek DUR/SERBEST kanali (zed_tabela.py/engel_zed_gozlemci.py) ---
            engel_durumu = engel_durum.son_durum()
            sebep_ham = engel_durumu.get("sebep") or ""
            sebepler = [s for s in sebep_ham.split(",") if s]
            sadece_mesafe = bool(sebepler) and all(
                s.startswith(ENGEL_MESAFE_SEBEP_ONEKI) for s in sebepler)
            yoksay = engel_devre_disi and sadece_mesafe

            if engel_durumu["durum"] == "DUR" and not yoksay:
                son_engel_sebep = engel_durumu.get("sebep")
                son_engel_zaman_wall = time.time()
                img = np.zeros((img_h, img_w, 3), dtype=np.uint8)
                cv2.putText(img, f"DUR: {son_engel_sebep or '?'}",
                            (img_w // 2 - 200, img_h // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
                cv2.putText(img, "(GERCEK DUR/SERBEST kanalindan geldi - "
                                 "onizleme, araca komut gitmiyor)",
                            (10, img_h - 15), cv2.FONT_HERSHEY_SIMPLEX,
                            0.45, (150, 150, 150), 1)
                cv2.imshow(PENCERE_ADI, img)
                if (cv2.waitKey(50) & 0xFF) == 27:
                    break
                continue

            if tamamlandi:
                break

            # --- Sentetik ilerleme: GPS/Kalman/heading YOK, arac SIM_HIZ_MS
            # m/s ile rota uzerinde SEGMENT ICINDE INTERPOLE EDILEREK
            # ilerletilir (waypoint'ten waypoint'e degil - waypoint'ler
            # arasi mesafe adim mesafesinden buyuk oldugunda arac hic
            # ilerlemiyormus gibi goruniyordu). ---
            seg_ilerleme_m += SIM_HIZ_MS * KARE_ARALIGI_S
            while idx < len(waypoints) - 1 and seg_len > 1e-6 and seg_ilerleme_m >= seg_len:
                seg_ilerleme_m -= seg_len
                idx += 1
                if idx < len(waypoints) - 1:
                    seg_len = haversine(waypoints[idx][0], waypoints[idx][1],
                                        waypoints[idx + 1][0], waypoints[idx + 1][1])

            car_lat, car_lon, seg_len = _arac_konumu(waypoints, idx, seg_ilerleme_m)
            finish_dist = haversine(car_lat, car_lon, waypoints[-1][0], waypoints[-1][1])
            if idx >= len(waypoints) - 2 and finish_dist < FINISH_DIST:
                tamamlandi = True

            target_idx = find_lookahead_target(waypoints, idx, LOOKAHEAD_M)
            target_lat, target_lon, _ = waypoints[max(idx, target_idx - 1)]

            img = draw_route_map(waypoints, coords, img_w, img_h, pist_points)
            _noktalari_isaretle(img, coords, img_w, img_h,
                               bekleme_noktalari, aksiyon_noktalari)
            car_x, car_y = latlon_to_xy(car_lat, car_lon, *coords, img_w, img_h)
            tgt_x, tgt_y = latlon_to_xy(target_lat, target_lon, *coords, img_w, img_h)
            cv2.circle(img, (car_x, car_y), 8, (0, 0, 255), -1)
            cv2.circle(img, (tgt_x, tgt_y), 8, (0, 255, 0), 2)

            duz = rota_duz_mu(waypoints, idx)
            cv2.putText(img, f"SIMULASYON | konum {car_lat:.7f},{car_lon:.7f} | "
                             f"{'DUZ' if duz else 'VIRAJ'} | idx {idx}/{len(waypoints)-1}",
                        (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
            if son_engel_sebep and time.time() - son_engel_zaman_wall < 10.0:
                cv2.putText(img, f"son DUR sebebi: {son_engel_sebep}", (10, 45),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 1)
            if son_durum_metni:
                cv2.putText(img, son_durum_metni, (10, 65),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 0), 1)
            if tamamlandi:
                cv2.putText(img, "ROTA TAMAMLANDI (ESC ile cik)", (200, img_h // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)

            cv2.imshow(PENCERE_ADI, img)
            if (cv2.waitKey(1) & 0xFF) == 27:
                break

            time.sleep(KARE_ARALIGI_S)
    except KeyboardInterrupt:
        print("[SIM] durduruldu.")
    finally:
        engel_durum.kapat()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
