"""ROTA KAYDEDICI - araci elle surup gectigin yolu CSV'ye yazar.

Eskiden pymavlink ile /dev/ttyACM0'i aciyordu; ARTIK O SEKILDE CALISMIYOR
cunku mavros portu tutuyor. Bu surum konumu ROS'tan aliyor (ros_kaynak.py),
boylece mavros ve LIO-SAM calisirken de kayit alinabiliyor.

CSV formati DEGISMEDI:  timestamp, lat, lon, alt_m, heading
Bu yuzden eski rotalar ve main.py hicbir degisiklik olmadan calisir.

Iki fark (ikisi de bilerek):
  * heading sutununa artik GPS'in gercek gidis yonu (COG) yaziliyor, manyetik
    pusula degil. main.py bu sutunu zaten okumuyor; ama bakarken dogru olsun.
  * Arac dururken ayni noktadan yuzlerce satir YAZILMIYOR. Eski kayitlarda bu
    yigilma rotayi bozuyordu (64 satirin 40'i ayni noktaydi, arac "nokta
    gecildi" sayacini bir anda tuketip programi bitiriyordu). Sadece
    MIN_ARALIK_M'den fazla ilerleyince yeni nokta yazilir.

KULLANIM:
    python3 konum.py                  # gps_log1.csv, gps_log2.csv, ... (her calistirmada yeni dosya)
    python3 konum.py rota.csv         # rota1.csv, rota2.csv, ...
    Ctrl+C ile bitir.
"""

import csv
import math
import os
import sys
import time

from ros_kaynak import RosKaynak

MIN_ARALIK_M = 0.5      # bu mesafeden yakin noktalar kaydedilmez (yigilma onleme)


def haversine(lat1, lon1, lat2, lon2):
    R = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp/2)**2 + math.cos(p1)*math.cos(p2)*math.sin(dl/2)**2
    return 2 * R * math.asin(math.sqrt(a))


def yeni_dosya_adi(taban):
    kok, uzanti = os.path.splitext(taban)
    i = 1
    while os.path.isfile(f"{kok}{i}{uzanti}"):
        i += 1
    return f"{kok}{i}{uzanti}"


def main():
    taban = sys.argv[1] if len(sys.argv) > 1 else 'gps_log.csv'
    csv_filename = yeni_dosya_adi(taban)

    print(f"[INFO] ROS kaynagi baslatiliyor... (cikis dosyasi: {csv_filename})")
    rk = RosKaynak(node_adi="rota_kaydedici").baslat()

    if not rk.bekle_gps(10.0):
        print("[ERROR] mavros GPS mesaji gelmedi (10s).")
        print("        Kontrol: ros2 topic hz /mavros/global_position/raw/fix")
        rk.kapat()
        return

    print(f"[INFO] GPS hazir (fix tipi {rk.fix_type}; 6=RTK fixed, 5=RTK float).")
    print("[INFO] Kayit basladi. Araci sur. Bitirmek icin Ctrl+C.")
    print(f"[INFO] Ayni noktada beklerken satir yazilmaz (min {MIN_ARALIK_M} m aralik).\n")

    log_file = open(csv_filename, 'w', newline='')
    csv_writer = csv.writer(log_file)
    csv_writer.writerow(['timestamp', 'lat', 'lon', 'alt_m', 'heading'])

    son_lat = son_lon = None
    sayi = 0
    toplam_m = 0.0
    son_bilgi = 0.0
    atlanan = 0

    try:
        while True:
            fix = rk.yeni_gps()
            if fix is None:
                time.sleep(0.05)
                continue

            if not fix.fix_var:
                print("[WARN] GPS fix gecersiz, atlaniyor.")
                continue

            # Yigilma onleme: yeterince ilerlemediyse yazma
            if son_lat is not None:
                d = haversine(son_lat, son_lon, fix.lat, fix.lon)
                if d < MIN_ARALIK_M:
                    atlanan += 1
                    simdi = time.time()
                    if simdi - son_bilgi > 2.0:
                        print(f"  [bekleniyor] arac {MIN_ARALIK_M} m ilerlemedi "
                              f"({atlanan} olcum atlandi)")
                        son_bilgi = simdi
                    continue
                toplam_m += d

            # heading: GPS'in gercek gidis yonu (dururken bilinmez -> 0)
            hdg = fix.cog if fix.cog is not None else 0.0
            csv_writer.writerow([f"{time.time():.2f}", f"{fix.lat:.7f}", f"{fix.lon:.7f}",
                                 "0.00", f"{hdg:.2f}"])
            log_file.flush()

            son_lat, son_lon = fix.lat, fix.lon
            sayi += 1
            atlanan = 0
            print(f"[{sayi:4d}] {fix.lat:.7f}, {fix.lon:.7f}  yon {hdg:6.2f}  "
                  f"hiz {fix.hiz:4.2f} m/s  sigma {fix.sigma:.2f}m  toplam {toplam_m:6.1f} m")

    except KeyboardInterrupt:
        print("\n[INFO] Kayit durduruldu.")

    finally:
        log_file.close()
        rk.kapat()
        print(f"[INFO] {sayi} nokta yazildi, toplam {toplam_m:.1f} metre -> {csv_filename}")
        if sayi < 5:
            print("[WARN] Cok az nokta kaydedildi. Arac gercekten hareket etti mi?")


if __name__ == "__main__":
    main()
