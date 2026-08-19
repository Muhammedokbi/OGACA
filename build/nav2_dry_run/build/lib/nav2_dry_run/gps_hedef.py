#!/usr/bin/env python3
"""GPS lat/lon hedefini Nav2'ye (NavigateToPose) yollar.

NEDEN GEREKLI: Nav2'nin global planlayicisi SADECE aktif bir hedefi
varken /plan uretir. Kimse hedef vermezse (RViz'de "2D Goal Pose" ile elle
tiklanmadikca) /plan hic olusmaz, dolayisiyla stable_gps_path/kacis rotasi
da HICBIR ZAMAN yayinlanmaz - ya da elle cok yakin bir yere tiklanirsa rota
komik derecede kisa cikar.

Bu betik, mevcut CANLI GPS fix + /nav2_dry_run/odometry (map cercevesindeki
anlik konum) ciftini referans alip hedef lat/lon ile mevcut lat/lon
arasindaki dogu/kuzey farkini (duz-dunya yaklasimi; birkac yuz metrede
gps/main.py'nin de kullandigi hesapla ayni hassasiyette) mevcut map x,y'ye
ekleyerek hedefin map cercevesindeki x,y'sini bulur ve Nav2'ye yollar.

Boylece Nav2 BASTAN itibaren tam rotanin sonuna kadar (ya da verilen
noktaya kadar) genis/uzun bir global plan hesaplar - kaydedilmis GPS
rotasinin ("arkadaki" noktalar) tamamini kapsar.

Kullanim:
    ros2 run nav2_dry_run navgoal_gps LAT LON
    ros2 run nav2_dry_run navgoal_gps --csv /home/lagaca/MERVE/gps/gps_log.csv
"""

import argparse
import csv
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import NavSatFix

from .avoidance_geometry import yaw_from_quaternion
from .navgoal import NavGoalClient

R_DUNYA = 6371000.0
FIX_TOPIC = "/mavros/global_position/raw/fix"
ODOM_TOPIC = "/nav2_dry_run/odometry"


def dogu_kuzey_farki(lat0, lon0, lat1, lon1):
    """(lat0,lon0) -> (lat1,lon1) dogu/kuzey farki, metre (duz-dunya yaklasimi)."""
    kuzey = math.radians(lat1 - lat0) * R_DUNYA
    dogu = math.radians(lon1 - lon0) * R_DUNYA * math.cos(math.radians(lat0))
    return dogu, kuzey


def son_nokta_oku(csv_yolu):
    """CSV'deki SON gecerli (lat, lon) noktasini doner (bkz. gps/main.py read_waypoints)."""
    son = None
    with open(csv_yolu, newline="") as f:
        okuyucu = csv.reader(f)
        next(okuyucu, None)
        for satir in okuyucu:
            try:
                if len(satir) >= 5:
                    lat, lon = float(satir[1]), float(satir[2])
                else:
                    lat, lon = float(satir[0]), float(satir[1])
            except (ValueError, IndexError):
                continue
            if abs(lat) < 1.0 or abs(lon) < 1.0:
                continue
            son = (lat, lon)
    if son is None:
        raise SystemExit(f"HATA: {csv_yolu} icinde gecerli nokta yok.")
    return son


class CanliKonum(Node):
    """Hedefi map cercevesine cevirmek icin anlik GPS fix + odometry bekler."""

    def __init__(self):
        super().__init__("navgoal_gps_konum")
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=10,
                         durability=DurabilityPolicy.VOLATILE)
        self.fix = None
        self.odom = None
        self.create_subscription(NavSatFix, FIX_TOPIC, self._fix_geldi, qos)
        self.create_subscription(Odometry, ODOM_TOPIC, self._odom_geldi, qos)

    def _fix_geldi(self, m):
        self.fix = m

    def _odom_geldi(self, m):
        self.odom = m

    def bekle(self, timeout_s=10.0):
        son = time.monotonic() + timeout_s
        while rclpy.ok() and (self.fix is None or self.odom is None):
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() >= son:
                return False
        return True


def main(args=None):
    ap = argparse.ArgumentParser(description="GPS lat/lon hedefini Nav2'ye yollar.")
    ap.add_argument("lat", nargs="?", type=float, help="hedef enlem")
    ap.add_argument("lon", nargs="?", type=float, help="hedef boylam")
    ap.add_argument("--csv", help="rota CSV'sinin SON noktasi hedef alinir")
    ns = ap.parse_args(args if args is not None else sys.argv[1:])

    if ns.csv:
        hedef_lat, hedef_lon = son_nokta_oku(ns.csv)
    elif ns.lat is not None and ns.lon is not None:
        hedef_lat, hedef_lon = ns.lat, ns.lon
    else:
        print("Kullanim: navgoal_gps LAT LON  |  navgoal_gps --csv rota.csv")
        return

    rclpy.init()
    konum = CanliKonum()
    print(f"[INFO] {FIX_TOPIC} + {ODOM_TOPIC} bekleniyor...")
    if not konum.bekle():
        print(f"HATA: GPS fix / odometry gelmedi (10s). "
              "MAVROS + gps_fix_odom_bridge (Nav2 dry run) calisiyor mu?")
        konum.destroy_node()
        rclpy.shutdown()
        raise SystemExit(2)

    lat0, lon0 = konum.fix.latitude, konum.fix.longitude
    x0 = konum.odom.pose.pose.position.x
    y0 = konum.odom.pose.pose.position.y
    dogu, kuzey = dogu_kuzey_farki(lat0, lon0, hedef_lat, hedef_lon)
    hedef_x, hedef_y = x0 + dogu, y0 + kuzey
    mesafe = math.hypot(dogu, kuzey)

    # DIKKAT: yaw'i hedefe olan geometrik yon (atan2(kuzey,dogu)) YAPMA.
    # SmacPlannerHybrid (DUBIN) hem baslangic HEM bitis yonunu KESIN olarak
    # saglamak zorunda; o geometrik yon aracin o anki gercek yonuyle uyusmuyorsa
    # planlayici hedefe "doğru yönden" varmak icin buyuk bir TAKLA/DONGU
    # ciziyordu (sahada gozlemlendi). Bunun yerine aracin O ANKI gercek
    # yonunu hedef yonu olarak veriyoruz - "su an nereye bakiyorsan oraya
    # bakarak var" - boylece planlayici zorlanmadan duz/dogal bir yol ciziyor.
    o = konum.odom.pose.pose.orientation
    yaw = yaw_from_quaternion(o.x, o.y, o.z, o.w)

    print(f"[INFO] Mevcut GPS ({lat0:.7f},{lon0:.7f}) -> "
          f"hedef GPS ({hedef_lat:.7f},{hedef_lon:.7f})")
    print(f"[INFO] Mevcut map ({x0:.2f},{y0:.2f}) -> "
          f"hedef map ({hedef_x:.2f},{hedef_y:.2f})  mesafe={mesafe:.1f} m  "
          f"hedef yonu={math.degrees(yaw):.0f} derece (aracin su anki yonu)")

    konum.destroy_node()

    node = NavGoalClient()
    try:
        kod = node.send_goal(hedef_x, hedef_y, yaw)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if kod:
        raise SystemExit(kod)


if __name__ == "__main__":
    main()
