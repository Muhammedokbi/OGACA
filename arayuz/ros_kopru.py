#!/usr/bin/env python3
"""ROS -> arayuz koprusu.

Arayuz (tkinter) ROS ortami olmadan calisiyor. Bu betik ise SOURCE EDILMIS
bir bash icinde ayri surec olarak calisir, topic'leri dinler ve her ~0.3 sn'de
bir satir JSON basar. Arayuz bu satirlari okuyup sol paneli gunceller.

Yalnizca DINLER; hicbir sey yayinlamaz, servis cagirmaz (yayin hizi istegini
gps/main.py yapiyor, iki yerden istemeye gerek yok).

Tek basina da calisir:  python3 ros_kopru.py
"""

import json
import math
import sys
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32, String

try:
    from mavros_msgs.msg import GPSRAW
except Exception:
    GPSRAW = None

try:
    # Nav2'nin surus komutu (haraket/cpp/merve_surus_koprusu bunu okuyor)
    from nav2_dry_run_msgs.msg import MerveCommand
except Exception:
    MerveCommand = None

try:
    from nav2_dry_run_msgs.msg import StableGpsPath
except Exception:
    StableGpsPath = None

IMU_TOPIC = "/mavros/imu/data"
FIX_TOPIC = "/mavros/global_position/raw/fix"
VEL_TOPIC = "/mavros/global_position/raw/gps_vel"
ODOM_TOPIC = "/lio_sam/mapping/odometry"
GPSRAW_TOPIC = "/mavros/gpsstatus/gps1/raw"
MERVE_TOPIC = "/merve"
KACINMA_TOPIC = "/nav2_avoidance/state"
STABLE_GPS_TOPIC = "/nav2_dry_run/stable_gps_path"
ESCAPE_GPS_TOPIC = "/nav2_avoidance/escape_gps_path"

# EK GUVENLIK: guvenlik_kapisi.py'nin bagimsiz LiDAR hard-stop katmani.
GUVENLIK_DURUM_TOPIC = "/guvenlik/durum"
GUVENLIK_MESAFE_TOPIC = "/guvenlik/mesafe"
GUVENLIK_NOKTA_TOPIC = "/guvenlik/nokta"

# rslidar_sdk'nin HAM ciktisi - guvenlik_kapisi.py ile AYNI kaynak. LIO-SAM/
# pointcloud_to_laserscan calismasa bile (sadece rslidar_sdk acik olsa bile)
# gorsellestirme calisir.
CLOUD_TOPIC = "/rslidar_points"

# guvenlik_kapisi.yaml ile ayni sabit donusum + yukseklik bandi: nokta
# bulutunu arac govdesi (on=+x, sol=+y) cercevesine tasir, zemin/tavani eler.
SCAN_TO_BASE_X = 0.124
SCAN_TO_BASE_Y = 0.0
LIDAR_MIN_YUKSEKLIK = -0.4
LIDAR_MAX_YUKSEKLIK = 0.3

LIDAR_MAX_NOKTA = 240    # arayuze gonderilecek en fazla nokta bulutu noktasi

YAYIN_ARALIGI = 0.3      # saniye; arayuze kac saniyede bir satir gonderilir
HZ_PENCERESI = 3.0       # saniye; Hz bu pencereden hesaplanir
BAYAT = 2.0              # saniye; bu sureden eski veri "yok" sayilir
GUVENLIK_BAYAT = 1.0     # saniye; ek guvenlik/lidar verisi icin (daha yuksek hizli)


def quat_to_pusula(x, y, z, w):
    """Quaternion -> pusula acisi (derece, kuzeyden saat yonunde). ROS ENU."""
    yaw_enu = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return (90.0 - math.degrees(yaw_enu)) % 360.0


class HzSayaci:
    """Kayan pencere ile yayin frekansi."""

    def __init__(self, pencere=HZ_PENCERESI):
        self.pencere = pencere
        self.damgalar = deque()
        self.toplam = 0

    def vur(self):
        simdi = time.monotonic()
        self.damgalar.append(simdi)
        self.toplam += 1
        sinir = simdi - self.pencere
        while self.damgalar and self.damgalar[0] < sinir:
            self.damgalar.popleft()

    @property
    def hz(self):
        simdi = time.monotonic()
        sinir = simdi - self.pencere
        while self.damgalar and self.damgalar[0] < sinir:
            self.damgalar.popleft()
        if len(self.damgalar) < 2:
            return 0.0
        araligi = self.damgalar[-1] - self.damgalar[0]
        if araligi <= 0:
            return 0.0
        return (len(self.damgalar) - 1) / araligi

    @property
    def son_veri_yasi(self):
        if not self.damgalar:
            return float("inf")
        return time.monotonic() - self.damgalar[-1]


class Kopru(Node):
    def __init__(self):
        super().__init__("merve_arayuz_koprusu")

        # DIKKAT: mavros ve LIO-SAM BEST_EFFORT yayinliyor. Varsayilan RELIABLE
        # abonelikle "incompatible QoS" olur ve TEK MESAJ BILE GELMEZ.
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST,
                         depth=10,
                         durability=DurabilityPolicy.VOLATILE)

        self.imu_hz = HzSayaci()
        self.fix_hz = HzSayaci()
        self.odom_hz = HzSayaci()

        self.lat = None
        self.lon = None
        self.fix_var = False
        self.sigma = None
        self.hiz = 0.0
        self.cog = None
        self.yon = None
        self.fix_type = None
        self.uydu = None

        # Nav2 surus komutu + engelden kacinma durumu
        self.merve_hz = HzSayaci()
        self.merve = None
        self.kacinma = None
        self.kacinma_t = 0.0

        # Nav2'nin verdigi GPS rotalari (latched; sadece route_id degisince
        # yeniden gonderilir)
        self.stable_gps = []
        self.stable_gps_id = None
        self.escape_gps = []
        self.escape_gps_id = None

        # Ek guvenlik (guvenlik_kapisi.py) + LiDAR nokta bulutu gorsellestirme
        self.guvenlik_durum = None
        self.guvenlik_t = 0.0
        self.guvenlik_mesafe = None
        self.guvenlik_nokta = None       # (x, y) arac govdesi cercevesinde
        self.guvenlik_nokta_t = 0.0
        self.scan_noktalari = []         # [[x, y], ...] arac govdesi cercevesinde
        self.scan_t = 0.0

        self.create_subscription(Imu, IMU_TOPIC, self._imu, qos)
        self.create_subscription(NavSatFix, FIX_TOPIC, self._fix, qos)
        self.create_subscription(TwistStamped, VEL_TOPIC, self._vel, qos)
        self.create_subscription(Odometry, ODOM_TOPIC, self._odom, qos)
        self.create_subscription(String, KACINMA_TOPIC, self._kacinma, qos)
        self.create_subscription(String, GUVENLIK_DURUM_TOPIC, self._guvenlik_durum, qos)
        self.create_subscription(Float32, GUVENLIK_MESAFE_TOPIC, self._guvenlik_mesafe, qos)
        self.create_subscription(PointStamped, GUVENLIK_NOKTA_TOPIC, self._guvenlik_nokta, qos)
        self.create_subscription(PointCloud2, CLOUD_TOPIC, self._bulut, qos)
        if GPSRAW is not None:
            self.create_subscription(GPSRAW, GPSRAW_TOPIC, self._gpsraw, qos)
        if MerveCommand is not None:
            self.create_subscription(MerveCommand, MERVE_TOPIC, self._merve, qos)
        if StableGpsPath is not None:
            latched_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                     history=HistoryPolicy.KEEP_LAST, depth=1)
            self.create_subscription(StableGpsPath, STABLE_GPS_TOPIC,
                                     self._stable_gps, latched_qos)
            self.create_subscription(StableGpsPath, ESCAPE_GPS_TOPIC,
                                     self._escape_gps, latched_qos)

        self.create_timer(YAYIN_ARALIGI, self._yaz)

    # --------------------------------------------------------- geri cagrilar
    def _imu(self, m):
        self.imu_hz.vur()

    def _fix(self, m):
        self.fix_hz.vur()
        self.lat = m.latitude
        self.lon = m.longitude
        self.fix_var = (m.status.status >= 0 and
                        not (abs(m.latitude) < 1.0 and abs(m.longitude) < 1.0))
        var = m.position_covariance[0]
        self.sigma = max(0.05, math.sqrt(var)) if var and var > 0 else None

    def _vel(self, m):
        ve, vn = m.twist.linear.x, m.twist.linear.y
        self.hiz = math.hypot(ve, vn)
        self.cog = ((math.degrees(math.atan2(ve, vn)) + 360.0) % 360.0
                    if self.hiz >= 0.4 else None)

    def _odom(self, m):
        self.odom_hz.vur()
        o = m.pose.pose.orientation
        self.yon = quat_to_pusula(o.x, o.y, o.z, o.w)

    def _gpsraw(self, m):
        self.fix_type = int(m.fix_type)
        self.uydu = int(getattr(m, "satellites_visible", 0))

    def _merve(self, m):
        self.merve_hz.vur()
        self.merve = {
            "durum": m.state,
            "yon": m.direction,
            "hiz": round(float(m.speed_mps), 2),
            "direksiyon": m.steering_direction,
            "aci": round(float(m.steering_angle_deg), 1),
            "gecerli": bool(m.ackermann_valid),
            "komut_var": bool(m.has_command),
        }

    def _stable_gps(self, m):
        if m.route_id != self.stable_gps_id:
            self.stable_gps_id = m.route_id
            self.stable_gps = [[round(p.latitude, 8), round(p.longitude, 8)]
                               for p in m.points]

    def _escape_gps(self, m):
        if m.route_id != self.escape_gps_id:
            self.escape_gps_id = m.route_id
            self.escape_gps = [[round(p.latitude, 8), round(p.longitude, 8)]
                               for p in m.points]

    def _kacinma(self, m):
        self.kacinma = m.data
        self.kacinma_t = time.monotonic()

    def _guvenlik_durum(self, m):
        self.guvenlik_durum = m.data
        self.guvenlik_t = time.monotonic()

    def _guvenlik_mesafe(self, m):
        self.guvenlik_mesafe = float(m.data)

    def _guvenlik_nokta(self, m):
        self.guvenlik_nokta = (round(m.point.x, 2), round(m.point.y, 2))
        self.guvenlik_nokta_t = time.monotonic()

    def _bulut(self, m):
        try:
            pts = point_cloud2.read_points_numpy(
                m, field_names=("x", "y", "z"), skip_nans=True
            )
        except Exception:
            return

        noktalar = []
        if pts.size:
            x_l, y_l, z_l = pts[:, 0], pts[:, 1], pts[:, 2]
            maske = (z_l >= LIDAR_MIN_YUKSEKLIK) & (z_l <= LIDAR_MAX_YUKSEKLIK)
            x = SCAN_TO_BASE_X + x_l[maske]
            y = SCAN_TO_BASE_Y + y_l[maske]
            if x.size > LIDAR_MAX_NOKTA:
                adim = max(1, x.size // LIDAR_MAX_NOKTA)
                x = x[::adim]
                y = y[::adim]
            noktalar = [[round(float(a), 2), round(float(b), 2)] for a, b in zip(x, y)]

        self.scan_noktalari = noktalar
        self.scan_t = time.monotonic()

    # ------------------------------------------------------------- cikti
    def _yaz(self):
        gps_taze = self.fix_hz.son_veri_yasi < BAYAT
        veri = {
            "t": time.time(),
            "imu_hz": round(self.imu_hz.hz, 1),
            "gps_hz": round(self.fix_hz.hz, 1),
            "lio_hz": round(self.odom_hz.hz, 1),
            "imu_toplam": self.imu_hz.toplam,
            "lat": self.lat if gps_taze else None,
            "lon": self.lon if gps_taze else None,
            "fix_var": bool(self.fix_var and gps_taze),
            "sigma": round(self.sigma, 2) if self.sigma else None,
            "hiz": round(self.hiz, 2),
            "cog": round(self.cog, 1) if self.cog is not None else None,
            "yon": (round(self.yon, 1)
                    if (self.yon is not None and self.odom_hz.son_veri_yasi < BAYAT)
                    else None),
            "fix_type": self.fix_type,
            "uydu": self.uydu,
            "merve": self.merve if self.merve_hz.son_veri_yasi < BAYAT else None,
            "merve_hz": round(self.merve_hz.hz, 1),
            "stable_gps": self.stable_gps,
            "stable_gps_id": self.stable_gps_id,
            "escape_gps": self.escape_gps,
            "escape_gps_id": self.escape_gps_id,
            "kacinma": (self.kacinma
                        if (self.kacinma is not None
                            and time.monotonic() - self.kacinma_t < 5.0)
                        else None),
            "guvenlik": ({
                "durum": self.guvenlik_durum,
                "mesafe": (round(self.guvenlik_mesafe, 2)
                           if self.guvenlik_mesafe is not None
                           and self.guvenlik_mesafe >= 0.0 else None),
                "nokta": (self.guvenlik_nokta
                          if time.monotonic() - self.guvenlik_nokta_t < GUVENLIK_BAYAT
                          else None),
            } if (self.guvenlik_durum is not None
                  and time.monotonic() - self.guvenlik_t < GUVENLIK_BAYAT) else None),
            "lidar": (self.scan_noktalari
                      if time.monotonic() - self.scan_t < GUVENLIK_BAYAT else []),
        }
        sys.stdout.write(json.dumps(veri) + "\n")
        sys.stdout.flush()


def main():
    try:
        rclpy.init()
    except Exception as e:
        sys.stdout.write(json.dumps({"hata": f"rclpy baslatilamadi: {e}"}) + "\n")
        sys.stdout.flush()
        return 1
    dugum = Kopru()
    try:
        rclpy.spin(dugum)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            dugum.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
