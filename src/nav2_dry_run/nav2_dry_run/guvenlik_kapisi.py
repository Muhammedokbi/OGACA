#!/usr/bin/env python3
"""Bagimsiz EK GUVENLIK katmani (hard e-stop).

auto_avoidance.py'den KASITLI olarak tamamen ayri ve BASIT tutuldu: Nav2'ye,
TF agacina, odometriye, LIO-SAM'e ya da Ackermann direksiyon geri
beslemesine hic bagimli degil. Tek girdisi rslidar_sdk'nin HAM nokta bulutu
(varsayilan /rslidar_points, sensor_msgs/PointCloud2) - LIO-SAM'in deskew
ettigi bulut ya da pointcloud_to_laserscan'in urettigi /scan DEGIL. Bu
sayede sadece LiDAR surucusu (rslidar_sdk) calisiyor olsa bile devrede olur;
LIO-SAM/Nav2 acik olmasa, hatta coksa bile araci korur.

Mantik:
  - On tarafta, arac genisligi kadar bir koridor icinde (varsayilan +-0.61 m,
    yani 1.22 m genislik), yerden/tavandan gelen yanlis alarmlari elemek
    icin bir yukseklik bandinda (varsayilan -0.4..0.3 m, pointcloud_to_laserscan
    ile ayni bant) en yakin nokta bulunur.
  - Nokta koridor icinde ve <= horizon_m (varsayilan 2.0 m) ise, kisa bir
    onay suresinin (trigger_confirm_s) ardindan DUR karari verilir.
  - DUR karari, engel koridordan honizon_m + release_margin_m mesafesinin
    otesine cikip bunu release_hold_s boyunca koruyana kadar KALICIDIR
    (titremeyi onlemek icin histerezis) - "engel acilana kadar bekle".
  - Nokta bulutu bayatlarsa (varsayilan 0.5 sn) VERI YOK sayilir ve GUVENLI
    TARAF secilerek yine DUR yayinlanir (sensor kaybi = dur, sensor kaybi =
    git DEGIL).

Cikislar:
  /guvenlik/dur     (std_msgs/Bool)   True ise arac KESINLIKLE durmali.
  /guvenlik/mesafe  (std_msgs/Float32) koridordaki en yakin nokta mesafesi
                     (m), yoksa -1.0.
  /guvenlik/nokta   (geometry_msgs/PointStamped) en yakin engel noktasi,
                     arac govde cercevesinde (x=on, y=sol); yoksa yayinlanmaz.
  /guvenlik/durum   (std_msgs/String) "TEMIZ" | "ENGEL" | "VERI_YOK"
"""

import math
import time
from typing import Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Float32, String


class GuvenlikKapisi(Node):

    def __init__(self):
        super().__init__("guvenlik_kapisi")

        # Ham nokta bulutu - rslidar_sdk'nin DOGRUDAN ciktisi. LIO-SAM'in
        # deskew ettigi bulut ya da pointcloud_to_laserscan'in /scan'i DEGIL.
        self.declare_parameter("cloud_topic", "/rslidar_points")

        # Arac geometrisi (auto_avoidance.yaml ile ayni: genislik 1.22 m).
        self.declare_parameter("front_x_m", 0.44)
        self.declare_parameter("half_width_m", 0.61)
        self.declare_parameter("horizon_m", 2.0)
        self.declare_parameter("padding_m", 0.05)

        # Yukseklik bandi (lidar cercevesinde, z ekseni) - zemin/tavan
        # yansimalarini eler. pointcloud_to_laserscan'in min_height/
        # max_height'iyla ayni varsayilan.
        self.declare_parameter("min_height_m", -0.4)
        self.declare_parameter("max_height_m", 0.3)

        # lidar -> arac govdesi sabit donusum (TF KULLANILMIYOR - kasitli;
        # bu katman TF agaci ayakta olmasa bile calismali). Deger
        # auto_avoidance.yaml fallback_scan_to_base_* ile ayni.
        self.declare_parameter("scan_to_base_x", 0.124)
        self.declare_parameter("scan_to_base_y", 0.0)
        self.declare_parameter("scan_to_base_yaw", 0.0)

        self.declare_parameter("trigger_confirm_s", 0.15)
        self.declare_parameter("release_margin_m", 0.3)
        self.declare_parameter("release_hold_s", 0.5)
        self.declare_parameter("scan_timeout_s", 0.5)
        self.declare_parameter("publish_rate_hz", 20.0)

        self.front_x = float(self.get_parameter("front_x_m").value)
        self.half_width = float(self.get_parameter("half_width_m").value)
        self.horizon = float(self.get_parameter("horizon_m").value)
        self.padding = float(self.get_parameter("padding_m").value)
        self.min_height = float(self.get_parameter("min_height_m").value)
        self.max_height = float(self.get_parameter("max_height_m").value)

        self.tx = float(self.get_parameter("scan_to_base_x").value)
        self.ty = float(self.get_parameter("scan_to_base_y").value)
        self.tyaw = float(self.get_parameter("scan_to_base_yaw").value)

        self.trigger_confirm_s = float(self.get_parameter("trigger_confirm_s").value)
        self.release_margin = float(self.get_parameter("release_margin_m").value)
        self.release_hold_s = float(self.get_parameter("release_hold_s").value)
        self.scan_timeout = float(self.get_parameter("scan_timeout_s").value)
        rate = float(self.get_parameter("publish_rate_hz").value)

        cloud_topic = str(self.get_parameter("cloud_topic").value)

        # En son bulutan cikan koridor-ici en yakin nokta.
        self.latest_scan_rx: Optional[float] = None
        self.latest_point: Optional[Tuple[float, float]] = None   # (x, y)
        self.latest_forward_dist: Optional[float] = None          # x - front_x

        self.durduruluyor = False
        self.engel_baslangic: Optional[float] = None
        self.temiz_baslangic: Optional[float] = None

        self.create_subscription(
            PointCloud2, cloud_topic, self._bulut_geldi, qos_profile_sensor_data
        )

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.dur_pub = self.create_publisher(Bool, "/guvenlik/dur", reliable_qos)
        self.mesafe_pub = self.create_publisher(Float32, "/guvenlik/mesafe", reliable_qos)
        self.nokta_pub = self.create_publisher(PointStamped, "/guvenlik/nokta", reliable_qos)
        self.durum_pub = self.create_publisher(String, "/guvenlik/durum", reliable_qos)

        self.create_timer(max(0.01, 1.0 / max(rate, 1.0)), self._control_tick)

        self.get_logger().info(
            "EK GUVENLIK KAPISI HAZIR\n"
            f"  nokta bulutu: {cloud_topic} (rslidar_sdk HAM cikti - "
            "LIO-SAM/Nav2 gerekmez)\n"
            f"  koridor: on={self.front_x:.2f}m, yari_genislik={self.half_width:.2f}m "
            f"(arac genisligi {2 * self.half_width:.2f}m), "
            f"yukseklik={self.min_height:.2f}..{self.max_height:.2f}m\n"
            f"  esik: {self.horizon:.2f}m, acilma: {self.horizon + self.release_margin:.2f}m\n"
            "  Bu dugum Nav2/TF/odometri/LIO-SAM'den BAGIMSIZDIR; tek basina calisir."
        )

    # ------------------------------------------------------------- girdi
    def _bulut_geldi(self, msg: PointCloud2):
        try:
            pts = point_cloud2.read_points_numpy(
                msg, field_names=("x", "y", "z"), skip_nans=True
            )
        except Exception as exc:
            self.get_logger().warn(f"nokta bulutu okunamadi: {exc}")
            return

        if pts.size == 0:
            self.latest_point = None
            self.latest_forward_dist = None
            self.latest_scan_rx = time.monotonic()
            return

        x_l = pts[:, 0].astype(np.float64)
        y_l = pts[:, 1].astype(np.float64)
        z_l = pts[:, 2].astype(np.float64)

        # zemin/tavan yansimalarini ele
        yukseklik_ici = (z_l >= self.min_height) & (z_l <= self.max_height)

        c = math.cos(self.tyaw)
        s = math.sin(self.tyaw)
        x = self.tx + c * x_l - s * y_l
        y = self.ty + s * x_l + c * y_l

        ileri = x - self.front_x
        koridor_ici = (
            yukseklik_ici
            & (ileri >= -self.padding)
            & (ileri <= self.horizon + self.release_margin + 1.0)
            & (np.abs(y) <= self.half_width + self.padding)
        )

        if np.any(koridor_ici):
            aday_ileri = ileri[koridor_ici]
            idx = int(np.argmin(aday_ileri))
            self.latest_forward_dist = float(aday_ileri[idx])
            self.latest_point = (float(x[koridor_ici][idx]), float(y[koridor_ici][idx]))
        else:
            self.latest_forward_dist = None
            self.latest_point = None

        self.latest_scan_rx = time.monotonic()

    # --------------------------------------------------------------- dongu
    def _control_tick(self):
        now = time.monotonic()
        veri_taze = (
            self.latest_scan_rx is not None
            and (now - self.latest_scan_rx) <= self.scan_timeout
        )

        if not veri_taze:
            self.durduruluyor = True
            self.engel_baslangic = None
            self.temiz_baslangic = None
            self._yayinla(now, durum="VERI_YOK", mesafe=-1.0, nokta=None)
            return

        d = self.latest_forward_dist
        tehlikede = d is not None and d <= self.horizon

        if tehlikede:
            self.temiz_baslangic = None
            if self.engel_baslangic is None:
                self.engel_baslangic = now
            if not self.durduruluyor and (now - self.engel_baslangic) >= self.trigger_confirm_s:
                self.get_logger().warn(
                    f"EK GUVENLIK: ENGEL ALGILANDI, {d:.2f} m -> ARAC DURDURULUYOR"
                )
                self.durduruluyor = True
        else:
            self.engel_baslangic = None
            acik = d is None or d > (self.horizon + self.release_margin)
            if acik:
                if self.temiz_baslangic is None:
                    self.temiz_baslangic = now
                if self.durduruluyor and (now - self.temiz_baslangic) >= self.release_hold_s:
                    self.get_logger().info("EK GUVENLIK: yol acildi -> DUR kaldirildi")
                    self.durduruluyor = False
            else:
                # histerezis bandinda: ne yeni engel tetiklenir ne de acilma
                # sayaci ilerler - tam esikte titremeyi engeller.
                self.temiz_baslangic = None

        durum = "ENGEL" if self.durduruluyor else "TEMIZ"
        self._yayinla(now, durum=durum, mesafe=(d if d is not None else -1.0),
                      nokta=self.latest_point)

    # -------------------------------------------------------------- cikti
    def _yayinla(self, now, durum, mesafe, nokta):
        dur_msg = Bool()
        dur_msg.data = bool(self.durduruluyor)
        self.dur_pub.publish(dur_msg)

        mesafe_msg = Float32()
        mesafe_msg.data = float(mesafe)
        self.mesafe_pub.publish(mesafe_msg)

        durum_msg = String()
        durum_msg.data = durum
        self.durum_pub.publish(durum_msg)

        if nokta is not None:
            p = PointStamped()
            p.header.frame_id = "nav2_base_link"
            p.header.stamp = self.get_clock().now().to_msg()
            p.point.x = float(nokta[0])
            p.point.y = float(nokta[1])
            p.point.z = 0.0
            self.nokta_pub.publish(p)


def main(args=None):
    rclpy.init(args=args)
    node = GuvenlikKapisi()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            dur_msg = Bool()
            dur_msg.data = True
            node.dur_pub.publish(dur_msg)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
