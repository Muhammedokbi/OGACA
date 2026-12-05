#!/usr/bin/env python3
"""Simülasyon → ROS 2 köprüsü (Docker içinde, Nav2 ile birlikte çalışır).

Gazebo kontrolcüsünden (surus.cpp, TCP 5603) gelen GPS/hız/yön/LiDAR verisini gerçek araçtaki
topic'lerle yayınlar; böylece Nav2 + auto_avoidance_supervisor DEĞİŞTİRİLMEDEN çalışır:
  /mavros/global_position/raw/fix, /raw/gps_vel, /compass_hdg, /mavros/local_position/pose, /rslidar_points
Nav2'nin ürettiği kaçış rotası (/nav2_avoidance/escape_gps_path) ve durumu (/nav2_avoidance/state)
kontrolcüye geri gönderilir (navigation/main.py'nin ros_kaynak.py'den okuduğu şeyler).

Çerçeve: uint8 tür, uint32 uzunluk (little endian), yük.
  → köprü: 1 = JSON (gps/hız/yön), 2 = float32 xyz LiDAR (sensör çerçevesi)
  ← kontrolcü: 10 = JSON kaçış rotası, 11 = durum metni, 20 = JSON komut (reset_request)
"""
import json
import socket
import struct
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus, PointCloud2, PointField
from std_msgs.msg import Bool, Float64, String

from nav2_dry_run_msgs.msg import StableGpsPath

PORT = 5603


def tam_oku(s, n):
    veri = b""
    while len(veri) < n:
        parca = s.recv(n - len(veri))
        if not parca:
            raise ConnectionError("kapandı")
        veri += parca
    return veri


class Kopru(Node):
    def __init__(self):
        super().__init__("sim_ros_koprusu")
        self.fix = self.create_publisher(NavSatFix, "/mavros/global_position/raw/fix", 10)
        self.vel = self.create_publisher(TwistStamped, "/mavros/global_position/raw/gps_vel", 10)
        self.pusula = self.create_publisher(Float64, "/mavros/global_position/compass_hdg", 10)
        self.pose = self.create_publisher(PoseStamped, "/mavros/local_position/pose", 10)
        self.bulut = self.create_publisher(PointCloud2, "/rslidar_points", 5)
        self.reset = self.create_publisher(Bool, "/nav2_avoidance/reset_request", 10)
        self.soket = None
        self.kilit = threading.Lock()
        kacis_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(StableGpsPath, "/nav2_avoidance/escape_gps_path", self.kacis_geldi, kacis_qos)
        self.create_subscription(String, "/nav2_avoidance/state", self.durum_geldi, 10)
        threading.Thread(target=self.dinle, daemon=True).start()

    def gonder(self, tur, yuk):
        with self.kilit:
            if self.soket is None:
                return
            try:
                self.soket.sendall(struct.pack("<BI", tur, len(yuk)) + yuk)
            except OSError:
                self.soket = None

    def kacis_geldi(self, m):
        pts = [[p.latitude, p.longitude] for p in m.points]
        self.gonder(10, json.dumps({"id": int(m.route_id), "noktalar": pts}).encode())

    def durum_geldi(self, m):
        self.gonder(11, m.data.encode())

    def dinle(self):
        while rclpy.ok():
            try:
                s = socket.create_connection(("127.0.0.1", PORT), timeout=3)
                s.settimeout(None)
                self.get_logger().info("Kontrolcüye bağlandı (5603)")
                with self.kilit:
                    self.soket = s
                while True:
                    tur, uz = struct.unpack("<BI", tam_oku(s, 5))
                    yuk = tam_oku(s, uz)
                    if tur == 1:
                        self.gps_yayinla(json.loads(yuk))
                    elif tur == 2:
                        self.lidar_yayinla(yuk)
                    elif tur == 20:
                        k = json.loads(yuk)
                        if k.get("reset"):
                            self.reset.publish(Bool(data=True))
            except (OSError, ConnectionError):
                with self.kilit:
                    self.soket = None
                time.sleep(1.0)

    def gps_yayinla(self, d):
        t = self.get_clock().now().to_msg()
        f = NavSatFix()
        f.header.stamp = t
        f.header.frame_id = "base_link"
        f.status.status = NavSatStatus.STATUS_GBAS_FIX
        f.status.service = NavSatStatus.SERVICE_GPS
        f.latitude, f.longitude, f.altitude = d["lat"], d["lon"], 0.0
        f.position_covariance = [0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0016]
        f.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix.publish(f)
        v = TwistStamped()
        v.header.stamp = t
        v.header.frame_id = "base_link"
        v.twist.linear.x, v.twist.linear.y = d["ve"], d["vn"]   # ENU: doğu, kuzey
        self.vel.publish(v)
        self.pusula.publish(Float64(data=float(d["yon"])))
        p = PoseStamped()
        p.header.stamp = t
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = d["x"], d["y"]
        yaw = d["yaw"]
        import math
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pose.publish(p)

    def lidar_yayinla(self, veri):
        n = len(veri) // 12
        m = PointCloud2()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "rslidar"
        m.height, m.width = 1, n
        m.fields = [PointField(name=ad, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                    for i, ad in enumerate(("x", "y", "z"))]
        m.is_bigendian = False
        m.point_step, m.row_step = 12, 12 * n
        m.is_dense = True
        m.data = veri
        self.bulut.publish(m)


def main():
    rclpy.init()
    rclpy.spin(Kopru())


if __name__ == "__main__":
    main()
