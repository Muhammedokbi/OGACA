#!/usr/bin/env python3

import math
import statistics
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64, String
from mavros_msgs.msg import GPSRAW
from tf2_ros import TransformBroadcaster

WGS84_A = 6378137.0
WGS84_B = 6356752.314245


def normalize_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_to_quaternion(yaw: float):
    h = 0.5 * yaw
    return 0.0, 0.0, math.sin(h), math.cos(h)


def lla_to_ecef(lat_deg: float, lon_deg: float, alt: float):
    lat = math.radians(lat_deg)
    lon = math.radians(lon_deg)
    e2 = 1.0 - (WGS84_B * WGS84_B) / (WGS84_A * WGS84_A)
    n = WGS84_A / math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
    x = (n + alt) * math.cos(lat) * math.cos(lon)
    y = (n + alt) * math.cos(lat) * math.sin(lon)
    z = (n * (1.0 - e2) + alt) * math.sin(lat)
    return x, y, z


def ecef_delta_to_enu(dx: float, dy: float, dz: float, lat0_deg: float, lon0_deg: float):
    lat0 = math.radians(lat0_deg)
    lon0 = math.radians(lon0_deg)
    slat, clat = math.sin(lat0), math.cos(lat0)
    slon, clon = math.sin(lon0), math.cos(lon0)

    east = -slon * dx + clon * dy
    north = -slat * clon * dx - slat * slon * dy + clat * dz
    up = clat * clon * dx + clat * slon * dy + slat * dz
    return east, north, up


class GpsFixOdomBridge(Node):
    """GPS/RTK-only ground pose bridge for Nav2.

    Inputs:
      /mavros/global_position/raw/fix
      /mavros/global_position/compass_hdg
      /mavros/global_position/raw/gps_vel

    Important design detail:
    GPS fixes may arrive much slower than LiDAR scans.  Publishing TF only in
    the GPS callback leaves holes in the TF time cache and makes costmaps jump
    or reject scans.  This bridge therefore keeps the latest GPS state and
    publishes odometry + odom->base TF continuously at publish_rate_hz using
    the current ROS clock.  GPS velocity is used to predict between fixes and
    every new fix gently corrects that prediction.

    No /mavros/imu/* or /mavros/local_position/* subscription is used.
    """

    def __init__(self):
        super().__init__('gps_fix_odom_bridge')

        self.declare_parameter('fix_topic', '/mavros/global_position/raw/fix')
        self.declare_parameter('heading_topic', '/mavros/global_position/compass_hdg')
        self.declare_parameter('heading_source', 'compass')
        # 'mavros_ekf': ArduPilot'un kendi EKF'i (pusula+jiroskop+GPS
        # fuzyonu) ile surekli guncellenen yon - GPS-COG'un aksine arac
        # DURURKEN bile calisir, tek seferlik ham pusula okumasindan cok
        # daha guvenilir (sicrama/gurultu EKF icinde filtreleniyor).
        # gps_cog'un "arac hareket etmeden yon donmez" kisitlamasi (bench
        # testinde/dururken kacis rotasinin yanlis yone cizilmesine sebep
        # oluyordu) burada yok.
        self.declare_parameter('local_position_topic', '/mavros/local_position/pose')
        # gps/main.py: heading comes ONLY from GPS course-over-ground
        # (Doppler, atan2(east, north)) above this speed; below it the
        # vehicle does not rotate in place and the last heading is kept.
        self.declare_parameter('cog_min_speed_mps', 0.4)
        # gps/main.py: Nav2 kacis rotasi takip edilirken (yavas, donuslu
        # manevra) 0.4 esigi COK yuksek kaliyordu - COG surekli gecersiz
        # sayilip yon "son bilinen"de donup kaliyordu (nav2/RViz'de aracin
        # titremesi/ters durmasi VE bu yuzden bayat yonle planlanan kacis
        # rotasinin yanlis tarafa cizilmesi buradan geliyordu). main.py
        # kendi surus dongusunde manevra sirasinda bu esigi 0.10'a,
        # yumusatmayi da 0.3'e cekiyor (COG_MIN_SPEED_KACINMA/
        # HEADING_ALPHA_KACINMA) - burasi da /nav2_avoidance/state
        # NAVIGATING oldugunda AYNI degerlere gecer.
        self.declare_parameter('avoidance_state_topic', '/nav2_avoidance/state')
        self.declare_parameter('cog_min_speed_mps_avoidance', 0.10)
        # 0.3 idi -> engele yakinken heading hala fazla yumusatiliyor
        # (gecikmeli), bu da kacis manevrasinin gercek yonelimin gerisinde
        # kalmasina sebep oluyordu. Filtrelemeyi azaltmak (gain'i buyutmek)
        # icin 0.5'e cikarildi - heading olcumune daha hizli tepki verir,
        # ama daha gurultulu olabilir (GPS/compass sicrama).
        self.declare_parameter('heading_filter_gain_avoidance', 0.5)
        self.declare_parameter('gps1_raw_topic', '/mavros/gpsstatus/gps1/raw')
        self.declare_parameter('gps2_raw_topic', '/mavros/gpsstatus/gps2/raw')
        self.declare_parameter('gps1_is_right', True)
        self.declare_parameter('dual_gps_min_baseline_m', 0.50)
        self.declare_parameter('dual_gps_max_age_s', 1.0)
        self.declare_parameter('dual_gps_yaw_offset_deg', -90.0)
        self.declare_parameter('dual_gps_compass_fallback', True)
        self.declare_parameter('dual_gps_max_baseline_m', 1.50)
        self.declare_parameter('dual_gps_pair_max_dt_s', 0.35)
        self.declare_parameter('dual_compass_lock_samples', 15)
        self.declare_parameter('dual_compass_lock_max_spread_deg', 12.0)
        self.declare_parameter('dual_gps_average_samples', 5)
        self.declare_parameter('velocity_topic', '/mavros/global_position/raw/gps_vel')
        self.declare_parameter('output_odom_topic', '/nav2_dry_run/odometry')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('output_child_frame', 'nav2_base_link')
        self.declare_parameter('yaw_offset_deg', 0.0)
        self.declare_parameter('flatten_z', True)
        # Lever arm from the raw GPS/old base reference point to the new
        # Nav2 base_link, expressed in vehicle/body coordinates.
        # GPS antenna -> base_link lever arm. UNKNOWN: keep 0.0 until measured.
        self.declare_parameter('fix_to_base_x_m', 0.0)
        self.declare_parameter('fix_to_base_y_m', 0.0)

        # Timing / filtering.  Defaults are deliberately conservative for a
        # slow ground vehicle and RTK GNSS.
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('origin_settle_s', 2.0)
        self.declare_parameter('origin_min_samples', 6)
        self.declare_parameter('position_correction_gain', 0.35)
        self.declare_parameter('heading_filter_gain', 0.12)
        self.declare_parameter('fix_timeout_s', 2.0)
        self.declare_parameter('heading_timeout_s', 2.0)
        self.declare_parameter('velocity_timeout_s', 1.0)
        self.declare_parameter('use_velocity_prediction', True)

        self.fix_topic = str(self.get_parameter('fix_topic').value)
        self.heading_topic = str(self.get_parameter('heading_topic').value)
        self.local_position_topic = str(self.get_parameter('local_position_topic').value)
        self.heading_source = str(self.get_parameter('heading_source').value).strip().lower()
        self.cog_min_speed_mps = max(0.05, float(self.get_parameter('cog_min_speed_mps').value))
        self.avoidance_state_topic = str(self.get_parameter('avoidance_state_topic').value)
        self.cog_min_speed_mps_avoidance = max(
            0.02, float(self.get_parameter('cog_min_speed_mps_avoidance').value)
        )
        self.heading_filter_gain_avoidance = min(
            1.0, max(0.01, float(self.get_parameter('heading_filter_gain_avoidance').value))
        )
        self.avoidance_active = False
        self.gps1_raw_topic = str(self.get_parameter('gps1_raw_topic').value)
        self.gps2_raw_topic = str(self.get_parameter('gps2_raw_topic').value)
        self.gps1_is_right = bool(self.get_parameter('gps1_is_right').value)
        self.dual_gps_min_baseline = max(0.05, float(self.get_parameter('dual_gps_min_baseline_m').value))
        self.dual_gps_max_age_s = max(0.1, float(self.get_parameter('dual_gps_max_age_s').value))
        self.dual_gps_yaw_offset = math.radians(float(self.get_parameter('dual_gps_yaw_offset_deg').value))
        self.dual_gps_compass_fallback = bool(self.get_parameter('dual_gps_compass_fallback').value)
        self.dual_gps_max_baseline = max(self.dual_gps_min_baseline, float(self.get_parameter('dual_gps_max_baseline_m').value))
        self.dual_gps_pair_max_dt_s = max(0.01, float(self.get_parameter('dual_gps_pair_max_dt_s').value))
        self.dual_compass_lock_samples = max(5, int(self.get_parameter('dual_compass_lock_samples').value))
        self.dual_compass_lock_max_spread = math.radians(max(1.0, float(self.get_parameter('dual_compass_lock_max_spread_deg').value)))
        self.dual_gps_average_samples = max(1, int(self.get_parameter('dual_gps_average_samples').value))
        self.velocity_topic = str(self.get_parameter('velocity_topic').value)
        self.output_topic = str(self.get_parameter('output_odom_topic').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.child_frame = str(self.get_parameter('output_child_frame').value)
        self.yaw_offset = math.radians(float(self.get_parameter('yaw_offset_deg').value))
        self.flatten_z = bool(self.get_parameter('flatten_z').value)
        self.fix_to_base_x = float(self.get_parameter('fix_to_base_x_m').value)
        self.fix_to_base_y = float(self.get_parameter('fix_to_base_y_m').value)
        self.publish_rate_hz = max(5.0, float(self.get_parameter('publish_rate_hz').value))
        self.origin_settle_s = max(0.0, float(self.get_parameter('origin_settle_s').value))
        self.origin_min_samples = max(1, int(self.get_parameter('origin_min_samples').value))
        self.position_gain = min(1.0, max(0.01, float(self.get_parameter('position_correction_gain').value)))
        self.heading_gain = min(1.0, max(0.01, float(self.get_parameter('heading_filter_gain').value)))
        self.fix_timeout_s = float(self.get_parameter('fix_timeout_s').value)
        self.heading_timeout_s = float(self.get_parameter('heading_timeout_s').value)
        self.velocity_timeout_s = float(self.get_parameter('velocity_timeout_s').value)
        self.use_velocity_prediction = bool(self.get_parameter('use_velocity_prediction').value)

        self.origin_lla: Optional[Tuple[float, float, float]] = None
        self.origin_ecef: Optional[Tuple[float, float, float]] = None
        self.origin_candidates = []
        self.first_valid_fix_time = None

        self.state_x: Optional[float] = None
        self.state_y: Optional[float] = None
        self.state_z: float = 0.0
        self.last_fix_rx_time = None
        self.last_fix_covariance = [0.0] * 9

        self.filtered_yaw: Optional[float] = None
        self.last_heading_rx_time = None
        self.last_heading_update_time = None
        self.yaw_rate = 0.0

        self.velocity: Optional[TwistStamped] = None
        self.velocity_rx_time = None
        self.last_publish_time = None

        # Dual-GNSS absolute heading state. GPS1/GPS2 positions are used
        # only for yaw; /global_position/raw/fix remains the position source.
        self.gps1_raw = None
        self.gps2_raw = None
        self.gps1_raw_rx_time = None
        self.gps2_raw_rx_time = None
        self.last_dual_heading_rx_time = None
        self.last_compass_heading_rad = None
        self.last_compass_rx_time = None
        self.last_heading_source = 'none'
        self.gps1_fresh = False
        self.gps2_fresh = False
        self.dual_yaw_window = []
        self.dual_yaw_sum_sin = 0.0
        self.dual_yaw_sum_cos = 0.0

        self.odom_pub = self.create_publisher(Odometry, self.output_topic, 20)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            String, self.avoidance_state_topic, self.avoidance_state_cb,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_subscription(NavSatFix, self.fix_topic, self.fix_cb, qos_profile_sensor_data)
        self.create_subscription(Float64, self.heading_topic, self.heading_cb, qos_profile_sensor_data)
        self.create_subscription(
            PoseStamped, self.local_position_topic, self.local_pose_cb, qos_profile_sensor_data
        )
        self.create_subscription(GPSRAW, self.gps1_raw_topic, self.gps1_raw_cb, qos_profile_sensor_data)
        self.create_subscription(GPSRAW, self.gps2_raw_topic, self.gps2_raw_cb, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, self.velocity_topic, self.velocity_cb, qos_profile_sensor_data)
        self.dual_heading_pub = self.create_publisher(Float64, '/nav2_gps/dual_heading_deg', 10)
        self.baseline_heading_pub = self.create_publisher(Float64, '/nav2_gps/baseline_heading_deg', 10)
        self.dual_baseline_pub = self.create_publisher(Float64, '/nav2_gps/dual_baseline_m', 10)
        self.heading_diff_pub = self.create_publisher(Float64, '/nav2_gps/dual_vs_compass_deg', 10)
        self.heading_source_pub = self.create_publisher(String, '/nav2_gps/heading_source', 10)
        self.create_timer(1.0 / self.publish_rate_hz, self.publish_tick)

        self.get_logger().info(
            'GPS/RTK odometry bridge v2 started:\n'
            f'  fix      : {self.fix_topic}\n'
            f'  heading source: {self.heading_source}\n'
            f'    compass  : {self.heading_topic}\n'
            f'    gps_cog  : {self.velocity_topic} (min {self.cog_min_speed_mps:.2f} m/s, '
            'gps/main.py-style COG, compass used only as one-time seed)\n'
            f'    mavros_ekf: {self.local_position_topic} (ArduPilot EKF, surekli '
            'guncellenir, arac dururken de calisir)\n'
            f'  dual GPS lateral mount: GPS1 is RIGHT={self.gps1_is_right}, GPS2 is LEFT\n'
            f'            {self.gps1_raw_topic} + {self.gps2_raw_topic}\n'
            f'  gps vel  : {self.velocity_topic}\n'
            f'  output   : {self.output_topic}\n'
            f'  TF rate  : {self.publish_rate_hz:.1f} Hz\n'
            f'  origin settle: {self.origin_settle_s:.1f}s / {self.origin_min_samples} samples\n'
            f'  GPS/old-base -> nav2_base_link: x={self.fix_to_base_x:+.3f} m, '
            f'y={self.fix_to_base_y:+.3f} m'
        )

    def heading_to_ros_yaw(self, heading_deg: float) -> float:
        # Compass convention: 0=N, 90=E, clockwise positive.
        # ROS ENU yaw: 0=E, 90=N, counter-clockwise positive.
        return normalize_angle(math.radians(90.0 - heading_deg) + self.yaw_offset)

    def _apply_heading_measurement(self, measured: float, source: str):
        now = self.get_clock().now()
        measured = normalize_angle(measured)
        if self.filtered_yaw is None:
            self.filtered_yaw = measured
            self.yaw_rate = 0.0
        else:
            previous = self.filtered_yaw
            delta = normalize_angle(measured - previous)
            self.filtered_yaw = normalize_angle(previous + self.heading_gain * delta)
            if self.last_heading_update_time is not None:
                dt = (now - self.last_heading_update_time).nanoseconds / 1e9
                if dt > 1e-3:
                    self.yaw_rate = normalize_angle(self.filtered_yaw - previous) / dt

        self.last_heading_update_time = now
        self.last_heading_rx_time = now
        self.last_heading_source = source

        src = String()
        src.data = source
        self.heading_source_pub.publish(src)

    def local_pose_cb(self, msg: PoseStamped):
        if self.heading_source != 'mavros_ekf':
            return
        q = msg.pose.orientation
        # /mavros/local_position/pose zaten ROS ENU'da (MAVROS FCU'nun NED
        # ciktisini kendi iceride ENU'ya cevirir) - heading_to_ros_yaw'daki
        # pusula-aciklik donusumune GEREK YOK, dogrudan quaternion'dan yaw.
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        yaw = normalize_angle(yaw + self.yaw_offset)
        if not math.isfinite(yaw):
            return
        self._apply_heading_measurement(yaw, 'mavros_ekf')

    def heading_cb(self, msg: Float64):
        value = float(msg.data)
        if not math.isfinite(value):
            return

        now = self.get_clock().now()
        measured = self.heading_to_ros_yaw(value)
        self.last_compass_heading_rad = measured
        self.last_compass_rx_time = now

        if self.heading_source == 'gps_cog':
            # Same strategy as gps/main.py: compass/dual-GPS fusion removed,
            # heading comes ONLY from GPS course-over-ground. Compass is used
            # once as a startup seed (before the vehicle has ever moved fast
            # enough for a valid COG) and then never again.
            if self.filtered_yaw is not None:
                return
        elif self.heading_source == 'dual_gps_debug':
            # Dual-GPS baseline is the primary heading here; compass is
            # validation-only unless the baseline has gone stale, matching
            # dual_gps_compass_fallback.
            dual_fresh = (
                self.last_dual_heading_rx_time is not None
                and (now - self.last_dual_heading_rx_time).nanoseconds / 1e9
                <= self.dual_gps_max_age_s
            )
            if dual_fresh or not self.dual_gps_compass_fallback:
                return

        self._apply_heading_measurement(measured, 'compass_hdg')

    @staticmethod
    def _gpsraw_valid(msg: GPSRAW) -> bool:
        return (
            msg is not None and
            int(msg.fix_type) >= int(GPSRAW.GPS_FIX_TYPE_3D_FIX) and
            int(msg.lat) != 0 and int(msg.lon) != 0
        )

    def gps1_raw_cb(self, msg: GPSRAW):
        self.gps1_raw = msg
        self.gps1_raw_rx_time = self.get_clock().now()
        self.gps1_fresh = True
        self._try_dual_gps_heading()

    def gps2_raw_cb(self, msg: GPSRAW):
        self.gps2_raw = msg
        self.gps2_raw_rx_time = self.get_clock().now()
        self.gps2_fresh = True
        self._try_dual_gps_heading()

    @staticmethod
    def _stamp_sec(stamp) -> float:
        return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9

    @staticmethod
    def _circular_mean(angles):
        if not angles:
            return None
        sx = sum(math.cos(a) for a in angles)
        sy = sum(math.sin(a) for a in angles)
        if abs(sx) < 1.0e-12 and abs(sy) < 1.0e-12:
            return None
        return math.atan2(sy, sx)

    @staticmethod
    def _max_circular_deviation(angles, mean_angle):
        if not angles or mean_angle is None:
            return float('inf')
        return max(abs(normalize_angle(a - mean_angle)) for a in angles)

    def _try_dual_gps_heading(self):
        if self.heading_source != 'dual_gps_debug':
            return

        # Exact old strategy: form a pair only when BOTH topics have supplied
        # a new sample, then consume each sample once.
        if not self.gps1_fresh or not self.gps2_fresh:
            return

        g1 = self.gps1_raw
        g2 = self.gps2_raw
        rx1 = self.gps1_raw_rx_time
        rx2 = self.gps2_raw_rx_time

        # Consume the pair exactly once, regardless of whether it is accepted.
        self.gps1_fresh = False
        self.gps2_fresh = False

        if not self._gpsraw_valid(g1) or not self._gpsraw_valid(g2):
            return
        if rx1 is None or rx2 is None:
            return

        now = self.get_clock().now()
        age1 = (now - rx1).nanoseconds / 1e9
        age2 = (now - rx2).nanoseconds / 1e9
        if age1 > self.dual_gps_max_age_s or age2 > self.dual_gps_max_age_s:
            return

        stamp1 = self._stamp_sec(g1.header.stamp)
        stamp2 = self._stamp_sec(g2.header.stamp)
        if stamp1 > 0.0 and stamp2 > 0.0:
            pair_dt = abs(stamp1 - stamp2)
        else:
            pair_dt = abs(age1 - age2)

        if pair_dt > self.dual_gps_pair_max_dt_s:
            self.get_logger().warn(
                f'Dual GPS pair rejected: dt={pair_dt:.3f}s > '
                f'{self.dual_gps_pair_max_dt_s:.2f}s',
                throttle_duration_sec=1.0,
            )
            return

        # GPSRAW latitude/longitude are degE7.
        lat1 = float(g1.lat) * 1.0e-7
        lon1 = float(g1.lon) * 1.0e-7
        lat2 = float(g2.lat) * 1.0e-7
        lon2 = float(g2.lon) * 1.0e-7

        # GPS1 is physically RIGHT, GPS2 physically LEFT.
        # GPS1->GPS2 is therefore the vehicle-left axis.
        if self.gps1_is_right:
            right_lat, right_lon = lat1, lon1
            left_lat, left_lon = lat2, lon2
        else:
            right_lat, right_lon = lat2, lon2
            left_lat, left_lon = lat1, lon1

        earth_r = 6378137.0
        mean_lat = math.radians(0.5 * (right_lat + left_lat))
        d_north = math.radians(left_lat - right_lat) * earth_r
        d_east = (
            math.radians(left_lon - right_lon)
            * earth_r
            * math.cos(mean_lat)
        )

        baseline = math.hypot(d_east, d_north)
        if (
            not math.isfinite(baseline)
            or baseline < self.dual_gps_min_baseline
            or baseline > self.dual_gps_max_baseline
        ):
            self.get_logger().warn(
                f'Dual GPS baseline rejected: {baseline:.3f} m '
                f'(allowed {self.dual_gps_min_baseline:.2f}-'
                f'{self.dual_gps_max_baseline:.2f} m)',
                throttle_duration_sec=1.0,
            )
            return

        # Old LIO-SAM formula:
        #   baselineYawEnu = atan2(dNorth, dEast)
        #   vehicleYaw = baselineYawEnu + mountOffset
        #
        # Current mounting is lateral, GPS1 RIGHT -> GPS2 LEFT, therefore:
        #   mountOffset = -90 deg
        baseline_yaw_enu = math.atan2(d_north, d_east)
        vehicle_yaw_sample = normalize_angle(
            baseline_yaw_enu + self.dual_gps_yaw_offset
        )

        # Circular moving average, same idea as the old working implementation.
        self.dual_yaw_window.append(vehicle_yaw_sample)
        self.dual_yaw_sum_sin += math.sin(vehicle_yaw_sample)
        self.dual_yaw_sum_cos += math.cos(vehicle_yaw_sample)

        if len(self.dual_yaw_window) > self.dual_gps_average_samples:
            old = self.dual_yaw_window.pop(0)
            self.dual_yaw_sum_sin -= math.sin(old)
            self.dual_yaw_sum_cos -= math.cos(old)

        smoothed_yaw = math.atan2(
            self.dual_yaw_sum_sin,
            self.dual_yaw_sum_cos,
        )

        # The moving average is already the heading filter. Apply directly,
        # without a second low-pass that would add extra turn lag.
        previous_gain = self.heading_gain
        self.heading_gain = 1.0
        self._apply_heading_measurement(smoothed_yaw, 'dual_gps_debug')
        self.heading_gain = previous_gain
        self.last_dual_heading_rx_time = now

        baseline_heading_deg = (
            math.degrees(math.atan2(d_east, d_north)) + 360.0
        ) % 360.0
        vehicle_heading_deg = (90.0 - math.degrees(smoothed_yaw)) % 360.0

        bh = Float64()
        bh.data = baseline_heading_deg
        self.baseline_heading_pub.publish(bh)

        h = Float64()
        h.data = vehicle_heading_deg
        self.dual_heading_pub.publish(h)

        b = Float64()
        b.data = baseline
        self.dual_baseline_pub.publish(b)

        if self.last_compass_heading_rad is not None:
            diff = Float64()
            diff.data = math.degrees(
                normalize_angle(smoothed_yaw - self.last_compass_heading_rad)
            )
            self.heading_diff_pub.publish(diff)

        src = String()
        src.data = 'dual_gps_debug'
        self.heading_source_pub.publish(src)

        self.get_logger().info(
            f'DUAL GPS HEADING | vehicle={vehicle_heading_deg:.2f} deg | '
            f'baseline={baseline:.3f} m | dt={pair_dt:.3f}s | '
            f'avg={len(self.dual_yaw_window)}/{self.dual_gps_average_samples}',
            throttle_duration_sec=1.0,
        )

    def avoidance_state_cb(self, msg: String):
        self.avoidance_active = (str(msg.data) == 'NAVIGATING')

    def velocity_cb(self, msg: TwistStamped):
        self.velocity = msg
        self.velocity_rx_time = self.get_clock().now()

        if self.heading_source != 'gps_cog':
            return

        # gps/main.py: cog = atan2(ve, vn) (compass bearing), only valid
        # above cog_min_speed_mps. Below that, the vehicle does NOT rotate
        # in place on its own and the last known heading is kept - do not
        # publish a spurious 180-degree-flip heading from Doppler noise at
        # near-zero speed.
        # While a Nav2 avoidance maneuver is NAVIGATING, main.py already
        # lowers this threshold (COG_MIN_SPEED_KACINMA) because the slow,
        # turning escape speed rarely reaches 0.4 m/s - mirrored here so
        # Nav2's own picture of the vehicle doesn't freeze/plan from a
        # stale heading during the exact maneuver it just triggered.
        min_speed = (
            self.cog_min_speed_mps_avoidance if self.avoidance_active
            else self.cog_min_speed_mps
        )

        ve = float(msg.twist.linear.x)
        vn = float(msg.twist.linear.y)
        if not (math.isfinite(ve) and math.isfinite(vn)):
            return
        if math.hypot(ve, vn) < min_speed:
            return

        cog_yaw = math.atan2(vn, ve)

        previous_gain = self.heading_gain
        if self.avoidance_active:
            self.heading_gain = self.heading_filter_gain_avoidance
        self._apply_heading_measurement(cog_yaw, 'gps_cog')
        self.heading_gain = previous_gain

    def fix_cb(self, msg: NavSatFix):
        if msg.status.status < 0:
            self.get_logger().warn('GPS fix invalid; ignoring fix.', throttle_duration_sec=2.0)
            return

        lat = float(msg.latitude)
        lon = float(msg.longitude)
        alt = float(msg.altitude)
        if not all(math.isfinite(v) for v in (lat, lon, alt)):
            return

        now = self.get_clock().now()
        self.last_fix_rx_time = now
        if len(msg.position_covariance) == 9:
            self.last_fix_covariance = [float(v) for v in msg.position_covariance]

        if self.origin_lla is None:
            if self.first_valid_fix_time is None:
                self.first_valid_fix_time = now
            self.origin_candidates.append((lat, lon, alt))
            # Keep only recent samples so a poor fix from the first instant does
            # not permanently define the local ENU origin.
            keep = max(self.origin_min_samples * 2, 12)
            if len(self.origin_candidates) > keep:
                self.origin_candidates = self.origin_candidates[-keep:]

            elapsed = (now - self.first_valid_fix_time).nanoseconds / 1e9
            if elapsed < self.origin_settle_s or len(self.origin_candidates) < self.origin_min_samples:
                self.get_logger().info(
                    f'GPS origin settling... {elapsed:.1f}/{self.origin_settle_s:.1f}s, '
                    f'{len(self.origin_candidates)}/{self.origin_min_samples} samples',
                    throttle_duration_sec=1.0,
                )
                return

            recent = self.origin_candidates[-self.origin_min_samples:]
            lat0 = statistics.median(v[0] for v in recent)
            lon0 = statistics.median(v[1] for v in recent)
            alt0 = statistics.median(v[2] for v in recent)
            self.origin_lla = (lat0, lon0, alt0)
            self.origin_ecef = lla_to_ecef(lat0, lon0, alt0)
            self.state_x = 0.0
            self.state_y = 0.0
            self.state_z = 0.0
            self.get_logger().info(
                f'GPS ENU origin LOCKED: lat={lat0:.9f}, lon={lon0:.9f}, alt={alt0:.3f}'
            )

        mx, my, mz = self.position_enu(lat, lon, alt)
        if self.flatten_z:
            mz = 0.0

        if self.state_x is None or self.state_y is None:
            self.state_x, self.state_y, self.state_z = mx, my, mz
        else:
            # GPS is an absolute correction to the velocity-predicted pose.
            self.state_x += self.position_gain * (mx - self.state_x)
            self.state_y += self.position_gain * (my - self.state_y)
            self.state_z += self.position_gain * (mz - self.state_z)

    def position_enu(self, lat: float, lon: float, alt: float):
        assert self.origin_lla is not None and self.origin_ecef is not None
        ex, ey, ez = lla_to_ecef(lat, lon, alt)
        ox, oy, oz = self.origin_ecef
        return ecef_delta_to_enu(
            ex - ox, ey - oy, ez - oz,
            self.origin_lla[0], self.origin_lla[1],
        )

    def velocity_is_fresh(self, now) -> bool:
        if self.velocity is None or self.velocity_rx_time is None:
            return False
        return (now - self.velocity_rx_time).nanoseconds / 1e9 <= self.velocity_timeout_s

    def publish_tick(self):
        now = self.get_clock().now()

        if self.origin_lla is None or self.state_x is None or self.state_y is None:
            return
        # Onceden filtered_yaw hazir olana kadar odometri HIC yayinlanmiyordu.
        # Bu, yon kaynagi (RTK olmayan dual-GPS baseline surekli reddediliyor,
        # pusula zaten devre disi) hic kilitlenmezse pozisyon hazir olsa BILE
        # odometrinin sonsuza kadar susmasina sebep oluyordu ->
        # auto_avoidance_supervisor sensor_data_fresh kontrolunde takilip
        # engel algilama/durma HIC calismiyordu (sahada engele carpildi).
        # Guvenlik kritik olan engelden durma, hassas yon bilgisine muhtac
        # OLMAMALI: yon yoksa 0.0 (belirsiz) ile devam edilir, sadece uyari
        # yazilir - odometri/TF akmaya devam eder.
        if self.filtered_yaw is None:
            self.get_logger().warn(
                'Yon henuz yok; odometri yon=0.0 (belirsiz) ile yayinlaniyor '
                '(pozisyon gecerli, sadece yon eksik).',
                throttle_duration_sec=2.0,
            )

        # Predict smoothly between relatively slow GPS fixes. raw/gps_vel is
        # treated as earth-fixed ENU: x=east, y=north.
        if self.last_publish_time is not None:
            dt = (now - self.last_publish_time).nanoseconds / 1e9
            dt = min(max(dt, 0.0), 0.2)
            if self.use_velocity_prediction and dt > 0.0 and self.velocity_is_fresh(now):
                ve = float(self.velocity.twist.linear.x)
                vn = float(self.velocity.twist.linear.y)
                if math.isfinite(ve) and math.isfinite(vn):
                    self.state_x += ve * dt
                    self.state_y += vn * dt
        self.last_publish_time = now

        fix_age = float('inf') if self.last_fix_rx_time is None else (now - self.last_fix_rx_time).nanoseconds / 1e9
        heading_age = float('inf') if self.last_heading_rx_time is None else (now - self.last_heading_rx_time).nanoseconds / 1e9
        if fix_age > self.fix_timeout_s:
            self.get_logger().warn(f'GPS fix stale ({fix_age:.2f}s); holding last pose.', throttle_duration_sec=2.0)
        if heading_age > self.heading_timeout_s:
            self.get_logger().warn(f'Heading stale ({heading_age:.2f}s); holding last heading.', throttle_duration_sec=2.0)

        yaw = self.filtered_yaw if self.filtered_yaw is not None else 0.0
        qx, qy, qz, qw = yaw_to_quaternion(yaw)

        # state_x/state_y track the raw GPS reference point. Apply only a
        # separately measured GPS->base lever arm. This is intentionally
        # 0.0 here; the 0.81 m value belongs ONLY to base->LiDAR.
        c = math.cos(yaw)
        ss = math.sin(yaw)
        base_x = (
            float(self.state_x)
            + self.fix_to_base_x * c
            - self.fix_to_base_y * ss
        )
        base_y = (
            float(self.state_y)
            + self.fix_to_base_x * ss
            + self.fix_to_base_y * c
        )

        odom = Odometry()
        # Deliberately use CURRENT ROS time.  This keeps the TF cache continuous
        # and aligned with delayed LiDAR scans instead of injecting sparse GPS
        # source timestamps into TF.
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.child_frame
        odom.pose.pose.position.x = base_x
        odom.pose.pose.position.y = base_y
        odom.pose.pose.position.z = 0.0 if self.flatten_z else float(self.state_z)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        cov = self.last_fix_covariance
        if len(cov) == 9:
            odom.pose.covariance[0] = cov[0]
            odom.pose.covariance[1] = cov[1]
            odom.pose.covariance[6] = cov[3]
            odom.pose.covariance[7] = cov[4]
            odom.pose.covariance[14] = cov[8]
        # Yon hic olusmadiysa (yaw=0.0 varsayimi) buyuk belirsizlik bildir;
        # bir yon kaynagi kilitlenince normal 3 derecelik varyansa doner.
        odom.pose.covariance[35] = (
            math.radians(3.0) ** 2 if self.filtered_yaw is not None
            else math.radians(180.0) ** 2
        )

        if self.velocity_is_fresh(now):
            ve = float(self.velocity.twist.linear.x)
            vn = float(self.velocity.twist.linear.y)
            vu = float(self.velocity.twist.linear.z)
            c = math.cos(yaw)
            s = math.sin(yaw)
            # raw/gps_vel belongs to the GPS/old-reference point. Convert
            # it to body axes, then apply omega x r for the shifted base point.
            gps_vx_body = c * ve + ss * vn
            gps_vy_body = -ss * ve + c * vn
            omega = self.yaw_rate if heading_age <= self.heading_timeout_s else 0.0
            odom.twist.twist.linear.x = gps_vx_body - omega * self.fix_to_base_y
            odom.twist.twist.linear.y = gps_vy_body + omega * self.fix_to_base_x
            odom.twist.twist.linear.z = 0.0 if self.flatten_z else vu
        odom.twist.twist.angular.z = self.yaw_rate if heading_age <= self.heading_timeout_s else 0.0

        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = self.child_frame
        tf.transform.translation.x = odom.pose.pose.position.x
        tf.transform.translation.y = odom.pose.pose.position.y
        tf.transform.translation.z = odom.pose.pose.position.z
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = GpsFixOdomBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
