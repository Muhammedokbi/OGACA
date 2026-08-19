#!/usr/bin/env python3

import math
from typing import List, Optional, Sequence, Tuple

import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix
from tf2_ros import Buffer, TransformException, TransformListener

from nav2_dry_run_msgs.msg import StableGpsPath


# Same WGS84 axes used by LIO-SAM's gpsTools.hpp.
WGS84_A = 6378137.0
WGS84_B = 6356752.31424518


class StableGpsPathPublisher(Node):
    """Publish a complete Nav2 path only after it becomes stable.

    Inputs:
      /plan                         nav_msgs/Path
      /nav2_dry_run/odometry        nav_msgs/Odometry
      /mavros/global_position/raw/fix  sensor_msgs/NavSatFix

    Outputs (TRANSIENT_LOCAL, KEEP_LAST=1):
      /nav2_dry_run/stable_plan       nav_msgs/Path
      /nav2_dry_run/stable_gps_path   nav2_dry_run_msgs/StableGpsPath

    Stability rule:
      - A materially different /plan starts/restarts the stability timer.
      - Repeated near-identical plans do NOT restart it.
      - After stable_wait_s with no material change, the full route is
        published exactly once.
      - A later materially different route can become stable and is then
        published once with a new route_id.

    GPS conversion:
      - At publication time the current Nav2 vehicle pose is paired with the
        current RTK/GNSS fix as the anchor.
      - Because the LIO-SAM map has already been yaw-aligned to ENU/GPS,
        map-frame XY deltas are East/North deltas.
      - This anchor-based conversion avoids depending on a separately stored
        GPS origin and also absorbs any fixed XY origin offset.
    """

    def __init__(self) -> None:
        super().__init__('stable_gps_path_publisher')

        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('odom_topic', '/nav2_dry_run/odometry')
        self.declare_parameter(
            'gps_topic',
            '/mavros/global_position/raw/fix',
        )
        self.declare_parameter(
            'stable_plan_topic',
            '/nav2_dry_run/stable_plan',
        )
        self.declare_parameter(
            'stable_gps_path_topic',
            '/nav2_dry_run/stable_gps_path',
        )

        # Stability tuning.
        self.declare_parameter('stable_wait_s', 0.40)
        self.declare_parameter('shape_tolerance_m', 0.35)
        self.declare_parameter('endpoint_tolerance_m', 0.35)
        self.declare_parameter('length_tolerance_m', 0.75)
        self.declare_parameter('comparison_samples', 50)
        self.declare_parameter('min_plan_points', 2)
        self.declare_parameter('check_rate_hz', 10.0)

        # Freshness gates for the GPS anchor.
        self.declare_parameter('gps_max_age_s', 1.0)
        self.declare_parameter('odom_max_age_s', 1.0)
        self.declare_parameter('tf_timeout_s', 0.15)
        # Raw GPS/old-reference point -> centered nav2_base_link lever arm.
        self.declare_parameter('gps_to_base_x_m', 0.0)
        self.declare_parameter('gps_to_base_y_m', 0.0)
        self.declare_parameter('gps_route_rotation_deg', 0.0)
        self.declare_parameter('gps_route_mirror_lateral', False)

        # Nav2 plans are normally planar. Keep GPS altitude at the current GNSS
        # altitude by default instead of mixing map/base Z into a road route.
        self.declare_parameter('use_path_z_for_altitude', False)

        self.plan_topic = str(self.get_parameter('plan_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.gps_topic = str(self.get_parameter('gps_topic').value)
        self.stable_plan_topic = str(
            self.get_parameter('stable_plan_topic').value
        )
        self.stable_gps_path_topic = str(
            self.get_parameter('stable_gps_path_topic').value
        )

        self.stable_wait_s = float(
            self.get_parameter('stable_wait_s').value
        )
        self.shape_tolerance_m = float(
            self.get_parameter('shape_tolerance_m').value
        )
        self.endpoint_tolerance_m = float(
            self.get_parameter('endpoint_tolerance_m').value
        )
        self.length_tolerance_m = float(
            self.get_parameter('length_tolerance_m').value
        )
        self.comparison_samples = max(
            5,
            int(self.get_parameter('comparison_samples').value),
        )
        self.min_plan_points = max(
            2,
            int(self.get_parameter('min_plan_points').value),
        )
        check_rate_hz = max(
            1.0,
            float(self.get_parameter('check_rate_hz').value),
        )
        self.gps_max_age_s = max(
            0.1,
            float(self.get_parameter('gps_max_age_s').value),
        )
        self.odom_max_age_s = max(
            0.1,
            float(self.get_parameter('odom_max_age_s').value),
        )
        self.tf_timeout_s = max(
            0.01,
            float(self.get_parameter('tf_timeout_s').value),
        )
        self.gps_to_base_x = float(self.get_parameter('gps_to_base_x_m').value)
        self.gps_to_base_y = float(self.get_parameter('gps_to_base_y_m').value)
        self.gps_route_rotation_rad = math.radians(
            float(self.get_parameter('gps_route_rotation_deg').value)
        )
        self.gps_route_mirror_lateral = bool(
            self.get_parameter('gps_route_mirror_lateral').value
        )
        self.use_path_z_for_altitude = bool(
            self.get_parameter('use_path_z_for_altitude').value
        )

        if self.stable_wait_s < 0.0:
            raise ValueError('stable_wait_s must be >= 0')

        self.candidate_plan: Optional[Path] = None
        self.candidate_since = None
        self.candidate_generation = 0
        self.published_generation = -1
        self.route_id = 0

        self.latest_odom: Optional[Odometry] = None
        self.latest_odom_rx_time = None
        self.latest_gps: Optional[NavSatFix] = None
        self.latest_gps_rx_time = None

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(
            Path,
            self.plan_topic,
            self.plan_callback,
            10,
        )
        self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            odom_qos,
        )
        self.create_subscription(
            NavSatFix,
            self.gps_topic,
            self.gps_callback,
            sensor_qos,
        )

        self.stable_plan_pub = self.create_publisher(
            Path,
            self.stable_plan_topic,
            latched_qos,
        )
        self.stable_gps_pub = self.create_publisher(
            StableGpsPath,
            self.stable_gps_path_topic,
            latched_qos,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False,
        )

        self.create_timer(1.0 / check_rate_hz, self.timer_callback)

        self.get_logger().info(
            'Stable GPS path publisher started.\n'
            f'  Plan: {self.plan_topic}\n'
            f'  GPS: {self.gps_topic}\n'
            f'  Odom: {self.odom_topic}\n'
            f'  Stable wait: {self.stable_wait_s:.2f} s\n'
            f'  Output: {self.stable_gps_path_topic}\n'
            '  Output is one-shot per materially new stable route and latched '
            '(TRANSIENT_LOCAL).'
        )

    def odom_callback(self, msg: Odometry) -> None:
        self.latest_odom = msg
        self.latest_odom_rx_time = self.get_clock().now()

    def gps_callback(self, msg: NavSatFix) -> None:
        if not self._gps_valid(msg):
            return
        self.latest_gps = msg
        self.latest_gps_rx_time = self.get_clock().now()

    def plan_callback(self, msg: Path) -> None:
        if len(msg.poses) < self.min_plan_points:
            return

        now = self.get_clock().now()

        if self.candidate_plan is None:
            self.candidate_plan = msg
            self.candidate_since = now
            self.candidate_generation += 1
            self.get_logger().info(
                f'New plan candidate: {len(msg.poses)} points; '
                f'waiting {self.stable_wait_s:.2f} s for stability.'
            )
            return

        if self._plans_equivalent(self.candidate_plan, msg):
            # Keep the original stability start time. Store the newest equivalent
            # copy so the eventual published route is the latest representation.
            self.candidate_plan = msg
            return

        self.candidate_plan = msg
        self.candidate_since = now
        self.candidate_generation += 1
        self.get_logger().info(
            f'Plan materially changed: {len(msg.poses)} points; '
            'stability timer restarted.'
        )

    def timer_callback(self) -> None:
        if self.candidate_plan is None or self.candidate_since is None:
            return

        if self.published_generation == self.candidate_generation:
            return

        now = self.get_clock().now()
        stable_age = (now - self.candidate_since).nanoseconds / 1e9
        if stable_age < self.stable_wait_s:
            return

        if not self._anchors_fresh(now):
            return

        anchor = self._robot_anchor_in_plan_frame(self.candidate_plan)
        if anchor is None:
            return

        gps_msg = self._convert_plan_to_gps(
            self.candidate_plan,
            anchor,
            self.latest_gps,
        )
        if gps_msg is None:
            return

        # Publish the original complete stable map path as well. Both publishers
        # are TRANSIENT_LOCAL, so late subscribers still receive the last route.
        stable_plan = self.candidate_plan
        stable_plan.header.stamp = now.to_msg()
        self.stable_plan_pub.publish(stable_plan)
        self.stable_gps_pub.publish(gps_msg)

        self.published_generation = self.candidate_generation
        self.route_id = gps_msg.route_id

        self.get_logger().info(
            f'STABLE ROUTE PUBLISHED | route_id={gps_msg.route_id} | '
            f'points={len(gps_msg.points)} | '
            f'length={gps_msg.total_length_m:.2f} m | '
            f'topic={self.stable_gps_path_topic}'
        )

    def _anchors_fresh(self, now) -> bool:
        if (
            self.latest_odom is None
            or self.latest_odom_rx_time is None
            or self.latest_gps is None
            or self.latest_gps_rx_time is None
        ):
            self.get_logger().info(
                'Stable plan ready; waiting for current odometry + GPS anchor.',
                throttle_duration_sec=2.0,
            )
            return False

        odom_age = (now - self.latest_odom_rx_time).nanoseconds / 1e9
        gps_age = (now - self.latest_gps_rx_time).nanoseconds / 1e9

        if odom_age > self.odom_max_age_s or gps_age > self.gps_max_age_s:
            self.get_logger().warn(
                f'Stable plan ready but anchor is stale: '
                f'odom={odom_age:.2f}s gps={gps_age:.2f}s',
                throttle_duration_sec=2.0,
            )
            return False

        return True

    def _robot_anchor_in_plan_frame(
        self,
        plan: Path,
    ) -> Optional[Tuple[float, float, float]]:
        assert self.latest_odom is not None

        plan_frame = plan.header.frame_id or 'map'
        odom_frame = self.latest_odom.header.frame_id or 'odom'

        p = self.latest_odom.pose.pose.position
        point = (float(p.x), float(p.y), float(p.z))

        if plan_frame == odom_frame:
            return point

        try:
            transform = self.tf_buffer.lookup_transform(
                plan_frame,
                odom_frame,
                Time(),
                timeout=Duration(seconds=self.tf_timeout_s),
            )
        except TransformException as exc:
            self.get_logger().warn(
                f'Stable plan ready but TF {plan_frame} <- {odom_frame} '
                f'is not available yet: {exc}',
                throttle_duration_sec=2.0,
            )
            return None

        return self._transform_point(point, transform)

    @staticmethod
    def _yaw_from_odom(odom: Odometry) -> float:
        q = odom.pose.pose.orientation
        # Planar quaternion -> yaw.
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _convert_plan_to_gps(
        self,
        plan: Path,
        robot_anchor: Tuple[float, float, float],
        gps_anchor: NavSatFix,
    ) -> Optional[StableGpsPath]:
        if not self._gps_valid(gps_anchor):
            return None

        now_msg = self.get_clock().now().to_msg()
        result = StableGpsPath()
        result.header.stamp = now_msg
        result.header.frame_id = 'wgs84'
        result.route_id = self.route_id + 1
        result.source_frame = plan.header.frame_id or 'map'
        result.total_length_m = self._path_length(plan)

        raw_anchor_lla = (
            float(gps_anchor.latitude),
            float(gps_anchor.longitude),
            float(gps_anchor.altitude),
        )

        # The GNSS fix is at the old reference point; the plan/odometry anchor
        # is the new centered nav2_base_link. Convert the live GPS anchor to the
        # centered base position first so WGS84 route coordinates stay aligned.
        assert self.latest_odom is not None
        yaw = self._yaw_from_odom(self.latest_odom)
        c = math.cos(yaw)
        ss = math.sin(yaw)
        base_east = self.gps_to_base_x * c - self.gps_to_base_y * ss
        base_north = self.gps_to_base_x * ss + self.gps_to_base_y * c
        anchor_lla = self._enu_offset_to_lla(
            base_east,
            base_north,
            0.0,
            raw_anchor_lla,
        )

        rx, ry, rz = robot_anchor

        points: List[NavSatFix] = []
        for pose_stamped in plan.poses:
            p = pose_stamped.pose.position
            map_dx = float(p.x) - rx
            map_dy = float(p.y) - ry

            # gps_fix_odom_bridge defines map/odom as ENU:
            # +X = East, +Y = North, with map->odom identity.
            # Therefore no guessed rotation or reflection belongs here.
            east = map_dx
            north = map_dy
            up = (float(p.z) - rz) if self.use_path_z_for_altitude else 0.0

            lat, lon, alt = self._enu_offset_to_lla(
                east,
                north,
                up,
                anchor_lla,
            )

            fix = NavSatFix()
            fix.header.stamp = now_msg
            fix.header.frame_id = 'wgs84'
            fix.status.status = gps_anchor.status.status
            fix.status.service = gps_anchor.status.service
            fix.latitude = lat
            fix.longitude = lon
            fix.altitude = alt
            fix.position_covariance = list(gps_anchor.position_covariance)
            fix.position_covariance_type = gps_anchor.position_covariance_type
            points.append(fix)

        result.points = points
        return result

    def _plans_equivalent(self, a: Path, b: Path) -> bool:
        if len(a.poses) < 2 or len(b.poses) < 2:
            return False

        if (a.header.frame_id or 'map') != (b.header.frame_id or 'map'):
            return False

        a_xy = [
            (float(p.pose.position.x), float(p.pose.position.y))
            for p in a.poses
        ]
        b_xy = [
            (float(p.pose.position.x), float(p.pose.position.y))
            for p in b.poses
        ]

        if self._distance(a_xy[0], b_xy[0]) > self.endpoint_tolerance_m:
            return False
        if self._distance(a_xy[-1], b_xy[-1]) > self.endpoint_tolerance_m:
            return False

        a_len = self._polyline_length(a_xy)
        b_len = self._polyline_length(b_xy)
        if abs(a_len - b_len) > self.length_tolerance_m:
            return False

        a_samples = self._resample_polyline(a_xy, self.comparison_samples)
        b_samples = self._resample_polyline(b_xy, self.comparison_samples)

        max_error = max(
            self._distance(pa, pb)
            for pa, pb in zip(a_samples, b_samples)
        )
        return max_error <= self.shape_tolerance_m

    @staticmethod
    def _path_length(path: Path) -> float:
        if len(path.poses) < 2:
            return 0.0
        return sum(
            math.hypot(
                float(path.poses[i + 1].pose.position.x)
                - float(path.poses[i].pose.position.x),
                float(path.poses[i + 1].pose.position.y)
                - float(path.poses[i].pose.position.y),
            )
            for i in range(len(path.poses) - 1)
        )

    @staticmethod
    def _polyline_length(points: Sequence[Tuple[float, float]]) -> float:
        return sum(
            math.hypot(
                points[i + 1][0] - points[i][0],
                points[i + 1][1] - points[i][1],
            )
            for i in range(len(points) - 1)
        )

    @classmethod
    def _resample_polyline(
        cls,
        points: Sequence[Tuple[float, float]],
        sample_count: int,
    ) -> List[Tuple[float, float]]:
        if not points:
            return [(0.0, 0.0)] * sample_count
        if len(points) == 1:
            return [points[0]] * sample_count

        cumulative = [0.0]
        for i in range(len(points) - 1):
            cumulative.append(
                cumulative[-1]
                + math.hypot(
                    points[i + 1][0] - points[i][0],
                    points[i + 1][1] - points[i][1],
                )
            )

        total = cumulative[-1]
        if total < 1e-9:
            return [points[0]] * sample_count

        result: List[Tuple[float, float]] = []
        seg = 0
        for sample_index in range(sample_count):
            target = total * sample_index / max(1, sample_count - 1)

            while seg + 1 < len(cumulative) and cumulative[seg + 1] < target:
                seg += 1

            if seg + 1 >= len(points):
                result.append(points[-1])
                continue

            seg_len = cumulative[seg + 1] - cumulative[seg]
            if seg_len < 1e-12:
                result.append(points[seg])
                continue

            ratio = (target - cumulative[seg]) / seg_len
            x = points[seg][0] + ratio * (points[seg + 1][0] - points[seg][0])
            y = points[seg][1] + ratio * (points[seg + 1][1] - points[seg][1])
            result.append((x, y))

        return result

    @staticmethod
    def _distance(
        a: Tuple[float, float],
        b: Tuple[float, float],
    ) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    @staticmethod
    def _gps_valid(msg: NavSatFix) -> bool:
        return (
            msg.status.status >= 0
            and math.isfinite(float(msg.latitude))
            and math.isfinite(float(msg.longitude))
            and math.isfinite(float(msg.altitude))
        )

    @staticmethod
    def _transform_point(point, transform) -> Tuple[float, float, float]:
        tx = float(transform.transform.translation.x)
        ty = float(transform.transform.translation.y)
        tz = float(transform.transform.translation.z)

        qx = float(transform.transform.rotation.x)
        qy = float(transform.transform.rotation.y)
        qz = float(transform.transform.rotation.z)
        qw = float(transform.transform.rotation.w)

        px, py, pz = point

        # Rotate vector by quaternion using the compact q*v*q^-1 form.
        # t = 2 * cross(q.xyz, v)
        cx = qy * pz - qz * py
        cy = qz * px - qx * pz
        cz = qx * py - qy * px
        tx2 = 2.0 * cx
        ty2 = 2.0 * cy
        tz2 = 2.0 * cz

        rx = px + qw * tx2 + (qy * tz2 - qz * ty2)
        ry = py + qw * ty2 + (qz * tx2 - qx * tz2)
        rz = pz + qw * tz2 + (qx * ty2 - qy * tx2)

        return rx + tx, ry + ty, rz + tz

    @staticmethod
    def _lla_to_ecef(lat_deg: float, lon_deg: float, alt: float):
        lat = math.radians(lat_deg)
        lon = math.radians(lon_deg)

        earth_r = WGS84_A * WGS84_A / math.sqrt(
            (WGS84_A * math.cos(lat)) ** 2
            + (WGS84_B * math.sin(lat)) ** 2
        )

        x = (earth_r + alt) * math.cos(lat) * math.cos(lon)
        y = (earth_r + alt) * math.cos(lat) * math.sin(lon)
        z = (
            (WGS84_B / WGS84_A) ** 2 * earth_r + alt
        ) * math.sin(lat)
        return x, y, z

    @staticmethod
    def _ecef_to_lla(x: float, y: float, z: float):
        e = math.sqrt((WGS84_A ** 2 - WGS84_B ** 2) / WGS84_A ** 2)
        e2 = math.sqrt((WGS84_A ** 2 - WGS84_B ** 2) / WGS84_B ** 2)
        p = math.hypot(x, y)
        theta = math.atan2(z * WGS84_A, p * WGS84_B)

        lon = math.atan2(y, x)
        lat = math.atan2(
            z + e2 ** 2 * WGS84_B * math.sin(theta) ** 3,
            p - e ** 2 * WGS84_A * math.cos(theta) ** 3,
        )

        earth_r = WGS84_A ** 2 / math.sqrt(
            (WGS84_A * math.cos(lat)) ** 2
            + (WGS84_B * math.sin(lat)) ** 2
        )
        alt = p / math.cos(lat) - earth_r
        return math.degrees(lat), math.degrees(lon), alt

    @classmethod
    def _enu_offset_to_lla(
        cls,
        east: float,
        north: float,
        up: float,
        origin_lla: Tuple[float, float, float],
    ):
        lat0_deg, lon0_deg, alt0 = origin_lla
        lat0 = math.radians(lat0_deg)
        lon0 = math.radians(lon0_deg)
        ox, oy, oz = cls._lla_to_ecef(lat0_deg, lon0_deg, alt0)

        # ENU -> ECEF rotation, same algebra as LIO-SAM gpsTools.hpp.
        x = (
            -math.sin(lon0) * east
            - math.cos(lon0) * math.sin(lat0) * north
            + math.cos(lon0) * math.cos(lat0) * up
            + ox
        )
        y = (
            math.cos(lon0) * east
            - math.sin(lon0) * math.sin(lat0) * north
            + math.sin(lon0) * math.cos(lat0) * up
            + oy
        )
        z = math.cos(lat0) * north + math.sin(lat0) * up + oz

        return cls._ecef_to_lla(x, y, z)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StableGpsPathPublisher()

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
