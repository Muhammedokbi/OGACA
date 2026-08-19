#!/usr/bin/env python3

import math
import time
from dataclasses import dataclass
from enum import Enum
from typing import List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Twist
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, NavSatFix
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from nav2_dry_run_msgs.msg import AckermannNow, StableGpsPath

from .avoidance_geometry import (
    CollisionPrediction,
    equivalent_ackermann_curvature,
    normalize_angle,
    path_metrics,
    predict_first_collision,
    quaternion_from_yaw,
    relative_to_global,
    yaw_from_quaternion,
)
from .gps_convert import enu_offset_to_lla


class State(str, Enum):
    NORMAL = "NORMAL"
    STOPPING = "STOPPING"
    PLANNING = "PLANNING"
    NAVIGATING = "NAVIGATING"
    BLOCKED = "BLOCKED"
    COOLDOWN = "COOLDOWN"


@dataclass
class Candidate:
    x: float
    y: float
    yaw: float
    forward_distance: float
    path_length: float
    reverse_length: float
    direction_changes: int
    score: float
    poses: List[PoseStamped]


class AutoAvoidanceSupervisor(Node):
    """Automatic obstacle-triggered Nav2 goal supervisor.

    Normal mode:
      - Does NOT command the vehicle.
      - LIO-SAM and Nav2 remain alive.
      - Watches /scan and /ackerman_now.

    Trigger:
      - Predicts the ACTUAL swept vehicle rectangle over a 2 m horizon
        using current Ackermann curvature.
      - Side obstacles outside that swept corridor do not trigger.

    Avoidance:
      - Raises /nav2_avoidance/active and /nav2_avoidance/stop_request.
      - Tests forward, same-heading candidate goals with ComputePathToPose.
      - Sends ONE chosen NavigateToPose goal.
      - Republishes Nav2's isolated cmd_vel only on
        /nav2_avoidance/cmd_vel while avoidance is active.
      - Cancels early once the vehicle is clearly past the obstacle,
        forward corridor is clear, and heading has recovered.

    This node never publishes to the real /cmd_vel topic.
    """

    def __init__(self):
        super().__init__("nav2_auto_avoidance")

        # Topics / frames
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("odom_topic", "/nav2_dry_run/odometry")
        self.declare_parameter("ackermann_topic", "/ackerman_now")
        # Escape path GPS anchor (same fix stable_gps_path.py anchors to).
        self.declare_parameter("gps_topic", "/mavros/global_position/raw/fix")
        self.declare_parameter(
            "escape_gps_path_topic", "/nav2_avoidance/escape_gps_path"
        )
        self.declare_parameter("gps_max_age_s", 1.0)
        # Raw GPS/old-reference point -> centered nav2_base_link lever arm.
        self.declare_parameter("gps_to_base_x_m", 0.0)
        self.declare_parameter("gps_to_base_y_m", 0.0)
        self.declare_parameter("gps_route_rotation_deg", 0.0)
        self.declare_parameter("gps_route_mirror_lateral", False)
        self.declare_parameter("escape_path_left_topic", "/nav2_avoidance/escape_path_left")
        self.declare_parameter("escape_path_right_topic", "/nav2_avoidance/escape_path_right")
        self.declare_parameter("escape_gps_path_left_topic", "/nav2_avoidance/escape_gps_path_left")
        self.declare_parameter("escape_gps_path_right_topic", "/nav2_avoidance/escape_gps_path_right")
        self.declare_parameter("route_side_deadband_m", 0.08)
        self.declare_parameter("nav2_cmd_topic", "/nav2_dry_run/cmd_vel")
        self.declare_parameter("output_cmd_topic", "/nav2_avoidance/cmd_vel")
        self.declare_parameter("base_frame", "nav2_base_link")
        self.declare_parameter("goal_frame", "map")
        self.declare_parameter("planner_id", "GridBased")

        # Vehicle geometry (matches current Nav2 footprint)
        self.declare_parameter("wheelbase_m", 1.74)
        self.declare_parameter("front_x_m", 0.44)
        self.declare_parameter("rear_x_m", -2.06)
        self.declare_parameter("half_width_m", 0.61)

        # Trigger geometry
        self.declare_parameter("collision_horizon_m", 3.0)
        self.declare_parameter("collision_sample_step_m", 0.10)
        self.declare_parameter("collision_padding_m", 0.12)
        self.declare_parameter("self_filter_padding_m", 0.05)
        self.declare_parameter("trigger_confirm_s", 0.20)

        # Steering contract
        self.declare_parameter("steering_sign", 1.0)
        self.declare_parameter("steering_timeout_s", 0.75)
        self.declare_parameter("assume_straight_when_steering_missing", True)

        # Timing / freshness
        self.declare_parameter("scan_timeout_s", 0.75)
        self.declare_parameter("odom_timeout_s", 0.75)
        self.declare_parameter("stop_before_nav_delay_s", 0.50)
        self.declare_parameter("navigate_timeout_s", 60.0)
        self.declare_parameter("cooldown_s", 1.0)
        # BLOCKED'in cikisi yoktu: bir kere gelince arac SONSUZA KADAR duruyordu
        # (LIO-SAM/Nav2 duzelse bile). Bu sure sonunda NORMAL'e donup yeniden
        # degerlendiriliyor - hala engelliyse tekrar STOPPING/PLANNING'e girer.
        self.declare_parameter("blocked_retry_s", 5.0)

        # Goal generation.
        # Goal is on the ORIGINAL heading line, not a left/right waypoint.
        self.declare_parameter("goal_min_forward_m", 4.0)
        self.declare_parameter("goal_extra_beyond_obstacle_m", 3.0)
        self.declare_parameter("goal_candidate_step_m", 1.5)
        self.declare_parameter("goal_candidate_count", 3)
        self.declare_parameter("max_goal_forward_m", 12.0)
        # Speed mode: candidate distances are already ordered nearest -> farthest.
        # The first feasible route is normally also the shortest/lowest-cost route,
        # so do not spend time planning every farther candidate unless requested.
        self.declare_parameter("fast_first_feasible", True)

        # Reject absurd / circling candidate paths.
        self.declare_parameter("max_path_ratio", 3.2)
        self.declare_parameter("max_path_length_m", 30.0)
        self.declare_parameter("max_direction_changes", 0)
        self.declare_parameter("max_reverse_length_m", 0.02)
        self.declare_parameter("max_backward_excursion_m", 0.05)
        self.declare_parameter("reverse_length_penalty", 1.5)
        self.declare_parameter("direction_change_penalty", 1.0)

        # Early finish: exact goal need not be reached.
        self.declare_parameter("pass_margin_m", 1.0)
        self.declare_parameter("min_pass_progress_m", 2.5)
        self.declare_parameter("completion_clear_hold_s", 0.80)
        self.declare_parameter(
            "completion_heading_tolerance_rad",
            math.radians(20.0),
        )

        # Retry farther if a hidden/thicker obstacle later invalidates goal.
        self.declare_parameter("max_retries", 2)
        self.declare_parameter("retry_goal_extension_m", 2.0)

        self.declare_parameter("escape_steering_topic", "/nav2_avoidance/escape_steering_deg")
        self.declare_parameter("escape_pursuit_lookahead_m", 2.5)
        self.declare_parameter("max_escape_steering_deg", 35.0)

        # Harici (GPS surus scriptinden) reset istegi: kacis rotasini takip
        # eden taraf rotayi kendi bitirdiginde bu topic'e True yollar. Nav2'nin
        # kendi tamamlanma tespiti (_check_early_completion) GERCEK hareketle
        # ayni anda calismayabilir/gecikebilir - bu, durumu HEMEN COOLDOWN'a
        # zorlar, bir sonraki engel icin nav2 temiz baslasin diye.
        self.declare_parameter("reset_request_topic", "/nav2_avoidance/reset_request")

        # TF fallback for current real vehicle geometry.
        self.declare_parameter("allow_scan_tf_fallback", True)
        self.declare_parameter("fallback_scan_to_base_x", 0.0)
        self.declare_parameter("fallback_scan_to_base_y", 0.0)
        self.declare_parameter("fallback_scan_to_base_yaw", 0.0)

        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.odom_topic = str(self.get_parameter("odom_topic").value)
        self.ackermann_topic = str(self.get_parameter("ackermann_topic").value)
        self.gps_topic = str(self.get_parameter("gps_topic").value)
        self.escape_gps_path_topic = str(
            self.get_parameter("escape_gps_path_topic").value
        )
        self.gps_max_age_s = max(
            0.1, float(self.get_parameter("gps_max_age_s").value)
        )
        self.gps_to_base_x = float(self.get_parameter("gps_to_base_x_m").value)
        self.gps_to_base_y = float(self.get_parameter("gps_to_base_y_m").value)
        self.gps_route_rotation_rad = math.radians(float(self.get_parameter("gps_route_rotation_deg").value))
        self.gps_route_mirror_lateral = bool(self.get_parameter("gps_route_mirror_lateral").value)
        self.reset_request_topic = str(self.get_parameter("reset_request_topic").value)
        self.escape_path_left_topic = str(self.get_parameter("escape_path_left_topic").value)
        self.escape_path_right_topic = str(self.get_parameter("escape_path_right_topic").value)
        self.escape_gps_path_left_topic = str(self.get_parameter("escape_gps_path_left_topic").value)
        self.escape_gps_path_right_topic = str(self.get_parameter("escape_gps_path_right_topic").value)
        self.route_side_deadband = max(0.0, float(self.get_parameter("route_side_deadband_m").value))
        self.nav2_cmd_topic = str(self.get_parameter("nav2_cmd_topic").value)
        self.output_cmd_topic = str(self.get_parameter("output_cmd_topic").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.goal_frame = str(self.get_parameter("goal_frame").value)
        self.planner_id = str(self.get_parameter("planner_id").value)

        self.wheelbase = float(self.get_parameter("wheelbase_m").value)
        self.front_x = float(self.get_parameter("front_x_m").value)
        self.rear_x = float(self.get_parameter("rear_x_m").value)
        self.half_width = float(self.get_parameter("half_width_m").value)

        self.collision_horizon = float(
            self.get_parameter("collision_horizon_m").value
        )
        self.collision_step = float(
            self.get_parameter("collision_sample_step_m").value
        )
        self.collision_padding = float(
            self.get_parameter("collision_padding_m").value
        )
        self.self_filter_padding = float(
            self.get_parameter("self_filter_padding_m").value
        )
        self.trigger_confirm_s = float(
            self.get_parameter("trigger_confirm_s").value
        )

        self.steering_sign = float(self.get_parameter("steering_sign").value)
        self.steering_timeout = float(
            self.get_parameter("steering_timeout_s").value
        )
        self.assume_straight = bool(
            self.get_parameter("assume_straight_when_steering_missing").value
        )

        self.scan_timeout = float(self.get_parameter("scan_timeout_s").value)
        self.odom_timeout = float(self.get_parameter("odom_timeout_s").value)
        self.stop_before_nav_delay = float(
            self.get_parameter("stop_before_nav_delay_s").value
        )
        self.navigate_timeout = float(
            self.get_parameter("navigate_timeout_s").value
        )
        self.cooldown_s = float(self.get_parameter("cooldown_s").value)
        self.blocked_retry_s = float(self.get_parameter("blocked_retry_s").value)

        self.goal_min_forward = float(
            self.get_parameter("goal_min_forward_m").value
        )
        self.goal_extra_beyond = float(
            self.get_parameter("goal_extra_beyond_obstacle_m").value
        )
        self.goal_candidate_step = float(
            self.get_parameter("goal_candidate_step_m").value
        )
        self.goal_candidate_count = int(
            self.get_parameter("goal_candidate_count").value
        )
        self.max_goal_forward = float(
            self.get_parameter("max_goal_forward_m").value
        )
        self.fast_first_feasible = bool(
            self.get_parameter("fast_first_feasible").value
        )

        self.max_path_ratio = float(self.get_parameter("max_path_ratio").value)
        self.max_path_length = float(
            self.get_parameter("max_path_length_m").value
        )
        self.max_direction_changes = int(
            self.get_parameter("max_direction_changes").value
        )
        self.max_reverse_length = max(
            0.0, float(self.get_parameter("max_reverse_length_m").value)
        )
        self.max_backward_excursion = max(
            0.0, float(self.get_parameter("max_backward_excursion_m").value)
        )
        self.reverse_penalty = float(
            self.get_parameter("reverse_length_penalty").value
        )
        self.direction_change_penalty = float(
            self.get_parameter("direction_change_penalty").value
        )

        self.pass_margin = float(self.get_parameter("pass_margin_m").value)
        self.min_pass_progress = float(
            self.get_parameter("min_pass_progress_m").value
        )
        self.clear_hold_s = float(
            self.get_parameter("completion_clear_hold_s").value
        )
        self.heading_tolerance = float(
            self.get_parameter("completion_heading_tolerance_rad").value
        )

        self.max_retries = int(self.get_parameter("max_retries").value)
        self.retry_extension = float(
            self.get_parameter("retry_goal_extension_m").value
        )

        self.escape_steering_topic = str(
            self.get_parameter("escape_steering_topic").value
        )
        self.escape_pursuit_lookahead = float(
            self.get_parameter("escape_pursuit_lookahead_m").value
        )
        self.max_escape_steering_deg = float(
            self.get_parameter("max_escape_steering_deg").value
        )

        self.allow_tf_fallback = bool(
            self.get_parameter("allow_scan_tf_fallback").value
        )
        self.fallback_tf = (
            float(self.get_parameter("fallback_scan_to_base_x").value),
            float(self.get_parameter("fallback_scan_to_base_y").value),
            float(self.get_parameter("fallback_scan_to_base_yaw").value),
        )

        # Latest sensor state.
        self.latest_scan_points: List[Tuple[float, float]] = []
        self.latest_scan_rx = None
        self.latest_odom: Optional[Odometry] = None
        self.latest_odom_rx = None
        self.latest_gps: Optional[NavSatFix] = None
        self.latest_gps_rx = None
        self.left_angle = 0.0
        self.right_angle = 0.0
        self.latest_steering_rx = None
        self.warned_missing_steering_at = 0.0
        self.warned_tf_at = 0.0

        # State machine.
        self.state = State.NORMAL
        self.state_enter_time = time.monotonic()
        self.trigger_candidate_since = None
        self.latest_prediction: Optional[CollisionPrediction] = None
        self.trigger_pose = None  # (x, y, yaw)
        self.trigger_obstacle_forward_x = 0.0
        self.retry_count = 0
        self.goal_extension = 0.0
        self.candidate_distances: List[float] = []
        self.candidate_index = 0
        self.feasible_candidates: List[Candidate] = []
        # (x, y, feasible) for every candidate escape point tried so far,
        # drawn on the map via /nav2_avoidance/markers.
        self.candidate_markers: List[Tuple[float, float, bool]] = []
        self.selected_marker: Optional[Tuple[float, float, float]] = None
        # Full chosen escape path (map frame), drawn as a separate yellow
        # trace and also anchored to the live GPS fix and published on
        # escape_gps_path_topic.
        self.escape_path_points: List[Tuple[float, float]] = []
        self.escape_route_id = 0
        self.current_nav_goal_handle = None
        self.navigate_started_at = None
        self.clear_since = None
        self.cooldown_until = 0.0
        self.compute_in_flight = False
        self.navigate_in_flight = False

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(
            LaserScan, self.scan_topic, self.scan_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, reliable_qos
        )
        self.create_subscription(
            NavSatFix, self.gps_topic, self.gps_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            AckermannNow,
            self.ackermann_topic,
            self.ackermann_callback,
            reliable_qos,
        )
        self.create_subscription(
            Twist,
            self.nav2_cmd_topic,
            self.nav2_cmd_callback,
            20,
        )
        self.create_subscription(
            Bool,
            self.reset_request_topic,
            self.reset_request_callback,
            reliable_qos,
        )

        self.compute_client = ActionClient(
            self, ComputePathToPose, "/compute_path_to_pose"
        )
        self.navigate_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose"
        )

        self.active_pub = self.create_publisher(
            Bool, "/nav2_avoidance/active", 10
        )
        self.stop_pub = self.create_publisher(
            Bool, "/nav2_avoidance/stop_request", 10
        )
        self.state_pub = self.create_publisher(
            String, "/nav2_avoidance/state", 10
        )
        self.debug_pub = self.create_publisher(
            String, "/nav2_avoidance/debug", 10
        )
        self.collision_distance_pub = self.create_publisher(
            Float32, "/nav2_avoidance/collision_distance", 10
        )
        self.collision_point_pub = self.create_publisher(
            PointStamped, "/nav2_avoidance/collision_point", 10
        )
        self.goal_pub = self.create_publisher(
            PoseStamped, "/nav2_avoidance/goal", 10
        )
        self.markers_pub = self.create_publisher(
            MarkerArray, "/nav2_avoidance/markers", 10
        )
        latched_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.escape_gps_pub = self.create_publisher(
            StableGpsPath, self.escape_gps_path_topic, latched_qos
        )
        self.escape_path_left_pub = self.create_publisher(
            Path, self.escape_path_left_topic, latched_qos
        )
        self.escape_path_right_pub = self.create_publisher(
            Path, self.escape_path_right_topic, latched_qos
        )
        self.escape_gps_left_pub = self.create_publisher(
            StableGpsPath, self.escape_gps_path_left_topic, latched_qos
        )
        self.escape_gps_right_pub = self.create_publisher(
            StableGpsPath, self.escape_gps_path_right_topic, latched_qos
        )
        self.escape_steering_pub = self.create_publisher(
            Float32, self.escape_steering_topic, 10
        )
        self.cmd_pub = self.create_publisher(
            Twist, self.output_cmd_topic, 20
        )

        # Nav2 lifecycle readiness. The supervisor may be launched at the same
        # time as lifecycle_manager, but it must not consume candidate retries
        # while planner/controller/navigator are still inactive.
        self.nav2_ready = False
        self._last_nav2_ready = None
        self._lifecycle_states = {}
        self._lifecycle_futures = {}
        self._lifecycle_clients = {
            "planner_server": self.create_client(
                GetState, "/planner_server/get_state"
            ),
            "controller_server": self.create_client(
                GetState, "/controller_server/get_state"
            ),
            "bt_navigator": self.create_client(
                GetState, "/bt_navigator/get_state"
            ),
            "velocity_smoother": self.create_client(
                GetState, "/velocity_smoother/get_state"
            ),
        }

        self.create_timer(0.50, self._poll_nav2_readiness)
        self.create_timer(0.05, self.control_tick)  # 20 Hz
        self.create_timer(0.50, self.status_tick)

        self.publish_active(False)
        self.publish_stop(False)
        self.publish_zero_cmd()

        self.get_logger().info(
            "AUTO AVOIDANCE READY\n"
            f"  scan: {self.scan_topic}\n"
            f"  steering: {self.ackermann_topic}\n"
            f"  trigger: swept footprint, {self.collision_horizon:.2f} m\n"
            f"  Nav2 gated command: {self.output_cmd_topic}\n"
            "  Real /cmd_vel is NOT published by this node."
        )

    # ---------- subscriptions ----------

    def odom_callback(self, msg: Odometry):
        self.latest_odom = msg
        self.latest_odom_rx = time.monotonic()

    def gps_callback(self, msg: NavSatFix):
        if msg.status.status < 0 or not (
            math.isfinite(float(msg.latitude))
            and math.isfinite(float(msg.longitude))
            and math.isfinite(float(msg.altitude))
        ):
            return
        self.latest_gps = msg
        self.latest_gps_rx = time.monotonic()

    def ackermann_callback(self, msg: AckermannNow):
        self.right_angle = float(msg.right_wheel_angle)
        self.left_angle = float(msg.left_wheel_angle)
        self.latest_steering_rx = time.monotonic()

    def nav2_cmd_callback(self, msg: Twist):
        # Gate Nav2 command: only expose it while the chosen avoidance
        # NavigateToPose is active.
        if self.state == State.NAVIGATING and self.current_nav_goal_handle is not None:
            self.cmd_pub.publish(msg)

    def reset_request_callback(self, msg: Bool):
        if not msg.data:
            return
        if self.state in (State.STOPPING, State.PLANNING, State.NAVIGATING, State.BLOCKED):
            self.get_logger().info(
                f"HARICI RESET ISTEGI ({self.state.value} -> COOLDOWN)"
            )
            self._cancel_current_navigation()
            self._complete_avoidance("harici reset istegi (GPS kacis rotasini tamamladi)")

    def scan_callback(self, msg: LaserScan):
        points_scan = []
        angle = float(msg.angle_min)
        for r in msg.ranges:
            rr = float(r)
            if (
                math.isfinite(rr)
                and rr >= float(msg.range_min)
                and rr <= float(msg.range_max)
            ):
                points_scan.append((rr * math.cos(angle), rr * math.sin(angle)))
            angle += float(msg.angle_increment)

        if not points_scan:
            self.latest_scan_points = []
            self.latest_scan_rx = time.monotonic()
            return

        tx, ty, yaw = self._scan_to_base_transform(msg.header.frame_id)
        c = math.cos(yaw)
        s = math.sin(yaw)
        self.latest_scan_points = [
            (tx + c * x - s * y, ty + s * x + c * y)
            for x, y in points_scan
        ]
        self.latest_scan_rx = time.monotonic()

    # ---------- TF / steering / prediction ----------

    def _scan_to_base_transform(self, scan_frame: str):
        if not scan_frame or scan_frame == self.base_frame:
            return 0.0, 0.0, 0.0

        try:
            tf = self.tf_buffer.lookup_transform(
                self.base_frame,
                scan_frame,
                Time(),
                timeout=Duration(seconds=0.05),
            )
            q = tf.transform.rotation
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
            return (
                float(tf.transform.translation.x),
                float(tf.transform.translation.y),
                yaw,
            )
        except TransformException as exc:
            now = time.monotonic()
            if now - self.warned_tf_at > 5.0:
                self.get_logger().warn(
                    f"scan TF bulunamadi: {self.base_frame} <- {scan_frame}: {exc}"
                )
                self.warned_tf_at = now

            if self.allow_tf_fallback:
                return self.fallback_tf
            raise

    def current_curvature(self) -> Optional[float]:
        now = time.monotonic()
        if (
            self.latest_steering_rx is None
            or now - self.latest_steering_rx > self.steering_timeout
        ):
            if not self.assume_straight:
                return None

            if now - self.warned_missing_steering_at > 5.0:
                self.get_logger().warn(
                    "/ackerman_now yok/eski: gecici olarak direksiyon 0 rad "
                    "varsayiliyor. Topic geldigi anda gercek Ackermann egirisi kullanilir."
                )
                self.warned_missing_steering_at = now
            return 0.0

        return equivalent_ackermann_curvature(
            self.left_angle,
            self.right_angle,
            self.wheelbase,
            self.steering_sign,
        )

    def predict_collision(self, force_straight=False):
        curvature = 0.0 if force_straight else self.current_curvature()
        if curvature is None:
            return None

        return predict_first_collision(
            self.latest_scan_points,
            curvature=curvature,
            horizon_m=self.collision_horizon,
            sample_step_m=self.collision_step,
            front_x_m=self.front_x,
            rear_x_m=self.rear_x,
            half_width_m=self.half_width,
            padding_m=self.collision_padding,
            self_filter_padding_m=self.self_filter_padding,
        )

    def _poll_nav2_readiness(self):
        for name, client in self._lifecycle_clients.items():
            future = self._lifecycle_futures.get(name)

            if future is not None and future.done():
                try:
                    response = future.result()
                    if response is not None:
                        self._lifecycle_states[name] = int(
                            response.current_state.id
                        )
                except Exception:
                    pass
                self._lifecycle_futures[name] = None

            if (
                self._lifecycle_futures.get(name) is None
                and client.service_is_ready()
            ):
                self._lifecycle_futures[name] = client.call_async(
                    GetState.Request()
                )

        self.nav2_ready = all(
            self._lifecycle_states.get(name)
            == LifecycleState.PRIMARY_STATE_ACTIVE
            for name in self._lifecycle_clients
        )

        if self.nav2_ready != self._last_nav2_ready:
            self._last_nav2_ready = self.nav2_ready
            if self.nav2_ready:
                self.get_logger().info(
                    "NAV2 READY: planner/controller/bt_navigator/"
                    "velocity_smoother ACTIVE."
                )
            else:
                self.get_logger().info(
                    "NAV2 NOT READY: automatic avoidance goal generation "
                    "is waiting for lifecycle activation."
                )

    # ---------- state machine ----------

    def control_tick(self):
        now = time.monotonic()

        if self.state == State.COOLDOWN:
            if now >= self.cooldown_until:
                self._set_state(State.NORMAL)
            return

        if self.state == State.BLOCKED:
            self.publish_active(True)
            self.publish_stop(True)
            self.publish_zero_cmd()
            if now - self.state_enter_time >= self.blocked_retry_s:
                self.get_logger().warn(
                    f"BLOCKED {self.blocked_retry_s:.0f} sn surdu -> NORMAL'e "
                    "donuluyor, yeniden degerlendirilecek."
                )
                self._set_state(State.NORMAL)
            return

        if not self._sensor_data_fresh():
            return

        if self.state == State.NORMAL:
            prediction = self.predict_collision()
            self.latest_prediction = prediction
            self._publish_prediction(prediction)

            # Detect/visualize the obstacle during Nav2 bringup, but do not start
            # the avoidance state machine until all required Nav2 nodes are ACTIVE.
            if not self.nav2_ready:
                self.trigger_candidate_since = None
                return

            if prediction is None:
                self.trigger_candidate_since = None
                return

            if self.trigger_candidate_since is None:
                self.trigger_candidate_since = now
                return

            if now - self.trigger_candidate_since >= self.trigger_confirm_s:
                self._trigger_avoidance(prediction)
            return

        if self.state == State.STOPPING:
            self.publish_zero_cmd()
            if now - self.state_enter_time >= self.stop_before_nav_delay:
                self._start_candidate_planning()
            return

        if self.state == State.PLANNING:
            if not self.compute_in_flight:
                self._plan_next_candidate()
            return

        if self.state == State.NAVIGATING:
            if (
                self.navigate_started_at is not None
                and now - self.navigate_started_at > self.navigate_timeout
            ):
                self.get_logger().warn("Avoidance Nav2 timeout; farther goal retry.")
                self._cancel_current_navigation()
                self._retry_or_block("navigate timeout")
                return

            self._check_early_completion(now)
            self._publish_escape_steering()

    def _sensor_data_fresh(self):
        now = time.monotonic()
        if self.latest_scan_rx is None or now - self.latest_scan_rx > self.scan_timeout:
            return False
        if self.latest_odom_rx is None or now - self.latest_odom_rx > self.odom_timeout:
            return False
        return True

    def _trigger_avoidance(self, prediction: CollisionPrediction):
        pose = self._current_pose()
        if pose is None:
            return

        self.trigger_pose = pose
        # Forward projection of detected obstacle in trigger vehicle frame.
        self.trigger_obstacle_forward_x = max(
            0.0, float(prediction.obstacle_x_m)
        )
        self.retry_count = 0
        self.goal_extension = 0.0
        self.trigger_candidate_since = None
        self.clear_since = None
        self._clear_avoidance_markers()

        self.publish_active(True)
        self.publish_stop(True)
        self.publish_zero_cmd()

        self.get_logger().warn(
            "ENGEL TETIKLENDI | "
            f"tahmini carpismaya={prediction.travel_distance_m:.2f} m | "
            f"nokta=({prediction.obstacle_x_m:.2f},"
            f"{prediction.obstacle_y_m:.2f})"
        )
        self._set_state(State.STOPPING)

    def _start_candidate_planning(self):
        if self.trigger_pose is None:
            self._block("trigger pose yok")
            return

        base = max(
            self.goal_min_forward,
            self.trigger_obstacle_forward_x + self.goal_extra_beyond,
        )
        base += self.goal_extension

        distances = []
        for i in range(max(1, self.goal_candidate_count)):
            d = base + i * self.goal_candidate_step
            if d <= self.max_goal_forward + 1.0e-6:
                distances.append(d)

        if not distances:
            self._block("goal candidate mesafesi max siniri asti")
            return

        self.candidate_distances = distances
        self.candidate_index = 0
        self.feasible_candidates = []
        self.compute_in_flight = False
        self.publish_stop(True)
        self._set_state(State.PLANNING)

        self.get_logger().info(
            "ADAY GOAL MESAFELERI: "
            + ", ".join(f"{d:.1f}m" for d in distances)
        )
        self._plan_next_candidate()

    def _plan_next_candidate(self):
        if self.compute_in_flight or self.state != State.PLANNING:
            return

        if self.candidate_index >= len(self.candidate_distances):
            self._finish_candidate_planning()
            return

        if not self.compute_client.wait_for_server(timeout_sec=0.1):
            # The 20 Hz control loop retries without creating extra timers.
            return

        distance = self.candidate_distances[self.candidate_index]
        gx, gy, gyaw = relative_to_global(
            self.trigger_pose[0],
            self.trigger_pose[1],
            self.trigger_pose[2],
            distance,
            0.0,
            0.0,
        )

        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal = self._make_pose(gx, gy, gyaw)
        goal_msg.planner_id = self.planner_id
        goal_msg.use_start = False

        self.compute_in_flight = True
        future = self.compute_client.send_goal_async(goal_msg)
        future.add_done_callback(
            lambda f, d=distance, x=gx, y=gy, yaw=gyaw:
            self._on_compute_goal_response(f, d, x, y, yaw)
        )

    def _on_compute_goal_response(self, future, distance, gx, gy, gyaw):
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().warn(f"ComputePath goal exception: {exc}")
            self._candidate_done()
            return

        if handle is None or not handle.accepted:
            self.get_logger().info(
                f"ADAY {distance:.1f}m -> planner reddetti"
            )
            self.candidate_markers.append((gx, gy, False))
            self._publish_avoidance_markers()
            self._candidate_done()
            return

        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda f, d=distance, x=gx, y=gy, yaw=gyaw:
            self._on_compute_result(f, d, x, y, yaw)
        )

    @staticmethod
    def _path_min_forward_excursion(poses) -> float:
        if not poses:
            return 0.0
        first = poses[0].pose
        x0 = float(first.position.x)
        y0 = float(first.position.y)
        q = first.orientation
        yaw0 = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        c = math.cos(yaw0)
        s = math.sin(yaw0)
        minimum = 0.0
        for ps in poses:
            dx = float(ps.pose.position.x) - x0
            dy = float(ps.pose.position.y) - y0
            forward = c * dx + s * dy
            minimum = min(minimum, forward)
        return minimum

    def _on_compute_result(self, future, distance, gx, gy, gyaw):
        try:
            wrapped = future.result()
            result = wrapped.result
        except Exception as exc:
            self.get_logger().warn(f"ComputePath result exception: {exc}")
            self._candidate_done()
            return

        error_code = int(getattr(result, "error_code", 0))
        path = getattr(result, "path", None)
        poses = [] if path is None else path.poses

        if (
            wrapped.status != GoalStatus.STATUS_SUCCEEDED
            or error_code != 0
            or len(poses) < 2
        ):
            self.get_logger().info(
                f"ADAY {distance:.1f}m -> rota yok "
                f"(status={wrapped.status}, code={error_code})"
            )
            self.candidate_markers.append((gx, gy, False))
            self._publish_avoidance_markers()
            self._candidate_done()
            return

        length, reverse_length, changes = path_metrics(poses)
        direct = max(0.1, distance)
        min_forward_excursion = self._path_min_forward_excursion(poses)

        if reverse_length > self.max_reverse_length:
            self.get_logger().info(
                f"ADAY {distance:.1f}m reddedildi: geri segment "
                f"{reverse_length:.2f}m > {self.max_reverse_length:.2f}m"
            )
            self.candidate_markers.append((gx, gy, False))
            self._publish_avoidance_markers()
            self._candidate_done()
            return

        if min_forward_excursion < -self.max_backward_excursion:
            self.get_logger().info(
                f"ADAY {distance:.1f}m reddedildi: baslangicin arkasina "
                f"{abs(min_forward_excursion):.2f}m tasiyor"
            )
            self.candidate_markers.append((gx, gy, False))
            self._publish_avoidance_markers()
            self._candidate_done()
            return

        if length > self.max_path_length:
            self.get_logger().info(
                f"ADAY {distance:.1f}m reddedildi: rota {length:.1f}m cok uzun"
            )
            self.candidate_markers.append((gx, gy, False))
            self._publish_avoidance_markers()
            self._candidate_done()
            return

        if length / direct > self.max_path_ratio:
            self.get_logger().info(
                f"ADAY {distance:.1f}m reddedildi: "
                f"path ratio={length/direct:.2f}"
            )
            self.candidate_markers.append((gx, gy, False))
            self._publish_avoidance_markers()
            self._candidate_done()
            return

        if changes > self.max_direction_changes:
            self.get_logger().info(
                f"ADAY {distance:.1f}m reddedildi: yon degisimi={changes}"
            )
            self.candidate_markers.append((gx, gy, False))
            self._publish_avoidance_markers()
            self._candidate_done()
            return

        score = (
            length
            + self.reverse_penalty * reverse_length
            + self.direction_change_penalty * changes
        )

        self.feasible_candidates.append(
            Candidate(
                x=gx,
                y=gy,
                yaw=gyaw,
                forward_distance=distance,
                path_length=length,
                reverse_length=reverse_length,
                direction_changes=changes,
                score=score,
                poses=list(poses),
            )
        )

        self.candidate_markers.append((gx, gy, True))
        self._publish_avoidance_markers()

        self.get_logger().info(
            f"ADAY {distance:.1f}m OK | rota={length:.2f}m | "
            f"geri={reverse_length:.2f}m | yon_deg={changes} | "
            f"puan={score:.2f}"
        )

        if self.fast_first_feasible:
            # Distances are tried from nearest to farthest. In fast mode, once a
            # valid route exists there is no reason to wait for 2-3 extra Smac
            # searches. This is especially important when a later candidate is
            # impossible and would otherwise consume max_planning_time.
            self.compute_in_flight = False
            self.candidate_index = len(self.candidate_distances)
            self._finish_candidate_planning()
            return

        self._candidate_done()

    def _candidate_done(self):
        self.compute_in_flight = False
        self.candidate_index += 1
        self._plan_next_candidate()

    def _finish_candidate_planning(self):
        if not self.feasible_candidates:
            self._retry_or_block("uygun Nav2 aday goal bulunamadi")
            return

        # Score already penalizes long/reverse/oscillatory paths.
        best = min(self.feasible_candidates, key=lambda c: c.score)
        self.get_logger().info(
            "SECILEN GOAL | "
            f"ileri={best.forward_distance:.1f}m | "
            f"map=({best.x:.2f},{best.y:.2f}) | "
            f"rota={best.path_length:.2f}m | puan={best.score:.2f}"
        )
        self.selected_marker = (best.x, best.y, best.yaw)
        self.escape_path_points = [
            (float(ps.pose.position.x), float(ps.pose.position.y))
            for ps in best.poses
        ]
        self._publish_avoidance_markers()
        route_side = self._publish_escape_side_paths(best)
        self._publish_escape_gps_path(best, route_side)
        self._send_navigation_goal(best)

    def _send_navigation_goal(self, candidate: Candidate):
        if not self.navigate_client.wait_for_server(timeout_sec=2.0):
            self._retry_or_block("/navigate_to_pose bulunamadi")
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._make_pose(
            candidate.x, candidate.y, candidate.yaw
        )
        goal_msg.behavior_tree = ""

        self.goal_pub.publish(goal_msg.pose)
        self.navigate_in_flight = True
        send_future = self.navigate_client.send_goal_async(
            goal_msg,
            feedback_callback=self._nav_feedback,
        )
        send_future.add_done_callback(self._on_nav_goal_response)

    def _on_nav_goal_response(self, future):
        self.navigate_in_flight = False
        try:
            handle = future.result()
        except Exception as exc:
            self._retry_or_block(f"NavigateToPose exception: {exc}")
            return

        if handle is None or not handle.accepted:
            self._retry_or_block("NavigateToPose goal reddedildi")
            return

        self.current_nav_goal_handle = handle
        self.navigate_started_at = time.monotonic()
        self.clear_since = None

        # Transition complete: normal controller must remain excluded via
        # avoidance_active, but stop can be released so the Nav2 gated
        # command may drive the vehicle.
        self.publish_stop(False)
        self._set_state(State.NAVIGATING)

        result_future = handle.get_result_async()
        result_future.add_done_callback(self._on_nav_result)

    def _nav_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        self._debug(
            f"NAV | kalan={fb.distance_remaining:.2f}m"
        )

    def _on_nav_result(self, future):
        try:
            wrapped = future.result()
            result = wrapped.result
        except Exception as exc:
            if self.state == State.NAVIGATING:
                self._retry_or_block(f"Navigate result exception: {exc}")
            return

        # If we cancelled because early-completion already returned NORMAL/
        # COOLDOWN, ignore the late CANCELED result.
        if self.state != State.NAVIGATING:
            return

        if wrapped.status == GoalStatus.STATUS_SUCCEEDED:
            self._complete_avoidance("Nav2 goal reached")
            return

        self.get_logger().warn(
            "NavigateToPose basarisiz | "
            f"status={wrapped.status} | "
            f"code={getattr(result, 'error_code', 0)} | "
            f"{getattr(result, 'error_msg', '')}"
        )
        self.current_nav_goal_handle = None
        self._retry_or_block("NavigateToPose aborted/canceled")

    def _check_early_completion(self, now):
        if self.trigger_pose is None:
            return

        pose = self._current_pose()
        if pose is None:
            return

        tx, ty, trigger_yaw = self.trigger_pose
        dx = pose[0] - tx
        dy = pose[1] - ty
        progress = dx * math.cos(trigger_yaw) + dy * math.sin(trigger_yaw)

        required_progress = max(
            self.min_pass_progress,
            self.trigger_obstacle_forward_x + self.pass_margin,
        )
        heading_error = abs(normalize_angle(pose[2] - trigger_yaw))

        # Completion uses straight-ahead corridor because NORMAL mode will
        # resume on the original heading. This prevents finishing while
        # still sideways next to the obstacle.
        straight_prediction = self.predict_collision(force_straight=True)
        clear = straight_prediction is None

        if (
            progress >= required_progress
            and heading_error <= self.heading_tolerance
            and clear
        ):
            if self.clear_since is None:
                self.clear_since = now
            elif now - self.clear_since >= self.clear_hold_s:
                self._cancel_current_navigation()
                self._complete_avoidance(
                    f"obstacle passed early | progress={progress:.2f}m"
                )
        else:
            self.clear_since = None

    def _retry_or_block(self, reason: str):
        self.current_nav_goal_handle = None
        self.publish_zero_cmd()
        self.publish_stop(True)

        if self.retry_count < self.max_retries:
            self.retry_count += 1
            self.goal_extension += self.retry_extension
            self.get_logger().warn(
                f"RETRY {self.retry_count}/{self.max_retries}: {reason}; "
                f"goal +{self.goal_extension:.1f}m uzatiliyor"
            )
            self._start_candidate_planning()
            return

        self._block(reason)

    def _block(self, reason: str):
        self.publish_active(True)
        self.publish_stop(True)
        self.publish_zero_cmd()
        self._set_state(State.BLOCKED)
        self.get_logger().error(
            f"AVOIDANCE BLOCKED: {reason}. Arac durmus durumda kalmali."
        )

    def _complete_avoidance(self, reason: str):
        self.current_nav_goal_handle = None
        self.navigate_started_at = None
        self.clear_since = None
        self.publish_zero_cmd()
        self.publish_stop(False)
        self.publish_active(False)
        self._clear_avoidance_markers()
        self.cooldown_until = time.monotonic() + self.cooldown_s
        self._set_state(State.COOLDOWN)
        self.get_logger().info(f"AVOIDANCE TAMAMLANDI: {reason}")

    def _cancel_current_navigation(self):
        handle = self.current_nav_goal_handle
        self.current_nav_goal_handle = None
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
        self.publish_zero_cmd()

    # ---------- helpers / outputs ----------

    def _current_pose(self):
        if self.latest_odom is None:
            return None
        p = self.latest_odom.pose.pose.position
        q = self.latest_odom.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        # In this package map->odom is intentionally identity.
        return float(p.x), float(p.y), yaw

    def _make_pose(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = self.goal_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    def _publish_prediction(self, prediction):
        msg = Float32()
        msg.data = -1.0 if prediction is None else float(
            prediction.travel_distance_m
        )
        self.collision_distance_pub.publish(msg)

        if prediction is not None:
            point = PointStamped()
            point.header.frame_id = self.base_frame
            point.header.stamp = self.get_clock().now().to_msg()
            point.point.x = float(prediction.obstacle_x_m)
            point.point.y = float(prediction.obstacle_y_m)
            point.point.z = 0.0
            self.collision_point_pub.publish(point)

    def _publish_avoidance_markers(self):
        array = MarkerArray()
        now = self.get_clock().now().to_msg()

        for i, (mx, my, feasible) in enumerate(self.candidate_markers):
            marker = Marker()
            marker.header.frame_id = self.goal_frame
            marker.header.stamp = now
            marker.ns = "nav2_avoidance_candidates"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = float(mx)
            marker.pose.position.y = float(my)
            marker.pose.orientation.w = 1.0
            marker.scale.x = marker.scale.y = marker.scale.z = 0.35
            if feasible:
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
                    0.1, 0.9, 0.2, 0.9,
                )
            else:
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
                    0.9, 0.1, 0.1, 0.6,
                )
            marker.lifetime = Duration(seconds=10.0).to_msg()
            array.markers.append(marker)

        if self.selected_marker is not None:
            sx, sy, syaw = self.selected_marker
            marker = Marker()
            marker.header.frame_id = self.goal_frame
            marker.header.stamp = now
            marker.ns = "nav2_avoidance_selected"
            marker.id = 0
            marker.type = Marker.ARROW
            marker.action = Marker.ADD
            marker.pose.position.x = float(sx)
            marker.pose.position.y = float(sy)
            qx, qy, qz, qw = quaternion_from_yaw(syaw)
            marker.pose.orientation.x = qx
            marker.pose.orientation.y = qy
            marker.pose.orientation.z = qz
            marker.pose.orientation.w = qw
            marker.scale.x = 1.0
            marker.scale.y = 0.25
            marker.scale.z = 0.25
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
                0.1, 0.4, 1.0, 1.0,
            )
            marker.lifetime = Duration(seconds=20.0).to_msg()
            array.markers.append(marker)

        if self.escape_path_points:
            line = Marker()
            line.header.frame_id = self.goal_frame
            line.header.stamp = now
            line.ns = "nav2_avoidance_escape_gps"
            line.id = 0
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.scale.x = 0.12
            line.color.r, line.color.g, line.color.b, line.color.a = (
                1.0, 0.85, 0.0, 0.95,
            )
            line.lifetime = Duration(seconds=20.0).to_msg()
            line.points = [
                Point(x=px, y=py, z=0.0) for px, py in self.escape_path_points
            ]
            array.markers.append(line)

            dots = Marker()
            dots.header.frame_id = self.goal_frame
            dots.header.stamp = now
            dots.ns = "nav2_avoidance_escape_gps"
            dots.id = 1
            dots.type = Marker.SPHERE_LIST
            dots.action = Marker.ADD
            dots.scale.x = dots.scale.y = dots.scale.z = 0.22
            dots.color.r, dots.color.g, dots.color.b, dots.color.a = (
                1.0, 0.85, 0.0, 1.0,
            )
            dots.lifetime = Duration(seconds=20.0).to_msg()
            dots.points = list(line.points)
            array.markers.append(dots)

        self.markers_pub.publish(array)

    def _publish_escape_steering(self):
        if not self.escape_path_points:
            return
        pose = self._current_pose()
        if pose is None:
            return
        x, y, yaw = pose

        target = None
        for px, py in self.escape_path_points:
            if math.hypot(px - x, py - y) >= self.escape_pursuit_lookahead:
                target = (px, py)
                break
        if target is None:
            target = self.escape_path_points[-1]

        dx, dy = target[0] - x, target[1] - y
        lookahead = max(0.5, math.hypot(dx, dy))
        alpha = normalize_angle(math.atan2(dy, dx) - yaw)
        delta = math.atan2(2.0 * self.wheelbase * math.sin(alpha), lookahead)
        delta_deg = max(-self.max_escape_steering_deg,
                        min(self.max_escape_steering_deg, math.degrees(delta)))

        msg = Float32()
        msg.data = float(delta_deg)
        self.escape_steering_pub.publish(msg)

    def _classify_escape_route_side(self, candidate: "Candidate") -> str:
        """Classify the complete selected avoidance route as LEFT or RIGHT.

        The route is measured relative to the vehicle heading at the beginning
        of the selected path. Positive lateral excursion is left, negative is
        right. Using the mean signed lateral excursion is robust for an S-shaped
        avoidance path that eventually returns to the original heading line.
        """
        if not candidate.poses:
            return "STRAIGHT"

        first = candidate.poses[0].pose
        x0 = float(first.position.x)
        y0 = float(first.position.y)
        q = first.orientation
        yaw0 = yaw_from_quaternion(q.x, q.y, q.z, q.w)

        # Some planners may leave the first pose orientation unset. Fall back
        # to the first non-zero path segment.
        if abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w) < 1e-9:
            for ps in candidate.poses[1:]:
                dx = float(ps.pose.position.x) - x0
                dy = float(ps.pose.position.y) - y0
                if math.hypot(dx, dy) > 1e-3:
                    yaw0 = math.atan2(dy, dx)
                    break

        s = math.sin(yaw0)
        c = math.cos(yaw0)
        lateral = []
        for ps in candidate.poses:
            dx = float(ps.pose.position.x) - x0
            dy = float(ps.pose.position.y) - y0
            lateral.append(-s * dx + c * dy)

        mean_lat = sum(lateral) / max(1, len(lateral))
        if mean_lat > self.route_side_deadband:
            return "LEFT"
        if mean_lat < -self.route_side_deadband:
            return "RIGHT"

        # If the mean is close to zero, use the largest excursion as tie-break.
        if lateral:
            peak = max(lateral, key=lambda v: abs(v))
            if peak > self.route_side_deadband:
                return "LEFT"
            if peak < -self.route_side_deadband:
                return "RIGHT"
        return "STRAIGHT"

    def _publish_escape_side_paths(self, candidate: "Candidate") -> str:
        side = self._classify_escape_route_side(candidate)
        now_msg = self.get_clock().now().to_msg()

        selected = Path()
        selected.header.frame_id = self.goal_frame
        selected.header.stamp = now_msg
        selected.poses = list(candidate.poses)
        for ps in selected.poses:
            ps.header.frame_id = self.goal_frame
            ps.header.stamp = now_msg

        empty = Path()
        empty.header.frame_id = self.goal_frame
        empty.header.stamp = now_msg

        if side == "LEFT":
            self.escape_path_left_pub.publish(selected)
            self.escape_path_right_pub.publish(empty)
        elif side == "RIGHT":
            self.escape_path_right_pub.publish(selected)
            self.escape_path_left_pub.publish(empty)
        else:
            # A practically straight route belongs to neither side.
            self.escape_path_left_pub.publish(empty)
            self.escape_path_right_pub.publish(empty)

        self.get_logger().info(
            f"KACIS ROTA YONU: {side} | "
            f"left={self.escape_path_left_topic} | right={self.escape_path_right_topic}"
        )
        return side

    def _publish_escape_gps_path(self, candidate: "Candidate", route_side: str = "STRAIGHT"):
        if self.latest_gps is None or self.latest_gps_rx is None:
            self.get_logger().warn(
                f"{self.gps_topic} yok - kacis rotasi GPS'e cevrilemedi"
            )
            return
        if time.monotonic() - self.latest_gps_rx > self.gps_max_age_s:
            self.get_logger().warn(
                f"{self.gps_topic} bayat - kacis rotasi GPS'e cevrilemedi"
            )
            return

        pose = self._current_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose

        # /raw/fix is at the old GPS/base reference point while the Nav2 path
        # is referenced to the new centered nav2_base_link. Move the GPS anchor
        # by the same body-frame lever arm before applying plan deltas.
        c = math.cos(ryaw)
        ss = math.sin(ryaw)
        base_east = self.gps_to_base_x * c - self.gps_to_base_y * ss
        base_north = self.gps_to_base_x * ss + self.gps_to_base_y * c
        anchor_lla = enu_offset_to_lla(
            base_east,
            base_north,
            0.0,
            (
                float(self.latest_gps.latitude),
                float(self.latest_gps.longitude),
                float(self.latest_gps.altitude),
            ),
        )

        now_msg = self.get_clock().now().to_msg()
        result = StableGpsPath()
        result.header.stamp = now_msg
        result.header.frame_id = "wgs84"
        self.escape_route_id += 1
        result.route_id = self.escape_route_id
        result.source_frame = self.goal_frame
        result.total_length_m = float(candidate.path_length)

        points = []
        for pose_stamped in candidate.poses:
            p = pose_stamped.pose.position
            map_dx = float(p.x) - rx
            map_dy = float(p.y) - ry
            # map/odom are ENU in this package (+X East, +Y North).
            # Use the Nav2 map delta directly for WGS84 conversion.
            east = map_dx
            north = map_dy
            lat, lon, alt = enu_offset_to_lla(east, north, 0.0, anchor_lla)

            fix = NavSatFix()
            fix.header.stamp = now_msg
            fix.header.frame_id = "wgs84"
            fix.status.status = self.latest_gps.status.status
            fix.status.service = self.latest_gps.status.service
            fix.latitude = lat
            fix.longitude = lon
            fix.altitude = alt
            fix.position_covariance = list(self.latest_gps.position_covariance)
            fix.position_covariance_type = self.latest_gps.position_covariance_type
            points.append(fix)

        result.points = points
        self.escape_gps_pub.publish(result)
        if route_side == "LEFT":
            self.escape_gps_left_pub.publish(result)
        elif route_side == "RIGHT":
            self.escape_gps_right_pub.publish(result)

        self.get_logger().info(
            "KACIS GPS ROTASI YAYINLANDI | "
            f"route_id={result.route_id} | points={len(points)} | "
            f"topic={self.escape_gps_path_topic}"
        )

    def _clear_avoidance_markers(self):
        self.candidate_markers = []
        self.selected_marker = None
        self.escape_path_points = []
        array = MarkerArray()
        clear_all = Marker()
        clear_all.header.frame_id = self.goal_frame
        clear_all.action = Marker.DELETEALL
        array.markers.append(clear_all)
        self.markers_pub.publish(array)

    def publish_active(self, value):
        msg = Bool()
        msg.data = bool(value)
        self.active_pub.publish(msg)

    def publish_stop(self, value):
        msg = Bool()
        msg.data = bool(value)
        self.stop_pub.publish(msg)

    def publish_zero_cmd(self):
        self.cmd_pub.publish(Twist())

    def _set_state(self, state: State):
        self.state = state
        self.state_enter_time = time.monotonic()
        msg = String()
        msg.data = state.value
        self.state_pub.publish(msg)
        self.get_logger().info(f"STATE -> {state.value}")

    def _debug(self, text):
        msg = String()
        msg.data = text
        self.debug_pub.publish(msg)

    def status_tick(self):
        self.publish_active(
            self.state
            in (
                State.STOPPING,
                State.PLANNING,
                State.NAVIGATING,
                State.BLOCKED,
            )
        )
        state_msg = String()
        state_msg.data = self.state.value
        self.state_pub.publish(state_msg)

        if self.state == State.NORMAL and self.latest_prediction is not None:
            self._debug(
                "MONITOR | "
                f"carpismaya={self.latest_prediction.travel_distance_m:.2f}m"
            )


def main(args=None):
    rclpy.init(args=args)
    node = AutoAvoidanceSupervisor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # SIGINT may invalidate the ROS context before this finally block runs.
        # Publishing after that raises RCLError and produced a misleading crash
        # during an otherwise normal Ctrl-C shutdown.
        if rclpy.ok():
            try:
                node.publish_zero_cmd()
                node.publish_stop(True)
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
