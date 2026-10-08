#!/usr/bin/env python3

import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from .avoidance_geometry import (
    normalize_angle,
    quaternion_from_yaw,
    relative_to_global,
    yaw_from_quaternion,
)


ACTION_NAME = "/navigate_to_pose"
ODOM_TOPIC = "/nav2_dry_run/odometry"
GOAL_FRAME = "map"


def parse_number(text):
    return float(text.strip().replace(",", "."))


def parse_angle(text):
    value = text.strip().lower().replace(",", ".")
    if value.endswith("deg"):
        return math.radians(float(value[:-3]))
    if value.endswith("rad"):
        return float(value[:-3])
    # Bare angle values are radians.
    return float(value)


def status_name(status):
    names = {
        GoalStatus.STATUS_UNKNOWN: "UNKNOWN",
        GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
        GoalStatus.STATUS_EXECUTING: "EXECUTING",
        GoalStatus.STATUS_CANCELING: "CANCELING",
        GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
        GoalStatus.STATUS_CANCELED: "CANCELED",
        GoalStatus.STATUS_ABORTED: "ABORTED",
    }
    return names.get(status, str(status))


class NavGoalClient(Node):
    def __init__(self):
        super().__init__("navgoal_client")
        self.action_client = ActionClient(self, NavigateToPose, ACTION_NAME)
        self.last_feedback_print = 0.0

    def wait_for_nav2(self, timeout_s=10.0):
        start = time.monotonic()
        while rclpy.ok():
            if self.action_client.wait_for_server(timeout_sec=0.5):
                return True
            if time.monotonic() - start >= timeout_s:
                return False
        return False

    def feedback_callback(self, feedback_msg):
        now = time.monotonic()
        if now - self.last_feedback_print < 0.5:
            return
        self.last_feedback_print = now
        fb = feedback_msg.feedback
        current = fb.current_pose.pose.position
        print(
            f"NAV2 | kalan={fb.distance_remaining:.2f} m | "
            f"konum=({current.x:.2f}, {current.y:.2f})"
        )

    def send_goal(self, x, y, yaw):
        if not self.wait_for_nav2():
            print(
                "HATA: /navigate_to_pose bulunamadi. "
                "Nav2 'Managed nodes are active' olmali."
            )
            return 2

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = GOAL_FRAME
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0

        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        goal.behavior_tree = ""

        print(
            f"GOAL -> frame={GOAL_FRAME} | x={x:.3f} | y={y:.3f} | "
            f"theta={yaw:.4f} rad ({math.degrees(yaw):.2f} deg)"
        )

        send_future = self.action_client.send_goal_async(
            goal, feedback_callback=self.feedback_callback
        )
        rclpy.spin_until_future_complete(self, send_future)

        handle = send_future.result()
        if handle is None or not handle.accepted:
            print("HATA: Nav2 goal'i reddetti.")
            return 3

        result_future = handle.get_result_async()
        try:
            while rclpy.ok() and not result_future.done():
                rclpy.spin_once(self, timeout_sec=0.1)
        except KeyboardInterrupt:
            cancel_future = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=2.0)
            return 130

        wrapped = result_future.result()
        if wrapped is None:
            return 4

        result = wrapped.result
        print(
            f"SONUC -> {status_name(wrapped.status)} | "
            f"error_code={getattr(result, 'error_code', 0)} | "
            f"{getattr(result, 'error_msg', '')}"
        )
        return 0 if wrapped.status == GoalStatus.STATUS_SUCCEEDED else 5


class OdomWaiter(Node):
    def __init__(self):
        super().__init__("navgoal_odom_reader")
        self.last_odom = None
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(Odometry, ODOM_TOPIC, self._cb, qos)

    def _cb(self, msg):
        self.last_odom = msg

    def wait(self, timeout_s=5.0):
        start = time.monotonic()
        while rclpy.ok() and self.last_odom is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.monotonic() - start >= timeout_s:
                return None
        return self.last_odom


def abs_main(args=None):
    argv = list(sys.argv[1:] if args is None else args)
    if len(argv) != 3:
        print("Kullanim: navgoal_abs X Y THETA   (THETA: rad, veya 30deg)")
        return

    x = parse_number(argv[0])
    y = parse_number(argv[1])
    yaw = normalize_angle(parse_angle(argv[2]))

    rclpy.init()
    node = NavGoalClient()
    try:
        code = node.send_goal(x, y, yaw)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if code:
        raise SystemExit(code)


def rel_main(args=None):
    argv = list(sys.argv[1:] if args is None else args)
    if len(argv) != 3:
        print(
            "Kullanim: navgoal_rel DX DY DTHETA\n"
            "DX+: ileri, DY+: sol, DTHETA=0: mevcut yonu koru."
        )
        return

    dx = parse_number(argv[0])
    dy = parse_number(argv[1])
    dtheta = parse_angle(argv[2])

    rclpy.init()
    odom_node = OdomWaiter()
    try:
        odom = odom_node.wait()
    finally:
        odom_node.destroy_node()

    if odom is None:
        print(f"HATA: {ODOM_TOPIC} gelmedi.")
        if rclpy.ok():
            rclpy.shutdown()
        raise SystemExit(2)

    p = odom.pose.pose.position
    q = odom.pose.pose.orientation
    yaw0 = yaw_from_quaternion(q.x, q.y, q.z, q.w)
    tx, ty, tyaw = relative_to_global(p.x, p.y, yaw0, dx, dy, dtheta)

    print(
        f"REL -> mevcut=({p.x:.3f},{p.y:.3f},{yaw0:.3f}) | "
        f"istek=({dx:.3f},{dy:.3f},{dtheta:.3f}) | "
        f"hedef=({tx:.3f},{ty:.3f},{tyaw:.3f})"
    )

    node = NavGoalClient()
    try:
        code = node.send_goal(tx, ty, tyaw)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if code:
        raise SystemExit(code)
