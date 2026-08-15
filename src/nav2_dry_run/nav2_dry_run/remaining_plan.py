#!/usr/bin/env python3

import math
from typing import Optional

import rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy


class RemainingPlanPublisher(Node):
    """Publish the not-yet-passed part of Nav2's global path.

    This node is visualization/diagnostics only:
      - subscribes to /plan and /nav2_dry_run/odometry
      - publishes /nav2_dry_run/plan_remaining
      - NEVER sends a goal
      - NEVER publishes Twist
      - NEVER changes the path Nav2's controller follows

    In this project map->odom is intentionally identity, therefore odometry XY
    may be compared directly with /plan XY.
    """

    def __init__(self):
        super().__init__("nav2_remaining_plan")

        self.declare_parameter("plan_topic", "/plan")
        self.declare_parameter("odom_topic", "/nav2_dry_run/odometry")
        self.declare_parameter(
            "output_topic",
            "/nav2_dry_run/plan_remaining",
        )
        self.declare_parameter("publish_rate_hz", 5.0)
        self.declare_parameter("keep_behind_m", 0.15)
        self.declare_parameter("goal_clear_distance_m", 0.30)

        plan_topic = str(self.get_parameter("plan_topic").value)
        odom_topic = str(self.get_parameter("odom_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        publish_rate = float(self.get_parameter("publish_rate_hz").value)
        self.keep_behind_m = float(self.get_parameter("keep_behind_m").value)
        self.goal_clear_distance = float(
            self.get_parameter("goal_clear_distance_m").value
        )

        self.latest_plan: Optional[Path] = None
        self.latest_odom: Optional[Odometry] = None
        self.last_closest_index = 0

        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(Path, plan_topic, self.plan_cb, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_cb, reliable_qos)
        self.pub = self.create_publisher(Path, output_topic, 10)

        self.create_timer(1.0 / max(1.0, publish_rate), self.timer_cb)

        self.get_logger().info(
            f"Remaining-plan publisher: {plan_topic} -> {output_topic}"
        )

    def plan_cb(self, msg: Path):
        self.latest_plan = msg
        self.last_closest_index = 0

    def odom_cb(self, msg: Odometry):
        self.latest_odom = msg

    def timer_cb(self):
        if self.latest_plan is None:
            return

        out = Path()
        out.header = self.latest_plan.header
        out.header.stamp = self.get_clock().now().to_msg()

        poses = self.latest_plan.poses
        if not poses:
            self.pub.publish(out)
            return

        if self.latest_odom is None:
            out.poses = list(poses)
            self.pub.publish(out)
            return

        rx = float(self.latest_odom.pose.pose.position.x)
        ry = float(self.latest_odom.pose.pose.position.y)

        # Search forward from the previous nearest index. A small amount of
        # backward search handles localization jitter without jumping to an
        # old self-crossing section of the path.
        search_start = max(0, self.last_closest_index - 8)

        best_i = search_start
        best_d2 = float("inf")
        for i in range(search_start, len(poses)):
            p = poses[i].pose.position
            d2 = (float(p.x) - rx) ** 2 + (float(p.y) - ry) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_i = i

        self.last_closest_index = max(self.last_closest_index, best_i)

        # If we are at the goal, clear the visualization.
        gp = poses[-1].pose.position
        if math.hypot(float(gp.x) - rx, float(gp.y) - ry) <= self.goal_clear_distance:
            self.pub.publish(out)
            return

        # Keep at most a short physical tail behind the nearest path pose.
        start_i = self.last_closest_index
        accumulated = 0.0
        while start_i > 0 and accumulated < self.keep_behind_m:
            a = poses[start_i].pose.position
            b = poses[start_i - 1].pose.position
            accumulated += math.hypot(
                float(a.x) - float(b.x),
                float(a.y) - float(b.y),
            )
            start_i -= 1

        out.poses = list(poses[start_i:])
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = RemainingPlanPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
