#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class ForwardOnlyFilter(Node):
    def __init__(self):
        super().__init__("nav2_forward_only_filter")
        self.declare_parameter("input_topic", "/nav2_dry_run/cmd_vel_unfiltered")
        self.declare_parameter("output_topic", "/nav2_dry_run/cmd_vel_raw")
        # planner_server'daki minimum_turning_radius (nav2_params.yaml) ile
        # HIZALI tutulmali - bkz. launch dosyasindaki ayni parametrenin notu.
        self.declare_parameter("minimum_turning_radius_m", 1.8)

        self.input_topic = str(self.get_parameter("input_topic").value)
        self.output_topic = str(self.get_parameter("output_topic").value)
        self.min_radius = max(
            0.01, float(self.get_parameter("minimum_turning_radius_m").value)
        )

        self.pub = self.create_publisher(Twist, self.output_topic, 20)
        self.create_subscription(Twist, self.input_topic, self._cb, 20)

        self.get_logger().info(
            f"FORWARD ONLY FILTER: {self.input_topic} -> {self.output_topic}, "
            f"Rmin={self.min_radius:.2f}m"
        )

    def _cb(self, msg: Twist):
        out = Twist()
        out.linear.x = max(0.0, float(msg.linear.x))
        out.linear.y = float(msg.linear.y)
        out.linear.z = float(msg.linear.z)
        out.angular.x = float(msg.angular.x)
        out.angular.y = float(msg.angular.y)

        requested_w = float(msg.angular.z)
        if out.linear.x <= 1.0e-4:
            out.linear.x = 0.0
            out.angular.z = 0.0
            if float(msg.linear.x) < -1.0e-4:
                self.get_logger().warn(
                    "Negatif linear.x engellendi.", throttle_duration_sec=1.0
                )
        else:
            max_w = out.linear.x / self.min_radius
            out.angular.z = max(-max_w, min(max_w, requested_w))
            if abs(requested_w) > max_w + 1.0e-6:
                self.get_logger().warn(
                    f"Yaw rate Rmin={self.min_radius:.2f}m sinirina clamp edildi.",
                    throttle_duration_sec=1.0,
                )

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ForwardOnlyFilter()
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
