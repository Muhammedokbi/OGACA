#!/usr/bin/env python3

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from tf2_ros import TransformBroadcaster


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    # ROS ENU yaw: 0 = +X (East), +pi/2 = +Y (North).
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quaternion(yaw: float):
    half = 0.5 * yaw
    return 0.0, 0.0, math.sin(half), math.cos(half)


def rotate_xy(x: float, y: float, yaw: float):
    c = math.cos(yaw)
    s = math.sin(yaw)
    return c * x - s * y, s * x + c * y


class MavrosOdomBridge(Node):
    """
    Nav2-only bridge for MAVROS local odometry.

    Input (default):
      /mavros/local_position/odom

    Output:
      /nav2_dry_run/odometry
      header.frame_id = odom
      child_frame_id  = nav2_base_link

    TF:
      odom -> nav2_base_link

    No /mavros/imu/* topic is subscribed by this node.  XY can be translated
    to a startup-local origin without rotating the ENU axes, so +X remains
    East and +Y remains North.  This is important for the package's map-path
    to WGS84 conversion.
    """

    def __init__(self):
        super().__init__("mavros_odom_bridge")

        self.declare_parameter("input_odom_topic", "/mavros/local_position/odom")
        self.declare_parameter("output_odom_topic", "/nav2_dry_run/odometry")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("output_child_frame", "nav2_base_link")

        # Keep ENU axes, but make the first RTK/MAVROS local position (0, 0).
        self.declare_parameter("zero_xy_on_start", True)
        self.declare_parameter("zero_z_on_start", True)
        self.declare_parameter("flatten_z", True)
        self.declare_parameter("flatten_roll_pitch", True)

        # Mechanical / heading mounting correction. Positive = CCW in ROS ENU.
        self.declare_parameter("yaw_offset_deg", 0.0)

        # Offset from MAVROS pose origin (usually FCU/body origin) to the
        # Nav2 vehicle reference point, expressed in the vehicle body frame.
        self.declare_parameter("source_to_base_x", 0.0)
        self.declare_parameter("source_to_base_y", 0.0)
        self.declare_parameter("source_to_base_z", 0.0)

        self.input_topic = str(self.get_parameter("input_odom_topic").value)
        self.output_topic = str(self.get_parameter("output_odom_topic").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.output_child_frame = str(
            self.get_parameter("output_child_frame").value
        )
        self.zero_xy_on_start = bool(self.get_parameter("zero_xy_on_start").value)
        self.zero_z_on_start = bool(self.get_parameter("zero_z_on_start").value)
        self.flatten_z = bool(self.get_parameter("flatten_z").value)
        self.flatten_roll_pitch = bool(
            self.get_parameter("flatten_roll_pitch").value
        )
        self.yaw_offset = math.radians(
            float(self.get_parameter("yaw_offset_deg").value)
        )
        self.source_to_base = (
            float(self.get_parameter("source_to_base_x").value),
            float(self.get_parameter("source_to_base_y").value),
            float(self.get_parameter("source_to_base_z").value),
        )

        self.origin = None

        input_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        output_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )

        self.odom_publisher = self.create_publisher(
            Odometry,
            self.output_topic,
            output_qos,
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry,
            self.input_topic,
            self.odom_callback,
            input_qos,
        )

        self.get_logger().info(
            "MAVROS GPS/RTK odometry bridge started:\n"
            f"  input : {self.input_topic}\n"
            f"  output: {self.output_topic}\n"
            f"  TF    : {self.odom_frame} -> {self.output_child_frame}\n"
            f"  zero_xy_on_start={self.zero_xy_on_start}\n"
            f"  yaw_offset_deg={math.degrees(self.yaw_offset):.3f}\n"
            "  Direct IMU topic subscription: NONE"
        )

    def odom_callback(self, message: Odometry) -> None:
        p = message.pose.pose.position
        q = message.pose.pose.orientation

        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(float(v)) for v in values):
            self.get_logger().warn(
                "Ignoring MAVROS odometry with non-finite pose.",
                throttle_duration_sec=2.0,
            )
            return

        if self.origin is None:
            self.origin = (float(p.x), float(p.y), float(p.z))
            self.get_logger().info(
                "RTK/MAVROS local origin captured: "
                f"x={p.x:.3f}, y={p.y:.3f}, z={p.z:.3f}"
            )

        x = float(p.x)
        y = float(p.y)
        z = float(p.z)

        if self.zero_xy_on_start:
            x -= self.origin[0]
            y -= self.origin[1]
        if self.zero_z_on_start:
            z -= self.origin[2]

        input_yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        output_yaw = normalize_angle(input_yaw + self.yaw_offset)

        # Move from the FCU/source reference point to the configured Nav2
        # vehicle reference point. XY axes remain ENU; only the body offset is
        # rotated by the current vehicle yaw.
        dx, dy = rotate_xy(
            self.source_to_base[0],
            self.source_to_base[1],
            output_yaw,
        )
        x += dx
        y += dy
        z += self.source_to_base[2]

        if self.flatten_z:
            z = 0.0

        if self.flatten_roll_pitch:
            oqx, oqy, oqz, oqw = yaw_to_quaternion(output_yaw)
        else:
            # Ground navigation should normally keep flatten_roll_pitch=true.
            # If disabled, preserve the source quaternion only when no yaw
            # correction is requested; otherwise use a yaw-only quaternion to
            # avoid applying an invalid partial quaternion correction.
            if abs(self.yaw_offset) < 1e-12:
                oqx, oqy, oqz, oqw = q.x, q.y, q.z, q.w
            else:
                oqx, oqy, oqz, oqw = yaw_to_quaternion(output_yaw)

        stamp = message.header.stamp

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.output_child_frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.translation.z = z
        transform.transform.rotation.x = oqx
        transform.transform.rotation.y = oqy
        transform.transform.rotation.z = oqz
        transform.transform.rotation.w = oqw
        self.tf_broadcaster.sendTransform(transform)

        output = Odometry()
        output.header.stamp = stamp
        output.header.frame_id = self.odom_frame
        output.child_frame_id = self.output_child_frame

        output.pose.pose.position.x = x
        output.pose.pose.position.y = y
        output.pose.pose.position.z = z
        output.pose.pose.orientation.x = oqx
        output.pose.pose.orientation.y = oqy
        output.pose.pose.orientation.z = oqz
        output.pose.pose.orientation.w = oqw
        output.pose.covariance = list(message.pose.covariance)

        # MAVROS Odometry twist is already expressed in message.child_frame_id.
        # We keep it as the Nav2 vehicle-body twist. For a ground vehicle only
        # x/y linear and z angular components are operationally important.
        output.twist.twist = message.twist.twist
        output.twist.covariance = list(message.twist.covariance)

        if self.flatten_z:
            output.twist.twist.linear.z = 0.0
            output.twist.twist.angular.x = 0.0
            output.twist.twist.angular.y = 0.0

        self.odom_publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = MavrosOdomBridge()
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
