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


def quaternion_multiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def quaternion_inverse(q):
    x, y, z, w = q
    norm_sq = x * x + y * y + z * z + w * w
    if norm_sq < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    return -x / norm_sq, -y / norm_sq, -z / norm_sq, w / norm_sq


def quaternion_normalize(q):
    norm = math.sqrt(sum(value * value for value in q))
    if norm < 1e-12:
        return 0.0, 0.0, 0.0, 1.0
    return tuple(value / norm for value in q)


def rotate_vector(q, vector):
    q_normalized = quaternion_normalize(q)
    vector_quaternion = (vector[0], vector[1], vector[2], 0.0)
    result = quaternion_multiply(
        quaternion_multiply(q_normalized, vector_quaternion),
        quaternion_inverse(q_normalized),
    )
    return result[0], result[1], result[2]


class LioOdomBridge(Node):
    """
    Converts LIO-SAM's lidar pose into a Nav2-only vehicle-base pose.

    Input:
      /lio_sam/mapping/odometry
      pose = T_odom_lidar

    Output:
      /nav2_dry_run/odometry
      pose = T_odom_nav2_base_link

    TF:
      odom -> nav2_base_link

    The launch file remaps this node's /tf output to
    /nav2_dry_run/tf, so the existing LIO-SAM TF tree is not modified.
    """

    def __init__(self):
        super().__init__("lio_odom_bridge")

        self.declare_parameter(
            "input_odom_topic",
            "/lio_sam/mapping/odometry",
        )
        self.declare_parameter(
            "output_odom_topic",
            "/nav2_dry_run/odometry",
        )
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter(
            "output_child_frame",
            "nav2_base_link",
        )

        # Physical T_base_lidar from robot.urdf.xacro.
        self.declare_parameter("base_to_lidar_x", 0.124)
        self.declare_parameter("base_to_lidar_y", 0.0)
        self.declare_parameter("base_to_lidar_z", 0.65)
        self.declare_parameter("base_to_lidar_qx", 0.0)
        self.declare_parameter("base_to_lidar_qy", 0.0)
        self.declare_parameter("base_to_lidar_qz", 0.0)
        self.declare_parameter("base_to_lidar_qw", 1.0)

        self.input_topic = self.get_parameter(
            "input_odom_topic"
        ).value
        self.output_topic = self.get_parameter(
            "output_odom_topic"
        ).value
        self.odom_frame = self.get_parameter(
            "odom_frame"
        ).value
        self.output_child_frame = self.get_parameter(
            "output_child_frame"
        ).value

        self.base_to_lidar_translation = (
            float(self.get_parameter("base_to_lidar_x").value),
            float(self.get_parameter("base_to_lidar_y").value),
            float(self.get_parameter("base_to_lidar_z").value),
        )
        self.base_to_lidar_rotation = quaternion_normalize((
            float(self.get_parameter("base_to_lidar_qx").value),
            float(self.get_parameter("base_to_lidar_qy").value),
            float(self.get_parameter("base_to_lidar_qz").value),
            float(self.get_parameter("base_to_lidar_qw").value),
        ))

        input_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        output_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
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
            "Isolated Nav2 bridge started: "
            f"{self.input_topic} -> {self.output_topic}; "
            "TF child=nav2_base_link."
        )

    def odom_callback(self, message):
        # Input pose is T_odom_lidar.
        odom_lidar_q = quaternion_normalize((
            message.pose.pose.orientation.x,
            message.pose.pose.orientation.y,
            message.pose.pose.orientation.z,
            message.pose.pose.orientation.w,
        ))

        # T_lidar_base = inverse(T_base_lidar).
        lidar_base_q = quaternion_inverse(
            self.base_to_lidar_rotation
        )
        lidar_base_translation = rotate_vector(
            lidar_base_q,
            (
                -self.base_to_lidar_translation[0],
                -self.base_to_lidar_translation[1],
                -self.base_to_lidar_translation[2],
            ),
        )

        # T_odom_base = T_odom_lidar * T_lidar_base.
        odom_base_q = quaternion_normalize(
            quaternion_multiply(
                odom_lidar_q,
                lidar_base_q,
            )
        )
        rotated_offset = rotate_vector(
            odom_lidar_q,
            lidar_base_translation,
        )

        odom_base_position = (
            message.pose.pose.position.x + rotated_offset[0],
            message.pose.pose.position.y + rotated_offset[1],
            message.pose.pose.position.z + rotated_offset[2],
        )

        transform = TransformStamped()
        transform.header.stamp = message.header.stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.output_child_frame

        transform.transform.translation.x = odom_base_position[0]
        transform.transform.translation.y = odom_base_position[1]
        transform.transform.translation.z = odom_base_position[2]
        transform.transform.rotation.x = odom_base_q[0]
        transform.transform.rotation.y = odom_base_q[1]
        transform.transform.rotation.z = odom_base_q[2]
        transform.transform.rotation.w = odom_base_q[3]

        # Remapped by launch to /nav2_dry_run/tf.
        self.tf_broadcaster.sendTransform(transform)

        output = Odometry()
        output.header = transform.header
        output.child_frame_id = self.output_child_frame

        output.pose.pose.position.x = odom_base_position[0]
        output.pose.pose.position.y = odom_base_position[1]
        output.pose.pose.position.z = odom_base_position[2]
        output.pose.pose.orientation.x = odom_base_q[0]
        output.pose.pose.orientation.y = odom_base_q[1]
        output.pose.pose.orientation.z = odom_base_q[2]
        output.pose.pose.orientation.w = odom_base_q[3]

        output.pose.covariance = message.pose.covariance

        # Mapping odometry currently publishes zero twist. Copying it is safe
        # for dry-run and preserves message semantics without inventing speed.
        output.twist = message.twist

        self.odom_publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = LioOdomBridge()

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
