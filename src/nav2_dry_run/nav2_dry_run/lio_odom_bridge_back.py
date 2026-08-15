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
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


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

    return (
        -x / norm_sq,
        -y / norm_sq,
        -z / norm_sq,
        w / norm_sq,
    )


def rotate_vector(q, vector):
    vx, vy, vz = vector

    vector_quaternion = (vx, vy, vz, 0.0)
    rotated = quaternion_multiply(
        quaternion_multiply(q, vector_quaternion),
        quaternion_inverse(q),
    )

    return rotated[0], rotated[1], rotated[2]


class LioOdomBridge(Node):

    def __init__(self):
        super().__init__('lio_odom_bridge')

        self.declare_parameter(
            'input_odom_topic',
            '/lio_sam/mapping/odometry',
        )
        self.declare_parameter(
            'output_odom_topic',
            '/nav2_dry_run/odometry',
        )
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('lidar_frame', 'lidar_link')

        self.input_topic = self.get_parameter(
            'input_odom_topic'
        ).value
        self.output_topic = self.get_parameter(
            'output_odom_topic'
        ).value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.lidar_frame = self.get_parameter('lidar_frame').value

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

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        self.odom_publisher = self.create_publisher(
            Odometry,
            self.output_topic,
            output_qos,
        )

        self.subscription = self.create_subscription(
            Odometry,
            self.input_topic,
            self.odom_callback,
            input_qos,
        )

        self.warned_missing_transform = False

        self.get_logger().info(
            f'LIO odometry bridge started: '
            f'{self.input_topic} -> {self.output_topic}'
        )

    def odom_callback(self, message):
        try:
            base_to_lidar = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.lidar_frame,
                rclpy.time.Time(),
            )
        except Exception as exception:
            if not self.warned_missing_transform:
                self.get_logger().warning(
                    f'Waiting for {self.base_frame} -> '
                    f'{self.lidar_frame} transform: {exception}'
                )
                self.warned_missing_transform = True
            return

        self.warned_missing_transform = False

        # T_odom_base = T_odom_lidar * inverse(T_base_lidar)

        odom_lidar_q = (
            message.pose.pose.orientation.x,
            message.pose.pose.orientation.y,
            message.pose.pose.orientation.z,
            message.pose.pose.orientation.w,
        )

        base_lidar_q = (
            base_to_lidar.transform.rotation.x,
            base_to_lidar.transform.rotation.y,
            base_to_lidar.transform.rotation.z,
            base_to_lidar.transform.rotation.w,
        )

        lidar_base_q = quaternion_inverse(base_lidar_q)
        odom_base_q = quaternion_multiply(
            odom_lidar_q,
            lidar_base_q,
        )

        base_lidar_translation = (
            base_to_lidar.transform.translation.x,
            base_to_lidar.transform.translation.y,
            base_to_lidar.transform.translation.z,
        )

        lidar_base_translation = rotate_vector(
            lidar_base_q,
            (
                -base_lidar_translation[0],
                -base_lidar_translation[1],
                -base_lidar_translation[2],
            ),
        )

        translated_offset = rotate_vector(
            odom_lidar_q,
            lidar_base_translation,
        )

        odom_base_x = (
            message.pose.pose.position.x + translated_offset[0]
        )
        odom_base_y = (
            message.pose.pose.position.y + translated_offset[1]
        )
        odom_base_z = (
            message.pose.pose.position.z + translated_offset[2]
        )

        transform = TransformStamped()
        transform.header.stamp = message.header.stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame

        transform.transform.translation.x = odom_base_x
        transform.transform.translation.y = odom_base_y
        transform.transform.translation.z = odom_base_z

        transform.transform.rotation.x = odom_base_q[0]
        transform.transform.rotation.y = odom_base_q[1]
        transform.transform.rotation.z = odom_base_q[2]
        transform.transform.rotation.w = odom_base_q[3]

        self.tf_broadcaster.sendTransform(transform)

        nav2_odom = Odometry()
        nav2_odom.header = transform.header
        nav2_odom.child_frame_id = self.base_frame

        nav2_odom.pose.pose.position.x = odom_base_x
        nav2_odom.pose.pose.position.y = odom_base_y
        nav2_odom.pose.pose.position.z = odom_base_z

        nav2_odom.pose.pose.orientation.x = odom_base_q[0]
        nav2_odom.pose.pose.orientation.y = odom_base_q[1]
        nav2_odom.pose.pose.orientation.z = odom_base_q[2]
        nav2_odom.pose.pose.orientation.w = odom_base_q[3]

        nav2_odom.pose.covariance = message.pose.covariance

        # LIO-SAM mapping odometry twist alanı sıfır olabilir.
        # Dry-run için bu güvenlidir; gerçek araca komut verilmez.
        nav2_odom.twist = message.twist

        self.odom_publisher.publish(nav2_odom)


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


if __name__ == '__main__':
    main()
