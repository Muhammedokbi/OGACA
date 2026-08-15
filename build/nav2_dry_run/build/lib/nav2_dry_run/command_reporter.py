#!/usr/bin/env python3

import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import String

from nav2_dry_run_msgs.msg import MerveCommand


class CommandReporter(Node):
    """Convert isolated Nav2 velocity commands into readable instructions.

    Safety / architecture:
      - This node NEVER publishes geometry_msgs/Twist.
      - It NEVER publishes to /cmd_vel.
      - It only observes /nav2_dry_run/cmd_vel.
      - Human-readable text remains on /nav2_dry_run/instruction.
      - The exact same command interpretation is also published as a
        structured nav2_dry_run_msgs/MerveCommand message on /merve.
    """

    def __init__(self) -> None:
        super().__init__('nav2_command_reporter')

        self.declare_parameter(
            'input_topic',
            '/nav2_dry_run/cmd_vel',
        )
        self.declare_parameter(
            'fallback_input_topic',
            '/nav2_dry_run/cmd_vel_raw',
        )
        self.declare_parameter(
            'instruction_topic',
            '/nav2_dry_run/instruction',
        )
        self.declare_parameter(
            'merve_topic',
            '/merve',
        )
        self.declare_parameter(
            'plan_topic',
            '/plan',
        )
        self.declare_parameter(
            'plan_summary_topic',
            '/nav2_dry_run/plan_summary',
        )
        self.declare_parameter('wheelbase_m', 1.74)
        self.declare_parameter('report_rate_hz', 2.0)
        self.declare_parameter('stale_timeout_s', 1.0)
        self.declare_parameter('linear_deadband_mps', 0.01)
        self.declare_parameter('angular_deadband_radps', 0.01)

        self.input_topic = str(
            self.get_parameter('input_topic').value
        )
        self.fallback_input_topic = str(
            self.get_parameter('fallback_input_topic').value
        )
        instruction_topic = str(
            self.get_parameter('instruction_topic').value
        )
        merve_topic = str(
            self.get_parameter('merve_topic').value
        )
        plan_topic = str(
            self.get_parameter('plan_topic').value
        )
        plan_summary_topic = str(
            self.get_parameter('plan_summary_topic').value
        )

        self.wheelbase_m = float(
            self.get_parameter('wheelbase_m').value
        )
        report_rate_hz = float(
            self.get_parameter('report_rate_hz').value
        )
        self.stale_timeout_s = float(
            self.get_parameter('stale_timeout_s').value
        )
        self.linear_deadband_mps = float(
            self.get_parameter('linear_deadband_mps').value
        )
        self.angular_deadband_radps = float(
            self.get_parameter('angular_deadband_radps').value
        )

        if self.wheelbase_m <= 0.0:
            raise ValueError('wheelbase_m must be greater than zero')
        if report_rate_hz <= 0.0:
            raise ValueError('report_rate_hz must be greater than zero')

        self.latest_cmd: Optional[Twist] = None
        self.latest_cmd_time = None
        self.latest_fallback_cmd: Optional[Twist] = None
        self.latest_fallback_cmd_time = None
        self.last_instruction = ''

        self.instruction_pub = self.create_publisher(
            String,
            instruction_topic,
            10,
        )
        self.merve_pub = self.create_publisher(
            MerveCommand,
            merve_topic,
            10,
        )
        self.plan_summary_pub = self.create_publisher(
            String,
            plan_summary_topic,
            10,
        )

        self.create_subscription(
            Twist,
            self.input_topic,
            self.command_callback,
            20,
        )
        self.create_subscription(
            Twist,
            self.fallback_input_topic,
            self.fallback_command_callback,
            20,
        )
        self.create_subscription(
            Path,
            plan_topic,
            self.plan_callback,
            10,
        )

        self.create_timer(
            1.0 / report_rate_hz,
            self.report_timer_callback,
        )

        self.get_logger().info(
            'Nav2 dry-run command reporter started.\n'
            f'  Primary command: {self.input_topic}\n'
            f'  Raw fallback: {self.fallback_input_topic}\n'
            f'  Structured output: {merve_topic}\n'
            f'  Wheelbase: {self.wheelbase_m:.3f} m\n'
            '  This node does NOT publish Twist commands.'
        )

    def command_callback(self, msg: Twist) -> None:
        self.latest_cmd = msg
        self.latest_cmd_time = self.get_clock().now()

    def fallback_command_callback(self, msg: Twist) -> None:
        self.latest_fallback_cmd = msg
        self.latest_fallback_cmd_time = self.get_clock().now()

    def _select_fresh_command(self):
        now = self.get_clock().now()

        if self.latest_cmd is not None and self.latest_cmd_time is not None:
            age = (now - self.latest_cmd_time).nanoseconds / 1e9
            if age <= self.stale_timeout_s:
                return self.latest_cmd, self.latest_cmd_time, 'SMOOTHED'

        if (
            self.latest_fallback_cmd is not None
            and self.latest_fallback_cmd_time is not None
        ):
            age = (now - self.latest_fallback_cmd_time).nanoseconds / 1e9
            if age <= self.stale_timeout_s:
                return (
                    self.latest_fallback_cmd,
                    self.latest_fallback_cmd_time,
                    'RAW_FALLBACK',
                )

        return None, None, 'NONE'

    def report_timer_callback(self) -> None:
        selected_cmd, selected_time, selected_source = self._select_fresh_command()

        if selected_cmd is None or selected_time is None:
            # Distinguish "never received anything" from stale data.
            ever_received = (
                self.latest_cmd_time is not None
                or self.latest_fallback_cmd_time is not None
            )
            if ever_received:
                newest_time = max(
                    [
                        t for t in (
                            self.latest_cmd_time,
                            self.latest_fallback_cmd_time,
                        )
                        if t is not None
                    ],
                    key=lambda t: t.nanoseconds,
                )
                age = (
                    self.get_clock().now() - newest_time
                ).nanoseconds / 1e9
                text = (
                    f'DUR | Son Nav2 komutu {age:.1f} saniye önce geldi; '
                    'komut zaman aşımına uğradı.'
                )
                state = 'STALE'
            else:
                text = 'NAV2 KOMUTU BEKLENİYOR | Araç komutu üretilmedi.'
                state = 'WAITING'
            self.publish_instruction(text)
            self.publish_merve(
                state=state,
                has_command=False,
                ackermann_valid=True,
                direction='DUR',
                speed_mps=0.0,
                steering_direction='DÜZ',
                steering_angle_deg=0.0,
                yaw_direction='DÜZ',
                yaw_rate_deg_s=0.0,
                turn_radius_m=math.inf,
                linear_x_mps=0.0,
                angular_z_radps=0.0,
                summary=text,
            )
            return

        v = float(selected_cmd.linear.x)
        w = float(selected_cmd.angular.z)

        v_zero = abs(v) < self.linear_deadband_mps
        w_zero = abs(w) < self.angular_deadband_radps

        if v_zero and w_zero:
            text = 'DUR | Hız: 0.00 m/s | Direksiyon: 0.0°'
            self.publish_instruction(text)
            self.publish_merve(
                state='STOPPED',
                has_command=True,
                ackermann_valid=True,
                direction='DUR',
                speed_mps=0.0,
                steering_direction='DÜZ',
                steering_angle_deg=0.0,
                yaw_direction='DÜZ',
                yaw_rate_deg_s=0.0,
                turn_radius_m=math.inf,
                linear_x_mps=v,
                angular_z_radps=w,
                summary=text,
            )
            return

        if v_zero and not w_zero:
            side = 'SOLA' if w > 0.0 else 'SAĞA'
            text = (
                f'GEÇERSİZ ACKERMANN İSTEĞİ | Yerinde {side} dönme | '
                f'Yaw hızı: {math.degrees(w):.1f}°/s | '
                'Araç yerinde dönememeli.'
            )
            self.publish_instruction(text)
            self.publish_merve(
                state='INVALID_ACKERMANN',
                has_command=True,
                ackermann_valid=False,
                direction='DUR',
                speed_mps=0.0,
                steering_direction='DÜZ',
                steering_angle_deg=0.0,
                yaw_direction=side,
                yaw_rate_deg_s=math.degrees(w),
                turn_radius_m=0.0,
                linear_x_mps=v,
                angular_z_radps=w,
                summary=text,
            )
            return

        motion = 'İLERİ' if v > 0.0 else 'GERİ'
        speed = abs(v)

        if w_zero:
            text = (
                f'{motion} DÜZ | Hız: {speed:.2f} m/s | '
                'Direksiyon: 0.0° | Dönüş yarıçapı: sonsuz'
            )
            self.publish_instruction(text)
            self.publish_merve(
                state='ACTIVE',
                has_command=True,
                ackermann_valid=True,
                direction=motion,
                speed_mps=speed,
                steering_direction='DÜZ',
                steering_angle_deg=0.0,
                yaw_direction='DÜZ',
                yaw_rate_deg_s=0.0,
                turn_radius_m=math.inf,
                linear_x_mps=v,
                angular_z_radps=w,
                summary=text,
            )
            return

        # Same bicycle-model conversion used by the existing reporter:
        # omega = v * tan(delta) / wheelbase
        steering_rad = math.atan(self.wheelbase_m * w / v)
        steering_deg = math.degrees(steering_rad)
        turn_radius = abs(v / w)

        steering_side = 'SOLA' if steering_deg > 0.0 else 'SAĞA'
        vehicle_yaw_side = 'SOLA' if w > 0.0 else 'SAĞA'

        text = (
            f'{motion} | Hız: {speed:.2f} m/s | '
            f'Direksiyon: {steering_side} {abs(steering_deg):.1f}° | '
            f'Araç yönelimi: {vehicle_yaw_side} '
            f'{abs(math.degrees(w)):.1f}°/s | '
            f'Dönüş yarıçapı: {turn_radius:.2f} m'
        )

        self.publish_instruction(text)
        self.publish_merve(
            state='ACTIVE',
            has_command=True,
            ackermann_valid=True,
            direction=motion,
            speed_mps=speed,
            steering_direction=steering_side,
            steering_angle_deg=steering_deg,
            yaw_direction=vehicle_yaw_side,
            yaw_rate_deg_s=math.degrees(w),
            turn_radius_m=turn_radius,
            linear_x_mps=v,
            angular_z_radps=w,
            summary=text,
        )

    def publish_merve(
        self,
        *,
        state: str,
        has_command: bool,
        ackermann_valid: bool,
        direction: str,
        speed_mps: float,
        steering_direction: str,
        steering_angle_deg: float,
        yaw_direction: str,
        yaw_rate_deg_s: float,
        turn_radius_m: float,
        linear_x_mps: float,
        angular_z_radps: float,
        summary: str,
    ) -> None:
        msg = MerveCommand()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'nav2_base_link'

        msg.state = state
        msg.has_command = bool(has_command)
        msg.ackermann_valid = bool(ackermann_valid)
        msg.direction = direction
        msg.speed_mps = float(speed_mps)
        msg.steering_direction = steering_direction
        msg.steering_angle_deg = float(steering_angle_deg)
        msg.yaw_direction = yaw_direction
        msg.yaw_rate_deg_s = float(yaw_rate_deg_s)
        msg.turn_radius_m = float(turn_radius_m)
        msg.linear_x_mps = float(linear_x_mps)
        msg.angular_z_radps = float(angular_z_radps)
        msg.summary = summary

        self.merve_pub.publish(msg)

    def publish_instruction(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.instruction_pub.publish(msg)

        # Avoid repeating identical console lines continuously.
        if text != self.last_instruction:
            self.get_logger().info(text)
            self.last_instruction = text

    def plan_callback(self, msg: Path) -> None:
        poses = msg.poses
        if len(poses) < 2:
            summary = (
                f'PLAN | Frame: {msg.header.frame_id} | '
                f'Nokta sayısı: {len(poses)} | Yetersiz plan verisi'
            )
            self.publish_plan_summary(summary)
            return

        total_length = 0.0
        forward_segments = 0
        reverse_segments = 0
        direction_changes = 0
        previous_direction = 0

        for index in range(len(poses) - 1):
            first = poses[index].pose
            second = poses[index + 1].pose

            dx = second.position.x - first.position.x
            dy = second.position.y - first.position.y
            segment_length = math.hypot(dx, dy)
            total_length += segment_length

            if segment_length < 1e-6:
                continue

            yaw = self.quaternion_to_yaw(
                first.orientation.x,
                first.orientation.y,
                first.orientation.z,
                first.orientation.w,
            )

            heading_x = math.cos(yaw)
            heading_y = math.sin(yaw)
            direction_dot = dx * heading_x + dy * heading_y
            direction = 1 if direction_dot >= 0.0 else -1

            if direction > 0:
                forward_segments += 1
            else:
                reverse_segments += 1

            if previous_direction != 0 and direction != previous_direction:
                direction_changes += 1
            previous_direction = direction

        start = poses[0].pose.position
        goal = poses[-1].pose.position

        summary = (
            f'PLAN | Frame: {msg.header.frame_id} | '
            f'Uzunluk: {total_length:.2f} m | '
            f'Nokta: {len(poses)} | '
            f'İleri segment: {forward_segments} | '
            f'Geri segment: {reverse_segments} | '
            f'Yön değişimi: {direction_changes} | '
            f'Başlangıç: ({start.x:.2f}, {start.y:.2f}) | '
            f'Hedef: ({goal.x:.2f}, {goal.y:.2f})'
        )
        self.publish_plan_summary(summary)

    def publish_plan_summary(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.plan_summary_pub.publish(msg)
        self.get_logger().info(text)

    @staticmethod
    def quaternion_to_yaw(
        x: float,
        y: float,
        z: float,
        w: float,
    ) -> float:
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None

    try:
        node = CommandReporter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        if node is not None:
            node.get_logger().fatal(f'Command reporter failed: {exc}')
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
