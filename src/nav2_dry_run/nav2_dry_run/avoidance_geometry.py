import math
from dataclasses import dataclass
from typing import Iterable, Optional, Sequence, Tuple


@dataclass(frozen=True)
class CollisionPrediction:
    travel_distance_m: float
    obstacle_x_m: float
    obstacle_y_m: float


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * yaw
    return 0.0, 0.0, math.sin(half), math.cos(half)


def relative_to_global(
    x0: float,
    y0: float,
    yaw0: float,
    dx: float,
    dy: float,
    dtheta: float,
) -> Tuple[float, float, float]:
    c = math.cos(yaw0)
    s = math.sin(yaw0)
    x = x0 + c * dx - s * dy
    y = y0 + s * dx + c * dy
    yaw = normalize_angle(yaw0 + dtheta)
    return x, y, yaw


def equivalent_ackermann_curvature(
    left_wheel_angle: float,
    right_wheel_angle: float,
    wheelbase_m: float,
    steering_sign: float = 1.0,
) -> float:
    """Return signed centerline curvature [1/m].

    Both wheel angles are expected in radians. Positive means left.
    Uses both Ackermann wheel angles when numerically possible. If one
    wheel is almost straight or the pair is inconsistent, falls back to
    the bicycle-model angle average.
    """
    left = steering_sign * float(left_wheel_angle)
    right = steering_sign * float(right_wheel_angle)

    if wheelbase_m <= 0.0:
        raise ValueError("wheelbase_m must be > 0")

    eps = 1.0e-4
    if abs(left) < eps and abs(right) < eps:
        return 0.0

    same_direction = (left * right) > 0.0
    if same_direction and abs(math.tan(left)) > eps and abs(math.tan(right)) > eps:
        cot_sum = (1.0 / math.tan(left)) + (1.0 / math.tan(right))
        if abs(cot_sum) > eps:
            radius = 0.5 * wheelbase_m * cot_sum
            if abs(radius) > eps:
                return 1.0 / radius

    delta = 0.5 * (left + right)
    if abs(delta) < eps:
        return 0.0
    return math.tan(delta) / wheelbase_m


def pose_along_constant_curvature(
    travel_distance_m: float,
    curvature: float,
) -> Tuple[float, float, float]:
    """Pose of vehicle base in its initial frame after arc length s."""
    s = max(0.0, float(travel_distance_m))
    k = float(curvature)

    if abs(k) < 1.0e-8:
        return s, 0.0, 0.0

    yaw = k * s
    x = math.sin(yaw) / k
    y = (1.0 - math.cos(yaw)) / k
    return x, y, yaw


def point_inside_vehicle_rectangle(
    point_x: float,
    point_y: float,
    vehicle_x: float,
    vehicle_y: float,
    vehicle_yaw: float,
    front_x_m: float,
    rear_x_m: float,
    half_width_m: float,
    padding_m: float,
) -> bool:
    dx = point_x - vehicle_x
    dy = point_y - vehicle_y

    c = math.cos(vehicle_yaw)
    s = math.sin(vehicle_yaw)

    # Initial-frame point -> predicted vehicle local frame.
    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy

    return (
        (rear_x_m - padding_m) <= local_x <= (front_x_m + padding_m)
        and abs(local_y) <= (half_width_m + padding_m)
    )


def point_inside_current_vehicle(
    point_x: float,
    point_y: float,
    front_x_m: float,
    rear_x_m: float,
    half_width_m: float,
    padding_m: float,
) -> bool:
    return (
        (rear_x_m - padding_m) <= point_x <= (front_x_m + padding_m)
        and abs(point_y) <= (half_width_m + padding_m)
    )


def predict_first_collision(
    points_xy: Sequence[Tuple[float, float]],
    curvature: float,
    horizon_m: float,
    sample_step_m: float,
    front_x_m: float,
    rear_x_m: float,
    half_width_m: float,
    padding_m: float,
    self_filter_padding_m: float = 0.05,
) -> Optional[CollisionPrediction]:
    """Find the first swept-footprint collision with LaserScan points.

    The returned distance is VEHICLE TRAVEL distance until collision,
    not raw lidar range. Side points that never enter the swept footprint
    are ignored.
    """
    if horizon_m <= 0.0 or sample_step_m <= 0.0:
        return None

    filtered = []
    for px, py in points_xy:
        if point_inside_current_vehicle(
            px,
            py,
            front_x_m,
            rear_x_m,
            half_width_m,
            self_filter_padding_m,
        ):
            # Suppress likely self-returns from vehicle body.
            continue
        filtered.append((px, py))

    if not filtered:
        return None

    steps = max(1, int(math.ceil(horizon_m / sample_step_m)))
    for index in range(1, steps + 1):
        s_travel = min(index * sample_step_m, horizon_m)
        vx, vy, vyaw = pose_along_constant_curvature(s_travel, curvature)

        for px, py in filtered:
            if point_inside_vehicle_rectangle(
                px,
                py,
                vx,
                vy,
                vyaw,
                front_x_m,
                rear_x_m,
                half_width_m,
                padding_m,
            ):
                return CollisionPrediction(
                    travel_distance_m=s_travel,
                    obstacle_x_m=px,
                    obstacle_y_m=py,
                )

    return None


def path_metrics(poses: Iterable) -> Tuple[float, float, int]:
    """Return (total_length, reverse_length, direction_changes)."""
    poses = list(poses)
    if len(poses) < 2:
        return 0.0, 0.0, 0

    total = 0.0
    reverse = 0.0
    direction_changes = 0
    previous_direction = 0

    for first_stamped, second_stamped in zip(poses[:-1], poses[1:]):
        first = first_stamped.pose
        second = second_stamped.pose
        dx = second.position.x - first.position.x
        dy = second.position.y - first.position.y
        length = math.hypot(dx, dy)
        if length < 1.0e-9:
            continue

        total += length
        yaw = yaw_from_quaternion(
            first.orientation.x,
            first.orientation.y,
            first.orientation.z,
            first.orientation.w,
        )
        dot = dx * math.cos(yaw) + dy * math.sin(yaw)
        direction = 1 if dot >= 0.0 else -1

        if direction < 0:
            reverse += length

        if previous_direction != 0 and direction != previous_direction:
            direction_changes += 1
        previous_direction = direction

    return total, reverse, direction_changes
