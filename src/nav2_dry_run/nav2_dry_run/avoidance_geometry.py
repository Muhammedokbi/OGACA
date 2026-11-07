"""Compatibility API backed by the Rust navigation geometry implementation."""

import ctypes
from dataclasses import dataclass
from enum import IntEnum
from typing import Iterable, Optional, Sequence, Tuple

from .rust_library import DOUBLE_POINTER, RUST_CORE as _RUST

_RUST.ogaca_normalize_angle.argtypes = [ctypes.c_double]
_RUST.ogaca_normalize_angle.restype = ctypes.c_double
_RUST.ogaca_yaw_from_quaternion.argtypes = [ctypes.c_double] * 4
_RUST.ogaca_yaw_from_quaternion.restype = ctypes.c_double
_RUST.ogaca_quaternion_from_yaw.argtypes = [ctypes.c_double, DOUBLE_POINTER]
_RUST.ogaca_quaternion_from_yaw.restype = ctypes.c_int
_RUST.ogaca_relative_to_global.argtypes = [ctypes.c_double] * 6 + [DOUBLE_POINTER]
_RUST.ogaca_relative_to_global.restype = ctypes.c_int
_RUST.ogaca_ackermann_curvature.argtypes = [ctypes.c_double] * 4 + [DOUBLE_POINTER]
_RUST.ogaca_ackermann_curvature.restype = ctypes.c_int
_RUST.ogaca_pose_along_curvature.argtypes = [ctypes.c_double] * 2 + [DOUBLE_POINTER]
_RUST.ogaca_pose_along_curvature.restype = ctypes.c_int
_RUST.ogaca_point_inside_vehicle_rectangle.argtypes = [ctypes.c_double] * 9
_RUST.ogaca_point_inside_vehicle_rectangle.restype = ctypes.c_bool
_RUST.ogaca_point_inside_current_vehicle.argtypes = [ctypes.c_double] * 6
_RUST.ogaca_point_inside_current_vehicle.restype = ctypes.c_bool
_RUST.ogaca_predict_first_collision.argtypes = [
    DOUBLE_POINTER, ctypes.c_size_t, *([ctypes.c_double] * 8), DOUBLE_POINTER
]
_RUST.ogaca_predict_first_collision.restype = ctypes.c_int
_RUST.ogaca_path_metrics.argtypes = [DOUBLE_POINTER, ctypes.c_size_t, DOUBLE_POINTER]
_RUST.ogaca_path_metrics.restype = ctypes.c_int
_RUST.ogaca_path_min_forward_excursion.argtypes = [DOUBLE_POINTER, ctypes.c_size_t, DOUBLE_POINTER]
_RUST.ogaca_path_min_forward_excursion.restype = ctypes.c_int
_RUST.ogaca_classify_escape_side.argtypes = [DOUBLE_POINTER, ctypes.c_size_t, ctypes.c_double, ctypes.POINTER(ctypes.c_int)]
_RUST.ogaca_classify_escape_side.restype = ctypes.c_int
_RUST.ogaca_escape_steering_deg.argtypes = [DOUBLE_POINTER, ctypes.c_size_t, *([ctypes.c_double] * 6), DOUBLE_POINTER]
_RUST.ogaca_escape_steering_deg.restype = ctypes.c_int
_RUST.ogaca_evaluate_escape_candidate.argtypes = [
    DOUBLE_POINTER, ctypes.c_size_t, *([ctypes.c_double] * 5), ctypes.c_size_t,
    ctypes.c_double, ctypes.c_double, DOUBLE_POINTER,
]
_RUST.ogaca_evaluate_escape_candidate.restype = ctypes.c_int
_RUST.ogaca_avoidance_controller_create.argtypes = [ctypes.c_double] * 5
_RUST.ogaca_avoidance_controller_create.restype = ctypes.c_void_p
_RUST.ogaca_avoidance_controller_free.argtypes = [ctypes.c_void_p]
_RUST.ogaca_avoidance_controller_set_state.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_double, ctypes.c_double]
_RUST.ogaca_avoidance_controller_set_state.restype = ctypes.c_int
_RUST.ogaca_avoidance_controller_tick.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.c_bool, ctypes.c_bool,
    ctypes.c_bool, ctypes.c_bool, ctypes.c_bool, ctypes.c_double,
    ctypes.POINTER(ctypes.c_uint32),
]
_RUST.ogaca_avoidance_controller_tick.restype = ctypes.c_int
_RUST.ogaca_avoidance_passed_obstacle.argtypes = [
    DOUBLE_POINTER, DOUBLE_POINTER, *([ctypes.c_double] * 4), ctypes.c_bool,
    ctypes.POINTER(ctypes.c_bool), DOUBLE_POINTER,
]
_RUST.ogaca_avoidance_passed_obstacle.restype = ctypes.c_int


@dataclass(frozen=True)
class CollisionPrediction:
    travel_distance_m: float
    obstacle_x_m: float
    obstacle_y_m: float


class AvoidanceAction(IntEnum):
    NONE = 0
    COOLDOWN_ELAPSED = 1
    HOLD_BLOCKED = 2
    RETRY_BLOCKED = 3
    TRIGGER = 4
    HOLD_STOPPING = 5
    START_PLANNING = 6
    PLAN_CANDIDATE = 7
    NAVIGATION_TIMEOUT = 8
    NAVIGATE_TICK = 9


class RustAvoidanceController:
    _STATE_IDS = {"NORMAL": 0, "STOPPING": 1, "PLANNING": 2,
                  "NAVIGATING": 3, "BLOCKED": 4, "COOLDOWN": 5}

    def __init__(self, now: float, trigger_confirm_s: float,
                 stop_before_nav_s: float, blocked_retry_s: float,
                 navigate_timeout_s: float):
        self._handle = _RUST.ogaca_avoidance_controller_create(
            now, trigger_confirm_s, stop_before_nav_s, blocked_retry_s,
            navigate_timeout_s,
        )
        if not self._handle:
            raise RuntimeError("Rust avoidance controller allocation failed")

    def set_state(self, state: str, now: float, cooldown_until: float = 0.0) -> None:
        state_id = self._STATE_IDS[state]
        if _RUST.ogaca_avoidance_controller_set_state(
            self._handle, state_id, now, cooldown_until
        ) != 0:
            raise RuntimeError("Rust avoidance controller state update failed")

    def tick(self, now: float, sensors_fresh: bool, nav2_ready: bool,
             collision: bool, compute_in_flight: bool,
             navigate_started_at: Optional[float]) -> AvoidanceAction:
        action = ctypes.c_uint32()
        started = navigate_started_at is not None
        status = _RUST.ogaca_avoidance_controller_tick(
            self._handle, now, sensors_fresh, nav2_ready, collision,
            compute_in_flight, started, navigate_started_at or 0.0,
            ctypes.byref(action),
        )
        if status != 0:
            raise RuntimeError("Rust avoidance controller tick failed")
        return AvoidanceAction(action.value)

    def close(self) -> None:
        if self._handle:
            _RUST.ogaca_avoidance_controller_free(self._handle)
            self._handle = None

    def __del__(self):
        self.close()


def avoidance_passed_obstacle(trigger_pose: Tuple[float, float, float],
                              current_pose: Tuple[float, float, float],
                              obstacle_forward_m: float, minimum_progress_m: float,
                              pass_margin_m: float, heading_tolerance_rad: float,
                              corridor_clear: bool) -> Tuple[bool, float]:
    trigger = (ctypes.c_double * 3)(*trigger_pose)
    current = (ctypes.c_double * 3)(*current_pose)
    passed = ctypes.c_bool()
    progress = ctypes.c_double()
    status = _RUST.ogaca_avoidance_passed_obstacle(
        trigger, current, obstacle_forward_m, minimum_progress_m,
        pass_margin_m, heading_tolerance_rad, corridor_clear,
        ctypes.byref(passed), ctypes.byref(progress),
    )
    if status != 0:
        raise ValueError(f"Rust avoidance completion check failed ({status})")
    return passed.value, progress.value


def _triple(call):
    result = (ctypes.c_double * 3)()
    status = call(result)
    if status != 0:
        raise ValueError(f"Rust geometry operation failed ({status})")
    return tuple(result)


def normalize_angle(angle: float) -> float:
    return _RUST.ogaca_normalize_angle(angle)


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return _RUST.ogaca_yaw_from_quaternion(x, y, z, w)


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    result = (ctypes.c_double * 4)()
    status = _RUST.ogaca_quaternion_from_yaw(yaw, result)
    if status != 0:
        raise ValueError(f"Rust quaternion conversion failed ({status})")
    return tuple(result)


def relative_to_global(x0: float, y0: float, yaw0: float, dx: float, dy: float, dtheta: float) -> Tuple[float, float, float]:
    return _triple(lambda output: _RUST.ogaca_relative_to_global(x0, y0, yaw0, dx, dy, dtheta, output))


def equivalent_ackermann_curvature(left_wheel_angle: float, right_wheel_angle: float, wheelbase_m: float, steering_sign: float = 1.0) -> float:
    result = ctypes.c_double()
    status = _RUST.ogaca_ackermann_curvature(left_wheel_angle, right_wheel_angle, wheelbase_m, steering_sign, ctypes.byref(result))
    if status != 0:
        raise ValueError("wheelbase_m must be finite and > 0")
    return result.value


def pose_along_constant_curvature(travel_distance_m: float, curvature: float) -> Tuple[float, float, float]:
    return _triple(lambda output: _RUST.ogaca_pose_along_curvature(travel_distance_m, curvature, output))


def point_inside_vehicle_rectangle(point_x: float, point_y: float, vehicle_x: float, vehicle_y: float, vehicle_yaw: float, front_x_m: float, rear_x_m: float, half_width_m: float, padding_m: float) -> bool:
    return _RUST.ogaca_point_inside_vehicle_rectangle(point_x, point_y, vehicle_x, vehicle_y, vehicle_yaw, front_x_m, rear_x_m, half_width_m, padding_m)


def point_inside_current_vehicle(point_x: float, point_y: float, front_x_m: float, rear_x_m: float, half_width_m: float, padding_m: float) -> bool:
    return _RUST.ogaca_point_inside_current_vehicle(point_x, point_y, front_x_m, rear_x_m, half_width_m, padding_m)


def predict_first_collision(points_xy: Sequence[Tuple[float, float]], curvature: float, horizon_m: float, sample_step_m: float, front_x_m: float, rear_x_m: float, half_width_m: float, padding_m: float, self_filter_padding_m: float = 0.05) -> Optional[CollisionPrediction]:
    packed = [coordinate for point in points_xy for coordinate in point]
    coordinates = (ctypes.c_double * len(packed))(*packed)
    result = (ctypes.c_double * 3)()
    status = _RUST.ogaca_predict_first_collision(
        coordinates, len(points_xy), curvature, horizon_m, sample_step_m,
        front_x_m, rear_x_m, half_width_m, padding_m,
        self_filter_padding_m, result,
    )
    if status == 1:
        return None
    if status != 0:
        raise ValueError(f"Rust collision prediction failed ({status})")
    return CollisionPrediction(*result)


def path_metrics(poses: Iterable) -> Tuple[float, float, int]:
    packed = []
    for stamped in poses:
        pose = stamped.pose
        position = pose.position
        orientation = pose.orientation
        packed.extend((position.x, position.y, orientation.x, orientation.y, orientation.z, orientation.w))
    coordinates = (ctypes.c_double * len(packed))(*packed)
    result = (ctypes.c_double * 3)()
    status = _RUST.ogaca_path_metrics(coordinates, len(packed) // 6, result)
    if status != 0:
        raise ValueError(f"Rust path metrics failed ({status})")
    return result[0], result[1], int(result[2])


def _pack_poses(poses: Iterable):
    packed = []
    for stamped in poses:
        pose = stamped.pose
        p, q = pose.position, pose.orientation
        packed.extend((p.x, p.y, q.x, q.y, q.z, q.w))
    return (ctypes.c_double * len(packed))(*packed), len(packed) // 6


def path_min_forward_excursion(poses: Iterable) -> float:
    coordinates, count = _pack_poses(poses)
    if count == 0:
        return 0.0
    result = ctypes.c_double()
    status = _RUST.ogaca_path_min_forward_excursion(coordinates, count, ctypes.byref(result))
    if status != 0:
        raise ValueError(f"Rust path excursion failed ({status})")
    return result.value


def classify_escape_side(poses: Iterable, deadband_m: float) -> str:
    coordinates, count = _pack_poses(poses)
    if count == 0:
        return "STRAIGHT"
    result = ctypes.c_int()
    status = _RUST.ogaca_classify_escape_side(coordinates, count, deadband_m, ctypes.byref(result))
    if status != 0:
        raise ValueError(f"Rust escape side classification failed ({status})")
    return {1: "LEFT", -1: "RIGHT", 0: "STRAIGHT"}[result.value]


def escape_steering_deg(points: Sequence[Tuple[float, float]], x: float, y: float,
                        yaw: float, lookahead_m: float, wheelbase_m: float,
                        max_angle_deg: float) -> Optional[float]:
    if not points:
        return None
    packed = [coordinate for point in points for coordinate in point]
    coordinates = (ctypes.c_double * len(packed))(*packed)
    result = ctypes.c_double()
    status = _RUST.ogaca_escape_steering_deg(
        coordinates, len(points), x, y, yaw, lookahead_m, wheelbase_m,
        max_angle_deg, ctypes.byref(result))
    if status != 0:
        raise ValueError(f"Rust escape steering failed ({status})")
    return result.value


def evaluate_escape_candidate(poses: Iterable, direct_distance_m: float,
                              max_reverse_m: float, max_backward_m: float,
                              max_path_length_m: float, max_path_ratio: float,
                              max_direction_changes: int, reverse_penalty: float,
                              direction_change_penalty: float):
    coordinates, count = _pack_poses(poses)
    if count < 2:
        raise ValueError("candidate path requires at least two poses")
    result = (ctypes.c_double * 6)()
    status = _RUST.ogaca_evaluate_escape_candidate(
        coordinates, count, direct_distance_m, max_reverse_m, max_backward_m,
        max_path_length_m, max_path_ratio, max_direction_changes,
        reverse_penalty, direction_change_penalty, result,
    )
    if status != 0:
        raise ValueError(f"Rust candidate evaluation failed ({status})")
    return int(result[0]), result[1], result[2], int(result[3]), result[4], result[5]
