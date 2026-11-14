"""Compatibility binding for the Rust GPS Kalman filter.

The former NumPy-based filter has moved to ``rust/crates/ogaca_ui_core``.
This module preserves the API used by ``navigation/main.py`` during the ROS node
migration.
"""

import ctypes
import os
from pathlib import Path


def _load_rust_core():
    configured = os.environ.get("OGACA_RUST_CORE_LIBRARY")
    candidates = [Path(configured)] if configured else []
    candidates.extend(
        parent / "rust" / "target" / "release" / "libogaca_ui_core.so"
        for parent in Path(__file__).resolve().parents
    )
    for candidate in candidates:
        if candidate.is_file():
            return ctypes.CDLL(str(candidate))
    raise RuntimeError(
        "Rust core library not found; run "
        "cargo build --release --manifest-path rust/Cargo.toml -p ogaca_ui_core "
        "or set OGACA_RUST_CORE_LIBRARY"
    )


_RUST = _load_rust_core()
_DOUBLE_POINTER = ctypes.POINTER(ctypes.c_double)
_RUST.ogaca_gps_filter_create.argtypes = [ctypes.c_double] * 6 + [ctypes.c_size_t]
_RUST.ogaca_gps_filter_create.restype = ctypes.c_void_p
_RUST.ogaca_gps_filter_free.argtypes = [ctypes.c_void_p]
_RUST.ogaca_gps_filter_free.restype = None
_RUST.ogaca_gps_filter_state.argtypes = [ctypes.c_void_p, _DOUBLE_POINTER]
_RUST.ogaca_gps_filter_state.restype = ctypes.c_int
_RUST.ogaca_gps_filter_predict_to.argtypes = [ctypes.c_void_p, ctypes.c_double]
_RUST.ogaca_gps_filter_predict_to.restype = ctypes.c_int
_RUST.ogaca_gps_filter_update.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double,
    ctypes.c_double, _DOUBLE_POINTER, ctypes.POINTER(ctypes.c_int),
]
_RUST.ogaca_gps_filter_update.restype = ctypes.c_int
_RUST.ogaca_smooth_heading.argtypes = [ctypes.c_double] * 3
_RUST.ogaca_smooth_heading.restype = ctypes.c_double


class FilterResult:
    __slots__ = (
        "accepted", "lat", "lon", "speed", "course", "jump_m", "reason",
        "reinitialized",
    )

    def __init__(self, accepted, lat, lon, speed, course, jump_m, reason, reinitialized):
        self.accepted = accepted
        self.lat = lat
        self.lon = lon
        self.speed = speed
        self.course = course
        self.jump_m = jump_m
        self.reason = reason
        self.reinitialized = reinitialized


class GpsKalman:
    def __init__(self, accel_noise=1.5, pos_noise=0.35, max_jump_m=2.5,
                 gate_chi2=13.8, max_speed=8.0, reinit_after_s=3.0,
                 reinit_after_rejects=15):
        self.max_jump_m = float(max_jump_m)
        self._handle = _RUST.ogaca_gps_filter_create(
            float(accel_noise), float(pos_noise), self.max_jump_m,
            float(gate_chi2), float(max_speed), float(reinit_after_s),
            int(reinit_after_rejects),
        )
        if not self._handle:
            raise RuntimeError("Rust GPS filter could not be created")

    def __del__(self):
        handle = getattr(self, "_handle", None)
        if handle:
            _RUST.ogaca_gps_filter_free(handle)
            self._handle = None

    def _state(self):
        result = (ctypes.c_double * 7)()
        status = _RUST.ogaca_gps_filter_state(self._handle, result)
        if status != 0:
            raise RuntimeError(f"Rust GPS filter state failed ({status})")
        return result

    @property
    def is_ready(self):
        return bool(self._state()[0])

    @property
    def speed(self):
        return self._state()[3]

    @property
    def course(self):
        course = self._state()[4]
        return None if course != course else course

    @property
    def position(self):
        state = self._state()
        return (state[1], state[2]) if state[0] else None

    @property
    def pos_sigma(self):
        return self._state()[5]

    @property
    def accepted_count(self):
        return int(self._state()[6])

    def predict_to(self, timestamp):
        status = _RUST.ogaca_gps_filter_predict_to(self._handle, float(timestamp))
        if status != 0:
            raise RuntimeError(f"Rust GPS filter prediction failed ({status})")

    def update(self, lat, lon, timestamp, sigma=None):
        result = (ctypes.c_double * 8)()
        reason_code = ctypes.c_int()
        measurement_sigma = 0.0 if sigma is None else float(sigma)
        status = _RUST.ogaca_gps_filter_update(
            self._handle, float(lat), float(lon), float(timestamp),
            measurement_sigma, result, ctypes.byref(reason_code),
        )
        if status != 0:
            raise RuntimeError(f"Rust GPS filter update failed ({status})")
        reason = None
        if reason_code.value == 1:
            reason = f"sicrama {result[5]:.2f}m > {self.max_jump_m:.2f}m"
        elif reason_code.value == 2:
            reason = f"istatistiksel kapi d2={result[6]:.1f} (sapma {result[5]:.2f}m)"
        elif reason_code.value == 3:
            reason = "filtre sifirlandi"
        course = result[4]
        return FilterResult(
            bool(result[0]), result[1], result[2], result[3],
            None if course != course else course, result[5], reason,
            bool(result[7]),
        )


def smooth_heading(previous, new, alpha):
    previous_value = float("nan") if previous is None else float(previous)
    new_value = float("nan") if new is None else float(new)
    result = _RUST.ogaca_smooth_heading(previous_value, new_value, float(alpha))
    return None if result != result else result
