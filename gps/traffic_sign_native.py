"""Python-to-Rust FFI for traffic and lane-mask decisions."""
import ctypes
import os
from pathlib import Path

import numpy as np


def _load_core():
    configured = os.environ.get("OGACA_TRAFFIC_SIGN_LIBRARY")
    candidates = [Path(configured)] if configured else []
    root = Path(__file__).resolve().parents[1]
    candidates.append(root / "rust/target/release/libtraffic_sign_core.so")
    for path in candidates:
        if path.is_file():
            library = ctypes.CDLL(str(path))
            library.ogaca_obstacle_detected_in_depth_roi.argtypes = [
                ctypes.POINTER(ctypes.c_float), ctypes.c_size_t, ctypes.c_size_t,
                ctypes.POINTER(ctypes.c_uint8),
            ]
            library.ogaca_obstacle_detected_in_depth_roi.restype = ctypes.c_int
            library.ogaca_lane_offset_from_mask.argtypes = [
                ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t, ctypes.c_size_t,
                ctypes.c_double, ctypes.c_double, ctypes.c_size_t, ctypes.c_double,
                ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
            ]
            library.ogaca_lane_offset_from_mask.restype = ctypes.c_int
            return library
    raise RuntimeError(
        "Rust traffic-sign core not found; build it with "
        "cargo build --release --manifest-path rust/Cargo.toml -p traffic_sign_core "
        "or set OGACA_TRAFFIC_SIGN_LIBRARY"
    )


_CORE = _load_core()


def obstacle_detected(depth_m):
    depth = np.ascontiguousarray(depth_m, dtype=np.float32)
    if depth.ndim != 2:
        raise ValueError("ZED depth input must be a 2D array")
    height, width = depth.shape
    detected = ctypes.c_uint8()
    status = _CORE.ogaca_obstacle_detected_in_depth_roi(
        depth.ctypes.data_as(ctypes.POINTER(ctypes.c_float)), width, height,
        ctypes.byref(detected),
    )
    if status:
        raise ValueError(f"Rust ZED obstacle filter failed ({status})")
    return bool(detected.value)


def lane_offset(mask, band_start_ratio, band_end_ratio,
                minimum_line_pixels, camera_center_bias_px):
    pixels = np.ascontiguousarray(mask, dtype=np.uint8)
    if pixels.ndim != 2:
        raise ValueError("Lane-line mask must be a 2D array")
    height, width = pixels.shape
    offset = ctypes.c_double()
    confidence = ctypes.c_double()
    status = _CORE.ogaca_lane_offset_from_mask(
        pixels.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)), width, height,
        float(band_start_ratio), float(band_end_ratio), int(minimum_line_pixels),
        float(camera_center_bias_px), ctypes.byref(offset), ctypes.byref(confidence),
    )
    if status:
        raise ValueError(f"Rust lane offset calculation failed ({status})")
    return offset.value, confidence.value
