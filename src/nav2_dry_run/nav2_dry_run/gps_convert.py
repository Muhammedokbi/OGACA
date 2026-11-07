"""Compatibility binding for the Rust WGS84/ENU conversion library.

Keep this module until the ROS 2 package's Python nodes have been migrated.
Coordinate conversion itself lives in ``rust/crates/ogaca_ui_core``.
"""

import ctypes

from .rust_library import DOUBLE_POINTER, RUST_CORE as _RUST

_RUST.ogaca_lla_to_ecef.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_double, DOUBLE_POINTER]
_RUST.ogaca_lla_to_ecef.restype = ctypes.c_int
_RUST.ogaca_ecef_to_lla.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_double, DOUBLE_POINTER]
_RUST.ogaca_ecef_to_lla.restype = ctypes.c_int
_RUST.ogaca_enu_offset_to_lla.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_double, DOUBLE_POINTER, DOUBLE_POINTER]
_RUST.ogaca_enu_offset_to_lla.restype = ctypes.c_int


def _result(call):
    output = (ctypes.c_double * 3)()
    status = call(output)
    if status != 0:
        raise ValueError(f"Rust coordinate conversion failed ({status})")
    return tuple(output)


def lla_to_ecef(lat_deg, lon_deg, alt):
    return _result(
        lambda output: _RUST.ogaca_lla_to_ecef(lat_deg, lon_deg, alt, output)
    )


def ecef_to_lla(x, y, z):
    return _result(lambda output: _RUST.ogaca_ecef_to_lla(x, y, z, output))


def enu_offset_to_lla(east, north, up, origin_lla):
    origin = (ctypes.c_double * 3)(*origin_lla)
    return _result(
        lambda output: _RUST.ogaca_enu_offset_to_lla(
            east, north, up, ctypes.cast(origin, DOUBLE_POINTER), output
        )
    )
