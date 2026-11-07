"""Temporary Python binding for the native C++ ZED camera adapter."""
import ctypes
import os
from pathlib import Path

import numpy as np


def _load_library():
    configured = os.environ.get("OGACA_ZED_CAMERA_LIBRARY")
    candidates = [Path(configured)] if configured else []
    root = Path(__file__).resolve().parents[1]
    candidates.extend((
        root / "install/nav2_dry_run_cpp/lib/nav2_dry_run_cpp/libogaca_zed_camera.so",
        root / "build/nav2_dry_run_cpp/libogaca_zed_camera.so",
        root / "src/nav2_dry_run_cpp/libogaca_zed_camera.so",
    ))
    for candidate in candidates:
        if candidate.is_file():
            lib = ctypes.CDLL(str(candidate))
            lib.ogaca_zed_camera_create.restype = ctypes.c_void_p
            lib.ogaca_zed_camera_open.argtypes = [ctypes.c_void_p, ctypes.c_uint32,
                                                   ctypes.c_int, ctypes.c_int, ctypes.c_int]
            lib.ogaca_zed_camera_open.restype = ctypes.c_int
            lib.ogaca_zed_camera_grab.argtypes = [ctypes.c_void_p, ctypes.c_int]
            lib.ogaca_zed_camera_grab.restype = ctypes.c_int
            for name in ("width", "height"):
                fn = getattr(lib, "ogaca_zed_camera_" + name)
                fn.argtypes = [ctypes.c_void_p]
                fn.restype = ctypes.c_uint32
            for name, ctype in (("depth", ctypes.c_float), ("bgr", ctypes.c_uint8)):
                fn = getattr(lib, "ogaca_zed_camera_" + name)
                fn.argtypes = [ctypes.c_void_p]
                fn.restype = ctypes.POINTER(ctype)
            lib.ogaca_zed_camera_close.argtypes = [ctypes.c_void_p]
            lib.ogaca_zed_camera_destroy.argtypes = [ctypes.c_void_p]
            return lib
    raise RuntimeError("C++ ZED camera library not found; build nav2_dry_run_cpp")


_LIB = _load_library()


class NativeZedCamera:
    def __init__(self, serial_number, resolution, fps, depth):
        self.serial_number = serial_number
        self.resolution = resolution  # 0: VGA, 1: HD720
        self.fps = fps
        self.depth_enabled = depth
        self.handle = None

    def open(self):
        if self.handle:
            return 0
        self.handle = _LIB.ogaca_zed_camera_create()
        status = _LIB.ogaca_zed_camera_open(
            self.handle, self.serial_number, self.resolution, self.fps,
            int(self.depth_enabled))
        if status:
            self.close()
        return status

    def grab(self, with_image=False):
        if not self.handle:
            return None, None
        status = _LIB.ogaca_zed_camera_grab(self.handle, int(with_image))
        if status:
            return None, None
        width = _LIB.ogaca_zed_camera_width(self.handle)
        height = _LIB.ogaca_zed_camera_height(self.handle)
        depth = None
        image = None
        if self.depth_enabled:
            ptr = _LIB.ogaca_zed_camera_depth(self.handle)
            depth = np.ctypeslib.as_array(ptr, shape=(height * width,)).reshape(height, width)
        if with_image:
            ptr = _LIB.ogaca_zed_camera_bgr(self.handle)
            image = np.ctypeslib.as_array(ptr, shape=(height * width * 3,))
            image = image.reshape(height, width, 3).copy()
        return depth, image

    def close(self):
        if self.handle:
            _LIB.ogaca_zed_camera_close(self.handle)
            _LIB.ogaca_zed_camera_destroy(self.handle)
            self.handle = None
