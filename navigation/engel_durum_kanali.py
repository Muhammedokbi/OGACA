"""Temporary Python API adapter for the Rust DUR/SERBEST TCP channel."""

import ctypes
import os

from drive_math import _RUST


_CHAR_POINTER = ctypes.POINTER(ctypes.c_char)
_RUST.ogaca_status_server_start.argtypes = [
    ctypes.c_char_p, ctypes.c_uint16, ctypes.c_double,
    ctypes.POINTER(ctypes.c_int),
]
_RUST.ogaca_status_server_start.restype = ctypes.c_void_p
_RUST.ogaca_status_server_current.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_bool), _CHAR_POINTER,
    ctypes.c_size_t,
]
_RUST.ogaca_status_server_current.restype = ctypes.c_int
_RUST.ogaca_status_server_stop.argtypes = [ctypes.c_void_p]
_RUST.ogaca_status_server_stop.restype = None
_RUST.ogaca_stop_broadcaster_start.argtypes = [
    ctypes.c_char_p, ctypes.c_uint16, ctypes.c_double, ctypes.c_double,
    ctypes.POINTER(ctypes.c_int),
]
_RUST.ogaca_stop_broadcaster_start.restype = ctypes.c_void_p
_RUST.ogaca_stop_broadcaster_set.argtypes = [
    ctypes.c_void_p, ctypes.c_char_p, ctypes.c_bool,
    ctypes.POINTER(ctypes.c_uint32), _CHAR_POINTER, ctypes.c_size_t,
]
_RUST.ogaca_stop_broadcaster_set.restype = ctypes.c_int
_RUST.ogaca_stop_broadcaster_stop.argtypes = [ctypes.c_void_p]
_RUST.ogaca_stop_broadcaster_stop.restype = None


class EngelDurumSunucusu:
    """Rust TCP listener with the existing stale-after-three-seconds rule."""

    def __init__(self, port, host="127.0.0.1"):
        self.port = int(port)
        self.host = host
        self._handle = None

    def basla(self):
        error = ctypes.c_int()
        self._handle = _RUST.ogaca_status_server_start(
            self.host.encode("utf-8"), self.port, 3.0, ctypes.byref(error)
        )
        if not self._handle:
            message = os.strerror(error.value) if error.value > 0 else f"kod {error.value}"
            print(f"[ENGEL-DURUM] Rust dinleyicisi açılamadı: {message}")
        else:
            print(f"[ENGEL-DURUM] Rust dinleyicisi hazır (port {self.port}).")
        return self

    def son_durum(self):
        if not self._handle:
            return {"durum": "SERBEST", "sebep": None}
        stop = ctypes.c_bool()
        reason = ctypes.create_string_buffer(4096)
        status = _RUST.ogaca_status_server_current(
            self._handle, ctypes.byref(stop), reason, len(reason)
        )
        if status != 0:
            return {"durum": "SERBEST", "sebep": None}
        text = reason.value.decode("utf-8")
        return {"durum": "DUR" if stop.value else "SERBEST", "sebep": text or None}

    def kapat(self):
        if self._handle:
            _RUST.ogaca_status_server_stop(self._handle)
            self._handle = None


class EngelDurumBirlestiricisi:
    """Rust stop-reason aggregation and heartbeat with a temporary Python API."""

    def __init__(self, ip, port, yeniden_aralik=2.0, kalp_atisi_s=1.0):
        self.ip = ip
        self.port = int(port)
        self.yeniden_aralik = float(yeniden_aralik)
        self.kalp_atisi_s = float(kalp_atisi_s)
        self._handle = None

    def basla(self):
        error = ctypes.c_int()
        self._handle = _RUST.ogaca_stop_broadcaster_start(
            self.ip.encode("utf-8"),
            self.port,
            self.yeniden_aralik,
            self.kalp_atisi_s,
            ctypes.byref(error),
        )
        if not self._handle:
            raise RuntimeError(
                f"Rust DUR/SERBEST birleştiricisi başlatılamadı (kod {error.value})."
            )
        return self

    def _set(self, reason, active):
        if not self._handle:
            raise RuntimeError("Rust DUR/SERBEST birleştiricisi başlatılmadı.")
        transition = ctypes.c_uint32()
        joined = ctypes.create_string_buffer(4096)
        status = _RUST.ogaca_stop_broadcaster_set(
            self._handle,
            str(reason).encode("utf-8"),
            bool(active),
            ctypes.byref(transition),
            joined,
            len(joined),
        )
        if status != 0:
            raise RuntimeError(f"Rust durma nedeni güncellenemedi ({status}).")
        return transition.value, joined.value.decode("utf-8")

    def dur(self, reason):
        return self._set(reason, True)

    def serbest(self, reason):
        return self._set(reason, False)

    def kapat(self):
        if self._handle:
            _RUST.ogaca_stop_broadcaster_stop(self._handle)
            self._handle = None
