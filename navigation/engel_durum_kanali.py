"""Engel/tabela DUR-SERBEST kanalının İSTEMCİ tarafı (traffic_sign_detection/zed_tabela.py kullanır).

Durma nedenlerini birleştirip sürüş düğümüne (C++ gps_surus, 127.0.0.1:5008) kalp atışıyla
yollar. Mantık Rust çekirdeğindedir (ogaca_stop_broadcaster_*); dinleyen sunucu tarafı
gps_surus içindedir.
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
    raise RuntimeError("Rust core library not found; build ogaca_ui_core or set OGACA_RUST_CORE_LIBRARY")


_RUST = _load_rust_core()
_CHAR_POINTER = ctypes.POINTER(ctypes.c_char)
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
