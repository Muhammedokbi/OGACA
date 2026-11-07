"""Temporary Python API adapter for the Rust TCP traffic-sign listener."""

import ctypes
import os

from drive_math import _RUST


_CHAR_POINTER = ctypes.POINTER(ctypes.c_char)
_RUST.ogaca_table_listener_start.argtypes = [
    ctypes.c_char_p, ctypes.c_uint16, ctypes.c_char_p, ctypes.c_double,
    ctypes.POINTER(ctypes.c_int),
]
_RUST.ogaca_table_listener_start.restype = ctypes.c_void_p
_RUST.ogaca_table_listener_take.argtypes = [
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_bool), _CHAR_POINTER,
    ctypes.c_size_t, ctypes.POINTER(ctypes.c_double),
]
_RUST.ogaca_table_listener_take.restype = ctypes.c_int
_RUST.ogaca_table_listener_stop.argtypes = [ctypes.c_void_p]
_RUST.ogaca_table_listener_stop.restype = None


class TabelaDinleyici:
    """Preserves the observer API while Rust handles TCP, JSON and event state."""

    def __init__(self, port, dinlenecek_tabelalar=None, host="0.0.0.0", sessizlik_esigi_s=3.0):
        self.port = int(port)
        self.host = host
        self.dinlenecek = set(dinlenecek_tabelalar) if dinlenecek_tabelalar else None
        self.sessizlik_esigi_s = float(sessizlik_esigi_s)
        self._handle = None

    def basla(self):
        error = ctypes.c_int()
        allowed = None
        if self.dinlenecek is not None:
            allowed = "\n".join(sorted(self.dinlenecek)).encode("utf-8")
        self._handle = _RUST.ogaca_table_listener_start(
            self.host.encode("utf-8"), self.port, allowed,
            self.sessizlik_esigi_s, ctypes.byref(error),
        )
        if not self._handle:
            message = os.strerror(error.value) if error.value > 0 else f"kod {error.value}"
            print(f"[TABELA] Rust dinleyicisi port {self.port} üzerinde açılamadı ({message}).")
        else:
            print(f"[TABELA] Rust dinleyicisi hazır (port {self.port}).")
        return self

    def tuket(self):
        if not self._handle:
            return None
        has_event = ctypes.c_bool()
        name = ctypes.create_string_buffer(4096)
        timestamp = ctypes.c_double()
        status = _RUST.ogaca_table_listener_take(
            self._handle, ctypes.byref(has_event), name, len(name),
            ctypes.byref(timestamp),
        )
        if status != 0 or not has_event.value:
            return None
        event_name = name.value.decode("utf-8")
        print(f"[TABELA] alindi: {event_name}")
        return event_name, timestamp.value

    def kapat(self):
        if self._handle:
            _RUST.ogaca_table_listener_stop(self._handle)
            self._handle = None
