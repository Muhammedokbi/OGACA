#!/usr/bin/env python3
"""Compatibility adapter for the Rust phone TCP server."""

import ctypes
import os

from pathlib import Path

PORT = 5050


def _rust_core():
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
        "Rust core library not found; build ogaca_ui_core or set "
        "OGACA_RUST_CORE_LIBRARY"
    )


_RUST = _rust_core()
_MESSAGE_CALLBACK = ctypes.CFUNCTYPE(
    None, ctypes.c_void_p, ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t
)
_CONNECTION_CALLBACK = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_bool)
_RUST.ogaca_tcp_server_start.argtypes = [
    ctypes.c_uint16, _MESSAGE_CALLBACK, _CONNECTION_CALLBACK,
    ctypes.c_void_p, ctypes.POINTER(ctypes.c_int),
]
_RUST.ogaca_tcp_server_start.restype = ctypes.c_void_p
_RUST.ogaca_tcp_server_stop.argtypes = [ctypes.c_void_p]
_RUST.ogaca_tcp_server_stop.restype = None
_RUST.ogaca_local_ip_addresses.argtypes = [
    ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t
]
_RUST.ogaca_local_ip_addresses.restype = ctypes.c_size_t


def yerel_ipler():
    buffer = (ctypes.c_uint8 * 1024)()
    required = _RUST.ogaca_local_ip_addresses(buffer, len(buffer))
    contents = bytes(buffer[:min(required, len(buffer))])
    return sorted(set(value.decode("ascii", errors="ignore")
                      for value in contents.split(b"\0") if value))


class TcpSunucusu:
    def __init__(self, mesaj_geldi, baglanti_degisti, port=PORT):
        self.mesaj_geldi = mesaj_geldi
        self.baglanti_degisti = baglanti_degisti
        self.port = int(port)
        self.son_hata = None
        self._handle = None
        self._message_callback = _MESSAGE_CALLBACK(self._on_message)
        self._connection_callback = _CONNECTION_CALLBACK(self._on_connection)

    def baslat(self):
        error = ctypes.c_int()
        self._handle = _RUST.ogaca_tcp_server_start(
            self.port, self._message_callback, self._connection_callback,
            None, ctypes.byref(error),
        )
        if not self._handle:
            self.son_hata = os.strerror(error.value) if error.value > 0 else "TCP sunucusu başlatılamadı"
        return self

    def _on_message(self, _user, data, length):
        command = ctypes.string_at(data, length).decode("utf-8", errors="ignore").strip()
        if command:
            self.mesaj_geldi(command)

    def _on_connection(self, _user, connected):
        self.baglanti_degisti(bool(connected))

    def kapat(self):
        if self._handle:
            _RUST.ogaca_tcp_server_stop(self._handle)
            self._handle = None

    def __del__(self):
        self.kapat()
