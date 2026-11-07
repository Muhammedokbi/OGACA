"""Loader for the shared Rust core used by temporary Python ROS bindings."""

import ctypes
import os
from pathlib import Path


def load_rust_core():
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


RUST_CORE = load_rust_core()
DOUBLE_POINTER = ctypes.POINTER(ctypes.c_double)
