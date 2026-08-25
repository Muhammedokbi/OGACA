"""Tek CLRNet kopyasındaki komutları geriye uyumlu yollardan çalıştırır."""

import os
import runpy
import sys
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parent.parent
CLRNET_DIR = PROJECT_DIR / "clrnet"


def run_clrnet_script(script_name: str) -> None:
    script_path = (CLRNET_DIR / script_name).resolve()
    if script_path.parent != CLRNET_DIR.resolve() or not script_path.is_file():
        raise FileNotFoundError(f"CLRNet giriş dosyası bulunamadı: {script_path}")
    old_cwd = Path.cwd()
    sys.path.insert(0, str(CLRNET_DIR))
    try:
        os.chdir(CLRNET_DIR)
        try:
            runpy.run_path(str(script_path), run_name="__main__")
        except ImportError as exc:
            if "nms_impl" not in str(exc):
                raise
            raise RuntimeError(
                "CLRNet NMS uzantısı bu Python sürümü için derlenmemiş. "
                "Önce 'cd clrnet && python setup.py build_ext --inplace' komutunu çalıştırın."
            ) from exc
    finally:
        os.chdir(old_cwd)
        if sys.path and sys.path[0] == str(CLRNET_DIR):
            sys.path.pop(0)
