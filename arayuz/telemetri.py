"""Arka planda ROS koprusunu calistirip canli telemetriyi okur.

ros_kopru.py ayri bir surecte (source edilmis ortamda) doner ve satir satir
JSON basar. Buradaki dinleyici onu okuyup son durumu tutar; arayuz 200 ms'de
bir `durum` ozelligini okur.
"""

import json
import os
import signal
import subprocess
import threading
import time

from adimlar import ORTAM
from surec import temiz_ortam

BURASI = os.path.dirname(os.path.abspath(__file__))
KOPRU = os.path.join(BURASI, "ros_kopru.py")
YENIDEN_BASLAT = 5.0        # kopru olurse kac saniye sonra tekrar denensin


class Telemetri:
    def __init__(self):
        self._durum = {}
        self._t = 0.0
        self._lock = threading.Lock()
        self._calisiyor = False
        self._p = None
        self.hata = None
        self.yeniden_sayisi = 0

    def baslat(self):
        if self._calisiyor:
            return self
        self._calisiyor = True
        threading.Thread(target=self._gozetle, daemon=True).start()
        return self

    def kapat(self):
        self._calisiyor = False
        self._surec_oldur()

    # ---------------------------------------------------------------- ic
    def _surec_oldur(self):
        p = self._p
        if p is None or p.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGINT)
        except Exception:
            try:
                p.terminate()
            except Exception:
                pass
        try:
            p.wait(timeout=2)
        except Exception:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:
                pass

    def _gozetle(self):
        """Kopru surecini ayakta tutar; olurse yeniden baslatir."""
        while self._calisiyor:
            try:
                self._p = subprocess.Popen(
                    ["bash", "-c", f"{ORTAM}\nexec python3 -u {KOPRU}\n"],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    stdin=subprocess.DEVNULL,
                    text=True,
                    errors="replace",
                    bufsize=1,
                    start_new_session=True,
                    env=temiz_ortam(),
                )
            except Exception as e:
                self.hata = f"kopru baslatilamadi: {e}"
                time.sleep(YENIDEN_BASLAT)
                continue

            threading.Thread(target=self._hata_oku, args=(self._p,),
                             daemon=True).start()
            try:
                for satir in self._p.stdout:
                    satir = satir.strip()
                    if not satir or not satir.startswith("{"):
                        continue
                    try:
                        veri = json.loads(satir)
                    except json.JSONDecodeError:
                        continue
                    if "hata" in veri:
                        self.hata = veri["hata"]
                        continue
                    with self._lock:
                        self._durum = veri
                        self._t = time.time()
                    self.hata = None
            except Exception as e:
                self.hata = f"kopru okunamadi: {e}"

            if not self._calisiyor:
                return
            self.yeniden_sayisi += 1
            time.sleep(YENIDEN_BASLAT)

    def _hata_oku(self, p):
        try:
            for satir in p.stderr:
                satir = satir.strip()
                # ROS'un gurultu uyarilarini yutup gercek hatayi sakla
                if satir and ("Error" in satir or "Traceback" in satir
                              or "ModuleNotFound" in satir):
                    self.hata = satir[:160]
        except Exception:
            pass

    # -------------------------------------------------------------- API
    @property
    def durum(self):
        """Son telemetri sozlugu. Veri bayatsa bos doner."""
        with self._lock:
            if not self._durum or time.time() - self._t > 3.0:
                return {}
            return dict(self._durum)

    @property
    def bagli(self):
        with self._lock:
            return bool(self._durum) and (time.time() - self._t) < 3.0
