"""Şerit durum kanalının İSTEMCİ tarafı (navigation/serit_zed_gozlemci.py kullanır).

Her satır bir JSON: {"offset": -1..1, "guven": 0..1}. Dinleyen taraf C++ sürüş düğümüdür
(gps_surus, 127.0.0.1:5009): son 5 değerin medyanını alır, 1 sn'den eski veriyi yok sayar.
"""
import json
import socket
import threading
import time


class SeritDurumIstemcisi:
    """serit_zed_gozlemci.py tarafinda calisir: surus dugumune (C++ gps_surus) (offset, guven)
    bildirir. Baglanti kopunca arka planda otomatik yeniden baglanir."""

    def __init__(self, ip, port, yeniden_aralik=2.0):
        self.ip = ip
        self.port = port
        self.yeniden_aralik = yeniden_aralik
        self.conn = None
        self._kilit = threading.Lock()
        self._calisiyor = True

    def basla(self):
        threading.Thread(target=self._baglan_dongusu, daemon=True).start()
        return self

    def _baglan_dongusu(self):
        while self._calisiyor:
            with self._kilit:
                bagli = self.conn is not None

            if not bagli:
                try:
                    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    s.settimeout(2.0)
                    s.connect((self.ip, self.port))
                    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    with self._kilit:
                        self.conn = s
                    print(f"[SERIT-DURUM] baglandi -> {self.ip}:{self.port}")
                except OSError as e:
                    print(f"[SERIT-DURUM] baglanamadi ({e}), tekrar denenecek")

            time.sleep(self.yeniden_aralik)

    def gonder(self, offset, guven):
        with self._kilit:
            if self.conn is None:
                return False
            paket = (json.dumps({"offset": offset, "guven": guven},
                                 ensure_ascii=False) + "\n").encode("utf-8")
            try:
                self.conn.sendall(paket)
                return True
            except OSError:
                try:
                    self.conn.close()
                except OSError:
                    pass
                self.conn = None
                return False

    def kapat(self):
        self._calisiyor = False
        with self._kilit:
            if self.conn:
                try:
                    self.conn.close()
                except OSError:
                    pass
                self.conn = None
