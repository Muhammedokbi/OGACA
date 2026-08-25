import json
import socket
import threading
import time

# Bu sureden eski bir durum mesaji "yok sayilir", SERBEST varsayilir.
# engel_zed_gozlemci.py sureci coker/kapanirsa arac KOR KOR durmus
# kalmasin diye - Nav2 auto_avoidance'daki "engel_var_mi bayatsa False"
# prensibiyle ayni mantik.
DURUM_STALE_S = 3.0


class EngelDurumSunucusu:
    """main.py tarafinda calisir: engel_zed_gozlemci.py'nin bildirdigi
    DUR/SERBEST durumunu localhost uzerinden dinler (TCP, satir satir JSON,
    tabela_dinleyici.py ile ayni desen)."""

    def __init__(self, port, host="127.0.0.1"):
        self.port = port
        self.host = host
        self._kilit = threading.Lock()
        self._durum = "SERBEST"
        self._sebep = None
        self._alinma_zamani = 0.0
        self._calisiyor = True
        self._sunucu_soket = None

    def basla(self):
        threading.Thread(target=self._sunucu_dongusu, daemon=True).start()
        return self

    def _sunucu_dongusu(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((self.host, self.port))
        sock.listen(1)
        sock.settimeout(1.0)
        self._sunucu_soket = sock
        print(f"[ENGEL-DURUM] dinleyici hazir (port {self.port}).")

        while self._calisiyor:
            try:
                conn, addr = sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            print(f"[ENGEL-DURUM] baglandi <- {addr}")
            self._baglanti_isle(conn)

    def _baglanti_isle(self, conn):
        arabellek = b""
        conn.settimeout(1.0)
        try:
            while self._calisiyor:
                try:
                    veri = conn.recv(4096)
                except socket.timeout:
                    continue
                if not veri:
                    break
                arabellek += veri
                while b"\n" in arabellek:
                    satir, arabellek = arabellek.split(b"\n", 1)
                    self._satir_isle(satir)
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass
            print("[ENGEL-DURUM] baglanti koptu, tekrar bekleniyor.")

    def _satir_isle(self, satir):
        if not satir.strip():
            return
        try:
            veri = json.loads(satir.decode("utf-8"))
        except (json.JSONDecodeError, UnicodeDecodeError):
            return
        durum = veri.get("durum")
        if durum not in ("DUR", "SERBEST"):
            return
        with self._kilit:
            self._durum = durum
            self._sebep = veri.get("sebep")
            self._alinma_zamani = time.time()

    def son_durum(self):
        """{'durum': 'DUR'|'SERBEST', 'sebep': str|None} doner. Mesaj hic
        gelmemisse veya bayatsa (gozlemci sureci calismiyor) SERBEST."""
        with self._kilit:
            if time.time() - self._alinma_zamani > DURUM_STALE_S:
                return {"durum": "SERBEST", "sebep": None}
            return {"durum": self._durum, "sebep": self._sebep}

    def kapat(self):
        self._calisiyor = False
        if self._sunucu_soket is not None:
            try:
                self._sunucu_soket.close()
            except OSError:
                pass


class EngelDurumIstemcisi:
    """engel_zed_gozlemci.py tarafinda calisir: main.py'ye DUR/SERBEST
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
                    print(f"[ENGEL-DURUM] baglandi -> {self.ip}:{self.port}")
                except OSError as e:
                    print(f"[ENGEL-DURUM] baglanamadi ({e}), tekrar denenecek")

            time.sleep(self.yeniden_aralik)

    def gonder(self, durum, sebep=None):
        with self._kilit:
            if self.conn is None:
                return False
            paket = (json.dumps({"durum": durum, "sebep": sebep},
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
