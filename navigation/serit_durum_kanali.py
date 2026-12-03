import json
import socket
import threading
import time

# engel_durum_kanali.py ile AYNI DESEN (localhost TCP, satir satir JSON) ama
# DUR/SERBEST yerine surekli bir sayisal deger (offset) tasir. Bu sureden
# eski bir mesaj main.py'de "yok sayilir" - serit_zed_gozlemci.py surecinin
# coktugu/kapandigi durumda GPS'e SESSIZCE geri donulsun diye.
DURUM_STALE_S = 1.0
# Tek karelik hatali okumalar (golge, ada kenari, tek cizgi) direksiyonu bir an saga/sola
# sicratiyordu. Gozlemci ~10 Hz gonderir: son 5 olcumun ORTANCASI alinir, boylece 2 ardisik
# hatali kare elenir. Gecikme en cok ~0.2 sn. (Direksiyon CIKISINA yumusatma konmaz - bkz. main.py;
# burada yalniz gurultulu SENSOR girdisi suzulur.)
MEDYAN_PENCERE = 5


class SeritDurumSunucusu:
    """main.py tarafinda calisir: serit_zed_gozlemci.py'nin bildirdigi
    (offset, guven) degerini localhost uzerinden dinler."""

    def __init__(self, port, host="127.0.0.1"):
        self.port = port
        self.host = host
        self._kilit = threading.Lock()
        self._offset = 0.0
        self._guven = 0.0
        self._alinma_zamani = 0.0
        self._son_offsetler = []
        self._son_guvenler = []
        self._calisiyor = True
        self._sunucu_soket = None

    def basla(self):
        threading.Thread(target=self._sunucu_dongusu, daemon=True).start()
        return self

    def _sunucu_dongusu(self):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.host, self.port))
            sock.listen(1)
            sock.settimeout(1.0)
        except OSError as e:
            # Port zaten kullanimdaysa (ornek: main.py iki kez baslatildi)
            # thread'in SESSIZCE olup gitmesi yerine acikca log basilir -
            # aksi halde main.py serit verisini hic almadigini FARK ETMEZDI.
            print(f"[SERIT-DURUM] [HATA] dinleyici {self.host}:{self.port} "
                  f"uzerinde acilamadi: {e}. Serit-ZED verisi ALINAMAYACAK.")
            return
        self._sunucu_soket = sock
        print(f"[SERIT-DURUM] dinleyici hazir (port {self.port}).")

        while self._calisiyor:
            try:
                conn, addr = sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            print(f"[SERIT-DURUM] baglandi <- {addr}")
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
            print("[SERIT-DURUM] baglanti koptu, tekrar bekleniyor.")

    def _satir_isle(self, satir):
        if not satir.strip():
            return
        try:
            veri = json.loads(satir.decode("utf-8"))
        except (json.JSONDecodeError, UnicodeDecodeError):
            return
        try:
            offset = float(veri["offset"])
            guven = float(veri["guven"])
        except (KeyError, TypeError, ValueError):
            return
        offset = max(-1.0, min(1.0, offset))
        guven = max(0.0, min(1.0, guven))
        with self._kilit:
            # Mesajlar arasi bosluk uzunsa (gozlemci yeniden basladi) eski olcumleri atip bastan basla
            if time.time() - self._alinma_zamani > DURUM_STALE_S:
                self._son_offsetler.clear()
                self._son_guvenler.clear()
            self._son_offsetler = (self._son_offsetler + [offset])[-MEDYAN_PENCERE:]
            self._son_guvenler = (self._son_guvenler + [guven])[-MEDYAN_PENCERE:]
            self._offset = sorted(self._son_offsetler)[len(self._son_offsetler) // 2]
            self._guven = sorted(self._son_guvenler)[len(self._son_guvenler) // 2]
            self._alinma_zamani = time.time()

    def son_durum(self):
        """{'offset': float, 'guven': float} doner. Mesaj hic gelmemisse
        veya bayatsa (gozlemci sureci calismiyor) guven=0.0 -> cagiran taraf
        bunu "vizyon verisi yok, GPS'e guven" olarak yorumlamali."""
        with self._kilit:
            if time.time() - self._alinma_zamani > DURUM_STALE_S:
                return {"offset": 0.0, "guven": 0.0}
            return {"offset": self._offset, "guven": self._guven}

    def kapat(self):
        self._calisiyor = False
        if self._sunucu_soket is not None:
            try:
                self._sunucu_soket.close()
            except OSError:
                pass


class SeritDurumIstemcisi:
    """serit_zed_gozlemci.py tarafinda calisir: main.py'ye (offset, guven)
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
