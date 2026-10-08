import json
import socket
import threading
import time


class TabelaDinleyici:
    """Baska bir PC'deki tabela tespit kodunun (OrnekTabelaKodu.py) TCP ile
    gonderdigi satir satir JSON mesajlari dinler (sunucu tarafi - orada
    o kod istemci olarak buraya baglanip yolluyor).

    Mesaj ornegi: {"zaman":..., "tabela":"yaya_gecidi", "guven":..., "mesafe_m":...}
    """

    def __init__(self, port, dinlenecek_tabelalar=None, host="0.0.0.0", sessizlik_esigi_s=3.0):
        self.port = port
        self.host = host
        self.dinlenecek = set(dinlenecek_tabelalar) if dinlenecek_tabelalar else None
        # Gonderen taraf tabela gorundugu SUREKLI (her karede) ayni tabelayi
        # yolluyor. Bir tabela ISLENMEYE BASLADIKTAN SONRA (islenmesi
        # saniyeler surebilir) mesajlar gelmeye devam ederse bunlar YENI
        # olay SAYILMAZ - sadece son_gorulme guncellenir. Ayni tabela
        # sessizlik_esigi_s kadar sureyle HIC gelmeyip sonra tekrar
        # gorulurse (goruntuden cikip girdi = yeni olay) tekrar tetiklenir.
        self.sessizlik_esigi_s = sessizlik_esigi_s
        self._kilit = threading.Lock()
        self._son_tabela = None        # (isim, zaman) - tuketilmeyi bekleyen olay
        self._son_gorulme = {}         # isim -> en son bu isim ne zaman goruldu (HER mesajda guncellenir)
        self._calisiyor = True
        self._sunucu_soket = None

    def basla(self):
        threading.Thread(target=self._sunucu_dongusu, daemon=True).start()
        return self

    def _sunucu_dongusu(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind((self.host, self.port))
        except OSError as e:
            # En sik neden: port zaten baska bir surecte (orn. main.py'nin
            # kendi baslattigi engel_zed_gozlemci.py) dinleniyor - AYNI ANDA
            # IKI kopya calismamali. Ham traceback yerine anlasilir mesaj.
            print(f"[TABELA] port {self.port} acilamadi ({e}) - baska bir "
                  "kopya zaten calisiyor olabilir. Bu dinleyici devre disi.")
            sock.close()
            return
        sock.listen(1)
        sock.settimeout(1.0)
        self._sunucu_soket = sock
        print(f"[TABELA] dinleyici hazir (port {self.port}).")

        while self._calisiyor:
            try:
                conn, addr = sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            print(f"[TABELA] baglandi <- {addr}")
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
                    # Gonderen taraf (zed_tabela.py TabelaIstemci) her satir
                    # icin ACK bekliyor, gelmezse basarisiz sayip 6 kez
                    # tekrar deniyordu - bu satir eksikti.
                    try:
                        conn.sendall(b"ACK\n")
                    except OSError:
                        return
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass
            print("[TABELA] baglanti koptu, tekrar bekleniyor.")

    def _satir_isle(self, satir):
        if not satir.strip():
            return
        try:
            veri = json.loads(satir.decode("utf-8"))
        except (json.JSONDecodeError, UnicodeDecodeError):
            return
        isim = veri.get("tabela")
        if not isim:
            return
        if self.dinlenecek is not None and isim not in self.dinlenecek:
            return
        simdi = time.time()
        with self._kilit:
            son_gorulme = self._son_gorulme.get(isim)
            self._son_gorulme[isim] = simdi
            if son_gorulme is not None and simdi - son_gorulme < self.sessizlik_esigi_s:
                return   # ayni tabela hala goruntude/yeni islendi, yoksay
            if self._son_tabela is not None:
                return   # zaten tuketilmeyi bekleyen bir olay var
            self._son_tabela = (isim, simdi)
        print(f"[TABELA] alindi: {isim} (mesafe={veri.get('mesafe_m')})")

    def tuket(self):
        """Bekleyen bir tabela olayi varsa (isim, zaman) dondurup temizler,
        yoksa None doner."""
        with self._kilit:
            olay = self._son_tabela
            self._son_tabela = None
            return olay

    def kapat(self):
        self._calisiyor = False
        if self._sunucu_soket is not None:
            try:
                self._sunucu_soket.close()
            except OSError:
                pass
