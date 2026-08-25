#!/usr/bin/env python3
"""Telefondaki genel amacli bir "WiFi Seri Terminal" uygulamasindan (ya da
`nc`/`telnet` ile) duz metin BASLA/DUR komutu alip MEVCUT MQTT koprusune
ileten basit TCP sunucusu.

Bluetooth'a (bluetooth_sunucu.py) ALTERNATIF/YEDEK: Bluetooth eslestirme +
BlueZ D-Bus derdi olmadan, telefon sadece bu bilgisayarin WiFi IP'sine ve
porta baglanip satir satir "BASLA" / "DUR" yazip gonderir.

MIMARI (arac tarafi burada da HIC DEGISMEDI):
  Telefon (WiFi terminal app) --TCP-- Bu bilgisayar (arayuz.py) --MQTT-- Arac

Kullanim (telefonda "Serial WiFi Terminal" gibi bir uygulama ile):
  1) Bu bilgisayarin IP'sini bul (arayuz konsolunda basilir; ya da
     terminalde: hostname -I)
  2) Uygulamada o IP'ye, PORT'a (asagida) TCP ile baglan
  3) "BASLA" ya da "DUR" yazip gonder (satir sonu \n olmali)
  4) "1".."N" yazip gonderirse SON DURAK (park yeri) degisir - N = kac
     park rotasi varsa (bkz. arayuz.py PARK_SAYISI / _hedef_degistir)
"""
import socket
import subprocess
import threading

PORT = 5050


def yerel_ipler():
    """Bu bilgisayarin TUM WiFi/LAN IP adresleri - arayuzde 'telefon
    terminal uygulamasindan hangi IP'ye baglansin' diye gostermek icin.

    Bilerek internete cikan arayuzle SINIRLANMIYOR: bu bilgisayar hem
    internete cikan bir agda HEM DE aracin kendi (internete kapali) agindaki
    192.168.3.x gibi ayri bir arayuzde olabilir - ikisi de listelenmeli ki
    kullanici dogru olani secebilsin."""
    try:
        cikti = subprocess.run(["hostname", "-I"], capture_output=True,
                               text=True, timeout=2).stdout
        ipler = [ip for ip in cikti.split() if ip and ip != "127.0.0.1"]
        if ipler:
            return sorted(ipler)
    except Exception:
        pass
    # Yedek yontem: disariya UDP "baglantisi" acip OS'in sececegi arayuzu sor.
    ipler = set()
    for hedef in ("8.8.8.8", "1.1.1.1"):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.settimeout(0.5)
                s.connect((hedef, 80))
                ipler.add(s.getsockname()[0])
        except OSError:
            pass
    return sorted(ipler)


class TcpSunucusu:
    """arayuz.py bunu baslatir. Telefon "BASLA"/"DUR" satiri gonderdiginde
    `mesaj_geldi(komut)` cagirilir; baglanti acilip kapaninca
    `baglanti_degisti(bool)` cagirilir (arayuzde loglamak icin)."""

    def __init__(self, mesaj_geldi, baglanti_degisti, port=PORT):
        self.mesaj_geldi = mesaj_geldi
        self.baglanti_degisti = baglanti_degisti
        self.port = port
        self.son_hata = None
        self._soket = None
        self._kilit = threading.Lock()

    def baslat(self):
        threading.Thread(target=self._dinle, daemon=True).start()
        return self

    def gonder(self, mesaj):
        with self._kilit:
            soket = self._soket
        if soket is None:
            return False
        try:
            soket.sendall((mesaj + "\n").encode())
            return True
        except OSError:
            return False

    def _dinle(self):
        try:
            sunucu = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sunucu.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sunucu.bind(("0.0.0.0", self.port))
            sunucu.listen(1)
        except Exception as exc:
            self.son_hata = str(exc)
            return

        while True:
            try:
                istemci, adres = sunucu.accept()
            except OSError:
                return
            with self._kilit:
                eski = self._soket
                self._soket = istemci
            if eski is not None:
                try:
                    eski.close()
                except OSError:
                    pass
            self.baglanti_degisti(True)
            threading.Thread(target=self._oku_dongusu, args=(istemci,), daemon=True).start()

    def _oku_dongusu(self, soket):
        arabellek = b""
        try:
            while True:
                veri = soket.recv(256)
                if not veri:
                    break
                arabellek += veri
                while b"\n" in arabellek:
                    satir, arabellek = arabellek.split(b"\n", 1)
                    komut = satir.decode(errors="ignore").strip()
                    if komut:
                        self.mesaj_geldi(komut)
        except OSError:
            pass
        finally:
            with self._kilit:
                if self._soket is soket:
                    self._soket = None
            soket.close()
            self.baglanti_degisti(False)
