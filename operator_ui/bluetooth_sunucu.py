#!/usr/bin/env python3
"""Telefon uygulamasindan Bluetooth Klasik (SPP) ile park hedefi alan sunucu.

Telefon<->bilgisayar Bluetooth eslestirmesi WiFi agindan bagimsizdir; bu
sunucu telefondan gelen hedef secimini arayuze aktarir.

Neden sdptool/rfcomm DEGIL: Ubuntu'nun guncel BlueZ'i (5.72) varsayilan
olarak "compat" modunu KAPALI calistiriyor, bu da eski sdptool/rfcomm
komut satiri araclarini calismaz hale getiriyor (sessizce basarisiz
oluyorlar). D-Bus uzerinden org.bluez.Profile1/ProfileManager1 kullanmak
kok/sudo GEREKTIRMEYEN, guncel BlueZ ile calisan yontemdir.
"""
import socket
import threading

import dbus
import dbus.mainloop.glib
import dbus.service
from gi.repository import GLib

SPP_UUID = "00001101-0000-1000-8000-00805f9b34fb"
PROFIL_YOLU = "/oGaca/uzaktan_bluetooth_profili"


class BluetoothSunucusu:
    """arayuz.py bunu baslatir.

    - Telefon "1".."N" (son durak/park yeri secimi, N = arayuz.py
      PARK_SAYISI) satiri gonderdiginde `mesaj_geldi(komut)` cagirilir.
    - Baglanti acilip kapaninca `baglanti_degisti(bool)` cagirilir (arayuzde
      loglamak icin).

    NOT: bu callback'ler D-Bus/soket ARKA PLAN THREAD'INDEN cagrilir, ana
    Tkinter thread'inden degil - arayuz.py bu yuzden widget islemlerini
    `kok.after` ile Tkinter thread'ine aktarir.
    """

    def __init__(self, mesaj_geldi, baglanti_degisti):
        self.mesaj_geldi = mesaj_geldi
        self.baglanti_degisti = baglanti_degisti
        self.son_hata = None
        self._soket = None
        self._kilit = threading.Lock()

    def baslat(self):
        threading.Thread(target=self._calistir, daemon=True).start()
        return self

    def _calistir(self):
        try:
            dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
            bus = dbus.SystemBus()
            _RfcommProfili(bus, PROFIL_YOLU, self)
            yonetici = dbus.Interface(
                bus.get_object("org.bluez", "/org/bluez"),
                "org.bluez.ProfileManager1")
            yonetici.RegisterProfile(PROFIL_YOLU, SPP_UUID, {
                "Name": "OGACA Uzaktan",
                "Role": "server",
                "Channel": dbus.UInt16(1),
                "RequireAuthentication": False,
                "RequireAuthorization": False,
                "AutoConnect": True,
            })
            GLib.MainLoop().run()
        except Exception as exc:
            self.son_hata = str(exc)

    def _yeni_baglanti(self, soket):
        with self._kilit:
            eski = self._soket
            self._soket = soket
        if eski is not None:
            try:
                eski.close()
            except OSError:
                pass
        self.baglanti_degisti(True)
        threading.Thread(target=self._oku_dongusu, args=(soket,), daemon=True).start()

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


class _RfcommProfili(dbus.service.Object):
    def __init__(self, bus, yol, sunucu):
        super().__init__(bus, yol)
        self._sunucu = sunucu

    @dbus.service.method("org.bluez.Profile1", in_signature="", out_signature="")
    def Release(self):
        pass

    @dbus.service.method("org.bluez.Profile1", in_signature="oha{sv}", out_signature="")
    def NewConnection(self, cihaz_yolu, fd, ozellikler):
        soket = socket.socket(fileno=fd.take())
        self._sunucu._yeni_baglanti(soket)

    @dbus.service.method("org.bluez.Profile1", in_signature="o", out_signature="")
    def RequestDisconnection(self, cihaz_yolu):
        pass


if __name__ == "__main__":
    # ogaca_ekran (Rust) bu dosyayi ayri surec olarak calistirir ve satirlari okur:
    #   "K <komut>"  telefondan gelen komut
    #   "B 1" / "B 0" baglanti acildi / kapandi
    #   "H <hata>"   sunucu baslatilamadi
    import sys
    import time

    def _yaz(satir):
        sys.stdout.write(satir + "\n")
        sys.stdout.flush()

    sunucu = BluetoothSunucusu(
        mesaj_geldi=lambda komut: _yaz(f"K {komut}"),
        baglanti_degisti=lambda bagli: _yaz(f"B {1 if bagli else 0}"),
    ).baslat()
    while True:
        time.sleep(1.0)
        if sunucu.son_hata:
            _yaz(f"H {sunucu.son_hata}")
            break
