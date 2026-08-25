#!/usr/bin/env python3
"""DENEME ARACI - hiz, on direksiyon, arka direksiyon icin ayri ayri bar
(slider) ile elle SN komutu gonderir. main.py'nin double-ackerman (birlesik)
direksiyon mantigi YOK - burada on ve arka direksiyon BAGIMSIZ test edilir.

Robotaksi_2025_mDNS_11x1.ino'daki komut araliklari:
    0-200   on direksiyon   (100 orta,   0 tam sol,  200 tam sag)
    201-401 arka direksiyon (300 orta, 201 tam sol,  401 tam sag)
    500-755 ileri hiz       (500 dur,          755 tam ileri)

Ana kart 1000 ms boyunca YENI bir SN komutu gormezse araci durdurur
(guvenlik). Bu yuzden bar'lar hareket etmese bile son deger arka planda
surekli (10 Hz) yayinlanir - main.py'deki publisher_loop ile ayni sebep.

Calistirma:  python3 deneme.py
"""

import threading
import time
import tkinter as tk

import paho.mqtt.client as mqtt

MQTT_BROKER = "192.168.3.100"
MQTT_PORT = 1883
MQTT_SURUS_TOPIC = "/oGaca/surus"
PUB_INTERVAL = 0.1  # saniye (10 Hz) - ana kartin 1000 ms zaman asiminin cok altinda

HIZ_MIN, HIZ_DUR, HIZ_MAX = 500, 500, 755
ON_MIN, ON_ORTA, ON_MAX = 0, 100, 200
ARKA_MIN, ARKA_ORTA, ARKA_MAX = 201, 300, 401

ARKA_RENK = "#1e1e1e"
KART_RENK = "#2b2b2b"
YAZI_RENK = "#e6e6e6"
SOLUK_RENK = "#9a9a9a"


class DenemeArayuzu:
    def __init__(self, kok):
        self.kok = kok
        self.kok.title("MERVE - Deneme (hiz / on-arka direksiyon)")
        self.kok.configure(bg=ARKA_RENK)
        self.kok.protocol("WM_DELETE_WINDOW", self.kapat)

        self.hiz_deger = HIZ_DUR
        self.on_deger = ON_ORTA
        self.arka_deger = ARKA_ORTA

        self.istemci = mqtt.Client()
        self.baglanti_durumu = tk.StringVar(value="Baglaniyor...")
        self._mqtt_baglan()

        self._bar_olustur("HIZ (500 dur - 755 tam ileri)", HIZ_MIN, HIZ_MAX,
                          HIZ_DUR, self._hiz_degisti)
        self._bar_olustur("ON DIREKSIYON (0 tam sol - 200 tam sag)", ON_MIN, ON_MAX,
                          ON_ORTA, self._on_degisti)
        self._bar_olustur("ARKA DIREKSIYON (201 tam sol - 401 tam sag)", ARKA_MIN, ARKA_MAX,
                          ARKA_ORTA, self._arka_degisti)

        tk.Label(self.kok, textvariable=self.baglanti_durumu, bg=ARKA_RENK,
                fg=SOLUK_RENK, font=("Segoe UI", 10)).pack(pady=(4, 10))

        self.yayin_devam = True
        self.yayin_thread = threading.Thread(target=self._yayin_dongusu, daemon=True)
        self.yayin_thread.start()

    def _bar_olustur(self, baslik, minimum, maksimum, varsayilan, callback):
        cerceve = tk.Frame(self.kok, bg=ARKA_RENK)
        cerceve.pack(fill="x", padx=16, pady=(14, 0))
        tk.Label(cerceve, text=baslik, bg=ARKA_RENK, fg=YAZI_RENK,
                font=("Segoe UI", 11, "bold")).pack(anchor="w")
        bar = tk.Scale(cerceve, from_=minimum, to=maksimum, orient="horizontal",
                       length=420, bg=KART_RENK, fg=YAZI_RENK,
                       troughcolor=ARKA_RENK, highlightthickness=0,
                       activebackground=YAZI_RENK, command=callback)
        bar.set(varsayilan)
        bar.pack(fill="x")

    def _hiz_degisti(self, deger):
        self.hiz_deger = int(float(deger))

    def _on_degisti(self, deger):
        self.on_deger = int(float(deger))

    def _arka_degisti(self, deger):
        self.arka_deger = int(float(deger))

    def _mqtt_baglan(self):
        # connect_async + loop_start: baglanti arka planda kurulur/yeniden
        # denenir, arac agina ulasilamasa bile arayuz ANINDA acilir
        # (dogrudan connect() kullanilsaydi TCP zaman asimina kadar donup
        # pencere hic gorunmezdi).
        self.istemci.on_connect = self._on_connect
        self.istemci.on_disconnect = self._on_disconnect
        self.istemci.reconnect_delay_set(min_delay=1, max_delay=3)
        try:
            self.istemci.connect_async(MQTT_BROKER, MQTT_PORT, keepalive=5)
            self.istemci.loop_start()
            self.baglanti_durumu.set(f"MQTT baglaniyor ({MQTT_BROKER}:{MQTT_PORT})...")
        except Exception as exc:
            self.baglanti_durumu.set(f"MQTT baglanti hatasi: {exc}")

    def _on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.baglanti_durumu.set(f"MQTT baglandi ({MQTT_BROKER}:{MQTT_PORT})")
        else:
            self.baglanti_durumu.set(f"MQTT baglanti reddedildi (rc={rc})")

    def _on_disconnect(self, client, userdata, rc):
        self.baglanti_durumu.set("MQTT baglantisi koptu, yeniden deneniyor...")

    def _sn_gonder(self, deger):
        try:
            self.istemci.publish(MQTT_SURUS_TOPIC, f"SN{int(deger):04d}", qos=0)
        except Exception:
            pass  # yayin dongusu 10 Hz'de zaten tekrar deneyecek

    def _yayin_dongusu(self):
        # hiz/on-direksiyon/arka-direksiyon SIRAYLA gonderilir - ust uste
        # basmak (main.py'deki ayni uyariya bkz.) ESP-NOW paket kaybina
        # yol acabiliyor.
        yari = PUB_INTERVAL / 3.0
        while self.yayin_devam:
            self._sn_gonder(self.hiz_deger)
            time.sleep(yari)
            self._sn_gonder(self.on_deger)
            time.sleep(yari)
            self._sn_gonder(self.arka_deger)
            time.sleep(yari)

    def kapat(self):
        self.yayin_devam = False
        # kapanirken araci guvenli (dur + direksiyonlar orta) durumda birak
        self._sn_gonder(HIZ_DUR)
        time.sleep(0.05)
        self._sn_gonder(ON_ORTA)
        time.sleep(0.05)
        self._sn_gonder(ARKA_ORTA)
        time.sleep(0.05)
        try:
            self.istemci.loop_stop()
            self.istemci.disconnect()
        except Exception:
            pass
        self.kok.destroy()


if __name__ == "__main__":
    kok = tk.Tk()
    DenemeArayuzu(kok)
    kok.mainloop()
