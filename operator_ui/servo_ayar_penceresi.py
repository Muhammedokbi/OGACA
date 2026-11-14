"""Arayuzden acilan bagimsiz servo konum ayar penceresi."""
import tkinter as tk

import paho.mqtt.client as mqtt


MQTT_BROKER = "192.168.3.100"
MQTT_PORT = 1883
MQTT_SERVO_TOPIC = "/oGaca/komut"
MQTT_YANIT_TOPIC = "/oGaca/yanit"
SERVO_BASLANGIC = (1507, 1967, 1527, 1977, 1500, 1546)
SERVO_PINLERI = (13, 14, 27, 26, 25, 33)
SERVO_MIN, SERVO_MAX = 500, 2500

ARKA = "#1e1e1e"
KART = "#2b2b2b"
YAZI = "#e6e6e6"
SOLUK = "#9a9a9a"
MAVI = "#388bfd"


class ServoAyarPenceresi:
    def __init__(self, kok, kapandi=None):
        self.kok = kok
        self.kapandi = kapandi
        self._kapaniyor = False
        self.pencere = tk.Toplevel(kok)
        self.pencere.title("OGACA · Servo ayarları")
        self.pencere.configure(bg=ARKA)
        self.pencere.geometry("780x390")
        self.pencere.minsize(680, 350)
        self.pencere.protocol("WM_DELETE_WINDOW", self.kapat)

        panel = tk.LabelFrame(
            self.pencere, text="SERVO KONUM AYARLARI · 500–2500 µs",
            bg=ARKA, fg=MAVI, padx=10, pady=8,
            font=("Segoe UI", 11, "bold"))
        panel.pack(fill="both", expand=True, padx=14, pady=12)

        tk.Label(
            panel,
            text="Başlangıç değerleri gösterilir; pencere açılınca servo komutu gönderilmez.",
            bg=ARKA, fg=SOLUK, anchor="w",
            font=("Segoe UI", 9)).pack(fill="x", pady=(0, 8))

        self.girdiler = []
        for no, (baslangic, pin) in enumerate(
                zip(SERVO_BASLANGIC, SERVO_PINLERI), start=1):
            satir = tk.Frame(panel, bg=KART)
            satir.pack(fill="x", pady=2)
            tk.Label(satir, text=f"S{no} · GPIO {pin}", width=12,
                     bg=KART, fg=YAZI, anchor="w",
                     font=("Segoe UI", 9, "bold")).pack(side="left", padx=(7, 2))

            deger = tk.StringVar(value=str(baslangic))
            self.girdiler.append(deger)
            kaydirac = tk.Scale(
                satir, from_=SERVO_MIN, to=SERVO_MAX, resolution=1,
                orient="horizontal", showvalue=False, variable=deger,
                bg=KART, fg=YAZI, troughcolor=ARKA, highlightthickness=0,
                activebackground=YAZI)
            kaydirac.pack(side="left", fill="x", expand=True, padx=5)
            kaydirac.bind(
                "<ButtonRelease-1>",
                lambda _olay, n=no: self.servo_gonder(n))

            tk.Spinbox(
                satir, from_=SERVO_MIN, to=SERVO_MAX, increment=1,
                textvariable=deger, width=7, bg="#333", fg=YAZI,
                insertbackground=YAZI, relief="flat",
                font=("Segoe UI", 9)).pack(side="left", padx=4)
            tk.Label(satir, text="µs", bg=KART, fg=SOLUK,
                     font=("Segoe UI", 9)).pack(side="left")
            tk.Button(
                satir, text="Gönder", command=lambda n=no: self.servo_gonder(n),
                bg="#333", fg=YAZI, relief="flat", padx=8,
                font=("Segoe UI", 9)).pack(side="left", padx=7)

        self.durum = tk.StringVar(value="MQTT bağlanıyor…")
        tk.Label(panel, textvariable=self.durum, bg=ARKA, fg=SOLUK,
                 anchor="w", font=("Segoe UI", 9)).pack(fill="x", pady=(8, 0))

        self.istemci = mqtt.Client()
        self.istemci.on_connect = self._baglandi
        self.istemci.on_disconnect = self._baglanti_kesildi
        self.istemci.on_message = self._yanit
        self.istemci.reconnect_delay_set(min_delay=1, max_delay=3)
        try:
            self.istemci.connect_async(MQTT_BROKER, MQTT_PORT, keepalive=5)
            self.istemci.loop_start()
        except Exception as exc:
            self.durum.set(f"MQTT bağlantı hatası: {exc}")

    def _baglandi(self, client, userdata, flags, rc):
        if self._kapaniyor:
            return
        if rc == 0:
            client.subscribe(MQTT_YANIT_TOPIC)
            metin = f"MQTT bağlı ({MQTT_BROKER}:{MQTT_PORT})"
        else:
            metin = f"MQTT bağlantısı reddedildi (rc={rc})"
        self.pencere.after(0, lambda: self.durum.set(metin))

    def _baglanti_kesildi(self, client, userdata, rc):
        if self._kapaniyor:
            return
        self.pencere.after(0, lambda: self.durum.set(
            "MQTT bağlantısı kesildi; yeniden bağlanılıyor…"))

    def _yanit(self, client, userdata, mesaj):
        if self._kapaniyor:
            return
        metin = mesaj.payload.decode(errors="replace").strip()
        self.pencere.after(0, lambda: self.durum.set(f"Kart yanıtı: {metin}"))

    def servo_gonder(self, no):
        try:
            deger = int(self.girdiler[no - 1].get())
        except (ValueError, tk.TclError):
            self.durum.set(f"S{no}: 500–2500 µs arasında tam sayı gir.")
            return
        if not SERVO_MIN <= deger <= SERVO_MAX:
            self.durum.set(f"S{no}: değer 500–2500 µs arasında olmalı.")
            return
        komut = f"S{no},{deger}"
        try:
            sonuc = self.istemci.publish(MQTT_SERVO_TOPIC, komut, qos=0, retain=False)
            if sonuc.rc != mqtt.MQTT_ERR_SUCCESS:
                raise RuntimeError(mqtt.error_string(sonuc.rc))
            self.durum.set(f"Gönderildi: {komut} µs · kart yanıtı bekleniyor…")
        except Exception as exc:
            self.durum.set(f"Gönderilemedi ({MQTT_SERVO_TOPIC}): {exc}")

    def kaldir(self):
        self._kapaniyor = True
        try:
            self.istemci.disconnect()
            self.istemci.loop_stop()
        except Exception:
            pass

    def kapat(self):
        self.kaldir()
        if self.kapandi is not None:
            self.kapandi()
        self.pencere.destroy()
