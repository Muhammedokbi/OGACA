#!/usr/bin/env python3
"""MERVE baslatma arayuzu.

- MERVE.txt'teki adimlari DOGRU SIRAYLA, ARKA PLANDA (gizli) baslatir.
  Terminal penceresi acilmaz; her adimin ciktisi arayuzden izlenir
  (adima tikla -> alttaki konsolda canli cikti).
- Sol panelde: canli GPS haritasi (rota + pist + anlik konum) ve telemetri;
  IMU Hz surekli olculur.

Calistirma:  ~/MERVE/arayuz/baslat.sh
"""

import atexit
import os
import signal
import sys
import threading
import time
import tkinter as tk
from tkinter import font as tkfont
from tkinter import messagebox

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import paho.mqtt.client as mqtt

import surec
from adimlar import (ADIMLAR, EK_ADIMLAR, EK_GUVENLIK_ADIMLAR, HARITALAR,
                     MERVE_DIZIN, TUM_ADIMLAR, adim_bul)
from harita import Harita
from telemetri import Telemetri

ARKA = "#1e1e1e"
KART = "#2b2b2b"
SECILI = "#3a4a5a"
YAZI = "#e6e6e6"
SOLUK = "#9a9a9a"
YESIL = "#3fb950"
SARI = "#d29922"
KIRMIZI = "#f85149"

MQTT_BROKER = "192.168.3.100"
MQTT_PORT = 1883
MQTT_SURUS_TOPIC = "/oGaca/surus"
MAVI = "#388bfd"

# Sirali baslatmada topic beklerken kopruden okunabilen olculer
KOPRU_HZ = {
    "/mavros/imu/data": "imu_hz",
    "/mavros/global_position/raw/fix": "gps_hz",
    "/lio_sam/mapping/odometry": "lio_hz",
}


class Arayuz:
    def __init__(self, kok):
        self.kok = kok
        self.kok.title("MERVE - Baslatma Arayuzu")
        self.kok.configure(bg=ARKA)
        self.kok.geometry("1360x820")
        self.kok.minsize(1100, 700)

        self.yonetici = surec.Yonetici()
        self.tele = Telemetri().baslat()

        self.satirlar = {}          # anahtar -> (kart, durum etiketi, sure etiketi)
        self.secili = "arayuz"      # konsolda gosterilen kaynak
        self.arayuz_gunlugu = []
        self.son_uretim = -1
        self.sirali_calisiyor = False
        self.onay_olayi = threading.Event()
        self._onay_sonucu = False
        self.onay_bekleyen = None    # onay dugmesi gosterilen adimin anahtari
        self._kapaniyor = False
        self.dif_acik = False

        self.baslik_font = tkfont.Font(family="DejaVu Sans", size=13, weight="bold")
        self.ad_font = tkfont.Font(family="DejaVu Sans", size=10, weight="bold")
        self.kucuk_font = tkfont.Font(family="DejaVu Sans", size=8)
        self.mono_font = tkfont.Font(family="DejaVu Sans Mono", size=8)
        self.dev_font = tkfont.Font(family="DejaVu Sans", size=26, weight="bold")
        self.orta_font = tkfont.Font(family="DejaVu Sans Mono", size=10)

        self._ust_bar()
        govde = tk.Frame(self.kok, bg=ARKA)
        govde.pack(fill="both", expand=True, padx=12, pady=6)
        self._sol_panel(govde)
        self._sag_panel(govde)

        self.kok.protocol("WM_DELETE_WINDOW", self._kapat)
        self.kok.bind("<Escape>", lambda e: self._kapat())

        # Arayuz X/ESC disinda bir sekilde kapanirsa da (SIGTERM, terminalde
        # Ctrl+C, cokme...) alt surecler yetim kalmasin diye ayni "her seyi
        # oldur" yolu buraya da baglaniyor.
        atexit.register(self._zorla_kapat)
        for sinyal in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
            try:
                signal.signal(sinyal, self._sinyal_ile_kapat)
            except Exception:
                pass

        self._tik()

    # ------------------------------------------------------------------ UI
    def _ust_bar(self):
        cerceve = tk.Frame(self.kok, bg=ARKA)
        cerceve.pack(fill="x", padx=14, pady=(10, 0))

        tk.Label(cerceve, text="MERVE Baslatma Arayuzu", bg=ARKA, fg=YAZI,
                 font=self.baslik_font).pack(side="left")

        tk.Button(cerceve, text="TUMUNU DURDUR", command=self.tumunu_durdur,
                  bg=KIRMIZI, fg="white", relief="flat", padx=12, pady=4,
                  font=self.ad_font, activebackground="#c9302c").pack(side="right")
        self.dif_btn = tk.Button(cerceve, text="DIFERANSIYEL: KAPALI",
                                 command=self.diferansiyel_degistir, bg=KART,
                                 fg=YAZI, relief="flat", padx=12, pady=4,
                                 font=self.ad_font, activebackground=SECILI)
        self.dif_btn.pack(side="right", padx=8)
        self.sirali_btn = tk.Button(cerceve, text=f"SIRAYLA BASLAT (1-{len(ADIMLAR)})",
                                    command=self.sirayla_baslat, bg=YESIL,
                                    fg="white", relief="flat", padx=12, pady=4,
                                    font=self.ad_font, activebackground="#2ea043")
        self.sirali_btn.pack(side="right", padx=8)

        tk.Label(self.kok,
                 text=("Adimlar arka planda calisir (terminal acilmaz). "
                       "Ciktisini gormek icin adima tikla."),
                 bg=ARKA, fg=SOLUK, font=self.kucuk_font,
                 anchor="w").pack(fill="x", padx=16, pady=(2, 0))

    # ---------------------------------------------------------- sol panel
    def _sol_panel(self, ust):
        sol = tk.Frame(ust, bg=ARKA, width=380)
        sol.pack(side="left", fill="y", padx=(0, 10))
        sol.pack_propagate(False)

        tk.Label(sol, text="CANLI KONUM", bg=ARKA, fg=MAVI, font=self.ad_font,
                 anchor="w").pack(fill="x")
        self.harita = Harita(sol, genislik=376, yukseklik=280)
        self.harita.pack(fill="x", pady=(2, 4))

        # --- duran harita secimi (QGIS acilmaz, sadece arka plan degisir) ---
        secim = tk.Frame(sol, bg=ARKA)
        secim.pack(fill="x", pady=(0, 6))
        self.harita_dugmeleri = {}
        for h in HARITALAR:
            d = tk.Button(secim, text=h["ad"], relief="flat", padx=6, pady=3,
                          font=self.kucuk_font,
                          command=lambda x=h: self.harita_sec(x))
            d.pack(side="left", fill="x", expand=True, padx=1)
            self.harita_dugmeleri[h["anahtar"]] = d

        # --- IMU Hz (buyuk) ---
        imu_kart = tk.Frame(sol, bg=KART)
        imu_kart.pack(fill="x", pady=(0, 6))
        tk.Label(imu_kart, text="IMU  /mavros/imu/data", bg=KART, fg=SOLUK,
                 font=self.kucuk_font, anchor="w").pack(fill="x", padx=10, pady=(6, 0))
        satir = tk.Frame(imu_kart, bg=KART)
        satir.pack(fill="x", padx=10, pady=(0, 8))
        self.imu_hz_lbl = tk.Label(satir, text="--", bg=KART, fg=SOLUK,
                                   font=self.dev_font)
        self.imu_hz_lbl.pack(side="left")
        tk.Label(satir, text="Hz", bg=KART, fg=SOLUK,
                 font=self.ad_font).pack(side="left", padx=(6, 0), pady=(10, 0))
        self.imu_not_lbl = tk.Label(satir, text="", bg=KART, fg=SARI,
                                    font=self.kucuk_font)
        self.imu_not_lbl.pack(side="right", pady=(12, 0))

        # --- telemetri alanlari ---
        self.alanlar = {}
        tel = tk.Frame(sol, bg=KART)
        tel.pack(fill="both", expand=True)
        for anahtar, etiket in (("konum", "Konum"),
                                ("fix", "GPS fix"),
                                ("gps_hz", "GPS Hz"),
                                ("hiz", "Hiz"),
                                ("yon", "Yon (LIO)"),
                                ("cog", "Gidis yonu (COG)"),
                                ("lio_hz", "LIO-SAM Hz"),
                                ("merve", "Nav2 komutu"),
                                ("direksiyon", "Direksiyon"),
                                ("kacinma", "Kacinma durumu"),
                                ("guvenlik", "Ek guvenlik (LiDAR)"),
                                ("kopru", "Kopru")):
            r = tk.Frame(tel, bg=KART)
            r.pack(fill="x", padx=10, pady=1)
            tk.Label(r, text=etiket, bg=KART, fg=SOLUK, font=self.kucuk_font,
                     width=16, anchor="w").pack(side="left")
            deger = tk.Label(r, text="-", bg=KART, fg=YAZI, font=self.orta_font,
                             anchor="w")
            deger.pack(side="left", fill="x", expand=True)
            self.alanlar[anahtar] = deger

        alt = tk.Frame(sol, bg=ARKA)
        alt.pack(fill="x", pady=(6, 0))
        tk.Button(alt, text="Izi temizle", command=self.harita.izi_temizle,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left")
        tk.Button(alt, text="Bos ROS terminali", command=self.bos_terminal,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left", padx=6)

    # ---------------------------------------------------------- sag panel
    def _sag_panel(self, ust):
        sag = tk.Frame(ust, bg=ARKA)
        sag.pack(side="left", fill="both", expand=True)

        tk.Label(sag, text="BASLATMA SIRASI", bg=ARKA, fg=MAVI,
                 font=self.ad_font, anchor="w").pack(fill="x")
        for adim in ADIMLAR:
            self._adim_satiri(sag, adim)

        tk.Label(sag, text="EK ARACLAR (sirali baslatmaya dahil degil)", bg=ARKA,
                 fg=MAVI, font=self.ad_font, anchor="w").pack(fill="x", pady=(10, 0))
        for adim in EK_ADIMLAR:
            self._adim_satiri(sag, adim)

        tk.Label(sag, text="EK GUVENLIK", bg=ARKA, fg=MAVI, font=self.ad_font,
                 anchor="w").pack(fill="x", pady=(10, 0))
        for adim in EK_GUVENLIK_ADIMLAR:
            self._adim_satiri(sag, adim)

        # --- konsol ---
        baslik = tk.Frame(sag, bg=ARKA)
        baslik.pack(fill="x", pady=(12, 2))
        self.konsol_baslik = tk.Label(baslik, text="CIKTI: arayuz gunlugu",
                                      bg=ARKA, fg=MAVI, font=self.ad_font,
                                      anchor="w")
        self.konsol_baslik.pack(side="left")
        tk.Button(baslik, text="Arayuz gunlugu",
                  command=lambda: self.sec("arayuz"), bg="#333", fg=YAZI,
                  relief="flat", padx=8, font=self.kucuk_font).pack(side="right")
        self.otomatik_kaydir = tk.BooleanVar(value=True)
        tk.Checkbutton(baslik, text="oto kaydir", variable=self.otomatik_kaydir,
                       bg=ARKA, fg=SOLUK, selectcolor=ARKA, relief="flat",
                       font=self.kucuk_font, activebackground=ARKA,
                       activeforeground=YAZI).pack(side="right", padx=8)

        kutu = tk.Frame(sag, bg=ARKA)
        kutu.pack(fill="both", expand=True)
        kaydirma = tk.Scrollbar(kutu)
        kaydirma.pack(side="right", fill="y")
        self.konsol = tk.Text(kutu, bg="#0d0d0d", fg=YAZI, font=self.mono_font,
                              relief="flat", insertbackground=YAZI, wrap="none",
                              yscrollcommand=kaydirma.set)
        self.konsol.pack(side="left", fill="both", expand=True)
        kaydirma.config(command=self.konsol.yview)

    def _adim_satiri(self, ust, adim):
        kart = tk.Frame(ust, bg=KART)
        kart.pack(fill="x", pady=2)

        durum = tk.Label(kart, text="●", bg=KART, fg=SOLUK, font=self.ad_font,
                         width=2)
        durum.pack(side="left", padx=(8, 2))

        orta = tk.Frame(kart, bg=KART)
        orta.pack(side="left", fill="x", expand=True, pady=5)
        ad = tk.Label(orta, text=adim["ad"], bg=KART, fg=YAZI, font=self.ad_font,
                      anchor="w")
        ad.pack(fill="x")
        notlar = None
        if adim["not"]:
            notlar = tk.Label(orta, text=adim["not"], bg=KART, fg=SARI,
                              font=self.kucuk_font, anchor="w", wraplength=560,
                              justify="left")
            notlar.pack(fill="x")

        sure_lbl = tk.Label(kart, text="", bg=KART, fg=SOLUK,
                            font=self.kucuk_font, width=8)
        sure_lbl.pack(side="right", padx=(0, 6))
        durdur_btn = tk.Button(kart, text="Durdur", command=lambda a=adim: self.durdur(a),
                               bg="#4a3030", fg=YAZI, relief="flat", padx=8,
                               font=self.kucuk_font)
        durdur_btn.pack(side="right", padx=4)
        baslat_btn = tk.Button(kart, text="Baslat", command=lambda a=adim: self.baslat(a),
                               bg="#30443a", fg=YAZI, relief="flat", padx=10,
                               font=self.kucuk_font)
        baslat_btn.pack(side="right", padx=4)
        # sirali akista bu adimdan sonrasina gecmek icin onay gerekiyorsa
        # gosterilir; normalde gizli.
        onay_btn = tk.Button(kart, text="ONAY: devam et",
                             command=lambda a=adim: self._onayla_adim(a["anahtar"]),
                             bg=MAVI, fg="white", relief="flat", padx=10,
                             font=self.kucuk_font)

        # satira tiklayinca ciktisi konsola gelir
        for w in (kart, orta, ad, durum, sure_lbl, notlar):
            if w is not None:
                w.bind("<Button-1>", lambda e, a=adim: self.sec(a["anahtar"]))

        self.satirlar[adim["anahtar"]] = {
            "kart": kart, "durum": durum, "sure": sure_lbl,
            "baslat": baslat_btn, "durdur": durdur_btn, "onay": onay_btn,
            "parcalar": [w for w in (kart, orta, ad, durum, sure_lbl, notlar)
                         if w is not None],
        }

    # -------------------------------------------------------------- islem
    def yaz(self, mesaj):
        self.arayuz_gunlugu.append(f"[{time.strftime('%H:%M:%S')}] {mesaj}")
        del self.arayuz_gunlugu[:-2000]
        if self.secili == "arayuz":
            self.son_uretim = -1

    def sec(self, anahtar):
        self.secili = anahtar
        self.son_uretim = -1
        if anahtar == "arayuz":
            self.konsol_baslik.configure(text="CIKTI: arayuz gunlugu")
        else:
            self.konsol_baslik.configure(
                text=f"CIKTI: {adim_bul(anahtar)['ad']}")
        for k, s in self.satirlar.items():
            renk = SECILI if k == anahtar else KART
            for w in s["parcalar"]:
                try:
                    w.configure(bg=renk)
                except tk.TclError:
                    pass
        self._konsolu_tazele()

    def baslat(self, adim):
        if self.yonetici.calisiyor_mu(adim["anahtar"]):
            self.yaz(f"{adim['ad']} zaten calisiyor.")
            return
        uyari = adim.get("uyari")
        if uyari and not messagebox.askyesno(adim["ad"], uyari, icon="warning"):
            self.yaz(f"iptal edildi -> {adim['ad']}")
            return
        self.yonetici.baslat(adim)
        self.yaz(f"BASLATILDI -> {adim['ad']}")
        self.sec(adim["anahtar"])

        # GPS otonom surus baslayinca surus koprusu de otomatik acilsin.
        if adim["anahtar"] == "gps":
            kopru = adim_bul("kopru")
            if not self.yonetici.calisiyor_mu(kopru["anahtar"]):
                self.yonetici.baslat(kopru)
                self.yaz(f"OTOMATIK BASLATILDI -> {kopru['ad']}")

    def durdur(self, adim):
        if not self.yonetici.calisiyor_mu(adim["anahtar"]):
            return
        self.yaz(f"durduruluyor -> {adim['ad']}")
        threading.Thread(
            target=lambda: (self.yonetici.durdur(adim),
                            self.yaz(f"DURDURULDU -> {adim['ad']}")),
            daemon=True).start()

    def diferansiyel_degistir(self):
        self.dif_acik = not self.dif_acik
        yuk = "DF1" if self.dif_acik else "DF0"
        threading.Thread(target=self._mqtt_gonder, args=(yuk,), daemon=True).start()
        self.dif_btn.config(
            text=f"DIFERANSIYEL: {'ACIK' if self.dif_acik else 'KAPALI'}",
            bg=YESIL if self.dif_acik else KART,
        )
        self.yaz(f"Diferansiyel {'ACILDI' if self.dif_acik else 'KAPATILDI'} ({yuk})")

    def _mqtt_gonder(self, yuk):
        try:
            istemci = mqtt.Client()
            istemci.connect(MQTT_BROKER, MQTT_PORT, keepalive=5)
            istemci.publish(MQTT_SURUS_TOPIC, yuk)
            istemci.disconnect()
        except Exception as exc:
            self.yaz(f"MQTT gonderilemedi ({yuk}): {exc}")

    def tumunu_durdur(self):
        self.sirali_calisiyor = False
        self.onay_olayi.set()
        self.yaz("Tum adimlar durduruluyor...")
        threading.Thread(target=self._hepsini_durdur_is, daemon=True).start()

    def _hepsini_durdur_is(self):
        for adim in reversed(TUM_ADIMLAR):
            if self.yonetici.calisiyor_mu(adim["anahtar"]):
                self.yonetici.durdur(adim)
                self.yaz(f"  durduruldu: {adim['ad']}")
        self.yaz("Hepsi durduruldu.")

    def onayla(self):
        self.onay_olayi.set()

    def harita_sec(self, harita):
        """Sol paneldeki duran haritayi degistirir (QGIS acilmaz)."""
        nokta = self.harita.harita_yukle(harita)
        for anahtar, dugme in self.harita_dugmeleri.items():
            aktif = anahtar == harita["anahtar"]
            dugme.configure(bg=MAVI if aktif else "#333",
                            fg="white" if aktif else YAZI)
        if nokta:
            self.yaz(f"Harita: {harita['ad']} ({nokta} nokta) "
                     f"- {os.path.basename(harita['rota'])}")
        else:
            self.yaz(f"UYARI: {harita['ad']} rotasi okunamadi "
                     f"({harita['rota']}).")

    def bos_terminal(self):
        surec.terminal_ac({"anahtar": "bos", "ad": "MERVE ROS terminali",
                           "komut": "echo 'Ortam hazir.'", "dizin": MERVE_DIZIN})

    # ------------------------------------------------------- sirali akis
    def sirayla_baslat(self):
        if self.sirali_calisiyor:
            self.yaz("Sirali baslatma zaten suruyor.")
            return
        self.sirali_calisiyor = True
        self.sirali_btn.configure(state="disabled", text="BASLATILIYOR...")
        self.sec("arayuz")
        threading.Thread(target=self._sirali_is, daemon=True).start()

    def _sirali_is(self):
        try:
            for adim in ADIMLAR:
                if not self.sirali_calisiyor:
                    self.yaz("Sirali baslatma iptal edildi.")
                    return

                if self.yonetici.calisiyor_mu(adim["anahtar"]):
                    self.yaz(f"ATLANDI (zaten calisiyor) -> {adim['ad']}")
                else:
                    self.yonetici.baslat(adim)
                    self.yaz(f"BASLATILDI -> {adim['ad']}")
                    time.sleep(1.5)

                hedef = adim.get("topic") or adim.get("hazir_metin")
                if hedef:
                    self.yaz(f"  bekleniyor: {hedef} (en fazla {adim['sure']} sn)")
                    if self._hazir_bekle(adim):
                        self.yaz(f"  HAZIR -> {adim['ad']}")
                    else:
                        if not self.sirali_calisiyor:
                            return
                        self.yaz(f"  UYARI: {adim['ad']} hazir isareti vermedi.")
                        if not self._onay_bekle(
                                f"{adim['ad']}\n\n'{hedef}' beklendi ama gelmedi.\n"
                                "Ciktisini kontrol et (satira tikla).\n\n"
                                "Yine de devam edilsin mi?"):
                            return

                if adim["elle"]:
                    if not self._onay_dugme_bekle(adim):
                        self.yaz(f"Sirali baslatma durduruldu -> {adim['ad']} "
                                 "sonrasi onaylanmadi.")
                        return

            self.yaz("Sirali baslatma tamamlandi. GPS'i 'Baslat' ile calistirabilirsin.")
        finally:
            self.sirali_calisiyor = False
            self.kok.after(0, lambda: self.sirali_btn.configure(
                state="normal", text=f"SIRAYLA BASLAT (1-{len(ADIMLAR)})"))

    def _hazir_bekle(self, adim):
        """Adim hazir mi? Sirasiyla: kopru Hz -> cikti metni -> ros2 topic echo."""
        topic = adim.get("topic")
        metin = adim.get("hazir_metin")
        olcu = KOPRU_HZ.get(topic)
        bitis = time.time() + max(adim["sure"], 5)
        s = self.yonetici.al(adim)

        while time.time() < bitis and self.sirali_calisiyor:
            if not s.calisiyor():
                self.yaz(f"  HATA: {adim['ad']} sureci beklenmedik sekilde bitti "
                         f"(cikis kodu {s.bitis_kodu}).")
                return False
            if metin:
                satirlar, _ = s.cikti(son=4000)
                if any(metin in x for x in satirlar):
                    return True
            if olcu:
                if (self.tele.durum.get(olcu) or 0) > 0:
                    return True
            elif topic:
                if surec.topic_var_mi(topic, sure=2.0):
                    return True
                # Veri gelmiyor ama yayinci ayaktaysa (latched topic'ler,
                # henuz veri uretmemis dugumler) bunu ayrica soruyoruz.
                if surec.topic_yayincisi_var_mi(topic, sure=4.0):
                    self.yaz(f"  not: {topic} yayincisi var ama veri akmiyor "
                             f"(kaynak baglantisini kontrol et).")
                    return True
            time.sleep(0.5)
        return False

    def _onay_dugme_bekle(self, adim):
        """Sirali akista bu adimin ONAY dugmesine basilana kadar bekler.

        Popup sormaz: sadece bu adimin satirinda ONAY dugmesi belirir,
        diger tum adimlarin Baslat/Durdur dugmeleri o sirada pasif olur."""
        anahtar = adim["anahtar"]
        self.onay_olayi.clear()
        self._onay_sonucu = False
        self.yaz(f"  >> {adim['ad']} icin ONAY bekleniyor "
                 "(satirdaki ONAY dugmesine bas)...")
        self.kok.after(0, lambda: self._onay_modu(anahtar, True))
        self.onay_olayi.wait()
        self.kok.after(0, lambda: self._onay_modu(anahtar, False))
        return self.sirali_calisiyor and self._onay_sonucu

    def _onay_modu(self, anahtar, acik):
        """anahtar'in ONAY dugmesini gosterir/gizler; digerlerini kilitler."""
        self.onay_bekleyen = anahtar if acik else None
        for k, s in self.satirlar.items():
            if k == anahtar:
                if acik:
                    s["onay"].pack(side="right", padx=4)
                else:
                    s["onay"].pack_forget()
            else:
                durum = "disabled" if acik else "normal"
                s["baslat"].configure(state=durum)
                s["durdur"].configure(state=durum)

    def _onayla_adim(self, anahtar):
        if self.onay_bekleyen != anahtar:
            return
        self._onay_sonucu = True
        self.onay_olayi.set()

    def _onay_bekle(self, mesaj):
        self.onay_olayi.clear()
        self.yaz("  >> onay bekleniyor...")
        self.kok.after(0, lambda: self._onay_penceresi(mesaj))
        self.onay_olayi.wait()
        return self.sirali_calisiyor and self._onay_sonucu

    def _onay_penceresi(self, mesaj):
        self._onay_sonucu = messagebox.askyesno("Onay bekleniyor", mesaj)
        if not self._onay_sonucu:
            self.sirali_calisiyor = False
        self.onay_olayi.set()

    # -------------------------------------------------------------- dongu
    def _tik(self):
        self._durumlari_tazele()
        self._telemetri_tazele()
        self._konsolu_tazele()
        self.kok.after(400, self._tik)

    def _durumlari_tazele(self):
        for adim in TUM_ADIMLAR:
            s = self.yonetici.surecler.get(adim["anahtar"])
            satir = self.satirlar[adim["anahtar"]]
            if s is None:
                satir["durum"].configure(fg=SOLUK)
                satir["sure"].configure(text="")
            elif s.calisiyor():
                satir["durum"].configure(fg=YESIL)
                satir["sure"].configure(text=self._sure_metni(s.sure()))
            elif s.bitis_kodu in (0, None):
                satir["durum"].configure(fg=SOLUK)
                satir["sure"].configure(text="bitti")
            else:
                satir["durum"].configure(fg=KIRMIZI)
                satir["sure"].configure(text=f"hata {s.bitis_kodu}")

    @staticmethod
    def _sure_metni(saniye):
        dk, sn = divmod(int(saniye), 60)
        return f"{dk:d}:{sn:02d}"

    def _telemetri_tazele(self):
        d = self.tele.durum

        imu = d.get("imu_hz")
        if not d:
            self.imu_hz_lbl.configure(text="--", fg=SOLUK)
            self.imu_not_lbl.configure(text="veri yok")
        elif imu and imu > 0:
            renk = YESIL if imu >= 80 else (SARI if imu >= 20 else KIRMIZI)
            self.imu_hz_lbl.configure(text=f"{imu:.0f}", fg=renk)
            self.imu_not_lbl.configure(
                text="" if imu >= 80 else "beklenen ~125 Hz",
                fg=SARI if imu < 80 else SOLUK)
        else:
            self.imu_hz_lbl.configure(text="0", fg=KIRMIZI)
            self.imu_not_lbl.configure(text="MAVROS calismiyor mu?", fg=KIRMIZI)

        lat, lon = d.get("lat"), d.get("lon")
        self.harita.guncelle(lat, lon, d.get("yon") if d.get("yon") is not None
                             else d.get("cog"))
        self.harita.nav2_gps_guncelle(d.get("stable_gps", []), d.get("stable_gps_id"),
                                      d.get("escape_gps", []), d.get("escape_gps_id"))

        if lat is not None and lon is not None:
            self.alanlar["konum"].configure(text=f"{lat:.7f}, {lon:.7f}", fg=YAZI)
        else:
            self.alanlar["konum"].configure(text="-", fg=SOLUK)

        fix_adlari = {0: "fix yok", 1: "fix yok", 2: "2D", 3: "3D",
                      4: "DGPS", 5: "RTK float", 6: "RTK fixed"}
        ft = d.get("fix_type")
        fix_metni = fix_adlari.get(ft, "?" if ft is None else str(ft))
        if d.get("uydu") is not None:
            fix_metni += f"  ({d['uydu']} uydu)"
        if d.get("sigma") is not None:
            fix_metni += f"  +-{d['sigma']:.2f} m"
        self.alanlar["fix"].configure(
            text=fix_metni if d else "-",
            fg=YESIL if d.get("fix_var") else (SARI if d else SOLUK))

        self._hz_alani("gps_hz", d.get("gps_hz"), iyi=3.0)
        self._hz_alani("lio_hz", d.get("lio_hz"), iyi=5.0)

        hiz = d.get("hiz")
        self.alanlar["hiz"].configure(
            text=f"{hiz:.2f} m/s" if hiz is not None else "-",
            fg=YAZI if d else SOLUK)

        yon = d.get("yon")
        self.alanlar["yon"].configure(
            text=f"{yon:.1f}°" if yon is not None else "LIO-SAM yok",
            fg=YAZI if yon is not None else SARI)

        cog = d.get("cog")
        self.alanlar["cog"].configure(
            text=f"{cog:.1f}°" if cog is not None else "durgun / yok",
            fg=YAZI if cog is not None else SOLUK)

        # --- Nav2 surus komutu (/merve) ve engelden kacinma ---
        m = d.get("merve")
        if m:
            self.alanlar["merve"].configure(
                text=f"{m['durum']} {m['yon']} {m['hiz']:.2f} m/s",
                fg=YESIL if m["durum"] == "ACTIVE" else SARI)
            self.alanlar["direksiyon"].configure(
                text=f"{m['direksiyon']} {abs(m['aci']):.1f}°"
                     + ("" if m["gecerli"] else "  (ackermann X)"),
                fg=YAZI if m["gecerli"] else KIRMIZI)
        else:
            self.alanlar["merve"].configure(
                text="/merve yok" if d else "-", fg=SOLUK)
            self.alanlar["direksiyon"].configure(text="-", fg=SOLUK)

        kacinma = d.get("kacinma")
        if kacinma:
            renk = {"NORMAL": YESIL, "COOLDOWN": YESIL, "NAVIGATING": SARI,
                    "PLANNING": SARI, "STOPPING": SARI,
                    "BLOCKED": KIRMIZI}.get(kacinma, YAZI)
            metin = {"STOPPING": "DURULUYOR (engel algilandi)",
                     "PLANNING": "ROTA IŞLENIYOR...",
                     "NAVIGATING": "KAÇINMA MANEVRASI",
                     "BLOCKED": "ENGELLENDI - arac duruyor",
                     "NORMAL": "normal seyir",
                     "COOLDOWN": "normal seyir"}.get(kacinma, kacinma)
            self.alanlar["kacinma"].configure(text=metin, fg=renk)
        else:
            self.alanlar["kacinma"].configure(
                text="supervizor yok" if d else "-", fg=SOLUK)

        guvenlik = d.get("guvenlik")
        if guvenlik:
            durum = guvenlik.get("durum")
            mesafe = guvenlik.get("mesafe")
            renk = {"TEMIZ": YESIL, "ENGEL": KIRMIZI,
                    "VERI_YOK": SARI}.get(durum, YAZI)
            metin = {"TEMIZ": "yol acik",
                     "ENGEL": "ENGEL - DURULUYOR",
                     "VERI_YOK": "LIDAR VERI YOK - dur"}.get(durum, durum or "-")
            if mesafe is not None:
                metin += f"  ({mesafe:.2f} m)"
            self.alanlar["guvenlik"].configure(text=metin, fg=renk)
        else:
            self.alanlar["guvenlik"].configure(
                text="guvenlik_kapisi yok" if d else "-", fg=SOLUK)
        self.harita.lidar_guncelle(d.get("lidar", []), guvenlik)

        if self.tele.hata:
            self.alanlar["kopru"].configure(text=self.tele.hata[:40], fg=KIRMIZI)
        elif self.tele.bagli:
            self.alanlar["kopru"].configure(text="bagli", fg=YESIL)
        else:
            self.alanlar["kopru"].configure(text="baglaniyor...", fg=SARI)

    def _hz_alani(self, anahtar, deger, iyi):
        if deger is None:
            self.alanlar[anahtar].configure(text="-", fg=SOLUK)
        elif deger <= 0:
            self.alanlar[anahtar].configure(text="0 Hz", fg=KIRMIZI)
        else:
            self.alanlar[anahtar].configure(
                text=f"{deger:.1f} Hz", fg=YESIL if deger >= iyi else SARI)

    def _konsolu_tazele(self):
        if self.secili == "arayuz":
            satirlar = self.arayuz_gunlugu[-400:]
            uretim = len(self.arayuz_gunlugu)
        else:
            s = self.yonetici.surecler.get(self.secili)
            if s is None:
                satirlar, uretim = ["(bu adim henuz baslatilmadi)"], 0
            else:
                satirlar, uretim = s.cikti(son=400)
        if uretim == self.son_uretim:
            return
        self.son_uretim = uretim
        self.konsol.delete("1.0", "end")
        self.konsol.insert("1.0", "\n".join(satirlar))
        if self.otomatik_kaydir.get():
            self.konsol.see("end")

    def _kapat(self):
        calisan = [a for a in TUM_ADIMLAR if self.yonetici.calisiyor_mu(a["anahtar"])]
        if calisan:
            if not messagebox.askyesno(
                    "Cikis",
                    f"{len(calisan)} adim calisiyor. Arayuz kapaninca "
                    "HEPSI DURDURULACAK.\n\nCikilsin mi?"):
                return
        self._zorla_kapat()

    def _sinyal_ile_kapat(self, signum, frame):
        """Arayuz disaridan bir sinyalle (SIGTERM/SIGINT/SIGHUP) kapatilirsa
        onay sormadan direkt tum surecleri oldurup cikar."""
        self._zorla_kapat()
        sys.exit(0)

    def _zorla_kapat(self):
        """Tek 'her seyi kapat' noktasi: X, ESC, dis sinyal veya atexit -
        hepsi buraya duser. Birden fazla cagrilsa da guvenli (idempotent)."""
        if self._kapaniyor:
            return
        self._kapaniyor = True
        self.sirali_calisiyor = False
        self.onay_olayi.set()
        self.yonetici.hepsini_oldur()
        try:
            self.tele.kapat()
        except Exception:
            pass
        try:
            self.kok.destroy()
        except Exception:
            pass


def main():
    kok = tk.Tk()
    uygulama = Arayuz(kok)
    uygulama.yaz("Arayuz hazir. Adimlar arka planda calisir, terminal acilmaz.")
    uygulama.yaz("Sira: MAVROS -> RSLidar -> LIO-SAM -> laserscan -> octomap "
                 "-> Nav2 -> RViz2, sonra GPS.")
    uygulama.harita_sec(HARITALAR[0])
    uygulama.sec("arayuz")
    kok.mainloop()


if __name__ == "__main__":
    main()
