#!/usr/bin/env python3
"""OGACA baslatma arayuzu.

- OGACA.txt'teki adimlari DOGRU SIRAYLA, ARKA PLANDA (gizli) baslatir.
  Terminal penceresi acilmaz; her adimin ciktisi arayuzden izlenir
  (adima tikla -> alttaki konsolda canli cikti).
- Sol panelde: canli GPS haritasi (rota + pist + anlik konum) ve telemetri;
  IMU Hz surekli olculur.

Calistirma:  ~/OGACA/arayuz/baslat.sh
"""

import atexit
import csv
import json
import math
import os
import signal
import sys
import threading
import time
import tkinter as tk
from tkinter import font as tkfont
from tkinter import filedialog
from tkinter import messagebox
from tkinter import simpledialog

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import paho.mqtt.client as mqtt
from PIL import Image, ImageTk

import surec
from adimlar import (ADIMLAR, EK_ADIMLAR, GPS_DIZIN, HARITALAR,
                     OGACA_DIZIN, TUM_ADIMLAR, adim_bul, harita_bul)
from harita import AKSIYON_KISA_AD, Harita
from telemetri import Telemetri

try:
    from bluetooth_sunucu import BluetoothSunucusu
except Exception as _bt_hata:
    BluetoothSunucusu = None
    print(f"[UYARI] bluetooth_sunucu yuklenemedi ({_bt_hata}); telefon "
          "Bluetooth ile BASLA/DUR gonderemeyecek. "
          "Kontrol: python3-dbus ve python3-gi kurulu mu?")

from tcp_sunucu import TcpSunucusu, yerel_ipler

ZED_GORUNTU_DOSYASI = os.path.join(GPS_DIZIN, "logs", "engel_zed_goruntu.jpg")
ZED_GORUNTU_BAYAT_S = 3.0
# engel_zed_gozlemci.py goruntuyu zaten bu boyuta kucultup yaziyor
# (GORUNTU_GENISLIK/YUKSEKLIK) - burada tekrar ayni boyuta getirmek
# neredeyse bedava, PIL'e her seferinde buyuk JPEG cozdurmekten kasmayi
# onlemek icin boyutlar iki dosyada da esit tutulmali.
ZED_GORUNTU_GENISLIK = 480
ZED_GORUNTU_YUKSEKLIK = 270

# engel_zed_gozlemci.py'nin (tabela akisi - yaya_gecidi/engel_tabelasi/
# trafik isigi) en son okudugu tabelayi yazdigi durum dosyasi. Bu panel
# ESKIDEN "SERIT ZED GORUNTUSU" idi (serit_zed_gozlemci.py canli goruntusu)
# - serit degil tabela gosterilecek diye o slot bununla DEGISTIRILDI.
TABELA_DURUM_DOSYASI = os.path.join(GPS_DIZIN, "logs", "tabela_durum.txt")
TABELA_DURUM_BAYAT_S = 60.0
TABELA_PANEL_GENISLIK = 480
TABELA_PANEL_YUKSEKLIK = 270

# zed_tabela.py bu makinede ELLE calistirilirsa (EK ARAÇLAR) kendi ZED
# karesini buraya yazar - ESKIDEN cv2.imshow ile AYRI PENCERE aciyordu,
# artik ENGEL ZED GORUNTUSU ile AYNI yontemle (goruntu dosyasi + bu panel)
# arayuze gomulu gosteriliyor.
TABELA_ZED_GORUNTU_DOSYASI = os.path.join(GPS_DIZIN, "logs", "tabela_zed_goruntu.jpg")
TABELA_ZED_GORUNTU_BAYAT_S = 3.0

# qwen/izleyici.py'nin her saniye ekledigi GOLGE karar kaydi (bkz. o dosyanin
# basindaki aciklama - araca HICBIR SEY GONDERMEZ, sadece gozlem/egitim
# icin loglar). Buradaki panel sadece en son satiri gosterir.
QWEN_KARAR_DOSYASI = os.path.join(OGACA_DIZIN, "qwen", "karar_loglari.jsonl")
QWEN_KARAR_BAYAT_S = 5.0

# gps/main.py'nin ayri "Arac ve Rota" penceresinden (BASLAMAK ICIN TUSA BAS/
# ESC onay kapisi HALA o ayri pencerede - burada DEGISTIRILMEDI) surus
# basladiktan SONRAKI canli HUD'un aynasi. gps/main.py rota_hud_yaz() ile
# buraya yazar.
ROTA_HUD_DOSYASI = os.path.join(GPS_DIZIN, "logs", "rota_hud.jpg")
ROTA_HUD_BAYAT_S = 3.0
ROTA_HUD_GENISLIK = 480
ROTA_HUD_YUKSEKLIK = 360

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
MQTT_UZAKTAN_AKTIF_TOPIC = "/oGaca/uzaktan/aktif"
MQTT_UZAKTAN_KOMUT_TOPIC = "/oGaca/uzaktan/komut"
MAVI = "#388bfd"

# Telefon 1..PARK_SAYISI arasi bir rakam gonderince SON DURAK (park yeri)
# degisir (bkz. Arayuz._hedef_degistir) - kac tane gercek park rotasi VARSA
# (gps/rotalar/--rota--parkN1.csv) o kadar olmali, sadece bunu degistirmek
# yeterli.
PARK_SAYISI = 6

# Arayuz her ACILISTA gps_log.csv'yi bu dosyanin icerigiyle SIFIRLAR (telefon
# henuz bir sey gondermemis olsa bile bilinen/istenen bir varsayilan rotayla
# baslansin diye) - bkz. Arayuz._varsayilan_rota_uygula, main().
VARSAYILAN_ROTA_DOSYASI = "İlkGun.csv"

# Sirali baslatmada topic beklerken kopruden okunabilen olculer
KOPRU_HZ = {
    "/mavros/imu/data": "imu_hz",
    "/mavros/global_position/raw/fix": "gps_hz",
    "/lio_sam/mapping/odometry": "lio_hz",
}


def _rota_csv_oku(yol):
    """CSV'den [(lat, lon), ...] okur - gps/tabela_rota_degistirici.py'deki
    _rota_oku ile AYNI mantik (hem 'lat,lon' hem 'timestamp,lat,lon,...'
    basliklarini destekler)."""
    with open(yol, newline="", encoding="utf-8") as f:
        okuyucu = csv.DictReader(f)
        return [(float(r["lat"]), float(r["lon"])) for r in okuyucu
                if r.get("lat") and r.get("lon")]


def _rota_en_yakin_index(rota, konum):
    """(index, mesafe_m) - gps/tabela_rota_degistirici.py'deki
    _en_yakin_index ile AYNI (haversine)."""
    lat0, lon0 = konum
    en_iyi_i, en_iyi_d = 0, float("inf")
    for i, (lat, lon) in enumerate(rota):
        dlat, dlon = math.radians(lat - lat0), math.radians(lon - lon0)
        a = (math.sin(dlat / 2) ** 2 + math.cos(math.radians(lat0))
             * math.cos(math.radians(lat)) * math.sin(dlon / 2) ** 2)
        d = 2 * 6371000 * math.asin(math.sqrt(a))
        if d < en_iyi_d:
            en_iyi_d, en_iyi_i = d, i
    return en_iyi_i, en_iyi_d


class Arayuz:
    def __init__(self, kok):
        self.kok = kok
        self.kok.title("OGACA - Baslatma Arayuzu")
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
        self.dif_acik = True  # arac uzerinde hep acik kalsin diye baslangicta ACIK
        self.uzaktan_onay_aktif = False  # KAPALI baslar: arac telefonu dinlemeden gider

        self.bt_sunucu = None
        if BluetoothSunucusu is not None:
            self.bt_sunucu = BluetoothSunucusu(
                mesaj_geldi=self._bt_komut_geldi,
                baglanti_degisti=self._bt_baglanti_degisti,
            ).baslat()
            self.kok.after(2000, self._bt_durum_kontrol)

        self.tcp_sunucu = TcpSunucusu(
            mesaj_geldi=self._bt_komut_geldi,
            baglanti_degisti=self._tcp_baglanti_degisti,
        ).baslat()
        self.kok.after(2000, self._tcp_durum_kontrol)

        self.baslik_font = tkfont.Font(family="DejaVu Sans", size=13, weight="bold")
        self.ad_font = tkfont.Font(family="DejaVu Sans", size=10, weight="bold")
        self.kucuk_font = tkfont.Font(family="DejaVu Sans", size=8)
        self.mono_font = tkfont.Font(family="DejaVu Sans Mono", size=8)
        self.dev_font = tkfont.Font(family="DejaVu Sans", size=26, weight="bold")
        self.orta_font = tkfont.Font(family="DejaVu Sans Mono", size=10)

        self._ust_bar()
        threading.Thread(target=self._mqtt_gonder, args=("DF1",), daemon=True).start()
        threading.Thread(
            target=self._mqtt_gonder, args=("0",),
            kwargs={"topic": MQTT_UZAKTAN_AKTIF_TOPIC, "retain": True},
            daemon=True).start()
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

        tk.Label(cerceve, text="OGACA Baslatma Arayuzu", bg=ARKA, fg=YAZI,
                 font=self.baslik_font).pack(side="left")

        tk.Button(cerceve, text="TUMUNU DURDUR", command=self.tumunu_durdur,
                  bg=KIRMIZI, fg="white", relief="flat", padx=12, pady=4,
                  font=self.ad_font, activebackground="#c9302c").pack(side="right")
        self.dif_btn = tk.Button(cerceve, text="DIFERANSIYEL: ACIK",
                                 command=self.diferansiyel_degistir, bg=YESIL,
                                 fg=YAZI, relief="flat", padx=12, pady=4,
                                 font=self.ad_font, activebackground=SECILI)
        self.dif_btn.pack(side="right", padx=8)
        self.uzaktan_btn = tk.Button(cerceve, text="UZAKTAN ONAY: KAPALI",
                                     command=self.uzaktan_onay_degistir, bg=KART,
                                     fg=YAZI, relief="flat", padx=12, pady=4,
                                     font=self.ad_font, activebackground=SECILI)
        self.uzaktan_btn.pack(side="right", padx=8)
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
        sol = tk.Frame(ust, bg=ARKA, width=650)
        sol.pack(side="left", fill="y", padx=(0, 10))
        sol.pack_propagate(False)

        tk.Label(sol, text="CANLI KONUM", bg=ARKA, fg=MAVI, font=self.ad_font,
                 anchor="w").pack(fill="x")
        self.harita = Harita(sol, genislik=646, yukseklik=520)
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
                                ("ogaca", "Nav2 komutu"),
                                ("direksiyon", "Direksiyon"),
                                ("kacinma", "Kacinma durumu"),
                                ("kopru", "Kopru"),
                                ("tabela", "Tabela"),
                                ("qwen", "Qwen yorumu")):
            r = tk.Frame(tel, bg=KART)
            r.pack(fill="x", padx=10, pady=1)
            tk.Label(r, text=etiket, bg=KART, fg=SOLUK, font=self.kucuk_font,
                     width=16, anchor="w").pack(side="left")
            deger = tk.Label(r, text="-", bg=KART, fg=YAZI, font=self.orta_font,
                             anchor="w")
            deger.pack(side="left", fill="x", expand=True)
            self.alanlar[anahtar] = deger

        self._tabela_durum_mtime = 0.0
        self._tabela_durum_dongusu()

        self._qwen_karar_boyutu = -1
        self._qwen_karar_dongusu()

        alt = tk.Frame(sol, bg=ARKA)
        alt.pack(fill="x", pady=(6, 0))
        tk.Button(alt, text="Izi temizle", command=self.harita.izi_temizle,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left")
        tk.Button(alt, text="Bekleme noktasi ekle", command=self._bekleme_noktasi_baslat,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left", padx=(0, 6))
        tk.Button(alt, text="Bekleme noktasi sil", command=self._bekleme_noktasi_sil_baslat,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left", padx=(0, 6))
        tk.Button(alt, text="Rota olustur", command=self._rota_olustur_baslat,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left", padx=(0, 6))
        tk.Button(alt, text="CSV yukle", command=self._csv_yukle,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left")

        alt2 = tk.Frame(sol, bg=ARKA)
        alt2.pack(fill="x", pady=(4, 0))
        tk.Button(alt2, text="Aksiyon noktasi ekle", command=self._aksiyon_noktasi_baslat,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left", padx=(0, 6))
        tk.Button(alt2, text="Aksiyon noktasi sil", command=self._aksiyon_noktasi_sil_baslat,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left")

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

        tk.Button(sag, text="Teknik Kontrol", command=self._teknik_kontrol_baslat,
                  bg="#333", fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(fill="x", pady=(4, 0))

        self._zed_goruntu_paneli(sag)
        self._tabela_zed_goruntu_paneli(sag)
        self._rota_hud_paneli(sag)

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

    ZED_GORUNTU_YENILEME_MS = 120  # ~8 fps - genel _tik'ten (400ms) ayri, video akici olsun diye

    def _zed_goruntu_paneli(self, ust):
        """engel_zed_gozlemci.py'nin logs/engel_zed_goruntu.jpg'ye yazdigi
        canli ZED goruntusunu gosterir (bkz. _zed_goruntu_dongusu)."""
        tk.Label(ust, text="ENGEL ZED GORUNTUSU", bg=ARKA, fg=MAVI,
                 font=self.ad_font, anchor="w").pack(fill="x", pady=(10, 0))
        kart = tk.Frame(ust, bg=KART)
        kart.pack(fill="x", pady=2)
        # Sabit piksel boyutlu kap: Label'a width/height verilirse (goruntu
        # atanmadan once) Tk bunlari KARAKTER birimi sanip, resim ataninca
        # da o kadar piksele sikistiriyordu - ufacik gorunmenin sebebi
        # buydu. Boyutu Label yerine bu disaridaki Frame'e sabitliyoruz.
        kap = tk.Frame(kart, bg=KART, width=ZED_GORUNTU_GENISLIK,
                       height=ZED_GORUNTU_YUKSEKLIK)
        kap.pack(pady=6)
        kap.pack_propagate(False)
        self.zed_goruntu_lbl = tk.Label(kap, bg=KART, fg=SOLUK,
                                        font=self.kucuk_font, text="goruntu yok")
        self.zed_goruntu_lbl.pack(fill="both", expand=True)
        self._zed_goruntu_mtime = 0.0
        self._zed_foto = None
        self._zed_goruntu_dongusu()

    def _zed_goruntu_dongusu(self):
        self._zed_goruntu_tazele()
        self.kok.after(self.ZED_GORUNTU_YENILEME_MS, self._zed_goruntu_dongusu)

    def _zed_goruntu_tazele(self):
        try:
            mtime = os.path.getmtime(ZED_GORUNTU_DOSYASI)
        except OSError:
            mtime = None

        if mtime is None or time.time() - mtime > ZED_GORUNTU_BAYAT_S:
            if self._zed_foto is not None:
                self._zed_foto = None
                self.zed_goruntu_lbl.configure(
                    image="", text="goruntu yok (surec kapali/bayat)")
            return

        if mtime == self._zed_goruntu_mtime:
            return
        self._zed_goruntu_mtime = mtime

        try:
            img = Image.open(ZED_GORUNTU_DOSYASI)
            img = img.resize((ZED_GORUNTU_GENISLIK, ZED_GORUNTU_YUKSEKLIK))
            self._zed_foto = ImageTk.PhotoImage(img)
        except Exception:
            return
        self.zed_goruntu_lbl.configure(image=self._zed_foto, text="")

    def _tabela_zed_goruntu_paneli(self, ust):
        """zed_tabela.py'nin (EK ARAÇLAR'dan elle baslatilirsa) logs/
        tabela_zed_goruntu.jpg'ye yazdigi canli goruntuyu gosterir -
        _zed_goruntu_paneli ile AYNI yontem, ayri pencere ACILMAZ."""
        tk.Label(ust, text="TABELA ZED GORUNTUSU", bg=ARKA, fg=MAVI,
                 font=self.ad_font, anchor="w").pack(fill="x", pady=(10, 0))
        kart = tk.Frame(ust, bg=KART)
        kart.pack(fill="x", pady=2)
        kap = tk.Frame(kart, bg=KART, width=TABELA_PANEL_GENISLIK,
                       height=TABELA_PANEL_YUKSEKLIK)
        kap.pack(pady=6)
        kap.pack_propagate(False)
        self.tabela_zed_goruntu_lbl = tk.Label(kap, bg=KART, fg=SOLUK,
                                               font=self.kucuk_font, text="goruntu yok")
        self.tabela_zed_goruntu_lbl.pack(fill="both", expand=True)
        self._tabela_zed_goruntu_mtime = 0.0
        self._tabela_zed_foto = None
        self._tabela_zed_goruntu_dongusu()

    def _tabela_zed_goruntu_dongusu(self):
        self._tabela_zed_goruntu_tazele()
        self.kok.after(self.ZED_GORUNTU_YENILEME_MS, self._tabela_zed_goruntu_dongusu)

    def _tabela_zed_goruntu_tazele(self):
        try:
            mtime = os.path.getmtime(TABELA_ZED_GORUNTU_DOSYASI)
        except OSError:
            mtime = None

        if mtime is None or time.time() - mtime > TABELA_ZED_GORUNTU_BAYAT_S:
            if self._tabela_zed_foto is not None:
                self._tabela_zed_foto = None
                self.tabela_zed_goruntu_lbl.configure(
                    image="", text="goruntu yok (surec kapali/bayat)")
            return

        if mtime == self._tabela_zed_goruntu_mtime:
            return
        self._tabela_zed_goruntu_mtime = mtime

        try:
            img = Image.open(TABELA_ZED_GORUNTU_DOSYASI)
            img = img.resize((TABELA_PANEL_GENISLIK, TABELA_PANEL_YUKSEKLIK))
            self._tabela_zed_foto = ImageTk.PhotoImage(img)
        except Exception:
            return
        self.tabela_zed_goruntu_lbl.configure(image=self._tabela_zed_foto, text="")

    def _rota_hud_paneli(self, ust):
        """gps/main.py'nin rota_hud_yaz() ile logs/rota_hud.jpg'ye yazdigi
        canli surus HUD'unu gosterir - BASLAMAK ICIN TUSA BAS/ESC onay
        kapisi HALA main.py'nin KENDI ayri 'Arac ve Rota' penceresinde,
        buraya sadece onaydan SONRAKI HUD yansitiliyor (bkz. main.py
        rota_hud_yaz cagrilari)."""
        tk.Label(ust, text="ROTA HUD (gps/main.py)", bg=ARKA, fg=MAVI,
                 font=self.ad_font, anchor="w").pack(fill="x", pady=(10, 0))
        kart = tk.Frame(ust, bg=KART)
        kart.pack(fill="x", pady=2)
        kap = tk.Frame(kart, bg=KART, width=ROTA_HUD_GENISLIK,
                       height=ROTA_HUD_YUKSEKLIK)
        kap.pack(pady=6)
        kap.pack_propagate(False)
        self.rota_hud_lbl = tk.Label(kap, bg=KART, fg=SOLUK,
                                     font=self.kucuk_font, text="goruntu yok")
        self.rota_hud_lbl.pack(fill="both", expand=True)
        self._rota_hud_mtime = 0.0
        self._rota_hud_foto = None
        self._rota_hud_dongusu()

    def _rota_hud_dongusu(self):
        self._rota_hud_tazele()
        self.kok.after(self.ZED_GORUNTU_YENILEME_MS, self._rota_hud_dongusu)

    def _rota_hud_tazele(self):
        try:
            mtime = os.path.getmtime(ROTA_HUD_DOSYASI)
        except OSError:
            mtime = None

        if mtime is None or time.time() - mtime > ROTA_HUD_BAYAT_S:
            if self._rota_hud_foto is not None:
                self._rota_hud_foto = None
                self.rota_hud_lbl.configure(
                    image="", text="goruntu yok (surec kapali/bayat)")
            return

        if mtime == self._rota_hud_mtime:
            return
        self._rota_hud_mtime = mtime

        try:
            img = Image.open(ROTA_HUD_DOSYASI)
            img = img.resize((ROTA_HUD_GENISLIK, ROTA_HUD_YUKSEKLIK))
            self._rota_hud_foto = ImageTk.PhotoImage(img)
        except Exception:
            return
        self.rota_hud_lbl.configure(image=self._rota_hud_foto, text="")

    def _tabela_durum_dongusu(self):
        """engel_zed_gozlemci.py'nin (ya da zed_tabela.py'nin dogrudan)
        logs/tabela_durum.txt'ye yazdigi en son tabelayi CANLI KONUM
        panelindeki "Tabela" satirinda gosterir (bkz. _sol_panel,
        alanlar["tabela"]) - ONCEDEN sag tarafta ayri bir "TABELA DURUMU"
        kutusuydu, Kopru satirinin hemen altina TASINDI."""
        self._tabela_durum_tazele()
        self.kok.after(self.ZED_GORUNTU_YENILEME_MS, self._tabela_durum_dongusu)

    def _tabela_durum_tazele(self):
        try:
            mtime = os.path.getmtime(TABELA_DURUM_DOSYASI)
        except OSError:
            mtime = None

        if mtime is None or time.time() - mtime > TABELA_DURUM_BAYAT_S:
            self.alanlar["tabela"].configure(text="yok", fg=SOLUK)
            return

        if mtime == self._tabela_durum_mtime:
            return
        self._tabela_durum_mtime = mtime

        try:
            with open(TABELA_DURUM_DOSYASI, encoding="utf-8") as f:
                metin = f.read().strip()
        except OSError:
            return
        if metin:
            self.alanlar["tabela"].configure(text=metin, fg=YAZI)

    def _qwen_karar_dongusu(self):
        """qwen/izleyici.py'nin karar_loglari.jsonl'e her saniye ekledigi
        SON GOLGE karari CANLI KONUM panelindeki "Qwen yorumu" satirinda
        gosterir. ONEMLI: bu sadece GOZLEM - qwen/izleyici.py araca hicbir
        sey GONDERMEZ, o yuzden burada gosterilen karar aracin GERCEKTE
        yaptigi seyle AYNI olmayabilir."""
        self._qwen_karar_tazele()
        self.kok.after(self.ZED_GORUNTU_YENILEME_MS, self._qwen_karar_dongusu)

    def _qwen_karar_tazele(self):
        try:
            boyut = os.path.getsize(QWEN_KARAR_DOSYASI)
            mtime = os.path.getmtime(QWEN_KARAR_DOSYASI)
        except OSError:
            boyut = None
            mtime = None

        if boyut is None or time.time() - (mtime or 0) > QWEN_KARAR_BAYAT_S:
            self.alanlar["qwen"].configure(text="yok", fg=SOLUK)
            self._qwen_karar_boyutu = -1
            return

        if boyut == self._qwen_karar_boyutu:
            return
        self._qwen_karar_boyutu = boyut

        # Dosya saniyede bir buyudugu icin tamamini her seferinde okumak
        # yerine sondan ~4KB okuyup son satiri ayikliyoruz.
        try:
            with open(QWEN_KARAR_DOSYASI, "rb") as f:
                f.seek(max(0, boyut - 4096))
                kuyruk = f.read().decode("utf-8", errors="ignore")
        except OSError:
            return

        satirlar = [s for s in kuyruk.splitlines() if s.strip()]
        if not satirlar:
            return
        try:
            veri = json.loads(satirlar[-1])
        except json.JSONDecodeError:
            return

        karar = veri.get("karar")
        if karar:
            self.alanlar["qwen"].configure(text=karar, fg=YAZI)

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
                              font=self.kucuk_font, anchor="w",
                              justify="left")
            notlar.pack(fill="x")
            notlar.bind("<Configure>",
                       lambda e, w=notlar: w.config(wraplength=max(e.width - 4, 100)))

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

    def durdur(self, adim):
        if not self.yonetici.calisiyor_mu(adim["anahtar"]):
            return
        self.yaz(f"durduruluyor -> {adim['ad']}")
        threading.Thread(
            target=lambda: (self.yonetici.durdur(adim),
                            self.yaz(f"DURDURULDU -> {adim['ad']}")),
            daemon=True).start()

    def _teknik_kontrol_baslat(self):
        """'Teknik Kontrol' rotasini SOL/SAG secimine gore baslatir.

        Ayni 'gps' anahtarini kullanir (normal GPS surusuyle AYNI Basla/
        Durdur/TUMUNU DURDUR kontrolune tabi olsun diye) ama farkli bir
        rota dosyasiyla - bkz. gps/main.py'nin sys.argv[1] rota override'i."""
        if self.yonetici.calisiyor_mu("gps"):
            messagebox.showwarning(
                "Teknik Kontrol",
                "GPS surusu (normal ya da Teknik Kontrol) zaten calisiyor.\n"
                "Once onu durdurun.")
            return

        secim = {"deger": None}
        pencere = tk.Toplevel(self.kok)
        pencere.title("Teknik Kontrol")
        pencere.configure(bg=ARKA)
        pencere.transient(self.kok)
        pencere.grab_set()

        tk.Label(pencere, text="Sol mu Sag mi?", bg=ARKA, fg=YAZI,
                 font=self.ad_font).pack(padx=24, pady=(18, 12))

        dugmeler = tk.Frame(pencere, bg=ARKA)
        dugmeler.pack(padx=24, pady=(0, 18))

        def _sec(yon):
            secim["deger"] = yon
            pencere.destroy()

        tk.Button(dugmeler, text="SOL", width=10, bg="#333", fg=YAZI,
                  relief="flat", font=self.orta_font,
                  command=lambda: _sec("sol")).pack(side="left", padx=6)
        tk.Button(dugmeler, text="SAG", width=10, bg="#333", fg=YAZI,
                  relief="flat", font=self.orta_font,
                  command=lambda: _sec("sag")).pack(side="left", padx=6)

        pencere.protocol("WM_DELETE_WINDOW", pencere.destroy)
        self.kok.wait_window(pencere)

        if secim["deger"] is None:
            self.yaz("Teknik Kontrol: iptal edildi.")
            return

        dosya = f"teknikkontrol_{secim['deger']}.csv"
        yol = os.path.join(GPS_DIZIN, dosya)
        if not os.path.isfile(yol):
            messagebox.showerror(
                "Teknik Kontrol",
                f"{dosya} bulunamadi ({GPS_DIZIN}).\n\n"
                "Once 'Rota olustur' araciyla bu rotayi olusturup "
                f"'{dosya}' adiyla kaydedin.")
            return

        ozel_adim = dict(adim_bul("gps"))
        ozel_adim["ad"] = f"Teknik Kontrol ({secim['deger'].upper()})"
        ozel_adim["komut"] = f"python3 main.py {dosya}"
        self.baslat(ozel_adim)

        # Sol paneldeki duran haritayi da bu rotaya cevir - "kayit" haritasi
        # hala gps_log.csv gosterirdi, suruleni degil.
        self.harita_sec({
            "anahtar": f"teknik_{secim['deger']}",
            "ad": f"TEKNIK KONTROL ({secim['deger'].upper()})",
            "rota": yol,
            "arka": harita_bul("kayit")["arka"],
        })

    def _csv_yukle(self):
        """Diskten herhangi bir lat/lon CSV'si secip dogrudan haritada
        gosterir - Teknik Kontrol/GEBZE/KAYIT'in aksine SABIT bir dosya adi
        beklemez, aracı SURMEZ, sadece onizleme icin acar."""
        yol = filedialog.askopenfilename(
            title="Rota CSV sec",
            initialdir=GPS_DIZIN,
            filetypes=[("CSV dosyalari", "*.csv"), ("Tum dosyalar", "*.*")],
        )
        if not yol:
            return

        self.harita_sec({
            "anahtar": "ozel_csv",
            "ad": f"CSV: {os.path.basename(yol)}",
            "rota": yol,
            "arka": harita_bul("kayit")["arka"],
        })

    def diferansiyel_degistir(self):
        self.dif_acik = not self.dif_acik
        yuk = "DF1" if self.dif_acik else "DF0"
        threading.Thread(target=self._mqtt_gonder, args=(yuk,), daemon=True).start()
        self.dif_btn.config(
            text=f"DIFERANSIYEL: {'ACIK' if self.dif_acik else 'KAPALI'}",
            bg=YESIL if self.dif_acik else KART,
        )
        self.yaz(f"Diferansiyel {'ACILDI' if self.dif_acik else 'KAPATILDI'} ({yuk})")

    def _mqtt_gonder(self, yuk, topic=MQTT_SURUS_TOPIC, retain=False):
        try:
            istemci = mqtt.Client()
            istemci.connect(MQTT_BROKER, MQTT_PORT, keepalive=5)
            istemci.publish(topic, yuk, retain=retain)
            istemci.disconnect()
            return True
        except Exception as exc:
            self.yaz(f"MQTT gonderilemedi ({topic} <- {yuk}): {exc}")
            return False

    def uzaktan_onay_degistir(self):
        # DIKKAT: dugme GERCEKTEN araca ulastigi DOGRULANMADAN "AKTIF"
        # gostermez - MQTT gonderimi basarisiz olursa (arac agina bagli
        # degilsek) mod SESSIZCE degismis gibi GORUNUP aslinda aracta hic
        # etkili olmama riski cok tehlikeli (guvenlik kapisinin butun
        # amacini bosa cikarir).
        yeni_durum = not self.uzaktan_onay_aktif
        yuk = "1" if yeni_durum else "0"
        self.uzaktan_btn.config(text="UZAKTAN ONAY: GONDERILIYOR...",
                                bg=MAVI, state="disabled")
        threading.Thread(target=self._uzaktan_onay_gonder_is,
                         args=(yeni_durum, yuk), daemon=True).start()

    def _uzaktan_onay_gonder_is(self, yeni_durum, yuk):
        basarili = self._mqtt_gonder(yuk, topic=MQTT_UZAKTAN_AKTIF_TOPIC, retain=True)
        if basarili and yeni_durum:
            # Silahlanirken broker'da eskiden kalma (bayat) retained BASLA/DUR
            # varsa temizle - bos, retained mesaj bir topic'in retained
            # kaydini siler. gps/main.py zaten canli olmayan BASLA'yi
            # yoksayiyor ama bu ekstra bir guvenlik katmani.
            basarili = self._mqtt_gonder("", topic=MQTT_UZAKTAN_KOMUT_TOPIC, retain=True)
        self.kok.after(0, lambda: self._uzaktan_onay_sonucu(yeni_durum, basarili))

    def _uzaktan_onay_sonucu(self, yeni_durum, basarili):
        self.uzaktan_btn.config(state="normal")
        if not basarili:
            self.uzaktan_btn.config(
                text=f"UZAKTAN ONAY: {'AKTIF' if self.uzaktan_onay_aktif else 'KAPALI'}",
                bg=SARI if self.uzaktan_onay_aktif else KART)
            self.yaz("UZAKTAN ONAY: araca ULASILAMADI - mod DEGISTIRILMEDI.")
            messagebox.showerror(
                "Uzaktan onay gonderilemedi",
                "Araca (MQTT broker) ulasilamadi.\n\n"
                "Mod DEGISTIRILMEDI - dugmenin gosterdigi durum su anda "
                "araca GECERLI DEGIL. Once bu bilgisayarin aracin WiFi "
                "agina bagli oldugundan emin ol, sonra tekrar dene.")
            return
        self.uzaktan_onay_aktif = yeni_durum
        self.uzaktan_btn.config(
            text=f"UZAKTAN ONAY: {'AKTIF' if self.uzaktan_onay_aktif else 'KAPALI'}",
            bg=SARI if self.uzaktan_onay_aktif else KART,
        )
        if self.uzaktan_onay_aktif:
            self.yaz("UZAKTAN ONAY AKTIF: telefon 'BASLAT' demeden arac hareket etmeyecek.")
        else:
            self.yaz("UZAKTAN ONAY KAPALI: arac telefonu dinlemeden gidecek.")
        if self.bt_sunucu is not None:
            self.bt_sunucu.gonder(f"AKTIF:{'1' if self.uzaktan_onay_aktif else '0'}")
        if self.tcp_sunucu is not None:
            self.tcp_sunucu.gonder(f"AKTIF:{'1' if self.uzaktan_onay_aktif else '0'}")

    def _bt_komut_geldi(self, komut):
        """Telefondan Bluetooth YA DA WiFi TCP uzerinden BASLA/DUR/1..N
        geldiginde cagirilir (arka plan thread'inden - bkz.
        bluetooth_sunucu.py / tcp_sunucu.py). BASLA/DUR icin asil komut
        ONCEKI GIBI MQTT'den gider, burada sadece koprulenir. "1".."{PARK_SAYISI}"
        ise SON DURAGI (park yerini) degistirir - bkz. _hedef_degistir."""
        if komut in ("BASLA", "DUR"):
            self.yaz(f"Telefon -> {komut}")
            threading.Thread(
                target=self._mqtt_gonder, args=(komut,),
                kwargs={"topic": MQTT_UZAKTAN_KOMUT_TOPIC, "retain": komut == "DUR"},
                daemon=True).start()
            return

        if komut.isdigit() and 1 <= int(komut) <= PARK_SAYISI:
            self.yaz(f"Telefon -> hedef {komut}")
            threading.Thread(target=self._hedef_degistir, args=(int(komut),),
                             daemon=True).start()
            return

        self.yaz(f"Telefon: bilinmeyen komut yoksayildi ({komut!r})")

    @staticmethod
    def _park_dosya_yolu(rakam):
        # park11 yerine sadece "park1.csv" olarak kayitli - gps/rotalar/
        # klasorundeki dosya adlandirma tutarsizligi (bkz. o klasordeki
        # digerleri: park21, park31, ... park91).
        dosya_adi = "park1.csv" if rakam == 1 else f"park{rakam}1.csv"
        return os.path.join(GPS_DIZIN, "rotalar", f"--rota--{dosya_adi}"), dosya_adi

    def _varsayilan_rota_uygula(self, dosya_adi):
        """Arayuz ACILISTA cagirir (main()) - gps_log.csv'yi DOGRUDAN
        gps/{dosya_adi}'nin TAMAMIYLA degistirir (kopyalar), boylece telefon
        hic komut gondermese bile bilinen/istenen bir rotayla baslanir.
        main.py CALISIYORSA bunu ANINDA fark edip yeniden yukler (bkz.
        main.py'deki ROUTE_CSV mtime kontrolu)."""
        yol = os.path.join(GPS_DIZIN, dosya_adi)
        if not os.path.isfile(yol):
            self.yaz(f"UYARI: varsayilan rota dosyasi bulunamadi ({yol})")
            return
        try:
            rota = _rota_csv_oku(yol)
        except (OSError, KeyError, ValueError) as e:
            self.yaz(f"UYARI: varsayilan rota ({dosya_adi}) okunamadi: {e}")
            return
        if len(rota) < 2:
            self.yaz(f"UYARI: varsayilan rota ({dosya_adi}) cok kisa, atlaniyor.")
            return

        gps_log = os.path.join(GPS_DIZIN, "gps_log.csv")
        gecici = gps_log + ".tmp"
        with open(gecici, "w", newline="", encoding="utf-8") as f:
            yazici = csv.writer(f)
            yazici.writerow(["lat", "lon"])
            yazici.writerows(rota)
        os.replace(gecici, gps_log)
        self.yaz(f"Varsayilan rota uygulandi -> gps_log.csv = {dosya_adi} "
                 f"({len(rota)} nokta).")

    def _hedef_degistir(self, rakam):
        """Telefondan 1..PARK_SAYISI gelince SON DURAGI (park yerini) degistirir:
        gps_log.csv'yi, aracin CANLI konumundan (self.tele - ros_kopru.py)
        itibaren secilen park rotasiyla birlestirip diskte gunceller.
        main.py bunu CALISIRKEN fark edip yeniden yukler (bkz. main.py'deki
        ROUTE_CSV mtime kontrolu - tabela_rota_degistirici.py ile AYNI
        mekanizma). Arka plan thread'inden cagirilir, dosya I/O icin
        uygun."""
        yol, dosya_adi = self._park_dosya_yolu(rakam)
        if not os.path.isfile(yol):
            self.yaz(f"UYARI: hedef {rakam} icin rota dosyasi bulunamadi ({yol})")
            return

        gps_log = os.path.join(GPS_DIZIN, "gps_log.csv")
        d = self.tele.durum
        lat, lon = d.get("lat"), d.get("lon")
        if lat is None or lon is None:
            self.yaz(f"UYARI: hedef {rakam} - aracin canli konumu bilinmiyor, atlaniyor.")
            return

        try:
            eski_rota = _rota_csv_oku(gps_log)
            alt_rota = _rota_csv_oku(yol)
        except (OSError, KeyError, ValueError) as e:
            self.yaz(f"UYARI: hedef {rakam} rotasi okunamadi: {e}")
            return

        idx_eski, _ = _rota_en_yakin_index(eski_rota, (lat, lon))
        idx_alt, _ = _rota_en_yakin_index(alt_rota, (lat, lon))
        yeni_rota = eski_rota[:idx_eski] + alt_rota[idx_alt:]
        if len(yeni_rota) < 2:
            self.yaz(f"UYARI: hedef {rakam} - birlestirilmis rota cok kisa, atlaniyor.")
            return

        gecici = gps_log + ".tmp"
        with open(gecici, "w", newline="", encoding="utf-8") as f:
            yazici = csv.writer(f)
            yazici.writerow(["lat", "lon"])
            yazici.writerows(yeni_rota)
        os.replace(gecici, gps_log)
        self.yaz(f"Hedef {rakam}: gps_log.csv guncellendi -> {dosya_adi} "
                 f"({len(yeni_rota)} nokta).")

    def _bt_durum_kontrol(self):
        if self.bt_sunucu is not None and self.bt_sunucu.son_hata:
            self.yaz(f"[UYARI] Bluetooth sunucusu baslatilamadi: {self.bt_sunucu.son_hata}")
            self.yaz("        Telefon Bluetooth ile baglanamayacak "
                     "(MQTT/UZAKTAN ONAY etkilenmez, sadece BT koprusu).")

    def _bt_baglanti_degisti(self, bagli):
        if bagli:
            self.yaz("Bluetooth: telefon baglandi.")
            if self.bt_sunucu is not None:
                self.bt_sunucu.gonder(f"AKTIF:{'1' if self.uzaktan_onay_aktif else '0'}")
        else:
            self.yaz("Bluetooth: telefon baglantisi kesildi.")

    def _tcp_durum_kontrol(self):
        if self.tcp_sunucu is not None and self.tcp_sunucu.son_hata:
            self.yaz(f"[UYARI] TCP sunucusu baslatilamadi: {self.tcp_sunucu.son_hata}")
        elif self.tcp_sunucu is not None:
            ipler = [ip for ip in yerel_ipler() if ip != "127.0.0.1"]
            ip_metni = ", ".join(ipler) if ipler else "?"
            self.yaz(f"TCP sunucusu hazir - WiFi terminal uygulamasindan "
                     f"{ip_metni} portu {self.tcp_sunucu.port}'a baglan, "
                     f"satir olarak BASLA/DUR yaz.")

    def _tcp_baglanti_degisti(self, bagli):
        if bagli:
            self.yaz("TCP: telefon baglandi.")
            if self.tcp_sunucu is not None:
                self.tcp_sunucu.gonder(f"AKTIF:{'1' if self.uzaktan_onay_aktif else '0'}")
        else:
            self.yaz("TCP: telefon baglantisi kesildi.")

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

    def _tam_ekran_harita(self, baslik):
        """Sadece rota haritasini tam ekran acar - kucuk paneldeki gibi
        yanlislikla tiklamak zordu. Cagiran taraf ESC/kapatma disinda
        pencereyi KENDI kapatmali (secim tamamlaninca)."""
        pencere = tk.Toplevel(self.kok)
        pencere.configure(bg=ARKA)
        pencere.attributes("-fullscreen", True)
        pencere.title("Bekleme noktasi")

        tk.Label(pencere, text=baslik, bg=ARKA, fg=MAVI,
                 font=self.ad_font).pack(fill="x", pady=6)

        buyuk_harita = Harita(pencere, genislik=800, yukseklik=600)
        buyuk_harita.pack(fill="both", expand=True, padx=10, pady=(0, 10))
        buyuk_harita.harita_yukle(self.harita.harita)  # su an secili olan rota

        pencere.bind("<Escape>", lambda e: pencere.destroy())
        pencere.protocol("WM_DELETE_WINDOW", pencere.destroy)
        return pencere, buyuk_harita

    def _bekleme_noktasi_baslat(self):
        pencere, buyuk_harita = self._tam_ekran_harita(
            "Rotada bir noktaya tikla  (ESC: iptal)")

        def secildi(lat, lon):
            pencere.destroy()
            self._bekleme_noktasi_secildi(lat, lon)

        buyuk_harita.secim_baslat(secildi)

    def _bekleme_noktasi_secildi(self, lat, lon):
        saniye = simpledialog.askfloat(
            "Bekleme suresi", f"Nokta: {lat:.7f}, {lon:.7f}\nKac saniye beklesin?",
            minvalue=0.0, initialvalue=5.0, parent=self.kok)
        if saniye is None:
            self.yaz("Bekleme noktasi eklenmedi (iptal edildi).")
            return
        self.harita.bekleme_noktasi_ekle(lat, lon, saniye)
        self.yaz(f"Bekleme noktasi eklendi: ({lat:.7f}, {lon:.7f}) -> {saniye:g} sn.")

    def _bekleme_noktasi_sil_baslat(self):
        pencere, buyuk_harita = self._tam_ekran_harita(
            "Silinecek bekleme noktasina tikla  (ESC: iptal)")

        def secildi(indeks):
            lat, lon, saniye = buyuk_harita.bekleme_noktalari[indeks]
            if messagebox.askyesno(
                    "Bekleme noktasini sil",
                    f"({lat:.7f}, {lon:.7f}) -> {saniye:g} sn silinsin mi?",
                    parent=pencere):
                buyuk_harita.bekleme_noktasi_sil(indeks)
                self.harita.harita_yukle(self.harita.harita)  # ana paneli tazele
                self.yaz(f"Bekleme noktasi silindi: ({lat:.7f}, {lon:.7f}).")
            else:
                self.yaz("Silme iptal edildi.")
            pencere.destroy()

        buyuk_harita.bekleme_secim_baslat(secildi)

    def _aksiyon_turu_sec(self):
        """Hangi aksiyon eklenecek? Ozel (Toplevel+pack) bir secim penceresi
        bu ortamda ICERIGI CIZMEDEN bombos aciliyordu (bazi pencere
        yoneticilerinde bilinen bir Tk sorunu) - bunun yerine HER YERDE
        calistigi zaten kanitlanmis messagebox.askyesno ile 2 soru
        soruyoruz (ENGEL mi/LIDAR mi, KAPAT mi/AC mi)."""
        engel_mi = messagebox.askyesno(
            "Aksiyon turu",
            "ENGEL (ZED-engel) ile mi ilgili?\n\n"
            "Evet = ENGEL\nHayır = LIDAR (rslidar)",
            parent=self.kok)
        taban = "engel" if engel_mi else "lidar"

        kapat_mi = messagebox.askyesno(
            "Aksiyon turu",
            f"{taban.upper()} bu noktada KAPATILSIN mı?\n\n"
            "Evet = KAPAT\nHayır = AÇ",
            parent=self.kok)
        return f"{taban}_{'kapat' if kapat_mi else 'ac'}"

    def _aksiyon_noktasi_baslat(self):
        pencere, buyuk_harita = self._tam_ekran_harita(
            "Rotada bir noktaya tikla  (ESC: iptal)")

        def secildi(lat, lon):
            pencere.destroy()
            # Onceki (tam ekran harita) pencere YENI YOK EDILDIKTEN HEMEN
            # SONRA, ayni olay isleyicisi icinde baska bir Toplevel acmak
            # bazi pencere yoneticilerinde ICERIGI CIZILMEMIS (bombos) bir
            # pencereyle sonuclaniyordu - kisa bir after() ile bir sonraki
            # olay dongusune erteleyip Tk'nin destroy'u tam islemesine izin
            # veriyoruz.
            self.kok.after(50, lambda: self._aksiyon_noktasi_secildi(lat, lon))

        buyuk_harita.secim_baslat(secildi)

    def _aksiyon_noktasi_secildi(self, lat, lon):
        tur = self._aksiyon_turu_sec()
        if tur is None:
            self.yaz("Aksiyon noktasi eklenmedi (iptal edildi).")
            return
        self.harita.aksiyon_noktasi_ekle(lat, lon, tur)
        self.yaz(f"Aksiyon noktasi eklendi: ({lat:.7f}, {lon:.7f}) -> "
                 f"{AKSIYON_KISA_AD.get(tur, tur)}.")

    def _aksiyon_noktasi_sil_baslat(self):
        pencere, buyuk_harita = self._tam_ekran_harita(
            "Silinecek aksiyon noktasina tikla  (ESC: iptal)")

        def secildi(indeks):
            lat, lon, tur = buyuk_harita.aksiyon_noktalari[indeks]
            if messagebox.askyesno(
                    "Aksiyon noktasini sil",
                    f"({lat:.7f}, {lon:.7f}) -> {AKSIYON_KISA_AD.get(tur, tur)} silinsin mi?",
                    parent=pencere):
                buyuk_harita.aksiyon_noktasi_sil(indeks)
                self.harita.harita_yukle(self.harita.harita)  # ana paneli tazele
                self.yaz(f"Aksiyon noktasi silindi: ({lat:.7f}, {lon:.7f}).")
            else:
                self.yaz("Silme iptal edildi.")
            pencere.destroy()

        buyuk_harita.aksiyon_secim_baslat(secildi)

    def _rota_olustur_baslat(self):
        pencere, buyuk_harita = self._tam_ekran_harita(
            "Rota olustur - gitmek istedigin noktalara sirayla tikla, "
            "her tik en yakin kayitli noktayi rotaya ekler  (ESC: iptal)")
        buyuk_harita.konum = self.harita.konum
        buyuk_harita.yon = self.harita.yon

        lat, lon = self.harita.konum if self.harita.konum else (None, None)
        if not buyuk_harita.rota_olustur_baslat(lat, lon):
            messagebox.showwarning("Rota olustur", "Kayitli rota noktasi bulunamadi.",
                                   parent=self.kok)
            pencere.destroy()
            return

        cubuk = tk.Frame(pencere, bg=ARKA)
        cubuk.pack(fill="x", padx=10, pady=(0, 10))
        durum_lbl = tk.Label(cubuk, text="", bg=ARKA, fg=SARI, font=self.kucuk_font)
        durum_lbl.pack(side="left", padx=(0, 12))

        def iptal():
            buyuk_harita.rota_olustur_iptal()
            pencere.destroy()
            self.yaz("Rota olusturma iptal edildi.")

        def geri_al():
            buyuk_harita.rota_olustur_geri_al()

        def kaydet():
            rota = buyuk_harita.rota_olustur_bitir()
            pencere.destroy()
            self._rota_olustur_kaydet(rota)

        def durum_guncelle():
            if not pencere.winfo_exists() or not buyuk_harita.rota_olustur_aktif:
                return
            durum_lbl.config(
                text=f"{len(buyuk_harita.rota_olustur_secili)} nokta secili. "
                     "Haritaya tikla, yanlissa 'Geri al'.")
            pencere.after(300, durum_guncelle)

        tk.Button(cubuk, text="Geri al", command=geri_al,
                  bg="#333", fg=YAZI, relief="flat", padx=10,
                  font=self.kucuk_font).pack(side="left", padx=4)
        tk.Button(cubuk, text="Bitir ve Kaydet", command=kaydet,
                  bg=YESIL, fg="white", relief="flat", padx=10,
                  font=self.kucuk_font).pack(side="left", padx=4)
        tk.Button(cubuk, text="Iptal", command=iptal,
                  bg="#333", fg=YAZI, relief="flat", padx=10,
                  font=self.kucuk_font).pack(side="left", padx=4)

        pencere.protocol("WM_DELETE_WINDOW", iptal)
        pencere.bind("<Escape>", lambda e: iptal())
        durum_guncelle()

    def _rota_olustur_kaydet(self, rota):
        if not rota:
            self.yaz("Rota olusturma: hic nokta secilmedi, kaydedilmedi.")
            return
        if not messagebox.askyesno(
                "Rota kaydet",
                f"{len(rota)} nokta gps_log.csv'ye yazilsin mi?\n"
                "(Aracin takip ettigi ANA ROTA UZERINE YAZILIR)",
                parent=self.kok):
            self.yaz("Rota olusturma iptal edildi (kaydetme onaylanmadi).")
            return
        hedef = os.path.join(GPS_DIZIN, "gps_log.csv")
        with open(hedef, "w", newline="") as f:
            yazici = csv.writer(f)
            yazici.writerow(["timestamp", "lat", "lon", "alt_m", "heading"])
            for lat, lon in rota:
                yazici.writerow([f"{time.time():.2f}", f"{lat:.7f}", f"{lon:.7f}",
                                 "0.00", "0.00"])
        self.harita.harita_yukle(self.harita.harita)
        self.yaz(f"Rota olusturuldu: {len(rota)} nokta -> gps_log.csv")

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

        # --- Nav2 surus komutu (/ogaca) ve engelden kacinma ---
        m = d.get("ogaca")
        if m:
            self.alanlar["ogaca"].configure(
                text=f"{m['durum']} {m['yon']} {m['hiz']:.2f} m/s",
                fg=YESIL if m["durum"] == "ACTIVE" else SARI)
            self.alanlar["direksiyon"].configure(
                text=f"{m['direksiyon']} {abs(m['aci']):.1f}°"
                     + ("" if m["gecerli"] else "  (ackermann X)"),
                fg=YAZI if m["gecerli"] else KIRMIZI)
        else:
            self.alanlar["ogaca"].configure(
                text="/ogaca yok" if d else "-", fg=SOLUK)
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
    uygulama.yaz("MAVROS artik otomatik baslamiyor - EK ARACLAR altindan elle baslat.")
    uygulama.harita_sec(harita_bul("kayit"))
    # Otomatik rota yukleme KAPATILDI - arayuz her acildiginda gps_log.csv'yi
    # sessizce degistirip elle yuklenen rotalarin (ornegin bir --rota--
    # dosyasindan kopyalanan) UZERINE YAZIYORDU, kafa karistirdi. gps_log.csv
    # artik SADECE elle (Rota olustur / EK ARACLAR / track_editor Kaydet)
    # degistirilir - bkz. Arayuz._varsayilan_rota_uygula (hala mevcut,
    # istenirse tekrar cagrilabilir).
    uygulama.baslat(adim_bul("engel_zed"))
    # tabela_zed (tabela_algilama/zed_tabela.py) burada OTOMATIK baslatilmiyor:
    # ayri bir "tabela tespit PC"sinde, kendi ZED kamerasiyla calisip
    # sonuclari TCP ile buraya (engel_zed_gozlemci.py/TabelaDinleyici,
    # port 5003) gonderecek sekilde tasarlandi. Bu makinede engel_zed ile
    # ayni ZED kamerayi ayni anda acmaya calisirlardi. Gerekirse EK
    # ARACLAR altindan elle baslatilabilir.
    uygulama.sec("arayuz")
    kok.mainloop()


if __name__ == "__main__":
    main()
