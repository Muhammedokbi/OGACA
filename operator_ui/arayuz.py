#!/usr/bin/env python3
"""OGACA araç kontrol ve izleme arayüzü.

Uygulama açılınca robot servisleri çalışmaz. Kullanıcı servisleri tek tek ya
da sıralı olarak başlatır; süreç çıktıları arayüzdeki günlük panelinde izlenir.
Sol panelde GPS haritası, araç durumu ve telemetri gösterilir.

Calistirma:  ~/OGACA/operator_ui/baslat.sh
"""

import atexit
import csv
import ctypes
import json
import math
import os
import signal
import shlex
import subprocess
import sys
import threading
import time
import webbrowser

# Dogrudan `python3 arayuz.py` komutunda da proje .venv'indeki pip
# paketlerini kullan. Tkinter standart kutuphanedir; Ubuntu'da apt
# python3-tk ile gelir. Root kurulumu olmayan bu makinede _tkinter uzantisi
# ve BLT kitapligi proje ortaminda tutuluyor.
_PROJE_KOKU = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_PYTHON_TAG = f"python{sys.version_info.major}.{sys.version_info.minor}"
_VENV_SITE = os.path.join(_PROJE_KOKU, ".venv", "lib", _PYTHON_TAG, "site-packages")
if os.path.isdir(_VENV_SITE):
    sys.path.insert(0, _VENV_SITE)
_BLT_KITAPLIGI = os.path.join(_PROJE_KOKU, ".venv", "lib", "ogaca-tk", "libBLT.2.5.so.8.6")
if os.path.isfile(_BLT_KITAPLIGI):
    ctypes.CDLL(_BLT_KITAPLIGI, mode=ctypes.RTLD_GLOBAL)

import tkinter as tk
from tkinter import font as tkfont
from tkinter import filedialog
from tkinter import messagebox
from tkinter import simpledialog
from tkinter import ttk

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from PIL import Image, ImageTk

import surec
from adimlar import (ADIMLAR, EK_ADIMLAR, GORUNTU_ISLEME_ADIMLARI,
                     GPS_DIZIN, HARITALAR, OGACA_DIZIN, TUM_ADIMLAR,
                     adim_bul, harita_bul)
from harita import AKSIYON_KISA_AD, GPS_LOG_CSV, Harita
from llm_terminal import LlmTerminal
from servo_ayar_penceresi import ServoAyarPenceresi
from telemetri import Telemetri
from rota_planlayici import YolAgi, siklastir_rota

try:
    from bluetooth_sunucu import BluetoothSunucusu
except Exception as _bt_hata:
    BluetoothSunucusu = None
    print(f"[UYARI] bluetooth_sunucu yuklenemedi ({_bt_hata}); telefon "
          "Bluetooth ile hedef secemeyecek. "
          "Kontrol: python3-dbus ve python3-gi kurulu mu?")

from tcp_sunucu import TcpSunucusu, yerel_ipler

ZED_GORUNTU_DOSYASI = os.path.join(GPS_DIZIN, "logs", "engel_zed_goruntu.jpg")
ZED_GORUNTU_BAYAT_S = 3.0
# Kaynak kareler 480x270; arayuzde 400x225 olarak gosterip dar ekranlarda
# panel tasmasini onleriz.
ZED_GORUNTU_GENISLIK = 240
ZED_GORUNTU_YUKSEKLIK = 135

SERIT_ZED_GORUNTU_DOSYASI = os.path.join(GPS_DIZIN, "logs", "serit_zed_goruntu.jpg")
SERIT_ZED_GORUNTU_BAYAT_S = 3.0
SERIT_ZED_GORUNTU_GENISLIK = 240
SERIT_ZED_GORUNTU_YUKSEKLIK = 135

# C++ ZED engel gozlemcisinin (tabela akisi - yaya_gecidi/engel_tabelasi/
# trafik isigi) en son okudugu tabelayi yazdigi durum dosyasi. Bu panel
# tabela etiketini panelde gosterir.
TABELA_DURUM_DOSYASI = os.path.join(GPS_DIZIN, "logs", "tabela_durum.txt")
TABELA_DURUM_BAYAT_S = 60.0
TABELA_PANEL_GENISLIK = 240
TABELA_PANEL_YUKSEKLIK = 135

# zed_tabela.py bu makinede ELLE calistirilirsa (EK ARAÇLAR) kendi ZED
# karesini buraya yazar - ESKIDEN cv2.imshow ile AYRI PENCERE aciyordu,
# artik ENGEL ZED GORUNTUSU ile AYNI yontemle (goruntu dosyasi + bu panel)
# arayuze gomulu gosteriliyor.
TABELA_ZED_GORUNTU_DOSYASI = os.path.join(GPS_DIZIN, "logs", "tabela_zed_goruntu.jpg")
TABELA_ZED_GORUNTU_BAYAT_S = 3.0

# gemma4:12b/izleyici.py'nin yazdigi canli yorum kaydi (bkz. o dosyanin
# basindaki aciklama - araca HICBIR SEY GONDERMEZ, sadece gozlem/egitim
# icin loglar). Buradaki panel sadece en son satiri gosterir.
QWEN_KARAR_DOSYASI = os.path.join(OGACA_DIZIN, "gemma4:12b", "karar_loglari.jsonl")
QWEN_KARAR_BAYAT_S = 60.0   # izleyici durum degismese de en az 20 sn'de bir yorum yazar

ARKA = "#1e1e1e"
KART = "#2b2b2b"
SECILI = "#3a4a5a"
YAZI = "#e6e6e6"
SOLUK = "#9a9a9a"
YESIL = "#3fb950"
SARI = "#d29922"
KIRMIZI = "#f85149"

MAVI = "#388bfd"

# Telefon 1..PARK_SAYISI arasi bir rakam gonderince SON DURAK (park yeri)
# degisir (bkz. Arayuz._hedef_degistir) - kac tane gercek park rotasi VARSA
# (navigation/rotalar/--rota--parkN1.csv) o kadar olmali, sadece bunu degistirmek
# yeterli.
PARK_SAYISI = 6

# Sirali baslatmada topic beklerken kopruden okunabilen olculer
KOPRU_HZ = {
    "/mavros/imu/data": "imu_hz",
    "/mavros/global_position/raw/fix": "gps_hz",
    "/lio_sam/mapping/odometry": "lio_hz",
}


def _rota_csv_oku(yol):
    """CSV'den [(lat, lon), ...] okur; farkli rota CSV basliklarini destekler."""
    with open(yol, newline="", encoding="utf-8") as f:
        okuyucu = csv.DictReader(f)
        return [(float(r["lat"]), float(r["lon"])) for r in okuyucu
                if r.get("lat") and r.get("lon")]


def _rota_en_yakin_index(rota, konum):
    """Konuma en yakin rota noktasinin (index, mesafe_m) degerini bulur."""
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
        self.kok.title("OGACA · Araç Kontrol Merkezi")
        self.kok.configure(bg=ARKA)
        self.kok.geometry("1440x900")
        self.kok.minsize(360, 600)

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
        self._servo_ayar_penceresi = None
        self._kaydirma_panelleri = []
        self._ayar_penceresi = None
        self._davranis_penceresi = None
        self._rota_web_sunucusu = None
        self._otomatik_harita_secimi = True
        self.secilen_gps_rotasi = GPS_LOG_CSV
        self._sehir_cache = {}
        self._sehir_araniyor = set()
        self.davranis_satirlari = None
        self.davranis_turleri = {
            "Bekle": None,
            "Engel algılama açık": "engel_ac",
            "Engel algılama kapalı": "engel_kapat",
            "LiDAR açık": "lidar_ac",
            "LiDAR kapalı": "lidar_kapat",
            "Geri vites": "geri_vites",
            "İleri vites": "ileri_vites",
        }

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

        self.baslik_font = tkfont.Font(family="DejaVu Sans", size=15, weight="bold")
        self.ad_font = tkfont.Font(family="DejaVu Sans", size=10, weight="bold")
        self.kucuk_font = tkfont.Font(family="DejaVu Sans", size=9)
        self.mono_font = tkfont.Font(family="DejaVu Sans Mono", size=9)
        self.dev_font = tkfont.Font(family="DejaVu Sans", size=26, weight="bold")
        self.orta_font = tkfont.Font(family="DejaVu Sans", size=10)

        self._ust_bar()
        # Arayuz acilisinda araca hareket komutu gonderilmez.
        govde = tk.Frame(self.kok, bg=ARKA)
        govde.pack(fill="both", expand=True, padx=12, pady=6)
        self.govde = govde
        self._duzen_turu = None
        self._sol_panel(govde)
        self._sag_panel(govde)
        self.kok.bind("<Configure>", self._duzeni_tazele, add="+")
        self.kok.bind_all("<MouseWheel>", self._fare_tekerlegi)
        self.kok.bind_all("<Button-4>", self._fare_tekerlegi)
        self.kok.bind_all("<Button-5>", self._fare_tekerlegi)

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

        tk.Label(cerceve, text="OGACA | Araç Kontrol Merkezi", bg=ARKA, fg=YAZI,
                 font=self.baslik_font).pack(side="left")

        kontroller = tk.Frame(self.kok, bg=ARKA)
        kontroller.pack(fill="x", padx=14, pady=(7, 0))
        self.ust_kontroller = kontroller
        tk.Button(kontroller, text="Tüm süreçleri durdur", command=self.tumunu_durdur,
                  bg=KIRMIZI, fg="white", relief="flat", padx=12, pady=4,
                  font=self.ad_font, activebackground="#c9302c").pack(side="right")
        self.sirali_btn = tk.Button(kontroller, text=f"Sırayla başlat (1–{len(ADIMLAR)})",
                                    command=self.sirayla_baslat, bg=YESIL,
                                    fg="white", relief="flat", padx=12, pady=4,
                                    font=self.ad_font, activebackground="#2ea043")
        self.sirali_btn.pack(side="right", padx=8)
        tk.Button(kontroller, text="Ayarlar", command=self._ayarlar_ac,
                  bg=KART, fg=YAZI, relief="flat", padx=12, pady=4,
                  font=self.ad_font, activebackground=SECILI).pack(side="right", padx=8)

        tk.Label(self.kok,
                 text=("Sırayla başlatma LiDAR, Nav2 ve RViz'i açar. "
                       "GPS sürüşü ayrıca başlatılır; çıktıyı görmek için bir adıma tıklayın."),
                 bg=ARKA, fg=SOLUK, font=self.kucuk_font,
                 anchor="w").pack(fill="x", padx=16, pady=(2, 0))

    def _servo_ayarlari_ac(self):
        if (self._servo_ayar_penceresi is not None
                and self._servo_ayar_penceresi.pencere.winfo_exists()):
            self._servo_ayar_penceresi.pencere.lift()
            self._servo_ayar_penceresi.pencere.focus_force()
            return
        self._servo_ayar_penceresi = ServoAyarPenceresi(
            self.kok, kapandi=lambda: setattr(self, "_servo_ayar_penceresi", None))

    def _ayarlar_ac(self):
        if self._ayar_penceresi is not None and self._ayar_penceresi.winfo_exists():
            self._ayar_penceresi.lift()
            return
        p = self._ayar_penceresi = tk.Toplevel(self.kok)
        p.title("OGACA · Ayarlar")
        p.configure(bg=ARKA)
        p.geometry("620x720")
        p.minsize(440, 500)
        p.protocol("WM_DELETE_WINDOW", lambda: (p.destroy(), setattr(self, "_ayar_penceresi", None)))
        dis, icerik = self._kaydirilabilir_icerik(p)
        dis.pack(fill="both", expand=True, padx=14, pady=12)
        self._ayar_konum_metni = tk.StringVar(value=self._konum_ozeti())
        self._ayar_servis_metni = tk.StringVar(value=self._ayar_servis_ozeti())
        genel = tk.LabelFrame(icerik, text="Genel", bg=ARKA, fg=MAVI,
                              padx=10, pady=7, font=self.ad_font)
        genel.pack(fill="x", pady=5)
        tk.Label(genel, text=f"Seçili harita: {self.harita.harita['ad']}\nGPS rotası: {os.path.basename(self.secilen_gps_rotasi)}",
                 bg=ARKA, fg=YAZI, justify="left", anchor="w",
                 font=self.kucuk_font).pack(fill="x")

        konum = tk.LabelFrame(icerik, text="Konum", bg=ARKA, fg=MAVI,
                              padx=10, pady=7, font=self.ad_font)
        konum.pack(fill="x", pady=5)
        tk.Label(konum, textvariable=self._ayar_konum_metni, bg=ARKA,
                 fg=YAZI, justify="left", anchor="w",
                 font=self.kucuk_font).pack(fill="x")

        servisler = tk.LabelFrame(icerik, text="Servisler", bg=ARKA, fg=MAVI,
                                  padx=10, pady=7, font=self.ad_font)
        servisler.pack(fill="x", pady=5)
        tk.Label(servisler, textvariable=self._ayar_servis_metni, bg=ARKA,
                 fg=YAZI, justify="left", anchor="w",
                 font=self.kucuk_font).pack(fill="x")

        self._nav2_ayar_kart(icerik)
        tk.Button(icerik, text="Servo ayarları", command=self._servo_ayarlari_ac,
                  bg=KART, fg=YAZI, relief="flat", padx=10,
                  font=self.ad_font).pack(anchor="w", pady=(8, 0))

    def _nav2_ayar_kart(self, ust):
        """Nav2 configindeki temel sürüş değerlerini düzenlenebilir göster."""
        yol = os.path.join(OGACA_DIZIN, "src", "nav2_dry_run", "config", "nav2_params.yaml")
        kart = tk.LabelFrame(ust, text="Nav2 sürüş ayarları", bg=ARKA, fg=MAVI,
                             padx=10, pady=7, font=self.ad_font)
        kart.pack(fill="x", pady=5)
        degerler = {
            "minimum_turning_radius": ("En küçük dönüş yarıçapı (m)", "1.8"),
            "desired_linear_vel": ("İstenen hız (m/s)", "0.5"),
            "lookahead_dist": ("İleri bakış mesafesi (m)", "2.5"),
            "inflation_radius": ("Engel güvenlik payı (m)", "0.55"),
        }
        try:
            with open(yol, encoding="utf-8") as dosya:
                yazi = dosya.read()
        except OSError:
            yazi = ""
        self._nav2_ayarlar = {}
        import re
        for anahtar, (etiket, varsayilan) in degerler.items():
            eslesme = re.search(rf"^\s*{re.escape(anahtar)}:\s*([^#\s]+)", yazi, re.MULTILINE)
            degisken = tk.StringVar(value=eslesme.group(1) if eslesme else varsayilan)
            self._nav2_ayarlar[anahtar] = degisken
            satir = tk.Frame(kart, bg=ARKA)
            satir.pack(fill="x", pady=2)
            tk.Label(satir, text=etiket, bg=ARKA, fg=YAZI,
                     font=self.kucuk_font, anchor="w").pack(side="left", fill="x", expand=True)
            tk.Entry(satir, textvariable=degisken, width=10,
                     bg=KART, fg=YAZI, insertbackground=YAZI,
                     relief="flat").pack(side="right")
        tk.Button(kart, text="Nav2 ayarlarını kaydet", command=self._nav2_ayarlari_kaydet,
                  bg=MAVI, fg="white", relief="flat", padx=10,
                  font=self.kucuk_font).pack(anchor="e", pady=(7, 0))
        tk.Label(kart, text="Yeni değerler Nav2 yeniden başlatıldığında uygulanır.",
                 bg=ARKA, fg=SOLUK, font=self.kucuk_font).pack(anchor="w", pady=(5, 0))

    def _nav2_ayarlari_kaydet(self):
        import re
        yol = os.path.join(OGACA_DIZIN, "src", "nav2_dry_run", "config", "nav2_params.yaml")
        try:
            degerler = {k: float(v.get()) for k, v in self._nav2_ayarlar.items()}
            if any(v <= 0 for v in degerler.values()):
                raise ValueError("Değerler sıfırdan büyük olmalı.")
            with open(yol, encoding="utf-8") as dosya:
                satirlar = dosya.readlines()
            for anahtar, deger in degerler.items():
                ifade = re.compile(rf"^(\s*{re.escape(anahtar)}:\s*)([^#\s]+)(.*)$")
                satirlar = [ifade.sub(lambda m: f"{m.group(1)}{deger:g}{m.group(3)}", satir)
                            for satir in satirlar]
            with open(yol, "w", encoding="utf-8") as dosya:
                dosya.writelines(satirlar)
        except (OSError, ValueError) as e:
            messagebox.showerror("Nav2 ayarları", f"Ayarlar kaydedilemedi: {e}", parent=self._ayar_penceresi)
            return
        messagebox.showinfo("Nav2 ayarları", "Kaydedildi. Değerler Nav2 yeniden başlatıldığında uygulanır.", parent=self._ayar_penceresi)

    def _konum_ozeti(self):
        d = self.tele.durum
        lat, lon = d.get("lat"), d.get("lon")
        if lat is None or lon is None:
            return "Kayıt bölgesi: Konum bulunamadı"
        sehir = self._kayit_sehirini_bul(lat, lon)
        return f"Kayıt bölgesi: {sehir}\nGPS: {lat:.5f}, {lon:.5f}"

    def _kayit_sehirini_bul(self, lat, lon):
        # Bu iki saha icin Gebze ilcesini koru; diger sehirler cevrimdisi
        # GeoNames dizininde aranir, GPS koordinatlari ag uzerinden gonderilmez.
        if Harita._metre_uzaklik(lat, lon, 41.456, 31.798) < 25000:
            return "Zonguldak"
        if Harita._metre_uzaklik(lat, lon, 40.802, 29.430) < 25000:
            return "Gebze"
        anahtar = (round(float(lat), 2), round(float(lon), 2))
        if anahtar in self._sehir_cache:
            return self._sehir_cache[anahtar]
        if anahtar not in self._sehir_araniyor:
            self._sehir_araniyor.add(anahtar)
            threading.Thread(target=self._sehir_ara, args=(anahtar, lat, lon),
                             daemon=True).start()
        return "Konum aranıyor…"

    def _sehir_ara(self, anahtar, lat, lon):
        try:
            import reverse_geocoder as rg
            sonuc = rg.search((float(lat), float(lon)), mode=1)[0]
            sehir = sonuc.get("admin1") if sonuc.get("cc") == "TR" else sonuc.get("name")
            self._sehir_cache[anahtar] = sehir or sonuc.get("name") or "Konum bulunamadı"
        except Exception:
            self._sehir_cache[anahtar] = "Konum bulunamadı"
        finally:
            self._sehir_araniyor.discard(anahtar)
            try:
                self.kok.after(0, self._kayit_sehirini_guncelle)
            except tk.TclError:
                pass

    def _kayit_sehirini_guncelle(self):
        dugme = getattr(self, "harita_dugmeleri", {}).get("kayit")
        if not dugme:
            return
        d = self.tele.durum
        lat, lon = d.get("lat"), d.get("lon")
        ad = "Konum bulunamadı" if lat is None or lon is None else self._kayit_sehirini_bul(lat, lon)
        dugme.configure(text=ad)

    def _ayar_servis_ozeti(self):
        return "\n".join(
            f"{a['ad']}: {'Açık' if self.yonetici.calisiyor_mu(a['anahtar']) else 'Kapalı'}"
            for a in TUM_ADIMLAR)

    def _kaydirilabilir_icerik(self, ust, genislik=None):
        """Kucuk ekranlarda da ulasilan, gorunmez kaydirma cubugu olan panel."""
        dis = tk.Frame(ust, bg=ARKA, width=genislik or 1)
        if genislik:
            dis.pack_propagate(False)
        alan = tk.Canvas(dis, bg=ARKA, highlightthickness=0, borderwidth=0)
        icerik = tk.Frame(alan, bg=ARKA)
        pencere = alan.create_window((0, 0), window=icerik, anchor="nw")
        icerik.bind(
            "<Configure>",
            lambda _e: alan.configure(scrollregion=alan.bbox("all")))
        alan.bind(
            "<Configure>",
            lambda e: alan.itemconfigure(pencere, width=e.width))
        alan.pack(side="left", fill="both", expand=True)
        self._kaydirma_panelleri.append((dis, alan))
        return dis, icerik

    def _fare_tekerlegi(self, olay):
        """Fare tekerleğini işaretçinin bulunduğu kaydırılabilir panelde kullan."""
        widget = getattr(olay, "widget", None)
        if widget is None:
            try:
                widget = self.kok.winfo_containing(olay.x_root, olay.y_root)
            except (KeyError, tk.TclError):
                # Tk içi "popdown"/açılır menülerinde winfo_containing hatalı
                # olabilir; olayın gerçek widget'ı kullanılabilir durumda.
                widget = None
        if widget is None:
            return None

        for dis, alan in reversed(self._kaydirma_panelleri):
            ust = widget
            while ust is not None:
                if ust == dis:
                    if getattr(olay, "num", None) == 4:
                        yon = -1
                    elif getattr(olay, "num", None) == 5:
                        yon = 1
                    else:
                        yon = -1 if olay.delta > 0 else 1
                    alan.yview_scroll(yon * 3, "units")
                    return "break"
                ust = getattr(ust, "master", None)
        return None

    # ---------------------------------------------------------- sol panel
    def _sol_panel(self, ust):
        sol_kolon, sol = self._kaydirilabilir_icerik(ust, genislik=650)
        self.sol_kolon = sol_kolon
        sol_kolon.pack(side="left", fill="y", padx=(0, 10))

        tk.Label(sol, text="Canlı harita ve araç durumu", bg=ARKA, fg=MAVI, font=self.ad_font,
                 anchor="w").pack(fill="x")
        self.harita = Harita(sol, genislik=610, yukseklik=420)
        self.harita.pack(fill="x", pady=(2, 4))
        sol.bind("<Configure>",
                 lambda e: self.harita.configure(width=max(e.width - 12, 300)), add="+")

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
        tk.Label(imu_kart, text="Yön sensörü (IMU)", bg=KART, fg=SOLUK,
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
        for anahtar, etiket in (("konum", "Araç konumu"),
                                ("fix", "GPS doğruluğu"),
                                ("gps_hz", "GPS Hz"),
                                ("hiz", "Hız"),
                                ("yon", "Yön tahmini (LIO)"),
                                ("cog", "Hareket yönü"),
                                ("lio_hz", "LIO-SAM Hz"),
                                ("ogaca", "Nav2 komutu"),
                                ("direksiyon", "Direksiyon"),
                                ("kacinma", "Engelden kaçınma"),
                                ("kopru", "Bağlantı durumu"),
                                ("tabela", "Tabela"),
                                ("qwen", "LLM-Ogaca")):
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
        self.harita_toolbar1 = alt
        alt.pack(fill="x", pady=(6, 0))
        tk.Button(alt, text="Rota çiz", command=self._rota_astar_baslat,
                  bg=MAVI, fg="white", relief="flat", padx=10,
                  font=self.ad_font).pack(side="left", fill="x", expand=True, padx=2)
        tk.Button(alt, text="Haritayı büyüt", command=self._haritayi_buyut,
                  bg=KART, fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left", fill="x", expand=True, padx=2)
        tk.Button(alt, text="Bütün rotaları göster", command=self._butun_rotalari_ac,
                  bg=KART, fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left", fill="x", expand=True, padx=2)

        alt2 = tk.Frame(sol, bg=ARKA)
        self.harita_toolbar2 = alt2
        alt2.pack(fill="x", pady=(4, 0))
        tk.Button(alt2, text="CSV aç", command=self._csv_yukle,
                  bg=KART, fg=YAZI, relief="flat", padx=8,
                  font=self.kucuk_font).pack(side="left", fill="x", expand=True, padx=2)
        self.davranis_btn = tk.Button(
            alt2, text="Davranışlar", command=self._davranislar_ac,
            bg=KART, fg=YAZI, relief="flat", padx=8, font=self.kucuk_font)
        self.davranis_btn.pack(side="left", fill="x", expand=True, padx=2)

        self.llm_terminal = LlmTerminal(
            sol, self.ad_font, self.kucuk_font, self.mono_font)

    # ---------------------------------------------------------- sag panel
    def _sag_panel(self, ust):
        sag_kolon, sag = self._kaydirilabilir_icerik(ust)
        self.sag_kolon = sag_kolon
        sag_kolon.pack(side="left", fill="both", expand=True)

        tk.Label(sag, text="Ana sistem · sırayla başlat", bg=ARKA, fg=MAVI,
                 font=self.ad_font, anchor="w").pack(fill="x")
        for adim in ADIMLAR:
            self._adim_satiri(sag, adim)

        tk.Label(sag, text="Ek servisler", bg=ARKA,
                 fg=MAVI, font=self.ad_font, anchor="w").pack(fill="x", pady=(10, 0))
        for adim in EK_ADIMLAR:
            self._adim_satiri(sag, adim)

        tk.Label(sag, text="Görüntü işleme servisleri", bg=ARKA,
                 fg=MAVI, font=self.ad_font, anchor="w").pack(fill="x", pady=(10, 0))
        for adim in GORUNTU_ISLEME_ADIMLARI:
            self._adim_satiri(sag, adim)

        kameralar = tk.Frame(sag, bg=ARKA)
        kameralar.pack(fill="x", pady=(6, 0))
        for panel in (self._zed_goruntu_paneli,
                      self._serit_zed_goruntu_paneli,
                      self._tabela_zed_goruntu_paneli):
            sutun = tk.Frame(kameralar, bg=ARKA)
            sutun.pack(side="left", fill="x", expand=True, padx=2)
            panel(sutun)

        # Servis çıktıları aşağıdaki günlük panelinde izlenir.
        self._konsol_paneli(sag)

    def _duzeni_tazele(self, olay=None):
        """Dar pencerelerde panelleri dikey dizip kaydirilabilir tutar."""
        genislik = self.kok.winfo_width()
        if genislik < 1120:
            duzen = "dar"
        else:
            duzen = "genis"
        if duzen == self._duzen_turu:
            return
        self._duzen_turu = duzen
        self.sol_kolon.pack_forget()
        self.sag_kolon.pack_forget()
        if duzen == "dar":
            self.sol_kolon.configure(width=max(genislik - 32, 320))
            self.sol_kolon.pack(side="top", fill="both", expand=True, pady=(0, 8))
            self.sag_kolon.pack(side="top", fill="both", expand=True)
            for child in self.ust_kontroller.winfo_children():
                child.pack_forget()
                child.pack(side="top", fill="x", pady=2)
        else:
            self.sol_kolon.configure(width=650)
            self.sol_kolon.pack(side="left", fill="y", padx=(0, 10))
            self.sag_kolon.pack(side="left", fill="both", expand=True)
            children = self.ust_kontroller.winfo_children()
            for child in children:
                child.pack_forget()
            # Ilk ogeler saglikli/sirali/durdur sirasiyla kuruldu; sagdan saga
            # onceki masaustu duzenine geri koy.
            for index, child in enumerate(children):
                child.pack(side="right", padx=8 if index else 0)
        for toolbar in (self.harita_toolbar1, self.harita_toolbar2):
            children = toolbar.winfo_children()
            for child in children:
                child.pack_forget()
            if genislik < 650:
                for child in children:
                    child.pack(side="top", fill="x", pady=2)
            else:
                for child in children:
                    child.pack(side="left", fill="x", expand=True, padx=2)

    def _konsol_paneli(self, sag):
        # --- konsol ---
        baslik = tk.Frame(sag, bg=ARKA)
        baslik.pack(fill="x", pady=(10, 2))
        self.konsol_baslik = tk.Label(baslik, text="Çalışma günlüğü",
                                      bg=ARKA, fg=MAVI, font=self.ad_font,
                                      anchor="w")
        self.konsol_baslik.pack(side="left")
        tk.Button(baslik, text="Arayüz günlüğü",
                  command=lambda: self.sec("arayuz"), bg="#333", fg=YAZI,
                  relief="flat", padx=8, font=self.kucuk_font).pack(side="right")
        self.otomatik_kaydir = tk.BooleanVar(value=True)
        tk.Checkbutton(baslik, text="Otomatik kaydır", variable=self.otomatik_kaydir,
                       bg=ARKA, fg=SOLUK, selectcolor=ARKA, relief="flat",
                       font=self.kucuk_font, activebackground=ARKA,
                       activeforeground=YAZI).pack(side="right", padx=8)

        kutu = tk.Frame(sag, bg=ARKA)
        kutu.pack(fill="both", expand=True)
        kaydirma = tk.Scrollbar(kutu)
        kaydirma.pack(side="right", fill="y")
        self.konsol = tk.Text(kutu, bg="#0d0d0d", fg=YAZI, font=self.mono_font,
                              relief="flat", insertbackground=YAZI, wrap="none",
                              yscrollcommand=kaydirma.set, height=8)
        self.konsol.pack(side="left", fill="both", expand=True)
        kaydirma.config(command=self.konsol.yview)

    ZED_GORUNTU_YENILEME_MS = 120  # ~8 fps - genel _tik'ten (400ms) ayri, video akici olsun diye

    def _zed_goruntu_paneli(self, ust):
        """C++ ZED engel gozlemcisinin logs/engel_zed_goruntu.jpg'ye yazdigi
        canli ZED goruntusunu gosterir (bkz. _zed_goruntu_dongusu)."""
        tk.Label(ust, text="Engel algılama", bg=ARKA, fg=MAVI,
                 font=self.kucuk_font, anchor="w").pack(fill="x", pady=(4, 0))
        kart = tk.Frame(ust, bg=KART)
        kart.pack(fill="x", pady=2)
        # Sabit piksel boyutlu kap: Label'a width/height verilirse (goruntu
        # atanmadan once) Tk bunlari KARAKTER birimi sanip, resim ataninca
        # da o kadar piksele sikistiriyordu - ufacik gorunmenin sebebi
        # buydu. Boyutu Label yerine bu disaridaki Frame'e sabitliyoruz.
        kap = tk.Frame(kart, bg=KART, width=ZED_GORUNTU_GENISLIK,
                       height=ZED_GORUNTU_YUKSEKLIK)
        kap.pack(pady=3)
        kap.pack_propagate(False)
        self.zed_goruntu_lbl = tk.Label(kap, bg=KART, fg=SOLUK,
                                        font=self.kucuk_font,
                                        text="Kamera görüntüsü bekleniyor")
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
            if (self._zed_foto is not None
                    or self.zed_goruntu_lbl.cget("text") !=
                    "Görüntü yok · kamera servisi kapalı veya veri eski"):
                self._zed_foto = None
                self.zed_goruntu_lbl.configure(
                    image="", text="Görüntü yok · kamera servisi kapalı veya veri eski")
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
        tk.Label(ust, text="Trafik levhaları", bg=ARKA, fg=MAVI,
                 font=self.kucuk_font, anchor="w").pack(fill="x", pady=(4, 0))
        kart = tk.Frame(ust, bg=KART)
        kart.pack(fill="x", pady=2)
        kap = tk.Frame(kart, bg=KART, width=TABELA_PANEL_GENISLIK,
                       height=TABELA_PANEL_YUKSEKLIK)
        kap.pack(pady=3)
        kap.pack_propagate(False)
        self.tabela_zed_goruntu_lbl = tk.Label(kap, bg=KART, fg=SOLUK,
                                               font=self.kucuk_font,
                                               text="Kamera görüntüsü bekleniyor")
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
            if (self._tabela_zed_foto is not None
                    or self.tabela_zed_goruntu_lbl.cget("text") !=
                    "Görüntü yok · kamera servisi kapalı veya veri eski"):
                self._tabela_zed_foto = None
                self.tabela_zed_goruntu_lbl.configure(
                    image="", text="Görüntü yok · kamera servisi kapalı veya veri eski")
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

    def _serit_zed_goruntu_paneli(self, ust):
        """serit_zed_gozlemci.py'nin canli goruntusunu arayuzde gosterir."""
        tk.Label(ust, text="Şerit algılama", bg=ARKA, fg=MAVI,
                 font=self.kucuk_font, anchor="w").pack(fill="x", pady=(4, 0))
        kart = tk.Frame(ust, bg=KART)
        kart.pack(fill="x", pady=2)
        kap = tk.Frame(kart, bg=KART, width=SERIT_ZED_GORUNTU_GENISLIK,
                       height=SERIT_ZED_GORUNTU_YUKSEKLIK)
        kap.pack(pady=3)
        kap.pack_propagate(False)
        self.serit_zed_goruntu_lbl = tk.Label(
            kap, bg=KART, fg=SOLUK, font=self.kucuk_font,
            text="Şerit kamerası bekleniyor")
        self.serit_zed_goruntu_lbl.pack(fill="both", expand=True)
        self._serit_zed_goruntu_mtime = 0.0
        self._serit_zed_foto = None
        self._serit_zed_goruntu_dongusu()

    def _serit_zed_goruntu_dongusu(self):
        self._serit_zed_goruntu_tazele()
        self.kok.after(self.ZED_GORUNTU_YENILEME_MS,
                       self._serit_zed_goruntu_dongusu)

    def _serit_zed_goruntu_tazele(self):
        try:
            mtime = os.path.getmtime(SERIT_ZED_GORUNTU_DOSYASI)
        except OSError:
            mtime = None

        if mtime is None or time.time() - mtime > SERIT_ZED_GORUNTU_BAYAT_S:
            if (self._serit_zed_foto is not None
                    or self.serit_zed_goruntu_lbl.cget("text") !=
                    "Görüntü yok · şerit kamerası kapalı veya veri eski"):
                self._serit_zed_foto = None
                self.serit_zed_goruntu_lbl.configure(
                    image="", text="Görüntü yok · şerit kamerası kapalı veya veri eski")
            return

        if mtime == self._serit_zed_goruntu_mtime:
            return
        self._serit_zed_goruntu_mtime = mtime

        try:
            img = Image.open(SERIT_ZED_GORUNTU_DOSYASI)
            img = img.resize((SERIT_ZED_GORUNTU_GENISLIK,
                              SERIT_ZED_GORUNTU_YUKSEKLIK))
            self._serit_zed_foto = ImageTk.PhotoImage(img)
        except Exception:
            return
        self.serit_zed_goruntu_lbl.configure(image=self._serit_zed_foto, text="")

    def _tabela_durum_dongusu(self):
        """C++ ZED engel gozlemcisinin (ya da zed_tabela.py'nin dogrudan)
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
        kart.pack(fill="x", pady=4, padx=2)

        durum = tk.Label(kart, text="●", bg=KART, fg=SOLUK, font=self.ad_font,
                         width=2)
        durum.pack(side="left", padx=(8, 2))

        orta = tk.Frame(kart, bg=KART)
        orta.pack(side="left", fill="x", expand=True, pady=5)
        ad = tk.Label(orta, text=adim["ad"], bg=KART, fg=YAZI, font=self.ad_font,
                      anchor="w")
        ad.pack(fill="x")
        ad.bind("<Configure>",
                lambda e, w=ad: w.config(wraplength=max(e.width - 4, 120)))
        notlar = None
        aciklama = adim.get("aciklama") or adim.get("not", "")
        if aciklama:
            notlar = tk.Label(orta, text=aciklama, bg=KART, fg=SOLUK if adim.get("aciklama") else SARI,
                              font=self.kucuk_font, anchor="w",
                              justify="left")
            notlar.pack(fill="x")
            notlar.bind("<Configure>",
                       lambda e, w=notlar: w.config(wraplength=max(e.width - 4, 100)))

        sure_lbl = tk.Label(kart, text="Kapalı", bg=KART, fg=SOLUK,
                            font=self.kucuk_font, width=15, anchor="e")
        sure_lbl.pack(side="right", padx=(0, 6))
        durdur_btn = tk.Button(kart, text="Durdur", command=lambda a=adim: self.durdur(a),
                               bg="#4a3030", fg=YAZI, relief="flat", padx=8,
                               font=self.kucuk_font)
        durdur_btn.pack(side="right", padx=4)
        baslat_btn = tk.Button(kart, text="Başlat", command=lambda a=adim: self.baslat(a),
                               bg="#30443a", fg=YAZI, relief="flat", padx=10,
                               font=self.kucuk_font)
        baslat_btn.pack(side="right", padx=4)
        # sirali akista bu adimdan sonrasina gecmek icin onay gerekiyorsa
        # gosterilir; normalde gizli.
        onay_btn = tk.Button(kart, text="Devam et",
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
            "anahtar": None,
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
            self.konsol_baslik.configure(text="Çalışma günlüğü · arayüz")
        else:
            self.konsol_baslik.configure(
                text=f"Çalışma günlüğü · {adim_bul(anahtar)['ad']}")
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
        calisacak_adim = adim
        if adim["anahtar"] == "gps":
            if not os.path.isfile(self.secilen_gps_rotasi):
                messagebox.showwarning(
                    "Rota bulunamadı",
                    f"Seçili GPS rotası bulunamadı:\n{self.secilen_gps_rotasi}",
                    parent=self.kok)
                return
            calisacak_adim = dict(adim)
            calisacak_adim["komut"] = (
                f"env OGACA_ROUTE_CSV={shlex.quote(os.path.abspath(self.secilen_gps_rotasi))} "
                "python3 main.py")
        self.yonetici.baslat(calisacak_adim)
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

    def _csv_yukle(self):
        """Diskten herhangi bir lat/lon CSV'si secip dogrudan haritada
        gosterir - sabit bir dosya adi beklemez, araci surmez, onizleme acar."""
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

    def _bt_komut_geldi(self, komut):
        """Telefondan gelen 1..N komutuyla son duragi degistirir."""
        if komut.isdigit() and 1 <= int(komut) <= PARK_SAYISI:
            self.yaz(f"Telefon -> hedef {komut}")
            threading.Thread(target=self._hedef_degistir, args=(int(komut),),
                             daemon=True).start()
            return

        self.yaz(f"Telefon: bilinmeyen komut yoksayildi ({komut!r})")

    @staticmethod
    def _park_dosya_yolu(rakam):
        # park11 yerine sadece "park1.csv" olarak kayitli - navigation/rotalar/
        # klasorundeki dosya adlandirma tutarsizligi (bkz. o klasordeki
        # digerleri: park21, park31, ... park91).
        dosya_adi = "park1.csv" if rakam == 1 else f"park{rakam}1.csv"
        return os.path.join(GPS_DIZIN, "rotalar", f"--rota--{dosya_adi}"), dosya_adi

    def _hedef_degistir(self, rakam):
        """Telefondan 1..PARK_SAYISI gelince SON DURAGI (park yerini) degistirir:
        gps_log.csv'yi, aracin CANLI konumundan (self.tele - ros_kopru.py)
        itibaren secilen park rotasiyla birlestirip diskte gunceller.
        main.py bunu CALISIRKEN fark edip yeniden yukler (bkz. main.py'deki
        ROUTE_CSV mtime kontrolu). Arka plan thread'inden cagirilir, dosya I/O icin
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

    def _bt_baglanti_degisti(self, bagli):
        if bagli:
            self.yaz("Bluetooth: telefon baglandi.")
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
                     f"hedef numarasini (1–{PARK_SAYISI}) yaz.")

    def _tcp_baglanti_degisti(self, bagli):
        if bagli:
            self.yaz("TCP: telefon baglandi.")
        else:
            self.yaz("TCP: telefon baglantisi kesildi.")

    def tumunu_durdur(self):
        calisan = [a for a in TUM_ADIMLAR
                   if self.yonetici.calisiyor_mu(a["anahtar"])]
        if not calisan:
            self.yaz("Durdurulacak süreç yok.")
            return
        if not messagebox.askyesno(
                "Tüm süreçleri durdur",
                f"{len(calisan)} çalışan süreç kapatılacak. Devam edilsin mi?\n\n"
                "Araç hareket ediyorsa fiziksel acil durdurma düğmesini kullanın.",
                icon="warning", parent=self.kok):
            return
        self.sirali_calisiyor = False
        self.onay_olayi.set()
        self.yaz("Tüm süreçler durduruluyor…")
        threading.Thread(target=self._hepsini_durdur_is, daemon=True).start()

    def _hepsini_durdur_is(self):
        for adim in reversed(TUM_ADIMLAR):
            if self.yonetici.calisiyor_mu(adim["anahtar"]):
                self.yonetici.durdur(adim)
                self.yaz(f"  durduruldu: {adim['ad']}")
        self.yaz("Tüm süreçler durduruldu.")

    def harita_sec(self, harita, kullanici=True):
        """Sol paneldeki duran haritayi degistirir (QGIS acilmaz)."""
        if kullanici:
            self._otomatik_harita_secimi = False
            self.secilen_gps_rotasi = harita.get("surus_rotasi", harita["rota"])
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

    def _rota_secim_penceresi_kapat(self, pencere):
        try:
            pencere.destroy()
        except tk.TclError:
            pass

    def _butun_rotalari_ac(self):
        """Mevcut HTML editörünü bütün --rota-- katmanları açık şekilde aç."""
        rota_dizini = os.path.join(GPS_DIZIN, "rotalar")
        if not Harita._rota_havuzunu_oku():
            messagebox.showinfo("Rotalar", "navigation/rotalar içinde --rota--*.csv bulunamadı.", parent=self.kok)
            return
        if self._rota_web_sunucusu is None or self._rota_web_sunucusu.poll() is not None:
            try:
                self._rota_web_sunucusu = subprocess.Popen(
                    [sys.executable, "sunucu.py"], cwd=rota_dizini,
                    stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL, start_new_session=True)
            except OSError as e:
                messagebox.showerror("Rotalar", f"HTML rota görüntüleyicisi açılamadı: {e}", parent=self.kok)
                return
        self._rota_html_ac(0)

    def _rota_html_ac(self, deneme):
        """Yerel rota sunucusu hazır olduğunda varsayılan tarayıcıda aç."""
        try:
            import urllib.request
            with urllib.request.urlopen("http://127.0.0.1:8010/track_editor.html?tumRotalar=1", timeout=0.5):
                webbrowser.open("http://127.0.0.1:8010/track_editor.html?tumRotalar=1")
                return
        except Exception:
            if deneme >= 20:
                messagebox.showerror(
                    "Rotalar", "Yerel HTML rota sunucusu 5 saniye içinde açılamadı. "
                    "8010 portunun kullanımda olup olmadığını kontrol edin.", parent=self.kok)
                return
        self.kok.after(250, lambda: self._rota_html_ac(deneme + 1))

    def _konuma_gore_harita(self, lat, lon):
        if Harita._metre_uzaklik(lat, lon, 41.456, 31.798) < 25000:
            return harita_bul("zonguldak")
        if Harita._metre_uzaklik(lat, lon, 40.802, 29.430) < 25000:
            return harita_bul("gebze")
        return self.harita.harita

    def _haritayi_buyut(self):
        d = self.tele.durum
        lat, lon = d.get("lat"), d.get("lon")
        if lat is None or lon is None:
            lat, lon = self.harita.konum if self.harita.konum else (None, None)
        harita = (self._konuma_gore_harita(lat, lon) if lat is not None and lon is not None
                  else harita_bul("gebze"))
        p = tk.Toplevel(self.kok)
        p.title(f"Harita · {harita['ad']}")
        p.configure(bg=ARKA)
        p.geometry("1100x800")
        p.minsize(480, 360)
        buyuk = Harita(p, genislik=1000, yukseklik=700)
        buyuk.pack(fill="both", expand=True, padx=8, pady=8)
        buyuk.harita_yukle(harita)
        if lat is not None and lon is not None:
            buyuk.konum = (lat, lon)
            buyuk.fit_bounds(buyuk.rota + [(lat, lon)], padding=0.14)
        else:
            buyuk.konum_yok_uyarisini_gizle = True
            buyuk.fit_bounds(buyuk.rota + buyuk.pist, padding=0.12)
        p.bind("<Escape>", lambda _e: p.destroy())
        p.protocol("WM_DELETE_WINDOW", p.destroy)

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

    def _davranislar_ac(self):
        if (self._davranis_penceresi is not None
                and self._davranis_penceresi.winfo_exists()):
            self._davranis_penceresi.lift()
            return
        p = self._davranis_penceresi = tk.Toplevel(self.kok)
        p.title("OGACA · Davranışlar")
        p.configure(bg=ARKA)
        p.geometry("700x560")
        p.minsize(420, 400)
        p.protocol("WM_DELETE_WINDOW", self._davranis_penceresi_kapat)
        tk.Label(p, text="Rota davranışları", bg=ARKA, fg=MAVI,
                 font=self.baslik_font, anchor="w").pack(fill="x", padx=12, pady=(10, 2))
        tk.Label(p, text="Bekleme ve servis davranışlarını burada ekleyip düzenleyin.",
                 bg=ARKA, fg=SOLUK, font=self.kucuk_font, anchor="w").pack(
                     fill="x", padx=12, pady=(0, 8))
        ekle_satiri = tk.Frame(p, bg=ARKA)
        ekle_satiri.pack(fill="x", padx=10, pady=(0, 8))
        self.yeni_davranis = tk.StringVar(value="Bekle")
        tk.OptionMenu(ekle_satiri, self.yeni_davranis,
                      "Bekle", "Engel algılama açık", "Engel algılama kapalı",
                      "LiDAR açık", "LiDAR kapalı", "Geri vites", "İleri vites",
                      "Rota çiz").pack(side="left")
        tk.Button(ekle_satiri, text="Haritada ekle", command=self._davranis_ekle,
                  bg=MAVI, fg="white", relief="flat", padx=10,
                  font=self.kucuk_font).pack(side="left", padx=5)
        tk.Button(ekle_satiri, text="Hepsini Temizle", command=self._hepsini_temizle,
                  bg=KIRMIZI, fg="white", relief="flat", padx=10,
                  font=self.kucuk_font).pack(side="right")
        liste_dis, self.davranis_satirlari = self._kaydirilabilir_icerik(p)
        liste_dis.pack(fill="both", expand=True, padx=10, pady=(0, 10))
        p.bind("<Escape>", lambda _e: self._davranis_penceresi_kapat())
        self._davranis_listesi_tazele()

    def _davranis_penceresi_kapat(self):
        if self._davranis_penceresi is not None:
            try:
                self._davranis_penceresi.destroy()
            except tk.TclError:
                pass
        self._davranis_penceresi = None
        self.davranis_satirlari = None

    def _davranis_ekle(self):
        secim = self.yeni_davranis.get()
        if secim == "Rota çiz":
            self._rota_astar_baslat()
            return

        pencere, buyuk_harita = self._tam_ekran_harita(
            f"{secim}: haritada rota üzerindeki noktaya dokunun (ESC: iptal)")

        def secildi(lat, lon):
            pencere.destroy()
            if secim == "Bekle":
                saniye = simpledialog.askfloat(
                    "Bekleme süresi", "Bu noktada kaç saniye beklensin?",
                    minvalue=0.0, initialvalue=5.0, parent=self.kok)
                if saniye is None:
                    return
                self.harita.bekleme_noktasi_ekle(lat, lon, saniye)
            else:
                tur = self.davranis_turleri[secim]
                self.harita.aksiyon_noktasi_ekle(lat, lon, tur)
            self._davranis_listesi_tazele()

        buyuk_harita.secim_baslat(secildi)

    def _davranis_listesi_tazele(self):
        sayi = len(self.harita.bekleme_noktalari) + len(self.harita.aksiyon_noktalari)
        self.davranis_btn.configure(text=f"Davranışlar ({sayi})")
        if self.davranis_satirlari is None:
            return
        for child in self.davranis_satirlari.winfo_children():
            child.destroy()
        secenekler = list(self.davranis_turleri)
        satirlar = [("Bekle", i, n) for i, n in enumerate(self.harita.bekleme_noktalari)]
        satirlar += [("Aksiyon", i, n) for i, n in enumerate(self.harita.aksiyon_noktalari)]
        if not satirlar:
            tk.Label(self.davranis_satirlari, text="Henüz davranış noktası yok.",
                     bg=ARKA, fg=SOLUK, font=self.kucuk_font).pack(anchor="w")
            return
        dar_ekran = (self._davranis_penceresi.winfo_width()
                     if self._davranis_penceresi is not None else self.kok.winfo_width()) < 720
        for tip, index, nokta in satirlar:
            row = tk.Frame(self.davranis_satirlari, bg=KART)
            row.pack(fill="x", pady=2)
            lat, lon = nokta[:2]
            tk.Label(row, text=f"{lat:.5f}, {lon:.5f}", bg=KART, fg=YAZI,
                     anchor="w", font=self.kucuk_font).pack(
                         side="top" if dar_ekran else "left", fill="x" if dar_ekran else None,
                         padx=5)
            kontroller = tk.Frame(row, bg=KART)
            kontroller.pack(side="top" if dar_ekran else "left", fill="x" if dar_ekran else None,
                            expand=dar_ekran)
            if tip == "Bekle":
                secili = "Bekle"
                sure = tk.StringVar(value=f"{nokta[2]:g}")
                sure_girdisi = tk.Spinbox(kontroller, from_=0, to=3600, increment=1, width=5,
                                          textvariable=sure, command=lambda i=index, v=sure:
                                          self._bekleme_suresi_guncelle(i, v))
                sure_girdisi.pack(side="right", padx=3)
                sure_girdisi.bind("<Return>", lambda _e, i=index, v=sure:
                                   self._bekleme_suresi_guncelle(i, v))
                sure_girdisi.bind("<FocusOut>", lambda _e, i=index, v=sure:
                                   self._bekleme_suresi_guncelle(i, v))
            else:
                secili = next((ad for ad, kod in self.davranis_turleri.items()
                               if kod == nokta[2]), "Engel algılama açık")
            secim_var = tk.StringVar(value=secili)
            secici = ttk.Combobox(kontroller, textvariable=secim_var, values=secenekler,
                                  state="readonly", width=23)
            secici.pack(side="left", padx=4)
            secici.bind("<<ComboboxSelected>>",
                        lambda _e, t=tip, i=index, v=secim_var:
                        self._davranis_turu_degistir(t, i, v.get()))
            tk.Button(kontroller, text="Sil", command=lambda t=tip, i=index:
                      self._davranis_satiri_sil(t, i), bg="#4a3030", fg=YAZI,
                      relief="flat", padx=7, font=self.kucuk_font).pack(side="right", padx=4)

    def _bekleme_suresi_guncelle(self, index, var):
        try:
            deger = float(var.get())
            if deger < 0:
                return
        except (ValueError, tk.TclError):
            return
        if index < len(self.harita.bekleme_noktalari):
            self.harita.bekleme_noktasi_guncelle(index, deger)

    def _davranis_turu_degistir(self, eski_tip, index, yeni_ad):
        yeni_tur = self.davranis_turleri[yeni_ad]
        if eski_tip == "Bekle" and yeni_tur is None:
            return
        if eski_tip == "Bekle":
            lat, lon, _ = self.harita.bekleme_noktalari[index]
            self.harita.bekleme_noktasi_sil(index)
            self.harita.aksiyon_noktasi_ekle(lat, lon, yeni_tur)
        elif yeni_tur is None:
            lat, lon, _ = self.harita.aksiyon_noktalari[index]
            saniye = simpledialog.askfloat("Bekleme süresi", "Kaç saniye beklensin?",
                                           minvalue=0.0, initialvalue=5.0,
                                           parent=self.kok)
            if saniye is None:
                self._davranis_listesi_tazele()
                return
            self.harita.aksiyon_noktasi_sil(index)
            self.harita.bekleme_noktasi_ekle(lat, lon, saniye)
        else:
            self.harita.aksiyon_noktasi_guncelle(index, yeni_tur)
        self._davranis_listesi_tazele()

    def _davranis_satiri_sil(self, tip, index):
        if tip == "Bekle":
            self.harita.bekleme_noktasi_sil(index)
        else:
            self.harita.aksiyon_noktasi_sil(index)
        self._davranis_listesi_tazele()

    def _hepsini_temizle(self):
        if self.yonetici.calisiyor_mu("gps"):
            messagebox.showwarning(
                "Temizleme yapılamadı",
                "GPS rota servisi çalışırken hedef rotayı silemezsiniz. Önce GPS servisini durdurun.",
                parent=self.kok)
            return
        if not messagebox.askyesno(
                "Rota ve davranışları temizle",
                "Tüm bekleme/aksiyon noktaları ve çizilmiş rota silinecek. "
                "gps_log.csv hedef rotası da temizlenecek. Devam edilsin mi?",
                icon="warning", parent=self.kok):
            return
        self.harita.hepsini_temizle()
        self._davranis_listesi_tazele()
        self.yaz("Tüm davranış noktaları ve çizilmiş hedef rota temizlendi.")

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

    def _rota_astar_baslat(self):
        """Kullanıcının belirlediği ara nokta sayısıyla A* rota planla."""
        ara_nokta_sayisi = simpledialog.askinteger(
            "Rota noktası sayısı",
            "Kaç ara nokta seçilsin?\nBaşlangıç ve bitiş noktaları ayrıca eklenir.",
            initialvalue=3, minvalue=0, maxvalue=20, parent=self.kok)
        if ara_nokta_sayisi is None:
            return
        toplam_nokta = ara_nokta_sayisi + 2
        nokta_adlari = (["Başlangıç"]
                        + [f"{i}. ara nokta" for i in range(1, ara_nokta_sayisi + 1)]
                        + ["Bitiş"])
        tum_yollar = list(Harita._rota_havuzunu_oku().values())
        referans = None
        if self.harita.harita.get("anahtar") == "kayit":
            referans = self.harita.konum
        referans_noktalari = self.harita.rota or self.harita.pist
        if not referans and referans_noktalari:
            referans = (sum(p[0] for p in referans_noktalari) / len(referans_noktalari),
                        sum(p[1] for p in referans_noktalari) / len(referans_noktalari))
        if not referans:
            referans = self.harita.konum
        if referans:
            yollar = []
            for yol in tum_yollar:
                merkez = (sum(p[0] for p in yol) / len(yol),
                          sum(p[1] for p in yol) / len(yol))
                if Harita._metre_uzaklik(*referans, *merkez) <= 30000:
                    yollar.append(yol)
        else:
            yollar = tum_yollar
        planlayici = YolAgi(yollar)
        if not planlayici.komsular:
            messagebox.showwarning(
                "Rota çiz", "navigation/rotalar içindeki yarış rotalarında kullanılabilir yol verisi yok.",
                parent=self.kok)
            return

        pencere, buyuk_harita = self._tam_ekran_harita(
            f"Sırayla {toplam_nokta} nokta seçin: " + " → ".join(nokta_adlari))
        ag_noktalari = [n for yol in yollar for n in yol]
        # Arka plan/şehir haritası A* düğümüne katılmaz ve seçim ekranında çizilmez.
        buyuk_harita.rota = []
        buyuk_harita.pist = []
        buyuk_harita.rota_aglari = yollar
        buyuk_harita.sinirlar = None
        buyuk_harita.konum = self.harita.konum
        buyuk_harita.yon = self.harita.yon
        buyuk_harita.fit_bounds(ag_noktalari, padding=0.08)
        noktalar = []
        baslik = tk.Label(pencere, text=f"Sırayla {toplam_nokta} nokta seçin: "
                          + " → ".join(nokta_adlari),
                          bg=ARKA, fg=SARI, font=self.kucuk_font)
        baslik.pack(fill="x", padx=10, pady=4)
        cubuk = tk.Frame(pencere, bg=ARKA)
        cubuk.pack(fill="x", padx=10, pady=(0, 8))

        def iptal():
            buyuk_harita._rota_nokta_callback = None
            pencere.destroy()

        def geri_al():
            if noktalar:
                noktalar.pop()
                buyuk_harita.rota_noktalari_guncelle(noktalar)
                buyuk_harita.planlanan_rota_guncelle([])
                baslik.configure(text=f"{len(noktalar)}/{toplam_nokta} nokta seçildi; "
                                  f"sıradaki: {nokta_adlari[len(noktalar)]}.", fg=SARI)

        def hesapla():
            if len(noktalar) != toplam_nokta:
                messagebox.showinfo(
                    "Rota çiz",
                    f"Rota için {toplam_nokta} nokta gerekir; şu an {len(noktalar)} seçildi.",
                    parent=pencere)
                return
            rota = planlayici.sirali_rota(noktalar)
            if not rota:
                messagebox.showwarning(
                    "Rota bulunamadı",
                    "En az iki ardışık nokta arasında yol üzerinde bağlantı bulunamadı. "
                    "Noktaları yol çizgilerine daha yakın seçip tekrar deneyin.",
                    parent=pencere)
                return
            rota = siklastir_rota(rota, aralik_m=0.5)
            buyuk_harita.planlanan_rota_guncelle(rota)
            pencere.destroy()
            self._rota_olustur_kaydet(rota, noktalar)

        def nokta_secildi(lat, lon):
            if len(noktalar) >= toplam_nokta:
                return
            yakin = planlayici.en_yakin((lat, lon), en_fazla_m=40.0)
            if yakin is None:
                messagebox.showinfo(
                    "Yol çizgisine yakın seçin",
                    "Seçilen yer kayıtlı --rota-- çizgilerinden 40 metreden uzak. "
                    "İşareti renkli rota çizgilerinin üzerine koyun.", parent=pencere)
                return
            noktalar.append(yakin)
            buyuk_harita.rota_noktalari_guncelle(noktalar)
            tamam = ("Tüm noktalar seçildi; A* rotasını hesaplayın."
                     if len(noktalar) == toplam_nokta
                     else f"Sıradaki: {nokta_adlari[len(noktalar)]}")
            baslik.configure(text=f"{len(noktalar)}/{toplam_nokta} seçildi · {tamam}")

        tk.Button(cubuk, text="Geri al", command=geri_al, bg=KART, fg=YAZI,
                  relief="flat", padx=10).pack(side="left", padx=4)
        tk.Button(cubuk, text="A* hesapla ve kaydet", command=hesapla,
                  bg=MAVI, fg="white", relief="flat", padx=10).pack(side="left", padx=4)
        tk.Button(cubuk, text="İptal", command=iptal, bg=KART, fg=YAZI,
                  relief="flat", padx=10).pack(side="left", padx=4)
        pencere.protocol("WM_DELETE_WINDOW", iptal)
        pencere.bind("<Escape>", lambda _e: iptal())
        buyuk_harita.rota_nokta_secimi_baslat(nokta_secildi)

    def _rota_olustur_kaydet(self, rota, kontrol_noktalari=None):
        if not rota:
            self.yaz("Rota olusturma: hic nokta secilmedi, kaydedilmedi.")
            return
        if not messagebox.askyesno(
                "Rota kaydet",
                f"{len(rota)} nokta A* sürüş rotası olarak buraya kaydedilsin mi?\n"
                f"{os.path.abspath(GPS_LOG_CSV)}",
                parent=self.kok):
            self.yaz("Rota olusturma iptal edildi (kaydetme onaylanmadi).")
            return
        hedef = os.path.abspath(GPS_LOG_CSV)
        gecici = hedef + ".tmp"
        with open(gecici, "w", newline="", encoding="utf-8") as f:
            yazici = csv.writer(f)
            yazici.writerow(["timestamp", "lat", "lon", "alt_m", "heading"])
            for lat, lon in rota:
                yazici.writerow([f"{time.time():.2f}", f"{lat:.7f}", f"{lon:.7f}",
                                 "0.00", "0.00"])
        os.replace(gecici, hedef)
        self.harita.rota = list(rota) if self.harita.harita.get("anahtar") == "kayit" else self.harita.rota
        self.harita.rota_kontrol_noktalari = list(kontrol_noktalari or [])
        self.harita.planlanan_rota_guncelle(rota)
        self.secilen_gps_rotasi = hedef
        self.yaz(f"Rota olusturuldu: {len(rota)} nokta -> {hedef}")

    # ------------------------------------------------------- sirali akis
    def sirayla_baslat(self):
        if self.sirali_calisiyor:
            self.yaz("Sirali baslatma zaten suruyor.")
            return
        self.sirali_calisiyor = True
        self.sirali_btn.configure(state="disabled", text="Başlatılıyor…")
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
                state="normal", text=f"Sırayla başlat (1–{len(ADIMLAR)})"))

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
                hata_metinleri = adim.get("hazir_hata_metin", ())
                hata = next((h for h in hata_metinleri
                             if any(h in satir for satir in satirlar)), None)
                if hata:
                    self.yaz(f"  HATA: {adim['ad']} hazir olamadi: {hata}")
                    aciklama = adim.get("hazir_hata_aciklama")
                    if aciklama:
                        self.yaz(f"  COZUM: {aciklama}")
                    return False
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
        if self._otomatik_harita_secimi:
            d = self.tele.durum
            lat, lon = d.get("lat"), d.get("lon")
            secilecek = (self._konuma_gore_harita(lat, lon)
                         if lat is not None and lon is not None else harita_bul("gebze"))
            if self.harita.harita.get("anahtar") != secilecek["anahtar"]:
                self.harita_sec(secilecek, kullanici=False)
        self._kayit_sehirini_guncelle()
        if self._ayar_penceresi is not None and self._ayar_penceresi.winfo_exists():
            self._ayar_konum_metni.set(self._konum_ozeti())
            self._ayar_servis_metni.set(self._ayar_servis_ozeti())
        self._konsolu_tazele()
        self.kok.after(400, self._tik)

    def _durumlari_tazele(self):
        for adim in TUM_ADIMLAR:
            s = self.yonetici.surecler.get(adim["anahtar"])
            satir = self.satirlar[adim["anahtar"]]
            if satir.get("anahtar") is not None:
                satir["anahtar"].set(bool(s is not None and s.calisiyor()))
            if s is None:
                satir["durum"].configure(fg=SOLUK)
                satir["sure"].configure(text="Kapalı", fg=SOLUK)
            elif s.calisiyor():
                satir["durum"].configure(fg=YESIL)
                satir["sure"].configure(
                    text=f"Çalışıyor · {self._sure_metni(s.sure())}", fg=YESIL)
            elif s.bitis_kodu in (0, None):
                satir["durum"].configure(fg=SOLUK)
                satir["sure"].configure(text="Tamamlandı", fg=SOLUK)
            else:
                satir["durum"].configure(fg=KIRMIZI)
                satir["sure"].configure(text=f"Hata · {s.bitis_kodu}", fg=KIRMIZI)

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
                    "Çıkış",
                    f"{len(calisan)} süreç çalışıyor. Arayüz kapanınca "
                    "hepsi durdurulacak.\n\nÇıkılsın mı?\n\n"
                    "Araç hareket ediyorsa fiziksel acil durdurma düğmesini kullanın.",
                    parent=self.kok, icon="warning"):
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
        if self._servo_ayar_penceresi is not None:
            self._servo_ayar_penceresi.kaldir()
            self._servo_ayar_penceresi = None
        self.yonetici.hepsini_oldur()
        if self._rota_web_sunucusu is not None and self._rota_web_sunucusu.poll() is None:
            try:
                self._rota_web_sunucusu.terminate()
            except OSError:
                pass
        try:
            self.tele.kapat()
        except Exception:
            pass
        try:
            self.tcp_sunucu.kapat()
        except Exception:
            pass
        try:
            self.kok.destroy()
        except Exception:
            pass


def main():
    kok = tk.Tk()
    uygulama = Arayuz(kok)
    uygulama.yaz("Uygulama acildi; hicbir robot adimi otomatik baslatilmadi.")
    uygulama.harita_sec(harita_bul("gebze"), kullanici=False)
    uygulama.sec("arayuz")
    kok.mainloop()


if __name__ == "__main__":
    main()
