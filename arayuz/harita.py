"""GPS haritasi: secili rota + arka plan + anlik arac konumu (Tk Canvas).

Hangi CSV'nin cizilecegi adimlar.HARITALAR listesinden gelir (GEBZE /
ZONGULDAK / KAYIT). En-boy orani korunur: enlem/boylam metre karsiligi
cos(lat) ile duzeltilir.
"""

import csv
import math
import os
import time
import tkinter as tk

from adimlar import HARITALAR

LOGLAR_DIZIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "loglar")
STABLE_GPS_CSV = os.path.join(LOGLAR_DIZIN, "nav2_stable_gps.csv")
ESCAPE_GPS_CSV = os.path.join(LOGLAR_DIZIN, "nav2_escape_gps.csv")

KENAR = 14          # piksel bosluk
IZ_SINIRI = 600     # ekranda tutulan gecmis konum sayisi
UZAK_ESIK_M = 2000  # konum rotadan bu kadar uzaksa harita esnetilmez


def csv_oku(yol):
    """(lat, lon) listesi. Iki formati da destekler (bkz. gps/main.py)."""
    noktalar = []
    try:
        with open(yol, newline="") as f:
            okuyucu = csv.reader(f)
            next(okuyucu, None)          # baslik
            for satir in okuyucu:
                try:
                    if len(satir) >= 5:
                        lat, lon = float(satir[1]), float(satir[2])
                    else:
                        lat, lon = float(satir[0]), float(satir[1])
                except (ValueError, IndexError):
                    continue
                if abs(lat) < 1.0 or abs(lon) < 1.0:
                    continue
                noktalar.append((lat, lon))
    except FileNotFoundError:
        pass
    return noktalar


class Harita(tk.Canvas):
    def __init__(self, ust, genislik=340, yukseklik=300, **kw):
        super().__init__(ust, width=genislik, height=yukseklik,
                         bg="#101010", highlightthickness=0, **kw)
        self.iz = []                 # aracin gectigi noktalar
        self.konum = None            # (lat, lon)
        self.yon = None              # derece
        self.disarda = False         # konum secili haritanin cok disinda mi
        self.harita = None
        self.rota = []
        self.pist = []
        self.sinirlar = None
        self.stable_gps = []         # Nav2'nin verdigi GPS rotasi [(lat, lon), ...]
        self.stable_gps_id = None
        self.escape_gps = []         # Nav2'nin engelden kacis GPS rotasi
        self.escape_gps_id = None
        self.harita_yukle(HARITALAR[0])
        self.bind("<Configure>", lambda e: self.ciz())

    # -------------------------------------------------------------- harita
    def harita_yukle(self, harita):
        """Duran haritayi (rota + arka plan) degistirir."""
        self.harita = harita
        self.rota = csv_oku(harita["rota"])
        self.pist = csv_oku(harita["arka"]) if harita.get("arka") else []
        self.iz.clear()              # eski pistin izi yeni haritada anlamsiz
        self.disarda = False
        self.sinirlar = self._sinir_hesapla()
        self.ciz()
        return len(self.rota)

    # ----------------------------------------------------------- projeksiyon
    def _sinir_hesapla(self):
        noktalar = self.rota + self.pist
        if not noktalar:
            return None
        lats = [p[0] for p in noktalar]
        lons = [p[1] for p in noktalar]
        return (min(lats), max(lats), min(lons), max(lons))

    def _xy(self, lat, lon):
        if not self.sinirlar:
            return None
        lat_min, lat_max, lon_min, lon_max = self.sinirlar
        g = max(self.winfo_width(), 60)
        y = max(self.winfo_height(), 60)

        orta = math.radians((lat_min + lat_max) / 2.0)
        span_x = max((lon_max - lon_min) * math.cos(orta), 1e-9)
        span_y = max(lat_max - lat_min, 1e-9)
        olcek = min((g - 2 * KENAR) / span_x, (y - 2 * KENAR) / span_y)

        off_x = (g - span_x * olcek) / 2.0
        off_y = (y - span_y * olcek) / 2.0
        px = off_x + (lon - lon_min) * math.cos(orta) * olcek
        py = off_y + (lat_max - lat) * olcek
        return px, py

    # --------------------------------------------------------------- guncelle
    def guncelle(self, lat, lon, yon=None):
        """Anlik konumu isler.

        Konum secili haritanin biraz disindaysa sinirlar buyutulur; COK
        uzaktaysa (baska sehir) harita esnetilmez, sadece uyari yazilir -
        yoksa pist ekranda noktaya duserdi.
        """
        if lat is None or lon is None:
            self.konum = None
            self.ciz()
            return
        self.konum = (lat, lon)
        self.yon = yon

        if self.sinirlar is None:
            pay = 0.0005
            self.sinirlar = (lat - pay, lat + pay, lon - pay, lon + pay)
            self.disarda = False
        else:
            lat_min, lat_max, lon_min, lon_max = self.sinirlar
            uzaklik = self._kutuya_uzaklik(lat, lon)
            self.disarda = uzaklik > UZAK_ESIK_M
            if not self.disarda and not (lat_min <= lat <= lat_max
                                         and lon_min <= lon <= lon_max):
                self.sinirlar = (min(lat_min, lat), max(lat_max, lat),
                                 min(lon_min, lon), max(lon_max, lon))

        if not self.disarda and (not self.iz or self._uzak(self.iz[-1], (lat, lon))):
            self.iz.append((lat, lon))
            if len(self.iz) > IZ_SINIRI:
                self.iz.pop(0)
        self.ciz()

    def nav2_gps_guncelle(self, stable_noktalar, stable_id, escape_noktalar, escape_id):
        """Nav2'nin verdigi GPS rotalarini isler: cizer ve diske kaydeder."""
        degisti = False
        if stable_id is not None and stable_id != self.stable_gps_id:
            self.stable_gps_id = stable_id
            self.stable_gps = [tuple(p) for p in (stable_noktalar or [])]
            self._gps_rota_kaydet(STABLE_GPS_CSV, "stable", stable_id, self.stable_gps)
            degisti = True
        if escape_id is not None and escape_id != self.escape_gps_id:
            self.escape_gps_id = escape_id
            self.escape_gps = [tuple(p) for p in (escape_noktalar or [])]
            self._gps_rota_kaydet(ESCAPE_GPS_CSV, "escape", escape_id, self.escape_gps)
            degisti = True
        if degisti:
            for lat, lon in self.stable_gps + self.escape_gps:
                if self.sinirlar is None:
                    self.sinirlar = (lat, lat, lon, lon)
                else:
                    lat_min, lat_max, lon_min, lon_max = self.sinirlar
                    self.sinirlar = (min(lat_min, lat), max(lat_max, lat),
                                     min(lon_min, lon), max(lon_max, lon))
            self.ciz()

    @staticmethod
    def _gps_rota_kaydet(dosya, etiket, route_id, noktalar):
        try:
            os.makedirs(LOGLAR_DIZIN, exist_ok=True)
            with open(dosya, "a", newline="") as f:
                yazici = csv.writer(f)
                yazici.writerow([f"# {etiket} route_id={route_id}",
                                 time.strftime("%Y-%m-%d %H:%M:%S")])
                for lat, lon in noktalar:
                    yazici.writerow([lat, lon])
        except OSError:
            pass

    def _kutuya_uzaklik(self, lat, lon):
        """Konumun harita sinirlarina metre cinsinden uzakligi (kabaca)."""
        lat_min, lat_max, lon_min, lon_max = self.sinirlar
        d_lat = max(lat_min - lat, 0.0, lat - lat_max)
        d_lon = max(lon_min - lon, 0.0, lon - lon_max)
        m_lat = d_lat * 111320.0
        m_lon = d_lon * 111320.0 * math.cos(math.radians(lat))
        return math.hypot(m_lat, m_lon)

    @staticmethod
    def _uzak(a, b, esik=1e-6):
        return abs(a[0] - b[0]) > esik or abs(a[1] - b[1]) > esik

    def izi_temizle(self):
        self.iz.clear()
        self.ciz()

    # ------------------------------------------------------------------ cizim
    def ciz(self):
        self.delete("all")
        if self.sinirlar is None:
            ad = self.harita["ad"] if self.harita else "?"
            self.create_text(self.winfo_width() / 2, self.winfo_height() / 2,
                             text=f"{ad}: rota CSV okunamadi", fill="#777",
                             font=("DejaVu Sans", 9))
            return

        # pist kenarlari (gri arka plan) - suruse etkisi yok, sadece gorsel
        for lat, lon in self.pist:
            nokta = self._xy(lat, lon)
            if nokta:
                x, y = nokta
                self.create_oval(x - 1, y - 1, x + 1, y + 1,
                                 fill="#4a4a4a", outline="")

        # rota (sari) - nokta nokta cizilir (QGIS'teki "konumlar" katmani gibi);
        # cizgiyle birlestirmek CSV'deki gidis-donus/ust uste binen turlarda
        # capraz karalamaya donusuyordu
        for lat, lon in self.rota:
            nokta = self._xy(lat, lon)
            if not nokta:
                continue
            x, y = nokta
            self.create_oval(x - 1.5, y - 1.5, x + 1.5, y + 1.5,
                             fill="#c9a227", outline="")

        # Nav2'nin verdigi GPS rotasi (turkuaz)
        onceki = None
        for lat, lon in self.stable_gps:
            nokta = self._xy(lat, lon)
            if not nokta:
                continue
            if onceki:
                self.create_line(onceki[0], onceki[1], nokta[0], nokta[1],
                                 fill="#39c5cf", width=2)
            onceki = nokta

        # Nav2'nin engelden kacis GPS rotasi (sari, ayri)
        onceki = None
        for lat, lon in self.escape_gps:
            nokta = self._xy(lat, lon)
            if not nokta:
                continue
            if onceki:
                self.create_line(onceki[0], onceki[1], nokta[0], nokta[1],
                                 fill="#eda100", width=2, dash=(2, 2))
            onceki = nokta

        # gidilen iz (mavi)
        onceki = None
        for lat, lon in self.iz:
            nokta = self._xy(lat, lon)
            if not nokta:
                continue
            if onceki:
                self.create_line(onceki[0], onceki[1], nokta[0], nokta[1],
                                 fill="#388bfd", width=2)
            onceki = nokta

        # harita adi
        if self.harita:
            self.create_text(8, 10, text=self.harita["ad"], fill="#8b949e",
                             anchor="w", font=("DejaVu Sans", 8, "bold"))

        # arac
        if self.disarda and self.konum:
            self.create_text(self.winfo_width() / 2, 24,
                             text="konum bu haritanin disinda",
                             fill="#d29922", font=("DejaVu Sans", 8))
        elif self.konum:
            nokta = self._xy(*self.konum)
            if nokta:
                x, y = nokta
                self.create_oval(x - 5, y - 5, x + 5, y + 5,
                                 fill="#f85149", outline="#ffffff")
                if self.yon is not None:
                    r = math.radians(self.yon)
                    self.create_line(x, y,
                                     x + 22 * math.sin(r), y - 22 * math.cos(r),
                                     fill="#f85149", width=2, arrow="last")
        else:
            self.create_text(self.winfo_width() / 2, 12,
                             text="konum yok", fill="#d29922",
                             font=("DejaVu Sans", 8))

        # olcek cubugu (yaklasik 10 m)
        self._olcek_ciz()

    def _olcek_ciz(self):
        if not self.sinirlar:
            return
        lat_min, lat_max, lon_min, lon_max = self.sinirlar
        orta_lat = (lat_min + lat_max) / 2.0
        a = self._xy(orta_lat, lon_min)
        b = self._xy(orta_lat, lon_max)
        if not a or not b:
            return
        metre = (lon_max - lon_min) * 111320.0 * math.cos(math.radians(orta_lat))
        piksel = abs(b[0] - a[0])
        if metre <= 0 or piksel <= 0:
            return
        px_10m = piksel * (10.0 / metre)
        if not (5 < px_10m < self.winfo_width() - 40):
            return
        y = self.winfo_height() - 10
        self.create_line(10, y, 10 + px_10m, y, fill="#888", width=2)
        self.create_text(12 + px_10m, y - 7, text="10 m", fill="#888",
                         anchor="w", font=("DejaVu Sans", 7))
