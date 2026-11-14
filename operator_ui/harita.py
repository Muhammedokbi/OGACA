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

from adimlar import GPS_DIZIN, HARITALAR

LOGLAR_DIZIN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "loglar")
STABLE_GPS_CSV = os.path.join(LOGLAR_DIZIN, "nav2_stable_gps.csv")
ESCAPE_GPS_CSV = os.path.join(LOGLAR_DIZIN, "nav2_escape_gps.csv")
# ONCEDEN sabit "~/OGACA/..." idi - ayni repo'nun ~/OGACA ve ~/Videos/OGACA
# gibi birden fazla kopyasi oldugunda YANLIS kopyayi okuyup/yazabiliyordu
# (bkz. adimlar.py'deki ayni sorunun GPS_DIZIN ile cozumu). Artik hangi
# kopyadan calistirilirsa o kopyanin navigation/ klasoru kullanilir.
# navigation/ dizininde - navigation/main.py da AYNI dosyayi okuyup o noktalarda bekliyor.
BEKLEME_CSV = os.path.join(GPS_DIZIN, "bekleme_noktalari.csv")
# "engel_kapat"/"engel_ac"/"lidar_kapat"/"lidar_ac" turunde noktalar -
# bekleme_noktalari ile AYNI desen, tek fark saniye yerine bir "tur" metni
# tasimasi. navigation/main.py bu noktalari okuyup gectiginde ZED-engel/rslidar'i
# ACIP/KAPATIR (bkz. main.py read_aksiyon_noktalari).
AKSIYON_CSV = os.path.join(GPS_DIZIN, "aksiyon_noktalari.csv")
AKSIYON_RENK = {
    "engel_kapat": "#ff4d4d",
    "engel_ac": "#4dff88",
    "lidar_kapat": "#ffb84d",
    "lidar_ac": "#4dd2ff",
    "geri_vites": "#ff66cc",
    "ileri_vites": "#66d9ff",
}
AKSIYON_KISA_AD = {
    "engel_kapat": "ENGEL KAPAT",
    "engel_ac": "ENGEL AC",
    "lidar_kapat": "LIDAR KAPAT",
    "lidar_ac": "LIDAR AC",
    "geri_vites": "GERI VITES",
    "ileri_vites": "ILERI VITES",
}
# rota olusturucu: kayitli tur/park CSV'lerinin havuzu
ROTA_HAVUZU_DIZIN = os.path.join(GPS_DIZIN, "rotalar")
GPS_LOG_CSV = os.path.join(GPS_DIZIN, "gps_log.csv")

KENAR = 24          # piksel bosluk; daha uzak varsayilan gorunum
IZ_SINIRI = 600     # ekranda tutulan gecmis konum sayisi
UZAK_ESIK_M = 2000  # konum rotadan bu kadar uzaksa harita esnetilmez
HARITA_DONUS_DERECE = 130.0  # CANLI KONUM gorunumu bu kadar (saat yonunde) dondurulur


def _ayrac_algila(yol):
    """navigation/main.py'deki ayni isimli fonksiyonla ayni sebep: dosya bazen
    virgul yerine TAB ile ayrilmis geliyor, otomatik tespit ediyoruz."""
    try:
        with open(yol, newline="") as f:
            ilk_satir = f.readline()
    except FileNotFoundError:
        return ","
    return "\t" if ilk_satir.count("\t") > ilk_satir.count(",") else ","


def csv_oku(yol):
    """(lat, lon) listesi. Iki formati da destekler (bkz. navigation/main.py)."""
    noktalar = []
    try:
        with open(yol, newline="") as f:
            okuyucu = csv.reader(f, delimiter=_ayrac_algila(yol))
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
        self.konum_yok_uyarisini_gizle = False
        self.yon = None              # derece
        self.disarda = False         # konum secili haritanin cok disinda mi
        self.harita = None
        self.rota = []
        self.pist = []
        self.rota_aglari = []         # A* / kayitli rota katmanlari, yalniz rota cizgileri
        self.sinirlar = None
        self.stable_gps = []         # Nav2'nin verdigi GPS rotasi [(lat, lon), ...]
        self.stable_gps_id = None
        self.escape_gps = []         # Nav2'nin engelden kacis GPS rotasi
        self.escape_gps_id = None
        self.bekleme_noktalari = []  # [(lat, lon, saniye), ...] haritada isaretlenir
        self.aksiyon_noktalari = []  # [(lat, lon, tur), ...] - bkz. AKSIYON_RENK
        self.cizilen_rota = []
        self.rota_kontrol_noktalari = []
        self._rota_nokta_callback = None
        self._secim_callback = None  # None degilse: sonraki tikta rotadan en yakin nokta secilir
        self._bekleme_secim_callback = None  # None degilse: sonraki tikta EN YAKIN bekleme noktasi secilir
        self._aksiyon_secim_callback = None  # None degilse: sonraki tikta EN YAKIN aksiyon noktasi secilir
        # rota olusturucu (kayitli --rota--*.csv turlarindan tiklayarak rota kurma)
        self.rota_olustur_aktif = False
        self.rota_olustur_dosyalar = {}     # dosya adi -> [(lat, lon), ...]
        self.rota_olustur_secili = []       # olusturulan rota [(lat, lon), ...] tiklama sirasinda
        self.harita_yukle(HARITALAR[0])
        self.bind("<Configure>", lambda e: self.ciz())
        self.bind("<Button-1>", self._tiklandi)

    def secim_baslat(self, callback):
        """Sonraki harita tikinda rotadan EN YAKIN noktayi bulup
        callback(lat, lon) ile bildirir. Bekleme noktasi eklemek icin."""
        self._secim_callback = callback

    def bekleme_secim_baslat(self, callback):
        """Sonraki harita tikinda MEVCUT bekleme noktalarindan EN YAKINI
        bulup callback(indeks) ile bildirir. Silmek icin."""
        self._bekleme_secim_callback = callback

    def aksiyon_secim_baslat(self, callback):
        """Sonraki harita tikinda MEVCUT aksiyon noktalarindan EN YAKINI
        bulup callback(indeks) ile bildirir. Silmek icin."""
        self._aksiyon_secim_callback = callback

    def rota_nokta_secimi_baslat(self, callback):
        """Sonraki tiklari sirali rota kontrol noktasi olarak bildirir."""
        self._rota_nokta_callback = callback

    def _tiklandi(self, olay):
        if self._rota_nokta_callback is not None:
            koordinat = self._pikselden_koordinata(olay.x, olay.y)
            if koordinat:
                self._rota_nokta_callback(*koordinat)
        elif self.rota_olustur_aktif:
            # rota olusturucu: tiklanan en yakin kayitli noktayi rotaya ekler
            # (sira: kullanicinin tikladigi sira - basit, dallanma yok)
            en_yakin_nokta, en_yakin_uzaklik = None, float("inf")
            for noktalar in self.rota_olustur_dosyalar.values():
                for plat, plon in noktalar:
                    nokta = self._xy(plat, plon)
                    if nokta is None:
                        continue
                    uzaklik = math.hypot(nokta[0] - olay.x, nokta[1] - olay.y)
                    if uzaklik < en_yakin_uzaklik:
                        en_yakin_uzaklik, en_yakin_nokta = uzaklik, (plat, plon)
            if en_yakin_nokta is not None:
                if not self.rota_olustur_secili or self.rota_olustur_secili[-1] != en_yakin_nokta:
                    self.rota_olustur_secili.append(en_yakin_nokta)
                    self.ciz()
        elif self._secim_callback is not None:
            if not self.rota:
                self._secim_callback = None
                return
            en_yakin, en_yakin_uzaklik = None, float("inf")
            for lat, lon in self.rota:
                nokta = self._xy(lat, lon)
                if nokta is None:
                    continue
                uzaklik = math.hypot(nokta[0] - olay.x, nokta[1] - olay.y)
                if uzaklik < en_yakin_uzaklik:
                    en_yakin_uzaklik = uzaklik
                    en_yakin = (lat, lon)
            geri_cagri = self._secim_callback
            self._secim_callback = None
            if en_yakin is not None:
                geri_cagri(*en_yakin)
        elif self._bekleme_secim_callback is not None:
            en_yakin_i, en_yakin_uzaklik = None, float("inf")
            for i, (lat, lon, _) in enumerate(self.bekleme_noktalari):
                nokta = self._xy(lat, lon)
                if nokta is None:
                    continue
                uzaklik = math.hypot(nokta[0] - olay.x, nokta[1] - olay.y)
                if uzaklik < en_yakin_uzaklik:
                    en_yakin_uzaklik = uzaklik
                    en_yakin_i = i
            geri_cagri = self._bekleme_secim_callback
            self._bekleme_secim_callback = None
            if en_yakin_i is not None and en_yakin_uzaklik < 20:  # piksel tolerans
                geri_cagri(en_yakin_i)
        elif self._aksiyon_secim_callback is not None:
            en_yakin_i, en_yakin_uzaklik = None, float("inf")
            for i, (lat, lon, _) in enumerate(self.aksiyon_noktalari):
                nokta = self._xy(lat, lon)
                if nokta is None:
                    continue
                uzaklik = math.hypot(nokta[0] - olay.x, nokta[1] - olay.y)
                if uzaklik < en_yakin_uzaklik:
                    en_yakin_uzaklik = uzaklik
                    en_yakin_i = i
            geri_cagri = self._aksiyon_secim_callback
            self._aksiyon_secim_callback = None
            if en_yakin_i is not None and en_yakin_uzaklik < 20:  # piksel tolerans
                geri_cagri(en_yakin_i)

    # -------------------------------------------------------------- harita
    def harita_yukle(self, harita):
        """Duran haritayi (rota + arka plan) degistirir."""
        self.harita = harita
        self.rota = csv_oku(harita["rota"])
        self.pist = csv_oku(harita["arka"]) if harita.get("arka") else []
        self.rota_aglari = []
        self.iz.clear()              # eski pistin izi yeni haritada anlamsiz
        self.disarda = False
        self.sinirlar = self._sinir_hesapla()
        self.bekleme_noktalari = self._bekleme_noktalarini_oku()
        self.aksiyon_noktalari = self._aksiyon_noktalarini_oku()
        self.cizilen_rota = []
        self.rota_kontrol_noktalari = []
        self.ciz()
        return len(self.rota)

    def hepsini_temizle(self):
        """Davranis CSV'lerini ve kullanicinin kaydettigi hedef rotayi siler."""
        self.bekleme_noktalari.clear()
        self.aksiyon_noktalari.clear()
        self.cizilen_rota.clear()
        self.rota_kontrol_noktalari.clear()
        self.rota_olustur_iptal()
        for dosya in (BEKLEME_CSV, AKSIYON_CSV, GPS_LOG_CSV):
            try:
                os.remove(dosya)
            except FileNotFoundError:
                pass
        if self.harita and self.harita.get("anahtar") == "kayit":
            self.rota = []
            self.sinirlar = self._sinir_hesapla()
        self.iz.clear()
        self._secim_callback = None
        self._bekleme_secim_callback = None
        self._aksiyon_secim_callback = None
        self._rota_nokta_callback = None
        self.ciz()

    # ------------------------------------------------------ bekleme noktalari
    @staticmethod
    def _bekleme_noktalarini_oku():
        noktalar = []
        try:
            with open(BEKLEME_CSV, newline="") as f:
                okuyucu = csv.reader(f)
                next(okuyucu, None)
                for satir in okuyucu:
                    try:
                        noktalar.append(
                            (float(satir[0]), float(satir[1]), float(satir[2])))
                    except (ValueError, IndexError):
                        continue
        except FileNotFoundError:
            pass
        return noktalar

    def bekleme_noktasi_ekle(self, lat, lon, saniye):
        self.bekleme_noktalari.append((lat, lon, saniye))
        yeni_dosya = not os.path.isfile(BEKLEME_CSV)
        os.makedirs(os.path.dirname(BEKLEME_CSV), exist_ok=True)
        with open(BEKLEME_CSV, "a", newline="") as f:
            yazici = csv.writer(f)
            if yeni_dosya:
                yazici.writerow(["lat", "lon", "saniye"])
            yazici.writerow([lat, lon, saniye])
        self.ciz()

    def bekleme_noktasi_guncelle(self, indeks, saniye):
        lat, lon, _ = self.bekleme_noktalari[indeks]
        self.bekleme_noktalari[indeks] = (lat, lon, saniye)
        self._bekleme_csv_kaydet()
        self.ciz()

    def _bekleme_csv_kaydet(self):
        os.makedirs(os.path.dirname(BEKLEME_CSV), exist_ok=True)
        with open(BEKLEME_CSV, "w", newline="") as f:
            yazici = csv.writer(f)
            yazici.writerow(["lat", "lon", "saniye"])
            yazici.writerows(self.bekleme_noktalari)

    def bekleme_noktasi_sil(self, indeks):
        if not (0 <= indeks < len(self.bekleme_noktalari)):
            return
        silinen = self.bekleme_noktalari.pop(indeks)
        os.makedirs(os.path.dirname(BEKLEME_CSV), exist_ok=True)
        with open(BEKLEME_CSV, "w", newline="") as f:
            yazici = csv.writer(f)
            yazici.writerow(["lat", "lon", "saniye"])
            for lat, lon, saniye in self.bekleme_noktalari:
                yazici.writerow([lat, lon, saniye])
        self.ciz()
        return silinen

    # ------------------------------------------------------ aksiyon noktalari
    # (ZED-engel / rslidar KAPAT-AC noktalari - bekleme_noktalari ile AYNI
    # desen, bkz. AKSIYON_RENK/AKSIYON_KISA_AD ve navigation/main.py'deki tuketici.)
    @staticmethod
    def _aksiyon_noktalarini_oku():
        noktalar = []
        try:
            with open(AKSIYON_CSV, newline="") as f:
                okuyucu = csv.reader(f)
                next(okuyucu, None)
                for satir in okuyucu:
                    try:
                        noktalar.append(
                            (float(satir[0]), float(satir[1]), satir[2].strip()))
                    except (ValueError, IndexError):
                        continue
        except FileNotFoundError:
            pass
        return noktalar

    def aksiyon_noktasi_ekle(self, lat, lon, tur):
        self.aksiyon_noktalari.append((lat, lon, tur))
        yeni_dosya = not os.path.isfile(AKSIYON_CSV)
        os.makedirs(os.path.dirname(AKSIYON_CSV), exist_ok=True)
        with open(AKSIYON_CSV, "a", newline="") as f:
            yazici = csv.writer(f)
            if yeni_dosya:
                yazici.writerow(["lat", "lon", "tur"])
            yazici.writerow([lat, lon, tur])
        self.ciz()

    def aksiyon_noktasi_guncelle(self, indeks, tur):
        lat, lon, _ = self.aksiyon_noktalari[indeks]
        self.aksiyon_noktalari[indeks] = (lat, lon, tur)
        self._aksiyon_csv_kaydet()
        self.ciz()

    def _aksiyon_csv_kaydet(self):
        os.makedirs(os.path.dirname(AKSIYON_CSV), exist_ok=True)
        with open(AKSIYON_CSV, "w", newline="") as f:
            yazici = csv.writer(f)
            yazici.writerow(["lat", "lon", "tur"])
            yazici.writerows(self.aksiyon_noktalari)

    def aksiyon_noktasi_sil(self, indeks):
        if not (0 <= indeks < len(self.aksiyon_noktalari)):
            return
        silinen = self.aksiyon_noktalari.pop(indeks)
        os.makedirs(os.path.dirname(AKSIYON_CSV), exist_ok=True)
        with open(AKSIYON_CSV, "w", newline="") as f:
            yazici = csv.writer(f)
            yazici.writerow(["lat", "lon", "tur"])
            for lat, lon, tur in self.aksiyon_noktalari:
                yazici.writerow([lat, lon, tur])
        self.ciz()
        return silinen

    # -------------------------------------------------------- rota olusturucu
    @staticmethod
    def _rota_havuzunu_oku():
        dosyalar = {}
        if not os.path.isdir(ROTA_HAVUZU_DIZIN):
            return dosyalar
        for ad in sorted(os.listdir(ROTA_HAVUZU_DIZIN)):
            if not (ad.startswith("--rota--") and ad.endswith(".csv")):
                continue
            if ad.startswith("--rota--birlesik"):
                continue
            noktalar = csv_oku(os.path.join(ROTA_HAVUZU_DIZIN, ad))
            if noktalar:
                dosyalar[ad] = noktalar
        return dosyalar

    @staticmethod
    def _metre_uzaklik(lat1, lon1, lat2, lon2):
        R = 6371000.0
        p1, p2 = math.radians(lat1), math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dl = math.radians(lon2 - lon1)
        a = (math.sin(dphi / 2) ** 2
             + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2)
        return 2 * R * math.asin(math.sqrt(a))

    def rota_olustur_baslat(self, lat=None, lon=None):
        """Rota olusturmayi baslatir: kayitli --rota-- havuzunu yukler ve
        haritada gosterir. lat/lon verilmisse (canli konum varsa) ilk nokta
        olarak otomatik eklenir; sonraki her nokta kullanicinin haritada
        tikladigi EN YAKIN kayitli nokta olur (bkz. _tiklandi) - sira
        tamamen kullanicinin tikladigi siradir. Basarisizsa False doner
        (kayitli hicbir nokta yok)."""
        self.rota_olustur_dosyalar = self._rota_havuzunu_oku()
        self.rota_olustur_secili = []
        if not self.rota_olustur_dosyalar:
            self.rota_olustur_aktif = False
            return False
        for dosya_noktalari in self.rota_olustur_dosyalar.values():
            for plat, plon in dosya_noktalari:
                if self.sinirlar is None:
                    self.sinirlar = (plat, plat, plon, plon)
                else:
                    lat_min, lat_max, lon_min, lon_max = self.sinirlar
                    self.sinirlar = (min(lat_min, plat), max(lat_max, plat),
                                     min(lon_min, plon), max(lon_max, plon))
        self.rota_olustur_aktif = True

        if lat is not None and lon is not None:
            en_yakin_nokta, en_yakin_uzaklik = None, float("inf")
            for noktalar in self.rota_olustur_dosyalar.values():
                for plat, plon in noktalar:
                    u = self._metre_uzaklik(lat, lon, plat, plon)
                    if u < en_yakin_uzaklik:
                        en_yakin_uzaklik, en_yakin_nokta = u, (plat, plon)
            if en_yakin_nokta is not None:
                self.rota_olustur_secili.append(en_yakin_nokta)
        self.ciz()
        return True

    def rota_olustur_geri_al(self):
        """Son eklenen noktayi rotadan cikarir."""
        if self.rota_olustur_secili:
            self.rota_olustur_secili.pop()
            self.ciz()

    def rota_olustur_bitir(self):
        """Olusturmayi bitirir, secilen (lat, lon) listesini dondurur."""
        self.rota_olustur_aktif = False
        sonuc = list(self.rota_olustur_secili)
        self.rota_olustur_secili = []
        self.ciz()
        return sonuc

    def rota_olustur_iptal(self):
        self.rota_olustur_aktif = False
        self.rota_olustur_secili = []
        self.rota_olustur_dosyalar = {}
        self.ciz()

    # ----------------------------------------------------------- projeksiyon
    def _sinir_hesapla(self):
        noktalar = self.rota + self.pist
        if not noktalar:
            return None
        lats = [p[0] for p in noktalar]
        lons = [p[1] for p in noktalar]
        lat_span = max(max(lats) - min(lats), 0.00002)
        lon_span = max(max(lons) - min(lons), 0.00002)
        return (min(lats) - lat_span * 0.08,
                max(lats) + lat_span * 0.08,
                min(lons) - lon_span * 0.08,
                max(lons) + lon_span * 0.08)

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

        if HARITA_DONUS_DERECE:
            cx, cy = g / 2.0, y / 2.0
            dx, dy = px - cx, py - cy
            rad = math.radians(HARITA_DONUS_DERECE)
            c, s = math.cos(rad), math.sin(rad)
            px = cx + dx * c - dy * s
            py = cy + dx * s + dy * c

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

    def rota_noktalari_guncelle(self, noktalar):
        self.rota_kontrol_noktalari = list(noktalar)
        self.ciz()

    def planlanan_rota_guncelle(self, rota):
        self.cizilen_rota = list(rota or [])
        if self.cizilen_rota:
            self.fit_bounds(self.cizilen_rota, padding=0.18)
        self.ciz()

    def fit_bounds(self, noktalar, padding=0.14):
        if not noktalar:
            return
        lats = [p[0] for p in noktalar]
        lons = [p[1] for p in noktalar]
        lat_span = max(max(lats) - min(lats), 0.00002)
        lon_span = max(max(lons) - min(lons), 0.00002)
        self.sinirlar = (min(lats) - lat_span * padding,
                         max(lats) + lat_span * padding,
                         min(lons) - lon_span * padding,
                         max(lons) + lon_span * padding)
        self.ciz()

    def _pikselden_koordinata(self, x, y):
        if not self.sinirlar:
            return None
        lat_min, lat_max, lon_min, lon_max = self.sinirlar
        width = max(self.winfo_width(), 60)
        height = max(self.winfo_height(), 60)
        mid_lat = math.radians((lat_min + lat_max) / 2)
        span_x = max((lon_max - lon_min) * math.cos(mid_lat), 1e-9)
        span_y = max(lat_max - lat_min, 1e-9)
        scale = min((width - 2 * KENAR) / span_x,
                    (height - 2 * KENAR) / span_y)
        off_x = (width - span_x * scale) / 2
        off_y = (height - span_y * scale) / 2
        px, py = x - width / 2, y - height / 2
        if HARITA_DONUS_DERECE:
            rad = math.radians(-HARITA_DONUS_DERECE)
            c, s = math.cos(rad), math.sin(rad)
            px, py = px * c - py * s, px * s + py * c
        map_x = px + width / 2 - off_x
        map_y = py + height / 2 - off_y
        lon = lon_min + map_x / scale / math.cos(mid_lat)
        lat = lat_max - map_y / scale
        return lat, lon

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

        # Secili yaris rotalari: HTML duzenleyicideki gibi ayri cizgi katmanlari.
        renkler = ("#46a3ff", "#ff8c42", "#48d597", "#d58cff", "#ffe066", "#ff6680")
        for sira, yol in enumerate(self.rota_aglari):
            onceki = None
            renk = renkler[sira % len(renkler)]
            for lat, lon in yol:
                nokta = self._xy(lat, lon)
                if nokta and onceki:
                    self.create_line(*onceki, *nokta, fill=renk, width=2)
                onceki = nokta

        # bekleme noktalari (mor halka + saniye etiketi)
        for lat, lon, saniye in self.bekleme_noktalari:
            nokta = self._xy(lat, lon)
            if not nokta:
                continue
            x, y = nokta
            self.create_oval(x - 5, y - 5, x + 5, y + 5,
                             outline="#bc6ff1", width=2)
            self.create_text(x + 8, y - 8, text=f"{saniye:g}s", fill="#bc6ff1",
                             anchor="w", font=("DejaVu Sans", 7, "bold"))

        # aksiyon noktalari (ZED-engel/rslidar KAPAT-AC - kare + kisa etiket)
        for lat, lon, tur in self.aksiyon_noktalari:
            nokta = self._xy(lat, lon)
            if not nokta:
                continue
            x, y = nokta
            renk = AKSIYON_RENK.get(tur, "#ffffff")
            self.create_rectangle(x - 5, y - 5, x + 5, y + 5,
                                  outline=renk, width=2)
            self.create_text(x + 8, y + 8, text=AKSIYON_KISA_AD.get(tur, tur),
                             fill=renk, anchor="w", font=("DejaVu Sans", 7, "bold"))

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

        # rota olusturucu: kayitli havuz (soluk) + tiklanarak secilen rota (yesil)
        if self.rota_olustur_aktif:
            for noktalar in self.rota_olustur_dosyalar.values():
                for lat, lon in noktalar:
                    nokta = self._xy(lat, lon)
                    if nokta:
                        x, y = nokta
                        self.create_oval(x - 2, y - 2, x + 2, y + 2,
                                         fill="#5b7fa6", outline="")
            onceki = None
            for sira, (lat, lon) in enumerate(self.rota_olustur_secili, start=1):
                nokta = self._xy(lat, lon)
                if not nokta:
                    continue
                x, y = nokta
                if onceki:
                    self.create_line(onceki[0], onceki[1], x, y,
                                     fill="#2ecc71", width=3)
                self.create_oval(x - 4, y - 4, x + 4, y + 4,
                                 fill="#2ecc71", outline="#fff")
                self.create_text(x + 7, y - 9, text=str(sira), fill="#2ecc71",
                                 anchor="w", font=("DejaVu Sans", 8, "bold"))
                onceki = (x, y)

        # A* ile hesaplanan ve sirali kontrol noktalarindan gecen rota
        onceki = None
        for lat, lon in self.cizilen_rota:
            nokta = self._xy(lat, lon)
            if nokta:
                if onceki:
                    self.create_line(*onceki, *nokta, fill="#40e0d0", width=4)
                onceki = nokta
        for index, (lat, lon) in enumerate(self.rota_kontrol_noktalari):
            nokta = self._xy(lat, lon)
            if not nokta:
                continue
            x, y = nokta
            if index == 0:
                label, color = "S", "#3fb950"
            elif index == len(self.rota_kontrol_noktalari) - 1:
                label, color = "B", "#f85149"
            else:
                label, color = str(index), "#d29922"
            self.create_oval(x - 7, y - 7, x + 7, y + 7,
                             fill=color, outline="white", width=1)
            self.create_text(x, y, text=label, fill="white",
                             font=("DejaVu Sans", 7, "bold"))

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
        elif not self.konum_yok_uyarisini_gizle:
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
