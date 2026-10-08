"""GPS rota dosyalarindan olusan yol aginda A* rota bulucu."""

import heapq
import math


def metre(a, b):
    """Iki GPS koordinati arasindaki yaklasik mesafe (metre)."""
    lat1, lon1 = a
    lat2, lon2 = b
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * 6371000 * math.asin(min(1.0, math.sqrt(h)))


def siklastir_rota(rota, aralik_m=0.5):
    """Rota kenarlarini konum.py kaydi gibi en fazla 0.5 m aralikla doldur.

    konum.py MIN_ARALIK_M=0.5 kullanir; burada her A* kenari ayni aralikla
    enterpole edilir ki main.py uzun, seyrek CSV kenarlari takip etmek zorunda
    kalmasin.
    """
    if not rota:
        return []
    if aralik_m <= 0:
        raise ValueError("aralik_m sıfırdan büyük olmalı")
    sik_rota = [tuple(rota[0])]
    for a, b in zip(rota, rota[1:]):
        uzaklik = metre(a, b)
        parca_sayisi = max(1, math.ceil(uzaklik / aralik_m))
        for i in range(1, parca_sayisi + 1):
            t = i / parca_sayisi
            sik_rota.append((a[0] + (b[0] - a[0]) * t,
                             a[1] + (b[1] - a[1]) * t))
    return sik_rota


class YolAgi:
    """CSV siralarini cift yonlu yol kenarlari kabul ederek rota bulur."""

    def __init__(self, yollar, yakin_baglanti_m=4.0):
        self.komsular = {}
        for yol in yollar:
            for a, b in zip(yol, yol[1:]):
                self._kenar_ekle(a, b)
        self._yakindakileri_birlestir(yakin_baglanti_m)

    @staticmethod
    def _anahtar(nokta):
        return round(nokta[0], 7), round(nokta[1], 7)

    def _kenar_ekle(self, a, b):
        a, b = self._anahtar(a), self._anahtar(b)
        if a == b:
            return
        d = metre(a, b)
        self.komsular.setdefault(a, {})[b] = min(d, self.komsular.get(a, {}).get(b, d))
        self.komsular.setdefault(b, {})[a] = min(d, self.komsular.get(b, {}).get(a, d))

    @staticmethod
    def _metre_xy(nokta):
        lat, lon = nokta
        return lon * 111320 * math.cos(math.radians(lat)), lat * 110540

    def _yakindakileri_birlestir(self, limit):
        """CSV kesisimlerinde birkac metre farkli koordinatlari baglar."""
        if not self.komsular:
            return
        hucre = max(limit, 1.0)
        kovalar = {}
        xy = {n: self._metre_xy(n) for n in self.komsular}
        for n, (x, y) in xy.items():
            kovalar.setdefault((math.floor(x / hucre), math.floor(y / hucre)), []).append(n)
        for (cx, cy), noktalar in kovalar.items():
            adaylar = []
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    adaylar.extend(kovalar.get((cx + dx, cy + dy), ()))
            for a in noktalar:
                ax, ay = xy[a]
                for b in adaylar:
                    if b <= a:
                        continue
                    bx, by = xy[b]
                    if math.hypot(ax - bx, ay - by) <= limit:
                        self._kenar_ekle(a, b)

    def en_yakin(self, nokta, en_fazla_m=100.0):
        if not self.komsular:
            return None
        yakin = min(self.komsular, key=lambda n: metre(nokta, n))
        return yakin if metre(nokta, yakin) <= en_fazla_m else None

    def astar(self, baslangic, bitis):
        """Baslangic/bitişi yol agina snapleyip A* yolu dondurur."""
        start, goal = self.en_yakin(baslangic), self.en_yakin(bitis)
        if start is None or goal is None:
            return None
        if start == goal:
            return [start]
        acik = [(metre(start, goal), 0.0, start)]
        onceki = {}
        maliyet = {start: 0.0}
        kapali = set()
        while acik:
            _, g, simdiki = heapq.heappop(acik)
            if simdiki in kapali:
                continue
            if simdiki == goal:
                yol = [goal]
                while yol[-1] != start:
                    yol.append(onceki[yol[-1]])
                return list(reversed(yol))
            kapali.add(simdiki)
            for komsu, uzunluk in self.komsular[simdiki].items():
                yeni = g + uzunluk
                if yeni < maliyet.get(komsu, float("inf")):
                    maliyet[komsu] = yeni
                    onceki[komsu] = simdiki
                    heapq.heappush(acik, (yeni + metre(komsu, goal), yeni, komsu))
        return None

    def sirali_rota(self, noktalar):
        """Verilen siradaki kontrol noktalarini A* parcaciklariyla birlestirir."""
        birlesik = []
        for a, b in zip(noktalar, noktalar[1:]):
            parca = self.astar(a, b)
            if not parca:
                return None
            birlesik.extend(parca if not birlesik else parca[1:])
        return birlesik
