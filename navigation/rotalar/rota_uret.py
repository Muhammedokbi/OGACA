#!/usr/bin/env python3
"""track_editor.html icin track_data.js / routes_data.js uretir.

track_editor.html tarayicida file:// (ya da sunucu.py ile http://) uzerinden
acilir; CSV'leri dogrudan fetch() edemeyebilir (CORS). Bu yuzden CSV'ler bu
script ile onceden JS degiskenlerine "gomulup" <script> etiketiyle
yukleniyor.

TEK SEFERLIK CALISTIRMA:   python3 rota_uret.py
SUREKLI (CSV degisince otomatik yeniden uretir + sayfayi sunar):
                           python3 sunucu.py

Iki dosya turu, isim ONEKINE gore ayrilir:
- PIST (oGaca'nin sabit parkuru): basligi "-harita" ile baslayan (kac tire
  oldugu onemli degil) TUM CSV'ler. Bunlarin HEPSI birlestirilip
  track_data.js -> window.trackPoints olur: sahnede SEFFAF, KILITLI (elle
  degistirilemez) noktalar olarak gosterilir. Birden fazla "-harita..."
  dosyasi varsa hepsi tek pist'e birlesir.
- ROTA (uzerine binen, renkli, ac/kapa yapilabilir): "--rota--" ile
  baslayan TUM CSV'ler. Haritadaki rota adi, dosya adindan "--rota--" ve
  ".csv" cikarilarak elde edilir (ör. --rota--pistsol.csv -> "pistsol").
- CIZGI (kirmizi ofsayt/sinir cizgileri): "--cizgi--" ile baslayan TUM
  CSV'ler. Noktalar SIRAYLA IKISER IKISER bir cizgi segmenti sayilir
  (0-1, 2-3, 4-5, ...) - track_editor.html'deki "Ofsayt Çizgisi Çiz"
  aracinin cikardigi CSV formatiyla ayni.

Her iki CSV turu de esnek okunur: "lat,lon" ya da "latitude,longitude"
basligi (buyuk/kucuk harf onemsiz) kabul edilir; diger sutunlar
(timestamp, alt_m, heading...) yoksayilir.

GUN KOMBINASYONLARI: bu klasordeki "N.GUN Kombinasyonlari..." klasorlerinin
icindeki .geojson dosyalari (yarisma organizasyonunun gun bazinda acikladigi
gorev noktasi kombinasyonlari) days_data.js -> window.dayFiles olarak
gomulur. track_editor.html'de "N. Gun" butonuna basinca bu kombinasyonlardan
biri secilip noktalari sahnede cizilebiliyor.
"""
import csv
import glob
import json
import os

DIZIN = os.path.dirname(os.path.abspath(__file__))


def _ayrac_algila(yol):
    """navigation/main.py ve operator_ui/harita.py'deki ayni isimli fonksiyonla AYNI
    sebep: bazi CSV'ler (ornegin QGIS'ten disari aktarilanlar) virgul
    yerine TAB ile ayrilmis geliyor - "--rota--fullsaidan (Copy).csv"
    boyleydi, otomatik tespit ediyoruz."""
    with open(yol, newline="", encoding="utf-8") as f:
        ilk_satir = f.readline()
    return "\t" if ilk_satir.count("\t") > ilk_satir.count(",") else ","


def _lat_lon_csv_oku(yol):
    """"lat,lon" ya da "latitude,longitude" basligini kabul eden esnek
    okuyucu -> [[lat, lon], ...]"""
    noktalar = []
    with open(yol, newline="", encoding="utf-8") as f:
        okuyucu = csv.DictReader(f, delimiter=_ayrac_algila(yol))
        alanlar = {(a or "").strip().lower(): a for a in (okuyucu.fieldnames or [])}
        lat_alan = alanlar.get("lat") or alanlar.get("latitude")
        lon_alan = alanlar.get("lon") or alanlar.get("longitude")
        if not lat_alan or not lon_alan:
            print(f"[UYARI] {os.path.basename(yol)}: lat/lon sutunu bulunamadi, atlandi.")
            return noktalar
        for satir in okuyucu:
            try:
                lat = float(satir[lat_alan])
                lon = float(satir[lon_alan])
            except (TypeError, ValueError):
                continue
            noktalar.append([lat, lon])
    return noktalar


def _pist_dosyalarini_bul():
    """Basligi (kac tire olursa olsun) "harita" ile baslayan TUM csv'ler -
    "--rota--" ile baslayanlar (adinda "harita" gecse bile) HARIC."""
    tumu = sorted(glob.glob(os.path.join(DIZIN, "*.csv")))
    return [f for f in tumu
            if os.path.basename(f).lstrip("-").lower().startswith("harita")]


def _gun_klasorlerini_bul():
    """Adinda "ombinasyonlar" gecen (kac tire/nokta oldugu, "GUN" harflerinin
    buyuk/kucuklugu ya da Unicode normalizasyonu onemsiz) klasorleri gun
    numarasina gore siralar. Her klasorun icinde TEK BIR alt klasor olur
    (Google Drive'in indirdigi .geojson dosyalarini barindiran)."""
    gunler = []
    for ad in os.listdir(DIZIN):
        tam_yol = os.path.join(DIZIN, ad)
        if not os.path.isdir(tam_yol):
            continue
        if "ombinasyonlar" not in ad.lower():
            continue
        ilk_karakter = ad[:1]
        if not ilk_karakter.isdigit():
            continue
        alt_klasorler = [d for d in os.listdir(tam_yol)
                          if os.path.isdir(os.path.join(tam_yol, d))]
        if not alt_klasorler:
            continue
        gunler.append((int(ilk_karakter), os.path.join(tam_yol, alt_klasorler[0])))
    gunler.sort(key=lambda g: g[0])
    return gunler


def _geojson_noktalarini_oku(yol):
    """.geojson (FeatureCollection, Point geometrisi) ->
    [{name, description, lat, lon, heading, local_x, local_y, nokta_id}, ...].
    GeoJSON koordinatlari [lon, lat] sirasindadir - burada lat/lon'a cevrilir.
    heading/local_x/local_y/nokta_id opsiyoneldir, yoksa None birakilir."""
    with open(yol, encoding="utf-8") as f:
        veri = json.load(f)
    noktalar = []
    for ozellik in veri.get("features", []):
        geom = ozellik.get("geometry") or {}
        if geom.get("type") != "Point":
            continue
        koordinatlar = geom.get("coordinates") or []
        if len(koordinatlar) < 2:
            continue
        lon, lat = koordinatlar[0], koordinatlar[1]
        ozellikler = ozellik.get("properties") or {}
        noktalar.append({
            "name": ozellikler.get("name", "nokta"),
            "description": ozellikler.get("description"),
            "lat": lat,
            "lon": lon,
            "heading": ozellikler.get("heading"),
            "local_x": ozellikler.get("local_x"),
            "local_y": ozellikler.get("local_y"),
            "nokta_id": ozellikler.get("nokta_id"),
        })
    return noktalar


def gun_kombinasyonlarini_uret():
    gunler = _gun_klasorlerini_bul()
    if not gunler:
        print("[UYARI] 'N.GUN Kombinasyonlari' klasoru bulunamadi, days_data.js yazilmadi.")
        return

    gun_dosyalari = {}
    for numara, klasor in gunler:
        kombinasyonlar = {}
        for yol in sorted(glob.glob(os.path.join(klasor, "*.geojson"))):
            ad = os.path.splitext(os.path.basename(yol))[0]
            try:
                kombinasyonlar[ad] = _geojson_noktalarini_oku(yol)
            except (json.JSONDecodeError, OSError) as exc:
                print(f"[UYARI] {os.path.basename(yol)} okunamadi: {exc}")
        gun_dosyalari[f"{numara}. Gün"] = kombinasyonlar

    with open(os.path.join(DIZIN, "days_data.js"), "w", encoding="utf-8") as f:
        f.write("window.dayFiles = " + json.dumps(gun_dosyalari, ensure_ascii=False) + ";\n")
    print(f"days_data.js yazildi: {len(gun_dosyalari)} gun")
    for gun_adi, kombinasyonlar in gun_dosyalari.items():
        print(f"  - {gun_adi}: {len(kombinasyonlar)} kombinasyon")


def uret():
    pist_dosyalari = _pist_dosyalarini_bul()
    if not pist_dosyalari:
        print("[UYARI] Pist ('-harita...') CSV'si bulunamadi, track_data.js yazilmadi.")
    else:
        track = []
        for yol in pist_dosyalari:
            track.extend(_lat_lon_csv_oku(yol))
        with open(os.path.join(DIZIN, "track_data.js"), "w", encoding="utf-8") as f:
            f.write("window.trackPoints = " + json.dumps(track) + ";\n")
        print(f"track_data.js yazildi: {len(track)} nokta ({len(pist_dosyalari)} pist dosyasi birlesti)")
        for yol in pist_dosyalari:
            print(f"  - {os.path.basename(yol)}")

    rotalar = {}
    for yol in sorted(glob.glob(os.path.join(DIZIN, "--rota--*.csv"))):
        ad = os.path.basename(yol)[len("--rota--"):-len(".csv")]
        rotalar[ad] = _lat_lon_csv_oku(yol)

    with open(os.path.join(DIZIN, "routes_data.js"), "w", encoding="utf-8") as f:
        f.write("window.routeFiles = " + json.dumps(rotalar) + ";\n")
    print(f"routes_data.js yazildi: {len(rotalar)} rota")
    for ad, pts in rotalar.items():
        print(f"  - {ad}: {len(pts)} nokta")

    cizgiler = {}
    for yol in sorted(glob.glob(os.path.join(DIZIN, "--cizgi--*.csv"))):
        ad = os.path.basename(yol)[len("--cizgi--"):-len(".csv")]
        cizgiler[ad] = _lat_lon_csv_oku(yol)

    with open(os.path.join(DIZIN, "lines_data.js"), "w", encoding="utf-8") as f:
        f.write("window.lineFiles = " + json.dumps(cizgiler) + ";\n")
    print(f"lines_data.js yazildi: {len(cizgiler)} cizgi grubu")
    for ad, pts in cizgiler.items():
        print(f"  - {ad}: {len(pts) // 2} segment")

    gun_kombinasyonlarini_uret()


if __name__ == "__main__":
    uret()
