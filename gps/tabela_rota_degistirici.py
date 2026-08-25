"""Tespit edilen yasak/mecburi-yon tabelasina gore gps_log.csv'yi ANLIK
degistirir - main.py varsayilan olarak gps_log.csv'yi takip ettigi icin
(bkz. main.py ROUTE_CSV), bu dosyayi degistirmek surus sirasindaki rotayi
degistirmek anlamina gelir.

NASIL CALISIR:
  1. zed_tabela.py'nin yazdigi gps/logs/tabela_durum.txt izlenir.
  2. Taniyabildigimiz bir tabela ismi gecerse VE arac (en son karar_gunlugu
     satirindan) o tabelaya YAKINSA (TETIKLEME_MESAFE_M):
       a. su anki gps_log.csv'de aracin bulundugu noktaya EN YAKIN index
          bulunur, oradaki DONUS ACISI hesaplanir (o an rota neye
          calisiyordu - saga mi sola mi donuyordu).
       b. gps/pist içi/'deki TUM --rota-- dosyalari taranir: aracin
          konumuna YETERINCE yakin (MAKS_YAKINLIK_M) VE tabelanin
          YASAKLADIGI/ZORUNLU KILDIGI donus yonune UYAN (bkz.
          SIGN_KISITLAMA) ilk uygun alternatif SECILIR - yani "sagi_birlesik.csv
          = sag alternatif" gibi sabit bir isim eslemesine GUVENILMEZ,
          gercekten o an o tabelaya UYAN rota bulunur. Boyle bir aday
          yoksa SIGN_ROTA_HARITASI'ndaki (isim TABANLI TAHMIN) yedek
          eslemeye dusulur.
       c. gps_log.csv = eski_rota[:idx_eski] + secilen_alternatif[idx_alt:]
          olarak ATOMIK yazilir (gecici dosya + os.replace).
  3. main.py ana dongusunde ROUTE_CSV'nin mtime'ini kontrol edip degisikligi
     ANINDA (LiDAR kacis manevrasi SIRASINDA DEGIL) yeniden yukler - bkz.
     main.py, "tabela_rota_degistirici.py ROUTE_CSV'yi ... degistirdiyse"
     yorumu.

ONEMLI - DOGRULA: Donus-acisi tabanli otomatik secim TAHMINI bir sezgi
kullanir (bkz. SIGN_KISITLAMA esik degerleri) - gercek pistte, ozellikle
kavsaklarda/dar donuslerde, YANLIS alternatif secebilir. Yarismadan once
gercek pistte MUTLAKA test et (konsol ciktisinda hangi dosyanin secildigi
ve donus acisi yazilir).

Calistirma (main.py ile PARALEL, ayni "gps" calisma dizininde):
    python3 tabela_rota_degistirici.py
"""
import csv
import glob
import math
import os
import time

BURASI = os.path.dirname(os.path.abspath(__file__))
LOGLAR = os.path.join(BURASI, "logs")
TABELA_DURUM_DOSYASI = os.path.join(LOGLAR, "tabela_durum.txt")
GPS_LOG_CSV = os.path.join(BURASI, "gps_log.csv")
ROTA_HAVUZU_DIZIN = os.path.join(BURASI, "pist içi")

KONTROL_ARALIGI_S = 0.5
TETIKLEME_MESAFE_M = 15.0    # tabela metnindeki mesafe bundan yakinsa tetikle
TEKRAR_TETIKLEME_BEKLEME_S = 30.0  # ayni tabelayi bu sure icinde tekrar isleme
MAKS_YAKINLIK_M = 8.0        # aday rota bu mesafeden uzaksa "bu junction'a ait degil" sayilir
DONUS_ILERI_NOKTA = 8        # donus acisi hesabinda kac nokta ileri/geri bakilsin
DONUS_ESIGI_DERECE = 20.0    # bu acidan buyuk/kucuk sapma "gercek bir donus" sayilir

# Bir tabela GORULDUGUNDE, aracin o noktadaki rota-donus-acisinin (bkz.
# _donus_acisi: + = saga, - = sola, 0'a yakin = duz) UYMASI GEREKEN kural.
# True donerse o aday rota bu tabelaya UYUYOR demektir.
SIGN_KISITLAMA = {
    "saga_donulmez": lambda aci: aci < DONUS_ESIGI_DERECE,
    "sola_donulmez": lambda aci: aci > -DONUS_ESIGI_DERECE,
    "sag_mecburi_don": lambda aci: aci > DONUS_ESIGI_DERECE,
    "sol_mecburi_don": lambda aci: aci < -DONUS_ESIGI_DERECE,
    "ileriden_saga_mecburi_don": lambda aci: aci > DONUS_ESIGI_DERECE,
    "ileriden_sola_mecburi_don": lambda aci: aci < -DONUS_ESIGI_DERECE,
    "ileri_v_sag_mecburi_yon": lambda aci: aci > -DONUS_ESIGI_DERECE,   # sola DEGIL
    "ileri_v_sol_mecburi_yon": lambda aci: aci < DONUS_ESIGI_DERECE,    # saga DEGIL
    "girilmez": None,   # ozel isleniyor: en cok sapan (mevcut yoldan en farkli) aday
}

# --- Yukaridaki geometrik secim UYGUN ADAY BULAMAZSA dusulen, dosya
# ISIMLERINDEN TAHMIN edilen yedek esleme - DOGRULA (yukaridaki docstring). ---
SIGN_ROTA_HARITASI = {
    "saga_donulmez": "--rota--solu_birlesik.csv",
    "sola_donulmez": "--rota--sagi_birlesik.csv",
    "sag_mecburi_don": "--rota--sagi_birlesik.csv",
    "sol_mecburi_don": "--rota--solu_birlesik.csv",
    "ileriden_saga_mecburi_don": "--rota--sagi_birlesik.csv",
    "ileriden_sola_mecburi_don": "--rota--solu_birlesik.csv",
    "ileri_v_sag_mecburi_yon": "--rota--sagi_birlesik.csv",
    "ileri_v_sol_mecburi_yon": "--rota--solu_birlesik.csv",
    "girilmez": "--rota--sagadanfull.csv",
}

_son_tetiklenen = {}   # isim -> zaman


def _en_son_konum():
    """En son karar_gunlugu satirindan (lat, lon) - yoksa None."""
    adaylar = sorted(glob.glob(os.path.join(LOGLAR, "gps_*.csv")))
    if not adaylar:
        return None
    try:
        with open(adaylar[-1], newline="", encoding="utf-8") as f:
            satirlar = list(csv.DictReader(f))
    except OSError:
        return None
    if not satirlar:
        return None
    son = satirlar[-1]
    try:
        return float(son["lat"]), float(son["lon"])
    except (KeyError, ValueError, TypeError):
        return None


def _rota_oku(yol):
    """CSV'den [(lat, lon), ...] okur - hem 'lat,lon' hem 'timestamp,lat,lon,...'
    basliklarini destekler."""
    with open(yol, newline="", encoding="utf-8") as f:
        okuyucu = csv.DictReader(f)
        return [(float(r["lat"]), float(r["lon"])) for r in okuyucu
                if r.get("lat") and r.get("lon")]


def _haversine_m(p1, p2):
    lat1, lon1 = math.radians(p1[0]), math.radians(p1[1])
    lat2, lon2 = math.radians(p2[0]), math.radians(p2[1])
    dlat, dlon = lat2 - lat1, lon2 - lon1
    a = (math.sin(dlat / 2) ** 2
         + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2)
    return 2 * 6371000 * math.asin(math.sqrt(a))


def _en_yakin_index(rota, konum):
    """(index, mesafe_m) - rotadaki konuma EN YAKIN noktanin index'i ve
    gercek (haversine) mesafesi."""
    en_iyi_i, en_iyi_d = 0, float("inf")
    for i, nokta in enumerate(rota):
        d = _haversine_m(nokta, konum)
        if d < en_iyi_d:
            en_iyi_d, en_iyi_i = d, i
    return en_iyi_i, en_iyi_d


def _bearing(p1, p2):
    lat1, lon1 = math.radians(p1[0]), math.radians(p1[1])
    lat2, lon2 = math.radians(p2[0]), math.radians(p2[1])
    dlon = lon2 - lon1
    x = math.sin(dlon) * math.cos(lat2)
    y = (math.cos(lat1) * math.sin(lat2)
         - math.sin(lat1) * math.cos(lat2) * math.cos(dlon))
    return math.degrees(math.atan2(x, y)) % 360


def _donus_acisi(rota, idx, ileri=DONUS_ILERI_NOKTA):
    """idx noktasi civarinda rotanin ne kadar donduğunu doner: + = saga,
    - = sola, 0'a yakin = duz. idx rotanin BASINA/SONUNA yakinsa (ornegin
    en yakin nokta index 0'sa - butun rotalar genelde AYNI baslangic
    noktasindan basladigi icin bu SIK karsilasilan bir durum) pencere o
    tarafa dogru KAYDIRILIR - 0.0 donup her seyi 'duz' gibi gostermez."""
    n = len(rota)
    if n < 3:
        return 0.0
    genislik = min(ileri, (n - 1) // 2)
    if genislik < 1:
        return 0.0
    i1 = max(genislik, min(idx, n - 1 - genislik))
    i0, i2 = i1 - genislik, i1 + genislik
    gelis = _bearing(rota[i0], rota[i1])
    gidis = _bearing(rota[i1], rota[i2])
    return (gidis - gelis + 180) % 360 - 180


def _rota_yaz(rota):
    gecici = GPS_LOG_CSV + ".tmp"
    with open(gecici, "w", newline="", encoding="utf-8") as f:
        yazici = csv.writer(f)
        yazici.writerow(["lat", "lon"])
        yazici.writerows(rota)
    os.replace(gecici, GPS_LOG_CSV)


def _tabela_durumunu_oku():
    try:
        mtime = os.path.getmtime(TABELA_DURUM_DOSYASI)
        if time.time() - mtime > 5.0:
            return None
        with open(TABELA_DURUM_DOSYASI, encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return None


def _hangi_tabela(durum_metni):
    """'Saga donulmez - algilandi (8.30 m)' -> ('saga_donulmez', 8.30) gibi.
    zed_tabela.py durumu OKUNAKLI Turkce etiketle yazdigi icin (ham sinif
    adiyla degil) burada anahtar-kelime eslesmesi yapiyoruz."""
    if not durum_metni:
        return None, None

    anahtar_kelimeler = {
        "saga_donulmez": "saga donulmez",
        "sola_donulmez": "sola donulmez",
        "sag_mecburi_don": "saga mecburi",
        "sol_mecburi_don": "sola mecburi",
        "ileriden_saga_mecburi_don": "ileriden saga",
        "ileriden_sola_mecburi_don": "ileriden sola",
        "ileri_v_sag_mecburi_yon": "ileri veya sag",
        "ileri_v_sol_mecburi_yon": "ileri veya sol",
        "girilmez": "girilmez",
    }
    kucuk = durum_metni.lower()
    for isim, parca in anahtar_kelimeler.items():
        if parca in kucuk:
            mesafe = None
            try:
                ic = kucuk.split("(")[1].split("m")[0].strip()
                mesafe = float(ic)
            except (IndexError, ValueError):
                pass
            return isim, mesafe
    return None, None


def _tum_rota_dosyalari():
    return sorted(glob.glob(os.path.join(ROTA_HAVUZU_DIZIN, "--rota--*.csv")))


def _en_uygun_alternatifi_bul(isim, konum):
    """isim'e (tabela sinifi) UYAN, konuma YETERINCE yakin bir alternatif
    rota dosyasi arar. Bulursa (dosya_yolu, rota, idx, donus_acisi, mesafe_m)
    doner, bulamazsa None. girilmez icin 'en cok sapan' aday secilir, digerleri
    icin SIGN_KISITLAMA kosulunu saglayan EN YAKIN aday secilir."""
    kisitlama = SIGN_KISITLAMA.get(isim)
    en_iyi = None   # (skor, dosya, rota, idx, aci, mesafe) - skor kucuk=iyi (girilmez haric buyuk=iyi)

    for dosya in _tum_rota_dosyalari():
        try:
            rota = _rota_oku(dosya)
        except (OSError, KeyError, ValueError):
            continue
        if len(rota) < 3:
            continue

        idx, mesafe = _en_yakin_index(rota, konum)
        if mesafe > MAKS_YAKINLIK_M:
            continue   # bu junction'a ait degil, cok uzak

        aci = _donus_acisi(rota, idx)

        if isim == "girilmez":
            skor = -abs(aci)   # buyuk sapma = iyi -> kucuk (negatif) skor
        else:
            if kisitlama is None or not kisitlama(aci):
                continue
            skor = mesafe   # kosulu saglayanlar arasinda EN YAKIN olan tercih edilir

        if en_iyi is None or skor < en_iyi[0]:
            en_iyi = (skor, dosya, rota, idx, aci, mesafe)

    if en_iyi is None:
        return None
    _, dosya, rota, idx, aci, mesafe = en_iyi
    return dosya, rota, idx, aci, mesafe


def kontrol_et():
    durum_metni = _tabela_durumunu_oku()
    isim, mesafe_tabela = _hangi_tabela(durum_metni)
    if isim is None:
        return

    if mesafe_tabela is not None and mesafe_tabela > TETIKLEME_MESAFE_M:
        return

    simdi = time.time()
    if simdi - _son_tetiklenen.get(isim, 0.0) < TEKRAR_TETIKLEME_BEKLEME_S:
        return

    konum = _en_son_konum()
    if konum is None:
        print(f"[ROTA-DEGISTIR] {isim} goruldu ama aracin konumu bilinmiyor, atlaniyor.")
        return

    try:
        eski_rota = _rota_oku(GPS_LOG_CSV)
    except (OSError, KeyError) as e:
        print(f"[ROTA-DEGISTIR] gps_log.csv okunamadi: {e}")
        return
    idx_eski, _ = _en_yakin_index(eski_rota, konum)

    secim = _en_uygun_alternatifi_bul(isim, konum)
    if secim is not None:
        alt_dosya, alt_rota, idx_alt, aci, mesafe_alt = secim
        kaynak = f"{os.path.basename(alt_dosya)} (GEOMETRIK SECIM, donus {aci:+.0f} derece, {mesafe_alt:.1f} m yakinlik)"
    else:
        # geometrik aday bulunamadi - isim tabanli TAHMINI eslemeye dus
        yedek_dosya_adi = SIGN_ROTA_HARITASI.get(isim)
        if yedek_dosya_adi is None:
            print(f"[ROTA-DEGISTIR] {isim} icin uygun aday yok ve yedek esleme de yok, atlaniyor.")
            return
        alt_yol = os.path.join(ROTA_HAVUZU_DIZIN, yedek_dosya_adi)
        if not os.path.isfile(alt_yol):
            print(f"[ROTA-DEGISTIR] {isim}: ne geometrik aday ne de yedek dosya bulunabildi ({alt_yol}).")
            return
        try:
            alt_rota = _rota_oku(alt_yol)
        except (OSError, KeyError) as e:
            print(f"[ROTA-DEGISTIR] yedek rota okunamadi: {e}")
            return
        idx_alt, _ = _en_yakin_index(alt_rota, konum)
        kaynak = f"{yedek_dosya_adi} (YEDEK/TAHMINI esleme - gecerli geometrik aday bulunamadi)"

    yeni_rota = eski_rota[:idx_eski] + alt_rota[idx_alt:]
    if len(yeni_rota) < 2:
        print(f"[ROTA-DEGISTIR] {isim}: birlestirilmis rota cok kisa, atlaniyor.")
        return

    _rota_yaz(yeni_rota)
    _son_tetiklenen[isim] = simdi
    print(f"[ROTA-DEGISTIR] {isim} ({mesafe_tabela} m) -> gps_log.csv guncellendi "
          f"({idx_eski} eski + {len(alt_rota) - idx_alt} alternatif nokta), "
          f"kaynak: {kaynak}")


def main():
    print("[ROTA-DEGISTIR] baslatildi. gps/logs/tabela_durum.txt izleniyor.")
    print(f"[ROTA-DEGISTIR] {len(_tum_rota_dosyalari())} alternatif rota dosyasi "
          f"havuzda ({ROTA_HAVUZU_DIZIN}).")
    while True:
        try:
            kontrol_et()
        except Exception as e:
            print(f"[ROTA-DEGISTIR] beklenmeyen hata: {e}")
        time.sleep(KONTROL_ARALIGI_S)


if __name__ == "__main__":
    main()
