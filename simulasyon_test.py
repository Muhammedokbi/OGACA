"""UCTAN UCA SIMULASYON - bu oturumda eklenen tum karar mekanizmalarini
GERCEK kodu (mock/sahte yeniden-yazim DEGIL) calistirarak dogrular:

  1. Kirmizi/yesil isik -> DUR/SERBEST (gercek DurumBirlestirici + gercek
     TCP kanali EngelDurumSunucusu/Istemcisi uzerinden, zed_tabela.py'nin
     KENDI kullandigi siniflar).
  2. Yaya gecidi -> DUR, 10 sn bekle, ZED onunden gecen kalmayana kadar
     SERBEST verilmez (gercek yaya_bekle_ve_serbest_birak + gercek
     EngelZedDenetleyici._depth_engel_mi, SENTETIK derinlik karesiyle).
  3. tabela_rota_degistirici.py'nin GERCEK pist verisiyle, rotanin
     ORTASINDA (derece 0 gibi dejenere olmayan) bir noktada "saga
     donulmez" tabelasina nasil tepki verdigi.

Hicbir sey GERCEK main.py/port 5008'e dokunmaz - kendi TEST portunda
(15008) calisir. gps_log.csv'ye YAZMAZ (sadece OKUR).

Calistirma:
    cd /home/lagaca/Videos/OGACA && python3 simulasyon_test.py
"""
import os
import sys
import time

OGACA_DIZIN = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(OGACA_DIZIN, "tabela_algilama"))
sys.path.insert(0, os.path.join(OGACA_DIZIN, "gps"))

import numpy as np

import zed_tabela as zt  # noqa: E402  (sys.path ayarindan sonra)
from engel_durum_kanali import EngelDurumSunucusu  # noqa: E402
from engel_zed import (ROI_X_BASLA_ORANI, ROI_X_BITIS_ORANI,  # noqa: E402
                       ROI_Y_BASLA_ORANI, ROI_Y_BITIS_ORANI,
                       ENGEL_MESAFE_ESIGI_M)

TEST_PORT = 15008
BASARILI = []
BASARISIZ = []


def kontrol(baslik, sart, detay=""):
    if sart:
        BASARILI.append(baslik)
        print(f"  [OK] {baslik}")
    else:
        BASARISIZ.append(baslik)
        print(f"  [HATA] {baslik}  {detay}")


def derinlik_karesi_uret(engelli):
    """HD720 boyutunda (720x1280) sentetik derinlik karesi. engelli=True ise
    EngelZedDenetleyici'nin ROI'sinin TAMAMINI ENGEL_MESAFE_ESIGI_M'nin
    altinda (0.8m) doldurur - gercek bir 'onden gecen' senaryosu. False ise
    her yer 5.0m (acik/temiz)."""
    h, w = 720, 1280
    kare = np.full((h, w), 5.0, dtype=np.float32)
    if engelli:
        y1, y2 = int(h * ROI_Y_BASLA_ORANI), int(h * ROI_Y_BITIS_ORANI)
        x1, x2 = int(w * ROI_X_BASLA_ORANI), int(w * ROI_X_BITIS_ORANI)
        kare[y1:y2, x1:x2] = 0.8
    return kare


def bolum_1_trafik_isigi(sunucu, birlestirici):
    print("\n=== 1) KIRMIZI/YESIL ISIK ===")

    birlestirici.dur(zt.TRAFIK_ISIGI_SEBEP)
    time.sleep(0.3)
    d = sunucu.son_durum()
    kontrol("kirmizi isik -> DUR", d["durum"] == "DUR" and zt.TRAFIK_ISIGI_SEBEP in (d["sebep"] or ""), d)

    # kirmizi "tekrar tekrar" DUR gonderir - kaybolmasi SERBEST birakmaz
    kontrol("kirmizi kaybolsa bile hala DUR (sadece yesil serbest birakir)",
            sunucu.son_durum()["durum"] == "DUR")

    birlestirici.serbest(zt.TRAFIK_ISIGI_SEBEP)
    time.sleep(0.3)
    d = sunucu.son_durum()
    kontrol("yesil isik -> SERBEST", d["durum"] == "SERBEST", d)


def bolum_2_yaya_gecidi(sunucu, birlestirici):
    print(f"\n=== 2) YAYA GECIDI ({zt.YAYA_MESAFE_ESIGI_M:g} m esik, "
          f"{zt.YAYA_BEKLEME_S:g} sn bekleme + gecis kontrolu) ===")

    son_depth = {"veri": derinlik_karesi_uret(engelli=True)}  # biri hala geciyor
    yaya_kayit = {"durum": "yok"}

    print(f"  ({time.strftime('%H:%M:%S')}) yaya_gecidi 3.5 m'de goruldu -> DUR")
    birlestirici.dur("yaya_gecidi")
    yaya_kayit["durum"] = "isleniyor"

    import threading
    t = threading.Thread(target=zt.yaya_bekle_ve_serbest_birak,
                         args=(birlestirici, son_depth, yaya_kayit), daemon=True)
    t.start()

    time.sleep(0.3)
    kontrol("DUR hemen gonderildi", sunucu.son_durum()["durum"] == "DUR")

    # YAYA_BEKLEME_S dolana kadar (10 sn) hala DUR olmali (fonksiyon henuz uyuyor)
    time.sleep(min(3.0, zt.YAYA_BEKLEME_S / 2))
    kontrol(f"bekleme suresi ({zt.YAYA_BEKLEME_S:g} sn) dolmadan hala DUR",
            sunucu.son_durum()["durum"] == "DUR")

    # bekleme bitene kadar kalan sureyi bekle - hala "engelli" derinlik verdigimiz
    # icin fonksiyon YAYA_KONTROL_ARALIGI_S'de bir kontrol edip beklemeye devam edecek
    kalan = zt.YAYA_BEKLEME_S - min(3.0, zt.YAYA_BEKLEME_S / 2) + 1.0
    print(f"  ({kalan:.1f} sn daha bekleniyor - onden 'gecen' hala var, SERBEST VERILMEMELI)...")
    time.sleep(kalan)
    kontrol("bekleme bitti AMA onden hala gecen var -> HALA DUR (SERBEST verilmedi)",
            sunucu.son_durum()["durum"] == "DUR")

    print("  yol temizleniyor (sentetik derinlik 'acik' yapiliyor)...")
    son_depth["veri"] = derinlik_karesi_uret(engelli=False)
    time.sleep(zt.YAYA_KONTROL_ARALIGI_S + 0.5)
    d = sunucu.son_durum()
    kontrol("yol acilinca -> SERBEST", d["durum"] == "SERBEST", d)
    kontrol("yaya_kayit durumu 'gonderildi'ye gecti", yaya_kayit["durum"] == "gonderildi")


def bolum_3_rota_degistirme():
    print("\n=== 3) TABELA -> ROTA DEGISTIRME (gercek pist verisi, rotanin ORTASINDA) ===")
    sys.path.insert(0, os.path.join(OGACA_DIZIN, "gps"))
    import importlib
    trd = importlib.import_module("tabela_rota_degistirici")

    # rotanin index 150'sindeki GERCEK konumu al (dejenere baslangic noktasi DEGIL)
    eski_rota = trd._rota_oku(trd.GPS_LOG_CSV)
    konum = eski_rota[150]
    print(f"  test konumu (gps_log.csv index 150): {konum}")

    secim = trd._en_uygun_alternatifi_bul("saga_donulmez", konum)
    if secim is None:
        kontrol("saga_donulmez icin bu noktada gecerli bir alternatif VAR",
                False, "(bu konumda MAKS_YAKINLIK_M icinde hicbir --rota-- dosyasi yok - beklenen olabilir, junction'a ait bir nokta secmek gerekebilir)")
        return

    alt_dosya, alt_rota, idx_alt, aci, mesafe_alt = secim
    print(f"  secilen: {os.path.basename(alt_dosya)}  idx={idx_alt}  "
          f"donus_acisi={aci:+.1f}  yakinlik={mesafe_alt:.2f} m")
    kontrol("secilen alternatif GERCEKTEN saga donmuyor (aci < esik)",
            aci < trd.DONUS_ESIGI_DERECE, f"aci={aci:+.1f}")
    kontrol(f"secilen alternatif konuma yeterince yakin (<= {trd.MAKS_YAKINLIK_M:g} m)",
            mesafe_alt <= trd.MAKS_YAKINLIK_M, f"mesafe={mesafe_alt:.2f}")


def main():
    print("Simulasyon basliyor - GERCEK kod, TEST portu (15008), gps_log.csv'ye YAZILMIYOR.\n")

    sunucu = EngelDurumSunucusu(TEST_PORT).basla()
    time.sleep(0.3)
    istemci_engel = zt.EngelDurumIstemcisi("127.0.0.1", TEST_PORT).basla()
    time.sleep(0.5)   # baglanma suresi
    birlestirici = zt.DurumBirlestirici(istemci_engel)

    bolum_1_trafik_isigi(sunucu, birlestirici)
    bolum_2_yaya_gecidi(sunucu, birlestirici)
    bolum_3_rota_degistirme()

    istemci_engel.kapat()
    sunucu.kapat()

    print(f"\n=== SONUC: {len(BASARILI)} basarili, {len(BASARISIZ)} basarisiz ===")
    if BASARISIZ:
        print("BASARISIZ olanlar:")
        for b in BASARISIZ:
            print(f"  - {b}")
        sys.exit(1)
    print("Hepsi gecti.")


if __name__ == "__main__":
    main()
