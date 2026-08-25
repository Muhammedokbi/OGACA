"""Tabela tespit PC'sinden gelen engel/yaya tabelalarini dinler VE ZED
kamerayla surekli 1 metre mesafe kontrolu yapar; main.py'ye DUR/SERBEST
bildirir.

main.py'den TAMAMEN AYRI bir surec olarak calisir (arayuz.py uzerinden
gizli arka plan sureci olarak baslatilir). main.py'nin surus dongusunu
ZED kare islemesiyle YAVASLATMAMAK icin boyle ayrildi.

Iki bagimsiz DUR kaynagi ayni kanala (main.py, port 5008) birlestirilerek
gonderilir - herhangi biri DUR istiyorsa arac durur, hicbiri istemeyince
SERBEST gonderilir:

  1) Surekli mesafe kontrolu: ZED acilista bir kere acilir ve program
     boyunca acik kalir. ENGEL_MESAFE_ESIGI_M (engel_zed.py) altina giren
     her nesne icin DUR, cikinca SERBEST.
  2) Tabela akisi: "yaya_gecidi"/"engel_tabelasi" tabelasi gorulunce hemen
     DUR, ZED ZATEN ACIK (yeniden acilmiyor) - TESPIT_SONRASI_BEKLEME_S +
     IZLEME_S kadar DUR tutulur (bu sure icinde hala engel varsa 1.
     maddedeki mesafe kontrolu zaten DUR'u surdurur).
  3) Trafik isigi: "trafik_isigi_kirmizi" gorulunce DUR, "trafik_isigi_yesil"
     gorulene kadar SURER (sabit bir izleme suresi YOK - kirmizi sustugunda
     degil, yesil GORULDUGUNDE serbest birakilir). "trafik_isigi_yesil"
     tek basina (kirmizidan sonra gelmemisse) hicbir sey yapmaz.
"""
import os
import threading
import time

import cv2

from tabela_dinleyici import TabelaDinleyici
from engel_zed import (EngelZedDenetleyici, ENGEL_MESAFE_ESIGI_M,
                        MIN_ENGEL_NOKTA, ROI_Y_BASLA_ORANI, ROI_Y_BITIS_ORANI,
                        ROI_X_BASLA_ORANI, ROI_X_BITIS_ORANI, ORNEK_ADIMI_PX,
                        YAMA_YARICAP_PX)
from engel_durum_kanali import EngelDurumIstemcisi

TABELA_PORT = 5003
TRAFIK_ISIGI_KIRMIZI = "trafik_isigi_kirmizi"
TRAFIK_ISIGI_YESIL = "trafik_isigi_yesil"
TRAFIK_ISIGI_SEBEP = "kirmizi_isik"
TABELA_DINLENECEKLER = ["yaya_gecidi", "engel_tabelasi",
                        TRAFIK_ISIGI_KIRMIZI, TRAFIK_ISIGI_YESIL]
# Tabela hala goruntudeyken (sureklice ayni mesaj gelirken) yeniden
# tetiklenmesin diye - bkz. tabela_dinleyici.py sessizlik_esigi_s.
TABELA_SESSIZLIK_ESIGI_S = 3.0

ENGEL_DURUM_IP = "127.0.0.1"
ENGEL_DURUM_PORT = 5008

TESPIT_SONRASI_BEKLEME_S = 5.0   # ZED zaten acik - bu sadece DUR'un oturmasi icin kisa bir bekleme
IZLEME_S = 30.0
KALP_ATISI_S = 1.0        # DUR mesaji bu araliklarla tekrarlanir (main.py stale kabul etmesin)

MESAFE_KONTROL_ARALIGI_S = 0.1
MESAFE_SEBEP = f"mesafe<{ENGEL_MESAFE_ESIGI_M:g}m"

# arayuz.py bu dosyayi kendi hizli dongusunde okuyup gosterir (bkz.
# arayuz.py _zed_goruntu_dongusu). VGA + kucuk JPEG oldugu icin artik her
# basarili karede yazmak ucuz - GORUNTU_YAZMA_ARALIGI_S kare-kontrol
# araligiyla ayni tutulup video akici gorunsun diye throttle kaldirildi.
GORUNTU_DOSYASI = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "logs", "engel_zed_goruntu.jpg")
GORUNTU_GENISLIK = 480
GORUNTU_YUKSEKLIK = 270
GORUNTU_YAZMA_ARALIGI_S = MESAFE_KONTROL_ARALIGI_S

# arayuz.py "ENGEL ZED GORUNTUSU" panelinin ustunde bu dosyayi okuyup en son
# okunan tabelayi metin olarak gosterir (bkz. arayuz.py _tabela_durum_dongusu) -
# resim gibi dosyaya yazilip mtime ile taze/bayat kontrolu yapiliyor.
TABELA_DURUM_DOSYASI = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                     "logs", "tabela_durum.txt")


def tabela_durumu_yaz(metin):
    try:
        os.makedirs(os.path.dirname(TABELA_DURUM_DOSYASI), exist_ok=True)
        gecici = TABELA_DURUM_DOSYASI + ".tmp"
        with open(gecici, "w", encoding="utf-8") as f:
            f.write(metin)
        os.replace(gecici, TABELA_DURUM_DOSYASI)
    except OSError:
        pass


class DurumBirlestirici:
    """Birden fazla bagimsiz kaynaktan (tabela akisi + surekli mesafe
    kontrolu) gelen DUR isteklerini tek kanalda birlestirir: herhangi biri
    aktifken DUR, hicbiri kalmayinca SERBEST gonderilir. Durum degisir
    degismez ANINDA gonderilir (eskiden sadece 1 sn'lik kalp atisini
    bekliyordu - engel gorulunce DUR'un gec gitmesinin sebebi buydu); kalp
    atisi sadece DUR'un main.py'de bayatlamamasi icin tekrarlar."""

    def __init__(self, istemci, kalp_atisi_s=KALP_ATISI_S):
        self.istemci = istemci
        self.kalp_atisi_s = kalp_atisi_s
        self._kilit = threading.Lock()
        self._aktif_sebepler = set()
        threading.Thread(target=self._kalp_atisi_dongusu, daemon=True).start()

    def dur(self, sebep):
        with self._kilit:
            yeni = sebep not in self._aktif_sebepler
            self._aktif_sebepler.add(sebep)
            sebepler = sorted(self._aktif_sebepler)
        if yeni:
            self.istemci.gonder("DUR", sebep=",".join(sebepler))

    def serbest(self, sebep):
        with self._kilit:
            if sebep not in self._aktif_sebepler:
                return
            self._aktif_sebepler.discard(sebep)
            kalan = bool(self._aktif_sebepler)
        if not kalan:
            self.istemci.gonder("SERBEST", sebep=None)

    def _kalp_atisi_dongusu(self):
        while True:
            with self._kilit:
                sebepler = sorted(self._aktif_sebepler)
            if sebepler:
                self.istemci.gonder("DUR", sebep=",".join(sebepler))
            time.sleep(self.kalp_atisi_s)


def _goruntu_uzerine_ciz(frame, engel_var):
    h, w = frame.shape[:2]
    y_basla = int(h * ROI_Y_BASLA_ORANI)
    y_bitis = int(h * ROI_Y_BITIS_ORANI)
    x_basla = int(w * ROI_X_BASLA_ORANI)
    x_bitis = int(w * ROI_X_BITIS_ORANI)
    cv2.rectangle(frame, (x_basla, y_basla), (x_bitis, y_bitis), (255, 255, 0), 1)
    for y in range(y_basla, y_bitis, ORNEK_ADIMI_PX):
        for x in range(x_basla, x_bitis, ORNEK_ADIMI_PX):
            cv2.circle(frame, (x, y), YAMA_YARICAP_PX, (255, 255, 0), 1)

    renk = (0, 0, 255) if engel_var else (0, 255, 0)
    metin = "ENGEL VAR" if engel_var else "engel yok"
    cv2.putText(frame, metin, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, renk, 2)
    cv2.putText(frame, f"esik: {ENGEL_MESAFE_ESIGI_M:g}m  min nokta: {MIN_ENGEL_NOKTA}",
                (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    return frame


class MesafeIzleyici:
    """ZED'den surekli kare okuyup en yakin nesnenin esik altinda olup
    olmadigini gunceller ve son goruntuyu (uzerinde durum yazisiyla)
    GORUNTU_DOSYASI'na yazar. TEK okuyucu burasi olmali - ayni anda baska
    yerden engel_zed.engel_var_mi()/kare_isle() cagrilmamali (kamera
    thread-safe degil)."""

    def __init__(self, engel_zed, aralik_s=MESAFE_KONTROL_ARALIGI_S):
        self.engel_zed = engel_zed
        self.aralik_s = aralik_s
        self.engel_var = False
        self._calisiyor = True
        self._son_yazma = 0.0
        self._basarisiz_ardisik = 0
        self._ilk_kare_geldi = False
        os.makedirs(os.path.dirname(GORUNTU_DOSYASI), exist_ok=True)

    def basla(self):
        threading.Thread(target=self._dongu, daemon=True).start()
        return self

    def _dongu(self):
        while self._calisiyor:
            engel_var, frame = self.engel_zed.kare_isle()
            self.engel_var = engel_var

            if frame is None:
                self._basarisiz_ardisik += 1
                # NEURAL derinlik modu ilk acilista motoru (TensorRT
                # optimizasyonu) kurana kadar grab() basarisiz doner - bu
                # sirasiz ~30-60 sn surebilir. Sessizce takilmis gibi
                # gorunmesin diye periyodik uyari basilir.
                if self._basarisiz_ardisik in (25, 100, 250) or self._basarisiz_ardisik % 500 == 0:
                    print(f"[ENGEL-GOZLEMCI] {self._basarisiz_ardisik} kare art arda "
                          "alinamadi (ZED grab basarisiz) - kamera/derinlik motoru "
                          "hala hazirlaniyor olabilir.")
            else:
                if not self._ilk_kare_geldi:
                    self._ilk_kare_geldi = True
                    print("[ENGEL-GOZLEMCI] ilk ZED karesi alindi, goruntu yazilacak.")
                self._basarisiz_ardisik = 0
                simdi = time.time()
                if simdi - self._son_yazma >= GORUNTU_YAZMA_ARALIGI_S:
                    self._son_yazma = simdi
                    self._goruntu_yaz(frame, engel_var)

            time.sleep(self.aralik_s)

    def _goruntu_yaz(self, frame, engel_var):
        try:
            frame = cv2.resize(frame, (GORUNTU_GENISLIK, GORUNTU_YUKSEKLIK))
            _goruntu_uzerine_ciz(frame, engel_var)
            # cv2.imwrite uzantidan codec secer - ".tmp" son ek olursa
            # codec bulunamaz, o yuzden ".jpg" uzantisi korunuyor.
            kok, uzanti = os.path.splitext(GORUNTU_DOSYASI)
            gecici = f"{kok}.tmp{uzanti}"
            cv2.imwrite(gecici, frame)
            os.replace(gecici, GORUNTU_DOSYASI)
        except Exception as e:
            print(f"[ENGEL-GOZLEMCI] goruntu yazilamadi: {e}")

    def kapat(self):
        self._calisiyor = False


def _mesafe_dur_serbest_dongusu(mesafe, birlestirici):
    while True:
        if mesafe.engel_var:
            birlestirici.dur(MESAFE_SEBEP)
        else:
            birlestirici.serbest(MESAFE_SEBEP)
        time.sleep(MESAFE_KONTROL_ARALIGI_S)


def main():
    tabela = TabelaDinleyici(
        TABELA_PORT,
        dinlenecek_tabelalar=TABELA_DINLENECEKLER,
        sessizlik_esigi_s=TABELA_SESSIZLIK_ESIGI_S,
    ).basla()
    engel_zed = EngelZedDenetleyici()
    durum_kanali = EngelDurumIstemcisi(ENGEL_DURUM_IP, ENGEL_DURUM_PORT).basla()
    birlestirici = DurumBirlestirici(durum_kanali)

    mesafe = None
    if engel_zed.ac():
        mesafe = MesafeIzleyici(engel_zed).basla()
        threading.Thread(target=_mesafe_dur_serbest_dongusu,
                          args=(mesafe, birlestirici), daemon=True).start()
        print(f"[ENGEL-GOZLEMCI] ZED surekli acik, {ENGEL_MESAFE_ESIGI_M:g} m "
              "esikle mesafe kontrolu basladi.")
    else:
        print("[ENGEL-GOZLEMCI] ZED kamera acilamadi, sadece tabela akisi "
              "(dogrulamasiz SERBEST) calisacak.")

    print(f"[ENGEL-GOZLEMCI] baslatildi, tabela bekleniyor (port {TABELA_PORT}) "
          f"-> {TABELA_DINLENECEKLER}")

    try:
        while True:
            olay = tabela.tuket()
            if olay is None:
                time.sleep(0.2)
                continue

            isim, _ = olay

            if isim == TRAFIK_ISIGI_YESIL:
                print("[ENGEL-GOZLEMCI] YESIL ISIK -> gec, umursama.")
                tabela_durumu_yaz("Yeşil ışık - geçiliyor")
                birlestirici.serbest(TRAFIK_ISIGI_SEBEP)
                continue

            if isim == TRAFIK_ISIGI_KIRMIZI:
                print("[ENGEL-GOZLEMCI] KIRMIZI ISIK -> arac duruyor, "
                      "yesil isik gorulene kadar bekleniyor.")
                tabela_durumu_yaz("Kırmızı ışık - bekleniyor")
                birlestirici.dur(TRAFIK_ISIGI_SEBEP)
                continue

            print(f"[ENGEL-GOZLEMCI] TABELA ALGILANDI: {isim} -> arac duruyor.")
            tabela_durumu_yaz(f"{isim} - duruluyor")
            birlestirici.dur(isim)

            if mesafe is None:
                print("[ENGEL-GOZLEMCI] ZED yok, engel kontrolu atlaniyor -> SERBEST.")
                tabela_durumu_yaz(f"{isim} - ZED yok, gecildi")
                birlestirici.serbest(isim)
                continue

            time.sleep(TESPIT_SONRASI_BEKLEME_S)

            print(f"[ENGEL-GOZLEMCI] {IZLEME_S:g} sn ZED ile engel izleniyor.")
            tabela_durumu_yaz(f"{isim} - ZED ile izleniyor")
            time.sleep(IZLEME_S)

            birlestirici.serbest(isim)
            tabela_durumu_yaz(f"{isim} - tamamlandı")
            print("[ENGEL-GOZLEMCI] izleme bitti -> tabela sebebi kalkti "
                  "(hala engel varsa mesafe kontrolu DUR'u surdurur).")
    except KeyboardInterrupt:
        pass
    finally:
        if mesafe is not None:
            mesafe.kapat()
        engel_zed.kapat()
        tabela.kapat()
        durum_kanali.kapat()


if __name__ == "__main__":
    main()
