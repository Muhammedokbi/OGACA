"""Serit-ZED kamerasindan (serit_zed.py, seri no farkli - engel_zed.py'nin
kamerasindan AYRI) surekli goruntu okuyup YOLOPv2 ile suruleblir-alan (drivable
area) maskesinden aracin serit icindeki YATAY (lateral) sapmasini hesaplar.

main.py'den TAMAMEN AYRI bir surec olarak calisir (engel_zed_gozlemci.py ile
ayni sebep: main.py'nin surus dongusunu kamera/model islemesiyle YAVASLATMAMAK
icin). Sonuc (offset, guven) serit_durum_kanali.py uzerinden main.py'ye
gonderilir; main.py bunu SADECE DUZ yolda (rota viraja girmemisken) GPS
direksiyonuna EK bir duzeltme olarak kullanir - virajlarda tamamen GPS'e
guvenilir (bkz. main.py rota_egriligi_duz_mu).

Merkezleme SERIT CIZGISI maskesinden (ll) hesaplanir, suruleblir-alan (da)
maskesinden DEGIL. Ilk denemede da_mask kullanilmisti ama sahada net bir
sorun cikti: da_mask "buradan araba gecebilir" (asfalt/zemin) demektir,
beyaz/sari cizginin USTU de zemin oldugu icin da_mask cizgiyi de kapsar -
yani "kaldirimin ortasi"na gore merkezliyordu, "iki serit cizgisi arasi"na
gore DEGIL. Araç seride yakinsa/uzerindeyse bile da_mask degismiyordu, o
yuzden direksiyon hic tepki vermiyormus gibi gorunuyordu. ll_mask ise
cizginin PIKSEL KONUMUNU verir - kesikli cizgilerdeki bosluklari
kaybetmesi (test edildi, kesikli cizgi bile dolu cikiyor) sadece "bu cizgi
kesikli mi" sorusu icin sorunlu; "cizgi yatayda NEREDE" sorusu icin
sorun degil, dolayisiyla merkezleme icin guvenle kullanilabilir. da_mask
SADECE gorsel arka plan (yesil alan) icin hala hesaplanir.
"""
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch

from serit_zed import SeritZedDenetleyici, VARSAYILAN_SERI_NO
from serit_durum_kanali import SeritDurumIstemcisi

# yolop/ OGACA altinda gps/ ile kardes klasor - model/yardimci fonksiyonlari
# oradan import edebilmek icin yola eklenir.
YOLOP_DIR = Path(__file__).resolve().parent.parent / "yolop"
if str(YOLOP_DIR) not in sys.path:
    sys.path.insert(0, str(YOLOP_DIR))

from utils.utils import letterbox, driving_area_mask, lane_line_mask, select_device  # noqa: E402

AGIRLIK_DOSYASI = str(YOLOP_DIR / "data" / "weights" / "yolopv2.pt")
IMG_SIZE = 640
STRIDE = 32
CIHAZ = "0"   # CUDA GPU 0 - RTX 3070 Ti bu is icin fazlasiyla yeterli

SERIT_DURUM_IP = "127.0.0.1"
SERIT_DURUM_PORT = 5009        # main.py'deki SERIT_DURUM_PORT ile AYNI olmali

# Kamera ilk acilista hazir olmayabilir (USB enumerasyonu, baska bir surecin
# gec birakmasi vb.) - tek seferlik deneyip pes etmek yerine bu araliklarla
# surekli denenir (MQTT reconnect_delay ile ayni felsefe).
KAMERA_YENIDEN_DENEME_S = 3.0
# Ust uste bu kadar grab basarisiz olursa kamera GERCEKTEN kopmus sayilir ve
# kapatilip yeniden acilmaya calisilir (tek seferlik glitch'lerde YENIDEN
# ACMAYA GEREK YOK, kare_al zaten None donup bir sonrakini dener).
KAMERA_KURTARMA_ESIK = 150

# Arac-yakini bant: goruntunun bu dikey araligindaki suruleblir-alan
# genisligine bakilir (asagisi = araca daha yakin, cok asagisi kaputun
# gorunecegi kismi olabilir).
# ONEMLI: bant DAR (0.60-0.85) iken bir cizgi (ozellikle golge/koni
# arkasinda kalan) sikca bu araligin disina dusuyor, bu da "tek cizgi"
# fallback'ini (dusuk guven) gereginden fazla tetikliyordu - saha
# geri bildirimi: "iki serit arasina bakmiyor, sadece sol/tek serite gore
# yapiyor". Bant genisletildi (0.45-0.92) ki her iki cizginin de
# YAKIN-ORTA mesafede yakalanma sansi artsin.
BANT_Y_BASLA_ORANI = 0.45
BANT_Y_BITIS_ORANI = 0.92
MIN_PIKSEL = 200          # da_mask (gorsel arka plan) icin - bandin daha az piksel iceriyorsa yesil alan bos sayilir

# Serit CIZGISI ince oldugu icin (zemin gibi genis bir alan degil) cok
# daha az piksel icerir - ayni MIN_PIKSEL esigi burada hep "yok" derdi.
# Bant genisledigi icin bu esik de biraz dusuruldu (12) - genis bantta
# UZAKTAKI bir cizginin toplam piksel sayisi YAKINDAKINE gore zaten az
# olur, esik cok yuksek kalirsa uzak ama gercek bir cizgi yine kacar.
MIN_PIKSEL_CIZGI = 12

GORUNTU_DOSYASI = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "logs", "serit_zed_goruntu.jpg")
GORUNTU_GENISLIK = 480
GORUNTU_YUKSEKLIK = 270
GORUNTU_YAZMA_ARALIGI_S = 0.1
GONDERME_ARALIGI_S = 0.1        # main.py'nin PUB_INTERVAL'iyla ayni mertebede

# Ham da_mask (arayuz onizlemesinde gorulen yesil alan) parcali/delikli
# cikiyor - asfalt dokusu/golge/beyaz cizgi uzerinde YOLOPv2 tek tek
# pikselleri atlayabiliyor. Bu, offset hesabini (min/max x) gereksiz yere
# titretebilir. Morfolojik KAPAMA (once genislet, sonra ayni kadar
# daralt) kucuk delikleri doldurur, disaridan gorunen alani DEGISTIRMEZ.
MASK_KAPATMA_CEKIRDEGI = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))


def maske_temizle(da_mask: np.ndarray) -> np.ndarray:
    """da_mask (0/1, herhangi bir int/float turu) icindeki delikleri
    doldurup temizlenmis 0/1 uint8 mask doner. Iki asama:
    1) Morfolojik KAPAMA: yakin/kopuk parcaciklari birlestirir (kucuk
       bosluklari boyutuna bakmaksizin kapatir, ama BUYUK delikler icin
       yetersiz kalir).
    2) Delik doldurma (flood-fill): 1'den sonra hala alanin icinde TAMAMEN
       cevrelenmis kalan bosluklar - boyutu ne olursa olsun - doldurulur.
       (Kararsiz/gri kalan buyukce bosluklarin sebebi buydu.) Sadece disari
       acik olmayan (yani gercekten "delik" olan) bolgeler doldurulur -
       alanin disindaki gercek asfalt/kaldirim etkilenmez."""
    mask_u8 = ((da_mask > 0).astype(np.uint8)) * 255
    kapali = cv2.morphologyEx(mask_u8, cv2.MORPH_CLOSE, MASK_KAPATMA_CEKIRDEGI)

    h, w = kapali.shape[:2]
    disaridan_doldur = kapali.copy()
    flood_maskesi = np.zeros((h + 2, w + 2), np.uint8)
    cv2.floodFill(disaridan_doldur, flood_maskesi, (0, 0), 255)
    # disaridan_doldur simdi: orijinal alan + disaridan ulasilabilen HER
    # SEY = 255. Bunun tersi, SADECE disaridan ulasilamayan (yani icerde
    # tamamen cevrili) delikleri verir.
    ic_delikler = cv2.bitwise_not(disaridan_doldur)
    doldurulmus = cv2.bitwise_or(kapali, ic_delikler)

    return (doldurulmus > 0).astype(np.uint8)


# Kamera aracin TAM ORTASINA degil, montaj sirasinda hafif sola/saga
# kaymis olabilir - bu durumda "goruntu genislik-ortasi (w/2) = aracin
# gercek merkezi" varsayimi YANLIS olur, offset hep sistematik bir yone
# kayar (kamera saga kayik montelenmisse arac tam ortadayken bile offset
# 0 degil, hep negatif/pozitif bir deger okunur).
#
# KALIBRASYON: araci CETVELLE olcerek iki cizginin TAM ORTASINA yerlestirin,
# onizlemedeki "offset" degerine bakin. Sifir degilse, bu sabiti asagidaki
# yonde ayarlayip offsetin sifira yaklasmasini saglayin:
#   offset POZITIF okunuyorsa (oysa arac gercekten ortadaysa) -> bu sabiti
#   POZITIF yapin (kamera saga kayik demektir, "gercek merkez" goruntude
#   daha sagda).
KAMERA_MERKEZ_BIAS_PX = 0.0


def serit_offset_hesapla(ll_mask: np.ndarray):
    """ll_mask (H,W) 0/1 serit CIZGISI (beyaz/sari boya) piksel maskesi.
    Yakin banttaki goruntu merkezine EN YAKIN sol ve sag cizgiyi bulup tam
    ortalarini hedef alir - "iki cizgi arasinda kal" mantigi. Donen:
    (offset [-1..1], guven [0..1]). offset > 0 -> hedef merkez goruntunun
    SAGINDA (arac SOLA kaymis demektir, direksiyon SAGA duzeltilmeli).

    Sadece HER IKI cizgi de gorulduysunde guven yuksek olur - tek cizgi
    gorulmesi (digeri kadraj disi/tespit edilememis) hangi serit
    genisliginde oldugumuzu bilmeden merkez tahmini yapmak GUVENSIZ
    olacagi icin dusuk guvenle isaretlenir (main.py bu durumda GPS'e
    guvenmeye devam eder)."""
    h, w = ll_mask.shape[:2]
    y0 = int(h * BANT_Y_BASLA_ORANI)
    y1 = int(h * BANT_Y_BITIS_ORANI)
    bant = ll_mask[y0:y1, :]
    # sol/sag piksel kumesini ayirmak icin SAF geometrik merkez kullanilir
    # (kamera montaj kaymasi burada onemsiz, sadece "hangi cizgi hangi
    # tarafta" sorusu icin bir ayrim noktasi lazim).
    goruntu_orta_x = w / 2.0
    orta_idx = int(goruntu_orta_x)
    # offset'in GERCEKTEN sifir sayilacagi nokta ise (kamera montaj kaymasi
    # telafi edilerek) aracin GERCEK merkezidir - bkz. KAMERA_MERKEZ_BIAS_PX.
    arac_merkez_x = goruntu_orta_x + KAMERA_MERKEZ_BIAS_PX

    sol_xs = np.nonzero(bant[:, :orta_idx])[1]
    sag_xs = np.nonzero(bant[:, orta_idx:])[1]

    sol_var = len(sol_xs) >= MIN_PIKSEL_CIZGI
    sag_var = len(sag_xs) >= MIN_PIKSEL_CIZGI

    if not sol_var and not sag_var:
        return 0.0, 0.0

    if sol_var and sag_var:
        # Araca EN YAKIN cizgi pikseli: solda goruntu ortasina en yakin
        # (yani en SAGDAKI) piksel, sagda en SOLDAKI piksel.
        sol_cizgi_x = float(sol_xs.max())
        sag_cizgi_x = float(sag_xs.min()) + orta_idx
        serit_orta_x = (sol_cizgi_x + sag_cizgi_x) / 2.0
        guven = 1.0
    else:
        # Tek cizgi gorunuyor - serit genisligini VARSAYMADAN guvenilir bir
        # merkez tahmini yapilamaz. Yine de yon bilgisi olarak dusuk
        # guvenle bildirilir (main.py SERIT_GUVEN_ESIK altinda oldugu icin
        # zaten bunu yok sayip GPS'e guvenecek - ileride kalibre edilirse
        # kullanilabilir).
        if sol_var:
            serit_orta_x = float(sol_xs.max())
        else:
            serit_orta_x = float(sag_xs.min()) + orta_idx
        guven = 0.15

    offset = (serit_orta_x - arac_merkez_x) / (w / 2.0)
    offset = max(-1.0, min(1.0, offset))

    return offset, guven


def _goruntu_uzerine_ciz(frame_bgr, da_mask, ll_mask, offset, guven):
    h, w = frame_bgr.shape[:2]
    overlay = frame_bgr.copy()
    overlay[da_mask.astype(bool)] = (0, 200, 0)      # yesil = suruleblir alan (sadece gorsel baglam)
    frame = cv2.addWeighted(overlay, 0.35, frame_bgr, 0.65, 0)
    # Macenta = merkezlemeyi BELIRLEYEN gercek serit-cizgisi pikselleri -
    # offset/guven bundan hesaplaniyor, yesil alandan DEGIL.
    frame[ll_mask.astype(bool)] = (255, 0, 255)

    y0 = int(h * BANT_Y_BASLA_ORANI)
    y1 = int(h * BANT_Y_BITIS_ORANI)
    cv2.rectangle(frame, (0, y0), (w, y1), (255, 255, 0), 1)

    # Beyaz cizgi: aracin KALIBRE EDILMIS gercek merkezi (goruntu geometrik
    # ortasi + KAMERA_MERKEZ_BIAS_PX) - offset SIFIR kabul edilen referans
    # burasidir, sadece goruntunun geometrik ortasi DEGIL.
    arac_merkez_x = int(w / 2.0 + KAMERA_MERKEZ_BIAS_PX)
    cv2.line(frame, (arac_merkez_x, y0), (arac_merkez_x, y1), (255, 255, 255), 1)
    hedef_x = int(arac_merkez_x + offset * (w / 2.0))
    renk = (0, 255, 0) if guven > 0.3 else (0, 165, 255)
    cv2.line(frame, (hedef_x, y0), (hedef_x, y1), renk, 2)

    cv2.putText(frame, f"offset {offset:+.2f}  guven {guven:.2f}",
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, renk, 2)
    return frame


def _model_yukle():
    """Model dosyasini yukleyip GPU'ya tasir. Herhangi bir adim basarisiz
    olursa (dosya yok/bozuk, CUDA yok, GPU'ya sigmiyor) surec CIKMAZ -
    (None, None, None) doner, cagiran taraf bunu gorup temiz sekilde
    sonlanir. CUDA istenip bulunamazsa CPU'ya duserek DEVAM ETMEYI dener
    (yavas ama calisir) - hicbir GPU olmayan bir makinede bile surec
    aciklama vererek CPU'da calismaya devam etsin diye."""
    print(f"[SERIT-GOZLEMCI] YOLOPv2 modeli yukleniyor: {AGIRLIK_DOSYASI}")
    try:
        model = torch.jit.load(AGIRLIK_DOSYASI)
    except Exception as e:
        print(f"[SERIT-GOZLEMCI] [HATA] model yuklenemedi ({AGIRLIK_DOSYASI}): {e}")
        return None, None, None

    try:
        device = select_device(CIHAZ)
    except AssertionError as e:
        print(f"[SERIT-GOZLEMCI] [UYARI] {e} -> CPU'ya dusuluyor (yavas calisir).")
        device = select_device("cpu")

    half = device.type != "cpu"
    try:
        model = model.to(device)
        if half:
            model.half()
        model.eval()
        if device.type != "cpu":
            model(torch.zeros(1, 3, IMG_SIZE, IMG_SIZE)
                  .to(device).type_as(next(model.parameters())))
    except Exception as e:
        print(f"[SERIT-GOZLEMCI] [HATA] model {device} uzerine hazirlanamadi: {e}")
        return None, None, None

    print(f"[SERIT-GOZLEMCI] model hazir ({device}).")
    return model, device, half


def _kamera_ac_bekleyerek():
    """Kamera hazir olana kadar KAMERA_YENIDEN_DENEME_S araliklarla dener,
    hicbir zaman pes etmez (arayuzden tek seferlik baslatildigi icin -
    kamera birkac saniye gec takilirsa/enumerate olursa surec bosuna
    olup gitmesin). KeyboardInterrupt (arayuzun durdur() SIGINT'i) ile
    disaridan kesilebilir."""
    kamera = SeritZedDenetleyici(serial_number=VARSAYILAN_SERI_NO)
    while not kamera.ac():
        print(f"[SERIT-GOZLEMCI] kamera acilamadi, {KAMERA_YENIDEN_DENEME_S:g} sn "
              "sonra tekrar denenecek.")
        time.sleep(KAMERA_YENIDEN_DENEME_S)
    return kamera


_CLAHE = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))


def _golge_azalt(frame_bgr: np.ndarray) -> np.ndarray:
    """Golgeli asfaltta serit tespiti bozulmasin diye yerel kontrast
    normalizasyonu (CLAHE, LAB uzayinda sadece L/parlaklik kanali).
    Golgeli bolgeleri aydinlatip zemin ile daha yakin bir parlaklik
    araligina getirir, cizginin gorunurlugunu iyilestirir. Renk (a/b
    kanallari) degismedigi icin sadece MODEL GIRDISI icin uygulanir -
    onizlemede gosterilen goruntu (frame_bgr) bundan ETKILENMEZ, operator
    hala dogal renkli goruntuyu gorur."""
    lab = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    l2 = _CLAHE.apply(l)
    lab2 = cv2.merge([l2, a, b])
    return cv2.cvtColor(lab2, cv2.COLOR_LAB2BGR)


def _kareyi_isle(model, device, half, frame_bgr):
    """Tek kareyi modele verip (offset, guven, da_mask, ll_mask) doner.
    offset/guven SERIT CIZGISI maskesinden (ll_mask) hesaplanir, da_mask
    sadece gorsel arka plan icin dondurulur. Herhangi bir adimda
    (letterbox/inference/mask) beklenmedik bir hata olursa yukari
    firlatilir - CAGIRAN bunu "bu kareyi atla" olarak yorumlar, surec
    COKMEZ."""
    frame_model_girdisi = _golge_azalt(frame_bgr)
    img = letterbox(frame_model_girdisi, IMG_SIZE, stride=STRIDE)[0]
    img = img[:, :, ::-1].transpose(2, 0, 1)
    img = np.ascontiguousarray(img)

    img_t = torch.from_numpy(img).to(device)
    img_t = img_t.half() if half else img_t.float()
    img_t /= 255.0
    if img_t.ndimension() == 3:
        img_t = img_t.unsqueeze(0)

    with torch.no_grad():
        _, seg, ll = model(img_t)
    da_mask = maske_temizle(driving_area_mask(seg))
    ll_mask = lane_line_mask(ll)
    offset, guven = serit_offset_hesapla(ll_mask)
    return offset, guven, da_mask, ll_mask


def main():
    model, device, half = _model_yukle()
    if model is None:
        print("[SERIT-GOZLEMCI] model hazirlanamadi, surec sonlandiriliyor.")
        return

    kamera = _kamera_ac_bekleyerek()
    istemci = SeritDurumIstemcisi(SERIT_DURUM_IP, SERIT_DURUM_PORT).basla()
    os.makedirs(os.path.dirname(GORUNTU_DOSYASI), exist_ok=True)

    print("[SERIT-GOZLEMCI] baslatildi, surekli okuma basliyor.")
    son_gonderme = 0.0
    son_yazma = 0.0
    basarisiz_ardisik = 0

    try:
        while True:
            frame_bgr = kamera.kare_al()
            if frame_bgr is None:
                basarisiz_ardisik += 1
                if basarisiz_ardisik in (25, 100):
                    print(f"[SERIT-GOZLEMCI] {basarisiz_ardisik} kare art arda "
                          "alinamadi (ZED grab basarisiz).")
                if basarisiz_ardisik >= KAMERA_KURTARMA_ESIK:
                    print("[SERIT-GOZLEMCI] kamera uzun suredir kare vermiyor "
                          "-> kapatilip yeniden acilmaya calisilacak.")
                    kamera.kapat()
                    kamera = _kamera_ac_bekleyerek()
                    basarisiz_ardisik = 0
                else:
                    time.sleep(0.02)
                continue
            basarisiz_ardisik = 0

            try:
                offset, guven, da_mask, ll_mask = _kareyi_isle(model, device, half, frame_bgr)
            except Exception as e:
                # Tek bir bozuk/beklenmedik kare (CUDA gecici hata, sekil
                # uyusmazligi vb.) YUZUNDEN TUM SUREC COKMEMELI - atla, devam et.
                print(f"[SERIT-GOZLEMCI] [UYARI] kare islenemedi, atlaniyor: {e}")
                time.sleep(0.02)
                continue

            simdi = time.time()
            if simdi - son_gonderme >= GONDERME_ARALIGI_S:
                son_gonderme = simdi
                istemci.gonder(offset, guven)

            if simdi - son_yazma >= GORUNTU_YAZMA_ARALIGI_S:
                son_yazma = simdi
                try:
                    onizleme = _goruntu_uzerine_ciz(frame_bgr, da_mask, ll_mask, offset, guven)
                    onizleme = cv2.resize(onizleme, (GORUNTU_GENISLIK, GORUNTU_YUKSEKLIK))
                    kok, uzanti = os.path.splitext(GORUNTU_DOSYASI)
                    gecici = f"{kok}.tmp{uzanti}"
                    cv2.imwrite(gecici, onizleme)
                    os.replace(gecici, GORUNTU_DOSYASI)
                except Exception as e:
                    print(f"[SERIT-GOZLEMCI] goruntu yazilamadi: {e}")
    except KeyboardInterrupt:
        pass
    finally:
        istemci.kapat()
        kamera.kapat()


if __name__ == "__main__":
    main()
