"""
teknofest_lane_preprocess.py
-----------------------------------------------------------------------------
Amac: Llamas veri seti ile egitilmis bir CLRNet (.pth) modelini, Teknofest
Robotaksi pistinden alinan goruntuler uzerinde daha iyi calistirmak icin
test-time (inference oncesi) domain adaptasyonu / normalizasyon.

Neden gerekli?
Teknofest goruntuleri Llamas'a gore genelde:
  - Asiri poz almis (parlak gokyuzu, yuksek kontrast asfalt)
  - Daha soguk/mavi renk tonunda
  - Farkli global parlaklik/kontrast istatistiklerine sahip
Bu fark, CLRNet'in ogrendigi gorsel oncul (prior) ile test goruntusu
arasinda dagilim kaymasi (distribution shift) yaratir ve seritlerin
bir kismi kacirilir.

Bu script su adimlari uygular (hepsi acilip kapatilabilir):
  1) Gray-World White Balance      -> renk dengesini notrlestirir
  2) Adaptif Gamma Duzeltme        -> asiri pozu / karanlik alani dengeler
  3) CLAHE (LAB, L kanali)         -> yerel kontrasti Llamas'a yaklastirir
  4) Histogram Eslestirme          -> global ton dagilimini bir Llamas
                                       referans karesine eslestirir
  5) (Opsiyonel) ROI kirpma        -> ust gokyuzu bandini azaltip
                                       CLRNet'in gordugu goruntu oranini
                                       Llamas'a benzetir
  6) Boyutlandirma                 -> CLRNet config'indeki egitim
                                       cozunurlugune (ornek: 590x1640 veya
                                       kendi config'inizdeki img_h/img_w)

Kullanim:
    python teknofest_lane_preprocess.py \
        --input_dir ./teknofest_frames \
        --output_dir ./teknofest_frames_adapted \
        --reference ./llamas_ref.png \
        --img_h 590 --img_w 1640

Not: reference verilmezse histogram eslestirme adimi atlanir, sadece
white-balance + gamma + CLAHE uygulanir (yine de fayda saglar).

Sonra CLRNet inference kodunuzda, goruntuyu modele vermeden once bu
`adapt_image()` fonksiyonunu cagirmaniz yeterli.
-----------------------------------------------------------------------------
"""

import argparse
import glob
import os

import cv2
import numpy as np


# -----------------------------------------------------------------------
# 1) Gray-World White Balance
# -----------------------------------------------------------------------
def gray_world_white_balance(img: np.ndarray) -> np.ndarray:
    """Basit gray-world varsayimiyla renk dengesini duzeltir."""
    img = img.astype(np.float32)
    b, g, r = cv2.split(img)
    mean_b, mean_g, mean_r = b.mean(), g.mean(), r.mean()
    mean_gray = (mean_b + mean_g + mean_r) / 3.0

    # sifira bolmeyi engelle
    eps = 1e-6
    b = b * (mean_gray / (mean_b + eps))
    g = g * (mean_gray / (mean_g + eps))
    r = r * (mean_gray / (mean_r + eps))

    out = cv2.merge([b, g, r])
    return np.clip(out, 0, 255).astype(np.uint8)


# -----------------------------------------------------------------------
# 2) Adaptif Gamma Duzeltme (asiri poz / dusuk poz dengeleme)
# -----------------------------------------------------------------------
def adaptive_gamma_correction(img: np.ndarray, target_mean: float = 115.0) -> np.ndarray:
    """
    Goruntunun ortalama parlakligini hedef degere ('target_mean')
    yaklastirmak icin gamma katsayisini otomatik hesaplar.
    Teknofest goruntuleri genelde cok parlak (asiri pozlu) oldugundan
    gamma > 1 uygulanarak koyultulur; karanlik karelerde ise tam tersi olur.
    """
    gray_mean = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).mean()
    gray_mean = max(gray_mean, 1e-3)

    # log(target/255) / log(mean/255) formulu ile gamma hesapla
    gamma = np.log(target_mean / 255.0) / np.log(gray_mean / 255.0)
    gamma = np.clip(gamma, 0.4, 2.5)  # asiri agresif duzeltmeyi engelle

    inv_gamma = 1.0 / gamma
    table = np.array(
        [((i / 255.0) ** inv_gamma) * 255 for i in range(256)]
    ).astype(np.uint8)
    return cv2.LUT(img, table)


# -----------------------------------------------------------------------
# 3) CLAHE ile yerel kontrast normalizasyonu (LAB uzayinda L kanali)
# -----------------------------------------------------------------------
def apply_clahe(img: np.ndarray, clip_limit: float = 2.5, tile_grid=(8, 8)) -> np.ndarray:
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    clahe = cv2.createCLAHE(clipLimit=clip_limit, tileGridSize=tile_grid)
    l2 = clahe.apply(l)
    lab2 = cv2.merge([l2, a, b])
    return cv2.cvtColor(lab2, cv2.COLOR_LAB2BGR)


# -----------------------------------------------------------------------
# 4) Histogram eslestirme (referans Llamas karesine gore)
# -----------------------------------------------------------------------
def match_histograms(src: np.ndarray, reference: np.ndarray) -> np.ndarray:
    """
    Her kanal icin src goruntusunun histogramini, reference goruntusunun
    histogramina eslestirir (klasik CDF eslestirme). Ekstra bagimlilik
    gerektirmez (scikit-image olmadan calisir).
    """
    matched = np.zeros_like(src)
    for c in range(3):
        src_hist, _ = np.histogram(src[:, :, c].ravel(), 256, [0, 256])
        ref_hist, _ = np.histogram(reference[:, :, c].ravel(), 256, [0, 256])

        src_cdf = np.cumsum(src_hist).astype(np.float64)
        src_cdf /= src_cdf[-1] + 1e-8

        ref_cdf = np.cumsum(ref_hist).astype(np.float64)
        ref_cdf /= ref_cdf[-1] + 1e-8

        # her src degeri icin en yakin ref_cdf degerini bul (lookup table)
        lut = np.zeros(256, dtype=np.uint8)
        ref_idx = 0
        for src_idx in range(256):
            while ref_idx < 255 and ref_cdf[ref_idx] < src_cdf[src_idx]:
                ref_idx += 1
            lut[src_idx] = ref_idx

        matched[:, :, c] = cv2.LUT(src[:, :, c], lut)
    return matched


# -----------------------------------------------------------------------
# 5) Opsiyonel ROI kirpma - ust gokyuzu bandini azaltma
# -----------------------------------------------------------------------
def crop_sky_band(img: np.ndarray, crop_ratio: float = 0.08) -> np.ndarray:
    """
    Teknofest goruntulerinde gokyuzu Llamas'a gore daha genis ve bos
    (bulutsuz, doygun mavi) oldugundan, ust kisimdan kucuk bir bant
    kirpip tekrar orijinal boyuta yeniden olceklemek modelin dikkatini
    yol/serit bolgesine kaydirmaya yardimci olabilir.
    crop_ratio=0.0 ise bu adim atlanir.
    """
    if crop_ratio <= 0:
        return img
    h, w = img.shape[:2]
    y0 = int(h * crop_ratio)
    cropped = img[y0:, :]
    return cv2.resize(cropped, (w, h), interpolation=cv2.INTER_LINEAR)


# -----------------------------------------------------------------------
# Tum pipeline
# -----------------------------------------------------------------------
def adapt_image(
    img: np.ndarray,
    reference: np.ndarray = None,
    img_h: int = None,
    img_w: int = None,
    use_white_balance: bool = True,
    use_gamma: bool = True,
    use_clahe: bool = True,
    use_hist_match: bool = True,
    use_sky_crop: bool = True,
    sky_crop_ratio: float = 0.08,
) -> np.ndarray:
    out = img.copy()

    if use_white_balance:
        out = gray_world_white_balance(out)

    if use_gamma:
        out = adaptive_gamma_correction(out)

    if use_clahe:
        out = apply_clahe(out)

    if use_hist_match and reference is not None:
        # boyutlari gecici olarak esitle (histogram hesaplamasi icin sart degil
        # ama tutarlilik acisindan iyi olur)
        out = match_histograms(out, reference)

    if use_sky_crop:
        out = crop_sky_band(out, sky_crop_ratio)

    if img_h is not None and img_w is not None:
        out = cv2.resize(out, (img_w, img_h), interpolation=cv2.INTER_LINEAR)

    return out


# -----------------------------------------------------------------------
# CLRNet inference'a entegrasyon icin ornek
# -----------------------------------------------------------------------
def clrnet_preprocess_hook(frame_bgr: np.ndarray, reference: np.ndarray, cfg) -> np.ndarray:
    """
    CLRNet'in kendi dataloader/transform pipeline'ina girmeden HEMEN once
    cagirin. cfg objesinden img_h / img_w gibi degerleri kendi config
    dosyanizdaki isimlere gore alin (ornek: cfg.img_h, cfg.img_w veya
    cfg.ori_img_h / cfg.ori_img_w -- CLRNet config'inize bakin).

    Ornek kullanim (kendi inference scriptinizde):
        ref = cv2.imread("llamas_ref.png")
        frame = cv2.imread("teknofest_frame.jpg")
        adapted = clrnet_preprocess_hook(frame, ref, cfg)
        # ardindan CLRNet'in normal transform/normalize adimlarini uygulayin
    """
    return adapt_image(
        frame_bgr,
        reference=reference,
        img_h=getattr(cfg, "img_h", None),
        img_w=getattr(cfg, "img_w", None),
    )


# -----------------------------------------------------------------------
# CLI: klasordeki tum goruntuleri toplu isle
# -----------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="Teknofest -> Llamas domain adaptasyonu")
    parser.add_argument("--input_dir", required=True, help="Teknofest ham goruntulerinin klasoru")
    parser.add_argument("--output_dir", required=True, help="Isli goruntulerin yazilacagi klasor")
    parser.add_argument("--reference", default=None, help="Llamas'tan tipik bir referans goruntu (histogram eslestirme icin)")
    parser.add_argument("--img_h", type=int, default=None, help="CLRNet config'inizdeki egitim yuksekligi")
    parser.add_argument("--img_w", type=int, default=None, help="CLRNet config'inizdeki egitim genisligi")
    parser.add_argument("--sky_crop_ratio", type=float, default=0.08)
    parser.add_argument("--no_hist_match", action="store_true")
    parser.add_argument("--no_sky_crop", action="store_true")
    args = parser.parse_args()

    os.makedirs(args.output_dir, exist_ok=True)

    reference_img = None
    if args.reference and not args.no_hist_match:
        reference_img = cv2.imread(args.reference)
        if reference_img is None:
            print(f"UYARI: referans goruntu okunamadi: {args.reference} -- histogram eslestirme atlanacak.")

    exts = ("*.jpg", "*.jpeg", "*.png", "*.bmp")
    paths = []
    for e in exts:
        paths.extend(glob.glob(os.path.join(args.input_dir, e)))
    paths.sort()

    if not paths:
        print(f"UYARI: {args.input_dir} icinde goruntu bulunamadi.")
        return

    for p in paths:
        img = cv2.imread(p)
        if img is None:
            print(f"Atlaniyor (okunamadi): {p}")
            continue

        adapted = adapt_image(
            img,
            reference=reference_img,
            img_h=args.img_h,
            img_w=args.img_w,
            use_hist_match=(reference_img is not None),
            use_sky_crop=not args.no_sky_crop,
            sky_crop_ratio=args.sky_crop_ratio,
        )

        out_path = os.path.join(args.output_dir, os.path.basename(p))
        cv2.imwrite(out_path, adapted)
        print(f"OK: {p} -> {out_path}")

    print(f"\nToplam {len(paths)} goruntu islendi. Cikti klasoru: {args.output_dir}")


if __name__ == "__main__":
    main()
