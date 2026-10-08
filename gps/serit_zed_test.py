"""serit_zed.py'nin baglanti testi: kamerayi acar, birkac kare grab eder,
son kareyi diske kaydeder. Kamera fiziksel olarak takiliyken calistirilir:

    python3 serit_zed_test.py
    python3 serit_zed_test.py --serial 10029681   # farkli seri no icin
"""
import argparse
import sys

import cv2

from serit_zed import SeritZedDenetleyici, VARSAYILAN_SERI_NO


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--serial", type=int, default=VARSAYILAN_SERI_NO)
    parser.add_argument("--kare-sayisi", type=int, default=10)
    parser.add_argument("--cikti", default="serit_zed_test.jpg")
    args = parser.parse_args()

    kamera = SeritZedDenetleyici(serial_number=args.serial)
    if not kamera.ac():
        print(f"[HATA] Kamera acilamadi (seri no {args.serial}).")
        sys.exit(1)

    son_frame = None
    basarili = 0
    for i in range(args.kare_sayisi):
        frame = kamera.kare_al()
        if frame is None:
            print(f"  kare {i+1}/{args.kare_sayisi}: grab basarisiz")
            continue
        basarili += 1
        son_frame = frame
        print(f"  kare {i+1}/{args.kare_sayisi}: OK, boyut {frame.shape[1]}x{frame.shape[0]}")

    kamera.kapat()

    if son_frame is None:
        print("[HATA] Hic kare alinamadi.")
        sys.exit(1)

    cv2.imwrite(args.cikti, son_frame)
    print(f"[OK] {basarili}/{args.kare_sayisi} kare basarili. Son kare kaydedildi: {args.cikti}")


if __name__ == "__main__":
    main()
