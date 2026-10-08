"""ZED kamerayi normal acip canli goruntu + engel durumunu gosterir.
Sadece gorsel dogrulama icin - main.py akisina dahil degil.

Kullanim: python3 zed_test_goster.py   (q ile cikis)
"""
import cv2
import numpy as np
import pyzed.sl as sl

from engel_zed import (
    EngelZedDenetleyici,
    ENGEL_MESAFE_ESIGI_M,
    MIN_ENGEL_NOKTA,
    ROI_Y_BASLA_ORANI,
    ROI_Y_BITIS_ORANI,
    ROI_X_BASLA_ORANI,
    ROI_X_BITIS_ORANI,
    ORNEK_ADIMI_PX,
    YAMA_YARICAP_PX,
)

denetleyici = EngelZedDenetleyici()
if not denetleyici.ac():
    print("Kamera acilamadi, cikiliyor.")
    raise SystemExit(1)

image = sl.Mat()
runtime = sl.RuntimeParameters()

print("Kamera acildi. Cikmak icin q.")

try:
    while True:
        if denetleyici.zed.grab(runtime) != sl.ERROR_CODE.SUCCESS:
            continue

        denetleyici.zed.retrieve_image(image, sl.VIEW.LEFT)
        frame = cv2.cvtColor(image.get_data(), cv2.COLOR_BGRA2BGR)
        h, w = frame.shape[:2]

        engel_var = denetleyici.engel_var_mi()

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
        cv2.putText(frame, metin, (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, renk, 3)
        cv2.putText(frame, f"esik: {ENGEL_MESAFE_ESIGI_M}m  min nokta: {MIN_ENGEL_NOKTA}",
                    (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1)

        cv2.imshow("ZED - Engel Testi", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
finally:
    denetleyici.kapat()
    cv2.destroyAllWindows()
