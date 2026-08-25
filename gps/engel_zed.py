import numpy as np
import pyzed.sl as sl

# EngelZed.cpp'deki serialengel ile ayni - ayni fiziksel kamerayi hedefler.
VARSAYILAN_SERI_NO = 14913510

ENGEL_MESAFE_ESIGI_M = 1.5   # bu mesafenin altindaki noktalar "engel" sayilir
MIN_ENGEL_NOKTA = 3          # gurultuyu elemek icin en az bu kadar yakin nokta gerekir

# Tek yatay cizgi yerine 2 boyutlu izgara: obje o tek satirin ustunde/
# altinda kalirsa (egilmis biri, alcak bir engel...) eskiden kacabiliyordu.
ROI_X_BASLA_ORANI = 0.15
ROI_X_BITIS_ORANI = 0.85
ROI_Y_BASLA_ORANI = 0.40      # govde/govde-ustu yukseklik
ROI_Y_BITIS_ORANI = 0.85      # neredeyse yere kadar (bacak/alcak engel)
ORNEK_ADIMI_PX = 40
YAMA_YARICAP_PX = 4


class EngelZedDenetleyici:
    """Talep uzerine (engel tabelasi gorulunce) ZED kamerayi acip on
    taraftaki engel varligini kontrol eder. Surekli acik tutulmaz - sadece
    kullanildigi sure acik kalir, sonra kapat() ile birakilir."""

    def __init__(self, serial_number=VARSAYILAN_SERI_NO):
        self.serial_number = serial_number
        self.zed = None
        self._acik = False

    def ac(self):
        if self._acik:
            return True

        try:
            self.zed = sl.Camera()
            init = sl.InitParameters()
            # HD720'de surekli (5-10 Hz) derinlik hesaplamak CPU/GPU'yu
            # gereksiz zorluyordu (kasma + dusuk FPS sikayeti) - sadece
            # 1m'lik yakinlik kontrolu icin VGA fazlasiyla yeterli.
            init.camera_resolution = sl.RESOLUTION.VGA
            # NEURAL modu ilk acilista AI motorunu (indirme + TensorRT
            # optimizasyonu) kurana kadar open() icinde DAKIKALARCA takilir
            # (internet yoksa hic bitmeyebilir de). ULTRA neural motor
            # gerektirmez, aninda acilir - surekli calisan bu guvenlik
            # dongusu icin dogru secim.
            init.depth_mode = sl.DEPTH_MODE.ULTRA
            init.camera_fps = 60
            init.coordinate_units = sl.UNIT.METER
            if self.serial_number:
                init.input.set_from_serial_number(self.serial_number)

            durum = self.zed.open(init)
            if durum != sl.ERROR_CODE.SUCCESS:
                print(f"[ENGEL-ZED] kamera acilamadi: {durum}")
                self.zed = None
                return False
        except Exception as e:
            # SDK cagrisinda beklenmedik bir hata ana surus dongusunu
            # (araci kontrol eden while True) ASLA kilitlememeli.
            print(f"[ENGEL-ZED] kamera acilirken hata: {e}")
            self.zed = None
            return False

        self._acik = True
        print("[ENGEL-ZED] kamera acildi.")
        return True

    @staticmethod
    def _depth_engel_mi(depth_np):
        h, w = depth_np.shape[:2]

        y_basla = int(h * ROI_Y_BASLA_ORANI)
        y_bitis = int(h * ROI_Y_BITIS_ORANI)
        x_basla = int(w * ROI_X_BASLA_ORANI)
        x_bitis = int(w * ROI_X_BITIS_ORANI)

        yakin_sayisi = 0
        for y in range(y_basla, y_bitis, ORNEK_ADIMI_PX):
            for x in range(x_basla, x_bitis, ORNEK_ADIMI_PX):
                yy1, yy2 = max(0, y - YAMA_YARICAP_PX), min(h, y + YAMA_YARICAP_PX)
                xx1, xx2 = max(0, x - YAMA_YARICAP_PX), min(w, x + YAMA_YARICAP_PX)
                yama = depth_np[yy1:yy2, xx1:xx2]
                gecerli = yama[np.isfinite(yama)]
                gecerli = gecerli[gecerli > 0]
                if gecerli.size == 0:
                    continue
                if float(np.median(gecerli)) < ENGEL_MESAFE_ESIGI_M:
                    yakin_sayisi += 1
                    if yakin_sayisi >= MIN_ENGEL_NOKTA:
                        return True   # esige ulasir ulasmaz cik - hizli tepki

        return False

    def engel_var_mi(self):
        """Tek kare grab edip on tarafta engel olup olmadigini doner.
        Kamera acik degilse veya grab basarisiz olursa False doner."""
        if not self._acik or self.zed is None:
            return False

        try:
            runtime = sl.RuntimeParameters()
            if self.zed.grab(runtime) != sl.ERROR_CODE.SUCCESS:
                return False

            depth = sl.Mat()
            self.zed.retrieve_measure(depth, sl.MEASURE.DEPTH)
            depth_np = depth.get_data()
        except Exception as e:
            print(f"[ENGEL-ZED] kare okuma hatasi: {e}")
            return False

        return self._depth_engel_mi(depth_np)

    def kare_isle(self):
        """Tek grab ile hem engel durumunu hem goruntuyu (BGR, numpy) doner:
        (engel_var, frame_bgr). Kamera acik degilse veya grab basarisiz
        olursa (False, None) doner. engel_var_mi()'den ayri tutulmasinin
        sebebi: goruntu de isteyen cagiran, ayni grab'i tekrar etmesin."""
        if not self._acik or self.zed is None:
            return False, None

        try:
            runtime = sl.RuntimeParameters()
            if self.zed.grab(runtime) != sl.ERROR_CODE.SUCCESS:
                return False, None

            depth = sl.Mat()
            self.zed.retrieve_measure(depth, sl.MEASURE.DEPTH)
            depth_np = depth.get_data()

            image = sl.Mat()
            self.zed.retrieve_image(image, sl.VIEW.LEFT)
            frame_bgr = image.get_data()[:, :, :3].copy()
        except Exception as e:
            print(f"[ENGEL-ZED] kare okuma hatasi: {e}")
            return False, None

        return self._depth_engel_mi(depth_np), frame_bgr

    def kapat(self):
        if self.zed is not None:
            try:
                self.zed.close()
            except Exception:
                pass
        self.zed = None
        self._acik = False
        print("[ENGEL-ZED] kamera kapatildi.")
