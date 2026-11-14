from zed_camera_native import NativeZedCamera
from traffic_sign_native import obstacle_detected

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
            self.zed = NativeZedCamera(self.serial_number, 0, 60, True)
            durum = self.zed.open()
            if durum != 0:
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
        return obstacle_detected(depth_np)

    def engel_var_mi(self):
        """Tek kare grab edip on tarafta engel olup olmadigini doner.
        Kamera acik degilse veya grab basarisiz olursa False doner."""
        if not self._acik or self.zed is None:
            return False

        try:
            depth_np, _ = self.zed.grab()
            if depth_np is None:
                return False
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
            depth_np, frame_bgr = self.zed.grab(with_image=True)
            if depth_np is None or frame_bgr is None:
                return False, None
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
