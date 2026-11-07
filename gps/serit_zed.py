from zed_camera_native import NativeZedCamera

# engel_zed.py'deki VARSAYILAN_SERI_NO (14913510) ile AYNI FIZIKSEL KAMERA
# DEGIL - bu, sadece serit tespiti icin kullanilan AYRI bir ZED kameranin
# seri numarasi.
VARSAYILAN_SERI_NO = 10029681


class SeritZedDenetleyici:
    """Serit tespiti icin kullanilan ZED kamerayi acar ve BGR goruntu verir.
    engel_zed.py'deki EngelZedDenetleyici ile ayni acilis/kapatma deseninde,
    ama derinlik gerekmedigi icin (sadece goruntu, YOLOPv2/CLRNet girdisi)
    DEPTH_MODE.NONE ile daha hizli acilir."""

    def __init__(self, serial_number=VARSAYILAN_SERI_NO):
        self.serial_number = serial_number
        self.zed = None
        self._acik = False

    def ac(self):
        if self._acik:
            return True

        try:
            self.zed = NativeZedCamera(self.serial_number, 1, 30, False)
            durum = self.zed.open()
            if durum != 0:
                print(f"[SERIT-ZED] kamera acilamadi: {durum}")
                self.zed = None
                return False

            # Native adapter validates the serial number after opening.
        except Exception as e:
            # SDK cagrisinda beklenmedik bir hata cagiran surecin ana
            # dongusunu ASLA kilitlememeli.
            print(f"[SERIT-ZED] kamera acilirken hata: {e}")
            self.zed = None
            return False

        self._acik = True
        print(f"[SERIT-ZED] kamera acildi (seri no {self.serial_number}).")
        return True

    def kare_al(self):
        """Tek grab ile BGR goruntu (numpy) doner. Kamera acik degilse veya
        grab basarisiz olursa None doner."""
        if not self._acik or self.zed is None:
            return None

        try:
            _, image = self.zed.grab(with_image=True)
            return image
        except Exception as e:
            print(f"[SERIT-ZED] kare okuma hatasi: {e}")
            return None

    def kapat(self):
        if self.zed is not None:
            try:
                self.zed.close()
            except Exception:
                pass
        self.zed = None
        self._acik = False
        print("[SERIT-ZED] kamera kapatildi.")
