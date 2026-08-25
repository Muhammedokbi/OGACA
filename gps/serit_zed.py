import pyzed.sl as sl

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
            self.zed = sl.Camera()
            init = sl.InitParameters()
            # Serit tespiti (YOLOPv2) BDD100K'ya yakin cozunurlukte daha
            # iyi calisir - engel_zed.py'nin kullandigi VGA burada yetersiz
            # kalirdi (uzak seritler secilemez).
            init.camera_resolution = sl.RESOLUTION.HD720
            init.camera_fps = 30
            # Derinlik hic hesaplanmiyor - sadece goruntu lazim, acilis
            # NEURAL/ULTRA derinlik motoru beklemeden aninda tamamlanir.
            init.depth_mode = sl.DEPTH_MODE.NONE
            if self.serial_number:
                init.input.set_from_serial_number(self.serial_number)

            durum = self.zed.open(init)
            if durum != sl.ERROR_CODE.SUCCESS:
                print(f"[SERIT-ZED] kamera acilamadi: {durum}")
                self.zed = None
                return False

            # ONEMLI: set_from_serial_number istenen seri bulunamazsa HATA
            # VERMEK YERINE baska bir kamerayi sessizce acabiliyor (test
            # edildi - olmayan bir seri no verilince TAKILI TEK kamera
            # yine acildi). Iki ZED birden takiliyken YANLIS kamerayi
            # kullanmamak icin gercekten acilanin seri nosu dogrulanir.
            if self.serial_number:
                acilan_no = self.zed.get_camera_information().serial_number
                if acilan_no != self.serial_number:
                    print(f"[SERIT-ZED] YANLIS kamera acildi (istenen "
                          f"{self.serial_number}, acilan {acilan_no}) -> kapatiliyor.")
                    self.zed.close()
                    self.zed = None
                    return False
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
            runtime = sl.RuntimeParameters()
            if self.zed.grab(runtime) != sl.ERROR_CODE.SUCCESS:
                return None

            image = sl.Mat()
            self.zed.retrieve_image(image, sl.VIEW.LEFT)
            return image.get_data()[:, :, :3].copy()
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
