"""YOLOPv2 için kamera kare kaynağı."""

import sys
import time
from pathlib import Path

import cv2
import numpy as np

from utils.utils import letterbox

# serit_zed.py OGACA/gps altinda, bu dosya OGACA/yolop/lane_detection altinda
# - iki ayri proje klasoru oldugu icin import edebilmek adina yol eklenir.
_GPS_DIR = Path(__file__).resolve().parents[2] / "navigation"
if str(_GPS_DIR) not in sys.path:
    sys.path.insert(0, str(_GPS_DIR))


class WebcamSource:
    def __init__(self, source: str = "0", image_size: int = 640, stride: int = 32) -> None:
        self.image_size = image_size
        self.stride = stride
        self.source = int(source) if source.isnumeric() else source
        self.capture = cv2.VideoCapture(self.source)
        if not self.capture.isOpened():
            raise RuntimeError(f"Kamera açılamadı: {self.source}")
        self.mode = "stream"
        self.frame = 0

    def __iter__(self):
        return self

    def __next__(self):
        if not self.capture.isOpened():
            raise StopIteration
        success, original = self.capture.read()
        if not success:
            self.capture.release()
            raise StopIteration
        self.frame += 1
        image = letterbox(original, self.image_size, stride=self.stride)[0]
        image = image[:, :, ::-1].transpose(2, 0, 1)
        return Path("webcam.jpg"), np.ascontiguousarray(image), original, self.capture


class ZedSource:
    """serit_zed.py'deki SeritZedDenetleyici'den surekli kare okuyup
    YOLOPv2 girdisine cevirir. WebcamSource ile ayni __iter__/__next__
    arayuzunu sunar, boylece demo.py'nin ana dongusu degismeden calisir."""

    ARDISIK_BASARISIZLIK_LIMITI = 30  # bu kadar ust uste grab basarisiz olursa akis bitti sayilir

    def __init__(self, serial_number=None, image_size: int = 640, stride: int = 32) -> None:
        from serit_zed import SeritZedDenetleyici, VARSAYILAN_SERI_NO

        self.image_size = image_size
        self.stride = stride
        self.kamera = SeritZedDenetleyici(serial_number=serial_number or VARSAYILAN_SERI_NO)
        if not self.kamera.ac():
            raise RuntimeError(
                f"ZED kamera acilamadi (seri no {serial_number or VARSAYILAN_SERI_NO})."
            )
        self.mode = "stream"
        self.frame = 0

    def __iter__(self):
        return self

    def __next__(self):
        ardisik_basarisiz = 0
        original = self.kamera.kare_al()
        # Tek bir grab basarisiz olunca akisi HEMEN bitirmek yanlis - ZED'de
        # ara sira tek kare kacabilir. Ust uste cok fazla basarisizlik olursa
        # (kamera gercekten kopmus) o zaman akisi durdur.
        while original is None:
            ardisik_basarisiz += 1
            if ardisik_basarisiz >= self.ARDISIK_BASARISIZLIK_LIMITI:
                self.kamera.kapat()
                raise StopIteration
            time.sleep(0.02)
            original = self.kamera.kare_al()

        self.frame += 1
        image = letterbox(original, self.image_size, stride=self.stride)[0]
        image = image[:, :, ::-1].transpose(2, 0, 1)
        return Path("zed.jpg"), np.ascontiguousarray(image), original, None

