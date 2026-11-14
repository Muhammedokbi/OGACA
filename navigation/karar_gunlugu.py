"""
karar_gunlugu.py

main.py'nin ana karar döngüsünde, ESP32'ye giden nihai SN#### komutunun
üretildiği yerde çağrılır ve logs/gps_YYYYMMDD_HHMMSS.csv dosyasına bir
satır yazar. C++ GPS rota kaydedicisinin ürettiği gps_log.csv'ye dokunmaz, ayrı
bir dosyadır.

I/O ana döngüyü yavaşlatmasın diye satırlar bir Queue'ya atılır; diske
yazma/flush ayrı bir arka plan thread'inde yapılır.
"""
import csv
import os
import queue
import threading
import time

_KOLONLAR = [
    "timestamp_ms", "lat", "lon", "heading", "hiz",
    "hedef_idx", "xte", "yon_kaynak", "gps_pwm", "mod", "nihai_SN",
    "rota_duz", "serit_offset", "serit_guven", "serit_agirlik",
]

_kuyruk = queue.Queue()
_thread = None
_calisiyor = False
_dosya = None
_writer = None

# Karar loglari egitim verisi olarak gemma4:12b/egitim/gps_kararlari altinda toplanir.
# Baska bir yer icin OGACA_GPS_LOG_DIR ortam degiskeni kullanilir.
LOG_KLASORU = os.environ.get("OGACA_GPS_LOG_DIR", "logs")


def _dosya_adi():
    return os.path.join(LOG_KLASORU, time.strftime("gps_%Y%m%d_%H%M%S.csv"))


def _yazici_dongusu():
    while _calisiyor or not _kuyruk.empty():
        try:
            satir = _kuyruk.get(timeout=0.2)
        except queue.Empty:
            continue
        _writer.writerow(satir)
        _dosya.flush()
        _kuyruk.task_done()


def baslat():
    """logs/ dizinini oluşturur, dosyayı açar, arka plan yazıcı thread'ini başlatır.
    Birden fazla çağrılırsa yok sayılır (idempotent)."""
    global _thread, _calisiyor, _dosya, _writer
    if _calisiyor:
        return
    os.makedirs(LOG_KLASORU, exist_ok=True)
    _dosya = open(_dosya_adi(), "a", newline="")
    _writer = csv.writer(_dosya)
    _writer.writerow(_KOLONLAR)
    _dosya.flush()
    _calisiyor = True
    _thread = threading.Thread(target=_yazici_dongusu, daemon=True)
    _thread.start()


def yaz(timestamp_ms, lat, lon, heading, hiz, hedef_idx, xte, yon_kaynak,
        gps_pwm, mod, nihai_SN, rota_duz=None, serit_offset=None,
        serit_guven=None, serit_agirlik=None):
    """Bir karar satırını kuyruğa ekler (non-blocking, ana döngüyü beklemez).

    yon_kaynak: yönün nereden geldiği (LIO+ofset / GPS-COG / son-bilinen ...).
                Hata ayıklamada en kritik sütun: yön bozuksa önce buraya bakılır.
    mod       : ana kartın bildirdiği mod. "manuel" ise gönderdiğimiz komutlar
                HİÇ UYGULANMAMIŞ demektir.
    rota_duz/serit_*: serit-ZED karisim durumu (main.py'nin rota_duz_mu() +
                serit_durum.son_durum() sonucu). Bunlar olmadan "arac seritten
                cikarken vizyon devredeydi mi, ne kadar guveniyordu" sorusuna
                loglardan CEVAP VERILEMIYORDU - bu sutunlar tam da bunun icin.
    """
    if not _calisiyor:
        return
    _kuyruk.put([timestamp_ms, lat, lon, heading, hiz, hedef_idx, xte,
                 yon_kaynak, gps_pwm, mod, nihai_SN, rota_duz, serit_offset,
                 serit_guven, serit_agirlik])


def kapat():
    """Kuyrukta bekleyen satırları yazdırıp dosyayı kapatır. Temiz kapanışta
    (finally bloğu) çağrılmalıdır."""
    global _calisiyor, _dosya
    if not _calisiyor:
        return
    _calisiyor = False
    if _thread is not None:
        _thread.join(timeout=2.0)
    if _dosya is not None:
        _dosya.flush()
        _dosya.close()
        _dosya = None
