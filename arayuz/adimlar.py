"""MERVE baslatma adimlari.

Buradaki sira ve komutlar MERVE.txt dosyasindan alinmistir.
Komut degisirse SADECE bu dosyayi duzenle; arayuz otomatik guncellenir.
"""

import os

MERVE_DIZIN = os.path.expanduser("~/MERVE")
GPS_DIZIN = os.path.join(MERVE_DIZIN, "gps")

# MERVE.txt "ORTAM HAZIRLAMA" blogu - her terminalde ilk bu calisir
ORTAM = f"""source /opt/ros/jazzy/setup.bash
source {MERVE_DIZIN}/install/setup.bash
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"""

# MAVROS ve RSLidar artik arayuzden degil, elle ayri terminallerde acilyor:
#   ros2 launch mavros apm.launch fcu_url:=/dev/serial/by-id/usb-Hex_ProfiCNC_CubeBlack_22004D001551393435393230-if00:921600
#   ros2 launch rslidar_sdk start.py

# Her adim:
#   anahtar : surec takibi icin benzersiz etiket
#   ad      : arayuzde gorunen isim
#   komut   : terminalde calisacak komut
#   dizin   : calisma dizini (None ise ~/MERVE)
#   topic   : adim hazir mi diye bakilacak ROS topic'i (None ise beklenmez)
#   sure    : topic beklemede zaman asimi (saniye)
#   elle    : True ise otomatik sirada kullanicidan onay istenir
#   hazir_metin : ciktida bu yazi gorulunce adim hazir sayilir (None olabilir)
#   not     : arayuzde gosterilen uyari
# MAVROS ve RSLidar arayuzden BASLATILMIYOR - elle, ayri terminallerde
# acilmalari gerekiyor. Telemetri paneli (IMU Hz, GPS fix...) bunlara ROS
# topic'leri uzerinden bagimsiz baglanir (bkz. ros_kopru.py/telemetri.py),
# hangi terminalden acildiklarinin onemi yok - o yuzden bu adimlar kaldirilsa
# bile arayuz onlarin verisini gostermeye devam eder.
ADIMLAR = [
    {
        "anahtar": "nav2",
        "ad": "1. Nav2 dry run (navigasyon)",
        "komut": "ros2 launch nav2_dry_run nav2_dry_run.launch.py",
        "dizin": None,
        "topic": None,
        "sure": 90,
        "elle": True,
        "hazir_metin": "Managed nodes are active",
        "not": ("LIO-SAM kullanilmiyor; ham RSLidar bulutundan dogrudan /scan "
                "uretir. Once MAVROS + RSLidar elle acilmis olmali. 'Managed "
                "nodes are active' yazisi ciktida gorulene kadar beklenir."),
    },
    {
        "anahtar": "rviz",
        "ad": "2. RViz2 (gorsellestirme)",
        "komut": ("ros2 run rviz2 rviz2 --ros-args "
                  "-r /tf:=/nav2_gps/tf "
                  "-r /tf_static:=/nav2_gps/tf_static"),
        "dizin": None,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "Fixed Frame = lidar_link",
    },
]

# Sirali baslatmaya dahil DEGIL; arayuzden elle calistirilan ekler
EK_ADIMLAR = [
    {
        "anahtar": "gps",
        "ad": "GPS otonom surus (gps/main.py)",
        "komut": "python3 main.py",
        "dizin": GPS_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": ("Once MAVROS + RSLidar (elle acilmis) + LIO-SAM (artik sirali "
                "listede degil, elle acilmali) calisiyor olmali. Arac hedefe "
                "BAKACAK sekilde park edilmeli. Surus koprusu ARTIK "
                "KULLANILMIYOR - direksiyon/hiz komutlarini MQTT'ye "
                "dogrudan bu betik yolluyor (normal rota + engel gorununce "
                "auto_avoidance_supervisor'un kendiliginden hesapladigi "
                "kacis rotasi dahil - Nav2'ye ayrica hedef gondermeye "
                "GEREK YOK). "
                "Pencerede bir tusa basinca hareket baslar, ESC durdurur."),
    },
]

TUM_ADIMLAR = ADIMLAR + EK_ADIMLAR

# ---------------------------------------------------------------------------
# HARITALAR
# Sol paneldeki canli haritanin arka plani. Dugmeye basinca duran harita
# degisir; QGIS acilmaz. Dosya adi degisirse sadece burasi guncellenir.
# ---------------------------------------------------------------------------
def _ilk_var_olan(*adaylar):
    for ad in adaylar:
        yol = os.path.join(GPS_DIZIN, ad)
        if os.path.isfile(yol):
            return yol
    return os.path.join(GPS_DIZIN, adaylar[0])


HARITALAR = [
    {
        "anahtar": "gebze",
        "ad": "GEBZE",
        "rota": _ilk_var_olan("gebze.csv"),
        "arka": None,
    },
    {
        "anahtar": "kayit",
        "ad": "KAYIT",
        # gps/main.py'nin takip ettigi rota
        "rota": _ilk_var_olan("gps_log.csv"),
        "arka": _ilk_var_olan("gebze.csv"),
    },
]


def harita_bul(anahtar):
    for h in HARITALAR:
        if h["anahtar"] == anahtar:
            return h
    return HARITALAR[0]


def adim_bul(anahtar):
    for a in TUM_ADIMLAR:
        if a["anahtar"] == anahtar:
            return a
    raise KeyError(anahtar)
