"""MERVE baslatma adimlari.

Buradaki sira ve komutlar MERVE.txt dosyasindan alinmistir.
Komut degisirse SADECE bu dosyayi duzenle; arayuz otomatik guncellenir.
"""

import os

MERVE_DIZIN = os.path.expanduser("~/MERVE")
GPS_DIZIN = os.path.join(MERVE_DIZIN, "gps")


def _haraket_dizin():
    """Surus koprusunun (haraket/cpp) bulundugu dizin.

    KULLANIM.md ~/haraket yolunu anlatiyor; arayuz klasoru icine kopyalanmis
    bir surum varsa o da kabul edilir."""
    for aday in (os.path.expanduser("~/haraket"),
                 os.path.join(os.path.dirname(os.path.abspath(__file__)), "haraket")):
        if os.path.isfile(os.path.join(aday, "cpp", "derle_ve_calistir.sh")):
            return aday
    return os.path.expanduser("~/haraket")


HARAKET_DIZIN = _haraket_dizin()
KOPRU_BETIK = os.path.join(HARAKET_DIZIN, "cpp", "derle_ve_calistir.sh")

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
        "anahtar": "liosam",
        "ad": "1. LIO-SAM (haritalama / odometri)",
        "komut": ("ros2 launch lio_sam run.launch.py "
                  f"params_file:={MERVE_DIZIN}/src/LIO-SAM-ROS2/config/params_rs16.yaml"),
        "dizin": None,
        "topic": "/lio_sam/mapping/odometry",
        "sure": 60,
        "elle": True,
        "not": ("Yon (heading) kaynagi burasi; GPS icin sart. Once MAVROS + "
                "RSLidar elle acilmis olmali (/mavros/imu/data ve "
                "/rslidar_points akiyor olmali)."),
    },
    {
        "anahtar": "scan",
        "ad": "2. pointcloud_to_laserscan (2D tarama)",
        "komut": ("ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node "
                  "--ros-args "
                  "-p target_frame:=lidar_link "
                  "-p min_height:=-0.4 "
                  "-p max_height:=0.3 "
                  "-p range_min:=0.5 "
                  "-p range_max:=30.0 "
                  "-r cloud_in:=/lio_sam/deskew/cloud_deskewed "
                  "-r scan:=/scan"),
        "dizin": None,
        "topic": "/scan",
        "sure": 30,
        "elle": False,
        "not": "LIO-SAM'in deskew bulutundan /scan uretir.",
    },
    {
        "anahtar": "octomap",
        "ad": "3. octomap_server (3B engel haritasi)",
        "komut": ("ros2 run octomap_server octomap_server_node --ros-args "
                  "-p frame_id:=map "
                  "-p resolution:=0.1 "
                  "-p sensor_model.max_range:=30.0 "
                  "-r cloud_in:=/lio_sam/deskew/cloud_deskewed"),
        "dizin": None,
        # /octomap_full LATCHED yayinlaniyor ve octree bos oldugu surece hicbir
        # mesaj gelmiyor ("Nothing to publish, octree is empty"). Bu yuzden veri
        # degil, dugumun ayaga kalktigini bildiren cikti satiri bekleniyor.
        "topic": None,
        "hazir_metin": "Publishing latched",
        "sure": 30,
        "elle": False,
        "not": "/octomap_full ancak nokta bulutu isledikce dolar.",
    },
    {
        "anahtar": "nav2",
        "ad": "4. Nav2 dry run (navigasyon)",
        "komut": ("ros2 launch nav2_dry_run nav2_dry_run.launch.py "
                  f"params_file:={MERVE_DIZIN}/src/nav2_dry_run/config/nav2_params.yaml"),
        "dizin": None,
        "topic": None,
        "sure": 90,
        "elle": True,
        "hazir_metin": "Managed nodes are active",
        "not": ("'Managed nodes are active' yazisi ciktida gorulene kadar "
                "beklenir. Bagimsiz EK GUVENLIK katmani (guvenlik_kapisi, "
                "/guvenlik/dur) da bu adimla birlikte otomatik acilir."),
    },
    {
        "anahtar": "rviz",
        "ad": "5. RViz2 (gorsellestirme)",
        # MERVE.txt "nav2.rviz kullanilmali" diyor; -d ile dogrudan o yapilandirma
        # aciliyor, elle File > Open Config gerekmiyor.
        "komut": (f"ros2 run rviz2 rviz2 -d {MERVE_DIZIN}/nav2.rviz --ros-args "
                  "-r /tf:=/nav2_dry_run/tf "
                  "-r /tf_static:=/nav2_dry_run/tf_static"),
        "dizin": None,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": f"{MERVE_DIZIN}/nav2.rviz ile aciliyor  |  Fixed Frame = lidar_link",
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
        "not": ("Once MAVROS + RSLidar (elle acilmis) + 1. LIO-SAM calisiyor "
                "olmali. Arac hedefe BAKACAK sekilde park edilmeli. "
                "Baslatinca surus koprusu de otomatik acilir. "
                "Pencerede bir tusa basinca hareket baslar, ESC durdurur."),
    },
    {
        "anahtar": "kopru",
        "ad": "Surus koprusu (/merve -> MQTT)",
        "komut": f"bash '{KOPRU_BETIK}' --kapi-modu supervizor --guvenlik-kapali",
        "dizin": HARAKET_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "uyari": ("ARAC HAREKET EDECEK.\n\n"
                  "Kontrol listesi:\n"
                  "  - Ana kart OTONOM modda mi?\n"
                  "  - mosquitto calisiyor mu?\n"
                  "  - Ethernet ayakta mi (192.168.3.100)?\n"
                  "  - Nav2 (4. adim) aktif mi?\n\n"
                  "Baslatilsin mi?"),
        "not": ("Acilista direksiyonu ortalar, sonra duz ileri gider; engel "
                "algilaninca durur, Nav2 kacinma rotasini uygular. EK GUVENLIK: "
                "guvenlik_kapisi (Nav2 dry run ile birlikte acilir) onde 2 m "
                "icinde engel gorurse --kapi-modu ne olursa olsun KOSULSUZ "
                "durdurur; /guvenlik/dur hic gelmezse de guvenli tarafta durur. "
                "GPS otonom suruse basinca otomatik acilir. "
                "Durdur = SN0500 dur."),
    },
]

GUVENLIK_YAML = os.path.join(MERVE_DIZIN, "src", "nav2_dry_run", "config", "guvenlik.yaml")

# Sirali baslatmaya dahil DEGIL; EK GUVENLIK basligi altinda tek basina
# baslatilip durdurulabilen bagimsiz LiDAR hard-stop katmani. Nav2 dry run
# adimi (4) bunu zaten otomatik acar - burasi sadece Nav2'den ONCE/AYRI
# test etmek ya da elle yeniden baslatmak icin.
EK_GUVENLIK_ADIMLAR = [
    {
        "anahtar": "guvenlik",
        "ad": "LiDAR engel tanima (guvenlik_kapisi)",
        "komut": ("ros2 run nav2_dry_run guvenlik_kapisi --ros-args "
                  f"--params-file {GUVENLIK_YAML}"),
        "dizin": None,
        "topic": "/guvenlik/durum",
        "sure": 15,
        "elle": False,
        "not": ("Bagimsiz EK GUVENLIK: onde arac genisligi (1.22 m) x 2 m "
                "icinde engel gorurse /guvenlik/dur yayinlar; surus koprusu "
                "bunu --kapi-modu ne olursa olsun KOSULSUZ uygular. "
                "rslidar_sdk'nin HAM /rslidar_points ciktisini okur - LIO-SAM/"
                "pointcloud_to_laserscan/Nav2/TF gerekmez, sadece RSLidar "
                "(elle acilan) calisiyor olmasi yeterli. "
                "NOT: '4. Nav2 dry run' adimi bunu zaten otomatik baslatiyor "
                "- ikisini AYNI ANDA calistirma, /guvenlik/dur'a iki yayinci "
                "cikarsa durumlar karisir."),
    },
]

TUM_ADIMLAR = ADIMLAR + EK_ADIMLAR + EK_GUVENLIK_ADIMLAR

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
