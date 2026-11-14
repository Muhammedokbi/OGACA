"""OGACA baslatma adimlari.

Buradaki sira ve komutlar OGACA_NOTLAR.txt dosyasindan alinmistir.
Komut degisirse SADECE bu dosyayi duzenle; arayuz otomatik guncellenir.
"""

import os
from pathlib import Path

# Sabit "~/OGACA" yerine bu dosyanin GERCEKTE bulundugu konumdan hesaplanir
# (operator_ui/adimlar.py -> ust klasor = proje koku). Boylece ayni repo'nun
# ~/OGACA ve ~/Videos/OGACA gibi birden fazla kopyasi olsa bile, arayuz
# HANGI kopyadan calistirilirsa o kopyanin navigation/ klasorunu kullanir.
OGACA_DIZIN = str(Path(__file__).resolve().parent.parent)
GPS_DIZIN = os.path.join(OGACA_DIZIN, "navigation")
TABELA_ZED_DIZIN = os.path.join(OGACA_DIZIN, "traffic_sign_detection")

# OGACA_NOTLAR.txt "ORTAM HAZIRLAMA" blogu - her terminalde ilk bu calisir
#
# .venv burada ACIKCA PATH'e ekleniyor: adimlar bash -c ile YENI bir alt
# surec olarak baslatiliyor (bkz. surec.py), bu yuzden arayuz.py'nin
# kendisi .venv icinden calistirilmis olsa bile alt surec BUNU MIRAS
# ALMAYABILIR (ornegin arayuz farkli bir terminal/oturumdan baslatildiysa).
# Bu satir olmazsa "python3" sisteme dusup ultralytics/pyzed/opencv gibi
# sadece .venv'e kurulu paketleri bulamaz.
# NOT: normal "source .venv/bin/activate" KULLANILMIYOR - bu venv'de
# (kopyalama/senkronizasyon sirasinda) activate betigi eksik; PATH'i
# elle basa eklemek aktivasyonla ayni isi gorur ve activate dosyasina
# ihtiyac duymaz.
ORTAM = f"""export PATH="{OGACA_DIZIN}/.venv/bin:$PATH"
export VIRTUAL_ENV="{OGACA_DIZIN}/.venv"
source /opt/ros/jazzy/setup.bash
source {OGACA_DIZIN}/install/setup.bash
export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"""

# Her adim:
#   anahtar : surec takibi icin benzersiz etiket
#   ad      : arayuzde gorunen isim
#   komut   : terminalde calisacak komut
#   dizin   : calisma dizini (None ise ~/OGACA)
#   topic   : adim hazir mi diye bakilacak ROS topic'i (None ise beklenmez)
#   sure    : topic beklemede zaman asimi (saniye)
#   elle    : True ise otomatik sirada kullanicidan onay istenir
#   hazir_metin : ciktida bu yazi gorulunce adim hazir sayilir (None olabilir)
#   not     : arayuzde gosterilen uyari
ADIMLAR = [
    {
        "anahtar": "rslidar",
        "ad": "1. LiDAR sensörü",
        "komut": "./rust/target/release/ogaca_lidar_launcher",
        "dizin": None,
        "topic": "/rslidar_points",
        "sure": 30,
        "elle": False,
        "not": "",
    },
    {
        "anahtar": "nav2",
        "ad": "2. Navigasyon ve engel haritası (Nav2)",
        "komut": "ros2 launch nav2_dry_run nav2_dry_run.launch.py",
        "dizin": None,
        "topic": None,
        "sure": 30,
        "elle": False,
        "hazir_metin": "Managed nodes are active",
        "hazir_hata_metin": [
            "GPS fix invalid; ignoring fix.",
            "Failed to bring up all requested nodes.",
            "Failed to activate local_costmap",
        ],
        "hazir_hata_aciklama": (
            "MAVROS'u baslatin; GPS fix status -1 ise gecerli fix gelmeden "
            "Nav2 etkinlesemez."
        ),
        "not": "",
    },
    {
        "anahtar": "rviz",
        "ad": "3. Harita ekranı (RViz)",
        "komut": ("ros2 run rviz2 rviz2 --ros-args "
                  "-r /tf:=/nav2_gps/tf "
                  "-r /tf_static:=/nav2_gps/tf_static"),
        "dizin": None,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "RViz açılınca sabit çerçeve olarak lidar_link seçili olmalı.",
    },
]

# Sirali baslatmaya dahil DEGIL; arayuz acilir acilmaz (mavros) ya da
# elle (engel_zed, gps) calistirilan ekler
EK_ADIMLAR = [
    {
        "anahtar": "mavros",
        "ad": "Uçuş kontrolcüsü ve GPS",
        "aciklama": "Uçuş kontrolcüsünden GPS ve IMU verisini ROS 2'ye aktarır.",
        "komut": ("ros2 launch mavros apm.launch "
                  "fcu_url:=/dev/serial/by-id/usb-Hex_ProfiCNC_CubeBlack_22004D001551393435393230-if00"),
        "dizin": None,
        "topic": "/mavros/imu/data",
        "sure": 30,
        "elle": False,
        "not": "",
    },
    {
        "anahtar": "gps",
        "ad": "GPS rota takibi",
        "aciklama": "gps_log.csv hedef rotasını izler ve araca sürüş komutu verir.",
        "komut": "python3 main.py",
        "dizin": GPS_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "uyari": ("Bu işlem GPS rotasını takip ederek aracı hareket ettirebilir. "
                  "Devam etmeden önce doğru harita, hedef ve GPS konumunu "
                  "kontrol edin."),
        "not": "Aracı sürer. Yalnızca güvenli test alanında başlatın.",
    },
]

GORUNTU_ISLEME_ADIMLARI = [
    {
        "anahtar": "engel_zed",
        "ad": "Ön kamera · engel algılama",
        "aciklama": "ZED kamerasıyla öndeki engelleri ve trafik öğelerini izler.",
        "komut": "../install/nav2_dry_run_cpp/lib/nav2_dry_run_cpp/zed_obstacle_observer",
        "dizin": GPS_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "",
    },
    {
        "anahtar": "serit_zed",
        "ad": "Şerit kamerası ve algılama",
        "aciklama": "Şerit ZED görüntüsünü ve merkezleme verisini üretir.",
        "komut": "python3 serit_zed_gozlemci.py",
        "dizin": GPS_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "Kamera görüntüsü sağ panelde gösterilir.",
    },
    {
        "anahtar": "llm_ogaca",
        "ad": "LLM-Ogaca yorumcu",
        "aciklama": "gemma4:12b klasöründeki Gemma modeliyle araç, engel ve tabela durumunu izleyip yan panelde yorum yazar.",
        "komut": "python3 izleyici.py",
        "dizin": os.path.join(OGACA_DIZIN, "gemma4:12b"),
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "Araca komut göndermez. Yaklaşık 8 GB GPU belleği kullanır; kamera adımlarıyla aynı GPU'yu paylaşır.",
    },
    {
        "anahtar": "tabela_zed",
        "ad": "Trafik levhası algılama",
        "aciklama": "ZED görüntüsünden trafik levhalarını algılar.",
        "komut": "python3 zed_tabela.py",
        "dizin": TABELA_ZED_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "",
    },
]

TUM_ADIMLAR = ADIMLAR + EK_ADIMLAR + GORUNTU_ISLEME_ADIMLARI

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
        "anahtar": "zonguldak",
        "ad": "ZONGULDAK",
        "rota": _ilk_var_olan(os.path.join("rotalar", "--rota--zongudak.csv")),
        "arka": None,
    },
    {
        "anahtar": "balkon",
        "ad": "BALKON",
        # Rota dosyasi henuz yoksa arayuz acilir, haritada uyari yazar.
        # Rotayi bu dosyaya (lat,lon sutunlari, diger rotalarla ayni bicim) koy.
        "rota": _ilk_var_olan(os.path.join("rotalar", "--rota--balkon.csv")),
        "arka": None,
    },
    {
        "anahtar": "kayit",
        "ad": "KAYIT",
        # navigation/main.py'nin takip ettigi rota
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
