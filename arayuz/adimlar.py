"""OGACA baslatma adimlari.

Buradaki sira ve komutlar OGACA.txt dosyasindan alinmistir.
Komut degisirse SADECE bu dosyayi duzenle; arayuz otomatik guncellenir.
"""

import os
from pathlib import Path

# Sabit "~/OGACA" yerine bu dosyanin GERCEKTE bulundugu konumdan hesaplanir
# (arayuz/adimlar.py -> ust klasor = proje koku). Boylece ayni repo'nun
# ~/OGACA ve ~/Videos/OGACA gibi birden fazla kopyasi olsa bile, arayuz
# HANGI kopyadan calistirilirsa o kopyanin gps/ klasorunu kullanir.
OGACA_DIZIN = str(Path(__file__).resolve().parent.parent)
GPS_DIZIN = os.path.join(OGACA_DIZIN, "gps")
TABELA_ZED_DIZIN = os.path.join(OGACA_DIZIN, "tabela_algilama")

# OGACA.txt "ORTAM HAZIRLAMA" blogu - her terminalde ilk bu calisir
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
        "ad": "1. RSLidar SDK (lidar)",
        "komut": "ros2 launch rslidar_sdk start.py",
        "dizin": None,
        "topic": "/rslidar_points",
        "sure": 30,
        "elle": False,
        "not": "",
    },
    {
        "anahtar": "nav2",
        "ad": "2. Nav2 dry run (navigasyon)",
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
        "ad": "3. RViz2 (gorsellestirme)",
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

# Sirali baslatmaya dahil DEGIL; arayuz acilir acilmaz (mavros) ya da
# elle (engel_zed, gps) calistirilan ekler
EK_ADIMLAR = [
    {
        "anahtar": "mavros",
        "ad": "MAVROS (ucus kontrolcusu baglantisi)",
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
        "ad": "GPS otonom surus (gps/main.py)",
        "komut": "python3 main.py",
        "dizin": GPS_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "",
    },
    {
        "anahtar": "engel_zed",
        "ad": "Engel ZED gozlemcisi (gps/engel_zed_gozlemci.py)",
        "komut": "python3 engel_zed_gozlemci.py",
        "dizin": GPS_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "",
    },
    {
        # Eskiden "serit_zed" (serit_zed_gozlemci.py, gps/) idi - artik
        # kullanilmiyor, yerine tabela ZED gozlemcisi (tabela_algilama/
        # zed_tabela.py) geldi.
        "anahtar": "tabela_zed",
        "ad": "Tabela ZED gozlemcisi (tabela_algilama/zed_tabela.py)",
        "komut": "python3 zed_tabela.py",
        "dizin": TABELA_ZED_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "",
    },
    {
        # zed_tabela.py'nin yazdigi tabela_durum.txt'yi izler, yasak/mecburi-
        # yon tabelasi gorulunce gps_log.csv'yi alternatif rotayla degistirir
        # (gps/main.py da bu degisikligi ANINDA fark edip yeniden yukler).
        "anahtar": "tabela_rota",
        "ad": "Tabela->Rota degistirici (gps/tabela_rota_degistirici.py)",
        "komut": "python3 tabela_rota_degistirici.py",
        "dizin": GPS_DIZIN,
        "topic": None,
        "sure": 0,
        "elle": False,
        "not": "Eslemeler TAHMINI - pistte dogrula (bkz. dosyanin ust yorumu)",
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
