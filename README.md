# MERVE

ROS2 Jazzy tabanlı otonom araç projesi. `arayuz/` içindeki tek bir GUI, tüm
sistemi (LiDAR, SLAM, Nav2, ZED kamera, şerit/tabela algılama, sürüş
köprüsü) sırayla başlatıp yönetir.

## Nasıl çalışır (kısaca)

1. **RoboSense LiDAR + Nav2**: LiDAR verisi ile harita üstünde engelden
   kaçınma Nav2 costmap'i üzerinden yapılır.
2. **MAVROS zorunlu**: Uçuş kontrolcüsü (CubeBlack) ile GPS/IMU/konum
   verisi MAVROS köprüsü üzerinden ROS2'ye taşınır — MAVROS olmadan araç
   konumunu bilemez.
3. **RTK fix şart**: Sağlıklı rota takibi için GPS'in düz (RTK Fixed)
   modda olması gerekir; sade GPS modunda (bkz. ekran görüntüsü) konum
   hatası rotadan sapmaya yol açar.
4. **ZED kamera**: Şerit/tabela algılama (CLRNet/YOLOP) ve engel tespiti
   için CUDA üzerinde derinlik hesaplar.
5. **Rota takibi**: Aracın izleyeceği rotalar `gps/pist içi/` altında CSV
   olarak tutulur, `arayuz/harita.py` bunları canlı gösterir.

## Rota çizme aracı

Rotalar tarayıcı tabanlı bir editörle çizilir/düzenlenir
(`gps/pist içi/track_editor.html`, yerelde `python3 sunucu.py` ile
çalıştırılır — kaydetme özelliği sadece yerelde çalışır).

Bu aracın **statik, salt-okunur bir önizlemesi** ayrı, public bir
GitHub Pages sitesinde yayında (asıl proje reposu private kaldığı için
Pages ayrı, küçük bir repoda barındırılıyor):

**https://muhammedokbi.github.io/merve-route-editor/**

Güncel rotaları yayına almak için `docs/route-editor/` içeriğini
[merve-route-editor](https://github.com/Muhammedokbi/merve-route-editor)
reposuna kopyalayıp push etmek yeterli.

## Ekran görüntüleri

> Aşağıdaki dosyaları `docs/img/` içine koyunca görüntüler burada görünür.

| Rota haritası | Araç ve Rota paneli |
|---|---|
| ![Rota haritası](docs/img/rota-haritasi.png) | ![Araç ve Rota](docs/img/arac-ve-rota.png) |

| RViz — engelden kaçınma | Rota editörü |
|---|---|
| ![RViz](docs/img/rviz-engelden-kacinma.png) | ![Rota editörü](docs/img/rota-editoru.png) |

## Çalıştırma

En kolayı: tüm adımları sırayla başlatan GUI'yi aç.

```bash
python3 arayuz/arayuz.py
# veya
arayuz/baslat.sh
```

Her adımı elle, ayrı terminallerde çalıştırmak isterseniz — **her terminalde
önce ortam hazırlanmalı**:

```bash
source /opt/ros/jazzy/setup.bash
source ~/MERVE/install/setup.bash

export ROS_DOMAIN_ID=0
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

Sonra sırayla:

```bash
# 1) MAVROS (uçuş kontrolcüsü köprüsü — GPS/IMU için zorunlu)
ros2 launch mavros apm.launch fcu_url:=/dev/serial/by-id/usb-Hex_ProfiCNC_CubeBlack_22004D001551393435393230-if00

# 2) RoboSense LiDAR sürücüsü
ros2 launch rslidar_sdk start.py

# 3) Nav2 (engelden kaçınma)
ros2 launch nav2_dry_run nav2_dry_run.launch.py

# 4) RViz (görselleştirme)
ros2 run rviz2 rviz2 --ros-args \
  -r /tf:=/nav2_gps/tf \
  -r /tf_static:=/nav2_gps/tf_static

# 5) GPS rota görüntüleyici
ros2 run nav2_dry_run gps_route_viewer
```

Tam liste ve sıra `MERVE.txt` dosyasında; komut değişirse SADECE
`arayuz/adimlar.py` düzenlenir, GUI otomatik günceli kullanır.

## Kurulum

Yeni bir bilgisayara taşımak için Docker kullanılıyor — ROS2 Jazzy, ZED
SDK, CUDA, GTSAM gibi hiçbir şeyi elle kurmaya gerek yok. Ayrıntılar için
`Dockerfile` ve `run_merve_docker.sh` dosyalarına bakın.
