# Parkur haritası: GLIM (GPU) ve LIO-SAM

İki seçenek var, **aynı anda çalıştırmayın** (ikisi de `base_link`'i yayınlar):

| | GLIM | LIO-SAM |
|---|---|---|
| Çalıştığı yer | GPU (CUDA) | CPU |
| Başlatma | `./glim_baslat.sh` | `./harita_baslat.sh` |
| Ekran | Kendi 3B ekranı (RViz gerekmez) | `--rviz` ile RViz |
| Geçmişi düzeltme | Alt haritalar sürekli yeniden hizalanır; aynı yerden ikinci geçişte harita ve odometri geriye dönük düzelir | Döngü kapatma, daha sınırlı |
| Odometri konusu | `/glim_ros/odom` | `/lio_sam/mapping/odometry` |
| Ayar | `glim/config_*.json` | `lio_sam_params.yaml` |

Ekip arkadaşının RTK ile karşılaştırmasında GLIM'in RMSE değeri 20,7 cm çıktı (~170 m'lik L rota).

## GLIM

**Kurulum (Docker):** GLIM varsayılan imaja girmez (derlemesi uzun ve CUDA ister):

```bash
docker build --build-arg OGACA_GLIM=1 -t ogaca:current .
```

`glim/glim_kur.sh` GTSAM 4.3 + gtsam_points (CUDA) + iridescence'i `/opt/glim`
altına, glim + glim_ros2'yi `/opt/glim_ws` altına kurar. GTSAM 4.3, LIO-SAM'in
GTSAM 4.2.2'siyle aynı kütüphane adını (`libgtsam.so.4`) taşıdığı için ayrı önek
kullanılır; ikisi birbirini bozmaz. Ekran kartı farklıysa `--build-arg GLIM_CUDA_ARCH=89`
(RTX 40xx) gibi verin.

**Çalıştırma:** Araç ekranı *Servisler › Haritalama › GLIM haritalama* ya da:

```bash
./glim_baslat.sh              # GLIM'in kendi 3B ekranıyla
./glim_baslat.sh --ekransiz   # ekransız, yalnız ROS konuları + kayıt
./glim_baslat.sh --cpu        # GPU yoksa
```

Durdurunca harita `~/ogaca-haritalar/glim_<tarih>/` altına yazılır (ekran 30 sn
bekler, kayıt yarıda kesilmez). Açmak / PLY'ye aktarmak için:
`ros2 run glim_ros offline_viewer` → *File › Open Map*.

**Çerçeveler:** GLIM kendi ağacını `glim_map → glim_odom → base_link` olarak yayınlar,
Nav2'nin `map/odom/nav2_base_link` ağacına dokunmaz. `base_link → lidar_link`
yayını kapalıdır (`lidar_link`'in ebeveyni zaten Nav2 statik TF'inde).

**Araçta ölçülecekler** (`glim/config_sensors.json`): `T_lidar_imu`, yani Pixhawk ile
LiDAR arasındaki dönüşüm. Şimdilik birim kabul edildi (LIO-SAM ayarıyla aynı varsayım).

**Sonraki adım (yapılmadı):** RTK GPS'i haritaya bağlamak için `glim_ext` içindeki
GNSS modülü var, ancak geliştiricisi "deneme kodu" diyor; önce sahada GLIM tek başına
doğrulanmalı.

# LIO-SAM ile parkur haritası

Gebze gibi bir sahanın 3B nokta bulutu haritasını LiDAR + IMU (+ isteğe bağlı GPS)
ile çıkarmak için hazırlık.

## Kurulum

**Docker (önerilen):** Proje Dockerfile'ı LIO-SAM-ROS2'yi (GTSAM 4.2 ile) zaten
derler. `docker build -t ogaca:current .` sonrası ek kurulum gerekmez.

**Elle (Ubuntu 24.04 + ROS 2 Jazzy):**

```bash
sudo apt install ros-jazzy-perception-pcl ros-jazzy-pcl-msgs ros-jazzy-vision-opencv \
  ros-jazzy-xacro ros-jazzy-robot-localization libgtsam-dev libgtsam-unstable-dev
cd ~/Desktop/OGACA/src && git clone https://github.com/Muhammedokbi/LIO-SAM-ROS2.git
cd .. && colcon build --packages-select lio_sam
# LIO-SAM halka (ring) ve zaman alanı ister: RoboSense sürücüsünü XYZIRT ile derleyin
colcon build --packages-select rslidar_sdk --cmake-args -DPOINT_TYPE=XYZIRT
```

## Harita çıkarma

1. Araç ekranında **Servisler**: önce *Uçuş kontrolcüsü ve GPS*, sonra *LiDAR sensörü*.
   (Ya da ekran *Servisler › Haritalama › LIO-SAM haritalama* satırından.)
2. `navigation/haritalama/harita_baslat.sh` (izlemek için `--rviz`).
3. Aracı parkurda **yavaş** (≤ 1 m/s) ve mümkünse aynı yerden ikinci kez geçerek
   sürün; döngü kapatma haritadaki kaymayı düzeltir.
4. Ctrl+C ile durdurun. Harita `~/ogaca-haritalar/` altına `.pcd` olarak yazılır.

## Araçta ölçülmesi gerekenler

`lio_sam_params.yaml` içinde:

- `extrinsicTrans`, `extrinsicRot`, `extrinsicRPY`: IMU → LiDAR dönüşümü.
  Şu an ikisi aynı yönde kabul edildi. Yanlışsa harita dönerek bozulur.
- `lidarMinRange`: aracın kendi gövdesinden gelen noktaları elemek için.
- ArduPilot IMU ~125 Hz; LIO-SAM 200 Hz IMU ile en iyi çalışır. Harita kayarsa
  önce IMU gürültü değerlerini artırın.

Sürüş GPS rota takibiyle yapılır; LIO-SAM şimdilik yalnızca harita çıkarmak
içindir (`src/nav2_dry_run_cpp/src/gps_surus.cpp` yönü konumdan hesaplar).
