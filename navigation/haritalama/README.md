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
içindir (`navigation/main.py` yönü konumdan hesaplar).
