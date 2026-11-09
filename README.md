# OGACA

ROS 2 Jazzy tabanlı otonom araç projesi. `arayuz/` içindeki kontrol
merkezi sensörleri, navigasyonu, GPS sürüşünü ve kamera servislerini yönetir.
Arayüzü açmak robotu çalıştırmaz; her servis kullanıcı tarafından başlatılır.

## Nasıl çalışır (kısaca)

1. **RoboSense LiDAR + Nav2**: Yakındaki engeller LiDAR verisiyle algılanır;
   Nav2'nin yerel engel haritası manevraya yardımcı olur. RViz görüntüsü tek
   başına harita veya rota üretmez.
2. **MAVROS zorunlu**: Uçuş kontrolcüsü (CubeBlack) ile GPS/IMU/konum
   verisi MAVROS köprüsü üzerinden ROS2'ye taşınır — MAVROS olmadan araç
   konumunu bilemez.
3. **RTK ve konum**: RTK Fixed, uzun GPS rotalarının konum doğruluğunu artırır.
   Lidarın yakındaki engelleri algılaması için RTK gerekmez; GPS kayarken
   uzun rotalarda otonom sürüşe güvenilmemelidir.
4. **ZED kamera**: Şerit/tabela algılama (CLRNet/YOLOP) ve engel tespiti
   için CUDA üzerinde derinlik hesaplar.
5. **Rota takibi**: Aracın izleyeceği rotalar `gps/rotalar/` altında CSV
   olarak tutulur, `arayuz/harita.py` bunları canlı gösterir.

## Rota çizme aracı

Rotalar tarayıcı tabanlı bir editörle çizilir/düzenlenir
(`gps/rotalar/track_editor.html`, yerelde `python3 sunucu.py` ile
çalıştırılır — kaydetme özelliği sadece yerelde çalışır).

Bu aracın **statik, salt-okunur bir önizlemesi** ayrı, public bir
GitHub Pages sitesinde yayında (asıl proje reposu private kaldığı için
Pages ayrı, küçük ve OGACA ile ilişkilendirilmeyen bir repoda
barındırılıyor):

**https://muhammedokbi.github.io/route-editor/**

Güncel rotaları yayına almak için `docs/route-editor/` içeriğini
[route-editor](https://github.com/Muhammedokbi/route-editor)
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

Kontrol merkezini aç. Başlangıçta araç süreçleri çalışmaz; ekrandan
gereken servisleri başlatın. GPS sürüşü ayrıca onay ister.

```bash
arayuz/baslat.sh
```

Her adımı elle, ayrı terminallerde çalıştırmak isterseniz — **her terminalde
önce ortam hazırlanmalı**:

```bash
source /opt/ros/jazzy/setup.bash
source ~/OGACA/install/setup.bash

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

Arayüzdeki gerçek başlatma sırası ve komutlar `arayuz/adimlar.py` içinde
tanımlıdır.

## Kurulum (yeni bir PC'ye)

Docker kullanılıyor — ROS2 Jazzy, ZED SDK, CUDA, GTSAM gibi hiçbir şeyi
elle kurmaya gerek yok, hepsi image içinde hazır geliyor.

### 1) Tek seferlik host hazırlığı

Bunlar Docker'ın kendisi dışında, GPU/ekran erişimi için kaçınılmaz —
her yeni PC'de bir kere yapılır:

```bash
# Docker
curl -fsSL https://get.docker.com | sh
sudo usermod -aG docker "$USER"   # sonra oturumu kapat/aç

# NVIDIA sürücüsü kurulu değilse
sudo ubuntu-drivers autoinstall

# NVIDIA Container Toolkit (docker run --gpus all icin sart)
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

### 2) Projeyi al

```bash
git clone https://github.com/Muhammedokbi/OGACA.git ~/OGACA
cd ~/OGACA
```

### 3) Image'i build et

```bash
docker build -t ogaca:current .
```

İlk build uzun sürer (ROS2 Jazzy + GTSAM derlemesi + CUDA/torch indirmesi
— yaklaşık 30-60 dk, internet hızına bağlı). `yolop/clrnet` CUDA
extension'ı build'in en riskli adımı; o katman başarısız olsa bile ondan
önceki her şey cache'te kalır, sadece o katmandan itibaren tekrar dener.

### 4) Qwen model ağırlığını yerleştir

`model.safetensors` (2.9GB) boyut limiti yüzünden repoda değil, ayrıca
indirilip aşağıdaki klasöre konmalı (konteyner çalışırken oradan mount
edilir):

```bash
mkdir -p ~/ogaca-models/qwen
# model.safetensors + config/tokenizer dosyalarını buraya kopyalayın
```

### 5) YOLOPv2 şerit modeli

Şerit ZED servisi `yolop/data/weights/yolopv2.pt` dosyasını kullanır. Model
büyük dosya olduğu ve depoda tutulmadığı için host üzerinde indirip Docker'a
bağlanan klasöre koyun:

```bash
mkdir -p ~/ogaca-models/yolop
curl -fL \
  https://github.com/CAIC-AD/YOLOPv2/releases/download/V0.0.1/yolopv2.pt \
  -o ~/ogaca-models/yolop/yolopv2.pt
```

`OGACA_YOLOP_WEIGHTS_DIR` değişkeniyle farklı bir klasör seçilebilir.

### 6) Çalıştır

```bash
xhost +si:localuser:"$(id -u)"   # GUI penceresinin ekranda görünmesi için
./run_ogaca_docker.sh
```

Bu script GPU'yu (`--gpus all`), ekranı (X11), ağı (`--net=host` — LiDAR/
MQTT/ROS2 keşfi için) ve donanımı (`/dev`, ZED kamera + MAVROS seri
cihazı) konteynere bağlar; Qwen model klasörünü ve log/GPS verilerini
kalıcı olması için host'taki `~/ogaca-models` ve `~/ogaca-data` altına;
YOLOPv2 ağırlıklarını da `~/ogaca-models/yolop` altına mount eder. Açılınca
önceki OGACA kontrol merkezi tasarımı ekrana gelir. Rust arayüzü, mevcut
görünüm ve işlevler taşınana kadar varsayılan başlatıcı değildir. Tabela algılama için `ultralytics`
ve `anthropic` Python paketleri Docker imajında kurulur; gereksinimler
değiştiği için imajı yeniden oluşturun:

```bSash
docker build -t ogaca:current .
```
