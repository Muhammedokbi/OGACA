# OGACA

## Hızlı başlangıç

Sonra proje başlatılır:

```bash
cd ~/Desktop/OGACA
xhost +si:localuser:"$(id -u)"
docker build -t ogaca:current .
./run_ogaca_docker.sh
```

Yeni C++ arayüzünü denemek için `OGACA_UI=cpp ./run_ogaca_docker.sh` kullan. Varsayılan olarak mevcut arayüz açılır.

## Önemli not

`cd ~/OGACA` yazma. Bu klasörün gerçek yolu:

```bash
cd ~/Desktop/OGACA
```

Bu dosya kısa tutularak sadece çalışma akışı anlatılıyor.

# Donanım

## GPS
- MAVROS uyumlu uçuş kontrolcüsü + GPS/IMU
- Kod örneği: CubeBlack / Hex ProfiCNC CubeBlack
- Kullanılan sistem: MAVROS üzerinden ROS 2'ye bağlanır

## LiDAR
- RoboSense LiDAR
- Sürücü: `rslidar_sdk`
- Nokta bulutu verisi `/rslidar_points` üzerinden okunur

## Kamera
- ZED stereo kamera
- ZED SDK + CUDA tabanlı işleme kullanılır
- Engel, şerit ve trafik levhası algılama için kullanılır

## PC / İşletim Sistemi
- Ubuntu 24.04 tabanlı x86_64 sistem
- NVIDIA GPU gerekli
- Docker, X11 ve NVIDIA Container Toolkit gerekir
- ROS 2 Jazzy, CUDA 12.8 ve Python ortamı Docker içinde çalışır

# ROS 2 ve LiDAR kurulumu

Projede ROS 2 Jazzy ve RoboSense `rslidar_sdk` sürücüsü kullanılır. İkisi de Docker imajı oluşturulurken kurulur ve derlenir; bilgisayara ayrıca ROS 2 veya LiDAR sürücüsü kurmak gerekmez. İmajı oluşturup konteyneri çalıştırdıktan sonra arayüzden **LiDAR sensörü** servisini başlatın. Elle başlatmak için konteyner içinde `./rust/target/release/ogaca_lidar_launcher` komutunu kullanın.

# Yazılım dilleri

Hedef, Python'ı projeden çıkarmak: mevcut arayüz tasarımı ve işlevleri aynı kalacak şekilde arayüzü C++ ile yeniden yazmak; GPS ve matematik işlemlerini Rust/C/C++'a, ZED görüntü servislerini ve LiDAR başlatmayı Rust'a taşımak.

# Engel algoritması

LiDAR nokta bulutundan aracın önündeki olası çarpışma değerlendirilir. Engel algılandığında sistem sürüş komutunu sıfırlar ve aracı durdurur. Ardından Nav2, farklı hedef noktalar için kaçış rotaları hesaplar; uygun ve güvenli bulunan rotayı seçerek aracı engelin yanından geçirir. LiDAR ve konum verileriyle engelin geçildiği doğrulanınca kaçış modu kapanır, araç normal rota takibine döner. Sensör verisi kesilirse veya güvenli rota bulunamazsa araç durur ve engel durumunda kalır.
![alt text](docs/img/AnlikGorusVeHesap.jpeg) ![alt text](docs/img/RotaCizim.jpeg)
# GPS sistemi

GPS, aracın haritadaki konumunu belirleyip kayıtlı rotayı takip etmesi için kullanılır. MAVROS konum ve hız verilerini ROS 2'ye aktarır; sürüş yazılımı bu verileri rota noktalarıyla karşılaştırarak yön ve sürüş komutu üretir. GPS genel rota takibini sağlarken LiDAR yakındaki engelleri algılar. GPS verisi güncel değilse sistem güvenlik için aracı durdurur.
![ ](docs/img/rota-editoru.png) ![alt text](docs/img/rota-haritasi.png)
