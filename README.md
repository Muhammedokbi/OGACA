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

## Kurulum

Yeni bir bilgisayara taşımak için Docker kullanılıyor — ROS2 Jazzy, ZED
SDK, CUDA, GTSAM gibi hiçbir şeyi elle kurmaya gerek yok. Ayrıntılar için
`Dockerfile` ve `run_merve_docker.sh` dosyalarına bakın.
