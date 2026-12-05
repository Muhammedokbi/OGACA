# OGACA simülasyon ortamı

Gazebo Harmonic (bu bilgisayarda, Docker image'ından bağımsız). Gerçek aracın
sürüş çekirdeğini (Rust, `libogaca_ui_core.so`) simüle edilmiş sensörlerle çalıştırır.

```bash
./simulasyon/baslat.sh                    # pencereli: düz yolda GPS + şerit ile sürüş
./simulasyon/baslat.sh --pencere-yok      # pencere açmadan
./simulasyon/baslat.sh --gps-sapma 1      # GPS'e 1 m hata ekle: şerit düzeltir
./simulasyon/baslat.sh --serit-kapali     # yalnız GPS (karşılaştırma)
```

## v1 durumu (ilk adım: düz yol, şerit + GPS)

- `worlds/duz_yol.sdf`: 140 m düz yol, tek şerit (3.5 m), beyaz kenar çizgileri,
  orijin Gebze parkurunun başlangıcı (GPS koordinatları gerçek).
- `models/ogaca_arac/`: araç. Sensörler: GPS (`/ogaca/gps`), IMU (`/ogaca/imu`),
  şerit ve engel kameraları (aşağıdaki tabloya bakın). Hareket: `/ogaca/cmd_vel` (kinematik bisiklet modeli).
- `kontrolcu/surus.cpp`: gz-transport düğümü. Rust çekirdeğinin `route_follow_step`,
  `calculate_steering`, `fuse_drive` fonksiyonlarını çağırır; sabitler `main.py` ile aynı.

Ölçülen (60 m, araç şeridin 0.6 m solunda başlıyor): ortalama sapma 0.23 m.
GPS'e 1 m hata eklenince: şeritle ortalama 0.27 m, şeritsiz 1.14 m.

## Bilinen sınırlar (v1)

- **Şerit sapması yer gerçeğinden** hesaplanıyor (kusursuz algılayıcı yerine). Kamera
  görüntüsünden şerit algılama sonraki adım; kamera sensörü modelde hazır.
- Araç gövdesi hız kontrollü; tekerlek/Ackermann fiziği yok (tekerlekler görsel).
- GPS gürültüsüz, yön yer gerçeğinden (gerçek araçta GPS pencere kestiricisi).
- Sürüşte ~±0.4 m yılan gibi salınım var; gerçek kontrolcünün davranışı
  (`main.py`/`ogaca_sim` ile aynı), sim bunu ortaya çıkardı. Ayar sonraki adım.
- Poz konusu yalnız araç hareket edince yayınlanır; kontrolcü bunu tetikler.

## Sırada

1. Kameradan şerit algılama (CLRNet/YOLOP çıktısını `serit_durum_kanali` yerine bağla).
2. Gebze parkuru (`navigation/gebze.csv`) dünyası, virajlar.
3. LiDAR + engel, Ackermann tekerlek fiziği, GPS/IMU gürültüsü.
4. Mevcut ROS yığınına köprü (ros_gz): Nav2/güvenlik kapısı aynı konu adlarıyla.


## Kameralar ve sensörler (araç modeline göre)

Konumlar araç merkezine göre (m): x ileri, y sol, z yukarı. Yerleri `operator_ui/web/model/arac.obj` içindeki
renkli bloklarla aynıdır. `models/ogaca_arac/model.sdf` içinde:

| Sensör | Konum | Bakış | Konu | Kullanan |
|---|---|---|---|---|
| Şerit kamerası (renk) | 0.92, 0.02, 1.33 (çatı ön çubuğu) | 40° aşağı | `/ogaca/kamera_serit` | `serit_zed_gozlemci.py` (YOLOPv2) |
| Engel kamerası (renk + derinlik) | 1.21, 0.02, 0.85 (ön, çatı kamerasının altında) | düz ileri | `/ogaca/kamera_engel` | `zed_obstacle_observer` |
| GPS / IMU | araç merkezi | – | `/ogaca/gps`, `/ogaca/imu` | kontrolcü |
| **LiDAR** | **eklenmedi**; yeri hazır: 1.21, 0.02, 1.05 (engel kamerasının üstü) | – | `/ogaca/lidar` | – |

- Engel kamerası modeldeki kırmızı bloğun (z=0.18) yerine 0.85 m'ye konuldu: o yükseklikte düz bakan kamera
  zemini 1.5 m'den yakın okuyup sürekli "ENGEL VAR" diyordu; 0.65 m'de de ada (refüj) yüzeyi aynı hatayı veriyordu.
- LiDAR için `model.sdf` içinde yorum satırı olarak hazır bir `gpu_lidar` bloğu var; yorumu kaldırınca eklenir.

## Parkurdaki ek öğeler

- **Yaya geçidi ve yaya:** park girişinin ~2.2 m öncesinde. Yaya sağ kaldırımda (X 23.334, Y -21.793, yaw 2.332) bekler;
  araç yaklaşınca geçitten düz ve tek yönde karşıya geçer, araca doğru gelmez. Araç (engel kamerası + derinlik ile)
  görüp durursa yaya geçmeye devam eder, geçince araç yola koyulur.
- **Tünel:** güneyde, iki ada arasındaki çapraz koridorda, 16 m.
- Park yeri adadan oyuk (yol seviyesinde), tüm adalar dolgulu.
- Dünya `rust ... --bin dunya_uret` ile `navigation/gebze.csv`'den üretilir; elle düzenlenmez.
