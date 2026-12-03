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
  ön kamera (`/ogaca/kamera_on`). Hareket: `/ogaca/cmd_vel` (kinematik bisiklet modeli).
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
