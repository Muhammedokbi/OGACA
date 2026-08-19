# Sadece LiDAR mesafe düzeltmesi

Bu paket `nav2_dry_run_rtk_compass_only.zip` sürümüne geri dönülerek üretildi.

Geri getirilenler / DEĞİŞTİRİLMEYENLER:
- normal `/scan`
- eski global/local costmap yapısı
- siyah inflation alanları
- eski footprint ve padding
- auto_avoidance yapısı
- planner/controller ayarları
- DUBIN / Rmin 2.15 m
- forward-only filtre
- RTK konum + `/mavros/global_position/compass_hdg`
- `/merve` kapalı
- `nav2_base_link -> lidar_link = +0.81 m, z=+0.65 m, yaw=0`

TEK işlevsel değişiklik:
- `pointcloud_to_laserscan.target_frame`:
      lidar_link -> nav2_base_link

Böylece ham LiDAR noktaları LaserScan oluşturulmadan önce gerçek
`base_link -> lidar_link = +0.81 m` extrinsic'i ile araç merkezine taşınır.
Costmap ve auto_avoidance artık `/scan` içindeki noktaları zaten araç merkezine
göre doğru koordinatlarda görür; LiDAR'ın yanlışlıkla merkezde kabul edilmesi
için ikinci bir TF aşamasına ihtiyaç kalmaz.

Yükseklik filtresi sadece aynı fiziksel dilimi korumak için koordinat sistemi
değişimine göre eşdeğer biçimde taşındı:
- eski lidar frame: z = -0.40 .. +0.30 m
- yeni base frame : z = +0.25 .. +0.95 m
(LiDAR yüksekliği +0.65 m)
