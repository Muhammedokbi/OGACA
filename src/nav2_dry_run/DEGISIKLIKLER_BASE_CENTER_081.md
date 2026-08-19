# base_link merkez düzeltmesi

Gerçek geometri:
- `nav2_base_link` = araç merkezi
- `lidar_link` araç merkezinden +0.81 m önde

Ham GPS/ENU referansı LiDAR tarafındaki referans noktasını temsil ettiği için
odometry'de araç merkezi 0.81 m geriye taşınır:

- `fix_to_base_x_m: -0.81`
- `nav2_base_link -> lidar_link: +0.81`
- `gps_to_base_x_m: -0.81`
- `fallback_scan_to_base_x: +0.81`
- `scan_to_base_x: +0.81`

Bu kombinasyonda LiDAR'ın dünya konumu değişmez; yalnız yeşil araç footprint'i
gerçek araç merkezine oturur.
