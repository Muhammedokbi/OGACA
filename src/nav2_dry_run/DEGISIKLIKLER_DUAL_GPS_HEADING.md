# Dual GPS absolute heading

GPS rota koordinatlarına 180°/mirror uygulanmaz. Harita/odom ENU kalır.

Araç yaw kaynağı artık iki antenin WGS84 koordinatlarından hesaplanır:
- GPS1 = arka anten
- GPS2 = ön anten (`gps2_is_front: true`)
- yön vektörü = GPS1 -> GPS2
- ROS yaw = atan2(North, East)

Compass yalnızca dual GPS verisi 1 saniyeden eski olduğunda fallback olarak kullanılır.

Tanı topicleri:
- `/nav2_gps/dual_heading_deg` : 0=N, 90=E compass heading
- `/nav2_gps/dual_baseline_m` : iki anten arası ölçülen mesafe
- `/nav2_gps/dual_vs_compass_deg` : dual GPS yaw - compass yaw farkı
- `/nav2_gps/heading_source` : `dual_gps` veya `compass_fallback`

Mevcut base_link/LiDAR geometrisi korunur:
- raw GPS ref -> nav2_base_link = -0.81 m
- nav2_base_link -> lidar_link = +0.81 m
