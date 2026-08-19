# Centered base_link (81 cm) düzeltmesi

Bu sürümde ham GPS/eski base referansı ile yeni Nav2 araç merkezi birbirinden ayrıldı.

- `fix_to_base_x_m = -0.81` m: raw GPS/eski referans -> yeni `nav2_base_link`.
- `nav2_base_link -> lidar_link x = +0.934` m.
- `guvenlik.yaml scan_to_base_x = 0.934` m.
- `auto_avoidance.yaml fallback_scan_to_base_x = 0.934` m.
- Stable ve escape WGS84 rota dönüşümleri de aynı -0.81 m lever-arm düzeltmesini kullanır.
- Odometry twist, yaw-rate sırasında lever-arm hız farkını da hesaba katar.

Beklenen runtime kontrolleri:

```bash
ros2 param get /gps_fix_odom_bridge fix_to_base_x_m
# -0.81

ros2 run tf2_ros tf2_echo nav2_base_link lidar_link \
  --ros-args -r /tf:=/nav2_gps/tf -r /tf_static:=/nav2_gps/tf_static
# Translation x: 0.934
```
