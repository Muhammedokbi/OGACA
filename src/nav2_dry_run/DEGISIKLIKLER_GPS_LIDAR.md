# LIO-SAM -> RTK/GPS + ham LiDAR değişikliği

- `lio_odom_bridge` kaldırıldı.
- Yeni `mavros_odom_bridge` eklendi.
- Varsayılan odometry girişi: `/mavros/local_position/odom`.
- Çıkış aynı bırakıldı: `/nav2_dry_run/odometry`.
- Nav2 private TF: `map -> odom -> nav2_base_link -> lidar_link`.
- `/mavros/imu/*` topiclerine doğrudan abonelik yok.
- `/lio_sam/deskew/cloud_deskewed` kaldırıldı.
- Varsayılan ham LiDAR: `/rslidar_points`.
- `pointcloud_to_laserscan` launch içine alındı; `/scan` otomatik üretiliyor.
- Global costmap'ten `static_layer` ve `/projected_map` bağımlılığı kaldırıldı.
- OctoMap gereksinimi kaldırıldı.
- Global/local costmap sadece canlı `/scan` obstacle + inflation layer ile çalışıyor.
- `yaw_offset_deg` launch argümanı eklendi.
- `raw_lidar_frame` launch argümanı eklendi; varsayılan `rslidar`.

## Önemli ayrım

Bu sürüm kalıcı SLAM haritası oluşturmaz. LiDAR verisinden canlı rolling costmap üretir.
Araç pozisyonu RTK/GPS destekli MAVROS local odometry ile taşınır.
- Varsayılan odometry artık doğrudan `raw/fix + compass_hdg + raw/gps_vel` ile üretilir.
- `/mavros/local_position/odom` `direct_gps_odom:=false` ile kullanılabilen yedek moddur.
