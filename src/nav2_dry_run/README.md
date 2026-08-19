# nav2_dry_run — RTK/GPS odometry + raw LiDAR (LIO-SAM yok)

Bu sürüm Nav2'yi LIO-SAM olmadan çalıştırır.

## Veri akışı

- Varsayılan odometry: `/mavros/global_position/raw/fix` + `/mavros/global_position/compass_hdg` + `/mavros/global_position/raw/gps_vel` -> `gps_fix_odom_bridge` -> `/nav2_dry_run/odometry`
- TF: private Nav2 ağacında `map -> odom -> nav2_base_link -> lidar_link`
- LiDAR: `/rslidar_points` -> `pointcloud_to_laserscan` -> `/scan`
- Global ve local costmap: doğrudan `/scan` obstacle layer
- GPS rota çıktısı: `/mavros/global_position/raw/fix`
- Varsayılan modda `/mavros/imu/*` ve `/mavros/local_position/*` topiclerine paket abone olmaz.
- LIO-SAM ve OctoMap gerekmez.

> Bu yapı bir **rolling/live LiDAR costmap** üretir. Kalıcı, birikimli SLAM haritası
> üretmez. Kalıcı harita istenirse ayrıca bir mapping katmanı gerekir.

## Gerekli girişler

```bash
ros2 topic hz /mavros/global_position/raw/fix
ros2 topic echo /mavros/global_position/raw/fix --once
ros2 topic hz /mavros/global_position/compass_hdg
ros2 topic echo /mavros/global_position/compass_hdg --once
ros2 topic hz /mavros/global_position/raw/gps_vel
ros2 topic hz /rslidar_points
```

Varsayılan RoboSense ham frame'i `rslidar` kabul edilir ve launch bunu
`lidar_link` ile identity TF üzerinden bağlar. Sizde ham bulutun `header.frame_id`
değeri farklıysa launch argümanını verin:

```bash
ros2 launch nav2_dry_run nav2_dry_run.launch.py raw_lidar_frame:=SIZDEKI_FRAME
```

## Derleme

Workspace kökünde:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nav2_dry_run_msgs nav2_dry_run --symlink-install
source install/setup.bash
```

## Çalıştırma

Önce MAVROS ve rslidar_sdk çalışıyor olmalı. Sonra sadece:

```bash
ros2 launch nav2_dry_run nav2_dry_run.launch.py
```

Launch kendi içinde şunu yapar:

```text
/rslidar_points -> pointcloud_to_laserscan -> /scan
raw GPS fix + heading + gps_vel -> /nav2_dry_run/odometry
```

Dolayısıyla eski şu iki komut artık gerekli değildir:

```text
pointcloud_to_laserscan ... cloud_in:=/lio_sam/deskew/cloud_deskewed
ocotomap_server ... cloud_in:=/lio_sam/deskew/cloud_deskewed
```

## Local-position odometry yedek modu

Eğer doğrudan GPS odometry yerine Pixhawk'ın `/mavros/local_position/odom`
çıktısını denemek isterseniz:

```bash
ros2 launch nav2_dry_run nav2_dry_run.launch.py direct_gps_odom:=false
```

Bu yedek mod paket içinde IMU topicine abone olmaz; ancak Pixhawk'ın local
estimatorü kendi içinde IMU füzyonu kullanabilir.

## Heading ters / ofsetliyse

Örneğin odometry yönü fiziksel araca göre 90 derece hatalıysa:

```bash
ros2 launch nav2_dry_run nav2_dry_run.launch.py yaw_offset_deg:=90.0
```

Gerekirse `-90`, `180` vb. kullanılabilir. Bu sadece yönelim düzeltmesidir;
RTK ENU X/Y eksenleri döndürülmez.

## Harici `/scan` kullanmak isterseniz

Launch içindeki raw cloud dönüştürücüyü kapatın:

```bash
ros2 launch nav2_dry_run nav2_dry_run.launch.py make_scan_from_raw_lidar:=false
```

ve `/scan` topicini başka node ile yayınlayın.

## Kontrol

```bash
ros2 topic hz /nav2_dry_run/odometry
ros2 topic echo /nav2_dry_run/odometry --once
ros2 topic hz /scan
ros2 topic echo /scan --once
ros2 topic list | grep lio_sam
```

Son komutun boş dönmesi beklenir.

## Ayrı GPS rota görüntüleyici

```bash
ros2 run nav2_dry_run gps_route_viewer
```

Tarayıcıdan `http://127.0.0.1:8765` açılır. Uygulama stable GPS rotasını,
kaçış GPS rotasını ve anlık RTK/GPS konumunu gösterir; internet harita servisine
bağımlı değildir.
