# GPS/RTK + LiDAR v2

Bu surum LIO-SAM ve OctoMap kullanmaz.

## Kritik duzeltmeler

- Nav2 TF agi artik `/nav2_gps/tf` ve `/nav2_gps/tf_static` kullanir. Eski dry-run/LIO TF yayincilariyla karisma riski azaltildi.
- GPS bridge odom ve TF'yi yalnizca GPS callback'inde degil 30 Hz surekli yayinlar.
- TF/odom timestamp'i guncel ROS saatidir; gecikmeli LiDAR scan'leri icin TF cache bosluklari azaltildi.
- GPS ENU origin ilk mesaja aninda kilitlenmez; 2 s / en az 6 sample beklenip son sample grubunun medyani kullanilir.
- GPS pozisyonu velocity prediction + absolute GPS correction ile yumusatilir.
- Heading circular low-pass ile yumusatilir.
- Costmap transform tolerance 0.8 s yapildi.
- Local costmap 12x12 m -> 20x20 m yapildi.
- Inflation radius 2.1 m -> 0.9 m yapildi.
- Global lidar marking/raytrace menzili 20/25 m yapildi.
- Auto avoidance Ctrl-C kapanisinda invalid ROS context'e publish etme hatasi giderildi.

## RViz

ros2 run rviz2 rviz2 --ros-args \
  -r /tf:=/nav2_gps/tf \
  -r /tf_static:=/nav2_gps/tf_static

Fixed Frame: map

## Once test

Ilk testte araci hareket ettirmeden su degerlerin stabil oldugunu kontrol et:

ros2 topic hz /nav2_dry_run/odometry
ros2 topic echo /nav2_dry_run/odometry --field pose.pose.position
ros2 topic info /nav2_gps/tf -v
ros2 topic hz /scan

`/nav2_gps/tf` icin dinamik TF publisher sayisi normalde GPS bridge tarafinda tek olmalidir.
