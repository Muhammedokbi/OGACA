# base_link doğrudan LiDAR'ın altında

Bu sürümde koordinat referansı bilinçli olarak değiştirildi:

    lidar_link
        |
        | z = +0.65 m
        |
    nav2_base_link   <-- LiDAR'ın tam altındaki zemin noktası

Yatay TF:
- base -> lidar X = 0.00 m
- base -> lidar Y = 0.00 m
- base -> lidar Z = +0.65 m
- yaw = 0

LiDAR'ın eski araç merkezine göre 0.81 m önde olduğu fiziksel bilgi kaybolmadı.
Bu bilgi artık TF yerine footprint'in konumuna yansıtılıyor.

Araç merkezinin yeni base_link'e göre konumu:
    X = -0.81 m

Aynı fiziksel 2.50 x 1.24 m araç dikdörtgeni yeni base'e göre:
- ön:  +0.44 m
- arka: -2.06 m
- sağ/sol: +/-0.62 m

Nav2 footprint:
    [[0.44, 0.62], [0.44, -0.62], [-2.06, -0.62], [-2.06, 0.62]]

Aynı geometri auto_avoidance ve guvenlik_kapisi'na da uygulandı.

DEĞİŞTİRİLMEYENLER:
- /scan
- costmap inflation ayarları
- footprint_padding = 0.12 m
- DUBIN / min turning radius = 2.15 m
- auto avoidance mantığı
- forward-only sistemi
- RTK position + compass_hdg
- planner/controller ayarları

Bu sürümde 0.81 m iki kez uygulanmaz:
- base->lidar XY = 0
- scan->base XY = 0
- 0.81 m yalnız aracın dikdörtgeninin base'e göre geride olmasını belirler.
