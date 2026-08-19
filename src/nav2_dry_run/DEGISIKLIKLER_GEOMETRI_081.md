# Geometri düzeltmesi

Bu sürümde 81 cm ölçüsü yalnızca fiziksel `nav2_base_link -> lidar_link` mesafesi olarak kullanılır.

- `nav2_base_link -> lidar_link x = +0.81 m`
- `auto_avoidance fallback_scan_to_base_x = +0.81 m`
- `guvenlik scan_to_base_x = +0.81 m`
- GPS -> base lever arm varsayımı kaldırıldı: `fix_to_base_x_m = 0.0`
- GPS rota dönüşümlerindeki `gps_to_base_x_m` varsayımı kaldırıldı: `0.0`

GPS anteninin araç merkezine göre gerçek ofseti ayrıca ölçülürse daha sonra bağımsız olarak girilmelidir.
