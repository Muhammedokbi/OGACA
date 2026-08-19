# GPS 180° + sol/sağ rota topicleri

- WGS84 rota dönüşümüne `gps_route_rotation_deg: 180.0` eklendi.
  Hem stable hem kaçış rotasının gerçek latitude/longitude noktaları canlı GPS
  ankrajı etrafında 180° döndürülür.
- Ana kaçış GPS topici korunur:
  `/nav2_avoidance/escape_gps_path`
- Seçilen kaçış rotası ayrıca tarafına göre yayınlanır:
  - `/nav2_avoidance/escape_path_left`  (`nav_msgs/Path`)
  - `/nav2_avoidance/escape_path_right` (`nav_msgs/Path`)
  - `/nav2_avoidance/escape_gps_path_left`  (`StableGpsPath`)
  - `/nav2_avoidance/escape_gps_path_right` (`StableGpsPath`)
- Rota tarafı, başlangıç yönüne göre rotanın ortalama yanal sapmasıyla
  sınıflandırılır. S şeklindeki kaçışlarda da engelin hangi tarafından
  geçildiğini temsil eder.
