# GPS rota ayna düzeltmesi

Önceki 180 derece dönüş kaldırıldı.

Yeni dönüşüm:
- ileri/geri bileşen korunur
- yalnızca araç eksenine göre sol/sağ (lateral) bileşen ters çevrilir
- `gps_route_rotation_deg: 0.0`
- `gps_route_mirror_lateral: true`

Bu, rotanın coğrafi haritada doğru yönde ilerleyip sol-sağ olarak ayna görüntüsü
oluşması durumunu hedefler.

Sol/sağ ayrı topicler korunur:
- /nav2_avoidance/escape_path_left
- /nav2_avoidance/escape_path_right
- /nav2_avoidance/escape_gps_path_left
- /nav2_avoidance/escape_gps_path_right
