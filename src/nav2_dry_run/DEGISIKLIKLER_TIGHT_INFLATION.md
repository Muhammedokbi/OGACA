# Tight inflation ayarı

Sadece global/local costmap inflation halo daraltıldı.

- footprint değişmedi: 2.50 m x 1.24 m
- footprint_padding değişmedi: 0.12 m
- inflation_radius: 0.90 -> 0.75 m
- cost_scaling_factor: 8.0 -> 20.0

Bu ayar gerçek araç çarpışma geometrisini küçültmez. Yalnızca engel çevresindeki ek
maliyet halesini daha dar ve daha hızlı azalan hale getirir.
