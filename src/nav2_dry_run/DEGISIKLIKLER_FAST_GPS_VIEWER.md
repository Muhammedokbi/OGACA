# Hızlı planlama + GPS rota görüntüleyici

## Planlama hızı
- Smac Hybrid `max_planning_time`: 0.8 s. Geçersiz bir aday artık varsayılan ~5 s boyunca planner'ı tutmaz.
- `fast_first_feasible: true`: en yakın geçerli aday bulunduğu anda seçim yapılır; daha uzak adaylar boşuna hesaplanmaz.
- Aday sayısı 4 -> 3.
- Global rolling costmap 60x60 m -> 36x36 m.
- Heading lattice 72 -> 48 açı hücresi.
- Stable GPS rota bekleme süresi 2.0 s -> 0.40 s.

## Engel algılama / mesafe
- Auto avoidance çarpışma ufku 2.0 m -> 3.0 m. Böylece rota üretimi acil güvenlik katmanından önce başlar.
- Bağımsız `guvenlik_kapisi` 2.0 m'de bırakıldı; bu acil hard-stop katmanıdır.
- Planlayıcı footprint padding 0.12 m ve avoidance collision padding 0.12 m. Hedef, araç dış gövdesi ile engel arasında yaklaşık 10-15 cm zorunlu tampon bırakmaktır.

## GPS rota görüntüleyici
Ayrı çalışır, Nav2 launch tarafından otomatik başlatılmaz:

```bash
ros2 run nav2_dry_run gps_route_viewer
```

Tarayıcı:

```text
http://127.0.0.1:8765
```

Gösterir:
- `/nav2_dry_run/stable_gps_path`
- `/nav2_avoidance/escape_gps_path`
- `/mavros/global_position/raw/fix`
- WGS84 latitude/longitude tablo görünümü
- Offline metre-grid rota çizimi
