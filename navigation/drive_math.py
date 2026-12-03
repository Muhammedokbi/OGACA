"""Bindings for GPS route geometry implemented in the Rust core."""

import ctypes
import os
from pathlib import Path


def _load_rust_core():
    configured = os.environ.get("OGACA_RUST_CORE_LIBRARY")
    candidates = [Path(configured)] if configured else []
    candidates.extend(
        parent / "rust" / "target" / "release" / "libogaca_ui_core.so"
        for parent in Path(__file__).resolve().parents
    )
    for candidate in candidates:
        if candidate.is_file():
            return ctypes.CDLL(str(candidate))
    raise RuntimeError(
        "Rust core library not found; build ogaca_ui_core or set "
        "OGACA_RUST_CORE_LIBRARY"
    )


_RUST = _load_rust_core()
_DOUBLE_POINTER = ctypes.POINTER(ctypes.c_double)
_RUST.ogaca_haversine_m.argtypes = [ctypes.c_double] * 4
_RUST.ogaca_haversine_m.restype = ctypes.c_double
_RUST.ogaca_bearing_degrees.argtypes = [ctypes.c_double] * 4
_RUST.ogaca_bearing_degrees.restype = ctypes.c_double
_RUST.ogaca_quaternion_to_compass_degrees.argtypes = [
    ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
    _DOUBLE_POINTER,
]
_RUST.ogaca_quaternion_to_compass_degrees.restype = ctypes.c_int
_RUST.ogaca_enu_velocity_to_speed_course.argtypes = [
    ctypes.c_double, ctypes.c_double, ctypes.c_double,
    _DOUBLE_POINTER, _DOUBLE_POINTER, ctypes.POINTER(ctypes.c_bool),
]
_RUST.ogaca_enu_velocity_to_speed_course.restype = ctypes.c_int
_RUST.ogaca_classify_odometry_anomaly.argtypes = [
    ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
    ctypes.c_bool, ctypes.c_double, ctypes.c_double, ctypes.c_double,
    ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
    ctypes.POINTER(ctypes.c_uint32),
]
_RUST.ogaca_classify_odometry_anomaly.restype = ctypes.c_int
_RUST.ogaca_map_latlon_to_pixel.argtypes = [
    ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
    ctypes.c_double, ctypes.c_double, ctypes.c_int32, ctypes.c_int32,
    ctypes.c_int32, ctypes.POINTER(ctypes.c_int32),
]
_RUST.ogaca_map_latlon_to_pixel.restype = ctypes.c_int
_RUST.ogaca_heading_pixel_endpoint.argtypes = [
    ctypes.c_int32, ctypes.c_int32, ctypes.c_double, ctypes.c_double,
    ctypes.POINTER(ctypes.c_int32),
]
_RUST.ogaca_heading_pixel_endpoint.restype = ctypes.c_int
_RUST.ogaca_mix_lane_steering.argtypes = [
    ctypes.c_double, ctypes.c_bool, ctypes.c_double, ctypes.c_double,
    ctypes.c_double, _DOUBLE_POINTER, ctypes.POINTER(ctypes.c_int32),
]
_RUST.ogaca_mix_lane_steering.restype = ctypes.c_int
_RUST.ogaca_fuse_drive.argtypes = [
    ctypes.c_bool, ctypes.c_double, ctypes.c_bool,
    ctypes.c_double, ctypes.c_double, ctypes.c_double,
    ctypes.c_double, ctypes.c_double, ctypes.c_double,
    ctypes.c_double, ctypes.c_double, ctypes.c_double,
    ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_int32),
    _DOUBLE_POINTER, _DOUBLE_POINTER,
]
_RUST.ogaca_fuse_drive.restype = ctypes.c_int
_RUST.ogaca_route_follow_step.argtypes = [
    _DOUBLE_POINTER, ctypes.c_size_t, ctypes.c_double, ctypes.c_double,
    ctypes.c_size_t, ctypes.c_size_t, ctypes.c_double, ctypes.c_double,
    ctypes.c_double, ctypes.POINTER(ctypes.c_size_t), _DOUBLE_POINTER,
    ctypes.POINTER(ctypes.c_size_t), _DOUBLE_POINTER,
    ctypes.POINTER(ctypes.c_bool), _DOUBLE_POINTER,
]
_RUST.ogaca_route_follow_step.restype = ctypes.c_int
_RUST.ogaca_calculate_steering.argtypes = [ctypes.c_double] * 8
_RUST.ogaca_calculate_steering.restype = ctypes.c_int
_RUST.ogaca_find_closest_idx.argtypes = [
    _DOUBLE_POINTER, ctypes.c_size_t, ctypes.c_double, ctypes.c_double,
    ctypes.c_size_t, ctypes.c_size_t, _DOUBLE_POINTER,
]
_RUST.ogaca_find_closest_idx.restype = ctypes.c_int
_RUST.ogaca_find_lookahead_target.argtypes = [
    _DOUBLE_POINTER, ctypes.c_size_t, ctypes.c_size_t, ctypes.c_double,
    ctypes.POINTER(ctypes.c_size_t),
]
_RUST.ogaca_find_lookahead_target.restype = ctypes.c_int
_RUST.ogaca_route_is_straight.argtypes = [
    _DOUBLE_POINTER, ctypes.c_size_t, ctypes.c_size_t, ctypes.c_double,
    ctypes.c_double, ctypes.POINTER(ctypes.c_uint8),
]
_RUST.ogaca_route_is_straight.restype = ctypes.c_int
_RUST.ogaca_smooth_route.argtypes = [
    _DOUBLE_POINTER, ctypes.c_size_t, ctypes.c_size_t, _DOUBLE_POINTER,
    ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t),
]
_RUST.ogaca_smooth_route.restype = ctypes.c_int
_RUST.ogaca_blend_route_end.argtypes = [
    _DOUBLE_POINTER, ctypes.c_size_t, _DOUBLE_POINTER, ctypes.c_size_t,
    ctypes.c_size_t, ctypes.c_double, _DOUBLE_POINTER, ctypes.c_size_t,
    ctypes.POINTER(ctypes.c_size_t),
]
_RUST.ogaca_blend_route_end.restype = ctypes.c_int
_RUST.ogaca_mirror_route.argtypes = [
    _DOUBLE_POINTER, ctypes.c_size_t, ctypes.c_size_t, _DOUBLE_POINTER,
    ctypes.c_size_t, ctypes.POINTER(ctypes.c_size_t),
]
_RUST.ogaca_mirror_route.restype = ctypes.c_int
_RUST.ogaca_mission_stop_required.argtypes = [
    ctypes.c_bool, ctypes.c_char_p, ctypes.c_bool, ctypes.c_bool,
]
_RUST.ogaca_mission_stop_required.restype = ctypes.c_bool
_RUST.ogaca_mission_first_reached_point.argtypes = [
    _DOUBLE_POINTER, ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t,
    ctypes.c_double, ctypes.c_double, ctypes.c_double,
]
_RUST.ogaca_mission_first_reached_point.restype = ctypes.c_int64
_RUST.ogaca_read_waypoints_csv.argtypes = [
    ctypes.c_char_p, _DOUBLE_POINTER, ctypes.c_size_t,
    ctypes.POINTER(ctypes.c_size_t),
]
_RUST.ogaca_read_waypoints_csv.restype = ctypes.c_int
_RUST.ogaca_heading_estimator_create.argtypes = [ctypes.c_double, ctypes.c_double]
_RUST.ogaca_heading_estimator_create.restype = ctypes.c_void_p
_RUST.ogaca_heading_estimator_free.argtypes = [ctypes.c_void_p]
_RUST.ogaca_heading_estimator_free.restype = None
_RUST.ogaca_heading_estimator_update.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.c_double, ctypes.c_double,
    ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_uint32),
]
_RUST.ogaca_heading_estimator_update.restype = ctypes.c_int
_RUST.ogaca_window_heading_create.argtypes = [ctypes.c_double, ctypes.c_double]
_RUST.ogaca_window_heading_create.restype = ctypes.c_void_p
_RUST.ogaca_window_heading_free.argtypes = [ctypes.c_void_p]
_RUST.ogaca_window_heading_free.restype = None
_RUST.ogaca_window_heading_update.argtypes = [
    ctypes.c_void_p, ctypes.c_double, ctypes.c_double,
    _DOUBLE_POINTER, ctypes.POINTER(ctypes.c_uint32),
]
_RUST.ogaca_window_heading_update.restype = ctypes.c_int
_RUST.ogaca_pure_pursuit_steering.argtypes = [ctypes.c_double] * 8
_RUST.ogaca_pure_pursuit_steering.restype = ctypes.c_int32
_RUST.ogaca_table_event_filter_create.argtypes = []
_RUST.ogaca_table_event_filter_create.restype = ctypes.c_void_p
_RUST.ogaca_table_event_filter_free.argtypes = [ctypes.c_void_p]
_RUST.ogaca_table_event_filter_free.restype = None
_RUST.ogaca_table_event_filter_observe.argtypes = [
    ctypes.c_void_p, ctypes.c_char_p, ctypes.c_double, ctypes.c_double,
]
_RUST.ogaca_table_event_filter_observe.restype = ctypes.c_bool
_RUST.ogaca_table_event_filter_consume.argtypes = [ctypes.c_void_p]
_RUST.ogaca_table_event_filter_consume.restype = None


def _points_array(points):
    packed = [coordinate for point in points for coordinate in point[:2]]
    return (ctypes.c_double * len(packed))(*packed)


def _route_output(capacity):
    return (ctypes.c_double * (2 * capacity))(), ctypes.c_size_t()


def _read_route(output, point_count):
    return [(output[index * 2], output[index * 2 + 1]) for index in range(point_count)]


def haversine(lat1, lon1, lat2, lon2):
    return _RUST.ogaca_haversine_m(lat1, lon1, lat2, lon2)


def map_latlon_to_pixel(lat, lon, bounds, image_width, image_height, margin=40):
    xy = (ctypes.c_int32 * 2)()
    status = _RUST.ogaca_map_latlon_to_pixel(
        lat, lon, bounds[0], bounds[1], bounds[2], bounds[3],
        image_width, image_height, margin, xy,
    )
    if status != 0:
        raise ValueError(f"Rust map projection failed ({status})")
    return xy[0], xy[1]


def heading_pixel_endpoint(x, y, heading_deg, length):
    xy = (ctypes.c_int32 * 2)()
    status = _RUST.ogaca_heading_pixel_endpoint(
        x, y, heading_deg, length, xy,
    )
    if status != 0:
        raise ValueError(f"Rust heading projection failed ({status})")
    return xy[0], xy[1]


def mix_lane_steering(gps_steering, lane_active, lane_offset_px=0.0,
                      lane_weight=0.0, correction_max_px=90.0):
    steering = ctypes.c_double()
    pwm = ctypes.c_int32()
    status = _RUST.ogaca_mix_lane_steering(
        gps_steering, lane_active, lane_offset_px, lane_weight,
        correction_max_px, ctypes.byref(steering), ctypes.byref(pwm),
    )
    if status != 0:
        raise ValueError(f"Rust steering fusion failed ({status})")
    return steering.value, pwm.value


# Rust surus_birlestirme modlari
SURUS_GPS_SERIT, SURUS_GPS, SURUS_SERIT, SURUS_DUR = 0, 1, 2, 3
SURUS_MOD_ADI = {0: "GPS+SERIT", 1: "GPS", 2: "SADECE SERIT", 3: "DUR"}


def surus_birlestir(gps_gecerli, gps_direksiyon, virajda, serit_ofset,
                    serit_guven, gps_kayip_s, serit_guven_esik=0.5,
                    serit_agirlik_maks=0.30, serit_duzeltme_maks_px=90.0,
                    direksiyon_sapma_maks=100.0, serit_tek_maks_s=8.0,
                    serit_tek_hiz=0.6):
    """GPS ve şerit sürüşünü birleştirir (Rust). (mod, pwm, hiz_carpani, serit_agirligi) döner.

    Düz yolda iki kaynak ağırlıklı karışır, virajda yalnız GPS kullanılır,
    GPS kaybında şerit güvenilirse kısa süre yavaş şeritle gidilir, hiçbiri
    yoksa DUR."""
    mod = ctypes.c_int32()
    pwm = ctypes.c_int32()
    hiz = ctypes.c_double()
    agirlik = ctypes.c_double()
    status = _RUST.ogaca_fuse_drive(
        bool(gps_gecerli), float(gps_direksiyon), bool(virajda),
        float(serit_ofset), float(serit_guven), float(gps_kayip_s),
        serit_guven_esik, serit_agirlik_maks, serit_duzeltme_maks_px,
        direksiyon_sapma_maks, serit_tek_maks_s, serit_tek_hiz,
        ctypes.byref(mod), ctypes.byref(pwm), ctypes.byref(hiz), ctypes.byref(agirlik),
    )
    if status != 0:
        raise ValueError(f"Rust drive fusion failed ({status})")
    return mod.value, pwm.value, hiz.value, agirlik.value


def bearing_hesapla(lat1, lon1, lat2, lon2):
    return _RUST.ogaca_bearing_degrees(lat1, lon1, lat2, lon2)


def quaternion_to_compass_degrees(x, y, z, w):
    heading = ctypes.c_double()
    status = _RUST.ogaca_quaternion_to_compass_degrees(
        x, y, z, w, ctypes.byref(heading)
    )
    if status != 0:
        raise ValueError(f"Rust quaternion conversion failed ({status})")
    return heading.value


def enu_velocity_to_speed_course(east_mps, north_mps, minimum_course_speed_mps):
    speed = ctypes.c_double()
    course = ctypes.c_double()
    has_course = ctypes.c_bool()
    status = _RUST.ogaca_enu_velocity_to_speed_course(
        east_mps, north_mps, minimum_course_speed_mps,
        ctypes.byref(speed), ctypes.byref(course), ctypes.byref(has_course),
    )
    if status != 0:
        raise ValueError(f"Rust ENU velocity conversion failed ({status})")
    return speed.value, course.value if has_course.value else None


def classify_odometry_anomaly(previous_position, previous_heading,
                              previous_time_s, position, heading, time_s,
                              maximum_yaw_rate_deg_s=60.0,
                              restart_distance_before_m=5.0,
                              restart_distance_after_m=1.0):
    anomaly = ctypes.c_uint32()
    previous_heading_value = 0.0 if previous_heading is None else previous_heading
    status = _RUST.ogaca_classify_odometry_anomaly(
        previous_position[0], previous_position[1], previous_heading_value,
        previous_time_s, previous_heading is not None,
        position[0], position[1], heading, time_s,
        maximum_yaw_rate_deg_s, restart_distance_before_m,
        restart_distance_after_m, ctypes.byref(anomaly),
    )
    if status != 0:
        raise ValueError(f"Rust odometry anomaly check failed ({status})")
    return anomaly.value


def calculate_steering_smooth(current_lat, current_lon, current_heading,
                              target_lat, target_lon, max_angle=40,
                              max_deviation=90, deadband_deg=7):
    return _RUST.ogaca_calculate_steering(
        current_lat, current_lon, current_heading, target_lat, target_lon,
        max_angle, max_deviation, deadband_deg,
    )


def find_closest_idx(waypoints, lat, lon, start_idx, search_window=200):
    coordinates = _points_array(waypoints)
    result = (ctypes.c_double * 2)()
    status = _RUST.ogaca_find_closest_idx(
        coordinates, len(waypoints), lat, lon, start_idx, search_window, result
    )
    if status != 0:
        raise ValueError(f"Rust closest-route lookup failed ({status})")
    return int(result[0]), result[1]


def find_lookahead_target(waypoints, start_idx, lookahead_m):
    coordinates = _points_array(waypoints)
    result = ctypes.c_size_t()
    status = _RUST.ogaca_find_lookahead_target(
        coordinates, len(waypoints), start_idx, lookahead_m, ctypes.byref(result)
    )
    if status != 0:
        raise ValueError(f"Rust lookahead lookup failed ({status})")
    return result.value


def route_follow_step(waypoints, latitude, longitude, start_index, lookahead_m,
                     straight_lookahead_m, straight_threshold_deg,
                     search_window=200):
    if not waypoints:
        raise ValueError("GPS route is empty")
    coordinates = _points_array(waypoints)
    index = ctypes.c_size_t()
    cross_track = ctypes.c_double()
    target_index = ctypes.c_size_t()
    target_distance = ctypes.c_double()
    straight = ctypes.c_bool()
    finish_distance = ctypes.c_double()
    status = _RUST.ogaca_route_follow_step(
        coordinates, len(waypoints), latitude, longitude, start_index,
        search_window, lookahead_m, straight_lookahead_m,
        straight_threshold_deg, ctypes.byref(index), ctypes.byref(cross_track),
        ctypes.byref(target_index), ctypes.byref(target_distance),
        ctypes.byref(straight), ctypes.byref(finish_distance),
    )
    if status != 0:
        raise ValueError(f"Rust route-follow calculation failed ({status})")
    return (index.value, cross_track.value, target_index.value,
            target_distance.value, straight.value, finish_distance.value)


def rota_duz_mu(waypoints, idx, ileri_bakis_m=8.0, esik_derece=8.0):
    coordinates = _points_array(waypoints)
    result = ctypes.c_uint8()
    status = _RUST.ogaca_route_is_straight(
        coordinates, len(waypoints), idx, ileri_bakis_m, esik_derece,
        ctypes.byref(result),
    )
    if status != 0:
        raise ValueError(f"Rust route-curvature check failed ({status})")
    return bool(result.value)


def _route_operation(function, input_points, output_capacity, *args):
    coordinates = _points_array(input_points)
    output, output_count = _route_output(output_capacity)
    status = function(
        coordinates, len(input_points), *args, output, output_capacity,
        ctypes.byref(output_count),
    )
    if status != 0:
        raise ValueError(f"Rust route operation failed ({status})")
    return _read_route(output, output_count.value)


def rota_yumusat(noktalar, pencere=5):
    return _route_operation(_RUST.ogaca_smooth_route, noktalar, len(noktalar), pencere)


def rota_sonunu_yaklastir(escape_noktalar, orijinal_waypoints, n=3, maks_agirlik=0.5):
    escaped = _points_array(escape_noktalar)
    original = _points_array(orijinal_waypoints)
    capacity = len(escape_noktalar)
    output, count = _route_output(capacity)
    status = _RUST.ogaca_blend_route_end(
        escaped, len(escape_noktalar), original, len(orijinal_waypoints),
        n, maks_agirlik, output, capacity, ctypes.byref(count),
    )
    if status != 0:
        raise ValueError(f"Rust route-end blending failed ({status})")
    return _read_route(output, count.value)


def rota_aynala(noktalar, bas_kisalt=3):
    capacity = max(1, 2 * len(noktalar))
    return _route_operation(
        _RUST.ogaca_mirror_route, noktalar, capacity, bas_kisalt
    )


def dur_gerekli_mi(dur_aktif, sebep, nav2_manevrasi, engel_devre_disi):
    """Rust karar kapısı: tabela/yaya DUR'ları daima önceliklidir."""
    reason = (sebep or "").encode("utf-8")
    return bool(_RUST.ogaca_mission_stop_required(
        bool(dur_aktif), reason, bool(nav2_manevrasi), bool(engel_devre_disi)
    ))


def ilk_ulasilan_nokta(noktalar, ziyaret_edildi, konum, esik_m):
    """Verilen sıradaki ilk ziyaret edilmemiş yakınlık noktasını Rust'ta bulur."""
    if not noktalar:
        return None
    coordinates = _points_array(noktalar)
    visited = (ctypes.c_uint8 * len(noktalar))(
        *(1 if index < len(ziyaret_edildi) and ziyaret_edildi[index] else 0
          for index in range(len(noktalar)))
    )
    index = _RUST.ogaca_mission_first_reached_point(
        coordinates, visited, len(noktalar), float(konum[0]), float(konum[1]),
        float(esik_m),
    )
    return index if index >= 0 else None


def read_waypoints_csv(csv_path):
    """Rota CSV biçimlerini Rust'ta ayrıştırır, Python tarafında API'yi korur."""
    path = Path(csv_path)
    encoded_path = os.fsencode(path)
    for _ in range(3):
        count = ctypes.c_size_t()
        status = _RUST.ogaca_read_waypoints_csv(
            encoded_path, None, 0, ctypes.byref(count)
        )
        if status == -3:
            if not path.exists():
                raise FileNotFoundError(path)
            raise OSError(f"Rust rota CSV okuyucusu dosyayı okuyamadı: {path}")
        if status == 0:
            return []
        if status != 2:
            raise ValueError(f"Rust rota CSV ayrıştırıcısı başarısız ({status})")
        output = (ctypes.c_double * (count.value * 3))()
        status = _RUST.ogaca_read_waypoints_csv(
            encoded_path, output, count.value, ctypes.byref(count)
        )
        if status == 0:
            return [
                (output[index * 3], output[index * 3 + 1], output[index * 3 + 2])
                for index in range(count.value)
            ]
        if status != 2:
            raise RuntimeError(f"Rust rota CSV sonucu alınamadı ({status})")
    raise RuntimeError(f"Rota CSV eşzamanlı olarak değişmeye devam ediyor: {path}")


class HeadingEstimator:
    """Stateful Rust heading estimator used by the GPS controller adapter."""

    def __init__(self, starting_heading, minimum_movement_m=0.5):
        initial = float("nan") if starting_heading is None else float(starting_heading)
        self._handle = _RUST.ogaca_heading_estimator_create(
            initial, float(minimum_movement_m)
        )
        if not self._handle:
            raise RuntimeError("Rust heading estimator could not be created")

    def update(self, latitude, longitude, alpha):
        heading = ctypes.c_double()
        source = ctypes.c_uint32()
        status = _RUST.ogaca_heading_estimator_update(
            self._handle, float(latitude), float(longitude), float(alpha),
            ctypes.byref(heading), ctypes.byref(source),
        )
        if status != 0:
            raise ValueError(f"Rust heading estimator failed ({status})")
        value = heading.value if heading.value == heading.value else None
        return value, source.value

    def close(self):
        if self._handle:
            _RUST.ogaca_heading_estimator_free(self._handle)
            self._handle = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


class WindowHeadingEstimator:
    """Rust pencere yön kestiricisi; HeadingEstimator ile aynı arayüz.

    Yön, son `pencere_m` metrelik yolun doğrultusudur (üstel yumuşatma yok);
    simülasyonda düzlükteki salınımı belirgin azalttı. `alpha` yok sayılır."""

    def __init__(self, starting_heading, pencere_m=1.5):
        initial = float("nan") if starting_heading is None else float(starting_heading)
        self._handle = _RUST.ogaca_window_heading_create(initial, float(pencere_m))
        if not self._handle:
            raise RuntimeError("Rust window heading estimator could not be created")

    def update(self, latitude, longitude, alpha=None):
        heading = ctypes.c_double()
        source = ctypes.c_uint32()
        status = _RUST.ogaca_window_heading_update(
            self._handle, float(latitude), float(longitude),
            ctypes.byref(heading), ctypes.byref(source),
        )
        if status != 0:
            raise ValueError(f"Rust window heading estimator failed ({status})")
        value = heading.value if heading.value == heading.value else None
        return value, source.value

    def close(self):
        if self._handle:
            _RUST.ogaca_window_heading_free(self._handle)
            self._handle = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass


def pure_pursuit_direksiyon(current_lat, current_lon, current_heading,
                            target_lat, target_lon, dingil_mesafesi_m,
                            teker_acisi_maks_deg, max_deviation=90):
    """Pure pursuit direksiyon PWM'i (Rust). 1301 merkez, sağa büyür."""
    return _RUST.ogaca_pure_pursuit_steering(
        current_lat, current_lon, current_heading, target_lat, target_lon,
        dingil_mesafesi_m, teker_acisi_maks_deg, max_deviation,
    )


class TableEventFilter:
    """Rust-backed duplicate suppression and single-event queue state."""

    def __init__(self):
        self._handle = _RUST.ogaca_table_event_filter_create()
        if not self._handle:
            raise RuntimeError("Rust table-event filter could not be created")

    def observe(self, name, timestamp, silence_threshold_s):
        return bool(_RUST.ogaca_table_event_filter_observe(
            self._handle, str(name).encode("utf-8"), float(timestamp),
            float(silence_threshold_s),
        ))

    def consume(self):
        if self._handle:
            _RUST.ogaca_table_event_filter_consume(self._handle)

    def close(self):
        if self._handle:
            _RUST.ogaca_table_event_filter_free(self._handle)
            self._handle = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
