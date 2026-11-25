//! Hot-path GPS driving geometry kept independent from ROS and image APIs.

const EARTH_RADIUS_M: f64 = 6_371_000.0;

/// Project a geographic point into the GPS route preview while preserving the
/// local latitude/longitude aspect ratio.
pub fn map_latlon_to_pixel(
    lat: f64, lon: f64, lat_min: f64, lat_max: f64, lon_min: f64,
    lon_max: f64, image_width: i32, image_height: i32, margin: i32,
) -> (i32, i32) {
    let latitude_mid = ((lat_min + lat_max) * 0.5).to_radians();
    let span_x = ((lon_max - lon_min) * latitude_mid.cos()).max(1.0e-9);
    let span_y = (lat_max - lat_min).max(1.0e-9);
    let available_width = image_width - 2 * margin;
    let available_height = image_height - 2 * margin;
    let scale = (available_width as f64 / span_x).min(available_height as f64 / span_y);
    let offset_x = (image_width as f64 - span_x * scale) * 0.5;
    let offset_y = (image_height as f64 - span_y * scale) * 0.5;
    (
        (offset_x + (lon - lon_min) * latitude_mid.cos() * scale) as i32,
        (offset_y + (lat_max - lat) * scale) as i32,
    )
}

/// Compute the endpoint of a compass heading arrow in screen coordinates.
pub fn heading_pixel_endpoint(x: i32, y: i32, heading_deg: f64, length: f64) -> (i32, i32) {
    let heading = heading_deg.to_radians();
    (
        (x as f64 + length * heading.sin()) as i32,
        (y as f64 - length * heading.cos()) as i32,
    )
}

/// Convert an ENU quaternion to a compass heading (degrees clockwise from north).
pub fn quaternion_to_compass_degrees(x: f64, y: f64, z: f64, w: f64) -> f64 {
    let yaw_enu = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    (90.0 - yaw_enu.to_degrees()).rem_euclid(360.0)
}

/// Convert ENU velocity into speed and, above the minimum speed, course over ground.
pub fn enu_velocity_to_speed_course(east_mps: f64, north_mps: f64,
    minimum_course_speed_mps: f64) -> (f64, Option<f64>) {
    let speed = east_mps.hypot(north_mps);
    let course = (speed >= minimum_course_speed_mps)
        .then(|| east_mps.atan2(north_mps).to_degrees().rem_euclid(360.0));
    (speed, course)
}

/// Classify LIO odometry discontinuities before updating the GPS heading source.
/// Returns 1 for a probable restart, 2 for an implausible yaw jump, and 0 otherwise.
pub fn classify_odometry_anomaly(
    previous_x: f64, previous_y: f64, previous_heading_deg: f64,
    previous_time_s: f64, has_previous_heading: bool,
    x: f64, y: f64, heading_deg: f64, time_s: f64,
    maximum_yaw_rate_deg_s: f64, restart_distance_before_m: f64,
    restart_distance_after_m: f64,
) -> u32 {
    let previous_distance = previous_x.hypot(previous_y);
    let current_distance = x.hypot(y);
    if previous_distance > restart_distance_before_m
        && current_distance < restart_distance_after_m
    {
        return 1;
    }
    if has_previous_heading {
        let dt = time_s - previous_time_s;
        if dt > 1.0e-3 {
            let difference = (heading_deg - previous_heading_deg + 540.0)
                .rem_euclid(360.0) - 180.0;
            if difference.abs() / dt > maximum_yaw_rate_deg_s {
                return 2;
            }
        }
    }
    0
}

pub fn haversine_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let phi1 = lat1.to_radians();
    let phi2 = lat2.to_radians();
    let d_phi = (lat2 - lat1).to_radians();
    let d_lambda = (lon2 - lon1).to_radians();
    let a = (d_phi / 2.0).sin().powi(2)
        + phi1.cos() * phi2.cos() * (d_lambda / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_M * a.sqrt().atan2((1.0 - a).sqrt())
}

pub fn bearing_degrees(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let delta_lon = (lon2 - lon1).to_radians();
    let lat1 = lat1.to_radians();
    let lat2 = lat2.to_radians();
    let y = delta_lon.sin() * lat2.cos();
    let x = lat1.cos() * lat2.sin() - lat1.sin() * lat2.cos() * delta_lon.cos();
    y.atan2(x).to_degrees().rem_euclid(360.0)
}

pub fn calculate_steering(current_lat: f64, current_lon: f64, current_heading: f64,
    target_lat: f64, target_lon: f64, max_angle: f64, max_deviation: f64,
    deadband_deg: f64) -> i32 {
    let target_bearing = bearing_degrees(current_lat, current_lon, target_lat, target_lon);
    let mut difference = target_bearing - current_heading;
    if difference > 180.0 { difference -= 360.0; }
    if difference < -180.0 { difference += 360.0; }
    if difference.abs() < deadband_deg { return 1301; }
    let ratio = (difference / max_angle).clamp(-1.0, 1.0);
    let steering = (1301.0 + ratio * max_deviation) as i32;
    steering.clamp((1301.0 - max_deviation) as i32, (1301.0 + max_deviation) as i32)
}

/// Pure pursuit direksiyonu (PWM, 1301 merkez, sağa büyür).
/// Teker açısı = atan(2·L·sin(α) / Ld); α hedef doğrultusuyla yön farkı,
/// Ld hedefe uzaklık. `max_wheel_deg` ±`max_deviation` PWM'e karşılık gelir.
#[allow(clippy::too_many_arguments)]
pub fn pure_pursuit_steering(current_lat: f64, current_lon: f64, current_heading: f64,
    target_lat: f64, target_lon: f64, wheelbase_m: f64, max_wheel_deg: f64,
    max_deviation: f64) -> i32 {
    let target_bearing = bearing_degrees(current_lat, current_lon, target_lat, target_lon);
    let alpha = ((target_bearing - current_heading + 540.0).rem_euclid(360.0) - 180.0).to_radians();
    let lookahead = haversine_m(current_lat, current_lon, target_lat, target_lon).max(1.0);
    let wheel = (2.0 * wheelbase_m * alpha.sin() / lookahead).atan().to_degrees();
    let ratio = (wheel / max_wheel_deg.max(1.0)).clamp(-1.0, 1.0);
    (1301.0 + ratio * max_deviation).round() as i32
}

pub fn filter_forward_command(linear_x: f64, angular_z: f64, minimum_turning_radius_m: f64) -> (f64, f64) {
    let safe_linear_x = linear_x.max(0.0);
    if safe_linear_x <= 1.0e-4 { return (0.0, 0.0); }
    let maximum_yaw_rate = safe_linear_x / minimum_turning_radius_m.max(0.01);
    (safe_linear_x, angular_z.clamp(-maximum_yaw_rate, maximum_yaw_rate))
}

/// Fuse the GPS steering command with the trusted lane correction and clamp
/// the result to the vehicle's configured steering PWM range.
pub fn mix_lane_steering(
    gps_steering: f64, lane_active: bool, lane_offset_px: f64,
    lane_weight: f64, lane_correction_max_px: f64,
) -> (f64, i32) {
    let steering = if lane_active {
        let vision = 1301.0 + lane_offset_px * lane_correction_max_px;
        gps_steering * (1.0 - lane_weight) + vision * lane_weight
    } else {
        gps_steering
    };
    (steering, (steering as i32).clamp(1201, 1401))
}

pub fn find_closest_idx(points: &[(f64, f64)], lat: f64, lon: f64, start_idx: usize, search_window: usize) -> (usize, f64) {
    let end = start_idx.saturating_add(search_window).min(points.len());
    let mut best_index = start_idx;
    let mut best_distance = f64::INFINITY;
    for (index, &(point_lat, point_lon)) in points.iter().enumerate().take(end).skip(start_idx) {
        let distance = haversine_m(lat, lon, point_lat, point_lon);
        if distance < best_distance { best_index = index; best_distance = distance; }
    }
    (best_index, best_distance)
}

pub fn find_lookahead_target(points: &[(f64, f64)], start_idx: usize, lookahead_m: f64) -> usize {
    let mut accumulated = 0.0;
    let mut index = start_idx;
    while index < points.len().saturating_sub(1) {
        accumulated += haversine_m(points[index].0, points[index].1, points[index + 1].0, points[index + 1].1);
        index += 1;
        if accumulated >= lookahead_m { break; }
    }
    index
}

pub fn route_is_straight(points: &[(f64, f64)], index: usize, lookahead_m: f64, threshold_deg: f64) -> bool {
    let end = find_lookahead_target(points, index, lookahead_m);
    if end <= index.saturating_add(1) || end >= points.len() { return true; }
    let first = bearing_degrees(points[index].0, points[index].1, points[index + 1].0, points[index + 1].1);
    let last = bearing_degrees(points[end - 1].0, points[end - 1].1, points[end].0, points[end].1);
    (((last - first + 180.0).rem_euclid(360.0)) - 180.0).abs() < threshold_deg
}

/// Calculate the route guidance values needed by one GPS control cycle.
pub fn route_follow_step(
    points: &[(f64, f64)], latitude: f64, longitude: f64, start_index: usize,
    search_window: usize, lookahead_m: f64, straight_lookahead_m: f64,
    straight_threshold_deg: f64,
) -> (usize, f64, usize, f64, bool, f64) {
    let (index, cross_track_m) = find_closest_idx(
        points, latitude, longitude, start_index, search_window,
    );
    let target = find_lookahead_target(points, index, lookahead_m)
        .saturating_sub(1).max(index);
    let (target_lat, target_lon) = points.get(target).copied().unwrap_or((latitude, longitude));
    let (last_lat, last_lon) = points.last().copied().unwrap_or((latitude, longitude));
    (
        index,
        cross_track_m,
        target,
        haversine_m(latitude, longitude, target_lat, target_lon),
        route_is_straight(points, index, straight_lookahead_m, straight_threshold_deg),
        haversine_m(latitude, longitude, last_lat, last_lon),
    )
}

pub fn smooth_route(points: &[(f64, f64)], window: usize) -> Vec<(f64, f64)> {
    let count = points.len();
    if count < 3 { return points.to_vec(); }
    let half = window / 2;
    let mut result = Vec::with_capacity(count);
    result.push(points[0]);
    for i in 1..count - 1 {
        let begin = i.saturating_sub(half);
        let end = i.saturating_add(half).saturating_add(1).min(count);
        let len = (end - begin) as f64;
        let (lat, lon) = points[begin..end].iter().fold((0.0, 0.0), |sum, point| (sum.0 + point.0, sum.1 + point.1));
        result.push((lat / len, lon / len));
    }
    result.push(points[count - 1]);
    result
}

pub fn blend_route_end(escape: &[(f64, f64)], original: &[(f64, f64)], n: usize, max_weight: f64) -> Vec<(f64, f64)> {
    if escape.len() < 2 || original.is_empty() { return escape.to_vec(); }
    let (nearest, _) = find_closest_idx(original, escape.last().unwrap().0, escape.last().unwrap().1, 0, original.len());
    let target = original[nearest];
    let mut result = escape.to_vec();
    let blend_count = n.min(result.len());
    for k in 0..blend_count {
        let index = result.len() - blend_count + k;
        let weight = max_weight * (k + 1) as f64 / blend_count as f64;
        result[index].0 += (target.0 - result[index].0) * weight;
        result[index].1 += (target.1 - result[index].1) * weight;
    }
    result
}

pub fn mirror_route(points: &[(f64, f64)], trim_start: usize) -> Vec<(f64, f64)> {
    let points = if trim_start > 0 && points.len() > trim_start.saturating_add(2) { &points[trim_start..] } else { points };
    let count = points.len();
    if count < 3 { return points.to_vec(); }
    let (lat0, lon0) = points[0];
    let (last_lat, last_lon) = points[count - 1];
    let axis = bearing_degrees(lat0, lon0, last_lat, last_lon).to_radians();
    let (fx, fy) = (axis.sin(), axis.cos());
    let (lx, ly) = (-fy, fx);
    let mut along = Vec::with_capacity(count);
    let mut across = Vec::with_capacity(count);
    for &(lat, lon) in points {
        let north = (lat - lat0).to_radians() * EARTH_RADIUS_M;
        let east = (lon - lon0).to_radians() * EARTH_RADIUS_M * lat0.to_radians().cos();
        along.push(east * fx + north * fy);
        across.push(east * lx + north * ly);
    }
    let mut apex = 0;
    for index in 1..count {
        if across[index].abs() > across[apex].abs() { apex = index; }
    }
    let apex_along = along[apex];
    let mut result = points[..=apex].to_vec();
    for index in (0..apex).rev() {
        let new_along = 2.0 * apex_along - along[index];
        let east = new_along * fx + across[index] * lx;
        let north = new_along * fy + across[index] * ly;
        let lat = lat0 + (north / EARTH_RADIUS_M).to_degrees();
        let lon = lon0 + (east / (EARTH_RADIUS_M * lat0.to_radians().cos())).to_degrees();
        result.push((lat, lon));
    }
    result
}
