//! Hot-path GPS driving geometry kept independent from ROS and image APIs.

const EARTH_RADIUS_M: f64 = 6_371_000.0;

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

pub fn filter_forward_command(linear_x: f64, angular_z: f64, minimum_turning_radius_m: f64) -> (f64, f64) {
    let safe_linear_x = linear_x.max(0.0);
    if safe_linear_x <= 1.0e-4 { return (0.0, 0.0); }
    let maximum_yaw_rate = safe_linear_x / minimum_turning_radius_m.max(0.01);
    (safe_linear_x, angular_z.clamp(-maximum_yaw_rate, maximum_yaw_rate))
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
