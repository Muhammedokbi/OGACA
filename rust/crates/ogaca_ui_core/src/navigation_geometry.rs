//! Geometry helpers translated from `nav2_dry_run/avoidance_geometry.py`.
//!
//! These routines are ROS-independent. Existing ROS safety nodes keep their
//! current implementation until parity is established on recorded data.

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CollisionPrediction {
    pub travel_distance_m: f64,
    pub obstacle_x_m: f64,
    pub obstacle_y_m: f64,
}

pub fn normalize_angle(angle: f64) -> f64 { angle.sin().atan2(angle.cos()) }

pub fn yaw_from_quaternion(x: f64, y: f64, z: f64, w: f64) -> f64 {
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

pub fn quaternion_from_yaw(yaw: f64) -> (f64, f64, f64, f64) {
    let half = 0.5 * yaw;
    (0.0, 0.0, half.sin(), half.cos())
}

pub fn relative_to_global(x0: f64, y0: f64, yaw0: f64, dx: f64, dy: f64, dtheta: f64) -> (f64, f64, f64) {
    let (s, c) = yaw0.sin_cos();
    (x0 + c * dx - s * dy, y0 + s * dx + c * dy, normalize_angle(yaw0 + dtheta))
}

/// Flat-earth GPS offset used by the existing GPS goal command (Earth radius 6371000 m).
pub fn gps_offset_east_north(lat0: f64, lon0: f64, lat1: f64, lon1: f64) -> (f64, f64) {
    let north = (lat1 - lat0).to_radians() * 6_371_000.0;
    let east = (lon1 - lon0).to_radians() * 6_371_000.0 * lat0.to_radians().cos();
    (east, north)
}

pub fn mavros_odom_pose(source: [f64; 7], origin: [f64; 3], zero_xy: bool,
    zero_z: bool, yaw_offset: f64, source_to_base: [f64; 3], flatten_z: bool,
    flatten_roll_pitch: bool) -> [f64; 7] {
    let mut x = source[0] - if zero_xy { origin[0] } else { 0.0 };
    let mut y = source[1] - if zero_xy { origin[1] } else { 0.0 };
    let mut z = source[2] - if zero_z { origin[2] } else { 0.0 };
    let yaw = normalize_angle(yaw_from_quaternion(source[3], source[4], source[5], source[6]) + yaw_offset);
    let (sin_yaw, cos_yaw) = yaw.sin_cos();
    x += cos_yaw * source_to_base[0] - sin_yaw * source_to_base[1];
    y += sin_yaw * source_to_base[0] + cos_yaw * source_to_base[1];
    z += source_to_base[2];
    if flatten_z { z = 0.0; }
    let orientation = if flatten_roll_pitch || yaw_offset.abs() >= 1.0e-12 {
        quaternion_from_yaw(yaw)
    } else {
        (source[3], source[4], source[5], source[6])
    };
    [x, y, z, orientation.0, orientation.1, orientation.2, orientation.3]
}

pub fn transform_point3d(point: [f64; 3], translation: [f64; 3], quaternion_xyzw: [f64; 4]) -> [f64; 3] {
    let [px, py, pz] = point;
    let [qx, qy, qz, qw] = quaternion_xyzw;
    let tx = 2.0 * (qy * pz - qz * py);
    let ty = 2.0 * (qz * px - qx * pz);
    let tz = 2.0 * (qx * py - qy * px);
    [px + qw * tx + qy * tz - qz * ty + translation[0],
     py + qw * ty + qz * tx - qx * tz + translation[1],
     pz + qw * tz + qx * ty - qy * tx + translation[2]]
}

pub fn equivalent_ackermann_curvature(left_wheel_angle: f64, right_wheel_angle: f64, wheelbase_m: f64, steering_sign: f64) -> Option<f64> {
    if !wheelbase_m.is_finite() || wheelbase_m <= 0.0 { return None; }
    let left = steering_sign * left_wheel_angle;
    let right = steering_sign * right_wheel_angle;
    let eps = 1.0e-4;
    if left.abs() < eps && right.abs() < eps { return Some(0.0); }
    if left * right > 0.0 && left.tan().abs() > eps && right.tan().abs() > eps {
        let cot_sum = 1.0 / left.tan() + 1.0 / right.tan();
        if cot_sum.abs() > eps {
            let radius = 0.5 * wheelbase_m * cot_sum;
            if radius.abs() > eps { return Some(1.0 / radius); }
        }
    }
    let delta = 0.5 * (left + right);
    Some(if delta.abs() < eps { 0.0 } else { delta.tan() / wheelbase_m })
}

pub fn pose_along_constant_curvature(travel_distance_m: f64, curvature: f64) -> (f64, f64, f64) {
    let distance = travel_distance_m.max(0.0);
    if curvature.abs() < 1.0e-8 { return (distance, 0.0, 0.0); }
    let yaw = curvature * distance;
    (yaw.sin() / curvature, (1.0 - yaw.cos()) / curvature, yaw)
}

pub fn point_inside_vehicle_rectangle(point_x: f64, point_y: f64, vehicle_x: f64, vehicle_y: f64, vehicle_yaw: f64, front_x_m: f64, rear_x_m: f64, half_width_m: f64, padding_m: f64) -> bool {
    let dx = point_x - vehicle_x;
    let dy = point_y - vehicle_y;
    let (s, c) = vehicle_yaw.sin_cos();
    let local_x = c * dx + s * dy;
    let local_y = -s * dx + c * dy;
    (rear_x_m - padding_m..=front_x_m + padding_m).contains(&local_x)
        && local_y.abs() <= half_width_m + padding_m
}

pub fn point_inside_current_vehicle(point_x: f64, point_y: f64, front_x_m: f64, rear_x_m: f64, half_width_m: f64, padding_m: f64) -> bool {
    (rear_x_m - padding_m..=front_x_m + padding_m).contains(&point_x)
        && point_y.abs() <= half_width_m + padding_m
}

#[allow(clippy::too_many_arguments)]
pub fn predict_first_collision(points_xy: &[(f64, f64)], curvature: f64, horizon_m: f64, sample_step_m: f64, front_x_m: f64, rear_x_m: f64, half_width_m: f64, padding_m: f64, self_filter_padding_m: f64) -> Option<CollisionPrediction> {
    if !horizon_m.is_finite() || !sample_step_m.is_finite() || horizon_m <= 0.0 || sample_step_m <= 0.0 { return None; }
    let filtered: Vec<_> = points_xy.iter().copied().filter(|(x, y)| {
        !point_inside_current_vehicle(*x, *y, front_x_m, rear_x_m, half_width_m, self_filter_padding_m)
    }).collect();
    let steps = (horizon_m / sample_step_m).ceil().max(1.0) as usize;
    for index in 1..=steps {
        let distance = (index as f64 * sample_step_m).min(horizon_m);
        let (vehicle_x, vehicle_y, vehicle_yaw) = pose_along_constant_curvature(distance, curvature);
        for &(point_x, point_y) in &filtered {
            if point_inside_vehicle_rectangle(point_x, point_y, vehicle_x, vehicle_y, vehicle_yaw, front_x_m, rear_x_m, half_width_m, padding_m) {
                return Some(CollisionPrediction { travel_distance_m: distance, obstacle_x_m: point_x, obstacle_y_m: point_y });
            }
        }
    }
    None
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PathMetrics { pub total_length_m: f64, pub reverse_length_m: f64, pub direction_changes: usize }

#[derive(Clone, Copy, Debug)]
pub struct PlanarPose { pub x: f64, pub y: f64, pub orientation: (f64, f64, f64, f64) }

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PathSummaryMetrics {
    pub total_length_m: f64,
    pub forward_segments: usize,
    pub reverse_segments: usize,
    pub direction_changes: usize,
}

pub fn path_summary_metrics(poses: &[PlanarPose]) -> PathSummaryMetrics {
    let mut result = PathSummaryMetrics::default();
    let mut previous_direction = 0_i8;
    for pair in poses.windows(2) {
        let first = pair[0];
        let second = pair[1];
        let dx = second.x - first.x;
        let dy = second.y - first.y;
        let length = dx.hypot(dy);
        result.total_length_m += length;
        if length < 1.0e-6 { continue; }
        let yaw = yaw_from_quaternion(first.orientation.0, first.orientation.1, first.orientation.2, first.orientation.3);
        let direction = if dx * yaw.cos() + dy * yaw.sin() >= 0.0 { 1 } else { -1 };
        if direction > 0 { result.forward_segments += 1; } else { result.reverse_segments += 1; }
        if previous_direction != 0 && direction != previous_direction { result.direction_changes += 1; }
        previous_direction = direction;
    }
    result
}

pub fn path_metrics(poses: &[PlanarPose]) -> PathMetrics {
    let mut result = PathMetrics::default();
    let mut previous_direction = 0_i8;
    for pair in poses.windows(2) {
        let first = pair[0];
        let second = pair[1];
        let dx = second.x - first.x;
        let dy = second.y - first.y;
        let length = dx.hypot(dy);
        if length < 1.0e-9 { continue; }
        result.total_length_m += length;
        let (x, y, z, w) = first.orientation;
        let yaw = yaw_from_quaternion(x, y, z, w);
        let direction = if dx * yaw.cos() + dy * yaw.sin() >= 0.0 { 1 } else { -1 };
        if direction < 0 { result.reverse_length_m += length; }
        if previous_direction != 0 && direction != previous_direction { result.direction_changes += 1; }
        previous_direction = direction;
    }
    result
}
