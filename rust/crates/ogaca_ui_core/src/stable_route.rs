//! Geometry and comparison rules for stable Nav2 route publication.

pub fn polyline_length(points: &[(f64, f64)]) -> f64 {
    points.windows(2).map(|pair| (pair[1].0 - pair[0].0).hypot(pair[1].1 - pair[0].1)).sum()
}

fn resample(points: &[(f64, f64)], count: usize) -> Vec<(f64, f64)> {
    if points.is_empty() { return vec![(0.0, 0.0); count]; }
    if points.len() == 1 { return vec![points[0]; count]; }
    let mut cumulative = Vec::with_capacity(points.len());
    cumulative.push(0.0);
    for pair in points.windows(2) {
        cumulative.push(cumulative.last().copied().unwrap() + (pair[1].0-pair[0].0).hypot(pair[1].1-pair[0].1));
    }
    let total = *cumulative.last().unwrap();
    if total < 1.0e-9 { return vec![points[0]; count]; }
    let mut result = Vec::with_capacity(count);
    let mut segment = 0;
    for index in 0..count {
        let target = total * index as f64 / count.saturating_sub(1).max(1) as f64;
        while segment + 1 < cumulative.len() && cumulative[segment + 1] < target { segment += 1; }
        if segment + 1 >= points.len() { result.push(*points.last().unwrap()); continue; }
        let length = cumulative[segment + 1] - cumulative[segment];
        if length < 1.0e-12 { result.push(points[segment]); continue; }
        let ratio = (target - cumulative[segment]) / length;
        result.push((points[segment].0 + ratio * (points[segment+1].0-points[segment].0),
                     points[segment].1 + ratio * (points[segment+1].1-points[segment].1)));
    }
    result
}

pub fn plans_equivalent(a: &[(f64, f64)], b: &[(f64, f64)], samples: usize,
    shape_tolerance: f64, endpoint_tolerance: f64, length_tolerance: f64) -> bool {
    if a.len() < 2 || b.len() < 2 { return false; }
    let distance = |p: (f64,f64), q: (f64,f64)| (p.0-q.0).hypot(p.1-q.1);
    if distance(a[0], b[0]) > endpoint_tolerance || distance(*a.last().unwrap(), *b.last().unwrap()) > endpoint_tolerance { return false; }
    if (polyline_length(a) - polyline_length(b)).abs() > length_tolerance { return false; }
    let sa = resample(a, samples);
    let sb = resample(b, samples);
    sa.iter().zip(sb.iter()).all(|(p,q)| distance(*p,*q) <= shape_tolerance)
}

pub fn path_min_forward_excursion(poses: &[(f64, f64, f64, f64, f64, f64)]) -> f64 {
    let Some(&(x0, y0, qx, qy, qz, qw)) = poses.first() else { return 0.0; };
    let yaw = crate::navigation_geometry::yaw_from_quaternion(qx, qy, qz, qw);
    let (sin_yaw, cos_yaw) = yaw.sin_cos();
    poses.iter().map(|pose| (pose.0-x0)*cos_yaw + (pose.1-y0)*sin_yaw).fold(0.0, f64::min)
}

/// Return -1 for right, 0 for straight, and 1 for left.
pub fn classify_escape_side(poses: &[(f64, f64, f64, f64, f64, f64)], deadband_m: f64) -> i32 {
    let Some(&(x0, y0, qx, qy, qz, qw)) = poses.first() else { return 0; };
    let mut yaw = crate::navigation_geometry::yaw_from_quaternion(qx, qy, qz, qw);
    if qx.abs()+qy.abs()+qz.abs()+qw.abs() < 1.0e-9 {
        for pose in poses.iter().skip(1) {
            let dx=pose.0-x0; let dy=pose.1-y0;
            if dx.hypot(dy) > 1.0e-3 { yaw=dy.atan2(dx); break; }
        }
    }
    let (s,c)=yaw.sin_cos();
    let lateral: Vec<_> = poses.iter().map(|p| -s*(p.0-x0)+c*(p.1-y0)).collect();
    let mean=lateral.iter().sum::<f64>()/lateral.len().max(1) as f64;
    if mean > deadband_m { return 1; }
    if mean < -deadband_m { return -1; }
    if let Some(peak)=lateral.into_iter().reduce(|peak, value| if value.abs() > peak.abs() { value } else { peak }) {
        if peak > deadband_m { return 1; }
        if peak < -deadband_m { return -1; }
    }
    0
}

pub fn escape_steering_deg(points: &[(f64, f64)], x: f64, y: f64, yaw: f64,
    lookahead_m: f64, wheelbase_m: f64, max_angle_deg: f64) -> Option<f64> {
    let target=points.iter().copied().find(|p| (p.0-x).hypot(p.1-y) >= lookahead_m).or_else(|| points.last().copied())?;
    let dx=target.0-x; let dy=target.1-y;
    let lookahead=0.5_f64.max(dx.hypot(dy));
    let alpha=crate::navigation_geometry::normalize_angle(dy.atan2(dx)-yaw);
    let angle=(2.0*wheelbase_m*alpha.sin()/lookahead).atan().to_degrees();
    Some(angle.clamp(-max_angle_deg,max_angle_deg))
}

/// Path acceptance code: 0 accepted, 1 reverse length, 2 backward excursion,
/// 3 total length, 4 path ratio, 5 direction changes.
pub fn evaluate_candidate(poses: &[(f64, f64, f64, f64, f64, f64)], direct_m: f64,
    max_reverse_m: f64, max_backward_m: f64, max_path_m: f64, max_ratio: f64,
    max_direction_changes: usize, reverse_penalty: f64, direction_penalty: f64)
    -> (i32, f64, f64, usize, f64, f64) {
    let planar: Vec<_> = poses.iter().map(|p| crate::navigation_geometry::PlanarPose {
        x:p.0, y:p.1, orientation:(p.2,p.3,p.4,p.5),
    }).collect();
    let metrics=crate::navigation_geometry::path_metrics(&planar);
    let backward=path_min_forward_excursion(poses);
    let reason=if metrics.reverse_length_m > max_reverse_m {1}
        else if backward < -max_backward_m {2}
        else if metrics.total_length_m > max_path_m {3}
        else if metrics.total_length_m / direct_m.max(0.1) > max_ratio {4}
        else if metrics.direction_changes > max_direction_changes {5} else {0};
    let score=metrics.total_length_m + reverse_penalty*metrics.reverse_length_m
        + direction_penalty*metrics.direction_changes as f64;
    (reason,metrics.total_length_m,metrics.reverse_length_m,metrics.direction_changes,backward,score)
}
