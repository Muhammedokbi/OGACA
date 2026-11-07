use crate::DepthRoiError;

/// Tunable values copied from `gps/engel_zed.py`'s current depth rule.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ObstacleDetectionConfig {
    pub distance_threshold_m: f32,
    pub minimum_nearby_sample_count: usize,
    pub roi_x_start_fraction: f32,
    pub roi_x_end_fraction: f32,
    pub roi_y_start_fraction: f32,
    pub roi_y_end_fraction: f32,
    pub sample_step_px: usize,
    pub patch_radius_px: usize,
}

impl Default for ObstacleDetectionConfig {
    fn default() -> Self {
        Self {
            distance_threshold_m: 1.5,
            minimum_nearby_sample_count: 3,
            roi_x_start_fraction: 0.15,
            roi_x_end_fraction: 0.85,
            roi_y_start_fraction: 0.40,
            roi_y_end_fraction: 0.85,
            sample_step_px: 40,
            patch_radius_px: 4,
        }
    }
}

/// Applies OGACA's current sampled depth-grid obstacle rule to one frame.
///
/// The input is row-major depth in meters. Invalid and non-positive depth
/// samples are ignored. A sampled patch is considered near when its median is
/// below `config.distance_threshold_m`; the function returns as soon as the
/// configured number of near patches is reached. This mirrors the Python
/// observer and is intended for replay/shadow comparison before integration.
pub fn obstacle_detected_in_depth_roi(
    depth_m: &[f32],
    image_width: usize,
    image_height: usize,
    config: ObstacleDetectionConfig,
) -> Result<bool, DepthRoiError> {
    let expected_len = image_width
        .checked_mul(image_height)
        .ok_or(DepthRoiError::ImageDimensionsOverflow)?;
    if depth_m.len() != expected_len {
        return Err(DepthRoiError::DepthBufferLengthMismatch {
            expected: expected_len,
            actual: depth_m.len(),
        });
    }
    if image_width > isize::MAX as usize || image_height > isize::MAX as usize {
        return Err(DepthRoiError::ImageDimensionsOverflow);
    }
    if !config.distance_threshold_m.is_finite()
        || config.distance_threshold_m <= 0.0
        || config.minimum_nearby_sample_count == 0
        || config.sample_step_px == 0
        || !fraction_is_valid(config.roi_x_start_fraction)
        || !fraction_is_valid(config.roi_x_end_fraction)
        || !fraction_is_valid(config.roi_y_start_fraction)
        || !fraction_is_valid(config.roi_y_end_fraction)
        || config.roi_x_start_fraction >= config.roi_x_end_fraction
        || config.roi_y_start_fraction >= config.roi_y_end_fraction
    {
        return Err(DepthRoiError::InvalidObstacleConfig);
    }

    let x_start = (image_width as f32 * config.roi_x_start_fraction) as usize;
    let x_end = (image_width as f32 * config.roi_x_end_fraction) as usize;
    let y_start = (image_height as f32 * config.roi_y_start_fraction) as usize;
    let y_end = (image_height as f32 * config.roi_y_end_fraction) as usize;
    let mut nearby_sample_count = 0;

    for y in (y_start..y_end).step_by(config.sample_step_px) {
        for x in (x_start..x_end).step_by(config.sample_step_px) {
            let patch = valid_patch_depths(
                depth_m,
                image_width,
                image_height,
                x,
                y,
                config.patch_radius_px,
            );
            if median(&patch).is_some_and(|distance| distance < config.distance_threshold_m) {
                nearby_sample_count += 1;
                if nearby_sample_count >= config.minimum_nearby_sample_count {
                    return Ok(true);
                }
            }
        }
    }

    Ok(false)
}

fn fraction_is_valid(value: f32) -> bool {
    value.is_finite() && (0.0..=1.0).contains(&value)
}

fn valid_patch_depths(
    depth_m: &[f32],
    width: usize,
    height: usize,
    center_x: usize,
    center_y: usize,
    radius: usize,
) -> Vec<f32> {
    let x_start = center_x.saturating_sub(radius);
    let x_end = center_x.saturating_add(radius).min(width);
    let y_start = center_y.saturating_sub(radius);
    let y_end = center_y.saturating_add(radius).min(height);
    let capacity = x_end
        .saturating_sub(x_start)
        .saturating_mul(y_end.saturating_sub(y_start));
    let mut values = Vec::with_capacity(capacity);

    for y in y_start..y_end {
        for x in x_start..x_end {
            let value = depth_m[y * width + x];
            if value.is_finite() && value > 0.0 {
                values.push(value);
            }
        }
    }
    values
}

fn median(values: &[f32]) -> Option<f32> {
    if values.is_empty() {
        return None;
    }

    let mut sorted = values.to_vec();
    sorted.sort_by(f32::total_cmp);
    let middle = sorted.len() / 2;
    if sorted.len() % 2 == 0 {
        Some((sorted[middle - 1] + sorted[middle]) / 2.0)
    } else {
        Some(sorted[middle])
    }
}
