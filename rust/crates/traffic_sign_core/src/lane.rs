//! Lane-centering decision from the model's binary lane-line mask.

#[derive(Clone, Copy, Debug)]
pub struct LaneOffsetConfig {
    pub band_start_ratio: f64,
    pub band_end_ratio: f64,
    pub minimum_line_pixels: usize,
    pub camera_center_bias_px: f64,
}

impl Default for LaneOffsetConfig {
    fn default() -> Self {
        Self {
            band_start_ratio: 0.45,
            band_end_ratio: 0.92,
            minimum_line_pixels: 12,
            camera_center_bias_px: 0.0,
        }
    }
}

pub fn lane_offset(mask: &[u8], width: usize, height: usize,
                   config: LaneOffsetConfig) -> Option<(f64, f64)> {
    if width == 0 || height == 0 || width.checked_mul(height)? != mask.len()
        || !config.band_start_ratio.is_finite() || !config.band_end_ratio.is_finite()
        || config.band_start_ratio < 0.0 || config.band_end_ratio > 1.0
        || config.band_start_ratio >= config.band_end_ratio
        || !config.camera_center_bias_px.is_finite() {
        return None;
    }
    let y0 = (height as f64 * config.band_start_ratio) as usize;
    let y1 = (height as f64 * config.band_end_ratio) as usize;
    let middle = width / 2;
    if y0 >= y1 || y1 > height || middle == 0 { return None; }

    let mut left_count = 0usize;
    let mut right_count = 0usize;
    let mut left_nearest = None;
    let mut right_nearest = None;
    for y in y0..y1 {
        let row = &mask[y * width..(y + 1) * width];
        for (x, &value) in row[..middle].iter().enumerate() {
            if value != 0 {
                left_count += 1;
                left_nearest = Some(left_nearest.map_or(x, |previous: usize| previous.max(x)));
            }
        }
        for (relative_x, &value) in row[middle..].iter().enumerate() {
            if value != 0 {
                right_count += 1;
                let x = relative_x + middle;
                right_nearest = Some(right_nearest.map_or(x, |previous: usize| previous.min(x)));
            }
        }
    }

    let has_left = left_count >= config.minimum_line_pixels;
    let has_right = right_count >= config.minimum_line_pixels;
    if !has_left && !has_right { return Some((0.0, 0.0)); }
    let center = match (has_left, has_right) {
        (true, true) => (left_nearest? as f64 + right_nearest? as f64) / 2.0,
        (true, false) => left_nearest? as f64,
        (false, true) => right_nearest? as f64,
        (false, false) => unreachable!(),
    };
    let confidence = if has_left && has_right { 1.0 } else { 0.15 };
    let image_center = width as f64 / 2.0;
    let offset = ((center - (image_center + config.camera_center_bias_px)) / image_center)
        .clamp(-1.0, 1.0);
    Some((offset, confidence))
}
