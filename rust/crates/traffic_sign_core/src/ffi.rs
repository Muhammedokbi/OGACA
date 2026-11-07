use crate::{lane_offset, obstacle_detected_in_depth_roi, LaneOffsetConfig, ObstacleDetectionConfig};

/// Calculates lane center offset and confidence from a row-major binary mask.
/// Returns 0 on success, -1 when pointers or dimensions are invalid.
#[no_mangle]
pub unsafe extern "C" fn ogaca_lane_offset_from_mask(
    mask: *const u8,
    image_width: usize,
    image_height: usize,
    band_start_ratio: f64,
    band_end_ratio: f64,
    minimum_line_pixels: usize,
    camera_center_bias_px: f64,
    output_offset: *mut f64,
    output_confidence: *mut f64,
) -> i32 {
    if mask.is_null() || output_offset.is_null() || output_confidence.is_null()
        || image_width.checked_mul(image_height).is_none()
    {
        return -1;
    }
    let pixels = std::slice::from_raw_parts(mask, image_width * image_height);
    match lane_offset(pixels, image_width, image_height, LaneOffsetConfig {
        band_start_ratio,
        band_end_ratio,
        minimum_line_pixels,
        camera_center_bias_px,
    }) {
        Some((offset, confidence)) => {
            *output_offset = offset;
            *output_confidence = confidence;
            0
        }
        None => -1,
    }
}

/// Applies the current VGA depth ROI rule. Returns 0 on success, -1 for an
/// invalid pointer/shape, and -2 when the configured rule rejects its inputs.
#[no_mangle]
pub unsafe extern "C" fn ogaca_obstacle_detected_in_depth_roi(
    depth_m: *const f32,
    image_width: usize,
    image_height: usize,
    output_detected: *mut u8,
) -> i32 {
    if output_detected.is_null()
        || (image_width > 0 && image_height > 0 && depth_m.is_null())
        || image_width.checked_mul(image_height).is_none()
    {
        return -1;
    }
    let sample_count = image_width * image_height;
    let samples = if sample_count == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(depth_m, sample_count)
    };
    match obstacle_detected_in_depth_roi(
        samples,
        image_width,
        image_height,
        ObstacleDetectionConfig::default(),
    ) {
        Ok(detected) => {
            *output_detected = u8::from(detected);
            0
        }
        Err(_) => -2,
    }
}
