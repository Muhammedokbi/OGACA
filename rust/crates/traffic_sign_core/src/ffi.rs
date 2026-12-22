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
    ogaca_obstacle_detected_in_depth_roi_threshold(
        depth_m, image_width, image_height,
        ObstacleDetectionConfig::default().distance_threshold_m, output_detected,
    )
}

/// Aynı kural, durma mesafesi çağırandan (araç ekranı Ayarlar → OGACA_ZED_DURMA_M).
///
/// # Safety
/// `depth_m`, `image_width * image_height` float okunabilir olmalı; `output_detected` yazılabilir.
#[no_mangle]
pub unsafe extern "C" fn ogaca_obstacle_detected_in_depth_roi_threshold(
    depth_m: *const f32,
    image_width: usize,
    image_height: usize,
    distance_threshold_m: f32,
    output_detected: *mut u8,
) -> i32 {
    if output_detected.is_null()
        || (image_width > 0 && image_height > 0 && depth_m.is_null())
        || image_width.checked_mul(image_height).is_none()
        || !distance_threshold_m.is_finite()
        || distance_threshold_m <= 0.0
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
        ObstacleDetectionConfig { distance_threshold_m, ..ObstacleDetectionConfig::default() },
    ) {
        Ok(detected) => {
            *output_detected = u8::from(detected);
            0
        }
        Err(_) => -2,
    }
}

#[cfg(test)]
mod esik_testleri {
    use super::*;

    #[test]
    fn durma_mesafesi_cagirandan_gelir() {
        // 2 m uzakta düz bir engel: 1,5 m eşikte yok, 2,5 m eşikte var
        let (w, h) = (320usize, 240usize);
        let derinlik = vec![2.0f32; w * h];
        let mut var = 9u8;
        unsafe {
            assert_eq!(ogaca_obstacle_detected_in_depth_roi_threshold(derinlik.as_ptr(), w, h, 1.5, &mut var), 0);
            assert_eq!(var, 0);
            assert_eq!(ogaca_obstacle_detected_in_depth_roi_threshold(derinlik.as_ptr(), w, h, 2.5, &mut var), 0);
            assert_eq!(var, 1);
            assert_eq!(ogaca_obstacle_detected_in_depth_roi(derinlik.as_ptr(), w, h, &mut var), 0);
            assert_eq!(var, 0, "varsayılan eşik 1,5 m");
            assert_eq!(ogaca_obstacle_detected_in_depth_roi_threshold(derinlik.as_ptr(), w, h, -1.0, &mut var), -1);
        }
    }
}
