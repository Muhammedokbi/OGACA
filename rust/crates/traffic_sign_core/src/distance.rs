use std::fmt;

/// Measures a detection's center region from a row-major depth image.
///
/// Coordinates are pixel coordinates in the same image space as `depth_m`;
/// depth values are meters. The region radius follows the current Python
/// implementation: one sixth of the smaller box dimension, with a 3-pixel
/// minimum. Non-finite and non-positive depth samples are ignored. An empty
/// valid region returns `Ok(None)`.
pub fn median_distance_from_depth_roi(
    depth_m: &[f32],
    image_width: usize,
    image_height: usize,
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
) -> Result<Option<f32>, DepthRoiError> {
    let expected_len = image_width
        .checked_mul(image_height)
        .ok_or(DepthRoiError::ImageDimensionsOverflow)?;
    if depth_m.len() != expected_len {
        return Err(DepthRoiError::DepthBufferLengthMismatch {
            expected: expected_len,
            actual: depth_m.len(),
        });
    }
    if [x1, y1, x2, y2].iter().any(|coordinate| !coordinate.is_finite()) {
        return Err(DepthRoiError::NonFiniteBoxCoordinate);
    }

    let center_x_value = (x1 + x2) / 2.0;
    let center_y_value = (y1 + y2) / 2.0;
    let radius_value = ((x2 - x1).min(y2 - y1) / 6.0).trunc().max(3.0);
    if !center_x_value.is_finite() || !center_y_value.is_finite() || !radius_value.is_finite() {
        return Err(DepthRoiError::NonFiniteBoxGeometry);
    }

    let center_x = center_x_value.trunc() as isize;
    let center_y = center_y_value.trunc() as isize;
    let radius = radius_value as isize;
    let width = image_width.min(isize::MAX as usize) as isize;
    let height = image_height.min(isize::MAX as usize) as isize;

    let y_start = center_y.saturating_sub(radius).max(0).min(height) as usize;
    let y_end = center_y.saturating_add(radius).max(0).min(height) as usize;
    let x_start = center_x.saturating_sub(radius).max(0).min(width) as usize;
    let x_end = center_x.saturating_add(radius).max(0).min(width) as usize;
    if x_start >= x_end || y_start >= y_end {
        return Ok(None);
    }

    let mut valid_depths = Vec::with_capacity((x_end - x_start) * (y_end - y_start));
    for row in y_start..y_end {
        let row_start = row * image_width;
        for column in x_start..x_end {
            let value = depth_m[row_start + column];
            if value.is_finite() && value > 0.0 {
                valid_depths.push(value);
            }
        }
    }

    if valid_depths.is_empty() {
        return Ok(None);
    }

    valid_depths.sort_by(f32::total_cmp);
    let middle = valid_depths.len() / 2;
    let median = if valid_depths.len() % 2 == 0 {
        (valid_depths[middle - 1] + valid_depths[middle]) / 2.0
    } else {
        valid_depths[middle]
    };
    Ok(Some(median))
}

#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DepthRoiError {
    ImageDimensionsOverflow,
    DepthBufferLengthMismatch { expected: usize, actual: usize },
    NonFiniteBoxCoordinate,
    NonFiniteBoxGeometry,
    InvalidObstacleConfig,
}

impl fmt::Display for DepthRoiError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ImageDimensionsOverflow => write!(formatter, "depth image dimensions overflow"),
            Self::DepthBufferLengthMismatch { expected, actual } => write!(
                formatter,
                "depth buffer length mismatch: expected {expected} samples, got {actual}"
            ),
            Self::NonFiniteBoxCoordinate => write!(formatter, "bounding box contains a non-finite coordinate"),
            Self::NonFiniteBoxGeometry => write!(formatter, "bounding box center or ROI radius is non-finite"),
            Self::InvalidObstacleConfig => write!(formatter, "obstacle detection configuration is invalid"),
        }
    }
}

impl std::error::Error for DepthRoiError {}
