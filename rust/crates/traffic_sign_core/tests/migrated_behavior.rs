use traffic_sign_core::{
    lane_offset, median_distance_from_depth_roi, obstacle_detected_in_depth_roi, ClassMap,
    Detection, LaneOffsetConfig, ObstacleDetectionConfig,
};

#[test]
fn detections_validate_class_and_confidence() {
    let classes = ClassMap::new(["stop", "yield"]).unwrap();
    let detection = Detection::new(1, 0.75, &classes).unwrap();

    assert_eq!(detection.class_name(&classes), Some("yield"));
    assert!(Detection::new(2, 0.75, &classes).is_err());
    assert!(Detection::new(0, f32::NAN, &classes).is_err());
}

#[test]
fn depth_roi_ignores_invalid_samples_and_returns_median_distance() {
    let depth = [1.0, f32::NAN, 3.0, 0.0];
    let median = median_distance_from_depth_roi(&depth, 2, 2, 0.0, 0.0, 2.0, 2.0).unwrap();

    assert_eq!(median, Some(2.0));
}

#[test]
fn obstacle_rule_uses_minimum_near_sample_count() {
    let depth = vec![1.0; 100 * 100];

    assert!(obstacle_detected_in_depth_roi(
        &depth,
        100,
        100,
        ObstacleDetectionConfig::default()
    )
    .unwrap());
}

#[test]
fn lane_offset_uses_both_detected_lane_boundaries() {
    let mut mask = vec![0; 100 * 100];
    for y in 45..92 {
        mask[y * 100 + 30] = 1;
        mask[y * 100 + 70] = 1;
    }

    let (offset, confidence) =
        lane_offset(&mask, 100, 100, LaneOffsetConfig::default()).unwrap();

    assert!(offset.abs() < f64::EPSILON);
    assert_eq!(confidence, 1.0);
}
