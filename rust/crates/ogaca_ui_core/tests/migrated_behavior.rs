use ogaca_ui_core::drive_math::{
    bearing_degrees, calculate_steering, filter_forward_command, find_closest_idx, haversine_m,
    smooth_route,
};
use ogaca_ui_core::safety_gate::SafetyGate;

#[test]
fn gps_distance_and_bearing_match_expected_cardinal_values() {
    let distance = haversine_m(0.0, 0.0, 0.0, 1.0);
    assert!((distance - 111_194.93).abs() < 0.1);
    assert!((bearing_degrees(0.0, 0.0, 1.0, 0.0) - 0.0).abs() < 1.0e-9);
    assert!((bearing_degrees(0.0, 0.0, 0.0, 1.0) - 90.0).abs() < 1.0e-9);
}

#[test]
fn steering_preserves_deadband_and_clamps_large_heading_errors() {
    assert_eq!(
        calculate_steering(0.0, 0.0, 0.0, 0.001, 0.0, 40.0, 90.0, 7.0),
        1301
    );
    assert_eq!(
        calculate_steering(0.0, 0.0, 180.0, 0.001, 0.0, 40.0, 90.0, 7.0),
        1211
    );
}

#[test]
fn closest_waypoint_search_respects_its_requested_window() {
    let points = [(0.0, 0.0), (0.0, 0.001), (0.0, 0.002), (0.0, 0.003)];
    let (index, distance) = find_closest_idx(&points, 0.0, 0.0021, 1, 2);

    assert_eq!(index, 2);
    assert!(distance < 12.0);
}

#[test]
fn route_smoothing_keeps_endpoints_fixed() {
    let route = [(0.0, 0.0), (1.0, 2.0), (0.0, 0.0)];
    let smoothed = smooth_route(&route, 3);

    assert_eq!(smoothed.len(), route.len());
    assert_eq!(smoothed[0], route[0]);
    assert_eq!(smoothed[2], route[2]);
    assert_eq!(smoothed[1], (1.0 / 3.0, 2.0 / 3.0));
}

#[test]
fn forward_command_filter_never_allows_reverse_motion() {
    assert_eq!(filter_forward_command(-0.2, 1.0, 0.5), (0.0, 0.0));
    assert_eq!(filter_forward_command(1.0, 4.0, 0.5), (1.0, 2.0));
}

#[test]
fn safety_gate_requires_confirmation_and_clear_hold() {
    let mut gate = SafetyGate::new(1.5, 0.2, 0.3, 0.5);

    assert!(!gate.update(0.0, true, Some(1.0)));
    assert!(gate.update(0.2, true, Some(1.0)));
    assert!(gate.update(1.0, true, Some(2.0)));
    assert!(gate.update(1.49, true, Some(2.0)));
    assert!(!gate.update(1.5, true, Some(2.0)));
}

#[test]
fn stale_safety_input_fails_closed() {
    let mut gate = SafetyGate::new(1.5, 0.2, 0.3, 0.5);

    assert!(gate.update(0.0, false, None));
    assert!(gate.update(10.0, true, None));
}
