//! GPS mission decisions shared by the Rust core and the temporary ROS adapter.

use crate::route_planner::GpsPoint;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u32)]
pub enum HeadingSource { Initial = 0, Position = 1, LastKnown = 2 }

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u32)]
pub enum GpsSpeedEvent { Unchanged = 0, StoppedForStaleGps = 1, ResumedAfterGps = 2 }

/// Select the actuator speed command from the accepted GPS state and mission direction.
pub fn gps_speed_decision(
    accepted: bool, seconds_since_good_fix: f64, stale_after_s: f64,
    current_speed: i32, forward_speed: i32, reverse_speed: i32,
    stop_speed: i32, reversing: bool,
) -> (i32, GpsSpeedEvent) {
    if accepted {
        let desired = if reversing { reverse_speed } else { forward_speed };
        let event = if current_speed == desired {
            GpsSpeedEvent::Unchanged
        } else {
            GpsSpeedEvent::ResumedAfterGps
        };
        (desired, event)
    } else if seconds_since_good_fix > stale_after_s && current_speed != stop_speed {
        (stop_speed, GpsSpeedEvent::StoppedForStaleGps)
    } else {
        (current_speed, GpsSpeedEvent::Unchanged)
    }
}

/// Route completion state: 0 continues, 1 ends an escape route, 2 ends mission.
pub fn route_completion_status(
    escape_route: bool, index: usize, last_index: usize,
    finish_distance_m: f64, finish_threshold_m: f64,
) -> u32 {
    let escape_end_index = last_index.saturating_sub(9);
    if escape_route && index >= escape_end_index {
        1
    } else if !escape_route && index >= last_index.saturating_sub(2)
        && finish_distance_m < finish_threshold_m
    {
        2
    } else {
        0
    }
}

pub struct HeadingEstimator {
    starting_heading: Option<f64>,
    minimum_movement_m: f64,
    reference: Option<GpsPoint>,
    filtered_heading: Option<f64>,
}

impl HeadingEstimator {
    pub fn new(starting_heading: Option<f64>, minimum_movement_m: f64) -> Self {
        Self { starting_heading, minimum_movement_m: minimum_movement_m.max(0.0), reference: None, filtered_heading: None }
    }

    /// Mirrors the GPS controller's position-derived heading source selection
    /// and its existing circular smoothing behavior.
    pub fn update(&mut self, current: GpsPoint, alpha: f64) -> (Option<f64>, HeadingSource) {
        let (source_heading, source) = match self.reference {
            None => {
                self.reference = Some(current);
                (self.starting_heading, HeadingSource::Initial)
            }
            Some(reference) if crate::drive_math::haversine_m(
                reference.latitude_deg, reference.longitude_deg,
                current.latitude_deg, current.longitude_deg,
            ) >= self.minimum_movement_m => {
                self.reference = Some(current);
                (Some(crate::drive_math::bearing_degrees(
                    reference.latitude_deg, reference.longitude_deg,
                    current.latitude_deg, current.longitude_deg,
                )), HeadingSource::Position)
            }
            Some(_) if self.filtered_heading.is_some() => (None, HeadingSource::LastKnown),
            Some(_) => (self.starting_heading, HeadingSource::Initial),
        };
        self.filtered_heading = crate::gps_filter::smooth_heading(self.filtered_heading, source_heading, alpha);
        (self.filtered_heading, source)
    }
}

/// Reads the GPS route CSV formats consumed by the vehicle controller.
/// Malformed rows and the conventional zero-coordinate placeholders are skipped.
pub fn read_waypoints_csv(contents: &str) -> Vec<(f64, f64, f64)> {
    let header = contents.lines().next().unwrap_or_default();
    let delimiter = if header.matches('\t').count() > header.matches(',').count() { '\t' } else { ',' };
    contents.lines().skip(1).filter_map(|line| {
        let fields = line.split(delimiter).map(str::trim).collect::<Vec<_>>();
        let (latitude, longitude, heading) = if fields.len() >= 5 {
            (fields.get(1)?.parse::<f64>().ok()?, fields.get(2)?.parse::<f64>().ok()?, fields.get(4)?.parse::<f64>().ok()?)
        } else {
            (fields.first()?.parse::<f64>().ok()?, fields.get(1)?.parse::<f64>().ok()?, 0.0)
        };
        if latitude.abs() < 1.0 || longitude.abs() < 1.0 { return None; }
        Some((latitude, longitude, heading))
    }).collect()
}

/// The operator may suppress range-only stops during a Nav2 escape or after a
/// mission disable point. Any non-range reason remains an unconditional stop.
pub fn stop_required(stop_active: bool, reason: &str, nav2_maneuver: bool, distance_disabled: bool) -> bool {
    if !stop_active || !(nav2_maneuver || distance_disabled) {
        return stop_active;
    }
    let reasons = reason.split(',').filter(|reason| !reason.is_empty()).collect::<Vec<_>>();
    if reasons.is_empty() {
        return true;
    }
    !reasons.iter().all(|reason| reason.starts_with("mesafe<"))
}

/// Returns the first unvisited mission point inside the trigger radius.
/// Input order is preserved so overlapping actions retain their CSV order.
pub fn first_reached_point(points: &[GpsPoint], visited: &[bool], current: GpsPoint, radius_m: f64) -> Option<usize> {
    if !radius_m.is_finite() || radius_m < 0.0 {
        return None;
    }
    points.iter().enumerate().find_map(|(index, point)| {
        if visited.get(index).copied().unwrap_or(false) {
            return None;
        }
        (crate::drive_math::haversine_m(
            current.latitude_deg, current.longitude_deg,
            point.latitude_deg, point.longitude_deg,
        ) <= radius_m).then_some(index)
    })
}
