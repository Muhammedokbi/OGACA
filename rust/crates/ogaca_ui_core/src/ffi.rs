use std::slice;
use std::ffi::CStr;

use crate::{densify_route, distance_m, GpsPoint, RouteGraph};

#[no_mangle]
pub unsafe extern "C" fn ogaca_quaternion_to_compass_degrees(
    x: f64, y: f64, z: f64, w: f64, output_heading_deg: *mut f64,
) -> i32 {
    if output_heading_deg.is_null() || !x.is_finite() || !y.is_finite()
        || !z.is_finite() || !w.is_finite()
    {
        return ERROR_INVALID_ARGUMENT;
    }
    *output_heading_deg = crate::drive_math::quaternion_to_compass_degrees(x, y, z, w);
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_enu_velocity_to_speed_course(
    east_mps: f64, north_mps: f64, minimum_course_speed_mps: f64,
    output_speed_mps: *mut f64, output_course_deg: *mut f64,
    output_has_course: *mut bool,
) -> i32 {
    if output_speed_mps.is_null() || output_course_deg.is_null()
        || output_has_course.is_null() || !east_mps.is_finite()
        || !north_mps.is_finite() || !minimum_course_speed_mps.is_finite()
        || minimum_course_speed_mps < 0.0
    {
        return ERROR_INVALID_ARGUMENT;
    }
    let (speed, course) = crate::drive_math::enu_velocity_to_speed_course(
        east_mps, north_mps, minimum_course_speed_mps,
    );
    *output_speed_mps = speed;
    *output_has_course = course.is_some();
    *output_course_deg = course.unwrap_or(0.0);
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_classify_odometry_anomaly(
    previous_x: f64, previous_y: f64, previous_heading_deg: f64,
    previous_time_s: f64, has_previous_heading: bool,
    x: f64, y: f64, heading_deg: f64, time_s: f64,
    maximum_yaw_rate_deg_s: f64, restart_distance_before_m: f64,
    restart_distance_after_m: f64, output_anomaly: *mut u32,
) -> i32 {
    if output_anomaly.is_null()
        || !previous_x.is_finite() || !previous_y.is_finite()
        || !previous_heading_deg.is_finite() || !previous_time_s.is_finite()
        || !x.is_finite() || !y.is_finite() || !heading_deg.is_finite()
        || !time_s.is_finite() || !maximum_yaw_rate_deg_s.is_finite()
        || maximum_yaw_rate_deg_s <= 0.0
        || !restart_distance_before_m.is_finite()
        || restart_distance_before_m < 0.0
        || !restart_distance_after_m.is_finite()
        || restart_distance_after_m < 0.0
    {
        return ERROR_INVALID_ARGUMENT;
    }
    *output_anomaly = crate::drive_math::classify_odometry_anomaly(
        previous_x, previous_y, previous_heading_deg, previous_time_s,
        has_previous_heading, x, y, heading_deg, time_s,
        maximum_yaw_rate_deg_s, restart_distance_before_m,
        restart_distance_after_m,
    );
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_map_latlon_to_pixel(
    lat: f64, lon: f64, lat_min: f64, lat_max: f64, lon_min: f64,
    lon_max: f64, image_width: i32, image_height: i32, margin: i32,
    output_xy: *mut i32,
) -> i32 {
    if output_xy.is_null() || !lat.is_finite() || !lon.is_finite()
        || !lat_min.is_finite() || !lat_max.is_finite()
        || !lon_min.is_finite() || !lon_max.is_finite()
        || image_width <= 0 || image_height <= 0 || margin < 0
        || image_width <= 2 * margin || image_height <= 2 * margin
    {
        return ERROR_INVALID_ARGUMENT;
    }
    let (x, y) = crate::drive_math::map_latlon_to_pixel(
        lat, lon, lat_min, lat_max, lon_min, lon_max,
        image_width, image_height, margin,
    );
    *output_xy = x;
    *output_xy.add(1) = y;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_heading_pixel_endpoint(
    x: i32, y: i32, heading_deg: f64, length: f64, output_xy: *mut i32,
) -> i32 {
    if output_xy.is_null() || !heading_deg.is_finite() || !length.is_finite() || length < 0.0 {
        return ERROR_INVALID_ARGUMENT;
    }
    let (end_x, end_y) = crate::drive_math::heading_pixel_endpoint(x, y, heading_deg, length);
    *output_xy = end_x;
    *output_xy.add(1) = end_y;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_mix_lane_steering(
    gps_steering: f64, lane_active: bool, lane_offset_px: f64,
    lane_weight: f64, lane_correction_max_px: f64,
    output_steering: *mut f64, output_pwm: *mut i32,
) -> i32 {
    if output_steering.is_null() || output_pwm.is_null()
        || !gps_steering.is_finite() || !lane_offset_px.is_finite()
        || !lane_weight.is_finite() || !(0.0..=1.0).contains(&lane_weight)
        || !lane_correction_max_px.is_finite() || lane_correction_max_px < 0.0
    {
        return ERROR_INVALID_ARGUMENT;
    }
    let (steering, pwm) = crate::drive_math::mix_lane_steering(
        gps_steering, lane_active, lane_offset_px, lane_weight,
        lane_correction_max_px,
    );
    *output_steering = steering;
    *output_pwm = pwm;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_route_follow_step(
    coordinates: *const f64, point_count: usize, latitude: f64, longitude: f64,
    start_index: usize, search_window: usize, lookahead_m: f64,
    straight_lookahead_m: f64, straight_threshold_deg: f64,
    output_index: *mut usize, output_cross_track_m: *mut f64,
    output_target_index: *mut usize, output_target_distance_m: *mut f64,
    output_straight: *mut bool, output_finish_distance_m: *mut f64,
) -> i32 {
    if coordinates.is_null() || point_count == 0 || !latitude.is_finite()
        || !longitude.is_finite() || !lookahead_m.is_finite() || lookahead_m < 0.0
        || !straight_lookahead_m.is_finite() || straight_lookahead_m < 0.0
        || !straight_threshold_deg.is_finite() || output_index.is_null()
        || output_cross_track_m.is_null() || output_target_index.is_null()
        || output_target_distance_m.is_null() || output_straight.is_null()
        || output_finish_distance_m.is_null()
    {
        return ERROR_INVALID_ARGUMENT;
    }
    let points = slice::from_raw_parts(coordinates, point_count * 2)
        .chunks_exact(2).map(|xy| (xy[0], xy[1])).collect::<Vec<_>>();
    if points.iter().any(|(lat, lon)| !lat.is_finite() || !lon.is_finite()) {
        return ERROR_INVALID_ARGUMENT;
    }
    let (index, cross_track, target, target_distance, straight, finish_distance) =
        crate::drive_math::route_follow_step(
            &points, latitude, longitude, start_index, search_window, lookahead_m,
            straight_lookahead_m, straight_threshold_deg,
        );
    *output_index = index;
    *output_cross_track_m = cross_track;
    *output_target_index = target;
    *output_target_distance_m = target_distance;
    *output_straight = straight;
    *output_finish_distance_m = finish_distance;
    0
}

pub struct HeadingEstimatorHandle(crate::mission::HeadingEstimator);

pub struct StopBroadcasterHandle(crate::stop_reasons::StopBroadcaster);

pub struct TableEventFilterHandle(crate::table_events::TableEventFilter);
pub struct TableListenerHandle {
    listener: crate::table_events::TableListener,
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_table_listener_start(host: *const std::ffi::c_char,
    port: u16, allowed_names: *const std::ffi::c_char, silence_s: f64,
    output_error: *mut i32) -> *mut TableListenerHandle {
    if !output_error.is_null() { *output_error = 0; }
    if host.is_null() || !silence_s.is_finite() || silence_s < 0.0 {
        if !output_error.is_null() { *output_error = ERROR_INVALID_ARGUMENT; }
        return std::ptr::null_mut();
    }
    let host = CStr::from_ptr(host).to_string_lossy();
    let allowed = if allowed_names.is_null() { None } else {
        let encoded = CStr::from_ptr(allowed_names).to_string_lossy();
        let names = encoded.split('\n').filter(|name| !name.is_empty()).map(str::to_owned).collect::<Vec<_>>();
        if names.is_empty() { None } else { Some(names) }
    };
    match crate::table_events::TableListener::bind(&host, port, allowed, silence_s) {
        Ok(listener) => Box::into_raw(Box::new(TableListenerHandle { listener })),
        Err(error) => {
            if !output_error.is_null() { *output_error = error.raw_os_error().unwrap_or(-1); }
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_table_listener_take(handle: *const TableListenerHandle,
    output_has_event: *mut bool, output_name: *mut std::ffi::c_char,
    output_capacity: usize, output_timestamp_s: *mut f64) -> i32 {
    if handle.is_null() || output_has_event.is_null() || output_name.is_null() || output_timestamp_s.is_null() {
        return ERROR_INVALID_ARGUMENT;
    }
    match (&*handle).listener.take() {
        Some(event) => {
            *output_has_event = true;
            *output_timestamp_s = event.timestamp_s;
            write_c_string(&event.name, output_name, output_capacity)
        }
        None => {
            *output_has_event = false;
            *output_timestamp_s = 0.0;
            write_c_string("", output_name, output_capacity)
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_table_listener_stop(handle: *mut TableListenerHandle) {
    if !handle.is_null() { drop(Box::from_raw(handle)); }
}

pub struct StatusServerHandle(crate::status_channel::StatusServer);

#[no_mangle]
pub unsafe extern "C" fn ogaca_status_server_start(host: *const std::ffi::c_char,
    port: u16, stale_after_s: f64, output_error: *mut i32) -> *mut StatusServerHandle {
    if !output_error.is_null() { *output_error = 0; }
    if host.is_null() || !stale_after_s.is_finite() || stale_after_s < 0.0 {
        if !output_error.is_null() { *output_error = ERROR_INVALID_ARGUMENT; }
        return std::ptr::null_mut();
    }
    let host = CStr::from_ptr(host).to_string_lossy();
    match crate::status_channel::StatusServer::bind(&host, port, stale_after_s) {
        Ok(server) => Box::into_raw(Box::new(StatusServerHandle(server))),
        Err(error) => {
            if !output_error.is_null() { *output_error = error.raw_os_error().unwrap_or(-1); }
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_status_server_current(handle: *const StatusServerHandle,
    output_stop: *mut bool, output_reason: *mut std::ffi::c_char, output_capacity: usize) -> i32 {
    if handle.is_null() || output_stop.is_null() || output_reason.is_null() { return ERROR_INVALID_ARGUMENT; }
    let (stop, reason) = (&*handle).0.current();
    *output_stop = stop;
    write_c_string(reason.as_deref().unwrap_or(""), output_reason, output_capacity)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_status_server_stop(handle: *mut StatusServerHandle) {
    if !handle.is_null() { drop(Box::from_raw(handle)); }
}

#[no_mangle]
pub extern "C" fn ogaca_table_event_filter_create() -> *mut TableEventFilterHandle {
    Box::into_raw(Box::new(TableEventFilterHandle(crate::table_events::TableEventFilter::default())))
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_table_event_filter_free(handle: *mut TableEventFilterHandle) {
    if !handle.is_null() { drop(Box::from_raw(handle)); }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_table_event_filter_observe(handle: *mut TableEventFilterHandle,
    name: *const std::ffi::c_char, now: f64, silence_threshold_s: f64) -> bool {
    if handle.is_null() || name.is_null() { return false; }
    let name = CStr::from_ptr(name).to_string_lossy();
    (*handle).0.observe(&name, now, silence_threshold_s)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_table_event_filter_consume(handle: *mut TableEventFilterHandle) {
    if !handle.is_null() { (*handle).0.consume(); }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_stop_broadcaster_start(
    host: *const std::ffi::c_char,
    port: u16,
    retry_s: f64,
    heartbeat_s: f64,
    output_error: *mut i32,
) -> *mut StopBroadcasterHandle {
    if !output_error.is_null() {
        *output_error = 0;
    }
    if host.is_null()
        || !retry_s.is_finite()
        || retry_s <= 0.0
        || !heartbeat_s.is_finite()
        || heartbeat_s <= 0.0
        || heartbeat_s > 86_400.0
    {
        if !output_error.is_null() {
            *output_error = ERROR_INVALID_ARGUMENT;
        }
        return std::ptr::null_mut();
    }
    let host = CStr::from_ptr(host).to_string_lossy().into_owned();
    match crate::stop_reasons::StopBroadcaster::new(host, port, retry_s, heartbeat_s) {
        Ok(broadcaster) => Box::into_raw(Box::new(StopBroadcasterHandle(broadcaster))),
        Err(_) => {
            if !output_error.is_null() {
                *output_error = ERROR_INVALID_ARGUMENT;
            }
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_stop_broadcaster_set(
    handle: *const StopBroadcasterHandle,
    reason: *const std::ffi::c_char,
    active: bool,
    output_transition: *mut u32,
    output_joined: *mut std::ffi::c_char,
    output_capacity: usize,
) -> i32 {
    if handle.is_null()
        || reason.is_null()
        || output_transition.is_null()
        || output_joined.is_null()
    {
        return ERROR_INVALID_ARGUMENT;
    }
    let reason = CStr::from_ptr(reason).to_string_lossy();
    let (transition, joined) = (&*handle).0.set(&reason, active);
    *output_transition = transition;
    write_c_string(&joined, output_joined, output_capacity)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_stop_broadcaster_stop(handle: *mut StopBroadcasterHandle) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

unsafe fn write_c_string(value: &str, output: *mut std::ffi::c_char, capacity: usize) -> i32 {
    let bytes = value.as_bytes();
    if capacity <= bytes.len() { return OUTPUT_BUFFER_TOO_SMALL; }
    std::ptr::copy_nonoverlapping(bytes.as_ptr(), output.cast::<u8>(), bytes.len());
    *output.add(bytes.len()) = 0;
    0
}

#[no_mangle]
pub extern "C" fn ogaca_heading_estimator_create(starting_heading: f64, minimum_movement_m: f64) -> *mut HeadingEstimatorHandle {
    let starting_heading = starting_heading.is_finite().then_some(starting_heading);
    Box::into_raw(Box::new(HeadingEstimatorHandle(crate::mission::HeadingEstimator::new(starting_heading, minimum_movement_m))))
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_heading_estimator_free(handle: *mut HeadingEstimatorHandle) {
    if !handle.is_null() { drop(Box::from_raw(handle)); }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_heading_estimator_update(handle: *mut HeadingEstimatorHandle,
    latitude: f64, longitude: f64, alpha: f64, output_heading: *mut f64, output_source: *mut u32) -> i32 {
    if handle.is_null() || output_heading.is_null() || output_source.is_null() || !alpha.is_finite() {
        return ERROR_INVALID_ARGUMENT;
    }
    let Ok(current) = GpsPoint::new(latitude, longitude) else { return ERROR_INVALID_ARGUMENT; };
    let (heading, source) = (*handle).0.update(current, alpha);
    *output_heading = heading.unwrap_or(f64::NAN);
    *output_source = source as u32;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_mission_stop_required(stop_active: bool, reason: *const std::ffi::c_char,
    nav2_maneuver: bool, distance_disabled: bool) -> bool {
    if reason.is_null() { return stop_active; }
    let reason = CStr::from_ptr(reason).to_string_lossy();
    crate::mission::stop_required(stop_active, &reason, nav2_maneuver, distance_disabled)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_mission_first_reached_point(coordinates: *const f64, visited: *const u8,
    point_count: usize, current_latitude: f64, current_longitude: f64, radius_m: f64) -> i64 {
    if point_count == 0 || coordinates.is_null() || visited.is_null() { return -1; }
    let values = slice::from_raw_parts(coordinates, point_count.saturating_mul(2));
    let visited = if point_count == 0 { &[] } else { slice::from_raw_parts(visited, point_count) };
    let Ok(current) = GpsPoint::new(current_latitude, current_longitude) else { return -1; };
    let mut points = Vec::with_capacity(point_count);
    for pair in values.chunks_exact(2) {
        let Ok(point) = GpsPoint::new(pair[0], pair[1]) else { return -1; };
        points.push(point);
    }
    let visited = visited.iter().map(|value| *value != 0).collect::<Vec<_>>();
    crate::mission::first_reached_point(&points, &visited, current, radius_m)
        .map_or(-1, |index| index as i64)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_read_waypoints_csv(path: *const std::ffi::c_char,
    output: *mut f64, output_capacity_points: usize, output_point_count: *mut usize) -> i32 {
    if path.is_null() || output_point_count.is_null() { return ERROR_INVALID_ARGUMENT; }
    let path = CStr::from_ptr(path).to_string_lossy();
    let Ok(contents) = std::fs::read_to_string(path.as_ref()) else { return -3; };
    let points = crate::mission::read_waypoints_csv(&contents);
    *output_point_count = points.len();
    if output_capacity_points < points.len() || (!points.is_empty() && output.is_null()) {
        return OUTPUT_BUFFER_TOO_SMALL;
    }
    for (index, (latitude, longitude, heading)) in points.iter().enumerate() {
        *output.add(index * 3) = *latitude;
        *output.add(index * 3 + 1) = *longitude;
        *output.add(index * 3 + 2) = *heading;
    }
    0
}

pub struct AvoidanceControllerHandle(pub(crate) crate::auto_avoidance::AvoidanceController);

#[no_mangle]
pub extern "C" fn ogaca_avoidance_controller_create(now: f64, trigger_confirm: f64,
    stop_before_nav: f64, blocked_retry: f64, navigate_timeout: f64) -> *mut AvoidanceControllerHandle {
    Box::into_raw(Box::new(AvoidanceControllerHandle(crate::auto_avoidance::AvoidanceController::new(
        now, trigger_confirm, stop_before_nav, blocked_retry, navigate_timeout))))
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_avoidance_controller_free(handle: *mut AvoidanceControllerHandle) {
    if !handle.is_null() { drop(Box::from_raw(handle)); }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_avoidance_controller_set_state(handle: *mut AvoidanceControllerHandle,
    state: u32, now: f64, cooldown_until: f64) -> i32 {
    if handle.is_null() { return ERROR_INVALID_ARGUMENT; }
    let state = match state {
        0 => crate::auto_avoidance::AvoidanceState::Normal,
        1 => crate::auto_avoidance::AvoidanceState::Stopping,
        2 => crate::auto_avoidance::AvoidanceState::Planning,
        3 => crate::auto_avoidance::AvoidanceState::Navigating,
        4 => crate::auto_avoidance::AvoidanceState::Blocked,
        5 => crate::auto_avoidance::AvoidanceState::Cooldown,
        _ => return ERROR_INVALID_ARGUMENT,
    };
    (*handle).0.set_state(state, now, cooldown_until);
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_avoidance_controller_tick(handle: *mut AvoidanceControllerHandle,
    now: f64, sensors_fresh: bool, nav2_ready: bool, collision: bool,
    compute_in_flight: bool, has_nav_started: bool, nav_started_at: f64, output_action: *mut u32) -> i32 {
    if handle.is_null() || output_action.is_null() { return ERROR_INVALID_ARGUMENT; }
    let started = if has_nav_started { Some(nav_started_at) } else { None };
    *output_action = (*handle).0.tick(now, sensors_fresh, nav2_ready, collision,
        compute_in_flight, started) as u32;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_avoidance_passed_obstacle(trigger: *const f64,
    current: *const f64, obstacle_forward: f64, minimum_progress: f64,
    pass_margin: f64, heading_tolerance: f64, corridor_clear: bool,
    output_passed: *mut bool, output_progress: *mut f64) -> i32 {
    if trigger.is_null() || current.is_null() || output_passed.is_null() || output_progress.is_null() {
        return ERROR_INVALID_ARGUMENT;
    }
    let trigger = std::slice::from_raw_parts(trigger, 3);
    let current = std::slice::from_raw_parts(current, 3);
    let result = crate::auto_avoidance::passed_obstacle(
        (trigger[0], trigger[1], trigger[2]), (current[0], current[1], current[2]),
        obstacle_forward, minimum_progress, pass_margin, heading_tolerance, corridor_clear);
    *output_passed = result.0;
    *output_progress = result.1;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_lla_to_enu(latitude: f64, longitude: f64, altitude: f64,
    origin_lla: *const f64, output_enu: *mut f64) -> i32 {
    if origin_lla.is_null() || output_enu.is_null() { return ERROR_INVALID_ARGUMENT; }
    let origin = std::slice::from_raw_parts(origin_lla, 3);
    if !latitude.is_finite() || !longitude.is_finite() || !altitude.is_finite()
        || origin.iter().any(|v| !v.is_finite()) { return ERROR_INVALID_ARGUMENT; }
    let result = crate::geodesy::lla_to_enu(latitude, longitude, altitude,
        (origin[0], origin[1], origin[2]));
    *output_enu = result.0;
    *output_enu.add(1) = result.1;
    *output_enu.add(2) = result.2;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_path_length_xy(points_xy: *const f64, count: usize, output_length: *mut f64) -> i32 {
    if points_xy.is_null() || output_length.is_null() || count == 0 { return ERROR_INVALID_ARGUMENT; }
    let values = std::slice::from_raw_parts(points_xy, count * 2);
    let points: Vec<_> = values.chunks_exact(2).map(|p| (p[0], p[1])).collect();
    *output_length = crate::stable_route::polyline_length(&points);
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_plans_equivalent_xy(a_xy: *const f64, a_count: usize,
    b_xy: *const f64, b_count: usize, samples: usize, shape_tolerance: f64,
    endpoint_tolerance: f64, length_tolerance: f64, output_equivalent: *mut bool) -> i32 {
    if a_xy.is_null() || b_xy.is_null() || output_equivalent.is_null() || samples == 0 || a_count < 2 || b_count < 2 {
        return ERROR_INVALID_ARGUMENT;
    }
    let a: Vec<_> = std::slice::from_raw_parts(a_xy, a_count * 2).chunks_exact(2).map(|p| (p[0],p[1])).collect();
    let b: Vec<_> = std::slice::from_raw_parts(b_xy, b_count * 2).chunks_exact(2).map(|p| (p[0],p[1])).collect();
    *output_equivalent = crate::stable_route::plans_equivalent(&a, &b, samples,
        shape_tolerance, endpoint_tolerance, length_tolerance);
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_path_min_forward_excursion(poses: *const f64, count: usize, output: *mut f64) -> i32 {
    if poses.is_null() || output.is_null() || count == 0 { return ERROR_INVALID_ARGUMENT; }
    let values=std::slice::from_raw_parts(poses,count*6);
    let tuples: Vec<_>=values.chunks_exact(6).map(|p|(p[0],p[1],p[2],p[3],p[4],p[5])).collect();
    *output=crate::stable_route::path_min_forward_excursion(&tuples); 0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_classify_escape_side(poses: *const f64, count: usize,
    deadband: f64, output_side: *mut i32) -> i32 {
    if poses.is_null() || output_side.is_null() || count == 0 { return ERROR_INVALID_ARGUMENT; }
    let values=std::slice::from_raw_parts(poses,count*6);
    let tuples: Vec<_>=values.chunks_exact(6).map(|p|(p[0],p[1],p[2],p[3],p[4],p[5])).collect();
    *output_side=crate::stable_route::classify_escape_side(&tuples,deadband); 0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_escape_steering_deg(points_xy: *const f64, count: usize,
    x: f64,y: f64,yaw: f64,lookahead: f64,wheelbase: f64,max_angle: f64,output: *mut f64) -> i32 {
    if points_xy.is_null() || output.is_null() || count == 0 { return ERROR_INVALID_ARGUMENT; }
    let values=std::slice::from_raw_parts(points_xy,count*2);
    let points: Vec<_>=values.chunks_exact(2).map(|p|(p[0],p[1])).collect();
    let Some(angle)=crate::stable_route::escape_steering_deg(&points,x,y,yaw,lookahead,wheelbase,max_angle) else { return ERROR_INVALID_ARGUMENT; };
    *output=angle; 0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_evaluate_escape_candidate(poses: *const f64, count: usize,
    direct: f64, max_reverse: f64, max_backward: f64, max_length: f64, max_ratio: f64,
    max_changes: usize, reverse_penalty: f64, direction_penalty: f64, output: *mut f64) -> i32 {
    if poses.is_null() || output.is_null() || count < 2 { return ERROR_INVALID_ARGUMENT; }
    let values=std::slice::from_raw_parts(poses,count*6);
    let tuples: Vec<_>=values.chunks_exact(6).map(|p|(p[0],p[1],p[2],p[3],p[4],p[5])).collect();
    let result=crate::stable_route::evaluate_candidate(&tuples,direct,max_reverse,max_backward,
        max_length,max_ratio,max_changes,reverse_penalty,direction_penalty);
    *output=result.0 as f64; *output.add(1)=result.1; *output.add(2)=result.2;
    *output.add(3)=result.3 as f64; *output.add(4)=result.4; *output.add(5)=result.5;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_gps_offset_east_north(lat0: f64, lon0: f64, lat1: f64, lon1: f64, output_en: *mut f64) -> i32 {
    if output_en.is_null() { return ERROR_INVALID_ARGUMENT; }
    let (east, north) = crate::navigation_geometry::gps_offset_east_north(lat0, lon0, lat1, lon1);
    *output_en = east;
    *output_en.add(1) = north;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_mavros_odom_pose(source: *const f64, origin: *const f64,
    zero_xy: bool, zero_z: bool, yaw_offset: f64, source_to_base: *const f64,
    flatten_z: bool, flatten_roll_pitch: bool, output_pose: *mut f64) -> i32 {
    if source.is_null() || origin.is_null() || source_to_base.is_null() || output_pose.is_null() {
        return ERROR_INVALID_ARGUMENT;
    }
    let source = std::slice::from_raw_parts(source, 7);
    let origin = std::slice::from_raw_parts(origin, 3);
    let offset = std::slice::from_raw_parts(source_to_base, 3);
    if source.iter().chain(origin).chain(offset).any(|v| !v.is_finite()) || !yaw_offset.is_finite() {
        return ERROR_INVALID_ARGUMENT;
    }
    let pose = crate::navigation_geometry::mavros_odom_pose(
        source.try_into().unwrap(), origin.try_into().unwrap(), zero_xy, zero_z,
        yaw_offset, offset.try_into().unwrap(), flatten_z, flatten_roll_pitch);
    std::ptr::copy_nonoverlapping(pose.as_ptr(), output_pose, 7);
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_transform_point3d(point: *const f64, tx: f64, ty: f64, tz: f64,
    qx: f64, qy: f64, qz: f64, qw: f64, output: *mut f64) -> i32 {
    if point.is_null() || output.is_null() { return ERROR_INVALID_ARGUMENT; }
    let p = std::slice::from_raw_parts(point, 3);
    let values = [tx,ty,tz,qx,qy,qz,qw];
    if p.iter().chain(values.iter()).any(|value| !value.is_finite()) { return ERROR_INVALID_ARGUMENT; }
    let result = crate::navigation_geometry::transform_point3d(
        p.try_into().unwrap(), [tx,ty,tz], [qx,qy,qz,qw]);
    std::ptr::copy_nonoverlapping(result.as_ptr(), output, 3);
    0
}

pub struct GpsFilterHandle(pub(crate) crate::gps_filter::GpsKalman);

#[no_mangle]
pub extern "C" fn ogaca_gps_filter_create(accel_noise: f64, pos_noise: f64, max_jump_m: f64, gate_chi2: f64, max_speed: f64, reinit_after_s: f64, reinit_after_rejects: usize) -> *mut GpsFilterHandle {
    Box::into_raw(Box::new(GpsFilterHandle(crate::gps_filter::GpsKalman::new(accel_noise, pos_noise, max_jump_m, gate_chi2, max_speed, reinit_after_s, reinit_after_rejects))))
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_gps_filter_free(handle: *mut GpsFilterHandle) {
    if !handle.is_null() { drop(Box::from_raw(handle)); }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_gps_filter_state(handle: *const GpsFilterHandle, output_state: *mut f64) -> i32 {
    if handle.is_null() || output_state.is_null() { return ERROR_INVALID_ARGUMENT; }
    let filter = &(*handle).0;
    let position = filter.position();
    *output_state = if filter.ready() { 1.0 } else { 0.0 };
    *output_state.add(1) = position.map_or(f64::NAN, |p| p.0);
    *output_state.add(2) = position.map_or(f64::NAN, |p| p.1);
    *output_state.add(3) = filter.speed();
    *output_state.add(4) = filter.course().unwrap_or(f64::NAN);
    *output_state.add(5) = filter.pos_sigma();
    *output_state.add(6) = filter.accepted_count() as f64;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_gps_filter_predict_to(handle: *mut GpsFilterHandle, timestamp: f64) -> i32 {
    if handle.is_null() { return ERROR_INVALID_ARGUMENT; }
    (*handle).0.predict_to(timestamp);
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_gps_filter_update(handle: *mut GpsFilterHandle, latitude: f64, longitude: f64, timestamp: f64, sigma: f64, output_result: *mut f64, output_reason_code: *mut i32) -> i32 {
    if handle.is_null() || output_result.is_null() || output_reason_code.is_null() { return ERROR_INVALID_ARGUMENT; }
    let result = (*handle).0.update(latitude, longitude, timestamp, sigma);
    *output_result = if result.accepted { 1.0 } else { 0.0 };
    *output_result.add(1) = result.latitude;
    *output_result.add(2) = result.longitude;
    *output_result.add(3) = result.speed;
    *output_result.add(4) = result.course.unwrap_or(f64::NAN);
    *output_result.add(5) = result.jump_m;
    *output_result.add(6) = result.mahalanobis_squared;
    *output_result.add(7) = if result.reinitialized { 1.0 } else { 0.0 };
    *output_reason_code = result.reason_code;
    0
}

#[no_mangle]
pub extern "C" fn ogaca_smooth_heading(previous: f64, new_heading: f64, alpha: f64) -> f64 {
    crate::gps_filter::smooth_heading((!previous.is_nan()).then_some(previous), (!new_heading.is_nan()).then_some(new_heading), alpha).unwrap_or(f64::NAN)
}

/// C tarafına verilen tutamaç. Sunucu hiç okunmaz; yalnızca yaşaması ve
/// `ogaca_tcp_server_stop` ile bırakılınca Drop'ta durması için tutulur.
pub struct TcpServerHandle(#[allow(dead_code)] crate::tcp_server::TcpServer);

#[no_mangle]
pub unsafe extern "C" fn ogaca_tcp_server_start(port: u16, message_callback: Option<crate::tcp_server::MessageCallback>, connection_callback: Option<crate::tcp_server::ConnectionCallback>, user_data: *mut std::ffi::c_void, output_error: *mut i32) -> *mut TcpServerHandle {
    if !output_error.is_null() { *output_error = 0; }
    match crate::tcp_server::TcpServer::bind(port, message_callback, connection_callback, user_data as usize) {
        Ok(server) => Box::into_raw(Box::new(TcpServerHandle(server))),
        Err(error) => {
            if !output_error.is_null() { *output_error = error.raw_os_error().unwrap_or(-1); }
            std::ptr::null_mut()
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_tcp_server_stop(handle: *mut TcpServerHandle) {
    if !handle.is_null() { drop(Box::from_raw(handle)); }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_local_ip_addresses(output: *mut u8, capacity: usize) -> usize {
    let addresses = crate::tcp_server::local_ip_addresses();
    let mut encoded = Vec::new();
    for address in addresses { encoded.extend_from_slice(address.as_bytes()); encoded.push(0); }
    if !output.is_null() && capacity > 0 {
        let copied = encoded.len().min(capacity);
        std::ptr::copy_nonoverlapping(encoded.as_ptr(), output, copied);
    }
    encoded.len()
}

/// Converts WGS84 latitude, longitude and altitude to ECEF XYZ (meters).
#[no_mangle]
pub unsafe extern "C" fn ogaca_lla_to_ecef(latitude_deg: f64, longitude_deg: f64, altitude_m: f64, output_xyz: *mut f64) -> i32 {
    if output_xyz.is_null() { return ERROR_INVALID_ARGUMENT; }
    let (x, y, z) = crate::geodesy::lla_to_ecef(latitude_deg, longitude_deg, altitude_m);
    *output_xyz = x;
    *output_xyz.add(1) = y;
    *output_xyz.add(2) = z;
    0
}

/// Converts ECEF XYZ (meters) to WGS84 latitude, longitude and altitude.
#[no_mangle]
pub unsafe extern "C" fn ogaca_ecef_to_lla(x: f64, y: f64, z: f64, output_lla: *mut f64) -> i32 {
    if output_lla.is_null() { return ERROR_INVALID_ARGUMENT; }
    let (latitude, longitude, altitude) = crate::geodesy::ecef_to_lla(x, y, z);
    *output_lla = latitude;
    *output_lla.add(1) = longitude;
    *output_lla.add(2) = altitude;
    0
}

/// Converts a local East/North/Up offset at an LLA origin back to LLA.
#[no_mangle]
pub unsafe extern "C" fn ogaca_enu_offset_to_lla(east: f64, north: f64, up: f64, origin_lla: *const f64, output_lla: *mut f64) -> i32 {
    if origin_lla.is_null() || output_lla.is_null() { return ERROR_INVALID_ARGUMENT; }
    let origin = (*origin_lla, *origin_lla.add(1), *origin_lla.add(2));
    let (latitude, longitude, altitude) = crate::geodesy::enu_offset_to_lla(east, north, up, origin);
    *output_lla = latitude;
    *output_lla.add(1) = longitude;
    *output_lla.add(2) = altitude;
    0
}

#[no_mangle]
pub extern "C" fn ogaca_normalize_angle(angle: f64) -> f64 {
    crate::navigation_geometry::normalize_angle(angle)
}

#[no_mangle]
pub extern "C" fn ogaca_yaw_from_quaternion(x: f64, y: f64, z: f64, w: f64) -> f64 {
    crate::navigation_geometry::yaw_from_quaternion(x, y, z, w)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_quaternion_from_yaw(yaw: f64, output_xyzw: *mut f64) -> i32 {
    if output_xyzw.is_null() { return ERROR_INVALID_ARGUMENT; }
    let (x, y, z, w) = crate::navigation_geometry::quaternion_from_yaw(yaw);
    *output_xyzw = x;
    *output_xyzw.add(1) = y;
    *output_xyzw.add(2) = z;
    *output_xyzw.add(3) = w;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_relative_to_global(x: f64, y: f64, yaw: f64, dx: f64, dy: f64, dtheta: f64, output_pose: *mut f64) -> i32 {
    if output_pose.is_null() { return ERROR_INVALID_ARGUMENT; }
    let result = crate::navigation_geometry::relative_to_global(x, y, yaw, dx, dy, dtheta);
    *output_pose = result.0;
    *output_pose.add(1) = result.1;
    *output_pose.add(2) = result.2;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_ackermann_curvature(left: f64, right: f64, wheelbase: f64, steering_sign: f64, output_curvature: *mut f64) -> i32 {
    if output_curvature.is_null() { return ERROR_INVALID_ARGUMENT; }
    let Some(curvature) = crate::navigation_geometry::equivalent_ackermann_curvature(left, right, wheelbase, steering_sign) else {
        return ERROR_INVALID_ARGUMENT;
    };
    *output_curvature = curvature;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_pose_along_curvature(distance: f64, curvature: f64, output_pose: *mut f64) -> i32 {
    if output_pose.is_null() { return ERROR_INVALID_ARGUMENT; }
    let pose = crate::navigation_geometry::pose_along_constant_curvature(distance, curvature);
    *output_pose = pose.0;
    *output_pose.add(1) = pose.1;
    *output_pose.add(2) = pose.2;
    0
}

#[no_mangle]
pub extern "C" fn ogaca_point_inside_vehicle_rectangle(point_x: f64, point_y: f64, vehicle_x: f64, vehicle_y: f64, vehicle_yaw: f64, front: f64, rear: f64, half_width: f64, padding: f64) -> bool {
    crate::navigation_geometry::point_inside_vehicle_rectangle(point_x, point_y, vehicle_x, vehicle_y, vehicle_yaw, front, rear, half_width, padding)
}

#[no_mangle]
pub extern "C" fn ogaca_point_inside_current_vehicle(point_x: f64, point_y: f64, front: f64, rear: f64, half_width: f64, padding: f64) -> bool {
    crate::navigation_geometry::point_inside_current_vehicle(point_x, point_y, front, rear, half_width, padding)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_predict_first_collision(points_xy: *const f64, point_count: usize, curvature: f64, horizon: f64, step: f64, front: f64, rear: f64, half_width: f64, padding: f64, self_padding: f64, output_prediction: *mut f64) -> i32 {
    if (point_count > 0 && points_xy.is_null()) || output_prediction.is_null() || point_count.checked_mul(2).is_none() {
        return ERROR_INVALID_ARGUMENT;
    }
    let coordinates = if point_count == 0 { &[] } else { slice::from_raw_parts(points_xy, point_count * 2) };
    let points = coordinates.chunks_exact(2).map(|pair| (pair[0], pair[1])).collect::<Vec<_>>();
    let Some(prediction) = crate::navigation_geometry::predict_first_collision(&points, curvature, horizon, step, front, rear, half_width, padding, self_padding) else {
        return NO_PATH;
    };
    *output_prediction = prediction.travel_distance_m;
    *output_prediction.add(1) = prediction.obstacle_x_m;
    *output_prediction.add(2) = prediction.obstacle_y_m;
    0
}

/// Input is a packed array of [x, y, qx, qy, qz, qw] pose records.
#[no_mangle]
pub unsafe extern "C" fn ogaca_path_metrics(poses: *const f64, pose_count: usize, output_metrics: *mut f64) -> i32 {
    if (pose_count > 0 && poses.is_null()) || output_metrics.is_null() || pose_count.checked_mul(6).is_none() {
        return ERROR_INVALID_ARGUMENT;
    }
    let packed = if pose_count == 0 { &[] } else { slice::from_raw_parts(poses, pose_count * 6) };
    let converted = packed.chunks_exact(6).map(|pose| crate::navigation_geometry::PlanarPose {
        x: pose[0], y: pose[1], orientation: (pose[2], pose[3], pose[4], pose[5]),
    }).collect::<Vec<_>>();
    let metrics = crate::navigation_geometry::path_metrics(&converted);
    *output_metrics = metrics.total_length_m;
    *output_metrics.add(1) = metrics.reverse_length_m;
    *output_metrics.add(2) = metrics.direction_changes as f64;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_path_summary_metrics(poses: *const f64, pose_count: usize, output_metrics: *mut f64) -> i32 {
    if (pose_count > 0 && poses.is_null()) || output_metrics.is_null() || pose_count.checked_mul(6).is_none() {
        return ERROR_INVALID_ARGUMENT;
    }
    let packed = if pose_count == 0 { &[] } else { slice::from_raw_parts(poses, pose_count * 6) };
    let converted = packed.chunks_exact(6).map(|pose| crate::navigation_geometry::PlanarPose {
        x: pose[0], y: pose[1], orientation: (pose[2], pose[3], pose[4], pose[5]),
    }).collect::<Vec<_>>();
    let metrics = crate::navigation_geometry::path_summary_metrics(&converted);
    *output_metrics = metrics.total_length_m;
    *output_metrics.add(1) = metrics.forward_segments as f64;
    *output_metrics.add(2) = metrics.reverse_segments as f64;
    *output_metrics.add(3) = metrics.direction_changes as f64;
    0
}

#[no_mangle]
pub extern "C" fn ogaca_haversine_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    crate::drive_math::haversine_m(lat1, lon1, lat2, lon2)
}

#[no_mangle]
pub extern "C" fn ogaca_bearing_degrees(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    crate::drive_math::bearing_degrees(lat1, lon1, lat2, lon2)
}

#[no_mangle]
pub extern "C" fn ogaca_calculate_steering(current_lat: f64, current_lon: f64, current_heading: f64, target_lat: f64, target_lon: f64, max_angle: f64, max_deviation: f64, deadband_deg: f64) -> i32 {
    crate::drive_math::calculate_steering(current_lat, current_lon, current_heading, target_lat, target_lon, max_angle, max_deviation, deadband_deg)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_filter_forward_command(linear_x: f64, angular_z: f64, minimum_turning_radius_m: f64, output_command: *mut f64) -> i32 {
    if output_command.is_null() { return ERROR_INVALID_ARGUMENT; }
    let result = crate::drive_math::filter_forward_command(linear_x, angular_z, minimum_turning_radius_m);
    *output_command = result.0;
    *output_command.add(1) = result.1;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_find_closest_idx(coordinates: *const f64, point_count: usize, latitude: f64, longitude: f64, start_index: usize, search_window: usize, output_result: *mut f64) -> i32 {
    if output_result.is_null() { return ERROR_INVALID_ARGUMENT; }
    let Some(points) = read_coordinate_pairs(coordinates, point_count) else { return ERROR_INVALID_ARGUMENT; };
    let (index, distance) = crate::drive_math::find_closest_idx(&points, latitude, longitude, start_index, search_window);
    *output_result = index as f64;
    *output_result.add(1) = distance;
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_find_lookahead_target(coordinates: *const f64, point_count: usize, start_index: usize, lookahead_m: f64, output_index: *mut usize) -> i32 {
    if output_index.is_null() { return ERROR_INVALID_ARGUMENT; }
    let Some(points) = read_coordinate_pairs(coordinates, point_count) else { return ERROR_INVALID_ARGUMENT; };
    *output_index = crate::drive_math::find_lookahead_target(&points, start_index, lookahead_m);
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_route_is_straight(coordinates: *const f64, point_count: usize, index: usize, lookahead_m: f64, threshold_deg: f64, output_straight: *mut u8) -> i32 {
    if output_straight.is_null() { return ERROR_INVALID_ARGUMENT; }
    let Some(points) = read_coordinate_pairs(coordinates, point_count) else { return ERROR_INVALID_ARGUMENT; };
    *output_straight = u8::from(crate::drive_math::route_is_straight(&points, index, lookahead_m, threshold_deg));
    0
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_smooth_route(coordinates: *const f64, point_count: usize, window: usize, output_coordinates: *mut f64, output_capacity: usize, output_count: *mut usize) -> i32 {
    if output_count.is_null() { return ERROR_INVALID_ARGUMENT; }
    let Some(points) = read_coordinate_pairs(coordinates, point_count) else { return ERROR_INVALID_ARGUMENT; };
    write_coordinate_pairs(crate::drive_math::smooth_route(&points, window), output_coordinates, output_capacity, output_count)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_blend_route_end(escape_coordinates: *const f64, escape_count: usize, original_coordinates: *const f64, original_count: usize, blend_count: usize, max_weight: f64, output_coordinates: *mut f64, output_capacity: usize, output_count: *mut usize) -> i32 {
    if output_count.is_null() { return ERROR_INVALID_ARGUMENT; }
    let Some(escape) = read_coordinate_pairs(escape_coordinates, escape_count) else { return ERROR_INVALID_ARGUMENT; };
    let Some(original) = read_coordinate_pairs(original_coordinates, original_count) else { return ERROR_INVALID_ARGUMENT; };
    write_coordinate_pairs(crate::drive_math::blend_route_end(&escape, &original, blend_count, max_weight), output_coordinates, output_capacity, output_count)
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_mirror_route(coordinates: *const f64, point_count: usize, trim_start: usize, output_coordinates: *mut f64, output_capacity: usize, output_count: *mut usize) -> i32 {
    if output_count.is_null() { return ERROR_INVALID_ARGUMENT; }
    let Some(points) = read_coordinate_pairs(coordinates, point_count) else { return ERROR_INVALID_ARGUMENT; };
    write_coordinate_pairs(crate::drive_math::mirror_route(&points, trim_start), output_coordinates, output_capacity, output_count)
}

unsafe fn read_coordinate_pairs(coordinates: *const f64, point_count: usize) -> Option<Vec<(f64, f64)>> {
    if point_count > 0 && coordinates.is_null() { return None; }
    let length = point_count.checked_mul(2)?;
    let packed = if point_count == 0 { &[] } else { slice::from_raw_parts(coordinates, length) };
    Some(packed.chunks_exact(2).map(|pair| (pair[0], pair[1])).collect())
}

unsafe fn write_coordinate_pairs(points: Vec<(f64, f64)>, output: *mut f64, capacity: usize, output_count: *mut usize) -> i32 {
    *output_count = points.len();
    if capacity < points.len() || (!points.is_empty() && output.is_null()) { return OUTPUT_BUFFER_TOO_SMALL; }
    for (index, point) in points.iter().enumerate() {
        *output.add(index * 2) = point.0;
        *output.add(index * 2 + 1) = point.1;
    }
    0
}

/// Opaque route graph handle for the operator UI's C/Python boundary.
pub struct RouteGraphHandle(RouteGraph);

const ERROR_INVALID_ARGUMENT: i32 = -1;
const ERROR_INVALID_GRAPH: i32 = -2;
const OUTPUT_BUFFER_TOO_SMALL: i32 = 2;
const NO_PATH: i32 = 1;

/// Creates a graph from interleaved latitude/longitude pairs and road offsets.
/// `road_offsets` must contain `road_count + 1` entries, start with zero, end
/// with `point_count`, and increase monotonically.
#[no_mangle]
pub unsafe extern "C" fn ogaca_route_graph_create(
    coordinates: *const f64,
    point_count: usize,
    road_offsets: *const usize,
    road_count: usize,
    connection_limit_m: f64,
    error_code: *mut i32,
) -> *mut RouteGraphHandle {
    set_error(error_code, 0);
    if (point_count > 0 && coordinates.is_null())
        || road_offsets.is_null()
        || point_count.checked_mul(2).is_none()
    {
        set_error(error_code, ERROR_INVALID_ARGUMENT);
        return std::ptr::null_mut();
    }

    let coordinates = if point_count == 0 {
        &[]
    } else {
        slice::from_raw_parts(coordinates, point_count * 2)
    };
    let Some(offset_count) = road_count.checked_add(1) else {
        set_error(error_code, ERROR_INVALID_ARGUMENT);
        return std::ptr::null_mut();
    };
    let offsets = slice::from_raw_parts(road_offsets, offset_count);
    if offsets.first() != Some(&0)
        || offsets.last() != Some(&point_count)
        || offsets.windows(2).any(|pair| pair[0] > pair[1] || pair[1] > point_count)
    {
        set_error(error_code, ERROR_INVALID_ARGUMENT);
        return std::ptr::null_mut();
    }

    let mut roads = Vec::with_capacity(road_count);
    for offset_pair in offsets.windows(2) {
        let mut road = Vec::with_capacity(offset_pair[1] - offset_pair[0]);
        for point_index in offset_pair[0]..offset_pair[1] {
            let coordinate_index = point_index * 2;
            match GpsPoint::new(coordinates[coordinate_index], coordinates[coordinate_index + 1]) {
                Ok(point) => road.push(point),
                Err(_) => {
                    set_error(error_code, ERROR_INVALID_GRAPH);
                    return std::ptr::null_mut();
                }
            }
        }
        roads.push(road);
    }

    match RouteGraph::new(&roads, connection_limit_m) {
        Ok(graph) => Box::into_raw(Box::new(RouteGraphHandle(graph))),
        Err(_) => {
            set_error(error_code, ERROR_INVALID_GRAPH);
            std::ptr::null_mut()
        }
    }
}

/// Frees a graph previously returned by `ogaca_route_graph_create`.
#[no_mangle]
pub unsafe extern "C" fn ogaca_route_graph_free(handle: *mut RouteGraphHandle) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

/// Returns the closest graph point, or 1 if no point is within the limit.
#[no_mangle]
pub unsafe extern "C" fn ogaca_route_graph_nearest(
    handle: *const RouteGraphHandle,
    latitude_deg: f64,
    longitude_deg: f64,
    maximum_distance_m: f64,
    output_latitude_deg: *mut f64,
    output_longitude_deg: *mut f64,
) -> i32 {
    if handle.is_null() || output_latitude_deg.is_null() || output_longitude_deg.is_null() {
        return ERROR_INVALID_ARGUMENT;
    }
    let Ok(point) = GpsPoint::new(latitude_deg, longitude_deg) else {
        return ERROR_INVALID_ARGUMENT;
    };
    let Some(nearest) = (*handle).0.nearest(point, maximum_distance_m) else {
        return NO_PATH;
    };
    *output_latitude_deg = nearest.latitude_deg;
    *output_longitude_deg = nearest.longitude_deg;
    0
}

/// Computes a snapped A* route. On insufficient output capacity, sets the
/// required point count and returns `OUTPUT_BUFFER_TOO_SMALL`.
#[no_mangle]
pub unsafe extern "C" fn ogaca_route_graph_shortest_path(
    handle: *const RouteGraphHandle,
    start_latitude_deg: f64,
    start_longitude_deg: f64,
    goal_latitude_deg: f64,
    goal_longitude_deg: f64,
    output_coordinates: *mut f64,
    output_capacity_points: usize,
    output_point_count: *mut usize,
) -> i32 {
    if handle.is_null() || output_point_count.is_null() {
        return ERROR_INVALID_ARGUMENT;
    }
    let Ok(start) = GpsPoint::new(start_latitude_deg, start_longitude_deg) else {
        return ERROR_INVALID_ARGUMENT;
    };
    let Ok(goal) = GpsPoint::new(goal_latitude_deg, goal_longitude_deg) else {
        return ERROR_INVALID_ARGUMENT;
    };
    let Some(route) = (*handle).0.shortest_path(start, goal) else {
        *output_point_count = 0;
        return NO_PATH;
    };
    *output_point_count = route.len();
    if output_capacity_points < route.len() || (route.len() > 0 && output_coordinates.is_null()) {
        return OUTPUT_BUFFER_TOO_SMALL;
    }
    for (index, point) in route.iter().enumerate() {
        *output_coordinates.add(index * 2) = point.latitude_deg;
        *output_coordinates.add(index * 2 + 1) = point.longitude_deg;
    }
    0
}

/// Densifies a route. On insufficient output capacity, sets the required
/// point count and returns `OUTPUT_BUFFER_TOO_SMALL`.
#[no_mangle]
pub unsafe extern "C" fn ogaca_densify_route(
    input_coordinates: *const f64,
    input_point_count: usize,
    spacing_m: f64,
    output_coordinates: *mut f64,
    output_capacity_points: usize,
    output_point_count: *mut usize,
) -> i32 {
    if output_point_count.is_null()
        || (input_point_count > 0 && input_coordinates.is_null())
    {
        return ERROR_INVALID_ARGUMENT;
    }
    let coordinate_count = match input_point_count.checked_mul(2) {
        Some(count) => count,
        None => return ERROR_INVALID_ARGUMENT,
    };
    let coordinates = if input_point_count == 0 {
        &[]
    } else {
        slice::from_raw_parts(input_coordinates, coordinate_count)
    };
    let mut route = Vec::with_capacity(input_point_count);
    for index in 0..input_point_count {
        let coordinate_index = index * 2;
        let Ok(point) = GpsPoint::new(coordinates[coordinate_index], coordinates[coordinate_index + 1]) else {
            return ERROR_INVALID_ARGUMENT;
        };
        route.push(point);
    }
    let Ok(dense_route) = densify_route(&route, spacing_m) else {
        return ERROR_INVALID_ARGUMENT;
    };
    *output_point_count = dense_route.len();
    if output_capacity_points < dense_route.len()
        || (dense_route.len() > 0 && output_coordinates.is_null())
    {
        return OUTPUT_BUFFER_TOO_SMALL;
    }
    for (index, point) in dense_route.iter().enumerate() {
        *output_coordinates.add(index * 2) = point.latitude_deg;
        *output_coordinates.add(index * 2 + 1) = point.longitude_deg;
    }
    0
}

/// Computes great-circle distance in meters.
#[no_mangle]
pub unsafe extern "C" fn ogaca_distance_m(
    latitude_a_deg: f64,
    longitude_a_deg: f64,
    latitude_b_deg: f64,
    longitude_b_deg: f64,
) -> f64 {
    distance_m(
        GpsPoint {
            latitude_deg: latitude_a_deg,
            longitude_deg: longitude_a_deg,
        },
        GpsPoint {
            latitude_deg: latitude_b_deg,
            longitude_deg: longitude_b_deg,
        },
    )
}

unsafe fn set_error(error_code: *mut i32, code: i32) {
    if !error_code.is_null() {
        *error_code = code;
    }
}

/// GPS ve şerit sürüşünü birleştirir (bkz. `surus_birlestirme`).
/// Çıktı modu: 0 GPS+şerit, 1 yalnız GPS, 2 yalnız şerit, 3 dur.
#[no_mangle]
pub unsafe extern "C" fn ogaca_fuse_drive(
    gps_valid: bool, gps_steering: f64, on_turn: bool,
    lane_offset: f64, lane_confidence: f64, gps_lost_s: f64,
    lane_threshold: f64, lane_weight_max: f64, lane_correction_max_px: f64,
    steering_max_deviation: f64, lane_only_max_s: f64, lane_only_speed: f64,
    output_mode: *mut i32, output_steering_pwm: *mut i32,
    output_speed_scale: *mut f64, output_lane_weight: *mut f64,
) -> i32 {
    if output_mode.is_null() || output_steering_pwm.is_null()
        || output_speed_scale.is_null() || output_lane_weight.is_null()
        || !lane_threshold.is_finite() || !(0.0..=1.0).contains(&lane_weight_max)
        || !lane_correction_max_px.is_finite() || lane_correction_max_px < 0.0
        || !steering_max_deviation.is_finite() || steering_max_deviation < 0.0
        || !lane_only_max_s.is_finite() || !lane_only_speed.is_finite()
    {
        return ERROR_INVALID_ARGUMENT;
    }
    let karar = crate::surus_birlestirme::birlestir(
        &crate::surus_birlestirme::BirlestirmeGirdisi {
            gps_gecerli: gps_valid,
            gps_direksiyon: gps_steering,
            virajda: on_turn,
            serit_ofset: lane_offset,
            serit_guven: lane_confidence,
            gps_kayip_s: if gps_lost_s.is_finite() { gps_lost_s } else { f64::INFINITY },
        },
        &crate::surus_birlestirme::BirlestirmeAyari {
            serit_guven_esik: lane_threshold,
            serit_agirlik_maks: lane_weight_max,
            serit_duzeltme_maks_px: lane_correction_max_px,
            direksiyon_sapma_maks: steering_max_deviation,
            serit_tek_maks_s: lane_only_max_s,
            serit_tek_hiz: lane_only_speed,
        },
    );
    *output_mode = karar.mod_ as i32;
    *output_steering_pwm = karar.direksiyon_pwm;
    *output_speed_scale = karar.hiz_carpani;
    *output_lane_weight = karar.serit_agirlik;
    0
}

/// Düşük gecikmeli pencere yön kestiricisi (bkz. `yon_kestirimi`).
pub struct WindowHeadingHandle(crate::yon_kestirimi::PencereYonKestirici);

#[no_mangle]
pub extern "C" fn ogaca_window_heading_create(starting_heading_deg: f64, window_m: f64) -> *mut WindowHeadingHandle {
    if !window_m.is_finite() || window_m <= 0.0 {
        return std::ptr::null_mut();
    }
    let mut k = crate::yon_kestirimi::PencereYonKestirici::new(window_m);
    if starting_heading_deg.is_finite() {
        k.baslangic_yonu(starting_heading_deg);
    }
    Box::into_raw(Box::new(WindowHeadingHandle(k)))
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_window_heading_free(handle: *mut WindowHeadingHandle) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

#[no_mangle]
pub unsafe extern "C" fn ogaca_window_heading_update(handle: *mut WindowHeadingHandle,
    latitude: f64, longitude: f64, output_heading: *mut f64, output_source: *mut u32) -> i32 {
    if handle.is_null() || output_heading.is_null() || output_source.is_null()
        || !latitude.is_finite() || !longitude.is_finite() {
        return ERROR_INVALID_ARGUMENT;
    }
    let (yon, kaynak) = (*handle).0.guncelle_kaynakli(latitude, longitude);
    *output_heading = yon.unwrap_or(f64::NAN);
    *output_source = kaynak;
    0
}

#[no_mangle]
pub extern "C" fn ogaca_pure_pursuit_steering(current_lat: f64, current_lon: f64,
    current_heading: f64, target_lat: f64, target_lon: f64, wheelbase_m: f64,
    max_wheel_deg: f64, max_deviation: f64) -> i32 {
    crate::drive_math::pure_pursuit_steering(current_lat, current_lon, current_heading,
        target_lat, target_lon, wheelbase_m, max_wheel_deg, max_deviation)
}
