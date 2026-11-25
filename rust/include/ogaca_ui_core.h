#ifndef OGACA_UI_CORE_H
#define OGACA_UI_CORE_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

int ogaca_map_latlon_to_pixel(double latitude, double longitude,
    double latitude_min, double latitude_max, double longitude_min,
    double longitude_max, int32_t image_width, int32_t image_height,
    int32_t margin, int32_t *output_xy);
int ogaca_heading_pixel_endpoint(int32_t x, int32_t y, double heading_deg,
    double length, int32_t *output_xy);
int ogaca_mix_lane_steering(double gps_steering, bool lane_active,
    double lane_offset_px, double lane_weight, double lane_correction_max_px,
    double *output_steering, int32_t *output_pwm);
/* GPS + şerit birleştirme. output_mode: 0 GPS+şerit, 1 GPS, 2 şerit, 3 dur. */
int ogaca_fuse_drive(bool gps_valid, double gps_steering, bool on_turn,
    double lane_offset, double lane_confidence, double gps_lost_s,
    double lane_threshold, double lane_weight_max, double lane_correction_max_px,
    double steering_max_deviation, double lane_only_max_s, double lane_only_speed,
    int32_t *output_mode, int32_t *output_steering_pwm,
    double *output_speed_scale, double *output_lane_weight);
int ogaca_route_follow_step(const double *coordinates, size_t point_count,
    double latitude, double longitude, size_t start_index, size_t search_window,
    double lookahead_m, double straight_lookahead_m,
    double straight_threshold_deg, size_t *output_index,
    double *output_cross_track_m, size_t *output_target_index,
    double *output_target_distance_m, bool *output_straight,
    double *output_finish_distance_m);

bool ogaca_mission_stop_required(bool stop_active, const char *reason,
    bool nav2_maneuver, bool distance_disabled);
int64_t ogaca_mission_first_reached_point(const double *coordinates,
    const uint8_t *visited, size_t point_count, double current_latitude,
    double current_longitude, double radius_m);
int ogaca_read_waypoints_csv(const char *path, double *output_triplets,
    size_t output_capacity_points, size_t *output_point_count);
typedef struct HeadingEstimatorHandle HeadingEstimatorHandle;
HeadingEstimatorHandle *ogaca_heading_estimator_create(double starting_heading_deg,
    double minimum_movement_m);
void ogaca_heading_estimator_free(HeadingEstimatorHandle *handle);
/* Pencere yön kestiricisi: son window_m yolun doğrultusu (düşük gecikme). */
typedef struct WindowHeadingHandle WindowHeadingHandle;
WindowHeadingHandle *ogaca_window_heading_create(double starting_heading_deg, double window_m);
void ogaca_window_heading_free(WindowHeadingHandle *handle);
int ogaca_window_heading_update(WindowHeadingHandle *handle, double latitude,
    double longitude, double *output_heading, uint32_t *output_source);
int32_t ogaca_pure_pursuit_steering(double current_lat, double current_lon,
    double current_heading, double target_lat, double target_lon,
    double wheelbase_m, double max_wheel_deg, double max_deviation);
int ogaca_heading_estimator_update(HeadingEstimatorHandle *handle,
    double latitude_deg, double longitude_deg, double alpha,
    double *output_heading_deg, uint32_t *output_source);
typedef struct StopBroadcasterHandle StopBroadcasterHandle;
StopBroadcasterHandle *ogaca_stop_broadcaster_start(const char *host,
    uint16_t port, double retry_s, double heartbeat_s, int *output_error);
int ogaca_stop_broadcaster_set(const StopBroadcasterHandle *handle,
    const char *reason, bool active, uint32_t *output_transition,
    char *output_joined, size_t output_capacity);
void ogaca_stop_broadcaster_stop(StopBroadcasterHandle *handle);
typedef struct TableEventFilterHandle TableEventFilterHandle;
TableEventFilterHandle *ogaca_table_event_filter_create(void);
void ogaca_table_event_filter_free(TableEventFilterHandle *handle);
bool ogaca_table_event_filter_observe(TableEventFilterHandle *handle,
    const char *name, double timestamp_s, double silence_threshold_s);
void ogaca_table_event_filter_consume(TableEventFilterHandle *handle);
typedef struct TableListenerHandle TableListenerHandle;
TableListenerHandle *ogaca_table_listener_start(const char *host, uint16_t port,
    const char *allowed_names_newline_separated, double silence_s,
    int *output_error);
int ogaca_table_listener_take(const TableListenerHandle *handle,
    bool *output_has_event, char *output_name, size_t output_capacity,
    double *output_timestamp_s);
void ogaca_table_listener_stop(TableListenerHandle *handle);
typedef struct StatusServerHandle StatusServerHandle;
StatusServerHandle *ogaca_status_server_start(const char *host, uint16_t port,
    double stale_after_s, int *output_error);
int ogaca_status_server_current(const StatusServerHandle *handle,
    bool *output_stop, char *output_reason, size_t output_capacity);
void ogaca_status_server_stop(StatusServerHandle *handle);


typedef struct RouteGraphHandle RouteGraphHandle;

RouteGraphHandle *ogaca_route_graph_create(
    const double *coordinates, size_t point_count, const size_t *road_offsets,
    size_t road_count, double connection_limit_m, int *error_code);
void ogaca_route_graph_free(RouteGraphHandle *handle);
int ogaca_route_graph_nearest(
    const RouteGraphHandle *handle, double latitude_deg, double longitude_deg,
    double maximum_distance_m, double *output_latitude_deg,
    double *output_longitude_deg);
int ogaca_route_graph_shortest_path(
    const RouteGraphHandle *handle, double start_latitude_deg,
    double start_longitude_deg, double goal_latitude_deg,
    double goal_longitude_deg, double maximum_distance_m,
    double *output_coordinates, size_t output_capacity_points,
    size_t *output_point_count);
int ogaca_densify_route(
    const double *input_coordinates, size_t input_point_count, double spacing_m,
    double *output_coordinates, size_t output_capacity_points,
    size_t *output_point_count);
double ogaca_distance_m(
    double latitude_a_deg, double longitude_a_deg,
    double latitude_b_deg, double longitude_b_deg);

int ogaca_lla_to_ecef(
    double latitude_deg, double longitude_deg, double altitude_m,
    double *output_xyz);
int ogaca_lla_to_enu(double latitude_deg, double longitude_deg, double altitude_m,
    const double *origin_lla, double *output_enu);
int ogaca_ecef_to_lla(double x, double y, double z, double *output_lla);
int ogaca_enu_offset_to_lla(
    double east, double north, double up, const double *origin_lla,
    double *output_lla);
double ogaca_normalize_angle(double angle);
int ogaca_gps_offset_east_north(double lat0, double lon0, double lat1,
    double lon1, double *output_east_north);
int ogaca_mavros_odom_pose(const double *source_pose7, const double *origin_xyz,
    bool zero_xy, bool zero_z, double yaw_offset, const double *source_to_base_xyz,
    bool flatten_z, bool flatten_roll_pitch, double *output_pose7);
int ogaca_transform_point3d(const double *point_xyz, double tx, double ty, double tz,
    double qx, double qy, double qz, double qw, double *output_xyz);
int ogaca_path_length_xy(const double *points_xy, size_t point_count,
    double *output_length);
int ogaca_plans_equivalent_xy(const double *a_xy, size_t a_count,
    const double *b_xy, size_t b_count, size_t samples, double shape_tolerance,
    double endpoint_tolerance, double length_tolerance, bool *output_equivalent);
int ogaca_path_min_forward_excursion(const double *poses_xyxyzw, size_t pose_count,
    double *output_distance);
int ogaca_classify_escape_side(const double *poses_xyxyzw, size_t pose_count,
    double deadband_m, int *output_side);
int ogaca_escape_steering_deg(const double *points_xy, size_t point_count,
    double x, double y, double yaw, double lookahead_m, double wheelbase_m,
    double max_angle_deg, double *output_angle_deg);
int ogaca_evaluate_escape_candidate(const double *poses_xyxyzw, size_t pose_count,
    double direct_distance_m, double max_reverse_m, double max_backward_m,
    double max_path_length_m, double max_path_ratio, size_t max_direction_changes,
    double reverse_penalty, double direction_change_penalty, double *output_metrics6);
double ogaca_yaw_from_quaternion(double x, double y, double z, double w);
int ogaca_quaternion_from_yaw(double yaw, double *output_xyzw);
int ogaca_relative_to_global(
    double x, double y, double yaw, double dx, double dy, double dtheta,
    double *output_pose);
int ogaca_ackermann_curvature(
    double left, double right, double wheelbase, double steering_sign,
    double *output_curvature);
int ogaca_pose_along_curvature(double distance, double curvature, double *output_pose);
bool ogaca_point_inside_vehicle_rectangle(
    double point_x, double point_y, double vehicle_x, double vehicle_y,
    double vehicle_yaw, double front, double rear, double half_width,
    double padding);
bool ogaca_point_inside_current_vehicle(
    double point_x, double point_y, double front, double rear,
    double half_width, double padding);
int ogaca_predict_first_collision(
    const double *points_xy, size_t point_count, double curvature,
    double horizon, double step, double front, double rear,
    double half_width, double padding, double self_padding,
    double *output_prediction);
int ogaca_path_metrics(const double *poses, size_t pose_count, double *output_metrics);
int ogaca_path_summary_metrics(const double *poses, size_t pose_count, double *output_metrics);
double ogaca_haversine_m(double lat1, double lon1, double lat2, double lon2);
double ogaca_bearing_degrees(double lat1, double lon1, double lat2, double lon2);
int ogaca_quaternion_to_compass_degrees(double x, double y, double z, double w,
    double *output_heading_deg);
int ogaca_enu_velocity_to_speed_course(double east_mps, double north_mps,
    double minimum_course_speed_mps, double *output_speed_mps,
    double *output_course_deg, bool *output_has_course);
int ogaca_classify_odometry_anomaly(double previous_x, double previous_y,
    double previous_heading_deg, double previous_time_s,
    bool has_previous_heading, double x, double y, double heading_deg,
    double time_s, double maximum_yaw_rate_deg_s,
    double restart_distance_before_m, double restart_distance_after_m,
    uint32_t *output_anomaly);
int ogaca_calculate_steering(
    double current_lat, double current_lon, double current_heading,
    double target_lat, double target_lon, double max_angle,
    double max_deviation, double deadband_deg);
int ogaca_filter_forward_command(
    double linear_x, double angular_z, double minimum_turning_radius_m,
    double *output_command);
int ogaca_find_closest_idx(
    const double *coordinates, size_t point_count, double latitude,
    double longitude, size_t start_index, size_t search_window,
    double *output_index_and_distance);
int ogaca_find_lookahead_target(
    const double *coordinates, size_t point_count, size_t start_index,
    double lookahead_m, size_t *output_index);
int ogaca_route_is_straight(
    const double *coordinates, size_t point_count, size_t index,
    double lookahead_m, double threshold_deg, uint8_t *output_straight);
int ogaca_smooth_route(
    const double *coordinates, size_t point_count, size_t window,
    double *output_coordinates, size_t output_capacity_points,
    size_t *output_point_count);
int ogaca_blend_route_end(
    const double *escape_coordinates, size_t escape_count,
    const double *original_coordinates, size_t original_count,
    size_t blend_count, double max_weight, double *output_coordinates,
    size_t output_capacity_points, size_t *output_point_count);
int ogaca_mirror_route(
    const double *coordinates, size_t point_count, size_t trim_start,
    double *output_coordinates, size_t output_capacity_points,
    size_t *output_point_count);

typedef struct GpsFilterHandle GpsFilterHandle;
typedef struct SafetyGateHandle SafetyGateHandle;
typedef struct AvoidanceControllerHandle AvoidanceControllerHandle;
AvoidanceControllerHandle *ogaca_avoidance_controller_create(double now,
    double trigger_confirm_s, double stop_before_nav_s, double blocked_retry_s,
    double navigate_timeout_s);
void ogaca_avoidance_controller_free(AvoidanceControllerHandle *handle);
int ogaca_avoidance_controller_set_state(AvoidanceControllerHandle *handle,
    uint32_t state, double now, double cooldown_until);
int ogaca_avoidance_controller_tick(AvoidanceControllerHandle *handle, double now,
    bool sensors_fresh, bool nav2_ready, bool collision, bool compute_in_flight,
    bool has_nav_started, double nav_started_at, uint32_t *output_action);
int ogaca_avoidance_passed_obstacle(const double *trigger_pose3,
    const double *current_pose3, double obstacle_forward_m,
    double minimum_progress_m, double pass_margin_m,
    double heading_tolerance_rad, bool corridor_clear, bool *output_passed,
    double *output_progress_m);
SafetyGateHandle *ogaca_safety_gate_create(double horizon_m, double trigger_confirm_s,
    double release_margin_m, double release_hold_s);
void ogaca_safety_gate_free(SafetyGateHandle *handle);
bool ogaca_safety_gate_update(SafetyGateHandle *handle, double now_s, bool fresh,
    bool has_distance, double distance_m);

GpsFilterHandle *ogaca_gps_filter_create(
    double accel_noise, double pos_noise, double max_jump_m, double gate_chi2,
    double max_speed, double reinit_after_s, size_t reinit_after_rejects);
void ogaca_gps_filter_free(GpsFilterHandle *handle);
int ogaca_gps_filter_state(const GpsFilterHandle *handle, double *output_state);
int ogaca_gps_filter_predict_to(GpsFilterHandle *handle, double timestamp);
int ogaca_gps_filter_update(
    GpsFilterHandle *handle, double latitude, double longitude,
    double timestamp, double sigma, double *output_result,
    int *output_reason_code);
double ogaca_smooth_heading(double previous, double new_heading, double alpha);

typedef void (*OgacaTcpMessageCallback)(void *user_data, const uint8_t *message, size_t length);
typedef void (*OgacaTcpConnectionCallback)(void *user_data, bool connected);
typedef struct TcpServerHandle TcpServerHandle;
TcpServerHandle *ogaca_tcp_server_start(
    uint16_t port, OgacaTcpMessageCallback message_callback,
    OgacaTcpConnectionCallback connection_callback, void *user_data,
    int *output_error);
void ogaca_tcp_server_stop(TcpServerHandle *handle);
size_t ogaca_local_ip_addresses(uint8_t *output, size_t capacity);

#ifdef __cplusplus
}
#endif

#endif  // OGACA_UI_CORE_H
