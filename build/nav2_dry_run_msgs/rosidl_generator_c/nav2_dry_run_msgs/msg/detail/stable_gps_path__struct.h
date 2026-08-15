// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from nav2_dry_run_msgs:msg/StableGpsPath.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/stable_gps_path.h"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__STRUCT_H_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'source_frame'
#include "rosidl_runtime_c/string.h"
// Member 'points'
#include "sensor_msgs/msg/detail/nav_sat_fix__struct.h"

/// Struct defined in msg/StableGpsPath in the package nav2_dry_run_msgs.
/**
  * A complete Nav2 global path converted to WGS84 GPS points.
  * This message is published only after the source /plan has remained
  * materially unchanged for the configured stability interval.
 */
typedef struct nav2_dry_run_msgs__msg__StableGpsPath
{
  std_msgs__msg__Header header;
  /// Increments only when a materially different stable route is published.
  uint32_t route_id;
  /// Original Nav2 Path frame, normally "map".
  rosidl_runtime_c__String source_frame;
  /// Total 2D length of the source Nav2 path in metres.
  double total_length_m;
  /// WGS84 points in the same order as the original Nav2 path.
  sensor_msgs__msg__NavSatFix__Sequence points;
} nav2_dry_run_msgs__msg__StableGpsPath;

// Struct for a sequence of nav2_dry_run_msgs__msg__StableGpsPath.
typedef struct nav2_dry_run_msgs__msg__StableGpsPath__Sequence
{
  nav2_dry_run_msgs__msg__StableGpsPath * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} nav2_dry_run_msgs__msg__StableGpsPath__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__STRUCT_H_
