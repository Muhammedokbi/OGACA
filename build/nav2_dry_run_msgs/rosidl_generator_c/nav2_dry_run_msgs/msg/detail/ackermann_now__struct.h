// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from nav2_dry_run_msgs:msg/AckermannNow.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/ackermann_now.h"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__STRUCT_H_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__STRUCT_H_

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

/// Struct defined in msg/AckermannNow in the package nav2_dry_run_msgs.
/**
  * Current physical front-wheel steering angles.
  * Unit: radians
  * Sign convention used by auto_avoidance_supervisor:
  *   positive = left turn
  *   negative = right turn
 */
typedef struct nav2_dry_run_msgs__msg__AckermannNow
{
  std_msgs__msg__Header header;
  double right_wheel_angle;
  double left_wheel_angle;
} nav2_dry_run_msgs__msg__AckermannNow;

// Struct for a sequence of nav2_dry_run_msgs__msg__AckermannNow.
typedef struct nav2_dry_run_msgs__msg__AckermannNow__Sequence
{
  nav2_dry_run_msgs__msg__AckermannNow * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} nav2_dry_run_msgs__msg__AckermannNow__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__STRUCT_H_
