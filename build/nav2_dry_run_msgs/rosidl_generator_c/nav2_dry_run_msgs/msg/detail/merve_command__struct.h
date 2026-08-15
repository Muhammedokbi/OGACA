// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from nav2_dry_run_msgs:msg/MerveCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/merve_command.h"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__STRUCT_H_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__STRUCT_H_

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
// Member 'state'
// Member 'direction'
// Member 'steering_direction'
// Member 'yaw_direction'
// Member 'summary'
#include "rosidl_runtime_c/string.h"

/// Struct defined in msg/MerveCommand in the package nav2_dry_run_msgs.
typedef struct nav2_dry_run_msgs__msg__MerveCommand
{
  std_msgs__msg__Header header;
  /// WAITING, ACTIVE, STOPPED, STALE, INVALID_ACKERMANN
  rosidl_runtime_c__String state;
  /// True only while a fresh Nav2 Twist command exists and it is meaningful.
  bool has_command;
  /// True when the command is compatible with the Ackermann vehicle model.
  bool ackermann_valid;
  /// İLERİ, GERİ, DUR
  rosidl_runtime_c__String direction;
  /// Absolute vehicle speed.
  double speed_mps;
  /// SOLA, SAĞA, DÜZ
  rosidl_runtime_c__String steering_direction;
  /// Signed equivalent bicycle-model steering angle.
  /// Positive = left, negative = right.
  double steering_angle_deg;
  /// SOLA, SAĞA, DÜZ
  rosidl_runtime_c__String yaw_direction;
  /// Signed yaw rate. Positive = left yaw, negative = right yaw.
  double yaw_rate_deg_s;
  /// Absolute turn radius. Straight motion uses +inf.
  double turn_radius_m;
  /// Original Nav2 command values, preserved for debugging.
  double linear_x_mps;
  double angular_z_radps;
  /// Same human-readable information printed by nav2_command_reporter.
  rosidl_runtime_c__String summary;
} nav2_dry_run_msgs__msg__MerveCommand;

// Struct for a sequence of nav2_dry_run_msgs__msg__MerveCommand.
typedef struct nav2_dry_run_msgs__msg__MerveCommand__Sequence
{
  nav2_dry_run_msgs__msg__MerveCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} nav2_dry_run_msgs__msg__MerveCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__STRUCT_H_
