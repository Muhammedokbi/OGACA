// generated from rosidl_typesupport_fastrtps_c/resource/idl__rosidl_typesupport_fastrtps_c.h.em
// with input from nav2_dry_run_msgs:msg/StableGpsPath.idl
// generated code does not contain a copyright notice
#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_


#include <stddef.h>
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "nav2_dry_run_msgs/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "nav2_dry_run_msgs/msg/detail/stable_gps_path__struct.h"
#include "fastcdr/Cdr.h"

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_nav2_dry_run_msgs
bool cdr_serialize_nav2_dry_run_msgs__msg__StableGpsPath(
  const nav2_dry_run_msgs__msg__StableGpsPath * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_nav2_dry_run_msgs
bool cdr_deserialize_nav2_dry_run_msgs__msg__StableGpsPath(
  eprosima::fastcdr::Cdr &,
  nav2_dry_run_msgs__msg__StableGpsPath * ros_message);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_nav2_dry_run_msgs
size_t get_serialized_size_nav2_dry_run_msgs__msg__StableGpsPath(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_nav2_dry_run_msgs
size_t max_serialized_size_nav2_dry_run_msgs__msg__StableGpsPath(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_nav2_dry_run_msgs
bool cdr_serialize_key_nav2_dry_run_msgs__msg__StableGpsPath(
  const nav2_dry_run_msgs__msg__StableGpsPath * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_nav2_dry_run_msgs
size_t get_serialized_size_key_nav2_dry_run_msgs__msg__StableGpsPath(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_nav2_dry_run_msgs
size_t max_serialized_size_key_nav2_dry_run_msgs__msg__StableGpsPath(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_nav2_dry_run_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, nav2_dry_run_msgs, msg, StableGpsPath)();

#ifdef __cplusplus
}
#endif

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
