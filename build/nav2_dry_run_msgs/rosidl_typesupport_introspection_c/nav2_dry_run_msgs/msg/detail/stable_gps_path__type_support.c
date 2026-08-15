// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from nav2_dry_run_msgs:msg/StableGpsPath.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "nav2_dry_run_msgs/msg/detail/stable_gps_path__rosidl_typesupport_introspection_c.h"
#include "nav2_dry_run_msgs/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "nav2_dry_run_msgs/msg/detail/stable_gps_path__functions.h"
#include "nav2_dry_run_msgs/msg/detail/stable_gps_path__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `source_frame`
#include "rosidl_runtime_c/string_functions.h"
// Member `points`
#include "sensor_msgs/msg/nav_sat_fix.h"
// Member `points`
#include "sensor_msgs/msg/detail/nav_sat_fix__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  nav2_dry_run_msgs__msg__StableGpsPath__init(message_memory);
}

void nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_fini_function(void * message_memory)
{
  nav2_dry_run_msgs__msg__StableGpsPath__fini(message_memory);
}

size_t nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__size_function__StableGpsPath__points(
  const void * untyped_member)
{
  const sensor_msgs__msg__NavSatFix__Sequence * member =
    (const sensor_msgs__msg__NavSatFix__Sequence *)(untyped_member);
  return member->size;
}

const void * nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__get_const_function__StableGpsPath__points(
  const void * untyped_member, size_t index)
{
  const sensor_msgs__msg__NavSatFix__Sequence * member =
    (const sensor_msgs__msg__NavSatFix__Sequence *)(untyped_member);
  return &member->data[index];
}

void * nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__get_function__StableGpsPath__points(
  void * untyped_member, size_t index)
{
  sensor_msgs__msg__NavSatFix__Sequence * member =
    (sensor_msgs__msg__NavSatFix__Sequence *)(untyped_member);
  return &member->data[index];
}

void nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__fetch_function__StableGpsPath__points(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const sensor_msgs__msg__NavSatFix * item =
    ((const sensor_msgs__msg__NavSatFix *)
    nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__get_const_function__StableGpsPath__points(untyped_member, index));
  sensor_msgs__msg__NavSatFix * value =
    (sensor_msgs__msg__NavSatFix *)(untyped_value);
  *value = *item;
}

void nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__assign_function__StableGpsPath__points(
  void * untyped_member, size_t index, const void * untyped_value)
{
  sensor_msgs__msg__NavSatFix * item =
    ((sensor_msgs__msg__NavSatFix *)
    nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__get_function__StableGpsPath__points(untyped_member, index));
  const sensor_msgs__msg__NavSatFix * value =
    (const sensor_msgs__msg__NavSatFix *)(untyped_value);
  *item = *value;
}

bool nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__resize_function__StableGpsPath__points(
  void * untyped_member, size_t size)
{
  sensor_msgs__msg__NavSatFix__Sequence * member =
    (sensor_msgs__msg__NavSatFix__Sequence *)(untyped_member);
  sensor_msgs__msg__NavSatFix__Sequence__fini(member);
  return sensor_msgs__msg__NavSatFix__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_member_array[5] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(nav2_dry_run_msgs__msg__StableGpsPath, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "route_id",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_UINT32,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(nav2_dry_run_msgs__msg__StableGpsPath, route_id),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "source_frame",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(nav2_dry_run_msgs__msg__StableGpsPath, source_frame),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "total_length_m",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is key
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(nav2_dry_run_msgs__msg__StableGpsPath, total_length_m),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "points",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is key
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(nav2_dry_run_msgs__msg__StableGpsPath, points),  // bytes offset in struct
    NULL,  // default value
    nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__size_function__StableGpsPath__points,  // size() function pointer
    nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__get_const_function__StableGpsPath__points,  // get_const(index) function pointer
    nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__get_function__StableGpsPath__points,  // get(index) function pointer
    nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__fetch_function__StableGpsPath__points,  // fetch(index, &value) function pointer
    nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__assign_function__StableGpsPath__points,  // assign(index, value) function pointer
    nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__resize_function__StableGpsPath__points  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_members = {
  "nav2_dry_run_msgs__msg",  // message namespace
  "StableGpsPath",  // message name
  5,  // number of fields
  sizeof(nav2_dry_run_msgs__msg__StableGpsPath),
  false,  // has_any_key_member_
  nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_member_array,  // message members
  nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_init_function,  // function to initialize message memory (memory has to be allocated)
  nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_type_support_handle = {
  0,
  &nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_members,
  get_message_typesupport_handle_function,
  &nav2_dry_run_msgs__msg__StableGpsPath__get_type_hash,
  &nav2_dry_run_msgs__msg__StableGpsPath__get_type_description,
  &nav2_dry_run_msgs__msg__StableGpsPath__get_type_description_sources,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_nav2_dry_run_msgs
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, nav2_dry_run_msgs, msg, StableGpsPath)() {
  nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_member_array[4].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, sensor_msgs, msg, NavSatFix)();
  if (!nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_type_support_handle.typesupport_identifier) {
    nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &nav2_dry_run_msgs__msg__StableGpsPath__rosidl_typesupport_introspection_c__StableGpsPath_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
