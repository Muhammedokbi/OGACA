// generated from rosidl_typesupport_cpp/resource/idl__type_support.cpp.em
// with input from nav2_dry_run_msgs:msg/AckermannNow.idl
// generated code does not contain a copyright notice

#include "cstddef"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "nav2_dry_run_msgs/msg/detail/ackermann_now__functions.h"
#include "nav2_dry_run_msgs/msg/detail/ackermann_now__struct.hpp"
#include "rosidl_typesupport_cpp/identifier.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
#include "rosidl_typesupport_cpp/visibility_control.h"
#include "rosidl_typesupport_interface/macros.h"

namespace nav2_dry_run_msgs
{

namespace msg
{

namespace rosidl_typesupport_cpp
{

typedef struct _AckermannNow_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _AckermannNow_type_support_ids_t;

static const _AckermannNow_type_support_ids_t _AckermannNow_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _AckermannNow_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _AckermannNow_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _AckermannNow_type_support_symbol_names_t _AckermannNow_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, nav2_dry_run_msgs, msg, AckermannNow)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, nav2_dry_run_msgs, msg, AckermannNow)),
  }
};

typedef struct _AckermannNow_type_support_data_t
{
  void * data[2];
} _AckermannNow_type_support_data_t;

static _AckermannNow_type_support_data_t _AckermannNow_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _AckermannNow_message_typesupport_map = {
  2,
  "nav2_dry_run_msgs",
  &_AckermannNow_message_typesupport_ids.typesupport_identifier[0],
  &_AckermannNow_message_typesupport_symbol_names.symbol_name[0],
  &_AckermannNow_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t AckermannNow_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_AckermannNow_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
  &nav2_dry_run_msgs__msg__AckermannNow__get_type_hash,
  &nav2_dry_run_msgs__msg__AckermannNow__get_type_description,
  &nav2_dry_run_msgs__msg__AckermannNow__get_type_description_sources,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace msg

}  // namespace nav2_dry_run_msgs

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<nav2_dry_run_msgs::msg::AckermannNow>()
{
  return &::nav2_dry_run_msgs::msg::rosidl_typesupport_cpp::AckermannNow_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, nav2_dry_run_msgs, msg, AckermannNow)() {
  return get_message_type_support_handle<nav2_dry_run_msgs::msg::AckermannNow>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp
