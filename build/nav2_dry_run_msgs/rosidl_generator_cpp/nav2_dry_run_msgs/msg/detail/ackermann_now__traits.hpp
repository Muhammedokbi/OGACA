// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from nav2_dry_run_msgs:msg/AckermannNow.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/ackermann_now.hpp"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__TRAITS_HPP_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "nav2_dry_run_msgs/msg/detail/ackermann_now__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace nav2_dry_run_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const AckermannNow & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: right_wheel_angle
  {
    out << "right_wheel_angle: ";
    rosidl_generator_traits::value_to_yaml(msg.right_wheel_angle, out);
    out << ", ";
  }

  // member: left_wheel_angle
  {
    out << "left_wheel_angle: ";
    rosidl_generator_traits::value_to_yaml(msg.left_wheel_angle, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const AckermannNow & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: header
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "header:\n";
    to_block_style_yaml(msg.header, out, indentation + 2);
  }

  // member: right_wheel_angle
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_wheel_angle: ";
    rosidl_generator_traits::value_to_yaml(msg.right_wheel_angle, out);
    out << "\n";
  }

  // member: left_wheel_angle
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_wheel_angle: ";
    rosidl_generator_traits::value_to_yaml(msg.left_wheel_angle, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const AckermannNow & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace nav2_dry_run_msgs

namespace rosidl_generator_traits
{

[[deprecated("use nav2_dry_run_msgs::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const nav2_dry_run_msgs::msg::AckermannNow & msg,
  std::ostream & out, size_t indentation = 0)
{
  nav2_dry_run_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use nav2_dry_run_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const nav2_dry_run_msgs::msg::AckermannNow & msg)
{
  return nav2_dry_run_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<nav2_dry_run_msgs::msg::AckermannNow>()
{
  return "nav2_dry_run_msgs::msg::AckermannNow";
}

template<>
inline const char * name<nav2_dry_run_msgs::msg::AckermannNow>()
{
  return "nav2_dry_run_msgs/msg/AckermannNow";
}

template<>
struct has_fixed_size<nav2_dry_run_msgs::msg::AckermannNow>
  : std::integral_constant<bool, has_fixed_size<std_msgs::msg::Header>::value> {};

template<>
struct has_bounded_size<nav2_dry_run_msgs::msg::AckermannNow>
  : std::integral_constant<bool, has_bounded_size<std_msgs::msg::Header>::value> {};

template<>
struct is_message<nav2_dry_run_msgs::msg::AckermannNow>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__TRAITS_HPP_
