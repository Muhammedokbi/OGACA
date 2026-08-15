// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from nav2_dry_run_msgs:msg/MerveCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/merve_command.hpp"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__TRAITS_HPP_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "nav2_dry_run_msgs/msg/detail/merve_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace nav2_dry_run_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const MerveCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: state
  {
    out << "state: ";
    rosidl_generator_traits::value_to_yaml(msg.state, out);
    out << ", ";
  }

  // member: has_command
  {
    out << "has_command: ";
    rosidl_generator_traits::value_to_yaml(msg.has_command, out);
    out << ", ";
  }

  // member: ackermann_valid
  {
    out << "ackermann_valid: ";
    rosidl_generator_traits::value_to_yaml(msg.ackermann_valid, out);
    out << ", ";
  }

  // member: direction
  {
    out << "direction: ";
    rosidl_generator_traits::value_to_yaml(msg.direction, out);
    out << ", ";
  }

  // member: speed_mps
  {
    out << "speed_mps: ";
    rosidl_generator_traits::value_to_yaml(msg.speed_mps, out);
    out << ", ";
  }

  // member: steering_direction
  {
    out << "steering_direction: ";
    rosidl_generator_traits::value_to_yaml(msg.steering_direction, out);
    out << ", ";
  }

  // member: steering_angle_deg
  {
    out << "steering_angle_deg: ";
    rosidl_generator_traits::value_to_yaml(msg.steering_angle_deg, out);
    out << ", ";
  }

  // member: yaw_direction
  {
    out << "yaw_direction: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw_direction, out);
    out << ", ";
  }

  // member: yaw_rate_deg_s
  {
    out << "yaw_rate_deg_s: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw_rate_deg_s, out);
    out << ", ";
  }

  // member: turn_radius_m
  {
    out << "turn_radius_m: ";
    rosidl_generator_traits::value_to_yaml(msg.turn_radius_m, out);
    out << ", ";
  }

  // member: linear_x_mps
  {
    out << "linear_x_mps: ";
    rosidl_generator_traits::value_to_yaml(msg.linear_x_mps, out);
    out << ", ";
  }

  // member: angular_z_radps
  {
    out << "angular_z_radps: ";
    rosidl_generator_traits::value_to_yaml(msg.angular_z_radps, out);
    out << ", ";
  }

  // member: summary
  {
    out << "summary: ";
    rosidl_generator_traits::value_to_yaml(msg.summary, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const MerveCommand & msg,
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

  // member: state
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "state: ";
    rosidl_generator_traits::value_to_yaml(msg.state, out);
    out << "\n";
  }

  // member: has_command
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "has_command: ";
    rosidl_generator_traits::value_to_yaml(msg.has_command, out);
    out << "\n";
  }

  // member: ackermann_valid
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "ackermann_valid: ";
    rosidl_generator_traits::value_to_yaml(msg.ackermann_valid, out);
    out << "\n";
  }

  // member: direction
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "direction: ";
    rosidl_generator_traits::value_to_yaml(msg.direction, out);
    out << "\n";
  }

  // member: speed_mps
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "speed_mps: ";
    rosidl_generator_traits::value_to_yaml(msg.speed_mps, out);
    out << "\n";
  }

  // member: steering_direction
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "steering_direction: ";
    rosidl_generator_traits::value_to_yaml(msg.steering_direction, out);
    out << "\n";
  }

  // member: steering_angle_deg
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "steering_angle_deg: ";
    rosidl_generator_traits::value_to_yaml(msg.steering_angle_deg, out);
    out << "\n";
  }

  // member: yaw_direction
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "yaw_direction: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw_direction, out);
    out << "\n";
  }

  // member: yaw_rate_deg_s
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "yaw_rate_deg_s: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw_rate_deg_s, out);
    out << "\n";
  }

  // member: turn_radius_m
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "turn_radius_m: ";
    rosidl_generator_traits::value_to_yaml(msg.turn_radius_m, out);
    out << "\n";
  }

  // member: linear_x_mps
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "linear_x_mps: ";
    rosidl_generator_traits::value_to_yaml(msg.linear_x_mps, out);
    out << "\n";
  }

  // member: angular_z_radps
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "angular_z_radps: ";
    rosidl_generator_traits::value_to_yaml(msg.angular_z_radps, out);
    out << "\n";
  }

  // member: summary
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "summary: ";
    rosidl_generator_traits::value_to_yaml(msg.summary, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const MerveCommand & msg, bool use_flow_style = false)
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
  const nav2_dry_run_msgs::msg::MerveCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  nav2_dry_run_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use nav2_dry_run_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const nav2_dry_run_msgs::msg::MerveCommand & msg)
{
  return nav2_dry_run_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<nav2_dry_run_msgs::msg::MerveCommand>()
{
  return "nav2_dry_run_msgs::msg::MerveCommand";
}

template<>
inline const char * name<nav2_dry_run_msgs::msg::MerveCommand>()
{
  return "nav2_dry_run_msgs/msg/MerveCommand";
}

template<>
struct has_fixed_size<nav2_dry_run_msgs::msg::MerveCommand>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<nav2_dry_run_msgs::msg::MerveCommand>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<nav2_dry_run_msgs::msg::MerveCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__TRAITS_HPP_
