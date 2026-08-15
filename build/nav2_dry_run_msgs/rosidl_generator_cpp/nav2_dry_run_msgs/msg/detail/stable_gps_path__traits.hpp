// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from nav2_dry_run_msgs:msg/StableGpsPath.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/stable_gps_path.hpp"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__TRAITS_HPP_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "nav2_dry_run_msgs/msg/detail/stable_gps_path__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"
// Member 'points'
#include "sensor_msgs/msg/detail/nav_sat_fix__traits.hpp"

namespace nav2_dry_run_msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const StableGpsPath & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: route_id
  {
    out << "route_id: ";
    rosidl_generator_traits::value_to_yaml(msg.route_id, out);
    out << ", ";
  }

  // member: source_frame
  {
    out << "source_frame: ";
    rosidl_generator_traits::value_to_yaml(msg.source_frame, out);
    out << ", ";
  }

  // member: total_length_m
  {
    out << "total_length_m: ";
    rosidl_generator_traits::value_to_yaml(msg.total_length_m, out);
    out << ", ";
  }

  // member: points
  {
    if (msg.points.size() == 0) {
      out << "points: []";
    } else {
      out << "points: [";
      size_t pending_items = msg.points.size();
      for (auto item : msg.points) {
        to_flow_style_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const StableGpsPath & msg,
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

  // member: route_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "route_id: ";
    rosidl_generator_traits::value_to_yaml(msg.route_id, out);
    out << "\n";
  }

  // member: source_frame
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "source_frame: ";
    rosidl_generator_traits::value_to_yaml(msg.source_frame, out);
    out << "\n";
  }

  // member: total_length_m
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "total_length_m: ";
    rosidl_generator_traits::value_to_yaml(msg.total_length_m, out);
    out << "\n";
  }

  // member: points
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.points.size() == 0) {
      out << "points: []\n";
    } else {
      out << "points:\n";
      for (auto item : msg.points) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const StableGpsPath & msg, bool use_flow_style = false)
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
  const nav2_dry_run_msgs::msg::StableGpsPath & msg,
  std::ostream & out, size_t indentation = 0)
{
  nav2_dry_run_msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use nav2_dry_run_msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const nav2_dry_run_msgs::msg::StableGpsPath & msg)
{
  return nav2_dry_run_msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<nav2_dry_run_msgs::msg::StableGpsPath>()
{
  return "nav2_dry_run_msgs::msg::StableGpsPath";
}

template<>
inline const char * name<nav2_dry_run_msgs::msg::StableGpsPath>()
{
  return "nav2_dry_run_msgs/msg/StableGpsPath";
}

template<>
struct has_fixed_size<nav2_dry_run_msgs::msg::StableGpsPath>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<nav2_dry_run_msgs::msg::StableGpsPath>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<nav2_dry_run_msgs::msg::StableGpsPath>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__TRAITS_HPP_
