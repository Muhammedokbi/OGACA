// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from nav2_dry_run_msgs:msg/StableGpsPath.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/stable_gps_path.hpp"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__BUILDER_HPP_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "nav2_dry_run_msgs/msg/detail/stable_gps_path__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace nav2_dry_run_msgs
{

namespace msg
{

namespace builder
{

class Init_StableGpsPath_points
{
public:
  explicit Init_StableGpsPath_points(::nav2_dry_run_msgs::msg::StableGpsPath & msg)
  : msg_(msg)
  {}
  ::nav2_dry_run_msgs::msg::StableGpsPath points(::nav2_dry_run_msgs::msg::StableGpsPath::_points_type arg)
  {
    msg_.points = std::move(arg);
    return std::move(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::StableGpsPath msg_;
};

class Init_StableGpsPath_total_length_m
{
public:
  explicit Init_StableGpsPath_total_length_m(::nav2_dry_run_msgs::msg::StableGpsPath & msg)
  : msg_(msg)
  {}
  Init_StableGpsPath_points total_length_m(::nav2_dry_run_msgs::msg::StableGpsPath::_total_length_m_type arg)
  {
    msg_.total_length_m = std::move(arg);
    return Init_StableGpsPath_points(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::StableGpsPath msg_;
};

class Init_StableGpsPath_source_frame
{
public:
  explicit Init_StableGpsPath_source_frame(::nav2_dry_run_msgs::msg::StableGpsPath & msg)
  : msg_(msg)
  {}
  Init_StableGpsPath_total_length_m source_frame(::nav2_dry_run_msgs::msg::StableGpsPath::_source_frame_type arg)
  {
    msg_.source_frame = std::move(arg);
    return Init_StableGpsPath_total_length_m(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::StableGpsPath msg_;
};

class Init_StableGpsPath_route_id
{
public:
  explicit Init_StableGpsPath_route_id(::nav2_dry_run_msgs::msg::StableGpsPath & msg)
  : msg_(msg)
  {}
  Init_StableGpsPath_source_frame route_id(::nav2_dry_run_msgs::msg::StableGpsPath::_route_id_type arg)
  {
    msg_.route_id = std::move(arg);
    return Init_StableGpsPath_source_frame(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::StableGpsPath msg_;
};

class Init_StableGpsPath_header
{
public:
  Init_StableGpsPath_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_StableGpsPath_route_id header(::nav2_dry_run_msgs::msg::StableGpsPath::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_StableGpsPath_route_id(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::StableGpsPath msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::nav2_dry_run_msgs::msg::StableGpsPath>()
{
  return nav2_dry_run_msgs::msg::builder::Init_StableGpsPath_header();
}

}  // namespace nav2_dry_run_msgs

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__BUILDER_HPP_
