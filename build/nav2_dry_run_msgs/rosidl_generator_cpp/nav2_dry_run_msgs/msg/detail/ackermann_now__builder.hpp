// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from nav2_dry_run_msgs:msg/AckermannNow.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/ackermann_now.hpp"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__BUILDER_HPP_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "nav2_dry_run_msgs/msg/detail/ackermann_now__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace nav2_dry_run_msgs
{

namespace msg
{

namespace builder
{

class Init_AckermannNow_left_wheel_angle
{
public:
  explicit Init_AckermannNow_left_wheel_angle(::nav2_dry_run_msgs::msg::AckermannNow & msg)
  : msg_(msg)
  {}
  ::nav2_dry_run_msgs::msg::AckermannNow left_wheel_angle(::nav2_dry_run_msgs::msg::AckermannNow::_left_wheel_angle_type arg)
  {
    msg_.left_wheel_angle = std::move(arg);
    return std::move(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::AckermannNow msg_;
};

class Init_AckermannNow_right_wheel_angle
{
public:
  explicit Init_AckermannNow_right_wheel_angle(::nav2_dry_run_msgs::msg::AckermannNow & msg)
  : msg_(msg)
  {}
  Init_AckermannNow_left_wheel_angle right_wheel_angle(::nav2_dry_run_msgs::msg::AckermannNow::_right_wheel_angle_type arg)
  {
    msg_.right_wheel_angle = std::move(arg);
    return Init_AckermannNow_left_wheel_angle(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::AckermannNow msg_;
};

class Init_AckermannNow_header
{
public:
  Init_AckermannNow_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_AckermannNow_right_wheel_angle header(::nav2_dry_run_msgs::msg::AckermannNow::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_AckermannNow_right_wheel_angle(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::AckermannNow msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::nav2_dry_run_msgs::msg::AckermannNow>()
{
  return nav2_dry_run_msgs::msg::builder::Init_AckermannNow_header();
}

}  // namespace nav2_dry_run_msgs

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__BUILDER_HPP_
