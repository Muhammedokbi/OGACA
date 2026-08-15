// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from nav2_dry_run_msgs:msg/MerveCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/merve_command.hpp"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__BUILDER_HPP_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "nav2_dry_run_msgs/msg/detail/merve_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace nav2_dry_run_msgs
{

namespace msg
{

namespace builder
{

class Init_MerveCommand_summary
{
public:
  explicit Init_MerveCommand_summary(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  ::nav2_dry_run_msgs::msg::MerveCommand summary(::nav2_dry_run_msgs::msg::MerveCommand::_summary_type arg)
  {
    msg_.summary = std::move(arg);
    return std::move(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_angular_z_radps
{
public:
  explicit Init_MerveCommand_angular_z_radps(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_summary angular_z_radps(::nav2_dry_run_msgs::msg::MerveCommand::_angular_z_radps_type arg)
  {
    msg_.angular_z_radps = std::move(arg);
    return Init_MerveCommand_summary(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_linear_x_mps
{
public:
  explicit Init_MerveCommand_linear_x_mps(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_angular_z_radps linear_x_mps(::nav2_dry_run_msgs::msg::MerveCommand::_linear_x_mps_type arg)
  {
    msg_.linear_x_mps = std::move(arg);
    return Init_MerveCommand_angular_z_radps(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_turn_radius_m
{
public:
  explicit Init_MerveCommand_turn_radius_m(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_linear_x_mps turn_radius_m(::nav2_dry_run_msgs::msg::MerveCommand::_turn_radius_m_type arg)
  {
    msg_.turn_radius_m = std::move(arg);
    return Init_MerveCommand_linear_x_mps(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_yaw_rate_deg_s
{
public:
  explicit Init_MerveCommand_yaw_rate_deg_s(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_turn_radius_m yaw_rate_deg_s(::nav2_dry_run_msgs::msg::MerveCommand::_yaw_rate_deg_s_type arg)
  {
    msg_.yaw_rate_deg_s = std::move(arg);
    return Init_MerveCommand_turn_radius_m(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_yaw_direction
{
public:
  explicit Init_MerveCommand_yaw_direction(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_yaw_rate_deg_s yaw_direction(::nav2_dry_run_msgs::msg::MerveCommand::_yaw_direction_type arg)
  {
    msg_.yaw_direction = std::move(arg);
    return Init_MerveCommand_yaw_rate_deg_s(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_steering_angle_deg
{
public:
  explicit Init_MerveCommand_steering_angle_deg(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_yaw_direction steering_angle_deg(::nav2_dry_run_msgs::msg::MerveCommand::_steering_angle_deg_type arg)
  {
    msg_.steering_angle_deg = std::move(arg);
    return Init_MerveCommand_yaw_direction(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_steering_direction
{
public:
  explicit Init_MerveCommand_steering_direction(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_steering_angle_deg steering_direction(::nav2_dry_run_msgs::msg::MerveCommand::_steering_direction_type arg)
  {
    msg_.steering_direction = std::move(arg);
    return Init_MerveCommand_steering_angle_deg(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_speed_mps
{
public:
  explicit Init_MerveCommand_speed_mps(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_steering_direction speed_mps(::nav2_dry_run_msgs::msg::MerveCommand::_speed_mps_type arg)
  {
    msg_.speed_mps = std::move(arg);
    return Init_MerveCommand_steering_direction(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_direction
{
public:
  explicit Init_MerveCommand_direction(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_speed_mps direction(::nav2_dry_run_msgs::msg::MerveCommand::_direction_type arg)
  {
    msg_.direction = std::move(arg);
    return Init_MerveCommand_speed_mps(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_ackermann_valid
{
public:
  explicit Init_MerveCommand_ackermann_valid(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_direction ackermann_valid(::nav2_dry_run_msgs::msg::MerveCommand::_ackermann_valid_type arg)
  {
    msg_.ackermann_valid = std::move(arg);
    return Init_MerveCommand_direction(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_has_command
{
public:
  explicit Init_MerveCommand_has_command(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_ackermann_valid has_command(::nav2_dry_run_msgs::msg::MerveCommand::_has_command_type arg)
  {
    msg_.has_command = std::move(arg);
    return Init_MerveCommand_ackermann_valid(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_state
{
public:
  explicit Init_MerveCommand_state(::nav2_dry_run_msgs::msg::MerveCommand & msg)
  : msg_(msg)
  {}
  Init_MerveCommand_has_command state(::nav2_dry_run_msgs::msg::MerveCommand::_state_type arg)
  {
    msg_.state = std::move(arg);
    return Init_MerveCommand_has_command(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

class Init_MerveCommand_header
{
public:
  Init_MerveCommand_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_MerveCommand_state header(::nav2_dry_run_msgs::msg::MerveCommand::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_MerveCommand_state(msg_);
  }

private:
  ::nav2_dry_run_msgs::msg::MerveCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::nav2_dry_run_msgs::msg::MerveCommand>()
{
  return nav2_dry_run_msgs::msg::builder::Init_MerveCommand_header();
}

}  // namespace nav2_dry_run_msgs

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__BUILDER_HPP_
