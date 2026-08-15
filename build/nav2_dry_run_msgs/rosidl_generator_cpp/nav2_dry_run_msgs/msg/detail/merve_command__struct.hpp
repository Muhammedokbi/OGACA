// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from nav2_dry_run_msgs:msg/MerveCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/merve_command.hpp"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__STRUCT_HPP_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__nav2_dry_run_msgs__msg__MerveCommand __attribute__((deprecated))
#else
# define DEPRECATED__nav2_dry_run_msgs__msg__MerveCommand __declspec(deprecated)
#endif

namespace nav2_dry_run_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct MerveCommand_
{
  using Type = MerveCommand_<ContainerAllocator>;

  explicit MerveCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->state = "";
      this->has_command = false;
      this->ackermann_valid = false;
      this->direction = "";
      this->speed_mps = 0.0;
      this->steering_direction = "";
      this->steering_angle_deg = 0.0;
      this->yaw_direction = "";
      this->yaw_rate_deg_s = 0.0;
      this->turn_radius_m = 0.0;
      this->linear_x_mps = 0.0;
      this->angular_z_radps = 0.0;
      this->summary = "";
    }
  }

  explicit MerveCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    state(_alloc),
    direction(_alloc),
    steering_direction(_alloc),
    yaw_direction(_alloc),
    summary(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->state = "";
      this->has_command = false;
      this->ackermann_valid = false;
      this->direction = "";
      this->speed_mps = 0.0;
      this->steering_direction = "";
      this->steering_angle_deg = 0.0;
      this->yaw_direction = "";
      this->yaw_rate_deg_s = 0.0;
      this->turn_radius_m = 0.0;
      this->linear_x_mps = 0.0;
      this->angular_z_radps = 0.0;
      this->summary = "";
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _state_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _state_type state;
  using _has_command_type =
    bool;
  _has_command_type has_command;
  using _ackermann_valid_type =
    bool;
  _ackermann_valid_type ackermann_valid;
  using _direction_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _direction_type direction;
  using _speed_mps_type =
    double;
  _speed_mps_type speed_mps;
  using _steering_direction_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _steering_direction_type steering_direction;
  using _steering_angle_deg_type =
    double;
  _steering_angle_deg_type steering_angle_deg;
  using _yaw_direction_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _yaw_direction_type yaw_direction;
  using _yaw_rate_deg_s_type =
    double;
  _yaw_rate_deg_s_type yaw_rate_deg_s;
  using _turn_radius_m_type =
    double;
  _turn_radius_m_type turn_radius_m;
  using _linear_x_mps_type =
    double;
  _linear_x_mps_type linear_x_mps;
  using _angular_z_radps_type =
    double;
  _angular_z_radps_type angular_z_radps;
  using _summary_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _summary_type summary;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__state(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->state = _arg;
    return *this;
  }
  Type & set__has_command(
    const bool & _arg)
  {
    this->has_command = _arg;
    return *this;
  }
  Type & set__ackermann_valid(
    const bool & _arg)
  {
    this->ackermann_valid = _arg;
    return *this;
  }
  Type & set__direction(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->direction = _arg;
    return *this;
  }
  Type & set__speed_mps(
    const double & _arg)
  {
    this->speed_mps = _arg;
    return *this;
  }
  Type & set__steering_direction(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->steering_direction = _arg;
    return *this;
  }
  Type & set__steering_angle_deg(
    const double & _arg)
  {
    this->steering_angle_deg = _arg;
    return *this;
  }
  Type & set__yaw_direction(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->yaw_direction = _arg;
    return *this;
  }
  Type & set__yaw_rate_deg_s(
    const double & _arg)
  {
    this->yaw_rate_deg_s = _arg;
    return *this;
  }
  Type & set__turn_radius_m(
    const double & _arg)
  {
    this->turn_radius_m = _arg;
    return *this;
  }
  Type & set__linear_x_mps(
    const double & _arg)
  {
    this->linear_x_mps = _arg;
    return *this;
  }
  Type & set__angular_z_radps(
    const double & _arg)
  {
    this->angular_z_radps = _arg;
    return *this;
  }
  Type & set__summary(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->summary = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__nav2_dry_run_msgs__msg__MerveCommand
    std::shared_ptr<nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__nav2_dry_run_msgs__msg__MerveCommand
    std::shared_ptr<nav2_dry_run_msgs::msg::MerveCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const MerveCommand_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->state != other.state) {
      return false;
    }
    if (this->has_command != other.has_command) {
      return false;
    }
    if (this->ackermann_valid != other.ackermann_valid) {
      return false;
    }
    if (this->direction != other.direction) {
      return false;
    }
    if (this->speed_mps != other.speed_mps) {
      return false;
    }
    if (this->steering_direction != other.steering_direction) {
      return false;
    }
    if (this->steering_angle_deg != other.steering_angle_deg) {
      return false;
    }
    if (this->yaw_direction != other.yaw_direction) {
      return false;
    }
    if (this->yaw_rate_deg_s != other.yaw_rate_deg_s) {
      return false;
    }
    if (this->turn_radius_m != other.turn_radius_m) {
      return false;
    }
    if (this->linear_x_mps != other.linear_x_mps) {
      return false;
    }
    if (this->angular_z_radps != other.angular_z_radps) {
      return false;
    }
    if (this->summary != other.summary) {
      return false;
    }
    return true;
  }
  bool operator!=(const MerveCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct MerveCommand_

// alias to use template instance with default allocator
using MerveCommand =
  nav2_dry_run_msgs::msg::MerveCommand_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace nav2_dry_run_msgs

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__MERVE_COMMAND__STRUCT_HPP_
