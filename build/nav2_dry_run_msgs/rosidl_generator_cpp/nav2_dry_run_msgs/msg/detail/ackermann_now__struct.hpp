// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from nav2_dry_run_msgs:msg/AckermannNow.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/ackermann_now.hpp"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__STRUCT_HPP_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__STRUCT_HPP_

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
# define DEPRECATED__nav2_dry_run_msgs__msg__AckermannNow __attribute__((deprecated))
#else
# define DEPRECATED__nav2_dry_run_msgs__msg__AckermannNow __declspec(deprecated)
#endif

namespace nav2_dry_run_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct AckermannNow_
{
  using Type = AckermannNow_<ContainerAllocator>;

  explicit AckermannNow_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->right_wheel_angle = 0.0;
      this->left_wheel_angle = 0.0;
    }
  }

  explicit AckermannNow_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->right_wheel_angle = 0.0;
      this->left_wheel_angle = 0.0;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _right_wheel_angle_type =
    double;
  _right_wheel_angle_type right_wheel_angle;
  using _left_wheel_angle_type =
    double;
  _left_wheel_angle_type left_wheel_angle;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__right_wheel_angle(
    const double & _arg)
  {
    this->right_wheel_angle = _arg;
    return *this;
  }
  Type & set__left_wheel_angle(
    const double & _arg)
  {
    this->left_wheel_angle = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator> *;
  using ConstRawPtr =
    const nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__nav2_dry_run_msgs__msg__AckermannNow
    std::shared_ptr<nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__nav2_dry_run_msgs__msg__AckermannNow
    std::shared_ptr<nav2_dry_run_msgs::msg::AckermannNow_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const AckermannNow_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->right_wheel_angle != other.right_wheel_angle) {
      return false;
    }
    if (this->left_wheel_angle != other.left_wheel_angle) {
      return false;
    }
    return true;
  }
  bool operator!=(const AckermannNow_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct AckermannNow_

// alias to use template instance with default allocator
using AckermannNow =
  nav2_dry_run_msgs::msg::AckermannNow_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace nav2_dry_run_msgs

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__STRUCT_HPP_
