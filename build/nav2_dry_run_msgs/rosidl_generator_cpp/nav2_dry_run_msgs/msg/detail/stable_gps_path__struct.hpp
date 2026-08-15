// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from nav2_dry_run_msgs:msg/StableGpsPath.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/stable_gps_path.hpp"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__STRUCT_HPP_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__STRUCT_HPP_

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
// Member 'points'
#include "sensor_msgs/msg/detail/nav_sat_fix__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__nav2_dry_run_msgs__msg__StableGpsPath __attribute__((deprecated))
#else
# define DEPRECATED__nav2_dry_run_msgs__msg__StableGpsPath __declspec(deprecated)
#endif

namespace nav2_dry_run_msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct StableGpsPath_
{
  using Type = StableGpsPath_<ContainerAllocator>;

  explicit StableGpsPath_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->route_id = 0ul;
      this->source_frame = "";
      this->total_length_m = 0.0;
    }
  }

  explicit StableGpsPath_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    source_frame(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->route_id = 0ul;
      this->source_frame = "";
      this->total_length_m = 0.0;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _route_id_type =
    uint32_t;
  _route_id_type route_id;
  using _source_frame_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _source_frame_type source_frame;
  using _total_length_m_type =
    double;
  _total_length_m_type total_length_m;
  using _points_type =
    std::vector<sensor_msgs::msg::NavSatFix_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<sensor_msgs::msg::NavSatFix_<ContainerAllocator>>>;
  _points_type points;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__route_id(
    const uint32_t & _arg)
  {
    this->route_id = _arg;
    return *this;
  }
  Type & set__source_frame(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->source_frame = _arg;
    return *this;
  }
  Type & set__total_length_m(
    const double & _arg)
  {
    this->total_length_m = _arg;
    return *this;
  }
  Type & set__points(
    const std::vector<sensor_msgs::msg::NavSatFix_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<sensor_msgs::msg::NavSatFix_<ContainerAllocator>>> & _arg)
  {
    this->points = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator> *;
  using ConstRawPtr =
    const nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__nav2_dry_run_msgs__msg__StableGpsPath
    std::shared_ptr<nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__nav2_dry_run_msgs__msg__StableGpsPath
    std::shared_ptr<nav2_dry_run_msgs::msg::StableGpsPath_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const StableGpsPath_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->route_id != other.route_id) {
      return false;
    }
    if (this->source_frame != other.source_frame) {
      return false;
    }
    if (this->total_length_m != other.total_length_m) {
      return false;
    }
    if (this->points != other.points) {
      return false;
    }
    return true;
  }
  bool operator!=(const StableGpsPath_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct StableGpsPath_

// alias to use template instance with default allocator
using StableGpsPath =
  nav2_dry_run_msgs::msg::StableGpsPath_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace nav2_dry_run_msgs

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__STABLE_GPS_PATH__STRUCT_HPP_
