// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from nav2_dry_run_msgs:msg/MerveCommand.idl
// generated code does not contain a copyright notice
#include "nav2_dry_run_msgs/msg/detail/merve_command__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `state`
// Member `direction`
// Member `steering_direction`
// Member `yaw_direction`
// Member `summary`
#include "rosidl_runtime_c/string_functions.h"

bool
nav2_dry_run_msgs__msg__MerveCommand__init(nav2_dry_run_msgs__msg__MerveCommand * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    nav2_dry_run_msgs__msg__MerveCommand__fini(msg);
    return false;
  }
  // state
  if (!rosidl_runtime_c__String__init(&msg->state)) {
    nav2_dry_run_msgs__msg__MerveCommand__fini(msg);
    return false;
  }
  // has_command
  // ackermann_valid
  // direction
  if (!rosidl_runtime_c__String__init(&msg->direction)) {
    nav2_dry_run_msgs__msg__MerveCommand__fini(msg);
    return false;
  }
  // speed_mps
  // steering_direction
  if (!rosidl_runtime_c__String__init(&msg->steering_direction)) {
    nav2_dry_run_msgs__msg__MerveCommand__fini(msg);
    return false;
  }
  // steering_angle_deg
  // yaw_direction
  if (!rosidl_runtime_c__String__init(&msg->yaw_direction)) {
    nav2_dry_run_msgs__msg__MerveCommand__fini(msg);
    return false;
  }
  // yaw_rate_deg_s
  // turn_radius_m
  // linear_x_mps
  // angular_z_radps
  // summary
  if (!rosidl_runtime_c__String__init(&msg->summary)) {
    nav2_dry_run_msgs__msg__MerveCommand__fini(msg);
    return false;
  }
  return true;
}

void
nav2_dry_run_msgs__msg__MerveCommand__fini(nav2_dry_run_msgs__msg__MerveCommand * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // state
  rosidl_runtime_c__String__fini(&msg->state);
  // has_command
  // ackermann_valid
  // direction
  rosidl_runtime_c__String__fini(&msg->direction);
  // speed_mps
  // steering_direction
  rosidl_runtime_c__String__fini(&msg->steering_direction);
  // steering_angle_deg
  // yaw_direction
  rosidl_runtime_c__String__fini(&msg->yaw_direction);
  // yaw_rate_deg_s
  // turn_radius_m
  // linear_x_mps
  // angular_z_radps
  // summary
  rosidl_runtime_c__String__fini(&msg->summary);
}

bool
nav2_dry_run_msgs__msg__MerveCommand__are_equal(const nav2_dry_run_msgs__msg__MerveCommand * lhs, const nav2_dry_run_msgs__msg__MerveCommand * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // state
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->state), &(rhs->state)))
  {
    return false;
  }
  // has_command
  if (lhs->has_command != rhs->has_command) {
    return false;
  }
  // ackermann_valid
  if (lhs->ackermann_valid != rhs->ackermann_valid) {
    return false;
  }
  // direction
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->direction), &(rhs->direction)))
  {
    return false;
  }
  // speed_mps
  if (lhs->speed_mps != rhs->speed_mps) {
    return false;
  }
  // steering_direction
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->steering_direction), &(rhs->steering_direction)))
  {
    return false;
  }
  // steering_angle_deg
  if (lhs->steering_angle_deg != rhs->steering_angle_deg) {
    return false;
  }
  // yaw_direction
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->yaw_direction), &(rhs->yaw_direction)))
  {
    return false;
  }
  // yaw_rate_deg_s
  if (lhs->yaw_rate_deg_s != rhs->yaw_rate_deg_s) {
    return false;
  }
  // turn_radius_m
  if (lhs->turn_radius_m != rhs->turn_radius_m) {
    return false;
  }
  // linear_x_mps
  if (lhs->linear_x_mps != rhs->linear_x_mps) {
    return false;
  }
  // angular_z_radps
  if (lhs->angular_z_radps != rhs->angular_z_radps) {
    return false;
  }
  // summary
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->summary), &(rhs->summary)))
  {
    return false;
  }
  return true;
}

bool
nav2_dry_run_msgs__msg__MerveCommand__copy(
  const nav2_dry_run_msgs__msg__MerveCommand * input,
  nav2_dry_run_msgs__msg__MerveCommand * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // state
  if (!rosidl_runtime_c__String__copy(
      &(input->state), &(output->state)))
  {
    return false;
  }
  // has_command
  output->has_command = input->has_command;
  // ackermann_valid
  output->ackermann_valid = input->ackermann_valid;
  // direction
  if (!rosidl_runtime_c__String__copy(
      &(input->direction), &(output->direction)))
  {
    return false;
  }
  // speed_mps
  output->speed_mps = input->speed_mps;
  // steering_direction
  if (!rosidl_runtime_c__String__copy(
      &(input->steering_direction), &(output->steering_direction)))
  {
    return false;
  }
  // steering_angle_deg
  output->steering_angle_deg = input->steering_angle_deg;
  // yaw_direction
  if (!rosidl_runtime_c__String__copy(
      &(input->yaw_direction), &(output->yaw_direction)))
  {
    return false;
  }
  // yaw_rate_deg_s
  output->yaw_rate_deg_s = input->yaw_rate_deg_s;
  // turn_radius_m
  output->turn_radius_m = input->turn_radius_m;
  // linear_x_mps
  output->linear_x_mps = input->linear_x_mps;
  // angular_z_radps
  output->angular_z_radps = input->angular_z_radps;
  // summary
  if (!rosidl_runtime_c__String__copy(
      &(input->summary), &(output->summary)))
  {
    return false;
  }
  return true;
}

nav2_dry_run_msgs__msg__MerveCommand *
nav2_dry_run_msgs__msg__MerveCommand__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  nav2_dry_run_msgs__msg__MerveCommand * msg = (nav2_dry_run_msgs__msg__MerveCommand *)allocator.allocate(sizeof(nav2_dry_run_msgs__msg__MerveCommand), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(nav2_dry_run_msgs__msg__MerveCommand));
  bool success = nav2_dry_run_msgs__msg__MerveCommand__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
nav2_dry_run_msgs__msg__MerveCommand__destroy(nav2_dry_run_msgs__msg__MerveCommand * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    nav2_dry_run_msgs__msg__MerveCommand__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
nav2_dry_run_msgs__msg__MerveCommand__Sequence__init(nav2_dry_run_msgs__msg__MerveCommand__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  nav2_dry_run_msgs__msg__MerveCommand * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(nav2_dry_run_msgs__msg__MerveCommand)) {
      return false;
    }
    data = (nav2_dry_run_msgs__msg__MerveCommand *)allocator.zero_allocate(size, sizeof(nav2_dry_run_msgs__msg__MerveCommand), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = nav2_dry_run_msgs__msg__MerveCommand__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        nav2_dry_run_msgs__msg__MerveCommand__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
nav2_dry_run_msgs__msg__MerveCommand__Sequence__fini(nav2_dry_run_msgs__msg__MerveCommand__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      nav2_dry_run_msgs__msg__MerveCommand__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

nav2_dry_run_msgs__msg__MerveCommand__Sequence *
nav2_dry_run_msgs__msg__MerveCommand__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  nav2_dry_run_msgs__msg__MerveCommand__Sequence * array = (nav2_dry_run_msgs__msg__MerveCommand__Sequence *)allocator.allocate(sizeof(nav2_dry_run_msgs__msg__MerveCommand__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = nav2_dry_run_msgs__msg__MerveCommand__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
nav2_dry_run_msgs__msg__MerveCommand__Sequence__destroy(nav2_dry_run_msgs__msg__MerveCommand__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    nav2_dry_run_msgs__msg__MerveCommand__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
nav2_dry_run_msgs__msg__MerveCommand__Sequence__are_equal(const nav2_dry_run_msgs__msg__MerveCommand__Sequence * lhs, const nav2_dry_run_msgs__msg__MerveCommand__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!nav2_dry_run_msgs__msg__MerveCommand__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
nav2_dry_run_msgs__msg__MerveCommand__Sequence__copy(
  const nav2_dry_run_msgs__msg__MerveCommand__Sequence * input,
  nav2_dry_run_msgs__msg__MerveCommand__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(nav2_dry_run_msgs__msg__MerveCommand)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(nav2_dry_run_msgs__msg__MerveCommand);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    nav2_dry_run_msgs__msg__MerveCommand * data =
      (nav2_dry_run_msgs__msg__MerveCommand *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!nav2_dry_run_msgs__msg__MerveCommand__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          nav2_dry_run_msgs__msg__MerveCommand__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!nav2_dry_run_msgs__msg__MerveCommand__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
