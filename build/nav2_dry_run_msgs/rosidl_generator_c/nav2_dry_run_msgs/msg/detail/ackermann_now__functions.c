// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from nav2_dry_run_msgs:msg/AckermannNow.idl
// generated code does not contain a copyright notice
#include "nav2_dry_run_msgs/msg/detail/ackermann_now__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"

bool
nav2_dry_run_msgs__msg__AckermannNow__init(nav2_dry_run_msgs__msg__AckermannNow * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    nav2_dry_run_msgs__msg__AckermannNow__fini(msg);
    return false;
  }
  // right_wheel_angle
  // left_wheel_angle
  return true;
}

void
nav2_dry_run_msgs__msg__AckermannNow__fini(nav2_dry_run_msgs__msg__AckermannNow * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // right_wheel_angle
  // left_wheel_angle
}

bool
nav2_dry_run_msgs__msg__AckermannNow__are_equal(const nav2_dry_run_msgs__msg__AckermannNow * lhs, const nav2_dry_run_msgs__msg__AckermannNow * rhs)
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
  // right_wheel_angle
  if (lhs->right_wheel_angle != rhs->right_wheel_angle) {
    return false;
  }
  // left_wheel_angle
  if (lhs->left_wheel_angle != rhs->left_wheel_angle) {
    return false;
  }
  return true;
}

bool
nav2_dry_run_msgs__msg__AckermannNow__copy(
  const nav2_dry_run_msgs__msg__AckermannNow * input,
  nav2_dry_run_msgs__msg__AckermannNow * output)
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
  // right_wheel_angle
  output->right_wheel_angle = input->right_wheel_angle;
  // left_wheel_angle
  output->left_wheel_angle = input->left_wheel_angle;
  return true;
}

nav2_dry_run_msgs__msg__AckermannNow *
nav2_dry_run_msgs__msg__AckermannNow__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  nav2_dry_run_msgs__msg__AckermannNow * msg = (nav2_dry_run_msgs__msg__AckermannNow *)allocator.allocate(sizeof(nav2_dry_run_msgs__msg__AckermannNow), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(nav2_dry_run_msgs__msg__AckermannNow));
  bool success = nav2_dry_run_msgs__msg__AckermannNow__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
nav2_dry_run_msgs__msg__AckermannNow__destroy(nav2_dry_run_msgs__msg__AckermannNow * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    nav2_dry_run_msgs__msg__AckermannNow__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
nav2_dry_run_msgs__msg__AckermannNow__Sequence__init(nav2_dry_run_msgs__msg__AckermannNow__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  nav2_dry_run_msgs__msg__AckermannNow * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(nav2_dry_run_msgs__msg__AckermannNow)) {
      return false;
    }
    data = (nav2_dry_run_msgs__msg__AckermannNow *)allocator.zero_allocate(size, sizeof(nav2_dry_run_msgs__msg__AckermannNow), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = nav2_dry_run_msgs__msg__AckermannNow__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        nav2_dry_run_msgs__msg__AckermannNow__fini(&data[i - 1]);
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
nav2_dry_run_msgs__msg__AckermannNow__Sequence__fini(nav2_dry_run_msgs__msg__AckermannNow__Sequence * array)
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
      nav2_dry_run_msgs__msg__AckermannNow__fini(&array->data[i]);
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

nav2_dry_run_msgs__msg__AckermannNow__Sequence *
nav2_dry_run_msgs__msg__AckermannNow__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  nav2_dry_run_msgs__msg__AckermannNow__Sequence * array = (nav2_dry_run_msgs__msg__AckermannNow__Sequence *)allocator.allocate(sizeof(nav2_dry_run_msgs__msg__AckermannNow__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = nav2_dry_run_msgs__msg__AckermannNow__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
nav2_dry_run_msgs__msg__AckermannNow__Sequence__destroy(nav2_dry_run_msgs__msg__AckermannNow__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    nav2_dry_run_msgs__msg__AckermannNow__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
nav2_dry_run_msgs__msg__AckermannNow__Sequence__are_equal(const nav2_dry_run_msgs__msg__AckermannNow__Sequence * lhs, const nav2_dry_run_msgs__msg__AckermannNow__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!nav2_dry_run_msgs__msg__AckermannNow__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
nav2_dry_run_msgs__msg__AckermannNow__Sequence__copy(
  const nav2_dry_run_msgs__msg__AckermannNow__Sequence * input,
  nav2_dry_run_msgs__msg__AckermannNow__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(nav2_dry_run_msgs__msg__AckermannNow)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(nav2_dry_run_msgs__msg__AckermannNow);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    nav2_dry_run_msgs__msg__AckermannNow * data =
      (nav2_dry_run_msgs__msg__AckermannNow *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!nav2_dry_run_msgs__msg__AckermannNow__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          nav2_dry_run_msgs__msg__AckermannNow__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!nav2_dry_run_msgs__msg__AckermannNow__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
