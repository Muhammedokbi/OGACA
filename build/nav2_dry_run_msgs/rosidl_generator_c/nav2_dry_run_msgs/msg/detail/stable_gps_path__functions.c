// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from nav2_dry_run_msgs:msg/StableGpsPath.idl
// generated code does not contain a copyright notice
#include "nav2_dry_run_msgs/msg/detail/stable_gps_path__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `source_frame`
#include "rosidl_runtime_c/string_functions.h"
// Member `points`
#include "sensor_msgs/msg/detail/nav_sat_fix__functions.h"

bool
nav2_dry_run_msgs__msg__StableGpsPath__init(nav2_dry_run_msgs__msg__StableGpsPath * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    nav2_dry_run_msgs__msg__StableGpsPath__fini(msg);
    return false;
  }
  // route_id
  // source_frame
  if (!rosidl_runtime_c__String__init(&msg->source_frame)) {
    nav2_dry_run_msgs__msg__StableGpsPath__fini(msg);
    return false;
  }
  // total_length_m
  // points
  if (!sensor_msgs__msg__NavSatFix__Sequence__init(&msg->points, 0)) {
    nav2_dry_run_msgs__msg__StableGpsPath__fini(msg);
    return false;
  }
  return true;
}

void
nav2_dry_run_msgs__msg__StableGpsPath__fini(nav2_dry_run_msgs__msg__StableGpsPath * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // route_id
  // source_frame
  rosidl_runtime_c__String__fini(&msg->source_frame);
  // total_length_m
  // points
  sensor_msgs__msg__NavSatFix__Sequence__fini(&msg->points);
}

bool
nav2_dry_run_msgs__msg__StableGpsPath__are_equal(const nav2_dry_run_msgs__msg__StableGpsPath * lhs, const nav2_dry_run_msgs__msg__StableGpsPath * rhs)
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
  // route_id
  if (lhs->route_id != rhs->route_id) {
    return false;
  }
  // source_frame
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->source_frame), &(rhs->source_frame)))
  {
    return false;
  }
  // total_length_m
  if (lhs->total_length_m != rhs->total_length_m) {
    return false;
  }
  // points
  if (!sensor_msgs__msg__NavSatFix__Sequence__are_equal(
      &(lhs->points), &(rhs->points)))
  {
    return false;
  }
  return true;
}

bool
nav2_dry_run_msgs__msg__StableGpsPath__copy(
  const nav2_dry_run_msgs__msg__StableGpsPath * input,
  nav2_dry_run_msgs__msg__StableGpsPath * output)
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
  // route_id
  output->route_id = input->route_id;
  // source_frame
  if (!rosidl_runtime_c__String__copy(
      &(input->source_frame), &(output->source_frame)))
  {
    return false;
  }
  // total_length_m
  output->total_length_m = input->total_length_m;
  // points
  if (!sensor_msgs__msg__NavSatFix__Sequence__copy(
      &(input->points), &(output->points)))
  {
    return false;
  }
  return true;
}

nav2_dry_run_msgs__msg__StableGpsPath *
nav2_dry_run_msgs__msg__StableGpsPath__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  nav2_dry_run_msgs__msg__StableGpsPath * msg = (nav2_dry_run_msgs__msg__StableGpsPath *)allocator.allocate(sizeof(nav2_dry_run_msgs__msg__StableGpsPath), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(nav2_dry_run_msgs__msg__StableGpsPath));
  bool success = nav2_dry_run_msgs__msg__StableGpsPath__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
nav2_dry_run_msgs__msg__StableGpsPath__destroy(nav2_dry_run_msgs__msg__StableGpsPath * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    nav2_dry_run_msgs__msg__StableGpsPath__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
nav2_dry_run_msgs__msg__StableGpsPath__Sequence__init(nav2_dry_run_msgs__msg__StableGpsPath__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  nav2_dry_run_msgs__msg__StableGpsPath * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(nav2_dry_run_msgs__msg__StableGpsPath)) {
      return false;
    }
    data = (nav2_dry_run_msgs__msg__StableGpsPath *)allocator.zero_allocate(size, sizeof(nav2_dry_run_msgs__msg__StableGpsPath), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = nav2_dry_run_msgs__msg__StableGpsPath__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        nav2_dry_run_msgs__msg__StableGpsPath__fini(&data[i - 1]);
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
nav2_dry_run_msgs__msg__StableGpsPath__Sequence__fini(nav2_dry_run_msgs__msg__StableGpsPath__Sequence * array)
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
      nav2_dry_run_msgs__msg__StableGpsPath__fini(&array->data[i]);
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

nav2_dry_run_msgs__msg__StableGpsPath__Sequence *
nav2_dry_run_msgs__msg__StableGpsPath__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  nav2_dry_run_msgs__msg__StableGpsPath__Sequence * array = (nav2_dry_run_msgs__msg__StableGpsPath__Sequence *)allocator.allocate(sizeof(nav2_dry_run_msgs__msg__StableGpsPath__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = nav2_dry_run_msgs__msg__StableGpsPath__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
nav2_dry_run_msgs__msg__StableGpsPath__Sequence__destroy(nav2_dry_run_msgs__msg__StableGpsPath__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    nav2_dry_run_msgs__msg__StableGpsPath__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
nav2_dry_run_msgs__msg__StableGpsPath__Sequence__are_equal(const nav2_dry_run_msgs__msg__StableGpsPath__Sequence * lhs, const nav2_dry_run_msgs__msg__StableGpsPath__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!nav2_dry_run_msgs__msg__StableGpsPath__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
nav2_dry_run_msgs__msg__StableGpsPath__Sequence__copy(
  const nav2_dry_run_msgs__msg__StableGpsPath__Sequence * input,
  nav2_dry_run_msgs__msg__StableGpsPath__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(nav2_dry_run_msgs__msg__StableGpsPath)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(nav2_dry_run_msgs__msg__StableGpsPath);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    nav2_dry_run_msgs__msg__StableGpsPath * data =
      (nav2_dry_run_msgs__msg__StableGpsPath *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!nav2_dry_run_msgs__msg__StableGpsPath__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          nav2_dry_run_msgs__msg__StableGpsPath__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!nav2_dry_run_msgs__msg__StableGpsPath__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
