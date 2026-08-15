// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from nav2_dry_run_msgs:msg/AckermannNow.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "nav2_dry_run_msgs/msg/ackermann_now.h"


#ifndef NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__FUNCTIONS_H_
#define NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/action_type_support_struct.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/service_type_support_struct.h"
#include "rosidl_runtime_c/type_description/type_description__struct.h"
#include "rosidl_runtime_c/type_description/type_source__struct.h"
#include "rosidl_runtime_c/type_hash.h"
#include "rosidl_runtime_c/visibility_control.h"
#include "nav2_dry_run_msgs/msg/rosidl_generator_c__visibility_control.h"

#include "nav2_dry_run_msgs/msg/detail/ackermann_now__struct.h"

/// Initialize msg/AckermannNow message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * nav2_dry_run_msgs__msg__AckermannNow
 * )) before or use
 * nav2_dry_run_msgs__msg__AckermannNow__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
bool
nav2_dry_run_msgs__msg__AckermannNow__init(nav2_dry_run_msgs__msg__AckermannNow * msg);

/// Finalize msg/AckermannNow message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
void
nav2_dry_run_msgs__msg__AckermannNow__fini(nav2_dry_run_msgs__msg__AckermannNow * msg);

/// Create msg/AckermannNow message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * nav2_dry_run_msgs__msg__AckermannNow__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
nav2_dry_run_msgs__msg__AckermannNow *
nav2_dry_run_msgs__msg__AckermannNow__create(void);

/// Destroy msg/AckermannNow message.
/**
 * It calls
 * nav2_dry_run_msgs__msg__AckermannNow__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
void
nav2_dry_run_msgs__msg__AckermannNow__destroy(nav2_dry_run_msgs__msg__AckermannNow * msg);

/// Check for msg/AckermannNow message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
bool
nav2_dry_run_msgs__msg__AckermannNow__are_equal(const nav2_dry_run_msgs__msg__AckermannNow * lhs, const nav2_dry_run_msgs__msg__AckermannNow * rhs);

/// Copy a msg/AckermannNow message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
bool
nav2_dry_run_msgs__msg__AckermannNow__copy(
  const nav2_dry_run_msgs__msg__AckermannNow * input,
  nav2_dry_run_msgs__msg__AckermannNow * output);

/// Retrieve pointer to the hash of the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
const rosidl_type_hash_t *
nav2_dry_run_msgs__msg__AckermannNow__get_type_hash(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
const rosidl_runtime_c__type_description__TypeDescription *
nav2_dry_run_msgs__msg__AckermannNow__get_type_description(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the single raw source text that defined this type.
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
const rosidl_runtime_c__type_description__TypeSource *
nav2_dry_run_msgs__msg__AckermannNow__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the recursive raw sources that defined the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
const rosidl_runtime_c__type_description__TypeSource__Sequence *
nav2_dry_run_msgs__msg__AckermannNow__get_type_description_sources(
  const rosidl_message_type_support_t * type_support);

/// Initialize array of msg/AckermannNow messages.
/**
 * It allocates the memory for the number of elements and calls
 * nav2_dry_run_msgs__msg__AckermannNow__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
bool
nav2_dry_run_msgs__msg__AckermannNow__Sequence__init(nav2_dry_run_msgs__msg__AckermannNow__Sequence * array, size_t size);

/// Finalize array of msg/AckermannNow messages.
/**
 * It calls
 * nav2_dry_run_msgs__msg__AckermannNow__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
void
nav2_dry_run_msgs__msg__AckermannNow__Sequence__fini(nav2_dry_run_msgs__msg__AckermannNow__Sequence * array);

/// Create array of msg/AckermannNow messages.
/**
 * It allocates the memory for the array and calls
 * nav2_dry_run_msgs__msg__AckermannNow__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
nav2_dry_run_msgs__msg__AckermannNow__Sequence *
nav2_dry_run_msgs__msg__AckermannNow__Sequence__create(size_t size);

/// Destroy array of msg/AckermannNow messages.
/**
 * It calls
 * nav2_dry_run_msgs__msg__AckermannNow__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
void
nav2_dry_run_msgs__msg__AckermannNow__Sequence__destroy(nav2_dry_run_msgs__msg__AckermannNow__Sequence * array);

/// Check for msg/AckermannNow message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
bool
nav2_dry_run_msgs__msg__AckermannNow__Sequence__are_equal(const nav2_dry_run_msgs__msg__AckermannNow__Sequence * lhs, const nav2_dry_run_msgs__msg__AckermannNow__Sequence * rhs);

/// Copy an array of msg/AckermannNow messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
bool
nav2_dry_run_msgs__msg__AckermannNow__Sequence__copy(
  const nav2_dry_run_msgs__msg__AckermannNow__Sequence * input,
  nav2_dry_run_msgs__msg__AckermannNow__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // NAV2_DRY_RUN_MSGS__MSG__DETAIL__ACKERMANN_NOW__FUNCTIONS_H_
