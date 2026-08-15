// generated from rosidl_generator_c/resource/idl__description.c.em
// with input from nav2_dry_run_msgs:msg/MerveCommand.idl
// generated code does not contain a copyright notice

#include "nav2_dry_run_msgs/msg/detail/merve_command__functions.h"

ROSIDL_GENERATOR_C_PUBLIC_nav2_dry_run_msgs
const rosidl_type_hash_t *
nav2_dry_run_msgs__msg__MerveCommand__get_type_hash(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_type_hash_t hash = {1, {
      0x1c, 0x38, 0x37, 0x5f, 0x3e, 0x7c, 0x20, 0x38,
      0x66, 0x75, 0x7e, 0xf8, 0x1c, 0xd5, 0xa7, 0xb1,
      0x82, 0xfa, 0x0f, 0x30, 0x7d, 0xac, 0x7a, 0x2e,
      0x07, 0x84, 0xdf, 0x33, 0xc5, 0xaa, 0xb2, 0xc9,
    }};
  return &hash;
}

#include <assert.h>
#include <string.h>

// Include directives for referenced types
#include "builtin_interfaces/msg/detail/time__functions.h"
#include "std_msgs/msg/detail/header__functions.h"

// Hashes for external referenced types
#ifndef NDEBUG
static const rosidl_type_hash_t builtin_interfaces__msg__Time__EXPECTED_HASH = {1, {
    0xb1, 0x06, 0x23, 0x5e, 0x25, 0xa4, 0xc5, 0xed,
    0x35, 0x09, 0x8a, 0xa0, 0xa6, 0x1a, 0x3e, 0xe9,
    0xc9, 0xb1, 0x8d, 0x19, 0x7f, 0x39, 0x8b, 0x0e,
    0x42, 0x06, 0xce, 0xa9, 0xac, 0xf9, 0xc1, 0x97,
  }};
static const rosidl_type_hash_t std_msgs__msg__Header__EXPECTED_HASH = {1, {
    0xf4, 0x9f, 0xb3, 0xae, 0x2c, 0xf0, 0x70, 0xf7,
    0x93, 0x64, 0x5f, 0xf7, 0x49, 0x68, 0x3a, 0xc6,
    0xb0, 0x62, 0x03, 0xe4, 0x1c, 0x89, 0x1e, 0x17,
    0x70, 0x1b, 0x1c, 0xb5, 0x97, 0xce, 0x6a, 0x01,
  }};
#endif

static char nav2_dry_run_msgs__msg__MerveCommand__TYPE_NAME[] = "nav2_dry_run_msgs/msg/MerveCommand";
static char builtin_interfaces__msg__Time__TYPE_NAME[] = "builtin_interfaces/msg/Time";
static char std_msgs__msg__Header__TYPE_NAME[] = "std_msgs/msg/Header";

// Define type names, field names, and default values
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__header[] = "header";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__state[] = "state";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__has_command[] = "has_command";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__ackermann_valid[] = "ackermann_valid";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__direction[] = "direction";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__speed_mps[] = "speed_mps";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__steering_direction[] = "steering_direction";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__steering_angle_deg[] = "steering_angle_deg";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__yaw_direction[] = "yaw_direction";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__yaw_rate_deg_s[] = "yaw_rate_deg_s";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__turn_radius_m[] = "turn_radius_m";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__linear_x_mps[] = "linear_x_mps";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__angular_z_radps[] = "angular_z_radps";
static char nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__summary[] = "summary";

static rosidl_runtime_c__type_description__Field nav2_dry_run_msgs__msg__MerveCommand__FIELDS[] = {
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__header, 6, 6},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_NESTED_TYPE,
      0,
      0,
      {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__state, 5, 5},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__has_command, 11, 11},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__ackermann_valid, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_BOOLEAN,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__direction, 9, 9},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__speed_mps, 9, 9},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__steering_direction, 18, 18},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__steering_angle_deg, 18, 18},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__yaw_direction, 13, 13},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__yaw_rate_deg_s, 14, 14},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__turn_radius_m, 13, 13},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__linear_x_mps, 12, 12},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__angular_z_radps, 15, 15},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_DOUBLE,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
  {
    {nav2_dry_run_msgs__msg__MerveCommand__FIELD_NAME__summary, 7, 7},
    {
      rosidl_runtime_c__type_description__FieldType__FIELD_TYPE_STRING,
      0,
      0,
      {NULL, 0, 0},
    },
    {NULL, 0, 0},
  },
};

static rosidl_runtime_c__type_description__IndividualTypeDescription nav2_dry_run_msgs__msg__MerveCommand__REFERENCED_TYPE_DESCRIPTIONS[] = {
  {
    {builtin_interfaces__msg__Time__TYPE_NAME, 27, 27},
    {NULL, 0, 0},
  },
  {
    {std_msgs__msg__Header__TYPE_NAME, 19, 19},
    {NULL, 0, 0},
  },
};

const rosidl_runtime_c__type_description__TypeDescription *
nav2_dry_run_msgs__msg__MerveCommand__get_type_description(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static bool constructed = false;
  static const rosidl_runtime_c__type_description__TypeDescription description = {
    {
      {nav2_dry_run_msgs__msg__MerveCommand__TYPE_NAME, 34, 34},
      {nav2_dry_run_msgs__msg__MerveCommand__FIELDS, 14, 14},
    },
    {nav2_dry_run_msgs__msg__MerveCommand__REFERENCED_TYPE_DESCRIPTIONS, 2, 2},
  };
  if (!constructed) {
    assert(0 == memcmp(&builtin_interfaces__msg__Time__EXPECTED_HASH, builtin_interfaces__msg__Time__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[0].fields = builtin_interfaces__msg__Time__get_type_description(NULL)->type_description.fields;
    assert(0 == memcmp(&std_msgs__msg__Header__EXPECTED_HASH, std_msgs__msg__Header__get_type_hash(NULL), sizeof(rosidl_type_hash_t)));
    description.referenced_type_descriptions.data[1].fields = std_msgs__msg__Header__get_type_description(NULL)->type_description.fields;
    constructed = true;
  }
  return &description;
}

static char toplevel_type_raw_source[] =
  "std_msgs/Header header\n"
  "\n"
  "# WAITING, ACTIVE, STOPPED, STALE, INVALID_ACKERMANN\n"
  "string state\n"
  "\n"
  "# True only while a fresh Nav2 Twist command exists and it is meaningful.\n"
  "bool has_command\n"
  "\n"
  "# True when the command is compatible with the Ackermann vehicle model.\n"
  "bool ackermann_valid\n"
  "\n"
  "# \\xc4\\xb0LER\\xc4\\xb0, GER\\xc4\\xb0, DUR\n"
  "string direction\n"
  "\n"
  "# Absolute vehicle speed.\n"
  "float64 speed_mps\n"
  "\n"
  "# SOLA, SA\\xc4\\x9eA, D\\xc3\\x9cZ\n"
  "string steering_direction\n"
  "\n"
  "# Signed equivalent bicycle-model steering angle.\n"
  "# Positive = left, negative = right.\n"
  "float64 steering_angle_deg\n"
  "\n"
  "# SOLA, SA\\xc4\\x9eA, D\\xc3\\x9cZ\n"
  "string yaw_direction\n"
  "\n"
  "# Signed yaw rate. Positive = left yaw, negative = right yaw.\n"
  "float64 yaw_rate_deg_s\n"
  "\n"
  "# Absolute turn radius. Straight motion uses +inf.\n"
  "float64 turn_radius_m\n"
  "\n"
  "# Original Nav2 command values, preserved for debugging.\n"
  "float64 linear_x_mps\n"
  "float64 angular_z_radps\n"
  "\n"
  "# Same human-readable information printed by nav2_command_reporter.\n"
  "string summary";

static char msg_encoding[] = "msg";

// Define all individual source functions

const rosidl_runtime_c__type_description__TypeSource *
nav2_dry_run_msgs__msg__MerveCommand__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static const rosidl_runtime_c__type_description__TypeSource source = {
    {nav2_dry_run_msgs__msg__MerveCommand__TYPE_NAME, 34, 34},
    {msg_encoding, 3, 3},
    {toplevel_type_raw_source, 905, 905},
  };
  return &source;
}

const rosidl_runtime_c__type_description__TypeSource__Sequence *
nav2_dry_run_msgs__msg__MerveCommand__get_type_description_sources(
  const rosidl_message_type_support_t * type_support)
{
  (void)type_support;
  static rosidl_runtime_c__type_description__TypeSource sources[3];
  static const rosidl_runtime_c__type_description__TypeSource__Sequence source_sequence = {sources, 3, 3};
  static bool constructed = false;
  if (!constructed) {
    sources[0] = *nav2_dry_run_msgs__msg__MerveCommand__get_individual_type_description_source(NULL),
    sources[1] = *builtin_interfaces__msg__Time__get_individual_type_description_source(NULL);
    sources[2] = *std_msgs__msg__Header__get_individual_type_description_source(NULL);
    constructed = true;
  }
  return &source_sequence;
}
