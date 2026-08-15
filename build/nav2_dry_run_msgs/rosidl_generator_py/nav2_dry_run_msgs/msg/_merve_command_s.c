// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from nav2_dry_run_msgs:msg/MerveCommand.idl
// generated code does not contain a copyright notice
#define NPY_NO_DEPRECATED_API NPY_1_7_API_VERSION
#include <Python.h>
#include <stdbool.h>
#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-function"
#endif
#include "numpy/ndarrayobject.h"
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif
#include "rosidl_runtime_c/visibility_control.h"
#include "nav2_dry_run_msgs/msg/detail/merve_command__struct.h"
#include "nav2_dry_run_msgs/msg/detail/merve_command__functions.h"

#include "rosidl_runtime_c/string.h"
#include "rosidl_runtime_c/string_functions.h"

ROSIDL_GENERATOR_C_IMPORT
bool std_msgs__msg__header__convert_from_py(PyObject * _pymsg, void * _ros_message);
ROSIDL_GENERATOR_C_IMPORT
PyObject * std_msgs__msg__header__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool nav2_dry_run_msgs__msg__merve_command__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[50];
    {
      char * class_name = NULL;
      char * module_name = NULL;
      {
        PyObject * class_attr = PyObject_GetAttrString(_pymsg, "__class__");
        if (class_attr) {
          PyObject * name_attr = PyObject_GetAttrString(class_attr, "__name__");
          if (name_attr) {
            class_name = (char *)PyUnicode_1BYTE_DATA(name_attr);
            Py_DECREF(name_attr);
          }
          PyObject * module_attr = PyObject_GetAttrString(class_attr, "__module__");
          if (module_attr) {
            module_name = (char *)PyUnicode_1BYTE_DATA(module_attr);
            Py_DECREF(module_attr);
          }
          Py_DECREF(class_attr);
        }
      }
      if (!class_name || !module_name) {
        return false;
      }
      snprintf(full_classname_dest, sizeof(full_classname_dest), "%s.%s", module_name, class_name);
    }
    assert(strncmp("nav2_dry_run_msgs.msg._merve_command.MerveCommand", full_classname_dest, 49) == 0);
  }
  nav2_dry_run_msgs__msg__MerveCommand * ros_message = _ros_message;
  {  // header
    PyObject * field = PyObject_GetAttrString(_pymsg, "header");
    if (!field) {
      return false;
    }
    if (!std_msgs__msg__header__convert_from_py(field, &ros_message->header)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // state
    PyObject * field = PyObject_GetAttrString(_pymsg, "state");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->state, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // has_command
    PyObject * field = PyObject_GetAttrString(_pymsg, "has_command");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->has_command = (Py_True == field);
    Py_DECREF(field);
  }
  {  // ackermann_valid
    PyObject * field = PyObject_GetAttrString(_pymsg, "ackermann_valid");
    if (!field) {
      return false;
    }
    assert(PyBool_Check(field));
    ros_message->ackermann_valid = (Py_True == field);
    Py_DECREF(field);
  }
  {  // direction
    PyObject * field = PyObject_GetAttrString(_pymsg, "direction");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->direction, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // speed_mps
    PyObject * field = PyObject_GetAttrString(_pymsg, "speed_mps");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->speed_mps = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // steering_direction
    PyObject * field = PyObject_GetAttrString(_pymsg, "steering_direction");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->steering_direction, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // steering_angle_deg
    PyObject * field = PyObject_GetAttrString(_pymsg, "steering_angle_deg");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->steering_angle_deg = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // yaw_direction
    PyObject * field = PyObject_GetAttrString(_pymsg, "yaw_direction");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->yaw_direction, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }
  {  // yaw_rate_deg_s
    PyObject * field = PyObject_GetAttrString(_pymsg, "yaw_rate_deg_s");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->yaw_rate_deg_s = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // turn_radius_m
    PyObject * field = PyObject_GetAttrString(_pymsg, "turn_radius_m");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->turn_radius_m = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // linear_x_mps
    PyObject * field = PyObject_GetAttrString(_pymsg, "linear_x_mps");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->linear_x_mps = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // angular_z_radps
    PyObject * field = PyObject_GetAttrString(_pymsg, "angular_z_radps");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->angular_z_radps = PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // summary
    PyObject * field = PyObject_GetAttrString(_pymsg, "summary");
    if (!field) {
      return false;
    }
    assert(PyUnicode_Check(field));
    PyObject * encoded_field = PyUnicode_AsUTF8String(field);
    if (!encoded_field) {
      Py_DECREF(field);
      return false;
    }
    rosidl_runtime_c__String__assign(&ros_message->summary, PyBytes_AS_STRING(encoded_field));
    Py_DECREF(encoded_field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * nav2_dry_run_msgs__msg__merve_command__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of MerveCommand */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("nav2_dry_run_msgs.msg._merve_command");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "MerveCommand");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  nav2_dry_run_msgs__msg__MerveCommand * ros_message = (nav2_dry_run_msgs__msg__MerveCommand *)raw_ros_message;
  {  // header
    PyObject * field = NULL;
    field = std_msgs__msg__header__convert_to_py(&ros_message->header);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "header", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // state
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->state.data,
      strlen(ros_message->state.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "state", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // has_command
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->has_command ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "has_command", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // ackermann_valid
    PyObject * field = NULL;
    field = PyBool_FromLong(ros_message->ackermann_valid ? 1 : 0);
    {
      int rc = PyObject_SetAttrString(_pymessage, "ackermann_valid", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // direction
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->direction.data,
      strlen(ros_message->direction.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "direction", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // speed_mps
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->speed_mps);
    {
      int rc = PyObject_SetAttrString(_pymessage, "speed_mps", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // steering_direction
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->steering_direction.data,
      strlen(ros_message->steering_direction.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "steering_direction", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // steering_angle_deg
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->steering_angle_deg);
    {
      int rc = PyObject_SetAttrString(_pymessage, "steering_angle_deg", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // yaw_direction
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->yaw_direction.data,
      strlen(ros_message->yaw_direction.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "yaw_direction", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // yaw_rate_deg_s
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->yaw_rate_deg_s);
    {
      int rc = PyObject_SetAttrString(_pymessage, "yaw_rate_deg_s", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // turn_radius_m
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->turn_radius_m);
    {
      int rc = PyObject_SetAttrString(_pymessage, "turn_radius_m", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // linear_x_mps
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->linear_x_mps);
    {
      int rc = PyObject_SetAttrString(_pymessage, "linear_x_mps", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // angular_z_radps
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->angular_z_radps);
    {
      int rc = PyObject_SetAttrString(_pymessage, "angular_z_radps", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // summary
    PyObject * field = NULL;
    field = PyUnicode_DecodeUTF8(
      ros_message->summary.data,
      strlen(ros_message->summary.data),
      "replace");
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "summary", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
