// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from msgs:msg/JointState.idl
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
#include "msgs/msg/detail/joint_state__struct.h"
#include "msgs/msg/detail/joint_state__functions.h"

bool msgs__msg__body_joints__convert_from_py(PyObject * _pymsg, void * _ros_message);
PyObject * msgs__msg__body_joints__convert_to_py(void * raw_ros_message);
bool msgs__msg__arm_joints__convert_from_py(PyObject * _pymsg, void * _ros_message);
PyObject * msgs__msg__arm_joints__convert_to_py(void * raw_ros_message);
bool msgs__msg__arm_joints__convert_from_py(PyObject * _pymsg, void * _ros_message);
PyObject * msgs__msg__arm_joints__convert_to_py(void * raw_ros_message);
bool msgs__msg__hand_joints__convert_from_py(PyObject * _pymsg, void * _ros_message);
PyObject * msgs__msg__hand_joints__convert_to_py(void * raw_ros_message);
bool msgs__msg__hand_joints__convert_from_py(PyObject * _pymsg, void * _ros_message);
PyObject * msgs__msg__hand_joints__convert_to_py(void * raw_ros_message);

ROSIDL_GENERATOR_C_EXPORT
bool msgs__msg__joint_state__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[33];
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
    assert(strncmp("msgs.msg._joint_state.JointState", full_classname_dest, 32) == 0);
  }
  msgs__msg__JointState * ros_message = _ros_message;
  {  // body
    PyObject * field = PyObject_GetAttrString(_pymsg, "body");
    if (!field) {
      return false;
    }
    if (!msgs__msg__body_joints__convert_from_py(field, &ros_message->body)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // left_arm
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_arm");
    if (!field) {
      return false;
    }
    if (!msgs__msg__arm_joints__convert_from_py(field, &ros_message->left_arm)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // right_arm
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_arm");
    if (!field) {
      return false;
    }
    if (!msgs__msg__arm_joints__convert_from_py(field, &ros_message->right_arm)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // left_hand
    PyObject * field = PyObject_GetAttrString(_pymsg, "left_hand");
    if (!field) {
      return false;
    }
    if (!msgs__msg__hand_joints__convert_from_py(field, &ros_message->left_hand)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }
  {  // right_hand
    PyObject * field = PyObject_GetAttrString(_pymsg, "right_hand");
    if (!field) {
      return false;
    }
    if (!msgs__msg__hand_joints__convert_from_py(field, &ros_message->right_hand)) {
      Py_DECREF(field);
      return false;
    }
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * msgs__msg__joint_state__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of JointState */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("msgs.msg._joint_state");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "JointState");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  msgs__msg__JointState * ros_message = (msgs__msg__JointState *)raw_ros_message;
  {  // body
    PyObject * field = NULL;
    field = msgs__msg__body_joints__convert_to_py(&ros_message->body);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "body", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_arm
    PyObject * field = NULL;
    field = msgs__msg__arm_joints__convert_to_py(&ros_message->left_arm);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_arm", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_arm
    PyObject * field = NULL;
    field = msgs__msg__arm_joints__convert_to_py(&ros_message->right_arm);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_arm", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // left_hand
    PyObject * field = NULL;
    field = msgs__msg__hand_joints__convert_to_py(&ros_message->left_hand);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "left_hand", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // right_hand
    PyObject * field = NULL;
    field = msgs__msg__hand_joints__convert_to_py(&ros_message->right_hand);
    if (!field) {
      return NULL;
    }
    {
      int rc = PyObject_SetAttrString(_pymessage, "right_hand", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
