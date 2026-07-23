// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from msgs:msg/ArmJoints.idl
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
#include "msgs/msg/detail/arm_joints__struct.h"
#include "msgs/msg/detail/arm_joints__functions.h"


ROSIDL_GENERATOR_C_EXPORT
bool msgs__msg__arm_joints__convert_from_py(PyObject * _pymsg, void * _ros_message)
{
  // check that the passed message is of the expected Python class
  {
    char full_classname_dest[31];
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
    assert(strncmp("msgs.msg._arm_joints.ArmJoints", full_classname_dest, 30) == 0);
  }
  msgs__msg__ArmJoints * ros_message = _ros_message;
  {  // shoulder_pitch
    PyObject * field = PyObject_GetAttrString(_pymsg, "shoulder_pitch");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->shoulder_pitch = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // shoulder_roll
    PyObject * field = PyObject_GetAttrString(_pymsg, "shoulder_roll");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->shoulder_roll = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // shoulder_yaw
    PyObject * field = PyObject_GetAttrString(_pymsg, "shoulder_yaw");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->shoulder_yaw = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // elbow_pitch
    PyObject * field = PyObject_GetAttrString(_pymsg, "elbow_pitch");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->elbow_pitch = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // elbow_yaw
    PyObject * field = PyObject_GetAttrString(_pymsg, "elbow_yaw");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->elbow_yaw = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // wrist_pitch
    PyObject * field = PyObject_GetAttrString(_pymsg, "wrist_pitch");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->wrist_pitch = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // wrist_roll
    PyObject * field = PyObject_GetAttrString(_pymsg, "wrist_roll");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->wrist_roll = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * msgs__msg__arm_joints__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of ArmJoints */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("msgs.msg._arm_joints");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "ArmJoints");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  msgs__msg__ArmJoints * ros_message = (msgs__msg__ArmJoints *)raw_ros_message;
  {  // shoulder_pitch
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->shoulder_pitch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "shoulder_pitch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // shoulder_roll
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->shoulder_roll);
    {
      int rc = PyObject_SetAttrString(_pymessage, "shoulder_roll", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // shoulder_yaw
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->shoulder_yaw);
    {
      int rc = PyObject_SetAttrString(_pymessage, "shoulder_yaw", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // elbow_pitch
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->elbow_pitch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "elbow_pitch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // elbow_yaw
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->elbow_yaw);
    {
      int rc = PyObject_SetAttrString(_pymessage, "elbow_yaw", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // wrist_pitch
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->wrist_pitch);
    {
      int rc = PyObject_SetAttrString(_pymessage, "wrist_pitch", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // wrist_roll
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->wrist_roll);
    {
      int rc = PyObject_SetAttrString(_pymessage, "wrist_roll", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
