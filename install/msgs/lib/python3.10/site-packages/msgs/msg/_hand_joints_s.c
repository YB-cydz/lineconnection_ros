// generated from rosidl_generator_py/resource/_idl_support.c.em
// with input from msgs:msg/HandJoints.idl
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
#include "msgs/msg/detail/hand_joints__struct.h"
#include "msgs/msg/detail/hand_joints__functions.h"


ROSIDL_GENERATOR_C_EXPORT
bool msgs__msg__hand_joints__convert_from_py(PyObject * _pymsg, void * _ros_message)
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
    assert(strncmp("msgs.msg._hand_joints.HandJoints", full_classname_dest, 32) == 0);
  }
  msgs__msg__HandJoints * ros_message = _ros_message;
  {  // thumb_1
    PyObject * field = PyObject_GetAttrString(_pymsg, "thumb_1");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->thumb_1 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // thumb_2
    PyObject * field = PyObject_GetAttrString(_pymsg, "thumb_2");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->thumb_2 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // thumb_3
    PyObject * field = PyObject_GetAttrString(_pymsg, "thumb_3");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->thumb_3 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // thumb_4
    PyObject * field = PyObject_GetAttrString(_pymsg, "thumb_4");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->thumb_4 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // index_1
    PyObject * field = PyObject_GetAttrString(_pymsg, "index_1");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->index_1 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // index_2
    PyObject * field = PyObject_GetAttrString(_pymsg, "index_2");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->index_2 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // middle_1
    PyObject * field = PyObject_GetAttrString(_pymsg, "middle_1");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->middle_1 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // middle_2
    PyObject * field = PyObject_GetAttrString(_pymsg, "middle_2");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->middle_2 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // ring_1
    PyObject * field = PyObject_GetAttrString(_pymsg, "ring_1");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->ring_1 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // ring_2
    PyObject * field = PyObject_GetAttrString(_pymsg, "ring_2");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->ring_2 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // little_1
    PyObject * field = PyObject_GetAttrString(_pymsg, "little_1");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->little_1 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }
  {  // little_2
    PyObject * field = PyObject_GetAttrString(_pymsg, "little_2");
    if (!field) {
      return false;
    }
    assert(PyFloat_Check(field));
    ros_message->little_2 = (float)PyFloat_AS_DOUBLE(field);
    Py_DECREF(field);
  }

  return true;
}

ROSIDL_GENERATOR_C_EXPORT
PyObject * msgs__msg__hand_joints__convert_to_py(void * raw_ros_message)
{
  /* NOTE(esteve): Call constructor of HandJoints */
  PyObject * _pymessage = NULL;
  {
    PyObject * pymessage_module = PyImport_ImportModule("msgs.msg._hand_joints");
    assert(pymessage_module);
    PyObject * pymessage_class = PyObject_GetAttrString(pymessage_module, "HandJoints");
    assert(pymessage_class);
    Py_DECREF(pymessage_module);
    _pymessage = PyObject_CallObject(pymessage_class, NULL);
    Py_DECREF(pymessage_class);
    if (!_pymessage) {
      return NULL;
    }
  }
  msgs__msg__HandJoints * ros_message = (msgs__msg__HandJoints *)raw_ros_message;
  {  // thumb_1
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->thumb_1);
    {
      int rc = PyObject_SetAttrString(_pymessage, "thumb_1", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // thumb_2
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->thumb_2);
    {
      int rc = PyObject_SetAttrString(_pymessage, "thumb_2", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // thumb_3
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->thumb_3);
    {
      int rc = PyObject_SetAttrString(_pymessage, "thumb_3", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // thumb_4
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->thumb_4);
    {
      int rc = PyObject_SetAttrString(_pymessage, "thumb_4", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // index_1
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->index_1);
    {
      int rc = PyObject_SetAttrString(_pymessage, "index_1", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // index_2
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->index_2);
    {
      int rc = PyObject_SetAttrString(_pymessage, "index_2", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // middle_1
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->middle_1);
    {
      int rc = PyObject_SetAttrString(_pymessage, "middle_1", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // middle_2
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->middle_2);
    {
      int rc = PyObject_SetAttrString(_pymessage, "middle_2", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // ring_1
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->ring_1);
    {
      int rc = PyObject_SetAttrString(_pymessage, "ring_1", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // ring_2
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->ring_2);
    {
      int rc = PyObject_SetAttrString(_pymessage, "ring_2", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // little_1
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->little_1);
    {
      int rc = PyObject_SetAttrString(_pymessage, "little_1", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }
  {  // little_2
    PyObject * field = NULL;
    field = PyFloat_FromDouble(ros_message->little_2);
    {
      int rc = PyObject_SetAttrString(_pymessage, "little_2", field);
      Py_DECREF(field);
      if (rc) {
        return NULL;
      }
    }
  }

  // ownership of _pymessage is transferred to the caller
  return _pymessage;
}
