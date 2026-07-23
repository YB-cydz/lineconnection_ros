// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from msgs:msg/HandJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__HAND_JOINTS__STRUCT_H_
#define MSGS__MSG__DETAIL__HAND_JOINTS__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/HandJoints in the package msgs.
/**
  * 单手手指关节 (12 DOF)
  * 对应 JointController JOINT_GROUPS["Left Hand"] / ["Right Hand"]
 */
typedef struct msgs__msg__HandJoints
{
  float thumb_1;
  float thumb_2;
  float thumb_3;
  float thumb_4;
  float index_1;
  float index_2;
  float middle_1;
  float middle_2;
  float ring_1;
  float ring_2;
  float little_1;
  float little_2;
} msgs__msg__HandJoints;

// Struct for a sequence of msgs__msg__HandJoints.
typedef struct msgs__msg__HandJoints__Sequence
{
  msgs__msg__HandJoints * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} msgs__msg__HandJoints__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MSGS__MSG__DETAIL__HAND_JOINTS__STRUCT_H_
