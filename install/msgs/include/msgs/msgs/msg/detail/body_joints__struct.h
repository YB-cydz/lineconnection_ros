// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from msgs:msg/BodyJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__BODY_JOINTS__STRUCT_H_
#define MSGS__MSG__DETAIL__BODY_JOINTS__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/BodyJoints in the package msgs.
/**
  * 头腰部关节 (Body + Head)
  * 对应 JointController JOINT_GROUPS["Body"] + ["Head"]
 */
typedef struct msgs__msg__BodyJoints
{
  float first_leg_pitch;
  float second_leg_pitch;
  float waist_pitch;
  float waist_yaw;
  float head_yaw;
  float head_pitch;
  float head_roll;
} msgs__msg__BodyJoints;

// Struct for a sequence of msgs__msg__BodyJoints.
typedef struct msgs__msg__BodyJoints__Sequence
{
  msgs__msg__BodyJoints * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} msgs__msg__BodyJoints__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MSGS__MSG__DETAIL__BODY_JOINTS__STRUCT_H_
