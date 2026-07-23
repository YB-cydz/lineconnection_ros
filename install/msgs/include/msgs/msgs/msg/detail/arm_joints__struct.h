// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from msgs:msg/ArmJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__ARM_JOINTS__STRUCT_H_
#define MSGS__MSG__DETAIL__ARM_JOINTS__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

/// Struct defined in msg/ArmJoints in the package msgs.
/**
  * 单条手臂关节 (7 DOF)
  * 对应 JointController JOINT_GROUPS["Left Arm"] / ["Right Arm"]
 */
typedef struct msgs__msg__ArmJoints
{
  float shoulder_pitch;
  float shoulder_roll;
  float shoulder_yaw;
  float elbow_pitch;
  float elbow_yaw;
  float wrist_pitch;
  float wrist_roll;
} msgs__msg__ArmJoints;

// Struct for a sequence of msgs__msg__ArmJoints.
typedef struct msgs__msg__ArmJoints__Sequence
{
  msgs__msg__ArmJoints * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} msgs__msg__ArmJoints__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MSGS__MSG__DETAIL__ARM_JOINTS__STRUCT_H_
