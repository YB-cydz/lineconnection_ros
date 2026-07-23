// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from msgs:msg/JointState.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__JOINT_STATE__STRUCT_H_
#define MSGS__MSG__DETAIL__JOINT_STATE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'body'
#include "msgs/msg/detail/body_joints__struct.h"
// Member 'left_arm'
// Member 'right_arm'
#include "msgs/msg/detail/arm_joints__struct.h"
// Member 'left_hand'
// Member 'right_hand'
#include "msgs/msg/detail/hand_joints__struct.h"

/// Struct defined in msg/JointState in the package msgs.
/**
  * 统一关节状态 — 指令和反馈共用此消息
  * /joint_command (输入): 目标关节角度
  * /joint_states  (输出): 当前关节角度
 */
typedef struct msgs__msg__JointState
{
  msgs__msg__BodyJoints body;
  msgs__msg__ArmJoints left_arm;
  msgs__msg__ArmJoints right_arm;
  msgs__msg__HandJoints left_hand;
  msgs__msg__HandJoints right_hand;
} msgs__msg__JointState;

// Struct for a sequence of msgs__msg__JointState.
typedef struct msgs__msg__JointState__Sequence
{
  msgs__msg__JointState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} msgs__msg__JointState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // MSGS__MSG__DETAIL__JOINT_STATE__STRUCT_H_
