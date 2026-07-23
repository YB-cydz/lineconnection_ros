// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from msgs:msg/ArmJoints.idl
// generated code does not contain a copyright notice
#include "msgs/msg/detail/arm_joints__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "msgs/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "msgs/msg/detail/arm_joints__struct.h"
#include "msgs/msg/detail/arm_joints__functions.h"
#include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif


// forward declare type support functions


using _ArmJoints__ros_msg_type = msgs__msg__ArmJoints;

static bool _ArmJoints__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _ArmJoints__ros_msg_type * ros_message = static_cast<const _ArmJoints__ros_msg_type *>(untyped_ros_message);
  // Field name: shoulder_pitch
  {
    cdr << ros_message->shoulder_pitch;
  }

  // Field name: shoulder_roll
  {
    cdr << ros_message->shoulder_roll;
  }

  // Field name: shoulder_yaw
  {
    cdr << ros_message->shoulder_yaw;
  }

  // Field name: elbow_pitch
  {
    cdr << ros_message->elbow_pitch;
  }

  // Field name: elbow_yaw
  {
    cdr << ros_message->elbow_yaw;
  }

  // Field name: wrist_pitch
  {
    cdr << ros_message->wrist_pitch;
  }

  // Field name: wrist_roll
  {
    cdr << ros_message->wrist_roll;
  }

  return true;
}

static bool _ArmJoints__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _ArmJoints__ros_msg_type * ros_message = static_cast<_ArmJoints__ros_msg_type *>(untyped_ros_message);
  // Field name: shoulder_pitch
  {
    cdr >> ros_message->shoulder_pitch;
  }

  // Field name: shoulder_roll
  {
    cdr >> ros_message->shoulder_roll;
  }

  // Field name: shoulder_yaw
  {
    cdr >> ros_message->shoulder_yaw;
  }

  // Field name: elbow_pitch
  {
    cdr >> ros_message->elbow_pitch;
  }

  // Field name: elbow_yaw
  {
    cdr >> ros_message->elbow_yaw;
  }

  // Field name: wrist_pitch
  {
    cdr >> ros_message->wrist_pitch;
  }

  // Field name: wrist_roll
  {
    cdr >> ros_message->wrist_roll;
  }

  return true;
}  // NOLINT(readability/fn_size)

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_msgs
size_t get_serialized_size_msgs__msg__ArmJoints(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _ArmJoints__ros_msg_type * ros_message = static_cast<const _ArmJoints__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name shoulder_pitch
  {
    size_t item_size = sizeof(ros_message->shoulder_pitch);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name shoulder_roll
  {
    size_t item_size = sizeof(ros_message->shoulder_roll);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name shoulder_yaw
  {
    size_t item_size = sizeof(ros_message->shoulder_yaw);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name elbow_pitch
  {
    size_t item_size = sizeof(ros_message->elbow_pitch);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name elbow_yaw
  {
    size_t item_size = sizeof(ros_message->elbow_yaw);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name wrist_pitch
  {
    size_t item_size = sizeof(ros_message->wrist_pitch);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name wrist_roll
  {
    size_t item_size = sizeof(ros_message->wrist_roll);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

static uint32_t _ArmJoints__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_msgs__msg__ArmJoints(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_msgs
size_t max_serialized_size_msgs__msg__ArmJoints(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;

  // member: shoulder_pitch
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: shoulder_roll
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: shoulder_yaw
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: elbow_pitch
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: elbow_yaw
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: wrist_pitch
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: wrist_roll
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = msgs__msg__ArmJoints;
    is_plain =
      (
      offsetof(DataType, wrist_roll) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static size_t _ArmJoints__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_msgs__msg__ArmJoints(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_ArmJoints = {
  "msgs::msg",
  "ArmJoints",
  _ArmJoints__cdr_serialize,
  _ArmJoints__cdr_deserialize,
  _ArmJoints__get_serialized_size,
  _ArmJoints__max_serialized_size
};

static rosidl_message_type_support_t _ArmJoints__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_ArmJoints,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, msgs, msg, ArmJoints)() {
  return &_ArmJoints__type_support;
}

#if defined(__cplusplus)
}
#endif
