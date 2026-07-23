// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from msgs:msg/BodyJoints.idl
// generated code does not contain a copyright notice
#include "msgs/msg/detail/body_joints__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "msgs/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "msgs/msg/detail/body_joints__struct.h"
#include "msgs/msg/detail/body_joints__functions.h"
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


using _BodyJoints__ros_msg_type = msgs__msg__BodyJoints;

static bool _BodyJoints__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _BodyJoints__ros_msg_type * ros_message = static_cast<const _BodyJoints__ros_msg_type *>(untyped_ros_message);
  // Field name: first_leg_pitch
  {
    cdr << ros_message->first_leg_pitch;
  }

  // Field name: second_leg_pitch
  {
    cdr << ros_message->second_leg_pitch;
  }

  // Field name: waist_pitch
  {
    cdr << ros_message->waist_pitch;
  }

  // Field name: waist_yaw
  {
    cdr << ros_message->waist_yaw;
  }

  // Field name: head_yaw
  {
    cdr << ros_message->head_yaw;
  }

  // Field name: head_pitch
  {
    cdr << ros_message->head_pitch;
  }

  // Field name: head_roll
  {
    cdr << ros_message->head_roll;
  }

  return true;
}

static bool _BodyJoints__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _BodyJoints__ros_msg_type * ros_message = static_cast<_BodyJoints__ros_msg_type *>(untyped_ros_message);
  // Field name: first_leg_pitch
  {
    cdr >> ros_message->first_leg_pitch;
  }

  // Field name: second_leg_pitch
  {
    cdr >> ros_message->second_leg_pitch;
  }

  // Field name: waist_pitch
  {
    cdr >> ros_message->waist_pitch;
  }

  // Field name: waist_yaw
  {
    cdr >> ros_message->waist_yaw;
  }

  // Field name: head_yaw
  {
    cdr >> ros_message->head_yaw;
  }

  // Field name: head_pitch
  {
    cdr >> ros_message->head_pitch;
  }

  // Field name: head_roll
  {
    cdr >> ros_message->head_roll;
  }

  return true;
}  // NOLINT(readability/fn_size)

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_msgs
size_t get_serialized_size_msgs__msg__BodyJoints(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _BodyJoints__ros_msg_type * ros_message = static_cast<const _BodyJoints__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name first_leg_pitch
  {
    size_t item_size = sizeof(ros_message->first_leg_pitch);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name second_leg_pitch
  {
    size_t item_size = sizeof(ros_message->second_leg_pitch);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name waist_pitch
  {
    size_t item_size = sizeof(ros_message->waist_pitch);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name waist_yaw
  {
    size_t item_size = sizeof(ros_message->waist_yaw);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name head_yaw
  {
    size_t item_size = sizeof(ros_message->head_yaw);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name head_pitch
  {
    size_t item_size = sizeof(ros_message->head_pitch);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name head_roll
  {
    size_t item_size = sizeof(ros_message->head_roll);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

static uint32_t _BodyJoints__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_msgs__msg__BodyJoints(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_msgs
size_t max_serialized_size_msgs__msg__BodyJoints(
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

  // member: first_leg_pitch
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: second_leg_pitch
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: waist_pitch
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: waist_yaw
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: head_yaw
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: head_pitch
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: head_roll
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
    using DataType = msgs__msg__BodyJoints;
    is_plain =
      (
      offsetof(DataType, head_roll) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static size_t _BodyJoints__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_msgs__msg__BodyJoints(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_BodyJoints = {
  "msgs::msg",
  "BodyJoints",
  _BodyJoints__cdr_serialize,
  _BodyJoints__cdr_deserialize,
  _BodyJoints__get_serialized_size,
  _BodyJoints__max_serialized_size
};

static rosidl_message_type_support_t _BodyJoints__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_BodyJoints,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, msgs, msg, BodyJoints)() {
  return &_BodyJoints__type_support;
}

#if defined(__cplusplus)
}
#endif
