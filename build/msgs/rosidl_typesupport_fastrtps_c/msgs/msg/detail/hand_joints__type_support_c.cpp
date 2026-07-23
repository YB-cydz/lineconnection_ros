// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from msgs:msg/HandJoints.idl
// generated code does not contain a copyright notice
#include "msgs/msg/detail/hand_joints__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "msgs/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "msgs/msg/detail/hand_joints__struct.h"
#include "msgs/msg/detail/hand_joints__functions.h"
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


using _HandJoints__ros_msg_type = msgs__msg__HandJoints;

static bool _HandJoints__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _HandJoints__ros_msg_type * ros_message = static_cast<const _HandJoints__ros_msg_type *>(untyped_ros_message);
  // Field name: thumb_1
  {
    cdr << ros_message->thumb_1;
  }

  // Field name: thumb_2
  {
    cdr << ros_message->thumb_2;
  }

  // Field name: thumb_3
  {
    cdr << ros_message->thumb_3;
  }

  // Field name: thumb_4
  {
    cdr << ros_message->thumb_4;
  }

  // Field name: index_1
  {
    cdr << ros_message->index_1;
  }

  // Field name: index_2
  {
    cdr << ros_message->index_2;
  }

  // Field name: middle_1
  {
    cdr << ros_message->middle_1;
  }

  // Field name: middle_2
  {
    cdr << ros_message->middle_2;
  }

  // Field name: ring_1
  {
    cdr << ros_message->ring_1;
  }

  // Field name: ring_2
  {
    cdr << ros_message->ring_2;
  }

  // Field name: little_1
  {
    cdr << ros_message->little_1;
  }

  // Field name: little_2
  {
    cdr << ros_message->little_2;
  }

  return true;
}

static bool _HandJoints__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _HandJoints__ros_msg_type * ros_message = static_cast<_HandJoints__ros_msg_type *>(untyped_ros_message);
  // Field name: thumb_1
  {
    cdr >> ros_message->thumb_1;
  }

  // Field name: thumb_2
  {
    cdr >> ros_message->thumb_2;
  }

  // Field name: thumb_3
  {
    cdr >> ros_message->thumb_3;
  }

  // Field name: thumb_4
  {
    cdr >> ros_message->thumb_4;
  }

  // Field name: index_1
  {
    cdr >> ros_message->index_1;
  }

  // Field name: index_2
  {
    cdr >> ros_message->index_2;
  }

  // Field name: middle_1
  {
    cdr >> ros_message->middle_1;
  }

  // Field name: middle_2
  {
    cdr >> ros_message->middle_2;
  }

  // Field name: ring_1
  {
    cdr >> ros_message->ring_1;
  }

  // Field name: ring_2
  {
    cdr >> ros_message->ring_2;
  }

  // Field name: little_1
  {
    cdr >> ros_message->little_1;
  }

  // Field name: little_2
  {
    cdr >> ros_message->little_2;
  }

  return true;
}  // NOLINT(readability/fn_size)

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_msgs
size_t get_serialized_size_msgs__msg__HandJoints(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _HandJoints__ros_msg_type * ros_message = static_cast<const _HandJoints__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name thumb_1
  {
    size_t item_size = sizeof(ros_message->thumb_1);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name thumb_2
  {
    size_t item_size = sizeof(ros_message->thumb_2);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name thumb_3
  {
    size_t item_size = sizeof(ros_message->thumb_3);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name thumb_4
  {
    size_t item_size = sizeof(ros_message->thumb_4);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name index_1
  {
    size_t item_size = sizeof(ros_message->index_1);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name index_2
  {
    size_t item_size = sizeof(ros_message->index_2);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name middle_1
  {
    size_t item_size = sizeof(ros_message->middle_1);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name middle_2
  {
    size_t item_size = sizeof(ros_message->middle_2);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name ring_1
  {
    size_t item_size = sizeof(ros_message->ring_1);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name ring_2
  {
    size_t item_size = sizeof(ros_message->ring_2);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name little_1
  {
    size_t item_size = sizeof(ros_message->little_1);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name little_2
  {
    size_t item_size = sizeof(ros_message->little_2);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

static uint32_t _HandJoints__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_msgs__msg__HandJoints(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_msgs
size_t max_serialized_size_msgs__msg__HandJoints(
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

  // member: thumb_1
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: thumb_2
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: thumb_3
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: thumb_4
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: index_1
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: index_2
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: middle_1
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: middle_2
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: ring_1
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: ring_2
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: little_1
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint32_t);
    current_alignment += array_size * sizeof(uint32_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint32_t));
  }
  // member: little_2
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
    using DataType = msgs__msg__HandJoints;
    is_plain =
      (
      offsetof(DataType, little_2) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static size_t _HandJoints__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_msgs__msg__HandJoints(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_HandJoints = {
  "msgs::msg",
  "HandJoints",
  _HandJoints__cdr_serialize,
  _HandJoints__cdr_deserialize,
  _HandJoints__get_serialized_size,
  _HandJoints__max_serialized_size
};

static rosidl_message_type_support_t _HandJoints__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_HandJoints,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, msgs, msg, HandJoints)() {
  return &_HandJoints__type_support;
}

#if defined(__cplusplus)
}
#endif
