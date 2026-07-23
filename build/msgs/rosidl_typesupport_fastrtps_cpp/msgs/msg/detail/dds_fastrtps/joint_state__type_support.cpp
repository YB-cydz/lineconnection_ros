// generated from rosidl_typesupport_fastrtps_cpp/resource/idl__type_support.cpp.em
// with input from msgs:msg/JointState.idl
// generated code does not contain a copyright notice
#include "msgs/msg/detail/joint_state__rosidl_typesupport_fastrtps_cpp.hpp"
#include "msgs/msg/detail/joint_state__struct.hpp"

#include <limits>
#include <stdexcept>
#include <string>
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_fastrtps_cpp/identifier.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_fastrtps_cpp/wstring_conversion.hpp"
#include "fastcdr/Cdr.h"


// forward declaration of message dependencies and their conversion functions
namespace msgs
{
namespace msg
{
namespace typesupport_fastrtps_cpp
{
bool cdr_serialize(
  const msgs::msg::BodyJoints &,
  eprosima::fastcdr::Cdr &);
bool cdr_deserialize(
  eprosima::fastcdr::Cdr &,
  msgs::msg::BodyJoints &);
size_t get_serialized_size(
  const msgs::msg::BodyJoints &,
  size_t current_alignment);
size_t
max_serialized_size_BodyJoints(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);
}  // namespace typesupport_fastrtps_cpp
}  // namespace msg
}  // namespace msgs

namespace msgs
{
namespace msg
{
namespace typesupport_fastrtps_cpp
{
bool cdr_serialize(
  const msgs::msg::ArmJoints &,
  eprosima::fastcdr::Cdr &);
bool cdr_deserialize(
  eprosima::fastcdr::Cdr &,
  msgs::msg::ArmJoints &);
size_t get_serialized_size(
  const msgs::msg::ArmJoints &,
  size_t current_alignment);
size_t
max_serialized_size_ArmJoints(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);
}  // namespace typesupport_fastrtps_cpp
}  // namespace msg
}  // namespace msgs

// functions for msgs::msg::ArmJoints already declared above

namespace msgs
{
namespace msg
{
namespace typesupport_fastrtps_cpp
{
bool cdr_serialize(
  const msgs::msg::HandJoints &,
  eprosima::fastcdr::Cdr &);
bool cdr_deserialize(
  eprosima::fastcdr::Cdr &,
  msgs::msg::HandJoints &);
size_t get_serialized_size(
  const msgs::msg::HandJoints &,
  size_t current_alignment);
size_t
max_serialized_size_HandJoints(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);
}  // namespace typesupport_fastrtps_cpp
}  // namespace msg
}  // namespace msgs

// functions for msgs::msg::HandJoints already declared above


namespace msgs
{

namespace msg
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_msgs
cdr_serialize(
  const msgs::msg::JointState & ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  // Member: body
  msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.body,
    cdr);
  // Member: left_arm
  msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.left_arm,
    cdr);
  // Member: right_arm
  msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.right_arm,
    cdr);
  // Member: left_hand
  msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.left_hand,
    cdr);
  // Member: right_hand
  msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
    ros_message.right_hand,
    cdr);
  return true;
}

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_msgs
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  msgs::msg::JointState & ros_message)
{
  // Member: body
  msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.body);

  // Member: left_arm
  msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.left_arm);

  // Member: right_arm
  msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.right_arm);

  // Member: left_hand
  msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.left_hand);

  // Member: right_hand
  msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
    cdr, ros_message.right_hand);

  return true;
}  // NOLINT(readability/fn_size)

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_msgs
get_serialized_size(
  const msgs::msg::JointState & ros_message,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // Member: body

  current_alignment +=
    msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.body, current_alignment);
  // Member: left_arm

  current_alignment +=
    msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.left_arm, current_alignment);
  // Member: right_arm

  current_alignment +=
    msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.right_arm, current_alignment);
  // Member: left_hand

  current_alignment +=
    msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.left_hand, current_alignment);
  // Member: right_hand

  current_alignment +=
    msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
    ros_message.right_hand, current_alignment);

  return current_alignment - initial_alignment;
}

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_msgs
max_serialized_size_JointState(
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


  // Member: body
  {
    size_t array_size = 1;


    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size =
        msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_BodyJoints(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Member: left_arm
  {
    size_t array_size = 1;


    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size =
        msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_ArmJoints(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Member: right_arm
  {
    size_t array_size = 1;


    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size =
        msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_ArmJoints(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Member: left_hand
  {
    size_t array_size = 1;


    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size =
        msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_HandJoints(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  // Member: right_hand
  {
    size_t array_size = 1;


    last_member_size = 0;
    for (size_t index = 0; index < array_size; ++index) {
      bool inner_full_bounded;
      bool inner_is_plain;
      size_t inner_size =
        msgs::msg::typesupport_fastrtps_cpp::max_serialized_size_HandJoints(
        inner_full_bounded, inner_is_plain, current_alignment);
      last_member_size += inner_size;
      current_alignment += inner_size;
      full_bounded &= inner_full_bounded;
      is_plain &= inner_is_plain;
    }
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = msgs::msg::JointState;
    is_plain =
      (
      offsetof(DataType, right_hand) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static bool _JointState__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  auto typed_message =
    static_cast<const msgs::msg::JointState *>(
    untyped_ros_message);
  return cdr_serialize(*typed_message, cdr);
}

static bool _JointState__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  auto typed_message =
    static_cast<msgs::msg::JointState *>(
    untyped_ros_message);
  return cdr_deserialize(cdr, *typed_message);
}

static uint32_t _JointState__get_serialized_size(
  const void * untyped_ros_message)
{
  auto typed_message =
    static_cast<const msgs::msg::JointState *>(
    untyped_ros_message);
  return static_cast<uint32_t>(get_serialized_size(*typed_message, 0));
}

static size_t _JointState__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_JointState(full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}

static message_type_support_callbacks_t _JointState__callbacks = {
  "msgs::msg",
  "JointState",
  _JointState__cdr_serialize,
  _JointState__cdr_deserialize,
  _JointState__get_serialized_size,
  _JointState__max_serialized_size
};

static rosidl_message_type_support_t _JointState__handle = {
  rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
  &_JointState__callbacks,
  get_message_typesupport_handle_function,
};

}  // namespace typesupport_fastrtps_cpp

}  // namespace msg

}  // namespace msgs

namespace rosidl_typesupport_fastrtps_cpp
{

template<>
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_EXPORT_msgs
const rosidl_message_type_support_t *
get_message_type_support_handle<msgs::msg::JointState>()
{
  return &msgs::msg::typesupport_fastrtps_cpp::_JointState__handle;
}

}  // namespace rosidl_typesupport_fastrtps_cpp

#ifdef __cplusplus
extern "C"
{
#endif

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, msgs, msg, JointState)() {
  return &msgs::msg::typesupport_fastrtps_cpp::_JointState__handle;
}

#ifdef __cplusplus
}
#endif
