// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from msgs:msg/JointState.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__JOINT_STATE__TRAITS_HPP_
#define MSGS__MSG__DETAIL__JOINT_STATE__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "msgs/msg/detail/joint_state__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'body'
#include "msgs/msg/detail/body_joints__traits.hpp"
// Member 'left_arm'
// Member 'right_arm'
#include "msgs/msg/detail/arm_joints__traits.hpp"
// Member 'left_hand'
// Member 'right_hand'
#include "msgs/msg/detail/hand_joints__traits.hpp"

namespace msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const JointState & msg,
  std::ostream & out)
{
  out << "{";
  // member: body
  {
    out << "body: ";
    to_flow_style_yaml(msg.body, out);
    out << ", ";
  }

  // member: left_arm
  {
    out << "left_arm: ";
    to_flow_style_yaml(msg.left_arm, out);
    out << ", ";
  }

  // member: right_arm
  {
    out << "right_arm: ";
    to_flow_style_yaml(msg.right_arm, out);
    out << ", ";
  }

  // member: left_hand
  {
    out << "left_hand: ";
    to_flow_style_yaml(msg.left_hand, out);
    out << ", ";
  }

  // member: right_hand
  {
    out << "right_hand: ";
    to_flow_style_yaml(msg.right_hand, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const JointState & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: body
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "body:\n";
    to_block_style_yaml(msg.body, out, indentation + 2);
  }

  // member: left_arm
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_arm:\n";
    to_block_style_yaml(msg.left_arm, out, indentation + 2);
  }

  // member: right_arm
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_arm:\n";
    to_block_style_yaml(msg.right_arm, out, indentation + 2);
  }

  // member: left_hand
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "left_hand:\n";
    to_block_style_yaml(msg.left_hand, out, indentation + 2);
  }

  // member: right_hand
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "right_hand:\n";
    to_block_style_yaml(msg.right_hand, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const JointState & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace msgs

namespace rosidl_generator_traits
{

[[deprecated("use msgs::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const msgs::msg::JointState & msg,
  std::ostream & out, size_t indentation = 0)
{
  msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const msgs::msg::JointState & msg)
{
  return msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<msgs::msg::JointState>()
{
  return "msgs::msg::JointState";
}

template<>
inline const char * name<msgs::msg::JointState>()
{
  return "msgs/msg/JointState";
}

template<>
struct has_fixed_size<msgs::msg::JointState>
  : std::integral_constant<bool, has_fixed_size<msgs::msg::ArmJoints>::value && has_fixed_size<msgs::msg::BodyJoints>::value && has_fixed_size<msgs::msg::HandJoints>::value> {};

template<>
struct has_bounded_size<msgs::msg::JointState>
  : std::integral_constant<bool, has_bounded_size<msgs::msg::ArmJoints>::value && has_bounded_size<msgs::msg::BodyJoints>::value && has_bounded_size<msgs::msg::HandJoints>::value> {};

template<>
struct is_message<msgs::msg::JointState>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // MSGS__MSG__DETAIL__JOINT_STATE__TRAITS_HPP_
