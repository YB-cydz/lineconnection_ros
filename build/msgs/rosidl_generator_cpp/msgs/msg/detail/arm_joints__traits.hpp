// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from msgs:msg/ArmJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__ARM_JOINTS__TRAITS_HPP_
#define MSGS__MSG__DETAIL__ARM_JOINTS__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "msgs/msg/detail/arm_joints__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const ArmJoints & msg,
  std::ostream & out)
{
  out << "{";
  // member: shoulder_pitch
  {
    out << "shoulder_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.shoulder_pitch, out);
    out << ", ";
  }

  // member: shoulder_roll
  {
    out << "shoulder_roll: ";
    rosidl_generator_traits::value_to_yaml(msg.shoulder_roll, out);
    out << ", ";
  }

  // member: shoulder_yaw
  {
    out << "shoulder_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.shoulder_yaw, out);
    out << ", ";
  }

  // member: elbow_pitch
  {
    out << "elbow_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.elbow_pitch, out);
    out << ", ";
  }

  // member: elbow_yaw
  {
    out << "elbow_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.elbow_yaw, out);
    out << ", ";
  }

  // member: wrist_pitch
  {
    out << "wrist_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.wrist_pitch, out);
    out << ", ";
  }

  // member: wrist_roll
  {
    out << "wrist_roll: ";
    rosidl_generator_traits::value_to_yaml(msg.wrist_roll, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const ArmJoints & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: shoulder_pitch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "shoulder_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.shoulder_pitch, out);
    out << "\n";
  }

  // member: shoulder_roll
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "shoulder_roll: ";
    rosidl_generator_traits::value_to_yaml(msg.shoulder_roll, out);
    out << "\n";
  }

  // member: shoulder_yaw
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "shoulder_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.shoulder_yaw, out);
    out << "\n";
  }

  // member: elbow_pitch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "elbow_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.elbow_pitch, out);
    out << "\n";
  }

  // member: elbow_yaw
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "elbow_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.elbow_yaw, out);
    out << "\n";
  }

  // member: wrist_pitch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "wrist_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.wrist_pitch, out);
    out << "\n";
  }

  // member: wrist_roll
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "wrist_roll: ";
    rosidl_generator_traits::value_to_yaml(msg.wrist_roll, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ArmJoints & msg, bool use_flow_style = false)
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
  const msgs::msg::ArmJoints & msg,
  std::ostream & out, size_t indentation = 0)
{
  msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const msgs::msg::ArmJoints & msg)
{
  return msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<msgs::msg::ArmJoints>()
{
  return "msgs::msg::ArmJoints";
}

template<>
inline const char * name<msgs::msg::ArmJoints>()
{
  return "msgs/msg/ArmJoints";
}

template<>
struct has_fixed_size<msgs::msg::ArmJoints>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<msgs::msg::ArmJoints>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<msgs::msg::ArmJoints>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // MSGS__MSG__DETAIL__ARM_JOINTS__TRAITS_HPP_
