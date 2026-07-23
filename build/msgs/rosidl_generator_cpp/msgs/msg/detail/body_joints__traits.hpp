// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from msgs:msg/BodyJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__BODY_JOINTS__TRAITS_HPP_
#define MSGS__MSG__DETAIL__BODY_JOINTS__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "msgs/msg/detail/body_joints__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const BodyJoints & msg,
  std::ostream & out)
{
  out << "{";
  // member: first_leg_pitch
  {
    out << "first_leg_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.first_leg_pitch, out);
    out << ", ";
  }

  // member: second_leg_pitch
  {
    out << "second_leg_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.second_leg_pitch, out);
    out << ", ";
  }

  // member: waist_pitch
  {
    out << "waist_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.waist_pitch, out);
    out << ", ";
  }

  // member: waist_yaw
  {
    out << "waist_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.waist_yaw, out);
    out << ", ";
  }

  // member: head_yaw
  {
    out << "head_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.head_yaw, out);
    out << ", ";
  }

  // member: head_pitch
  {
    out << "head_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.head_pitch, out);
    out << ", ";
  }

  // member: head_roll
  {
    out << "head_roll: ";
    rosidl_generator_traits::value_to_yaml(msg.head_roll, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const BodyJoints & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: first_leg_pitch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "first_leg_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.first_leg_pitch, out);
    out << "\n";
  }

  // member: second_leg_pitch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "second_leg_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.second_leg_pitch, out);
    out << "\n";
  }

  // member: waist_pitch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "waist_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.waist_pitch, out);
    out << "\n";
  }

  // member: waist_yaw
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "waist_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.waist_yaw, out);
    out << "\n";
  }

  // member: head_yaw
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "head_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.head_yaw, out);
    out << "\n";
  }

  // member: head_pitch
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "head_pitch: ";
    rosidl_generator_traits::value_to_yaml(msg.head_pitch, out);
    out << "\n";
  }

  // member: head_roll
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "head_roll: ";
    rosidl_generator_traits::value_to_yaml(msg.head_roll, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const BodyJoints & msg, bool use_flow_style = false)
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
  const msgs::msg::BodyJoints & msg,
  std::ostream & out, size_t indentation = 0)
{
  msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const msgs::msg::BodyJoints & msg)
{
  return msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<msgs::msg::BodyJoints>()
{
  return "msgs::msg::BodyJoints";
}

template<>
inline const char * name<msgs::msg::BodyJoints>()
{
  return "msgs/msg/BodyJoints";
}

template<>
struct has_fixed_size<msgs::msg::BodyJoints>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<msgs::msg::BodyJoints>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<msgs::msg::BodyJoints>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // MSGS__MSG__DETAIL__BODY_JOINTS__TRAITS_HPP_
