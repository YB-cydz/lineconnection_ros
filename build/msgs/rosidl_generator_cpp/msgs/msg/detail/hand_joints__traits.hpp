// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from msgs:msg/HandJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__HAND_JOINTS__TRAITS_HPP_
#define MSGS__MSG__DETAIL__HAND_JOINTS__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "msgs/msg/detail/hand_joints__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace msgs
{

namespace msg
{

inline void to_flow_style_yaml(
  const HandJoints & msg,
  std::ostream & out)
{
  out << "{";
  // member: thumb_1
  {
    out << "thumb_1: ";
    rosidl_generator_traits::value_to_yaml(msg.thumb_1, out);
    out << ", ";
  }

  // member: thumb_2
  {
    out << "thumb_2: ";
    rosidl_generator_traits::value_to_yaml(msg.thumb_2, out);
    out << ", ";
  }

  // member: thumb_3
  {
    out << "thumb_3: ";
    rosidl_generator_traits::value_to_yaml(msg.thumb_3, out);
    out << ", ";
  }

  // member: thumb_4
  {
    out << "thumb_4: ";
    rosidl_generator_traits::value_to_yaml(msg.thumb_4, out);
    out << ", ";
  }

  // member: index_1
  {
    out << "index_1: ";
    rosidl_generator_traits::value_to_yaml(msg.index_1, out);
    out << ", ";
  }

  // member: index_2
  {
    out << "index_2: ";
    rosidl_generator_traits::value_to_yaml(msg.index_2, out);
    out << ", ";
  }

  // member: middle_1
  {
    out << "middle_1: ";
    rosidl_generator_traits::value_to_yaml(msg.middle_1, out);
    out << ", ";
  }

  // member: middle_2
  {
    out << "middle_2: ";
    rosidl_generator_traits::value_to_yaml(msg.middle_2, out);
    out << ", ";
  }

  // member: ring_1
  {
    out << "ring_1: ";
    rosidl_generator_traits::value_to_yaml(msg.ring_1, out);
    out << ", ";
  }

  // member: ring_2
  {
    out << "ring_2: ";
    rosidl_generator_traits::value_to_yaml(msg.ring_2, out);
    out << ", ";
  }

  // member: little_1
  {
    out << "little_1: ";
    rosidl_generator_traits::value_to_yaml(msg.little_1, out);
    out << ", ";
  }

  // member: little_2
  {
    out << "little_2: ";
    rosidl_generator_traits::value_to_yaml(msg.little_2, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const HandJoints & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: thumb_1
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "thumb_1: ";
    rosidl_generator_traits::value_to_yaml(msg.thumb_1, out);
    out << "\n";
  }

  // member: thumb_2
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "thumb_2: ";
    rosidl_generator_traits::value_to_yaml(msg.thumb_2, out);
    out << "\n";
  }

  // member: thumb_3
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "thumb_3: ";
    rosidl_generator_traits::value_to_yaml(msg.thumb_3, out);
    out << "\n";
  }

  // member: thumb_4
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "thumb_4: ";
    rosidl_generator_traits::value_to_yaml(msg.thumb_4, out);
    out << "\n";
  }

  // member: index_1
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "index_1: ";
    rosidl_generator_traits::value_to_yaml(msg.index_1, out);
    out << "\n";
  }

  // member: index_2
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "index_2: ";
    rosidl_generator_traits::value_to_yaml(msg.index_2, out);
    out << "\n";
  }

  // member: middle_1
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "middle_1: ";
    rosidl_generator_traits::value_to_yaml(msg.middle_1, out);
    out << "\n";
  }

  // member: middle_2
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "middle_2: ";
    rosidl_generator_traits::value_to_yaml(msg.middle_2, out);
    out << "\n";
  }

  // member: ring_1
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "ring_1: ";
    rosidl_generator_traits::value_to_yaml(msg.ring_1, out);
    out << "\n";
  }

  // member: ring_2
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "ring_2: ";
    rosidl_generator_traits::value_to_yaml(msg.ring_2, out);
    out << "\n";
  }

  // member: little_1
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "little_1: ";
    rosidl_generator_traits::value_to_yaml(msg.little_1, out);
    out << "\n";
  }

  // member: little_2
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "little_2: ";
    rosidl_generator_traits::value_to_yaml(msg.little_2, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const HandJoints & msg, bool use_flow_style = false)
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
  const msgs::msg::HandJoints & msg,
  std::ostream & out, size_t indentation = 0)
{
  msgs::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use msgs::msg::to_yaml() instead")]]
inline std::string to_yaml(const msgs::msg::HandJoints & msg)
{
  return msgs::msg::to_yaml(msg);
}

template<>
inline const char * data_type<msgs::msg::HandJoints>()
{
  return "msgs::msg::HandJoints";
}

template<>
inline const char * name<msgs::msg::HandJoints>()
{
  return "msgs/msg/HandJoints";
}

template<>
struct has_fixed_size<msgs::msg::HandJoints>
  : std::integral_constant<bool, true> {};

template<>
struct has_bounded_size<msgs::msg::HandJoints>
  : std::integral_constant<bool, true> {};

template<>
struct is_message<msgs::msg::HandJoints>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // MSGS__MSG__DETAIL__HAND_JOINTS__TRAITS_HPP_
