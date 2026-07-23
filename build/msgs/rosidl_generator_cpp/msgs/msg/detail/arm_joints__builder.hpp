// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from msgs:msg/ArmJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__ARM_JOINTS__BUILDER_HPP_
#define MSGS__MSG__DETAIL__ARM_JOINTS__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "msgs/msg/detail/arm_joints__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace msgs
{

namespace msg
{

namespace builder
{

class Init_ArmJoints_wrist_roll
{
public:
  explicit Init_ArmJoints_wrist_roll(::msgs::msg::ArmJoints & msg)
  : msg_(msg)
  {}
  ::msgs::msg::ArmJoints wrist_roll(::msgs::msg::ArmJoints::_wrist_roll_type arg)
  {
    msg_.wrist_roll = std::move(arg);
    return std::move(msg_);
  }

private:
  ::msgs::msg::ArmJoints msg_;
};

class Init_ArmJoints_wrist_pitch
{
public:
  explicit Init_ArmJoints_wrist_pitch(::msgs::msg::ArmJoints & msg)
  : msg_(msg)
  {}
  Init_ArmJoints_wrist_roll wrist_pitch(::msgs::msg::ArmJoints::_wrist_pitch_type arg)
  {
    msg_.wrist_pitch = std::move(arg);
    return Init_ArmJoints_wrist_roll(msg_);
  }

private:
  ::msgs::msg::ArmJoints msg_;
};

class Init_ArmJoints_elbow_yaw
{
public:
  explicit Init_ArmJoints_elbow_yaw(::msgs::msg::ArmJoints & msg)
  : msg_(msg)
  {}
  Init_ArmJoints_wrist_pitch elbow_yaw(::msgs::msg::ArmJoints::_elbow_yaw_type arg)
  {
    msg_.elbow_yaw = std::move(arg);
    return Init_ArmJoints_wrist_pitch(msg_);
  }

private:
  ::msgs::msg::ArmJoints msg_;
};

class Init_ArmJoints_elbow_pitch
{
public:
  explicit Init_ArmJoints_elbow_pitch(::msgs::msg::ArmJoints & msg)
  : msg_(msg)
  {}
  Init_ArmJoints_elbow_yaw elbow_pitch(::msgs::msg::ArmJoints::_elbow_pitch_type arg)
  {
    msg_.elbow_pitch = std::move(arg);
    return Init_ArmJoints_elbow_yaw(msg_);
  }

private:
  ::msgs::msg::ArmJoints msg_;
};

class Init_ArmJoints_shoulder_yaw
{
public:
  explicit Init_ArmJoints_shoulder_yaw(::msgs::msg::ArmJoints & msg)
  : msg_(msg)
  {}
  Init_ArmJoints_elbow_pitch shoulder_yaw(::msgs::msg::ArmJoints::_shoulder_yaw_type arg)
  {
    msg_.shoulder_yaw = std::move(arg);
    return Init_ArmJoints_elbow_pitch(msg_);
  }

private:
  ::msgs::msg::ArmJoints msg_;
};

class Init_ArmJoints_shoulder_roll
{
public:
  explicit Init_ArmJoints_shoulder_roll(::msgs::msg::ArmJoints & msg)
  : msg_(msg)
  {}
  Init_ArmJoints_shoulder_yaw shoulder_roll(::msgs::msg::ArmJoints::_shoulder_roll_type arg)
  {
    msg_.shoulder_roll = std::move(arg);
    return Init_ArmJoints_shoulder_yaw(msg_);
  }

private:
  ::msgs::msg::ArmJoints msg_;
};

class Init_ArmJoints_shoulder_pitch
{
public:
  Init_ArmJoints_shoulder_pitch()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ArmJoints_shoulder_roll shoulder_pitch(::msgs::msg::ArmJoints::_shoulder_pitch_type arg)
  {
    msg_.shoulder_pitch = std::move(arg);
    return Init_ArmJoints_shoulder_roll(msg_);
  }

private:
  ::msgs::msg::ArmJoints msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::msgs::msg::ArmJoints>()
{
  return msgs::msg::builder::Init_ArmJoints_shoulder_pitch();
}

}  // namespace msgs

#endif  // MSGS__MSG__DETAIL__ARM_JOINTS__BUILDER_HPP_
