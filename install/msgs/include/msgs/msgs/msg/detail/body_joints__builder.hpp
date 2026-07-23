// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from msgs:msg/BodyJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__BODY_JOINTS__BUILDER_HPP_
#define MSGS__MSG__DETAIL__BODY_JOINTS__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "msgs/msg/detail/body_joints__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace msgs
{

namespace msg
{

namespace builder
{

class Init_BodyJoints_head_roll
{
public:
  explicit Init_BodyJoints_head_roll(::msgs::msg::BodyJoints & msg)
  : msg_(msg)
  {}
  ::msgs::msg::BodyJoints head_roll(::msgs::msg::BodyJoints::_head_roll_type arg)
  {
    msg_.head_roll = std::move(arg);
    return std::move(msg_);
  }

private:
  ::msgs::msg::BodyJoints msg_;
};

class Init_BodyJoints_head_pitch
{
public:
  explicit Init_BodyJoints_head_pitch(::msgs::msg::BodyJoints & msg)
  : msg_(msg)
  {}
  Init_BodyJoints_head_roll head_pitch(::msgs::msg::BodyJoints::_head_pitch_type arg)
  {
    msg_.head_pitch = std::move(arg);
    return Init_BodyJoints_head_roll(msg_);
  }

private:
  ::msgs::msg::BodyJoints msg_;
};

class Init_BodyJoints_head_yaw
{
public:
  explicit Init_BodyJoints_head_yaw(::msgs::msg::BodyJoints & msg)
  : msg_(msg)
  {}
  Init_BodyJoints_head_pitch head_yaw(::msgs::msg::BodyJoints::_head_yaw_type arg)
  {
    msg_.head_yaw = std::move(arg);
    return Init_BodyJoints_head_pitch(msg_);
  }

private:
  ::msgs::msg::BodyJoints msg_;
};

class Init_BodyJoints_waist_yaw
{
public:
  explicit Init_BodyJoints_waist_yaw(::msgs::msg::BodyJoints & msg)
  : msg_(msg)
  {}
  Init_BodyJoints_head_yaw waist_yaw(::msgs::msg::BodyJoints::_waist_yaw_type arg)
  {
    msg_.waist_yaw = std::move(arg);
    return Init_BodyJoints_head_yaw(msg_);
  }

private:
  ::msgs::msg::BodyJoints msg_;
};

class Init_BodyJoints_waist_pitch
{
public:
  explicit Init_BodyJoints_waist_pitch(::msgs::msg::BodyJoints & msg)
  : msg_(msg)
  {}
  Init_BodyJoints_waist_yaw waist_pitch(::msgs::msg::BodyJoints::_waist_pitch_type arg)
  {
    msg_.waist_pitch = std::move(arg);
    return Init_BodyJoints_waist_yaw(msg_);
  }

private:
  ::msgs::msg::BodyJoints msg_;
};

class Init_BodyJoints_second_leg_pitch
{
public:
  explicit Init_BodyJoints_second_leg_pitch(::msgs::msg::BodyJoints & msg)
  : msg_(msg)
  {}
  Init_BodyJoints_waist_pitch second_leg_pitch(::msgs::msg::BodyJoints::_second_leg_pitch_type arg)
  {
    msg_.second_leg_pitch = std::move(arg);
    return Init_BodyJoints_waist_pitch(msg_);
  }

private:
  ::msgs::msg::BodyJoints msg_;
};

class Init_BodyJoints_first_leg_pitch
{
public:
  Init_BodyJoints_first_leg_pitch()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_BodyJoints_second_leg_pitch first_leg_pitch(::msgs::msg::BodyJoints::_first_leg_pitch_type arg)
  {
    msg_.first_leg_pitch = std::move(arg);
    return Init_BodyJoints_second_leg_pitch(msg_);
  }

private:
  ::msgs::msg::BodyJoints msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::msgs::msg::BodyJoints>()
{
  return msgs::msg::builder::Init_BodyJoints_first_leg_pitch();
}

}  // namespace msgs

#endif  // MSGS__MSG__DETAIL__BODY_JOINTS__BUILDER_HPP_
