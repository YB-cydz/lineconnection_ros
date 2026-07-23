// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from msgs:msg/JointState.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__JOINT_STATE__BUILDER_HPP_
#define MSGS__MSG__DETAIL__JOINT_STATE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "msgs/msg/detail/joint_state__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace msgs
{

namespace msg
{

namespace builder
{

class Init_JointState_right_hand
{
public:
  explicit Init_JointState_right_hand(::msgs::msg::JointState & msg)
  : msg_(msg)
  {}
  ::msgs::msg::JointState right_hand(::msgs::msg::JointState::_right_hand_type arg)
  {
    msg_.right_hand = std::move(arg);
    return std::move(msg_);
  }

private:
  ::msgs::msg::JointState msg_;
};

class Init_JointState_left_hand
{
public:
  explicit Init_JointState_left_hand(::msgs::msg::JointState & msg)
  : msg_(msg)
  {}
  Init_JointState_right_hand left_hand(::msgs::msg::JointState::_left_hand_type arg)
  {
    msg_.left_hand = std::move(arg);
    return Init_JointState_right_hand(msg_);
  }

private:
  ::msgs::msg::JointState msg_;
};

class Init_JointState_right_arm
{
public:
  explicit Init_JointState_right_arm(::msgs::msg::JointState & msg)
  : msg_(msg)
  {}
  Init_JointState_left_hand right_arm(::msgs::msg::JointState::_right_arm_type arg)
  {
    msg_.right_arm = std::move(arg);
    return Init_JointState_left_hand(msg_);
  }

private:
  ::msgs::msg::JointState msg_;
};

class Init_JointState_left_arm
{
public:
  explicit Init_JointState_left_arm(::msgs::msg::JointState & msg)
  : msg_(msg)
  {}
  Init_JointState_right_arm left_arm(::msgs::msg::JointState::_left_arm_type arg)
  {
    msg_.left_arm = std::move(arg);
    return Init_JointState_right_arm(msg_);
  }

private:
  ::msgs::msg::JointState msg_;
};

class Init_JointState_body
{
public:
  Init_JointState_body()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_JointState_left_arm body(::msgs::msg::JointState::_body_type arg)
  {
    msg_.body = std::move(arg);
    return Init_JointState_left_arm(msg_);
  }

private:
  ::msgs::msg::JointState msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::msgs::msg::JointState>()
{
  return msgs::msg::builder::Init_JointState_body();
}

}  // namespace msgs

#endif  // MSGS__MSG__DETAIL__JOINT_STATE__BUILDER_HPP_
