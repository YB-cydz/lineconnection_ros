// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from msgs:msg/HandJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__HAND_JOINTS__BUILDER_HPP_
#define MSGS__MSG__DETAIL__HAND_JOINTS__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "msgs/msg/detail/hand_joints__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace msgs
{

namespace msg
{

namespace builder
{

class Init_HandJoints_little_2
{
public:
  explicit Init_HandJoints_little_2(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  ::msgs::msg::HandJoints little_2(::msgs::msg::HandJoints::_little_2_type arg)
  {
    msg_.little_2 = std::move(arg);
    return std::move(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_little_1
{
public:
  explicit Init_HandJoints_little_1(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_little_2 little_1(::msgs::msg::HandJoints::_little_1_type arg)
  {
    msg_.little_1 = std::move(arg);
    return Init_HandJoints_little_2(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_ring_2
{
public:
  explicit Init_HandJoints_ring_2(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_little_1 ring_2(::msgs::msg::HandJoints::_ring_2_type arg)
  {
    msg_.ring_2 = std::move(arg);
    return Init_HandJoints_little_1(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_ring_1
{
public:
  explicit Init_HandJoints_ring_1(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_ring_2 ring_1(::msgs::msg::HandJoints::_ring_1_type arg)
  {
    msg_.ring_1 = std::move(arg);
    return Init_HandJoints_ring_2(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_middle_2
{
public:
  explicit Init_HandJoints_middle_2(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_ring_1 middle_2(::msgs::msg::HandJoints::_middle_2_type arg)
  {
    msg_.middle_2 = std::move(arg);
    return Init_HandJoints_ring_1(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_middle_1
{
public:
  explicit Init_HandJoints_middle_1(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_middle_2 middle_1(::msgs::msg::HandJoints::_middle_1_type arg)
  {
    msg_.middle_1 = std::move(arg);
    return Init_HandJoints_middle_2(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_index_2
{
public:
  explicit Init_HandJoints_index_2(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_middle_1 index_2(::msgs::msg::HandJoints::_index_2_type arg)
  {
    msg_.index_2 = std::move(arg);
    return Init_HandJoints_middle_1(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_index_1
{
public:
  explicit Init_HandJoints_index_1(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_index_2 index_1(::msgs::msg::HandJoints::_index_1_type arg)
  {
    msg_.index_1 = std::move(arg);
    return Init_HandJoints_index_2(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_thumb_4
{
public:
  explicit Init_HandJoints_thumb_4(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_index_1 thumb_4(::msgs::msg::HandJoints::_thumb_4_type arg)
  {
    msg_.thumb_4 = std::move(arg);
    return Init_HandJoints_index_1(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_thumb_3
{
public:
  explicit Init_HandJoints_thumb_3(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_thumb_4 thumb_3(::msgs::msg::HandJoints::_thumb_3_type arg)
  {
    msg_.thumb_3 = std::move(arg);
    return Init_HandJoints_thumb_4(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_thumb_2
{
public:
  explicit Init_HandJoints_thumb_2(::msgs::msg::HandJoints & msg)
  : msg_(msg)
  {}
  Init_HandJoints_thumb_3 thumb_2(::msgs::msg::HandJoints::_thumb_2_type arg)
  {
    msg_.thumb_2 = std::move(arg);
    return Init_HandJoints_thumb_3(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

class Init_HandJoints_thumb_1
{
public:
  Init_HandJoints_thumb_1()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_HandJoints_thumb_2 thumb_1(::msgs::msg::HandJoints::_thumb_1_type arg)
  {
    msg_.thumb_1 = std::move(arg);
    return Init_HandJoints_thumb_2(msg_);
  }

private:
  ::msgs::msg::HandJoints msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::msgs::msg::HandJoints>()
{
  return msgs::msg::builder::Init_HandJoints_thumb_1();
}

}  // namespace msgs

#endif  // MSGS__MSG__DETAIL__HAND_JOINTS__BUILDER_HPP_
