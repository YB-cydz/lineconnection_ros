// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from msgs:msg/BodyJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__BODY_JOINTS__STRUCT_HPP_
#define MSGS__MSG__DETAIL__BODY_JOINTS__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__msgs__msg__BodyJoints __attribute__((deprecated))
#else
# define DEPRECATED__msgs__msg__BodyJoints __declspec(deprecated)
#endif

namespace msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct BodyJoints_
{
  using Type = BodyJoints_<ContainerAllocator>;

  explicit BodyJoints_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->first_leg_pitch = 0.0f;
      this->second_leg_pitch = 0.0f;
      this->waist_pitch = 0.0f;
      this->waist_yaw = 0.0f;
      this->head_yaw = 0.0f;
      this->head_pitch = 0.0f;
      this->head_roll = 0.0f;
    }
  }

  explicit BodyJoints_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->first_leg_pitch = 0.0f;
      this->second_leg_pitch = 0.0f;
      this->waist_pitch = 0.0f;
      this->waist_yaw = 0.0f;
      this->head_yaw = 0.0f;
      this->head_pitch = 0.0f;
      this->head_roll = 0.0f;
    }
  }

  // field types and members
  using _first_leg_pitch_type =
    float;
  _first_leg_pitch_type first_leg_pitch;
  using _second_leg_pitch_type =
    float;
  _second_leg_pitch_type second_leg_pitch;
  using _waist_pitch_type =
    float;
  _waist_pitch_type waist_pitch;
  using _waist_yaw_type =
    float;
  _waist_yaw_type waist_yaw;
  using _head_yaw_type =
    float;
  _head_yaw_type head_yaw;
  using _head_pitch_type =
    float;
  _head_pitch_type head_pitch;
  using _head_roll_type =
    float;
  _head_roll_type head_roll;

  // setters for named parameter idiom
  Type & set__first_leg_pitch(
    const float & _arg)
  {
    this->first_leg_pitch = _arg;
    return *this;
  }
  Type & set__second_leg_pitch(
    const float & _arg)
  {
    this->second_leg_pitch = _arg;
    return *this;
  }
  Type & set__waist_pitch(
    const float & _arg)
  {
    this->waist_pitch = _arg;
    return *this;
  }
  Type & set__waist_yaw(
    const float & _arg)
  {
    this->waist_yaw = _arg;
    return *this;
  }
  Type & set__head_yaw(
    const float & _arg)
  {
    this->head_yaw = _arg;
    return *this;
  }
  Type & set__head_pitch(
    const float & _arg)
  {
    this->head_pitch = _arg;
    return *this;
  }
  Type & set__head_roll(
    const float & _arg)
  {
    this->head_roll = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    msgs::msg::BodyJoints_<ContainerAllocator> *;
  using ConstRawPtr =
    const msgs::msg::BodyJoints_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<msgs::msg::BodyJoints_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<msgs::msg::BodyJoints_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      msgs::msg::BodyJoints_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<msgs::msg::BodyJoints_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      msgs::msg::BodyJoints_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<msgs::msg::BodyJoints_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<msgs::msg::BodyJoints_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<msgs::msg::BodyJoints_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__msgs__msg__BodyJoints
    std::shared_ptr<msgs::msg::BodyJoints_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__msgs__msg__BodyJoints
    std::shared_ptr<msgs::msg::BodyJoints_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const BodyJoints_ & other) const
  {
    if (this->first_leg_pitch != other.first_leg_pitch) {
      return false;
    }
    if (this->second_leg_pitch != other.second_leg_pitch) {
      return false;
    }
    if (this->waist_pitch != other.waist_pitch) {
      return false;
    }
    if (this->waist_yaw != other.waist_yaw) {
      return false;
    }
    if (this->head_yaw != other.head_yaw) {
      return false;
    }
    if (this->head_pitch != other.head_pitch) {
      return false;
    }
    if (this->head_roll != other.head_roll) {
      return false;
    }
    return true;
  }
  bool operator!=(const BodyJoints_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct BodyJoints_

// alias to use template instance with default allocator
using BodyJoints =
  msgs::msg::BodyJoints_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace msgs

#endif  // MSGS__MSG__DETAIL__BODY_JOINTS__STRUCT_HPP_
