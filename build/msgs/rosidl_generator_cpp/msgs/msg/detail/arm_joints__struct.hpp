// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from msgs:msg/ArmJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__ARM_JOINTS__STRUCT_HPP_
#define MSGS__MSG__DETAIL__ARM_JOINTS__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__msgs__msg__ArmJoints __attribute__((deprecated))
#else
# define DEPRECATED__msgs__msg__ArmJoints __declspec(deprecated)
#endif

namespace msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ArmJoints_
{
  using Type = ArmJoints_<ContainerAllocator>;

  explicit ArmJoints_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->shoulder_pitch = 0.0f;
      this->shoulder_roll = 0.0f;
      this->shoulder_yaw = 0.0f;
      this->elbow_pitch = 0.0f;
      this->elbow_yaw = 0.0f;
      this->wrist_pitch = 0.0f;
      this->wrist_roll = 0.0f;
    }
  }

  explicit ArmJoints_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->shoulder_pitch = 0.0f;
      this->shoulder_roll = 0.0f;
      this->shoulder_yaw = 0.0f;
      this->elbow_pitch = 0.0f;
      this->elbow_yaw = 0.0f;
      this->wrist_pitch = 0.0f;
      this->wrist_roll = 0.0f;
    }
  }

  // field types and members
  using _shoulder_pitch_type =
    float;
  _shoulder_pitch_type shoulder_pitch;
  using _shoulder_roll_type =
    float;
  _shoulder_roll_type shoulder_roll;
  using _shoulder_yaw_type =
    float;
  _shoulder_yaw_type shoulder_yaw;
  using _elbow_pitch_type =
    float;
  _elbow_pitch_type elbow_pitch;
  using _elbow_yaw_type =
    float;
  _elbow_yaw_type elbow_yaw;
  using _wrist_pitch_type =
    float;
  _wrist_pitch_type wrist_pitch;
  using _wrist_roll_type =
    float;
  _wrist_roll_type wrist_roll;

  // setters for named parameter idiom
  Type & set__shoulder_pitch(
    const float & _arg)
  {
    this->shoulder_pitch = _arg;
    return *this;
  }
  Type & set__shoulder_roll(
    const float & _arg)
  {
    this->shoulder_roll = _arg;
    return *this;
  }
  Type & set__shoulder_yaw(
    const float & _arg)
  {
    this->shoulder_yaw = _arg;
    return *this;
  }
  Type & set__elbow_pitch(
    const float & _arg)
  {
    this->elbow_pitch = _arg;
    return *this;
  }
  Type & set__elbow_yaw(
    const float & _arg)
  {
    this->elbow_yaw = _arg;
    return *this;
  }
  Type & set__wrist_pitch(
    const float & _arg)
  {
    this->wrist_pitch = _arg;
    return *this;
  }
  Type & set__wrist_roll(
    const float & _arg)
  {
    this->wrist_roll = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    msgs::msg::ArmJoints_<ContainerAllocator> *;
  using ConstRawPtr =
    const msgs::msg::ArmJoints_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<msgs::msg::ArmJoints_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<msgs::msg::ArmJoints_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      msgs::msg::ArmJoints_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<msgs::msg::ArmJoints_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      msgs::msg::ArmJoints_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<msgs::msg::ArmJoints_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<msgs::msg::ArmJoints_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<msgs::msg::ArmJoints_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__msgs__msg__ArmJoints
    std::shared_ptr<msgs::msg::ArmJoints_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__msgs__msg__ArmJoints
    std::shared_ptr<msgs::msg::ArmJoints_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ArmJoints_ & other) const
  {
    if (this->shoulder_pitch != other.shoulder_pitch) {
      return false;
    }
    if (this->shoulder_roll != other.shoulder_roll) {
      return false;
    }
    if (this->shoulder_yaw != other.shoulder_yaw) {
      return false;
    }
    if (this->elbow_pitch != other.elbow_pitch) {
      return false;
    }
    if (this->elbow_yaw != other.elbow_yaw) {
      return false;
    }
    if (this->wrist_pitch != other.wrist_pitch) {
      return false;
    }
    if (this->wrist_roll != other.wrist_roll) {
      return false;
    }
    return true;
  }
  bool operator!=(const ArmJoints_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ArmJoints_

// alias to use template instance with default allocator
using ArmJoints =
  msgs::msg::ArmJoints_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace msgs

#endif  // MSGS__MSG__DETAIL__ARM_JOINTS__STRUCT_HPP_
