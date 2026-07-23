// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from msgs:msg/JointState.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__JOINT_STATE__STRUCT_HPP_
#define MSGS__MSG__DETAIL__JOINT_STATE__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'body'
#include "msgs/msg/detail/body_joints__struct.hpp"
// Member 'left_arm'
// Member 'right_arm'
#include "msgs/msg/detail/arm_joints__struct.hpp"
// Member 'left_hand'
// Member 'right_hand'
#include "msgs/msg/detail/hand_joints__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__msgs__msg__JointState __attribute__((deprecated))
#else
# define DEPRECATED__msgs__msg__JointState __declspec(deprecated)
#endif

namespace msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct JointState_
{
  using Type = JointState_<ContainerAllocator>;

  explicit JointState_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : body(_init),
    left_arm(_init),
    right_arm(_init),
    left_hand(_init),
    right_hand(_init)
  {
    (void)_init;
  }

  explicit JointState_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : body(_alloc, _init),
    left_arm(_alloc, _init),
    right_arm(_alloc, _init),
    left_hand(_alloc, _init),
    right_hand(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _body_type =
    msgs::msg::BodyJoints_<ContainerAllocator>;
  _body_type body;
  using _left_arm_type =
    msgs::msg::ArmJoints_<ContainerAllocator>;
  _left_arm_type left_arm;
  using _right_arm_type =
    msgs::msg::ArmJoints_<ContainerAllocator>;
  _right_arm_type right_arm;
  using _left_hand_type =
    msgs::msg::HandJoints_<ContainerAllocator>;
  _left_hand_type left_hand;
  using _right_hand_type =
    msgs::msg::HandJoints_<ContainerAllocator>;
  _right_hand_type right_hand;

  // setters for named parameter idiom
  Type & set__body(
    const msgs::msg::BodyJoints_<ContainerAllocator> & _arg)
  {
    this->body = _arg;
    return *this;
  }
  Type & set__left_arm(
    const msgs::msg::ArmJoints_<ContainerAllocator> & _arg)
  {
    this->left_arm = _arg;
    return *this;
  }
  Type & set__right_arm(
    const msgs::msg::ArmJoints_<ContainerAllocator> & _arg)
  {
    this->right_arm = _arg;
    return *this;
  }
  Type & set__left_hand(
    const msgs::msg::HandJoints_<ContainerAllocator> & _arg)
  {
    this->left_hand = _arg;
    return *this;
  }
  Type & set__right_hand(
    const msgs::msg::HandJoints_<ContainerAllocator> & _arg)
  {
    this->right_hand = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    msgs::msg::JointState_<ContainerAllocator> *;
  using ConstRawPtr =
    const msgs::msg::JointState_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<msgs::msg::JointState_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<msgs::msg::JointState_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      msgs::msg::JointState_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<msgs::msg::JointState_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      msgs::msg::JointState_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<msgs::msg::JointState_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<msgs::msg::JointState_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<msgs::msg::JointState_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__msgs__msg__JointState
    std::shared_ptr<msgs::msg::JointState_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__msgs__msg__JointState
    std::shared_ptr<msgs::msg::JointState_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const JointState_ & other) const
  {
    if (this->body != other.body) {
      return false;
    }
    if (this->left_arm != other.left_arm) {
      return false;
    }
    if (this->right_arm != other.right_arm) {
      return false;
    }
    if (this->left_hand != other.left_hand) {
      return false;
    }
    if (this->right_hand != other.right_hand) {
      return false;
    }
    return true;
  }
  bool operator!=(const JointState_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct JointState_

// alias to use template instance with default allocator
using JointState =
  msgs::msg::JointState_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace msgs

#endif  // MSGS__MSG__DETAIL__JOINT_STATE__STRUCT_HPP_
