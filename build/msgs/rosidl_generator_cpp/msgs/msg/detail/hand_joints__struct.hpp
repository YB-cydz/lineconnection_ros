// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from msgs:msg/HandJoints.idl
// generated code does not contain a copyright notice

#ifndef MSGS__MSG__DETAIL__HAND_JOINTS__STRUCT_HPP_
#define MSGS__MSG__DETAIL__HAND_JOINTS__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__msgs__msg__HandJoints __attribute__((deprecated))
#else
# define DEPRECATED__msgs__msg__HandJoints __declspec(deprecated)
#endif

namespace msgs
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct HandJoints_
{
  using Type = HandJoints_<ContainerAllocator>;

  explicit HandJoints_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->thumb_1 = 0.0f;
      this->thumb_2 = 0.0f;
      this->thumb_3 = 0.0f;
      this->thumb_4 = 0.0f;
      this->index_1 = 0.0f;
      this->index_2 = 0.0f;
      this->middle_1 = 0.0f;
      this->middle_2 = 0.0f;
      this->ring_1 = 0.0f;
      this->ring_2 = 0.0f;
      this->little_1 = 0.0f;
      this->little_2 = 0.0f;
    }
  }

  explicit HandJoints_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    (void)_alloc;
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->thumb_1 = 0.0f;
      this->thumb_2 = 0.0f;
      this->thumb_3 = 0.0f;
      this->thumb_4 = 0.0f;
      this->index_1 = 0.0f;
      this->index_2 = 0.0f;
      this->middle_1 = 0.0f;
      this->middle_2 = 0.0f;
      this->ring_1 = 0.0f;
      this->ring_2 = 0.0f;
      this->little_1 = 0.0f;
      this->little_2 = 0.0f;
    }
  }

  // field types and members
  using _thumb_1_type =
    float;
  _thumb_1_type thumb_1;
  using _thumb_2_type =
    float;
  _thumb_2_type thumb_2;
  using _thumb_3_type =
    float;
  _thumb_3_type thumb_3;
  using _thumb_4_type =
    float;
  _thumb_4_type thumb_4;
  using _index_1_type =
    float;
  _index_1_type index_1;
  using _index_2_type =
    float;
  _index_2_type index_2;
  using _middle_1_type =
    float;
  _middle_1_type middle_1;
  using _middle_2_type =
    float;
  _middle_2_type middle_2;
  using _ring_1_type =
    float;
  _ring_1_type ring_1;
  using _ring_2_type =
    float;
  _ring_2_type ring_2;
  using _little_1_type =
    float;
  _little_1_type little_1;
  using _little_2_type =
    float;
  _little_2_type little_2;

  // setters for named parameter idiom
  Type & set__thumb_1(
    const float & _arg)
  {
    this->thumb_1 = _arg;
    return *this;
  }
  Type & set__thumb_2(
    const float & _arg)
  {
    this->thumb_2 = _arg;
    return *this;
  }
  Type & set__thumb_3(
    const float & _arg)
  {
    this->thumb_3 = _arg;
    return *this;
  }
  Type & set__thumb_4(
    const float & _arg)
  {
    this->thumb_4 = _arg;
    return *this;
  }
  Type & set__index_1(
    const float & _arg)
  {
    this->index_1 = _arg;
    return *this;
  }
  Type & set__index_2(
    const float & _arg)
  {
    this->index_2 = _arg;
    return *this;
  }
  Type & set__middle_1(
    const float & _arg)
  {
    this->middle_1 = _arg;
    return *this;
  }
  Type & set__middle_2(
    const float & _arg)
  {
    this->middle_2 = _arg;
    return *this;
  }
  Type & set__ring_1(
    const float & _arg)
  {
    this->ring_1 = _arg;
    return *this;
  }
  Type & set__ring_2(
    const float & _arg)
  {
    this->ring_2 = _arg;
    return *this;
  }
  Type & set__little_1(
    const float & _arg)
  {
    this->little_1 = _arg;
    return *this;
  }
  Type & set__little_2(
    const float & _arg)
  {
    this->little_2 = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    msgs::msg::HandJoints_<ContainerAllocator> *;
  using ConstRawPtr =
    const msgs::msg::HandJoints_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<msgs::msg::HandJoints_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<msgs::msg::HandJoints_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      msgs::msg::HandJoints_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<msgs::msg::HandJoints_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      msgs::msg::HandJoints_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<msgs::msg::HandJoints_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<msgs::msg::HandJoints_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<msgs::msg::HandJoints_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__msgs__msg__HandJoints
    std::shared_ptr<msgs::msg::HandJoints_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__msgs__msg__HandJoints
    std::shared_ptr<msgs::msg::HandJoints_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const HandJoints_ & other) const
  {
    if (this->thumb_1 != other.thumb_1) {
      return false;
    }
    if (this->thumb_2 != other.thumb_2) {
      return false;
    }
    if (this->thumb_3 != other.thumb_3) {
      return false;
    }
    if (this->thumb_4 != other.thumb_4) {
      return false;
    }
    if (this->index_1 != other.index_1) {
      return false;
    }
    if (this->index_2 != other.index_2) {
      return false;
    }
    if (this->middle_1 != other.middle_1) {
      return false;
    }
    if (this->middle_2 != other.middle_2) {
      return false;
    }
    if (this->ring_1 != other.ring_1) {
      return false;
    }
    if (this->ring_2 != other.ring_2) {
      return false;
    }
    if (this->little_1 != other.little_1) {
      return false;
    }
    if (this->little_2 != other.little_2) {
      return false;
    }
    return true;
  }
  bool operator!=(const HandJoints_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct HandJoints_

// alias to use template instance with default allocator
using HandJoints =
  msgs::msg::HandJoints_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace msgs

#endif  // MSGS__MSG__DETAIL__HAND_JOINTS__STRUCT_HPP_
