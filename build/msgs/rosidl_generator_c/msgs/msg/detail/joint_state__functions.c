// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from msgs:msg/JointState.idl
// generated code does not contain a copyright notice
#include "msgs/msg/detail/joint_state__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `body`
#include "msgs/msg/detail/body_joints__functions.h"
// Member `left_arm`
// Member `right_arm`
#include "msgs/msg/detail/arm_joints__functions.h"
// Member `left_hand`
// Member `right_hand`
#include "msgs/msg/detail/hand_joints__functions.h"

bool
msgs__msg__JointState__init(msgs__msg__JointState * msg)
{
  if (!msg) {
    return false;
  }
  // body
  if (!msgs__msg__BodyJoints__init(&msg->body)) {
    msgs__msg__JointState__fini(msg);
    return false;
  }
  // left_arm
  if (!msgs__msg__ArmJoints__init(&msg->left_arm)) {
    msgs__msg__JointState__fini(msg);
    return false;
  }
  // right_arm
  if (!msgs__msg__ArmJoints__init(&msg->right_arm)) {
    msgs__msg__JointState__fini(msg);
    return false;
  }
  // left_hand
  if (!msgs__msg__HandJoints__init(&msg->left_hand)) {
    msgs__msg__JointState__fini(msg);
    return false;
  }
  // right_hand
  if (!msgs__msg__HandJoints__init(&msg->right_hand)) {
    msgs__msg__JointState__fini(msg);
    return false;
  }
  return true;
}

void
msgs__msg__JointState__fini(msgs__msg__JointState * msg)
{
  if (!msg) {
    return;
  }
  // body
  msgs__msg__BodyJoints__fini(&msg->body);
  // left_arm
  msgs__msg__ArmJoints__fini(&msg->left_arm);
  // right_arm
  msgs__msg__ArmJoints__fini(&msg->right_arm);
  // left_hand
  msgs__msg__HandJoints__fini(&msg->left_hand);
  // right_hand
  msgs__msg__HandJoints__fini(&msg->right_hand);
}

bool
msgs__msg__JointState__are_equal(const msgs__msg__JointState * lhs, const msgs__msg__JointState * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // body
  if (!msgs__msg__BodyJoints__are_equal(
      &(lhs->body), &(rhs->body)))
  {
    return false;
  }
  // left_arm
  if (!msgs__msg__ArmJoints__are_equal(
      &(lhs->left_arm), &(rhs->left_arm)))
  {
    return false;
  }
  // right_arm
  if (!msgs__msg__ArmJoints__are_equal(
      &(lhs->right_arm), &(rhs->right_arm)))
  {
    return false;
  }
  // left_hand
  if (!msgs__msg__HandJoints__are_equal(
      &(lhs->left_hand), &(rhs->left_hand)))
  {
    return false;
  }
  // right_hand
  if (!msgs__msg__HandJoints__are_equal(
      &(lhs->right_hand), &(rhs->right_hand)))
  {
    return false;
  }
  return true;
}

bool
msgs__msg__JointState__copy(
  const msgs__msg__JointState * input,
  msgs__msg__JointState * output)
{
  if (!input || !output) {
    return false;
  }
  // body
  if (!msgs__msg__BodyJoints__copy(
      &(input->body), &(output->body)))
  {
    return false;
  }
  // left_arm
  if (!msgs__msg__ArmJoints__copy(
      &(input->left_arm), &(output->left_arm)))
  {
    return false;
  }
  // right_arm
  if (!msgs__msg__ArmJoints__copy(
      &(input->right_arm), &(output->right_arm)))
  {
    return false;
  }
  // left_hand
  if (!msgs__msg__HandJoints__copy(
      &(input->left_hand), &(output->left_hand)))
  {
    return false;
  }
  // right_hand
  if (!msgs__msg__HandJoints__copy(
      &(input->right_hand), &(output->right_hand)))
  {
    return false;
  }
  return true;
}

msgs__msg__JointState *
msgs__msg__JointState__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__JointState * msg = (msgs__msg__JointState *)allocator.allocate(sizeof(msgs__msg__JointState), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(msgs__msg__JointState));
  bool success = msgs__msg__JointState__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
msgs__msg__JointState__destroy(msgs__msg__JointState * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    msgs__msg__JointState__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
msgs__msg__JointState__Sequence__init(msgs__msg__JointState__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__JointState * data = NULL;

  if (size) {
    data = (msgs__msg__JointState *)allocator.zero_allocate(size, sizeof(msgs__msg__JointState), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = msgs__msg__JointState__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        msgs__msg__JointState__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
msgs__msg__JointState__Sequence__fini(msgs__msg__JointState__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      msgs__msg__JointState__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

msgs__msg__JointState__Sequence *
msgs__msg__JointState__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__JointState__Sequence * array = (msgs__msg__JointState__Sequence *)allocator.allocate(sizeof(msgs__msg__JointState__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = msgs__msg__JointState__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
msgs__msg__JointState__Sequence__destroy(msgs__msg__JointState__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    msgs__msg__JointState__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
msgs__msg__JointState__Sequence__are_equal(const msgs__msg__JointState__Sequence * lhs, const msgs__msg__JointState__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!msgs__msg__JointState__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
msgs__msg__JointState__Sequence__copy(
  const msgs__msg__JointState__Sequence * input,
  msgs__msg__JointState__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(msgs__msg__JointState);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    msgs__msg__JointState * data =
      (msgs__msg__JointState *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!msgs__msg__JointState__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          msgs__msg__JointState__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!msgs__msg__JointState__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
