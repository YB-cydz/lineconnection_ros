// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from msgs:msg/ArmJoints.idl
// generated code does not contain a copyright notice
#include "msgs/msg/detail/arm_joints__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


bool
msgs__msg__ArmJoints__init(msgs__msg__ArmJoints * msg)
{
  if (!msg) {
    return false;
  }
  // shoulder_pitch
  // shoulder_roll
  // shoulder_yaw
  // elbow_pitch
  // elbow_yaw
  // wrist_pitch
  // wrist_roll
  return true;
}

void
msgs__msg__ArmJoints__fini(msgs__msg__ArmJoints * msg)
{
  if (!msg) {
    return;
  }
  // shoulder_pitch
  // shoulder_roll
  // shoulder_yaw
  // elbow_pitch
  // elbow_yaw
  // wrist_pitch
  // wrist_roll
}

bool
msgs__msg__ArmJoints__are_equal(const msgs__msg__ArmJoints * lhs, const msgs__msg__ArmJoints * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // shoulder_pitch
  if (lhs->shoulder_pitch != rhs->shoulder_pitch) {
    return false;
  }
  // shoulder_roll
  if (lhs->shoulder_roll != rhs->shoulder_roll) {
    return false;
  }
  // shoulder_yaw
  if (lhs->shoulder_yaw != rhs->shoulder_yaw) {
    return false;
  }
  // elbow_pitch
  if (lhs->elbow_pitch != rhs->elbow_pitch) {
    return false;
  }
  // elbow_yaw
  if (lhs->elbow_yaw != rhs->elbow_yaw) {
    return false;
  }
  // wrist_pitch
  if (lhs->wrist_pitch != rhs->wrist_pitch) {
    return false;
  }
  // wrist_roll
  if (lhs->wrist_roll != rhs->wrist_roll) {
    return false;
  }
  return true;
}

bool
msgs__msg__ArmJoints__copy(
  const msgs__msg__ArmJoints * input,
  msgs__msg__ArmJoints * output)
{
  if (!input || !output) {
    return false;
  }
  // shoulder_pitch
  output->shoulder_pitch = input->shoulder_pitch;
  // shoulder_roll
  output->shoulder_roll = input->shoulder_roll;
  // shoulder_yaw
  output->shoulder_yaw = input->shoulder_yaw;
  // elbow_pitch
  output->elbow_pitch = input->elbow_pitch;
  // elbow_yaw
  output->elbow_yaw = input->elbow_yaw;
  // wrist_pitch
  output->wrist_pitch = input->wrist_pitch;
  // wrist_roll
  output->wrist_roll = input->wrist_roll;
  return true;
}

msgs__msg__ArmJoints *
msgs__msg__ArmJoints__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__ArmJoints * msg = (msgs__msg__ArmJoints *)allocator.allocate(sizeof(msgs__msg__ArmJoints), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(msgs__msg__ArmJoints));
  bool success = msgs__msg__ArmJoints__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
msgs__msg__ArmJoints__destroy(msgs__msg__ArmJoints * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    msgs__msg__ArmJoints__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
msgs__msg__ArmJoints__Sequence__init(msgs__msg__ArmJoints__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__ArmJoints * data = NULL;

  if (size) {
    data = (msgs__msg__ArmJoints *)allocator.zero_allocate(size, sizeof(msgs__msg__ArmJoints), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = msgs__msg__ArmJoints__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        msgs__msg__ArmJoints__fini(&data[i - 1]);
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
msgs__msg__ArmJoints__Sequence__fini(msgs__msg__ArmJoints__Sequence * array)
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
      msgs__msg__ArmJoints__fini(&array->data[i]);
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

msgs__msg__ArmJoints__Sequence *
msgs__msg__ArmJoints__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__ArmJoints__Sequence * array = (msgs__msg__ArmJoints__Sequence *)allocator.allocate(sizeof(msgs__msg__ArmJoints__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = msgs__msg__ArmJoints__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
msgs__msg__ArmJoints__Sequence__destroy(msgs__msg__ArmJoints__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    msgs__msg__ArmJoints__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
msgs__msg__ArmJoints__Sequence__are_equal(const msgs__msg__ArmJoints__Sequence * lhs, const msgs__msg__ArmJoints__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!msgs__msg__ArmJoints__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
msgs__msg__ArmJoints__Sequence__copy(
  const msgs__msg__ArmJoints__Sequence * input,
  msgs__msg__ArmJoints__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(msgs__msg__ArmJoints);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    msgs__msg__ArmJoints * data =
      (msgs__msg__ArmJoints *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!msgs__msg__ArmJoints__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          msgs__msg__ArmJoints__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!msgs__msg__ArmJoints__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
