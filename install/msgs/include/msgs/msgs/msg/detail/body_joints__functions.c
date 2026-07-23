// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from msgs:msg/BodyJoints.idl
// generated code does not contain a copyright notice
#include "msgs/msg/detail/body_joints__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


bool
msgs__msg__BodyJoints__init(msgs__msg__BodyJoints * msg)
{
  if (!msg) {
    return false;
  }
  // first_leg_pitch
  // second_leg_pitch
  // waist_pitch
  // waist_yaw
  // head_yaw
  // head_pitch
  // head_roll
  return true;
}

void
msgs__msg__BodyJoints__fini(msgs__msg__BodyJoints * msg)
{
  if (!msg) {
    return;
  }
  // first_leg_pitch
  // second_leg_pitch
  // waist_pitch
  // waist_yaw
  // head_yaw
  // head_pitch
  // head_roll
}

bool
msgs__msg__BodyJoints__are_equal(const msgs__msg__BodyJoints * lhs, const msgs__msg__BodyJoints * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // first_leg_pitch
  if (lhs->first_leg_pitch != rhs->first_leg_pitch) {
    return false;
  }
  // second_leg_pitch
  if (lhs->second_leg_pitch != rhs->second_leg_pitch) {
    return false;
  }
  // waist_pitch
  if (lhs->waist_pitch != rhs->waist_pitch) {
    return false;
  }
  // waist_yaw
  if (lhs->waist_yaw != rhs->waist_yaw) {
    return false;
  }
  // head_yaw
  if (lhs->head_yaw != rhs->head_yaw) {
    return false;
  }
  // head_pitch
  if (lhs->head_pitch != rhs->head_pitch) {
    return false;
  }
  // head_roll
  if (lhs->head_roll != rhs->head_roll) {
    return false;
  }
  return true;
}

bool
msgs__msg__BodyJoints__copy(
  const msgs__msg__BodyJoints * input,
  msgs__msg__BodyJoints * output)
{
  if (!input || !output) {
    return false;
  }
  // first_leg_pitch
  output->first_leg_pitch = input->first_leg_pitch;
  // second_leg_pitch
  output->second_leg_pitch = input->second_leg_pitch;
  // waist_pitch
  output->waist_pitch = input->waist_pitch;
  // waist_yaw
  output->waist_yaw = input->waist_yaw;
  // head_yaw
  output->head_yaw = input->head_yaw;
  // head_pitch
  output->head_pitch = input->head_pitch;
  // head_roll
  output->head_roll = input->head_roll;
  return true;
}

msgs__msg__BodyJoints *
msgs__msg__BodyJoints__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__BodyJoints * msg = (msgs__msg__BodyJoints *)allocator.allocate(sizeof(msgs__msg__BodyJoints), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(msgs__msg__BodyJoints));
  bool success = msgs__msg__BodyJoints__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
msgs__msg__BodyJoints__destroy(msgs__msg__BodyJoints * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    msgs__msg__BodyJoints__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
msgs__msg__BodyJoints__Sequence__init(msgs__msg__BodyJoints__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__BodyJoints * data = NULL;

  if (size) {
    data = (msgs__msg__BodyJoints *)allocator.zero_allocate(size, sizeof(msgs__msg__BodyJoints), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = msgs__msg__BodyJoints__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        msgs__msg__BodyJoints__fini(&data[i - 1]);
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
msgs__msg__BodyJoints__Sequence__fini(msgs__msg__BodyJoints__Sequence * array)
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
      msgs__msg__BodyJoints__fini(&array->data[i]);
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

msgs__msg__BodyJoints__Sequence *
msgs__msg__BodyJoints__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__BodyJoints__Sequence * array = (msgs__msg__BodyJoints__Sequence *)allocator.allocate(sizeof(msgs__msg__BodyJoints__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = msgs__msg__BodyJoints__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
msgs__msg__BodyJoints__Sequence__destroy(msgs__msg__BodyJoints__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    msgs__msg__BodyJoints__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
msgs__msg__BodyJoints__Sequence__are_equal(const msgs__msg__BodyJoints__Sequence * lhs, const msgs__msg__BodyJoints__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!msgs__msg__BodyJoints__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
msgs__msg__BodyJoints__Sequence__copy(
  const msgs__msg__BodyJoints__Sequence * input,
  msgs__msg__BodyJoints__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(msgs__msg__BodyJoints);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    msgs__msg__BodyJoints * data =
      (msgs__msg__BodyJoints *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!msgs__msg__BodyJoints__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          msgs__msg__BodyJoints__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!msgs__msg__BodyJoints__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
