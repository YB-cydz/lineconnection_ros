// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from msgs:msg/HandJoints.idl
// generated code does not contain a copyright notice
#include "msgs/msg/detail/hand_joints__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


bool
msgs__msg__HandJoints__init(msgs__msg__HandJoints * msg)
{
  if (!msg) {
    return false;
  }
  // thumb_1
  // thumb_2
  // thumb_3
  // thumb_4
  // index_1
  // index_2
  // middle_1
  // middle_2
  // ring_1
  // ring_2
  // little_1
  // little_2
  return true;
}

void
msgs__msg__HandJoints__fini(msgs__msg__HandJoints * msg)
{
  if (!msg) {
    return;
  }
  // thumb_1
  // thumb_2
  // thumb_3
  // thumb_4
  // index_1
  // index_2
  // middle_1
  // middle_2
  // ring_1
  // ring_2
  // little_1
  // little_2
}

bool
msgs__msg__HandJoints__are_equal(const msgs__msg__HandJoints * lhs, const msgs__msg__HandJoints * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // thumb_1
  if (lhs->thumb_1 != rhs->thumb_1) {
    return false;
  }
  // thumb_2
  if (lhs->thumb_2 != rhs->thumb_2) {
    return false;
  }
  // thumb_3
  if (lhs->thumb_3 != rhs->thumb_3) {
    return false;
  }
  // thumb_4
  if (lhs->thumb_4 != rhs->thumb_4) {
    return false;
  }
  // index_1
  if (lhs->index_1 != rhs->index_1) {
    return false;
  }
  // index_2
  if (lhs->index_2 != rhs->index_2) {
    return false;
  }
  // middle_1
  if (lhs->middle_1 != rhs->middle_1) {
    return false;
  }
  // middle_2
  if (lhs->middle_2 != rhs->middle_2) {
    return false;
  }
  // ring_1
  if (lhs->ring_1 != rhs->ring_1) {
    return false;
  }
  // ring_2
  if (lhs->ring_2 != rhs->ring_2) {
    return false;
  }
  // little_1
  if (lhs->little_1 != rhs->little_1) {
    return false;
  }
  // little_2
  if (lhs->little_2 != rhs->little_2) {
    return false;
  }
  return true;
}

bool
msgs__msg__HandJoints__copy(
  const msgs__msg__HandJoints * input,
  msgs__msg__HandJoints * output)
{
  if (!input || !output) {
    return false;
  }
  // thumb_1
  output->thumb_1 = input->thumb_1;
  // thumb_2
  output->thumb_2 = input->thumb_2;
  // thumb_3
  output->thumb_3 = input->thumb_3;
  // thumb_4
  output->thumb_4 = input->thumb_4;
  // index_1
  output->index_1 = input->index_1;
  // index_2
  output->index_2 = input->index_2;
  // middle_1
  output->middle_1 = input->middle_1;
  // middle_2
  output->middle_2 = input->middle_2;
  // ring_1
  output->ring_1 = input->ring_1;
  // ring_2
  output->ring_2 = input->ring_2;
  // little_1
  output->little_1 = input->little_1;
  // little_2
  output->little_2 = input->little_2;
  return true;
}

msgs__msg__HandJoints *
msgs__msg__HandJoints__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__HandJoints * msg = (msgs__msg__HandJoints *)allocator.allocate(sizeof(msgs__msg__HandJoints), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(msgs__msg__HandJoints));
  bool success = msgs__msg__HandJoints__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
msgs__msg__HandJoints__destroy(msgs__msg__HandJoints * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    msgs__msg__HandJoints__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
msgs__msg__HandJoints__Sequence__init(msgs__msg__HandJoints__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__HandJoints * data = NULL;

  if (size) {
    data = (msgs__msg__HandJoints *)allocator.zero_allocate(size, sizeof(msgs__msg__HandJoints), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = msgs__msg__HandJoints__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        msgs__msg__HandJoints__fini(&data[i - 1]);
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
msgs__msg__HandJoints__Sequence__fini(msgs__msg__HandJoints__Sequence * array)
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
      msgs__msg__HandJoints__fini(&array->data[i]);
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

msgs__msg__HandJoints__Sequence *
msgs__msg__HandJoints__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  msgs__msg__HandJoints__Sequence * array = (msgs__msg__HandJoints__Sequence *)allocator.allocate(sizeof(msgs__msg__HandJoints__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = msgs__msg__HandJoints__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
msgs__msg__HandJoints__Sequence__destroy(msgs__msg__HandJoints__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    msgs__msg__HandJoints__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
msgs__msg__HandJoints__Sequence__are_equal(const msgs__msg__HandJoints__Sequence * lhs, const msgs__msg__HandJoints__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!msgs__msg__HandJoints__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
msgs__msg__HandJoints__Sequence__copy(
  const msgs__msg__HandJoints__Sequence * input,
  msgs__msg__HandJoints__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(msgs__msg__HandJoints);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    msgs__msg__HandJoints * data =
      (msgs__msg__HandJoints *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!msgs__msg__HandJoints__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          msgs__msg__HandJoints__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!msgs__msg__HandJoints__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
