// Copyright 2026 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "rosidl_buffer/c_helpers.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <new>
#include <string>
#include <vector>

#include "rosidl_buffer/buffer.hpp"

namespace
{
using Uint8Buffer = rosidl::Buffer<uint8_t>;

const Uint8Buffer & as_buffer(const void * buffer_ptr)
{
  return *static_cast<const Uint8Buffer *>(buffer_ptr);
}

/// Run `function` and turn any exception into a return code.
/**
 * The helpers check their own arguments before they call this, so an exception
 * here comes from the buffer or its backend and is never an argument error.
 */
template<typename Function>
rosidl_buffer_ret_t guarded(Function && function) noexcept
{
  try {
    return function();
  } catch (const std::bad_alloc &) {
    return ROSIDL_BUFFER_RET_BAD_ALLOC;
  } catch (...) {
    return ROSIDL_BUFFER_RET_ERROR;
  }
}
}  // namespace

extern "C" {

void rosidl_buffer_uint8_throw_if_not_cpu(const void * buffer_ptr)
{
  const auto * buf = static_cast<const rosidl::Buffer<uint8_t> *>(buffer_ptr);
  buf->throw_if_not_cpu_backend();
}

void rosidl_buffer_uint8_destroy(void * buffer_ptr)
{
  if (buffer_ptr) {
    delete static_cast<rosidl::Buffer<uint8_t> *>(buffer_ptr);
  }
}

rosidl_buffer_ret_t rosidl_buffer_uint8_create(
  const uint8_t * data, size_t size, void ** buffer_ptr)
{
  if (!buffer_ptr || (!data && size != 0)) {
    return ROSIDL_BUFFER_RET_INVALID_ARGUMENT;
  }
  return guarded(
    [&]() {
      *buffer_ptr = new Uint8Buffer(std::vector<uint8_t>(data, data + size));
      return ROSIDL_BUFFER_RET_OK;
    });
}

rosidl_buffer_ret_t rosidl_buffer_uint8_clone(const void * buffer_ptr, void ** clone_ptr)
{
  if (!buffer_ptr || !clone_ptr) {
    return ROSIDL_BUFFER_RET_INVALID_ARGUMENT;
  }
  return guarded(
    [&]() {
      *clone_ptr = new Uint8Buffer(as_buffer(buffer_ptr));
      return ROSIDL_BUFFER_RET_OK;
    });
}

rosidl_buffer_ret_t rosidl_buffer_uint8_get_size(const void * buffer_ptr, size_t * size)
{
  if (!buffer_ptr || !size) {
    return ROSIDL_BUFFER_RET_INVALID_ARGUMENT;
  }
  return guarded(
    [&]() {
      *size = as_buffer(buffer_ptr).size();
      return ROSIDL_BUFFER_RET_OK;
    });
}

rosidl_buffer_ret_t rosidl_buffer_uint8_get_backend_type(
  const void * buffer_ptr, char * backend_type, size_t capacity, size_t * length)
{
  if (!buffer_ptr || !backend_type || !length) {
    return ROSIDL_BUFFER_RET_INVALID_ARGUMENT;
  }
  return guarded(
    [&]() {
      const std::string type = as_buffer(buffer_ptr).get_backend_type();
      *length = type.size();
      if (capacity <= type.size()) {
        return ROSIDL_BUFFER_RET_INVALID_ARGUMENT;
      }
      std::copy_n(type.c_str(), type.size() + 1, backend_type);
      return ROSIDL_BUFFER_RET_OK;
    });
}

rosidl_buffer_ret_t rosidl_buffer_uint8_copy_to_cpu(
  const void * buffer_ptr, uint8_t * data, size_t capacity)
{
  if (!buffer_ptr) {
    return ROSIDL_BUFFER_RET_INVALID_ARGUMENT;
  }
  return guarded(
    [&]() {
      const Uint8Buffer & buffer = as_buffer(buffer_ptr);
      const size_t size = buffer.size();
      if (size > capacity || (!data && size != 0)) {
        return ROSIDL_BUFFER_RET_INVALID_ARGUMENT;
      }
      if (size == 0) {
        return ROSIDL_BUFFER_RET_OK;
      }
      if (buffer.get_backend_type() == "cpu") {
        std::copy_n(buffer.data(), size, data);
        return ROSIDL_BUFFER_RET_OK;
      }
      const std::vector<uint8_t> values = buffer.to_vector();
      if (values.size() != size) {
        return ROSIDL_BUFFER_RET_ERROR;
      }
      std::copy(values.begin(), values.end(), data);
      return ROSIDL_BUFFER_RET_OK;
    });
}

rosidl_buffer_ret_t rosidl_buffer_uint8_are_equal(
  const void * lhs_ptr, const void * rhs_ptr, bool * are_equal)
{
  if (!lhs_ptr || !rhs_ptr || !are_equal) {
    return ROSIDL_BUFFER_RET_INVALID_ARGUMENT;
  }
  return guarded(
    [&]() {
      *are_equal = as_buffer(lhs_ptr) == as_buffer(rhs_ptr);
      return ROSIDL_BUFFER_RET_OK;
    });
}

}  // extern "C"
