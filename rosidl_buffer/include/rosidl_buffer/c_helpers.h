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

#ifndef ROSIDL_BUFFER__C_HELPERS_H_
#define ROSIDL_BUFFER__C_HELPERS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rosidl_buffer/visibility_control.h"

#ifdef __cplusplus
extern "C" {
#endif

/// Return code of the helpers that report failure instead of throwing.
typedef int rosidl_buffer_ret_t;
/// The operation succeeded.
#define ROSIDL_BUFFER_RET_OK 0
/// The buffer or its backend failed, for example to copy its data.
#define ROSIDL_BUFFER_RET_ERROR 1
/// Memory allocation failed.
#define ROSIDL_BUFFER_RET_BAD_ALLOC 2
/// An argument was NULL or an output was too small. Never reported for a backend failure.
#define ROSIDL_BUFFER_RET_INVALID_ARGUMENT 3

/// Throw std::runtime_error if the buffer is not CPU-backed.
/**
 * \param[in] buffer_ptr Opaque pointer to an rosidl::Buffer<uint8_t>
 */
ROSIDL_BUFFER_PUBLIC
void rosidl_buffer_uint8_throw_if_not_cpu(const void * buffer_ptr);

/// Destroy a heap-allocated rosidl::Buffer<uint8_t>.
/**
 * This is the canonical destruction function for Buffer pointers that were
 * created with `new rosidl::Buffer<uint8_t>()` during deserialization.
 * The virtual destructor chain in BufferImplBase ensures backend-specific
 * cleanup (e.g. GPU memory) happens automatically.
 *
 * Safe to call with NULL (no-op).
 *
 * \param[in] buffer_ptr Opaque pointer to a heap-allocated rosidl::Buffer<uint8_t>,
 *   or NULL.
 */
ROSIDL_BUFFER_PUBLIC
void rosidl_buffer_uint8_destroy(void * buffer_ptr);

// The functions below never let a C++ exception escape, so languages that
// cannot unwind through C can call them. Outputs are written only on success,
// unless documented otherwise.

/// Create a CPU-backed rosidl::Buffer<uint8_t> holding a copy of `data`.
/**
 * \param[in] data Bytes to copy; may be NULL only if `size` is 0.
 * \param[in] size Number of bytes in `data`.
 * \param[out] buffer_ptr The new buffer; release it with rosidl_buffer_uint8_destroy().
 * \return ROSIDL_BUFFER_RET_OK, or
 * \return ROSIDL_BUFFER_RET_INVALID_ARGUMENT, or
 * \return ROSIDL_BUFFER_RET_BAD_ALLOC.
 */
ROSIDL_BUFFER_PUBLIC
rosidl_buffer_ret_t rosidl_buffer_uint8_create(
  const uint8_t * data, size_t size, void ** buffer_ptr);

/// Copy a buffer; the copy keeps the backend of the original.
/**
 * \param[in] buffer_ptr Opaque pointer to an rosidl::Buffer<uint8_t>.
 * \param[out] clone_ptr The copy; release it with rosidl_buffer_uint8_destroy().
 * \return ROSIDL_BUFFER_RET_OK, or
 * \return ROSIDL_BUFFER_RET_INVALID_ARGUMENT, or
 * \return ROSIDL_BUFFER_RET_BAD_ALLOC, or
 * \return ROSIDL_BUFFER_RET_ERROR if the backend failed to clone.
 */
ROSIDL_BUFFER_PUBLIC
rosidl_buffer_ret_t rosidl_buffer_uint8_clone(const void * buffer_ptr, void ** clone_ptr);

/// Get the number of elements in a buffer.
/**
 * \param[in] buffer_ptr Opaque pointer to an rosidl::Buffer<uint8_t>.
 * \param[out] size Number of elements.
 * \return ROSIDL_BUFFER_RET_OK, or
 * \return ROSIDL_BUFFER_RET_INVALID_ARGUMENT, or
 * \return ROSIDL_BUFFER_RET_ERROR if the backend failed.
 */
ROSIDL_BUFFER_PUBLIC
rosidl_buffer_ret_t rosidl_buffer_uint8_get_size(const void * buffer_ptr, size_t * size);

/// Get the backend type of a buffer, for example "cpu".
/**
 * When `backend_type` is too small, the call fails with
 * ROSIDL_BUFFER_RET_INVALID_ARGUMENT and `length` still receives the length of
 * the type, so a caller can retry with a larger array. `length` is not written
 * when an argument is NULL or the backend fails.
 *
 * \param[in] buffer_ptr Opaque pointer to an rosidl::Buffer<uint8_t>.
 * \param[out] backend_type Array that receives the null-terminated type.
 * \param[in] capacity Size of `backend_type` in bytes.
 * \param[out] length Length of the type, without the terminating null character.
 * \return ROSIDL_BUFFER_RET_OK, or
 * \return ROSIDL_BUFFER_RET_INVALID_ARGUMENT if an argument is NULL or
 *   `capacity` is not larger than `length`, or
 * \return ROSIDL_BUFFER_RET_BAD_ALLOC, or
 * \return ROSIDL_BUFFER_RET_ERROR if the backend failed.
 */
ROSIDL_BUFFER_PUBLIC
rosidl_buffer_ret_t rosidl_buffer_uint8_get_backend_type(
  const void * buffer_ptr, char * backend_type, size_t capacity, size_t * length);

/// Copy the content of a buffer to CPU memory, whatever its backend.
/**
 * \param[in] buffer_ptr Opaque pointer to an rosidl::Buffer<uint8_t>.
 * \param[out] data Array that receives the elements; may be NULL only if the buffer is empty.
 * \param[in] capacity Size of `data` in bytes.
 * \return ROSIDL_BUFFER_RET_OK, or
 * \return ROSIDL_BUFFER_RET_INVALID_ARGUMENT if an argument is NULL or
 *   `capacity` is smaller than the buffer; nothing is copied then, or
 * \return ROSIDL_BUFFER_RET_BAD_ALLOC, or
 * \return ROSIDL_BUFFER_RET_ERROR if the backend failed to copy its data.
 */
ROSIDL_BUFFER_PUBLIC
rosidl_buffer_ret_t rosidl_buffer_uint8_copy_to_cpu(
  const void * buffer_ptr, uint8_t * data, size_t capacity);

/// Compare the content of two buffers, whatever their backends.
/**
 * \param[in] lhs_ptr Opaque pointer to an rosidl::Buffer<uint8_t>.
 * \param[in] rhs_ptr Opaque pointer to an rosidl::Buffer<uint8_t>.
 * \param[out] are_equal Whether both buffers hold the same elements.
 * \return ROSIDL_BUFFER_RET_OK, or
 * \return ROSIDL_BUFFER_RET_INVALID_ARGUMENT, or
 * \return ROSIDL_BUFFER_RET_BAD_ALLOC, or
 * \return ROSIDL_BUFFER_RET_ERROR if a backend failed to copy its data.
 */
ROSIDL_BUFFER_PUBLIC
rosidl_buffer_ret_t rosidl_buffer_uint8_are_equal(
  const void * lhs_ptr, const void * rhs_ptr, bool * are_equal);

#ifdef __cplusplus
}
#endif

#endif  // ROSIDL_BUFFER__C_HELPERS_H_
