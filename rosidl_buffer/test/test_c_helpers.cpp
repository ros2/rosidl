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

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rosidl_buffer/buffer.hpp"
#include "rosidl_buffer/c_helpers.h"

#include "non_cpu_buffer_impl.hpp"

using rosidl::Buffer;

namespace
{
/// Backend whose copy operations fail, as a device backend can.
class FailingBufferImpl : public rosidl::BufferImplBase<uint8_t>
{
public:
  std::string get_backend_type() const override {return "failing_test";}
  size_t size() const override {return 2;}

  std::unique_ptr<rosidl::BufferImplBase<uint8_t>> to_cpu() const override
  {
    throw std::runtime_error("device copy failed");
  }

  std::unique_ptr<rosidl::BufferImplBase<uint8_t>> clone() const override
  {
    throw std::runtime_error("device clone failed");
  }
};

/// Backend that names itself "cpu" without being CPU storage.
class CpuNamedBufferImpl : public NonCpuBufferImpl<uint8_t>
{
public:
  using NonCpuBufferImpl<uint8_t>::NonCpuBufferImpl;

  std::string get_backend_type() const override {return "cpu";}
};

std::string backend_type_of(const void * buffer)
{
  std::array<char, 32> type{};
  size_t length = 0;
  EXPECT_EQ(
    rosidl_buffer_uint8_get_backend_type(buffer, type.data(), type.size(), &length),
    ROSIDL_BUFFER_RET_OK);
  return std::string(type.data(), length);
}
}  // namespace

// -- rosidl_buffer_uint8_throw_if_not_cpu --

TEST(TestCHelpers, throw_if_not_cpu_does_not_throw_for_cpu) {
  Buffer<uint8_t> buf(5, 1);
  EXPECT_NO_THROW(rosidl_buffer_uint8_throw_if_not_cpu(&buf));
}

TEST(TestCHelpers, throw_if_not_cpu_does_not_throw_for_empty_cpu) {
  Buffer<uint8_t> buf;
  EXPECT_NO_THROW(rosidl_buffer_uint8_throw_if_not_cpu(&buf));
}

TEST(TestCHelpers, throw_if_not_cpu_throws_for_non_cpu_backend) {
  auto impl = std::make_unique<NonCpuBufferImpl<uint8_t>>(4);
  Buffer<uint8_t> buf(std::move(impl));
  EXPECT_THROW(rosidl_buffer_uint8_throw_if_not_cpu(&buf), std::runtime_error);
}

// -- rosidl_buffer_uint8_destroy --

TEST(TestCHelpers, destroy_null_is_noop) {
  EXPECT_NO_THROW(rosidl_buffer_uint8_destroy(nullptr));
}

TEST(TestCHelpers, destroy_cpu_buffer) {
  auto * buf = new Buffer<uint8_t>({1, 2, 3, 4, 5});
  EXPECT_EQ(buf->size(), 5u);
  rosidl_buffer_uint8_destroy(buf);
}

TEST(TestCHelpers, destroy_non_cpu_buffer) {
  auto * buf = new Buffer<uint8_t>(std::make_unique<NonCpuBufferImpl<uint8_t>>(10));
  EXPECT_EQ(buf->get_backend_type(), "non_cpu_test");
  rosidl_buffer_uint8_destroy(buf);
}

// -- helpers that return a code instead of throwing --

TEST(TestCHelpers, create_copies_data_into_a_cpu_buffer) {
  const std::vector<uint8_t> data{1, 2, 3};
  void * buffer = nullptr;
  ASSERT_EQ(rosidl_buffer_uint8_create(data.data(), data.size(), &buffer), ROSIDL_BUFFER_RET_OK);
  ASSERT_NE(buffer, nullptr);

  size_t size = 0;
  EXPECT_EQ(rosidl_buffer_uint8_get_size(buffer, &size), ROSIDL_BUFFER_RET_OK);
  EXPECT_EQ(size, data.size());
  EXPECT_EQ(backend_type_of(buffer), "cpu");

  std::vector<uint8_t> copy(size);
  EXPECT_EQ(
    rosidl_buffer_uint8_copy_to_cpu(buffer, copy.data(), copy.size()), ROSIDL_BUFFER_RET_OK);
  EXPECT_EQ(copy, data);
  rosidl_buffer_uint8_destroy(buffer);

  void * empty = nullptr;
  ASSERT_EQ(rosidl_buffer_uint8_create(nullptr, 0, &empty), ROSIDL_BUFFER_RET_OK);
  EXPECT_EQ(rosidl_buffer_uint8_copy_to_cpu(empty, nullptr, 0), ROSIDL_BUFFER_RET_OK);
  rosidl_buffer_uint8_destroy(empty);
}

TEST(TestCHelpers, clone_keeps_backend_and_content) {
  Buffer<uint8_t> non_cpu(std::make_unique<NonCpuBufferImpl<uint8_t>>(4));
  void * clone = nullptr;
  ASSERT_EQ(rosidl_buffer_uint8_clone(&non_cpu, &clone), ROSIDL_BUFFER_RET_OK);
  EXPECT_EQ(backend_type_of(clone), "non_cpu_test");
  rosidl_buffer_uint8_destroy(clone);

  auto * cpu = new Buffer<uint8_t>({5, 6, 7});
  ASSERT_EQ(rosidl_buffer_uint8_clone(cpu, &clone), ROSIDL_BUFFER_RET_OK);
  rosidl_buffer_uint8_destroy(cpu);
  EXPECT_EQ(*static_cast<Buffer<uint8_t> *>(clone), Buffer<uint8_t>({5, 6, 7}));
  rosidl_buffer_uint8_destroy(clone);
}

TEST(TestCHelpers, are_equal_compares_content_across_backends) {
  Buffer<uint8_t> non_cpu(std::make_unique<NonCpuBufferImpl<uint8_t>>(3));
  Buffer<uint8_t> same{0, 0, 0};
  Buffer<uint8_t> different{0, 1, 0};
  bool are_equal = false;
  EXPECT_EQ(rosidl_buffer_uint8_are_equal(&non_cpu, &same, &are_equal), ROSIDL_BUFFER_RET_OK);
  EXPECT_TRUE(are_equal);
  EXPECT_EQ(
    rosidl_buffer_uint8_are_equal(&non_cpu, &different, &are_equal), ROSIDL_BUFFER_RET_OK);
  EXPECT_FALSE(are_equal);

  std::array<uint8_t, 3> copy{1, 1, 1};
  EXPECT_EQ(
    rosidl_buffer_uint8_copy_to_cpu(&non_cpu, copy.data(), copy.size()), ROSIDL_BUFFER_RET_OK);
  EXPECT_EQ(copy, (std::array<uint8_t, 3>{0, 0, 0}));
}

TEST(TestCHelpers, outputs_that_are_too_small_are_rejected) {
  Buffer<uint8_t> buffer{1, 2, 3};
  std::array<char, 3> type{};
  size_t length = 0;
  EXPECT_EQ(
    rosidl_buffer_uint8_get_backend_type(&buffer, type.data(), type.size(), &length),
    ROSIDL_BUFFER_RET_INVALID_ARGUMENT);
  EXPECT_EQ(length, 3u);

  std::array<uint8_t, 2> data{};
  EXPECT_EQ(
    rosidl_buffer_uint8_copy_to_cpu(&buffer, data.data(), data.size()),
    ROSIDL_BUFFER_RET_INVALID_ARGUMENT);

  // The capacity is checked before the backend is asked to copy.
  Buffer<uint8_t> failing(std::make_unique<FailingBufferImpl>());
  EXPECT_EQ(
    rosidl_buffer_uint8_copy_to_cpu(&failing, data.data(), 1),
    ROSIDL_BUFFER_RET_INVALID_ARGUMENT);
}

// The backend name is a convention. Only the Buffer knows whether it has CPU
// storage to read directly; everything else is copied through to_cpu().
TEST(TestCHelpers, copy_to_cpu_does_not_trust_the_backend_name) {
  Buffer<uint8_t> buffer(std::make_unique<CpuNamedBufferImpl>(3));
  ASSERT_EQ(backend_type_of(&buffer), "cpu");
  ASSERT_FALSE(buffer.is_cpu());

  std::array<uint8_t, 3> copy{1, 1, 1};
  EXPECT_EQ(
    rosidl_buffer_uint8_copy_to_cpu(&buffer, copy.data(), copy.size()), ROSIDL_BUFFER_RET_OK);
  EXPECT_EQ(copy, (std::array<uint8_t, 3>{0, 0, 0}));
}

TEST(TestCHelpers, backend_failures_become_return_codes) {
  Buffer<uint8_t> failing(std::make_unique<FailingBufferImpl>());
  Buffer<uint8_t> cpu{1, 2};
  std::array<uint8_t, 2> data{};
  void * clone = nullptr;
  bool are_equal = false;
  EXPECT_EQ(
    rosidl_buffer_uint8_copy_to_cpu(&failing, data.data(), data.size()),
    ROSIDL_BUFFER_RET_ERROR);
  EXPECT_EQ(rosidl_buffer_uint8_clone(&failing, &clone), ROSIDL_BUFFER_RET_ERROR);
  EXPECT_EQ(clone, nullptr);
  EXPECT_EQ(rosidl_buffer_uint8_are_equal(&failing, &cpu, &are_equal), ROSIDL_BUFFER_RET_ERROR);
}

TEST(TestCHelpers, null_arguments_are_rejected) {
  Buffer<uint8_t> buffer{1};
  void * out = nullptr;
  size_t size = 0;
  bool are_equal = false;
  std::array<char, 8> type{};
  EXPECT_EQ(rosidl_buffer_uint8_create(nullptr, 1, &out), ROSIDL_BUFFER_RET_INVALID_ARGUMENT);
  EXPECT_EQ(rosidl_buffer_uint8_create(nullptr, 0, nullptr), ROSIDL_BUFFER_RET_INVALID_ARGUMENT);
  EXPECT_EQ(rosidl_buffer_uint8_clone(nullptr, &out), ROSIDL_BUFFER_RET_INVALID_ARGUMENT);
  EXPECT_EQ(rosidl_buffer_uint8_get_size(nullptr, &size), ROSIDL_BUFFER_RET_INVALID_ARGUMENT);
  EXPECT_EQ(
    rosidl_buffer_uint8_get_backend_type(&buffer, type.data(), type.size(), nullptr),
    ROSIDL_BUFFER_RET_INVALID_ARGUMENT);
  EXPECT_EQ(
    rosidl_buffer_uint8_copy_to_cpu(&buffer, nullptr, 1), ROSIDL_BUFFER_RET_INVALID_ARGUMENT);
  EXPECT_EQ(
    rosidl_buffer_uint8_are_equal(&buffer, nullptr, &are_equal),
    ROSIDL_BUFFER_RET_INVALID_ARGUMENT);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
