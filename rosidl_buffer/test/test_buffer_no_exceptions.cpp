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

// Regression test for rosidl#1035: buffer.hpp must compile and work with
// -fno-exceptions (micro-ROS firmware builds disable exceptions as well as
// RTTI). Unlike test_buffer_no_rtti, which only includes the header, this
// translation unit is built with -fno-exceptions (see CMakeLists.txt) and
// instantiates the members that used to contain throw statements: the
// null-impl constructor, throw_if_not_cpu_backend(), and to_vector(). With
// exceptions disabled those error paths abort instead of throwing, which
// the death tests below pin down.

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "non_cpu_buffer_impl.hpp"
#include "rosidl_buffer/buffer.hpp"

namespace
{

/// Non-CPU impl whose to_cpu() also returns a non-CPU impl, so that
/// Buffer::to_vector() reaches its error path.
class BadToCpuBufferImpl : public rosidl::BufferImplBase<std::uint8_t>
{
public:
  std::string get_backend_type() const override {return "bad_to_cpu_test";}
  size_t size() const override {return 0;}

  std::unique_ptr<rosidl::BufferImplBase<std::uint8_t>> to_cpu() const override
  {
    return std::make_unique<BadToCpuBufferImpl>();
  }

  std::unique_ptr<rosidl::BufferImplBase<std::uint8_t>> clone() const override
  {
    return std::make_unique<BadToCpuBufferImpl>();
  }
};

}  // namespace

TEST(TestBufferNoExceptions, cpu_buffer_works_without_exceptions)
{
  rosidl::Buffer<std::uint8_t> buffer;
  buffer.push_back(42);
  buffer.throw_if_not_cpu_backend();
  ASSERT_EQ(buffer.size(), 1u);
  EXPECT_EQ(buffer[0], 42);
  EXPECT_EQ(buffer.to_vector(), (std::vector<std::uint8_t>{42}));
}

TEST(TestBufferNoExceptions, non_cpu_to_vector_works_without_exceptions)
{
  rosidl::Buffer<std::uint8_t> buffer(
    std::make_unique<NonCpuBufferImpl<std::uint8_t>>(3));
  EXPECT_EQ(buffer.size(), 3u);
  EXPECT_EQ(buffer.to_vector().size(), 3u);
}

TEST(TestBufferNoExceptions, cpu_only_operation_on_non_cpu_aborts)
{
  rosidl::Buffer<std::uint8_t> buffer(
    std::make_unique<NonCpuBufferImpl<std::uint8_t>>(1));
  EXPECT_DEATH(buffer.push_back(1), ".*");
}

TEST(TestBufferNoExceptions, null_impl_aborts)
{
  EXPECT_DEATH(
    rosidl::Buffer<std::uint8_t>(
      std::unique_ptr<rosidl::BufferImplBase<std::uint8_t>>(nullptr)),
    ".*");
}

TEST(TestBufferNoExceptions, to_vector_with_bad_to_cpu_aborts)
{
  rosidl::Buffer<std::uint8_t> buffer(std::make_unique<BadToCpuBufferImpl>());
  EXPECT_DEATH(buffer.to_vector(), ".*");
}
