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

// Regression test for rosidl#1035: buffer.hpp must compile with -fno-rtti
// (micro-ROS firmware builds disable RTTI). This translation unit is built
// with -fno-rtti (see CMakeLists.txt); merely including the header and using
// the Buffer type without instantiating its RTTI-dependent members is the
// test, since the failure was a compile error when parsing the header.

#include <gtest/gtest.h>

#include <cstdint>
#include <type_traits>

#include "rosidl_buffer/buffer.hpp"

TEST(TestBufferNoRtti, header_compiles_without_rtti)
{
  EXPECT_GT(sizeof(rosidl::Buffer<std::uint8_t>), 0u);
  EXPECT_TRUE((std::is_class<rosidl::Buffer<std::uint8_t>>::value));
  EXPECT_TRUE((std::is_same<
    rosidl::Buffer<std::uint8_t>::value_type, std::uint8_t>::value));
}
