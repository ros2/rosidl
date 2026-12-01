// Copyright 2015 Open Source Robotics Foundation, Inc.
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

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wstringop-overflow"
#pragma GCC diagnostic ignored "-Warray-bounds"
#endif
#include <gtest/gtest.h>
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif

#include <algorithm>
#include <array>
#include <cfloat>
#include <climits>
#include <cstdint>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>
#include <version>
#if defined(__cpp_lib_format)
#include <format>
#endif

#include "./test_array_generator.hpp"

#include "rosidl_generator_tests/msg/arrays.hpp"
#include "rosidl_generator_tests/msg/basic_types.hpp"
#include "rosidl_generator_tests/msg/bounded_sequences.hpp"
#include "rosidl_generator_tests/msg/constants.hpp"
#include "rosidl_generator_tests/msg/defaults.hpp"
#include "rosidl_generator_tests/msg/empty.hpp"
#include "rosidl_generator_tests/msg/multi_nested.hpp"
#include "rosidl_generator_tests/msg/nested.hpp"
#include "rosidl_generator_tests/msg/small_constant.hpp"
#include "rosidl_generator_tests/msg/string_constants.hpp"
#include "rosidl_generator_tests/msg/strings.hpp"
#include "rosidl_generator_tests/msg/unbounded_sequences.hpp"
#include "rosidl_generator_tests/msg/w_strings.hpp"

#define SEQUENCE_SIZE 3
#define ARRAY_SIZE 3
#define BOUNDED_STRING_LENGTH 10
#define SUBMESSAGE_SEQUENCE_SIZE 3

TEST(Test_rosidl_generator_traits, has_fixed_size) {
  static_assert(
    !rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::Arrays>::value,
    "Arrays::has_fixed_size is true");

  static_assert(
    !rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::BoundedSequences>::value,
    "BoundedSequences::has_fixed_size is true");

  static_assert(
    rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::BasicTypes>::value,
    "BasicTypes::has_fixed_size is false");

  static_assert(
    rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::Constants>::value,
    "Constants::has_fixed_size is false");

  static_assert(
    rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::Defaults>::value,
    "Defaults::has_fixed_size is false");

  static_assert(
    rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::Empty>::value,
    "Empty::has_fixed_size is false");

  static_assert(
    !rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::MultiNested>::value,
    "MultiNested::has_fixed_size is true");

  static_assert(
    rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::Nested>::value,
    "Nested::has_fixed_size is false");

  static_assert(
    !rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::Strings>::value,
    "Strings::has_fixed_size is true");

  static_assert(
    !rosidl_generator_traits::has_fixed_size<
      rosidl_generator_tests::msg::UnboundedSequences>::value,
    "UnboundedSequences::has_fixed_size is true");

  static_assert(
    !rosidl_generator_traits::has_fixed_size<rosidl_generator_tests::msg::WStrings>::value,
    "WStrings::has_fixed_size is true");
}

TEST(Test_rosidl_generator_traits, has_bounded_size) {
  static_assert(
    !rosidl_generator_traits::has_bounded_size<rosidl_generator_tests::msg::Arrays>::value,
    "Arrays::has_bounded_size is true");

  static_assert(
    !rosidl_generator_traits::has_bounded_size<
      rosidl_generator_tests::msg::BoundedSequences>::value,
    "BoundedSequences::has_bounded_size is true");

  static_assert(
    rosidl_generator_traits::has_bounded_size<rosidl_generator_tests::msg::BasicTypes>::value,
    "BasicTypes::has_bounded_size is false");

  static_assert(
    rosidl_generator_traits::has_bounded_size<rosidl_generator_tests::msg::Constants>::value,
    "Constants::has_bounded_size is false");

  static_assert(
    rosidl_generator_traits::has_bounded_size<rosidl_generator_tests::msg::Defaults>::value,
    "Defaults::has_bounded_size is false");

  static_assert(
    rosidl_generator_traits::has_bounded_size<rosidl_generator_tests::msg::Empty>::value,
    "Empty::has_bounded_size is false");

  static_assert(
    !rosidl_generator_traits::has_bounded_size<rosidl_generator_tests::msg::MultiNested>::value,
    "MultiNested::has_bounded_size is true");

  static_assert(
    rosidl_generator_traits::has_bounded_size<rosidl_generator_tests::msg::Nested>::value,
    "Nested::has_bounded_size is false");

  static_assert(
    !rosidl_generator_traits::has_bounded_size<rosidl_generator_tests::msg::Strings>::value,
    "Strings::has_bounded_size is true");

  static_assert(
    !rosidl_generator_traits::has_bounded_size<
      rosidl_generator_tests::msg::UnboundedSequences>::value,
    "UnboundedSequences::has_bounded_size is true");

  static_assert(
    !rosidl_generator_traits::has_bounded_size<rosidl_generator_tests::msg::WStrings>::value,
    "WStrings::has_bounded_size is true");
}

#define TEST_BASIC_TYPE_FIELD_ASSIGNMENT(Message, FieldName, InitialValue, FinalValue) \
  Message.FieldName = InitialValue; \
  ASSERT_EQ(InitialValue, Message.FieldName); \
  Message.FieldName = FinalValue; \
  ASSERT_EQ(FinalValue, Message.FieldName);

#define TEST_STRING_FIELD_ASSIGNMENT(Message, FieldName, InitialValue, FinalValue) \
  Message.FieldName = InitialValue; \
  ASSERT_STREQ(InitialValue, Message.FieldName.c_str()); \
  Message.FieldName = FinalValue; \
  ASSERT_STREQ(FinalValue, Message.FieldName.c_str());

void test_message_basic_types(rosidl_generator_tests::msg::BasicTypes message)
{
// workaround for https://github.com/google/googletest/issues/322
#ifdef __linux__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion-null"
#endif
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, bool_value, false, true)
#ifdef __linux__
#pragma GCC diagnostic pop
#endif
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, byte_value, 0, 255)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, char_value, 0, UINT8_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, float32_value, FLT_MIN, FLT_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, float64_value, DBL_MIN, DBL_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, int8_value, INT8_MIN, INT8_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, uint8_value, 0, UINT8_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, int16_value, INT16_MIN, INT16_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, uint16_value, 0, UINT16_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, int32_value, INT32_MIN, INT32_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, uint32_value, 0ul, UINT32_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, int64_value, INT64_MIN, INT64_MAX)
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, uint64_value, 0ull, UINT64_MAX)
}

#define TEST_BOUNDED_SEQUENCE_TYPES( \
    Message, FieldName, BasicType, ArraySize, MinVal, MaxVal) \
  rosidl_runtime_cpp::BoundedVector<BasicType, ArraySize> pattern_ ## FieldName; \
  Message.FieldName.resize(ArraySize); \
  pattern_ ## FieldName.resize(ArraySize); \
  test_vector_fill<decltype(pattern_ ## FieldName)>( \
    &pattern_ ## FieldName, ArraySize, MinVal, MaxVal); \
  std::copy_n(pattern_ ## FieldName.begin(), Message.FieldName.size(), Message.FieldName.begin()); \
  ASSERT_EQ(pattern_ ## FieldName, Message.FieldName); \

#define TEST_BOUNDED_SEQUENCE_STRING( \
    Message, FieldName, BasicType, ArraySize, MinVal, MaxVal, MinLength, MaxLength) \
  rosidl_runtime_cpp::BoundedVector<BasicType, ArraySize> pattern_ ## FieldName; \
  Message.FieldName.resize(ArraySize); \
  pattern_ ## FieldName.resize(ArraySize); \
  test_vector_fill<decltype(pattern_ ## FieldName)>( \
    &pattern_ ## FieldName, ArraySize, MinVal, MaxVal, MinLength, MaxLength); \
  std::copy_n(pattern_ ## FieldName.begin(), Message.FieldName.size(), Message.FieldName.begin()); \
  ASSERT_EQ(pattern_ ## FieldName, Message.FieldName);

void test_message_bounded(rosidl_generator_tests::msg::BoundedSequences message)
{
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, bool_values, bool, SEQUENCE_SIZE, \
    false, true)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, char_values, unsigned char, SEQUENCE_SIZE, \
    0, UINT8_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, byte_values, uint8_t, SEQUENCE_SIZE, \
    0, UINT8_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, float32_values, float, SEQUENCE_SIZE, \
    FLT_MIN, FLT_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, float64_values, double, SEQUENCE_SIZE, \
    DBL_MIN, DBL_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, int8_values, int8_t, SEQUENCE_SIZE, \
    INT8_MIN, INT8_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, uint8_values, uint8_t, SEQUENCE_SIZE, \
    0, UINT8_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, int16_values, int16_t, SEQUENCE_SIZE, \
    INT16_MIN, INT16_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, uint16_values, uint16_t, SEQUENCE_SIZE, \
    0, UINT16_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, int32_values, int32_t, SEQUENCE_SIZE, \
    INT32_MIN, INT32_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, uint32_values, uint32_t, SEQUENCE_SIZE, \
    0, UINT32_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, int64_values, int64_t, SEQUENCE_SIZE, \
    INT64_MIN, INT64_MAX)
  TEST_BOUNDED_SEQUENCE_TYPES(
    message, uint64_values, uint64_t, SEQUENCE_SIZE, \
    0, UINT64_MAX)
  TEST_BOUNDED_SEQUENCE_STRING(
    message, string_values, std::string, SEQUENCE_SIZE, \
    0, UINT32_MAX, 0, BOUNDED_STRING_LENGTH)
}

#define TEST_UNBOUNDED_SEQUENCE_TYPES( \
    Message, FieldName, PrimitiveType, ArraySize, MinVal, MaxVal) \
  std::vector<PrimitiveType> pattern_ ## FieldName(ArraySize); \
  pattern_ ## FieldName.resize(ArraySize); \
  test_vector_fill<decltype(pattern_ ## FieldName)>( \
    &pattern_ ## FieldName, ArraySize, MinVal, MaxVal); \
  Message.FieldName.resize(ArraySize); \
  std::copy_n(pattern_ ## FieldName.begin(), ArraySize, Message.FieldName.begin()); \
  ASSERT_EQ(pattern_ ## FieldName, Message.FieldName); \

#define TEST_UNBOUNDED_SEQUENCE_STRING( \
    Message, FieldName, PrimitiveType, ArraySize, MinVal, MaxVal, MinLength, MaxLength) \
  std::vector<PrimitiveType> pattern_ ## FieldName; \
  Message.FieldName.resize(ArraySize); \
  pattern_ ## FieldName.resize(ArraySize); \
  test_vector_fill<decltype(pattern_ ## FieldName)>( \
    &pattern_ ## FieldName, ArraySize, MinVal, MaxVal, MinLength, MaxLength); \
  std::copy_n(pattern_ ## FieldName.begin(), Message.FieldName.size(), Message.FieldName.begin()); \
  ASSERT_EQ(pattern_ ## FieldName, Message.FieldName); \

void test_message_unbounded(rosidl_generator_tests::msg::UnboundedSequences message)
{
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, bool_values, bool, SEQUENCE_SIZE, \
    false, true)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, char_values, unsigned char, SEQUENCE_SIZE, \
    0, UINT8_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, byte_values, uint8_t, SEQUENCE_SIZE, \
    0, UINT8_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, float32_values, float, SEQUENCE_SIZE, \
    FLT_MIN, FLT_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, float64_values, double, SEQUENCE_SIZE, \
    DBL_MIN, DBL_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, int8_values, int8_t, SEQUENCE_SIZE, \
    INT8_MIN, INT8_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, uint8_values, uint8_t, SEQUENCE_SIZE, \
    0, UINT8_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, int16_values, int16_t, SEQUENCE_SIZE, \
    INT16_MIN, INT16_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, uint16_values, uint16_t, SEQUENCE_SIZE, \
    0, UINT16_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, int32_values, int32_t, SEQUENCE_SIZE, \
    INT32_MIN, INT32_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, uint32_values, uint32_t, SEQUENCE_SIZE, \
    0, UINT32_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, int64_values, int64_t, SEQUENCE_SIZE, \
    INT64_MIN, INT64_MAX)
  TEST_UNBOUNDED_SEQUENCE_TYPES(
    message, uint64_values, uint64_t, SEQUENCE_SIZE, \
    0, UINT64_MAX)
  TEST_UNBOUNDED_SEQUENCE_STRING(
    message, string_values, std::string, SEQUENCE_SIZE, \
    0, UINT32_MAX, 0, UINT16_MAX)
}

#define TEST_ARRAY_TYPES( \
    Message, FieldName, PrimitiveType, ArraySize, MinVal, MaxVal) \
  std::array<PrimitiveType, ArraySize> pattern_ ## FieldName; \
  test_vector_fill<decltype(pattern_ ## FieldName)>( \
    &pattern_ ## FieldName, ArraySize, MinVal, MaxVal); \
  std::copy_n(pattern_ ## FieldName.begin(), ArraySize, Message.FieldName.begin()); \
  ASSERT_EQ(pattern_ ## FieldName, Message.FieldName); \

void test_message_arrays(rosidl_generator_tests::msg::Arrays message)
{
  TEST_ARRAY_TYPES(
    message, bool_values, bool, ARRAY_SIZE, \
    false, true)
  TEST_ARRAY_TYPES(
    message, char_values, unsigned char, ARRAY_SIZE, \
    0, UINT8_MAX)
  TEST_ARRAY_TYPES(
    message, byte_values, uint8_t, ARRAY_SIZE, \
    0, UINT8_MAX)
  TEST_ARRAY_TYPES(
    message, float32_values, float, ARRAY_SIZE, \
    FLT_MIN, FLT_MAX)
  TEST_ARRAY_TYPES(
    message, float64_values, double, ARRAY_SIZE, \
    DBL_MIN, DBL_MAX)
  TEST_ARRAY_TYPES(
    message, int8_values, int8_t, ARRAY_SIZE, \
    INT8_MIN, INT8_MAX)
  TEST_ARRAY_TYPES(
    message, uint8_values, uint8_t, ARRAY_SIZE, \
    0, UINT8_MAX)
  TEST_ARRAY_TYPES(
    message, int16_values, int16_t, ARRAY_SIZE, \
    INT16_MIN, INT16_MAX)
  TEST_ARRAY_TYPES(
    message, uint16_values, uint16_t, ARRAY_SIZE, \
    0, UINT16_MAX)
  TEST_ARRAY_TYPES(
    message, int32_values, int32_t, ARRAY_SIZE, \
    INT32_MIN, INT32_MAX)
  TEST_ARRAY_TYPES(
    message, uint32_values, uint32_t, ARRAY_SIZE, \
    0, UINT32_MAX)
  TEST_ARRAY_TYPES(
    message, int64_values, int64_t, ARRAY_SIZE, \
    INT64_MIN, INT64_MAX)
  TEST_ARRAY_TYPES(
    message, uint64_values, uint64_t, ARRAY_SIZE, \
    0, UINT64_MAX)
}

// Basic types
TEST(Test_messages, basic_types) {
  rosidl_generator_tests::msg::BasicTypes message;
  test_message_basic_types(message);
}

// Arrays
TEST(Test_messages, arrays) {
  rosidl_generator_tests::msg::Arrays message;
  test_message_arrays(message);
}

// Bounded sequences
TEST(Test_messages, bounded_sequences) {
  rosidl_generator_tests::msg::BoundedSequences message;
  test_message_bounded(message);
}

// Unbounded sequences
TEST(Test_messages, unbounded_sequences) {
  rosidl_generator_tests::msg::UnboundedSequences message;
  test_message_unbounded(message);
}

// Array of bounded sequences
TEST(Test_messages, array_bounded) {
  rosidl_generator_tests::msg::MultiNested message;
  for (int i = 0; i < SUBMESSAGE_SEQUENCE_SIZE; i++) {
    test_message_bounded(message.array_of_bounded_sequences[i]);
  }
}

// Array of unbounded sequences
TEST(Test_messages, array_unbounded) {
  rosidl_generator_tests::msg::MultiNested message;
  for (int i = 0; i < SUBMESSAGE_SEQUENCE_SIZE; i++) {
    test_message_unbounded(message.array_of_unbounded_sequences[i]);
  }
}

// Bounded sequence of basic types
TEST(Test_messages, bounded_sequence_basic_types) {
  rosidl_generator_tests::msg::BoundedSequences message;
  message.basic_types_values.resize(SUBMESSAGE_SEQUENCE_SIZE);
  for (int i = 0; i < SUBMESSAGE_SEQUENCE_SIZE; i++) {
    test_message_basic_types(message.basic_types_values[i]);
  }
}

// Bounded sequence of bounded sequences
TEST(Test_messages, bounded_sequence_bounded) {
  rosidl_generator_tests::msg::MultiNested message;
  message.bounded_sequence_of_bounded_sequences.resize(SUBMESSAGE_SEQUENCE_SIZE);
  for (int i = 0; i < SUBMESSAGE_SEQUENCE_SIZE; i++) {
    test_message_bounded(message.bounded_sequence_of_bounded_sequences[i]);
  }
}

// Bounded sequence of unbounded sequences
TEST(Test_messages, bounded_sequence_unbounded) {
  rosidl_generator_tests::msg::MultiNested message;
  message.bounded_sequence_of_unbounded_sequences.resize(SUBMESSAGE_SEQUENCE_SIZE);
  for (int i = 0; i < SUBMESSAGE_SEQUENCE_SIZE; i++) {
    test_message_unbounded(message.bounded_sequence_of_unbounded_sequences[i]);
  }
}

// Unbounded sequence of basic types
TEST(Test_messages, unbounded_sequence_basic_types) {
  rosidl_generator_tests::msg::UnboundedSequences message;
  message.basic_types_values.resize(SUBMESSAGE_SEQUENCE_SIZE);
  for (int i = 0; i < SUBMESSAGE_SEQUENCE_SIZE; i++) {
    test_message_basic_types(message.basic_types_values[i]);
  }
}

// Unbounded sequence of bounded sequences
TEST(Test_messages, unbounded_sequence_bounded) {
  rosidl_generator_tests::msg::MultiNested message;
  message.unbounded_sequence_of_bounded_sequences.resize(SUBMESSAGE_SEQUENCE_SIZE);
  for (int i = 0; i < SUBMESSAGE_SEQUENCE_SIZE; i++) {
    test_message_bounded(message.unbounded_sequence_of_bounded_sequences[i]);
  }
}

// Unbounded sequence of unbounded sequences
TEST(Test_messages, unbounded_sequence_unbounded) {
  rosidl_generator_tests::msg::MultiNested message;
  message.unbounded_sequence_of_unbounded_sequences.resize(SUBMESSAGE_SEQUENCE_SIZE);
  for (int i = 0; i < SUBMESSAGE_SEQUENCE_SIZE; i++) {
    test_message_unbounded(message.unbounded_sequence_of_unbounded_sequences[i]);
  }
}

// Constants
TEST(Test_messages, constants) {
  rosidl_generator_tests::msg::Constants message;
  ASSERT_EQ(true, message.BOOL_CONST);
  ASSERT_EQ(50, message.BYTE_CONST);
  ASSERT_EQ(100, message.CHAR_CONST);
  ASSERT_EQ(1.125f, message.FLOAT32_CONST);
  ASSERT_EQ(1.125, message.FLOAT64_CONST);
  ASSERT_EQ(-50, message.INT8_CONST);
  ASSERT_EQ(200u, message.UINT8_CONST);
  ASSERT_EQ(-1000, message.INT16_CONST);
  ASSERT_EQ(2000u, message.UINT16_CONST);
  ASSERT_EQ(-30000, message.INT32_CONST);
  ASSERT_EQ(60000ul, message.UINT32_CONST);
  ASSERT_EQ(-40000000, message.INT64_CONST);
  ASSERT_EQ(50000000ull, message.UINT64_CONST);
}

TEST(Test_messages, constants_assign) {
  float x = rosidl_generator_tests::msg::SmallConstant::FLOAT32_CONST;

  ASSERT_EQ(x, rosidl_generator_tests::msg::SmallConstant::FLOAT32_CONST);
}

TEST(Test_messages, string_constants) {
  // string constants have an additional constexpr string_view constant with the suffix _VIEW
  using rosidl_generator_tests::msg::StringConstants;
  using rosidl_generator_tests::msg::Strings;

  static_assert(
    std::is_same_v<decltype(Strings::STRING_CONST_VIEW), const std::string_view>,
    "STRING_CONST_VIEW is not a std::string_view");
  static_assert(Strings::STRING_CONST_VIEW == "Hello world!", "unexpected STRING_CONST_VIEW");
  static_assert(
    StringConstants::FORMAT_CONST_VIEW == "/{}/image_raw", "unexpected FORMAT_CONST_VIEW");
  static_assert(StringConstants::EMPTY_CONST_VIEW.empty(), "EMPTY_CONST_VIEW is not empty");

  // the std::string constants are unchanged and hold the same value
  ASSERT_EQ(std::string("Hello world!"), Strings::STRING_CONST);
  ASSERT_EQ(Strings::STRING_CONST_VIEW, Strings::STRING_CONST);
  ASSERT_EQ(StringConstants::FORMAT_CONST_VIEW, StringConstants::FORMAT_CONST);
  ASSERT_TRUE(StringConstants::EMPTY_CONST.empty());

#if defined(__cpp_lib_format)
  // the view can be used as a compile time checked format string
  ASSERT_EQ("/foo/image_raw", std::format(StringConstants::FORMAT_CONST_VIEW, "foo"));
#endif
}

// Defaults
TEST(Test_messages, defaults) {
  rosidl_generator_tests::msg::Defaults message;
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, bool_value, true, false);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, byte_value, 50, 255);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, char_value, 100, UINT8_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, float32_value, 1.125f, FLT_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, float64_value, 1.125, DBL_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, int8_value, -50, INT8_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, uint8_value, 200, UINT8_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, int16_value, -1000, INT16_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, uint16_value, 2000, UINT16_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, int32_value, -30000, INT32_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, uint32_value, 60000ul, UINT32_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, int64_value, -40000000, INT64_MAX);
  TEST_BASIC_TYPE_FIELD_ASSIGNMENT(message, uint64_value, 50000000ull, UINT64_MAX);
}

// String array with default values
TEST(Test_messages, string_arrays_default) {
  rosidl_generator_tests::msg::Arrays message;
  ASSERT_STREQ("", message.string_values_default[0].c_str());
  ASSERT_STREQ("max value", message.string_values_default[1].c_str());
  ASSERT_STREQ("min value", message.string_values_default[2].c_str());
  ASSERT_EQ(3ul, message.string_values_default.size());
}

TEST(Test_messages, DISABLED_Test_bounded_strings) {
  rosidl_generator_tests::msg::Strings message;
  TEST_STRING_FIELD_ASSIGNMENT(message, bounded_string_value, "", "Deep into")
  std::string tooLongString = std::string("Too long string");
  message.bounded_string_value = tooLongString;
  tooLongString.resize(BOUNDED_STRING_LENGTH);
  ASSERT_STREQ(tooLongString.c_str(), message.string_value.c_str());
}

TEST(Test_messages, Test_string) {
  rosidl_generator_tests::msg::Strings message;
  TEST_STRING_FIELD_ASSIGNMENT(message, string_value, "", "Deep into")
}

TEST(Test_messages, Test_wstring) {
  rosidl_generator_tests::msg::WStrings message;
  message.wstring_value = u"";
  message.wstring_value = u"wstring_value_\u2122";
}

TEST(Test_messages, Test_string_array_static) {
  rosidl_generator_tests::msg::Arrays message;
  std::array<std::string, ARRAY_SIZE> pattern_string_values_default;

  test_vector_fill<std::array<std::string, ARRAY_SIZE>>(
    &pattern_string_values_default, ARRAY_SIZE, 0, UINT32_MAX, 0, UINT16_MAX);
  std::copy_n(
    pattern_string_values_default.begin(),
    message.string_values_default.size(),
    message.string_values_default.begin());
  ASSERT_EQ(pattern_string_values_default, message.string_values_default);
}
