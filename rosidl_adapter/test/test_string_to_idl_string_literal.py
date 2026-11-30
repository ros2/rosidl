# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from rosidl_adapter.msg import string_to_idl_string_literal


def test_single_quote_is_escaped() -> None:
    # A single quote (apostrophe) inside a comment/verbatim string must be
    # escaped so that the eProsima xtypes IDL parser can consume the output.
    # See ros2/rosidl#563.
    assert string_to_idl_string_literal("It's a test") == r'"It\'s a test"'


def test_double_quote_still_escaped() -> None:
    # Existing behaviour must be preserved.
    assert string_to_idl_string_literal('say "hi"') == r'"say \"hi\""'


def test_both_quotes_escaped() -> None:
    assert string_to_idl_string_literal('both \' and "') == r'"both \' and \""'


def test_no_quotes_unchanged() -> None:
    assert string_to_idl_string_literal('no quotes here') == '"no quotes here"'