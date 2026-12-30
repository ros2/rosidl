# Copyright 2014 Open Source Robotics Foundation, Inc.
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

import pytest

from rosidl_adapter.parser import InvalidFieldDefinition
from rosidl_adapter.parser import InvalidResourceName
from rosidl_adapter.parser import parse_message_string


def test_parse_message_string() -> None:
    msg_spec = parse_message_string('pkg', 'Foo', '')
    assert msg_spec.base_type.pkg_name == 'pkg'
    assert msg_spec.base_type.type == 'Foo'
    assert len(msg_spec.fields) == 0
    assert len(msg_spec.constants) == 0

    msg_spec = parse_message_string('pkg', 'Foo', '#comment\n \n  # comment')
    assert len(msg_spec.fields) == 0
    assert len(msg_spec.constants) == 0

    with pytest.raises(InvalidFieldDefinition):
        parse_message_string('pkg', 'Foo', 'bool  # comment')

    msg_spec = parse_message_string('pkg', 'Foo', 'bool foo')
    assert len(msg_spec.fields) == 1
    assert msg_spec.fields[0].type.type == 'bool'
    assert msg_spec.fields[0].name == 'foo'
    assert msg_spec.fields[0].default_value is None
    assert len(msg_spec.constants) == 0

    msg_spec = parse_message_string('pkg', 'Foo', 'bool foo 1')
    assert len(msg_spec.fields) == 1
    assert msg_spec.fields[0].type.type == 'bool'
    assert msg_spec.fields[0].name == 'foo'
    assert msg_spec.fields[0].default_value
    assert len(msg_spec.constants) == 0

    with pytest.raises(InvalidResourceName):
        parse_message_string('pkg', 'Foo', 'Ty_pe foo')
    with pytest.raises(TypeError):
        parse_message_string('pkg', 'Foo', 'bool] foo')
    with pytest.raises(TypeError):
        parse_message_string('pkg', 'Foo', 'bool[max]] foo')
    with pytest.raises(ValueError) as e:
        parse_message_string('pkg', 'Foo', 'bool foo\nbool foo')
    assert 'foo' in str(e.value)

    msg_spec = parse_message_string('pkg', 'Foo', 'bool FOO=1')
    assert len(msg_spec.fields) == 0
    assert len(msg_spec.constants) == 1
    assert msg_spec.constants[0].type == 'bool'
    assert msg_spec.constants[0].name == 'FOO'
    assert msg_spec.constants[0].value

    with pytest.raises(TypeError):
        parse_message_string('pkg', 'Foo', 'pkg/Bar foo=1')
    with pytest.raises(NameError):
        parse_message_string('pkg', 'Foo', 'bool foo=1')
    with pytest.raises(ValueError) as e:
        parse_message_string('pkg', 'Foo', 'bool FOO=1\nbool FOO=1')
    assert 'FOO' in str(e.value)


def test_parse_message_string_comment_delimiter_in_string_value() -> None:
    # a comment delimiter within a quoted string value is part of the value
    msg_spec = parse_message_string('pkg', 'Foo', 'string foo "#ff0000"')
    assert msg_spec.fields[0].default_value == '#ff0000'
    assert msg_spec.fields[0].annotations['comment'] == []

    msg_spec = parse_message_string('pkg', 'Foo', "string foo '#ff0000'  # the color")
    assert msg_spec.fields[0].default_value == '#ff0000'
    assert msg_spec.fields[0].annotations['comment'] == ['the color']

    msg_spec = parse_message_string('pkg', 'Foo', 'string[] foo ["#a", \'b#\']  # two tags')
    assert msg_spec.fields[0].default_value == ['#a', 'b#']
    assert msg_spec.fields[0].annotations['comment'] == ['two tags']

    msg_spec = parse_message_string('pkg', 'Foo', 'string FOO="# #"  # comment')
    assert msg_spec.constants[0].value == '# #'
    assert msg_spec.constants[0].annotations['comment'] == ['comment']

    msg_spec = parse_message_string('pkg', 'Foo', 'string foo "a \\" # b"  # comment')
    assert msg_spec.fields[0].default_value == 'a " # b'
    assert msg_spec.fields[0].annotations['comment'] == ['comment']

    # quotes which don't enclose a value don't hide the comment
    msg_spec = parse_message_string('pkg', 'Foo', 'bool foo  # a "#quoted" comment')
    assert msg_spec.fields[0].default_value is None
    assert msg_spec.fields[0].annotations['comment'] == ['a "#quoted" comment']

    msg_spec = parse_message_string('pkg', 'Foo', 'string foo "bar  # comment')
    assert msg_spec.fields[0].default_value == '"bar'
    assert msg_spec.fields[0].annotations['comment'] == ['comment']

    msg_spec = parse_message_string('pkg', 'Foo', "string foo 'tis  # it's a comment")
    assert msg_spec.fields[0].default_value == "'tis"
    assert msg_spec.fields[0].annotations['comment'] == ["it's a comment"]


def test_parse_message_string_constant_separator_in_default_value() -> None:
    # a constant separator within a default value doesn't declare a constant
    msg_spec = parse_message_string('pkg', 'Foo', 'string foo "a=1"')
    assert len(msg_spec.constants) == 0
    assert msg_spec.fields[0].name == 'foo'
    assert msg_spec.fields[0].default_value == 'a=1'

    msg_spec = parse_message_string('pkg', 'Foo', 'string[] foo ["a=1", "b=2"]')
    assert len(msg_spec.constants) == 0
    assert msg_spec.fields[0].default_value == ['a=1', 'b=2']

    msg_spec = parse_message_string('pkg', 'Foo', 'string FOO = "a=1"')
    assert len(msg_spec.fields) == 0
    assert msg_spec.constants[0].name == 'FOO'
    assert msg_spec.constants[0].value == 'a=1'
