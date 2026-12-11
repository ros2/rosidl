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


def test_constant_references_in_defaults() -> None:
    msg_spec = parse_message_string(
        'pkg', 'Foo',
        'int32 count Limits::MAX_COUNT\nint32[2] counts [0, Limits::MAX_COUNT]',
        msg_constants={'Limits': {'MAX_COUNT': 10}})

    assert msg_spec.fields[0].default_value == 10
    assert msg_spec.fields[1].default_value == [0, 10]


@pytest.mark.parametrize(('field', 'error'), [
    ('int32 count Missing::MAX_COUNT', "message type 'Missing' not found"),
    ('int32[2] counts [0, Limits::UNKNOWN]',
     "constant 'UNKNOWN' not defined in message type 'Limits'"),
])
def test_unknown_constant_reference(field: str, error: str) -> None:
    with pytest.raises(ValueError, match=error):
        parse_message_string(
            'pkg', 'Foo', field, msg_constants={'Limits': {'MAX_COUNT': 10}})


def test_constant_reference_text_in_string_defaults() -> None:
    msg_spec = parse_message_string(
        'pkg', 'Foo',
        'string value "Labels::TITLE"\nwstring[1] values ["Labels::TITLE"]',
        msg_constants={'Labels': {'TITLE': 'title'}})

    assert msg_spec.fields[0].default_value == 'Labels::TITLE'
    assert msg_spec.fields[1].default_value == ['Labels::TITLE']
