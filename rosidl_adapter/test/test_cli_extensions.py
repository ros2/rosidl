# Copyright 2021 Open Source Robotics Foundation, Inc.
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

import filecmp
import json
import pathlib

from pytest import CaptureFixture
from pytest import raises
from rosidl_adapter.main import main
from rosidl_cli.command.translate.api import translate


DATA_PATH = pathlib.Path(__file__).parent / 'data'


def test_translation_extensions(tmp_path: pathlib.Path,
                                capsys: CaptureFixture[str]) -> None:
    # NOTE(hidmic): pytest and empy do not play along,
    # the latter expects some proxy will stay in sys.stdout
    # and the former insists in overwriting it

    with capsys.disabled():  # so do everything in one run
        # Test .msg to .idl translation
        idl_files = translate(
            package_name='test_msgs',
            interface_files=[
                f'{DATA_PATH}:msg/Test.msg'],
            output_path=tmp_path,
            output_format='idl',
            translators=['msg2idl']
        )

        assert len(idl_files) == 1
        idl_file = idl_files[0]
        assert idl_file == f'{tmp_path}:msg/Test.idl'
        assert filecmp.cmp(
            tmp_path / 'msg' / 'Test.idl',
            DATA_PATH / 'msg' / 'Test.expected.idl',
            shallow=False
        )

        # Test .srv to .idl translation
        idl_files = translate(
            package_name='test_msgs',
            interface_files=[
                f'{DATA_PATH}:srv/Test.srv'],
            output_path=tmp_path,
            output_format='idl',
            translators=['srv2idl']
        )

        assert len(idl_files) == 1
        idl_file = idl_files[0]
        assert idl_file == f'{tmp_path}:srv/Test.idl'
        assert filecmp.cmp(
            tmp_path / 'srv' / 'Test.idl',
            DATA_PATH / 'srv' / 'Test.expected.idl',
            shallow=False
        )

        # Test .action to .idl translation
        idl_files = translate(
            package_name='test_msgs',
            interface_files=[
                f'{DATA_PATH}:action/Test.action'],
            output_path=tmp_path,
            output_format='idl',
            translators=['action2idl']
        )

        assert len(idl_files) == 1
        idl_file = idl_files[0]
        assert idl_file == f'{tmp_path}:action/Test.idl'
        assert filecmp.cmp(
            tmp_path / 'action' / 'Test.idl',
            DATA_PATH / 'action' / 'Test.expected.idl',
            shallow=False
        )


def test_missing_constant_in_message_without_constants(tmp_path: pathlib.Path) -> None:
    msg_dir = tmp_path / 'msg'
    msg_dir.mkdir()
    (msg_dir / 'Present.msg').write_text('int32 value\n', encoding='utf-8')
    (msg_dir / 'UsesPresent.msg').write_text('int32 value Present::MISSING\n', encoding='utf-8')
    arguments_file = tmp_path / 'arguments.json'
    arguments_file.write_text(json.dumps({
        'non_idl_tuples': [f'{tmp_path}:msg/UsesPresent.msg', f'{tmp_path}:msg/Present.msg'],
    }), encoding='utf-8')

    with raises(
        ValueError, match="constant 'MISSING' not defined in message type 'Present'"
    ):
        main([
            '--package-name', 'pkg',
            '--arguments-file', str(arguments_file),
            '--output-dir', str(tmp_path / 'idl'),
            '--output-file', str(tmp_path / 'output.idls'),
        ])
