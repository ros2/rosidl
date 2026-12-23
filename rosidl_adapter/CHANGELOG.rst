^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rosidl_adapter
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

5.4.1 (2026-12-23)
------------------
* Read the adapter's .idls file as UTF-8 so non-ASCII build paths work (`#1043 <https://github.com/ros2/rosidl/issues/1043>`_)
* Contributors: Andrea Gritti

5.4.0 (2026-12-16)
------------------

5.3.3 (2026-12-04)
------------------

5.3.2 (2026-11-03)
------------------
* Use the SPDX identifier Apache-2.0 in license declarations (`#1003 <https://github.com/ros2/rosidl/issues/1003>`_)
* Fix field type validation for actions (`#993 <https://github.com/ros2/rosidl/issues/993>`_)
* Skip redundant find_package(Python3) in generator extensions (`#984 <https://github.com/ros2/rosidl/issues/984>`_)
* Contributors: Michael Carroll, vpfkfl753

5.3.1 (2026-06-05)
------------------

5.3.0 (2026-05-06)
------------------

5.2.0 (2026-04-24)
------------------

5.1.5 (2026-04-24)
------------------

5.1.4 (2026-04-09)
------------------

5.1.3 (2026-03-24)
------------------
* Fix future regressions on flake8 (`#936 <https://github.com/ros2/rosidl//issues/936>`_)
* Contributors: Michael Carlstrom

5.1.2 (2025-12-09)
------------------

5.1.1 (2025-11-11)
------------------

5.1.0 (2025-10-05)
------------------
* Fix @optional for string literals (`#905 <https://github.com/ros2/rosidl/issues/905>`_)
* Export typing Information (`#903 <https://github.com/ros2/rosidl/issues/903>`_)
* Add Optional Parsing (`#883 <https://github.com/ros2/rosidl/issues/883>`_)
* Contributors: Michael Carlstrom

5.0.1 (2025-07-29)
------------------
* Uniform cmake minVersion (`#849 <https://github.com/ros2/rosidl/issues/849>`_)
* Contributors: mosfet80

5.0.0 (2025-07-01)
------------------

4.10.0 (2025-04-24)
-------------------

4.9.4 (2025-04-18)
------------------

4.9.3 (2024-12-20)
------------------

4.9.2 (2024-11-25)
------------------

4.9.1 (2024-11-20)
------------------
* Types for rosidl_adapter (`#828 <https://github.com/ros2/rosidl/issues/828>`_)
* Contributors: Michael Carlstrom

4.9.0 (2024-10-03)
------------------
* Support empy3 and empy4 (`#821 <https://github.com/ros2/rosidl/issues/821>`_)
* Contributors: Alejandro Hernández Cordero

4.8.1 (2024-06-25)
------------------

4.8.0 (2024-06-17)
------------------

4.7.0 (2024-04-26)
------------------

4.6.0 (2024-04-16)
------------------

4.5.2 (2024-03-27)
------------------

4.5.1 (2024-02-07)
------------------

4.5.0 (2023-12-26)
------------------

4.4.2 (2023-11-06)
------------------

4.4.1 (2023-10-04)
------------------

4.4.0 (2023-09-07)
------------------

4.3.1 (2023-08-21)
------------------

4.3.0 (2023-07-11)
------------------

4.2.0 (2023-06-07)
------------------

4.1.1 (2023-05-11)
------------------

4.1.0 (2023-04-28)
------------------

4.0.0 (2023-04-11)
------------------

3.4.0 (2023-02-13)
------------------
* rosidl_adapter/cmake/rosidl_adapt_interfaces.cmake: Make ament free (`#709 <https://github.com/ros2/rosidl/issues/709>`_)
* [service introspection] generate service_event messages (`#700 <https://github.com/ros2/rosidl/issues/700>`_)
* Adding tests for unicode support in message comments. (`#720 <https://github.com/ros2/rosidl/issues/720>`_)
* [rolling] Update maintainers - 2022-11-07 (`#717 <https://github.com/ros2/rosidl/issues/717>`_)
* Contributors: Audrow Nash, Brian, Guilherme Henrique Galelli Christmann, Yasushi SHOJI

3.3.1 (2022-11-02)
------------------

3.3.0 (2022-09-08)
------------------
* Add action2idl script (`#654 <https://github.com/ros2/rosidl/issues/654>`_)
* Contributors: John Daktylidis

3.2.1 (2022-06-21)
------------------

3.2.0 (2022-05-04)
------------------

3.1.3 (2022-04-08)
------------------

3.1.2 (2022-04-05)
------------------

3.1.1 (2022-03-28)
------------------

3.1.0 (2022-03-01)
------------------
* rename nested loop index (`#643 <https://github.com/ros2/rosidl/issues/643>`_)
* Contributors: ibnHatab

3.0.1 (2022-01-13)
------------------
* Fix how comments in action interfaces are processed (`#632 <https://github.com/ros2/rosidl/issues/632>`_)
* Pass comments in ros interface constants to the .idl generated files (`#630 <https://github.com/ros2/rosidl/issues/630>`_)
* Contributors: Ivan Santiago Paunovic

3.0.0 (2021-11-05)
------------------
* Update package maintainers (`#624 <https://github.com/ros2/rosidl/issues/624>`_)
* Make rosidl packages use FindPython3 instead of FindPythonInterp (`#612 <https://github.com/ros2/rosidl/issues/612>`_)
* Contributors: Michel Hidalgo, Shane Loretz

2.5.0 (2021-08-10)
------------------

2.4.0 (2021-07-12)
------------------

2.3.0 (2021-06-11)
------------------
* Fix escaping in string literals (`#595 <https://github.com/ros2/rosidl/issues/595>`_)
* Ignore multiple ``#`` characters and dedent comments (`#594 <https://github.com/ros2/rosidl/issues/594>`_)
* Contributors: Ivan Santiago Paunovic

2.2.1 (2021-04-06)
------------------

2.2.0 (2021-03-18)
------------------
* Expose .msg/.srv/.action to .idl conversion via rosidl translate CLI (`#576 <https://github.com/ros2/rosidl/issues/576>`_)
* Contributors: Michel Hidalgo

2.1.0 (2021-03-09)
------------------
* Support hex constants in msg files (`#559 <https://github.com/ros2/rosidl/issues/559>`_)
* Contributors: Dereck Wonnacott

2.0.3 (2021-01-25)
------------------
* Treat \t as whitespace (`#557 <https://github.com/ros2/rosidl/issues/557>`_)
* Contributors: Dereck Wonnacott

2.0.2 (2020-12-08)
------------------
* Update the maintainers of this repository. (`#536 <https://github.com/ros2/rosidl/issues/536>`_)
* Contributors: Chris Lalancette

2.0.1 (2020-09-28)
------------------

2.0.0 (2020-09-24)
------------------

1.1.0 (2020-08-17)
------------------
* Refactor regex for valid package/field names (`#508 <https://github.com/ros2/rosidl/issues/508>`_)
* Add pytest.ini so tests succeed locally (`#502 <https://github.com/ros2/rosidl/issues/502>`_)
* Contributors: Chris Lalancette, Dirk Thomas

1.0.1 (2020-06-03)
------------------

1.0.0 (2020-05-22)
------------------

0.9.2 (2020-05-19)
------------------

0.9.1 (2020-05-08)
------------------

0.9.0 (2020-04-24)
------------------
* Use f-string (`#436 <https://github.com/ros2/rosidl/issues/436>`_)
* Contributors: Dirk Thomas

0.8.2 (2020-01-17)
------------------

0.8.1 (2019-10-23)
------------------

0.8.0 (2019-09-24)
------------------
* Improve parser error messages (`#415 <https://github.com/ros2/rosidl/issues/415>`_)
* support adjacent string literals, use them for multi-line comments (`#410 <https://github.com/ros2/rosidl/issues/410>`_)
* avoid zero length comment when the comment only contains a unit (`#411 <https://github.com/ros2/rosidl/issues/411>`_)
* use latin-1 encoding when reading/writing .idl files, prepend BOM to generated C/C++ files when necessary (`#391 <https://github.com/ros2/rosidl/issues/391>`_)
* fix error msg asserts due to change in pytest (`#393 <https://github.com/ros2/rosidl/issues/393>`_)
* open interface files with utf-8 encoding (`#390 <https://github.com/ros2/rosidl/issues/390>`_)
* Contributors: Dirk Thomas, Jacob Perron, William Woodall
