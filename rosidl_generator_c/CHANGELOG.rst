^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rosidl_generator_c
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

5.4.1 (2026-12-23)
------------------

5.4.0 (2026-12-16)
------------------

5.3.3 (2026-12-04)
------------------
* Make type descriptions depend on the type descriptions they read (`#1018 <https://github.com/ros2/rosidl//issues/1018>`_)
* Contributors: Bas Zalmstra

5.3.2 (2026-11-03)
------------------
* Remove custom ament_cppcheck usage. (`#1022 <https://github.com/ros2/rosidl/issues/1022>`_)
* rosidl: add precompiled headers (PCH) for generated C/C++ interface targets (`#988 <https://github.com/ros2/rosidl/issues/988>`_)
* Handle comment delimiters in generated C headers (`#995 <https://github.com/ros2/rosidl/issues/995>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#1003 <https://github.com/ros2/rosidl/issues/1003>`_)
* Skip redundant find_package(Python3) in generator extensions (`#984 <https://github.com/ros2/rosidl/issues/984>`_)
* Contributors: Chris Lalancette, Michael Carroll, Miko Parkkinen, William Woodall

5.3.1 (2026-06-05)
------------------
* Add integer overflow guards to rosidl sequence init and copy functions
* Contributors: Michael Carroll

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

5.1.2 (2025-12-09)
------------------

5.1.1 (2025-11-11)
------------------

5.1.0 (2025-10-05)
------------------
* Export typing Information (`#903 <https://github.com/ros2/rosidl/issues/903>`_)
* Contributors: Michael Carlstrom

5.0.1 (2025-07-29)
------------------
* Uniform cmake minVersion (`#849 <https://github.com/ros2/rosidl/issues/849>`_)
* Contributors: mosfet80

5.0.0 (2025-07-01)
------------------
* rosidl_cli: Add type description support (`#857 <https://github.com/ros2/rosidl/issues/857>`_)
* Contributors: Francisco Rossi

4.10.0 (2025-04-24)
-------------------

4.9.4 (2025-04-18)
------------------
* Switch to ament_cmake_ros_core package (`#856 <https://github.com/ros2/rosidl/issues/856>`_)
* Contributors: Michael Carroll

4.9.3 (2024-12-20)
------------------
* Deterministic iteration order for reproducible codegen (`#846 <https://github.com/ros2/rosidl/issues/846>`_)
* Contributors: Harry Sarson

4.9.2 (2024-11-25)
------------------

4.9.1 (2024-11-20)
------------------

4.9.0 (2024-10-03)
------------------
* Add types `rosidl_pycommon` (`#824 <https://github.com/ros2/rosidl/issues/824>`_)
* Contributors: Michael Carlstrom

4.8.1 (2024-06-25)
------------------

4.8.0 (2024-06-17)
------------------

4.7.0 (2024-04-26)
------------------
* Fixed warnings - strict-prototypes (`#800 <https://github.com/ros2/rosidl/issues/800>`_)
* Contributors: Alejandro Hernández Cordero

4.6.0 (2024-04-16)
------------------

4.5.2 (2024-03-27)
------------------
* Set hints to find the python version we actually want. (`#785 <https://github.com/ros2/rosidl/issues/785>`_)
* Contributors: Chris Lalancette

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
* Add rosidl_find_package_idl helper function (`#754 <https://github.com/ros2/rosidl/issues/754>`_)
* Contributors: Mike Purvis

4.3.1 (2023-08-21)
------------------

4.3.0 (2023-07-11)
------------------

4.2.0 (2023-06-07)
------------------

4.1.1 (2023-05-11)
------------------
* Fix IWYU for clangd in C and C++ (`#742 <https://github.com/ros2/rosidl/issues/742>`_)
* Contributors: Alexis Paques

4.1.0 (2023-04-28)
------------------

4.0.0 (2023-04-11)
------------------
* Type Description Codegen and Typesupport  (rep2011) (`#727 <https://github.com/ros2/rosidl/issues/727>`_)
* Expose type hash on typesupports (rep2011) (`#729 <https://github.com/ros2/rosidl/issues/729>`_)
* Type hash in interface codegen (rep2011) (`#722 <https://github.com/ros2/rosidl/issues/722>`_)
* Contributors: Emerson Knapp

3.4.0 (2023-02-13)
------------------
* [service introspection] generate service_event messages (`#700 <https://github.com/ros2/rosidl/issues/700>`_)
* [rolling] Update maintainers - 2022-11-07 (`#717 <https://github.com/ros2/rosidl/issues/717>`_)
* Contributors: Audrow Nash, Brian

3.3.1 (2022-11-02)
------------------

3.3.0 (2022-09-08)
------------------
* Move rosidl_generator_c/cpp tests to a separate package (`#701 <https://github.com/ros2/rosidl/issues/701>`_)
* Move rosidl_cmake Python module to a new package rosidl_pycommon (`#696 <https://github.com/ros2/rosidl/issues/696>`_)
  Deprecate the Python module in rosidl_cmake and move the implementation to the new package rosidl_pycommon.
* Add namespaced ALIAS target to easily consume generated libraries via add_subdirectory (`#605 <https://github.com/ros2/rosidl/issues/605>`_)
* Contributors: Jacob Perron, Silvio Traversaro

3.2.1 (2022-06-21)
------------------

3.2.0 (2022-05-04)
------------------

3.1.3 (2022-04-08)
------------------

3.1.2 (2022-04-05)
------------------
* Fix error handling when copying C sequence messages (`#671 <https://github.com/ros2/rosidl/issues/671>`_)
* Contributors: Michel Hidalgo

3.1.1 (2022-03-28)
------------------
* Install generated headers to include/${PROJECT_NAME} (`#670 <https://github.com/ros2/rosidl/issues/670>`_)
* Misc cleanup in the rosidl generator extensions (`#662 <https://github.com/ros2/rosidl/issues/662>`_)
* Set the output size unconditionally when copying sequences (`#669 <https://github.com/ros2/rosidl/issues/669>`_)
* Contributors: Nikolai Morin, Shane Loretz

3.1.0 (2022-03-01)
------------------
* Implement copy function for C messages (`#650 <https://github.com/ros2/rosidl/issues/650>`_)
* Implement equality operator function for C messages. (`#648 <https://github.com/ros2/rosidl/issues/648>`_)
* Generate documentation in generated C header files based on ROS interfaces comments (`#593 <https://github.com/ros2/rosidl/issues/593>`_)
* Contributors: Ivan Santiago Paunovic, Michel Hidalgo

3.0.1 (2022-01-13)
------------------

3.0.0 (2021-11-05)
------------------
* Update package maintainers (`#624 <https://github.com/ros2/rosidl/issues/624>`_)
* Make rosidl packages use FindPython3 instead of FindPythonInterp (`#612 <https://github.com/ros2/rosidl/issues/612>`_)
* Contributors: Michel Hidalgo, Shane Loretz

2.5.0 (2021-08-10)
------------------
* Revert "Bundle and ensure the exportation of rosidl generated targets" (`#611 <https://github.com/ros2/rosidl/issues/611>`_)
* Contributors: Michel Hidalgo

2.4.0 (2021-07-12)
------------------
* Bundle and ensure the exportation of rosidl generated targets (`#601 <https://github.com/ros2/rosidl/issues/601>`_)
* Contributors: Michel Hidalgo

2.3.0 (2021-06-11)
------------------
* Fix a cpplint allocator regression. (`#590 <https://github.com/ros2/rosidl/issues/590>`_)
* Use RCUtils allocators in rosidl_generator_c (`#584 <https://github.com/ros2/rosidl/issues/584>`_)
* Contributors: Chris Lalancette, Pablo Garrido

2.2.1 (2021-04-06)
------------------

2.2.0 (2021-03-18)
------------------
* Expose C code generation via rosidl generate CLI (`#569 <https://github.com/ros2/rosidl/issues/569>`_)
* Contributors: Michel Hidalgo

2.1.0 (2021-03-09)
------------------

2.0.3 (2021-01-25)
------------------

2.0.2 (2020-12-08)
------------------
* Strip action service suffixes from C include prefix (`#538 <https://github.com/ros2/rosidl/issues/538>`_)
* Update the maintainers of this repository. (`#536 <https://github.com/ros2/rosidl/issues/536>`_)
* Contributors: Chris Lalancette, Jacob Perron

2.0.1 (2020-09-28)
------------------

2.0.0 (2020-09-24)
------------------
* Fix the declared language for a few packages (`#530 <https://github.com/ros2/rosidl/issues/530>`_)
* Contributors: Scott K Logan

1.1.0 (2020-08-17)
------------------
* Do not depend on rosidl_runtime_c when tests are disabled (`#503 <https://github.com/ros2/rosidl/issues/503>`_)
* Contributors: Ben Wolsieffer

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
* Export targets in addition to include directories / libraries (`#473 <https://github.com/ros2/rosidl/issues/473>`_)
* Move non-entry point headers into detail subdirectory (`#461 <https://github.com/ros2/rosidl/issues/461>`_)
* Rename rosidl_generator_c 'namespace' to rosidl_runtime_c (`#458 <https://github.com/ros2/rosidl/issues/458>`_)
* Only export ament_cmake_core instead of ament_cmake (`#459 <https://github.com/ros2/rosidl/issues/459>`_)
* Split rosidl_generator_c and rosidl_generator_cpp in two: rosidl_generator_x and rosidl_runtime_x (`#442 <https://github.com/ros2/rosidl/issues/442>`_)
* Added rosidl_generator_c as a member of group rosidl_runtime_packages (`#440 <https://github.com/ros2/rosidl/issues/440>`_)
* Style update to match uncrustify with explicit language (`#439 <https://github.com/ros2/rosidl/issues/439>`_)
* Code style only: wrap after open parenthesis if not in one line (`#435 <https://github.com/ros2/rosidl/issues/435>`_)
* Use f-string (`#436 <https://github.com/ros2/rosidl/issues/436>`_)
* Move repeated logic for C include prefix into common function (`#432 <https://github.com/ros2/rosidl/issues/432>`_)
* Contributors: Alejandro Hernández Cordero, Dirk Thomas, Jacob Perron

0.8.2 (2020-01-17)
------------------
* Fix double free issue when initialization is failed (`#423 <https://github.com/ros2/rosidl/issues/423>`_)
* Contributors: DongheeYe

0.8.1 (2019-10-23)
------------------

0.8.0 (2019-09-24)
------------------
* [rosidl_generator_c] Updated tests for new msg types from test_interface_files (`#398 <https://github.com/ros2/rosidl/issues/398>`_)
* use latin-1 encoding when reading/writing .idl files, prepend BOM to generated C/C++ files when necessary (`#391 <https://github.com/ros2/rosidl/issues/391>`_)
* Set _FOUND to trick ament_target_dependencies() for test (`#396 <https://github.com/ros2/rosidl/issues/396>`_)
* Contributors: Dirk Thomas, Shane Loretz, Siddharth Kucheria
