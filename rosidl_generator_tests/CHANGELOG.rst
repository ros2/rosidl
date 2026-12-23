^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rosidl_generator_tests
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

5.4.1 (2026-12-23)
------------------

5.4.0 (2026-12-16)
------------------

5.3.3 (2026-12-04)
------------------
* Add string_view for string constants postfixed with _VIEW (`#1029 <https://github.com/ros2/rosidl//issues/1029>`_)
* Contributors: Alexis Tsogias

5.3.2 (2026-11-03)
------------------
* Handle comment delimiters in generated C headers (`#995 <https://github.com/ros2/rosidl/issues/995>`_)
* use C++ 20 in default. (`#976 <https://github.com/ros2/rosidl/issues/976>`_)
* Contributors: Miko Parkkinen, Tomoya Fujita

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
* Use new aggregate rosidl target instead of _TARGETS (`#952 <https://github.com/ros2/rosidl/issues/952>`_)
* Contributors: Alexis Tsogias

5.1.3 (2026-03-24)
------------------
* rosidl_generator_cpp: constexpr message traits and to_tuple_ref for generated structs (`#928 <https://github.com/ros2/rosidl//issues/928>`_)
* Make `data_type` and `name` traits constexpr (`#929 <https://github.com/ros2/rosidl//issues/929>`_)
* Contributors: Michael Carlstrom, Øystein Sture

5.1.2 (2025-12-09)
------------------

5.1.1 (2025-11-11)
------------------

5.1.0 (2025-10-05)
------------------

5.0.1 (2025-07-29)
------------------

5.0.0 (2025-07-01)
------------------
* fix cmake <3.10 deprecation (`#875 <https://github.com/ros2/rosidl/issues/875>`_)
* Contributors: mosfet80

4.10.0 (2025-04-24)
-------------------

4.9.4 (2025-04-18)
------------------
* Add name and data_type traits for actions (`#848 <https://github.com/ros2/rosidl/issues/848>`_)
* Contributors: Nathan Wiebe Neufeldt

4.9.3 (2024-12-20)
------------------

4.9.2 (2024-11-25)
------------------

4.9.1 (2024-11-20)
------------------

4.9.0 (2024-10-03)
------------------

4.8.1 (2024-06-25)
------------------
* Silence one more gcc false-positive. (`#814 <https://github.com/ros2/rosidl/issues/814>`_)
* Contributors: Chris Lalancette

4.8.0 (2024-06-17)
------------------
* Switch to using fastjsonschema for schema validation. (`#809 <https://github.com/ros2/rosidl/issues/809>`_)
* Contributors: Chris Lalancette

4.7.0 (2024-04-26)
------------------
* Fixed warnings - strict-prototypes (`#800 <https://github.com/ros2/rosidl/issues/800>`_)
* Contributors: Alejandro Hernández Cordero

4.6.0 (2024-04-16)
------------------
* Increased the cpplint timeout to 300 seconds (`#797 <https://github.com/ros2/rosidl/issues/797>`_)
* Contributors: Alejandro Hernández Cordero

4.5.2 (2024-03-27)
------------------
* Fixes for modern uncrustify. (`#793 <https://github.com/ros2/rosidl/issues/793>`_)
* Contributors: Chris Lalancette

4.5.1 (2024-02-07)
------------------

4.5.0 (2023-12-26)
------------------

4.4.2 (2023-11-06)
------------------
* Fix constant generation for C++ floats (`#772 <https://github.com/ros2/rosidl/issues/772>`_)
* Contributors: Chris Lalancette

4.4.1 (2023-10-04)
------------------

4.4.0 (2023-09-07)
------------------

4.3.1 (2023-08-21)
------------------
* Fix same named types overriding typesources (`#759 <https://github.com/ros2/rosidl/issues/759>`_)
* Contributors: Emerson Knapp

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
* Type Description Codegen and Typesupport  (rep2011) (`#727 <https://github.com/ros2/rosidl/issues/727>`_)
* Type hash in interface codegen (rep2011) (`#722 <https://github.com/ros2/rosidl/issues/722>`_)
* Contributors: Emerson Knapp

3.4.0 (2023-02-13)
------------------
* [service introspection] generate service_event messages (`#700 <https://github.com/ros2/rosidl/issues/700>`_)
  * add service event message
* [rolling] Update maintainers - 2022-11-07 (`#717 <https://github.com/ros2/rosidl/issues/717>`_)
* Contributors: Audrow Nash, Brian

3.3.1 (2022-11-02)
------------------

3.3.0 (2022-09-08)
------------------
* Move rosidl_generator_c/cpp tests to a separate package (`#701 <https://github.com/ros2/rosidl/issues/701>`_)
* Contributors: Jacob Perron
