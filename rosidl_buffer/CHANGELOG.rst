^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rosidl_buffer
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

5.2.4 (2026-12-23)
------------------
* Add C helpers that report rosidl::Buffer errors by return code (`#1045 <https://github.com/ros2/rosidl/issues/1045>`_) (`#1046 <https://github.com/ros2/rosidl/issues/1046>`_)
  (cherry picked from commit 401026a3174dd52f18f85552cc6532ab8b808091)
  Co-authored-by: Yuankun Zhu <113960800+yuanknv@users.noreply.github.com>
* Contributors: mergify[bot]

5.2.3 (2026-12-04)
------------------
* rosidl_buffer: fix buffer CPU check failing across shared libs with libc++ (backport `#1030 <https://github.com/ros2/rosidl//issues/1030>`_) (`#1041 <https://github.com/ros2/rosidl//issues/1041>`_)
* Contributors: mergify[bot]

5.2.2 (2026-11-03)
------------------
* Remove tests in rosidl_buffer for unconventional cases (`#969 <https://github.com/ros2/rosidl/issues/969>`_) (`#1020 <https://github.com/ros2/rosidl/issues/1020>`_)
* Avoid warnings from use of default constructed iterators (`#966 <https://github.com/ros2/rosidl/issues/966>`_) (`#967 <https://github.com/ros2/rosidl/issues/967>`_)
* Contributors: mergify[bot]

5.2.1 (2026-06-05)
------------------

5.2.0 (2026-04-24)
------------------
* Add missing std::vector compatible APIs to rosidl::Buffer (`#959 <https://github.com/ros2/rosidl/issues/959>`_)
* Contributors: CY Chen

5.1.5 (2026-04-24)
------------------

5.1.4 (2026-04-09)
------------------
* Bump rosidl_buffer min CMake version (`#956 <https://github.com/ros2/rosidl/issues/956>`_)
* Update rosidl cpp path to emit rosidl::Buffer for uint8[] type (`#942 <https://github.com/ros2/rosidl/issues/942>`_)
* Add cstdint include to c_helpers.cpp (`#953 <https://github.com/ros2/rosidl/issues/953>`_)
* Add rosidl_buffer and rosidl_buffer_backend for native Buffer type support (`#941 <https://github.com/ros2/rosidl/issues/941>`_)
* Contributors: CY Chen, Shane Loretz, mosfet80
