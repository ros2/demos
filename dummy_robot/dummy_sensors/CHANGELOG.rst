^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package dummy_sensors
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.38.2 (2026-12-09)
-------------------

0.38.1 (2026-10-23)
-------------------
* Use the SPDX identifier Apache-2.0 in license declarations (`#809 <https://github.com/ros2/demos//issues/809>`_)
* granular rclcpp/rclcpp.hpp and include what you use (`#806 <https://github.com/ros2/demos//issues/806>`_)
* Use std::endian (`#783 <https://github.com/ros2/demos//issues/783>`_)
* Contributors: Alejandro Hernández Cordero, Maurice Alexander Purnawan, Michael Carroll

0.38.0 (2026-05-07)
-------------------

0.37.7 (2026-03-24)
-------------------
* Use new ROSIDL aggregate CMake target (`#781 <https://github.com/ros2/demos//issues/781>`_)
* Contributors: Emerson Knapp

0.37.6 (2026-02-16)
-------------------

0.37.5 (2026-01-09)
-------------------

0.37.4 (2025-11-12)
-------------------

0.37.3 (2025-09-17)
-------------------
* get rid of deprecated rclcpp::spin_some(). (`#734 <https://github.com/ros2/demos/issues/734>`_)
* Contributors: Tomoya Fujita

0.37.2 (2025-07-29)
-------------------

0.37.1 (2025-06-23)
-------------------

0.37.0 (2025-04-25)
-------------------

0.36.0 (2025-04-25)
-------------------
* Uniform CMAKE min VERSION (`#714 <https://github.com/ros2/demos/issues/714>`_)
  demo_nodes_cpp/CMakeLists.txt require cmake min version 3.12 other modules cmake 3.5.
  It is proposed to standardize with version 3.12.
  This also fixes cmake <3.10 deprecation warnings
* Use target_link_libraries instead of ament_target_dependencies (`#707 <https://github.com/ros2/demos/issues/707>`_)
* Contributors: Shane Loretz, mosfet80

0.35.1 (2024-11-20)
-------------------

0.35.0 (2024-10-03)
-------------------

0.34.2 (2024-07-29)
-------------------

0.34.1 (2024-06-17)
-------------------
* Update dummy_sensors readme to echo the correct topic (`#675 <https://github.com/ros2/demos/issues/675>`_)
* Contributors: jmackay2

0.34.0 (2024-04-26)
-------------------

0.33.2 (2024-03-28)
-------------------
* Update maintainer list in package.xml files (`#665 <https://github.com/ros2/demos/issues/665>`_)
* Contributors: Michael Jeronimo

0.33.1 (2024-02-07)
-------------------

0.33.0 (2024-01-24)
-------------------

0.32.1 (2023-12-26)
-------------------

0.32.0 (2023-11-06)
-------------------

0.31.1 (2023-09-07)
-------------------

0.31.0 (2023-08-21)
-------------------

0.30.1 (2023-07-11)
-------------------

0.30.0 (2023-06-12)
-------------------

0.29.0 (2023-06-07)
-------------------

0.28.1 (2023-05-11)
-------------------
* Fix unstable LaserScan status for rviz2 (`#614 <https://github.com/ros2/demos/issues/614>`_)
* Contributors: Chen Lihui

0.28.0 (2023-04-27)
-------------------

0.27.0 (2023-04-13)
-------------------

0.26.0 (2023-04-11)
-------------------

0.25.0 (2023-03-01)
-------------------

0.24.1 (2023-02-24)
-------------------

0.24.0 (2023-02-14)
-------------------
* Added README.md for dummy_sensors (`#573 <https://github.com/ros2/demos/issues/573>`_)
* Update the demos to C++17. (`#594 <https://github.com/ros2/demos/issues/594>`_)
* [rolling] Update maintainers - 2022-11-07 (`#589 <https://github.com/ros2/demos/issues/589>`_)
* Contributors: Audrow Nash, Chris Lalancette, Gary Bey

0.23.0 (2022-11-02)
-------------------

0.22.0 (2022-09-13)
-------------------

0.21.0 (2022-04-29)
-------------------

0.20.1 (2022-04-08)
-------------------

0.20.0 (2022-03-01)
-------------------

0.19.0 (2022-01-14)
-------------------

0.18.0 (2021-12-17)
-------------------
* Update maintainers to Audrow Nash and Michael Jeronimo (`#543 <https://github.com/ros2/demos/issues/543>`_)
* Contributors: Audrow Nash

0.17.0 (2021-10-18)
-------------------

0.16.0 (2021-08-11)
-------------------

0.15.0 (2021-05-14)
-------------------

0.14.2 (2021-04-26)
-------------------

0.14.1 (2021-04-19)
-------------------

0.14.0 (2021-04-06)
-------------------

0.13.0 (2021-03-25)
-------------------

0.12.1 (2021-03-18)
-------------------

0.12.0 (2021-01-25)
-------------------

0.11.0 (2020-12-10)
-------------------
* Update the package.xml files with the latest Open Robotics maintainers (`#466 <https://github.com/ros2/demos/issues/466>`_)
* Contributors: Michael Jeronimo

0.10.1 (2020-09-21)
-------------------

0.10.0 (2020-06-17)
-------------------

0.9.3 (2020-06-01)
------------------

0.9.2 (2020-05-26)
------------------

0.9.1 (2020-05-12)
------------------

0.9.0 (2020-04-30)
------------------

0.8.4 (2019-11-19)
------------------

0.8.3 (2019-11-11)
------------------

0.8.2 (2019-11-08)
------------------

0.8.1 (2019-10-23)
------------------

0.8.0 (2019-09-26)
------------------

0.7.6 (2019-05-30)
------------------
* Fix memory leak in the dummy robot examples. (`#361 <https://github.com/ros2/demos/issues/361>`_)
* Contributors: Chris Lalancette

0.7.5 (2019-05-29)
------------------

0.7.4 (2019-05-20)
------------------

0.7.3 (2019-05-10)
------------------

0.7.2 (2019-05-08)
------------------
* changes to avoid deprecated API's (`#332 <https://github.com/ros2/demos/issues/332>`_)
* Corrected publish calls with shared_ptr signature (`#327 <https://github.com/ros2/demos/issues/327>`_)
* Contributors: William Woodall, ivanpauno

0.7.1 (2019-04-26)
------------------

0.7.0 (2019-04-14)
------------------

0.6.2 (2019-01-15)
------------------

0.6.1 (2018-12-13)
------------------

0.6.0 (2018-12-07)
------------------
* Added semicolons to all RCLCPP and RCUTILS macros. (`#278 <https://github.com/ros2/demos/issues/278>`_)
* Contributors: Chris Lalancette

0.5.1 (2018-06-28)
------------------

0.5.0 (2018-06-27)
------------------
