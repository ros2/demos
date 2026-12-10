^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package quality_of_service_demo_cpp
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.38.2 (2026-12-09)
-------------------

0.38.1 (2026-10-23)
-------------------
* Use the SPDX identifier Apache-2.0 in license declarations (`#809 <https://github.com/ros2/demos//issues/809>`_)
* Missing include (`#807 <https://github.com/ros2/demos//issues/807>`_)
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
* Switching to example_interfaces (`#674 <https://github.com/ros2/demos/issues/674>`_)
* Contributors: Lucas Wendland

0.37.5 (2026-01-09)
-------------------

0.37.4 (2025-11-12)
-------------------

0.37.3 (2025-09-17)
-------------------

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
* Contributors: mosfet80

0.35.1 (2024-11-20)
-------------------

0.35.0 (2024-10-03)
-------------------

0.34.2 (2024-07-29)
-------------------

0.34.1 (2024-06-17)
-------------------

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
* Explicit time conversion (`#657 <https://github.com/ros2/demos/issues/657>`_)
* Contributors: AiVerisimilitude

0.32.0 (2023-11-06)
-------------------

0.31.1 (2023-09-07)
-------------------

0.31.0 (2023-08-21)
-------------------
* Cleanup the interactive quality of service demos. (`#637 <https://github.com/ros2/demos/issues/637>`_)
* Contributors: Chris Lalancette

0.30.1 (2023-07-11)
-------------------

0.30.0 (2023-06-12)
-------------------

0.29.0 (2023-06-07)
-------------------
* More quality of service demo cleanup (`#632 <https://github.com/ros2/demos/issues/632>`_)
* Fix small typos in the incompatible_qos demos. (`#629 <https://github.com/ros2/demos/issues/629>`_)
* Contributors: Chris Lalancette

0.28.1 (2023-05-11)
-------------------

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
* Update the demos to C++17. (`#594 <https://github.com/ros2/demos/issues/594>`_)
* [rolling] Update maintainers - 2022-11-07 (`#589 <https://github.com/ros2/demos/issues/589>`_)
* Contributors: Audrow Nash, Chris Lalancette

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
* Install includes to include/${PROJECT_NAME} (`#548 <https://github.com/ros2/demos/issues/548>`_)
* Contributors: Shane Loretz

0.19.0 (2022-01-14)
-------------------
* Fix include order and relative paths for cpplint (`#551 <https://github.com/ros2/demos/issues/551>`_)
* Contributors: Jacob Perron

0.18.0 (2021-12-17)
-------------------
* Fixes for uncrustify 0.72 (`#545 <https://github.com/ros2/demos/issues/545>`_)
* Update maintainers to Audrow Nash and Michael Jeronimo (`#543 <https://github.com/ros2/demos/issues/543>`_)
* Additional fixes for documentation in demos. (`#538 <https://github.com/ros2/demos/issues/538>`_)
* Contributors: Audrow Nash, Chris Lalancette

0.17.0 (2021-10-18)
-------------------
* Fixing deprecated subscriber callback warnings (`#532 <https://github.com/ros2/demos/issues/532>`_)
* Contributors: Abrar Rahman Protyasha

0.16.0 (2021-08-11)
-------------------
* Initialize message correctly (`#522 <https://github.com/ros2/demos/issues/522>`_)
* Contributors: Ivan Santiago Paunovic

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
* Add demo of how to use qos overrides (`#474 <https://github.com/ros2/demos/issues/474>`_)
* Contributors: Ivan Santiago Paunovic

0.11.0 (2020-12-10)
-------------------
* Update the package.xml files with the latest Open Robotics maintainers (`#466 <https://github.com/ros2/demos/issues/466>`_)
* Contributors: Michael Jeronimo

0.10.1 (2020-09-21)
-------------------
* Update comments in quality_of_service_demo_cpp message_lost_talker and message_lost_listener (`#458 <https://github.com/ros2/demos/issues/458>`_)
* Add message lost status event demo using rclcpp (`#453 <https://github.com/ros2/demos/issues/453>`_)
* Contributors: Ivan Santiago Paunovic

0.10.0 (2020-06-17)
-------------------

0.9.3 (2020-06-01)
------------------

0.9.2 (2020-05-26)
------------------

0.9.1 (2020-05-12)
------------------
* Remove MANUAL_BY_NODE liveliness usage (`#444 <https://github.com/ros2/demos/issues/444>`_)
* Contributors: Ivan Santiago Paunovic

0.9.0 (2020-04-30)
------------------
* Demo to show the working of the incompatible_qos event callbacks. (`#416 <https://github.com/ros2/demos/issues/416>`_)
* code style only: wrap after open parenthesis if not in one line (`#429 <https://github.com/ros2/demos/issues/429>`_)
* Contributors: Dirk Thomas, Jaison Titus

0.8.4 (2019-11-19)
------------------

0.8.3 (2019-11-11)
------------------

0.8.2 (2019-11-08)
------------------

0.8.1 (2019-10-23)
------------------
* get_actual_qos() now returns a rclcpp::QoS (`#395 <https://github.com/ros2/demos/issues/395>`_)
* Contributors: William Woodall

0.8.0 (2019-09-26)
------------------
* Add interactive quality of service demos (`#371 <https://github.com/ros2/demos/issues/371>`_)
* Contributors: M. M

0.7.6 (2019-05-30)
------------------

0.7.5 (2019-05-29)
------------------
* Be explicit about reliability in Lifespan demo, to depend less on defaults (`#350 <https://github.com/ros2/demos/issues/350>`_)
* Contributors: Emerson Knapp

0.7.4 (2019-05-20)
------------------
* rclcpp QoS Demos (Liveliness, Lifespan, Deadline) (`#320 <https://github.com/ros2/demos/issues/320>`_ and `#338 <https://github.com/ros2/demos/issues/338>`_)
* Contributors: Emerson Knapp
