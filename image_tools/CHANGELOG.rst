^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package image_tools
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.38.2 (2026-12-09)
-------------------

0.38.1 (2026-10-23)
-------------------
* Delete old-style ament_export_libraries() call in image_tools (`#813 <https://github.com/ros2/demos//issues/813>`_)
* Use the SPDX identifier Apache-2.0 in license declarations (`#809 <https://github.com/ros2/demos//issues/809>`_)
* granular rclcpp/rclcpp.hpp and include what you use (`#806 <https://github.com/ros2/demos//issues/806>`_)
* Use std::endian (`#783 <https://github.com/ros2/demos//issues/783>`_)
* Contributors: Alejandro Hernández Cordero, Francois Gonothi Toure, Maurice Alexander Purnawan, Michael Carroll

0.38.0 (2026-05-07)
-------------------
* Update showimage.cpp removing extra std::cerr outputs (`#785 <https://github.com/ros2/demos/issues/785>`_)
* Contributors: jmackay2

0.37.7 (2026-03-24)
-------------------
* Use new ROSIDL aggregate CMake target (`#781 <https://github.com/ros2/demos//issues/781>`_)
* Don't use `libopencv-dev` for exec (`#760 <https://github.com/ros2/demos//issues/760>`_)
* Contributors: Emerson Knapp, Michael Carlstrom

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
* Use EnableRmwIsolation in launch tests (`#724 <https://github.com/ros2/demos/issues/724>`_)
* Contributors: Scott K Logan

0.37.0 (2025-04-25)
-------------------

0.36.0 (2025-04-25)
-------------------
* Uniform CMAKE min VERSION (`#714 <https://github.com/ros2/demos/issues/714>`_)
* Lint image_tools/CMakeLists.txt (`#712 <https://github.com/ros2/demos/issues/712>`_)
* Set envars to run tests with rmw_zenoh_cpp with multicast discovery (`#711 <https://github.com/ros2/demos/issues/711>`_)
* Contributors: Alejandro Hernández Cordero, mosfet80, yadunund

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
* A few uncrustify fixes for 0.78. (`#667 <https://github.com/ros2/demos/issues/667>`_)
* Update maintainer list in package.xml files (`#665 <https://github.com/ros2/demos/issues/665>`_)
* Contributors: Chris Lalancette, Michael Jeronimo

0.33.1 (2024-02-07)
-------------------

0.33.0 (2024-01-24)
-------------------
* Migrate std::bind calls to lambda expressions (`#659 <https://github.com/ros2/demos/issues/659>`_)
* Contributors: Felipe Gomes de Melo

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
* Added README.md for image_tools - [Clean] (`#596 <https://github.com/ros2/demos/issues/596>`_)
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
* Install includes to include/${PROJECT_NAME} (`#548 <https://github.com/ros2/demos/issues/548>`_)
* Contributors: Shane Loretz

0.19.0 (2022-01-14)
-------------------
* Fix include order and relative paths for cpplint (`#551 <https://github.com/ros2/demos/issues/551>`_)
* Reduce the number of OpenCV libraries image_tools links against. (`#549 <https://github.com/ros2/demos/issues/549>`_)
* Adds copy constructor and assignment operator to ROSCvMatContainer (`#546 <https://github.com/ros2/demos/issues/546>`_)
* Contributors: Chris Lalancette, Gonzo, Jacob Perron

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
* ambigulity: unknown type name 'nullptr_t' (`#528 <https://github.com/ros2/demos/issues/528>`_)
* Add type masquerading demos (`#482 <https://github.com/ros2/demos/issues/482>`_)
* Contributors: Audrow Nash, William Woodall, xwnb

0.15.0 (2021-05-14)
-------------------
* Add support for visualizing yuv422 (`#499 <https://github.com/ros2/demos/issues/499>`_)
* Contributors: joshua-qnx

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
* Initialize time stamp for published image messages (`#475 <https://github.com/ros2/demos/issues/475>`_)
* Update the package.xml files with the latest Open Robotics maintainers (`#466 <https://github.com/ros2/demos/issues/466>`_)
* Added more parameters for camera topic examples (`#465 <https://github.com/ros2/demos/issues/465>`_)
* Contributors: Jacob Perron, Michael Jeronimo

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
* Replace deprecated launch_ros usage (`#437 <https://github.com/ros2/demos/issues/437>`_)
* Fix frame_id  (`#433 <https://github.com/ros2/demos/issues/433>`_)
* Update launch_ros action usage (`#431 <https://github.com/ros2/demos/issues/431>`_)
* code style only: wrap after open parenthesis if not in one line (`#429 <https://github.com/ros2/demos/issues/429>`_)
* Contributors: Dirk Thomas, Gonzo, Jacob Perron

0.8.4 (2019-11-19)
------------------

0.8.3 (2019-11-11)
------------------
* image_tools should start with reliable policy (`#411 <https://github.com/ros2/demos/issues/411>`_)
* Contributors: Shane Loretz

0.8.2 (2019-11-08)
------------------

0.8.1 (2019-10-23)
------------------
* Fix burguer mode parameter typo in help text (`#406 <https://github.com/ros2/demos/issues/406>`_)
* Replace ready_fn with ReadyToTest action (`#404 <https://github.com/ros2/demos/issues/404>`_)
* [image_tools] Use ROS parameters instead of regular CLI arguments (`#398 <https://github.com/ros2/demos/issues/398>`_)
* Contributors: Brian Marchi, Jacob Perron, Peter Baughman

0.8.0 (2019-09-26)
------------------
* Adding visibility macros to demos (`#381 <https://github.com/ros2/demos/issues/381>`_)
* Demos using composition (`#375 <https://github.com/ros2/demos/issues/375>`_)
* Contributors: Siddharth Kucheria

0.7.6 (2019-05-30)
------------------

0.7.5 (2019-05-29)
------------------
* Remove debugging prints from showimage. (`#358 <https://github.com/ros2/demos/issues/358>`_)
* Contributors: Chris Lalancette

0.7.4 (2019-05-20)
------------------

0.7.3 (2019-05-10)
------------------

0.7.2 (2019-05-08)
------------------
* changes to avoid deprecated API's (`#332 <https://github.com/ros2/demos/issues/332>`_)
* Corrected publish calls with shared_ptr signature (`#327 <https://github.com/ros2/demos/issues/327>`_)
* Migrate launch tests to new launch_testing features & API (`#318 <https://github.com/ros2/demos/issues/318>`_)
* Contributors: Michel Hidalgo, William Woodall, ivanpauno

0.7.1 (2019-04-26)
------------------
* Removed support for OpenCV 2. (`#322 <https://github.com/ros2/demos/issues/322>`_)
* Contributors: Jacob Perron

0.7.0 (2019-04-14)
------------------
* Added launch along with launch_testing as test dependencies. (`#313 <https://github.com/ros2/demos/issues/313>`_)
* Contributors: Michel Hidalgo

0.6.2 (2019-01-15)
------------------
* Updated to support OpenCV 2, 3 and 4 (`#307 <https://github.com/ros2/demos/issues/307>`_)
* Updated for OpenCV v4.0 compatibility (`#306 <https://github.com/ros2/demos/issues/306>`_)
* Updated to show freq parameter on help only when necessary (`#296 <https://github.com/ros2/demos/issues/296>`_)
* Contributors: Gonzo, Jacob Perron

0.6.1 (2018-12-13)
------------------

0.6.0 (2018-12-07)
------------------
* Updated to prevent frame going out of scope when converting RGB -> BGR (`#288 <https://github.com/ros2/demos/issues/288>`_)
* Added semicolons to all RCLCPP and RCUTILS macros. (`#278 <https://github.com/ros2/demos/issues/278>`_)
* Updated to keep only the last sample in the image tools by default. (`#238 <https://github.com/ros2/demos/issues/238>`_)
* Contributors: Chris Lalancette, sgvandijk

0.5.1 (2018-06-28)
------------------

0.5.0 (2018-06-27)
------------------
* Fixed linting errors in ``burger.cpp`` (`#260 <https://github.com/ros2/demos/issues/260>`_)
  * Signed-off-by: Chris Lalancette <clalancette@openrobotics.org>
* Fixed a bug that occurred when the resolution was less than the bugger. (`#258 <https://github.com/ros2/demos/issues/258>`_)
* Updated launch files to account for the "old launch" getting renamespaced as ``launch`` -> ``launch.legacy``. (`#239 <https://github.com/ros2/demos/issues/239>`_)
* Contributors: Chris Lalancette, Dirk Thomas, William Woodall
