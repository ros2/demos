^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package lifecycle_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.37.11 (2026-12-09)
--------------------
* Add missing launch dependencies to lifecycle demos (`#821 <https://github.com/ros2/demos/issues/821>`_) (`#822 <https://github.com/ros2/demos/issues/822>`_)
  The lifecycle and lifecycle_py packages install launch files that
  import launch and launch_ros, but did not declare them as exec
  dependencies.
  The lifecycle_py launch file also runs the lifecycle_listener and
  lifecycle_service_client executables from the lifecycle package, which
  was only declared as a test dependency; make it an exec dependency.
  (cherry picked from commit 57b55c573f5ba4b092ab94efa0e459be73bd67f9)
  Co-authored-by: Chris Lalancette <clalancette@gmail.com>
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: mergify[bot]

0.37.10 (2026-10-23)
--------------------
* Run lifecycle_py/test with RMW isolation (`#798 <https://github.com/ros2/demos//issues/798>`_) (`#799 <https://github.com/ros2/demos//issues/799>`_)
* Contributors: mergify[bot]

0.37.9 (2026-07-06)
-------------------

0.37.8 (2026-04-14)
-------------------

* Add `ament_mypy` support and type hints to `lifecycle_py` (`#778 <https://github.com/ros2/demos/issues/778>`_)

* Contributors: Mohit Kumaresan

0.37.7 (2026-03-24)
-------------------
* Revert lifecycle_py accidental merge - ament_mypy (`#777 <https://github.com/ros2/demos//issues/777>`_)
* action_tutorials_py: add ament_mypy support (`#775 <https://github.com/ros2/demos//issues/775>`_)
* Contributors: mohit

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
* fix setuptools deprecations (`#733 <https://github.com/ros2/demos/issues/733>`_)
* Contributors: mosfet80

0.37.1 (2025-06-23)
-------------------

0.37.0 (2025-04-25)
-------------------

0.36.0 (2025-04-25)
-------------------

0.35.1 (2024-11-20)
-------------------
* Add test_xmllint.py to all of the ament_python packages. (`#704 <https://github.com/ros2/demos/issues/704>`_)
* Contributors: Chris Lalancette

0.35.0 (2024-10-03)
-------------------

0.34.2 (2024-07-29)
-------------------
* Change all of the demos to use the new rclpy context manager. (`#694 <https://github.com/ros2/demos/issues/694>`_)
* Contributors: Chris Lalancette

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
* Enable document generation using rosdoc2 (`#606 <https://github.com/ros2/demos/issues/606>`_)
* update launch file name format to match documentation (`#588 <https://github.com/ros2/demos/issues/588>`_)
* Contributors: Patrick Wspanialy, Yadu

0.25.0 (2023-03-01)
-------------------
* Cleanup lifecycle_py to conform to ROS 2 standards. (`#604 <https://github.com/ros2/demos/issues/604>`_)
* Contributors: Chris Lalancette

0.24.1 (2023-02-24)
-------------------

0.24.0 (2023-02-14)
-------------------
* [rolling] Update maintainers - 2022-11-07 (`#589 <https://github.com/ros2/demos/issues/589>`_)
* Contributors: Audrow Nash

0.23.0 (2022-11-02)
-------------------
* Install the launch file for lifecycle_py. (`#586 <https://github.com/ros2/demos/issues/586>`_)
* Contributors: Chris Lalancette

0.22.0 (2022-09-13)
-------------------

0.21.0 (2022-04-29)
-------------------

0.20.1 (2022-04-08)
-------------------

0.20.0 (2022-03-01)
-------------------
* Create changelog for lifecycle_py
* Contributors: Audrow Nash

0.19.0 (2022-01-14)
-------------------
* Add rclpy lifecycle demo (`#547 <https://github.com/ros2/demos/issues/547>`_)
* Contributors: Ivan Santiago Paunovic

0.18.0 (2021-12-17)
-------------------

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

0.7.5 (2019-05-29)
------------------

0.7.4 (2019-05-20)
------------------

0.7.3 (2019-05-10)
------------------

0.7.2 (2019-05-08)
------------------

0.7.1 (2019-04-26)
------------------

0.7.0 (2019-04-14)
------------------

0.6.2 (2019-01-15)
------------------

0.6.1 (2018-12-12)
------------------

0.6.0 (2018-12-07)
------------------

0.5.1 (2018-06-28)
------------------

0.5.0 (2018-06-27)
------------------

0.4.0 (2017-12-08)
------------------
