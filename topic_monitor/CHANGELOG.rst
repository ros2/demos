^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package topic_monitor
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.38.2 (2026-12-09)
-------------------
* Handle ExternalShutdownException. (`#828 <https://github.com/ros2/demos/issues/828>`_)
  Catch ExternalShutdownException (and KeyboardInterrupt) in the
  topic_monitor scripts so that they exit cleanly on SIGINT/SIGTERM
  instead of printing a traceback.
  In data_publisher, only install the rclpy SIGTERM handler, so that
  SIGINT becomes a plain KeyboardInterrupt while the context is still
  valid.  That lets us publish the final -1 "offline" message outside
  of the exception handler, from the same place as the --end-after
  path, without racing against the context being shut down.
  While we are in here, switch data_publisher to the rclpy.init()
  context manager so the context is always shut down on exit.
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* Contributors: Chris Lalancette

0.38.1 (2026-10-23)
-------------------
* Use the SPDX identifier Apache-2.0 in license declarations (`#809 <https://github.com/ros2/demos//issues/809>`_)
* add python3-matplotlib in exec_depend. (`#804 <https://github.com/ros2/demos//issues/804>`_)
* topic_monitor: Fix mypy failure on missing/untyped matplotlib (`#794 <https://github.com/ros2/demos//issues/794>`_)
* Contributors: Michael Carroll, Tomoya Fujita

0.38.0 (2026-05-07)
-------------------
* Fixed topic monitor demos (`#791 <https://github.com/ros2/demos/issues/791>`_)
* Contributors: Alejandro Hernández Cordero

0.37.7 (2026-03-24)
-------------------
* Add mypy config (`#776 <https://github.com/ros2/demos//issues/776>`_)
* Contributors: Dan Mascarenhas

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
* Update README.md (`#718 <https://github.com/ros2/demos/issues/718>`_) (`#719 <https://github.com/ros2/demos/issues/719>`_)
* Contributors: mergify[bot]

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
* fix readme for topic_monitor. (`#630 <https://github.com/ros2/demos/issues/630>`_)
* Contributors: Tomoya Fujita

0.28.1 (2023-05-11)
-------------------

0.28.0 (2023-04-27)
-------------------

0.27.0 (2023-04-13)
-------------------

0.26.0 (2023-04-11)
-------------------
* update launch file name format to match documentation (`#588 <https://github.com/ros2/demos/issues/588>`_)
* Contributors: Patrick Wspanialy

0.25.0 (2023-03-01)
-------------------

0.24.1 (2023-02-24)
-------------------

0.24.0 (2023-02-14)
-------------------
* [rolling] Update maintainers - 2022-11-07 (`#589 <https://github.com/ros2/demos/issues/589>`_)
* Contributors: Audrow Nash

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
* Small cleanups to the topic monitor. (`#517 <https://github.com/ros2/demos/issues/517>`_)
* Contributors: Chris Lalancette

0.15.0 (2021-05-14)
-------------------
* Fix topic_monitor for high publication rate (`#461 <https://github.com/ros2/demos/issues/461>`_)
* Use is_alive for threads. (`#510 <https://github.com/ros2/demos/issues/510>`_)
* Contributors: Chris Lalancette, Elias De Coninck

0.14.2 (2021-04-26)
-------------------

0.14.1 (2021-04-19)
-------------------
* Use underscores instead of dashes in setup.cfg (`#502 <https://github.com/ros2/demos/issues/502>`_)
* Contributors: Ivan Santiago Paunovic

0.14.0 (2021-04-06)
-------------------
* Change index.ros.org -> docs.ros.org. (`#496 <https://github.com/ros2/demos/issues/496>`_)
* Contributors: Chris Lalancette

0.13.0 (2021-03-25)
-------------------

0.12.1 (2021-03-18)
-------------------

0.12.0 (2021-01-25)
-------------------

0.11.0 (2020-12-10)
-------------------
* Update deprecated qos policy value names (`#468 <https://github.com/ros2/demos/issues/468>`_)
* Update the package.xml files with the latest Open Robotics maintainers (`#466 <https://github.com/ros2/demos/issues/466>`_)
* Contributors: Ivan Santiago Paunovic, Michael Jeronimo

0.10.1 (2020-09-21)
-------------------

0.10.0 (2020-06-17)
-------------------

0.9.3 (2020-06-01)
------------------

0.9.2 (2020-05-26)
------------------
* Use consistent quotes in help messages (`#447 <https://github.com/ros2/demos/issues/447>`_)
* Contributors: Dirk Thomas

0.9.1 (2020-05-12)
------------------

0.9.0 (2020-04-30)
------------------
* more verbose test_flake8 error messages (same as `ros2/launch_ros#135 <https://github.com/ros2/launch_ros/issues/135>`_)
* Contributors: Dirk Thomas

0.8.4 (2019-11-19)
------------------

0.8.3 (2019-11-11)
------------------

0.8.2 (2019-11-08)
------------------

0.8.1 (2019-10-23)
------------------
* Update setup.py versions
* Contributors: Jacob Perron

0.8.0 (2019-09-26)
------------------

0.7.6 (2019-05-30)
------------------

0.7.5 (2019-05-29)
------------------

0.7.4 (2019-05-20)
------------------
* Fix deprecation warnings (`#334 <https://github.com/ros2/demos/issues/334>`_)
* Update expected type name in topic monitor (`#335 <https://github.com/ros2/demos/issues/335>`_)
* Contributors: Jacob Perron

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

0.6.1 (2018-12-13)
------------------
* Fixed typo and broken links (`#298 <https://github.com/ros2/demos/issues/298>`_)
  Mention tkinter package since it is required and not included by default on bionic
* Contributors: Shane Loretz

0.6.0 (2018-12-07)
------------------
* Updated package maintainer for logging_demo and topic_monitor (`#285 <https://github.com/ros2/demos/issues/285>`_)
* Fix lint warning from invalid escape sequences (`#280 <https://github.com/ros2/demos/issues/280>`_)
* Contributors: Jacob Perron, Scott K Logan

0.5.1 (2018-06-28)
------------------

0.5.0 (2018-06-27)
------------------
* Updated the launch files for the topic monitor to use the new-style of launch. (`#246 <https://github.com/ros2/demos/issues/246>`_)
* Updated launch files to account for the "old launch" getting renamespaced as ``launch`` -> ``launch.legacy``. (`#239 <https://github.com/ros2/demos/issues/239>`_)
* Contributors: Dirk Thomas, Mikael Arguedas, William Woodall, dhood
