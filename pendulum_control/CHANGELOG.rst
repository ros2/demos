^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package pendulum_control
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.38.2 (2026-12-09)
-------------------
* pendulum_control: fix the flaky teleop test and the negative latency (`#827 <https://github.com/ros2/demos/issues/827>`_)
  * pendulum_control: make the teleop setpoint delivery reliable
  test_pendulum_teleop is flaky: pendulum_demo sometimes never receives
  the setpoint that pendulum_teleop publishes.
  The setpoint subscription of pendulum_demo was best effort and
  transient local.  Fast DDS and Cyclone DDS do not send the messages
  published before the match to a best effort subscription, even a
  transient local one, so the message was only received if discovery
  completed during the 500ms that pendulum_teleop slept before
  publishing.
  Make the setpoint subscription reliable, so that it does receive the
  last published message.
  In pendulum_teleop, replace the fixed sleeps with what they were
  waiting for: wait for a subscription to be discovered before
  publishing, and for the message to be acknowledged before exiting.
  Exit with an error if either does not happen within 10 seconds.  Also
  drop the executor, which had nothing to do.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
  * pendulum_control: handle the executor sleep being interrupted
  clock_nanosleep returns early with EINTR when a signal is delivered,
  which happens with SIGINT on shutdown.  The iteration was then recorded
  with a negative latency, which showed up as a negative minimum in the
  statistics and was cast to an unsigned value in the RttestResults
  message.
  When the sleep is interrupted, stop spinning if rclcpp is shutting
  down, and resume the sleep until the deadline otherwise.
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
  ---------
  Co-authored-by: Claude Fable 5.2 <noreply@anthropic.com>
* pendulum_control: remove the dependencies on rttest and tlsf_cpp (`#824 <https://github.com/ros2/demos/issues/824>`_)
  Move the small part of rttest that the demo uses into the package:
  * RttExecutor now runs the fixed-period loop itself: it sleeps until an
  absolute deadline, measures the wakeup latency and the pagefaults on
  the executor thread, and accumulates the statistics incrementally, so
  nothing is allocated while spinning.
  * memory_lock.hpp provides lock_and_prefault_dynamic(), adapted from
  rttest.
  * pendulum_demo parses -i <iterations> itself (the only option the
  tests and README use) and calls sched_setscheduler directly.
  tlsf_cpp was only included; the TLSF allocator has not been wired in
  since the AllocatorMemoryStrategy was removed, so drop it.
  Also remove the prefault call on the physics thread (rttest returned
  early there, since that thread never registered with it), unused
  rttest includes in the teleop and logger, and the out-of-date malloc
  section of the README. The final summary is now titled
  "Real-time statistics".
  The FastRTPS launch tests were skipped because the TLSF memory strategy
  needed custom allocator support; with that gone they pass, so run them.
  Replace the directory-wide include_directories() with
  target_include_directories() on pendulum_demo, the only target that
  uses the package headers.
  Drop the per-RMW working directory for the pendulum test; it existed
  only because rttest used to write a .csv file into the cwd, and the
  test no longer writes any files.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Chris Lalancette

0.38.1 (2026-10-23)
-------------------
* Use the SPDX identifier Apache-2.0 in license declarations (`#809 <https://github.com/ros2/demos//issues/809>`_)
* granular rclcpp/rclcpp.hpp and include what you use (`#806 <https://github.com/ros2/demos//issues/806>`_)
* Use std::endian (`#783 <https://github.com/ros2/demos//issues/783>`_)
* Contributors: Alejandro Hernández Cordero, Maurice Alexander Purnawan, Michael Carroll

0.38.0 (2026-05-07)
-------------------
* Removed AllocatorMemoryStrategy (`#784 <https://github.com/ros2/demos/issues/784>`_)
* Contributors: Janosch Machowinski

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
* Update subscription callback signatures (`#754 <https://github.com/ros2/demos/issues/754>`_)
* Contributors: mini-1235

0.37.3 (2025-09-17)
-------------------
* get rid of deprecated rclcpp::spin_some(). (`#734 <https://github.com/ros2/demos/issues/734>`_)
* Contributors: Tomoya Fujita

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
* Set envars to run tests with rmw_zenoh_cpp with multicast discovery (`#711 <https://github.com/ros2/demos/issues/711>`_)
* Use target_link_libraries instead of ament_target_dependencies (`#707 <https://github.com/ros2/demos/issues/707>`_)
* Contributors: Alejandro Hernández Cordero, Shane Loretz, mosfet80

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
* [pendulum_control Install targets to project lib (`#624 <https://github.com/ros2/demos/issues/624>`_)
* Contributors: Yadu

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

0.19.0 (2022-01-14)
-------------------
* Fix include order and relative paths for cpplint (`#551 <https://github.com/ros2/demos/issues/551>`_)
* Contributors: Jacob Perron

0.18.0 (2021-12-17)
-------------------
* Remove the malloc_hook from the pendulum_demo. (`#544 <https://github.com/ros2/demos/issues/544>`_)
* Update maintainers to Audrow Nash and Michael Jeronimo (`#543 <https://github.com/ros2/demos/issues/543>`_)
* Additional fixes for documentation in demos. (`#538 <https://github.com/ros2/demos/issues/538>`_)
* Fix documentation for pendulum_control. (`#537 <https://github.com/ros2/demos/issues/537>`_)
* Contributors: Audrow Nash, Chris Lalancette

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
* Replace rmw_connext_cpp with rmw_connextdds (`#489 <https://github.com/ros2/demos/issues/489>`_)
* Contributors: Andrea Sorbini

0.12.1 (2021-03-18)
-------------------

0.12.0 (2021-01-25)
-------------------
* Remove ineffective log output (`#450 <https://github.com/ros2/demos/issues/450>`_) (`#477 <https://github.com/ros2/demos/issues/477>`_)
* Contributors: y-okumura-isp

0.11.0 (2020-12-10)
-------------------
* Update the package.xml files with the latest Open Robotics maintainers (`#466 <https://github.com/ros2/demos/issues/466>`_)
* Contributors: Michael Jeronimo

0.10.1 (2020-09-21)
-------------------
* Remove deprecated warning (`#459 <https://github.com/ros2/demos/issues/459>`_)
* Contributors: Anas Abou Allaban

0.10.0 (2020-06-17)
-------------------
* Follow API/file name changes (`ros2/realtime_support#94 <https://github.com/ros2/realtime_support/issues/94>`_) (`#451 <https://github.com/ros2/demos/issues/451>`_)
* Contributors: y-okumura-isp

0.9.3 (2020-06-01)
------------------

0.9.2 (2020-05-26)
------------------

0.9.1 (2020-05-12)
------------------

0.9.0 (2020-04-30)
------------------
* avoid new deprecations (`#442 <https://github.com/ros2/demos/issues/442>`_)
* fix CMake warning about using uninitialized variables (`#439 <https://github.com/ros2/demos/issues/439>`_)
* Fix pendulum_control tests to use stdout stream. (`#430 <https://github.com/ros2/demos/issues/430>`_)
* code style only: wrap after open parenthesis if not in one line (`#429 <https://github.com/ros2/demos/issues/429>`_)
* Contributors: Chris Lalancette, Dirk Thomas, William Woodall

0.8.4 (2019-11-19)
------------------

0.8.3 (2019-11-11)
------------------

0.8.2 (2019-11-08)
------------------

0.8.1 (2019-10-23)
------------------
* Replace ready_fn with ReadyToTest action (`#404 <https://github.com/ros2/demos/issues/404>`_)
* Contributors: Peter Baughman

0.8.0 (2019-09-26)
------------------
* Fixes to pendulum_control demo (`#385 <https://github.com/ros2/demos/issues/385>`_)
    * Add asserts to ensure that the latency is never negative
    * Switch last_sample to int64_t to match new rttest interface
    * Allow any number of spaces
    * Make sure to expect the extra newline for the pendulum_demo
    * Only publish statistics if they are available.
    * Remove some unused functions from rtt_executor.hpp
* Fix armhf build warnings (`#372 <https://github.com/ros2/demos/issues/372>`_)
* Contributors: Chris Lalancette, Prajakta Gokhale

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
* changes to avoid deprecated API's (`#332 <https://github.com/ros2/demos/issues/332>`_)
* Corrected publish calls with shared_ptr signature (`#327 <https://github.com/ros2/demos/issues/327>`_)
* Migrate launch tests to new launch_testing features & API (`#318 <https://github.com/ros2/demos/issues/318>`_)
* Contributors: Michel Hidalgo, William Woodall, ivanpauno

0.7.1 (2019-04-26)
------------------

0.7.0 (2019-04-14)
------------------
* Removed unused lambda capture. (`#315 <https://github.com/ros2/demos/issues/315>`_)
* Added launch along with launch_testing as test dependencies. (`#313 <https://github.com/ros2/demos/issues/313>`_)
* Dropped legacy launch API usage. (`#311 <https://github.com/ros2/demos/issues/311>`_)
* Contributors: Emerson Knapp, Michel Hidalgo

0.6.2 (2019-01-15)
------------------

0.6.1 (2018-12-13)
------------------

0.6.0 (2018-12-07)
------------------
* Updated package maintainer. (`#286 <https://github.com/ros2/demos/issues/286>`_)
* Updated to match rmw_fastrtps_dynamic_cpp (`#271 <https://github.com/ros2/demos/issues/271>`_)
* Fixed spacing to comply with uncrusity 0.67 (`#267 <https://github.com/ros2/demos/issues/267>`_)
* Fixed no return code for main() in several files (`#266 <https://github.com/ros2/demos/issues/266>`_)
* Contributors: Dirk Thomas, Michael Carroll, Mikael Arguedas, testkit

0.5.1 (2018-06-28)
------------------
* make Mikael Arguedas the maintainer (`#263 <https://github.com/ros2/demos/issues/263>`_)
* Contributors: Mikael Arguedas

0.5.0 (2018-06-27)
------------------
* Updated launch files to account for the "old launch" getting renamespaced as ``launch`` -> ``launch.legacy``. (`#239 <https://github.com/ros2/demos/issues/239>`_)
* Fixed the pendulum's inertia in the physic model. (`#220 <https://github.com/ros2/demos/issues/220>`_)
* Contributors: Dirk Thomas, Thomas de Candia, William Woodall, dhood
