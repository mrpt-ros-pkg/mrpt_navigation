^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_pointcloud_pipeline
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.10.1 (2026-12-20)
-------------------
* Include the tf2_ros .hpp headers (the .h ones are deprecated, removed in Rolling) (`#250 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/250>`_)
* package.xml: use the SPDX license identifier BSD-3-Clause
* Contributors: Jose Luis Blanco-Claraco

2.10.0 (2026-12-11)
-------------------
* Docs: package README (`#225 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/225>`_)
* Contributors: Jose Luis Blanco-Claraco

2.9.0 (2026-11-14)
------------------
* New observations are processed and published from their own callback, instead of waiting for the next publish_period timer; new republish_unchanged parameter (default true, as before).
* New max_input_age parameter: publish nothing while some input topic stalls, so a sensor that stopped is not hidden by fresh data from the others. Robust to out-of-order stamps and clock resets.
* Contributors: Jose Luis Blanco-Claraco

2.8.0 (2026-11-01)
------------------
* Optional confirmation of output points by independent observations (confirm_radius), and no rebuild of the local map from unchanged observations (`#212 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/212>`_)
* Contributors: Jose Luis Blanco-Claraco

2.7.0 (2026-10-29)
------------------
* Place each observation with the robot pose at its timestamp (tf_max_wait), dropping those whose pose never arrives; merge each observation once.
* Optional memory of obstacles in the sensors blind zone (only those seen in several scans, never the robot itself).
* Subscribe to sensors with SensorDataQoS.
* Contributors: Jose Luis Blanco-Claraco

2.6.1 (2026-10-02)
------------------

2.6.0 (2026-10-01)
------------------
* Merge pull request `#175 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/175>`_ from mrpt-ros-pkg/mrpt3
* Merge ros2 into mrpt3
* Merge pull request `#163 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/163>`_ from mrpt-ros-pkg/feature/ccache-support
* build: enable ccache in all packages when available
* Apply clang-format-14 to all sources
* Port to MRPT 3.x: rename packages and targets
* docs: update mrpt docs URI
* Contributors: Jose Luis Blanco-Claraco

2.5.0 (2026-05-11)
------------------
* Merge pull request `#161 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/161>`_ from mrpt-ros-pkg/fix-threads
  Fix threads
* fix: safer multithreading access
* Merge pull request `#159 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/159>`_ from mrpt-ros-pkg/bump-cmake
  bump min req cmake version to 3.22
* bump min req cmake version to 3.22
* Contributors: Jose Luis Blanco-Claraco

2.4.0 (2026-04-19)
------------------
* Merge pull request `#158 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/158>`_ from mrpt-ros-pkg/feat/parallel-planner
  Implement parallel A* planner; misc bug and style fixes
* fix(pointcloud_pipeline): declare use_composable launch arg with default 'false'
  pointcloud_pipeline.launch.py consumed LaunchConfiguration('use_composable')
  without declaring it, causing InvalidConditionExpressionError when launched
  directly. Same bug as the one fixed in mrpt_pf_localization.
  Also added a description to container_name arg.
  Co-Authored-By: Claude Sonnet 4.6 <noreply@anthropic.com>
* clang-format
* Contributors: Jose Luis Blanco-Claraco

2.3.1 (2026-04-02)
------------------

2.3.0 (2025-10-26)
------------------

2.2.4 (2025-07-24)
------------------

2.2.3 (2025-07-22)
------------------

2.2.2 (2025-05-28)
------------------
* FIX: remove usage of obsolete ament_target_dependencies()
* Merge pull request `#153 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/153>`_ from dppp415/ros2
  Composable Nodes
* Some fixes and demo
* Copyright
* Deleted duplicated code
* Nodes mrpt_pointcloud_pipeline y mrpt_pf_localization are now composables
* Contributors: Jose Luis Blanco-Claraco, dppp415

2.2.1 (2024-10-12)
------------------

2.2.0 (2024-09-25)
------------------
* Update URL entries in package.xml to each package proper documentation
* ament linters: manually enable just cmake and xml linters
* reformat clang-format with 100 column width
* Contributors: Jose Luis Blanco-Claraco

2.1.1 (2024-09-02)
------------------
* Remove temporary workaround in <depends> for buggy mrpt_libros_bridge package.xml
* update dependencies
* Depend on new mrpt_lib packages (deprecate mrpt2)
* Contributors: Jose Luis Blanco-Claraco

* Remove temporary workaround in <depends> for buggy mrpt_libros_bridge package.xml
* update dependencies
* Depend on new mrpt_lib packages (deprecate mrpt2)
* Contributors: Jose Luis Blanco-Claraco

2.1.0 (2024-08-08)
------------------
* Merge branch 'ros2' into wip/port-tps-astar
* Merge branch 'ros2' into wip/port-tps-astar
* Contributors: Jose Luis Blanco-Claraco

2.0.1 (2024-05-28)
------------------

2.0.0 (2024-05-28)
------------------
* use namespaces for launch files
* Use just one pipeline generator+filter definition file
* split filtering into per-observation and final pipelines
* generic launch for pipeline
* Renamed pkg mrpt_local_obstacles: mrpt_pointcloud_pipeline to reflect new capabilities
* Contributors: Jose Luis Blanco-Claraco

1.0.3 (2022-06-25)
------------------

1.0.2 (2022-06-25)
------------------

1.0.1 (2022-06-24)
------------------
* Ported to tf2 and mrpt::ros1bridge
* Contributors: Jose Luis Blanco Claraco

1.0.0 (2022-04-30)
------------------
* Update URLs to https
* Update build dep to mrpt2
* Fix build against mrpt2
* Contributors: Jose Luis Blanco Claraco, Jose Luis Blanco-Claraco, Jose-Luis Blanco

0.1.26 (2019-10-05)
-------------------

0.1.25 (2019-10-04)
-------------------

0.1.24 (2019-04-12)
-------------------
* Fix build against MRPT 1.9.9
* Contributors: Julian Lopez Velasquez

0.1.23 (2018-06-14)
-------------------

0.1.22 (2018-05-22)
-------------------
* fix all catkin_lint errors
* Contributors: Jose Luis Blanco-Claraco

0.1.21 (2018-04-27)
-------------------
* Upgrade version 0.1.20 (`#99 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/99>`_)
* fix build against mrpt 2.0
* partial fix build w mrpt 2.0
* optimized build (-O3)
* fix build errors against mrpt 1.5.5
* Fix travis (`#94 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/94>`_)
  * add dep stereo_msgs
  * fix minor warnigngs and errors
* Merge branch 'master' of github.com:tuw-robotics/mrpt_navigation
* Merge branch 'master' into master
* CMake finds MRPT >=1.5 in ROS master branch
* Merge branch 'master' into compat-mrpt-1.5
* CMake finds MRPT >=1.9
* avoid Eigen warnings with GCC-7
* Removed unnecessry MRPT_VERSION checks
* Fixes for clang format
* Adapted CMakeLists to new mrpt
* Ported to a new version of MRPT
* Contributors: Borys Tymchenko, Hunter Laux, Jose Luis Blanco Claraco, Jose Luis Blanco-Claraco, Markus Bader

0.1.20 (2018-04-26)
-------------------
* fix build against mrpt 2.0
* partial fix build w mrpt 2.0
* optimized build (-O3)
* fix build errors against mrpt 1.5.5
* Fix travis (`#94 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/94>`_)
  * add dep stereo_msgs
  * add dep stereo_msgs
  * fix minor warnigngs and errors
* Merge branch 'master' of github.com:tuw-robotics/mrpt_navigation
* Merge branch 'master' into master
* CMake finds MRPT >=1.5 in ROS master branch
* Merge branch 'master' into compat-mrpt-1.5
* CMake finds MRPT >=1.9
* avoid Eigen warnings with GCC-7
* Removed unnecessry MRPT_VERSION checks
* Fixes for clang format
* Adapted CMakeLists to new mrpt
* Ported to a new version of MRPT
* Contributors: Borys Tymchenko, Jose Luis Blanco Claraco, Jose Luis Blanco-Claraco, Markus Bader

0.1.18 (2017-01-22)
-------------------

0.1.17 (2017-01-22)
-------------------
* make catkin_lint clean
* Remove all errors generated by catkin_lint and cleanup unused templates from CMakeLists.txt files
* Contributors: Jorge Santos, Jose Luis Blanco

0.1.16 (2016-12-13)
-------------------

0.1.15 (2016-11-06)
-------------------

0.1.14 (2016-09-12)
-------------------

0.1.13 (2016-09-03)
-------------------

0.1.12 (2016-09-03)
-------------------

0.1.11 (2016-08-21)
-------------------

0.1.10 (2016-08-05)
-------------------

0.1.9 (2016-08-05)
------------------

0.1.8 (2016-06-29)
------------------

0.1.7 (2016-06-20)
------------------

0.1.6 (2016-03-20)
------------------
* fix build with latest mrpt version
* Contributors: Jose Luis Blanco

0.1.5 (2015-04-29)
------------------
* mrpt_pointcloud_pipeline: Fix wrong report of number of scan sources
* Fix build against mrpt 1.3.0
* Contributors: Jose Luis Blanco

0.1.4 (2014-12-27)
------------------
* First working version of the package
* Contributors: Jose Luis Blanco

0.1.3 (2014-12-18 23:21)
------------------------

0.1.2 (2014-12-18 11:49)
------------------------

0.1.1 (2014-12-17)
------------------
