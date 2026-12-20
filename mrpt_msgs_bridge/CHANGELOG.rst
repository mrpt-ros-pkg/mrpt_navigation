^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_msgs_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.10.1 (2026-12-20)
-------------------
* Build as a shared library, export its dependencies, find rclcpp, and install marker_msgs.hpp only if built (`#258 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/258>`_)
* package.xml: use the SPDX license identifier BSD-3-Clause
* Contributors: Jose Luis Blanco-Claraco

2.10.0 (2026-12-11)
-------------------
* Docs: package README, API docs and typo fixes (`#225 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/225>`_, `#227 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/227>`_)
* Contributors: Jose Luis Blanco-Claraco

2.9.0 (2026-11-14)
------------------

2.8.0 (2026-11-01)
------------------

2.7.0 (2026-10-29)
------------------

2.6.1 (2026-10-02)
------------------
* Declare the mrpt_graphs and Eigen dependencies (Fixes `#179 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/179>`_)
* Contributors: Jose Luis Blanco-Claraco

2.6.0 (2026-10-01)
------------------
* Merge pull request `#175 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/175>`_ from mrpt-ros-pkg/mrpt3
* Merge ros2 into mrpt3
* Merge pull request `#163 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/163>`_ from mrpt-ros-pkg/feature/ccache-support
* build: enable ccache in all packages when available
* Port to mrpt3: fix CNetworkOfPoses*_NA removal, CRobot2NavInterface API changes
* Port to MRPT 3.x: rename packages and targets
* Contributors: Jose Luis Blanco-Claraco

2.5.0 (2026-05-11)
------------------
* Merge pull request `#159 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/159>`_ from mrpt-ros-pkg/bump-cmake
  bump min req cmake version to 3.22
* bump min req cmake version to 3.22
* Contributors: Jose Luis Blanco-Claraco

2.4.0 (2026-04-19)
------------------

2.3.1 (2026-04-02)
------------------

2.3.0 (2025-10-26)
------------------

2.2.4 (2025-07-24)
------------------
* fix build against latest tf2
* Contributors: Jose Luis Blanco-Claraco

2.2.3 (2025-07-22)
------------------
* FIX: Build against recent tf2 versions
* Contributors: Jose Luis Blanco-Claraco

2.2.2 (2025-05-28)
------------------
* FIX: remove usage of obsolete ament_target_dependencies()
* Contributors: Jose Luis Blanco-Claraco

2.2.1 (2024-10-12)
------------------

2.2.0 (2024-09-25)
------------------
* fix missing linters; tune tutorial params
* Update URL entries in package.xml to each package proper documentation
* ament linters: manually enable just cmake and xml linters
* reformat clang-format with 100 column width
* Contributors: Jose Luis Blanco-Claraco

2.1.1 (2024-09-02)
------------------
* Remove temporary workaround in <depends> for buggy mrpt_libros_bridge package.xml
* Fix duplicated deps
* update dependencies
* Depend on new mrpt_lib packages (deprecate mrpt2)
* Contributors: Jose Luis Blanco-Claraco

* Remove temporary workaround in <depends> for buggy mrpt_libros_bridge package.xml
* Fix duplicated deps
* update dependencies
* Depend on new mrpt_lib packages (deprecate mrpt2)
* Contributors: Jose Luis Blanco-Claraco

2.1.0 (2024-08-08)
------------------
* Merge branch 'ros2' into wip/port-tps-astar
* Contributors: Jose Luis Blanco-Claraco

2.0.1 (2024-05-28)
------------------

2.0.0 (2024-05-28)
------------------
* Prepare demo launch files
* Port mrpt localization for ros2 and whole refactor
* Add ament linter for testing builds
* Make marker_msgs an optional dependency.
  Closes `#138 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/138>`_
* Unify and clarify license headers in all files
* ROS2 port: mrpt_msgs_bridge
* Contributors: Jose Luis Blanco-Claraco, SRai22

1.0.3 (2022-06-25)
------------------
* Fix CMake script error due to last commit typo
* Contributors: Jose Luis Blanco Claraco

1.0.2 (2022-06-25)
------------------
* Fix wrong destination for mrpt_msgs_bridge headers
* Contributors: Jose Luis Blanco Claraco

1.0.1 (2022-06-24)
------------------
* New package mrpt_msgs_bridge
* Contributors: Jose Luis Blanco-Claraco
