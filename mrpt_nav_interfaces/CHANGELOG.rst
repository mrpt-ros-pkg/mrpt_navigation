^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_nav_interfaces
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.10.1 (2026-12-20)
-------------------
* package.xml: use the SPDX license identifier BSD-3-Clause
* Contributors: Jose Luis Blanco-Claraco

2.10.0 (2026-12-11)
-------------------
* Docs: package README (`#225 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/225>`_)
* Contributors: Jose Luis Blanco-Claraco

2.9.0 (2026-11-14)
------------------
* New NavigateWaypoints action, with wait_if_blocked to stop and wait at obstacles instead of detouring.
* NavigationStatus: new total_waypoints and reached_waypoints fields.
* Contributors: Jose Luis Blanco-Claraco

2.8.0 (2026-11-01)
------------------

2.7.0 (2026-10-29)
------------------
* Planner: navigation status stream, HUD markers and richer action feedback
* Goal manager follow-ups: status with goal id, stricter new-path checks, rewiring guard, costmap refresh
* mrpt_nav_interfaces: ReferencePath message; optional details in NavigationFeedback
* mrpt_tps_astar_planner: plan requests can ignore obstacles inside given polygons
* Contributors: Jose Luis Blanco-Claraco

2.6.1 (2026-10-02)
------------------

2.6.0 (2026-10-01)
------------------
* Merge ros2 into mrpt3
* Merge pull request `#163 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/163>`_ from mrpt-ros-pkg/feature/ccache-support
* build: enable ccache in all packages when available
* Contributors: Jose Luis Blanco-Claraco

2.5.0 (2026-05-11)
------------------
* fix: rollback min cmake version for local builds in Humble with modern cmake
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

2.2.3 (2025-07-22)
------------------

2.2.2 (2025-05-28)
------------------

2.2.1 (2024-10-12)
------------------

2.2.0 (2024-09-25)
------------------
* Merge pull request `#149 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/149>`_ from mrpt-ros-pkg/feature/utm-coordinates
  Support UTM global coordinates for geo-referenciated maps
* Add new msg GeoreferencingMetadata.msg
* Update URL entries in package.xml to each package proper documentation
* Contributors: Jose Luis Blanco-Claraco

2.1.1 (2024-09-02)
------------------

2.1.0 (2024-08-08)
------------------
* Add two new service definitions: MakePlanTo, MakePlanFromTo
* Merge branch 'ros2' into wip/port-tps-astar
* Contributors: Jose Luis Blanco-Claraco

2.0.1 (2024-05-28)
------------------
* fix missing <depend> on action_msgs (should fix build on Humble)
* Contributors: Jose Luis Blanco-Claraco

2.0.0 (2024-05-28)
------------------
* Define map_server services
* Add new package mrpt_nav_interfaces with action and msg defintions for navigation
* Contributors: Jose Luis Blanco-Claraco
