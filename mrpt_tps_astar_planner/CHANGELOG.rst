^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_tps_astar_planner_node
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.10.1 (2026-12-20)
-------------------
* Include the tf2_ros .hpp headers (the .h ones are deprecated, removed in Rolling) (`#250 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/250>`_)
* package.xml: use the SPDX license identifier BSD-3-Clause
* Contributors: Jose Luis Blanco-Claraco

2.10.0 (2026-12-11)
-------------------
* The last waypoint of a sequence with ignore_heading is planned as a position (free final heading); such a goal is blocked only if the footprint fits at no heading (`#230 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/230>`_)
* Remove mrpt_path_planning compatibility gates: requires mrpt_path_planning >= 2.1.0 (`#247 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/247>`_)
* Contributors: Jose Luis Blanco-Claraco

2.9.0 (2026-11-14)
------------------
* New NavigateWaypoints action (~/navigate_waypoints): a waypoint sequence handled as a single goal, switching to the next waypoint shortly before reaching the current one, so the robot does not stop on the way.
* NavigateWaypoints wait_if_blocked: stop and wait at obstacles blocking the path (or at a waypoint in collision) instead of detouring.
* Ignore robot speed estimates above the PTG max speed (e.g. localization jumps).
* Fix: an empty obstacle source no longer terminates the planner node.
* Relative default follower status topics (resolved in the planner namespace), and warn once if no follower status arrives.
* README: how to cite the TPS-A* planner paper.
* Contributors: Jose Luis Blanco-Claraco

2.8.0 (2026-11-01)
------------------

2.7.0 (2026-10-29)
------------------
* Adapt to mrpt_path_planning 2.x (NavEngine removed); nodes are now composable.
* Anytime and continuous planning of navigation goals with a goal manager: re-rooting, path validation against new obstacles, replanning on follower failures or blocked paths until no progress (no_progress_timeout), memory of blocking obstacles, starting from the predicted pose of moving robots.
* Navigation status stream, HUD markers and richer action feedback/results.
* PTG lookup tables built in background; services and action offered once ready, topic goals queued meanwhile.
* New parameters: turning_cost_factor, max_computation_time, anytime_max_partial_length, reverse motion cost; plan requests can ignore obstacles inside polygons.
* Reject goals whose footprint hits an obstacle; transform PoseStamped goals into the map frame.
* Costmap publishing: from the goal manager, latched for late subscribers, skipped without subscribers.
* Differential-drive demos with rotations in place (DiffDrive_Spin PTG); robot footprint topic.
* Contributors: Jose Luis Blanco-Claraco

2.6.1 (2026-10-02)
------------------

2.6.0 (2026-10-01)
------------------
* Merge pull request `#176 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/176>`_ from mrpt-ros-pkg/docs/tps-astar-planner-params
* Enable backward motion in the default PTG set
* mrpt_tps_astar_planner: document the weighted-A* and Reeds-Shepp planner options
* Merge pull request `#175 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/175>`_ from mrpt-ros-pkg/mrpt3
* Merge ros2 into mrpt3
* Declare missing MRPT 3.x package.xml dependencies
* mrpt_tps_astar_planner: link the split-off mrpt_path_planning_viz lib
* mrpt_tps_astar_planner: link against the actual mpp::mrpt_path_planning target
* Merge pull request `#174 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/174>`_ from mrpt-ros-pkg/fix/astar-planner-mpp-compat
* fix(tps_astar_planner): properly SFINAE-guard windowTitle and ptgStepIndex
* fix: sfinae to set window title on mrpt_path_planning newer versions
* tps_astar_planner: fix clang-format violation blocking CI
* tps_astar_planner_node: densify solution path before GUI render, titled window
* update to use new mpp lib structure
* Merge pull request `#169 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/169>`_ from mrpt-ros-pkg/feat/astar-footprint-aware-costmap
* feat(tps_astar_planner): footprint-aware clearance costmap (back-compatible)
* Merge pull request `#168 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/168>`_ from mrpt-ros-pkg/fix/tps-astar-concurrent-planning-race
* fix(tps_astar_planner): serialize planning to avoid concurrent PTG corruption
* Merge pull request `#163 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/163>`_ from mrpt-ros-pkg/feature/ccache-support
* build: enable ccache in all packages when available
* Port to mrpt3: fix yaml API, mrpt::opengl→viz, CImage, asCvMatRef
* Port to MRPT 3.x: rename packages and targets
* Contributors: Jose Luis Blanco-Claraco

2.5.0 (2026-05-11)
------------------
* Merge pull request `#161 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/161>`_ from mrpt-ros-pkg/fix-threads
  Fix threads
* fix: safer multithreading access
* Merge pull request `#159 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/159>`_ from mrpt-ros-pkg/bump-cmake
  bump min req cmake version to 3.22
* bump min req cmake version to 3.22
* fix: remove deadcode on debug 3D window
* Contributors: Jose Luis Blanco-Claraco

2.4.0 (2026-04-19)
------------------
* Merge pull request `#158 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/158>`_ from mrpt-ros-pkg/feat/parallel-planner
  Implement parallel A* planner; misc bug and style fixes
* Fix QoS type usage
* astar planner: made reentrant for serving multiple service calls in multithread
* Improve readme
* fix(tps_astar_planner): fix crashes, null deref, and minor log bugs
  - Replace ASSERT\_(robot_pose_ok) with graceful error+return in both
  callback_goal and srv_make_plan_to, so a temporary TF outage does not
  abort the node or throw inside a service callback.
  - Add null guards before using e.grid_obstacles / e.obstacle_points in
  do_path_plan() and init_3d_debug() — both can be nullptr if the
  respective topic callback has not fired yet.
  - Call init_3d_debug() from do_path_plan() when gui_mrpt\_ is true, so
  the 3D window is actually opened (was dead code).
  - Protect pub_costmaps\_ resize and lazy publisher creation with
  pub_costmaps_cs\_ mutex.
  - Fix copy-paste error: srv_make_plan_from_to catch block logged wrong
  function name.
  - Fix log format string: "topic_wp_seq_pub%s" -> "topic_wp_seq_pub: %s".
  - Launch file: lowercase 'false' for problem_world_bbox_ignore_obstacles
  and astar_skip_refine boolean args (was Python-cased 'False').
* Contributors: Jose Luis Blanco-Claraco

2.3.1 (2026-04-02)
------------------

2.3.0 (2025-10-26)
------------------

2.2.4 (2025-07-24)
------------------

2.2.3 (2025-07-22)
------------------
* FIX: Build against recent tf2 versions
* Contributors: Jose Luis Blanco-Claraco

2.2.2 (2025-05-28)
------------------
* FIX: remove usage of obsolete ament_target_dependencies()
* Merge pull request `#156 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/156>`_ from r-aguilera/ros2
  mrpt_tps_astar_planner_node: improves on obstacle points update
* astar_planner: limit excessive obstacle points ...
  logging
* astar_planner: prevent node from shutting down ...
  on missing tf info
* astar planner node: it will always return the best found path, even if success==false
* Merge pull request `#155 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/155>`_ from r-aguilera/ros2
  Fix MakePlanFromTo srv using robot pose as start
* Fix MakePlanFromTo srv using robot pose as start
* Contributors: Jose Luis Blanco-Claraco, Raúl Aguilera

2.2.1 (2024-10-12)
------------------
* Update demo for astar
* Publish costmaps to ROS for visualization too apart of the custom MRPT GUI
* Improve astar navigation demo
* astar planner: add refine() step and parameter to optionally disable it
* astar node: add two more launch args: problem_world_bbox_margin and problem_world_bbox_ignore_obstacles
* astar params: add more comments and tune for speed
* PTGs .ini: Add docs on how to enable backward motions
* Contributors: Jose Luis Blanco-Claraco

2.2.0 (2024-09-25)
------------------
* fix missing linters; tune tutorial params
* Update URL entries in package.xml to each package proper documentation
* ament linters: manually enable just cmake and xml linters
* Add roslog INFO traces to measure time spent initializing PTGs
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
* Merge pull request `#147 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/147>`_ from r-aguilera/ros2
  mrpt_tps_astar_planner_node tf data availability
* added max duration to wait for tf data
* Merge pull request `#146 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/146>`_ from r-aguilera/ros2
  parameterized astar plan waypoints fields
* Merge pull request `#145 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/145>`_ from mrpt-ros-pkg/ros2_astar
  add WaypointSequence missing header
* Implement two services for making navigation plans; code clean up; delete "replan" topic
* FIX: transform point cloud observations
* add frame_id params
* reset planner obstacles between path plans
* Add param to create subscribers with map-like QoS
* Enable multiple obstacle sources (grids and points)
* delete old ros1 files
* Merge pull request `#144 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/144>`_ from mrpt-ros-pkg/wip/port-tps-astar
  Port TPS A* planner to ROS2
* Contributors: Jose Luis Blanco-Claraco, Raúl Aguilera, SRai22

