^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mrpt_trajectory_follower
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.10.1 (2026-12-20)
-------------------
* Include the tf2_ros .hpp headers (the .h ones are deprecated, removed in Rolling) (`#250 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/250>`_)
* package.xml: use the SPDX license identifier BSD-3-Clause
* Contributors: Jose Luis Blanco-Claraco

2.10.0 (2026-12-11)
-------------------
* Remove mrpt_path_planning compatibility gates: requires mrpt_path_planning >= 2.1.0 (`#247 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/247>`_)
* Tests: one MVSim server port per simulation test; collision poses reported (`#234 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/234>`_)
* Docs: package README (`#225 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/225>`_)
* Contributors: Jose Luis Blanco-Claraco

2.9.0 (2026-11-14)
------------------
* Integration test: stale obstacle data stop the robot, which drives on once the data are back.
* Contributors: Jose Luis Blanco-Claraco

2.8.0 (2026-11-01)
------------------
* Aisle maneuvers test: relax the cross-track bound to 0.25 m for loaded CI runners (`#213 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/213>`_)
* Contributors: Jose Luis Blanco-Claraco

2.7.0 (2026-10-29)
------------------
* Stop when off path, collision guard (slowing down to its limit in advance), speed limit, replanning support.
* Follow ReferencePath updates from the planner; never resume a path once its goal is reached.
* Report and hold Blocked when the robot does not move although commanded to.
* Fresh robot pose, ROS-clock control loop, parallel obstacle processing.
* Optional geometry_msgs/TwistStamped output (cmd_vel_stamped); composable node.
* Integration tests for aisle maneuvers and blocked robots in mvsim.
* Contributors: Jose Luis Blanco-Claraco

2.6.1 (2026-10-02)
------------------

2.6.0 (2026-10-01)
------------------
* Merge pull request `#175 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/175>`_ from mrpt-ros-pkg/mrpt3
* Merge ros2 into mrpt3
* trajectory_follower: update sample config comments for the vehicle-centered control-pose filter
* trajectory_follower: document tight anchor_max_ang_divergence for jittery localization
* mrpt_trajectory_follower: document new TrajectoryFollower params
* trajectory_follower: wire follower_debug_trace param to logger verbosity
* add new upstream params
* follower params: switch to curvature-adaptive lookahead knobs
* Merge pull request `#172 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/172>`_ from mrpt-ros-pkg/fix/follower-cmd-vel-idle-silence
* trajectory_follower: only publish cmd_vel while actively driving
* update to use new mpp lib structure
* fix: mpp follow lib header reorganization
* Merge pull request `#171 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/171>`_ from mrpt-ros-pkg/feat/follower-arrival-radius
* feat(trajectory_follower): expose arrival_radius param
* Merge pull request `#170 <https://github.com/mrpt-ros-pkg/mrpt_navigation/issues/170>`_ from mrpt-ros-pkg/feat/trajectory-follower-node
* fix cmake linter and tolerances
* fix(trajectory_follower): address code review
* build(trajectory_follower): guard node on mpp::TrajectoryFollower header
* feat(trajectory_follower): 3D-lidar obstacle conditioning, path dedup
* feat(trajectory_follower): new node wrapping mpp::TrajectoryFollower
* Contributors: Jose Luis Blanco-Claraco
