# AGENTS.md

Guidance for AI coding agents working in this repository.

## Repository overview

`mrpt_navigation` is a ROS 2 metapackage wrapping [MRPT](https://github.com/MRPT/mrpt/)
localization and navigation functionality. Active development happens on the
`ros2` branch (this branch); `ros1` is frozen, no further development. Package
list and responsibilities:

- **mrpt_map_server**: node that loads/publishes a static metric map (gridmap,
  MRPT map, or mp2p_icp map), not limited to occupancy grids like classic
  ROS 1 `map_server`.
- **mrpt_pf_localization**: particle-filter 2D self-localization node (like
  `amcl`, but supports multiple PF algorithms, multi-height gridmaps,
  range-only localization, etc).
- **mrpt_pointcloud_pipeline**: maintains a local obstacle map from recent
  sensor readings; supports point cloud filtering pipelines (volume/area
  filters, downsampling, 2D scan obstacle memory, etc). Optionally
  (`memory_layers`, `memory_region`) it keeps reporting obstacles that moved
  into a region the sensors can't see (e.g. close to a high-mounted lidar).
  With `confirm_radius`, output points are only published if the previous
  candidate points built from other observations had one that close (one-off
  artifacts are dropped; `confirm_max_age` must exceed `time_window` unless
  `one_observation_per_topic`). The local map is only rebuilt when the
  observations change: a new one with its robot pose already known is built
  and published right away from its own callback; the `publish_period` timer
  places those waiting for their pose and, unless `republish_unchanged` is
  false, republishes the last output.
  Each observation is placed with the robot pose at its timestamp (waiting
  up to `tf_max_wait` for it, then dropping the observation), and the local
  map is built relative to the pose of the latest observation (the published
  stamp).
  With `max_input_age`, nothing is published while some input topic that has
  published before has no observation that recent (a stalled sensor is not
  masked by fresh data from the others).
  All observations go through one map: `per_observation` pipelines must end
  with a `FilterDeleteLayer` of their own layers, or later observations merge
  their points again.
- **mrpt_reactivenav2d**: DEPRECATED. Pure reactive navigator for polygonal robots in 2D;
  use mrpt_trajectory_follower with the A* planner instead.
- **mrpt_tps_astar_planner**: SE(2)-lattice A* path planner based on PTG
  trajectories. Plan requests may list polygons where obstacle points are
  ignored (`ignore_obstacles_in`). `PoseStamped` goals (topic, `make_plan_to`)
  are transformed into `frame_id_map` with TF (`goal_frame.hpp`; empty
  `frame_id` = map frame, unknown frame = rejected).
  Goals from the topic or the `NavigateGoal` action, and waypoint sequences
  from `NavigateWaypoints` (one goal id, the target switches to the next
  waypoint before reaching the current one, without stopping), go to a goal
  manager thread (`goal_manager.cpp`): anytime partial paths, then continuous
  replanning re-rooting the search ahead of the robot, published as
  `ReferencePath` (committed part never changes); searches from a moving
  robot start ahead of it on its path (`start_lookahead_time`); goals in
  collision are rejected; blocked paths and failed searches are replanned
  until `no_progress_timeout` passes without getting closer to the goal
  (obstacles that blocked a path are remembered for a while). Waypoint
  goals with `wait_if_blocked` never replan around obstacles: the path is cut
  before them, the search paused, and the full path given back once clear
  (needs continuous planning; warned otherwise). Services stay one-shot.
  It publishes `~/navigation_status` and `~/navigation_markers` (see its
  README); topic goals received while the PTGs are being built are queued.
- **mrpt_route_planner**: routes along the roads of a route graph (nav2_route
  GeoJSON: directed edges, `lane_offset` metadata, edge ids and other fields
  ignored; nodes in any TF frame, or WGS84 lon/lat placed with a
  `GeoreferencingMetadata` datum), with A* (U-turn penalty), sent as lane
  waypoints to the planner's `NavigateWaypoints`; serves `~/navigate_goal`
  (`NavigateGoal`) and a goal topic (remap the planner's `/goal_pose`). Goals
  failing before reaching the planner do not replace the current route.
  `RouteGraph` is ROS-independent. Optional road alignment (`RoadAlignment`,
  Kalman filter) from road center points: TF `frame_id_map` -> `road_aligned`
  (predicted, rate limited), where routes and `~/roads` go.
- **mrpt_trajectory_follower**: node that accurately follows a reference
  pose+speed path (pure pursuit) with predictive safety, a last-resort
  collision guard on every command, run-time speed limit, and optional
  replanning on failure; wraps `mpp::TrajectoryFollower` and
  `mpp::CollisionGuard`. It takes the robot pose as the latest map->odom
  composed with the latest odometry (the localization arrives late), runs its
  control loop on the ROS clock, and processes obstacle clouds in their own
  callback group. `ReferencePath` updates for the same goal keep its motion
  state; partial paths end in `WaitingForPath`, and the planner (not the
  follower) replans them. Commands are `Twist`, or `TwistStamped` with
  `cmd_vel_stamped:=True` (e.g. Jazzy `twist_mux`/ros2_control setups).
- **mrpt_msgs_bridge**: C++ conversions between `mrpt_msgs` ROS messages and
  native MRPT classes.
- **mrpt_nav_interfaces**: msg/srv/action definitions shared by the other
  packages.
- **mrpt_tutorials**: launch/config files and example datasets/maps tying
  the other packages together (simulated `ackermann` and `diffdrive` robots).
  In mvsim demos, all nodes but mvsim run on its clock (`use_sim_time`).
  The `street` demo world/maps are generated by `maps/generate_street_maps.py`.
  `demo_astar_trajectory_follower_mvsim_3d` (`world:=greenhouse|warehouse`)
  uses mvsim's own world files, 3D LiDAR obstacles and ground-truth
  localization; its static maps (`maps/mvsim_*_obstacles.mm`) are built with
  `maps/generate_mvsim_obstacle_maps.sh` (`mvsim slice` + `txt2mm`).
  `demo_route_planner_mvsim_farmland` drives mvsim's farmland pickup to
  clicked goals along its roads (`mrpt_route_planner`, geodetic graph) on
  MOLA's map-less GNSS localization, in its leveled `enu` frame (no ground truth);
  `road_center_topic:=` (a camera road detector) enables the road alignment.
- **mrpt_navigation**: metapackage depending on all of the above; holds the
  end-to-end navigation tests in simulation (`mrpt_navigation/test/`), run
  with mvsim's ideal twist controllers; `MRPT_NAV_TEST_LOG` saves traces to
  plot with `plot_nav_traces.py`.

`mrpt_path_planning` APIs newer than the release shipped by every active ROS 2
distro (2.1.0 as of Dec 2026) must be used behind its `MPP_HAS_*` feature
macros; once every distro ships them, drop the gate.

The planner and follower are built as a `<pkg>_component` library (composable
node) plus a thin `<pkg>_node` executable; their launch files take
`use_composable` / `container_name` to load them into a container instead.

The PTG `.ini` file is the robot description (footprint, kinematics) shared by
the planner and the follower; pass the same file to both. Platform properties
(speed, accel, actuation lag, rotating in place at the goal) go in follower
parameter overrides. Differential-drive robots add a `DiffDrive_Spin` PTG
(rotations in place) at the follower `max_omega`, so plans assume the time
rotations take.

All packages follow REP-2003 for ROS 2 topic QoS.

## Code style rules

- Format with `clang-format-14`; run `bash scripts/formatter.sh` (or
  `--check`) from the repo root before committing. CI enforces this
  (`.github/workflows/check-clang-format.yml`).
- No one-line statement bodies: `if (foo) bar;` → always brace and put the
  body on its own line.
- One variable declaration per line (no `int a, b;`).
- No em/en dashes ("—") in code or comments; use plain alternatives.
- American English spelling.
- Use anonymous namespaces instead of `static` for internal linkage.
- Comments explaining a fix should state generic reasoning, not
  dataset/case-specific detail (e.g. not "fixes XXX failing on dataset YYY").
- Avoid unnecessary complexity; keep changes minimal and scoped.
- This repo uses the MRPT 3.x API and its split packages (`mrpt_maps`,
  `mrpt_viz`, `mrpt_path_planning_core`, ...), not MRPT 2.x.
- Don't sign commits/PRs as an AI, and don't reference internal plan/design
  document section numbers in commits, PRs, or code comments.

## Maintaining this file

- Keep it short and concise: it is a map of the repo (packages, architecture,
  conventions, build/CI/release workflow), not a changelog or design doc.
- Keep it up to date: when a change affects anything stated here (packages,
  dependencies, MRPT version, CI, tooling, conventions), update it in the
  same commit, and remove statements that are no longer true.
- Do not log individual bug fixes, feature histories, or per-change notes;
  git history and the generated `CHANGELOG.rst` files cover that.
- Prefer one terse line over a paragraph; link to package READMEs for
  details instead of duplicating them.

## Build & test

Standard colcon workspace build from the workspace root (not this package
root):

```bash
colcon build --symlink-install --packages-up-to mrpt_navigation
colcon test --packages-select <pkg>
colcon test-result --verbose
```

`colcon test --packages-select mrpt_navigation` runs headless end-to-end
navigation batteries and anytime/continuous/fast-robot replanning tests in
mvsim (several minutes). The demo_world2 moving box and the unused default
sensors of the diffdrive robot are disabled in tests
(`MRPT_TUTORIALS_DYNAMIC_OBSTACLES=false`,
`MRPT_TUTORIALS_DIFFDRIVE_DEFAULT_SENSORS=false`). Each mvsim test has its own
`MVSIM_SERVER_PORT` (set in CMake; honored by MVSim >= 1.6.0), as well as its
own ROS domain.
`colcon test --packages-select mrpt_trajectory_follower` drives a car-like
robot out of and back into narrow aisles in mvsim (`mrpt_trajectory_follower/test/`).

CI (`.github/workflows/build-ros.yml`) builds and tests against Humble and
Jazzy (stable + testing repos) on every push. Dependencies not yet released
with MRPT 3 support are built from source via `.github/ci-deps.repos`; only
this repository's packages are tested, one at a time (`--executor sequential`),
since simulation tests running at once on the runner become timing-dependent.

## Release process (maintainer only)

Releases are cut by the maintainer (Jose Luis Blanco-Claraco) using the
standard two-step ROS release flow. **Agents should not perform releases
unless explicitly asked to.**

1. **`catkin_prepare_release`** run from the repo root on the `ros2` branch:
   - Bumps `<version>` in every package's `package.xml` to the new version
     (all packages in this repo are versioned in lockstep).
   - Regenerates each package's `CHANGELOG.rst` from git log history since
     the last release tag (via `catkin_generate_changelog`), grouped by
     version with a `Contributors:` line.
   - Creates a commit (message = new version number, e.g. `2.5.0`) and an
     annotated git tag matching the version.
2. **`bloom-release mrpt_navigation --ros-distro <distro>`** (run once per
   supported ROS distro, e.g. `rolling`, `kilted`, `jazzy`, `humble`):
   - Pushes the release to the corresponding `*-release` repo
     (`ros2-gbp/mrpt_navigation-release`).
   - Opens a PR against `ros/rosdistro` bumping the version in
     `<distro>/distribution.yaml`. Once merged, the ROS buildfarm picks it up
     and produces binary `.deb` packages (tracked by the badges in
     `README.md`).

Pushing a version tag triggers `.github/workflows/github-release.yml`, which
checks it against `scripts/release.py check` and publishes a GitHub release
with notes taken from the `CHANGELOG.rst` entries (`scripts/release.py notes`).

Consequences for day-to-day work:
- Never hand-edit `<version>` in `package.xml` or `CHANGELOG.rst` - these are
  machine-generated at release time from git history.
- Git tags matching package versions (e.g. `2.5.0`) are release markers; don't
  create/move them manually.
- PR/commit titles matter: `catkin_generate_changelog` pulls merge commit
  titles and first-line commit messages verbatim into `CHANGELOG.rst`, so
  keep them descriptive and free of internal doc/section references.
- ABI: changing the layout of a public type (data members added, removed or reordered,
  virtual functions) or an exported signature of a library other packages link needs at least a
  minor version bump, never a patch release: packages built against the previous release would
  load the new library and silently corrupt memory.
