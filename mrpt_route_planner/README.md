# mrpt_route_planner

Drives a robot to goals **along the roads of a route graph**: on each goal, it
finds the shortest route along the roads (A\*), in the lane of each road, and
sends it as a waypoint sequence to the `NavigateWaypoints` action of
[mrpt_tps_astar_planner](../mrpt_tps_astar_planner), which plans the kinematic
maneuvers between waypoints (e.g. turning around), followed by
[mrpt_trajectory_follower](../mrpt_trajectory_follower).

Demo: `ros2 launch mrpt_tutorials demo_route_planner_mvsim_farmland.launch.py`
(a pickup on the farm roads of the mvsim farmland world, localized by MOLA with a
low-cost GNSS; pick goals in RViz or Foxglove on `/goal_pose`).

## Route graph

A GeoJSON file in the format of
[nav2_route](https://github.com/ros-navigation/navigation2/tree/main/nav2_route),
so graphs can be shared with it:

- Nodes: `Point` features, with a unique integer `id` and optionally the
  `frame` of their coordinates (default: `frame_id_map`; all nodes must be in
  the same frame), which can be:
  - Any TF frame (as in nav2_route), e.g. `map` or `utm`. The graph is placed in
    `frame_id_map` with the latest transform between both, as a planar one: both
    frames must share the vertical (e.g. be leveled).
  - `wgs84`: geodetic coordinates, `[longitude, latitude]` (or with the height)
    in degrees, the order of standard GeoJSON (RFC 7946), e.g. from
    OpenStreetMap. They are converted to the ENU frame (`frame_id_enu`) at the
    datum of the geo-reference on `topic_georef_sub`
    (`mrpt_nav_interfaces/GeoreferencingMetadata`, as published by MOLA or
    `mrpt_map_server`), and placed in `frame_id_map` with TF; until then, or
    while it is reported not valid, goals fail (`planning_error`).
- Edges: features with the integer `startid` and `endid` of their nodes (and an
  integer `id`, not used: repeated ones are accepted, with a warning). Edges
  are directed: a two-way road has one in each direction. Optional `metadata`:
  - `lane_offset` [m]: center of the lane to drive along the edge, to the
    right of the travel direction (0: on the edge line; negative: to its
    left, e.g. for left-hand traffic). Default: parameter `default_lane_offset`.

Other nav2_route fields are ignored: `cost` (edge costs are their lengths),
`metadata` such as `speed_limit`, `operations`, `overridable`, and the edge
geometry (edges are straight between their nodes).

Routes start at the closest point to the robot on the largest connected part of
the graph (preferring the road it is aligned with among those up to
`start_snap_window` farther, in their direction for one-way roads) and end at
the closest point to the goal; the goal orientation is ignored. Turning back
(at the start, along the way, or after passing the goal) costs `uturn_penalty`
meters, so routes keep going ahead (e.g. around a block) unless turning around
is shorter by more than that.

## Node: mrpt_route_planner_node

Also available as the composable node `mrpt_route_planner::RoutePlannerNode`.
Launch file: `launch/route_planner.launch.py` (also with `use_sim_time`, and
`use_composable` and `container_name` to load it into a container).

### Parameters

| Name | Default | Description |
|---|---|---|
| `graph_file` | (required) | Route graph file. |
| `frame_id_map` | `map` | Frame of the planner, where routes are sent. Goals are transformed with TF into the frame of the routes (at their stamp, or with the latest transform); an empty goal frame is this one. |
| `frame_id_robot` | `base_link` | Robot frame (the planner one). Its TF gives the robot pose and speed. |
| `planner_action` | `/mrpt_tps_astar_planner_node/navigate_waypoints` | `NavigateWaypoints` action server that drives the routes. |
| `topic_goal_sub` | `/goal_pose` | Goals (`PoseStamped`) to drive to along the roads (empty: none). |
| `topic_georef_sub` | `/state_estimator/geo_ref_metadata` | Geo-reference (datum) for `wgs84` graphs. |
| `frame_id_enu` | `enu` | TF frame of the ENU coordinates at that datum. |
| `default_lane_offset` | 0.0 | Lane offset of edges without `lane_offset` metadata [m]. |
| `uturn_penalty` | 50.0 | Cost of turning back, as extra route length [m]. |
| `start_snap_window` | 3.0 | Routes start on the road most aligned with the robot heading among those up to this farther than the closest one [m] (0: the closest one). |
| `max_distance_to_roads` | 30.0 | Goals (`invalid_goal`) or robot poses (`no_path`) farther than this from the roads fail [m]. |
| `lane_smoothing_length` | 7.0 | Length of the moving average that rounds the lane corners [m] (0: none). The route ends are kept. |
| `waypoint_spacing` | 8.0 | Distance between waypoints along the lane [m]. |
| `mid_waypoints_allowed_distance` | 3.0 | Allowed distance to reach (or skip) intermediate waypoints [m]. |
| `final_waypoint_allowed_distance` | 1.5 | Allowed distance to reach the goal [m]. |
| `start_lookahead_time` | 3.0 | The first waypoint is this far ahead (in time) of a moving robot [s], as the planner starts from there. |
| `wait_if_blocked` | false | Sent with the routes to the planner: if true, it waits for obstacles on the route to go away instead of driving around them. It needs the planner with `continuous_planning` (otherwise it does not check the path while driving, and warns). |
| `robot_pose_max_age` | 1.0 | Goals fail (`no_robot_pose`) if the robot pose from TF is older than this [s] (0: no check; static transforms are never old). |
| `topic_road_center_sub` | (empty) | Points of the road center line (`PointStamped`), for the road alignment (empty: none). |
| `frame_id_road_aligned` | `road_aligned` | TF frame published with the road alignment, where routes are then sent. |
| `road_center_sigma` | 0.5 | Error of the road center points, across the road [m]. |
| `road_center_max_offset` | 3.0 | Road center points further than this from where they should be, seen from the lane being driven, are ignored (it is not on that road) [m]. |
| `road_alignment_sigma` | 3.0 | Typical localization error: the road alignment without observations [m]. |
| `road_alignment_time_constant` | 60.0 | Correlation time of the localization error [s]. |
| `road_alignment_max_rate` | 0.5 | Maximum speed of the changes of the published road alignment [m/s] (0: no limit). |

Distances and times must be positive (`uturn_penalty`, `start_snap_window`,
`lane_smoothing_length`, `start_lookahead_time`, `robot_pose_max_age` and
`road_alignment_max_rate` may be 0): otherwise the node throws on start.

Waypoints have free headings (the planner makes them face the next one), can be
skipped (but the last one), and the robot stops at the last one.

Both this node and `mrpt_tps_astar_planner` subscribe to `/goal_pose` by
default: remap the goal topic of the planner (e.g. the demo uses
`/goal_pose_offroad` for goals straight to the planner, not along the roads).

### Road alignment

A localization with a few meters of error (e.g. a low-cost GNSS) drives the robot
off its lane, or off the road. With `topic_road_center_sub`, points of the road
center line seen by a sensor (e.g. from a camera road detector), the node
estimates the planar offset of the localization relative to the route graph: a
Kalman filter on a bounded, time-correlated offset (first order Gauss-Markov:
`road_alignment_sigma`, `road_alignment_time_constant`), where each point (one
per meter driven, after driving forward and straight for 3 m, along a road
within 30 deg of the robot heading) tells, and only corrects, the offset across
its road. Points too far away (e.g. at junctions, or a wrong detection) are
rejected. It is published as the TF `frame_id_map` -> `frame_id_road_aligned`
(predicted to the current time, and rate limited by `road_alignment_max_rate`):
in that frame the robot pose is corrected and the graph keeps its coordinates.
Routes are then sent in it, so the planner and the trajectory follower must work
in that frame, and goals are transformed into it (a goal picked on the roads, as
drawn on `~/roads`, lands on that road). Its status is logged every 30 s while points arrive.

The road center points:

- are `geometry_msgs/PointStamped`, in any frame with TF to `frame_id_map` at
  their stamp (or the latest TF, if it is up to 0.2 s older);
- are a point of the center line of the road being driven, near the vehicle
  (e.g. under it, or a few meters ahead), not of the lane;
- are received with the sensor data QoS (best effort).

### Topics and actions

- Subscribes: `topic_goal_sub` (`geometry_msgs/PoseStamped`), for `wgs84`
  graphs `topic_georef_sub` (`mrpt_nav_interfaces/GeoreferencingMetadata`), and
  for the road alignment `topic_road_center_sub` (`geometry_msgs/PointStamped`).
- Publishes TF `frame_id_map` -> `frame_id_road_aligned` (with road alignment).
- Publishes (latched), in the frame of the routes (`frame_id_map`, or
  `frame_id_road_aligned` with road alignment), so they overlay: `~/route`
  (`nav_msgs/Path`, the lane of the last route) and `~/roads`
  (`visualization_msgs/MarkerArray`, the graph, once it can be placed there).
- Action server `~/navigate_goal` (`mrpt_nav_interfaces/NavigateGoal`): drives
  to `target` along the roads, relaying the planner feedback and result. A new
  goal (action or topic) replaces the current one (`reason: replaced`), unless
  it fails before being sent to the planner: then the current one goes on.
  Errors before driving: `invalid_goal` (no TF for its frame, or too far from
  the roads), `no_robot_pose` (unknown or old), `no_path` (unreachable, e.g.
  one-way edges, or the robot too far from the roads), and `planning_error` (no
  geo-reference or TF for the graph yet, planner not available, or it rejected
  the route: then the previous route, already replaced, is stopped too).
- Action client: `planner_action` (`mrpt_nav_interfaces/NavigateWaypoints`).
