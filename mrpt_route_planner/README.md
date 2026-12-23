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

- Nodes: `Point` features, with a unique `id` and optionally the `frame` of
  their coordinates (default: `frame_id_map`), which can be:
  - Any TF frame (as in nav2_route), e.g. `map` or `utm`. The graph is placed in
    `frame_id_map` with the latest transform between both, as a planar one: both
    frames must share the vertical (e.g. be leveled).
  - `wgs84`: geodetic coordinates, `[longitude, latitude]` (or with the height)
    in degrees, the order of standard GeoJSON (RFC 7946), e.g. from
    OpenStreetMap. They are converted to the ENU frame (`frame_id_enu`) at the
    datum of the geo-reference on `topic_georef_sub`
    (`mrpt_nav_interfaces/GeoreferencingMetadata`, as published by MOLA or
    `mrpt_map_server`), and placed in `frame_id_map` with TF; goals wait for it.
- Edges: features with a unique `id` and the `startid` and `endid` of their
  nodes. Edges are directed: a two-way road has one in each direction.
  Optional `metadata`:
  - `lane_offset` [m]: center of the lane to drive along the edge, to the
    right of the travel direction (0: on the edge line; negative: to its
    left). Default: parameter `default_lane_offset`.

Edge costs are their lengths. Routes start at the closest point to the robot on
the largest connected part of the graph (preferring the road it is aligned
with) and end at the closest point to the goal. Turning back (at the start,
along the way, or after passing the goal) costs `uturn_penalty` meters, so
routes keep going ahead (e.g. around a block) unless turning around is shorter
by more than that.

## Node: mrpt_route_planner_node

Also available as the composable node `mrpt_route_planner::RoutePlannerNode`.
Launch file: `launch/route_planner.launch.py`.

### Parameters

| Name | Default | Description |
|---|---|---|
| `graph_file` | (required) | Route graph file. |
| `frame_id_map` | `map` | Frame of the planner, where routes are sent. Goals in other frames are transformed with TF. |
| `frame_id_robot` | `base_link` | Robot frame (the planner one). Its TF gives the robot pose and speed. |
| `planner_action` | `/mrpt_tps_astar_planner_node/navigate_waypoints` | `NavigateWaypoints` action server that drives the routes. |
| `topic_goal_sub` | `/goal_pose` | Goals (`PoseStamped`) to drive to along the roads (empty: none). |
| `topic_georef_sub` | `/state_estimator/geo_ref_metadata` | Geo-reference (datum) for `wgs84` graphs. |
| `frame_id_enu` | `enu` | TF frame of the ENU coordinates at that datum. |
| `default_lane_offset` | 0.0 | Lane offset of edges without `lane_offset` metadata [m]. |
| `uturn_penalty` | 50.0 | Cost of turning back, as extra route length [m]. |
| `waypoint_spacing` | 8.0 | Distance between waypoints along the lane [m]. |
| `mid_waypoints_allowed_distance` | 3.0 | Allowed distance to reach (or skip) intermediate waypoints [m]. |
| `final_waypoint_allowed_distance` | 1.5 | Allowed distance to reach the goal [m]. |
| `start_lookahead_time` | 3.0 | The first waypoint is this far ahead (in time) of a moving robot [s], as the planner starts from there. |
| `topic_road_center_sub` | (empty) | Points of the road center line (`PointStamped`), for the road alignment (empty: none). |
| `frame_id_road_aligned` | `road_aligned` | TF frame published with the road alignment, where routes are then sent. |
| `road_center_sigma` | 0.5 | Error of the road center points, across the road [m]. |
| `road_center_max_offset` | 3.0 | Road center points further than this to the side of the robot are ignored (it is not on that road) [m]. |
| `road_alignment_sigma` | 3.0 | Typical localization error: the road alignment without observations [m]. |
| `road_alignment_time_constant` | 60.0 | Correlation time of the localization error [s]. |

Waypoints have free headings (the planner makes them face the next one), can be
skipped (but the last one), and the robot stops at the last one.

### Road alignment

A localization with a few meters of error (e.g. a low-cost GNSS) drives the robot
off its lane, or off the road. With `topic_road_center_sub`, points of the road
center line seen by a sensor (e.g. under the robot, from a camera road detector),
the node estimates the planar offset of the localization relative to the route
graph: a Kalman filter on a bounded, time-correlated offset (first order
Gauss-Markov: `road_alignment_sigma`, `road_alignment_time_constant`), where each
point (one per meter driven, after driving forward and straight for 3 m, along
a road within 30 deg of the robot heading) tells, and only corrects, the offset
across its road. Points too far away (e.g.
at junctions, or a wrong detection) are rejected. It is
published as the TF `frame_id_map` -> `frame_id_road_aligned`: in that frame the
robot pose is corrected and the graph keeps its coordinates. Routes are then sent
in it, so the planner and the trajectory follower must work in that frame.

### Topics and actions

- Subscribes: `topic_goal_sub` (`geometry_msgs/PoseStamped`), for `wgs84`
  graphs `topic_georef_sub` (`mrpt_nav_interfaces/GeoreferencingMetadata`), and
  for the road alignment `topic_road_center_sub` (`geometry_msgs/PointStamped`).
- Publishes TF `frame_id_map` -> `frame_id_road_aligned` (with road alignment).
- Publishes (latched): `~/route` (`nav_msgs/Path`, the lane of the last
  route) and `~/roads` (`visualization_msgs/MarkerArray`, the graph).
- Action server `~/navigate_goal` (`mrpt_nav_interfaces/NavigateGoal`): drives
  to `target` along the roads, relaying the planner feedback and result. A new
  goal (action or topic) replaces the current one (`reason: replaced`).
  Errors before driving: `invalid_goal` (no TF for its frame),
  `no_robot_pose`, `no_path` (unreachable, e.g. one-way edges), and
  `planning_error` (no geo-reference or TF for the graph yet, planner not
  available, or it rejected the route).
- Action client: `planner_action` (`mrpt_nav_interfaces/NavigateWaypoints`).
