# mrpt_localization

Particle filter-based 2D robot localization, using MRPT or ROS maps. When the
map is loaded from an MRPT file, the node also publishes it in standard ROS
format.

MRPT particle filtering supports:

- A number of different
  [particle filter algorithms](https://www.mrpt.org/tutorials/programming/statistics-and-bayes-filtering/particle_filter_algorithms/).
- Different map kinds: occupancy grid maps (as images or in MRPT binary
  format), point clouds, and beacon maps (for range-only sensors). These
  combinations are exposed to ROS:
  - Map: **occupancy grid**, sensor: 2D laser scans. Several occupancy grids,
    each at a different height, can be used for laser scanners at the
    corresponding heights.
  - Map: **beacons** at predefined 3D positions, sensor: **range-only**, for
    Range-Only (RO) localization.
- Multiple simultaneous sensors: the combinations above can be used together,
  and their probabilistic information is automatically fused.

<img src="doc/pioneer.jpg" width="500" alt="mrpt_localization running with RViz"/>

The figure shows MRPT particle filter localization running with ROS. RViz can
be used to visualize the data and to set the initial pose.
Demo video: [YouTube](https://www.youtube.com/watch?v=b5glQhT2Zac)

## Related papers

- **Optimal particle filtering algorithm:**
  J.L. Blanco, J. Gonzalez-Jimenez, J.A. Fernandez-Madrigal, "Optimal
  Filtering for Non-Parametric Observation Models: Applications to
  Localization and SLAM", The International Journal of Robotics Research
  (IJRR), vol. 29, no. 14, 2010.
  ([PDF](https://ingmec.ual.es/~jlblanco/papers/blanco2010ofn_IJRR.pdf))
- **Range-only localization:**
  J. Gonzalez-Jimenez, J.L. Blanco, C. Galindo, A. Ortiz-de-Galisteo,
  J.A. Fernandez-Madrigal, F.A. Moreno, J. Martinez, "Mobile Robot
  Localization based on Ultra-Wide-Band Ranging: A Particle Filter Approach",
  Robotics and Autonomous Systems, vol. 57, no. 5, pp. 496-507, 2009.
  ([PDF](https://ingmec.ual.es/~jlblanco/papers/gonzalez2008mrl.pdf))

## Installation

Binary packages:

```bash
sudo apt install ros-noetic-mrpt-localization
```

Or build from sources by cloning this repository into a catkin workspace.

## Demos

### LIDAR localization with a gridmap

```bash
roslaunch mrpt_localization demo.launch
```

It starts a rosbag with tf and laser scan data (from `mrpt_rawlog`), the
localization node with an MRPT map, and RViz.

### Range-only (RO) localization with a set of fixed, known radio beacons

```bash
roslaunch mrpt_localization demo_ro.launch
```

It starts a dataset (rawlog format) with range-only and odometry
observations, the localization node with known beacon locations, and RViz.

### Gazebo simulation

The [mrpt_tutorials](../mrpt_tutorials/README.md) package has launch files to
localize a simulated Pioneer 3-DX robot (namespace `r1`) in Gazebo, with RViz
and keyboard teleoperation. To reset the robot pose from RViz with the "2D Pose
Estimate" tool, set its topic to `/r1/initialpose` in the Tool Properties
panel.

## Node: mrpt_localization_node

### Subscribed topics

- `<sensor_sources>`: One subscription per topic in `sensor_sources`. The
  message type depends on the topic name:
  - Names containing `scan`:
    [sensor_msgs/LaserScan](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/LaserScan.html).
  - Names containing `beacon`:
    [mrpt_msgs/ObservationRangeBeacon](https://index.ros.org/p/mrpt_msgs).
  - Any other name:
    [geometry_msgs/PoseWithCovarianceStamped](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseWithCovarianceStamped.html).
- `initialpose`
  ([geometry_msgs/PoseWithCovarianceStamped](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseWithCovarianceStamped.html)):
  Resets the filter around this pose.
- `odom`
  ([nav_msgs/Odometry](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/Odometry.html)):
  Robot odometry.
- `map`
  ([nav_msgs/OccupancyGrid](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/OccupancyGrid.html)):
  Only if `use_map_topic` is `true` and no map file is given.

### Published topics

- `particlecloud`
  ([geometry_msgs/PoseArray](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseArray.html)):
  The particle filter hypotheses.
- `mrpt_pose`
  ([geometry_msgs/PoseWithCovarianceStamped](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseWithCovarianceStamped.html)):
  Pose estimate, only if `pose_broadcast` is `true`.
- `map`
  ([nav_msgs/OccupancyGrid](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/OccupancyGrid.html))
  and `map_metadata`
  ([nav_msgs/MapMetaData](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/MapMetaData.html)):
  The loaded map (latched), only if `map_file` is not empty.

### Services

- `static_map`
  ([nav_msgs/GetMap](http://docs.ros.org/en/noetic/api/nav_msgs/html/srv/GetMap.html)):
  Returns the loaded map, only if `map_file` is not empty.

### Parameters

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `ini_file` | string | `"pf-localization.ini"` | MRPT INI file with the particle filter settings, the kind and number of metric maps, and the observation model parameters. See `tutorial/pf-localization.ini` and the [MRPT example files](https://github.com/MRPT/mrpt/tree/develop/modules/mrpt_data/config_files/pf-localization). |
| `map_file` | string | `""` | MRPT map file (`.simplemap` or `.gridmap`). If empty, it is read from the INI file. If no map can be loaded, the node gets it from the `map` topic or the `static_map` service of a map server, such as [map_server](https://index.ros.org/p/map_server) or [mrpt_map](../mrpt_map/README.md). |
| `use_map_topic` | bool | `false` | Get the map from the `map` topic instead of the `static_map` service. |
| `first_map_only` | bool | `false` | Ignore map updates after the first one. |
| `sensor_sources` | string | `"scan,scan1,scan2"` | Comma- or space-separated list of input topics (see "Subscribed topics"). |
| `global_frame_id` | string | `"map"` | Frame of the global (map) reference. |
| `odom_frame_id` | string | `"odom"` | Frame of the odometry system. |
| `base_frame_id` | string | `"base_link"` | Frame of the robot. |
| `initial_pose_x`, `initial_pose_y`, `initial_pose_phi` | double | `0.0` | Initial pose [m, m, rad]. If all are zero, the initial distribution from the INI file is used. |
| `initial_pose_std_xy`, `initial_pose_std_phi` | double | `0.2`, `0.1` | Standard deviation of the initial pose [m, rad]. |
| `rate` | double | `10.0` | Main loop rate [Hz]. |
| `tf_broadcast` | bool | `true` | Publish the `map` → `odom` transform. |
| `pose_broadcast` | bool | `false` | Publish the pose estimate on `mrpt_pose`. |
| `transform_tolerance` | double | `0.1` | Time [s] to post-date the published transform. |
| `no_update_tolerance` | double | `1.0` | Time [s] without filter updates after which the robot is assumed to be stopped. |
| `no_inputs_tolerance` | double | infinity | Time [s] without sensor inputs before warning (disabled by default). |
| `map_update_skip` | int | `2` | Publish the map every this many loop iterations. |
| `particlecloud_update_skip` | int | `5` | Publish `particlecloud` every this many loop iterations. |
| `gui_mrpt` | bool | `true` | Show the MRPT 3D debug window. |
| `debug` | bool | `true` | Verbose debug output. |

### Required tf transforms

- `<sensor frame>` → `base_link`: Relative pose of each sensor w.r.t. the
  robot. Usually fixed, published by
  [robot_state_publisher](https://index.ros.org/p/robot_state_publisher) or a
  `tf` `static_transform_publisher`.
- `odom` → `base_link`: Robot odometry.

### Provided tf transforms

- `map` → `odom`: Current estimate of the robot pose within the map frame.
