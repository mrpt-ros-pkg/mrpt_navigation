# mrpt_local_obstacles

Maintains a local obstacle map (a point cloud) from the sensor readings
received within a recent time window, relative to the current robot pose.
Inputs can be any number of 2D laser scan and point cloud topics. The map can
optionally be filtered with an [mp2p_icp](https://github.com/MOLAorg/mp2p_icp)
filter pipeline (e.g. to downsample it).

In ROS 2, this package was renamed to
[mrpt_pointcloud_pipeline](https://github.com/mrpt-ros-pkg/mrpt_navigation/tree/ros2/mrpt_pointcloud_pipeline).

## Installation

Binary packages:

```bash
sudo apt install ros-noetic-mrpt-local-obstacles
```

Or build from sources by cloning this repository into a catkin workspace.

## Demo

This demo requires [mvsim](https://index.ros.org/p/mvsim). It simulates one
robot with two laser scanners (`laser1` and `laser2`) and publishes the local
obstacle map on `/local_map_pointcloud`:

```bash
roslaunch mrpt_local_obstacles demo_with_mvsim.launch
```

![The node 3D window, over RViz](doc/local_obstacle_maps_screenshot.png)

## Node: mrpt_local_obstacles_node

### Subscribed topics

- `<source_topics_2dscan>`: One subscription per topic in
  `source_topics_2dscan`
  ([sensor_msgs/LaserScan](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/LaserScan.html)).
- `<source_topics_pointclouds>`: One subscription per topic in
  `source_topics_pointclouds`
  ([sensor_msgs/PointCloud2](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/PointCloud2.html)).

### Published topics

- `local_map_pointcloud`, or the name in `topic_local_map_pointcloud`
  ([sensor_msgs/PointCloud2](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/PointCloud2.html)):
  The local map in the `frameid_robot` frame, stamped with the time of the
  newest observation. Only published while it has subscribers.

### Parameters

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `source_topics_2dscan` | string | `"scan,laser1"` | Comma- or space-separated list of 2D laser scan topics. |
| `source_topics_pointclouds` | string | `""` | Comma- or space-separated list of point cloud topics. At least one topic must be given in one of these two lists. |
| `topic_local_map_pointcloud` | string | `"local_map_pointcloud"` | Output topic. |
| `frameid_reference` | string | `"odom"` | Frame in which the robot poses of past observations are tracked, typically odometry. |
| `frameid_robot` | string | `"base_link"` | Robot frame. The local map is built relative to its latest pose and published in this frame. |
| `time_window` | double | `0.2` | How long observations are kept in the local map [s]. Must be larger than `publish_period`. |
| `publish_period` | double | `0.05` | Period for building and publishing the local map [s]. |
| `filter_yaml_file` | string | `""` | Optional mp2p_icp filter pipeline (YAML file) applied to the local map, whose points are in the `raw` layer. |
| `filter_output_layer_name` | string | `""` | Layer of the filter pipeline to publish. Required if `filter_yaml_file` is set. |
| `show_gui` | bool | `true` | Show a 3D window with the raw (green) and filtered (blue) points, and the robot pose of each observation. |

### Required tf transforms

- `base_link` → `<sensor frame>` (`frameid_robot` → frame of each sensor
  message): Pose of each sensor on the robot.
- `odom` → `base_link` (`frameid_reference` → `frameid_robot`): Robot pose,
  at the timestamp of each observation.

Observations whose transforms are not available within 1 second are dropped.
