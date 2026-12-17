# mrpt_rawlog

Nodes to play and record datasets in the
[MRPT rawlog format](https://docs.mrpt.org/reference/latest/rawlog_format.html):

- `rawlog_play_node`: Like `rosbag play`, but reads a rawlog file.
- `rawlog_record_node`: Like `rosbag record`, but writes rawlog files.

This package is ROS 1 only. In ROS 2, play rawlogs with MOLA:
[mola_input_rawlog](https://github.com/MOLAorg/mola/tree/develop/mola_input_rawlog)
reads them and
[mola_bridge_ros2](https://docs.mola-slam.org/latest/ros2api.html) publishes
their contents as ROS 2 topics. To convert between rosbags and rawlogs, use
`rosbag2rawlog` and `rawlog2rosbag` from
[mrpt_ros_bridge](https://github.com/MRPT/mrpt_ros_bridge).

## Installation

Binary packages:

```bash
sudo apt install ros-noetic-mrpt-rawlog
```

Or build from sources by cloning this repository into a catkin workspace.

## Demos

```bash
roslaunch mrpt_rawlog demo_play.launch
```

Plays `tutorial/2006-01-21-malaga_campus_loop.rawlog` (laser scans and
odometry). The launch arguments `rawlog_file` and `rate` select another file
and the playback rate. `demo_play_ro.launch` plays a range-only (beacons)
dataset instead.

```bash
roslaunch mrpt_rawlog demo_record.launch
```

Records odometry (`/r1/odom`) and laser scans (`/r1/front_laser/scan`) into
the `tutorial` directory of this package. The files are written when the node
is stopped (Ctrl+C). `tutorial/tutorial.txt` explains how to convert a rosbag
into a rawlog with this node.

## Related MRPT tools

These non-ROS programs, part of MRPT, also handle rawlog files:

- [RawLogViewer](https://docs.mrpt.org/reference/latest/app_RawLogViewer.html):
  A GUI to quickly inspect the contents of any dataset, modify it, and export
  or import it to other formats. See
  [this video](https://www.youtube.com/watch?v=RZhMZWRplO0) on browsing an
  RGB-D (Kinect) dataset with it.
- [rawlog-grabber](https://docs.mrpt.org/reference/latest/page_app_rawlog-grabber.html):
  Grabs observations from a number of sensors into a single, timestamp-ordered
  dataset file.
- [rawlog-edit](https://docs.mrpt.org/reference/latest/page_app_rawlog-edit.html):
  A command-line equivalent of RawLogViewer to manipulate and filter datasets.
- [carmen2rawlog](https://docs.mrpt.org/reference/latest/page_app_carmen2rawlog.html):
  Imports CARMEN logs as rawlog datasets.

## Node: rawlog_play_node

Publishes one rawlog entry per loop iteration, stamped with the current time.
Supported observations are 2D laser scans, beacon ranges and range-bearing
landmarks; other kinds are skipped with a warning.

### Published topics

- `scan`
  ([sensor_msgs/LaserScan](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/LaserScan.html)):
  2D laser scans.
- `beacon`
  ([mrpt_msgs/ObservationRangeBeacon](https://index.ros.org/p/mrpt_msgs)):
  Range-only beacon observations.
- `landmark`
  ([mrpt_msgs/ObservationRangeBearing](https://index.ros.org/p/mrpt_msgs)):
  Range-bearing landmark observations.

### Parameters

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `rawlog_file` | string | | Rawlog file to play. |
| `rate` | double | `10.0` | Rawlog entries played per second. |
| `base_frame` | string | `"base_link"` | Robot frame. |
| `odom_frame` | string | `"odom"` | Odometry frame. |
| `debug` | bool | `false` | Verbose debug output. |

### Provided tf transforms

- `base_link` → `<sensor frame>`: Pose of each sensor on the robot, from the
  rawlog. The sensor frame is `laser_link`, `beacon_link` or `landmark_link`
  if the observation has none.
- `base_link` → `odom`: Odometry from the rawlog actions.

## Node: rawlog_record_node

Records the odometry and the enabled sensors into two rawlog files in
`raw_log_folder`, named after the start date and time: `*ros_log.rawlog`
(observations only) and `*ros_log_asf.rawlog` (odometry actions and sensory
frames). The files are written when the node exits. Each entry combines the
latest odometry with the latest reading of each enabled sensor, if they are
less than `sensor_frame_sync_threshold` apart.

### Subscribed topics

- `odom`
  ([nav_msgs/Odometry](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/Odometry.html)):
  Robot odometry. Nothing is recorded without it.
- `scan`
  ([sensor_msgs/LaserScan](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/LaserScan.html)):
  Only if `record_range_scan` is `true`.
- `marker`
  ([marker_msgs/MarkerDetection](https://index.ros.org/p/marker_msgs)):
  Only if `record_bearing_range` is `true`. Recorded as range-bearing
  observations, and also as beacon ranges if `record_beacon_range` is `true`.

### Parameters

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `raw_log_folder` | string | `"."` | Output directory. |
| `base_frame_id` | string | `"base_link"` | Robot frame. |
| `odom_frame_id` | string | `"odom"` | Sensor label of the recorded odometry. |
| `record_range_scan` | bool | `true` | Record laser scans from `scan`. |
| `record_bearing_range` | bool | `false` | Record range-bearing observations from `marker`. |
| `record_beacon_range` | bool | `false` | Record beacon ranges from `marker` (requires `record_bearing_range`). |
| `debug` | bool | `false` | Verbose debug output. |

These [dynamic_reconfigure](https://index.ros.org/p/dynamic_reconfigure)
parameters (`cfg/RawLogRecord.cfg`) can also be changed at run time:

| Name | Default | Description |
| --- | --- | --- |
| `motion_gaussian_alpha_1` to `motion_gaussian_alpha_4` | `0.034`, `0.057`, `0.014`, `0.097` | Gaussian odometry motion model of the recorded actions. |
| `motion_gaussian_alpha_xy`, `motion_gaussian_alpha_phi` | `0.005`, `0.05` | Minimum standard deviations of that motion model. |
| `bearing_range_std_range`, `bearing_range_std_yaw`, `bearing_range_std_pitch` | `0.01`, `0.01`, `0.0` | Noise of the recorded range-bearing and beacon observations. |
| `sensor_frame_sync_threshold` | `0.01` | Maximum time difference [s] between odometry and sensor data in one entry. |

### Required tf transforms

- `base_link` → `<sensor frame>`: Pose of each sensor on the robot, looked up
  once per sensor frame.
