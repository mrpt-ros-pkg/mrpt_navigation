# mrpt_map

A map server that publishes (static, prebuilt) metric maps stored in MRPT
formats ([.simplemap or .gridmap](https://docs.mrpt.org/reference/latest/robotics_file_formats.html)),
or in the ROS `map_server` YAML format.

Most ROS packages expect the map to be a single occupancy grid. This node
supports those, plus all other
[map kinds defined in MRPT](https://www.mrpt.org/tutorials/programming/maps-for-localization-slam-map-building/the_hierarchical_model_of_metric_maps/),
which can be used, for example, by
[mrpt_localization](../mrpt_localization/README.md).

## Installation

Binary packages:

```bash
sudo apt install ros-noetic-mrpt-map
```

Or build from sources by cloning this repository into a catkin workspace.

## Demo

```bash
roslaunch mrpt_map demo.launch
```

## Node: map_server_node

### Published topics

- `map`
  ([nav_msgs/OccupancyGrid](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/OccupancyGrid.html)):
  The loaded occupancy grid map (latched).
- `map_metadata`
  ([nav_msgs/MapMetaData](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/MapMetaData.html)):
  Metadata of the loaded map (latched).

### Services

- `static_map`
  ([nav_msgs/GetMap](http://docs.ros.org/en/noetic/api/nav_msgs/html/srv/GetMap.html)):
  Returns the loaded map.

### Parameters

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `map_yaml_file` | string | `""` | ROS `map_server`-compatible YAML map file. If set, it overrides `ini_file` and `map_file`. |
| `ini_file` | string | `"map.ini"` | MRPT INI file with the kinds and parameters of the metric maps to build from `map_file`. See `tutorial/map.ini`. |
| `map_file` | string | `"map.simplemap"` | MRPT map file, in `.simplemap` or `.gridmap` format. "Simple maps" are sequences of observation-pose pairs, so the metric maps are generated at load time. |
| `frame_id` | string | `"map"` | Frame of the published map. |
| `frequency` | double | `0.1` | Map publication rate [Hz]. If `<= 0`, the map is published only once at startup. |
| `debug` | bool | `true` | Verbose debug output. |
