# ROS 2 launch file for example in mrpt_tutorials
#
# Drives the pickup of the mvsim farmland world (mvsim_tutorial/demo_farmland.world.xml)
# to goals picked in RViz ("2D Goal Pose") or Foxglove ("Publish pose", topic
# /goal_pose), along the roads, in the right lane, localized by MOLA with a
# low-cost GNSS, without a prebuilt map and without any ground truth:
#
#  - mrpt_route_planner finds the shortest route along the roads (A* on the
#    route graph mvsim_tutorial/demo_farmland_roads.geojson, in WGS84
#    longitude/latitude) and sends it as a waypoint sequence to the planner.
#  - mrpt_tps_astar_planner plans the paths between waypoints with the car
#    kinematics (forward and reverse maneuvers, e.g. to turn around).
#  - mrpt_trajectory_follower drives them (/cmd_vel).
#
# Everything runs in MOLA's "enu" frame: leveled and geo-referenced, so the
# route graph is placed there with MOLA's geo-reference (datum on
# /state_estimator/geo_ref_metadata). It only exists once MOLA has estimated
# the geo-reference, after driving the vehicle some 20-30 m (e.g. by hand).
# The robot pose is MOLA's (enu -> map -> odom) composed with the wheel
# odometry (odom -> base_link), at the rear axle, where the car steers from.
#
# Start mvsim with MVSIM_DEMO_TRAJECTORY=0 (twist controller) and MOLA in
# live_georef mode first: see the MOLA tutorial "Map-less geo-referenced
# localization with a low-cost GNSS (MVSim demo)".
#
# The GNSS error (a few meters) puts the vehicle off its lane. With a road
# detector (any detector publishing PointStamped road center points near the
# vehicle, e.g. from its front camera) on road_center_topic, the route planner
# corrects it (road alignment): the planner and the follower then run in its
# "road_aligned" frame.
#
# Launch arguments:
#  - speed_limit: follower speed limit [m/s] (<=0: platform max).
#  - graph_file: route graph file (GeoJSON, nav2_route format).
#  - georef_topic: geo-reference of MOLA (mrpt_nav_interfaces/GeoreferencingMetadata).
#  - use_sim_time: True (default) to run on the simulation clock.
#  - road_center_topic: road center points (PointStamped) for the road
#    alignment ("": none, default).
#  - lidar_obstacles: True to avoid the obstacles seen by the 3D LiDAR
#    (mrpt_pointcloud_pipeline), e.g. trees when the localization error puts
#    the vehicle off the road; then the follower also stops before them.
#
# See repo online: https://github.com/mrpt-ros-pkg/mrpt_navigation
#

import os

from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetParameter

MAP_FRAME = 'enu'
ALIGNED_FRAME = 'road_aligned'
ROBOT_FRAME = 'rear_axle'
# Rear axle center, relative to the mvsim vehicle origin (base_link):
ROBOT_FRAME_X = '-1.777'


def generate_launch_description():
    tutsDir = get_package_share_directory('mrpt_tutorials')
    mvsimDir = get_package_share_directory('mvsim')
    ptg_ini = os.path.join(tutsDir, 'params', 'ptgs_mvsim_pickup.ini')

    args = [
        DeclareLaunchArgument(
            'speed_limit', default_value='4.0',
            description='Follower speed limit [m/s] (<=0: platform max)'),
        DeclareLaunchArgument(
            'graph_file',
            default_value=os.path.join(mvsimDir, 'mvsim_tutorial', 'demo_farmland_roads.geojson'),
            description='Route graph file (GeoJSON, nav2_route format)'),
        DeclareLaunchArgument(
            'georef_topic', default_value='/state_estimator/geo_ref_metadata',
            description='Geo-reference of the localization (GeoreferencingMetadata)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='True',
            description='Run the nodes on the simulation clock from mvsim'),
        DeclareLaunchArgument(
            'road_center_topic', default_value='',
            description='Road center points for the road alignment ("": none)'),
        DeclareLaunchArgument(
            'lidar_obstacles', default_value='False',
            description='Avoid the obstacles seen by the 3D LiDAR'),
    ]

    # LiDAR obstacles, if enabled, for the planner and the follower (one
    # interpretation of the argument, as IfCondition: true or 1):
    lidar_obstacles = PythonExpression([
        "'", LaunchConfiguration('lidar_obstacles'), "'.strip().lower() in ('true', '1')"])
    obstacles_topic = PythonExpression(["'/local_obstacles' if ", lidar_obstacles, " else ''"])
    pointcloud_pipeline_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('mrpt_pointcloud_pipeline'), 'launch',
            'pointcloud_pipeline.launch.py')]),
        condition=IfCondition(lidar_obstacles),
        launch_arguments={
            'use_composable': 'false',
            'log_level': 'INFO',
            'pipeline_yaml_file': os.path.join(
                tutsDir, 'params', 'point-cloud-pipeline-3d-obstacles-pickup.yaml'),
            'points_topic_name': '/lidar1_points',
            'scan_topic_name': '/no_scans',
            'filter_output_layer_name': 'local_obstacles',
            'filter_output_topic_name': '/local_obstacles',
            # Only the latest scan:
            'time_window': '0.20',
            'one_observation_per_topic': 'True',
            'show_gui': 'False',
            'frameid_robot': 'base_link',
            'frameid_reference': 'odom',
        }.items()
    )

    # Frame of the planner and the follower: the road aligned one, if any.
    nav_frame = PythonExpression([
        "'", ALIGNED_FRAME, "' if '", LaunchConfiguration('road_center_topic'),
        "' else '", MAP_FRAME, "'"])

    rear_axle_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='rear_axle_tf',
        arguments=['--x', ROBOT_FRAME_X, '--frame-id', 'base_link',
                   '--child-frame-id', ROBOT_FRAME])

    route_planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('mrpt_route_planner'), 'launch',
            'route_planner.launch.py')]),
        launch_arguments={
            'graph_file': LaunchConfiguration('graph_file'),
            'frame_id_map': MAP_FRAME,
            'frame_id_robot': ROBOT_FRAME,
            'topic_goal_sub': '/goal_pose',
            'topic_georef_sub': LaunchConfiguration('georef_topic'),
            'topic_road_center_sub': LaunchConfiguration('road_center_topic'),
            'frame_id_road_aligned': ALIGNED_FRAME,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }.items()
    )

    planner_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('mrpt_tps_astar_planner'), 'launch',
            'tps_astar_planner.launch.py')]),
        launch_arguments={
            # Goals sent straight to the planner, not along the roads:
            'topic_goal_sub': '/goal_pose_offroad',
            'show_gui': 'False',
            'frame_id_map': nav_frame,
            'frame_id_robot': ROBOT_FRAME,
            'topic_obstacles_gridmap_sub': '',
            'topic_obstacles_sub': obstacles_topic,
            'topic_static_maps': '',
            'topic_wp_seq_pub': '/waypoints',
            'ptg_ini': ptg_ini,
            'planner_parameters': os.path.join(tutsDir, 'params', 'planner-params-pickup.yaml'),
            'anytime_first_path_time': '1.0',
            'continuous_planning': 'true',
            'replan_period': '1.0',
            'stitch_lookahead_time': '3.0',
            'start_lookahead_time': '3.0',
        }.items()
    )

    follower_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('mrpt_trajectory_follower'), 'launch',
            'trajectory_follower.launch.py')]),
        launch_arguments={
            'frame_id_map': nav_frame,
            'frame_id_robot': ROBOT_FRAME,
            'topic_path_sub': '/waypoints_path',
            'topic_odom_sub': '/odom',
            'topic_cmd_vel_pub': '/cmd_vel',
            'ptg_ini': ptg_ini,
            'follower_parameters_overrides': os.path.join(
                tutsDir, 'params', 'follower-overrides-pickup.yaml'),
            'speed_limit': LaunchConfiguration('speed_limit'),
            'topic_obstacles_sub': obstacles_topic,
            'collision_guard': lidar_obstacles,
            'replan_on_failure': 'True',
            'log_level': 'INFO',
        }.items()
    )

    return LaunchDescription(args + [
        GroupAction([
            SetParameter(name='use_sim_time', value=LaunchConfiguration('use_sim_time')),
            rear_axle_tf,
            route_planner_launch,
            planner_launch,
            follower_launch,
            pointcloud_pipeline_launch,
        ]),
    ])
