# ROS 2 launch file for mrpt_route_planner
#
# Launches the route planner node, which drives the robot to goals along the
# roads of a route graph (GeoJSON, nav2_route format) through the
# NavigateWaypoints action of mrpt_tps_astar_planner (launched separately).
#
# See the package README for the parameters, topics and actions.
#
# See repo online: https://github.com/mrpt-ros-pkg/mrpt_navigation
#

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_composable = LaunchConfiguration('use_composable')

    args = [
        DeclareLaunchArgument(
            'use_composable', default_value='false',
            description='If true, load as a composable node into container_name '
                        'instead of a standalone node'),
        DeclareLaunchArgument(
            'container_name', default_value='',
            description='Name of the composable node container (required when '
                        'use_composable:=true)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='False',
            description='Run on the simulation clock (/clock)'),
        DeclareLaunchArgument(
            'graph_file', description='Route graph file (GeoJSON, nav2_route format)'),
        DeclareLaunchArgument(
            'frame_id_map', default_value='map',
            description='Frame of the planner, where routes are sent'),
        DeclareLaunchArgument(
            'frame_id_robot', default_value='base_link',
            description='Robot frame (the same as the planner one)'),
        DeclareLaunchArgument(
            'planner_action',
            default_value='/mrpt_tps_astar_planner_node/navigate_waypoints',
            description='NavigateWaypoints action server driving the routes'),
        DeclareLaunchArgument(
            'topic_goal_sub', default_value='/goal_pose',
            description='Topic of goals (PoseStamped) to drive to along the roads ("": none)'),
        DeclareLaunchArgument(
            'topic_georef_sub', default_value='/state_estimator/geo_ref_metadata',
            description='Geo-reference (GeoreferencingMetadata), for geodetic graphs'),
        DeclareLaunchArgument(
            'frame_id_enu', default_value='enu',
            description='ENU frame at the datum of that geo-reference'),
        DeclareLaunchArgument(
            'default_lane_offset', default_value='0.0',
            description='Lane offset of edges without "lane_offset" metadata [m]'),
        DeclareLaunchArgument(
            'uturn_penalty', default_value='50.0',
            description='Cost of turning back, as extra route length [m]'),
        DeclareLaunchArgument(
            'start_snap_window', default_value='3.0',
            description='Routes start on the road most aligned with the robot among '
                        'those up to this farther than the closest one [m]'),
        DeclareLaunchArgument(
            'max_distance_to_roads', default_value='30.0',
            description='Goals and robot poses farther from the roads fail [m]'),
        DeclareLaunchArgument(
            'lane_smoothing_length', default_value='7.0',
            description='Length of the moving average rounding the lane corners [m] (0: none)'),
        DeclareLaunchArgument(
            'waypoint_spacing', default_value='8.0',
            description='Distance between the waypoints sent to the planner [m]'),
        DeclareLaunchArgument(
            'mid_waypoints_allowed_distance', default_value='3.0',
            description='Allowed distance to reach the intermediate waypoints [m]'),
        DeclareLaunchArgument(
            'final_waypoint_allowed_distance', default_value='1.5',
            description='Allowed distance to reach the goal [m]'),
        DeclareLaunchArgument(
            'start_lookahead_time', default_value='3.0',
            description='The waypoints start this far ahead (in time) of a moving robot [s]'),
        DeclareLaunchArgument(
            'wait_if_blocked', default_value='False',
            description='The planner waits for obstacles on the route to go away, '
                        'instead of driving around them (needs the planner continuous_planning)'),
        DeclareLaunchArgument(
            'robot_pose_max_age', default_value='1.0',
            description='Goals fail if the robot pose (TF) is older than this [s] (0: no check)'),
        DeclareLaunchArgument(
            'topic_road_center_sub', default_value='',
            description='Road center points (PointStamped) for the road alignment ("": none)'),
        DeclareLaunchArgument(
            'frame_id_road_aligned', default_value='road_aligned',
            description='TF frame of the road alignment, where routes are then sent'),
        DeclareLaunchArgument(
            'road_center_sigma', default_value='0.5',
            description='Error of the road center points, across the road [m]'),
        DeclareLaunchArgument(
            'road_center_max_offset', default_value='3.0',
            description='Road center points further than this from where they are '
                        'expected (from the lane being driven) are ignored [m]'),
        DeclareLaunchArgument(
            'road_alignment_sigma', default_value='3.0',
            description='Typical localization error: road alignment without observations [m]'),
        DeclareLaunchArgument(
            'road_alignment_time_constant', default_value='60.0',
            description='Correlation time of the localization error [s]'),
        DeclareLaunchArgument(
            'road_alignment_max_rate', default_value='0.5',
            description='Maximum speed of changes of the published road alignment [m/s] '
                        '(0: no limit)'),
        DeclareLaunchArgument(
            'log_level', default_value='INFO',
            description='Logging level'),
    ]

    def param(name, value_type=str):
        return {name: ParameterValue(LaunchConfiguration(name), value_type=value_type)}

    node_parameters = [
        param('use_sim_time', bool),
        param('graph_file'),
        param('frame_id_map'),
        param('frame_id_robot'),
        param('planner_action'),
        param('topic_goal_sub'),
        param('topic_georef_sub'),
        param('frame_id_enu'),
        param('default_lane_offset', float),
        param('uturn_penalty', float),
        param('start_snap_window', float),
        param('max_distance_to_roads', float),
        param('lane_smoothing_length', float),
        param('waypoint_spacing', float),
        param('mid_waypoints_allowed_distance', float),
        param('final_waypoint_allowed_distance', float),
        param('start_lookahead_time', float),
        param('wait_if_blocked', bool),
        param('robot_pose_max_age', float),
        param('topic_road_center_sub'),
        param('frame_id_road_aligned'),
        param('road_center_sigma', float),
        param('road_center_max_offset', float),
        param('road_alignment_sigma', float),
        param('road_alignment_time_constant', float),
        param('road_alignment_max_rate', float),
    ]

    node = Node(
        condition=UnlessCondition(use_composable),
        package='mrpt_route_planner',
        executable='mrpt_route_planner_node',
        name='mrpt_route_planner_node',
        output='screen',
        parameters=node_parameters,
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
    )

    composable_node = LoadComposableNodes(
        condition=IfCondition(use_composable),
        target_container=LaunchConfiguration('container_name'),
        composable_node_descriptions=[
            ComposableNode(
                package='mrpt_route_planner',
                name='mrpt_route_planner_node',
                plugin='mrpt_route_planner::RoutePlannerNode',
                parameters=node_parameters,
            )
        ]
    )

    return LaunchDescription(args + [node, composable_node])
