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
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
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
            description='Road center points further to the side are ignored [m]'),
        DeclareLaunchArgument(
            'road_alignment_sigma', default_value='3.0',
            description='Typical localization error: road alignment without observations [m]'),
        DeclareLaunchArgument(
            'road_alignment_time_constant', default_value='60.0',
            description='Correlation time of the localization error [s]'),
        DeclareLaunchArgument(
            'log_level', default_value='INFO',
            description='Logging level'),
    ]

    def param(name, value_type=str):
        return {name: ParameterValue(LaunchConfiguration(name), value_type=value_type)}

    node = Node(
        package='mrpt_route_planner',
        executable='mrpt_route_planner_node',
        name='mrpt_route_planner_node',
        output='screen',
        parameters=[
            param('graph_file'),
            param('frame_id_map'),
            param('frame_id_robot'),
            param('planner_action'),
            param('topic_goal_sub'),
            param('topic_georef_sub'),
            param('frame_id_enu'),
            param('default_lane_offset', float),
            param('uturn_penalty', float),
            param('waypoint_spacing', float),
            param('mid_waypoints_allowed_distance', float),
            param('final_waypoint_allowed_distance', float),
            param('start_lookahead_time', float),
            param('topic_road_center_sub'),
            param('frame_id_road_aligned'),
            param('road_center_sigma', float),
            param('road_center_max_offset', float),
            param('road_alignment_sigma', float),
            param('road_alignment_time_constant', float),
        ],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
    )
    return LaunchDescription(args + [node])
