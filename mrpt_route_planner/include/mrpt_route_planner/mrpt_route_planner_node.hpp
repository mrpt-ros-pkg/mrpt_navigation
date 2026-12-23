/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#pragma once

#include <mrpt_route_planner/RoadAlignment.h>
#include <mrpt_route_planner/RouteGraph.h>

#include <cstdint>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <memory>
#include <mrpt_msgs/msg/waypoint_sequence.hpp>
#include <mrpt_nav_interfaces/action/navigate_goal.hpp>
#include <mrpt_nav_interfaces/action/navigate_waypoints.hpp>
#include <mrpt_nav_interfaces/msg/georeferencing_metadata.hpp>
#include <mutex>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace mrpt_route_planner
{
/** Drives a robot to goals along the roads of a route graph: on each goal
 *  (topic or NavigateGoal action), it finds the shortest route (RouteGraph),
 *  along the lanes, and sends it as a waypoint sequence to a NavigateWaypoints
 *  action server (mrpt_tps_astar_planner), relaying its feedback and result.
 *  See the package README for its parameters and topics.
 */
class RoutePlannerNode : public rclcpp::Node
{
   public:
	explicit RoutePlannerNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

	using NavigateGoal = mrpt_nav_interfaces::action::NavigateGoal;
	using NavigateWaypoints = mrpt_nav_interfaces::action::NavigateWaypoints;
	using GoalHandleNavigateGoal = rclcpp_action::ServerGoalHandle<NavigateGoal>;
	using PlannerGoalHandle = rclcpp_action::ClientGoalHandle<NavigateWaypoints>;

	/** The waypoints to drive along the roads from `robot` (moving at `speed`
	 *  [m/s]) to `goal`, and the lane polyline, all in the frame of the routes
	 *  (frame_id_map, or the road aligned one), where the graph frame is at
	 *  `graphPose` (empty waypoints if there is no route). */
	struct RoutePlan
	{
		mrpt_msgs::msg::WaypointSequence waypoints;
		std::vector<mrpt::math::TPoint2D> lane;
	};
	RoutePlan planRoute(
		const RouteGraph& graph, const mrpt::math::TPose2D& robot, double speed,
		const mrpt::math::TPoint2D& goal,
		const mrpt::math::TPose2D& graphPose = mrpt::math::TPose2D(0, 0, 0)) const;

   private:
	// Parameters:
	std::string graph_file_;
	std::string frame_id_map_ = "map";
	std::string frame_id_robot_ = "base_link";
	std::string planner_action_ = "/mrpt_tps_astar_planner_node/navigate_waypoints";
	std::string topic_goal_sub_ = "/goal_pose";
	std::string topic_georef_sub_ = "/state_estimator/geo_ref_metadata";
	std::string frame_id_enu_ = "enu";
	double default_lane_offset_ = 0.0;
	double uturn_penalty_ = 50.0;
	double start_snap_window_ = 3.0;
	double max_distance_to_roads_ = 30.0;
	double lane_smoothing_length_ = 7.0;
	double waypoint_spacing_ = 8.0;
	double mid_waypoints_allowed_distance_ = 3.0;
	double final_waypoint_allowed_distance_ = 1.5;
	double start_lookahead_time_ = 3.0;
	bool wait_if_blocked_ = false;
	double robot_pose_max_age_ = 1.0;
	std::string topic_road_center_sub_;
	std::string frame_id_road_aligned_ = "road_aligned";
	RoadAlignment::Parameters alignment_params_;
	double road_center_max_offset_ = 3.0;
	double road_alignment_max_rate_ = 0.5;

	std::string graph_text_;
	bool geodetic_graph_ = false;
	std::string graph_frame_;  //!< TF frame of the graph coordinates

	// The graph (guarded by graph_mtx_; null until known, for geodetic graphs):
	mutable std::mutex graph_mtx_;
	std::shared_ptr<const RouteGraph> graph_;
	std::optional<mrpt::topography::TGeodeticCoords> datum_;

	std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
	std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_route_;
	rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_roads_;
	rclcpp::TimerBase::SharedPtr roads_timer_;
	std::shared_ptr<const RouteGraph> roads_graph_;	 //!< the last one published, and
	std::optional<mrpt::math::TPose2D> roads_pose_;	 //!< its pose then
	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;
	rclcpp::Subscription<mrpt_nav_interfaces::msg::GeoreferencingMetadata>::SharedPtr sub_georef_;
	rclcpp_action::Server<NavigateGoal>::SharedPtr action_server_;
	rclcpp_action::Client<NavigateWaypoints>::SharedPtr planner_client_;

	// Road alignment (guarded by alignment_mtx_), if topic_road_center_sub_ is set:
	std::mutex alignment_mtx_;
	RoadAlignment alignment_;
	std::optional<mrpt::math::TPoint2D> lastAlignmentPos_;	//!< robot, at the last observation
	double lastAlignmentHeading_ = 0;
	double straightTravel_ = 0;	 //!< driven forward and straight until then [m]
	mrpt::math::TPoint2D lastRoadNormal_{0, 1};	 //!< across the last road used
	std::size_t alignmentAccepted_ = 0;
	std::size_t alignmentRejected_ = 0;
	std::size_t alignmentDropped_ = 0;	//!< without TF
	rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_road_center_;
	std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
	rclcpp::TimerBase::SharedPtr alignment_timer_;
	mrpt::math::TPoint2D published_alignment_{0, 0};  //!< (only used by its timer)
	std::optional<rclcpp::Time> last_alignment_publish_;

	// The route being driven (guarded by mtx_):
	std::mutex mtx_;
	uint64_t route_id_ = 0;	 //!< incremented on each new route
	std::shared_ptr<GoalHandleNavigateGoal> active_goal_;  //!< null for topic goals
	std::shared_ptr<PlannerGoalHandle> planner_goal_;

	std::shared_ptr<const RouteGraph> graph() const;

	bool roadAlignment() const { return !topic_road_center_sub_.empty(); }

	/** Frame of the routes sent to the planner: frame_id_map, or the road
	 *  aligned frame with road alignment. */
	const std::string& routeFrame() const
	{
		return roadAlignment() ? frame_id_road_aligned_ : frame_id_map_;
	}

	/** Fuses a point of the road center line into the road alignment, and
	 *  logs its status now and then. */
	void onRoadCenter(const geometry_msgs::msg::PointStamped& msg);
	void fuseRoadCenter(const geometry_msgs::msg::PointStamped& msg);

	/** Publishes the road alignment (predicted now, rate limited) as the TF
	 *  frame_id_map -> road aligned frame. */
	void publishAlignment();

	/** TF at a stamp, or the latest one if the stamp is slightly newer. */
	geometry_msgs::msg::TransformStamped lookupTransformAt(
		const std::string& target, const std::string& source,
		const builtin_interfaces::msg::Time& stamp) const;

	/** Places geodetic graphs in ENU coordinates at the datum of a geo-reference. */
	void onGeoreference(const mrpt_nav_interfaces::msg::GeoreferencingMetadata& msg);

	/** Publishes the graph in routeFrame(), if it or its pose changed. */
	void updateRoads();

	/** The pose of the graph frame in frame_id_map, as a planar transformation. */
	std::optional<mrpt::math::TPose2D> graphPose(std::string& error) const;

	/** Plans the route to `goal` and sends it to the planner; `handle` is the
	 *  action goal (null for topic goals), finished here on errors. */
	void startRoute(
		const geometry_msgs::msg::PoseStamped& goal,
		const std::shared_ptr<GoalHandleNavigateGoal>& handle);

	/** Robot pose in routeFrame(), and its speed from the recent poses (empty,
	 *  with the reason, if it is unknown or stale). */
	std::optional<mrpt::math::TPose2D> robotPose(double& speed, std::string& error) const;

	/** Finishes an action goal as failed or canceled (if it is not null). */
	void finishGoal(
		const std::shared_ptr<GoalHandleNavigateGoal>& handle, int8_t status,
		const std::string& reason, const std::string& message);

	/** Asks the planner to cancel a goal (if it is still known). */
	void cancelPlannerGoal(const std::shared_ptr<PlannerGoalHandle>& goal);

	void onPlannerResult(uint64_t routeId, const PlannerGoalHandle::WrappedResult& result);
};

}  // namespace mrpt_route_planner
