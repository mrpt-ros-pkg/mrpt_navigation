/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#include <mrpt/math/wrap2pi.h>

#include <chrono>
#include <cmath>
#include <mrpt_route_planner/mrpt_route_planner_node.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <stdexcept>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using mrpt::math::TPoint2D;
using mrpt::math::TPose2D;
using namespace std::chrono_literals;

namespace mrpt_route_planner
{
namespace
{
// Road center points up to this newer than the latest TF use the latest one [s]:
constexpr double MAX_TF_DELAY = 0.2;

geometry_msgs::msg::Quaternion quaternionFromYaw(double yaw)
{
	geometry_msgs::msg::Quaternion q;
	q.z = std::sin(0.5 * yaw);
	q.w = std::cos(0.5 * yaw);
	return q;
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q)
{
	return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

void requirePositive(const char* name, double value)
{
	if (!(value > 0))
	{
		throw std::invalid_argument(
			std::string("mrpt_route_planner: parameter '") + name + "' must be positive (it is " +
			std::to_string(value) + ")");
	}
}

void requireNonNegative(const char* name, double value)
{
	if (!(value >= 0))
	{
		throw std::invalid_argument(
			std::string("mrpt_route_planner: parameter '") + name + "' must be >= 0 (it is " +
			std::to_string(value) + ")");
	}
}

}  // namespace

RoutePlannerNode::RoutePlannerNode(const rclcpp::NodeOptions& options)
	: Node("mrpt_route_planner_node", options)
{
	graph_file_ = declare_parameter<std::string>("graph_file", graph_file_);
	frame_id_map_ = declare_parameter<std::string>("frame_id_map", frame_id_map_);
	frame_id_robot_ = declare_parameter<std::string>("frame_id_robot", frame_id_robot_);
	planner_action_ = declare_parameter<std::string>("planner_action", planner_action_);
	topic_goal_sub_ = declare_parameter<std::string>("topic_goal_sub", topic_goal_sub_);
	topic_georef_sub_ = declare_parameter<std::string>("topic_georef_sub", topic_georef_sub_);
	frame_id_enu_ = declare_parameter<std::string>("frame_id_enu", frame_id_enu_);
	default_lane_offset_ = declare_parameter<double>("default_lane_offset", default_lane_offset_);
	uturn_penalty_ = declare_parameter<double>("uturn_penalty", uturn_penalty_);
	start_snap_window_ = declare_parameter<double>("start_snap_window", start_snap_window_);
	max_distance_to_roads_ =
		declare_parameter<double>("max_distance_to_roads", max_distance_to_roads_);
	lane_smoothing_length_ =
		declare_parameter<double>("lane_smoothing_length", lane_smoothing_length_);
	waypoint_spacing_ = declare_parameter<double>("waypoint_spacing", waypoint_spacing_);
	mid_waypoints_allowed_distance_ = declare_parameter<double>(
		"mid_waypoints_allowed_distance", mid_waypoints_allowed_distance_);
	final_waypoint_allowed_distance_ = declare_parameter<double>(
		"final_waypoint_allowed_distance", final_waypoint_allowed_distance_);
	start_lookahead_time_ =
		declare_parameter<double>("start_lookahead_time", start_lookahead_time_);
	wait_if_blocked_ = declare_parameter<bool>("wait_if_blocked", wait_if_blocked_);
	robot_pose_max_age_ = declare_parameter<double>("robot_pose_max_age", robot_pose_max_age_);
	topic_road_center_sub_ =
		declare_parameter<std::string>("topic_road_center_sub", topic_road_center_sub_);
	frame_id_road_aligned_ =
		declare_parameter<std::string>("frame_id_road_aligned", frame_id_road_aligned_);
	alignment_params_.observationSigma =
		declare_parameter<double>("road_center_sigma", alignment_params_.observationSigma);
	road_center_max_offset_ =
		declare_parameter<double>("road_center_max_offset", road_center_max_offset_);
	alignment_params_.sigma =
		declare_parameter<double>("road_alignment_sigma", alignment_params_.sigma);
	alignment_params_.timeConstant =
		declare_parameter<double>("road_alignment_time_constant", alignment_params_.timeConstant);
	road_alignment_max_rate_ =
		declare_parameter<double>("road_alignment_max_rate", road_alignment_max_rate_);

	if (graph_file_.empty())
	{
		RCLCPP_FATAL(get_logger(), "Parameter 'graph_file' is required");
		throw std::runtime_error("mrpt_route_planner: missing 'graph_file'");
	}
	requireNonNegative("uturn_penalty", uturn_penalty_);
	requireNonNegative("start_snap_window", start_snap_window_);
	requirePositive("max_distance_to_roads", max_distance_to_roads_);
	requireNonNegative("lane_smoothing_length", lane_smoothing_length_);
	requirePositive("waypoint_spacing", waypoint_spacing_);
	requirePositive("mid_waypoints_allowed_distance", mid_waypoints_allowed_distance_);
	requirePositive("final_waypoint_allowed_distance", final_waypoint_allowed_distance_);
	requireNonNegative("start_lookahead_time", start_lookahead_time_);
	requireNonNegative("robot_pose_max_age", robot_pose_max_age_);
	requirePositive("road_center_sigma", alignment_params_.observationSigma);
	requirePositive("road_center_max_offset", road_center_max_offset_);
	requirePositive("road_alignment_sigma", alignment_params_.sigma);
	requirePositive("road_alignment_time_constant", alignment_params_.timeConstant);
	requireNonNegative("road_alignment_max_rate", road_alignment_max_rate_);

	try
	{
		graph_text_ = RouteGraph::ReadFile(graph_file_);
		geodetic_graph_ = RouteGraph::FrameOfGeoJSON(graph_text_) == GEODETIC_FRAME;
		// (geodetic graphs are only checked here: they are placed once there is a datum)
		const auto g = RouteGraph::FromGeoJSON(
			graph_text_, default_lane_offset_, mrpt::topography::TGeodeticCoords(), frame_id_map_);
		RCLCPP_INFO(
			get_logger(), "Loaded route graph '%s': %zu nodes, %zu edges", graph_file_.c_str(),
			g.nodes().size(), g.edges().size());
		for (const auto& w : g.warnings())
		{
			RCLCPP_WARN(get_logger(), "%s", w.c_str());
		}
		if (geodetic_graph_)
		{
			graph_frame_ = frame_id_enu_;
		}
		else
		{
			graph_frame_ = g.frame();
			graph_ = std::make_shared<const RouteGraph>(g);
		}
	}
	catch (const std::exception& e)
	{
		RCLCPP_FATAL(get_logger(), "Cannot load '%s': %s", graph_file_.c_str(), e.what());
		throw;
	}
	if (geodetic_graph_ && topic_georef_sub_.empty())
	{
		throw std::runtime_error("mrpt_route_planner: a geodetic graph needs 'topic_georef_sub'");
	}

	tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
	tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

	const auto latched = rclcpp::QoS(1).transient_local().reliable();
	pub_route_ = create_publisher<nav_msgs::msg::Path>("~/route", latched);
	pub_roads_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/roads", latched);
	// (published once its pose in the route frame is known, and when it changes)
	roads_timer_ = create_wall_timer(1s, [this]() { updateRoads(); });
	if (!graph_)
	{
		RCLCPP_INFO(
			get_logger(), "Geodetic route graph: waiting for a geo-reference on '%s'",
			topic_georef_sub_.c_str());
		sub_georef_ = create_subscription<mrpt_nav_interfaces::msg::GeoreferencingMetadata>(
			topic_georef_sub_, latched,
			[this](const mrpt_nav_interfaces::msg::GeoreferencingMetadata::SharedPtr msg)
			{ onGeoreference(*msg); });
	}

	if (!topic_goal_sub_.empty())
	{
		sub_goal_ = create_subscription<geometry_msgs::msg::PoseStamped>(
			topic_goal_sub_, 10,
			[this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
			{ startRoute(*msg, nullptr); });
	}

	if (roadAlignment())
	{
		alignment_ = RoadAlignment(alignment_params_);
		tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
		// (on the ROS clock, as the stamps of the road center points)
		alignment_timer_ = rclcpp::create_timer(
			this, get_clock(), std::chrono::nanoseconds(50ms), [this]() { publishAlignment(); });
		sub_road_center_ = create_subscription<geometry_msgs::msg::PointStamped>(
			topic_road_center_sub_, rclcpp::SensorDataQoS(),
			[this](const geometry_msgs::msg::PointStamped::SharedPtr msg) { onRoadCenter(*msg); });
		RCLCPP_INFO(
			get_logger(), "Road alignment from '%s': routes sent in '%s'",
			topic_road_center_sub_.c_str(), frame_id_road_aligned_.c_str());
	}

	planner_client_ = rclcpp_action::create_client<NavigateWaypoints>(this, planner_action_);

	action_server_ = rclcpp_action::create_server<NavigateGoal>(
		this, "~/navigate_goal",
		[](const rclcpp_action::GoalUUID&, std::shared_ptr<const NavigateGoal::Goal>)
		{ return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; },
		[this](const std::shared_ptr<GoalHandleNavigateGoal> handle)
		{
			std::shared_ptr<PlannerGoalHandle> plannerGoal;
			{
				std::lock_guard<std::mutex> lck(mtx_);
				if (active_goal_ == handle)
				{
					plannerGoal = planner_goal_;
				}
			}
			// (if not sent yet, it is canceled once the planner accepts it)
			if (plannerGoal)
			{
				cancelPlannerGoal(plannerGoal);
			}
			return rclcpp_action::CancelResponse::ACCEPT;
		},
		[this](const std::shared_ptr<GoalHandleNavigateGoal> handle)
		{ startRoute(handle->get_goal()->target, handle); });

	updateRoads();
}

std::shared_ptr<const RouteGraph> RoutePlannerNode::graph() const
{
	std::lock_guard<std::mutex> lck(graph_mtx_);
	return graph_;
}

void RoutePlannerNode::onGeoreference(const mrpt_nav_interfaces::msg::GeoreferencingMetadata& msg)
{
	if (!msg.valid)
	{
		// (e.g. the map changed to one without geo-reference): the graph placed
		// with the previous datum, if any, is not valid anymore.
		bool withdrawn = false;
		{
			std::lock_guard<std::mutex> lck(graph_mtx_);
			withdrawn = graph_ != nullptr;
			graph_.reset();
			datum_.reset();
		}
		if (withdrawn)
		{
			RCLCPP_WARN(
				get_logger(), "The geo-reference is not valid anymore: no routes until a new one");
			visualization_msgs::msg::Marker m;
			m.action = visualization_msgs::msg::Marker::DELETEALL;
			visualization_msgs::msg::MarkerArray roads;
			roads.markers.push_back(m);
			pub_roads_->publish(roads);
			roads_graph_.reset();
		}
		return;
	}
	const mrpt::topography::TGeodeticCoords datum(msg.latitude, msg.longitude, msg.height);
	{
		std::lock_guard<std::mutex> lck(graph_mtx_);
		if (datum_ && datum_->lat.decimal_value == datum.lat.decimal_value &&
			datum_->lon.decimal_value == datum.lon.decimal_value && datum_->height == datum.height)
		{
			return;	 // the same datum (only enu -> map may change, through TF)
		}
	}
	const auto g = std::make_shared<const RouteGraph>(
		RouteGraph::FromGeoJSON(graph_text_, default_lane_offset_, datum, frame_id_map_));
	{
		std::lock_guard<std::mutex> lck(graph_mtx_);
		graph_ = g;
		datum_ = datum;
	}
	RCLCPP_INFO(
		get_logger(), "Route graph placed in '%s' (datum: lat=%.9f lon=%.9f h=%.3f)",
		graph_frame_.c_str(), msg.latitude, msg.longitude, msg.height);
	updateRoads();
}

void RoutePlannerNode::updateRoads()
{
	const auto graph = this->graph();
	std::string tfError;
	const auto gp = graphPose(tfError);
	if (!graph || !gp)
	{
		return;
	}
	if (graph == roads_graph_ && roads_pose_ &&
		(TPoint2D(gp->x, gp->y) - TPoint2D(roads_pose_->x, roads_pose_->y)).norm() < 0.05 &&
		std::abs(mrpt::math::wrapToPi(gp->phi - roads_pose_->phi)) < 1e-4)
	{
		return;
	}
	roads_graph_ = graph;
	roads_pose_ = gp;

	visualization_msgs::msg::Marker m;
	// In the frame of the routes, where the graph keeps its coordinates:
	m.header.frame_id = routeFrame();
	m.header.stamp = now();
	m.frame_locked = true;	// (that frame moves with the road alignment)
	m.ns = "roads";
	m.id = 0;
	m.type = visualization_msgs::msg::Marker::LINE_LIST;
	m.action = visualization_msgs::msg::Marker::ADD;
	// Points relative to a local origin, as viewers draw them in single precision
	// (e.g. UTM coordinates would lose decimeters):
	const TPoint2D origin =
		graph->nodes().empty() ? TPoint2D(0, 0) : gp->composePoint(graph->nodes().front());
	m.pose.position.x = origin.x;
	m.pose.position.y = origin.y;
	m.pose.orientation.w = 1.0;
	m.scale.x = 1.0;
	m.color.r = 1.0f;
	m.color.g = 0.85f;
	m.color.b = 0.3f;
	m.color.a = 0.8f;
	for (const auto& [a, b] : graph->segments())
	{
		for (const auto n : {a, b})
		{
			const auto pt = gp->composePoint(graph->nodes()[n]);
			geometry_msgs::msg::Point p;
			p.x = pt.x - origin.x;
			p.y = pt.y - origin.y;
			m.points.push_back(p);
		}
	}
	visualization_msgs::msg::MarkerArray msg;
	msg.markers.push_back(m);
	pub_roads_->publish(msg);
}

std::optional<TPose2D> RoutePlannerNode::graphPose(std::string& error) const
{
	if (graph_frame_ == frame_id_map_)
	{
		return TPose2D(0, 0, 0);
	}
	try
	{
		// Planar: both frames must share the vertical (e.g. leveled ones):
		const auto tf =
			tf_buffer_->lookupTransform(frame_id_map_, graph_frame_, tf2::TimePointZero);
		const auto& t = tf.transform.translation;
		return TPose2D(t.x, t.y, yawFromQuaternion(tf.transform.rotation));
	}
	catch (const tf2::TransformException& e)
	{
		error = e.what();
		return std::nullopt;
	}
}

std::optional<TPose2D> RoutePlannerNode::robotPose(double& speed, std::string& error) const
{
	speed = 0;
	geometry_msgs::msg::TransformStamped tf;
	try
	{
		tf = tf_buffer_->lookupTransform(routeFrame(), frame_id_robot_, tf2::TimePointZero);
	}
	catch (const tf2::TransformException& e)
	{
		error = "no robot pose ('" + routeFrame() + "' -> '" + frame_id_robot_ + "'): " + e.what();
		return std::nullopt;
	}
	// (a zero stamp: only static transforms)
	const rclcpp::Time stamp(tf.header.stamp, get_clock()->get_clock_type());
	if (robot_pose_max_age_ > 0 && stamp.nanoseconds() != 0)
	{
		const double age = (now() - stamp).seconds();
		if (age > robot_pose_max_age_)
		{
			error = "the robot pose ('" + routeFrame() + "' -> '" + frame_id_robot_ + "') is " +
					std::to_string(age) +
					" s old (robot_pose_max_age: " + std::to_string(robot_pose_max_age_) + ")";
			return std::nullopt;
		}
	}
	const auto& t = tf.transform.translation;
	const TPose2D pose(t.x, t.y, yawFromQuaternion(tf.transform.rotation));

	// Speed, from the pose a moment before (none if it is not known):
	try
	{
		constexpr double dt = 0.5;
		const auto t1 = tf2_ros::fromMsg(tf.header.stamp);
		const auto tf0 = tf_buffer_->lookupTransform(
			routeFrame(), frame_id_robot_, t1 - tf2::durationFromSec(dt));
		speed =
			std::hypot(t.x - tf0.transform.translation.x, t.y - tf0.transform.translation.y) / dt;
	}
	catch (const tf2::TransformException&)
	{
	}
	return pose;
}

geometry_msgs::msg::TransformStamped RoutePlannerNode::lookupTransformAt(
	const std::string& target, const std::string& source,
	const builtin_interfaces::msg::Time& stamp) const
{
	try
	{
		return tf_buffer_->lookupTransform(target, source, tf2_ros::fromMsg(stamp));
	}
	catch (const tf2::ExtrapolationException&)
	{
		const auto latest = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
		const double ahead = (rclcpp::Time(stamp) - rclcpp::Time(latest.header.stamp)).seconds();
		if (ahead >= 0 && ahead <= MAX_TF_DELAY)
		{
			return latest;
		}
		throw;
	}
}

void RoutePlannerNode::onRoadCenter(const geometry_msgs::msg::PointStamped& msg)
{
	fuseRoadCenter(msg);

	std::lock_guard<std::mutex> lck(alignment_mtx_);
	const auto t = alignment_.offsetAt(now().seconds());
	RCLCPP_INFO_THROTTLE(
		get_logger(), *get_clock(), 30000,
		"Road alignment: (%.2f, %.2f) m, sigma across the road %.2f m (points: %zu used, %zu "
		"rejected, %zu without TF)",
		t.x, t.y, alignment_.sigma(lastRoadNormal_), alignmentAccepted_, alignmentRejected_,
		alignmentDropped_);
}

void RoutePlannerNode::fuseRoadCenter(const geometry_msgs::msg::PointStamped& msg)
{
	const auto g = graph();
	std::string tfError;
	const auto gp = graphPose(tfError);
	if (!g || !gp)
	{
		return;
	}
	geometry_msgs::msg::PointStamped c;
	TPoint2D robot;
	double heading = 0;
	try
	{
		tf2::doTransform(
			msg, c, lookupTransformAt(frame_id_map_, msg.header.frame_id, msg.header.stamp));
		const auto tf = lookupTransformAt(frame_id_map_, frame_id_robot_, msg.header.stamp);
		robot = TPoint2D(tf.transform.translation.x, tf.transform.translation.y);
		heading = yawFromQuaternion(tf.transform.rotation);
	}
	catch (const tf2::TransformException& e)
	{
		{
			std::lock_guard<std::mutex> lck(alignment_mtx_);
			alignmentDropped_++;
		}
		RCLCPP_WARN_THROTTLE(
			get_logger(), *get_clock(), 5000, "Road center point ignored: %s", e.what());
		return;
	}

	std::lock_guard<std::mutex> lck(alignment_mtx_);
	// Views of the same spot are not independent: one per meter driven
	constexpr double minTravel = 1.0;
	if (lastAlignmentPos_ && (robot - *lastAlignmentPos_).norm() < minTravel)
	{
		return;
	}
	// Only after driving forward and straight for a while: while turning or
	// maneuvering, the road under the camera and its center are ambiguous.
	constexpr double maxTurn = 5.0 * M_PI / 180.0;	// per meter
	constexpr double minStraight = 3.0;	 // [m]
	if (lastAlignmentPos_)
	{
		const TPoint2D step = robot - *lastAlignmentPos_;
		const bool forward = step.x * std::cos(heading) + step.y * std::sin(heading) > 0;
		const double turn = std::abs(mrpt::math::wrapToPi(heading - lastAlignmentHeading_));
		const bool straight = forward && turn < maxTurn * step.norm();
		straightTravel_ = straight ? straightTravel_ + step.norm() : 0.0;
	}
	lastAlignmentPos_ = robot;
	lastAlignmentHeading_ = heading;
	if (straightTravel_ < minStraight)
	{
		return;
	}

	// The road under the corrected point, in the direction of the robot:
	const TPoint2D pt(c.point.x, c.point.y);
	const double time = rclcpp::Time(msg.header.stamp).seconds();
	const auto t = alignment_.offsetAt(time);
	const auto road = g->nearestRoad(gp->inverseComposePoint(pt - t), heading - gp->phi);
	if (!road)
	{
		return;
	}
	// The robot must be on the road it sees, near its lane (the road center is
	// lane_offset to its left):
	const TPoint2D left(-std::sin(heading), std::cos(heading));
	const double side = (pt.x - robot.x) * left.x + (pt.y - robot.y) * left.y;
	if (std::abs(side - road->lane_offset) > road_center_max_offset_)
	{
		return;
	}
	const double roadHeading = std::atan2(road->dir.y, road->dir.x) + gp->phi;
	// Along roads only: across them (turning, junctions) the center is ambiguous.
	constexpr double maxAngle = 30.0 * M_PI / 180.0;
	if (std::abs(std::cos(heading - roadHeading)) < std::cos(maxAngle))
	{
		return;
	}
	const TPoint2D dir(std::cos(roadHeading), std::sin(roadHeading));
	lastRoadNormal_ = TPoint2D(-dir.y, dir.x);
	if (alignment_.update(time, pt, gp->composePoint(road->pt), dir))
	{
		alignmentAccepted_++;
	}
	else
	{
		alignmentRejected_++;
	}
}

void RoutePlannerNode::publishAlignment()
{
	const rclcpp::Time t = now();
	TPoint2D target;
	{
		std::lock_guard<std::mutex> lck(alignment_mtx_);
		target = alignment_.offsetAt(t.seconds());
	}
	// Rate limited, so the routes being driven do not jump:
	const auto step = target - published_alignment_;
	if (road_alignment_max_rate_ > 0 && last_alignment_publish_)
	{
		const double maxStep =
			road_alignment_max_rate_ * std::max((t - *last_alignment_publish_).seconds(), 0.0);
		published_alignment_ += step.norm() > maxStep ? step * (maxStep / step.norm()) : step;
	}
	else
	{
		published_alignment_ = target;
	}
	last_alignment_publish_ = t;

	geometry_msgs::msg::TransformStamped tf;
	tf.header.stamp = t;
	tf.header.frame_id = frame_id_map_;
	tf.child_frame_id = frame_id_road_aligned_;
	tf.transform.translation.x = published_alignment_.x;
	tf.transform.translation.y = published_alignment_.y;
	tf.transform.rotation.w = 1.0;
	tf_broadcaster_->sendTransform(tf);
}

RoutePlannerNode::RoutePlan RoutePlannerNode::planRoute(
	const RouteGraph& graph, const TPose2D& robot, double speed, const TPoint2D& goal,
	const TPose2D& graphPose) const
{
	RoutePlan out;
	// Search in the graph frame:
	const auto robotInGraph = graphPose.inverseComposePoint(TPoint2D(robot.x, robot.y));
	const auto route = graph.route(
		TPose2D(robotInGraph.x, robotInGraph.y, robot.phi - graphPose.phi),
		graphPose.inverseComposePoint(goal), uturn_penalty_, start_snap_window_);
	if (!route)
	{
		return out;
	}
	out.lane = laneAlong(*route, 1.0, lane_smoothing_length_);
	for (auto& p : out.lane)
	{
		p = graphPose.composePoint(p);
	}
	const auto s = arcLengths(out.lane);
	const double total = s.empty() ? 0.0 : s.back();
	// Skip the part of the route the robot drives while a path is planned from
	// where it is going to be:
	const double s0 =
		std::min(std::abs(speed) * start_lookahead_time_ + 0.5 * waypoint_spacing_, 0.9 * total);
	const auto wps = waypointsAlong(out.lane, s0, waypoint_spacing_);

	out.waypoints.header.frame_id = routeFrame();
	out.waypoints.header.stamp = now();
	for (std::size_t i = 0; i < wps.size(); i++)
	{
		const bool last = (i + 1 == wps.size());
		// Free headings (the planner makes them face the next waypoint), but
		// filled in anyway, facing the next one (the last one, the arrival):
		const TPoint2D prev = (i > 0) ? wps[i - 1] : TPoint2D(robot.x, robot.y);
		const auto dir = last ? (wps[i] - prev) : (wps[i + 1] - wps[i]);
		mrpt_msgs::msg::Waypoint wp;
		wp.target.position.x = wps[i].x;
		wp.target.position.y = wps[i].y;
		wp.target.orientation = quaternionFromYaw(std::atan2(dir.y, dir.x));
		wp.ignore_heading = true;
		wp.allow_skip = !last;
		wp.allowed_distance =
			last ? final_waypoint_allowed_distance_ : mid_waypoints_allowed_distance_;
		wp.speed_ratio = last ? 0.0 : 1.0;
		out.waypoints.waypoints.push_back(wp);
	}
	return out;
}

void RoutePlannerNode::finishGoal(
	const std::shared_ptr<GoalHandleNavigateGoal>& handle, int8_t status, const std::string& reason,
	const std::string& message)
{
	if (!handle || !handle->is_active())
	{
		return;
	}
	auto result = std::make_shared<NavigateGoal::Result>();
	result->state.navigation_status = status;
	result->state.reason = reason;
	result->state.message = message;
	// (the action server may have dropped the goal already, e.g. at shutdown:
	// there is nobody to tell then)
	try
	{
		if (handle->is_canceling())
		{
			handle->canceled(result);
		}
		else
		{
			handle->abort(result);
		}
	}
	catch (const std::runtime_error&)
	{
	}
}

void RoutePlannerNode::cancelPlannerGoal(const std::shared_ptr<PlannerGoalHandle>& goal)
{
	try
	{
		planner_client_->async_cancel_goal(goal);
	}
	catch (const std::exception&)
	{
		// (already finished, or shutting down: nothing to cancel)
	}
}

void RoutePlannerNode::startRoute(
	const geometry_msgs::msg::PoseStamped& goal,
	const std::shared_ptr<GoalHandleNavigateGoal>& handle)
{
	using mrpt_nav_interfaces::msg::NavigationFinalStatus;
	const auto fail = [&](const std::string& reason, const std::string& message)
	{
		RCLCPP_ERROR(get_logger(), "Goal ignored: %s", message.c_str());
		finishGoal(handle, NavigationFinalStatus::STATUS_ERROR, reason, message);
	};

	// The goal, in the frame of the routes (an empty frame is frame_id_map), at
	// its stamp (or with the latest transform, if there is none then):
	const std::string& goalFrame =
		goal.header.frame_id.empty() ? frame_id_map_ : goal.header.frame_id;
	geometry_msgs::msg::PoseStamped goalInRouteFrame = goal;
	if (goalFrame != routeFrame())
	{
		try
		{
			geometry_msgs::msg::TransformStamped tf;
			try
			{
				tf = tf_buffer_->lookupTransform(
					routeFrame(), goalFrame, tf2_ros::fromMsg(goal.header.stamp));
			}
			catch (const tf2::TransformException&)
			{
				tf = tf_buffer_->lookupTransform(routeFrame(), goalFrame, tf2::TimePointZero);
			}
			tf2::doTransform(goal, goalInRouteFrame, tf);
		}
		catch (const tf2::TransformException& e)
		{
			fail(
				"invalid_goal", "cannot transform the goal from '" + goalFrame + "' to '" +
									routeFrame() + "': " + e.what());
			return;
		}
	}
	const TPoint2D goalPt(goalInRouteFrame.pose.position.x, goalInRouteFrame.pose.position.y);

	double speed = 0;
	std::string poseError;
	const auto robot = robotPose(speed, poseError);
	if (!robot)
	{
		fail("no_robot_pose", poseError);
		return;
	}
	const auto g = graph();
	if (!g)
	{
		fail(
			"planning_error", "no valid geo-reference to place the geodetic route graph (topic '" +
								  topic_georef_sub_ + "')");
		return;
	}
	std::string tfError;
	const auto gp = graphPose(tfError);
	if (!gp)
	{
		fail(
			"planning_error", "no transform from the route graph frame '" + graph_frame_ +
								  "' to '" + frame_id_map_ + "': " + tfError);
		return;
	}
	updateRoads();
	const double goalDistance = g->distanceTo(gp->inverseComposePoint(goalPt));
	if (goalDistance > max_distance_to_roads_)
	{
		fail(
			"invalid_goal", "the goal is " + std::to_string(goalDistance) +
								" m away from the roads (max_distance_to_roads: " +
								std::to_string(max_distance_to_roads_) + ")");
		return;
	}
	const double robotDistance =
		g->distanceTo(gp->inverseComposePoint(TPoint2D(robot->x, robot->y)));
	if (robotDistance > max_distance_to_roads_)
	{
		fail(
			"no_path", "the robot is " + std::to_string(robotDistance) +
						   " m away from the roads (max_distance_to_roads: " +
						   std::to_string(max_distance_to_roads_) + ")");
		return;
	}
	const auto plan = planRoute(*g, *robot, speed, goalPt, *gp);
	if (plan.waypoints.waypoints.empty())
	{
		fail("no_path", "there is no route along the roads to the goal");
		return;
	}
	if (!planner_client_->action_server_is_ready())
	{
		fail("planning_error", "the planner action server is not available: " + planner_action_);
		return;
	}

	nav_msgs::msg::Path path;
	path.header = plan.waypoints.header;
	const std::size_t n = plan.lane.size();
	for (std::size_t i = 0; i < n; i++)
	{
		const auto& p = plan.lane[i];
		const auto dir = plan.lane[std::min(i + 1, n - 1)] - plan.lane[i > 0 ? i - 1 : 0];
		geometry_msgs::msg::PoseStamped ps;
		ps.header = path.header;
		ps.pose.position.x = p.x;
		ps.pose.position.y = p.y;
		ps.pose.orientation = quaternionFromYaw(std::atan2(dir.y, dir.x));
		path.poses.push_back(ps);
	}
	pub_route_->publish(path);

	// This route replaces the current one, if any:
	std::shared_ptr<GoalHandleNavigateGoal> previous;
	std::shared_ptr<PlannerGoalHandle> previousPlannerGoal;
	uint64_t id = 0;
	{
		std::lock_guard<std::mutex> lck(mtx_);
		previous = active_goal_;
		previousPlannerGoal = planner_goal_;
		active_goal_ = handle;
		planner_goal_.reset();
		id = ++route_id_;
	}
	if (previous && previous != handle)
	{
		finishGoal(
			previous, NavigationFinalStatus::STATUS_CANCELLED, "replaced",
			"replaced by a new goal");
	}

	rclcpp_action::Client<NavigateWaypoints>::SendGoalOptions opts;
	opts.goal_response_callback =
		[this, id, previousPlannerGoal](const PlannerGoalHandle::SharedPtr& plannerGoal)
	{
		std::shared_ptr<GoalHandleNavigateGoal> h;
		bool replaced = false;
		{
			std::lock_guard<std::mutex> lck(mtx_);
			replaced = id != route_id_;
			if (!replaced)
			{
				planner_goal_ = plannerGoal;
				h = active_goal_;
			}
		}
		if (replaced)
		{
			// A newer route was sent meanwhile: stop this one, as nothing tracks it
			// (and the planner may reject the newer one).
			if (plannerGoal)
			{
				cancelPlannerGoal(plannerGoal);
			}
			else if (previousPlannerGoal)
			{
				// (it was rejected, so the planner still drives the route it replaced)
				cancelPlannerGoal(previousPlannerGoal);
			}
			return;
		}
		if (!plannerGoal)
		{
			RCLCPP_ERROR(get_logger(), "The planner rejected the route");
			// The previous route, if any, is not replaced by this one: stop it.
			if (previousPlannerGoal)
			{
				cancelPlannerGoal(previousPlannerGoal);
			}
			finishGoal(
				h, NavigationFinalStatus::STATUS_ERROR, "planning_error",
				"the planner rejected the route");
			return;
		}
		if (h && h->is_canceling())
		{
			cancelPlannerGoal(plannerGoal);
		}
	};
	opts.feedback_callback = [this, id](
								 PlannerGoalHandle::SharedPtr,
								 const std::shared_ptr<const NavigateWaypoints::Feedback> feedback)
	{
		std::shared_ptr<GoalHandleNavigateGoal> h;
		{
			std::lock_guard<std::mutex> lck(mtx_);
			if (id == route_id_)
			{
				h = active_goal_;
			}
		}
		if (h && h->is_active())
		{
			auto fb = std::make_shared<NavigateGoal::Feedback>();
			fb->state = feedback->state;
			try
			{
				h->publish_feedback(fb);
			}
			catch (const std::runtime_error&)
			{
				// (see finishGoal())
			}
		}
	};
	opts.result_callback = [this, id](const PlannerGoalHandle::WrappedResult& result)
	{ onPlannerResult(id, result); };

	NavigateWaypoints::Goal plannerGoal;
	plannerGoal.waypoints = plan.waypoints;
	plannerGoal.wait_if_blocked = wait_if_blocked_;
	planner_client_->async_send_goal(plannerGoal, opts);

	const auto s = arcLengths(plan.lane);
	RCLCPP_INFO(
		get_logger(), "Route to (%.1f, %.1f): %.0f m along the roads, %zu waypoints", goalPt.x,
		goalPt.y, s.empty() ? 0.0 : s.back(), plan.waypoints.waypoints.size());
}

void RoutePlannerNode::onPlannerResult(
	uint64_t routeId, const PlannerGoalHandle::WrappedResult& result)
{
	using mrpt_nav_interfaces::msg::NavigationFinalStatus;
	std::shared_ptr<GoalHandleNavigateGoal> h;
	{
		std::lock_guard<std::mutex> lck(mtx_);
		if (routeId != route_id_)
		{
			return;
		}
		h = active_goal_;
		active_goal_.reset();
		planner_goal_.reset();
	}
	auto res = std::make_shared<NavigateGoal::Result>();
	if (result.result)
	{
		res->state = result.result->state;
	}
	const bool ok = result.code == rclcpp_action::ResultCode::SUCCEEDED &&
					res->state.navigation_status == NavigationFinalStatus::STATUS_SUCCESS;
	const bool canceled = result.code == rclcpp_action::ResultCode::CANCELED;
	RCLCPP_INFO(
		get_logger(), "Route finished: %s%s%s",
		ok ? "SUCCEEDED" : (canceled ? "CANCELED" : "FAILED"),
		res->state.message.empty() ? "" : ": ", res->state.message.c_str());
	if (!h || !h->is_active())
	{
		return;
	}
	// (see finishGoal())
	try
	{
		if (ok)
		{
			h->succeed(res);
		}
		else if (h->is_canceling())
		{
			h->canceled(res);
		}
		else
		{
			if (res->state.navigation_status == NavigationFinalStatus::STATUS_SUCCESS)
			{
				res->state.navigation_status = NavigationFinalStatus::STATUS_ERROR;
			}
			h->abort(res);
		}
	}
	catch (const std::runtime_error&)
	{
	}
}

}  // namespace mrpt_route_planner

RCLCPP_COMPONENTS_REGISTER_NODE(mrpt_route_planner::RoutePlannerNode)
