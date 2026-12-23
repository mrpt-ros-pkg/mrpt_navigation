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
	waypoint_spacing_ = declare_parameter<double>("waypoint_spacing", waypoint_spacing_);
	mid_waypoints_allowed_distance_ = declare_parameter<double>(
		"mid_waypoints_allowed_distance", mid_waypoints_allowed_distance_);
	final_waypoint_allowed_distance_ = declare_parameter<double>(
		"final_waypoint_allowed_distance", final_waypoint_allowed_distance_);
	start_lookahead_time_ =
		declare_parameter<double>("start_lookahead_time", start_lookahead_time_);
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

	if (graph_file_.empty())
	{
		RCLCPP_FATAL(get_logger(), "Parameter 'graph_file' is required");
		throw std::runtime_error("mrpt_route_planner: missing 'graph_file'");
	}
	if (waypoint_spacing_ <= 0)
	{
		throw std::runtime_error("mrpt_route_planner: 'waypoint_spacing' must be positive");
	}
	try
	{
		graph_text_ = RouteGraph::ReadFile(graph_file_);
		geodetic_graph_ = RouteGraph::FrameOfGeoJSON(graph_text_) == GEODETIC_FRAME;
		// (geodetic graphs are only checked here: they are placed once there is a datum)
		const auto g = RouteGraph::FromGeoJSON(
			graph_text_, default_lane_offset_, mrpt::topography::TGeodeticCoords());
		RCLCPP_INFO(
			get_logger(), "Loaded route graph '%s': %zu nodes, %zu edges", graph_file_.c_str(),
			g.nodes().size(), g.edges().size());
		if (geodetic_graph_)
		{
			graph_frame_ = frame_id_enu_;
		}
		else
		{
			graph_frame_ = g.frame().empty() ? frame_id_map_ : g.frame();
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
	if (graph_)
	{
		publishRoads(*graph_);
	}
	else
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
		alignment_timer_ = create_timer(50ms, [this]() { publishAlignment(); });
		sub_road_center_ = create_subscription<geometry_msgs::msg::PointStamped>(
			topic_road_center_sub_, 10,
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
				planner_client_->async_cancel_goal(plannerGoal);
			}
			return rclcpp_action::CancelResponse::ACCEPT;
		},
		[this](const std::shared_ptr<GoalHandleNavigateGoal> handle)
		{ startRoute(handle->get_goal()->target, handle); });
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
		RouteGraph::FromGeoJSON(graph_text_, default_lane_offset_, datum));
	{
		std::lock_guard<std::mutex> lck(graph_mtx_);
		graph_ = g;
		datum_ = datum;
	}
	RCLCPP_INFO(
		get_logger(), "Route graph placed in '%s' (datum: lat=%.9f lon=%.9f h=%.3f)",
		graph_frame_.c_str(), msg.latitude, msg.longitude, msg.height);
	publishRoads(*g);
}

void RoutePlannerNode::publishRoads(const RouteGraph& graph)
{
	visualization_msgs::msg::Marker m;
	m.header.frame_id = graph_frame_;
	m.header.stamp = now();
	m.ns = "roads";
	m.id = 0;
	m.type = visualization_msgs::msg::Marker::LINE_LIST;
	m.action = visualization_msgs::msg::Marker::ADD;
	// Points relative to a local origin, as viewers draw them in single precision
	// (e.g. UTM coordinates would lose decimeters):
	const TPoint2D origin = graph.nodes().empty() ? TPoint2D(0, 0) : graph.nodes().front();
	m.pose.position.x = origin.x;
	m.pose.position.y = origin.y;
	m.pose.orientation.w = 1.0;
	m.scale.x = 1.0;
	m.color.r = 1.0f;
	m.color.g = 0.85f;
	m.color.b = 0.3f;
	m.color.a = 0.8f;
	for (const auto& [a, b] : graph.segments())
	{
		for (const auto n : {a, b})
		{
			geometry_msgs::msg::Point p;
			p.x = graph.nodes()[n].x - origin.x;
			p.y = graph.nodes()[n].y - origin.y;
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

std::optional<TPose2D> RoutePlannerNode::robotPose(double& speed) const
{
	speed = 0;
	geometry_msgs::msg::TransformStamped tf;
	try
	{
		tf = tf_buffer_->lookupTransform(routeFrame(), frame_id_robot_, tf2::TimePointZero);
	}
	catch (const tf2::TransformException& e)
	{
		RCLCPP_ERROR(
			get_logger(), "No robot pose ('%s' -> '%s'): %s", routeFrame().c_str(),
			frame_id_robot_.c_str(), e.what());
		return std::nullopt;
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

void RoutePlannerNode::onRoadCenter(const geometry_msgs::msg::PointStamped& msg)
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
		const auto stamp = tf2_ros::fromMsg(msg.header.stamp);
		tf2::doTransform(
			msg, c, tf_buffer_->lookupTransform(frame_id_map_, msg.header.frame_id, stamp));
		const auto tf = tf_buffer_->lookupTransform(frame_id_map_, frame_id_robot_, stamp);
		robot = TPoint2D(tf.transform.translation.x, tf.transform.translation.y);
		heading = yawFromQuaternion(tf.transform.rotation);
	}
	catch (const tf2::TransformException& e)
	{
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
	// The robot must be on the road it sees:
	const TPoint2D pt(c.point.x, c.point.y);
	const TPoint2D left(-std::sin(heading), std::cos(heading));
	if (std::abs((pt.x - robot.x) * left.x + (pt.y - robot.y) * left.y) > road_center_max_offset_)
	{
		return;
	}

	// The road under the corrected point, in the direction of the robot:
	const auto& t = alignment_.offset();
	const auto road = g->nearestRoad(gp->inverseComposePoint(pt - t), heading - gp->phi);
	if (!road)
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
	const double time = rclcpp::Time(msg.header.stamp).seconds();
	if (alignment_.update(time, pt, gp->composePoint(road->pt), dir))
	{
		alignmentAccepted_++;
	}
	else
	{
		alignmentRejected_++;
	}
	RCLCPP_INFO_THROTTLE(
		get_logger(), *get_clock(), 10000,
		"Road alignment: (%.2f, %.2f) m, sigma across the road %.2f m (%zu points, %zu rejected)",
		t.x, t.y, alignment_.sigma(TPoint2D(-dir.y, dir.x)), alignmentAccepted_,
		alignmentRejected_);
}

void RoutePlannerNode::publishAlignment()
{
	geometry_msgs::msg::TransformStamped tf;
	tf.header.stamp = now();
	tf.header.frame_id = frame_id_map_;
	tf.child_frame_id = frame_id_road_aligned_;
	{
		std::lock_guard<std::mutex> lck(alignment_mtx_);
		tf.transform.translation.x = alignment_.offset().x;
		tf.transform.translation.y = alignment_.offset().y;
	}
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
		graphPose.inverseComposePoint(goal), uturn_penalty_);
	if (!route)
	{
		return out;
	}
	out.lane = laneAlong(*route);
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
	if (handle->is_canceling())
	{
		handle->canceled(result);
	}
	else
	{
		handle->abort(result);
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

	// The goal, in frame_id_map (empty frame: already there):
	geometry_msgs::msg::PoseStamped goalInMap = goal;
	if (!goal.header.frame_id.empty() && goal.header.frame_id != frame_id_map_)
	{
		try
		{
			const auto tf = tf_buffer_->lookupTransform(
				frame_id_map_, goal.header.frame_id, tf2::TimePointZero);
			tf2::doTransform(goal, goalInMap, tf);
		}
		catch (const tf2::TransformException& e)
		{
			fail(
				"invalid_goal", "cannot transform the goal from '" + goal.header.frame_id +
									"' to '" + frame_id_map_ + "': " + e.what());
			return;
		}
	}
	const TPoint2D goalPt(goalInMap.pose.position.x, goalInMap.pose.position.y);

	double speed = 0;
	const auto robot = robotPose(speed);
	if (!robot)
	{
		fail("no_robot_pose", "the robot pose is not known");
		return;
	}
	const auto g = graph();
	if (!g)
	{
		fail(
			"planning_error", "no geo-reference yet to place the geodetic route graph (topic '" +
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
	uint64_t id = 0;
	{
		std::lock_guard<std::mutex> lck(mtx_);
		previous = active_goal_;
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
	opts.goal_response_callback = [this, id](const PlannerGoalHandle::SharedPtr& plannerGoal)
	{
		std::shared_ptr<GoalHandleNavigateGoal> h;
		{
			std::lock_guard<std::mutex> lck(mtx_);
			if (id != route_id_)
			{
				return;	 // (the planner replaces it by the newer one)
			}
			planner_goal_ = plannerGoal;
			h = active_goal_;
		}
		if (!plannerGoal)
		{
			RCLCPP_ERROR(get_logger(), "The planner rejected the route");
			finishGoal(
				h, NavigationFinalStatus::STATUS_ERROR, "planning_error",
				"the planner rejected the route");
			return;
		}
		if (h && h->is_canceling())
		{
			planner_client_->async_cancel_goal(plannerGoal);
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
			h->publish_feedback(fb);
		}
	};
	opts.result_callback = [this, id](const PlannerGoalHandle::WrappedResult& result)
	{ onPlannerResult(id, result); };

	NavigateWaypoints::Goal plannerGoal;
	plannerGoal.waypoints = plan.waypoints;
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

}  // namespace mrpt_route_planner

RCLCPP_COMPONENTS_REGISTER_NODE(mrpt_route_planner::RoutePlannerNode)
