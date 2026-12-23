/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

// Integration test of the node with TF and a fake planner action server: goals
// (action and topic) become waypoint sequences along the right lane, and the
// planner result, a replacing goal or a cancel request end the action goal.
// Geodetic graphs are placed with a geo-reference and the enu frame from TF.
// Road center points move the road aligned frame.

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <mrpt_route_planner/mrpt_route_planner_node.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using mrpt_nav_interfaces::msg::NavigationFinalStatus;
using NavigateGoal = mrpt_nav_interfaces::action::NavigateGoal;
using NavigateWaypoints = mrpt_nav_interfaces::action::NavigateWaypoints;

namespace
{
// A "T" of two-way roads: 0 (0,0) - 1 (50,0) - 2 (100,0), and 1 - 3 (50,50),
// lanes 1 m to the right.
const char* GRAPH = R"({"type": "FeatureCollection", "features": [
{"type": "Feature", "properties": {"id": 0, "frame": "map"}, "geometry": {"type": "Point", "coordinates": [0, 0]}},
{"type": "Feature", "properties": {"id": 1, "frame": "map"}, "geometry": {"type": "Point", "coordinates": [50, 0]}},
{"type": "Feature", "properties": {"id": 2, "frame": "map"}, "geometry": {"type": "Point", "coordinates": [100, 0]}},
{"type": "Feature", "properties": {"id": 3, "frame": "map"}, "geometry": {"type": "Point", "coordinates": [50, 50]}},
{"type": "Feature", "properties": {"id": 10, "startid": 0, "endid": 1, "metadata": {"lane_offset": 1.0}}, "geometry": {"type": "MultiLineString", "coordinates": [[[0, 0], [50, 0]]]}},
{"type": "Feature", "properties": {"id": 11, "startid": 1, "endid": 0, "metadata": {"lane_offset": 1.0}}, "geometry": {"type": "MultiLineString", "coordinates": [[[50, 0], [0, 0]]]}},
{"type": "Feature", "properties": {"id": 12, "startid": 1, "endid": 2, "metadata": {"lane_offset": 1.0}}, "geometry": {"type": "MultiLineString", "coordinates": [[[50, 0], [100, 0]]]}},
{"type": "Feature", "properties": {"id": 13, "startid": 2, "endid": 1, "metadata": {"lane_offset": 1.0}}, "geometry": {"type": "MultiLineString", "coordinates": [[[100, 0], [50, 0]]]}},
{"type": "Feature", "properties": {"id": 14, "startid": 1, "endid": 3, "metadata": {"lane_offset": 1.0}}, "geometry": {"type": "MultiLineString", "coordinates": [[[50, 0], [50, 50]]]}},
{"type": "Feature", "properties": {"id": 15, "startid": 3, "endid": 1, "metadata": {"lane_offset": 1.0}}, "geometry": {"type": "MultiLineString", "coordinates": [[[50, 50], [50, 0]]]}}
]})";

// A two-way road 100 m long toward the East, from the datum below, in geodetic
// coordinates (WGS84 [lon, lat]), lane 1 m to the right:
const char* GEODETIC_GRAPH = R"({"type": "FeatureCollection", "features": [
{"type": "Feature", "properties": {"id": 0, "frame": "wgs84"}, "geometry": {"type": "Point", "coordinates": [-2.0, 37.6]}},
{"type": "Feature", "properties": {"id": 1, "frame": "wgs84"}, "geometry": {"type": "Point", "coordinates": [-1.9988677337, 37.5999999946]}},
{"type": "Feature", "properties": {"id": 10, "startid": 0, "endid": 1, "metadata": {"lane_offset": 1.0}}, "geometry": {"type": "MultiLineString", "coordinates": [[[-2.0, 37.6], [-1.9988677337, 37.5999999946]]]}},
{"type": "Feature", "properties": {"id": 11, "startid": 1, "endid": 0, "metadata": {"lane_offset": 1.0}}, "geometry": {"type": "MultiLineString", "coordinates": [[[-1.9988677337, 37.5999999946], [-2.0, 37.6]]]}}
]})";
constexpr double DATUM_LAT = 37.6;
constexpr double DATUM_LON = -2.0;
constexpr double DATUM_HEIGHT = 800.0;

const std::string PLANNER_ACTION = "/test_route_fake_planner/navigate_waypoints";
const std::string GOAL_TOPIC = "/test_route_planner_goal";
const std::string GEOREF_TOPIC = "/test_route_planner_georef";
const std::string ROAD_CENTER_TOPIC = "/test_route_planner_road_center";

/** NavigateWaypoints server which records the sequences, and after `delay`
 *  sends one feedback and succeeds (or ends canceled, if asked to). With
 *  `reject`, it rejects new goals, and so it does from the `rejectFrom`-th one
 *  (counting from 0). */
class FakePlanner
{
   public:
	using Handle = rclcpp_action::ServerGoalHandle<NavigateWaypoints>;

	explicit FakePlanner(const rclcpp::Node::SharedPtr& node) : node_(node)
	{
		server_ = rclcpp_action::create_server<NavigateWaypoints>(
			node_, PLANNER_ACTION,
			[this](const rclcpp_action::GoalUUID&, std::shared_ptr<const NavigateWaypoints::Goal>)
			{
				const bool rejected = reject || requests_++ >= rejectFrom;
				return rejected ? rclcpp_action::GoalResponse::REJECT
								: rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
			},
			[](const std::shared_ptr<Handle>) { return rclcpp_action::CancelResponse::ACCEPT; },
			[this](const std::shared_ptr<Handle> h)
			{
				received.push_back(h->get_goal()->waypoints);
				pending_.push_back({h, node_->now()});
			});
		timer_ = node_->create_wall_timer(20ms, [this]() { process(); });
	}

	std::vector<mrpt_msgs::msg::WaypointSequence> received;
	rclcpp::Duration delay = rclcpp::Duration::from_seconds(0.2);
	bool reject = false;
	int rejectFrom = std::numeric_limits<int>::max();
	int canceled = 0;

   private:
	void process()
	{
		std::vector<std::pair<std::shared_ptr<Handle>, rclcpp::Time>> keep;
		for (const auto& [h, t] : pending_)
		{
			if (!h->is_active())
			{
				continue;
			}
			auto res = std::make_shared<NavigateWaypoints::Result>();
			if (h->is_canceling())
			{
				res->state.navigation_status = NavigationFinalStatus::STATUS_CANCELLED;
				h->canceled(res);
				canceled++;
				continue;
			}
			if (node_->now() - t < delay)
			{
				keep.emplace_back(h, t);
				continue;
			}
			auto fb = std::make_shared<NavigateWaypoints::Feedback>();
			fb->state.total_waypoints =
				static_cast<int16_t>(h->get_goal()->waypoints.waypoints.size());
			h->publish_feedback(fb);
			res->state.navigation_status = NavigationFinalStatus::STATUS_SUCCESS;
			res->state.reason = "reached";
			h->succeed(res);
		}
		pending_ = keep;
	}

	rclcpp::Node::SharedPtr node_;
	rclcpp_action::Server<NavigateWaypoints>::SharedPtr server_;
	rclcpp::TimerBase::SharedPtr timer_;
	std::vector<std::pair<std::shared_ptr<Handle>, rclcpp::Time>> pending_;
	int requests_ = 0;
};

class RoutePlannerNodeTest : public ::testing::Test
{
   protected:
	static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
	static void TearDownTestSuite() { rclcpp::shutdown(); }

	virtual const char* graphText() const { return GRAPH; }
	virtual std::vector<rclcpp::Parameter> extraParameters() const { return {}; }

	void SetUp() override
	{
		graphFile_ = (std::filesystem::temp_directory_path() /
					  ("test_route_planner_" + std::to_string(getpid()) + ".geojson"))
						 .string();
		std::ofstream(graphFile_) << graphText();

		std::vector<rclcpp::Parameter> params = {
			{"graph_file", graphFile_},
			{"frame_id_map", std::string("map")},
			{"frame_id_robot", std::string("base_link")},
			{"planner_action", PLANNER_ACTION},
			{"topic_goal_sub", GOAL_TOPIC},
			{"topic_georef_sub", GEOREF_TOPIC},
		};
		for (const auto& p : extraParameters())
		{
			params.push_back(p);
		}
		rclcpp::NodeOptions opts;
		opts.parameter_overrides(params);
		routePlanner_ = std::make_shared<mrpt_route_planner::RoutePlannerNode>(opts);
		helper_ = std::make_shared<rclcpp::Node>("test_route_planner_helper");
		plannerNode_ = std::make_shared<rclcpp::Node>("test_route_fake_planner");
		planner_ = std::make_unique<FakePlanner>(plannerNode_);

		// The robot at (10, 0), heading +X:
		tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(helper_);
		tf_->sendTransform(transform(helper_, "map", "base_link", 10.0, 0.0, 0.0));

		client_ = rclcpp_action::create_client<NavigateGoal>(
			helper_, "/mrpt_route_planner_node/navigate_goal");
		exec_.add_node(routePlanner_);
		exec_.add_node(helper_);
		exec_.add_node(plannerNode_);
		ASSERT_TRUE(spinUntil([this]() { return client_->action_server_is_ready(); }, 10s));
		// TF and the planner server, seen from the route planner:
		spinFor(1s);
	}

	void TearDown() override
	{
		exec_.remove_node(routePlanner_);
		exec_.remove_node(helper_);
		exec_.remove_node(plannerNode_);
		std::filesystem::remove(graphFile_);
	}

	bool spinUntil(const std::function<bool()>& done, std::chrono::milliseconds timeout)
	{
		const auto t0 = std::chrono::steady_clock::now();
		while (!done())
		{
			if (std::chrono::steady_clock::now() - t0 > timeout)
			{
				return false;
			}
			exec_.spin_some(20ms);
			std::this_thread::sleep_for(5ms);
		}
		return true;
	}

	void spinFor(std::chrono::milliseconds t)
	{
		spinUntil([]() { return false; }, t);
	}

	using ClientGoalHandle = rclcpp_action::ClientGoalHandle<NavigateGoal>;

	struct Outcome
	{
		std::optional<ClientGoalHandle::WrappedResult> result;
		int feedbacks = 0;
		ClientGoalHandle::SharedPtr handle;
	};

	/** Sends a goal at (x, y) in `frame`, returning where its outcome will be. */
	std::shared_ptr<Outcome> sendGoal(double x, double y, const std::string& frame = "map")
	{
		auto out = std::make_shared<Outcome>();
		NavigateGoal::Goal goal;
		goal.target.header.frame_id = frame;
		goal.target.pose.position.x = x;
		goal.target.pose.position.y = y;
		goal.target.pose.orientation.w = 1.0;
		rclcpp_action::Client<NavigateGoal>::SendGoalOptions opts;
		opts.goal_response_callback = [out](const ClientGoalHandle::SharedPtr& h)
		{ out->handle = h; };
		opts.feedback_callback =
			[out](ClientGoalHandle::SharedPtr, const std::shared_ptr<const NavigateGoal::Feedback>)
		{ out->feedbacks++; };
		opts.result_callback = [out](const ClientGoalHandle::WrappedResult& r) { out->result = r; };
		client_->async_send_goal(goal, opts);
		return out;
	}

	/** Sends two goals, the second route reaching the planner before it answers
	 *  the first one (it is not spun meanwhile). */
	std::pair<std::shared_ptr<Outcome>, std::shared_ptr<Outcome>> sendTwoQuickGoals()
	{
		exec_.remove_node(plannerNode_);
		const auto first = sendGoal(90.0, 0.0);
		const auto second = sendGoal(50.0, 40.0);
		// (the first goal is replaced once the second route was sent)
		const bool sent = spinUntil([&]() { return first->result.has_value(); }, 5s);
		exec_.add_node(plannerNode_);
		EXPECT_TRUE(sent);
		return {first, second};
	}

	static geometry_msgs::msg::TransformStamped transform(
		const rclcpp::Node::SharedPtr& node, const std::string& parent, const std::string& child,
		double x, double y, double yaw)
	{
		geometry_msgs::msg::TransformStamped t;
		t.header.stamp = node->now();
		t.header.frame_id = parent;
		t.child_frame_id = child;
		t.transform.translation.x = x;
		t.transform.translation.y = y;
		t.transform.rotation.z = std::sin(0.5 * yaw);
		t.transform.rotation.w = std::cos(0.5 * yaw);
		return t;
	}

	std::string graphFile_;
	std::shared_ptr<mrpt_route_planner::RoutePlannerNode> routePlanner_;
	rclcpp::Node::SharedPtr helper_;
	rclcpp::Node::SharedPtr plannerNode_;
	std::unique_ptr<FakePlanner> planner_;
	std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_;
	rclcpp_action::Client<NavigateGoal>::SharedPtr client_;
	rclcpp::executors::SingleThreadedExecutor exec_;
};

}  // namespace

TEST_F(RoutePlannerNodeTest, ActionGoalAlongTheRightLane)
{
	const auto out = sendGoal(90.0, 2.0);
	ASSERT_TRUE(spinUntil([&]() { return out->result.has_value(); }, 10s));
	EXPECT_EQ(out->result->code, rclcpp_action::ResultCode::SUCCEEDED);
	EXPECT_EQ(out->result->result->state.navigation_status, NavigationFinalStatus::STATUS_SUCCESS);
	EXPECT_GE(out->feedbacks, 1);

	ASSERT_EQ(planner_->received.size(), 1u);
	const auto& seq = planner_->received.front();
	EXPECT_EQ(seq.header.frame_id, "map");
	ASSERT_GE(seq.waypoints.size(), 5u);
	for (const auto& wp : seq.waypoints)
	{
		// Ahead of the robot, in the right lane (driving toward +X):
		EXPECT_GT(wp.target.position.x, 10.0);
		EXPECT_NEAR(wp.target.position.y, -1.0, 1e-6);
		EXPECT_TRUE(wp.ignore_heading);
	}
	// The goal projected onto the lane:
	const auto& last = seq.waypoints.back();
	EXPECT_NEAR(last.target.position.x, 90.0, 1e-6);
	EXPECT_FALSE(last.allow_skip);
	EXPECT_DOUBLE_EQ(last.speed_ratio, 0.0);
	EXPECT_TRUE(seq.waypoints.front().allow_skip);
}

TEST_F(RoutePlannerNodeTest, TopicGoalAlongTheRoads)
{
	auto pub = helper_->create_publisher<geometry_msgs::msg::PoseStamped>(GOAL_TOPIC, 10);
	geometry_msgs::msg::PoseStamped goal;
	goal.header.frame_id = "map";
	goal.pose.position.x = 52.0;
	goal.pose.position.y = 40.0;
	goal.pose.orientation.w = 1.0;
	ASSERT_TRUE(spinUntil([&]() { return pub->get_subscription_count() > 0; }, 5s));
	pub->publish(goal);
	ASSERT_TRUE(spinUntil([&]() { return !planner_->received.empty(); }, 5s));
	const auto& last = planner_->received.front().waypoints.back();
	// Turning left at the junction, then in the right lane driving toward +Y:
	EXPECT_NEAR(last.target.position.x, 51.0, 1e-6);
	EXPECT_NEAR(last.target.position.y, 40.0, 1e-6);
}

TEST_F(RoutePlannerNodeTest, UnknownGoalFrame)
{
	const auto out = sendGoal(90.0, 0.0, "nonexistent_frame");
	ASSERT_TRUE(spinUntil([&]() { return out->result.has_value(); }, 5s));
	EXPECT_EQ(out->result->code, rclcpp_action::ResultCode::ABORTED);
	EXPECT_EQ(out->result->result->state.reason, "invalid_goal");
	EXPECT_TRUE(planner_->received.empty());
}

TEST_F(RoutePlannerNodeTest, FarFromTheRoads)
{
	// The goal 40 m away from the roads (max_distance_to_roads: 30 m):
	const auto goal = sendGoal(90.0, 40.0);
	ASSERT_TRUE(spinUntil([&]() { return goal->result.has_value(); }, 5s));
	EXPECT_EQ(goal->result->code, rclcpp_action::ResultCode::ABORTED);
	EXPECT_EQ(goal->result->result->state.reason, "invalid_goal");

	// The robot 40 m away:
	tf_->sendTransform(transform(helper_, "map", "base_link", 10.0, 40.0, 0.0));
	spinFor(500ms);
	const auto robot = sendGoal(90.0, 0.0);
	ASSERT_TRUE(spinUntil([&]() { return robot->result.has_value(); }, 5s));
	EXPECT_EQ(robot->result->code, rclcpp_action::ResultCode::ABORTED);
	EXPECT_EQ(robot->result->result->state.reason, "no_path");
	EXPECT_TRUE(planner_->received.empty());
}

TEST_F(RoutePlannerNodeTest, InvalidParameters)
{
	for (const auto& [name, value] : std::vector<std::pair<std::string, double>>{
			 {"uturn_penalty", -1.0},
			 {"road_alignment_time_constant", 0.0},
			 {"road_center_sigma", 0.0},
			 {"max_distance_to_roads", -5.0}})
	{
		rclcpp::NodeOptions opts;
		opts.parameter_overrides({{"graph_file", graphFile_}, {name, value}});
		EXPECT_THROW(mrpt_route_planner::RoutePlannerNode{opts}, std::invalid_argument) << name;
	}
}

TEST_F(RoutePlannerNodeTest, RejectedRouteStopsThePreviousOne)
{
	planner_->delay = rclcpp::Duration::from_seconds(5.0);
	const auto first = sendGoal(90.0, 0.0);
	ASSERT_TRUE(spinUntil([&]() { return planner_->received.size() == 1; }, 5s));
	spinFor(200ms);
	// The planner rejects the next route: the first one must not keep driving.
	planner_->reject = true;
	const auto second = sendGoal(50.0, 40.0);
	ASSERT_TRUE(spinUntil([&]() { return second->result.has_value(); }, 5s));
	EXPECT_EQ(second->result->code, rclcpp_action::ResultCode::ABORTED);
	EXPECT_EQ(second->result->result->state.reason, "planning_error");
	ASSERT_TRUE(spinUntil([&]() { return planner_->canceled == 1; }, 5s));
	ASSERT_TRUE(first->result.has_value());
	EXPECT_EQ(first->result->result->state.reason, "replaced");
}

TEST_F(RoutePlannerNodeTest, QuickRoutesWithTheNewestRejected)
{
	// The second route is sent before the planner answers the first one, which
	// it accepts, and it rejects the second one: nothing must keep driving.
	planner_->delay = rclcpp::Duration::from_seconds(10.0);
	planner_->rejectFrom = 1;
	const auto goals = sendTwoQuickGoals();
	const auto& second = goals.second;
	EXPECT_EQ(goals.first->result->result->state.reason, "replaced");
	ASSERT_TRUE(spinUntil([&]() { return second->result.has_value(); }, 5s));
	EXPECT_EQ(second->result->code, rclcpp_action::ResultCode::ABORTED);
	EXPECT_EQ(second->result->result->state.reason, "planning_error");
	EXPECT_EQ(planner_->received.size(), 1u);
	EXPECT_TRUE(spinUntil([&]() { return planner_->canceled == 1; }, 5s));
}

TEST_F(RoutePlannerNodeTest, QuickRoutesAllRejected)
{
	// A route being driven, then two more sent before the planner answers the
	// first of them, and it rejects both: the first route must stop.
	planner_->delay = rclcpp::Duration::from_seconds(10.0);
	const auto driving = sendGoal(70.0, 0.0);
	ASSERT_TRUE(spinUntil([&]() { return planner_->received.size() == 1; }, 5s));
	spinFor(200ms);
	planner_->rejectFrom = 1;
	const auto second = sendTwoQuickGoals().second;
	ASSERT_TRUE(spinUntil([&]() { return second->result.has_value(); }, 5s));
	EXPECT_EQ(second->result->result->state.reason, "planning_error");
	ASSERT_TRUE(driving->result.has_value());
	EXPECT_EQ(driving->result->result->state.reason, "replaced");
	EXPECT_EQ(planner_->received.size(), 1u);
	EXPECT_TRUE(spinUntil([&]() { return planner_->canceled == 1; }, 5s));
}

TEST_F(RoutePlannerNodeTest, NewGoalReplacesTheCurrentOne)
{
	planner_->delay = rclcpp::Duration::from_seconds(2.0);
	const auto first = sendGoal(90.0, 0.0);
	ASSERT_TRUE(spinUntil([&]() { return planner_->received.size() == 1; }, 5s));
	const auto second = sendGoal(50.0, 40.0);
	ASSERT_TRUE(spinUntil([&]() { return first->result.has_value(); }, 5s));
	EXPECT_EQ(first->result->code, rclcpp_action::ResultCode::ABORTED);
	EXPECT_EQ(first->result->result->state.reason, "replaced");
	ASSERT_TRUE(spinUntil([&]() { return second->result.has_value(); }, 10s));
	EXPECT_EQ(second->result->code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST_F(RoutePlannerNodeTest, CancelGoal)
{
	planner_->delay = rclcpp::Duration::from_seconds(5.0);
	const auto out = sendGoal(90.0, 0.0);
	ASSERT_TRUE(spinUntil([&]() { return out->handle && !planner_->received.empty(); }, 5s));
	spinFor(200ms);
	client_->async_cancel_goal(out->handle);
	ASSERT_TRUE(spinUntil([&]() { return out->result.has_value(); }, 5s));
	EXPECT_EQ(out->result->code, rclcpp_action::ResultCode::CANCELED);
}

namespace
{
/** The robot on a geodetic graph: "enu" at (5, -3) in "map", rotated 90 deg (East
 *  is +Y in map), and the robot 10 m east of the datum, heading East. */
class RoutePlannerGeodeticTest : public RoutePlannerNodeTest
{
   protected:
	const char* graphText() const override { return GEODETIC_GRAPH; }

	void SetUp() override
	{
		RoutePlannerNodeTest::SetUp();
		tf_->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{
			transform(helper_, "map", "enu", 5.0, -3.0, M_PI / 2),
			transform(helper_, "map", "base_link", 5.0, 7.0, M_PI / 2)});
		spinFor(500ms);
	}

	void publishGeoreference(bool valid = true)
	{
		if (!pubGeoref_)
		{
			pubGeoref_ =
				helper_->create_publisher<mrpt_nav_interfaces::msg::GeoreferencingMetadata>(
					GEOREF_TOPIC, rclcpp::QoS(1).transient_local().reliable());
		}
		mrpt_nav_interfaces::msg::GeoreferencingMetadata msg;
		msg.valid = valid;
		msg.latitude = DATUM_LAT;
		msg.longitude = DATUM_LON;
		msg.height = DATUM_HEIGHT;
		pubGeoref_->publish(msg);
		spinFor(500ms);
	}

	rclcpp::Publisher<mrpt_nav_interfaces::msg::GeoreferencingMetadata>::SharedPtr pubGeoref_;
};
}  // namespace

TEST_F(RoutePlannerGeodeticTest, NoGeoreferenceYet)
{
	const auto out = sendGoal(5.0, 90.0);
	ASSERT_TRUE(spinUntil([&]() { return out->result.has_value(); }, 5s));
	EXPECT_EQ(out->result->code, rclcpp_action::ResultCode::ABORTED);
	EXPECT_EQ(out->result->result->state.reason, "planning_error");
	EXPECT_TRUE(planner_->received.empty());
}

TEST_F(RoutePlannerGeodeticTest, GeoreferenceWithdrawn)
{
	publishGeoreference();
	const auto placed = sendGoal(5.0, 90.0);
	ASSERT_TRUE(spinUntil([&]() { return placed->result.has_value(); }, 10s));
	EXPECT_EQ(placed->result->code, rclcpp_action::ResultCode::SUCCEEDED);
	// Not valid anymore (e.g. another map): no routes with the previous one.
	publishGeoreference(false);
	const auto out = sendGoal(5.0, 90.0);
	ASSERT_TRUE(spinUntil([&]() { return out->result.has_value(); }, 5s));
	EXPECT_EQ(out->result->code, rclcpp_action::ResultCode::ABORTED);
	EXPECT_EQ(out->result->result->state.reason, "planning_error");
	EXPECT_EQ(planner_->received.size(), 1u);
}

TEST_F(RoutePlannerGeodeticTest, RouteInMapFrame)
{
	publishGeoreference();
	const auto out = sendGoal(5.0, 90.0);
	ASSERT_TRUE(spinUntil([&]() { return out->result.has_value(); }, 10s));
	EXPECT_EQ(out->result->code, rclcpp_action::ResultCode::SUCCEEDED);

	ASSERT_EQ(planner_->received.size(), 1u);
	const auto& seq = planner_->received.front();
	EXPECT_EQ(seq.header.frame_id, "map");
	ASSERT_GE(seq.waypoints.size(), 5u);
	for (const auto& wp : seq.waypoints)
	{
		// Driving East (+Y in map), in the right lane (+X in map):
		EXPECT_NEAR(wp.target.position.x, 6.0, 0.01);
		EXPECT_GT(wp.target.position.y, 7.0);
	}
	EXPECT_NEAR(seq.waypoints.back().target.position.y, 90.0, 0.01);
}

namespace
{
class RoutePlannerRoadAlignmentTest : public RoutePlannerNodeTest
{
   protected:
	std::vector<rclcpp::Parameter> extraParameters() const override
	{
		return {{"topic_road_center_sub", ROAD_CENTER_TOPIC}, {"road_alignment_max_rate", 0.0}};
	}

	void SetUp() override
	{
		RoutePlannerNodeTest::SetUp();
		buffer_ = std::make_unique<tf2_ros::Buffer>(helper_->get_clock());
		listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, helper_, false);
		pub_ = helper_->create_publisher<geometry_msgs::msg::PointStamped>(ROAD_CENTER_TOPIC, 10);
		ASSERT_TRUE(spinUntil([&]() { return pub_->get_subscription_count() > 0; }, 5s));
	}

	void TearDown() override
	{
		listener_.reset();
		buffer_.reset();
		RoutePlannerNodeTest::TearDown();
	}

	std::optional<geometry_msgs::msg::Vector3> lookup(const std::string& child)
	{
		try
		{
			return buffer_->lookupTransform("map", child, tf2::TimePointZero).transform.translation;
		}
		catch (const tf2::TransformException&)
		{
			return std::nullopt;
		}
	}

	geometry_msgs::msg::Vector3 alignment()
	{
		return lookup("road_aligned").value_or(geometry_msgs::msg::Vector3());
	}

	/** Drives along the road (y = 0) from x = 10, one meter per road center
	 *  point, seen `side` meters to the left, until the alignment moves.
	 *  Returns the index of that point (-1: none). */
	int driveSeeingTheCenter(double side)
	{
		for (int i = 0; i < 8; i++)
		{
			const double x = 10.0 + i;
			tf_->sendTransform(transform(helper_, "map", "base_link", x, 0.0, 0.0));
			// (the robot there before the point is seen)
			const auto there = [&]()
			{
				const auto t = lookup("base_link");
				return t && t->x == x;
			};
			if (!spinUntil(there, 2s))
			{
				return -1;
			}
			spinFor(200ms);
			geometry_msgs::msg::PointStamped center;
			center.header.frame_id = "base_link";
			center.header.stamp = helper_->now();
			center.point.y = side;
			pub_->publish(center);
			if (spinUntil([&]() { return std::abs(alignment().y) > 0.5; }, 500ms))
			{
				return i;
			}
		}
		return -1;
	}

	std::unique_ptr<tf2_ros::Buffer> buffer_;
	std::unique_ptr<tf2_ros::TransformListener> listener_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_;
};

// Kalman gain of the first road center point (default sigmas: 3 m, 0.5 m):
constexpr double FIRST_GAIN = 9.0 / (9.0 + 0.25);
}  // namespace

TEST_F(RoutePlannerRoadAlignmentTest, RouteInTheAlignedFrame)
{
	// The robot is localized on the road line (y = 0), but sees the road center
	// 2 m to its left: it is 2 m to the right of the localization. Points are
	// only used after driving straight for a few meters:
	EXPECT_EQ(driveSeeingTheCenter(2.0), 3);
	const auto offset = alignment();
	EXPECT_NEAR(offset.x, 0.0, 1e-6);
	EXPECT_NEAR(offset.y, 2.0 * FIRST_GAIN, 0.05);

	// The route is sent in the aligned frame, along the lane of the graph:
	const auto out = sendGoal(90.0, 2.0);
	ASSERT_TRUE(spinUntil([&]() { return out->result.has_value(); }, 10s));
	ASSERT_EQ(planner_->received.size(), 1u);
	const auto& seq = planner_->received.front();
	EXPECT_EQ(seq.header.frame_id, "road_aligned");
	ASSERT_GE(seq.waypoints.size(), 5u);
	for (const auto& wp : seq.waypoints)
	{
		EXPECT_NEAR(wp.target.position.y, -1.0, 1e-6);
	}

	// Goals are transformed into the aligned frame: a goal in "map" where the
	// road 1-3 (toward +Y) is seen at y = 30 ends there, in its lane.
	const auto onRoad = sendGoal(52.0, 30.0 + alignment().y);
	ASSERT_TRUE(spinUntil([&]() { return onRoad->result.has_value(); }, 10s));
	ASSERT_EQ(planner_->received.size(), 2u);
	const auto& last = planner_->received.back().waypoints.back();
	EXPECT_NEAR(last.target.position.x, 51.0, 1e-6);
	EXPECT_NEAR(last.target.position.y, 30.0, 0.02);
}

TEST_F(RoutePlannerRoadAlignmentTest, FarFromItsLane)
{
	// The road center 3.5 m to the left: 2.5 m off its lane (1 m to the right of
	// the center), within road_center_max_offset (3 m), so it is used.
	EXPECT_EQ(driveSeeingTheCenter(3.5), 3);
	EXPECT_NEAR(alignment().y, 3.5 * FIRST_GAIN, 0.05);
}
