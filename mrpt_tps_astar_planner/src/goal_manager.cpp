/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

// Goal manager: plans navigation goals in a background thread. The best
// partial path is published early (anytime planning), and the search keeps
// going while the robot drives (continuous planning): each cycle, the search
// root moves to a node ahead of the robot on the published path (so the path
// up to there is committed and never changes), the search goes on with the
// latest obstacles, and the published path is checked against them,
// restarting the search if it is blocked.

#include <mpp/ptgs/SpeedTrimmablePTG.h>
#include <mrpt/core/format.h>
#include <mrpt/math/wrap2pi.h>

#include <cmath>
#include <limits>
#include <mrpt_tps_astar_planner/goal_frame.hpp>
#include <mrpt_tps_astar_planner/mrpt_tps_astar_planner_node.hpp>
#include <mrpt_tps_astar_planner/path_validation.hpp>
#include <unordered_map>

namespace mrpt_tps_astar_planner
{
bool TPS_Astar_Planner_Node::goal_manager_enabled() const
{
	return continuous_planning_ || anytime_first_path_time_ > 0;
}

namespace
{
using mrpt::math::TPoint2D;
using mrpt::math::TPose2D;
using path_validation::arc_lengths;
using path_validation::distance_to_footprint;
using path_validation::first_colliding_pose;
using path_validation::nearest_pose;
using path_validation::ObstacleIndex;

// Status strings of mrpt_trajectory_follower:
const char* FOLLOWER_RUNNING = "Running";
const char* FOLLOWER_WAITING = "WaitingForPath";
const char* FOLLOWER_REACHED = "ReachedGoal";
const char* FOLLOWER_FAILED = "Failed";
const char* FOLLOWER_BLOCKED = "Blocked";

// Period of the progress log of a goal [s]:
constexpr double HEARTBEAT_PERIOD = 10.0;

// Time between path samples [s] (as for one-shot plans):
constexpr double PATH_SAMPLE_PERIOD = 0.25;

double now_seconds()
{
	return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
		.count();
}

// Poses along PTG edges (global frame), appended to `out`. `edgeEnd`
// receives, for each edge, the index in `out` of its last pose.
void sample_edges(
	const std::vector<mpp::MoveEdgeSE2_TPS*>& edges, const mpp::TrajectoriesAndRobotShape& trs,
	std::vector<TPose2D>& out, std::vector<size_t>& edgeEnd)
{
	for (const auto* e : edges)
	{
		auto& ptg = trs.ptgs.at(e->ptgIndex);
		ptg->updateNavDynamicState(e->getPTGDynState());
		if (auto* trim = dynamic_cast<mpp::ptg::SpeedTrimmablePTG*>(ptg.get()); trim != nullptr)
		{
			trim->trimmableSpeed_ = e->ptgTrimmableSpeed;
		}
		const auto finalStepOpt = ptg->getPathStepForDist(e->ptgPathIndex, e->ptgDist);
		const uint32_t finalStep = finalStepOpt ? *finalStepOpt : e->ptgStepIndex;
		const uint32_t stepIncr = std::max<uint32_t>(
			1, static_cast<uint32_t>(std::round(PATH_SAMPLE_PERIOD / ptg->getPathStepDuration())));

		// The first pose of an edge is the last one of the previous edge:
		for (uint32_t step = out.empty() ? 0 : std::min(stepIncr, finalStep);; step += stepIncr)
		{
			step = std::min(step, finalStep);
			out.push_back(e->stateFrom.pose + ptg->getPathPose(e->ptgPathIndex, step));
			if (step == finalStep)
			{
				break;
			}
		}
		edgeEnd.push_back(out.size() - 1);
	}
}

nav_msgs::msg::Path to_path_msg(
	const std::vector<TPose2D>& poses, size_t i0, size_t i1, const std::string& frame,
	const rclcpp::Time& stamp)
{
	nav_msgs::msg::Path p;
	p.header.frame_id = frame;
	p.header.stamp = stamp;
	for (size_t i = i0; i < std::min(i1, poses.size()); i++)
	{
		auto& q = p.poses.emplace_back();
		q.header = p.header;
		q.pose = mrpt::ros2bridge::toROS_Pose(poses[i]);
	}
	return p;
}

// Ends an action goal (NavigateGoal and NavigateWaypoints have the same result):
template <class ActionT>
void finish_action(
	const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>& h, int8_t status,
	const std::string& reason, const std::string& message)
{
	using NavStatus = mrpt_nav_interfaces::msg::NavigationFinalStatus;
	if (!h)
	{
		return;
	}
	auto result = std::make_shared<typename ActionT::Result>();
	result->state.navigation_status = status;
	result->state.reason = reason;
	result->state.message = message;
	// (the action server may have dropped the goal already, e.g. at shutdown:
	// there is nobody to tell then)
	try
	{
		if (status == NavStatus::STATUS_SUCCESS)
		{
			h->succeed(result);
		}
		else if (status == NavStatus::STATUS_CANCELLED && h->is_canceling())
		{
			h->canceled(result);
		}
		else
		{
			h->abort(result);
		}
	}
	catch (const std::runtime_error&)
	{
	}
}

template <class ActionT>
void send_feedback(
	const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>& h,
	const mrpt_nav_interfaces::msg::NavigationFeedback& state)
{
	if (!h)
	{
		return;
	}
	auto fb = std::make_shared<typename ActionT::Feedback>();
	fb->state = state;
	try
	{
		h->publish_feedback(fb);
	}
	catch (const std::runtime_error&)
	{
		// (see finish_action())
	}
}

}  // namespace

void TPS_Astar_Planner_Node::submit_goal(ActiveGoal g)
{
	// A goal replaced before being started (aborted after releasing the lock:
	// rclcpp_action takes its own locks and may call back into this node):
	std::optional<ActiveGoal> replaced;
	const bool fromAction = g.from_action();
	const auto goalInMap = g.pose;
	const auto totalWaypoints = static_cast<uint16_t>(g.waypoints.size());
	const bool waitIfBlocked = g.waitIfBlocked;
	uint32_t id = 0;
	{
		auto lck = std::lock_guard(goal_cs_);
		g.id = next_goal_id_++;
		id = g.id;
		replaced = std::exchange(pending_goal_, std::move(g));
		if (totalWaypoints > 0)
		{
			RCLCPP_INFO(
				get_logger(),
				"New navigation goal #%u: %u waypoints, the first one at (%.2f, %.2f, %.1f "
				"deg)%s",
				id, totalWaypoints, goalInMap.x, goalInMap.y, mrpt::RAD2DEG(goalInMap.phi),
				waitIfBlocked ? ", waiting at obstacles (no detours)" : "");
			if (waitIfBlocked && !continuous_planning_)
			{
				RCLCPP_WARN_ONCE(
					get_logger(),
					"Goals with wait_if_blocked need continuous_planning: without it, obstacles "
					"on the path are not checked while driving");
			}
		}
		else
		{
			RCLCPP_INFO(
				get_logger(), "New navigation goal #%u: (%.2f, %.2f, %.1f deg)", id, goalInMap.x,
				goalInMap.y, mrpt::RAD2DEG(goalInMap.phi));
		}
	}
	if (replaced)
	{
		using NavStatus = mrpt_nav_interfaces::msg::NavigationFinalStatus;
		finish_action(
			replaced->action, NavStatus::STATUS_CANCELLED, "replaced", "Replaced by a new goal");
		finish_action(
			replaced->waypointsAction, NavStatus::STATUS_CANCELLED, "replaced",
			"Replaced by a new goal");
	}
	if (!ptgs_ready_ && !ptgs_failed_)
	{
		// The goal manager takes it once the PTGs are ready:
		RCLCPP_INFO(
			get_logger(), "Goal #%u queued until the planner is ready (PTGs are being built).", id);
		update_status(
			[&](NavigationStatus& s)
			{
				if (s.state != NavigationStatus::STATE_INITIALIZING)
				{
					// (the planner got ready meanwhile: the goal manager takes the goal)
					return;
				}
				nav_status::set_goal(s, id, fromAction, goalInMap, frame_id_map_);
				s.total_waypoints = totalWaypoints;
				s.reached_waypoints = 0;
				s.state = NavigationStatus::STATE_INITIALIZING;
				s.level = NavigationStatus::LEVEL_WARN;
				s.reason = "goal_queued";
				s.message = "Goal #" + std::to_string(id) + " queued until the planner is ready";
			});
	}
	goal_cv_.notify_all();
}

void TPS_Astar_Planner_Node::callback_follower_status(const std_msgs::msg::String& msg)
{
	{
		auto lck = std::lock_guard(goal_cs_);
		if (msg.data == last_follower_status_ && !follower_status_has_id_)
		{
			return;
		}
		last_follower_status_ = msg.data;
		follower_status_has_id_ = false;
		follower_status_changed_ = true;
		if (msg.data == FOLLOWER_RUNNING || msg.data == FOLLOWER_WAITING)
		{
			follower_active_seen_ = true;
		}
	}
	goal_cv_.notify_all();
}

void TPS_Astar_Planner_Node::callback_follower_status_ex(
	const mrpt_nav_interfaces::msg::FollowerStatus& msg)
{
	{
		auto lck = std::lock_guard(goal_cs_);
		if (msg.status == last_follower_status_ && follower_status_has_id_ == msg.has_goal_id &&
			follower_status_goal_id_ == msg.goal_id && follower_status_revision_ == msg.revision)
		{
			return;
		}
		last_follower_status_ = msg.status;
		follower_status_has_id_ = msg.has_goal_id;
		follower_status_goal_id_ = msg.goal_id;
		follower_status_revision_ = msg.revision;
		follower_status_changed_ = true;
	}
	goal_cv_.notify_all();
}

rclcpp_action::GoalResponse TPS_Astar_Planner_Node::action_handle_goal(
	[[maybe_unused]] const rclcpp_action::GoalUUID& uuid,
	std::shared_ptr<const NavigateGoal::Goal> goal)
{
	if (!check_ptgs_ready("NavigateGoal action request"))
	{
		return rclcpp_action::GoalResponse::REJECT;
	}
	std::string error;
	if (!goal_in_map_frame(goal->target, frame_id_map_, *tf_buffer_, &error))
	{
		RCLCPP_ERROR(
			get_logger(), "NavigateGoal: cannot express the goal in '%s', rejecting it: %s",
			frame_id_map_.c_str(), error.c_str());
		return rclcpp_action::GoalResponse::REJECT;
	}
	return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse TPS_Astar_Planner_Node::action_handle_cancel()
{
	{
		auto lck = std::lock_guard(goal_cs_);
		cancel_requested_ = true;
	}
	goal_cv_.notify_all();
	return rclcpp_action::CancelResponse::ACCEPT;
}

void TPS_Astar_Planner_Node::action_handle_accepted(
	const std::shared_ptr<HandleNavigateGoal> goal_handle)
{
	std::string error;
	const auto g =
		goal_in_map_frame(goal_handle->get_goal()->target, frame_id_map_, *tf_buffer_, &error);
	if (!g)
	{
		auto result = std::make_shared<NavigateGoal::Result>();
		result->state.navigation_status =
			mrpt_nav_interfaces::msg::NavigationFinalStatus::STATUS_ERROR;
		result->state.reason = "invalid_goal";
		result->state.message = "The goal cannot be expressed in the map frame: " + error;
		goal_handle->abort(result);
		return;
	}
	ActiveGoal ag;
	ag.pose = *g;
	ag.action = goal_handle;
	submit_goal(std::move(ag));
}

rclcpp_action::GoalResponse TPS_Astar_Planner_Node::action_waypoints_handle_goal(
	[[maybe_unused]] const rclcpp_action::GoalUUID& uuid,
	std::shared_ptr<const NavigateWaypoints::Goal> goal)
{
	if (!check_ptgs_ready("NavigateWaypoints action request"))
	{
		return rclcpp_action::GoalResponse::REJECT;
	}
	const auto& seq = goal->waypoints;
	if (seq.waypoints.empty())
	{
		RCLCPP_ERROR(get_logger(), "NavigateWaypoints: empty waypoint sequence, rejecting it.");
		return rclcpp_action::GoalResponse::REJECT;
	}
	geometry_msgs::msg::PoseStamped ps;
	ps.header = seq.header;
	ps.pose = seq.waypoints.front().target;
	std::string error;
	if (!goal_in_map_frame(ps, frame_id_map_, *tf_buffer_, &error))
	{
		RCLCPP_ERROR(
			get_logger(),
			"NavigateWaypoints: cannot express the waypoints in '%s', rejecting them: %s",
			frame_id_map_.c_str(), error.c_str());
		return rclcpp_action::GoalResponse::REJECT;
	}
	return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void TPS_Astar_Planner_Node::action_waypoints_handle_accepted(
	const std::shared_ptr<HandleNavigateWaypoints> goal_handle)
{
	using NavStatus = mrpt_nav_interfaces::msg::NavigationFinalStatus;

	const auto& seq = goal_handle->get_goal()->waypoints;
	const size_t n = seq.waypoints.size();
	ActiveGoal ag;
	ag.waypointsAction = goal_handle;
	ag.waitIfBlocked = goal_handle->get_goal()->wait_if_blocked;
	std::vector<bool> ignoreHeading;
	for (size_t i = 0; i < n; i++)
	{
		const auto& in = seq.waypoints[i];
		geometry_msgs::msg::PoseStamped ps;
		ps.header = seq.header;
		ps.pose = in.target;
		std::string error;
		const auto pose = goal_in_map_frame(ps, frame_id_map_, *tf_buffer_, &error);
		if (!pose)
		{
			finish_action(
				goal_handle, NavStatus::STATUS_ERROR, "invalid_goal",
				"The waypoints cannot be expressed in the map frame: " + error);
			return;
		}
		const bool last = i + 1 == n;
		auto& wp = ag.waypoints.emplace_back();
		wp.pose = *pose;
		wp.allowedDistance = in.allowed_distance > 0 ? in.allowed_distance
													 : (last ? final_waypoint_allowed_distance_
															 : mid_waypoints_allowed_distance_);
		wp.allowSkip = in.allow_skip && !last && !ag.waitIfBlocked;
		ignoreHeading.push_back(in.ignore_heading);
	}
	// Free headings: toward the next waypoint, so the search to it starts
	// straight and the robot drives through without stopping. The last one is
	// searched as a position (any final heading): a heading fixed here gets
	// stale once the robot is elsewhere (e.g. past it after a missed goal), and
	// reaching it would then need loops or long reverse motions. Its heading is
	// only a hint (from the previous waypoint, or the robot).
	for (size_t i = 0; i < n; i++)
	{
		if (!ignoreHeading[i])
		{
			continue;
		}
		auto& p = ag.waypoints[i].pose;
		if (i + 1 < n)
		{
			const auto& next = ag.waypoints[i + 1].pose;
			p.phi = std::atan2(next.y - p.y, next.x - p.x);
			continue;
		}
		ag.waypoints[i].freeHeading = true;
		if (i > 0)
		{
			const auto& prev = ag.waypoints[i - 1].pose;
			p.phi = std::atan2(p.y - prev.y, p.x - prev.x);
		}
		else if (mrpt::poses::CPose3D robot;
				 wait_for_transform(robot, frame_id_robot_, frame_id_map_))
		{
			p.phi = std::atan2(p.y - robot.y(), p.x - robot.x());
		}
	}
	ag.pose = ag.waypoints.front().pose;
	submit_goal(std::move(ag));
}

void TPS_Astar_Planner_Node::publish_empty_paths()
{
	const auto stamp = this->now();
	mrpt_msgs::msg::WaypointSequence empty;
	empty.header.frame_id = frame_id_map_;
	empty.header.stamp = stamp;
	publish_waypoint_sequence(empty);

	mrpt_nav_interfaces::msg::ReferencePath rp;
	rp.path.header = empty.header;
	pub_reference_path_->publish(rp);
	pub_committed_path_->publish(rp.path);
	pub_tentative_path_->publish(rp.path);
}

void TPS_Astar_Planner_Node::goal_manager_loop()
{
	using NavStatus = mrpt_nav_interfaces::msg::NavigationFinalStatus;

	// The planner of this thread, with its own PTGs (see get_thread_ptgs()):
	mpp::TPS_Astar planner;
	planner.setMinLoggingLevel(mrpt::system::LVL_WARN);
	bool plannerReady = false;

	std::optional<ActiveGoal> goal;

	// State of the current goal:
	double tGoalStart = 0;	// when the goal was received [steady s]
	double tSearchStart = 0;  // when the current search started
	int restarts = 0;
	uint32_t replans = 0;  // search restarts for this goal, for the status
	uint32_t revision = 0;
	// The first path revision published by the current search:
	uint32_t searchFirstRevision = 1;
	bool published = false;	 // a path was published for this goal
	bool publishedFull = false;	 // ...reaching the goal
	// Paths logged at INFO: the first one of the goal and of each restarted
	// search, and the first full one:
	bool logNextPath = true;
	bool loggedFullPath = false;
	bool followerEngaged = false;  // follower acknowledged the current path
	std::optional<mrpt::graphs::TNodeID> publishedTarget;
	// The node a partial path was asked for (publishedTarget is the one at
	// the end of the published prefix, if it was cut short):
	std::optional<mrpt::graphs::TNodeID> requestedTarget;

	// The published path, global frame. Its first `rootIdx+1` poses are the
	// committed part, up to the search root:
	std::vector<TPose2D> pathPoses;
	std::vector<double> pathS;
	size_t rootIdx = 0;
	size_t robotIdx = 0;
	// Tree nodes along the published path after the root, in order: with their
	// pose index in pathPoses, and their tree pose when published (to notice
	// if the search later rewires them):
	struct PathNode
	{
		mrpt::graphs::TNodeID id;
		size_t poseIdx;
		TPose2D treePose;
	};
	std::vector<PathNode> pathNodes;
	mpp::PlannerOutput lastOut;	 // of the last search slice (the tree now)
	bool searchHasEvaluators = false;  // cost evaluators can be replaced
	TPose2D searchStartPose;
	std::vector<std::pair<const void*, size_t>> costmapSignature;
	// Since when the follower waits at the end of a partial path:
	std::optional<double> followerWaitingSince;
	// Since when the follower is blocked, and replans for that in a row
	// (publishing a path resets `restarts`, so they are counted apart):
	std::optional<double> followerBlockedSince;
	int blockedRestarts = 0;
	bool blockedReplanned = false;	// since the follower was last running
	// A search that ends with no path to follow (no motion possible from its
	// start pose, or no way with the current obstacles, which may be
	// transient: people, remembered obstacles) is retried a while later:
	constexpr double kRetryPeriod = 2.0;  // [s]
	int failedSearches = 0;	 // in a row
	std::optional<double> retryAt;
	// Progress toward the goal (see no_progress_timeout): the closest the
	// robot got to it in a straight line and, along the full path of the
	// current search, the shortest remaining length; and since when.
	constexpr double kMinProgress = 0.2;  // [m]
	double bestGoalDist = std::numeric_limits<double>::infinity();
	double bestPathDist = std::numeric_limits<double>::infinity();
	double tLastProgress = 0;
	double tLastHeartbeat = 0;
	bool warnedNoFollowerStatus = false;
	// Status, and extra details for the 3D views:
	bool stalled = false;
	std::optional<uint8_t> lastState;
	std::string lastReason;
	std::optional<TPose2D> blockedPose;
	// Goals that wait for obstacles instead of detouring (waitIfBlocked): the
	// published path ends at `waitCutIdx`, before the obstacle that blocks it
	// (pathPoses keeps all of it, published again once it is clear), or the
	// current waypoint is in collision (no search until it is clear).
	std::optional<size_t> waitCutIdx;
	bool waitCutFromFull = false;  // publishedFull before the cut
	double tWaitStart = 0;	// when the cut was published
	bool waitingWaypoint = false;
	auto waiting = [&]() { return waitCutIdx.has_value() || waitingWaypoint; };

	// Obstacle points that blocked a path of this goal (see
	// blocked_obstacles_memory), by 5 cm cell: when, and where.
	std::unordered_map<int64_t, std::pair<double, TPoint2D>> blockedMemory;
	// Whether a limit of max_planning_restarts is exceeded by `n`:
	auto tooManyRestarts = [this](int n)
	{ return max_planning_restarts_ > 0 && n > max_planning_restarts_; };

	// Ends the goal, with a stable `reason` code and a human-readable message:
	auto endGoal = [&](int8_t status, const char* reason, const std::string& message)
	{
		if (goal)
		{
			RCLCPP_INFO(
				get_logger(), "Navigation goal #%u ended: %s (%s)", goal->id, message.c_str(),
				reason);
			update_status(
				[&](NavigationStatus& st)
				{
					st.state = status == NavStatus::STATUS_SUCCESS
								   ? NavigationStatus::STATE_SUCCEEDED
								   : (status == NavStatus::STATUS_CANCELLED
										  ? NavigationStatus::STATE_CANCELED
										  : NavigationStatus::STATE_FAILED);
					st.level = status == NavStatus::STATUS_ERROR ? NavigationStatus::LEVEL_ERROR
																 : NavigationStatus::LEVEL_OK;
					st.reason = reason;
					st.message = message;
					st.elapsed = static_cast<float>(now_seconds() - tGoalStart);
				});
			finish_action(goal->action, status, reason, message);
			finish_action(goal->waypointsAction, status, reason, message);
		}
		goal.reset();
	};

	// The goal fields of the status, for the current goal (or waypoint):
	auto setGoalStatus = [&](NavigationStatus& st)
	{
		nav_status::set_goal(st, goal->id, goal->from_action(), goal->pose, frame_id_map_);
		st.total_waypoints = static_cast<uint16_t>(goal->waypoints.size());
		st.reached_waypoints = static_cast<uint16_t>(goal->current);
		st.no_progress_timeout = static_cast<float>(no_progress_timeout_);
	};

	// Waypoint sequences: the search reached the current waypoint (a path to
	// it would be empty), so it is time for the next one:
	bool waypointAtGoal = false;

	auto robotPose = [&]() -> std::optional<TPose2D>
	{
		mrpt::poses::CPose3D p;
		if (!wait_for_transform(p, frame_id_robot_, frame_id_map_))
		{
			return std::nullopt;
		}
		return mrpt::poses::CPose2D(p).asTPose();
	};

	double maxLinSpeed = 0;
	bool searchJustStarted = false;	 // the search has the latest obstacles
	bool searchPublished = false;  // the current search published a path

	// The robot footprint, and the radius of its circumscribed circle:
	mrpt::math::TPolygon2D footprintPoly;
	double footprintRadius = 0;

	// Remembers the obstacle points around `at` that blocked a path:
	auto rememberBlocking =
		[&](const TPoint2D& at, const std::vector<mrpt::maps::CPointsMap::Ptr>& points)
	{
		if (blocked_obstacles_memory_ <= 0)
		{
			return;
		}
		constexpr double kRadius = 0.6;	 // [m]
		constexpr double kCell = 0.05;	// [m]
		const double t = now_seconds();
		for (const auto& pts : points)
		{
			const auto& xs = pts->getPointsBufferRef_x();
			const auto& ys = pts->getPointsBufferRef_y();
			for (size_t i = 0; i < xs.size(); i++)
			{
				if (std::hypot(xs[i] - at.x, ys[i] - at.y) > kRadius)
				{
					continue;
				}
				const auto ix = static_cast<int64_t>(std::floor(xs[i] / kCell));
				const auto iy = static_cast<int64_t>(std::floor(ys[i] / kCell));
				const int64_t key = static_cast<int64_t>(
					(static_cast<uint64_t>(ix) << 32) ^
					(static_cast<uint64_t>(iy) & 0xffffffffULL));
				blockedMemory[key] = {t, TPoint2D(xs[i], ys[i])};
			}
		}
	};

	// The remembered points still in memory, as an obstacle source (none if
	// empty), for a search from `start`: except those close to the robot,
	// where it may have gone meanwhile, and those that would put the start
	// pose (ahead of the robot) in collision:
	auto rememberedObstacles = [&](const TPose2D& start) -> mpp::ObstacleSource::Ptr
	{
		if (blockedMemory.empty())
		{
			return {};
		}
		const auto robot = robotPose();
		const double t = now_seconds();
		auto pts = mrpt::maps::CSimplePointsMap::Create();
		for (auto it = blockedMemory.begin(); it != blockedMemory.end();)
		{
			const auto& [t0, p] = it->second;
			if (t - t0 > blocked_obstacles_memory_)
			{
				it = blockedMemory.erase(it);
				continue;
			}
			if ((!robot || (p - robot->translation()).norm() > footprintRadius + 0.2) &&
				(p - start.translation()).norm() > footprintRadius)
			{
				pts->insertPointFast(static_cast<float>(p.x), static_cast<float>(p.y), 0);
			}
			++it;
		}
		if (pts->empty())
		{
			return {};
		}
		pts->mark_as_modified();
		return mpp::ObstacleSource::FromStaticPointcloud(pts);
	};

	// Starts a search from `from` (the robot pose, or the root, keeping the
	// committed part of the path before it):
	auto startSearch = [&](const TPose2D& from, double speed)
	{
		mpp::PlannerInput pi;
		pi.ptgs = get_thread_ptgs();
		pi.stateStart.pose = from;
		pi.stateStart.vel = {speed * std::cos(from.phi), speed * std::sin(from.phi), 0.0};
		if (goal->free_heading())
		{
			pi.stateGoal.state = goal->pose.translation();
		}
		else
		{
			pi.stateGoal.state = goal->pose;
		}

		planner.costEvaluators_.clear();
		auto bbox = mrpt::math::TBoundingBoxf::PlusMinusInfinity();
		std::vector<mrpt::maps::CPointsMap::Ptr> startPoints;
		build_obstacles(from, pi.obstacles, &startPoints, &planner.costEvaluators_, bbox);
		if (auto mem = rememberedObstacles(from); mem)
		{
			pi.obstacles.push_back(mem);
		}
		publish_costmaps(planner.costEvaluators_);
		costmapSignature.clear();
		for (const auto& p : startPoints)
		{
			costmapSignature.emplace_back(p.get(), p->size());
		}
		searchStartPose = from;
		add_motion_cost_evaluators(planner.costEvaluators_, pi.ptgs);
		const auto margin =
			mrpt::math::TPoint3Df(problem_world_bbox_margin_, problem_world_bbox_margin_, .0f);
		for (const auto& p : {from.translation(), goal->pose.translation()})
		{
			const auto pt = mrpt::math::TPoint3Df(p.x, p.y, 0);
			bbox.updateWithPoint(pt - margin);
			bbox.updateWithPoint(pt + margin);
		}
		pi.worldBboxMax = {bbox.max.x, bbox.max.y, M_PI};
		pi.worldBboxMin = {bbox.min.x, bbox.min.y, -M_PI};

		planner.start(pi);
		waitCutIdx.reset();
		searchHasEvaluators = !planner.costEvaluators_.empty();
		searchJustStarted = true;
		searchPublished = false;
		searchFirstRevision = revision + 1;
		// (a pending retry would replace this search)
		retryAt.reset();
		tSearchStart = now_seconds();
		publishedTarget.reset();
		requestedTarget.reset();
		pathNodes.clear();
	};

	// Robot speed [m/s] (absolute), from its TF poses over the last fraction
	// of a second (0 if unknown):
	auto robotSpeed = [&]() -> double
	{
		try
		{
			const auto latest =
				tf_buffer_->lookupTransform(frame_id_map_, frame_id_robot_, tf2::TimePointZero);
			const auto t1 = tf2_ros::fromMsg(latest.header.stamp);
			const auto t0 = t1 - tf2::durationFromSec(0.3);
			const auto before = tf_buffer_->lookupTransform(frame_id_map_, frame_id_robot_, t0);
			const double dt = tf2::durationToSec(t1 - t0);
			const auto& a = before.transform.translation;
			const auto& b = latest.transform.translation;
			if (dt <= 0)
			{
				return 0.0;
			}
			const double v = std::hypot(b.x - a.x, b.y - a.y) / dt;
			// Faster than the robot can move: a localization jump, not motion.
			if (maxLinSpeed > 0 && v > 1.5 * maxLinSpeed)
			{
				return 0.0;
			}
			return maxLinSpeed > 0 ? std::min(v, maxLinSpeed) : v;
		}
		catch (const tf2::TransformException&)
		{
			return 0.0;
		}
	};

	// Where a new search should start from, for a robot that keeps following
	// the current path meanwhile: the pose it will reach on that path after
	// start_lookahead_time (not beyond pose index `limitIdx`). The current
	// path up to there is kept as the committed part of the new one. If the
	// robot is not moving along the path, it is the robot pose (and the path
	// is dropped). Returns the pose and the robot speed.
	auto predictedStart = [&](size_t limitIdx) -> std::optional<std::pair<TPose2D, double>>
	{
		const auto rp = robotPose();
		if (!rp)
		{
			return std::nullopt;
		}
		const double speed = robotSpeed();
		constexpr double kMinSpeed = 0.1;  // [m/s]
		constexpr double kMaxDistToPath = 0.5;	// [m]
		if (start_lookahead_time_ > 0 && speed > kMinSpeed && pathPoses.size() > 1)
		{
			robotIdx = nearest_pose(pathPoses, rp->translation(), robotIdx);
			const bool onPath =
				(pathPoses[robotIdx].translation() - rp->translation()).norm() < kMaxDistToPath;
			const double sTarget = pathS[robotIdx] + speed * start_lookahead_time_;
			size_t idx = robotIdx;
			while (idx + 1 < pathPoses.size() && idx < limitIdx && pathS[idx] < sTarget)
			{
				idx++;
			}
			idx = std::min(idx, limitIdx);
			if (onPath && idx > robotIdx)
			{
				pathPoses.resize(idx + 1);
				pathS.resize(idx + 1);
				rootIdx = idx;
				RCLCPP_DEBUG(
					get_logger(),
					"Goal #%u: robot moving at %.2f m/s: the search starts %.1f m ahead on its "
					"path, at (%.2f, %.2f).",
					goal->id, speed, pathS[idx] - pathS[robotIdx], pathPoses[idx].x,
					pathPoses[idx].y);
				return std::make_pair(pathPoses[idx], speed);
			}
		}
		pathPoses.clear();
		pathS.clear();
		rootIdx = 0;
		robotIdx = 0;
		return std::make_pair(*rp, speed);
	};

	// Whether the robot is too close to the end of the committed path (the
	// search root) to go on from there: a fast robot would drive past it
	// before the new path is published (closer than where a search from the
	// robot would start, see predictedStart()).
	auto rootTooClose = [&]()
	{
		return rootIdx > robotIdx && rootIdx < pathS.size() &&
			   pathS[rootIdx] - pathS[robotIdx] < robotSpeed() * start_lookahead_time_;
	};

	// Restarts the search from scratch, from the robot (its predicted pose,
	// see predictedStart(), not beyond `limitIdx`: 0 for its current pose, if
	// it does not follow the path anymore) or from the root (keeping the
	// committed part). Returns false if there were too many restarts.
	auto restartSearch = [&](bool fromRobot, const char* why,
							 size_t limitIdx = std::numeric_limits<size_t>::max()) -> bool
	{
		followerWaitingSince.reset();
		restarts++;
		replans++;
		logNextPath = true;
		RCLCPP_WARN(
			get_logger(), "Goal #%u: restarting the search from the %s (#%d): %s", goal->id,
			fromRobot ? "robot pose" : "committed path end", restarts, why);
		if (tooManyRestarts(restarts))
		{
			publish_empty_paths();
			endGoal(NavStatus::STATUS_ERROR, "too_many_restarts", "Too many planning restarts");
			return false;
		}
		// The current path will be replaced:
		publishedFull = false;
		std::optional<std::pair<TPose2D, double>> from;
		if (fromRobot || pathPoses.empty() || rootIdx <= robotIdx)
		{
			from = predictedStart(limitIdx);
		}
		else
		{
			from = std::make_pair(pathPoses.at(rootIdx), robotSpeed());
		}
		if (!from)
		{
			publish_empty_paths();
			endGoal(NavStatus::STATUS_ERROR, "no_robot_pose", "The robot pose is unknown");
			return false;
		}
		startSearch(from->first, from->second);
		return true;
	};

	// Obstacles block the path if this close to the footprint border [m]. It
	// is negative (into the footprint: half its inner radius) to tolerate the
	// noise of sensed obstacles and the localization, since paths may run at
	// zero clearance. Obstacles really on the path get much deeper.
	double validationMargin = 0;
	// Newly refined edges are not checked by the search: they must keep the
	// footprint clear of obstacles.
	constexpr double kRefinedPathMargin = 0.0;

	// The current obstacles, indexed for footprint checks:
	auto obstacleIndex = [&](const std::vector<mrpt::maps::CPointsMap::Ptr>& points)
	{
		ObstacleIndex index(0.5);
		for (const auto& pts : points)
		{
			index.add(*pts);
		}
		return index;
	};

	// Publishes the waypoint sequence of the first `n` poses of the path:
	auto publishWaypoints = [&](size_t n, const rclcpp::Time& stamp)
	{
		mrpt_msgs::msg::WaypointSequence wps;
		wps.header.frame_id = frame_id_map_;
		wps.header.stamp = stamp;
		for (size_t i = 0; i < n; i++)
		{
			const bool last = i + 1 == n;
			auto& wp = wps.waypoints.emplace_back();
			wp.target = mrpt::ros2bridge::toROS_Pose(pathPoses[i]);
			wp.allowed_distance =
				last ? final_waypoint_allowed_distance_ : mid_waypoints_allowed_distance_;
			wp.allow_skip = last ? final_waypoint_allow_skip_ : mid_waypoints_allow_skip_;
			wp.ignore_heading =
				last ? final_waypoint_ignore_heading_ : mid_waypoints_ignore_heading_;
		}
		publish_waypoint_sequence(wps);
	};

	// Rebuilds the obstacle-proximity costs when the obstacles changed: new
	// obstacles get their clearance cost and moved ones lose the old one.
	// (Edges already in the tree keep the cost they had.) Only if the search
	// has cost evaluators since its start, as it then keeps full edge paths.
	auto refreshCostmaps = [&](const std::vector<mrpt::maps::CPointsMap::Ptr>& points)
	{
		if (!searchHasEvaluators)
		{
			return;
		}
		std::vector<std::pair<const void*, size_t>> signature;
		for (const auto& p : points)
		{
			signature.emplace_back(p.get(), p->size());
		}
		if (signature == costmapSignature)
		{
			return;
		}
		costmapSignature = std::move(signature);

		std::vector<mpp::CostEvaluator::Ptr> evaluators;
		std::vector<mpp::ObstacleSource::Ptr> unusedSources;
		auto bbox = mrpt::math::TBoundingBoxf::PlusMinusInfinity();
		build_obstacles(searchStartPose, unusedSources, nullptr, &evaluators, bbox);
		// Keep the other evaluators (reverse motion, turning):
		for (const auto& ev : planner.costEvaluators_)
		{
			if (!std::dynamic_pointer_cast<mpp::CostEvaluatorCostMap>(ev))
			{
				evaluators.push_back(ev);
			}
		}
		planner.costEvaluators_ = std::move(evaluators);
		publish_costmaps(planner.costEvaluators_);
	};

	// Publishes the path to `target` in the search output, after the
	// committed part. Returns false (publishing nothing) if the new path hits
	// the current obstacles.
	auto publishPath = [&](mpp::PlannerOutput& out, mrpt::graphs::TNodeID target,
						   bool partial) -> bool
	{
		auto [nodes, edgeList] = out.motionTree.backtrack_path(target);
		const auto requested = target;

		// The current obstacles, to check the new path:
		std::vector<mpp::ObstacleSource::Ptr> unusedSources;
		std::vector<mrpt::maps::CPointsMap::Ptr> points;
		{
			auto unusedBbox = mrpt::math::TBoundingBoxf::PlusMinusInfinity();
			build_obstacles(
				out.originalInput.stateStart.pose, unusedSources, &points, nullptr, unusedBbox);
		}
		const auto index = obstacleIndex(points);

		std::vector<mpp::MoveEdgeSE2_TPS*> edges;
		for (auto* e : edgeList)
		{
			if (e != nullptr)
			{
				edges.push_back(e);
			}
		}
		// A partial path leads toward the node closest to the goal, which may
		// be a dead end: publish only a prefix of limited length, so the robot
		// is not taken far along a wrong guess before the search finds out.
		if (partial && anytime_max_partial_length_ > 0 && edges.size() > 1)
		{
			double length = 0;
			size_t keep = 0;
			for (const auto* e : edges)
			{
				if (keep > 0 && length + e->ptgDist > anytime_max_partial_length_)
				{
					break;
				}
				length += e->ptgDist;
				keep++;
			}
			if (keep < edges.size())
			{
				edges.resize(keep);
				edgeList.resize(keep);
				nodes.resize(keep + 1);
				target = nodes.back().nodeID_;
			}
		}

		// The refinement does not check obstacles: use it only if the refined
		// path is still clear (the search edges are).
		if (!astar_skip_refine_)
		{
			std::vector<mpp::MoveEdgeSE2_TPS> certified;
			for (const auto* e : edges)
			{
				certified.push_back(*e);
			}
			std::vector<TPose2D> searchPoses = {out.originalInput.stateStart.pose};
			std::vector<size_t> unusedEnds;
			sample_edges(edges, out.originalInput.ptgs, searchPoses, unusedEnds);

			mpp::refine_trajectory(nodes, edgeList, out.originalInput.ptgs);

			std::vector<TPose2D> refinedPoses = {out.originalInput.stateStart.pose};
			unusedEnds.clear();
			sample_edges(edges, out.originalInput.ptgs, refinedPoses, unusedEnds);

			// The refined edges are not checked by the search. They must keep
			// the footprint clear of obstacles, except where the search path
			// itself runs at zero clearance (paths may do so in narrow places):
			// there, they must at least stay within the tolerance used to
			// validate published paths. Unrefined paths have small jumps
			// between edges, so they are only a fallback.
			bool refinedOk = !first_colliding_pose(
				refinedPoses, 0, index, footprintPoly, footprintRadius, kRefinedPathMargin);
			if (!refinedOk &&
				first_colliding_pose(
					searchPoses, 0, index, footprintPoly, footprintRadius, kRefinedPathMargin))
			{
				refinedOk = !first_colliding_pose(
					refinedPoses, 0, index, footprintPoly, footprintRadius, validationMargin);
			}
			if (!refinedOk)
			{
				RCLCPP_DEBUG(
					get_logger(), "Goal #%u: the refined path is not clear: using the search one.",
					goal->id);
				for (size_t i = 0; i < edges.size(); i++)
				{
					*edges[i] = certified[i];
				}
			}
		}

		// Keep the committed part (from a bit behind the robot, to avoid
		// growing forever) up to the root:
		std::vector<TPose2D> newPoses;
		constexpr size_t kKeepBehind = 4;
		const size_t first = std::min(robotIdx > kKeepBehind ? robotIdx - kKeepBehind : 0, rootIdx);
		if (!pathPoses.empty())
		{
			newPoses.assign(pathPoses.begin() + first, pathPoses.begin() + rootIdx + 1);
		}
		else
		{
			newPoses.push_back(out.originalInput.stateStart.pose);
		}
		const size_t newRootIdx = newPoses.size() - 1;
		std::vector<size_t> edgeEnd;
		sample_edges(edges, out.originalInput.ptgs, newPoses, edgeEnd);
		if (!partial)
		{
			if (newPoses.size() < 2 && goal->has_next_waypoint())
			{
				// The search starts at the waypoint: on to the next one.
				waypointAtGoal = true;
				return true;
			}
			if (newPoses.size() < 2)
			{
				// The search starts at the goal (its lattice cell): nothing
				// to drive.
				publish_empty_paths();
				endGoal(NavStatus::STATUS_SUCCESS, "reached", "The robot is at the goal");
				return true;
			}
			// End exactly at the goal (refinement may leave it slightly off),
			// with the heading the path arrives with if it is free:
			const double endPhi = goal->free_heading() ? newPoses.back().phi : goal->pose.phi;
			newPoses.back() = goal->pose;
			newPoses.back().phi = endPhi;
		}

		// The search edges were checked when created, maybe against older
		// obstacles: check the new part against the current ones.
		if (const auto hit = first_colliding_pose(
				newPoses, std::max(newRootIdx, robotIdx > first ? robotIdx - first : 0), index,
				footprintPoly, footprintRadius, validationMargin);
			hit)
		{
			RCLCPP_INFO(
				get_logger(),
				"Goal #%u: the new %s path hits an obstacle at (%.2f, %.2f): not published.",
				goal->id, partial ? "partial" : "full", hit->second.x, hit->second.y);
			rememberBlocking(hit->second, points);
			return false;
		}

		pathNodes.clear();
		auto itNode = nodes.begin();
		for (size_t i = 0; i < edgeEnd.size() && itNode != nodes.end(); i++)
		{
			++itNode;
			if (itNode != nodes.end())
			{
				pathNodes.push_back({itNode->nodeID_, edgeEnd[i], itNode->pose});
			}
		}

		robotIdx -= std::min(robotIdx, first);
		rootIdx = newRootIdx;
		pathPoses = std::move(newPoses);
		pathS = arc_lengths(pathPoses);
		publishedTarget = target;
		requestedTarget = requested;
		published = true;
		if (!searchPublished)
		{
			// (progress along this search's paths is measured from here)
			bestPathDist = std::numeric_limits<double>::infinity();
		}
		searchPublished = true;
		blockedPose.reset();
		failedSearches = 0;
		publishedFull = !partial;
		followerEngaged = false;
		revision++;

		const auto stamp = this->now();
		mrpt_nav_interfaces::msg::ReferencePath rp;
		rp.path = to_path_msg(pathPoses, 0, pathPoses.size(), frame_id_map_, stamp);
		rp.goal_id = goal->id;
		rp.revision = revision;
		// (paths to an intermediate waypoint are partial for the follower: it
		// waits at their end for the path to the next one, without finishing)
		rp.is_partial = partial || goal->has_next_waypoint();
		pub_reference_path_->publish(rp);

		// Also as a waypoint sequence (other path followers, visualization):
		publishWaypoints(pathPoses.size(), stamp);

		pub_committed_path_->publish(to_path_msg(pathPoses, 0, rootIdx + 1, frame_id_map_, stamp));
		pub_tentative_path_->publish(
			to_path_msg(pathPoses, rootIdx, pathPoses.size(), frame_id_map_, stamp));

		// Milestones at INFO, other updates only in debug mode:
		const auto pathMsg = mrpt::format(
			"Goal #%u: published %s path (rev. %u, %zu poses, %.1f m, %.1f s after goal)", goal->id,
			partial ? "PARTIAL" : "full", revision, pathPoses.size(), pathS.back(),
			now_seconds() - tGoalStart);
		if (logNextPath || (!partial && !loggedFullPath))
		{
			logNextPath = false;
			loggedFullPath = loggedFullPath || !partial;
			RCLCPP_INFO_STREAM(get_logger(), pathMsg);
		}
		else
		{
			RCLCPP_DEBUG_STREAM(get_logger(), pathMsg);
		}
		return true;
	};

	// Publishes the path up to pose `idx` (exclusive), so the follower stops
	// before it while a new path is searched:
	auto publishTruncated = [&](size_t idx)
	{
		const auto stamp = this->now();
		mrpt_nav_interfaces::msg::ReferencePath rp;
		rp.path = to_path_msg(pathPoses, 0, std::max<size_t>(idx, 2), frame_id_map_, stamp);
		rp.goal_id = goal->id;
		rp.revision = ++revision;
		rp.is_partial = true;
		pub_reference_path_->publish(rp);
		publishWaypoints(std::min(std::max<size_t>(idx, 2), pathPoses.size()), stamp);
		pub_tentative_path_->publish(to_path_msg({}, 0, 0, frame_id_map_, stamp));
		publishedFull = false;
	};

	// Publishes again all of the current path (cut by publishTruncated()):
	auto publishWhole = [&](bool full)
	{
		const auto stamp = this->now();
		mrpt_nav_interfaces::msg::ReferencePath rp;
		rp.path = to_path_msg(pathPoses, 0, pathPoses.size(), frame_id_map_, stamp);
		rp.goal_id = goal->id;
		rp.revision = ++revision;
		rp.is_partial = !full || goal->has_next_waypoint();
		pub_reference_path_->publish(rp);
		publishWaypoints(pathPoses.size(), stamp);
		pub_committed_path_->publish(to_path_msg(pathPoses, 0, rootIdx + 1, frame_id_map_, stamp));
		pub_tentative_path_->publish(
			to_path_msg(pathPoses, rootIdx, pathPoses.size(), frame_id_map_, stamp));
		publishedFull = full;
	};

	// Updates the status (published on changes, else by the timer) and the details
	// shown in 3D views, from the state of the current goal:
	auto updateStatus = [&](const std::string& followerStatus, bool followerBlockedNow,
							const std::optional<TPose2D>& rp)
	{
		if (!goal)
		{
			return;
		}
		const double t = now_seconds();
		const double sinceProgress = t - tLastProgress;
		const bool stalledNow = no_progress_timeout_ > 0 && no_progress_warn_fraction_ > 0 &&
								sinceProgress > no_progress_warn_fraction_ * no_progress_timeout_;

		uint8_t state = NavigationStatus::STATE_PLANNING;
		std::string reason;
		std::string message = "Searching for a first path";
		if (waiting())
		{
			state = NavigationStatus::STATE_BLOCKED;
			reason = "waiting_obstacle";
			message =
				waitingWaypoint
					? mrpt::format(
						  "Waiting for waypoint %zu to be clear of obstacles", goal->current + 1)
					: std::string("Waiting for the obstacle ahead to clear the path");
		}
		else if (stalledNow)
		{
			state = NavigationStatus::STATE_STALLED;
			const char* cause = nullptr;
			if (followerBlockedNow)
			{
				reason = "follower_blocked";
				cause = "the robot is blocked by an obstacle";
			}
			else if (followerWaitingSince)
			{
				reason = "waiting_partial_path";
				cause = "waiting for a longer path";
			}
			else if (!publishedFull && planner.search_can_continue())
			{
				reason = "searching";
				cause = "still searching for a full path";
			}
			else
			{
				reason = "no_progress";
			}
			message = mrpt::format(
				"No progress for %.0f s (gives up at %.0f s)", sinceProgress, no_progress_timeout_);
			if (cause != nullptr)
			{
				message += std::string(": ") + cause;
			}
		}
		else if (followerBlockedNow)
		{
			state = NavigationStatus::STATE_BLOCKED;
			reason = "follower_blocked";
			message = "The robot is blocked by an obstacle";
		}
		else if (searchPublished)
		{
			state = publishedFull ? NavigationStatus::STATE_FOLLOWING
								  : NavigationStatus::STATE_FOLLOWING_PARTIAL;
			message = publishedFull ? "" : "Following a partial path";
		}
		else if (published || replans > 0)
		{
			state = NavigationStatus::STATE_REPLANNING;
			message = "Searching for a new path";
		}

		const bool changed = !lastState || *lastState != state || lastReason != reason;
		lastState = state;
		lastReason = reason;
		if (stalledNow && !stalled)
		{
			RCLCPP_WARN(get_logger(), "Goal #%u: %s", goal->id, message.c_str());
		}
		else if (!stalledNow && stalled)
		{
			RCLCPP_INFO(
				get_logger(), "Goal #%u: progress again (%s).", goal->id,
				nav_status::state_name(state));
		}
		stalled = stalledNow;

		constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
		const bool onPath = published && robotIdx < pathPoses.size() && robotIdx < pathS.size();
		update_status(
			[&](NavigationStatus& st)
			{
				st.state = state;
				st.level = state == NavigationStatus::STATE_PLANNING ||
								   state == NavigationStatus::STATE_FOLLOWING ||
								   state == NavigationStatus::STATE_FOLLOWING_PARTIAL
							   ? NavigationStatus::LEVEL_OK
							   : NavigationStatus::LEVEL_WARN;
				st.reason = reason;
				st.message = message;
				st.elapsed = static_cast<float>(t - tGoalStart);
				st.distance_to_goal =
					rp ? static_cast<float>((rp->translation() - goal->pose.translation()).norm())
					   : kNaN;
				st.remaining_path_length =
					onPath ? static_cast<float>(pathS.back() - pathS[robotIdx]) : kNaN;
				st.path_is_partial = published && !publishedFull;
				st.eta = onPath && publishedFull
							 ? static_cast<float>(
								   static_cast<double>(pathPoses.size() - 1 - robotIdx) *
								   PATH_SAMPLE_PERIOD)
							 : kNaN;
				st.time_since_progress = static_cast<float>(sinceProgress);
				st.no_progress_timeout = static_cast<float>(no_progress_timeout_);
				st.replans = static_cast<uint16_t>(std::min<uint32_t>(replans, 65535));
				st.follower_status = followerStatus;
			},
			changed);
		update_hud(
			[&](nav_status::HudExtras& h)
			{
				h.blockedPose = blockedPose;
				h.partialEnd = searchPublished && !publishedFull && !pathPoses.empty()
								   ? std::optional<TPose2D>(pathPoses.back())
								   : std::nullopt;
				h.blockingPoints.clear();
				for (const auto& [key, entry] : blockedMemory)
				{
					h.blockingPoints.push_back(entry.second);
				}
			});
	};

	// The obstacle point hit by the robot footprint at `pose`, if any:
	auto footprintHit = [&](const TPose2D& pose) -> std::optional<TPoint2D>
	{
		if (!plannerReady)
		{
			return std::nullopt;
		}
		std::vector<mpp::ObstacleSource::Ptr> unusedSources;
		std::vector<mrpt::maps::CPointsMap::Ptr> points;
		auto unusedBbox = mrpt::math::TBoundingBoxf::PlusMinusInfinity();
		build_obstacles(pose, unusedSources, &points, nullptr, unusedBbox);
		return obstacleIndex(points).collides(pose, footprintPoly, footprintRadius, 0.0);
	};

	// For a position goal (free heading): the first heading, from `pose.phi`
	// on, at which the footprint fits, if any. Its heading is only a hint, so a
	// goal is not refused because the footprint hits something at that one.
	auto headingThatFits = [&](const TPose2D& pose) -> std::optional<double>
	{
		if (!plannerReady)
		{
			return pose.phi;
		}
		std::vector<mpp::ObstacleSource::Ptr> unusedSources;
		std::vector<mrpt::maps::CPointsMap::Ptr> points;
		auto unusedBbox = mrpt::math::TBoundingBoxf::PlusMinusInfinity();
		build_obstacles(pose, unusedSources, &points, nullptr, unusedBbox);
		const auto index = obstacleIndex(points);
		constexpr int kHeadings = 24;  // every 15 deg
		for (int k = 0; k < kHeadings; k++)
		{
			TPose2D p = pose;
			p.phi = mrpt::math::wrapToPi(pose.phi + 2 * M_PI * k / kHeadings);
			if (!index.collides(p, footprintPoly, footprintRadius, 0.0))
			{
				return p.phi;
			}
		}
		return std::nullopt;
	};

	// Makes goal->pose the current waypoint (if a sequence), skipping those in
	// collision that allow it. A goal (or waypoint) in collision can not be
	// reached: the goal fails now instead of driving toward it with partial
	// paths. Returns false if the goal ended.
	auto selectWaypoint = [&]() -> bool
	{
		while (true)
		{
			if (!goal->waypoints.empty())
			{
				goal->pose = goal->waypoints.at(goal->current).pose;
			}
			auto hit = footprintHit(goal->pose);
			if (hit && goal->free_heading())
			{
				if (const auto phi = headingThatFits(goal->pose); phi)
				{
					goal->pose.phi = *phi;
					hit.reset();
				}
			}
			if (!hit)
			{
				waitingWaypoint = false;
				break;
			}
			const bool isWaypoint = !goal->waypoints.empty();
			if (goal->waitIfBlocked)
			{
				if (!waitingWaypoint)
				{
					RCLCPP_WARN(
						get_logger(),
						"Goal #%u: the robot footprint at waypoint %zu/%zu hits an obstacle at "
						"(%.2f, %.2f): waiting for it to clear.",
						goal->id, goal->current + 1, goal->waypoints.size(), hit->x, hit->y);
				}
				waitingWaypoint = true;
				break;
			}
			if (isWaypoint && goal->has_next_waypoint() && goal->waypoints[goal->current].allowSkip)
			{
				RCLCPP_WARN(
					get_logger(),
					"Goal #%u: the robot footprint at waypoint %zu/%zu hits an obstacle at (%.2f, "
					"%.2f): skipped.",
					goal->id, goal->current + 1, goal->waypoints.size(), hit->x, hit->y);
				goal->current++;
				continue;
			}
			RCLCPP_WARN(
				get_logger(),
				"Goal #%u: the robot footprint at the %s hits an obstacle at (%.2f, %.2f): "
				"rejected.",
				goal->id, isWaypoint ? "waypoint" : "goal", hit->x, hit->y);
			publish_empty_paths();
			endGoal(
				NavStatus::STATUS_ERROR, "goal_in_collision",
				isWaypoint
					? mrpt::format(
						  "The robot footprint at waypoint %zu hits an obstacle", goal->current + 1)
					: std::string("The robot footprint at the goal hits an obstacle"));
			return false;
		}
		update_status([&](NavigationStatus& st) { setGoalStatus(st); }, false);
		return true;
	};

	// Waypoint sequences: goes on to the next waypoint. The search starts
	// from the end of the current path (the waypoint) if the robot is about to
	// get there (see predictedStart()), so it keeps driving meanwhile.
	auto nextWaypoint = [&]()
	{
		waypointAtGoal = false;
		RCLCPP_DEBUG(
			get_logger(), "Goal #%u: waypoint %zu/%zu at (%.2f, %.2f) reached.", goal->id,
			goal->current + 1, goal->waypoints.size(), goal->pose.x, goal->pose.y);
		goal->current++;
		if (!selectWaypoint())
		{
			return;
		}
		// Progress is measured toward the new target:
		restarts = 0;
		failedSearches = 0;
		retryAt.reset();
		stalled = false;
		bestGoalDist = std::numeric_limits<double>::infinity();
		bestPathDist = std::numeric_limits<double>::infinity();
		tLastProgress = now_seconds();
		publishedFull = false;
		followerWaitingSince.reset();
		lastState.reset();
		if (waitingWaypoint)
		{
			// (the follower stops at the end of the path to the previous one)
			return;
		}
		const auto from = predictedStart(std::numeric_limits<size_t>::max());
		if (!from)
		{
			publish_empty_paths();
			endGoal(NavStatus::STATUS_ERROR, "no_robot_pose", "The robot pose is unknown");
			return;
		}
		startSearch(from->first, from->second);
	};

	while (true)
	{
		const double tCycleStart = now_seconds();

		// Events:
		std::optional<ActiveGoal> newGoal;
		bool cancel = false;
		std::string followerStatus;
		bool statusChanged = false;
		bool followerActiveSeen = false;
		bool followerHasId = false;
		uint32_t followerGoalId = 0;
		uint32_t followerRevision = 0;
		{
			std::unique_lock lck(goal_cs_);
			if (shutting_down_)
			{
				break;
			}
			if (ptgs_ready_ || ptgs_failed_)
			{
				// (until then, a goal waits: it is taken once the PTGs are ready)
				newGoal = std::exchange(pending_goal_, std::nullopt);
			}
			cancel = std::exchange(cancel_requested_, false);
			followerStatus = last_follower_status_;
			statusChanged = std::exchange(follower_status_changed_, false);
			followerActiveSeen = std::exchange(follower_active_seen_, false);
			followerHasId = follower_status_has_id_;
			followerGoalId = follower_status_goal_id_;
			followerRevision = follower_status_revision_;
		}

		if (!plannerReady && ptgs_ready_)
		{
			planner.params_from_yaml(planner_params_yaml_);
			footprintPoly = mpp::robotShapeAsPolygon(ptgs_.robotShape);
			for (const auto& p : footprintPoly)
			{
				footprintRadius = std::max(footprintRadius, p.norm());
			}
			validationMargin = 0.5 * distance_to_footprint(footprintPoly, {0, 0});
			for (const auto& ptg : ptgs_.ptgs)
			{
				maxLinSpeed = std::max(maxLinSpeed, ptg->getMaxLinVel());
			}
			plannerReady = true;
		}

		if (newGoal && !ptgs_ready_)
		{
			RCLCPP_ERROR(
				get_logger(), "Goal #%u rejected: the PTGs failed to initialize.", newGoal->id);
			newGoal.reset();
		}

		bool goalStartedNow = false;
		if (newGoal)
		{
			goalStartedNow = true;
			const bool wasNavigating = goal.has_value();
			if (goal)
			{
				endGoal(NavStatus::STATUS_CANCELLED, "replaced", "Replaced by a new goal");
			}
			goal = std::move(newGoal);
			lastState.reset();
			update_status(
				[&](NavigationStatus& st)
				{
					st = nav_status::make_status(NavigationStatus::STATE_PLANNING);
					setGoalStatus(st);
					st.message = "Searching for a first path";
				},
				false /* published once its first waypoint is selected */);
			tGoalStart = now_seconds();
			restarts = 0;
			replans = 0;
			stalled = false;
			blockedPose.reset();
			failedSearches = 0;
			retryAt.reset();
			blockedRestarts = 0;
			blockedReplanned = false;
			bestGoalDist = std::numeric_limits<double>::infinity();
			bestPathDist = std::numeric_limits<double>::infinity();
			tLastProgress = tGoalStart;
			blockedMemory.clear();
			revision = 0;
			published = false;
			publishedFull = false;
			logNextPath = true;
			loggedFullPath = false;
			followerEngaged = false;
			waypointAtGoal = false;
			if (waitCutIdx && *waitCutIdx < pathPoses.size())
			{
				// (beyond the cut, the old path is blocked)
				pathPoses.resize(*waitCutIdx);
				pathS.resize(*waitCutIdx);
				rootIdx = std::min(rootIdx, pathPoses.size() - 1);
			}
			waitCutIdx.reset();
			waitingWaypoint = false;
			if (!wasNavigating)
			{
				// (the path of a goal being followed may be continued instead)
				pathPoses.clear();
				pathS.clear();
				rootIdx = 0;
				robotIdx = 0;
			}
			try
			{
				if (!selectWaypoint())
				{
					// (ended: in collision)
				}
				else if (waitingWaypoint)
				{
					// (the robot stops until the first waypoint is clear)
					publish_empty_paths();
					pathPoses.clear();
					pathS.clear();
					rootIdx = 0;
					robotIdx = 0;
				}
				else if (const auto from = predictedStart(std::numeric_limits<size_t>::max()); from)
				{
					startSearch(from->first, from->second);
				}
				else
				{
					publish_empty_paths();
					endGoal(NavStatus::STATUS_ERROR, "no_robot_pose", "The robot pose is unknown");
				}
			}
			catch (const std::exception& e)
			{
				RCLCPP_ERROR(get_logger(), "Goal manager: %s", e.what());
				publish_empty_paths();
				endGoal(
					NavStatus::STATUS_ERROR, "planning_error",
					std::string("Planning error: ") + e.what());
			}
		}
		if (goalStartedNow)
		{
			updateStatus(followerStatus, false, robotPose());
		}
		if (cancel && goal &&
			((goal->action && goal->action->is_canceling()) ||
			 (goal->waypointsAction && goal->waypointsAction->is_canceling())))
		{
			publish_empty_paths();
			endGoal(NavStatus::STATUS_CANCELLED, "canceled", "Canceled by the client");
		}

		if (goal && plannerReady)
		{
			try
			{
				const auto rp = robotPose();

				// Follower status: with statuses carrying the path they refer
				// to, only those for the latest path published for this goal
				// count (the previous path may be reported late, e.g. as
				// reached). Otherwise, act on terminal states only once the
				// follower is following one of our paths for this goal.
				const bool statusHasIds = sub_follower_status_ex_ != nullptr;
				const bool statusIsCurrent =
					!statusHasIds ||
					(followerHasId && followerGoalId == goal->id && followerRevision == revision);
				// Failures to follow a path of the current search also hold
				// for its later revisions (published meanwhile: they share
				// the committed part with it):
				const bool failureIsCurrent =
					!statusHasIds || (followerHasId && followerGoalId == goal->id &&
									  followerRevision >= searchFirstRevision);
				if (statusIsCurrent && (followerActiveSeen || followerStatus == FOLLOWER_RUNNING ||
										followerStatus == FOLLOWER_WAITING))
				{
					followerEngaged = published;
				}
				const bool isBlocked = followerStatus == FOLLOWER_BLOCKED;
				if ((statusHasIds || followerEngaged) && statusChanged)
				{
					if (statusIsCurrent && followerStatus == FOLLOWER_REACHED && publishedFull)
					{
						endGoal(NavStatus::STATUS_SUCCESS, "reached", "Goal reached");
					}
					else if (statusIsCurrent && followerStatus == FOLLOWER_FAILED)
					{
						endGoal(
							NavStatus::STATUS_ERROR, "follower_failed", "The path follower failed");
					}
					else if (
						failureIsCurrent &&
						((isBlocked && !blockedReplanned && !goal->waitIfBlocked) ||
						 followerStatus == "OffPathExceeded" || followerStatus == "MissedGoal"))
					{
						// (a follower that stays blocked on the new path is
						// replanned for periodically, see below)
						followerEngaged = false;
						if (isBlocked)
						{
							blockedReplanned = true;
							followerBlockedSince = now_seconds();
						}
						// (the follower stopped following the path: from where
						// the robot is, not ahead on that path)
						restartSearch(true, followerStatus.c_str(), 0);
					}
				}

				// A follower waiting at the end of a partial path for too long:
				// the search is not extending it (stuck or blocked), so start
				// another one from the robot.
				// (a backstop: the search timeout normally restarts it first)
				const double kMaxWaitForPath =
					1.5 * planner.params_.maximumComputationTime + 5.0;	 // [s]
				if (goal && !waiting() && statusIsCurrent && followerStatus == FOLLOWER_WAITING &&
					published)
				{
					if (!followerWaitingSince)
					{
						followerWaitingSince = now_seconds();
					}
					else if (now_seconds() - *followerWaitingSince > kMaxWaitForPath)
					{
						followerWaitingSince.reset();
						restartSearch(true, "the follower waits for a path");
					}
				}
				else
				{
					followerWaitingSince.reset();
				}

				// A follower blocked for long, while the path is still clear for
				// the search (e.g. it can not track a tight maneuver close to
				// obstacles): plan again from the robot, instead of waiting
				// forever (until no_progress_timeout). Its status may not change
				// again, so it is not required to be for the latest revision,
				// but for a path of the current search (not one that a search
				// started meanwhile is replacing).
				constexpr double kMaxBlocked = 5.0;	 // [s]
				// (goals that wait for obstacles just wait)
				const bool followerBlocked = goal && !goal->waitIfBlocked && isBlocked &&
											 searchPublished && failureIsCurrent;
				if (followerBlocked)
				{
					if (!followerBlockedSince)
					{
						followerBlockedSince = now_seconds();
					}
					else if (now_seconds() - *followerBlockedSince > kMaxBlocked)
					{
						followerBlockedSince.reset();
						blockedRestarts++;
						if (tooManyRestarts(blockedRestarts))
						{
							publish_empty_paths();
							endGoal(
								NavStatus::STATUS_ERROR, "follower_blocked",
								"The path follower stays blocked");
						}
						else
						{
							restartSearch(true, "the follower stays blocked", 0);
						}
					}
				}
				else
				{
					followerBlockedSince.reset();
					if (goal && followerStatus == FOLLOWER_RUNNING)
					{
						blockedRestarts = 0;
						blockedReplanned = false;
					}
				}

				// Progress log, to diagnose searches that do not finish (in debug
				// mode while the goal makes progress):
				if (goal && now_seconds() - tLastHeartbeat > HEARTBEAT_PERIOD)
				{
					tLastHeartbeat = now_seconds();
					const bool logAtInfo = !publishedFull ||
										   now_seconds() - tLastProgress > HEARTBEAT_PERIOD ||
										   (isBlocked && failureIsCurrent);
					const auto progressMsg = mrpt::format(
						"Goal #%u: %.0f s after the goal, search %.0f s old, %s, follower: %s, "
						"search %s, last progress %.0f s ago.",
						goal->id, now_seconds() - tGoalStart, now_seconds() - tSearchStart,
						publishedFull ? "full path published"
									  : (published ? "partial path published" : "no path yet"),
						followerStatus.c_str(), planner.search_can_continue() ? "running" : "ended",
						now_seconds() - tLastProgress);
					if (logAtInfo)
					{
						RCLCPP_INFO_STREAM(get_logger(), progressMsg);
					}
					else
					{
						RCLCPP_DEBUG_STREAM(get_logger(), progressMsg);
					}
				}

				// Without the follower status, reached goals never end as succeeded
				// (e.g. a topic name outside the follower namespace): say so once.
				// Any status received, even an old one, proves the topic is right:
				// the follower publishes a latched one at startup.
				if (goal && published && followerStatus.empty() && !warnedNoFollowerStatus &&
					now_seconds() - tGoalStart > 10.0)
				{
					warnedNoFollowerStatus = true;
					const bool ex = sub_follower_status_ex_ != nullptr;
					const char* topic = ex ? sub_follower_status_ex_->get_topic_name()
										: sub_follower_status_
											? sub_follower_status_->get_topic_name()
											: "(none)";
					RCLCPP_WARN(
						get_logger(),
						"No path follower status received on '%s' since startup: reached goals "
						"cannot end as succeeded. Check %s (namespace?).",
						topic, ex ? "topic_follower_status_ex_sub" : "topic_follower_status_sub");
				}

				// Robot progress along the published path:
				if (goal && rp && !pathPoses.empty())
				{
					robotIdx = nearest_pose(pathPoses, rp->translation(), robotIdx);
				}

				// Waiting for the current waypoint to be clear of obstacles:
				if (goal && waitingWaypoint && selectWaypoint() && !waitingWaypoint)
				{
					RCLCPP_INFO(
						get_logger(), "Goal #%u: waypoint %zu/%zu is clear: going on.", goal->id,
						goal->current + 1, goal->waypoints.size());
					lastState.reset();
					if (const auto from = predictedStart(std::numeric_limits<size_t>::max()); from)
					{
						startSearch(from->first, from->second);
					}
					else
					{
						publish_empty_paths();
						endGoal(
							NavStatus::STATUS_ERROR, "no_robot_pose", "The robot pose is unknown");
					}
				}

				// Waypoint sequences: on to the next waypoint once within its
				// allowed distance, or a bit before the end of the full path to
				// it (the path to the next one is then published before the
				// robot stops there), or if the robot waits at that end anyway.
				if (goal && rp && goal->has_next_waypoint() && !waiting())
				{
					const auto& wp = goal->waypoints[goal->current];
					const double remaining = publishedFull && robotIdx < pathS.size()
												 ? pathS.back() - pathS[robotIdx]
												 : std::numeric_limits<double>::infinity();
					const double switchDist =
						std::max(wp.allowedDistance, robotSpeed() * start_lookahead_time_);
					const bool waitingAtEnd =
						publishedFull && statusIsCurrent && followerStatus == FOLLOWER_WAITING;
					if (waypointAtGoal || waitingAtEnd || remaining <= switchDist ||
						(rp->translation() - wp.pose.translation()).norm() <= wp.allowedDistance)
					{
						nextWaypoint();
					}
				}

				// Progress toward the goal: give up after no_progress_timeout
				// without any. (Meanwhile, blocked paths and failed searches
				// are replanned.)
				if (goal && goal->waitIfBlocked && (waiting() || (isBlocked && failureIsCurrent)))
				{
					tLastProgress = now_seconds();
				}
				if (goal && rp)
				{
					const double dGoal = (rp->translation() - goal->pose.translation()).norm();
					if (dGoal < bestGoalDist - kMinProgress)
					{
						bestGoalDist = dGoal;
						tLastProgress = now_seconds();
					}
					if (publishedFull && robotIdx < pathS.size())
					{
						const double dPath = pathS.back() - pathS[robotIdx];
						if (dPath < bestPathDist - kMinProgress)
						{
							// (not the first path of the search: the robot moved)
							if (std::isfinite(bestPathDist))
							{
								tLastProgress = now_seconds();
							}
							bestPathDist = dPath;
						}
					}
					if (no_progress_timeout_ > 0 &&
						now_seconds() - tLastProgress > no_progress_timeout_)
					{
						RCLCPP_WARN(
							get_logger(),
							"Goal #%u: no progress toward the goal for %.0f s (closest: %.2f m): "
							"giving up.",
							goal->id, no_progress_timeout_, bestGoalDist);
						publish_empty_paths();
						endGoal(
							NavStatus::STATUS_ERROR, "no_progress",
							mrpt::format(
								"No progress toward the goal for %.0f s", no_progress_timeout_));
					}
				}

				// Current obstacles:
				std::vector<mpp::ObstacleSource::Ptr> obsSources;
				std::vector<mrpt::maps::CPointsMap::Ptr> obsPoints;
				if (goal && continuous_planning_)
				{
					auto unusedBbox = mrpt::math::TBoundingBoxf::PlusMinusInfinity();
					build_obstacles(
						rp ? *rp : goal->pose, obsSources, &obsPoints, nullptr, unusedBbox);
					// (for the search, not for validating paths: it avoids
					// them, and they may be gone)
					if (auto mem = rememberedObstacles(rp ? *rp : goal->pose); mem)
					{
						obsSources.push_back(mem);
					}
				}

				// Is the rest of the published path still clear?
				if (goal && continuous_planning_ && rp && robotIdx + 1 < pathPoses.size())
				{
					const auto hitInfo = first_colliding_pose(
						pathPoses, robotIdx + 1, obstacleIndex(obsPoints), footprintPoly,
						footprintRadius, validationMargin);
					if (!hitInfo && waitCutIdx)
					{
						RCLCPP_INFO(
							get_logger(), "Goal #%u: the path is clear again: going on.", goal->id);
						waitCutIdx.reset();
						blockedPose.reset();
						lastState.reset();
						publishWhole(waitCutFromFull);
						// (the search was paused: its time limit counts without the wait)
						tSearchStart += now_seconds() - tWaitStart;
					}
					else if (hitInfo && goal->waitIfBlocked)
					{
						// Stop well before it, and wait (the follower stops at
						// the end of the cut path):
						constexpr double kStopBefore = 1.0;	 // [m]
						const size_t hit = hitInfo->first;
						size_t stopIdx = hit;
						while (stopIdx > robotIdx + 1 && pathS[hit] - pathS[stopIdx] < kStopBefore)
						{
							stopIdx--;
						}
						// (cut again only if the obstacle got closer)
						if (!waitCutIdx || stopIdx + 1 < *waitCutIdx)
						{
							RCLCPP_WARN(
								get_logger(),
								"Goal #%u: the path is blocked %.1f m ahead, at (%.2f, %.2f), "
								"by an obstacle at (%.2f, %.2f): waiting for it to clear.",
								goal->id, pathS[hit] - pathS[robotIdx], pathPoses[hit].x,
								pathPoses[hit].y, hitInfo->second.x, hitInfo->second.y);
							if (!waitCutIdx)
							{
								waitCutFromFull = publishedFull;
								tWaitStart = now_seconds();
							}
							waitCutIdx = stopIdx + 1;
							blockedPose = pathPoses[hit];
							publishTruncated(*waitCutIdx);
						}
					}
					else if (hitInfo)
					{
						const std::optional<size_t> hit = hitInfo->first;
						// Stop well before it while searching a new path:
						constexpr double kStopBefore = 1.0;	 // [m]
						size_t stopIdx = *hit;
						while (stopIdx > robotIdx + 1 && pathS[*hit] - pathS[stopIdx] < kStopBefore)
						{
							stopIdx--;
						}
						RCLCPP_WARN(
							get_logger(),
							"Goal #%u: the path is blocked %.1f m ahead, at (%.2f, %.2f), by an "
							"obstacle at (%.2f, %.2f).",
							goal->id, pathS[*hit] - pathS[robotIdx], pathPoses[*hit].x,
							pathPoses[*hit].y, hitInfo->second.x, hitInfo->second.y);
						rememberBlocking(hitInfo->second, obsPoints);
						blockedPose = pathPoses[*hit];
						// Only the part before the obstacle remains (and the
						// committed part, if it ends well before it, to go on from
						// its end). A committed end closer to it may already touch
						// it (the validation margin tolerates some overlap), and a
						// search from there would keep the robot that close.
						const bool fromRobot = *hit <= rootIdx || rootIdx <= robotIdx ||
											   rootIdx > stopIdx || rootTooClose();
						// A search from the committed path end: the robot must not
						// drive past it meanwhile, or the new path would start
						// behind the robot.
						publishTruncated((fromRobot ? stopIdx : rootIdx) + 1);
						const size_t keep = stopIdx + 1;
						if (keep < pathPoses.size())
						{
							pathPoses.resize(keep);
							pathS.resize(keep);
						}
						restartSearch(fromRobot, "path blocked", stopIdx);
					}
				}

				// Move the search root ahead of the robot on the path: the path
				// up to it is committed.
				// (only when the robot gets close to it, not every cycle: it would
				// move ahead of a stopped robot)
				const double sStitch = goal && !pathS.empty()
										   ? pathS[robotIdx] + stitch_lookahead_time_ * maxLinSpeed
										   : 0.0;
				if (goal && !waiting() && continuous_planning_ && published && rp &&
					!pathNodes.empty() && pathS[rootIdx] < sStitch)
				{
					// The first node far enough ahead, or else the last one (the
					// end of a short partial path, which the robot will drive
					// anyway), so the search never goes on from behind the robot:
					for (size_t k = 0; k < pathNodes.size(); k++)
					{
						if (pathS[pathNodes[k].poseIdx] < sStitch && k + 1 < pathNodes.size())
						{
							continue;
						}
						// The search may have rewired the node (a cheaper parent
						// and a new exact pose in its cell) after it was
						// published: the path would then jump at the root.
						const auto& nodesNow = lastOut.motionTree.nodes();
						const auto itNow = nodesNow.find(pathNodes[k].id);
						if (itNow == nodesNow.end() ||
							(itNow->second.pose.translation() - pathNodes[k].treePose.translation())
									.norm() > 1e-6 ||
							std::abs(mrpt::math::wrapToPi(
								itNow->second.pose.phi - pathNodes[k].treePose.phi)) > 1e-6)
						{
							RCLCPP_DEBUG(
								get_logger(),
								"Goal #%u: the node to re-root at changed in the search: waiting "
								"for the next path.",
								goal->id);
							break;
						}
						if (planner.reroot(pathNodes[k].id))
						{
							rootIdx = pathNodes[k].poseIdx;
							pathNodes.erase(pathNodes.begin(), pathNodes.begin() + k + 1);
							pub_committed_path_->publish(
								to_path_msg(pathPoses, 0, rootIdx + 1, frame_id_map_, this->now()));
							// Progress: the search time and restarts count from here.
							tSearchStart = now_seconds();
							restarts = 0;
						}
						break;
					}
				}

				// Retry a search that ended with no path to follow:
				if (goal && retryAt && now_seconds() >= *retryAt)
				{
					if (const auto from = predictedStart(std::numeric_limits<size_t>::max()); from)
					{
						startSearch(from->first, from->second);	 // (clears retryAt)
					}
					else
					{
						// No robot pose yet: try again later.
						retryAt = now_seconds() + kRetryPeriod;
					}
				}

				// Search (paused while waiting for obstacles):
				if (goal && !waiting() && planner.search_can_continue())
				{
					if (!obsSources.empty() && !searchJustStarted)
					{
						planner.set_obstacles(obsSources);
						refreshCostmaps(obsPoints);
					}
					searchJustStarted = false;
					const double sinceSearch = now_seconds() - tSearchStart;
					double budget =
						std::max(0.05, replan_period_ - (now_seconds() - tCycleStart) - 0.05);
					if (!searchPublished && anytime_first_path_time_ > 0)
					{
						// Until this search publishes a first path, search in
						// short slices to check for a partial path in time:
						constexpr double kAnytimeSlice = 0.1;  // [s]
						budget = std::min(
							budget, sinceSearch < anytime_first_path_time_
										? std::max(0.01, anytime_first_path_time_ - sinceSearch)
										: kAnytimeSlice);
					}

					mpp::PlannerOutput out;
					{
						out = planner.run(budget);
					}

					const double searchTime = now_seconds() - tSearchStart;
					bool restartedNow = false;
					if (out.success && out.goalNodeId)
					{
						if ((!publishedFull || publishedTarget != out.goalNodeId) &&
							!publishPath(out, *out.goalNodeId, false))
						{
							// (some edge hits the latest obstacles)
							restartSearch(true, "the new path is blocked");
							restartedNow = true;
						}
						else
						{
							// max_planning_restarts limits consecutive failures:
							restarts = 0;
						}
					}
					else if (
						!publishedFull && anytime_first_path_time_ > 0 &&
						now_seconds() - tSearchStart >= anytime_first_path_time_ &&
						out.bestNodeId && requestedTarget != out.bestNodeId)
					{
						// Best partial path, if it gets closer enough to the goal.
						// A full path is never replaced by a partial one: the
						// search may still be improving a solution it found.
						const auto& best = out.motionTree.nodes().at(*out.bestNodeId).pose;
						const auto& root = out.originalInput.stateStart.pose;
						const double dBest = (best.translation() - goal->pose.translation()).norm();
						const double dRoot = (root.translation() - goal->pose.translation()).norm();
						if (dBest <= dRoot - anytime_min_progress_ &&
							!publishPath(out, *out.bestNodeId, true))
						{
							// (the tree has edges checked against older
							// obstacles: search again with the current ones)
							restartSearch(true, "the new partial path is blocked");
							restartedNow = true;
						}
					}

					if (goal && !restartedNow && !planner.search_reached_goal() &&
						(!planner.search_can_continue() ||
						 searchTime > planner.params_.maximumComputationTime))
					{
						const char* why = planner.search_can_continue()
											  ? "search timeout"
											  : "no path in the search tree";
						// No motion at all from the start pose:
						const bool startBlocked =
							!planner.search_can_continue() && out.motionTree.nodes().size() <= 1;
						if (!planner.search_can_continue() && !searchPublished)
						{
							// Nothing to follow from this search: the obstacles
							// may change, so try again a while later.
							failedSearches++;
							const char* what = startBlocked
												   ? "no motion is possible from the start pose "
													 "(obstacles too close)"
												   : "no path found";
							if (tooManyRestarts(failedSearches))
							{
								RCLCPP_WARN(get_logger(), "Goal #%u: %s.", goal->id, what);
								publish_empty_paths();
								endGoal(NavStatus::STATUS_ERROR, "no_path", "No path found");
							}
							else
							{
								RCLCPP_WARN(
									get_logger(), "Goal #%u: %s: retrying in %.0f s (#%d).",
									goal->id, what, kRetryPeriod, failedSearches);
								replans++;
								retryAt = now_seconds() + kRetryPeriod;
							}
						}
						else
						{
							restartSearch(true, why);
						}
					}
					lastOut = std::move(out);
				}
				else if (
					goal && !waiting() && published && !publishedFull &&
					!planner.search_reached_goal() && !retryAt)
				{
					// The search ended outside run(): re-rooting keeps only the
					// subtree of the new root, which may have no open nodes left.
					// Go on with a new search from the end of the committed path
					// (not driving past it meanwhile), or from the robot if it
					// is already close to it.
					const bool fromRobot = rootTooClose();
					if (!fromRobot && rootIdx > robotIdx)
					{
						publishTruncated(rootIdx + 1);
					}
					restartSearch(fromRobot, "no open nodes after re-rooting");
				}

				// Status, and feedback from it:
				updateStatus(followerStatus, isBlocked && failureIsCurrent, rp);
				if (goal && goal->from_action())
				{
					const auto snap = status_snapshot();
					mrpt_nav_interfaces::msg::NavigationFeedback fb;
					fb.remaining_path_length = snap.remaining_path_length;
					fb.eta = snap.eta;
					fb.time_since_progress = snap.time_since_progress;
					fb.total_waypoints =
						static_cast<int16_t>(std::max<size_t>(1, goal->waypoints.size()));
					fb.reached_waypoints = static_cast<int16_t>(goal->current);
					if (rp)
					{
						fb.distance_to_goal = static_cast<float>(
							(rp->translation() - goal->pose.translation()).norm());
					}
					fb.status = snap.state_name;
					send_feedback(goal->action, fb);
					send_feedback(goal->waypointsAction, fb);
				}
			}
			catch (const std::exception& e)
			{
				RCLCPP_ERROR(get_logger(), "Goal manager: %s", e.what());
				publish_empty_paths();
				endGoal(
					NavStatus::STATUS_ERROR, "planning_error",
					std::string("Planning error: ") + e.what());
			}
		}

		// Wait for the next cycle, or an event:
		{
			std::unique_lock lck(goal_cs_);
			const double elapsed = now_seconds() - tCycleStart;
			// (no wait while searching for a first path)
			const bool searchingFirst = goal && !searchPublished && planner.search_can_continue();
			const double waitTime =
				!goal ? 1.0 : (searchingFirst ? 0.0 : std::max(0.0, replan_period_ - elapsed));
			goal_cv_.wait_for(
				lck, std::chrono::duration<double>(waitTime),
				[this]()
				{
					return shutting_down_ ||
						   (pending_goal_.has_value() && (ptgs_ready_ || ptgs_failed_)) ||
						   cancel_requested_ || follower_status_changed_;
				});
		}
	}
}

}  // namespace mrpt_tps_astar_planner
