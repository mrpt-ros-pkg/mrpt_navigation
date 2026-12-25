/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#include <gtest/gtest.h>
#include <mrpt_route_planner/RouteGraph.h>

#include <cmath>
#include <string>
#include <vector>

using mrpt::math::TPoint2D;
using mrpt::math::TPose2D;
using mrpt_route_planner::RouteGraph;

namespace
{
struct TestEdge
{
	int from;
	int to;
	bool twoWay;
};

/** A GeoJSON route graph with nodes at `pts` (ids 0..N-1), edges with ids from
 *  100, and lane offset metadata (except for the edges from node `noOffsetFrom`). */
std::string makeGraph(
	const std::vector<TPoint2D>& pts, const std::vector<TestEdge>& edges, int noOffsetFrom = -1)
{
	std::string s = R"({"type": "FeatureCollection", "features": [)";
	bool first = true;
	const auto add = [&](const std::string& f)
	{
		s += (first ? "" : ",") + f;
		first = false;
	};
	for (std::size_t i = 0; i < pts.size(); i++)
	{
		add(R"({"type": "Feature", "properties": {"id": )" + std::to_string(i) +
			R"(, "frame": "map"}, "geometry": {"type": "Point", "coordinates": [)" +
			std::to_string(pts[i].x) + ", " + std::to_string(pts[i].y) + "]}}");
	}
	int id = 100;
	const auto addEdge = [&](int a, int b)
	{
		const std::string meta = (a == noOffsetFrom) ? "" : R"(, "metadata": {"lane_offset": 1.0})";
		add(R"({"type": "Feature", "properties": {"id": )" + std::to_string(id++) +
			R"(, "startid": )" + std::to_string(a) + R"(, "endid": )" + std::to_string(b) + meta +
			R"(}, "geometry": {"type": "MultiLineString", "coordinates": []}})");
	};
	for (const auto& e : edges)
	{
		addEdge(e.from, e.to);
		if (e.twoWay)
		{
			addEdge(e.to, e.from);
		}
	}
	return s + "]}";
}

// A "T": 0 (0,0) - 1 (50,0) - 2 (100,0), and 1 - 3 (50,50); all two-way.
const std::vector<TPoint2D> T_PTS = {{0, 0}, {50, 0}, {100, 0}, {50, 50}};
const std::vector<TestEdge> T_EDGES = {{0, 1, true}, {1, 2, true}, {1, 3, true}};

// The T plus 4 (100,50), closing the loop 1-2-4-3-1:
const std::vector<TPoint2D> LOOP_PTS = {{0, 0}, {50, 0}, {100, 0}, {50, 50}, {100, 50}};
const std::vector<TestEdge> LOOP_EDGES = {
	{0, 1, true}, {1, 2, true}, {1, 3, true}, {2, 4, true}, {4, 3, true}};

bool passesNear(const mrpt_route_planner::Route& r, const TPoint2D& p, double tol = 1e-3)
{
	for (const auto& rp : r)
	{
		if ((rp.pt - p).norm() < tol)
		{
			return true;
		}
	}
	return false;
}

double routeLength(const mrpt_route_planner::Route& r)
{
	double len = 0;
	for (std::size_t i = 1; i < r.size(); i++)
	{
		len += (r[i].pt - r[i - 1].pt).norm();
	}
	return len;
}

}  // namespace

TEST(RouteGraph, LoadGeoJSON)
{
	const auto g = RouteGraph::FromGeoJSON(makeGraph(T_PTS, T_EDGES, 3), 0.5);
	EXPECT_EQ(g.nodes().size(), 4u);
	EXPECT_EQ(g.edges().size(), 6u);
	EXPECT_EQ(g.segments().size(), 3u);
	EXPECT_EQ(g.frame(), "map");
	for (const auto& e : g.edges())
	{
		EXPECT_NEAR(e.length, (g.nodes()[e.from] - g.nodes()[e.to]).norm(), 1e-9);
		// Without metadata, the default lane offset:
		EXPECT_DOUBLE_EQ(e.lane_offset, e.from == 3 ? 0.5 : 1.0);
	}
}

TEST(RouteGraph, LoadErrors)
{
	EXPECT_ANY_THROW(RouteGraph::FromGeoJSON("{not json"));
	EXPECT_ANY_THROW(RouteGraph::FromGeoJSON(R"({"type": "FeatureCollection"})"));
	// No edges:
	EXPECT_ANY_THROW(RouteGraph::FromGeoJSON(makeGraph(T_PTS, {})));
	// Unknown node:
	EXPECT_ANY_THROW(RouteGraph::FromGeoJSON(makeGraph(T_PTS, {{0, 7, false}})));
	// Repeated node id:
	std::string dup = makeGraph(T_PTS, T_EDGES);
	dup.replace(dup.find("\"id\": 1,"), 8, "\"id\": 2,");
	EXPECT_ANY_THROW(RouteGraph::FromGeoJSON(dup));
	// Ids which are not integers:
	for (const std::string id : {"1.5", "\"1\""})
	{
		std::string bad = makeGraph(T_PTS, T_EDGES);
		bad.replace(bad.find("\"id\": 1,"), 8, "\"id\": " + id + ",");
		EXPECT_ANY_THROW(RouteGraph::FromGeoJSON(bad)) << id;
		bad = makeGraph(T_PTS, T_EDGES);
		bad.replace(bad.find("\"startid\": 0,"), 13, "\"startid\": " + id + ",");
		EXPECT_ANY_THROW(RouteGraph::FromGeoJSON(bad)) << id;
	}
	// Nodes in different frames:
	std::string frames = makeGraph(T_PTS, T_EDGES);
	frames.replace(frames.find("\"frame\": \"map\""), 14, "\"frame\": \"utm\"");
	EXPECT_ANY_THROW(RouteGraph::FromGeoJSON(frames));
	EXPECT_ANY_THROW(RouteGraph::ReadFile("/nonexistent/graph.geojson"));
}

TEST(RouteGraph, LoadNav2RouteGraph)
{
	// As in nav2_route graphs: nodes without a frame, edges with LineString
	// geometry, costs and operations (ignored), repeated edge ids, and edge ids
	// equal to node ids (they are different things):
	const std::string text = R"({"type": "FeatureCollection", "name": "graph",
"crs": {"type": "name", "properties": {"name": "urn:ogc:def:crs:EPSG::3857"}},
"features": [
{"type": "Feature", "properties": {"id": 0}, "geometry": {"type": "Point", "coordinates": [0.0, 0.0]}},
{"type": "Feature", "properties": {"id": 1, "operations": {"stop": {"type": "stop", "trigger": "NODE"}}}, "geometry": {"type": "Point", "coordinates": [10.0, 0.0]}},
{"type": "Feature", "properties": {"id": 2}, "geometry": {"type": "Point", "coordinates": [10.0, 10.0]}},
{"type": "Feature", "properties": {"id": 10006, "startid": 0, "endid": 1, "cost": 3.0, "overridable": false, "metadata": {"speed_limit": 0.85}}, "geometry": {"type": "LineString", "coordinates": [[0.0, 0.0], [10.0, 0.0]]}},
{"type": "Feature", "properties": {"id": 10006, "startid": 1, "endid": 2, "operations": {"open_door": {"type": "open_door", "trigger": "ON_ENTER"}}}, "geometry": {"type": "LineString", "coordinates": [[10.0, 0.0], [10.0, 10.0]]}},
{"type": "Feature", "properties": {"id": 1, "startid": 2, "endid": 0}, "geometry": {"type": "MultiLineString", "coordinates": [[[10.0, 10.0], [0.0, 0.0]]]}}
]})";
	EXPECT_EQ(RouteGraph::FrameOfGeoJSON(text), "");
	const auto g = RouteGraph::FromGeoJSON(text, 0.0, std::nullopt, "map");
	EXPECT_EQ(g.frame(), "map");
	EXPECT_EQ(g.nodes().size(), 3u);
	ASSERT_EQ(g.edges().size(), 3u);
	// Costs are lengths:
	EXPECT_NEAR(g.edges()[0].length, 10.0, 1e-9);
	ASSERT_EQ(g.warnings().size(), 1u);
	EXPECT_NE(g.warnings().front().find("10006"), std::string::npos);
	const auto r = g.route(TPose2D(2, 0, 0), TPoint2D(10, 8), 50.0);
	ASSERT_TRUE(r.has_value());
	EXPECT_NEAR(routeLength(*r), 16, 1e-9);
}

TEST(RouteGraph, StraightRoute)
{
	const auto g = RouteGraph::FromGeoJSON(makeGraph(T_PTS, T_EDGES));
	const auto r = g.route(TPose2D(10, 1, 0), TPoint2D(90, -2), 50.0);
	ASSERT_TRUE(r.has_value());
	// Start and goal projected onto the road, through the junction:
	EXPECT_NEAR(r->front().pt.x, 10, 1e-9);
	EXPECT_NEAR(r->front().pt.y, 0, 1e-9);
	EXPECT_NEAR(r->back().pt.x, 90, 1e-9);
	EXPECT_NEAR(r->back().pt.y, 0, 1e-9);
	EXPECT_TRUE(passesNear(*r, {50, 0}));
	EXPECT_NEAR(routeLength(*r), 80, 1e-9);
	for (const auto& p : *r)
	{
		EXPECT_DOUBLE_EQ(p.lane_offset, 1.0);
	}
}

TEST(RouteGraph, TurnBackOrLoop)
{
	const auto g = RouteGraph::FromGeoJSON(makeGraph(LOOP_PTS, LOOP_EDGES));
	// At (60,0) heading +X, the goal (20,0) is behind:
	const TPose2D start(60, 0, 0);
	const TPoint2D goal(20, 0);

	// Turning back costs less than going around the loop (220 m):
	const auto rTurn = g.route(start, goal, 50.0);
	ASSERT_TRUE(rTurn.has_value());
	EXPECT_NEAR(routeLength(*rTurn), 40, 1e-9);
	EXPECT_FALSE(passesNear(*rTurn, {100, 50}));

	// ...unless turning back is too expensive:
	const auto rLoop = g.route(start, goal, 500.0);
	ASSERT_TRUE(rLoop.has_value());
	EXPECT_NEAR(routeLength(*rLoop), 220, 1e-9);
	EXPECT_TRUE(passesNear(*rLoop, {100, 50}));
	EXPECT_TRUE(passesNear(*rLoop, {50, 50}));
}

TEST(RouteGraph, TurnBackOnTheSameSegment)
{
	const auto g = RouteGraph::FromGeoJSON(makeGraph(LOOP_PTS, LOOP_EDGES));
	// Heading +X at (40,0), the goal (10,0) is behind on the same road: turning
	// back right there is shorter than turning back further ahead.
	const auto r = g.route(TPose2D(40, 0, 0), TPoint2D(10, 0), 50.0);
	ASSERT_TRUE(r.has_value());
	EXPECT_NEAR(routeLength(*r), 30, 1e-9);
}

TEST(RouteGraph, OneWayEdges)
{
	// 0 -> 1 only, 1 - 2 two-way:
	const std::vector<TPoint2D> pts = {{0, 0}, {50, 0}, {100, 0}};
	const auto g1 = RouteGraph::FromGeoJSON(makeGraph(pts, {{0, 1, false}, {1, 2, true}}));
	// The goal on 0 -> 1 cannot be reached from the other segment:
	EXPECT_FALSE(g1.route(TPose2D(80, 0, M_PI), TPoint2D(20, 0), 50.0).has_value());
	// The other way around, it can:
	const auto r1 = g1.route(TPose2D(10, 0, 0), TPoint2D(80, 0), 50.0);
	ASSERT_TRUE(r1.has_value());
	EXPECT_NEAR(routeLength(*r1), 70, 1e-9);
	// On the same segment, only along its direction:
	EXPECT_TRUE(g1.route(TPose2D(10, 0, 0), TPoint2D(30, 0), 50.0).has_value());
	EXPECT_FALSE(g1.route(TPose2D(30, 0, M_PI), TPoint2D(10, 0), 50.0).has_value());
}

TEST(RouteGraph, StartAlignedWithHeading)
{
	const auto g = RouteGraph::FromGeoJSON(makeGraph(T_PTS, T_EDGES));
	// Next to the junction, heading +Y: it starts on the road 1-3, not on 0-1.
	const auto r = g.route(TPose2D(49, 1, M_PI / 2), TPoint2D(50, 40), 50.0);
	ASSERT_TRUE(r.has_value());
	for (const auto& p : *r)
	{
		EXPECT_NEAR(p.pt.x, 50, 1e-9);
	}
	EXPECT_NEAR(routeLength(*r), 39, 1e-9);
}

TEST(RouteGraph, StartOnItsOwnCarriageway)
{
	// A divided road: two one-way carriageways 6 m apart, 0 -> 1 (y = 0, East)
	// and 2 -> 3 (y = 6, West), joined at their ends:
	const std::vector<TPoint2D> pts = {{0, 0}, {100, 0}, {100, 6}, {0, 6}};
	const auto g = RouteGraph::FromGeoJSON(
		makeGraph(pts, {{0, 1, false}, {1, 2, false}, {2, 3, false}, {3, 0, false}}));
	// Heading East, localized 3.5 m off its carriageway (closer to the other):
	const auto r = g.route(TPose2D(20, 3.5, 0), TPoint2D(80, 0), 50.0);
	ASSERT_TRUE(r.has_value());
	EXPECT_NEAR(r->front().pt.x, 20, 1e-9);
	EXPECT_NEAR(r->front().pt.y, 0, 1e-9);
	EXPECT_NEAR(routeLength(*r), 60, 1e-9);
	// The same, heading West: on the other one.
	const auto rw = g.route(TPose2D(80, 2.5, M_PI), TPoint2D(20, 6), 50.0);
	ASSERT_TRUE(rw.has_value());
	EXPECT_NEAR(rw->front().pt.y, 6, 1e-9);
	EXPECT_NEAR(routeLength(*rw), 60, 1e-9);
	// The road under a point along a heading, in its direction and lane:
	const auto road = g.nearestRoad(TPoint2D(50, 3.5), 0.0);
	ASSERT_TRUE(road.has_value());
	EXPECT_NEAR(road->pt.y, 0, 1e-9);
	EXPECT_NEAR(road->dir.x, 1, 1e-9);
	EXPECT_DOUBLE_EQ(road->lane_offset, 1.0);
}

TEST(RouteGraph, StartSnapWindow)
{
	const auto g = RouteGraph::FromGeoJSON(makeGraph(T_PTS, T_EDGES));
	// Next to the junction heading +Y, but only the closest road (0-1) counts:
	const auto r = g.route(TPose2D(49, 0.5, M_PI / 2), TPoint2D(50, 40), 50.0, 0.0);
	ASSERT_TRUE(r.has_value());
	EXPECT_NEAR(r->front().pt.y, 0, 1e-9);
	EXPECT_NEAR(r->front().pt.x, 49, 1e-9);
}

TEST(RouteGraph, DistanceToTheRoads)
{
	const auto g = RouteGraph::FromGeoJSON(makeGraph(T_PTS, T_EDGES));
	EXPECT_NEAR(g.distanceTo(TPoint2D(20, -3)), 3, 1e-9);
	EXPECT_NEAR(g.distanceTo(TPoint2D(53, 30)), 3, 1e-9);
	EXPECT_NEAR(g.distanceTo(TPoint2D(-4, 3)), 5, 1e-9);
	EXPECT_TRUE(std::isinf(RouteGraph().distanceTo(TPoint2D(0, 0))));
}

TEST(RouteGraph, NearestRoad)
{
	const auto g = RouteGraph::FromGeoJSON(makeGraph(T_PTS, T_EDGES));
	// Near the junction, the road most aligned with the heading:
	const auto alongX = g.nearestRoad(TPoint2D(48, 2), 0.1);
	ASSERT_TRUE(alongX.has_value());
	EXPECT_NEAR(alongX->pt.x, 48, 1e-9);
	EXPECT_NEAR(alongX->pt.y, 0, 1e-9);
	EXPECT_NEAR(std::abs(alongX->dir.x), 1, 1e-9);
	const auto alongY = g.nearestRoad(TPoint2D(48, 2), M_PI / 2);
	ASSERT_TRUE(alongY.has_value());
	EXPECT_NEAR(alongY->pt.x, 50, 1e-9);
	EXPECT_NEAR(alongY->pt.y, 2, 1e-9);
	EXPECT_NEAR(std::abs(alongY->dir.y), 1, 1e-9);
	EXPECT_FALSE(RouteGraph().nearestRoad(TPoint2D(0, 0), 0).has_value());
}

TEST(RouteGraph, LargestConnectedPartOnly)
{
	// The T plus a separate road far away, 4 (500,0) - 5 (600,0):
	auto pts = T_PTS;
	pts.emplace_back(500, 0);
	pts.emplace_back(600, 0);
	auto edges = T_EDGES;
	edges.push_back({4, 5, true});
	const auto g = RouteGraph::FromGeoJSON(makeGraph(pts, edges));
	// Starting next to the separate road, the route starts on the main part:
	const auto r = g.route(TPose2D(550, 0, M_PI), TPoint2D(20, 0), 50.0);
	ASSERT_TRUE(r.has_value());
	EXPECT_NEAR(r->front().pt.x, 100, 1e-9);
	EXPECT_NEAR(r->back().pt.x, 20, 1e-9);
}

TEST(RouteGraph, LaneAlong)
{
	mrpt_route_planner::Route r = {{{0, 0}, 1.0}, {{10, 0}, 1.0}};
	const auto lane = mrpt_route_planner::laneAlong(r);
	ASSERT_EQ(lane.size(), 11u);
	for (std::size_t i = 0; i < lane.size(); i++)
	{
		// Right of the travel direction (+X) is -Y:
		EXPECT_NEAR(lane[i].y, -1.0, 1e-9);
	}
	EXPECT_NEAR(lane[5].x, 5.0, 1e-9);
	// Negative offsets go to the left:
	for (auto& p : r)
	{
		p.lane_offset = -2.0;
	}
	for (const auto& p : mrpt_route_planner::laneAlong(r))
	{
		EXPECT_NEAR(p.y, 2.0, 1e-9);
	}
	// Repeated points are skipped:
	r.insert(r.begin(), r.front());
	EXPECT_EQ(mrpt_route_planner::laneAlong(r).size(), 11u);
	// Without smoothing, the shifted points:
	EXPECT_EQ(mrpt_route_planner::laneAlong(r, 1.0, 0.0).size(), 11u);
}

TEST(RouteGraph, LaneEndsAreExact)
{
	// Turning left 3 m before the end, lane 1 m to the right:
	const mrpt_route_planner::Route r = {{{0, 0}, 1.0}, {{10, 0}, 1.0}, {{10, 3}, 1.0}};
	for (const double smoothing : {0.0, 7.0, 15.0})
	{
		const auto lane = mrpt_route_planner::laneAlong(r, 1.0, smoothing);
		ASSERT_GE(lane.size(), 2u);
		EXPECT_NEAR(lane.front().x, 0.0, 1e-9) << smoothing;
		EXPECT_NEAR(lane.front().y, -1.0, 1e-9) << smoothing;
		EXPECT_NEAR(lane.back().x, 11.0, 1e-9) << smoothing;
		EXPECT_NEAR(lane.back().y, 3.0, 1e-9) << smoothing;
	}
	// The corner is rounded, inside the corner of the lane (11, -1):
	const auto lane = mrpt_route_planner::laneAlong(r);
	EXPECT_GT(lane[10].y, -1.0 + 0.1);
	EXPECT_LT(lane[10].x, 11.0 - 0.1);
}

TEST(RouteGraph, GoalAtTheStart)
{
	// The goal projects onto the start: a single point, in the lane.
	const auto g = RouteGraph::FromGeoJSON(makeGraph(T_PTS, T_EDGES));
	const auto r = g.route(TPose2D(20, -1, 0), TPoint2D(20, 2), 50.0);
	ASSERT_TRUE(r.has_value());
	const auto lane = mrpt_route_planner::laneAlong(*r);
	ASSERT_EQ(lane.size(), 1u);
	EXPECT_NEAR(lane[0].x, 20, 1e-9);
	EXPECT_NEAR(lane[0].y, -1, 1e-9);
}

TEST(RouteGraph, GoalAtTheStartAlongTheHeading)
{
	// One-way road 1 -> 0 (toward -X), start and goal projecting onto the same
	// point: it is reached, in the lane of that edge (to the right of -X: +Y).
	const std::vector<TPoint2D> pts = {{0, 0}, {100, 0}};
	const auto g1 = RouteGraph::FromGeoJSON(makeGraph(pts, {{1, 0, false}}));
	const auto r1 = g1.route(TPose2D(20, 0.5, 0), TPoint2D(20, 3), 50.0);
	ASSERT_TRUE(r1.has_value());
	const auto lane1 = mrpt_route_planner::laneAlong(*r1);
	ASSERT_EQ(lane1.size(), 1u);
	EXPECT_NEAR(lane1[0].x, 20, 1e-9);
	EXPECT_NEAR(lane1[0].y, 1, 1e-9);
	// The same, heading -X, with the goal a fraction of a millimeter away:
	const auto r1b = g1.route(TPose2D(20, 0.5, M_PI), TPoint2D(20.0005, 0), 50.0);
	ASSERT_TRUE(r1b.has_value());
	const auto lane1b = mrpt_route_planner::laneAlong(*r1b);
	ASSERT_EQ(lane1b.size(), 1u);
	EXPECT_NEAR(lane1b[0].x, 20, 1e-9);
	EXPECT_NEAR(lane1b[0].y, 1, 1e-9);

	// On a two-way road, the lane of the heading (-X):
	const auto g2 = RouteGraph::FromGeoJSON(makeGraph(T_PTS, T_EDGES));
	const auto r2 = g2.route(TPose2D(20, 1, M_PI), TPoint2D(20, 2), 50.0);
	ASSERT_TRUE(r2.has_value());
	const auto lane2 = mrpt_route_planner::laneAlong(*r2);
	ASSERT_EQ(lane2.size(), 1u);
	EXPECT_NEAR(lane2[0].x, 20, 1e-9);
	EXPECT_NEAR(lane2[0].y, 1, 1e-9);
}

TEST(RouteGraph, GoalAtTheEndOfItsSegment)
{
	// A (0,0), B (10,0), C (0,10), with one-way edges B -> A and C -> A: the
	// goal projects onto A of both segments (B-A taken), reached along C -> A.
	const std::vector<TPoint2D> pts = {{0, 0}, {10, 0}, {0, 10}};
	const auto g = RouteGraph::FromGeoJSON(makeGraph(pts, {{1, 0, false}, {2, 0, false}}));
	const auto r = g.route(TPose2D(0, 8, -M_PI / 2), TPoint2D(-1, -1), 50.0);
	ASSERT_TRUE(r.has_value());
	EXPECT_NEAR(routeLength(*r), 8, 1e-9);
	EXPECT_NEAR(r->back().pt.x, 0, 1e-9);
	EXPECT_NEAR(r->back().pt.y, 0, 1e-9);
	// In the lane of C -> A (toward -Y, its right is -X):
	const auto lane = mrpt_route_planner::laneAlong(*r);
	EXPECT_NEAR(lane.back().x, -1, 1e-9);
	EXPECT_NEAR(lane.back().y, 0, 1e-9);
}

TEST(RouteGraph, WaypointsAlong)
{
	const std::vector<TPoint2D> line = {{0, 0}, {50, 0}, {100, 0}};
	const auto wps = mrpt_route_planner::waypointsAlong(line, 4.0, 8.0);
	// 4, 12, ..., 92, then the end:
	ASSERT_EQ(wps.size(), 13u);
	EXPECT_NEAR(wps.front().x, 4.0, 1e-9);
	EXPECT_NEAR(wps[11].x, 92.0, 1e-9);
	EXPECT_NEAR(wps.back().x, 100.0, 1e-9);
	// Starting beyond the end: only the end.
	const auto end = mrpt_route_planner::waypointsAlong(line, 200.0, 8.0);
	ASSERT_EQ(end.size(), 1u);
	EXPECT_NEAR(end.front().x, 100.0, 1e-9);
	const auto s = mrpt_route_planner::arcLengths(line);
	EXPECT_NEAR(s.back(), 100.0, 1e-9);
}

TEST(RouteGraph, GeodeticNodes)
{
	// A road 100 m long toward the East from the datum, in WGS84 [lon, lat]:
	const std::string text = R"({"type": "FeatureCollection", "features": [
{"type": "Feature", "properties": {"id": 0, "frame": "wgs84"}, "geometry": {"type": "Point", "coordinates": [-2.0, 37.6]}},
{"type": "Feature", "properties": {"id": 1, "frame": "wgs84"}, "geometry": {"type": "Point", "coordinates": [-1.9988677337, 37.5999999946, 800.0]}},
{"type": "Feature", "properties": {"id": 2, "startid": 0, "endid": 1}, "geometry": {"type": "LineString", "coordinates": [[-2.0, 37.6], [-1.9988677337, 37.5999999946]]}}
]})";
	EXPECT_EQ(RouteGraph::FrameOfGeoJSON(text), mrpt_route_planner::GEODETIC_FRAME);
	// (only nodes tell the frame)
	std::string edgeFirst = text;
	edgeFirst.insert(
		edgeFirst.find("{\"type\": \"Feature\""),
		R"({"type": "Feature", "properties": {"id": 3, "frame": "map", "startid": 1, "endid": 0}, "geometry": {"type": "LineString", "coordinates": []}},
)");
	EXPECT_EQ(RouteGraph::FrameOfGeoJSON(edgeFirst), mrpt_route_planner::GEODETIC_FRAME);
	EXPECT_ANY_THROW(RouteGraph::FromGeoJSON(text));  // no datum

	const auto g =
		RouteGraph::FromGeoJSON(text, 0.0, mrpt::topography::TGeodeticCoords(37.6, -2.0, 800.0));
	EXPECT_TRUE(g.geodetic());
	ASSERT_EQ(g.nodes().size(), 2u);
	EXPECT_NEAR(g.nodes()[0].x, 0.0, 1e-6);
	EXPECT_NEAR(g.nodes()[0].y, 0.0, 1e-6);
	EXPECT_NEAR(g.nodes()[1].x, 100.0, 1e-3);
	EXPECT_NEAR(g.nodes()[1].y, 0.0, 1e-3);
	ASSERT_EQ(g.edges().size(), 1u);
	EXPECT_NEAR(g.edges()[0].length, 100.0, 1e-3);
}
