/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#include <mrpt/topography/conversions.h>
#include <mrpt_route_planner/RouteGraph.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>

using mrpt::math::TPoint2D;

namespace mrpt_route_planner
{
namespace
{
constexpr std::size_t NONE = std::numeric_limits<std::size_t>::max();

// Points closer than this are the same one [m]:
constexpr double SAME_POINT = 1e-3;

double dot(const TPoint2D& a, const TPoint2D& b) { return a.x * b.x + a.y * b.y; }

double dist(const TPoint2D& a, const TPoint2D& b) { return (a - b).norm(); }

/** An integer property (e.g. an id), throwing if it is missing or not an integer. */
int64_t integerProperty(const nlohmann::json& props, const char* key)
{
	const auto& v = props.at(key);
	if (!v.is_number_integer())
	{
		throw std::runtime_error(
			std::string("Route graph: '") + key + "' must be an integer, not " + v.dump());
	}
	return v.get<int64_t>();
}

/** Union-find root, with path halving. */
std::size_t findRoot(std::vector<std::size_t>& parent, std::size_t i)
{
	while (parent[i] != i)
	{
		parent[i] = parent[parent[i]];
		i = parent[i];
	}
	return i;
}

}  // namespace

std::string RouteGraph::ReadFile(const std::string& fileName)
{
	std::ifstream f(fileName);
	if (!f.is_open())
	{
		throw std::runtime_error("Cannot open route graph file: '" + fileName + "'");
	}
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}

std::string RouteGraph::FrameOfGeoJSON(const std::string& text)
{
	const auto j = nlohmann::json::parse(text);
	for (const auto& f : j.value("features", nlohmann::json::array()))
	{
		// (nodes only: as in FromGeoJSON(), the frame of other features is not used)
		if (!f.contains("geometry") || f["geometry"].value("type", "") != "Point")
		{
			continue;
		}
		const auto props = f.value("properties", nlohmann::json::object());
		if (props.contains("frame"))
		{
			return props["frame"].get<std::string>();
		}
	}
	return {};
}

RouteGraph RouteGraph::FromGeoJSON(
	const std::string& text, double defaultLaneOffset,
	const std::optional<mrpt::topography::TGeodeticCoords>& datum, const std::string& defaultFrame)
{
	const auto j = nlohmann::json::parse(text);
	if (!j.contains("features") || !j["features"].is_array())
	{
		throw std::runtime_error("Route graph: no 'features' array");
	}
	const auto& features = j["features"];

	RouteGraph g;
	std::map<int64_t, std::size_t> nodeIndex;

	// Nodes first, as edges refer to them:
	std::vector<std::optional<double>> heights;	 // for geodetic nodes
	for (const auto& f : features)
	{
		if (!f.contains("geometry") || f["geometry"].value("type", "") != "Point")
		{
			continue;
		}
		const auto& props = f.at("properties");
		const auto id = integerProperty(props, "id");
		if (!nodeIndex.emplace(id, g.nodes_.size()).second)
		{
			throw std::runtime_error("Route graph: repeated node id " + std::to_string(id));
		}
		const auto frame =
			props.contains("frame") ? props["frame"].get<std::string>() : defaultFrame;
		if (!g.nodes_.empty() && frame != g.frame_)
		{
			throw std::runtime_error(
				"Route graph: nodes in different frames ('" + g.frame_ + "', '" + frame + "')");
		}
		g.frame_ = frame;
		const auto& c = f["geometry"].at("coordinates");
		g.nodes_.emplace_back(c.at(0).get<double>(), c.at(1).get<double>());
		heights.push_back(
			c.size() > 2 ? std::optional<double>(c.at(2).get<double>()) : std::nullopt);
	}

	if (g.geodetic())
	{
		if (!datum)
		{
			throw std::runtime_error("Route graph: geodetic nodes need a datum");
		}
		for (std::size_t i = 0; i < g.nodes_.size(); i++)
		{
			// (x, y) = (longitude, latitude):
			const mrpt::topography::TGeodeticCoords geo(
				g.nodes_[i].y, g.nodes_[i].x, heights[i].value_or(datum->height));
			mrpt::math::TPoint3D enu;
			mrpt::topography::geodeticToENU_WGS84(geo, enu, *datum);
			g.nodes_[i] = TPoint2D(enu.x, enu.y);
		}
	}

	// Edges (other features with the ids of their nodes). Their own ids are not
	// used, and some graphs repeat them:
	std::set<int64_t> edgeIds;
	std::set<int64_t> repeatedEdgeIds;
	for (const auto& f : features)
	{
		const auto& props = f.value("properties", nlohmann::json::object());
		if (!props.contains("startid") || !props.contains("endid"))
		{
			continue;
		}
		const auto id = integerProperty(props, "id");
		if (!edgeIds.insert(id).second)
		{
			repeatedEdgeIds.insert(id);
		}
		const auto nodeOf = [&](const char* key)
		{
			const auto nodeId = integerProperty(props, key);
			const auto it = nodeIndex.find(nodeId);
			if (it == nodeIndex.end())
			{
				throw std::runtime_error(
					"Route graph: edge " + std::to_string(id) + " refers to unknown node " +
					std::to_string(nodeId));
			}
			return it->second;
		};
		RouteEdge e;
		e.from = nodeOf("startid");
		e.to = nodeOf("endid");
		if (e.from == e.to)
		{
			continue;
		}
		e.length = dist(g.nodes_[e.from], g.nodes_[e.to]);
		e.lane_offset = defaultLaneOffset;
		if (props.contains("metadata") && props["metadata"].contains("lane_offset"))
		{
			e.lane_offset = props["metadata"]["lane_offset"].get<double>();
		}
		g.edges_.push_back(e);
	}
	if (!repeatedEdgeIds.empty())
	{
		std::string ids;
		for (const auto id : repeatedEdgeIds)
		{
			ids += (ids.empty() ? "" : ", ") + std::to_string(id);
		}
		g.warnings_.push_back("Route graph: repeated edge ids (not used): " + ids);
	}

	if (g.edges_.empty())
	{
		throw std::runtime_error("Route graph: no edges");
	}
	g.build();
	return g;
}

void RouteGraph::build()
{
	outEdges_.assign(nodes_.size(), {});
	segments_.clear();
	std::map<std::pair<std::size_t, std::size_t>, std::size_t> segmentIndex;
	for (std::size_t i = 0; i < edges_.size(); i++)
	{
		const auto& e = edges_[i];
		outEdges_[e.from].push_back(i);
		const auto key = std::make_pair(std::min(e.from, e.to), std::max(e.from, e.to));
		auto it = segmentIndex.find(key);
		if (it == segmentIndex.end())
		{
			it = segmentIndex.emplace(key, segments_.size()).first;
			auto& s = segments_.emplace_back();
			s.a = key.first;
			s.b = key.second;
		}
		auto& s = segments_[it->second];
		auto& slot = (e.from == s.a) ? s.edge_ab : s.edge_ba;
		if (!slot)
		{
			slot = i;
		}
	}

	// Largest connected part (by number of nodes), whatever the edge directions:
	std::vector<std::size_t> parent(nodes_.size());
	std::iota(parent.begin(), parent.end(), 0);
	for (const auto& s : segments_)
	{
		parent[findRoot(parent, s.a)] = findRoot(parent, s.b);
	}
	std::map<std::size_t, std::size_t> count;
	for (std::size_t i = 0; i < nodes_.size(); i++)
	{
		count[findRoot(parent, i)]++;
	}
	const auto mainRoot = std::max_element(
							  count.begin(), count.end(),
							  [](const auto& x, const auto& y) { return x.second < y.second; })
							  ->first;
	mainSegments_.clear();
	for (std::size_t k = 0; k < segments_.size(); k++)
	{
		if (findRoot(parent, segments_[k].a) == mainRoot)
		{
			mainSegments_.push_back(k);
		}
	}
}

std::vector<std::pair<std::size_t, std::size_t>> RouteGraph::segments() const
{
	std::vector<std::pair<std::size_t, std::size_t>> out;
	out.reserve(segments_.size());
	for (const auto& s : segments_)
	{
		out.emplace_back(s.a, s.b);
	}
	return out;
}

std::pair<std::size_t, TPoint2D> RouteGraph::nearestSegment(
	const TPoint2D& p, std::optional<double> heading, double window) const
{
	std::vector<double> d(mainSegments_.size());
	std::vector<TPoint2D> q(mainSegments_.size());
	for (std::size_t i = 0; i < mainSegments_.size(); i++)
	{
		const auto& s = segments_[mainSegments_[i]];
		const auto& a = nodes_[s.a];
		const auto ab = nodes_[s.b] - a;
		const double t = std::clamp(dot(p - a, ab) / std::max(dot(ab, ab), 1e-12), 0.0, 1.0);
		q[i] = a + ab * t;
		d[i] = dist(p, q[i]);
	}
	std::vector<double> score = d;
	if (heading)
	{
		// Among the segments up to `window` farther than the closest one, the one
		// most aligned with the heading (two-way roads in either direction,
		// one-way ones in theirs):
		const double minD = *std::min_element(d.begin(), d.end());
		const TPoint2D h(std::cos(*heading), std::sin(*heading));
		for (std::size_t i = 0; i < d.size(); i++)
		{
			const auto& s = segments_[mainSegments_[i]];
			const auto ab = nodes_[s.b] - nodes_[s.a];
			const double c = dot(ab, h) / std::max(ab.norm(), 1e-9);
			double cosAngle = std::abs(c);
			if (!s.edge_ba)
			{
				cosAngle = c;
			}
			else if (!s.edge_ab)
			{
				cosAngle = -c;
			}
			score[i] = d[i] <= minD + window ? d[i] + 5.0 * (1.0 - cosAngle)
											 : std::numeric_limits<double>::infinity();
		}
	}
	const auto best = static_cast<std::size_t>(
		std::distance(score.begin(), std::min_element(score.begin(), score.end())));
	return {mainSegments_[best], q[best]};
}

std::optional<RouteGraph::RoadPoint> RouteGraph::nearestRoad(
	const TPoint2D& p, double heading, double window) const
{
	if (mainSegments_.empty())
	{
		return std::nullopt;
	}
	const auto [k, q] = nearestSegment(p, heading, window);
	const auto& edge =
		edges_[edgeAlong(segments_[k], TPoint2D(std::cos(heading), std::sin(heading)))];
	const auto dir = nodes_[edge.to] - nodes_[edge.from];
	return RoadPoint{q, dir * (1.0 / std::max(dir.norm(), 1e-9)), edge.lane_offset};
}

std::size_t RouteGraph::edgeAlong(const Segment& s, const TPoint2D& dir) const
{
	const bool alongAB = dot(nodes_[s.b] - nodes_[s.a], dir) >= 0;
	return *(alongAB ? (s.edge_ab ? s.edge_ab : s.edge_ba) : (s.edge_ba ? s.edge_ba : s.edge_ab));
}

std::optional<std::size_t> RouteGraph::edgeBetween(std::size_t from, std::size_t to) const
{
	for (const auto ei : outEdges_[from])
	{
		if (edges_[ei].to == to)
		{
			return ei;
		}
	}
	return std::nullopt;
}

double RouteGraph::distanceTo(const TPoint2D& p) const
{
	if (mainSegments_.empty())
	{
		return std::numeric_limits<double>::infinity();
	}
	return dist(p, nearestSegment(p, std::nullopt, 0.0).second);
}

std::optional<Route> RouteGraph::route(
	const mrpt::math::TPose2D& start, const TPoint2D& goal, double uturnPenalty,
	double startSnapWindow) const
{
	if (mainSegments_.empty())
	{
		return std::nullopt;
	}
	// (not structured bindings: lambdas below capture them)
	const auto startSnap = nearestSegment(TPoint2D(start.x, start.y), start.phi, startSnapWindow);
	const auto goalSnap = nearestSegment(goal, std::nullopt, 0.0);
	const std::size_t ks = startSnap.first;
	const TPoint2D ps = startSnap.second;
	const std::size_t kg = goalSnap.first;
	// (a goal at the start is that same point)
	const TPoint2D pg = dist(ps, goalSnap.second) < SAME_POINT ? ps : goalSnap.second;
	const Segment& s0 = segments_[ks];
	const Segment& sg = segments_[kg];
	const TPoint2D heading(std::cos(start.phi), std::sin(start.phi));

	// Search states: (node, previous node), with two extra nodes for the start
	// and goal points, so turning back can be detected and penalized.
	const std::size_t S = nodes_.size();
	const std::size_t G = nodes_.size() + 1;
	using State = std::pair<std::size_t, std::size_t>;
	const auto point = [&](std::size_t n) { return n == S ? ps : (n == G ? pg : nodes_[n]); };

	struct Move
	{
		std::size_t to;
		std::size_t prev;
		double cost;
		std::size_t edge;  //!< along which it moves
	};
	std::vector<Move> moves;
	const auto findMoves = [&](std::size_t n, std::size_t prev)
	{
		moves.clear();
		if (n == S)
		{
			// Along the start segment, toward either end, as if coming from the other:
			const std::tuple<std::size_t, std::size_t, std::optional<std::size_t>> ends[2] = {
				{s0.b, s0.a, s0.edge_ab}, {s0.a, s0.b, s0.edge_ba}};
			for (const auto& [m, other, e] : ends)
			{
				if (!e)
				{
					continue;
				}
				const bool back = dot(nodes_[m] - ps, heading) < 0;
				moves.push_back({m, other, dist(ps, nodes_[m]) + (back ? uturnPenalty : 0.0), *e});
			}
			if (dist(ps, pg) < SAME_POINT)
			{
				// Already at the goal: in the lane along the heading (or the only one)
				moves.push_back({G, S, 0.0, edgeAlong(s0, heading)});
			}
			else if (ks == kg)
			{
				// Straight to the goal, on the same segment:
				const bool forward = dot(pg - ps, nodes_[s0.b] - nodes_[s0.a]) >= 0;
				const auto e = forward ? s0.edge_ab : s0.edge_ba;
				if (e)
				{
					const bool back = dot(pg - ps, heading) < 0;
					moves.push_back({G, S, dist(ps, pg) + (back ? uturnPenalty : 0.0), *e});
				}
			}
			return;
		}
		for (const auto ei : outEdges_[n])
		{
			const auto& e = edges_[ei];
			moves.push_back({e.to, n, e.length + (e.to == prev ? uturnPenalty : 0.0), ei});
		}
		// At the goal (an end of its segment), whatever the directions of that
		// segment: in the lane of the edge driven to it.
		if (dist(nodes_[n], pg) < SAME_POINT)
		{
			const auto e = edgeBetween(prev, n);
			if (e)
			{
				moves.push_back({G, n, 0.0, *e});
			}
		}
		// Onto the goal segment, from either end:
		const std::tuple<std::size_t, std::size_t, std::optional<std::size_t>> ends[2] = {
			{sg.a, sg.b, sg.edge_ab}, {sg.b, sg.a, sg.edge_ba}};
		for (const auto& [end, other, e] : ends)
		{
			if (n == end && e)
			{
				moves.push_back(
					{G, n, dist(nodes_[n], pg) + (prev == other ? uturnPenalty : 0.0), *e});
			}
		}
	};

	struct Parent
	{
		State state;
		std::size_t edge;
	};
	std::map<State, double> best;
	std::map<State, Parent> parent;
	std::set<State> closed;
	using Entry = std::tuple<double, std::size_t, State>;  // f, tie breaker, state
	std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
	std::size_t tie = 0;

	const State startState{S, NONE};
	best[startState] = 0;
	open.emplace(dist(ps, pg), tie, startState);
	std::optional<State> found;
	while (!open.empty())
	{
		const State state = std::get<2>(open.top());
		open.pop();
		if (state.first == G)
		{
			found = state;
			break;
		}
		if (!closed.insert(state).second)
		{
			continue;
		}
		findMoves(state.first, state.second);
		const double g0 = best[state];
		for (const auto& m : moves)
		{
			const State next{m.to, m.prev};
			const double g = g0 + m.cost;
			const auto it = best.find(next);
			if (it == best.end() || g < it->second)
			{
				best[next] = g;
				parent[next] = {state, m.edge};
				open.emplace(g + dist(point(m.to), pg), ++tie, next);
			}
		}
	}
	if (!found)
	{
		return std::nullopt;
	}

	Route out;
	for (auto state = *found;;)
	{
		const auto it = parent.find(state);
		if (it == parent.end())
		{
			// The start point takes the lane of the first edge:
			RoutePoint p = out.back();
			p.pt = point(state.first);
			out.push_back(p);
			break;
		}
		const auto& e = edges_[it->second.edge];
		const auto dir = nodes_[e.to] - nodes_[e.from];
		out.push_back(
			{point(state.first), e.lane_offset, dir * (1.0 / std::max(dir.norm(), 1e-9))});
		state = it->second.state;
	}
	std::reverse(out.begin(), out.end());
	return out;
}

std::vector<TPoint2D> laneAlong(const Route& route, double spacing, double smoothingLength)
{
	std::vector<TPoint2D> pts;
	std::vector<double> offs;
	for (std::size_t i = 1; i < route.size(); i++)
	{
		const auto& a = route[i - 1].pt;
		const auto& b = route[i].pt;
		const double len = dist(a, b);
		if (len < SAME_POINT)
		{
			continue;
		}
		const int n = std::max(1, static_cast<int>(std::ceil(len / spacing)));
		for (int k = 0; k < n; k++)
		{
			pts.push_back(a + (b - a) * (static_cast<double>(k) / n));
			offs.push_back(route[i].lane_offset);
		}
	}
	if (route.empty())
	{
		return pts;
	}
	pts.push_back(route.back().pt);
	offs.push_back(offs.empty() ? route.back().lane_offset : offs.back());
	const std::size_t n = pts.size();
	if (n < 2)
	{
		// A single point (e.g. a goal at the start): in the lane of its edge.
		const auto& d = route.back().dir;
		return {pts[0] + TPoint2D(d.y, -d.x) * offs[0]};
	}

	// Shift each point along the normal to the right of the local direction:
	std::vector<TPoint2D> shifted(n);
	for (std::size_t i = 0; i < n; i++)
	{
		const std::size_t i0 = (i == 0) ? 0 : i - 1;
		const std::size_t i1 = (i + 1 == n) ? n - 1 : i + 1;
		auto t = pts[i1] - pts[i0];
		t *= 1.0 / std::max(t.norm(), 1e-9);
		shifted[i] = pts[i] + TPoint2D(t.y, -t.x) * offs[i];
	}

	// Moving average, on a symmetric window that shrinks toward the ends (so
	// they are not pulled inward):
	const int maxHalf = static_cast<int>(0.5 * smoothingLength / spacing);
	if (maxHalf < 1)
	{
		return shifted;
	}
	const int last = static_cast<int>(n) - 1;
	std::vector<TPoint2D> out(n);
	for (int i = 0; i <= last; i++)
	{
		const int half = std::min({maxHalf, i, last - i});
		TPoint2D sum(0, 0);
		for (int k = i - half; k <= i + half; k++)
		{
			sum += shifted[k];
		}
		out[i] = sum * (1.0 / (2 * half + 1));
	}
	return out;
}

std::vector<double> arcLengths(const std::vector<TPoint2D>& polyline)
{
	std::vector<double> s(polyline.size(), 0.0);
	for (std::size_t i = 1; i < polyline.size(); i++)
	{
		s[i] = s[i - 1] + dist(polyline[i - 1], polyline[i]);
	}
	return s;
}

std::vector<TPoint2D> waypointsAlong(
	const std::vector<TPoint2D>& polyline, double s0, double spacing)
{
	if (polyline.size() < 2)
	{
		return polyline;
	}
	const auto s = arcLengths(polyline);
	const double total = s.back();
	std::vector<double> marks;
	for (int i = 0;; i++)
	{
		const double x = s0 + i * spacing;
		if (x >= total - 0.5 * spacing)
		{
			break;
		}
		marks.push_back(x);
	}
	marks.push_back(total);

	std::vector<TPoint2D> out;
	out.reserve(marks.size());
	for (const double x : marks)
	{
		const auto it = std::upper_bound(s.begin(), s.end(), x);
		const auto i = std::clamp<std::size_t>(
			static_cast<std::size_t>(std::distance(s.begin(), it)), 1, s.size() - 1);
		const double ds = s[i] - s[i - 1];
		const double t = ds > 0 ? std::clamp((x - s[i - 1]) / ds, 0.0, 1.0) : 1.0;
		out.push_back(polyline[i - 1] + (polyline[i] - polyline[i - 1]) * t);
	}
	return out;
}

}  // namespace mrpt_route_planner
