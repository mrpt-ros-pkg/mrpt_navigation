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

double dot(const TPoint2D& a, const TPoint2D& b) { return a.x * b.x + a.y * b.y; }

double dist(const TPoint2D& a, const TPoint2D& b) { return (a - b).norm(); }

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
	const std::optional<mrpt::topography::TGeodeticCoords>& datum)
{
	const auto j = nlohmann::json::parse(text);
	if (!j.contains("features") || !j["features"].is_array())
	{
		throw std::runtime_error("Route graph: no 'features' array");
	}
	const auto& features = j["features"];

	RouteGraph g;
	std::map<int64_t, std::size_t> nodeIndex;
	std::set<int64_t> ids;
	const auto featureId = [&ids](const nlohmann::json& props)
	{
		const auto id = props.at("id").get<int64_t>();
		if (!ids.insert(id).second)
		{
			throw std::runtime_error("Route graph: duplicated id " + std::to_string(id));
		}
		return id;
	};

	// Nodes first, as edges refer to them:
	std::vector<std::optional<double>> heights;	 // for geodetic nodes
	for (const auto& f : features)
	{
		if (!f.contains("geometry") || f["geometry"].value("type", "") != "Point")
		{
			continue;
		}
		const auto& props = f.at("properties");
		const auto id = featureId(props);
		const auto& c = f["geometry"].at("coordinates");
		nodeIndex[id] = g.nodes_.size();
		g.nodes_.emplace_back(c.at(0).get<double>(), c.at(1).get<double>());
		heights.push_back(
			c.size() > 2 ? std::optional<double>(c.at(2).get<double>()) : std::nullopt);
		if (props.contains("frame"))
		{
			const auto frame = props["frame"].get<std::string>();
			if (!g.frame_.empty() && frame != g.frame_)
			{
				throw std::runtime_error(
					"Route graph: nodes in different frames ('" + g.frame_ + "', '" + frame + "')");
			}
			g.frame_ = frame;
		}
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

	// Edges (other features with the ids of their nodes):
	for (const auto& f : features)
	{
		const auto& props = f.value("properties", nlohmann::json::object());
		if (!props.contains("startid") || !props.contains("endid"))
		{
			continue;
		}
		const auto id = featureId(props);
		const auto nodeOf = [&](const char* key)
		{
			const auto nodeId = props[key].get<int64_t>();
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
	const TPoint2D& p, std::optional<double> heading) const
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
		// Among the segments a few meters away, the one most aligned with the heading:
		const double minD = *std::min_element(d.begin(), d.end());
		const TPoint2D h(std::cos(*heading), std::sin(*heading));
		for (std::size_t i = 0; i < d.size(); i++)
		{
			const auto& s = segments_[mainSegments_[i]];
			const auto ab = nodes_[s.b] - nodes_[s.a];
			const double cosAngle = std::abs(dot(ab, h)) / std::max(ab.norm(), 1e-9);
			score[i] = d[i] < minD + 3.0 ? d[i] + 5.0 * (1.0 - cosAngle)
										 : std::numeric_limits<double>::infinity();
		}
	}
	const auto best = static_cast<std::size_t>(
		std::distance(score.begin(), std::min_element(score.begin(), score.end())));
	return {mainSegments_[best], q[best]};
}

std::optional<RouteGraph::RoadPoint> RouteGraph::nearestRoad(
	const TPoint2D& p, double heading) const
{
	if (mainSegments_.empty())
	{
		return std::nullopt;
	}
	const auto [k, q] = nearestSegment(p, heading);
	const auto& s = segments_[k];
	const auto ab = nodes_[s.b] - nodes_[s.a];
	return RoadPoint{q, ab * (1.0 / std::max(ab.norm(), 1e-9))};
}

std::optional<Route> RouteGraph::route(
	const mrpt::math::TPose2D& start, const TPoint2D& goal, double uturnPenalty) const
{
	if (mainSegments_.empty())
	{
		return std::nullopt;
	}
	// (not structured bindings: lambdas below capture them)
	const auto startSnap = nearestSegment(TPoint2D(start.x, start.y), start.phi);
	const auto goalSnap = nearestSegment(goal, std::nullopt);
	const std::size_t ks = startSnap.first;
	const TPoint2D ps = startSnap.second;
	const std::size_t kg = goalSnap.first;
	const TPoint2D pg = goalSnap.second;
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
		double laneOffset;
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
				moves.push_back(
					{m, other, dist(ps, nodes_[m]) + (back ? uturnPenalty : 0.0),
					 edges_[*e].lane_offset});
			}
			if (ks == kg)
			{
				// Straight to the goal, on the same segment:
				const bool forward = dot(pg - ps, nodes_[s0.b] - nodes_[s0.a]) >= 0;
				const auto e = forward ? s0.edge_ab : s0.edge_ba;
				if (e)
				{
					const bool back = dot(pg - ps, heading) < 0;
					moves.push_back(
						{G, S, dist(ps, pg) + (back ? uturnPenalty : 0.0), edges_[*e].lane_offset});
				}
			}
			return;
		}
		for (const auto ei : outEdges_[n])
		{
			const auto& e = edges_[ei];
			moves.push_back(
				{e.to, n, e.length + (e.to == prev ? uturnPenalty : 0.0), e.lane_offset});
		}
		// Onto the goal segment, from either end:
		const std::tuple<std::size_t, std::size_t, std::optional<std::size_t>> ends[2] = {
			{sg.a, sg.b, sg.edge_ab}, {sg.b, sg.a, sg.edge_ba}};
		for (const auto& [end, other, e] : ends)
		{
			if (n == end && e)
			{
				moves.push_back(
					{G, n, dist(nodes_[n], pg) + (prev == other ? uturnPenalty : 0.0),
					 edges_[*e].lane_offset});
			}
		}
	};

	struct Parent
	{
		State state;
		double laneOffset;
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
				parent[next] = {state, m.laneOffset};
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
			out.push_back({point(state.first), out.empty() ? 0.0 : out.back().lane_offset});
			break;
		}
		out.push_back({point(state.first), it->second.laneOffset});
		state = it->second.state;
	}
	std::reverse(out.begin(), out.end());
	return out;
}

std::vector<TPoint2D> laneAlong(const Route& route, double spacing, int smoothWindow)
{
	std::vector<TPoint2D> pts;
	std::vector<double> offs;
	for (std::size_t i = 1; i < route.size(); i++)
	{
		const auto& a = route[i - 1].pt;
		const auto& b = route[i].pt;
		const double len = dist(a, b);
		if (len < 1e-6)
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
		return pts;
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

	// Moving average, repeating the end points beyond the ends:
	const int w = std::min<int>(smoothWindow, static_cast<int>(n));
	if (w <= 1)
	{
		return shifted;
	}
	std::vector<TPoint2D> out(n);
	for (int i = 0; i < static_cast<int>(n); i++)
	{
		TPoint2D sum(0, 0);
		for (int k = i - w / 2; k < i - w / 2 + w; k++)
		{
			sum += shifted[std::clamp(k, 0, static_cast<int>(n) - 1)];
		}
		out[i] = sum * (1.0 / w);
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
