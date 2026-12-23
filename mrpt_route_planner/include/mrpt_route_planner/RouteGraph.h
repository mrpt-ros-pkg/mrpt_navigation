/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/math/TPoint2D.h>
#include <mrpt/math/TPose2D.h>
#include <mrpt/topography/data_types.h>

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace mrpt_route_planner
{
/** The `frame` of route graph nodes given as geodetic (WGS84) coordinates:
 *  `[longitude, latitude]` or `[longitude, latitude, height]` in degrees and
 *  meters, in the order of GeoJSON (RFC 7946). */
inline constexpr const char* GEODETIC_FRAME = "wgs84";

/** A directed edge of a route graph. */
struct RouteEdge
{
	std::size_t from = 0;  //!< Index of the start node
	std::size_t to = 0;	 //!< Index of the end node
	double length = 0;	//!< [m]
	/** Center of the lane to drive along this edge, to the right of the travel
	 *  direction [m] (0: on the edge line; negative: to its left). */
	double lane_offset = 0;
};

/** A point of a route, with the lane offset of the edge that reaches it. */
struct RoutePoint
{
	mrpt::math::TPoint2D pt;
	double lane_offset = 0;
};

using Route = std::vector<RoutePoint>;

/** A directed graph of roads (or any network of lanes), loaded from a route
 *  graph file, where routes are searched with A*.
 *
 *  File format: GeoJSON, as in nav2_route. Nodes are `Point` features with an
 *  `id` (and optionally a `frame`), edges are the other features, with an `id`
 *  and the `startid` and `endid` of their nodes. A two-way road has an edge in
 *  each direction. Edge `metadata` may have `lane_offset` [m] (see RouteEdge).
 *  Edge costs are their lengths. Nodes in GEODETIC_FRAME are converted to ENU
 *  coordinates relative to a given datum when loading.
 *
 *  Routes start at the closest point to the robot on the largest connected
 *  part of the network (preferring the road it is aligned with), and end at the
 *  closest point to the goal there. Turning back (at the start, along the way,
 *  or after passing the goal) costs a penalty, so routes go ahead when the cost
 *  of turning is not worth it.
 */
class RouteGraph
{
   public:
	RouteGraph() = default;

	/** Parses a GeoJSON route graph. Edges without a `lane_offset` take
	 *  `defaultLaneOffset`. Geodetic nodes (GEODETIC_FRAME) need `datum`: they
	 *  become ENU coordinates relative to it. Throws std::exception on errors. */
	static RouteGraph FromGeoJSON(
		const std::string& text, double defaultLaneOffset = 0.0,
		const std::optional<mrpt::topography::TGeodeticCoords>& datum = std::nullopt);

	/** Reads a whole file (e.g. a route graph), throwing if it cannot be opened. */
	static std::string ReadFile(const std::string& fileName);

	/** The `frame` of the nodes of a GeoJSON route graph (empty if not given). */
	static std::string FrameOfGeoJSON(const std::string& text);

	const std::vector<mrpt::math::TPoint2D>& nodes() const { return nodes_; }
	const std::vector<RouteEdge>& edges() const { return edges_; }

	/** The `frame` of the nodes in the file (empty if not given). */
	const std::string& frame() const { return frame_; }

	/** True if the nodes were geodetic (now ENU coordinates relative to a datum). */
	bool geodetic() const { return frame_ == GEODETIC_FRAME; }

	/** Pairs of connected node indices (one per road segment, whatever its
	 *  directions), e.g. to display the network. */
	std::vector<std::pair<std::size_t, std::size_t>> segments() const;

	/** Shortest route from `start` (position and heading) to `goal` along the
	 *  edges, where each turn back costs `uturnPenalty` [m]. The route starts and
	 *  ends at the closest points to them on the network. Empty if the goal
	 *  cannot be reached (e.g. one-way edges). */
	std::optional<Route> route(
		const mrpt::math::TPose2D& start, const mrpt::math::TPoint2D& goal,
		double uturnPenalty) const;

	/** A point of the network and the unit direction of its segment. */
	struct RoadPoint
	{
		mrpt::math::TPoint2D pt;
		mrpt::math::TPoint2D dir;
	};

	/** The closest point to `p` on the network (its largest connected part), on
	 *  the segment most aligned with `heading` among those a few meters away.
	 *  Empty if there are no segments. */
	std::optional<RoadPoint> nearestRoad(const mrpt::math::TPoint2D& p, double heading) const;

   private:
	/** A segment between two nodes, with its edge in each direction (if any). */
	struct Segment
	{
		std::size_t a = 0;
		std::size_t b = 0;
		std::optional<std::size_t> edge_ab;
		std::optional<std::size_t> edge_ba;
	};

	/** Builds the adjacency lists and the segments of the largest connected part. */
	void build();

	/** Index in segments_ of the segment closest to `p` (with a heading, the one
	 *  most aligned with it among those a few meters away), and the closest point. */
	std::pair<std::size_t, mrpt::math::TPoint2D> nearestSegment(
		const mrpt::math::TPoint2D& p, std::optional<double> heading) const;

	std::vector<mrpt::math::TPoint2D> nodes_;
	std::vector<RouteEdge> edges_;
	std::vector<std::vector<std::size_t>> outEdges_;  //!< per node
	std::vector<Segment> segments_;	 //!< all of them
	std::vector<std::size_t> mainSegments_;	 //!< those in the largest connected part
	std::string frame_;
};

/** The lane along a route: the route resampled every `spacing` meters, shifted
 *  by the lane offsets, and smoothed with a moving average of `smoothWindow`
 *  points (it rounds the corners). */
std::vector<mrpt::math::TPoint2D> laneAlong(
	const Route& route, double spacing = 1.0, int smoothWindow = 7);

/** Cumulative length of a polyline at each of its points [m]. */
std::vector<double> arcLengths(const std::vector<mrpt::math::TPoint2D>& polyline);

/** Points along a polyline every `spacing` meters, from `s0` meters, none
 *  closer than half `spacing` to its end, plus its end point. */
std::vector<mrpt::math::TPoint2D> waypointsAlong(
	const std::vector<mrpt::math::TPoint2D>& polyline, double s0, double spacing);

}  // namespace mrpt_route_planner
