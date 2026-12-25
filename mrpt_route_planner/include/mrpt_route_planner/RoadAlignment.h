/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/math/TPoint2D.h>

#include <optional>

namespace mrpt_route_planner
{
struct RoadAlignmentParameters
{
	double sigma = 3.0;	 //!< Of each offset component, without observations [m]
	double timeConstant = 60.0;	 //!< Correlation time of the offset [s]
	double observationSigma = 0.5;	//!< Of the road center points, across the road [m]
	double gate = 3.0;	//!< Rejects observations further than this many sigmas
};

/** Planar offset `t` of a robot localization relative to the roads of a route
 *  graph (e.g. the error of a low-cost GNSS): a point localized at `p` is at
 *  `p - t` in the graph coordinates. A Kalman filter on a bounded,
 *  time-correlated offset (first order Gauss-Markov: zero mean, `sigma`,
 *  `timeConstant`), from points of the road center line seen by a sensor, e.g.
 *  a camera road detector. Each one only tells, and only corrects, the offset
 *  across its road: on a curve, small errors across the road would otherwise
 *  become large changes along it, which is less known. */
class RoadAlignment
{
   public:
	using Parameters = RoadAlignmentParameters;

	explicit RoadAlignment(const Parameters& params = Parameters());

	/** Fuses a road center point `c` seen at `time` [s], in the localization
	 *  frame, on the road line through `q` with unit direction `dir` (graph
	 *  coordinates). Returns false if it is rejected (too far). Points older
	 *  than the newest one fused are taken as seen at its time. */
	bool update(
		double time, const mrpt::math::TPoint2D& c, const mrpt::math::TPoint2D& q,
		const mrpt::math::TPoint2D& dir);

	/** The offset at the last update. */
	const mrpt::math::TPoint2D& offset() const { return t_; }

	/** The offset predicted at `time` [s] (the last one, if not newer). */
	mrpt::math::TPoint2D offsetAt(double time) const;

	/** Standard deviation of the offset along a unit direction [m]. */
	double sigma(const mrpt::math::TPoint2D& dir) const;

   private:
	Parameters params_;
	mrpt::math::TPoint2D t_{0, 0};
	double pxx_;
	double pxy_ = 0;
	double pyy_;
	std::optional<double> lastTime_;
};

}  // namespace mrpt_route_planner
