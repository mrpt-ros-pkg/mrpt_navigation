/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#include <mrpt_route_planner/RoadAlignment.h>

#include <algorithm>
#include <cmath>

using mrpt::math::TPoint2D;

namespace mrpt_route_planner
{
RoadAlignment::RoadAlignment(const Parameters& params)
	: params_(params), pxx_(params.sigma * params.sigma), pyy_(params.sigma * params.sigma)
{
}

double RoadAlignment::sigma(const TPoint2D& dir) const
{
	return std::sqrt(dir.x * dir.x * pxx_ + 2 * dir.x * dir.y * pxy_ + dir.y * dir.y * pyy_);
}

TPoint2D RoadAlignment::offsetAt(double time) const
{
	if (!lastTime_)
	{
		return t_;
	}
	return t_ * std::exp(-std::max(time - *lastTime_, 0.0) / params_.timeConstant);
}

bool RoadAlignment::update(double time, const TPoint2D& c, const TPoint2D& q, const TPoint2D& dir)
{
	// Prediction: first order Gauss-Markov process
	if (lastTime_)
	{
		const double f = std::exp(-std::max(time - *lastTime_, 0.0) / params_.timeConstant);
		const double noise = params_.sigma * params_.sigma * (1 - f * f);
		t_ = t_ * f;
		pxx_ = f * f * pxx_ + noise;
		pxy_ = f * f * pxy_;
		pyy_ = f * f * pyy_ + noise;
	}
	lastTime_ = lastTime_ ? std::max(*lastTime_, time) : time;

	// Observation: the distance of the corrected point to the road line is zero.
	const TPoint2D n(-dir.y, dir.x);
	const double h = n.x * (c.x - t_.x - q.x) + n.y * (c.y - t_.y - q.y);
	const double pnn = n.x * n.x * pxx_ + 2 * n.x * n.y * pxy_ + n.y * n.y * pyy_;
	const double r = params_.observationSigma * params_.observationSigma;
	if (h * h > params_.gate * params_.gate * (pnn + r))
	{
		return false;
	}

	// Correction across the road only (gain k along n), and the covariance for
	// that gain: P = A P A^T + k^2 r n n^T, with A = I - k n n^T.
	const double k = pnn / (pnn + r);
	t_.x += k * h * n.x;
	t_.y += k * h * n.y;
	const double a00 = 1 - k * n.x * n.x;
	const double a01 = -k * n.x * n.y;
	const double a11 = 1 - k * n.y * n.y;
	const double b00 = a00 * pxx_ + a01 * pxy_;
	const double b01 = a00 * pxy_ + a01 * pyy_;
	const double b10 = a01 * pxx_ + a11 * pxy_;
	const double b11 = a01 * pxy_ + a11 * pyy_;
	pxx_ = b00 * a00 + b01 * a01 + k * k * r * n.x * n.x;
	pxy_ = b00 * a01 + b01 * a11 + k * k * r * n.x * n.y;
	pyy_ = b10 * a01 + b11 * a11 + k * k * r * n.y * n.y;
	return true;
}

}  // namespace mrpt_route_planner
