/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#include <gtest/gtest.h>
#include <mrpt_route_planner/RoadAlignment.h>

#include <algorithm>
#include <cmath>
#include <random>

using mrpt::math::TPoint2D;
using mrpt_route_planner::RoadAlignment;

namespace
{
// Localization offset to estimate [m]:
const TPoint2D TRUE_OFFSET(2.0, -1.0);

/** Drives `n` meters along a road through `q` with direction `dir`, one road
 *  center point per meter (1 s apart, with noise), from `time`. */
void drive(
	RoadAlignment& a, double& time, const TPoint2D& q, const TPoint2D& dir, int n,
	std::mt19937& rng)
{
	std::normal_distribution<double> noise(0.0, 0.3);
	const TPoint2D normal(-dir.y, dir.x);
	for (int i = 0; i < n; i++)
	{
		const TPoint2D center = q + dir * static_cast<double>(i) + normal * noise(rng);
		EXPECT_TRUE(a.update(time, center + TRUE_OFFSET, q, dir));
		time += 1.0;
	}
}
}  // namespace

TEST(RoadAlignment, AcrossEachRoad)
{
	std::mt19937 rng(1);
	RoadAlignment a;
	double time = 0;

	// Along X: only the offset across it (Y) becomes known.
	drive(a, time, TPoint2D(0, 0), TPoint2D(1, 0), 30, rng);
	EXPECT_NEAR(a.offset().y, TRUE_OFFSET.y, 0.5);
	EXPECT_NEAR(a.offset().x, 0.0, 1e-9);
	EXPECT_LT(a.sigma(TPoint2D(0, 1)), 0.5);
	EXPECT_GT(a.sigma(TPoint2D(1, 0)), 2.5);

	// Then along Y: X becomes known, while Y is slowly forgotten.
	drive(a, time, TPoint2D(30, 0), TPoint2D(0, 1), 30, rng);
	EXPECT_NEAR(a.offset().x, TRUE_OFFSET.x, 0.5);
	EXPECT_NEAR(a.offset().y, TRUE_OFFSET.y * std::exp(-30.0 / 60.0), 0.5);
}

TEST(RoadAlignment, RejectsFarPoints)
{
	std::mt19937 rng(2);
	RoadAlignment a;
	double time = 0;
	drive(a, time, TPoint2D(0, 0), TPoint2D(1, 0), 30, rng);
	const TPoint2D before = a.offset();

	// A point 5 m beside the road (e.g. another road at a junction):
	// (at the time of the last point: no change but its observation)
	EXPECT_FALSE(
		a.update(time - 1.0, TPoint2D(31, 5) + TRUE_OFFSET, TPoint2D(0, 0), TPoint2D(1, 0)));
	EXPECT_DOUBLE_EQ(a.offset().x, before.x);
	EXPECT_DOUBLE_EQ(a.offset().y, before.y);
}

TEST(RoadAlignment, ForgetsWithTime)
{
	std::mt19937 rng(3);
	RoadAlignment a;
	double time = 0;
	drive(a, time, TPoint2D(0, 0), TPoint2D(1, 0), 30, rng);
	const double s0 = a.sigma(TPoint2D(0, 1));

	// 100 s later, without observations: a point 1 m off moves the estimate.
	const TPoint2D off = TPoint2D(40, 1.0) + TRUE_OFFSET;
	EXPECT_TRUE(a.update(time + 100.0, off, TPoint2D(0, 0), TPoint2D(1, 0)));
	EXPECT_NEAR(a.offset().y, TRUE_OFFSET.y + 1.0, 0.1);
	EXPECT_GT(a.sigma(TPoint2D(0, 1)), s0);
	EXPECT_LT(a.sigma(TPoint2D(0, 1)), 0.5);
}

TEST(RoadAlignment, OnlyAcrossTheRoad)
{
	std::mt19937 rng(4);
	RoadAlignment a;
	double time = 0;
	// Known across X only, then a point 1 m beside a road heading 10 deg:
	drive(a, time, TPoint2D(0, 0), TPoint2D(1, 0), 30, rng);
	const TPoint2D before = a.offset();
	const TPoint2D dir(std::cos(0.1745), std::sin(0.1745));
	const TPoint2D n(-dir.y, dir.x);
	EXPECT_TRUE(a.update(time - 1.0, TPoint2D(40, 0) + n * 1.0 + before, TPoint2D(40, 0), dir));
	const TPoint2D change = a.offset() - before;
	EXPECT_NEAR(change.x * dir.x + change.y * dir.y, 0.0, 1e-9);
	EXPECT_GT(change.x * n.x + change.y * n.y, 0.2);
}

TEST(RoadAlignment, FollowsChangesButNotOutliers)
{
	std::mt19937 rng(5);
	RoadAlignment a;
	double time = 0;
	drive(a, time, TPoint2D(0, 0), TPoint2D(1, 0), 30, rng);
	// The localization moves 3 m to the left in 6 s: followed.
	for (int i = 0; i < 20; i++)
	{
		const double dy = std::min(3.0, 0.25 * i);
		a.update(time, TPoint2D(30.0 + i, dy) + TRUE_OFFSET, TPoint2D(0, 0), TPoint2D(1, 0));
		time += 0.5;
	}
	EXPECT_NEAR(a.offset().y, TRUE_OFFSET.y + 3.0, 0.5);
	// A detection 10 m beside the road, for 20 m: always rejected (the offset
	// only returns toward zero, with the time constant).
	const double y = a.offset().y;
	for (int i = 0; i < 20; i++)
	{
		const TPoint2D c = TPoint2D(50.0 + i, 13.0) + TRUE_OFFSET;
		EXPECT_FALSE(a.update(time, c, TPoint2D(0, 0), TPoint2D(1, 0)));
		time += 0.5;
	}
	EXPECT_NEAR(a.offset().y, y * std::exp(-10.0 / 60.0), 1e-6);
}

TEST(RoadAlignment, PredictsTheOffset)
{
	std::mt19937 rng(6);
	RoadAlignment a;
	EXPECT_DOUBLE_EQ(a.offsetAt(100.0).y, 0.0);
	double time = 0;
	drive(a, time, TPoint2D(0, 0), TPoint2D(1, 0), 30, rng);
	const TPoint2D t = a.offset();
	const double last = time - 1.0;
	// Not newer than the last update: the same.
	EXPECT_DOUBLE_EQ(a.offsetAt(last).y, t.y);
	EXPECT_DOUBLE_EQ(a.offsetAt(last - 10.0).y, t.y);
	// Toward zero with the time constant, as the next update predicts it:
	EXPECT_NEAR(a.offsetAt(last + 60.0).y, t.y * std::exp(-1.0), 1e-9);
	RoadAlignment b = a;
	const TPoint2D predicted = a.offsetAt(last + 30.0);
	// (a point right on the predicted road line: no correction)
	EXPECT_TRUE(
		b.update(last + 30.0, TPoint2D(40, 0) + predicted, TPoint2D(40, 0), TPoint2D(1, 0)));
	EXPECT_NEAR(b.offset().x, predicted.x, 1e-9);
	EXPECT_NEAR(b.offset().y, predicted.y, 1e-9);
}

TEST(RoadAlignment, OutOfOrderStamps)
{
	std::mt19937 rng(7);
	RoadAlignment a;
	double time = 100.0;
	drive(a, time, TPoint2D(0, 0), TPoint2D(1, 0), 30, rng);
	const double last = time - 1.0;
	const TPoint2D t = a.offset();
	// An older point, on the current road line: fused with no prediction...
	EXPECT_TRUE(a.update(last - 50.0, TPoint2D(10, 0) + t, TPoint2D(10, 0), TPoint2D(1, 0)));
	EXPECT_NEAR(a.offset().y, t.y, 1e-9);
	// ...and the time does not go back:
	EXPECT_NEAR(a.offsetAt(last + 60.0).y, t.y * std::exp(-1.0), 1e-9);
}
