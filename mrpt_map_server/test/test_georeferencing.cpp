/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#include <gtest/gtest.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/topography/conversions.h>
#include <mrpt_map_server/georeferencing.h>

#include <cmath>
#include <utility>

namespace
{
using mrpt::topography::TGeodeticCoords;

// ENU coordinates (wrt datum) of the point with UTM coordinates (x, y):
mrpt::math::TPoint3D enu_of_utm(
	const TGeodeticCoords& datum, double x, double y, int zone, char hemisphere)
{
	TGeodeticCoords geo;
	mrpt::topography::UTMToGeodetic(
		mrpt::topography::TUTMCoords(x, y, datum.height), zone, hemisphere, geo);
	mrpt::math::TPoint3D enu;
	mrpt::topography::geodeticToENU_WGS84(geo, enu, datum);
	return enu;
}

void check_place(
	const TGeodeticCoords& datum, int expectedZone, double expectedYawDeg, double toleranceDeg)
{
	int zone = 0;
	char band = 0;
	const auto T = mrpt_map_server::T_enu_to_utm(datum, zone, band);

	EXPECT_EQ(zone, expectedZone);
	EXPECT_NEAR(mrpt::RAD2DEG(T.yaw()), expectedYawDeg, toleranceDeg)
		<< "lat=" << datum.lat.decimal_value << " lon=" << datum.lon.decimal_value;
	EXPECT_NEAR(T.pitch(), 0.0, 1e-12);
	EXPECT_NEAR(T.roll(), 0.0, 1e-12);

	// UTM points up to 1 km away must land on their true ENU coordinates, up to the
	// UTM scale factor (|k-1| < 1e-3, so < 1 m here):
	mrpt::topography::TUTMCoords utm;
	int z = 0;
	char b = 0;
	mrpt::topography::GeodeticToUTM(datum, utm, z, b);
	const char hemisphere = datum.lat.decimal_value >= 0 ? 'N' : 'S';
	for (const auto& [dx, dy] : {std::pair{1000.0, 0.0}, {0.0, 1000.0}, {-700.0, -700.0}})
	{
		const auto expected = enu_of_utm(datum, utm.x + dx, utm.y + dy, zone, hemisphere);
		const auto actual =
			T.composePoint(mrpt::math::TPoint3D(utm.x + dx, utm.y + dy, datum.height));
		EXPECT_LT(std::hypot(actual.x - expected.x, actual.y - expected.y), 1.0)
			<< "UTM point (" << dx << ", " << dy << ") m away from the datum";
	}
	// The datum itself (z: its height) is the ENU origin:
	const auto o = T.composePoint(mrpt::math::TPoint3D(utm.x, utm.y, datum.height));
	EXPECT_LT(o.norm(), 1e-6);
}
}  // namespace

// Expected yaw values: the meridian convergence from PROJ, with the opposite sign.
TEST(Georeferencing, CentralMeridianHasNoRotation)
{
	// Zone 30, central meridian -3 deg:
	check_place(TGeodeticCoords(37.6, -3.0, 800.0), 30, 0.0, 1e-4);
}

TEST(Georeferencing, EastOfCentralMeridianNorth)
{
	// Grid north is east of true north (approx. 0.934 deg * sin(37.64 deg) = 0.57 deg):
	check_place(TGeodeticCoords(37.642359769, -2.066569888, 843.0), 30, -0.5701, 2e-3);
}

TEST(Georeferencing, WestOfCentralMeridianNorth)
{
	// Zone 31, central meridian 3 deg:
	check_place(TGeodeticCoords(48.85, 2.35, 50.0), 31, 0.4894, 2e-3);
}

TEST(Georeferencing, WestOfCentralMeridianSouth)
{
	// Zone 56, central meridian 153 deg:
	check_place(TGeodeticCoords(-33.86, 151.21, 30.0), 56, -0.9976, 2e-3);
}
