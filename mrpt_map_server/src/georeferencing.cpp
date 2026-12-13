/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#include <mrpt/topography/conversions.h>
#include <mrpt_map_server/georeferencing.h>

#include <cmath>

namespace mrpt_map_server
{
mrpt::poses::CPose3D T_enu_to_utm(
	const mrpt::topography::TGeodeticCoords& datum, int& utmZone, char& utmBand)
{
	using namespace mrpt::topography;

	TUTMCoords utmOfDatum;
	GeodeticToUTM(datum, utmOfDatum, utmZone, utmBand);

	// ENU coordinates of the UTM grid point (dx, dy) away from the datum, in its zone:
	const char hemisphere = datum.lat.decimal_value >= 0 ? 'N' : 'S';
	const auto enuOfGridPoint = [&](double dx, double dy)
	{
		TGeodeticCoords geo;
		UTMToGeodetic(
			TUTMCoords(utmOfDatum.x + dx, utmOfDatum.y + dy, datum.height), utmZone, hemisphere,
			geo);
		mrpt::math::TPoint3D enu;
		geodeticToENU_WGS84(geo, enu, datum);
		return enu;
	};

	// Grid convergence: the angle from true north (ENU +Y) to grid north (UTM +Y),
	// from the ENU direction of a short segment along grid north:
	constexpr double HALF_LENGTH = 100.0;  // [m]
	const auto south = enuOfGridPoint(0, -HALF_LENGTH);
	const auto north = enuOfGridPoint(0, HALF_LENGTH);
	const double yaw = std::atan2(north.y - south.y, north.x - south.x) - M_PI / 2;

	// A UTM point p (z: height) has ENU coordinates R(yaw) * (p - utmOfDatum):
	return mrpt::poses::CPose3D::FromYawPitchRoll(yaw, 0, 0) +
		   mrpt::poses::CPose3D::FromTranslation(-utmOfDatum.x, -utmOfDatum.y, -utmOfDatum.z);
}

}  // namespace mrpt_map_server
