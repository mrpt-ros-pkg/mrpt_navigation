/* +------------------------------------------------------------------------+
   |                             mrpt_navigation                            |
   |                                                                        |
   | Copyright (c) 2014-2026, Individual contributors, see commit authors   |
   | See: https://github.com/mrpt-ros-pkg/mrpt_navigation                   |
   | All rights reserved. Released under BSD 3-Clause license. See LICENSE  |
   +------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/poses/CPose3D.h>
#include <mrpt/topography/data_types.h>

namespace mrpt_map_server
{
/** The pose of the UTM frame with respect to the ENU frame at a datum (the
 *  "enu" -> "utm" transform): UTM grid coordinates (x, y) in the zone of the
 *  datum, with the height as z, map to ENU ones with it.
 *
 *  It is not a pure translation: UTM grid north differs from true north (the
 *  ENU +Y axis) by the grid convergence angle, approximately
 *  (lon - lon_central_meridian) * sin(lat), up to a few degrees within a zone.
 *  The UTM scale factor (0.9996 to ~1.001) is not modeled.
 *
 *  \param[out] utmZone UTM zone of the datum.
 *  \param[out] utmBand UTM latitude band of the datum.
 */
mrpt::poses::CPose3D T_enu_to_utm(
	const mrpt::topography::TGeodeticCoords& datum, int& utmZone, char& utmBand);

}  // namespace mrpt_map_server
