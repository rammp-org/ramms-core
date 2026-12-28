#pragma once

#include "rammp_math/math.hpp"

namespace rammp::stability {

/**
 * Within this angle (deg) of parallel to the ground, a wheel's axle puts its contact part way from
 * the middle of its tread to the rim nearer the ground (wheel_contact).
 */
constexpr double kRimContactRampDeg = 1.0;

/**
 * Where a wheel touches a plane: the point of a cylinder of radius_cm, centred at centre, its tread
 * contact_width_cm wide along its axle (axle, 3-D, either sense), lowest against the plane of
 * gradient (dz/dx, dz/dy; the same frame) -- as MuJoCo's collision cylinders touch.
 *
 * Along the wheel's rolling direction it leans radius_cm s / sqrt(1 + s^2) towards the higher
 * ground, s the slope along it (a level axle). Across, an axle not parallel to the plane touches on
 * the rim nearer it, contact_width_cm / 2 from the middle: a level axle on a slope across it, the
 * uphill rim, which holds the wheel's centre (contact_width_cm / 2) |g . a| higher than its radius
 * does; a chassis rolled with the slope, the middle, R sin(slope) uphill of the centre's foot. A
 * rigid tread jumps from rim to rim as its axle passes parallel; within kRimContactRampDeg of
 * parallel the contact is taken part way, in proportion, as a tyre's give spreads it, so a fitted
 * gradient's or a measured roll's noise does not throw it across the tread.
 */
Vec3d wheel_contact(const Vec3d &centre, const Vec3d &axle, const Vec2d &gradient, double radius_cm,
                    double contact_width_cm);

} // namespace rammp::stability
