#include "rammp_stability/robot.hpp"

#include <span>

#include "rammp_math/math.hpp"

namespace rammp::stability {

Vec3d center_of_mass_at(const Robot &robot, std::span<const Vec2d> wheel_xz) {
  Vec3d c = robot.center_of_mass;
  if (robot.mass_kg <= 0.0) {
    return c;
  }
  for (int i = 0; i < count(robot.legs) && i < count(wheel_xz); ++i) {
    const double k = robot.legs[i].moving_mass_kg / robot.mass_kg;
    c[0] += k * (wheel_xz[i].x() - robot.legs[i].zero_pose.x());
    c[2] += k * (wheel_xz[i].y() - robot.legs[i].zero_pose.y());
  }
  return c;
}

Vec3d center_of_mass_at(const Robot &robot, std::span<const Vec2d> wheel_xz,
                        const MeasuredSeat &seat) {
  Vec3d c = center_of_mass_at(robot, wheel_xz);
  const Seat &own = robot.seat;
  if (!seat.valid || !own.has || robot.mass_kg <= 0.0) {
    return c;
  }
  const Vec2d d = seat.pivot - own.zero_pivot;
  c[0] += own.mechanism_mass_kg / robot.mass_kg * d.x();
  c[2] += own.mechanism_mass_kg / robot.mass_kg * d.y();
  if (own.payload_mass_kg > 0.0) {
    // The rider's lump: payload_offset from the pivot, turned with the
    // platform (nose up takes a point above the pivot aft and down).
    const double cs = cos(seat.pitch_rad), sn = sin(seat.pitch_rad);
    const Vec2d off(own.payload_offset.x() * cs - own.payload_offset.y() * sn,
                    own.payload_offset.x() * sn + own.payload_offset.y() * cs);
    const Vec2d moved = d + (off - own.payload_offset);
    c[0] += own.payload_mass_kg / robot.mass_kg * moved.x();
    c[2] += own.payload_mass_kg / robot.mass_kg * moved.y();
  }
  return c;
}

} // namespace rammp::stability
