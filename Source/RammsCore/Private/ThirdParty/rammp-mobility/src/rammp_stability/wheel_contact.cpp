#include "rammp_stability/wheel_contact.hpp"

#include "rammp_math/math.hpp"

namespace rammp::stability {

Vec3d wheel_contact(const Vec3d &centre, const Vec3d &axle, const Vec2d &gradient, double radius_cm,
                    double contact_width_cm) {
  // The plane's upward normal, and the axle's lean against it.
  const Vec3d n = unit(Vec3d(-gradient.x(), -gradient.y(), 1.0));
  const Vec3d a = unit(axle);
  const double lean = dot(n, a);
  // The disc's point lowest against the plane: down the normal's part in the wheel's own plane. An
  // axle square to the plane (the wheel lying flat) has none: its middle.
  const Vec3d in_plane = n - a * lean;
  const double in_plane_length = length(in_plane);
  const Vec3d down = in_plane_length > 1e-9 ? in_plane / in_plane_length : Vec3d{};
  // The rim nearer the plane: against the normal along the axle.
  const double ramp = sin(deg_to_rad(kRimContactRampDeg));
  const double along = -0.5 * max(0.0, contact_width_cm) * clamp(lean / ramp, -1.0, 1.0);
  return centre - down * radius_cm + a * along;
}

} // namespace rammp::stability
