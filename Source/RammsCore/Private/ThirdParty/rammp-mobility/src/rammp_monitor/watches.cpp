#include "rammp_monitor/watches.hpp"

#include "rammp_math/math.hpp"

namespace rammp::monitor {
namespace {
/**
 * The upward normal of the plane a chassis at this pitch and roll (deg) lies in: it rises
 * tan(pitch) along its heading and tan(roll) across it.
 */
Vec3d attitude_normal(const Vec2d &deg) {
  const double tp = tan(deg_to_rad(deg.x()));
  const double tr = tan(deg_to_rad(deg.y()));
  return unit(Vec3d(-tp, -tr, 1.0));
}
} // namespace

double attitude_error_deg(const Vec2d &measured_deg, const Vec2d &planned_deg) {
  if (!is_finite(measured_deg) || !is_finite(planned_deg)) {
    return 180.0;
  }
  const Vec3d a = attitude_normal(measured_deg);
  const Vec3d b = attitude_normal(planned_deg);
  return rad_to_deg(atan2(length(cross(a, b)), dot(a, b)));
}

Runaway runaway_step(double &followed_cm_s, double &seconds, double command_cm_s,
                     double measured_cm_s, bool ahead_armed, bool back_armed, double dt) {
  const double step = tick_seconds(dt);
  if (!is_finite(followed_cm_s)) { // (a command was none: from this one on)
    followed_cm_s = command_cm_s;
  }
  followed_cm_s += (command_cm_s - followed_cm_s) * clamp(step / kRunawayLagSeconds, 0.0, 1.0);
  const bool ahead = ahead_armed && is_over(measured_cm_s - followed_cm_s, kRunawayCmS);
  const bool back = back_armed && is_under(measured_cm_s, -kRollBackCmS);
  seconds = ahead || back ? (is_finite(seconds) ? seconds : 0.0) + step : 0.0;
  if (seconds > kRunawaySeconds) {
    return back ? Runaway::BACK : Runaway::AHEAD;
  }
  return Runaway::NONE;
}

} // namespace rammp::monitor
