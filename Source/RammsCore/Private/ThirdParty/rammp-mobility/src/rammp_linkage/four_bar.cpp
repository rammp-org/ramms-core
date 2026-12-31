#include "rammp_linkage/four_bar.hpp"

#include <limits>

#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"

namespace rammp::linkage {
namespace {
/**
 * Rotate an x-z vector about the chassis' +Y axis. Right-handed: a
 * positive angle carries +X towards -Z, as a MuJoCo hinge on (0 1 0) does.
 */
Vec2d rotate_xz(double angle, const Vec2d &v) {
  const double c = cos(angle);
  const double s = sin(angle);
  return Vec2d(v.x() * c + v.y() * s, -v.x() * s + v.y() * c);
}

/** Angle of an x-z vector, measured the same way rotate_xz turns. */
double angle_of(const Vec2d &v) { return atan2(-v.y(), v.x()); }

/**
 * Which way round the rocker-pin-coupler triangle turns: the assembly
 * mode. Moving the leg never changes it short of a singular pose.
 */
double winding(const Vec2d &rocker_pivot, const Vec2d &pin, const Vec2d &coupler_pin) {
  return cross(pin - rocker_pivot, coupler_pin - pin);
}

/**
 * Every crank angle has up to two loop closures, one per assembly mode. The one the leg is built in
 * is the one the zero pose has, so take the closure that winds the same way.
 *
 * Not the closure inside the rocker's joint range: near the ends of the crank's travel both are
 * inside it, and the crossed one puts a wheel that is well up well down instead.
 */
bool solve_rocker(const FourBarSpec &spec, double crank, double &out_rocker) {
  const Vec2d coupler_pin =
      spec.crank_pivot + rotate_xz(spec.crank_angle_sign * crank, spec.crank_arm);
  const Vec2d to_pin = coupler_pin - spec.rocker_pivot;
  const double r1 = length(spec.rocker_pin);
  const double r2 = spec.coupler_length;
  const double d = length(to_pin);
  if (d < 1e-4f || d > r1 + r2 || d < abs(r1 - r2)) {
    return false;
  }
  const double a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
  const double h = sqrt(max(r1 * r1 - a * a, 0.0));
  const Vec2d ex = to_pin / d;
  const Vec2d mid = spec.rocker_pivot + ex * a;

  const double zero_angle = angle_of(spec.rocker_pin);
  const double mode = sign(winding(spec.rocker_pivot, spec.rocker_pivot + spec.rocker_pin,
                                   spec.crank_pivot + spec.crank_arm));
  for (const double side : {1.0, -1.0}) {
    const Vec2d pin(mid.x() - side * h * ex.y(), mid.y() + side * h * ex.x());
    if (sign(winding(spec.rocker_pivot, pin, coupler_pin)) != mode) {
      continue;
    }
    const double rocker =
        unwind_radians((angle_of(pin - spec.rocker_pivot) - zero_angle) * spec.rocker_angle_sign);
    if (rocker < spec.rocker_range.x() - 1e-3 || rocker > spec.rocker_range.y() + 1e-3) {
      return false;
    }
    out_rocker = rocker;
    return true;
  }
  return false;
}

/** solve_crank_for_height: a height this near one end of the leg's (cm) is that end's. */
constexpr double kHeightRoundingCm = 1e-4;
/** ...and this near the one asked for (cm), it is found. */
constexpr double kHeightFoundCm = 1e-7;
/** ...by this many secants at most, and halving from there. */
constexpr int kSecants = 24;
} // namespace

Vec2d compute_wheel_center(const FourBarSpec &spec, float crank_angle, bool &valid) {
  double rocker = 0.0;
  valid = solve_rocker(spec, crank_angle, rocker);
  if (!valid) {
    return Vec2d{};
  }
  return spec.rocker_pivot + rotate_xz(spec.rocker_angle_sign * rocker, spec.wheel_on_rocker) +
         spec.wheel_offset;
}

float solve_crank_for_height(const FourBarSpec &spec, float z, bool &reachable,
                             float &out_wheel_x) {
  reachable = false;
  out_wheel_x = 0.0f;

  double lo = spec.crank_range.x();
  double hi = spec.crank_range.y();
  bool lo_valid = false;
  bool hi_valid = false;
  double z_lo = compute_wheel_center(spec, static_cast<float>(lo), lo_valid).y();
  double z_hi = compute_wheel_center(spec, static_cast<float>(hi), hi_valid).y();
  if (!lo_valid || !hi_valid || !is_finite(z)) {
    return static_cast<float>(lo);
  }

  // Height is monotonic in the crank across the authored range, so this is a
  // bracketed root find. Which end is higher depends on how the leg is hung.
  // (Heights are floats to those who ask: an end's own, rounded, is that end.)
  const double lowest = min(z_lo, z_hi), highest = max(z_lo, z_hi);
  const double wanted = clamp(static_cast<double>(z), lowest, highest);
  if (abs(wanted - z) > kHeightRoundingCm) {
    const bool near_lo = abs(z - z_lo) < abs(z - z_hi);
    const double end = near_lo ? lo : hi;
    bool valid = false;
    out_wheel_x =
        static_cast<float>(compute_wheel_center(spec, static_cast<float>(end), valid).x());
    return static_cast<float>(end);
  }
  // Where the line between the two ends has the height (the end that stays twice over weighed half,
  // so that neither does: the "Illinois" regula falsi): a height is smooth in the crank, and some
  // six steps find what halving took 30 for. Halving after kSecants, should one not be.
  double f_lo = z_lo - wanted, f_hi = z_hi - wanted;
  int stayed = 0;
  for (int i = 0;
       i < 48 && hi - lo > 1e-9 && abs(f_lo) > kHeightFoundCm && abs(f_hi) > kHeightFoundCm; ++i) {
    const double mid = i < kSecants ? (lo * f_hi - hi * f_lo) / (f_hi - f_lo) : 0.5 * (lo + hi);
    bool valid = false;
    const double f = compute_wheel_center(spec, static_cast<float>(mid), valid).y() - wanted;
    if (!valid) {
      return static_cast<float>(mid);
    }
    if (f * f_lo > 0.0) {
      lo = mid;
      f_lo = f;
      f_hi *= stayed == 1 ? 0.5 : 1.0;
      stayed = 1;
    } else {
      hi = mid;
      f_hi = f;
      f_lo *= stayed == -1 ? 0.5 : 1.0;
      stayed = -1;
    }
  }
  const double crank = abs(f_lo) <= kHeightFoundCm   ? lo
                       : abs(f_hi) <= kHeightFoundCm ? hi
                                                     : (lo * f_hi - hi * f_lo) / (f_hi - f_lo);
  bool valid = false;
  out_wheel_x =
      static_cast<float>(compute_wheel_center(spec, static_cast<float>(crank), valid).x());
  reachable = valid;
  return static_cast<float>(crank);
}

Vec2d get_height_range(const FourBarSpec &spec) {
  double lowest = std::numeric_limits<double>::max();
  double highest = std::numeric_limits<double>::lowest();
  const int samples = 64;
  for (int i = 0; i <= samples; ++i) {
    const double crank = lerp(spec.crank_range.x(), spec.crank_range.y(), double(i) / samples);
    bool valid = false;
    const double z = compute_wheel_center(spec, static_cast<float>(crank), valid).y();
    if (valid) {
      lowest = min(lowest, z);
      highest = max(highest, z);
    }
  }
  return lowest <= highest ? Vec2d(lowest, highest) : Vec2d{};
}

} // namespace rammp::linkage
