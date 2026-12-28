#pragma once

#include <numbers>
#include <string>

#include "rammp_math/math.hpp"

namespace rammp::linkage {

/**
 * Planar geometry of a crank-rocker leg: one Position motor (the crank) drives
 * a coupler, which is pinned to a rocker arm that carries a wheel.
 *
 * Only the crank is actuated -- the coupler and rocker are passive -- so commanding a wheel height
 * means solving the loop for the crank angle that puts the wheel there (four_bar.hpp).
 *
 * Frame: the chassis' x-z plane, in cm, `.x` forward and `.y` up, the same frame FiveBarSpec uses.
 * Every vector is taken at the zero pose (all joints at 0), the pose the leg was drawn in.
 *
 * A joint turning about the chassis' +Y axis has AngleSign +1 and one turning
 * about -Y has -1, as a leg mirrored front to back does.
 *
 * A wheel on a parallel-lever mount does not rotate with the
 * rocker: the lever keeps the mount's orientation, so the wheel centre is the mount pivot, carried
 * on the rocker, plus a constant offset. A wheel fixed on the rocker has wheel_offset zero and
 * wheel_on_rocker pointing at the wheel itself. Both are described by:
 *
 *     wheel = rocker_pivot + Rotate(rocker_angle_sign * rocker, wheel_on_rocker) + wheel_offset
 */
struct FourBarSpec {
  /** The crank's motor: the name its robot has for it. */
  std::string crank_motor;

  /** Crank pivot on the chassis (cm). */
  Vec2d crank_pivot = Vec2d{};

  /** Crank pivot to coupler pin, at crank angle 0 (cm). */
  Vec2d crank_arm = Vec2d{};

  float crank_angle_sign = 1.0f;

  /** Coupler pin-to-pin length (cm). */
  float coupler_length = 0.0f;

  /** Rocker pivot on the chassis (cm). */
  Vec2d rocker_pivot = Vec2d{};

  /** Rocker pivot to its coupler pin, at rocker angle 0 (cm). */
  Vec2d rocker_pin = Vec2d{};

  float rocker_angle_sign = 1.0f;

  /** Rocker pivot to the point that carries the wheel, at rocker angle 0 (cm). */
  Vec2d wheel_on_rocker = Vec2d{};

  /**
   * Constant offset from that point to the wheel centre (cm); zero when the
   * wheel turns with the rocker.
   */
  Vec2d wheel_offset = Vec2d{};

  /**
   * Crank angles (rad) the loop closes over with the rocker inside its own joint range. Wheel
   * height is monotonic in the crank across it, which is what lets the inverse be
   * a bisection.
   */
  Vec2d crank_range = Vec2d(-std::numbers::pi, std::numbers::pi);

  /**
   * The rocker joint's range (rad); a closure that needs the rocker outside it is refused. Which of
   * the loop's two closures is the leg's is decided by the zero pose's assembly mode, not by this
   * -- near the ends of the crank's travel both can lie inside it.
   */
  Vec2d rocker_range = Vec2d(-std::numbers::pi, std::numbers::pi);
};

} // namespace rammp::linkage
