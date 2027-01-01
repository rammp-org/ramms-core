#pragma once

#include <limits>
#include <span>

#include "rammp_math/math.hpp"
#include "rammp_support/small_vector.hpp"

/**
 * How far inside its contacts with the ground a robot stands.
 *
 * Stability is two-dimensional. The wheels on the ground span a support polygon, the convex hull of
 * their contact points; the centre of mass projects straight down (gravity) into the plane; the
 * margin is how far inside the hull it is (negative outside). A robot speeding up or braking at a,
 * its centre of mass h over the ground, shifts its zero-moment point h a / g against the
 * acceleration; the dynamic margin is the least over braking and speeding up.
 *
 * Points are horizontal (x, y), in any one frame; lengths are cm. For up to eight points nothing is
 * allocated. What is given here has to be numbers: pose_margin and measured_margin (margin.hpp) see
 * to that themselves.
 */
namespace rammp::stability {

/** Standard gravity (cm/s^2). */
constexpr double kGravityCmS2 = 980.665;

/**
 * The signed distance (cm) from p to the boundary of the convex hull of points: positive inside,
 * negative outside (the least, over the hull's edges, of p's distance from the edge's line,
 * positive on the hull's side). Points closer than 1e-6 cm count once. With fewer than three points
 * off one line the hull is a segment or a point, and the margin is minus p's distance from it (0 at
 * best); with none, the lowest double.
 */
double hull_margin(std::span<const Vec2d> points, const Vec2d &p);

/**
 * hull_margin's hull of points, built once to measure many points
 * against (margin(p) is hull_margin(points, p)).
 */
struct SupportHull {
  explicit SupportHull(std::span<const Vec2d> points);
  double margin(const Vec2d &p) const {
    if (!polygon_) {
      return margin_beside(p);
    }
    double margin = std::numeric_limits<double>::max();
    const Vec2d *const from = edge_from_.data(), *const normal = edge_normal_.data();
    for (int k = 0, edges = count(edge_from_); k < edges; ++k) {
      margin = min(margin, dot(p - from[k], normal[k]));
    }
    return margin;
  }

private:
  /** Where there is no area to stand inside: a segment, a point, nothing. */
  double margin_beside(const Vec2d &p) const;

  /** The points, sorted, closer than 1e-6 cm counted once. */
  SmallVector<Vec2d, 16> unique_;
  /** Three or more off one line: each edge's start and inward normal. */
  bool polygon_ = false;
  SmallVector<Vec2d, 16> edge_from_;
  SmallVector<Vec2d, 16> edge_normal_;
};

/**
 * How far (cm) the zero-moment point moves from under the centre of mass of a robot accelerating at
 * accel_cm_s2 with its centre of mass height_cm over the ground: h a / g, against the acceleration.
 */
inline double zmp_shift_cm(double height_cm, double accel_cm_s2) {
  return height_cm * accel_cm_s2 / kGravityCmS2;
}

/**
 * The stability margin of a robot that may brake or speed up along heading (unit, x-y): the least
 * hull_margin of its zero-moment point, com_xy - (height_cm / g) a heading, for a = +acceleration
 * (speeding up, the point moves back) and a = -deceleration (braking, it moves forward).
 */
double dynamic_margin(std::span<const Vec2d> points, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration);
/** The same over a hull built once. */
double dynamic_margin(const SupportHull &hull, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration);
/** The same along a heading that is of length 1 already (unit(heading)). */
inline double dynamic_margin_along(const SupportHull &hull, const Vec2d &com_xy, double height_cm,
                                   const Vec2d &heading, double acceleration, double deceleration) {
  const double speeding_up = hull.margin(com_xy - heading * zmp_shift_cm(height_cm, acceleration));
  const double braking = hull.margin(com_xy + heading * zmp_shift_cm(height_cm, deceleration));
  return min(speeding_up, braking);
}

} // namespace rammp::stability
