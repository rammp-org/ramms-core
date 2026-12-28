#include "rammp_linkage/five_bar.hpp"

#include <cmath>
#include <numbers>
#include <string>

#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

namespace rammp::linkage {
namespace {
// angle_sign_a/B are documented as ±1. Anything else (0, NaN, a stray 0.5) would divide by zero in
// the IK or silently rescale angles, so both public entry points validate and normalise them before
// touching the maths.
bool normalize_sign(double in, double &out) {
  if (!is_finite(in) || abs(in) < 1e-4f) {
    return false;
  }
  out = in > 0.0 ? 1.0 : -1.0;
  return true;
}

bool normalize_signs(const FiveBarSpec &spec, double &sign_a, double &sign_b) {
  // (Both, whatever the first is.)
  const bool a = normalize_sign(spec.angle_sign_a, sign_a);
  const bool b = normalize_sign(spec.angle_sign_b, sign_b);
  return a && b;
}

// The knee angle a pose needs, in FiveBarSpec's convention: the
// signed angle from the proximal link to the distal link, 0 when straight.
double distal_angle(Vec2d pivot, Vec2d knee, Vec2d endpoint) {
  const Vec2d prox = knee - pivot;
  const Vec2d dist = endpoint - knee;
  return atan2(prox.x() * dist.y() - prox.y() * dist.x(),
               prox.x() * dist.x() + prox.y() * dist.y());
}

// Whether a knee angle lies in [Range.x(), Range.y()], taken modulo 2*pi so a range straddling +-pi
// works. A range spanning the whole circle -- the default -- bounds nothing.
bool within_distal_range(double angle, Vec2d range) {
  if (range.y() - range.x() >= (2.0 * std::numbers::pi) - 1e-6) {
    return true;
  }
  double offset = std::fmod(angle - range.x(), (2.0 * std::numbers::pi));
  if (offset < 0.0) {
    offset += (2.0 * std::numbers::pi);
  }
  return range.x() + offset <= range.y();
}

// A knee range that is not a range (non-finite, or lowest above highest) would otherwise bound
// nothing or everything depending on how it is read; refuse every target instead (problem() says
// why).
bool distal_ranges_valid(const FiveBarSpec &spec) {
  auto valid = [](const Vec2d &range) {
    return is_finite(range.x()) && is_finite(range.y()) && range.x() <= range.y();
  };
  return valid(spec.distal_range_a) && valid(spec.distal_range_b);
}
} // namespace

std::string problem(const FiveBarSpec &spec) {
  double sign_a = 1.0, sign_b = 1.0;
  if (!normalize_signs(spec, sign_a, sign_b)) {
    return text("AngleSignA/B are %g / %g: each must be +1 or -1", spec.angle_sign_a,
                spec.angle_sign_b);
  }
  if (!distal_ranges_valid(spec)) {
    return text("DistalRangeA/B are (%g, %g) / (%g, %g): each must be finite, the lower end first",
                spec.distal_range_a.x(), spec.distal_range_a.y(), spec.distal_range_b.x(),
                spec.distal_range_b.y());
  }
  return {};
}

namespace {
Vec2d knee_position(Vec2d pivot, double proximal_len, double zero_dir, double sign,
                    double joint_angle) {
  const double link_angle = zero_dir + sign * joint_angle;
  return pivot + Vec2d(proximal_len * cos(link_angle), proximal_len * sin(link_angle));
}

double solve_arm(Vec2d pivot, double proximal_len, double distal_len, double zero_dir, double sign,
                 bool elbow_up, Vec2d target, bool &reachable) {
  const Vec2d to_target = target - pivot;
  const double dist = length(to_target);
  const double base = atan2(to_target.y(), to_target.x());

  reachable = true;

  // Degenerate: target on the pivot — cannot define a direction.
  if (dist < 1e-4f) {
    reachable = false;
    return (0.0 - zero_dir) / sign;
  }

  // Interior angle at the pivot between (pivot->target) and the proximal link.
  double cos_interior = (proximal_len * proximal_len + dist * dist - distal_len * distal_len) /
                        (2.0 * proximal_len * dist);
  if (cos_interior < -1.0 || cos_interior > 1.0) {
    // Out of reach (too far or too close): clamp so the arm points as close
    // as it can — straight at the target (far) or folded back (near).
    reachable = false;
    cos_interior = clamp(cos_interior, -1.0, 1.0);
  }
  const double interior = acos(cos_interior);

  const double link_angle = base + (elbow_up ? interior : -interior);
  // Joint angles are reported unwrapped near zero by the physics backends, so
  // return the principal value rather than an aliased multiple-of-2π branch.
  return unwind_radians((link_angle - zero_dir) / sign);
}
} // namespace

Vec2d solve_ik(const FiveBarSpec &spec, Vec2d target_xz, bool &reachable) {
  double sign_a = 1.0, sign_b = 1.0;
  if (!normalize_signs(spec, sign_a, sign_b)) {
    reachable = false;
    return Vec2d{};
  }
  bool reach_a = false;
  bool reach_b = false;
  const double angle_a = solve_arm(spec.pivot_a, spec.proximal_length_a, spec.distal_length_a,
                                   spec.zero_dir_a, sign_a, spec.elbow_up_a, target_xz, reach_a);
  const double angle_b = solve_arm(spec.pivot_b, spec.proximal_length_b, spec.distal_length_b,
                                   spec.zero_dir_b, sign_b, spec.elbow_up_b, target_xz, reach_b);
  const Vec2d angles(angle_a, angle_b);
  reachable = reach_a && reach_b;
  if (reachable) {
    // Each arm's annulus test is necessary, not sufficient: the pair can belong to the mirrored
    // assembly (the other side of the knee-to-knee line) or need a knee past straight. Only a pose
    // the closed loop can hold, that actually lands on the target, is reachable.
    bool valid = false;
    const Vec2d endpoint = compute_endpoint(spec, angles, valid);
    const double tolerance = 1e-4 * (spec.proximal_length_a + spec.distal_length_a +
                                     spec.proximal_length_b + spec.distal_length_b);
    reachable = valid && length(endpoint - target_xz) <= tolerance;
  }
  if (reachable) {
    // The passive knees bend only so far either way. Without this the region is the one the links
    // could sweep with free knees, which on a leg with real knee stops reaches well past where the
    // leg can go: the hips are commanded, the knee stops, and the endpoint settles short.
    const Vec2d knee_a =
        knee_position(spec.pivot_a, spec.proximal_length_a, spec.zero_dir_a, sign_a, angle_a);
    const Vec2d knee_b =
        knee_position(spec.pivot_b, spec.proximal_length_b, spec.zero_dir_b, sign_b, angle_b);
    reachable =
        distal_ranges_valid(spec) &&
        within_distal_range(distal_angle(spec.pivot_a, knee_a, target_xz), spec.distal_range_a) &&
        within_distal_range(distal_angle(spec.pivot_b, knee_b, target_xz), spec.distal_range_b);
  }
  return angles;
}

Vec2d compute_endpoint(const FiveBarSpec &spec, Vec2d joint_angles_ab, bool &valid) {
  double sign_a = 1.0, sign_b = 1.0;
  if (!normalize_signs(spec, sign_a, sign_b)) {
    valid = false;
    return spec.pivot_a;
  }
  const Vec2d knee_a = knee_position(spec.pivot_a, spec.proximal_length_a, spec.zero_dir_a, sign_a,
                                     joint_angles_ab.x());
  const Vec2d knee_b = knee_position(spec.pivot_b, spec.proximal_length_b, spec.zero_dir_b, sign_b,
                                     joint_angles_ab.y());

  // Endpoint = intersection of circle(knee_a, DistalA) and circle(knee_b, DistalB).
  const Vec2d delta = knee_b - knee_a;
  const double center_dist = length(delta);
  const double ra = spec.distal_length_a;
  const double rb = spec.distal_length_b;

  valid = true;
  if (center_dist < 1e-4f || center_dist > ra + rb || center_dist < abs(ra - rb)) {
    // Distal links can't meet: return the midpoint of the two circles' closest points, which lie on
    // the knee-to-knee line. T is the parameter along Delta (0 = knee_a, 1 = knee_b).
    valid = false;
    if (center_dist < 1e-4f) {
      return knee_a;
    }
    double t;
    if (center_dist > ra + rb) {
      // Disjoint: A's point at Ra towards B, B's point at Rb towards A.
      t = (ra + center_dist - rb) / (2.0 * center_dist);
    } else if (ra >= rb) {
      // B's circle inside A's: both points beyond knee_b, away from A.
      t = (ra + center_dist + rb) / (2.0 * center_dist);
    } else {
      // A's circle inside B's: both points behind knee_a, away from B.
      t = (center_dist - ra - rb) / (2.0 * center_dist);
    }
    return knee_a + delta * t;
  }

  const double a = (ra * ra - rb * rb + center_dist * center_dist) / (2.0 * center_dist);
  const double h = sqrt(max(0.0, ra * ra - a * a));
  const Vec2d mid = knee_a + delta * (a / center_dist);
  // Perpendicular to the knee-to-knee line.
  const Vec2d perp = Vec2d(-delta.y(), delta.x()) / center_dist;

  // The two intersections are mirror images across the knee-to-knee line, and the assembled
  // mechanism stays on one side of it (crossing needs the distal links collinear). Pick by fixed
  // chirality — the sign of cross(knee_b - knee_a, Endpoint - knee_a) — rather than by height,
  // which would flip the answer when the knees tilt far enough.
  const Vec2d endpoint = spec.flip_endpoint_side ? (mid - perp * h) : (mid + perp * h);

  // Feasibility: each knee bends one way only (the passive knee joints have a hard stop at
  // straight), so a hip pair whose geometric solution needs a knee bent past straight is not a pose
  // the closed loop can hold. That bend direction is exactly the IK elbow branch: elbow-up ⇔
  // cross(proximal dir, distal dir) < 0.
  auto knee_bend_matches = [&endpoint](Vec2d pivot, Vec2d knee, bool elbow_up) {
    const Vec2d prox = knee - pivot;
    const Vec2d dist = endpoint - knee;
    const double cross = prox.x() * dist.y() - prox.y() * dist.x();
    // A straight knee (the reach boundary IK treats as reachable) is valid for either bend
    // direction; tolerance scales with the link lengths since the cross product is an area.
    const double straight_tolerance = 1e-6 * length(prox) * length(dist);
    if (abs(cross) <= straight_tolerance) {
      return true;
    }
    return (cross < 0.0) == elbow_up;
  };
  if (!knee_bend_matches(spec.pivot_a, knee_a, spec.elbow_up_a) ||
      !knee_bend_matches(spec.pivot_b, knee_b, spec.elbow_up_b)) {
    valid = false;
  }
  return endpoint;
}

} // namespace rammp::linkage
