#include "rammp_stability/support_hull.hpp"

#include <limits>
#include <span>

#include "rammp_math/math.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/small_vector.hpp"

namespace rammp::stability {
namespace {
double turn_of(const Vec2d &o, const Vec2d &a, const Vec2d &b) {
  return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
}

/** P's distance from the segment A-b. */
double segment_distance(const Vec2d &a, const Vec2d &b, const Vec2d &p) {
  const Vec2d e = b - a;
  const double l2 = e.magnitude_squared();
  const double t = l2 > 1e-18 ? clamp(dot(p - a, e) / l2, 0.0, 1.0) : 0.0;
  return length(p - (a + e * t));
}
} // namespace

SupportHull::SupportHull(std::span<const Vec2d> points) {
  // Andrew's monotone chain, counter-clockwise, collinear points dropped.
  SmallVector<Vec2d, 16> sorted(points);
  sort(sorted, [](const Vec2d &a, const Vec2d &b) {
    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
  });
  for (const Vec2d &q : sorted) {
    if (count(unique_) == 0 || (q - unique_.back()).magnitude_squared() > 1e-12) {
      unique_.push_back(q);
    }
  }
  if (count(unique_) == 0) {
    return;
  }
  SmallVector<Vec2d, 16> hull;
  for (int pass = 0; pass < 2; ++pass) {
    const int start = count(hull);
    for (int k = 0; k < count(unique_); ++k) {
      const Vec2d &q = unique_[pass == 0 ? k : count(unique_) - 1 - k];
      while (count(hull) >= start + 2 && turn_of(hull[count(hull) - 2], hull.back(), q) <= 1e-12) {
        hull.pop_back();
      }
      hull.push_back(q);
    }
    hull.pop_back(); // each chain's last point starts the other
  }
  if (count(hull) < 3) {
    // A segment or a point: no area to stand inside.
    return;
  }
  polygon_ = true;
  for (int k = 0; k < count(hull); ++k) {
    const Vec2d &a = hull[k];
    const Vec2d &b = hull[(k + 1) % count(hull)];
    const Vec2d e = b - a;
    const double edge_cm = length(e);
    if (edge_cm < 1e-9) {
      continue;
    }
    // The left normal points inside a counter-clockwise hull.
    edge_from_.push_back(a);
    edge_normal_.push_back(Vec2d(-e.y() / edge_cm, e.x() / edge_cm));
  }
}

double SupportHull::margin(const Vec2d &p) const {
  if (count(unique_) == 0) {
    return std::numeric_limits<double>::lowest();
  }
  if (!polygon_) {
    if (count(unique_) == 1) {
      return -length(p - unique_[0]);
    }
    return -segment_distance(unique_[0], unique_.back(), p);
  }
  double margin = std::numeric_limits<double>::max();
  for (int k = 0; k < count(edge_from_); ++k) {
    margin = min(margin, dot(p - edge_from_[k], edge_normal_[k]));
  }
  return margin;
}

double hull_margin(std::span<const Vec2d> points, const Vec2d &p) {
  return SupportHull(points).margin(p);
}

double zmp_shift_cm(double height_cm, double accel_cm_s2) {
  return height_cm * accel_cm_s2 / kGravityCmS2;
}

double dynamic_margin(std::span<const Vec2d> points, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration) {
  return dynamic_margin(SupportHull(points), com_xy, height_cm, heading, acceleration,
                        deceleration);
}

double dynamic_margin(const SupportHull &hull, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration) {
  const Vec2d h = unit(heading);
  const double speeding_up = hull.margin(com_xy - h * zmp_shift_cm(height_cm, acceleration));
  const double braking = hull.margin(com_xy + h * zmp_shift_cm(height_cm, deceleration));
  return min(speeding_up, braking);
}

} // namespace rammp::stability
