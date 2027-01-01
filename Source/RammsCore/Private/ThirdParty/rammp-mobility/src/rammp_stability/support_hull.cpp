#include "rammp_stability/support_hull.hpp"

#include <limits>
#include <span>

#include "rammp_math/math.hpp"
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
  // Andrew's monotone chain, counter-clockwise, collinear points dropped. (Written for the few
  // contacts of a robot, of which a plan asks a hundred thousand times: every list is as long as it
  // can come to from the start, and none grows.)
  const int given = count(points);
  if (given == 0) {
    return;
  }
  unique_.resize(given);
  Vec2d *const sorted = unique_.data();
  for (int k = 0; k < given; ++k) {
    const Vec2d q = points[k];
    int at = k;
    for (; at > 0; --at) {
      const Vec2d &before = sorted[at - 1];
      if (!(q.x() < before.x() || (q.x() == before.x() && q.y() < before.y()))) {
        break;
      }
      sorted[at] = before;
    }
    sorted[at] = q;
  }
  int n = 1;
  for (int k = 1; k < given; ++k) {
    if ((sorted[k] - sorted[n - 1]).magnitude_squared() > 1e-12) {
      sorted[n++] = sorted[k];
    }
  }
  unique_.resize(n);
  // (Never more than every point twice, with the one a chain has yet to drop.)
  SmallVector<Vec2d, 34> chain;
  chain.resize(2 * n + 2);
  Vec2d *const hull = chain.data();
  int size = 0;
  for (int pass = 0; pass < 2; ++pass) {
    const int start = size;
    for (int k = 0; k < n; ++k) {
      const Vec2d &q = sorted[pass == 0 ? k : n - 1 - k];
      while (size >= start + 2 && turn_of(hull[size - 2], hull[size - 1], q) <= 1e-12) {
        --size;
      }
      hull[size++] = q;
    }
    --size; // each chain's last point starts the other
  }
  if (size < 3) {
    // A segment or a point: no area to stand inside.
    return;
  }
  polygon_ = true;
  hull[size] = hull[0];
  edge_from_.resize(size);
  edge_normal_.resize(size);
  int edges = 0;
  for (int k = 0; k < size; ++k) {
    const Vec2d e = hull[k + 1] - hull[k];
    const double edge_cm = length(e);
    if (edge_cm < 1e-9) {
      continue;
    }
    // The left normal points inside a counter-clockwise hull.
    edge_from_[edges] = hull[k];
    edge_normal_[edges] = Vec2d(-e.y() / edge_cm, e.x() / edge_cm);
    ++edges;
  }
  edge_from_.resize(edges);
  edge_normal_.resize(edges);
}

double SupportHull::margin_beside(const Vec2d &p) const {
  if (count(unique_) == 0) {
    return std::numeric_limits<double>::lowest();
  }
  if (count(unique_) == 1) {
    return -length(p - unique_[0]);
  }
  return -segment_distance(unique_[0], unique_.back(), p);
}

double hull_margin(std::span<const Vec2d> points, const Vec2d &p) {
  return SupportHull(points).margin(p);
}

double dynamic_margin(std::span<const Vec2d> points, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration) {
  return dynamic_margin(SupportHull(points), com_xy, height_cm, heading, acceleration,
                        deceleration);
}

double dynamic_margin(const SupportHull &hull, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration) {
  return dynamic_margin_along(hull, com_xy, height_cm, unit(heading), acceleration, deceleration);
}

} // namespace rammp::stability
