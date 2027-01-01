#include "rammp_monitor/terrain_check.hpp"

#include <algorithm>
#include <limits>
#include <span>

#include "rammp_math/math.hpp"
#include "rammp_support/small_vector.hpp"

namespace rammp::monitor {

namespace {
/** The span that a probe which hit nothing went through is one. */
bool is_span(const TerrainProbe &p) {
  return is_finite(p.above_z) && is_finite(p.below_z) && p.above_z > p.below_z;
}
} // namespace

TerrainCheck check_terrain(const Terrain &terrain, std::span<const TerrainProbe> probes,
                           const Vec2d &bias_cm) {
  TerrainCheck out;
  // (As many as every tick brings: none of it allocates.)
  SmallVector<double, 48> off[2];
  const double far_end = terrain.far_depth_cm > 0.0f ? terrain.far_depth_cm - kTerrainFaceBandCm
                                                     : std::numeric_limits<double>::max();
  const auto note = [&out](const TerrainProbe &p, int plane, double e) {
    if (!out.any || abs(e) > abs(out.worst_cm)) {
      out.any = true;
      out.worst_cm = e;
      out.worst_leg = p.leg;
      out.worst_ahead_cm = p.ahead_cm;
      out.worst_plane = plane;
    }
  };
  for (const TerrainProbe &p : probes) {
    const double d = terrain.distance_past_edge(p.xy);
    if (!is_finite(p.xy) || !is_finite(d) || !(p.hit ? is_finite(p.z) : is_span(p))) {
      note(p, 0, std::numeric_limits<double>::lowest());
      continue;
    }
    if (abs(d) < kTerrainFaceBandCm || d > far_end) {
      continue;
    }
    const int plane = d >= 0.0 ? 1 : 0;
    const double surface = (plane == 1 ? terrain.far_side : terrain.near_side).height_at(p.xy) +
                           (plane == 1 ? bias_cm.y() : bias_cm.x());
    if (!is_finite(surface)) { // (the terrain, or the bias, is no number)
      note(p, plane, std::numeric_limits<double>::lowest());
      continue;
    }
    double e = 0.0;
    if (p.hit) {
      e = p.z - surface;
    } else if (surface <= p.above_z && surface >= p.below_z) {
      // Nothing under it as far down as the trace went, where its surface
      // should have been: a drop at least that deep.
      e = p.below_z - surface;
    } else {
      continue;
    }
    off[plane].push_back(e);
    note(p, plane, e);
  }
  for (int plane = 0; plane < 2; ++plane) {
    SmallVector<double, 48> &e = off[plane];
    const int n = count(e);
    out.probes[plane] = n;
    if (n > 0) {
      // (Of all of them only the middle one's place, or the middle two's.)
      double *const middle = e.begin() + n / 2;
      std::nth_element(e.begin(), middle, e.end());
      out.median_cm[plane] =
          n % 2 == 1 ? *middle : 0.5 * (*std::max_element(e.begin(), middle) + *middle);
    }
  }
  return out;
}

bool is_on_bump(int leg, int plane, const Terrain &terrain, std::span<const TerrainProbe> probes,
                const TerrainCheck &check) {
  if (check.probes[plane] < kMinProbesForBump) {
    return false;
  }
  for (const TerrainProbe &p : probes) {
    if (p.leg == leg && p.hit && is_finite(p.z) && abs(p.ahead_cm) < 1e-6 &&
        p.z - (plane == 1 ? terrain.far_side : terrain.near_side).height_at(p.xy) >
            check.median_cm[plane] + kTerrainSeenCm) {
      return true;
    }
  }
  return false;
}

double rim_gap(int leg, const Vec3d &centre_world, double radius_cm, const Vec2d &roll_direction,
               double tyre_width_cm, std::span<const TerrainProbe> probes) {
  const Vec2d f = unit(roll_direction);
  const Vec2d a(-f.y(), f.x());
  const Vec2d c(centre_world.x(), centre_world.y());
  if (!is_finite(centre_world) || !is_finite(radius_cm) || !is_finite(roll_direction) ||
      !is_finite(tyre_width_cm)) {
    return std::numeric_limits<double>::lowest();
  }
  double gap = std::numeric_limits<double>::max();
  for (const TerrainProbe &p : probes) {
    if (p.leg != leg || !p.hit) {
      continue;
    }
    if (!is_finite(p.xy) || !is_finite(p.z)) {
      return std::numeric_limits<double>::lowest();
    }
    const double u = dot(p.xy - c, f);
    const double v = dot(p.xy - c, a);
    if (abs(u) >= radius_cm || abs(v) > 0.5 * tyre_width_cm + 1e-6) {
      continue;
    }
    const double rim = centre_world.z() - sqrt(max(0.0, radius_cm * radius_cm - u * u));
    gap = min(gap, rim - p.z);
  }
  return gap;
}

} // namespace rammp::monitor
