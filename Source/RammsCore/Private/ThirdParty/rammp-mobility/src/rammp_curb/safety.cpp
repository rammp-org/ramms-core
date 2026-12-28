#include "rammp_curb/safety.hpp"

#include <limits>
#include <span>

#include "rammp_math/math.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/small_vector.hpp"

namespace rammp::curb {
namespace {
/**
 * The upward normal of the plane a chassis at this pitch and roll (deg) lies in: it rises
 * tan(pitch) along its heading and tan(roll) across it (the frame inclination_deg measures).
 */
Vec3d attitude_normal(const Vec2d &deg) {
  const double tp = tan(deg_to_rad(deg.x()));
  const double tr = tan(deg_to_rad(deg.y()));
  return unit(Vec3d(-tp, -tr, 1.0));
}
} // namespace

double attitude_error_deg(const Vec2d &measured_deg, const Vec2d &planned_deg) {
  const Vec3d a = attitude_normal(measured_deg);
  const Vec3d b = attitude_normal(planned_deg);
  return rad_to_deg(atan2(length(cross(a, b)), dot(a, b)));
}

TerrainCheck check_terrain(const Terrain &terrain, std::span<const TerrainProbe> probes,
                           const Vec2d &bias_cm) {
  TerrainCheck out;
  SmallVector<double, 32> off[2];
  const double far_end = terrain.far_depth_cm > 0.0f ? terrain.far_depth_cm - kTerrainFaceBandCm
                                                     : std::numeric_limits<double>::max();
  for (const TerrainProbe &p : probes) {
    const double d = terrain.distance_past_edge(p.xy);
    if (abs(d) < kTerrainFaceBandCm || d > far_end) {
      continue;
    }
    const int plane = d >= 0.0 ? 1 : 0;
    const double surface = (plane == 1 ? terrain.far_side : terrain.near_side).height_at(p.xy) +
                           (plane == 1 ? bias_cm.y() : bias_cm.x());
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
    if (out.worst_leg == kNone || abs(e) > abs(out.worst_cm)) {
      out.worst_cm = e;
      out.worst_leg = p.leg;
      out.worst_ahead_cm = p.ahead_cm;
      out.worst_plane = plane;
    }
  }
  for (int plane = 0; plane < 2; ++plane) {
    out.probes[plane] = count(off[plane]);
    if (count(off[plane]) > 0) {
      sort(off[plane]);
      const int n = count(off[plane]);
      out.median_cm[plane] =
          n % 2 == 1 ? off[plane][n / 2] : 0.5 * (off[plane][n / 2 - 1] + off[plane][n / 2]);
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
    if (p.leg == leg && p.hit && abs(p.ahead_cm) < 1e-6 &&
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
  double gap = std::numeric_limits<double>::max();
  for (const TerrainProbe &p : probes) {
    if (p.leg != leg || !p.hit) {
      continue;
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

} // namespace rammp::curb
