#pragma once

#include <span>

#include "rammp_math/math.hpp"
#include "rammp_terrain/terrain.hpp"

/**
 * The ground as it is traced on the way, against the terrain the robot was to cross: whether it is
 * where it was said to be (check_terrain), whether a wheel stands on something lying there
 * (is_on_bump), and how near a lifted wheel's rim comes to it (rim_gap).
 */
namespace rammp::monitor {

using terrain::Terrain;

/**
 * What the traces and the plane fits are good to (cm): a difference
 * within this of a limit is not past it.
 */
constexpr double kTerrainToleranceCm = 0.1;
/**
 * A probe within this (cm, across the edge) of the edge line is on
 * neither surface: the face, the lip, a face that leans.
 */
constexpr double kTerrainFaceBandCm = 4.0;
/**
 * The traces see a surface, or something that lies on it, off its plane
 * from this far (cm) on.
 */
constexpr double kTerrainSeenCm = 0.5;
/**
 * Where to trace, along the heading from each wheel's centre (cm): behind it (a descent's lip),
 * under it, and ahead -- the furthest far enough that a robot rolling at a crossing's speeds can
 * stop short of the edge once the probe has seen past the face band.
 */
constexpr double kProbeAheadCm[] = {-5.0, 0.0, 5.0, 10.0, 20.0, 30.0};
constexpr int kNumProbes = count(kProbeAheadCm);

/**
 * One trace of the ground, straight down: leg's, ahead_cm along the heading from its wheel's
 * centre, at xy (world); the height it hit (world), or none (hit false: nothing within the traced
 * span).
 */
struct TerrainProbe {
  int leg = kNone;
  double ahead_cm = 0.0;
  Vec2d xy = Vec2d{};
  double z = 0.0;
  bool hit = false;
  /**
   * The span traced (world z): from above to below. With nothing hit in it, the ground is lower
   * than that; so a span that is none (above not over below) is no number.
   */
  double above_z = 0.0;
  double below_z = 0.0;
};

/** What the probes made of the terrain. */
struct TerrainCheck {
  /** Some probe had a surface to be on, or was no number: the worst below is one's. */
  bool any = false;
  /**
   * The probe furthest off the surface it lies on (cm; positive above it), the leg it was given and
   * how far ahead of it, and the surface (0 near, 1 far). A probe that hit nothing where its
   * surface lies inside the traced span is a drop: off by the span below its surface. One with
   * something in it that is no number is as far off as can be: the lowest double.
   */
  double worst_cm = 0.0;
  int worst_leg = kNone;
  double worst_ahead_cm = 0.0;
  int worst_plane = 0;
  /** Per surface (0 near, 1 far): the probes on it, all numbers, and their median off it (cm). */
  int probes[2] = {0, 0};
  double median_cm[2] = {0.0, 0.0};
};

/**
 * The terrain as it is traced: each probe on the surface it lies over -- the near plane short of
 * the edge, the far one past it, none within kTerrainFaceBandCm of the edge line or past the far
 * surface's depth (far_depth_cm less the band: a second edge) -- against that plane plus its bias
 * (bias_cm: X near, Y far).
 */
TerrainCheck check_terrain(const Terrain &terrain, std::span<const TerrainProbe> probes,
                           const Vec2d &bias_cm);

/**
 * The probes on a surface, at least, for one of them to say that a wheel
 * stands on something that the surface is not.
 */
constexpr int kMinProbesForBump = 4;
/**
 * Whether the probe under a wheel that stands on a surface (0 near, 1 far) finds it on something:
 * the ground there more than kTerrainSeenCm above what the probes make of the rest of the surface
 * (check_terrain of the same probes, with no bias). A height that is no number is nothing here.
 */
bool is_on_bump(int leg, int plane, const Terrain &terrain, std::span<const TerrainProbe> probes,
                const TerrainCheck &check);

/**
 * A lifted wheel's rim over the terrain the probes found under it (cm; negative into it): its
 * centre at centre_world, radius radius_cm, rolling along roll_direction (world xy, unit) on a
 * tread tyre_width_cm wide; each probe of its own (leg) within the tread and a radius along its
 * rolling direction counts, the rim sqrt(R^2 - u^2) under the centre there. The largest double when
 * no probe lies under it; the lowest, as far into it as can be, when the wheel, or a probe of its
 * own that hit something, is no number. (So a probe that was given to no leg says nothing here, nor
 * does one beside a tread of no width: tyre_width_cm is the tyre's.)
 */
double rim_gap(int leg, const Vec3d &centre_world, double radius_cm, const Vec2d &roll_direction,
               double tyre_width_cm, std::span<const TerrainProbe> probes);

} // namespace rammp::monitor
