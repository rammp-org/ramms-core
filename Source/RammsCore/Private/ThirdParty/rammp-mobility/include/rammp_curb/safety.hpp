#pragma once

#include <cstdint>
#include <span>

#include "rammp_curb/terrain.hpp"
#include "rammp_math/math.hpp"

/**
 * The per-wheel crossing's runtime checks, as plain C++ fed made-up numbers so that each can be
 * tested on its own: what the executor (rammp::curb:: Executor) watches every tick once a crossing
 * runs, and the thresholds it holds them to.
 *
 *  - the terrain monitor: traces ahead of and under every wheel against the
 *    planes the crossing was planned on (check_terrain);
 *  - the base against its planned attitude, as an inclination
 *    (attitude_error_deg);
 *  - a lifted wheel's rim against the terrain the traces find under it
 *    (rim_gap);
 *  - and the time a condition has held (Persist), which every "for so long"
 *    check counts with.
 *
 * Layering: speed caps first (slow down), holds second (brake and wait),
 * faults third (stop and hold), and refusals before starting.
 */
namespace rammp::curb {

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
 * A probe further than this (cm) off its surface, for this long (s), is
 * terrain not as detected (with terrain_mismatch_cm).
 */
constexpr double kTerrainMismatchSeconds = 0.05;
/**
 * A surface the traces find this far (cm) off its plane, before any wheel
 * has begun to cross, is re-fitted and the crossing re-planned on it.
 */
constexpr double kReplanTerrainCm = 1.0;
/**
 * A surface the traces find at least this far (cm) off its plane is taken
 * up by its bias while too few wheels stand on it to say.
 */
constexpr double kTerrainSeenCm = 0.5;
/**
 * The probes along the heading from each wheel's centre (cm): behind it (a descent's lip), under
 * it, and ahead -- the furthest far enough that a robot rolling at a crossing's speeds can stop
 * short of a wheel's window once the probe has seen past the face band.
 */
constexpr double kProbeAheadCm[] = {-5.0, 0.0, 5.0, 10.0, 20.0, 30.0};
constexpr int kNumProbes = count(kProbeAheadCm);

/**
 * Half attitude_fault_deg off the planned attitude for this long (s) slows the crossing to
 * kAttitudeSlowShare of the plan's speed; the whole of it for kAttitudeFaultSeconds faults.
 */
constexpr double kAttitudeSlowSeconds = 0.1;
constexpr double kAttitudeSlowShare = 0.5;
constexpr double kAttitudeFaultSeconds = 0.25;

/**
 * The measured margin under min_live_stability_margin_cm holds the crossing (braked at this share
 * of Deceleration); back over it by kMarginReleaseCm, it goes on. Under kMarginFaultCm for
 * kMarginFaultSeconds it faults.
 */
constexpr double kMarginHoldDecelShare = 0.5;
constexpr double kMarginReleaseCm = 0.25;
constexpr double kMarginFaultCm = 0.5;
constexpr double kMarginFaultSeconds = 0.1;

/**
 * A lifted wheel's rim this near (cm) the terrain the traces find under it, inside its keep-off
 * window, stops the robot (a speed cap of 0); still there after kSwingFaultSeconds, it faults.
 */
constexpr double kSwingFaultCm = 0.5;
constexpr double kSwingFaultSeconds = 0.5;

/**
 * A landing wheel stopped above its surface by more than
 * landing_tolerance_cm for this long (s) faults.
 */
constexpr double kTouchdownFaultSeconds = 0.1;

/**
 * A landing wheel pressing on the ground (PressWatch): over kPressWindowSeconds its leg went down
 * at least kPressLegCm (chassis frame) while the wheel itself moved no more than kPressWheelCm
 * (world).
 */
constexpr double kPressWindowSeconds = 0.3;
constexpr double kPressLegCm = 0.4;
constexpr double kPressWheelCm = 0.15;

/** A leg this far (cm) from where its servo lag model has it, for this long (s), faults. */
constexpr double kLegErrorFaultCm = 3.0;
constexpr double kLegErrorFaultSeconds = 1.0;

/**
 * An action -- a climb's lift up to clear, a landing's plant down to the surface, the level-in --
 * taking longer than kActionTimeoutFactor times what the plan gave it, plus
 * kActionTimeoutExtraSeconds, faults; one taking kLateActionSeconds longer than planned is logged
 * late.
 */
constexpr double kActionTimeoutFactor = 3.0;
constexpr double kActionTimeoutExtraSeconds = 1.0;
constexpr double kLateActionSeconds = 0.3;

/**
 * This long (s) with something not measured (no number, or one no robot has), the crossing faults:
 * a reading or two lost is ridden out, a sensor that has gone is not. Of the time since when all
 * was measured, this share is taken off again: nor is one that keeps losing them. And the most
 * (cm/s) a robot is taken to go.
 */
constexpr double kUnmeasuredSeconds = 0.1;
constexpr double kUnmeasuredRecovery = 0.1;
constexpr double kMostSpeedCmS = 1000.0;

/**
 * Re-plan triggers before any wheel has begun to cross: the heading turned this far (deg) from the
 * plan's, or a wheel's window this far (cm, of chassis travel) from where the plan has it. After
 * the crossing has begun a re-plan is not possible: the heading turned that far faults, the window
 * is logged (every trigger is on measured distances).
 */
constexpr double kReplanYawDeg = 4.0;
constexpr double kReplanWindowCm = 3.0;
/** Re-plan triggers fire at most once in this much travel (cm). */
constexpr double kReplanEveryCm = 10.0;

/**
 * How long (s) a condition has held: Tick adds Dt while it holds and
 * starts again from 0 when it does not; true once it has held Need.
 */
struct Persist {
  double seconds = 0.0;

  bool tick(bool holds, double dt, double need) {
    seconds = holds ? seconds + max(0.0, dt) : 0.0;
    return holds && seconds >= need;
  }
  void reset() { seconds = 0.0; }
};

/**
 * A landing wheel on the ground with its leg still going down: the leg lifting the robot rather
 * than lowering the wheel. A leg that meets the ground at speed stalls, which the touchdown sees;
 * one creeping down (at its reach, the chassis coming down to it) can lift the robot off its other
 * wheels instead, slowly enough never to stall. Tick takes the wheel's height (world) and its leg's
 * (chassis frame, cm), both measured; true at the end of a kPressWindowSeconds window over which
 * the leg went down kPressLegCm or more and the wheel moved kPressWheelCm or less. A window in
 * which the wheel moves more starts again from there.
 */
struct PressWatch {
  double seconds = -1.0;
  double wheel_z0 = 0.0;
  double leg_z0 = 0.0;

  bool tick(double wheel_z, double leg_z, double dt) {
    if (seconds < 0.0 || abs(wheel_z - wheel_z0) > kPressWheelCm) {
      seconds = 0.0;
      wheel_z0 = wheel_z;
      leg_z0 = leg_z;
      return false;
    }
    seconds += max(0.0, dt);
    if (seconds < kPressWindowSeconds) {
      return false;
    }
    const bool pressing = leg_z0 - leg_z >= kPressLegCm;
    seconds = 0.0;
    wheel_z0 = wheel_z;
    leg_z0 = leg_z;
    return pressing;
  }
  void reset() { seconds = -1.0; }
};

/**
 * What the live margin's watch says: carry on, hold (no wheel lifts, the
 * robot braked to rest), or fault.
 */
enum class MarginVerdict : std::uint8_t {
  OK,
  HOLD,
  FAULT,
};

/**
 * The measured stability margin, watched: under min_live_cm it holds, until it is kMarginReleaseCm
 * back over it; under kMarginFaultCm for kMarginFaultSeconds it faults.
 */
struct MarginWatch {
  bool hold = false;
  Persist low;

  MarginVerdict tick(double margin_cm, double min_live_cm, double dt) {
    if (low.tick(margin_cm < kMarginFaultCm, dt, kMarginFaultSeconds)) {
      return MarginVerdict::FAULT;
    }
    if (!hold && margin_cm < min_live_cm) {
      hold = true;
    } else if (hold && margin_cm > min_live_cm + kMarginReleaseCm) {
      hold = false;
    }
    return hold ? MarginVerdict::HOLD : MarginVerdict::OK;
  }
  void reset() { *this = MarginWatch(); }
};

/**
 * How far (deg) the base's attitude is from a planned one, as an inclination: the angle between the
 * two planes the chassis would lie in (pitch, roll each the elevation of its forward and +Y axes,
 * as inclination_deg takes them) -- the measured inclination from level when the plan is level.
 */
double attitude_error_deg(const Vec2d &measured_deg, const Vec2d &planned_deg);

/**
 * One trace of the terrain the crossing makes: leg Leg's, ahead_cm along the heading from its
 * wheel's centre, at XY (world); the height it hit (world), or none (hit false: nothing within the
 * traced span).
 */
struct TerrainProbe {
  int leg = kNone;
  double ahead_cm = 0.0;
  Vec2d xy = Vec2d{};
  double z = 0.0;
  bool hit = false;
  /** The span traced (world z): from above to below. */
  double above_z = 0.0;
  double below_z = 0.0;
};

/** What the probes made of the terrain this tick. */
struct TerrainCheck {
  /**
   * The probe furthest off the surface it lies on (cm; positive above it), its wheel and how far
   * ahead of it, and the surface (0 near, 1 far); worst_leg kNone with no probe on either surface.
   * A probe that hit nothing where its surface lies inside the traced span is a drop: off by the
   * span below its surface.
   */
  double worst_cm = 0.0;
  int worst_leg = kNone;
  double worst_ahead_cm = 0.0;
  int worst_plane = 0;
  /** Per surface (0 near, 1 far): the probes on it, and their median distance off it (cm). */
  int probes[2] = {0, 0};
  double median_cm[2] = {0.0, 0.0};
};

/**
 * The terrain monitor's look: each probe on the surface it lies over -- the near plane short of the
 * edge, the far one past it, none within kTerrainFaceBandCm of the edge line or past the far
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
 * (check_terrain of the same probes, with no bias).
 */
bool is_on_bump(int leg, int plane, const Terrain &terrain, std::span<const TerrainProbe> probes,
                const TerrainCheck &check);

/**
 * A lifted wheel's rim over the terrain the probes found under it (cm; negative into it): its
 * centre at centre_world, radius radius_cm, rolling along roll_direction (world xy, unit) on a
 * tread tyre_width_cm wide; each probe of its own (leg) within the tread and a radius along its
 * rolling direction counts, the rim sqrt(R^2 - u^2) under the centre there. The largest double when
 * no probe lies under it.
 */
double rim_gap(int leg, const Vec3d &centre_world, double radius_cm, const Vec2d &roll_direction,
               double tyre_width_cm, std::span<const TerrainProbe> probes);

} // namespace rammp::curb
