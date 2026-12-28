#pragma once

#include <limits>
#include <string>
#include <vector>

#include "rammp_curb/planner.hpp"
#include "rammp_curb/schedule.hpp"
#include "rammp_math/math.hpp"

/**
 * A kinematic dry run of a per-wheel plan, as plain C++ for the automation tests: the robot follows
 * the schedule open loop, with no physics. Progress integrates the planned speed under Acceleration
 * and Deceleration, braking onto each planned stop and resting there while the centre wheels and
 * the chassis re-pose (within center_shift_speed and base_height_speed) until the legs settle;
 * every leg's command is a trapezoid at leg_speed and leg_acceleration towards where the plan wants
 * it -- a support leg on the plane under its wheel a servo lag ahead, a lifted one over its
 * clearance profile (to the most the window asks, then down as the terrain under it falls away,
 * then onto the far surface), each 5-bar walking to the planned fore/aft -- with the base at the
 * planned height and attitude (pitch and roll: a tilted plan's legs reach for their surfaces from
 * the tilted base), and the leg follows its command with the servo lag.
 *
 * What it checks every tick, from the end of the level-in on: a lifted wheel inside its window
 * stays above the terrain (its rim over the analytic planes); no wheel the plan has on the ground
 * is inside its keep-off window; no set off the ground is one a six-wheeled robot cannot stand
 * without (a same-side corner and centre, both fronts and a centre, a centre and both rears); the
 * robot stands at least a margin inside the wheels on the ground as they lag, its base at the
 * planned attitude; the base the support legs' lag would give stays within a tolerance of the
 * plan's attitude; no 5-bar is commanded outside its reach; and the speed never falls under the
 * floor once the robot has risen from rest, nor stops, but at a planned stop.
 */
namespace rammp::curb {

struct DryRunOptions {
  /** The tick (s). */
  double dt = 1.0 / 120.0;
  /** The legs lag their commands by servo_lag_seconds times this. */
  double lag_scale = 1.0;
  /** Give up after this long (s). */
  double max_seconds = 60.0;
};

struct DryRunResult {
  /** It reached the plan's end. */
  bool completed = false;
  double seconds = 0.0;
  /**
   * The least commanded speed once risen from rest (cm/s), and the stops (2 cm/s or less for 0.2 s
   * or more) after first motion -- both away from the planned stops (the slowing into one and the
   * rise out of it); the planned stops made, and how long the robot rested at them (s).
   */
  double min_speed_cm_s = 0.0;
  int stops = 0;
  int planned_stops = 0;
  double planned_dwell_seconds = 0.0;
  /** The most the base was inclined as planned (deg; its total tilt, inclination_deg). */
  double max_planned_tilt_deg = 0.0;
  /** The least gap between a lifted wheel's rim and the terrain inside its window (cm). */
  double min_swing_clearance_cm = std::numeric_limits<double>::max();
  /** The least dynamic margin of the lagging robot on its planted wheels (cm). */
  double min_margin_cm = std::numeric_limits<double>::max();
  /**
   * The largest pitch or roll (deg) the support legs' lag would give the
   * base, against the plan's.
   */
  double max_attitude_error_deg = 0.0;
  /**
   * Ticks with a wheel on the ground inside its keep-off window, a
   * forbidden set off the ground, a 5-bar commanded outside its reach.
   */
  int keep_off_violations = 0;
  int forbidden_sets = 0;
  int knee_violations = 0;
  /** The first few of them, said. */
  std::vector<std::string> notes;
};

/** Follow plan (made from In) to its end. */
DryRunResult dry_run(const PlannerInput &in, const CurbSchedule &plan,
                     const DryRunOptions &options = DryRunOptions());

} // namespace rammp::curb
