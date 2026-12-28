#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rammp_curb/terrain.hpp"
#include "rammp_math/math.hpp"

/**
 * The per-wheel gait's plan of a crossing, as plain data, whichever planner made it (CurbPlanner;
 * what it has to be for the executor to follow it, check_plan): what each
 * wheel does and where, and the robot's planned state every sample (1 cm) of chassis travel.
 *
 * Progress is the chassis origin's travel S (cm) along the heading the crossing holds, from where
 * the plan was made. Each wheel crosses the edge on its own: it lifts off before its keep-off
 * window (the stretch of its distance past the edge where a loaded wheel must not be), is clear of
 * the terrain over it, may land once past it, touches down and takes load. Every sample says which
 * wheels are off the ground then, where the chassis is (its origin's world height and its
 * attitude), where the centre wheels stand fore/aft, how fast it drives, and how far inside the
 * wheels on the ground the robot stands.
 */
namespace rammp::curb {

/**
 * How a crossing was planned: level all the way; tilted where the legs cannot span the terrain
 * level; level with a stop where it cannot keep rolling; or not at all.
 */
enum class PlanClass : std::uint8_t {
  LEVEL,
  TILT,
  PLANNED_STOP,
  REFUSED,
};

/**
 * The planner's stage a plan came from, in the order the planner tries them, the best last:
 * refused, level with planned stops (or a tilt and stops), tilted, level once slowed where it
 * failed at its own speeds, level at its own speeds. Of two plans of one crossing the later stage
 * ranks first (rammp::curb::is_better_plan).
 */
enum class PlanStage : std::uint8_t {
  REFUSED,
  STOPS,
  TILT,
  LEVEL_SLOWED,
  LEVEL,
};

/**
 * One wheel's crossing. Distances are its centre's distance past the
 * edge (cm, along the edge normal); S the chassis travel (cm).
 */
struct WheelPlan {
  /** Its leg, in the controller's Legs order. */
  int leg = kNone;
  /**
   * Its keep-off window: no loaded wheel between DUp and DDown. Climbing
   * [-face_margin - Eps, landing_overlap + Lambda], descending
   * [-edge_margin - Lambda, drop_clearance + Eps]: Lambda = (w_t / 2)
   * |a . n| and Eps = R |f . n| + Lambda from its own rolling direction f
   * and axle a against the edge normal n.
   */
  double d_up = 0.0;
  double d_down = 0.0;
  double eps = 0.0;
  double lambda = 0.0;
  /** The surface it starts on and the one it lands on: 0 near, 1 far. */
  int from_plane = 0;
  int to_plane = 1;
  /**
   * How long before reaching its window its lift must begin (s): the leg's rise (trapezoid at
   * leg_speed and leg_acceleration, then its servo lag) kept over the clearance profile; how long
   * it takes to set down once past it, and to take load (s).
   */
  double t_lift = 0.0;
  double t_plant = 0.0;
  double t_load = 0.0;
  /**
   * Its lift eased (lift_ease_seconds): begun TEase s earlier than it need be, where the robot
   * stands with it up, its leg rising at lift_speed (cm/s; 0: the tuning's leg_speed) so that it is
   * clear by its window all the same. s_lift_start and TLift include the easing; t_lift_min is the
   * lead with the leg rising as fast as it can.
   */
  double t_ease = 0.0;
  double lift_speed = 0.0;
  double t_lift_min = 0.0;
  /**
   * Where (S, cm) it begins to lift, reaches its window (must be clear), leaves it (may land),
   * touches down, and has taken load. Off the ground from s_lift_start to SLoaded.
   */
  double s_lift_start = 0.0;
  double s_clear = 0.0;
  double s_land = 0.0;
  double s_down = 0.0;
  double s_loaded = 0.0;
  /**
   * The wheels whose landing its lift waits on: lifting it before they have taken load would leave
   * a set off the ground the robot does not stand on (bit per leg).
   */
  std::uint32_t must_be_down_mask = 0;
  /**
   * Of must_be_down_mask, the wheels touched down (on their surface, not yet loaded) is enough for:
   * a rear corner's side's centre wheel with Curb.RearLiftAtCentreTouchdown (bit per leg).
   */
  std::uint32_t touch_suffices_mask = 0;
  /** Held off the ground from the start (the stance the robot drove up in) rather than lifted. */
  bool held_from_start = false;
};

/** The plan at one sample of chassis travel. */
struct ScheduleSample {
  double s = 0.0;
  /** Planned drive speed (cm/s). */
  double v = 0.0;
  /**
   * The speed the lifts, the landings and every rate were timed at (cm/s): v, or less where the
   * seat shifts forward and the executor slows the base by the seat's speed
   * (ModelSeat::fore_slow_down_cm_s).
   */
  double v_drive = 0.0;
  /** The chassis origin's world height (cm). */
  double b = 0.0;
  /** The base's planned attitude (deg): pitch nose up, roll +Y side up. */
  double pitch_deg = 0.0;
  double roll_deg = 0.0;
  /** Each centre 5-bar's fore/aft (cm, chassis frame), in Legs order of the 5-bar legs. */
  double x[2] = {0.0, 0.0};
  /**
   * The seat's pivot fore/aft (cm, chassis frame) the pose was planned
   * with (its zero pose on a robot without a seat).
   */
  double seat_x = 0.0;
  /** Off the ground (bit per leg). */
  std::uint32_t airborne_mask = 0;
  /** The dynamic stability margin (cm) at the planned pose. */
  double margin = 0.0;
  /** The chassis heights (world, cm) every leg, the belly and the margin allow here. */
  double b_lo = 0.0;
  double b_hi = 0.0;
  /**
   * Within the level-in (the robot still in its drive stance or on its
   * way from it): not checked as a planned pose.
   */
  bool approach = false;
  /**
   * A planned stop: the robot is brought to rest here, and rests while the centre wheels and the
   * chassis move to the next sample's fore/aft and height (within center_shift_speed and
   * base_height_speed) -- for dwell_seconds.
   */
  bool stop = false;
  double dwell_seconds = 0.0;
};

/** A whole crossing's plan. */
struct CurbSchedule {
  PlanClass plan_class = PlanClass::REFUSED;
  /** Where the plan was made from: the chassis origin (world xy) at S = 0 and the heading held. */
  Vec2d origin = Vec2d{};
  Vec2d heading = Vec2d(1.0, 0.0);
  Terrain terrain;
  /** One per leg, in Legs order. */
  std::vector<WheelPlan> wheels;
  /** Every sample_cm of S from 0. */
  std::vector<ScheduleSample> samples;
  double sample_cm = 1.0;
  /**
   * The samples' seat_x is the seat as it follows each instant's choice, no faster than it shifts
   * at the planned speed, and the plan was verified (and slowed) with it there (Planner::plan_seat)
   * -- rather than each instant's own choice.
   */
  bool seat_planned = false;
  /**
   * Where the seat goes once the crossing is over: the last instant's own choice (with seat_planned
   * the samples' seat may still be on its way there at the last one).
   */
  double seat_end_x = 0.0;
  /** The least planned speed once the robot has risen from rest (cm/s), planned stops left out. */
  double v_floor = 0.0;
  /**
   * Its centre wheels held on the ground while the rear corners cross (Curb.CentreGroundHoldCm):
   * of two plans otherwise alike, the held one is kept where its floor is near the other's.
   */
  bool centres_held = false;
  /**
   * Its centre wheels' paths from the search over them (not a knot set): with Curb.CentreSearchWalk
   * they walk nowhere before the level-in begins, and the level-in walks them to where it is done.
   */
  bool centres_searched = false;
  /**
   * Planned with Curb.RearLiftAtCentreTouchdown: a centre wheel touched down, not yet loaded (a
   * sample from its SDown to its SLoaded by half a sample), counts as carrying while its side's
   * rear corner is up (carry_touching_centres; carried_at).
   */
  bool touch_carries = false;
  /**
   * The centre wheels of airborne_at that count as carrying at travel s
   * (touch_carries; bit per leg).
   */
  std::uint32_t carried_at(double s, std::uint32_t airborne_at) const {
    std::uint32_t carry = 0;
    for (int j = 0; touch_carries && j < count(wheels); ++j) {
      const double at = s - 0.5 * sample_cm;
      carry |= ((airborne_at >> j) & 1u) && at >= wheels[j].s_down && at < wheels[j].s_loaded
                   ? 1u << j
                   : 0u;
    }
    return carry;
  }
  /**
   * The largest planned inclination of the base from level (deg; its total tilt,
   * rammp::curb::inclination_deg), and the largest planned pitch and roll (each signed as planned).
   */
  double planned_max_tilt_deg = 0.0;
  Vec2d planned_tilt_deg = Vec2d{};
  /** The stretch of S the planned tilt is held over (cm; empty when none). */
  Vec2d tilt_range_cm = Vec2d{};
  int planned_stops = 0;
  /** The least dynamic margin over the planned poses (cm). */
  double min_margin = 0.0;
  /** The narrowest stretch of chassis heights the plan passes through (cm). */
  double narrowest_corridor_cm = 0.0;
  /** From the first wheel's lift to the last wheel's load, as planned (s). */
  double planned_crossing_seconds = 0.0;
  /**
   * The drive stance's stability margin when planning (cm): braking and speeding up from where it
   * stands (the dynamic margin). Under min_stability_margin the robot levels in standing still
   * before it moves (level_in_at_rest, level_from_s 0), or at once as it drives off or rolls on
   * (level_in_at_once), or at once holding the speed it rolls at until it is level
   * (hold_speed_through_level_in).
   */
  double approach_margin_cm = 0.0;
  bool level_in_at_rest = false;
  bool level_in_at_once = false;
  bool hold_speed_through_level_in = false;
  /**
   * The level-in's least margin by a straight move from the drive stance
   * to the first level pose (cm; reported).
   */
  double level_in_margin_cm = 0.0;
  /**
   * Where the level-in ends (S, cm): the robot planned level from there;
   * and how long it takes (s).
   */
  double level_from_s = 0.0;
  double level_in_seconds = 0.0;
  /**
   * Where the level-in begins (S, cm): level_in_seconds before level_from_s at the planned speed,
   * or 0 where it begins as the crossing does (a stance under min_stability_margin, or a near
   * surface sloping more than kEarlyLevelInSlopeDeg). And the latest it may end (S, cm): 30 cm
   * (across the edge) short of the first wheel's window.
   */
  double level_in_from_s = 0.0;
  double level_in_latest_s = 0.0;
  /** One line per event in S order, then a summary. */
  std::vector<std::string> lines;
  /** What it planned, or why it refused. */
  std::string summary;
  /** The planner it is from (CurbPlanner::name). */
  std::string planner;
  /** How long the plan took (ms, wall time). */
  double plan_ms = 0.0;
  /**
   * The planner's stage it came from (Refused for a refusal), and its work (instants of the robot
   * model evaluated: the same for the same input, unlike its time).
   */
  PlanStage stage = PlanStage::REFUSED;
  std::int64_t plan_work = 0;
  /**
   * The height (cm) its seat's pivot was planned at and the fore/aft reach there (PlannerInput:
   * Model.seat's, or seat_fallback's); and whether that is the fallback: no crossing planned at
   * Model.seat's height, which seat_fallback_why says (that height, not whose), from a plan that
   * took seat_first_plan_ms.
   */
  double seat_height_cm = 0.0;
  Vec2d seat_x_range = Vec2d(1.0, 0.0);
  bool seat_fallback = false;
  std::string seat_fallback_why;
  double seat_first_plan_ms = 0.0;

  bool is_valid() const { return plan_class != PlanClass::REFUSED; }

  /** The sample at s, clamped to the plan. */
  const ScheduleSample *sample_at(double s) const {
    if (count(samples) == 0) {
      return nullptr;
    }
    const int i = clamp(round_to_int(s / sample_cm), 0, count(samples) - 1);
    return &samples[i];
  }
};

/** "level", "tilt", "planned stop" or "refused". */
inline const char *plan_class_name(PlanClass plan_class) {
  switch (plan_class) {
  case PlanClass::LEVEL:
    return "level";
  case PlanClass::TILT:
    return "tilt";
  case PlanClass::PLANNED_STOP:
    return "planned stop";
  default:
    return "refused";
  }
}

} // namespace rammp::curb
