#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <vector>

#include "rammp_curb/planner.hpp"
#include "rammp_curb/schedule.hpp"
#include "rammp_math/math.hpp"

/**
 * What a planner of crossings (CurbPlanner) puts a plan together from, beside PlanModel: where a
 * crossing starts (each wheel's keep-off window, the level-in), how long a wheel takes to lift and
 * to land, a path through bands, and the rest of a schedule once its choices are made.
 *
 * What is left to a planner is what planners differ in: how fast, where the centre wheels stand,
 * how high and at what tilt the chassis goes, where it stops.
 */
namespace rammp::curb {

/** The slowest speed (cm/s) taken for timing between samples; a planned stop's dwell (its re-pose,
 *  at rest) is timed apart. */
constexpr double kMinTimingSpeed = 0.5;

// --- where a crossing starts -----------------------------------------------------------

/** A wheel's keep-off window (keep_off_window; WheelPlan has the same). */
struct KeepOff {
  double d_up = 0.0;
  double d_down = 0.0;
  double eps = 0.0;
  double lambda = 0.0;
};

/**
 * The level-in: from the drive stance the robot stands in to every leg on the near surface under
 * its wheel, level, at the chassis height it stands at now.
 */
struct LevelIn {
  /** Where it ends (S, cm): the plan's own poses begin there. */
  double end_s = 0.0;
  /** How long it takes (s). */
  double seconds = 0.0;
  /** Where it must end at the latest (S, cm): 30 cm short of the first window. */
  double latest_s = 0.0;
  /** Made standing still, before the robot moves. */
  bool at_rest = false;
  /** A stance under min_stability_margin (over the measured floor): it begins as the crossing does. */
  bool at_once = false;
  /**
   * Rolling in a stance with the measured floor at a steady speed only: the speed is held (no
   * braking, no speeding up) until it ends.
   */
  bool hold_speed = false;
  /** The drive stance's dynamic and static margins (cm). */
  double stance_margin = 0.0;
  double stance_static_margin = 0.0;
};

/** What every plan of a crossing starts from, worked out of its input. */
struct CrossingStart {
  /** Every leg's, in Legs order. */
  std::vector<KeepOff> windows;
  /** The 5-bar legs, -Y side first ([0]), +Y ([1]); kNone where none. */
  int centre[2] = {kNone, kNone};
  /** The rear corners, by side (bit per leg). */
  std::uint32_t rear_mask[2] = {0u, 0u};
  /** The tuning's drive speed, and the floor under it a crossing may slow to (cm/s). */
  double cruise = 35.0;
  double floor = 8.75;
  /** Samples enough for the longest crossing: past the last window, the landing and the walk home. */
  int num_samples = 0;
  LevelIn level_in;
};

/**
 * Works out where in's crossing starts, for samples sample_cm apart; m is in's own model. False,
 * and why, where there is none to plan: no terrain, a heading that does not cross the edge, a wheel
 * already at it, a stance that would tip.
 */
bool crossing_start(const PlannerInput &in, const PlanModel &m, double sample_cm,
                    CrossingStart &out, std::string &out_why);

/**
 * The most speed (cm/s) by sample, up to the level-in's end, at which it is done by there: the
 * speed rising from the entry speed at Acceleration (or braking from it at Deceleration, no sooner)
 * to a steady one, never under the floor -- a level-in that is late is a slower start, not a
 * refusal. With LevelIn::hold_speed the entry speed throughout. Empty: nothing caps it.
 */
std::vector<double> level_in_speeds(const PlannerInput &in, const CrossingStart &start,
                                    double sample_cm);

// --- how long a wheel takes ------------------------------------------------------------

/**
 * A lifted wheel's clearance profile along the travel: the world height
 * its centre needs at each sample from k0 on.
 */
struct ClearanceProfile {
  int k0 = 0;
  std::vector<double> z;

  /** The height at travel s, between its samples (sample_cm apart), clamped to them. */
  double at(double s, double sample_cm) const;
  /** The most it asks from sa to sb. */
  double max_over(double sa, double sb, double sample_cm) const;
};

/**
 * What a leg's crossing is, given the centre wheels' paths and the chassis heights: where its
 * window begins and ends, its clearance profile, and its planted and landed heights there.
 */
struct WheelMove {
  /** The first samples at which it has reached its window, and left it. */
  int k_up = 0;
  int k_down = 0;
  ClearanceProfile prof;
  double z_plant = 0.0;
  double z_land = 0.0;
  double z_top = 0.0;
  /** The profile is highest here before the landing (a descent's drop begins over the lip). */
  double s_drop_from = 0.0;
  /**
   * The leg's vertical speed (cm/s) for its lift and its landing: leg_speed, or less where its
   * crank's rate limit (PlannerLeg::max_crank_rate_rad_s) would not turn it through the move in the
   * time leg_speed would take.
   */
  double speed_up = 0.0;
  double speed_down = 0.0;
  /**
   * How far forward (cm, along the heading) of where it stood the leg has the wheel as it rises, at
   * heights evenly from z_plant to z_top: a corner's wheel goes round its pivots, and comes to its
   * window by that as well as by the robot's travel.
   */
  std::array<double, 9> forward = {};
  /** forward, its centre at height z. */
  double forward_at(double z) const;
  /** Whether it goes forward at all as it rises. */
  bool goes_forward() const;
};

/** What of a plan its wheels' moves turn on, by sample. */
struct PlanPaths {
  /** Each centre wheel's fore/aft (cm, chassis frame), -Y side first. */
  std::span<const double> x[2];
  /** The chassis origin's world height (cm). */
  std::span<const double> b;
  /** b is planned; false: only where the chassis stood as the plan began. */
  bool b_planned = false;
  double sample_cm = 1.0;
  /** How long the robot rests at it (s; ScheduleSample::dwell_seconds); none given: nowhere. */
  std::span<const double> rests = {};
};

/**
 * Leg leg's move over its window (d_up to d_down past the edge) with these paths, of one sample at
 * the least.
 */
WheelMove wheel_move(const PlannerInput &in, const PlanModel &m, int leg, double d_up,
                     double d_down, const PlanPaths &paths);

/** How the robot goes as a wheel of it lifts. */
struct LiftWay {
  /** How fast it is driven (cm/s) up to the wheel's window, and at the most over it. */
  double to_window = 0.0;
  double over_window = 0.0;
  /** How fast its chassis comes down meanwhile (cm/s): its leg has that to take up as well. */
  double sinking = 0.0;
};

/**
 * How long before the robot has it at its window (s) the wheel's lift must begin to be over its
 * clearance profile from wherever it comes to the window on, its leg rising at speed (cm/s): its
 * trapezoid, the servo's lag, how far forward its leg takes it as it rises (WheelMove::forward),
 * and a settle.
 */
double lift_lead_seconds(const WheelMove &g, const LiftWay &way, double speed, const Tuning &t,
                         double sample_cm);

/**
 * The way of a lift begun seconds before its window, with the speeds v (cm/s, by sample) and the
 * chassis heights b (cm; none: not planned yet), driven at over_window at the most over it: such
 * that the wheel is nowhere nearer its window, nor the chassis higher over where it stands there,
 * than they are by that.
 */
LiftWay lift_way(const WheelMove &g, std::span<const double> v, std::span<const double> b,
                 double seconds, double over_window, double sample_cm);

/** The most (cm) a leg on its way up may hold the chassis up as that comes down on it. */
inline constexpr double kMostPropCm = 4.5;

/** What a wheel's way up comes to (rising). */
struct Rising {
  /**
   * The least height (cm) of its rim over the terrain from where it comes into its window (d_up past
   * the edge) until it is at the height it is carried at: under 0 it meets the edge.
   */
  double over_edge = std::numeric_limits<double>::max();
  /**
   * The least (cm) over the ground it leaves, short of the window: 0, or as far under it as the
   * chassis comes down on the leg faster than the leg rises, and is held up by it.
   */
  double over_ground = 0.0;
};

/**
 * Its lift begun at travel s_lift, its leg rising in the chassis at speed (cm/s) and lagging as
 * lift_lead_seconds has it, the chassis going up and down meanwhile as paths have it, driven at v
 * (by sample); the wheel is taken where its leg puts it at each height -- a corner's goes forward or
 * aft as it rises.
 */
Rising rising(const PlanModel &m, int leg, const WheelMove &g, double d_up, double s_lift,
              double speed, std::span<const double> v, const PlanPaths &paths);

/**
 * How long past its window (s) the wheel is down on the far surface and settled, driven at v
 * (cm/s); preload_cm: how far below its surface it is sent.
 */
double landing_seconds(const WheelMove &g, double v, double preload_cm, const Tuning &t,
                       double sample_cm);

/**
 * The travel seconds before travel s, and seconds after it, with v[k] (cm/s) the speed at sample k,
 * samples sample_cm apart; no further than the first sample, or the last. Counted from the sample
 * nearest s: over a time so short that the robot goes less than half a sample, what comes back may
 * be that much on the other side of s.
 */
double travel_before(std::span<const double> v, double sample_cm, double s, double seconds);
double travel_after(std::span<const double> v, double sample_cm, double s, double seconds);

/**
 * The first sample past the rise from rest, as a run's statistics count it: once the speed stops
 * climbing (0 where it starts at the floor or over it).
 */
int risen_at(std::span<const double> v, double floor);

/**
 * By sample: inside the slowing into, or the rise out of, a planned stop (stop, by sample) -- a run
 * under the floor that holds one. Only there may a plan run under the floor.
 */
std::vector<std::uint8_t> about_stops(std::span<const double> v, std::span<const std::uint8_t> stop,
                                      double floor);

// --- a pose ----------------------------------------------------------------------------

/**
 * Whether the robot stands at an instant with least_margin (cm), over min_corridor_cm of chassis
 * heights: every leg reaching, the belly clear, and no set off the ground that is never lifted
 * together (is_forbidden_set). out: the pose it does so with (or the best there is), looked for
 * about b_guess first (its seat_band left empty). evaluated, where given, counts what was looked at.
 */
bool find_pose(const PlanModel &m, const InstantQuery &q, double b_guess, double least_margin,
               InstantResult &out, std::int64_t *evaluated = nullptr);
/** The same of an instant already looked into (PlanModel::instant_of). */
bool find_pose(const PlanModel &m, const PlanModel::Instant &at, double b_guess,
               double least_margin, InstantResult &out, std::int64_t *evaluated = nullptr);

/**
 * The chassis heights (world, cm; X least, Y most) the robot stands at an instant with, those about
 * find_pose's: X over Y where there is none.
 */
Vec2d standing_heights(const PlanModel &m, const InstantQuery &q, double b_guess,
                       double least_margin, std::int64_t *evaluated = nullptr);
Vec2d standing_heights(const PlanModel &m, const PlanModel::Instant &at, double b_guess,
                       double least_margin, std::int64_t *evaluated = nullptr);

// --- a path ----------------------------------------------------------------------------

/** No value: a path's free start, or a sample with no wish (hold). */
constexpr double kNoValue = 1e300;

/**
 * Bands and asymmetric rates: the path through every band, rising no more than up[k] and falling no
 * more than down[k] from sample k - 1 to k, as near wish (kNoValue: hold) as it may. Start, unless
 * kNoValue, is where it must begin. False, and the sample it is stuck at, where there is none.
 */
bool rate_path(std::span<const Vec2d> bands, std::span<const double> up,
               std::span<const double> down, double start, std::span<const double> wish,
               std::vector<double> &out, int &out_stuck);

// --- a schedule ------------------------------------------------------------------------

/**
 * The instant plan has at its sample k, as PlanModel is asked about it: the wheels off the ground,
 * landing and across from their lifts and landings (a sample stands for the half sample either side
 * of it), the centre wheels' fore/aft and the attitude from the sample. The seat is left free.
 */
InstantQuery planned_instant(const PlanModel &m, const CurbSchedule &plan, int k);

/**
 * How long the dwell at planned stop k lasts (s): the centre wheels' and the chassis' moves to
 * sample k + 1's, within center_shift_speed and base_height_speed, and a settle. 0 where sample k
 * is no stop.
 */
double dwell_seconds(const PlannerInput &in, const PlanModel &m, const CurbSchedule &plan, int k);

/** How fast (cm/s) the seat shifts: x forward; y aft, where the drive may have to make up for it. */
Vec2d seat_speeds(const ModelSeat &seat);

/**
 * The wheels (bit per leg) whose touching down is enough for leg's lift, not yet loaded: its side's
 * centre wheel's for a rear one, with touch_carries; none otherwise.
 */
std::uint32_t touch_suffices_for(const PlanModel &m, const CurbSchedule &plan, int leg);

/**
 * The wheels (bit per leg) that land before leg's lift and have to have, for with both off the
 * ground the robot would not stand, its seat where the plan has it: what its must_be_down_mask is to
 * have. (With touch_carries a
 * centre wheel has landed for its side's rear one once it touches down.)
 */
std::uint32_t landings_needed(const PlannerInput &in, const PlanModel &m, const CurbSchedule &plan,
                              int leg, std::int64_t *evaluated = nullptr);

/** The time (s) from plan's first lift to its last wheel's load at its v_drive, its stops included. */
double crossing_seconds(const CurbSchedule &plan);

/**
 * The least margin (cm) of a level-in made as one straight move of legs and base together, from the
 * drive stance (at travel from_s) to first, the plan's first level pose, with the chassis at b.
 */
double level_in_margin(const PlannerInput &in, const PlanModel &m, const LevelIn &level,
                       const InstantQuery &first, double b, double from_s);

/**
 * Where the level-in begins (S, cm), with v the speed by sample: its seconds before its end, or 0
 * where it begins as the crossing does.
 */
double level_in_begins(const PlannerInput &in, const LevelIn &level, std::span<const double> v,
                       double sample_cm);

/**
 * Fills in what follows from a planner's choices. In plan, the planner's own: sample_cm,
 * touch_carries; of every
 * sample s, v, b, the attitude, x and stop; of every wheel s_lift_start, s_clear, s_land, s_down,
 * s_loaded, held_from_start and the times they come from (t_lift, t_plant, t_load, t_ease,
 * lift_speed, t_lift_min). Out of them and start: the rest of the samples and of the wheels (the
 * sets off the ground, the margins, the corridor, which landings a lift waits for; the seat, as near
 * each instant's own choice as it gets no faster than it shifts, or, where it cannot follow them so,
 * jumping from one to the next), the level-in, the class and the totals, and a line for every lift and
 * landing. in is what the plan was made from, m its model.
 *
 * It checks nothing: check_plan does.
 */
void complete_plan(const PlannerInput &in, const PlanModel &m, const CrossingStart &start,
                   CurbSchedule &plan);

} // namespace rammp::curb
