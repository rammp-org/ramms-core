#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "rammp_curb/robot_model.hpp"
#include "rammp_curb/run_stats.hpp"
#include "rammp_curb/schedule.hpp"
#include "rammp_curb/terrain.hpp"
#include "rammp_curb/terrain_fit.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/small_vector.hpp"

/**
 * The per-wheel gait's planner, as plain C++ fed a robot model, a terrain and a start, so that it
 * can be tested and dry-run on made-up robots.
 *
 * plan_crossing plans the whole crossing in chassis travel S before anything
 * moves:
 *
 *  - the drive stance the robot stands in, and its margin braking and
 *    speeding up: with min_stability_margin it levels in on the way; with
 *    less, standing still, it levels in first (if the stance has
 *    min_stability_margin standing), else with min_live_stability_margin_cm it
 *    levels in at once, else rolling it levels in at once holding its speed
 *    (if the stance has that floor at a steady speed and is level in time),
 *    else it refuses;
 *  - each wheel's keep-off window from its own rolling direction and axle,
 *    and its clearance profile -- its rim over the terrain with the higher
 *    side dilated towards the lower -- which with the leg's trapezoid move
 *    (no faster than its crank's rate limit allows) and servo lag says how
 *    long before its window its lift must begin, and how long after it it is
 *    down and loaded;
 *  - the per-instant model: which wheels are off the ground, each support
 *    leg on the plane under its own wheel, each lifted one over its profile,
 *    the belly over the terrain under the plate, the chassis heights all of
 *    them allow (the corridor), and the dynamic stability margin (the
 *    robot model's centre of mass and zero-moment point against the support
 *    wheels' contacts), which must hold over min_corridor_cm of chassis
 *    heights. Which wheels conflict -- may not be off the ground together --
 *    is never tabled: a set that leaves no pose with the margin is what
 *    forbids it; and whatever the margin, never a same-side corner and
 *    centre, both fronts and a centre, or a centre and both rears;
 *  - centre wheels that walk: no walk first, then walking knots (forward
 *    while the front corners are up, aft for the rears, carried while
 *    lifted), then a search over each wheel's path on a grid of its 5-bar's
 *    reach (the fallback: both alike, then one with the other held), and
 *    where that still fails a search over both wheels' pairs about each
 *    stretch that fails, kept only where it makes the plan level; always
 *    within center_shift_speed and never walking a planted wheel aft faster
 *    than 0.7 of the travel, but at a planned stop, where the robot rests
 *    while they re-pose;
 *  - the speed envelope: where a wheel's lift lead or landing tail puts a set
 *    off the ground the robot does not stand on, the speed over that stretch
 *    is capped until it does not (the gap cap), then passes forward and back
 *    at Acceleration and Deceleration, from the speed the robot enters at; a
 *    cap under the floor (min_speed_fraction x drive_speed) fails level, and the
 *    robot never comes to rest but at a planned stop;
 *  - the chassis height: a path through the corridor, no faster than
 *    base_height_speed at the planned speed, as near its middle as it may;
 *  - the fallback chain, stretch by stretch where level fails at or above
 *    the floor: the least tilt -- the least inclination of the base from
 *    level (inclination_deg) up to max_planned_tilt_deg, which bounds the
 *    inclination, not pitch and roll each -- each stretch's least by two
 *    picks (TiltPick: rings of inclination kTiltGridDeg apart, the middle of
 *    a ring's widest arc that keeps a pose; squares of the larger axis, the
 *    first that does); where neither verifies at the plan's speeds, the
 *    stretches it failed about made larger; every try by the inclination its
 *    plan comes to, least first, every candidate's least and at most
 *    Curb.MaxTiltPlans larger ones (search_tilts)
 *    -- held over the stretch that needs it and eased in, between stretches
 *    and out on S-curves along the straight way between two tilts, the
 *    base's turn (pitch and roll together) within tilt_rate_deg_per_sec and
 *    tilt_accel_deg_per_sec2 in time
 *    (slowing over an easing that has too little
 *    time; an easing that would not fit even at the floor runs into the
 *    stretches either side, or one of them is left out); then, if allowed,
 *    a planned stop where no tilt is enough (the least tilt elsewhere), or
 *    level with planned stops, the robot resting at each while the centre
 *    wheels and the chassis re-pose; then a refusal naming where, which
 *    wheels and why -- each fallback on the level search's few best
 *    candidates;
 *  - verification every sample_cm: every leg's reach (leg_range_margin inside
 *    the 4-bar tables and the knee-limited 5-bar grids), lifted wheels over
 *    their profiles, the belly, the margin, the corridor, the speed floor,
 *    no stop but a planned one, braking from the entry speed within
 *    Deceleration, every pose of a planned stop's re-pose, the base's
 *    inclination within max_planned_tilt_deg at every sample (the easings
 *    between two tilts included), and the rate limits on the chassis
 *    height, the centre wheels and the tilt (the base's turn rate and its
 *    change, pitch and roll together); the level-in's least
 *    margin by a straight move from the
 *    stance, reported;
 *  - one plan line per event.
 */
namespace rammp::curb {

/** The most legs a plan handles (its masks are bits). */
constexpr int kMaxPlanLegs = 8;

/** A wheel takes load over this long once down (s). */
constexpr double kLoadSeconds = 0.1;
/** A leg move is taken to settle this long after its lag (s). */
constexpr double kLegSettleSeconds = 0.05;
/**
 * A planted centre wheel walks aft at most this much per cm of travel: its ground speed stays at
 * least 0.3 of the chassis'. The planner uses max_aft_walk_per_cm_now() (Curb.MaxAftWalkPerCm,
 * this by default; 1 with the centre hand-off: it may stand still on the ground).
 */
constexpr double kMaxAftWalkPerCm = 0.7;
double max_aft_walk_per_cm_now(bool climb, const RobotModel &model);
/**
 * The centre hand-off on for a crossing up (climb) or down a curb by a robot whose seat shifts
 * (Curb.ClimbCentreHandOff, Curb.DescentCentreHandOff, both on by default); and the centre wheels'
 * walk speed (cm/s) it takes at the least (Curb.ClimbCentreWalkSpeedCmS), and how far ahead in
 * time (s) it sends a planned seat moving forward once a wheel stands across
 * (Curb.ClimbSeatLeadSeconds).
 */
bool centre_hand_off_on(bool climb, const RobotModel &model);
/**
 * Curb.CentreSearchWalk: the centre wheels walk from the level-in -- the centre-path search plans
 * no walk before it begins, and the executor walks them through it to where the plan has them as it
 * is done.
 */
bool centre_search_walk_on();
double climb_centre_walk_speed_cm_s();
double climb_seat_lead_seconds();
/**
 * With the hand-off and Curb.RearLiftAtCentreTouchdown: a rear corner may lift once its side's
 * centre wheel has touched down, the touching wheel counted as carrying for it
 * (carry_touching_centres; the plan's WheelPlan::touch_suffices_mask).
 */
bool rear_lift_at_centre_touchdown_on(bool climb, const RobotModel &model);
/**
 * The planned tilt is searched on rings of inclination this far apart
 * (deg), each ring's tilts about this far apart along it.
 */
constexpr double kTiltGridDeg = 0.25;
/**
 * The tilt search orders its tries by inclination to this resolution (deg): tilts within it are
 * alike (a square's 3.748 deg and a ring's 3.75), and of those the ring's goes first; a tilt a
 * tenth of a degree less inclined goes before.
 */
constexpr double kTiltOrderDeg = 0.05;
/**
 * A corner held off the ground in the drive stance stays up when its own
 * lift would begin within this much travel (cm) of the level-in's end.
 */
constexpr double kHeldCornerLeadCm = 40.0;
/**
 * On a near surface sloping more than this (deg) the level-in begins as
 * soon as the crossing does: the drive stance is least stable there.
 */
constexpr double kEarlyLevelInSlopeDeg = 2.0;
/**
 * From a wheel's touchdown (Curb.LandingApproach before it) until this long (s) after it has taken
 * load, the planned chassis height moves at only this share of base_height_speed.
 */
constexpr double kLandingSettleSeconds = 0.3;
constexpr double kLandingHeightShare = 0.25;
/** The least servo lag (s) a touchdown's approach is shaped by. */
constexpr double kMinTouchdownLagSeconds = 0.02;

/**
 * The band (cm) over the ground a wheel being set down comes through at touchdown_speed itself
 * (Curb.TouchdownBandCm; 1 by default): the leg's measured height is a frame old by the time its
 * command goes out and the command runs a servo lag ahead of the wheel, so a command still closing
 * on the ground at speed when the wheel meets it presses it in by that much at once -- one leg then
 * carries the robot until the touchdown is seen.
 */
double touchdown_band_cm();

/**
 * How fast a wheel being set down may be sent down with its command height_cm over where it meets
 * the ground (cm/s): touchdown_speed within touchdown_band_cm of it, and above the band
 * touchdown_speed plus the height over the band over a servo lag, so it slows over its last few
 * centimetres; no limit with touchdown_speed 0. The executor's landings and the planner's timing of
 * them both use it.
 */
inline double touchdown_speed_cap(double height_cm, const Tuning &t) {
  if (t.touchdown_speed <= 0.0f) {
    return std::numeric_limits<double>::max();
  }
  return t.touchdown_speed +
         max(0.0, height_cm - touchdown_band_cm()) /
             max(kMinTouchdownLagSeconds, static_cast<double>(t.servo_lag_seconds));
}

/** The hard braking caps' deceleration (cm/s^2): braking_deceleration, else Deceleration. */
inline double braking_decel(const Tuning &t) {
  return max(1.0, static_cast<double>(t.braking_deceleration > 0.0f ? t.braking_deceleration
                                                                    : t.deceleration));
}

/**
 * How long before reaching its window (s) a wheel's lift must begin, at speed v, for the robot
 * never to come within its braking cap's distance of that window with the wheel still down: the
 * drive's lag and the braking at braking_decel.
 */
inline double brake_lead_seconds(double v, double lag_seconds, const Tuning &t) {
  return lag_seconds + max(0.0, v) / (2.0 * braking_decel(t));
}

/**
 * How long a wheel takes to come down down_cm to the ground at speed (s), slowed over its last
 * centimetres by touchdown_speed_cap (its speed's changes not counted).
 */
inline double descent_seconds(double down_cm, double speed, const Tuning &t) {
  down_cm = max(0.0, down_cm);
  speed = max(1.0, speed);
  if (t.touchdown_speed <= 0.0f || t.touchdown_speed >= speed) {
    return down_cm / speed;
  }
  // Within Zone of the touchdown band the cap is under Speed; there the command closes on the band
  // exponentially, and through the band at touchdown_speed itself.
  const double tau = max(kMinTouchdownLagSeconds, static_cast<double>(t.servo_lag_seconds));
  const double vt = t.touchdown_speed;
  const double band = min(touchdown_band_cm(), down_cm);
  const double over = down_cm - band;
  const double zone = (speed - vt) * tau;
  const double above = max(0.0, over - zone);
  return above / speed + tau * log((vt + min(over, zone) / tau) / vt) + band / vt;
}

/** What the planner knows of one leg beyond the robot model. */
struct PlannerLeg {
  std::string name;
  /** The tyre's whole width (cm): a lifted wheel's footprint. */
  double tyre_width_cm = 6.0;
  /**
   * How far below its surface a support wheel is sent (cm):
   * plant_preload, and main_wheel_preload more on a Main wheel.
   */
  double preload_cm = 0.3;
  /**
   * Where it is now (chassis x-z, cm), and whether it is off the ground
   * (the stance the robot drove up in).
   */
  Vec2d measured = Vec2d{};
  bool off_ground = false;
  /**
   * The fastest its crank turns (rad/s); 0 sets no limit. A 4-bar's lift and landing take at least
   * the crank's turn over its table at this rate; a 5-bar's hips are not limited by it.
   */
  double max_crank_rate_rad_s = 0.0;
  /** A 5-bar's reach (knee-limited). */
  FiveBarGrid grid;
};

/**
 * The 5-bar legs' reach grids, kept by the controller between plans: one per leg (invalid for a
 * 4-bar), built from each leg's controller (Keys) once.
 */
struct FiveBarGridCache {
  std::vector<const void *> keys;
  std::vector<FiveBarGrid> grids;
  /**
   * The hip range they were built with (min >= max: the motors' own).
   */
  Vec2d hip_range = Vec2d(1.0, 0.0);
  /** How long building them took (ms). */
  double build_ms = 0.0;
};

/**
 * The drive stance the crossing finishes in: the stance of the drive mode it hands back to, in the
 * legs' own terms. Once every wheel stands on the far side the executor takes the robot into it
 * while it rolls on -- the centre wheels walked to the stance's fore/aft and the seat to its pivot,
 * and each wheel the stance has off the ground (the outdoor stance's front corners) lifted to its
 * height as soon as the robot, as measured, stands inside the wheels left down -- so that the
 * hand-back has nothing left to move. Not valid: the crossing ends on every wheel, in the plan's
 * end pose.
 */
struct FinishStance {
  bool valid = false;
  /**
   * Per leg (as PlannerInput::legs): lifted off the ground in the stance,
   * to its height (the leg's own z, cm, chassis frame).
   */
  std::vector<std::uint8_t> lift;
  std::vector<double> lift_z;
  /** The centre wheels' fore/aft in the stance (a 5-bar's x, cm). */
  bool has_centre_x = false;
  double centre_x = 0.0;
  /** The seat's pivot fore/aft in the stance (cm, the seat's frame). */
  bool has_seat_x = false;
  double seat_x = 0.0;

  bool lifts_leg(int leg) const {
    return valid && has(lift, leg) && lift[leg] != 0 && has(lift_z, leg);
  }
};

/**
 * Everything a plan is made from. The plan copies nothing it does not
 * need, but the input must outlive the call.
 */
struct PlannerInput {
  RobotModel model;
  std::vector<PlannerLeg> legs;
  Terrain terrain;
  /**
   * The chassis origin (world xy) and its height (world z), and the heading
   * the crossing holds (unit, world xy).
   */
  Vec2d origin = Vec2d{};
  double origin_z = 0.0;
  Vec2d heading = Vec2d(1.0, 0.0);
  /** The base's attitude now (deg): pitch nose up, roll +Y side up. */
  Vec2d attitude_deg = Vec2d{};
  /** The chassis' speed now (cm/s): where the plan's speed starts. */
  double entry_speed_cm_s = 0.0;
  /**
   * The share of Tuning.servo_lag_seconds (s) that is the robot base's
   * command delay -- its motor follower's, at the controller's frame rate
   * -- rather than the servos' own: the controller adds it to the tuning's
   * lag. 0 for an
   * input that leaves it out (a test's, or one recorded before).
   */
  double command_delay_seconds = 0.0;
  /**
   * The legs' position commands reach their servos through the robot base's physics-rate follower
   * (else stepped once a tick: half a tick late on average, which the executor's lift start then
   * counts). Not recorded in plan inputs (a replay takes the follower).
   */
  bool follower = true;
  /**
   * The robot moving as it asks (rolling on, or back: entry_speed_cm_s is never under 0): the robot
   * does not wait at rest for the plan (plan_crossing's work budget). An entry speed over
   * kStopSpeedCmS is taken as moving too.
   */
  bool on_the_move = false;
  /** The drive stance the crossing finishes in; not valid: none. */
  FinishStance finish;
  Tuning tuning;
  /**
   * The speeding up and braking (cm/s^2) every stability margin is taken at, where more than
   * Tuning's: the crossing's authored Acceleration and Deceleration under a gentler rider
   * smoothness -- which shapes how the robot moves (Tuning, scaled down), never the reserve it
   * keeps (the drive's catch-up ran past the gentler rates). 0: Tuning's.
   */
  double margin_acceleration = 0.0;
  double margin_deceleration = 0.0;
  /**
   * The share of the seat's forward reach (from the aft end of Model.seat.x_range) the crossing may
   * plan the seat over: the rider's fore/aft (rammp::curb::seat_reach_share). plan_crossing plans
   * with the whole reach where no crossing fits the share.
   */
  double seat_reach_share = 1.0;
  /**
   * Where Model.seat is held at a height of the rider's own (SeatSpec::hold_rider_height) that may
   * not fit: the seat's own crossing height and its reach there, planned with instead where no
   * crossing plans at Model.seat's (plan_crossing). Unset: Model.seat's only.
   */
  struct SeatFallback {
    bool set = false;
    double height_cm = 0.0;
    Vec2d x_range = Vec2d(1.0, 0.0);
  };
  SeatFallback seat_fallback;
  /**
   * Which centre-wheel paths the level search tries (for tests): no walk,
   * the walking knots, the grid search.
   */
  bool try_no_walk = true;
  bool try_knots = true;
  bool try_search = true;
  /**
   * Set, by whoever asked, once the plan is no longer wanted: what makes it then stops as soon as
   * it looks, with a refusal nobody keeps (is_given_up). Null: it is wanted to the end.
   */
  std::shared_ptr<const std::atomic<bool>> given_up;
  bool is_given_up() const { return given_up && given_up->load(std::memory_order_acquire); }
};

/** The furthest (cm) from its chassis a robot's wheel is taken to be, and the longest crossing that
 *  is planned: more is a number that is wrong. */
constexpr double kMostRobotCm = 1000.0;
/** ...and no seat travels further than this (cm): every half centimetre of it is looked at. */
constexpr double kMostSeatCm = 200.0;
constexpr double kMostTravelCm = 5000.0;

/**
 * What makes an input none that a plan can be made from -- lists that do not go together, a number
 * that is none, a wheel that is none: one put together wrong, or read from a file that is damaged.
 * Empty: nothing.
 * (plan_crossing asks it first, and refuses what it finds.)
 */
std::string problem(const PlannerInput &in);

/**
 * Seconds to move distance_cm at up to speed_cm_s with accel_cm_s2 at either
 * end: a trapezoid (a triangle when it is short).
 */
double trapezoid_seconds(double distance_cm, double speed_cm_s, double accel_cm_s2);

/** How far (cm) a trapezoid move of distance_cm has gone after seconds. */
double trapezoid_at(double seconds, double distance_cm, double speed_cm_s, double accel_cm_s2);

/**
 * A tilt eased from one value to another: its rate never above rate, its rate changing no faster
 * than accel -- an S-curve in the tilt, its rate a trapezoid (bounded rate and acceleration; the
 * jerk is not bounded separately). The seconds it takes, and the share of the change done after T
 * seconds (0..1).
 */
double s_curve_seconds(double delta, double rate, double accel);
double s_curve_share(double t, double delta, double rate, double accel);

/**
 * A path with what it would give back at once taken out: a rise it undoes within window seconds is
 * cut to the higher of the heights either side of it, and a dip it makes up within window is filled
 * to the lower of its two sides. seconds[k] is the time sample k takes. With rises_kept the dips
 * are filled first -- a rise followed by a short dip and more rise keeps what it rose, the dip
 * filled up to it -- and then the rises that are still short are cut; without it the rises are cut
 * first, and a lowering keeps what it lowered. Limits (X least, Y most, per sample; or none) hold
 * after each of the two: a dip under a ceiling is filled no higher than it, and the rise before it,
 * left standing over the dip, is then cut like any other. A stretch cut short by the path's start
 * or end counts as whole, so the ends keep their heights; a path that only rises or only falls is
 * left as it is, and so is a rise or a dip held for window or longer. Window 0 or less: Out = path.
 */
void steady_path(std::span<const double> path, std::span<const double> seconds, double window,
                 bool rises_kept, std::span<const Vec2d> limits, std::vector<double> &out);

/**
 * One stretch of a planned tilt: held at Tilt (deg; X pitch, Y roll) from
 * sample First to sample Last.
 */
struct TiltHold {
  int first = 0;
  int last = 0;
  Vec2d tilt = Vec2d{};
};

/**
 * A transition between two tilt holds (or from or back to level) that does not fit between samples
 * First and Last at the speeds planned: it needs need_seconds, and fits at no more than cap_cm_s
 * over that stretch. Hold is the hold it leads out of (-1: from level, before the first).
 */
struct TiltGap {
  int first = 0;
  int last = 0;
  int hold = -1;
  double need_seconds = 0.0;
  double cap_cm_s = 0.0;
};

/**
 * The planned tilt over a plan's samples: each hold's tilt over its samples; between two holds back
 * to level and out again where the time between allows both easings, else straight from one to the
 * other (easing out of the larger early, into the larger late, or centred where the two lean
 * apart); level before the first and after the last. Every easing is one S-curve (s_curve_share) in
 * time along the straight way between its two tilts, pitch and roll together, sample_seconds[k]
 * being the time at sample k, timed by the whole turn: the base turns (pitch and roll together) no
 * faster than rate nor its turn rate changes faster than accel, and the way between two tilts never
 * inclines the base more than the more inclined of them. A transition with too little time is named
 * in out_tight (with the speed over its stretch that would give it the time). Holds are taken in
 * sample order; overlapping ones are a transition with no time. True when every transition fits.
 *
 * A transition between two holds with too little time is not hurried: it runs into the holds, over
 * the limits never -- centred on the gap (tight_modes[h] 0, the transition into hold h; the
 * default), or ending as the later hold begins (1: into the earlier), or beginning as the earlier
 * ends (2: into the later). Whether the holds' samples stand so is for the plan's verification.
 */
bool tilt_profile(std::span<const double> sample_seconds, std::span<const double> sample_s,
                  std::span<const TiltHold> holds, double rate, double accel,
                  std::vector<Vec2d> &out_tilt, std::vector<TiltGap> *out_tight = nullptr,
                  std::span<const std::uint8_t> tight_modes = {});

/**
 * The tilts (pitch, roll; deg) of inclination t (inclination_deg), about grid (deg) apart along
 * that ring: 4 x ceil(pi/2 x t / Grid) of them, the four along an axis first, then by how far they
 * lean from the nearest axis, the diagonals last. Every one is the same total tilt; the planner
 * searches these rings, t on a kTiltGridDeg grid, least first.
 */
std::vector<Vec2d> tilt_candidates(double t, double grid);

/**
 * The tilt (pitch, roll; deg) leaning the way direction leans (its plane's gradient's direction)
 * with inclination inclination_deg; zero for a level direction.
 */
Vec2d tilt_at_inclination(const Vec2d &direction, double inclination_deg);

/**
 * Of tilt_candidates(t, grid) -- the ring of inclination t -- the one for which stands holds that
 * lies furthest round the ring from one for which it does not: the middle of the widest arc that
 * stands, the tilt of that inclination furthest from failing (ties, and a ring that stands all
 * round: the first in tilt_candidates' order). False when none stands.
 */
bool least_inclination_at(double t, double grid, const std::function<bool(const Vec2d &)> &stands,
                          Vec2d &out);

/**
 * The tilts (pitch, roll; deg) whose larger axis is t: the square of that size, the four along an
 * axis first, then leaning further from them in grid steps of the smaller axis, the corners last.
 */
std::vector<Vec2d> square_candidates(double t, double grid);

/**
 * How a stretch's tilt of one size is picked. Ring: of the tilts inclining the base that much
 * (tilt_candidates), the middle of the widest arc that keeps a pose (least_inclination_at). Square:
 * of the tilts whose larger axis is that much (square_candidates), the first that keeps a pose. The
 * two find different tilts of about the same inclination -- the square keeps one axis at a grid
 * value and the other along an axis where it can, the ring leans furthest from failing -- and a
 * plan that does not verify with one often does with the other (an easing that turns one axis only,
 * a corridor at speed), so the search tries both, by the inclination they come to.
 */
enum class TiltPick : std::uint8_t { RING, SQUARE };

/** A tilt's size as pick measures it (deg): its inclination (Ring), its larger axis (Square). */
double pick_size(TiltPick pick, const Vec2d &tilt);

/** Tilt made Size large as pick measures it, leaning the same way. */
Vec2d scaled_tilt(TiltPick pick, const Vec2d &tilt, double size);

/**
 * Pick's tilt of size Size (deg) for which stands holds and that inclines
 * the base no more than max_tilt; false when there is none.
 */
bool pick_tilt_at(TiltPick pick, double size, double grid, double max_tilt,
                  const std::function<bool(const Vec2d &)> &stands, Vec2d &out);

/**
 * Pick's least: sizes grid apart, least first, the first with a tilt
 * (pick_tilt_at) within max_tilt; false when none.
 */
bool pick_least_tilt(TiltPick pick, double grid, double max_tilt,
                     const std::function<bool(const Vec2d &)> &stands, Vec2d &out);

/**
 * One candidate of the tilt search: a candidate plan's (Base: which; two picks on one plan share
 * it) stretches and the least tilt of each, by one pick.
 */
struct TiltSearchCandidate {
  int base = 0;
  TiltPick pick = TiltPick::RING;
  std::vector<Vec2d> tilts;
};

/**
 * One tilted plan the search makes: candidate Candidate's least tilts (More 0), or with the
 * stretches Larger -- those its least tilts' plan failed about -- More (deg, as its pick measures
 * them) larger: by its pick (Way 0) or each least tilt's own direction made larger (Way 1). Size:
 * the most it inclines the base (deg).
 */
struct TiltTry {
  int candidate = 0;
  double more = 0.0;
  int way = 0;
  double size = 0.0;
  std::vector<Vec2d> tilts;
  std::vector<int> larger;
};

/**
 * A tilt's inclination Size (deg) to a resolution: rounded up to the step it lies in. Inclinations
 * within one step are alike to the search (kTiltOrderDeg: a square's tilt 0.002 deg less inclined
 * than a ring's is not a lesser tilt).
 */
double tilt_step(double size, double step);

/**
 * Sorts tries as the search makes them: by their inclination to step (tilt_step; the search's
 * kTiltOrderDeg), least first; of one step a least tilt before one made larger, then by candidate
 * (the candidate plans in their order, the ring before the square on each), step and way.
 */
void sort_tilt_tries(std::vector<TiltTry> &tries, double step);

/** What the tilt search came to. */
struct TiltSearchResult {
  bool found = false;
  TiltTry planned;
  /**
   * The plans made (each a tilt_plan: tens to hundreds of ms), and of
   * them those with stretches made larger.
   */
  int plans = 0;
  int larger_plans = 0;
  /**
   * The least inclination (deg) of a try not made because it would
   * incline the base more than max_tilt; -1 when none was cut so.
   */
  double cut_deg = -1.0;
  /** Larger tries left unplanned at max_plans. */
  bool capped = false;
};

/**
 * The tilt fallback's search, the decided chain's "least tilt": the least inclination that
 * verifies. Every candidate's least tilts are tried, then -- once a candidate's least tilts' plan
 * has failed -- the stretches it failed about made larger by each of steps (deg, as the candidate's
 * pick measures them), by its pick and by each least tilt's direction; all by the inclination they
 * come to (to kTiltOrderDeg), least first (sort_tilt_tries), a tilt set already planned never
 * again, none inclining the base over max_tilt; every candidate's least tilts, and at most
 * max_plans larger tries. stands(c, r, Tilt): whether stretch r of candidate c keeps a pose at Tilt
 * (at the floor speed). plan(Try, out_failing): plans it, true when it verifies; else out_failing,
 * the stretches its failure is about. The first that verifies is taken. Prefetch (with ahead over
 * 1): once a plan has failed, before a try is planned, it and up to ahead - 1 of the tries queued
 * after it that would be planned (none already, none past max_plans), in order -- to be made at
 * once, side by side, for plan to take as it comes to them; the search is the same.
 */
TiltSearchResult
search_tilts(std::span<const TiltSearchCandidate> candidates, double max_tilt, double grid,
             std::span<const double> steps, int max_plans,
             const std::function<bool(int, int, const Vec2d &)> &stands,
             const std::function<bool(const TiltTry &, std::vector<int> &)> &plan, int ahead = 1,
             const std::function<void(std::span<const TiltTry>)> &prefetch = nullptr);

/**
 * A wheel's keep-off window from its rolling direction
 * (world xy, unit) against the edge normal: climbing
 * [-face_margin - Eps, landing_overlap + Lambda], descending
 * [-edge_margin - Lambda, drop_clearance + Eps].
 */
void keep_off_window(double radius_cm, double tyre_width_cm, const Vec2d &roll_direction,
                     const Vec2d &edge_normal, bool climb, const Tuning &tuning, double &out_up,
                     double &out_down, double &out_eps, double &out_lambda);

/**
 * Whether the legs off the ground (bit per leg) hold a same-side corner and centre, both fronts and
 * a centre, or a centre and both rears: the sets the gait never lifts together, whatever the margin
 * says.
 */
bool is_forbidden_set(const RobotModel &model, std::uint32_t airborne, bool climb);

/** InstantQuery::seat_x left to the pose. */
constexpr double kFreeSeatX = -1.0e9;
inline bool is_seat_free(double seat_x) { return !(seat_x > -1.0e8); }

/** One instant as the planner asks about it. */
struct InstantQuery {
  /** Chassis travel (cm). */
  double s = 0.0;
  /** The base's attitude (deg). */
  double pitch_deg = 0.0;
  double roll_deg = 0.0;
  /** Off the ground; and of those on it, on the far plane (bit per leg). */
  std::uint32_t airborne = 0;
  std::uint32_t on_far = 0;
  /**
   * Of those off the ground, the landing ones from their planned touchdown until they have taken
   * load: each must reach its far surface (a leg at its reach touches down only once the chassis
   * has come down to it), but carries nothing yet (bit per leg).
   */
  std::uint32_t touching = 0;
  /**
   * Of those on the ground (not in Airborne), the centre wheels touched down but not yet loaded
   * that are counted as carrying for their side's rear corner's lift (carry_touching_centres): on
   * the far surface as a support, and down for the margin the pose must keep -- off the ground for
   * it with Curb.CarriedCentreCountsDown 0 (bit per leg).
   */
  std::uint32_t carried = 0;
  /** Each 5-bar's fore/aft (cm, chassis frame), by leg. */
  double x[kMaxPlanLegs] = {};
  /**
   * The seat's pivot fore/aft (cm, chassis frame) the instant is held with; kFreeSeatX (the
   * default): wherever the seat keeps the pose best (PlanModel::pose_at chooses, and reports it).
   */
  double seat_x = kFreeSeatX;
};

/**
 * What an instant allows: the chassis heights (world, cm) at which every
 * leg reaches -- support legs their surface, lifted legs their clearance
 * -- and the belly clears; and the pose at one of them.
 */
struct InstantResult {
  double lo = 0.0;
  double hi = 0.0;
  /** The legs that bound it from below and above (-1 the belly, -2 nothing). */
  int lo_leg = -2;
  int hi_leg = -2;
  /** The pose at B. */
  double b = 0.0;
  bool reach = false;
  double margin = 0.0;
  double static_margin = 0.0;
  int support = 0;
  double leg_x[kMaxPlanLegs] = {};
  double leg_z[kMaxPlanLegs] = {};
  /**
   * The seat's pivot fore/aft and the platform's pitch against the chassis (rad) the pose was taken
   * with (the zero pose, level, on a robot without a seat).
   */
  double seat_x = 0.0;
  double seat_pitch_rad = 0.0;
  /**
   * With the seat free: the fore/aft about seat_x (every kSeatStepCm) at which the pose keeps
   * min_stability_margin -- where the seat may be at this instant. Empty (min > max) with the seat
   * held, or none there.
   */
  Vec2d seat_band = Vec2d(1.0, 0.0);

  double width() const { return hi - lo; }
};

/**
 * The per-instant model: the robot over the terrain at chassis travel S along the heading, its
 * origin at world height B, at an attitude. Every definition is the controller's own: support legs
 * on the plane under their own wheel through the wheel's contact (a cylinder of its contact width,
 * its axle tilted with the chassis) less their preload; lifted legs swing_clearance over their
 * clearance profile; the belly chassis_clearance over the terrain under the whole plate; the
 * dynamic margin of the robot model's centre of mass against the support contacts.
 */
class PlanModel {
public:
  explicit PlanModel(const PlannerInput &in);

  int num_legs() const { return count(legs_); }
  bool is_centre(int leg) const { return legs_[leg].five_bar; }
  bool is_climb() const { return climb_; }
  /** The chassis origin (world xy) at travel s. */
  Vec2d origin_at(double s) const { return origin_ + heading_ * s; }
  /**
   * A leg's wheel centre's distance past the edge (cm) at travel s with
   * its wheel at fore/aft x (chassis frame), the chassis level.
   */
  double distance_past(int leg, double s, double x) const;
  /** The travel at which that distance is d. */
  double travel_at(int leg, double d, double x) const;
  /** The heading's share along the edge normal (cos of the approach). */
  double normal_share() const { return cos_approach_; }
  /**
   * The robot turned: from here on it travels from origin (world xy) along heading. What was worked
   * out of the heading as the model was made is worked out again.
   */
  void face(const Vec2d &origin, const Vec2d &heading);
  /**
   * The world height a lifted wheel's centre needs at xy (world):
   * swing_clearance over its clearance profile.
   */
  double clearance_z(int leg, const Vec2d &xy) const;
  /**
   * A support wheel's centre world height at xy (world), the chassis level,
   * on the near or far plane, preload included.
   */
  double support_z(int leg, const Vec2d &xy, bool far_side) const;
  /** A wheel's world xy at travel s, fore/aft x, chassis level. */
  Vec2d wheel_xy(int leg, double s, double x) const;
  /**
   * The world height of leg leg's wheel centre (cm) when its contact touches the near or far plane,
   * its centre over xy (world), the chassis at an attitude (deg) tilting its axle: the plane under
   * the contact less the contact's offset from the centre. No preload.
   */
  double contact_centre_z(int leg, const Vec2d &xy, bool far_side, double pitch_deg = 0.0,
                          double roll_deg = 0.0) const;
  /** A corner's fore/aft at chassis height z (its 4-bar table). */
  double corner_x(int leg, double z) const;
  /** A corner's crank angle (rad) at chassis height z (its 4-bar table); 0 for a 5-bar. */
  double corner_crank(int leg, double z) const;
  /**
   * The chassis z (cm) at which leg leg, at fore/aft x, puts its wheel on its surface (near or far
   * plane, through its contact, preload included) with the chassis origin at world height b and the
   * base at an attitude (deg), at travel s.
   */
  double leg_z_on_surface(int leg, double s, double x, double b, double pitch_deg, double roll_deg,
                          bool far_side) const;
  /**
   * The chassis z (cm) at which leg leg, at fore/aft x, holds its wheel
   * centre at world height world_z, likewise.
   */
  double leg_z_for_world_z(int leg, double x, double world_z, double b, double pitch_deg,
                           double roll_deg) const;
  /** Leg leg's wheel centre in the world at chassis x-z (x, z), likewise. */
  Vec3d wheel_centre(int leg, double s, double x, double z, double b, double pitch_deg,
                     double roll_deg) const;
  /**
   * The stability margin (cm) of a pose: every leg's wheel at leg_xz (chassis x-z, one per leg),
   * those in support (bit per leg) on the ground -- on the far plane those in on_far -- with the
   * chassis origin at world height b and the base at an attitude (deg), at travel s. Braking and
   * speeding up (dynamic: the dynamic margin), or standing still.
   */
  double pose_margin_at(std::span<const Vec2d> leg_xz, std::uint32_t support, std::uint32_t on_far,
                        double s, double b, double pitch_deg, double roll_deg, bool dynamic) const;
  /**
   * A leg's reach (chassis z, cm, least and most) at fore/aft x, without
   * the margin: a 4-bar's table, a 5-bar's grid column.
   */
  Vec2d reach(int leg, double x) const;
  /**
   * The chassis heights (world, cm, least and most) at which 5-bar leg leg, standing at fore/aft x
   * on its surface (the far one when q has it on_far), reaches it inside leg_range_margin at the
   * instant: the band Evaluate takes the corridor from for a leg on the ground. Least over most
   * where it does not reach at x.
   */
  Vec2d planted_band(int leg, const InstantQuery &q, double x) const;

  /**
   * The corridor of chassis heights at the instant, the legs' fore/aft taken at BGuess, and the
   * pose at its middle (or at BGuess when at_guess). skip_leg (a leg index): the corridor without
   * that leg's part in it -- what the rest of the robot leaves it.
   */
  InstantResult evaluate(const InstantQuery &q, double b_guess, bool at_guess = false,
                         int skip_leg = kNone) const {
    return evaluate(instant_of(q), b_guess, at_guess, skip_leg);
  }
  /**
   * The pose at chassis height b: every leg's height and fore/aft,
   * whether all reach, the margins.
   */
  void pose_at(const InstantQuery &q, double b, InstantResult &in_out) const {
    pose_at(instant_of(q), b, in_out);
  }

  /** The chassis' axes, and a support wheel's contact against its centre. */
  struct Axes {
    Vec3d x = Vec3d(1.0, 0.0, 0.0);
    Vec3d y = Vec3d(0.0, 1.0, 0.0);
    Vec3d z = Vec3d(0.0, 0.0, 1.0);
  };
  /** The chassis at an attitude, and what goes with it wherever it is. */
  struct Attitude {
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    Axes a;
    /** Where each leg's wheel touches the near plane, and the far, against its centre. */
    Vec3d off[kMaxPlanLegs][2];
    /** What of a chassis height a support leg's height takes up on either plane; and whether how
     *  high it stands turns on its fore/aft not at all. */
    double dd[2] = {1.0, 1.0};
    bool flat[2] = {false, false};
    /** The platform's pitch against the chassis (rad), and where that puts its rider. */
    double seat_pitch_rad = 0.0;
    Vec2d swing = Vec2d{};
  };
  Attitude attitude_at(double pitch_deg, double roll_deg) const;

  /**
   * An instant, and what of it is the same at every chassis height, worked out once: for one who
   * asks about the instant at more than one. It is of this model as it faces now.
   */
  struct Instant {
    InstantQuery q;
    /** Its poses are to say their InstantResult::seat_band. */
    bool band = true;
    Axes a;
    /** The chassis origin (world xy). */
    Vec2d o = Vec2d{};
    /** The platform's pitch against the chassis (rad), and where that puts its rider. */
    double seat_pitch_rad = 0.0;
    Vec2d swing = Vec2d{};
    struct Leg {
      bool touch = false;
      bool up = false;
      bool far_side = false;
      /** Where a support wheel touches against its centre. */
      Vec3d off = Vec3d{};
      /** What of a chassis height a support leg's height takes up. */
      double dd = 1.0;
      /** The ground's height turns on a support wheel's fore/aft not at all. */
      bool flat = false;
      /** A 5-bar's fore/aft is given: its reach there, the middle of that, and what the ground asks
       *  of it with its wheel there (support_need, or clearance_z). */
      Vec2d reach = Vec2d{};
      double z = 0.0;
      double need = 0.0;
    };
    Leg legs[kMaxPlanLegs];
  };
  Instant instant_of(const InstantQuery &q, bool band = true) const {
    return q.pitch_deg == 0.0 && q.roll_deg == 0.0
               ? instant_of(q, band, level_attitude_)
               : instant_of(q, band, attitude_at(q.pitch_deg, q.roll_deg));
  }
  /** The same with q's own attitude already worked out. */
  Instant instant_of(const InstantQuery &q, bool band, const Attitude &attitude) const;
  /**
   * What an instant's corridor and pose found of its corners: for the next with the same corners
   * (its travel, its attitude, the sets they are in), whose centre wheels alone are elsewhere.
   */
  struct Corners {
    /** The chassis height they were looked at from, and what each leaves the corridor. */
    bool looked = false;
    double b_guess = 0.0;
    Vec2d bounds[kMaxPlanLegs];
    /** The chassis height of the pose, where each has its wheel there and whether it reaches. */
    bool posed = false;
    double b = 0.0;
    Vec2d xz[kMaxPlanLegs];
    bool ok[kMaxPlanLegs] = {};
  };
  InstantResult evaluate(const Instant &at, double b_guess, bool at_guess = false,
                         int skip_leg = kNone, Corners *corners = nullptr) const;
  /** evaluate's corridor alone (lo, hi and the legs that bound it): no pose is looked at. */
  InstantResult corridor(const Instant &at, double b_guess, int skip_leg = kNone,
                         Corners *corners = nullptr) const;
  void pose_at(const Instant &at, double b, InstantResult &in_out,
               Corners *corners = nullptr) const;
  /** Whether the pose at chassis height b has every leg reaching and least_margin (cm). */
  bool holds(const Instant &at, double b, double least_margin) const;

  const RobotModel &get_model() const { return model_; }
  const Tuning &get_tuning() const { return tuning_; }
  const Terrain &get_terrain() const { return terrain_; }
  Vec2d get_heading() const { return heading_; }
  Vec2d roll_direction(int leg) const { return legs_[leg].roll_world; }
  double radius(int leg) const { return legs_[leg].radius; }
  double tyre_width(int leg) const { return legs_[leg].tyre; }
  double preload(int leg) const { return legs_[leg].preload; }
  double leg_y(int leg) const { return legs_[leg].y; }
  int side(int leg) const { return legs_[leg].y > 0.0 ? 1 : 0; }
  Axle axle(int leg) const { return legs_[leg].axle; }

private:
  /** A pose's legs: where each has its wheel, and what those on the ground stand on. */
  struct Stand {
    SmallVector<Vec2d, kMaxPlanLegs> xz;
    SmallVector<Vec2d, kMaxPlanLegs> contacts;
    double ground = 0.0;
    bool reach = true;
  };
  /** The legs at chassis height b; unless all are asked for, no more of them once one does not
   *  reach. */
  void stand_at(const Instant &at, double b, bool all, Stand &out,
                Corners *corners = nullptr) const;
  /** The chassis height at which support leg i, at fore/aft x, would stand with its wheel at the
   *  chassis origin's height: its wheel is dd times as far under that as the chassis is under it. */
  double support_need(const Instant &at, int i, double x) const;
  /**
   * The corners on the ground (their legs in out_on: how many), each with its fore/aft in the
   * middle of its table. A corner's fore/aft is that of its height, and its height that of the
   * ground there: found from one another three times over (step_corners), all the corners a time,
   * so that the processor works on them side by side rather than on one's long chain of sums after
   * the other's.
   */
  int planted_corners(const Instant &at, int (&out_on)[kMaxPlanLegs],
                      double (&out_x)[kMaxPlanLegs]) const;
  /** Those num legs' fore/aft for what they need of the chassis at b, once: how many of them (the
   *  first of on) may still move. */
  int step_corners(const Instant &at, double b, const double (&needs)[kMaxPlanLegs],
                   int (&on)[kMaxPlanLegs], int num, double (&x)[kMaxPlanLegs]) const;
  /** The centre of mass of a pose (world), its seat where seat_at has it. */
  Vec3d mass_at(const Instant &at, const Vec3d &o3, const Stand &stand, const SupportHull &hull,
                Vec2d &out_pivot, Vec2d *out_band) const;
  /**
   * RobotModel::center_of_mass_at, to the last bit, what does not change from pose to pose worked
   * out once: with the legs so, the seat at its zero pose; and that with the seat's pivot elsewhere
   * and its rider swung with the platform (swing_at).
   */
  Vec3d mass_with(std::span<const Vec2d> leg_xz) const;
  Vec3d mass_with(Vec3d legs, const Vec2d &seat_pivot, const Vec2d &swing) const;
  /** The platform's pitch (rad) on a base pitched pitch_deg, and how far its rider moves by it. */
  double seat_pitch_at(double pitch_deg) const;
  Vec2d swing_at(double seat_pitch_rad) const;
  Axes axes(double pitch_deg, double roll_deg) const;
  Vec3d contact_offset(int leg, const Axes &a, bool far_side) const;
  double belly(const Axes &a, const Vec2d &o) const;
  /**
   * The margin of a centre of mass (chassis frame) against the hull of num_contacts contacts (world
   * xy, ground their heights' sum): the dynamic margin, or with fewer than three the hull's.
   */
  double margin_for(const Vec3d &com, const SupportHull &hull, int num_contacts, double ground,
                    const Axes &a, const Vec3d &o3) const;
  /**
   * Where the seat is for an instant: its pivot at seat_x (or, free, where the pose keeps its
   * margin best, nearest the zero pose among equals) at the seat's crossing height. The zero pose on
   * a robot without a seat.
   * @param legs mass_with the legs as they are; swing: swing_at the platform's pitch.
   * @param touching Of support, the legs landing that carry nothing yet (they are not across for
   *        the seat's home).
   * @param out_band With the seat free, InstantResult::seat_band.
   * @param counts_down Of touching, the legs counted as down for the margin it asks (the carried
   *        centre wheels, Curb.CarriedCentreCountsDown).
   */
  void seat_at(double seat_x, std::uint32_t support, std::uint32_t on_far, std::uint32_t touching,
               const Vec3d &legs, const Vec2d &swing, const SupportHull &hull, int num_contacts,
               double ground, const Axes &a, const Vec3d &o3, Vec2d &out_pivot,
               Vec2d *out_band = nullptr, std::uint32_t counts_down = 0u) const;

  struct Leg {
    bool five_bar = false;
    Axle axle = Axle::FRONT;
    double y = 0.0;
    double radius = 10.0;
    double contact = 6.0;
    double tyre = 6.0;
    double preload = 0.3;
    Vec2d roll_local = Vec2d(1.0, 0.0);
    Vec2d roll_world = Vec2d(1.0, 0.0);
    /**
     * A 4-bar's table and height range; a 5-bar's grid column ranges, by
     * column, from grid_x0 every grid_dx.
     */
    const FourBarTable *table = nullptr;
    FourBarLookup x_of;
    FourBarLookup crank_of;
    Vec2d table_range = Vec2d(1.0, 0.0);
    /** Its middle, and a 4-bar's fore/aft there. */
    double table_mid = 0.5;
    double x_mid = 0.0;
    std::vector<Vec2d> columns;
    double grid_x0 = 0.0;
    double grid_dx = 1.0;
    /** The level chassis' contact offsets on the near and far planes. */
    Vec3d level_offset[2];
    /** What its rim asks to clear the terrain, dilated as the tuning has it. */
    WheelClearance clearance;
    /** Its share of the robot's mass (moving_mass_kg / mass_kg), and its wheel's zero pose. */
    double mass_share = 0.0;
    Vec2d zero_pose = Vec2d{};
  };
  const RobotModel &model_;
  Terrain terrain_;
  Tuning tuning_;
  /**
   * The speeding up and braking its margins are taken at (cm/s^2): Tuning's, or
   * PlannerInput::margin_acceleration / margin_deceleration where more.
   */
  double margin_accel_ = 0.0;
  double margin_decel_ = 0.0;
  std::vector<Leg> legs_;
  Vec2d origin_ = Vec2d{};
  Vec2d heading_ = Vec2d(1.0, 0.0);
  /** unit(heading_), as the margins along it take it. */
  Vec2d margin_heading_ = Vec2d(1.0, 0.0);
  Vec2d right_ = Vec2d(0.0, 1.0);
  double cos_approach_ = 1.0;
  bool climb_ = true;
  double dilation_ = 3.0;
  Axes level_;
  Attitude level_attitude_;
  /**
   * The settings (rammp::Setting) the free seat reads, taken once as the model is made (a plan does
   * not change them half way, and the seat's sweep, hundreds of thousands of times a plan, does not
   * read them each time): the hand-off for this crossing's direction, the least-travel seat, and
   * how far over the requirement a pose needs no more.
   */
  bool hand_off_ = false;
  bool seat_least_travel_ = false;
  double seat_enough_over_cm_ = 3.0;
  double hand_off_seat_reserve_cm_ = 0.0;
  /** The shares of the robot's mass that go with the seat: its mechanism's, its rider's. */
  double mechanism_share_ = 0.0;
  double payload_share_ = 0.0;
};

/**
 * Q with each centre wheel in carry (touched down, not yet loaded) whose side's rear corner is off
 * the ground counted as carrying -- down on the far surface, its bit in q.carried
 * (Curb.RearLiftAtCentreTouchdown).
 */
void carry_touching_centres(const PlanModel &m, InstantQuery &q, std::uint32_t carry);

/**
 * Plan the crossing from where the robot is: the first plan that keeps the
 * base level at or above the floor speed; else, stretch by stretch where
 * level fails, the least inclination up to max_planned_tilt_deg everywhere; else the
 * least tilt where it is enough and a planned stop elsewhere, or level with
 * planned stops (Tuning.allow_planned_stop; at a stop the robot rests while
 * the centre wheels and the chassis re-pose); else a refusal (plan_class
 * Refused, Summary saying where, which wheels and why; a tilt refusal names
 * max_planned_tilt_deg). Its samples lie on the terrain (anchor_plan_origin;
 * Curb.AnchorGrid): the crossing is planned on two grids, side by
 * side on two threads -- the edge on a sample and half a sample past one
 * -- and the better plan kept (is_better_plan), so the schedule's Origin may
 * be up to a sample behind In.origin, the robot that far into its plan as
 * it begins. A grid stops early once the other's finished plan outranks
 * anything its own stages left can give, and, on the move (In.on_the_move,
 * or an entry speed over kStopSpeedCmS), once its work (instants evaluated) is over
 * over_grid_budget of the other's finished valid plan -- and a plan whose
 * work is so over is not kept even where it finished: which grid stopped
 * when depends on the threads' timing, which plan is kept does not.
 * Each grid's plan is put to the tests every planner's is (tested_plan) before it is one: what
 * fails them is refused, saying what is wrong with it. Pure: the same input gives the same plan
 * (its lines may say how far the other grid got).
 *
 * With In.seat_fallback set, the crossing is planned with the seat held at Model.seat's height
 * first and, where no crossing plans there, at the fallback's height and reach: that plan is put
 * out with seat_fallback and why (with Curb.PlanForks over 1 the fallback is planned beside the
 * first from the start and given up once the first is made). A plan made at the first height is
 * kept: the planner makes none whose margin is under Tuning.min_stability_margin or whose base
 * inclines past max_planned_tilt_deg. Where neither plans, the fallback's refusal is put out, the
 * first's said with it. The schedule says the height and reach its seat was planned with
 * (seat_height_cm, seat_x_range) either way.
 */
CurbSchedule plan_crossing(const PlannerInput &in);

/**
 * Whether a grid whose work so far is mine is over its budget against the other grid's finished
 * plan of work theirs (plan_crossing, on the move): Mine over Curb.GridBudget's share (at least 1)
 * of theirs and Curb.GridBudgetWork more; never with the share 0. At most one of two grids is ever
 * over against the other.
 */
bool over_grid_budget(std::int64_t mine, std::int64_t theirs);

/**
 * The plan's origin moved back along In.heading (under sample_cm, at the near surface's height) so
 * that the travel from it to the edge is a whole number of samples and phase_share of one: the
 * samples then lie at the same places on the terrain from every start. False (In unchanged) with no
 * terrain, the heading not towards the edge, the origin past it, or already so.
 */
bool anchor_plan_origin(PlannerInput &in, double sample_cm, double phase_share);

/**
 * In with plan's origin (and the near surface's height there): a plan's samples are laid on the
 * terrain, its origin up to a sample behind the input's (plan_crossing). A model that places the
 * robot at the plan's travel S (PlanModel) is built from this.
 */
void at_plan_origin(PlannerInput &in, const CurbSchedule &plan);

/**
 * Of two plans of the same crossing, whether A is the better: the later planner stage (PlanStage:
 * level at its own speeds, level slowed, tilt, planned stops, refused -- the class, with a level
 * plan that had to be slowed ranked under one that did not), then the less inclined, the fewer
 * planned stops, then the one with its centre wheels held on the ground
 * (CurbSchedule::centres_held) where its floor is at least Curb.CentreGroundHoldFloorShare of the
 * other's, then the higher floor speed. A plan that does not say its stage is ranked by its class.
 */
bool is_better_plan(const CurbSchedule &a, const CurbSchedule &b);

} // namespace rammp::curb
