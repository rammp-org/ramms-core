#pragma once

#include "rammp_math/fixed_vector.hpp"
#include "rammp_math/math.hpp"

#include "rammp_level/allocate.hpp"
#include "rammp_level/types.hpp"

/**
 * The level assist's control pieces, each a small class or function with its
 * own state, fed made-up numbers by the tests and strung together by
 * Law::step (law.hpp), which alone decides when each runs. Plain
 * C++. Units and signs as types.hpp: degrees, cm, s; X pitch (nose
 * up), Y roll (+Y up).
 *
 * The variables, as the law names them:
 *   A  the measured attitude, low-passed (AttitudeFilter)
 *   S  the ground as far as it can have turned (GroundGate): A with the
 *      joints' correction put back, less what only the body can have done
 *   G  the terrain estimate: the attitude the base would have standing on
 *      its baseline stance (TerrainEstimate), from S
 *   W  the wanted attitude: every deliberate change of the rider's attitude
 *      goes through it, on the tilt policy's rate and acceleration
 *      (wanted_tilt_goal, TiltTarget)
 *   C  the correction plane the legs apply (LevelLoop, slew_correction)
 *   e  the error A - W
 *
 * Every tick() with dt <= 0 changes nothing and returns what it last returned
 * (a filter not yet seeded still takes its reading).
 */
namespace rammp::level {
/** Error less the band either side of zero; 0 inside it. */
inline Real deadband(Real error, Real band) {
  band = max(0.0, band);
  return error > band ? error - band : (error < -band ? error + band : 0.0);
}

/**
 * A first-order low-pass of an attitude, as the curb's: the first reading
 * is taken whole; after that the value moves towards each reading by the
 * share clamp(dt / Seconds, 0, 1) of the gap (all of it for Seconds <= 0).
 */
class AttitudeFilter {
public:
  /** Forget: the next reading is taken whole. */
  void reset() { *this = AttitudeFilter(); }
  /** Take Deg now, whole. */
  void seed(const Vec2 &deg) {
    value_ = deg;
    seeded_ = true;
  }
  /** One reading (deg); returns the filtered value. */
  Vec2 tick(const Vec2 &measured_deg, Real dt, Real seconds);

  Vec2 get() const { return value_; }
  bool is_seeded() const { return seeded_; }

private:
  Vec2 value_ = Vec2{};
  bool seeded_ = false;
};

/**
 * The terrain estimate G = low-pass(A + c_meas, terrain_filter_seconds): A
 * the filtered attitude, c_meas the correction the joints of the legs it
 * stands on have achieved (measured_correction). The base reads A with
 * c_meas applied, so without it it would read A + c_meas -- whatever the
 * correction is, and however far the joints are behind their commands:
 * the same ground gives the same G.
 * The filter is AttitudeFilter's.
 */
class TerrainEstimate {
public:
  void reset() { filter_.reset(); }
  void seed(const Vec2 &ground_deg) { filter_.seed(ground_deg); }
  /** One tick; returns G (deg). */
  Vec2 tick(const Vec2 &attitude_deg, const Vec2 &measured_correction_deg, Real dt, Real seconds);

  Vec2 get() const { return filter_.get(); }
  bool is_seeded() const { return filter_.is_seeded(); }

private:
  AttitudeFilter filter_;
};

/**
 * The ground as far as it can have turned.
 *
 * The attitude, with the correction the joints have made put back (A +
 * c_meas, the terrain estimate's reading), is the ground's -- while the
 * robot rests quietly on it. A base being braked, driven off, knocked, or
 * rocking onto a leg just set down reads something else for a few tenths
 * of a second, and legs sent after that reading arrive as the base comes
 * back by itself: the knock is answered by a swing the other way. The
 * ground cannot do that. Its attitude changes only as the robot moves
 * over it, by no more than a grade break turns it over the standing legs'
 * span; so the reading is followed only that fast:
 *
 *   allowance (deg/s) = Trust * (tuning.settle_deg_per_sec
 *                                + turn_deg_per_cm * |speed_cm_s|
 *                                + |Value| * |yaw_rate_deg_per_sec| pi / 180)
 *                     + explained_deg / dt
 *   Value moves towards raw_ground_deg by at most allowance * dt (Euclidean
 *   over pitch and roll)
 *
 * turn_deg_per_cm is what the ground may turn per cm travelled (the law
 * gives tuning.break_deg / standing_span_cm). explained_deg is how far the
 * legs' own baselines can have turned the stance this tick
 * (baseline_turn_deg): a stance being ramped moves the reading with the ground
 * standing still, and by exactly that. yaw_rate_deg_per_sec is how fast the
 * chassis is turning about the vertical: a robot turning on the spot on a
 * slope of |Value| deg sees that slope swing from pitch into roll in its
 * own frame, by the slope times the angle turned, with no distance
 * travelled at all -- and legs that are not sent after it leave the base
 * to tilt by the whole slope in a quarter turn. Trust (0..1) is how far the
 * attitude is believed to be the ground's at all: with the base's speed
 * changing by a (cm/s^2, from one tick's speed_cm_s to the next) it is at
 * most 1 for |a| <= body_accel_start_cm_s2, 0 for |a| >= body_accel_full_cm_s2
 * and on a straight line between, taken at once when that is less than
 * it was; and it rises again by no more than dt / body_settle_seconds a
 * tick. A base being braked that hard pitches by its own inertia, and
 * goes on rocking for a moment after.
 *
 * When Trust falls, the share of it lost is taken back out of the LAST
 * tick's step too (but for what the baselines explained of it): speed_cm_s
 * is measured between two readings, so the braking a tick shows began
 * some way into the tick before, whose reading was already part body.
 *
 * What the gate leaves out is not lost: a reading that stays is caught up
 * at the allowance. With tuning.break_deg <= 0 there is no gate: Value is
 * raw_ground_deg. The first reading (and Seed) is taken whole.
 */
class GroundGate {
public:
  /** Its own tuning; a test or the dry run may change it. */
  GroundTuning tuning;

  /** Forget (the tuning stays): the next reading is taken whole. */
  void reset() {
    const GroundTuning kept = tuning;
    *this = GroundGate();
    tuning = kept;
  }
  /** Take ground_deg now, whole; the travel is believed again from here. */
  void seed(const Vec2 &ground_deg) {
    value_ = ground_deg;
    seeded_ = true;
    trust_ = 1.0;
    has_speed_ = false;
    last_step_ = Vec2{};
  }
  /** One tick; returns the ground as far as it can have turned (deg). */
  Vec2 tick(const Vec2 &raw_ground_deg, Real speed_cm_s, Real turn_deg_per_cm, Real explained_deg,
            Real dt, Real yaw_rate_deg_per_sec = 0.0);

  Vec2 get() const { return value_; }
  bool is_seeded() const { return seeded_; }
  /** How far the travel is believed (0..1), and the last tick's
   *  allowance (deg/s). */
  Real get_trust() const { return trust_; }
  Real get_allowance_deg_per_sec() const { return allowance_; }

private:
  Vec2 value_ = Vec2{};
  bool seeded_ = false;
  Real trust_ = 1.0;
  Real last_speed_cm_s_ = 0.0;
  bool has_speed_ = false;
  Real allowance_ = 0.0;
  /** What the last tick moved Value by on the attitude's word (deg; the
   *  part the baselines explain left out). */
  Vec2 last_step_ = Vec2{};
};

/**
 * Where the wanted attitude should go while levelling (deg): level where
 * the legs can hold it, and beyond that the part of the ground's tilt they
 * cannot take out, along the ground's own direction, never more than
 * max_tilt_deg.
 *
 *   T    = ground_deg - tuning.level_reference_deg     (the correction that
 *          would hold the reference on this ground)
 *   s0   = allocate_fraction(Legs, Points, T, Tuning, tuning.soft_zone_cm)
 *   Got  = s0 * clamp_axes(T, tuning.max_correction_deg)
 *   goal = level_reference_deg + clamp_total(T - Got, tuning.max_tilt_deg)
 *
 * With no per-axis clamp binding this is the plan's (1 - s0) T. Taking
 * the per-axis clamp into Got is a choice made here: a robot whose roll
 * correction is capped then plans to keep the roll it cannot remove,
 * rather than wanting a level it cannot reach.
 *
 * It depends only on G and the legs' reach, never on W, C or A, so it
 * cannot chatter against the loop. The limits are pulled in by the soft
 * zone so that, resting on the goal, the correction sits short of the
 * margin and Allocate's share stays 1. Legs must have been through
 * support_mask.
 */
Vec2 wanted_tilt_goal(const Vec2 &ground_deg, std::span<const LegReach> legs,
                      std::span<const ClearancePoint> points, const Tuning &tuning);

/** wanted_tilt_goal, with how much the legs must leave and what makes them. */
struct TiltGoal {
  /** wanted_tilt_goal's goal (deg). */
  Vec2 goal_deg = Vec2{};
  /** How much of the correction that would hold the reference the legs
   *  cannot give (deg, Euclidean): |T - Got|, before max_tilt_deg caps the
   *  goal. 0 inside reach. */
  Real short_deg = 0.0;
  /** What stops them: the allocation's limit where its share is under 1
   *  (allocate_reach, the limits pulled in by the soft zone), else
   *  AXIS_LIMIT where the per-axis clamp cut T, else None. */
  ReachLimit limit = ReachLimit::NONE;
};

TiltGoal wanted_tilt_goal_with_limit(const Vec2 &ground_deg, std::span<const LegReach> legs,
                                     std::span<const ClearancePoint> points, const Tuning &tuning);

/** wanted_tilt_goal's rule with the reach share s0 given (0..1) rather than
 *  found from the legs: the tests check it at any share with this. */
Vec2 wanted_tilt_goal_for_share(const Vec2 &ground_deg, Real share, const Tuning &tuning);

/**
 * The wanted attitude W, moved to its goal within a rate (deg/s) and an
 * acceleration (deg/s^2), both as Euclidean lengths over pitch and roll
 * together, arriving at rest without passing a goal that stands still.
 *
 * One tick(), with D = Goal - W, d = |D|, a = max_accel, v = max_rate:
 *  - the speed wanted along D is the most that can still stop on the goal
 *    in whole ticks: min(v, sqrt(a^2 dt^2 + 2 a d) - a dt); the velocity
 *    wanted is that along D (zero for d = 0);
 *  - the velocity moves towards the wanted one by at most a dt (as a
 *    vector), then is shortened to length v if longer;
 *  - W += velocity dt;
 *  - once d <= kRounding and the velocity is at most a dt long, W is the goal
 *    exactly and the velocity zero.
 * With max_accel <= 0 the velocity is the wanted one at once (a pure rate
 * limit, min(v, d / dt)); with max_rate <= 0 too, W jumps to the goal.
 * max_rate <= 0 with max_accel > 0 is an acceleration limit alone. The d of
 * the arrival test is the distance at the start of the tick.
 *
 * So the rate never exceeds max_rate, the velocity never changes by more
 * than max_accel dt in a tick, and from rest to a goal that stays put W
 * travels the straight line and stops on it. A goal that moves is chased
 * under the same limits.
 */
class TiltTarget {
public:
  /** W := Deg, at rest. */
  void reset(const Vec2 &deg) {
    wanted_ = deg;
    rate_ = Vec2{};
  }
  /** One tick; returns W (deg). */
  Vec2 tick(const Vec2 &goal_deg, Real dt, Real max_rate_deg_per_sec, Real max_accel_deg_per_sec2);
  /**
   * One tick of coming to rest where it can, whatever the goal: the
   * velocity is shortened by at most max_accel dt (to zero at once for
   * max_accel <= 0) and W moves on by it. At rest it stays at rest. For
   * a walk that must wait (a stance being changed under the base): it
   * stops as gently as it would at its goal, not dead.
   */
  Vec2 brake(Real dt, Real max_accel_deg_per_sec2);

  Vec2 get() const { return wanted_; }
  /** W's velocity (deg/s). */
  Vec2 get_rate() const { return rate_; }
  /** Within kTiltArrivedDeg of goal_deg and not moving. */
  bool has_arrived(const Vec2 &goal_deg) const {
    return length(goal_deg - wanted_) < kTiltArrivedDeg && nearly_zero(rate_, 1e-6);
  }
  /**
   * As good as there: within kTiltArrivedDeg of goal_deg and slower than
   * kTiltArrivedRateDegPerSec. For a goal that is a live estimate (the
   * ground's attitude, or a goal worked out from it): a real base's
   * attitude moves in its last digits for ever, W follows the goal with
   * it, and "not moving" never comes true.
   */
  bool is_near(const Vec2 &goal_deg) const {
    return length(goal_deg - wanted_) < kTiltArrivedDeg &&
           length(rate_) < kTiltArrivedRateDegPerSec;
  }

private:
  Vec2 wanted_ = Vec2{};
  Vec2 rate_ = Vec2{};
};

/**
 * The loop: the curb's structure, terrain feed-forward with a PI trim.
 *
 *   e     = (deadband(A.x() - W.x(), deadband_deg), deadband(A.y() - W.y(), ...))
 *   e_I   = e, or with a trim_deadband_deg of 0 or more the same error less
 *           that band (the lesser of it and deadband_deg) instead
 *   I    += integral_gain e_I dt, per axis, where allowed (below), then
 *           clamped to +-integral_max_deg per axis
 *   C_raw = feed_forward_gain (G - W) + I + proportional_gain e
 *
 * The deadband keeps the legs from hunting after the last tenth of a
 * degree while the ground moves under them. It also means that nothing
 * acts inside it: an integral wound up by a transient (the lag of a walk,
 * a knock) unwinds only until the error is back at the band's edge, and
 * the base is left resting there. So where the law knows the base is
 * standing still and about to rest it gives the integral a narrower band
 * (trim_deadband_deg), and the rest is on the wanted attitude. The
 * proportional term keeps the whole deadband either way.
 *
 * A nose-up error gives a positive pitch correction, which retracts the
 * front legs. C_raw is NOT clamped here: the law clamps per axis, slews
 * and allocates it.
 *
 * The integral moves on an axis only with integrate and dt > 0, and,
 * against a limit, only when its step is of the opposite sign to the last
 * C_raw on that axis: it never pushes further into a limit, and unwinds at
 * once. An axis is against a limit with saturated (the last allocation
 * could not give all of C: both axes), or when the last C_raw on that axis
 * was at or past tuning.max_correction_deg (that axis alone: the other goes
 * on trimming). The clamp is applied on every tick with dt > 0,
 * integrating or not.
 */
class LevelLoop {
public:
  void reset() { *this = LevelLoop(); }

  /** One tick; returns C_raw (deg). trim_deadband_deg under 0: the
   *  integral's band is the loop's. */
  Vec2 tick(const Vec2 &attitude_deg, const Vec2 &wanted_deg, const Vec2 &ground_deg, Real dt,
            bool integrate, bool saturated, const Tuning &tuning, Real trim_deadband_deg = -1.0);

  /**
   * A limit gave achieved_deg where asked_deg was asked (the allocation's
   * share of the slewed plane, at the legs' reach). The
   * integral gives up its own part of what was cut, per axis: it moves
   * by (achieved_deg - asked_deg) but only TOWARDS zero and never past
   * it. C_raw becomes the last tick's other two terms plus the new
   * integral.
   *
   * (Back-calculation, of the integral's own contribution only. What
   * the feed-forward asks beyond a limit is not the integral's to
   * cancel: an integral driven negative to make up for it would, when
   * the limit lets go, hold the correction short by that much until it
   * had integrated back. The plan words this "I is back-calculated to
   * the achieved s * C"; taken literally that stores the feed-forward's
   * excess and the slew's lag in the integral.)
   */
  void back_calculate(const Vec2 &asked_deg, const Vec2 &achieved_deg, const Tuning &tuning);

  /**
   * Start from a correction that is already applied, with no error:
   * I := clamp(correction_deg - feed_forward_gain (ground_deg - wanted_deg),
   * +-integral_max_deg), and C_raw := the feed-forward term plus that I. A
   * tick() straight after, with A = W, returns correction_deg (to within
   * the clamp): how an adopted plane and a resume go on without a step.
   */
  void start_from(const Vec2 &correction_deg, const Vec2 &wanted_deg, const Vec2 &ground_deg,
                  const Tuning &tuning);

  Vec2 get_integral() const { return integral_; }
  /** The last C_raw (deg). */
  Vec2 get_correction() const { return correction_; }

private:
  Vec2 integral_ = Vec2{};
  Vec2 correction_ = Vec2{};
  /** The last tick's Kff (G - W) + Kp e, for back_calculate. */
  Vec2 others_ = Vec2{};
};

/**
 * One tick of the correction's slew: the plane moves from from_deg towards
 * to_deg (both after the per-axis clamps), as a whole, no faster than the
 * actuators allow. Returns the new plane. In order:
 *
 *  1. Step = to_deg - from_deg, shortened to max_rate_deg_per_sec dt (Euclidean;
 *     no limit for max_rate_deg_per_sec <= 0).
 *  2. Each leg's move is rigid_offsets(From + Step) - rigid_offsets(From).
 *     out_rate_use = the largest |move| / (dt max_rate_cm_s) over every leg
 *     that counts and has max_rate_cm_s > 0: the share of its rate the plane
 *     asks of the busiest leg, measured here, before the next cut, and so
 *     able to pass 1. Above tuning.leg_rate_fraction the Step is scaled by
 *     leg_rate_fraction / out_rate_use.
 *     A leg the robot stands on counts for all of its move. A LIFTED leg
 *     (support false) counts only for the part of its move that takes it
 *     UP, and that it can make: both ends of the move held inside its
 *     travel (Allocate's own clamp) first. Where a lifted leg is changes
 *     nothing about the base's attitude; it is carried with the plane to
 *     keep its clearance, and only a leg late in coming UP loses any. One
 *     that is being let down, or that rests on its stop and is not moving
 *     at all, must not hold the whole plane back: carried far ahead of the
 *     legs that stand, it would be the busiest leg by far, and the
 *     correction would unwind at a fraction of what those legs can do. (A
 *     lifted leg let down faster than it can go is told so all the same,
 *     at its own rate: Law::step's g2.) And a lifted leg that stands
 *     above_cm[i] over where From has it (0 or more; empty: none does) is
 *     brought up only by what takes it past where it stands: a carried
 *     leg the law holds clear (LawState::held_cm) is not moved by the plane
 *     coming up to it.
 *  3. Soft zone: for each support leg moving towards a limit of the
 *     constraint set (Lo_i or Hi_i of allocate.hpp, extra_margin_cm
 *     0) with less than tuning.soft_zone_cm to go from where From puts it
 *     (d, 0 or more), f_i = kSoftZoneFloor + (1 - kSoftZoneFloor) d /
 *     soft_zone_cm. The Step is scaled by the least f_i.
 *
 * The plane stays rigid: every cut scales the whole Step. out_limited
 * says a RATE cut it (1 or 2): the legs are going as fast as they may,
 * and the law holds its integral meanwhile. The soft zone's taper is not
 * reported: it slows the last of every approach to a limit for many
 * ticks, and an integral held all that while could not trim a leg that
 * rests at the zone's edge (where the wanted tilt is planned to leave
 * it). With dt <= 0: from_deg, use 0, not limited.
 * tuning.leg_rate_fraction <= 0 means no leg-rate cut (the formula would
 * stop the plane for good) and soft_zone_cm <= 0 no taper. A leg is moving
 * towards a limit when its move, after the leg-rate cut, is over kRounding.
 * Legs must have been through support_mask.
 */
Vec2 slew_correction(std::span<const LegReach> legs, const Vec2 &from_deg, const Vec2 &to_deg,
                     Real dt, Real max_rate_deg_per_sec, const Tuning &tuning, Real &out_rate_use,
                     bool &out_limited, std::span<const Real> above_cm = std::span<const Real>());

/**
 * How fast (deg/s) the legs the robot stands on can turn the correction
 * plane along dir_deg (a direction over pitch and roll; its length does not
 * matter): the plane's own rate, tuning.max_correction_rate_deg_per_sec, and no
 * faster than keeps the busiest of those legs within tuning.leg_rate_fraction
 * of its max_rate_cm_s (rigid_offsets of a degree along dir_deg gives each
 * leg's cm per degree). The legs that count are the support legs (every
 * leg when none stands): a lifted leg holds the plane back only while it
 * is being brought up (slew_correction), which is not what the ground can
 * be followed at in general. 0: nothing limits it (no plane rate, and no
 * counting leg with a rate, or no leg_rate_fraction), or dir_deg is zero.
 * Legs must have been through support_mask. What the speed cap takes for
 * the rate the ground may turn at.
 */
Real plane_rate_deg_per_sec(std::span<const LegReach> legs, const Vec2 &dir_deg,
                            const Tuning &tuning);

/**
 * The seat's trim (deg; positive pitches the seat nose up against the
 * chassis): what the level assist adds to the seat's own tilt, on a robot
 * whose seat tilts. It has two parts.
 *
 * The SHARE is the part of the rider's wanted pitch that is held in the
 * seat rather than in the base: the pitch the rider prefers, and the tilt
 * a slope past the legs' reach leaves the base with, taken back out. It
 * is a deliberate change of the rider's attitude, so the law moves it
 * within the tilt policy (Law::step) and gives it here.
 *
 * The COVER is of the base's pitch error while the legs catch the ground
 * up: answer_deg, how far nose up of where it is wanted the base will be,
 * by the ground's doing, when the seat's command lands (the law works it
 * out: Law::step, step 4). The seat takes it out, and the legs, bringing
 * the base to where it is wanted, take the cover away again by
 * themselves. Roll has no seat axis.
 *
 *   cover  = cover_error ? -deadband(answer_deg, kSeatTrimDeadbandDeg) : 0
 *   target = clamp(share_deg + cover, max(low_deg, -seat_trim_max_deg),
 *                                    min(high_deg, seat_trim_max_deg))
 *   trim moves to target by at most seat_trim_rate_deg_per_sec dt
 *
 * low_deg (0 or less) and high_deg (0 or more) are the seat's own room about
 * where the rider has it. A rate of 0 holds the trim where it is. Turning
 * the trim into a seat joint command is the plant's.
 */
class SeatTrim {
public:
  /** The cover's own tuning (the law reads it; a test or the dry run
   *  may change it). */
  SeatCoverTuning cover;

  /** Forget (the tuning stays). */
  void reset() {
    const SeatCoverTuning kept = cover;
    *this = SeatTrim();
    cover = kept;
  }
  /** The trim has become part of the seat's own command (a fold): it is
   *  zero now, with no motion. */
  void zero() {
    trim_ = 0.0;
    behind_ = false;
  }
  /** The seat carries trim_deg as an offset already (one taken back out
   *  of its own command, or left on it): gone on from, with no motion. */
  void set(Real trim_deg) {
    trim_ = trim_deg;
    behind_ = false;
  }
  /** One tick; returns the trim (deg). */
  Real tick(Real share_deg, Real answer_deg, bool cover_error, Real low_deg, Real high_deg, Real dt,
            const Tuning &tuning);
  Real get() const { return trim_; }
  /** The last tick's rate held the trim short of its target. */
  bool is_behind() const { return behind_; }

private:
  Real trim_ = 0.0;
  bool behind_ = false;
};

/** What the drive-speed cap is told each tick. */
struct SpeedCapInputs {
  /** The size of A - W (deg, Euclidean, no deadband). */
  Real error_deg = 0.0;
  /** The slope the robot stands on (deg): the terrain estimate's
   *  inclination. What the legs will have to turn the correction by
   *  when that slope ends. */
  Real slope_deg = 0.0;
  /** How fast the terrain estimate moved over this tick (deg/s, pitch
   *  and roll), and whether that is the ground's doing: not on a tick
   *  that reseeded the estimate, nor while the legs' own baselines move
   *  (a stance being changed turns it with the ground standing still). */
  Vec2 ground_rate_deg_per_sec = Vec2{};
  bool ground_rate_known = false;
  /** How far apart the legs the robot stands on are (cm; standing_span_cm):
   *  a break in the ground has passed under the robot once it has moved
   *  that far. */
  Real span_cm = 0.0;
  /** How fast the legs can turn the correction (deg/s;
   *  plane_rate_deg_per_sec); 0: nothing limits them. */
  Real legs_deg_per_sec = 0.0;
  /** The chassis' speed over the ground as measured (cm/s). */
  Real speed_cm_s = 0.0;
  /** The speed the rider's stick asks of the drive, before any scale
   *  (cm/s, 0 or more); negative where the drive cannot say (it is then
   *  taken from the speed there is, over the scale the drive has had
   *  time to answer). */
  Real asked_speed_cm_s = -1.0;
  /** How fast the chassis is turning about the vertical (deg/s): on a
   *  slope that swings the ground from pitch into roll in the chassis'
   *  own frame, which going slower does nothing for. */
  Real yaw_rate_deg_per_sec = 0.0;
  /** The legs are stopped with the base beyond the tilt policy. */
  bool past_reach = false;
  /** A wheel the stance carries off the ground bears on it
   *  (Clearance::is_bearing): the slowest there is, until it is clear. */
  bool carried_bears = false;
  /** How fast the ground moved over this tick as the gate lets it be
   *  read (deg/s, pitch and roll: GroundGate's value, before the
   *  terrain estimate's low-pass), and whether that is the ground's
   *  doing (as ground_rate_known). Where a break shows first. */
  Vec2 seen_rate_deg_per_sec = Vec2{};
  bool seen_rate_known = false;
  /** The most the ground can turn per cm travelled (deg/cm): the
   *  sharpest break it is followed through, over the standing legs'
   *  span. The first sign of a break is taken for no more. 0: no bound. */
  Real max_turn_deg_per_cm = 0.0;
  /** A speed (cm/s) the drive is to be kept under, whatever the ground
   *  does: what the roll a three-point robot still carries allows
   *  (CarryLimit::hold_speed_cm_s). 0 or less: none. */
  Real hold_speed_cm_s = 0.0;
};

/**
 * The drive-speed cap: a scale on the rider's stick, 1 down to
 * tuning.min_speed_scale and never 0.
 *
 * WHAT IT SLOWS FOR. The legs take a turn of the ground out by turning the
 * correction, at no more than their own rate; what the ground turns
 * faster than that, the rider gets. The ground turns under the robot only
 * as the robot moves over it -- by its speed times the ground's curvature
 * -- so the drive is slowed until the ground turns at a rate the legs can
 * follow:
 *
 *   Follow = min(cap.follow_max_deg_per_sec, cap.follow_share * legs_deg_per_sec)
 *            (the first alone with no leg rate known)
 *
 * The scale is the least of these terms, each from 1 down to the floor:
 *  - THE TURN NOW: with Turn the low-pass (cap.turn_filter_seconds) of
 *    ground_rate_deg_per_sec (towards zero on a tick it is not known):
 *    Driven * Follow / |Turn|. Driven is the scale as the drive has had
 *    time to answer it (a first-order lag, cap.drive_lag_seconds): the
 *    ground turns in proportion to the speed, so that is the scale at
 *    which it would turn at Follow. (Over 1, and so nothing, while the
 *    ground turns slower than that at the speed there is.)
 *    Two things are kept out of Turn, because going slower does nothing
 *    for either. What the chassis' own turning about the vertical swings
 *    the slope by in its frame (slope_deg times the yaw rate in rad/s) is
 *    taken off the rate's size: a start across a slope that kicks the
 *    heading round is not a break in the ground. And the rate is taken up
 *    only while the speed asked of the drive, and the speed there is, are
 *    steady (cap.steady_ask_cm_s2, cap.steady_speed_cm_s2 and what follows
 *    them): a drive changing speed pitches the body, and the cap must not
 *    answer the pitch of its own braking, or of a start.
 *  - THE SLOPE'S END, only with cap.slope_end (off: a steady slope costs
 *    nothing): the robot is levelled on a slope of slope_deg, and
 *    where that slope ends the ground comes back to level within one
 *    span's travel: it will turn slope_deg / span_cm for every cm. That is
 *    the one turn of the ground that can be known before it comes, so the
 *    speed it can be followed at, exit_speed_ = Follow * span_cm / slope_deg,
 *    is kept to from the start: exit_speed_ / free_speed_. (The slope counts
 *    as steep as it has been until the robot has moved
 *    cap.slope_held_spans spans on from there: half way through its end the
 *    slope left is half, and so is the way left to lose it in, so the
 *    drive is not let go into the break.) free_speed_ is the
 *    speed the rider's stick is asking for: the low-pass
 *    (cap.free_speed_filter_seconds) of |speed_cm_s| / Driven, taken only while
 *    the robot moves (cap.min_speed_cm_s) -- the speed as measured, so a
 *    robot that is not getting the speed its stick asks (a drive at its
 *    torque limit on a steep ramp) is not slowed for a speed it does not
 *    have. No such term standing still, on level ground, or with no span.
 *  - THE FIRST SIGN OF A BREAK (cap.early_held_spans over 0): the same
 *    turning read where it shows first -- seen_rate_deg_per_sec, less the
 *    chassis' own swing, low-passed over cap.early_filter_seconds, taken up
 *    only while the drive is asked steadily, as the turn above. From
 *    cap.early_start_share of Follow (with the drive asked steadily) it is
 *    kept as a turn per cm travelled -- the largest read within
 *    cap.early_open_seconds of that first sign, read as it comes -- and the
 *    scale is Follow over (that turn times free_speed_), and no less than
 *    cap.early_min_scale: the speed at which that break turns the ground at
 *    the legs' rate, as far down as a first sign is trusted. It stands until the
 *    robot has moved cap.early_held_spans spans on from the first sign. The
 *    turn above arrives at the same figure a third of a second later (two
 *    low-passes on); at a robot's full speed that is half a span.
 *  - A SPEED TO KEEP UNDER (hold_speed_cm_s over 0): hold_speed_cm_s over
 *    free_speed_.
 *  - THE ERROR, as a backstop for what those two do not see: 1 at
 *    error_deg <= speed_cap_error_deg, the floor at speed_cap_error_full_deg or
 *    more, a straight line between.
 *  - PAST REACH: the floor outright with past_reach; and with
 *    carried_bears, a carried wheel on the ground.
 * Standing at a limit is no reason to be slow, and nothing here looks at
 * how much reach is left: a steady slope at the very end of the legs'
 * travel is driven at its exit_speed_ like any other.
 *
 * free_speed_ is the speed the rider's stick asks for: asked_speed_cm_s where
 * the drive says, else the estimate above (the slope's-end term's).
 *
 * The scale falls towards that at cap.fall_per_sec -- and no faster than
 * brakes the robot at cap.brake_cm_s2 (cap.brake_cm_s2 / free_speed_ per s), nor
 * than closes the gap in cap.fall_seconds -- and rises at
 * tuning.speed_scale_rise_per_sec. It starts at 1. The floor is
 * clamp(min_speed_scale, 0.01, 1): a tuning of 0 still leaves a crawl.
 *
 * IT SLOWS, IT NEVER STOPS. The drive it asks is a speed loop, and a loop
 * asked for much less than the speed the robot has brakes through what
 * was asked. So the scale is never under the one that asks for a share
 * of the speed there is, (speed_cm_s (1 - cap.lead_share) - cap.lead_cm_s) /
 * free_speed_ (1 at most): the drive is led down, in proportion, and a robot
 * that has run away far past what its stick asks (down the far side of a
 * crest) is slowed from the speed it has, not from the speed it was
 * asked.
 *
 * And what is given out (Get) is that scale less cap.overspeed_gain times
 * the share by which the robot is going FASTER than its stick asks, at
 * once and only while it is (never under the floor; only where the drive
 * says what is asked): a robot run away by gravity is braked towards what
 * was asked in proportion to how far past it is, which fades as it comes
 * back, so it is never braked through it. The excess counts from a band
 * past the ask (cap.overspeed_band_share, cap.overspeed_band_cm_s), and not
 * until cap.overspeed_settle_seconds after the stick's own ask last
 * changed: a start's overshoot is the drive's, and a speed that wanders
 * by a part in fifty is not a run-away.
 *
 * WHAT IT CANNOT DO. It reacts: a break the robot meets at speed from
 * level ground (nothing levelled yet, so nothing known to end) has turned
 * the ground for a tick or two before anything here moves, and the drive
 * takes as long again to slow. On a robot standing on two axles the first
 * sign of a break is the base's own pitch, when the leading axle is on it;
 * no leg meets it sooner. Slowing early for those takes looking ahead.
 */
class SpeedScale {
public:
  /** Its own tuning; a test or the dry run may change it. */
  SpeedCapTuning cap;

  /** Forget (the tuning stays): full speed. */
  void reset() {
    const SpeedCapTuning kept = cap;
    *this = SpeedScale();
    cap = kept;
  }
  /** One tick; returns the scale. */
  Real tick(const SpeedCapInputs &in, Real dt, const Tuning &tuning);
  /** One tick with nothing to cap for: the scale rises towards 1. */
  Real relax(Real dt, const Tuning &tuning);
  Real get() const { return out_; }
  /** The speed the rider's stick is taken to ask for (cm/s), the
   *  ground's turning rate as filtered (deg/s), and the last tick's
   *  Follow (deg/s) and exit_speed_ (cm/s; 0: no such term). */
  Real get_free_speed_cm_s() const { return free_speed_; }
  Vec2 get_turn_deg_per_sec() const { return turn_; }
  Real get_follow_deg_per_sec() const { return follow_; }
  /** How far the ground's turning is being taken up (0..1). */
  Real get_steady() const { return steady_; }
  Real get_exit_speed_cm_s() const { return exit_speed_; }
  /** The turn per cm kept of a break's first sign (deg/cm; 0: none). */
  Real get_held_turn_deg_per_cm() const { return held_turn_per_cm_; }

private:
  /** The scale as its terms and rates leave it, and what is given out:
   *  that, less what a robot running past its stick's ask takes off. */
  Real scale_ = 1.0;
  Real out_ = 1.0;
  Real driven_ = 1.0;
  Real free_speed_ = 0.0;
  Vec2 turn_ = Vec2{};
  Real follow_ = 0.0;
  Real exit_speed_ = 0.0;
  /** The speed asked of the drive at the last tick (cm/s), and how far
   *  the ground's turning is taken up (0..1: cap.steady_ask_cm_s2). */
  Real last_asked_cm_s_ = 0.0;
  Real last_speed_cm_s_ = 0.0;
  bool has_asked_ = false;
  Real steady_ = 1.0;
  /** The steepest the slope has been of late (deg), and how far the
   *  robot has moved since it was (cm). */
  Real steepest_ = 0.0;
  Real since_steepest_cm_ = 0.0;
  /** The ground's turning where it shows first, low-passed (deg/s); the
   *  largest turn per cm kept of it (deg/cm), and how far the robot has
   *  moved since a tick last read as much (cm). */
  Real early_ = 0.0;
  Real held_turn_per_cm_ = 0.0;
  Real since_held_cm_ = 0.0;
  Real since_held_seconds_ = 0.0;
  /** The stick's own ask at the last tick (cm/s), and how long it has
   *  stood (s: the over-speed term waits cap.overspeed_settle_seconds). */
  Real last_free_speed_cm_s_ = 0.0;
  bool has_free_speed_ = false;
  Real since_stick_seconds_ = 1.0e6;
};

/** What CarryLimit is told each tick. */
struct CarryInputs {
  /** The most correction per axis the robot may carry at all (deg, 0 or
   *  more): the tuning's limits as the law counts them. */
  Vec2 full_deg = Vec2{};
  /** The correction that would hold the reference on this ground (deg). */
  Vec2 needed_deg = Vec2{};
  /** The chassis' speed over the ground (cm/s). */
  Real speed_cm_s = 0.0;
  /** The speed the rider's stick asks of the drive (cm/s; negative where
   *  the drive cannot say). The three-point rule goes by the larger of
   *  this and the speed there is: a robot held to a crawl while its
   *  roll is eased out would otherwise keep the roll its crawl allows,
   *  and the crawl that roll allows, for good. */
  Real asked_speed_cm_s = -1.0;
  /** How far apart the standing legs are (cm; standing_span_cm), and how
   *  fast they turn the correction about each axis (deg/s;
   *  plane_rate_deg_per_sec along pitch and along roll; 0: not limited). */
  Real span_cm = 0.0;
  Vec2 legs_deg_per_sec = Vec2{};
  /** A roll correction stands this robot on three points: roll reaches
   *  some of the legs it stands on and not others. */
  bool three_point = false;
  /** The limits may rise: the base is moving steadily (it is not being
   *  braked or driven off hard, nor has it just been). */
  bool may_rise = true;
  /** The correction the legs carry now (deg): the first tick's limits
   *  are no less than it (within full_deg), so that a correction taken up
   *  on the move (a hand-back's plane) is walked down, not cut. */
  Vec2 carried_deg = Vec2{};
  /** The ground's roll as the terrain estimate has it (deg; needed_deg.y()
   *  is this less the reference's roll), where it is known; where not,
   *  the three-point rule's dead band goes by needed_deg alone. */
  Real ground_roll_deg = 0.0;
  bool ground_roll_known = false;
};

/**
 * How much correction the robot may carry at the speed it has, per axis
 * (deg): CarryTuning's two rules, as limits the law holds its correction
 * inside in place of the tuning's own. Each tick:
 *
 *   V       = the larger of |speed_cm_s| and its low-pass (speed_filter_seconds)
 *   target  = full_deg, per axis; then
 *   crest   : target_axis = min(target_axis, LegsDegPerSec_axis crest_share T),
 *             T the time the robot takes over what is left of span_cm
 *             after V crest_lag_seconds, braked from V by crest_brake_cm_s2 and
 *             no slower than the speed scale's floor of V
 *             (crest; an axis with no leg rate, no span, or V under
 *             kQuietSpeedCmS is not limited)
 *   3 point : with three_point (the robot's and the rule's), target[1] = 0
 *             while the roll is OUT for the speed: out from
 *             three_point_none_cm_s up, in again from three_point_full_cm_s down,
 *             between them as it was (the speed being asked_speed_cm_s where
 *             the drive can say, or V less a start's overshoot,
 *             three_point_overshoot, where that is more; V alone where it
 *             cannot); and 0 while
 *             roll is not engaged: engaged from |needed_deg.y()| >=
 *             roll_engage_deg until it is under roll_let_go_deg (until the
 *             robot has moved roll_spot_cm from where the ground's roll last
 *             read with no roll carried, the roll needed is counted from
 *             that reading: CarryTuning::roll_spot_cm)
 *   rising  : without may_rise an axis' target is no more than the limit
 *             it has; nor is a three-point robot's roll target while it
 *             is coming down to what its stick asks (it is being slowed):
 *             faster than asked_speed_cm_s by more than kQuietSpeedCmS, and
 *             not "there" -- it is there once it is within kQuietSpeedCmS
 *             of the ask, and stays so until the ask is kQuietSpeedCmS
 *             under what it was when the robot was last there, or the
 *             robot is more than three_point_overshoot over the ask
 *
 * (a three-point robot's roll limit goes to its target at once on the
 * tick roll becomes engaged, where it may rise), and otherwise
 * the limits move to the target within the tilt policy's rate and
 * acceleration (TiltTarget, both axes together): what they take out of the
 * correction, or give back, turns the rider, and that is a deliberate
 * change of the rider's attitude like any other. The first tick takes the
 * target whole. Nothing here knows why the law is at a limit: a limit
 * under the tuning's is "eased", not "at reach".
 */
class CarryLimit {
public:
  /** Its own tuning; a test, the dry run or the shell may change it. */
  CarryTuning tuning;

  /** Forget (the tuning stays): the next tick takes its target whole. */
  void reset() {
    const CarryTuning kept = tuning;
    *this = CarryLimit();
    tuning = kept;
  }
  /** One tick; returns the limits (deg, 0 or more per axis). */
  Vec2 tick(const CarryInputs &in, Real dt, const Tuning &law_tuning);
  Vec2 get() const { return limit_.get(); }
  bool is_seeded() const { return seeded_; }
  /** Roll is being corrected at all (the three-point rule's hysteresis). */
  bool is_roll_engaged() const { return roll_engaged_; }
  /** The three-point rule has the roll out for the speed (or on its way
   *  out: the limit is walked there). */
  bool is_roll_out() const { return three_point_ && roll_out_; }
  /**
   * The speed (cm/s) a three-point robot may be driven at while its roll
   * is being eased out for the speed and it still carries
   * roll_correction_deg of it: three_point_full_cm_s, the most it may go at
   * with roll on. 0: no such limit (not that kind of robot as of the
   * last tick, the roll not out for the speed, the rule or hold_speed
   * off, or the roll under roll_clear_deg).
   */
  Real hold_speed_cm_s(Real roll_correction_deg, Real full_roll_deg) const;

private:
  TiltTarget limit_;
  bool seeded_ = false;
  bool roll_engaged_ = false;
  bool three_point_ = false;
  /** The three-point rule has the roll out for the speed. */
  bool roll_out_ = false;
  /** Roll was engaged at the last tick. */
  bool was_roll_engaged_ = false;
  /** The robot has been at the speed its stick asks and is not coming
   *  down to it since (the "rising" rule), and what was asked when it
   *  was last there (cm/s). */
  bool at_asked_ = false;
  Real at_asked_cm_s_ = 0.0;
  /** The ground's roll as last read with no roll carried (deg), and how
   *  far the robot has moved since (cm). */
  Real free_ground_roll_ = 0.0;
  bool has_free_ground_ = false;
  Real moved_cm_ = 0.0;
  Real speed_ = 0.0;
  bool has_speed_ = false;
};

/** What Clearance is told each tick, beside the legs. */
struct ClearInputs {
  /** The ground under the standing legs as the gate lets it be read (deg;
   *  GroundGate's value: pitch, roll), and whether a change of it since
   *  the last tick is the ground's doing: a valid attitude, not on a tick
   *  that seeded the estimate afresh, nor while the legs' own baselines
   *  move (SpeedCapInputs::seen_rate_known's rule). */
  Vec2 ground_deg = Vec2{};
  bool ground_known = false;
  /** How fast the chassis moves along its own forward axis (cm/s, signed:
   *  negative backing), and whether that is measured. */
  Real forward_cm_s = 0.0;
  bool forward_known = false;
  /** How fast it turns about the vertical (deg/s; the sign does not
   *  matter): on a slope that swings the ground from roll into pitch in
   *  the chassis' frame, which is not a break. */
  Real yaw_rate_deg_per_sec = 0.0;
  /** The sharpest break the ground's reading is followed through whole
   *  (deg; GroundTuning::break_deg): the ground is taken to turn no more
   *  than that over the standing legs' span. 0 or less: no bound. */
  Real max_break_deg = 0.0;
  /** The correction plane and ride-height shift the legs carry (deg, cm):
   *  for the clearance a carried leg has by the law's own count. */
  Vec2 correction_deg = Vec2{};
  Real ride_cm = 0.0;
  /** A stance is being changed under the legs, or a baseline moves: a
   *  wheel being set down is not a carried wheel that has met the ground. */
  bool stance_moving = false;
  /** How far the attitude is believed to be the ground's (0..1;
   *  GroundGate::get_trust): under it (ClearTuning::bear_min_trust) a
   *  carried wheel that bears is the body pitching onto it. */
  Real body_trust = 1.0;
};

/**
 * Keeping a carried wheel off the ground: what the plane through the
 * standing legs does not say about the ground under a wheel that is carried
 * (ClearTuning says why each part is there). It keeps, and gives each
 * carried leg as LegReach::ground_rise_cm (Apply, added to what the leg
 * already has there: the law's own count of the joints' sag):
 *
 * THE GROUND AHEAD. With P the ground's pitch under the standing legs (deg,
 * nose up) and x the travel along the chassis' forward axis, the slope
 * dP/dx (deg/cm) is read each tick the robot travels (faster than
 * ahead_min_speed_cm_s, with the ground's reading and the travel both known):
 * this tick's change of P -- less what the chassis' own turning can have
 * swung in from the roll, |roll| times the yaw turned, in rad -- over this
 * tick's signed travel, kept within +-max_break_deg over the span and low-passed over
 * ahead_window_cm of travel. It is a property of the ground, whichever way
 * the robot is going: positive where the grade steepens along +x (a foot,
 * a valley: concave), negative over a crest. A BREAK is in progress from
 * the tick max(0, dP/dx) times the standing legs' span along x (the whole
 * angle of a break that passes under them in one span) reaches
 * ahead_start_deg -- and, with ahead_min_rise_cm, the plane has since turned the
 * break's way by that much rise over the span (a lip under one pair of
 * wheels reads as sharply, and turns the plane by no more than its own
 * height) --, until it is back under ahead_end_deg. While it is, PEAK is
 * the largest that angle has read in it, TURNED how far P has moved the
 * break's way since it began (0 or more) and SINCE how far the robot has
 * travelled in it (cm); and the ground beyond the standing legs on the side
 * the robot is travelling TOWARDS is taken to be steeper than the plane
 * through them by
 *
 *     Ahead = max(0, min(PEAK - TURNED, PEAK (1 - SINCE / span), NOW + ahead_end_deg))
 *
 * (deg; 0 outside a break): the part of the break that has yet to pass under
 * the robot, and (with ahead_min_rise_cm) never more than the reading stands
 * at NOW, by more than it may fall before the break is taken for over (a
 * break still passing under the robot still turns the plane as fast; a
 * reading that has fallen is of something already behind). The first two say the same of
 * a break read exactly; the second is there
 * because PEAK is the largest of a reading that has noise on it, and what it
 * reads over the break by would otherwise stand as "still to come" when the
 * whole break is behind: a break is past once the robot has travelled its
 * span. (A ground still turning as much three ahead_window_cm past that, where
 * the low-pass no longer carries the break that is behind, is taken for
 * another break, from there.) A leg
 * carried beyond the standing legs on that side, by Lever cm along x past
 * the furthest of them, has the ground Lever tan(Ahead) nearer. A robot
 * that stops on a break keeps what it has read; one that turns back
 * starts again from nothing (what is then behind it is ground it came
 * over, and the wheels it carries there were clear of it). Legs must have
 * been through support_mask; with no standing legs apart along x
 * (kGroundSpanMinCm) there is no reading. A crest takes nothing: the ground
 * falls away from the plane on both sides. A ground that curves on for
 * longer than the standing legs' span reads as one break after another, each
 * all but past as the next begins: what lies ahead on a long curve is taken
 * for less than it is.
 *
 * A CARRIED WHEEL THAT BEARS. A leg that does not stand, with a load known
 * (load_n 0 or more) of at least bear_min_n and bear_share of the legs' loads
 * together, BEARS: for as long as it does (and no stance is being moved
 * under the legs), FOUND for that leg rises at bear_rise_cm_per_sec -- on the
 * tick it first bears, from what the law's own count gives the leg over
 * tuning.min_lifted_clearance_cm (its baseline_clearance_cm less its
 * ground_rise_cm as given, less what the plane and ride height ask of it
 * beyond its travel), so that the allocation's limit binds at once -- and
 * no further than the leg's whole baseline_clearance_cm. While it does not
 * bear, FOUND falls with every cm travelled: by bear_forget_cm_per_cm, or, where
 * that is sooner, to nothing over the travel that brings the standing legs
 * onto that ground and past it (the leg's lever beyond them and
 * bear_forget_spans of their span); a robot that stands keeps it. A leg that
 * stands has none. is_bearing says any does: the drive is then asked for
 * its slowest. With the attitude not believed to be the ground's
 * (body_trust under bear_min_trust: a base braked hard, pitching onto the
 * wheels it carries) a load says nothing: a body transient is not ground.
 *
 * dt <= 0: nothing moves.
 */
class Clearance {
public:
  /** Its own tuning; a test, the dry run or the shell may change it. */
  ClearTuning tuning;

  /** Forget (the tuning stays). */
  void reset() {
    const ClearTuning kept = tuning;
    *this = Clearance();
    tuning = kept;
  }
  /** One tick. Legs as the allocation will have them (through
   *  support_mask), each carried leg's ground_rise_cm what the law already
   *  counts for it. */
  void tick(std::span<const LegReach> legs, const ClearInputs &in, Real min_lifted_clearance_cm,
            Real dt);
  /** Each carried leg's ground_rise_cm, with what is kept here added. */
  void apply(std::span<LegReach> legs) const;

  /** The part of a break still ahead (deg, 0 or more), which way the
   *  robot was travelling when it was read (+1 forward, -1 backing, 0 not
   *  yet), and the ground's slope dP/dx as filtered (deg/cm). */
  Real get_ahead_deg() const {
    const Real span_cm = span_ ? stand_max_x_ - stand_min_x_ : 0.0;
    if (!tuning.ahead || !in_break_ || !(span_cm > 0.0)) {
      return 0.0;
    }
    const Real left = min(peak_deg_ - turned_deg_, peak_deg_ * (1.0 - since_cm_ / span_cm));
    // (With the bound on what is believed: no more than the reading stands at now, and what it
    // may be off by before the break is taken for over. Without: as it was.)
    return max(0.0, tuning.ahead_min_rise_cm > 0.0
                        ? min(left, now_deg_ + max(0.0, tuning.ahead_end_deg))
                        : left);
  }
  Real get_way() const { return way_; }
  Real get_turn_deg_per_cm() const { return turn_per_cm_; }
  bool is_in_break() const { return tuning.ahead && in_break_; }
  /** What the break reads as now (deg; 0 outside one). */
  Real get_break_now_deg() const { return is_in_break() ? now_deg_ : 0.0; }
  /** A carried leg bears now; and how far the ground is taken higher
   *  under leg Index for it (cm). */
  bool is_bearing() const { return tuning.bearing && bears_; }
  Real get_found_cm(int index) const {
    return tuning.bearing && has(found_cm_, index) ? found_cm_[index] : 0.0;
  }

private:
  Real prev_pitch_ = 0.0;
  bool has_pitch_ = false;
  Real way_ = 0.0;
  Real turn_per_cm_ = 0.0;
  bool in_break_ = false;
  Real peak_deg_ = 0.0;
  Real turned_deg_ = 0.0;
  Real since_cm_ = 0.0;
  /** What the break reads as on the last tick it was read (deg). */
  Real now_deg_ = 0.0;
  /** A reading that has reached ahead_start_deg and is not yet believed
   *  (ClearTuning::ahead_min_rise_cm): its largest, how far the plane has
   *  turned its way and how far the robot has travelled since. */
  bool candidate_ = false;
  Real cand_peak_deg_ = 0.0;
  Real cand_turned_deg_ = 0.0;
  Real cand_since_cm_ = 0.0;
  /** The standing legs' ends along x as of the last tick (cm). */
  Real stand_min_x_ = 0.0;
  Real stand_max_x_ = 0.0;
  bool span_ = false;
  LegValues found_cm_;
  /** How fast each leg's FOUND is forgotten (cm per cm travelled), as of when it last bore. */
  LegValues forget_per_cm_;
  FixedVector<bool, kMaxLegs> bearing_;
  /** Each has borne ever since the first tick: the robot stands on it. And how long (s) it has not
   *  of late, as far as its load was to be believed. */
  FixedVector<bool, kMaxLegs> stood_on_;
  LegValues clear_seconds_;
  bool bears_ = false;
};

/**
 * At rest: once the chassis has been slower than kQuietSpeedCmS with the
 * error under settle_error_deg, the stick still and may_rest, for
 * settle_seconds without a break, it is quiet -- the law then freezes the
 * integral and writes nothing, so the position servos simply hold. It
 * wakes (and the count starts again) when the error reaches wake_error_deg,
 * the stick moves, the chassis moves at kQuietSpeedCmS or more, or may_rest
 * falls. Between settle_error_deg and wake_error_deg a count under way is
 * broken but a quiet already reached is kept. (This timer and
 * Divergence's count as run a hair, kRounding, early: ten ticks of 0.1 s do
 * not quite add up to 1.)
 */
class Quiet {
public:
  void reset() { *this = Quiet(); }
  /**
   * One tick; returns whether it is quiet. error_deg is the size of A - W
   * (deg, Euclidean, no deadband); may_rest is the law's leave (the
   * wanted tilt has arrived at its goal, and no leg's baseline is being
   * moved under it).
   */
  bool tick(Real speed_cm_s, Real error_deg, bool stick, bool may_rest, Real dt,
            const Tuning &tuning);
  bool is_quiet() const { return quiet_; }

private:
  Real settled_seconds_ = 0.0;
  bool quiet_ = false;
};

/**
 * The mark of a sign or geometry error: the error is large, does not
 * come back, and the base has been moving WITH the legs' correction
 * where a correction should move it the other way.
 *
 * An EPISODE runs while counts and error_deg > kDivergenceErrorDeg. In it:
 *  - a timer runs, and the worst error since it started is kept. Both
 *    start again when the error has come back kDivergenceReliefDeg from
 *    the worst (a kick being taken out; the count then starts again from
 *    that tick, its error the new worst);
 *  - the evidence is summed: each tick, how far the attitude moved along
 *    the direction the correction moved in (deg, signed; nothing on a
 *    tick the correction stood still). A base wired the right way moves
 *    AGAINST its correction, so the sum goes negative; one wired
 *    backwards moves with it, degree for degree. The correction meant
 *    is the one the joints have made (measured_correction): joints move
 *    after the ground that made the law move them, so a ground that
 *    steps does not coincide with its own answer.
 * The episode ends, and timer, worst and evidence are forgotten, when
 * counts is false or the error is at or under kDivergenceErrorDeg.
 * Diverged, and it stays so until Reset, once the timer has reached
 * tuning.fault_seconds with the evidence at kDivergenceWithLegsDeg or more.
 *
 * Why the evidence, and not the plan's "growing ... while unsaturated and
 * not rate-limited": with the terrain feed-forward a base wired backwards
 * runs away at the correction's full rate and is on a limit within a
 * second, so it is rate-limited all the way and then stands still. Read
 * as a steady state it is exactly a slope past a limit, which is
 * nobody's fault (a correction held at its per-axis limit on a steep
 * cross fall leaves a large steady error for good). Only how it got
 * there tells the two apart. The law counts the ticks whose allocation
 * gave the whole plane (Fraction 1), rate-limited or not.
 *
 * What it cannot tell apart from a fault: ground that turns faster than
 * the legs can follow for a degree or more while the error is already
 * over kDivergenceErrorDeg, ending past the tilt policy on a limit that
 * is not the legs' reach. That takes a slope well past fault_tilt_deg, or
 * a robot that moves without its speed being said (Inputs::speed_cm_s 0):
 * the ground turning under it is then followed only slowly (GroundGate).
 */
class Divergence {
public:
  void reset() { *this = Divergence(); }
  /** One tick; returns whether it has diverged. error_deg is the size of
   *  A - W (deg, Euclidean, no deadband); attitude_deg is A and
   *  correction_deg the correction the joints have made (deg). */
  bool tick(Real error_deg, const Vec2 &attitude_deg, const Vec2 &correction_deg, bool counts,
            Real dt, const Tuning &tuning);
  bool has_diverged() const { return diverged_; }

private:
  Real seconds_ = 0.0;
  Real worst_ = 0.0;
  Real with_legs_deg_ = 0.0;
  Vec2 last_attitude_deg_ = Vec2{};
  Vec2 last_correction_deg_ = Vec2{};
  bool has_last_ = false;
  bool diverged_ = false;
};
/**
 * How fast the chassis moves over the ground and turns about the vertical,
 * from readings of where it is -- each with THE TIME IT WAS TAKEN AT.
 *
 * A speed is a distance over a time, and both must be the readings' own.
 * Where the physics runs on its own thread the pose a tick is given was
 * taken some time before the tick (up to a frame), a different while each
 * tick; and the clock the tick reads is not that pose's either. A distance
 * between two poses divided by the time between two TICKS then swings by
 * a quarter and more from one tick to the next at a steady pace, and what
 * is made of the swing (how hard the base is being braked: GroundGate)
 * is noise. Divided by the time between the two POSES it is the speed.
 *
 * One tick() takes a reading (a point fixed on the chassis, cm, world; its
 * heading, a horizontal unit vector, zero where it is not known) and the
 * time it was taken at (s, on any clock that runs with the physics: only
 * differences are used). It returns the time since the last reading's:
 * what every rate and filter fed by the readings must be counted on.
 *  - The first reading: 0, and the speeds are 0.
 *  - A reading taken at the same moment as the last (the same pose given
 *    twice): 0, and nothing changes -- it says nothing new.
 *  - A reading taken BEFORE the last: 0, ran_backwards() is true until the
 *    next tick, and it is taken as a first reading (a clock that was
 *    reset).
 *  - Otherwise the interval; the speed is the distance over it, the
 *    turning rate the angle between the two headings over it (0 with a
 *    heading unknown), and moved_cm() the distance (for "was it picked up
 *    and put elsewhere").
 * Position or time that is not a number is no reading: 0, nothing changes.
 *
 * Both are taken in double whatever Real is, and only their differences are Reals: a float has too
 * few digits for a clock that has run for hours, or for a place far from where the counting began,
 * and a speed made of two such would jump from one reading to the next. (Give it the clock as it
 * is, a count of microseconds made seconds in double, not one added up or kept in float.)
 */
class MotionSense {
public:
  void reset() { *this = MotionSense(); }
  Real tick(const Vec3d &position_cm, const Vec2 &heading, double sample_seconds);

  /** The chassis' speed over the ground (cm/s, 0 or more) and its turning
   *  rate about the vertical (deg/s, 0 or more), between the last two
   *  readings that were apart in time. */
  Real get_speed_cm_s() const { return speed_cm_s_; }
  Real get_yaw_rate_deg_per_sec() const { return yaw_rate_deg_per_sec_; }
  /** How fast the chassis moved along its heading between those two
   *  readings (cm/s, signed: negative backing), and whether that is
   *  known (both readings came with a heading). */
  Real get_forward_cm_s() const { return forward_cm_s_; }
  bool has_forward() const { return forward_; }
  /** How far the last tick's reading was from the one before (cm; 0 for a
   *  first reading), and whether its time was before the last one's. */
  Real moved_cm() const { return moved_; }
  bool ran_backwards() const { return backwards_; }
  bool has_reading() const { return has_; }
  /** The time of the last reading taken. */
  double get_sample_seconds() const { return last_seconds_; }

private:
  Vec3d last_position_ = Vec3d{};
  Vec2 last_heading_ = Vec2{};
  double last_seconds_ = 0.0;
  bool has_ = false;
  Real speed_cm_s_ = 0.0;
  Real yaw_rate_deg_per_sec_ = 0.0;
  Real forward_cm_s_ = 0.0;
  bool forward_ = false;
  Real moved_ = 0.0;
  bool backwards_ = false;
};
} // namespace rammp::level
