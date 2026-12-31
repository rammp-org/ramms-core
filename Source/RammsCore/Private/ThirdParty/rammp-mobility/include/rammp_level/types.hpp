#pragma once

#include "rammp_math/fixed_vector.hpp"
#include "rammp_math/math.hpp"

/**
 * The level assist's shared types, plain data, so that each
 * piece can be tested on its own.
 *
 * The level assist keeps a robot's base level while it drives over sloping ground. It never moves a
 * leg's own command (the BASELINE, which the drive modes, the curb controllers and the rider go on
 * writing): it adds one rigid plane of height OFFSETS over all the levelled legs. Everything here
 * works in that height space; turning a leg's height change into joint angles is a later layer's.
 *
 * CONVENTIONS, the same in every file of rammp_level
 *  - Lengths are cm, times s, angles DEGREES (never radians) in every
 *    interface. Every number is a Real (rammp_math/real.hpp).
 *  - An attitude, a tilt, a correction or a plane is a Vec2: X pitch,
 *    positive nose up; Y roll, positive when the robot's +Y side is up.
 *  - The chassis frame: x forward, y towards +Y, z up, cm.
 *  - A leg's height is its wheel centre's z in the chassis frame. A height
 *    change dz is positive when the leg RETRACTS (the wheel comes up towards
 *    the chassis, so that end of the chassis comes down).
 *  - A correction plane C gives each leg dz = x tan(C.x()) + y tan(C.y()) (+ a
 *    common height term): a positive pitch correction retracts the front legs
 *    and the nose drops; a positive roll correction retracts the +Y legs and
 *    the +Y side drops. So a base that
 *    reads attitude A on some stance reads about A - C once C is applied.
 *  - The size of an attitude is its inclination (inclination(): the angle its
 *    plane makes with the horizontal). The size of
 *    a RATE of attitude, and the length used to cap a vector of angles
 *    (clamp_total), is the plain Euclidean norm of (pitch, roll) in degrees:
 *    the two agree to a hundredth of a degree at the angles in use.
 *  - dt <= 0 is "no time passes": every tick() / step() below must then leave its
 *    filters, integrals and timers where they are and return what it last
 *    returned (seeding from the reading where it was not yet seeded).
 */
namespace rammp::level {
/** The most legs a robot can be levelled on, and the most clearance points it can have: everything
 *  here is held in place, and nothing grows. Every function that takes legs or points takes no more
 *  than these; Law::step levels no robot that comes with more (Inputs::legs). */
constexpr int kMaxLegs = 8;
constexpr int kMaxPoints = 8;
/** One value per levelled leg, in the legs' order. */
using LegValues = FixedVector<Real, kMaxLegs>;

// ---- constants the plan fixes that are not tuning ----

/** The law never steps further than this in one call (s): dt is clamped. */
constexpr Real kMaxStepSeconds = 0.1;
/** The loop's integral runs only on at least this many support legs. */
constexpr int kMinSupportForIntegral = 3;
/** Within the soft zone of a travel limit, motion towards the limit is
 *  slowed to this share at the limit itself. */
constexpr Real kSoftZoneFloor = 0.1;
/** Allocate's search for the largest share of a plane that fits. */
constexpr int kAllocateBisections = 12;
/** A leg displaced less than this (cm) from its baseline is not counted
 *  in travel_margin; and what travel_margin returns when none is. */
constexpr Real kTravelMarginMinMoveCm = 0.01;
constexpr Real kNoTravelMarginCm = 1.0e6;
/** The seat's cover ignores a pitch error of the base smaller than this
 *  (deg). Small: nothing the seat does comes back to what it answers (the
 *  seat does not move the base), so the band is not there to keep a loop
 *  from hunting, only to keep the last hundredths of a reading off the
 *  seat's motor. (The legs' own band is three times as wide: of what they
 *  leave, the seat takes most.) */
constexpr Real kSeatTrimDeadbandDeg = 0.05;
/** The speed scale falls no faster than this (per s). */
constexpr Real kSpeedScaleFallPerSec = 2.0;
/** At rest: the chassis slower than this (cm/s). */
constexpr Real kQuietSpeedCmS = 2.0;
/** The wanted tilt has arrived: within this (deg) of its goal, and still. */
constexpr Real kTiltArrivedDeg = 0.05;
/** ... or, of a goal that is itself a live estimate, as good as arrived:
 *  within kTiltArrivedDeg and slower than this (deg/s). (At the tilt
 *  policy's 4 deg/s^2 that is what stops within the 0.05 deg.) */
constexpr Real kTiltArrivedRateDegPerSec = 0.5;
/** A release is done once the correction is under this (deg, Euclidean),
 *  the ride-height shift under this (cm) and the seat trim under this
 *  (deg): the offsets are then set exactly to zero. As good as nothing:
 *  a release's own ramp arrives at zero within the tilt policy, and what
 *  it leaves to that last step must be no step at all (a thousandth of a
 *  degree is a hundredth of a millimetre at a leg; a tenth of a degree
 *  was a millimetre, and a raised leg's crank dropped by it at once). */
constexpr Real kReleaseDoneDeg = 0.001;
constexpr Real kReleaseDoneCm = 0.001;
/** ...with no leg further than this (cm) off its baseline: what is left is dropped in one step. */
constexpr Real kReleaseDropCm = 0.01;
/** A wheel the robot has stood on from the start is one it carries once it has borne nothing for this
 *  long (s). */
constexpr Real kStoodOnClearSeconds = 0.3;
/** A closed-loop release that has not brought the wanted tilt to the
 *  ground's in this long (s) finishes open loop. */
constexpr Real kReleaseMaxSeconds = 6.0;
/** Divergence: the error over this (deg) and not having come back this
 *  far (deg) from its worst, for Tuning::fault_seconds, the base having
 *  moved at least this far (deg) WITH the legs' correction meanwhile. */
constexpr Real kDivergenceErrorDeg = 3.0;
constexpr Real kDivergenceReliefDeg = 0.5;
constexpr Real kDivergenceWithLegsDeg = 1.0;
/** The loop asks for more than a per-axis limit (max_correction_deg) by
 *  more than this (deg): the correction is then held at that limit, which
 *  is reported as being at reach. (The slack keeps a correction that
 *  merely rests on its limit from reading so.) */
constexpr Real kAxisLimitSlackDeg = 0.05;
/** The offsets' common height counts as having moved only from this much
 *  (cm): the last bit of the arithmetic of a mean that is zero is not a
 *  change of ride height. */
constexpr Real kRideStepSlackCm = kRounding;
/** ... and when it does step (the legs that stand have changed), it picks
 *  the ride height's rate up, and loses it, over this long (s). */
constexpr Real kRideHeightRampSeconds = 0.25;
/** ... and what of it is left for the next steps counts as held back only
 *  from this much (cm): a ride height that follows a correction still
 *  being trimmed is behind it by the square of a hair from one step to the
 *  next (the "can still stop" rule leaves a little of every move for the
 *  step after), and that is not the legs being outrun. Counted as such
 *  (ClearTuning::real_moves off, as it was) it holds the integral on every
 *  step the correction moves at all, and the base rests where the last
 *  break left it instead of being trimmed level. */
constexpr Real kHeightHairCm = 1.0e-4;
/** The correction that would hold the reference cannot all be given: said
 *  ("at reach") once what the legs must leave is over kAtReachOnDeg, and until
 *  it is back under kAtReachOffDeg. The gap keeps a slope at the very end of the
 *  reach from being reported one tick and not the next. */
constexpr Real kAtReachOnDeg = 0.15;
constexpr Real kAtReachOffDeg = 0.05;
/** A correction counts towards the per-axis limit's share of the reach
 *  from this much (deg). */
constexpr Real kReachMinCorrectionDeg = 0.01;
/** A leg's baseline has MOVED once it is this far (cm) from where it was
 *  last found still: a stance being ramped, a height being jogged. Under
 *  it is the last digits of a joint read back. */
constexpr Real kBaselineStillCm = 0.02;
/** A carried leg is held clear (LawState::held_cm) by what the ground of the
 *  stance has come nearer it than the clearance it had, less this (cm):
 *  the last digits of a baseline read back are not the ground rising. */
constexpr Real kHeldSlackCm = 0.1;
/** The standing legs span at least this (cm) for the ground's turning
 *  rate (GroundGate): a robot standing on a line of legs has no span,
 *  and none would mean the ground could turn at any rate. */
constexpr Real kGroundSpanMinCm = 10.0;
/** Standing still before a rest, the integral trims the error down to
 *  this (deg) rather than to the loop's deadband (LevelLoop). What a
 *  walk or a knock wound into the integral otherwise leaves the base
 *  resting anywhere inside the deadband, most often on its edge. */
constexpr Real kRestTrimDeadbandDeg = 0.05;
/** stance_ground: three legs span a plane only when the triangle between
 *  them is at least this large (cm^2, twice its area); and a wheel bottom
 *  counts as on a plane, and the centre of mass as between three legs,
 *  to within this (cm; a share of the triangle). */
constexpr Real kStanceGroundMinAreaCm2 = 1.0;
constexpr Real kStanceGroundSlack = kSinglePrecision ? 1.0e-4 : 1.0e-6;
/** plan_adoption's rounds: the offsets a plane leaves decide which legs
 *  stand, which decides the offsets. Who stands does not move with a
 *  height every leg shares, so the second round already agrees with the
 *  first; the others are for a plane cut at the legs' reach. */
constexpr int kAdoptPasses = 4;
/** What each leg's joint sits off its command by (Law::step's step 1) is
 *  low-passed over this long (s): a joint's standing shortfall under the
 *  load, not what a leg on the move is behind by for a moment. */
constexpr Real kSagFilterSeconds = 1.0;
/** ... of a stance that has stood still for this long (s): no baseline moving
 *  faster than this (cm/s). */
constexpr Real kSagStillSeconds = 0.5;
constexpr Real kSagStillCmS = 0.1;
/** With the attitude lost for good (Tuning::measurement_loss_seconds), the
 *  correction is held for this much further travel (cm) and then let go. */
constexpr Real kLostTravelCm = 50.0;
/** How the robot's speed changes -- whether it is being braked, or driven off
 *  hard -- is read over this long (s), whatever the tick: from one tick to the
 *  next a ripple of a few cm/s in the speed is 480 cm/s^2 at 240 ticks a second,
 *  and the ground's own turning was taken for the body's. (One tick's at 16.) */
constexpr Real kSpeedChangeSeconds = 0.0625;
/** A release's walk to the stance waits while the ground itself is
 *  turning under the robot faster than this (deg/s, the speed cap's own
 *  reading of it): one deliberate change of the rider's attitude at a
 *  time, and a grade break is one already. */
constexpr Real kReleaseWaitTurnDegPerSec = 1.5;
/** A tilt policy bound (Tuning::max_tilt_deg) that binds nothing (deg):
 *  for reckoning where the base would be wanted with no such bound. */
constexpr Real kUnboundedTiltDeg = 360.0;

/**
 * The level assist's tuning: what a robot's author sets. (Unreal's copy of it, RammsCore's
 * FRammsLevelTuning, has the same members and defaults; a test there keeps the two in step.)
 */
struct Tuning {
  /** The attitude "level" means (deg). */
  Vec2 level_reference_deg = Vec2{};

  /** The loop: correction = Kff (G - W) + I + Kp e (LevelLoop). Ki per s;
   *  the integral within +-integral_max_deg per axis; e less deadband_deg. */
  Real feed_forward_gain = 1.0;
  Real proportional_gain = 0.3;
  Real integral_gain = 2.0;
  Real integral_max_deg = 3.0;
  Real deadband_deg = 0.15;
  /** Low-pass time constants (s) of the measured attitude and of the
   *  terrain estimate. */
  Real attitude_filter_seconds = 0.05;
  Real terrain_filter_seconds = 0.15;

  /** The most correction per axis (deg; X pitch, Y roll), either way. */
  Vec2 max_correction_deg = Vec2(15.0, 15.0);
  /** The correction moves no faster than this (deg/s, Euclidean), and so
   *  that no leg is asked for more than leg_rate_fraction of its rate. */
  Real max_correction_rate_deg_per_sec = 10.0;
  Real leg_rate_fraction = 0.8;

  /** The tilt policy: what the rider is deliberately tilted by is at most
   *  max_tilt_deg (off the reference) and changes within this rate and
   *  acceleration (deg/s, deg/s^2; Euclidean, both axes together). */
  Real max_tilt_deg = 5.0;
  Real tilt_rate_deg_per_sec = 3.0;
  Real tilt_accel_deg_per_sec2 = 4.0;

  /** A support leg is kept this far (cm) inside its travel. */
  Real leg_range_margin_cm = 0.5;
  /** Within this (cm) of that, motion towards the limit tapers; and the
   *  wanted tilt is planned with the limits pulled in by as much. */
  Real soft_zone_cm = 2.0;
  /** A leg joins the support set when its wheel bottom is within In (cm)
   *  of the lowest baseline bottom, and leaves it beyond Out. */
  Real support_band_in_cm = 1.0;
  Real support_band_out_cm = 2.0;
  /** A lifted leg that cannot follow the plane may lose clearance down to
   *  this (cm) before it limits the correction. */
  Real min_lifted_clearance_cm = 2.5;
  /** What the plant asks of its belly points (cm): it fills
   *  ClearancePoint::min_cm with this. Allocate reads min_cm only. */
  Real min_belly_clearance_cm = 3.0;

  /** How far (cm) the ride height may rise (Up) or sink (Down) from the
   *  stance's to make a plane fit, and how fast it moves (cm/s): that
   *  shift, and the offsets' common height when the legs that stand
   *  change (0 or less: that one is then left to the legs' own rate). */
  Real ride_height_up_cm = 0.0;
  Real ride_height_down_cm = 0.0;
  Real ride_height_rate_cm_per_sec = 3.0;

  /** The drive-speed cap (SpeedScale): its floor, the error (deg) where
   *  it starts to bind and where it is at the floor, how fast it lets go
   *  (per s). */
  Real min_speed_scale = 0.25;
  Real speed_cap_error_deg = 1.0;
  Real speed_cap_error_full_deg = 3.0;
  Real speed_scale_rise_per_sec = 0.5;

  /** At rest (Quiet): settled when the error has been under
   *  settle_error_deg for settle_seconds; awake again at wake_error_deg. */
  Real settle_error_deg = 0.3;
  Real settle_seconds = 1.0;
  Real wake_error_deg = 0.5;

  /** Faults: the tilt (deg off the reference) reported as an error; how
   *  long a divergence must last (s); how long the attitude may be
   *  missing before it is reported (s). */
  Real fault_tilt_deg = 12.0;
  Real fault_seconds = 1.5;
  Real measurement_loss_seconds = 0.5;

  /** The seat trim (SeatTrim), on a robot whose seat tilts: whether it
   *  runs (the rider's fore/aft preference and what is past the legs'
   *  reach held in the seat, what the base is behind by covered by it),
   *  its limit either way (deg), its rate (deg/s) and the low-pass of
   *  the ground reading its cover goes by (s). */
  bool seat_covers_transients = true;
  Real seat_trim_max_deg = 8.0;
  Real seat_trim_rate_deg_per_sec = 10.0;
  Real seat_filter_seconds = 0.1;
};

/**
 * How fast the GROUND's attitude can change under a robot (GroundGate).
 * Not part of Tuning: nothing here is a robot's to author (the one figure
 * a robot does bring, how far apart its standing legs are, is read off the
 * legs).
 *
 * The ground turns under the robot only as the robot moves over it: a
 * break of B deg has passed under legs L cm apart once the robot has moved
 * L, so the ground the robot stands on turns B / L deg per cm travelled.
 * What changes the attitude faster than that is the BODY's doing (braking,
 * a start, a knock, a leg set down), and is left to pass.
 */
struct GroundTuning {
  /** The sharpest grade break (deg) the ground's attitude is followed
   *  through whole: with the standing legs L cm apart it may turn
   *  break_deg / L deg for every cm the robot moves. 0 or less: no bound
   *  at all (the attitude as read is taken for the ground's, at once). */
  Real break_deg = 12.0;
  /** ... and this much (deg/s) besides, moving or not: joints settling
   *  under the load, a leg model a little off while the correction
   *  moves, a stance rocking onto a leg that is lifted or set down. (A
   *  knock of a degree and a half that is gone in a third of a second
   *  is followed by under half a degree at this.) */
  Real settle_deg_per_sec = 1.25;
  /** A base being braked or driven off harder than Start (cm/s^2) pitches
   *  on its tyres and legs by its own inertia, and its attitude then
   *  says nothing of the ground: from there both allowances above are
   *  given up in a straight line, all of them at Full, and they come
   *  back over body_settle_seconds (s) once the base moves steadily again.
   *  (About 0.15 and 0.3 of gravity: a drive slowed by the speed cap, or
   *  meeting a grade break, stays under the first; letting go of the
   *  stick at speed is past the second.) */
  Real body_accel_start_cm_s2 = 150.0;
  Real body_accel_full_cm_s2 = 300.0;
  Real body_settle_seconds = 0.5;
};

/**
 * The drive-speed cap's own figures (SpeedScale). Not part of Tuning, as GroundTuning is not:
 * Tuning is what a robot's author sets, and what a robot does bring to the cap (how fast its legs
 * turn the correction, how far apart they stand) is read off the legs.
 *
 * The cap is about one thing: how fast the GROUND turns under the robot,
 * against how fast the legs can turn the correction to take it out. The
 * ground turns only as the robot moves over it -- its turning rate is the
 * robot's speed times the ground's curvature -- so there is a speed the
 * legs can follow, and the drive is slowed to it.
 */
struct SpeedCapTuning {
  /** The ground may turn under the robot at this share of the rate the
   *  legs can turn the correction at: the rest is theirs to take out
   *  what the law's own delay let through. */
  Real follow_share = 0.8;
  /** ... and no faster than this (deg/s) however quick the legs are: a
   *  turn of the ground is answered a tick or two after it is read
   *  (the terrain estimate's own filter, a command interval), what it
   *  turns by in that time the rider gets, and when the turn ends the
   *  legs take that back out in a few tenths of a second. At 6 deg/s
   *  the base is left about a degree behind, and closing that is still
   *  inside the rider's 4 deg/s; at 8 it was not (the dry run's slope
   *  ends, dry_run_test.cpp). */
  Real follow_max_deg_per_sec = 6.0;
  /** Slow all the way along a slope for the turn its END will be (the
   *  speed that turn can be followed at, kept to from the start). Off: a
   *  steady slope the legs hold level costs the rider nothing, and the
   *  slope's end is slowed for when it comes, as any other turn of the
   *  ground. (On, it took a sixth off a robot's pace up 6 deg and a
   *  third up 8 for the whole climb, and made the speed hunt downhill.) */
  bool slope_end = false;
  /** With slope_end: a slope that has begun to end counts as steep as it
   *  was until the robot has moved this many spans on: the break is not
   *  past the legs until then, and the drive is not let go into it. */
  Real slope_held_spans = 1.5;
  /** The ground's turning is read off the terrain estimate only while
   *  the speed ASKED of the drive (the stick's, times the scale) is
   *  changing by less than steady_ask_cm_s2 (cm/s^2); not at all from
   *  unsteady_ask_cm_s2 (a straight line between); and again
   *  steady_settle_seconds (s) after it has stopped changing. A drive made
   *  to change speed pitches the body, the estimate follows some of
   *  that pitch (it is under what the ground gate distrusts), and a cap
   *  that slowed for it would be answering its own braking, and every
   *  start: slower, more pitch, slower still. Meanwhile the turning last
   *  read stands. */
  Real steady_ask_cm_s2 = 30.0;
  Real unsteady_ask_cm_s2 = 80.0;
  Real steady_settle_seconds = 0.4;
  /** ... nor while the speed there is changes by more than
   *  steady_speed_cm_s2, not at all from unsteady_speed_cm_s2 (cm/s^2): a
   *  drive still bringing the robot up to what its stick asked a while
   *  ago (a start) is pitching it as surely. Wider than the two above:
   *  a robot gravity is speeding up over a crest is not being pitched
   *  by its drive, and the crest is what the cap must see. */
  Real steady_speed_cm_s2 = 40.0;
  Real unsteady_speed_cm_s2 = 100.0;
  /** The speed asked of the drive is never more than lead_share of the
   *  speed there is, and lead_cm_s (cm/s), under it: a drive is a speed
   *  loop, and asked for much less than the robot has (one that has run
   *  away down the far side of a crest; one at speed when the ground
   *  turns) it winds itself up braking and takes the robot through what
   *  was asked, to a stand. Led down by a share of its speed it brakes
   *  in proportion, less and less as it arrives. */
  Real lead_share = 0.2;
  Real lead_cm_s = 5.0;
  /** ... and the scale closes on a lower target over this long (s), the
   *  last of the way gently, as well as within fall_per_sec: a loop asked
   *  to stop slowing all at once runs on past where it was asked to. */
  Real fall_seconds = 0.25;
  /** A robot going faster than its stick asks is asked for less by this
   *  many times the excess (as a share of the speed asked), at once and
   *  only while it is: down the far side of a crest gravity changes
   *  sides while the drive's loop still holds the climb, and the robot
   *  runs away by half its speed again, turning the ground under it that
   *  much faster, before the loop has unwound. 0: none. */
  Real overspeed_gain = 4.0;
  /** ... counted only from this far past the ask (a share of the speed
   *  asked, and no less than so many cm/s): a speed read from two poses
   *  wanders by a part in fifty about what is asked, and without a band
   *  the drive is told a different speed every other tick for nothing.
   *  And not at all for overspeed_settle_seconds (s) after the STICK's own
   *  ask has changed by more than unsteady_ask_cm_s2: a drive overshoots
   *  its ask as it arrives at it (every start does), which is the
   *  drive's own doing and passes; it is not a robot running away. */
  Real overspeed_band_share = 0.1;
  Real overspeed_band_cm_s = 3.0;
  Real overspeed_settle_seconds = 1.5;
  /** THE FIRST SIGN OF A BREAK. The ground's turning is also read where
   *  it shows first: off the ground as the gate lets it be read (the
   *  attitude's own short low-pass behind it, not the terrain
   *  estimate's and the turn filter's on top), low-passed over
   *  early_filter_seconds (s). Once that is over early_start_share of what
   *  the legs can follow, with the drive asked steadily, it is taken as
   *  a turn per cm travelled (the ground turns in proportion to the
   *  speed) and the drive is asked for the speed at which THAT turns at
   *  the legs' rate. The largest read in the next early_open_seconds (s)
   *  is kept (the first reading catches a break part way into a tick;
   *  the body has not yet begun to pitch under the braking that
   *  answers it) and then stands, whatever the estimate does under that
   *  braking, until the robot has moved early_held_spans spans on from
   *  the first sign: through the break, not only while the filters
   *  still show it. 0 spans: no such term. */
  Real early_filter_seconds = 0.08;
  Real early_start_share = 1.0;
  Real early_open_seconds = 0.15;
  Real early_held_spans = 1.0;
  /** ... and never for less than this share of what the stick asks: the
   *  first sign's part is to slow SOONER. A drive asked for half its
   *  speed in one go at the foot of a ramp, where the grade is already
   *  taking speed off it, runs on down to a quarter before its loop has
   *  it back; how far down a break is worth is left to the turn as it is
   *  read through the filters, which has seen more of it. */
  Real early_min_scale = 0.6;
  /** The ground's turning rate is the terrain estimate's, low-passed
   *  over this long (s): one tick's change of an estimate is mostly its
   *  sensor's noise. */
  Real turn_filter_seconds = 0.2;
  /** How long the drive is taken to need to answer the scale (s), and
   *  the low-pass (s) on the speed the rider's stick is asking for
   *  (the speed measured over the scale the drive has answered). */
  Real drive_lag_seconds = 0.15;
  Real free_speed_filter_seconds = 0.3;
  /** The scale falls no faster than this (per s) ... */
  Real fall_per_sec = kSpeedScaleFallPerSec;
  /** ... and no faster than brakes the robot this hard (cm/s^2; 0 or
   *  less: no such limit): GroundTuning::body_accel_start_cm_s2, the
   *  braking from which the law stops taking the base's pitch for the
   *  ground's. A cap that braked harder would blind the very estimate
   *  it slows the robot for. */
  Real brake_cm_s2 = 150.0;
  /** Slower than this (cm/s) the robot is not being driven anywhere:
   *  the speed its stick asks for is not worked out from it. */
  Real min_speed_cm_s = 2.0;
};

/**
 * How much correction the robot may CARRY at the speed it has (CarryLimit).
 * Not part of Tuning, as GroundTuning is not: Tuning is what
 * a robot's author sets, and what a robot brings to this (how
 * fast its legs turn the correction, how far apart they stand, whether a
 * roll correction stands it on three points) is read off the legs.
 *
 * Two rules, each of which can be switched off to measure against.
 *
 * THE CREST RULE. A robot levelled on a slope carries a correction that
 * the far side of a crest makes wrong by twice the slope: over the crest
 * the levelled robot is thrown further than one that was never levelled,
 * by as much of its correction as the legs cannot take back out while the
 * break passes under them. So it carries no more than they can: on each
 * axis, the rate the legs turn the correction at times the time a break
 * takes to pass under the standing legs, slowed for as the speed cap will
 * slow for it (crest_lag_seconds and what follows). Standing and at a walk
 * that is more than any slope asks; at a robot's full speed on slow legs
 * it is a few degrees, the rest of the slope is left in the base (in the
 * seat's share, on a robot whose seat tilts), and a crest then costs no
 * more than it does switched off. Nothing short of seeing the crest
 * coming does better: the speed cap can only answer a break that has
 * begun.
 *
 * THE THREE-POINT RULE, for a robot whose roll is made by some of its
 * legs only (two wheels each on its own lift, the others on axles that are
 * rigid across the robot): any roll correction at all lifts one wheel of
 * each rigid pair, the robot stands on three points with its drive wheels
 * unequally loaded, and braked or driven hard in that stance it swings
 * about the heavier wheel, the further the faster it was going. So roll
 * is levelled standing and up to a walk, and taken out altogether for a
 * robot driven faster than that: all of it or none, never a part for good
 * (stopped with part of its roll out a robot swings further than with all
 * of it carried, and turns again as the rest comes back). While the roll
 * is walked out the drive is held to the walk (hold_speed: it slows, it
 * never stops), the roll comes back only once the base moves steadily
 * again at a speed it may be carried at (not while the robot is being
 * slowed), and a roll under roll_engage_deg is not corrected at
 * all (and is let go again under roll_let_go_deg): a split of the lifts with
 * no roll to speak of to correct is wound out, where it would otherwise
 * stand for good, one wheel in the air on flat ground.
 */
struct CarryTuning {
  /** OFF as built. The rule goes by how much correction is carried and
   *  how fast the robot is, and at a given speed a slope that ends in a
   *  crest of twice its grade cannot be told from a ramp that ends on a
   *  landing, nor from a steeper ramp: whatever it holds back for the
   *  one it holds back on the others, all the way up. On a robot with
   *  slow lifts at its full speed that left a 1:12 ramp all but
   *  unlevelled and a 1:7 ramp worse than half, and slowed both (the
   *  speed cap answering the error left), to take a third off the throw
   *  at one 12 deg crest (simulator, RAMMP Gen1). A crest is left to
   *  the speed cap; the rule is kept to be measured against. */
  bool crest = false;
  bool three_point = true;
  bool hold_speed = true;
  /** The crest rule's reckoning of how long a break takes to pass under
   *  the standing legs. It has been under them crest_lag_seconds (s)
   *  before anything answers it (the attitude's low-pass, a command
   *  interval, the drive's own lag): the robot covers that at the speed
   *  it has, and the legs take nothing out meanwhile. From there the
   *  speed cap slows the robot for it, by crest_brake_cm_s2 (cm/s^2: half
   *  of what the cap may brake at, which is what a drive led down in
   *  proportion gives) and no lower than the cap's floor; the rest of
   *  the span is covered at that falling speed, and the legs turn the
   *  correction all the while. The robot may carry crest_share of what
   *  they take out in that time. So at a walk, where the cap can all but
   *  stand the robot on the break, the rule asks nothing; it binds at
   *  the speeds where the break is past before the robot has slowed. */
  Real crest_lag_seconds = 0.2;
  Real crest_brake_cm_s2 = 75.0;
  Real crest_share = 0.8;
  /** The three-point rule: the roll is taken out once the robot goes
   *  three_point_none_cm_s or faster and carried again once it goes
   *  three_point_full_cm_s or slower; between the two it stays as it was, so that a stick held
   *  near either does not walk the roll in and out. Where they are:
   *  measured on RAMMP Gen1 across a 6 deg fall, a hard stop with all of
   *  the roll carried swings the heading 0 to 3 deg from up to 57 cm/s
   *  (half its stick, which asks 60), 4 to 5.5 deg from 63 to 88 cm/s,
   *  10 from 100 and 15 from 120; with the roll out it swings under 1
   *  deg from any speed, and the robot then turns 4.3 to 4.7 deg where
   *  it stands as the roll comes back (the braked drive wheels roll
   *  with their lifts' arms as the lifts part). So: carried up to a
   *  walk, where the stop is the gentler either way and the rider rides
   *  level; out from just above. */
  Real three_point_full_cm_s = 60.0;
  Real three_point_none_cm_s = 65.0;
  /** The speed the rule goes by is what the stick asks; the speed there
   *  is counts once it is this share over that (a drive overshoots its
   *  ask as it arrives at it, and that is not a robot going faster). */
  Real three_point_overshoot = 0.3;
  /** ... and the roll that would hold the reference (deg) from which
   *  roll is corrected at all, and under which it is let go again. */
  Real roll_engage_deg = 0.75;
  Real roll_let_go_deg = 0.5;
  /** ... counted from the ground's roll as it last read with no roll
   *  carried, for as long as the robot has not moved further than this
   *  from there (cm). The ground's roll is read
   *  off the attitude less the plane the legs have made; a three-point
   *  robot's rigid pairs hold the body back over the first of a roll
   *  correction, the plane reads as more roll than the body made, and
   *  the difference would count as roll still needed. Standing, the
   *  ground under the robot is what it was. */
  Real roll_spot_cm = 5.0;
  /** A roll correction under this (deg) is none: the robot is on all its
   *  wheels, and the drive is not held for it. */
  Real roll_clear_deg = 0.05;
  /** The speed the rules go by is the larger of the speed there is and
   *  its low-pass over this long (s): up at once, down only as the robot
   *  has really slowed. */
  Real speed_filter_seconds = 0.3;
};

/**
 * The seat cover's own figure (Law::step's step 4). Not part of Tuning,
 * as GroundTuning is not, as GroundTuning is not: Tuning is what a robot's author sets.
 */
struct SeatCoverTuning {
  /** How much of the ground's last turn the seat is sent ahead by: the
   *  share of what the ground (as the seat hears it) turned this tick
   *  that it is taken to turn again while the seat's command is on its
   *  way. 0: none -- the seat goes by the ground as read. 1: all of it.
   *
   *  At 1 the seat leads the legs through a grade break, and takes a
   *  third off what the breaks leave at the rider (the dry run's seams,
   *  dry_run_test.cpp); but a knock on a robot on the move reads as
   *  ground turning too, so the seat is sent after it (some 5 to 8
   *  percent more swing at the rider there), and what noise the
   *  attitude has goes to the seat twice (0.2 deg of it at a walk: the
   *  rider's attitude 0.37 deg wide against 0.29, and 0.26 with no seat
   *  trim). At 0 no transient measured is worse for the seat, and the
   *  breaks are a fifth better. Left at 0 until a simulator, whose
   *  ground is never as still as the dry run's, says the rest is worth
   *  having. */
  Real ground_ahead = 0.0;
};

/**
 * One levelled leg as the law sees it this tick. Everything but support,
 * baseline_clearance_cm and carry_share is an input the plant measures; those
 * three are filled by support_mask.
 *
 * A ganged pair of wheels on one actuator is ONE leg, at the middle of
 * the pair (y = 0 for a pair across the robot), with roll false.
 */
struct LegReach {
  /** Its wheel centre in the chassis frame (cm; x forward, y to +Y). */
  Vec2 xy = Vec2{};
  /** Its wheel centre's z (cm, chassis frame) at its BASELINE command:
   *  where the leg would be with no offset. */
  Real base_z = 0.0;
  /** The same z as its joints measure it now. */
  Real measured_z = 0.0;
  /** Its travel at the baseline's fore/aft position: the lowest (most
   *  extended, min_z) and highest (most retracted, max_z) z it reaches. */
  Real min_z = 0.0;
  Real max_z = 0.0;
  /** How fast its z can move (cm/s); 0 or less: not limited. */
  Real max_rate_cm_s = 0.0;
  /** Its wheel's radius (cm): its wheel bottom is at base_z - radius_cm. */
  Real radius_cm = 0.0;
  /** Roll reaches it. False for a leg a roll correction must not move (a
   *  ganged pair): it then takes x tan(pitch) only. */
  bool roll = true;
  /** Something commands it: base_z is a baseline. False for a leg that was
   *  let go (driven by hand for a moment): its base_z is then only where
   *  its joint is, and its coming and going there is not a stance being
   *  moved. */
  bool has_baseline = true;
  /** On the ground at its baseline, as support_mask finds. */
  bool support = true;
  /** How far (cm, 0 or more) its wheel bottom is above the lowest
   *  baseline wheel bottom, as support_mask finds: for a lifted leg, the
   *  clearance the stance gives it. */
  Real baseline_clearance_cm = 0.0;
  /** How far it counts as CARRYING the robot (0..1), as support_mask
   *  finds: 1 with its wheel bottom level with the lowest baseline
   *  bottom, less in a straight line as its stance lifts it, 0 from the
   *  inner support band up. What measured_correction weighs each leg by
   *  (squared). Unlike support it has no memory and no step: a leg
   *  being lifted off the ground, or set down, fades out of and into
   *  the measured correction. A plant that gives the support set itself
   *  need not give this (the law then takes 1 for a leg that stands and
   *  0 for one that does not). */
  Real carry_share = 1.0;
  /** Where the flat ground the robot rests on, standing on its
   *  baselines, lies under this leg's wheel (cm, z in the chassis frame;
   *  only the differences between legs count): an input, the plant's.
   *  0 on every leg for a robot whose stances stand level in its own
   *  frame, where the lowest wheel bottom is the ground. A robot whose
   *  stances do not (wheels of unlike sizes on lifts set to unlike
   *  heights, standing nose up or nose down on the flat) gives the
   *  plane it rests on (stance_ground): support_mask judges who stands by
   *  each wheel bottom's height over this, not over the lowest of them. */
  Real stance_ground_z = 0.0;
  /** The load the ground bears on its wheel, or its wheels together, as
   *  the plant reads it (N, 0 or more: a mean over a moment of the
   *  physics, not one step's); negative where the plant cannot say. An
   *  input, the plant's. What a carried wheel that has come down on the
   *  ground is known by (Clearance). */
  Real load_n = -1.0;
  /** How far the ground under this leg is taken to lie ABOVE where the
   *  stance's own clearance has it (cm, 0 or more): the law's to fill, for
   *  a carried leg (Law::step's step 3, Clearance); 0 as a plant gives
   *  it. What its clearance is counted less by (Allocate). */
  Real ground_rise_cm = 0.0;
};

/**
 * Keeping a carried wheel off the ground (Clearance, and Law::step's
 * steps that use it). Not part of Tuning, as GroundTuning is not: Tuning
 * is what a robot's author sets, and what a robot brings
 * to this (which legs its stance carries, how far beyond the legs it stands
 * on, with how much clearance) is read off the legs.
 *
 * A leg the stance carries off the ground is kept Tuning.
 * min_lifted_clearance_cm clear of the plane through the legs that stand
 * (Allocate's constraint; the ride height is raised for it first, and the
 * correction cut where that is not enough). That plane is where the ground
 * is under the carried wheel only while four things hold, and each has its
 * own answer here. Each can be switched off, to be measured against.
 */
struct ClearTuning {
  /** THE OFFSETS' PACE IS COUNTED ON REAL MOVES. The last word on the
   *  legs' rate (Law::step's g2) shares one step between every leg
   *  that counts. A leg the allocation has stopped at the end of its
   *  travel (a carried wheel on its retract stop, which is why the ride
   *  height is being raised at all) is not moved by a common height that
   *  is held back for the next steps, and is counted by what it is
   *  really asked to move: nothing. Off (as it was, kept to be measured
   *  against): it is counted as moving by all the height still held
   *  back, the whole step is cut to a crawl for it, the ride height
   *  falls further behind the allocation with every step while the
   *  plane does not, and the carried wheel the ride height was being
   *  raised for is set down on the slope.
   *  And, the same switch, a common height held back by less than
   *  kHeightHairCm is not held back at all (see there): with the ride
   *  height really in use, a hair of it left over every step would
   *  otherwise hold the integral for good. */
  bool real_moves = true;
  /** THE STANDING LEGS' JOINTS ARE NOT WHERE THEY ARE TOLD. Under the
   *  load they stand off their commands (LawState::sag_cm), the chassis
   *  sits that much lower, and the ground is that much nearer a carried
   *  wheel than its baselines say: its clearance is counted from the
   *  plane the joints make, as the underside's is. */
  bool sag = true;
  /** THE GROUND AHEAD IS STEEPER THAN THE GROUND UNDER THE ROBOT. Over a
   *  break where the grade steepens (the foot of a ramp) the leading
   *  standing legs are on the new grade and the trailing ones on the
   *  old: the plane through them lies between the two, and the ground
   *  beyond the leading legs is above it by the part of the break that
   *  has yet to pass under the robot, times how far beyond them the
   *  wheel is carried. No leg has felt that ground yet; but the break's
   *  whole angle shows in how fast the plane turns per cm travelled (the
   *  break over the standing legs' span, from the moment the leading
   *  legs are on it), and how much of it has passed in how far the plane
   *  has turned since. Clearance keeps both, and a leg carried ahead of
   *  the standing legs loses that much of its clearance for as long as
   *  the break lasts. */
  bool ahead = true;
  /** ... the ground's turn per cm is low-passed over this much travel
   *  (cm): long enough that the attitude's noise over a centimetre is
   *  not a break, short against the standing legs' span (while it comes
   *  up, over the first of a break, the break reads as less than it is:
   *  the correction is small then too). */
  Real ahead_window_cm = 6.0;
  /** ... a break is one from this much (deg; its whole angle, as read),
   *  and over once what the plane still turns by reads under ahead_end_deg.
   *  (A degree and a half is a centimetre at a wheel carried 40 cm
   *  ahead: inside the clearance kept in any case.) */
  Real ahead_start_deg = 1.5;
  Real ahead_end_deg = 0.75;
  /** ... read only while the robot travels faster than this (cm/s): a
   *  turn per cm of a robot all but standing is a quotient of two
   *  noises. What was read stands meanwhile. */
  Real ahead_min_speed_cm_s = 3.0;
  /** ... and believed only once the plane through the standing legs has
   *  really turned its way, since the reading first reached ahead_start_deg,
   *  by this much rise over their span (cm): a lip, a seam or a paving
   *  joint under one pair of wheels turns the plane as sharply as the
   *  first centimetres of a ramp do, but by no more than its own height,
   *  and what it reads as lies behind the robot a wheel's width on. Until
   *  then nothing is taken. What that costs at a real foot: the break is
   *  read this much rise later (at 12 deg under 3 cm of travel), with all
   *  that has turned meanwhile counted as passed. 0: a break from the
   *  first tick it reads as one, as it was (kept to be measured against). */
  Real ahead_min_rise_cm = 0.6;
  /** A CARRIED WHEEL THAT BEARS. Whatever the model says, a carried
   *  wheel the ground bears on (LegReach::load_n) is on the ground: the
   *  ground is higher there than anything above made it. From this share
   *  of the load all the legs bear together, and this much (N) ... */
  bool bearing = true;
  Real bear_share = 0.04;
  Real bear_min_n = 20.0;
  /** ... the ground under that leg is taken higher at this rate (cm/s)
   *  for as long as it bears -- from where the law's own count had it,
   *  at once -- so that the allocation gives its clearance back (the
   *  ride height first, then the correction: the nose comes up) at the
   *  pace a deliberate change of the rider's attitude is made at. What
   *  was found is forgotten as the robot moves on, by this much (cm) for
   *  every cm travelled: the ground under the wheel is other ground. */
  Real bear_rise_cm_per_sec = 4.0;
  Real bear_forget_cm_per_cm = 0.02;
  /** ... or, where that is sooner, over the travel that puts the legs
   *  the robot stands on onto that ground and past it: how far the wheel
   *  is carried beyond them, and this many of their spans. By then the
   *  plane through them says where that ground is, and a clearance
   *  written off for longer is levelling given up over ground that is
   *  no longer there. 0: by bear_forget_cm_per_cm alone, as it was. */
  Real bear_forget_spans = 1.0;
  /** ... and a carried wheel bears only while the attitude is believed to
   *  be the ground's at least this far (GroundGate's trust, 0..1): a
   *  base braked hard pitches onto the wheels it carries ahead of it by
   *  its own inertia, and that is the body, not ground found. 0: whenever
   *  its load says so, as it was. */
  Real bear_min_trust = 0.5;
};

/** A point of the robot's underside that must stay clear of the ground. */
struct ClearancePoint {
  /** Where (chassis frame, cm). */
  Vec2 xy = Vec2{};
  /** The underside's z there (cm, chassis frame). */
  Real underside_z = 0.0;
  /** The clearance (cm) it must keep over the ground. */
  Real min_cm = 0.0;
};

/** What stops a correction, in the order the status names them. */
enum class ReachLimit : std::uint8_t {
  NONE,
  /** A leg the robot stands on is at the end of its travel. */
  LEG_TRAVEL,
  /** A wheel the stance carries off the ground would come too near it. */
  LIFTED_CLEARANCE,
  /** The underside would come too near the ground. */
  UNDERSIDE,
  /** The most correction allowed on an axis (max_correction_deg). */
  AXIS_LIMIT
};

/** What Allocate gives: every leg's offset for one correction plane. */
struct Allocation {
  /** Each leg's height offset (cm, positive retracts), in the legs' order. */
  LegValues dz;
  /** The share s of the wanted plane (0..1) that fits; 1: all of it. */
  Real fraction = 1.0;
  /** The plane applied (deg): s times the wanted one after the per-axis
   *  clamps. */
  Vec2 applied_deg = Vec2{};
  /** The ride-height shift used (cm): positive RAISES the chassis (every
   *  leg extended by it, so it enters each dz with a minus sign); 0 is
   *  the stance's own ride height. */
  Real height_cm = 0.0;
  /** With Fraction < 1, what stopped it: the leg (index into the legs)
   *  or the clearance point (index into the points) whose limit is
   *  crossed first beyond s; kNone where it is not that kind. Both
   *  kNone at Fraction 1. */
  int limiting_leg = kNone;
  int limiting_point = kNone;
  /** ... and what kind of limit that is (None at Fraction 1, or when only
   *  the ride window is at fault). */
  ReachLimit limit = ReachLimit::NONE;
  /** The least room (cm) left to whatever is nearest stopping the plane:
   *  travel_margin of dz, a lifted leg's clearance above the least it may
   *  keep, an underside point's above the least it must keep, and a
   *  per-axis limit's room turned into cm at the standing leg furthest
   *  from the standing legs' middle. kNoTravelMarginCm when nothing is
   *  used at all. */
  Real min_margin_cm = kNoTravelMarginCm;
  /** The least share (0..1) left of whatever limits the plane, each
   *  measured from none of it used to all of it: a support leg's travel
   *  from its baseline to its margin-ed limit in the direction it was
   *  moved; a lifted leg's rise to the most it may be asked; an underside
   *  point's ground rise to the most it may take; each axis' correction
   *  to max_correction_deg. 1 with nothing used, 0 with one on its limit.
   *  What level.reach shows; nearest_limit is whose share it is. */
  Real reach_left = 1.0;
  ReachLimit nearest_limit = ReachLimit::NONE;
  /** The largest leg-rate use of the tick (slew_correction's). Allocate
   *  leaves it 0; the law fills it. */
  Real rate_use = 0.0;
};

/** The arbiter's states. Offsets are non-zero only in Active, Holding,
 *  Releasing and a Faulted that is still ramping out. */
enum class State : std::uint8_t {
  /** Switched off: no offsets, the motors not claimed. */
  OFF,
  /** Levelling. */
  ACTIVE,
  /** The attitude is missing: the offsets are frozen as they were. */
  HOLDING,
  /** Giving the base back to its stance, within the tilt policy. */
  RELEASING,
  /** A curb controller has the legs: the offsets were folded into the
   *  baselines and are zero. */
  YIELDED,
  /** Switched on, with zero offsets, waiting for a mode it may level in
   *  and a valid attitude. */
  SUSPENDED,
  /** A divergence was caught: the correction is ramped out open loop,
   *  then it stays off until switched off and on again. */
  FAULTED
};

/** What a tick of the arbiter asks to be done, once. The law applies each
 *  to its own state (Law::step says how); the shell around it does the
 *  part that touches motors. */
enum class Action : std::uint8_t {
  NONE,
  /** Begin levelling from nothing: correction, integral and ride shift
   *  zero, the wanted tilt set to the measured attitude. */
  START_FROM_ATTITUDE,
  /** The offsets become part of the baselines (the shell rebases; the
   *  law's correction goes to zero with no motion). */
  FOLD,
  /** A plane has been taken back out of the baselines (the shell has
   *  rebased): the law's correction becomes that plane, the wanted tilt
   *  the measured attitude. */
  ADOPT,
  /** Go on from the correction as it stands: the wanted tilt set to the
   *  measured attitude, the filters seeded afresh. */
  COLD_RESUME,
  /** Start giving the base back. */
  BEGIN_RELEASE,
  /** Hold the offsets as they are. */
  FREEZE,
  /** The offsets are set exactly to zero now. */
  CLEAR
};

/** The active drive mode, as far as the level assist cares. */
enum class Mode : std::uint8_t {
  /** One it may level in. */
  ALLOWED,
  /** One it must let go of gently (low level; a mode not enabled):
   *  release within the policy, then wait. */
  RELEASE,
  /** One that takes the legs (the curb mode, or any mode while a taker
   *  that was yielded to still holds them): no offsets at all. */
  TAKEN
};

/** What the status line says; the text is made by a later layer. */
enum class Status : std::uint8_t {
  OFF,
  /** Active, inside reach. */
  LEVELLING,
  /** Active and at rest: nothing is being written. */
  SETTLED,
  /** Active, and the correction that would hold the reference cannot all
   *  be given: the legs' travel, a clearance or a per-axis limit stops
   *  it (Outputs::reach_limit says which), and the base is left tilted
   *  by the rest. */
  AT_REACH,
  /** ... and the base more than max_tilt_deg off the reference: "slope
   *  past levelling reach". A warning; the drive is slowed, not stopped. */
  PAST_REACH,
  /** The base more than fault_tilt_deg off the reference. An error;
   *  levelling goes on. */
  TILT_FAULT,
  /** Holding, the attitude missing for less than measurement_loss_seconds. */
  HOLDING,
  /** ... for longer. A warning. */
  ATTITUDE_LOST,
  RELEASING,
  YIELDED,
  /** Suspended: waiting for a mode or an attitude. */
  WAITING,
  /** Faulted. An error. */
  DIVERGED
};

/** An attitude's size (deg): its plane's angle with the horizontal. */
template <std::floating_point T> T inclination(const espp::Vector2d<T> &deg) {
  const T tp = tan(deg_to_rad(deg.x()));
  const T tr = tan(deg_to_rad(deg.y()));
  return rad_to_deg(atan(sqrt(tp * tp + tr * tr)));
}

/** Deg with each axis within +-max_deg's (negative limits count as 0). */
inline Vec2 clamp_axes(const Vec2 &deg, const Vec2 &max_deg) {
  const Real mx = max(0.0, max_deg.x());
  const Real my = max(0.0, max_deg.y());
  return Vec2(clamp(deg.x(), -mx, mx), clamp(deg.y(), -my, my));
}

/** Deg shortened, keeping its direction, to a Euclidean length of at most
 *  max_deg (0 for max_deg <= 0). */
inline Vec2 clamp_total(const Vec2 &deg, Real max_deg) {
  const Real size = length(deg);
  if (max_deg <= 0.0) {
    return Vec2{};
  }
  return size > max_deg ? deg * (max_deg / size) : deg;
}

/**
 * How much a point at XY (chassis frame, cm) rises under the plane Deg,
 * before any height term: x tan(pitch) + y tan(roll), the roll part left
 * out with roll false. For a leg this is its dz (positive retracts).
 */
inline Real plane_rise(const Vec2 &xy, bool roll, const Vec2 &deg) {
  const Real pitch = xy.x() * tan(deg_to_rad(deg.x()));
  return roll ? pitch + xy.y() * tan(deg_to_rad(deg.y())) : pitch;
}

/** plane_rise for many points of one plane, the same to the last bit: its two tangents, which are
 *  most of what a point costs, taken once. */
class PlaneRise {
public:
  explicit PlaneRise(const Vec2 &deg)
      : pitch_(tan(deg_to_rad(deg.x())))
      , roll_(tan(deg_to_rad(deg.y()))) {}
  Real operator()(const Vec2 &xy, bool roll) const {
    const Real pitch = xy.x() * pitch_;
    return roll ? pitch + xy.y() * roll_ : pitch;
  }

private:
  Real pitch_;
  Real roll_;
};
} // namespace rammp::level
