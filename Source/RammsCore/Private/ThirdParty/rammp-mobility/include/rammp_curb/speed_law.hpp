#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "quaternion.hpp"

#include "rammp_curb/stick.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_motion/follower.hpp"

/**
 * The curb controller's speed law and the leg and wheel rates it drives with, as plain C++ so that
 * each can be tested on made-up numbers.
 *
 * Speed is a ramp towards the drive speed, capped by a deadline -- the speed at which the next
 * wheel to be lifted reaches the point it must be clear by just as the legs finish the work in
 * front of it -- and clamped by the hard braking caps, the only terms that ever ask for a
 * standstill. Nothing in it is a step factor: every cap moves continuously with the distance and
 * the leg work left.
 */
namespace rammp::curb {

/** An attitude: a rotation from the body's frame to the world's. */
using Quat = espp::Quaternion<double>;

/** A deadline keeps this much distance in hand (cm). */
constexpr float kDeadlineMarginCm = 1.0f;
/** Time added to every deadline for what the leg model misses (s). */
constexpr float kDeadlineMarginSeconds = 0.1f;
/** The least time a deadline divides by (s): leg work all but done. */
constexpr float kMinDeadlineSeconds = 0.05f;

/**
 * How far behind its drive command the chassis runs (s), taken as first order: the wheels' speed
 * loops, and the chassis riding on its wheels. A stop the robot must come to rest at -- the commit
 * point, the line a late level-in holds it short of -- is braked towards this much of the wheels'
 * speed short of it (lag_braking_distance). A chassis that lags more comes to rest a little past
 * the stop, by the difference times its speed when the command reaches 0; one that lags less, short
 * of it, and creeps on.
 */
constexpr float kDriveLagSeconds = 0.15f;

/** The stall check: a commanded speed above this (cm/s) ... */
constexpr float kStallCommandCmS = 5.0f;
/** ... with the chassis measured below this (cm/s). */
constexpr float kStallMeasuredCmS = 1.0f;

/** How long the carrier fit remembers (s): a tick that long ago weighs 1/e of the latest. */
constexpr float kCarrierFitMemorySeconds = 1.0f;
/**
 * The carrier fit's ridge ((cm/s)^2 s): the leg motion a gain needs
 * behind it before the fit trusts it, rather than 0.
 */
constexpr float kCarrierFitRidge = 4.0f;

/**
 * How long the choice of the link a wheel hangs from remembers (s): a tick that long ago weighs 1/e
 * of the latest. The link does not change; the memory only lets a first, poor telling be
 * outweighed.
 */
constexpr float kCarrierLinkMemorySeconds = 20.0f;
/**
 * The turning of the links ((rad/s)^2 s) the choice needs behind it: a
 * fifth of a second at about a quarter of a radian a second.
 */
constexpr float kCarrierLinkMinTurn = 0.012f;
/**
 * The chosen link's misfit against the carrier's measured turn must be under this share of the same
 * link's taken the other way round, and of the other link's taken either way. (A symmetric 5-bar's
 * two links turn alike as the leg walks and opposite as it lifts: from one kind of motion alone a
 * link and the other taken the right way round cannot be told apart, and the wrong one of the two
 * feeds the other kind of motion with its turn reversed. Until both have been seen the link is not
 * told, and the fit serves.)
 */
constexpr float kCarrierLinkSenseShare = 0.25f;
/**
 * A wheel feed's copies of its leg's motor profiles (WheelFeed:: follow_motors) begin again where
 * the motors are after this long (s) without a tick, and are stepped no coarser than
 * kMotorReplicaStepSeconds (the motors' own are stepped every physics step).
 */
constexpr double kMotorReplicaSilenceSeconds = 0.5;
constexpr double kMotorReplicaStepSeconds = 0.004;

/** Braking-limited speed with Distance (cm) left to a hard stop. */
float braking_speed(float distance_cm, float deceleration);

/**
 * The distance (cm) to brake the command towards, for a stop distance_cm ahead that the chassis
 * must come to rest at, when the chassis follows its drive command as a first-order lag of
 * lag_seconds: distance_cm less the lag_seconds * speed_cm_s (its speed now, never taken below 0)
 * it runs on past wherever the command stops. Braked on this at Deceleration, the distance shrinks
 * at the command's own speed, so the command falls at Deceleration and the chassis comes to rest on
 * the stop. Braked on the raw distance, the chassis -- running ahead of its command -- uses up the
 * braking curve faster than the command slows: the command collapses to 0 over the last few cm, and
 * the chassis still runs lag_seconds of its speed past the stop.
 */
float lag_braking_distance(float distance_cm, float speed_cm_s, float lag_seconds);

/**
 * The most the drive may be commanded (cm/s) for the chassis to reach a point distance_cm ahead no
 * sooner than arrive_seconds from now, when it follows its command as a first-order lag of
 * lag_seconds from speed_cm_s (its speed now, never taken below 0): held from now, a command c has
 * it cover c * t + (speed_cm_s - c) * k by then, k = lag_seconds * (1 - exp(-t / lag_seconds)).
 * Rolling on at that command it gets there just as arrive_seconds runs out; slowing to it, the
 * chassis' run on is allowed for -- and, with decel_cm_s2 above 0, that it brakes no harder than
 * that: a slowdown the lag would take faster brakes at decel_cm_s2 until the chassis is decel_cm_s2
 * * lag_seconds over its command, and runs on the further for it. 0 when it is there, or would get
 * there sooner even commanded to rest now.
 */
float arrival_speed(float distance_cm, float speed_cm_s, float arrive_seconds, float lag_seconds,
                    float decel_cm_s2 = 0.0f);

/**
 * The drive speed's cap (cm/s) while a plan made on the move is pending, the robot rolling on in
 * its drive stance: braked, allowing for the chassis' lag (lag_braking_distance, kDriveLagSeconds),
 * short of the line its level-in must be done by -- level_in_cm (along the heading) short of the
 * nearest wheel's window, to_window_cm ahead, where a level-in begun standing still ends -- and so
 * of every window. A long plan would otherwise roll the robot on into the LEVEL window in its
 * stance; braked to rest here, it levels in standing once the plan comes.
 */
float awaiting_plan_cap(float to_window_cm, float level_in_cm, float speed_cm_s,
                        float deceleration);

/**
 * The drive command one tick on while a plan made on the move is pending: from current, slowed (at
 * deceleration, never faster) towards the speed that would cover room_cm -- from here to the line
 * the level-in must be done by -- in level_in_seconds, the level-in's time from the stance the
 * robot rolls in (awaiting_level_in_seconds). awaiting_plan_cap alone keeps the speed until the
 * line's braking curve, so a plan that comes late finds the robot at the line with no room left to
 * level in on the move, and it stops to level in; slowed so from the ask on, it keeps the
 * level-in's room in hand at a speed that does it -- slower, not stopped. Never faster than
 * current.
 */
float awaiting_level_in_step(float current, float room_cm, float level_in_seconds,
                             float deceleration, float dt);

/**
 * The level-in's time (s) from a drive stance inclined turn_deg from level: the base turned to
 * level on an S-curve within rate_deg_s and accel_deg_s2, the legs' servo lag, a spare 0.3 s (as
 * the planner times it), and corners_down_seconds first where the stance holds corners up to set
 * down.
 */
float awaiting_level_in_seconds(float turn_deg, float rate_deg_s, float accel_deg_s2,
                                float lag_seconds, float corners_down_seconds);

/**
 * Holding the robot still in a crossing: the chassis' drive speed back towards where it was held
 * from (off_cm along the heading past it), at kRestHoldGainPerSecond, at most kRestHoldMaxCmS
 * either way -- a creep: a robot knocked off its place (a corner set down on a slope) is brought
 * back slowly, not driven back at speed.
 */
constexpr double kRestHoldGainPerSecond = 6.0;
constexpr double kRestHoldMaxCmS = 3.0;

/**
 * The drive speed (cm/s) that holds the chassis still: kRestHoldGainPerSecond of how far (cm, along
 * the heading) it has moved from where it was held, back, at most kRestHoldMaxCmS. A speed of 0
 * alone leaves only the wheels' speed loops: on a slope the robot creeps until they wind up, and as
 * the legs move the base (setting corners down, levelling in) its chassis moves over the wheels;
 * held so, the wheels roll to keep it where it was.
 */
double rest_hold_speed(double off_cm);
/**
 * The level-in's first stage, the corners the stance holds up set down
 * (s): what awaiting_level_in_seconds adds for them.
 */
constexpr float kLevelInCornersDownSeconds = 0.6f;

/**
 * The deadline speed: held for seconds (at least kMinDeadlineSeconds), it leaves the chassis able
 * to brake at deceleration to a stop within room_cm -- v * T + v^2 / (2 * deceleration) = room_cm.
 * So the work ends with the chassis on, not past, the braking curve of the hard stop it was racing,
 * and that cap never has to act; with no time left it is that braking curve. 0 only with no room.
 */
float deadline_speed(float room_cm, float seconds, float deceleration);

/**
 * The ramp: Current moved towards target by at most acceleration * dt
 * when speeding up and deceleration * dt when slowing, never below 0.
 */
float ramp_speed(float current, float target, float acceleration, float deceleration, float dt);

/**
 * One tick of the drive speed (cm/s), as the controller runs it from its tuning: Current ramped
 * towards tuning.drive_speed * step_fraction, no faster than deadline_cm_s, at tuning.acceleration
 * going up and tuning.deceleration coming down; then clamped by the braking cap of each hard stop
 * braking_distances_cm ahead, shaped at tuning.deceleration. The braking caps are the only terms
 * that reach 0.
 */
float next_drive_speed(const Tuning &tuning, float current, float step_fraction,
                       float deadline_cm_s, std::span<const float> braking_distances_cm, float dt);

/** One wheel as a crossing finds it when it begins. */
struct EntryWheel {
  /** A main drive wheel (LegSpec::drive), on the ground. */
  bool main = false;
  bool on_ground = false;
  /** Its joint rate (rad/s) in the sense that rolls it forward. */
  float joint_rate = 0.0f;
  float radius_cm = 0.0f;
  /** The forward (chassis heading) part of its rolling direction. */
  float roll_forward = 1.0f;
};

/**
 * The speed a crossing starts at (cm/s): the mean speed along the heading of the main drive wheels
 * on the ground (joint rate * radius over the forward part of the rolling direction, wheels rolling
 * mostly across the heading left out); with none, the chassis' measured speed when that is valid;
 * else 0. Never below 0. A crossing asked for on the move carries on at the speed the robot has,
 * rather than from a standstill.
 */
float entry_speed(std::span<const EntryWheel> wheels, bool chassis_speed_valid,
                  float chassis_speed_cm_s);

/**
 * The turn rate (rad/s) of the link a driven wheel hangs from, over a tick of dt: the wheel's world
 * turn about its axle over the tick (world_turn, rad) less its joint's, each in the sense that
 * rolls the wheel forward.
 *
 * The joint's turn must be the one the backend's wheel speed loop holds. Where the backend reports
 * the joint's angle, it is that angle's change from last_angle to angle (unwound): exact. An angle
 * of exactly 0 on both ticks is a backend that reports none, and then it is the reported joint rate
 * averaged over the tick (last_rate, rate). So on a backend whose wheel rate is the wheel's own
 * spin in the world -- whose speed loop already turns the wheel over the ground at the commanded
 * rate, whatever its link does -- the link's turn comes out near 0, as it should, rather than as
 * the wheel's whole spin. 0 for a tick of no length.
 */
float carrier_rate(double world_turn, float last_angle, float angle, float last_rate, float rate,
                   float dt);

/**
 * Seconds until a leg move is done: its command, remaining_cm short of its goal, arrives at
 * rate_cm_s, and the leg -- a first-order follower with time constant lag_seconds, error_cm off its
 * command now -- comes within tolerance_cm of it. A command still moving trails it by rate_cm_s *
 * lag_seconds (or by error_cm, when the leg lags more than the model).
 */
float leg_move_seconds(float remaining_cm, float rate_cm_s, float error_cm, float lag_seconds,
                       float tolerance_cm);

/**
 * Seconds until a leg at measured_cm, following a command at command_cm that ramps at rate_cm_s
 * (first order, lag_seconds), reaches target_cm, going up. 0 when it is there already. The command
 * is taken to go on past the target, as a lift's does.
 */
float leg_reach_seconds(float measured_cm, float command_cm, float rate_cm_s, float target_cm,
                        float lag_seconds);

/**
 * The work before a lift, as the deadline sees it: time-gated stretches (leg moves that end a step)
 * and distance gates (a step that ends when the chassis has driven far enough), in order.
 */
class DeadlineChain {
public:
  /** Leg work that takes seconds, whatever the speed. */
  void add_time(float seconds);

  /** A step that ends once the chassis has driven distance_cm from where it is now. */
  void add_gate(float distance_cm);

  /**
   * The fastest speed now (cm/s) at which the chassis, room_cm short of the hard stop the lifting
   * wheel must be clear by, gets there no sooner than the work is done: the deadline_speed of the
   * room over all the time-gated work, and behind each gate the deadline_speed of what is left of
   * the room over the work after it, braked back to now at deceleration. kDeadlineMarginCm and
   * kDeadlineMarginSeconds are kept in hand; 0 only once the room is used up.
   */
  float speed(float room_cm, float deceleration) const;

  float total_seconds() const { return total_; }

private:
  struct Gate {
    float distance_cm = 0.0f;
    /** The time-gated work after this gate. */
    float seconds_after = 0.0f;
  };
  std::vector<Gate> gates_;
  float total_ = 0.0f;
};

/**
 * Watches for a stall: the speed commanded above kStallCommandCmS while the
 * chassis measures below kStallMeasuredCmS.
 */
class StallWatch {
public:
  void reset() { seconds_ = 0.0f; }

  /**
   * One tick of dt: true once the stall has lasted limit_seconds (and limit_seconds > 0). A
   * measurement that is not valid yet neither adds to the stall nor ends it.
   */
  bool tick(float commanded_cm_s, float measured_cm_s, bool measured_valid, float dt,
            float limit_seconds);

  /** How long the current stall has lasted (s). */
  float get_seconds() const { return seconds_; }

private:
  float seconds_ = 0.0f;
};

/** What RestWatch::tick found. */
enum class Rest : std::uint8_t {
  /** Not held at the stop, or held there and still moving. */
  MOVING,
  /** Held at the stop, and measured at rest. */
  RESTED,
  /** Held at the stop for the time allowed without coming to rest. */
  TIMED_OUT,
};

/**
 * Watches a robot held at a stop it has braked to -- within reach of the stop, its braking cap
 * bringing the command to 0 -- for coming to rest there. What a decision taken at the stop waits
 * for: the chassis runs a lag behind its command, so a command at 0 does not yet mean a robot at
 * rest.
 */
class RestWatch {
public:
  void reset() { seconds_ = 0.0f; }

  /**
   * One tick of dt: Rested once held (held) with the measured speed, either way, under stopped_cm_s
   * and the measurement valid; TIMED_OUT once held limit_seconds (> 0) without that; else Moving.
   * Not held starts the count over.
   */
  Rest tick(bool held, float measured_cm_s, bool measured_valid, float dt, float stopped_cm_s,
            float limit_seconds);

  /** How long the robot has been held at the stop (s). */
  float get_seconds() const { return seconds_; }

private:
  float seconds_ = 0.0f;
};

/**
 * The turn rate (rad/s) of the link a wheel hangs from, as a linear function of its leg's fore/aft
 * and vertical rates (cm/s), fitted by least squares to what was measured, forgetting over
 * kCarrierFitMemorySeconds. A 5-bar's distal link turns as the leg walks its wheel fore/aft and as
 * it raises or lowers it, by amounts that change only slowly with the pose.
 */
class CarrierFit {
public:
  void reset() { *this = CarrierFit(); }

  /** One tick of dt: the leg's measured rates and the carrier's. */
  void add(float x_rate, float z_rate, float carrier_rate, float dt);

  /**
   * The carrier rate the fit puts on these leg rates; 0 for any rate the
   * leg has not yet moved at.
   */
  float predict(float x_rate, float z_rate) const;

  /** The fitted gains (rad/cm): per fore/aft and per vertical cm. */
  Vec2d get_gains() const;

private:
  double sxx_ = 0.0, sxz_ = 0.0, szz_ = 0.0, sxc_ = 0.0, szc_ = 0.0;
};

/**
 * One driven wheel's feed-forward: how fast its leg carries it fore/aft,
 * and how fast the link it hangs from turns it, over the tick to come.
 *
 * Each is what was measured over the tick just gone, plus the change the servo lag model predicts
 * from that tick to the next under the commands just sent -- for the carrier, through CarrierFit.
 * Measured alone, each would be a tick or more late, and a 5-bar starting or ending a walk turns
 * its wheel's link faster than the wheel's speed loop can absorb a late command: the chassis surges
 * at the start and stalls at the end.
 */
class WheelFeed {
public:
  /** Forget everything: the next Measure only records where the leg is. */
  void reset() { *this = WheelFeed(); }

  /**
   * Start the rates again (a tick too long to measure a turn across) with what has been told of the
   * wheel's link kept: the link does not change, and telling it again takes a lift and a walk.
   */
  void forget_rates() {
    WheelFeed fresh;
    for (int i = 0; i < 4; ++i) {
      fresh.link_misfit_[i] = link_misfit_[i];
    }
    fresh.link_turn_ = link_turn_;
    *this = fresh;
  }

  /**
   * One tick of dt, measured at its end: the wheel centre (chassis x and z, cm), the turn rate
   * (rad/s) of the link it hangs from over the tick, and the rates (cm/s) the servo lag model gave
   * the leg over that tick.
   */
  void measure(float dt, const Vec2d &leg_xz, float carrier_rate, const Vec2d &model_rate);

  /**
   * The rates (cm/s) the servo lag model gives the leg over the coming
   * tick, under the commands just sent.
   */
  void predict(const Vec2d &model_rate_next);

  /** The leg's fore/aft rate (cm/s) over the coming tick. */
  float get_leg_x_rate() const { return static_cast<float>(measured_rate_.x() + change_.x()); }

  /** The carrier's turn rate (rad/s) over the coming tick. */
  float get_carrier_rate() const {
    return measured_carrier_ +
           fit_.predict(static_cast<float>(change_.x()), static_cast<float>(change_.y()));
  }

  const CarrierFit &get_fit() const { return fit_; }

  /**
   * The links the wheel may hang from, where its leg has two it could (a 5-bar's distal links):
   * their directions (rad, in the leg's own plane) at the pose measured at the tick's end -- after
   * Measure, every tick -- or none (valid false: a pose the leg's kinematics do not solve). Which
   * of the two carries the wheel, and in which sense its turn is the carrier's, is told from what
   * was measured: the one whose own turn the carrier's has matched best over the ticks with turning
   * to tell by (get_carrier_link).
   *
   * The fit (CarrierFit) takes the link's turn as so much per cm the leg moves, which a 5-bar's is
   * not: per cm it changes by half again with the leg's height and by as much between its two links
   * with its fore/aft, and a fit that has forgotten the last walk (a second ago) gives a walk's
   * first ticks no turn at all. The link's own direction, out of the leg's kinematics, has none of
   * that to learn.
   *
   * chassis_rate: the chassis' own turn rate over the tick (rad/s, about the wheel's axis, in the
   * carrier's sense). The carrier's measured turn is the link's in the world, the links' directions
   * are against the chassis: the chassis' own turn is taken out before the two are compared, or a
   * base pitching through a lift tells the wrong link.
   */
  void measure_links(float dt, const Vec2d &link_angles, bool valid, float chassis_rate = 0.0f);

  /**
   * Those links' turn rates (rad/s) over the coming tick, as the servo lag model has the leg move
   * under the commands just sent (after Predict); or none.
   */
  void predict_links(const Vec2d &model_link_rate_next, bool valid);

  /**
   * The link that carries the wheel: 0 or 1 (the first or the second given to measure_links),
   * out_sense +1 or -1 for how its turn is the carrier's; kNone while not yet told.
   */
  int get_carrier_link(float &out_sense) const;

  /**
   * The carrier's link is told and its turn over the coming tick was
   * given: get_link_carrier_rate may be used.
   */
  bool has_link_feed() const;

  /**
   * The carrier's turn rate (rad/s) over the coming tick by its link's own kinematics: what was
   * measured over the tick just gone, plus the change in the link's turn the model has from that
   * tick to the next.
   */
  float get_link_carrier_rate() const;

  /**
   * The leg's motion over the coming tick as its motors' own profiles give it (follow_motors runs
   * them again on the commands they were sent: a 5-bar's hips): the wheel centre's rates (cm/s,
   * chassis x and z) and its two links' turn rates (rad/s); or none. The lag model the other feeds
   * take the change from is a first-order lag, and the motors are not: their setpoints run a
   * command interval behind the commands along the line through them, within a speed and an
   * acceleration. At a walk's first tick the model has the leg a good way into its speed and the
   * tick after hardly faster, where the motor is slow off the mark and at full speed the tick after
   * -- so a walk's start and its stop each sent the wheel a tick's worth of the wrong speed.
   */
  void predict_motion(const Vec2d &leg_rate_next, const Vec2d &link_rate_next, bool valid);

  /**
   * The carrier's link is told and the leg's motion over the coming tick
   * was given: get_motion_leg_x_rate and get_motion_carrier_rate may be used.
   */
  bool has_motion_feed() const;

  /** The leg's fore/aft rate (cm/s) over the coming tick by its motors' profiles. */
  float get_motion_leg_x_rate() const { return static_cast<float>(motion_leg_rate_.x()); }

  /**
   * The carrier's turn rate (rad/s) over the coming tick by them: its link's turn, plus what the
   * carrier turned over the tick just gone that its link's measured turn does not account for (the
   * chassis' own pitching).
   */
  float get_motion_carrier_rate() const;

  /**
   * The leg's two motors' profiles run again here, on the commands they are sent (a 5-bar's hips;
   * rad): a copy of the follower the robot base steps for each (rammp::motion::Follower), given the
   * same commands at the same times. Commands are the ones just sent, at simulation time now (s);
   * out_now is where the two setpoints stand now and out_next where they will a tick (dt) on.
   * max_rate and max_accel are the motors' own.
   *
   * The copies start at rest where the motors are (measured) -- the first call, the first after
   * forget_motors, and after a silence longer than kMotorReplicaSilenceSeconds or a clock that ran
   * back -- and from then on take nothing measured: what they give is the commands' doing alone.
   * (Run from where the hips were measured to be and as fast as they were measured to turn, each
   * tick, the wheel's command followed every shake of its own leg a tick late: a loaded centre
   * wheel on a cross slope rocked the robot from one centre wheel to the other at the tick rate.)
   * False for a tick that is no tick (dt 0 or less).
   *
   * Cadence: the commands' interval and delay as the controller has followed them all along (the
   * base's followers are as old); copies begun afresh take it up, or their delay would be the one
   * this crossing's first frames show. None: they find their own. How far behind the commands it
   * runs (delay_intervals, jitter_margin) they take at every call.
   */
  bool follow_motors(double now, double dt, const Vec2d &commands, const Vec2d &measured,
                     const Vec2d &max_rate, const Vec2d &max_accel, Vec2d &out_now, Vec2d &out_next,
                     const rammp::motion::CommandInterval *cadence = nullptr);
  void forget_motors() { motor_replicas_ = false; }

private:
  CarrierFit fit_;
  Vec2d last_xz_ = Vec2d{};
  bool has_last_ = false;
  Vec2d measured_rate_ = Vec2d{};
  float measured_carrier_ = 0.0f;
  Vec2d model_rate_last_ = Vec2d{};
  Vec2d change_ = Vec2d{};

  /**
   * The links (measure_links / predict_links): their directions at the last tick, the misfit of
   * each taken either way round against the carrier's measured turn (first +, first -, second +,
   * second -) and the turning behind it, and the model's turn rates over the tick just gone and the
   * one to come.
   */
  Vec2d last_link_angles_ = Vec2d{};
  bool has_last_links_ = false;
  double link_misfit_[4] = {0.0, 0.0, 0.0, 0.0};
  double link_turn_ = 0.0;
  Vec2d model_link_rate_last_ = Vec2d{};
  Vec2d model_link_rate_next_ = Vec2d{};
  bool model_links_last_ = false;
  bool model_links_next_ = false;
  /**
   * The links' measured turn rates over the tick just gone (measure_links); the leg's motion over
   * the coming tick by its motors' profiles (predict_motion); the copies of its motors' profiles
   * and the simulation time they stand at (follow_motors).
   */
  Vec2d measured_link_rate_ = Vec2d{};
  bool measured_links_ = false;
  Vec2d motion_leg_rate_ = Vec2d{};
  Vec2d motion_link_rate_ = Vec2d{};
  bool motion_next_ = false;
  rammp::motion::Follower motor_replica_[2];
  double motor_replica_time_ = 0.0;
  bool motor_replicas_ = false;
};

/**
 * What the controller keeps between ticks to drive by: the stall watch, the watch on a stop at the
 * commit point, a feed for each leg's wheel, in Legs order, and the rider's stick.
 */
struct DriveState {
  StallWatch stall;
  RestWatch commit_rest;
  std::vector<WheelFeed> feeds;
  StickGate stick;
  /**
   * The chassis' rotation at the last tick the feeds measured over, for
   * its own turn over the next (WheelFeed::measure_links).
   */
  Quat last_chassis = Quat{};
  bool has_last_chassis = false;
};

/**
 * A 5-bar with its hips at hips (rad; A, B): its endpoint (the robot's x-z, cm, as its controller's
 * targets are) and the directions (rad, in the linkage's own x-z plane) of its two distal links,
 * knee to endpoint, arm A's then arm B's. False where the links do not meet there.
 */
bool five_bar_pose(const linkage::FiveBarSpec &spec, const Vec2d &hips, Vec2d &out_end,
                   Vec2d &out_links);

/**
 * The directions of a 5-bar's two distal links (five_bar_pose) with its endpoint at At (the robot's
 * x-z, cm): by the hips' angles there, whatever the knees' and motors' ranges say (a leg pressed a
 * little past one is still where it is). False where its kinematics do not solve there.
 */
bool five_bar_links_at(const linkage::FiveBarSpec &spec, const Vec2d &at, Vec2d &out_links);

/**
 * A first-order follower (time constant lag) of command, dt on from
 * value: the servo lag model.
 */
float lag_step(float value, float command, float dt, float lag);

/**
 * The speed trim's integral gain (1/s) and its bound (cm/s); it runs only while the command is
 * steady: within kSpeedTrimSteadyCmS of itself as the chassis follows it.
 */
constexpr double kSpeedTrimGain = 1.0;
constexpr double kSpeedTrimMaxCmS = 45.0;
constexpr double kSpeedTrimSteadyCmS = 1.0;
/**
 * The trim runs only on a grade steeper than this (deg, along the heading); on less it fades
 * (kSpeedTrimFadeSeconds) -- a shortfall on the level is something holding a wheel back (a leg
 * moving, a tyre scrubbing), which more drive would only fight, slewing the robot.
 */
constexpr double kSpeedTrimGradeDeg = 2.0;
constexpr double kSpeedTrimFadeSeconds = 1.0;
/**
 * On level ground, where a program trims there at all, the trim is
 * bounded to this either way (cm/s).
 */
constexpr double kSpeedTrimLevelMaxCmS = 6.0;
/**
 * The most of the measured speed's shortfall (cm/s, either way) the trim integrates on one tick: a
 * large one is a transient the chassis' own lag is still taking out (coming out of a roll back,
 * say), not the steady error a grade leaves, and integrated whole it winds the trim up past what
 * the grade needs.
 */
constexpr double kSpeedTrimMaxErrorCmS = 8.0;

/**
 * One tick of the speed trim (cm/s): the integral, at kSpeedTrimGain, of how far the chassis'
 * measured speed falls short of its command as the chassis can follow it (command_followed_cm_s:
 * the command through the drive's lag and the speed measurement's window; at most
 * kSpeedTrimMaxErrorCmS of it a tick), bounded by kSpeedTrimMaxCmS. Added to what the carrying
 * driven wheels are asked, it makes the chassis go at its command where the wheels' own speed loops
 * (proportional: they carry a load only with a speed error) would not: on a grade, a robot asked to
 * stop rolls on at the speed error its weight along the slope needs. Unchanged while the
 * measurement is not valid, and while the command (command_cm_s) is more than kSpeedTrimSteadyCmS
 * from itself as followed -- braking or speeding up, the chassis' own lag (which no model has
 * exactly) is most of the difference, and an integral of it overshoots the speed at the end of the
 * ramp. The follower must start from the chassis' signed measured speed (a robot rolling back is
 * not at rest).
 */
double speed_trim_step(double trim, double command_cm_s, double command_followed_cm_s,
                       double measured_cm_s, bool measured_valid, bool on_grade, double dt);

/**
 * The speed trim kept under a hard braking cap (cm/s): once the chassis goes faster than the cap
 * (measured_cm_s over cap_cm_s, the speed it can still brake short of a window from), the trim
 * forward is cut to the room between the drive command (command_cm_s) and the cap -- the trim
 * carries a grade's load at the speed asked, it never takes the chassis past where it can stop.
 * Under the cap, or backward (down a grade, or a robot rolling back), it is left alone: cut
 * whenever the cap merely binds the command, it would slow a robot on a grade under the command the
 * cap allows.
 */
double speed_trim_under_cap(double trim, double measured_cm_s, double command_cm_s,
                            double cap_cm_s);

/**
 * The drive command as the measured speed can follow it, one tick on: the command through the
 * chassis' lag behind it (kDriveLagSeconds), then through the speed measurement's own
 * (kDriveLagSeconds: half its 0.3 s window) -- two first-order stages, A and b, kept by the caller.
 * Returns b: what speed_trim_step compares the measured speed with.
 */
double speed_follow_step(double &a, double &b, double command_cm_s, double dt);

/**
 * The heading correction (rad, positive turning towards the robot's +Y) for a chassis offset_cm to
 * the +Y side of the line it follows: back towards the line, gain_deg_per_cm per cm, at most
 * max_deg either way.
 */
double cross_track_steer(double offset_cm, double gain_deg_per_cm, double max_deg);

/**
 * The sideways speed command's gain on the offset (1/s), its integral's
 * gain (1/s^2) and the most either asks (cm/s).
 */
constexpr double kLateralGain = 2.0;
constexpr double kLateralTrimGain = 2.0;
constexpr double kLateralMaxCmS = 30.0;

/**
 * The sideways speed (cm/s, towards the robot's +Y) to ask of the wheels that can roll the chassis
 * sideways (omni wheels whose hubs are turned off the heading) for a chassis offset_cm to the +Y
 * side of its line: back towards it, kLateralGain per cm, plus an integral of the offset (trim,
 * cm/s, kept by the caller) that carries a steady sideways push -- the robot's weight on a cross
 * slope, with nothing else holding it. The integral runs only while such wheels drive (authority);
 * both bounded by kLateralMaxCmS.
 */
double lateral_speed(double &trim, double offset_cm, bool authority, double dt);

/**
 * The angle (rad) a body turned about axis (a unit vector, world) from one world rotation to the
 * next: positive by the right-hand rule in the quaternion algebra, which is the sense a wheel rolls
 * forward in about Up x its rolling direction.
 */
double turn_about(const Quat &from, const Quat &to, const Vec3d &axis);

/** The leg's part of a driven wheel's speed command (wheel_leg_part). */
struct WheelLegPart {
  /**
   * How fast the leg carries the wheel fore/aft over the tick to come
   * (cm/s): added to the chassis speed the wheel is asked.
   */
  float leg_x_rate = 0.0f;
  /**
   * How fast the link the wheel hangs from turns over it (rad/s): taken
   * off the wheel joint's rate.
   */
  float carrier_rate = 0.0f;
};

/**
 * What a driven wheel's speed command carries for its leg's own motion over the tick to come, out
 * of the leg's feed (WheelFeed; none: nothing): by feed_mode (0 the fitted carrier, 1 the link's
 * own kinematics where told, 2 the motors' profiles where given), the carrier's turn only with
 * carrier_term.
 *
 * followed: the wheel's speed loop follows its leg itself, every physics step -- then nothing: the
 * command is the speed the wheel is to roll the chassis at, and the leg's part sent as well would
 * be counted twice. What this function gives is a tick old by the time the wheel runs on it -- the
 * leg as measured over the tick gone, with a model's change -- which is right for a leg that moves
 * as told and wrong by the loop's gain times the difference for one that starts, stops or shakes
 * under its load.
 */
WheelLegPart wheel_leg_part(const WheelFeed *feed, int feed_mode, bool carrier_term, bool followed);

} // namespace rammp::curb
