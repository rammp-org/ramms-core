#pragma once

#include "rammp_math/fixed_vector.hpp"
#include "rammp_math/math.hpp"

/**
 * A setpoint eased toward a target no faster than an actuator moves: its rate
 * capped at max_rate and changing no faster than max_accel (a trapezoid in the
 * rate, with the stop ahead of the target planned so it arrives at rest), or,
 * with no acceleration limit, a pure rate limit. What a real position servo
 * does with a step command, done here so a simulated servo with the gains to
 * follow anything moves no faster than the actuator it stands for.
 */
namespace rammp::motion {
/**
 * Step Setpoint (and its Rate, per second) toward Target over dt seconds,
 * rate within max_rate and acceleration within max_accel (either 0: no
 * limit of that kind). With neither limit the setpoint jumps to the
 * target. A target moved to just ahead of a setpoint already on its way,
 * nearer than it can stop within, is stopped on at once, over max_accel
 * (step_toward_moving passes it and comes back). Returns the new setpoint.
 */
double step_toward(double &setpoint, double &rate, double target, double max_rate, double max_accel,
                   double dt);

/**
 * step_toward for a target moving at target_rate (per second), Target being
 * where it is at the start of the step: the setpoint closes on it under
 * the same limits and then moves with it, rather than stopping where the
 * target was. A target faster than max_rate is chased at max_rate. One that
 * stops short of a setpoint still moving with it is passed by the
 * setpoint's stopping distance, and come back to, at the acceleration
 * limit (step_toward would stop on it at once); otherwise, with target_rate
 * 0, the same as step_toward.
 */
double step_toward_moving(double &setpoint, double &rate, double target, double target_rate,
                          double max_rate, double max_accel, double dt);

/** The longest gap (s) between two commands that Follower still draws a
 *  line across, and the most its delay grows to: a command after a
 *  longer silence is a new target, not the next point of a motion. */
constexpr double kMaxInterpolationGapSeconds = 0.15;

/** Follower's delay, in command intervals, on top of its jitter margin
 *  (CommandInterval::delay): the line to a command is drawn by the time
 *  the target gets there when the commands come on time. (1.3 intervals
 *  before: 0.08 s of delay at 16 Hz on every command.) A command
 *  that comes late finds the target already at the last one's, and it
 *  holds there until the command comes: the motion stutters on uneven
 *  frames unless a jitter margin is given (kFollowJitterMargin). */
constexpr double kFollowDelayIntervals = 1.0;

/** How many of the commands' measured jitters (CommandInterval::jitter)
 *  Follower's delay runs behind them on top of kFollowDelayIntervals:
 *  none by default -- the jitter estimate follows the late frames, and in
 *  a capped 16 Hz editor two of them came to 0.4 interval, more than the
 *  1.3's whole margin; 2 for a frame rate that is uneven enough to stutter
 *  . */
constexpr double kFollowJitterMargin = 0.0;

/** How fast Follower's estimate of the command interval follows each new
 *  one (the weight of the newest): slowly, as every change of the delay
 *  moves the target in time. */
constexpr double kIntervalSmoothing = 0.03;

/** How fast the jitter estimate follows a gap further off the interval
 *  than it has (a late frame: soon) and one nearer (slowly). */
constexpr double kJitterRiseSmoothing = 0.1;
constexpr double kJitterFallSmoothing = 0.02;

/** How fast (s of delay per s) Follower's delay may grow and shrink
 *  toward its commands' (CommandInterval::delay): the target slows by as
 *  much while it grows and speeds up by as much while it shrinks. Stepped
 *  at each command instead, the target jumped back a little every frame
 *  and the setpoint's rate dipped to close the gap. */
constexpr double kDelayRiseRate = 0.1;
constexpr double kDelayFallRate = 0.005;

/**
 * A command stream's interval and jitter (s), both smoothed: the delay a
 * follower of the stream needs (Delay) so that a command that comes late
 * still finds the line drawn to it. Follower keeps one of its commands;
 * the curb controller and its executor keep one of their frames, to know
 * the delay their commands run behind.
 */
struct CommandInterval {
  /** How far behind its commands a profile runs, in intervals, and in
   *  measured jitters on top of that. More: smoother through uneven frames,
   *  slower to react. */
  double delay_intervals = kFollowDelayIntervals;
  double jitter_margin = kFollowJitterMargin;
  /** The interval (s); 0 before the first gap. */
  double interval = 0.0;
  /** The gaps' mean distance from the interval (s). */
  double jitter = 0.0;

  /** One gap (s) between two commands. A gap over
   *  kMaxInterpolationGapSeconds is a silence, not an interval: left out.
   *  The first gap starts the jitter at kFirstJitterShare of itself, so the
   *  delay starts where it once stood (1.3 intervals) and comes down as
   *  the frames show themselves even. */
  void note(double gap);

  /** The delay (s): delay_intervals intervals and jitter_margin jitters, at
   *  most kMaxInterpolationGapSeconds; 0 before the first gap. */
  double delay() const;

  /** The delay as a follower runs it (Follower::delay): Delay, slewed
   *  toward as time goes on (kDelayRiseRate / kDelayFallRate) and taken
   *  outright the first time there is one. Advance moves it on by dt
   *  (s); a stream's other readers (the curb's controller and executor)
   *  advance theirs with their frames, so the delay they plan with is the
   *  one the follower runs, not the estimate it slews toward. */
  void advance(double dt);
  double slewed_delay() const { return slewing_ ? slewed_ : delay(); }
  /** Start the slew from Delay (s): a reader that begins again (each
   *  crossing's executor) takes up where a longer-lived one stands. */
  void seed(double delay) {
    slewed_ = delay;
    slewing_ = delay > 0.0;
  }

  static constexpr double kFirstJitterShare = 0.15;

private:
  double slewed_ = 0.0;
  bool slewing_ = false;
};

/**
 * A position command that arrives once per game frame, followed by a
 * setpoint stepped every physics step. Each command is a point, stamped
 * with the time it was first seen; the target runs along the line through
 * those points its delay behind (CommandInterval::delay: kFollowDelayIntervals
 * of the commands' interval and kFollowJitterMargin of their jitter, both
 * measured and smoothed), and the setpoint follows the target. The
 * line's slopes come from the stamps, so frames of uneven length still
 * make a smooth motion, where easing to each command as it came made a
 * staircase at the frame rate -- a jitter buffer, the way a servo drive
 * takes a slower position stream. The setpoint passes a command only
 * where the commands stop dead while it moves, by its stopping distance
 * at max_accel. The first command, and one after a silence over
 * kMaxInterpolationGapSeconds, start a new line; a jump faster than
 * max_rate is chased at it.
 */
struct Follower {
  double setpoint = 0.0;
  double rate = 0.0;

  /** Hold Value, at rest, with no command. */
  void reset(double value);

  /** Take up a command stream's interval, jitter and delay as another
   *  reader of the same stream has them (after Reset, before the first
   *  Command): a follower begun in the middle of a stream then runs the
   *  delay one that has followed it all along does, rather than the delay
   *  its own first gaps show, which it would be slow to slew down from. */
  void seed_cadence(const CommandInterval &from) { cadence_ = from; }

  /** How far behind its commands it runs (CommandInterval::delay_intervals,
   *  jitter_margin), from here on: the delay slews to it. */
  void set_delay(double intervals, double margin) {
    cadence_.delay_intervals = intervals;
    cadence_.jitter_margin = margin;
  }

  /** A command, first seen at time Now (s). */
  void command(double new_target, double now);

  /** One step from Now to Now + dt; returns the setpoint. With no
   *  command yet, the setpoint holds. */
  double step(double now, double dt, double max_rate, double max_accel);

  /** Where the target stands at time Now, and (out_rate) how fast it moves. */
  double target_at(double now, double *out_rate = nullptr) const;

  /** How far (s) the target runs behind the commands: its commands'
   *  delay (CommandInterval::delay), slewed (kDelayRiseRate /
   *  kDelayFallRate) as Step goes. */
  double delay() const;

private:
  struct Point {
    double time = 0.0;
    double value = 0.0;
  };
  /** The commands the target has yet to pass, and the one it is leaving. */
  FixedVector<Point, 16> points_;
  /** The commands' interval and jitter (smoothed; none before the second
   *  command), and the delay the target runs behind, slewed toward theirs
   *  (CommandInterval::slewed_delay). */
  CommandInterval cadence_;
};
} // namespace rammp::motion
