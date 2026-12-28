#pragma once

#include <optional>
#include <vector>

#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"

/**
 * The curb controller's telemetry: the chassis speed it measures and the run statistics it keeps
 * (RunStats), as plain C++ fed one tick at a time, so that both can be tested on made-up motion.
 */
namespace rammp::curb {

/** Measured speeds below this count as stopped (cm/s). */
constexpr float kStopSpeedCmS = 2.0f;
/** A spell below kStopSpeedCmS lasting at least this long is a stop (s). */
constexpr float kMinStopSeconds = 0.2f;
/**
 * The chassis speed is measured over this window (s): shorter ones read
 * the pivots' jitter as speed.
 */
constexpr float kSpeedWindowSeconds = 0.3f;
/**
 * The robot is under way once its measured speed reaches this (cm/s):
 * stops are counted from here.
 */
constexpr float kFirstMotionSpeedCmS = 5.0f;
/**
 * The least speed worth calling rolling, as a fraction of the drive speed: the speed minima start
 * once the measured speed has risen this far from rest, so that a standing start's own acceleration
 * is not its slowest moment.
 */
constexpr float kCruiseFloorFraction = 0.25f;
/**
 * A rise from rest that falls back this far below the most it reached (cm/s) has ended without
 * reaching the floor: the robot is slowing, and the speed minima count from there. More than the
 * speed window's frame-to-frame jitter at a steady speed.
 */
constexpr float kRiseDropCmS = 2.0f;

/**
 * The base's inclination from level (deg) at a pitch and a roll (deg): the angle its plane makes
 * with the horizontal, atan(sqrt(tan^2 pitch + tan^2 roll)) -- its total tilt, whichever way it
 * leans. Pitch and roll are the elevations of its forward and +Y axes as chassis_frame_from builds
 * them (the plane through both rises tan pitch along the heading and tan roll across it). What
 * max_planned_tilt_deg and max_tilt_deg bound.
 */
inline double inclination_deg(double pitch_deg, double roll_deg) {
  const double tp = tan(deg_to_rad(pitch_deg));
  const double tr = tan(deg_to_rad(roll_deg));
  return rad_to_deg(atan(sqrt(tp * tp + tr * tr)));
}

/**
 * Whether a measured attitude is past the safety limit max_tilt_deg: its
 * inclination over it, whichever way it leans (not pitch or roll each).
 */
inline bool over_max_tilt(double pitch_deg, double roll_deg, double max_tilt_deg) {
  return inclination_deg(pitch_deg, roll_deg) > max_tilt_deg;
}

/**
 * The chassis' ground speed along its heading, over the last
 * kSpeedWindowSeconds of samples.
 */
class MotionWindow {
public:
  /**
   * Add a sample: a time (s) and the chassis' horizontal position (cm) and unit heading then. A
   * time before the last one starts the window again (the clock was reset); one equal to it
   * replaces the last sample (no time has passed).
   */
  void add(double time, const Vec2d &position, const Vec2d &forward);

  void reset();

  bool has_sample() const { return count(samples_) > 0; }

  /** True once the samples span the whole window. */
  bool is_full() const;

  /**
   * Speed (cm/s) along the latest heading, from the oldest sample held
   * to the newest; 0 with fewer than two.
   */
  float get_speed() const;

  /** The newest sample's position and heading. */
  Vec2d get_position() const { return has_sample() ? samples_.back().position : Vec2d{}; }
  Vec2d get_forward() const { return forward_; }

private:
  struct Sample {
    double time = 0.0;
    Vec2d position = Vec2d{};
  };
  /** Oldest first: the newest sample at least the window old, then every one after it. */
  std::vector<Sample> samples_;
  Vec2d forward_ = Vec2d(1.0, 0.0);
};

/** What the controller measured and commanded on one of its ticks. */
struct RunTick {
  /** Simulated seconds since the last tick, and since the crossing began. */
  float delta_seconds = 0.0f;
  double elapsed = 0.0;

  float commanded_speed = 0.0f;
  float measured_speed = 0.0f;
  /** measured_speed spans the whole window; a shorter one is not used. */
  bool measured_speed_valid = false;

  float pitch_deg = 0.0f;
  float roll_deg = 0.0f;
  /** The gait means to hold an attitude this tick, and which. */
  bool attitude_planned = false;
  float planned_pitch_deg = 0.0f;
  float planned_roll_deg = 0.0f;

  /** Some leg has been commanded away from where it began. */
  bool legs_moved = false;
  /** The largest leg error against the servo lag model. */
  float leg_error_cm = 0.0f;

  /** Measured this tick, when the gait has them to measure. */
  std::optional<float> swing_clearance_cm;
  std::optional<float> measured_margin_cm;

  /** The chassis against where the crossing began. */
  float lateral_drift_cm = 0.0f;
  float yaw_change_deg = 0.0f;
};

/**
 * Accumulates RunStats over a crossing.
 *
 * Attitude, leg error, margins, clearance, drift and the clocks count on every tick from Begin: a
 * robot can tilt, lag or stand on a poor margin before it moves. The speed and stop figures wait
 * for motion: stops and the time below kStopSpeedCmS count once the robot is under way
 * (kFirstMotionSpeedCmS), and the speed minima once it has also finished rising from rest -- its
 * measured speed has reached the cruise floor, or fallen kRiseDropCmS back from the most it
 * reached. A robot that never finishes rising has its minima from first motion.
 */
class RunStatsTracker {
public:
  /**
   * A crossing begins: clear everything, and keep what the plan said.
   * cruise_floor_speed is the speed (cm/s) that ends the rise from rest.
   */
  void begin(float planned_min_speed, float planned_max_tilt_deg, float planned_crossing_seconds,
             std::optional<float> planned_min_margin_cm, float cruise_floor_speed);

  /**
   * One controller tick, every one from Begin to the one that ends the
   * crossing. After End nothing counts.
   */
  void tick(const RunTick &in);

  /**
   * The plan's figures, for a plan that came after Begin (one made off the
   * control thread for a crossing begun on the move).
   */
  void set_plan(float planned_min_speed, float planned_max_tilt_deg, float planned_crossing_seconds,
                std::optional<float> planned_min_margin_cm);

  /**
   * The seat's height the crossing holds, the rider's as it found it, and whether the rider's did
   * not fit (RunStats::seat_height_cm, rider_seat_height_cm, seat_lowered).
   */
  void set_seat(float height_cm, float rider_height_cm, bool lowered) {
    stats_.seat_height_cm = height_cm;
    stats_.rider_seat_height_cm = rider_height_cm;
    stats_.seat_lowered = lowered;
  }

  /** The gait stopped, held or re-planned on purpose. */
  void add_planned_stop();
  void add_hold();
  void add_replan();

  /**
   * A re-plan, whose plan's figures join those of the plans before it: the planned least speed and
   * margin are the least over every plan the crossing ran on.
   */
  void add_replan(float planned_min_speed, std::optional<float> planned_min_margin_cm);

  /**
   * The crossing ended -- Done, or a fault or abort -- at elapsed, in this attitude, which counts
   * towards the largest tilt (a tilt fault ends on a tick Tick never saw).
   */
  void end(double elapsed, float pitch_deg, float roll_deg);

  const RunStats &get() const { return stats_; }
  bool is_under_way() const { return under_way_; }
  /** The rise from rest is over: the speed minima count from here. */
  bool has_risen() const { return risen_; }
  bool has_ended() const { return ended_; }

private:
  /** The speed and stop figures for one tick. */
  void tick_speed(const RunTick &in);

  RunStats stats_;
  bool under_way_ = false;
  bool risen_ = false;
  bool ended_ = false;
  float cruise_floor_ = 0.0f;
  /** The most the measured speed reached while rising from rest. */
  float rise_peak_ = 0.0f;
  /**
   * The least speeds from first motion, reported until the rise ends
   * (both start on a tick with a valid measured speed).
   */
  float motion_min_commanded_ = 0.0f;
  float motion_min_measured_ = 0.0f;
  /** The least speeds from the end of the rise. */
  float risen_min_commanded_ = 0.0f;
  float risen_min_measured_ = 0.0f;
  /** When a leg was first commanded to move (s since Begin), or < 0. */
  double legs_moved_at_ = -1.0;
  /** When the current spell below kStopSpeedCmS began, or < 0. */
  double below_stop_since_ = -1.0;
  bool stop_counted_ = false;
  bool swing_seen_ = false;
  bool margin_seen_ = false;
  /** Some plan the crossing ran on planned a margin. */
  bool planned_margin_ = false;
};

/** What the controller keeps between ticks for its telemetry. */
struct RunTelemetry {
  MotionWindow motion;
  /**
   * The seat platform's pivot (SeatSpec::tilt_motor), along the
   * chassis' heading: the rider's ground speed.
   */
  MotionWindow rider;
  RunStatsTracker stats;
  /** Where the chassis was, and which way it faced, when the crossing began. */
  Vec2d start_position = Vec2d{};
  Vec2d start_forward = Vec2d(1.0, 0.0);
};

} // namespace rammp::curb
