#include "rammp_curb/run_stats.hpp"

#include <optional>

#include "rammp_math/math.hpp"

namespace rammp::curb {
// --- MotionWindow -----------------------------------------------------------

void MotionWindow::add(double time, const Vec2d &position, const Vec2d &in_forward) {
  if (count(samples_) > 0) {
    if (time < samples_.back().time) {
      // The clock went back: a reset, and the robot is somewhere else.
      samples_.clear();
    } else if (time <= samples_.back().time) {
      samples_.back().position = position;
      forward_ = in_forward;
      return;
    }
  }
  samples_.push_back({time, position});
  forward_ = in_forward;
  // Keep the newest sample that is at least the window old, and nothing
  // older: the speed then always spans the whole window, or a little more.
  while (count(samples_) > 2 && time - samples_[1].time >= kSpeedWindowSeconds) {
    samples_.erase(samples_.begin());
  }
}

void MotionWindow::reset() { samples_.clear(); }

bool MotionWindow::is_full() const {
  return count(samples_) >= 2 &&
         samples_.back().time - samples_[0].time >= kSpeedWindowSeconds - 1e-4;
}

float MotionWindow::get_speed() const {
  if (count(samples_) < 2) {
    return 0.0f;
  }
  const double span = samples_.back().time - samples_[0].time;
  if (span <= 0.0) {
    return 0.0f;
  }
  return static_cast<float>(dot(samples_.back().position - samples_[0].position, forward_) / span);
}

// --- RunStatsTracker ----------------------------------------------------------

void RunStatsTracker::begin(float planned_min_speed, float planned_max_tilt_deg,
                            float planned_crossing_seconds,
                            std::optional<float> planned_min_margin_cm, float cruise_floor_speed) {
  *this = RunStatsTracker();
  stats_.planned_min_speed = planned_min_speed;
  stats_.planned_max_tilt_deg = planned_max_tilt_deg;
  stats_.planned_crossing_seconds = planned_crossing_seconds;
  stats_.min_planned_margin_cm = planned_min_margin_cm.value_or(0.0f);
  planned_margin_ = planned_min_margin_cm.has_value();
  cruise_floor_ = cruise_floor_speed;
}

void RunStatsTracker::tick(const RunTick &in) {
  if (ended_) {
    return;
  }
  if (in.legs_moved && legs_moved_at_ < 0.0) {
    legs_moved_at_ = in.elapsed;
  }
  if (legs_moved_at_ >= 0.0) {
    stats_.crossing_seconds = static_cast<float>(in.elapsed - legs_moved_at_);
  }

  tick_speed(in);

  stats_.max_abs_pitch_deg = max(stats_.max_abs_pitch_deg, abs(in.pitch_deg));
  stats_.max_abs_roll_deg = max(stats_.max_abs_roll_deg, abs(in.roll_deg));
  stats_.max_inclination_deg = max(stats_.max_inclination_deg,
                                   static_cast<float>(inclination_deg(in.pitch_deg, in.roll_deg)));
  if (in.attitude_planned) {
    const float error =
        max(abs(in.pitch_deg - in.planned_pitch_deg), abs(in.roll_deg - in.planned_roll_deg));
    stats_.max_attitude_error_deg = max(stats_.max_attitude_error_deg, error);
  }
  stats_.max_leg_error_cm = max(stats_.max_leg_error_cm, in.leg_error_cm);
  if (in.swing_clearance_cm.has_value()) {
    stats_.min_swing_clearance_cm =
        swing_seen_ ? min(stats_.min_swing_clearance_cm, in.swing_clearance_cm.value())
                    : in.swing_clearance_cm.value();
    swing_seen_ = true;
  }
  if (in.measured_margin_cm.has_value()) {
    stats_.min_measured_margin_cm =
        margin_seen_ ? min(stats_.min_measured_margin_cm, in.measured_margin_cm.value())
                     : in.measured_margin_cm.value();
    margin_seen_ = true;
  }
  stats_.lateral_drift_cm = in.lateral_drift_cm;
  stats_.yaw_change_deg = in.yaw_change_deg;
}

void RunStatsTracker::tick_speed(const RunTick &in) {
  if (!under_way_) {
    if (!in.measured_speed_valid || in.measured_speed < kFirstMotionSpeedCmS) {
      return;
    }
    under_way_ = true;
    motion_min_commanded_ = in.commanded_speed;
    motion_min_measured_ = in.measured_speed;
    rise_peak_ = in.measured_speed;
  }

  motion_min_commanded_ = min(motion_min_commanded_, in.commanded_speed);
  if (in.measured_speed_valid) {
    motion_min_measured_ = min(motion_min_measured_, in.measured_speed);
    if (!risen_) {
      // A standing start passes through every speed below the floor on its way up; none of them is
      // the robot slowing. The rise is over once it reaches the floor (at once, for a robot already
      // rolling) or turns back down short of it.
      if (in.measured_speed >= cruise_floor_ || in.measured_speed <= rise_peak_ - kRiseDropCmS) {
        risen_ = true;
        risen_min_commanded_ = in.commanded_speed;
        risen_min_measured_ = in.measured_speed;
      }
      rise_peak_ = max(rise_peak_, in.measured_speed);
    }
    if (in.measured_speed < kStopSpeedCmS) {
      stats_.seconds_below_stop_speed += in.delta_seconds;
      if (below_stop_since_ < 0.0) {
        below_stop_since_ = in.elapsed;
      }
      // Timed from the first tick below to this one, so a single slow
      // tick is never a stop however long it was.
      if (!stop_counted_ && in.elapsed - below_stop_since_ >= kMinStopSeconds - 1e-6) {
        ++stats_.stops;
        stop_counted_ = true;
      }
    } else {
      below_stop_since_ = -1.0;
      stop_counted_ = false;
    }
  }
  if (risen_) {
    risen_min_commanded_ = min(risen_min_commanded_, in.commanded_speed);
    if (in.measured_speed_valid) {
      risen_min_measured_ = min(risen_min_measured_, in.measured_speed);
    }
    stats_.min_commanded_speed = risen_min_commanded_;
    stats_.min_measured_speed = risen_min_measured_;
  } else {
    stats_.min_commanded_speed = motion_min_commanded_;
    stats_.min_measured_speed = motion_min_measured_;
  }
}

void RunStatsTracker::set_plan(float planned_min_speed, float planned_max_tilt_deg,
                               float planned_crossing_seconds,
                               std::optional<float> planned_min_margin_cm) {
  stats_.planned_min_speed = planned_min_speed;
  stats_.planned_max_tilt_deg = planned_max_tilt_deg;
  stats_.planned_crossing_seconds = planned_crossing_seconds;
  stats_.min_planned_margin_cm = planned_min_margin_cm.value_or(0.0f);
  planned_margin_ = planned_min_margin_cm.has_value();
}

void RunStatsTracker::add_planned_stop() {
  if (!ended_) {
    ++stats_.planned_stops;
  }
}

void RunStatsTracker::add_hold() {
  if (!ended_) {
    ++stats_.holds;
  }
}

void RunStatsTracker::add_replan() {
  if (!ended_) {
    ++stats_.replans;
  }
}

void RunStatsTracker::add_replan(float planned_min_speed,
                                 std::optional<float> planned_min_margin_cm) {
  if (ended_) {
    return;
  }
  ++stats_.replans;
  stats_.planned_min_speed = min(stats_.planned_min_speed, planned_min_speed);
  if (planned_min_margin_cm.has_value()) {
    stats_.min_planned_margin_cm =
        planned_margin_ ? min(stats_.min_planned_margin_cm, planned_min_margin_cm.value())
                        : planned_min_margin_cm.value();
    planned_margin_ = true;
  }
}

void RunStatsTracker::end(double elapsed, float pitch_deg, float roll_deg) {
  if (ended_) {
    return;
  }
  ended_ = true;
  stats_.final_pitch_deg = pitch_deg;
  stats_.final_roll_deg = roll_deg;
  // A crossing stopped by a tilt ends on a tick that was not counted:
  // the tilt that stopped it is still the largest, moving or not.
  stats_.max_abs_pitch_deg = max(stats_.max_abs_pitch_deg, abs(pitch_deg));
  stats_.max_abs_roll_deg = max(stats_.max_abs_roll_deg, abs(roll_deg));
  stats_.max_inclination_deg =
      max(stats_.max_inclination_deg, static_cast<float>(inclination_deg(pitch_deg, roll_deg)));
  if (legs_moved_at_ >= 0.0) {
    stats_.crossing_seconds = static_cast<float>(elapsed - legs_moved_at_);
  }
}

} // namespace rammp::curb
