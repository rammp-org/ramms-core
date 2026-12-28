#include "rammp_motion/follower.hpp"

namespace rammp::motion {
/** step_toward, and with soft_arrival a setpoint that reaches the target
 *  still moving faster than it can stop in the step passes it and comes
 *  back, rather than stopping on it at once. */
static double step_to(double &setpoint, double &rate, double target, double max_rate,
                      double max_accel, double dt, bool soft_arrival) {
  if (!(dt > 0.0) || !is_finite(target)) {
    return setpoint;
  }
  const double d = target - setpoint;
  if (max_rate <= 0.0 && max_accel <= 0.0) {
    setpoint = target;
    rate = 0.0;
    return setpoint;
  }
  if (max_accel <= 0.0) {
    // A pure rate limit: the whole of the way when it fits in the step.
    const double most = max_rate * dt;
    const double step = clamp(d, -most, most);
    rate = step / dt;
    setpoint += step;
    return setpoint;
  }
  // The fastest rate this step may end at and still stop at the target:
  // the setpoint moves by the mean of the old and new rates (midpoint), and
  // what is left after that must be the new rate's stopping distance,
  // v^2 / 2a -- the positive root of v^2 / 2a + v dt / 2 = Dist - Rate dt / 2.
  // Planned this way the rate reaches 0 as the setpoint reaches the
  // target (a plan from the distance alone lands a step late, still
  // moving, and the stop then breaks the acceleration limit).
  const double sign = d >= 0.0 ? 1.0 : -1.0;
  const double dist = abs(d);
  const double left = dist - 0.5 * rate * sign * dt;
  const double half = 0.5 * max_accel * dt;
  double want = -half + sqrt(half * half + 2.0 * max_accel * max(0.0, left));
  if (max_rate > 0.0) {
    want = min(want, max_rate);
  }
  want *= sign;
  const double d_rate = max_accel * dt;
  const double new_rate = clamp(want, rate - d_rate, rate + d_rate);
  double step = 0.5 * (rate + new_rate) * dt;
  // Planned from rest it arrives all but stopped; arriving faster (a
  // target that stopped short of it, moving), a soft arrival passes it at
  // the acceleration limit instead.
  const bool lands = !soft_arrival || abs(rate) <= d_rate;
  rate = new_rate;
  if (lands && ((sign > 0.0 && step >= d) || (sign < 0.0 && step <= d))) {
    step = d; // the last step lands on the target
    rate = 0.0;
  }
  setpoint += step;
  if (abs(target - setpoint) < 1e-12) {
    setpoint = target;
    rate = 0.0;
  }
  return setpoint;
}

double step_toward(double &setpoint, double &rate, double target, double max_rate, double max_accel,
                   double dt) {
  return step_to(setpoint, rate, target, max_rate, max_accel, dt,
                 /* soft_arrival= */ false);
}

double step_toward_moving(double &setpoint, double &rate, double target, double target_rate,
                          double max_rate, double max_accel, double dt) {
  if (target_rate == 0.0) {
    return step_to(setpoint, rate, target, max_rate, max_accel, dt,
                   /* soft_arrival= */ true);
  }
  if (!(dt > 0.0) || !is_finite(target) || !is_finite(target_rate)) {
    return setpoint;
  }
  const double ahead = target + target_rate * dt;
  if (max_rate > 0.0 && abs(target_rate) >= max_rate) {
    return step_to(setpoint, rate, ahead, max_rate, max_accel, dt,
                   /* soft_arrival= */ true);
  }
  if (max_rate <= 0.0 && max_accel <= 0.0) {
    setpoint = ahead;
    rate = target_rate;
    return setpoint;
  }
  // In the target's frame the target stands still: close the gap as to a
  // fixed one, then move with it. The target's own rate leaves the rest of
  // max_rate for closing; its acceleration is nil within a step.
  double gap = setpoint - target;
  double closing = rate - target_rate;
  step_to(gap, closing, 0.0, max_rate > 0.0 ? max_rate - abs(target_rate) : 0.0, max_accel, dt,
          /* soft_arrival= */ true);
  setpoint = ahead + gap;
  rate = target_rate + closing;
  return setpoint;
}

void Follower::reset(double value) {
  setpoint = value;
  rate = 0.0;
  points_.clear();
  const CommandInterval was = cadence_;
  cadence_ = CommandInterval();
  cadence_.delay_intervals = was.delay_intervals;
  cadence_.jitter_margin = was.jitter_margin;
}

void CommandInterval::note(double gap) {
  if (!(gap > 0.0) || gap > kMaxInterpolationGapSeconds) {
    return;
  }
  if (interval <= 0.0) {
    interval = gap;
    jitter = kFirstJitterShare * gap;
    return;
  }
  const double off = abs(gap - interval);
  jitter += (off > jitter ? kJitterRiseSmoothing : kJitterFallSmoothing) * (off - jitter);
  interval += kIntervalSmoothing * (gap - interval);
}

double CommandInterval::delay() const {
  if (interval <= 0.0) {
    return 0.0;
  }
  const double intervals = max(0.0, delay_intervals);
  const double margin = max(0.0, jitter_margin);
  return min(intervals * interval + margin * jitter, kMaxInterpolationGapSeconds);
}

void CommandInterval::advance(double dt) {
  const double want = delay();
  if (!slewing_) {
    if (want > 0.0) {
      slewed_ = want;
      slewing_ = true;
    }
  } else if (dt > 0.0) {
    slewed_ += clamp(want - slewed_, -kDelayFallRate * dt, kDelayRiseRate * dt);
  }
}

double Follower::delay() const { return cadence_.slewed_delay(); }

double Follower::target_at(double now, double *out_rate) const {
  if (out_rate) {
    *out_rate = 0.0;
  }
  if (count(points_) == 0) {
    return setpoint;
  }
  const double at = now - delay();
  if (at <= points_[0].time) {
    return points_[0].value;
  }
  for (int i = 1; i < count(points_); ++i) {
    const Point &a = points_[i - 1];
    const Point &b = points_[i];
    if (at <= b.time) {
      const double slope = (b.value - a.value) / (b.time - a.time);
      if (out_rate) {
        *out_rate = slope;
      }
      return a.value + slope * (at - a.time);
    }
  }
  return points_.back().value;
}

void Follower::command(double new_target, double now) {
  if (count(points_) > 0) {
    const double gap = now - points_.back().time;
    if (gap <= 0.0) {
      points_.back().value = new_target; // the same instant: the later command wins
      return;
    }
    if (gap > kMaxInterpolationGapSeconds) {
      // After a silence: a new line, from where the target stands, to
      // the command; not one drawn back across the silence.
      const double here = target_at(now);
      points_.clear();
      points_.push_back({now - 1e-9, here});
    } else {
      cadence_.note(gap);
    }
  }
  // The points the target has passed go, but for the one it is leaving
  // and a delay's worth more (the delay grows as the interval does);
  // within the inline storage, so the physics thread never allocates.
  const double at = now - 2.0 * delay();
  while (count(points_) > 1 && points_[1].time <= at) {
    points_.drop_front();
  }
  if (count(points_) >= 16) {
    points_.drop_front(points_.size() - 15);
  }
  points_.push_back({now, new_target});
}

double Follower::step(double now, double dt, double max_rate, double max_accel) {
  if (count(points_) == 0) {
    return setpoint;
  }
  // The delay slewed toward the commands' (the first one taken outright).
  cadence_.advance(dt);
  double target_rate = 0.0;
  const double target = target_at(now, &target_rate);
  return step_toward_moving(setpoint, rate, target, target_rate, max_rate, max_accel, dt);
}
} // namespace rammp::motion
