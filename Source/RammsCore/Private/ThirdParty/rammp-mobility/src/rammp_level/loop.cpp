#include "rammp_level/loop.hpp"

namespace rammp::level {
namespace {
/** The share of the gap a low-pass closes in dt: all of it with no
 *  time constant. (The curb's form.) */
Real loop_filter_share(Real dt, Real seconds) {
  return seconds > 0.0 ? clamp(dt / seconds, 0.0, 1.0) : 1.0;
}

/** A timer has run its time. The hair is for a time counted up in
 *  ticks: ten ticks of 0.1 s do not quite add up to 1. */
bool loop_timer_has_run(Real seconds, Real needed) { return seconds >= needed - kRounding; }

/** A straight line from (X0, Y0) to (X1, Y1), held at its ends; the
 *  step at X0 when the ends are not in order. */
Real loop_ramp(Real x, Real x0, Real y0, Real x1, Real y1) {
  if (x <= x0) {
    return y0;
  }
  if (x >= x1 || x1 <= x0) {
    return y1;
  }
  return y0 + (y1 - y0) * (x - x0) / (x1 - x0);
}

/** The speed scale's floor. A floor of 0 would let the assist stop
 *  the rider, which it must never do, so a tuning of 0 or less still
 *  leaves a crawl. */
Real loop_speed_floor(const Tuning &tuning) { return clamp(tuning.min_speed_scale, 0.01, 1.0); }

/** How much of a leg's move from offset From to offset To (cm) counts
 *  against its rate when the correction plane is slewed: all of it for
 *  a leg the robot stands on; for a lifted leg, only what takes it up
 *  (positive retracts) between the two ends held inside its travel. */
Real loop_counted_move(const LegReach &leg, Real from, Real to) {
  if (leg.support) {
    return abs(to - from);
  }
  const Real low = min(0.0, leg.min_z - leg.base_z);
  const Real high = max(0.0, leg.max_z - leg.base_z);
  return max(0.0, clamp(to, low, high) - clamp(from, low, high));
}
} // namespace

Vec2 AttitudeFilter::tick(const Vec2 &measured_deg, Real dt, Real seconds) {
  if (!seeded_) {
    // The first reading is taken whole, whatever dt is: a filter that
    // started from zero would report a level base that is not.
    value_ = measured_deg;
    seeded_ = true;
    return value_;
  }
  if (dt <= 0.0) {
    return value_;
  }
  value_ += (measured_deg - value_) * loop_filter_share(dt, seconds);
  return value_;
}

Vec2 TerrainEstimate::tick(const Vec2 &attitude_deg, const Vec2 &measured_correction_deg, Real dt,
                           Real seconds) {
  // The base reads A with the achieved correction taken out of it, so
  // the ground is A with that correction put back.
  return filter_.tick(attitude_deg + measured_correction_deg, dt, seconds);
}

Vec2 GroundGate::tick(const Vec2 &raw_ground_deg, Real speed_cm_s, Real turn_deg_per_cm,
                      Real explained_deg, Real dt, Real yaw_rate_deg_per_sec) {
  if (!seeded_) {
    seed(raw_ground_deg);
  }
  if (dt <= 0.0) {
    return value_;
  }
  // How hard the base is being braked or driven off: how its speed changes
  // over kSpeedChangeSeconds. (None on the first: there is no tick before it.)
  const Real speed = abs(speed_cm_s);
  const Real change = loop_filter_share(dt, kSpeedChangeSeconds);
  const Real smooth = has_speed_ ? last_speed_cm_s_ + (speed - last_speed_cm_s_) * change : speed;
  const Real accel = has_speed_ ? abs(smooth - last_speed_cm_s_) / dt : 0.0;
  last_speed_cm_s_ = smooth;
  has_speed_ = true;
  const Real start = max(0.0, tuning.body_accel_start_cm_s2);
  const Real full = max(start, tuning.body_accel_full_cm_s2);
  const Real believed =
      accel <= start ? 1.0 : (accel >= full ? 0.0 : (full - accel) / (full - start));
  // Down at once, up again only as the body settles.
  const Real trust_before = trust_;
  trust_ = believed < trust_ ? believed
                             : min(believed, trust_ + (tuning.body_settle_seconds > 0.0
                                                           ? dt / tuning.body_settle_seconds
                                                           : 1.0));
  // A speed is the distance between two readings over the time between
  // them: it says how the base moved BETWEEN them, and a braking that
  // began late in that time hardly shows in it. So the tick before the
  // one that shows the braking has already read some of the body's
  // pitch, and followed it as ground: as much of that last step -- of what
  // was followed over kSpeedChangeSeconds, the time the braking takes to
  // show -- as the trust now lost says was not the ground's is taken back.
  if (trust_ < trust_before && trust_before > 0.0) {
    const Vec2 back = last_step_ * ((trust_before - trust_) / trust_before);
    value_ -= back;
    last_step_ -= back;
  }

  if (tuning.break_deg <= 0.0) {
    allowance_ = 0.0;
    value_ = raw_ground_deg;
    last_step_ = Vec2{};
    return value_;
  }
  // (While the base is being braked or driven off hard its attitude says
  // nothing of the ground, slowly or otherwise: the settling allowance
  // is given up with the travel's. What the baselines did is known.)
  // (Turning on a slope: the slope as it is believed, swung by the angle
  // turned. A turn on level ground swings nothing.)
  const Real yaw_rad_per_sec =
      is_finite(yaw_rate_deg_per_sec) ? deg_to_rad(abs(yaw_rate_deg_per_sec)) : 0.0;
  allowance_ = trust_ * (max(0.0, tuning.settle_deg_per_sec) + max(0.0, turn_deg_per_cm) * speed +
                         length(value_) * yaw_rad_per_sec) +
               max(0.0, explained_deg) / dt;
  Vec2 step = raw_ground_deg - value_;
  const Real size = length(step);
  const Real most = allowance_ * dt;
  if (size > most) {
    step *= most / size;
  }
  value_ += step;
  // (What the baselines turned the stance by is known, whatever the
  // base is doing: that part of a step is never taken back.)
  const Real explained = max(0.0, explained_deg);
  const Real taken = length(step);
  last_step_ = last_step_ * (1.0 - change) +
               (taken > explained ? step * ((taken - explained) / taken) : Vec2{});
  return value_;
}

/**
 * wanted_tilt_goal with the reach share given rather than found: the part of
 * the rule that is this file's own, so the rule can be checked at any
 * share without building a robot whose legs give exactly that share.
 */
Vec2 wanted_tilt_goal_for_share(const Vec2 &ground_deg, Real share, const Tuning &tuning) {
  const Vec2 whole = ground_deg - tuning.level_reference_deg;
  const Vec2 got = clamp_axes(whole, tuning.max_correction_deg) * clamp(share, 0.0, 1.0);
  return tuning.level_reference_deg + clamp_total(whole - got, tuning.max_tilt_deg);
}

Vec2 wanted_tilt_goal(const Vec2 &ground_deg, std::span<const LegReach> legs,
                      std::span<const ClearancePoint> points, const Tuning &tuning) {
  // The limits are pulled in by the soft zone, so that resting on the
  // goal the correction sits short of the margin.
  return wanted_tilt_goal_with_limit(ground_deg, legs, points, tuning).goal_deg;
}

TiltGoal wanted_tilt_goal_with_limit(const Vec2 &ground_deg, std::span<const LegReach> legs,
                                     std::span<const ClearancePoint> points, const Tuning &tuning) {
  const Vec2 whole = ground_deg - tuning.level_reference_deg;
  const LegRoom reach = allocate_reach(legs, points, whole, tuning, tuning.soft_zone_cm);
  TiltGoal out;
  out.goal_deg = wanted_tilt_goal_for_share(ground_deg, reach.share, tuning);
  // What the legs leave of it, and why: their own limits first; with
  // those out of the way, an axis held at the most it may correct.
  const Vec2 clamped = clamp_axes(whole, tuning.max_correction_deg);
  out.short_deg = length(whole - clamped * clamp(reach.share, 0.0, 1.0));
  if (reach.share < 1.0) {
    out.limit = reach.limit;
  } else if (!nearly_zero(whole - clamped, kRounding)) {
    out.limit = ReachLimit::AXIS_LIMIT;
  }
  return out;
}

Vec2 TiltTarget::tick(const Vec2 &goal_deg, Real dt, Real max_rate_deg_per_sec,
                      Real max_accel_deg_per_sec2) {
  if (dt <= 0.0) {
    return wanted_;
  }
  const bool rate_limit = max_rate_deg_per_sec > 0.0;
  const bool accel_limit = max_accel_deg_per_sec2 > 0.0;
  if (!rate_limit && !accel_limit) {
    wanted_ = goal_deg;
    rate_ = Vec2{};
    return wanted_;
  }

  const Vec2 to_goal = goal_deg - wanted_;
  const Real distance = length(to_goal);
  const Real max_rate_change = accel_limit ? max_accel_deg_per_sec2 * dt : 0.0;

  // There, and slow enough to stop within this tick: stop on the goal
  // exactly, so a goal that stands still is reached and not crept up on.
  if (distance <= kRounding && (!accel_limit || length(rate_) <= max_rate_change)) {
    wanted_ = goal_deg;
    rate_ = Vec2{};
    return wanted_;
  }

  // The most speed that can still stop on the goal in whole ticks. The
  // continuous sqrt(2 a d) would be a tick too late, and overshoot.
  Real speed = 0.0;
  if (distance > 0.0) {
    speed = accel_limit ? sqrt(square(max_rate_change) + 2.0 * max_accel_deg_per_sec2 * distance) -
                              max_rate_change
                        : distance / dt;
    if (rate_limit) {
      speed = min(speed, max_rate_deg_per_sec);
    }
  }
  const Vec2 wanted_rate = distance > 0.0 ? to_goal * (speed / distance) : Vec2{};

  if (accel_limit) {
    Vec2 change = wanted_rate - rate_;
    const Real change_size = length(change);
    if (change_size > max_rate_change) {
      change *= max_rate_change / change_size;
    }
    rate_ += change;
  } else {
    rate_ = wanted_rate;
  }
  if (rate_limit) {
    const Real rate_size = length(rate_);
    if (rate_size > max_rate_deg_per_sec) {
      rate_ *= max_rate_deg_per_sec / rate_size;
    }
  }
  wanted_ += rate_ * dt;
  return wanted_;
}

Vec2 TiltTarget::brake(Real dt, Real max_accel_deg_per_sec2) {
  if (dt <= 0.0) {
    return wanted_;
  }
  const Real speed = length(rate_);
  const Real slower = max_accel_deg_per_sec2 > 0.0 ? speed - max_accel_deg_per_sec2 * dt : 0.0;
  if (slower <= 0.0 || speed <= 0.0) {
    rate_ = Vec2{};
    return wanted_;
  }
  rate_ *= slower / speed;
  wanted_ += rate_ * dt;
  return wanted_;
}

Vec2 LevelLoop::tick(const Vec2 &attitude_deg, const Vec2 &wanted_deg, const Vec2 &ground_deg,
                     Real dt, bool integrate, bool saturated, const Tuning &tuning,
                     Real trim_deadband_deg) {
  if (dt <= 0.0) {
    return correction_;
  }
  const Vec2 error(deadband(attitude_deg.x() - wanted_deg.x(), tuning.deadband_deg),
                   deadband(attitude_deg.y() - wanted_deg.y(), tuning.deadband_deg));
  if (integrate) {
    // The integral's own band, where one is given: never wider than
    // the loop's.
    const Real trim_band = trim_deadband_deg >= 0.0
                               ? min(trim_deadband_deg, max(0.0, tuning.deadband_deg))
                               : tuning.deadband_deg;
    const Vec2 trimmed(deadband(attitude_deg.x() - wanted_deg.x(), trim_band),
                       deadband(attitude_deg.y() - wanted_deg.y(), trim_band));
    const Vec2 step = trimmed * (tuning.integral_gain * dt);
    // Against a limit the integral may only come back: a step with the
    // sign of the last correction would wind it further into a plane
    // the legs cannot give, to be unwound later as an overshoot. The
    // legs' reach holds both axes; an axis' own limit holds that axis
    // (a capped roll must not stop the pitch being trimmed).
    const bool held_x =
        saturated || abs(correction_.x()) >= max(0.0, tuning.max_correction_deg.x());
    const bool held_y =
        saturated || abs(correction_.y()) >= max(0.0, tuning.max_correction_deg.y());
    if (!held_x || step.x() * correction_.x() < 0.0) {
      integral_[0] += step.x();
    }
    if (!held_y || step.y() * correction_.y() < 0.0) {
      integral_[1] += step.y();
    }
  }
  const Real integral_max = max(0.0, tuning.integral_max_deg);
  integral_[0] = clamp(integral_.x(), -integral_max, integral_max);
  integral_[1] = clamp(integral_.y(), -integral_max, integral_max);

  others_ = (ground_deg - wanted_deg) * tuning.feed_forward_gain + error * tuning.proportional_gain;
  correction_ = others_ + integral_;
  return correction_;
}

void LevelLoop::back_calculate(const Vec2 &asked_deg, const Vec2 &achieved_deg,
                               const Tuning &tuning) {
  // Towards zero by what was cut, and no further: beyond its own size
  // the cut was of something the integral did not ask for.
  const auto give_up = [](Real held, Real cut) {
    if (held > 0.0) {
      return clamp(held - cut, 0.0, held);
    }
    if (held < 0.0) {
      return clamp(held - cut, held, 0.0);
    }
    return 0.0;
  };
  const Real integral_max = max(0.0, tuning.integral_max_deg);
  integral_[0] =
      clamp(give_up(integral_.x(), asked_deg.x() - achieved_deg.x()), -integral_max, integral_max);
  integral_[1] =
      clamp(give_up(integral_.y(), asked_deg.y() - achieved_deg.y()), -integral_max, integral_max);
  correction_ = others_ + integral_;
}

void LevelLoop::start_from(const Vec2 &correction_deg, const Vec2 &wanted_deg,
                           const Vec2 &ground_deg, const Tuning &tuning) {
  // The feed-forward will ask for its own share of the correction on the
  // next tick, so the integral holds only the rest. Holding all of it
  // would apply the plane twice at a feed-forward gain of 1.
  const Real integral_max = max(0.0, tuning.integral_max_deg);
  others_ = (ground_deg - wanted_deg) * tuning.feed_forward_gain;
  integral_ = correction_deg - others_;
  integral_[0] = clamp(integral_.x(), -integral_max, integral_max);
  integral_[1] = clamp(integral_.y(), -integral_max, integral_max);
  correction_ = others_ + integral_;
}

Vec2 slew_correction(std::span<const LegReach> legs, const Vec2 &from_deg, const Vec2 &to_deg,
                     Real dt, Real max_rate_deg_per_sec, const Tuning &tuning, Real &out_rate_use,
                     bool &out_limited, std::span<const Real> above_cm) {
  out_rate_use = 0.0;
  out_limited = false;
  if (dt <= 0.0) {
    return from_deg;
  }

  // 1. The plane's own rate.
  Vec2 step = to_deg - from_deg;
  if (max_rate_deg_per_sec > 0.0) {
    const Real max_step = max_rate_deg_per_sec * dt;
    const Real step_size = length(step);
    if (step_size > max_step) {
      step *= max_step / step_size;
      out_limited = true;
    }
  }
  if ((step == Vec2{}) || count(legs) == 0) {
    return from_deg + step;
  }

  LegValues before;
  LegValues after;
  rigid_offsets(legs, from_deg, before);
  rigid_offsets(legs, from_deg + step, after);
  if (count(before) != count(legs) || count(after) != count(legs)) {
    return from_deg + step;
  }

  // 2. The busiest leg's share of its own rate. Measured before the cut,
  // so that what is reported says how much faster the loop asks than
  // the legs can give. Every cut scales the whole step: the plane stays
  // rigid.
  // A lifted leg counts only for what brings it UP, within its travel:
  // let down, or resting on its stop, it is no reason to hold the legs
  // that carry the robot back (the header says why).
  for (int i = 0; i < count(legs); ++i) {
    if (legs[i].max_rate_cm_s > 0.0) {
      // (A lifted leg that stands above where the plane has it is
      // brought up only from where it stands.)
      const Real above = !legs[i].support && has(above_cm, i) ? max(0.0, above_cm[i]) : 0.0;
      out_rate_use = max(out_rate_use, loop_counted_move(legs[i], before[i] + above, after[i]) /
                                           (dt * legs[i].max_rate_cm_s));
    }
  }
  // (A fraction of 0 or less would stop the plane for good; it is read
  // as "no leg-rate cut".)
  if (tuning.leg_rate_fraction > 0.0 && out_rate_use > tuning.leg_rate_fraction) {
    step *= tuning.leg_rate_fraction / out_rate_use;
    out_limited = true;
    rigid_offsets(legs, from_deg + step, after);
    if (count(after) != count(legs)) {
      return from_deg + step;
    }
  }

  // 3. The soft zone: a support leg nearing a limit slows the plane down
  // to a tenth at the limit itself, so it is met gently. Only motion
  // towards the limit is slowed; coming away is free. Not reported as a
  // rate limit (the header says why).
  if (tuning.soft_zone_cm > 0.0) {
    Real least = 1.0;
    for (int i = 0; i < count(legs); ++i) {
      const LegReach &leg = legs[i];
      if (!leg.support) {
        continue;
      }
      const Real move = after[i] - before[i];
      Real room = 0.0;
      if (move > kRounding) {
        room = max(0.0, leg.max_z - tuning.leg_range_margin_cm - leg.base_z) - before[i];
      } else if (move < -kRounding) {
        room = before[i] - min(0.0, leg.min_z + tuning.leg_range_margin_cm - leg.base_z);
      } else {
        continue;
      }
      room = max(0.0, room);
      if (room < tuning.soft_zone_cm) {
        least = min(least, kSoftZoneFloor + (1.0 - kSoftZoneFloor) * room / tuning.soft_zone_cm);
      }
    }
    if (least < 1.0) {
      step *= least;
    }
  }
  return from_deg + step;
}

Real SeatTrim::tick(Real share_deg, Real answer_deg, bool cover_error, Real low_deg, Real high_deg,
                    Real dt, const Tuning &tuning) {
  if (dt <= 0.0) {
    return trim_;
  }
  // A base nose up of where it is wanted is answered nose down at the seat.
  const Real max_trim = max(0.0, tuning.seat_trim_max_deg);
  const Real low = max(-max_trim, min(0.0, low_deg));
  const Real high = min(max_trim, max(0.0, high_deg));
  const Real cover_deg = cover_error ? -deadband(answer_deg, kSeatTrimDeadbandDeg) : 0.0;
  const Real target = clamp(share_deg + cover_deg, low, high);
  const Real max_step = max(0.0, tuning.seat_trim_rate_deg_per_sec) * dt;
  behind_ = abs(target - trim_) > max_step + 1.0e-12;
  trim_ += clamp(target - trim_, -max_step, max_step);
  return trim_;
}

Real plane_rate_deg_per_sec(std::span<const LegReach> legs, const Vec2 &dir_deg,
                            const Tuning &tuning) {
  const Real size = length(dir_deg);
  if (size <= 1.0e-12) {
    return 0.0;
  }
  // Each leg's cm for a degree of plane along the direction.
  LegValues per_degree;
  rigid_offsets(legs, dir_deg / size, per_degree);
  bool any_stands = false;
  for (const LegReach &leg : legs) {
    any_stands = any_stands || leg.support;
  }
  // The busiest counting leg's seconds per degree at its whole rate.
  Real seconds_per_degree = 0.0;
  for (int index = 0; index < count(legs) && index < count(per_degree); ++index) {
    if ((legs[index].support || !any_stands) && legs[index].max_rate_cm_s > 0.0) {
      seconds_per_degree =
          max(seconds_per_degree, abs(per_degree[index]) / legs[index].max_rate_cm_s);
    }
  }
  Real rate = tuning.leg_rate_fraction > 0.0 && seconds_per_degree > 0.0
                  ? tuning.leg_rate_fraction / seconds_per_degree
                  : 0.0;
  if (tuning.max_correction_rate_deg_per_sec > 0.0) {
    rate = rate > 0.0 ? min(rate, tuning.max_correction_rate_deg_per_sec)
                      : tuning.max_correction_rate_deg_per_sec;
  }
  return rate;
}

Real SpeedScale::tick(const SpeedCapInputs &in, Real dt, const Tuning &tuning) {
  if (dt <= 0.0) {
    return out_;
  }
  const Real floor = loop_speed_floor(tuning);

  // The scale as the drive has had time to answer it, and from that the
  // speed the rider's stick is asking for: the speed there is, over the
  // share of it the drive is being let have.
  driven_ += (out_ - driven_) * loop_filter_share(dt, cap.drive_lag_seconds);
  const Real speed = is_finite(in.speed_cm_s) ? abs(in.speed_cm_s) : 0.0;
  const bool ask_known = is_finite(in.asked_speed_cm_s) && in.asked_speed_cm_s >= 0.0;
  if (ask_known) {
    // The drive says what its stick asks.
    free_speed_ = in.asked_speed_cm_s >= cap.min_speed_cm_s ? in.asked_speed_cm_s : 0.0;
    // A stick that has just asked for another speed: the drive will
    // overshoot it as it arrives, and that is not a robot running away.
    const Real stick_accel =
        has_free_speed_ ? abs(in.asked_speed_cm_s - last_free_speed_cm_s_) / dt : 0.0;
    last_free_speed_cm_s_ = in.asked_speed_cm_s;
    has_free_speed_ = true;
    since_stick_seconds_ =
        stick_accel > max(0.0, cap.unsteady_ask_cm_s2) ? 0.0 : since_stick_seconds_ + dt;
  } else if (speed >= cap.min_speed_cm_s) {
    const Real asked = speed / max(driven_, floor);
    // (The first of it whole: a robot already under way when the cap
    // starts is not let run on while a filter finds its speed.)
    free_speed_ = free_speed_ > 0.0
                      ? free_speed_ + (asked - free_speed_) *
                                          loop_filter_share(dt, cap.free_speed_filter_seconds)
                      : asked;
  } else {
    free_speed_ = 0.0;
  }

  // How steadily the drive is being asked -- by its stick, and by this
  // scale as the last tick left it -- and how steadily the robot is
  // moving (a drive still bringing it up to what was asked a while ago
  // is pitching it too). Down at once, up again only once both have
  // been steady for a while.
  const Real asked_now = out_ * free_speed_;
  const Real ask_accel = has_asked_ ? abs(asked_now - last_asked_cm_s_) / dt : 0.0;
  const Real smooth = has_asked_ ? last_speed_cm_s_ + (speed - last_speed_cm_s_) *
                                                          loop_filter_share(dt, kSpeedChangeSeconds)
                                 : speed;
  const Real speed_accel = has_asked_ ? abs(smooth - last_speed_cm_s_) / dt : 0.0;
  last_asked_cm_s_ = asked_now;
  last_speed_cm_s_ = smooth;
  has_asked_ = true;
  const Real believed = min(
      loop_ramp(ask_accel, max(0.0, cap.steady_ask_cm_s2), 1.0, cap.unsteady_ask_cm_s2, 0.0),
      loop_ramp(speed_accel, max(0.0, cap.steady_speed_cm_s2), 1.0, cap.unsteady_speed_cm_s2, 0.0));
  steady_ =
      believed < steady_
          ? believed
          : min(believed,
                steady_ + (cap.steady_settle_seconds > 0.0 ? dt / cap.steady_settle_seconds : 1.0));

  // How fast the ground is turning under the robot, and how fast it may.
  // Less what the chassis' own turning about the vertical swings the
  // slope by in its frame: no break in the ground, and nothing that
  // going slower helps. Taken up only as far as the drive is being
  // asked steadily (the pitch of a drive changing speed is in the
  // estimate too); what was last read stands meanwhile.
  Vec2 rate = in.ground_rate_known && is_finite(in.ground_rate_deg_per_sec.x()) &&
                      is_finite(in.ground_rate_deg_per_sec.y())
                  ? in.ground_rate_deg_per_sec
                  : Vec2{};
  const Real rate_size = length(rate);
  const Real yaw_rad_per_sec =
      is_finite(in.yaw_rate_deg_per_sec) ? deg_to_rad(abs(in.yaw_rate_deg_per_sec)) : 0.0;
  const Real swung = (is_finite(in.slope_deg) ? max(0.0, in.slope_deg) : 0.0) * yaw_rad_per_sec;
  rate = rate_size > swung ? rate * ((rate_size - swung) / rate_size) : Vec2{};
  turn_ += (rate - turn_) * (loop_filter_share(dt, cap.turn_filter_seconds) *
                             (in.ground_rate_known ? steady_ : 1.0));
  follow_ = max(0.0, cap.follow_max_deg_per_sec);
  if (in.legs_deg_per_sec > 0.0) {
    follow_ = min(follow_, max(0.0, cap.follow_share) * in.legs_deg_per_sec);
  }

  // The error, as the backstop; past reach, the floor outright.
  Real target = in.past_reach || in.carried_bears
                    ? floor
                    : loop_ramp(in.error_deg, tuning.speed_cap_error_deg, 1.0,
                                tuning.speed_cap_error_full_deg, floor);

  // The ground turning now faster than the legs can follow: the speed is
  // what turns it, so the scale that would turn it at their rate.
  // (No threshold: at just their rate the scale holds where it is, and
  // under it the term is over 1 and binds nothing.)
  const Real turning = length(turn_);
  if (follow_ > 0.0 && turning > kRounding) {
    target = min(target, driven_ * follow_ / turning);
  }

  // The first sign of a break: the same turning where it shows first,
  // kept as a turn per cm travelled until the break is past the legs.
  {
    Vec2 seen = in.seen_rate_known && is_finite(in.seen_rate_deg_per_sec.x()) &&
                        is_finite(in.seen_rate_deg_per_sec.y())
                    ? in.seen_rate_deg_per_sec
                    : Vec2{};
    const Real seen_size = max(0.0, length(seen) - swung);
    // (Read as it comes for a moment after the first sign; otherwise
    // only as far as the drive is being asked steadily.)
    const bool open = held_turn_per_cm_ > 0.0 && since_held_seconds_ < cap.early_open_seconds;
    early_ += (seen_size - early_) * (loop_filter_share(dt, cap.early_filter_seconds) *
                                      (in.seen_rate_known && !open ? steady_ : 1.0));
    since_held_cm_ += speed * dt;
    since_held_seconds_ += dt;
    if (cap.early_held_spans > 0.0 && follow_ > 0.0 && speed >= cap.min_speed_cm_s &&
        early_ > max(0.0, cap.early_start_share) * follow_) {
      if (held_turn_per_cm_ <= 0.0 && steady_ >= 1.0 - kRounding) {
        // The first sign.
        held_turn_per_cm_ = early_ / speed;
        since_held_cm_ = 0.0;
        since_held_seconds_ = 0.0;
      } else if (open) {
        held_turn_per_cm_ = max(held_turn_per_cm_, early_ / speed);
      }
    }
    if (in.max_turn_deg_per_cm > 0.0) {
      held_turn_per_cm_ = min(held_turn_per_cm_, in.max_turn_deg_per_cm);
    }
    if (cap.early_held_spans <= 0.0 || in.span_cm <= 0.0 ||
        since_held_cm_ > cap.early_held_spans * in.span_cm) {
      held_turn_per_cm_ = 0.0;
    }
    if (held_turn_per_cm_ > 0.0 && follow_ > 0.0 && free_speed_ > 0.0) {
      target = min(target, max(clamp(cap.early_min_scale, 0.0, 1.0),
                               follow_ / (held_turn_per_cm_ * free_speed_)));
    }
  }
  // A speed to keep under (a three-point robot still carrying roll).
  if (in.hold_speed_cm_s > 0.0 && free_speed_ > in.hold_speed_cm_s) {
    target = min(target, in.hold_speed_cm_s / free_speed_);
  }

  // The slope the robot is levelled on will end, and the ground then
  // comes back by all of it inside one span's travel: no faster than
  // that can be followed.
  // (The slope as it was when it began to end, until the robot is well
  // past where it did: half way through a break the slope left is half,
  // and so is the way left to lose it in.)
  const Real slope = is_finite(in.slope_deg) ? max(0.0, in.slope_deg) : 0.0;
  since_steepest_cm_ += speed * dt;
  if (slope >= steepest_ || speed < cap.min_speed_cm_s || in.span_cm <= 0.0 ||
      since_steepest_cm_ > cap.slope_held_spans * in.span_cm) {
    steepest_ = slope;
    since_steepest_cm_ = 0.0;
  }
  exit_speed_ = 0.0;
  if (cap.slope_end && follow_ > 0.0 && steepest_ > 0.0 && in.span_cm > 0.0) {
    exit_speed_ = follow_ * in.span_cm / steepest_;
    if (free_speed_ > exit_speed_) {
      target = min(target, exit_speed_ / free_speed_);
    }
  }
  target = clamp(target, floor, 1.0);
  // It slows, it never stops: the drive is a speed loop, and asked for
  // much less than the speed there is it brakes through what was asked.
  // Never asked for more than a little under the speed the robot has,
  // it is led down, and arrives.
  if (free_speed_ > 0.0 && cap.lead_cm_s > 0.0) {
    target =
        max(target, min(1.0, (speed * (1.0 - clamp(cap.lead_share, 0.0, 1.0)) - cap.lead_cm_s) /
                                 free_speed_));
  }

  if (target < scale_) {
    // Down no faster than brakes the robot as hard as the ground's
    // estimate still believes the base's attitude through; and the
    // last of the way gently.
    Real fall = max(0.0, cap.fall_per_sec);
    if (cap.brake_cm_s2 > 0.0 && free_speed_ > 0.0) {
      fall = min(fall, cap.brake_cm_s2 / free_speed_);
    }
    if (cap.fall_seconds > 0.0) {
      fall = min(fall, (scale_ - target) / cap.fall_seconds);
    }
    scale_ = max(target, scale_ - fall * dt);
  } else {
    scale_ = min(target, scale_ + max(0.0, tuning.speed_scale_rise_per_sec) * dt);
  }
  // A speed to keep under that the robot has not yet reached is kept
  // under at once: that brakes nothing, it only does not let the drive
  // run up past it while the scale comes down at its own pace.
  if (in.hold_speed_cm_s > 0.0 && free_speed_ > in.hold_speed_cm_s &&
      speed <= 1.1 * in.hold_speed_cm_s) {
    scale_ = min(scale_, max(floor, in.hold_speed_cm_s / free_speed_));
  }
  // A robot running away past what its stick asks (gravity, down the far
  // side of a crest, with the drive's loop still holding the climb): the
  // further past, the less is asked, at once and for as long as it is
  // past and no longer. That is the drive's own loop made stiffer while
  // it is being outrun; it fades as the speed comes back, so it brakes
  // the robot towards what was asked and never through it.
  out_ = scale_;
  // (Only where the drive says what is asked: a speed taken for the
  // speed asked cannot be over it.)
  // (And only past a band, once the stick's own ask has stood a while: a
  // start's overshoot and a speed that wanders are not a run-away.)
  const Real band =
      max(max(0.0, cap.overspeed_band_cm_s), max(0.0, cap.overspeed_band_share) * free_speed_);
  if (ask_known && free_speed_ > 0.0 && cap.overspeed_gain > 0.0 && speed > free_speed_ + band &&
      loop_timer_has_run(since_stick_seconds_, cap.overspeed_settle_seconds)) {
    out_ = max(floor, scale_ - cap.overspeed_gain * (speed - free_speed_ - band) / free_speed_);
  }
  return out_;
}

Real SpeedScale::relax(Real dt, const Tuning &tuning) {
  if (dt <= 0.0) {
    return out_;
  }
  // Nothing is being levelled: what the ground was doing is forgotten.
  driven_ += (out_ - driven_) * loop_filter_share(dt, cap.drive_lag_seconds);
  turn_ = Vec2{};
  exit_speed_ = 0.0;
  steepest_ = 0.0;
  since_steepest_cm_ = 0.0;
  has_asked_ = false;
  steady_ = 1.0;
  early_ = 0.0;
  held_turn_per_cm_ = 0.0;
  since_held_cm_ = 0.0;
  since_held_seconds_ = 0.0;
  has_free_speed_ = false;
  since_stick_seconds_ = 1.0e6;
  scale_ = min(1.0, scale_ + max(0.0, tuning.speed_scale_rise_per_sec) * dt);
  out_ = scale_;
  return out_;
}

Vec2 CarryLimit::tick(const CarryInputs &in, Real dt, const Tuning &law_tuning) {
  const Vec2 full(max(0.0, in.full_deg.x()), max(0.0, in.full_deg.y()));
  if (dt <= 0.0 && seeded_) {
    return limit_.get();
  }
  // The speed the rules go by: up at once, down only as the robot slows.
  const Real now = is_finite(in.speed_cm_s) ? abs(in.speed_cm_s) : 0.0;
  speed_ = has_speed_ ? speed_ + (now - speed_) * loop_filter_share(dt, tuning.speed_filter_seconds)
                      : now;
  has_speed_ = true;
  const Real v = max(now, speed_);

  Vec2 target = full;
  // No more than the legs can take back out while a break passes under
  // them.
  if (tuning.crest && v >= kQuietSpeedCmS && in.span_cm > 0.0) {
    // How long the break is under the legs once they have begun to
    // answer it: the robot slowed for it as the speed cap will.
    const Real lag = max(0.0, tuning.crest_lag_seconds);
    const Real brake = max(0.0, tuning.crest_brake_cm_s2);
    const Real floor = max(kQuietSpeedCmS, min(v, loop_speed_floor(law_tuning) * v));
    const Real left = max(0.0, in.span_cm - v * lag);
    Real seconds = 0.0;
    if (brake <= 0.0) {
      seconds = left / v;
    } else if ((v * v - floor * floor) / (2.0 * brake) >= left) {
      seconds = (v - sqrt(max(0.0, v * v - 2.0 * brake * left))) / brake;
    } else {
      seconds = (v - floor) / brake + (left - (v * v - floor * floor) / (2.0 * brake)) / floor;
    }
    seconds *= clamp(tuning.crest_share, 0.0, 1.0);
    if (in.legs_deg_per_sec.x() > 0.0) {
      target[0] = min(target.x(), in.legs_deg_per_sec.x() * seconds);
    }
    if (in.legs_deg_per_sec.y() > 0.0) {
      target[1] = min(target.y(), in.legs_deg_per_sec.y() * seconds);
    }
  }
  // A roll correction that stands the robot on three points: at a crawl
  // only, and only for a roll worth correcting.
  three_point_ = in.three_point && tuning.three_point;
  if (three_point_) {
    Real needed = is_finite(in.needed_deg.y()) ? abs(in.needed_deg.y()) : 0.0;
    // The ground's roll is read true only while no roll is carried: with
    // some carried, the rigid pairs of a three-point robot still bear
    // on both wheels for the first of it and hold the body back, the
    // legs' plane reads as more roll than the body has made, and the
    // rest is taken for ground (a roll "needed" that grows with the
    // correction, and never comes back under the let-go). So the
    // ground's roll as it last read with none carried is kept, and for
    // as long as the robot has not moved off that spot the roll needed
    // is counted from it. (Engaged or not: a roll let go by the one
    // reckoning and taken up again by the other would do so every
    // other tick.)
    const Real ground = in.ground_roll_deg;
    const bool ground_known = in.ground_roll_known && is_finite(ground);
    if (ground_known && is_finite(in.carried_deg.y()) &&
        abs(in.carried_deg.y()) <= tuning.roll_clear_deg) {
      free_ground_roll_ = ground;
      has_free_ground_ = true;
      moved_cm_ = 0.0;
    } else {
      moved_cm_ += (now >= kQuietSpeedCmS ? now : 0.0) * max(0.0, dt);
    }
    if (has_free_ground_ && moved_cm_ <= tuning.roll_spot_cm && ground_known &&
        is_finite(in.needed_deg.y())) {
      // (The reference's roll is the ground's as read now less what
      // reads as needed now.)
      needed = abs(free_ground_roll_ - (ground - in.needed_deg.y()));
    }
    roll_engaged_ = roll_engaged_ ? needed >= min(tuning.roll_let_go_deg, tuning.roll_engage_deg)
                                  : needed >= tuning.roll_engage_deg;
    // All of the roll or none of it, by the speed the robot is going
    // at: none from three_point_none_cm_s, all again from three_point_full_cm_s down, and between
    // the two whichever it was. Never a part of it for good: a robot
    // stopped with part of its roll out swings further than one with
    // all of it carried, and turns again as the rest comes back.
    // (The speed it is going at is the speed its stick asks, where the
    // drive can say: held to a walk while its roll is eased out, it
    // is still a robot going fast. The speed there is counts only
    // past a start's overshoot of what was asked.)
    const bool asked = is_finite(in.asked_speed_cm_s) && in.asked_speed_cm_s >= 0.0;
    const Real going =
        asked ? max(in.asked_speed_cm_s, v / (1.0 + max(0.0, tuning.three_point_overshoot))) : v;
    if (going >= max(tuning.three_point_none_cm_s, tuning.three_point_full_cm_s) &&
        going > tuning.three_point_full_cm_s) {
      roll_out_ = true;
    } else if (going <= tuning.three_point_full_cm_s) {
      roll_out_ = false;
    }
    target[1] = roll_engaged_ && !roll_out_ ? target.y() : 0.0;
  } else {
    roll_engaged_ = true;
    roll_out_ = false;
  }
  if (!seeded_) {
    // (From what is carried already, where that is more: walked down.)
    const Vec2 carried(is_finite(in.carried_deg.x()) ? min(full.x(), abs(in.carried_deg.x())) : 0.0,
                       is_finite(in.carried_deg.y()) ? min(full.y(), abs(in.carried_deg.y()))
                                                     : 0.0);
    limit_.reset(Vec2(max(target.x(), carried.x()), max(target.y(), carried.y())));
    seeded_ = true;
    was_roll_engaged_ = roll_engaged_;
    return limit_.get();
  }
  // Not back up while the base is being braked: it is on all its wheels,
  // and stays so until it moves steadily again.
  if (!in.may_rise) {
    target[0] = min(target.x(), max(0.0, limit_.get().x()));
    target[1] = min(target.y(), max(0.0, limit_.get().y()));
  }
  // Nor does the roll of a three-point robot come back while it is still
  // coming DOWN to what its stick asks, however gently: only once it is
  // at the speed asked. (All the way down: a robot being stopped from a
  // speed at which part of the roll was out gets none of it back until
  // it stands. Roll that came back as the speed fell through the band
  // came back in the middle of the braking it was taken out for.)
  // Coming down is not the same as being over the ask. A robot that has
  // been AT the speed asked and is then a little over it (the ground
  // tipping away under it, a drive that wanders) is not being slowed:
  // it stays "there" until its stick asks less than it did when the
  // robot was last there, or it is faster than a start's overshoot of
  // what is asked (the speed the rule itself goes by, above). Taken for
  // coming down, a robot a few cm/s over its ask on the ticks a cross
  // fall came on under it was given no roll limit at all for as long as
  // it was over, the fall left in the base meanwhile.
  if (three_point_ && is_finite(in.asked_speed_cm_s) && in.asked_speed_cm_s >= 0.0) {
    if (v <= in.asked_speed_cm_s + kQuietSpeedCmS) {
      at_asked_ = true;
      at_asked_cm_s_ = in.asked_speed_cm_s;
    } else if (in.asked_speed_cm_s < at_asked_cm_s_ - kQuietSpeedCmS ||
               v > in.asked_speed_cm_s * (1.0 + max(0.0, tuning.three_point_overshoot)) +
                       kQuietSpeedCmS) {
      at_asked_ = false;
    }
    if (!at_asked_) {
      target[1] = min(target.y(), max(0.0, limit_.get().y()));
    }
  } else {
    at_asked_ = false;
  }
  // A roll that has just come to be worth correcting (out of the dead
  // band) is corrected from here on with all the roll limit there is: at
  // once, not walked up from nothing. The limit only bounds the
  // correction, and where it is walked up under a cross fall that comes
  // on as the robot drives, it is the limit and not the legs that the
  // correction then follows, a second or more behind the ground. (The
  // rider is still turned within the tilt policy: where the base is
  // wanted walks there from where the dead band left it.) Not where
  // the limit is held just above: a robot being slowed, or braked.
  if (three_point_ && roll_engaged_ && !was_roll_engaged_ && target.y() > limit_.get().y()) {
    limit_.reset(Vec2(limit_.get().x(), target.y()));
  }
  was_roll_engaged_ = roll_engaged_;
  limit_.tick(target, dt, law_tuning.tilt_rate_deg_per_sec, law_tuning.tilt_accel_deg_per_sec2);
  return Vec2(clamp(limit_.get().x(), 0.0, full.x()), clamp(limit_.get().y(), 0.0, full.y()));
}

Real CarryLimit::hold_speed_cm_s(Real roll_correction_deg, Real full_roll_deg) const {
  const Real roll = abs(roll_correction_deg);
  if (!three_point_ || !roll_out_ || !tuning.hold_speed || !(full_roll_deg > 0.0) ||
      !(roll > tuning.roll_clear_deg) || !(tuning.three_point_full_cm_s > 0.0)) {
    return 0.0;
  }
  return tuning.three_point_full_cm_s;
}

bool Quiet::tick(Real speed_cm_s, Real error_deg, bool stick, bool may_rest, Real dt,
                 const Tuning &tuning) {
  if (dt <= 0.0) {
    return quiet_;
  }
  const bool still = abs(speed_cm_s) < kQuietSpeedCmS && !stick && may_rest;
  if (!still || error_deg >= tuning.wake_error_deg) {
    quiet_ = false;
    settled_seconds_ = 0.0;
  } else if (error_deg < tuning.settle_error_deg) {
    settled_seconds_ += dt;
    if (loop_timer_has_run(settled_seconds_, tuning.settle_seconds)) {
      quiet_ = true;
    }
  } else {
    // Between the two errors: not settled enough to count towards a
    // quiet, not disturbed enough to end one. Without the gap a base
    // resting on the settle error would start and stop writing.
    settled_seconds_ = 0.0;
  }
  return quiet_;
}

bool Divergence::tick(Real error_deg, const Vec2 &attitude_deg, const Vec2 &correction_deg,
                      bool counts, Real dt, const Tuning &tuning) {
  if (diverged_ || dt <= 0.0) {
    return diverged_;
  }
  // How far the base went the way its correction went, this tick. Kept
  // up on every tick, so that an episode's first tick has a last one.
  Real with_legs = 0.0;
  if (has_last_) {
    const Vec2 legs_moved = correction_deg - last_correction_deg_;
    const Real size = length(legs_moved);
    if (size > kRounding) {
      with_legs = dot(attitude_deg - last_attitude_deg_, legs_moved) / size;
    }
  }
  last_attitude_deg_ = attitude_deg;
  last_correction_deg_ = correction_deg;
  has_last_ = true;

  if (!counts || error_deg <= kDivergenceErrorDeg) {
    seconds_ = 0.0;
    worst_ = 0.0;
    with_legs_deg_ = 0.0;
    return false;
  }
  if (error_deg <= worst_ - kDivergenceReliefDeg) {
    // The error is coming back: start the count again from here, in
    // case it turns round. The evidence stays: an error can come back
    // because the wanted attitude gave way to it, not the base.
    seconds_ = 0.0;
    worst_ = 0.0;
  }
  worst_ = max(worst_, error_deg);
  seconds_ += dt;
  with_legs_deg_ += with_legs;
  if (loop_timer_has_run(seconds_, tuning.fault_seconds) &&
      with_legs_deg_ >= kDivergenceWithLegsDeg) {
    diverged_ = true;
  }
  return diverged_;
}
namespace MotionSenseImpl {
/** The angle between two headings (rad, 0 or more). In float by both of their products: near 1 an
 *  arc cosine has only half of a float's digits, and a heading that stands still would read as one
 *  that turns. (In double there are digits enough, and the numbers stay what they were.) */
static Real turned_rad(const Vec2 &now, const Vec2 &before) {
  if constexpr (kSinglePrecision) {
    return atan2(abs(cross(before, now)), dot(now, before));
  } else {
    return acos(clamp(dot(now, before), -1.0, 1.0));
  }
}
} // namespace MotionSenseImpl

Real MotionSense::tick(const Vec3d &position_cm, const Vec2 &heading, double sample_seconds) {
  moved_ = 0.0;
  backwards_ = false;
  if (!is_finite(position_cm) || !is_finite(sample_seconds)) {
    return 0.0;
  }
  const Real since = has_ ? static_cast<Real>(sample_seconds - last_seconds_) : 0.0;
  if (has_ && since == 0.0) {
    // The same pose again: it says nothing the last one did not.
    return 0.0;
  }
  if (!has_ || since < 0.0) {
    // The first reading, or a clock that was reset: begin again here.
    backwards_ = has_;
    speed_cm_s_ = 0.0;
    yaw_rate_deg_per_sec_ = 0.0;
    forward_cm_s_ = 0.0;
    forward_ = false;
  } else {
    const Vec3d way = position_cm - last_position_;
    moved_ = static_cast<Real>(length(way));
    speed_cm_s_ = moved_ / since;
    // ... and along its own heading (the mean of the two readings'),
    // signed: which way it is going over the ground.
    const Vec2 along = heading + last_heading_;
    forward_ = !nearly_zero(heading) && !nearly_zero(last_heading_) && !nearly_zero(along);
    forward_cm_s_ = forward_ ? dot(cast<Real>(xy(way)), unit(along)) / since : 0.0;
    // How fast the heading turned: on a slope that swings the ground
    // from pitch into roll under a robot that has gone nowhere.
    const bool headings = !nearly_zero(heading) && !nearly_zero(last_heading_);
    yaw_rate_deg_per_sec_ =
        headings ? rad_to_deg(MotionSenseImpl::turned_rad(heading, last_heading_)) / since : 0.0;
  }
  last_position_ = position_cm;
  last_heading_ = heading;
  last_seconds_ = sample_seconds;
  has_ = true;
  return max(0.0, since);
}

void Clearance::tick(std::span<const LegReach> legs, const ClearInputs &in,
                     Real min_lifted_clearance_cm, Real dt) {
  const int num = count(legs);
  if (count(found_cm_) != num) {
    found_cm_.assign(num, 0.0);
    forget_per_cm_.assign(num, max(0.0, tuning.bear_forget_cm_per_cm));
    bearing_.assign(num, false);
    stood_on_.assign(num, true);
    clear_seconds_.assign(num, kStoodOnClearSeconds); // clear on the first tick: carried
    bears_ = false;
  }
  if (dt <= 0.0) {
    return;
  }

  // ---- the standing legs' ends along x ----
  span_ = false;
  for (const LegReach &leg : legs) {
    if (leg.support) {
      stand_min_x_ = span_ ? min(stand_min_x_, leg.xy.x()) : leg.xy.x();
      stand_max_x_ = span_ ? max(stand_max_x_, leg.xy.x()) : leg.xy.x();
      span_ = true;
    }
  }
  const Real span_cm = span_ ? stand_max_x_ - stand_min_x_ : 0.0;
  const Real travel_cm =
      in.forward_known && is_finite(in.forward_cm_s) ? in.forward_cm_s * dt : 0.0;

  // ---- the ground ahead ----
  if (!tuning.ahead || span_cm < kGroundSpanMinCm) {
    in_break_ = false;
    candidate_ = false;
    turn_per_cm_ = 0.0;
    has_pitch_ = false;
  } else if (!in.ground_known || !is_finite(in.ground_deg.x())) {
    // Nothing new is known of the ground: what was read stands, and
    // the next reading is not measured from the last.
    has_pitch_ = false;
  } else {
    const Real pitch = in.ground_deg.x();
    if (has_pitch_ && abs(travel_cm) > 0.0 && abs(in.forward_cm_s) >= tuning.ahead_min_speed_cm_s) {
      const Real now_way = sign(travel_cm);
      if (now_way != way_) {
        // Turned back (or the first travel): what is ahead now is
        // ground the robot came over.
        way_ = now_way;
        turn_per_cm_ = 0.0;
        in_break_ = false;
        candidate_ = false;
      }
      // What the chassis' own turning can have swung from roll into
      // pitch is not the ground turning along the path.
      const Real swing_deg = abs(in.ground_deg.y()) * deg_to_rad(abs(in.yaw_rate_deg_per_sec)) * dt;
      const Real raw = pitch - prev_pitch_;
      const Real turn_deg = sign(raw) * max(0.0, abs(raw) - swing_deg);
      const Real step_cm = abs(travel_cm);
      Real slope = now_way * turn_deg / step_cm;
      if (in.max_break_deg > 0.0) {
        // (No break reads as sharper than the sharpest the ground's
        // reading follows whole: more is not ground.)
        slope = clamp(slope, -in.max_break_deg / span_cm, in.max_break_deg / span_cm);
      }
      turn_per_cm_ +=
          (slope - turn_per_cm_) *
          (tuning.ahead_window_cm > 0.0 ? min(1.0, step_cm / tuning.ahead_window_cm) : 1.0);
      const Real break_deg = max(0.0, turn_per_cm_) * span_cm;
      // (Begun; or still turning as much well over a span on -- past
      // where the low-pass still carries the break that is behind --:
      // another break, from here.) A reading that has reached the start
      // is believed once the plane has really turned its way by more
      // than a lip under one pair of wheels turns it
      // (ahead_min_rise_cm): from the tick it first read as one, the
      // tick's own turn not counted (so that with no such bound a
      // break begins on that tick, with nothing turned, as it was).
      const bool may_begin =
          !in_break_ || since_cm_ + step_cm > span_cm + 3.0 * max(0.0, tuning.ahead_window_cm);
      bool begun = false;
      if (!may_begin || break_deg < tuning.ahead_end_deg) {
        candidate_ = false;
      } else if (!candidate_ && break_deg >= tuning.ahead_start_deg) {
        candidate_ = true;
        cand_peak_deg_ = break_deg;
        cand_turned_deg_ = 0.0;
        cand_since_cm_ = 0.0;
      } else if (candidate_) {
        cand_peak_deg_ = max(cand_peak_deg_, break_deg);
        cand_turned_deg_ = max(0.0, cand_turned_deg_ + now_way * turn_deg);
        cand_since_cm_ += step_cm;
      }
      if (candidate_ &&
          (!(tuning.ahead_min_rise_cm > 0.0) ||
           tan(deg_to_rad(min(cand_turned_deg_, 80.0))) * span_cm >= tuning.ahead_min_rise_cm)) {
        begun = true;
        candidate_ = false;
        in_break_ = true;
        peak_deg_ = cand_peak_deg_;
        turned_deg_ = cand_turned_deg_;
        since_cm_ = cand_since_cm_;
        now_deg_ = break_deg;
      }
      if (!begun && in_break_) {
        now_deg_ = break_deg;
        peak_deg_ = max(peak_deg_, break_deg);
        // (The break's way: the grade steepening along +x.)
        turned_deg_ = max(0.0, turned_deg_ + now_way * turn_deg);
        since_cm_ += step_cm;
        if (break_deg < tuning.ahead_end_deg) {
          in_break_ = false;
        }
      }
    }
    prev_pitch_ = pitch;
    has_pitch_ = true;
  }

  // ---- a carried wheel that bears ----
  bears_ = false;
  if (!tuning.bearing) {
    found_cm_.assign(num, 0.0);
    bearing_.assign(num, false);
    return;
  }
  Real total_n = 0.0;
  for (const LegReach &leg : legs) {
    total_n += leg.load_n > 0.0 ? leg.load_n : 0.0;
  }
  // What the plane and the ride height ask of each leg (Allocate's want).
  LegValues rigid;
  rigid_offsets(legs, in.correction_deg, rigid);
  const Real ahead_deg = get_ahead_deg();
  for (int index = 0; index < num; ++index) {
    const LegReach &leg = legs[index];
    const bool was = bearing_[index];
    bearing_[index] = false;
    if (leg.support || in.stance_moving) {
      // It stands, or is being set down: none of this is about it.
      found_cm_[index] = 0.0;
      continue;
    }
    // (A base braked hard pitches onto the wheels it carries ahead by its
    // own inertia: with the attitude not believed to be the ground's, a
    // load is the body's doing and nothing is found.)
    const bool now = in.body_trust >= tuning.bear_min_trust && leg.load_n >= 0.0 &&
                     leg.load_n >= tuning.bear_min_n && leg.load_n >= tuning.bear_share * total_n;
    // (One that bears from the start, before anything was asked of it, is not carried: the robot
    // stands on it, higher than on the others -- astride a step, or levelled on a slope already. It
    // is one once it has been clear of the ground, for a moment. A load that is not believed, the
    // base rocking as it drives off or brakes, says nothing of that.)
    if (in.body_trust >= tuning.bear_min_trust && leg.load_n >= 0.0) {
      clear_seconds_[index] = now ? 0.0 : clear_seconds_[index] + dt;
      stood_on_[index] = stood_on_[index] && clear_seconds_[index] < kStoodOnClearSeconds;
    }
    if (stood_on_[index]) {
      found_cm_[index] = 0.0;
      continue;
    }
    if (!now) {
      found_cm_[index] =
          max(0.0, found_cm_[index] - (has(forget_per_cm_, index)
                                           ? forget_per_cm_[index]
                                           : max(0.0, tuning.bear_forget_cm_per_cm)) *
                                          abs(travel_cm));
      continue;
    }
    bearing_[index] = true;
    bears_ = true;
    if (!was) {
      // Where the law's own count has it: the limit then binds at once.
      Real lever = 0.0;
      if (span_ && way_ > 0.0) {
        lever = max(0.0, leg.xy.x() - stand_max_x_);
      } else if (span_ && way_ < 0.0) {
        lever = max(0.0, stand_min_x_ - leg.xy.x());
      }
      const Real want_cm = (has(rigid, index) ? rigid[index] : 0.0) - in.ride_cm;
      const Real lost_cm = max(0.0, want_cm - max(0.0, leg.max_z - leg.base_z));
      const Real has_cm = leg.baseline_clearance_cm - leg.ground_rise_cm -
                          lever * tan(deg_to_rad(ahead_deg)) - lost_cm;
      found_cm_[index] = max(found_cm_[index], has_cm - min_lifted_clearance_cm);
    }
    found_cm_[index] = clamp(found_cm_[index] + max(0.0, tuning.bear_rise_cm_per_sec) * dt, 0.0,
                             max(0.0, leg.baseline_clearance_cm));
    // How fast it is forgotten once the wheel is clear: no slower than
    // to nothing over the travel that brings the standing legs onto this
    // ground and past it (the way the robot is going now, or was).
    Real forget = max(0.0, tuning.bear_forget_cm_per_cm);
    if (span_ && span_cm > 0.0 && tuning.bear_forget_spans > 0.0) {
      const Real going_way = travel_cm != 0.0 ? sign(travel_cm) : way_;
      const Real beyond = going_way > 0.0
                              ? max(0.0, leg.xy.x() - stand_max_x_)
                              : (going_way < 0.0 ? max(0.0, stand_min_x_ - leg.xy.x()) : 0.0);
      forget =
          max(forget, found_cm_[index] / max(1.0, beyond + tuning.bear_forget_spans * span_cm));
    }
    if (has(forget_per_cm_, index)) {
      forget_per_cm_[index] = forget;
    }
  }
}

void Clearance::apply(std::span<LegReach> legs) const {
  const Real ahead_tan = tan(deg_to_rad(get_ahead_deg()));
  for (int index = 0; index < count(legs); ++index) {
    LegReach &leg = legs[index];
    if (leg.support) {
      continue;
    }
    Real lever = 0.0;
    if (span_ && way_ > 0.0) {
      lever = max(0.0, leg.xy.x() - stand_max_x_);
    } else if (span_ && way_ < 0.0) {
      lever = max(0.0, stand_min_x_ - leg.xy.x());
    }
    leg.ground_rise_cm += lever * ahead_tan + get_found_cm(index);
  }
}
} // namespace rammp::level
