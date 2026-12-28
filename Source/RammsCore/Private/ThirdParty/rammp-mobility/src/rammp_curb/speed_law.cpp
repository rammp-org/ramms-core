#include "rammp_curb/speed_law.hpp"

#include <limits>
#include <span>

#include "rammp_linkage/five_bar.hpp"
#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_motion/follower.hpp"

namespace rammp::curb {
bool five_bar_pose(const linkage::FiveBarSpec &spec, const Vec2d &hips, Vec2d &out_end,
                   Vec2d &out_links) {
  bool valid = false;
  const Vec2d end = rammp::linkage::compute_endpoint(spec, hips, valid);
  if (!valid) {
    return false;
  }
  const auto knee = [](const Vec2d &pivot, double length, double zero_dir, double sign,
                       double hip) {
    const double dir = zero_dir + (sign > 0.0 ? 1.0 : -1.0) * hip;
    return pivot + Vec2d(length * cos(dir), length * sin(dir));
  };
  const Vec2d knee_a =
      knee(spec.pivot_a, spec.proximal_length_a, spec.zero_dir_a, spec.angle_sign_a, hips.x());
  const Vec2d knee_b =
      knee(spec.pivot_b, spec.proximal_length_b, spec.zero_dir_b, spec.angle_sign_b, hips.y());
  out_links = Vec2d(atan2(end.y() - knee_a.y(), end.x() - knee_a.x()),
                    atan2(end.y() - knee_b.y(), end.x() - knee_b.x()));
  out_end = Vec2d(end.x() * (spec.translation_sign < 0.0f ? -1.0 : 1.0), end.y());
  return true;
}

bool five_bar_links_at(const linkage::FiveBarSpec &spec, const Vec2d &at, Vec2d &out_links) {
  out_links = Vec2d{};
  const Vec2d end(at.x() * (spec.translation_sign < 0.0f ? -1.0 : 1.0), at.y());
  // Only the two arms' own reach decides.
  bool reachable = false;
  const Vec2d hips = rammp::linkage::solve_ik(spec, end, reachable);
  Vec2d back;
  return five_bar_pose(spec, hips, back, out_links) && distance(back, at) <= 0.05;
}

float braking_speed(float distance_cm, float deceleration) {
  return distance_cm <= 0.0f ? 0.0f : sqrt(2.0f * max(deceleration, 0.0f) * distance_cm);
}

float lag_braking_distance(float distance_cm, float speed_cm_s, float lag_seconds) {
  // A first-order follower v' = (c - v) / tau runs, from now to rest, tau * v(now) farther than its
  // command c does: the integral of c - v is tau * (v(rest) - v(now)).
  return distance_cm - max(0.0f, speed_cm_s) * max(0.0f, lag_seconds);
}

float arrival_speed(float distance_cm, float speed_cm_s, float arrive_seconds, float lag_seconds,
                    float decel_cm_s2) {
  const double t = max(1.0e-3, static_cast<double>(arrive_seconds));
  const double d = static_cast<double>(distance_cm);
  const double v = max(0.0, static_cast<double>(speed_cm_s));
  const double lag = max(0.0, static_cast<double>(lag_seconds));
  // The run on behind the command by then (k <= T, so T - k >= 0).
  const double k = lag > 0.0 ? lag * (1.0 - exp(-t / lag)) : 0.0;
  const double room = d - v * k;
  if (room <= 0.0) {
    return 0.0f;
  }
  double c = room / max(t - k, 1.0e-3);
  const double a = static_cast<double>(decel_cm_s2);
  if (a > 0.0 && v - c > a * lag) {
    // Slowing by more than A * Lag, the lag would brake it harder than A: it brakes at A until it
    // is A * Lag over its command, then follows as the lag does. Its run on beyond the command's
    // own c T by then is ((V - c)^2 - (A Lag)^2) / (2 A) + A Lag k; no more than D - c T for c up
    // to the larger root of c^2 + 2 (A T - V) c + V^2 - (A Lag)^2 + 2 A^2 Lag k - 2 A D = 0. None:
    // it gets there sooner whatever it is told.
    const double disc =
        a * a * t * t - 2.0 * a * t * v + a * a * lag * lag - 2.0 * a * a * lag * k + 2.0 * a * d;
    c = disc < 0.0 ? 0.0 : v - a * t + sqrt(disc);
  }
  return static_cast<float>(max(0.0, c));
}

float awaiting_plan_cap(float to_window_cm, float level_in_cm, float speed_cm_s,
                        float deceleration) {
  const float window =
      braking_speed(lag_braking_distance(to_window_cm, speed_cm_s, kDriveLagSeconds), deceleration);
  const float line = braking_speed(
      lag_braking_distance(to_window_cm - max(0.0f, level_in_cm), speed_cm_s, kDriveLagSeconds),
      deceleration);
  return min(window, line);
}

float awaiting_level_in_step(float current, float room_cm, float level_in_seconds,
                             float deceleration, float dt) {
  const float want = max(0.0f, room_cm) / max(level_in_seconds, 0.1f);
  if (current <= want) {
    return max(0.0f, current);
  }
  return max(want, current - max(0.0f, deceleration) * max(0.0f, dt));
}

float awaiting_level_in_seconds(float turn_deg, float rate_deg_s, float accel_deg_s2,
                                float lag_seconds, float corners_down_seconds) {
  // The S-curve's time (as the planner's s_curve_seconds): a trapezoid in the
  // turn rate, or a triangle when the turn is short.
  const double d = abs(static_cast<double>(turn_deg));
  const double r = max(0.1, static_cast<double>(rate_deg_s));
  const double a = max(0.1, static_cast<double>(accel_deg_s2));
  const double turn = d <= r * r / a ? 2.0 * sqrt(d / a) : d / r + r / a;
  return static_cast<float>(turn) + max(0.0f, lag_seconds) + 0.3f + max(0.0f, corners_down_seconds);
}

double rest_hold_speed(double off_cm) {
  return clamp(-kRestHoldGainPerSecond * off_cm, -kRestHoldMaxCmS, kRestHoldMaxCmS);
}

float deadline_speed(float room_cm, float seconds, float deceleration) {
  const float room = max(0.0f, room_cm);
  const float t = max(seconds, kMinDeadlineSeconds);
  if (deceleration <= 0.0f) {
    return room / t;
  }
  // The root of v^2 / (2 a) + v T - Room = 0, in the form that keeps its
  // precision when the braking distance is a small part of the room.
  return 2.0f * room / (t + sqrt(t * t + 2.0f * room / deceleration));
}

float ramp_speed(float current, float target, float acceleration, float deceleration, float dt) {
  const float next = target > current ? min(current + acceleration * dt, target)
                                      : max(current - deceleration * dt, target);
  return max(0.0f, next);
}

float next_drive_speed(const Tuning &tuning, float current, float step_fraction,
                       float deadline_cm_s, std::span<const float> braking_distances_cm, float dt) {
  const float target = min(tuning.drive_speed * step_fraction, deadline_cm_s);
  const float speed = ramp_speed(current, target, tuning.acceleration, tuning.deceleration, dt);
  // The braking caps are already braking curves, so they need no ramp of
  // their own.
  float cap = std::numeric_limits<float>::max();
  for (const float distance : braking_distances_cm) {
    cap = min(cap, braking_speed(distance, tuning.deceleration));
  }
  return max(0.0f, min(speed, cap));
}

float entry_speed(std::span<const EntryWheel> wheels, bool chassis_speed_valid,
                  float chassis_speed_cm_s) {
  float sum = 0.0f;
  int count = 0;
  for (const EntryWheel &wheel : wheels) {
    if (!wheel.main || !wheel.on_ground || abs(wheel.roll_forward) < 0.5f) {
      continue;
    }
    sum += wheel.joint_rate * wheel.radius_cm / wheel.roll_forward;
    ++count;
  }
  if (count > 0) {
    return max(0.0f, sum / static_cast<float>(count));
  }
  return chassis_speed_valid ? max(0.0f, chassis_speed_cm_s) : 0.0f;
}

float carrier_rate(double world_turn, float last_angle, float angle, float last_rate, float rate,
                   float dt) {
  if (dt <= 0.0f) {
    return 0.0f;
  }
  const bool angle_reported = angle != 0.0f || last_angle != 0.0f;
  const double joint = angle_reported ? unwind_radians(static_cast<double>(angle) - last_angle)
                                      : 0.5 * (static_cast<double>(last_rate) + rate) * dt;
  return static_cast<float>((world_turn - joint) / dt);
}

float leg_move_seconds(float remaining_cm, float rate_cm_s, float error_cm, float lag_seconds,
                       float tolerance_cm) {
  remaining_cm = abs(remaining_cm);
  error_cm = abs(error_cm);
  const float ramp = rate_cm_s > 1e-4f ? remaining_cm / rate_cm_s : 0.0f;
  // The error left when the command arrives: a first-order leg chasing a ramp trails it by the rate
  // times its lag, a leg already lagging more than that by what it lags.
  const float trail = remaining_cm > 1e-4f ? max(rate_cm_s * lag_seconds, error_cm) : error_cm;
  const float tail = (lag_seconds > 0.0f && trail > tolerance_cm && tolerance_cm > 0.0f)
                         ? lag_seconds * log(trail / tolerance_cm)
                         : 0.0f;
  return ramp + tail;
}

float leg_reach_seconds(float measured_cm, float command_cm, float rate_cm_s, float target_cm,
                        float lag_seconds) {
  if (measured_cm >= target_cm) {
    return 0.0f;
  }
  if (command_cm < target_cm) {
    // The command gets there first; on a ramp the leg follows it a lag
    // behind.
    return (rate_cm_s > 1e-4f ? (target_cm - command_cm) / rate_cm_s : 0.0f) + lag_seconds;
  }
  // The command is past it: the leg closes on it exponentially.
  if (lag_seconds <= 0.0f || command_cm <= measured_cm) {
    return 0.0f;
  }
  return lag_seconds * log((command_cm - measured_cm) / max(command_cm - target_cm, 1e-4f));
}

void DeadlineChain::add_time(float seconds) {
  seconds = max(0.0f, seconds);
  total_ += seconds;
  for (Gate &gate : gates_) {
    gate.seconds_after += seconds;
  }
}

void DeadlineChain::add_gate(float distance_cm) {
  gates_.push_back({max(0.0f, distance_cm), 0.0f});
}

float DeadlineChain::speed(float room_cm, float deceleration) const {
  const float room = room_cm - kDeadlineMarginCm;
  // Held from now on, the chassis must not use up the room before the
  // time-gated work ends: no gate can make that end any sooner.
  float speed = deadline_speed(room, total_ + kDeadlineMarginSeconds, deceleration);
  for (const Gate &gate : gates_) {
    // The work after a gate cannot start before the chassis reaches it, so behind it only the room
    // beyond the gate is left for that work; the speed it allows there can be braked down to from
    // now.
    const float after = deadline_speed(room - gate.distance_cm,
                                       gate.seconds_after + kDeadlineMarginSeconds, deceleration);
    speed = min(speed, sqrt(square(after) + 2.0f * max(deceleration, 0.0f) * gate.distance_cm));
  }
  return speed;
}

bool StallWatch::tick(float commanded_cm_s, float measured_cm_s, bool measured_valid, float dt,
                      float limit_seconds) {
  if (!measured_valid) {
    return false;
  }
  if (commanded_cm_s > kStallCommandCmS && measured_cm_s < kStallMeasuredCmS) {
    seconds_ += max(0.0f, dt);
  } else {
    seconds_ = 0.0f;
  }
  return limit_seconds > 0.0f && seconds_ >= limit_seconds - 1e-6f;
}

Rest RestWatch::tick(bool held, float measured_cm_s, bool measured_valid, float dt,
                     float stopped_cm_s, float limit_seconds) {
  if (!held) {
    seconds_ = 0.0f;
    return Rest::MOVING;
  }
  seconds_ += max(0.0f, dt);
  if (measured_valid && abs(measured_cm_s) < stopped_cm_s) {
    return Rest::RESTED;
  }
  return limit_seconds > 0.0f && seconds_ >= limit_seconds - 1e-6f ? Rest::TIMED_OUT : Rest::MOVING;
}

void CarrierFit::add(float x_rate, float z_rate, float carrier_rate, float dt) {
  if (dt <= 0.0f) {
    return;
  }
  // Exponential forgetting on simulated time, each tick weighted by its
  // length, so the fit means the same at any frame rate.
  const double keep = exp(-static_cast<double>(dt) / kCarrierFitMemorySeconds);
  const double x = x_rate, z = z_rate, c = carrier_rate, w = dt;
  sxx_ = keep * sxx_ + w * x * x;
  sxz_ = keep * sxz_ + w * x * z;
  szz_ = keep * szz_ + w * z * z;
  sxc_ = keep * sxc_ + w * x * c;
  szc_ = keep * szc_ + w * z * c;
}

Vec2d CarrierFit::get_gains() const {
  // Ridge regression: a direction the leg has hardly moved in keeps a gain
  // near 0 rather than whatever the noise says.
  const double a = sxx_ + kCarrierFitRidge, b = sxz_, d = szz_ + kCarrierFitRidge;
  const double det = a * d - b * b;
  if (det <= 1e-8f) {
    return Vec2d{};
  }
  return Vec2d((d * sxc_ - b * szc_) / det, (a * szc_ - b * sxc_) / det);
}

float CarrierFit::predict(float x_rate, float z_rate) const {
  const Vec2d gains = get_gains();
  return static_cast<float>(gains.x() * x_rate + gains.y() * z_rate);
}

void WheelFeed::measure(float dt, const Vec2d &leg_xz, float carrier_rate,
                        const Vec2d &model_rate) {
  if (has_last_ && dt > 0.0f) {
    measured_rate_ = (leg_xz - last_xz_) / dt;
    measured_carrier_ = carrier_rate;
    model_rate_last_ = model_rate;
    fit_.add(static_cast<float>(measured_rate_.x()), static_cast<float>(measured_rate_.y()),
             measured_carrier_, dt);
  }
  last_xz_ = leg_xz;
  has_last_ = true;
  change_ = Vec2d{};
  // The model's link rates given for the tick just gone, kept to take the
  // change to the next from.
  model_link_rate_last_ = model_link_rate_next_;
  model_links_last_ = model_links_next_;
  model_links_next_ = false;
  motion_next_ = false;
  measured_links_ = false;
}

void WheelFeed::measure_links(float dt, const Vec2d &link_angles, bool valid, float chassis_rate) {
  if (valid && has_last_links_ && dt > 0.0f) {
    const Vec2d rate(unwind_radians(link_angles.x() - last_link_angles_.x()) / dt,
                     unwind_radians(link_angles.y() - last_link_angles_.y()) / dt);
    // Forgetting on simulated time, each tick weighted by its length, as
    // the fit's.
    const double keep = exp(-static_cast<double>(dt) / kCarrierLinkMemorySeconds);
    const double of[4] = {rate.x(), -rate.x(), rate.y(), -rate.y()};
    for (int i = 0; i < 4; ++i) {
      link_misfit_[i] =
          keep * link_misfit_[i] + dt * square(static_cast<double>(measured_carrier_) -
                                               static_cast<double>(chassis_rate) - of[i]);
    }
    link_turn_ = keep * link_turn_ + dt * (rate.x() * rate.x() + rate.y() * rate.y());
    measured_link_rate_ = rate;
    measured_links_ = true;
  }
  last_link_angles_ = link_angles;
  has_last_links_ = valid;
}

void WheelFeed::predict_links(const Vec2d &in_model_link_rate_next, bool valid) {
  model_link_rate_next_ = valid ? in_model_link_rate_next : Vec2d{};
  model_links_next_ = valid;
}

int WheelFeed::get_carrier_link(float &out_sense) const {
  out_sense = 1.0f;
  if (link_turn_ < kCarrierLinkMinTurn) {
    return kNone;
  }
  int best = 0;
  for (int i = 1; i < 4; ++i) {
    best = link_misfit_[i] < link_misfit_[best] ? i : best;
  }
  if (link_misfit_[best] >= kCarrierLinkSenseShare * link_misfit_[best ^ 1]) {
    return kNone;
  }
  // And apart from the other link, taken either way: what one kind of
  // motion alone does not show (kCarrierLinkSenseShare).
  const int other = best ^ 2;
  if (link_misfit_[best] >=
      kCarrierLinkSenseShare * min(link_misfit_[other], link_misfit_[other ^ 1])) {
    return kNone;
  }
  out_sense = (best & 1) ? -1.0f : 1.0f;
  return best / 2;
}

bool WheelFeed::has_link_feed() const {
  float sense = 1.0f;
  return model_links_next_ && model_links_last_ && get_carrier_link(sense) != kNone;
}

void WheelFeed::predict_motion(const Vec2d &leg_rate_next, const Vec2d &link_rate_next,
                               bool valid) {
  motion_leg_rate_ = valid ? leg_rate_next : Vec2d{};
  motion_link_rate_ = valid ? link_rate_next : Vec2d{};
  motion_next_ = valid;
}

bool WheelFeed::has_motion_feed() const {
  float sense = 1.0f;
  return motion_next_ && get_carrier_link(sense) != kNone;
}

float WheelFeed::get_motion_carrier_rate() const {
  float sense = 1.0f;
  const int link = get_carrier_link(sense);
  if (link == kNone || !motion_next_) {
    return get_link_carrier_rate();
  }
  const double next = sense * (link == 0 ? motion_link_rate_.x() : motion_link_rate_.y());
  // What the carrier turned over the tick just gone beyond its link's own
  // turn: the chassis pitching, which turns the wheel's link with it.
  const double beyond = measured_links_
                            ? measured_carrier_ - sense * (link == 0 ? measured_link_rate_.x()
                                                                     : measured_link_rate_.y())
                            : 0.0;
  return static_cast<float>(next + beyond);
}

bool WheelFeed::follow_motors(double now, double dt, const Vec2d &commands, const Vec2d &measured,
                              const Vec2d &max_rate, const Vec2d &max_accel, Vec2d &out_now,
                              Vec2d &out_next, const rammp::motion::CommandInterval *cadence) {
  out_now = out_next = measured;
  if (dt <= 0.0) {
    return false;
  }
  const auto run = [](rammp::motion::Follower &follower, double from, double to, double rate,
                      double accel) {
    const double span = to - from;
    if (span <= 0.0) {
      return;
    }
    const int steps = clamp(ceil_to_int(span / kMotorReplicaStepSeconds), 1, 4096);
    const double h = span / steps;
    for (int k = 0; k < steps; ++k) {
      follower.step(from + h * k, h, rate, accel);
    }
  };
  const bool afresh = !motor_replicas_ || now < motor_replica_time_ ||
                      now - motor_replica_time_ > kMotorReplicaSilenceSeconds;
  for (int m = 0; m < 2; ++m) {
    rammp::motion::Follower &follower = motor_replica_[m];
    if (afresh) {
      follower = rammp::motion::Follower();
      follower.reset(rammp::component(measured, m));
      if (cadence) {
        follower.seed_cadence(*cadence);
      }
    } else {
      if (cadence) {
        follower.set_delay(cadence->delay_intervals, cadence->jitter_margin);
      }
      run(follower, motor_replica_time_, now, rammp::component(max_rate, m),
          rammp::component(max_accel, m));
    }
    follower.command(rammp::component(commands, m), now);
    out_now[m] = follower.setpoint;
    rammp::motion::Follower ahead = follower;
    run(ahead, now, now + dt, rammp::component(max_rate, m), rammp::component(max_accel, m));
    out_next[m] = ahead.setpoint;
  }
  motor_replica_time_ = now;
  motor_replicas_ = true;
  return true;
}

float WheelFeed::get_link_carrier_rate() const {
  float sense = 1.0f;
  const int link = get_carrier_link(sense);
  if (link == kNone || !model_links_next_ || !model_links_last_) {
    return get_carrier_rate();
  }
  const Vec2d link_change = model_link_rate_next_ - model_link_rate_last_;
  return measured_carrier_ +
         sense * static_cast<float>(link == 0 ? link_change.x() : link_change.y());
}

void WheelFeed::predict(const Vec2d &model_rate_next) {
  // Only the change: what was measured already carries whatever the
  // model gets wrong about the leg's pace.
  change_ = has_last_ ? model_rate_next - model_rate_last_ : Vec2d{};
}

float lag_step(float value, float command, float dt, float lag) {
  if (lag <= 0.0f) {
    return command;
  }
  return value + (command - value) * (1.0f - exp(-max(dt, 0.0f) / lag));
}

double speed_trim_step(double trim, double command_cm_s, double command_followed_cm_s,
                       double measured_cm_s, bool measured_valid, bool on_grade, double dt) {
  if (dt <= 0.0) {
    return trim;
  }
  if (!on_grade) {
    return trim * exp(-dt / kSpeedTrimFadeSeconds);
  }
  if (!measured_valid || abs(command_cm_s - command_followed_cm_s) > kSpeedTrimSteadyCmS) {
    return trim;
  }
  const double error =
      clamp(command_followed_cm_s - measured_cm_s, -kSpeedTrimMaxErrorCmS, kSpeedTrimMaxErrorCmS);
  return clamp(trim + kSpeedTrimGain * error * dt, -kSpeedTrimMaxCmS, kSpeedTrimMaxCmS);
}

double speed_trim_under_cap(double trim, double measured_cm_s, double command_cm_s,
                            double cap_cm_s) {
  if (trim <= 0.0 || measured_cm_s <= cap_cm_s) {
    return trim;
  }
  return min(trim, max(0.0, cap_cm_s - command_cm_s));
}

double speed_follow_step(double &a, double &b, double command_cm_s, double dt) {
  const double k = 1.0 - exp(-max(dt, 0.0) / static_cast<double>(kDriveLagSeconds));
  a += (command_cm_s - a) * k;
  b += (a - b) * k;
  return b;
}

double cross_track_steer(double offset_cm, double gain_deg_per_cm, double max_deg) {
  const double most = max(0.0, max_deg);
  return deg_to_rad(clamp(-gain_deg_per_cm * offset_cm, -most, most));
}

double lateral_speed(double &trim, double offset_cm, bool authority, double dt) {
  if (authority && dt > 0.0) {
    trim = clamp(trim - kLateralTrimGain * offset_cm * dt, -kLateralMaxCmS, kLateralMaxCmS);
  }
  return clamp(trim - kLateralGain * offset_cm, -kLateralMaxCmS, kLateralMaxCmS);
}

double turn_about(const Quat &from, const Quat &to, const Vec3d &axis) {
  // The world-frame turn from one to the other, the short way round.
  const Quat delta = to * from.conjugate();
  const double squared =
      delta.w() * delta.w() + delta.x() * delta.x() + delta.y() * delta.y() + delta.z() * delta.z();
  if (squared < 1e-8f) {
    return 0.0;
  }
  const double unit = (delta.w() < 0.0 ? -1.0 : 1.0) / sqrt(squared);
  const Vec3d v(delta.x() * unit, delta.y() * unit, delta.z() * unit);
  const double s = length(v);
  if (s < 1e-8f) {
    return 0.0;
  }
  const double angle = 2.0 * atan2(s, delta.w() * unit);
  return dot(v / s, axis) * angle;
}
WheelLegPart wheel_leg_part(const WheelFeed *feed, int feed_mode, bool carrier_term,
                            bool followed) {
  WheelLegPart part;
  if (!feed || followed) {
    return part;
  }
  const bool motion_feed = feed_mode >= 2 && feed->has_motion_feed();
  part.leg_x_rate = motion_feed ? feed->get_motion_leg_x_rate() : feed->get_leg_x_rate();
  if (carrier_term) {
    part.carrier_rate =
        motion_feed ? feed->get_motion_carrier_rate()
                    : (feed_mode >= 1 && feed->has_link_feed() ? feed->get_link_carrier_rate()
                                                               : feed->get_carrier_rate());
  }
  return part;
}

} // namespace rammp::curb
