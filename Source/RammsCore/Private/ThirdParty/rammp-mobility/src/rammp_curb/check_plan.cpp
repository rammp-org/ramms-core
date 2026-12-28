#include "rammp_curb/check_plan.hpp"

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "rammp_curb/plan_parts.hpp"
#include "rammp_curb/run_stats.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
namespace {
/** What a sum over a plan may be off by and still be the same number. */
constexpr double kSame = 1e-6;
/** What a figure the plan gives of itself may be off by (cm). */
constexpr double kFigureCm = 0.05;
/** The most samples a plan is looked at for, and the coarsest they may be (cm). */
constexpr int kMostSamples = 20000;
constexpr double kMostSampleCm = 2.0;
/** A planned stop's re-pose is looked at in this many poses. */
constexpr int kDwellPoses = 8;
/** The share of swing_clearance a wheel on its way up is over the edge by, at the least. */
constexpr double kRisingShare = 0.5;
/** The longest (s) one wheel's lift, landing or loading is taken to last. */
constexpr double kMostSeconds = 60.0;
/** What a landing's time may be short of what the leg takes (s). */
constexpr double kLandingSlackSeconds = 0.1;

class Check {
public:
  Check(const PlannerInput &in, const CurbSchedule &plan, PlanCheck &out)
      : in_(in)
      , plan_(plan)
      , t_(in.tuning)
      , num_(count(plan.samples))
      , ds_(plan.sample_cm)
      , out_(out) {}

  /** Whether it is a plan at all: nothing else can be asked of one that is not. */
  bool form();
  void poses(const PlanModel &m);
  void rates(const PlanModel &m);
  void timing(const PlanModel &m);
  /** The level-in, against what the stance the robot stands in asks for. */
  void level_in(const PlanModel &m);

private:
  void wrong(std::string what) {
    if (out_.num_wrong++ < PlanCheck::kMostSaid) {
      out_.wrong.push_back(std::move(what));
    }
  }
  const std::string &name(int leg) const { return in_.legs[leg].name; }
  /** The step from sample k - 1 to k is a planned stop's re-pose. */
  bool is_dwell(int k) const { return k > 0 && plan_.samples[k - 1].stop; }
  /** The plan's instant at sample k, the seat where the plan has it. */
  InstantQuery instant(const PlanModel &m, int k) const {
    InstantQuery q = planned_instant(m, plan_, k);
    if (in_.model.seat.shifts()) {
      q.seat_x = plan_.samples[k].seat_x;
    }
    return q;
  }
  /** A pose of the plan's: what is wrong with it said as what's; margin, the plan's own of it. */
  void pose(const PlanModel &m, const InstantQuery &q, double b, const std::string &what,
            const double *margin = nullptr);
  void wheel_form(int i);

  const PlannerInput &in_;
  const CurbSchedule &plan_;
  const Tuning &t_;
  const int num_;
  const double ds_;
  PlanCheck &out_;
};

template <typename... T> bool numbers(const T &...values) { return (is_finite(values) && ...); }

bool Check::form() {
  const int n = count(in_.legs);
  if (!plan_.is_valid()) {
    wrong("it is no plan: " + plan_.summary);
    return false;
  }
  if (num_ < 2 || num_ > kMostSamples || count(plan_.wheels) != n) {
    wrong(
        text("it has %d samples, and %d wheels for the robot's %d", num_, count(plan_.wheels), n));
    return false;
  }
  if (!numbers(ds_, plan_.origin, plan_.heading, plan_.seat_end_x, plan_.level_from_s,
               plan_.level_in_seconds, plan_.level_in_from_s, plan_.level_in_latest_s)) {
    wrong("it has a number that is none");
    return false;
  }
  if (!(ds_ > 0.0) || ds_ > kMostSampleCm) {
    wrong(text("its samples are %.3f cm apart (%.0f at most)", ds_, kMostSampleCm));
    return false;
  }
  for (int k = 0; k < num_; ++k) {
    const ScheduleSample &s = plan_.samples[k];
    if (!numbers(s.s, s.v, s.v_drive, s.b, s.pitch_deg, s.roll_deg, s.x[0], s.x[1], s.seat_x,
                 s.margin, s.b_lo, s.b_hi, s.dwell_seconds)) {
      wrong(text("its sample %d has a number that is none", k));
      return false;
    }
    if (abs(s.s - k * ds_) > 1e-3 * ds_) {
      wrong(text("its sample %d is at %.3f cm, not at %.3f", k, s.s, k * ds_));
      return false;
    }
  }
  for (int i = 0; i < n; ++i) {
    const WheelPlan &w = plan_.wheels[i];
    if (!numbers(w.d_up, w.d_down, w.eps, w.lambda, w.t_lift, w.t_plant, w.t_load, w.t_ease,
                 w.lift_speed, w.t_lift_min) ||
        !numbers(w.s_lift_start, w.s_clear, w.s_land, w.s_down, w.s_loaded)) {
      wrong(text("its '%s' wheel has a number that is none", name(i)));
      return false;
    }
  }
  // Where the robot stands, or up to a sample or so behind it (anchor_plan_origin).
  const Vec2d h = unit(in_.heading);
  const Vec2d off = plan_.origin - in_.origin;
  const double back = -dot(off, h);
  if (distance(plan_.heading, h) > kSame || back < -kSame || back > 1.5 * ds_ ||
      length(off + h * back) > kSame) {
    wrong(text("it is made from (%.2f, %.2f) along (%.4f, %.4f), not from where the robot stands, "
               "(%.2f, %.2f) along (%.4f, %.4f)",
               plan_.origin.x(), plan_.origin.y(), plan_.heading.x(), plan_.heading.y(),
               in_.origin.x(), in_.origin.y(), h.x(), h.y()));
    return false;
  }
  const double end = plan_.samples.back().s;
  if (plan_.level_in_from_s < 0.0 || plan_.level_in_from_s > plan_.level_from_s ||
      plan_.level_from_s > end) {
    wrong(text("its level-in is from %.1f to %.1f cm, of the %.1f planned", plan_.level_in_from_s,
               plan_.level_from_s, end));
    return false;
  }
  for (int i = 0; i < n; ++i) {
    wheel_form(i);
  }
  return out_.is_ok();
}

void Check::wheel_form(int i) {
  const WheelPlan &w = plan_.wheels[i];
  if (w.leg != i) {
    wrong(text("its wheel %d is leg %d's", i, w.leg));
  }
  const double end = plan_.samples.back().s;
  if (!(0.0 <= w.s_lift_start && w.s_lift_start <= w.s_clear && w.s_clear <= w.s_land &&
        w.s_land <= w.s_down && w.s_down <= w.s_loaded && w.s_loaded <= end)) {
    wrong(text("the '%s' wheel's lift, window, landing and load are out of order: %.1f, %.1f, "
               "%.1f, %.1f, %.1f cm of %.1f",
               name(i), w.s_lift_start, w.s_clear, w.s_land, w.s_down, w.s_loaded, end));
  }
  if (!(w.t_lift >= 0.0 && w.t_ease >= 0.0 && w.t_ease <= w.t_lift && w.t_lift_min >= 0.0 &&
        w.t_lift_min <= w.t_lift + kSame && w.t_plant >= 0.0 && w.t_load >= 0.0 &&
        max(w.t_lift, max(w.t_plant, w.t_load)) <= kMostSeconds) ||
      w.lift_speed < 0.0) {
    wrong(
        text("the '%s' wheel's times are none it can have: %.2f s to lift (%.2f of it eased, %.2f "
             "at the least), %.2f to come down, %.2f to take load",
             name(i), w.t_lift, w.t_ease, w.t_lift_min, w.t_plant, w.t_load));
  }
  if (w.held_from_start && (!in_.legs[i].off_ground || w.s_lift_start != 0.0)) {
    wrong(text("the '%s' wheel is held up from the start, and %s", name(i),
               in_.legs[i].off_ground ? "lifts later" : "stands on the ground"));
  }
  // (Waiting for a landing that comes after it, the lift would never begin.)
  for (int j = 0; j < count(plan_.wheels); ++j) {
    if ((w.must_be_down_mask >> j) & 1u) {
      const bool touch = (w.touch_suffices_mask >> j) & 1u;
      const WheelPlan &o = plan_.wheels[j];
      if (j == i || (touch ? o.s_down : o.s_loaded) > w.s_lift_start + kSame) {
        wrong(text("the '%s' wheel's lift at %.1f cm waits for the '%s' wheel's landing, at %.1f",
                   name(i), w.s_lift_start, name(j), touch ? o.s_down : o.s_loaded));
      }
    }
  }
  if (const int n = count(plan_.wheels);
      n < 32 && ((w.must_be_down_mask | w.touch_suffices_mask) >> n) != 0) {
    wrong(text("the '%s' wheel's lift waits for a wheel there is not", name(i)));
  }
}

void Check::pose(const PlanModel &m, const InstantQuery &q, double b, const std::string &what,
                 const double *margin) {
  const InstantResult r = m.evaluate(q, b, true);
  const double least = t_.min_stability_margin;
  if (margin && abs(*margin - r.margin) > kFigureCm) {
    wrong(text("%s: the margin is %.2f cm, and it says %.2f", what, r.margin, *margin));
  }
  if (!r.reach) {
    wrong(text("%s: a leg cannot reach", what));
  } else if (r.margin < least - kSame) {
    wrong(text("%s: the margin is %.2f cm (%.1f at least)", what, r.margin, least));
  } else if (b < r.lo - kSame || b > r.hi + kSame) {
    wrong(text("%s: the chassis at %.2f cm is out of its heights, %.2f to %.2f", what, b, r.lo,
               r.hi));
  }
  for (int i = 0; i < m.num_legs(); ++i) {
    const WheelPlan &w = plan_.wheels[i];
    const double d = m.distance_past(i, q.s, r.leg_x[i]);
    if (!((q.airborne >> i) & 1u) && d > w.d_up + kSame && d < w.d_down - kSame) {
      wrong(text("%s: the '%s' wheel carries the robot %.1f cm past the edge, inside its keep-off "
                 "window, %.1f to %.1f",
                 what, name(i), d, w.d_up, w.d_down));
    }
  }
}

void Check::poses(const PlanModel &m) {
  const int n = m.num_legs();
  for (int i = 0; i < n; ++i) {
    const WheelPlan &w = plan_.wheels[i];
    double up = 0.0, down = 0.0, eps = 0.0, lambda = 0.0;
    keep_off_window(m.radius(i), m.tyre_width(i), m.roll_direction(i), in_.terrain.edge_normal,
                    m.is_climb(), t_, up, down, eps, lambda);
    if (abs(w.d_up - up) > kSame || abs(w.d_down - down) > kSame || abs(w.eps - eps) > kSame ||
        abs(w.lambda - lambda) > kSame) {
      wrong(text("the '%s' wheel's keep-off window is %.1f to %.1f cm past the edge, not %.1f to "
                 "%.1f",
                 name(i), up, down, w.d_up, w.d_down));
    }
  }
  const int k0 = clamp(round_to_int(plan_.level_from_s / ds_), 0, num_ - 1);
  const double most = max(0.0, static_cast<double>(t_.max_planned_tilt_deg));
  const Vec2d reach = in_.model.seat.x_range;
  auto seat_reaches = [&](double x) {
    return !in_.model.seat.shifts() || (x >= reach.x() - kSame && x <= reach.y() + kSame);
  };
  if (!seat_reaches(plan_.seat_end_x)) {
    wrong(text("the seat ends at %+.1f cm, out of its reach %+.1f to %+.1f", plan_.seat_end_x,
               reach.x(), reach.y()));
  }
  for (int k = 0; k < num_; ++k) {
    const ScheduleSample &s = plan_.samples[k];
    const InstantQuery q = instant(m, k);
    if (const double tilt = inclination_deg(s.pitch_deg, s.roll_deg); tilt > most + kSame) {
      wrong(text("at %.0f cm: the base is inclined %.2f deg (%.2f at most)", s.s, tilt, most));
    }
    if (s.approach != (k < k0)) {
      wrong(text("at %.0f cm: the level-in is %s there, and ends at %.1f", s.s,
                 s.approach ? "not done" : "done", plan_.level_from_s));
    }
    if (k < k0) {
      continue;
    }
    if (s.airborne_mask != (q.airborne | q.carried)) {
      wrong(text("at %.0f cm: it has the wheels %x off the ground, and by their lifts and landings "
                 "%x are",
                 s.s, s.airborne_mask, q.airborne));
    }
    if (is_forbidden_set(in_.model, q.airborne, m.is_climb())) {
      wrong(text("at %.0f cm: a set that is never lifted together is off the ground (%x)", s.s,
                 q.airborne));
    }
    if (s.b < s.b_lo - kSame || s.b > s.b_hi + kSame ||
        s.b_hi - s.b_lo < t_.min_corridor_cm - kSame) {
      wrong(text("at %.0f cm: the chassis at %.2f cm has the heights %.2f to %.2f (%.2f cm of them "
                 "at least)",
                 s.s, s.b, s.b_lo, s.b_hi, t_.min_corridor_cm));
    }
    if (!seat_reaches(s.seat_x)) {
      wrong(text("at %.0f cm: the seat is at %+.1f cm, out of its reach %+.1f to %+.1f", s.s,
                 s.seat_x, reach.x(), reach.y()));
    }
    pose(m, q, s.b, text("at %.0f cm", s.s), &s.margin);
    if (s.stop && k + 1 < num_) {
      // At rest here while the centre wheels and the chassis move to the next sample's.
      const ScheduleSample &to = plan_.samples[k + 1];
      for (int p = 1; p <= kDwellPoses; ++p) {
        const double a = static_cast<double>(p) / kDwellPoses;
        InstantQuery qd = q;
        for (int i = 0; i < n; ++i) {
          if (m.is_centre(i)) {
            qd.x[i] = lerp(s.x[m.side(i)], to.x[m.side(i)], a);
          }
        }
        // (The seat goes where such a pose needs it.)
        qd.seat_x = kFreeSeatX;
        pose(m, qd, lerp(s.b, to.b, a), text("at the planned stop at %.0f cm, re-posing", s.s));
      }
    }
  }
}

void Check::rates(const PlanModel &m) {
  const double cruise = max(1.0, static_cast<double>(t_.drive_speed));
  const double floor = clamp(static_cast<double>(t_.min_speed_fraction), 0.0, 1.0) * cruise;
  const double entry = max(0.0, in_.entry_speed_cm_s);
  const double accel = max(1.0, static_cast<double>(t_.acceleration));
  const double decel = max(1.0, static_cast<double>(t_.deceleration));
  const double lift = max(0.1, static_cast<double>(t_.base_height_speed));
  const double shift = max(0.1, static_cast<double>(t_.center_shift_speed));
  const double aft_share = max_aft_walk_per_cm_now(m.is_climb(), in_.model);
  const double rate = max(0.1, static_cast<double>(t_.tilt_rate_deg_per_sec));
  const double turn_accel = max(0.1, static_cast<double>(t_.tilt_accel_deg_per_sec2));
  const int k0 = clamp(round_to_int(plan_.level_from_s / ds_), 0, num_ - 1);
  std::vector<double> v(num_);
  std::vector<std::uint8_t> stop(num_);
  for (int k = 0; k < num_; ++k) {
    const ScheduleSample &s = plan_.samples[k];
    v[k] = s.v_drive;
    stop[k] = s.stop ? 1 : 0;
    if (s.v < 0.0 || s.v_drive < 0.0 || s.v_drive > s.v + kSame ||
        s.v > max(cruise, sqrt(max(0.0, entry * entry - 2.0 * decel * s.s))) + 0.01) {
      wrong(text("at %.0f cm: the speed is %.1f cm/s, timed at %.1f (the drive's %.1f at most)",
                 s.s, s.v, s.v_drive, cruise));
    }
  }
  for (int k = 0; k < num_; ++k) {
    const ScheduleSample &s = plan_.samples[k];
    const double dwell = curb::dwell_seconds(in_, m, plan_, k);
    if (s.stop && s.v > kStopSpeedCmS) {
      wrong(text("at %.0f cm: it is to stop, and drives at %.1f cm/s", s.s, s.v));
    }
    if (abs(s.dwell_seconds - dwell) > kSame * (1.0 + dwell)) {
      wrong(text("at %.0f cm: it rests for %.2f s, and has %.2f to", s.s, s.dwell_seconds, dwell));
    }
  }
  if (plan_.samples[0].v > entry + 0.01) {
    wrong(text("it begins at %.1f cm/s, and the robot moves at %.1f", plan_.samples[0].v, entry));
  }
  const int risen = risen_at(v, floor);
  const std::vector<std::uint8_t> near_stop = about_stops(v, stop, floor);
  Vec2d last_turn{};
  double last_dt = 0.0;
  for (int k = 0; k < num_; ++k) {
    const ScheduleSample &s = plan_.samples[k];
    // It can brake to there from the speed it moves at.
    if (s.v_drive < sqrt(max(0.0, entry * entry - 2.0 * decel * s.s)) - 0.01) {
      wrong(text("at %.0f cm: the robot cannot have braked to %.1f cm/s from the %.1f it moves at",
                 s.s, s.v_drive, entry));
    }
    if (k >= max(k0, risen) && !near_stop[k]) {
      if (v[k] <= kStopSpeedCmS + kSame) {
        wrong(text("at %.0f cm: it comes to rest (%.1f cm/s) with no stop planned", s.s, v[k]));
      } else if (!t_.allow_slow_crossing && v[k] < floor - kSame) {
        wrong(text("at %.0f cm: the speed is %.1f cm/s, under the floor %.1f", s.s, v[k], floor));
      }
    }
    if (k == 0) {
      continue;
    }
    const ScheduleSample &was = plan_.samples[k - 1];
    const double gained = s.v * s.v - was.v * was.v;
    if (gained > 2.0 * accel * ds_ + 0.01 || -gained > 2.0 * decel * ds_ + 0.01) {
      wrong(text("at %.0f cm: the speed goes from %.1f to %.1f cm/s in a sample, faster than the "
                 "drive's",
                 s.s, was.v, s.v));
    }
    // The base's turn, pitch and roll together; held through a planned stop.
    const double dt = ds_ / max(kMinTimingSpeed, 0.5 * (v[k] + v[k - 1]));
    const Vec2d turn = Vec2d(s.pitch_deg - was.pitch_deg, s.roll_deg - was.roll_deg) / dt;
    if ((s.stop || was.stop) && length(turn) * dt > 1e-9) {
      wrong(text("at %.0f cm: the tilt changes at a planned stop", s.s));
    }
    if (length(turn) > rate * (1.0 + kSame) + kSame) {
      wrong(text("at %.0f cm: the base turns %.2f deg/s (%.2f at most)", s.s, length(turn), rate));
    }
    if (k > 1) {
      const double change = length((turn - last_turn) / (0.5 * (dt + last_dt)));
      if (change > turn_accel * (1.0 + kSame) + kSame) {
        wrong(text("at %.0f cm: the base's turn changes by %.2f deg/s^2 (%.2f at most)", s.s,
                   change, turn_accel));
      }
    }
    last_turn = turn;
    last_dt = dt;
    if (k <= k0 || is_dwell(k)) {
      continue;
    }
    // What moves on the chassis, in the time from sample to sample at the faster of their speeds.
    const double least_dt = ds_ / max(kMinTimingSpeed, max(v[k], v[k - 1]));
    if (abs(s.b - was.b) > lift * least_dt + kSame) {
      wrong(text("at %.0f cm: the chassis' height changes %.1f cm/s (%.1f at most)", s.s,
                 abs(s.b - was.b) / least_dt, lift));
    }
    for (int i = 0; i < m.num_legs(); ++i) {
      if (!m.is_centre(i)) {
        continue;
      }
      const double walk = s.x[m.side(i)] - was.x[m.side(i)];
      const bool air = ((s.airborne_mask & was.airborne_mask) >> i) & 1u;
      const bool at_rest = near_stop[k] && near_stop[k - 1] && min(v[k], v[k - 1]) < 0.5 * floor;
      const double most_aft =
          air || at_rest ? shift * least_dt : min(shift * least_dt, aft_share * ds_);
      if (walk > shift * least_dt + kSame || -walk > most_aft + kSame) {
        wrong(text("at %.0f cm: the '%s' wheel walks %+.2f cm in a sample (%+.2f at most)", s.s,
                   name(i), walk, walk > 0.0 ? shift * least_dt : -most_aft));
      }
    }
  }
}

void Check::level_in(const PlanModel &m) {
  CrossingStart start;
  std::string why;
  if (!crossing_start(in_, m, ds_, start, why)) {
    wrong(why);
    return;
  }
  const LevelIn &level = start.level_in;
  if (plan_.level_in_seconds < level.seconds - kSame ||
      plan_.level_in_seconds > 2.0 * level.seconds + 1.0) {
    wrong(text("its level-in takes %.2f s, and the legs %.2f", plan_.level_in_seconds,
               level.seconds));
  }
  if (abs(plan_.level_in_latest_s - level.latest_s) > ds_) {
    wrong(text("its level-in must be done by %.1f cm, not by %.1f", level.latest_s,
               plan_.level_in_latest_s));
  }
  // The legs from where they stand to the first pose, in its time.
  const int k0 = clamp(round_to_int(plan_.level_from_s / ds_), 0, num_ - 1);
  const InstantResult first = m.evaluate(instant(m, k0), plan_.samples[k0].b, true);
  for (int i = 0; i < m.num_legs(); ++i) {
    const double move = first.leg_z[i] - in_.legs[i].measured.y();
    const double takes = s_curve_seconds(move, max(1.0, static_cast<double>(t_.leg_speed)),
                                         max(1.0, static_cast<double>(t_.leg_acceleration)));
    if (takes > plan_.level_in_seconds + kSame) {
      wrong(text("the '%s' leg moves %+.1f cm in the level-in, which takes %.2f s of its %.2f",
                 name(i), move, takes, plan_.level_in_seconds));
    }
  }
  // A stance with little to spare: levelled in standing still, at once, or at the speed it has.
  const bool begins_at_once = plan_.level_in_at_rest || plan_.level_in_at_once ||
                              plan_.hold_speed_through_level_in || plan_.level_in_from_s <= 0.0;
  if (level.stance_margin < static_cast<double>(t_.min_stability_margin) - kSame &&
      !begins_at_once) {
    wrong(text("the stance it begins in stands %.2f cm inside its wheels, and it drives on in it",
               level.stance_margin));
  }
  if (level.hold_speed && !plan_.hold_speed_through_level_in) {
    wrong(text("the stance it begins in stands %.2f cm inside its wheels braking, and it does not "
               "hold its speed",
               level.stance_margin));
  }
  for (int k = 0; plan_.hold_speed_through_level_in && k * ds_ <= plan_.level_from_s; ++k) {
    if (abs(plan_.samples[k].v - in_.entry_speed_cm_s) > 0.01) {
      wrong(text("at %.0f cm: it holds its speed through the level-in, and has %.1f cm/s of %.1f",
                 k * ds_, plan_.samples[k].v, in_.entry_speed_cm_s));
      break;
    }
  }
}

void Check::timing(const PlanModel &m) {
  const int n = m.num_legs();
  std::vector<double> x[2], b(num_), v(num_);
  for (int side = 0; side < 2; ++side) {
    x[side].resize(num_);
  }
  for (int k = 0; k < num_; ++k) {
    b[k] = plan_.samples[k].b;
    x[0][k] = plan_.samples[k].x[0];
    x[1][k] = plan_.samples[k].x[1];
    v[k] = plan_.samples[k].v_drive;
  }
  const PlanPaths paths{{x[0], x[1]}, b, true, ds_};
  // The time the plan has from travel a to travel z (s), its planned stops' included.
  auto seconds = [&](double a, double z) {
    double sum = 0.0;
    for (int k = max(0, floor_to_int(a / ds_)); k + 1 < num_ && k * ds_ < z; ++k) {
      const double from = max(a, k * ds_), to = min(z, (k + 1) * ds_);
      sum += (to - from) / max(kMinTimingSpeed, 0.5 * (v[k] + v[k + 1]));
      sum += plan_.samples[k].stop && a <= k * ds_ ? plan_.samples[k].dwell_seconds : 0.0;
    }
    return sum;
  };
  for (int i = 0; i < n; ++i) {
    const WheelPlan &w = plan_.wheels[i];
    const WheelMove g = wheel_move(in_, m, i, w.d_up, w.d_down, paths);
    // (Its window by the plan's own paths, a sample or two either side for how they were found.)
    if (abs(w.s_clear - g.k_up * ds_) > 2.0 * ds_ || abs(w.s_land - g.k_down * ds_) > 2.0 * ds_) {
      wrong(text("the '%s' wheel is in its window from %.1f to %.1f cm, not from %.1f to %.1f",
                 name(i), g.k_up * ds_, g.k_down * ds_, w.s_clear, w.s_land));
      continue;
    }
    // The fastest it is driven while the wheel comes down: the less time it has before the landing.
    double landing = 0.0;
    for (int k = clamp(round_to_int(g.s_drop_from / ds_), 0, g.k_down); k <= g.k_down; ++k) {
      landing = max(landing, v[k]);
    }
    if (!w.held_from_start) {
      if (w.s_lift_start < plan_.level_from_s - ds_) {
        wrong(text("the '%s' wheel lifts at %.1f cm, before the level-in is done at %.1f", name(i),
                   w.s_lift_start, plan_.level_from_s));
      }
      const double over =
          rising_clearance(m, i, g, w.d_up, w.s_lift_start,
                           w.lift_speed > 0.0 ? w.lift_speed : g.speed_up, v, paths);
      if (const double least = kRisingShare * t_.swing_clearance; over < least - kSame) {
        wrong(text("the '%s' wheel, lifted at %.1f cm, comes over the edge with %.2f cm to spare "
                   "(%.2f at least)",
                   name(i), w.s_lift_start, over, least));
      }
    }
    const double needs = landing_seconds(g, landing, m.preload(i), t_, ds_);
    const double has = seconds(w.s_land, w.s_down);
    if (has < needs - kLandingSlackSeconds) {
      wrong(text("the '%s' wheel is down %.2f s after its window, and takes %.2f", name(i), has,
                 needs));
    }
  }
}
} // namespace

PlanCheck check_plan(const PlannerInput &in, const CurbSchedule &plan) {
  PlanCheck out;
  if (const std::string bad = problem(in); !bad.empty() || !in.terrain.valid) {
    out.num_wrong = 1;
    out.wrong.push_back(bad.empty() ? "there is no terrain it crosses" : bad);
    return out;
  }
  // As the plan has it: from its origin, the seat at the height it was planned at.
  PlannerInput asked = in;
  if (plan.seat_fallback && in.seat_fallback.set) {
    asked.model.seat.height_cm = in.seat_fallback.height_cm;
    asked.model.seat.x_range = in.seat_fallback.x_range;
  }
  // (None of it is called check: to Unreal, which this is compiled in too, that is a macro.)
  Check its_form(asked, plan, out);
  if (!its_form.form()) {
    return out;
  }
  at_plan_origin(asked, plan);
  const PlanModel m(asked);
  Check rest(asked, plan, out);
  rest.poses(m);
  rest.rates(m);
  rest.level_in(m);
  rest.timing(m);
  return out;
}

} // namespace rammp::curb
