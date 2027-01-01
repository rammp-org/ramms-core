#include "rammp_curb/check_plan.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "rammp_curb/executor.hpp"
#include "rammp_curb/plan_parts.hpp"
#include "rammp_curb/run_stats.hpp"
#include "rammp_curb/speed_law.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
namespace {
/** What a sum over a plan may be off by and still be the same number. */
constexpr double kSame = 1e-6;
/** What a figure the plan gives of itself may be off by (cm). */
constexpr double kFigureCm = 0.05;
/** The most samples a plan is looked at for, and the finest and the coarsest they may be (cm). */
constexpr int kMostSamples = 20000;
constexpr double kLeastSampleCm = 0.1;
constexpr double kMostSampleCm = 2.0;
/** How far apart planned stops are at the least (cm): next to each other, it never leaves the first. */
constexpr double kStopsApartCm = 3.0;
/** The rounds in which the robot is stood on its terrain (stood_on_its_terrain). */
constexpr int kStandRounds = 6;
/** How far apart (cm) the wheels it stands on are for its lean to be taken from them. */
constexpr double kStandApartCm = 15.0;
/** A planned stop's re-pose is looked at in this many poses. */
constexpr int kDwellPoses = 8;
/** The share of swing_clearance a wheel on its way up is over the edge by, at the least. */
constexpr double kRisingShare = 0.4;
/** The slowest a lift may be eased to (cm/s), and the longest it may begin before it need (s). */
constexpr double kLeastLiftSpeed = 4.0;
constexpr double kMostEarlySeconds = 3.0;
/** How far (cm) past its window a wheel may be set down, or short of it be clear. */
constexpr double kMostWindowPadCm = 10.0;
/** The longest (s) one wheel's lift, landing or loading is taken to last. */
constexpr double kMostSeconds = 60.0;
/** How far (cm) behind the plan the seat may be, following it as fast as it shifts. */
constexpr double kSeatBehindCm = 1.0;
/**
 * How far under what the seat's shift slows the drive to a plan may be timed at: this share of it,
 * less so much (cm/s).
 */
constexpr double kDriveShare = 0.65;
constexpr double kDriveOffCmS = 1.0;
/** The planned crossing's time may be off by this share, and as many seconds. */
constexpr double kSecondsShare = 0.25;
constexpr double kSecondsOff = 1.0;
/**
 * How near the plan ends to how it leaves the robot: its chassis to the middle of the heights its
 * legs have there, its centre wheels to where they stood before (cm), its base to level (deg).
 */
constexpr double kEndHeightCm = 3.0;
constexpr double kEndWalkCm = 2.0;
constexpr double kEndTiltDeg = 0.5;
/** A centre wheel too slow to get there goes this share of its pace, for this long at the least. */
constexpr double kEndWalkShare = 0.8;
constexpr double kHomeSeconds = 1.5;
/** What a landing's time may be short of what the leg takes (s). */
constexpr double kLandingSlackSeconds = 0.1;
/** What a lift's or a landing's own time may be off by from the travel it is planned over (s). */
constexpr double kTimesSlackSeconds = 0.25;
/** The longest a wheel takes load for (s). */
constexpr double kMostLoadSeconds = 1.0;
/** How long a plan may drive under the floor speed as it sets off, and as long for every stop (s). */
constexpr double kMostCreepSeconds = 4.0;
/** While a wheel lands and takes load, the chassis goes up and down no faster than this share. */
constexpr double kMostLandingHeightShare = 0.4;
/**
 * How long a rehearsal may last (s): this and twice the planned crossing, as the crossing's own time
 * limit is, and no longer than so much.
 */
constexpr double kRehearsedSeconds = 30.0;
constexpr double kMostRehearsedSeconds = 300.0;
/** How far (cm) a robot being levelled in may stand under the margin its stance has. */
constexpr double kStanceSlackCm = 1.0;
/** How far (cm) a plan may go on past where every crossing planned here ends. */
constexpr double kMostRunOnCm = 100.0;

/** Whether two findings are one, but for the numbers in them. */
bool same_but_numbers(std::string_view a, std::string_view b) {
  auto next = [](std::string_view text, std::size_t &at) {
    while (at < text.size() && std::string_view("0123456789+-.").find(text[at]) != text.npos) {
      ++at;
    }
    return at < text.size() ? text[at++] : '\0';
  };
  for (std::size_t i = 0, j = 0;;) {
    const char p = next(a, i), q = next(b, j);
    if (p != q) {
      return false;
    }
    if (p == '\0') {
      return true;
    }
  }
}

class Check {
public:
  /** from_s: what the plan has short of there (cm) is not looked at. */
  Check(const PlannerInput &in, const CurbSchedule &plan, PlanCheck &out,
        double from_s = std::numeric_limits<double>::lowest())
      : in_(in)
      , plan_(plan)
      , t_(in.tuning)
      , num_(count(plan.samples))
      , ds_(plan.sample_cm)
      , from_s_(from_s)
      , out_(out) {}

  /** Whether it is a plan at all: nothing else can be asked of one that is not. */
  bool form();
  void poses(const PlanModel &m);
  /** How it leaves the robot: what is left to do then is done at once, standing or driven off. */
  void end(const PlanModel &m);
  void rates(const PlanModel &m);
  /** The seat's way, and the speed the plan is timed at under it. */
  void seat();
  void timing(const PlanModel &m);
  /** The level-in, against what the stance the robot stands in asks for. */
  void level_in(const PlanModel &m);
  /** What it says of itself, against its samples. */
  void totals();

private:
  void wrong(std::string what) {
    ++out_.num_wrong;
    if (count(out_.wrong) < PlanCheck::kMostSaid &&
        !any_of(out_.wrong,
                [&](const std::string &said) { return same_but_numbers(said, what); })) {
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
  /**
   * A pose of the plan's, to stand least (cm) inside its wheels: what is wrong with it said as
   * what's; margin, the plan's own of it.
   */
  void pose(const PlanModel &m, const InstantQuery &q, double b, double least,
            const std::string &what, const double *margin = nullptr);
  /** The robot at rest at sample k, a planned stop, on its way to the next sample's pose. */
  void re_pose(const PlanModel &m, int k, const InstantQuery &q);
  void wheel_form(int i);

  const PlannerInput &in_;
  const CurbSchedule &plan_;
  const Tuning &t_;
  const int num_;
  const double ds_;
  const double from_s_;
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
               plan_.level_in_seconds, plan_.level_in_from_s, plan_.level_in_latest_s) ||
      !numbers(plan_.v_floor, plan_.planned_max_tilt_deg, plan_.planned_tilt_deg,
               plan_.tilt_range_cm, plan_.min_margin, plan_.narrowest_corridor_cm,
               plan_.planned_crossing_seconds, plan_.approach_margin_cm,
               plan_.level_in_margin_cm)) {
    wrong("it has a number that is none");
    return false;
  }
  if (!(ds_ >= kLeastSampleCm) || ds_ > kMostSampleCm) {
    wrong(text("its samples are %.3g cm apart (%.1f to %.0f)", ds_, kLeastSampleCm, kMostSampleCm));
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
  // (Down and loaded within half a sample of each other: see travel_after.)
  if (!(0.0 <= w.s_lift_start && w.s_lift_start <= w.s_clear && w.s_clear <= w.s_land &&
        w.s_land <= w.s_down && w.s_down <= w.s_loaded + 0.5 * ds_ && w.s_down <= end &&
        w.s_loaded <= end)) {
    wrong(text("the '%s' wheel's lift, window, landing and load are out of order: %.1f, %.1f, "
               "%.1f, %.1f, %.1f cm of %.1f",
               name(i), w.s_lift_start, w.s_clear, w.s_land, w.s_down, w.s_loaded, end));
  }
  if (!(w.t_lift >= 0.0 && w.t_ease >= 0.0 && w.t_ease <= w.t_lift && w.t_lift_min >= 0.0 &&
        w.t_lift_min <= w.t_lift + kSame && w.t_plant >= 0.0 && w.t_load >= 0.0 &&
        max(w.t_lift, max(w.t_plant, w.t_load)) <= kMostSeconds)) {
    wrong(
        text("the '%s' wheel's times are none it can have: %.2f s to lift (%.2f of it eased, %.2f "
             "at the least), %.2f to come down, %.2f to take load",
             name(i), w.t_lift, w.t_ease, w.t_lift_min, w.t_plant, w.t_load));
  }
  if (w.lift_speed != 0.0 && !(w.lift_speed >= kLeastLiftSpeed)) {
    wrong(text("the '%s' wheel's lift is eased to %.2f cm/s (%.0f at the least)", name(i),
               w.lift_speed, kLeastLiftSpeed));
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

void Check::pose(const PlanModel &m, const InstantQuery &q, double b, double least,
                 const std::string &what, const double *margin) {
  const InstantResult r = m.evaluate(q, b, true);
  if (margin && abs(*margin - r.margin) > kFigureCm) {
    wrong(text("%s: the margin is %.2f cm, and it says %.2f", what, r.margin, *margin));
  }
  if (!r.reach) {
    wrong(text("%s: a leg cannot reach", what));
  } else if (!(r.margin >= least - kSame)) {
    wrong(text("%s: the margin is %.2f cm (%.1f at least)", what, r.margin, least));
  } else if (!(b >= r.lo - kSame && b <= r.hi + kSame)) {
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
    if (s.s < from_s_) {
      continue;
    }
    const InstantQuery q = instant(m, k);
    if (const double tilt = inclination_deg(s.pitch_deg, s.roll_deg); tilt > most + kSame) {
      wrong(text("at %.0f cm: the base is inclined %.2f deg (%.2f at most)", s.s, tilt, most));
    }
    if (s.approach != (k < k0)) {
      wrong(text("at %.0f cm: the level-in is %s there, and ends at %.1f", s.s,
                 s.approach ? "not done" : "done", plan_.level_from_s));
    }
    if (k < k0) {
      // (The level-in goes from the stance, which it is in where it begins, towards the pose the plan
      // has here, more and more of it: held to what the stance is.)
      if (s.s > plan_.level_in_from_s + kSame) {
        pose(m, q, s.b, min(t_.min_stability_margin, t_.min_live_stability_margin_cm),
             text("at %.0f cm, levelling in", s.s));
      }
      if (abs(s.seat_x - plan_.samples[k0].seat_x) > kSame) {
        wrong(text("at %.0f cm: the seat is at %+.1f cm before the level-in is done, and at %+.1f "
                   "once it is",
                   s.s, s.seat_x, plan_.samples[k0].seat_x));
      }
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
    if (!(s.b >= s.b_lo - kSame && s.b <= s.b_hi + kSame &&
          s.b_hi - s.b_lo >= t_.min_corridor_cm - kSame)) {
      wrong(text("at %.0f cm: the chassis at %.2f cm has the heights %.2f to %.2f (%.2f cm of them "
                 "at least)",
                 s.s, s.b, s.b_lo, s.b_hi, t_.min_corridor_cm));
    }
    if (!seat_reaches(s.seat_x)) {
      wrong(text("at %.0f cm: the seat is at %+.1f cm, out of its reach %+.1f to %+.1f", s.s,
                 s.seat_x, reach.x(), reach.y()));
    }
    pose(m, q, s.b, t_.min_stability_margin, text("at %.0f cm", s.s), &s.margin);
    // Its heights are the robot's, as far as it says (the seat where each wants it).
    for (const double b : {s.b_lo, s.b_hi}) {
      InstantQuery at = q;
      at.seat_x = kFreeSeatX;
      InstantResult r = m.evaluate(at, s.b, true);
      m.pose_at(at, b, r);
      if (!(r.reach && r.margin >= t_.min_stability_margin - kFigureCm)) {
        wrong(text("at %.0f cm: it says the robot stands at %.2f cm, where %s", s.s, b,
                   r.reach ? text("its margin is %.2f", r.margin) : "a leg cannot reach"));
      }
    }
    if (s.stop && k + 1 < num_) {
      re_pose(m, k, q);
    }
  }
}

void Check::re_pose(const PlanModel &m, int k, const InstantQuery &q) {
  // The centre wheels, the chassis and the seat all set off at once, each as fast as it goes; the
  // robot drives on once the first two are there.
  const ScheduleSample &s = plan_.samples[k], &to = plan_.samples[k + 1];
  const double lift = max(0.1, static_cast<double>(t_.base_height_speed));
  const double shift = max(0.1, static_cast<double>(t_.center_shift_speed));
  const Vec2d seat = seat_speeds(in_.model.seat);
  double seconds = abs(to.b - s.b) / lift;
  for (int i = 0; i < m.num_legs(); ++i) {
    if (m.is_centre(i)) {
      seconds = max(seconds, abs(to.x[m.side(i)] - s.x[m.side(i)]) / shift);
    }
  }
  if (in_.model.seat.shifts()) {
    seconds = max(seconds, abs(to.seat_x - s.seat_x) / max(0.1, min(seat.x(), seat.y())));
  }
  auto toward = [](double from, double end, double by) {
    return from + clamp(end - from, -by, by);
  };
  for (int p = 1; p <= kDwellPoses; ++p) {
    const double time = min(seconds, kMostSeconds) * p / kDwellPoses;
    InstantQuery at = q;
    for (int i = 0; i < m.num_legs(); ++i) {
      if (m.is_centre(i)) {
        at.x[i] = toward(s.x[m.side(i)], to.x[m.side(i)], shift * time);
      }
    }
    if (in_.model.seat.shifts()) {
      at.seat_x = toward(s.seat_x, to.seat_x, (to.seat_x < s.seat_x ? seat.y() : seat.x()) * time);
    }
    pose(m, at, toward(s.b, to.b, lift * time), t_.min_stability_margin,
         text("at the planned stop at %.0f cm, re-posing", s.s));
  }
}

void Check::end(const PlanModel &m) {
  const ScheduleSample &s = plan_.samples.back();
  const Vec2d heights = standing_heights(m, instant(m, num_ - 1), s.b, t_.min_stability_margin);
  if (const double off = s.b - 0.5 * (heights.x() + heights.y()); abs(off) > kEndHeightCm) {
    wrong(text("it ends with the chassis %+.1f cm from the middle of the heights its legs have "
               "there (%.0f at most)",
               off, kEndHeightCm));
  }
  if (const double tilt = inclination_deg(s.pitch_deg, s.roll_deg); tilt > kEndTiltDeg) {
    wrong(text("it ends with the base inclined %.2f deg (%.1f at most)", tilt, kEndTiltDeg));
  }
  // Its centre wheels home -- or, ones too slow for that, as near as they get from where they are as
  // the last wheel takes its load, in the time the plan has left (kHomeSeconds at the least: one
  // that stops short of that is not done).
  double last = 0.0;
  for (const WheelPlan &w : plan_.wheels) {
    last = max(last, w.s_loaded);
  }
  const int k_last = clamp(ceil_to_int(last / ds_), 0, num_ - 1);
  const double shift = max(0.1, static_cast<double>(t_.center_shift_speed));
  const double aft = max_aft_walk_per_cm_now(m.is_climb(), in_.model);
  for (int i = 0; i < m.num_legs(); ++i) {
    if (!m.is_centre(i)) {
      continue;
    }
    const double home = in_.legs[i].measured.x(), off = s.x[m.side(i)] - home;
    double walked = 0.0;
    for (int k = k_last + 1; k < num_; ++k) {
      const double step = ds_ * shift / max(kMinTimingSpeed, plan_.samples[k].v_drive);
      walked += off > 0.0 ? min(step, aft * ds_) : step;
    }
    const double left = abs(plan_.samples[k_last].x[m.side(i)] - home) -
                        kEndWalkShare * max(walked, shift * kHomeSeconds);
    if (abs(off) > max(kEndWalkCm, left)) {
      wrong(text("it ends with the '%s' wheel %+.1f cm from where it stood (%.1f at most)", name(i),
                 off, max(kEndWalkCm, left)));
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
  double stopped_at = -std::numeric_limits<double>::max();
  for (int k = 0; k < num_; ++k) {
    const ScheduleSample &s = plan_.samples[k];
    const double dwell = curb::dwell_seconds(in_, m, plan_, k);
    if (s.stop && (k < k0 || k + 1 == num_ || s.s - stopped_at < kStopsApartCm - kSame)) {
      wrong(text("at %.0f cm: a planned stop %s", s.s,
                 k < k0          ? "before the level-in is done"
                 : k + 1 == num_ ? "at the end, with nothing to go on to"
                                 : text("%.0f cm past another (%.0f at the least)",
                                        s.s - stopped_at, kStopsApartCm)));
    }
    stopped_at = s.stop ? s.s : stopped_at;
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
  // (Smoothed over speed_smoothing_cm, its rise from rest is steeper than the drive's -- the
  // robot is there later than planned, and nothing is begun sooner for it -- and its slowing down by
  // a little.)
  const bool smoothed = t_.speed_smoothing_cm > 0.0f;
  const double rise = (smoothed ? 2.0 : 1.0) * accel, fall = (smoothed ? 1.1 : 1.0) * decel;
  const std::vector<std::uint8_t> near_stop = about_stops(v, stop, floor);
  // Under the floor only as it sets off and about a planned stop, and not for long.
  const int risen = risen_at(v, floor);
  double creeps = 0.0;
  int num_stops = 0;
  for (int k = 1; k < num_; ++k) {
    creeps += v[k] < floor - 0.01 ? ds_ / max(kMinTimingSpeed, 0.5 * (v[k] + v[k - 1])) : 0.0;
    num_stops += stop[k];
  }
  if (const double most = kMostCreepSeconds * (1 + num_stops);
      !t_.allow_slow_crossing && creeps > most) {
    wrong(text("it creeps, under the floor of %.1f cm/s, for %.0f s (%.0f at most, with %d planned "
               "stops)",
               floor, creeps, most, num_stops));
  }
  Vec2d last_turn{};
  double last_dt = 0.0;
  for (int k = 0; k < num_; ++k) {
    const ScheduleSample &s = plan_.samples[k];
    // It can brake to there from the speed it moves at.
    if (s.v_drive < sqrt(max(0.0, entry * entry - 2.0 * decel * s.s)) - 0.01) {
      wrong(text("at %.0f cm: the robot cannot have braked to %.1f cm/s from the %.1f it moves at",
                 s.s, s.v_drive, entry));
    }
    if (!t_.allow_slow_crossing && k >= max(k0, risen) && !near_stop[k] && v[k] < floor - 0.01) {
      wrong(text("at %.0f cm: the speed is %.1f cm/s, under the floor %.1f", s.s, v[k], floor));
    }
    if (k == 0) {
      continue;
    }
    if (!s.stop && !(min(s.v, s.v_drive) >= kMinTimingSpeed - kSame)) {
      wrong(text("at %.0f cm: it stands (%.2f cm/s) with no stop planned there, for ever", s.s,
                 min(s.v, s.v_drive)));
    }
    const ScheduleSample &was = plan_.samples[k - 1];
    const double gained = s.v * s.v - was.v * was.v;
    if (gained > 2.0 * rise * ds_ + 0.01 || -gained > 2.0 * fall * ds_ + 0.01) {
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
    if (is_dwell(k)) {
      continue;
    }
    // What moves on the chassis, in the time from sample to sample at the faster of their speeds.
    const double least_dt = ds_ / max(kMinTimingSpeed, max(v[k], v[k - 1]));
    if (k > k0 && abs(s.b - was.b) > lift * least_dt + kSame) {
      wrong(text("at %.0f cm: the chassis' height changes %.1f cm/s (%.1f at most)", s.s,
                 abs(s.b - was.b) / least_dt, lift));
    }
    const bool landing = any_of(plan_.wheels, [&](const WheelPlan &w) {
      return was.s >= w.s_down && s.s <= w.s_loaded + 0.5 * kLandingSettleSeconds * v[k];
    });
    if (k > k0 && landing && abs(s.b - was.b) > kMostLandingHeightShare * lift * least_dt + kSame) {
      wrong(text("at %.0f cm: the chassis goes up or down at %.1f cm/s as a wheel takes load (%.1f "
                 "at most)",
                 s.s, abs(s.b - was.b) / least_dt, kMostLandingHeightShare * lift));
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

void Check::seat() {
  const ModelSeat &seat = in_.model.seat;
  if (!seat.shifts()) {
    for (int k = 0; k < num_; ++k) {
      if (const ScheduleSample &s = plan_.samples[k]; abs(s.v_drive - s.v) > kSame) {
        wrong(text("at %.0f cm: it is timed at %.1f cm/s and driven at %.1f", s.s, s.v_drive, s.v));
      }
    }
    return;
  }
  // Its way, followed as fast as it shifts at the speed the plan is driven at, a stop's rest
  // included.
  const Vec2d speed = seat_speeds(seat);
  const int k0 = clamp(round_to_int(plan_.level_from_s / ds_), 0, num_ - 1);
  double at = plan_.samples[k0].seat_x, behind = 0.0, where = 0.0;
  bool moves = false;
  for (int k = k0 + 1; k < num_; ++k) {
    const ScheduleSample &s = plan_.samples[k], &was = plan_.samples[k - 1];
    const double dt = ds_ / max(kMinTimingSpeed, max(s.v_drive, was.v_drive)) + was.dwell_seconds;
    at += clamp(s.seat_x - at, -speed.y() * dt, speed.x() * dt);
    where = abs(s.seat_x - at) > behind ? s.s : where;
    behind = max(behind, abs(s.seat_x - at));
    moves = moves || abs(s.seat_x - was.seat_x) > kFigureCm;
  }
  if (behind > kSeatBehindCm) {
    wrong(
        text("at %.0f cm: the seat, shifting at %.0f cm/s forward and %.0f aft, is %.1f cm behind "
             "where it is planned (%.0f at most)",
             where, speed.x(), speed.y(), behind, kSeatBehindCm));
  }
  if (moves && !plan_.seat_planned) {
    wrong("its seat shifts, and not as it is planned to (seat_planned)");
  }
  // Timed slower than it is driven only where the seat's forward shift slows the drive, and on the
  // way down to that speed and up from it.
  const double cruise = max(1.0, static_cast<double>(t_.drive_speed));
  const double floor = clamp(static_cast<double>(t_.min_speed_fraction), 0.0, 1.0) * cruise;
  const double accel = max(1.0, static_cast<double>(t_.acceleration));
  const double decel = max(1.0, static_cast<double>(t_.deceleration));
  std::vector<double> least(num_);
  const double slowed = max(floor, cruise - min(speed.x(), max(0.0, seat.fore_slow_down_cm_s)));
  // (Smoothed, the drive slows ahead of the shift and after it: over the length twice, the least over
  // it and the mean of that.)
  const int smoothed = ceil_to_int(max(0.0, static_cast<double>(t_.speed_smoothing_cm)) / ds_);
  for (int k = 0; k < num_; ++k) {
    bool forward = false;
    for (int j = max(1, k - 2 - smoothed); j <= min(num_ - 1, k + 3 + smoothed); ++j) {
      forward = forward || plan_.samples[j].seat_x - plan_.samples[j - 1].seat_x > kSame;
    }
    least[k] = min(plan_.samples[k].v,
                   forward && seat.fore_slow_down_cm_s > 0.0 ? slowed : plan_.samples[k].v);
  }
  for (int k = 1; k < num_; ++k) {
    least[k] = min(least[k], sqrt(least[k - 1] * least[k - 1] + 2.0 * accel * ds_));
  }
  for (int k = num_ - 2; k >= 0; --k) {
    least[k] = min(least[k], sqrt(least[k + 1] * least[k + 1] + 2.0 * decel * ds_));
  }
  for (int k = 0; k < num_; ++k) {
    if (const ScheduleSample &s = plan_.samples[k];
        s.v_drive < kDriveShare * least[k] - kDriveOffCmS) {
      wrong(text("at %.0f cm: it is timed at %.1f cm/s and driven at %.1f (the seat's shift slows "
                 "it to %.1f)",
                 s.s, s.v_drive, s.v, least[k]));
    }
  }
}

void Check::totals() {
  int stops = 0;
  double tilt = 0.0, margin = std::numeric_limits<double>::max(), corridor = margin;
  for (const ScheduleSample &s : plan_.samples) {
    stops += s.stop ? 1 : 0;
    tilt = max(tilt, inclination_deg(s.pitch_deg, s.roll_deg));
    margin = s.approach ? margin : min(margin, s.margin);
    corridor = s.approach ? corridor : min(corridor, s.b_hi - s.b_lo);
  }
  if (plan_.planned_stops != stops || abs(plan_.planned_max_tilt_deg - tilt) > kFigureCm ||
      abs(plan_.min_margin - margin) > kFigureCm ||
      abs(plan_.narrowest_corridor_cm - corridor) > kFigureCm) {
    wrong(
        text("it says %d stops, %.2f deg, a margin of %.2f cm and a corridor of %.2f, and has %d, "
             "%.2f, %.2f and %.2f",
             plan_.planned_stops, plan_.planned_max_tilt_deg, plan_.min_margin,
             plan_.narrowest_corridor_cm, stops, tilt, margin, corridor));
  }
  // (What is watched for a crossing that does not end is watched by this.)
  const double seconds = crossing_seconds(plan_);
  if (const double off = abs(plan_.planned_crossing_seconds - seconds);
      off > kSecondsShare * seconds + kSecondsOff) {
    wrong(text("it says the crossing takes %.1f s, and it takes %.1f",
               plan_.planned_crossing_seconds, seconds));
  }
}

void Check::level_in(const PlanModel &m) {
  CrossingStart start;
  std::string why;
  if (!crossing_start(in_, m, ds_, start, why)) {
    wrong(why);
    return;
  }
  if (const double most = (start.num_samples - 1) * ds_ + kMostRunOnCm;
      plan_.samples.back().s > most) {
    wrong(text("it goes on for %.0f cm, and the crossing is over by %.0f", plan_.samples.back().s,
               most));
  }
  // The robot's own: how it stands says when it has to be level, and how it gets there.
  const LevelIn &level = start.level_in;
  std::vector<double> v(num_);
  for (int k = 0; k < num_; ++k) {
    v[k] = plan_.samples[k].v_drive;
  }
  const double begins = level_in_begins(in_, level, v, ds_);
  if (abs(plan_.level_in_seconds - level.seconds) > kSame ||
      abs(plan_.level_from_s - level.end_s) > kSame ||
      abs(plan_.level_in_latest_s - level.latest_s) > kSame ||
      abs(plan_.level_in_from_s - begins) > ds_) {
    wrong(
        text("its level-in is from %.1f to %.1f cm in %.2f s (by %.1f), and the robot's from %.1f "
             "to %.1f in %.2f (by %.1f)",
             plan_.level_in_from_s, plan_.level_from_s, plan_.level_in_seconds,
             plan_.level_in_latest_s, begins, level.end_s, level.seconds, level.latest_s));
  }
  if (plan_.level_in_at_rest != level.at_rest || plan_.level_in_at_once != level.at_once ||
      plan_.hold_speed_through_level_in != level.hold_speed) {
    auto how = [](bool at_rest, bool at_once, bool hold_speed) {
      return at_rest      ? "standing still"
             : hold_speed ? "at its speed"
             : at_once    ? "at once"
                          : "on the way";
    };
    wrong(text(
        "the stance it begins in stands %.2f cm inside its wheels: it is levelled in %s, not "
        "%s",
        level.stance_margin, how(level.at_rest, level.at_once, level.hold_speed),
        how(plan_.level_in_at_rest, plan_.level_in_at_once, plan_.hold_speed_through_level_in)));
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
  if (plan_.touch_carries && !rear_lift_at_centre_touchdown_on(m.is_climb(), in_.model)) {
    wrong("it takes a centre wheel to carry as it touches down, and here one does once it has "
          "taken load (Curb.RearLiftAtCentreTouchdown)");
  }
  std::vector<double> x[2], b(num_), v(num_), rests(num_);
  for (int side = 0; side < 2; ++side) {
    x[side].resize(num_);
  }
  for (int k = 0; k < num_; ++k) {
    b[k] = plan_.samples[k].b;
    x[0][k] = plan_.samples[k].x[0];
    x[1][k] = plan_.samples[k].x[1];
    v[k] = plan_.samples[k].v_drive;
    rests[k] = plan_.samples[k].dwell_seconds;
  }
  const PlanPaths paths{{x[0], x[1]}, b, true, ds_, rests};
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
    // (Up already from where it is looked at, its landing is still to come.)
    const bool lifts = w.s_lift_start >= from_s_, lands = w.s_land >= from_s_;
    if (!lifts && !lands && w.s_down < from_s_) {
      continue;
    }
    const WheelMove g = wheel_move(in_, m, i, w.d_up, w.d_down, paths);
    // (Its window by the plan's own paths, a sample or two either side for how they were found.)
    const double early = g.k_up * ds_ - w.s_clear, late = w.s_land - g.k_down * ds_;
    if ((lifts && (early < -2.0 * ds_ || early > kMostWindowPadCm)) ||
        (lands && (late < -2.0 * ds_ || late > kMostWindowPadCm))) {
      wrong(text("the '%s' wheel is in its window from %.1f to %.1f cm, not from %.1f to %.1f",
                 name(i), g.k_up * ds_, g.k_down * ds_, w.s_clear, w.s_land));
      continue;
    }
    // The fastest it is driven while the wheel comes down: the less time it has before the landing.
    double landing = 0.0;
    for (int k = clamp(round_to_int(g.s_drop_from / ds_), 0, g.k_down); k <= g.k_down; ++k) {
      landing = max(landing, v[k]);
    }
    if (lifts && !w.held_from_start) {
      if (const std::uint32_t missing = landings_needed(in_, m, plan_, i) & ~w.must_be_down_mask) {
        wrong(text("the '%s' wheel's lift does not wait for landings it needs (%x)", name(i),
                   missing));
      }
      if (const std::uint32_t over = w.touch_suffices_mask & ~touch_suffices_for(m, plan_, i)) {
        wrong(
            text("the '%s' wheel's lift waits only for a touch where it is to wait for a load (%x)",
                 name(i), over));
      }
      if (w.s_lift_start < plan_.level_from_s - ds_) {
        wrong(text("the '%s' wheel lifts at %.1f cm, before the level-in is done at %.1f", name(i),
                   w.s_lift_start, plan_.level_from_s));
      }
      const double speed = w.lift_speed > 0.0 ? min(w.lift_speed, g.speed_up) : g.speed_up;
      const Rising up = rising(m, i, g, w.d_up, w.s_lift_start, speed, v, paths);
      if (const double least = kRisingShare * t_.swing_clearance;
          !(up.over_edge >= least - kSame)) {
        wrong(text("the '%s' wheel, lifted at %.1f cm, comes over the edge with %.2f cm to spare "
                   "(%.2f at least)",
                   name(i), w.s_lift_start, up.over_edge, least));
      }
      if (!(up.over_ground >= -kMostPropCm)) {
        wrong(text("the '%s' wheel, lifted at %.1f cm, holds the chassis %.1f cm up as that comes "
                   "down (%.0f at most)",
                   name(i), w.s_lift_start, -up.over_ground, kMostPropCm));
      }
      // The time it is planned over, by which the executor begins it too, and by which it is late.
      const double fastest = *std::max_element(v.begin() + g.k_up, v.begin() + g.k_down + 1);
      const double lead = lift_lead_seconds(g, {fastest, fastest}, speed, t_, ds_);
      const double shortest = lift_lead_seconds(g, {fastest, fastest}, g.speed_up, t_, ds_);
      const double ahead = seconds(w.s_lift_start, w.s_clear);
      if (w.t_lift < lead - kTimesSlackSeconds || w.t_lift_min < shortest - kTimesSlackSeconds ||
          abs(w.t_lift - w.t_ease - w.t_lift_min) > kTimesSlackSeconds) {
        wrong(text("the '%s' wheel's lift is given %.2f s (%.2f at the least, and %.2f eased), and "
                   "takes %.2f (%.2f at its fastest)",
                   name(i), w.t_lift, w.t_lift_min, w.t_ease, lead, shortest));
      }
      if (w.t_lift >
          max(lead, brake_lead_seconds(fastest, kDriveLagSeconds, t_)) + kMostEarlySeconds) {
        wrong(text("the '%s' wheel's lift is begun %.1f s ahead, and takes %.1f", name(i), w.t_lift,
                   lead));
      }
      // (One that would begin before the robot is level begins once it is.)
      if (w.t_lift > ahead + kTimesSlackSeconds && w.s_lift_start > plan_.level_from_s + ds_) {
        wrong(text("the '%s' wheel's lift is begun at %.1f cm, %.2f s ahead, and by its own time "
                   "%.2f",
                   name(i), w.s_lift_start, ahead, w.t_lift));
      }
    }
    const double needs = landing_seconds(g, landing, m.preload(i), t_, ds_);
    if (!lands) {
      // (Out of its window by then, and not down yet: what it is given for that, which is how long the
      // executor takes.)
      if (w.t_plant < needs - kTimesSlackSeconds || w.t_load > kMostLoadSeconds) {
        wrong(text("the '%s' wheel's landing is given %.2f s and its load %.2f, and it takes %.2f",
                   name(i), w.t_plant, w.t_load, needs));
      }
      continue;
    }
    const double has = seconds(w.s_land, w.s_down);
    if (has < needs - kLandingSlackSeconds) {
      wrong(text("the '%s' wheel is down %.2f s after its window, and takes %.2f", name(i), has,
                 needs));
    }
    const double loads = seconds(w.s_down, w.s_loaded);
    if (w.t_plant < needs - kTimesSlackSeconds || w.t_plant > has + kTimesSlackSeconds ||
        w.t_load > kMostLoadSeconds || loads > w.t_load + kTimesSlackSeconds) {
      wrong(text("the '%s' wheel's landing is given %.2f s and its load %.2f, and they are planned "
                 "over %.2f and %.2f",
                 name(i), w.t_plant, w.t_load, has, loads));
    }
  }
}
} // namespace

PlanCheck check_plan(const PlannerInput &in, const CurbSchedule &plan, PlanFrom from,
                     double from_s) {
  PlanCheck out;
  auto none = [&out](const std::string &why) {
    out.num_wrong = 1;
    out.wrong.push_back(why);
    return out;
  };
  if (const std::string bad = problem(in); !bad.empty()) {
    return none(bad);
  }
  if (!in.terrain.valid) {
    return none("there is no terrain it crosses");
  }
  if (count(in.legs) > kMaxPlanLegs) {
    return none(text("the robot has %d legs (%d at most)", count(in.legs), kMaxPlanLegs));
  }
  const Tuning &t = in.tuning;
  if (!numbers(t.min_stability_margin, t.min_corridor_cm, t.max_planned_tilt_deg, t.drive_speed,
               t.min_speed_fraction, t.acceleration, t.deceleration, t.base_height_speed,
               t.center_shift_speed, t.tilt_rate_deg_per_sec, t.tilt_accel_deg_per_sec2) ||
      !numbers(t.leg_speed, t.leg_acceleration, t.servo_lag_seconds, t.touchdown_speed,
               t.braking_deceleration, t.swing_clearance, t.edge_margin, t.drop_clearance,
               t.leg_range_margin, t.min_live_stability_margin_cm, t.face_margin, t.landing_overlap,
               t.attitude_fault_deg, t.finish_clearance)) {
    return none("a limit of the tuning it is held to is no number");
  }
  // As the plan has it: from its origin, the seat at the height it was planned at.
  PlannerInput asked = in;
  if (from == PlanFrom::MIDWAY && count(plan.samples) > 0) {
    asked.entry_speed_cm_s = plan.samples.front().v; // (Nobody drives it from there.)
    asked.tuning.allow_slow_crossing = true;
  }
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
  Check rest(asked, plan, out,
             from == PlanFrom::MIDWAY ? from_s : std::numeric_limits<double>::lowest());
  if (from == PlanFrom::START) {
    rest.level_in(m);
  }
  rest.poses(m);
  rest.end(m);
  rest.rates(m);
  rest.seat();
  rest.totals();
  rest.timing(m);
  return out;
}

/**
 * in, with the robot standing on the terrain it is told: its legs as they are measured, the chassis
 * as high and leaning as those that are on the ground hold it there. What it measures of itself and
 * what it sees of the ground are off from each other by some millimetres, and the executor takes
 * that up (LevelState's biases, as much as kMaxPlaneBiasCm); in the model, a robot over its ground
 * by them stands on nothing. As it is where fewer than three wheels are that near the ground, or
 * they are not that near it together.
 */
static PlannerInput stood_on_its_terrain(const PlannerInput &in) {
  const PlanModel m(in);
  PlannerInput out = in;
  std::uint32_t standing = 0;
  double most_off = 0.0;
  double height = in.origin_z,
         rise[2] = {sin(deg_to_rad(in.attitude_deg.x())), sin(deg_to_rad(in.attitude_deg.y()))};
  for (int again = 0; again < kStandRounds; ++again) {
    const Vec2d lean(rad_to_deg(asin(clamp(rise[0], -1.0, 1.0))),
                     rad_to_deg(asin(clamp(rise[1], -1.0, 1.0))));
    const ChassisFrame f = chassis_frame_from(Vec3d(in.heading.x(), in.heading.y(), 0.0),
                                              deg_to_rad(lean.x()), deg_to_rad(lean.y()),
                                              Vec3d(in.origin.x(), in.origin.y(), height), Vec3d{});
    // How far each wheel is under where it stands on its surface, and the plane through that.
    double n = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sr = 0, sxr = 0, syr = 0;
    constexpr double kAnywhere = 1e9;
    Vec2d least(kAnywhere, kAnywhere), most(-kAnywhere, -kAnywhere);
    most_off = 0.0;
    for (int i = 0; i < m.num_legs(); ++i) {
      const Vec2d leg = in.legs[i].measured;
      const Vec3d w = f.to_world(Vec3d(leg.x(), m.leg_y(i), leg.y()));
      const Vec2d xy(w.x(), w.y());
      const bool far_side = in.terrain.distance_past_edge(xy) >= 0.0;
      const double under = m.contact_centre_z(i, xy, far_side, lean.x(), lean.y()) - w.z();
      // (Those that come that near as it is set down on the others stand too.)
      if (!in.legs[i].off_ground && abs(under) <= kMaxPlaneBiasCm) {
        standing |= 1u << i;
      }
      if ((standing >> i) & 1u) {
        most_off = max(most_off, abs(under));
        const double x = leg.x(), y = m.leg_y(i);
        least = Vec2d(min(least.x(), x), min(least.y(), y));
        most = Vec2d(max(most.x(), x), max(most.y(), y));
        n += 1.0;
        sx += x;
        sy += y;
        sxx += x * x;
        syy += y * y;
        sxy += x * y;
        sr += under;
        sxr += x * under;
        syr += y * under;
      }
    }
    // (Its lean one way only from wheels apart that way: of one side's by themselves, nearly in a
    // row, a few millimetres between them would make degrees.)
    if (!(most.x() - least.x() >= kStandApartCm)) {
      sxx = 1.0;
      sx = sxy = sxr = 0.0;
    }
    if (!(most.y() - least.y() >= kStandApartCm)) {
      syy = 1.0;
      sy = sxy = syr = 0.0;
    }
    const double det =
        n * (sxx * syy - sxy * sxy) - sx * (sx * syy - sxy * sy) + sy * (sx * sxy - sxx * sy);
    if (n < 3.0 || !(abs(det) > 1e-6)) {
      return in;
    }
    height += (sr * (sxx * syy - sxy * sxy) - sx * (sxr * syy - sxy * syr) +
               sy * (sxr * sxy - sxx * syr)) /
              det;
    rise[0] +=
        (n * (sxr * syy - sxy * syr) - sr * (sx * syy - sxy * sy) + sy * (sx * syr - sxr * sy)) /
        det;
    rise[1] +=
        (n * (sxx * syr - sxr * sxy) - sx * (sx * syr - sxr * sy) + sr * (sx * sxy - sxx * sy)) /
        det;
  }
  out.origin_z = height;
  out.attitude_deg = Vec2d(rad_to_deg(asin(clamp(rise[0], -1.0, 1.0))),
                           rad_to_deg(asin(clamp(rise[1], -1.0, 1.0))));
  return most_off <= kMaxPlaneBiasCm && is_finite(out.origin_z) &&
                 is_finite(out.attitude_deg.x()) && is_finite(out.attitude_deg.y())
             ? out
             : in;
}

PlanCheck rehearse_plan(const PlannerInput &in, const CurbSchedule &plan) {
  PlanCheck out;
  auto wrong = [&out](std::string what) {
    ++out.num_wrong;
    out.wrong.push_back(std::move(what));
  };
  ExecDryRunOptions options;
  options.dt = 1.0 / 60.0;
  options.replan = false; // (nothing it meets is off what was planned on)
  options.max_seconds =
      min(kRehearsedSeconds + 2.0 * plan.planned_crossing_seconds, kMostRehearsedSeconds);
  const ExecDryRunResult run = exec_dry_run(stood_on_its_terrain(in), plan, options);
  if (run.faulted) {
    wrong(text("driven in the model, it faults: %s", run.fault_why));
  } else if (!run.done) {
    wrong(text("driven in the model, it is not done after %.0f s", run.seconds));
  }
  // (Until it is level it stands as its stance does, which no plan mends; nor makes worse.)
  const double stance = min(0.0, run.first_margin_cm - kStanceSlackCm);
  const double least = max(0.0, min(static_cast<double>(in.tuning.min_stability_margin),
                                    static_cast<double>(in.tuning.min_live_stability_margin_cm)));
  if (!(run.min_margin_level_cm >= least)) {
    wrong(
        text("driven in the model, the robot stands %.2f cm inside its wheels (%.1f at the least)",
             run.min_margin_level_cm, least));
  } else if (!(run.min_margin_cm >= stance)) {
    wrong(text("driven in the model, the robot stands %.2f cm inside its wheels before it is level "
               "(%.2f as it begins)",
               run.min_margin_cm, run.first_margin_cm));
  }
  if (run.max_hold_seconds > kHoldTimeoutSeconds) {
    wrong(text("driven in the model, it is held for %.1f s (%.0f at most)", run.max_hold_seconds,
               kHoldTimeoutSeconds));
  }
  if (run.into_terrain > 0 || run.keep_off_violations > 0) {
    wrong(text("driven in the model, a wheel %s", run.into_terrain > 0
                                                      ? "meets the terrain on its way over it"
                                                      : "stands in its keep-off window"));
  }
  return out;
}

CurbSchedule tested_plan(const PlannerInput &in, CurbSchedule plan) {
  if (!plan.is_valid()) {
    return plan;
  }
  PlanCheck found = check_plan(in, plan);
  if (found.is_ok()) {
    found = rehearse_plan(in, plan);
  }
  if (found.is_ok()) {
    return plan;
  }
  CurbSchedule refused;
  refused.summary = text("its plan does not pass the check: %s (%d thing%s in all)",
                         found.wrong.empty() ? std::string("?") : found.wrong.front(),
                         found.num_wrong, found.num_wrong == 1 ? "" : "s");
  refused.plan_work = plan.plan_work;
  refused.lines = std::move(plan.lines);
  for (const std::string &line : found.wrong) {
    refused.lines.push_back("wrong: " + line);
  }
  return refused;
}

} // namespace rammp::curb
