#include "rammp_curb/plan_parts.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "rammp_curb/run_stats.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/setting.hpp"
#include "rammp_support/small_vector.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
namespace {
rammp::Setting<float> setting_level_in_at_rest_share(
    "Curb.LevelInAtRestShare", 1.3f,
    "Development: over 0 (the default 1.3) a robot standing still whose level-in on the way would "
    "leave it under this share of the floor speed (its room too short for the level-in's time at "
    "that speed) levels in standing still instead, before it moves; 0 it levels in on the way, the "
    "plan's speed held at the floor there, as before. Kept for comparison.");

double level_in_at_rest_share() {
  return static_cast<double>(setting_level_in_at_rest_share.get());
}

/** The servo lag model's step (s). */
constexpr double kSimDt = 0.01;
/**
 * A lifted wheel need only be within this of its clearance profile (cm): the profile keeps
 * swing_clearance, and a first-order lag never quite arrives.
 */
constexpr double kProfileToleranceCm = 0.25;
/** A chassis coming down as a wheel lifts: how fast is taken over no less than this (s). */
constexpr double kSinkSeconds = 0.15;
/** A swing leg's command looks this far ahead (s) along its profile. */
constexpr double kSwingLookSeconds = 0.3;
/** The share of its speed the seat is planned to shift at: it gathers speed and slows down again. */
constexpr double kSeatSpeedShare = 0.9;
/** A heading whose cosine to the edge's normal is under this (80 deg off square) is refused. */
constexpr double kMinApproachCos = 0.17;

/**
 * A trapezoid tracker: a command at c moving at cv toward target, at
 * most speed, changing its speed by at most accel. One step of dt.
 */
void track_step(double &c, double &cv, double target, double speed, double accel, double dt) {
  const double gap = target - c;
  const double want = sign(gap) * min(speed, sqrt(2.0 * accel * abs(gap)));
  cv += clamp(want - cv, -accel * dt, accel * dt);
  c += cv * dt;
  if ((target - c) * gap < 0.0 && abs(cv) <= accel * dt * 1.01) {
    c = target;
    cv = 0.0;
  }
}

// --- the level-in ----------------------------------------------------------------------

/** What the level-in is worked out from, and what is found of it. */
class LevelInPlan {
public:
  LevelInPlan(const PlannerInput &in, const PlanModel &m, double cruise, double floor,
              LevelIn &level)
      : in_(in)
      , m_(m)
      , t_(in.tuning)
      , cruise_(cruise)
      , floor_(floor)
      , req_(in.tuning.min_stability_margin)
      , level_(level) {}

  bool plan(double s_first, std::string &out_why);

private:
  double early_end() const;
  bool stance(std::string &out_why);
  void at_rest_if_slow();

  const PlannerInput &in_;
  const PlanModel &m_;
  const Tuning &t_;
  const double cruise_;
  const double floor_;
  const double req_;
  LevelIn &level_;
};

bool LevelInPlan::plan(double s_first, std::string &out_why) {
  // The level-in: from the drive stance to every leg on the near surface
  // under its wheel, level, at the chassis height the robot stands at now --
  // the legs' move (from a tilted stance, the base turning no faster than
  // tilt_rate_deg_per_sec / tilt_accel_deg_per_sec2), its lag, and a spare 0.3 s. It is done before
  // any wheel comes within 30 cm of its window; on a near surface sloping
  // more than kEarlyLevelInSlopeDeg it begins at once (the drive stance is
  // least stable there), and the plan is level from where it ends.
  double move = 0.0;
  for (int i = 0; i < m_.num_legs(); ++i) {
    const double x = in_.legs[i].measured.x();
    const double z = m_.support_z(i, m_.wheel_xy(i, 0.0, x), false) - in_.origin_z;
    move = max(move, abs(z - in_.legs[i].measured.y()));
  }
  // Every leg moves together along one S-curve in time (the executor's ramp): its share of the move
  // bounded so that no leg goes faster than leg_speed / leg_acceleration and the base turns --
  // pitch and roll together, along the straight way to level -- no faster than
  // tilt_rate_deg_per_sec / tilt_accel_deg_per_sec2.
  const double turn = length(in_.attitude_deg);
  const double share_rate =
      min(max(0.1, static_cast<double>(t_.tilt_rate_deg_per_sec)) / max(turn, 1e-3),
          max(1.0, static_cast<double>(t_.leg_speed)) / max(move, 1e-3));
  const double share_accel =
      min(max(0.1, static_cast<double>(t_.tilt_accel_deg_per_sec2)) / max(turn, 1e-3),
          max(1.0, static_cast<double>(t_.leg_acceleration)) / max(move, 1e-3));
  level_.seconds = s_curve_seconds(1.0, share_rate, share_accel) + t_.servo_lag_seconds + 0.3;
  level_.latest_s = max(0.0, s_first - 30.0 / m_.normal_share());
  // On a near surface sloping more than kEarlyLevelInSlopeDeg the level-in begins as soon as the
  // crossing does (the drive stance is least stable there); elsewhere it ends 30 cm short of the
  // first window.
  level_.end_s =
      in_.terrain.near_side.slope_deg() > kEarlyLevelInSlopeDeg ? early_end() : level_.latest_s;
  if (!stance(out_why)) {
    return false;
  }
  at_rest_if_slow();
  return true;
}
void LevelInPlan::at_rest_if_slow() {
  // A robot standing still whose level-in on the way would be made under the floor speed -- the
  // plan holds its speed at the floor there (level_in_speeds: a late level-in is a slower start,
  // not a refusal), but its room is too short for the level-in's time at that speed, and the
  // executor's late level-in cap crawls under it -- levels in standing still instead, before it
  // moves, where its stance stands still: the same level-in, then the crossing from rest at the
  // plan's own speeds. A slower start, not a crawl once under way. (level_in_at_rest_share of the
  // floor, 1.3: a level-in can run over its planned time, which the executor's late level-in cap
  // then takes off the speed, and the measured speed lags the command.)
  const double share = level_in_at_rest_share();
  if (share <= 0.0 || level_.at_rest || level_.hold_speed || level_.end_s <= 0.0 ||
      level_.seconds <= 0.0) {
    return;
  }
  const double e = max(0.0, in_.entry_speed_cm_s);
  if (e >= kStopSpeedCmS || level_.stance_static_margin < req_ - 1e-9) {
    return;
  }
  // The time to end_s rising from E at Acceleration to C, then held at C.
  const double c = max(e + 1e-3, min(cruise_, share * floor_));
  const double acc = max(1.0, static_cast<double>(t_.acceleration));
  const double t_rise = (c - e) / acc;
  const double d_rise = e * t_rise + 0.5 * acc * t_rise * t_rise;
  const double time = level_.end_s <= d_rise ? (sqrt(e * e + 2.0 * acc * level_.end_s) - e) / acc
                                             : t_rise + (level_.end_s - d_rise) / c;
  if (time >= level_.seconds) {
    return;
  }
  level_.at_rest = true;
  level_.at_once = false;
  level_.end_s = 0.0;
}

double LevelInPlan::early_end() const {
  // Levelling in from where it is, driving off: the distance the level-in takes from the entry
  // speed, rising at Acceleration to the cruise speed or braking at Deceleration down to it (never
  // past the 30 cm line).
  const double v0 = max(0.0, in_.entry_speed_cm_s);
  const double tl = level_.seconds;
  double dist = 0.0;
  if (v0 <= cruise_) {
    const double acc = max(1.0, static_cast<double>(t_.acceleration));
    const double t_rise = (cruise_ - v0) / acc;
    dist = tl <= t_rise ? v0 * tl + 0.5 * acc * tl * tl
                        : v0 * t_rise + 0.5 * acc * t_rise * t_rise + cruise_ * (tl - t_rise);
  } else {
    const double dec = max(1.0, static_cast<double>(t_.deceleration));
    const double t_fall = (v0 - cruise_) / dec;
    dist = tl <= t_fall ? v0 * tl - 0.5 * dec * tl * tl
                        : v0 * t_fall - 0.5 * dec * t_fall * t_fall + cruise_ * (tl - t_fall);
  }
  return min(dist, level_.latest_s);
}

bool LevelInPlan::stance(std::string &out_why) {
  // The robot as it stands now, in the stance it drove up in: its legs where they are, the base at
  // its measured attitude, the wheels on the ground carrying it. It drives on in that stance until
  // the level-in is done. A planned pose keeps min_stability_margin braking and speeding up; this
  // one the planner did not choose, and is held to the measured floor,
  // min_live_stability_margin_cm:
  //  - with min_stability_margin to spare, it levels in on the way, as
  //    planned;
  //  - standing still in it with too little to drive off but enough to
  //    stand, it levels in first, standing still;
  //  - otherwise, with min_live_stability_margin_cm braking and speeding up,
  //    it levels in at once, driving off or rolling on;
  //  - rolling with less than that, but that much at a steady speed, it
  //    levels in at once holding its speed (no braking, no speeding up)
  //    until it is level -- if it is level before the first wheel comes
  //    within 30 cm of its window;
  //  - else it refuses.
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  std::uint32_t support = 0;
  for (int i = 0; i < m_.num_legs(); ++i) {
    xz.push_back(in_.legs[i].measured);
    support |= (in_.legs[i].off_ground ? 0u : 1u) << i;
  }
  level_.stance_margin = m_.pose_margin_at(xz, support, 0, 0.0, in_.origin_z, in_.attitude_deg.x(),
                                           in_.attitude_deg.y(), true);
  level_.stance_static_margin = m_.pose_margin_at(
      xz, support, 0, 0.0, in_.origin_z, in_.attitude_deg.x(), in_.attitude_deg.y(), false);
  level_.at_rest = false;
  level_.hold_speed = false;
  level_.at_once = false;
  if (level_.stance_margin >= req_ - 1e-9) {
    return true;
  }
  const double e = max(0.0, in_.entry_speed_cm_s);
  const double live = max(0.0, static_cast<double>(t_.min_live_stability_margin_cm));
  if (e < kStopSpeedCmS && level_.stance_static_margin >= req_ - 1e-9) {
    level_.at_rest = true;
    level_.end_s = 0.0;
    return true;
  }
  if (level_.stance_margin >= live - 1e-9) {
    level_.at_once = true;
    level_.end_s = min(level_.end_s, early_end());
    return true;
  }
  if (e >= kStopSpeedCmS && level_.stance_static_margin >= live - 1e-9) {
    level_.hold_speed = true;
    level_.end_s = e * level_.seconds;
    if (level_.end_s <= level_.latest_s + 1e-9) {
      return true;
    }
    out_why = text("the drive stance the robot rolls in at %.1f cm/s (pitch %+.1f, roll %+.1f deg) "
                   "stands only %.2f cm inside its wheels braking or speeding up "
                   "(MinLiveStabilityMarginCm %.1f): holding that speed it would level in only "
                   "%.0f cm on, past the %.0f cm it has before the first wheel nears the edge",
                   e, in_.attitude_deg.x(), in_.attitude_deg.y(), level_.stance_margin, live,
                   level_.end_s, level_.latest_s);
    return false;
  }
  out_why =
      text("the drive stance the robot is %s in (pitch %+.1f, roll %+.1f deg) stands only %.2f cm "
           "inside its wheels braking or speeding up and %.2f standing still "
           "(MinLiveStabilityMarginCm %.1f, MinStabilityMargin %.1f)",
           e < kStopSpeedCmS ? "standing" : text("rolling at %.1f cm/s", e), in_.attitude_deg.x(),
           in_.attitude_deg.y(), level_.stance_margin, level_.stance_static_margin, live, req_);
  return false;
}

} // namespace

bool crossing_start(const PlannerInput &in, const PlanModel &m, double sample_cm,
                    CrossingStart &out, std::string &out_why) {
  out = CrossingStart();
  const Tuning &t = in.tuning;
  const int n = m.num_legs();
  if (n < 3 || n > kMaxPlanLegs) {
    out_why = text("the planner takes 3 to %d legs, not %d", kMaxPlanLegs, n);
    return false;
  }
  if (!in.terrain.valid) {
    out_why = "no terrain to plan on";
    return false;
  }
  // A heading near parallel to the edge (or away from it) never crosses it:
  // the travel to each wheel's window would run to metres.
  if (m.normal_share() < kMinApproachCos) {
    out_why = text("the heading is %.0f deg off square to the edge: too oblique to cross",
                   rad_to_deg(acos(clamp(m.normal_share(), -1.0, 1.0))));
    return false;
  }
  out.cruise = max(1.0, static_cast<double>(t.drive_speed));
  out.floor = clamp(static_cast<double>(t.min_speed_fraction), 0.0, 1.0) * out.cruise;
  int num_centres = 0;
  for (int i = 0; i < n; ++i) {
    if (m.is_centre(i)) {
      ++num_centres;
      out.centre[m.side(i)] = i;
    } else if (m.axle(i) == Axle::REAR) {
      out.rear_mask[m.side(i)] |= 1u << i;
    }
  }
  if (num_centres > 2 || (num_centres == 2 && (out.centre[0] == kNone || out.centre[1] == kNone))) {
    out_why = "the planner walks at most two 5-bar legs, one on either side";
    return false;
  }
  out.windows.resize(n);
  double s_last = 0.0;
  double s_first = std::numeric_limits<double>::max();
  for (int i = 0; i < n; ++i) {
    KeepOff &w = out.windows[i];
    keep_off_window(m.radius(i), m.tyre_width(i), m.roll_direction(i), in.terrain.edge_normal,
                    m.is_climb(), t, w.d_up, w.d_down, w.eps, w.lambda);
    const double x = in.legs[i].measured.x();
    if (m.distance_past(i, 0.0, x) >= w.d_up - 1e-6) {
      out_why = text("the '%s' wheel is already %.1f cm past the edge, inside its keep-off window "
                     "(from %.1f cm): a crossing begun part way is not planned yet",
                     in.legs[i].name, m.distance_past(i, 0.0, x), w.d_up);
      return false;
    }
    s_last = max(s_last, m.travel_at(i, w.d_down, x));
    s_first = min(s_first, m.travel_at(i, w.d_up, x));
  }
  // Past the last window: the longest landing tail at the cruise speed,
  // the centre wheels' walk home, and room.
  const double tail = out.cruise * 1.5 + 40.0 + t.finish_clearance;
  if (!(s_last + tail < kMostTravelCm)) {
    out_why = text("the crossing would be %.0f m long, more than the %.0f m one is planned for",
                   0.01 * (s_last + tail), 0.01 * kMostTravelCm);
    return false;
  }
  out.num_samples = max(2, ceil_to_int((s_last + tail) / sample_cm) + 1);
  return LevelInPlan(in, m, out.cruise, out.floor, out.level_in).plan(s_first, out_why);
}

std::vector<double> level_in_speeds(const PlannerInput &in, const CrossingStart &start,
                                    double sample_cm) {
  // The most speed c at which, rising from the entry speed at Acceleration (or braking from it at
  // Deceleration, no sooner) and held at c, the robot takes the level-in's time to its end.
  const LevelIn &level = start.level_in;
  if (level.end_s <= 0.0 || level.seconds <= 0.0) {
    return {};
  }
  const double e = max(0.0, in.entry_speed_cm_s);
  const int kl = clamp(round_to_int(level.end_s / sample_cm), 0, start.num_samples - 1);
  if (level.hold_speed) {
    // At the speed it rolls in at, no more, no less, until it is level.
    return std::vector<double>(kl + 1, e);
  }
  const double acc = max(1.0, static_cast<double>(in.tuning.acceleration));
  const double dec = max(1.0, static_cast<double>(in.tuning.deceleration));
  auto speed_at = [&](double c, int k) {
    const double s = k * sample_cm;
    return e > c ? max(c, sqrt(max(0.0, e * e - 2.0 * dec * s)))
                 : min(c, sqrt(e * e + 2.0 * acc * s));
  };
  auto seconds = [&](double c) {
    double time = 0.0;
    for (int k = 1; k <= kl; ++k) {
      time += sample_cm / max(kMinTimingSpeed, 0.5 * (speed_at(c, k - 1) + speed_at(c, k)));
    }
    return time;
  };
  const double most = max(start.cruise, e);
  if (seconds(most) >= level.seconds) {
    return {};
  }
  double lo = min(start.floor, most), hi = most;
  if (seconds(lo) >= level.seconds) {
    for (int n = 0; n < 30; ++n) {
      const double mid = 0.5 * (lo + hi);
      (seconds(mid) >= level.seconds ? lo : hi) = mid;
    }
  }
  std::vector<double> out(kl + 1);
  for (int k = 0; k <= kl; ++k) {
    out[k] = speed_at(lo, k) + (e > lo ? 1e-9 : 0.0);
  }
  return out;
}

// --- how long a wheel takes ------------------------------------------------------------

double ClearanceProfile::at(double s, double sample_cm) const {
  if (count(z) == 0) {
    return 0.0;
  }
  const double f = s / sample_cm - k0;
  const int i = clamp(floor_to_int(f), 0, count(z) - 1);
  const int j = min(i + 1, count(z) - 1);
  return lerp(z[i], z[j], clamp(f - i, 0.0, 1.0));
}

double ClearanceProfile::max_over(double sa, double sb, double sample_cm) const {
  double best = max(at(sa, sample_cm), at(sb, sample_cm));
  for (int k = ceil_to_int(sa / sample_cm) - k0; k <= floor_to_int(sb / sample_cm) - k0; ++k) {
    if (has(z, k)) {
      best = max(best, z[k]);
    }
  }
  return best;
}

WheelMove wheel_move(const PlannerInput &in, const PlanModel &m, int leg, double d_up,
                     double d_down, const PlanPaths &paths) {
  const Tuning &t = in.tuning;
  const double ds = paths.sample_cm;
  const int num_s = count(paths.b);
  auto s_at = [&](int k) { return k * ds; };
  // The wheel's fore/aft at sample k, on the ground before the edge or (landed) past it: a corner's
  // at the height it holds there -- on the plane it stands on at the planned chassis height (before
  // any is planned, at the height it stood at when the plan began).
  auto x_at = [&](int k, bool landed) {
    if (m.is_centre(leg)) {
      return paths.x[m.side(leg)][k];
    }
    double x = in.legs[leg].measured.x();
    if (!paths.b_planned) {
      return x;
    }
    for (int pass = 0; pass < 2; ++pass) {
      x = m.corner_x(leg, m.support_z(leg, m.wheel_xy(leg, s_at(k), x), landed) - paths.b[k]);
    }
    return x;
  };
  // A lifted wheel's clearance where it is at travel S: a corner at the
  // fore/aft its carry height puts it (the plan's chassis height there).
  auto profile_z = [&](double s) {
    const int k = clamp(round_to_int(s / ds), 0, num_s - 1);
    double x = m.is_centre(leg) ? paths.x[m.side(leg)][k] : in.legs[leg].measured.x();
    double need = m.clearance_z(leg, m.wheel_xy(leg, s, x));
    if (!m.is_centre(leg) && paths.b_planned) {
      for (int pass = 0; pass < 2; ++pass) {
        const Vec2d r = m.reach(leg, x);
        x = m.corner_x(leg, clamp(need - paths.b[k], r.x(), r.y()));
        need = m.clearance_z(leg, m.wheel_xy(leg, s, x));
      }
    }
    return need;
  };
  WheelMove g;
  // Where it reaches its window, and leaves it, at the fore/aft its leg
  // holds there.
  g.k_up = num_s - 1;
  g.k_down = num_s - 1;
  for (int k = 0; k < num_s; ++k) {
    if (m.distance_past(leg, s_at(k), x_at(k, false)) >= d_up) {
      g.k_up = k;
      break;
    }
  }
  for (int k = g.k_up; k < num_s; ++k) {
    if (m.distance_past(leg, s_at(k), x_at(k, true)) >= d_down) {
      g.k_down = k;
      break;
    }
  }
  const int reach = ceil_to_int(3.0 * m.radius(leg) / ds) + 2;
  g.prof.k0 = max(0, g.k_up - reach);
  const int kb = min(num_s - 1, g.k_down + reach);
  g.prof.z.resize(kb - g.prof.k0 + 1);
  for (int k = g.prof.k0; k <= kb; ++k) {
    g.prof.z[k - g.prof.k0] = profile_z(s_at(k));
  }
  const double s_up = s_at(g.k_up), s_land = s_at(g.k_down);
  g.z_plant = m.support_z(leg, m.wheel_xy(leg, s_up, x_at(g.k_up, false)), false);
  g.z_land = m.support_z(leg, m.wheel_xy(leg, s_land, x_at(g.k_down, true)), true);
  g.z_top = max(g.z_plant, g.prof.max_over(s_up, s_land, ds));
  g.s_drop_from = s_land;
  if (!m.is_centre(leg) && paths.b_planned) {
    const double b = paths.b[g.k_up], x = m.corner_x(leg, g.z_plant - b);
    for (int n = 0; n < count(g.forward); ++n) {
      g.forward[n] =
          m.corner_x(leg, lerp(g.z_plant, g.z_top, n / (count(g.forward) - 1.0)) - b) - x;
    }
  }
  // A crank that may turn only so fast: no faster on average over the move than turns it from
  // where it starts to where it ends (a corner's 4-bar table, at the chassis height planned
  // there).
  const double leg_speed = max(1.0, static_cast<double>(t.leg_speed));
  const double crank_rate = in.legs[leg].max_crank_rate_rad_s;
  g.speed_up = g.speed_down = leg_speed;
  if (crank_rate > 0.0 && !m.is_centre(leg)) {
    const double b_up = paths.b[g.k_up], b_down = paths.b[g.k_down];
    const double turn_up =
        abs(m.corner_crank(leg, g.z_top - b_up) - m.corner_crank(leg, g.z_plant - b_up));
    const double turn_down =
        abs(m.corner_crank(leg, g.z_top - b_down) - m.corner_crank(leg, g.z_land - b_down));
    if (turn_up > 1e-9) {
      g.speed_up = min(leg_speed, max(0.1, (g.z_top - g.z_plant) * crank_rate / turn_up));
    }
    if (turn_down > 1e-9) {
      g.speed_down = min(leg_speed, max(0.1, abs(g.z_top - g.z_land) * crank_rate / turn_down));
    }
  }
  double z_max = g.prof.at(s_land, ds);
  for (double s = s_land; s >= s_land - 2.5 * m.radius(leg); s -= ds) {
    const double z = g.prof.at(s, ds);
    if (z > z_max + 1e-6) {
      z_max = z;
      g.s_drop_from = s;
    }
  }
  return g;
}

double WheelMove::forward_at(double z) const {
  const int last = count(forward) - 1;
  const double at =
      z_top > z_plant ? clamp((z - z_plant) / (z_top - z_plant), 0.0, 1.0) * last : 0.0;
  const int n = min(static_cast<int>(at), last - 1);
  return lerp(forward[n], forward[n + 1], at - n);
}

bool WheelMove::goes_forward() const {
  return std::any_of(forward.begin(), forward.end(), [](double x) { return x > 0.0; });
}

LiftWay lift_way(const WheelMove &g, std::span<const double> v, std::span<const double> b,
                 double seconds, double over_window, double sample_cm) {
  LiftWay way;
  way.over_window = over_window;
  // (Its mean over that time, or what it is driven at as it comes there, if that is less.)
  const double s = g.k_up * sample_cm;
  const double mean = (s - travel_before(v, sample_cm, s, seconds)) / max(1e-3, seconds);
  way.to_window = max(kMinTimingSpeed, min(mean, v[g.k_up]));
  // The fastest it comes down on average from anywhere on the way to there (over no less than
  // kSinkSeconds).
  double time = 0.0;
  for (int k = min(g.k_up, count(b) - 1); k > 0 && time < seconds;) {
    time += sample_cm / max(kMinTimingSpeed, 0.5 * (v[k] + v[k - 1]));
    --k;
    way.sinking = max(way.sinking, (b[k] - b[g.k_up]) / max(kSinkSeconds, time));
  }
  return way;
}

double lift_lead_seconds(const WheelMove &g, const LiftWay &way, double speed, const Tuning &t,
                         double sample_cm) {
  // The wheel stands on its surface, its centre at z_plant; lifted, it must be over its clearance
  // profile from its window on. Its command rises to the most that profile asks over the window (a
  // trapezoid at speed and leg_acceleration, over the chassis where that will be a servo lag on)
  // and the wheel follows it a servo lag behind, going forward with its leg. How long before the
  // robot has it at the window must the lift begin?
  const double tau = max(1e-3, static_cast<double>(t.servo_lag_seconds));
  const double accel = max(1.0, static_cast<double>(t.leg_acceleration));
  const double s_up = g.k_up * sample_cm, s_land = g.k_down * sample_cm;
  double lead = kLegSettleSeconds;
  if (g.z_top > g.z_plant) {
    // The wheel's height, step by step, and how far forward it is there: over a chassis that keeps
    // its height the same whenever the lift begins, so worked out once, as far as it is asked for.
    const bool sinks = way.sinking != 0.0;
    struct Step {
      double h = 0.0;
      double forward = 0.0;
    };
    std::vector<Step> steps;
    steps.reserve(sinks ? 0 : 256);
    double c = g.z_plant, cv = 0.0, leg = c;
    auto step_at = [&](int n) {
      while (count(steps) <= n) {
        track_step(c, cv, g.z_top, speed, accel, kSimDt);
        leg += (c - leg) * min(1.0, kSimDt / tau);
        steps.push_back({leg, g.forward_at(leg)});
      }
      return steps[n];
    };
    auto clears = [&](double l) {
      // (Its leg's: over a chassis this much higher than it is as the wheel comes to the window.)
      auto chassis = [&](double time) { return way.sinking * (l - time); };
      if (sinks) {
        c = leg = g.z_plant - chassis(0.0);
        cv = 0.0;
      }
      int n = 0;
      for (double time = 0.0; time < l + 6.0; time += kSimDt, ++n) {
        double h = 0.0;
        if (sinks) {
          track_step(c, cv, g.z_top - chassis(time + tau), speed, accel, kSimDt);
          leg += (c - leg) * min(1.0, kSimDt / tau);
          h = leg + chassis(time);
        } else {
          h = step_at(n).h;
        }
        const bool there = time + 1e-9 >= l;
        // How far the robot has to go to have it at its window (less than none: past it); its leg
        // may have it there before.
        const double to_go = (there ? way.over_window : way.to_window) * (l - time);
        if (there || (sinks ? g.forward_at(h) : steps[n].forward) > to_go) {
          const double s = s_up - to_go;
          const double need =
              min(g.z_top, g.prof.at(min(s, s_land), sample_cm)) - kProfileToleranceCm;
          if (h < need) {
            return false;
          }
          if (s > s_land || h >= g.z_top - kProfileToleranceCm ||
              way.over_window < kMinTimingSpeed) {
            // Past the window, or at the top (it stays there), or
            // standing still at the window's edge, up in time.
            return true;
          }
        }
      }
      return true;
    };
    double lo = 0.0, hi = 0.5;
    while (!clears(hi) && hi < 8.0) {
      lo = hi;
      hi *= 2.0;
    }
    for (int n = 0; n < 10; ++n) {
      const double mid = 0.5 * (lo + hi);
      (clears(mid) ? hi : lo) = mid;
    }
    lead = hi + kLegSettleSeconds;
  }
  return lead;
}

Rising rising(const PlanModel &m, int leg, const WheelMove &g, double d_up, double s_lift,
              double speed, std::span<const double> v, const PlanPaths &paths) {
  const Tuning &t = m.get_tuning();
  const double tau = max(1e-3, static_cast<double>(t.servo_lag_seconds));
  const double accel = max(1.0, static_cast<double>(t.leg_acceleration));
  const double ds = paths.sample_cm, s_land = g.k_down * ds;
  const int last = count(v) - 1;
  auto x_at = [&](int k, double leg_z) {
    return m.is_centre(leg) ? paths.x[m.side(leg)][k] : m.corner_x(leg, leg_z);
  };
  auto b_at = [&](double at) {
    const double k = clamp(at / ds, 0.0, static_cast<double>(last));
    const int below = min(static_cast<int>(k), max(0, last - 1));
    return lerp(paths.b[below], paths.b[min(below + 1, last)], k - below);
  };
  Rising out;
  double s = s_lift;
  // Its leg, in the chassis: from where the wheel stands. (c its command, h the wheel after it.)
  double h = 0.0;
  {
    const int k = clamp(round_to_int(s / ds), 0, last);
    h = g.z_plant - paths.b[k];
    for (int pass = 0; pass < 2; ++pass) {
      h = m.support_z(leg, m.wheel_xy(leg, s, x_at(k, h)), false) - paths.b[k];
    }
  }
  double c = h, cv = 0.0, rested = 0.0;
  int rested_at = kNone;
  for (double time = 0.0; time < 60.0 && s <= s_land; time += kSimDt) {
    const int k = clamp(round_to_int(s / ds), 0, last);
    const double b = b_at(s);
    const double x = x_at(k, h);
    const Vec2d at = m.wheel_xy(leg, s, x);
    if (m.distance_past(leg, s, x) >= d_up) {
      out.over_edge = min(out.over_edge, h + b - (m.clearance_z(leg, at) - t.swing_clearance));
      if (h + b >= g.z_top - kProfileToleranceCm) {
        break; // (it stays there)
      }
    } else {
      out.over_ground = min(out.over_ground, h + b - m.support_z(leg, at, false));
    }
    // (Aimed over the chassis where that will be a servo lag on, as the executor does.)
    track_step(c, cv, max(g.z_top, g.z_plant) - b_at(s + v[k] * tau), speed, accel, kSimDt);
    h += (c - h) * min(1.0, kSimDt / tau);
    // (On, or resting at a planned stop meanwhile.)
    if (const int here = clamp(floor_to_int(s / ds + 1e-6), 0, last);
        has(paths.rests, here) && rested_at != here && paths.rests[here] > 0.0) {
      rested += kSimDt;
      rested_at = rested >= paths.rests[here] ? here : rested_at;
      rested = rested_at == here ? 0.0 : rested;
      continue;
    }
    s += max(kMinTimingSpeed, v[k]) * kSimDt;
  }
  return out;
}

double landing_seconds(const WheelMove &g, double v, double preload_cm, const Tuning &t,
                       double sample_cm) {
  // From over its profile to down on the far surface: the command tracks the profile a look ahead
  // (it may come down as the terrain under the wheel falls away) until the wheel may land, then
  // goes to the landing height; the wheel follows a lag behind. Seconds from the window's end until
  // it touches, and settles.
  const double tau = max(1e-3, static_cast<double>(t.servo_lag_seconds));
  const double speed =
      g.speed_down > 0.0 ? g.speed_down : max(1.0, static_cast<double>(t.leg_speed));
  const double accel = max(1.0, static_cast<double>(t.leg_acceleration));
  const double s_land = g.k_down * sample_cm;
  const double touch = g.z_land + preload_cm;
  const bool moving = v >= kMinTimingSpeed;
  const double s_start = moving ? g.s_drop_from : s_land;
  const double t_land = moving ? (s_land - s_start) / v : 0.0;
  double c = g.prof.at(s_start, sample_cm), cv = 0.0, h = c;
  for (double time = 0.0; time < t_land + 8.0; time += kSimDt) {
    const double s = s_start + (moving ? v * time : 0.0);
    const double target =
        time < t_land
            ? max(g.z_land, g.prof.max_over(s, min(s_land, s + v * kSwingLookSeconds), sample_cm))
            : g.z_land;
    // Slowed near the ground as the executor sets it down (touchdown_speed).
    track_step(c, cv, target, min(speed, touchdown_speed_cap(c - touch, t)), accel, kSimDt);
    h += (c - h) * min(1.0, kSimDt / tau);
    if (time >= t_land && h <= touch + 0.05) {
      return max(0.0, time - t_land) + kLegSettleSeconds;
    }
  }
  return 8.0;
}

double travel_before(std::span<const double> v, double sample_cm, double s, double seconds) {
  double time = 0.0;
  int k = clamp(round_to_int(s / sample_cm), 0, count(v) - 1);
  while (k > 0 && time < seconds) {
    const double dt = sample_cm / max(kMinTimingSpeed, 0.5 * (v[k] + v[k - 1]));
    if (time + dt >= seconds) {
      return k * sample_cm - sample_cm * (seconds - time) / dt;
    }
    time += dt;
    --k;
  }
  return k * sample_cm;
}

double travel_after(std::span<const double> v, double sample_cm, double s, double seconds) {
  double time = 0.0;
  int k = clamp(round_to_int(s / sample_cm), 0, count(v) - 1);
  while (k < count(v) - 1 && time < seconds) {
    const double dt = sample_cm / max(kMinTimingSpeed, 0.5 * (v[k] + v[k + 1]));
    if (time + dt >= seconds) {
      return k * sample_cm + sample_cm * (seconds - time) / dt;
    }
    time += dt;
    ++k;
  }
  return k * sample_cm;
}

int risen_at(std::span<const double> v, double floor) {
  if (count(v) == 0 || v[0] >= floor - 1e-6) {
    return 0;
  }
  for (int k = 0; k + 1 < count(v); ++k) {
    if (v[k + 1] <= v[k] + 1e-9) {
      return k;
    }
  }
  return count(v) - 1;
}

std::vector<std::uint8_t> about_stops(std::span<const double> v, std::span<const std::uint8_t> stop,
                                      double floor) {
  const int n = count(v);
  std::vector<std::uint8_t> out(n, 0);
  for (int k = 0; k < n; ++k) {
    if (!stop[k]) {
      continue;
    }
    for (int j = k; j >= 0 && (j == k || v[j] < floor - 1e-6); --j) {
      out[j] = 1;
    }
    for (int j = k; j < n && (j == k || v[j] < floor - 1e-6); ++j) {
      out[j] = 1;
    }
  }
  return out;
}

// --- a pose ----------------------------------------------------------------------------

namespace {
/**
 * The margin is looked for at this many chassis heights across a
 * corridor when its middle has too little.
 */
constexpr int kMarginProbes = 6;
/**
 * A pose this far short of the margin at the corridor's middle is not looked for elsewhere in it
 * (cm): the corners' fore/aft and the centre of mass move it much less.
 */
constexpr double kHopelessMarginCm = 8.0;
} // namespace

bool find_pose(const PlanModel &m, const InstantQuery &q, double b_guess, double least_margin,
               InstantResult &out, std::int64_t *evaluated) {
  return find_pose(m, m.instant_of(q, /*band=*/false), b_guess, least_margin, out, evaluated);
}

bool find_pose(const PlanModel &m, const PlanModel::Instant &at, double b_guess,
               double least_margin, InstantResult &out, std::int64_t *evaluated) {
  const InstantQuery &q = at.q;
  const double least_corridor = m.get_tuning().min_corridor_cm;
  std::int64_t looked = 1;
  InstantResult &r = out;
  r = m.evaluate(at, b_guess);
  // The corners' fore/aft were taken at the guess; where the corridor that
  // gives sits well away from it, take them again at its middle.
  for (int again = 0; again < 2 && r.lo <= r.hi && abs(r.b - b_guess) > 0.5; ++again) {
    const bool ok0 =
        r.hi - r.lo >= least_corridor - 1e-9 && r.reach && r.margin >= least_margin - 1e-9;
    if (ok0) {
      break;
    }
    b_guess = r.b;
    ++looked;
    const InstantResult r2 = m.evaluate(at, b_guess);
    if (r2.hi - r2.lo < r.hi - r.lo - 1e-9) {
      break;
    }
    r = r2;
  }
  if (evaluated) {
    *evaluated += looked;
  }
  const double width = r.hi - r.lo;
  // A set the gait never lifts together does not stand, whatever its margin.
  const bool allowed = !is_forbidden_set(m.get_model(), q.airborne, m.is_climb());
  bool ok = allowed && width >= least_corridor - 1e-9 && r.reach && r.margin >= least_margin - 1e-9;
  if (allowed && !ok && width >= least_corridor - 1e-9 &&
      (!r.reach || r.margin > least_margin - kHopelessMarginCm)) {
    // Somewhere else in the corridor, perhaps: the margin moves with the
    // corners' fore/aft and the centre of mass's height.
    const double hi = min(r.hi, r.lo + 60.0);
    for (int p = 0; p <= kMarginProbes && !ok; ++p) {
      InstantResult rp = r;
      m.pose_at(at, r.lo + 0.25 + (hi - r.lo - 0.5) * p / kMarginProbes, rp);
      if (rp.reach && (!r.reach || rp.margin > r.margin)) {
        r = rp;
        ok = r.margin >= least_margin - 1e-9;
      }
    }
  }
  if (ok) {
    // The margin must hold over min_corridor_cm of chassis heights, as the chassis height's path
    // asks (standing_heights), not at one height only: about the pose found, else about another in
    // the corridor.
    const double half = 0.5 * least_corridor;
    auto holds_at = [&](double b) { return m.holds(at, b, least_margin); };
    if (!(holds_at(r.b - half) && holds_at(r.b + half))) {
      ok = false;
      const double lo = r.lo + half, hi = min(r.hi, r.lo + 60.0) - half;
      for (int p = 0; p <= kMarginProbes && !ok && hi >= lo; ++p) {
        const double c = lo + (hi - lo) * p / kMarginProbes;
        if (holds_at(c - half) && holds_at(c) && holds_at(c + half)) {
          m.pose_at(at, c, r);
          ok = true;
        }
      }
    }
  }
  return ok;
}

Vec2d standing_heights(const PlanModel &m, const InstantQuery &q, double b_guess,
                       double least_margin, std::int64_t *evaluated) {
  return standing_heights(m, m.instant_of(q, /*band=*/false), b_guess, least_margin, evaluated);
}

Vec2d standing_heights(const PlanModel &m, const PlanModel::Instant &at, double b_guess,
                       double least_margin, std::int64_t *evaluated) {
  InstantResult r;
  const bool any = find_pose(m, at, b_guess, least_margin, r, evaluated);
  auto holds = [&](double b) { return m.holds(at, b, least_margin); };
  const double lo = r.lo;
  const double hi = min(r.hi, r.lo + 80.0);
  if (!any) {
    return Vec2d(lo, lo - 1.0);
  }
  if (holds(lo) && holds(hi)) {
    return Vec2d(lo, hi);
  }
  // Out from the best height while the margin holds, 0.5 cm
  // steps.
  double a = r.b, z = r.b;
  while (a - 0.5 >= lo - 1e-9 && holds(a - 0.5)) {
    a -= 0.5;
  }
  while (z + 0.5 <= hi + 1e-9 && holds(z + 0.5)) {
    z += 0.5;
  }
  return Vec2d(a, z);
}

// --- a path ----------------------------------------------------------------------------

bool rate_path(std::span<const Vec2d> bands, std::span<const double> up,
               std::span<const double> down, double start, std::span<const double> wish,
               std::vector<double> &out, int &out_stuck) {
  const int n = count(bands);
  out_stuck = kNone;
  out.resize(n);
  if (n == 0) {
    return false;
  }
  std::vector<Vec2d> tube(bands.begin(), bands.begin() + n);
  if (start < kNoValue) {
    tube[0][0] = max(tube[0].x(), start);
    tube[0][1] = min(tube[0].y(), start);
  }
  for (int k = 0; k < n; ++k) {
    if (k > 0) {
      tube[k][0] = max(tube[k].x(), tube[k - 1].x() - down[k]);
      tube[k][1] = min(tube[k].y(), tube[k - 1].y() + up[k]);
    }
    if (tube[k].x() > tube[k].y() + 1e-9) {
      out_stuck = k;
      return false;
    }
  }
  for (int k = n - 2; k >= 0; --k) {
    tube[k][0] = max(tube[k].x(), tube[k + 1].x() - up[k + 1]);
    tube[k][1] = min(tube[k].y(), tube[k + 1].y() + down[k + 1]);
    if (tube[k].x() > tube[k].y() + 1e-9) {
      out_stuck = k;
      return false;
    }
  }
  for (int k = 0; k < n; ++k) {
    double lo = tube[k].x(), hi = max(tube[k].x(), tube[k].y());
    if (k > 0) {
      lo = max(lo, out[k - 1] - down[k]);
      hi = min(hi, out[k - 1] + up[k]);
    }
    const double want =
        has(wish, k) && wish[k] < kNoValue ? wish[k] : (k > 0 ? out[k - 1] : 0.5 * (lo + hi));
    out[k] = clamp(want, lo, max(lo, hi));
  }
  return true;
}

// --- a schedule ------------------------------------------------------------------------

InstantQuery planned_instant(const PlanModel &m, const CurbSchedule &plan, int k) {
  const ScheduleSample &sm = plan.samples[k];
  const double pad = 0.5 * plan.sample_cm;
  InstantQuery q;
  q.s = sm.s;
  q.pitch_deg = sm.pitch_deg;
  q.roll_deg = sm.roll_deg;
  std::uint32_t carry = 0;
  for (int i = 0; i < m.num_legs(); ++i) {
    const WheelPlan &w = plan.wheels[i];
    if (sm.s + pad >= w.s_lift_start && sm.s - pad < w.s_loaded) {
      q.airborne |= 1u << i;
      q.touching |= (sm.s + pad >= w.s_down ? 1u : 0u) << i;
      carry |= (plan.touch_carries && m.is_centre(i) && sm.s - pad >= w.s_down ? 1u : 0u) << i;
    } else if (sm.s - pad >= w.s_loaded) {
      q.on_far |= 1u << i;
    }
    if (m.is_centre(i)) {
      q.x[i] = sm.x[m.side(i)];
    }
  }
  if (carry != 0) {
    carry_touching_centres(m, q, carry);
  }
  return q;
}

double dwell_seconds(const PlannerInput &in, const PlanModel &m, const CurbSchedule &plan, int k) {
  if (!has(plan.samples, k) || !plan.samples[k].stop || !has(plan.samples, k + 1)) {
    return 0.0;
  }
  const ScheduleSample &from = plan.samples[k], &to = plan.samples[k + 1];
  double move = abs(to.b - from.b) / max(0.1, static_cast<double>(in.tuning.base_height_speed));
  for (int i = 0; i < m.num_legs(); ++i) {
    if (m.is_centre(i)) {
      move = max(move, abs(to.x[m.side(i)] - from.x[m.side(i)]) /
                           max(0.1, static_cast<double>(in.tuning.center_shift_speed)));
    }
  }
  // The walk, its servo lag and a settle; a stop is a stop even with
  // nothing to move.
  return move + in.tuning.servo_lag_seconds + kLegSettleSeconds;
}

double level_in_margin(const PlannerInput &in, const PlanModel &m, const LevelIn &level,
                       const InstantQuery &first, double b_first, double from_s) {
  // From the drive stance -- legs where they are, the base at its measured attitude -- to the
  // plan's first level pose, taken as a straight move of legs and base together, the wheels on the
  // ground those down in both and one coming down once within half a centimetre of its surface: its
  // least margin, braking and speeding up (holding its speed, or standing still: without).
  // Reported, not required: how the legs are ordered through it is the executor's (its Prepare),
  // and a straight move is the worst of them for a wheel coming down.
  constexpr int kPoses = 4;
  const int n = m.num_legs();
  const InstantResult r = m.evaluate(first, b_first, true);
  SmallVector<Vec2d, kMaxPlanLegs> from, to, xz;
  std::uint32_t down = 0, lowered = 0;
  for (int i = 0; i < n; ++i) {
    from.push_back(in.legs[i].measured);
    to.push_back(Vec2d(r.leg_x[i], r.leg_z[i]));
    const bool up = (first.airborne >> i) & 1u;
    down |= (!in.legs[i].off_ground && !up ? 1u : 0u) << i;
    lowered |= (in.legs[i].off_ground && !up ? 1u : 0u) << i;
  }
  xz.resize(n);
  const bool steady = level.at_rest || level.hold_speed;
  double least = std::numeric_limits<double>::max();
  for (int pose = 0; pose <= kPoses; ++pose) {
    const double u = double(pose) / kPoses;
    const double s = level.at_rest ? 0.0 : lerp(from_s, level.end_s, u);
    const double b = lerp(in.origin_z, b_first, u);
    const double pitch = lerp(in.attitude_deg.x(), first.pitch_deg, u);
    const double roll = lerp(in.attitude_deg.y(), first.roll_deg, u);
    std::uint32_t support = down;
    for (int i = 0; i < n; ++i) {
      xz[i] = lerp(from[i], to[i], u);
      if (((lowered >> i) & 1u) &&
          xz[i].y() <= m.leg_z_on_surface(i, s, xz[i].x(), b, pitch, roll, false) + 0.5) {
        support |= 1u << i;
      }
    }
    least = min(least, m.pose_margin_at(xz, support, 0, s, b, pitch, roll, !steady));
  }
  return least;
}

double level_in_begins(const PlannerInput &in, const LevelIn &level, std::span<const double> v,
                       double sample_cm) {
  const bool early = level.at_rest || level.at_once || level.hold_speed ||
                     in.terrain.near_side.slope_deg() > kEarlyLevelInSlopeDeg;
  return early ? 0.0 : max(0.0, travel_before(v, sample_cm, level.end_s, level.seconds));
}

Vec2d seat_speeds(const ModelSeat &seat) {
  return Vec2d(seat.shift_speed_cm_s, seat.aft_speed_up_cm_s > 0.0
                                          ? min(seat.shift_speed_cm_s, seat.aft_speed_up_cm_s)
                                          : seat.shift_speed_cm_s);
}

std::uint32_t touch_suffices_for(const PlanModel &m, const CurbSchedule &plan, int leg) {
  std::uint32_t centres = 0;
  for (int i = 0; plan.touch_carries && m.axle(leg) == Axle::REAR && i < m.num_legs(); ++i) {
    centres |= (m.is_centre(i) && m.side(i) == m.side(leg) ? 1u : 0u) << i;
  }
  return centres;
}

std::uint32_t landings_needed(const PlannerInput &in, const PlanModel &m, const CurbSchedule &plan,
                              int leg, std::int64_t *evaluated) {
  const WheelPlan &lifts = plan.wheels[leg];
  if (lifts.held_from_start) {
    return 0;
  }
  std::uint32_t needed = 0;
  const int k =
      clamp(round_to_int(lifts.s_lift_start / plan.sample_cm), 0, count(plan.samples) - 1);
  for (int i = 0; i < m.num_legs(); ++i) {
    const WheelPlan &lands = plan.wheels[i];
    const bool touch = (touch_suffices_for(m, plan, leg) >> i) & 1u;
    if (i == leg || (touch ? lands.s_down : lands.s_loaded) > lifts.s_lift_start) {
      continue;
    }
    InstantQuery q = planned_instant(m, plan, k);
    q.seat_x = in.model.seat.shifts() ? plan.samples[k].seat_x : q.seat_x;
    const std::uint32_t both = (1u << i) | (1u << leg);
    q.airborne |= both;
    q.on_far &= ~both;
    q.carried &= ~both;
    InstantResult r;
    if (!find_pose(m, q, plan.samples[k].b, in.tuning.min_stability_margin, r, evaluated)) {
      needed |= 1u << i;
    }
  }
  return needed;
}

double crossing_seconds(const CurbSchedule &plan) {
  const int num = count(plan.samples);
  double first = std::numeric_limits<double>::max(), last = 0.0;
  for (const WheelPlan &w : plan.wheels) {
    first = w.held_from_start ? first : min(first, w.s_lift_start);
    last = max(last, w.s_loaded);
  }
  double seconds = 0.0;
  for (int k = clamp(round_to_int(min(first, last) / plan.sample_cm), 0, num - 1);
       k < clamp(round_to_int(last / plan.sample_cm), 0, num - 1); ++k) {
    seconds += plan.sample_cm / max(kMinTimingSpeed,
                                    0.5 * (plan.samples[k].v_drive + plan.samples[k + 1].v_drive)) +
               plan.samples[k].dwell_seconds;
  }
  return seconds;
}

namespace {
/**
 * The seat along a plan: as near each instant's own choice (seat_x) as it gets, no faster than it
 * shifts, inside the fore/aft the robot stands with at each (bands). Empty: it cannot follow.
 */
std::vector<double> seat_path(const PlannerInput &in, const CurbSchedule &plan, int k0,
                              std::span<const Vec2d> bands) {
  const int num = count(plan.samples);
  std::vector<double> up(num - k0, 0.0), down(num - k0, 0.0), wish(num - k0), path;
  const Vec2d speed = kSeatSpeedShare * seat_speeds(in.model.seat);
  for (int k = k0; k < num; ++k) {
    wish[k - k0] = plan.samples[k].seat_x;
    if (k > k0) {
      const ScheduleSample &was = plan.samples[k - 1];
      const double seconds =
          plan.sample_cm / max(kMinTimingSpeed, max(plan.samples[k].v, was.v)) + was.dwell_seconds;
      up[k - k0] = speed.x() * seconds;
      down[k - k0] = speed.y() * seconds;
    }
  }
  int stuck = kNone;
  return rate_path(bands, up, down, kNoValue, wish, path, stuck) ? path : std::vector<double>();
}
} // namespace

void complete_plan(const PlannerInput &in, const PlanModel &m, const CrossingStart &start,
                   CurbSchedule &plan) {
  const Tuning &t = in.tuning;
  const int n = m.num_legs();
  const int num = count(plan.samples);
  const LevelIn &level = start.level_in;
  std::vector<double> v(num);
  std::vector<std::uint8_t> stop(num);
  for (int k = 0; k < num; ++k) {
    v[k] = plan.samples[k].v;
    stop[k] = plan.samples[k].stop ? 1 : 0;
  }
  plan.origin = in.origin;
  plan.heading = m.get_heading();
  plan.terrain = in.terrain;
  for (int i = 0; i < n; ++i) {
    WheelPlan &w = plan.wheels[i];
    w.leg = i;
    w.d_up = start.windows[i].d_up;
    w.d_down = start.windows[i].d_down;
    w.eps = start.windows[i].eps;
    w.lambda = start.windows[i].lambda;
    w.from_plane = 0;
    w.to_plane = 1;
  }

  // The level-in.
  const int k0 = clamp(round_to_int(level.end_s / plan.sample_cm), 0, num - 1);
  plan.level_from_s = level.end_s;
  plan.level_in_seconds = level.seconds;
  plan.level_in_latest_s = level.latest_s;
  plan.level_in_from_s = level_in_begins(in, level, v, plan.sample_cm);
  plan.level_in_at_rest = level.at_rest;
  plan.level_in_at_once = level.at_once;
  plan.hold_speed_through_level_in = level.hold_speed;
  plan.approach_margin_cm = level.stance_margin;
  plan.level_in_margin_cm = level_in_margin(in, m, level, planned_instant(m, plan, k0),
                                            plan.samples[k0].b, plan.level_in_from_s);

  // Each sample: the pose with the seat where that instant would have it, then the seat's own way
  // from one to the next, and the margins with it there.
  const bool shifts = in.model.seat.shifts();
  plan.planned_stops = 0;
  plan.planned_max_tilt_deg = 0.0;
  plan.planned_tilt_deg = Vec2d{};
  plan.tilt_range_cm = Vec2d{};
  bool tilted = false;
  std::vector<Vec2d> bands(num - k0, Vec2d(-1e9, 1e9));
  for (int k = 0; k < num; ++k) {
    ScheduleSample &s = plan.samples[k];
    const InstantQuery q = planned_instant(m, plan, k);
    s.v_drive = s.v;
    s.approach = k < k0;
    s.airborne_mask = q.airborne;
    s.dwell_seconds = dwell_seconds(in, m, plan, k);
    plan.planned_stops += s.stop ? 1 : 0;
    s.seat_x = in.model.seat.zero_pivot.x();
    if (k >= k0 && shifts) {
      const InstantResult r = m.evaluate(q, s.b, true);
      ++plan.plan_work;
      s.seat_x = r.seat_x;
      bands[k - k0] = r.seat_band.x() <= r.seat_band.y() ? r.seat_band : bands[k - k0];
    }
    for (int axis = 0; axis < 2; ++axis) {
      const double a = axis == 0 ? s.pitch_deg : s.roll_deg;
      plan.planned_tilt_deg[axis] =
          abs(a) > abs(plan.planned_tilt_deg[axis]) ? a : plan.planned_tilt_deg[axis];
    }
    plan.planned_max_tilt_deg =
        max(plan.planned_max_tilt_deg, inclination_deg(s.pitch_deg, s.roll_deg));
    if (abs(s.pitch_deg) > 1e-9 || abs(s.roll_deg) > 1e-9) {
      plan.tilt_range_cm = Vec2d(tilted ? plan.tilt_range_cm.x() : s.s, s.s);
      tilted = true;
    }
  }
  plan.seat_planned = false;
  plan.seat_end_x = plan.samples.back().seat_x;
  if (shifts) {
    const std::vector<double> path = seat_path(in, plan, k0, bands);
    plan.seat_planned = !path.empty();
    for (int k = k0; k < num && plan.seat_planned; ++k) {
      plan.samples[k].seat_x = path[k - k0];
    }
  }
  // (The approach holds the seat where the crossing begins with it.)
  for (int k = 0; k < k0; ++k) {
    plan.samples[k].seat_x = plan.samples[k0].seat_x;
  }
  plan.min_margin = plan.narrowest_corridor_cm = std::numeric_limits<double>::max();
  for (int k = k0; k < num; ++k) {
    ScheduleSample &s = plan.samples[k];
    InstantQuery q = planned_instant(m, plan, k);
    q.seat_x = shifts ? s.seat_x : q.seat_x;
    const Vec2d heights = standing_heights(m, q, s.b, t.min_stability_margin, &plan.plan_work);
    s.margin = m.evaluate(q, s.b, true).margin;
    ++plan.plan_work;
    s.b_lo = heights.x();
    s.b_hi = heights.y();
    plan.min_margin = min(plan.min_margin, s.margin);
    plan.narrowest_corridor_cm = min(plan.narrowest_corridor_cm, s.b_hi - s.b_lo);
  }

  // Its class and its totals.
  plan.plan_class = plan.planned_stops > 0 ? PlanClass::PLANNED_STOP
                    : tilted               ? PlanClass::TILT
                                           : PlanClass::LEVEL;
  plan.stage = plan.planned_stops > 0 ? PlanStage::STOPS
               : tilted               ? PlanStage::TILT
                                      : PlanStage::LEVEL;
  plan.v_floor = start.cruise;
  const std::vector<std::uint8_t> near_stop = about_stops(v, stop, start.floor);
  for (int k = risen_at(v, start.floor); k < num; ++k) {
    plan.v_floor = near_stop[k] ? plan.v_floor : min(plan.v_floor, v[k]);
  }
  plan.planned_crossing_seconds = crossing_seconds(plan);

  // The wheels whose landing a lift waits for: those that land before it and with which, both up,
  // the robot would not stand.
  for (int j = 0; j < n; ++j) {
    plan.wheels[j].must_be_down_mask = landings_needed(in, m, plan, j, &plan.plan_work);
    plan.wheels[j].touch_suffices_mask =
        plan.wheels[j].must_be_down_mask & touch_suffices_for(m, plan, j);
  }

  // A line for the level-in and every lift and landing, in their order.
  std::vector<std::pair<double, std::string>> events;
  events.emplace_back(
      level.end_s,
      text("%7.1f  level  (levelled in from the drive stance%s, %.2f s; the stance stands %.2f cm "
           "inside its wheels braking or speeding up)",
           level.end_s, level.at_rest ? " standing still" : "", level.seconds,
           level.stance_margin));
  for (int i = 0; i < n; ++i) {
    const WheelPlan &w = plan.wheels[i];
    const std::string &name = in.legs[i].name;
    std::string after;
    for (int j = 0; j < n; ++j) {
      if ((w.must_be_down_mask >> j) & 1u) {
        after += (after.empty() ? "; after " : ", ") + in.legs[j].name;
      }
    }
    const ScheduleSample &lifts = *plan.sample_at(w.s_lift_start);
    events.emplace_back(w.s_lift_start,
                        w.held_from_start
                            ? text("%7.1f  held   %-12s (up from the start)", 0.0, name)
                            : text("%7.1f  lift   %-12s (clear by %.1f, %.2f s ahead%s)  base "
                                   "%+.1f  v %.1f",
                                   w.s_lift_start, name, w.s_clear, w.t_lift, after,
                                   lifts.b - in.origin_z, lifts.v));
    events.emplace_back(w.s_land, text("%7.1f  land   %-12s (past %.1f cm; down at %.1f)", w.s_land,
                                       name, w.d_down, w.s_down));
  }
  std::stable_sort(events.begin(), events.end(),
                   [](const auto &a, const auto &b) { return a.first < b.first; });
  for (auto &[s, line] : events) {
    plan.lines.push_back(std::move(line));
  }
}
} // namespace rammp::curb
