#include <algorithm>
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "rammp_curb/check_plan.hpp"
#include "rammp_curb/curb_planner.hpp"
#include "rammp_curb/plan_parts.hpp"
#include "rammp_curb/speed_law.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
namespace {
/** Samples this far apart (cm). */
constexpr double kSampleCm = 1.0;
/** The speeds tried: the drive speed, the floor and even steps between, so many in all. */
constexpr int kSpeeds = 5;
/**
 * How far (cm) the centre wheels are tried forward of where they stand, for the front wheels, and
 * aft of it, for the rear ones: so much at a time, so many of each.
 */
constexpr double kWalkStepCm = 4.0;
constexpr int kWalks = 5;
/** Rounds of the paths and the timing, which turn on each other. */
constexpr int kRounds = 3;
/** A walk is where it is to be this far (cm) before it is needed, and stays as far after. */
constexpr double kPadCm = 2.0;
/** A lift is begun this much sooner (s) than its leg takes from rest: it was following the chassis. */
constexpr double kSpareSeconds = 0.1;
/** The share of swing_clearance a wheel is over the edge by as it rises. */
constexpr double kRisingOver = 0.8;
/** The chassis keeps this far (cm) inside the heights it is left, where they are wide enough. */
constexpr double kInsideCm = 2.0;

/** Steps of wheels' ways up it takes to plan with, all its tries together: a second or so. */
constexpr double kMostSteps = 2e7;
constexpr double kStepSeconds = 0.01;

/** One try: a speed (cm/s), and how far the centre wheels walk forward and aft (cm). */
struct Try {
  double speed = 0.0;
  double forward = 0.0;
  double aft = 0.0;
};

/** What a try can come to nothing of. */
enum class Miss : std::uint8_t { NONE, ORDER, WALK, STAND, RISE, LEVEL_IN, CHECK };
constexpr int kMisses = 7;

class Steady {
public:
  explicit Steady(const PlannerInput &in)
      : in_(in)
      , t_(in.tuning)
      , m_(in) {}

  CurbSchedule plan();

private:
  /** A plan of this try (true), or what it comes to nothing of. */
  bool attempt(const Try &way, CurbSchedule &out);
  bool miss(Miss what, std::string why) {
    miss_ = what;
    why_ = std::move(why);
    return false;
  }
  void speeds(double speed);
  void time_wheels(CurbSchedule &plan, bool b_planned);
  bool walk_centres(const CurbSchedule &plan, const Try &way);
  bool set_heights(const CurbSchedule &plan);
  double s_at(int k) const { return k * kSampleCm; }
  int index(double s) const { return clamp(round_to_int(s / kSampleCm), 0, num_ - 1); }

  const PlannerInput &in_;
  const Tuning &t_;
  const PlanModel m_;
  CrossingStart start_;
  std::vector<double> level_in_speeds_;
  int num_ = 0;
  /** This try's, by sample: the speed, the centre wheels' fore/aft, the chassis' height. */
  std::vector<double> v_;
  std::vector<double> x_[2];
  std::vector<double> b_;
  std::int64_t looked_ = 0;
  double steps_ = 0.0;
  /**
   * The wheels as the last speed tried times them with the centre wheels where they stand and no
   * heights planned -- how every try of that speed begins, whatever its walk -- and the steps it
   * took, one after the other.
   */
  double begun_speed_ = -1.0;
  std::vector<WheelPlan> begun_wheels_;
  std::vector<double> begun_steps_;
  bool beginning_ = false;
  Miss miss_ = Miss::NONE;
  std::string why_;
};

void Steady::speeds(double speed) {
  // At the one speed from where the robot reaches it, rising or braking from the speed it moves at,
  // and no faster than leaves the level-in its time.
  const double entry = max(0.0, in_.entry_speed_cm_s);
  const double accel = max(1.0, static_cast<double>(t_.acceleration));
  const double decel = max(1.0, static_cast<double>(t_.deceleration));
  v_.assign(num_, speed);
  for (int k = 0; k < num_; ++k) {
    const double s = s_at(k);
    const double braking = sqrt(max(0.0, entry * entry - 2.0 * decel * s));
    v_[k] = max(braking, min(speed, sqrt(entry * entry + 2.0 * accel * s)));
    if (has(level_in_speeds_, k)) {
      v_[k] = start_.level_in.hold_speed ? level_in_speeds_[k] : min(v_[k], level_in_speeds_[k]);
    }
    if (k > 0) {
      v_[k] = min(v_[k], sqrt(v_[k - 1] * v_[k - 1] + 2.0 * accel * kSampleCm));
    }
  }
  for (int k = num_ - 2; k >= 0; --k) {
    v_[k] = min(v_[k], sqrt(v_[k + 1] * v_[k + 1] + 2.0 * decel * kSampleCm));
  }
}

void Steady::time_wheels(CurbSchedule &plan, bool b_planned) {
  // Each wheel over its window with these paths, lifted and set down at the fastest it is driven
  // over it.
  const PlanPaths paths{{x_[0], x_[1]}, b_, b_planned, kSampleCm};
  for (int i = 0; i < m_.num_legs(); ++i) {
    const KeepOff &window = start_.windows[i];
    const WheelMove g = wheel_move(in_, m_, i, window.d_up, window.d_down, paths);
    const double v = *std::max_element(v_.begin() + g.k_up, v_.begin() + g.k_down + 1);
    WheelPlan &w = plan.wheels[i];
    w.t_lift = lift_lead_seconds(g, {v, v}, g.speed_up, t_, kSampleCm) + kSpareSeconds;
    if (t_.braking_deceleration > 0.0f) {
      w.t_lift = max(w.t_lift, brake_lead_seconds(v, kDriveLagSeconds, t_));
    }
    w.s_clear = s_at(g.k_up);
    // (A corner's wheel goes forward as it rises, and driven slowly comes to the edge by that: the
    // lift begun sooner, until it is over it.)
    for (int more = 0; more < 20; ++more) {
      w.s_lift_start = travel_before(v_, kSampleCm, w.s_clear, w.t_lift);
      const double steps =
          (w.t_lift + (g.k_down - g.k_up) * kSampleCm / max(kMinTimingSpeed, v)) / kStepSeconds;
      steps_ += steps;
      if (beginning_) {
        begun_steps_.push_back(steps);
      }
      if (rising(m_, i, g, window.d_up, w.s_lift_start, g.speed_up, v_, paths).over_edge >=
          kRisingOver * t_.swing_clearance) {
        break;
      }
      w.t_lift += 0.1;
    }
    w.t_lift_min = w.t_lift;
    w.t_plant = landing_seconds(g, v, m_.preload(i), t_, kSampleCm);
    w.t_load = kLoadSeconds;
    // (Set down a sample past its window: coming down its wheel goes back a little.)
    w.s_land = s_at(min(g.k_down + 1, num_ - 1));
    w.s_down = travel_after(v_, kSampleCm, w.s_land, w.t_plant);
    w.s_loaded = travel_after(v_, kSampleCm, w.s_down, w.t_load);
    // A corner the stance holds up stays up where it would soon lift again.
    w.held_from_start = in_.legs[i].off_ground && !m_.is_centre(i) &&
                        w.s_lift_start <= start_.level_in.end_s + kHeldCornerLeadCm;
    w.s_lift_start = w.held_from_start ? 0.0 : w.s_lift_start;
  }
}

bool Steady::walk_centres(const CurbSchedule &plan, const Try &way) {
  // Each forward of where it stands while its side's front corner is off the ground; from its
  // landing on to where it stands aft while the rear one is; and home once that has landed.
  const double shift = max(0.1, static_cast<double>(t_.center_shift_speed));
  const double aft = max_aft_walk_per_cm_now(m_.is_climb(), in_.model) * kSampleCm;
  const int first = index(start_.level_in.end_s);
  for (int side = 0; side < 2; ++side) {
    const int leg = start_.centre[side];
    if (leg == kNone) {
      continue;
    }
    // The travel its side's corners are up over: the front ones', the rear ones'.
    Vec2d up[2] = {Vec2d(1e9, -1e9), Vec2d(1e9, -1e9)};
    for (int i = 0; i < m_.num_legs(); ++i) {
      if (!m_.is_centre(i) && m_.side(i) == side) {
        Vec2d &over = up[m_.axle(i) == Axle::REAR ? 1 : 0];
        over = Vec2d(min(over.x(), plan.wheels[i].s_lift_start - kPadCm),
                     max(over.y(), plan.wheels[i].s_loaded + kPadCm));
      }
    }
    if (up[0].y() >= up[1].x() && way.forward + way.aft > 0.0) {
      return miss(Miss::ORDER, "a front wheel is not down before the rear one behind it lifts");
    }
    const double home = in_.legs[leg].measured.x();
    std::vector<Vec2d> bands(num_, Vec2d(-1e6, 1e6));
    std::vector<double> forward(num_, 0.0), back(num_, 0.0), wish(num_, home);
    for (int k = 1; k < num_; ++k) {
      // (Aft no faster than it may on the ground, wherever it is.)
      forward[k] = kSampleCm * shift / max(v_[k], v_[k - 1]);
      back[k] = min(forward[k], aft);
      const double s = s_at(k);
      wish[k] = s <= up[0].y() ? home + way.forward : s <= up[1].y() ? home - way.aft : home;
    }
    // There by the time its front corner lifts -- or, where that is up from the start or lifts as
    // the level-in is done, as soon after it as the wheel can be: whether the robot stands until
    // then, its poses say.
    int there = first + 1;
    for (double walked = 0.0; there < num_ - 1 && walked < way.forward; ++there) {
      walked += forward[there];
    }
    auto stand = [&](int from, double to_s, double x) {
      for (int k = from; k <= index(to_s); ++k) {
        bands[k] = Vec2d(x, x);
      }
    };
    stand(max(there, index(up[0].x())), up[0].y(), home + way.forward);
    stand(max(first, index(up[1].x())), up[1].y(), home - way.aft);
    for (int k = 0; k <= first; ++k) {
      bands[k] = Vec2d(home, home);
    }
    bands[num_ - 1] = Vec2d(home, home);
    int stuck = kNone;
    if (!rate_path(bands, forward, back, home, wish, x_[side], stuck)) {
      return miss(Miss::WALK, text("at %.0f cm the '%s' wheel cannot have walked so far",
                                   s_at(stuck), in_.legs[leg].name));
    }
  }
  return true;
}

bool Steady::set_heights(const CurbSchedule &plan) {
  // The heights the robot stands at, by sample; and through them as near one height as they allow
  // until the last wheel has landed: the middle of what is left between the highest any needs and
  // the lowest any allows. From there to the middle of what its legs have standing on the far side,
  // where the crossing is to leave it.
  const int first = index(start_.level_in.end_s);
  double landed = 0.0;
  for (const WheelPlan &w : plan.wheels) {
    landed = max(landed, w.s_loaded);
  }
  std::vector<Vec2d> bands(num_ - first);
  Vec2d all(-1e9, 1e9);
  for (int k = first; k < num_; ++k) {
    const InstantQuery q = planned_instant(m_, plan, k);
    const Vec2d heights = standing_heights(m_, q, k > first ? b_[k - 1] : in_.origin_z,
                                           t_.min_stability_margin, &looked_);
    if (heights.y() - heights.x() < t_.min_corridor_cm) {
      std::string off;
      for (int i = 0; i < m_.num_legs(); ++i) {
        off += (q.airborne >> i) & 1u ? (off.empty() ? "" : ", ") + in_.legs[i].name : "";
      }
      return miss(Miss::STAND,
                  text("at %.0f cm it does not stand %s%s", s_at(k),
                       off.empty() ? "on every wheel" : "with these off the ground: ", off));
    }
    const double inside = min(kInsideCm, 0.25 * (heights.y() - heights.x()));
    bands[k - first] = Vec2d(heights.x() + inside, heights.y() - inside);
    b_[k] = 0.5 * (heights.x() + heights.y());
    if (s_at(k) <= landed) {
      all = Vec2d(max(all.x(), bands[k - first].x()), min(all.y(), bands[k - first].y()));
    }
  }
  const double most = max(0.1, static_cast<double>(t_.base_height_speed));
  std::vector<double> rate(num_ - first, 0.0);
  for (int k = first + 1; k < num_; ++k) {
    double share = 1.0;
    for (const WheelPlan &w : plan.wheels) {
      // (Slower while a wheel is set down: its leg then turns from going down to following the
      // chassis.)
      const double about = v_[k] * kLandingSettleSeconds;
      share = s_at(k) >= w.s_down - about && s_at(k) <= w.s_loaded + about ? kLandingHeightShare
                                                                           : share;
    }
    rate[k - first] = share * kSampleCm * most / max(v_[k], v_[k - 1]);
  }
  std::vector<double> wish(num_ - first, 0.5 * (all.x() + all.y()));
  for (int k = max(first, floor_to_int(landed / kSampleCm) + 1); k < num_; ++k) {
    wish[k - first] = b_[num_ - 1];
  }
  std::vector<double> path;
  int stuck = kNone;
  // (From the height it stands at, as near as the first pose allows: the level-in is timed for it.)
  const double from = clamp(in_.origin_z, bands[0].x(), bands[0].y());
  if (!rate_path(bands, rate, rate, from, wish, path, stuck)) {
    return miss(Miss::RISE, text("at %.0f cm the chassis cannot be as high as it has to in time",
                                 s_at(first + max(0, stuck))));
  }
  std::copy(path.begin(), path.end(), b_.begin() + first);
  std::fill(b_.begin(), b_.begin() + first, b_[first]);
  return true;
}

bool Steady::attempt(const Try &way, CurbSchedule &out) {
  speeds(way.speed);
  for (int side = 0; side < 2; ++side) {
    const int leg = start_.centre[side];
    x_[side].assign(num_, leg == kNone ? 0.0 : in_.legs[leg].measured.x());
  }
  b_.assign(num_, in_.origin_z);
  CurbSchedule plan;
  plan.sample_cm = kSampleCm;
  plan.wheels.resize(m_.num_legs());
  plan.samples.resize(num_);
  auto put = [&] {
    for (int k = 0; k < num_; ++k) {
      ScheduleSample &s = plan.samples[k];
      s.s = s_at(k);
      s.v = v_[k];
      s.b = b_[k];
      s.x[0] = x_[0][k];
      s.x[1] = x_[1][k];
    }
  };
  if (way.speed != begun_speed_) {
    begun_steps_.clear();
    beginning_ = true;
    time_wheels(plan, false);
    beginning_ = false;
    begun_wheels_ = plan.wheels;
    begun_speed_ = way.speed;
  } else {
    plan.wheels = begun_wheels_;
    for (const double steps : begun_steps_) {
      steps_ += steps;
    }
  }
  for (int round = 0; round < kRounds; ++round) {
    if (!walk_centres(plan, way)) {
      return false;
    }
    time_wheels(plan, round > 0);
    for (const WheelPlan &w : plan.wheels) {
      if (!w.held_from_start && w.s_lift_start < start_.level_in.end_s) {
        return miss(Miss::LEVEL_IN, "a wheel would lift before the level-in is done");
      }
    }
    put();
    if (!set_heights(plan)) {
      return false;
    }
    put();
  }
  complete_plan(in_, m_, start_, plan);
  const PlanCheck found = check_plan(in_, plan);
  if (!found.is_ok()) {
    return miss(Miss::CHECK, found.wrong.front());
  }
  out = std::move(plan);
  return true;
}

CurbSchedule Steady::plan() {
  CurbSchedule out;
  if (!crossing_start(in_, m_, kSampleCm, start_, out.summary)) {
    return out;
  }
  num_ = start_.num_samples;
  level_in_speeds_ = level_in_speeds(in_, start_, kSampleCm);
  // The fastest first, and at each speed the least walk.
  const bool walks = start_.centre[0] != kNone || start_.centre[1] != kNone;
  std::vector<Try> ways;
  for (int i = 0; i < kSpeeds; ++i) {
    const double speed =
        lerp(start_.cruise, max(start_.floor, 1.0), static_cast<double>(i) / (kSpeeds - 1));
    for (int steps = 0; steps <= (walks ? 2 * (kWalks - 1) : 0); ++steps) {
      for (int aft = max(0, steps - kWalks + 1); aft <= min(steps, kWalks - 1); ++aft) {
        ways.push_back({speed, (steps - aft) * kWalkStepCm, aft * kWalkStepCm});
      }
    }
  }
  // What the tries came to nothing of: how many of each, and what the first of them says.
  int misses[kMisses] = {};
  std::string first_of[kMisses];
  int num_tried = 0;
  auto what_of = [](const Try &way) {
    return text("%.1f cm/s, the centre wheels %.0f cm forward and %.0f aft", way.speed, way.forward,
                way.aft);
  };
  auto most = [&] { return static_cast<int>(std::max_element(misses, misses + kMisses) - misses); };
  for (const Try &way : ways) {
    if (steps_ > kMostSteps) {
      break;
    }
    ++num_tried;
    if (attempt(way, out)) {
      out.plan_work += looked_;
      std::string made = what_of(way);
      if (num_tried > 1) {
        made += text(" (%d tried before it; most often: %s)", num_tried - 1, first_of[most()]);
      }
      out.lines.push_back(std::move(made));
      return out;
    }
    const int kind = static_cast<int>(miss_);
    if (misses[kind]++ == 0) {
      first_of[kind] = text("at %s, %s", what_of(way), why_);
    }
  }
  out = CurbSchedule();
  out.plan_work = looked_;
  out.summary = text("no steady crossing, level, in %d tries%s; in %d of them for this: %s",
                     num_tried, num_tried < count(ways) ? " (and no time for more)" : "",
                     misses[most()], first_of[most()]);
  for (int i = 0; i < kMisses; ++i) {
    if (misses[i] > 0) {
      out.lines.push_back(text("%d tries: %s", misses[i], first_of[i]));
    }
  }
  return out;
}

class SteadyPlanner final : public CurbPlanner {
public:
  SteadyPlanner()
      : CurbPlanner("steady", "One speed, as near one height as the legs allow, level, the centre "
                              "wheels forward for the front wheels and aft for the rear ones: the "
                              "fastest of a few such plans.") {}

protected:
  CurbSchedule make(const PlannerInput &in) const override { return Steady(in).plan(); }
};
} // namespace

const CurbPlanner &steady_planner() {
  // (Never destroyed: a plan may still be made as the program ends.)
  static const SteadyPlanner &planner = *new SteadyPlanner;
  return planner;
}

} // namespace rammp::curb
