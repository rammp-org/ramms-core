#include "rammp_curb/back_out.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "rammp_curb/check_plan.hpp"
#include "rammp_curb/executor.hpp"
#include "rammp_curb/plan_parts.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {

namespace {
Vec2d x_turned(const Vec2d &xz) { return Vec2d(-xz.x(), xz.y()); }
Vec2d range_turned(const Vec2d &range) { return Vec2d(-range.y(), -range.x()); }

/** Once back, the centre wheels walk to the drive stance's fore/aft this much (cm) for each cm the
 * robot rolls, for so many samples at the most. */
constexpr double kHomeWalkPerCm = 0.3;
constexpr int kHomeSamples = 100;
/** The chassis goes up and down on the way back no faster than this share of what it can. */
constexpr double kHeightShare = 0.8;
/**
 * The wheels are timed so often. Where one has to be down before the next is up, the robot goes at
 * this share of the speed that leaves time for both; not slower than this (cm/s).
 */
constexpr int kRounds = 4;
constexpr double kCreepShare = 0.8;
constexpr double kLeastSpeed = 1.0;
/** A lift begins this much (s) sooner than it need. */
constexpr double kSpareSeconds = 0.2;
} // namespace

LevelState LevelState::turned_about() const {
  LevelState out = *this;
  out.attitude = attitude.turned_about();
  out.near_bias = far_bias;
  out.far_bias = near_bias;
  out.filtered_attitude_deg = filtered_attitude_deg * -1.0;
  return out;
}

RobotModel turned_about(const RobotModel &model) {
  RobotModel out = model;
  for (ModelLeg &leg : out.legs) {
    leg.y = -leg.y;
    leg.zero_pose = x_turned(leg.zero_pose);
    leg.axle = leg.axle == Axle::FRONT  ? Axle::REAR
               : leg.axle == Axle::REAR ? Axle::FRONT
                                        : leg.axle;
    leg.four_bar = leg.four_bar.turned_about();
  }
  out.seat.zero_pivot = x_turned(out.seat.zero_pivot);
  out.seat.payload_offset = x_turned(out.seat.payload_offset);
  out.seat.x_range = range_turned(out.seat.x_range);
  out.center_of_mass =
      Vec3d(-model.center_of_mass.x(), -model.center_of_mass.y(), model.center_of_mass.z());
  return out;
}

Terrain turned_about(const Terrain &terrain) {
  Terrain out = terrain;
  out.near_side = terrain.far_side;
  out.far_side = terrain.near_side;
  out.edge_normal = terrain.edge_normal * -1.0;
  out.edge_direction = terrain.edge_direction * -1.0;
  out.edge_point[2] =
      out.near_side.height_at(Vec2d(terrain.edge_point.x(), terrain.edge_point.y()));
  out.step_height_cm = -terrain.step_height_cm;
  out.step_height_range_cm = range_turned(terrain.step_height_range_cm);
  // (The robot has come over it: it is there as far as it goes back.)
  out.far_depth_cm = 0.0f;
  out.far_depth_observed = false;
  return out;
}

PlannerInput turned_about(const PlannerInput &in) {
  PlannerInput out = in;
  out.model = turned_about(in.model);
  for (PlannerLeg &leg : out.legs) {
    leg.measured = x_turned(leg.measured);
    leg.grid = leg.grid.turned_about();
  }
  out.terrain = turned_about(in.terrain);
  out.heading = in.heading * -1.0;
  out.attitude_deg = in.attitude_deg * -1.0;
  out.entry_speed_cm_s = 0.0;
  out.on_the_move = false;
  out.finish.centre_x = -in.finish.centre_x;
  out.finish.seat_x = -in.finish.seat_x;
  out.seat_fallback.x_range = range_turned(in.seat_fallback.x_range);
  return out;
}

ExecMeasure turned_about(const ExecMeasure &measure) {
  ExecMeasure out = measure;
  out.forward = measure.forward * -1.0;
  out.frame.x = measure.frame.x * -1.0;
  out.frame.y = measure.frame.y * -1.0;
  out.attitude_deg = measure.attitude_deg * -1.0;
  out.speed_cm_s = -measure.speed_cm_s;
  for (TerrainProbe &probe : out.probes) {
    probe.ahead_cm = -probe.ahead_cm;
  }
  for (ExecLeg &leg : out.legs) {
    leg.xz = x_turned(leg.xz);
    leg.lag_x = -leg.lag_x;
    leg.hip_turn_per_cm_x = leg.hip_turn_per_cm_x * -1.0;
  }
  out.seat.pivot = x_turned(measure.seat.pivot);
  out.seat.pitch_rad = -measure.seat.pitch_rad;
  return out;
}

ExecCommand turned_about(const ExecCommand &command) {
  ExecCommand out = command;
  for (double &x : out.leg_x) {
    x = -x;
  }
  out.seat_x = -command.seat_x;
  out.drive_speed = -command.drive_speed;
  return out;
}

/** The way back is held to what any plan is from this far (cm) short of where the robot stands. */
constexpr double kBackFromSpareCm = 6.0;
/** No bound on the chassis' height (cm). */
constexpr double kNoBandCm = 1e6;

/** back_out_plan at one speed (cm/s). */
static bool back_out_at(double speed, const PlannerInput &in, const CurbSchedule &plan,
                        double come_cm, CurbSchedule &out, std::string &out_why) {
  const int all = count(plan.samples);
  const double ds = plan.sample_cm;
  const int first = clamp(ceil_to_int(plan.level_from_s / ds - 1e-6), 0, max(0, all - 1));
  if (!plan.is_valid() || all - first < 2 || count(plan.wheels) != count(in.legs)) {
    out_why = "there is no plan to go back along";
    return false;
  }
  const double end = (all - 1) * ds;
  // Where the robot is on the way back.
  const double from_s = max(0.0, end - come_cm - kBackFromSpareCm);
  PlannerInput back = turned_about(in);
  back.origin = plan.origin + plan.heading * end;
  back.heading = plan.heading * -1.0;
  if (plan.seat_fallback && in.seat_fallback.set) {
    back.model.seat.height_cm = back.seat_fallback.height_cm;
    back.model.seat.x_range = back.seat_fallback.x_range;
  }
  const PlanModel m(back);
  const Tuning &t = back.tuning;
  const int n = m.num_legs();

  out = CurbSchedule();
  out.plan_class = PlanClass::LEVEL;
  out.planner = plan.planner;
  out.sample_cm = ds;
  out.centres_held = plan.centres_held;
  out.seat_height_cm = plan.seat_height_cm;
  out.seat_x_range = range_turned(plan.seat_x_range);

  CrossingStart start;
  start.cruise = speed;
  start.floor = min(speed, static_cast<double>(t.drive_speed * t.min_speed_fraction));
  for (int i = 0; i < n; ++i) {
    if (m.is_centre(i)) {
      start.centre[m.side(i)] = i;
    } else if (m.axle(i) == Axle::REAR) {
      start.rear_mask[m.side(i)] |= 1u << i;
    }
    KeepOff window;
    keep_off_window(m.radius(i), m.tyre_width(i), m.roll_direction(i), back.terrain.edge_normal,
                    m.is_climb(), t, window.d_up, window.d_down, window.eps, window.lambda);
    start.windows.push_back(window);
  }

  // The plan's poses, last first; then on in the last of them, the centre wheels walked back to
  // where the drive stance has them.
  std::vector<double> seat;
  for (int k = 0; k < all - first; ++k) {
    const ScheduleSample &from = plan.samples[all - 1 - k];
    ScheduleSample to;
    to.s = k * ds;
    // (At a planned stop the poses go from one sample's to the next: it rests at the one before.)
    to.stop = k + 1 < all - first && plan.samples[all - 2 - k].stop;
    // (Slow, it was slow for its poses; but not as it set off.)
    to.v = to.stop ? 0.0 : clamp(from.v, start.floor, speed);
    to.b = from.b;
    to.pitch_deg = -from.pitch_deg;
    to.roll_deg = -from.roll_deg;
    to.x[0] = -from.x[1];
    to.x[1] = -from.x[0];
    out.samples.push_back(to);
    seat.push_back(-from.seat_x);
  }
  const double walk = ds * min(kHomeWalkPerCm, static_cast<double>(t.center_shift_speed) / speed);
  for (bool home = false; !home && count(out.samples) < all + kHomeSamples;) {
    ScheduleSample to = out.samples.back();
    to.s += ds;
    to.stop = false;
    to.v = speed;
    home = true;
    for (int side = 0; side < 2; ++side) {
      if (start.centre[side] != kNone) {
        const double x = back.legs[start.centre[side]].measured.x();
        to.x[side] += clamp(x - to.x[side], -walk, walk);
        home = home && abs(to.x[side] - x) < 1e-6;
      }
    }
    out.samples.push_back(to);
    seat.push_back(seat.back());
  }
  const int num = count(out.samples);
  start.num_samples = num;

  // Each wheel no longer off the ground than its leg takes, up before its window and down after it:
  // at this speed that is a part of the way it was off it as the robot came. And the chassis' height
  // through what the legs on the ground reach, as near the plan's as it may.
  std::vector<double> x[2], b(num), v(num);
  for (const ScheduleSample &s : out.samples) {
    x[0].push_back(s.x[0]);
    x[1].push_back(s.x[1]);
  }
  for (int k = 0; k < num; ++k) {
    b[k] = out.samples[k].b;
    v[k] = max(kMinTimingSpeed, out.samples[k].v);
  }
  std::vector<double> wish = b;
  PlanPaths paths;
  paths.x[0] = x[0];
  paths.x[1] = x[1];
  paths.b_planned = true;
  paths.sample_cm = ds;
  out.wheels.resize(n);
  for (int again = 0; again < kRounds; ++again) {
    paths.b = b;
    for (int i = 0; i < n; ++i) {
      WheelPlan &w = out.wheels[i];
      const WheelMove g =
          wheel_move(back, m, i, start.windows[i].d_up, start.windows[i].d_down, paths);
      w.t_lift = w.t_lift_min =
          lift_lead_seconds(g, {speed, speed}, g.speed_up, t, ds) + kSpareSeconds;
      w.t_plant = landing_seconds(g, speed, m.preload(i), t, ds);
      w.t_load = kLoadSeconds;
      w.s_clear = g.k_up * ds;
      w.s_lift_start = travel_before(v, ds, w.s_clear, w.t_lift);
      w.s_land = g.k_down * ds;
      w.s_down = travel_after(v, ds, w.s_land, w.t_plant);
      w.s_loaded = travel_after(v, ds, w.s_down, w.t_load);
    }
    // Where plan had one wheel loaded before it lifted the next, the next has to be down again
    // before the one is lifted: slower there, where at this speed their legs would take too much of
    // the way between their windows for that.
    if (again + 1 < kRounds) {
      for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
          const WheelPlan &lifts = out.wheels[i], &lands = out.wheels[j];
          if (i == j || plan.wheels[j].s_lift_start < plan.wheels[i].s_loaded - ds ||
              lifts.s_lift_start >= lands.s_loaded || lifts.s_clear < lands.s_land) {
            continue;
          }
          const double way = max(ds, lifts.s_clear - lands.s_land);
          const double creep =
              max(kLeastSpeed, kCreepShare * way / (lands.t_plant + lands.t_load + lifts.t_lift));
          for (int k = max(0, floor_to_int(lands.s_land / ds));
               k <= min(num - 1, ceil_to_int(lifts.s_clear / ds)); ++k) {
            v[k] = out.samples[k].stop ? v[k] : min(v[k], creep);
            out.samples[k].v = out.samples[k].stop ? 0.0 : v[k];
          }
        }
      }
    }
    std::vector<Vec2d> bands;
    std::vector<double> rate;
    for (int k = 0; k < num; ++k) {
      InstantQuery q = planned_instant(m, out, k);
      if (back.model.seat.shifts()) {
        q.seat_x = seat[k];
      }
      if (k * ds < from_s) {
        bands.push_back(Vec2d(-kNoBandCm, kNoBandCm));
      } else {
        const Vec2d heights =
            standing_heights(m, q, wish[k], t.min_stability_margin, &out.plan_work);
        const double off = 0.5 * t.min_corridor_cm;
        bands.push_back(Vec2d(heights.x() + off, heights.y() - off));
      }
      // (Slower while a wheel is set down: its leg turns from going down to following the chassis.)
      const double about = v[k] * kLandingSettleSeconds, s = k * ds;
      const bool landing = any_of(out.wheels, [&](const WheelPlan &w) {
        return s >= w.s_down - about && s <= w.s_loaded + about;
      });
      rate.push_back((landing ? kLandingHeightShare : kHeightShare) * t.base_height_speed * ds /
                     v[k]);
    }
    // (Every wheel back, to the middle of what the legs have there.)
    double landed = 0.0;
    for (const WheelPlan &w : out.wheels) {
      landed = max(landed, w.s_loaded);
    }
    for (int k = floor_to_int(landed / ds) + 1; k < num; ++k) {
      wish[k] = 0.5 * (bands.back().x() + bands.back().y());
    }
    int stuck = kNone;
    if (!rate_path(bands, rate, rate, kNoValue, wish, b, stuck)) {
      out_why = text("at %.0f cm of the way back the robot has no height it stands at",
                     stuck == kNone ? 0.0 : stuck * ds);
      return false;
    }
    for (int k = 0; k < num; ++k) {
      out.samples[k].b = b[k];
    }
  }
  complete_plan(back, m, start, out);
  if (back.model.seat.shifts()) {
    // The seat too goes back the way it came.
    out.min_margin = out.narrowest_corridor_cm = std::numeric_limits<double>::max();
    for (int k = 0; k < num; ++k) {
      ScheduleSample &to = out.samples[k];
      InstantQuery q = planned_instant(m, out, k);
      q.seat_x = to.seat_x = seat[k];
      const Vec2d heights = standing_heights(m, q, to.b, t.min_stability_margin, &out.plan_work);
      to.margin = m.evaluate(q, to.b, true).margin;
      to.b_lo = heights.x();
      to.b_hi = heights.y();
      out.min_margin = min(out.min_margin, to.margin);
      out.narrowest_corridor_cm = min(out.narrowest_corridor_cm, to.b_hi - to.b_lo);
    }
    out.seat_planned = true;
    out.seat_end_x = seat.back();
    // (Which landings a lift waits for turns on where the seat is.)
    for (int i = 0; i < n; ++i) {
      out.wheels[i].must_be_down_mask = landings_needed(back, m, out, i, &out.plan_work);
      out.wheels[i].touch_suffices_mask =
          out.wheels[i].must_be_down_mask & touch_suffices_for(m, out, i);
    }
  }
  out.summary = text("back out of it at %.0f cm/s, margin %.2f cm", speed, out.min_margin);
  const PlanCheck found = check_plan(back, out, PlanFrom::MIDWAY, from_s);
  if (!found.is_ok()) {
    out_why = found.wrong.empty() ? std::string("?") : found.wrong.front();
    return false;
  }
  return true;
}

bool back_out_plan(const PlannerInput &in, const CurbSchedule &plan, double come_cm,
                   CurbSchedule &out, std::string &out_why) {
  // (Slower where one wheel has to be down just as the next one lifts: at speed its leg takes too
  // much of the way for that. What is said is why not at the least.)
  return any_of(kBackOutSpeeds,
                [&](double speed) { return back_out_at(speed, in, plan, come_cm, out, out_why); });
}

} // namespace rammp::curb
