#include "rammp_curb_sim/dry_run.hpp"

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "rammp_curb/terrain_fit.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/small_vector.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
namespace {
/** A trapezoid tracker: the command c moving at cv toward target. */
void track(double &c, double &cv, double target, double speed, double accel, double dt) {
  const double gap = target - c;
  const double want = sign(gap) * min(speed, sqrt(2.0 * accel * abs(gap)));
  cv += clamp(want - cv, -accel * dt, accel * dt);
  c += cv * dt;
  if ((target - c) * gap < 0.0 && abs(cv) <= accel * dt * 1.01) {
    c = target;
    cv = 0.0;
  }
}

/** What the dry run keeps of one leg. */
struct DryLeg {
  double c = 0.0;  // commanded height (chassis z)
  double cv = 0.0; // its rate
  double h = 0.0;  // the leg's height, a lag behind
  double x = 0.0;  // a 5-bar's fore/aft, a lag behind its command
  double cx = 0.0; // a 5-bar's commanded fore/aft
  /**
   * The most its clearance profile asks over its window (world), and
   * where it is highest before the landing.
   */
  double z_top = 0.0;
  double s_drop = 0.0;
};

/**
 * The plan between its samples: the chassis height, the centre wheels'
 * fore/aft and the base's attitude.
 */
struct PlanAt {
  double b = 0.0;
  double x[2] = {0.0, 0.0};
  double pitch = 0.0;
  double roll = 0.0;
};
} // namespace

DryRunResult dry_run(const PlannerInput &in, const CurbSchedule &plan,
                     const DryRunOptions &options) {
  DryRunResult out;
  if (!plan.is_valid() || count(plan.samples) < 2 || count(plan.wheels) != count(in.legs)) {
    out.notes.push_back("no plan to run");
    return out;
  }
  PlannerInput at_plan = in;
  at_plan_origin(at_plan, plan);
  const PlanModel m(at_plan);
  const Tuning &t = in.tuning;
  const int n = m.num_legs();
  const double dt = max(1e-4, options.dt);
  const double tau = max(1e-3, t.servo_lag_seconds * options.lag_scale);
  const double leg_speed = max(1.0, static_cast<double>(t.leg_speed));
  const double leg_accel = max(1.0, static_cast<double>(t.leg_acceleration));
  const double css = max(0.1, static_cast<double>(t.center_shift_speed));
  const double bh = max(0.1, static_cast<double>(t.base_height_speed));
  const double floor = clamp(static_cast<double>(t.min_speed_fraction), 0.0, 1.0) * t.drive_speed;
  const double s_end = plan.samples.back().s;
  const double ds = plan.sample_cm;
  const int last = count(plan.samples) - 1;
  auto at = [&](double s) -> const ScheduleSample & { return *plan.sample_at(s); };
  auto between = [&](double s) {
    const double u = clamp(s / plan.sample_cm, 0.0, static_cast<double>(last));
    const int k = min(last - 1, floor_to_int(u));
    const ScheduleSample &p0 = plan.samples[k];
    const ScheduleSample &p1 = plan.samples[k + 1];
    // Past a planned stop the robot leaves from where it re-posed to.
    const double a = p0.stop ? 1.0 : u - k;
    PlanAt there;
    there.b = lerp(p0.b, p1.b, a);
    there.x[0] = lerp(p0.x[0], p1.x[0], a);
    there.x[1] = lerp(p0.x[1], p1.x[1], a);
    there.pitch = lerp(p0.pitch_deg, p1.pitch_deg, a);
    there.roll = lerp(p0.roll_deg, p1.roll_deg, a);
    return there;
  };
  auto centre_side = [&](int i) { return m.side(i); };
  auto note = [&](const std::string &s) {
    if (count(out.notes) < 8) {
      out.notes.push_back(s);
    }
  };
  // The planned stops, and the runs under the floor about them (the slowing into a stop and the
  // rise out of it), where the speed may be low -- and a few samples more, for the run's own
  // following a tick behind.
  constexpr int kStopPad = 3;
  std::vector<int> stops;
  std::vector<std::uint8_t> at_stop;
  at_stop.assign(count(plan.samples), 0);
  for (int k = 0; k <= last; ++k) {
    if (!plan.samples[k].stop) {
      continue;
    }
    stops.push_back(k);
    int j = k;
    for (; j >= 0 && (j == k || plan.samples[j].v < floor - 1e-6); --j) {
      at_stop[j] = 1;
    }
    for (int p = 0; p < kStopPad && j - p >= 0; ++p) {
      at_stop[j - p] = 1;
    }
    for (j = k; j <= last && (j == k || plan.samples[j].v < floor - 1e-6); ++j) {
      at_stop[j] = 1;
    }
    for (int p = 0; p < kStopPad && j + p <= last; ++p) {
      at_stop[j + p] = 1;
    }
  }

  // Each leg's lifted carry: the most its profile asks over the window,
  // and where its drop begins (as the planner times it).
  std::vector<DryLeg> legs;
  legs.resize(n);
  for (int i = 0; i < n; ++i) {
    const WheelPlan &w = plan.wheels[i];
    DryLeg &l = legs[i];
    l.h = l.c = in.legs[i].measured.y();
    l.x = l.cx = in.legs[i].measured.x();
    auto x_at = [&](double s, double z) {
      return m.is_centre(i) ? at(s).x[centre_side(i)] : m.corner_x(i, z - at(s).b);
    };
    // Carried at ZTop (world), a corner's wheel sits where its 4-bar puts it at that height: the
    // most the profile asks there, found again from where the last guess put the wheel (from where
    // it stands, first).
    l.z_top = -std::numeric_limits<double>::max();
    for (int pass = 0; pass < 4; ++pass) {
      double top = -std::numeric_limits<double>::max();
      for (double s = w.s_clear; s <= w.s_land + 1e-6; s += ds) {
        const double z_at = pass == 0 ? in.legs[i].measured.y() + at(s).b : l.z_top;
        top = max(top, m.clearance_z(i, m.wheel_xy(i, s, x_at(s, z_at))));
      }
      l.z_top = pass == 0 ? top : max(l.z_top, top);
    }
    l.s_drop = w.s_land;
    double z_max = -std::numeric_limits<double>::max();
    for (double s = w.s_land; s >= w.s_land - 2.5 * m.radius(i); s -= ds) {
      const double z = m.clearance_z(i, m.wheel_xy(i, s, x_at(s, l.z_top)));
      if (z > z_max + 1e-6) {
        z_max = z;
        l.s_drop = s;
      }
    }
  }

  double s = 0.0, v = max(0.0, in.entry_speed_cm_s), time = 0.0;
  bool moved = v >= 5.0, risen = v >= floor, rising = !risen;
  double peak = v, stop_for = 0.0;
  // A planned stop under way: its sample, the chassis height at rest
  // moving to where the robot leaves from, and how long it has rested.
  int next_stop = 0;
  int dwelling = kNone;
  double dwell_b = 0.0, dwell_for = 0.0;
  out.min_speed_cm_s = std::numeric_limits<double>::max();
  const double acc = max(1.0, static_cast<double>(t.acceleration));
  const double dec = max(1.0, static_cast<double>(t.deceleration));
  while (s < s_end && time < options.max_seconds) {
    PlanAt ahead, now;
    if (dwelling != kNone) {
      // At rest at the stop while the centre wheels and the chassis move to the next sample's
      // (within center_shift_speed and base_height_speed); on once they are there and the legs have
      // settled.
      const ScheduleSample &to = plan.samples[min(last, dwelling + 1)];
      dwell_b += clamp(to.b - dwell_b, -bh * dt, bh * dt);
      now.b = dwell_b;
      now.x[0] = to.x[0];
      now.x[1] = to.x[1];
      now.pitch = to.pitch_deg;
      now.roll = to.roll_deg;
      ahead = now;
      dwell_for += dt;
      bool there = abs(dwell_b - to.b) < 1e-6;
      for (int i = 0; i < n; ++i) {
        there = there && abs(legs[i].c - legs[i].h) < 0.05 &&
                (!m.is_centre(i) || abs(legs[i].x - legs[i].cx) < 0.05);
      }
      if (there || dwell_for > 10.0) {
        if (!there) {
          note(text("%.1f cm: the planned stop's re-pose did not settle in 10 s", s));
        }
        out.planned_dwell_seconds += dwell_for;
        dwelling = kNone;
        ++next_stop;
      }
      time += dt;
    } else {
      // The speed: the plan's a sample ahead (from rest, the first
      // sample's), within the ramps; braked onto a planned stop.
      double want = at(s + ds).v;
      if (has(stops, next_stop)) {
        const double ss = plan.samples[stops[next_stop]].s;
        want = min(want, sqrt(2.0 * dec * max(0.0, ss - s)));
      }
      v = max(0.0, v + clamp(want - v, -dec * dt, acc * dt));
      s += v * dt;
      if (has(stops, next_stop)) {
        const double ss = plan.samples[stops[next_stop]].s;
        if (s >= ss - 0.05 && v <= dec * dt * 2.0) {
          // At the stop.
          s = ss;
          v = 0.0;
          dwelling = stops[next_stop];
          dwell_b = plan.samples[dwelling].b;
          dwell_for = 0.0;
          ++out.planned_stops;
        }
      }
      time += dt;
      // Legs are commanded a servo lag ahead: a leg that lags its command by that much is where the
      // plan wants it now. The plan's chassis height, attitude and centre-wheel fore/aft between
      // its samples, linearly.
      ahead = between(s + v * t.servo_lag_seconds);
      now = between(s);
    }
    const ScheduleSample &here = at(s);
    const double b = now.b;
    const double s_ahead = s + v * t.servo_lag_seconds;
    // Legs.
    std::uint32_t planted = 0;
    for (int i = 0; i < n; ++i) {
      const WheelPlan &w = plan.wheels[i];
      DryLeg &l = legs[i];
      const bool air = w.held_from_start ? s < w.s_land : (s >= w.s_lift_start && s < w.s_down);
      const bool far_side = s >= w.s_down;
      if (m.is_centre(i)) {
        l.cx = ahead.x[centre_side(i)];
        l.x += clamp(l.cx - l.x, -css * dt, css * dt);
      }
      const double x = m.is_centre(i) ? l.x : m.corner_x(i, l.h);
      double target = 0.0;
      if (!air) {
        target = m.leg_z_on_surface(i, s_ahead, x, ahead.b, ahead.pitch, ahead.roll, far_side);
        planted |= 1u << i;
      } else if (s < l.s_drop || (w.held_from_start && s < w.s_clear)) {
        target = m.leg_z_for_world_z(i, x, l.z_top, ahead.b, ahead.pitch, ahead.roll);
      } else if (s < w.s_land) {
        double need = m.support_z(i, m.wheel_xy(i, s_ahead, x), true);
        for (double sa = s; sa <= min(w.s_land, s + v * 0.3); sa += ds) {
          need = max(need, m.clearance_z(i, m.wheel_xy(i, sa, x)));
        }
        target = m.leg_z_for_world_z(i, x, need, ahead.b, ahead.pitch, ahead.roll);
      } else {
        target = m.leg_z_on_surface(i, s_ahead, x, ahead.b, ahead.pitch, ahead.roll, true);
      }
      track(l.c, l.cv, target, leg_speed, leg_accel, dt);
      l.h += (l.c - l.h) * min(1.0, dt / tau);
      if (m.is_centre(i)) {
        const Vec2d reach = m.reach(i, l.cx);
        if (reach.x() > reach.y() || l.c < reach.x() - 1e-6 || l.c > reach.y() + 1e-6) {
          ++out.knee_violations;
          note(text("%.1f cm: leg %d commanded to (%.1f, %.1f), outside its reach %.1f..%.1f", s, i,
                    l.cx, l.c, reach.x(), reach.y()));
        }
      }
    }
    if (here.approach) {
      continue;
    }
    // The checks.
    SmallVector<Vec2d, kMaxPlanLegs> xz;
    std::uint32_t support = 0, on_far = 0;
    double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sr = 0, sxr = 0, syr = 0;
    std::string residuals;
    int num_support = 0;
    // (A centre wheel down, not yet loaded, carries for its rear's lift where the plan has it so:
    // Curb.RearLiftAtCentreTouchdown -- at this sample's travel, as its sets are taken.)
    InstantQuery sets;
    sets.airborne = here.airborne_mask;
    carry_touching_centres(m, sets, plan.carried_at(here.s, here.airborne_mask));
    for (int i = 0; i < n; ++i) {
      const WheelPlan &w = plan.wheels[i];
      const DryLeg &l = legs[i];
      const double x = m.is_centre(i) ? l.x : m.corner_x(i, l.h);
      const double d = m.distance_past(i, s, x);
      // Carrying the robot: on the ground and loaded, as the plan has it
      // (a wheel just set down takes kLoadSeconds to take its share).
      const bool on_ground = ((planted >> i) & 1u) && !((sets.airborne >> i) & 1u);
      const bool far_side = s >= w.s_down;
      xz.push_back(Vec2d(x, l.h));
      if (on_ground) {
        support |= 1u << i;
        on_far |= (far_side ? 1u : 0u) << i;
        if (d > w.d_up + 1e-3 && d < w.d_down - 1e-3) {
          ++out.keep_off_violations;
          note(text("%.1f cm: leg %d on the ground %.1f cm past the edge, inside %.1f..%.1f", s, i,
                    d, w.d_up, w.d_down));
        }
        // The base the legs' lag would give: each support leg off the
        // height its plane wants with the base as planned.
        const double need = m.leg_z_on_surface(i, s, x, b, now.pitch, now.roll, far_side);
        const double r = l.h - need;
        residuals += text(" %d:%+.2f", i, r);
        const double y = m.leg_y(i);
        sx += x;
        sy += y;
        sxx += x * x;
        syy += y * y;
        sxy += x * y;
        sr += r;
        sxr += x * r;
        syr += y * r;
        ++num_support;
      } else if (d >= w.d_up && d <= w.d_down) {
        const Vec3d c = m.wheel_centre(i, s, x, l.h, b, now.pitch, now.roll);
        const double rim = m.clearance_z(i, Vec2d(c.x(), c.y())) - t.swing_clearance;
        if (c.z() - rim < 0.0) {
          note(text("%.1f cm: leg %d's wheel %.2f cm into the terrain, %.1f cm past the edge "
                    "(window %.1f..%.1f; lift at %.1f, clear by %.1f)",
                    s, i, rim - c.z(), d, w.d_up, w.d_down, w.s_lift_start, w.s_clear));
        }
        out.min_swing_clearance_cm = min(out.min_swing_clearance_cm, c.z() - rim);
      }
    }
    if (is_forbidden_set(in.model, sets.airborne, in.terrain.step_height_cm >= 0.0f)) {
      ++out.forbidden_sets;
      note(text("%.1f cm: a forbidden set is off the ground (mask %x)", s, here.airborne_mask));
    }
    // The lagging robot's margin, its base at the planned height and
    // attitude; standing still at a stop.
    const double margin =
        m.pose_margin_at(xz, support, on_far, s, b, now.pitch, now.roll, dwelling == kNone);
    if (margin < 0.0) {
      note(text("%.1f cm: the robot stands %.2f cm outside its support (mask %x, the plan's off "
                "the ground %x)",
                s, -margin, support, here.airborne_mask));
    }
    out.min_margin_cm = min(out.min_margin_cm, margin);
    if (num_support >= 3) {
      // R = a + b x + c y, least squares: the tilt the support legs' errors
      // would put on a base standing on them, against the plan's.
      const double feet = num_support;
      const double a11 = feet, a12 = sx, a13 = sy, a22 = sxx, a23 = sxy, a33 = syy;
      const double det = a11 * (a22 * a33 - a23 * a23) - a12 * (a12 * a33 - a23 * a13) +
                         a13 * (a12 * a23 - a22 * a13);
      if (abs(det) > 1e-9) {
        const double det_b = a11 * (sxr * a33 - a23 * syr) - sr * (a12 * a33 - a23 * a13) +
                             a13 * (a12 * syr - sxr * a13);
        const double det_c = a11 * (a22 * syr - sxr * a23) - a12 * (a12 * syr - sxr * a13) +
                             sr * (a12 * a23 - a22 * a13);
        const double bx = det_b / det, cy = det_c / det;
        const double error = max(abs(rad_to_deg(atan(bx))), abs(rad_to_deg(atan(cy))));
        if (error > 0.5 && error > out.max_attitude_error_deg) {
          note(text("%.1f cm: the support legs' lag tilts the base %.2f deg off the plan "
                    "(residuals by leg, cm:%s)",
                    s, error, residuals));
        }
        out.max_attitude_error_deg = max(out.max_attitude_error_deg, error);
      }
    }
    out.max_planned_tilt_deg = max(out.max_planned_tilt_deg, inclination_deg(now.pitch, now.roll));
    // The speed.
    moved = moved || v >= 5.0;
    if (rising) {
      peak = max(peak, v);
      if (v >= floor || v < peak - 2.0) {
        rising = false;
        risen = true;
      }
    }
    const bool near_stop = dwelling != kNone || at_stop[clamp(round_to_int(s / ds), 0, last)];
    if (risen && !near_stop) {
      out.min_speed_cm_s = min(out.min_speed_cm_s, v);
    }
    if (moved && !near_stop) {
      stop_for = v <= 2.0 ? stop_for + dt : 0.0;
      if (stop_for >= 0.2 && stop_for - dt < 0.2) {
        ++out.stops;
      }
    }
  }
  out.completed = s >= s_end;
  out.seconds = time;
  if (out.min_speed_cm_s == std::numeric_limits<double>::max()) {
    out.min_speed_cm_s = 0.0;
  }
  return out;
}

} // namespace rammp::curb
