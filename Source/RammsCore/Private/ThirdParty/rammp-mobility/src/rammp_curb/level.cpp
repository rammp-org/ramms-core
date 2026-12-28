#include "rammp_curb/level.hpp"

#include <cmath>
#include <limits>
#include <span>
#include <vector>

#include "rammp_curb/speed_law.hpp"
#include "rammp_curb/terrain_fit.hpp"
#include "rammp_linkage/four_bar.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"

namespace rammp::curb {
float deadband(float error, float band) {
  band = max(0.0f, band);
  return error > band ? error - band : (error < -band ? error + band : 0.0f);
}

Vec2d AttitudeLoop::tick(const Vec2d &error_deg, float dt, bool integrate, float kp, float ki,
                         float deadband_deg, float max_deg) {
  max_deg = max(0.0f, max_deg);
  const Vec2d e(deadband(static_cast<float>(error_deg.x()), deadband_deg),
                deadband(static_cast<float>(error_deg.y()), deadband_deg));
  if (integrate && dt > 0.0f) {
    integral_ += e * (ki * dt);
    integral_[0] = clamp(integral_.x(), -max_deg, max_deg);
    integral_[1] = clamp(integral_.y(), -max_deg, max_deg);
  }
  correction_ = integral_ + e * kp;
  correction_[0] = clamp(correction_.x(), -max_deg, max_deg);
  correction_[1] = clamp(correction_.y(), -max_deg, max_deg);
  return correction_;
}

void attitude_offsets(std::span<const Vec2d> leg_xy, std::span<const bool> support,
                      const Vec2d &correction_deg, std::span<float> out) {
  const double tan_pitch = tan(deg_to_rad(correction_deg.x()));
  const double tan_roll = tan(deg_to_rad(correction_deg.y()));
  double sum = 0.0;
  int supports = 0;
  for (int i = 0; i < count(out); ++i) {
    const bool on_ground = has(support, i) && support[i] && has(leg_xy, i);
    out[i] =
        on_ground ? static_cast<float>(leg_xy[i].x() * tan_pitch + leg_xy[i].y() * tan_roll) : 0.0f;
    if (on_ground) {
      sum += out[i];
      ++supports;
    }
  }
  const float mean = supports > 0 ? static_cast<float>(sum / supports) : 0.0f;
  for (int i = 0; i < count(out); ++i) {
    if (has(support, i) && support[i] && has(leg_xy, i)) {
      out[i] -= mean;
    }
  }
}

void PlaneBias::tick(std::span<const float> residuals_cm, float dt, int least) {
  if (count(residuals_cm) < max(1, least) || dt <= 0.0f) {
    return;
  }
  float lowest = std::numeric_limits<float>::max();
  for (const float r : residuals_cm) {
    lowest = min(lowest, clamp(r, -kPlaneBiasSampleCm, kPlaneBiasSampleCm));
  }
  bias_ += (lowest - bias_) * clamp(dt / kPlaneBiasSeconds, 0.0f, 1.0f);
  bias_ = clamp(bias_, -kMaxPlaneBiasCm, kMaxPlaneBiasCm);
}

void PlaneBias::follow(float offset_cm, float dt) {
  if (dt <= 0.0f || !is_finite(offset_cm)) {
    return;
  }
  bias_ += (clamp(offset_cm, -kMaxPlaneBiasCm, kMaxPlaneBiasCm) - bias_) *
           clamp(dt / kPlaneBiasFollowSeconds, 0.0f, 1.0f);
  bias_ = clamp(bias_, -kMaxPlaneBiasCm, kMaxPlaneBiasCm);
}

void drive_roles(std::span<const DriveWheel> wheels, std::span<bool> out_driven) {
  // Per side: is there a Main wheel, and is one of them not planted.
  bool has_main[2] = {false, false};
  bool main_down[2] = {false, false};
  for (const DriveWheel &w : wheels) {
    if (w.role == WheelDrive::MAIN) {
      const int side = w.plus_y ? 0 : 1;
      has_main[side] = true;
      main_down[side] = main_down[side] || !w.planted;
    }
  }
  for (int i = 0; i < count(wheels) && i < count(out_driven); ++i) {
    const DriveWheel &w = wheels[i];
    const int side = w.plus_y ? 0 : 1;
    switch (w.role) {
    case WheelDrive::MAIN:
      out_driven[i] = w.planted;
      break;
    case WheelDrive::FALLBACK:
      out_driven[i] = !has_main[side] || main_down[side];
      break;
    case WheelDrive::PASSIVE:
      out_driven[i] = false;
      break;
    default: // Assist
      out_driven[i] = true;
      break;
    }
  }
}

float swing_tilt_raise(float x, float y, float pitch_rad, float roll_rad) {
  return max(0.0f, -(x * sin(pitch_rad) + y * sin(roll_rad)));
}

double surface_height(const Terrain &terrain, bool far_side, const Vec2d &xy) {
  return (far_side ? terrain.far_side : terrain.near_side).height_at(xy);
}

double terrain_offsets(const Terrain &terrain, std::span<const TerrainLeg> legs, double ground_z,
                       double step_height_cm, const Vec2d &bias_cm, std::span<double> out) {
  // Each wheel's ground over the ground the plan is reckoned on, less the
  // level the level-ground plan puts it on; their mean is the reference.
  double sum = 0.0;
  for (int i = 0; i < count(legs); ++i) {
    const TerrainLeg &l = legs[i];
    const double above = surface_height(terrain, l.far_side, l.xy) +
                         (l.far_side ? bias_cm.y() : bias_cm.x()) - ground_z -
                         (l.far_side ? step_height_cm : 0.0);
    if (has(out, i)) {
      out[i] = above;
    }
    sum += above;
  }
  const double reference = count(legs) > 0 ? sum / count(legs) : 0.0;
  for (int i = 0; i < count(legs) && i < count(out); ++i) {
    const TerrainLeg &l = legs[i];
    const Vec2d gradient = (l.far_side ? terrain.far_side : terrain.near_side).gradient;
    const double rho =
        wheel_centre_height(l.radius_cm, l.contact_width_cm, gradient, l.roll_direction);
    out[i] += rho - l.radius_cm - reference;
  }
  return reference;
}

double path_clearance_height(const Terrain &terrain, std::span<const Vec2d> path,
                             const Vec2d &roll_direction, double radius_cm, double tyre_width_cm,
                             double dilation_cm) {
  double best = -std::numeric_limits<double>::max();
  for (const Vec2d &p : path) {
    best = max(best,
               clearance_height(terrain, p, roll_direction, radius_cm, tyre_width_cm, dilation_cm));
  }
  return best;
}

bool measure_four_bar_crank(const linkage::FourBarSpec &spec, float crank, float tolerance_rad,
                            Vec2d &out_wheel, float &out_crank, bool &out_clamped) {
  out_clamped = false;
  out_crank = crank;
  bool valid = false;
  out_wheel = rammp::linkage::compute_wheel_center(spec, crank, valid);
  if (valid) {
    return true;
  }
  // A servo pressed a hair past its stop -- by the ground, or by the mode before -- reads just
  // outside the range the spec closes over. Within the tolerance it is at that end; further out,
  // the leg is somewhere the spec does not describe.
  const float lo = static_cast<float>(min(spec.crank_range.x(), spec.crank_range.y()));
  const float hi = static_cast<float>(max(spec.crank_range.x(), spec.crank_range.y()));
  const float tolerance = max(0.0f, tolerance_rad);
  float end = 0.0f;
  if (crank < lo && crank >= lo - tolerance) {
    end = lo;
  } else if (crank > hi && crank <= hi + tolerance) {
    end = hi;
  } else {
    return false;
  }
  out_wheel = rammp::linkage::compute_wheel_center(spec, end, valid);
  if (!valid) {
    out_wheel = Vec2d{};
    return false;
  }
  out_crank = end;
  out_clamped = true;
  return true;
}

bool corridor_path(std::span<const Vec2d> bands, std::span<const double> wish, double rate,
                   std::vector<float> &out_path, int &out_stuck) {
  const int n = count(bands);
  out_stuck = kNone;
  out_path.clear();
  rate = max(0.0, rate);
  // Forward: what is reachable having kept inside every band before;
  // back: of that, what can still keep inside every band after.
  std::vector<Vec2d> tube(bands.begin(), bands.begin() + n);
  for (int k = 0; k < n && out_stuck == kNone; ++k) {
    if (k > 0) {
      tube[k][0] = max(tube[k].x(), tube[k - 1].x() - rate);
      tube[k][1] = min(tube[k].y(), tube[k - 1].y() + rate);
    }
    out_stuck = tube[k].x() > tube[k].y() ? k : kNone;
  }
  for (int k = n - 2; k >= 0 && out_stuck == kNone; --k) {
    tube[k][0] = max(tube[k].x(), tube[k + 1].x() - rate);
    tube[k][1] = min(tube[k].y(), tube[k + 1].y() + rate);
    out_stuck = tube[k].x() > tube[k].y() ? k : kNone;
  }
  if (out_stuck != kNone || n == 0) {
    return false;
  }
  // Every height in the tube has a next one within Rate in the next
  // tube, so the pass forward never runs dry.
  out_path.resize(n);
  for (int k = 0; k < n; ++k) {
    double lo = tube[k].x(), hi = tube[k].y();
    if (k > 0) {
      lo = max(lo, out_path[k - 1] - rate);
      hi = min(hi, out_path[k - 1] + rate);
    }
    const double want =
        has(wish, k) && is_finite(wish[k]) ? wish[k] : (k > 0 ? out_path[k - 1] : 0.5 * (lo + hi));
    out_path[k] = static_cast<float>(clamp(want, lo, max(lo, hi)));
  }
  return true;
}

float level_in_start_cm(float seconds, float speed_cm_s, float approach_deg) {
  const double cosine = max(0.1, cos(deg_to_rad(static_cast<double>(approach_deg))));
  return static_cast<float>(kLevelBeforeEdgeCm / cosine) + kLevelInMarginCm +
         max(0.0f, speed_cm_s) * (max(0.0f, seconds) + kLevelInSpareSeconds + kDriveLagSeconds);
}

Vec2d LevelState::tick_attitude(const Vec2d &measured_deg, const Vec2d &planned_deg, float dt,
                                bool integrate, const Tuning &tuning) {
  if (!filter_seeded) {
    filtered_attitude_deg = measured_deg;
    filter_seeded = true;
  } else {
    filtered_attitude_deg +=
        (measured_deg - filtered_attitude_deg) * clamp(dt / kAttitudeFilterSeconds, 0.0f, 1.0f);
  }
  if (!attitude_active) {
    return Vec2d{};
  }
  return attitude.tick(filtered_attitude_deg - planned_deg, dt, integrate,
                       tuning.attitude_proportional_gain, tuning.attitude_integral_gain,
                       tuning.attitude_deadband_deg, tuning.max_attitude_correction_deg);
}

bool LevelState::tick_level_in(bool under_way, bool caught_up) {
  if (levelled || !under_way || !caught_up) {
    return false;
  }
  // The legs are where the terrain wants them: from here what is left of
  // the tilt is the loop's to trim.
  attitude_active = true;
  if (abs(filtered_attitude_deg.x()) > kLevelInToleranceDeg ||
      abs(filtered_attitude_deg.y()) > kLevelInToleranceDeg) {
    return false;
  }
  levelled = true;
  return true;
}

float late_level_speed(float distance_cm, float approach_deg, float gate_cm, float seconds,
                       float deceleration, float speed_cm_s, float lag_seconds) {
  const double cosine = max(0.1, cos(deg_to_rad(static_cast<double>(approach_deg))));
  // The room to the line, less what a chassis running a lag behind its
  // command still covers once the command stops.
  const float room = lag_braking_distance(
      distance_cm - static_cast<float>(kLevelBeforeEdgeCm / cosine) - kLevelCapMarginCm, speed_cm_s,
      lag_seconds);
  if (room <= 0.0f) {
    return 0.0f;
  }
  // At speed v the line comes in Room / v and the level-in is done in
  // Gate / v + Seconds: so v <= (Room - Gate) / Seconds.
  const float on_time = max(0.0f, room - max(0.0f, gate_cm)) / max(seconds, kMinDeadlineSeconds);
  return min(on_time, braking_speed(room, deceleration));
}

} // namespace rammp::curb
