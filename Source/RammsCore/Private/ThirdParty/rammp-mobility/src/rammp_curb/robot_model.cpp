#include "rammp_curb/robot_model.hpp"

#include <algorithm>
#include <functional>
#include <limits>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "rammp_curb/terrain_fit.hpp"
#include "rammp_linkage/five_bar.hpp"
#include "rammp_linkage/four_bar.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
// --- 4-bar table ---------------------------------------------------------------

bool FourBarTable::build(const linkage::FourBarSpec &spec, int samples) {
  z_cm_.clear();
  x_cm_.clear();
  crank_.clear();
  samples = max(2, samples);
  std::vector<double> zs, xs, cs;
  for (int s = 0; s <= samples; ++s) {
    const double angle = lerp(static_cast<double>(spec.crank_range.x()),
                              static_cast<double>(spec.crank_range.y()), double(s) / samples);
    bool valid = false;
    const Vec2d w = rammp::linkage::compute_wheel_center(spec, static_cast<float>(angle), valid);
    if (!valid) {
      return false;
    }
    zs.push_back(w.y());
    xs.push_back(w.x());
    cs.push_back(angle);
  }
  // One way only: rising or falling with the crank, never back.
  const double trend = zs.back() >= zs[0] ? 1.0 : -1.0;
  for (int s = 1; s < count(zs); ++s) {
    if ((zs[s] - zs[s - 1]) * trend < -1e-6) {
      return false;
    }
  }
  if (trend < 0.0) {
    std::reverse(zs.begin(), zs.end());
    std::reverse(xs.begin(), xs.end());
    std::reverse(cs.begin(), cs.end());
  }
  z_cm_ = std::move(zs);
  x_cm_ = std::move(xs);
  crank_ = std::move(cs);
  return true;
}

bool FourBarTable::is_whole() const {
  if (count(x_cm_) != count(z_cm_) || count(crank_) != count(z_cm_)) {
    return false;
  }
  for (int s = 0; s < count(z_cm_); ++s) {
    if (!is_finite(z_cm_[s]) || !is_finite(x_cm_[s]) || !is_finite(crank_[s]) ||
        (s > 0 && z_cm_[s] - z_cm_[s - 1] < -1e-6)) {
      return false;
    }
  }
  return true;
}

Vec2d FourBarTable::height_range() const {
  return is_valid() ? Vec2d(z_cm_[0], z_cm_.back()) : Vec2d(1.0, 0.0);
}

double FourBarTable::interpolate(const std::vector<double> &values, double height) const {
  if (!is_valid()) {
    return 0.0;
  }
  if (height <= z_cm_[0]) {
    return values[0];
  }
  if (height >= z_cm_.back()) {
    return values.back();
  }
  // The first sample above Height; heights that repeat (a flat stretch)
  // interpolate over the one span that rises.
  int lo = 0, hi = count(z_cm_) - 1;
  while (hi - lo > 1) {
    const int mid = (lo + hi) / 2;
    (z_cm_[mid] <= height ? lo : hi) = mid;
  }
  const double span = z_cm_[hi] - z_cm_[lo];
  const double t = span > 1e-12 ? (height - z_cm_[lo]) / span : 0.0;
  return lerp(values[lo], values[hi], t);
}

double FourBarTable::x_at(double height) const { return interpolate(x_cm_, height); }

double FourBarTable::crank_at(double height) const { return interpolate(crank_, height); }

FourBarLookup::FourBarLookup(const FourBarTable &table, const std::vector<double> &values) {
  const std::vector<double> &z = table.z_cm_;
  const int spans = count(z) - 1;
  if (spans < 1 || spans > std::numeric_limits<std::uint16_t>::max() || !table.is_whole() ||
      !std::is_sorted(z.begin(), z.end()) || !(z.back() - z[0] > 1e-6)) {
    return;
  }
  spans_.resize(spans + 1);
  for (int s = 0; s <= spans; ++s) {
    const int next = min(s + 1, spans);
    spans_[s] = {z[s], values[s], z[next] - z[s], values[next] - values[s]};
  }
  const int parts = 2 * spans;
  per_cm_ = parts / (z.back() - z[0]);
  // (One more part: a height just under the last may be reckoned into it.)
  first_.resize(parts + 1);
  for (int part = 0, at = 0; part <= parts; ++part) {
    while (at < spans - 1 && z[at + 1] <= z[0] + part / per_cm_) {
      ++at;
    }
    first_[part] = static_cast<std::uint16_t>(at);
  }
  z_least_ = z[0];
  z_most_ = z.back();
}

// --- 5-bar grid ----------------------------------------------------------------

void FiveBarGrid::build(const std::function<bool(double x, double z)> &reachable,
                        const Vec2d &x_range, const Vec2d &z_range, double in_x_step,
                        double in_z_step) {
  x_step_ = max(in_x_step, 1e-3);
  z_step_ = max(in_z_step, 1e-3);
  origin_ = Vec2d(x_range.x(), z_range.x());
  num_x_ = x_range.y() >= x_range.x()
               ? floor_to_int((x_range.y() - x_range.x()) / x_step_ + 1e-6) + 1
               : 0;
  num_z_ = z_range.y() >= z_range.x()
               ? floor_to_int((z_range.y() - z_range.x()) / z_step_ + 1e-6) + 1
               : 0;
  cells_.assign(num_x_ * num_z_, false);
  for (int j = 0; j < num_z_; ++j) {
    for (int i = 0; i < num_x_; ++i) {
      cells_[j * num_x_ + i] = reachable(origin_.x() + i * x_step_, origin_.y() + j * z_step_);
    }
  }
}

FourBarTable FourBarTable::turned_about() const {
  FourBarTable out = *this;
  for (double &x : out.x_cm_) {
    x = -x;
  }
  return out;
}

FiveBarGrid FiveBarGrid::turned_about() const {
  FiveBarGrid out = *this;
  for (int j = 0; j < num_z_; ++j) {
    for (int i = 0; i < num_x_; ++i) {
      out.cells_[j * num_x_ + i] = cell(num_x_ - 1 - i, j);
    }
  }
  out.origin_[0] = -(origin_.x() + (num_x_ - 1) * x_step_);
  return out;
}

bool FiveBarGrid::contains(double x, double z) const {
  if (!is_valid()) {
    return false;
  }
  const int i = round_to_int((x - origin_.x()) / x_step_);
  const int j = round_to_int((z - origin_.y()) / z_step_);
  return i >= 0 && i < num_x_ && j >= 0 && j < num_z_ && cell(i, j);
}

Vec2d FiveBarGrid::height_range_at(double x) const {
  Vec2d out(1.0, 0.0);
  const int i = is_valid() ? round_to_int((x - origin_.x()) / x_step_) : -1;
  if (i < 0 || i >= num_x_) {
    return out;
  }
  bool any = false;
  for (int j = 0; j < num_z_; ++j) {
    if (cell(i, j)) {
      const double z = origin_.y() + j * z_step_;
      out[0] = any ? min(out.x(), z) : z;
      out[1] = any ? max(out.y(), z) : z;
      any = true;
    }
  }
  return out;
}

Vec2d FiveBarGrid::x_range_at(double z) const {
  Vec2d out(1.0, 0.0);
  const int j = is_valid() ? round_to_int((z - origin_.y()) / z_step_) : -1;
  if (j < 0 || j >= num_z_) {
    return out;
  }
  bool any = false;
  for (int i = 0; i < num_x_; ++i) {
    if (cell(i, j)) {
      const double x = origin_.x() + i * x_step_;
      out[0] = any ? min(out.x(), x) : x;
      out[1] = any ? max(out.y(), x) : x;
      any = true;
    }
  }
  return out;
}

int FiveBarGrid::count_reachable() const {
  return static_cast<int>(std::count(cells_.begin(), cells_.end(), true));
}

// --- the robot -------------------------------------------------------------------

Vec3d RobotModel::center_of_mass_at(std::span<const Vec2d> wheel_xz) const {
  return stability::center_of_mass_at(*this, wheel_xz);
}

Vec3d RobotModel::center_of_mass_at(std::span<const Vec2d> wheel_xz, const Vec2d &seat_pivot,
                                    double seat_pitch_rad) const {
  return stability::center_of_mass_at(*this, wheel_xz, {true, seat_pivot, seat_pitch_rad});
}

void RobotModel::belly_points(std::vector<Vec2d> &out, int along, int across) const {
  out.clear();
  along = max(2, along);
  across = max(2, across);
  for (int b = 0; b < across; ++b) {
    const double y = lerp(-belly_half_extent.y(), belly_half_extent.y(), double(b) / (across - 1));
    for (int a = 0; a < along; ++a) {
      out.push_back(
          Vec2d(lerp(-belly_half_extent.x(), belly_half_extent.x(), double(a) / (along - 1)), y));
    }
  }
}

Vec3d tuned_center_of_mass(const Tuning &tuning) {
  Vec3d c = tuning.center_of_mass;
  if (c.x() == 0.0) {
    c[0] = tuning.center_of_mass_x;
  }
  return c;
}

Vec2d belly_half_extent_of(std::span<const LegSpec> legs, const Tuning &tuning) {
  Vec2d half = tuning.chassis_half_extent;
  if (half.x() <= 0.0 || half.y() <= 0.0) {
    double x = 0.0, y = 0.0;
    for (const LegSpec &leg : legs) {
      if (leg.kind == LegKind::FOUR_BAR && leg.axle != Axle::CENTER) {
        x = max(x, abs(static_cast<double>(leg.four_bar.crank_pivot.x())));
        y = max(y, abs(static_cast<double>(leg.wheel.position.y())));
      }
    }
    half = Vec2d(half.x() > 0.0 ? half.x() : x, half.y() > 0.0 ? half.y() : y);
  }
  return half;
}

bool build_robot_model(std::span<const LegSpec> legs, const Tuning &tuning,
                       std::span<const Vec2d> five_bar_zero_poses, RobotModel &out,
                       std::string &out_reason) {
  out = RobotModel();
  out.center_of_mass = tuned_center_of_mass(tuning);
  out.mass_kg = tuning.robot_mass_kg;
  out.belly_half_extent = belly_half_extent_of(legs, tuning);
  out.belly_underside_cm = tuning.chassis_underside;
  if (!is_finite(tuning.robot_mass_kg) || tuning.robot_mass_kg < 0.0f ||
      !is_finite(out.center_of_mass.x()) || !is_finite(out.center_of_mass.y()) ||
      !is_finite(out.center_of_mass.z())) {
    out_reason =
        "the tuning's RobotMassKg or CenterOfMass is not a number, or the mass is negative";
    return false;
  }
  double moving = 0.0;
  for (int i = 0; i < count(legs); ++i) {
    const LegSpec &leg = legs[i];
    ModelLeg &m = out.legs.emplace_back();
    m.kind = leg.kind;
    m.axle = leg.axle;
    m.y = leg.wheel.position.y();
    m.radius_cm = leg.wheel_radius_cm;
    m.contact_width_cm = contact_width(leg.tyre_width_cm, leg.contact_width_cm);
    m.moving_mass_kg = leg.moving_mass_kg;
    const double theta = deg_to_rad(static_cast<double>(leg.wheel.roll_direction_deg));
    m.roll_direction = Vec2d(cos(theta), sin(theta));
    if (!is_finite(leg.moving_mass_kg) || leg.moving_mass_kg < 0.0f) {
      out_reason = text("leg '%s': its MovingMassKg is negative or not a number", leg.name);
      return false;
    }
    moving += leg.moving_mass_kg;
    if (leg.kind == LegKind::FOUR_BAR) {
      if (!m.four_bar.build(leg.four_bar)) {
        out_reason = text("leg '%s': its 4-bar does not close across its crank range, or its wheel "
                          "height is not monotonic in the crank",
                          leg.name);
        return false;
      }
      bool valid = false;
      const Vec2d zero = rammp::linkage::compute_wheel_center(leg.four_bar, 0.0f, valid);
      if (!valid && leg.moving_mass_kg > 0.0f && tuning.robot_mass_kg > 0.0f) {
        out_reason = text("leg '%s': its 4-bar does not close at crank 0, the zero pose its "
                          "MovingMassKg is reckoned from",
                          leg.name);
        return false;
      }
      // A leg that carries no mass needs no zero pose.
      m.zero_pose = valid ? zero : Vec2d{};
    } else {
      m.zero_pose = has(five_bar_zero_poses, i) ? five_bar_zero_poses[i] : Vec2d{};
    }
  }
  if (tuning.robot_mass_kg > 0.0f && moving >= tuning.robot_mass_kg) {
    out_reason = text(
        "the legs' moving masses add up to %.1f kg, as much as the whole robot (RobotMassKg %.1f)",
        moving, tuning.robot_mass_kg);
    return false;
  }
  return true;
}

void model_seat_lumps(const SeatSpec &seat, const Vec2d &zero_pivot, ModelSeat &out) {
  out.has = true;
  out.zero_pivot = zero_pivot;
  out.mechanism_mass_kg = seat.mechanism_mass_kg;
  out.payload_mass_kg = seat.payload_mass_kg;
  out.payload_offset = seat.payload_offset_cm;
}

} // namespace rammp::curb
