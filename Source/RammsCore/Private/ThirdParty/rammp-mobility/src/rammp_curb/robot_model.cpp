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
#include "rammp_support/small_vector.hpp"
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
  Vec3d c = center_of_mass;
  if (mass_kg <= 0.0) {
    return c;
  }
  for (int i = 0; i < count(legs) && i < count(wheel_xz); ++i) {
    const double k = legs[i].moving_mass_kg / mass_kg;
    c[0] += k * (wheel_xz[i].x() - legs[i].zero_pose.x());
    c[2] += k * (wheel_xz[i].y() - legs[i].zero_pose.y());
  }
  return c;
}

Vec3d RobotModel::center_of_mass_at(std::span<const Vec2d> wheel_xz, const Vec2d &seat_pivot,
                                    double seat_pitch_rad) const {
  Vec3d c = center_of_mass_at(wheel_xz);
  if (!seat.has || mass_kg <= 0.0) {
    return c;
  }
  const Vec2d d = seat_pivot - seat.zero_pivot;
  c[0] += seat.mechanism_mass_kg / mass_kg * d.x();
  c[2] += seat.mechanism_mass_kg / mass_kg * d.y();
  if (seat.payload_mass_kg > 0.0) {
    // The rider's lump: payload_offset from the pivot, turned with the
    // platform (nose up takes a point above the pivot aft and down).
    const double cs = cos(seat_pitch_rad), sn = sin(seat_pitch_rad);
    const Vec2d off(seat.payload_offset.x() * cs - seat.payload_offset.y() * sn,
                    seat.payload_offset.x() * sn + seat.payload_offset.y() * cs);
    const Vec2d moved = d + (off - seat.payload_offset);
    c[0] += seat.payload_mass_kg / mass_kg * moved.x();
    c[2] += seat.payload_mass_kg / mass_kg * moved.y();
  }
  return c;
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

// --- stability -------------------------------------------------------------------

namespace {
double turn_of(const Vec2d &o, const Vec2d &a, const Vec2d &b) {
  return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
}

/** P's distance from the segment A-b. */
double segment_distance(const Vec2d &a, const Vec2d &b, const Vec2d &p) {
  const Vec2d e = b - a;
  const double l2 = e.magnitude_squared();
  const double t = l2 > 1e-18 ? clamp(dot(p - a, e) / l2, 0.0, 1.0) : 0.0;
  return length(p - (a + e * t));
}
} // namespace

SupportHull::SupportHull(std::span<const Vec2d> points) {
  // Andrew's monotone chain, counter-clockwise, collinear points dropped.
  SmallVector<Vec2d, 16> sorted(points);
  sort(sorted, [](const Vec2d &a, const Vec2d &b) {
    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
  });
  for (const Vec2d &q : sorted) {
    if (count(unique_) == 0 || (q - unique_.back()).magnitude_squared() > 1e-12) {
      unique_.push_back(q);
    }
  }
  if (count(unique_) == 0) {
    return;
  }
  SmallVector<Vec2d, 16> hull;
  for (int pass = 0; pass < 2; ++pass) {
    const int start = count(hull);
    for (int k = 0; k < count(unique_); ++k) {
      const Vec2d &q = unique_[pass == 0 ? k : count(unique_) - 1 - k];
      while (count(hull) >= start + 2 && turn_of(hull[count(hull) - 2], hull.back(), q) <= 1e-12) {
        hull.pop_back();
      }
      hull.push_back(q);
    }
    hull.pop_back(); // each chain's last point starts the other
  }
  if (count(hull) < 3) {
    // A segment or a point: no area to stand inside.
    return;
  }
  polygon_ = true;
  for (int k = 0; k < count(hull); ++k) {
    const Vec2d &a = hull[k];
    const Vec2d &b = hull[(k + 1) % count(hull)];
    const Vec2d e = b - a;
    const double edge_cm = length(e);
    if (edge_cm < 1e-9) {
      continue;
    }
    // The left normal points inside a counter-clockwise hull.
    edge_from_.push_back(a);
    edge_normal_.push_back(Vec2d(-e.y() / edge_cm, e.x() / edge_cm));
  }
}

double SupportHull::margin(const Vec2d &p) const {
  if (count(unique_) == 0) {
    return std::numeric_limits<double>::lowest();
  }
  if (!polygon_) {
    if (count(unique_) == 1) {
      return -length(p - unique_[0]);
    }
    return -segment_distance(unique_[0], unique_.back(), p);
  }
  double margin = std::numeric_limits<double>::max();
  for (int k = 0; k < count(edge_from_); ++k) {
    margin = min(margin, dot(p - edge_from_[k], edge_normal_[k]));
  }
  return margin;
}

double hull_margin(std::span<const Vec2d> points, const Vec2d &p) {
  return SupportHull(points).margin(p);
}

double zmp_shift_cm(double height_cm, double accel_cm_s2) {
  return height_cm * accel_cm_s2 / kGravityCmS2;
}

double dynamic_margin(std::span<const Vec2d> points, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration) {
  return dynamic_margin(SupportHull(points), com_xy, height_cm, heading, acceleration,
                        deceleration);
}

double dynamic_margin(const SupportHull &hull, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration) {
  const Vec2d h = unit(heading);
  const double speeding_up = hull.margin(com_xy - h * zmp_shift_cm(height_cm, acceleration));
  const double braking = hull.margin(com_xy + h * zmp_shift_cm(height_cm, deceleration));
  return min(speeding_up, braking);
}

Vec3d wheel_contact(const Vec3d &centre, const Vec3d &axle, const Vec2d &gradient, double radius_cm,
                    double contact_width_cm) {
  // The plane's upward normal, and the axle's lean against it.
  const Vec3d n = unit(Vec3d(-gradient.x(), -gradient.y(), 1.0));
  const Vec3d a = unit(axle);
  const double lean = dot(n, a);
  // The disc's point lowest against the plane: down the normal's part in the wheel's own plane. An
  // axle square to the plane (the wheel lying flat) has none: its middle.
  const Vec3d in_plane = n - a * lean;
  const double in_plane_length = length(in_plane);
  const Vec3d down = in_plane_length > 1e-9 ? in_plane / in_plane_length : Vec3d{};
  // The rim nearer the plane: against the normal along the axle.
  const double ramp = sin(deg_to_rad(kRimContactRampDeg));
  const double along = -0.5 * max(0.0, contact_width_cm) * clamp(lean / ramp, -1.0, 1.0);
  return centre - down * radius_cm + a * along;
}

namespace {
/** A wheel's axle in its chassis' frame: level, square to its roll direction. */
Vec3d level_axle(const ModelLeg &leg) {
  const Vec2d f = unit(leg.roll_direction);
  return Vec3d(-f.y(), f.x(), 0.0);
}
} // namespace

PoseMargin pose_margin(const RobotModel &model, std::span<const PoseLeg> pose, double acceleration,
                       double deceleration) {
  return pose_margin(model, pose, MeasuredSeat(), acceleration, deceleration);
}

void model_seat_lumps(const SeatSpec &seat, const Vec2d &zero_pivot, ModelSeat &out) {
  out.has = true;
  out.zero_pivot = zero_pivot;
  out.mechanism_mass_kg = seat.mechanism_mass_kg;
  out.payload_mass_kg = seat.payload_mass_kg;
  out.payload_offset = seat.payload_offset_cm;
}

PoseMargin pose_margin(const RobotModel &model, std::span<const PoseLeg> pose,
                       const MeasuredSeat &seat, double acceleration, double deceleration) {
  PoseMargin out;
  SmallVector<Vec2d, 8> xz;
  SmallVector<Vec2d, 8> contacts;
  double ground = 0.0;
  for (int i = 0; i < count(model.legs); ++i) {
    const PoseLeg *leg = has(pose, i) ? &pose[i] : nullptr;
    xz.push_back(leg ? leg->xz : model.legs[i].zero_pose);
    if (!leg || !leg->support) {
      continue;
    }
    const ModelLeg &m = model.legs[i];
    const Vec3d c = wheel_contact(Vec3d(leg->xz.x(), m.y, leg->xz.y()), level_axle(m),
                                  leg->gradient, m.radius_cm, m.contact_width_cm);
    contacts.push_back(Vec2d(c.x(), c.y()));
    ground += c.z();
  }
  out.center_of_mass = seat.valid && model.seat.has
                           ? model.center_of_mass_at(xz, seat.pivot, seat.pitch_rad)
                           : model.center_of_mass_at(xz);
  out.support = count(contacts);
  if (count(contacts) == 0) {
    out.static_cm = out.dynamic_cm = std::numeric_limits<double>::lowest();
    return out;
  }
  out.height_cm = out.center_of_mass.z() - ground / count(contacts);
  const Vec2d c(out.center_of_mass.x(), out.center_of_mass.y());
  out.static_cm = hull_margin(contacts, c);
  out.dynamic_cm =
      dynamic_margin(contacts, c, out.height_cm, Vec2d(1.0, 0.0), acceleration, deceleration);
  return out;
}

ChassisFrame chassis_frame_from(const Vec3d &forward, double pitch_rad, double roll_rad,
                                const Vec3d &pivot_mean_world, const Vec3d &pivot_mean_local) {
  ChassisFrame frame;
  const Vec3d h = unit(Vec3d(forward.x(), forward.y(), 0.0));
  const Vec3d right(-h.y(), h.x(), 0.0);
  const Vec3d up = Vec3d(0.0, 0.0, 1.0);
  frame.x = h * cos(pitch_rad) + up * sin(pitch_rad);
  const Vec3d y0 = right * cos(roll_rad) + up * sin(roll_rad);
  frame.y = unit((y0 - frame.x * dot(y0, frame.x)));
  frame.z = cross(frame.x, frame.y);
  frame.origin =
      pivot_mean_world - (frame.x * pivot_mean_local.x() + frame.y * pivot_mean_local.y() +
                          frame.z * pivot_mean_local.z());
  return frame;
}

PoseMargin measured_margin(const RobotModel &model, const ChassisFrame &frame,
                           std::span<const Vec2d> leg_xz, std::span<const MeasuredWheel> wheels,
                           const Vec2d &heading, double acceleration, double deceleration) {
  return measured_margin(model, frame, leg_xz, wheels, MeasuredSeat(), heading, acceleration,
                         deceleration);
}

PoseMargin measured_margin(const RobotModel &model, const ChassisFrame &frame,
                           std::span<const Vec2d> leg_xz, std::span<const MeasuredWheel> wheels,
                           const MeasuredSeat &seat, const Vec2d &heading, double acceleration,
                           double deceleration, SmallVector<Vec3d, 8> *out_contacts) {
  PoseMargin out;
  SmallVector<Vec3d, 8> all;
  measured_contacts(model, frame, leg_xz, wheels, seat, out.center_of_mass, all);
  if (out_contacts) {
    *out_contacts = all;
  }
  SmallVector<Vec2d, 8> contacts;
  double ground = 0.0;
  for (int i = 0; i < count(all); ++i) {
    if (wheels[i].support) {
      contacts.push_back(Vec2d(all[i].x(), all[i].y()));
      ground += all[i].z();
    }
  }
  out.support = count(contacts);
  if (count(contacts) == 0) {
    out.static_cm = out.dynamic_cm = std::numeric_limits<double>::lowest();
    return out;
  }
  out.height_cm = out.center_of_mass.z() - ground / count(contacts);
  const Vec2d c(out.center_of_mass.x(), out.center_of_mass.y());
  out.static_cm = hull_margin(contacts, c);
  out.dynamic_cm = dynamic_margin(contacts, c, out.height_cm, heading, acceleration, deceleration);
  return out;
}

void measured_contacts(const RobotModel &model, const ChassisFrame &frame,
                       std::span<const Vec2d> leg_xz, std::span<const MeasuredWheel> wheels,
                       const MeasuredSeat &seat, Vec3d &out_com,
                       SmallVector<Vec3d, 8> &out_contacts) {
  out_com = frame.to_world(seat.valid && model.seat.has
                               ? model.center_of_mass_at(leg_xz, seat.pivot, seat.pitch_rad)
                               : model.center_of_mass_at(leg_xz));
  out_contacts.clear();
  for (int i = 0; i < count(wheels) && i < count(model.legs); ++i) {
    const MeasuredWheel &w = wheels[i];
    if (!w.support) {
      out_contacts.push_back(w.centre);
      continue;
    }
    // The axle as the chassis carries it: tilted with it.
    const ModelLeg &m = model.legs[i];
    const Vec3d local = level_axle(m);
    const Vec3d axle = frame.x * local.x() + frame.y * local.y();
    out_contacts.push_back(
        wheel_contact(w.centre, axle, w.gradient, m.radius_cm, m.contact_width_cm));
  }
}

} // namespace rammp::curb
