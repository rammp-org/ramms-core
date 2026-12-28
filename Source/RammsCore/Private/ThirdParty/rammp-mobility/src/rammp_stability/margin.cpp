#include "rammp_stability/margin.hpp"

#include <limits>
#include <span>

#include "rammp_math/math.hpp"
#include "rammp_stability/support_hull.hpp"
#include "rammp_stability/wheel_contact.hpp"
#include "rammp_support/small_vector.hpp"

namespace rammp::stability {
namespace {
/** Added up, for all of it to be asked about at once: a number only where each of them is. */
struct Sum {
  double total = 0.0;

  void add(double value) { total += value; }
  void add(const Vec2d &v) { total += v.x() + v.y(); }
  void add(const Vec3d &v) { total += v.x() + v.y() + v.z(); }
  void add(const Robot &robot) {
    add(robot.center_of_mass);
    add(robot.mass_kg);
    for (int i = 0; i < count(robot.legs); ++i) {
      const Leg &leg = robot.legs[i];
      add(leg.y + leg.radius_cm + leg.contact_width_cm + leg.moving_mass_kg);
      add(leg.zero_pose);
      add(leg.roll_direction);
    }
    if (robot.seat.has) {
      add(robot.seat.moving_mass_kg());
      add(robot.seat.zero_pivot);
      add(robot.seat.payload_offset);
    }
  }
  void add(const MeasuredSeat &seat) {
    if (seat.valid) {
      add(seat.pivot);
      add(seat.pitch_rad);
    }
  }
  bool is_known() const { return is_finite(total); }
};

/** An axis of a frame: of length 1, as far as that matters. */
bool is_axis(const Vec3d &v) {
  const double squared = v.magnitude_squared();
  return is_finite(squared) && abs(squared - 1.0) < 1e-3;
}

/** What may be asked for, and of what: see margin.hpp. */
bool is_sound(const Robot &robot, const MeasuredSeat &seat, double acceleration,
              double deceleration) {
  return acceleration >= 0.0 && deceleration >= 0.0 &&
         (robot.seat.has || !seat.valid || !(robot.seat.moving_mass_kg() > 0.0));
}

/** The margins of a robot that stands on nothing, or of which something is not known. */
PoseMargin none() {
  PoseMargin out;
  out.static_cm = out.dynamic_cm = std::numeric_limits<double>::lowest();
  return out;
}

/** A wheel's axle in its chassis' frame: level, square to its roll direction. */
Vec3d level_axle(const Leg &leg) {
  const Vec2d f = unit(leg.roll_direction);
  return Vec3d(-f.y(), f.x(), 0.0);
}
} // namespace

PoseMargin pose_margin(const Robot &robot, std::span<const PoseLeg> pose, const MeasuredSeat &seat,
                       double acceleration, double deceleration) {
  Sum given;
  given.add(robot);
  given.add(seat);
  given.add(acceleration + deceleration);
  for (int i = 0; i < count(pose); ++i) {
    given.add(pose[i].xz);
    if (pose[i].support) {
      given.add(pose[i].gradient);
    }
  }
  if (!given.is_known() || !is_sound(robot, seat, acceleration, deceleration)) {
    return none();
  }
  PoseMargin out;
  SmallVector<Vec2d, 8> xz;
  SmallVector<Vec2d, 8> contacts;
  double ground = 0.0;
  for (int i = 0; i < count(robot.legs); ++i) {
    const PoseLeg *leg = has(pose, i) ? &pose[i] : nullptr;
    xz.push_back(leg ? leg->xz : robot.legs[i].zero_pose);
    if (!leg || !leg->support) {
      continue;
    }
    const Leg &m = robot.legs[i];
    const Vec3d c = wheel_contact(Vec3d(leg->xz.x(), m.y, leg->xz.y()), level_axle(m),
                                  leg->gradient, m.radius_cm, m.contact_width_cm);
    contacts.push_back(Vec2d(c.x(), c.y()));
    ground += c.z();
  }
  out.center_of_mass = center_of_mass_at(robot, xz, seat);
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
                                const Vec3d &known_world, const Vec3d &known_local) {
  ChassisFrame frame;
  const Vec3d h = unit(Vec3d(forward.x(), forward.y(), 0.0));
  const Vec3d right(-h.y(), h.x(), 0.0);
  const Vec3d up = Vec3d(0.0, 0.0, 1.0);
  frame.x = h * cos(pitch_rad) + up * sin(pitch_rad);
  const Vec3d y0 = right * cos(roll_rad) + up * sin(roll_rad);
  frame.y = unit((y0 - frame.x * dot(y0, frame.x)));
  frame.z = cross(frame.x, frame.y);
  frame.origin = known_world - (frame.x * known_local.x() + frame.y * known_local.y() +
                                frame.z * known_local.z());
  return frame;
}

PoseMargin measured_margin(const Robot &robot, const ChassisFrame &frame,
                           std::span<const Vec2d> leg_xz, std::span<const MeasuredWheel> wheels,
                           const MeasuredSeat &seat, const Vec2d &heading, double acceleration,
                           double deceleration, SmallVector<Vec3d, 8> *out_contacts) {
  PoseMargin out;
  SmallVector<Vec3d, 8> all;
  measured_contacts(robot, frame, leg_xz, wheels, seat, out.center_of_mass, all);
  if (out_contacts) {
    *out_contacts = all;
  }
  Sum given;
  given.add(robot);
  given.add(seat);
  given.add(frame.origin);
  given.add(heading);
  given.add(acceleration + deceleration);
  for (int i = 0; i < count(leg_xz); ++i) {
    given.add(leg_xz[i]);
  }
  for (int i = 0; i < count(wheels); ++i) {
    if (wheels[i].support) {
      given.add(wheels[i].centre);
      given.add(wheels[i].gradient);
    }
  }
  if (!given.is_known() || !is_axis(frame.x) || !is_axis(frame.y) || !is_axis(frame.z) ||
      unit(heading) == Vec2d{} || !is_sound(robot, seat, acceleration, deceleration)) {
    return none();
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

void measured_contacts(const Robot &robot, const ChassisFrame &frame, std::span<const Vec2d> leg_xz,
                       std::span<const MeasuredWheel> wheels, const MeasuredSeat &seat,
                       Vec3d &out_com, SmallVector<Vec3d, 8> &out_contacts) {
  out_com = frame.to_world(center_of_mass_at(robot, leg_xz, seat));
  out_contacts.clear();
  for (int i = 0; i < count(wheels) && i < count(robot.legs); ++i) {
    const MeasuredWheel &w = wheels[i];
    if (!w.support) {
      out_contacts.push_back(w.centre);
      continue;
    }
    // The axle as the chassis carries it: tilted with it.
    const Leg &m = robot.legs[i];
    const Vec3d local = level_axle(m);
    const Vec3d axle = frame.x * local.x() + frame.y * local.y();
    out_contacts.push_back(
        wheel_contact(w.centre, axle, w.gradient, m.radius_cm, m.contact_width_cm));
  }
}

} // namespace rammp::stability
