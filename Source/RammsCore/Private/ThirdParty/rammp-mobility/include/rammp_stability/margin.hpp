#pragma once

#include <span>

#include "rammp_math/math.hpp"
#include "rammp_stability/robot.hpp"
#include "rammp_support/small_vector.hpp"

/**
 * How far from tipping a robot is, planned (pose_margin) and as measured (measured_margin). Neither
 * keeps anything, nor allocates for up to eight legs.
 *
 * Neither takes what is not known for a robot that stands: with something in what it goes by that
 * is no number, or no direction where one is due (a frame's axes, a heading of no length), or that
 * cannot be (a negative acceleration or deceleration, a seat that is measured on a robot whose own
 * has masses but is said not to be there), the margins are the lowest double, on no wheel, as they
 * are with none on the ground. (Of a wheel that is lifted, neither its centre in the world nor the
 * ground under it is gone by.) That the seat was not measured is for the caller to know: see there.
 */
namespace rammp::stability {

/** One leg in a pose. */
struct PoseLeg {
  /** Its wheel centre (chassis x-z, cm). */
  Vec2d xz = Vec2d{};
  /** On the ground, carrying the robot. */
  bool support = false;
  /** The gradient of the ground under it (dz/dx, dz/dy, chassis frame). */
  Vec2d gradient = Vec2d{};
};

/** A pose's stability. */
struct PoseMargin {
  /** The centre of mass (cm): chassis frame for pose_margin, world for measured_margin. */
  Vec3d center_of_mass = Vec3d{};
  /** The centre of mass over the mean of the support contacts (cm). */
  double height_cm = 0.0;
  /** The margin standing still, and braking or speeding up (cm). */
  double static_cm = 0.0;
  double dynamic_cm = 0.0;
  int support = 0;
};

/**
 * The stability of a pose with the chassis level, in its own frame: the centre of mass from the
 * legs' wheel centres and the seat (center_of_mass_at), the contact of each support wheel
 * (wheel_contact: its centre at the leg's y, its axle level and square to its roll direction), the
 * centre of mass's height over the mean of those contacts, and the margins (hull_margin;
 * dynamic_margin along the chassis' +X). pose holds one entry per leg of the robot.
 *
 * seat: where the seat stands. One that is not valid says that the robot has none, or that it
 * stands at its zero pose, level; it does not say that where it stands is not known.
 *
 * acceleration, deceleration: the most it may speed up by, and brake by, from there (cm/s^2, both
 * positive): not what it does just now. A robot that may have to stop hard stands less well for it.
 */
PoseMargin pose_margin(const Robot &robot, std::span<const PoseLeg> pose, const MeasuredSeat &seat,
                       double acceleration, double deceleration);

/** The chassis' pose in the world: its origin and axes (unit; Z up out of the belly). */
struct ChassisFrame {
  Vec3d origin = Vec3d{};
  Vec3d x = Vec3d(1.0, 0.0, 0.0);
  Vec3d y = Vec3d(0.0, 1.0, 0.0);
  Vec3d z = Vec3d(0.0, 0.0, 1.0);

  Vec3d to_world(const Vec3d &local) const {
    return origin + x * local.x() + y * local.y() + z * local.z();
  }
};

/**
 * The chassis frame from its measured attitude: X along forward (unit, horizontal) raised pitch_rad
 * (nose up), Y across raised roll_rad (+Y up) and squared to X, Z = X x Y; the origin where a point
 * known in both frames puts it: known_world in the world is known_local in the chassis frame (the
 * mean of its legs' pivots, say; both 0 for the axes alone).
 */
ChassisFrame chassis_frame_from(const Vec3d &forward, double pitch_rad, double roll_rad,
                                const Vec3d &known_world, const Vec3d &known_local);

/**
 * One wheel as measured, for measured_margin: one per leg of the robot, in its
 * order (its radius, tread and roll direction are the leg's).
 */
struct MeasuredWheel {
  /** Its centre (world, cm). */
  Vec3d centre = Vec3d{};
  bool support = false;
  /** The gradient of the surface under it (world). */
  Vec2d gradient = Vec2d{};
};

/**
 * The stability of the robot as measured, in the world: the centre of mass from each leg's measured
 * wheel centre (leg_xz, chassis x-z) and the seat, placed in the world through frame, projected
 * straight down; the contacts of the support wheels (wheel_contact: their measured centres, each
 * axle square to its leg's roll direction in the chassis as frame tilts it) on the surface each
 * stands on; the centre of mass's height over their mean; the margins (dynamic_margin along
 * heading: the way it goes, a horizontal direction in the world, not a velocity, which at rest is
 * none). wheels holds one entry per leg of the robot. support 0 when no wheel is on the ground.
 *
 * seat: as pose_margin's. A rider's weight is most of a chair's: with a seat that moves, a margin
 * reckoned without where it is says the robot stands when it does not. While its readings are lost,
 * the last one there was is a better guess than none.
 *
 * acceleration, deceleration: as pose_margin's, the most it may be asked for and not what is
 * measured.
 *
 * Each wheel's contact is in out_contacts where given (measured_contacts').
 */
PoseMargin measured_margin(const Robot &robot, const ChassisFrame &frame,
                           std::span<const Vec2d> leg_xz, std::span<const MeasuredWheel> wheels,
                           const MeasuredSeat &seat, const Vec2d &heading, double acceleration,
                           double deceleration, SmallVector<Vec3d, 8> *out_contacts = nullptr);

/**
 * What measured_margin measures against: the centre of mass (world) and each wheel's contact
 * (world; one per leg, meaningful where it supports).
 */
void measured_contacts(const Robot &robot, const ChassisFrame &frame, std::span<const Vec2d> leg_xz,
                       std::span<const MeasuredWheel> wheels, const MeasuredSeat &seat,
                       Vec3d &out_com, SmallVector<Vec3d, 8> &out_contacts);

} // namespace rammp::stability
