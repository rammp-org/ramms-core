#pragma once

#include <span>

#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"

/**
 * The seat mechanism's kinematics (SeatSpec): a planar 5-bar whose shared endpoint carries the
 * platform's pivot a little further along arm A's distal link, and a tilt motor at the pivot. Pure
 * functions of the spec, in the chassis' x-z plane (cm, x forward, z up), angles in radians as the
 * motors read them (the spec's angle signs map them to link angles).
 */
namespace rammp::curb {

/**
 * Where the mechanism puts the platform's pivot for a pair of 5-bar motor angles, and the absolute
 * angle of arm A's distal link (the platform turns with it, less the tilt motor).
 */
struct SeatPose {
  Vec2d pivot = Vec2d{};
  double link_angle = 0.0;
  /** The 5-bar closes at these angles (rammp::linkage::compute_endpoint). */
  bool valid = false;
};

/** Forward kinematics: the pose at 5-bar motor angles (A, B). */
SeatPose seat_forward(const SeatSpec &seat, Vec2d angles_ab);

/**
 * Inverse kinematics: the 5-bar motor angles (A, B) that put the pivot at target, found from hint
 * (the angles now) by Newton's method on the forward kinematics, so the solution stays on the
 * mechanism's own assembly branch. False when it does not converge, closes nowhere, or a knee
 * leaves the spec's distal_range_a/B (rammp::linkage::solve_ik at the endpoint found); out_angles
 * then holds the last try.
 */
bool seat_solve(const SeatSpec &seat, Vec2d target, Vec2d hint, Vec2d &out_angles,
                SeatPose *out_pose = nullptr);

/**
 * The platform's pitch relative to the chassis (rad, nose up positive) with arm A's distal link at
 * link_angle, against link_angle0 (its angle at the zero pose, where the platform is level) and the
 * tilt motor at tilt_angle (0 without a tilt motor).
 */
double seat_platform_pitch(const SeatSpec &seat, double link_angle, double link_angle0,
                           double tilt_angle);

/**
 * The tilt motor angle that pitches the platform pitch_rad relative to
 * the chassis with the link at link_angle (the inverse of seat_platform_pitch).
 */
double seat_tilt_for(const SeatSpec &seat, double link_angle, double link_angle0, double pitch_rad);

/**
 * The tilt motor's command with trim_rad taken back off it: a platform pitch (rad, nose up) that
 * was added to the command on top of the rider's own setting (a level assist's seat trim, folded
 * into the command as a crossing took the seat). The platform's pitch at what this returns is its
 * pitch at tilt_command less trim_rad, whatever the link's angle.
 */
double seat_tilt_less_trim(const SeatSpec &seat, double tilt_command, double trim_rad);

/**
 * The pitch in the world the platform is held at (rad), a step on from ref_rad toward the rider's
 * own own_rad: by max_step_rad at most, and never past it. A crossing that begins on a slope takes
 * the seat over at the slope's pitch; the rider is level (at their own setting) once the base is,
 * not held at the slope's for the crossing.
 */
double seat_pitch_ref_step(double ref_rad, double own_rad, double max_step_rad);

/**
 * The rider's own platform pitch (rad, against the base) as a crossing takes the seat over.
 * commanded_rad is the pitch the seat's commands stand for now. A crossing before this one that
 * held kept_own_rad (kept) left the seat's motors commanded to kept_commands, its tilt making up
 * for the base's pitch at its last tick; where they are commanded the same still (now_commands, the
 * same motors in the same order), nobody has set the seat since and the rider's setting is the one
 * kept, not the pitch read back. Commanded otherwise since (a drive stance, the seat's own
 * controls): what is commanded now is the setting.
 */
double seat_own_pitch_at_take_over(bool kept, double kept_own_rad,
                                   std::span<const float> kept_commands,
                                   std::span<const float> now_commands, double commanded_rad);

/**
 * The fore/aft the pivot can be held at while at height z (cm, chassis frame): the least and most x
 * the mechanism reaches there, scanned at step_cm from the pivot's x with the motors at hint (the
 * zero pose's for zero; the solver walks from hint), within the motors' ranges when given (robot
 * sense; min >= max: unbounded). valid false when it does not reach z at that x at all.
 */
Vec2d seat_reach_x(const SeatSpec &seat, double z, Vec2d hint, Vec2d range_a, Vec2d range_b,
                   bool &valid, double step_cm = 1.0, double span_cm = 80.0);

} // namespace rammp::curb
