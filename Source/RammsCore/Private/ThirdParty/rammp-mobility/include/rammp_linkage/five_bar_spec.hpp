#pragma once

#include <numbers>
#include <string>

#include "rammp_math/math.hpp"

namespace rammp::linkage {

/**
 * The geometry of one planar 5-bar linkage: two actuated pivots on the chassis (A, B), each
 * carrying a proximal link to a passive knee, and from each knee a distal link to an endpoint they
 * share -- where a leg has its wheel. Turning the two proximal joints places that endpoint in the
 * linkage's own x-z plane.
 *
 * All of it is in that plane, in centimetres: Vec2d(x, z), x along the robot's forward axis and z
 * (the vector's y) up. A joint's angle (rad, as its motor has it) makes a link's direction in the
 * plane (atan2(z, x)): direction = zero_dir + angle_sign * joint_angle.
 *
 * The sign, by the right-hand rule: a hinge about +Y turns +X towards -Z, so it takes the direction
 * down: angle_sign is -1 for a joint whose axis is (0, 1, 0) and +1 for one whose axis is (0, -1,
 * 0). A sign the wrong way round is not caught by solving there and back again; the leg just moves
 * the opposite way (longer when asked to be shorter).
 *
 * There is no geometry by default: every length is the robot's own.
 */
struct FiveBarSpec {
  /** Proximal motor A: the name its robot has for it. */
  std::string proximal_motor_a;

  /** Proximal motor B, the other pivot's. */
  std::string proximal_motor_b;

  /** Grounded pivot A position in the local x-z plane (cm). */
  Vec2d pivot_a = Vec2d{};

  /** Grounded pivot B position in the local x-z plane (cm). */
  Vec2d pivot_b = Vec2d{};

  /** Proximal link length A (pivot A -> knee A), cm. */
  float proximal_length_a = 0.0f;

  /** Distal link length A (knee A -> endpoint), cm. */
  float distal_length_a = 0.0f;

  /** Proximal link length B (pivot B -> knee B), cm. */
  float proximal_length_b = 0.0f;

  /** Distal link length B (knee B -> endpoint), cm. */
  float distal_length_b = 0.0f;

  /** Absolute x-z direction (rad) of proximal link A when its joint angle is 0. */
  float zero_dir_a = 0.0f;

  /**
   * Sign mapping joint-angle increase to link-angle increase for A (+1 or -1):
   * -1 for a hinge about +Y, +1 for -Y (see above).
   */
  float angle_sign_a = -1.0f;

  /** Absolute x-z direction (rad) of proximal link B when its joint angle is 0. */
  float zero_dir_b = 0.0f;

  /**
   * Sign mapping joint-angle increase to link-angle increase for B (+1 or -1):
   * -1 for a hinge about +Y, +1 for -Y (see above).
   */
  float angle_sign_b = 1.0f;

  /**
   * IK elbow branch for arm A: true = the proximal link sits at (pivot->endpoint direction) +
   * interior angle. Must match the physical assembly or IK returns the mirrored (crossed-knee)
   * solution.
   */
  bool elbow_up_a = true;

  /** IK elbow branch for arm B (see elbow_up_a). */
  bool elbow_up_b = false;

  /**
   * Knee limits for arm A (rad, X = lowest, Y = highest): the range the
   * passive knee's angle must stay in for the mechanism to hold a pose.
   *
   * The knee angle is GEOMETRIC: the signed angle from proximal link A's
   * direction to distal link A's direction in this x-z plane (positive from
   * +X towards +Z, like the link angles), 0 at a straight knee. An elbow-up
   * arm (elbow_up_a) therefore bends negative and an elbow-down arm positive,
   * and a range sits on that side of 0.
   *
   * It is not what a simulator's knee joint reads. A joint usually reads 0 in the pose the model
   * was built in, where the knee need not be straight, and may turn either way. A hinge range [lo,
   * hi] becomes sorted(Rel0 + S * lo, Rel0 + S * hi), where Rel0 is this angle in the built pose
   * and S is the sign angle_sign_a would have for the knee hinge (-1 about +Y, +1 about -Y, both
   * flipped when translation_sign is -1, since a mirrored frame turns every rotation round).
   * Copying the hinge range across unchanged bounds a different angle: it either refuses poses the
   * leg can hold or keeps accepting ones it cannot.
   *
   * Enforced by rammp::linkage::solve_ik, so by everything that asks it whether a target is
   * reachable, the curb planner among them. compute_endpoint does not check it: a live reading
   * pressed against a stop is still a pose. Checked modulo 2*pi, so a range may straddle +-pi; the
   * default, the whole circle, bounds nothing and leaves a spec without limits exactly as it was.
   */
  Vec2d distal_range_a = Vec2d(-std::numbers::pi, std::numbers::pi);

  /** Knee limits for arm B (rad), in the same convention as distal_range_a. */
  Vec2d distal_range_b = Vec2d(-std::numbers::pi, std::numbers::pi);

  /**
   * FK picks the endpoint on a fixed side of the knee-A -> knee-B line (the mechanism can't cross
   * that line without the distal links going collinear). By default the endpoint is below the
   * knees where A is the arm ahead (at the greater x); flip for a mechanism assembled the other way
   * round.
   */
  bool flip_endpoint_side = false;

  /**
   * +1 when this linkage's local +X points forward on the robot, -1 when the
   * leg is mounted mirrored and its local +X points aft.
   *
   * Without it a pair of legs mirrored left and right disagrees about which way "forward" is: both
   * reach the same endpoint in their own frames, which are mirror images. The functions of this
   * library work in the linkage's own frame; whoever turns the robot's positions into it and back
   * applies this.
   */
  float translation_sign = 1.0f;
};

} // namespace rammp::linkage
