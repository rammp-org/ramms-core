#pragma once

#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"

/**
 * Pure planar kinematics for a crank-rocker leg (FourBarSpec). Stateless and physics-free: crank
 * angle to wheel centre, and a wheel height back to the crank angle that reaches it. Positions are
 * chassis x-z cm, angles rad.
 */
namespace rammp::linkage {

/**
 * Wheel centre for a crank angle. valid is false when the loop cannot close there, or closes only
 * with the rocker outside its joint range; the result is then meaningless.
 */
Vec2d compute_wheel_center(const FourBarSpec &spec, float crank_angle, bool &valid);

/**
 * The crank angle that puts the wheel centre at height z (cm), and the fore/aft position the wheel
 * then sits at. reachable is false when z is outside what the crank's range reaches; the angle is
 * then the end of the range nearest z.
 */
float solve_crank_for_height(const FourBarSpec &spec, float z, bool &reachable, float &out_wheel_x);

/** Lowest and highest wheel-centre heights (cm) across the crank range. */
Vec2d get_height_range(const FourBarSpec &spec);

} // namespace rammp::linkage
