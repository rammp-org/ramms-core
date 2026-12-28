#pragma once

#include <string>

#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_math/math.hpp"

/**
 * Pure planar kinematics for a parallel 5-bar linkage described by a FiveBarSpec. Stateless and
 * physics-free — it turns a desired endpoint into the two proximal joint angles a controller
 * commands, and the two joint angles back into the endpoint. All positions are in the linkage's
 * local x-z plane (cm), angles in radians (see the spec for the frame).
 */
namespace rammp::linkage {

/**
 * Inverse kinematics: the two proximal joint angles (Vec2d(A, B), rad) that place the shared
 * endpoint at target_xz. reachable is false when either arm can't reach (the returned angles then
 * clamp that arm as close as it gets), when the pair is not a pose the assembled mechanism can hold
 * at the target (checked with compute_endpoint: mirrored assembly, knee past straight), or when a
 * knee would have to bend outside the spec's distal_range_a/B (the angles are still the solution,
 * so a caller can see what was asked); callers should gate commanding on it.
 */
Vec2d solve_ik(const FiveBarSpec &spec, Vec2d target_xz, bool &reachable);

/**
 * Forward kinematics: the shared endpoint (x-z, cm) for a pair of proximal joint angles (Vec2d(A,
 * B), rad). valid is false when the closed loop can't hold those angles — either the distal links
 * can't meet (the point returned is then the closest-approach midpoint) or a passive knee would
 * have to bend past straight (the geometric intersection is returned, but it is not a pose of the
 * assembled mechanism). Live joint readings always produce valid poses; the flag matters for
 * hypothetical angle pairs. The knee ranges (distal_range_a/B) are not checked here: a live reading
 * pressed a little past a knee stop is still where the linkage is.
 */
Vec2d compute_endpoint(const FiveBarSpec &spec, Vec2d joint_angles_ab, bool &valid);

/**
 * What is wrong with a spec that every target is refused for -- a sign that is
 * not +1 or -1, a knee range that is no range -- in words; empty when nothing is.
 */
std::string problem(const FiveBarSpec &spec);

} // namespace rammp::linkage
