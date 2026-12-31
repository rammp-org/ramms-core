#pragma once

#include "rammp_math/fixed_vector.hpp"
#include "rammp_math/math.hpp"

#include "rammp_level/types.hpp"

/**
 * The level assist's geometry: which legs stand, the plane through a set of
 * leg heights, and how much of a wanted correction plane the legs' travel and
 * the robot's clearances allow. Plain C++, no state: every function is a pure
 * function of its arguments. Units and signs as types.hpp.
 *
 * THE CONSTRAINT SET, shared by Allocate and allocate_fraction. For a share s
 * (0..1) of the wanted plane and a ride-height shift r (cm, positive raises
 * the chassis):
 *
 *   P       = s * clamp_axes(correction_deg, tuning.max_correction_deg)
 *   rise_i  = plane_rise(legs[i].xy, legs[i].roll, P)
 *   m       = the mean of rise_i over the support legs (over every leg when
 *             none is a support leg; 0 with no legs)
 *   want_i  = rise_i - m - r
 *
 * so that with r = 0 the support legs' mean offset is zero and the stance's
 * ride height is kept. With M = tuning.leg_range_margin_cm + extra_margin_cm:
 *
 *  - a SUPPORT leg must have Lo_i <= want_i <= Hi_i, where
 *    Lo_i = min(0, min_z + M - base_z) and Hi_i = max(0, max_z - M - base_z).
 *    The min / max with 0 mean a leg whose baseline is already inside its
 *    margin is not a fault: it may stay, but not go further that way.
 *  - a LIFTED leg (support false) follows the plane as far as its travel
 *    goes and stops there without limiting anything, until what it falls
 *    short by would bring its clearance under min_lifted_clearance_cm:
 *    want_i <= max(0, max_z - base_z) + max(0, baseline_clearance_cm -
 *    ground_rise_cm - min_lifted_clearance_cm), ground_rise_cm (0 or more; negative
 *    counts as 0) being how far the ground under the leg is taken to lie
 *    above where its stance's clearance has it (Law::step fills it; 0 as a
 *    plant gives the legs). No lower limit (a lifted leg that cannot extend
 *    as far as the plane asks only ends up higher).
 *  - a CLEARANCE POINT k: the ground under it, in the chassis frame, is taken
 *    to be the plane fit_plane puts through the support legs' baseline wheel
 *    bottoms (base_z - radius_cm; every leg's roll counted), g0_k its height at
 *    the point. The correction raises that ground at the point by
 *    plane_rise(XY_k, true, P) - m - r, which must be at most
 *    max(0, UndersideZ_k - g0_k - MinCm_k). No constraint with no support leg.
 *  - -tuning.ride_height_down_cm <= r <= tuning.ride_height_up_cm.
 *
 * A share s FITS when some r satisfies all of these, to within kRounding (a
 * plane that puts a leg exactly on its margin fits, whatever the last bit of
 * the arithmetic says). s = 0 with r = 0 always fits. The largest share is 1
 * when 1 fits, else the lower end after kAllocateBisections halvings of [0, 1]
 * (lower end fits, upper does not), so it is always a share that fits.
 *
 * Negative ride_height_up_cm, ride_height_down_cm and max_ride_step_cm count as 0.
 * The ground under the clearance points comes from fit_plane's own rules, so
 * with one or two support legs it is level across the direction they do not
 * span.
 */
namespace rammp::level {
/** How far a lifted leg is drawn up over its plane, for the ground under it to be left the clearance
 *  it is to keep: the tuning's, or its stance's own where that is less (cm, 0 or more). */
inline Real lifted_up(const LegReach &leg, Real min_lifted_clearance_cm) {
  return leg.support ? 0.0
                     : max(0.0, max(0.0, leg.ground_rise_cm) +
                                    min(min_lifted_clearance_cm, leg.baseline_clearance_cm) -
                                    leg.baseline_clearance_cm);
}

/**
 * Which legs stand: fills support, baseline_clearance_cm and carry_share of
 * every leg. A leg's wheel bottom is base_z - radius_cm; Low is the lowest of
 * them. baseline_clearance_cm = bottom - Low. A leg that was a support leg (was[i])
 * stays one while that is at most tuning.support_band_out_cm; one that was
 * not becomes one at tuning.support_band_in_cm or less. With Was empty (or
 * not the legs' length) there is no memory and every leg is judged by the
 * In band. Only baseline heights count: an offset never changes who stands.
 * (A leg that stood stays within the larger of the two bands, so a tuning
 * with Out under In cannot drop a leg inside the In band.)
 *
 * carry_share = clamp(1 - baseline_clearance_cm / support_band_in_cm, 0, 1)
 * (with no band: 1 on the lowest bottom, 0 above it). It takes no memory,
 * so it never steps, and it is gone by the INNER band: a leg joins the
 * support set, and leaves it, with a share of 0. The set is kept wide so
 * that who stands does not flap; the share is narrow because a leg drawn
 * up off the ground is in the air from the first of its lift.
 */
void support_mask(std::span<LegReach> legs, std::span<const bool> was, const Tuning &tuning);

/**
 * Where the flat ground a robot rests on lies under each leg when it
 * stands on its BASELINES, for a robot whose stances do not stand level in
 * its own frame: fills every leg's stance_ground_z, which support_mask then
 * judges who stands by. The robot as a rigid body on a flat floor: the
 * plane that touches three wheel bottoms (base_z - radius_cm) that are not
 * in a line, has no other bottom under it, and holds the centre of mass
 * (centre_of_mass_xy, chassis frame, cm) between the three. A leg that is a
 * pair of wheels across the robot (pair_half_track_cm[i] over 0: its wheels
 * at XY -+ (0, that)) meets the ground at either wheel, and its
 * stance_ground_z is the ground under the wheel that would meet it first.
 * pair_half_track_cm may be empty or short: legs past its end are single
 * wheels.
 *
 * The legs that carry are then exactly on that ground, and every other is
 * over it by the clearance its stance gives it -- whichever way the stance
 * leans on the flat, and whichever legs the centre of mass puts the robot
 * on (move it across an axle and the robot rocks onto the other end: the
 * plane changes, and a leg's height over it changes without a step). Only
 * baselines count, as in support_mask.
 *
 * False, with every stance_ground_z 0 (the lowest bottom is then the ground,
 * as for a robot that stands level), when there is no such plane: fewer
 * than three wheels, all in a line, or a centre of mass outside every three
 * that could hold it (a robot that would tip over).
 */
bool stance_ground(std::span<LegReach> legs, std::span<const Real> pair_half_track_cm,
                   const Vec2 &centre_of_mass_xy);

/**
 * A leg whose wheel is still ABOVE where it is told to be carries less:
 * each leg's carry_share (as support_mask left it) less L / support_band_in_cm,
 * not under 0. With late_i = max(0, measured_z - (base_z + dz[i])) (cm; dz
 * the offsets the legs were last told, 0 for a leg past its end), L is
 * late_i less the least late_j among the legs whose share is over 0: what
 * they are all late by (a sag under the load, a stance being lowered) is
 * no leg's lateness.
 *
 * A leg being set down has not reached the ground when its baseline has:
 * until its joint has come down too it stands on nothing, and where it
 * is says nothing of the base. (A wheel BELOW where it is told, a leg
 * late in lifting, is left alone: it is on the ground for as long as it
 * is late, and its baseline's share is already going.) With no band a
 * late leg's share is 0.
 */
void discount_late_legs(std::span<LegReach> legs, std::span<const Real> dz, const Tuning &tuning);

/**
 * The least-squares plane through Values (cm) at XY (chassis cm):
 * value = x tan(pitch) + y' tan(roll) + height, y' being y for a point
 * roll reaches and 0 for one it does not. Only points with use[i] count
 * (Use empty: all); roll[i] says whether roll reaches point i (Roll empty:
 * all). out_deg is (pitch, roll) in degrees, out_height_cm the plane's value
 * at the chassis origin.
 *
 * The inverse of Allocate's rule: fed XY and plane_rise(XY, roll, C) + h
 * for three or more points that are not in line, it returns C and h.
 * Anything that is not a plane (a common height aside, a warp, one leg
 * lifted) is left out as the residual.
 *
 * Where the points do not span a direction (fewer than three, all in
 * line, or no point roll reaches) the slope across the unspanned direction
 * is 0: the minimum-norm solution, taken about the points' centroid, a
 * direction counting as unspanned when its spread is under 1e-6 of the
 * larger one or under 1e-9 cm^2. One point gives a level plane at its
 * value. False, with zeros, only when no point counts. A Use shorter than
 * the points leaves the points past its end out; a Roll shorter than the
 * points takes those past its end as reached by roll.
 */
bool fit_plane(std::span<const Vec2> xy, std::span<const Real> values, std::span<const bool> use,
               std::span<const bool> roll, Vec2 &out_deg, Real &out_height_cm);

/**
 * The correction the joints have actually achieved (deg): the plane
 * through measured_z - base_z of the legs that CARRY the robot, each weighed
 * by the square of its carry_share, each leg's roll honoured, the height dropped. Servo
 * sag, rate limits and travel stops of the legs the robot stands on are in
 * it. A leg carried clear of the ground is not: where it is changes nothing
 * about the base's attitude, and one that rests on its retract stop, or
 * lags a stance ramp, would bend a plane fitted through every leg (the
 * terrain estimate then reads short of the ground). Legs must have been
 * through support_mask, and discount_late_legs where the offsets are known
 * (or carry a carry_share from whoever gave the set).
 *
 * It is fit_plane's least-squares plane with those weights (the square,
 * because a leg with leverage over the rest keeps most of its say down to
 * a small weight: squared, a leg being lifted gives it up more evenly), and
 * fit_plane's rule for a direction the points do not span, but stricter: a
 * direction counts as spanned by the carrying legs when its weighted
 * spread is at least 1e-2 of the larger one (the legs a tenth as wide as
 * they are long) and 1e-9 cm^2. Along a direction they do not span (one
 * carrying leg, two, several all but in line) the slope is that of
 * fit_plane's plane through EVERY leg, unweighted: what the legs were all
 * told, as far as they have followed it. With no share over 0 it is that
 * plane outright. Zero with no legs.
 */
Vec2 measured_correction(std::span<const LegReach> legs);

/**
 * How far the plane the legs stand at has turned since their baselines
 * were prev_base_z (cm, the legs' order): measured_correction's plane, with
 * its weights and its rules, through base_z - prev_base_z (deg). A stance
 * being ramped, or a height jogged on one side, turns the base by this
 * much with the ground standing still; legs all moved alike turn it by
 * nothing. Zero when prev_base_z is not the legs' length. Legs as
 * measured_correction wants them.
 */
Vec2 baseline_plane_move(std::span<const LegReach> legs, std::span<const Real> prev_base_z);

/**
 * How far (deg, 0 or more) the legs' own baselines can have turned the
 * stance since they were prev_base_z: the larger of two planes' sizes
 * through base_z - prev_base_z -- baseline_plane_move's (the legs as far as
 * they carry), and fit_plane's through every leg of the support set alike
 * (support; each leg's roll honoured). The second, because a leg drawn
 * up within the support band may be the very one the robot has rocked
 * back onto: its carry share says it has left the ground, and the base
 * has turned with it all the same. It is for an allowance (GroundGate),
 * so the larger is the one wanted. Zero when prev_base_z is not the legs'
 * length. Legs as measured_correction wants them.
 */
Real baseline_turn_deg(std::span<const LegReach> legs, std::span<const Real> prev_base_z);

/**
 * How far apart the legs the robot stands on are (cm), for how fast the
 * ground can turn under it (GroundGate): the lesser of their extents
 * along x and along y, an extent under kGroundSpanMinCm not counting (legs
 * in a line span nothing that way); kGroundSpanMinCm when neither counts.
 * The standing legs are those with support (every leg when none has).
 * Legs must have been through support_mask. The lesser, because the law
 * does not know which way the robot is travelling, and a break passes
 * soonest under the shorter side.
 */
Real standing_span_cm(std::span<const LegReach> legs);

/**
 * Each leg's offset for the whole plane Deg with nothing limiting it:
 * want_i of the constraint set at s = 1, r = 0, WITHOUT the per-axis
 * clamp (the caller's plane is taken as given). Out is set to the legs'
 * length. What the correction slew measures leg rates and positions with.
 */
void rigid_offsets(std::span<const LegReach> legs, const Vec2 &deg, LegValues &out);

/**
 * The largest share (0..1) of correction_deg that fits the constraint set,
 * with every support leg's limits pulled in by a further extra_margin_cm.
 * The ride shift is free within its allowance (no slew). Legs must have
 * been through support_mask.
 */
Real allocate_fraction(std::span<const LegReach> legs, std::span<const ClearancePoint> points,
                       const Vec2 &correction_deg, const Tuning &tuning, Real extra_margin_cm);

/** allocate_fraction's share, and what stops the plane beyond it. */
struct LegRoom {
  Real share = 1.0;
  /** With Share < 1: the kind of the constraint crossed first beyond it,
   *  found as Allocate finds limiting_leg / limiting_point (a support leg:
   *  LEG_TRAVEL; a lifted one: LIFTED_CLEARANCE; a point: Underside). None
   *  at Share 1. */
  ReachLimit limit = ReachLimit::NONE;
};

/** allocate_fraction, with what limits it. */
LegRoom allocate_reach(std::span<const LegReach> legs, std::span<const ClearancePoint> points,
                       const Vec2 &correction_deg, const Tuning &tuning, Real extra_margin_cm);

/**
 * Every leg's offset for the wanted plane correction_deg. Legs must have
 * been through support_mask.
 *
 * The constraint set with extra_margin_cm 0 and one more limit on r: it may
 * not be further than max_ride_step_cm (0 or more) from prev_ride_cm, the shift
 * of the tick before. Fraction is the largest share that fits; height_cm
 * the r that fits it nearest 0 (so a shift that is no longer needed goes
 * back at the slew rate). Should not even s = 0 fit (the slew window does
 * not yet reach an r the limits allow), Fraction is 0 and height_cm the end
 * of the slew window, cut to the ride allowance, nearest the r the limits
 * want: the rate limit wins and the hard clamp below keeps the legs in
 * their travel.
 *
 * dz[i] = clamp(want_i, min(0, min_z - base_z), max(0, max_z - base_z)) at
 * that s and r, for every leg: a rigid plane over all of them, but for a
 * lifted leg stopped at its travel (and the last-resort clamp). applied_deg
 * = Fraction * clamp_axes(correction_deg, max_correction_deg).
 *
 * With Fraction < 1, limiting_leg / limiting_point name the constraint with
 * the largest violation at the last share the search found not to fit
 * (at the r nearest to fitting: midway between the two limits that clash,
 * kept inside the ride window; an upper limit wins an exact tie, and both
 * stay kNone when only the window is at fault); a leg at Fraction < 1
 * then sits on its margin to within the search's resolution, and height_cm,
 * where the slew window is what binds, within about 0.001 cm of the
 * window's end. Limit is that constraint's kind.
 *
 * reach_left and min_margin_cm are of whatever is NEAREST stopping the plane,
 * a leg's travel or not, at the plane applied (rise_i, m and r as the
 * constraint set, at Fraction and height_cm):
 *  - a support leg with |dz| over kTravelMarginMinMoveCm: the share
 *    1 - dz / Hi_i (dz > 0) or 1 - dz / Lo_i (dz < 0), Hi_i and Lo_i taken
 *    with extra_margin_cm = tuning.soft_zone_cm (the travel the wanted tilt is
 *    planned with: a leg resting at the end of the planned reach reads
 *    0), 0 where that limit is 0; the room travel_margin's (to its true
 *    limit, no margin);
 *  - a lifted leg asked to rise by want_i over kTravelMarginMinMoveCm: the
 *    share 1 - want_i / U_i, U_i the most it may be asked (the constraint
 *    set's), 0 where U_i is 0; the room U_i - want_i;
 *  - an underside point whose ground rises by g_k over
 *    kTravelMarginMinMoveCm: the share 1 - g_k / cap_k, 0 where cap_k is
 *    0; the room cap_k - g_k;
 *  - an axis with |applied_deg| over kReachMinCorrectionDeg: the share
 *    1 - |applied_deg| / max_correction_deg, 0 where that is 0; the room
 *    (max_correction_deg - |applied_deg|) at the standing leg furthest (along
 *    that axis) from the standing legs' middle: arm tan(room).
 * Shares within 0..1, rooms 0 or more. reach_left is the least share (1
 * with none), nearest_limit whose it is (the first of the list on a tie),
 * min_margin_cm the least room (kNoTravelMarginCm with none). rate_use is left 0.
 *
 * With a ride-height allowance (ride_height_up_cm or ride_height_down_cm over 0)
 * the first three kinds' shares are of limits at the shift in use, and the
 * shift is never larger than puts the nearest of them on its limit: they
 * read "none left" from the moment the ride height begins to help. So
 * their least share is then the larger of that and 1 - 1 / N, N being how
 * many times the plane applied would still fit with the shift free
 * (allocate_reach of the plane times 16, held to the per-axis limits, with
 * extra_margin_cm = tuning.soft_zone_cm); nearest_limit is then what stops that
 * larger plane. The axes' shares are as above. min_margin_cm is unchanged:
 * the room at the shift in use.
 */
Allocation allocate(std::span<const LegReach> legs, std::span<const ClearancePoint> points,
                    const Vec2 &correction_deg, const Tuning &tuning, Real prev_ride_cm,
                    Real max_ride_step_cm);

/** What a hand-back takes back out of the legs' commands (plan_adoption). */
struct Adoption {
  /** The plane taken out (deg): the correction levelling goes on with. */
  Vec2 plane_deg = Vec2{};
  /** The whole plane by which the pose differs from the stance (deg), as
   *  fitted: plane_deg where all of it could be taken out. What is left
   *  of it (fitted_deg - plane_deg: past the per-axis limit, or past the
   *  legs' reach) stays in the baselines, and the stance ramp turns the
   *  base by that much. */
  Vec2 fitted_deg = Vec2{};
  /** Each leg's baseline height once the plane is out of it (cm), and the
   *  offset that leaves on the leg (cm, positive retracts): the pose's
   *  height less that baseline. The two together are the pose: nothing
   *  is told to move. */
  LegValues base_z;
  LegValues dz;
};

/**
 * A controller that took the legs (a curb crossing) hands them back in a
 * pose of its own, and a drive mode's stance ramp is about to take them to
 * that mode's stance. Left alone the ramp would turn the base to the
 * ground's attitude, for levelling to turn it back. So the part of the pose
 * that IS levelling -- the plane by which it differs from the stance -- is
 * taken back out of the commands and given to the law as its correction
 * (Inputs::resume_plane_deg), and the ramp is left only what the plane does
 * not explain: a ride height, a wheel carried up or set down.
 *
 * Legs are the legs with base_z the pose as the motors are told it (no
 * offsets on); stance_z each leg's height in the stance they are about to
 * be taken to (cm, the legs' order).
 *
 *  1. Who stands in the stance: support_mask of the legs at stance_z, no
 *     memory. The base's attitude there is set by those legs, so
 *  2. the plane is fit_plane's through base_z - stance_z over them (each
 *     leg's roll honoured), within tuning.max_correction_deg per axis.
 *  3. The offsets are the ones the law's own allocation gives that plane
 *     on the baselines they leave (Allocate with no ride shift, the legs
 *     through support_mask with no memory, as Law::step does on the step it
 *     adopts): dz, and base_z = pose - dz, kept inside the leg's travel.
 *     Found by kAdoptPasses rounds of that, the first from the plane taken
 *     about the legs that stand in the stance (so that a leg the stance
 *     carries off the ground starts from a baseline that keeps it off the
 *     ground). A plane the legs' travel does not allow whole is cut to the
 *     share that fits; the rest stays in the baselines for the ramp.
 *
 * A leg the plane would put past its travel (a raised leg already on its
 * retract stop, asked to come further up) keeps what it can: its dz then
 * differs from the allocation's, and the law catches it up at the legs'
 * own rate (Inputs::resume_dz). False, with Out empty, when there is no
 * leg, stance_z is not the legs' length, or no leg stands in the stance.
 */
bool plan_adoption(std::span<const LegReach> legs, std::span<const Real> stance_z,
                   std::span<const ClearancePoint> points, const Tuning &tuning, Adoption &out);

/**
 * The least travel (cm, 0 or more) a support leg has left, to its true
 * limit (no margin), in the direction its offset moved it: max_z - (base_z +
 * dz) for dz > 0, (base_z + dz) - min_z for dz < 0. A leg moved less than
 * kTravelMarginMinMoveCm is not counted: a leg whose stance rests it on a
 * stop, and is not asked further, is not "at reach". kNoTravelMarginCm when
 * no leg counts.
 */
Real travel_margin(std::span<const LegReach> legs, std::span<const Real> dz);
} // namespace rammp::level
