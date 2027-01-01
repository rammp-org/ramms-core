#include "rammp_level/law.hpp"

namespace rammp::level {
// Named, not anonymous: a project may build these files as one (a unity build),
// where their helpers may well be called the same.
namespace LawImpl {
using Legs = FixedVector<LegReach, kMaxLegs>;

/** Nothing is applied any more: the correction, the integral, the ride
 *  shift and the offsets are zero, and the last allocation's figures
 *  read as "no offsets". */
void zero_correction(LawState &state, int num_legs) {
  state.correction_deg = Vec2{};
  state.loop.reset();
  state.ride_cm = 0.0;
  state.height_rate_cm_s = 0.0;
  state.last_dz.assign(num_legs, 0.0);
  state.held_cm.assign(num_legs, 0.0);
  state.kept_cm.clear();
  state.held_base_z.clear();
  state.fraction = 1.0;
  state.reach_left = 1.0;
  state.min_margin_cm = kNoTravelMarginCm;
  state.limiting_leg = kNone;
  state.limiting_point = kNone;
  state.limit = ReachLimit::NONE;
  state.nearest_limit = ReachLimit::NONE;
  state.falls_short = false;
  state.goal_limit = ReachLimit::NONE;
  state.saturated = false;
  state.axis_limited = false;
  state.rate_limited = false;
  state.legs_behind = false;
  state.loop_open = false;
  state.clear.reset();
}

/** The base's wanted attitude W: the rider's (LawState::tilt) less the
 *  part of its pitch that the seat holds. */
Vec2 base_wanted(const LawState &state) {
  return state.tilt.get() - Vec2(state.seat_share.get().x(), 0.0);
}

/** The seat's trim has gone into the seat's own command, or is gone:
 *  the seat holds none of the rider's wanted pitch now. */
void zero_seat(LawState &state) {
  state.seat_trim.zero();
  state.seat_share.reset(Vec2{});
}

/** The seat's trim is what the seat carries as an offset now
 *  (Inputs::seat_trim_on_deg; none where that is not a number): what the
 *  law goes on from when it starts with no trim of its own. The share
 *  is set from it by whoever starts the wanted attitudes next
 *  (start_wanted_from). */
void take_up_seat(LawState &state, const Inputs &in) {
  state.seat_trim.set(is_finite(in.seat_trim_on_deg) ? in.seat_trim_on_deg : 0.0);
  state.seat_share.reset(Vec2{});
}

/**
 * The wanted attitudes start again from where things stand: the BASE's
 * at Deg, at rest, and the rider's at that with the trim the seat
 * already carries -- which is where the rider is -- so that nothing is
 * asked to move, the seat included. What the seat carries is all share
 * from here (it is walked to where it belongs on the tilt policy).
 */
void start_wanted_from(LawState &state, const Vec2 &deg) {
  const Vec2 share(state.seat_trim.get(), 0.0);
  state.seat_share.reset(share);
  state.tilt.reset(deg + share);
}

/** A leg, or a point, every number of which is one. */
bool all_finite(const LegReach &leg) {
  return is_finite(leg.xy) && is_finite(leg.base_z) && is_finite(leg.measured_z) &&
         is_finite(leg.min_z) && is_finite(leg.max_z) && is_finite(leg.max_rate_cm_s) &&
         is_finite(leg.radius_cm) && is_finite(leg.baseline_clearance_cm) &&
         is_finite(leg.carry_share) && is_finite(leg.stance_ground_z) && is_finite(leg.load_n) &&
         is_finite(leg.ground_rise_cm);
}

bool all_finite(const ClearancePoint &point) {
  return is_finite(point.xy) && is_finite(point.underside_z) && is_finite(point.min_cm);
}

/**
 * Go on from the correction as it stands. The filters start from this
 * step's readings (what they held is from before whatever interrupted
 * the levelling), the wanted attitude starts at the attitude as found,
 * at rest, and the integral is set so the loop's next answer is the
 * correction already applied: nothing steps.
 */
void cold_resume(LawState &state, const Inputs &in, const Vec2 &achieved_deg, bool valid,
                 const Tuning &tuning) {
  if (valid) {
    state.attitude.seed(in.attitude_deg);
    state.ground.seed(in.attitude_deg + achieved_deg);
    state.terrain.seed(in.attitude_deg + achieved_deg);
    state.seat_ground.seed(in.attitude_deg + achieved_deg);
  }
  if (state.attitude.is_seeded()) {
    start_wanted_from(state, state.attitude.get());
    state.loop.start_from(state.correction_deg, base_wanted(state), state.terrain.get(), tuning);
  } else {
    // No attitude has ever been read (a plane adopted blind): there
    // is nothing to start the loop from. The resume that follows
    // the first reading does it.
    start_wanted_from(state, tuning.level_reference_deg);
    state.loop.reset();
  }
  state.quiet.reset();
  state.divergence.reset();
  state.support.clear();
  state.saturated = false;
  state.axis_limited = false;
  state.rate_limited = false;
  state.legs_behind = false;
  state.falls_short = false;
  state.goal_limit = ReachLimit::NONE;
  state.release_open = false;
  state.loop_open = false;
  state.prev_ground_deg = state.terrain.get();
  // What may be carried starts again from what is carried.
  state.carry.reset();
  // ... and nothing is known of the ground under the carried wheels.
  state.clear.reset();
  // (The estimates were taken afresh: what the stance leaned by before is not gone on from.)
  state.stance_lean = false;
}

/** The legs with who stands, each lifted leg's clearance and how far
 *  each carries: found from the baselines, going on from the set in
 *  Was, and from how far each joint is behind the offset in dz; or as
 *  the plant gave them. */
void mask_legs(const Inputs &in, const Tuning &tuning, std::span<const bool> was,
               std::span<const Real> dz, Legs &out_legs) {
  out_legs.clear();
  out_legs.append(in.legs.first(count(in.legs)));
  if (!in.support_given) {
    support_mask(out_legs, was, tuning);
    discount_late_legs(out_legs, dz, tuning);
  } else {
    for (LegReach &leg : out_legs) {
      leg.carry_share = leg.support ? 1.0 : 0.0;
    }
  }
}

/** The legs as the allocation needs them: who stands, and each lifted
 *  leg's clearance. Returns how many stand. */
int prepare_legs(const Inputs &in, const Tuning &tuning, LawState &state, Legs &out_legs) {
  mask_legs(in, tuning, state.support, state.last_dz, out_legs);
  // Kept either way, so the hysteresis has something to go on from
  // when the plant stops giving the set.
  state.support.clear();
  int standing = 0;
  for (const LegReach &leg : out_legs) {
    state.support.push_back(leg.support);
    standing += leg.support ? 1 : 0;
  }
  return standing;
}

/**
 * The last word on the legs' rate. The slew keeps the PLANE within the
 * legs' rate, but two things move every offset without passing through
 * it: the height term (the mean over the legs that stand, which jumps
 * when a leg joins or leaves them) and the allocation's cut at reach
 * (which can fall in one step when a baseline or the support set
 * moves). So the offsets go from the ones last given towards the
 * allocation's as a whole, in two parts.
 *
 * THE COMMON HEIGHT first: the mean, over the legs that stand (over
 * every leg when none does), of what the step asks. The allocation
 * keeps that mean at zero while the same legs stand, so it is the
 * height term catching up and nothing else, and it is a change of
 * ride height: it goes at the ride height's own rate
 * (ride_height_rate_cm_per_sec), picked up and lost again over
 * kRideHeightRampSeconds, every leg alike, and the rest of it waits
 * for the next steps. Legs quick enough to make the whole of it inside
 * one frame would otherwise all be told it at once, and legs do not
 * all answer alike: the base heaves and pitches. in_out_height_rate is
 * how fast it is going (cm/s), kept from step to step. (No such rate,
 * 0 or less: the legs' rate below is the only limit on it.)
 *
 * THE LEGS' RATE then: what is left goes by the share that keeps every
 * leg that counts within leg_rate_fraction of its rate. A blend of two
 * rigid planes is a rigid plane, and so is one moved by a common
 * height. The legs that count are the ones the robot stands on, and a
 * lifted leg being brought UP (it is carried with the plane to keep
 * its clearance, and late in coming up it loses some). A lifted leg
 * being let DOWN does not count: where it is changes nothing about
 * the base, and held to its pace the legs that carry the robot would
 * unwind a correction at a fraction of what they can do. It is given
 * its own rate instead, on its own, and catches the plane up after
 * (out_lifted_behind: an offset is then short of the allocation's,
 * which a release must wait for, and no reason to hold the integral).
 *
 * Returns whether either held the PLANE back; the leg-rate use the
 * step asked of the legs that count (before any cut) is taken into
 * in_out_rate_use.
 */
bool limit_leg_steps(const Legs &legs, const LegValues &from, LegValues &in_out_dz, Real dt,
                     const Tuning &tuning, Real &in_out_rate_use, Real &in_out_height_rate,
                     bool &out_lifted_behind, bool real_moves) {
  out_lifted_behind = false;
  if (dt <= 0.0 || count(from) != count(in_out_dz) || count(legs) != count(in_out_dz) ||
      count(legs) == 0) {
    return false;
  }
  // A lifted leg let down is not the plane's business, nor is one drawn up off ground that is higher
  // under it: the plane goes on, and it comes up after it at its own rate.
  const auto counts = [&legs, &tuning](int index, Real move) {
    const LegReach &leg = legs[index];
    return leg.support || (move > 0.0 && lifted_up(leg, tuning.min_lifted_clearance_cm) <= 0.0);
  };
  // Allocate's last resort: an offset never past the leg's travel.
  const auto within_travel = [&legs](int index, Real dz) {
    return clamp(dz, min(0.0, legs[index].min_z - legs[index].base_z),
                 max(0.0, legs[index].max_z - legs[index].base_z));
  };
  Real use = 0.0;
  Real support_sum = 0.0;
  Real all_sum = 0.0;
  int support_count = 0;
  for (int index = 0; index < count(legs); ++index) {
    const Real move = in_out_dz[index] - from[index];
    if (legs[index].max_rate_cm_s > 0.0 && counts(index, move)) {
      use = max(use, abs(move) / (dt * legs[index].max_rate_cm_s));
    }
    all_sum += move;
    if (legs[index].support) {
      support_sum += move;
      ++support_count;
    }
  }
  in_out_rate_use = max(in_out_rate_use, use);

  // The common height, at the ride height's rate: as fast as can
  // still stop on what is asked, the speed changing no faster than
  // brings it from rest to the rate in kRideHeightRampSeconds.
  const Real common = support_count > 0 ? support_sum / support_count : all_sum / count(legs);
  const Real max_rate = tuning.ride_height_rate_cm_per_sec;
  const Real max_change = max_rate > 0.0 ? max_rate * dt / kRideHeightRampSeconds : 0.0;
  Real held = 0.0;
  if (max_rate <= 0.0 ||
      (abs(common) <= kRideStepSlackCm && abs(in_out_height_rate) <= max_change)) {
    // Nothing to catch up (the mean of a plane about itself, to the
    // last bit), or no rate to do it at: all of it, and at rest.
    in_out_height_rate = 0.0;
  } else {
    const Real accel = max_rate / kRideHeightRampSeconds;
    const Real can_stop = sqrt(square(accel * dt) + 2.0 * accel * abs(common)) - accel * dt;
    const Real wanted = sign(common) * min(max_rate, can_stop);
    in_out_height_rate += clamp(wanted - in_out_height_rate, -max_change, max_change);
    Real given = in_out_height_rate * dt;
    if (given * common > 0.0 && abs(given) >= abs(common)) {
      given = common;
    }
    held = common - given;
    // (A hair left for the next step is no height held back: the
    // "can still stop" rule leaves the square of a small move
    // behind, a ride height that follows a correction being
    // trimmed moves a little every step, and "held back" would
    // then hold the integral that is doing the trimming.)
    if (real_moves && abs(held) <= kHeightHairCm) {
      held = 0.0;
    }
  }

  // The legs' rate, on what is left.
  Real share = 1.0;
  if (tuning.leg_rate_fraction > 0.0) {
    Real left_use = 0.0;
    for (int index = 0; index < count(legs); ++index) {
      // What the leg is really asked to move: a leg the allocation
      // has stopped at the end of its travel (a carried wheel on its
      // retract stop) is not moved by the common height that is held
      // back, and must not be counted as if it were -- it would hold
      // every other leg, and the ride height with them, to a crawl.
      const Real move = real_moves ? within_travel(index, in_out_dz[index] - held) - from[index]
                                   : in_out_dz[index] - held - from[index];
      if (legs[index].max_rate_cm_s > 0.0 && counts(index, move)) {
        left_use = max(left_use, abs(move) / (dt * legs[index].max_rate_cm_s));
      }
    }
    // (The hair: a plane the slew has just cut to the fraction
    // exactly is not held back again over the last bit of the
    // arithmetic.)
    if (left_use > tuning.leg_rate_fraction * (1.0 + kRounding)) {
      share = tuning.leg_rate_fraction / left_use;
    }
  }
  const bool plane_held = held != 0.0 || share != 1.0;
  for (int index = 0; index < count(legs); ++index) {
    const LegReach &leg = legs[index];
    Real move = (in_out_dz[index] - held - from[index]) * share;
    // A lifted leg let down, or drawn up, goes at its own rate, whatever
    // the plane's: the rest of its way waits for the next steps.
    bool own_pace = false;
    if (!counts(index, move) && leg.max_rate_cm_s > 0.0 && tuning.leg_rate_fraction > 0.0) {
      const Real most = tuning.leg_rate_fraction * leg.max_rate_cm_s * dt;
      if (abs(move) > most * (1.0 + kRounding)) {
        move = sign(move) * most;
        own_pace = true;
        out_lifted_behind = true;
      }
    }
    if (!plane_held && !own_pace) {
      continue; // the allocation's own, to the last bit
    }
    // Allocate's last resort, kept: never past the travel.
    in_out_dz[index] = clamp(from[index] + move, min(0.0, leg.min_z - leg.base_z),
                             max(0.0, leg.max_z - leg.base_z));
  }
  return plane_held;
}

/** Keep an allocation's figures for the steps that reuse them. */
void keep_allocation(LawState &state, const Allocation &alloc) {
  state.last_dz = alloc.dz;
  state.fraction = alloc.fraction;
  state.reach_left = alloc.reach_left;
  state.min_margin_cm = alloc.min_margin_cm;
  state.limiting_leg = alloc.limiting_leg;
  state.limiting_point = alloc.limiting_point;
  state.limit = alloc.limit;
  state.nearest_limit = alloc.nearest_limit;
}

/** The plane the legs make of their baselines when each stands cm[i]
 *  (cm) off its baseline: measured_correction's, with its weights. */
Vec2 plane_of_heights(const Legs &legs, std::span<const Real> cm) {
  Legs at = legs;
  for (int index = 0; index < count(at); ++index) {
    at[index].measured_z = at[index].base_z + (has(cm, index) ? cm[index] : 0.0);
  }
  return measured_correction(at);
}

/**
 * Whether a leg's baseline has moved from where it was last found
 * still (kBaselineStillCm); when one has, every leg's is taken as found.
 * A stance being ramped, a height being jogged: something is moving
 * the base under the offsets, and a base at rest would be carried off
 * level with nothing written.
 */
bool baselines_moved(const Inputs &in, LawState &state) {
  bool moved = count(state.still_base_z) != count(in.legs);
  const bool first = moved;
  // (A leg nothing commands has no baseline to move: where its joint
  // is says nothing, and it keeps the place it was last commanded at,
  // so that being taken back there is no move either.)
  for (int index = 0; index < count(in.legs) && !moved; ++index) {
    moved = in.legs[index].has_baseline &&
            abs(in.legs[index].base_z - state.still_base_z[index]) > kBaselineStillCm;
  }
  if (moved) {
    for (int index = 0; index < count(in.legs); ++index) {
      if (first) {
        state.still_base_z.push_back(in.legs[index].base_z);
      } else if (in.legs[index].has_baseline) {
        state.still_base_z[index] = in.legs[index].base_z;
      }
    }
  }
  // (The first sight of the legs is not a move.)
  return moved && !first;
}

/** The attitude gone for good: missing now, and for as long as that takes (which may be no time). */
bool is_lost(const LawState &state, const Tuning &tuning) {
  return state.loss_seconds > 0.0 && state.loss_seconds >= tuning.measurement_loss_seconds;
}

/**
 * The law's step 0a: carried legs held clear of a stance ground that
 * rises under them. Moves state.held_cm on (and kept_cm, held_base_z) and
 * gives the legs as held in out_legs. False, out_legs untouched, when no
 * leg is held: the legs are then as given.
 */
bool hold_carried(const Inputs &given, Real dt, const Tuning &tuning, LawState &state,
                  Legs &out_legs) {
  const int num = count(given.legs);
  if (count(state.held_cm) != num) {
    state.held_cm.assign(num, 0.0);
    state.kept_cm.clear();
    state.held_base_z.clear();
  }
  const auto as_held = [&given, &state, num](Legs &legs) {
    bool any = false;
    for (int index = 0; index < num; ++index) {
      any = any || state.held_cm[index] != 0.0;
    }
    if (!any) {
      return false;
    }
    legs.clear();
    legs.append(given.legs.first(num));
    for (int index = 0; index < num; ++index) {
      legs[index].base_z += state.held_cm[index];
    }
    // The ground the stance rests on with the held legs where they are held.
    stance_ground(legs, given.stance_pair_half_track_cm, given.stance_centre_xy);
    return true;
  };
  if (!given.stance_centre || given.support_given || num == 0 || !state.arbiter.has_offsets()) {
    state.held_cm.assign(num, 0.0);
    state.kept_cm.clear();
    state.held_base_z.clear();
    return false;
  }
  const State was = state.arbiter.get_state();
  const bool levelling = was == State::ACTIVE && given.enable && given.mode == Mode::ALLOWED &&
                         !given.yield && !given.resume;
  // A leg held further or less far is told nothing by that alone: what
  // it carries over its own baseline stays, and the offset it had over
  // the baseline as held changes by as much the other way. (The legs'
  // rate is then counted on what a leg is really asked to move.)
  const auto hold_at = [&state](int index, Real held_cm) {
    if (has(state.last_dz, index)) {
      state.last_dz[index] += state.held_cm[index] - held_cm;
    }
    state.held_cm[index] = held_cm;
  };
  if (dt > 0.0 && levelling && !given.stance_changing) {
    // Who stands, the legs as held so far: as the last step left it.
    Legs held;
    if (!as_held(held)) {
      held.append(given.legs.first(num));
    }
    support_mask(held, state.support, tuning);
    const auto over = [](const LegReach &leg) {
      return leg.base_z - leg.radius_cm - leg.stance_ground_z;
    };
    Real lowest = over(held[0]);
    for (const LegReach &leg : held) {
      lowest = min(lowest, over(leg));
    }
    const bool afresh = count(state.kept_cm) != num || count(state.held_base_z) != num;
    if (afresh) {
      state.kept_cm.assign(num, 0.0);
      state.held_base_z.assign(num, 0.0);
    }
    for (int index = 0; index < num; ++index) {
      const LegReach &leg = given.legs[index];
      // Its clearance as held, and as its baseline alone would have it.
      const Real clear_cm = over(held[index]) - lowest;
      const Real alone_cm = clear_cm - state.held_cm[index];
      if (afresh || held[index].support || !leg.has_baseline) {
        state.kept_cm[index] = clear_cm;
      } else {
        // (Its own baseline's moves are its own: lowered by its
        // command, it comes down.)
        state.kept_cm[index] += leg.base_z - state.held_base_z[index];
        const Real short_cm = state.kept_cm[index] - alone_cm;
        // No further than its travel lets it be held, with the offset it last had.
        const Real last_cm = has(state.last_dz, index) ? state.last_dz[index] : 0.0;
        hold_at(index, min(short_cm > kHeldSlackCm ? short_cm - kHeldSlackCm : 0.0,
                           max(0.0, leg.max_z - leg.base_z - last_cm)));
      }
      state.held_base_z[index] = leg.base_z;
    }
  } else if (dt > 0.0 && !levelling && was != State::HOLDING) {
    // Given back: no leg is held, and each goes from where it was
    // held to where its baseline and the plane have it as any
    // lifted leg is let down (limit_leg_steps: at its own rate).
    for (int index = 0; index < num; ++index) {
      hold_at(index, 0.0);
    }
    state.kept_cm.clear();
    state.held_base_z.clear();
  } else if (dt > 0.0) {
    // A stance being changed, no attitude: held as it is, the
    // clearances taken afresh after.
    state.kept_cm.clear();
    state.held_base_z.clear();
  }
  return as_held(out_legs);
}
/** What a cross fall of roll_deg takes from the clearance of the pairs the stance carries, added to
 *  the ground each is kept clear of. A pair is one leg of two wheels: the roll taken out of the base
 *  has one of a carried pair's lower than its middle, and has the pair that stands on one wheel, its
 *  middle up by as much -- which the plane takes for pitch, and so lowers the carried pair across the
 *  single wheels from it. */
void clear_pairs(Legs &legs, std::span<const Real> half_track_cm, Real roll_deg) {
  const auto half_track_of = [&half_track_cm](int index) {
    return has(half_track_cm, index) && is_finite(half_track_cm[index])
               ? max(0.0, half_track_cm[index])
               : 0.0;
  };
  Real singles_x = 0.0;
  int singles = 0;
  for (int index = 0; index < count(legs); ++index) {
    if (legs[index].support && half_track_of(index) <= 0.0) {
      singles_x += legs[index].xy.x();
      ++singles;
    }
  }
  singles_x /= max(1, singles);
  const Real fall = tan(deg_to_rad(roll_deg));
  for (int index = 0; index < count(legs); ++index) {
    LegReach &leg = legs[index];
    if (leg.support || half_track_of(index) <= 0.0) {
      continue;
    }
    Real across_cm = half_track_of(index);
    for (int other = 0; other < count(legs) && singles > 0; ++other) {
      const Real arm_cm = singles_x - legs[other].xy.x();
      if (legs[other].support && half_track_of(other) > 0.0 && abs(arm_cm) > 1.0) {
        across_cm += max(0.0, half_track_of(other) * (leg.xy.x() - singles_x) / arm_cm);
      }
    }
    leg.ground_rise_cm += across_cm * fall;
  }
}
} // namespace LawImpl

Outputs Law::step(const Inputs &asked, Real in_dt, const Tuning &tuning, LawState &state) {
  // A robot with more legs or points than there is room for is not levelled at all: levelled on
  // some of its legs, the others would hold it crooked.
  Inputs given = asked;
  if (count(asked.legs) > kMaxLegs || count(asked.points) > kMaxPoints) {
    given.legs = {};
    given.points = {};
    given.resume_dz = {};
    given.enable = false;
  }
  // ---- 0. Housekeeping ----
  const Real dt = is_finite(in_dt) ? clamp(in_dt, 0.0, kMaxStepSeconds) : 0.0;
  // ---- 0a. Carried legs held clear: from here on the legs are the legs as held ----
  Inputs in = given;
  LawImpl::Legs held_legs;
  {
    bool numbers = true;
    for (const LegReach &leg : given.legs) {
      numbers = numbers && LawImpl::all_finite(leg);
    }
    if (numbers && state.leg_count == count(given.legs) && !given.cold_reset &&
        LawImpl::hold_carried(given, dt, tuning, state, held_legs)) {
      in.legs = held_legs;
    }
  }
  const int num_legs = count(in.legs);
  const bool was_lost = LawImpl::is_lost(state, tuning);
  const Vec2 ref = tuning.level_reference_deg;

  // Other legs than last step's: nothing kept per leg means anything now.
  const bool cold_reset = in.cold_reset || state.leg_count != num_legs;
  state.leg_count = num_legs;
  if (count(state.last_dz) != num_legs) {
    state.last_dz.assign(num_legs, 0.0);
  }
  if (cold_reset) {
    state.prev_base_z.clear();
    state.still_base_z.clear();
    state.sag_cm.clear();
    state.held_cm.assign(num_legs, 0.0);
    state.kept_cm.clear();
    state.held_base_z.clear();
  }
  Real held_most_cm = 0.0;
  for (const Real held_cm : state.held_cm) {
    held_most_cm = max(held_most_cm, abs(held_cm));
  }

  // Every number the legs and the points come with, not only the two
  // heights: one that is not a number anywhere would go through the
  // plane fit into the terrain estimate, which keeps it for good.
  bool legs_valid = true;
  for (const LegReach &leg : in.legs) {
    legs_valid = legs_valid && LawImpl::all_finite(leg);
  }
  for (const ClearancePoint &point : in.points) {
    legs_valid = legs_valid && LawImpl::all_finite(point);
  }
  const bool valid = legs_valid && in.attitude_valid && is_finite(in.attitude_deg);

  // The seat: whether its trim runs, and the room it has either way about
  // where the rider has it (a seat described with numbers that are not
  // numbers is no seat).
  const bool seat_runs = in.seat && tuning.seat_covers_transients &&
                         is_finite(in.seat_preference_deg) && is_finite(in.seat_trim_low_deg) &&
                         is_finite(in.seat_trim_high_deg);
  const Real seat_max_deg = max(0.0, tuning.seat_trim_max_deg);
  const Real seat_low_deg =
      seat_runs ? max(-seat_max_deg, min(0.0, in.seat_trim_low_deg)) : -seat_max_deg;
  const Real seat_high_deg =
      seat_runs ? min(seat_max_deg, max(0.0, in.seat_trim_high_deg)) : seat_max_deg;

  // What the last step left, for "is anything moving" further down.
  const Vec2 prev_ground_deg = state.prev_ground_deg;
  const Vec2 prev_seen_deg = state.ground.get();
  const bool seen_before = state.ground.is_seeded();
  // ... and for what the seat is to cover: where the ground as the seat
  // hears it, and the correction, stood.
  const bool had_seat_ground = state.seat_ground.is_seeded();
  const Real seat_ground_before = state.seat_ground.get().x();
  const Real correction_before = state.correction_deg.x();

  // The offsets a hand-back left on the legs, where it says.
  bool resume_dz =
      in.resume && in.resume_has_plane && count(in.resume_dz) == num_legs && num_legs > 0;
  for (int index = 0; resume_dz && index < num_legs; ++index) {
    resume_dz = is_finite(in.resume_dz[index]);
  }

  // ---- 1. Sensing ----
  Vec2 achieved_deg = Vec2{};
  Vec2 sag_deg = Vec2{};
  Vec2 now_sag_deg = Vec2{};
  if (valid) {
    // The correction the joints have really made, not the one asked
    // for: sag, rate limits and travel stops then cancel in G. Made by
    // the legs the robot stands on: who they are is found here as the
    // allocation will find it (the set kept in the state is not
    // touched: that is prepare_legs' to move on).
    // (A plane handed back with the offsets it left: those are what
    // the legs carry now, and who stood before the take-over says
    // nothing of who stands in the pose it left.)
    LawImpl::Legs sensed;
    if (resume_dz) {
      LawImpl::mask_legs(in, tuning, std::span<const bool>(), in.resume_dz, sensed);
    } else {
      LawImpl::mask_legs(in, tuning, state.support, state.last_dz, sensed);
    }
    achieved_deg = measured_correction(sensed);
    // What each joint stands off its BASELINE by with no offset on it:
    // its standing shortfall under the load, read while there are no
    // offsets (so that a leg whose travel is not what its model says,
    // short of its offset by a share of it, is not taken for one that
    // sags) and kept from there. The plane the joints make of that (the
    // correction they read with nothing asked of them) is what a
    // release must not take for ground, and what the underside's
    // clearance is short by.
    {
      const std::span<const Real> told =
          resume_dz ? in.resume_dz : std::span<const Real>(state.last_dz);
      bool no_offsets = true;
      for (const Real dz : told) {
        no_offsets = no_offsets && dz == 0.0;
      }
      const bool seed_sag = count(state.sag_cm) != num_legs;
      if (seed_sag) {
        state.sag_cm.assign(num_legs, 0.0);
      }
      // (Not while the stance moves, nor for as long as the joints are still on
      // their way after it: what they stand off their baselines by is then the
      // time they take, not the load.)
      bool moving = in.stance_changing || count(state.prev_base_z) != num_legs;
      for (int index = 0; index < num_legs && !moving; ++index) {
        moving =
            in.legs[index].has_baseline &&
            abs(in.legs[index].base_z - state.prev_base_z[index]) > kSagStillCmS * dt + kRounding;
      }
      const Real still_before = state.stance_still_seconds;
      state.stance_still_seconds = moving ? 0.0 : still_before + dt;
      if (no_offsets && (seed_sag || state.stance_still_seconds >= kSagStillSeconds)) {
        // (Where they have just come to stand: whole.)
        const Real share = kSagFilterSeconds > 0.0 && still_before >= kSagStillSeconds
                               ? clamp(dt / kSagFilterSeconds, 0.0, 1.0)
                               : 1.0;
        for (int index = 0; index < num_legs; ++index) {
          const LegReach &leg = in.legs[index];
          const Real off = leg.has_baseline ? leg.measured_z - leg.base_z : 0.0;
          state.sag_cm[index] =
              seed_sag ? off : state.sag_cm[index] + (off - state.sag_cm[index]) * share;
        }
      }
      sag_deg = LawImpl::plane_of_heights(sensed, state.sag_cm);
      // ... and what they stand off the plane they are TOLD by now.
      now_sag_deg = achieved_deg - LawImpl::plane_of_heights(sensed, told);
    }
    const Vec2 filtered = state.attitude.tick(in.attitude_deg, dt, tuning.attitude_filter_seconds);
    // The ground as far as it can have turned: by the distance
    // travelled over the standing legs' span, and by what the legs'
    // own baselines turned the stance; and, turning on the spot on a
    // slope, by the slope swinging from pitch into roll in the
    // chassis' own frame. What the attitude did beyond that (a knock,
    // braking, a rock onto a leg set down) is the body's, and neither
    // the terrain estimate nor the loop sees it.
    const Real turn_deg_per_cm = state.ground.tuning.break_deg / standing_span_cm(sensed);
    const Real explained_deg = baseline_turn_deg(sensed, state.prev_base_z);
    const Vec2 seen_deg = state.ground.tick(filtered + achieved_deg, in.speed_cm_s, turn_deg_per_cm,
                                            explained_deg, dt, in.yaw_rate_deg_per_sec);
    // How the stance itself leans on the flat (the plane of the ground
    // it rests on under the legs that stand, where the plant gives one)
    // is KNOWN, and so is what a baseline that moved since the last step
    // turned it by, to the last bit, on the step it moved: the stance's
    // own attitude (the estimate's G) turned by exactly that, the other
    // way. Left to the estimate's low-pass, a linkage jogged under a
    // levelled robot is followed a filter's time behind for as long as
    // the jog runs, the integral makes the lag up, and has it the wrong
    // way round the moment the jog stops or turns back: the base then
    // swings by twice the lag (a simulator's finding, at the turn of a
    // jog at its real rate). So the estimates take that part whole.
    // (While levelling, and not while a drive mode changes the stance:
    // its ramp is waited out, not followed. Nothing on a robot whose
    // stances stand level in its own frame: its lean is none.)
    {
      FixedVector<Vec2, kMaxLegs> xy;
      FixedVector<bool, kMaxLegs> stands;
      LegValues ground_z;
      bool moved = false;
      for (int index = 0; index < count(sensed); ++index) {
        xy.push_back(sensed[index].xy);
        stands.push_back(sensed[index].support);
        ground_z.push_back(sensed[index].stance_ground_z);
        moved = moved ||
                (has(state.prev_base_z, index) && sensed[index].base_z != state.prev_base_z[index]);
      }
      Vec2 lean_deg = Vec2{};
      Real height_cm = 0.0;
      const bool lean =
          contains(stands, true) &&
          fit_plane(xy, ground_z, stands, std::span<const bool>(), lean_deg, height_cm);
      if (dt > 0.0 && lean && state.stance_lean && moved && !in.stance_changing &&
          state.arbiter.get_state() == State::ACTIVE && state.terrain.is_seeded()) {
        const Vec2 turned_deg = lean_deg - state.stance_lean_deg;
        if (!(turned_deg == Vec2{})) {
          state.terrain.seed(state.terrain.get() - turned_deg);
          if (state.seat_ground.is_seeded()) {
            state.seat_ground.seed(state.seat_ground.get() - turned_deg);
          }
        }
      }
      if (dt > 0.0) {
        state.stance_lean_deg = lean_deg;
        state.stance_lean = lean;
      }
    }
    state.terrain.tick(seen_deg - achieved_deg, achieved_deg, dt, tuning.terrain_filter_seconds);
    state.seat_ground.tick(seen_deg, dt, tuning.seat_filter_seconds);
    state.loss_seconds = 0.0;
    state.loss_travel_cm = 0.0;
  } else {
    state.loss_seconds += dt;
    state.loss_travel_cm += is_finite(in.speed_cm_s) ? abs(in.speed_cm_s) * dt : 0.0;
  }
  // The attitude gone for good, and the robot off the ground its correction was
  // for: let go of, as where a drive mode has it released (rule 8).
  const bool lost = LawImpl::is_lost(state, tuning);
  const bool lost_behind = lost && state.loss_travel_cm >= kLostTravelCm;
  if (legs_valid && dt > 0.0) {
    // (Only on a step that takes time: a rebase carried out in the
    // middle of a frame is then part of the next step's move.)
    state.prev_base_z.clear();
    for (const LegReach &leg : in.legs) {
      state.prev_base_z.push_back(leg.base_z);
    }
  }
  // Something is moving the stance under the offsets.
  const bool baselines_moving =
      (legs_valid && LawImpl::baselines_moved(in, state)) || in.stance_changing;

  // How far any leg is off its baseline by what the law asks of it.
  Real offset_most_cm = 0.0;
  for (const Real dz : state.last_dz) {
    offset_most_cm = max(offset_most_cm, abs(dz));
  }

  // ---- 2. The arbiter, and what it asks for ----
  ArbiterInputs ask;
  ask.enable = in.enable;
  ask.mode = in.mode == Mode::ALLOWED && lost_behind ? Mode::RELEASE : in.mode;
  ask.attitude_valid = valid;
  ask.yield = in.yield;
  ask.resume = in.resume;
  ask.resume_has_plane = in.resume_has_plane && is_finite(in.resume_plane_deg);
  ask.cold_reset = cold_reset;
  ask.correction_zero = length(state.correction_deg) < kReleaseDoneDeg &&
                        abs(state.ride_cm) < kReleaseDoneCm &&
                        abs(state.seat_trim.get()) < kReleaseDoneDeg && !state.legs_behind &&
                        held_most_cm < kReleaseDoneCm && offset_most_cm < kReleaseDropCm;
  ask.diverged = state.divergence.has_diverged();
  ask.stance_changing = in.stance_changing;
  const ArbiterStep arbiter = state.arbiter.tick(ask);

  // The wanted attitude was set this step: it starts moving on the next,
  // so that this step's correction is exactly the one already applied.
  bool wanted_set = false;
  bool adopted = false;
  bool cleared = false;
  switch (arbiter.action) {
  case Action::START_FROM_ATTITUDE:
    LawImpl::zero_correction(state, num_legs);
    // What the seat carries as an offset already (a trim taken back
    // out of its command at a hand-back, one a take-over nobody
    // announced left on it) is gone on from: zeroed here it would be
    // stepped off the seat, and ignored it would be added to.
    LawImpl::take_up_seat(state, in);
    LawImpl::cold_resume(state, in, achieved_deg, valid, tuning);
    wanted_set = true;
    break;
  case Action::COLD_RESUME:
    LawImpl::cold_resume(state, in, achieved_deg, valid, tuning);
    wanted_set = true;
    break;
  case Action::ADOPT:
    // A fold came before (on this very step, even), and what was
    // folded stays in the baselines but for this plane.
    state.correction_deg = in.resume_plane_deg;
    state.ride_cm = 0.0;
    state.height_rate_cm_s = 0.0;
    // (The seat: none where the fold's trim stayed in the seat's own
    // command for a taker that commanded the seat; the trim itself
    // where the shell has taken it back out of a command nobody
    // wrote.)
    LawImpl::take_up_seat(state, in);
    LawImpl::cold_resume(state, in, achieved_deg, valid, tuning);
    wanted_set = true;
    adopted = true;
    break;
  case Action::FOLD:
    LawImpl::zero_correction(state, num_legs);
    LawImpl::zero_seat(state);
    // Whoever has taken the legs runs its own pace, and the drive is
    // let go at once: the scale goes on from full, as the drive
    // does, not from where it was (a hand-back a moment later would
    // otherwise ask a drive at full speed for a part of it in one go).
    state.speed_scale.reset();
    break;
  case Action::CLEAR:
    LawImpl::zero_correction(state, num_legs);
    LawImpl::zero_seat(state);
    cleared = true;
    break;
  case Action::BEGIN_RELEASE:
    state.release_seconds = 0.0;
    state.release_open = false;
    state.release_sag = false;
    state.quiet.reset();
    break;
  case Action::FREEZE:
  case Action::NONE:
  default:
    if (valid && was_lost && state.arbiter.has_offsets()) {
      // The attitude is back, on its way out of the correction for want of it: the ground it knows is
      // from before that, and steering for it reads as a divergence.
      LawImpl::cold_resume(state, in, achieved_deg, valid, tuning);
      wanted_set = true;
    }
    break;
  }

  // ---- 3. The state's work ----
  const State now = arbiter.state;
  const bool active = now == State::ACTIVE;
  const bool ramping = now == State::FAULTED && !state.arbiter.is_fault_latched();
  // Closed loop: levelling, or giving the base back by walking the wanted
  // attitude to the ground's. Open loop: the correction ramped straight
  // out (a release's last part, a release with no attitude, a fault).
  const bool closed = active || (now == State::RELEASING && valid && !state.release_open);
  const bool open = (now == State::RELEASING && !closed) || ramping;

  const Vec2 attitude_deg = state.attitude.get();
  const Vec2 ground_deg = state.terrain.get();
  // What the loop steers by: the attitude less what only the body can
  // have done to it. (The attitude itself whenever the gate lets the
  // reading through.)
  const Vec2 loop_attitude_deg =
      valid && state.ground.is_seeded() ? state.ground.get() - achieved_deg : attitude_deg;

  LawImpl::Legs legs;
  int standing = 0;
  if (closed || open || adopted) {
    standing = LawImpl::prepare_legs(in, tuning, state, legs);
  }
  // THE LIMITS AS THE LAW COUNTS THEM, and the underside as it stands.
  //  - The most correction per axis is counted from the STANCE: a robot
  //    whose stance leans on the flat (LegReach::stance_ground_z) spends
  //    that lean of its correction before any ground has turned, so each
  //    axis' limit is the tuning's plus the lean's size about it. (Either
  //    way: against the lean the limit is then twice the lean past the
  //    tuning's, where the legs' travel and the underside stop it first.)
  //  - The underside's clearance is worked out from the baselines; the
  //    joints stand off those under the load, and the ground lies under
  //    the points where the JOINTS put it: each point's underside is
  //    taken lower by the plane through what the standing legs' joints
  //    stand off their commands by.
  Tuning full = tuning;
  full.max_correction_deg =
      Vec2(max(0.0, tuning.max_correction_deg.x()), max(0.0, tuning.max_correction_deg.y()));
  FixedVector<ClearancePoint, kMaxPoints> points;
  points.append(in.points.first(count(in.points)));
  if (legs_valid && count(legs) > 0) {
    FixedVector<Vec2, kMaxLegs> xy;
    FixedVector<bool, kMaxLegs> use;
    FixedVector<bool, kMaxLegs> roll;
    LegValues ground_z;
    bool any_stands = false;
    for (const LegReach &leg : legs) {
      xy.push_back(leg.xy);
      use.push_back(leg.support);
      roll.push_back(leg.roll);
      ground_z.push_back(leg.stance_ground_z);
      any_stands = any_stands || leg.support;
    }
    Vec2 plane_deg = Vec2{};
    Real height_cm = 0.0;
    // (Not while a stance is being changed: baselines on their way to
    // a stance lean by what the ramp has yet to turn the base by, which
    // is the ramp's to take out and not more correction to be had.)
    if (any_stands && !in.stance_changing &&
        fit_plane(xy, ground_z, use, std::span<const bool>(), plane_deg, height_cm)) {
      full.max_correction_deg += Vec2(abs(plane_deg.x()), abs(plane_deg.y()));
    }
    if (any_stands && count(state.sag_cm) == count(legs) &&
        fit_plane(xy, state.sag_cm, use, roll, plane_deg, height_cm)) {
      const PlaneRise rise_of(plane_deg);
      for (ClearancePoint &point : points) {
        point.underside_z -= rise_of(point.xy, true) + height_cm;
      }
    }
  }

  if (adopted && legs_valid) {
    // The offsets the plant has just put on the motors: the adopted
    // plane, allocated with no ride shift and no slew.
    LawImpl::keep_allocation(state, allocate(legs, points, state.correction_deg, full, 0.0, 0.0));
    if (resume_dz) {
      // ... but for a leg the plant could not leave it on exactly:
      // what it did leave is where the next steps start from.
      state.last_dz.clear();
      state.last_dz.append(in.resume_dz.first(num_legs));
    }
  }

  // ---- carried wheels kept off the ground ----
  // From here each leg the stance carries off the ground also says how
  // far the ground under it is taken to lie above where its stance's
  // clearance has it, and its clearance is counted less by that: what the
  // standing legs' joints sag by under the load, the part of a break
  // where the grade steepens that has yet to pass under the robot, and
  // what a carried wheel that bears has shown (Clearance).
  if ((closed || open) && legs_valid && count(legs) > 0) {
    if (state.clear.tuning.sag && count(state.sag_cm) == count(legs)) {
      FixedVector<Vec2, kMaxLegs> xy;
      FixedVector<bool, kMaxLegs> use;
      FixedVector<bool, kMaxLegs> roll;
      for (const LegReach &leg : legs) {
        xy.push_back(leg.xy);
        use.push_back(leg.support);
        roll.push_back(leg.roll);
      }
      Vec2 plane_deg = Vec2{};
      Real height_cm = 0.0;
      if (contains(use, true) && fit_plane(xy, state.sag_cm, use, roll, plane_deg, height_cm)) {
        const PlaneRise rise_of(plane_deg);
        for (int index = 0; index < count(legs); ++index) {
          LegReach &leg = legs[index];
          if (!leg.support) {
            // The chassis sits lower by the plane of the standing
            // legs' sag; the carried wheel hangs where its own
            // joint has it.
            leg.ground_rise_cm += max(0.0, rise_of(leg.xy, true) + height_cm - state.sag_cm[index]);
          }
        }
      }
    }
    LawImpl::clear_pairs(legs, in.stance_pair_half_track_cm, abs(state.correction_deg.y()));
    ClearInputs seen;
    seen.ground_deg = state.ground.get();
    seen.ground_known = dt > 0.0 && valid && !wanted_set && !baselines_moving && seen_before &&
                        state.ground.is_seeded();
    seen.forward_cm_s = in.forward_cm_s;
    seen.forward_known = in.forward_known && is_finite(in.forward_cm_s);
    seen.yaw_rate_deg_per_sec = is_finite(in.yaw_rate_deg_per_sec) ? in.yaw_rate_deg_per_sec : 0.0;
    seen.max_break_deg = state.ground.tuning.break_deg;
    seen.correction_deg = state.correction_deg;
    seen.ride_cm = state.ride_cm;
    seen.stance_moving = baselines_moving;
    seen.body_trust = state.ground.get_trust();
    state.clear.tick(legs, seen, tuning.min_lifted_clearance_cm, dt);
    state.clear.apply(legs);
    if (!active && length(state.correction_deg) < kReleaseDoneDeg) {
      // (Given back: a carried wheel drawn up off the ground is let down before the release is over,
      // not dropped with it.)
      state.clear.reset();
      for (LegReach &leg : legs) {
        leg.ground_rise_cm = 0.0;
      }
    }
  } else if (now != State::HOLDING) {
    state.clear.reset();
  }

  bool quiet = false;
  bool write = cleared;
  // The legs' rate use, as reported: the slew's, with the offsets' own
  // taken in where that is larger.
  Real rate_use = 0.0;
  if (closed) {
    if (active) {
      state.release_open = false;
    }
    if (state.loop_open && dt > 0.0) {
      // Back from an open-loop ramp (a release taken back, or one
      // that lost its attitude and has it again). The loop was not
      // consulted meanwhile: its integral is from before, and would
      // ask again for what was just ramped out. Go on from the
      // correction as it stands, as a resume does.
      LawImpl::start_wanted_from(state, loop_attitude_deg);
      state.loop.start_from(state.correction_deg, LawImpl::base_wanted(state), ground_deg, tuning);
      state.loop_open = false;
      state.saturated = false;
      state.rate_limited = false;
      wanted_set = true;
    }
    // Where the base is wanted, and how much of the rider's wanted pitch
    // the seat is to hold on top of that. A release gives the base back
    // to its stance and the seat back to the rider.
    // (The stance as the joints will stand in it with no offsets on: what
    // they stand off their commands by under the load is not ground,
    // and a walk to the ground's attitude as the joints read it would
    // go past the stance by that and come back.)
    // (Only as far as the joints stand off what they are told NOW the
    // same way: a load that the correction has moved onto other legs
    // leaves them standing otherwise, and then nothing is known.)
    if (!active && !state.release_sag) {
      const auto agreed = [](Real then, Real since) {
        return then * since > 0.0 ? sign(then) * min(abs(then), abs(since)) : 0.0;
      };
      state.release_sag_deg =
          Vec2(agreed(sag_deg.x(), now_sag_deg.x()), agreed(sag_deg.y(), now_sag_deg.y()));
      state.release_sag = true;
    }
    Vec2 goal_deg = ground_deg - state.release_sag_deg;
    Real share_goal_deg = 0.0;
    // The limits the correction is held inside: the law's own, or less
    // while the robot may not carry as much at the speed it has.
    Tuning eff = full;
    // Where the base would be wanted with only the legs' own limits.
    Vec2 reach_goal_deg = goal_deg;
    // Standing still with nothing left to walk and nothing moving the
    // stance: all that is between here and a rest is the settle time.
    bool about_to_rest = false;
    if (active) {
      // Level where the legs can hold it; and how much they must
      // leave, and why, said steadily (the gap between On and Off).
      // What may be carried at this speed (CarryLimit): the base is left
      // tilted by the rest, as by anything else the legs cannot give,
      // but that is the speed's doing and not being at reach.
      CarryInputs carry_in;
      carry_in.full_deg = full.max_correction_deg;
      carry_in.needed_deg = ground_deg - ref;
      carry_in.speed_cm_s = in.speed_cm_s;
      carry_in.asked_speed_cm_s = in.asked_speed_cm_s;
      carry_in.span_cm = standing_span_cm(legs);
      carry_in.legs_deg_per_sec = Vec2(plane_rate_deg_per_sec(legs, Vec2(1.0, 0.0), tuning),
                                       plane_rate_deg_per_sec(legs, Vec2(0.0, 1.0), tuning));
      bool stands_without_roll = false, roll_reaches = false;
      for (const LegReach &leg : legs) {
        stands_without_roll = stands_without_roll || (leg.support && !leg.roll);
        roll_reaches = roll_reaches || (leg.support && leg.roll);
      }
      carry_in.three_point = stands_without_roll && roll_reaches;
      carry_in.may_rise = state.ground.get_trust() >= 1.0;
      carry_in.carried_deg = state.correction_deg;
      carry_in.ground_roll_deg = ground_deg.y();
      carry_in.ground_roll_known = state.terrain.is_seeded();
      const Vec2 carry_deg = state.carry.tick(carry_in, dt, tuning);
      eff.max_correction_deg = Vec2(min(full.max_correction_deg.x(), carry_deg.x()),
                                    min(full.max_correction_deg.y(), carry_deg.y()));
      state.carry_deg = eff.max_correction_deg;
      const bool lower = eff.max_correction_deg.x() < full.max_correction_deg.x() - kRounding ||
                         eff.max_correction_deg.y() < full.max_correction_deg.y() - kRounding;

      // (At reach is said of the legs' own limits, not of the speed's.)
      const TiltGoal reach = wanted_tilt_goal_with_limit(ground_deg, legs, points, full);
      goal_deg = reach.goal_deg;
      // Held back for the speed: the base is wanted somewhere else
      // than the legs' own limits would have it, by what the speed's
      // limits leave over theirs. That is added whole to where the
      // legs' reach has the base wanted. The tilt policy's bound on
      // how far the base may be left off the reference is a bound on
      // what the LEGS leave (past it the robot is past reach and
      // crawls); a tilt the robot has decided not to carry at its
      // speed is where the base will be, and a wanted attitude held
      // short of it would be an error no leg may close, which the
      // speed cap would slow for and a crawl would not cure.
      Vec2 eased_deg = Vec2{};
      if (lower) {
        Tuning open_eff = eff;
        Tuning open_full = full;
        open_eff.max_tilt_deg = open_full.max_tilt_deg = kUnboundedTiltDeg;
        eased_deg = wanted_tilt_goal_with_limit(ground_deg, legs, points, open_eff).goal_deg -
                    wanted_tilt_goal_with_limit(ground_deg, legs, points, open_full).goal_deg;
      }
      state.eased = lower && length(eased_deg) > kAxisLimitSlackDeg;
      state.eased_deg = state.eased ? eased_deg : Vec2{};
      goal_deg += state.eased_deg;
      state.falls_short = reach.short_deg > (state.falls_short ? kAtReachOffDeg : kAtReachOnDeg);
      state.goal_limit = reach.limit;
      reach_goal_deg = reach.goal_deg;
      if (seat_runs) {
        // The pitch the rider prefers; and what the legs must leave
        // the base tilted by, taken back out at the seat. (What
        // the LEGS' reach leaves: a tilt left in the base because
        // the robot may not carry more correction at the speed it
        // has is not put in the seat, where it would be carried
        // over a crest just the same.)
        share_goal_deg = clamp(in.seat_preference_deg - (reach_goal_deg.x() - ref.x()),
                               seat_low_deg, seat_high_deg);
      }
    }
    const Vec2 share_goal(share_goal_deg, 0.0);
    const Vec2 rider_goal_deg = goal_deg + share_goal;
    if (active) {
      // No rest while something moves the stance under the offsets:
      // nothing would be written, and the base would go with it. Nor
      // while an offset is still on its way to the allocation's (a
      // lifted leg being let down at its own pace): it would be left
      // where the rest found it.
      // (Nor while the seat is still on its way.)
      // (A wheel the stance carries that comes to bear ends a rest by
      // itself where anything can be done for it: the ground found
      // under it moves the goal.)
      const bool may_rest = state.tilt.is_near(rider_goal_deg) &&
                            state.seat_share.is_near(share_goal) && !state.seat_trim.is_behind() &&
                            !baselines_moving && !state.legs_behind;
      quiet = state.quiet.tick(in.speed_cm_s, length(attitude_deg - LawImpl::base_wanted(state)),
                               in.stick, may_rest, dt, tuning);
      about_to_rest = may_rest && !in.stick && abs(in.speed_cm_s) < kQuietSpeedCmS;
    }
    // At rest nothing is written, so the servos simply hold; and a step
    // in which no time passes advances nothing.
    if (!quiet && dt > 0.0) {
      if (!wanted_set) {
        // One deliberate change of the rider's attitude at a time:
        // while a drive mode's stance is being changed under the
        // legs the base rocks onto other wheels by itself, and the
        // walk waits for that to be over (it comes to rest within
        // the policy's acceleration, and goes on from there).
        // (The rider's wanted attitude is what the policy is about;
        // the seat's share of its pitch moves on the same limits,
        // and the base's is the one less the other.)
        // (Nor does a release walk while the ground itself is turning
        // under the robot: a grade break turns the rider already.)
        if (in.stance_changing || (!active && length(state.speed_scale.get_turn_deg_per_sec()) >
                                                  kReleaseWaitTurnDegPerSec)) {
          state.tilt.brake(dt, tuning.tilt_accel_deg_per_sec2);
          state.seat_share.brake(dt, tuning.tilt_accel_deg_per_sec2);
        } else {
          state.tilt.tick(rider_goal_deg, dt, tuning.tilt_rate_deg_per_sec,
                          tuning.tilt_accel_deg_per_sec2);
          state.seat_share.tick(share_goal, dt, tuning.tilt_rate_deg_per_sec,
                                tuning.tilt_accel_deg_per_sec2);
        }
      }
      const Vec2 wanted_now = LawImpl::base_wanted(state);

      // The integral only trims while levelling, on a stance that can
      // be levelled, and not while the legs are already going as fast
      // as they can.
      const bool integrate = active && standing >= kMinSupportForIntegral && !state.rate_limited;
      // (About to rest, the integral trims what a walk or a knock left
      // in it down to a narrower band than the loop's: the rest is
      // then on the wanted attitude, not on the deadband's edge.)
      const Vec2 raw_deg =
          state.loop.tick(loop_attitude_deg, wanted_now, ground_deg, dt, integrate, state.saturated,
                          eff, about_to_rest ? kRestTrimDeadbandDeg : -1.0);

      // The per-axis limit is a limit like the legs' reach: asking to
      // pass it is being at reach. (The loop holds its own integral
      // on an axis that is at its limit.) What the speed holds the
      // correction back by is not: that is said of the law's own
      // limits.
      const Vec2 asked_deg = clamp_axes(raw_deg, eff.max_correction_deg);
      const Vec2 within_deg = clamp_axes(raw_deg, full.max_correction_deg);
      state.axis_limited = abs(raw_deg.x() - within_deg.x()) > kAxisLimitSlackDeg ||
                           abs(raw_deg.y() - within_deg.y()) > kAxisLimitSlackDeg;

      // (A carried leg held clear stands above where the plane has
      // it: the plane coming up to it does not move it, and is not
      // slowed to its rate.)
      LegValues above_cm;
      if (held_most_cm > 0.0) {
        LegValues rigid;
        rigid_offsets(legs, state.correction_deg, rigid);
        for (int index = 0; index < count(legs) && index < count(rigid); ++index) {
          const bool held =
              has(state.held_cm, index) && state.held_cm[index] > 0.0 && has(state.last_dz, index);
          above_cm.push_back(held ? max(0.0, state.last_dz[index] - (rigid[index] - state.ride_cm))
                                  : 0.0);
        }
      }
      const Vec2 slewed_deg = slew_correction(legs, state.correction_deg, asked_deg, dt,
                                              tuning.max_correction_rate_deg_per_sec, tuning,
                                              rate_use, state.rate_limited, above_cm);

      Allocation alloc = allocate(legs, points, slewed_deg, full, state.ride_cm,
                                  max(0.0, tuning.ride_height_rate_cm_per_sec) * dt);
      state.ride_cm = alloc.height_cm;
      state.saturated = alloc.fraction < 1.0;
      state.correction_deg = slewed_deg;
      if (state.saturated) {
        // The base takes the rest. The loop is told what the legs'
        // reach cut from the plane it was moving to, so the
        // integral gives up its own part of that and no more.
        state.correction_deg = alloc.applied_deg;
        state.loop.back_calculate(slewed_deg, alloc.applied_deg, eff);
      }
      bool lifted_behind = false;
      const bool plane_held = LawImpl::limit_leg_steps(
          legs, state.last_dz, alloc.dz, dt, tuning, rate_use, state.height_rate_cm_s,
          lifted_behind, state.clear.tuning.real_moves);
      state.legs_behind = plane_held || lifted_behind;
      state.rate_limited = state.rate_limited || plane_held;
      LawImpl::keep_allocation(state, alloc);
      write = true;

      if (active) {
        // (Against the correction the joints have MADE, not the one
        // asked: a ground that steps is answered on the same step,
        // and would read as the base going with its legs.)
        state.divergence.tick(length(attitude_deg - wanted_now), attitude_deg, achieved_deg,
                              alloc.fraction >= 1.0, dt, tuning);
      } else {
        // What is left of the correction once the wanted attitude
        // is the ground's is the integral's trim, which no ground
        // explains: it is ramped out open loop.
        // (A walk kept waiting by a stance change is not one that
        // cannot get there: the wait does not count.)
        state.release_seconds += in.stance_changing ? 0.0 : dt;
        // ("Reached" as is_near has it: the ground's attitude is an
        // estimate that never stands quite still.)
        if ((state.tilt.is_near(rider_goal_deg) && state.seat_share.is_near(share_goal)) ||
            state.release_seconds > kReleaseMaxSeconds) {
          state.release_open = true;
        }
      }
    }
  } else if (open) {
    // (Legs that do not read as numbers cannot be allocated over: the
    // offsets then hold until they do.)
    if (dt > 0.0 && legs_valid) {
      if (!state.loop_open) {
        // The ramp starts here, from the correction as it stands,
        // at rest.
        state.ramp.reset(state.correction_deg);
        state.loop_open = true;
      }
      // The way out is the tilt policy's: its rate AND its
      // acceleration, as every deliberate change of the rider's
      // attitude. The path is walked by the limiter the wanted
      // attitude uses; the correction follows it within the legs'
      // own limits and no plane rate of its own.
      const Vec2 path_deg =
          state.ramp.tick(Vec2{}, dt, tuning.tilt_rate_deg_per_sec, tuning.tilt_accel_deg_per_sec2);
      state.correction_deg = slew_correction(legs, state.correction_deg, path_deg, dt, 0.0, tuning,
                                             rate_use, state.rate_limited);

      Allocation alloc = allocate(legs, points, state.correction_deg, full, state.ride_cm,
                                  max(0.0, tuning.ride_height_rate_cm_per_sec) * dt);
      state.ride_cm = alloc.height_cm;
      state.saturated = alloc.fraction < 1.0;
      state.axis_limited = false;
      bool lifted_behind = false;
      const bool plane_held = LawImpl::limit_leg_steps(
          legs, state.last_dz, alloc.dz, dt, tuning, rate_use, state.height_rate_cm_s,
          lifted_behind, state.clear.tuning.real_moves);
      state.legs_behind = plane_held || lifted_behind;
      state.rate_limited = state.rate_limited || plane_held;
      LawImpl::keep_allocation(state, alloc);
      write = true;
    }
    if (dt > 0.0) {
      // What the seat holds of the rider's wanted pitch goes back out
      // with the correction, on the same limits.
      state.seat_share.tick(Vec2{}, dt, tuning.tilt_rate_deg_per_sec,
                            tuning.tilt_accel_deg_per_sec2);
    }
    if (valid) {
      // Nothing is being steered to: the error reads zero.
      state.tilt.reset(attitude_deg + Vec2(state.seat_share.get().x(), 0.0));
    }
  }

  if (!active) {
    // Only levelling can be short of what would hold the reference, or
    // be held back for the speed.
    state.falls_short = false;
    state.goal_limit = ReachLimit::NONE;
    state.eased = false;
    state.eased_deg = Vec2{};
    state.carry_deg = full.max_correction_deg;
  }
  const bool has_offsets = state.arbiter.has_offsets();

  // ---- 4. The seat trim ----
  // It holds with the offsets (no attitude; at rest, where nothing is
  // written); elsewhere it runs, or runs out.
  if (now != State::HOLDING && !quiet &&
      (state.attitude.is_seeded() || state.seat_trim.get() != 0.0)) {
    // The cover runs while the loop does (levelling, and a release while
    // it is still walked). It answers where the base's pitch will be,
    // against where it is wanted, when the seat's command lands a
    // command interval from now: the ground as the gate lets it be read
    // (the body's own pitching left out), less the plane the legs'
    // joints have made and what the legs were told to add to it this
    // tick, which they will have done by then. A seat sent after the
    // error as it stands answers again what the legs have just been
    // sent after: and a knock on a robot on the move, which passes the
    // gate as ground and sends the legs after it, would be answered
    // twice over (the dry run's knocks at a crawl and at a walk: a tenth
    // more swing at the rider; with the legs' step taken off, no more
    // than with no seat at all).
    const bool cover = seat_runs && closed && valid && state.seat_ground.is_seeded();
    Real answer_deg = 0.0;
    if (cover) {
      const Real ground_now = state.seat_ground.get().x();
      const Real wanted_pitch = LawImpl::base_wanted(state).x();
      answer_deg = ground_now - achieved_deg.x() - wanted_pitch;
      if (had_seat_ground && !wanted_set && dt > 0.0) {
        // (Against the wanted attitude as it stands: while that is
        // walked the legs are told to follow it, and with their step
        // taken off here the seat has no part in the walk at all. The
        // rider is then a command interval behind their wanted
        // attitude, as the base is behind its own. The ground's step
        // is left out unless asked for: SeatCoverTuning::ground_ahead.)
        answer_deg += state.seat_trim.cover.ground_ahead * (ground_now - seat_ground_before) -
                      (state.correction_deg.x() - correction_before);
      }
    }
    state.seat_trim.tick(has_offsets ? state.seat_share.get().x() : 0.0, answer_deg, cover,
                         seat_low_deg, seat_high_deg, dt, tuning);
  }

  // ---- 5. The speed scale ----
  const Vec2 wanted_deg = LawImpl::base_wanted(state);
  const Real tilt_deg = state.attitude.is_seeded() ? inclination(attitude_deg) : 0.0;
  const Real off_reference_deg = state.attitude.is_seeded() ? inclination(attitude_deg - ref) : 0.0;
  const Real error_deg =
      has_offsets && state.attitude.is_seeded() ? length(attitude_deg - wanted_deg) : 0.0;
  // At reach: the correction that would hold the reference cannot all
  // be given. For as long as that is so, whether the allocation is being
  // cut this tick or the wanted tilt has already taken the rest.
  const bool at_reach = active && (state.falls_short || state.fraction < 1.0 || state.axis_limited);
  // Past it: the legs themselves stopped (the allocation cut, an axis
  // held at its limit) with the base beyond the tilt policy. Not while
  // the wanted tilt is still walking to where a slope a little past the
  // planned reach will leave it: switched on there, the base starts
  // further off than the policy allows and is on its way in.
  // (Off the reference by what the LEGS' reach leaves: a tilt the robot
  // has decided not to carry at its speed is not past reach. Counted in,
  // a cross fall of more than the policy's bound met at a speed at
  // which no roll is carried read as past reach on every tick the
  // allocation was cut for anything at all, and put the drive on the
  // scale's floor.)
  const Real past_reach_deg =
      state.attitude.is_seeded() ? inclination(attitude_deg - ref - state.eased_deg) : 0.0;
  const bool past_reach = active && (state.fraction < 1.0 || state.axis_limited) &&
                          past_reach_deg > tuning.max_tilt_deg;
  if (active || now == State::RELEASING || ramping) {
    // The cap goes by how fast the ground turns under the robot against
    // how fast the legs can turn the correction (SpeedScale). Nothing
    // in it looks at how much reach is left, nor at how steep a steady
    // slope is: standing at a limit, or on a slope, is not a turn.
    SpeedCapInputs cap;
    cap.error_deg = error_deg;
    // A roll the robot has decided not to carry at its speed is not
    // followed: neither a ground that turns in roll under it nor what
    // that leaves between the base and where it is wanted (the wanted
    // attitude walks after the ground within the tilt policy, the base
    // goes with the ground at once) is a reason to slow. The drive
    // would be held back for a turn no leg is answering. (By the share
    // of the roll limit that is left, while that roll is out or on its
    // way out.)
    const Real roll_share = active && state.carry.is_roll_out() && full.max_correction_deg.y() > 0.0
                                ? clamp(state.carry_deg.y() / full.max_correction_deg.y(), 0.0, 1.0)
                                : 1.0;
    if (roll_share < 1.0 && has_offsets && state.attitude.is_seeded()) {
      const Vec2 off = attitude_deg - wanted_deg;
      cap.error_deg = length(Vec2(off.x(), off.y() * roll_share));
    }
    // (Not for legs that cannot be read once nobody asks for levelling: their correction stays where
    // it is until they can be, and the drive is not held back for as long.)
    cap.past_reach =
        past_reach || (lost && (legs_valid || (in.enable && in.mode == Mode::ALLOWED)));
    // A wheel the stance carries is on the ground: as slow as there is,
    // while the legs give its clearance back.
    cap.carried_bears = active && state.clear.is_bearing();
    cap.speed_cm_s = in.speed_cm_s;
    cap.asked_speed_cm_s = in.asked_speed_cm_s;
    cap.yaw_rate_deg_per_sec = in.yaw_rate_deg_per_sec;
    if (state.terrain.is_seeded() && legs_valid) {
      cap.slope_deg = inclination(ground_deg);
      cap.span_cm = standing_span_cm(legs);
      // Not the ground's doing: an estimate just seeded afresh, and
      // one that a stance being changed is turning.
      cap.ground_rate_known = dt > 0.0 && valid && !wanted_set && !baselines_moving;
      if (cap.ground_rate_known) {
        cap.ground_rate_deg_per_sec = (ground_deg - prev_ground_deg) / dt;
      }
      // ... and where a break shows first: the ground as the gate
      // lets it be read, before the estimate's own low-pass.
      // (No break turns the ground faster than the sharpest the gate
      // follows whole: what reads as more is not ground.)
      cap.max_turn_deg_per_cm =
          cap.span_cm > 0.0 ? max(0.0, state.ground.tuning.break_deg) / cap.span_cm : 0.0;
      cap.seen_rate_known = cap.ground_rate_known && seen_before && state.ground.is_seeded();
      if (cap.seen_rate_known) {
        cap.seen_rate_deg_per_sec = (state.ground.get() - prev_seen_deg) / dt;
      }
      // (The ground's turning in roll: as the error above.)
      cap.ground_rate_deg_per_sec[1] *= roll_share;
      cap.seen_rate_deg_per_sec[1] *= roll_share;
      // What the legs can turn the correction at: the lesser of the
      // way the slope would be taken out and the way the ground is
      // turning now, where there is either.
      const Real along[2] = {plane_rate_deg_per_sec(legs, ground_deg, tuning),
                             plane_rate_deg_per_sec(legs, cap.ground_rate_deg_per_sec, tuning)};
      cap.legs_deg_per_sec =
          along[0] > 0.0 && along[1] > 0.0 ? min(along[0], along[1]) : max(along[0], along[1]);
    }
    // A three-point robot still carrying roll is kept to the speed
    // that roll allows.
    cap.hold_speed_cm_s =
        active ? state.carry.hold_speed_cm_s(state.correction_deg.y(), full.max_correction_deg.y())
               : 0.0;
    state.speed_scale.tick(cap, dt, tuning);
  } else if (now == State::HOLDING && lost) {
    // (Held for ground nobody sees any more: as slow as there is.)
    SpeedCapInputs cap;
    cap.past_reach = true;
    cap.speed_cm_s = in.speed_cm_s;
    cap.asked_speed_cm_s = in.asked_speed_cm_s;
    cap.yaw_rate_deg_per_sec = in.yaw_rate_deg_per_sec;
    state.speed_scale.tick(cap, dt, tuning);
  } else if (now != State::HOLDING) {
    state.speed_scale.relax(dt, tuning);
  }
  state.prev_ground_deg = ground_deg;

  // ---- 6. Outputs ----
  Outputs out;
  if (has_offsets) {
    // (Over the legs' own baselines: with what each is held clear by.)
    out.dz = state.true_offsets();
  } else {
    out.dz.assign(num_legs, 0.0);
  }
  out.write = write;
  out.claim = state.arbiter.wants_claim();
  out.state = now;
  out.action = arbiter.action;
  out.unexpected = arbiter.unexpected;
  out.open_loop = open;

  out.attitude_deg = attitude_deg;
  out.ground_deg = ground_deg;
  out.wanted_deg = wanted_deg;
  out.applied_deg = state.correction_deg;
  out.ride_cm = state.ride_cm;
  out.seat_trim_deg = state.seat_trim.get();
  out.seat_share_deg = state.seat_share.get().x();
  out.rider_wanted_deg = state.tilt.get();
  out.speed_scale = state.speed_scale.get();

  out.tilt_deg = tilt_deg;
  out.error_deg = error_deg;
  out.fraction = state.fraction;
  out.reach_left = state.reach_left;
  out.min_margin_cm = state.min_margin_cm;
  out.limiting_leg = state.limiting_leg;
  out.limiting_point = state.limiting_point;
  if (at_reach) {
    // What stops it: the allocation's own limit where it is being
    // cut, else what the goal found, else an axis held at its limit,
    // else whatever is nearest.
    out.reach_limit = state.fraction < 1.0 ? state.limit : ReachLimit::NONE;
    if (out.reach_limit == ReachLimit::NONE && state.falls_short) {
      out.reach_limit = state.goal_limit;
    }
    if (out.reach_limit == ReachLimit::NONE && state.axis_limited) {
      out.reach_limit = ReachLimit::AXIS_LIMIT;
    }
    if (out.reach_limit == ReachLimit::NONE) {
      out.reach_limit = state.nearest_limit;
    }
  }
  out.loop_attitude_deg = loop_attitude_deg;
  out.rate_use = rate_use;
  out.rate_limited = state.rate_limited;
  out.quiet = quiet;
  out.carry_deg = state.carry_deg;
  out.eased = state.eased;
  out.sag_deg = sag_deg;
  out.carried_bears = (closed || open) && state.clear.is_bearing();
  out.ahead_deg = (closed || open) ? state.clear.get_ahead_deg() : 0.0;

  switch (now) {
  case State::FAULTED:
    out.status = Status::DIVERGED;
    break;
  case State::HOLDING:
    out.status = LawImpl::is_lost(state, tuning) ? Status::ATTITUDE_LOST : Status::HOLDING;
    break;
  case State::OFF:
    out.status = Status::OFF;
    break;
  case State::YIELDED:
    out.status = Status::YIELDED;
    break;
  case State::SUSPENDED:
    out.status = Status::WAITING;
    break;
  case State::RELEASING:
    out.status = lost_behind ? Status::ATTITUDE_LOST : Status::RELEASING;
    break;
  case State::ACTIVE:
  default:
    if (off_reference_deg > tuning.fault_tilt_deg) {
      out.status = Status::TILT_FAULT;
    } else if (past_reach) {
      out.status = Status::PAST_REACH;
    } else if (at_reach) {
      out.status = Status::AT_REACH;
    } else {
      out.status = quiet ? Status::SETTLED : Status::LEVELLING;
    }
    break;
  }
  return out;
}
} // namespace rammp::level
