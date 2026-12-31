#include "rammp_level/allocate.hpp"

namespace rammp::level {
// Named, not anonymous: a project may build these files as one (a unity build),
// where their helpers may well be called the same.
namespace AllocateImpl {
/** Two limits that meet to within this (cm) count as meeting: a plane
 *  that puts a leg exactly on its margin must fit, whatever the last
 *  bit of the arithmetic says. */
constexpr Real kFitSlackCm = kRounding;
/** "No limit" for a ride shift (cm). */
constexpr Real kUnboundedCm = 1.0e30;

/** fit_plane's rank tolerance: a direction is spanned when its spread
 *  is at least this share of the larger one, and this much (cm^2). */
constexpr Real kSpreadRatioMin = 1.0e-6;
constexpr Real kSpreadMinCm2 = 1.0e-9;
/** measured_correction's own, stricter, ratio for the legs that stand:
 *  they must be at least a tenth as wide as they are long (a hundredth
 *  in spread) for the plane across them to be theirs. Narrower, and a
 *  millimetre of sag on one of them would read as degrees. */
constexpr Real kCarrySpreadRatioMin = 1.0e-2;

/** A plane fit as fit_plane makes it, with what measured_correction
 *  needs besides: each point counted by a weight (0 or more; fit_plane's
 *  Use is 1 or 0), the slopes as tangents, and the two principal
 *  directions of the points' spread with whether each is spanned. */
struct PlaneFit {
  /** A point counted (some weight was over 0). */
  bool any = false;
  /** The slopes along x and y' (tangents), and the height at the origin. */
  Vec2 slope = Vec2{};
  Real height_cm = 0.0;
  /** The spread's principal directions (unit vectors in x, y') and
   *  whether the points span each. An unspanned one has no slope. */
  Vec2 major = Vec2(1.0, 0.0);
  Vec2 minor = Vec2(0.0, 1.0);
  bool major_known = false;
  bool minor_known = false;
};

PlaneFit fit(std::span<const Vec2> xy, std::span<const Real> values, std::span<const Real> weights,
             std::span<const bool> roll, Real ratio_min) {
  PlaneFit out;

  const int num = min(count(xy), count(values));
  // (No weights: every point counts whole. Weights shorter than the
  // points leave the points past their end out.)
  const auto weight = [&weights](int index) {
    return count(weights) == 0 ? 1.0 : (has(weights, index) ? max(0.0, weights[index]) : 0.0);
  };
  // A point roll does not reach takes x tan(pitch) only, so it sits at
  // y' = 0 as far as the fit goes.
  const auto across = [&xy, &roll](int index) {
    return (count(roll) == 0 || !has(roll, index) || roll[index]) ? xy[index].y() : 0.0;
  };

  Real count = 0.0;
  Real mean_x = 0.0;
  Real mean_y = 0.0;
  Real mean_value = 0.0;
  for (int index = 0; index < num; ++index) {
    const Real w = weight(index);
    mean_x += w * xy[index].x();
    mean_y += w * across(index);
    mean_value += w * values[index];
    count += w;
  }
  if (!(count > 0.0)) {
    return out;
  }
  out.any = true;
  mean_x /= count;
  mean_y /= count;
  mean_value /= count;

  // About the centroid the height drops out, and what is left is a
  // 2 x 2 problem: Spread * (slope x, slope y) = Moment.
  Real sxx = 0.0;
  Real sxy = 0.0;
  Real syy = 0.0;
  Real sxv = 0.0;
  Real syv = 0.0;
  for (int index = 0; index < num; ++index) {
    const Real w = weight(index);
    const Real dx = xy[index].x() - mean_x;
    const Real dy = across(index) - mean_y;
    const Real dv = values[index] - mean_value;
    sxx += w * dx * dx;
    sxy += w * dx * dy;
    syy += w * dy * dy;
    sxv += w * dx * dv;
    syv += w * dy * dv;
  }

  // The spread's two principal directions. A direction the points do
  // not span carries no information: dividing by its (near) zero spread
  // would turn rounding into slope, so it gets none -- the pseudo-inverse.
  const Real angle = 0.5 * atan2(2.0 * sxy, sxx - syy);
  const Real cos_angle = cos(angle);
  const Real sin_angle = sin(angle);
  const Real spread_major =
      sxx * cos_angle * cos_angle + 2.0 * sxy * cos_angle * sin_angle + syy * sin_angle * sin_angle;
  const Real spread_minor =
      sxx * sin_angle * sin_angle - 2.0 * sxy * cos_angle * sin_angle + syy * cos_angle * cos_angle;
  const Real larger = max(spread_major, spread_minor);
  const auto spanned = [larger, ratio_min](Real spread) {
    return spread >= kSpreadMinCm2 && spread >= ratio_min * larger;
  };

  out.major = Vec2(cos_angle, sin_angle);
  out.minor = Vec2(-sin_angle, cos_angle);
  out.major_known = spanned(spread_major);
  out.minor_known = spanned(spread_minor);
  if (out.major_known) {
    out.slope += out.major * ((sxv * cos_angle + syv * sin_angle) / spread_major);
  }
  if (out.minor_known) {
    out.slope += out.minor * ((-sxv * sin_angle + syv * cos_angle) / spread_minor);
  }
  out.height_cm = mean_value - out.slope.x() * mean_x - out.slope.y() * mean_y;
  return out;
}

Vec2 slope_deg(const Vec2 &slope) {
  return Vec2(rad_to_deg(atan(slope.x())), rad_to_deg(atan(slope.y())));
}

/** The mean rise of the plane over the support legs (over every leg
 *  when none stands; 0 with no legs): what is taken off every leg so
 *  the stance keeps its ride height. */
Real mean_rise(std::span<const LegReach> legs, const PlaneRise &rise_of) {
  Real support_sum = 0.0;
  Real all_sum = 0.0;
  int support_count = 0;
  for (const LegReach &leg : legs) {
    const Real rise = rise_of(leg.xy, leg.roll);
    all_sum += rise;
    if (leg.support) {
      support_sum += rise;
      ++support_count;
    }
  }
  if (support_count > 0) {
    return support_sum / support_count;
  }
  return count(legs) > 0 ? all_sum / count(legs) : 0.0;
}

/** A support leg's limits on its offset (cm), its travel pulled in by
 *  margin_cm. Widened to hold 0: a baseline already inside the margin
 *  may stay where it is, it only may not go further that way. */
Real support_low(const LegReach &leg, Real margin_cm) {
  return min(0.0, leg.min_z + margin_cm - leg.base_z);
}

Real support_high(const LegReach &leg, Real margin_cm) {
  return max(0.0, leg.max_z - margin_cm - leg.base_z);
}

/** The clearance a lifted leg is to keep: the tuning's, or its stance's own
 *  where that is less. */
Real lifted_clearance(const LegReach &leg, Real min_lifted_clearance_cm) {
  return min(min_lifted_clearance_cm, leg.baseline_clearance_cm);
}

/** The most a lifted leg may be asked to rise: its travel, and what of
 *  its stance's clearance it may lose (the constraint set's U_i) -- less
 *  what of its travel it needs, the ground under it higher than that. */
Real lifted_high(const LegReach &leg, Real min_lifted_clearance_cm) {
  return max(0.0, max(0.0, leg.max_z - leg.base_z) + leg.baseline_clearance_cm -
                      max(0.0, leg.ground_rise_cm) -
                      lifted_clearance(leg, min_lifted_clearance_cm));
}

/** How far a lifted leg is drawn up over its plane, for the ground under it
 *  to be left the clearance it is to keep (cm, 0 or more). */
Real lifted_up(const LegReach &leg, Real min_lifted_clearance_cm) {
  return leg.support ? 0.0
                     : max(0.0, max(0.0, leg.ground_rise_cm) +
                                    lifted_clearance(leg, min_lifted_clearance_cm) -
                                    leg.baseline_clearance_cm);
}

/** One search's fixed part: the legs, the points, the whole plane
 *  (after the per-axis clamps) and how far each point's ground may rise. */
struct Problem {
  std::span<const LegReach> legs;
  std::span<const ClearancePoint> points;
  Vec2 full_deg = Vec2{};
  Real margin_cm = 0.0;
  Real min_lifted_clearance_cm = 0.0;
  /** Per point: the most its ground may rise (cm, 0 or more). Empty
   *  with no support leg: there is then no ground to keep clear of. */
  FixedVector<Real, kMaxPoints> point_cap;
};

/** The ride shifts r one share of the plane allows, [Lo, Hi], and
 *  which constraint sets each end. Every constraint is "want <= U"
 *  (r >= a - U, an end of Lo) or "want >= L" (r <= a - L, an end of Hi). */
struct RideSpan {
  Real lo = -kUnboundedCm;
  Real hi = kUnboundedCm;
  int lo_leg = kNone;
  int lo_point = kNone;
  int hi_leg = kNone;
};

Problem make_problem(std::span<const LegReach> legs, std::span<const ClearancePoint> points,
                     const Vec2 &correction_deg, const Tuning &tuning, Real extra_margin_cm) {
  Problem problem;
  problem.legs = legs;
  problem.points = points;
  problem.full_deg = clamp_axes(correction_deg, tuning.max_correction_deg);
  problem.margin_cm = tuning.leg_range_margin_cm + extra_margin_cm;
  problem.min_lifted_clearance_cm = tuning.min_lifted_clearance_cm;

  // The ground under the belly, in the chassis frame: the plane
  // through the standing wheels' bottoms at their baselines. Every
  // leg's roll counts here: this is where the wheels are, not how a
  // correction reaches them.
  FixedVector<Vec2, kMaxLegs> bottom_xy;
  LegValues bottoms;
  FixedVector<bool, kMaxLegs> stands;
  for (const LegReach &leg : legs) {
    bottom_xy.push_back(leg.xy);
    bottoms.push_back(leg.base_z - leg.radius_cm);
    stands.push_back(leg.support);
  }
  Vec2 ground_deg = Vec2{};
  Real ground_height_cm = 0.0;
  if (count(points) > 0 && fit_plane(bottom_xy, bottoms, stands, std::span<const bool>(),
                                     ground_deg, ground_height_cm)) {
    const PlaneRise rise_of(ground_deg);
    for (const ClearancePoint &point : points) {
      const Real ground_z = ground_height_cm + rise_of(point.xy, true);
      problem.point_cap.push_back(max(0.0, point.underside_z - ground_z - point.min_cm));
    }
  }
  return problem;
}

RideSpan span_at(const Problem &problem, Real share) {
  const PlaneRise rise_of(problem.full_deg * share);
  const Real mean = mean_rise(problem.legs, rise_of);

  RideSpan span;
  for (int leg_index = 0; leg_index < count(problem.legs); ++leg_index) {
    const LegReach &leg = problem.legs[leg_index];
    const Real rise = rise_of(leg.xy, leg.roll) - mean;

    Real high = 0.0;
    if (leg.support) {
      high = support_high(leg, problem.margin_cm);
      const Real need_hi = rise - support_low(leg, problem.margin_cm);
      if (need_hi < span.hi) {
        span.hi = need_hi;
        span.hi_leg = leg_index;
      }
    } else {
      // A lifted leg stops at its travel and says nothing, until
      // what it falls short by has used up the clearance its
      // stance gave it. Asked to extend too far it only ends up
      // higher, so it has no lower limit.
      high = lifted_high(leg, problem.min_lifted_clearance_cm);
    }
    const Real need_lo = rise - high;
    if (need_lo > span.lo) {
      span.lo = need_lo;
      span.lo_leg = leg_index;
      span.lo_point = kNone;
    }
  }
  for (int point_index = 0; point_index < count(problem.point_cap); ++point_index) {
    const Real need_lo =
        rise_of(problem.points[point_index].xy, true) - mean - problem.point_cap[point_index];
    if (need_lo > span.lo) {
      span.lo = need_lo;
      span.lo_leg = kNone;
      span.lo_point = point_index;
    }
  }
  return span;
}

/** Whether some r in [window_lo, window_hi] is in the span. */
bool fits(const RideSpan &span, Real window_lo, Real window_hi) {
  return max(span.lo, window_lo) <= min(span.hi, window_hi) + kFitSlackCm;
}

/**
 * The largest share that fits with r in the window. out_unfit_share is
 * the last share the search found not to fit: -1 when the whole plane
 * fits, 0 when not even none of it does (the return is then 0 all the
 * same; only a window that does not hold 0 can do that).
 */
Real largest_share(const Problem &problem, Real window_lo, Real window_hi, Real &out_unfit_share) {
  if (fits(span_at(problem, 1.0), window_lo, window_hi)) {
    out_unfit_share = -1.0;
    return 1.0;
  }
  if (!fits(span_at(problem, 0.0), window_lo, window_hi)) {
    out_unfit_share = 0.0;
    return 0.0;
  }
  Real low = 0.0;
  Real high = 1.0;
  for (int pass = 0; pass < kAllocateBisections; ++pass) {
    const Real mid = 0.5 * (low + high);
    if (fits(span_at(problem, mid), window_lo, window_hi)) {
      low = mid;
    } else {
      high = mid;
    }
  }
  out_unfit_share = high;
  return low;
}

/**
 * What stopped a search: at unfit_share, the last share found not to
 * fit, with the shift that comes nearest to fitting (every limit moves
 * one for one with the shift, so that is midway between the two that
 * clash, kept inside the window), the limit crossed furthest. Both
 * kNone when only the window is at fault.
 */
void limit_at(const Problem &problem, Real unfit_share, Real window_lo, Real window_hi,
              int &out_leg, int &out_point) {
  out_leg = kNone;
  out_point = kNone;
  const RideSpan bad = span_at(problem, unfit_share);
  Real nearest_cm = 0.5 * (bad.lo + bad.hi);
  if (bad.hi >= kUnboundedCm) {
    nearest_cm = bad.lo;
  } else if (bad.lo <= -kUnboundedCm) {
    nearest_cm = bad.hi;
  }
  nearest_cm = clamp(nearest_cm, window_lo, max(window_lo, window_hi));
  const Real over_high = bad.lo - nearest_cm;
  const Real under_low = nearest_cm - bad.hi;
  if (over_high >= under_low && over_high > 0.0) {
    out_leg = bad.lo_leg;
    out_point = bad.lo_point;
  } else if (under_low > 0.0) {
    out_leg = bad.hi_leg;
  }
}

ReachLimit kind_of(std::span<const LegReach> legs, int leg, int point) {
  if (point != kNone) {
    return ReachLimit::UNDERSIDE;
  }
  if (has(legs, leg)) {
    return legs[leg].support ? ReachLimit::LEG_TRAVEL : ReachLimit::LIFTED_CLEARANCE;
  }
  return ReachLimit::NONE;
}
} // namespace AllocateImpl

void support_mask(std::span<LegReach> legs, std::span<const bool> was, const Tuning &tuning) {
  if (count(legs) == 0) {
    return;
  }
  // Each wheel bottom over the flat ground the stance rests on: over a
  // level plane (stance_ground_z 0 on every leg) for a robot whose stance
  // stands level in its own frame, where the lowest bottom is the ground.
  const auto over_ground = [](const LegReach &leg) {
    return leg.base_z - leg.radius_cm - leg.stance_ground_z;
  };
  Real lowest = over_ground(legs[0]);
  for (const LegReach &leg : legs) {
    lowest = min(lowest, over_ground(leg));
  }
  // Two bands, so a leg hovering at the edge of one does not flip in
  // and out of the support set tick by tick.
  const bool memory = count(was) == count(legs);
  const Real stay_cm = max(tuning.support_band_in_cm, tuning.support_band_out_cm);
  for (int leg_index = 0; leg_index < count(legs); ++leg_index) {
    LegReach &leg = legs[leg_index];
    leg.baseline_clearance_cm = max(0.0, over_ground(leg) - lowest);
    const bool stood = memory && was[leg_index];
    leg.support = leg.baseline_clearance_cm <= (stood ? stay_cm : tuning.support_band_in_cm);
    // No memory in this one, so that it never steps; and gone by the
    // inner band, the narrower: a leg drawn up off the ground is in
    // the air from the first of its lift, whatever the set still says.
    const Real carry_cm = min(tuning.support_band_in_cm, stay_cm);
    leg.carry_share = carry_cm > 0.0 ? clamp(1.0 - leg.baseline_clearance_cm / carry_cm, 0.0, 1.0)
                                     : (leg.baseline_clearance_cm <= 0.0 ? 1.0 : 0.0);
  }
}

bool stance_ground(std::span<LegReach> legs, std::span<const Real> pair_half_track_cm,
                   const Vec2 &centre_of_mass_xy) {
  for (LegReach &leg : legs) {
    leg.stance_ground_z = 0.0;
  }
  if (!is_finite(centre_of_mass_xy.x()) || !is_finite(centre_of_mass_xy.y())) {
    return false;
  }
  // Where each wheel meets the ground: one point a leg, or the two
  // wheels of a pair, which are at one height on the chassis.
  struct Contact {
    Vec2 xy;
    Real z;
  };
  FixedVector<Contact, 2 * kMaxLegs> contacts;
  const auto half_track_of = [&pair_half_track_cm](int leg) {
    return has(pair_half_track_cm, leg) && is_finite(pair_half_track_cm[leg])
               ? max(0.0, pair_half_track_cm[leg])
               : 0.0;
  };
  for (int index = 0; index < count(legs); ++index) {
    const LegReach &leg = legs[index];
    const Real half = half_track_of(index);
    const Real z = leg.base_z - leg.radius_cm;
    if (half > 0.0) {
      contacts.push_back({leg.xy - Vec2(0.0, half), z});
      contacts.push_back({leg.xy + Vec2(0.0, half), z});
    } else {
      contacts.push_back({leg.xy, z});
    }
  }
  // The flat ground a rigid robot rests on touches three of them, has
  // none of the others under it, and holds the centre of mass between
  // the three. With this few wheels every three are tried.
  const int num = count(contacts);
  for (int a = 0; a < num; ++a) {
    for (int b = a + 1; b < num; ++b) {
      for (int c = b + 1; c < num; ++c) {
        const Vec2 ab = contacts[b].xy - contacts[a].xy;
        const Vec2 ac = contacts[c].xy - contacts[a].xy;
        const Real cross = ab.x() * ac.y() - ab.y() * ac.x();
        if (!is_finite(cross) || abs(cross) < kStanceGroundMinAreaCm2) {
          continue; // in a line: no plane
        }
        // The plane z = Za + Sx (x - xa) + Sy (y - ya) through the three.
        const Real za = contacts[a].z;
        const Real dab = contacts[b].z - za;
        const Real dac = contacts[c].z - za;
        const Real sx = (dab * ac.y() - dac * ab.y()) / cross;
        const Real sy = (dac * ab.x() - dab * ac.x()) / cross;
        const auto plane_at = [&](const Vec2 &xy) {
          return za + sx * (xy.x() - contacts[a].xy.x()) + sy * (xy.y() - contacts[a].xy.y());
        };
        // The centre of mass between them (on an edge counts).
        const Vec2 ap = centre_of_mass_xy - contacts[a].xy;
        const Real u = (ap.x() * ac.y() - ap.y() * ac.x()) / cross;
        const Real v = (ab.x() * ap.y() - ab.y() * ap.x()) / cross;
        if (!(u >= -kStanceGroundSlack && v >= -kStanceGroundSlack &&
              u + v <= 1.0 + kStanceGroundSlack)) {
          continue;
        }
        bool under = false;
        for (int other = 0; other < num && !under; ++other) {
          under = other != a && other != b && other != c &&
                  !(contacts[other].z >= plane_at(contacts[other].xy) - kStanceGroundSlack);
        }
        if (under) {
          continue;
        }
        for (int index = 0; index < count(legs); ++index) {
          // Under a pair: under whichever of its two wheels the
          // ground is nearer (that one meets it first).
          LegReach &leg = legs[index];
          const Real half = half_track_of(index);
          leg.stance_ground_z = half > 0.0 ? max(plane_at(leg.xy - Vec2(0.0, half)),
                                                 plane_at(leg.xy + Vec2(0.0, half)))
                                           : plane_at(leg.xy);
        }
        return true;
      }
    }
  }
  return false;
}

void discount_late_legs(std::span<LegReach> legs, std::span<const Real> dz, const Tuning &tuning) {
  const Real carry_cm =
      min(tuning.support_band_in_cm, max(tuning.support_band_in_cm, tuning.support_band_out_cm));
  // How far each wheel is above where it is told to be, and the least
  // of that among the legs that carry: what they are all late by (a
  // sag under the load, a stance being lowered) is nobody's lateness.
  LegValues late;
  Real least = 0.0;
  bool any = false;
  for (int leg_index = 0; leg_index < count(legs); ++leg_index) {
    const LegReach &leg = legs[leg_index];
    late.push_back(
        max(0.0, leg.measured_z - (leg.base_z + (has(dz, leg_index) ? dz[leg_index] : 0.0))));
    if (leg.carry_share > 0.0) {
      least = any ? min(least, late[leg_index]) : late[leg_index];
      any = true;
    }
  }
  for (int leg_index = 0; leg_index < count(legs); ++leg_index) {
    LegReach &leg = legs[leg_index];
    const Real late_cm = late[leg_index] - least;
    if (late_cm > 0.0) {
      leg.carry_share =
          carry_cm > 0.0 ? clamp(leg.carry_share - late_cm / carry_cm, 0.0, 1.0) : 0.0;
    }
  }
}

bool fit_plane(std::span<const Vec2> xy, std::span<const Real> values, std::span<const bool> use,
               std::span<const bool> roll, Vec2 &out_deg, Real &out_height_cm) {
  // (A Use shorter than the points leaves the points past its end out.)
  LegValues weights;
  if (count(use) > 0) {
    for (int index = 0; index < count(xy); ++index) {
      weights.push_back(has(use, index) && use[index] ? 1.0 : 0.0);
    }
  }
  const AllocateImpl::PlaneFit fit =
      AllocateImpl::fit(xy, values, weights, roll, AllocateImpl::kSpreadRatioMin);
  out_deg = AllocateImpl::slope_deg(fit.slope);
  out_height_cm = fit.height_cm;
  return fit.any;
}

Vec2 measured_correction(std::span<const LegReach> legs) {
  FixedVector<Vec2, kMaxLegs> xy;
  LegValues moved;
  FixedVector<bool, kMaxLegs> roll;
  LegValues carries;
  for (const LegReach &leg : legs) {
    xy.push_back(leg.xy);
    moved.push_back(leg.measured_z - leg.base_z);
    roll.push_back(leg.roll);
    // (The square: a leg with leverage over the others keeps most of
    // its say in a least-squares plane down to a small weight, and
    // would lose it all in the last of its lift. Squared, it gives
    // it up more evenly on the way.)
    carries.push_back(square(clamp(leg.carry_share, 0.0, 1.0)));
  }
  // The attitude the joints give the base is set by the legs it stands
  // on. A leg carried clear of the ground changes nothing by where it
  // is: one resting on its retract stop, or still on its way, is not
  // part of the plane the base was moved by.
  const AllocateImpl::PlaneFit carried =
      AllocateImpl::fit(xy, moved, carries, roll, AllocateImpl::kCarrySpreadRatioMin);
  Vec2 slope = carried.slope;
  if (!carried.any || !carried.major_known || !carried.minor_known) {
    // Where the standing legs say nothing (none stands; across a line
    // of them), the plane through every leg stands in: what the legs
    // were all told, as far as they have followed it.
    const AllocateImpl::PlaneFit all =
        AllocateImpl::fit(xy, moved, std::span<const Real>(), roll, AllocateImpl::kSpreadRatioMin);
    if (!carried.any) {
      slope = all.slope;
    } else {
      if (!carried.major_known) {
        slope += carried.major * dot(all.slope, carried.major);
      }
      if (!carried.minor_known) {
        slope += carried.minor * dot(all.slope, carried.minor);
      }
    }
  }
  return AllocateImpl::slope_deg(slope);
}

Vec2 baseline_plane_move(std::span<const LegReach> legs, std::span<const Real> prev_base_z) {
  if (count(prev_base_z) != count(legs)) {
    return Vec2{};
  }
  // The plane the joints would be measured to have made had they gone
  // from the old baselines to the new: the same legs, the same weights.
  FixedVector<LegReach, kMaxLegs> moved;
  moved.append(legs.first(count(legs)));
  for (int index = 0; index < count(moved); ++index) {
    moved[index].measured_z = legs[index].base_z;
    moved[index].base_z = prev_base_z[index];
  }
  return measured_correction(moved);
}

Real baseline_turn_deg(std::span<const LegReach> legs, std::span<const Real> prev_base_z) {
  if (count(prev_base_z) != count(legs)) {
    return 0.0;
  }
  const Real carried = length(baseline_plane_move(legs, prev_base_z));
  // ... and through the whole support set, each leg alike: one drawn up
  // inside the support band may be the one the robot now sits on.
  FixedVector<Vec2, kMaxLegs> xy;
  LegValues moved;
  FixedVector<bool, kMaxLegs> stands;
  FixedVector<bool, kMaxLegs> roll;
  for (int index = 0; index < count(legs); ++index) {
    xy.push_back(legs[index].xy);
    moved.push_back(legs[index].base_z - prev_base_z[index]);
    stands.push_back(legs[index].support);
    roll.push_back(legs[index].roll);
  }
  Vec2 deg = Vec2{};
  Real height_cm = 0.0;
  const Real standing = fit_plane(xy, moved, stands, roll, deg, height_cm) ? length(deg) : 0.0;
  return max(carried, standing);
}

Real standing_span_cm(std::span<const LegReach> legs) {
  bool any_stands = false;
  for (const LegReach &leg : legs) {
    any_stands = any_stands || leg.support;
  }
  Vec2 low = Vec2{};
  Vec2 high = Vec2{};
  bool any = false;
  for (const LegReach &leg : legs) {
    if (any_stands && !leg.support) {
      continue;
    }
    low = any ? Vec2(min(low.x(), leg.xy.x()), min(low.y(), leg.xy.y())) : leg.xy;
    high = any ? Vec2(max(high.x(), leg.xy.x()), max(high.y(), leg.xy.y())) : leg.xy;
    any = true;
  }
  const Real along = high.x() - low.x();
  const Real across = high.y() - low.y();
  Real span = 0.0;
  if (along >= kGroundSpanMinCm) {
    span = along;
  }
  if (across >= kGroundSpanMinCm) {
    span = span > 0.0 ? min(span, across) : across;
  }
  return span > 0.0 ? span : kGroundSpanMinCm;
}

void rigid_offsets(std::span<const LegReach> legs, const Vec2 &deg, LegValues &out) {
  const PlaneRise rise_of(deg);
  const Real mean = AllocateImpl::mean_rise(legs, rise_of);
  out.clear();
  for (const LegReach &leg : legs) {
    out.push_back(rise_of(leg.xy, leg.roll) - mean);
  }
}

Real allocate_fraction(std::span<const LegReach> legs, std::span<const ClearancePoint> points,
                       const Vec2 &correction_deg, const Tuning &tuning, Real extra_margin_cm) {
  return allocate_reach(legs, points, correction_deg, tuning, extra_margin_cm).share;
}

LegRoom allocate_reach(std::span<const LegReach> legs, std::span<const ClearancePoint> points,
                       const Vec2 &correction_deg, const Tuning &tuning, Real extra_margin_cm) {
  const AllocateImpl::Problem problem =
      AllocateImpl::make_problem(legs, points, correction_deg, tuning, extra_margin_cm);
  const Real window_lo = -max(0.0, tuning.ride_height_down_cm);
  const Real window_hi = max(0.0, tuning.ride_height_up_cm);
  Real unfit_share = -1.0;
  LegRoom out;
  out.share = AllocateImpl::largest_share(problem, window_lo, window_hi, unfit_share);
  if (unfit_share >= 0.0) {
    int leg = kNone;
    int point = kNone;
    AllocateImpl::limit_at(problem, unfit_share, window_lo, window_hi, leg, point);
    out.limit = AllocateImpl::kind_of(legs, leg, point);
  }
  return out;
}

Allocation allocate(std::span<const LegReach> legs, std::span<const ClearancePoint> points,
                    const Vec2 &correction_deg, const Tuning &tuning, Real prev_ride_cm,
                    Real max_ride_step_cm) {
  const AllocateImpl::Problem problem =
      AllocateImpl::make_problem(legs, points, correction_deg, tuning, 0.0);

  // Where the ride shift may be this tick: inside its allowance, and no
  // further from last tick's than the slew lets it go.
  const Real ride_lo = -max(0.0, tuning.ride_height_down_cm);
  const Real ride_hi = max(0.0, tuning.ride_height_up_cm);
  const Real step_cm = max(0.0, max_ride_step_cm);
  const Real window_lo = max(ride_lo, prev_ride_cm - step_cm);
  const Real window_hi = min(ride_hi, prev_ride_cm + step_cm);

  Allocation out;
  Real unfit_share = -1.0;
  out.fraction = AllocateImpl::largest_share(problem, window_lo, window_hi, unfit_share);
  out.applied_deg = problem.full_deg * out.fraction;

  const AllocateImpl::RideSpan span = AllocateImpl::span_at(problem, out.fraction);
  if (unfit_share == 0.0) {
    // Not even the bare stance fits: the shift is still on its way
    // back from where an earlier plane left it. The rate limit wins;
    // go as far towards what the limits want as it allows.
    const Real wanted_cm = clamp(0.0, span.lo, max(span.lo, span.hi));
    out.height_cm =
        clamp(clamp(wanted_cm, prev_ride_cm - step_cm, prev_ride_cm + step_cm), ride_lo, ride_hi);
  } else {
    // The shift that fits nearest none at all: one no longer needed
    // goes back by itself, at the slew rate.
    const Real fit_lo = max(span.lo, window_lo);
    const Real fit_hi = max(fit_lo, min(span.hi, window_hi));
    out.height_cm = clamp(0.0, fit_lo, fit_hi);
  }

  const PlaneRise rise_of(out.applied_deg);
  const Real mean = AllocateImpl::mean_rise(legs, rise_of);
  for (const LegReach &leg : legs) {
    const Real want_cm = rise_of(leg.xy, leg.roll) - mean - out.height_cm +
                         AllocateImpl::lifted_up(leg, problem.min_lifted_clearance_cm);
    // The last resort, and a lifted leg's quiet stop: never past the
    // travel, never pulled back from where the baseline already is.
    out.dz.push_back(
        clamp(want_cm, min(0.0, leg.min_z - leg.base_z), max(0.0, leg.max_z - leg.base_z)));
  }

  if (unfit_share >= 0.0) {
    AllocateImpl::limit_at(problem, unfit_share, window_lo, window_hi, out.limiting_leg,
                           out.limiting_point);
    out.limit = AllocateImpl::kind_of(legs, out.limiting_leg, out.limiting_point);
  }

  // How near the plane applied is to whatever would stop it: a leg's
  // travel, a lifted wheel's clearance, the underside's, an axis' limit.
  // The first of them on a tie.
  // (The legs' and the underside's limits apart from the axes': the ride
  // height can make room at the first, and never at the second.)
  Real legs_left = 1.0;
  ReachLimit legs_kind = ReachLimit::NONE;
  Real axis_left = 1.0;
  const auto take = [&out, &legs_left, &legs_kind, &axis_left](Real used, Real most, Real room_cm,
                                                               ReachLimit kind) {
    const Real left = most > 0.0 ? clamp(1.0 - used / most, 0.0, 1.0) : 0.0;
    if (kind == ReachLimit::AXIS_LIMIT) {
      axis_left = min(axis_left, left);
    } else if (left < legs_left) {
      legs_left = left;
      legs_kind = kind;
    }
    out.min_margin_cm = min(out.min_margin_cm, max(0.0, room_cm));
  };
  out.min_margin_cm = travel_margin(legs, out.dz);
  for (int leg_index = 0; leg_index < count(legs); ++leg_index) {
    const LegReach &leg = legs[leg_index];
    const Real moved_cm = out.dz[leg_index];
    if (!leg.support || abs(moved_cm) <= kTravelMarginMinMoveCm) {
      continue;
    }
    // Of the travel the wanted tilt is PLANNED with (the soft zone kept
    // back): resting at the end of the planned reach reads 0.
    const Real planned_cm = problem.margin_cm + max(0.0, tuning.soft_zone_cm);
    const Real limit_cm = moved_cm > 0.0 ? AllocateImpl::support_high(leg, planned_cm)
                                         : AllocateImpl::support_low(leg, planned_cm);
    // (The room is travel_margin's, taken above: to the true limit.)
    take(abs(moved_cm), abs(limit_cm), kNoTravelMarginCm, ReachLimit::LEG_TRAVEL);
  }
  for (const LegReach &leg : legs) {
    // What the plane asks of a leg carried off the ground, whatever its
    // travel then lets it do: the part it cannot follow comes off its
    // clearance.
    const Real want_cm = rise_of(leg.xy, leg.roll) - mean - out.height_cm;
    if (leg.support || want_cm <= kTravelMarginMinMoveCm) {
      continue;
    }
    const Real most_cm = AllocateImpl::lifted_high(leg, problem.min_lifted_clearance_cm);
    take(want_cm, most_cm, most_cm - want_cm, ReachLimit::LIFTED_CLEARANCE);
  }
  for (int point_index = 0; point_index < count(problem.point_cap); ++point_index) {
    const Real rise_cm = rise_of(points[point_index].xy, true) - mean - out.height_cm;
    if (rise_cm <= kTravelMarginMinMoveCm) {
      continue;
    }
    take(rise_cm, problem.point_cap[point_index], problem.point_cap[point_index] - rise_cm,
         ReachLimit::UNDERSIDE);
  }
  {
    // An axis' own limit, its room as a height at the standing leg
    // furthest from the standing legs' middle along that axis.
    bool any_stands = false;
    for (const LegReach &leg : legs) {
      any_stands = any_stands || leg.support;
    }
    Vec2 middle = Vec2{};
    int count = 0;
    for (const LegReach &leg : legs) {
      if (!any_stands || leg.support) {
        middle += leg.xy;
        ++count;
      }
    }
    middle = count > 0 ? middle / count : middle;
    Vec2 arm = Vec2{};
    for (const LegReach &leg : legs) {
      if (!any_stands || leg.support) {
        arm[0] = max(arm.x(), abs(leg.xy.x() - middle.x()));
        arm[1] = max(arm.y(), leg.roll ? abs(leg.xy.y() - middle.y()) : 0.0);
      }
    }
    Vec2 most_deg(max(0.0, tuning.max_correction_deg.x()), max(0.0, tuning.max_correction_deg.y()));
    for (int axis = 0; axis < 2; ++axis) {
      const Real used_deg = abs(out.applied_deg[axis]);
      if (used_deg <= kReachMinCorrectionDeg) {
        continue;
      }
      // (Legs with no extent along the axis are moved by none of it:
      // there is then no height to give the room as.)
      const Real room_deg = max(0.0, most_deg[axis] - used_deg);
      const Real room_cm =
          arm[axis] > 0.0 ? arm[axis] * tan(deg_to_rad(room_deg)) : kNoTravelMarginCm;
      take(used_deg, most_deg[axis], room_cm, ReachLimit::AXIS_LIMIT);
    }
  }
  // With a ride-height allowance the shares above are of the limits at
  // the shift in use, and the shift is only ever as large as puts the
  // nearest of them ON its limit: they would read "none left" from the
  // moment the ride height began to help, however much of it was still
  // to come. So the legs' share is also taken along the plane itself:
  // how many times the plane applied would still fit with the shift
  // free (within the planned travel, as the wanted tilt is), and the
  // larger of the two is the reach left.
  if ((ride_hi > 0.0 || ride_lo < 0.0) && legs_left < 1.0 &&
      length(out.applied_deg) > kReachMinCorrectionDeg) {
    const Real further_times = 16.0;
    const Vec2 further_deg = clamp_axes(out.applied_deg * further_times, tuning.max_correction_deg);
    const LegRoom further =
        allocate_reach(legs, points, further_deg, tuning, max(0.0, tuning.soft_zone_cm));
    const Real fits_times = further.share * length(further_deg) / length(out.applied_deg);
    const Real with_ride = fits_times > 1.0 ? 1.0 - 1.0 / fits_times : 0.0;
    if (with_ride > legs_left) {
      legs_left = with_ride;
      legs_kind = further.limit != ReachLimit::NONE ? further.limit : legs_kind;
    }
  }
  // (The first of the list on a tie: the axes' limits come last.)
  out.reach_left = min(legs_left, axis_left);
  out.nearest_limit = out.reach_left >= 1.0
                          ? ReachLimit::NONE
                          : (legs_left <= axis_left ? legs_kind : ReachLimit::AXIS_LIMIT);
  return out;
}

bool plan_adoption(std::span<const LegReach> legs, std::span<const Real> stance_z,
                   std::span<const ClearancePoint> points, const Tuning &tuning, Adoption &out) {
  using Legs = FixedVector<LegReach, kMaxLegs>;
  out = Adoption();
  const int num = count(legs);
  if (num == 0 || count(stance_z) != num) {
    return false;
  }

  // Who stands in the stance the legs are going to: the base's attitude
  // there is theirs, so the plane is fitted over them and no other. (A
  // wheel the stance carries off the ground may be anywhere in the pose.)
  Legs stance;
  stance.append(legs.first(num));
  for (int index = 0; index < num; ++index) {
    stance[index].base_z = stance_z[index];
  }
  support_mask(stance, std::span<const bool>(), tuning);
  FixedVector<Vec2, kMaxLegs> xy;
  LegValues carried;
  FixedVector<bool, kMaxLegs> use;
  FixedVector<bool, kMaxLegs> roll;
  bool any_stands = false;
  for (int index = 0; index < num; ++index) {
    xy.push_back(legs[index].xy);
    carried.push_back(legs[index].base_z - stance_z[index]);
    use.push_back(stance[index].support);
    roll.push_back(legs[index].roll);
    any_stands = any_stands || stance[index].support;
  }
  Vec2 plane_deg = Vec2{};
  Real height_cm = 0.0;
  if (!any_stands || !fit_plane(xy, carried, use, roll, plane_deg, height_cm) ||
      !is_finite(plane_deg.x()) || !is_finite(plane_deg.y())) {
    return false;
  }
  out.fitted_deg = plane_deg;
  plane_deg = clamp_axes(plane_deg, tuning.max_correction_deg);

  // The offsets are the law's own for that plane, on the baselines they
  // leave: which legs stand there (and so the height the offsets are
  // taken about) is found from those baselines, which the offsets set.
  // Who stands does not depend on a height all the legs share, so a
  // round or two settles it; a plane cut at the legs' reach takes more.
  // The first round takes the plane about the legs that stand in the
  // stance, as it will be once the ramp is done: a leg the stance
  // carries off the ground then starts from a baseline that keeps it
  // off the ground, and is not taken for one that limits the plane.
  Legs trial;
  LegValues dz;
  trial.append(legs.first(num));
  const PlaneRise rise_of(plane_deg);
  const Real stance_mean = AllocateImpl::mean_rise(stance, rise_of);
  for (int index = 0; index < num; ++index) {
    dz.push_back(rise_of(legs[index].xy, legs[index].roll) - stance_mean);
  }
  const auto place = [&]() {
    for (int index = 0; index < num; ++index) {
      // Never a baseline past the leg's travel: no joint makes it.
      const LegReach &leg = legs[index];
      trial[index].base_z =
          clamp(leg.base_z - dz[index], min(leg.min_z, leg.max_z), max(leg.min_z, leg.max_z));
    }
  };
  for (int pass = 0; pass < kAdoptPasses; ++pass) {
    place();
    support_mask(trial, std::span<const bool>(), tuning);
    const Allocation alloc = allocate(trial, points, plane_deg, tuning, 0.0, 0.0);
    if (count(alloc.dz) != num) {
      return false;
    }
    if (alloc.fraction < 1.0) {
      plane_deg = alloc.applied_deg;
    }
    dz = alloc.dz;
  }
  place();
  out.plane_deg = plane_deg;
  for (int index = 0; index < num; ++index) {
    out.base_z.push_back(trial[index].base_z);
    out.dz.push_back(legs[index].base_z - trial[index].base_z);
  }
  return true;
}

Real travel_margin(std::span<const LegReach> legs, std::span<const Real> dz) {
  Real least = kNoTravelMarginCm;
  const int num = min(count(legs), count(dz));
  for (int leg_index = 0; leg_index < num; ++leg_index) {
    const LegReach &leg = legs[leg_index];
    const Real moved_cm = dz[leg_index];
    if (!leg.support || abs(moved_cm) <= kTravelMarginMinMoveCm) {
      continue;
    }
    const Real at_z = leg.base_z + moved_cm;
    const Real left_cm = moved_cm > 0.0 ? leg.max_z - at_z : at_z - leg.min_z;
    least = min(least, max(0.0, left_cm));
  }
  return least;
}
} // namespace rammp::level
