#include "rammp_curb/load_share.hpp"

#include <span>
#include <vector>

#include "rammp_linkage/four_bar.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/small_vector.hpp"

namespace rammp::curb {
bool four_bar_wheel_rate(const linkage::FourBarSpec &spec, double crank_rad,
                         Vec2d &out_cm_per_rad) {
  constexpr double kStep = 0.005;
  const double lo = min(spec.crank_range.x(), spec.crank_range.y());
  const double hi = max(spec.crank_range.x(), spec.crank_range.y());
  const double at = clamp(crank_rad, lo, hi);
  const double back = max(lo, at - kStep);
  const double on = min(hi, at + kStep);
  if (on - back < 1e-6) {
    return false;
  }
  bool back_closes = false, on_closes = false;
  const Vec2d p_back =
      rammp::linkage::compute_wheel_center(spec, static_cast<float>(back), back_closes);
  const Vec2d p_on = rammp::linkage::compute_wheel_center(spec, static_cast<float>(on), on_closes);
  if (back_closes && on_closes) {
    out_cm_per_rad = (p_on - p_back) / (on - back);
    return true;
  }
  // One side alone, from the pose itself.
  bool here = false;
  const Vec2d p_here = rammp::linkage::compute_wheel_center(spec, static_cast<float>(at), here);
  if (here && on_closes && on - at > 1e-6) {
    out_cm_per_rad = (p_on - p_here) / (on - at);
    return true;
  }
  if (here && back_closes && at - back > 1e-6) {
    out_cm_per_rad = (p_here - p_back) / (at - back);
    return true;
  }
  return false;
}

bool press_torque_cap(double jx_cm_per_rad, double jz_cm_per_rad, double force_cap_n,
                      double traction_ratio, double reaction_cm_per_rad, double min_jz_cm_per_rad,
                      double &out_cap_nm, int &out_press_sign) {
  out_cap_nm = 0.0;
  out_press_sign = 0;
  if (!(abs(jz_cm_per_rad) >= max(min_jz_cm_per_rad, 1e-6)) || !(force_cap_n > 0.0)) {
    return false;
  }
  const double f = force_cap_n;
  out_cap_nm = (abs(jz_cm_per_rad) * f + (abs(jx_cm_per_rad) + max(0.0, reaction_cm_per_rad)) *
                                             max(0.0, traction_ratio) * f) /
               100.0;
  // Pressing down pushes the ground with -z: the motor turns against Jz.
  out_press_sign = jz_cm_per_rad < 0.0 ? 1 : -1;
  return true;
}

namespace {
/**
 * The least-squares shares of weight_n among the contacts in active (indices into p), written to
 * Out at those indices. False with the centre of mass off a line of contacts.
 */
bool solve_shares(std::span<const Vec2d> p, const SmallVector<int, 8> &active, const Vec2d &com,
                  double weight_n, std::vector<double> &out) {
  const int n = count(active);
  Vec2d centroid = Vec2d{};
  for (const int i : active) {
    centroid += p[i];
  }
  centroid /= n;
  double suu = 0.0, svv = 0.0, suv = 0.0;
  for (const int i : active) {
    const Vec2d d = p[i] - centroid;
    suu += d.x() * d.x();
    svv += d.y() * d.y();
    suv += d.x() * d.y();
  }
  const Vec2d off = com - centroid;
  const double trace = suu + svv;
  const double det = suu * svv - suv * suv;
  if (trace < 1e-9) {
    // Every contact at one point: it carries the weight if the centre of
    // mass is over it.
    if (length(off) > 1.0) {
      return false;
    }
    for (const int i : active) {
      out[i] = weight_n / n;
    }
    return true;
  }
  if (det > 1e-6 * trace * trace) {
    const double b = weight_n * (svv * off.x() - suv * off.y()) / det;
    const double c = weight_n * (suu * off.y() - suv * off.x()) / det;
    for (const int i : active) {
      const Vec2d d = p[i] - centroid;
      out[i] = weight_n / n + b * d.x() + c * d.y();
    }
    return true;
  }
  // On one line: along its principal axis.
  const double angle = 0.5 * atan2(2.0 * suv, suu - svv);
  const Vec2d axis(cos(angle), sin(angle));
  const double across = abs(off.x() * -axis.y() + off.y() * axis.x());
  if (across > 1.0) {
    return false;
  }
  double sss = 0.0;
  for (const int i : active) {
    const double s = dot(p[i] - centroid, axis);
    sss += s * s;
  }
  const double b = sss > 1e-9 ? weight_n * dot(off, axis) / sss : 0.0;
  for (const int i : active) {
    out[i] = weight_n / n + b * dot(p[i] - centroid, axis);
  }
  return true;
}
} // namespace

bool min_norm_load_shares(std::span<const Vec2d> contacts, const Vec2d &com, double weight_n,
                          std::vector<double> &out_shares) {
  const int n = count(contacts);
  out_shares.assign(n, 0.0);
  if (n < 2 || !(weight_n > 0.0)) {
    return false;
  }
  SmallVector<int, 8> active;
  for (int i = 0; i < n; ++i) {
    active.push_back(i);
  }
  for (int round = 0; round <= n; ++round) {
    if (count(active) < 2 || !solve_shares(contacts, active, com, weight_n, out_shares)) {
      out_shares.assign(n, 0.0);
      return false;
    }
    int worst = kNone;
    double least = -1e-6 * weight_n;
    for (int k = 0; k < count(active); ++k) {
      if (out_shares[active[k]] < least) {
        least = out_shares[active[k]];
        worst = k;
      }
    }
    if (worst == kNone) {
      for (double &share : out_shares) {
        share = max(0.0, share);
      }
      return true;
    }
    out_shares[active[worst]] = 0.0;
    active.erase(worst);
  }
  out_shares.assign(n, 0.0);
  return false;
}

} // namespace rammp::curb
