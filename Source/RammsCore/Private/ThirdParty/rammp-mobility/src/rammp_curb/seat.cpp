#include "rammp_curb/seat.hpp"

#include <span>

#include "rammp_linkage/five_bar.hpp"
#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_math/math.hpp"

namespace rammp::curb {
namespace {
Vec2d knee_a(const linkage::FiveBarSpec &l, double angle_a) {
  const double theta = l.zero_dir_a + l.angle_sign_a * angle_a;
  return l.pivot_a + Vec2d(l.proximal_length_a * cos(theta), l.proximal_length_a * sin(theta));
}
} // namespace

SeatPose seat_forward(const SeatSpec &seat, Vec2d angles_ab) {
  SeatPose out;
  bool valid = false;
  const Vec2d q = rammp::linkage::compute_endpoint(seat.linkage, angles_ab, valid);
  const Vec2d p = knee_a(seat.linkage, angles_ab.x());
  const Vec2d u = unit((q - p));
  out.valid = valid && !nearly_zero(u);
  out.link_angle = atan2(u.y(), u.x());
  out.pivot = q + u * seat.pivot_beyond_endpoint_cm;
  return out;
}

bool seat_solve(const SeatSpec &seat, Vec2d target, Vec2d hint, Vec2d &out_angles,
                SeatPose *out_pose) {
  // Newton on the forward kinematics from the hint: the pivot is a smooth function of the two motor
  // angles on one assembly branch, and the branch the hint is on is the mechanism's own.
  constexpr double kH = 1e-4;
  Vec2d q = hint;
  SeatPose pose;
  bool converged = false;
  for (int iter = 0; iter < 40; ++iter) {
    pose = seat_forward(seat, q);
    if (!pose.valid) {
      break;
    }
    const Vec2d f = pose.pivot - target;
    if (length(f) < 1e-5) {
      converged = true;
      break;
    }
    const Vec2d fa = seat_forward(seat, q + Vec2d(kH, 0.0)).pivot - pose.pivot;
    const Vec2d fb = seat_forward(seat, q + Vec2d(0.0, kH)).pivot - pose.pivot;
    // J = [Fa Fb] / H; solve J d = -F.
    const double j00 = fa.x() / kH, j10 = fa.y() / kH, j01 = fb.x() / kH, j11 = fb.y() / kH;
    const double det = j00 * j11 - j01 * j10;
    if (abs(det) < 1e-9) {
      break;
    }
    Vec2d d(-(j11 * f.x() - j01 * f.y()) / det, -(-j10 * f.x() + j00 * f.y()) / det);
    // No step over half a radian: a far target is walked to, not jumped
    // at, so the branch is kept.
    const double most = 0.5;
    if (length(d) > most) {
      d *= most / length(d);
    }
    q += d;
  }
  out_angles = q;
  if (out_pose) {
    *out_pose = pose;
  }
  if (!converged || !pose.valid) {
    return false;
  }
  // The endpoint the 5-bar solver would give for this pivot's endpoint:
  // the same angles, and within the knee ranges.
  bool reachable = false;
  const Vec2d endpoint =
      pose.pivot - unit((pose.pivot - knee_a(seat.linkage, q.x()))) * seat.pivot_beyond_endpoint_cm;
  const Vec2d angles = rammp::linkage::solve_ik(seat.linkage, endpoint, reachable);
  if (!reachable) {
    return false;
  }
  return abs(angle_between(angles.x(), q.x())) < 1e-3 &&
         abs(angle_between(angles.y(), q.y())) < 1e-3;
}

double seat_platform_pitch(const SeatSpec &seat, double link_angle, double link_angle0,
                           double tilt_angle) {
  return angle_between(link_angle0, link_angle) +
         (seat.tilt_motor.empty() ? 0.0 : seat.tilt_angle_sign * tilt_angle);
}

double seat_tilt_for(const SeatSpec &seat, double link_angle, double link_angle0,
                     double pitch_rad) {
  const double sign = seat.tilt_angle_sign >= 0.0f ? 1.0 : -1.0;
  return (pitch_rad - angle_between(link_angle0, link_angle)) / sign;
}

double seat_tilt_less_trim(const SeatSpec &seat, double tilt_command, double trim_rad) {
  // As seat_tilt_for turns a pitch into the motor's angle.
  const double sign = seat.tilt_angle_sign >= 0.0f ? 1.0 : -1.0;
  return tilt_command - trim_rad / sign;
}

double seat_pitch_ref_step(double ref_rad, double own_rad, double max_step_rad) {
  const double step = max(0.0, max_step_rad);
  return ref_rad + clamp(own_rad - ref_rad, -step, step);
}

double seat_own_pitch_at_take_over(bool kept, double kept_own_rad,
                                   std::span<const float> kept_commands,
                                   std::span<const float> now_commands, double commanded_rad) {
  if (!kept || count(kept_commands) == 0 || count(kept_commands) != count(now_commands)) {
    return commanded_rad;
  }
  for (int i = 0; i < count(kept_commands); ++i) {
    if (!nearly_equal(kept_commands[i], now_commands[i], 1e-5f)) {
      return commanded_rad;
    }
  }
  return kept_own_rad;
}

Vec2d seat_reach_x(const SeatSpec &seat, double z, Vec2d hint, Vec2d range_a, Vec2d range_b,
                   bool &valid, double step_cm, double span_cm) {
  auto within = [](double v, const Vec2d &r) {
    return r.x() >= r.y() || (v >= r.x() - 1e-3 && v <= r.y() + 1e-3);
  }; // a solve lands within 1e-5 cm: a hair of angle
  auto reaches = [&](double x, Vec2d &in_out_hint) {
    Vec2d angles;
    if (!seat_solve(seat, Vec2d(x, z), in_out_hint, angles) || !within(angles.x(), range_a) ||
        !within(angles.y(), range_b)) {
      return false;
    }
    in_out_hint = angles;
    return true;
  };
  const SeatPose at0 = seat_forward(seat, hint);
  Vec2d h0 = hint;
  valid = at0.valid && reaches(at0.pivot.x(), h0);
  if (!valid) {
    return Vec2d(1.0, 0.0);
  }
  Vec2d out(at0.pivot.x(), at0.pivot.x());
  Vec2d h = h0;
  for (double x = at0.pivot.x() + step_cm; x <= at0.pivot.x() + span_cm && reaches(x, h);
       x += step_cm) {
    out[1] = x;
  }
  h = h0;
  for (double x = at0.pivot.x() - step_cm; x >= at0.pivot.x() - span_cm && reaches(x, h);
       x -= step_cm) {
    out[0] = x;
  }
  return out;
}

} // namespace rammp::curb
