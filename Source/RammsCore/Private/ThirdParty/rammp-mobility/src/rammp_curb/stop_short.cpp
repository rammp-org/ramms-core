#include "rammp_curb/stop_short.hpp"

#include <functional>
#include <limits>
#include <vector>

#include "rammp_math/math.hpp"

namespace rammp::curb {
namespace {
/** Samples of a way, this far apart (cm); a step is over this many of them, and stays for as many
 *  more. */
constexpr double kWaySampleCm = 2.0;
constexpr int kWayAcross = 2;
constexpr int kWayStays = 3;
constexpr double kWayStaysShare = 0.75;
/** A drop or a rise that does not stay is looked at again this far to either side (cm); lines no
 *  further apart than this are one. */
constexpr double kWayBesideCm = 1.0;
constexpr int kWayHalvings = 6;
/** Up the face and no higher by this much from one sample to the next, it is on top of the step: what
 *  rises from there is another (cm). */
constexpr double kWayLevelCm = 1.0;
/** Nothing is looked for further ahead than this (cm). */
constexpr double kWayFurthestCm = 2000.0;
/** Going slower than this it is at rest (cm/s). */
constexpr double kStopShortRestCmS = 3.0;

struct WaySample {
  double z = 0.0;
  bool hit = false;
};
} // namespace

StepInWay step_in_way(const StepInWayInput &in,
                      const std::function<bool(const Vec2d &, double &)> &surface_at) {
  StepInWay out;
  const Vec2d h = unit(in.heading);
  if (nearly_zero(h) || in.wheels.empty() || !(in.range_cm > 0.0f)) {
    return out;
  }
  const Vec2d side(-h.y(), h.x());
  double front = -std::numeric_limits<double>::max(), low = std::numeric_limits<double>::max(),
         high = -std::numeric_limits<double>::max();
  for (const TerrainWheel &w : in.wheels) {
    const Vec2d d = xy(w.centre) - in.origin;
    front = max(front, dot(d, h));
    low = min(low, dot(d, side) - 0.5 * w.tyre_width_cm);
    high = max(high, dot(d, side) + 0.5 * w.tyre_width_cm);
  }
  // The lines looked along: the outermost tyres' outer edges, and each tyre's middle.
  std::vector<double> lines{low, high};
  for (const TerrainWheel &w : in.wheels) {
    const double middle = dot(xy(w.centre) - in.origin, side);
    bool known = false;
    for (const double line : lines) {
      known = known || abs(line - middle) < kWayBesideCm;
    }
    if (!known) {
      lines.push_back(middle);
    }
  }
  const double least = max(0.1, static_cast<double>(in.least_cm));
  const double range = min(static_cast<double>(in.range_cm), kWayFurthestCm);
  auto look = [&](double offset, double ahead) {
    WaySample s;
    s.hit = surface_at(in.origin + h * (front + ahead) + side * offset, s.z);
    return s;
  };
  std::vector<WaySample> way;
  const int last = static_cast<int>(range / kWaySampleCm) + 1;
  // The first step along one line: what it finds nearer than what is known already counts.
  auto along = [&](double offset) {
    way.clear();
    auto at = [&](int k) {
      while (k >= static_cast<int>(way.size())) {
        way.push_back(look(offset, kWaySampleCm * static_cast<double>(way.size())));
      }
      return way[k];
    };
    // Whether the height at s is a step from one of from.
    auto steps = [&](const WaySample &s, double from) {
      return !s.hit || abs(s.z - from) >= least;
    };
    // The last two samples of the ground it comes over: what does not stay is none of it.
    int ground[2] = {kNone, kNone};
    for (int k = 0; k <= last; ++k) {
      if (out.found && kWaySampleCm * (k - 1) >= out.ahead_cm) {
        return;
      }
      const WaySample there = at(k);
      int from_k = kNone;
      for (const int g : ground) {
        if (g != kNone && from_k == kNone && (g == ground[0] || k - g <= kWayAcross) &&
            steps(there, at(g).z)) {
          from_k = g;
        }
      }
      if (from_k == kNone) {
        if (there.hit) {
          ground[1] = ground[0];
          ground[0] = k;
        }
        continue;
      }
      const WaySample from = at(from_k);
      // It stays; or it is there beside itself too: a post, a rail. (A slot it rolls over.)
      const double rise = there.z - from.z;
      bool stays = true;
      for (int m = 1; m <= kWayStays && stays; ++m) {
        const WaySample s = at(k + m);
        stays = there.hit ? s.hit && (s.z - from.z) * rise > 0.0 &&
                                abs(s.z - from.z) >= kWayStaysShare * abs(rise)
                          : !s.hit || from.z - s.z >= least;
      }
      if (!stays) {
        bool again = false;
        if (there.hit && rise > 0.0) {
          for (const double beside : {-kWayBesideCm, kWayBesideCm}) {
            const WaySample s = look(offset + beside, kWaySampleCm * k);
            again = again || (s.hit && s.z - from.z >= least);
          }
        }
        if (!again) {
          continue;
        }
      }
      // How high it is once past its face, what is beyond it in view or not.
      double height = there.hit ? rise : 0.0;
      bool seen = there.hit;
      WaySample before = there;
      for (int m = 1; m <= kWayStays; ++m) {
        const WaySample s = at(k + m);
        if (before.hit && s.hit && abs(s.z - before.z) < kWayLevelCm) {
          break;
        }
        before = s;
        if (s.hit && (!seen || (stays && (s.z - from.z) * height > 0.0 &&
                                abs(s.z - from.z) > abs(height)))) {
          height = s.z - from.z;
          seen = true;
        }
      }
      if (height > in.most_rise_cm) {
        return; // a wall: and nothing behind it is in the way before it is
      }
      // Where: between the last sample on the ground before it and the first on the step.
      double lo = kWaySampleCm * (k - 1), hi = kWaySampleCm * k;
      for (int i = 0; i < kWayHalvings; ++i) {
        const double mid = 0.5 * (lo + hi);
        (steps(look(offset, mid), from.z) ? hi : lo) = mid;
      }
      if (hi <= range && (!out.found || hi < out.ahead_cm)) {
        out.found = true;
        out.ahead_cm = static_cast<float>(hi);
        out.height_cm = static_cast<float>(height);
        out.out_of_view = !seen;
      }
      return;
    }
  };
  for (const double line : lines) {
    along(line);
  }
  if (out.found) {
    for (const double share : {0.25, 0.5, 0.75}) {
      along(low + share * (high - low));
    }
  }
  return out;
}

double stop_room(double speed_cm_s, double decel_cm_s2, double ease_in_seconds,
                 double run_on_seconds, double short_cm) {
  const double v = max(0.0, speed_cm_s);
  return v * (max(0.0, run_on_seconds) + 0.5 * max(0.0, ease_in_seconds)) +
         v * v / (2.0 * (decel_cm_s2 > 0.0 ? decel_cm_s2 : 1.0)) + max(0.0, short_cm);
}

void StopShort::set(StopShortState state) {
  reset();
  state_ = state;
}

void StopShort::stop() {
  if (state_ == StopShortState::CLEAR) {
    set(StopShortState::STOPPED);
  }
}

void StopShort::clear() {
  if (state_ == StopShortState::STOPPED) {
    set(StopShortState::CLEAR);
  }
}

bool StopShort::drive_on() {
  if (state_ != StopShortState::STOPPED) {
    return false;
  }
  set(StopShortState::OVERRIDDEN);
  return true;
}

StopShortState StopShort::step(const StopShortSpec &spec, const StickSpec &stick,
                               const Tick &tick) {
  if (state_ == StopShortState::CLEAR) {
    return state_;
  }
  const double dt = max(0.0, tick.dt);
  const double release = clamp(static_cast<double>(stick.release_fraction), 0.0, 1.0);
  const double engage = clamp(static_cast<double>(stick.engage_fraction), release, 1.0);
  const bool pushed = tick.forward >= release; // (not a number is no push)
  const Vec2d heading = unit(tick.heading);
  rested_ =
      rested_ || (state_ == StopShortState::STOPPED && abs(tick.speed_cm_s) < kStopShortRestCmS);
  if (!placed_) {
    // Where it comes to rest; driven on, where that began.
    at_ = tick.at;
    heading_ = heading;
    placed_ = rested_ || state_ == StopShortState::OVERRIDDEN;
  }
  const double off = length(tick.at - at_);
  const bool turned = dot(heading, heading_) < cos(deg_to_rad(spec.turned_deg));
  if (state_ == StopShortState::OVERRIDDEN) {
    idle_seconds_ = pushed ? 0.0 : idle_seconds_ + dt;
    if (turned || off > spec.override_reach_cm || idle_seconds_ > spec.override_lapse_seconds) {
      set(StopShortState::CLEAR);
    }
    return state_;
  }
  if (turned || off > spec.leave_cm) {
    set(StopShortState::CLEAR);
    return state_;
  }
  if (!pushed) {
    let_go_ = true;
    held_seconds_ = 0.0;
  } else if (let_go_ && rested_ && tick.forward >= engage) {
    held_seconds_ += dt;
    if (held_seconds_ >= spec.override_hold_seconds - 1e-9) {
      drive_on();
    }
  }
  return state_;
}
} // namespace rammp::curb
