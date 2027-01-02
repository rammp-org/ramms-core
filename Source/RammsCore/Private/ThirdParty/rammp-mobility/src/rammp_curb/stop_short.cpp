#include "rammp_curb/stop_short.hpp"

#include <algorithm>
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
/** The ground a wheel stands on is that from so many samples behind its centre: not the joint its
 *  centre happens to be over. */
constexpr int kWayBehind = 4;
/** Further on than so many samples every other one is taken to be as high as those beside it, where they
 *  are as high as each other to this (cm): what is thinner is seen from nearer. */
constexpr int kWayNear = 30;
constexpr double kWayAlikeCm = 1.0;
/** A rise that does not stay is looked at again this far to either side (cm) ... */
constexpr double kWayBesideCm = 1.0;
/** ... and what has ground as high as that before it to both sides, no further apart than this, is a
 *  joint along the way, which a tyre bridges. */
constexpr double kWayBridgedCm = 5.0;
/** A tyre is looked along at its edges, and between them where they are further apart than this (cm);
 *  lines no further apart than the second are one. */
constexpr double kWayTyreGapCm = 4.0;
constexpr double kWayLinesCm = 2.0;
/** What is in the way of a curb that is known ends this far before its edge (cm): its face need not be
 *  straight, nor its nose sharp. */
constexpr double kWayUntilCm = 8.0;
constexpr int kWayHalvings = 6;
/** No sample: they are counted from behind the wheel's centre, so below 0 too. */
constexpr int kNoSample = std::numeric_limits<int>::min();
constexpr double kNoGround = -1.0e9;
/** Up the face and no higher by this much from one sample to the next, it is on top of the step: what
 *  rises from there is another (cm). */
constexpr double kWayLevelCm = 1.0;
/** Something too high to be a step is looked past where it is no thicker than so many samples; the
 *  ground behind it may be higher or lower by this much of the way there, sloping. */
constexpr int kWayThin = 10;
constexpr double kWayThinSlope = 0.3;
/** An edge that is taken to be straight runs this near to the places it is met at (cm); two of them tell
 *  which way it runs from so far apart to the side on (cm); and it is met at 75 deg off square at the
 *  most. */
constexpr double kWayEdgeCm = 6.0;
constexpr double kWayEdgeApartCm = 15.0;
constexpr double kWayEdgeSlope = 3.73;
/** A wheel that hangs over an edge is on its way back where there is ground under it again within its way
 *  and this (cm). */
constexpr double kWayBackCm = 20.0;
/** No further ahead or behind each other than this, two wheels are abreast (cm). */
constexpr double kWayAbreastCm = 20.0;
/** Nothing is looked for further ahead than this (cm). */
constexpr double kWayFurthestCm = 2000.0;
/** At rest once it has gone slower than this (cm/s) for this long (s), and until it goes faster than
 *  the second. */
constexpr double kStopShortRestCmS = 3.0;
constexpr double kStopShortRestSeconds = 0.1;
constexpr double kStopShortMovesCmS = 10.0;
/** No tick counts for more than this of a stick held or let go (s). */
constexpr double kStopShortTickSeconds = 0.25;

struct WaySample {
  double z = 0.0;
  bool hit = false;
};

/** A way that a part of a tyre takes: from a point on, so far; how far that is ahead of the point that
 *  the way's length is counted from does not matter here. */
struct WayLine {
  Vec2d from = Vec2d{};
  Vec2d along = Vec2d(1.0, 0.0);
  double length = 0.0;
  /** How far the tyre reaches ahead of the point (cm). */
  double tyre = 0.0;
  /** Looked along this closely for so many samples. */
  int near = kWayNear;
  /** The ground under the wheel's centre: where that under this part of its tyre is lower, it hangs over an
   *  edge (none: not known). */
  double stands = kNoGround;
  /** How high the wheel hangs over an edge, moved aside (hung_wheels), and how high the ground that it came
   *  from may be: where it has sagged, higher than that. */
  double foot = kNoGround;
  double rest = kNoGround;
  /** What is higher than this where it begins is over the wheel, not under it: a table. */
  double top = -kNoGround;
};

/** The first step along a line at a time, and the nearest of them all to its tyre. */
class WayLook {
public:
  WayLook(const StepInWayInput &in, const std::function<bool(const Vec2d &, double &)> &surface_at)
      : in_(in)
      , surface_at_(surface_at)
      , least_(max(0.1, static_cast<double>(in.least_cm))) {}

  void along(const WayLine &line);
  /** A wheel that hangs over an edge, moved aside: found, unless that is back over the ground it came
   *  from. False: it is over no edge, but over ground that falls away. */
  bool hung(const WayLine &line);

  StepInWay get() const {
    StepInWay out = out_;
    out.hidden = hidden_ && !out.found;
    return out;
  }

private:
  /** So far along the line (cm), and so far to its side. */
  WaySample look(double ahead, double beside = 0.0) const {
    WaySample s;
    s.hit = surface_at_(line_.from + line_.along * ahead +
                            Vec2d(-line_.along.y(), line_.along.x()) * beside,
                        s.z) &&
            is_finite(s.z);
    return s;
  }
  WaySample at(int k) {
    while (k + kWayBehind >= static_cast<int>(way_.size())) {
      const int n = static_cast<int>(way_.size()) - kWayBehind;
      if (hangs_ || n <= line_.near || n % 2 == 0) {
        way_.push_back(stood(look(kWaySampleCm * n)));
        continue;
      }
      const WaySample before = way_.back(), after = look(kWaySampleCm * (n + 1));
      const bool alike = before.hit && after.hit && abs(after.z - before.z) < kWayAlikeCm;
      way_.push_back(alike ? WaySample{0.5 * (before.z + after.z), true} : look(kWaySampleCm * n));
      way_.push_back(after);
    }
    return way_[k + kWayBehind];
  }
  /** A part of a tyre that hangs over an edge is as high as the tyre stands, until there is ground under
   *  it again: that is no step up from what is below it. */
  WaySample stood(WaySample s) {
    hangs_ = hangs_ && steps(s, line_.stands) && !(s.hit && s.z > line_.stands);
    return hangs_ ? WaySample{line_.stands, true} : s;
  }
  /** Whether the height at s is a step from one of from. */
  bool steps(const WaySample &s, double from) const { return !s.hit || abs(s.z - from) >= least_; }
  /** Whether a sample is in a joint of ground at z. */
  bool bridged(int k, double z) const {
    for (double beside = 0.5; beside < kWayBridgedCm; beside += 0.5) {
      if (!steps(look(kWaySampleCm * k, -beside), z) &&
          !steps(look(kWaySampleCm * k, kWayBridgedCm - beside), z)) {
        return true;
      }
    }
    return false;
  }
  void found(double ahead, double height, bool out_of_view) {
    if (ahead <= line_.length &&
        (!out_.found || ahead - line_.tyre < out_.ahead_cm - out_.tyre_cm)) {
      out_.found = true;
      out_.ahead_cm = static_cast<float>(ahead);
      out_.tyre_cm = static_cast<float>(line_.tyre);
      out_.height_cm = static_cast<float>(height);
      out_.out_of_view = out_of_view;
    }
  }

  const StepInWayInput &in_;
  const std::function<bool(const Vec2d &, double &)> &surface_at_;
  const double least_;
  WayLine line_;
  std::vector<WaySample> way_;
  bool hidden_ = false;
  bool hangs_ = false;
  StepInWay out_;
};

bool WayLook::hung(const WayLine &line) {
  line_ = line;
  for (double ahead = kWaySampleCm; ahead <= line.length + kWayBackCm; ahead += kWaySampleCm) {
    if (const WaySample s = look(ahead); s.hit && s.z > line.foot - least_) {
      // Up over the edge it came from, and no higher: not a slope that comes up to it, nor a curb.
      const WaySample before = look(ahead - 2.0 * kWaySampleCm);
      if ((!before.hit || s.z - before.z >= least_) && s.z < line.rest + least_) {
        return true;
      }
      break;
    }
  }
  const WaySample under = look(0.0);
  // (The edge behind it is a step up from here.)
  StepInWayInput any = in_;
  any.drops_only = false;
  WayLook back(any, surface_at_);
  WayLine way = line;
  way.along = line.along * -1.0;
  way.length = kWayBackCm;
  way.foot = kNoGround;
  back.along(way);
  const StepInWay edge = back.get();
  if (!under.hit || (edge.found && edge.height_cm > 0.0f)) {
    found(0.0, under.hit ? -edge.height_cm : 0.0, !under.hit);
    return true;
  }
  return false;
}

void WayLook::along(const WayLine &line) {
  line_ = line;
  line_.length = min(line.length, kWayFurthestCm);
  way_.clear();
  const WaySample hub = look(0.0);
  hangs_ = line_.stands > kNoGround && !(hub.hit && hub.z > line_.stands - least_);
  const int last = static_cast<int>(line_.length / kWaySampleCm) + 1;
  // The last two samples of the ground it comes over: what does not stay is none of it.
  int ground[2] = {kNoSample, kNoSample};
  auto on_ground = [&](int k) {
    ground[1] = ground[0];
    ground[0] = k;
  };
  int first = -kWayBehind;
  while (first <= last && at(first).hit && at(first).z > line_.top) {
    ++first;
  }
  for (int k = first; k <= last; ++k) {
    if (out_.found && kWaySampleCm * (k - 1) - line_.tyre >= out_.ahead_cm - out_.tyre_cm) {
      return;
    }
    const WaySample there = at(k);
    int from_k = kNoSample;
    for (const int g : ground) {
      if (g != kNoSample && from_k == kNoSample && (g == ground[0] || k - g <= kWayAcross) &&
          steps(there, at(g).z)) {
        from_k = g;
      }
    }
    if (from_k == kNoSample) {
      if (there.hit) {
        on_ground(k);
      }
      continue;
    }
    const WaySample from = at(from_k);
    const double rise = there.z - from.z;
    const bool up = there.hit && rise > 0.0;
    if (up ? bridged(from_k, there.z) : bridged(k, from.z)) {
      if (up) {
        on_ground(k); // up out of a joint
      }
      continue;
    }
    // It stays; or it is there beside itself too: a post, a rail. (A slot it rolls over.)
    bool stays = true;
    for (int m = 1; m <= kWayStays && stays; ++m) {
      const WaySample s = at(k + m);
      stays =
          up ? s.hit && s.z - from.z >= kWayStaysShare * rise : !s.hit || from.z - s.z >= least_;
    }
    if (!stays) {
      bool again = false;
      if (up) {
        for (const double beside : {-kWayBesideCm, kWayBesideCm}) {
          const WaySample s = look(kWaySampleCm * k, beside);
          again = again || (s.hit && s.z - from.z >= least_);
        }
      }
      if (!again) {
        continue;
      }
    }
    if (k <= 0) {
      if (there.hit) {
        // Behind the wheel's centre: it stands on what comes after, and what was before that is past.
        ground[0] = k;
        ground[1] = kNoSample;
      }
      continue;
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
      if (s.hit &&
          (!seen || (stays && (s.z - from.z) * height > 0.0 && abs(s.z - from.z) > abs(height)))) {
        height = s.z - from.z;
        seen = true;
      }
    }
    if (height > in_.most_rise_cm || (up && in_.drops_only)) {
      // A wall, and nothing behind it is in the way before it is. A post, a leg, a rail along an edge:
      // the ground behind it may be a step from that before it. (So may that behind a lip or a board,
      // and where no rise is looked for, a curb ends the way as a wall does.)
      const double most = height > in_.most_rise_cm ? in_.most_rise_cm : 0.5 * height;
      auto wall = [&](int n) { return at(n).hit && at(n).z - from.z > most; };
      int past = k;
      while (!wall(past)) {
        ++past; // (up its face: it is so high within kWayStays)
      }
      while (past <= k + kWayThin && wall(past)) {
        ++past;
      }
      if (past > k + kWayThin) {
        hidden_ = hidden_ || (height > in_.most_rise_cm && kWaySampleCm * (k - 1) <= line_.length);
        return;
      }
      // (Down its far side, bevelled or round, to the ground behind it.)
      while (in_.drops_only && at(past).hit && at(past + 1).hit && at(past).z > from.z &&
             at(past).z - at(past + 1).z >= 0.5 * kWayLevelCm) {
        ++past;
      }
      const WaySample behind = at(past), on = at(past + 1);
      const double slopes = least_ + kWayThinSlope * kWaySampleCm * (past - from_k);
      auto other = [&](const WaySample &s) { return !s.hit || abs(s.z - from.z) >= slopes; };
      if (other(behind) && other(on)) {
        if (in_.drops_only && behind.hit && behind.z > from.z) {
          return;
        }
        found(kWaySampleCm * (past - 1), behind.hit ? behind.z - from.z : 0.0, !behind.hit);
        return;
      }
      k = past;
      ground[1] = kNoSample;
      ground[0] = behind.hit ? past : kNoSample;
      continue;
    }
    // Where: between the last sample on the ground before it and the first on the step.
    double lo = kWaySampleCm * (k - 1), hi = kWaySampleCm * k;
    for (int i = 0; i < kWayHalvings; ++i) {
      const double mid = 0.5 * (lo + hi);
      (steps(look(mid), from.z) ? hi : lo) = mid;
    }
    found(hi, height, !seen);
    return;
  }
}
/** A line along a tyre: how far to the robot's left or right and how far ahead of its origin it begins
 *  (cm), the wheel's radius, and how high the ground is under the wheel's centre. */
struct TyreLine {
  double offset, start, tyre, stands;
};

/** A wheel over an edge: how high it hangs (its tyre's lowest point; kNoGround: over none), and how high the
 *  ground it came from may be. */
struct HungWheel {
  double foot = kNoGround, rest = kNoGround;
};

/** Which wheels hang where there is no ground as high as their tyre's lowest point under their centre, and
 *  lower ground than under another wheel: over an edge, it may be. (Not one that is carried above the
 *  ground that the others stand on.) The ground they came from is as high as that under the wheel abreast
 *  of them, or they have not sagged. */
std::vector<HungWheel> hung_wheels(const StepInWayInput &in, const Vec2d &h,
                                   const std::function<bool(const Vec2d &, double &)> &surface_at) {
  const double least = max(0.1, static_cast<double>(in.least_cm));
  std::vector<double> ground(in.wheels.size(), kNoGround);
  std::vector<HungWheel> out(in.wheels.size());
  double highest = kNoGround;
  for (std::size_t i = 0; i < in.wheels.size(); ++i) {
    const TerrainWheel &w = in.wheels[i];
    double z = 0.0;
    // (A table over it is no ground.)
    if (surface_at(xy(w.centre), z) && is_finite(z) && !(z > w.centre.z() + w.radius_cm)) {
      ground[i] = z;
      highest = max(highest, z);
    }
  }
  for (std::size_t i = 0; i < in.wheels.size(); ++i) {
    const TerrainWheel &w = in.wheels[i];
    const double foot = w.centre.z() - w.radius_cm;
    if (is_finite(foot) && foot < highest + least && ground[i] <= min(foot, highest) - least) {
      out[i].foot = out[i].rest = foot;
      for (std::size_t j = 0; j < in.wheels.size(); ++j) {
        if (abs(dot(xy(in.wheels[j].centre) - xy(w.centre), h)) < kWayAbreastCm) {
          out[i].rest = max(out[i].rest, ground[j]);
        }
      }
    }
  }
  return out;
}

/** The edges of every tyre, and as much between them as leaves nothing wide out; the foremost first. */
std::vector<TyreLine> tyre_lines(const StepInWayInput &in, const Vec2d &h, const Vec2d &side,
                                 const std::function<bool(const Vec2d &, double &)> &surface_at) {
  std::vector<TyreLine> all;
  for (const TerrainWheel &w : in.wheels) {
    const Vec2d d = xy(w.centre) - in.origin;
    const int parts = max(1, static_cast<int>(ceil(w.tyre_width_cm / kWayTyreGapCm - 1e-3)));
    double stands = 0.0;
    if (!surface_at(xy(w.centre), stands) || !is_finite(stands)) {
      stands = kNoGround;
    }
    for (int i = 0; i <= parts; ++i) {
      const TyreLine line{dot(d, side) + w.tyre_width_cm * (static_cast<double>(i) / parts - 0.5),
                          dot(d, h), w.radius_cm, stands};
      if (is_finite(line.offset) && is_finite(line.start) && is_finite(line.tyre)) {
        all.push_back(line);
      }
    }
  }
  std::stable_sort(all.begin(), all.end(),
                   [](const TyreLine &a, const TyreLine &b) { return a.start > b.start; });
  return all;
}
} // namespace

StepInWay step_in_way(const StepInWayInput &in,
                      const std::function<bool(const Vec2d &, double &)> &surface_at) {
  const Vec2d h = unit(in.heading);
  if (!is_finite(h) || nearly_zero(h) || !(in.range_cm > 0.0f)) {
    return {};
  }
  const Vec2d side(-h.y(), h.x());
  const std::vector<TyreLine> all = tyre_lines(in, h, side, surface_at);
  // (As far as the edge of a curb that is known, and no further.)
  const Vec2d normal = unit(in.until_normal);
  const double towards = dot(h, normal);
  WayLook look(in, surface_at);
  for (std::size_t i = 0; i < all.size(); ++i) {
    const TyreLine &line = all[i];
    WayLine way{in.origin + h * line.start + side * line.offset, h, in.range_cm, line.tyre};
    for (std::size_t j = 0; j < i; ++j) {
      if (abs(all[j].offset - line.offset) < kWayLinesCm) {
        way.length = min(way.length, all[j].start - line.start);
        // (Where another wheel is ahead on the same line, as far as that one: it was seen from
        // nearer before.)
        way.near = 0;
      }
    }
    way.stands = line.stands;
    if (towards > 0.05) {
      way.length = min(way.length,
                       (in.until_cm - dot(way.from - in.origin, normal)) / towards - kWayUntilCm);
    }
    if (way.length > 0.0) {
      look.along(way);
    }
  }
  return look.get();
}

double way_over(const StepInWayInput &in,
                const std::function<bool(const Vec2d &, double &)> &surface_at) {
  const Vec2d h = unit(in.heading);
  if (!is_finite(h) || nearly_zero(h) || !(in.range_cm > 0.0f)) {
    return 0.0;
  }
  const Vec2d side(-h.y(), h.x());
  const std::vector<TyreLine> all = tyre_lines(in, h, side, surface_at);
  // Where each line comes to its first step (to the side, ahead); and which of them is the nearest.
  std::vector<Vec2d> met;
  Vec2d nearest;
  double least = 0.0;
  for (const TyreLine &line : all) {
    WayLook look(in, surface_at);
    WayLine way{in.origin + h * line.start + side * line.offset, h, in.range_cm, line.tyre};
    way.stands = line.stands;
    look.along(way);
    if (const StepInWay step = look.get(); step.found) {
      met.push_back(Vec2d(line.offset, line.start + step.ahead_cm));
      if (met.size() == 1 || step.ahead_cm - step.tyre_cm < least) {
        least = step.ahead_cm - step.tyre_cm;
        nearest = met.back();
      }
    }
  }
  if (met.empty()) {
    return 0.0;
  }
  // The edge: the line through the nearest that most of the others are on, square to the way unless
  // more are on another. (Some may have come to a step beyond it, or to one of their own.)
  auto on = [&](double slope) {
    return std::count_if(met.begin(), met.end(), [&](const Vec2d &p) {
      return abs(p.y() - nearest.y() - slope * (p.x() - nearest.x())) < kWayEdgeCm;
    });
  };
  double slope = 0.0;
  auto most = on(slope);
  for (const Vec2d &p : met) {
    const double across = p.x() - nearest.x();
    const double other = abs(across) > kWayEdgeApartCm ? (p.y() - nearest.y()) / across : 0.0;
    if (abs(other) <= kWayEdgeSlope && on(other) > most) {
      most = on(other);
      slope = other;
    }
  }
  double over = 0.0;
  for (const TyreLine &line : all) {
    over = max(over, nearest.y() + slope * (line.offset - nearest.x()) - line.start);
  }
  return over;
}

StepInWay step_beside(const StepInWayInput &in, const Vec2d &pivot, double turn, const Vec2d &slide,
                      const std::function<bool(const Vec2d &, double &)> &surface_at) {
  const Vec2d h = unit(in.heading);
  if (!is_finite(h) || nearly_zero(h) || !(in.range_cm > 0.0f)) {
    return {};
  }
  double furthest = 0.0;
  for (const TerrainWheel &w : in.wheels) {
    furthest = max(furthest, length(xy(w.centre) - pivot));
  }
  WayLook look(in, surface_at);
  const std::vector<HungWheel> hung = hung_wheels(in, h, surface_at);
  for (std::size_t at = 0; at < in.wheels.size(); ++at) {
    const TerrainWheel &w = in.wheels[at];
    const Vec2d arm = xy(w.centre) - pivot;
    WayLine way;
    way.from = xy(w.centre);
    way.along = unit(turn == 0.0 ? slide : Vec2d(-arm.y(), arm.x()) * sign(turn));
    if (!is_finite(way.along) || nearly_zero(way.along)) {
      continue;
    }
    // Its tyre's side comes to it before its centre does, or its front.
    const double on = abs(dot(way.along, h));
    way.tyre = 0.5 * w.tyre_width_cm * sqrt(max(0.0, 1.0 - on * on)) + w.radius_cm * on;
    way.length = way.tyre + in.range_cm * (turn == 0.0 ? 1.0 : length(arm) / max(1.0, furthest));
    way.foot = hung[at].foot;
    way.rest = hung[at].rest;
    way.top = w.centre.z() + w.radius_cm;
    if (way.foot == kNoGround || !look.hung(way)) {
      look.along(way);
    }
  }
  return look.get();
}

double stop_room(double speed_cm_s, double decel_cm_s2, double ease_in_seconds,
                 double run_on_seconds, double short_cm) {
  const double v = max(0.0, speed_cm_s);
  const double room = v * (max(0.0, run_on_seconds) + 0.5 * max(0.0, ease_in_seconds)) +
                      v * v / (2.0 * (decel_cm_s2 > 0.0 ? decel_cm_s2 : 1.0)) + max(0.0, short_cm);
  // (Told no number, it cannot say: as far as anything is looked for.)
  const bool told = is_finite(speed_cm_s) && is_finite(decel_cm_s2) && is_finite(ease_in_seconds) &&
                    is_finite(run_on_seconds) && is_finite(short_cm);
  return told ? room : kWayFurthestCm;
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
  auto number = [](double x) { return is_finite(x) ? x : 0.0; };
  const double dt = max(0.0, number(tick.dt));
  const double forward = number(tick.forward);
  const double release = clamp(static_cast<double>(stick.release_fraction), 0.0, 1.0);
  const bool pushed = forward >= release;
  // (Not told where it is, or which way it looks, it is taken to be where it was.)
  const Vec2d heading = unit(tick.heading);
  const bool known = is_finite(tick.at) && is_finite(heading) && !nearly_zero(heading);
  auto turned_by = [&](const Vec2d &from, double deg) {
    return dot(heading, from) < cos(deg_to_rad(deg));
  };
  if (state_ == StopShortState::OVERRIDDEN) {
    if (known && !placed_) {
      at_ = tick.at;
      heading_ = heading;
      placed_ = true;
    }
    idle_seconds_ = pushed ? 0.0 : idle_seconds_ + dt;
    if (idle_seconds_ > spec.override_lapse_seconds ||
        (known && (turned_by(heading_, spec.turned_deg) ||
                   length(tick.at - at_) > spec.override_reach_cm))) {
      set(StopShortState::CLEAR);
    }
    return state_;
  }

  const bool slow = is_finite(tick.speed_cm_s) && abs(tick.speed_cm_s) < kStopShortRestCmS;
  const bool moves = !is_finite(tick.speed_cm_s) || abs(tick.speed_cm_s) > kStopShortMovesCmS;
  still_seconds_ = slow ? still_seconds_ + dt : 0.0;
  rested_ = still_seconds_ >= kStopShortRestSeconds - 1e-9 || (rested_ && !moves);
  if (known) {
    if (backed_cm_ >= 0.0 && placed_) {
      backed_cm_ = max(0.0, backed_cm_ - dot(tick.at - at_, heading));
    } else if (rested_ || (is_finite(tick.speed_cm_s) && tick.speed_cm_s < -kStopShortRestCmS)) {
      backed_cm_ = 0.0; // from where it comes to rest, or goes back without
    }
    at_ = tick.at;
    placed_ = true;
    if (backed_cm_ > spec.leave_cm) {
      set(StopShortState::CLEAR);
      return state_;
    }
  }

  // A push of the stick: from its first tick until it has been let go for let_go_seconds.
  out_seconds_ = pushed ? 0.0 : out_seconds_ + min(dt, kStopShortTickSeconds);
  // (Pulled back it is not let go: pushed forward straight from there, it is another try.)
  if (!pushed) {
    middle_seconds_ = forward <= -release ? 0.0 : middle_seconds_ + min(dt, kStopShortTickSeconds);
  }
  if (pushing_) {
    pushing_ = pushed || out_seconds_ < spec.let_go_seconds - 1e-9;
  } else if (pushed) {
    pushing_ = true;
    counts_ = rested_ && middle_seconds_ >= spec.let_go_seconds - 1e-9 &&
              (!known || !aimed_ ||
               (!turned_by(aimed_heading_, spec.aimed_deg) &&
                length(tick.at - aimed_at_) <= spec.aimed_cm));
  }
  if (known && (pushed || backed_cm_ < 0.0)) {
    aimed_ = true;
    aimed_at_ = tick.at;
    aimed_heading_ = heading;
  }
  const StickIntent intent = gate_.step(stick, forward, number(tick.turn), number(tick.strafe), dt);
  if (!pushing_ || !counts_ || !rested_ || intent != StickIntent::FORWARD) {
    // (Nor is a push that the stick was pulled back in, for longer than a hand wavers, that word any more.)
    counts_ = counts_ && !(forward <= -release && intent != StickIntent::FORWARD);
    held_seconds_ = 0.0;
    return state_;
  }
  // (The gate bears with a stick that wavers: that is no end of the push, but no part of it either.)
  const double turn = number(tick.turn), strafe = number(tick.strafe);
  if (!pushed || rad_to_deg(atan2(sqrt(turn * turn + strafe * strafe), forward)) >
                     clamp(static_cast<double>(stick.forward_sector_deg), 0.0, 89.0) + 1e-9) {
    return state_;
  }
  held_seconds_ += min(dt, kStopShortTickSeconds);
  if (held_seconds_ >= spec.override_hold_seconds - 1e-9) {
    drive_on();
  }
  return state_;
}
} // namespace rammp::curb
