#include "rammp_curb/terrain_fit.hpp"

#include <functional>
#include <limits>
#include <span>
#include <string>
#include <vector>

#include "rammp_math/math.hpp"
#include "rammp_math/random.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
namespace {
Vec2d xy(const Vec3d &v) { return Vec2d(v.x(), v.y()); }

double residual(const Plane &plane, const Vec3d &p) { return p.z() - plane.height_at(xy(p)); }

/**
 * Least squares over the points use marks, about their mean. False when they fix no plane: fewer
 * than three, or all on (nearly) one line -- a single scan lane, say.
 */
bool least_squares_plane(std::span<const Vec3d> points, const std::vector<bool> &use, Plane &out) {
  double n = 0.0, cx = 0.0, cy = 0.0, cz = 0.0;
  for (int i = 0; i < count(points); ++i) {
    if (use[i]) {
      n += 1.0;
      cx += points[i].x();
      cy += points[i].y();
      cz += points[i].z();
    }
  }
  if (n < 3.0) {
    return false;
  }
  cx /= n;
  cy /= n;
  cz /= n;
  double sxx = 0.0, sxy = 0.0, syy = 0.0, sxz = 0.0, syz = 0.0;
  for (int i = 0; i < count(points); ++i) {
    if (!use[i]) {
      continue;
    }
    const double dx = points[i].x() - cx;
    const double dy = points[i].y() - cy;
    const double dz = points[i].z() - cz;
    sxx += dx * dx;
    sxy += dx * dy;
    syy += dy * dy;
    sxz += dx * dz;
    syz += dy * dz;
  }
  const double det = sxx * syy - sxy * sxy;
  // The spread across the points' main direction: under a millimetre
  // RMS and they lie on one line, which any plane through it fits.
  const double tr = sxx + syy;
  const double minor = 0.5 * (tr - sqrt(max(0.0, tr * tr - 4.0 * det)));
  if (minor / n < 0.01 || det <= 0.0) {
    return false;
  }
  out = Plane();
  out.origin = Vec3d(cx, cy, cz);
  out.gradient = Vec2d((sxz * syy - syz * sxy) / det, (syz * sxx - sxz * sxy) / det);
  return true;
}

/** The plane through three points; false when they are (nearly) in a line seen from above. */
bool plane_through(const Vec3d &a, const Vec3d &b, const Vec3d &c, Plane &out) {
  const Vec3d u = b - a;
  const Vec3d v = c - a;
  const double det = u.x() * v.y() - v.x() * u.y(); // twice the triangle's area, cm^2
  if (abs(det) < 1.0) {
    return false;
  }
  out = Plane();
  out.origin = a;
  out.gradient =
      Vec2d((u.z() * v.y() - v.z() * u.y()) / det, (u.x() * v.z() - v.x() * u.z()) / det);
  return true;
}

/**
 * The plane most of points lie on: the best (most samples within kPlaneRansacBandCm) of the
 * least-squares plane of them all and of kPlaneRansacIterations random three-point planes, refitted
 * by least squares to the samples within the band of it. Its fit figures count the samples within
 * max_residual_cm; out_off the rest. The random stream is seeded the same every time, so the same
 * samples always give the same plane.
 */
bool robust_plane(std::span<const Vec3d> points, double max_residual_cm, Plane &out, int &out_off) {
  const int n = count(points);
  out_off = n;
  if (n < 3) {
    return false;
  }
  std::vector<bool> use;
  use.assign(n, true);
  std::vector<bool> best;
  int best_count = -1;
  auto consider = [&](const Plane &p) {
    int count = 0;
    for (const Vec3d &v : points) {
      count += abs(residual(p, v)) <= kPlaneRansacBandCm ? 1 : 0;
    }
    if (count > best_count) {
      best_count = count;
      best.resize(n);
      for (int i = 0; i < n; ++i) {
        best[i] = abs(residual(p, points[i])) <= kPlaneRansacBandCm;
      }
    }
  };
  Plane candidate;
  if (least_squares_plane(points, use, candidate)) {
    consider(candidate);
  }
  rammp::Random rng(0x5eed);
  for (int it = 0; it < kPlaneRansacIterations; ++it) {
    const int a = rng.pick(0, n - 1);
    const int b = rng.pick(0, n - 1);
    const int c = rng.pick(0, n - 1);
    if (a != b && b != c && a != c && plane_through(points[a], points[b], points[c], candidate)) {
      consider(candidate);
    }
  }
  Plane plane;
  if (best_count < 3 || !least_squares_plane(points, best, plane)) {
    return false;
  }
  for (int pass = 0; pass < 2; ++pass) {
    for (int i = 0; i < n; ++i) {
      use[i] = abs(residual(plane, points[i])) <= kPlaneRansacBandCm;
    }
    Plane refit;
    if (!least_squares_plane(points, use, refit)) {
      break;
    }
    plane = refit;
  }
  double sum2 = 0.0, worst = 0.0;
  int kept = 0;
  for (const Vec3d &v : points) {
    const double r = abs(residual(plane, v));
    if (r <= max_residual_cm) {
      sum2 += r * r;
      worst = max(worst, r);
      ++kept;
    }
  }
  plane.fit_rms_cm = kept > 0 ? static_cast<float>(sqrt(sum2 / kept)) : 0.0f;
  plane.fit_max_cm = static_cast<float>(worst);
  plane.samples = kept;
  out_off = n - kept;
  out = plane;
  return kept >= 3;
}

/** A fitted surface within the plane limits, or why not. */
bool check_plane(const char *what, const Plane &plane, int off, const TerrainFitInput &in,
                 std::string &out_why) {
  const int n = plane.samples + off;
  if (n > 0 &&
      static_cast<float>(plane.samples) < kMinPlaneInlierFraction * static_cast<float>(n)) {
    out_why = text("the %s surface is not a plane: %d of its %d samples lie more than %.1f cm "
                   "(MaxPlaneResidualCm) off the best fit",
                   what, off, n, in.max_plane_residual_cm);
    return false;
  }
  if (plane.fit_rms_cm > in.max_plane_rms_cm) {
    out_why = text("the %s surface is not a plane: its samples lie %.2f cm RMS off the best fit, "
                   "more than MaxPlaneRmsCm %.2f",
                   what, plane.fit_rms_cm, in.max_plane_rms_cm);
    return false;
  }
  return true;
}

/** The surface function, counted. */
struct Tracer {
  const std::function<bool(const Vec2d &, double &)> &fn;
  int count = 0;

  bool operator()(const Vec2d &p, double &z) {
    ++count;
    return fn(p, z);
  }
};

/**
 * The scan's frame: lanes run along Heading at an offset towards Side
 * (+Y), positions along a lane measured from Origin.
 */
struct Frame {
  Vec2d origin;
  Vec2d heading;
  Vec2d side;

  Vec2d at(double offset, double t) const { return origin + heading * t + side * offset; }
};

/** One scan lane: its samples and what was found along it. */
struct Lane {
  double offset = 0.0;
  std::vector<double> t;
  std::vector<double> z;
  std::vector<bool> hit;
  /**
   * The first sample at or past the rearmost wheel: edges are looked
   * for from here; the ones behind only help fit the near plane.
   */
  int scan_from = 0;

  /**
   * The first edge: between samples Before and After, placed at edge_t; a drop out of view when
   * drop. Jump is the height change against the near plane.
   */
  bool edge = false;
  bool drop = false;
  int before = kNone;
  int after = kNone;
  double edge_t = 0.0;
  double jump = 0.0;

  bool used = false;

  /** The far side: to a second edge at end_t (second), else seen to end_t. */
  bool second = false;
  double end_t = 0.0;
};

/**
 * Whether all of a lane is seen, and no two of its samples next to one another are more than most
 * (cm) apart in height: with that a step less what the steepest ground accepted rises between them,
 * there is no edge on it (scan_first_edge), however it rolls.
 */
bool is_plain(const Lane &lane, double most) {
  const int last = count(lane.t) - 1;
  for (int k = 0; k <= last; ++k) {
    if (!lane.hit[k] || (k > 0 && !(abs(lane.z[k] - lane.z[k - 1]) <= most))) {
      return false;
    }
  }
  return last >= 1;
}

/**
 * Samples k+1 .. K+kEdgePersistSamples missing too (as far as the scan goes): the surface falls out
 * of view at k, rather than one trace missing.
 */
bool missing_persists(const Lane &l, int k) {
  for (int m = 1; m <= kEdgePersistSamples; ++m) {
    const int idx = k + m;
    if (idx >= count(l.t) || l.hit[idx]) {
      return false; // (too near the end of the scan to tell)
    }
  }
  return true;
}

/**
 * A jump of jump at sample k, against a reference that read ref_r before it, that persists: the
 * next kEdgePersistSamples samples keep its sign and kEdgePersistFraction of its size against the
 * reference (dev gives a sample's deviation). Missing samples continue a drop. Too near the end of
 * the scan to tell is not an edge.
 */
template <typename DevFn>
bool jump_persists(const Lane &l, int k, double ref_r, double jump, DevFn dev) {
  for (int m = 1; m <= kEdgePersistSamples; ++m) {
    const int idx = k + m;
    if (idx >= count(l.t)) {
      return false;
    }
    if (!l.hit[idx]) {
      if (jump < 0.0) {
        continue;
      }
      return false;
    }
    const double d = dev(idx) - ref_r;
    if (d * jump <= 0.0 || abs(d) < kEdgePersistFraction * abs(jump)) {
      return false;
    }
  }
  return true;
}

/**
 * The level (by dev) at sample K: the median of K and the next two samples with a hit going step
 * (+1 on, -1 back); fewer where the scan ends. A sample partway down a face is outvoted.
 */
template <typename DevFn> double level_around(const Lane &l, int from, int step, DevFn dev) {
  double v[3] = {0.0, 0.0, 0.0};
  int n = 0;
  for (int k = from; k >= 0 && k < count(l.t) && n < 3; k += step) {
    if (l.hit[k]) {
      v[n++] = dev(k);
    }
  }
  if (n < 3) {
    return n == 0 ? 0.0 : (n == 1 ? v[0] : 0.5 * (v[0] + v[1]));
  }
  return max(min(v[0], v[1]), min(max(v[0], v[1]), v[2]));
}

/**
 * The first sample from K on (up to kEdgePersistSamples further) whose level (by dev) is nearer
 * far_level than near_level: past the halfway point of the jump.
 */
template <typename DevFn>
int past_halfway(const Lane &l, int from, double near_level, double far_level, DevFn dev) {
  int k = from;
  for (int extra = 0; extra < kEdgePersistSamples && k + 1 < count(l.t); ++extra) {
    if (!l.hit[k] || abs(dev(k) - far_level) < abs(dev(k) - near_level)) {
      break;
    }
    ++k;
  }
  return k;
}

/**
 * Each lane's first edge against the near plane: the first jump of more than min_step_height from
 * the rearmost wheel on that persists, or the surface falling out of view, bisected.
 */
void scan_first_edge(Lane &l, const Plane &plane, const TerrainFitInput &in, const Frame &f,
                     Tracer &trace) {
  l.edge = l.drop = false;
  l.before = l.after = kNone;
  auto r = [&](int k) { return l.z[k] - plane.height_at(f.at(l.offset, l.t[k])); };
  int prev = kNone;
  for (int k = l.scan_from; k < count(l.t); ++k) {
    if (!l.hit[k]) {
      if (prev != kNone && missing_persists(l, k)) {
        l.edge = l.drop = true;
        l.before = prev;
        l.after = k;
        break;
      }
      continue;
    }
    if (prev == kNone) {
      prev = k;
      continue;
    }
    const double jump = r(k) - r(prev);
    if (abs(jump) > in.min_step_height_cm) {
      if (jump_persists(l, k, r(prev), jump, r)) {
        l.edge = true;
        l.before = prev;
        l.after = k;
        l.jump = jump;
        break;
      }
      continue; // a spike
    }
    prev = k;
  }
  if (!l.edge) {
    return;
  }
  // The edge is where the surface is halfway between the levels either side of the jump, each the
  // median of three samples: a face that leans into view puts the sample just before (or after) it
  // partway down, by however the lane's samples happen to fall, and halving from that sample would
  // move the edge with it.
  const double near_level = level_around(l, l.before, -1, r);
  const double far_level = l.drop ? 0.0 : level_around(l, l.after, +1, r);
  // The sample after the jump may be less than halfway up a face
  // that leans into view: then the halfway point is past it.
  const int hi_k = l.drop ? l.after : past_halfway(l, l.after, near_level, far_level, r);
  double lo = l.t[hi_k > l.after ? hi_k - 1 : l.before];
  double hi = l.t[hi_k];
  for (int i = 0; i < kEdgeBisections; ++i) {
    const double mid = 0.5 * (lo + hi);
    const Vec2d p = f.at(l.offset, mid);
    double z = 0.0;
    bool changed = !trace(p, z);
    if (!changed) {
      const double rm = z - plane.height_at(p);
      changed = l.drop ? abs(rm - near_level) > in.min_step_height_cm
                       : abs(rm - far_level) < abs(rm - near_level);
    }
    (changed ? hi : lo) = mid;
  }
  l.edge_t = 0.5 * (lo + hi);
}

/**
 * A lane's far side, past its own edge: a running straight-line fit of its far samples from
 * kFarPastEdgeCm on, against which the next sample is judged -- never the near plane, which the far
 * side is a step off. A jump of more than min_step_height that persists, or the surface falling out
 * of view, is a second edge (bisected); else the lane is seen to its last sample.
 */
void scan_far_side(Lane &l, const TerrainFitInput &in, const Frame &f, Tracer &trace) {
  l.second = false;
  l.end_t = l.edge_t;
  double n = 0.0, st = 0.0, sz = 0.0, stt = 0.0, stz = 0.0;
  auto add = [&](int k) {
    n += 1.0;
    st += l.t[k];
    sz += l.z[k];
    stt += l.t[k] * l.t[k];
    stz += l.t[k] * l.z[k];
  };
  auto predict = [&](double t) {
    // (Over the first few, 2 cm apart, a slope is their noise, drawn out: their mean.)
    if (n < kFarSlopeSamples) {
      return n > 0.0 ? sz / n : 0.0;
    }
    const double det = n * stt - st * st;
    if (det <= 1e-9) {
      return sz / n;
    }
    const double b = (n * stz - st * sz) / det;
    return (sz - b * st) / n + b * t;
  };
  auto dev = [&](int k) { return l.z[k] - predict(l.t[k]); };
  int last = kNone;
  int before = kNone, after = kNone;
  bool drop = false;
  for (int k = 0; k < count(l.t); ++k) {
    if (l.t[k] < l.edge_t + kFarPastEdgeCm) {
      continue;
    }
    if (!l.hit[k]) {
      if (missing_persists(l, k)) {
        if (last == kNone) {
          return; // nothing in view past the edge
        }
        before = last;
        after = k;
        drop = true;
        break;
      }
      continue;
    }
    if (n == 0.0) {
      add(k);
      last = k;
      continue;
    }
    const double d = dev(k);
    if (abs(d) > in.min_step_height_cm) {
      if (jump_persists(l, k, 0.0, d, dev)) {
        before = last;
        after = k;
        break;
      }
      continue; // a spike
    }
    add(k);
    last = k;
  }
  if (before == kNone) {
    l.end_t = last != kNone ? l.t[last] : l.edge_t;
    return;
  }
  // Halfway between the far side's line and the level past the jump
  // (as for the first edge).
  const double beyond = drop ? 0.0 : level_around(l, after, +1, dev);
  const int hi_k = drop ? after : past_halfway(l, after, 0.0, beyond, dev);
  double lo = l.t[hi_k > after ? hi_k - 1 : before];
  double hi = l.t[hi_k];
  for (int i = 0; i < kEdgeBisections; ++i) {
    const double mid = 0.5 * (lo + hi);
    double z = 0.0;
    bool changed = !trace(f.at(l.offset, mid), z);
    if (!changed) {
      const double dm = z - predict(mid);
      changed = drop ? abs(dm) > in.min_step_height_cm : abs(dm - beyond) < abs(dm);
    }
    (changed ? hi : lo) = mid;
  }
  l.second = true;
  l.end_t = 0.5 * (lo + hi);
}

/**
 * A straight line through points by total least squares: their mean,
 * main direction, a normal, and the farthest point's distance from it.
 */
struct Line {
  Vec2d centre = Vec2d{};
  Vec2d direction = Vec2d(1.0, 0.0);
  Vec2d normal = Vec2d(0.0, 1.0);
  double residual = 0.0;
};

bool fit_line(std::span<const Vec2d> points, Line &out) {
  if (count(points) < 2) {
    return false;
  }
  Vec2d c = Vec2d{};
  for (const Vec2d &p : points) {
    c += p;
  }
  c /= count(points);
  double sxx = 0.0, sxy = 0.0, syy = 0.0;
  for (const Vec2d &p : points) {
    const Vec2d d = p - c;
    sxx += d.x() * d.x();
    sxy += d.x() * d.y();
    syy += d.y() * d.y();
  }
  const double theta = 0.5 * atan2(2.0 * sxy, sxx - syy);
  out.centre = c;
  out.direction = Vec2d(cos(theta), sin(theta));
  out.normal = Vec2d(-out.direction.y(), out.direction.x());
  out.residual = 0.0;
  for (const Vec2d &p : points) {
    out.residual = max(out.residual, abs(dot(out.normal, p - c)));
  }
  return true;
}

const char *lane_name(int index, int num_of) {
  // Lanes run from the -Y side to the +Y side; the outer two are past
  // the tyres, the next two along the outermost tyre edges.
  static const char *names[] = {"-Y outer",  "-Y track", "-Y middle", "centre",
                                "+Y middle", "+Y track", "+Y outer"};
  return num_of == count(names) && index >= 0 && index < num_of ? names[index] : "?";
}

/**
 * Wheels on the plane: none more than kWheelOnPlaneCm below it, and at
 * least kMinWheelsOnPlane on it.
 */
bool check_wheels_on_plane(const Plane &plane, std::span<const TerrainWheel> wheels,
                           const Vec2d &heading, std::string &out_why) {
  int on = 0;
  for (const TerrainWheel &w : wheels) {
    const double rho =
        wheel_centre_height(w.radius_cm, w.contact_width_cm, plane.gradient, heading);
    const double gap = w.centre.z() - rho - plane.height_at(xy(w.centre));
    if (gap < -kWheelOnPlaneCm) {
      out_why = text("the '%s' wheel stands %.1f cm below the surface the robot is on: it is "
                     "standing across a step (or in a hole); drive clear of it first",
                     w.name, -gap);
      return false;
    }
    on += gap <= kWheelOnPlaneCm ? 1 : 0;
  }
  if (on < kMinWheelsOnPlane) {
    out_why = text("only %d of the robot's wheels stand on the surface under it (it needs %d)", on,
                   kMinWheelsOnPlane);
    return false;
  }
  return true;
}

bool check_wheels_short_of_edge(const Terrain &t, std::span<const TerrainWheel> wheels,
                                std::string &out_why) {
  for (const TerrainWheel &w : wheels) {
    const double d = t.distance_past_edge(xy(w.centre));
    if (d >= 0.0) {
      out_why = text("the '%s' wheel is already %.1f cm past the edge: the robot is standing "
                     "across a step; drive clear of it first",
                     w.name, d);
      return false;
    }
  }
  return true;
}
} // namespace

// --- the scan --------------------------------------------------------------------

float FarDepthNeed::at(float approach_deg) const {
  const double a = deg_to_rad(static_cast<double>(approach_deg));
  return static_cast<float>(wheelbase_cm * cos(a) + track_cm * abs(sin(a)) + extra_cm);
}

void TerrainFitInput::set_tuning(const Tuning &tuning) {
  detect_range_cm = tuning.detect_range;
  min_step_height_cm = tuning.min_step_height;
  max_step_height_cm = tuning.max_step_height;
  max_approach_deg = tuning.max_approach_deg;
  max_surface_slope_deg = tuning.max_surface_slope_deg;
  max_edge_residual_cm = tuning.max_edge_residual_cm;
  max_plane_rms_cm = tuning.max_plane_rms_cm;
  max_plane_residual_cm = tuning.max_plane_residual_cm;
  far_fit_depth_cm = tuning.far_fit_depth_cm;
}

double approach_angle_deg(const Vec2d &heading, const Vec2d &edge_normal) {
  return rad_to_deg(atan2(heading.x() * edge_normal.y() - heading.y() * edge_normal.x(),
                          dot(heading, edge_normal)));
}

namespace {
bool fit_terrain_core(const TerrainFitInput &in, Tracer &trace, Terrain &out_terrain,
                      std::string &out_why, TerrainFitReport &rep);
} // namespace

bool fit_terrain(const TerrainFitInput &in,
                 const std::function<bool(const Vec2d &, double &)> &surface_at,
                 Terrain &out_terrain, std::string &out_why, TerrainFitReport *out_report) {
  out_terrain = Terrain();
  Tracer trace{surface_at};
  TerrainFitReport scratch;
  TerrainFitReport &rep = out_report ? *out_report : scratch;
  rep = TerrainFitReport();
  const bool found = fit_terrain_core(in, trace, out_terrain, out_why, rep);
  rep.traces = trace.count;
  if (!found) {
    out_terrain = Terrain();
  }
  return found;
}

namespace {
bool fit_terrain_core(const TerrainFitInput &in, Tracer &trace, Terrain &out_terrain,
                      std::string &out_why, TerrainFitReport &rep) {
  const Vec2d h = unit(in.heading);
  if (nearly_zero(h) || count(in.wheels) == 0) {
    out_why = "no heading or no wheels to look from";
    return false;
  }
  const Frame f{in.origin, h, Vec2d(-h.y(), h.x())};

  // Where the wheels are in the scan's frame: the lanes reach from behind the rearmost to
  // detect_range past the frontmost, and to kLaneMarginCm beyond the outermost tyre edges.
  double x_rear = std::numeric_limits<double>::max(), x_front = -std::numeric_limits<double>::max(),
         half_width = 0.0;
  for (const TerrainWheel &w : in.wheels) {
    const Vec2d d = xy(w.centre) - in.origin;
    const double x = dot(d, f.heading);
    x_rear = min(x_rear, x);
    x_front = max(x_front, x);
    half_width = max(half_width, abs(dot(d, f.side)) + 0.5 * w.tyre_width_cm);
  }
  rep.track_half_width_cm = static_cast<float>(half_width);
  const double offsets[] = {-(half_width + kLaneMarginCm),
                            -half_width,
                            -0.5 * half_width,
                            0.0,
                            0.5 * half_width,
                            half_width,
                            half_width + kLaneMarginCm};
  const int track_lanes[] = {1, 5};
  const int num_lanes = count(offsets);

  std::vector<Lane> lanes;
  lanes.resize(num_lanes);
  const double t0 = x_rear - kLaneMarginCm;
  const double t1 = x_front + in.detect_range_cm;
  // The outermost tyre tracks first: with no step along either there is none to cross, and most
  // looks -- those of a robot that looks for a curb as it drives -- find just that.
  bool plain = true;
  for (const int l : {track_lanes[0], track_lanes[1], 0, 2, 3, 4, 6}) {
    if (l == 0 && plain) {
      out_why = text("no step within %.0f cm ahead", in.detect_range_cm);
      return false;
    }
    Lane &lane = lanes[l];
    lane.offset = offsets[l];
    for (double t = t0; t <= t1 + 1e-6; t += kDetectSampleCm) {
      double z = 0.0;
      const bool hit = trace(f.at(lane.offset, t), z);
      lane.t.push_back(t);
      lane.z.push_back(hit ? z : 0.0);
      lane.hit.push_back(hit);
    }
    lane.scan_from = 0;
    while (lane.scan_from < count(lane.t) && lane.t[lane.scan_from] < x_rear) {
      ++lane.scan_from;
    }
    plain =
        plain && is_plain(lane, in.min_step_height_cm -
                                    kDetectSampleCm * tan(deg_to_rad(in.max_surface_slope_deg)));
  }

  // The ground under the robot: under each wheel, a 3 x 3 grid over the
  // footprint, and the lanes as far as the front wheels.
  std::vector<Vec3d> under;
  for (const TerrainWheel &w : in.wheels) {
    double z = 0.0;
    if (trace(xy(w.centre), z)) {
      under.push_back(Vec3d(w.centre.x(), w.centre.y(), z));
    }
  }
  for (const double x : {x_rear, 0.5 * (x_rear + x_front), x_front}) {
    for (const double y : {-half_width, 0.0, half_width}) {
      const Vec2d p = f.at(y, x);
      double z = 0.0;
      if (trace(p, z)) {
        under.push_back(Vec3d(p.x(), p.y(), z));
      }
    }
  }
  std::vector<Vec3d> points = under;
  for (const Lane &lane : lanes) {
    for (int k = 0; k < count(lane.t) && lane.t[k] <= x_front; ++k) {
      if (lane.hit[k]) {
        const Vec2d p = f.at(lane.offset, lane.t[k]);
        points.push_back(Vec3d(p.x(), p.y(), lane.z[k]));
      }
    }
  }
  Plane near_side;
  int off = 0;
  if (!robust_plane(points, in.max_plane_residual_cm, near_side, off)) {
    out_why = "cannot see the ground under the robot";
    return false;
  }

  // Each lane's first edge against it; then the near plane again, from every lane up to
  // kNearShortOfEdgeCm short of its edge (a lane with none, until it leaves the plane), and the
  // edges again against that.
  for (Lane &lane : lanes) {
    scan_first_edge(lane, near_side, in, f, trace);
  }
  points = under;
  for (const Lane &lane : lanes) {
    for (int k = 0; k < count(lane.t); ++k) {
      if (!lane.hit[k]) {
        continue;
      }
      const Vec2d p = f.at(lane.offset, lane.t[k]);
      const double r = lane.z[k] - near_side.height_at(p);
      if (lane.edge ? lane.t[k] > lane.edge_t - kNearShortOfEdgeCm
                    : (k >= lane.scan_from && abs(r) > in.max_plane_residual_cm)) {
        break;
      }
      if (k < lane.scan_from && abs(r) > in.max_plane_residual_cm) {
        continue; // behind the robot, and on something else
      }
      points.push_back(Vec3d(p.x(), p.y(), lane.z[k]));
    }
  }
  if (!robust_plane(points, in.max_plane_residual_cm, near_side, off)) {
    out_why = "cannot fit a plane to the ground under and ahead of the robot";
    return false;
  }
  if (!check_plane("near", near_side, off, in, out_why)) {
    return false;
  }
  if (in.check_wheels && !check_wheels_on_plane(near_side, in.wheels, f.heading, out_why)) {
    return false;
  }
  for (Lane &lane : lanes) {
    scan_first_edge(lane, near_side, in, f, trace);
  }

  // No step, yet the ground leaves the plane: it bends -- a ramp, a
  // crowned road -- and the robot has nothing it can cross as a step.
  for (int l = 0; l < num_lanes; ++l) {
    const Lane &lane = lanes[l];
    const int last = lane.edge ? lane.before : count(lane.t) - 1;
    for (int k = lane.scan_from; k <= last; ++k) {
      if (!lane.hit[k]) {
        continue;
      }
      if (lane.edge && lane.t[k] > lane.edge_t - kNearShortOfEdgeCm) {
        break; // (a rounded or battered nose: judged as a face, below)
      }
      const double r = lane.z[k] - near_side.height_at(f.at(lane.offset, lane.t[k]));
      if (abs(r) > in.min_step_height_cm) {
        out_why =
            text("the near surface changes slope ahead (a ramp, or a crowned road?): %+.1f cm off "
                 "its plane %.0f cm ahead of the front wheels on the %s lane, with no step",
                 r, lane.t[k] - x_front, lane_name(l, num_lanes));
        return false;
      }
    }
  }

  rep.lanes.resize(num_lanes);
  std::vector<int> have;
  for (int l = 0; l < num_lanes; ++l) {
    rep.lanes[l].offset_cm = static_cast<float>(lanes[l].offset);
    rep.lanes[l].edge = lanes[l].edge;
    rep.lanes[l].edge_at_cm = static_cast<float>(lanes[l].edge_t);
    if (lanes[l].edge) {
      have.push_back(l);
    }
  }
  if (count(have) == 0) {
    out_why = text("no step within %.0f cm ahead", in.detect_range_cm);
    return false;
  }
  for (const int track : track_lanes) {
    if (!lanes[track].edge) {
      out_why = text("no step along the %s side's outermost tyre track: the step there is under "
                     "MinStepHeight %.1f cm, or out of view",
                     lanes[track].offset > 0.0 ? "+Y" : "-Y", in.min_step_height_cm);
      return false;
    }
  }
  if (count(have) < kMinEdgeLanes) {
    out_why = text("a step on only %d of the %d scan lanes; the edge needs %d", count(have),
                   num_lanes, kMinEdgeLanes);
    return false;
  }

  // One straight edge through the lanes' edge points; one lane that
  // does not fit may go, so long as both tyre tracks keep theirs.
  auto edge_points = [&](std::span<const int> use) {
    std::vector<Vec2d> p;
    for (const int l : use) {
      p.push_back(f.at(lanes[l].offset, lanes[l].edge_t));
    }
    return p;
  };
  Line line;
  std::vector<int> used = have;
  fit_line(edge_points(used), line);
  if (line.residual > in.max_edge_residual_cm) {
    Line best_line;
    int best_drop = kNone;
    if (count(have) - 1 >= kMinEdgeLanes) {
      for (const int drop : have) {
        if (drop == track_lanes[0] || drop == track_lanes[1]) {
          continue;
        }
        std::vector<int> rest = have;
        std::erase(rest, drop);
        Line trial;
        if (fit_line(edge_points(rest), trial) &&
            (best_drop == kNone || trial.residual < best_line.residual)) {
          best_line = trial;
          best_drop = drop;
        }
      }
    }
    if (best_drop == kNone || best_line.residual > in.max_edge_residual_cm) {
      out_why =
          text("edge residual %.1f cm > %.1f (MaxEdgeResidualCm): the edge is not straight",
               best_drop == kNone ? line.residual : best_line.residual, in.max_edge_residual_cm);
      return false;
    }
    line = best_line;
    std::erase(used, best_drop);
    rep.dropped_lane = best_drop;
    // Not where something stands in the robot's way, though: what rises short of the edge, or over
    // the far side. (A gap in the curb it passes over; the outermost lanes run beside it.)
    if (best_drop > track_lanes[0] && best_drop < track_lanes[1]) {
      const Lane &odd = lanes[best_drop];
      const double edge_at = dot(line.normal, line.centre - in.origin - f.side * odd.offset) /
                             dot(line.normal, f.heading);
      double step = 0.0;
      for (const int l : used) {
        step += lanes[l].drop ? 0.0 : lanes[l].jump / count(used);
      }
      const double stands = odd.edge_t < edge_at ? odd.jump : odd.jump - max(0.0, step);
      if (!odd.drop && stands > kPassedOverCm) {
        out_why = text("something %.0f cm high stands %.0f cm ahead of the front wheels, between "
                       "the tyre tracks (the %s lane)",
                       stands, odd.edge_t - x_front, lane_name(best_drop, num_lanes));
        return false;
      }
    }
  }
  for (const int l : used) {
    lanes[l].used = true;
    rep.lanes[l].used = true;
  }
  Vec2d n = line.normal;
  if (dot(n, f.heading) < 0.0) {
    n = -n;
  }
  const double alpha = approach_angle_deg(f.heading, n);
  if (abs(alpha) > in.max_approach_deg) {
    out_why = text("the edge is %.1f deg off square to the approach, more than MaxApproachDeg %.1f",
                   alpha, in.max_approach_deg);
    return false;
  }
  const double nh = dot(n, f.heading);
  const Vec2d e0 = in.origin + f.heading * (dot(n, line.centre - in.origin) / nh);
  Terrain &t = out_terrain;
  t.edge_normal = n;
  t.edge_direction = Vec2d(-n.y(), n.x());
  t.edge_point = Vec3d(e0.x(), e0.y(), near_side.height_at(e0));
  t.approach_angle_deg = static_cast<float>(alpha);
  t.edge_fit_residual_cm = static_cast<float>(line.residual);
  t.near_side = near_side;
  if (in.check_wheels && !check_wheels_short_of_edge(t, in.wheels, out_why)) {
    out_terrain = Terrain();
    return false;
  }
  int drops = 0;
  for (const int l : used) {
    drops += lanes[l].drop ? 1 : 0;
  }
  if (drops * 2 >= count(used)) {
    out_why =
        text("an edge %.0f cm ahead with nothing beyond it: a drop deeper than the robot can see",
             -t.distance_past_edge(Vec2d(in.origin + f.heading * x_front)) / nh);
    out_terrain = Terrain();
    return false;
  }

  // A face, not a ramp: from the last point on the near plane to the first where the far side has
  // settled -- past the face, and rising no more over the next sample spacing than the steepest
  // surface accepted -- is at most kMaxFaceWidthCm across the edge. Judged on the lanes' own
  // samples, before the far side is scanned: a steep ramp would have that scan start on the ramp.
  const double flat_rise =
      kDetectSampleCm * tan(deg_to_rad(in.max_surface_slope_deg)) + kFaceOnPlaneCm;
  for (const int l : used) {
    const Lane &lane = lanes[l];
    if (lane.drop) {
      continue;
    }
    const double step = 0.5;
    const double reach = 2.0 * kMaxFaceWidthCm;
    double near_end = lane.edge_t - reach - step;
    double far_start = lane.edge_t + reach + step;
    for (double s = 0.0; s <= reach; s += step) {
      const Vec2d p = f.at(lane.offset, lane.edge_t - s);
      const Vec2d p1 = f.at(lane.offset, lane.edge_t - s - kDetectSampleCm);
      double z = 0.0, z1 = 0.0;
      if (!trace(p, z)) {
        continue;
      }
      const double off_near = abs(z - near_side.height_at(p));
      // (On it, or on a gutter that falls away from it to the face: settled, as the far side is.)
      if (off_near <= kFaceOnPlaneCm ||
          (off_near <= in.max_plane_residual_cm && trace(p1, z1) && abs(z - z1) <= flat_rise)) {
        near_end = lane.edge_t - s;
        break;
      }
    }
    for (double s = 0.0; s <= reach; s += step) {
      const Vec2d p0 = f.at(lane.offset, lane.edge_t + s);
      const Vec2d p1 = f.at(lane.offset, lane.edge_t + s + kDetectSampleCm);
      double z0 = 0.0, z1 = 0.0;
      if (trace(p0, z0) && trace(p1, z1) &&
          abs(z0 - near_side.height_at(p0)) > 0.5 * abs(lane.jump) && abs(z1 - z0) <= flat_rise) {
        far_start = lane.edge_t + s;
        break;
      }
    }
    const double width = (far_start - near_end) * nh;
    if (width > kMaxFaceWidthCm) {
      out_why = text(
          "a ramp, not a step: the ground takes %s%.1f cm across the edge to go from the near "
          "surface to the far one on the %s lane (a face is at most %.1f)",
          (near_end < lane.edge_t - reach || far_start > lane.edge_t + reach) ? "more than " : "",
          width, lane_name(l, num_lanes), kMaxFaceWidthCm);
      out_terrain = Terrain();
      return false;
    }
  }

  // The far side, lane by lane: how deep it goes, and the samples to fit it from, kFarPastEdgeCm to
  // far_fit_depth_cm past the edge and short of any second edge.
  const double needed =
      in.far_depth_need.is_set() ? in.far_depth_need.at(static_cast<float>(alpha)) : 0.0;
  rep.needed_far_depth_cm = static_cast<float>(needed);
  double view_depth = std::numeric_limits<double>::max();
  double seen_depth = std::numeric_limits<double>::max(); // to a second edge actually seen
  bool view_observed = false;
  std::vector<Vec3d> far_points;
  for (const int l : used) {
    Lane &lane = lanes[l];
    scan_far_side(lane, in, f, trace);
    const double depth = t.distance_past_edge(f.at(lane.offset, lane.end_t));
    rep.lanes[l].second_edge = lane.second;
    rep.lanes[l].far_depth_cm = static_cast<float>(depth);
    if (depth < view_depth) {
      view_depth = depth;
      view_observed = lane.second;
    }
    if (lane.second) {
      seen_depth = min(seen_depth, depth);
    }
    const double upper =
        min(static_cast<double>(in.far_fit_depth_cm), lane.second ? depth - kFarPastEdgeCm : depth);
    for (int k = 0; k < count(lane.t); ++k) {
      const Vec2d p = f.at(lane.offset, lane.t[k]);
      const double d = t.distance_past_edge(p);
      if (lane.hit[k] && d >= kFarPastEdgeCm && d <= upper &&
          (!lane.second || lane.t[k] < lane.end_t)) {
        far_points.push_back(Vec3d(p.x(), p.y(), lane.z[k]));
      }
    }
  }
  t.far_depth_cm = static_cast<float>(max(0.0, view_depth));
  t.far_depth_observed = view_observed;
  if (needed > 0.0 && seen_depth < needed) {
    double rise = 0.0;
    for (const int l : used) {
      rise += lanes[l].jump;
    }
    out_why = text("the %s beyond the edge is %.0f cm deep; the robot needs %.0f",
                   rise >= 0.0 ? "sidewalk" : "ground", seen_depth, needed);
    return false;
  }
  if (needed > 0.0 && t.far_depth_cm < needed && t.far_depth_cm < kMinPlanFarDepthCm) {
    out_why = text("only %.0f cm of the far side is in view (DetectRange %.0f); the robot needs "
                   "%.0f to start and %.0f to cross",
                   t.far_depth_cm, in.detect_range_cm, kMinPlanFarDepthCm, needed);
    out_terrain = Terrain();
    return false;
  }
  Plane far_side;
  if (count(far_points) < kMinFarPlaneSamples ||
      !robust_plane(far_points, in.max_plane_residual_cm, far_side, off)) {
    out_why = text("too little of the far side in view to fit its surface (%d samples)",
                   count(far_points));
    out_terrain = Terrain();
    return false;
  }
  if (!check_plane("far", far_side, off, in, out_why)) {
    out_terrain = Terrain();
    return false;
  }
  t.far_side = far_side;

  // What stands on it in the robot's way ends it there, however thin (a pole is one sample, and to
  // the scan for edges a spike), and on the lane left out of the edge line too: a sample above it by
  // more than the robot passes over, seen again beside itself.
  // (Looked for to the end of each lane's own view: another's may end short of it.)
  double stands_at = std::numeric_limits<double>::max();
  for (int l = track_lanes[0]; l <= track_lanes[1]; ++l) {
    const Lane &lane = lanes[l];
    for (int k = 0; k < count(lane.t); ++k) {
      const Vec2d p = f.at(lane.offset, lane.t[k]);
      const double d = t.distance_past_edge(p);
      if (d >= stands_at || (lane.second && lane.t[k] >= lane.end_t)) {
        break;
      }
      if (d < kMaxFaceWidthCm || !lane.hit[k] ||
          lane.z[k] - far_side.height_at(p) <= kPassedOverCm) {
        continue;
      }
      double z = 0.0;
      bool again = false;
      for (const double beside : {-1.0, 1.0}) {
        const Vec2d q = f.at(lane.offset, lane.t[k] + beside);
        again = again || (trace(q, z) && z - far_side.height_at(q) > kPassedOverCm);
      }
      if (again) {
        stands_at = d;
        rep.lanes[l].second_edge = true;
        rep.lanes[l].far_depth_cm = static_cast<float>(d);
        break;
      }
    }
  }
  // (Where the depth is only measured, for one who knows a deeper view of it, past where the view on
  // another lane ends too: that, or a second edge seen nearer than it, is what ends it.)
  const double ends_at = min(stands_at, seen_depth);
  if (ends_at < t.far_depth_cm ||
      (needed <= 0.0 && !t.far_depth_observed && ends_at < std::numeric_limits<double>::max())) {
    t.far_depth_cm = static_cast<float>(ends_at);
    t.far_depth_observed = true;
  }
  if (needed > 0.0 && stands_at < needed) {
    out_why = text("something stands %.0f cm past the edge, in the robot's way; it needs %.0f",
                   stands_at, needed);
    out_terrain = Terrain();
    return false;
  }

  // One step, not two close together: past the widest face there is, each lane is on the far side.
  for (const int l : used) {
    const Lane &lane = lanes[l];
    const Vec2d p = f.at(lane.offset, lane.edge_t + kMaxFaceWidthCm / nh);
    double z = 0.0;
    if (!lane.drop && trace(p, z) && abs(z - far_side.height_at(p)) > in.max_plane_residual_cm) {
      out_why =
          text("a ledge, not a step: %.0f cm past the edge the ground is %+.1f cm off the far "
               "surface on the %s lane",
               kMaxFaceWidthCm, z - far_side.height_at(p), lane_name(l, num_lanes));
      out_terrain = Terrain();
      return false;
    }
  }

  // The step along the stretch of edge the robot's footprint crosses:
  // one sign, and within the limits at both ends.
  const double band = half_width / max(0.1, cos(deg_to_rad(alpha))) + kFootprintBandMarginCm;
  const double s0 = t.step_at(0.0);
  const double sa = t.step_at(-band);
  const double sb = t.step_at(band);
  const double s_lo = min(sa, sb);
  const double s_hi = max(sa, sb);
  t.step_height_cm = static_cast<float>(s0);
  t.step_height_range_cm = Vec2d(s_lo, s_hi);
  if (s_lo * s_hi <= 0.0) {
    out_why =
        text("the step changes sign along the edge: %+.1f to %+.1f cm across the robot's footprint",
             sa, sb);
    out_terrain = Terrain();
    return false;
  }
  const double least = min(abs(sa), abs(sb));
  const double most = max(abs(sa), abs(sb));
  if (least < in.min_step_height_cm) {
    out_why = text("the step is %+.1f to %+.1f cm across the robot's footprint: under "
                   "MinStepHeight %.1f cm at one end",
                   s_lo, s_hi, in.min_step_height_cm);
    out_terrain = Terrain();
    return false;
  }
  if (most > in.max_step_height_cm) {
    out_why = text(
        "the step is %+.1f to %+.1f cm across the robot's footprint: over MaxStepHeight %.1f cm",
        s_lo, s_hi, in.max_step_height_cm);
    out_terrain = Terrain();
    return false;
  }
  for (const Plane *plane : {&t.near_side, &t.far_side}) {
    if (plane->slope_deg() > in.max_surface_slope_deg) {
      out_why = text("the %s surface slopes %.1f deg, more than MaxSurfaceSlopeDeg %.1f",
                     plane == &t.near_side ? "near" : "far", plane->slope_deg(),
                     in.max_surface_slope_deg);
      out_terrain = Terrain();
      return false;
    }
  }

  // Done. How far the edge is from the front wheel nearest it.
  double nearest = std::numeric_limits<double>::max();
  bool any_front = false;
  for (const TerrainWheel &w : in.wheels) {
    any_front |= w.front;
  }
  for (const TerrainWheel &w : in.wheels) {
    if (w.front || !any_front) {
      nearest = min(nearest, -t.distance_past_edge(xy(w.centre)) / nh);
    }
  }
  rep.edge_distance_cm =
      nearest < std::numeric_limits<double>::max() ? static_cast<float>(nearest) : 0.0f;
  t.valid = true;
  out_why = text("%+.1f cm step (%+.1f..%+.1f across the footprint) %.1f cm ahead, %+.1f deg off "
                 "square (edge residual %.2f cm over %d lanes); near slope %.1f deg, far slope "
                 "%.1f deg; far side %.0f cm deep%s%s",
                 s0, s_lo, s_hi, nearest, alpha, line.residual, count(used),
                 t.near_side.slope_deg(), t.far_side.slope_deg(), t.far_depth_cm,
                 t.far_depth_observed ? " (to a second edge)" : " (to the end of view)",
                 needed > 0.0 ? text(", the robot needs %.0f", needed) : "");
  return true;
}
} // namespace

bool check_wheels_on_near(const Terrain &terrain, std::span<const TerrainWheel> wheels,
                          const Vec2d &heading, std::string &out_why) {
  return check_wheels_on_plane(terrain.near_side, wheels, unit(heading), out_why) &&
         check_wheels_short_of_edge(terrain, wheels, out_why);
}

FarDepth far_depth_verdict(const Terrain &terrain, float needed_cm, std::string *out_why) {
  const char *far_side = terrain.step_height_cm >= 0.0f ? "sidewalk" : "ground";
  if (terrain.far_depth_observed && terrain.far_depth_cm < needed_cm) {
    if (out_why) {
      *out_why = text("the %s beyond the edge is %.0f cm deep; the robot needs %.0f", far_side,
                      terrain.far_depth_cm, needed_cm);
    }
    return FarDepth::TOO_SHALLOW;
  }
  if (terrain.far_depth_cm >= needed_cm) {
    return FarDepth::ENOUGH;
  }
  if (terrain.far_depth_cm < kMinPlanFarDepthCm) {
    if (out_why) {
      *out_why = text("only %.0f cm of the far side is in view; the robot needs %.0f to start and "
                      "%.0f to cross",
                      terrain.far_depth_cm, kMinPlanFarDepthCm, needed_cm);
    }
    return FarDepth::OUT_OF_VIEW;
  }
  if (out_why) {
    *out_why = text("the %s beyond the edge is seen %.0f cm deep so far; the robot needs %.0f",
                    far_side, terrain.far_depth_cm, needed_cm);
  }
  return FarDepth::PENDING;
}

// --- contact geometry -------------------------------------------------------------

float contact_width(float tyre_width_cm, float contact_width_cm) {
  return contact_width_cm > 0.0f ? contact_width_cm : max(0.0f, tyre_width_cm);
}

double wheel_centre_height(double radius_cm, double contact_width_cm, const Vec2d &gradient,
                           const Vec2d &roll_direction) {
  const Vec2d fw = unit(roll_direction);
  const Vec2d axle(-fw.y(), fw.x());
  const double gf = dot(gradient, fw);
  const double ga = dot(gradient, axle);
  return radius_cm * sqrt(1.0 + gf * gf) + 0.5 * contact_width_cm * abs(ga);
}

namespace {
/**
 * On a surface whose slope along the wheel is under kShallow the rim's middle is over that surface
 * by more than any other of a line's nine points (the next is r / 4 on and 0.0318 r lower: 0.127 of
 * slope), and of the points of a stretch without the middle the one nearest it. So of a line of
 * points whose surface is one, the middle is asked alone; of one the corner crosses, the middle and
 * the corner, which is nearer the middle than any point beyond it. Those left out are lower by far
 * more than rounding: the height is the same to the last bit. (kApart, cm: nearer than that to a
 * point's own place, or to an end, every point is asked, as on a steep surface.)
 */
constexpr double kShallow = 0.12;
constexpr double kApart = 1e-6;
} // namespace

WheelClearance::WheelClearance(const Terrain &terrain, const Vec2d &roll_direction,
                               double radius_cm, double tyre_width_cm, double dilation_cm) {
  fw_ = unit(roll_direction);
  const Vec2d axle(-fw_.y(), fw_.x());
  climb_ = terrain.step_height_cm >= 0.0f;
  // The higher side reaches dilation_cm into the lower: a climb's curb top
  // out over its face, a descent's top out past its lip.
  boundary_ = climb_ ? -dilation_cm : dilation_cm;
  r_ = radius_cm;
  nf_ = dot(terrain.edge_normal, fw_);
  shallow_ = r_ > 0.1 && abs(dot(terrain.near_side.gradient, fw_)) < kShallow &&
             abs(dot(terrain.far_side.gradient, fw_)) < kShallow;
  middle_ = sqrt(max(0.0, r_ * r_));
  across_ = tyre_width_cm > 0.0 ? 3 : 1;
  double widest = 0.0;
  for (int j = 0; j < across_; ++j) {
    const double v = across_ == 1 ? 0.0 : (j - 1) * 0.5 * tyre_width_cm;
    lines_[j] = axle * v;
    widest = max(widest, abs(v * dot(terrain.edge_normal, axle)));
  }
  line_reach_ = r_ * abs(nf_) + kApart;
  reach_ = line_reach_ + widest + kApart;
}

double WheelClearance::over_line(const Terrain &terrain, const Vec2d &line) const {
  const Plane &high = climb_ ? terrain.far_side : terrain.near_side;
  const Plane &low = climb_ ? terrain.near_side : terrain.far_side;
  auto is_high = [&](double d) { return climb_ ? d >= boundary_ : d < boundary_; };
  const double r = r_;
  // Where this line crosses the (dilated) corner: the rim is highest
  // over the higher side there, nearest the wheel's middle.
  auto at_corner = [&](double u) {
    const Vec2d p = line + fw_ * u;
    return max(high.height_at(p), low.height_at(p)) + sqrt(max(0.0, r * r - u * u));
  };
  const double d = terrain.distance_past_edge(line);
  if (shallow_) {
    const double middle = (is_high(d) ? high.height_at(line) : low.height_at(line)) + middle_;
    if (abs(boundary_ - d) > line_reach_) {
      return middle;
    }
    if (abs(nf_) > 1e-3) {
      const double u = (boundary_ - d) / nf_;
      const double points = abs(u) * (4.0 / r);
      const double apart = points - floor(points);
      if (abs(u) < r - kApart && apart * r > 4.0 * kApart && (1.0 - apart) * r > 4.0 * kApart) {
        return max(middle, at_corner(u));
      }
    }
  }
  double best = -std::numeric_limits<double>::max();
  for (int k = 0; k <= 8; ++k) {
    const double u = -r + 2.0 * r * k / 8.0;
    const Vec2d p = line + fw_ * u;
    const double surface =
        is_high(terrain.distance_past_edge(p)) ? high.height_at(p) : low.height_at(p);
    best = max(best, surface + sqrt(max(0.0, r * r - u * u)));
  }
  if (abs(nf_) > 1e-9) {
    const double u = (boundary_ - d) / nf_;
    if (abs(u) <= r) {
      best = max(best, at_corner(u));
    }
  }
  return best;
}

double WheelClearance::at(const Terrain &terrain, const Vec2d &centre) const {
  double best = -std::numeric_limits<double>::max();
  if (const double d = terrain.distance_past_edge(centre);
      shallow_ && abs(boundary_ - d) > reach_) {
    // All of it over one surface.
    const bool far_side = d > boundary_;
    const Plane &under = far_side ? terrain.far_side : terrain.near_side;
    for (int j = 0; j < across_; ++j) {
      best = max(best, under.height_at(centre + lines_[j]) + middle_);
    }
    return best;
  }
  for (int j = 0; j < across_; ++j) {
    best = max(best, over_line(terrain, centre + lines_[j]));
  }
  return best;
}

double clearance_height(const Terrain &terrain, const Vec2d &centre, const Vec2d &roll_direction,
                        double radius_cm, double tyre_width_cm, double dilation_cm) {
  return WheelClearance(terrain, roll_direction, radius_cm, tyre_width_cm, dilation_cm)
      .at(terrain, centre);
}

// --- the legacy profile, and the approach's second looks -------------------------

void fill_legacy_profile(const Terrain &terrain, std::span<const TerrainWheel> wheels,
                         const Vec2d &origin, const Vec2d &heading, ProfileSpec &out_profile) {
  const Vec2d h = unit(heading);
  const Vec2d side(-h.y(), h.x());
  const double nh = max(1e-6, dot(terrain.edge_normal, h));
  bool any_front = false;
  for (const TerrainWheel &w : wheels) {
    any_front |= w.front;
  }
  double nearest = std::numeric_limits<double>::max();
  double y_lo = std::numeric_limits<double>::max(), y_hi = -std::numeric_limits<double>::max();
  for (const TerrainWheel &w : wheels) {
    if (!w.front && any_front) {
      continue;
    }
    nearest = min(nearest, -terrain.distance_past_edge(xy(w.centre)) / nh);
    const double y = dot(xy(w.centre) - origin, side);
    y_lo = min(y_lo, y);
    y_hi = max(y_hi, y);
  }
  out_profile.step_height_cm = terrain.step_height_cm;
  out_profile.edge_distance_cm =
      nearest < std::numeric_limits<double>::max() ? static_cast<float>(nearest) : 0.0f;
  out_profile.edge_skew_cm =
      y_hi > y_lo
          ? static_cast<float>((y_hi - y_lo) * abs(tan(deg_to_rad(terrain.approach_angle_deg))))
          : 0.0f;
  out_profile.approach_angle_deg = terrain.approach_angle_deg;
  out_profile.terrain = terrain;
}

Terrain level_terrain(double ground_z, double step_height_cm, const Vec2d &edge_point,
                      const Vec2d &heading) {
  Terrain t;
  const Vec2d h = unit(heading);
  t.valid = true;
  t.edge_normal = h;
  t.edge_direction = Vec2d(-h.y(), h.x());
  t.edge_point = Vec3d(edge_point.x(), edge_point.y(), ground_z);
  t.near_side.origin = t.edge_point;
  t.far_side.origin = Vec3d(edge_point.x(), edge_point.y(), ground_z + step_height_cm);
  t.step_height_cm = static_cast<float>(step_height_cm);
  t.step_height_range_cm = Vec2d(step_height_cm, step_height_cm);
  return t;
}

std::string TerrainChange::describe() const {
  return text("edge %.2f cm / %.2f deg, near %.2f cm / %.2f deg, far %.2f cm / %.2f deg", edge_cm,
              edge_deg, near_cm, near_deg, far_cm, far_deg);
}

TerrainChange compare_terrain(const Terrain &from, const Terrain &to) {
  auto gradient_deg = [](const Vec2d &a, const Vec2d &b) {
    return rad_to_deg(atan(length(a - b)));
  };
  const Vec2d p = xy(from.edge_point);
  TerrainChange c;
  c.edge_cm = abs(to.distance_past_edge(p));
  c.edge_deg =
      rad_to_deg(acos(clamp(dot(unit(from.edge_normal), unit(to.edge_normal)), -1.0, 1.0)));
  c.near_cm = abs(to.near_side.height_at(p) - from.near_side.height_at(p));
  c.near_deg = gradient_deg(to.near_side.gradient, from.near_side.gradient);
  c.far_cm = abs(to.far_side.height_at(p) - from.far_side.height_at(p));
  c.far_deg = gradient_deg(to.far_side.gradient, from.far_side.gradient);
  return c;
}

Terrain blend_terrain(const Terrain &from, const Terrain &to, double weight, const Vec2d &heading) {
  const double w = clamp(weight, 0.0, 1.0);
  Terrain t = to; // the newest fit's figures
  auto blend = [w](const Plane &a, const Plane &b) {
    Plane p = b;
    const Vec2d o = xy(a.origin);
    p.origin = Vec3d(o.x(), o.y(), lerp(a.height_at(o), b.height_at(o), w));
    p.gradient = lerp(a.gradient, b.gradient, w);
    return p;
  };
  t.near_side = blend(from.near_side, to.near_side);
  t.far_side = blend(from.far_side, to.far_side);
  Vec2d n = unit(lerp(from.edge_normal, to.edge_normal, w));
  if (nearly_zero(n)) {
    n = to.edge_normal;
  }
  t.edge_normal = n;
  t.edge_direction = Vec2d(-n.y(), n.x());
  const Vec2d e = lerp(xy(from.edge_point), xy(to.edge_point), w);
  t.edge_point = Vec3d(e.x(), e.y(), t.near_side.height_at(e));
  t.approach_angle_deg = static_cast<float>(approach_angle_deg(unit(heading), n));
  t.step_height_cm = static_cast<float>(t.step_at(0.0));
  t.step_height_range_cm = lerp(from.step_height_range_cm, to.step_height_range_cm, w);
  // Depth: a second edge seen beats any view; the nearer of two seen;
  // the deeper of two views.
  if (from.far_depth_observed && to.far_depth_observed) {
    t.far_depth_cm = min(from.far_depth_cm, to.far_depth_cm);
  } else if (from.far_depth_observed || to.far_depth_observed) {
    t.far_depth_cm = from.far_depth_observed ? from.far_depth_cm : to.far_depth_cm;
    t.far_depth_observed = true;
  } else {
    t.far_depth_cm = max(from.far_depth_cm, to.far_depth_cm);
  }
  t.valid = from.valid && to.valid;
  return t;
}

} // namespace rammp::curb
