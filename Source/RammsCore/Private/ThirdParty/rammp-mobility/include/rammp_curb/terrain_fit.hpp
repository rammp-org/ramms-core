#pragma once

#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <vector>

#include "rammp_curb/terrain.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"

/**
 * The curb controller's terrain model: finding the two surfaces and the edge of a curb from line
 * traces (fit_terrain), and the contact geometry of a wheel on them -- how high a wheel centre
 * stands over a sloped surface, and how high a lifted wheel must be carried to clear the edge -- as
 * plain C++ fed a surface function, so each can be tested on made-up terrain.
 *
 * The detection scans lanes parallel to the robot's heading, fits a plane to the ground it stands
 * on, finds where each lane's height jumps off that plane, fits one straight edge through those
 * points, and fits a second plane to what lies beyond it. Slopes are no steps: every height is
 * taken against the plane it should be on, never against a level.
 */
namespace rammp::curb {
// --- the scan ------------------------------------------------------------------

/** Spacing of the samples along each lane (cm). */
constexpr float kDetectSampleCm = 2.0f;
/**
 * The outer lanes run this far beyond the outermost tyres, and every
 * lane starts this far behind the rearmost wheel (cm).
 */
constexpr float kLaneMarginCm = 10.0f;
/**
 * The step is checked along the edge this far beyond the stretch the
 * robot's footprint crosses (cm).
 */
constexpr float kFootprintBandMarginCm = 10.0f;

// --- planes ----------------------------------------------------------------------

/** Random three-point planes tried before a surface's least-squares fit. */
constexpr int kPlaneRansacIterations = 60;
/** A sample within this of a candidate plane counts for it (cm). */
constexpr float kPlaneRansacBandCm = 0.5f;
/**
 * At least this share of a surface's samples must lie within
 * max_plane_residual_cm of its plane.
 */
constexpr float kMinPlaneInlierFraction = 0.9f;
/** The far plane needs at least this many samples. */
constexpr int kMinFarPlaneSamples = 12;

// --- edges -----------------------------------------------------------------------

/** Halvings of the sample spacing that place an edge (2 cm / 2^12 is under 0.5 mm). */
constexpr int kEdgeBisections = 12;
/**
 * A jump must persist over this many samples after it, keeping its sign
 * and kEdgePersistFraction of its size; a shorter one is a spike.
 */
constexpr int kEdgePersistSamples = 3;
constexpr float kEdgePersistFraction = 0.75f;
/**
 * The near plane takes each lane's samples up to this far short of its
 * edge, the far plane from this far past it (cm).
 */
constexpr float kNearShortOfEdgeCm = 4.0f;
constexpr float kFarPastEdgeCm = 4.0f;
/**
 * The face between the two surfaces may be at most this wide across the edge (cm); wider, and it is
 * a ramp. A sample within kFaceOnPlaneCm of a surface's plane is on that surface.
 */
constexpr float kMaxFaceWidthCm = 3.0f;
constexpr float kFaceOnPlaneCm = 0.5f;
/**
 * Of the lanes between the outermost tyre tracks one may miss the edge the others make -- a chip, a
 * drain -- unless what is there stands higher than this (cm): the robot would drive into it.
 */
constexpr float kPassedOverCm = 4.0f;
/** The far side's slope along a lane is taken from no fewer samples than this. */
constexpr double kFarSlopeSamples = 5.0;
/**
 * The edge line needs this many lanes' edges, the lanes along both outermost tyre tracks among
 * them; it may drop one lane that does not fit.
 */
constexpr int kMinEdgeLanes = 5;

// --- the far side and the wheels --------------------------------------------------

/**
 * The least far depth (cm) a crossing may start on before it has seen
 * all it needs; the approach must see the rest.
 */
constexpr float kMinPlanFarDepthCm = 60.0f;
/** Kept beyond the depth the robot itself needs (cm). */
constexpr float kFarDepthMarginCm = 10.0f;
/**
 * A wheel whose bottom is within this of the near surface stands on it,
 * and none may be further below it (cm).
 */
constexpr float kWheelOnPlaneCm = 1.0f;
/** The robot must stand on the near surface on at least this many wheels. */
constexpr int kMinWheelsOnPlane = 3;

// --- looking again on the approach ---------------------------------------------

/** The approach looks again every this much travel (cm) ... */
constexpr float kRedetectEveryCm = 10.0f;
/**
 * ... and throws away a result that moved anything more than this
 * (cm, deg) from what it had: a glitch, not a refinement.
 */
constexpr float kRedetectRejectCm = 2.0f;
constexpr float kRedetectRejectDeg = 2.0f;
/** The weight a new result gets when blended into what it had. */
constexpr float kRedetectBlend = 0.5f;
/** The plan is rebuilt when the terrain moves this far (cm, deg) from the one it was built on. */
constexpr float kReplanCm = 0.5f;
constexpr float kReplanDeg = 0.5f;

/**
 * The per-axle gait lifts both wheels of an axle at once, which works
 * only this close to square (deg).
 */
constexpr float kPerAxleMaxApproachDeg = 10.0f;

/** One wheel, as the detection sees it. */
struct TerrainWheel {
  std::string name;
  /** Wheel centre, world (cm). */
  Vec3d centre = Vec3d{};
  float radius_cm = 10.0f;
  float tyre_width_cm = 6.0f;
  float contact_width_cm = 6.0f;
  /** On the front axle: the edge distance is measured from these. */
  bool front = false;
};

/**
 * How deep the far side must be for the robot to end a crossing wholly on it: its wheel centres'
 * extent across the edge -- Wheelbase cos(a) + Track |sin(a)| at approach angle a -- plus Extra
 * (the rear tyre, the clearance the crossing ends with past the edge, and a margin).
 */
struct FarDepthNeed {
  /** From the rearmost a rear wheel reaches to the farthest a front one does, fore/aft (cm). */
  float wheelbase_cm = 0.0f;
  /** Across the outermost wheel centres (cm). */
  float track_cm = 0.0f;
  float extra_cm = 0.0f;

  bool is_set() const { return wheelbase_cm > 0.0f || extra_cm > 0.0f; }
  float at(float approach_deg) const;
};

/** What the detection works from. */
struct TerrainFitInput {
  /** The chassis' horizontal centre and unit heading, world. */
  Vec2d origin = Vec2d{};
  Vec2d heading = Vec2d(1.0, 0.0);
  /** Every wheel, measured. */
  std::vector<TerrainWheel> wheels;

  float detect_range_cm = 350.0f;
  float min_step_height_cm = 2.0f;
  float max_step_height_cm = 22.0f;
  float max_approach_deg = 35.0f;
  float max_surface_slope_deg = 8.0f;
  float max_edge_residual_cm = 1.5f;
  float max_plane_rms_cm = 0.5f;
  float max_plane_residual_cm = 1.5f;
  float far_fit_depth_cm = 120.0f;

  /** Unset: the far depth is measured but not checked. */
  FarDepthNeed far_depth_need;

  /**
   * Check that the robot stands on the near surface, every wheel short of the edge: before a
   * crossing. A look again on the approach, with legs already moving, does not.
   */
  bool check_wheels = true;

  /** The detection limits from the controller's tuning. */
  void set_tuning(const Tuning &tuning);
};

/** One scan lane, for logs and tests. */
struct TerrainLane {
  /** Across the heading from the origin (cm, +Y). */
  float offset_cm = 0.0f;
  /**
   * Its first edge was found, at edge_at_cm along the heading from the
   * origin; and it was used for the edge line.
   */
  bool edge = false;
  bool used = false;
  float edge_at_cm = 0.0f;
  /**
   * Its far side ends at a second edge, far_depth_cm past the edge line;
   * else it was seen that deep.
   */
  bool second_edge = false;
  float far_depth_cm = 0.0f;
};

struct TerrainFitReport {
  std::vector<TerrainLane> lanes;
  /** Calls of the surface function. */
  int traces = 0;
  /** The lane left out of the edge line, or kNone. */
  int dropped_lane = kNone;
  /** Along the heading, from the front wheel nearest the edge to it (cm). */
  float edge_distance_cm = 0.0f;
  /** The far depth the robot needs at this approach angle (cm), 0 when not checked. */
  float needed_far_depth_cm = 0.0f;
  /** Half the scan's width to the outermost tyre edges (cm). */
  float track_half_width_cm = 0.0f;
};

/**
 * Find the curb ahead: two planes and a straight edge between them. surface_at(p, z) gives the
 * height of the topmost surface over the world point p, false where there is none. False, with why,
 * when there is no step this detection can describe: none in range, a slope or a ramp rather than a
 * face, an edge that is not straight or too far off square, a step too small or too large somewhere
 * along the robot's footprint or changing sign, a surface that is not a plane or too steep, a far
 * side too shallow, or a robot not standing on the near side (check_wheels). True with a far depth
 * below the need is a crossing that may start but must confirm the rest on the way
 * (far_depth_verdict). out_why then describes what it found.
 */
bool fit_terrain(const TerrainFitInput &in,
                 const std::function<bool(const Vec2d &, double &)> &surface_at,
                 Terrain &out_terrain, std::string &out_why,
                 TerrainFitReport *out_report = nullptr);

/**
 * Every wheel on the near surface or above it -- none more than kWheelOnPlaneCm below, at least
 * kMinWheelsOnPlane on it -- and short of the edge. False, naming the wheel, when the robot stands
 * across a step (or in a hole).
 */
bool check_wheels_on_near(const Terrain &terrain, std::span<const TerrainWheel> wheels,
                          const Vec2d &heading, std::string &out_why);

/**
 * What a terrain's far depth allows: enough for the crossing; a start that has to confirm the rest
 * on the approach; too shallow (a second edge seen short of the need); or too little in view to
 * start.
 */
enum class FarDepth : std::uint8_t {
  ENOUGH,
  PENDING,
  TOO_SHALLOW,
  OUT_OF_VIEW,
};
FarDepth far_depth_verdict(const Terrain &terrain, float needed_cm, std::string *out_why = nullptr);

// --- contact geometry -------------------------------------------------------------

/**
 * A wheel's flat contact width (cm) from LegSpec's two widths: its
 * contact_width_cm where that is set (> 0), else the tyre's whole width.
 */
float contact_width(float tyre_width_cm, float contact_width_cm);

/**
 * rho: how high a wheel's centre stands over the plane point straight below it, the wheel resting
 * on a plane of gradient and rolling along roll_direction (world xy): R sqrt(1 + (g.f)^2) +
 * (contact_width / 2) |g.a|, a the axle. Exact for a cylinder of that width with a level axle.
 */
double wheel_centre_height(double radius_cm, double contact_width_cm, const Vec2d &gradient,
                           const Vec2d &roll_direction);

/**
 * The lowest a lifted wheel's centre may be at centre (world xy) without its rim touching the
 * terrain: the most, over its footprint (2R along roll_direction by tyre_width_cm across), of the
 * surface plus the rim's height over its bottom there, sqrt(R^2 - u^2) at u along the rolling
 * direction. The higher side is taken dilation_cm further towards the lower one (a climb's curb top
 * over its face, a descent's top past its lip), so a wheel clearing this also keeps dilation_cm
 * from the corner sideways. Sampled at 9 points along and 3 across, and exactly where each line of
 * samples crosses the dilated corner. Add the swing clearance to get the height to carry it at.
 */
double clearance_height(const Terrain &terrain, const Vec2d &centre, const Vec2d &roll_direction,
                        double radius_cm, double tyre_width_cm, double dilation_cm);

/** clearance_height of one wheel over one terrain, for one who asks it at many places: what does not
 *  turn on the place is worked out once. */
class WheelClearance {
public:
  WheelClearance() = default;
  WheelClearance(const Terrain &terrain, const Vec2d &roll_direction, double radius_cm,
                 double tyre_width_cm, double dilation_cm);
  /** The same to the last bit, with its centre at centre (world xy); terrain is that it was made
   *  for. */
  double at(const Terrain &terrain, const Vec2d &centre) const;

private:
  double over_line(const Terrain &terrain, const Vec2d &line) const;

  Vec2d fw_ = Vec2d(1.0, 0.0);
  /** Its lines of points, from the middle one: how many, and where. */
  int across_ = 1;
  Vec2d lines_[3];
  double r_ = 0.0;
  /** The rim's height over the wheel's bottom in its middle. */
  double middle_ = 0.0;
  /** The edge's normal along the rolling direction. */
  double nf_ = 0.0;
  bool climb_ = true;
  double boundary_ = 0.0;
  /** Both surfaces slope less along it than the rim falls away (over_line). */
  bool shallow_ = false;
  /** Further than this (cm) from the dilated corner, all of its footprint is on one side of it. */
  double line_reach_ = 0.0;
  double reach_ = 0.0;
};

// --- the legacy profile, and the approach's second looks -------------------------

/**
 * A profile's legacy fields from a terrain: the step at the centreline, the front wheel nearest the
 * edge's distance to it along the heading, the skew of a front track at the approach angle; the
 * terrain itself.
 */
void fill_legacy_profile(const Terrain &terrain, std::span<const TerrainWheel> wheels,
                         const Vec2d &origin, const Vec2d &heading, ProfileSpec &out_profile);

/**
 * The terrain a profile without one stands for: level ground at ground_z and step_height_cm above
 * it beyond an edge through edge_point square to heading. Its far depth is unknown (0, not
 * observed).
 */
Terrain level_terrain(double ground_z, double step_height_cm, const Vec2d &edge_point,
                      const Vec2d &heading);

/** How far one terrain is from another, at the first one's edge point. */
struct TerrainChange {
  /**
   * The second's edge line from the first's edge point (cm), and the
   * angle between their normals (deg).
   */
  double edge_cm = 0.0;
  double edge_deg = 0.0;
  /** Each surface's height there (cm) and the angle between its gradients (deg). */
  double near_cm = 0.0;
  double near_deg = 0.0;
  double far_cm = 0.0;
  double far_deg = 0.0;

  double max_cm() const { return max3(edge_cm, near_cm, far_cm); }
  double max_deg() const { return max3(edge_deg, near_deg, far_deg); }
  std::string describe() const;
};
TerrainChange compare_terrain(const Terrain &from, const Terrain &to);

/**
 * From moved weight of the way to To: the edge, both planes and the step; the approach angle
 * against heading. The far depth is the better knowledge of the two: a second edge seen by either
 * (the nearer, when both saw one), else the deeper view.
 */
Terrain blend_terrain(const Terrain &from, const Terrain &to, double weight, const Vec2d &heading);

/** The approach angle (deg) of an edge normal against a heading. */
double approach_angle_deg(const Vec2d &heading, const Vec2d &edge_normal);

} // namespace rammp::curb
