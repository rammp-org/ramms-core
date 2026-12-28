#pragma once

#include <cstdint>
#include <functional>
#include <span>
#include <string>
#include <vector>

#include "rammp_curb/types.hpp"
#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/small_vector.hpp"

/**
 * The curb controller's robot model, as plain C++ fed made-up robots so each
 * piece can be tested on its own.
 *
 * What the gait needs to know of the robot beyond each leg's own kinematics: where each corner
 * 4-bar carries its wheel fore/aft as it raises it (a table over its crank), where each centre
 * 5-bar can put its wheel (a grid over its knee-limited reach, from the leg's own reachability
 * test), where the centre of mass is with the legs where they are (a fixed centre of mass at the
 * legs' zero pose, moved by the mass each leg carries with its wheel), the belly plate, and how far
 * inside the wheels on the ground the robot stands.
 *
 * Stability is two-dimensional. The wheels on the ground span a support polygon, the convex hull of
 * their contact points; the centre of mass projects straight down (gravity) into the plane; the
 * margin is how far inside the hull it is (negative outside). A robot speeding up or braking at a,
 * its centre of mass h over the ground, shifts its zero-moment point h a / g against the
 * acceleration; the dynamic margin is the least over braking at Deceleration and speeding up at
 * Acceleration.
 */
namespace rammp::curb {

/** Standard gravity (cm/s^2). */
constexpr double kGravityCmS2 = 980.665;

/** Samples (intervals) a 4-bar's table takes over its crank range. */
constexpr int kFourBarTableSamples = 256;

/** A 5-bar's reach grid: fore/aft and height steps (cm). */
constexpr double kFiveBarGridXStepCm = 1.0;
constexpr double kFiveBarGridZStepCm = 0.25;

/**
 * Within this angle (deg) of parallel to the ground, a wheel's axle puts its contact part way from
 * the middle of its tread to the rim nearer the ground (wheel_contact).
 */
constexpr double kRimContactRampDeg = 1.0;

/**
 * A corner 4-bar's wheel centre (chassis x-z, cm) over its crank range, tabulated against the
 * wheel's height: the fore/aft position a height puts the wheel at, and the crank angle that holds
 * it there, by linear interpolation between kFourBarTableSamples + 1 cranks evenly over
 * crank_range.
 */
class FourBarTable {
public:
  /**
   * False, leaving the table empty, when the linkage does not close at one of the cranks sampled or
   * the height is not monotonic in the crank across the range.
   */
  bool build(const linkage::FourBarSpec &spec, int samples = kFourBarTableSamples);

  bool is_valid() const { return count(z_cm_) >= 2; }

  /** Its lists are of one length, of numbers, and its heights rise: false for one read from a file
   *  that is damaged. */
  bool is_whole() const;

  /** The least and most wheel heights (cm). */
  Vec2d height_range() const;

  /** The wheel's fore/aft position (cm) at height, held at an end of the range beyond it. */
  double x_at(double height) const;

  /** The crank angle (rad) at height, held at an end beyond it. */
  double crank_at(double height) const;

  /**
   * Each of its fields, given to each in turn: for writing it to a file and
   * back (a plan's input kept, and planned again elsewhere).
   */
  void fields(const auto &each) {
    each(z_cm_);
    each(x_cm_);
    each(crank_);
  }

private:
  double interpolate(const std::vector<double> &values, double height) const;

  /** By height, rising. */
  std::vector<double> z_cm_;
  std::vector<double> x_cm_;
  std::vector<double> crank_;
};

/**
 * A centre 5-bar's reach: a grid of cells XStep apart fore/aft and ZStep apart in height (cm,
 * chassis frame) over the box it is built on, each reachable or not by the leg's own test -- for a
 * leg on the robot, its controller's own test, which bounds the knees (linkage::FiveBarSpec's
 * distal_range_a/B) and the hips' motor ranges.
 */
class FiveBarGrid {
public:
  /**
   * Test every cell centre of the box XRange x ZRange (cm, least and
   * most) with reachable(x, z).
   */
  void build(const std::function<bool(double x, double z)> &reachable, const Vec2d &x_range,
             const Vec2d &z_range, double x_step = kFiveBarGridXStepCm,
             double z_step = kFiveBarGridZStepCm);

  bool is_valid() const { return num_x_ > 0 && num_z_ > 0; }

  /** It has the cells its size says, on steps that are some: false for one read from a file that is
   *  damaged. */
  bool is_whole() const {
    return num_x_ >= 0 && num_z_ >= 0 &&
           cells_.size() ==
               static_cast<std::uint64_t>(num_x_) * static_cast<std::uint64_t>(num_z_) &&
           is_finite(origin_) && is_finite(x_step_) && is_finite(z_step_) && x_step_ > 0.0 &&
           z_step_ > 0.0;
  }

  /** The cell nearest (x, z) is reachable; outside the grid, no. */
  bool contains(double x, double z) const;

  /**
   * The least and most reachable heights (cm) in the column nearest x;
   * least > most where none is.
   */
  Vec2d height_range_at(double x) const;

  /**
   * The least and most reachable fore/aft positions (cm) in the row
   * nearest z; least > most where none is.
   */
  Vec2d x_range_at(double z) const;

  /** How many cells are reachable. */
  int count_reachable() const;

  /** Each of its fields, given to each in turn, as the table's. */
  void fields(const auto &each) {
    each(cells_);
    each(origin_);
    each(x_step_);
    each(z_step_);
    each(num_x_);
    each(num_z_);
  }

private:
  bool cell(int i, int j) const { return cells_[j * num_x_ + i]; }

  std::vector<bool> cells_;
  Vec2d origin_ = Vec2d{};
  double x_step_ = kFiveBarGridXStepCm;
  double z_step_ = kFiveBarGridZStepCm;
  int num_x_ = 0;
  int num_z_ = 0;
};

/** One leg of the model. */
struct ModelLeg {
  LegKind kind = LegKind::FOUR_BAR;
  Axle axle = Axle::FRONT;
  /** Across the chassis (cm, +Y), the wheel's Position.y(). */
  double y = 0.0;
  double radius_cm = 10.0;
  /**
   * How wide its tread touches the ground across its axle (cm):
   * rammp::curb::contact_width of the leg's tyre and contact widths.
   */
  double contact_width_cm = 0.0;
  /** The mass (kg) that moves with the wheel (LegSpec::moving_mass_kg). */
  double moving_mass_kg = 0.0;
  /**
   * The wheel centre (chassis x-z, cm) at the leg's zero pose: a 4-bar's crank at 0, a 5-bar's hips
   * at 0. The centre of mass is reckoned from there.
   */
  Vec2d zero_pose = Vec2d{};
  /** The direction the wheel rolls in, in the chassis frame (unit x-y). */
  Vec2d roll_direction = Vec2d(1.0, 0.0);
  /** A 4-bar's table. */
  FourBarTable four_bar;
};

/**
 * The seat mechanism of the model (SeatSpec), as the stability
 * checks see it: lumps that move with the platform's pivot.
 */
struct ModelSeat {
  bool has = false;
  /**
   * The pivot at the zero pose (chassis x-z, cm): center_of_mass is
   * reckoned with the seat there, level.
   */
  Vec2d zero_pivot = Vec2d{};
  /**
   * The mechanism's lump at the pivot and the rider's payload_offset
   * from it in the platform's frame (kg, cm).
   */
  double mechanism_mass_kg = 0.0;
  double payload_mass_kg = 0.0;
  Vec2d payload_offset = Vec2d{};
  /**
   * The height the crossing holds the pivot at and the fore/aft it
   * can be held at there (cm; min > max: none).
   */
  double height_cm = 0.0;
  Vec2d x_range = Vec2d(1.0, 0.0);
  /**
   * The most the platform pitches against the chassis (rad), and
   * whether it pitches at all (a tilt motor).
   */
  double max_pitch_rad = 0.0;
  bool tilts = false;
  double shift_speed_cm_s = 0.0;
  /** SeatSpec::aft_speed_up_cm_s, fore_slow_down_cm_s and shift_accel_cm_s2. */
  double aft_speed_up_cm_s = 0.0;
  double fore_slow_down_cm_s = 0.0;
  double shift_accel_cm_s2 = 0.0;
  double moving_mass_kg() const { return mechanism_mass_kg + payload_mass_kg; }
  bool shifts() const { return has && x_range.x() < x_range.y(); }
};

/** The robot, as the stability checks and the planner see it. */
struct RobotModel {
  std::vector<ModelLeg> legs;
  ModelSeat seat;
  /**
   * The centre of mass (chassis frame, cm) with every leg at its zero pose -- and the seat, its
   * rider with it, at its zero pose, level: where the seat stands elsewhere, center_of_mass_at with
   * the seat.
   */
  Vec3d center_of_mass = Vec3d{};
  /**
   * The whole robot's mass (kg); 0 leaves the centre of mass fixed at
   * center_of_mass whatever the legs do.
   */
  double mass_kg = 0.0;
  /**
   * Half the belly plate (cm, X fore/aft, Y across) about the chassis
   * origin, and its underside's height over the origin (cm).
   */
  Vec2d belly_half_extent = Vec2d{};
  double belly_underside_cm = 0.0;

  /**
   * The centre of mass (chassis frame, cm) with each leg's wheel centre at wheel_xz[i] (chassis
   * x-z, cm): center_of_mass plus, for each leg, moving_mass_kg / mass_kg of how far its wheel is
   * from its zero pose. The seat at its zero pose: a robot with a seat that moves takes the
   * overload below.
   */
  Vec3d center_of_mass_at(std::span<const Vec2d> wheel_xz) const;

  /**
   * The same with the seat's pivot at seat_pivot (chassis x-z, cm) and the platform pitched
   * seat_pitch_rad against the chassis (nose up): the mechanism's lump moves with the pivot, the
   * rider's with it and round it. The seat at its zero pose, level, is the plain one.
   */
  Vec3d center_of_mass_at(std::span<const Vec2d> wheel_xz, const Vec2d &seat_pivot,
                          double seat_pitch_rad) const;

  /**
   * Points over the belly plate (chassis x-y, cm): Along x across of
   * them, evenly from one edge to the other.
   */
  void belly_points(std::vector<Vec2d> &out, int along = 5, int across = 3) const;
};

/**
 * The centre of mass a tuning sets (chassis frame, cm): center_of_mass, its X taken from the
 * deprecated center_of_mass_x while center_of_mass.x() is 0.
 */
Vec3d tuned_center_of_mass(const Tuning &tuning);

/**
 * Half the belly plate: Tuning.chassis_half_extent, either axis 0 taken from
 * the corner legs -- their crank pivots fore/aft, their wheels across.
 */
Vec2d belly_half_extent_of(std::span<const LegSpec> legs, const Tuning &tuning);

/**
 * The model of the robot legs and tuning describe. five_bar_zero_poses holds, for each 5-bar leg
 * (in legs order; ignored for a 4-bar), its zero pose: its wheel centre with both hips at 0
 * (chassis x-z, cm). False, with why, when a mass is negative, the legs' moving masses add up to
 * the robot's or more, or a leg that carries mass has no zero pose (a 4-bar that does not close at
 * crank 0), or a 4-bar's table cannot be built.
 */
bool build_robot_model(std::span<const LegSpec> legs, const Tuning &tuning,
                       std::span<const Vec2d> five_bar_zero_poses, RobotModel &out,
                       std::string &out_reason);

/**
 * The signed distance (cm) from p to the boundary of the convex hull of points: positive inside,
 * negative outside (the least, over the hull's edges, of p's distance from the edge's line,
 * positive on the hull's side). Points closer than 1e-6 cm count once. With fewer than three points
 * off one line the hull is a segment or a point, and the margin is minus p's distance from it (0 at
 * best); with none, the lowest double.
 */
double hull_margin(std::span<const Vec2d> points, const Vec2d &p);

/**
 * hull_margin's hull of Points, built once to measure many points
 * against (margin(P) is hull_margin(Points, P)).
 */
struct SupportHull {
  explicit SupportHull(std::span<const Vec2d> points);
  double margin(const Vec2d &p) const;

private:
  /** The points, sorted, closer than 1e-6 cm counted once. */
  SmallVector<Vec2d, 16> unique_;
  /** Three or more off one line: each edge's start and inward normal. */
  bool polygon_ = false;
  SmallVector<Vec2d, 16> edge_from_;
  SmallVector<Vec2d, 16> edge_normal_;
};

/**
 * How far (cm) the zero-moment point moves from under the centre of mass of a robot accelerating at
 * accel_cm_s2 with its centre of mass height_cm over the ground: h a / g, against the acceleration.
 */
double zmp_shift_cm(double height_cm, double accel_cm_s2);

/**
 * The stability margin of a robot that may brake or speed up along heading (unit, x-y): the least
 * hull_margin of its zero-moment point, com_xy - (height_cm / g) a heading, for a = +acceleration
 * (speeding up, the point moves back) and a = -deceleration (braking, it moves forward).
 */
double dynamic_margin(std::span<const Vec2d> points, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration);
/** The same over a hull built once. */
double dynamic_margin(const SupportHull &hull, const Vec2d &com_xy, double height_cm,
                      const Vec2d &heading, double acceleration, double deceleration);

/**
 * Where a wheel touches a plane: the point of a cylinder of radius_cm, centred at centre, its tread
 * contact_width_cm wide along its axle (axle, 3-D, either sense), lowest against the plane of
 * gradient (dz/dx, dz/dy; the same frame) -- as MuJoCo's collision cylinders touch.
 *
 * Along the wheel's rolling direction it leans radius_cm s / sqrt(1 + s^2) towards the higher
 * ground, s the slope along it (a level axle). Across, an axle not parallel to the plane touches on
 * the rim nearer it, contact_width_cm / 2 from the middle: a level axle on a slope across it, the
 * uphill rim -- the contact the wheel-centre height rho (rammp::curb::wheel_centre_height, (w_c /
 * 2) |g . a|) assumes; a chassis rolled with the slope, the middle, R sin(slope) uphill of the
 * centre's foot. A rigid tread jumps from rim to rim as its axle passes parallel; within
 * kRimContactRampDeg of parallel the contact is taken part way, in proportion, as a tyre's give
 * spreads it, so a fitted gradient's or a measured roll's noise does not throw it across the tread.
 */
Vec3d wheel_contact(const Vec3d &centre, const Vec3d &axle, const Vec2d &gradient, double radius_cm,
                    double contact_width_cm);

/** One leg in a pose. */
struct PoseLeg {
  /** Its wheel centre (chassis x-z, cm). */
  Vec2d xz = Vec2d{};
  /** On the ground, carrying the robot. */
  bool support = false;
  /** The gradient of the ground under it (dz/dx, dz/dy, chassis frame). */
  Vec2d gradient = Vec2d{};
};

/** A pose's stability. */
struct PoseMargin {
  /** The centre of mass (cm): chassis frame for pose_margin, world for measured_margin. */
  Vec3d center_of_mass = Vec3d{};
  /** The centre of mass over the mean of the support contacts (cm). */
  double height_cm = 0.0;
  /** The margin standing still, and braking or speeding up (cm). */
  double static_cm = 0.0;
  double dynamic_cm = 0.0;
  int support = 0;
};

/**
 * The seat as measured: its pivot (chassis x-z, cm) and the platform's
 * pitch against the chassis (rad).
 */
struct MeasuredSeat {
  bool valid = false;
  Vec2d pivot = Vec2d{};
  double pitch_rad = 0.0;
};

/**
 * The stability of a pose with the chassis level, in its own frame: the centre of mass from the
 * legs' wheel centres (RobotModel::center_of_mass_at), the contact of each support wheel
 * (wheel_contact: its centre at the leg's Y, its axle level and square to its roll direction), the
 * centre of mass's height over the mean of those contacts, and the margins (hull_margin;
 * dynamic_margin along the chassis' +X). Pose holds one entry per model leg. The seat, where the
 * model has one, at its zero pose, level: a robot whose seat stands elsewhere is the overload
 * below's.
 */
PoseMargin pose_margin(const RobotModel &model, std::span<const PoseLeg> pose, double acceleration,
                       double deceleration);

/**
 * pose_margin with the seat where seat has it (a model without a seat, or
 * an invalid seat, is the plain one).
 */
PoseMargin pose_margin(const RobotModel &model, std::span<const PoseLeg> pose,
                       const MeasuredSeat &seat, double acceleration, double deceleration);

/**
 * The seat's lumps as the model carries them (ModelSeat's zero_pivot, mechanism_mass_kg,
 * payload_mass_kg, payload_offset), from the spec and the pivot at its zero pose; has set. Its
 * reach and speeds are left.
 */
void model_seat_lumps(const SeatSpec &seat, const Vec2d &zero_pivot, ModelSeat &out);

/** The chassis' pose in the world: its origin and axes (unit; Z up out of the belly). */
struct ChassisFrame {
  Vec3d origin = Vec3d{};
  Vec3d x = Vec3d(1.0, 0.0, 0.0);
  Vec3d y = Vec3d(0.0, 1.0, 0.0);
  Vec3d z = Vec3d(0.0, 0.0, 1.0);

  Vec3d to_world(const Vec3d &local) const {
    return origin + x * local.x() + y * local.y() + z * local.z();
  }
};

/**
 * The chassis frame from its measured attitude: X along forward (unit, horizontal) raised pitch_rad
 * (nose up), Y across raised roll_rad (+Y up) and squared to X, Z = X x Y; the origin where the
 * corner crank pivots' mean, pivot_mean_world, puts it, their mean in the chassis frame being
 * pivot_mean_local.
 */
ChassisFrame chassis_frame_from(const Vec3d &forward, double pitch_rad, double roll_rad,
                                const Vec3d &pivot_mean_world, const Vec3d &pivot_mean_local);

/**
 * One wheel as measured, for measured_margin: one per model leg, in its
 * order (its radius, tread and roll direction are the leg's).
 */
struct MeasuredWheel {
  /** Its centre (world, cm). */
  Vec3d centre = Vec3d{};
  bool support = false;
  /** The gradient of the surface under it (world). */
  Vec2d gradient = Vec2d{};
};

/**
 * The stability of the robot as measured, in the world: the centre of mass from each leg's measured
 * wheel centre (leg_xz, chassis x-z), placed in the world through frame, projected straight down;
 * the contacts of the support wheels (wheel_contact: their measured centres, each axle square to
 * its leg's roll direction in the chassis as frame tilts it) on the surface each stands on; the
 * centre of mass's height over their mean; the margins (dynamic_margin along heading, unit
 * horizontal). Wheels holds one entry per model leg. Support 0 when no wheel is on the ground.
 */
PoseMargin measured_margin(const RobotModel &model, const ChassisFrame &frame,
                           std::span<const Vec2d> leg_xz, std::span<const MeasuredWheel> wheels,
                           const Vec2d &heading, double acceleration, double deceleration);

/**
 * measured_margin with the seat where it is measured (a model without a seat, or an invalid
 * measure, is the plain one), and each wheel's contact in out_contacts where given
 * (measured_contacts').
 */
PoseMargin measured_margin(const RobotModel &model, const ChassisFrame &frame,
                           std::span<const Vec2d> leg_xz, std::span<const MeasuredWheel> wheels,
                           const MeasuredSeat &seat, const Vec2d &heading, double acceleration,
                           double deceleration, SmallVector<Vec3d, 8> *out_contacts = nullptr);

/**
 * What measured_margin measures against: the centre of mass (world) and each wheel's contact
 * (world; one per model leg, meaningful where it supports).
 */
void measured_contacts(const RobotModel &model, const ChassisFrame &frame,
                       std::span<const Vec2d> leg_xz, std::span<const MeasuredWheel> wheels,
                       const MeasuredSeat &seat, Vec3d &out_com,
                       SmallVector<Vec3d, 8> &out_contacts);

} // namespace rammp::curb
