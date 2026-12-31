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
#include "rammp_stability/margin.hpp"
#include "rammp_stability/robot.hpp"
#include "rammp_stability/support_hull.hpp"
#include "rammp_stability/wheel_contact.hpp"

/**
 * The curb controller's robot model, as plain C++ fed made-up robots so each
 * piece can be tested on its own.
 *
 * What the gait needs to know of the robot beyond each leg's own kinematics: where each corner
 * 4-bar carries its wheel fore/aft as it raises it (a table over its crank), where each centre
 * 5-bar can put its wheel (a grid over its knee-limited reach, from the leg's own reachability
 * test), where the centre of mass is with the legs where they are (a fixed centre of mass at the
 * legs' zero pose, moved by the mass each leg carries with its wheel), and the belly plate. How far
 * inside the wheels on the ground the robot stands is rammp_stability's, which takes this model as
 * it is.
 */
namespace rammp::curb {

// rammp_stability's, under the names they have had here.
using stability::chassis_frame_from;
using stability::ChassisFrame;
using stability::dynamic_margin;
using stability::hull_margin;
using stability::kGravityCmS2;
using stability::kRimContactRampDeg;
using stability::measured_contacts;
using stability::measured_margin;
using stability::MeasuredSeat;
using stability::MeasuredWheel;
using stability::pose_margin;
using stability::PoseLeg;
using stability::PoseMargin;
using stability::SupportHull;
using stability::wheel_contact;
using stability::zmp_shift_cm;

/** Samples (intervals) a 4-bar's table takes over its crank range. */
constexpr int kFourBarTableSamples = 256;

/** A 5-bar's reach grid: fore/aft and height steps (cm). */
constexpr double kFiveBarGridXStepCm = 1.0;
constexpr double kFiveBarGridZStepCm = 0.25;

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

  /** The same leg on a robot whose other end is its front (turned_about). */
  FourBarTable turned_about() const;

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
  friend class FourBarLookup;
  double interpolate(const std::vector<double> &values, double height) const;

  /** By height, rising. */
  std::vector<double> z_cm_;
  std::vector<double> x_cm_;
  std::vector<double> crank_;
};

/**
 * A FourBarTable's x_at, or its crank_at, the same to the last bit, for one who asks it a million
 * times a plan: the span a height lies in is reckoned from the height, not searched for.
 */
class FourBarLookup {
public:
  FourBarLookup() = default;
  static FourBarLookup x_of(const FourBarTable &table) { return {table, table.x_cm_}; }
  static FourBarLookup crank_of(const FourBarTable &table) { return {table, table.crank_}; }

  /** The height is one it knows: between the table's ends, neither among them. (None is, of a table
   *  whose heights fall anywhere, if only by rounding.) */
  bool covers(double height) const { return height > z_least_ && height < z_most_; }

  /** The wheel's fore/aft position (cm), or the crank's angle (rad), at a height it covers. */
  double at(double height) const {
    int i = first_[static_cast<int>((height - z_least_) * per_cm_)];
    while (spans_[i + 1].z <= height) {
      ++i;
    }
    while (spans_[i].z > height) {
      --i;
    }
    const Span &span = spans_[i];
    const double t = span.rise > 1e-12 ? (height - span.z) / span.rise : 0.0;
    return span.value + t * span.run;
  }

private:
  FourBarLookup(const FourBarTable &table, const std::vector<double> &values);

  /** From one of the table's heights to the next. */
  struct Span {
    double z = 0.0;
    double value = 0.0;
    double rise = 0.0;
    double run = 0.0;
  };
  /** (With the table's last height as one more, of no length.) */
  std::vector<Span> spans_;
  /** The span each of as many equal parts of the height begins in, per_cm_ parts to a cm. */
  std::vector<std::uint16_t> first_;
  double z_least_ = 1.0;
  double z_most_ = 0.0;
  double per_cm_ = 0.0;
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

  /** The same leg on a robot whose other end is its front (turned_about). */
  FiveBarGrid turned_about() const;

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

/**
 * One leg of the model: what its stability takes (its zero pose a 4-bar's crank at 0, a 5-bar's
 * hips at 0; its contact width the contact_width of the leg's tyre and contact widths), and how the
 * leg moves its wheel.
 */
struct ModelLeg : stability::Leg {
  LegKind kind = LegKind::FOUR_BAR;
  Axle axle = Axle::FRONT;
  /** A 4-bar's table. */
  FourBarTable four_bar;
};

/** The seat mechanism of the model (SeatSpec): its lumps, and how a crossing can move it. */
struct ModelSeat : stability::Seat {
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

  /** As its stability takes it: its legs are looked at, not copied. */
  operator stability::Robot() const { return {legs, seat, center_of_mass, mass_kg}; }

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
 * The seat's lumps as the model carries them (ModelSeat's zero_pivot, mechanism_mass_kg,
 * payload_mass_kg, payload_offset), from the spec and the pivot at its zero pose; has set. Its
 * reach and speeds are left.
 */
void model_seat_lumps(const SeatSpec &seat, const Vec2d &zero_pivot, ModelSeat &out);

} // namespace rammp::curb
