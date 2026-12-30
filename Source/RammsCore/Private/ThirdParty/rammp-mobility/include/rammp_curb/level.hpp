#pragma once

#include <span>
#include <vector>

#include "rammp_curb/terrain.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"

/**
 * The curb controller's level base, as plain C++ fed made-up numbers so each
 * piece can be tested on its own.
 *
 * Every support leg takes its height from the plane under its own wheel -- the near surface before
 * its axle crosses, the far one after -- so the chassis stays level whatever the two surfaces do.
 * The gait plans its chassis height over a reference that follows the terrain under the wheels
 * (terrain_offsets): on level ground that reference is the ground the crossing began on, and every
 * leg's height is what a level-ground plan gives it; on a slope each leg differs from that by how
 * far its own wheel's ground is above or below the others'. A gentle attitude loop (AttitudeLoop)
 * trims what the legs' servos and the drive wheels' extra press leave, as a pure rotation of the
 * support legs about their middle; a per-surface bias (PlaneBias) takes up how far the planted
 * wheels sit off the planes the detection found.
 */
namespace rammp::curb {

/** The base is level within this (deg): the level-in is done, and the first lift may begin. */
constexpr float kLevelInToleranceDeg = 1.0f;
/** The base must be level before any wheel comes this close to its edge (cm, across the edge). */
constexpr float kLevelBeforeEdgeCm = 30.0f;
/** The level-in is planned to be done this far (cm) short of that ... */
constexpr float kLevelInMarginCm = 5.0f;
/** ... allowing this long (s) beyond the time it is predicted to take. */
constexpr float kLevelInSpareSeconds = 0.3f;
/** A level-in that is late is held this far (cm) short of the line. */
constexpr float kLevelCapMarginCm = 1.0f;
/**
 * The longest a level-in is taken to need when planning where the legs start to follow the terrain
 * (s): the plan checks the legs reach from that far out, so the level-in may start anywhere after
 * it.
 */
constexpr float kLevelInPlanSeconds = 1.5f;

/**
 * Descending, a lifted wheel is carried clear of the terrain over its own footprint and this far
 * (cm) beyond it: the high side it is leaving may rise towards the lip, but nothing ahead rises
 * sharply.
 */
constexpr float kDescentSwingLookCm = 12.0f;

/**
 * The plane bias follows the planted wheels with this time constant (s)
 * and stays within this (cm).
 */
constexpr float kPlaneBiasSeconds = 0.5f;
constexpr float kMaxPlaneBiasCm = 1.5f;
/**
 * A bias following what the terrain traces find (no wheel there to say) follows it with this time
 * constant (s): the traces see the surface itself, several at once, with no load to settle.
 */
constexpr float kPlaneBiasFollowSeconds = 0.1f;
/**
 * A planted wheel's bottom is counted towards its plane's bias only this
 * far (cm) off it either way.
 */
constexpr float kPlaneBiasSampleCm = 1.5f;
/**
 * A surface's bias moves only while at least this many wheels stand on it: two corner wheels alone
 * may both be carrying nothing, floating a few millimetres up, and a bias that followed them would
 * lift their legs' targets and float them further. (Fewer do where their legs' loads say that they
 * carry: Curb.BiasLoadedWheels.)
 */
constexpr int kMinWheelsForBias = 3;

/** The attitude loop reads the measured attitude low-passed over this (s). */
constexpr float kAttitudeFilterSeconds = 0.05f;
/** The attitude loop's integral runs only on at least this many planted wheels. */
constexpr int kMinPlantedForIntegral = 3;

/**
 * A 4-bar crank read at most this far (rad) past an end of its range is
 * taken to be at that end: a servo pressed a hair past its stop.
 */
constexpr float kCrankReadingToleranceRad = 0.02f;

/** Error less the band either side of zero; 0 inside it. */
float deadband(float error, float band);

/**
 * The attitude loop: a PI controller on the base's attitude error, as a correction
 * (deg) the support legs apply as a pure rotation (attitude_offsets).
 * Error is measured less planned (deg; X pitch, positive nose up; Y roll,
 * positive +Y up): a nose-up error gives a positive pitch correction, which
 * retracts the front legs, and the nose drops.
 *
 * correction = clamp(integral, +-Max) + Kp e, the integral moving by Ki e dt only while integrate,
 * e the error less the deadband; the whole clamped to +-Max too. No height integral: the chassis
 * height is the plan's.
 */
class AttitudeLoop {
public:
  void reset() { *this = AttitudeLoop(); }

  /** One tick of dt; returns the correction (deg). */
  Vec2d tick(const Vec2d &error_deg, float dt, bool integrate, float kp, float ki,
             float deadband_deg, float max_deg);

  Vec2d get_correction() const { return correction_; }
  Vec2d get_integral() const { return integral_; }
  /** The same for a robot whose other end is its front: nose down is nose up. */
  AttitudeLoop turned_about() const {
    AttitudeLoop out;
    out.integral_ = integral_ * -1.0;
    out.correction_ = correction_ * -1.0;
    return out;
  }

private:
  Vec2d integral_ = Vec2d{};
  Vec2d correction_ = Vec2d{};
};

/**
 * Each leg's height change (cm, chassis frame, up positive) for an attitude correction (deg; X
 * pitch, Y roll): x tan(pitch) + y tan(roll) at its wheel (leg_xy, chassis cm: x forward, y towards
 * +Y), less the mean of that over the support legs -- a pure rotation about their middle, which
 * leaves the chassis' height where it was. 0 for a leg not in support.
 */
void attitude_offsets(std::span<const Vec2d> leg_xy, std::span<const bool> support,
                      const Vec2d &correction_deg, std::span<float> out);

/**
 * How far a surface sits from the plane the detection found, as its planted wheels see it: the
 * lowest of their bottoms' heights off it, each taken within kPlaneBiasSampleCm, followed with time
 * constant kPlaneBiasSeconds and kept within kMaxPlaneBiasCm. Held while fewer than Least wheels
 * stand on it. The lowest, not a middle: six stiff legs share the load by millimetres, and a wheel
 * carrying little floats a few millimetres over its surface -- never under it.
 */
class PlaneBias {
public:
  void reset() { bias_ = 0.0f; }
  void tick(std::span<const float> residuals_cm, float dt, int least = kMinWheelsForBias);
  /**
   * While too few wheels stand on the surface to say (Tick holds), how far the terrain traces find
   * it off its plane (cm), followed with time constant kPlaneBiasFollowSeconds and kept within
   * kMaxPlaneBiasCm.
   */
  void follow(float offset_cm, float dt);
  float get() const { return bias_; }

private:
  float bias_ = 0.0f;
};

/** One wheel, for its drive role. */
struct DriveWheel {
  WheelDrive role = WheelDrive::FALLBACK;
  /** Which side of the robot (LegSpec::wheel.position.y() > 0). */
  bool plus_y = false;
  /** On the ground, carrying: where its step wants it, and in contact. */
  bool planted = false;
};

/**
 * Which wheels are driven, per side: a Main wheel while it is planted; a Fallback wheel while a
 * Main wheel on its own side is not (or its side has none); an Assist wheel throughout (on the
 * ground it drives, lifted it is spun at ground speed, so it lands without a jolt); a Passive one
 * never.
 */
void drive_roles(std::span<const DriveWheel> wheels, std::span<bool> out_driven);

/**
 * How much higher (cm, never negative) a lifted wheel at chassis (x, y) must be carried, on a
 * chassis pitched pitch_rad (nose up) and rolled roll_rad (+y up), to stay as high over the ground
 * as it would on a level one: the tilt lowers it by x sin(pitch) + y sin(roll) where that is
 * negative. A tilt that raises it is not taken off.
 */
float swing_tilt_raise(float x, float y, float pitch_rad, float roll_rad);

/** One wheel, for the terrain the legs follow. */
struct TerrainLeg {
  /** Its centre (world xy), where its height is taken. */
  Vec2d xy = Vec2d{};
  /** On the far surface, or headed for it; else on the near one. */
  bool far_side = false;
  double radius_cm = 10.0;
  double contact_width_cm = 6.0;
  /** The direction it rolls in (world xy). */
  Vec2d roll_direction = Vec2d(1.0, 0.0);
};

/**
 * The terrain under the wheels, in the plan's level-ground terms. Each wheel's level is 0 on the
 * near surface and step_height_cm on the far one; the reference D is the mean over the wheels of
 * how far their surface (plus its bias: bias_cm X near, Y far) lies above ground_z plus their
 * level. A level-ground plan's chassis height H is then ground_z + H + D in the world. Out gets
 * each wheel's offset: how much higher (cm) its leg's wheel centre sits in the chassis frame than
 * the level-ground plan puts it -- its surface's height over the reference, plus rho less its
 * radius (wheel_centre_height). On level ground at ground_z every offset is 0 and so is D. Returns
 * D.
 */
double terrain_offsets(const Terrain &terrain, std::span<const TerrainLeg> legs, double ground_z,
                       double step_height_cm, const Vec2d &bias_cm, std::span<double> out);

/** The surface a wheel follows: the near or far plane at xy. */
double surface_height(const Terrain &terrain, bool far_side, const Vec2d &xy);

/**
 * The lowest a lifted wheel's centre may be carried along path (world xy) without its rim touching
 * the terrain: the most of clearance_height over the path. Add the swing clearance for the height
 * to carry it at.
 */
double path_clearance_height(const Terrain &terrain, std::span<const Vec2d> path,
                             const Vec2d &roll_direction, double radius_cm, double tyre_width_cm,
                             double dilation_cm);

/**
 * A 4-bar leg's wheel centre (chassis x-z, cm) from its crank reading. A reading up to
 * tolerance_rad past an end of crank_range, where the linkage does not close, is taken at that end
 * (out_clamped). False when it does not close at the reading and the reading is not within the
 * tolerance of an end. out_crank is the angle used.
 */
bool measure_four_bar_crank(const linkage::FourBarSpec &spec, float crank, float tolerance_rad,
                            Vec2d &out_wheel, float &out_crank, bool &out_clamped);

/**
 * A path for the chassis' height through a corridor sampled evenly along its travel: Bands (cm;
 * least, most at each sample), moving no more than rate (cm) from one sample to the next. Forward,
 * then backward interval propagation finds the heights at each sample from which every band before
 * and after can be kept; then a pass forward keeps as near wish (cm, at each sample; no number:
 * hold the height before) as that lets it. False when no such path exists, out_stuck the sample
 * where the propagation ran dry.
 */
bool corridor_path(std::span<const Vec2d> bands, std::span<const double> wish, double rate,
                   std::vector<float> &out_path, int &out_stuck);

/** What the controller keeps between ticks for the level base. */
struct LevelState {
  AttitudeLoop attitude;
  /** Each surface's bias: the near one, the far one. */
  PlaneBias near_bias;
  PlaneBias far_bias;
  /**
   * The measured attitude (deg; X pitch, Y roll), low-passed over
   * kAttitudeFilterSeconds, for the attitude loop.
   */
  Vec2d filtered_attitude_deg = Vec2d{};
  bool filter_seeded = false;
  /**
   * The attitude loop runs: from the first tick of the level-in on which every support leg's
   * command had caught up with where the terrain wants it. Before, the base holds the stance the
   * robot drove up in, or is on its way from it, and a correction would only chase that.
   */
  bool attitude_active = false;
  /**
   * The level-in is done: the base has been brought level from the
   * stance the robot drove up in, and the first lift may begin.
   */
  bool levelled = false;

  void reset() { *this = LevelState(); }
  Vec2d get_bias() const { return Vec2d(near_bias.get(), far_bias.get()); }
  /** The same for a robot whose other end is its front, going over the edge the other way. */
  LevelState turned_about() const;
  /**
   * A re-plan on surfaces re-fitted to what the terrain traces found (cm; X near, Y far; 0 where a
   * surface was not re-fitted) has been adopted: a re-fitted surface's plane is now where the
   * traces measured it, so its bias starts again from 0 -- and follows its planted wheels, or the
   * traces, from there -- whatever it had reached against the old plane. (Moving the old bias by
   * the re-fit instead keeps it right only where it had already caught up with the surface; one
   * still catching up, or held at kMaxPlaneBiasCm, would be left wrong by the rest.)
   */
  void refitted(const Vec2d &refit_cm) {
    if (!nearly_zero(refit_cm.x(), 1e-3)) {
      near_bias.reset();
    }
    if (!nearly_zero(refit_cm.y(), 1e-3)) {
      far_bias.reset();
    }
  }

  /**
   * One tick of the attitude loop: measured_deg (pitch, roll) low-passed over
   * kAttitudeFilterSeconds (seeded on the first tick), then, while the loop runs (attitude_active),
   * the correction (deg) of AttitudeLoop with the tuning's gains, deadband and clamp, against a
   * planned attitude planned_deg, its integral moving only while integrate. 0 while the loop does
   * not run.
   */
  Vec2d tick_attitude(const Vec2d &measured_deg, const Vec2d &planned_deg, float dt, bool integrate,
                      const Tuning &tuning);

  /**
   * One tick of the level-in, once it is under way (under_way: the first Prepare has begun). The
   * attitude loop starts on the first tick on which every support leg's command has caught up with
   * its target (caught_up): what the legs alone leave -- servo sag, the drive wheels' preload
   * rocking the robot, error in the planes -- is the loop's to trim, and the level-in could not
   * finish without it. The level-in is done once, with the loop running and the commands caught up,
   * the filtered attitude is within kLevelInToleranceDeg. True on the tick it is done.
   */
  bool tick_level_in(bool under_way, bool caught_up);
};

/**
 * Where the level-in starts: how far (cm, along the heading) the lead wheel is still short of its
 * edge -- the line kLevelBeforeEdgeCm short of the edge across it, at approach_deg, plus
 * level_in_margin_cm, plus the distance covered at speed_cm_s over the level-in's seconds,
 * kLevelInSpareSeconds and kDriveLagSeconds (the chassis running on behind its command, which
 * late_level_speed allows for: a level-in done on time then never has it brake).
 */
float level_in_start_cm(float seconds, float speed_cm_s, float approach_deg);

/**
 * The speed cap on a level-in that is late (cm/s). The lead wheel is distance_cm short of its edge
 * along the heading; the line it must not pass before the base is level is kLevelBeforeEdgeCm from
 * the edge (across it, at approach_deg), less kLevelCapMarginCm. The level-in starts gate_cm
 * further on (0 once it has started) and takes seconds from there. The cap is the speed that
 * reaches the line no sooner than the level-in is done, and never more than the braking curve to
 * the line at deceleration: on time it does not bind; late, the robot slows; past the line it is 0,
 * and a robot not yet level goes no nearer the edge.
 *
 * The chassis runs lag_seconds behind its drive command (first order), at speed_cm_s now: the room
 * to the line is taken less what it covers past wherever its command stops (lag_braking_distance),
 * as at the commit point, so that braked on it the chassis comes to rest at the line, not
 * lag_seconds of its speed past it.
 */
float late_level_speed(float distance_cm, float approach_deg, float gate_cm, float seconds,
                       float deceleration, float speed_cm_s, float lag_seconds);

} // namespace rammp::curb
