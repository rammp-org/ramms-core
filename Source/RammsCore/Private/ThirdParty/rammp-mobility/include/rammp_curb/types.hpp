#pragma once

#include <cstdint>
#include <string>

#include "rammp_curb/terrain.hpp"
#include "rammp_linkage/five_bar_spec.hpp"
#include "rammp_linkage/four_bar_spec.hpp"
#include "rammp_math/math.hpp"

namespace rammp::curb {

/**
 * Which wheel pair a leg belongs to, front to back.
 *
 * The robot has three axles. The per-wheel gait (the default) lifts each wheel over the step on its
 * own, as its own distance to the edge comes up; the per-axle gait lifts one whole axle at a time,
 * front to rear, while the other two carry the robot.
 */
enum class Axle : std::uint8_t {
  FRONT,
  CENTER,
  REAR,
};

/**
 * When a leg's wheel is driven during a crossing.
 *
 * A crossing drives on the main wheels and leans on the others only when it has to. Which others,
 * and when, is set per leg: a fallback wheel takes over only while the main wheel on its side is
 * off the ground, an assist wheel helps throughout, and a passive wheel is never driven.
 */
enum class WheelDrive : std::uint8_t {
  /** A main drive wheel: drives while it is planted, rolls free while it is lifted. */
  MAIN,
  /**
   * Drives throughout the crossing, alongside the main wheels and in their
   * place while they are lifted.
   */
  ASSIST,
  /**
   * Drives only while a main wheel on its own side of the robot is off the
   * ground (or its side has none); rolls free otherwise.
   */
  FALLBACK,
  /** Never driven: rolls free throughout. */
  PASSIVE,
};

/** How a leg sets its wheel's height. */
enum class LegKind : std::uint8_t {
  /** A crank-rocker leg driven by one crank motor (linkage::FourBarSpec). */
  FOUR_BAR,
  /**
   * A 5-bar leg (linkage::FiveBarSpec), which also lets the wheel move fore/aft, the way the
   * centre wheels shift weight.
   */
  FIVE_BAR,
};

/**
 * One omni wheel: where it sits on the chassis and which way it rolls.
 *
 * The roll direction is the heading the wheel drives the contact point along, which is
 * perpendicular to its spin axis in the ground plane. For a spin axis (ax, ay, 0) that is (ay, -ax)
 * -- worth stating because a robot's model file gives the axis, not the direction.
 *
 * Positions are chassis-relative and must be authored: in such a file a wheel's body often nests
 * inside a swing arm, so its pos attribute is relative to that parent (centimetres from a linkage,
 * not from the chassis) and cannot be used here.
 */
struct WheelSpec {

  /** Chassis-relative position, cm. X forward, Y to the robot's right. */
  Vec2d position = Vec2d{};

  /**
   * Heading the wheel rolls along, degrees from chassis forward towards
   * +Y (the robot's right).
   */
  float roll_direction_deg = 0.0f;
};

/**
 * One leg and the wheel on the end of it.
 *
 * Heights are wheel-centre heights in the chassis frame (cm, up positive), the same frame both
 * linkage specs use, so a support leg whose ground is at height G under its wheel, with the chassis
 * origin at height B and level, sits at G + rho - B: rho is wheel_radius_cm on level ground, a
 * little more on a slope (along the wheel, and across it by half contact_width_cm).
 */
struct LegSpec {

  /** For logs and readouts. */
  std::string name;

  Axle axle = Axle::FRONT;

  LegKind kind = LegKind::FOUR_BAR;

  /** The leg's geometry and crank motor, for a FOUR_BAR leg. */
  linkage::FourBarSpec four_bar;

  /**
   * The wheel's roll direction and place. position.y() (cm) places the wheel across the
   * chassis, for heading correction and for telling the sides apart when measuring roll; any
   * lateral axis does as long as every leg uses the same one (+Y is the robot's right throughout),
   * and the corner legs must include both signs. position.x() is not used -- the leg's kinematics
   * say where the wheel is fore/aft, and it moves.
   */
  WheelSpec wheel;

  /** Rolling radius (cm): wheel centre to ground. */
  float wheel_radius_cm = 10.0f;

  /**
   * The tyre's full width across its axle (cm): the footprint a lifted wheel must keep clear of the
   * curb, and how wide the step detection's scan reaches beyond the outermost wheels.
   */
  float tyre_width_cm = 6.0f;

  /**
   * The width (cm) over which the tyre sits flat on the ground: how far across its axle a sideways
   * slope lifts the wheel centre (half this times the slope). 0, the default, means the tyre's
   * whole width (tyre_width_cm); set less for a wheel that only touches over part of it, such as an
   * omni wheel's rollers.
   */
  float contact_width_cm = 0.0f;

  /**
   * When this wheel is driven; see WheelDrive. On a robot with no
   * Main wheel, every wheel that is not Passive drives throughout.
   */
  WheelDrive drive = WheelDrive::FALLBACK;

  /**
   * The mass (kg) that moves with this leg's wheel, lumped at its centre: the wheel and the share
   * of the leg's links that follows it. As the leg moves its wheel away from where it is at the
   * leg's zero pose (a 4-bar's crank at 0, a 5-bar's hips at 0), the robot's centre of mass moves
   * by this over Tuning::robot_mass_kg of that. 0, the default, moves nothing: the centre of mass
   * stays where the tuning puts it.
   */
  float moving_mass_kg = 0.0f;

  /**
   * How fast the leg's crank may turn on average over a move (rad/s), for planning how long its
   * moves take; 0, the default, sets no limit. Planner only: the per-wheel planner times a move no
   * faster on average than this, but the executor still commands the leg by leg_speed and
   * leg_acceleration, so it does not cap the crank's peak rate -- set it from what the crank
   * sustains over a whole move. (The per-axle gait times its legs by leg_speed alone.)
   */
  float max_crank_rate_rad_s = 0.0f;
};

/**
 * The seat mechanism, where the robot has one a crossing may move: a planar 5-bar in the chassis'
 * x-z plane (Linkage; its two proximal motors on the chassis) whose shared endpoint carries the
 * seat platform's pivot pivot_beyond_endpoint_cm further along arm A's distal link, and a motor at
 * that pivot (tilt_motor) that pitches the platform. A crossing shifts the pivot fore and aft to
 * keep the centre of mass inside the wheels on the ground where the legs alone would not -- so
 * wheels the gait otherwise lifts only one after the other may be up together -- and pitches the
 * platform against the base's pitch to keep the rider level. Left unset (no motors), the robot has
 * no seat the crossing moves.
 *
 * Frames and signs are the 5-bar spec's: cm, x forward, z up, link angles
 * from +x toward +z; tilt_angle_sign maps the tilt motor's reading to the
 * platform's pitch the way angle_sign_a maps motor A's (-1 for a hinge about
 * +Y, +1 about -Y). At the zero pose (every motor at 0) the platform is
 * taken as level over the chassis.
 */
struct SeatSpec {

  /**
   * The 5-bar and its two chassis motors. translation_sign is +1: the
   * linkage's x is the chassis' x.
   */
  linkage::FiveBarSpec linkage;

  /**
   * How far past the shared endpoint, along arm A's distal link, the
   * platform's pivot sits (cm; 0: at the endpoint).
   */
  float pivot_beyond_endpoint_cm = 0.0f;

  /**
   * The motor at the platform's pivot, pitching the platform relative to
   * arm A's distal link; none: the platform turns with the link.
   */
  std::string tilt_motor;

  /** +1 or -1: the sense of tilt_motor's reading as a platform pitch. */
  float tilt_angle_sign = -1.0f;

  /**
   * The most the platform is pitched relative to the chassis either way
   * (deg), keeping the rider level under a planned base pitch.
   */
  float max_pitch_deg = 50.0f;

  /**
   * The mass that moves with the pivot (kg): the mechanism's own, as a lump at the pivot (fit it
   * from how the robot's centre of mass follows the pivot, the way a leg's moving_mass_kg is).
   */
  float mechanism_mass_kg = 0.0f;

  /**
   * The seat and rider (kg), a lump payload_offset_cm from the pivot in the platform's frame (x
   * forward, z up; it turns with the platform's pitch). Both move the robot's centre of mass
   * against Tuning::robot_mass_kg, which must include them.
   */
  float payload_mass_kg = 0.0f;

  Vec2d payload_offset_cm = Vec2d(0.0, 40.0);

  /**
   * The height (cm, chassis frame) the pivot is held at through a crossing while it shifts fore and
   * aft: low keeps the centre of mass low. 0, the default, holds the pivot's zero-pose height.
   */
  float height_cm = 0.0f;

  /**
   * Each crossing held at the rider's own seat height rather than height_cm: the pivot's height as
   * the seat's motors are commanded when the crossing is planned (the seat's own controls, a drive
   * stance), within the heights where the mechanism still reaches min_rider_height_reach_cm fore
   * and aft (the nearest such height, toward height_cm, where it does not), and not where the seat
   * stands more than 3 cm from its commands (it does not hold the rider's place under its load:
   * height_cm, and the status says why). Where no crossing plans at that height (the planner makes
   * none whose margin is under Tuning.min_stability_margin or whose base inclines past
   * max_planned_tilt_deg) the crossing is planned at height_cm, and the seat taken to that height
   * for it as the crossing takes the seat (at shift_speed_cm_s, the level-in and every lift waiting
   * for it); the crossing's status says so, and why. A rider's height within half a centimetre of
   * height_cm is height_cm. False, the default: every crossing at height_cm, as before.
   */
  bool hold_rider_height = false;

  /**
   * The least fore/aft travel (cm) the mechanism must reach at the rider's height for a crossing to
   * be held there (hold_rider_height): near the top or the bottom of its reach the band it can
   * shift over narrows to nothing.
   */
  float min_rider_height_reach_cm = 10.0f;

  /**
   * After a crossing that hands the robot back (finished, called off by the rider, refused at
   * rest), the seat returned to where the rider had it before the crossing -- its pivot (height and
   * fore/aft) and its tilt against the chassis, from the motors' commands -- rather than where the
   * drive mode's stance puts it: the stance's own seat targets taken to the rider's (and the seat's
   * motors added to a stance that names none), no further forward than the seat's limit in that
   * mode (there as high as the seat goes, up to the rider's height), and the crossing finished with
   * the seat at the rider's fore/aft (PlannerInput::finish). Whoever hands the robot back does it;
   * the planner and executor do not read this. Not after a stop: that hands nothing back of the
   * rider's. False, the default: the stance's seat.
   */
  bool restore_rider_seat = false;

  /**
   * How fast the pivot is shifted fore and aft (cm/s) toward the plan's pose; the motors' own
   * profiles still bound it.
   */
  float shift_speed_cm_s = 30.0f;

  /**
   * While the seat shifts aft against the chassis -- as it does once a crossing is over, back to
   * its drive stance -- it shifts no faster than this (cm/s), and the drive speeds up by as much as
   * it is shifting, so the rider's own ground speed (the base's less the seat's) holds at the
   * planned speed rather than falling by the seat's shift. 0, the default: the seat shifts aft at
   * shift_speed_cm_s and the drive keeps the planned speed.
   */
  float aft_speed_up_cm_s = 0.0f;

  /**
   * While the seat shifts forward against the chassis -- as it does once a crossing's fronts are
   * across -- its shift adds to the rider's ground speed. Where the two together would pass the
   * crossing's drive speed (Tuning::drive_speed), the drive slows by as much as the seat is
   * shifting, by up to this (cm/s) and no lower than the floor (Tuning::min_speed_fraction of it),
   * so the rider goes no faster than the approach. Below it the shift is left to make up the
   * rider's speed where the drive has slowed for the crossing. 0, the default: the drive keeps the
   * planned speed.
   */
  float fore_slow_down_cm_s = 0.0f;

  /**
   * How fast the seat's shift speeds up and slows down (cm/s^2). At the drive's own Acceleration
   * the drive can give up or make up the seat's speed as it changes (aft_speed_up_cm_s,
   * fore_slow_down_cm_s) rather than a beat behind it. 0, the default: at once.
   */
  float shift_accel_cm_s2 = 0.0f;

  /** A seat the crossing moves: both 5-bar motors named. */
  bool is_set() const {
    return !linkage.proximal_motor_a.empty() && !linkage.proximal_motor_b.empty();
  }
};

/**
 * How the rider's stick drives a crossing. With required, the crossing
 * moves only while the stick is held forward: held part way, it goes at that
 * share of the plan's speed; let go, or pushed any other way, it pauses --
 * braked to rest at the crossing's Deceleration (the rate every planned pose
 * keeps its margin under), no new lift or level-in begun, those under way
 * finished, then held, the wheels braked -- and goes on when the stick is
 * pushed forward again. Before any leg has moved for the curb, pulled back or
 * pushed to the side for release_seconds cancels the crossing and hands the robot back to its
 * drive mode; levelled in with no wheel yet lifted, held back for
 * cancel_hold_seconds at rest does the same, the legs taken back to the drive
 * stance; once a wheel has begun to cross, that backs out of the crossing (back_out) -- a few cm/s,
 * for as long as the stick is held back, forward again going on over the curb -- and nothing else
 * but forward moves it.
 *
 * Once it is far enough on that the rear wheels
 * can touch down on the far surface (nothing left of it needs the robot to travel), the stick out
 * of forward -- let go, sideways or back -- for finish_in_place_confirm_seconds finishes the
 * crossing in place instead of pausing it: braked to rest, the rest of the crossing made where the
 * robot stands, then handed back to the drive mode, which takes the stick as it is held. Until then
 * it is a pause, and forward again goes on along the plan; once begun, it holds to the end whatever
 * the stick. The robot is never handed back with the stick pulled back (it waits, "Finished --
 * release the stick to drive"), and a stick held at all backward at the hand-back must come back to
 * centre before it drives the robot forward or back again.
 */
struct StickSpec {

  /**
   * The crossing moves only while the stick is held forward; the per-axle gait, which does not read
   * the stick, is not begun. Off, a crossing runs to Done on its own once begun, and the stick is
   * not read (scripted or autonomous crossings).
   */
  bool required = true;

  /**
   * The stick pushed forward past this share of its travel (0..1), within
   * forward_sector_deg of straight ahead, takes the crossing on.
   */
  float engage_fraction = 0.25f;

  /**
   * Held forward, the stick is let go once it has been under this share of its travel, or out of
   * forward_sector_deg, for release_seconds: a hand that wavers (a tremor, a bump) does not stop
   * the robot. Under this share in any direction, the stick is at rest.
   */
  float release_fraction = 0.15f;

  /**
   * How long (s) the stick must be out of forward to be let go (above); and pulled back or pushed
   * to the side, before any leg has moved for the curb, to cancel the crossing.
   */
  float release_seconds = 0.15f;

  /**
   * How far round from straight ahead (deg) the stick still reads forward;
   * as far round from straight back, it reads back, and between, sideways.
   */
  float forward_sector_deg = 30.0f;

  /**
   * Levelled in with no wheel yet lifted, the stick held back this long (s)
   * with the robot at rest cancels the crossing.
   */
  float cancel_hold_seconds = 0.75f;

  /**
   * With a wheel that has begun to cross, the stick held back for cancel_hold_seconds, the robot at
   * rest, backs out of the crossing the way it came (Executor::turn_about; a per-wheel crossing
   * only). Nothing here sees what is behind the robot. False: it stays paused.
   */
  bool back_out = true;

  /**
   * Past where the rear wheels can touch down: the stick out of
   * forward (let go, sideways or back, once it has been let go after release_seconds) this long (s)
   * without a break finishes the crossing in place -- a pause until then, from which forward goes
   * on. Not on a tremor or a bump, which once finishing in place could not be taken back.
   */
  float finish_in_place_confirm_seconds = 0.5f;
};

/** The step the robot is to cross. */
struct ProfileSpec {

  /**
   * Height of the far side above the near side (cm): positive for a curb
   * to climb, negative for one to descend.
   */
  float step_height_cm = 15.24f;

  /**
   * Horizontal distance (cm) from the front wheels' centres to the step
   * edge, along the robot's heading.
   */
  float edge_distance_cm = 50.0f;

  /**
   * How much farther the edge is from the farthest front wheel than from the nearest (cm), when the
   * robot meets it a little off square. The braking limits keep to the near end of the edge and
   * every landing is planned past the far end. From a detected terrain it is derived: the front
   * track times |tan approach_angle_deg|.
   */
  float edge_skew_cm = 0.0f;

  /**
   * The angle (deg) between the robot's heading and the normal to the edge: 0 square on, positive
   * when the robot's +Y wheels meet the edge first. The per-axle gait lifts both wheels of an axle
   * together, which only works within 10 deg of square; it refuses an edge farther off.
   */
  float approach_angle_deg = 0.0f;

  /**
   * The terrain the step was found in, when it was detected: the two surfaces
   * and the edge, which the fields above are derived from. Used when valid; a profile without one
   * stands for level ground on both sides of an edge square to the heading.
   */
  Terrain terrain;
};

/** Which gait crosses the curb (Tuning::gait; PER_WHEEL by default). */
enum class Gait : std::uint8_t {
  /**
   * Both wheels of an axle together, axle by axle, front to rear, each step waiting for the last
   * (within 10 deg of square), the base level. The earlier gait, kept as an option.
   */
  PER_AXLE,
  /**
   * Every wheel on its own, planned in chassis travel before anything moves (the per-wheel
   * planner); legs and driving overlap, the base level or tilted within max_planned_tilt_deg. The
   * default.
   */
  PER_WHEEL,
};

/** Where one wheel is in the crossing. */
enum class WheelState : std::uint8_t {
  /** On the ground, carrying its share of the robot. */
  PLANTED,
  /** Coming up off the ground, not yet clear of the terrain under it. */
  LIFTING,
  /** Up and clear of the terrain under it, being carried across. */
  CLEAR,
  /** Going down onto the surface it is to land on, not yet touching. */
  PLANTING,
  /** Down on that surface, taking load. */
  LOADING,
  /**
   * Off the ground and held there: in the stance the robot drove up in,
   * or where a crossing that stopped left it.
   */
  HELD,
};

/**
 * How a crossing went, accumulated by the controller on every one of its ticks (simulated time)
 * from the crossing's start to Done. Reset when a crossing begins; it keeps the last crossing's
 * values once that ends. A crossing that faults or is aborted stops accumulating there.
 *
 * The speed fields wait for motion, so that a robot starting from a standstill is neither stopped
 * before it sets off nor at its slowest while it speeds up. Stops and seconds_below_stop_speed
 * count from first motion, the first tick at which the chassis' measured speed reaches 5 cm/s. The
 * speed minima count from the end of the rise from rest: the first tick after that at which the
 * measured speed reaches a quarter of Tuning.drive_speed, or falls 2 cm/s back from the most it
 * reached (the robot slowing short of it); a robot already rolling counts from its first tick.
 * Everything else counts from the start.
 *
 * Speeds are cm/s, along the chassis heading (negative rolling back); attitudes deg (pitch positive
 * nose up, roll positive +Y side up); lengths cm. A value the gait does not measure stays 0; each
 * field says which. The per-axle gait plans a level chassis, no tilt and no timing, and never
 * holds.
 */
struct RunStats {

  /**
   * Least drive speed the controller commanded, from the end of the rise
   * from rest (from first motion, when the robot never finished rising).
   */
  float min_commanded_speed = 0.0f;

  /**
   * Least chassis speed measured, each over the last 0.3 s, from the end of the rise from rest
   * (from first motion, when the robot never finished rising).
   */
  float min_measured_speed = 0.0f;

  /** Seconds the measured speed spent below 2 cm/s. */
  float seconds_below_stop_speed = 0.0f;

  /**
   * Times the measured speed fell below 2 cm/s and stayed there for
   * 0.2 s or more: every stop, planned or not.
   */
  int stops = 0;

  /**
   * Stops the plan called for: per-axle, each step planned at zero speed
   * (an axle lifted standing still) that follows one that was not.
   */
  int planned_stops = 0;

  /** Times the robot braked to wait (per-axle: never). */
  int holds = 0;

  /** Largest |pitch|, standing or moving, the attitude a fault stopped on included. */
  float max_abs_pitch_deg = 0.0f;

  /** Largest |roll|, standing or moving, the attitude a fault stopped on included. */
  float max_abs_roll_deg = 0.0f;

  /**
   * Largest inclination of the base from level -- its total tilt, atan(sqrt(tan^2 pitch + tan^2
   * roll)), whichever way it leans -- standing or moving, the attitude a fault stopped on included.
   */
  float max_inclination_deg = 0.0f;

  /**
   * Largest pitch or roll away from the attitude the gait meant to hold. Per-axle: level, once the
   * level-in has brought the chassis within 1 deg of level from the stance the robot drove up in
   * (not counted while it does).
   */
  float max_attitude_error_deg = 0.0f;

  /** Pitch at Done (or at the fault or abort that ended the crossing). */
  float final_pitch_deg = 0.0f;

  /** Roll at Done (or at the fault or abort that ended the crossing). */
  float final_roll_deg = 0.0f;

  /**
   * Least stability margin the plan allowed: how far inside the contacts of the wheels on the
   * ground the centre of mass stands, less the shift of braking at Tuning.deceleration or speeding
   * up at Tuning.acceleration (whichever leaves less), in each pose the plan holds while driving.
   * Per-axle: each axle's lift (a lift made standing still, without the shift), and the stance the
   * robot drove up in when that carries an axle up through the approach -- that one recorded, not
   * checked against Tuning.min_stability_margin: it is the drive mode's, and it is evaluated as if
   * level although on a slope the robot drives it tilted.
   */
  float min_planned_margin_cm = 0.0f;

  /**
   * Least stability margin measured, the same measure as min_planned_margin_cm, on every tick: the
   * centre of mass from the measured legs (LegSpec::moving_mass_kg, Tuning.center_of_mass),
   * projected straight down, against the contacts of the wheels measured on the ground.
   */
  float min_measured_margin_cm = 0.0f;

  /**
   * Least gap measured between a lifted wheel, clear of the ground and being carried across, and
   * the terrain under it, along its rolling direction (cm; negative would be a wheel into the
   * terrain).
   */
  float min_swing_clearance_cm = 0.0f;

  /**
   * Largest distance of a leg's measured wheel centre from where its
   * servo lag model (Tuning.servo_lag_seconds) puts it.
   */
  float max_leg_error_cm = 0.0f;

  /**
   * Least drive speed the plan called for (per-axle: the slowest step's own speed, 0 for a lift
   * made standing still; the deadline cap that slows it ahead of each lift is live, not planned).
   */
  float planned_min_speed = 0.0f;

  /**
   * Largest inclination of the base from level the plan called for (its
   * total tilt, which Tuning.max_planned_tilt_deg bounds; per-axle: 0, level).
   */
  float planned_max_tilt_deg = 0.0f;

  /** How long the plan expected the crossing to take (per-axle: not planned, 0). */
  float planned_crossing_seconds = 0.0f;

  /**
   * Seconds from the first leg commanded away from where it began to Done:
   * the crossing proper, without the approach.
   */
  float crossing_seconds = 0.0f;

  /**
   * Times the plan was rebuilt mid-crossing (per-axle: on the approach,
   * when a look again found the terrain moved).
   */
  int replans = 0;

  /**
   * The chassis centre's sideways offset from the line it began the
   * crossing on (cm, positive towards +Y), at the last tick counted.
   */
  float lateral_drift_cm = 0.0f;

  /**
   * How far the chassis heading has turned since the crossing began (deg,
   * positive towards +Y), at the last tick counted.
   */
  float yaw_change_deg = 0.0f;

  /**
   * The height (cm, chassis frame) the crossing held the seat's pivot at (0: no seat), and the
   * rider's own as the crossing found it (SeatSpec::hold_rider_height; 0: not read).
   */
  float seat_height_cm = 0.0f;

  float rider_seat_height_cm = 0.0f;

  /**
   * The crossing held the seat at another height than the rider's (SeatSpec::hold_rider_height):
   * the rider's did not fit and it fell back to height_cm, or the seat did not hold the rider's
   * place, or the mechanism shifts too little there.
   */
  bool seat_lowered = false;
};

/**
 * Tuning for the gait. Distances in cm, speeds in cm/s.
 *
 * The defaults cross a 6 in (15.24 cm) curb at roughly a walking pace on the robot they were tuned
 * on; what each means is any robot's, its value is not. Some are for whoever runs the planner and
 * the executor (when to look for an edge, how to steer up to it), and are not read by them.
 */
struct Tuning {

  /**
   * Which gait crosses: PER_WHEEL, the default, or PER_AXLE (the earlier gait, kept as an option).
   * A per-wheel plan is level where it can be, else tilted by the least within max_planned_tilt_deg
   * at the floor speed or more, else level with a planned stop (allow_planned_stop), else refused;
   * it never hands a crossing to the other gait.
   */
  Gait gait = Gait::PER_WHEEL;

  /**
   * The least speed a per-wheel plan rolls at, as a fraction of drive_speed (the floor): where it
   * could not keep the base level at or above it, it tilts, stops or refuses (see
   * max_planned_tilt_deg).
   */
  float min_speed_fraction = 0.25f;

  /**
   * How fast a leg's vertical speed may change (cm/s^2): with leg_speed and servo_lag_seconds, how
   * long the per-wheel planner takes a lift or a landing to be.
   */
  float leg_acceleration = 200.0f;

  /**
   * Per-wheel gait: a wheel's lift may begin up to this much earlier (s) than it need, wherever the
   * robot stands with the wheel up that much longer, its leg rising slower so that it is just clear
   * by its window -- a leg that rises while the robot drives, not a step at the last moment. A
   * corner carried up in the drive stance whose eased lift would begin at the level-in's end stays
   * up instead of being set down and lifted again. 0, the default, lifts at leg_speed as late as it
   * can.
   */
  float lift_ease_seconds = 0.0f;

  /**
   * A per-wheel plan that rolls slower than the floor somewhere, without
   * stopping, is accepted rather than refused.
   */
  bool allow_slow_crossing = false;

  /**
   * The per-wheel gait spins each lifted wheel that has a motor at the
   * ground speed it will land at, so that it lands without a jolt.
   */
  bool prespin_lifted_wheels = true;

  /**
   * When a per-wheel crossing faults or is aborted, a wheel then off the
   * ground over a surface -- not over the edge, inside its keep-off window
   * -- is set down on that surface as the robot stops, where the robot then
   * stands at least min_live_stability_margin_cm inside its wheels. Off, the
   * default: every leg holds the target it had.
   */
  bool plant_on_hold = false;

  /** Ground speed when nothing nearby limits it. */
  float drive_speed = 35.0f;

  /**
   * Deprecated; per-axle gait only. A further cap, as a fraction of drive_speed, on the steps that
   * move legs (Prepare, Lift, Shift, Plant, Settle). The speed while legs move is the deadline
   * cap's, so the default, 1, adds nothing; zero makes the
   * gait strictly stop-and-go.
   */
  float overlap_speed_fraction = 1.0f;

  /** How fast the drive speed may rise, cm/s^2. */
  float acceleration = 60.0f;

  /**
   * How fast the drive speed may fall, cm/s^2: the ramp down to any lower speed, and every stop the
   * gait makes is planned against it -- the braking caps and the deadline cap -- so it is also how
   * close it dares approach.
   */
  float deceleration = 60.0f;

  /**
   * Per-wheel gait: how hard the robot may brake for a wheel that is not up yet (cm/s^2) -- the
   * hard braking caps, which stop it short of a curb face or a lip should a lift not happen. Set,
   * every lift is also planned to begin before the robot comes within this braking distance of the
   * wheel's window, so the caps act only when a lift is late (a stop that firm is then the one
   * wanted) rather than braking at every hand-off. 0, the default, brakes at Deceleration and times
   * lifts only to be clear by their windows.
   */
  float braking_deceleration = 0.0f;

  /**
   * How much the per-wheel planner lets the speed rise within a crossing: from the first wheel's
   * lift (or a held wheel's landing) to the last wheel's taking load, the planned speed stays under
   * this times the tightest speed any wheel's hand-off allows there. 1 crosses at one steady pace
   * -- no surging to drive_speed between hand-offs only to brake again for the next; above 1 lets
   * it rise that much between them; below 1 holds the whole crossing under its tightest hand-off (a
   * slower crossing, which may fall under the floor and be refused). 0, the default, leaves the
   * speed free to rise between them.
   */
  float crossing_speed_ratio = 0.0f;

  /**
   * The per-wheel planner smooths its speed profile over this much travel (cm): each change of
   * acceleration spread over about this length, the speed never raised above what the plan allows
   * anywhere (the least over the length, then averaged over it). 0, the default, leaves the profile
   * as its acceleration limits shape it. Not applied to a plan with a planned stop.
   */
  float speed_smoothing_cm = 0.0f;

  /** Yaw-rate gain (1/s) holding the heading the manoeuvre began on. */
  float heading_gain = 2.0f;

  /**
   * Cross-track correction (per-wheel gait): the heading held is turned back towards the line the
   * crossing was planned along by this much (deg) per cm the chassis has drifted off it sideways,
   * so that a robot pushed sideways (a cross slope, omni wheels) steers back onto its path rather
   * than only holding its heading. On a robot whose wheels roll partly sideways (omni wheels with
   * their hubs turned off the heading), the same offset also asks those wheels for a sideways speed
   * back onto the line while they carry on both sides and no main wheel does. 0 turns both off.
   */
  float cross_track_gain_deg_per_cm = 0.1f;

  /** The most the cross-track correction turns the heading held (deg). */
  float max_cross_track_steer_deg = 3.0f;

  /**
   * Where the base cannot be held level at a speed at or above the floor, the planner may plan a
   * stop with the base level, rather than refuse. (Used by the per-wheel planner; the per-axle gait
   * plans none.)
   */
  bool allow_planned_stop = true;

  /** Vertical speed of a wheel being lifted or planted. */
  float leg_speed = 30.0f;

  /** Vertical speed of the chassis while all wheels carry it. */
  float base_height_speed = 18.0f;

  /** Fore/aft speed of the 5-bar wheels. */
  float center_shift_speed = 20.0f;

  /**
   * Per-wheel gait: how fast (deg/s) the rider's stick, pushed all the way to one side, turns the
   * robot as it comes off the curb -- once every wheel is down on the far side or up, clear, on its
   * way there -- and how fast (deg/s^2) that changes. Slower where a wheel is near the edge. 0: the
   * heading is held until the crossing is done.
   */
  float steer_out_deg_per_sec = 30.0f;
  float steer_out_accel_deg_per_sec2 = 90.0f;

  /**
   * A leg is where it was sent when its measured height -- and a 5-bar's
   * fore/aft position -- is within this.
   */
  float settle_tolerance = 1.0f;

  /**
   * How far below the ground a planting wheel is sent, so it takes load
   * rather than just touching.
   */
  float plant_preload = 0.3f;

  /**
   * Per-wheel gait: a wheel being set down meets the ground at about this speed (cm/s). Its command
   * comes down no faster than this plus its height over the ground divided by servo_lag_seconds, so
   * it slows over the last few centimetres -- the leg servo trails it by about that lag -- rather
   * than arriving at leg_speed and braking at leg_acceleration only once there. With stiff servos
   * and fast legs that hard arrival rocks the base as the wheel lands. The planner times landings
   * with it. 0, the default, lands at leg_speed.
   */
  float touchdown_speed = 0.0f;

  /**
   * How much further again a Main wheel is pressed down while it supports
   * the robot (cm).
   *
   * Every support leg is held at a commanded height, and with six legs that stiff the chassis'
   * weight goes wherever a millimetre of geometry puts it. On one robot that was onto
   * the corner cranks: with every wheel down the treaded centre wheels spun in place, carrying
   * almost nothing, and the robot stalled on the curb top. Pressing the drive wheels lower than the
   * rest makes them the ones that carry it.
   */
  float main_wheel_preload = 1.0f;

  /**
   * The leg servos' own lag (s), modelled as first order: how far behind the command its servo is
   * given a leg is expected to run. The controller adds the robot base's command delay at its frame
   * rate on top (PlannerInput::command_delay_seconds) for everything it plans and runs. Leg error
   * in the run stats is taken against this model rather than the raw command.
   */
  float servo_lag_seconds = 0.1f;

  /** Stay this far inside each leg's travel when planning. */
  float leg_range_margin = 0.5f;

  /** Gap kept under a lifted wheel over the higher of the two surfaces. */
  float swing_clearance = 2.5f;

  /** Lowest point of the chassis above its origin (cm). */
  float chassis_underside = 2.5f;

  /** Gap kept under the chassis over the higher surface. */
  float chassis_clearance = 3.0f;

  /** How close a wheel on the low side may roll to the curb face. */
  float face_margin = 3.0f;

  /**
   * How close to a drop edge a wheel still carrying load may roll its
   * centre (negative lets it overhang).
   */
  float edge_margin = 2.0f;

  /** Climbing: how far past the edge a wheel centre goes before landing. */
  float landing_overlap = 6.0f;

  /**
   * Descending: gap between the edge and a wheel's trailing side before it
   * is lowered past the edge.
   */
  float drop_clearance = 2.0f;

  /** Distance before the stopping point at which the legs start to move. */
  float prepare_distance = 25.0f;

  /**
   * How far past the edge the rear wheels' trailing side is driven before
   * the manoeuvre ends.
   *
   * A robot left with its rear wheels just over the edge is one the next stance change can roll
   * back off it: the drive mode handed back to re-applies its stance, which shifts planted wheels,
   * and with every wheel then free-rolling one robot rolled its rear omni wheels back
   * down the curb it had just climbed.
   */
  float finish_clearance = 20.0f;

  /**
   * Half the chassis' belly plate (cm): X fore/aft, Y across, about the chassis origin. The chassis
   * is kept chassis_clearance over the higher surface under it. 0 (the default) takes the rectangle
   * of the corner crank pivots, fore/aft, and of the corner wheels, across.
   */
  Vec2d chassis_half_extent = Vec2d{};

  /**
   * The robot's centre of mass (cm, chassis frame) with every leg at its zero pose -- each 4-bar's
   * crank at 0, each 5-bar's hips at 0. The legs' moving masses (LegSpec::moving_mass_kg) move it
   * from there as the legs move (robot_mass_kg). The crossing stays stable by keeping it, with the
   * shift of braking or speeding up, inside the wheels on the ground.
   */
  Vec3d center_of_mass = Vec3d{};

  /**
   * The whole robot's mass (kg), against which each leg's moving_mass_kg moves the centre of mass.
   * 0, the default, keeps the centre of mass fixed at center_of_mass whatever the legs do.
   */
  float robot_mass_kg = 0.0f;

  /**
   * Deprecated: center_of_mass's X, used for it while center_of_mass.x() is 0. The per-axle gait
   * still places its centre wheels stability_margin either side of this, its own fore/aft
   * reference.
   */
  float center_of_mass_x = 0.0f;

  /**
   * Per-axle gait only. How far the per-axle gait prefers to stand the centre wheels past
   * center_of_mass_x, towards the axle still on the ground, while a corner axle is lifted -- the
   * robot stands on two axles then, and must not tip onto the lifted one (min_stability_margin says
   * by how much it must not).
   */
  float stability_margin = 8.0f;

  /**
   * The least stability margin (cm) a plan accepts: how far inside the wheels on the ground the
   * centre of mass must stay with an axle lifted, allowing for the shift of braking at Deceleration
   * or speeding up at Acceleration.
   */
  float min_stability_margin = 3.0f;

  /**
   * The least stability margin (cm) the robot may be measured at, braking and speeding up included:
   * what a pose the planner did not choose -- the stance the robot drives up in -- is held to (a
   * planned pose is held to min_stability_margin). A stance under min_stability_margin: standing
   * still in one that keeps min_stability_margin standing, the per-wheel gait levels in first;
   * else, keeping this, it levels in at once; else, rolling in one that keeps this at a steady
   * speed, it levels in at once holding its speed; else it refuses. Once levelled in, a per-wheel
   * crossing measured under it holds -- no wheel lifts, braked to rest -- until it is back over it,
   * and one measured under 0.5 cm faults; a wheel lifts only where the robot measured with it up
   * keeps this.
   */
  float min_live_stability_margin_cm = 1.5f;

  /**
   * Per-axle gait only. The least stability margin accepted for the instant a corner axle leaves
   * the ground with the robot standing still, when no pose gives min_stability_margin both with
   * that axle still down and with it lifted.
   *
   * One robot met this lifting its rear axle onto a 6 in curb: with the rear wheels still
   * on the road the chassis cannot rise far enough for the centre wheels to reach well behind the
   * centre of mass. So the axle lifts with the robot stopped and a small margin, then the chassis
   * rises and the centre wheels move further aft (Shift) before it drives on two axles.
   */
  float lift_off_margin = 1.0f;

  /**
   * The most the base may be inclined on purpose (deg) where its legs cannot span the terrain with
   * it level: its total tilt from level, atan(sqrt(tan^2 pitch + tan^2 roll)), whichever way it
   * leans -- not pitch and roll each (3.5 deg of both is 4.9 deg of inclination). The planner looks
   * for the least inclination that keeps a pose, up to this. Planned tilt is eased in and out
   * (tilt_rate_deg_per_sec, tilt_accel_deg_per_sec2) only over the stretch that needs it, and the
   * base returns to level after it. Beyond this the planner stops level (allow_planned_stop) or
   * refuses, naming this field and the inclination it would need. (Used by the per-wheel planner;
   * the per-axle gait holds the base level.)
   */
  float max_planned_tilt_deg = 5.0f;

  /**
   * The fastest a planned tilt, and the level-in, may turn the base (deg/s): its total turn rate,
   * pitch and roll together, whichever way it turns -- not each axis (as max_planned_tilt_deg
   * bounds the inclination). An easing between two tilts runs along the straight way between them.
   * The drive-mode selector's hand-back from a crossing to a drive mode's stance turns the base no
   * faster than this either.
   */
  float tilt_rate_deg_per_sec = 3.0f;

  /**
   * How fast that turn rate may change (deg/s^2, pitch and roll together): the tilt eases in and
   * out rather than starting and stopping at once.
   */
  float tilt_accel_deg_per_sec2 = 4.0f;

  /**
   * A chassis-height corridor narrower than this (cm) counts as no level pose: the planner tilts a
   * little or slows rather than shave margins. The per-axle gait, where no one chassis height
   * serves a step and it follows the corridor of heights instead, needs it this wide all the way.
   */
  float min_corridor_cm = 1.0f;

  /**
   * The attitude loop's proportional gain: the support legs rotate the base by this times its
   * attitude error (measured less planned), on top of following the terrain. A nose-up error
   * retracts the front legs.
   */
  float attitude_proportional_gain = 0.3f;

  /**
   * The attitude loop's integral gain (1/s): what the legs' servos and the drive wheels' extra
   * press leave is trimmed out at this rate. Held while fewer than three wheels are planted or a
   * wheel is landing.
   */
  float attitude_integral_gain = 2.0f;

  /**
   * Attitude errors within this (deg) are left alone: the leg servos
   * chatter at about this much.
   */
  float attitude_deadband_deg = 0.15f;

  /** The most the attitude loop rotates the base by (deg), pitch or roll. */
  float max_attitude_correction_deg = 3.0f;

  /**
   * The base's measured inclination (deg) beyond which the manoeuvre stops: its total tilt from
   * level, atan(sqrt(tan^2 pitch + tan^2 roll)), whichever way it leans -- not pitch and roll each.
   */
  float max_tilt_deg = 12.0f;

  /** Longest any one step may take before the manoeuvre stops (s). */
  float step_timeout = 8.0f;

  /** Longest the approach may take (s). */
  float approach_timeout = 20.0f;

  /**
   * The manoeuvre stops when the drive speed commanded stays above 5 cm/s while the chassis
   * measures under 1 cm/s (over 0.3 s) for this long (s): wheels slipping, or something holding the
   * robot back. 0 turns the check off.
   */
  float stall_seconds = 2.0f;

  /**
   * Per-wheel gait: a wheel must touch down within this (cm) of the surface it lands on, as planned
   * (its plane and the bias its planted wheels find): stopped (or pressing on the ground) within
   * it, it has touched down. Stopped short of it by more -- on the lip, or something lying there --
   * or finding no ground that far below it (lifted clear again), the crossing stops and faults,
   * naming the wheel.
   */
  float landing_tolerance_cm = 1.5f;

  /**
   * Per-wheel gait: the terrain the crossing finds as it goes -- traced ahead of and under each
   * wheel, and where its planted wheels stand -- may lie at most this far (cm) off the surfaces it
   * was planned on. Further, and the crossing stops and faults ("terrain not as detected"). Within
   * it, before any wheel has begun to cross, a surface found more than 1 cm off is re-fitted and
   * the crossing re-planned; once one has, each surface's bias takes up at most 1.5 cm, and a
   * surface further off than that stops and faults too.
   */
  float terrain_mismatch_cm = 2.0f;

  /**
   * Per-wheel gait: how far (deg) the base may be off the attitude the plan holds it at -- its
   * inclination from that attitude, whichever way -- for 0.25 s before the crossing stops and
   * faults (a slip, a wheel off an edge, a landing on something). Half of it slows the crossing to
   * half the plan's speed.
   */
  float attitude_fault_deg = 4.0f;

  /**
   * How far ahead of the front wheels the step detection scans (cm). It has to see far enough past
   * the edge to know the far side is deep enough for the whole robot; when it cannot from where the
   * crossing begins, the approach looks again as the robot closes in.
   */
  float detect_range = 350.0f;

  /**
   * Smallest height change the step detection calls a step (cm): along
   * the whole stretch of edge the robot crosses.
   */
  float min_step_height = 2.0f;

  /**
   * Largest step the controller will attempt (cm), anywhere along the stretch of edge the robot
   * crosses. Planning refuses anything the legs cannot reach regardless.
   */
  float max_step_height = 22.0f;

  /**
   * The largest angle (deg) between the heading and the normal to the
   * edge the detection accepts.
   */
  float max_approach_deg = 35.0f;

  /** The steepest either surface may slope, in any direction (deg). */
  float max_surface_slope_deg = 8.0f;

  /**
   * How far (cm) the edge points the scan finds may lie from one straight
   * line: farther, and the edge is not straight.
   */
  float max_edge_residual_cm = 1.5f;

  /**
   * The RMS (cm) of the samples a surface's plane is fitted to may be no
   * more than this: rougher, and it is not a plane.
   */
  float max_plane_rms_cm = 0.5f;

  /**
   * A sample farther than this (cm) from a surface's plane is not on it;
   * more than a tenth of them off it, and the surface is not a plane.
   */
  float max_plane_residual_cm = 1.5f;

  /**
   * How deep past the edge (cm) the far surface's plane is fitted, at most
   * (and never across a second edge).
   */
  float far_fit_depth_cm = 120.0f;
};

} // namespace rammp::curb
