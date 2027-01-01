#include "rammp_curb/executor.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "rammp_curb/back_out.hpp"
#include "rammp_curb/curb_planner.hpp"
#include "rammp_curb/load_share.hpp"
#include "rammp_curb/run_stats.hpp"
#include "rammp_curb/stick.hpp"
#include "rammp_curb/terrain_fit.hpp"
#include "rammp_math/math.hpp"
#include "rammp_motion/follower.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/setting.hpp"
#include "rammp_support/small_vector.hpp"
#include "rammp_support/text.hpp"

namespace rammp::curb {
namespace {
rammp::Setting<int> setting_lift_walk(
    "Curb.LiftWalk", 1,
    "Development: 1 (the default) a rising centre wheel's deadline, and its touch distance for the "
    "hard braking cap, take the walk the plan has it make while it rises; 0 the wheel taken to "
    "move with the chassis, as before. Kept for comparison.");

bool lift_walk_on() { return setting_lift_walk.get() != 0; }

rammp::Setting<int> setting_finish_walk_lag_model(
    "Curb.FinishWalkLagModel", 1,
    "1 (the default): into the finish stance, a centre wheel walking to the stance's fore/aft "
    "slows the robot only as far as it trails its servo lag model -- a 5-bar dragged, not one "
    "following its command a servo lag behind (at the walk's speed, more than LagFreeCm: the robot "
    "braked hard from its speed at every finish, rocking it on a grade). 0: as far as it trails "
    "its command.");

rammp::Setting<int> setting_lift_reach_walk(
    "Curb.LiftReachWalk", 1,
    "1 (the default): a centre wheel in the air on its way over (lifting or clear) whose 5-bar "
    "cannot reach its swing's top (ZTop, the most its clearance profile asks over its window: it "
    "is clear only there) at the plan's fore/aft walks ahead to the first fore/aft the plan has it "
    "at further on in its swing that does -- in the air it carries nothing. The planner weighs "
    "each instant's own clearance, and may lift a centre wheel where its 5-bar reaches less, "
    "walking it on as it nears its window: held there short of its top, the braking cap stopped "
    "the robot at the window until the plan's walk let it rise. 0: the plan's fore/aft, as "
    "before.");

rammp::Setting<int> setting_lift_margin_guard(
    "Curb.LiftMarginGuard", 1,
    "1 (the default): a lift is let go only where the robot, measured with the wheel up, stands "
    "MarginReleaseCm more than MinLiveStabilityMarginCm inside the wheels it keeps -- the margin "
    "at which a margin hold lets the robot go on -- so that no lift leaves the robot in the band a "
    "hold would not yet release (a lift begun a tick short of its position landed a run's measured "
    "margin on the live floor itself). 0: MinLiveStabilityMarginCm, as before.");

rammp::Setting<int> setting_seat_serves_blocked_lift(
    "Curb.SeatServesBlockedLift", 1,
    "1 (the default): while a wheel's lift is refused because the robot, measured with it up, "
    "would stand too little inside its wheels, the seat is sent for where that leaves the margin "
    "the lift needs (and no further back than it is) rather than on along its plan. The plan's "
    "seat goes by the travel and has the wheel up by then: followed, it took the mass back off the "
    "wheels that would carry the robot while it crept to the wheel's deadline, and at rest there "
    "nothing changed any more (a hold, then a fault). 0: the seat follows its plan whatever is "
    "blocked.");
rammp::Setting<float> setting_attitude_integral_gap_cm(
    "Curb.AttitudeIntegralGapCm", 0.5f,
    "The attitude loop's integral is held while a wheel counted as carrying (planted or loading) "
    "stands more than this (cm) off its surface: the stance is not the one the loop trims, and the "
    "integral wound up on a wheel lifted by a rocking stance added its own swing to the base's as "
    "the stance came back. 0: held on the wheels' states alone, as before.");

rammp::Setting<int> setting_load_cap_legs(
    "Curb.LoadCapLegs", 0,
    "The load caps (where they are on: Executor::set_load_caps): 0 (the default) on the landing "
    "legs only (a wheel being set "
    "down, or loading); 1 on every leg carrying the robot as well. A planted leg's share, from the "
    "robot model's centre of mass with every leg as stiff as the others, can be well under what it "
    "carries (the centre of mass near an axle, the robot braking): capped at it, the leg cannot "
    "hold the base up.");
rammp::Setting<float>
    setting_load_cap_margin("Curb.LoadCapMargin", 1.0f,
                            "A carrying leg's load cap: (1 + this) times the share of the weight "
                            "it carries with the others as stiff as it.");
rammp::Setting<float> setting_load_cap_landing_margin(
    "Curb.LoadCapLandingMargin", 1.0f,
    "A landing leg's load cap: (1 + this) times the share of the weight it will carry once down.");
rammp::Setting<float>
    setting_load_cap_floor_n("Curb.LoadCapFloorN", 300.0f,
                             "The least load cap (N): a leg's share can be small, and its leg must "
                             "still hold its wheel on the ground.");
rammp::Setting<float> setting_load_cap_release_cm(
    "Curb.LoadCapReleaseCm", 1.5f,
    "A planted leg held this far (cm) over its command for Curb.LoadCapReleaseSeconds, at its cap, "
    "has the cap taken off until it next lifts (the model's share was too little: it could not "
    "carry its wheel).");
rammp::Setting<float> setting_load_cap_release_seconds("Curb.LoadCapReleaseSeconds", 0.3f,
                                                       "See Curb.LoadCapReleaseCm (s).");
rammp::Setting<float> setting_load_cap_off_surface_cm(
    "Curb.LoadCapOffSurfaceCm", 0.5f,
    "A carrying wheel standing more than this (cm) off its surface carries nothing: left out of "
    "the load shares (back in under 0.6 of it).");
rammp::Setting<int> setting_load_cap_hold_integral(
    "Curb.LoadCapHoldIntegral", 1,
    "1 (the default): the attitude loop's integral is held while a carrying leg sits at its load "
    "cap (it cannot press further, and the integral would wind up against it). 0: not.");
rammp::Setting<int>
    setting_load_cap_log("Curb.LoadCapLog", 0,
                         "1: a 'loads:' line every tick -- each leg's state, share, cap, estimated "
                         "load and how much of the frame it sat at its cap. 0 (the default): not.");
rammp::Setting<int> setting_load_cap_walk_hold(
    "Curb.LoadCapWalkHold", 0,
    "1: a centre wheel carrying the robot that sits at its load cap for half the frame, or carries "
    "more than 0.7 of the weight, does not walk aft (nor count its loading) until it carries less. "
    "0 (the default): not.");
rammp::Setting<float> setting_load_touch_n(
    "Curb.LoadTouchN", 300.0f,
    "A wheel being set down near its surface whose leg carries more than this (N, from its motors' "
    "efforts; 300 by default) has touched down: on ground a little higher than it was seen, at "
    "once, rather than when the leg stalls or lifts the robot. 0: not used. Without a backend that "
    "reads the motors' efforts it does nothing.");

/**
 * Of the frame a load motor sat at its load cap, the share at which
 * the leg counts as bound by it.
 */
constexpr double kLoadCapBoundShare = 0.2;

rammp::Setting<int> setting_bias_loaded_wheels(
    "Curb.BiasLoadedWheels", 2,
    "How many wheels planted on a surface say how far it is off its plane (its bias), where each "
    "one's leg carries more than Curb.LoadTouchN: it stands on the ground, and the ground is where "
    "its bottom is. 2 by default: the first axle down says it for the next one to be set down on. "
    "0, or no loads read: three wheels, whatever they carry (two that carry nothing may both float "
    "over it).");

rammp::Setting<int> setting_stand_on_touch(
    "Curb.StandOnTouch", 1,
    "1 (the default): a wheel set down on ground higher than it was found stands where it met it, "
    "its preload pressed in from there, until enough wheels stand on that surface to say where it "
    "is (its bias). It is pressed on slowly for 0.2 s first, and has the rest of its way to go if "
    "the ground gives. 0: it presses on to where the ground was found, as before: it lifted that "
    "corner of the robot by the difference, the others with less on them, or nothing. Without a "
    "backend that reads the motors' efforts it does nothing.");

rammp::Setting<int> setting_attitude_slow_gentle(
    "Curb.AttitudeSlowGentle", 1,
    "1 (the default): the base off its planned attitude slows the robot braking at "
    "MarginHoldDecelShare of Deceleration, as the margin hold does -- braking pitches the base "
    "onto its front wheels, and at a brisk smoothness's harder braking it rocked the base further "
    "off as the rear corners lifted. 0: at Deceleration, as before.");

rammp::Setting<int> setting_level_in_walk_ramp(
    "Curb.LevelInWalkRamp", 1,
    "1 (the default): the centre wheels' walk to the plan's fore/aft in the level-in eases along "
    "the level-in's own ramp, the ramp no quicker than walks them at CenterShiftSpeed and speeds "
    "the walk up and down no harder than the drive's Acceleration / Deceleration (a wheel carrying "
    "the robot, walked, pushes and then brakes the chassis through its 5-bar); slowing the robot "
    "only as far as they trail their servo lag model. 0: they walk at CenterShiftSpeed from the "
    "ramp's start (a long loaded walk made in a few ticks at speed tipped the robot over its "
    "centre wheels).");

bool level_in_walk_ramp_on() { return setting_level_in_walk_ramp.get() != 0; }

rammp::Setting<float> setting_hip_accel_walk(
    "Curb.HipAccelWalk", 1.0f,
    "The share of a 5-bar's hip motors' MaxAcceleration its fore/aft command may ask of them (1, "
    "the default: all of it): the walk's command changes its rate no harder than turns either hip "
    "that hard (rammp::curb::hip_walk_accel_cm_s2), closing on the plan's fore/aft and moving with "
    "it, "
    "slowing in time for where the plan's walk stops or turns back. 0: its rate changes in one "
    "tick, as before 2026-11-26 -- a walk that starts, stops or turns back in one tick asks a hip "
    "for several times its motor's acceleration; each hip's own profile then falls behind its "
    "command by a different time, the wheel leaves its commanded height for as long, and a leg "
    "carrying the robot tips it: on a slope across the way, where the two centre wheels walk at "
    "different times, the robot rocked from one to the other.");

rammp::Setting<float> setting_walk_smooth_seconds(
    "Curb.WalkSmoothSeconds", 0.1f,
    "With Curb.HipAccelWalk: the plan's fore/aft a centre wheel is walked to is its mean over this "
    "long (s, 0.1 the default) of travel either side of where the plan is read (a servo lag "
    "ahead), at the speed the robot travels. The plan's walk has corners -- it starts, stops and "
    "turns back between two samples -- which no leg follows; read as its mean about the place, a "
    "corner is rounded where it stands, the walk beginning that much before it and ending that "
    "much after, instead of the command falling behind the plan at each corner and the robot being "
    "slowed for it. 0: the plan's own.");

rammp::Setting<int> setting_brake_walk(
    "Curb.BrakeWalk", 1,
    "Development: 1 (the default) a planted centre wheel's hard braking cap -- or a lifting one's "
    "still on the ground, to its unloading room -- takes the walk the plan has it make with the "
    "travel (WalkedDistance), only the walk it is sure to make (WalkAheadCm: none aft for a leg "
    "not following its command); 0 the wheel taken to move with the chassis, as before. Kept for "
    "comparison.");

bool brake_walk_on() { return setting_brake_walk.get() != 0; }

rammp::Setting<int> setting_early_lift_waits(
    "Curb.EarlyLiftWaits", 1,
    "Development: 1 (the default) a lift due by the time left but short of the plan's position "
    "whose permit does not hold waits for that position, unblocked; 0 it is blocked (its deadline "
    "slowing the robot), as before. Kept for comparison.");

bool early_lift_waits_on() { return setting_early_lift_waits.get() != 0; }

rammp::Setting<int> setting_lift_at_window_height(
    "Curb.LiftAtWindowHeight", 1,
    "1 (the default): a lifted wheel short of its window is carried to its height over the chassis "
    "as the chassis will stand when the wheel gets there (the plan's height, as far as the chassis "
    "rises by then), not as it stands now -- while the chassis rises, aimed over it as it stood, "
    "the command overshot and came back down, and the crank's profile, braking to meet a command "
    "coming back toward it, crawled the rest of the way. 0: over the chassis now, as before "
    "(development A/B runs).");

bool lift_at_window_height_on() { return setting_lift_at_window_height.get() != 0; }

rammp::Setting<float> setting_speed_ease_seconds(
    "Curb.SpeedEaseSeconds", 0.25f,
    "Over 0 (the default 0.25 s): the drive command closes on a speed the plan sets (its own, or "
    "the centre wheels' walk) with its rate tapering over its last this many seconds -- no faster "
    "than (left)/(this) -- instead of at full Acceleration / Deceleration up to it: the base's "
    "speed loop, a beat behind a command that stopped braking at once, carried on braking below "
    "it, well under a low command at the end of a long brake. Deadlines, holds, level-ins, stops "
    "and the stick ramp as before. 0: the plain ramp (development A/B runs).");

double speed_ease_seconds() {
  return max(0.0, static_cast<double>(setting_speed_ease_seconds.get()));
}

/**
 * The least share of Acceleration / Deceleration an eased arrival keeps
 * (speed_ease_seconds), so that it gets there.
 */
constexpr double kSpeedEaseMinShare = 0.15;

rammp::Setting<float> setting_set_off_share(
    "Curb.SetOffShare", 0.5f,
    "Speeding up again in the middle of a crossing after the rider let go of the stick, or from "
    "rest (a wheel waited for), the robot does so at this share of Acceleration until it has the "
    "speed it is to have: there it may stand on few wheels, with little to spare behind it, and "
    "lift one as it sets off. 1: at Acceleration, as before (development A/B runs).");

rammp::Setting<int> setting_seat_waits_forward(
    "Curb.SeatWaitsForward", 1,
    "1 (the default): while the rider pauses in the middle of a crossing, and as the robot sets "
    "off again, the seat is led as far forward as with the robot going at the plan's speed. The "
    "lead is as long as the robot is fast: standing, the seat came back to where the plan has it "
    "at the very start of the next lift, and the robot lifted, and set off, with that much less "
    "behind it. 0: as before (development A/B runs).");

double set_off_share() {
  return clamp(static_cast<double>(setting_set_off_share.get()), kSpeedEaseMinShare, 1.0);
}

rammp::Setting<int> setting_take_over_held_legs(
    "Curb.TakeOverHeldLegs", 1,
    "Development: 1 (the default) a crossing begins with each leg's command where the controller "
    "held it while the plan was made (its servo lag model); 0 where the leg measures, as before (a "
    "leg settled off its command under load moves the stance by that much as the crossing begins). "
    "Kept for comparison.");

bool take_over_held_legs_on() { return setting_take_over_held_legs.get() != 0; }

double step_towards(double value, double target, double max_step) {
  return value + clamp(target - value, -max_step, max_step);
}
} // namespace

void track_trapezoid(double &c, double &cv, double target, double speed, double accel, double dt) {
  const double gap = target - c;
  const double half = 0.5 * accel * dt;
  const double want = sign(gap) * min(speed, sqrt(half * half + 2.0 * accel * abs(gap)) - half);
  cv += clamp(want - cv, -accel * dt, accel * dt);
  c += cv * dt;
  if ((target - c) * gap <= 0.0 && abs(cv) <= accel * dt * 1.01) {
    c = target;
    cv = 0.0;
  }
}

double hip_walk_accel_cm_s2(const ExecLeg &l, double share) {
  double least = std::numeric_limits<double>::max();
  const double accels[2] = {l.hip_max_accel.x(), l.hip_max_accel.y()};
  const double per_x[2] = {abs(l.hip_turn_per_cm_x.x()), abs(l.hip_turn_per_cm_x.y())};
  for (int k = 0; k < 2; ++k) {
    if (accels[k] > 0.0 && per_x[k] > 1e-6) {
      least = min(least, share * accels[k] / per_x[k]);
    }
  }
  return share > 0.0 && least < std::numeric_limits<double>::max() ? least : 0.0;
}

double mean_about(const std::function<double(double)> &walk, double s_at, double half_cm,
                  double step_cm) {
  if (!(half_cm > 0.0)) {
    return walk(s_at);
  }
  const int steps = clamp(ceil_to_int(2.0 * half_cm / max(0.1, step_cm)), 2, 64);
  double sum = 0.0;
  for (int k = 0; k <= steps; ++k) {
    const double x = walk(s_at - half_cm + 2.0 * half_cm * k / steps);
    sum += k == 0 || k == steps ? 0.5 * x : x;
  }
  return sum / steps;
}

void shaped_step(double &cmd, double &rate, double target_was, double target, double max_step,
                 double accel, double dt, const double *stop_at) {
  if (!(dt > 0.0)) {
    return;
  }
  if (!(accel > 0.0)) {
    const double was = cmd;
    cmd = step_towards(cmd, target, max(0.0, max_step));
    rate = (cmd - was) / dt;
    return;
  }
  double most = max(0.0, max_step) / dt;
  const double Short = stop_at ? *stop_at - cmd : 0.0;
  // (Brought to the place its way ends, where the step would carry it to or past it: it comes there
  // all but at rest, and a command left a hair past its target has to walk back to it.)
  const auto land = [&]() {
    if (stop_at && Short != 0.0 && (*stop_at - cmd) * Short <= 0.0) {
      cmd = *stop_at;
      rate = 0.0;
    }
  };
  if (stop_at) {
    // No faster than stops where the target's way ends: the fastest rate this tick may end at and
    // still stop there (as the motion profile plans its own arrivals, rammp::motion::step_toward).
    const double toward = *stop_at >= cmd ? 1.0 : -1.0;
    const double left = abs(*stop_at - cmd) - 0.5 * max(0.0, rate * toward) * dt;
    const double half = 0.5 * accel * dt;
    most = min(most, -half + sqrt(half * half + 2.0 * accel * max(0.0, left)));
  }
  if (most * dt <= 1e-9) {
    // Held: to rest at the limit, over the mean of the two rates.
    const double slower = step_towards(rate, 0.0, accel * dt);
    cmd += 0.5 * (rate + slower) * dt;
    rate = slower;
    land();
    return;
  }
  rammp::motion::step_toward_moving(cmd, rate, target_was, (target - target_was) / dt, most, accel,
                                    dt);
  land();
}

namespace {

/**
 * Whether every attitude plan calls for inclines the base no more than the tuning's
 * max_planned_tilt_deg (its total tilt, not pitch and roll each); the planner verified it, and a
 * plan from elsewhere (an older one, a file) is held to it too. False, with why, where one does
 * not.
 */
bool planned_attitude_within_limit(const CurbSchedule &plan, const Tuning &tuning,
                                   std::string &out_why) {
  const double limit = max(0.0, static_cast<double>(tuning.max_planned_tilt_deg));
  for (const ScheduleSample &sm : plan.samples) {
    const double incl = inclination_deg(sm.pitch_deg, sm.roll_deg);
    if (incl > limit + 1e-3) {
      out_why = text("the plan inclines the base %.2f deg at %.0f cm (%+.2f pitch, %+.2f roll), "
                     "over MaxPlannedTiltDeg %.2f",
                     incl, sm.s, sm.pitch_deg, sm.roll_deg, limit);
      return false;
    }
  }
  return true;
}

bool is_airborne(WheelState state) {
  return state == WheelState::LIFTING || state == WheelState::CLEAR ||
         state == WheelState::PLANTING || state == WheelState::HELD;
}

/**
 * The speeding up and braking (cm/s^2) a measured margin is taken at: the crossing's, or
 * PlannerInput::margin_acceleration / Deceleration where more (the plan's margins are taken so
 * too). Not an emergency's: over a braking cap by more than kEmergencyOverCmS the robot brakes at
 * twice its deceleration, for a few tenths of a second, on what margin there is.
 */
double margin_accel_of(const PlannerInput &in) {
  return max(static_cast<double>(in.tuning.acceleration), in.margin_acceleration);
}

double margin_decel_of(const PlannerInput &in) {
  return max(static_cast<double>(in.tuning.deceleration), in.margin_deceleration);
}
} // namespace

const char *exec_phase_name(ExecPhase phase) {
  switch (phase) {
  case ExecPhase::APPROACH:
    return "Approach";
  case ExecPhase::PREPARE:
    return "Prepare";
  case ExecPhase::CROSS:
    return "Cross";
  case ExecPhase::HOLD:
    return "Hold";
  case ExecPhase::SETTLE:
    return "Settle";
  case ExecPhase::HALTED:
    return "Halted";
  default:
    return "Done";
  }
}

const char *wheel_state_name(WheelState state) {
  switch (state) {
  case WheelState::PLANTED:
    return "planted";
  case WheelState::LIFTING:
    return "lifting";
  case WheelState::CLEAR:
    return "clear";
  case WheelState::PLANTING:
    return "planting";
  case WheelState::LOADING:
    return "loading";
  default:
    return "held";
  }
}

const char *exec_term_name(ExecTerm term) {
  switch (term) {
  case ExecTerm::PLAN:
    return "the plan's own speed";
  case ExecTerm::DEADLINE:
    return "a wheel's deadline";
  case ExecTerm::LEVEL_IN:
    return "the level-in";
  case ExecTerm::TRACK:
    return "the centre wheels lagging their walk";
  case ExecTerm::PLANNED_STOP:
    return "a planned stop";
  case ExecTerm::ATTITUDE:
    return "the base off its planned attitude";
  case ExecTerm::MARGIN:
    return "the robot measured too near the edge of its wheels (MinLiveStabilityMarginCm)";
  case ExecTerm::SWING:
    return "a clear wheel's rim too near the terrain under it";
  case ExecTerm::OPERATOR:
    return "the rider's stick";
  default:
    return "the far side unconfirmed (the commit point)";
  }
}

Executor::Executor() = default;
Executor::~Executor() = default;

/**
 * The seat is not sent where the wheels now carrying the robot would
 * leave it under the live margin by this much (cm) over the minimum.
 */
constexpr double kSeatHoldMarginCm = 1.0;
/**
 * For this long (s) after the level-in reads level the chassis' steady
 * offset from its command is still taken from the measure.
 */
constexpr double kOffsetSettleSeconds = 0.75;
/**
 * The time constant (s) the steady offset follows the measure with after
 * that, while the chassis command is steady on every wheel.
 */
constexpr double kOffsetFollowSeconds = 0.5;
/**
 * Settle ends only once the seat is within this (cm) of the plan's end
 * fore/aft, sent and measured.
 */
namespace {
// A diagnostic: how often the run log takes the centre wheels' fore/aft.
rammp::Setting<float> setting_centre_log_cm(
    "Curb.CentreLogCm", 10.0f,
    "Development: the run log takes the centre wheels' fore/aft against the plan (plan, the target "
    "walked to, sent, measured) every this much travel (cm; 10 by default, 0 every tick).");

rammp::Setting<int> setting_finish_centre_lead(
    "Curb.FinishCentreLead", 0,
    "1: finishing in the drive stance (PlannerInput::finish), the centre wheels are led forward of "
    "the stance's fore/aft while the seat is still forward -- as far as lets the stance's lifted "
    "wheels (the front corners) go up with the robot standing inside the centre wheels and the "
    "rear corners -- and come back to it as the seat comes back aft. 0 (the default): they walk "
    "straight to the stance's, and the lifted wheels wait for the seat.");
bool finish_centre_lead_on() { return setting_finish_centre_lead.get() != 0; }
} // namespace

constexpr double kSeatSettleCm = 2.0;
/**
 * ...and its command no faster than this (cm/s): what the crossing hands the
 * robot to keeps the seat where it finds it, and stopped dead at 20 cm/s with
 * its rider on it, it lifted the rear wheels.
 */
constexpr double kSeatSettleCmS = 2.0;
/** Settling on a far side seen to end, every wheel's rim is kept this far (cm) short of its end. */
constexpr double kFarEndCm = 5.0;
/** Turning with the rider's stick, it finishes where it stands once it is this near that (cm). */
constexpr double kFarEndTurnCm = 1.0;
/**
 * With the centre hand-off (up or down a curb): a carrying centre wheel walks aft up to this
 * much (cm/s) faster than kMaxAftWalkPerCm of the chassis' speed (so that it
 * is not stuck at rest, and its command can lead the loaded 5-bar's lag);
 * and the seat this far (cm) behind the plan's
 * forward move before it slows the robot.
 */
constexpr double kPlantedWalkSlackCmS = 10.0;
/**
 * Into the finish stance, the centre wheels walk to its fore/aft carrying the robot no faster than
 * this (cm/s): walked faster, the treads under them (the drive) dragged the robot down from its
 * cruise.
 */
constexpr double kFinishWalkSpeedCmS = 20.0;
constexpr double kSeatLagFreeCm = 4.0;
/**
 * Settling into the finish stance: how long (s) its lift waits on the margin once the seat and the
 * centre wheels are where the stance has them, before Done leaves it to the hand-back.
 */
constexpr double kFinishLiftWaitSeconds = 1.0;

bool Executor::is_support(int leg) const {
  return has(wheels_, leg) &&
         (wheels_[leg].state == WheelState::PLANTED || wheels_[leg].state == WheelState::LOADING);
}

bool Executor::is_down_for(int leg, int For) const {
  if (!has(wheels_, leg) || !has(plan_.wheels, For)) {
    return false;
  }
  const ExecWheel &w = wheels_[leg];
  if (w.state == WheelState::PLANTED) {
    return true;
  }
  // Touched down on its surface (not held off it at its reach, nor only
  // timed or pressed down, nor still to be sure of it): its load to come as the lift begins.
  return ((plan_.wheels[For].touch_suffices_mask >> leg) & 1u) && w.state == WheelState::LOADING &&
         !w.reach_clamped && w.bottom_cm <= kTouchCm && !(w.on_touch && !w.touch_sure);
}

bool Executor::has_crossing_begun() const {
  for (int i = 0; i < count(wheels_); ++i) {
    const WheelState st = wheels_[i].state;
    if (st == WheelState::LIFTING || st == WheelState::CLEAR || wheels_[i].plane == 1 ||
        (st == WheelState::PLANTING && !wheels_[i].lower)) {
      return true;
    }
  }
  return false;
}

bool Executor::can_stop_short() const {
  for (int i = 0; i < count(wheels_); ++i) {
    const ExecWheel &w = wheels_[i];
    const bool carried = w.state == WheelState::CLEAR && i < count(plan_.wheels) &&
                         plan_.wheels[i].held_from_start && w.past_edge_cm < 0.0;
    if (w.plane == 1 || w.state == WheelState::LIFTING ||
        (w.state == WheelState::CLEAR && !carried) ||
        (w.state == WheelState::PLANTING && !w.lower)) {
      return false;
    }
  }
  return true;
}

void Executor::take_log(std::vector<std::string> &out) {
  append(out, pending_);
  pending_.clear();
}

void Executor::log(const std::string &line) {
  pending_.push_back(text("s %6.1f cm  v %5.1f  %s", s_, v_cmd_, line));
}

/// Which parts of a measurement are none: not numbers, or numbers that are no robot's.
namespace {
struct Lost {
  bool dt, origin_xy, origin_z, frame_origin, attitude, speed, seat;

  /// None of a leg's parts, nor of a probe's, is in it: those are asked one by one. from: the
  /// plan's origin, near which the robot is; seat_due: it has a seat, which was measured before.
  Lost(const ExecMeasure &m, const Vec3d &from, bool seat_due)
      : dt(!is_finite(m.dt) || m.dt < 0.0)
      , origin_xy(is_nowhere(Vec3d(m.origin_xy.x(), m.origin_xy.y(), from.z()), from))
      , origin_z(is_nowhere(Vec3d(from.x(), from.y(), m.origin_z), from))
      , frame_origin(is_nowhere(m.frame.origin, from))
      , attitude(!is_finite(m.attitude_deg) || !is_finite(m.forward) || !is_finite(m.frame.x) ||
                 !is_finite(m.frame.y) || !is_finite(m.frame.z))
      , speed(m.speed_valid && (!is_finite(m.speed_cm_s) || abs(m.speed_cm_s) > kMostSpeedCmS))
      , seat(m.seat.valid ? !is_finite(m.seat.pivot) || !is_finite(m.seat.pitch_rad) : seat_due) {}

  static bool is_nowhere(const Vec3d &at, const Vec3d &from) {
    return !is_finite(at) || !(distance(at, from) < 2.0 * kMostTravelCm);
  }
};
bool is_leg_lost(const ExecLeg &l, const Vec3d &from) {
  return Lost::is_nowhere(l.wheel_world, from) || !(length(l.xz) < kMostRobotCm) ||
         !is_finite(l.xz) || !is_finite(l.lag_z) || !is_finite(l.lag_x);
}
bool are_hips_lost(const ExecLeg &l) {
  return !is_finite(l.hip_turn_per_cm_x) || !is_finite(l.hip_turn_per_cm_z) ||
         !is_finite(l.hip_max_rate) || !is_finite(l.hip_max_accel);
}
bool is_load_lost(const ExecLeg &l) {
  return (l.load && !is_finite(l.load_n)) || !is_finite(l.cap_bound_share) ||
         !is_finite(l.tau_mean_nm);
}
bool is_probe_lost(const TerrainProbe &p) {
  return !is_finite(p.xy) || (p.hit && !is_finite(p.z)) || !is_finite(p.ahead_cm) ||
         !is_finite(p.above_z) || !is_finite(p.below_z);
}
/// What of a measurement is none, in words, for one taken near from; nothing, a null pointer.
const char *what_is_lost(const ExecMeasure &m, const Vec3d &from, bool seat_due) {
  const Lost lost(m, from, seat_due);
  const auto leg_lost = [&from](const ExecLeg &l) { return is_leg_lost(l, from); };
  const auto any = [&m](const auto &is) { return std::any_of(m.legs.begin(), m.legs.end(), is); };
  return lost.dt                                                ? "how long the tick was"
         : lost.origin_xy || lost.origin_z || lost.frame_origin ? "where the chassis is"
         : lost.attitude                                        ? "the chassis' attitude"
         : lost.speed                                           ? "the speed"
         : any(leg_lost)                                        ? "where a leg is"
         : any(are_hips_lost)                                   ? "how a leg's hips turn"
         : any(is_load_lost)                                    ? "what a leg carries"
         : lost.seat                                            ? "where the seat is"
         : std::any_of(m.probes.begin(), m.probes.end(), is_probe_lost)
             ? "what a probe of the terrain met"
             : nullptr;
}
} // namespace

bool Executor::begin(const PlannerInput &in_input, const CurbSchedule &in_plan,
                     const ExecMeasure &measure, std::string &out_why) {
  running_ = false;
  if (!in_plan.is_valid() || count(in_plan.samples) < 2 ||
      count(in_plan.wheels) != count(in_input.legs) ||
      count(in_input.model.legs) != count(in_input.legs) ||
      count(measure.legs) != count(in_input.legs)) {
    out_why = "no plan to run, or one that does not fit the robot";
    return false;
  }
  if (!planned_attitude_within_limit(in_plan, in_input.tuning, out_why)) {
    return false;
  }
  if (const char *what =
          what_is_lost(measure, Vec3d(in_plan.origin.x(), in_plan.origin.y(), in_input.origin_z),
                       in_input.model.seat.shifts())) {
    out_why = text("not measured: %s", what);
    return false;
  }
  going_back_ = levelled_ = false;
  m_.reset();
  in_ = in_input;
  at_plan_origin(in_, in_plan);
  m_ = std::make_unique<PlanModel>(in_);
  plan_ = in_plan;
  counts_ = ExecCounts();
  load_caps_off_logged_ = false;
  pending_.clear();
  centre_[0] = centre_[1] = kNone;
  const int n = count(in_.legs);
  for (int i = 0; i < n; ++i) {
    if (m_->is_centre(i)) {
      centre_[m_->side(i)] = i;
    }
  }
  wheels_.clear();
  wheels_.resize(n);
  const bool take_over = take_over_held_legs_on();
  for (int i = 0; i < n; ++i) {
    ExecWheel &w = wheels_[i];
    const ExecLeg &l = measure.legs[i];
    w.state = in_.legs[i].off_ground ? WheelState::HELD : WheelState::PLANTED;
    w.plane = 0;
    w.lower = in_.legs[i].off_ground && !plan_.wheels[i].held_from_start;
    // Each leg's command taken over where the controller holds it (its servo lag model), not where
    // it measures: a leg held under load settles a little off its command, the further the longer
    // the plan took, and taken from the measurement the stance would sink by that much as the
    // crossing begins -- the approach stance, and with it the level-in, would turn on how long the
    // plan took.
    w.cmd_z = w.target_z = take_over && l.valid ? l.lag_z : l.xz.y();
    w.cmd_vz = 0.0;
    w.cmd_x = take_over && l.valid && l.lag_x_known ? l.lag_x : l.xz.x();
    w.cmd_vx = 0.0;
    w.walk_to_was_set = false;
  }
  phase_ = ExecPhase::APPROACH;
  status_ = "Approach";
  elapsed_ = 0.0;
  reading_watch_.reset();
  tick_dt_ = 0.0;
  tick_cadence_ = rammp::motion::CommandInterval();
  tick_cadence_.delay_intervals = measure.follow_delay_intervals;
  tick_cadence_.jitter_margin = measure.follow_jitter_margin;
  // The follower's delay as the controller has it (In.command_delay_seconds, slewed as the follower
  // slews its own), to slew on from: a first tick that came with a hitch does not leave the lag
  // model long.
  tick_cadence_.seed(in_.command_delay_seconds);
  ramp_attitude_ = false;
  s_ = dot(measure.origin_xy - plan_.origin, plan_.heading);
  was_xy_ = measure.origin_xy;
  // From the speed the robot has (no faster than the plan was made for): the drive may have slowed
  // while the plan was being made, and from the plan's entry speed the command jumped back up only
  // to brake again.
  v_cmd_ = max(0.0, in_.entry_speed_cm_s);
  if (measure.speed_valid) {
    v_cmd_ = clamp(static_cast<double>(measure.speed_cm_s), 0.0, v_cmd_);
  }
  v_hat_ = v_cmd_;
  b_cmd_ = b_cmd_lag_ = measure.origin_z;
  b_offset_ = 0.0;
  level_in_begun_ = false;
  b_offset_until_ = -1.0;
  // The seat command begins again from this run's first measure (kept
  // from the last run it would send the seat where that run left it).
  seat_cmd_ = false;
  seat_cmd_rate_ = 0.0;
  seat_held_ = false;
  seat_serving_ = false;
  seat_plan_logged_ = 1.0e9;
  // The centre wheels' log line from this run's start (kept from the last
  // run it would wait out that run's whole travel first).
  centre_logged_s_ = -1.0e9;
  lowered_down_ = false;
  level_ramp_from_ = -1.0;
  b_cmd_ramp_ = 0.0;
  ramp_rate_ = ramp_accel_ = 1.0;
  ramp_span_ = 0.0;
  dwelling_ = false;
  dwell_for_ = 0.0;
  s_resume_ = 0.0;
  holding_ = false;
  centres_held_ = false;
  reach_lowering_ = false;
  support_ceiling_ = false;
  setting_off_ = false;
  reach_lower_cm_ = 0.0;
  leg_margin_ = in_.tuning.leg_range_margin;
  slow_by_.clear();
  slow_at_ = -1.0;
  latest_axle_ = Axle::FRONT;
  external_cap_ = std::numeric_limits<double>::max();
  operator_scale_ = 1.0;
  operator_paused_ = false;
  operator_turn_ = 0.0;
  yaw_cmd_ = 0.0;
  steering_ = turned_ = turns_on_its_own_ = false;
  yaw_told_ = Vec2d{};
  turned_end_at_ = -1.0;
  seat_height_wait_said_ = false;
  finish_in_place_ = at_far_end_ = false;
  finish_attitude_ = Vec2d{};
  finish_sent_at_ = -1.0;
  finish_wait_for_ = 0.0;
  cmd_still_seconds_ = 0.0;
  // The runtime checks start afresh.
  fault_ = false;
  safety_fault_ = false;
  fault_why_.clear();
  halted_ = false;
  halt_decel_ = 0.0;
  halt_set_up_ = false;
  stopped_ = false;
  legs_home_ = false;
  at_rest_.reset();
  terrain_watch_.reset();
  planted_high_[0].reset();
  planted_high_[1].reset();
  attitude_watch_.reset();
  margin_watch_.reset();
  live_margin_cm_ = 0.0;
  swing_stop_ = false;
  level_in_from_ = -1.0;
  replan_ask_ = false;
  replan_ = ReplanAsk();
  replan_asked_at_ = -std::numeric_limits<double>::max();
  swing_raise_ = 0.0;
  settled_at_ = -1.0;
  seat_sent_for_ = 0.0;
  logged_base_wait_ = false;
  logged_seat_wait_ = false;
  logged_stance_wait_ = false;
  stance_lift_waited_ = 0.0;
  stance_lift_given_up_ = false;
  finish_centre_goal_ = 0.0;
  finish_centre_goal_set_ = false;
  logged_centre_lead_ = false;
  diag_ = ExecDiag();
  // No hard braking cap applies until a tick has worked one out: left at the struct's 0, a Halt
  // before the first tick took any command over kEmergencyOverCmS for one over its cap, and braked
  // the whole stop at twice Deceleration.
  diag_.braking = std::numeric_limits<double>::max();
  prepare();
  seen_ = measure;
  running_ = true;
  log(text("per-wheel crossing begins: %s; the level-in from %.1f cm to %.1f (by %.1f at the "
           "latest), done at %.1f cm",
           plan_class_name(plan_.plan_class), plan_.level_in_from_s, plan_.level_from_s,
           plan_.level_in_latest_s, s_end_));
  return true;
}

bool Executor::adopt(const PlannerInput &in_input, const CurbSchedule &in_plan,
                     std::string &out_why) {
  if (!running_) {
    out_why = "no crossing under way";
    return false;
  }
  if (has_crossing_begun()) {
    out_why = "a wheel has begun to cross: the plan in force is kept";
    return false;
  }
  if (!in_plan.is_valid() || count(in_plan.samples) < 2 ||
      count(in_plan.wheels) != count(wheels_) || count(in_input.legs) != count(wheels_)) {
    out_why = "the new plan does not fit the robot";
    return false;
  }
  if (!planned_attitude_within_limit(in_plan, in_input.tuning, out_why)) {
    return false;
  }
  // A new plan holding up from the start a wheel that is not up -- one standing since the crossing
  // began, or one the level-in has set down -- would never lift it (a planted wheel the plan holds
  // from the start waits for nothing); and once the level-in has begun, one setting down a corner
  // it keeps up was verified with that corner on the ground. Either way the plan in force is kept.
  // (A re-plan made at another speed may hold a corner the other way, Curb.HeldCornerLeadSeconds;
  // one whose input read a standing wheel off the ground may hold it.)
  for (int i = 0; i < count(wheels_); ++i) {
    const ExecWheel &w = wheels_[i];
    const bool held = in_plan.wheels[i].held_from_start;
    const bool up = w.state == WheelState::HELD && !(level_in_begun_ && w.lower);
    if (level_in_begun_ ? held != up : held && w.state != WheelState::HELD) {
      out_why = text("the new plan %s '%s', which %s: the plan in force is kept",
                     held ? "holds up" : "sets down", in_.legs[i].name,
                     up                                       ? "the level-in keeps up"
                     : w.state == WheelState::HELD || w.lower ? "the level-in has set down"
                                                              : "stands on the ground");
      return false;
    }
  }
  // Where the robot is along the new plan: from where it was along the old
  // one (until the next tick measures it).
  const Vec2d was = plan_.origin + plan_.heading * s_;
  const double s_was = s_;
  m_.reset();
  in_ = in_input;
  at_plan_origin(in_, in_plan);
  m_ = std::make_unique<PlanModel>(in_);
  plan_ = in_plan;
  s_ = dot(was - plan_.origin, plan_.heading);
  // The re-plan throttle counts travel: carried into the new plan's frame.
  if (replan_asked_at_ > -std::numeric_limits<double>::max()) {
    replan_asked_at_ += s_ - s_was;
  }
  // A planned stop the robot was resting at is the old plan's: the new plan's own stops take over
  // (one where the robot rests is entered again on the next tick).
  s_resume_ = 0.0;
  dwelling_ = false;
  dwell_for_ = 0.0;
  for (int i = 0; i < count(wheels_); ++i) {
    ExecWheel &w = wheels_[i];
    // A wheel held up whose new plan sets it down (or the other way) keeps
    // what the level-in already did with it.
    if (w.state == WheelState::HELD && !level_in_begun_) {
      w.lower = !plan_.wheels[i].held_from_start;
    }
    w.blocked = false;
    w.blocked_why.clear();
    w.blocked_margin_set = 0;
    w.drift_logged = false;
  }
  replan_ask_ = false;
  prepare();
  log(text("re-planned: %s; done at %.1f cm", plan_class_name(plan_.plan_class), s_end_));
  return true;
}

void Executor::set_operator(double scale, bool paused, double turn) {
  operator_turn_ = is_finite(turn) ? clamp(turn, -1.0, 1.0) : 0.0;
  // Finishing in place, the stick no longer moves the robot: it is braked to
  // rest where it is, and the crossing ends there.
  if (finish_in_place_) {
    operator_scale_ = 0.0;
    operator_paused_ = false;
    return;
  }
  if (running_ && !halted_ && paused != operator_paused_) {
    log(paused ? std::string("pausing: the rider's stick is not held forward")
               : std::string("the rider's stick held forward: going on"));
  }
  operator_scale_ = clamp(scale, 0.0, 1.0);
  operator_paused_ = paused;
}

bool Executor::can_steer() const {
  if (!running_ || halted_ || going_back_ || phase_ == ExecPhase::DONE || turns_on_its_own_ ||
      at_far_end_ || !(in_.tuning.steer_out_deg_per_sec > 0.0f) || count(wheels_) == 0 ||
      (finish_in_place_ && phase_ != ExecPhase::SETTLE)) {
    return false;
  }
  return !any_of(wheels_,
                 [](const ExecWheel &w) { return w.plane != 1 && w.state != WheelState::CLEAR; });
}

double Executor::turned_rise(double s_at) const {
  if (!turned_) {
    return 0.0;
  }
  const Plane &far_side = m_->get_terrain().far_side;
  return far_side.height_at(plan_.origin + plan_.heading * s_at) -
         far_side.height_at(planned_origin_ + planned_heading_ * s_at);
}

void Executor::find_place(const ExecMeasure &measure) {
  if (steering_) {
    follow_heading(measure);
  } else {
    s_ = dot(measure.origin_xy - plan_.origin, plan_.heading);
  }
  was_xy_ = measure.origin_xy;
}

void Executor::follow_heading(const ExecMeasure &measure) {
  const Vec2d heading = unit(measure.forward);
  if (nearly_zero(heading)) {
    return;
  }
  if (!turned_) {
    turned_ = true;
    planned_origin_ = plan_.origin;
    planned_heading_ = plan_.heading;
  }
  m_->face(measure.origin_xy, heading);
  const Terrain &terrain = m_->get_terrain();
  const double cos = max(0.1, m_->normal_share());
  const double travelled = dot(measure.origin_xy - was_xy_, heading);
  double s = s_ + travelled;
  if (phase_ == ExecPhase::SETTLE && !finish_in_place_ && !operator_paused_) {
    // Every wheel down, what is left is the legs' and the seat's way to the plan's end pose.
    s = max(s, s_ + plan_speed_at(s_) * max(0.0, measure.dt));
  }
  // Each wheel still up: its window for this heading, and what it has still to go before it may be
  // set down.
  SmallVector<double, kMaxPlanLegs> left;
  for (int i = 0; i < count(wheels_); ++i) {
    const ExecWheel &w = wheels_[i];
    left.push_back(0.0);
    if (w.plane == 1) {
      continue;
    }
    WheelPlan &p = plan_.wheels[i];
    keep_off_window(m_->radius(i), m_->tyre_width(i), m_->roll_direction(i), terrain.edge_normal,
                    m_->is_climb(), in_.tuning, p.d_up, p.d_down, p.eps, p.lambda);
    const Vec3d &at = measure.legs[i].wheel_world;
    const double past =
        terrain.distance_past_edge(Vec2d(at.x(), at.y())) + (w.landed_past_cm - w.past_edge_cm);
    left.back() = max(0.0, (p.d_down - past) / cos);
    // (The plan's poses past its landing have it on the ground.)
    s = min(s, w.s_land_planned + kSteerAheadCm - left.back());
  }
  // (Back no faster than the poses can follow.)
  s_ = max(s, s_ - kSteerBackCmS * max(0.0, measure.dt));
  for (int i = 0; i < count(wheels_); ++i) {
    if (wheels_[i].plane == 1) {
      continue;
    }
    WheelPlan &p = plan_.wheels[i];
    const double later = s_ + left[i] - p.s_land;
    p.s_land += later;
    p.s_down += later;
    p.s_loaded += later;
    wheels_[i].s_drop += later;
  }
  in_.heading = plan_.heading = heading;
  in_.origin = plan_.origin = measure.origin_xy - heading * s_;
  m_->face(plan_.origin, heading);
}

bool Executor::is_clear_of_edge() {
  turned_end_at_ = turned_end_at_ < 0.0 ? elapsed_ : turned_end_at_;
  if (elapsed_ - turned_end_at_ >= kSteerFinishSeconds) {
    return true;
  }
  const Terrain &terrain = m_->get_terrain();
  for (int i = 0; i < count(wheels_); ++i) {
    const Vec2d roll = m_->roll_direction(i);
    const double reach =
        m_->radius(i) * abs(dot(roll, terrain.edge_normal)) +
        0.5 * m_->tyre_width(i) * abs(dot(Vec2d(-roll.y(), roll.x()), terrain.edge_normal));
    if (wheels_[i].past_edge_cm - reach < in_.tuning.finish_clearance) {
      return false;
    }
  }
  return true;
}

Vec2d Executor::steer_room(const ExecMeasure &measure) const {
  const double most = deg_to_rad(static_cast<double>(in_.tuning.steer_out_deg_per_sec));
  Vec2d room(-most, most);
  auto within = [&room](double least, double greatest) {
    room = Vec2d(max(room.x(), min(0.0, least)), min(room.y(), max(0.0, greatest)));
  };
  const Terrain &terrain = m_->get_terrain();
  const Vec2d forward = unit(measure.forward);
  const Vec2d right(-forward.y(), forward.x());
  const double over = dot(forward, terrain.edge_normal), along = dot(right, terrain.edge_normal);
  // It turns about the middle of its centre wheels, which roll straight.
  double pivot = 0.0;
  int num_centres = 0;
  bool all_down = true;
  for (int i = 0; i < count(wheels_); ++i) {
    all_down = all_down && wheels_[i].plane == 1;
    if (m_->is_centre(i)) {
      pivot += measure.legs[i].xz.x();
      ++num_centres;
    }
  }
  pivot /= max(1, num_centres);
  // No wheel that stands on the far side (or is on its way down to it) back to the edge; and one
  // still up is down a moment from now, close to it: the turn that would take it there is slowed in
  // time for that.
  const double slower = deg_to_rad(static_cast<double>(in_.tuning.steer_out_accel_deg_per_sec2));
  const double v = max(1.0, max(v_hat_, v_cmd_));
  for (int i = 0; i < count(wheels_); ++i) {
    const ExecWheel &w = wheels_[i];
    if (w.stance_up) {
      continue;
    }
    const double to_go = w.plane == 1 ? 0.0 : max(0.0, plan_.wheels[i].s_land - s_);
    const double past =
        w.plane == 1 ? w.past_edge_cm : w.landed_past_cm + to_go * max(0.1, m_->normal_share());
    double up = 0.0, down = 0.0, eps = 0.0, lambda = 0.0;
    keep_off_window(m_->radius(i), m_->tyre_width(i),
                    forward * in_.model.legs[i].roll_direction.x() +
                        right * in_.model.legs[i].roll_direction.y(),
                    terrain.edge_normal, m_->is_climb(), in_.tuning, up, down, eps, lambda);
    // How far past the edge it goes per radian of turn.
    const double per_turn = (measure.legs[i].xz.x() - pivot) * along - m_->leg_y(i) * over;
    const double rate =
        max(0.0, past - down - kSteerEdgeRoomCm) / (max(1e-3, abs(per_turn)) * kSteerEdgeSeconds) +
        slower * to_go / v;
    within(per_turn > 0.0 ? -rate : -most, per_turn < 0.0 ? rate : most);
  }
  // With a wheel still up, over the edge more than along it; with none, not back over it.
  {
    const double off = acos(clamp(over, -1.0, 1.0));
    const double furthest = deg_to_rad(all_down ? kSteerMostDownDeg : kSteerMostDeg);
    const double rate = max(0.0, furthest - off) / kSteerEdgeSeconds;
    within(along > 0.0 ? -rate : -most, along < 0.0 ? rate : most);
  }
  // Its speed times its turn pushes it sideways: no harder than it stands that way.
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  SmallVector<MeasuredWheel, kMaxPlanLegs> ws;
  measured_wheels(measure, 0, 0, xz, ws);
  auto sideways = [&](double accel) {
    const PoseMargin r =
        measured_margin(in_.model, measure.frame, xz, ws, measure.seat, right, accel, accel);
    return r.support >= 3 ? r.dynamic_cm : -1e9;
  };
  const double pushed = sideways(kSteerSideAccelCmS2);
  const double least = static_cast<double>(in_.tuning.min_live_stability_margin_cm);
  double accel = kSteerSideAccelCmS2;
  if (pushed < least) {
    const double still = sideways(0.0);
    accel *= still > least ? (still - least) / max(1e-6, still - pushed) : 0.0;
  }
  within(-accel / v, accel / v);
  return room;
}

void Executor::step_steer(const ExecMeasure &measure, double dt) {
  // (Not while something holds the robot: its margin low or a rim near the terrain is not the
  // time.)
  const bool asked = operator_turn_ != 0.0 && !operator_paused_ && !margin_watch_.hold &&
                     !swing_stop_ && !holding_ && can_steer();
  if (!asked && !steering_) {
    return;
  }
  const Vec2d room = steer_room(measure);
  const double most = deg_to_rad(static_cast<double>(in_.tuning.steer_out_deg_per_sec));
  const double accel =
      max(1e-3, deg_to_rad(static_cast<double>(in_.tuning.steer_out_accel_deg_per_sec2)));
  const double want = asked ? clamp(operator_turn_ * most, room.x(), room.y()) : 0.0;
  yaw_cmd_ = clamp(step_towards(yaw_cmd_, want, accel * dt), room.x(), room.y());
  const bool turning = abs(yaw_cmd_) > 1e-6;
  const double fades = std::exp(-dt / kSteerOwnSeconds);
  yaw_told_ = Vec2d(max(-yaw_cmd_, yaw_told_.x() * fades), max(yaw_cmd_, yaw_told_.y() * fades));
  yaw_asked_at_ = turning ? elapsed_ : yaw_asked_at_;
  const Vec2d heading = unit(measure.forward);
  if (turning && !steering_) {
    steering_ = true;
    yaw_seen_ = yaw_was_ = heading;
    yaw_was_at_ = elapsed_;
    yaw_told_ = Vec2d(max(-yaw_cmd_, 0.0), max(yaw_cmd_, 0.0));
    log(text("steering out: turning with the rider's stick from %.1f cm on", s_));
  }
  if (!steering_) {
    return;
  }
  // No longer told to turn it turns on for a while, as far as its drive is behind: held before it is
  // still, its heading would be one it is seen to leave. But a robot that turns by itself -- it
  // slips, or a drive fails -- is not followed round.
  yaw_seen_ = unit(yaw_seen_ + (heading - yaw_seen_) * clamp(dt / kSteerSeenSeconds, 0.0, 1.0));
  bool still = false;
  if (const double over = elapsed_ - yaw_was_at_; over >= kSteerLookSeconds) {
    const double rate = atan2(yaw_was_.x() * yaw_seen_.y() - yaw_was_.y() * yaw_seen_.x(),
                              dot(yaw_was_, yaw_seen_)) /
                        over;
    still = abs(rate) <= deg_to_rad(kSteerStillDegS);
    turns_on_its_own_ = abs(rate) > kSteerOwnShare * (rate < 0.0 ? yaw_told_.x() : yaw_told_.y()) +
                                        deg_to_rad(kSteerOwnDegS);
    yaw_was_ = yaw_seen_;
    yaw_was_at_ = elapsed_;
  }
  const double since = elapsed_ - yaw_asked_at_;
  if (turns_on_its_own_ || since >= kSteerSettleMostSeconds ||
      (still && since >= kSteerSettleSeconds)) {
    steering_ = false;
    yaw_cmd_ = 0.0;
    log(text("steering out: %s, %.1f deg from the heading the crossing was planned at",
             turns_on_its_own_ ? "over, the robot turning faster than it is told" : "straight on",
             rad_to_deg(acos(clamp(dot(plan_.heading, planned_heading_), -1.0, 1.0)))));
  }
}

bool Executor::can_turn_about() const {
  if (!running_ || halted_ || fault_ || phase_ == ExecPhase::DONE || finish_in_place_ ||
      steering_ || turned_ || dwelling_ || !levelled_ || !has_crossing_begun() ||
      can_finish_in_place()) {
    return false;
  }
  // (With no speed measured, at rest once it has been told to be for a while.)
  return v_cmd_ <= 0.0 &&
         (seen_.speed_valid ? abs(seen_.speed_cm_s) < kStopSpeedCmS
                            : cmd_still_seconds_ >= kUnmeasuredRestSeconds) &&
         !any_of(wheels_, [](const ExecWheel &w) {
           return w.state != WheelState::PLANTED && w.state != WheelState::CLEAR &&
                  !(w.state == WheelState::HELD && !w.lower) &&
                  !(w.state == WheelState::LIFTING &&
                    (w.waits_on_chassis || abs(w.cmd_z - w.target_z) < kClearToleranceCm)) &&
                  !((w.state == WheelState::PLANTING || w.state == WheelState::LOADING) &&
                    (w.waits_on_edge || w.reach_clamped));
         });
}

/** The sample of plan nearest to s. */
static const ScheduleSample &sample_at(const CurbSchedule &plan, double s) {
  return plan.samples[clamp(round_to_int(s / plan.sample_cm), 0, count(plan.samples) - 1)];
}

/** Whether plan has all of set off the ground together somewhere from s to s_clear. */
static bool are_up_together(const CurbSchedule &plan, std::uint32_t set, double s, double s_clear) {
  const int last = count(plan.samples) - 1;
  const int k0 = clamp(floor_to_int(s / plan.sample_cm) - 2, 0, last);
  const int k1 = clamp(ceil_to_int(s_clear / plan.sample_cm) + 2, k0, last);
  for (int k = k0; k <= k1; ++k) {
    if ((set & ~plan.samples[k].airborne_mask) == 0) {
      return true;
    }
  }
  return false;
}

/**
 * How high wheel i is carried over all of its window of plan, its leg at fore/aft x now: a corner's
 * leg swings it as it goes up, a centre's is walked.
 */
static double height_over_window(const PlanModel &m, const CurbSchedule &plan, int i, double x) {
  const WheelPlan &p = plan.wheels[i];
  double top = -std::numeric_limits<double>::max();
  for (int pass = 0; pass < 3; ++pass) {
    for (double k = p.s_clear; k <= p.s_land + 1e-6; k += plan.sample_cm) {
      const ScheduleSample &at = sample_at(plan, k);
      const double there = m.is_centre(i) ? at.x[m.side(i)]
                           : pass == 0    ? x
                                          : m.corner_x(i, top - at.b);
      top = max(top, m.clearance_z(i, m.wheel_xy(i, k, there)));
    }
  }
  return top;
}

/**
 * Whether wheel i, on the ground beside or in its window of plan with the robot standing at s, its
 * chassis at b, is lifted to height top from where it is, at fore/aft x -- a centre wheel from any
 * its plan has it at from there on, where it is walked to (Curb.LiftReachWalk).
 */
static bool lifts_where_it_stands(const PlanModel &m, const CurbSchedule &plan, double margin,
                                  int i, double s, double b, double top, double x) {
  const ScheduleSample &now = sample_at(plan, s);
  auto reaches = [&](double there) {
    const Vec2d r = m.reach(i, there);
    return r.x() <= r.y() && m.leg_z_for_world_z(i, there, top, b, now.pitch_deg, now.roll_deg) <=
                                 r.y() - margin + kClearToleranceCm;
  };
  bool up = reaches(x);
  for (double k = s; !up && m.is_centre(i) && setting_lift_reach_walk.get() != 0 &&
                     k <= plan.wheels[i].s_land + 1e-6;
       k += plan.sample_cm) {
    up = reaches(sample_at(plan, k).x[m.side(i)]);
  }
  return up;
}

bool Executor::turn_about(std::string &out_why) {
  if (!can_turn_about()) {
    out_why = "it does not stand with every wheel on the ground or clear of it";
    return false;
  }
  const bool back = !going_back_;
  CurbSchedule plan;
  if (back && !back_out_plan(in_, plan_, s_, plan, out_why)) {
    return false;
  }
  PlannerInput in = back ? turned_about(in_) : in_ahead_;
  plan = back ? std::move(plan) : plan_ahead_;
  // A wheel that had just landed past the edge stands in the window it has now, or by it with its
  // lift due or nearer to it than the plan has it there; one on its way down past the edge is in it.
  // They are up before the robot moves: their legs have to have them clear of that window from
  // there, and the robot has to stand with them up beside those only its moving brings down. (One
  // that has touched down, waiting on the chassis to put its load on it, stands as the planted do.)
  std::uint32_t by_window = 0;
  {
    PlannerInput there = in;
    there.origin = plan.origin;
    there.heading = plan.heading;
    const PlanModel model(there);
    const double s = dot(seen_.origin_xy - plan.origin, plan.heading);
    std::uint32_t up = 0;
    for (int i = 0; i < count(wheels_); ++i) {
      const ExecWheel &w = wheels_[i];
      const WheelPlan &p = plan.wheels[i];
      const double past = -w.past_edge_cm;
      const bool touches = w.state == WheelState::PLANTED || w.state == WheelState::LOADING;
      up |= !touches && p.s_land > s ? 1u << i : 0u;
      if ((w.state == WheelState::PLANTED && w.plane == 0) || past <= p.d_up - kByWindowCm ||
          past >= p.d_down ||
          (past <= p.d_up && s < p.s_lift_start &&
           (!model.is_centre(i) || abs(seen_.legs[i].xz.x() + sample_at(plan, s).x[model.side(i)]) <
                                       kPermitToleranceCm))) {
        continue;
      }
      // (Raised by what the higher side is found above its plane, which it is whichever way.)
      const double top = height_over_window(model, plan, i, -seen_.legs[i].xz.x()) + swing_raise_;
      if (w.state != WheelState::PLANTED &&
          seen_.legs[i].wheel_world.z() >= top - kClearToleranceCm) {
        continue;
      }
      by_window |= 1u << i;
      if (!lifts_where_it_stands(model, plan, in.tuning.leg_range_margin, i, s, b_cmd_, top,
                                 -seen_.legs[i].xz.x())) {
        out_why =
            text("'%s' is by the edge, and does not lift clear of it from there", in.legs[i].name);
        return false;
      }
    }
    for (int i = 0; i < count(wheels_); ++i) {
      // (One on its way down that is not by the window goes up again well before its lift.)
      const bool lifted = ((by_window >> i) & 1u) != 0;
      if ((lifted || wheels_[i].state == WheelState::PLANTING) &&
          !are_up_together(plan, up | by_window, s, lifted ? max(s, plan.wheels[i].s_clear) : s)) {
        out_why = text("'%s' is not lifted there with the others that are up", in.legs[i].name);
        return false;
      }
    }
  }
  if (back) {
    in_ahead_ = in_;
    plan_ahead_ = plan_;
  }
  // It is begun as any crossing is, and then where the robot is in it: level, each wheel where it
  // stands or is carried, the commands where they are.
  const ExecMeasure now = turned_about(seen_);
  std::vector<ExecWheel> were = std::move(wheels_);
  const ExecCounts counts = counts_;
  const auto cadence = tick_cadence_;
  const double elapsed = elapsed_, tick_dt = tick_dt_, cap = external_cap_;
  const double b_cmd = b_cmd_, b_cmd_lag = b_cmd_lag_, b_offset = b_offset_;
  const double leg_margin = leg_margin_;
  const bool seat_cmd = seat_cmd_;
  const double seat_cmd_x = seat_cmd_x_;
  const double seat_cmd_rate = seat_cmd_rate_;
  std::vector<std::string> said = std::move(pending_);
  if (!begin(in, plan, now, out_why)) {
    // (It was driven a moment ago as it was.)
    wheels_ = std::move(were);
    pending_ = std::move(said);
    running_ = true;
    return false;
  }
  going_back_ = back;
  // (At rest: with no speed measured, begin has it at the plan's entry speed.)
  v_cmd_ = v_hat_ = 0.0;
  counts_ = counts;
  tick_cadence_ = cadence;
  elapsed_ = elapsed;
  tick_dt_ = tick_dt;
  external_cap_ = cap;
  operator_paused_ = true;
  b_cmd_ = b_cmd;
  b_cmd_lag_ = b_cmd_lag;
  b_offset_ = b_offset;
  leg_margin_ = leg_margin;
  seat_cmd_ = seat_cmd;
  seat_cmd_x_ = -seat_cmd_x;
  seat_cmd_rate_ = -seat_cmd_rate; // (eased on from there, not stopped dead)
  level_in_begun_ = lowered_down_ = levelled_ = true;
  level_in_from_ = level_ramp_from_ = elapsed_;
  phase_ = ExecPhase::CROSS;
  for (int i = 0; i < count(wheels_); ++i) {
    ExecWheel &w = wheels_[i];
    const ExecWheel &was = were[i];
    WheelPlan &p = plan_.wheels[i];
    // (One in the air has its landing to come, whichever way; and to be up again first, where it
    // was on its way down.)
    const bool low =
        seen_.legs[i].wheel_world.z() < w.z_top - kClearToleranceCm && -was.past_edge_cm < p.d_down;
    const bool stands = was.state == WheelState::PLANTED ||
                        (was.state == WheelState::LOADING && ((by_window >> i) & 1u) == 0);
    w.state = stands ? WheelState::PLANTED : low ? WheelState::LIFTING : WheelState::CLEAR;
    w.plane = stands ? 1 - was.plane : 0;
    w.lower = false;
    w.cmd_z = w.target_z = was.cmd_z;
    w.cmd_x = -was.cmd_x;
    w.cmd_vz = was.cmd_vz;
    w.cmd_vx = -was.cmd_vx;
    w.on_touch = was.on_touch && stands;
    w.touch_off_cm = was.touch_off_cm;
    w.touch_sure = was.touch_sure && stands;
    w.touched_at_cm = was.touched_at_cm;
    w.touch_read_cm = was.touch_read_cm;
    w.touched_for = was.touched_for;
    w.bare_for = was.bare_for;
    w.since = w.at_aim_at = elapsed_;
    w.stood_inside = ((by_window >> i) & 1u) != 0;
    w.down_first = w.state == WheelState::CLEAR && p.s_land <= s_;
    // (Held up from the drive stance the first time, it stands now, and is lifted as the others.)
    p.held_from_start = p.held_from_start && w.state != WheelState::PLANTED;
  }
  pending_.insert(pending_.begin(), std::make_move_iterator(said.begin()),
                  std::make_move_iterator(said.end()));
  log(back ? "going back out of the crossing" : "going on over the curb again");
  return true;
}

bool Executor::can_finish_in_place() const {
  // (Done already: nothing left to finish.)
  if (!running_ || halted_ || phase_ == ExecPhase::DONE || count(wheels_) == 0 ||
      count(plan_.wheels) != count(wheels_)) {
    return false;
  }
  for (int i = 0; i < count(wheels_); ++i) {
    const ExecWheel &w = wheels_[i];
    // Across: planted on the far surface, taking load there, or being set
    // down on it.
    if (w.plane == 1 && w.state != WheelState::PLANTING) {
      continue;
    }
    if (!lands_clear(i)) {
      return false;
    }
    if (w.plane == 1) {
      continue;
    }
    // Off the ground for its crossing and past its window, over the far surface: it may be set down
    // where it is (landing_work's gate is behind it). A wheel still on the near side, or held up
    // from the drive stance, needs the robot to travel on.
    const bool up = w.state == WheelState::LIFTING || w.state == WheelState::CLEAR;
    if (!up || w.landed_past_cm < plan_.wheels[i].d_down) {
      return false;
    }
  }
  return true;
}

bool Executor::finish_in_place(const std::string &why) {
  if (finish_in_place_) {
    return true;
  }
  if (!can_finish_in_place()) {
    return false;
  }
  finish_in_place_ = true;
  operator_scale_ = 0.0;
  operator_paused_ = false;
  finish_sent_at_ = -1.0;
  // The attitude the base is taken to starts where the plan had it as of
  // the last tick, and moves on to the plan's end from there.
  finish_attitude_ = planned_attitude_;
  // A planned stop's re-pose is the plan's: the finish's own pose takes its
  // place.
  dwelling_ = false;
  const PlanAt end = between(s_end_);
  log(text("finishing in place (%s): braked to rest at %.1f cm, %.1f short of the plan's end; the "
           "wheels still up set down, then the centre wheels home, the base to %+.2f / %+.2f deg "
           "and the seat to %+.1f cm where the robot stands",
           why, s_, max(0.0, s_end_ - s_), end.pitch, end.roll,
           plan_.seat_planned ? plan_.seat_end_x : end.seat_x));
  return true;
}

Executor::PlanAt Executor::step_finish_pose(const ExecMeasure &measure, double dt,
                                            Vec2d &out_end_attitude) {
  PlanAt out = between(s_end_);
  // The chassis as high over the far surface where it stands as the plan has it at its end: on a
  // sloping far surface the plan's height there differs from here by the surface's own rise along
  // the travel still left.
  const Plane &far_side = m_->get_terrain().far_side;
  out.b += far_side.height_at(measure.origin_xy) -
           far_side.height_at(measure.origin_xy + plan_.heading * (s_end_ - s_));
  // The seat where the plan ends it (a planned seat may still be on its way
  // there at the plan's last sample).
  if (plan_.seat_planned) {
    out.seat_x = plan_.seat_end_x;
  }
  // The base turned from where it was to the plan's end attitude no faster
  // than a planned tilt (the legs' servo lag behind it, as along the plan).
  out_end_attitude = Vec2d(out.pitch, out.roll);
  const Vec2d off = out_end_attitude - finish_attitude_;
  const double step =
      max(0.0, static_cast<double>(in_.tuning.tilt_rate_deg_per_sec)) * max(0.0, dt);
  finish_attitude_ = length(off) <= step ? out_end_attitude : finish_attitude_ + unit(off) * step;
  out.pitch = finish_attitude_.x();
  out.roll = finish_attitude_.y();
  return out;
}

double Executor::walk_plan_cap() const {
  // The plan's fore/aft steps at a planned stop, by the re-pose it makes there at rest (Between
  // gives the next sample's from the stop on). Until the robot rests there that re-pose has not
  // begun: the walk is read no further than the stop.
  return has(plan_.samples, next_stop_) && !dwelling_ ? plan_.samples[next_stop_].s - 1e-6
                                                      : std::numeric_limits<double>::max();
}

double Executor::walk_plan_at(int side, double s_at) const {
  return between(min(s_at, walk_plan_cap())).x[side];
}

double Executor::mean_walk_at(int side, double s_at, double half_cm) const {
  // (Steps of half a sample: the plan is a line between its samples -- short of a planned stop,
  // where it steps, and past which it is not read: walk_plan_at.)
  return mean_about([this, side](double at) { return walk_plan_at(side, at); }, s_at, half_cm,
                    0.5 * plan_.sample_cm);
}

double Executor::end_centre_x(double plan_x) const {
  if (phase_ != ExecPhase::SETTLE || !in_.finish.valid || !in_.finish.has_centre_x) {
    return plan_x;
  }
  return finish_centre_goal_set_ ? finish_centre_goal_ : in_.finish.centre_x;
}

double Executor::margin_with_centres_at(const ExecMeasure &measure, std::uint32_t without,
                                        double dx) const {
  const int n = count(wheels_);
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  SmallVector<MeasuredWheel, kMaxPlanLegs> ws;
  for (int i = 0; i < n; ++i) {
    const bool centre = m_->is_centre(i);
    xz.push_back(measure.legs[i].xz + Vec2d(centre ? dx : 0.0, 0.0));
    MeasuredWheel &w = ws.emplace_back();
    w.centre = measure.legs[i].wheel_world + (centre ? measure.frame.x * dx : Vec3d{});
    w.support = is_support(i) && !((without >> i) & 1u);
    w.gradient =
        (wheels_[i].plane == 1 ? m_->get_terrain().far_side : m_->get_terrain().near_side).gradient;
  }
  const PoseMargin r = measured_margin(in_.model, measure.frame, xz, ws, measure.seat,
                                       measure.forward, margin_accel_of(in_), margin_decel_of(in_));
  return r.support >= 3 ? r.dynamic_cm : -1e9;
}

void Executor::step_stance_lift(const ExecMeasure &measure, double dt) {
  const FinishStance &f = in_.finish;
  if (!f.valid || stance_lift_given_up_) {
    return;
  }
  std::uint32_t mask = 0, lifts = 0;
  for (int i = 0; i < count(wheels_); ++i) {
    const ExecWheel &w = wheels_[i];
    if (f.lifts_leg(i) && w.plane == 1) {
      lifts |= 1u << i;
      mask |= !w.stance_up && w.state == WheelState::PLANTED ? 1u << i : 0u;
    }
  }
  const Tuning &t = in_.tuning;
  const double need = max(static_cast<double>(t.min_stability_margin),
                          static_cast<double>(t.min_live_stability_margin_cm));
  // The centre wheels led forward of the stance while the seat is still forward
  // (Curb.FinishCentreLead): the wheels the robot stands on with the lifted ones up are the centre
  // wheels and the rear corners, and the further forward the centre wheels the further forward the
  // mass may be over them. Each tick, the least fore/aft from the stance's on -- within what both
  // 5-bars reach where they stand -- that has the robot kSeatHoldMarginCm more than it needs inside
  // them with those wheels up: as the seat comes back aft it falls, and the centre wheels come back
  // to the stance's with it.
  // (Not on the way back out: forward of the stance is aft of it there, and the seat comes back
  // the other way.)
  if (f.has_centre_x && finish_centre_lead_on() && !going_back_ && lifts != 0) {
    double hi = std::numeric_limits<double>::max(), now = -std::numeric_limits<double>::max();
    for (int side = 0; side < 2; ++side) {
      const int c = centre_[side];
      if (c == kNone) {
        continue;
      }
      now = max(now, measure.legs[c].xz.x());
      // The most forward this 5-bar stands its wheel at its height.
      double most = f.centre_x;
      for (double x = f.centre_x; x <= f.centre_x + 40.0; x += 1.0) {
        const Vec2d r = m_->reach(c, x);
        const double m = leg_margin_;
        if (r.x() > r.y() || wheels_[c].cmd_z < r.x() + m || wheels_[c].cmd_z > r.y() - m) {
          break;
        }
        most = x;
      }
      hi = min(hi, most);
    }
    double goal = f.centre_x;
    if (hi < std::numeric_limits<double>::max() && now > -std::numeric_limits<double>::max()) {
      const double want = need + kSeatHoldMarginCm;
      goal = hi;
      for (double x = f.centre_x; x <= hi + 1e-6; x += 1.0) {
        if (margin_with_centres_at(measure, lifts, x - now) >= want) {
          goal = x;
          break;
        }
      }
    }
    if (goal > f.centre_x + 0.5 && !logged_centre_lead_) {
      logged_centre_lead_ = true;
      log(text(
          "into the drive stance: the centre wheels led to %+.1f cm (the stance's %+.1f) while the "
          "seat comes back, for the robot to stand inside them with the lifted wheels up",
          goal, f.centre_x));
    }
    finish_centre_goal_ = goal;
    finish_centre_goal_set_ = true;
  }
  if (mask == 0) {
    return;
  }
  // The wheels the stance keeps down carrying the robot, as measured -- the seat where it is, the
  // centre wheels where they are -- braking and speeding up: as the planner asks of a pose with
  // wheels off the ground.
  const double margin = margin_without(measure, mask);
  if (margin < need) {
    if (!logged_stance_wait_) {
      logged_stance_wait_ = true;
      log(text("into the drive stance: its lifted wheels wait, the robot %.2f cm inside the wheels "
               "it keeps down (%.1f needed) -- the seat and the centre wheels on their way",
               margin, need));
    }
    // Waiting with nothing left to come (the seat and the centre wheels
    // there): for a while, then left to the hand-back.
    bool there = !f.has_seat_x || !in_.model.seat.shifts() || !seat_cmd_ ||
                 abs(seat_cmd_x_ - f.seat_x) <= kSeatSettleCm;
    for (int side = 0; side < 2 && there; ++side) {
      const int c = centre_[side];
      there = c == kNone || !f.has_centre_x ||
              abs(wheels_[c].cmd_x -
                  (finish_centre_goal_set_ ? finish_centre_goal_ : f.centre_x)) <= kExecCaughtUpCm;
    }
    stance_lift_waited_ = there ? stance_lift_waited_ + max(0.0, dt) : 0.0;
    if (stance_lift_waited_ >= kFinishLiftWaitSeconds) {
      stance_lift_given_up_ = true;
      log(text("into the drive stance: the robot %.2f cm inside the wheels it keeps down with the "
               "seat and the centre wheels there (%.1f needed): its wheels are left down, for the "
               "hand-back to lift",
               margin, need));
    }
    return;
  }
  for (int i = 0; i < count(wheels_); ++i) {
    if ((mask >> i) & 1u) {
      wheels_[i].stance_up = true;
      set_state(i, WheelState::HELD,
                text("lifted into the drive stance, to %+.1f cm: the robot %.2f cm inside the "
                     "wheels it keeps down",
                     f.lift_z[i], margin));
    }
  }
}

bool Executor::stance_lifts_done() const {
  const FinishStance &f = in_.finish;
  if (!f.valid || stance_lift_given_up_) {
    return true;
  }
  for (int i = 0; i < count(wheels_); ++i) {
    if (f.lifts_leg(i) && (!wheels_[i].stance_up || abs(wheels_[i].cmd_z - wheels_[i].target_z) >
                                                        in_.tuning.settle_tolerance)) {
      return false;
    }
  }
  return true;
}

void Executor::halt(const std::string &why) {
  if (!running_ || halted_) {
    return;
  }
  halted_ = true;
  halt_set_up_ = false;
  stopped_ = false;
  legs_home_ = false;
  at_rest_.reset();
  // Braked at Deceleration -- twice that where a hard braking cap was
  // already under the command (an imminent collision).
  const double dec = max(1.0, static_cast<double>(in_.tuning.deceleration));
  halt_decel_ = v_cmd_ > diag_.braking + kEmergencyOverCmS ? 2.0 * dec : dec;
  phase_ = ExecPhase::HALTED;
  status_ = text("Halted: %s", why);
  log(text("halted (%s): braking from %.1f cm/s at %.0f cm/s^2, every leg holding its target", why,
           v_cmd_, halt_decel_));
}

void Executor::fault(const std::string &why, bool safety) {
  if (!running_ || halted_) {
    return;
  }
  fault_ = true;
  safety_fault_ = safety;
  fault_why_ = why;
  log(text("fault: %s", why));
  halt(why);
}

bool Executor::take_replan_ask(ReplanAsk &out) {
  if (!replan_ask_) {
    return false;
  }
  replan_ask_ = false;
  out = replan_;
  return true;
}

void Executor::ask_replan(const std::string &why, const Vec2d &refit_cm, bool heading) {
  if (halted_ || replan_ask_ || has_crossing_begun() || s_ - replan_asked_at_ < kReplanEveryCm) {
    return;
  }
  replan_ask_ = true;
  replan_.why = why;
  replan_.refit_cm = refit_cm;
  replan_.heading = heading;
  replan_asked_at_ = s_;
  ++counts_.replan_asks;
  log(text("re-plan asked: %s", why));
}

double Executor::swing_raise_cm(const LevelState &level) const {
  // The higher side -- a climb's far surface, a descent's near one -- found
  // above its plane: a lifted wheel goes over it that much higher.
  const Vec2d bias = level.get_bias();
  return max(0.0, m_ && m_->is_climb() ? bias.y() : bias.x());
}

Vec2d Executor::bias_under(int leg, const Vec2d &bias) const {
  const ExecWheel &w = wheels_[leg];
  Vec2d under =
      w.ground_seen ? Vec2d(bias.x(), min(bias.y(), ground_under(leg) + kGroundLowerCm)) : bias;
  if (w.on_touch) {
    double &here = under[w.plane == 1 ? 1 : 0];
    here = max(here, w.touch_off_cm);
  }
  return under;
}

double Executor::traces_low_cm() const {
  // (The least any wheel has it, of two or more: a tyre climbs a strip before that is traced under
  // it. Nor lower than traced: a tyre gives under its load.)
  double low = std::numeric_limits<double>::max();
  int wheels = 0;
  for (const ExecWheel &w : wheels_) {
    low = w.on_trace ? min(low, w.over_trace_cm) : low;
    wheels += w.on_trace ? 1 : 0;
  }
  return wheels >= 2 ? max(0.0, low) : 0.0;
}

double Executor::ground_under(int leg) const {
  return wheels_[leg].ground_off_cm + traces_low_cm();
}

namespace {
/**
 * How high (cm) a tyre of this radius stands at xy on ground traced where it has rolled: on the
 * highest there, each less by what the tyre curves up to it. What is traced under it now has the
 * share given in what is kept of that place, or starts a new one with what is taken for it; what
 * is further off than height_cm up the tyre is forgotten.
 */
double tyre_on(SmallVector<Vec3d, kTracedMost> &traced, const Vec2d &xy, double now, double share,
               double taken, double radius_cm, double height_cm) {
  const auto square = [&](const Vec3d &p) {
    const Vec2d apart = Vec2d(p.x(), p.y()) - xy;
    return dot(apart, apart);
  };
  int here = kNone;
  for (int k = count(traced) - 1; k >= 0; --k) {
    if (square(traced[k]) > 2.0 * radius_cm * height_cm) {
      traced.erase(static_cast<std::size_t>(k));
      here -= here == kNone ? 0 : 1;
    } else if (square(traced[k]) <
               (here == kNone ? kTracedEveryCm * kTracedEveryCm : square(traced[here]))) {
      here = k;
    }
  }
  if (here == kNone) {
    traced.push_back(Vec3d(xy.x(), xy.y(), taken));
  } else {
    traced[here][2] += (now - traced[here].z()) * share;
  }
  double height = std::numeric_limits<double>::lowest();
  for (const Vec3d &p : traced) {
    height = max(height, p.z() - square(p) / (2.0 * max(1.0, radius_cm)));
  }
  return height;
}
} // namespace

void Executor::measure_wheels(const ExecMeasure &measure, const Vec2d &bias, double dt) {
  const Terrain &terrain = m_->get_terrain();
  const double carry_n = static_cast<double>(setting_load_touch_n.get());
  for (int i = 0; i < count(wheels_); ++i) {
    ExecWheel &w = wheels_[i];
    const ExecLeg &l = measure.legs[i];
    const Vec2d xy(l.wheel_world.x(), l.wheel_world.y());
    w.past_edge_cm = terrain.distance_past_edge(xy);
    if (w.meas_z_known && dt > 1e-6) {
      w.meas_vz += ((l.xz.y() - w.meas_z) / dt - w.meas_vz) * min(1.0, dt / kStallFilterSeconds);
    }
    w.meas_z = l.xz.y();
    w.meas_z_known = true;
    w.plant_top_z = max(w.plant_top_z, w.meas_z);
    w.landed_past_cm = w.past_edge_cm;
    if (!m_->is_centre(i)) {
      const double shift =
          m_->corner_x(i, m_->support_z(i, xy, true) - measure.origin_z) - l.xz.x();
      w.landed_past_cm = terrain.distance_past_edge(xy + measure.forward * shift);
    }
    w.over_far = is_airborne(w.state) && w.state != WheelState::PLANTING ? w.past_edge_cm >= 0.0
                                                                         : w.plane == 1;
    w.raw_bottom_cm =
        l.wheel_world.z() -
        m_->contact_centre_z(i, xy, w.over_far, measure.attitude_deg.x(), measure.attitude_deg.y());
    const bool carries =
        w.state == WheelState::PLANTED && l.load && carry_n > 0.0 && l.load_n > carry_n;
    // It stands where it met the ground, if that is what it met: a load read that is not there, or a
    // jolt, says so too. The ground does not give: its leg presses on, slowly, for
    // kTouchSureSeconds, and a wheel that has gone down with it has the rest of its way to go. (Its
    // height read over kLoadTouchSeconds, not at a tick: readings jitter.) Or another one stands
    // there that is sure of it: then it stands at that one's height, pressed in as far. From then
    // on it is held there, no higher than it is found since; with next to nothing on it -- bounced,
    // or lifted with its corner of the robot -- it goes on down, to where the ground was found at
    // the lowest.
    if (w.on_touch || w.touch_sure) {
      w.touch_read_cm += (w.raw_bottom_cm - w.touch_read_cm) * min(1.0, dt / kLoadTouchSeconds);
    }
    if (w.on_touch) {
      const bool held = l.load && l.load_n > kTouchHeldShare * carry_n;
      w.touched_for += dt;
      w.bare_for = held ? 0.0 : w.bare_for + dt;
      if (w.touched_for <= kLoadTouchSeconds) {
        w.touched_at_cm = w.touch_read_cm;
      }
      const bool tried = w.touched_for > kTouchSureSeconds;
      const bool gave = !w.touch_sure && tried && w.touch_read_cm < w.touched_at_cm - kTouchGivesCm;
      bool sure = w.touch_sure || (tried && !gave && w.bare_for <= kLoadSeconds &&
                                   w.touch_read_cm < w.touched_at_cm + kTouchSameCm);
      for (const ExecWheel &o : wheels_) {
        if (!sure && held && !gave && o.on_touch && o.touch_sure && o.plane == w.plane &&
            abs(o.touch_read_cm - w.touch_read_cm) < kTouchSameCm) {
          sure = true;
          w.touch_off_cm = min(w.touch_off_cm, o.touch_off_cm);
        }
      }
      w.touch_off_cm = min(w.touch_off_cm, w.touch_read_cm + kGroundLowerCm) -
                       (sure && held ? 0.0 : kTouchReleaseCmS * dt);
      w.touch_sure = sure;
      w.on_touch = (w.state == WheelState::LOADING || w.state == WheelState::PLANTED) && !gave &&
                   (!tried || w.touch_off_cm > (w.plane == 1 ? bias.y() : bias.x()));
      if (!w.on_touch && !sure && w.state == WheelState::LOADING) {
        w.loading = 0.0;
        if (gave && !halted_) {
          const int touches = w.touches;
          set_state(i, WheelState::PLANTING, "it met nothing there");
          w.touches = touches;
        }
      }
    }
    // (Kept while it stands: were it dropped as its load falls under that, the legs would press
    // after the traces, and ease again as its load rose.)
    w.on_trace = w.on_trace && w.state == WheelState::PLANTED;
    // Set down on the far surface, or on its way: where the trace under it finds that. (Not by the
    // edge line, nor what is no part of the surface: the landing check has those.)
    for (const TerrainProbe &p : measure.probes) {
      if (w.plane != 1 || p.leg != i || !p.hit || abs(p.ahead_cm) > 1e-3 ||
          terrain.distance_past_edge(p.xy) < kTerrainFaceBandCm) {
        continue;
      }
      const double off = p.z - terrain.far_side.height_at(p.xy);
      if (abs(off - bias.y()) <= in_.tuning.landing_tolerance_cm + kTerrainToleranceCm) {
        const double share = min(1.0, dt / kGroundSeconds);
        if (!w.ground_seen) {
          w.trace_off_cm = bias.y();
          w.traced.clear();
        }
        w.trace_off_cm += (off - w.trace_off_cm) * share;
        w.ground_seen = true;
        const double under =
            tyre_on(w.traced, xy, off, share, w.trace_off_cm, m_->radius(i),
                    static_cast<double>(in_.tuning.landing_tolerance_cm) + kTerrainToleranceCm);
        // (Its leg's height moves a corner wheel a little fore and aft: over the edge of a joint
        // and back, for as long as it stood there.)
        const double by = w.state == WheelState::PLANTED ? kGroundSlope * length(xy - w.ground_xy)
                                                         : std::numeric_limits<double>::max();
        w.ground_off_cm = clamp(under, w.ground_off_cm - by, w.ground_off_cm + by);
        w.ground_xy = xy;
        if (carries) {
          if (!w.on_trace) {
            w.over_trace_cm = traces_low_cm();
            w.on_trace = true;
          }
          w.over_trace_cm += (w.raw_bottom_cm - w.ground_off_cm - w.over_trace_cm) * share;
        }
      }
    }
  }
  for (int i = 0; i < count(wheels_); ++i) {
    ExecWheel &w = wheels_[i];
    const Vec2d under = bias_under(i, bias);
    w.bottom_cm = w.raw_bottom_cm - (w.over_far ? under.y() : under.x());
  }
}

double predicted_lift_margin(const PlanModel &m, const CurbSchedule &plan, int leg, double s,
                             std::span<const double> up_until_s, double &out_at) {
  // From S until the wheel has taken load again, at the plan's poses: it up, and every late wheel
  // -- up where the plan has it down by now -- still up until up_until_s (one on time lands as the
  // plan has it). Only where those sets are not the plan's own -- there its verification holds (a
  // lift on the plan's position, no wheel late, checks nothing).
  out_at = s;
  if (!has(plan.wheels, leg) || count(plan.samples) == 0) {
    return std::numeric_limits<double>::max();
  }
  const WheelPlan &p = plan.wheels[leg];
  const double ds = plan.sample_cm;
  const int last = count(plan.samples) - 1;
  const int k0 = clamp(ceil_to_int(s / ds), 0, last);
  const int k1 = clamp(ceil_to_int(p.s_loaded / ds), k0, last);
  const int nw = count(plan.wheels);
  // The centre 5-bars, by side.
  int centre[2] = {kNone, kNone};
  for (int j = 0; j < nw && j < m.num_legs(); ++j) {
    if (m.is_centre(j)) {
      centre[m.side(j)] = j;
    }
  }
  // A plan whose rear lifts may follow a centre wheel's touchdown (Curb.RearLiftAtCentreTouchdown):
  // such a wheel, down on time, carries for its rear's lift as the plan has it.
  const bool late_carry = plan.touch_carries;
  double least = std::numeric_limits<double>::max();
  for (int k = k0; k <= k1; k += 2) {
    const ScheduleSample &sm = plan.samples[k];
    if (sm.s >= p.s_loaded) {
      // It has taken load here: down, as the plan has it (the plan may
      // lift the next wheel on this very sample).
      break;
    }
    if (sm.approach) {
      continue;
    }
    std::uint32_t air = sm.airborne_mask | (1u << leg);
    for (int j = 0; j < nw && j < count(up_until_s); ++j) {
      air |= j != leg && sm.s < up_until_s[j] ? 1u << j : 0u;
    }
    if (air == sm.airborne_mask) {
      continue;
    }
    InstantQuery q;
    q.s = sm.s;
    q.pitch_deg = sm.pitch_deg;
    q.roll_deg = sm.roll_deg;
    q.airborne = air;
    for (int j = 0; j < nw; ++j) {
      const WheelPlan &pj = plan.wheels[j];
      q.on_far |= !((air >> j) & 1u) && sm.s >= pj.s_loaded ? 1u << j : 0u;
      q.touching |= ((sm.airborne_mask >> j) & 1u) && sm.s + 0.5 * ds >= pj.s_down ? 1u << j : 0u;
    }
    for (int side = 0; side < 2; ++side) {
      if (centre[side] != kNone) {
        q.x[centre[side]] = sm.x[side];
      }
    }
    if (late_carry) {
      // (Not a late wheel: one still up past its touchdown.)
      std::uint32_t carry = plan.carried_at(sm.s, sm.airborne_mask);
      for (int j = 0; j < nw && j < count(up_until_s); ++j) {
        carry &= sm.s < up_until_s[j] ? ~(1u << j) : ~0u;
      }
      carry_touching_centres(m, q, carry);
    }
    const InstantResult r = m.evaluate(q, sm.b, /*at_guess=*/true);
    const double margin = r.support >= 3 ? r.margin : -1e9;
    if (margin < least) {
      least = margin;
      out_at = sm.s;
    }
  }
  return least;
}

double Executor::predicted_margin(int leg, const ExecMeasure &measure, double &out_at) const {
  // Each wheel up now that the plan has down by now: up until it has been set down and loaded --
  // the travel to where it may be (landing_work's gate), then its work at the speed the robot has,
  // kLateWorkFactor times as long (it is late: slower than planned).
  SmallVector<double, kMaxPlanLegs> up_until;
  const double v = max(max(v_hat_, v_cmd_), 1.0);
  for (int j = 0; j < count(wheels_); ++j) {
    double until = -std::numeric_limits<double>::max();
    if (j != leg && !is_support(j) && s_ >= plan_.wheels[j].s_loaded) {
      double gate = 0.0, work = 0.0;
      landing_work(j, measure, gate, work);
      until = s_ + gate + v * work * kLateWorkFactor;
    }
    up_until.push_back(until);
  }
  return predicted_lift_margin(*m_, plan_, leg, s_, up_until, out_at);
}

void Executor::set_commanded(int leg, double x, double z) {
  x = going_back_ ? -x : x;
  if (has(wheels_, leg)) {
    if (!nearly_equal(wheels_[leg].cmd_x, x, 1e-4)) {
      // (Not where it was sent: its walk begins again from rest there.)
      wheels_[leg].cmd_vx = 0.0;
      wheels_[leg].walk_to_was_set = false;
    }
    wheels_[leg].cmd_x = x;
    if (!nearly_equal(wheels_[leg].cmd_z, z, 1e-4)) {
      wheels_[leg].cmd_z = z;
      wheels_[leg].cmd_vz = 0.0;
    }
  }
}

Executor::PlanAt Executor::between(double s_at) const {
  PlanAt out;
  const int last = count(plan_.samples) - 1;
  const double u = clamp(s_at / plan_.sample_cm, 0.0, static_cast<double>(last));
  const int k = clamp(floor_to_int(u), 0, last - 1);
  const ScheduleSample &p0 = plan_.samples[k];
  const ScheduleSample &p1 = plan_.samples[k + 1];
  const double a = p0.stop ? 1.0 : u - k;
  out.b = lerp(p0.b, p1.b, a) + turned_rise(s_at);
  out.pitch = lerp(p0.pitch_deg, p1.pitch_deg, a);
  out.roll = lerp(p0.roll_deg, p1.roll_deg, a);
  out.x[0] = lerp(p0.x[0], p1.x[0], a);
  out.x[1] = lerp(p0.x[1], p1.x[1], a);
  out.seat_x = lerp(p0.seat_x, p1.seat_x, a);
  out.v = lerp(p0.v, p1.v, u - k);
  return out;
}

double Executor::plan_height_at(double s_at) const {
  const int last = count(plan_.samples) - 1;
  const double u = clamp(s_at / plan_.sample_cm, 0.0, static_cast<double>(last));
  const int k = clamp(floor_to_int(u), 0, last - 1);
  const ScheduleSample &p0 = plan_.samples[k];
  return lerp(p0.b, plan_.samples[k + 1].b, p0.stop ? 1.0 : u - k) + turned_rise(s_at);
}

double Executor::plan_centre_x_at(int side, double s_at) const {
  const int last = count(plan_.samples) - 1;
  const double u = clamp(s_at / plan_.sample_cm, 0.0, static_cast<double>(last));
  const int k = clamp(floor_to_int(u), 0, last - 1);
  const ScheduleSample &p0 = plan_.samples[k];
  return lerp(p0.x[side], plan_.samples[k + 1].x[side], p0.stop ? 1.0 : u - k);
}

double Executor::plan_speed_at(double s_at) const {
  const int last = count(plan_.samples) - 1;
  const double u = clamp(max(s_at, s_resume_ + plan_.sample_cm) / plan_.sample_cm, 0.0,
                         static_cast<double>(last));
  const int k = clamp(floor_to_int(u), 0, last - 1);
  return lerp(plan_.samples[k].v, plan_.samples[k + 1].v, u - k);
}

bool Executor::is_lift_stalled_on_ground(int leg, const ExecMeasure &measure) const {
  const ExecWheel &w = wheels_[leg];
  const ExecLeg &l = measure.legs[leg];
  if (w.state != WheelState::LIFTING || w.bottom_cm > kTouchCm) {
    return false;
  }
  // Unloading, its leg is pressed up by the ground until the lag model has it above where the
  // ground holds it; still there once the model is kTrackingErrorCm above it, and not rising, it
  // has stalled -- once it has had kUnloadSeconds to come off: in its first ticks a loaded leg's
  // servos are still starting, behind a lag model that has no start in it, and it is not stalled.
  const bool behind_model = elapsed_ - w.since > kUnloadSeconds &&
                            l.lag_z - l.xz.y() > kTrackingErrorCm && w.meas_vz <= kStallSpeedCmS;
  return behind_model || elapsed_ - w.since > kUnloadStallFactor * kUnloadSeconds;
}

void Executor::prepare() {
  const int n = count(wheels_);
  const double ds = plan_.sample_cm;
  // Each lifted wheel's carry, as the planner timed it: the most its clearance profile asks over
  // its window -- a corner at the fore/aft its 4-bar puts it at that height -- and where its drop
  // begins.
  for (int i = 0; i < n; ++i) {
    const WheelPlan &p = plan_.wheels[i];
    ExecWheel &w = wheels_[i];
    auto x_at = [&](double at, double world_z) {
      const PlanAt a = between(at);
      return m_->is_centre(i) ? a.x[m_->side(i)] : m_->corner_x(i, world_z - a.b);
    };
    w.z_top = -std::numeric_limits<double>::max();
    for (int pass = 0; pass < 4; ++pass) {
      double top = -std::numeric_limits<double>::max();
      for (double at = p.s_clear; at <= p.s_land + 1e-6; at += ds) {
        const double z_at = pass == 0 ? in_.legs[i].measured.y() + between(at).b : w.z_top;
        top = max(top, m_->clearance_z(i, m_->wheel_xy(i, at, x_at(at, z_at))));
      }
      w.z_top = pass == 0 ? top : max(w.z_top, top);
    }
    w.s_drop = w.s_land_planned = p.s_land;
    double z_max = -std::numeric_limits<double>::max();
    for (double at = p.s_land; at >= p.s_land - 2.5 * m_->radius(i); at -= ds) {
      const double z = m_->clearance_z(i, m_->wheel_xy(i, at, x_at(at, w.z_top)));
      if (z > z_max + 1e-6) {
        z_max = z;
        w.s_drop = at;
      }
    }
  }
  // Done: past the last load, the centre wheels home (where they began),
  // every wheel's trailing tyre finish_clearance past the edge.
  double last_loaded = 0.0;
  for (const WheelPlan &p : plan_.wheels) {
    last_loaded = max(last_loaded, p.s_loaded);
  }
  const Tuning &t = in_.tuning;
  s_end_ = plan_.samples.back().s;
  for (int k = clamp(ceil_to_int(last_loaded / ds), 0, count(plan_.samples) - 1);
       k < count(plan_.samples); ++k) {
    const ScheduleSample &sm = plan_.samples[k];
    // The plan's tilt eased back to level there (a tilted plan eases out over its last samples:
    // done short of that, the base was still inclined as the crossing ended).
    bool home = inclination_deg(sm.pitch_deg, sm.roll_deg) <= kDonePlanTiltDeg;
    for (int side = 0; side < 2 && home; ++side) {
      if (centre_[side] != kNone) {
        home = abs(sm.x[side] - in_.legs[centre_[side]].measured.x()) <= 0.25;
      }
    }
    for (int i = 0; i < n && home; ++i) {
      double x = m_->is_centre(i) ? sm.x[m_->side(i)] : in_.legs[i].measured.x();
      if (!m_->is_centre(i)) {
        for (int pass = 0; pass < 2; ++pass) {
          x = m_->corner_x(i, m_->support_z(i, m_->wheel_xy(i, sm.s, x), true) - sm.b);
        }
      }
      home = m_->distance_past(i, sm.s, x) - m_->radius(i) >= t.finish_clearance;
    }
    if (home) {
      s_end_ = sm.s;
      break;
    }
  }
  next_stop_ = kNone;
  for (int k = 0; k < count(plan_.samples); ++k) {
    if (plan_.samples[k].stop && plan_.samples[k].s > s_ - 1.0) {
      next_stop_ = k;
      break;
    }
  }
}

double Executor::reach_room() const {
  // The chassis may come down below the plan's height as far as the plan's corridor here lets every
  // leg still reach (BLo, leg_margin_ kept). (The plan has no corridor before its level-in
  // ends.)
  const ScheduleSample *sm = plan_.sample_at(s_);
  if (!sm || dwelling_ || s_ < plan_.level_from_s) {
    return 0.0;
  }
  return max(0.0, between(s_).b - (sm->b_lo + turned_rise(s_) + leg_margin_));
}

double Executor::reach_drop() const {
  double drop = 0.0;
  for (const ExecWheel &w : wheels_) {
    if ((w.state == WheelState::PLANTING || w.state == WheelState::LOADING) && w.reach_clamped) {
      drop = max(drop, w.reach_deficit_cm);
    }
  }
  return drop;
}

double Executor::reach_gate(int leg) const {
  // What the chassis cannot come down by here (reach_room) comes with travel.
  const double need = wheels_[leg].reach_deficit_cm - reach_room();
  if (need <= 0.05) {
    return 0.0;
  }
  const double from = between(s_).b;
  for (double d = 0.0; d <= kReachGateCm; d += 1.0) {
    if (between(s_ + d).b <= from - need + 0.05) {
      return d;
    }
  }
  return 0.0;
}

double Executor::eased_lift_speed(int leg, double target_z) const {
  const Tuning &t = in_.tuning;
  const WheelPlan &p = plan_.wheels[leg];
  const ExecWheel &w = wheels_[leg];
  const double leg_speed = max(1.0, static_cast<double>(t.leg_speed));
  if (p.lift_speed <= 0.0 || p.lift_speed >= leg_speed) {
    return leg_speed;
  }
  // The rise left over the time left to its window (less the servo lag
  // and a settle): no slower than keeps it clear in time.
  const double cos = max(0.1, m_->normal_share());
  const double to_window = max(0.0, (p.d_up - w.past_edge_cm) / cos);
  const double left = seconds_to(s_ + to_window) - t.servo_lag_seconds - kLegSettleSeconds;
  const double rise = max(0.0, target_z - w.cmd_z);
  const double needed = rise / max(left, static_cast<double>(kMinDeadlineSeconds));
  return clamp(max(p.lift_speed, needed), p.lift_speed, leg_speed);
}

double Executor::seconds_to(double s_at) const {
  if (s_at - s_ > kMostTravelCm) { // (a wheel measured nowhere near the curb: not step by step)
    return (s_at - s_) / max(0.5, max(v_hat_, v_cmd_));
  }
  const double ds = plan_.sample_cm;
  double seconds = 0.0;
  for (double at = s_; at < s_at - 1e-6; at += ds) {
    const double step = min(ds, s_at - at);
    seconds += step / max(0.5, min(max(v_hat_, v_cmd_), plan_speed_at(at + 0.5 * step)));
  }
  return seconds;
}

double Executor::ramped_target(int leg, double stance_z, double target, double ramp,
                               const PlanAt &ahead) const {
  // The ramp blends the stance into the terrain's targets at the chassis height the ramp began at;
  // the chassis' rise since (BCmd stepping at its own rate toward the plan's height) is the leg's
  // at once, as after the level-in -- not held back by the ramp, which left the corners carried up
  // with it short of their window.
  const double rise = m_->leg_z_for_world_z(leg, 0.0, 0.0, b_cmd_, ahead.pitch, ahead.roll) -
                      m_->leg_z_for_world_z(leg, 0.0, 0.0, b_cmd_ramp_, ahead.pitch, ahead.roll);
  return lerp(stance_z, target - rise, ramp) + rise;
}

double Executor::tick_lead_cm() const {
  return min(max(v_hat_, v_cmd_) * tick_dt_, kMaxTickLeadCm);
}

double Executor::hip_walk_cm_s(const ExecLeg &l, double height_rate_cm_s) {
  double most = std::numeric_limits<double>::max();
  const double rates[2] = {l.hip_max_rate.x(), l.hip_max_rate.y()};
  const double per_x[2] = {abs(l.hip_turn_per_cm_x.x()), abs(l.hip_turn_per_cm_x.y())};
  const double per_z[2] = {abs(l.hip_turn_per_cm_z.x()), abs(l.hip_turn_per_cm_z.y())};
  for (int k = 0; k < 2; ++k) {
    if (rates[k] > 0.0 && per_x[k] > 1e-6) {
      const double left = kHipRateShare * rates[k] - per_z[k] * abs(height_rate_cm_s);
      most = min(most, max(0.0, left) / per_x[k]);
    }
  }
  return most;
}

double Executor::follow_delay_seconds() const {
  // The delay the follower runs (slewed), not the estimate it slews toward; with none
  // (PlannerInput::follower), a command reaches its servo half a tick late on average.
  return in_.follower ? tick_cadence_.slewed_delay() : 0.5 * tick_cadence_.interval;
}

double Executor::leg_start_seconds() const {
  // (The follower's delay at this run's rate stands for the command delay the
  // controller put into the tuning's lag.)
  return 2.0 * max(0.0,
                   static_cast<double>(in_.tuning.servo_lag_seconds) - in_.command_delay_seconds) +
         follow_delay_seconds();
}

void Executor::set_state(int leg, WheelState new_state, const std::string &why) {
  ExecWheel &w = wheels_[leg];
  if (w.state == new_state) {
    return;
  }
  log(text("%-12s %s -> %s, %.1f cm past the edge (window %.1f..%.1f)%s%s", in_.legs[leg].name,
           wheel_state_name(w.state), wheel_state_name(new_state), w.past_edge_cm,
           plan_.wheels[leg].d_up, plan_.wheels[leg].d_down, why.empty() ? "" : ": ", why));
  w.state = new_state;
  w.since = elapsed_;
  w.plant_top_z = w.meas_z;
  w.loading = 0.0;
  w.cap_sag_for = 0.0;
  w.walk_hold_logged = false;
  if (new_state == WheelState::LIFTING || new_state == WheelState::PLANTING) {
    w.cap_released = false;
  }
  w.planting_for = 0.0;
  w.near = false;
  w.near_due = 0.0;
  w.touches = new_state == WheelState::LOADING ? w.touches + 1 : 0;
  w.touch_sure = w.touch_sure && new_state == WheelState::PLANTED;
  w.swing_low.reset();
  w.land_high.reset();
  w.no_ground.reset();
  w.load_touch.reset();
  w.press.reset();
  latest_axle_ = m_->axle(leg);
}

double Executor::clamp_to_reach(int leg, double x, double z) const {
  const double m = leg_margin_;
  const Vec2d r = m_->reach(leg, x);
  if (r.x() > r.y()) {
    return z;
  }
  const double lo = r.x() + m, hi = r.y() - m;
  return lo <= hi ? clamp(z, lo, hi) : 0.5 * (r.x() + r.y());
}

double Executor::support_target(int leg, const ExecMeasure &measure, const PlanAt &ahead,
                                double ahead_cm, double preload, const Vec2d &bias) const {
  const ExecWheel &w = wheels_[leg];
  const ExecLeg &l = measure.legs[leg];
  const bool far_side = w.plane == 1;
  // Where the wheel will be a servo lag from now.
  const Vec2d xy = Vec2d(l.wheel_world.x(), l.wheel_world.y()) + measure.forward * ahead_cm;
  const double world_z = m_->contact_centre_z(leg, xy, far_side, ahead.pitch, ahead.roll) +
                         (far_side ? bias.y() : bias.x()) - preload;
  return m_->leg_z_for_world_z(leg, l.xz.x(), world_z, b_cmd_, ahead.pitch, ahead.roll);
}

double Executor::swing_target(int leg, const ExecMeasure &measure, const PlanAt &ahead,
                              double world_z, double chassis_rise_cm) const {
  const ExecLeg &l = measure.legs[leg];
  const double x = l.xz.x();
  // In the planned attitude at the commanded height, and in the attitude and at the height
  // measured: whichever asks more (a tilt that lowers the wheel raises it; one that raises it is
  // not taken off). Each over the chassis chassis_rise_cm higher than it stands (ChassisAtWindow).
  const double rise = max(0.0, chassis_rise_cm);
  const double planned =
      m_->leg_z_for_world_z(leg, x, world_z, b_cmd_ + rise, ahead.pitch, ahead.roll);
  const ChassisFrame &f = measure.frame;
  const double measured =
      f.z.z() > 0.1
          ? (world_z - (measure.origin_z + rise) - f.x.z() * x - f.y.z() * m_->leg_y(leg)) / f.z.z()
          : planned;
  return max(planned, measured);
}

double Executor::chassis_rise_to_window(int leg) const {
  // Not while the rider holds the robot where it stands (the stick let go, finishing in place): the
  // chassis does not rise until it moves on, and the lift goes clear over it as it stands. (A hold
  // is the plan's own wait: dropping the rise there would change the deadline the hold waits on,
  // and the hold flap. The lift watchdog judges a lift by the height it is aimed at, so one waiting
  // on the rise does not fault.)
  if (!lift_at_window_height_on() || operator_paused_ || finish_in_place_ ||
      wheels_[leg].stood_inside) { // (nor while the robot waits for this one to be up)
    return 0.0;
  }
  // How much higher the chassis will stand when this wheel reaches its window: the plan's height
  // there, as far as the chassis rises at base_height_speed by then. A chassis coming down is not
  // looked ahead to (the wheel aimed over it as it stands is the higher, the safer).
  const WheelPlan &p = plan_.wheels[leg];
  const ExecWheel &w = wheels_[leg];
  const double cos = max(0.1, m_->normal_share());
  const double to_window = max(0.0, (p.d_up - w.past_edge_cm) / cos);
  if (to_window <= 0.0) {
    return 0.0;
  }
  const double planned_b = between(s_ + to_window).b;
  if (planned_b <= b_cmd_) {
    return 0.0;
  }
  const double bh = max(0.1, static_cast<double>(in_.tuning.base_height_speed));
  return min(planned_b - b_cmd_, bh * seconds_to(s_ + to_window));
}

double Executor::swing_world_z(int leg, const ExecMeasure &measure, double v) const {
  const WheelPlan &p = plan_.wheels[leg];
  const ExecWheel &w = wheels_[leg];
  const ExecLeg &l = measure.legs[leg];
  const Vec2d xy(l.wheel_world.x(), l.wheel_world.y());
  const double ahead = max(0.0, v) * kSwingAheadSeconds;
  const int steps = 6;
  double z = -std::numeric_limits<double>::max();
  if (s_ < w.s_drop || (p.held_from_start && s_ < p.s_clear)) {
    // Up to the most its window asks, as the plan carries it -- the higher
    // side found above its plane, that much higher.
    z = w.z_top + swing_raise_;
  } else {
    // Coming down as the terrain under it falls away, never under the far
    // surface's support (a climb's, raised as the far surface was found).
    z = m_->contact_centre_z(leg, xy, true) - m_->preload(leg) +
        (m_->is_climb() ? swing_raise_ : 0.0);
  }
  // And whatever its profile asks 0.3 s ahead, from where it is now, short of
  // where it may land.
  for (int k = 0; k <= steps; ++k) {
    const Vec2d at = xy + measure.forward * (ahead * k / steps);
    if (k > 0 && m_->get_terrain().distance_past_edge(at) > p.d_down) {
      break;
    }
    z = max(z, m_->clearance_z(leg, at) + swing_raise_);
  }
  return z;
}

double Executor::kept_world_z(int leg, const ExecMeasure &measure, double world_z) {
  ExecWheel &w = wheels_[leg];
  if (w.state != WheelState::CLEAR) {
    w.kept_z.reset();
    return world_z;
  }
  if (operator_paused_) {
    if (!w.kept_z) {
      w.kept_z = measure.legs[leg].wheel_world.z();
    }
    w.kept_s = s_;
  }
  if (!w.kept_z) {
    return world_z;
  }
  const double left = plan_.wheels[leg].s_land - w.kept_s;
  const double share = left > 0.0 ? clamp((s_ - w.kept_s) / left, 0.0, 1.0) : 1.0;
  return max(world_z, lerp(*w.kept_z, world_z, share));
}

void Executor::measured_wheels(const ExecMeasure &measure, std::uint32_t without,
                               std::uint32_t with, SmallVector<Vec2d, kMaxPlanLegs> &out_xz,
                               SmallVector<MeasuredWheel, kMaxPlanLegs> &out_wheels) const {
  const int n = count(wheels_);
  out_xz.clear();
  out_wheels.clear();
  for (int i = 0; i < n; ++i) {
    out_xz.push_back(measure.legs[i].xz);
    MeasuredWheel &w = out_wheels.emplace_back();
    w.centre = measure.legs[i].wheel_world;
    w.support = ((with >> i) & 1u) || (is_support(i) && !((without >> i) & 1u));
    const bool far_side = (with >> i) & 1u ? wheels_[i].past_edge_cm >= 0.0 : wheels_[i].plane == 1;
    w.gradient = (far_side ? m_->get_terrain().far_side : m_->get_terrain().near_side).gradient;
  }
}

double Executor::margin_without(const ExecMeasure &measure, std::uint32_t without,
                                std::uint32_t with) const {
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  SmallVector<MeasuredWheel, kMaxPlanLegs> ws;
  measured_wheels(measure, without, with, xz, ws);
  const PoseMargin r = measured_margin(in_.model, measure.frame, xz, ws, measure.seat,
                                       measure.forward, margin_accel_of(in_), margin_decel_of(in_));
  return r.support >= 3 ? r.dynamic_cm : -1e9;
}

double Executor::seat_margin(const ExecMeasure &measure, double seat_x) const {
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  SmallVector<MeasuredWheel, kMaxPlanLegs> ws;
  measured_wheels(measure, 0, 0, xz, ws);
  MeasuredSeat seat;
  seat.valid = true;
  seat.pivot = Vec2d(seat_x, in_.model.seat.height_cm);
  seat.pitch_rad = measure.seat.valid ? measure.seat.pitch_rad : 0.0;
  const PoseMargin r = measured_margin(in_.model, measure.frame, xz, ws, seat, measure.forward,
                                       margin_accel_of(in_), margin_decel_of(in_));
  return r.support >= 3 ? r.dynamic_cm : -1e9;
}

double Executor::seat_margin_without(const ExecMeasure &measure, std::uint32_t without,
                                     double delta_x) const {
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  SmallVector<MeasuredWheel, kMaxPlanLegs> ws;
  measured_wheels(measure, without, 0, xz, ws);
  // The seat as it is measured (a pivot behind its command, a platform
  // pitched by its linkage's sag: what the lift's permit reads), moved.
  MeasuredSeat seat = measure.seat;
  if (!seat.valid) {
    seat.valid = true;
    seat.pivot = Vec2d(seat_cmd_x_, in_.model.seat.height_cm);
    seat.pitch_rad = 0.0;
  }
  seat.pivot[0] += delta_x;
  const PoseMargin r = measured_margin(in_.model, measure.frame, xz, ws, seat, measure.forward,
                                       margin_accel_of(in_), margin_decel_of(in_));
  return r.support >= 3 ? r.dynamic_cm : -1e9;
}

bool Executor::load_shares(const ExecMeasure &measure, std::uint32_t without, std::uint32_t with,
                           SmallVector<double, kMaxPlanLegs> &out_shares) const {
  const int n = count(wheels_);
  out_shares.assign(n, 0.0);
  SmallVector<Vec2d, kMaxPlanLegs> xz;
  SmallVector<MeasuredWheel, kMaxPlanLegs> ws;
  measured_wheels(measure, without, with, xz, ws);
  Vec3d com = Vec3d{};
  SmallVector<Vec3d, 8> contacts;
  measured_contacts(in_.model, measure.frame, xz, ws, measure.seat, com, contacts);
  SmallVector<Vec2d, 8> p;
  SmallVector<int, 8> of;
  for (int i = 0; i < n && i < count(contacts); ++i) {
    if (ws[i].support) {
      p.push_back(Vec2d(contacts[i].x(), contacts[i].y()));
      of.push_back(i);
    }
  }
  std::vector<double> shares;
  if (!min_norm_load_shares(p, Vec2d(com.x(), com.y()), in_.model.mass_kg * 9.80665, shares)) {
    return false;
  }
  for (int k = 0; k < count(of); ++k) {
    out_shares[of[k]] = shares[k];
  }
  return true;
}

bool Executor::overloaded(int leg, const ExecMeasure &measure, bool count_cap) const {
  if (!load_caps_ || setting_load_cap_walk_hold.get() == 0 || !has(measure.legs, leg) ||
      !has(wheels_, leg) || m_->axle(leg) != Axle::CENTER) {
    return false;
  }
  const ExecLeg &l = measure.legs[leg];
  const double weight = in_.model.mass_kg * 9.80665;
  return (count_cap && l.cap_bound_share >= 0.5) ||
         (l.load && weight > 0.0 && l.load_n > 0.7 * weight);
}

void Executor::hold_load_caps(ExecCommand &out) const {
  const int n = count(wheels_);
  out.leg_load_cap_n.resize(n);
  out.leg_load_share_n.resize(n);
  for (int i = 0; i < n; ++i) {
    out.leg_load_cap_n[i] = running_ && load_caps_ ? wheels_[i].load_cap_n : 0.0;
    out.leg_load_share_n[i] = running_ && load_caps_ ? wheels_[i].load_share_n : 0.0;
  }
}

void Executor::update_load_caps(const ExecMeasure &measure, ExecCommand &out, double dt) {
  const int n = count(wheels_);
  auto no_caps = [&]() {
    for (ExecWheel &w : wheels_) {
      w.load_cap_n = w.load_share_n = 0.0;
    }
    hold_load_caps(out);
  };
  if (!load_caps_ || !(in_.model.mass_kg > 0.0) || count(measure.legs) != n || n > 32) {
    no_caps();
    return;
  }
  const double weight = in_.model.mass_kg * 9.80665;
  const double off_cm = max(0.0, static_cast<double>(setting_load_cap_off_surface_cm.get()));
  // A carrying wheel standing off its surface carries nothing: the others
  // share the weight without it.
  std::uint32_t off = 0;
  for (int i = 0; i < n; ++i) {
    ExecWheel &w = wheels_[i];
    if (!is_support(i) || off_cm <= 0.0) {
      w.off_surface = false;
    } else if (w.bottom_cm > off_cm) {
      w.off_surface = true;
    } else if (w.bottom_cm < 0.6 * off_cm) {
      w.off_surface = false;
    }
    off |= is_support(i) && w.off_surface ? 1u << i : 0u;
  }
  SmallVector<double, kMaxPlanLegs> share;
  if (!load_shares(measure, off, 0, share)) {
    no_caps();
    ++counts_.load_cap_off_ticks;
    if (!load_caps_off_logged_) {
      int carrying = 0;
      for (int i = 0; i < n; ++i) {
        carrying += is_support(i) && !((off >> i) & 1u) ? 1 : 0;
      }
      log(text("load caps off: the centre of mass outside the %d wheels carrying", carrying));
      load_caps_off_logged_ = true;
    }
    return;
  }
  load_caps_off_logged_ = false;
  const double margin = max(0.0, static_cast<double>(setting_load_cap_margin.get()));
  const double landing_margin =
      max(0.0, static_cast<double>(setting_load_cap_landing_margin.get()));
  const double floor = max(0.0, static_cast<double>(setting_load_cap_floor_n.get()));
  const bool all_legs = setting_load_cap_legs.get() != 0;
  const double release_cm = static_cast<double>(setting_load_cap_release_cm.get());
  const double release_seconds = static_cast<double>(setting_load_cap_release_seconds.get());
  const double arm_seconds =
      kLoadSeconds + max(0.0, static_cast<double>(in_.tuning.servo_lag_seconds));
  bool bound = false;
  for (int i = 0; i < n; ++i) {
    ExecWheel &w = wheels_[i];
    const ExecLeg &l = measure.legs[i];
    double share_n = share[i];
    double cap_n = 0.0;
    switch (w.state) {
    case WheelState::PLANTED:
      // (Off its surface it carries no share: held at the floor, as a
      // loading wheel is, for when it comes back down.)
      if (all_legs && !w.cap_released) {
        cap_n = max(floor, (1.0 + margin) * share_n);
      }
      break;
    case WheelState::LOADING:
      cap_n = max(floor, (1.0 + margin) * share_n);
      break;
    case WheelState::PLANTING: {
      // The share it will carry once down.
      SmallVector<double, kMaxPlanLegs> with;
      share_n = load_shares(measure, off, 1u << i, with) ? with[i] : 0.0;
      cap_n = max(floor, (1.0 + landing_margin) * share_n);
      break;
    }
    default:
      share_n = 0.0;
      break;
    }
    if (w.stance_up) {
      cap_n = 0.0;
    }
    // A planted leg that sags over its command against its cap -- the share too little for it --
    // has the cap taken off until it next lifts or lands (never while landing or loading: that is
    // the cap's job).
    if (w.state == WheelState::PLANTED && cap_n > 0.0 && elapsed_ - w.since >= arm_seconds) {
      // (A cap that was sent and found binding: a backend that reads no
      // efforts takes no caps either.)
      const bool sag = l.xz.y() - l.lag_z > release_cm && l.cap_bound_share >= kLoadCapBoundShare;
      w.cap_sag_for = sag ? w.cap_sag_for + dt : 0.0;
      if (w.cap_sag_for > release_seconds) {
        w.cap_released = true;
        w.cap_sag_for = 0.0;
        cap_n = 0.0;
        ++counts_.load_cap_releases;
        log(text("'%s' its load cap released: held %.1f cm over its command for %.2f s",
                 in_.legs[i].name, l.xz.y() - l.lag_z, release_seconds));
      }
    } else {
      w.cap_sag_for = 0.0;
    }
    bound = bound || (is_support(i) && cap_n > 0.0 && l.cap_bound_share >= kLoadCapBoundShare);
    w.load_share_n = share_n;
    w.load_cap_n = cap_n;
  }
  counts_.load_cap_bound_ticks += bound ? 1 : 0;
  hold_load_caps(out);
  if (setting_load_cap_log.get() != 0) {
    std::string line = "loads:";
    for (int i = 0; i < n; ++i) {
      const ExecWheel &w = wheels_[i];
      const ExecLeg &l = measure.legs[i];
      line += text(" %s %s share %.0f cap %.0f load %s bound %.2f%s;", in_.legs[i].name,
                   wheel_state_name(w.state), w.load_share_n, w.load_cap_n,
                   l.load ? text("%.0f", l.load_n) : "-", l.cap_bound_share,
                   w.off_surface ? " off" : "");
    }
    log(text("%s (W %.0f N)", line, weight));
  }
}

bool Executor::lift_permit(int leg, const ExecMeasure &measure, const LevelState &level,
                           std::string &out_why, std::uint32_t *out_margin_set) const {
  if (out_margin_set) {
    *out_margin_set = 0;
  }
  const WheelPlan &p = plan_.wheels[leg];
  const Tuning &t = in_.tuning;
  if (operator_paused_ || finish_in_place_) {
    out_why = finish_in_place_ ? "the crossing is finishing in place"
                               : "the rider's stick is not held forward";
    return false;
  }
  if (!level.levelled) {
    out_why = "the level-in is not done";
    return false;
  }
  if (margin_watch_.hold) {
    out_why = text("the robot is measured %.2f cm inside its wheels, under "
                   "MinLiveStabilityMarginCm %.1f: holding",
                   live_margin_cm_, t.min_live_stability_margin_cm);
    return false;
  }
  for (int j = 0; j < count(wheels_); ++j) {
    if (((p.must_be_down_mask >> j) & 1u) && !is_down_for(j, leg)) {
      out_why = text("waits for '%s' to land (it is %s)", in_.legs[j].name,
                     wheel_state_name(wheels_[j].state));
      return false;
    }
  }
  std::uint32_t set = 1u << leg;
  for (int j = 0; j < count(wheels_); ++j) {
    set |= is_support(j) ? 0u : (1u << j);
  }
  if (is_forbidden_set(in_.model, set, in_.terrain.step_height_cm >= 0.0f)) {
    out_why =
        text("it would leave a set the gait never lifts together off the ground (mask %x)", set);
    return false;
  }
  // The plan has these off the ground together somewhere between here and
  // the wheel's window.
  if (!are_up_together(plan_, set, s_, p.s_clear)) {
    out_why = text("the plan never has these off the ground together here (mask %x)", set);
    return false;
  }
  // A centre wheel off its planned fore/aft (walking behind its plan) moves the support the lift
  // was planned with: the lift then waits unless the robot, measured as it stands, keeps the
  // planned margin with it up. (Blocking on the offset alone braked a descent to a stop for a
  // centre wheel 2 cm behind its walk, with 18 cm of margin measured.)
  const PlanAt here = between(s_);
  const double margin = margin_without(measure, set);
  for (int side = 0; side < 2; ++side) {
    const int c = centre_[side];
    if (c != kNone && c != leg && abs(measure.legs[c].xz.x() - here.x[side]) > kPermitToleranceCm &&
        margin < t.min_stability_margin) {
      out_why = text("'%s' is %.1f cm off its planned fore/aft %.1f, and with it up the robot "
                     "would stand %.2f cm inside its wheels (MinStabilityMargin %.1f)",
                     in_.legs[c].name, measure.legs[c].xz.x() - here.x[side], here.x[side], margin,
                     t.min_stability_margin);
      if (out_margin_set &&
          margin < t.min_live_stability_margin_cm +
                       (setting_lift_margin_guard.get() != 0 ? kMarginReleaseCm : 0.0)) {
        *out_margin_set = set;
      }
      return false;
    }
  }
  // (With Curb.LiftMarginGuard, kMarginReleaseCm over it: where a margin
  // hold would let the robot go on.)
  const double live_floor = t.min_live_stability_margin_cm +
                            (setting_lift_margin_guard.get() != 0 ? kMarginReleaseCm : 0.0);
  if (margin < live_floor) {
    out_why = text("with it up the robot would stand %.2f cm inside its wheels "
                   "(MinLiveStabilityMarginCm %.1f, %.2f to lift)",
                   margin, t.min_live_stability_margin_cm, live_floor);
    if (out_margin_set) {
      *out_margin_set = set;
    }
    return false;
  }
  // The chassis where it is sent (its steady offset, the preloads' and the servos' sag, taken out):
  // the lift's reach and clearance were planned at that height.
  const double off = measure.origin_z - b_cmd_lag_ - b_offset_;
  if (abs(off) > kPermitToleranceCm) {
    out_why = text("the chassis is %+.2f cm off its commanded height (more than %.1f)", off,
                   kPermitToleranceCm);
    return false;
  }
  // Over the time it will be up, at the plan's poses, with it up and every
  // wheel up now that the plan has down by then still up.
  double at = s_;
  const double predicted = predicted_margin(leg, measure, at);
  if (predicted < t.min_stability_margin) {
    out_why = text("with it up, and the wheels landing late still up, the plan's pose at %.0f cm "
                   "would stand %.2f cm inside its wheels (MinStabilityMargin %.1f)",
                   at, predicted, t.min_stability_margin);
    return false;
  }
  return true;
}

double Executor::lift_deadline(int leg, const ExecMeasure &measure) const {
  const ExecWheel &w = wheels_[leg];
  const ExecLeg &l = measure.legs[leg];
  const WheelPlan &p = plan_.wheels[leg];
  const Tuning &t = in_.tuning;
  const double cos = max(0.1, m_->normal_share());
  const double span = max(0.0, (p.d_down - w.past_edge_cm) / cos);
  if (!level_in_begun_) {
    // Held in the drive stance: the level-in raises it (and the late level-in
    // cap times that).
    return std::numeric_limits<double>::max();
  }
  const Vec2d xy(l.wheel_world.x(), l.wheel_world.y());
  const double frame = l.wheel_world.z() - l.xz.y() - measure.origin_z;
  const double off = measure.origin_z - b_cmd_;
  // A centre wheel walks as the plan has it while it rises (unless the centre wheels hold their
  // fore/aft for a landing late): aft, it reaches each point of its profile that much more travel
  // on, which the planner timed its lift with -- taken 1:1 with the chassis, the deadline held the
  // robot under the plan's speed at every such lift. Only the walk it is sure to make (walk_ahead:
  // none aft for a leg not following its command).
  const bool walks = m_->is_centre(leg) && !centres_held_ && lift_walk_on();
  // The leg height (chassis frame) the profile asks at each point ahead from its window on (short
  // of it the wheel may still be rising from the ground, as the plan has it), the chassis as the
  // plan has it there; no height where it asks none.
  constexpr double kStepCm = 1.0;
  const WalkAhead walk = walks ? walk_ahead(leg, measure) : WalkAhead{*this};
  SmallVector<double, 128> need;
  for (double x = 0.0; x <= span + 1e-6 && count(need) < 128; x += kStepCm) {
    const double along = x + (walks ? walk(x) : 0.0);
    if (w.past_edge_cm + along * cos < p.d_up) {
      need.push_back(-std::numeric_limits<double>::max());
      continue;
    }
    const double world =
        m_->clearance_z(leg, xy + plan_.heading * along) + swing_raise_ - kExecProfileToleranceCm;
    need.push_back(world - (plan_height_at(s_ + x) + off) - frame);
  }
  // The leg's height in time: its command a trapezoid towards its target, the leg following with
  // the servo lag -- and a corner's no faster than its crank turns it there (crank_rise_cm_s, as
  // predict_rise has it).
  constexpr double kStepS = 0.01;
  constexpr int kMaxSteps = 400;
  const double tau = max(1e-3, static_cast<double>(t.servo_lag_seconds));
  const double crank_rate =
      m_->is_centre(leg) ? 0.0 : static_cast<double>(in_.legs[leg].max_crank_rate_rad_s);
  SmallVector<double, kMaxSteps + 1> h;
  {
    // (Held where it is while it unloads, as predict_rise has it.)
    const double unload = unload_left(leg);
    double c = w.cmd_z, cv = w.cmd_vz, hh = l.xz.y();
    h.push_back(hh);
    for (int k = 0; k < kMaxSteps; ++k) {
      track_trapezoid(c, cv, w.target_z, t.leg_speed, t.leg_acceleration, kStepS);
      double step = k * kStepS < unload ? 0.0 : (c - hh) * min(1.0, kStepS / tau);
      if (crank_rate > 0.0) {
        const double most = crank_rise_cm_s(leg, hh, crank_rate) * kStepS;
        step = clamp(step, -most, most);
      }
      hh += step;
      h.push_back(hh);
    }
  }
  // What its leg cannot reach at any speed on the chassis as it is now comes with the chassis
  // rising along the plan -- with distance, not time -- and slowing would not bring it: the
  // deadline asks only for what the leg can reach, in time.
  for (double &n : need) {
    n = min(n, h.back() - 0.01);
  }
  auto clears = [&](double v) {
    for (int j = 0; j < count(need); ++j) {
      const double time = j * kStepCm / max(v, 1e-3);
      const double u = time / kStepS;
      const int k = floor_to_int(u);
      const double height = k >= kMaxSteps ? h.back() : lerp(h[k], h[k + 1], u - k);
      if (height < need[j]) {
        return false;
      }
    }
    return true;
  };
  const double most = max(max(v_cmd_, v_hat_), 1.0);
  if (clears(most)) {
    return std::numeric_limits<double>::max();
  }
  double lo = 0.0, hi = most;
  for (int n = 0; n < 16; ++n) {
    const double mid = 0.5 * (lo + hi);
    (clears(mid) ? lo : hi) = mid;
  }
  return lo;
}

double Executor::predict_rise(int leg, const ExecMeasure &measure, double ahead, Rise &sim) const {
  const ExecWheel &w = wheels_[leg];
  const ExecLeg &l = measure.legs[leg];
  const Tuning &t = in_.tuning;
  const double tau = max(1e-3, static_cast<double>(t.servo_lag_seconds));
  const double v = max(1.0, v_hat_);
  const double frame = l.wheel_world.z() - l.xz.y() - measure.origin_z;
  const double off = measure.origin_z - b_cmd_;
  if (!sim.started) {
    sim.started = true;
    sim.time = 0.0;
    sim.c = w.cmd_z;
    sim.cv = w.cmd_vz;
    sim.h = l.xz.y();
  }
  // A corner's crank turns no faster than its rate limit (its motor's profile holds it there,
  // whatever the command): the leg rises no faster than that turns it at the height it is at --
  // slowly near the crank's bottom, where a turn lifts the wheel little. Taken at the command's own
  // rate, a crank-bound lift read as rising in time until late, and the braking cap then stopped
  // the robot for it.
  const double crank_rate =
      m_->is_centre(leg) ? 0.0 : static_cast<double>(in_.legs[leg].max_crank_rate_rad_s);
  // A lift still on the ground rises only once it has unloaded: its leg held where it is for what
  // is left of kUnloadSeconds (its motor at its torque as the robot's weight comes off it).
  const double unload = unload_left(leg);
  constexpr double kStepS = 0.01;
  // (As clamp_to_reach has it, its fore/aft the same all the way.)
  const Vec2d reach = m_->reach(leg, l.xz.x());
  const double lowest = reach.x() + leg_margin_, highest = reach.y() - leg_margin_;
  const double share = min(1.0, kStepS / tau);
  const double until = ahead / v;
  // Where the leg is sent in the chassis, that at the height the plan has it at (cm).
  auto sent_to = [&](double plan_b) {
    return w.target_z + w.target_rise_cm + (measure.origin_z - (plan_b + off));
  };
  auto reached = [&](double z) {
    return reach.x() > reach.y() ? z
           : lowest <= highest   ? clamp(z, lowest, highest)
                                 : 0.5 * (reach.x() + reach.y());
  };
  // How long (s) from travel at on the leg is sent to where it is sent there: the plan keeps its
  // height, or has the leg at an end of its reach whatever it does (by more than rounding).
  auto sent_so_for = [&](double at, double target) {
    const int last = count(plan_.samples) - 1;
    int k = clamp(floor_to_int(at / plan_.sample_cm), 0, last);
    if (turned_ || at < 0.0) {
      return 0.0;
    }
    for (; k < last; ++k) {
      const double b = plan_.samples[k].b, next = plan_.samples[k + 1].b;
      const bool at_end = reach.x() <= reach.y() && lowest <= highest &&
                          ((target == highest && sent_to(max(b, next)) > highest + 1e-6) ||
                           (target == lowest && sent_to(min(b, next)) < lowest - 1e-6));
      if (b != next && !at_end) {
        break;
      }
    }
    return k == last ? std::numeric_limits<double>::max()
                     : max(0.0, (k * plan_.sample_cm - at) / v - 1e-6);
  };
  for (; sim.time + kStepS <= until; sim.time += kStepS) {
    if (sim.time < sim.still_until) {
      continue;
    }
    // Headed for the height its target asks in the world, on the chassis as
    // the plan has it then, no higher than its leg reaches.
    const double at = s_ + v * sim.time;
    const double target = reached(sent_to(plan_height_at(at)));
    const double c = sim.c, cv = sim.cv, h = sim.h;
    track_trapezoid(sim.c, sim.cv, target, t.leg_speed, t.leg_acceleration, kStepS);
    double step = sim.time < unload ? 0.0 : (sim.c - sim.h) * share;
    if (crank_rate > 0.0) {
      const double most = crank_rise_cm_s(leg, sim.h, crank_rate) * kStepS;
      step = clamp(step, -most, most);
    }
    sim.h += step;
    if (sim.c == c && sim.cv == cv && sim.h == h && sim.time >= unload) {
      // It has come to where it is sent, and stays there for as long as it is sent there: at a crawl
      // that is most of the time looked at.
      sim.still_until = sim.time + sent_so_for(at, target);
    }
  }
  return plan_height_at(s_ + ahead) + off + sim.h + frame;
}

double Executor::unload_left(int leg) const {
  const ExecWheel &w = wheels_[leg];
  return w.state == WheelState::LIFTING && w.bottom_cm <= kTouchCm
             ? max(0.0, kUnloadSeconds - (elapsed_ - w.since))
             : 0.0;
}

double Executor::crank_rise_cm_s(int leg, double z, double crank_rate_rad_s) const {
  const double turn =
      abs(m_->corner_crank(leg, z + kCrankSlopeCm) - m_->corner_crank(leg, z - kCrankSlopeCm)) /
      (2.0 * kCrankSlopeCm);
  return turn > 1e-6 ? crank_rate_rad_s / turn : std::numeric_limits<double>::max();
}

std::optional<double> Executor::rim_over_edge(int leg, const Vec3d &centre) const {
  const Terrain &t = m_->get_terrain();
  const Vec2d xy(centre.x(), centre.y());
  // (Of the higher side alone: over its own surface it is where that has it.)
  const double reach = m_->radius(leg) + 0.5 * m_->tyre_width(leg);
  if (t.distance_past_edge(xy) >= reach) {
    return std::nullopt;
  }
  const double rim =
      clearance_height(t, xy, m_->roll_direction(leg), m_->radius(leg), m_->tyre_width(leg), 0.0);
  const double stands = m_->contact_centre_z(leg, xy, true, 0.0, 0.0);
  return rim > stands + kTouchCm ? std::optional<double>(centre.z() - rim) : std::nullopt;
}

bool Executor::lands_clear(int leg) const {
  const ExecLeg &l = seen_.legs[leg];
  const Vec2d xy(l.wheel_world.x(), l.wheel_world.y());
  const double down = l.wheel_world.z() - m_->contact_centre_z(leg, xy, true, 0.0, 0.0);
  const bool centre = m_->is_centre(leg);
  const double x = centre ? 0.0 : m_->corner_x(leg, l.xz.y());
  constexpr double kStep = 0.5;
  for (double by = 0.0; by <= down; by += kStep) {
    // (A corner's 4-bar swings it fore or aft as it goes down.)
    const Vec2d at =
        centre ? xy : xy + unit(seen_.forward) * (m_->corner_x(leg, l.xz.y() - by) - x);
    const auto over = rim_over_edge(leg, Vec3d(at.x(), at.y(), l.wheel_world.z() - by));
    if (over && *over < 0.0) {
      return false;
    }
  }
  return true;
}

double Executor::planting_target(int leg, const ExecMeasure &measure, double ahead_cm,
                                 const Vec2d &bias, double press_cm, bool *out_waits) const {
  const ExecWheel &w = wheels_[leg];
  const ExecLeg &l = measure.legs[leg];
  const bool far_side = w.plane == 1;
  const Vec2d xy = Vec2d(l.wheel_world.x(), l.wheel_world.y()) + measure.forward * ahead_cm;
  double world_z =
      m_->contact_centre_z(leg, xy, far_side, measure.attitude_deg.x(), measure.attitude_deg.y()) +
      (far_side ? bias.y() : bias.x()) - press_cm;
  if (const auto over =
          far_side ? rim_over_edge(leg, Vec3d(xy.x(), xy.y(), world_z)) : std::optional<double>();
      over && *over < kLandingRimCm) {
    world_z += kLandingRimCm - *over;
    if (out_waits) {
      *out_waits = true;
    }
  }
  const ChassisFrame &f = measure.frame;
  // From the chassis as it will be a servo lag on, as the leg will: where it is, moved by what the
  // lag model has still to follow of the plan's height (a chassis coming down would otherwise have
  // the leg set down too long, and lift the base as it lands).
  const double origin = measure.origin_z + (b_cmd_ - b_cmd_lag_);
  return f.z.z() > 0.1
             ? (world_z - origin - f.x.z() * l.xz.x() - f.y.z() * m_->leg_y(leg)) / f.z.z()
             : w.cmd_z;
}

void Executor::landing_work(int leg, const ExecMeasure &measure, double &out_gate,
                            double &out_seconds) const {
  const WheelPlan &p = plan_.wheels[leg];
  const ExecWheel &w = wheels_[leg];
  const double cos = max(0.1, m_->normal_share());
  out_gate = 0.0;
  out_seconds = 0.0;
  switch (w.state) {
  case WheelState::PLANTED:
    if (w.plane == 1) {
      return;
    }
    // Still to cross: its landing is a distance away, then its plant.
    out_gate = max(0.0, (p.d_down - w.landed_past_cm) / cos);
    out_seconds = p.t_plant + p.t_load;
    return;
  case WheelState::LOADING:
    // A leg at its reach takes no load until the chassis comes down to it.
    out_gate = w.reach_clamped ? reach_gate(leg) : 0.0;
    out_seconds = max(0.0, p.t_load - w.loading);
    return;
  case WheelState::PLANTING: {
    // Coming down: what is left of its plant (the lag model's), then its load; a leg at its reach,
    // once the plan's chassis has come down to it.
    const Tuning &t = in_.tuning;
    const double down = max(0.0, measure.legs[leg].xz.y() - w.target_z);
    out_gate = w.reach_clamped ? reach_gate(leg) : 0.0;
    out_seconds =
        min(p.t_plant, descent_seconds(down, t.leg_speed, t) + t.servo_lag_seconds) + p.t_load;
    return;
  }
  default: // Lifting, Clear, Held: it lands once past its window
    out_gate = max(0.0, (p.d_down - w.landed_past_cm) / cos);
    out_seconds = p.t_plant + p.t_load;
    return;
  }
}

double Executor::deadline_cap(const ExecMeasure &measure, int &out_leg) const {
  const Tuning &t = in_.tuning;
  const double cos = max(0.1, m_->normal_share());
  const bool climb = m_->is_climb();
  const double dec = max(1.0, static_cast<double>(t.deceleration));
  double cap = std::numeric_limits<double>::max();
  out_leg = kNone;
  auto offer = [&](double v, int leg) {
    if (v < cap) {
      cap = max(0.0, v);
      out_leg = leg;
    }
  };
  for (int i = 0; i < count(wheels_); ++i) {
    const WheelPlan &p = plan_.wheels[i];
    const ExecWheel &w = wheels_[i];
    // How far (along the heading) the wheel is from its window: where it
    // must be clear by. Past it, nothing to cap.
    const double phys = (p.d_up - w.past_edge_cm) / cos;
    if (phys <= 0.0) {
      continue;
    }
    // For a planted centre wheel, after the walk the plan has it make
    // before then, as far as it can make it (walk_credit): walked aft before
    // its lift, it has that much more room (taken where it stands, forward
    // for the front corners' crossing, the deadline would hold the robot
    // under the plan's speed at every such hand-off); walked forward, less
    // -- down to none, which caps the speed to a stop rather than dropping
    // the wheel's caps while it is still short of its window.
    double room = phys;
    if (m_->is_centre(i) && w.state == WheelState::PLANTED) {
      room = max(0.0, phys + walk_credit(i, measure, phys));
    }
    if (w.stance_up) {
      continue;
    }
    if (w.state == WheelState::LIFTING || (w.state == WheelState::HELD && !w.lower)) {
      // Rising (or carried up from the drive stance): clear by its window, at the rate its leg
      // rises -- on a descent it is off the ground already, which is all its window asks.
      if (!climb) {
        continue;
      }
      offer(lift_deadline(i, measure), i);
      continue;
    }
    if (w.state != WheelState::PLANTED || w.plane != 0 || p.held_from_start) {
      continue;
    }
    // Its lift still to begin. Waiting for wheels to land first (its must_be_down_mask): each such
    // wheel's landing is a distance away (it is set down past its own window), then its plant and
    // load, then this lift -- the gap the plan timed (its gap caps), braked down to from now.
    // Blocked otherwise: the lift from now. Neither: its own trigger starts it in time.
    const double lift = (climb ? (p.t_lift_min > 0.0 ? p.t_lift_min : p.t_lift) : kUnloadSeconds) +
                        kExecGapMarginSeconds;
    for (int j = 0; j < count(wheels_); ++j) {
      if (!((p.must_be_down_mask >> j) & 1u) || is_down_for(j, i)) {
        continue;
      }
      double gate = 0.0, work = 0.0;
      landing_work(j, measure, gate, work);
      // (Down is enough for it: its load not waited for.)
      if ((p.touch_suffices_mask >> j) & 1u) {
        work = max(0.0, work - plan_.wheels[j].t_load);
      }
      const double after =
          (room - gate) / max(work + lift, static_cast<double>(kMinDeadlineSeconds));
      offer(after <= 0.0 ? 0.0 : sqrt(after * after + 2.0 * dec * gate), i);
    }
    if (w.blocked) {
      offer(room / (lift + t.servo_lag_seconds), i);
    }
  }
  return cap;
}

double Executor::walk_credit(int leg, const ExecMeasure &measure, double room_cm) const {
  if (!m_->is_centre(leg) || !has(measure.legs, leg)) {
    return 0.0;
  }
  double walk = measure.legs[leg].xz.x() - between(plan_.wheels[leg].s_clear).x[m_->side(leg)];
  if (walk > 0.0) {
    // Aft: room it has only once it has walked there -- not while the centre wheels hold their
    // fore/aft (a landing late), and no further than it can walk while the chassis covers the room
    // it has now.
    if (centres_held_) {
      return 0.0;
    }
    const double css = max(0.1, static_cast<double>(in_.tuning.center_shift_speed));
    const double v = max(1.0, max(v_hat_, v_cmd_));
    walk = min(walk, css * max(0.0, room_cm) / v);
  }
  return walk;
}

double Executor::support_ceiling(int leg, const ExecMeasure &measure, const PlanAt &ahead,
                                 double ahead_cm, const Vec2d &bias) const {
  const ExecLeg &l = measure.legs[leg];
  const Vec2d r = m_->reach(leg, l.xz.x());
  if (r.x() > r.y()) {
    return std::numeric_limits<double>::max();
  }
  // The leg's support target is linear in the chassis height (its slope the attitude's): at BCmd,
  // and the chassis height at which it comes down to the bottom of its reach, leg_margin_ kept.
  const ExecWheel &w = wheels_[leg];
  const bool far_side = w.plane == 1;
  const Vec2d xy = Vec2d(l.wheel_world.x(), l.wheel_world.y()) + measure.forward * ahead_cm;
  const double world_z = m_->contact_centre_z(leg, xy, far_side, ahead.pitch, ahead.roll) +
                         (far_side ? bias.y() : bias.x()) - m_->preload(leg);
  const double z0 = m_->leg_z_for_world_z(leg, l.xz.x(), world_z, b_cmd_, ahead.pitch, ahead.roll);
  const double z1 =
      m_->leg_z_for_world_z(leg, l.xz.x(), world_z, b_cmd_ + 1.0, ahead.pitch, ahead.roll);
  const double per_cm = z0 - z1; // the leg comes down this much (cm) per cm the chassis rises
  if (per_cm <= 1e-6) {
    return std::numeric_limits<double>::max();
  }
  return b_cmd_ + (z0 - (r.x() + leg_margin_)) / per_cm;
}

double Executor::touch_distance(int leg, const ExecMeasure &measure) const {
  // Along the heading from where the wheel is, the first point at which the terrain under its
  // footprint -- not dilated, no clearance -- comes up to its rim: the rim rising as its leg does,
  // its command going on to where it is headed and the leg following it with the servo lag -- while
  // the leg follows its lag model; at the height it is now when it does not (stalled, or held
  // down).
  const ExecLeg &l = measure.legs[leg];
  const ExecWheel &w = wheels_[leg];
  const Vec2d xy(l.wheel_world.x(), l.wheel_world.y());
  const WheelPlan &p = plan_.wheels[leg];
  const double cos = max(0.1, m_->normal_share());
  const double span = max(0.0, (p.d_down - w.past_edge_cm) / cos);
  Rise sim;
  // A centre wheel walks as the plan has it while it rises, as in its lift deadline
  // (lift_deadline): aft, it meets each point that much more travel on -- taken 1:1 with the
  // chassis, a lift timed on its walk read as headed into the face. Only the walk it is sure to
  // make (walk_ahead).
  const bool walks = m_->is_centre(leg) && !centres_held_ && lift_walk_on();
  const double most = span + (walks ? kWalkedSearchCm : 0.0);
  const WalkAhead walk = walks ? walk_ahead(leg, measure) : WalkAhead{*this};
  for (double ahead = 0.0; ahead <= most + 1e-6; ahead += kTouchStepCm) {
    const Vec2d at = xy + plan_.heading * (ahead + (walks ? walk(ahead) : 0.0));
    if (ahead > span && m_->get_terrain().distance_past_edge(at) >= p.d_down) {
      break;
    }
    // Only where its footprint reaches the edge: on its own side, the surface it rises from (into
    // which a preloaded wheel is pressed) is no obstacle.
    if (m_->get_terrain().distance_past_edge(at) + p.eps < 0.0) {
      continue;
    }
    const double z = predict_rise(leg, measure, ahead, sim);
    if (clearance_height(m_->get_terrain(), at, m_->roll_direction(leg), m_->radius(leg),
                         m_->tyre_width(leg), 0.0) +
            swing_raise_ >
        z) {
      return ahead;
    }
  }
  return std::numeric_limits<double>::max();
}

double Executor::walked_distance(int leg, const ExecMeasure &measure, double one_to_one_cm,
                                 double to_cm) const {
  if (!m_->is_centre(leg) || centres_held_ || !brake_walk_on() || !has(measure.legs, leg)) {
    return one_to_one_cm;
  }
  // The plan's fore/aft is a function of the travel, so the walk goes on as the robot brakes: the
  // travel at which the wheel, walking so from where it stands (walk_ahead: only the walk it is
  // sure to make), comes to its window (or to_cm past the edge) -- kTouchMarginCm kept for the
  // leg's lag.
  return walked_room_cm(wheels_[leg].past_edge_cm,
                        to_cm < std::numeric_limits<double>::max() ? to_cm : plan_.wheels[leg].d_up,
                        max(0.1, m_->normal_share()), one_to_one_cm, walk_ahead(leg, measure));
}

Executor::WalkAhead Executor::walk_ahead(int leg, const ExecMeasure &measure) const {
  const int side = m_->side(leg);
  const ExecLeg &l = measure.legs[leg];
  const double x_here = plan_centre_x_at(side, s_);
  // A lift begun under leg_start_seconds ago: its 5-bar's servos still starting the walk it began
  // with it -- off a lag model that has no start in it, and behind a plan that walks it aft at once
  // -- but not stalled: the plan's walk from here on credited. (Not credited, the braking cap took
  // the wheel 1:1 with the chassis into its window and stopped the robot at a lift the plan had
  // timed on that walk.)
  const ExecWheel &w = wheels_[leg];
  const bool starting = w.state == WheelState::LIFTING && elapsed_ - w.since < leg_start_seconds();
  return {*this, side, l.xz.x(), x_here,
          starting || walk_tracking(l.xz.x(), x_here, l.lag_x_known, l.lag_x)};
}

double Executor::braking_cap(const ExecMeasure &measure, int &out_leg) const {
  const Tuning &t = in_.tuning;
  const double cos = max(0.1, m_->normal_share());
  const bool climb = m_->is_climb();
  double cap = std::numeric_limits<double>::max();
  out_leg = kNone;
  for (int i = 0; i < count(wheels_); ++i) {
    const WheelPlan &p = plan_.wheels[i];
    const ExecWheel &w = wheels_[i];
    if (w.past_edge_cm >= p.d_down || w.stance_up) {
      continue;
    }
    double distance = std::numeric_limits<double>::max();
    // Its room to where it may come (cm past the edge), where that is not
    // its window: a lifting wheel's still on the ground.
    double to = std::numeric_limits<double>::max();
    if (climb) {
      if (w.state == WheelState::LIFTING || (w.state == WheelState::HELD && !w.lower)) {
        // Rising as its lag model has it: on as far as its rim, rising so, clears the curb. Not
        // following its model (stalled, held down): no nearer the face than face_margin, as on the
        // ground.
        const ExecLeg &l = measure.legs[i];
        // Still rising (if slower than the lag model has it), or with the model: its touch
        // distance, predicted from where it is. Stalled short of its command: its window, as on the
        // ground.
        const bool rising = w.meas_vz > kStallSpeedCmS || w.cmd_z - l.xz.y() <= kTrackingErrorCm;
        const bool starting =
            w.state == WheelState::LIFTING && elapsed_ - w.since < leg_start_seconds();
        if (w.state == WheelState::LIFTING && w.plane == 0 && w.bottom_cm <= kTouchCm &&
            !is_lift_stalled_on_ground(i, measure)) {
          // Lifting but still on the ground, unloading as it should: no nearer the face than
          // kTouchMarginCm -- face_margin is the unloading's room, as edge_margin is down a curb.
          // (Its servos still starting it reads off its lag model and not rising: taken for
          // stalled, its window braked the robot to rest at every such lift.) Stalled there
          // (is_lift_stalled_on_ground): as below -- its touch distance while its leg still follows
          // its model or rises, else its window.
          to = p.d_up + t.face_margin - kTouchMarginCm;
          distance = (to - w.past_edge_cm) / cos;
        } else if (abs(l.xz.y() - l.lag_z) <= kTrackingErrorCm || rising || starting) {
          // (Off the ground but its servos still starting -- off its lag model and not rising yet,
          // though nothing holds it: its rise predicted, a follower's delay later, not its window
          // -- which braked the robot to rest on such a lift's second tick.)
          const double touch = touch_distance(i, measure);
          if (touch < std::numeric_limits<double>::max()) {
            const double late =
                starting ? max(0.0, follow_delay_seconds() - (elapsed_ - w.since)) : 0.0;
            distance = touch - kTouchMarginCm - v_hat_ * late;
          }
        } else {
          distance = (p.d_up - w.past_edge_cm) / cos - kStopShortCm;
        }
      } else if (w.plane == 0 && w.state != WheelState::CLEAR) {
        // On the ground short of the face (or being set down there): no
        // nearer than face_margin.
        distance = (p.d_up - w.past_edge_cm) / cos - kStopShortCm;
      }
    } else if ((w.state == WheelState::PLANTED || w.state == WheelState::LOADING) && w.plane == 0) {
      // Loaded on the high side: it may not roll off the lip.
      distance = (p.d_up - w.past_edge_cm) / cos - kStopShortCm;
    } else if (w.state == WheelState::LIFTING && w.plane == 0 && w.bottom_cm <= kTouchCm) {
      // Lifting, but still on the ground on the high side: loaded until it is off. While its leg
      // rises as the servo lag model has it (unloading), no nearer the lip than the drop edge
      // itself -- the window's edge_margin is the unloading's room; stalled there, no nearer than
      // its window, as when planted.
      distance =
          ((is_lift_stalled_on_ground(i, measure) ? p.d_up : -p.lambda) - w.past_edge_cm) / cos;
    }
    if (distance == std::numeric_limits<double>::max()) {
      continue;
    }
    if (m_->is_centre(i) && distance > 0.0 &&
        (w.state == WheelState::PLANTED || w.state == WheelState::LOADING ||
         to < std::numeric_limits<double>::max())) {
      distance = walked_distance(i, measure, distance, to);
    }
    const double v =
        braking_speed(lag_braking_distance(static_cast<float>(distance), static_cast<float>(v_hat_),
                                           kDriveLagSeconds),
                      static_cast<float>(braking_decel(t)));
    if (v < cap) {
      cap = v;
      out_leg = i;
    }
  }
  return cap;
}

const ExecMeasure &Executor::stand_in(const ExecMeasure &measure) {
  const Vec3d from(plan_.origin.x(), plan_.origin.y(), in_.origin_z);
  const Lost lost(measure, from, is_seat_due());
  ExecMeasure now = measure;
  if (lost.dt) {
    now.dt = tick_dt_ > 0.0 ? tick_dt_ : 1.0 / 60.0;
  }
  if (lost.speed) { // (it follows its command with the drive's lag)
    const double share = min(1.0, max(0.0, now.dt) / static_cast<double>(kDriveLagSeconds));
    now.speed_cm_s = seen_.speed_cm_s + (v_cmd_ - seen_.speed_cm_s) * share;
  }
  if (lost.attitude) {
    now.attitude_deg = seen_.attitude_deg;
    now.forward = seen_.forward;
    now.frame.x = seen_.frame.x;
    now.frame.y = seen_.frame.y;
    now.frame.z = seen_.frame.z;
  }
  const Vec2d moved =
      now.forward * ((now.speed_valid ? now.speed_cm_s : v_cmd_) * max(0.0, now.dt));
  if (lost.origin_xy) {
    now.origin_xy = seen_.origin_xy + moved;
  }
  if (lost.origin_z) {
    now.origin_z = seen_.origin_z;
  }
  if (lost.frame_origin || lost.origin_xy) {
    now.frame.origin = seen_.frame.origin + Vec3d(moved.x(), moved.y(), 0.0);
  }
  const double share_of_lag =
      1.0 - exp(-max(0.0, now.dt) / max(1e-3, static_cast<double>(in_.tuning.servo_lag_seconds)));
  for (int i = 0; i < count(now.legs) && has(seen_.legs, i); ++i) {
    ExecLeg &l = now.legs[i];
    const ExecLeg &was = seen_.legs[i];
    if (is_leg_lost(l, from)) {
      // It goes where it was sent, its servos' lag behind.
      const Vec2d to(wheels_[i].cmd_x, wheels_[i].cmd_z);
      l.xz = was.xz + (to - was.xz) * share_of_lag;
      l.lag_z = was.lag_z + (to.y() - was.lag_z) * share_of_lag;
      l.lag_x = was.lag_x + (to.x() - was.lag_x) * share_of_lag;
      const Vec2d sent = l.xz - was.xz;
      l.wheel_world = was.wheel_world + Vec3d(moved.x(), moved.y(), 0.0) + now.frame.x * sent.x() +
                      now.frame.z * sent.y();
    }
    if (are_hips_lost(l)) {
      l.hip_turn_per_cm_x = was.hip_turn_per_cm_x;
      l.hip_turn_per_cm_z = was.hip_turn_per_cm_z;
      l.hip_max_rate = was.hip_max_rate;
      l.hip_max_accel = was.hip_max_accel;
    }
    if (is_load_lost(l)) {
      l.load = false;
      l.load_n = l.cap_bound_share = 0.0;
      l.tau_mean_nm = Vec2d{};
    }
  }
  if (lost.seat) {
    now.seat = seen_.seat;
    now.seat.pivot = Vec2d(seat_cmd_ ? seat_cmd_x_ : seen_.seat.pivot.x(), seen_.seat.pivot.y());
  }
  std::erase_if(now.probes, is_probe_lost);
  seen_ = std::move(now);
  return seen_;
}

void Executor::from_where_they_stand(std::span<TerrainProbe> probes) const {
  const Terrain &terrain = m_->get_terrain();
  for (int i = 0; i < count(wheels_); ++i) {
    // (On the way back out those that have yet to cross again stand on what was the far side.)
    const bool far = wheels_[i].plane == 1;
    if ((!far && !going_back_) || wheels_[i].state != WheelState::PLANTED) {
      continue;
    }
    const Plane &surface = far ? terrain.far_side : terrain.near_side;
    auto on_it = [&](const TerrainProbe &p) {
      return p.leg == i && (terrain.distance_past_edge(p.xy) > 0.0) == far;
    };
    double off = 0.0;
    for (const TerrainProbe &p : probes) {
      if (on_it(p) && p.hit && abs(p.ahead_cm) < 1e-6 && is_finite(p.z)) {
        off = p.z - surface.height_at(p.xy);
      }
    }
    for (TerrainProbe &p : probes) {
      // (Only what is nearer the surface for it: one reading that is off, taken from all the others,
      // would have them off.)
      const double z = p.z - surface.height_at(p.xy);
      if (on_it(p) && (!p.hit || abs(z - off) < abs(z))) {
        p.z -= off;
        p.above_z -= off;
        p.below_z -= off;
      }
    }
  }
}

void Executor::watch_measuring(const char *lost, double dt) {
  const bool was_losing = reading_watch_.losing;
  const Verdict verdict = reading_watch_.tick(lost != nullptr, dt);
  if (lost && !was_losing) {
    log(text("not measured: %s: gone on from what was, and from what was commanded since", lost));
  }
  if (verdict != Verdict::FAULT || fault_) {
    return;
  }
  const std::string why = text("not measured, too often or for too long: %s", lost);
  fault(why, /*safety=*/true);
  if (!fault_) { // (halted already, for something else: that ends in this fault)
    fault_ = safety_fault_ = true;
    fault_why_ = why;
    log(text("fault: %s", why));
  }
}

void Executor::tick(const ExecMeasure &measured, LevelState &level, ExecCommand &out) {
  if (going_back_) {
    LevelState back = level.turned_about();
    tick_ahead(turned_about(measured), back, out);
    level = back.turned_about();
    out = turned_about(out);
  } else {
    tick_ahead(measured, level, out);
  }
  levelled_ = level.levelled;
}

void Executor::tick_ahead(const ExecMeasure &measured, LevelState &level, ExecCommand &out) {
  const int n = count(wheels_);
  out.leg_z.resize(n);
  out.leg_x.resize(n);
  // Last tick's load caps stay in force through any early return.
  hold_load_caps(out);
  // What is measured, and in place of what is not, what it will be about (while it lasts: a fault
  // comes of it soon, below, and the robot is halted by that).
  const bool ticks = running_ && count(measured.legs) == n;
  const char *const lost =
      ticks ? what_is_lost(measured, Vec3d(plan_.origin.x(), plan_.origin.y(), in_.origin_z),
                           is_seat_due())
            : nullptr;
  if (ticks && !lost) {
    seen_ = measured;
  }
  const ExecMeasure &measure = lost ? stand_in(measured) : measured;
  if (!seat_cmd_ && ticks && (measure.seat.valid || !in_.model.seat.has)) {
    // The seat from where it stands, stepped toward the plan's from here
    // -- taken from the first measure of the run (a tick before the run
    // is on, or without the seat measured, would start it from the
    // zero pose and send the seat there).
    seat_cmd_x_ = measure.seat.valid ? measure.seat.pivot.x() : in_.model.seat.zero_pivot.x();
    seat_cmd_ = true;
  }
  out.seat_x = seat_cmd_ ? seat_cmd_x_
                         : (measure.seat.valid && is_finite(measure.seat.pivot)
                                ? measure.seat.pivot.x()
                                : in_.model.seat.zero_pivot.x());
  if (!ticks) {
    for (int i = 0; i < n; ++i) {
      out.leg_z[i] = wheels_[i].cmd_z;
      out.leg_x[i] = wheels_[i].cmd_x;
    }
    out.drive_speed = out.yaw_rate = 0.0;
    out.steering = false;
    return;
  }
  watch_measuring(lost, measure.dt);
  const Tuning &t = in_.tuning;
  const Terrain &terrain = m_->get_terrain();
  const double dt = max(0.0, measure.dt);
  const double leg_speed = max(1.0, static_cast<double>(t.leg_speed));
  const double leg_accel = max(1.0, static_cast<double>(t.leg_acceleration));
  const double css = max(0.1, static_cast<double>(t.center_shift_speed));
  const double bh = max(0.1, static_cast<double>(t.base_height_speed));
  const double cos = max(0.1, m_->normal_share());
  elapsed_ += dt;
  tick_cadence_.delay_intervals = measure.follow_delay_intervals;
  tick_cadence_.jitter_margin = measure.follow_jitter_margin;
  if (dt > 1e-6) {
    // (A frame's hitch counted as no more than kMaxInterpolationGapSeconds.)
    const double d = min(dt, rammp::motion::kMaxInterpolationGapSeconds);
    tick_dt_ = tick_dt_ > 0.0 ? tick_dt_ + (d - tick_dt_) * kTickDtSmoothing : d;
    tick_cadence_.note(dt);
    tick_cadence_.advance(dt);
  }
  if (!ramp_attitude_) {
    ramp_attitude_deg_ = measure.attitude_deg;
    ramp_attitude_ = true;
  } else if (dt > 1e-6) {
    ramp_attitude_deg_ +=
        (measure.attitude_deg - ramp_attitude_deg_) * (1.0 - exp(-dt / kRampAttitudeSeconds));
  }
  if (halted_) {
    tick_halted(measure, level, out, dt, /*wheels_measured=*/false);
    return;
  }

  // Where the robot is along the plan, and how fast it goes.
  find_place(measure);
  v_hat_ = measure.speed_valid ? max(0.0, measure.speed_cm_s) : v_cmd_;
  const double v = max(v_hat_, v_cmd_);

  // What the traces make of the surfaces.
  // (A landing wheel's own probes are the landing check's: it is set
  // down where they look. The probes behind a wheel are swing
  // clearance's, over a lip it has left: the terrain behind the robot
  // -- a curb it has just climbed -- is none of the crossing's.)
  SmallVector<TerrainProbe, 48> probes;
  for (const TerrainProbe &pr : measure.probes) {
    const WheelState st = has(wheels_, pr.leg) ? wheels_[pr.leg].state : WheelState::PLANTED;
    if (pr.ahead_cm >= 0.0 && st != WheelState::PLANTING && st != WheelState::LOADING) {
      probes.push_back(pr);
    }
  }
  const TerrainCheck tc = check_terrain(terrain, probes, Vec2d{});

  // Each wheel against the edge and the surface it follows; the biases. A surface's planted wheels'
  // lowest bottom over its plane, whatever it is (the bias takes those near it), says how far above
  // it they all stand.
  const Vec2d bias = level.get_bias();
  measure_wheels(measure, bias, dt);
  SmallVector<float, 8> near_res, far_res;
  double lowest_raw[2] = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
  int standing[2] = {0, 0};
  bool all_carry[2] = {true, true}, all_met[2] = {true, true};
  double lowest_met[2] = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
  const double carry_n = static_cast<double>(setting_load_touch_n.get());
  for (int i = 0; i < n; ++i) {
    const ExecWheel &w = wheels_[i];
    if (w.state != WheelState::PLANTED) {
      continue;
    }
    if (abs(w.raw_bottom_cm) <= kPlaneBiasSampleCm) {
      (w.plane == 1 ? far_res : near_res).push_back(static_cast<float>(w.raw_bottom_cm));
    }
    // (Not a wheel that stands on something: where the trace under it finds it higher than the rest
    // of its surface, that is not where the surface is.)
    const bool on_surface = !is_on_bump(i, w.plane, terrain, probes, tc);
    all_carry[w.plane] = all_carry[w.plane] && measure.legs[i].load && carry_n > 0.0 &&
                         measure.legs[i].load_n > carry_n && on_surface;
    all_met[w.plane] = all_met[w.plane] && w.touch_sure && on_surface;
    lowest_met[w.plane] = min(lowest_met[w.plane], w.touch_read_cm);
    lowest_raw[w.plane] = min(lowest_raw[w.plane], w.raw_bottom_cm);
    ++standing[w.plane];
  }
  // (How many wheels it takes to say it: fewer where they are known to stand on it,
  // Curb.BiasLoadedWheels.)
  const int loaded_enough = setting_bias_loaded_wheels.get();
  const auto enough = [&](int plane) {
    return loaded_enough > 0 && all_carry[plane] ? min(loaded_enough, kMinWheelsForBias)
                                                 : kMinWheelsForBias;
  };
  // (Where every wheel on it met it higher than it was found, and is sure of it, two of them say it
  // at once, whatever they carry at a tick: for themselves, and for the next ones to be set down on,
  // slowed over it.)
  const auto say = [&](int plane, PlaneBias &found, const SmallVector<float, 8> &off) {
    if (all_met[plane] && loaded_enough > 0 && standing[plane] >= loaded_enough) {
      found.follow(static_cast<float>(lowest_met[plane]), static_cast<float>(dt));
    } else {
      found.tick(off, static_cast<float>(dt), enough(plane));
    }
  };
  say(0, level.near_bias, near_res);
  say(1, level.far_bias, far_res);

  // The terrain monitor: the probes ahead of and under each wheel against the planes. Off by more
  // than terrain_mismatch_cm: the terrain is not as detected. A surface they find off its plane,
  // where too few wheels stand on it to say, is taken up by its bias; before any wheel has begun to
  // cross, one off by more than kReplanTerrainCm is re-fitted and re-planned.
  {
    // Once a wheel has begun to cross no re-plan is possible: a surface further off than a plane's
    // bias takes up cannot be crossed on this plan either.
    const bool begun = has_crossing_begun();
    const double allowed = begun ? min(static_cast<double>(t.terrain_mismatch_cm),
                                       static_cast<double>(kMaxPlaneBiasCm))
                                 : static_cast<double>(t.terrain_mismatch_cm);
    const double limit = allowed + kTerrainToleranceCm;
    if (tc.any && abs(tc.worst_cm) > abs(counts_.terrain_off_cm)) {
      counts_.terrain_off_cm = tc.worst_cm;
      counts_.terrain_off_plane = tc.worst_plane;
      counts_.terrain_off_ahead_cm = tc.worst_ahead_cm;
    }
    // A wheel that has crossed rolls on over what is there, and lands no more: the ground ahead of
    // it counts against where it stands, not against the plane found from before the edge, which a
    // slope found 1 % out has 1.5 cm off by the time the front wheels are that far on. (A step up
    // or down ahead of it does count.)
    TerrainCheck seen = tc;
    if (begun) {
      from_where_they_stand(probes);
      seen = check_terrain(terrain, probes, Vec2d{});
    }
    if (terrain_watch_.tick(seen, allowed, dt) == Verdict::FAULT) {
      const int leg = seen.worst_leg;
      const std::string whose = has(in_.legs, leg) ? text("'%s' (%s)", in_.legs[leg].name,
                                                          wheel_state_name(wheels_[leg].state))
                                                   : std::string("no wheel in particular");
      const bool taken_up = allowed < t.terrain_mismatch_cm;
      const std::string beyond = taken_up ? text("more than the %.1f cm a plane's bias takes up, "
                                                 "with the crossing begun (too late to re-plan)",
                                                 allowed)
                                          : text("more than TerrainMismatchCm %.1f", allowed);
      fault(text("terrain not as detected: the %s surface %.1f cm %s than detected %.0f cm %s %s, "
                 "%s",
                 seen.worst_plane == 1 ? "far" : "near", abs(seen.worst_cm),
                 seen.worst_cm > 0.0 ? "higher" : "lower", abs(seen.worst_ahead_cm),
                 seen.worst_ahead_cm >= 0.0 ? "ahead of" : "behind", whose, beyond));
      tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
      return;
    }
    Vec2d refit = Vec2d{};
    for (int plane = 0; plane < 2; ++plane) {
      const double off = tc.median_cm[plane];
      if (tc.probes[plane] >= 2 && abs(off) >= kTerrainSeenCm && standing[plane] < enough(plane)) {
        (plane == 1 ? level.far_bias : level.near_bias)
            .follow(static_cast<float>(off), static_cast<float>(dt));
      }
      if (tc.probes[plane] >= 3 && abs(off) > kReplanTerrainCm) {
        refit[plane == 1 ? 1 : 0] = off;
      }
      // Every wheel planted on it standing above it: it is higher than
      // detected.
      // (Not once every wheel is across: none of them is to land any more, and each stands where it
      // found its ground.)
      if (planted_high_[plane].tick(phase_ != ExecPhase::SETTLE &&
                                        standing[plane] >= kMinWheelsForBias &&
                                        lowest_raw[plane] > limit,
                                    dt, kAttitudeFaultSeconds)) {
        fault(text("terrain not as detected: the %d wheels planted on the %s surface all stand at "
                   "least %.1f cm above it, more than TerrainMismatchCm %.1f",
                   standing[plane], plane == 1 ? "far" : "near", lowest_raw[plane],
                   t.terrain_mismatch_cm));
        tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
        return;
      }
    }
    if (!(refit == Vec2d{}) && !has_crossing_begun()) {
      ask_replan(
          text(
              "the terrain traced ahead: the near surface %+.1f cm, the far %+.1f cm off its plane",
              refit.x(), refit.y()),
          refit);
    }
  }
  swing_raise_ = swing_raise_cm(level);

  // The level-in begins where the plan has it (at once on a slope, or for a stance that needs it)
  // -- with the rider's stick held forward, and the seat at the height the plan holds it at
  // (ExecMeasure::seat_to_height: until then the robot stands, or rolls on braked by the level-in's
  // cap, in its stance; no lift begins before the level-in is done).
  const bool level_in_due = !level_in_begun_ && !operator_paused_ &&
                            (s_ >= plan_.level_in_from_s - 1e-6 || plan_.level_in_from_s <= 1e-6);
  if (level_in_due && measure.seat_to_height != seat_height_wait_said_) {
    seat_height_wait_said_ = measure.seat_to_height;
    log(measure.seat_to_height
            ? std::string(
                  "the level-in waits for the seat to reach the height the plan holds it at")
            : std::string("the seat at the plan's height"));
  }
  if (level_in_due && !measure.seat_to_height) {
    level_in_begun_ = true;
    level_in_from_ = elapsed_;
    b_cmd_ = measure.origin_z;
    phase_ = ExecPhase::PREPARE;
    log(text("levelling in from the drive stance (pitch %+.2f, roll %+.2f deg)%s",
             measure.attitude_deg.x(), measure.attitude_deg.y(),
             plan_.level_in_at_rest ? ", standing still" : ""));
  }

  // The plan a servo lag ahead, and here. Finishing in place, both are the pose the crossing ends
  // in, where the robot stands (step_finish_pose): the robot no longer travels along the plan.
  const double ahead_cm = v_hat_ * t.servo_lag_seconds;
  Vec2d finish_end_attitude = Vec2d{};
  const PlanAt ahead = finish_in_place_ ? step_finish_pose(measure, dt, finish_end_attitude)
                                        : between(s_ + ahead_cm);
  const PlanAt here = finish_in_place_ ? ahead : between(s_);
  planned_attitude_ = Vec2d(here.pitch, here.roll);
  // Short of where the plan's level-in is done, a plan whose centre paths are the search's
  // (Curb.CentreSearchWalk): the centre wheels' fore/aft there -- the search weighs none of their
  // poses before it, and plans no walk before the level-in begins: the level-in walks them to it.
  const bool to_level_end = centre_search_walk_on() && plan_.centres_searched &&
                            level_in_walk_ramp_on() && !finish_in_place_ &&
                            s_ + ahead_cm < plan_.level_from_s;
  const PlanAt level_end = to_level_end ? between(plan_.level_from_s) : ahead;

  // The base against its planned attitude, once it has been levelled in: off by more than
  // attitude_fault_deg for kAttitudeFaultSeconds, a fault (a slip, a wheel off an edge, a landing
  // on something); off by half that, filtered, for kAttitudeSlowSeconds, half the plan's speed.
  if (level.levelled) {
    const double err = attitude_error_deg(measure.attitude_deg, planned_attitude_);
    counts_.attitude_off_deg = max(counts_.attitude_off_deg, err);
    const double filtered = attitude_error_deg(level.filtered_attitude_deg, planned_attitude_);
    const bool was_slow = attitude_watch_.slow;
    if (attitude_watch_.tick(err, filtered, t.attitude_fault_deg, dt) == Verdict::FAULT) {
      fault(text("the base %.1f deg off its planned attitude for %.2f s (pitch %+.1f, roll %+.1f "
                 "deg; planned %+.1f / %+.1f), more than AttitudeFaultDeg %.1f",
                 err, attitude_watch_.off.seconds, measure.attitude_deg.x(),
                 measure.attitude_deg.y(), planned_attitude_.x(), planned_attitude_.y(),
                 t.attitude_fault_deg),
            /* safety= */ true);
      tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
      return;
    }
    if (attitude_watch_.slow && !was_slow) {
      log(text("the base %.1f deg off its planned attitude (half AttitudeFaultDeg): half the "
               "plan's speed",
               filtered));
    } else if (was_slow && !attitude_watch_.slow) {
      log(text("the base back within %.1f deg of its planned attitude",
               AttitudeWatch::release_deg(t.attitude_fault_deg)));
    }
  }

  // The measured margin, once levelled in: under min_live_stability_margin_cm the robot holds (no
  // wheel lifts, braked at half Deceleration) until it is kMarginReleaseCm back over it; under
  // kMarginFaultCm, a fault.
  live_margin_cm_ = margin_without(measure, 0);
  if (level.levelled) {
    const bool was_holding = margin_watch_.hold;
    if (margin_watch_.tick(live_margin_cm_, t.min_live_stability_margin_cm, dt) == Verdict::FAULT) {
      fault(
          text("the robot measured %.2f cm inside its wheels for %.2f s, under %.1f: near tipping",
               live_margin_cm_, margin_watch_.low.seconds, kMarginFaultCm),
          /* safety= */ true);
      tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
      return;
    }
    if (margin_watch_.hold && !was_holding) {
      ++counts_.margin_holds;
      log(text("the robot measured %.2f cm inside its wheels, under MinLiveStabilityMarginCm %.1f: "
               "no wheel lifts, braking",
               live_margin_cm_, t.min_live_stability_margin_cm));
    } else if (!margin_watch_.hold && was_holding) {
      log(text("the robot measured %.2f cm inside its wheels again: going on", live_margin_cm_));
    }
  }

  // Each leg against its servo lag model: off by kLegErrorFaultCm for
  // kLegErrorFaultSeconds, a fault naming it (a leg stalled, slipped, held).
  for (int i = 0; i < n; ++i) {
    const ExecLeg &l = measure.legs[i];
    const double err = l.lag_x_known ? sqrt(square(l.xz.y() - l.lag_z) + square(l.xz.x() - l.lag_x))
                                     : abs(l.xz.y() - l.lag_z);
    if (wheels_[i].leg_error.tick(l.valid ? err : 0.0, dt) == Verdict::FAULT) {
      fault(text(
          "'%s' (%s) %.1f cm off where its servo lag model has it for %.1f s, more than %.0f cm",
          in_.legs[i].name, wheel_state_name(wheels_[i].state), err,
          wheels_[i].leg_error.off.seconds, kLegErrorFaultCm));
      tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
      return;
    }
  }

  // The level-in's watchdog: kActionTimeoutFactor times the time the plan gives it, and the ramp's
  // own once it is known, plus kActionTimeoutExtraSeconds.
  if (level_in_begun_ && !level.levelled && level_in_from_ >= 0.0) {
    const double planned =
        max(plan_.level_in_seconds, level_ramp_from_ >= 0.0
                                        ? level_ramp_from_ - level_in_from_ + ramp_span_ +
                                              t.servo_lag_seconds + kLevelInSpareSeconds
                                        : 0.0);
    const double took = elapsed_ - level_in_from_;
    if (is_overdue(took, planned)) {
      fault(text("the level-in took %.1f s, more than %.0f x its planned %.2f s + %.0f (pitch "
                 "%+.2f, roll %+.2f deg%s)",
                 took, kActionTimeoutFactor, planned, kActionTimeoutExtraSeconds,
                 level.filtered_attitude_deg.x(), level.filtered_attitude_deg.y(),
                 level.attitude_active ? ", the attitude loop running"
                                       : ", the legs not yet on the terrain"));
      tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
      return;
    }
  }

  // Re-plan triggers: the heading turned from the plan's, a wheel's window moved from where the
  // plan has it (both from where the plan was made, as measured). Before any wheel has begun to
  // cross, a re-plan; after, none is possible -- the heading that far off faults, a window is
  // logged (every trigger works on measured distances).
  {
    const double yaw = rad_to_deg(acos(clamp(dot(measure.forward, plan_.heading), -1.0, 1.0)));
    if (yaw > kReplanYawDeg) {
      if (!has_crossing_begun()) {
        ask_replan(text("the heading turned %.1f deg from the plan's", yaw), Vec2d{},
                   /* heading= */ true);
      } else {
        fault(text("the heading turned %.1f deg from the plan's after a wheel began to cross (more "
                   "than %.0f): the plan no longer fits",
                   yaw, kReplanYawDeg));
        tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
        return;
      }
    }
    for (int i = 0; i < n; ++i) {
      const WheelPlan &p = plan_.wheels[i];
      ExecWheel &w = wheels_[i];
      if (w.state != WheelState::PLANTED || w.plane != 0 || p.held_from_start ||
          s_ >= p.s_lift_start) {
        continue;
      }
      const double drift =
          (w.past_edge_cm - m_->distance_past(i, s_, measure.legs[i].xz.x())) / cos;
      if (abs(drift) <= kReplanWindowCm) {
        continue;
      }
      const std::string why =
          text("'%s' %.1f cm %s its window than the plan has it", in_.legs[i].name, abs(drift),
               drift > 0.0 ? "nearer" : "further from");
      if (!has_crossing_begun()) {
        ask_replan(why, Vec2d{});
      } else if (!w.drift_logged) {
        w.drift_logged = true;
        log(text("%s (no re-plan once a wheel has begun to cross: its lift goes on its measured "
                 "distance)",
                 why));
      }
    }
  }

  // The chassis height: from where it stands to the plan's, then the plan's a servo lag ahead; at a
  // planned stop, to where it leaves from; finishing in place, to the plan's end height where the
  // robot stands. base_to: where it is headed this tick.
  double base_to = b_cmd_;
  if (level_in_begun_) {
    double to =
        dwelling_ && has(plan_.samples, next_stop_ + 1) ? plan_.samples[next_stop_ + 1].b : ahead.b;
    // A landing leg at its reach (set down a step, the chassis still a little high) waits on the
    // chassis, which the plan brings down with travel. When the robot is held back meanwhile -- a
    // lift that waits on this landing has its deadline down at a standstill, a wait that would
    // never end -- the chassis comes down to the leg now instead, as far as the plan's corridor
    // here lets every other leg reach. Held down (the most it has asked) while the wheel lands;
    // then let go no faster than the plan's own height comes down to it (or kReachReleaseCmS),
    // never back up in a step.
    bool landing = false;
    for (const ExecWheel &w : wheels_) {
      landing = landing || w.state == WheelState::PLANTING || w.state == WheelState::LOADING;
    }
    const bool held_back =
        v_cmd_ <= kHoldSpeedCmS + 1.0 && (holding_ || diag_.target_by == ExecTerm::DEADLINE ||
                                          diag_.target_by == ExecTerm::OPERATOR);
    if (!landing) {
      reach_lower_cm_ =
          max(0.0, min(reach_lower_cm_ - kReachReleaseCmS * dt, between(s_).b - b_cmd_));
    } else if (reach_drop() > 0.0 && held_back && !finish_in_place_) {
      reach_lower_cm_ = max(reach_lower_cm_, reach_drop() + kReachDropExtraCm);
    }
    // Where that is not enough (the far side lower than it was found, on a step near the most the
    // robot goes down), every leg goes nearer its end than planned while the wheel lands.
    const double kept = t.leg_range_margin;
    if (!landing) {
      leg_margin_ = min(kept, leg_margin_ + kReachReleaseCmS * dt);
    } else if (reach_drop() > 0.0 && held_back && !finish_in_place_ &&
               reach_lower_cm_ > reach_room() + 0.05 &&
               leg_margin_ > min(kept, kLegMarginLeastCm)) {
      if (leg_margin_ == kept) {
        log(text(
            "a landing leg %.2f cm short at its reach, the chassis as low as the legs up there "
            "let it: each may go to %.1f cm of its end",
            reach_drop(), kLegMarginLeastCm));
      }
      leg_margin_ = max(min(kept, kLegMarginLeastCm), leg_margin_ - kReachReleaseCmS * dt);
    }
    const double room = reach_room();
    // Finishing in place, none: the chassis comes down to the plan's end height, where every leg
    // reaches its ground (the plan's corridor there), and a landing leg at its reach waits on that
    // as it would on the plan's own travel.
    const double drop = finish_in_place_ ? 0.0 : min(reach_lower_cm_, room);
    if (drop > 0.0) {
      to = min(to, between(s_).b - drop);
      if (!reach_lowering_) {
        reach_lowering_ = true;
        log(text("a landing leg at its reach: the chassis comes down %.2f cm below the plan to it",
                 drop));
      }
    } else {
      reach_lowering_ = false;
    }
    // A wheel the plan has off the ground here that still carries (its lift late, or waiting on
    // another wheel's landing): the plan's height is for that wheel up, and may be more than its
    // leg reaches on the ground -- the leg would bottom out, and the base tip over that corner. The
    // chassis no higher than it reaches, until it lifts.
    if (const ScheduleSample *sm = plan_.sample_at(s_)) {
      double ceiling = std::numeric_limits<double>::max();
      int by = kNone;
      for (int i = 0; i < n; ++i) {
        if (((sm->airborne_mask >> i) & 1u) && is_support(i)) {
          const double c = support_ceiling(i, measure, ahead, ahead_cm, bias);
          if (c < ceiling) {
            ceiling = c;
            by = i;
          }
        }
      }
      // (Logged once it holds the chassis a little: 0.25 cm.)
      if (ceiling < to) {
        if (!support_ceiling_ && to - ceiling > 0.25) {
          support_ceiling_ = true;
          log(text(
              "the chassis held %.2f cm under the plan's height: '%s' still carries, at its reach",
              between(s_).b - ceiling, in_.legs[by].name));
        }
        to = ceiling;
      } else if (support_ceiling_) {
        support_ceiling_ = false;
        log("the chassis follows the plan's height again");
      }
    }
    // (Following the plan, with room to catch up with it; at rest -- a planned
    // stop, finishing in place -- at base_height_speed itself.)
    b_cmd_ = step_towards(b_cmd_, to, bh * dt * (dwelling_ || finish_in_place_ ? 1.0 : 1.5));
    base_to = to;
    if (!lowered_down_) {
      // The level-in's first stage: the corners the stance holds up are set down while every other
      // leg holds the stance, so the chassis is where it stands, not where the plan will have it --
      // a corner set down to reach the plan's chassis height (above the stance's) would jack its
      // side up and could lift the main wheels off the ground, and on a slope the robot would slide
      // on its free-rolling wheels.
      b_cmd_ = measure.origin_z;
    }
  } else {
    b_cmd_ = measure.origin_z;
  }
  b_cmd_lag_ = level_in_begun_
                   ? lag_step(static_cast<float>(b_cmd_lag_), static_cast<float>(b_cmd_),
                              static_cast<float>(dt), t.servo_lag_seconds)
                   : b_cmd_;

  // The attitude loop (once the level-in has the legs on the terrain), its integral held with fewer
  // than three wheels carrying or one loading. (Held too while a carrying wheel stands off its
  // surface, Curb.AttitudeIntegralGapCm: a rocking stance is not one to trim.)
  int num_planted = 0;
  bool any_loading = false;
  bool carrier_off = false;
  const double integral_gap = static_cast<double>(setting_attitude_integral_gap_cm.get());
  // (And while a carrying leg sits at its load cap, Curb.LoadCapHoldIntegral:
  // it cannot press further, and the integral would wind up against it.)
  bool cap_bound = false;
  const bool hold_on_cap = load_caps_ && setting_load_cap_hold_integral.get() != 0;
  for (int i = 0; i < n; ++i) {
    num_planted += wheels_[i].state == WheelState::PLANTED ? 1 : 0;
    any_loading = any_loading || wheels_[i].state == WheelState::LOADING;
    carrier_off =
        carrier_off || (integral_gap > 0.0 && is_support(i) && wheels_[i].bottom_cm > integral_gap);
    cap_bound = cap_bound || (hold_on_cap && is_support(i) && wheels_[i].load_cap_n > 0.0 &&
                              measure.legs[i].cap_bound_share >= kLoadCapBoundShare);
  }
  const Vec2d correction = level.tick_attitude(
      measure.attitude_deg, planned_attitude_, static_cast<float>(dt),
      num_planted >= kMinPlantedForIntegral && !any_loading && !carrier_off && !cap_bound, t);
  {
    SmallVector<Vec2d, 8> xy;
    SmallVector<bool, 8> support;
    SmallVector<float, 8> dz;
    for (int i = 0; i < n; ++i) {
      xy.push_back(Vec2d(measure.legs[i].xz.x(), m_->leg_y(i)));
      // (Not one that is still to be sure it met the ground: the others' targets would move for it,
      // and the base with them, which hides that the wheel goes down with its leg.)
      support.push_back(is_support(i) && !(wheels_[i].on_touch && !wheels_[i].touch_sure));
    }
    dz.assign(n, 0.0f);
    attitude_offsets(xy, support, correction, dz);
    for (int i = 0; i < n; ++i) {
      wheels_[i].attitude_dz = dz[i];
    }
    // The support legs are pressed into their surfaces by different amounts (main_wheel_preload on
    // the main wheels): standing on them, the base would tilt by the plane that best fits those
    // presses -- afresh whenever the set on the ground changes unevenly. That plane's tilt is taken
    // out of their targets (its mean stays: every leg pressed by it), so the presses share the load
    // out among the legs without tilting the base, and the attitude loop has only the rest to trim.
    double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sp = 0, sxp = 0, syp = 0;
    int on_ground = 0;
    for (int i = 0; i < n; ++i) {
      wheels_[i].preload_tilt_dz = 0.0;
      if (!support[i]) {
        continue;
      }
      const double x = xy[i].x(), y = xy[i].y(), p = m_->preload(i);
      sx += x;
      sy += y;
      sxx += x * x;
      syy += y * y;
      sxy += x * y;
      sp += p;
      sxp += x * p;
      syp += y * p;
      ++on_ground;
    }
    if (on_ground >= 3) {
      const double a11 = on_ground, a12 = sx, a13 = sy, a22 = sxx, a23 = sxy, a33 = syy;
      const double det = a11 * (a22 * a33 - a23 * a23) - a12 * (a12 * a33 - a23 * a13) +
                         a13 * (a12 * a23 - a22 * a13);
      if (abs(det) > 1e-6) {
        const double bx = (a11 * (sxp * a33 - a23 * syp) - sp * (a12 * a33 - a23 * a13) +
                           a13 * (a12 * syp - sxp * a13)) /
                          det;
        const double cy = (a11 * (a22 * syp - sxp * a23) - a12 * (a12 * syp - sxp * a13) +
                           sp * (a12 * a23 - a22 * a13)) /
                          det;
        const double mean = (bx * sx + cy * sy) / on_ground;
        for (int i = 0; i < n; ++i) {
          if (support[i]) {
            wheels_[i].preload_tilt_dz = bx * xy[i].x() + cy * xy[i].y() - mean;
          }
        }
      }
    }
  }

  // The wheels' states.
  for (int i = 0; i < n; ++i) {
    const WheelPlan &p = plan_.wheels[i];
    ExecWheel &w = wheels_[i];
    const ExecLeg &l = measure.legs[i];
    switch (w.state) {
    case WheelState::HELD:
      if (w.stance_up) {
        // Up in the stance the crossing finishes in: it stays there.
        break;
      }
      if (w.lower) {
        if (level_in_begun_) {
          w.plane = 0;
          set_state(i, WheelState::PLANTING, "set down for the level-in");
        }
      } else if (level_in_begun_ &&
                 l.wheel_world.z() >= w.z_top + swing_raise_ - kClearToleranceCm) {
        set_state(i, WheelState::CLEAR, "carried up from the drive stance");
      }
      break;
    case WheelState::PLANTED: {
      if (w.plane != 0 || p.held_from_start) {
        break;
      }
      // On the plan's position; or sooner when the robot runs ahead of the plan, by the time left
      // to its window at the speeds it will run. (A centre wheel after the walk the plan has it
      // make first, as far as it can make it, as the deadline takes it.)
      double to_window = (p.d_up - w.past_edge_cm) / cos;
      to_window += walk_credit(i, measure, to_window);
      const bool on_position = s_ >= p.s_lift_start - 1e-6;
      // Or on the last tick short of it: begun on the first tick past it, a lift ran up to a tick
      // late against a plan that has no tick in it, and its deadline and braking cap took that back
      // from the speed (to rest, where it came on top of a lift's start). A lift begun so that its
      // permit refuses waits, unblocked, as one on time does.
      const bool on_tick = !on_position && s_ + tick_lead_cm() >= p.s_lift_start;
      const bool on_time = level.levelled && v_hat_ > 1.0 && seconds_to(s_ + to_window) <= p.t_lift;
      // Or the robot stands, braked to wait for this very lift, a little short of the plan's
      // position (kHeldShortCm): it comes no nearer with the wheel down, so the lift would wait on
      // the travel and the travel on the lift. (Nor does it move with this one by its window, sent
      // the other way.)
      const bool held_short =
          w.stood_inside ||
          (holding_ &&
           is_held_short_of_lift(s_, p.s_lift_start, diag_.braking_leg == i, diag_.braking));
      if (!on_position && !on_tick && !on_time && !held_short) {
        break;
      }
      std::string why;
      std::uint32_t margin_set = 0;
      if (lift_permit(i, measure, level, why, &margin_set)) {
        if (w.blocked) {
          ++counts_.lifts_blocked;
        }
        w.blocked = false;
        w.blocked_why.clear();
        w.blocked_margin_set = 0;
        ++(on_position || on_tick || held_short ? counts_.lifts_on_position
                                                : counts_.lifts_on_time);
        set_state(
            i, WheelState::LIFTING,
            on_position ? text("on the plan's position (%.1f)", p.s_lift_start)
            : on_tick ? text("on the plan's position (%.1f), the tick short of it", p.s_lift_start)
            : held_short ? text("the robot standing for it, short of the plan's position (%.1f)",
                                p.s_lift_start)
                         : text("ahead of the plan's position (%.1f): %.2f s to its window",
                                p.s_lift_start, seconds_to(s_ + to_window)));
      } else if (!on_position && early_lift_waits_on()) {
        // Due only by the time left (short of the plan's position): its lift may begin sooner where
        // its permit holds, but where it does not the wheel is not blocked yet -- the plan's own
        // position is still ahead, where the plan has the set it leaves off the ground stand.
        // Blocked there, its deadline would slow the robot for a lift the plan has a little further
        // on (to a crawl, at a set whose predicted margin falls away just short of where the plan
        // lifts it).
        w.blocked = false;
        w.blocked_why.clear();
        w.blocked_margin_set = 0;
      } else {
        if (!w.blocked || w.blocked_why != why) {
          log(text("%-12s lift blocked: %s", in_.legs[i].name, why));
        }
        w.blocked = true;
        w.blocked_why = why;
        // (Kept while it stays blocked: refused next for another reason
        // -- the stick let go, a centre wheel off its plan with the
        // margin over the live floor -- the seat does not go back for it.)
        if (margin_set != 0) {
          w.blocked_margin_set = margin_set;
        }
      }
      break;
    }
    case WheelState::LIFTING:
      // Up at the height it is aimed at (aimed over the rise to come, waiting on the chassis to
      // rise to its window): lifted, as far as the lift watchdog is concerned, which times it from
      // the last tick it stood there.
      // Or as high as its leg goes, the chassis to rise on the way to its window: that takes as long
      // as the robot does to get there, and short of the window it waits for the wheel.
      w.waits_on_chassis =
          l.xz.y() >=
          clamp_to_reach(i, l.xz.x(), std::numeric_limits<float>::max()) - kClearToleranceCm;
      if (w.waits_on_chassis ||
          l.wheel_world.z() >= w.z_top + swing_raise_ - w.target_rise_cm - kClearToleranceCm) {
        w.at_aim_at = elapsed_;
      }
      if (l.wheel_world.z() >= w.z_top +
                                   (w.stood_inside && w.waits_on_chassis ? 0.0 : swing_raise_) -
                                   (w.stood_inside ? kByWindowToleranceCm : kClearToleranceCm)) {
        // Up and clear: a climb's lift that took kLateActionSeconds longer
        // than planned is logged late.
        const double took = elapsed_ - w.since;
        const bool late = m_->is_climb() && took > p.t_lift + kLateActionSeconds;
        counts_.late_actions += late ? 1 : 0;
        set_state(i, WheelState::CLEAR,
                  late ? text("late: %.2f s against the %.2f s planned", took, p.t_lift)
                       : std::string());
      } else if (w.past_edge_cm >= p.d_down) {
        w.plane = 1;
        set_state(i, WheelState::PLANTING, "past its window before it was clear");
      } else if (finish_in_place_ && w.landed_past_cm >= p.d_down) {
        // Finishing in place, past its window where it would land (can_finish_in_place took it for
        // one that may be set down where it is) though its centre is not yet: set down here. The
        // robot is braked to rest, so its centre gets no further, and past its drop the wheel is no
        // longer aimed at the height that would make it Clear -- left Lifting it never landed, and
        // the crossing ended in a fault instead of finishing. Before the abort below, which would
        // plant it on the near plane.
        ++counts_.in_place_landings;
        w.plane = 1;
        set_state(i, WheelState::PLANTING,
                  "finishing in place: set down where it is, before it was clear");
      } else if (w.bottom_cm <= kAbortWithinCm) {
        // Still near the ground: the robot measured with it (and every other wheel off the ground)
        // up must still stand; if not -- or holding on the measured margin -- it goes back down,
        // and its lift waits for its permit again.
        const double margin = margin_without(measure, 0);
        if (margin < t.min_live_stability_margin_cm - kAbortHysteresisCm || margin_watch_.hold) {
          ++counts_.lifts_aborted;
          w.blocked = true;
          w.blocked_why = text("with it up the robot stood %.2f cm inside its wheels "
                               "(MinLiveStabilityMarginCm %.1f)",
                               margin, t.min_live_stability_margin_cm);
          set_state(i, WheelState::PLANTED,
                    text("lift aborted %.2f cm off the ground: %s", w.bottom_cm, w.blocked_why));
        }
      } else if (m_->is_climb()
                 // (From the lift's start, or the last tick it stood at its aim:
                 // aimed higher at once, it has its time to get up there.)
                 && is_overdue(elapsed_ - max(w.since, w.at_aim_at),
                               p.t_lift_min > 0.0 ? p.t_lift_min : p.t_lift, p.t_ease)) {
        // A climb's lift is the leg's rise to clear the curb top: it
        // never got there.
        fault(
            text("'%s' (lifting) took %.1f s and did not lift clear, more than %.0f x its planned "
                 "%.2f s + %.2f eased + %.0f (%.1f cm under the height that clears its window)",
                 in_.legs[i].name, elapsed_ - w.since, kActionTimeoutFactor,
                 p.t_lift_min > 0.0 ? p.t_lift_min : p.t_lift, p.t_ease, kActionTimeoutExtraSeconds,
                 w.z_top + swing_raise_ - l.wheel_world.z()));
        tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
        return;
      }
      break;
    case WheelState::CLEAR: {
      // Past its window where it will be set down (the plan's landing) -- finishing in place, where
      // it is: the robot no longer travels on to the plan's position for it. (On the tick nearest
      // the plan's landing: half a tick ahead of it at most.)
      const bool on_landing = s_ + 0.5 * tick_lead_cm() >= p.s_land - 1.0;
      if (w.landed_past_cm >= p.d_down && (on_landing || finish_in_place_)) {
        // (Set down short of the plan's landing: one only finishing in
        // place lands.)
        const bool short_ = !on_landing;
        counts_.in_place_landings += short_ ? 1 : 0;
        w.plane = 1;
        set_state(i, WheelState::PLANTING,
                  short_ ? text("finishing in place: set down where it is, %.1f cm short of the "
                                "plan's landing",
                                p.s_land - s_)
                         : std::string());
      }
      break;
    }
    case WheelState::PLANTING: {
      // The trace under it: the ground there against where it is set
      // down to (Lower, cm: positive lower, negative higher).
      double lower = 0.0;
      bool none = false;
      bool seen = false;
      for (const TerrainProbe &pr : measure.probes) {
        if (pr.leg != i || abs(pr.ahead_cm) > 1e-3) {
          continue;
        }
        const double expect =
            (w.plane == 1 ? terrain.far_side : terrain.near_side).height_at(pr.xy) +
            (w.plane == 1 ? bias.y() : bias.x());
        if (pr.hit || (expect <= pr.above_z && expect >= pr.below_z)) {
          seen = true;
          none = !pr.hit;
          lower = expect - (pr.hit ? pr.z : pr.below_z);
        }
      }
      // Touchdown: its bottom on the surface -- as planned, or as the trace under it finds it,
      // within landing_tolerance_cm above the plan (a surface its bias has not taken up yet) -- or
      // its leg stopped above where the servo lag model has it, or stopped with the model there. A
      // leg still going down, if slower than the model, is not down. Stopped (or pressing) within
      // landing_tolerance_cm of its surface it is down; further above, the landing check below
      // faults: the two bands meet, so no landing stopped short is left pressing on until its
      // timeout.
      const bool near_side = w.bottom_cm <= t.landing_tolerance_cm + kTerrainToleranceCm;
      // (Where the trace has found the ground, on the far side, over kGroundSeconds: one reading a
      // few millimetres high would have the wheel down in the air. As traced, not taken to be low.)
      const double under =
          w.plane == 1 && w.ground_seen ? bias_under(i, bias).y() - w.ground_off_cm : lower;
      const bool on_traced = seen && !none &&
                             under >= -(t.landing_tolerance_cm + kTerrainToleranceCm) &&
                             w.bottom_cm + under <= kTouchCm;
      const bool touch = w.bottom_cm <= kTouchCm || (near_side && on_traced);
      const bool leg_stopped = w.meas_vz > -kStallSpeedCmS;
      // Its set-down begun: the leg come down kPlantBegunCm from the highest it was since the
      // set-down was sent, or the servos given their start (leg_start_seconds). Before that a leg
      // not yet going down -- its motors' profiles still a command interval behind and
      // accelerating; a 5-bar's two hips starting equal and opposite, which walks it fore/aft
      // before it comes down; a crank still turning up off its swing -- has met nothing: read as
      // stopped, it faulted as held up over its landing on the second tick of a sound set-down.
      const bool begun =
          w.plant_top_z - l.xz.y() >= kPlantBegunCm || elapsed_ - w.since >= leg_start_seconds();
      // A leg stopped at its reach has not touched down: it waits on the
      // chassis.
      const bool stall =
          begun && near_side && leg_stopped && l.xz.y() - l.lag_z >= kStallCm && w.cmd_z < l.xz.y();
      const bool model = near_side && leg_stopped && !w.reach_clamped &&
                         l.lag_z <= w.target_z + 0.05 && w.since + 0.5 < elapsed_;
      // Or pressing on the ground: its leg still going down, the wheel
      // not -- the leg lifting the robot instead (PressWatch).
      const bool pressing = w.press.tick(l.wheel_world.z(), l.xz.y(), dt);
      const bool press = near_side && pressing;
      // Or its leg carrying the robot (Curb.LoadTouchN, its motors'
      // efforts), for longer than a jolt of it lasts (kLoadTouchSeconds).
      const double load_touch_n = static_cast<double>(setting_load_touch_n.get());
      const bool load_touch = w.load_touch.tick(load_touch_n > 0.0 && begun && near_side &&
                                                    l.load && l.load_n > load_touch_n,
                                                dt, kLoadTouchSeconds);
      // The landing check. Stopped by something above where it is to land by more than
      // landing_tolerance_cm -- the lip, a thing lying there -- (for kTouchdownFaultSeconds), or
      // pressing on it there: a fault, naming it.
      const bool above = w.bottom_cm > t.landing_tolerance_cm + kTerrainToleranceCm;
      // (Not a 5-bar trailing its fore/aft as well: its motors are behind both -- set down while
      // walked aft, held still over the ground -- not its wheel stopped by something under it,
      // which leaves its fore/aft free.)
      const bool x_behind = l.lag_x_known && abs(l.xz.x() - l.lag_x) >= kXBehindCm;
      const bool held_up = begun && leg_stopped && l.xz.y() - l.lag_z >= kStallCm &&
                           w.cmd_z < l.xz.y() && above && !x_behind;
      if (w.land_high.tick_fault(held_up, dt, kTouchdownFaultSeconds) || (pressing && above)) {
        w.land_fault = true;
        fault(text(
            "'%s' (planting) set down %.1f cm above where it was to land %.1f cm past the edge (on "
            "the lip, or something on its surface), more than LandingToleranceCm %.1f",
            in_.legs[i].name, w.bottom_cm, w.past_edge_cm, t.landing_tolerance_cm));
        tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
        return;
      }
      // Planting too long (its time at its reach, waiting on the chassis, left out):
      // kActionTimeoutFactor times its planned plant plus kActionTimeoutExtraSeconds.
      w.planting_for += w.reach_clamped || w.waits_on_edge ? 0.0 : dt;
      if (is_overdue(w.planting_for, p.t_plant)) {
        w.land_fault = true;
        fault(text("'%s' (planting) took %.1f s and did not touch down, more than %.0f x its "
                   "planned %.2f s + %.0f (its bottom %+.1f cm over where it was to land)",
                   in_.legs[i].name, w.planting_for, kActionTimeoutFactor, p.t_plant,
                   kActionTimeoutExtraSeconds, w.bottom_cm));
        tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
        return;
      }
      // No ground where it is to land: the trace under it finds the surface more than
      // landing_tolerance_cm lower than it is set down to (or nothing at all) -- before it touches,
      // for kTouchdownFaultSeconds. Lifted clear again, and a fault.
      {
        if (w.no_ground.tick_fault(seen && lower > t.landing_tolerance_cm + kTerrainToleranceCm, dt,
                                   kTouchdownFaultSeconds)) {
          w.relift = true;
          fault(text("'%s' (planting) found no ground where it was to land %.1f cm past the edge: "
                     "the surface under it %s%.1f cm lower than planned, more than "
                     "LandingToleranceCm %.1f; lifted clear again",
                     in_.legs[i].name, w.past_edge_cm, none ? "at least " : "", lower,
                     t.landing_tolerance_cm));
          tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
          return;
        }
      }
      if (touch || stall || model || press || load_touch) {
        // Down late by more than kLateActionSeconds: logged.
        const double took = elapsed_ - w.since;
        const bool late = w.plane == 1 && took > p.t_plant + kLateActionSeconds;
        counts_.late_actions += late ? 1 : 0;
        // Down: its command back to where the leg stopped (it can go no further), and from there to
        // its load -- moved on as the legs carrying the robot are: each runs its command ahead of
        // where it is by the servo lag of the chassis' motion (the chassis coming down after a
        // descent's landing, rising on a climb), and a leg that joined them with no such lead would
        // trail them by it, then catch up only after its command had: the base would tip over its
        // corner.
        double lead = 0.0, rate = 0.0;
        int carrying = 0;
        for (int j = 0; j < n; ++j) {
          if (j != i && wheels_[j].state == WheelState::PLANTED) {
            lead += wheels_[j].cmd_z - measure.legs[j].lag_z;
            rate += wheels_[j].cmd_vz;
            ++carrying;
          }
        }
        lead =
            carrying > 0 ? clamp(lead / carrying, -kTouchdownLeadMaxCm, kTouchdownLeadMaxCm) : 0.0;
        w.cmd_z = max(w.cmd_z, l.xz.y() - min(m_->preload(i), kPlantProbeCm)) + lead;
        w.cmd_vz = carrying > 0 ? rate / carrying : 0.0;
        w.touch_z = w.cmd_z;
        const double higher = w.bottom_cm;
        set_state(
            i, WheelState::LOADING,
            text("touched down (%s), its bottom %+.2f cm%s",
                 touch        ? (w.bottom_cm <= kTouchCm ? "on the surface"
                                                         : "on the surface traced under it")
                 : stall      ? "its leg stopped"
                 : press      ? "pressing on the ground"
                 : load_touch ? text("its leg carrying %.0f N", l.load_n)
                              : "the lag model there",
                 w.bottom_cm,
                 late ? text("; late: %.2f s against the %.2f s planned", took, p.t_plant) : ""));
        // On ground higher than it was found, its leg stopped by it or carrying the robot: it
        // stands there (Curb.StandOnTouch).
        w.on_touch = setting_stand_on_touch.get() != 0 && higher > kTouchCm && l.load &&
                     (stall || press || load_touch) && w.touches <= kTouchesMost;
        w.touch_sure = false;
        w.touch_off_cm = w.touched_at_cm = w.touch_read_cm = w.raw_bottom_cm;
        w.touched_for = w.bare_for = 0.0;
      }
      break;
    }
    case WheelState::LOADING: {
      const bool is_at_its_end =
          leg_margin_ <= min(static_cast<double>(t.leg_range_margin), kLegMarginLeastCm) + 1e-6;
      // Loaded once it has pressed down for kLoadSeconds: not while its leg is at its reach, unable
      // to -- but where it goes no further, and stands on the ground there, the rest of its press
      // comes with the chassis' coming down along the way.
      w.loading += (w.reach_clamped && !(is_at_its_end && w.bottom_cm <= kTouchCm)) ||
                           overloaded(i, measure, /*count_cap=*/false)
                       ? 0.0
                       : dt;
      // (Taken to have met higher ground, not before that is sure: the next wheel may lift then.)
      if (w.loading >= kLoadSeconds && !(w.on_touch && !w.touch_sure)) {
        const std::string check = abs(w.bottom_cm) > t.swing_clearance * 0.6
                                      ? text("landed %+.2f cm off the plane", w.bottom_cm)
                                      : std::string();
        set_state(i, WheelState::PLANTED, check);
      }
      break;
    }
    default:
      break;
    }
  }

  // The level-in's first stage: the corners the drive stance holds up and the
  // plan has down set down first, before any other leg moves.
  if (level_in_begun_ && !lowered_down_) {
    lowered_down_ = true;
    for (int i = 0; i < n; ++i) {
      lowered_down_ =
          lowered_down_ && !(wheels_[i].lower && wheels_[i].state != WheelState::PLANTED);
    }
  }
  if (lowered_down_ && level_ramp_from_ < 0.0) {
    // The level-in's second stage: every support leg from where the stance has it to its level
    // target, together, along one S-curve in time -- its rate and the rate's change bounded so that
    // no leg moves faster than leg_speed / leg_acceleration and the base turns from the stance's
    // attitude to the plan's (pitch and roll together, along the straight way between them) no
    // faster than tilt_rate_deg_per_sec / tilt_accel_deg_per_sec2.
    level_ramp_from_ = elapsed_;
    b_cmd_ramp_ = b_cmd_;
    double move = 0.0;
    for (int i = 0; i < n; ++i) {
      ExecWheel &w = wheels_[i];
      w.stance_z = w.cmd_z;
      if (is_support(i)) {
        const double x = m_->is_centre(i) ? w.cmd_x : measure.legs[i].xz.x();
        const double to = clamp_to_reach(
            i, x,
            support_target(i, measure, ahead, ahead_cm, m_->preload(i), bias) + w.preload_tilt_dz);
        move = max(move, abs(to - w.cmd_z));
      }
    }
    // (The attitude the base holds, over kRampAttitudeSeconds: braking into the crossing pitched it
    // for a moment, and an S-curve sized for that turn held the whole level-in -- and the chassis'
    // rise with it -- back.)
    const Vec2d off =
        (ramp_attitude_ ? ramp_attitude_deg_ : measure.attitude_deg) - planned_attitude_;
    const double turn = length(off);
    ramp_rate_ = min(t.tilt_rate_deg_per_sec / max(turn, 1e-3), leg_speed / max(move, 1e-3));
    ramp_accel_ = min(t.tilt_accel_deg_per_sec2 / max(turn, 1e-3), leg_accel / max(move, 1e-3));
    // (The centre wheels carrying the robot walk to the plan's fore/aft along the same ramp,
    // Curb.LevelInWalkRamp: no quicker than center_shift_speed walks the longest walk, and that
    // walk sped up and slowed no harder than the drive's Acceleration / Deceleration -- a wheel
    // carrying the robot, walked, pushes the chassis on and then brakes it.)
    double walk = 0.0;
    if (level_in_walk_ramp_on()) {
      for (int side = 0; side < 2; ++side) {
        const int c = centre_[side];
        if (c != kNone) {
          wheels_[c].stance_x = wheels_[c].cmd_x;
          walk = is_support(c) ? max(walk, abs(level_end.x[side] - wheels_[c].cmd_x)) : walk;
        }
      }
      if (walk > 0.05) {
        ramp_rate_ = min(ramp_rate_, max(0.1, static_cast<double>(t.center_shift_speed)) / walk);
        ramp_accel_ = min(
            ramp_accel_, max(1.0, static_cast<double>(min(t.acceleration, t.deceleration))) / walk);
      }
    }
    ramp_rate_ = max(ramp_rate_, 1e-3);
    ramp_accel_ = max(ramp_accel_, 1e-3);
    ramp_span_ = s_curve_seconds(1.0, ramp_rate_, ramp_accel_);
    log(text("levelling in: the legs to the terrain over %.2f s (the base %.2f deg off the plan's "
             "attitude, the legs %.2f cm at most off their targets, the centre wheels %.1f cm from "
             "their fore/aft)",
             ramp_span_, turn, move, walk));
  }
  // The level-in's ramp: the share of the move done (0 to 1); done once
  // the ramp is complete and the base is level.
  double ramp = 1.0, ramp_left = 0.0;
  bool ramp_done = false;
  if (level_ramp_from_ >= 0.0) {
    const double into = elapsed_ - level_ramp_from_;
    ramp_done = into >= ramp_span_;
    if (!level.levelled) {
      ramp = ramp_done ? 1.0 : s_curve_share(into, 1.0, ramp_rate_, ramp_accel_);
      ramp_left = max(0.0, ramp_span_ - into);
    }
  } else if (level_in_begun_) {
    ramp_left = max(0.05, plan_.level_in_seconds - static_cast<double>(t.servo_lag_seconds) - 0.3);
  }

  // A wheel the plan has down by now still off the ground (landing late): the centre wheels hold
  // their fore/aft until it is down -- the walk the plan makes from there on is for the robot
  // standing on it. They then lag the plan, which slows the robot and holds the lifts that need
  // them. Finishing in place, the plan's end has every wheel down, so the walk home waits for each
  // wheel still up to be set down, and for one that met the ground too high to be sure it did.
  int late_leg = kNone;
  for (int j = 0; j < n && late_leg == kNone; ++j) {
    const ExecWheel &w = wheels_[j];
    late_leg = (is_airborne(w.state) && !w.stance_up &&
                (s_ > plan_.wheels[j].s_loaded || finish_in_place_)) ||
                       (finish_in_place_ && w.on_touch && !w.touch_sure)
                   ? j
                   : kNone;
  }
  if ((late_leg != kNone) != centres_held_) {
    centres_held_ = late_leg != kNone;
    log(centres_held_
            ? (finish_in_place_ ? text("the centre wheels hold their fore/aft: finishing in place, "
                                       "'%s' is still to be set down",
                                       in_.legs[late_leg].name)
                                : text("the centre wheels hold their fore/aft: '%s' is not down "
                                       "where the plan has it (%.1f)",
                                       in_.legs[late_leg].name, plan_.wheels[late_leg].s_loaded))
            : std::string("the centre wheels walk on"));
  }

  // Swing clearance: a clear wheel's rim, inside its window, nearer than kSwingFaultCm to the
  // terrain the probes find under it stops the robot; still there after kSwingFaultSeconds, a
  // fault.
  swing_stop_ = false;
  int swing_leg = kNone;
  double swing_gap = 0.0;
  for (int i = 0; i < n; ++i) {
    ExecWheel &w = wheels_[i];
    const WheelPlan &p = plan_.wheels[i];
    if (w.state != WheelState::CLEAR || w.past_edge_cm <= p.d_up || w.past_edge_cm >= p.d_down) {
      w.swing_low.reset();
      continue;
    }
    const double gap = rim_gap(i, measure.legs[i].wheel_world, m_->radius(i), m_->roll_direction(i),
                               m_->tyre_width(i), measure.probes);
    const Verdict verdict = w.swing_low.tick(gap, dt);
    if (verdict == Verdict::FAULT) {
      fault(text("'%s' (clear) %.2f cm over the terrain under it, %.1f cm past the edge inside its "
                 "window, for %.1f s (under %.1f)",
                 in_.legs[i].name, gap, w.past_edge_cm, w.swing_low.low.seconds, kSwingFaultCm));
      tick_halted(measure, level, out, dt, /*wheels_measured=*/true);
      return;
    }
    if (verdict == Verdict::HOLD && (!swing_stop_ || gap < swing_gap)) {
      swing_stop_ = true;
      swing_leg = i;
      swing_gap = gap;
    }
  }

  // The legs' targets and commands.
  bool caught_up = true;
  for (int i = 0; i < n; ++i) {
    ExecWheel &w = wheels_[i];
    const ExecLeg &l = measure.legs[i];
    const bool centre = m_->is_centre(i);
    // (Not walked this tick, its target is where it is sent.)
    w.walk_to = w.cmd_x;
    bool walked = false;
    if (centre && level_in_begun_ && lowered_down_) {
      // A 5-bar walks to the plan's fore/aft a servo lag ahead; at a planned stop, to where the
      // robot leaves from; finishing in place, home, at center_shift_speed itself (nothing to catch
      // up with).
      const int side = m_->side(i);
      // Every wheel across, into the stance the crossing finishes in: the stance's fore/aft
      // (end_centre_x). (Short of where the level-in is done, where the plan has it there.)
      double to = dwelling_ && has(plan_.samples, next_stop_ + 1)
                      ? plan_.samples[next_stop_ + 1].x[side]
                      : end_centre_x(level_end.x[side]);
      // (Whether it is the plan's own walk a servo lag ahead that it follows: where that walk ends
      // is then known.)
      const bool plan_walk = !dwelling_ && !finish_in_place_ && !to_level_end &&
                             end_centre_x(level_end.x[side]) == level_end.x[side];
      // How hard its walk's command may change its rate (Curb.HipAccelWalk; 0: nothing bounds it --
      // no hips told, or the switch off -- and it is walked as it always was).
      const double walk_accel =
          hip_walk_accel_cm_s2(l, static_cast<double>(setting_hip_accel_walk.get()));
      // The plan's walk with its corners rounded (Curb.WalkSmoothSeconds):
      // its mean over the travel of that long either side of where it is read.
      const double smooth_cm =
          plan_walk && walk_accel > 0.0
              ? max(0.0, v_hat_) * max(0.0, static_cast<double>(setting_walk_smooth_seconds.get()))
              : 0.0;
      if (smooth_cm > 0.05) {
        to = mean_walk_at(side, s_ + ahead_cm, smooth_cm);
      } else if (plan_walk && walk_accel > 0.0 && s_ + ahead_cm > walk_plan_cap()) {
        // (Too slow for a mean to round anything, a servo lag ahead is past a planned stop the
        // robot has not come to rest at: the pose it stops in, not the re-pose made there at rest.)
        to = walk_plan_at(side, s_ + ahead_cm);
      }
      const double plan_to = to;
      // Still in the air at its landing, not yet setting down: walked aft no further than keeps it
      // past the end of its window (or where it is, short of that) -- the plan holds a landing
      // wheel still over the ground from just past there (Curb.CentreGroundHoldFrom), and that walk
      // sent a servo lag ahead would hold it short of where its landing may begin.
      const WheelPlan &wp = plan_.wheels[i];
      // In the air on its way over -- lifting or clear -- short of its swing's top for its 5-bar's
      // reach at that fore/aft (Curb.LiftReachWalk): the first fore/aft the plan has it at further
      // on in its swing that reaches it.
      w.reach_walk = false;
      // (Off the ground: a wheel still taking its unloading on its tread is
      // not walked under the robot.)
      if (!dwelling_ && !finish_in_place_ && w.plane == 0 &&
          (w.state == WheelState::CLEAR ||
           (w.state == WheelState::LIFTING && w.bottom_cm > kTouchCm)) &&
          setting_lift_reach_walk.get() != 0) {
        const double top = w.z_top + swing_raise_;
        auto reaches = [&](double x) {
          const Vec2d r = m_->reach(i, x);
          return r.x() <= r.y() &&
                 m_->leg_z_for_world_z(i, x, top, b_cmd_, ahead.pitch, ahead.roll) <=
                     r.y() - leg_margin_ + (w.stood_inside ? kClearToleranceCm : 1e-6);
        };
        if (!reaches(to)) {
          for (double at = s_ + ahead_cm; at <= wp.s_land + 1e-6; at += max(0.5, plan_.sample_cm)) {
            const double x = between(at).x[side];
            if (reaches(x)) {
              w.reach_walk = abs(x - to) > 0.05;
              if (w.reach_walk && !w.reach_walked) {
                w.reach_walked = true;
                log(text("%-12s walked to %+.1f cm, where the plan has it further on in its swing "
                         "(%+.1f here): its 5-bar reaches its swing's top there",
                         in_.legs[i].name, x, to));
              }
              to = x;
              break;
            }
          }
        }
      }
      if (!dwelling_ && !finish_in_place_ && w.plane == 0 &&
          (w.state == WheelState::LIFTING || w.state == WheelState::CLEAR) &&
          s_ + 0.5 * tick_lead_cm() >= wp.s_land - 1.0 && to < w.cmd_x &&
          centre_hand_off_on(m_->is_climb(), in_.model)) {
        // (The command runs a servo lag ahead of the wheel, which follows that far behind it: the
        // wheel past the window's end with the command that much short of it.)
        const double lead = max(0.0, v_hat_) * max(0.0, static_cast<double>(t.servo_lag_seconds)) *
                            m_->normal_share();
        const double need = wp.d_down + kLandGateSlackCm - lead;
        const double d = m_->distance_past(i, s_, to);
        if (d < need) {
          to = max(to, min(w.cmd_x, to + (need - d) / max(0.1, m_->normal_share())));
        }
      }
      if (!centres_held_) {
        double step = css * (finish_in_place_ ? 1.0 : 1.25) * dt;
        // With the hand-off (Curb.ClimbCentreHandOff, Curb.DescentCentreHandOff): a wheel carrying
        // the robot walks aft no faster than the chassis travels -- it may stand still on the
        // ground, but walked faster it would push the chassis on through its 5-bar, whatever the
        // wheels are asked (the oblique climb up a grade ran away so).
        if (to < w.cmd_x && is_support(i) && !dwelling_ &&
            centre_hand_off_on(m_->is_climb(), in_.model)) {
          step = min(step, (max_aft_walk_per_cm_now(m_->is_climb(), in_.model) * max(0.0, v_hat_) +
                            kPlantedWalkSlackCmS) *
                               dt);
        }
        // One landing -- being set down, or in the air past where its landing begins -- no faster
        // than the plan walks it there (at least the travel) and kLandingWalkSlackCmS (the
        // support's slack: less blocked the rear's lift): all but still over the ground as it comes
        // down, not snapped aft after the landing gate above has held it.
        else if (to < w.cmd_x && !dwelling_ && centre_hand_off_on(m_->is_climb(), in_.model) &&
                 (w.state == WheelState::PLANTING ||
                  ((w.state == WheelState::LIFTING || w.state == WheelState::CLEAR) &&
                   s_ + 0.5 * tick_lead_cm() >= wp.s_land - 1.0))) {
          const double per_cm = max(1.0, between(s_).x[side] - between(s_ + 1.0).x[side]);
          step = min(step, (per_cm * max(0.0, v_hat_) + kLandingWalkSlackCmS) * dt);
        }
        if (phase_ == ExecPhase::SETTLE && in_.finish.valid && in_.finish.has_centre_x &&
            is_support(i)) {
          step = min(step, kFinishWalkSpeedCmS * dt);
        }
        // No faster than its hips turn (ExecLeg::hip_max_rate), with what the height's own move
        // leaves them: walked past them, one hip falls behind the other and the leg bends off its
        // pose. (The plan's walk it then lags slows the robot: the Track term.)
        step = min(step, hip_walk_cm_s(l, w.cmd_vz) * dt);
        // Overloaded, it holds its fore/aft (Curb.LoadCapWalkHold): walked
        // aft it would carry yet more.
        if (to < w.cmd_x && is_support(i) && overloaded(i, measure, /*count_cap=*/true)) {
          step = 0.0;
          if (!w.walk_hold_logged) {
            w.walk_hold_logged = true;
            log(text("'%s' holds its walk aft: its leg carrying %s N (hips %+.0f / %+.0f N*m bound "
                     "%.2f of the frame)",
                     in_.legs[i].name, l.load ? text("%.0f", l.load_n) : "?", l.tau_mean_nm.x(),
                     l.tau_mean_nm.y(), l.cap_bound_share));
          }
        }
        // In the level-in's ramp, a wheel carrying the robot walks along it
        // from where the stance had it (Curb.LevelInWalkRamp).
        const bool ramp_walk = level_in_walk_ramp_on() && level_ramp_from_ >= 0.0 && !ramp_done &&
                               !level.levelled && is_support(i) && !dwelling_ && !finish_in_place_;
        // (Towards it no faster than Step: a re-plan adopted in the ramp, or
        // the hand-off's aft-walk cap, still bound each tick.)
        w.walk_to = ramp_walk ? lerp(w.stance_x, to, ramp) : to;
        // Within what its hips follow (Curb.HipAccelWalk): the walk's rate changed no harder than
        // turns either hip at that share of its motor's acceleration. A walk that starts, stops or
        // turns back in one tick is beyond the motors' profiles, each hip falling behind its
        // command by its own time, and the wheel leaves the height it is commanded for as long:
        // under a leg that carries the robot, that is the robot tipped. Where its walk ends, for it
        // to slow in time: the place it is sent, or -- following the plan's own walk -- where the
        // plan's walk next stops or turns back.
        double stop_at = w.walk_to;
        if (plan_walk && !ramp_walk && to == plan_to) {
          const double way = w.walk_to >= w.cmd_x ? 1.0 : -1.0;
          double at = s_ + ahead_cm;
          for (int k = 0; k < 64; ++k) {
            at += max(0.5, plan_.sample_cm);
            const double x = walk_plan_at(side, at);
            if ((x - stop_at) * way <= 1e-3) {
              break;
            }
            stop_at = x;
          }
        }
        shaped_step(w.cmd_x, w.cmd_vx, w.walk_to_was_set ? w.walk_to_was : w.cmd_x, w.walk_to, step,
                    walk_accel, dt, &stop_at);
        w.walk_to_was = w.walk_to;
        w.walk_to_was_set = walked = true;
      } else if (w.cmd_vx != 0.0) {
        // Held while it walks: brought to rest as its hips can (at once without the bound).
        shaped_step(w.cmd_x, w.cmd_vx, w.cmd_x, w.cmd_x, 0.0, walk_accel, dt);
        w.walk_to_was_set = false;
        walked = true;
      }
    }
    if (!walked) {
      // (Held, or not a centre leg: its walk begins again from rest.)
      w.cmd_vx = 0.0;
      w.walk_to_was_set = false;
    }
    if (!level_in_begun_) {
      // The drive stance: hold.
      w.target_z = w.cmd_z;
      w.target_rise_cm = 0.0;
      continue;
    }
    const bool stage1 = !lowered_down_ && !w.lower;
    // A corner set down in the first stage takes its load where it touched down -- the rest of its
    // preload pressed in from there, then held, as every other leg holds the stance -- not in the
    // plan's level pose, which would have it reach for a chassis that is not there yet.
    const bool stage1_corner = !lowered_down_ && w.lower;
    const double pressed = min(m_->preload(i), kPlantProbeCm);
    double target = w.cmd_z;
    double rise = 0.0;
    switch (w.state) {
    case WheelState::PLANTED:
      if (stage1_corner) {
        target = w.touch_z - (m_->preload(i) - pressed);
      } else if (!stage1) {
        target = support_target(i, measure, ahead, ahead_cm, m_->preload(i), bias_under(i, bias)) +
                 w.attitude_dz + w.preload_tilt_dz;
        if (ramp < 1.0) {
          target = ramped_target(i, w.stance_z, target, ramp, ahead);
        }
      }
      break;
    case WheelState::LOADING:
      if (stage1_corner) {
        target = w.touch_z - (m_->preload(i) - pressed) * clamp(w.loading / kLoadSeconds, 0.0, 1.0);
      } else if (!stage1) {
        // Pressing its preload in over the load time.
        const double probe = min(m_->preload(i), kPlantProbeCm);
        const double press = lerp(probe, m_->preload(i), clamp(w.loading / kLoadSeconds, 0.0, 1.0));
        target = support_target(i, measure, ahead, ahead_cm, press, bias_under(i, bias)) +
                 w.attitude_dz + w.preload_tilt_dz;
        if (ramp < 1.0) {
          target = ramped_target(i, w.stance_z, target, ramp, ahead);
        }
      }
      break;
    case WheelState::PLANTING:
      w.waits_on_edge = false;
      target = planting_target(i, measure, ahead_cm, bias_under(i, bias),
                               min(m_->preload(i), kPlantProbeCm), &w.waits_on_edge);
      break;
    default: // Lifting, Clear, Held up
      if (w.stance_up) {
        // Up in the finish stance: its height there.
        target = in_.finish.lift_z[i];
      } else if (!stage1) {
        rise = chassis_rise_to_window(i);
        // (One the robot stands and waits for is to be clear of all of its window, however late in
        // it: not on its way down to its landing yet.)
        const double z = w.stood_inside ? w.z_top + swing_raise_
                                        : kept_world_z(i, measure, swing_world_z(i, measure, v));
        target = swing_target(i, measure, ahead, z, rise);
      }
      break;
    }
    const double x = centre ? w.cmd_x : l.xz.x();
    const double wanted = target;
    target = clamp_to_reach(i, x, target);
    w.reach_deficit_cm = max(0.0, target - wanted);
    w.reach_clamped = w.reach_deficit_cm > 0.05;
    const double target_was = w.target_z;
    w.target_z = target;
    w.target_rise_cm = rise;
    // A wheel being set down slows over its last few centimetres (its target is Pressed under the
    // ground it meets); an eased lift rises at its planned speed, faster only where it would
    // otherwise be late.
    double speed = leg_speed;
    if (w.state == WheelState::PLANTING) {
      speed = min(leg_speed, touchdown_speed_cap(w.cmd_z - (target + pressed), t));
    } else if (w.state == WheelState::LIFTING) {
      speed = eased_lift_speed(i, target);
    } else if (w.state == WheelState::LOADING && t.touchdown_speed > 0.0f && dt > 1e-6) {
      speed = min(leg_speed, t.touchdown_speed + abs(target - target_was) / dt);
    }
    double aim = target;
    if (w.state == WheelState::PLANTING && t.touchdown_speed > 0.0f &&
        t.touchdown_speed < leg_speed) {
      // The last of the way down only once the leg is about there, or it meets the ground at speed: a
      // leg slower than its lag model is waited for while it comes. Not one that hangs a little over
      // where it is sent and comes no nearer, long after it should be there; and once on its way down
      // it goes on down.
      const double ground = target + pressed;
      const double about = touchdown_band_cm() + t.touchdown_speed * t.servo_lag_seconds;
      const bool due = l.lag_z - ground <= about;
      w.near_due += due ? dt : 0.0;
      w.near = w.near || l.xz.y() - ground <= about || w.near_due > kLegNearSeconds;
      if (!w.near) {
        aim = max(target, ground + touchdown_band_cm());
      }
    }
    track_trapezoid(w.cmd_z, w.cmd_vz, aim, speed, leg_accel, dt);
    w.cmd_z = clamp_to_reach(i, x, w.cmd_z);
    if (is_support(i) && abs(w.cmd_z - target) > kExecCaughtUpCm) {
      caught_up = false;
    }
  }
  for (int i = 0; i < n; ++i) {
    out.leg_z[i] = wheels_[i].cmd_z;
    out.leg_x[i] = wheels_[i].cmd_x;
  }
  update_load_caps(measure, out, dt);
  // The seat: toward the plan's pivot fore/aft a little ahead of here -- it shifts slower than the
  // legs lift, so it is sent for where a coming pose wants it early enough to be there -- at the
  // seat's shift speed. Until a wheel stands planted on the far side the lead sends it no further
  // forward than the plan has it here: the plan holds the mass aft, over the wheels behind, while
  // the fronts go over, and it moves forward once they stand across, not as the plan's crossing
  // pose is neared.
  if (in_.model.seat.shifts() && seat_cmd_) {
    const ModelSeat &seat = in_.model.seat;
    const double seat_here = here.seat_x;
    double want = seat_here;
    if (finish_in_place_) {
      // Finishing in place: where the plan ends it (Here, the finish's pose),
      // from where it is -- no lead: the robot no longer travels.
      want = seat_here;
    } else if (plan_.seat_planned) {
      // A planned seat is one it can follow, the plan verified with it
      // there: followed a servo lag ahead, and past the plan's last
      // sample on to where it goes once the crossing is over.
      // (With the centre hand-off, up or down a curb, a forward move looked further ahead once
      // a wheel stands across: climb_seat_lead_seconds.)
      bool across = false;
      for (const ExecWheel &wh : wheels_) {
        across |=
            wh.plane == 1 && (wh.state == WheelState::PLANTED || wh.state == WheelState::LOADING);
      }
      const double lead =
          across && centre_hand_off_on(m_->is_climb(), in_.model) ? climb_seat_lead_seconds() : 0.0;
      double seat_ahead = s_ + max(0.0, measure.speed_cm_s) * t.servo_lag_seconds;
      want = seat_ahead >= plan_.samples.back().s ? plan_.seat_end_x : between(seat_ahead).seat_x;
      if (lead > 0.0) {
        // The most forward the plan has it over that much more travel, not only at its end: a seat
        // whose plan peaks at a rear corner's lift and comes back after it (the centre wheels held
        // on the ground) is led there too, not sent for its way back.
        // (Standing, or setting off, as far as at the plan's speed: Curb.SeatWaitsForward. Not on the
        // way back, whose forward is the robot's rear: sent on over the curb after all, it would
        // have to come all the way from there.)
        const bool waits = setting_seat_waits_forward.get() != 0 && !going_back_ &&
                           (operator_paused_ || setting_off_);
        const double speed = max(static_cast<double>(measure.speed_cm_s), waits ? here.v : 0.0);
        const double span = max(0.0, speed) * lead;
        const int steps = clamp(ceil_to_int(span / max(0.1, plan_.sample_cm)), 1, 64);
        for (int j = 1; j <= steps; ++j) {
          const double at = seat_ahead + span * j / steps;
          want = max(want, at >= plan_.samples.back().s ? plan_.seat_end_x : between(at).seat_x);
        }
      }
    } else {
      const double lead =
          min(40.0, max(0.0, measure.speed_cm_s) * (seat.x_range.y() - seat.x_range.x()) /
                        max(1.0, seat.shift_speed_cm_s));
      want = between(s_ + lead).seat_x;
      // The lead is for the forward move, so the lifts over the far contacts begin with the mass
      // there; the move back aft at the end needs none, and taken early it brings the mass back
      // while the last axle is still up. So the lead applies forward only.
      if (want < seat_here) {
        want = seat_here;
      }
      bool across = false;
      for (const ExecWheel &w : wheels_) {
        across |=
            w.plane == 1 && (w.state == WheelState::PLANTED || w.state == WheelState::LOADING);
      }
      if (!across) {
        want = min(want, seat_here);
      }
    }
    // Every wheel across, into the stance the crossing finishes in: the
    // stance's own seat (its pivot where the hand-back leaves it).
    if (phase_ == ExecPhase::SETTLE && in_.finish.valid && in_.finish.has_seat_x) {
      want = in_.finish.seat_x;
    }
    // Still on its way to the plan's height (ExecMeasure::seat_to_height): it stays where it is
    // fore and aft, its margins not yet the plan's (the shift's own hold below reads the plan's
    // height).
    if (measure.seat_to_height) {
      want = seat_cmd_x_;
    }
    want = clamp(want, seat.x_range.x(), seat.x_range.y());
    // A lift blocked on the margin the robot would stand with (Curb.SeatServesBlockedLift): the
    // seat goes for where that margin is the lift's, the nearest such place on the side that raises
    // it, and no further the other way than it is. The plan's seat here is for the plan's support
    // set, which has the wheel up by now.
    {
      std::uint32_t Short = 0;
      for (const ExecWheel &wh : wheels_) {
        Short |= wh.blocked && wh.state == WheelState::PLANTED ? wh.blocked_margin_set : 0u;
      }
      bool serve = false;
      double serve_want = want;
      const double floor = t.min_live_stability_margin_cm +
                           (setting_lift_margin_guard.get() != 0 ? kMarginReleaseCm : 0.0) +
                           kSeatHoldMarginCm;
      // Where it comes to rest from the rate it has, eased (shift_accel_cm_s2) where it has an
      // easing: a seat that stays is not stopped in one tick, half the robot's mass with it.
      const auto rest_at = [&]() {
        return seat_rest_at(seat_cmd_x_, seat_cmd_rate_, seat.shift_accel_cm_s2, dt);
      };
      if (Short != 0 && setting_seat_serves_blocked_lift.get() != 0 && plan_.seat_planned &&
          !finish_in_place_ && phase_ != ExecPhase::SETTLE) {
        const double now = seat_margin_without(measure, Short, 0.0);
        if (now < floor) {
          const double move = seat_serve_move(seat_cmd_x_, seat.x_range, floor, now, [&](double d) {
            return seat_margin_without(measure, Short, d);
          });
          if (move != 0.0) {
            serve = true;
            serve_want = seat_cmd_x_ + move;
            serve_want = move > 0.0 ? max(want, serve_want) : min(want, serve_want);
          }
          if (!serve) {
            // Nowhere better: it stays, rather than follow the plan away.
            serve = true;
            serve_want = rest_at();
          }
        } else if (seat_margin_without(measure, Short, want - seat_cmd_x_) < floor) {
          // At the margin the seat goes on at, and the plan's seat would
          // take it back under it: it stays.
          serve = true;
          serve_want = rest_at();
        }
      }
      if (serve != seat_serving_) {
        seat_serving_ = serve;
        log(serve
                ? text(
                      "seat sent to %+.1f cm (the plan's %+.1f) for a blocked lift: with it up the "
                      "robot would stand %.2f cm inside its wheels (%.2f for the seat to go on)",
                      serve_want, want, seat_margin_without(measure, Short, 0.0), floor)
                : text("seat back on its plan at %+.1f cm (toward %+.1f)", seat_cmd_x_, want));
      }
      if (serve) {
        want = clamp(serve_want, seat.x_range.x(), seat.x_range.y());
      }
    }
    // And only where the wheels now carrying the robot keep it inside the live margin with the seat
    // there: the plan's seat is for the plan's support set, and a wheel still being set down (the
    // level-in's rears, a landing) carries nothing yet. The seat waits for it, and moves on where
    // moving makes the margin no worse. Aft, with the drive making up the rider's speed: no faster
    // than it can.
    const double shift_rate = want < seat_cmd_x_ && seat.aft_speed_up_cm_s > 0.0
                                  ? min(seat.shift_speed_cm_s, seat.aft_speed_up_cm_s)
                                  : seat.shift_speed_cm_s;
    double next = step_towards(seat_cmd_x_, want, shift_rate * dt);
    // Eased (shift_accel_cm_s2): its speed changed no faster than that, and slowed in time to stop
    // at Want, so that the drive taking it up or giving it back keeps pace.
    if (seat.shift_accel_cm_s2 > 0.0 && dt > 0.0) {
      const double togo = want - seat_cmd_x_;
      const double goal =
          sign(togo) * min(shift_rate, sqrt(2.0 * seat.shift_accel_cm_s2 * abs(togo)));
      const double rate = step_towards(seat_cmd_rate_, goal, seat.shift_accel_cm_s2 * dt);
      next = rate * togo >= 0.0 && abs(rate * dt) >= abs(togo) ? want : seat_cmd_x_ + rate * dt;
    }
    bool hold = false;
    if (!nearly_equal(next, seat_cmd_x_, 1e-9)) {
      const double margin_next = seat_margin(measure, next);
      hold = margin_next < t.min_live_stability_margin_cm + kSeatHoldMarginCm &&
             margin_next < seat_margin(measure, seat_cmd_x_) - 1e-6;
    }
    if (hold != seat_held_) {
      seat_held_ = hold;
      log(hold ? text("seat held at %+.1f cm: sent toward %+.1f, the wheels carrying the robot "
                      "would leave it %.2f cm inside them (MinLiveStabilityMarginCm %.1f)",
                      seat_cmd_x_, want, seat_margin(measure, next), t.min_live_stability_margin_cm)
               : text("seat released at %+.1f cm toward %+.1f", seat_cmd_x_, want));
    }
    const double seat_was = seat_cmd_x_;
    if (!hold) {
      seat_cmd_x_ = next;
    }
    seat_cmd_rate_ = dt > 0.0 ? (seat_cmd_x_ - seat_was) / dt : 0.0;
    const double plan_here = here.seat_x;
    if (abs(plan_here - seat_plan_logged_) >= 2.0) {
      seat_plan_logged_ = plan_here;
      log(text("seat: the plan has it at %+.1f cm here (%+.1f wanted), sent %+.1f, measured %+.1f",
               plan_here, want, seat_cmd_x_, measure.seat.valid ? measure.seat.pivot.x() : 0.0));
    }
  }
  out.seat_x = seat_cmd_x_;

  // The level-in is done once the ramp is complete and the support legs are on the terrain, and the
  // attitude loop (on from there) has the base within kLevelInToleranceDeg of the plan's.
  if (level_in_begun_ && !level.levelled && lowered_down_ && ramp_done && caught_up) {
    if (!level.attitude_active) {
      level.attitude_active = true;
      log(text("levelling in: legs on the terrain, pitch %+.2f, roll %+.2f deg; the attitude loop "
               "takes the rest",
               level.filtered_attitude_deg.x(), level.filtered_attitude_deg.y()));
    }
    const Vec2d err = level.filtered_attitude_deg - planned_attitude_;
    if (abs(err.x()) <= kLevelInToleranceDeg && abs(err.y()) <= kLevelInToleranceDeg) {
      level.levelled = true;
      b_offset_ = measure.origin_z - b_cmd_lag_;
      b_offset_until_ = elapsed_ + kOffsetSettleSeconds;
      // How long it took against what the plan gave it (late by more than
      // kLateActionSeconds: counted).
      const double took = level_in_from_ >= 0.0 ? elapsed_ - level_in_from_ : 0.0;
      const double planned =
          max(plan_.level_in_seconds, level_ramp_from_ >= 0.0 && level_in_from_ >= 0.0
                                          ? level_ramp_from_ - level_in_from_ + ramp_span_ +
                                                t.servo_lag_seconds + kLevelInSpareSeconds
                                          : 0.0);
      const bool late = took > planned + kLateActionSeconds;
      counts_.late_actions += late ? 1 : 0;
      log(text("level: pitch %+.2f, roll %+.2f deg (planned %+.2f / %+.2f); the chassis %+.2f cm "
               "off its command; in %.2f s (planned %.2f%s)",
               level.filtered_attitude_deg.x(), level.filtered_attitude_deg.y(),
               planned_attitude_.x(), planned_attitude_.y(), b_offset_, took, planned,
               late ? ", late" : ""));
    }
  }

  // The steady offset follows the chassis for kOffsetSettleSeconds after the level-in (a level-in
  // that read level while the chassis was still on its way up left an offset that then read as the
  // chassis off its command by that much the other way).
  if (level.levelled && elapsed_ < b_offset_until_) {
    b_offset_ = measure.origin_z - b_cmd_lag_;
  } else if (level.levelled) {
    // And it follows, slowly, while the command is steady and no wheel is being set down (a landing
    // shifts the load): the legs' sag under load changes with the chassis height and with which
    // wheels carry, and a lift permit is for what the chassis does against its command now, not for
    // how the stance settled at the level-in.
    bool landing = false;
    for (const ExecWheel &w : wheels_) {
      landing |= w.state == WheelState::PLANTING || w.state == WheelState::LOADING;
    }
    if (!landing && abs(b_cmd_lag_ - b_cmd_lag_prev_) < 0.05) {
      b_offset_ +=
          (measure.origin_z - b_cmd_lag_ - b_offset_) * min(1.0, dt / kOffsetFollowSeconds);
    }
  }
  b_cmd_lag_prev_ = b_cmd_lag_;
  // The centre wheels' fore/aft against the plan, every CentreLogCm of
  // travel (for the run traces).
  const double centre_log_every = setting_centre_log_cm.get();
  if (centre_log_every <= 0.0 || s_ - centre_logged_s_ >= centre_log_every) {
    centre_logged_s_ = s_;
    std::string line = "centres:";
    for (int side = 0; side < 2; ++side) {
      const int leg = centre_[side];
      if (leg != kNone && has(wheels_, leg)) {
        line += text(" %s plan %+.1f sent %+.1f measured %+.1f;", in_.legs[leg].name, here.x[side],
                     wheels_[leg].cmd_x, measure.legs[leg].xz.x());
        // (Every tick, the diagnostic's: the target before the walk's caps, too.)
        if (centre_log_every <= 0.0) {
          line += text(" to %+.2f plan2 %+.2f meas2 %+.2f;", wheels_[leg].walk_to, here.x[side],
                       measure.legs[leg].xz.x());
        }
      }
    }
    log(line);
  }

  // Phases.
  bool all_far = true;
  for (int i = 0; i < n; ++i) {
    all_far = all_far && (wheels_[i].state == WheelState::PLANTED || wheels_[i].stance_up) &&
              wheels_[i].plane == 1;
  }
  if (all_far && phase_ != ExecPhase::SETTLE && phase_ != ExecPhase::DONE) {
    phase_ = ExecPhase::SETTLE;
    log("every wheel on the far side: settling");
  }
  // Into the drive stance the crossing finishes in (PlannerInput::finish): every wheel across, the
  // wheels the stance has off the ground go up as soon as the robot stands inside the others -- the
  // seat's return aft and the centre wheels' walk to the stance's fore/aft making it so, if it is
  // not already -- while the robot rolls on.
  if (phase_ == ExecPhase::SETTLE) {
    step_stance_lift(measure, dt);
  } else if (!all_far && level.levelled && phase_ == ExecPhase::PREPARE) {
    phase_ = ExecPhase::CROSS;
  }

  // A planned stop: braked onto it, resting there while the centre wheels and
  // the chassis re-pose, then on.
  double stop_cap = std::numeric_limits<double>::max();
  if (has(plan_.samples, next_stop_)) {
    const double s_stop = plan_.samples[next_stop_].s;
    if (dwelling_) {
      dwell_for_ += dt;
      const ScheduleSample &to = plan_.samples[min(next_stop_ + 1, count(plan_.samples) - 1)];
      bool there = abs(b_cmd_ - to.b) < 0.05;
      for (int side = 0; side < 2 && there; ++side) {
        const int c = centre_[side];
        there = c == kNone || (abs(wheels_[c].cmd_x - to.x[side]) < 0.05 &&
                               abs(measure.legs[c].xz.x() - to.x[side]) < t.settle_tolerance);
      }
      stop_cap = 0.0;
      if (there || dwell_for_ > 10.0) {
        log(text("planned stop over after %.2f s%s", dwell_for_,
                 there ? "" : " (the re-pose did not settle)"));
        dwelling_ = false;
        s_resume_ = max(s_resume_, s_stop);
        const int was = next_stop_;
        next_stop_ = kNone;
        for (int k = was + 1; k < count(plan_.samples); ++k) {
          if (plan_.samples[k].stop && plan_.samples[k].s > s_stop) {
            next_stop_ = k;
            break;
          }
        }
        stop_cap = std::numeric_limits<double>::max();
      }
    } else {
      stop_cap = braking_speed(lag_braking_distance(static_cast<float>(s_stop - s_),
                                                    static_cast<float>(v_hat_), kDriveLagSeconds),
                               t.deceleration);
      // Not with the rider's stick let go: the re-pose waits for it. Nor
      // finishing in place, which makes its own.
      if (s_ >= s_stop - 1.0 && v_hat_ < kHoldSpeedCmS && !operator_paused_ && !finish_in_place_) {
        // (How far the centre wheels' commands stand from the pose the plan stops in: the re-pose
        // is made at rest, from here on.)
        double before = 0.0;
        for (int side = 0; side < 2; ++side) {
          if (centre_[side] != kNone) {
            before =
                max(before, abs(wheels_[centre_[side]].cmd_x - plan_.samples[next_stop_].x[side]));
          }
        }
        counts_.repose_before_stop_cm = max(counts_.repose_before_stop_cm, before);
        dwelling_ = true;
        dwell_for_ = 0.0;
        ++counts_.planned_stops;
        log(text("planned stop at %.1f cm: re-posing (%.2f s planned; the centre wheels' commands "
                 "%.2f cm from the pose it stops in)",
                 s_stop, plan_.samples[next_stop_].dwell_seconds, before));
      }
    }
  }

  // The speed.
  double v_target = std::numeric_limits<double>::max();
  ExecTerm by = ExecTerm::PLAN;
  {
    // The plan's, a little ahead: its least over the next stretch -- read from the plan's origin on
    // when the robot stands behind it (it rolled back after the plan was made): the speed the plan
    // rises from rest at there, so that the robot drives up to the plan rather than resting at its
    // first sample. Likewise after a planned stop, from the stop on. Short of a planned stop, no
    // nearer it than its last sample before it: braking onto the stop itself is the stop's cap
    // (lag-aware), which brings the robot to rest on it -- the stop's own sample, at rest, read a
    // little ahead, would leave it short of the stop, where it never begins to rest.
    const double from = max(s_, s_resume_);
    const double look = 1.0 + v * kSpeedAheadSeconds;
    double look_from = from + 1.0, look_to = from + look;
    if (has(plan_.samples, next_stop_) && !dwelling_) {
      const double before = plan_.samples[next_stop_].s - plan_.sample_cm;
      look_from = min(look_from, before);
      look_to = min(look_to, before);
    }
    for (double at = look_from; at <= look_to + 1e-6; at += plan_.sample_cm) {
      v_target = min(v_target, between(at).v);
    }
    v_target = min(v_target, between(look_to).v);
  }
  // The seat shifting aft takes its speed off the rider's; the drive makes it up
  // (ModelSeat::aft_speed_up_cm_s). Shifting forward it adds its speed; the drive gives it up where
  // the two together would pass the drive speed (ModelSeat::fore_slow_down_cm_s), down to the floor
  // (min_speed_fraction).
  if (in_.model.seat.aft_speed_up_cm_s > 0.0 && seat_cmd_ && seat_cmd_rate_ < 0.0 &&
      v_target < std::numeric_limits<double>::max()) {
    v_target += min(-seat_cmd_rate_, in_.model.seat.aft_speed_up_cm_s);
  }
  if (in_.model.seat.fore_slow_down_cm_s > 0.0 && seat_cmd_ && seat_cmd_rate_ > 0.0) {
    const double floor = clamp(static_cast<double>(t.min_speed_fraction), 0.0, 1.0) * t.drive_speed;
    v_target =
        min(v_target,
            max(floor, t.drive_speed - min(seat_cmd_rate_, in_.model.seat.fore_slow_down_cm_s)));
  }
  diag_ = ExecDiag();
  diag_.plan = v_target;
  auto limit = [&v_target, &by](double cap, ExecTerm term) {
    if (cap < v_target) {
      v_target = cap;
      by = term;
    }
  };
  int deadline_leg = kNone;
  const double deadline = deadline_cap(measure, deadline_leg);
  limit(deadline, ExecTerm::DEADLINE);
  diag_.deadline = deadline;
  diag_.deadline_leg = deadline_leg;
  diag_.late_level = std::numeric_limits<double>::max();
  diag_.track = std::numeric_limits<double>::max();
  // A level-in that is late: no nearer than where it must be done by, and no
  // sooner than it can be.
  if (!level.levelled) { // On time for the line the plan has it done by (30 cm short of the first
    // window); braked, allowing for the chassis' lag, short of where the
    // first lift begins (no lift begins before the base is level).
    double first_lift = std::numeric_limits<double>::max();
    // (And the first landing of a wheel carried up from the drive stance: set down before the
    // level-in is done, it would be lowered from the stance's height.)
    double first_need = std::numeric_limits<double>::max();
    for (const WheelPlan &p : plan_.wheels) {
      first_lift = p.held_from_start ? first_lift : min(first_lift, p.s_lift_start);
      // (Short of where its set-down begins: SLand less its 1 cm and the
      // half tick it may begin early.)
      first_need = min(first_need,
                       p.held_from_start ? p.s_land - 1.0 - 0.5 * kMaxTickLeadCm : p.s_lift_start);
    }
    double room = plan_.level_in_latest_s - kLevelCapMarginCm - s_;
    if (room <= 0.0 && first_need < std::numeric_limits<double>::max()) {
      // Past that line (the crossing asked for nearer the curb than it allows, on the move): on
      // time for the first thing that needs the base level -- not a target of no speed until it is,
      // which brought the robot to rest in the level-in.
      room = min(first_need, plan_.samples.back().s) - kLevelInStopShortCm - s_;
    }
    // (Braked short of what needs the base level first: a lift, or a wheel
    // carried up from the drive stance landing.)
    const double stop_room = lag_braking_distance(
        static_cast<float>(min(first_need, plan_.samples.back().s) - kLevelInStopShortCm - s_),
        static_cast<float>(v_hat_), kDriveLagSeconds);
    double left = plan_.level_in_seconds;
    if (level_in_begun_) {
      left = ramp_left + t.servo_lag_seconds;
      for (int i = 0; i < n; ++i) {
        if (is_support(i) || wheels_[i].lower) {
          left = max(left, static_cast<double>(leg_move_seconds(
                               static_cast<float>(wheels_[i].target_z - wheels_[i].cmd_z),
                               static_cast<float>(leg_speed),
                               static_cast<float>(measure.legs[i].xz.y() - wheels_[i].cmd_z),
                               t.servo_lag_seconds, 0.5f * t.settle_tolerance)));
        }
      }
    }
    const double gate = level_in_begun_ ? 0.0 : max(0.0, plan_.level_in_from_s - s_);
    const double on_time =
        room <= 0.0 ? 0.0
                    : max(0.0, room - gate) / max(left, static_cast<double>(kMinDeadlineSeconds));
    diag_.late_level = min(
        on_time, static_cast<double>(braking_speed(static_cast<float>(stop_room), t.deceleration)));
    limit(diag_.late_level, ExecTerm::LEVEL_IN);
    if (plan_.level_in_at_rest) {
      v_target = 0.0;
      by = ExecTerm::LEVEL_IN;
    } else if (plan_.hold_speed_through_level_in) {
      v_target = v_cmd_;
      by = ExecTerm::LEVEL_IN;
    }
  }
  // The plan's speed where the robot is (no nearer its origin than its first
  // sample past it).
  const double plan_here_v = plan_speed_at(s_);
  // The centre wheels lagging the plan slow the robot, continuously. (Into the finish stance, every
  // wheel across, the plan's fore/aft no longer stands: lagging their own commands as they walk to
  // the stance's -- past the servo lag they follow them with, Curb.FinishWalkLagModel.)
  if (level_in_begun_ && lowered_down_) {
    const bool finish_walk =
        phase_ == ExecPhase::SETTLE && in_.finish.valid && in_.finish.has_centre_x;
    const bool lag_model = finish_walk && setting_finish_walk_lag_model.get() != 0;
    // (Walking along the level-in's ramp, Curb.LevelInWalkRamp: their ramped commands, past the
    // servo lag they follow them with -- the ramp itself is not a lag. So too short of where the
    // plan's level-in is done, walking to where the plan has them there: Curb.CentreSearchWalk.)
    const bool ramp_walk = level_in_walk_ramp_on() && level_ramp_from_ >= 0.0 &&
                           ((!ramp_done && !level.levelled) || to_level_end);
    double lag = 0.0;
    for (int side = 0; side < 2; ++side) {
      const int c = centre_[side];
      if (c != kNone) {
        const ExecLeg &l = measure.legs[c];
        // (A wheel walked ahead for its reach, Curb.LiftReachWalk, still in the air: against its
        // own command -- ahead of the plan's walk, not behind it.)
        const ExecWheel &cw = wheels_[c];
        const bool ahead_in_air =
            cw.reach_walked && (cw.state == WheelState::LIFTING || cw.state == WheelState::CLEAR);
        const double want = ramp_walk || ahead_in_air    ? (l.lag_x_known ? l.lag_x : cw.cmd_x)
                            : !finish_walk               ? here.x[side]
                            : lag_model && l.lag_x_known ? l.lag_x
                                                         : wheels_[c].cmd_x;
        lag = max(lag, abs(l.xz.x() - want));
      }
    }
    // With the centre hand-off (up or down a curb), the seat behind where the plan has it
    // moving forward slows the robot the same way (half as much per cm,
    // past kSeatLagFreeCm): it goes no further forward than a pose needs.
    if (phase_ != ExecPhase::SETTLE && plan_.seat_planned && in_.model.seat.shifts() &&
        centre_hand_off_on(m_->is_climb(), in_.model)) {
      const double seat_at = measure.seat.valid ? measure.seat.pivot.x() : seat_cmd_x_;
      lag = max(lag, 0.5 * max(0.0, here.seat_x - seat_at - kSeatLagFreeCm));
    }
    if (lag > kLagFreeCm) {
      diag_.track =
          plan_here_v * clamp(1.0 - (lag - kLagFreeCm) / kLagSlowCm, kLagSlowFraction, 1.0);
      limit(diag_.track, ExecTerm::TRACK);
    }
  }
  limit(stop_cap, ExecTerm::PLANNED_STOP);
  // A far side seen to end: no wheel comes nearer its end than kFarEndCm. Slowed for it from when the
  // first is across, but not short of where the last takes its load; and once they all have, however
  // long the rest takes (the seat home, the legs into the stance it finishes in), where the plan's
  // own end is too far it finishes where it can stop, as where the rider lets go.
  if (const Terrain &ground = m_->get_terrain();
      ground.far_depth_observed && phase_ != ExecPhase::DONE &&
      any_of(wheels_, [](const ExecWheel &w) { return w.plane == 1; })) {
    double room = std::numeric_limits<double>::max();
    double last_loaded = 0.0;
    for (int i = 0; i < count(wheels_); ++i) {
      room = min(room, ground.far_depth_cm - kFarEndCm - m_->radius(i) - wheels_[i].past_edge_cm);
      last_loaded = max(last_loaded, plan_.wheels[i].s_loaded);
    }
    room = max(0.0, room / cos);
    // (Turning with the rider's stick, it turns on until it is all but there.)
    const bool ends_short = phase_ == ExecPhase::SETTLE && room < s_end_ - s_;
    if (ends_short && !finish_in_place_ && (!steering_ || room <= kFarEndTurnCm)) {
      // (And no further turn: its corners would swing out over the end.)
      at_far_end_ =
          finish_in_place(text("the far side ends %.0f cm past the edge", ground.far_depth_cm));
    }
    if (!finish_in_place_ && !(ends_short && steering_)) {
      room = max(room, (phase_ == ExecPhase::SETTLE ? s_end_ : last_loaded) + 0.5 - s_);
    }
    limit(braking_speed(lag_braking_distance(static_cast<float>(min(room, 1.0e4)),
                                             static_cast<float>(v_hat_), kDriveLagSeconds),
                        t.deceleration),
          ExecTerm::PLANNED_STOP);
  }
  limit(external_cap_, ExecTerm::EXTERNAL);
  // The rider's stick: held part way, that share of the plan's speed; not held forward -- or
  // finishing in place, which the stick let go into -- a stop, braked at Deceleration (below).
  if (operator_paused_ || finish_in_place_) {
    limit(0.0, ExecTerm::OPERATOR);
  } else if (operator_scale_ < 1.0 && diag_.plan < std::numeric_limits<double>::max()) {
    limit(max(0.0, operator_scale_) * diag_.plan, ExecTerm::OPERATOR);
  }
  // The runtime checks' caps: the base off its planned attitude, half the plan's speed; the
  // measured margin under the floor, or a clear wheel's rim at the terrain, a stop (braked, for the
  // margin, at half Deceleration: braking shifts the robot's weight forward).
  if (attitude_watch_.slow) {
    limit(kAttitudeSlowShare * plan_here_v, ExecTerm::ATTITUDE);
    ++counts_.attitude_slow_ticks;
  }
  if (margin_watch_.hold) {
    limit(0.0, ExecTerm::MARGIN);
  }
  if (swing_stop_) {
    limit(0.0, ExecTerm::SWING);
  }
  // Sent the other way with a wheel standing in the window it now has, or by it (it had just landed
  // past it): the robot waits for that one to be up -- or clear of its window, as a corner's leg
  // swings it, and then it is a lift like any other.
  for (int i = 0; i < n; ++i) {
    ExecWheel &w = wheels_[i];
    w.stood_inside = w.stood_inside && w.plane == 0 &&
                     (w.state == WheelState::PLANTED || w.state == WheelState::LIFTING) &&
                     w.past_edge_cm > plan_.wheels[i].d_up - kByWindowCm;
    // And one in the air where the plan has it down is set down first, as soon as it is past its
    // window: the plan's next poses, the seat's and the centre wheels', have the robot stand on it.
    const bool comes_down = w.state == WheelState::PLANTING || w.state == WheelState::LOADING;
    w.down_first = w.down_first && (comes_down || w.state == WheelState::CLEAR);
    // (Waiting on the edge, or on the chassis to come down with its leg at the end of its reach, it
    // is the robot's going on that it waits for.)
    if (w.stood_inside || (w.down_first && comes_down && !w.waits_on_edge && !w.reach_clamped)) {
      limit(0.0, ExecTerm::DEADLINE);
      diag_.deadline_leg = deadline_leg = i;
    }
  }
  // The hard braking caps: a limit on top of the ramp. Within kEmergencyOverCmS of one the command
  // is clamped to it; further over (a cap that has fallen fast: a stall, a wheel late), it brakes
  // at twice Deceleration down to it.
  int braking_leg = kNone;
  const double braking = braking_cap(measure, braking_leg);
  const double over = v_cmd_ - braking;
  // Down the braking cap's own curve (braking_decel) where it binds.
  const float decel = braking < v_target ? static_cast<float>(braking_decel(t)) : t.deceleration;
  // (The margin hold, and the base off its planned attitude -- Curb.AttitudeSlowGentle -- braked
  // gently: braking shifts the robot's weight forward.)
  const bool gentle_term = by == ExecTerm::MARGIN ||
                           (by == ExecTerm::ATTITUDE && setting_attitude_slow_gentle.get() != 0);
  const float decel_now =
      over > kEmergencyOverCmS
          ? 2.0f * decel
          : (gentle_term ? static_cast<float>(kMarginHoldDecelShare) * t.deceleration : decel);
  const double goal = max(0.0, min(v_target, braking));
  // From rest, or let go by the rider meanwhile, with a wheel across or on its way (not one carried
  // there from the drive stance): gently, until it has the speed it is to have.
  bool under_way = false;
  for (int i = 0; i < n; ++i) {
    const WheelState st = wheels_[i].state;
    under_way = under_way || wheels_[i].plane == 1 ||
                ((st == WheelState::LIFTING || st == WheelState::CLEAR) &&
                 !plan_.wheels[i].held_from_start);
  }
  setting_off_ =
      under_way && (operator_paused_ || v_cmd_ <= 1e-6 || (setting_off_ && v_cmd_ < goal));
  const double accel = (setting_off_ ? set_off_share() : 1.0) * t.acceleration;
  double accel_use = accel, decel_use = decel_now;
  // Closing on a speed the plan sets (not a braking cap, a deadline, a hold or
  // a stop), its rate tapering over the last speed_ease_seconds.
  const double ease = speed_ease_seconds();
  if (ease > 0.0 && (by == ExecTerm::PLAN || by == ExecTerm::TRACK) && goal <= braking &&
      over <= 0.0) {
    accel_use = clamp((goal - v_cmd_) / ease, kSpeedEaseMinShare * t.acceleration, accel);
    decel_use = clamp((v_cmd_ - goal) / ease, kSpeedEaseMinShare * decel_now,
                      static_cast<double>(decel_now));
  }
  v_cmd_ = ramp_speed(static_cast<float>(v_cmd_), static_cast<float>(goal),
                      static_cast<float>(accel_use), static_cast<float>(decel_use),
                      static_cast<float>(dt));
  if (v_cmd_ > braking && v_cmd_ - braking <= kEmergencyOverCmS) {
    v_cmd_ = braking;
  }
  if (over > 0.0) {
    ++counts_.braking_ticks;
  }
  v_cmd_ = max(0.0, v_cmd_);
  out.drive_speed = v_cmd_;
  step_steer(measure, dt);
  out.yaw_rate = yaw_cmd_;
  out.steering = steering_;
  // How long the command has been at rest (finishing in place, with no
  // speed measured: at rest once it has been for kUnmeasuredRestSeconds).
  cmd_still_seconds_ = v_cmd_ <= 1e-6 ? cmd_still_seconds_ + dt : 0.0;
  diag_.braking = braking;
  diag_.braking_leg = braking_leg;
  diag_.target = v_target;
  diag_.target_by = by;
  if (has(wheels_, deadline_leg) && by == ExecTerm::DEADLINE && deadline < diag_.plan - 0.05) {
    counts_.deadline_legs |= 1u << deadline_leg;
  }
  diag_.command = v_cmd_;
  diag_.leg_margin = leg_margin_;
  // What holds the robot under the plan's speed (or to a stop): the braking
  // cap where it binds, else the term that set the target.
  auto leg_named = [&](int l) {
    return has(wheels_, l)
               ? text("'%s' (%s%s%s)", in_.legs[l].name, wheel_state_name(wheels_[l].state),
                      wheels_[l].blocked ? ", " : "", wheels_[l].blocked_why)
               : std::string("?");
  };
  const bool braking_binds = braking <= min(v_target, v_cmd_ + 0.5);
  auto binding = [&]() {
    if (braking_binds) {
      return "the braking cap for " + leg_named(braking_leg);
    }
    if (by == ExecTerm::DEADLINE) {
      return "the deadline of " + leg_named(deadline_leg);
    }
    return std::string(exec_term_name(by));
  };
  // Under the plan's speed by more than 2 cm/s: what holds it there, logged when that changes (at
  // most every 0.25 s) -- crossing, and levelling in on the way.
  if ((phase_ == ExecPhase::CROSS || (phase_ == ExecPhase::PREPARE && plan_here_v > 0.0)) &&
      v_cmd_ < plan_here_v - 2.0 && elapsed_ - slow_at_ >= 0.25) {
    const std::string why =
        braking_binds || by != ExecTerm::PLAN ? binding() : std::string("the ramp");
    if (why != slow_by_) {
      slow_by_ = why;
      slow_at_ = elapsed_;
      log(text("under the plan's %.1f cm/s%s: held by %s (%.1f)", plan_here_v,
               phase_ == ExecPhase::PREPARE ? ", levelling in" : "", why, v_cmd_));
    }
  }
  diag_.chassis_off_cm = level.levelled ? measure.origin_z - b_cmd_lag_ - b_offset_ : 0.0;
  {
    const ScheduleSample *sm = plan_.sample_at(s_);
    diag_.plan_margin_cm = sm ? sm->margin : 0.0;
    diag_.plan_margin = sm && !sm->approach;
    diag_.live_margin_cm = live_margin_cm_;
    diag_.plan_x = Vec2d(here.x[0], here.x[1]);
    diag_.live_x = Vec2d(centre_[0] != kNone ? measure.legs[centre_[0]].xz.x() : 0.0,
                         centre_[1] != kNone ? measure.legs[centre_[1]].xz.x() : 0.0);
  }

  // A hold: the robot braked to a stop to wait -- the command down at the hold speed, and what
  // brought it there a wait the plan does not make: a hard braking cap, a wheel's deadline (a
  // blocked or late lift), the centre wheels lagging, the far side unconfirmed. Not the plan's own
  // speed (its rise from rest, its braking into a planned stop), a planned stop, or the level-in
  // the plan has it make. Over once no such wait holds the target or the braking caps under
  // kHoldSpeedCmS + 1.
  const bool wait_term = by == ExecTerm::DEADLINE || by == ExecTerm::TRACK ||
                         by == ExecTerm::EXTERNAL || by == ExecTerm::MARGIN ||
                         by == ExecTerm::SWING;
  auto waits = [&](double under) { return braking < under || (v_target < under && wait_term); };
  if (operator_paused_ || finish_in_place_) {
    // Paused by the rider, or finishing in place: whatever else would hold the robot waits with it,
    // and is no hold -- the robot is not waiting on the crossing (finishing in place, nothing left
    // of it needs travel).
    if (holding_) {
      holding_ = false;
      log(finish_in_place_ ? std::string("hold over: finishing in place")
                           : std::string("hold over: the rider's stick is not held forward"));
      // (A hold the robot settled under ends in Settle, not back in Cross.)
      phase_ = phase_ == ExecPhase::SETTLE
                   ? phase_
                   : (level.levelled ? ExecPhase::CROSS : ExecPhase::PREPARE);
    }
  } else if (!holding_ && v_cmd_ <= kHoldSpeedCmS && waits(kHoldSpeedCmS) && !dwelling_ &&
             level_in_begun_ && phase_ != ExecPhase::SETTLE) {
    holding_ = true;
    ++counts_.holds;
    log(text("hold: braked to wait for %s", binding()));
    phase_ = ExecPhase::HOLD;
  } else if (holding_ && !waits(kHoldSpeedCmS + 1.0)) {
    holding_ = false;
    log(text("hold over (now %s)", binding()));
    phase_ = phase_ == ExecPhase::SETTLE ? phase_
                                         : (level.levelled ? ExecPhase::CROSS : ExecPhase::PREPARE);
  }

  // The invariants, counted (never planned).
  {
    std::uint32_t air = 0;
    for (int i = 0; i < n; ++i) {
      air |= is_support(i) ? 0u : (1u << i);
      const WheelPlan &p = plan_.wheels[i];
      // Loaded: carrying, or lifting but stalled on the ground.
      const bool loaded = is_support(i) || is_lift_stalled_on_ground(i, measure);
      if (loaded && wheels_[i].plane == 0 && wheels_[i].past_edge_cm > p.d_up + 0.5 &&
          wheels_[i].past_edge_cm < p.d_down - 0.5) {
        ++counts_.window_ticks;
      }
    }
    if (is_forbidden_set(in_.model, air, in_.terrain.step_height_cm >= 0.0f)) {
      ++counts_.forbidden_ticks;
    }
  }

  // Finishing in place, the plan's end is reached where the robot stands once it has braked to rest
  // (the rider let go: the drive mode is handed a robot that has stopped, not one still rolling out
  // its braking) -- with no speed measured, once the command has been at rest for
  // kUnmeasuredRestSeconds -- with every wheel down on the far side (Settle), the base's attitude
  // command at the end and the centre wheels free to walk home; and then once the commands are
  // where it ends: the centre wheels home, the chassis' height and every support leg's within
  // settle_tolerance of where they are headed (the support legs' targets carry the attitude loop's
  // trim, and the chassis' its ceiling over a leg's reach, both from what is measured: never quite
  // still). The seat and the legs following their commands are Done's own checks, below, as at the
  // plan's end. Whatever of all that is still not there kFinishInPlaceWaitSeconds after the
  // commands could have got there (at their own rates from where they were when the robot came to
  // rest) is let go, logged, rather than holding a robot that has finished until the crossing's
  // timeout faults it.
  bool finish_pose_reached = false;
  bool finish_wait_over = false;
  bool finish_there = false;
  if (finish_in_place_) {
    const bool braked_to_rest =
        v_cmd_ <= 1e-6 && (measure.speed_valid ? abs(measure.speed_cm_s) < kStopSpeedCmS
                                               : cmd_still_seconds_ >= kUnmeasuredRestSeconds);
    const bool sent = braked_to_rest && phase_ == ExecPhase::SETTLE && !centres_held_ &&
                      nearly_zero((finish_attitude_ - finish_end_attitude), 1e-6);
    double centre_off = 0.0;
    for (int side = 0; side < 2; ++side) {
      const int c = centre_[side];
      centre_off = c == kNone ? centre_off
                              : max(centre_off, abs(wheels_[c].cmd_x - end_centre_x(here.x[side])));
    }
    if (!sent) {
      finish_sent_at_ = -1.0;
    } else if (finish_sent_at_ < 0.0) {
      // The moves left, each at its own rate, and kFinishInPlaceWaitSeconds
      // more.
      const ModelSeat &seat = in_.model.seat;
      double left = max(abs(b_cmd_ - base_to) / bh, centre_off / css);
      if (seat.shifts() && seat_cmd_) {
        const double seat_to =
            clamp(in_.finish.valid && in_.finish.has_seat_x ? in_.finish.seat_x : here.seat_x,
                  seat.x_range.x(), seat.x_range.y());
        const double seat_rate = seat_to < seat_cmd_x_ && seat.aft_speed_up_cm_s > 0.0
                                     ? min(seat.shift_speed_cm_s, seat.aft_speed_up_cm_s)
                                     : seat.shift_speed_cm_s;
        left = max(left, abs(seat_cmd_x_ - seat_to) / max(0.1, seat_rate));
      }
      finish_sent_at_ = elapsed_;
      finish_wait_for_ = left + kFinishInPlaceWaitSeconds;
    }
    finish_wait_over = finish_sent_at_ >= 0.0 && elapsed_ - finish_sent_at_ >= finish_wait_for_;
    finish_there = centre_off <= kExecCaughtUpCm && abs(b_cmd_ - base_to) <= t.settle_tolerance;
    for (int i = 0; i < n && finish_there; ++i) {
      finish_there =
          !is_support(i) || abs(wheels_[i].cmd_z - wheels_[i].target_z) <= t.settle_tolerance;
    }
    finish_pose_reached = sent && (finish_there || finish_wait_over);
  }
  // Done: past where the plan ends the crossing (or, finishing in place, at its end pose where the
  // robot stands), every wheel on the far side and every leg where it was sent.
  const char *const waiting = finish_in_place_ ? "waiting" : "rolling on";
  if (phase_ == ExecPhase::SETTLE &&
      (finish_in_place_ ? finish_pose_reached : s_ >= s_end_ && (!turned_ || is_clear_of_edge()))) {
    // A support leg pressed into its surface stops short of its command by
    // up to its preload.
    bool settled = true;
    for (int i = 0; i < n && settled; ++i) {
      settled = abs(measure.legs[i].xz.y() - wheels_[i].cmd_z) <=
                    t.settle_tolerance + (is_support(i) ? m_->preload(i) : 0.0) &&
                (!m_->is_centre(i) ||
                 abs(measure.legs[i].xz.x() - wheels_[i].cmd_x) <= t.settle_tolerance);
    }
    // Into the finish stance: the centre wheels sent to its fore/aft, and its
    // lifted wheels up.
    for (int side = 0; side < 2 && settled; ++side) {
      const int c = centre_[side];
      settled =
          c == kNone || abs(wheels_[c].cmd_x - end_centre_x(wheels_[c].cmd_x)) <= kExecCaughtUpCm;
    }
    settled = settled && stance_lifts_done();
    const bool legs_follow = settled;
    bool seat_away = false;
    // And the seat where the plan's end has it (back aft) -- the finish stance's, with one --,
    // measured there: handed back while it is still on its way, the drive mode's stance change (the
    // front corners up) and the seat's own move met and rocked the robot.
    if (settled && in_.model.seat.shifts()) {
      // (Finishing in place, Here is the finish's pose: the seat's end.)
      const double seat_end =
          in_.finish.valid && in_.finish.has_seat_x
              ? clamp(in_.finish.seat_x, in_.model.seat.x_range.x(), in_.model.seat.x_range.y())
              : (finish_in_place_ ? here.seat_x
                                  : (plan_.seat_planned ? plan_.seat_end_x : between(s_).seat_x));
      // (Where it measures further off than that however long it is given -- a linkage that sags under
      // its rider --, its command there and at rest is enough.)
      const bool seat_sent =
          abs(seat_cmd_x_ - seat_end) <= kSeatSettleCm && abs(seat_cmd_rate_) <= kSeatSettleCmS;
      const bool seat_measured_there =
          !measure.seat.valid || abs(measure.seat.pivot.x() - seat_end) <= kSeatSettleCm;
      seat_sent_for_ = seat_sent ? seat_sent_for_ + dt : 0.0;
      const bool seat_there =
          seat_sent && (seat_measured_there || seat_sent_for_ >= kFinishInPlaceWaitSeconds);
      if (seat_there && !seat_measured_there) {
        log(text(
            "the seat measures %+.1f cm, %.1f s after it was sent to %+.1f: not waited for any "
            "longer",
            measure.seat.pivot.x(), seat_sent_for_, seat_end));
      }
      if (!seat_there) {
        settled = false;
        seat_away = true;
        if (!logged_seat_wait_) {
          logged_seat_wait_ = true;
          log(text("settled but the seat is at %+.1f cm (sent %+.1f) on its way to %+.1f: %s until "
                   "it is there",
                   measure.seat.valid ? measure.seat.pivot.x() : seat_cmd_x_, seat_cmd_x_, seat_end,
                   waiting));
        }
      }
    }
    // And the base back at the plan's attitude (level by SEnd): the legs carry it round behind the
    // plan, most of all at the end of a tilted plan's easing out. Rolling on in Settle until it is,
    // for a while (finishing in place, waiting where it stands).
    if (settled_at_ < 0.0) {
      settled_at_ = elapsed_;
    }
    const PlanAt end = finish_in_place_ ? here : between(s_);
    const bool base_back = abs(measure.attitude_deg.x() - end.pitch) <= kDoneAttitudeToleranceDeg &&
                           abs(measure.attitude_deg.y() - end.roll) <= kDoneAttitudeToleranceDeg;
    if (settled && !base_back && elapsed_ - settled_at_ < kDoneAttitudeWaitSeconds) {
      settled = false;
      if (!logged_base_wait_) {
        logged_base_wait_ = true;
        log(text("settled, the base %+.2f / %+.2f deg off the plan's attitude: %s until it is "
                 "within %.2f",
                 measure.attitude_deg.x() - end.pitch, measure.attitude_deg.y() - end.roll, waiting,
                 kDoneAttitudeToleranceDeg));
      }
    }
    // Finishing in place, the wait over (above): done as it stands, saying
    // what was not there.
    // (But with the seat at rest: handed over on its way, it is stopped dead.)
    const bool seat_moves =
        in_.model.seat.shifts() && seat_cmd_ && abs(seat_cmd_rate_) > kSeatSettleCmS;
    if (!settled && finish_in_place_ && finish_wait_over && !seat_moves) {
      std::vector<std::string> Short;
      if (!finish_there) {
        Short.push_back(
            text("the chassis %+.2f cm off where it was headed, or a support leg's command off its "
                 "target, by more than SettleTolerance %.2f, or a centre wheel not home",
                 b_cmd_ - base_to, t.settle_tolerance));
      }
      if (!legs_follow) {
        Short.push_back("a leg not on its command");
      }
      if (seat_away) {
        Short.push_back(text("the seat at %+.1f cm (sent %+.1f) short of %+.1f",
                             measure.seat.valid ? measure.seat.pivot.x() : seat_cmd_x_, seat_cmd_x_,
                             here.seat_x));
      }
      if (count(Short) == 0) {
        Short.push_back(text("the base %+.2f / %+.2f deg off the end's attitude",
                             measure.attitude_deg.x() - end.pitch,
                             measure.attitude_deg.y() - end.roll));
      }
      log(text("finishing in place: %.1f s after the robot came to rest (%.1f s allowed), not all "
               "there -- %s: done as it stands",
               elapsed_ - finish_sent_at_, finish_wait_for_, join(Short, "; ")));
      settled = true;
    }
    if (settled) {
      phase_ = ExecPhase::DONE;
      log(logged_base_wait_
              ? text("done%s (the base %+.2f / %+.2f deg off the plan's attitude, %.2f s past the "
                     "end)",
                     finish_in_place_ ? " in place" : "", measure.attitude_deg.x() - end.pitch,
                     measure.attitude_deg.y() - end.roll, elapsed_ - settled_at_)
              : std::string(finish_in_place_ ? "done in place" : "done"));
    }
  }

  status_ = exec_phase_name(phase_);
  if (steering_ && phase_ != ExecPhase::DONE) {
    status_ += ", turning with the rider's stick";
  }
  if (operator_paused_) {
    status_ += ", paused: the rider's stick is not held forward";
  } else if (finish_in_place_ && phase_ != ExecPhase::DONE) {
    status_ +=
        ", finishing in place: the legs and the seat to the plan's end pose where the robot stands";
  }
  if (phase_ == ExecPhase::HOLD) {
    if (margin_watch_.hold) {
      status_ +=
          text(": the robot measured %.2f cm inside its wheels (MinLiveStabilityMarginCm %.1f)",
               live_margin_cm_, t.min_live_stability_margin_cm);
    } else if (swing_stop_ && has(wheels_, swing_leg)) {
      status_ += text(": '%s' (clear) %.2f cm over the terrain inside its window",
                      in_.legs[swing_leg].name, swing_gap);
    } else {
      for (int i = 0; i < n; ++i) {
        if (wheels_[i].blocked) {
          status_ += text(": '%s' %s", in_.legs[i].name, wheels_[i].blocked_why);
          break;
        }
      }
    }
  }
}

void Executor::tick_halted(const ExecMeasure &measure, LevelState &level, ExecCommand &out,
                           double dt, bool wheels_measured) {
  const int n = count(wheels_);
  const Tuning &t = in_.tuning;
  const double leg_speed = max(1.0, static_cast<double>(t.leg_speed));
  const double leg_accel = max(1.0, static_cast<double>(t.leg_acceleration));
  find_place(measure);
  v_hat_ = measure.speed_valid ? max(0.0, measure.speed_cm_s) : v_cmd_;
  const Vec2d bias = level.get_bias();
  if (!wheels_measured) {
    measure_wheels(measure, bias, dt);
  }
  phase_ = ExecPhase::HALTED;
  // (Halted, nothing walks: the walks' commands begin again from rest.)
  for (ExecWheel &w : wheels_) {
    w.cmd_vx = 0.0;
    w.walk_to_was_set = false;
  }
  if (!halt_set_up_) {
    // Once: where the legs go while the robot stops. Every leg keeps the target it had; a wheel
    // that found no ground goes back up clear; with plant_on_hold, every wheel off the ground over
    // a surface -- not inside its window -- is set down on it, where the robot then stands.
    halt_set_up_ = true;
    const PlanAt here = between(s_);
    for (int i = 0; i < n; ++i) {
      ExecWheel &w = wheels_[i];
      const ExecLeg &l = measure.legs[i];
      const double x = m_->is_centre(i) ? w.cmd_x : l.xz.x();
      // (Halting, every target is over the chassis as it stands.)
      w.target_rise_cm = 0.0;
      // A landing is set down just to touch; one held where it met the
      // ground presses no further.
      w.halt_press_cm = min(m_->preload(i), kPlantProbeCm);
      // (What the drive stance holds past the leg's reach, less its margin, is sent no further: its
      // command never got to its target, and the robot was never at rest.)
      w.target_z = clamp_to_reach(i, x, w.target_z);
      if (w.relift) {
        w.target_z = clamp_to_reach(i, x, swing_target(i, measure, here, w.z_top + swing_raise_));
        set_state(i, WheelState::CLEAR, "no ground where it was to land: lifted clear again");
      } else if (w.state == WheelState::LOADING) {
        // Down, taking its load: it presses its preload in from where its leg stands, no further --
        // its target was reckoned on the plane and its bias, and a surface higher than they have it
        // would have the leg jack the robot up on it.
        w.target_z = max(w.target_z, clamp_to_reach(i, x, l.xz.y() - m_->preload(i)));
      }
    }
    if (t.plant_on_hold) {
      std::uint32_t over = 0;
      for (int i = 0; i < n; ++i) {
        const ExecWheel &w = wheels_[i];
        const WheelPlan &p = plan_.wheels[i];
        const bool up = w.state == WheelState::LIFTING || w.state == WheelState::CLEAR ||
                        (w.state == WheelState::HELD && !w.lower);
        over |= up && !w.relift && (w.past_edge_cm < p.d_up || w.past_edge_cm > p.d_down) ? 1u << i
                                                                                          : 0u;
      }
      if (over != 0) {
        const double margin = margin_without(measure, 0, over);
        if (margin >= t.min_live_stability_margin_cm) {
          for (int i = 0; i < n; ++i) {
            if ((over >> i) & 1u) {
              ExecWheel &w = wheels_[i];
              w.plane = w.past_edge_cm > plan_.wheels[i].d_down ? 1 : 0;
              const double x = m_->is_centre(i) ? w.cmd_x : measure.legs[i].xz.x();
              w.target_z = clamp_to_reach(
                  i, x, planting_target(i, measure, 0.0, bias_under(i, bias), m_->preload(i)));
              // Set down to stand on: its whole preload in.
              w.halt_press_cm = m_->preload(i);
              set_state(i, WheelState::PLANTING,
                        text("set down on hold over the %s surface (the robot then %.2f cm inside "
                             "its wheels)",
                             w.plane == 1 ? "far" : "near", margin));
            }
          }
        } else {
          log(text("not set down on hold: with them down the robot would stand %.2f cm inside its "
                   "wheels (MinLiveStabilityMarginCm %.1f)",
                   margin, t.min_live_stability_margin_cm));
        }
      }
    }
  }
  for (int i = 0; i < n; ++i) {
    ExecWheel &w = wheels_[i];
    const ExecLeg &l = measure.legs[i];
    const double x = m_->is_centre(i) ? w.cmd_x : l.xz.x();
    // A wheel being set down keeps going to its target only until it meets the ground: on its
    // surface; its leg stopped above where the servo lag model has it, whatever the height (the
    // lip, something lying there) -- but not in the first two servo lags after it was turned back
    // down from a lift, while it still lags its model; or pressing the robot up (PressWatch; ticked
    // only on the halt's own ticks, not the one the main loop has already watched). Or its landing
    // faulted, which is where it met something. From there it is held halt_press_cm in: its target,
    // reckoned on the plane and its bias, may lie well under a surface higher than they have it,
    // and a leg sent on down to it would jack its corner of the robot up. Until then its target
    // follows the surface under it.
    if (w.state == WheelState::PLANTING && !w.relift && !w.halt_held) {
      const bool leg_stopped = w.meas_vz > -kStallSpeedCmS;
      const bool turning = elapsed_ - w.since < 2.0 * t.servo_lag_seconds;
      const bool stalled =
          !turning && leg_stopped && l.xz.y() - l.lag_z >= kStallCm && w.cmd_z < l.xz.y();
      const bool pressing = !wheels_measured && w.press.tick(l.wheel_world.z(), l.xz.y(), dt);
      if (w.land_fault || w.bottom_cm <= kTouchCm || stalled || pressing) {
        w.halt_held = true;
        w.halt_held_at_z = l.xz.y();
        w.cmd_z = w.target_z = clamp_to_reach(i, x, max(w.cmd_z, l.xz.y() - w.halt_press_cm));
        w.cmd_vz = 0.0;
        log(text("%-12s held where it met the ground (%s), its bottom %+.2f cm, %.1f cm in",
                 in_.legs[i].name,
                 w.land_fault              ? "its landing faulted"
                 : w.bottom_cm <= kTouchCm ? "on its surface"
                 : pressing                ? "pressing on the ground"
                                           : "its leg stopped",
                 w.bottom_cm, w.halt_press_cm));
      } else {
        // On its way down: to the surface under it as the chassis now stands (it may settle as it
        // brakes), halt_press_cm in -- as the landing's target follows it while crossing.
        w.target_z = clamp_to_reach(
            i, x, planting_target(i, measure, 0.0, bias_under(i, bias), w.halt_press_cm));
      }
    }
    const bool setting_down = w.state == WheelState::PLANTING && !w.halt_held;
    const double speed =
        setting_down
            ? min(leg_speed, touchdown_speed_cap(w.cmd_z - (w.target_z + w.halt_press_cm), t))
            : leg_speed;
    track_trapezoid(w.cmd_z, w.cmd_vz, w.target_z, speed, leg_accel, dt);
    w.cmd_z = clamp_to_reach(i, x, w.cmd_z);
    out.leg_z[i] = w.cmd_z;
    out.leg_x[i] = w.cmd_x;
  }
  update_load_caps(measure, out, dt);
  // The seat holds where it is -- eased to rest (shift_accel_cm_s2, where it has an easing) from
  // the rate its command had: stopped in one tick, a seat on the move was halted with the rider's
  // mass on it just as the base braked.
  if (seat_cmd_ && in_.model.seat.shifts() && in_.model.seat.shift_accel_cm_s2 > 0.0 && dt > 0.0) {
    const ModelSeat &seat = in_.model.seat;
    seat_cmd_rate_ = step_towards(seat_cmd_rate_, 0.0, seat.shift_accel_cm_s2 * dt);
    seat_cmd_x_ = clamp(seat_cmd_x_ + seat_cmd_rate_ * dt, seat.x_range.x(), seat.x_range.y());
  } else {
    seat_cmd_rate_ = 0.0;
  }
  out.seat_x = seat_cmd_
                   ? seat_cmd_x_
                   : (measure.seat.valid ? measure.seat.pivot.x() : in_.model.seat.zero_pivot.x());
  // Every leg on its target: its command there, and the leg where it was sent -- or short of it by
  // up to its preload on the ground, or stopped short (a leg stalled against something gets no
  // further). A wheel still being set down is there only once its leg has stopped (at its target in
  // the air; one that meets the ground on the way is held there first, above).
  legs_home_ = true;
  for (int i = 0; i < n && legs_home_; ++i) {
    const ExecWheel &w = wheels_[i];
    const ExecLeg &l = measure.legs[i];
    const bool still = abs(w.meas_vz) < kStallSpeedCmS;
    const bool landing = w.state == WheelState::PLANTING && !w.halt_held;
    const double Short = is_support(i) || w.halt_held ? m_->preload(i) : 0.0;
    const bool there = landing ? still && abs(l.xz.y() - w.cmd_z) <= t.settle_tolerance
                               : abs(l.xz.y() - w.cmd_z) <= t.settle_tolerance + Short || still;
    legs_home_ = abs(w.cmd_z - w.target_z) <= kExecCaughtUpCm && there &&
                 (!m_->is_centre(i) || abs(l.xz.x() - w.cmd_x) <= t.settle_tolerance);
  }
  // Braked to rest at halt_decel_, never over the hard braking caps (twice Deceleration down to one
  // the command is over by more than kEmergencyOverCmS) -- and, halted (the terrain perhaps not as
  // planned), no wheel on the near side short of its window goes into it, lifted or not: each
  // braked short of its window.
  int braking_leg = kNone;
  double braking = braking_cap(measure, braking_leg);
  const double cos = max(0.1, m_->normal_share());
  for (int i = 0; i < n; ++i) {
    const ExecWheel &w = wheels_[i];
    const WheelPlan &p = plan_.wheels[i];
    if (w.plane != 0 || w.past_edge_cm >= p.d_up) {
      continue;
    }
    const double cap =
        braking_speed(lag_braking_distance(static_cast<float>((p.d_up - w.past_edge_cm) / cos),
                                           static_cast<float>(v_hat_), kDriveLagSeconds),
                      t.deceleration);
    if (cap < braking) {
      braking = cap;
      braking_leg = i;
    }
  }
  // (Over a cap, at twice Deceleration -- not clamped to it: a halt never
  // brakes harder than that.)
  const double decel = v_cmd_ > braking ? max(halt_decel_, 2.0 * t.deceleration) : halt_decel_;
  v_cmd_ = max(0.0, v_cmd_ - decel * dt);
  out.drive_speed = v_cmd_;
  step_steer(measure, dt);
  out.yaw_rate = yaw_cmd_;
  out.steering = steering_;
  diag_.braking = braking;
  diag_.braking_leg = braking_leg;
  diag_.target = 0.0;
  diag_.command = v_cmd_;
  diag_.leg_margin = leg_margin_;
  live_margin_cm_ = margin_without(measure, 0);
  diag_.live_margin_cm = live_margin_cm_;
  // Stopped once at rest with every leg on its target: a halt that ended as the chassis came to
  // rest would leave a leg still on its way -- a wheel being set down on hold in the air -- where
  // it then was.
  const bool at_rest =
      v_cmd_ <= 1e-6 && (!measure.speed_valid || abs(measure.speed_cm_s) < kStopSpeedCmS);
  if (!stopped_ && at_rest_.tick(at_rest && legs_home_, dt, kMinStopSeconds)) {
    stopped_ = true;
    log(text("halted at rest (%.1f cm/s measured), every leg on its target",
             measure.speed_valid ? measure.speed_cm_s : 0.0));
  }
}

// --- the closed-loop dry run ------------------------------------------------------------

double seat_serve_move(double x, const Vec2d &range, double floor, double now,
                       const std::function<double(double)> &margin_at) {
  // (Probed as far as its reach leaves: within a probe of an end of it,
  // that end is still somewhere to go.)
  const double probe_cm = 1.0;
  const double fore_cm = min(probe_cm, range.y() - x);
  const double aft_cm = min(probe_cm, x - range.x());
  const double fore = fore_cm > 1e-3 ? margin_at(fore_cm) : -1e9;
  const double aft = aft_cm > 1e-3 ? margin_at(-aft_cm) : -1e9;
  const double dir =
      fore > now + 1e-3 * fore_cm && fore >= aft ? 1.0 : (aft > now + 1e-3 * aft_cm ? -1.0 : 0.0);
  if (dir == 0.0) {
    return 0.0;
  }
  // The least move that way that reaches the floor, or the best there
  // is, up to the end of its reach.
  const double room = dir > 0.0 ? range.y() - x : x - range.x();
  double best = now, best_at = 0.0;
  for (double d = min(probe_cm, room);; d = min(d + probe_cm, room)) {
    const double mg = margin_at(dir * d);
    if (mg > best + 1e-6) {
      best = mg;
      best_at = d;
    }
    if (mg >= floor || d >= room - 1e-6) {
      break;
    }
  }
  return dir * best_at;
}

double seat_rest_at(double x, double rate, double accel, double dt) {
  if (accel <= 0.0 || dt <= 0.0) {
    return x;
  }
  // A tick slower, and from there its stopping distance -- or, in the last ticks, where that is
  // under one tick's travel, the tick's travel itself: the easing lands on a target it would pass
  // within the tick, and landed on the stopping distance alone it shed its last speed half as fast
  // again as Accel.
  const double slower = max(0.0, abs(rate) - accel * dt);
  return x + sign(rate) * slower * max(slower / (2.0 * accel), dt);
}

/**
 * The dry run's robot stands on a wheel the executor has for down while it is no further (cm) over
 * the ground than this: what a leg gives as it takes its load up, and gives up. One taken for down
 * higher than that holds nothing up.
 */
static constexpr double kCarryWithinCm = 0.6;
static constexpr double kFineTickSeconds = 0.034;

/** Sent the other way, how far (cm) the robot may go with a wheel still down that stood inside its
 * window. */
static constexpr double kTurnedSlackCm = 0.5;

ExecDryRunResult exec_dry_run(const PlannerInput &from_in, const CurbSchedule &from_plan,
                              const ExecDryRunOptions &options) {
  ExecDryRunResult out;
  // (Sent the other way, all of it is turned about: turn_world below.)
  PlannerInput in = from_in;
  CurbSchedule plan = from_plan;
  if (!plan.is_valid() || count(plan.wheels) != count(in.legs)) {
    out.notes.push_back("no plan to run");
    return out;
  }
  // Who plans again on the way: as asked for, or whoever made the plan.
  const CurbPlanner *replanner = options.planner;
  if (!replanner && options.replan) {
    replanner = CurbPlanner::find(plan.planner);
  }
  replanner = replanner ? replanner : &per_wheel_planner();
  // (On a tick coarser than kFineTickSeconds the chassis comes down further than that in one, and
  // its wheels are down all the same.)
  const double carry_within =
      options.dt > kFineTickSeconds
          ? kCarryWithinCm + options.dt * static_cast<double>(in.tuning.base_height_speed)
          : kCarryWithinCm;
  // The world as it is: the plan's terrain, each surface offset as asked, and a ridge on it. The
  // robot stands and rolls on this one (MT); the executor plans and acts on the plan's.
  PlannerInput in_true = in;
  in_true.terrain.near_side.origin[2] += options.true_offset_cm.x();
  in_true.terrain.far_side.origin[2] += options.true_offset_cm.y();
  in_true.terrain.edge_point[2] += options.true_offset_cm.x();
  in_true.terrain.step_height_cm +=
      static_cast<float>(options.true_offset_cm.y() - options.true_offset_cm.x());
  {
    Plane &far_side = in_true.terrain.far_side;
    const Vec3d from_edge = far_side.origin - in_true.terrain.edge_point;
    far_side.origin[2] += dot(options.true_far_gradient, Vec2d(from_edge.x(), from_edge.y()));
    far_side.gradient += options.true_far_gradient;
  }
  const Terrain &true_t = in_true.terrain;
  std::optional<PlanModel> model(in_true);
  PlanModel &m = *model;
  const Tuning &t = in.tuning;
  const int n = count(in.legs);
  const double dt = max(1e-4, options.dt);
  const double tau = max(1e-3, t.servo_lag_seconds * options.lag_scale);
  const double floor = clamp(static_cast<double>(t.min_speed_fraction), 0.0, 1.0) * t.drive_speed;
  auto note = [&](const std::string &s) {
    if (count(out.notes) < 12) {
      out.notes.push_back(s);
    }
  };
  // The ridge across the far surface: its height where it is, and how much it lifts a wheel whose
  // centre is over XY (its rim meeting the ridge's near or far side, or its top under the wheel's
  // bottom).
  const bool ridge = options.ridge_height_cm != 0.0 && options.ridge_width_cm > 0.0;
  double ridge_from = options.ridge_past_edge_cm;
  auto ridge_at = [&](const Vec2d &xy) {
    const double d = true_t.distance_past_edge(xy);
    return ridge && d >= ridge_from && d <= ridge_from + options.ridge_width_cm
               ? options.ridge_height_cm
               : 0.0;
  };
  auto ridge_lift = [&](int i, const Vec2d &xy) {
    if (!ridge) {
      return 0.0;
    }
    const double r = m.radius(i);
    const double c = max(0.1, abs(dot(m.roll_direction(i), true_t.edge_normal)));
    const double d = true_t.distance_past_edge(xy);
    const double u_lo = (ridge_from - d) / c;
    const double u_hi = (ridge_from + options.ridge_width_cm - d) / c;
    const double u = clamp(0.0, min(u_lo, u_hi), max(u_lo, u_hi));
    if (abs(u) >= r) {
      return 0.0;
    }
    return max(0.0, options.ridge_height_cm - (r - sqrt(r * r - u * u)));
  };
  auto surface_true = [&](const Vec2d &xy) {
    return (true_t.distance_past_edge(xy) >= 0.0 ? true_t.far_side : true_t.near_side)
               .height_at(xy) +
           ridge_at(xy);
  };

  // The robot: each leg's height and a 5-bar's fore/aft as they follow their
  // commands, the chassis' travel, speed, height and attitude.
  std::vector<Vec2d> leg; // x, z (chassis frame)
  std::vector<double> lag_z;
  std::vector<double> shown; // the leg height measured: held up by the ground
  leg.resize(n);
  lag_z.resize(n);
  shown.resize(n);
  // (The centre walks' commands from tick to tick, for how hard their rates change.)
  std::vector<int> walk_seen;
  std::vector<double> walk_cmd_was, walk_rate_was;
  walk_seen.assign(n, 0);
  walk_cmd_was.assign(n, 0.0);
  walk_rate_was.assign(n, 0.0);
  std::vector<double> false_load_for; // (ExecDryRunOptions::false_load_n)
  false_load_for.assign(n, 0.0);
  // (...and the span of fore/aft the plan's walk has for each side.)
  Vec2d walk_span[2] = {
      Vec2d(std::numeric_limits<double>::max(), -std::numeric_limits<double>::max()),
      Vec2d(std::numeric_limits<double>::max(), -std::numeric_limits<double>::max())};
  for (const ScheduleSample &sm : plan.samples) {
    for (int side = 0; side < 2; ++side) {
      walk_span[side][0] = min(walk_span[side].x(), sm.x[side]);
      walk_span[side][1] = max(walk_span[side].y(), sm.x[side]);
    }
  }
  for (int i = 0; i < n; ++i) {
    leg[i] = in.legs[i].measured;
    lag_z[i] = leg[i].y();
    // (Settled off its held command: the leg itself there, as measured.)
    leg[i][1] += options.begin_off_cm;
    shown[i] = leg[i].y();
  }
  const std::vector<double> held_z = lag_z;
  bool first_tick = true;
  double speed = max(0.0, in.entry_speed_cm_s), time = 0.0;
  double origin_z = in.origin_z + options.true_offset_cm.x();
  Vec2d attitude = in.attitude_deg;
  // Its origin travel (cm) from a point (world xy) along its heading (a unit vector), and how fast
  // it turns (rad/s, to its right).
  Vec2d h = unit(in.heading);
  Vec2d from = in.origin, at = from + h * options.start_travel_cm;
  double travel = options.start_travel_cm, yaw_rate = 0.0, yaw_told = 0.0, turned = 0.0;
  auto frame_of = [&](double z, const Vec2d &att) {
    return chassis_frame_from(Vec3d(h.x(), h.y(), 0.0), deg_to_rad(att.x()), deg_to_rad(att.y()),
                              Vec3d(at.x(), at.y(), z), Vec3d{});
  };
  auto wheel_at = [&](const ChassisFrame &f, int i, double z) {
    const double x = m.is_centre(i) ? leg[i].x() : m.corner_x(i, z);
    return f.to_world(Vec3d(x, m.leg_y(i), z));
  };
  auto wheel_world = [&](const ChassisFrame &f, int i) { return wheel_at(f, i, leg[i].y()); };
  Executor e;
  LevelState level;
  ExecMeasure meas;
  // A seat that shifts follows its command a servo lag behind, from where
  // the plan starts it, and is measured there.
  const bool seat = in.model.seat.shifts();
  double seat_sim_x =
      seat && count(plan.samples) > 0 ? plan.samples[0].seat_x + options.seat_start_off_cm : 0.0;
  double seat_first_cmd_x = seat_sim_x;
  double seat_last_cmd_x = seat_sim_x;
  double way = 1.0; // (-1: seen from its other end)
  RobotModel true_model = options.true_model ? *options.true_model : in.model;
  auto measure_now = [&]() {
    meas.origin_xy = at;
    meas.origin_z = origin_z;
    meas.forward = h;
    meas.frame = frame_of(origin_z, attitude);
    // A kick: the attitude measured off from what the base does.
    meas.attitude_deg =
        attitude + (options.kick_at_seconds >= 0.0 && time >= options.kick_at_seconds
                        ? options.kick_deg
                        : Vec2d{});
    meas.speed_cm_s = speed;
    meas.speed_valid = true;
    meas.seat.valid = seat;
    meas.seat.pivot = Vec2d(seat_sim_x, in.model.seat.height_cm);
    meas.seat.pitch_rad = way * deg_to_rad(options.seat_pitch_off_deg);
    meas.seat_to_height = seat && time < options.seat_to_height_seconds;
    meas.legs.resize(n);
    meas.probes.clear();
    for (int i = 0; i < n; ++i) {
      ExecLeg &l = meas.legs[i];
      l.wheel_world = wheel_at(meas.frame, i, shown[i]);
      l.xz = Vec2d(m.is_centre(i) ? leg[i].x() : m.corner_x(i, shown[i]), shown[i]);
      l.lag_z = lag_z[i];
      l.valid = true;
      l.load = options.load_n_per_cm > 0.0;
      l.load_n = options.load_n_per_cm * max(0.0, shown[i] - lag_z[i]);
      if (options.false_load_n != 0.0 && count(e.get_wheels()) == n) {
        const ExecWheel &w = e.get_wheels()[i];
        const bool lands = w.state == WheelState::PLANTING &&
                           (options.false_load_high ||
                            w.bottom_cm <= t.landing_tolerance_cm + kTerrainToleranceCm);
        const bool taken_down = false_load_for[i] > 0.0 &&
                                (w.state == WheelState::LOADING || w.state == WheelState::PLANTED);
        false_load_for[i] += lands || taken_down ? dt : 0.0;
        if ((lands || taken_down) && false_load_for[i] <= options.false_load_seconds) {
          l.load_n = taken_down ? max(l.load_n, options.false_load_n) : options.false_load_n;
        }
      }
      if (m.is_centre(i)) {
        l.hip_turn_per_cm_x = options.centre_hip_turn_per_cm_x * way;
        l.hip_max_accel = options.centre_hip_max_accel;
      }
      // The terrain as it is, traced along the heading from the wheel's
      // centre.
      for (int k = 0; options.probes && k < kNumProbes; ++k) {
        if (!options.probe_ahead && abs(kProbeAheadCm[k]) > 1e-6) {
          continue;
        }
        TerrainProbe &p = meas.probes.emplace_back();
        p.leg = i;
        p.ahead_cm = kProbeAheadCm[k];
        p.xy = Vec2d(l.wheel_world.x(), l.wheel_world.y()) + h * kProbeAheadCm[k];
        p.z = surface_true(p.xy);
        p.hit = true;
        p.above_z = l.wheel_world.z() + 40.0;
        p.below_z = l.wheel_world.z() - 60.0;
      }
    }
  };
  measure_now();
  std::string why;
  e.set_load_caps(options.load_caps);
  if (!e.begin(in, plan, meas, why)) {
    out.notes.push_back(why);
    return out;
  }
  // The robot sent the other way (Executor::turn_about): everything here seen from its other end;
  // and how far past the edge each wheel then stood, until it is lifted (cm).
  std::vector<double> stood_at(n, -std::numeric_limits<double>::max());
  auto turn_world = [&]() {
    way = -way;
    in = turned_about(in);
    in_true = turned_about(in_true);
    true_model = turned_about(true_model);
    plan = e.get_plan();
    h = h * -1.0;
    from = at;
    travel = 0.0;
    speed = -speed;
    yaw_rate = 0.0;
    attitude = attitude * -1.0;
    ridge_from = -(ridge_from + options.ridge_width_cm);
    for (int i = 0; i < n; ++i) {
      leg[i][0] = -leg[i].x();
      walk_seen[i] = 0;
    }
    seat_sim_x = -seat_sim_x;
    in_true.origin = at;
    in_true.heading = h;
    model.emplace(in_true);
    const ChassisFrame f = frame_of(origin_z, attitude);
    for (int i = 0; i < n; ++i) {
      const Vec3d w = wheel_world(f, i);
      stood_at[i] = true_t.distance_past_edge(Vec2d(w.x(), w.y()));
    }
    for (int side = 0; side < 2; ++side) {
      walk_span[side] =
          Vec2d(std::numeric_limits<double>::max(), -std::numeric_limits<double>::max());
      for (const ScheduleSample &sm : plan.samples) {
        walk_span[side][0] = min(walk_span[side].x(), sm.x[side]);
        walk_span[side][1] = max(walk_span[side].y(), sm.x[side]);
      }
    }
    measure_now();
  };
  int turns = 0; // (of ExecDryRunOptions::turn_about_at_cm)
  bool moved = speed >= 5.0, risen = speed >= floor, rising = !risen;
  bool first_margin = true;
  double peak = speed, stop_for = 0.0;
  out.min_speed_cm_s = std::numeric_limits<double>::max();
  std::vector<double> stall_from;
  double most_forward_x = -std::numeric_limits<double>::max();
  bool stalled_x = false;
  out.max_near_carry_past_edge_cm.assign(n, -std::numeric_limits<double>::max());
  // The base's attitude over the last 0.3 s (time, pitch, roll) while levelling in.
  std::vector<Vec3d> turn_history;
  std::uint32_t carry = 0;
  stall_from.assign(n, std::numeric_limits<double>::max());
  ExecCommand cmd;
  SmallVector<WheelState, 8> was;
  for (int i = 0; i < n; ++i) {
    was.push_back(WheelState::PLANTED);
  }
  double halted_from = -1.0, last_cmd = speed, stopped_for = 0.0;
  // The rider's stick: when it was let go (s; < 0 not yet), and where (cm).
  double paused_from = -1.0, paused_at_s = 0.0;
  // Let go for good (finish_in_place_at_travel_cm): when (s; < 0 not yet), and
  // when the executor took up finishing in place.
  double let_go_from = -1.0, in_place_from = -1.0;
  std::vector<double> up_at_pause;
  // How long the hold under way has lasted (s; step_hold_seconds).
  double hold_for = 0.0;
  // A re-plan made, waiting replan_delay_seconds to be adopted (as one made in the background
  // does); after its adoption, until when its re-fitted surfaces' biases are watched against where
  // those truly lie.
  bool pending = false;
  double pending_at = 0.0, watch_bias_until = -1.0;
  PlannerInput pending_in;
  CurbSchedule pending_plan;
  Executor::ReplanAsk pending_ask;
  Vec2d watch_refit = Vec2d{};
  while (time < options.max_seconds) {
    meas.dt = dt;
    if (((options.halt_at_seconds >= 0.0 && time >= options.halt_at_seconds) ||
         e.get_s() >= options.halt_at_travel_cm) &&
        !e.is_halted()) {
      e.halt("aborted (dry run)");
    }
    if (paused_from < 0.0 && e.get_s() >= options.pause_at_travel_cm) {
      paused_from = time;
      paused_at_s = e.get_s();
    }
    // Let go for good, as the controller's stick has it then: paused until
    // the executor may finish in place, then finishing in place.
    if (let_go_from < 0.0 && e.get_s() >= options.finish_in_place_at_travel_cm) {
      let_go_from = time;
      out.let_go_at_cm = e.get_s();
    }
    if (let_go_from >= 0.0 && in_place_from < 0.0 &&
        time - let_go_from >= options.finish_in_place_confirm_seconds - 1e-9 &&
        e.can_finish_in_place() && e.finish_in_place("the stick let go (dry run)")) {
      in_place_from = time;
      out.in_place_at_cm = e.get_s();
    }
    const bool in_place = in_place_from >= 0.0;
    const bool pause_asked = paused_from >= 0.0 && time < paused_from + options.pause_seconds;
    bool to_turn = has(options.turn_about_at_cm, turns) &&
                   e.get_s() >= options.turn_about_at_cm[turns] && e.has_crossing_begun();
    if (to_turn && (e.can_finish_in_place() || (e.can_turn_about() && !e.turn_about(why)))) {
      out.turn_refused = e.can_finish_in_place() ? "it may finish where it stands" : why;
      ++turns;
      to_turn = false;
    } else if (to_turn && e.is_going_back() != (way < 0.0)) {
      turn_world();
      ++turns;
      ++out.turned_about;
      to_turn = false;
    }
    const bool paused = pause_asked || to_turn || (let_go_from >= 0.0 && !in_place);
    // Finishing in place, the stick held forward again: the executor keeps
    // to the finish (set_operator ignored).
    const double scale = options.stick_scale_steering >= 0.0 && e.can_steer()
                             ? options.stick_scale_steering
                             : options.stick_scale;
    e.set_operator(in_place ? 1.0 : scale, paused,
                   options.stick_turn ? options.stick_turn(time, e) : 0.0);
    const bool level_in_was = e.has_level_in_begun();
    // Halted and stopped, the controller ends the executor (the wheels
    // braked): from there the legs hold their last commands.
    if (e.is_halted() && e.is_stopped()) {
      cmd.drive_speed = 0.0;
    } else {
      if (options.mismeasure) {
        ExecMeasure off = meas;
        options.mismeasure(off, e, time);
        e.tick(way < 0.0 ? turned_about(off) : off, level, cmd);
      } else {
        e.tick(way < 0.0 ? turned_about(meas) : meas, level, cmd);
      }
      cmd = way < 0.0 ? turned_about(cmd) : cmd;
      // How hard the centre walks' commands changed their rates, and how far
      // they stood off the plan's own walk (crossing; not the walk home).
      if (e.get_phase() == ExecPhase::CROSS && count(cmd.leg_x) == n) {
        for (int i = 0; i < n; ++i) {
          if (!m.is_centre(i)) {
            continue;
          }
          const double rate = walk_seen[i] > 0 ? (cmd.leg_x[i] - walk_cmd_was[i]) / dt : 0.0;
          if (walk_seen[i] > 1) {
            out.max_centre_walk_accel_cm_s2 =
                max(out.max_centre_walk_accel_cm_s2, abs(rate - walk_rate_was[i]) / dt);
          }
          out.max_centre_walk_off_cm =
              max(out.max_centre_walk_off_cm,
                  abs(cmd.leg_x[i] - way * e.plan_centre_x(way < 0.0 ? 1 - m.side(i) : m.side(i))));
          out.max_centre_walk_past_cm =
              max(out.max_centre_walk_past_cm, max(cmd.leg_x[i] - walk_span[m.side(i)].y(),
                                                   walk_span[m.side(i)].x() - cmd.leg_x[i]));
          walk_cmd_was[i] = cmd.leg_x[i];
          walk_rate_was[i] = rate;
          ++walk_seen[i];
        }
      } else {
        walk_seen.assign(n, 0);
      }
      // The hold's time as the controller counts it (it faults a hold
      // over kHoldTimeoutSeconds; the dry run only reports the longest).
      hold_for = step_hold_seconds(e.get_phase() == ExecPhase::HOLD, paused, hold_for, dt);
      out.max_hold_seconds = max(out.max_hold_seconds, hold_for);
      if (options.load_caps && count(cmd.leg_load_cap_n) == n) {
        // Each wheel's cap by its state; the shares the weight.
        const double cap_floor = static_cast<double>(setting_load_cap_floor_n.get());
        const bool all_leg_caps = setting_load_cap_legs.get() != 0;
        bool any = false, solved = false;
        double sum = 0.0;
        for (int i = 0; i < n; ++i) {
          const ExecWheel &w = e.get_wheels()[i];
          const double cap = cmd.leg_load_cap_n[i];
          any = any || cap > 0.0;
          solved = solved || cmd.leg_load_share_n[i] > 0.0;
          sum += e.is_support(i) && !w.off_surface ? cmd.leg_load_share_n[i] : 0.0;
          const bool air = w.state == WheelState::LIFTING || w.state == WheelState::CLEAR ||
                           w.state == WheelState::HELD;
          const bool carrying =
              (w.state == WheelState::PLANTED && !w.cap_released && all_leg_caps) ||
              w.state == WheelState::LOADING || w.state == WheelState::PLANTING;
          if ((air && cap != 0.0) ||
              (e.is_running() && carrying && !w.stance_up && cap < cap_floor - 1e-6 &&
               any_of(cmd.leg_load_share_n, [](double v) { return v > 0.0; }))) {
            ++out.load_cap_rule_breaks;
          }
        }
        out.load_cap_ticks += any ? 1 : 0;
        if (solved && e.is_running()) {
          out.max_share_sum_err_n =
              max(out.max_share_sum_err_n, abs(sum - in.model.mass_kg * 9.80665));
        }
      }
      if (paused && !level_in_was && e.has_level_in_begun()) {
        ++out.begun_while_paused;
        note(text("%.2f s: the level-in began with the stick let go", time));
      }
      if (!level_in_was && e.has_level_in_begun() && out.level_in_begun_seconds < 0.0) {
        out.level_in_begun_seconds = time;
      }
      // (The seat's fore/aft against its first command while it is on its way to the plan's
      // height.)
      if (first_tick) {
        seat_first_cmd_x = seat_last_cmd_x = cmd.seat_x;
      }
      out.seat_last_cm_s = dt > 0.0 ? abs(cmd.seat_x - seat_last_cmd_x) / dt : 0.0;
      seat_last_cmd_x = cmd.seat_x;
      if (meas.seat_to_height) {
        out.seat_shifted_to_height_cm =
            max(out.seat_shifted_to_height_cm, abs(cmd.seat_x - seat_first_cmd_x));
      }
      if (first_tick) {
        first_tick = false;
        for (int i = 0; i < n && i < count(cmd.leg_z); ++i) {
          out.begin_leg_jump_cm = max(out.begin_leg_jump_cm, abs(cmd.leg_z[i] - held_z[i]));
        }
      }
    }
    time += dt;
    if (e.is_halted() && halted_from < 0.0) {
      halted_from = time;
      out.halted = true;
      out.faulted = e.has_fault();
      out.fault_why = e.get_fault_why();
      out.fault_at = time;
      if (out.faulted) {
        note(text("%.2f s: fault: %s", time, out.fault_why));
      }
    }
    if (halted_from >= 0.0) {
      out.halt_braking_cm_s2 = max(out.halt_braking_cm_s2, (last_cmd - cmd.drive_speed) / dt);
    }
    last_cmd = cmd.drive_speed;
    // A re-plan the executor asks for before the crossing has begun, made as the controller makes
    // it: from the robot as it stands, on the plan's terrain re-fitted by what the traces found.
    Executor::ReplanAsk ask;
    if (options.replan && !pending && e.take_replan_ask(ask)) {
      PlannerInput in_now = e.get_input();
      in_now.terrain.near_side.origin[2] += ask.refit_cm.x();
      in_now.terrain.far_side.origin[2] += ask.refit_cm.y();
      in_now.terrain.edge_point[2] += ask.refit_cm.x();
      in_now.terrain.step_height_cm += static_cast<float>(ask.refit_cm.y() - ask.refit_cm.x());
      in_now.origin = at;
      in_now.origin_z = origin_z;
      in_now.attitude_deg = attitude;
      in_now.entry_speed_cm_s = speed;
      for (int i = 0; i < n; ++i) {
        in_now.legs[i].measured = meas.legs[i].xz;
        in_now.legs[i].off_ground = e.get_wheels()[i].state == WheelState::HELD;
      }
      pending_plan = replanner->plan(in_now);
      pending_in = std::move(in_now);
      pending_ask = ask;
      pending_at = time;
      pending = true;
    }
    if (pending && time >= pending_at + options.replan_delay_seconds - 1e-9) {
      pending = false;
      std::string refused;
      if (pending_plan.is_valid() && e.adopt(pending_in, pending_plan, refused)) {
        level.refitted(pending_ask.refit_cm);
        ++out.replans;
        out.replan_why.push_back(pending_ask.why);
        watch_refit = pending_ask.refit_cm;
        watch_bias_until = time + 0.5;
      } else {
        if (!pending_plan.is_valid() && out.replan_refused.empty()) {
          out.replan_refused = pending_plan.summary;
        }
        note(text("%.2f s: a re-plan (%s) not adopted: %s", time, pending_ask.why,
                  pending_plan.is_valid() ? refused : pending_plan.summary));
      }
    }
    // The re-fitted surfaces' biases, from the re-plan's adoption on: each
    // against where its surface truly lies off its new plane.
    if (time <= watch_bias_until) {
      const Terrain &now = e.get_input().terrain;
      if (!nearly_zero(watch_refit.x(), 1e-3)) {
        out.replan_bias_error_cm = max(
            out.replan_bias_error_cm,
            abs(level.near_bias.get() - (true_t.near_side.origin.z() - now.near_side.origin.z())));
      }
      if (!nearly_zero(watch_refit.y(), 1e-3)) {
        out.replan_bias_error_cm =
            max(out.replan_bias_error_cm,
                abs(level.far_bias.get() - (true_t.far_side.origin.z() - now.far_side.origin.z())));
      }
    }
    for (int i = 0; i < n; ++i) {
      const WheelState st = e.get_wheels()[i].state;
      if (st == WheelState::LIFTING && was[i] == WheelState::PLANTED) {
        if (paused || in_place) {
          ++out.begun_while_paused;
          note(text("%.2f s: '%s' lifted with the stick let go%s", time, in.legs[i].name,
                    in_place ? ", finishing in place" : ""));
        }
        for (int j = 0; j < n; ++j) {
          if (((plan.wheels[i].must_be_down_mask >> j) & 1u) && !e.is_down_for(j, i)) {
            ++out.early_lifts;
            note(text("%.2f s: '%s' lifted with '%s' %s", time, in.legs[i].name, in.legs[j].name,
                      wheel_state_name(e.get_wheels()[j].state)));
          }
        }
      }
      was[i] = st;
    }
    // The legs follow, a lag behind; the controller's lag model the
    // nominal lag.
    for (int i = 0; i < n; ++i) {
      const WheelState st = e.get_wheels()[i].state;
      const bool slow = ((options.slow_plant_legs >> i) & 1u) && e.get_wheels()[i].plane == 1 &&
                        (st == WheelState::PLANTING || st == WheelState::LOADING);
      const double leg_tau = slow ? tau * max(1.0, options.slow_plant_scale) : tau;
      double z = leg[i].y() + (cmd.leg_z[i] - leg[i].y()) * min(1.0, dt / leg_tau);
      if (i == options.stall_leg) {
        if (stall_from[i] == std::numeric_limits<double>::max() &&
            e.get_wheels()[i].state == WheelState::LIFTING) {
          stall_from[i] = leg[i].y();
        }
        if (stall_from[i] < std::numeric_limits<double>::max()) {
          z = min(z, stall_from[i] + options.stall_at_cm);
        }
      }
      leg[i][1] = z;
      if (m.is_centre(i)) {
        if (i == options.stall_x_leg && !stalled_x) {
          most_forward_x = max(most_forward_x, cmd.leg_x[i]);
          stalled_x = cmd.leg_x[i] < most_forward_x - options.stall_x_after_cm;
          if (stalled_x) {
            note(text("%.2f s: '%s' fore/aft stalled at %+.2f cm", time, in.legs[i].name,
                      leg[i].x()));
          }
        }
        if (i != options.stall_x_leg || !stalled_x) {
          leg[i][0] += (cmd.leg_x[i] - leg[i].x()) * min(1.0, dt / tau);
        }
      }
      lag_z[i] += (cmd.leg_z[i] - lag_z[i]) *
                  min(1.0, dt / max(1e-3, static_cast<double>(t.servo_lag_seconds)));
    }
    if (seat) {
      seat_sim_x += (cmd.seat_x - seat_sim_x) *
                    min(1.0, dt / max(1e-3, static_cast<double>(t.servo_lag_seconds)));
    }
    speed += (cmd.drive_speed - speed) * min(1.0, dt / max(1e-3, options.drive_lag));
    // It turns about the middle of its centre wheels, as much of what it is told to as its wheels
    // give it, the drive's lag behind; not told to turn, it is held on its heading.
    out.max_yaw_accel_deg_s2 =
        max(out.max_yaw_accel_deg_s2, rad_to_deg(abs(cmd.yaw_rate - yaw_told)) / dt);
    out.max_turn_push_cm_s2 = max(out.max_turn_push_cm_s2, abs(cmd.yaw_rate * cmd.drive_speed));
    if (pause_asked && abs(speed) < 0.5) {
      out.yaw_paused_deg_s = max(out.yaw_paused_deg_s, rad_to_deg(abs(cmd.yaw_rate)));
    }
    yaw_told = cmd.yaw_rate;
    const double told = cmd.yaw_rate * options.yaw_share + deg_to_rad(options.yaw_drift_deg_s);
    yaw_rate +=
        ((cmd.steering ? told : 0.0) - yaw_rate) * min(1.0, dt / max(1e-3, options.drive_lag));
    travel += speed * dt;
    at = from + h * travel;
    if (yaw_rate != 0.0) {
      double pivot = 0.0;
      int centres = 0;
      for (int i = 0; i < n; ++i) {
        pivot += m.is_centre(i) ? leg[i].x() : 0.0;
        centres += m.is_centre(i) ? 1 : 0;
      }
      pivot /= max(1, centres);
      const Vec2d about = at + h * pivot;
      const double by = yaw_rate * dt;
      const Vec2d right(-h.y(), h.x());
      h = unit(h * std::cos(by) + right * std::sin(by));
      from = at = about - h * pivot;
      travel = 0.0;
      turned += by;
      m.face(at, h);
    }
    // The chassis on its support legs: a rigid base fitted by least squares to where each support
    // leg puts it (B + x tan(pitch) + y tan(roll) = the contact's centre height less the leg's
    // height), on the terrain as it is (a ridge under a wheel holds it up).
    {
      // Every wheel the executor has carrying, and any other whose bottom is on (or in) its surface
      // -- a wheel being lifted still carries until it leaves the ground, one being set down from
      // when it touches.
      const ChassisFrame f0 = frame_of(origin_z, attitude);
      auto need_at = [&](int i, const Vec3d &w, const Vec2d &att) {
        const Vec2d xy(w.x(), w.y());
        const bool far_side =
            e.is_support(i) ? e.get_wheels()[i].plane == 1 : true_t.distance_past_edge(xy) >= 0.0;
        return m.contact_centre_z(i, xy, far_side, att.x(), att.y()) + ridge_lift(i, xy);
      };
      carry = 0;
      for (int i = 0; i < n; ++i) {
        const Vec3d w = wheel_world(f0, i);
        // (A wheel the executor has for down carries where it is down, within what a leg gives as
        // it takes up its load: one taken for down in the air holds nothing up.)
        carry |=
            (w.z() <= need_at(i, w, attitude) + (e.is_support(i) ? carry_within : 1e-3) ? 1u : 0u)
            << i;
      }
      double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sr = 0, sxr = 0, syr = 0;
      int bearing = 0;
      double sag_cm = 0.0;
      for (int i = 0; i < n; ++i) {
        if (!((carry >> i) & 1u)) {
          continue;
        }
        sag_cm += m.preload(i);
        const Vec3d w = wheel_world(f0, i);
        const double need = need_at(i, w, attitude);
        const double x = m.is_centre(i) ? leg[i].x() : m.corner_x(i, leg[i].y());
        const double y = m.leg_y(i);
        const double r = need - leg[i].y();
        sx += x;
        sy += y;
        sxx += x * x;
        syy += y * y;
        sxy += x * y;
        sr += r;
        sxr += x * r;
        syr += y * r;
        ++bearing;
      }
      sag_cm = bearing > 0 ? sag_cm / bearing : 0.0;
      if (bearing >= 3) {
        const double a11 = bearing, a12 = sx, a13 = sy, a22 = sxx, a23 = sxy, a33 = syy;
        const double det = a11 * (a22 * a33 - a23 * a23) - a12 * (a12 * a33 - a23 * a13) +
                           a13 * (a12 * a23 - a22 * a13);
        if (abs(det) > 1e-9) {
          const double det_a = sr * (a22 * a33 - a23 * a23) - a12 * (sxr * a33 - a23 * syr) +
                               a13 * (sxr * a23 - a22 * syr);
          const double det_b = a11 * (sxr * a33 - a23 * syr) - sr * (a12 * a33 - a23 * a13) +
                               a13 * (a12 * syr - sxr * a13);
          const double det_c = a11 * (a22 * syr - sxr * a23) - a12 * (a12 * syr - sxr * a13) +
                               sr * (a12 * a23 - a22 * a13);
          // R = B + x sin(pitch) + y sin(roll): the frame's X and Y rise with pitch (nose up) and
          // roll (+Y up). The legs' servos sag under the robot's weight, about as much as their
          // mean preload (a rigid fit alone would have the chassis ride that high).
          origin_z = det_a / det - sag_cm;
          attitude[0] = rad_to_deg(asin(clamp(det_b / det, -1.0, 1.0)));
          attitude[1] = rad_to_deg(asin(clamp(det_c / det, -1.0, 1.0)));
        }
      }
      // A carrying leg its servo presses into its surface is held on it: the height measured is
      // shorter than the servo's, its wheel on the surface (as a real leg's encoder would read).
      const ChassisFrame f1 = frame_of(origin_z, attitude);
      for (int i = 0; i < n; ++i) {
        shown[i] = leg[i].y();
        if (!((carry >> i) & 1u) || f1.z.z() <= 0.1) {
          continue;
        }
        const Vec3d w = wheel_world(f1, i);
        const double need = need_at(i, w, attitude);
        if (w.z() < need) {
          shown[i] = leg[i].y() + (need - w.z()) / f1.z.z();
        }
      }
    }
    const double incl = inclination_deg(attitude.x(), attitude.y());
    out.max_inclination_deg = max(out.max_inclination_deg, incl);
    if (halted_from >= 0.0) {
      out.halted_inclination_deg = max(out.halted_inclination_deg, incl);
    }
    // The base against the plan once levelled in (from the drive stance it
    // turns to the plan's attitude: max_level_in_turn_deg_s).
    if (e.get_phase() != ExecPhase::APPROACH && e.get_phase() != ExecPhase::PREPARE &&
        e.get_phase() != ExecPhase::HALTED) {
      out.max_tilt_deg =
          max(out.max_tilt_deg, max(abs(attitude.x() - way * e.get_planned_attitude().x()),
                                    abs(attitude.y() - way * e.get_planned_attitude().y())));
    }
    // How fast the base turns while levelling in, over 0.3 s.
    if (e.get_phase() == ExecPhase::PREPARE) {
      turn_history.push_back(Vec3d(time, attitude.x(), attitude.y()));
      while (count(turn_history) > 1 && time - turn_history[0].x() > 0.3 + 1e-9) {
        turn_history.erase(turn_history.begin());
      }
      const double span = time - turn_history[0].x();
      if (span >= 0.3 - 0.5 * dt) {
        const double turn =
            length(Vec2d(attitude.x() - turn_history[0].y(), attitude.y() - turn_history[0].z()));
        out.max_level_in_turn_deg_s = max(out.max_level_in_turn_deg_s, turn / span);
      }
    } else {
      turn_history.clear();
    }
    measure_now();
    // The checks, against the terrain as it is.
    for (int i = 0; i < n; ++i) {
      const WheelPlan &p = e.get_plan().wheels[i];
      const Vec3d w = meas.legs[i].wheel_world;
      const double d = true_t.distance_past_edge(Vec2d(w.x(), w.y()));
      // On the far side: over it by no more than its own width (up), or its rim in the face (down).
      if (e.is_support(i) && e.get_wheels()[i].plane == 1) {
        const double half =
            0.5 * m.tyre_width(i) *
            abs(dot(Vec2d(-m.roll_direction(i).y(), m.roll_direction(i).x()), true_t.edge_normal));
        const double rim = m.radius(i) * abs(dot(m.roll_direction(i), true_t.edge_normal));
        const double room = d - half - (m.is_climb() ? 0.0 : rim);
        out.min_far_edge_room_cm = min(out.min_far_edge_room_cm, room);
      }
      // On the ground on the near side: carrying, as the executor has it, or a
      // wheel it is lifting that still carries load.
      const bool loaded = e.get_wheels()[i].plane == 0 &&
                          (e.is_support(i) ||
                           (e.get_wheels()[i].state == WheelState::LIFTING && ((carry >> i) & 1u)));
      if (loaded) {
        out.max_near_carry_past_edge_cm[i] = max(out.max_near_carry_past_edge_cm[i], d);
      }
      // (Sent the other way, a wheel may stand a little inside the window it now has: it is up before
      // the robot has gone on with it.)
      stood_at[i] = loaded ? stood_at[i] : -std::numeric_limits<double>::max();
      if (loaded && d > max(p.d_up, stood_at[i] + kTurnedSlackCm) + 1e-3 && d < p.d_down - 1e-3) {
        ++out.keep_off_violations;
        note(text("%.2f s: '%s' on the ground %.1f cm past the edge, inside %.1f..%.1f", time,
                  in.legs[i].name, d, p.d_up, p.d_down));
      }
      if (!e.is_support(i) && d >= p.d_up && d <= p.d_down) {
        // Its rim against the terrain (no dilation, no clearance).
        const double rim = max(clearance_height(true_t, Vec2d(w.x(), w.y()), m.roll_direction(i),
                                                m.radius(i), m.tyre_width(i), 0.0),
                               d > 0.0 && ridge ? m.contact_centre_z(i, Vec2d(w.x(), w.y()), true) +
                                                      ridge_lift(i, Vec2d(w.x(), w.y()))
                                                : -std::numeric_limits<double>::max());
        const double gap = w.z() - rim;
        out.min_swing_clearance_cm = min(out.min_swing_clearance_cm, gap);
        if (gap < 0.0) {
          ++out.into_terrain;
          note(text("%.2f s: '%s' %.2f cm into the terrain, %.1f cm past the edge", time,
                    in.legs[i].name, -gap, d));
        }
      }
    }
    {
      SmallVector<Vec2d, kMaxPlanLegs> xz;
      SmallVector<MeasuredWheel, kMaxPlanLegs> ws;
      for (int i = 0; i < n; ++i) {
        xz.push_back(meas.legs[i].xz);
        MeasuredWheel &w = ws.emplace_back();
        w.centre = meas.legs[i].wheel_world;
        w.support = e.is_support(i) && ((carry >> i) & 1u);
        w.gradient = (e.get_wheels()[i].plane == 1 ? true_t.far_side : true_t.near_side).gradient;
      }
      const PoseMargin r = measured_margin(true_model, meas.frame, xz, ws, meas.seat, h,
                                           margin_accel_of(in), margin_decel_of(in));
      if (r.support >= 3) {
        out.min_margin_cm = min(out.min_margin_cm, r.dynamic_cm);
      } else if (r.support > 0) // on two it has for down, or one: as far outside them as it is
      {
        out.min_margin_cm = min(out.min_margin_cm, min(0.0, r.dynamic_cm));
      }
      if (yaw_rate != 0.0 && r.support >= 3) {
        const double push = abs(speed * yaw_rate);
        out.min_turn_margin_cm =
            min(out.min_turn_margin_cm, measured_margin(true_model, meas.frame, xz, ws, meas.seat,
                                                        Vec2d(-h.y(), h.x()), push, push)
                                            .dynamic_cm);
      }
      const double margin = r.support >= 3  ? r.dynamic_cm
                            : r.support > 0 ? min(0.0, r.dynamic_cm)
                                            : -1.0;
      out.first_margin_cm = first_margin ? margin : out.first_margin_cm;
      first_margin = false;
      if (level.levelled) {
        out.min_margin_level_cm = min(out.min_margin_level_cm, margin);
      }
    }
    moved = moved || speed >= 5.0;
    if (rising) {
      peak = max(peak, speed);
      if (speed >= floor || speed < peak - 2.0) {
        rising = false;
        risen = true;
      }
    }
    if (pause_asked) {
      out.paused_travel_cm = max(out.paused_travel_cm, e.get_s() - paused_at_s);
      out.paused_rest_seconds += abs(speed) < 0.5 ? dt : 0.0;
      up_at_pause.resize(n, -std::numeric_limits<double>::max());
      for (int i = 0; i < n; ++i) {
        const double z = meas.legs[i].wheel_world.z();
        up_at_pause[i] = e.get_wheels()[i].state == WheelState::CLEAR
                             ? max(z, up_at_pause[i])
                             : -std::numeric_limits<double>::max();
        out.let_down_cm = max(out.let_down_cm, up_at_pause[i] - z);
      }
    }
    if (in_place) {
      out.in_place_travel_cm = max(out.in_place_travel_cm, e.get_s() - out.in_place_at_cm);
    }
    if (out.can_steer_at < 0.0 && e.can_steer()) {
      out.can_steer_at = time;
    }
    if (out.can_finish_from_cm < 0.0 && e.can_finish_in_place()) {
      out.can_finish_from_cm = e.get_s();
    }
    const bool stop_ahead = e.get_counts().planned_stops > 0 || plan.planned_stops > 0;
    if (risen && !stop_ahead && halted_from < 0.0) {
      out.min_speed_cm_s = min(out.min_speed_cm_s, cmd.drive_speed);
    }
    if (moved && !stop_ahead && halted_from < 0.0) {
      stop_for = speed <= 2.0 ? stop_for + dt : 0.0;
      if (stop_for >= 0.2 && stop_for - dt < 0.2) {
        ++out.stops;
      }
    }
    {
      const ExecDiag &dg = e.get_diag();
      if ((e.get_phase() == ExecPhase::CROSS || e.get_phase() == ExecPhase::HOLD) &&
          dg.target_by == ExecTerm::DEADLINE && halted_from < 0.0) {
        out.max_deadline_under_plan_cm_s =
            max(out.max_deadline_under_plan_cm_s, dg.plan - dg.target);
      }
      (e.get_phase() == ExecPhase::APPROACH ? out.plan_margin_ticks_in_approach
                                            : out.plan_margin_ticks_after_approach) +=
          dg.plan_margin ? 1 : 0;
      const ScheduleSample *here = plan.sample_at(e.get_s());
      if (e.get_phase() == ExecPhase::PREPARE && here && here->approach) {
        ++out.level_in_ticks_at_approach_samples;
        out.plan_margin_ticks_in_level_in += dg.plan_margin ? 1 : 0;
      }
    }
    if (options.trace_every > 0 &&
        (count(out.trace) == 0 || round_to_int(time / dt) % options.trace_every == 0)) {
      const ExecDiag &dg = e.get_diag();
      auto cap = [](double v) { return v >= 1e6 ? std::string("-") : text("%.1f", v); };
      std::string line =
          text("t %5.2f s %6.1f v %5.1f cmd %5.1f [plan %s dead %s(%d) brake %s(%d) late %s track "
               "%s] %-7s att %+.2f/%+.2f off %+.2f m %.2f/%.2f x %+.1f/%+.1f (%+.1f/%+.1f) |",
               time, e.get_s(), speed, cmd.drive_speed, cap(dg.plan), cap(dg.deadline),
               dg.deadline_leg, cap(dg.braking), dg.braking_leg, cap(dg.late_level), cap(dg.track),
               exec_phase_name(e.get_phase()), attitude.x(), attitude.y(), dg.chassis_off_cm,
               dg.plan_margin_cm, dg.live_margin_cm, dg.live_x.x(), dg.live_x.y(), dg.plan_x.x(),
               dg.plan_x.y());
      for (int i = 0; i < n; ++i) {
        const ExecWheel &w = e.get_wheels()[i];
        static const char letters[] =
            "PLCDOH"; // planted, lifting, clear, down (planting), loading, held
        const int st = static_cast<int>(w.state);
        line += text(" %c%+.1f/%+.1f/%+.1f", st >= 0 && st < 6 ? letters[st] : '?', w.past_edge_cm,
                     w.bottom_cm, leg[i].y() - w.cmd_z);
      }
      out.trace.push_back(line);
    }
    if (e.get_phase() == ExecPhase::DONE) {
      out.done = true;
      break;
    }
    if (halted_from >= 0.0) {
      stopped_for = e.is_stopped() ? stopped_for + dt : 0.0;
      if (stopped_for >= options.stopped_run_seconds ||
          time - halted_from > options.halt_run_seconds) {
        out.stopped = e.is_stopped();
        break;
      }
    }
  }
  out.end_phase = e.get_phase();
  out.turned_deg = rad_to_deg(turned);
  out.final_yaw_rate_deg_s = rad_to_deg(yaw_rate);
  out.held_heading_off_deg = rad_to_deg(acos(clamp(dot(h, e.get_heading()), -1.0, 1.0)));
  out.final_attitude_deg = attitude;
  out.final_planned_attitude_deg = e.get_planned_attitude();
  out.counts = e.get_counts();
  out.seconds = time;
  out.final_speed_cm_s = speed;
  out.final_travel_cm = e.get_s();
  out.done_at_cm = e.get_end_s();
  for (int i = 0; i < n; ++i) {
    const Vec3d w = meas.legs[i].wheel_world;
    const Vec2d xy(w.x(), w.y());
    out.final_past_edge_cm.push_back(true_t.distance_past_edge(xy));
    out.final_bottom_cm.push_back(w.z() -
                                  (m.contact_centre_z(i, xy, true_t.distance_past_edge(xy) >= 0.0,
                                                      attitude.x(), attitude.y()) +
                                   ridge_lift(i, xy)));
    const ExecWheel &ew = e.get_wheels()[i];
    out.halt_held_press_cm.push_back(ew.halt_held ? ew.halt_held_at_z - ew.cmd_z : -1.0);
  }
  if (out.min_speed_cm_s == std::numeric_limits<double>::max()) {
    out.min_speed_cm_s = 0.0;
  }
  std::vector<std::string> lines;
  e.take_log(lines);
  for (const std::string &l : lines) {
    if (mentions(l, "blocked") || mentions(l, "hold") || mentions(l, "before it was clear") ||
        mentions(l, "fault") || mentions(l, "re-plan")) {
      note(l);
    }
  }
  out.log = std::move(lines);
  return out;
}

} // namespace rammp::curb
