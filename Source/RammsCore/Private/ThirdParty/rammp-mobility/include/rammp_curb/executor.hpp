#pragma once

#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "rammp_curb/level.hpp"
#include "rammp_curb/planner.hpp"
#include "rammp_curb/robot_model.hpp"
#include "rammp_curb/safety.hpp"
#include "rammp_curb/schedule.hpp"
#include "rammp_curb/speed_law.hpp"
#include "rammp_curb/types.hpp"
#include "rammp_math/math.hpp"
#include "rammp_motion/follower.hpp"
#include "rammp_support/small_vector.hpp"

/**
 * The per-wheel gait's executor, as plain C++: a measurement in, leg and drive commands out, every
 * tick -- so that it can be dry-run on a made-up robot (rammp::curb::exec_dry_run) as well as
 * driven by the controller.
 *
 * It runs a plan (rammp::curb::plan_crossing) in the chassis travel S the robot
 * has measured along the plan's heading, each wheel on its own state machine:
 *
 *   Planted  on the surface it started on, or has landed on; carrying.
 *   Lifting  its lift has begun: when the plan has it begin (S reaches its
 *            s_lift_start), or sooner when the robot runs ahead of the plan and its window is no
 *            more than its lift's lead away -- and only when the wheels it must not be off the
 *            ground before are planted (must_be_down_mask), the set off the ground with it is one
 *            the plan has (and never a forbidden one), the robot as measured now, with that set
 *            removed, stands at least min_live_stability_margin_cm inside its wheels braking and
 *            speeding up, the centre wheels are within kPermitToleranceCm of their planned
 *            fore/aft, and the base has been levelled in, the chassis within kPermitToleranceCm of
 *            its commanded height, and -- where a wheel is still up past where the plan has it
 *            down, or this one lifts ahead of the plan -- the plan's poses over the time this wheel
 *            will be up stand at least min_stability_margin inside the wheels left on the ground
 *            (the predicted airborne interval; where the sets off the ground are the plan's own,
 *            its verification holds). Otherwise its lift is blocked, and says why. A lift still
 *            within kAbortWithinCm of the ground when the margin measured with it up falls under
 *            the floor is aborted: the wheel is Planted again.
 *   Clear    measured over the most its clearance profile asks over its
 *            window, less kClearToleranceCm: from here no braking cap holds it.
 *   Planting past its window (its measured distance past the edge), going
 *            down onto the far surface.
 *   Loading  touched down -- its bottom within kTouchCm of the surface, or its
 *            leg stopped above where the servo lag model has it -- and taking load for kLoadSeconds
 *            (the attitude loop's integral held). Its command joins the carrying legs' with their
 *            lead over their servo lag (the chassis moving), so it does not trail them.
 *   Held     off the ground in the stance the robot drove up in: carried on
 *            to its window if the plan holds it up from the start, else set down during the
 *            level-in, before the other legs move -- and loaded where it touched down, in that
 *            stance, not in the plan's pose.
 *
 * Legs are commanded a servo lag ahead along the plan, from the robot as it is measured: a support
 * leg puts its wheel's contact on the plane under its own wheel (the near one until it has landed,
 * the far one after), where the wheel will be a servo lag from now, the chassis at the plan's
 * height and attitude, turned by the attitude loop; a lifted leg carries its wheel at least as high
 * as its clearance profile asks over its window, and as high as it asks 0.3 s ahead, in the
 * chassis' planned attitude or its measured one, whichever needs more; each 5-bar walks to the
 * plan's fore/aft. Every leg's command is a trapezoid at leg_speed and leg_acceleration towards its
 * target.
 *
 * The speed: the plan's a little ahead (its own braking and speeding up are in it), capped by each
 * lift's deadline -- the speed at which the wheel reaches its window just as the work in front of
 * its lift is done (the wheels its lift waits for to land and load, the centre wheels to walk into
 * place, the lift itself) -- and by a late level-in, a planned stop, and the centre wheels or
 * chassis lagging the plan; ramped at Acceleration and Deceleration. Then the hard braking caps,
 * the only terms that reach zero: climbing, no wheel that is not yet clear goes into its window;
 * descending, no loaded wheel on the high side does -- each braked allowing for the chassis running
 * a drive lag behind its command, and braked at up to twice Deceleration only when the command is
 * more than 2 cm/s over its cap.
 *
 * A lift still on the ground is loaded: descending, it may come no nearer the drop edge than the
 * edge itself while its leg rises as the servo lag model has it (unloading), and no nearer than its
 * window once it has stalled there.
 *
 * The level-in takes the support legs from the drive stance to their level targets along an S-curve
 * in time whose rate and acceleration keep every leg within leg_speed / leg_acceleration and the
 * base's turn within tilt_rate_deg_per_sec / tilt_accel_deg_per_sec2; the attitude loop and the
 * level check start once it is complete.
 *
 * A robot that stands behind the plan's origin (it rolled back after the plan was made) reads the
 * plan's speed from the origin on: it drives up to the plan rather than resting at its first
 * sample.
 *
 * A landing leg at its reach waits on the chassis, which the plan brings down with travel; when the
 * robot is held back meanwhile (a lift waiting on that landing), the chassis comes down to the leg
 * at once instead, within the plan's corridor -- a wait that would otherwise never end. Conversely,
 * a wheel the plan has off the ground that still carries (its lift waiting on a late landing) holds
 * the chassis no higher than its leg reaches on the ground: the plan's height there is for it up.
 *
 * Phases: Approach (the drive stance, legs held), Prepare (the level-in), Cross (wheel events),
 * Hold (braked to wait: a blocked lift, a wheel's deadline or braking cap, the centre wheels
 * lagging, the far side unconfirmed, the measured margin under min_live_stability_margin_cm, a
 * lifted wheel too near the terrain -- not the plan's own speed, a planned stop or the level-in),
 * Settle (every wheel on the far side, rolling on until the rear tyres are finish_clearance past
 * the edge and the legs are where the plan ends them -- or, given the drive stance the crossing
 * finishes in (PlannerInput::finish), in that stance: the centre wheels walked to its fore/aft, the
 * seat at its pivot, the wheels it has off the ground lifted once the robot as measured stands
 * inside the others), Done; Halted (a fault or Halt: stopping).
 *
 * Finishing in place (FINISH_IN_PLACE: the rider let go once nothing left needs the robot to travel
 * -- every wheel across, or off the ground past its window over the far surface): the robot is
 * braked to rest as a pause brakes it, and the rest of the crossing is made where it stands rather
 * than along the plan. The wheels still up are set down where they are (their landing no longer
 * waits on the plan's position). From the first tick -- not only once they are down -- the chassis
 * goes to the plan's end height over the far surface and the base to its end attitude (no faster
 * than tilt_rate_deg_per_sec), and the seat to its end, each at its own rate: the chassis must come
 * down for a landing leg at its reach (along the plan, the travel would bring it down), and the end
 * pose is the drive stance's, every wheel on one plane, so the base turns towards level over the
 * wheels that carry it. That pose, with a wheel still up, is not one the plan verified: the live
 * margin and attitude checks guard it, as everywhere (a margin under its floor, or the base off its
 * attitude, faults). Only the centre wheels' walk home waits for every wheel to be down (the plan's
 * end has them all down). Done there, as at the plan's end, once the robot is at rest with every
 * wheel loaded on the far side, the commands have reached that pose (the chassis and the support
 * legs within settle_tolerance of theirs) and the legs, the seat and the base have followed -- or,
 * whatever is not there, kFinishInPlaceWaitSeconds after the commands could have got there
 * (logged). The runtime checks run on throughout; no lift, hold or planned stop is made, and the
 * stick no longer moves the robot (set_operator).
 *
 * Steering out (Executor::can_steer): once every wheel is down on the far side, or up and clear on
 * its way there, the robot no longer has to keep the heading it was planned at, and turns as the
 * rider's stick asks (set_operator's turn; steer_out_deg_per_sec). What is left of the plan goes
 * along with it: from then on its travel is what the robot travels along its own heading, the
 * wheels still up land where their windows end for that heading, and the plan's poses wait for the
 * last of them -- turned, one side's wheel comes over the edge later than the other's. With every
 * wheel down they go on by the time too while it turns, at the plan's speed: a robot turning on the
 * spot is done as soon as one that rolls on. The turn is held back where it would bring a wheel
 * that stands on the far side, or is about to, back to its window by the edge (kSteerEdgeRoomCm),
 * where the robot would come to travel more along the edge than over it with a wheel still up
 * (kSteerMostDeg), or back over it (kSteerMostDownDeg), and to what its margin sideways leaves
 * (kSteerSideAccelCmS2). A pause, a hold or a fault takes it to rest. The stick straight again, and
 * the robot no longer seen to turn, it holds the heading it then has.
 *
 * The runtime checks (safety.hpp), every tick once the crossing runs:
 *
 *  - the terrain monitor: traces ahead of and under each wheel
 *    (ExecMeasure::probes) against the planes the crossing was planned on.
 *    A probe further than terrain_mismatch_cm off its surface faults ("terrain
 *    not as detected"); a surface the probes find off its plane, while too
 *    few wheels stand on it to say, is taken up by its bias (within
 *    kMaxPlaneBiasCm), and where the trace under a wheel finds the far one
 *    lower still, that wheel is set down there and stands there (bias_under).
 *    What the traces are off themselves, a wheel says that carries the robot
 *    there (ground_under);
 *    before any wheel has begun to cross, a surface more than kReplanTerrainCm
 *    off asks for a re-fit and a re-plan (take_replan_ask).
 *    Once a wheel has begun to cross (too late to re-plan), a surface further
 *    off than a bias takes up (kMaxPlaneBiasCm, if under terrain_mismatch_cm)
 *    faults -- ahead of a wheel that has crossed, taken from the ground that
 *    wheel stands on: it lands no more, and rolls over what slope there is.
 *    Every wheel planted on a surface standing more than terrain_mismatch_cm
 *    above it faults too. A lifted wheel is carried as much higher as the
 *    higher surface's bias puts it;
 *  - the landing check: a wheel touching down more than landing_tolerance_cm
 *    above its surface (its leg stopped by something above it: the lip, a
 *    thing lying there; or pressing on it, PressWatch) faults; one finding
 *    no ground within it under its surface (the trace under it) is lifted
 *    clear again and faults;
 *  - the attitude: the base more than attitude_fault_deg off the plan's attitude
 *    (attitude_error_deg, an inclination) for kAttitudeFaultSeconds faults, half
 *    of that slows the robot to half the plan's speed;
 *  - the live margin: measured under min_live_stability_margin_cm, the robot holds
 *    (no new lift, a lift still near the ground set down again, landings
 *    finish, braked at half Deceleration); under kMarginFaultCm it faults;
 *  - swing clearance: a clear wheel's rim nearer than kSwingFaultCm the
 *    terrain the traces find under it, inside its window, stops the robot;
 *    still there after kSwingFaultSeconds, it faults;
 *  - watchdogs: a leg kLegErrorFaultCm off its servo lag model for
 *    kLegErrorFaultSeconds, a climb's lift, a landing's plant or the level-in
 *    taking kActionTimeoutFactor times its planned time plus
 *    kActionTimeoutExtraSeconds -- each faults, naming the wheel;
 *  - re-plan triggers before any wheel has begun to cross (take_replan_ask):
 *    the heading kReplanYawDeg off the plan's, a wheel's window kReplanWindowCm
 *    off where the plan has it, a surface off its plane (above). After, a
 *    re-plan is not possible: the heading that far off faults.
 *
 * A fault halts the executor (as Halt does): the speed ramps down at Deceleration -- twice that
 * where a hard braking cap was already under the command (an imminent collision) -- never over the
 * braking caps, to rest; every leg keeps the target it had (the attitude loop's integral held), a
 * wheel that found no ground goes back up clear, and with plant_on_hold a lifted wheel over a
 * surface, not inside its window, is set down on it where the robot then stands at least
 * min_live_stability_margin_cm inside its wheels. But no landing leg presses on into what it has
 * met: a wheel being set down whose landing faulted, or that meets the ground while halted (on its
 * surface, its leg stopped above the servo lag model, or pressing the robot up), is held where it
 * met it, kPlantProbeCm in (its preload for one set down on hold); a wheel taking its load presses
 * no more than its preload from where it stands. The halt is over (is_stopped) once the robot is at
 * rest and every leg is on its target.
 */
namespace rammp::curb {

class CurbPlanner;

/**
 * Steering out: a wheel that stands on the far side stays this much (cm) clear of its window, and
 * comes as near no sooner than in kSteerEdgeSeconds at the rate the robot turns.
 */
constexpr double kSteerEdgeRoomCm = 1.0;
constexpr double kSteerEdgeSeconds = 0.35;
/**
 * Steering out: the most the heading turns from square to the edge (deg), with a wheel still up,
 * and once all are down -- short of heading back over the edge.
 */
constexpr double kSteerMostDeg = 60.0;
constexpr double kSteerMostDownDeg = 85.0;
/** Steering out: the most the robot is pushed sideways, its speed times its turn (cm/s^2). */
constexpr double kSteerSideAccelCmS2 = 15.0;
/**
 * Turned, and at the plan's end pose with a wheel's trailing side not finish_clearance past the
 * edge yet (it rolls along the edge, or turns on the spot): the crossing goes on for so long (s)
 * for it.
 */
constexpr double kSteerFinishSeconds = 1.5;
/**
 * The stick straight again, the robot turns on for a while, as its drive comes to it: its heading
 * is held from so long (s) on, once it is seen to turn no faster than kSteerStillDegS (deg/s), and
 * in any case from kSteerSettleMostSeconds.
 */
constexpr double kSteerSettleSeconds = 0.4;
constexpr double kSteerStillDegS = 1.5;
constexpr double kSteerSettleMostSeconds = 3.0;
/**
 * How fast the robot is seen to turn: its heading over so long (s), averaged over
 * kSteerSeenSeconds.
 */
constexpr double kSteerLookSeconds = 0.2;
constexpr double kSteerSeenSeconds = 0.1;
/**
 * A robot that turns faster than kSteerOwnDegS (deg/s) over kSteerOwnShare times what it was told
 * that way, which falls off over kSteerOwnSeconds as it is told less, turns on its own: steering out
 * is over, and its heading held (kReplanYawDeg off it is a fault).
 */
constexpr double kSteerOwnShare = 2.0;
constexpr double kSteerOwnDegS = 4.0;
constexpr double kSteerOwnSeconds = 0.5;
/**
 * Steering out, the plan's poses go no more than this (cm of travel) past the last landing still to
 * be made, and back, as a turn puts that off, no faster than this (cm/s).
 */
constexpr double kSteerAheadCm = 0.5;
constexpr double kSteerBackCmS = 30.0;
/**
 * Sent the other way (Executor::turn_about), a wheel on the ground in the window it then has, or
 * within this much (cm) of it, is up before the robot moves.
 */
constexpr double kByWindowCm = 2.0;
/**
 * ...and up once it is no more than this (cm) under the height it is carried over the edge at (what
 * that is raised by, the higher side found above its plane, left out with its leg at its end): its
 * leg may be at the end of its reach, and the chassis goes no higher until the robot moves.
 */
constexpr double kByWindowToleranceCm = 1.0;
/** A hold lasting longer than this (s) faults the crossing. */
constexpr double kHoldTimeoutSeconds = 5.0;
/** The lift's permits: the centre wheels within this (cm) of their planned fore/aft. */
constexpr double kPermitToleranceCm = 1.5;
/**
 * A lift whose wheel is still within this (cm) of the ground is aborted (the wheel Planted again)
 * when the measured margin with it up falls kAbortHysteresisCm under min_live_stability_margin_cm.
 */
constexpr double kAbortWithinCm = 1.0;
constexpr double kAbortHysteresisCm = 0.25;
/** Lifting is Clear this far (cm) under the most the profile asks. */
constexpr double kClearToleranceCm = 0.3;
/**
 * A wheel's bottom this near (cm) its surface has touched down; its leg stopped above where the
 * servo lag model has it (or the model at its target, or pressing on the ground) counts only with
 * its bottom within the tuning's landing_tolerance_cm (and kTerrainToleranceCm) -- the band the
 * landing check faults above, so that every landing stopped short of its surface is either a
 * touchdown or a fault.
 */
constexpr double kTouchCm = 0.3;
/** A wheel being set down with the edge still under its rim is kept this much (cm) over it. */
constexpr double kLandingRimCm = 0.3;
/**
 * The far surface under a wheel is where the trace there finds it, over this time (s), once that is
 * more than this (cm) under its plane and bias. What the traces are off, by the wheels that carry
 * the robot there, is taken over the same time.
 */
constexpr double kGroundSeconds = 0.1;
constexpr double kGroundLowerCm = 0.1;
/** Under a wheel that stands there it changes by no more than this for each cm the wheel moves. */
constexpr double kGroundSlope = 0.5;
/**
 * What a wheel's traces found where it has rolled is kept this often (cm), as far as its tyre
 * reaches: about so many of them.
 */
constexpr double kTracedEveryCm = 0.5;
constexpr int kTracedMost = 16;
/**
 * A centre wheel in the air at its landing is walked aft no further than
 * keeps it this far (cm) past the end of its window until it sets down.
 */
constexpr double kLandGateSlackCm = 0.5;
/**
 * A 5-bar this far (cm) off its fore/aft lag model is trailing its commands (its motors behind),
 * well over kTrackingErrorCm: a landing it stops short of then is not one held up by something
 * under the wheel.
 */
constexpr double kXBehindCm = 1.0;
/**
 * A centre wheel landing walks aft no faster than its plan walks it and this (cm/s): it comes down
 * standing all but still over the ground, and its command still gets the servo lag's lead on the
 * plan (with less, a held wheel trailed its plan by that lag as the rear corner lifted, and the
 * lift was blocked).
 */
constexpr double kLandingWalkSlackCmS = 10.0;
/**
 * A set-down has begun once its leg has come down this much (cm) from the highest it was since the
 * set-down was sent, or once the servos have had their start (Executor::leg_start_seconds): until
 * then a leg not yet descending is not one held up by something under its wheel.
 */
constexpr double kPlantBegunCm = 0.4;
/**
 * The load of a wheel being set down says that it is down (Curb.LoadTouchN) once it has been
 * there for this long (s): a frame of the curb runner's, three at 60 a second. A jolt of the leg,
 * read as load for less, is not the ground.
 */
constexpr double kLoadTouchSeconds = 0.05;
/**
 * A wheel that stands where it met the ground (Curb.StandOnTouch) is pressed on down this fast
 * (cm/s) for this long (s), to be sure of it: the ground gives by less than this (cm). Or it stands
 * within this (cm) of where another one does that is sure. And then it goes on down only with less
 * on it than this share of the load it is taken to be down at (Curb.LoadTouchN).
 */
constexpr double kTouchReleaseCmS = 2.0;
constexpr double kTouchSureSeconds = 0.2;
constexpr double kTouchGivesCm = 0.15;
constexpr double kTouchSameCm = 0.3;
constexpr double kTouchHeldShare = 1.0 / 3.0;
/** One that has met nothing there so many times is set down as before. */
constexpr int kTouchesMost = 3;
/**
 * How fast the executor's running tick time (Executor::tick_dt_) follows
 * each tick's: the share of the difference taken per tick.
 */
constexpr double kTickDtSmoothing = 0.25;
/**
 * The most (cm) an action is begun ahead of the plan's position for the
 * tick it falls in (Executor::tick_lead_cm).
 */
constexpr double kMaxTickLeadCm = 3.0;
/**
 * The share of a 5-bar's hip motors' speed its commands may ask of them
 * (ExecLeg::hip_max_rate): the rest is the model's slack.
 */
constexpr double kHipRateShare = 0.9;
/**
 * Over how long (s) the attitude the level-in's ramp is sized from is taken
 * (Executor::ramp_attitude_deg_): a braking pitch of a moment is not the base's tilt.
 */
constexpr double kRampAttitudeSeconds = 0.3;
/** Half the span (cm) a corner's crank slope is taken over (Executor::crank_rise_cm_s). */
constexpr double kCrankSlopeCm = 0.25;
/**
 * A leg stopped this much (cm) above where the servo lag model has it,
 * going down, has met the ground.
 */
constexpr double kStallCm = 0.4;
/**
 * A leg going down slower than this (cm/s, measured, filtered over kStallFilterSeconds) has
 * stopped: one merely slower than the lag model is still on its way.
 */
constexpr double kStallSpeedCmS = 1.0;
constexpr double kStallFilterSeconds = 0.05;
/** A landing leg that by its lag model is about down (tick_ahead) is waited for this long (s). Legs
 *  under the robot's load trail the model by some 0.2 s: waited for no longer than that, they
 *  landed hard. */
constexpr double kLegNearSeconds = 0.5;
/**
 * How far ahead (cm of travel) reach_gate looks for the plan's chassis to
 * come down to a leg at its reach.
 */
constexpr double kReachGateCm = 40.0;
/**
 * A chassis brought down to a landing leg at its reach goes this much
 * (cm) further, so that the leg can press its wheel down.
 */
constexpr double kReachDropExtraCm = 0.3;
/**
 * Once the leg has landed the chassis is let go back to the plan's height
 * no faster than this (cm/s).
 */
constexpr double kReachReleaseCmS = 2.0;
/**
 * ...and where it cannot come down far enough inside leg_range_margin, the robot at rest waiting
 * for the landing, the legs go this near (cm) the ends of their travel.
 */
constexpr double kLegMarginLeastCm = 0.1;
/** A swing leg looks this far ahead (s) along its clearance profile. */
constexpr double kSwingAheadSeconds = 0.3;
/**
 * The plan's speed is taken this far ahead (s, at the speed measured): the
 * chassis' lag behind its command.
 */
constexpr double kSpeedAheadSeconds = 0.15;
/**
 * A lift waiting on a landing keeps this much time in hand (s). The planner's gap caps keep none (a
 * lift begins as the wheel it waits on has taken load), so a larger margin here held the robot
 * under the plan's speed at every hand-off; the lift's permit, not this, keeps the order.
 */
constexpr double kExecGapMarginSeconds = 0.03;
/**
 * A rising wheel's deadline asks it to be no further than this (cm) under its clearance profile
 * (which keeps swing_clearance over the dilated lip): more than the planner's own 0.25, so that a
 * rise a little slower than the planner timed it (the chassis sagging under its command) does not
 * hold the robot under the plan's speed; the hard braking cap, not this, keeps the wheel off the
 * curb.
 */
constexpr double kExecProfileToleranceCm = 0.75;
/**
 * A rising wheel's hard cap stops it this far (cm) short of where its rim
 * would meet the terrain, which is marched for every this far (cm).
 */
constexpr double kTouchMarginCm = 0.5;
constexpr double kTouchStepCm = 0.5;
/**
 * A wheel down short of its window: its hard cap stops it this far (cm)
 * short, so a stop braked onto the window's edge lands outside it.
 */
constexpr double kStopShortCm = 0.1;
/**
 * A robot standing this near (cm) short of a lift's position, braked to wait for that lift, begins
 * it: the wheel's braking cap (kStopShortCm, and kTouchMarginCm for its walk) may stop it so with
 * nothing left to wait for.
 */
constexpr double kHeldShortCm = 1.0;
/**
 * A walking centre wheel's room for its braking cap is looked for this far
 * (cm of travel) past where the wheel would meet its window 1:1.
 */
constexpr double kWalkedSearchCm = 40.0;
/**
 * A rising leg further than this (cm) from where the servo lag model has it is not taken to rise as
 * the model does (a lifted leg carries nothing, so it follows the model closely): its cap is its
 * window, as on the ground.
 */
constexpr double kTrackingErrorCm = 0.5;
/** The chassis this far (cm) off its commanded height is logged. */
constexpr double kChassisOffCm = 1.5;
/** A late level-in brakes the robot to rest this far (cm) short of the first lift's start. */
constexpr double kLevelInStopShortCm = 1.0;
/**
 * The crossing is done no sooner than where the plan's base is back within this (deg, its
 * inclination) of level: a tilted plan eases out over its last samples, and done short of that the
 * base was still inclined.
 */
constexpr double kDonePlanTiltDeg = 0.05;
/**
 * And no sooner than the base measured within this (deg, pitch and roll each) of the plan's
 * attitude there -- the legs carry the base round a servo lag and more behind the plan -- waiting
 * for that, rolling on in Settle, at most kDoneAttitudeWaitSeconds.
 */
constexpr double kDoneAttitudeToleranceDeg = 0.75;
constexpr double kDoneAttitudeWaitSeconds = 1.5;
/**
 * Finishing in place, how long (s) Done waits -- once the robot is at rest with every wheel down,
 * the base's attitude command at the end, and the rest of the finish's commands have had the time
 * their own rates need -- for the commands, the legs, the seat and the base to be where the
 * crossing ends, before it ends it as it stands (logged).
 */
constexpr double kFinishInPlaceWaitSeconds = 2.0;
/**
 * Finishing in place with no speed measured (ExecMeasure::speed_valid false), the robot is taken to
 * be at rest once its command has been at 0 this long (s): the drive's lag (kDriveLagSeconds) and
 * room.
 */
constexpr double kUnmeasuredRestSeconds = 0.5;

/**
 * The time it takes a loaded wheel to come off the ground once its lift begins (s): a descent's
 * deadline. A lift still on the ground after kUnloadStallFactor times this has stalled there,
 * whatever the lag model says.
 */
constexpr double kUnloadSeconds = 0.15;
constexpr double kUnloadStallFactor = 3.0;
/**
 * A landing wheel is set down this far (cm) into its surface (no further than its preload), just to
 * touch; Loading presses the rest of its preload in over the load time.
 */
constexpr double kPlantProbeCm = 0.3;
/**
 * At touchdown a landing leg's command is moved on by the lead the carrying legs' commands have
 * over their servo lag models (the chassis' motion through the lag), at most this far (cm) either
 * way.
 */
constexpr double kTouchdownLeadMaxCm = 4.0;
/** Emergency braking (twice Deceleration) only above a braking cap by more than this (cm/s). */
constexpr double kEmergencyOverCmS = 2.0;
/**
 * The commanded speed under this (cm/s) is a hold (when no planned stop
 * asks for it), and over this plus 1 the hold is over.
 */
constexpr double kHoldSpeedCmS = 2.0;
/** A leg's command within this (cm) of its target has caught up. */
constexpr double kExecCaughtUpCm = 0.05;
/**
 * v_track: the centre wheels or the chassis this far (cm) off the plan
 * begin to slow the robot, and it is at its least kLagSlowCm further.
 */
constexpr double kLagFreeCm = 1.0;
constexpr double kLagSlowCm = 4.0;
/** The least speed (cm/s) v_track slows to, as a fraction of the plan's. */
constexpr double kLagSlowFraction = 0.25;

/**
 * Whether a centre leg follows its command, for walk_ahead_cm: its fore/aft XNow within
 * kTrackingErrorCm of its servo lag model's (lag_x, where it has one: lag_x_known) and within
 * kLagFreeCm of the plan's here (XHere).
 */
inline bool walk_tracking(double x_now, double x_here, bool lag_x_known, double lag_x) {
  return (!lag_x_known || abs(x_now - lag_x) <= kTrackingErrorCm) &&
         abs(x_now - x_here) <= kLagFreeCm;
}

/**
 * A centre wheel's fore/aft (chassis frame, cm; + forward) some travel on, less where it is now
 * (XNow) -- at most what it can be, so the wheel is taken to reach any point ahead no later than it
 * can -- with the plan's fore/aft here XHere and there XThere. Following its command (tracking,
 * walk_tracking): the walk the plan has from its own point here on (a lag behind the plan's walk
 * holds or shrinks as the robot brakes, so it is not walk to come; a wheel ahead of the plan's aft
 * walk may stay so), and forward as far as the plan's there. Not following it (stalled): no walk
 * aft at all, and forward as far as the plan's there.
 */
inline double walk_ahead_cm(double x_now, double x_here, double x_there, bool tracking) {
  return tracking ? x_there - min(x_now, x_here) : max(0.0, x_there - x_now);
}

/**
 * A walking wheel's room to its window (cm of travel): the least travel A (every kTouchStepCm, up
 * to one_to_one_cm + kWalkedSearchCm) at which it, past_edge_cm past the edge now and walk(A)
 * further forward then, comes to window_cm (cos the heading's share along the edge normal);
 * kTouchMarginCm less where that is past one_to_one_cm (the room taken 1:1).
 */
template <typename Walk>
double walked_room_cm(double past_edge_cm, double window_cm, double cos, double one_to_one_cm,
                      const Walk &walk) {
  const double most = one_to_one_cm + kWalkedSearchCm;
  // The room taken 1:1 is the least there is, where it does not walk forward into its window within
  // that. (kTouchMarginCm less than a step past it was less: a robot braked to rest on that stood
  // short of where the wheel lifts, and waited there for it to lift.)
  const double least =
      past_edge_cm + (one_to_one_cm + walk(one_to_one_cm)) * cos <= window_cm + 1e-6 ? one_to_one_cm
                                                                                     : 0.0;
  for (double a = 0.0; a <= most; a += kTouchStepCm) {
    if (past_edge_cm + (a + walk(a)) * cos >= window_cm) {
      return a > one_to_one_cm ? max(least, a - kTouchMarginCm) : a;
    }
  }
  return most;
}

/**
 * Whether a robot held at rest at travel s (cm) waits for a lift planned at lift_s that it comes no
 * nearer to: within kHeldShortCm of it, and what stops it that wheel's own braking cap (its_cap,
 * cap_cm_s).
 */
inline bool is_held_short_of_lift(double s, double lift_s, bool its_cap, double cap_cm_s) {
  return its_cap && cap_cm_s < kHoldSpeedCmS && s < lift_s && s + kHeldShortCm >= lift_s;
}

/** Where the executor is: the controller's phase. */
enum class ExecPhase : std::uint8_t {
  /** Driving up in the drive stance, the legs held. */
  APPROACH,
  /** The level-in. */
  PREPARE,
  CROSS,
  /** Braked and waiting: a lift is blocked. */
  HOLD,
  SETTLE,
  DONE,
  /** Stopping on a fault or Halt: braked to rest, the legs holding their targets. */
  HALTED,
};

/** The term of the speed law that set the target speed. */
enum class ExecTerm : std::uint8_t {
  /** The plan's own speed: its rise from rest, its braking into a planned stop. */
  PLAN,
  /** A wheel's deadline (ExecDiag::deadline_leg). */
  DEADLINE,
  /** The level-in the plan has the robot make (or a late one). */
  LEVEL_IN,
  /** The centre wheels lagging their walk. */
  TRACK,
  /** Braking onto, or resting at, a planned stop. */
  PLANNED_STOP,
  /** The cap from outside the plan (the commit point while the far side is unconfirmed). */
  EXTERNAL,
  /** The base off its planned attitude: half the plan's speed. */
  ATTITUDE,
  /** The measured margin under min_live_stability_margin_cm: a hold. */
  MARGIN,
  /** A clear wheel's rim too near the terrain under it: a hold. */
  SWING,
  /**
   * The rider's stick (Executor::set_operator): held part way, that share of
   * the plan's speed; not held forward, a stop.
   */
  OPERATOR,
};

const char *exec_phase_name(ExecPhase phase);
const char *wheel_state_name(WheelState state);
const char *exec_term_name(ExecTerm term);

/** One leg, as measured this tick. */
struct ExecLeg {
  /** The wheel centre (world, cm). */
  Vec3d wheel_world = Vec3d{};
  /**
   * The wheel centre in the chassis frame (x-z, cm): a 4-bar's from its
   * crank, a 5-bar's from its hips.
   */
  Vec2d xz = Vec2d{};
  /**
   * Where the servo lag model has the leg's height (cm, chassis frame),
   * under the commands sent; and a 5-bar's fore/aft (lag_x_known).
   */
  double lag_z = 0.0;
  double lag_x = 0.0;
  bool lag_x_known = false;
  bool valid = false;
  /**
   * A 5-bar's hips at its commanded pose: how far each turns (rad, A and B) per cm of the wheel's
   * fore/aft and per cm of its height there, and each motor's greatest rate (rad/s; 0 where
   * unbounded, or for any other leg). The walk takes what speed the height's own move leaves them
   * (Executor's centre walk).
   */
  Vec2d hip_turn_per_cm_x = Vec2d{};
  Vec2d hip_turn_per_cm_z = Vec2d{};
  Vec2d hip_max_rate = Vec2d{};
  /**
   * Each of those motors' greatest acceleration (rad/s^2; 0 where unbounded, or for any other leg):
   * how hard its profile lets its setpoint change its rate. A command that changes its own harder
   * is not followed: the motor's setpoint falls behind it, by a different time on each hip, and the
   * wheel leaves the path the two commands describe together (hip_walk_accel_cm_s2).
   */
  Vec2d hip_max_accel = Vec2d{};
  /**
   * What its motors put out over the last frame: the load its wheel carries,
   * through its leg (N; load: read), and the most of the frame a motor of it sat at the load cap
   * sent it.
   */
  double load_n = 0.0;
  bool load = false;
  double cap_bound_share = 0.0;
  Vec2d tau_mean_nm = Vec2d{};
};

/**
 * How hard (cm/s^2) a 5-bar's fore/aft command may change its rate for neither hip's command to
 * change its own harder than share of that motor's greatest acceleration (ExecLeg::hip_max_accel
 * over what a cm of walk turns the hip, hip_turn_per_cm_x). 0: nothing bounds it (no hip with a
 * limit, share 0 or less, or any other leg).
 */
double hip_walk_accel_cm_s2(const ExecLeg &l, double share);

/**
 * A trapezoid tracker: the command c moving at cv toward target, at most speed, its speed changing
 * by at most accel -- in ticks: slowed so that it can still stop on the target a tick from now (as
 * for continuous time, it went past by up to half a tick's braking, 1 cm at 16 fps, and came back).
 */
void track_trapezoid(double &c, double &cv, double target, double speed, double accel, double dt);

/**
 * One tick of a command that follows a target, within a rate and a change of rate: Cmd (moving at
 * rate, per second) toward a target that stood at target_was a tick ago and stands at target now,
 * moving no more than max_step this tick and changing its rate no harder than accel. It closes on
 * the target and then moves with it (rammp::motion::step_toward_moving); where the target stops or
 * turns back it passes it by its own stopping distance and comes back, rather than stopping or
 * turning in one tick. stop_at, where given: where the target's way ends as far as the caller can
 * see (where it will stop, or turn back) -- the command then goes no faster than it can stop there,
 * and arrives at rest instead of passing it. max_step 0: held -- brought to rest at accel. Accel 0
 * or less: the step toward target within max_step alone, as a command with no such bound.
 *
 * What it is for: a leg's command made of two motors' (a 5-bar's fore/aft through its two hips).
 * Each motor follows its own command within its own acceleration; a command that starts, stops or
 * turns back in one tick leaves each hip behind by a different time, and for that long the wheel is
 * off the line the command meant -- higher or lower than its height's command, which on a leg that
 * carries the robot tips it.
 */
void shaped_step(double &cmd, double &rate, double target_was, double target, double max_step,
                 double accel, double dt, const double *stop_at = nullptr);

/**
 * The mean of walk (a plan's value against travel, cm) over the travel from half_cm short of SAt to
 * half_cm past it, by the trapezoid rule over steps of step_cm at most: a plan that is a line
 * between its samples, with its corners rounded where they stand. (Where walk steps -- a plan's
 * fore/aft at a planned stop -- the mean walks across the step: the caller keeps the step out of
 * what walk gives, Executor::walk_plan_at.) Along a straight stretch it is the plan's own value;
 * about a corner it lies inside the corner, by a quarter of half_cm times the change of slope at
 * most; it never leaves the range the plan has over the stretch. half_cm 0 or less: walk(SAt).
 */
double mean_about(const std::function<double(double)> &walk, double s_at, double half_cm,
                  double step_cm);

/** The robot, as measured this tick. */
struct ExecMeasure {
  /** Simulated seconds since the last tick. */
  double dt = 0.0;
  /**
   * The chassis: its origin over the ground (world xy), its origin's world height, its horizontal
   * heading (unit), its frame, its attitude (deg: pitch nose up, roll +Y side up).
   */
  Vec2d origin_xy = Vec2d{};
  double origin_z = 0.0;
  Vec2d forward = Vec2d(1.0, 0.0);
  ChassisFrame frame;
  Vec2d attitude_deg = Vec2d{};
  /** The chassis' speed along its heading (cm/s), and whether that spans its whole window. */
  double speed_cm_s = 0.0;
  bool speed_valid = false;
  std::vector<ExecLeg> legs;
  /** The seat as measured (valid false on a robot without one). */
  MeasuredSeat seat;
  /**
   * The seat still on its way to the height the plan holds its pivot at
   * (SeatSpec::hold_rider_height: taken over at another, walked to the plan's at its shift speed).
   * Until it is there the level-in does not begin -- nor, with it, any lift -- and the seat's
   * fore/aft stays where it is: the plan's steps all run with the seat where the plan has it.
   */
  bool seat_to_height = false;
  /**
   * The terrain traced this tick ahead of and under each wheel (at kProbeAheadCm along Forward from
   * its centre), for the terrain monitor, the landing check and swing clearance; none: those checks
   * see nothing (and do not act). On the way back out of a crossing (Executor::is_going_back) as
   * far the other way, where the robot goes: ahead_cm is then under 0 for those ahead of it.
   */
  std::vector<TerrainProbe> probes;
  /**
   * How far behind their commands the motors' followers run as they are set now
   * (rammp::motion::CommandInterval::delay_intervals and jitter_margin): the executor's lag model
   * runs as far behind.
   */
  double follow_delay_intervals = rammp::motion::kFollowDelayIntervals;
  double follow_jitter_margin = rammp::motion::kFollowJitterMargin;
};

/** What to command this tick. */
struct ExecCommand {
  /**
   * Each leg's wheel-centre height (cm, chassis frame) and a 5-bar's
   * fore/aft (cm; a 4-bar's is its table's at that height).
   */
  std::vector<double> leg_z;
  std::vector<double> leg_x;
  /** The drive speed (cm/s). */
  double drive_speed = 0.0;
  /**
   * How fast to turn (rad/s, positive toward +Y, the robot's right), and whether the robot is
   * steering out: while it is, its heading is its own to change; else the heading to hold, and the
   * line to keep to, are Executor::get_heading and get_line_origin.
   */
  double yaw_rate = 0.0;
  bool steering = false;
  /**
   * The seat's pivot fore/aft (cm, chassis frame) to hold it at, toward
   * the plan's; meaningful on a robot whose seat shifts.
   */
  double seat_x = 0.0;
  /**
   * The most each leg may press its wheel onto the ground (N; 0: no cap), and the share of the
   * robot's weight it was worked out from (N): Executor::set_load_caps.
   */
  std::vector<double> leg_load_cap_n;
  std::vector<double> leg_load_share_n;
};

/** One wheel's crossing, live. */
struct ExecWheel {
  WheelState state = WheelState::PLANTED;
  /** The surface it stands on or is headed for: 0 near, 1 far. */
  int plane = 0;
  /**
   * Off the ground in the drive stance, set down in the level-in (rather
   * than held up to its window).
   */
  bool lower = false;
  /**
   * Lifted into the drive stance the crossing finishes in (Held, at the
   * stance's height: PlannerInput::finish), every wheel being across.
   */
  bool stance_up = false;
  /**
   * Measured this tick: its centre's distance past the edge (cm), and its bottom over the surface
   * it follows (cm; raw_bottom_cm over its plane, bottom_cm over the plane and its bias).
   */
  double past_edge_cm = 0.0;
  double bottom_cm = 0.0;
  double raw_bottom_cm = 0.0;
  /**
   * Set down on the far surface, or on its way down: how far off its plane (cm, positive higher)
   * the trace under it finds that, over kGroundSeconds; and whether one has. Where that is lower
   * than the plane and its bias, this wheel's surface is there (Executor::bias_under), and
   * bottom_cm is over it.
   */
  double ground_off_cm = 0.0;
  bool ground_seen = false;
  /**
   * Set down on ground higher than it was found (Curb.StandOnTouch): that it stands where it met
   * it, and how far off its surface's plane (cm, positive higher) it is held there, bottom_cm over
   * it; that it is sure it met it (for as long as it stands). For that: how far off it was when it
   * met it, how far it is (read over kLoadTouchSeconds), for how long (s) it has been pressed on,
   * and for how long with next to nothing on it. And how often it has touched down since it was
   * sent down.
   */
  bool on_touch = false;
  bool touch_sure = false;
  double touch_off_cm = 0.0;
  double touched_at_cm = 0.0;
  double touch_read_cm = 0.0;
  double touched_for = 0.0;
  double bare_for = 0.0;
  int touches = 0;
  /**
   * What that is taken from: the trace itself, over kGroundSeconds, and what it was where the wheel
   * has just rolled (x, y, off). A tyre stands on the highest of the ground it reaches: it bridges
   * a joint its trace falls into, and leaves the end of a strip as it rolls off it.
   */
  double trace_off_cm = 0.0;
  SmallVector<Vec3d, kTracedMost> traced;
  Vec2d ground_xy = Vec2d{};
  /**
   * Planted there, how far over what is traced under it its bottom stands (cm), over
   * kGroundSeconds, while it carries more than Curb.LoadTouchN; and whether it has.
   */
  double over_trace_cm = 0.0;
  bool on_trace = false;
  /** Its bottom is measured from the far surface. */
  bool over_far = false;
  /**
   * Its centre's distance past the edge once set down on the far plane (cm): a corner's fore/aft
   * moves with its leg's height, as the plan's landing position has it.
   */
  double landed_past_cm = 0.0;
  /** Its leg's command: height (and its rate, the trapezoid) and, for a 5-bar, fore/aft (cm). */
  double cmd_z = 0.0;
  double cmd_vz = 0.0;
  double cmd_x = 0.0;
  /**
   * The fore/aft command's own rate (cm/s), and where its target stood the tick before
   * (walk_to_was_set: it was walked then): the walk within its hips' acceleration (shaped_step;
   * Curb.HipAccelWalk).
   */
  double cmd_vx = 0.0;
  double walk_to_was = 0.0;
  bool walk_to_was_set = false;
  /** Where the leg's command is headed this tick (cm, chassis frame). */
  double target_z = 0.0;
  /**
   * How much higher than it stands the chassis target_z was taken over (a lifted wheel aimed for
   * its window: chassis_rise_to_window); 0 for any other target.
   */
  double target_rise_cm = 0.0;
  /**
   * The last tick a lift stood at the height it was aimed at (Elapsed): the lift watchdog times it
   * from then, so one aimed higher at once (the stick let go) has its time to get up there.
   */
  double at_aim_at = 0.0;
  /** Being set down, the edge still under its rim: down as the robot goes on (planting_target). */
  bool waits_on_edge = false;
  /** Lifting, the stick let go: as high as its leg goes with the chassis where it stands. */
  bool waits_on_chassis = false;
  /** Sent the other way (Executor::turn_about), it stood in the window it has now, or by it. */
  bool stood_inside = false;
  /** Sent the other way, it was in the air where the plan it goes by now has it down. */
  bool down_first = false;
  /**
   * The attitude loop's share (cm), while it supports; and the tilt of the plane that best fits the
   * support legs' preloads, taken out (cm): the preloads share the load out among the legs, but do
   * not tilt the base.
   */
  double attitude_dz = 0.0;
  double preload_tilt_dz = 0.0;
  /**
   * The most its clearance profile asks over its window (world, cm) along
   * the plan, and where (S) its drop to the landing begins.
   */
  double z_top = 0.0;
  double s_drop = 0.0;
  /**
   * In the air when the stick was let go: how high its centre was then (world, cm), and how far the
   * robot had come (S). It is not let down while the robot stands -- its leg, or its arm, would come
   * down on the edge the robot was to have carried it past -- and comes down over what is left of
   * the way to its landing once the robot goes on.
   */
  std::optional<double> kept_z;
  double kept_s = 0.0;
  /**
   * Where the plan as it was made lands it (S): the plan's own WheelPlan::s_land moves as the robot
   * steers out.
   */
  double s_land_planned = 0.0;
  /** Its lift is blocked, and why (logged once per reason). */
  bool blocked = false;
  std::string blocked_why;
  /**
   * Blocked on the margin the robot would stand with: the wheels that would then be off the ground
   * (a mask; 0: not blocked on that). The seat is sent for where that set leaves the margin
   * (Curb.SeatServesBlockedLift).
   */
  std::uint32_t blocked_margin_set = 0;
  /** When its state last changed (s since Begin), and how long it has been Loading (s). */
  double since = 0.0;
  double loading = 0.0;
  /**
   * Its leg's command when the level-in's second stage began (cm), and
   * where it was sent at its last touchdown (cm).
   */
  double stance_z = 0.0;
  double touch_z = 0.0;
  /**
   * A centre wheel's fore/aft command when the level-in's second stage began (cm): its walk to the
   * plan's eased along the level-in's ramp from there (Curb.LevelInWalkRamp).
   */
  double stance_x = 0.0;
  /**
   * A centre wheel in the air walked ahead of the plan's fore/aft to where its 5-bar reaches its
   * swing's top (Curb.LiftReachWalk), this tick; and that it has been in this crossing (logged
   * once; until it lands it trails its own command, not the plan's).
   */
  bool reach_walk = false;
  bool reach_walked = false;
  /**
   * A centre wheel's fore/aft target this tick, before its walk's per-tick
   * caps (cm; the run log's "to").
   */
  double walk_to = 0.0;

  /** Its leg's measured height last tick, and its rate (cm/s, filtered). */
  double meas_z = 0.0;
  double meas_vz = 0.0;
  bool meas_z_known = false;
  /**
   * The highest its leg was measured (cm) since its state last changed:
   * a set-down has begun once the leg is kPlantBegunCm under it.
   */
  double plant_top_z = 0.0;
  /**
   * Its target last tick lay beyond its leg's reach (clamped to it), and by how much (cm): a leg at
   * its reach neither meets its target nor presses its wheel down -- going down a step, it waits on
   * the chassis to come down to it.
   */
  bool reach_clamped = false;
  double reach_deficit_cm = 0.0;

  /**
   * The runtime checks' clocks: its leg off its servo lag model, its rim too near the terrain
   * inside its window, landing above its surface, finding no ground, pressing on the ground. How
   * long it has been Planting other than at its reach (s). Its action logged late; it found no
   * ground and goes back up clear (on a halt); its window's drift from the plan logged.
   */
  LegWatch leg_error;
  SwingWatch swing_low;
  Persist land_high;
  Persist no_ground;
  Persist load_touch;
  PressWatch press;
  double planting_for = 0.0;
  /** Landing: its leg is about down, or not waited for to be any longer; and for how long (s) it has
   *  been due there. */
  bool near = false;
  double near_due = 0.0;
  bool late_logged = false;
  bool relift = false;
  bool drift_logged = false;
  /**
   * Its landing faulted (set down above its surface, pressing on it, or overrunning its plant): on
   * the halt its leg is held where it stopped. Halted: a landing wheel held where it met the ground
   * (halt_held), pressed no further into it than halt_press_cm (cm), and its leg's measured height
   * then (cm, chassis frame).
   */
  bool land_fault = false;
  bool halt_held = false;
  double halt_press_cm = 0.0;
  double halt_held_at_z = 0.0;

  /**
   * Its load cap (set_load_caps): the share of the weight it carries -- or, landing, will -- with
   * the others as stiff as it (N), the most its leg may press with (N; 0 none), how long its leg
   * has sagged over its command against the cap (s), and that the cap was taken off for it (until
   * it next lifts or lands). Standing off its surface (by Curb.LoadCapOffSurfaceCm): left out of
   * the shares.
   */
  double load_share_n = 0.0;
  double load_cap_n = 0.0;
  double cap_sag_for = 0.0;
  bool cap_released = false;
  bool off_surface = false;
  /** Its walk aft held for its load (Curb.LoadCapWalkHold), logged (once a state). */
  bool walk_hold_logged = false;
};

/**
 * Why the speed is what it is, as of the last tick (cm/s; the largest
 * double for a cap that did not apply), and the wheel each cap is for.
 */
struct ExecDiag {
  double plan = 0.0;
  double deadline = 0.0;
  int deadline_leg = kNone;
  double braking = 0.0;
  int braking_leg = kNone;
  double late_level = 0.0;
  double track = 0.0;
  double target = 0.0;
  /** The term that set Target. */
  ExecTerm target_by = ExecTerm::PLAN;
  double command = 0.0;
  /** How far from its ends each leg stays (cm; leg_range_margin, or less: kLegMarginLeastCm). */
  double leg_margin = 0.0;
  /** The chassis off its commanded height (cm, the steady offset taken out). */
  double chassis_off_cm = 0.0;
  /**
   * The margin the plan has here, and the one measured (cm); the centre wheels' fore/aft, planned
   * and measured (cm; -Y side, +Y side). The plan has no margin of its own in the level-in (its
   * samples there are the drive stance's, not planned poses: plan_margin_cm 0 and plan_margin
   * false). Both are the dynamic margin, braking or speeding up as the plan's margin_accel_ and
   * margin_decel_ have it, the seat where it is planned and where it is measured.
   */
  double plan_margin_cm = 0.0;
  bool plan_margin = false;
  double live_margin_cm = 0.0;
  Vec2d plan_x = Vec2d{};
  Vec2d live_x = Vec2d{};
};

/** What the executor counted, for the run stats and the log. */
struct ExecCounts {
  int holds = 0;
  int planned_stops = 0;
  /**
   * Ticks on which a forbidden set was off the ground, or a loaded wheel
   * was inside its window (both never planned).
   */
  int forbidden_ticks = 0;
  int window_ticks = 0;
  /**
   * The lifts that began on the plan's position and those that began
   * early on the time left; the lifts that were blocked at some point.
   */
  int lifts_on_position = 0;
  int lifts_on_time = 0;
  int lifts_blocked = 0;
  /** Lifts aborted while still near the ground (the margin fell). */
  int lifts_aborted = 0;
  /**
   * Ticks a hard braking cap bound (the command at it); the legs (bit per
   * leg) whose deadline set the speed on some tick.
   */
  int braking_ticks = 0;
  std::uint32_t deadline_legs = 0;
  /**
   * Actions (a lift, a plant, the level-in) that finished more than kLateActionSeconds later than
   * planned; holds on the measured margin; ticks the base was slowed for being off its planned
   * attitude; re-plans asked for (take_replan_ask).
   */
  int late_actions = 0;
  int margin_holds = 0;
  int attitude_slow_ticks = 0;
  int replan_asks = 0;
  /**
   * Finishing in place, wheels set down short of the plan's landing (WheelPlan::s_land): where they
   * were, the robot no longer travelling on to it.
   */
  int in_place_landings = 0;
  /**
   * The furthest the terrain monitor's probes found a surface off its plane (cm, signed), on which
   * plane (0 near, 1 far; kNone for none) and how far ahead of its wheel (cm); the furthest the
   * base was off its planned attitude once levelled in (deg).
   */
  double terrain_off_cm = 0.0;
  int terrain_off_plane = kNone;
  double terrain_off_ahead_cm = 0.0;
  double attitude_off_deg = 0.0;
  /**
   * The load caps (set_load_caps): ticks a support leg sat at its cap for a fifth of the frame or
   * more; caps taken off a sagging leg; ticks with no caps, the centre of mass outside the wheels
   * carrying.
   */
  int load_cap_bound_ticks = 0;
  int load_cap_releases = 0;
  int load_cap_off_ticks = 0;
  /**
   * The furthest a centre wheel's fore/aft command stood from the pose the plan stops in as a
   * planned stop's rest began (cm): the plan re-poses the centre wheels there at rest, so anything
   * of that re-pose walked before it was walked while the robot still rolled.
   */
  double repose_before_stop_cm = 0.0;
};

class Executor {
public:
  Executor();
  ~Executor();

  /**
   * Start running plan, made from In, from the robot as measure finds it. Each wheel off the ground
   * there (In.legs[i].off_ground) is Held, the rest Planted on the near surface. False, with why,
   * for a plan that is not valid or does not fit the input, or that inclines the base more than the
   * input's max_planned_tilt_deg anywhere (its total tilt).
   */
  bool begin(const PlannerInput &in, const CurbSchedule &plan, const ExecMeasure &measure,
             std::string &out_why);

  /**
   * A new plan for the crossing under way -- allowed only before any wheel has begun to cross (a
   * re-plan on the approach), and held to max_planned_tilt_deg as Begin holds one; the wheels keep
   * their states and the legs their commands.
   */
  bool adopt(const PlannerInput &in, const CurbSchedule &plan, std::string &out_why);

  /**
   * The crossing is over (done, faulted or aborted): is_running is false
   * until the next Begin. What it counted stays readable.
   */
  void end() { running_ = false; }

  /**
   * Work out each leg's load cap every tick (ExecCommand::leg_load_cap_n): how hard it may press
   * its wheel onto the ground, from the share of the weight it carries. Off by default -- dry runs
   * never cap; a controller turns it on for a crossing. Caps change no target.
   */
  void set_load_caps(bool on) { load_caps_ = on; }

  /**
   * One tick: the wheels' states, the legs' commands, the speed. The
   * level state's attitude loop and plane biases are run here.
   */
  void tick(const ExecMeasure &measure, LevelState &level, ExecCommand &out);

  /**
   * The command a 5-bar actually took (the linkage refused part of a
   * move): the tracker carries on from there.
   */
  void set_commanded(int leg, double x, double z);

  /**
   * A further cap on the speed (cm/s) from outside the plan -- the commit
   * point while the far side is unconfirmed; the largest double for none.
   */
  void set_external_cap(double cm_s) { external_cap_ = cm_s; }

  /**
   * The rider's stick (the controller's StickSpec), for the ticks from here on: the speed capped at
   * scale (0..1) of the plan's; and with paused, the stick not held forward, the robot braked to
   * rest at Deceleration -- the rate every planned pose keeps its margin under -- with no lift and
   * no level-in begun (fewer wheels are never up than the plan has), those under way finished, and
   * no hold made or timed: the robot is not waiting on the crossing. Scale 1, not paused (as Begin
   * leaves it): the plan's own. turn: how far the stick is to the side (-1..1, positive to the
   * right), which turns the robot where can_steer has it, and nowhere else. Finishing in place,
   * only the turn matters.
   */
  void set_operator(double scale, bool paused, double turn = 0.0);
  bool is_operator_paused() const { return operator_paused_; }

  /**
   * The robot may turn: every wheel is on the far side (planted, loading or being set down there)
   * or up and clear on its way over; finishing in place, once every wheel is down. False halted,
   * done, not running, or with steer_out_deg_per_sec 0.
   */
  bool can_steer() const;
  /** Turning, or turned too shortly ago for its heading to be held (ExecCommand::steering). */
  bool is_steering() const { return steering_; }
  /** The heading to hold (world, unit), and a point of the line along it the robot keeps to. */
  Vec2d get_heading() const { return going_back_ ? plan_.heading * -1.0 : plan_.heading; }
  const Vec2d &get_line_origin() const { return plan_.origin; }

  /**
   * Nothing left of the crossing needs the robot to travel: every wheel is on the far side
   * (planted, loading or being set down there) or off the ground past its window (Lifting or Clear,
   * landed_past_cm at DDown or on), over the far surface where it may be set down -- the rear
   * wheels, the last to cross, can touch down there, and clear of the edge all the way down with
   * the robot standing. False halted, done, or not running.
   */
  bool can_finish_in_place() const;
  /**
   * From the next tick, finish the crossing where the robot stands (see above): braked to rest, the
   * landings left made, the legs and the seat taken to the plan's end pose; Done there. Why is
   * logged. Latched until the next Begin. False, nothing changed, where can_finish_in_place is not
   * (true at once when already finishing in place).
   */
  bool finish_in_place(const std::string &why);
  bool is_finishing_in_place() const { return finish_in_place_; }

  /**
   * The robot may be sent the other way (turn_about): it stands, levelled in, a wheel has begun to
   * cross, and every wheel is on the ground or as far up as it goes there. Not once it may finish
   * where it stands (can_finish_in_place), or has been steered; nor halted or done.
   */
  bool can_turn_about() const;
  /**
   * From the next tick, the other way: back out of the crossing over the plan's own poses
   * (back_out.hpp), its rear wheels first, to stand where it came from, Done there in its drive
   * stance (at kBackOutSpeeds) -- or, going back already, on over the curb again. It is driven with
   * every check a crossing has, and the stick means what it does going forward (set_operator),
   * read the other way. False, and why, nothing changed, where can_turn_about is not, where there is
   * no such way back, or where a wheel that has just landed by the edge would not lift clear of it
   * again from there, or not with those that are up.
   *
   * Going back, what is measured of the robot and what it is sent (tick) are as ever, and so is what
   * is asked here of its heading, its attitude and its centre wheels; the plan, the wheels' surfaces
   * and windows, and how far it has come (get_plan, get_input, get_wheels, get_s) are those of the
   * crossing it is on now: seen from its other end, over the edge the other way.
   */
  bool turn_about(std::string &out_why);
  /** On its way back out. */
  bool is_going_back() const { return going_back_; }

  /**
   * Stop the crossing (an abort, or a fault outside the executor): from the next tick the robot is
   * braked to rest at Deceleration (twice that where a hard braking cap is already under the
   * command), never over the hard braking caps, every leg holding its target -- with plant_on_hold,
   * a lifted wheel over a surface set down on it where the robot then stands. Why is logged.
   */
  void halt(const std::string &why);
  /**
   * A runtime check faulted (the executor has halted itself), and why:
   * the check, the wheel, its state and the numbers.
   */
  bool has_fault() const { return fault_; }
  const std::string &get_fault_why() const { return fault_why_; }
  /**
   * The fault is about the robot itself -- near tipping, the base off its planned attitude, or what
   * is measured of it no number --
   * rather than the terrain, a leg or the time a step took: not one to try again on.
   */
  bool is_safety_fault() const { return fault_ && safety_fault_; }
  bool is_halted() const { return halted_; }
  /**
   * Halted and at rest: the command at 0, the chassis stopped, and every leg on the target the halt
   * left it (its command there, the leg where it was sent or stopped short of it on the ground) --
   * for kMinStopSeconds.
   */
  bool is_stopped() const { return stopped_; }
  /** Halted, and every leg on its target as of the last tick. */
  bool are_legs_home() const { return legs_home_; }
  /**
   * A re-plan a runtime trigger asks for before any wheel has begun to cross (taken once): why; how
   * far (cm; X near, Y far) each surface was found off its plane, to re-fit it by (0 where it was
   * not); and whether the heading held should be the chassis' own now (it turned from the plan's).
   * The re-planned crossing is handed over with Adopt; the re-fitted planes' biases are for the
   * caller to start again (LevelState::refitted). Taken only when a re-plan can be launched: one
   * left untaken is dropped by the next Adopt (it was against the planes that plan replaces).
   */
  struct ReplanAsk {
    std::string why;
    Vec2d refit_cm = Vec2d{};
    bool heading = false;
  };
  bool take_replan_ask(ReplanAsk &out);
  /** The stability margin measured on the last tick (cm). */
  double get_live_margin_cm() const { return live_margin_cm_; }

  /**
   * How far behind their commands (s) it takes the motors' profiles to run: their follower's delay
   * at the ticks' interval and jitter, as ExecMeasure has it set.
   */
  double follow_delay_seconds() const;

  bool is_running() const { return running_; }
  ExecPhase get_phase() const { return phase_; }
  const std::string &get_status() const { return status_; }
  double get_s() const { return s_; }
  /** The plan's fore/aft for the centre wheel on side where the robot is (cm). */
  double plan_centre_x(int side) const {
    return going_back_ ? -between(s_).x[1 - side] : between(s_).x[side];
  }
  double get_end_s() const { return s_end_; }
  double get_elapsed() const { return elapsed_; }
  const ExecCounts &get_counts() const { return counts_; }
  const ExecDiag &get_diag() const { return diag_; }
  const CurbSchedule &get_plan() const { return plan_; }
  const PlannerInput &get_input() const { return in_; }
  /** The planned attitude where the robot is (deg; pitch, roll). */
  Vec2d get_planned_attitude() const {
    return going_back_ ? planned_attitude_ * -1.0 : planned_attitude_;
  }
  /** The chassis origin's commanded world height (cm). */
  double get_base_command() const { return b_cmd_; }
  const std::vector<ExecWheel> &get_wheels() const { return wheels_; }
  /** The axle of the latest wheel event. */
  Axle get_latest_axle() const { return latest_axle_; }
  /** On the ground and carrying: Planted or Loading. */
  bool is_support(int leg) const;
  /**
   * Wheel leg down as wheel For's lift waits for it (For's must_be_down_mask): Planted -- or, where
   * its touchdown is enough (touch_suffices_mask, Curb.RearLiftAtCentreTouchdown), Loading on its
   * surface.
   */
  bool is_down_for(int leg, int For) const;
  /** The lines logged since the last call (moved out). */
  void take_log(std::vector<std::string> &out);
  /** The level-in has begun (Prepare or later). */
  bool has_level_in_begun() const { return level_in_begun_; }
  /**
   * Some wheel has left the ground for its crossing (or a held one has
   * been carried on): a re-plan is no longer possible.
   */
  bool has_crossing_begun() const;
  /**
   * Whether it can still stop with nothing of the robot over the edge: no wheel has begun to cross
   * but those the drive stance holds up already, which are on their way over by name
   * (has_crossing_begun) from the level-in on, well short of the edge.
   */
  bool can_stop_short() const;

private:
  /** tick, in the frame of the way it goes (is_going_back). */
  void tick_ahead(const ExecMeasure &measure, LevelState &level, ExecCommand &out);
  /**
   * The plan's values between its samples at travel SAt: chassis height, attitude, centre fore/aft
   * by side. Past a planned stop the robot leaves from where it re-posed to.
   */
  struct PlanAt {
    double b = 0.0;
    double pitch = 0.0;
    double roll = 0.0;
    double x[2] = {0.0, 0.0};
    double v = 0.0;
    double seat_x = 0.0;
  };
  PlanAt between(double s_at) const;
  /** Of between, the chassis' height alone, and a centre wheel's fore/aft: for a search along the
   *  plan. */
  double plan_height_at(double s_at) const;
  double plan_centre_x_at(int side, double s_at) const;

  /**
   * Where the robot is along the plan (s_), as this tick measures it -- steering out, with the plan
   * turned after it (follow_heading).
   */
  void find_place(const ExecMeasure &measure);
  /**
   * The rest of the plan along the heading the robot has now: its travel from here on is what the
   * robot travels along that heading, the windows of the wheels still up are what they are for it,
   * and s_ goes no further than the last of those wheels' landing lets it.
   */
  void follow_heading(const ExecMeasure &measure);
  /**
   * How much higher (cm) the chassis is at travel s_at of the turned plan than the plan had it: by
   * the far surface's own slope between the two places.
   */
  double turned_rise(double s_at) const;
  /** The turn the robot is sent at (yaw_cmd_), one tick of dt on toward what the stick asks. */
  void step_steer(const ExecMeasure &measure, double dt);
  /** Turned, the crossing may end: clear of the edge, or long enough at the end pose. */
  bool is_clear_of_edge();
  /** The least and the most it may turn at where it stands (rad/s; X at most 0, Y at least 0). */
  Vec2d steer_room(const ExecMeasure &measure) const;
  /**
   * Finishing in place, the pose the legs and the seat are taken to this tick, dt (s) on from the
   * last: the plan's at its end (SEnd) -- the chassis as high over the far surface where the robot
   * stands as the plan has it there, the seat where the plan ends it -- its attitude reached from
   * where the plan had it when the finish began (finish_attitude_) no faster than
   * tilt_rate_deg_per_sec. out_end_attitude: that end attitude (deg; pitch, roll).
   */
  PlanAt step_finish_pose(const ExecMeasure &measure, double dt, Vec2d &out_end_attitude);
  /**
   * Settling, into the drive stance the crossing finishes in (PlannerInput::finish): the wheels the
   * stance has off the ground lifted together once the robot, as measured with them up, stands at
   * least min_stability_margin inside the wheels left down.
   */
  void step_stance_lift(const ExecMeasure &measure, double dt);
  /**
   * A centre wheel's fore/aft to walk to: the finish stance's once every wheel is across (Settle)
   * -- or further forward, while the seat comes back, where that lets the stance's lifted wheels go
   * up or keeps them up (finish_centre_goal_) --, else plan_x.
   */
  double end_centre_x(double plan_x) const;
  /**
   * The plan's fore/aft for the centre wheel on side, its mean over the travel from half_cm short
   * of SAt to half_cm past it (cm): the plan's walk with its corners rounded
   * (Curb.WalkSmoothSeconds). Read no further than the next planned stop (walk_plan_at).
   */
  double mean_walk_at(int side, double s_at, double half_cm) const;
  /**
   * The plan's fore/aft for the centre wheel on side at SAt (cm), read no further than the next
   * planned stop the robot has not yet come to rest at (walk_plan_cap): the plan's fore/aft steps
   * there, by the re-pose it makes at rest, and a walk read ahead across the step -- by a mean
   * about the place, or looking for where the walk ends -- would begin that re-pose while the robot
   * still rolls.
   */
  double walk_plan_at(int side, double s_at) const;
  double walk_plan_cap() const;
  /** margin_without with both centre wheels dx (cm) further forward than they are measured. */
  double margin_with_centres_at(const ExecMeasure &measure, std::uint32_t without, double dx) const;
  /**
   * Every wheel the finish stance lifts is up at its height (or the lift has waited
   * kFinishLiftWaitSeconds on the margin with the seat and the centre wheels where the stance has
   * them: left to the hand-back).
   */
  bool stance_lifts_done() const;
  /**
   * The plan's speed at travel SAt (cm/s), read no nearer its origin (or the planned stop the robot
   * last rested at, SResume) than its first sample past it: a robot at or behind the origin of a
   * plan made at rest takes the speed the plan rises from rest at, not sample 0's rest.
   */
  double plan_speed_at(double s_at) const;
  /**
   * A lifting wheel still on the ground whose leg no longer rises as the servo lag model has it
   * once it has been lifting kUnloadSeconds (its servos' start), or that has been on the ground for
   * kUnloadStallFactor times kUnloadSeconds: stalled there, loaded.
   */
  bool is_lift_stalled_on_ground(int leg, const ExecMeasure &measure) const;
  /** Set up what each wheel's crossing needs from the plan (ZTop, SDrop). */
  void prepare();
  void set_state(int leg, WheelState state, const std::string &why);
  void log(const std::string &line);
  /**
   * The leg's support target (chassis z, cm): its wheel's contact on its
   * plane where the wheel will be a servo lag from now.
   */
  double support_target(int leg, const ExecMeasure &measure, const PlanAt &ahead, double ahead_m,
                        double preload, const Vec2d &bias) const;
  /**
   * The leg's swing target (chassis z, cm): at least world_z in the planned attitude and in the
   * measured one, over the chassis chassis_rise_cm higher than it stands now
   * (chassis_rise_to_window).
   */
  double swing_target(int leg, const ExecMeasure &measure, const PlanAt &ahead, double world_z,
                      double chassis_rise_cm = 0.0) const;
  /**
   * How much higher (cm) the chassis will stand when the lifted wheel leg reaches its window -- the
   * plan's height there, as far as it rises by then (Curb.LiftAtWindowHeight); 0 within its window,
   * for a chassis coming down, or off.
   */
  double chassis_rise_to_window(int leg) const;
  /**
   * The highest a lifted wheel must be carried (world, cm) now: ZTop until
   * its drop, then the profile 0.3 s ahead and the far surface's support.
   */
  double swing_world_z(int leg, const ExecMeasure &measure, double v) const;
  /** That, not let down while the stick is let go (ExecWheel::kept_z). */
  double kept_world_z(int leg, const ExecMeasure &measure, double world_z);
  /** Clamped to the leg's reach at fore/aft x (cm, chassis frame). */
  double clamp_to_reach(int leg, double x, double z) const;
  /**
   * Seconds (at the speeds the robot will run: the lesser of its own and the plan's, sample by
   * sample) until it has gone from where it is to travel SAt.
   */
  double seconds_to(double s_at) const;
  /**
   * The speed (cm/s) a lifting leg's command rises at: its plan's eased lift_speed, or faster where
   * that would leave it short of clear by its window; leg_speed for a lift not eased.
   */
  double eased_lift_speed(int leg, double target_z) const;
  /** Whether leg leg may lift now, and if not why. */
  bool lift_permit(int leg, const ExecMeasure &measure, const LevelState &level,
                   std::string &out_why, std::uint32_t *out_margin_set = nullptr) const;
  /**
   * The measured margin with without (bit per leg) off the ground too, and
   * With (bit per leg) on it.
   */
  double margin_without(const ExecMeasure &measure, std::uint32_t without,
                        std::uint32_t with = 0) const;
  /**
   * The legs as margin_without measures them: each wheel's centre and chassis x-z, its surface, and
   * whether it supports -- the supports but those in without, and those in With (on the far surface
   * once past the edge).
   */
  void measured_wheels(const ExecMeasure &measure, std::uint32_t without, std::uint32_t with,
                       SmallVector<Vec2d, kMaxPlanLegs> &out_xz,
                       SmallVector<MeasuredWheel, kMaxPlanLegs> &out_wheels) const;
  /**
   * The share of the weight (N) each wheel carries (min_norm_load_shares) on the supports but those
   * in without, and those in With; false where the centre of mass is outside them.
   */
  bool load_shares(const ExecMeasure &measure, std::uint32_t without, std::uint32_t with,
                   SmallVector<double, kMaxPlanLegs> &out_shares) const;
  /** This tick's load caps (set_load_caps) into Out. Changes no target. */
  void update_load_caps(const ExecMeasure &measure, ExecCommand &out, double dt);
  /** Last tick's load caps into Out (an early return keeps them in force). */
  void hold_load_caps(ExecCommand &out) const;
  /**
   * A centre wheel overloaded, by its motors' efforts
   * (Curb.LoadCapWalkHold; false with it off): carrying more than
   * 0.7 of the weight, or (count_cap) at its load cap for half the frame
   * -- left out for its loading timer: a loading wheel sits at its own
   * landing cap by design, and would never finish loading.
   */
  bool overloaded(int leg, const ExecMeasure &measure, bool count_cap) const;
  /**
   * The measured dynamic margin (cm) on the wheels now carrying the robot with the seat's pivot
   * held at seat_x (its crossing height, the platform's measured pitch); -1e9 with fewer than
   * three.
   */
  double seat_margin(const ExecMeasure &measure, double seat_x) const;
  /**
   * The margin measured with the without wheels off the ground and the
   * seat's pivot delta_x cm forward of where it is measured.
   */
  double seat_margin_without(const ExecMeasure &measure, std::uint32_t without,
                             double delta_x) const;
  /**
   * The least margin (cm) the plan's poses keep from now until wheel leg has taken load -- the
   * predicted airborne interval -- with it up, and every wheel landing late (up where the plan has
   * it down by now) still up until its landing work is done (predicted_lift_margin). The largest
   * double when no set differs from the plan's; out_at is the travel (S) of the least.
   */
  double predicted_margin(int leg, const ExecMeasure &measure, double &out_at) const;
  /** A runtime check faults: Why logged, the executor halted. safety: is_safety_fault. */
  void fault(const std::string &why, bool safety = false);
  /**
   * A measurement with something in it that is none -- no number, or one that is no robot's (a
   * sensor that gave nothing, a pose a mile away): that part of it is made of what was last
   * measured, gone on from by what was commanded since (stand_in). So the crossing goes on over a
   * reading or two, and a halt brakes and holds as any halt does. watch_measuring counts how long,
   * and faults: kUnmeasuredSeconds, or again and again (kUnmeasuredRecovery). (Followed on, a dead
   * sensor read as a robot exactly on its plan.)
   */
  const ExecMeasure &stand_in(const ExecMeasure &measure);
  /** The robot has a seat that is measured: not measured, it is lost, not a robot without one. */
  bool is_seat_due() const { return seen_.seat.valid || in_.model.seat.shifts(); }
  void watch_measuring(const char *lost, double dt);
  /**
   * The probes on the far side of the wheels that have crossed, taken from the ground each stands
   * on instead of from the plane: what is there for it to roll over.
   */
  void from_where_they_stand(std::span<TerrainProbe> probes) const;
  /** The halted executor's tick: the speed braked to rest, the legs to their targets. */
  void tick_halted(const ExecMeasure &measure, LevelState &level, ExecCommand &out, double dt,
                   bool wheels_measured);
  /**
   * The wheels' measured places this tick (distance past the edge, bottom
   * over its surface, leg rate).
   */
  void measure_wheels(const ExecMeasure &measure, const Vec2d &bias, double dt);
  /**
   * How much higher (cm) a lifted wheel is carried than the plan has it:
   * the higher surface's bias, where that is above its plane.
   */
  double swing_raise_cm(const LevelState &level) const;
  /**
   * A runtime trigger asks for a re-plan (before any wheel has begun to
   * cross; at most once every kReplanEveryCm of travel).
   */
  void ask_replan(const std::string &why, const Vec2d &refit_cm, bool heading = false);
  /**
   * The deadline cap (cm/s) of each lift still ahead; the largest double
   * with none. Names the wheel that binds.
   */
  double deadline_cap(const ExecMeasure &measure, int &out_leg) const;
  /**
   * A planted centre wheel's walk before its window (cm along the heading; positive aft, which
   * gives it that much more room than room_cm, the room it has where it stands): the plan's
   * fore/aft for it where it must be clear less its own now -- aft, only as far as it can walk
   * (center_shift_speed) while the chassis covers room_cm at the speed it has, and none while the
   * centre wheels hold their fore/aft for a late landing. 0 for any other wheel.
   */
  double walk_credit(int leg, const ExecMeasure &measure, double room_cm) const;
  /**
   * A planted centre wheel's room to its window (cm of travel along the heading) for its hard
   * braking cap: one_to_one_cm (taken 1:1 with the chassis) made the travel at which the wheel,
   * walking as walk_ahead has it -- a function of the travel, so on as the robot brakes -- reaches
   * its window (aft, more room, less kTouchMarginCm; forward, less). The 1:1 room while the centre
   * wheels hold their fore/aft. For a planted centre wheel, or a lifting one still on the ground
   * (to_cm: the room is to there past the edge -- its unloading room -- not to its window).
   */
  double walked_distance(int leg, const ExecMeasure &measure, double one_to_one_cm,
                         double to_cm = std::numeric_limits<double>::max()) const;
  /**
   * Centre wheel leg's fore/aft (chassis frame, cm; + forward) ahead_cm more travel on, less where
   * it is now -- at most what it can be, so the wheel is taken to reach any point ahead no later
   * than it can: the walk the plan has from its own point here on (a lag behind the plan's walk is
   * not walk to come; a wheel ahead of the plan's aft walk is taken to stay so), and forward at
   * least to the plan's fore/aft there. A leg off its servo lag model's fore/aft (by
   * kTrackingErrorCm), or more than kLagFreeCm off the plan's, is taken not to walk aft at all
   * (stalled, it would not).
   */
  struct WalkAhead {
    const Executor &executor;
    int side = 0;
    double x_now = 0.0;
    double x_here = 0.0;
    bool tracking = false;
    double operator()(double ahead_cm) const {
      return walk_ahead_cm(x_now, x_here, executor.plan_centre_x_at(side, executor.s_ + ahead_cm),
                           tracking);
    }
  };
  WalkAhead walk_ahead(int leg, const ExecMeasure &measure) const;
  /**
   * The highest the chassis origin may be commanded (world, cm) for support leg leg to still reach
   * its wheel's ground with its preload, leg_margin_ kept, in the attitude ahead; the largest
   * double when its reach is unknown.
   */
  double support_ceiling(int leg, const ExecMeasure &measure, const PlanAt &ahead, double ahead_cm,
                         const Vec2d &bias) const;
  /**
   * What is left of wheel leg's landing: the distance (cm, along the heading) until it may be set
   * down, then the seconds to set it down and load it.
   */
  void landing_work(int leg, const ExecMeasure &measure, double &out_gate,
                    double &out_seconds) const;
  /**
   * A landing wheel whose leg is at its reach: how far (cm of travel) until the plan's chassis has
   * come down by what its target lies beyond that reach; 0 when the plan does not bring it down
   * that far within kReachGateCm.
   */
  double reach_gate(int leg) const;
  /**
   * How far (cm) the chassis may come down below the plan's height here, every leg still reaching
   * (the plan's corridor, leg_margin_ kept); and the most a landing leg is short of its target
   * at its reach (cm, as of the last tick).
   */
  double reach_room() const;
  double reach_drop() const;
  /**
   * How far (cm, along the heading) a rising wheel may go before its rim, at the height it is now,
   * meets the terrain (not dilated); the largest double when it clears everything to its landing.
   */
  double touch_distance(int leg, const ExecMeasure &measure) const;
  /**
   * The hard braking caps (cm/s): each wheel that may not go into its
   * window (on the ground), or meet the terrain (rising).
   */
  double braking_cap(const ExecMeasure &measure, int &out_leg) const;
  /**
   * A rising wheel's deadline (cm/s): the fastest the chassis may go for its leg, rising as its
   * command and the servo lag take it (on the chassis as the plan raises it), to stay over its
   * clearance profile -- the plan's, less kProfileToleranceCm -- all the way to where it may land;
   * the largest double when it does at the speed commanded.
   */
  double lift_deadline(int leg, const ExecMeasure &measure) const;
  /**
   * A rising wheel's centre (world, cm) once the chassis has gone Ahead cm on at the speed it has:
   * its command rising towards where it is headed (a trapezoid, as high as its leg reaches on the
   * chassis as the plan raises it), the leg a servo lag behind. Steps on from the state in Sim
   * (start with Sim.started false).
   */
  struct Rise {
    bool started = false;
    double time = 0.0;
    double c = 0.0;
    double cv = 0.0;
    double h = 0.0;
    /** The time up to which it stays as it is. */
    double still_until = 0.0;
  };
  double predict_rise(int leg, const ExecMeasure &measure, double ahead, Rise &sim) const;
  /**
   * How fast (cm/s) corner leg's crank, turning at crank_rate_rad_s, moves
   * its leg at height z (its 4-bar table's slope there).
   */
  double crank_rise_cm_s(int leg, double z, double crank_rate_rad_s) const;
  /**
   * A lifting wheel still on the ground: what is left (s) of kUnloadSeconds since its lift began,
   * the time its leg is taken to stand before it rises (0 otherwise).
   */
  double unload_left(int leg) const;
  /**
   * The surfaces' biases (cm: near, far) for wheel leg: the far one no higher than the ground
   * traced under the wheel. The bias is one height for a whole surface, from what the traces and
   * the wheels on it have in common, and slow to be sure of; a wheel set down by it over ground a
   * few millimetres lower (kTouchCm and its preload under it) would be counted down in the air, and
   * the robot dropped onto it as the next wheel lifts.
   */
  Vec2d bias_under(int leg, const Vec2d &bias) const;
  /**
   * How far off its plane (cm, positive higher) the far surface is under wheel leg: as traced
   * there, and as much higher as all traces are low.
   */
  double ground_under(int leg) const;
  /**
   * How much lower than it is the ground is traced (cm; 0 or more): all wheels that carry the robot
   * on the far surface, two at least, stand that much over what is traced under them. A wheel is
   * pressed in no further for it, but not counted down by it. A camera a centimetre off
   * has the surface and every trace on it wrong alike; a wheel with load on it stands on the
   * ground, as one counted down in the air does not. (A robot that does not measure its legs' loads
   * has only the traces: 0.)
   */
  double traces_low_cm() const;
  /**
   * A landing wheel's target (chassis z, cm): its contact press_cm into the far surface from the
   * chassis as measured (moved on a servo lag along the plan's height) -- it carries nothing, so
   * the height the chassis rides at on the others' preloads does not move it. While the edge is
   * still under its rim (the robot let go, or creeping, as it began to land) it is kept
   * kLandingRimCm over it, and out_waits: it goes down as the robot goes on.
   */
  double planting_target(int leg, const ExecMeasure &measure, double ahead_cm, const Vec2d &bias,
                         double press_cm, bool *out_waits = nullptr) const;
  /**
   * How far (cm) the rim of a wheel over the far surface, its centre at centre (world), is over the
   * edge; none where the edge is not under it.
   */
  std::optional<double> rim_over_edge(int leg, const Vec3d &centre) const;
  /** Lowered from where it is with the robot standing, its rim goes past the edge all the way. */
  bool lands_clear(int leg) const;

  PlannerInput in_;
  std::unique_ptr<PlanModel> m_;
  CurbSchedule plan_;
  /** Going back, and the crossing it went back from: what it was planned from, and its plan. */
  bool going_back_ = false;
  /** The level-in was done as of the last tick. */
  bool levelled_ = false;
  PlannerInput in_ahead_;
  CurbSchedule plan_ahead_;
  /**
   * The seat's commanded pivot fore/aft (cm), from where it was measured
   * as the run began, stepped toward the plan's.
   */
  double seat_cmd_x_ = 0.0;
  /** How fast seat_cmd_x_ moved on the last tick (cm/s, + forward). */
  double seat_cmd_rate_ = 0.0;
  bool seat_cmd_ = false;
  /**
   * The seat is being held short of the plan's fore/aft: where it is sent the wheels now carrying
   * the robot would leave it under the live margin (logged on the change).
   */
  bool seat_held_ = false;
  /** The seat sent off its plan for a lift blocked on the margin. */
  bool seat_serving_ = false;
  /**
   * Until when (Elapsed, s) the chassis' steady offset is still being taken after the level-in: its
   * move may still be settling as the attitude first reads level.
   */
  double b_offset_until_ = -1.0;
  /** The chassis command a tick ago (cm), for whether it is steady. */
  double b_cmd_lag_prev_ = 0.0;
  /** The travel (cm) the centre wheels' fore/aft was last logged at. */
  double centre_logged_s_ = -1.0e9;
  /** The plan's seat fore/aft last logged (cm). */
  double seat_plan_logged_ = 1.0e9;
  std::vector<ExecWheel> wheels_;
  ExecCounts counts_;
  ExecDiag diag_;
  std::vector<std::string> pending_;
  bool running_ = false;
  /**
   * set_load_caps; and the centre of mass outside the wheels carrying was
   * logged (once an episode).
   */
  bool load_caps_ = false;
  bool load_caps_off_logged_ = false;
  ExecPhase phase_ = ExecPhase::APPROACH;
  std::string status_;
  double elapsed_ = 0.0;
  /**
   * The ticks' running length (s, each counted to at most
   * rammp::motion::kMaxInterpolationGapSeconds; 0 before the first).
   */
  double tick_dt_ = 0.0;
  /**
   * The ticks' interval and jitter, as the motors' follower measures its
   * commands' (follow_delay_seconds).
   */
  rammp::motion::CommandInterval tick_cadence_;
  /**
   * How long (s) a leg's servos take to start a move sent them: the motors' profiles' delay behind
   * their commands (follow_delay_seconds) and two of the servos' own lags to get going (the
   * tuning's less the command delay the controller put into it, PlannerInput::
   * command_delay_seconds).
   */
  double leg_start_seconds() const;
  /**
   * The fastest fore/aft walk (cm/s) leg l's hips allow with its height moving at height_rate_cm_s:
   * each hip's kHipRateShare of its greatest rate, less what the height turns it, over what a cm of
   * walk does; the largest double where nothing bounds it.
   */
  static double hip_walk_cm_s(const ExecLeg &l, double height_rate_cm_s);
  /**
   * How far (cm) the robot goes in a tick (tick_dt_ at the speed it has, at most kMaxTickLeadCm):
   * an action due on the plan's position is begun on the last tick short of it rather than the
   * first past it.
   */
  double tick_lead_cm() const;
  /**
   * Travel along the plan's heading from its origin (cm), and the speed
   * the robot is taken to have (cm/s).
   */
  double s_ = 0.0;
  double v_hat_ = 0.0;
  double v_cmd_ = 0.0;
  /**
   * It is speeding up again in the middle of the crossing, from a rest or let go by the rider
   * meanwhile (Curb.SetOffShare).
   */
  bool setting_off_ = false;
  /**
   * The commanded chassis origin height (world, cm); that command through the servo lag model; and
   * how far the chassis stood off it when the level-in was done (cm: the preloads and the servos'
   * sag).
   */
  double b_cmd_ = 0.0;
  double b_cmd_lag_ = 0.0;
  double b_offset_ = 0.0;
  Vec2d planned_attitude_ = Vec2d{};
  bool level_in_begun_ = false;
  /**
   * The level-in's first stage (the held corners set down) is over; and when its second began (s
   * since Begin): the support legs go from the stance to their level targets along an S-curve in
   * time (s_curve_share of the whole move, at ramp_rate_ / ramp_accel_ of it per second), over
   * ramp_span_, so that no leg moves faster than leg_speed / leg_acceleration and the base turns
   * (pitch and roll together) no faster than tilt_rate_deg_per_sec / tilt_accel_deg_per_sec2.
   */
  bool lowered_down_ = false;
  double level_ramp_from_ = -1.0;
  double ramp_rate_ = 1.0;
  double ramp_accel_ = 1.0;
  double ramp_span_ = 0.0;
  /**
   * The chassis command (BCmd, cm) as the ramp began: the ramp blends the
   * legs at that height (ramped_target), the rise since taken at once.
   */
  double b_cmd_ramp_ = 0.0;
  /**
   * The base's attitude (deg) low-passed over kRampAttitudeSeconds from
   * the run's first tick: what the level-in's ramp is sized from.
   */
  Vec2d ramp_attitude_deg_ = Vec2d{};
  bool ramp_attitude_ = false;
  /**
   * A support leg's target (chassis z, cm) ramp (0..1) of the way through the level-in's ramp from
   * stance_z to target, the chassis' rise since the ramp began (BCmd less b_cmd_ramp_) not ramped.
   */
  double ramped_target(int leg, double stance_z, double target, double ramp,
                       const PlanAt &ahead) const;
  /**
   * Where the crossing is done (S, cm): every wheel loaded on the far side, the rear tyres
   * finish_clearance past the edge, the centre wheels home, the plan's base back to level. And when
   * (s since Begin) the robot was first in Settle past it (-1 not yet): done once the base too is
   * back at the plan's attitude, or kDoneAttitudeWaitSeconds on.
   */
  double s_end_ = 0.0;
  double settled_at_ = -1.0;
  /** How long (s) the seat's command has been at its end and at rest, all else settled. */
  double seat_sent_for_ = 0.0;
  bool logged_base_wait_ = false;
  bool logged_seat_wait_ = false;
  /**
   * Settling into the finish stance: its lift waiting on the margin (logged once), for how long
   * with the seat and the centre wheels already there (s), and given up on.
   */
  bool logged_stance_wait_ = false;
  double stance_lift_waited_ = 0.0;
  bool stance_lift_given_up_ = false;
  /**
   * Settling into the finish stance: where the centre wheels are sent fore/aft (cm; with
   * finish_centre_goal_set_, else the stance's own) -- ahead of the stance while the seat is still
   * forward, so that the robot stands inside them and the rear corners with the stance's lifted
   * wheels up (Curb.FinishCentreLead).
   */
  double finish_centre_goal_ = 0.0;
  bool finish_centre_goal_set_ = false;
  bool logged_centre_lead_ = false;
  /** The next planned stop (sample), and whether the robot is resting at it (and since when). */
  int next_stop_ = kNone;
  bool dwelling_ = false;
  double dwell_for_ = 0.0;
  /**
   * The plan's speed is read no nearer than this (S, cm): its origin, or the last planned stop the
   * robot rested at -- the plan's sample there is at rest, and the robot leaves from it at the
   * speed the plan rises at.
   */
  double s_resume_ = 0.0;
  /** A hold under way. */
  bool holding_ = false;
  /** The centre wheels holding their fore/aft for a wheel landing late. */
  bool centres_held_ = false;
  /**
   * The chassis held under the plan's height for a wheel the plan has off
   * the ground that still carries, at its leg's reach (support_ceiling).
   */
  bool support_ceiling_ = false;
  /** The chassis brought down below the plan to a landing leg at its reach. */
  bool reach_lowering_ = false;
  double reach_lower_cm_ = 0.0;
  /** How far from its ends each leg stays (cm): leg_range_margin, or less (kLegMarginLeastCm). */
  double leg_margin_ = 0.0;
  double external_cap_ = std::numeric_limits<double>::max();
  /** The rider's stick (set_operator). */
  double operator_scale_ = 1.0;
  bool operator_paused_ = false;
  double operator_turn_ = 0.0;
  /**
   * Steering out: the turn commanded (rad/s), whether the robot turns or has only just stopped
   * turning, and for how long (s) the command has been at rest; where the robot was the tick before
   * (world xy); and, once it has turned at all, the line the plan was made along.
   */
  double yaw_cmd_ = 0.0;
  bool steering_ = false;
  double yaw_asked_at_ = 0.0;
  /** Its heading as seen (kSteerSeenSeconds), that so long ago (kSteerLookSeconds), and when. */
  Vec2d yaw_seen_ = Vec2d{};
  Vec2d yaw_was_ = Vec2d{};
  double yaw_was_at_ = 0.0;
  /**
   * The most it may still turn by what it was told (rad/s), to the left and to the right; and it
   * turned by more than that (what it is told is then 0 at once).
   */
  Vec2d yaw_told_ = Vec2d{};
  bool turns_on_its_own_ = false;
  /** Turned, when (s since begin) the robot came to the plan's end pose; -1 not yet. */
  double turned_end_at_ = -1.0;
  Vec2d was_xy_ = Vec2d{};
  bool turned_ = false;
  Vec2d planned_origin_ = Vec2d{};
  Vec2d planned_heading_ = Vec2d(1.0, 0.0);
  /** The level-in said to be waiting for the seat's height (ExecMeasure::seat_to_height). */
  bool seat_height_wait_said_ = false;
  /**
   * Finishing in place (FINISH_IN_PLACE), and the base's attitude the legs are taking it to
   * meanwhile (deg; pitch, roll), on its way from the plan's where the finish began to the plan's
   * end.
   */
  bool finish_in_place_ = false;
  /** ...at the end of the far side, where it is not turned with the rider's stick either. */
  bool at_far_end_ = false;
  Vec2d finish_attitude_ = Vec2d{};
  /**
   * Finishing in place: when (s since Begin) the robot was at rest with every wheel down and the
   * base's attitude command at the end (-1 not yet), and how long (s) from then Done waits for the
   * rest (kFinishInPlaceWaitSeconds).
   */
  double finish_sent_at_ = -1.0;
  double finish_wait_for_ = 0.0;
  /** How long (s) the drive command has been at 0. */
  double cmd_still_seconds_ = 0.0;
  /** What last held the robot under the plan's speed (logged when it changes), and when. */
  std::string slow_by_;
  double slow_at_ = -1.0;
  Axle latest_axle_ = Axle::FRONT;
  /** The 5-bar legs by side (-Y [0], +Y [1]). */
  int centre_[2] = {kNone, kNone};

  /**
   * The runtime checks (safety.hpp). A fault and its reason; halted (a fault or Halt), how
   * hard it brakes, at rest (and every leg on its target), and whether the halt's leg targets are
   * set.
   */
  bool fault_ = false;
  bool safety_fault_ = false;
  std::string fault_why_;
  bool halted_ = false;
  /** The last measurement, or what stood in for it (stand_in). */
  ExecMeasure seen_;
  /** What was not measured. */
  ReadingWatch reading_watch_;
  double halt_decel_ = 0.0;
  bool halt_set_up_ = false;
  bool stopped_ = false;
  bool legs_home_ = false;
  Persist at_rest_;
  /**
   * What is watched: the terrain off its planes, a surface's planted wheels all above it (near,
   * far), the base off its planned attitude, the measured margin (which holds the robot under
   * min_live_stability_margin_cm); and the margin measured this tick (cm).
   */
  TerrainWatch terrain_watch_;
  Persist planted_high_[2];
  AttitudeWatch attitude_watch_;
  MarginWatch margin_watch_;
  double live_margin_cm_ = 0.0;
  /** A clear wheel's rim too near the terrain: the robot stopped for it. */
  bool swing_stop_ = false;
  /**
   * When the level-in began (s since Begin; < 0 not yet), and its
   * planned time (s), for its watchdog.
   */
  double level_in_from_ = -1.0;
  /**
   * A re-plan asked for: why, the re-fit, and where it was last asked (S). The heading's turn from
   * the plan's logged after the crossing began.
   */
  bool replan_ask_ = false;
  ReplanAsk replan_;
  double replan_asked_at_ = -std::numeric_limits<double>::max();
  /**
   * How much higher (cm) lifted wheels are carried than the plan has
   * them this tick (swing_raise_cm).
   */
  double swing_raise_ = 0.0;
};

/** What the closed-loop dry run of the executor found. */
struct ExecDryRunResult {
  bool done = false;
  double seconds = 0.0;
  /**
   * The most a leg's command on the executor's first tick is off where
   * the leg's command was held before it began (cm).
   */
  double begin_leg_jump_cm = 0.0;
  /**
   * The least commanded speed once risen from rest, and the stops (2 cm/s
   * or less for 0.2 s) after first motion.
   */
  double min_speed_cm_s = 0.0;
  int stops = 0;
  ExecCounts counts;
  /**
   * The longest a hold lasted (s), counted as the controller counts it (step_hold_seconds: kept
   * while the stick pauses it). The controller faults a crossing whose hold outlasts
   * kHoldTimeoutSeconds; the dry run runs on, so one that reads done with this over that timeout
   * would not have been.
   */
  double max_hold_seconds = 0.0;
  /**
   * The least gap between a lifted wheel's rim and the analytic terrain inside its window (cm);
   * ticks with a wheel on the ground (as simulated) inside its window, or into the terrain.
   */
  double min_swing_clearance_cm = std::numeric_limits<double>::max();
  int keep_off_violations = 0;
  int into_terrain = 0;
  /**
   * Steering out (Executor::can_steer, ExecDryRunOptions::stick_turn): when the robot could first
   * turn (s; -1 never), how far it turned (deg, positive to its right), how fast it still turned at
   * the end (deg/s) and how far off the heading held it then was (deg); the least room a wheel that
   * stood on the far side had to the edge (cm: past it by half its width, and, down a curb, by its
   * rim); and the least margin sideways, pushed by its speed and its turn (cm).
   */
  double can_steer_at = -1.0;
  double turned_deg = 0.0;
  /** How often it was sent the other way (turn_about_at_cm), and why it last was not. */
  int turned_about = 0;
  std::string turn_refused;
  double final_yaw_rate_deg_s = 0.0;
  double held_heading_off_deg = 0.0;
  double min_far_edge_room_cm = std::numeric_limits<double>::max();
  double min_turn_margin_cm = std::numeric_limits<double>::max();
  /**
   * What the base is told of a turn: the most its rate changed (deg/s^2), the most it pushes the
   * robot sideways at the speed it is told (cm/s^2), and the most it is with the robot at rest, the
   * stick let go (deg/s).
   */
  double max_yaw_accel_deg_s2 = 0.0;
  double max_turn_push_cm_s2 = 0.0;
  double yaw_paused_deg_s = 0.0;
  /**
   * The hardest a centre wheel's fore/aft command changed its rate from one tick to the next
   * (cm/s^2), and the most one stood off the plan's fore/aft where the robot was (cm), from the
   * level-in's end to the last wheel across.
   */
  double max_centre_walk_accel_cm_s2 = 0.0;
  double max_centre_walk_off_cm = 0.0;
  /**
   * ...and the most one went past the span of fore/aft the plan's walk
   * has for its side over the whole crossing (cm; 0: never outside it).
   */
  double max_centre_walk_past_cm = 0.0;
  /**
   * Lifts begun before a wheel they wait on (must_be_down_mask) had taken load -- or, where its
   * touchdown is enough (touch_suffices_mask), had touched down (Executor::is_down_for).
   */
  int early_lifts = 0;
  /**
   * With the load caps on (ExecDryRunOptions::load_caps): ticks some leg had one; ticks a wheel's
   * cap broke its rule (a wheel in the air capped; a carrying or landing one, the shares solved,
   * under the floor); the most the carrying wheels' shares summed off the weight (N).
   */
  int load_cap_ticks = 0;
  int load_cap_rule_breaks = 0;
  double max_share_sum_err_n = 0.0;
  /**
   * Paused by the stick (ExecDryRunOptions::pause_at_travel_cm): lifts and level-ins begun
   * meanwhile, how far (cm) the robot went on from where it was let go, and how long (s) it then
   * stood at rest (under 0.5 cm/s). And the most a wheel in the air came down meanwhile (cm).
   */
  int begun_while_paused = 0;
  double paused_travel_cm = 0.0;
  double paused_rest_seconds = 0.0;
  double let_down_cm = 0.0;
  /**
   * Let go for good (ExecDryRunOptions::finish_in_place_at_travel_cm): where along the plan (cm)
   * the stick was let go (-1 never), where the executor took up finishing in place (-1 never), and
   * how far (cm) the robot went on from there. And where the robot ended along the plan (cm of
   * travel); and where along it the executor first could have finished in place
   * (Executor::can_finish_in_place; -1 never).
   */
  double let_go_at_cm = -1.0;
  double in_place_at_cm = -1.0;
  double in_place_travel_cm = 0.0;
  double final_travel_cm = 0.0;
  double can_finish_from_cm = -1.0;
  /** The least measured dynamic margin over the run (cm). */
  double min_margin_cm = std::numeric_limits<double>::max();
  /**
   * The margin after the run's first tick (cm), in the stance the robot is in; and the least once
   * it has been levelled in: the plan's own. (Under 0 too where no wheel carried it.)
   */
  double first_margin_cm = 0.0;
  double min_margin_level_cm = std::numeric_limits<double>::max();
  /**
   * When the level-in began (s; -1 never), and the most the seat's fore/aft command moved from its
   * first while the seat was on its way to the plan's height
   * (ExecDryRunOptions::seat_to_height_seconds; cm).
   */
  double level_in_begun_seconds = -1.0;
  double seat_shifted_to_height_cm = 0.0;
  /** How fast (cm/s) the seat's fore/aft command moved in the last tick: at Done, what it is stopped
   *  from by a drive mode that keeps the seat where it finds it. */
  double seat_last_cm_s = 0.0;
  /**
   * Ticks the plan had a margin of its own where the robot was (ExecDiag::plan_margin): in the
   * approach (the drive stance, not a planned pose: none), and after it.
   */
  int plan_margin_ticks_in_approach = 0;
  int plan_margin_ticks_after_approach = 0;
  /**
   * The level-in's ticks (ExecPhase::PREPARE) where the robot is at one of the plan's level-in
   * samples (ScheduleSample::approach: the drive stance or on its way from it, no planned pose),
   * and of those the ticks the plan was said to have a margin there (none should be).
   */
  int level_in_ticks_at_approach_samples = 0;
  int plan_margin_ticks_in_level_in = 0;
  /** The largest base tilt (deg) the support legs' errors give. */
  double max_tilt_deg = 0.0;
  /**
   * The fastest the base turned (deg/s, pitch and roll together, over
   * 0.3 s) while levelling in (Prepare).
   */
  double max_level_in_turn_deg_s = 0.0;
  /**
   * Per wheel: the furthest past the edge (cm) it was while it carried
   * load on the near surface (the lowest -- largest double for never).
   */
  std::vector<double> max_near_carry_past_edge_cm;
  /**
   * Where each wheel ended (its distance past the edge, cm), and the
   * chassis' speed then (cm/s).
   */
  std::vector<double> final_past_edge_cm;
  double final_speed_cm_s = 0.0;
  /** Where the executor has the crossing done (cm of travel along the plan). */
  double done_at_cm = 0.0;
  /** The lines worth reading (blocked lifts, holds), and every line the executor logged. */
  std::vector<std::string> notes;
  std::vector<std::string> log;
  /**
   * One line every trace_every ticks (ExecDryRunOptions): time, travel, speeds and caps, each
   * wheel's state, distance past the edge and leg error, the base's attitude.
   */
  std::vector<std::string> trace;
  ExecPhase end_phase = ExecPhase::APPROACH;
  /**
   * A runtime check faulted (or the run was halted), why, and when (s); the run then went on until
   * the robot was at rest (stopped) or for halt_run_seconds. The largest command decrease per
   * second while halted (cm/s^2: the braking), and the base's largest inclination from level over
   * the whole run and once halted (deg).
   */
  bool faulted = false;
  std::string fault_why;
  double fault_at = -1.0;
  bool halted = false;
  bool stopped = false;
  double halt_braking_cm_s2 = 0.0;
  double max_inclination_deg = 0.0;
  double halted_inclination_deg = 0.0;
  /**
   * Re-plans the run made on the executor's asks (take_replan_ask), and their reasons; the largest
   * error (cm) of a re-fitted surface's bias, on the tick a re-plan was adopted, against where that
   * surface truly lies off its new plane.
   */
  int replans = 0;
  std::vector<std::string> replan_why;
  double replan_bias_error_cm = 0.0;
  /**
   * What the first re-plan that found no crossing says, empty where every one did. The controller
   * brakes the robot to rest on one; this run goes on by the plan it has, so what becomes of it
   * from there is not what the robot does.
   */
  std::string replan_refused;
  /**
   * Per wheel, once halted: held where it met the ground on the halt, how far (cm) its leg's last
   * command lies below the leg's measured height when it was held -- how far it pressed into what
   * it met (-1 for a wheel never so held). And where each wheel's bottom ended over the world's
   * surface under it (cm; negative pressed in).
   */
  std::vector<double> halt_held_press_cm;
  std::vector<double> final_bottom_cm;
  /**
   * The base's attitude (deg; pitch, roll) when the run ended (at Done,
   * for a run that got there), and the plan's there.
   */
  Vec2d final_attitude_deg = Vec2d{};
  Vec2d final_planned_attitude_deg = Vec2d{};
  /**
   * The most (cm/s) a wheel's deadline held the target under the plan's own
   * speed there, crossing (Cross or Hold).
   */
  double max_deadline_under_plan_cm_s = 0.0;
};

/**
 * The live lift permit's look ahead (the predicted airborne interval): the least stability margin
 * (cm) the plan's poses keep from travel s until wheel leg has taken load again, with it up, and
 * each other wheel j up wherever the travel is short of up_until_s[j] (a wheel landing late, until
 * it is predicted down; the lowest double for none) -- only at the samples where those sets are not
 * the plan's own (there the plan's verification holds). The largest double where none differs;
 * out_at the travel (s) of the least.
 */
double predicted_lift_margin(const PlanModel &m, const CurbSchedule &plan, int leg, double s,
                             std::span<const double> up_until_s, double &out_at);
/**
 * A wheel landing late is taken to need this many times its planned
 * landing work to be down (predicted_lift_margin's up_until_s).
 */
constexpr double kLateWorkFactor = 1.5;

/** How the dry run disturbs the robot. */
struct ExecDryRunOptions {
  double dt = 1.0 / 120.0;
  /** The legs lag their commands by servo_lag_seconds times this. */
  double lag_scale = 1.0;
  /** The chassis follows its drive command with this lag (s). */
  double drive_lag = 0.15;
  /** Leg stall_leg's lift stops this far up (cm) from where it began. */
  int stall_leg = kNone;
  double stall_at_cm = 0.0;
  /**
   * Centre leg stall_x_leg's fore/aft stops where it is once its command has
   * walked stall_x_after_cm (cm) aft of the most forward it has been.
   */
  int stall_x_leg = kNone;
  double stall_x_after_cm = 0.5;
  /**
   * As the crossing begins every leg's height measures this much (cm) off where its command holds
   * it -- settled under load while the plan was made -- its servo lag model on the command.
   */
  double begin_off_cm = 0.0;
  /**
   * The legs (bit per leg) whose plant -- going down onto the far surface --
   * lags slow_plant_scale times as much as the rest.
   */
  std::uint32_t slow_plant_legs = 0;
  double slow_plant_scale = 1.0;
  /** A trace line every this many ticks; 0 for none. */
  int trace_every = 0;
  double max_seconds = 60.0;
  /**
   * The robot begins this far (cm) along the plan's heading from where the
   * plan was made (negative: behind it, as a robot that rolled back).
   */
  double start_travel_cm = 0.0;

  /**
   * The world as it is, where it is not as planned: each surface this far (cm; X near, Y far) above
   * the plane the plan has; and a ridge ridge_height_cm high and ridge_width_cm wide along the
   * edge, its near side ridge_past_edge_cm past it. The robot stands and rolls on this; the
   * executor plans and acts on the plan's terrain.
   */
  Vec2d true_offset_cm = Vec2d{};
  /** ...and the far one slopes by so much more (rise over run, world xy), about the edge point. */
  Vec2d true_far_gradient = Vec2d{};
  double ridge_height_cm = 0.0;
  double ridge_past_edge_cm = 0.0;
  double ridge_width_cm = 4.0;
  /**
   * The executor's probes (ExecMeasure::probes) of the world as it is: every one, or only the one
   * under each wheel (probe_ahead false), or none (probes false: the terrain monitor, landing trace
   * and swing clearance blind).
   */
  bool probes = true;
  bool probe_ahead = true;
  /**
   * The centre legs' hips as the executor is told them (ExecLeg:: hip_turn_per_cm_x and
   * kHipMaxAccel, the same for both; zero: none, as a leg that is no 5-bar).
   */
  Vec2d centre_hip_turn_per_cm_x = Vec2d{};
  Vec2d centre_hip_max_accel = Vec2d{};
  /**
   * The base's measured attitude is off by this (deg; pitch, roll) from
   * kick_at_seconds on (a slip, a bump the model does not have).
   */
  double kick_at_seconds = -1.0;
  Vec2d kick_deg = Vec2d{};
  /**
   * Halt the executor (an abort) at this time (s; < 0 never), or once the
   * robot has gone this far along the plan (cm; the largest double never).
   */
  double halt_at_seconds = -1.0;
  double halt_at_travel_cm = std::numeric_limits<double>::max();
  /**
   * Once halted, the run goes on until the robot has been at rest for
   * stopped_run_seconds, or for halt_run_seconds in all (s).
   */
  double halt_run_seconds = 5.0;
  double stopped_run_seconds = 0.5;
  /**
   * The rider's stick (Executor::set_operator): let go once the robot has gone this far along the
   * plan (cm; the largest double never), and held forward again pause_seconds later; the rest of
   * the time held at stick_scale of its travel.
   */
  double pause_at_travel_cm = std::numeric_limits<double>::max();
  double pause_seconds = 0.0;
  double stick_scale = 1.0;
  /**
   * How far the stick is to the side at time (s) (-1..1, positive to the right; none: straight), as
   * StickGate::get_turn has it; and how much of the turn it is told to the robot makes (its wheels
   * slip).
   */
  std::function<double(double time, const Executor &executor)> stick_turn;
  double yaw_share = 1.0;
  /**
   * How fast (deg/s) the base turns on its own on top of that, wherever its heading is not held
   * (ExecCommand::steering), from the first turn it is told on: its wheels slip, a drive fails.
   */
  double yaw_drift_deg_s = 0.0;
  /** The stick's share of the plan's speed once the robot can steer (less than 0: stick_scale). */
  double stick_scale_steering = -1.0;
  /**
   * The robot sent the other way (Executor::turn_about): the stick let go once it is this far along
   * the plan (cm), and the robot, at rest, sent back; let go again this far along the way back (its
   * own S), and sent on over the curb; and so on.
   */
  std::vector<double> turn_about_at_cm;
  /**
   * The stick let go for good once the robot has gone this far along the plan (cm; the largest
   * double never), as the controller's stick then has it (rammp::curb::decide_stick): paused until
   * the executor may finish in place (can_finish_in_place) with the stick let go for
   * finish_in_place_confirm_seconds (StickSpec's), then finishing in place -- and from there held
   * forward again, which changes nothing.
   */
  double finish_in_place_at_travel_cm = std::numeric_limits<double>::max();
  double finish_in_place_confirm_seconds = 0.0;
  /**
   * A re-plan the executor asks for (take_replan_ask) is made, from the robot as it stands then on
   * the plan's terrain re-fitted, and adopted, as the controller does -- replan_delay_seconds later
   * (planned in the background: 50-150 ms on the move), if no wheel has begun to
   * cross by then.
   */
  bool replan = true;
  double replan_delay_seconds = 0.0;
  /**
   * The executor works out the load caps (Executor::set_load_caps); the
   * kinematic robot takes no notice of them.
   */
  bool load_caps = false;
  /**
   * The legs' loads read (ExecLeg::load_n): this much (N) for each cm the
   * ground holds a leg above where its servos have it. 0: not read.
   */
  double load_n_per_cm = 0.0;
  /**
   * A load read that is not there (N): of every wheel being set down, from where it could be taken
   * for the ground (landing_tolerance_cm over its surface), for this long (s) -- and on, taken to
   * be down by it, whatever holds it up.
   */
  double false_load_n = 0.0;
  double false_load_seconds = 0.0;
  /** ...and from the start of its way down, however high that is. */
  bool false_load_high = false;
  /**
   * The seat's platform measures this far (deg) nose-up of where it is held -- a linkage sagged
   * under its load -- so the rider's mass stands aft of where the plan has it.
   */
  double seat_pitch_off_deg = 0.0;
  /** What is measured made otherwise than it is before the executor has it, at time (s): readings
   *  lost, a sensor that is off. None: as it is. */
  std::function<void(ExecMeasure &measure, const Executor &executor, double time)> mismeasure;
  /**
   * The robot as it is, where its masses are not as planned (a heavier rider, one sat further
   * back): the run's least margin (ExecDryRunResult::min_margin_cm) is taken of it, while the
   * executor goes on by the model it was given. Null: that model.
   */
  const RobotModel *true_model = nullptr;
  /** Who makes the re-plans the executor asks for on the way; null: who made the plan (its planner,
   * by name), or per_wheel_planner. */
  const CurbPlanner *planner = nullptr;
  /**
   * The seat on its way to the plan's height for the run's first this many seconds
   * (ExecMeasure::seat_to_height), and starting this far (cm) fore/aft of where the plan begins it.
   */
  double seat_to_height_seconds = 0.0;
  double seat_start_off_cm = 0.0;
};

/**
 * The executor closed round a kinematic robot: legs following their commands with the servo lag,
 * the chassis following the drive command with drive_lag, its height and attitude from the support
 * legs (a rigid base fitted to them by least squares), lifted wheels kept out of the analytic
 * terrain. Checks every tick that no wheel on the ground is in its window (a support wheel, or one
 * lifting that still carries load), lifted wheels clear the terrain inside it, and counts what the
 * executor counts. The world may differ from the plan's terrain (true_offset_cm, a ridge): the
 * robot stands on the world, and the executor's probes trace it. A fault (or Halt, halt_at_seconds)
 * is run on until the robot is at rest; a re-plan it asks for is made and adopted as the controller
 * does (replan).
 */
ExecDryRunResult exec_dry_run(const PlannerInput &in, const CurbSchedule &plan,
                              const ExecDryRunOptions &options = ExecDryRunOptions());

/**
 * Where a seat command at x (cm) that moves at rate (cm/s, + forward) comes to rest when it is
 * slowed at accel (cm/s^2) from this tick (dt, s) on: what a seat that is to stay where it is is
 * sent toward, so that its easing (the executor's: its speed changed by accel dt a tick at most,
 * slowed in time to stop on what it is sent toward) brings it to rest, rather than its command
 * stopping in one tick with half the robot's mass on it. Without an easing (accel or dt 0 or less):
 * X.
 */
double seat_rest_at(double x, double rate, double accel, double dt);

/**
 * How far (cm, + forward; 0: nowhere better) a seat at x, within range (x aft end, Y forward end),
 * is sent for a lift blocked on the margin: toward the side that raises the margin
 * (margin_at(offset from x); now is margin_at(0)), the least move that reaches floor, or the best
 * there is up to the end of its reach. Within a probe (1 cm) of an end of its reach, that end is
 * still somewhere to go.
 */
double seat_serve_move(double x, const Vec2d &range, double floor, double now,
                       const std::function<double(double)> &margin_at);

} // namespace rammp::curb
