// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Curb/RammsCurbLevel.h"
#include "Curb/RammsCurbPlanner.h"
#include "Curb/RammsCurbRobotModel.h"
#include "Curb/RammsCurbSafety.h"
#include "Curb/RammsCurbSchedule.h"
#include "Curb/RammsCurbSpeedLaw.h"
#include "RammsCurbNegotiationTypes.h"
#include "RammsMotionProfile.h"
#include "Templates/UniquePtr.h"

/**
 * The per-wheel gait's executor, as plain C++: a measurement in, leg and
 * drive commands out, every tick -- so that it can be dry-run on a made-up
 * robot (RammsCurb::ExecDryRun) as well as driven by the controller. Not
 * reflected, not exported.
 *
 * It runs a plan (RammsCurb::PlanCrossing) in the chassis travel S the robot
 * has measured along the plan's heading, each wheel on its own state machine:
 *
 *   Planted  on the surface it started on, or has landed on; carrying.
 *   Lifting  its lift has begun: when the plan has it begin (S reaches its
 *            SLiftStart), or sooner when the robot runs ahead of the plan and
 *            its window is no more than its lift's lead away -- and only when
 *            the wheels it must not be off the ground before are planted
 *            (MustBeDownMask), the set off the ground with it is one the plan
 *            has (and never a forbidden one), the robot as measured now, with
 *            that set removed, stands at least MinLiveStabilityMarginCm inside
 *            its wheels braking and speeding up, the centre wheels are within
 *            PermitToleranceCm of their planned fore/aft, and the base has been
 *            levelled in, the chassis within PermitToleranceCm of its
 *            commanded height, and -- where a wheel is still up past where the
 *            plan has it down, or this one lifts ahead of the plan -- the
 *            plan's poses over the time this wheel will be up stand at least
 *            MinStabilityMargin inside the wheels left on the ground (the
 *            predicted airborne interval; where the sets off the ground are
 *            the plan's own, its verification holds). Otherwise its lift is
 *            blocked, and says why. A lift still within AbortWithinCm of the
 *            ground when the margin measured with it up falls under the floor
 *            is aborted: the wheel is Planted again.
 *   Clear    measured over the most its clearance profile asks over its
 *            window, less ClearToleranceCm: from here no braking cap holds it.
 *   Planting past its window (its measured distance past the edge), going
 *            down onto the far surface.
 *   Loading  touched down -- its bottom within TouchCm of the surface, or its
 *            leg stopped above where the servo lag model has it -- and taking
 *            load for LoadSeconds (the attitude loop's integral held). Its
 *            command joins the carrying legs' with their lead over their servo
 *            lag (the chassis moving), so it does not trail them.
 *   Held     off the ground in the stance the robot drove up in: carried on
 *            to its window if the plan holds it up from the start, else set
 *            down during the level-in, before the other legs move -- and loaded
 *            where it touched down, in that stance, not in the plan's pose.
 *
 * Legs are commanded a servo lag ahead along the plan, from the robot as it
 * is measured: a support leg puts its wheel's contact on the plane under its
 * own wheel (the near one until it has landed, the far one after), where the
 * wheel will be a servo lag from now, the chassis at the plan's height and
 * attitude, turned by the attitude loop; a lifted leg carries its wheel at
 * least as high as its clearance profile asks over its window, and as high as
 * it asks 0.3 s ahead, in the chassis' planned attitude or its measured one,
 * whichever needs more; each 5-bar walks to the plan's fore/aft. Every leg's
 * command is a trapezoid at LegSpeed and LegAcceleration towards its target.
 *
 * The speed: the plan's a little ahead (its own braking and speeding up are
 * in it), capped by each lift's deadline -- the speed at which the wheel
 * reaches its window just as the work in front of its lift is done (the
 * wheels its lift waits for to land and load, the centre wheels to walk into
 * place, the lift itself) -- and by a late level-in, a planned stop, and the
 * centre wheels or chassis lagging the plan; ramped at Acceleration and
 * Deceleration. Then the hard braking caps, the only terms that reach zero:
 * climbing, no wheel that is not yet clear goes into its window; descending,
 * no loaded wheel on the high side does -- each braked allowing for the
 * chassis running a drive lag behind its command, and braked at up to twice
 * Deceleration only when the command is more than 2 cm/s over its cap.
 *
 * A lift still on the ground is loaded: descending, it may come no nearer the
 * drop edge than the edge itself while its leg rises as the servo lag model
 * has it (unloading), and no nearer than its window once it has stalled there.
 *
 * The level-in takes the support legs from the drive stance to their level
 * targets along an S-curve in time whose rate and acceleration keep every leg
 * within LegSpeed / LegAcceleration and the base's turn within
 * TiltRateDegPerSec / TiltAccelDegPerSec2; the attitude loop and the level
 * check start once it is complete.
 *
 * A robot that stands behind the plan's origin (it rolled back after the plan
 * was made) reads the plan's speed from the origin on: it drives up to the
 * plan rather than resting at its first sample.
 *
 * A landing leg at its reach waits on the chassis, which the plan brings down
 * with travel; when the robot is held back meanwhile (a lift waiting on that
 * landing), the chassis comes down to the leg at once instead, within the
 * plan's corridor -- a wait that would otherwise never end. Conversely, a
 * wheel the plan has off the ground that still carries (its lift waiting on
 * a late landing) holds the chassis no higher than its leg reaches on the
 * ground: the plan's height there is for it up.
 *
 * Phases: Approach (the drive stance, legs held), Prepare (the level-in),
 * Cross (wheel events), Hold (braked to wait: a blocked lift, a wheel's
 * deadline or braking cap, the centre wheels lagging, the far side
 * unconfirmed, the measured margin under MinLiveStabilityMarginCm, a lifted
 * wheel too near the terrain -- not the plan's own speed, a planned stop or
 * the level-in), Settle (every wheel on the far side, rolling on until the
 * rear tyres are FinishClearance past the edge and the legs are where the
 * plan ends them -- or, given the drive stance the crossing finishes in
 * (FPlannerInput::Finish), in that stance: the centre wheels walked to its
 * fore/aft, the seat at its pivot, the wheels it has off the ground lifted
 * once the robot as measured stands inside the others), Done; Halted (a
 * fault or Halt: stopping).
 *
 * Finishing in place (FinishInPlace: the rider let go once nothing left needs
 * the robot to travel -- every wheel across, or off the ground past its window
 * over the far surface): the robot is braked to rest as a pause brakes it, and
 * the rest of the crossing is made where it stands rather than along the plan.
 * The wheels still up are set down where they are (their landing no longer
 * waits on the plan's position). From the first tick -- not only once they
 * are down -- the chassis goes to the plan's end height over the far surface
 * and the base to its end attitude (no faster than TiltRateDegPerSec), and
 * the seat to its end, each at its own rate: the chassis must come down for
 * a landing leg at its reach (along the plan, the travel would bring it
 * down), and the end pose is the drive stance's, every wheel on one plane, so
 * the base turns towards level over the wheels that carry it. That pose,
 * with a wheel still up, is not one the plan verified: the live margin and
 * attitude checks guard it, as everywhere (a margin under its floor, or the
 * base off its attitude, faults). Only the centre wheels' walk home waits for
 * every wheel to be down (the plan's end has them all down). Done there, as
 * at the plan's end, once the robot is at rest with every wheel loaded on the
 * far side, the commands have reached that pose (the chassis and the support
 * legs within SettleTolerance of theirs) and the legs, the seat and the base
 * have followed -- or, whatever is not there, FinishInPlaceWaitSeconds after
 * the commands could have got there (logged). The runtime checks run on
 * throughout; no lift, hold or planned stop is made, and the stick no longer
 * moves the robot (SetOperator).
 *
 * The runtime checks (RammsCurbSafety.h), every tick once the crossing runs:
 *
 *  - the terrain monitor: traces ahead of and under each wheel
 *    (FExecMeasure::Probes) against the planes the crossing was planned on.
 *    A probe further than TerrainMismatchCm off its surface faults ("terrain
 *    not as detected"); a surface the probes find off its plane, while too
 *    few wheels stand on it to say, is taken up by its bias (within
 *    MaxPlaneBiasCm); before any wheel has begun to cross, one more than
 *    ReplanTerrainCm off asks for a re-fit and a re-plan (TakeReplanAsk).
 *    Once a wheel has begun to cross (too late to re-plan), a surface further
 *    off than a bias takes up (MaxPlaneBiasCm, if under TerrainMismatchCm)
 *    faults.
 *    Every wheel planted on a surface standing more than TerrainMismatchCm
 *    above it faults too. A lifted wheel is carried as much higher as the
 *    higher surface's bias puts it;
 *  - the landing check: a wheel touching down more than LandingToleranceCm
 *    above its surface (its leg stopped by something above it: the lip, a
 *    thing lying there; or pressing on it, FPressWatch) faults; one finding
 *    no ground within it under its surface (the trace under it) is lifted
 *    clear again and faults;
 *  - the attitude: the base more than AttitudeFaultDeg off the plan's attitude
 *    (AttitudeErrorDeg, an inclination) for AttitudeFaultSeconds faults, half
 *    of that slows the robot to half the plan's speed;
 *  - the live margin: measured under MinLiveStabilityMarginCm, the robot holds
 *    (no new lift, a lift still near the ground set down again, landings
 *    finish, braked at half Deceleration); under MarginFaultCm it faults;
 *  - swing clearance: a clear wheel's rim nearer than SwingFaultCm the
 *    terrain the traces find under it, inside its window, stops the robot;
 *    still there after SwingFaultSeconds, it faults;
 *  - watchdogs: a leg LegErrorFaultCm off its servo lag model for
 *    LegErrorFaultSeconds, a climb's lift, a landing's plant or the level-in
 *    taking ActionTimeoutFactor times its planned time plus
 *    ActionTimeoutExtraSeconds -- each faults, naming the wheel;
 *  - re-plan triggers before any wheel has begun to cross (TakeReplanAsk):
 *    the heading ReplanYawDeg off the plan's, a wheel's window ReplanWindowCm
 *    off where the plan has it, a surface off its plane (above). After, a
 *    re-plan is not possible: the heading that far off faults.
 *
 * A fault halts the executor (as Halt does): the speed ramps down at
 * Deceleration -- twice that where a hard braking cap was already under the
 * command (an imminent collision) -- never over the braking caps, to rest;
 * every leg keeps the target it had (the attitude loop's integral held), a
 * wheel that found no ground goes back up clear, and with bPlantOnHold a
 * lifted wheel over a surface, not inside its window, is set down on it where
 * the robot then stands at least MinLiveStabilityMarginCm inside its wheels.
 * But no landing leg presses on into what it has met: a wheel being set down
 * whose landing faulted, or that meets the ground while halted (on its
 * surface, its leg stopped above the servo lag model, or pressing the robot
 * up), is held where it met it, PlantProbeCm in (its preload for one set down
 * on hold); a wheel taking its load presses no more than its preload from
 * where it stands. The halt is over (IsStopped) once the robot is at rest and
 * every leg is on its target.
 */
namespace RammsCurb
{
	/** A hold lasting longer than this (s) faults the crossing. */
	constexpr double HoldTimeoutSeconds = 5.0;
	/** The lift's permits: the centre wheels within this (cm) of their planned
	 *  fore/aft. */
	constexpr double PermitToleranceCm = 1.5;
	/** A lift whose wheel is still within this (cm) of the ground is aborted
	 *  (the wheel Planted again) when the measured margin with it up falls
	 *  AbortHysteresisCm under MinLiveStabilityMarginCm. */
	constexpr double AbortWithinCm = 1.0;
	constexpr double AbortHysteresisCm = 0.25;
	/** Lifting is Clear this far (cm) under the most the profile asks. */
	constexpr double ClearToleranceCm = 0.3;
	/** A wheel's bottom this near (cm) its surface has touched down; its leg
	 *  stopped above where the servo lag model has it (or the model at its
	 *  target, or pressing on the ground) counts only with its bottom within
	 *  the tuning's LandingToleranceCm (and TerrainToleranceCm) -- the band
	 *  the landing check faults above, so that every landing stopped short of
	 *  its surface is either a touchdown or a fault. */
	constexpr double TouchCm = 0.3;
	/** A centre wheel in the air at its landing is walked aft no further than
	 *  keeps it this far (cm) past the end of its window until it sets down. */
	constexpr double LandGateSlackCm = 0.5;
	/** A 5-bar this far (cm) off its fore/aft lag model is trailing its
	 *  commands (its motors behind), well over TrackingErrorCm: a landing it
	 *  stops short of then is not one held up by something under the wheel. */
	constexpr double XBehindCm = 1.0;
	/** A centre wheel landing walks aft no faster than its plan walks it and
	 *  this (cm/s): it comes down standing all but still over the ground, and
	 *  its command still gets the servo lag's lead on the plan (with less, a
	 *  held wheel trailed its plan by that lag as the rear corner lifted, and
	 *  the lift was blocked). */
	constexpr double LandingWalkSlackCmS = 10.0;
	/** A set-down has begun once its leg has come down this much (cm) from the
	 *  highest it was since the set-down was sent, or once the servos have had
	 *  their start (FExecutor::LegStartSeconds): until then a leg not yet
	 *  descending is not one held up by something under its wheel. */
	constexpr double PlantBegunCm = 0.4;
	/** The load of a wheel being set down says that it is down (Ramms.Curb.LoadTouchN) once it has been there for this long (s): a
	 *  frame of the curb runner's, three at 60 a second. A jolt of the leg, read as load for less, is not the ground. */
	constexpr double LoadTouchSeconds = 0.05;
	/** How fast the executor's running tick time (FExecutor::TickDt) follows
	 *  each tick's: the share of the difference taken per tick. */
	constexpr double TickDtSmoothing = 0.25;
	/** The most (cm) an action is begun ahead of the plan's position for the
	 *  tick it falls in (FExecutor::TickLeadCm). */
	constexpr double MaxTickLeadCm = 3.0;
	/** The share of a 5-bar's hip motors' speed its commands may ask of them
	 *  (FExecLeg::HipMaxRate): the rest is the model's slack. */
	constexpr double HipRateShare = 0.9;
	/** Over how long (s) the attitude the level-in's ramp is sized from is
	 *  taken (FExecutor::RampAttitudeDeg): a braking pitch of a moment is not
	 *  the base's tilt. */
	constexpr double RampAttitudeSeconds = 0.3;
	/** Half the span (cm) a corner's crank slope is taken over
	 *  (FExecutor::CrankRiseCmS). */
	constexpr double CrankSlopeCm = 0.25;
	/** A leg stopped this much (cm) above where the servo lag model has it,
	 *  going down, has met the ground. */
	constexpr double StallCm = 0.4;
	/** A leg going down slower than this (cm/s, measured, filtered over
	 *  StallFilterSeconds) has stopped: one merely slower than the lag model
	 *  is still on its way. */
	constexpr double StallSpeedCmS = 1.0;
	constexpr double StallFilterSeconds = 0.05;
	/** How far ahead (cm of travel) ReachGate looks for the plan's chassis to
	 *  come down to a leg at its reach. */
	constexpr double ReachGateCm = 40.0;
	/** A chassis brought down to a landing leg at its reach goes this much
	 *  (cm) further, so that the leg can press its wheel down. */
	constexpr double ReachDropExtraCm = 0.3;
	/** Once the leg has landed the chassis is let go back to the plan's height
	 *  no faster than this (cm/s). */
	constexpr double ReachReleaseCmS = 2.0;
	/** A swing leg looks this far ahead (s) along its clearance profile. */
	constexpr double SwingAheadSeconds = 0.3;
	/** The plan's speed is taken this far ahead (s, at the speed measured): the
	 *  chassis' lag behind its command. */
	constexpr double SpeedAheadSeconds = 0.15;
	/** A lift waiting on a landing keeps this much time in hand (s). The
	 *  planner's gap caps keep none (a lift begins as the wheel it waits on has
	 *  taken load), so a larger margin here held the robot under the plan's
	 *  speed at every hand-off; the lift's permit, not this, keeps the order. */
	constexpr double ExecGapMarginSeconds = 0.03;
	/** A rising wheel's deadline asks it to be no further than this (cm) under
	 *  its clearance profile (which keeps SwingClearance over the dilated lip):
	 *  more than the planner's own 0.25, so that a rise a little slower than
	 *  the planner timed it (the chassis sagging under its command) does not
	 *  hold the robot under the plan's speed; the hard braking cap, not this,
	 *  keeps the wheel off the curb. */
	constexpr double ExecProfileToleranceCm = 0.75;
	/** A rising wheel's hard cap stops it this far (cm) short of where its rim
	 *  would meet the terrain, which is marched for every this far (cm). */
	constexpr double TouchMarginCm = 0.5;
	constexpr double TouchStepCm = 0.5;
	/** A wheel down short of its window: its hard cap stops it this far (cm)
	 *  short, so a stop braked onto the window's edge lands outside it. */
	constexpr double StopShortCm = 0.1;
	/** A robot standing this near (cm) short of a lift's position, braked to wait
	 *  for that lift, begins it: the wheel's braking cap (StopShortCm, and
	 *  TouchMarginCm for its walk) may stop it so with nothing left to wait for. */
	constexpr double HeldShortCm = 1.0;
	/** A walking centre wheel's room for its braking cap is looked for this far
	 *  (cm of travel) past where the wheel would meet its window 1:1. */
	constexpr double WalkedSearchCm = 40.0;
	/** A rising leg further than this (cm) from where the servo lag model has
	 *  it is not taken to rise as the model does (a lifted leg carries nothing,
	 *  so it follows the model closely): its cap is its window, as on the
	 *  ground. */
	constexpr double TrackingErrorCm = 0.5;
	/** The chassis this far (cm) off its commanded height is logged. */
	constexpr double ChassisOffCm = 1.5;
	/** A late level-in brakes the robot to rest this far (cm) short of the
	 *  first lift's start. */
	constexpr double LevelInStopShortCm = 1.0;
	/** The crossing is done no sooner than where the plan's base is back within
	 *  this (deg, its inclination) of level: a tilted plan eases out over its
	 *  last samples, and done short of that the base was still inclined. */
	constexpr double DonePlanTiltDeg = 0.05;
	/** And no sooner than the base measured within this (deg, pitch and roll
	 *  each) of the plan's attitude there -- the legs carry the base round a
	 *  servo lag and more behind the plan -- waiting for that, rolling on in
	 *  Settle, at most DoneAttitudeWaitSeconds. */
	constexpr double DoneAttitudeToleranceDeg = 0.75;
	constexpr double DoneAttitudeWaitSeconds = 1.5;
	/** Finishing in place, how long (s) Done waits -- once the robot is at rest
	 *  with every wheel down, the base's attitude command at the end, and the
	 *  rest of the finish's commands have had the time their own rates need --
	 *  for the commands, the legs, the seat and the base to be where the
	 *  crossing ends, before it ends it as it stands (logged). */
	constexpr double FinishInPlaceWaitSeconds = 2.0;
	/** Finishing in place with no speed measured (FExecMeasure::bSpeedValid
	 *  false), the robot is taken to be at rest once its command has been at 0
	 *  this long (s): the drive's lag (DriveLagSeconds) and room. */
	constexpr double UnmeasuredRestSeconds = 0.5;

	/** The time it takes a loaded wheel to come off the ground once its lift
	 *  begins (s): a descent's deadline. A lift still on the ground after
	 *  UnloadStallFactor times this has stalled there, whatever the lag model
	 *  says. */
	constexpr double UnloadSeconds = 0.15;
	constexpr double UnloadStallFactor = 3.0;
	/** A landing wheel is set down this far (cm) into its surface (no further
	 *  than its preload), just to touch; Loading presses the rest of its
	 *  preload in over the load time. */
	constexpr double PlantProbeCm = 0.3;
	/** At touchdown a landing leg's command is moved on by the lead the
	 *  carrying legs' commands have over their servo lag models (the chassis'
	 *  motion through the lag), at most this far (cm) either way. */
	constexpr double TouchdownLeadMaxCm = 4.0;
	/** Emergency braking (twice Deceleration) only above a braking cap by more
	 *  than this (cm/s). */
	constexpr double EmergencyOverCmS = 2.0;
	/** The commanded speed under this (cm/s) is a hold (when no planned stop
	 *  asks for it), and over this plus 1 the hold is over. */
	constexpr double HoldSpeedCmS = 2.0;
	/** The chassis this much faster (cm/s) than its command -- the command as
	 *  the chassis can follow it (RunawayLagSeconds: the drive's lag and half
	 *  the speed's measuring window) -- or rolling back faster than
	 *  RollBackCmS, for this long (s), runs away: nothing on the ground drives
	 *  it (on a slope, with its driven wheels lifted). */
	constexpr double RunawayCmS = 15.0;
	constexpr double RollBackCmS = 5.0;
	constexpr double RunawaySeconds = 0.4;
	constexpr double RunawayLagSeconds = 0.3;
	/** What the runaway watch found (RunawayStep). */
	enum class ERunaway : uint8
	{
		None,
		/** RunawayCmS faster than the command as the chassis can follow it. */
		Ahead,
		/** Rolling back faster than RollBackCmS. */
		Back,
	};
	/**
	 * One tick of the runaway watch: FollowedCmS (the command as the chassis
	 * can follow it: through RunawayLagSeconds) moved on towards CommandCmS,
	 * and Seconds the time the chassis has been running away -- MeasuredCmS
	 * more than RunawayCmS over FollowedCmS (where bAheadArmed), or rolling
	 * back faster than RollBackCmS (where bBackArmed). Which of the two once
	 * that has lasted more than RunawaySeconds (rolling back first), else
	 * None. Seconds starts again from 0 on a tick with neither.
	 */
	ERunaway RunawayStep(double& FollowedCmS, double& Seconds, double CommandCmS, double MeasuredCmS, bool bAheadArmed, bool bBackArmed,
		double Dt);
	/** A leg's command within this (cm) of its target has caught up. */
	constexpr double ExecCaughtUpCm = 0.05;
	/** v_track: the centre wheels or the chassis this far (cm) off the plan
	 *  begin to slow the robot, and it is at its least LagSlowCm further. */
	constexpr double LagFreeCm = 1.0;
	constexpr double LagSlowCm = 4.0;
	/** The least speed (cm/s) v_track slows to, as a fraction of the plan's. */
	constexpr double LagSlowFraction = 0.25;

	/** Whether a centre leg follows its command, for WalkAheadCm: its fore/aft
	 *  XNow within TrackingErrorCm of its servo lag model's (LagX, where it has
	 *  one: bLagX) and within LagFreeCm of the plan's here (XHere). */
	inline bool WalkTracking(double XNow, double XHere, bool bLagX, double LagX)
	{
		return (!bLagX || FMath::Abs(XNow - LagX) <= TrackingErrorCm) && FMath::Abs(XNow - XHere) <= LagFreeCm;
	}

	/** A centre wheel's fore/aft (chassis frame, cm; + forward) some travel on,
	 *  less where it is now (XNow) -- at most what it can be, so the wheel is
	 *  taken to reach any point ahead no later than it can -- with the plan's
	 *  fore/aft here XHere and there XThere. Following its command (bTracking,
	 *  WalkTracking): the walk the plan has from its own point here on (a lag
	 *  behind the plan's walk holds or shrinks as the robot brakes, so it is
	 *  not walk to come; a wheel ahead of the plan's aft walk may stay so), and
	 *  forward as far as the plan's there. Not following it (stalled): no walk
	 *  aft at all, and forward as far as the plan's there. */
	inline double WalkAheadCm(double XNow, double XHere, double XThere, bool bTracking)
	{
		return bTracking ? XThere - FMath::Min(XNow, XHere) : FMath::Max(0.0, XThere - XNow);
	}

	/** A walking wheel's room to its window (cm of travel): the least travel A
	 *  (every TouchStepCm, up to OneToOneCm + WalkedSearchCm) at which it,
	 *  PastEdgeCm past the edge now and Walk(A) further forward then, comes to
	 *  WindowCm (Cos the heading's share along the edge normal); TouchMarginCm
	 *  less where that is past OneToOneCm (the room taken 1:1). */
	double WalkedRoomCm(double PastEdgeCm, double WindowCm, double Cos, double OneToOneCm, TFunctionRef<double(double)> Walk);

	/** Whether a robot held at rest at travel S (cm) waits for a lift planned at
	 *  LiftS that it comes no nearer to: within HeldShortCm of it, and what
	 *  stops it that wheel's own braking cap (bItsCap, CapCmS). */
	inline bool IsHeldShortOfLift(double S, double LiftS, bool bItsCap, double CapCmS)
	{
		return bItsCap && CapCmS < HoldSpeedCmS && S < LiftS && S + HeldShortCm >= LiftS;
	}

	/** Where the executor is: the controller's phase. */
	enum class EExecPhase : uint8
	{
		/** Driving up in the drive stance, the legs held. */
		Approach,
		/** The level-in. */
		Prepare,
		Cross,
		/** Braked and waiting: a lift is blocked. */
		Hold,
		Settle,
		Done,
		/** Stopping on a fault or Halt: braked to rest, the legs holding their
		 *  targets. */
		Halted,
	};

	/** The term of the speed law that set the target speed. */
	enum class EExecTerm : uint8
	{
		/** The plan's own speed: its rise from rest, its braking into a planned
		 *  stop. */
		Plan,
		/** A wheel's deadline (FExecDiag::DeadlineLeg). */
		Deadline,
		/** The level-in the plan has the robot make (or a late one). */
		LevelIn,
		/** The centre wheels lagging their walk. */
		Track,
		/** Braking onto, or resting at, a planned stop. */
		PlannedStop,
		/** The cap from outside the plan (the commit point while the far side is
		 *  unconfirmed). */
		External,
		/** The base off its planned attitude: half the plan's speed. */
		Attitude,
		/** The measured margin under MinLiveStabilityMarginCm: a hold. */
		Margin,
		/** A clear wheel's rim too near the terrain under it: a hold. */
		Swing,
		/** The rider's stick (FExecutor::SetOperator): held part way, that share of
		 *  the plan's speed; not held forward, a stop. */
		Operator,
	};

	const TCHAR* ExecPhaseName(EExecPhase Phase);
	const TCHAR* WheelStateName(ERammsCurbWheelState State);
	const TCHAR* ExecTermName(EExecTerm Term);

	/** One leg, as measured this tick. */
	struct FExecLeg
	{
		/** The wheel centre (world, cm). */
		FVector WheelWorld = FVector::ZeroVector;
		/** The wheel centre in the chassis frame (x-z, cm): a 4-bar's from its
		 *  crank, a 5-bar's from its hips. */
		FVector2D XZ = FVector2D::ZeroVector;
		/** Where the servo lag model has the leg's height (cm, chassis frame),
		 *  under the commands sent; and a 5-bar's fore/aft (bLagX). */
		double LagZ = 0.0;
		double LagX = 0.0;
		bool   bLagX = false;
		bool   bValid = false;
		/** A 5-bar's hips at its commanded pose: how far each turns (rad, A and
		 *  B) per cm of the wheel's fore/aft and per cm of its height there, and
		 *  each motor's MaxVelocity (rad/s; 0 where unbounded, or for any other
		 *  leg). The walk takes what speed the height's own move leaves them
		 *  (FExecutor's centre walk). */
		FVector2D HipTurnPerCmX = FVector2D::ZeroVector;
		FVector2D HipTurnPerCmZ = FVector2D::ZeroVector;
		FVector2D HipMaxRate = FVector2D::ZeroVector;
		/** Each of those motors' MaxAcceleration (rad/s^2; 0 where unbounded, or
		 *  for any other leg): how hard its profile lets its setpoint change
		 *  its rate. A command that changes its own harder is not followed: the
		 *  motor's setpoint falls behind it, by a different time on each hip,
		 *  and the wheel leaves the path the two commands describe together
		 *  (HipWalkAccelCmS2). */
		FVector2D HipMaxAccel = FVector2D::ZeroVector;
		/** What its motors put out over the last frame (ReadLegEfforts):
		 *  the load its wheel carries, through its leg (N; bLoad: read), and
		 *  the most of the frame a motor of it sat at the load cap sent it. */
		double	  LoadN = 0.0;
		bool	  bLoad = false;
		double	  CapBoundShare = 0.0;
		FVector2D TauMeanNm = FVector2D::ZeroVector;
	};

	/**
	 * How hard (cm/s^2) a 5-bar's fore/aft command may change its rate for
	 * neither hip's command to change its own harder than Share of that
	 * motor's MaxAcceleration (FExecLeg::HipMaxAccel over what a cm of walk
	 * turns the hip, HipTurnPerCmX). 0: nothing bounds it (no hip with a
	 * limit, Share 0 or less, or any other leg).
	 */
	double HipWalkAccelCmS2(const FExecLeg& L, double Share);

	/**
	 * One tick of a command that follows a target, within a rate and a change
	 * of rate: Cmd (moving at Rate, per second) toward a target that stood at
	 * TargetWas a tick ago and stands at Target now, moving no more than
	 * MaxStep this tick and changing its rate no harder than Accel. It closes
	 * on the target and then moves with it (RammsMotion::StepTowardMoving);
	 * where the target stops or turns back it passes it by its own stopping
	 * distance and comes back, rather than stopping or turning in one tick.
	 * StopAt, where given: where the target's way ends as far as the caller
	 * can see (where it will stop, or turn back) -- the command then goes no
	 * faster than it can stop there, and arrives at rest instead of passing
	 * it. MaxStep 0: held -- brought to rest at Accel. Accel 0 or less: the
	 * step toward Target within MaxStep alone, as a command with no such
	 * bound.
	 *
	 * What it is for: a leg's command made of two motors' (a 5-bar's fore/aft
	 * through its two hips). Each motor follows its own command within its
	 * own acceleration; a command that starts, stops or turns back in one
	 * tick leaves each hip behind by a different time, and for that long the
	 * wheel is off the line the command meant -- higher or lower than its
	 * height's command, which on a leg that carries the robot tips it.
	 */
	void ShapedStep(double& Cmd, double& Rate, double TargetWas, double Target, double MaxStep, double Accel, double Dt, const double* StopAt = nullptr);

	/**
	 * The mean of Walk (a plan's value against travel, cm) over the travel
	 * from HalfCm short of SAt to HalfCm past it, by the trapezoid rule over
	 * steps of StepCm at most: a plan that is a line between its samples,
	 * with its corners rounded where they stand. (Where Walk steps -- a plan's
	 * fore/aft at a planned stop -- the mean walks across the step: the
	 * caller keeps the step out of what Walk gives, FExecutor::WalkPlanAt.)
	 * Along a straight stretch it
	 * is the plan's own value; about a corner it lies inside the corner, by a
	 * quarter of HalfCm times the change of slope at most; it never leaves
	 * the range the plan has over the stretch. HalfCm 0 or less: Walk(SAt).
	 */
	double MeanAbout(TFunctionRef<double(double)> Walk, double SAt, double HalfCm, double StepCm);

	/** The robot, as measured this tick. */
	struct FExecMeasure
	{
		/** Simulated seconds since the last tick. */
		double Dt = 0.0;
		/** The chassis: its origin over the ground (world xy), its origin's world
		 *  height, its horizontal heading (unit), its frame, its attitude (deg:
		 *  pitch nose up, roll +Y side up). */
		FVector2D	  OriginXY = FVector2D::ZeroVector;
		double		  OriginZ = 0.0;
		FVector2D	  Forward = FVector2D(1.0, 0.0);
		FChassisFrame Frame;
		FVector2D	  AttitudeDeg = FVector2D::ZeroVector;
		/** The chassis' speed along its heading (cm/s), and whether that spans
		 *  its whole window. */
		double			 SpeedCmS = 0.0;
		bool			 bSpeedValid = false;
		TArray<FExecLeg> Legs;
		/** The seat as measured (bValid false on a robot without one). */
		FMeasuredSeat Seat;
		/** The seat still on its way to the height the plan holds its pivot at
		 *  (FRammsCurbSeat::bHoldRiderHeight: taken over at another, walked to the
		 *  plan's at its shift speed). Until it is there the level-in does not
		 *  begin -- nor, with it, any lift -- and the seat's fore/aft stays where
		 *  it is: the plan's steps all run with the seat where the plan has it. */
		bool bSeatToHeight = false;
		/** The terrain traced this tick ahead of and under each wheel (at
		 *  ProbeAheadCm along Forward from its centre), for the terrain
		 *  monitor, the landing check and swing clearance; none: those checks
		 *  see nothing (and do not act). */
		TArray<FTerrainProbe> Probes;
	};

	/** What to command this tick. */
	struct FExecCommand
	{
		/** Each leg's wheel-centre height (cm, chassis frame) and a 5-bar's
		 *  fore/aft (cm; a 4-bar's is its table's at that height). */
		TArray<double> LegZ;
		TArray<double> LegX;
		/** The drive speed (cm/s). */
		double DriveSpeed = 0.0;
		/** The seat's pivot fore/aft (cm, chassis frame) to hold it at, toward
		 *  the plan's; meaningful on a robot whose seat shifts. */
		double SeatX = 0.0;
		/** The most each leg may press its wheel onto the ground (N; 0: no
		 *  cap), and the share of the robot's weight it was worked out from
		 *  (N): FExecutor::SetLoadCaps. */
		TArray<double> LegLoadCapN;
		TArray<double> LegLoadShareN;
	};

	/** One wheel's crossing, live. */
	struct FExecWheel
	{
		ERammsCurbWheelState State = ERammsCurbWheelState::Planted;
		/** The surface it stands on or is headed for: 0 near, 1 far. */
		int32 Plane = 0;
		/** Off the ground in the drive stance, set down in the level-in (rather
		 *  than held up to its window). */
		bool bLower = false;
		/** Lifted into the drive stance the crossing finishes in (Held, at the
		 *  stance's height: FPlannerInput::Finish), every wheel being across. */
		bool bStanceUp = false;
		/** Measured this tick: its centre's distance past the edge (cm), and its
		 *  bottom over the surface it follows (cm; RawBottomCm over its plane,
		 *  BottomCm over the plane and its bias). */
		double PastEdgeCm = 0.0;
		double BottomCm = 0.0;
		double RawBottomCm = 0.0;
		/** Its centre's distance past the edge once set down on the far plane
		 *  (cm): a corner's fore/aft moves with its leg's height, as the plan's
		 *  landing position has it. */
		double LandedPastCm = 0.0;
		/** Its leg's command: height (and its rate, the trapezoid) and, for a
		 *  5-bar, fore/aft (cm). */
		double CmdZ = 0.0;
		double CmdVz = 0.0;
		double CmdX = 0.0;
		/** The fore/aft command's own rate (cm/s), and where its target stood
		 *  the tick before (bWalkToWas: it was walked then): the walk within
		 *  its hips' acceleration (ShapedStep; Ramms.Curb.HipAccelWalk). */
		double CmdVx = 0.0;
		double WalkToWas = 0.0;
		bool   bWalkToWas = false;
		/** Where the leg's command is headed this tick (cm, chassis frame). */
		double TargetZ = 0.0;
		/** How much higher than it stands the chassis TargetZ was taken over
		 *  (a lifted wheel aimed for its window: ChassisRiseToWindow); 0 for any
		 *  other target. */
		double TargetRiseCm = 0.0;
		/** The last tick a lift stood at the height it was aimed at (Elapsed):
		 *  the lift watchdog times it from then, so one aimed higher at once
		 *  (the stick let go) has its time to get up there. */
		double AtAimAt = 0.0;
		/** The attitude loop's share (cm), while it supports; and the tilt of the
		 *  plane that best fits the support legs' preloads, taken out (cm): the
		 *  preloads share the load out among the legs, but do not tilt the base. */
		double AttitudeDz = 0.0;
		double PreloadTiltDz = 0.0;
		/** The most its clearance profile asks over its window (world, cm) along
		 *  the plan, and where (S) its drop to the landing begins. */
		double ZTop = 0.0;
		double SDrop = 0.0;
		/** Its lift is blocked, and why (logged once per reason). */
		bool	bBlocked = false;
		FString BlockedWhy;
		/** Blocked on the margin the robot would stand with: the wheels that
		 *  would then be off the ground (a mask; 0: not blocked on that). The
		 *  seat is sent for where that set leaves the margin
		 *  (Ramms.Curb.SeatServesBlockedLift). */
		uint32 BlockedMarginSet = 0;
		/** When its state last changed (s since Begin), and how long it has
		 *  been Loading (s). */
		double Since = 0.0;
		double Loading = 0.0;
		/** Its leg's command when the level-in's second stage began (cm), and
		 *  where it was sent at its last touchdown (cm). */
		double StanceZ = 0.0;
		double TouchZ = 0.0;
		/** A centre wheel's fore/aft command when the level-in's second stage
		 *  began (cm): its walk to the plan's eased along the level-in's ramp
		 *  from there (Ramms.Curb.LevelInWalkRamp). */
		double StanceX = 0.0;
		/** A centre wheel in the air walked ahead of the plan's fore/aft to where
		 *  its 5-bar reaches its swing's top (Ramms.Curb.LiftReachWalk), this
		 *  tick; and that it has been in this crossing (logged once; until it
		 *  lands it trails its own command, not the plan's). */
		bool bReachWalk = false;
		bool bReachWalked = false;
		/** A centre wheel's fore/aft target this tick, before its walk's per-tick
		 *  caps (cm; the run log's "to"). */
		double WalkTo = 0.0;

		/** Its leg's measured height last tick, and its rate (cm/s, filtered). */
		double MeasZ = 0.0;
		double MeasVz = 0.0;
		bool   bMeasZ = false;
		/** The highest its leg was measured (cm) since its state last changed:
		 *  a set-down has begun once the leg is PlantBegunCm under it. */
		double PlantTopZ = 0.0;
		/** Its target last tick lay beyond its leg's reach (clamped to it), and by
		 *  how much (cm): a leg at its reach neither meets its target nor presses
		 *  its wheel down -- going down a step, it waits on the chassis to come
		 *  down to it. */
		bool   bReachClamped = false;
		double ReachDeficitCm = 0.0;

		/** The runtime checks' clocks: its leg off its servo lag model, its rim
		 *  too near the terrain inside its window, landing above its surface,
		 *  finding no ground, pressing on the ground. How long it has been
		 *  Planting other than at its reach (s). Its action logged late; it
		 *  found no ground and goes back up clear (on a halt); its window's
		 *  drift from the plan logged. */
		FPersist	LegError;
		FPersist	SwingLow;
		FPersist	LandHigh;
		FPersist	NoGround;
		FPersist	LoadTouch;
		FPressWatch Press;
		double		PlantingFor = 0.0;
		bool		bLateLogged = false;
		bool		bRelift = false;
		bool		bDriftLogged = false;
		/** Its landing faulted (set down above its surface, pressing on it, or
		 *  overrunning its plant): on the halt its leg is held where it
		 *  stopped. Halted: a landing wheel held where it met the ground
		 *  (bHaltHeld), pressed no further into it than HaltPressCm (cm), and
		 *  its leg's measured height then (cm, chassis frame). */
		bool   bLandFault = false;
		bool   bHaltHeld = false;
		double HaltPressCm = 0.0;
		double HaltHeldAtZ = 0.0;

		/** Its load cap (SetLoadCaps): the share of the weight it carries -- or,
		 *  landing, will -- with the others as stiff as it (N), the most its leg
		 *  may press with (N; 0 none), how long its leg has sagged over its
		 *  command against the cap (s), and that the cap was taken off for it
		 *  (until it next lifts or lands). Standing off its surface (by
		 *  Ramms.Curb.LoadCapOffSurfaceCm): left out of the shares. */
		double LoadShareN = 0.0;
		double LoadCapN = 0.0;
		double CapSagFor = 0.0;
		bool   bCapReleased = false;
		bool   bOffSurface = false;
		/** Its walk aft held for its load (Ramms.Curb.LoadCapWalkHold), logged
		 *  (once a state). */
		bool bWalkHoldLogged = false;
	};

	/** Why the speed is what it is, as of the last tick (cm/s; the largest
	 *  double for a cap that did not apply), and the wheel each cap is for. */
	struct FExecDiag
	{
		double Plan = 0.0;
		double Deadline = 0.0;
		int32  DeadlineLeg = INDEX_NONE;
		double Braking = 0.0;
		int32  BrakingLeg = INDEX_NONE;
		double LateLevel = 0.0;
		double Track = 0.0;
		double Target = 0.0;
		/** The term that set Target. */
		EExecTerm TargetBy = EExecTerm::Plan;
		double	  Command = 0.0;
		/** The chassis off its commanded height (cm, the steady offset taken out). */
		double ChassisOffCm = 0.0;
		/** The margin the plan has here, and the one measured (cm); the centre
		 *  wheels' fore/aft, planned and measured (cm; -Y side, +Y side). The
		 *  plan has no margin of its own in the level-in (its samples there are
		 *  the drive stance's, not planned poses: PlanMarginCm 0 and bPlanMargin
		 *  false). Both are the dynamic margin, braking or speeding up as the
		 *  plan's MarginAccel and MarginDecel have it, the seat where it is
		 *  planned and where it is measured. */
		double	  PlanMarginCm = 0.0;
		bool	  bPlanMargin = false;
		double	  LiveMarginCm = 0.0;
		FVector2D PlanX = FVector2D::ZeroVector;
		FVector2D LiveX = FVector2D::ZeroVector;
	};

	/** What the executor counted, for the run stats and the log. */
	struct FExecCounts
	{
		int32 Holds = 0;
		int32 PlannedStops = 0;
		/** Ticks on which a forbidden set was off the ground, or a loaded wheel
		 *  was inside its window (both never planned). */
		int32 ForbiddenTicks = 0;
		int32 WindowTicks = 0;
		/** The lifts that began on the plan's position and those that began
		 *  early on the time left; the lifts that were blocked at some point. */
		int32 LiftsOnPosition = 0;
		int32 LiftsOnTime = 0;
		int32 LiftsBlocked = 0;
		/** Lifts aborted while still near the ground (the margin fell). */
		int32 LiftsAborted = 0;
		/** Ticks a hard braking cap bound (the command at it); the legs (bit per
		 *  leg) whose deadline set the speed on some tick. */
		int32  BrakingTicks = 0;
		uint32 DeadlineLegs = 0;
		/** Actions (a lift, a plant, the level-in) that finished more than
		 *  LateActionSeconds later than planned; holds on the measured margin;
		 *  ticks the base was slowed for being off its planned attitude; re-plans
		 *  asked for (TakeReplanAsk). */
		int32 LateActions = 0;
		int32 MarginHolds = 0;
		int32 AttitudeSlowTicks = 0;
		int32 ReplanAsks = 0;
		/** Finishing in place, wheels set down short of the plan's landing
		 *  (FWheelPlan::SLand): where they were, the robot no longer travelling
		 *  on to it. */
		int32 InPlaceLandings = 0;
		/** The furthest the terrain monitor's probes found a surface off its
		 *  plane (cm, signed), on which plane (0 near, 1 far; INDEX_NONE for
		 *  none) and how far ahead of its wheel (cm); the furthest the base
		 *  was off its planned attitude once levelled in (deg). */
		double TerrainOffCm = 0.0;
		int32  TerrainOffPlane = INDEX_NONE;
		double TerrainOffAheadCm = 0.0;
		double AttitudeOffDeg = 0.0;
		/** The load caps (SetLoadCaps): ticks a support leg sat at its cap for a
		 *  fifth of the frame or more; caps taken off a sagging leg; ticks with
		 *  no caps, the centre of mass outside the wheels carrying. */
		int32 LoadCapBoundTicks = 0;
		int32 LoadCapReleases = 0;
		int32 LoadCapOffTicks = 0;
		/** The furthest a centre wheel's fore/aft command stood from the pose the plan stops in as a planned
		 *  stop's rest began (cm): the plan re-poses the centre wheels there at rest, so anything of that
		 *  re-pose walked before it was walked while the robot still rolled. */
		double ReposeBeforeStopCm = 0.0;
	};

	class FExecutor
	{
	public:
		FExecutor();
		~FExecutor();

		/**
		 * Start running Plan, made from In, from the robot as Measure finds it.
		 * Each wheel off the ground there (In.Legs[i].bOffGround) is Held, the
		 * rest Planted on the near surface. False, with why, for a plan that is
		 * not valid or does not fit the input, or that inclines the base more
		 * than the input's MaxPlannedTiltDeg anywhere (its total tilt).
		 */
		bool Begin(const FPlannerInput& In, const FCurbSchedule& Plan, const FExecMeasure& Measure, FString& OutWhy);

		/** A new plan for the crossing under way -- allowed only before any wheel
		 *  has begun to cross (a re-plan on the approach), and held to
		 *  MaxPlannedTiltDeg as Begin holds one; the wheels keep their states
		 *  and the legs their commands. */
		bool Adopt(const FPlannerInput& In, const FCurbSchedule& Plan, FString& OutWhy);

		/** The crossing is over (done, faulted or aborted): IsRunning is false
		 *  until the next Begin. What it counted stays readable. */
		void End() { bRunning = false; }

		/** Work out each leg's load cap every tick (FExecCommand::LegLoadCapN):
		 *  how hard it may press its wheel onto the ground, from the share of
		 *  the weight it carries. Off by default -- dry runs never cap; the
		 *  controller turns it on for a crossing (Ramms.Curb.LoadCap). Caps
		 *  change no target. */
		void SetLoadCaps(bool bOn) { bLoadCaps = bOn; }

		/** One tick: the wheels' states, the legs' commands, the speed. The
		 *  level state's attitude loop and plane biases are run here. */
		void Tick(const FExecMeasure& Measure, FLevelState& Level, FExecCommand& Out);

		/** The command a 5-bar actually took (the linkage refused part of a
		 *  move): the tracker carries on from there. */
		void SetCommanded(int32 Leg, double X, double Z);

		/** A further cap on the speed (cm/s) from outside the plan -- the commit
		 *  point while the far side is unconfirmed; the largest double for none. */
		void SetExternalCap(double CmS) { ExternalCap = CmS; }

		/** The rider's stick (the controller's FRammsCurbStick), for the ticks from
		 *  here on: the speed capped at Scale (0..1) of the plan's; and with
		 *  bPaused, the stick not held forward, the robot braked to rest at
		 *  Deceleration -- the rate every planned pose keeps its margin under --
		 *  with no lift and no level-in begun (fewer wheels are never up than the
		 *  plan has), those under way finished, and no hold made or timed: the
		 *  robot is not waiting on the crossing. Scale 1, not paused (as Begin
		 *  leaves it): the plan's own. Finishing in place, the stick no longer
		 *  matters: ignored. */
		void SetOperator(double Scale, bool bPaused);
		bool IsOperatorPaused() const { return bOperatorPaused; }

		/** Nothing left of the crossing needs the robot to travel: every wheel is
		 *  on the far side (planted, loading or being set down there) or off the
		 *  ground past its window (Lifting or Clear, LandedPastCm at DDown or on),
		 *  over the far surface where it may be set down -- the rear wheels, the
		 *  last to cross, can touch down there. False halted, done, or not
		 *  running. */
		bool CanFinishInPlace() const;
		/** From the next tick, finish the crossing where the robot stands (see
		 *  above): braked to rest, the landings left made, the legs and the seat
		 *  taken to the plan's end pose; Done there. Why is logged. Latched until
		 *  the next Begin. False, nothing changed, where CanFinishInPlace is not
		 *  (true at once when already finishing in place). */
		bool FinishInPlace(const FString& Why);
		bool IsFinishingInPlace() const { return bFinishInPlace; }

		/** Stop the crossing (an abort, or a fault outside the executor): from
		 *  the next tick the robot is braked to rest at Deceleration (twice that
		 *  where a hard braking cap is already under the command), never over
		 *  the hard braking caps, every leg holding its target -- with
		 *  bPlantOnHold, a lifted wheel over a surface set down on it where the
		 *  robot then stands. Why is logged. */
		void Halt(const FString& Why);
		/** A runtime check faulted (the executor has halted itself), and why:
		 *  the check, the wheel, its state and the numbers. */
		bool		   HasFault() const { return bFault; }
		const FString& GetFaultWhy() const { return FaultWhy; }
		/** The fault is about the robot itself -- near tipping, or the base off its planned attitude -- rather than
		 *  the terrain, a leg or the time a step took: not one to try again on. */
		bool IsSafetyFault() const { return bFault && bSafetyFault; }
		bool IsHalted() const { return bHalted; }
		/** Halted and at rest: the command at 0, the chassis stopped, and every
		 *  leg on the target the halt left it (its command there, the leg where
		 *  it was sent or stopped short of it on the ground) -- for
		 *  MinStopSeconds. */
		bool IsStopped() const { return bStopped; }
		/** Halted, and every leg on its target as of the last tick. */
		bool AreLegsHome() const { return bLegsHome; }
		/** A re-plan a runtime trigger asks for before any wheel has begun to
		 *  cross (taken once): why; how far (cm; X near, Y far) each surface was
		 *  found off its plane, to re-fit it by (0 where it was not); and whether
		 *  the heading held should be the chassis' own now (it turned from the
		 *  plan's). The re-planned crossing is handed over with Adopt; the
		 *  re-fitted planes' biases are for the caller to start again
		 *  (FLevelState::Refitted). Taken only when a re-plan can be launched:
		 *  one left untaken is dropped by the next Adopt (it was against the
		 *  planes that plan replaces). */
		struct FReplanAsk
		{
			FString	  Why;
			FVector2D RefitCm = FVector2D::ZeroVector;
			bool	  bHeading = false;
		};
		bool TakeReplanAsk(FReplanAsk& Out);
		/** The stability margin measured on the last tick (cm). */
		double GetLiveMarginCm() const { return LiveMarginCm; }

		bool				 IsRunning() const { return bRunning; }
		EExecPhase			 GetPhase() const { return Phase; }
		const FString&		 GetStatus() const { return Status; }
		double				 GetS() const { return S; }
		/** The plan's fore/aft for the centre wheel on Side where the robot is (cm). */
		double				 PlanCentreX(int32 Side) const { return Between(S).X[Side]; }
		double				 GetEndS() const { return SEnd; }
		double				 GetElapsed() const { return Elapsed; }
		const FExecCounts&	 GetCounts() const { return Counts; }
		const FExecDiag&	 GetDiag() const { return Diag; }
		const FCurbSchedule& GetPlan() const { return Plan; }
		const FPlannerInput& GetInput() const { return In; }
		/** The planned attitude where the robot is (deg; pitch, roll). */
		FVector2D GetPlannedAttitude() const { return PlannedAttitude; }
		/** The chassis origin's commanded world height (cm). */
		double					  GetBaseCommand() const { return BCmd; }
		const TArray<FExecWheel>& GetWheels() const { return Wheels; }
		/** The axle of the latest wheel event. */
		ERammsCurbAxle GetLatestAxle() const { return LatestAxle; }
		/** On the ground and carrying: Planted or Loading. */
		bool IsSupport(int32 Leg) const;
		/** Wheel Leg down as wheel For's lift waits for it (For's
		 *  MustBeDownMask): Planted -- or, where its touchdown is enough
		 *  (TouchSufficesMask, Ramms.Curb.RearLiftAtCentreTouchdown), Loading on
		 *  its surface. */
		bool IsDownFor(int32 Leg, int32 For) const;
		/** The lines logged since the last call (moved out). */
		void TakeLog(TArray<FString>& Out);
		/** The level-in has begun (Prepare or later). */
		bool HasLevelInBegun() const { return bLevelInBegun; }
		/** Some wheel has left the ground for its crossing (or a held one has
		 *  been carried on): a re-plan is no longer possible. */
		bool HasCrossingBegun() const;

	private:
		/** The plan's values between its samples at travel SAt: chassis height,
		 *  attitude, centre fore/aft by side. Past a planned stop the robot leaves
		 *  from where it re-posed to. */
		struct FPlanAt
		{
			double B = 0.0;
			double Pitch = 0.0;
			double Roll = 0.0;
			double X[2] = { 0.0, 0.0 };
			double V = 0.0;
			double SeatX = 0.0;
		};
		FPlanAt Between(double SAt) const;
		/** Finishing in place, the pose the legs and the seat are taken to this
		 *  tick, Dt (s) on from the last: the plan's at its end (SEnd) -- the
		 *  chassis as high over the far surface where the robot stands as the plan
		 *  has it there, the seat where the plan ends it -- its attitude reached
		 *  from where the plan had it when the finish began (FinishAttitude) no
		 *  faster than TiltRateDegPerSec. OutEndAttitude: that end attitude (deg;
		 *  pitch, roll). */
		FPlanAt StepFinishPose(const FExecMeasure& Measure, double Dt, FVector2D& OutEndAttitude);
		/** Settling, into the drive stance the crossing finishes in
		 *  (FPlannerInput::Finish): the wheels the stance has off the ground
		 *  lifted together once the robot, as measured with them up, stands at
		 *  least MinStabilityMargin inside the wheels left down. */
		void StepStanceLift(const FExecMeasure& Measure, double Dt);
		/** A centre wheel's fore/aft to walk to: the finish stance's once every
		 *  wheel is across (Settle) -- or further forward, while the seat comes
		 *  back, where that lets the stance's lifted wheels go up or keeps them
		 *  up (FinishCentreGoal) --, else PlanX. */
		double EndCentreX(double PlanX) const;
		/** The plan's fore/aft for the centre wheel on Side, its mean over the
		 *  travel from HalfCm short of SAt to HalfCm past it (cm): the plan's
		 *  walk with its corners rounded (Ramms.Curb.WalkSmoothSeconds). Read
		 *  no further than the next planned stop (WalkPlanAt). */
		double MeanWalkAt(int32 Side, double SAt, double HalfCm) const;
		/** The plan's fore/aft for the centre wheel on Side at SAt (cm), read no
		 *  further than the next planned stop the robot has not yet come to rest
		 *  at (WalkPlanCap): the plan's fore/aft steps there, by the re-pose it
		 *  makes at rest, and a walk read ahead across the step -- by a mean
		 *  about the place, or looking for where the walk ends -- would begin
		 *  that re-pose while the robot still rolls. */
		double WalkPlanAt(int32 Side, double SAt) const;
		double WalkPlanCap() const;
		/** MarginWithout with both centre wheels Dx (cm) further forward than
		 *  they are measured. */
		double MarginWithCentresAt(const FExecMeasure& Measure, uint32 Without, double Dx) const;
		/** Every wheel the finish stance lifts is up at its height (or the lift
		 *  has waited FinishLiftWaitSeconds on the margin with the seat and the
		 *  centre wheels where the stance has them: left to the hand-back). */
		bool StanceLiftsDone() const;
		/** The plan's speed at travel SAt (cm/s), read no nearer its origin (or
		 *  the planned stop the robot last rested at, SResume) than its first
		 *  sample past it: a robot at or behind the origin of a plan made at rest
		 *  takes the speed the plan rises from rest at, not sample 0's rest. */
		double PlanSpeedAt(double SAt) const;
		/** A lifting wheel still on the ground whose leg no longer rises as the
		 *  servo lag model has it once it has been lifting UnloadSeconds (its
		 *  servos' start), or that has been on the ground for UnloadStallFactor
		 *  times UnloadSeconds: stalled there, loaded. */
		bool IsLiftStalledOnGround(int32 Leg, const FExecMeasure& Measure) const;
		/** Set up what each wheel's crossing needs from the plan (ZTop, SDrop). */
		void Prepare();
		void SetState(int32 Leg, ERammsCurbWheelState State, const FString& Why);
		void Log(const FString& Line);
		/** The leg's support target (chassis z, cm): its wheel's contact on its
		 *  plane where the wheel will be a servo lag from now. */
		double SupportTarget(int32 Leg, const FExecMeasure& Measure, const FPlanAt& Ahead, double Ahead_m, double Preload,
			const FVector2D& Bias) const;
		/** The leg's swing target (chassis z, cm): at least WorldZ in the planned
		 *  attitude and in the measured one, over the chassis ChassisRiseCm
		 *  higher than it stands now (ChassisRiseToWindow). */
		double SwingTarget(int32 Leg, const FExecMeasure& Measure, const FPlanAt& Ahead, double WorldZ, double ChassisRiseCm = 0.0) const;
		/** How much higher (cm) the chassis will stand when the lifted wheel
		 *  Leg reaches its window -- the plan's height there, as far as it rises
		 *  by then (Ramms.Curb.LiftAtWindowHeight); 0 within its window, for a
		 *  chassis coming down, or off. */
		double ChassisRiseToWindow(int32 Leg) const;
		/** The highest a lifted wheel must be carried (world, cm) now: ZTop until
		 *  its drop, then the profile 0.3 s ahead and the far surface's support. */
		double SwingWorldZ(int32 Leg, const FExecMeasure& Measure, double V) const;
		/** Clamped to the leg's reach at fore/aft X (cm, chassis frame). */
		double ClampToReach(int32 Leg, double X, double Z) const;
		/** Seconds (at the speeds the robot will run: the lesser of its own and
		 *  the plan's, sample by sample) until it has gone from where it is to
		 *  travel SAt. */
		double SecondsTo(double SAt) const;
		/** The speed (cm/s) a lifting leg's command rises at: its plan's eased
		 *  LiftSpeed, or faster where that would leave it short of clear by its
		 *  window; LegSpeed for a lift not eased. */
		double EasedLiftSpeed(int32 Leg, double TargetZ) const;
		/** Whether leg Leg may lift now, and if not why. */
		bool LiftPermit(int32 Leg, const FExecMeasure& Measure, const FLevelState& Level, FString& OutWhy, uint32* OutMarginSet = nullptr) const;
		/** The measured margin with Without (bit per leg) off the ground too, and
		 *  With (bit per leg) on it. */
		double MarginWithout(const FExecMeasure& Measure, uint32 Without, uint32 With = 0) const;
		/** The legs as MarginWithout measures them: each wheel's centre and
		 *  chassis x-z, its surface, and whether it supports -- the supports
		 *  but those in Without, and those in With (on the far surface once past
		 *  the edge). */
		void MeasuredWheels(const FExecMeasure& Measure, uint32 Without, uint32 With, TArray<FVector2D, TInlineAllocator<MaxPlanLegs>>& OutXZ,
			TArray<FMeasuredWheel, TInlineAllocator<MaxPlanLegs>>& OutWheels) const;
		/** The share of the weight (N) each wheel carries (MinNormLoadShares) on
		 *  the supports but those in Without, and those in With; false where the
		 *  centre of mass is outside them. */
		bool LoadShares(const FExecMeasure& Measure, uint32 Without, uint32 With, TArray<double, TInlineAllocator<MaxPlanLegs>>& OutShares) const;
		/** This tick's load caps (SetLoadCaps) into Out. Changes no target. */
		void UpdateLoadCaps(const FExecMeasure& Measure, FExecCommand& Out, double Dt);
		/** Last tick's load caps into Out (an early return keeps them in force). */
		void HoldLoadCaps(FExecCommand& Out) const;
		/** A centre wheel overloaded, by its motors' efforts
		 *  (Ramms.Curb.LoadCapWalkHold; false with it off): carrying more than
		 *  0.7 of the weight, or (bCountCap) at its load cap for half the frame
		 *  -- left out for its loading timer: a loading wheel sits at its own
		 *  landing cap by design, and would never finish loading. */
		bool Overloaded(int32 Leg, const FExecMeasure& Measure, bool bCountCap) const;
		/** The measured dynamic margin (cm) on the wheels now carrying the
		 *  robot with the seat's pivot held at SeatX (its crossing height, the
		 *  platform's measured pitch); -1e9 with fewer than three. */
		double SeatMargin(const FExecMeasure& Measure, double SeatX) const;
		/** The margin measured with the Without wheels off the ground and the
		 *  seat's pivot DeltaX cm forward of where it is measured. */
		double SeatMarginWithout(const FExecMeasure& Measure, uint32 Without, double DeltaX) const;
		/** The least margin (cm) the plan's poses keep from now until wheel Leg
		 *  has taken load -- the predicted airborne interval -- with it up, and
		 *  every wheel landing late (up where the plan has it down by now) still
		 *  up until its landing work is done (PredictedLiftMargin). The largest
		 *  double when no set differs from the plan's; OutAt is the travel (S)
		 *  of the least. */
		double PredictedMargin(int32 Leg, const FExecMeasure& Measure, double& OutAt) const;
		/** A runtime check faults: Why logged, the executor halted. bSafety: IsSafetyFault. */
		void Fault(const FString& Why, bool bSafety = false);
		/** The halted executor's tick: the speed braked to rest, the legs to
		 *  their targets. */
		void TickHalted(const FExecMeasure& Measure, FLevelState& Level, FExecCommand& Out, double Dt, bool bWheelsMeasured);
		/** The wheels' measured places this tick (distance past the edge, bottom
		 *  over its surface, leg rate). */
		void MeasureWheels(const FExecMeasure& Measure, const FVector2D& Bias, double Dt);
		/** How much higher (cm) a lifted wheel is carried than the plan has it:
		 *  the higher surface's bias, where that is above its plane. */
		double SwingRaiseCm(const FLevelState& Level) const;
		/** A runtime trigger asks for a re-plan (before any wheel has begun to
		 *  cross; at most once every ReplanEveryCm of travel). */
		void AskReplan(const FString& Why, const FVector2D& RefitCm, bool bHeading = false);
		/** The deadline cap (cm/s) of each lift still ahead; the largest double
		 *  with none. Names the wheel that binds. */
		double DeadlineCap(const FExecMeasure& Measure, int32& OutLeg) const;
		/** A planted centre wheel's walk before its window (cm along the
		 *  heading; positive aft, which gives it that much more room than
		 *  RoomCm, the room it has where it stands): the plan's fore/aft for it
		 *  where it must be clear less its own now -- aft, only as far as it can
		 *  walk (CenterShiftSpeed) while the chassis covers RoomCm at the speed
		 *  it has, and none while the centre wheels hold their fore/aft for a
		 *  late landing. 0 for any other wheel. */
		double WalkCredit(int32 Leg, const FExecMeasure& Measure, double RoomCm) const;
		/** A planted centre wheel's room to its window (cm of travel along the
		 *  heading) for its hard braking cap: OneToOneCm (taken 1:1 with the
		 *  chassis) made the travel at which the wheel, walking as WalkAhead has
		 *  it -- a function of the travel, so on as the robot brakes -- reaches
		 *  its window (aft, more room, less TouchMarginCm; forward, less). The
		 *  1:1 room while the centre wheels hold their fore/aft. For a planted
		 *  centre wheel, or a lifting one still on the ground (ToCm: the room is
		 *  to there past the edge -- its unloading room -- not to its window). */
		double WalkedDistance(int32 Leg, const FExecMeasure& Measure, double OneToOneCm, double ToCm = TNumericLimits<double>::Max()) const;
		/** Centre wheel Leg's fore/aft (chassis frame, cm; + forward) AheadCm
		 *  more travel on, less where it is now -- at most what it can be, so the
		 *  wheel is taken to reach any point ahead no later than it can: the walk
		 *  the plan has from its own point here on (a lag behind the plan's walk
		 *  is not walk to come; a wheel ahead of the plan's aft walk is taken to
		 *  stay so), and forward at least to the plan's fore/aft there. A leg off
		 *  its servo lag model's fore/aft (by TrackingErrorCm), or more than
		 *  LagFreeCm off the plan's, is taken not to walk aft at all (stalled, it
		 *  would not). */
		double WalkAhead(int32 Leg, const FExecMeasure& Measure, double AheadCm) const;
		/** The highest the chassis origin may be commanded (world, cm) for
		 *  support leg Leg to still reach its wheel's ground with its preload,
		 *  LegRangeMargin kept, in the attitude Ahead; the largest double when
		 *  its reach is unknown. */
		double SupportCeiling(int32 Leg, const FExecMeasure& Measure, const FPlanAt& Ahead, double AheadCm, const FVector2D& Bias) const;
		/** What is left of wheel Leg's landing: the distance (cm, along the
		 *  heading) until it may be set down, then the seconds to set it down
		 *  and load it. */
		void LandingWork(int32 Leg, const FExecMeasure& Measure, double& OutGate, double& OutSeconds) const;
		/** A landing wheel whose leg is at its reach: how far (cm of travel)
		 *  until the plan's chassis has come down by what its target lies beyond
		 *  that reach; 0 when the plan does not bring it down that far within
		 *  ReachGateCm. */
		double ReachGate(int32 Leg) const;
		/** How far (cm) the chassis may come down below the plan's height here,
		 *  every leg still reaching (the plan's corridor, LegRangeMargin kept);
		 *  and the most a landing leg is short of its target at its reach (cm,
		 *  as of the last tick). */
		double ReachRoom() const;
		double ReachDrop() const;
		/** How far (cm, along the heading) a rising wheel may go before its rim,
		 *  at the height it is now, meets the terrain (not dilated); the largest
		 *  double when it clears everything to its landing. */
		double TouchDistance(int32 Leg, const FExecMeasure& Measure) const;
		/** The hard braking caps (cm/s): each wheel that may not go into its
		 *  window (on the ground), or meet the terrain (rising). */
		double BrakingCap(const FExecMeasure& Measure, int32& OutLeg) const;
		/** A rising wheel's deadline (cm/s): the fastest the chassis may go for
		 *  its leg, rising as its command and the servo lag take it (on the chassis
		 *  as the plan raises it), to stay over its clearance profile -- the
		 *  plan's, less ProfileToleranceCm -- all the way to where it may land;
		 *  the largest double when it does at the speed commanded. */
		double LiftDeadline(int32 Leg, const FExecMeasure& Measure) const;
		/** A rising wheel's centre (world, cm) once the chassis has gone Ahead cm
		 *  on at the speed it has: its command rising towards where it is headed
		 *  (a trapezoid, as high as its leg reaches on the chassis as the plan
		 *  raises it), the leg a servo lag behind. Steps on from the state in
		 *  Sim (start with Sim.bStarted false). */
		struct FRise
		{
			bool   bStarted = false;
			double Time = 0.0;
			double C = 0.0;
			double Cv = 0.0;
			double H = 0.0;
		};
		double PredictRise(int32 Leg, const FExecMeasure& Measure, double Ahead, FRise& Sim) const;
		/** How fast (cm/s) corner Leg's crank, turning at CrankRateRadS, moves
		 *  its leg at height Z (its 4-bar table's slope there). */
		double CrankRiseCmS(int32 Leg, double Z, double CrankRateRadS) const;
		/** A lifting wheel still on the ground: what is left (s) of
		 *  UnloadSeconds since its lift began, the time its leg is taken to
		 *  stand before it rises (0 otherwise). */
		double UnloadLeft(int32 Leg) const;
		/** A landing wheel's target (chassis z, cm): its contact PressCm into the
		 *  far surface from the chassis as measured (moved on a servo lag along
		 *  the plan's height) -- it carries nothing, so the height the chassis
		 *  rides at on the others' preloads does not move it. */
		double PlantingTarget(int32 Leg, const FExecMeasure& Measure, double AheadCm, const FVector2D& Bias, double PressCm) const;

		FPlannerInput		   In;
		TUniquePtr<FPlanModel> M;
		FCurbSchedule		   Plan;
		/** The seat's commanded pivot fore/aft (cm), from where it was measured
		 *  as the run began, stepped toward the plan's. */
		double SeatCmdX = 0.0;
		/** How fast SeatCmdX moved on the last tick (cm/s, + forward). */
		double SeatCmdRate = 0.0;
		bool   bSeatCmd = false;
		/** The seat is being held short of the plan's fore/aft: where it is
		 *  sent the wheels now carrying the robot would leave it under the live
		 *  margin (logged on the change). */
		bool bSeatHeld = false;
		/** The seat sent off its plan for a lift blocked on the margin. */
		bool bSeatServing = false;
		/** Until when (Elapsed, s) the chassis' steady offset is still being
		 *  taken after the level-in: its move may still be settling as the
		 *  attitude first reads level. */
		double BOffsetUntil = -1.0;
		/** The chassis command a tick ago (cm), for whether it is steady. */
		double BCmdLagPrev = 0.0;
		/** The travel (cm) the centre wheels' fore/aft was last logged at. */
		double CentreLoggedS = -1.0e9;
		/** The plan's seat fore/aft last logged (cm). */
		double			   SeatPlanLogged = 1.0e9;
		TArray<FExecWheel> Wheels;
		FExecCounts		   Counts;
		FExecDiag		   Diag;
		TArray<FString>	   Pending;
		bool			   bRunning = false;
		/** SetLoadCaps; and the centre of mass outside the wheels carrying was
		 *  logged (once an episode). */
		bool	   bLoadCaps = false;
		bool	   bLoadCapsOffLogged = false;
		EExecPhase Phase = EExecPhase::Approach;
		FString	   Status;
		double	   Elapsed = 0.0;
		/** The ticks' running length (s, each counted to at most
		 *  RammsMotion::MaxInterpolationGapSeconds; 0 before the first). */
		double TickDt = 0.0;
		/** The ticks' interval and jitter, as the motors' follower measures its
		 *  commands' (FollowDelaySeconds). */
		RammsMotion::FCommandInterval TickCadence;
		/** How long (s) a leg's servos take to start a move sent them: the
		 *  motors' profiles' delay behind their commands (FollowDelaySeconds)
		 *  and two of the servos' own lags to get going (the tuning's less the
		 *  command delay the controller put into it, FPlannerInput::
		 *  CommandDelaySeconds). */
		double LegStartSeconds() const;
		/** The fastest fore/aft walk (cm/s) leg L's hips allow with its height
		 *  moving at HeightRateCmS: each hip's HipRateShare of its MaxVelocity,
		 *  less what the height turns it, over what a cm of walk does; the
		 *  largest double where nothing bounds it. */
		static double HipWalkCmS(const FExecLeg& L, double HeightRateCmS);
		/** The motors' profiles' delay behind their commands (s): the follower's
		 *  at the ticks' interval and jitter (TickCadence). */
		double FollowDelaySeconds() const;
		/** How far (cm) the robot goes in a tick (TickDt at the speed it has,
		 *  at most MaxTickLeadCm): an action due on the plan's position is begun
		 *  on the last tick short of it rather than the first past it. */
		double TickLeadCm() const;
		/** Travel along the plan's heading from its origin (cm), and the speed
		 *  the robot is taken to have (cm/s). */
		double S = 0.0;
		double VHat = 0.0;
		double VCmd = 0.0;
		/** The commanded chassis origin height (world, cm); that command through
		 *  the servo lag model; and how far the chassis stood off it when the
		 *  level-in was done (cm: the preloads and the servos' sag). */
		double	  BCmd = 0.0;
		double	  BCmdLag = 0.0;
		double	  BOffset = 0.0;
		FVector2D PlannedAttitude = FVector2D::ZeroVector;
		bool	  bLevelInBegun = false;
		/** The level-in's first stage (the held corners set down) is over; and
		 *  when its second began (s since Begin): the support legs go from the
		 *  stance to their level targets along an S-curve in time (SCurveShare of
		 *  the whole move, at RampRate / RampAccel of it per second), over
		 *  RampSpan, so that no leg moves faster than LegSpeed / LegAcceleration
		 *  and the base turns (pitch and roll together) no faster than
		 *  TiltRateDegPerSec / TiltAccelDegPerSec2. */
		bool   bLoweredDown = false;
		double LevelRampFrom = -1.0;
		double RampRate = 1.0;
		double RampAccel = 1.0;
		double RampSpan = 0.0;
		/** The chassis command (BCmd, cm) as the ramp began: the ramp blends the
		 *  legs at that height (RampedTarget), the rise since taken at once. */
		double BCmdRamp = 0.0;
		/** The base's attitude (deg) low-passed over RampAttitudeSeconds from
		 *  the run's first tick: what the level-in's ramp is sized from. */
		FVector2D RampAttitudeDeg = FVector2D::ZeroVector;
		bool	  bRampAttitude = false;
		/** A support leg's target (chassis z, cm) Ramp (0..1) of the way through
		 *  the level-in's ramp from StanceZ to Target, the chassis' rise since
		 *  the ramp began (BCmd less BCmdRamp) not ramped. */
		double RampedTarget(int32 Leg, double StanceZ, double Target, double Ramp, const FPlanAt& Ahead) const;
		/** Where the crossing is done (S, cm): every wheel loaded on the far side,
		 *  the rear tyres FinishClearance past the edge, the centre wheels home,
		 *  the plan's base back to level. And when (s since Begin) the robot was
		 *  first in Settle past it (-1 not yet): done once the base too is back
		 *  at the plan's attitude, or DoneAttitudeWaitSeconds on. */
		double SEnd = 0.0;
		double SettledAt = -1.0;
		bool   bLoggedBaseWait = false;
		bool   bLoggedSeatWait = false;
		/** Settling into the finish stance: its lift waiting on the margin (logged
		 *  once), for how long with the seat and the centre wheels already there
		 *  (s), and given up on. */
		bool   bLoggedStanceWait = false;
		double StanceLiftWaited = 0.0;
		bool   bStanceLiftGivenUp = false;
		/** Settling into the finish stance: where the centre wheels are sent
		 *  fore/aft (cm; with bFinishCentreGoal, else the stance's own) -- ahead of the stance while the
		 *  seat is still forward, so that the robot stands inside them and the
		 *  rear corners with the stance's lifted wheels up (Ramms.Curb.FinishCentreLead). */
		double FinishCentreGoal = 0.0;
		bool   bFinishCentreGoal = false;
		bool   bLoggedCentreLead = false;
		/** The next planned stop (sample), and whether the robot is resting at it
		 *  (and since when). */
		int32  NextStop = INDEX_NONE;
		bool   bDwelling = false;
		double DwellFor = 0.0;
		/** The plan's speed is read no nearer than this (S, cm): its origin, or
		 *  the last planned stop the robot rested at -- the plan's sample there is
		 *  at rest, and the robot leaves from it at the speed the plan rises at. */
		double SResume = 0.0;
		/** A hold under way. */
		bool bHolding = false;
		/** The centre wheels holding their fore/aft for a wheel landing late. */
		bool bCentresHeld = false;
		/** The chassis held under the plan's height for a wheel the plan has off
		 *  the ground that still carries, at its leg's reach (SupportCeiling). */
		bool bSupportCeiling = false;
		/** The chassis brought down below the plan to a landing leg at its reach. */
		bool   bReachLowering = false;
		double ReachLowerCm = 0.0;
		double ExternalCap = TNumericLimits<double>::Max();
		/** The rider's stick (SetOperator). */
		double OperatorScale = 1.0;
		bool   bOperatorPaused = false;
		/** The level-in said to be waiting for the seat's height
		 *  (FExecMeasure::bSeatToHeight). */
		bool bSeatHeightWaitSaid = false;
		/** Finishing in place (FinishInPlace), and the base's attitude the legs
		 *  are taking it to meanwhile (deg; pitch, roll), on its way from the
		 *  plan's where the finish began to the plan's end. */
		bool	  bFinishInPlace = false;
		FVector2D FinishAttitude = FVector2D::ZeroVector;
		/** Finishing in place: when (s since Begin) the robot was at rest with
		 *  every wheel down and the base's attitude command at the end (-1 not
		 *  yet), and how long (s) from then Done waits for the rest
		 *  (FinishInPlaceWaitSeconds). */
		double FinishSentAt = -1.0;
		double FinishWaitFor = 0.0;
		/** How long (s) the drive command has been at 0. */
		double CmdStillSeconds = 0.0;
		/** What last held the robot under the plan's speed (logged when it
		 *  changes), and when. */
		FString		   SlowBy;
		double		   SlowAt = -1.0;
		ERammsCurbAxle LatestAxle = ERammsCurbAxle::Front;
		/** The 5-bar legs by side (-Y [0], +Y [1]). */
		int32 Centre[2] = { INDEX_NONE, INDEX_NONE };

		/** The runtime checks (RammsCurbSafety.h). A fault and its reason; halted
		 *  (a fault or Halt), how hard it brakes, at rest (and every leg on its
		 *  target), and whether the halt's leg targets are set. */
		bool	 bFault = false;
		bool	 bSafetyFault = false;
		FString	 FaultWhy;
		bool	 bHalted = false;
		double	 HaltDecel = 0.0;
		bool	 bHaltSetUp = false;
		bool	 bStopped = false;
		bool	 bLegsHome = false;
		FPersist AtRest;
		/** The clocks: the terrain off its planes, a surface's planted wheels all
		 *  above it (near, far), the base off its planned attitude (faulting, and
		 *  slowing), the measured margin under MarginFaultCm. */
		FPersist	 TerrainOff;
		FPersist	 PlantedHigh[2];
		FPersist	 AttitudeOff;
		FPersist	 AttitudeSlow;
		bool		 bAttitudeSlow = false;
		FMarginWatch MarginWatch;
		/** Holding on the measured margin (under MinLiveStabilityMarginCm), and
		 *  the margin measured this tick (cm). */
		bool   bMarginHold = false;
		double LiveMarginCm = 0.0;
		/** A clear wheel's rim too near the terrain: the robot stopped for it. */
		bool bSwingStop = false;
		/** When the level-in began (s since Begin; < 0 not yet), and its
		 *  planned time (s), for its watchdog. */
		double LevelInFrom = -1.0;
		/** A re-plan asked for: why, the re-fit, and where it was last asked
		 *  (S). The heading's turn from the plan's logged after the crossing
		 *  began. */
		bool	   bReplanAsk = false;
		FReplanAsk Replan;
		double	   ReplanAskedAt = -TNumericLimits<double>::Max();
		/** How much higher (cm) lifted wheels are carried than the plan has
		 *  them this tick (SwingRaiseCm). */
		double SwingRaise = 0.0;
	};

	/** What the closed-loop dry run of the executor found. */
	struct FExecDryRunResult
	{
		bool   bDone = false;
		double Seconds = 0.0;
		/** The most a leg's command on the executor's first tick is off where
		 *  the leg's command was held before it began (cm). */
		double BeginLegJumpCm = 0.0;
		/** The least commanded speed once risen from rest, and the stops (2 cm/s
		 *  or less for 0.2 s) after first motion. */
		double		MinSpeedCmS = 0.0;
		int32		Stops = 0;
		FExecCounts Counts;
		/** The longest a hold lasted (s), counted as the controller counts it
		 *  (StepHoldSeconds: kept while the stick pauses it). The controller
		 *  faults a crossing whose hold outlasts HoldTimeoutSeconds; the dry run
		 *  runs on, so one that reads done with this over that timeout would
		 *  not have been. */
		double MaxHoldSeconds = 0.0;
		/** The least gap between a lifted wheel's rim and the analytic terrain
		 *  inside its window (cm); ticks with a wheel on the ground (as
		 *  simulated) inside its window, or into the terrain. */
		double MinSwingClearanceCm = TNumericLimits<double>::Max();
		int32  KeepOffViolations = 0;
		int32  IntoTerrain = 0;
		/** The hardest a centre wheel's fore/aft command changed its rate from
		 *  one tick to the next (cm/s^2), and the most one stood off the plan's
		 *  fore/aft where the robot was (cm), from the level-in's end to the
		 *  last wheel across. */
		double MaxCentreWalkAccelCmS2 = 0.0;
		double MaxCentreWalkOffCm = 0.0;
		/** ...and the most one went past the span of fore/aft the plan's walk
		 *  has for its side over the whole crossing (cm; 0: never outside it). */
		double MaxCentreWalkPastCm = 0.0;
		/** Lifts begun before a wheel they wait on (MustBeDownMask) had taken
		 *  load -- or, where its touchdown is enough (TouchSufficesMask), had
		 *  touched down (FExecutor::IsDownFor). */
		int32 EarlyLifts = 0;
		/** With the load caps on (FExecDryRunOptions::bLoadCaps): ticks some leg
		 *  had one; ticks a wheel's cap broke its rule (a wheel in the air capped;
		 *  a carrying or landing one, the shares solved, under the floor); the
		 *  most the carrying wheels' shares summed off the weight (N). */
		int32  LoadCapTicks = 0;
		int32  LoadCapRuleBreaks = 0;
		double MaxShareSumErrN = 0.0;
		/** Paused by the stick (FExecDryRunOptions::PauseAtTravelCm): lifts and
		 *  level-ins begun meanwhile, how far (cm) the robot went on from where it
		 *  was let go, and how long (s) it then stood at rest (under 0.5 cm/s). */
		int32  BegunWhilePaused = 0;
		double PausedTravelCm = 0.0;
		double PausedRestSeconds = 0.0;
		/** Let go for good (FExecDryRunOptions::FinishInPlaceAtTravelCm): where
		 *  along the plan (cm) the stick was let go (-1 never), where the executor
		 *  took up finishing in place (-1 never), and how far (cm) the robot went
		 *  on from there. And where the robot ended along the plan (cm of
		 *  travel); and where along it the executor first could have finished in
		 *  place (FExecutor::CanFinishInPlace; -1 never). */
		double LetGoAtCm = -1.0;
		double InPlaceAtCm = -1.0;
		double InPlaceTravelCm = 0.0;
		double FinalTravelCm = 0.0;
		double CanFinishFromCm = -1.0;
		/** The least measured dynamic margin over the run (cm). */
		double MinMarginCm = TNumericLimits<double>::Max();
		/** When the level-in began (s; -1 never), and the most the seat's
		 *  fore/aft command moved from its first while the seat was on its way to
		 *  the plan's height (FExecDryRunOptions::SeatToHeightSeconds; cm). */
		double LevelInBegunSeconds = -1.0;
		double SeatShiftedToHeightCm = 0.0;
		/** Ticks the plan had a margin of its own where the robot was (FExecDiag::bPlanMargin): in the approach (the
		 *  drive stance, not a planned pose: none), and after it. */
		int32 PlanMarginTicksInApproach = 0;
		int32 PlanMarginTicksAfterApproach = 0;
		/** The level-in's ticks (EExecPhase::Prepare) where the robot is at one of the plan's level-in samples
		 *  (FScheduleSample::bApproach: the drive stance or on its way from it, no planned pose), and of those the ticks
		 *  the plan was said to have a margin there (none should be). */
		int32 LevelInTicksAtApproachSamples = 0;
		int32 PlanMarginTicksInLevelIn = 0;
		/** The largest base tilt (deg) the support legs' errors give. */
		double MaxTiltDeg = 0.0;
		/** The fastest the base turned (deg/s, pitch and roll together, over
		 *  0.3 s) while levelling in (Prepare). */
		double MaxLevelInTurnDegS = 0.0;
		/** Per wheel: the furthest past the edge (cm) it was while it carried
		 *  load on the near surface (the lowest -- largest double for never). */
		TArray<double> MaxNearCarryPastEdgeCm;
		/** Where each wheel ended (its distance past the edge, cm), and the
		 *  chassis' speed then (cm/s). */
		TArray<double> FinalPastEdgeCm;
		double		   FinalSpeedCmS = 0.0;
		/** Where the executor has the crossing done (cm of travel along the plan). */
		double DoneAtCm = 0.0;
		/** The lines worth reading (blocked lifts, holds), and every line the
		 *  executor logged. */
		TArray<FString> Notes;
		TArray<FString> Log;
		/** One line every TraceEvery ticks (FExecDryRunOptions): time, travel,
		 *  speeds and caps, each wheel's state, distance past the edge and leg
		 *  error, the base's attitude. */
		TArray<FString> Trace;
		EExecPhase		EndPhase = EExecPhase::Approach;
		/** A runtime check faulted (or the run was halted), why, and when (s);
		 *  the run then went on until the robot was at rest (bStopped) or for
		 *  HaltRunSeconds. The largest command decrease per second while halted
		 *  (cm/s^2: the braking), and the base's largest inclination from level
		 *  over the whole run and once halted (deg). */
		bool	bFaulted = false;
		FString FaultWhy;
		double	FaultAt = -1.0;
		bool	bHalted = false;
		bool	bStopped = false;
		double	HaltBrakingCmS2 = 0.0;
		double	MaxInclinationDeg = 0.0;
		double	HaltedInclinationDeg = 0.0;
		/** Re-plans the run made on the executor's asks (TakeReplanAsk), and
		 *  their reasons; the largest error (cm) of a re-fitted surface's bias,
		 *  on the tick a re-plan was adopted, against where that surface truly
		 *  lies off its new plane. */
		int32			Replans = 0;
		TArray<FString> ReplanWhy;
		double			ReplanBiasErrorCm = 0.0;
		/** Per wheel, once halted: held where it met the ground on the halt,
		 *  how far (cm) its leg's last command lies below the leg's measured
		 *  height when it was held -- how far it pressed into what it met (-1
		 *  for a wheel never so held). And where each wheel's bottom ended over
		 *  the world's surface under it (cm; negative pressed in). */
		TArray<double> HaltHeldPressCm;
		TArray<double> FinalBottomCm;
		/** The base's attitude (deg; pitch, roll) when the run ended (at Done,
		 *  for a run that got there), and the plan's there. */
		FVector2D FinalAttitudeDeg = FVector2D::ZeroVector;
		FVector2D FinalPlannedAttitudeDeg = FVector2D::ZeroVector;
		/** The most (cm/s) a wheel's deadline held the target under the plan's own
		 *  speed there, crossing (Cross or Hold). */
		double MaxDeadlineUnderPlanCmS = 0.0;
	};

	/**
	 * The live lift permit's look ahead (the predicted airborne interval): the
	 * least stability margin (cm) the plan's poses keep from travel S until
	 * wheel Leg has taken load again, with it up, and each other wheel j up
	 * wherever the travel is short of UpUntilS[j] (a wheel landing late, until
	 * it is predicted down; the lowest double for none) -- only at the samples
	 * where those sets are not the plan's own (there the plan's verification
	 * holds). The largest double where none differs; OutAt the travel (S) of
	 * the least.
	 */
	double PredictedLiftMargin(const FPlanModel& M, const FCurbSchedule& Plan, int32 Leg, double S, TConstArrayView<double> UpUntilS,
		double& OutAt);
	/** A wheel landing late is taken to need this many times its planned
	 *  landing work to be down (PredictedLiftMargin's UpUntilS). */
	constexpr double LateWorkFactor = 1.5;

	/** How the dry run disturbs the robot. */
	struct FExecDryRunOptions
	{
		double Dt = 1.0 / 120.0;
		/** The legs lag their commands by ServoLagSeconds times this. */
		double LagScale = 1.0;
		/** The chassis follows its drive command with this lag (s). */
		double DriveLag = 0.15;
		/** Leg StallLeg's lift stops this far up (cm) from where it began. */
		int32  StallLeg = INDEX_NONE;
		double StallAtCm = 0.0;
		/** Centre leg StallXLeg's fore/aft stops where it is once its command has
		 *  walked StallXAfterCm (cm) aft of the most forward it has been. */
		int32  StallXLeg = INDEX_NONE;
		double StallXAfterCm = 0.5;
		/** As the crossing begins every leg's height measures this much (cm)
		 *  off where its command holds it -- settled under load while the plan
		 *  was made -- its servo lag model on the command. */
		double BeginOffCm = 0.0;
		/** The legs (bit per leg) whose plant -- going down onto the far surface --
		 *  lags SlowPlantScale times as much as the rest. */
		uint32 SlowPlantLegs = 0;
		double SlowPlantScale = 1.0;
		/** A trace line every this many ticks; 0 for none. */
		int32  TraceEvery = 0;
		double MaxSeconds = 60.0;
		/** The robot begins this far (cm) along the plan's heading from where the
		 *  plan was made (negative: behind it, as a robot that rolled back). */
		double StartTravelCm = 0.0;

		/** The world as it is, where it is not as planned: each surface this far
		 *  (cm; X near, Y far) above the plane the plan has; and a ridge
		 *  RidgeHeightCm high and RidgeWidthCm wide along the edge, its near side
		 *  RidgePastEdgeCm past it. The robot stands and rolls on this; the
		 *  executor plans and acts on the plan's terrain. */
		FVector2D TrueOffsetCm = FVector2D::ZeroVector;
		double	  RidgeHeightCm = 0.0;
		double	  RidgePastEdgeCm = 0.0;
		double	  RidgeWidthCm = 4.0;
		/** The executor's probes (FExecMeasure::Probes) of the world as it is:
		 *  every one, or only the one under each wheel (bProbeAhead false), or
		 *  none (bProbes false: the terrain monitor, landing trace and swing
		 *  clearance blind). */
		bool bProbes = true;
		bool bProbeAhead = true;
		/** The centre legs' hips as the executor is told them (FExecLeg::
		 *  HipTurnPerCmX and HipMaxAccel, the same for both; zero: none, as a leg
		 *  that is no 5-bar). */
		FVector2D CentreHipTurnPerCmX = FVector2D::ZeroVector;
		FVector2D CentreHipMaxAccel = FVector2D::ZeroVector;
		/** The base's measured attitude is off by this (deg; pitch, roll) from
		 *  KickAtSeconds on (a slip, a bump the model does not have). */
		double	  KickAtSeconds = -1.0;
		FVector2D KickDeg = FVector2D::ZeroVector;
		/** Halt the executor (an abort) at this time (s; < 0 never), or once the
		 *  robot has gone this far along the plan (cm; the largest double never). */
		double HaltAtSeconds = -1.0;
		double HaltAtTravelCm = TNumericLimits<double>::Max();
		/** Once halted, the run goes on until the robot has been at rest for
		 *  StoppedRunSeconds, or for HaltRunSeconds in all (s). */
		double HaltRunSeconds = 5.0;
		double StoppedRunSeconds = 0.5;
		/** The rider's stick (FExecutor::SetOperator): let go once the robot has
		 *  gone this far along the plan (cm; the largest double never), and held
		 *  forward again PauseSeconds later; the rest of the time held at
		 *  StickScale of its travel. */
		double PauseAtTravelCm = TNumericLimits<double>::Max();
		double PauseSeconds = 0.0;
		double StickScale = 1.0;
		/** The stick let go for good once the robot has gone this far along the
		 *  plan (cm; the largest double never), as the controller's stick then
		 *  has it (RammsCurb::DecideStick): paused until the executor may finish
		 *  in place (CanFinishInPlace) with the stick let go for
		 *  FinishInPlaceConfirmSeconds (FRammsCurbStick's), then finishing in
		 *  place -- and from there held forward again, which changes nothing. */
		double FinishInPlaceAtTravelCm = TNumericLimits<double>::Max();
		double FinishInPlaceConfirmSeconds = 0.0;
		/** A re-plan the executor asks for (TakeReplanAsk) is made, from the
		 *  robot as it stands then on the plan's terrain re-fitted, and adopted,
		 *  as the controller does -- ReplanDelaySeconds later (the controller
		 *  plans off the game thread: 50-150 ms on the move), if no wheel has
		 *  begun to cross by then. */
		bool   bReplan = true;
		double ReplanDelaySeconds = 0.0;
		/** The executor works out the load caps (FExecutor::SetLoadCaps); the
		 *  kinematic robot takes no notice of them. */
		bool bLoadCaps = false;
		/** The legs' loads read (FExecLeg::LoadN): this much (N) for each cm the
		 *  ground holds a leg above where its servos have it. 0: not read. */
		double LoadNPerCm = 0.0;
		/** A load read that is not there (N): of every wheel being set down, from where it could be taken for the ground
		 *  (LandingToleranceCm over its surface), for this long (s). */
		double FalseLoadN = 0.0;
		double FalseLoadSeconds = 0.0;
		/** ...and from the start of its way down, however high that is. */
		bool bFalseLoadHigh = false;
		/** The seat's platform measures this far (deg) nose-up of where it is
		 *  held -- a linkage sagged under its load -- so the rider's mass
		 *  stands aft of where the plan has it. */
		double SeatPitchOffDeg = 0.0;
		/** The robot as it is, where its masses are not as planned (a heavier
		 *  rider, one sat further back): the run's least margin
		 *  (FExecDryRunResult::MinMarginCm) is taken of it, while the executor
		 *  goes on by the model it was given. Null: that model. */
		const FRobotModel* TrueModel = nullptr;
		/** The seat on its way to the plan's height for the run's first this
		 *  many seconds (FExecMeasure::bSeatToHeight), and starting this far (cm)
		 *  fore/aft of where the plan begins it. */
		double SeatToHeightSeconds = 0.0;
		double SeatStartOffCm = 0.0;
	};

	/**
	 * The executor closed round a kinematic robot: legs following their
	 * commands with the servo lag, the chassis following the drive command
	 * with DriveLag, its height and attitude from the support legs (a rigid
	 * base fitted to them by least squares), lifted wheels kept out of the
	 * analytic terrain. Checks every tick that no wheel on the ground is in its
	 * window (a support wheel, or one lifting that still carries load), lifted
	 * wheels clear the terrain inside it, and counts what the executor counts.
	 * The world may differ from the plan's terrain (TrueOffsetCm, a ridge): the
	 * robot stands on the world, and the executor's probes trace it. A fault
	 * (or Halt, HaltAtSeconds) is run on until the robot is at rest; a re-plan
	 * it asks for is made and adopted as the controller does (bReplan).
	 */
	FExecDryRunResult ExecDryRun(const FPlannerInput& In, const FCurbSchedule& Plan, const FExecDryRunOptions& Options = FExecDryRunOptions());

	/** Where a seat command at X (cm) that moves at Rate (cm/s, + forward)
	 *  comes to rest when it is slowed at Accel (cm/s^2) from this tick (Dt,
	 *  s) on: what a seat that is to stay where it is is sent toward, so that
	 *  its easing (the executor's: its speed changed by Accel Dt a tick at
	 *  most, slowed in time to stop on what it is sent toward) brings it to
	 *  rest, rather than its command stopping in one tick with half the
	 *  robot's mass on it. Without an easing (Accel or Dt 0 or less): X. */
	double SeatRestAt(double X, double Rate, double Accel, double Dt);

	/** How far (cm, + forward; 0: nowhere better) a seat at X, within Range
	 *  (X aft end, Y forward end), is sent for a lift blocked on the margin:
	 *  toward the side that raises the margin (MarginAt(offset from X); Now is
	 *  MarginAt(0)), the least move that reaches Floor, or the best there is
	 *  up to the end of its reach. Within a probe (1 cm) of an end of its
	 *  reach, that end is still somewhere to go. */
	double SeatServeMove(double X, const FVector2D& Range, double Floor, double Now, TFunctionRef<double(double)> MarginAt);
} // namespace RammsCurb
