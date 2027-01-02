// Copyright Epic Games, Inc. All Rights Reserved.

#include "RammsCurbNegotiationController.h"

#include "Curb/RammsCurbAssist.h"
#include "Curb/RammsCurbPreferences.h"
#include "Curb/RammsCurbDebugView.h"
#include "Curb/RammsCurbLibrary.h"
#include "Curb/RammsCurbMeasure.h"
#include "Curb/RammsCurbPlanReplay.h"
#include "Curb/RammsCurbScope.h"
#include "Curb/RammsCurbStabilityView.h"
#include "Curb/RammsSurfaceTraces.h"
#include "Debug/DebugDrawService.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/ScopeExit.h"
#include "Ramms4BarKinematics.h"
#include "Ramms5BarKinematics.h"
#include "Ramms5BarLinkageController.h"
#include "Engine/DataTable.h"
#include "RammsDriveHandOver.h"
#include "RammsControlIds.h"
#include "RammsControlInputResolve.h"
#include "RammsDifferentialDriveController.h"
#include "RammsDriveModeSelector.h"
#include "RammsHolonomicDriveController.h"
#include "RammsLevelAssistComponent.h"
#include "RammsMotionProfile.h"
#include "RammsActuationBackend.h"
#include "RammsRobotBaseComponent.h"
#include "RammsRobotControlSurfaceComponent.h"
#include "RammsSeatMechanismController.h"

DEFINE_LOG_CATEGORY_STATIC(LogRammsCurb, Log, All);

// A diagnostic switch, for comparing runs with and without the command delay in
// the legs' lag.
static TAutoConsoleVariable<int32> CVarRammsCurbCommandDelayLag(TEXT("Ramms.Curb.CommandDelayLag"), 1,
	TEXT("Curb crossing: the legs' lag the plans and their runs take is Tuning.ServoLagSeconds and the robot base's command "
		 "delay at the controller's frame rate on top (1, the default; CommandDelaySeconds), or ServoLagSeconds alone (0)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsCurbLoadCap(TEXT("Ramms.Curb.LoadCap"), 1,
	TEXT("Load-aware pressing: a leg landing its wheel (and, with Ramms.Curb.LoadCapLegs 1, each carrying the robot) may press "
		 "it onto the ground with no more than (1 + Ramms.Curb.LoadCapMargin) times its share of the weight -- a press-side "
		 "torque cap on its motors, applied every physics step (Ramms.Motor.TorqueLimit's limits): stiff legs with strong motors "
		 "otherwise let one landing wheel take nearly the whole robot within a frame. 1 (the default): sent to the motors. 2: "
		 "worked out, logged and counted only (shadow). 0: off."),
	ECVF_Default);
static TAutoConsoleVariable<float> CVarRammsCurbLoadCapTractionRatio(TEXT("Ramms.Curb.LoadCapTractionRatio"), 0.8f,
	TEXT("A load cap's allowance for driving the wheel along (N of fore/aft force per N of the cap) on top of carrying it."),
	ECVF_Default);
static TAutoConsoleVariable<float> CVarRammsCurbLoadCapMinJz(TEXT("Ramms.Curb.LoadCapMinJzCmPerRad"), 0.5f,
	TEXT("A leg motor with less vertical lever than this (cm of wheel height per radian) does not carry its wheel: no load cap."),
	ECVF_Default);

// A diagnostic switch, for comparing runs with and without the hips' bound on
// the centre walks.
static TAutoConsoleVariable<int32> CVarRammsCurbHipRateWalk(TEXT("Ramms.Curb.HipRateWalk"), 1,
	TEXT("Curb crossing (per-wheel gait): a centre 5-bar walks fore/aft no faster than its hips' motors turn at their MaxVelocity "
		 "(rammp::curb::kHipRateShare of it) with what its height's own move leaves them (1, the default), or at its walk's own caps "
		 "alone (0). Walked past it, the faster hip falls behind the other, the leg bends off its pose and the wheel pushes the "
		 "chassis up."),
	ECVF_Default);

// A diagnostic switch, for comparing runs with and without the carrier term.
static TAutoConsoleVariable<int32> CVarRammsCurbCarrierSpin(
	TEXT("ramms.Curb.CarrierSpinFeedForward"),
	1,
	TEXT("Curb crossing: take the measured turn of the link each driven wheel hangs from off that wheel's speed\n")
		TEXT("command (1, the default), or leave it out (0). Without it, walking a 5-bar under load drives the chassis\n")
			TEXT("backwards: the wheel's joint is held at speed relative to a link that is itself turning."),
	ECVF_Default);

// The rider levelled with the base, or held as the crossing found them.
static TAutoConsoleVariable<int32> CVarRammsCurbSeatLevelsRider(
	TEXT("ramms.Curb.SeatLevelsRider"),
	1,
	TEXT("Curb crossing, a robot with a seat that tilts: once the base begins to level in, the rider is brought to their own\n")
		TEXT("seat setting -- level, in the outdoor stance -- no faster than the base may turn (1, the default), and kept there\n")
			TEXT("against the base's pitch through the crossing. 0: held at the pitch the crossing found them at, a sloping\n")
				TEXT("start's slope for the whole crossing (as before 2026-11-22; the plan has the rider level either way)."),
	ECVF_Default);

// The wheels' speed loops follow their own legs, or are told the legs' motion once a tick.
static TAutoConsoleVariable<int32> CVarRammsCurbWheelFollow(
	TEXT("ramms.Curb.WheelFollow"),
	1,
	TEXT("Curb crossing, the per-wheel gait: 1 (the default) has each driven wheel's speed loop follow its own leg, every physics step, where the\n")
		TEXT("backend can (URammsRobotBaseComponent::CanFollowMotorLeg: a wheel on a link of a robot whose body floats): the turn of the link the wheel hangs from and the\n")
			TEXT("hub's motion over the chassis are read there, and the command is the speed the wheel is to roll the chassis at.\n")
				TEXT("0: the controller works the leg's part into each command itself (ramms.Curb.KinematicWheelFeed), from what it\n")
					TEXT("measured over the tick before -- a tick late, so that a leg starting, stopping or shaking under its load has\n")
						TEXT("its wheel push the ground with the loop's gain times the error, and two legs that move at different times\n")
							TEXT("turn the robot (as before 2026-11-26; kept for comparison)."),
	ECVF_Default);

// Gravity's turning moment fed forward on the straight-rolling driven wheels' speed loops.
static TAutoConsoleVariable<int32> CVarRammsCurbGravityFeed(
	TEXT("ramms.Curb.GravityFeed"),
	0,
	TEXT("Curb crossing (per-wheel gait), what of gravity's pull along the ground is fed forward on the speed loops of the driven\n")
		TEXT("wheels that roll straight ahead, where the backend says what the robot stands on. 0: nothing, left to the loops.\n")
			TEXT("3: the turning moment the pull across the way has about the wheels that hold the robot sideways, from the robot's\n")
				TEXT("mass and where its centre stands over those wheels (RammsDrive::GravityTurnForces), as forces that sum to\n")
					TEXT("nothing along the way. 2: that moment from the loads the wheels bear instead (RammsDrive::GravityWheelForces,\n")
						TEXT("the moment alone). 1: the loads' moment and the whole pull along the way as well -- which the wheels that\n")
							TEXT("roll at an angle resist too, on loops of their own, so that the two push against each other (measured: a\n")
								TEXT("climb straight up a grade held its heading worse with it)."),
	ECVF_Default);

// The carrier's turn out of the leg's own kinematics, or fitted.
static TAutoConsoleVariable<int32> CVarRammsCurbKinematicWheelFeed(
	TEXT("ramms.Curb.KinematicWheelFeed"),
	1,
	TEXT("Curb crossing, a wheel on a 5-bar leg: what its leg does over the coming tick, which its speed command makes up for.\n")
		TEXT("1 (the default): the turn of the link the wheel hangs from by the leg's own kinematics, on the first-order lag\n")
			TEXT("model's motion. 0: the link's turn from a fit against the leg's rates, as before 2026-11-22. 2: the leg's\n")
				TEXT("fore/aft rate and the link's turn for where its hips' motion profiles take them on the commands just sent --\n")
					TEXT("copies of the base's followers run on the commands alone: a setpoint a command interval behind them, within\n")
						TEXT("the motors' speed and acceleration (where the base runs no follower for a hip, as 1; the copies start each\n")
							TEXT("crossing with the commands' delay as the controller has followed it, as the base's have). 2 gives each wheel the speed\n")
								TEXT("its leg's motion needs most nearly (the lag model has a walk's first tick a good way into its speed, where\n")
									TEXT("the motor is slow off the mark), but crossings were no quicker or steadier for it, and now and then one\n")
										TEXT("rolled faster at a landing than with 1: not the default."),
	ECVF_Default);

// A diagnostic switch, for planning with and without the corridor fallback.
static TAutoConsoleVariable<int32> CVarRammsCurbCorridor(
	TEXT("ramms.Curb.CorridorFallback"),
	1,
	TEXT("Curb crossing: where no one chassis height serves an axle's crossing, let the plan follow the corridor of heights\n")
		TEXT("every leg and the belly allow (1, the default), or refuse (0)."),
	ECVF_Default);

// Diagnostic switches for the per-wheel gait's drive additions, for comparing
// runs with and without each (none is a tuning value).
static TAutoConsoleVariable<int32> CVarRammsCurbSpeedTrim(
	TEXT("ramms.Curb.SpeedTrim"),
	1,
	TEXT("Curb crossing (per-wheel gait): add the speed trim -- an integral of the chassis speed's shortfall against its\n")
		TEXT("command, on a grade -- to the carrying driven wheels (1, the default), or not (0)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsCurbSpeedTrimLevel(
	TEXT("ramms.Curb.SpeedTrimLevel"),
	0,
	TEXT("Curb crossing (per-wheel gait): the speed trim on level ground too, at most rammp::curb::kSpeedTrimLevelMaxCmS\n")
		TEXT("either way (1), or on a grade only (0, the default)."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarRammsCurbDevHipMin(TEXT("Ramms.Curb.DevHipMinRad"), 0.0f,
	TEXT("Development (with Ramms.Curb.DevHipMaxRad over it): the 5-bar legs' reach grids from their geometry with both hips within\n")
		TEXT("[DevHipMinRad, DevHipMaxRad] rather than their motors' authored ranges -- a planner-only study of a wider hip travel: the\n")
			TEXT("plan (and a plan input written for ramms.Curb.PlanReplay) uses it, the robot's actuators keep their own ranges."),
	ECVF_Default);
static TAutoConsoleVariable<float> CVarRammsCurbDevHipMax(TEXT("Ramms.Curb.DevHipMaxRad"), 0.0f,
	TEXT("Development: see Ramms.Curb.DevHipMinRad."), ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsCurbFinishInStance(
	TEXT("Ramms.Curb.FinishInStance"),
	1,
	TEXT("Curb crossing: 1 (the default) finishes in the stance of the drive mode it hands back to -- once every wheel is\n")
		TEXT("across, the centre wheels walk to the stance's fore/aft and the seat comes back to its pivot while the robot rolls\n")
			TEXT("on, and the wheels the stance has off the ground (the outdoor stance's front corners) lift as soon as the robot\n")
				TEXT("stands inside the others -- so the hand-back has next to nothing to move. 0: the crossing ends on every wheel in\n")
					TEXT("the plan's end pose, and the hand-back's stance change takes the robot into the stance (development A/B runs)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsCurbHoldBrakes(
	TEXT("ramms.Curb.HoldBrakes"),
	1,
	TEXT("Curb crossing: close the wheels' brakes once the robot is at rest under a hold (planning at rest, after a\n")
		TEXT("stop) where the backend has them (1, the default; off with ramms.Drive.HoldBrakes 0 too), or hold with the\n")
			TEXT("wheels' speed loops alone (0: development A/B runs only)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsCurbSideways(
	TEXT("ramms.Curb.SidewaysDrive"),
	1,
	TEXT("Curb crossing (per-wheel gait): ask a sideways speed back onto the crossing's line of the wheels that roll\n")
		TEXT("partly sideways, while they carry on both sides and no main wheel does (1, the default; also off with\n")
			TEXT("CrossTrackGainDegPerCm 0), or not (0)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsCurbAwaitLevelRoom(
	TEXT("ramms.Curb.AwaitLevelRoom"),
	1,
	TEXT("Curb crossing (per-wheel gait): while a plan made on the move is pending, slow the robot from the ask on to the\n")
		TEXT("speed that leaves its level-in room to be made on the move (1, the default), or keep its speed until the\n")
			TEXT("level-in line's braking curve (0, as before)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsCurbRestHold(
	TEXT("ramms.Curb.RestHold"),
	1,
	TEXT("Curb crossing (per-wheel gait): while the executor holds the robot still (a level-in standing still, a planned\n")
		TEXT("stop, a hold: its command at 0), hold the chassis where it was (1, the default: rammp::curb::rest_hold_speed), or\n")
			TEXT("drive the wheels at 0 (0, as before: their speed loops only)."),
	ECVF_Default);

/** A corner whose wheel stands this far (cm) over the near surface is held up
 *  by the drive stance: its level-in begins by setting it down. */
static constexpr float LevelInCornerUpCm = 2.0f;

static TAutoConsoleVariable<int32> CVarRammsCurbSlopeFallbackDrive(
	TEXT("ramms.Curb.SlopeFallbackDrive"),
	1,
	TEXT("Curb crossing (per-wheel gait): on a slope, drive the fallback wheels whenever they carry, not only while\n")
		TEXT("their side's main wheel is off the ground (1, the default), or keep the per-side drive roles (0)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsCurbDriveAllWheels(
	TEXT("ramms.Curb.DriveAllWheels"),
	1,
	TEXT("Curb crossing (per-wheel gait): drive every wheel that has a motor whenever it carries, on any ground -- the\n")
		TEXT("fallback wheels alongside the main ones, so the robot keeps every wheel's authority through the crossing (1, the\n")
			TEXT("default); or only on a slope (ramms.Curb.SlopeFallbackDrive) and while their side's main wheel is off the ground (0)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsCurbHandOverOmniHold(
	TEXT("ramms.Curb.HandOverOmniHold"),
	1,
	TEXT("Curb crossing (per-wheel gait), handing back to a mode that does not drive the fallback wheels (the omni corners under\n")
		TEXT("the differential mode): keep those wheels from rolling free until the mode has the robot -- braked while its own\n")
			TEXT("wheels are asked no motion, else driven at the speed they are -- and let them go once the robot has settled, or its\n")
				TEXT("main wheels carry with their speed loops on their commands (1, the default); or let them go at the hand-back (0)."),
	ECVF_Default);

/** The hand-over hold (ramms.Curb.HandOverOmniHold): let go after this long
 *  at the most (s); once the robot has stood still (under StopSpeedCmS) for
 *  HandOverSettleSeconds; or once both main wheels have run within
 *  HandOverTrackRadS of their commands for HandOverTrackSeconds, the mode's
 *  stance change done. */
static constexpr double HandOverHoldMaxSeconds = 4.0;
static constexpr double HandOverSettleSeconds = 0.5;
static constexpr double HandOverTrackSeconds = 0.3;
static constexpr double HandOverTrackRadS = 0.3;

namespace
{
	/** Said in the log, so that Ramms.Curb.PlanInStep left on by mistake -- with the physics running on its own, the robot rolls on with
	 *  nothing ticking while the caller is held -- shows there. */
	void SayIfHeld(const rammp::curb::PlanTask& Task)
	{
		if (Task.held_seconds() > 0.0)
		{
			UE_LOG(LogRammsCurb, Log, TEXT("[Curb] Ramms.Curb.PlanInStep is on: the caller was held %.0f ms for the plan (for runs with the physics locked to the frames)"),
				1000.0 * Task.held_seconds());
		}
	}

	const TCHAR* AxleName(ERammsCurbAxle Axle)
	{
		switch (Axle)
		{
			case ERammsCurbAxle::Front:
				return TEXT("front");
			case ERammsCurbAxle::Center:
				return TEXT("centre");
			default:
				return TEXT("rear");
		}
	}

	const TCHAR* PhaseName(ERammsCurbPhase Phase)
	{
		switch (Phase)
		{
			case ERammsCurbPhase::Idle:
				return TEXT("Idle");
			case ERammsCurbPhase::Approach:
				return TEXT("Approach");
			case ERammsCurbPhase::Prepare:
				return TEXT("Prepare");
			case ERammsCurbPhase::Lift:
				return TEXT("Lift");
			case ERammsCurbPhase::Shift:
				return TEXT("Shift");
			case ERammsCurbPhase::Advance:
				return TEXT("Advance");
			case ERammsCurbPhase::Plant:
				return TEXT("Plant");
			case ERammsCurbPhase::Settle:
				return TEXT("Settle");
			case ERammsCurbPhase::Done:
				return TEXT("Done");
			case ERammsCurbPhase::Aborted:
				return TEXT("Aborted");
			case ERammsCurbPhase::Cross:
				return TEXT("Cross");
			case ERammsCurbPhase::Hold:
				return TEXT("Hold");
			case ERammsCurbPhase::Paused:
				return TEXT("Paused");
			default:
				return TEXT("Faulted");
		}
	}

	bool PhaseNamesAxle(ERammsCurbPhase Phase)
	{
		return Phase == ERammsCurbPhase::Prepare || Phase == ERammsCurbPhase::Lift || Phase == ERammsCurbPhase::Shift
			|| Phase == ERammsCurbPhase::Advance || Phase == ERammsCurbPhase::Plant;
	}

	float StepToward(float Value, float Target, float MaxStep)
	{
		return Value + FMath::Clamp(Target - Value, -MaxStep, MaxStep);
	}

	FVector Horizontal(const FVector& V)
	{
		return FVector(V.X, V.Y, 0.0);
	}

	/** The robot's level assist, where it has one: it keeps the base level between crossings with offsets on top of the
	 *  legs' commands, and a crossing about to start must have those folded into the commands before it reads one
	 *  (URammsLevelAssistComponent::YieldTo). */
	URammsLevelAssistComponent* LevelAssistOf(const UActorComponent& Component)
	{
		const AActor* Owner = Component.GetOwner();
		return Owner ? Owner->FindComponentByClass<URammsLevelAssistComponent>() : nullptr;
	}

	/** The most one tick moves a ramp. Commands reach the physics once a tick,
	 *  so a longer gap -- a hitch, a coarse external step -- is time the robot
	 *  spent on the commands it already had, and ramping across all of it at
	 *  once would be the jump the ramp is there to prevent. */
	/** How slowly the seat's tilt takes up the base's pitch (s, a first-order
	 *  filter's time constant): it compensates a pitch the base holds; a
	 *  bump's brief dip it rode through on the faster filter late, and swung
	 *  the rider further than the base (a 30 deg descent's last touchdown:
	 *  the base 1.8 deg down and back in 0.4 s, the rider -1.5 to +2.5). */
	constexpr float SeatPitchFilterSeconds = 0.5f;
	constexpr float MaxRampStep = 0.1f;

	/** A wheel whose bottom is within this of the surface it should be on
	 *  (cm) is taken to be on it. */
	constexpr float ContactToleranceCm = 1.5f;

	/** The terrain monitor's traces run from this far (cm) over each wheel's
	 *  centre to this far under it: a curb's top is well inside either. */
	constexpr double ProbeAboveCm = 40.0;
	constexpr double ProbeBelowCm = 60.0;

	/** A fault or abort brakes the robot to rest; one not at rest after this
	 *  long (simulated s) has its wheels braked anyway. */
	constexpr double StopTimeoutSeconds = 5.0;

	/** A crossing that ends on ground sloping more than this (deg) hands the
	 *  robot back only to a drive mode that holds it still with no command
	 *  (IRammsDriveMode::HoldsRobotStill). */
	constexpr double HandBackLevelDeg = 1.0;

	/** The hand-back's stance ramp is given this much more than the least time
	 *  in which the base turns within the tilt limits on the selector's
	 *  S-curve: the base's attitude follows the legs through their geometry
	 *  and lag, not exactly the curve (15 % to spare proved too little: the
	 *  base turned faster than the rate the ramp was sized for). */
	constexpr double HandBackRampSpare = 1.35;

	/** A rider's seat height within this (cm) of the crossing's own is the crossing's own
	 *  (FRammsCurbSeat::bHoldRiderHeight), and the heights tried below the rider's for one the mechanism shifts at
	 *  are this far apart. */
	constexpr double RiderHeightSameCm = 0.5;
	/** The rider's seat put back no further forward than a mode's limit: forward of it by more than this (cm). The
	 *  seat's controls put it at the limit exactly, which its commands read back a hair either side of. */
	constexpr double RiderSeatLimitSlackCm = 0.05;
	/** A seat whose pivot stands further than this (cm) from where its motors are commanded does not hold the rider's
	 *  place (a loaded 5-bar at the top of its reach, its motors at their torque): the crossing is not held at that
	 *  height, planned as if the seat were there. */
	constexpr double RiderSeatHoldsCm = 3.0;

	/** The seat's 5-bar where its motors are commanded now (each from its command where it has one, else from its
	 *  joint): the pose a crossing takes the seat over from (CommandSeat). */
	rammp::curb::SeatPose CommandedSeatPose(const URammsRobotBaseComponent& Base, const FRammsCurbSeat& Seat)
	{
		const auto Commanded = [&Base](FName Motor) {
			float Value = 0.0f;
			return static_cast<double>(Base.GetMotorCommand(Motor, Value) ? Value : Base.GetMotorValue(Motor));
		};
		return rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), rammp::Vec2d(Commanded(Seat.Linkage.ProximalMotorA), Commanded(Seat.Linkage.ProximalMotorB)));
	}

	/** Looks again on the approach in a row that find a surface further off
	 *  than TerrainMismatchCm before the terrain is not as detected. */
	constexpr int32 LookMismatchLooks = 3;
	/** ...and how far past the limits a curb is taken on within they may find it: the step (cm), the slopes and the
	 *  approach (deg). */
	constexpr float LookAgainStepCm = 1.0f;
	constexpr float LookAgainDeg = 1.0f;
	/** After such a look, or one that finds nothing to use, the robot is braked and the next comes this soon (s)... */
	constexpr double LookInDoubtSeconds = 0.1;
	/** ...and it is waited for this long (s, the stick held forward) before the terrain is not as detected: somebody
	 *  passing has gone by then, and the rider has had the time to let go or to pull back. */
	constexpr double LookDoubtMostSeconds = 2.0;

	/** A leg commanded this far (cm) from where it began has moved. */
	constexpr float LegMovedCm = 0.05f;

	/** The lifted-wheel clearance is sampled at this many points along the
	 *  wheel's rolling direction, across its diameter. */
	constexpr int32 SwingClearanceSamples = 9;

	/** A wheel's turn is measured between ticks no further apart than this
	 *  (s); across a longer gap the rate it last had is kept. */
	constexpr float MaxWheelTurnSampleSeconds = 0.25f;

	/** Within this (cm) of the commit point with the far depth still
	 *  unconfirmed, the robot is held there: once it has come to rest --
	 *  measured below FarDepthStoppedCmS (cm/s) -- it refuses; held
	 *  FarDepthRestSeconds (s) without coming to rest, it refuses anyway. */
	constexpr float FarDepthStopCm = 2.0f;
	constexpr float FarDepthStoppedCmS = 1.0f;
	constexpr float FarDepthRestSeconds = 2.0f;

	/** The plan checks each set of goals against the terrain every this far
	 *  (cm) along the chassis' travel, and this far beyond either end of the
	 *  stretch it holds over: the 4-bars carry their wheels a few cm fore and
	 *  aft as they rise and fall. */
	constexpr float SpanSampleCm = 2.0f;
	constexpr float SpanSlackCm = 3.0f;

	/** Where no pose serves an axle landing where the gait means it to, it
	 *  may land up to this much further on (cm), tried in these steps. */
	constexpr float MaxExtraLandingCm = 30.0f;
	constexpr float ExtraLandingStepCm = 2.0f;
	constexpr int32 NumExtraLandings = static_cast<int32>(MaxExtraLandingCm / ExtraLandingStepCm) + 1;

	/** A landing moved on comes at least this much chassis travel (cm)
	 *  before the next axle's braking point. */
	constexpr float NextLiftRoomCm = 1.0f;

	/** A support leg's command has caught up with its goal within this (cm). */
	constexpr float CaughtUpCm = 0.05f;

	/** The step detection traces this far above and below the lowest wheel
	 *  bottom, beyond the steepest the surfaces may climb or fall over the
	 *  scan and the largest step (cm). */
	constexpr double DetectTraceMarginCm = 20.0;
	constexpr double DetectBehindCm = 150.0;

	bool IsFinite(const FVector& V)
	{
		return FMath::IsFinite(V.X) && FMath::IsFinite(V.Y) && FMath::IsFinite(V.Z);
	}

	bool IsFinite(const FVector2D& V)
	{
		return FMath::IsFinite(V.X) && FMath::IsFinite(V.Y);
	}

	/** Every number a terrain carries is one, its edge vectors are unit and
	 *  at right angles. */
	bool TerrainIsSound(const FRammsCurbTerrain& T)
	{
		for (const FRammsCurbPlane* P : { &T.Near, &T.Far })
		{
			if (!IsFinite(P->Origin) || !IsFinite(P->Gradient))
			{
				return false;
			}
		}
		return IsFinite(T.EdgePoint) && IsFinite(T.EdgeNormal) && IsFinite(T.EdgeDirection)
			&& FMath::IsFinite(T.ApproachAngleDeg) && FMath::IsFinite(T.StepHeightCm) && IsFinite(T.StepHeightRangeCm)
			&& FMath::IsFinite(T.FarDepthCm) && FMath::IsNearlyEqual(T.EdgeNormal.Size(), 1.0, 1e-3)
			&& FMath::IsNearlyEqual(T.EdgeDirection.Size(), 1.0, 1e-3)
			&& FMath::Abs(FVector2D::DotProduct(T.EdgeNormal, T.EdgeDirection)) < 1e-3;
	}

	/** A 4-bar leg's wheel centre (chassis x-z, cm) from its live crank angle.
	 *  A reading a hair past an end of its range -- a servo pressed against
	 *  its stop -- is taken at that end (rammp::curb::measure_four_bar_crank;
	 *  OutReading says what it read, bOutClamped that it was). False, with
	 *  why, when the authored linkage cannot close at that angle and the
	 *  reading is further out: the leg is then somewhere its spec does not
	 *  describe, and has no height to plan or check against. */
	bool MeasureFourBar(const URammsRobotBaseComponent& Base, const FRammsCurbLeg& Leg, FVector2D& OutWheelCenter,
		FString& OutReason, float* OutReading = nullptr, bool* bOutClamped = nullptr)
	{
		const float Crank = Base.GetMotorValue(Leg.FourBar.CrankMotor);
		float		Used = Crank;
		bool		bClamped = false;
		const bool	bValid = rammp::curb::measure_four_bar_crank(RammsCurb::GeometryToLib(Leg.FourBar), Crank, rammp::curb::kCrankReadingToleranceRad,
			 RammsCurb::LibOut(OutWheelCenter), Used, bClamped);
		if (!bValid)
		{
			OutReason = FString::Printf(TEXT("leg '%s': its crank reads %.3f rad, where its 4-bar does not close (crank range "
											 "%.3f..%.3f; a reading up to %.3f rad past an end is taken at it)"),
				*Leg.Name.ToString(), Crank, Leg.FourBar.CrankRange.X, Leg.FourBar.CrankRange.Y,
				rammp::curb::kCrankReadingToleranceRad);
		}
		if (OutReading)
		{
			*OutReading = Crank;
		}
		if (bOutClamped)
		{
			*bOutClamped = bValid && bClamped;
		}
		return bValid;
	}

	/** The centre wheels' fore/aft offsets (cm) a lift of Axle tries, best
	 *  first: a corner axle's from Preferred (the full stability margin) back
	 *  towards the centre of mass; the centre axle's, which has no stability
	 *  preference, outward from Preferred, 10 cm either way. */
	TArray<float> CentreCandidates(ERammsCurbAxle Axle, float Preferred, float CenterOfMassX)
	{
		TArray<float> Out;
		if (Axle == ERammsCurbAxle::Center)
		{
			for (int32 i = 0; i <= 40; ++i)
			{
				Out.Add(Preferred + 0.5f * ((i + 1) / 2) * ((i % 2) ? 1.0f : -1.0f));
			}
		}
		else
		{
			const int32 Count = FMath::Max(1, FMath::CeilToInt(FMath::Abs(Preferred - CenterOfMassX) / 0.5f));
			for (int32 i = 0; i <= Count; ++i)
			{
				Out.Add(FMath::Lerp(Preferred, CenterOfMassX, float(i) / Count));
			}
		}
		return Out;
	}

	/** A wheel's rolling direction (world xy) on a chassis heading Forward. */
	FVector2D RollDirectionOf(const FRammsCurbLeg& Leg, const FVector& Forward)
	{
		const FVector2D F = FVector2D(Forward.X, Forward.Y).GetSafeNormal();
		const double	Theta = FMath::DegreesToRadians(Leg.Wheel.RollDirectionDeg);
		// +Y is the robot's right: a positive roll direction turns towards it.
		const FVector2D Right(-F.Y, F.X);
		return (F * FMath::Cos(Theta) + Right * FMath::Sin(Theta)).GetSafeNormal();
	}
} // namespace

URammsCurbNegotiationController::URammsCurbNegotiationController()
	: DebugState(MakePimpl<RammsCurb::FDebugViewState>())
	, Telemetry(MakePimpl<rammp::curb::RunTelemetry>())
	, Drive(MakePimpl<rammp::curb::DriveState>())
	, Level(MakePimpl<rammp::curb::LevelState>())
	, MeasureWatch(MakePimpl<rammp::monitor::ReadingWatch>())
	, Model(MakePimpl<rammp::curb::RobotModel>())
	, Schedule(MakePimpl<rammp::curb::CurbSchedule>())
	, FiveBarGrids(MakePimpl<rammp::curb::FiveBarGridCache>())
	, ReplanTask(MakePimpl<rammp::curb::PlanTask>())
	, Executor(MakePimpl<rammp::curb::Executor>())
	, CrossingInput(MakePimpl<rammp::curb::PlannerInput>())
	, ReplanInput(MakePimpl<rammp::curb::PlannerInput>())
{
	PrimaryComponentTick.bCanEverTick = true;
	// Same group as the robot base, and ahead of it: the base closes the wheel
	// velocity loops in its own tick and must see this frame's targets.
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

void URammsCurbNegotiationController::BeginPlay()
{
	Super::BeginPlay();
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
	AuthoredAssist = Assist;
	AuthoredPreferences = Preferences;
	if (URammsRobotBaseComponent* Base = EnsureBase())
	{
		Base->AddTickPrerequisiteComponent(this);
	}
	// The debug view's graphs and colour key, over the game viewport; drawn
	// only while DebugView asks for them.
	DebugDrawHandle = UDebugDrawService::Register(TEXT("Game"),
		FDebugDrawDelegate::CreateUObject(this, &URammsCurbNegotiationController::DrawDebugOverlay));
}

void URammsCurbNegotiationController::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	ClearLoadCaps();
	if (DebugDrawHandle.IsValid())
	{
		UDebugDrawService::Unregister(DebugDrawHandle);
		DebugDrawHandle.Reset();
	}
	UpdateDebugLabelOverlay(false);
	Super::EndPlay(EndPlayReason);
}

URammsRobotBaseComponent* URammsCurbNegotiationController::EnsureBase() const
{
	if (!BaseComponent)
	{
		if (const AActor* Owner = GetOwner())
		{
			BaseComponent = Owner->FindComponentByClass<URammsRobotBaseComponent>();
		}
	}
	return BaseComponent;
}

bool URammsCurbNegotiationController::IsNegotiating() const
{
	return Phase != ERammsCurbPhase::Idle && Phase != ERammsCurbPhase::Done
		&& Phase != ERammsCurbPhase::Aborted && Phase != ERammsCurbPhase::Faulted;
}

bool URammsCurbNegotiationController::HasRestoredRiderSeat() const
{
	// (Braking to rest after a fault, StepStopping still commands the seat: no hand-back has happened.)
	return bRiderSeatRestored && !IsNegotiating() && !bStopping;
}

ERammsCurbAxle URammsCurbNegotiationController::GetPhaseAxle() const
{
	if (bPerWheelCrossing)
	{
		// The axle of the latest wheel event.
		return Executor && Executor->is_running() ? RammsCurb::FromLib(Executor->get_latest_axle()) : ERammsCurbAxle::Front;
	}
	return Steps.IsValidIndex(StepIndex) ? Steps[StepIndex].Axle : ERammsCurbAxle::Front;
}

TArray<float> URammsCurbNegotiationController::GetWheelProgress() const
{
	TArray<float> Out;
	for (const FLegState& State : LegState)
	{
		Out.Add(State.Progress);
	}
	return Out;
}

TArray<FVector2D> URammsCurbNegotiationController::GetLegHeights() const
{
	TArray<FVector2D> Out;
	for (const FLegState& State : LegState)
	{
		Out.Add(FVector2D(State.CmdZ, State.MeasuredZ));
	}
	return Out;
}

TArray<float> URammsCurbNegotiationController::GetWheelClearance() const
{
	TArray<float> Out;
	for (const FLegState& State : LegState)
	{
		Out.Add(State.WheelBottom);
	}
	return Out;
}

FRammsCurbRunStats URammsCurbNegotiationController::GetRunStats() const
{
	return Telemetry ? RammsCurb::FromLib(Telemetry->stats.get()) : FRammsCurbRunStats();
}

FVector2D URammsCurbNegotiationController::GetDriveSpeed() const
{
	return FVector2D(DriveSpeed, Telemetry ? Telemetry->motion.get_speed() : 0.0f);
}

TArray<FRammsCurbWheelStatus> URammsCurbNegotiationController::GetWheelStatus() const
{
	TArray<FRammsCurbWheelStatus> Out;
	if (bPerWheelCrossing && Phase != ERammsCurbPhase::Idle && LegState.Num() == Legs.Num())
	{
		const bool bRunning = Executor && Executor->is_running() && Executor->get_wheels().size() == Legs.Num();
		const bool bStopped = Phase == ERammsCurbPhase::Faulted || Phase == ERammsCurbPhase::Aborted;
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			const FLegState&	  State = LegState[i];
			const float			  R = Legs[i].WheelRadiusCm;
			FRammsCurbWheelStatus W;
			W.Leg = Legs[i].Name;
			W.PastEdgeCm = State.Progress;
			W.CmdZ = State.CmdZ;
			W.MeasZ = State.MeasuredZ;
			double Surface = 0.0;
			if (State.bHasWorld && TraceSurface(State.WheelWorld, State.WheelWorld.Z + 2.0 * R, State.WheelWorld.Z - R - 100.0, Surface))
			{
				W.SurfaceZ = static_cast<float>(Surface);
				W.ClearanceCm = static_cast<float>(State.WheelWorld.Z - R - Surface);
				W.bContact = W.ClearanceCm <= ContactToleranceCm;
			}
			else
			{
				W.SurfaceZ = static_cast<float>(State.WheelWorld.Z - R - State.WheelBottom);
				W.ClearanceCm = State.WheelBottom;
			}
			W.LegTorqueNm = State.TauMeanNm;
			W.LegTorquePeakNm = State.TauPeakNm;
			W.CapBoundShare = State.CapBoundShare;
			W.LoadEstimateN = State.bLoad ? State.LoadN : 0.0f;
			if (bRunning)
			{
				const rammp::curb::ExecWheel& E = Executor->get_wheels()[i];
				W.State = RammsCurb::FromLib(E.state);
				const bool					  bBack = Executor->is_going_back();
				const rammp::curb::WheelPlan& P = Executor->get_plan().wheels[i];
				W.Plane = bBack ? 1 - E.plane : E.plane;
				W.LoadShareN = static_cast<float>(E.load_share_n);
				W.LoadCapN = static_cast<float>(E.load_cap_n);
				W.WindowLo = static_cast<float>(bBack ? -P.d_down : P.d_up);
				W.WindowHi = static_cast<float>(bBack ? -P.d_up : P.d_down);
			}
			else
			{
				W.State = W.bContact ? ERammsCurbWheelState::Planted : ERammsCurbWheelState::Held;
			}
			if (bStopped && W.State != ERammsCurbWheelState::Planted)
			{
				W.State = ERammsCurbWheelState::Held;
			}
			Out.Add(W);
		}
		return Out;
	}
	if (Phase == ERammsCurbPhase::Idle || LegState.Num() != Legs.Num() || !Steps.IsValidIndex(StepIndex))
	{
		return Out;
	}
	const FStep& S = Steps[StepIndex];
	const float	 StepHeight = ActiveProfile.StepHeightCm;
	const bool	 bClimb = StepHeight > 0.0f;
	const bool	 bStopped = Phase == ERammsCurbPhase::Faulted || Phase == ERammsCurbPhase::Aborted;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		const FLegState&	 State = LegState[i];
		const FAxleGoal&	 Goal = S.Axles[static_cast<int32>(Leg.Axle)];
		const float			 R = Leg.WheelRadiusCm;

		FRammsCurbWheelStatus W;
		W.Leg = Leg.Name;
		W.PastEdgeCm = State.Progress;
		// The braking limits and the landing spot of the per-axle gait: a
		// loaded wheel stops FaceMargin short of the face (its tyre, a radius
		// ahead of its centre) or EdgeMargin short of the lip, and lands
		// past the far end of a skewed edge.
		W.WindowLo = bClimb ? -Tuning.FaceMargin - R : -Tuning.EdgeMargin;
		W.WindowHi = (bClimb ? Tuning.LandingOverlap : R + Tuning.DropClearance) + ActiveProfile.EdgeSkewCm;
		W.CmdZ = State.CmdZ;
		W.MeasZ = State.MeasuredZ;

		double Surface = 0.0;
		if (State.bHasWorld
			&& TraceSurface(State.WheelWorld, State.WheelWorld.Z + 2.0 * R, State.WheelWorld.Z - R - 100.0, Surface))
		{
			W.SurfaceZ = static_cast<float>(Surface);
			W.ClearanceCm = static_cast<float>(State.WheelWorld.Z - R - Surface);
			W.bContact = W.ClearanceCm <= ContactToleranceCm;
		}
		else
		{
			// Nothing under it the traces can see: the surface it follows, as
			// detected.
			W.SurfaceZ = static_cast<float>(State.WheelWorld.Z - R - State.WheelBottom);
			W.ClearanceCm = State.WheelBottom;
		}

		// The far side, or on its way there.
		W.Plane = Goal.bFar ? 1 : 0;

		const bool bStepAxle = PhaseNamesAxle(Phase) && S.Axle == Leg.Axle;
		switch (Goal.Goal)
		{
			case ELegGoal::Swing:
				W.State = bStepAxle && Phase == ERammsCurbPhase::Lift ? ERammsCurbWheelState::Lifting
																	  : ERammsCurbWheelState::Clear;
				break;
			case ELegGoal::Support:
				W.State = bStepAxle && Phase == ERammsCurbPhase::Plant
					? (W.bContact ? ERammsCurbWheelState::Loading : ERammsCurbWheelState::Planting)
					: ERammsCurbWheelState::Planted;
				break;
			default: // Hold: the stance the robot drove up in
				W.State = W.bContact ? ERammsCurbWheelState::Planted : ERammsCurbWheelState::Held;
				break;
		}
		if (bStopped && W.State != ERammsCurbWheelState::Planted)
		{
			// A crossing that stopped leaves every leg on its last target.
			W.State = ERammsCurbWheelState::Held;
		}
		Out.Add(W);
	}
	return Out;
}

// --- set-up ----------------------------------------------------------------------

bool URammsCurbNegotiationController::ResolveLegs(FString& OutReason)
{
	AActor* Owner = GetOwner();
	if (!Owner || !EnsureBase())
	{
		OutReason = TEXT("no RammsRobotBaseComponent on this robot");
		return false;
	}

	// The legs are about to be resolved afresh: no load cap of before stays on; and the robot model is built anew,
	// so the debug view's own (its measure while no crossing runs) is built again from the same at its next measure.
	ClearLoadCaps();
	if (DebugState)
	{
		DebugState->bIdleModelTried = false;
	}
	FiveBarReachCache.Reset();
	int32 PerAxle[3] = { 0, 0, 0 };
	int32 CornerPivots[3] = { 0, 0, 0 };
	int32 CornerSides[2] = { 0, 0 }; // corner 4-bars at +Y, at -Y
	LegState.SetNum(Legs.Num());
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		FLegState&			 State = LegState[i];
		State = FLegState();
		++PerAxle[static_cast<int32>(Leg.Axle)];
		if (Leg.Wheel.MotorId.IsNone())
		{
			OutReason = FString::Printf(TEXT("leg '%s' names no wheel motor"), *Leg.Name.ToString());
			return false;
		}
		if (Leg.Kind == ERammsCurbLegKind::FourBar)
		{
			if (Leg.FourBar.CrankMotor.IsNone())
			{
				OutReason = FString::Printf(TEXT("leg '%s' names no crank motor"), *Leg.Name.ToString());
				return false;
			}
			State.LoadMotors[0] = Leg.FourBar.CrankMotor;
			State.NumLoadMotors = 1;
			State.HeightRange = URamms4BarKinematics::GetHeightRange(Leg.FourBar);
			if (State.HeightRange.X >= State.HeightRange.Y)
			{
				OutReason = FString::Printf(TEXT("leg '%s': its 4-bar spec closes nowhere in its crank range"),
					*Leg.Name.ToString());
				return false;
			}
			// The crank solver brackets a height between the two ends of
			// CrankRange, so the leg has to close at both ends and move its wheel
			// one way only in between. A range authored past where the linkage
			// assembles would send every height command to one end stop.
			const int32 Samples = 64;
			double		PrevZ = 0.0;
			double		Trend = 0.0;
			for (int32 s = 0; s <= Samples; ++s)
			{
				bool		 bValid = false;
				const float	 Crank = FMath::Lerp(Leg.FourBar.CrankRange.X, Leg.FourBar.CrankRange.Y, float(s) / Samples);
				const double Z = URamms4BarKinematics::ComputeWheelCenter(Leg.FourBar, Crank, bValid).Y;
				if (!bValid)
				{
					OutReason = FString::Printf(TEXT("leg '%s': its 4-bar does not close at crank %.3f rad, inside "
													 "its crank range %.3f..%.3f"),
						*Leg.Name.ToString(), Crank, Leg.FourBar.CrankRange.X, Leg.FourBar.CrankRange.Y);
					return false;
				}
				if (s > 0)
				{
					Trend = Trend != 0.0 ? Trend : FMath::Sign(Z - PrevZ);
					if ((Z - PrevZ) * Trend < -1e-3)
					{
						OutReason = FString::Printf(TEXT("leg '%s': its wheel height is not monotonic in the "
														 "crank across its crank range"),
							*Leg.Name.ToString());
						return false;
					}
				}
				PrevZ = Z;
			}
			++CornerPivots[static_cast<int32>(Leg.Axle)];
			if (Leg.Axle != ERammsCurbAxle::Center)
			{
				++(IsPlusY(Leg) ? CornerSides[0] : CornerSides[1]);
			}
		}
		else
		{
			for (UActorComponent* Component : Owner->GetComponents())
			{
				URamms5BarLinkageController* FiveBar = Cast<URamms5BarLinkageController>(Component);
				if (FiveBar && FiveBar->GetFName() == Leg.FiveBarComponent)
				{
					State.FiveBar = FiveBar;
					break;
				}
			}
			if (!State.FiveBar)
			{
				OutReason = FString::Printf(TEXT("leg '%s': no 5-bar controller named '%s'"),
					*Leg.Name.ToString(), *Leg.FiveBarComponent.ToString());
				return false;
			}
			bool bValid = false;
			State.HeightRange = State.FiveBar->GetReachableExtent(true, bValid);
			// Its hips' speed (the base's motor specs), for the walks
			// (ExecLeg::hip_max_rate): the spec the 5-bar resolves, its table's row
			// over its inline one.
			State.HipMaxRate = FVector2D::ZeroVector;
			State.HipMaxAccel = FVector2D::ZeroVector;
			const FRamms5BarLinkageSpec* Spec = &State.FiveBar->Linkage;
			if (State.FiveBar->KinematicTable && !State.FiveBar->LinkageRow.IsNone())
			{
				if (const FRamms5BarLinkageSpec* Row = State.FiveBar->KinematicTable->FindRow<FRamms5BarLinkageSpec>(State.FiveBar->LinkageRow, TEXT("curb hips")))
				{
					Spec = Row;
				}
			}
			FRammsMotorSpec Motor;
			if (const URammsRobotBaseComponent* Base = EnsureBase())
			{
				// (And how hard their profiles change their rates, ExecLeg::hip_max_accel.)
				if (Base->GetMotorSpec(Spec->ProximalMotorA, Motor))
				{
					State.HipMaxRate.X = FMath::Max(0.0f, Motor.MaxVelocity);
					State.HipMaxAccel.X = FMath::Max(0.0f, Motor.MaxAcceleration);
				}
				if (Base->GetMotorSpec(Spec->ProximalMotorB, Motor))
				{
					State.HipMaxRate.Y = FMath::Max(0.0f, Motor.MaxVelocity);
					State.HipMaxAccel.Y = FMath::Max(0.0f, Motor.MaxAcceleration);
				}
			}
			State.LoadMotors[0] = Spec->ProximalMotorA;
			State.LoadMotors[1] = Spec->ProximalMotorB;
			State.NumLoadMotors = !Spec->ProximalMotorA.IsNone() && !Spec->ProximalMotorB.IsNone() ? 2 : 0;
		}
	}
	for (int32 Axle = 0; Axle < 3; ++Axle)
	{
		if (PerAxle[Axle] == 0)
		{
			OutReason = FString::Printf(TEXT("no legs on the %s axle"), AxleName(static_cast<ERammsCurbAxle>(Axle)));
			return false;
		}
	}
	// The chassis is located from the corner crank pivots, which are fixed on
	// it; that needs pivots both ahead of and behind the middle.
	if (CornerPivots[0] == 0 || CornerPivots[2] == 0)
	{
		OutReason = TEXT("need 4-bar legs on both the front and rear axles to measure the chassis");
		return false;
	}
	// Roll -- and with it the tilt safety check -- comes from corner pivots on
	// either side, told apart by the sign of their wheel's Position.Y.
	if (CornerSides[0] == 0 || CornerSides[1] == 0)
	{
		OutReason = TEXT("need corner 4-bar legs on both sides (Wheel.Position.Y > 0 and < 0) to measure roll");
		return false;
	}

	// The robot model: each 4-bar's table, each 5-bar's zero pose, where the
	// centre of mass is with the legs where they are, the belly.
	TArray<FVector2D> ZeroPoses;
	ZeroPoses.Init(FVector2D::ZeroVector, Legs.Num());
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		if (LegState[i].FiveBar && !RammsCurb::FiveBarZeroPose(*LegState[i].FiveBar, ZeroPoses[i]) && Legs[i].MovingMassKg > 0.0f
			&& Tuning.RobotMassKg > 0.0f)
		{
			OutReason = FString::Printf(TEXT("leg '%s': its 5-bar does not close with both hips at 0, the zero pose its MovingMassKg "
											 "is reckoned from"),
				*Legs[i].Name.ToString());
			return false;
		}
	}
	if (!Model || !rammp::curb::build_robot_model(RammsCurb::ToLib(Legs), RammsCurb::ToLib(Tuning), RammsCurb::ToLib(ZeroPoses), *Model, RammsCurb::LibOut(OutReason)))
	{
		return false;
	}
	if (!ResolveSeat(OutReason))
	{
		return false;
	}
	PrimeMotorEfforts();
	return true;
}

bool URammsCurbNegotiationController::ResolveSeat(FString& OutReason)
{
	// (Afresh; the rider's setting as the last crossing left it is kept apart:
	// bSeatKept.)
	SeatState = FSeatState();
	Model->seat = rammp::curb::ModelSeat();
	if (!Seat.IsSet())
	{
		return true;
	}
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base)
	{
		OutReason = TEXT("no RammsRobotBaseComponent to drive the seat through");
		return false;
	}
	for (const FName& Motor : { Seat.Linkage.ProximalMotorA, Seat.Linkage.ProximalMotorB, Seat.TiltMotor })
	{
		if (!Motor.IsNone() && !Base->HasMotor(Motor))
		{
			OutReason = FString::Printf(TEXT("the seat's motor '%s' is not in the motor registry"), *Motor.ToString());
			return false;
		}
	}
	const rammp::curb::SeatPose Zero = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), rammp::Vec2d{});
	if (!Zero.valid)
	{
		const std::string Problem = rammp::linkage::problem(RammsCurb::GeometryToLib(Seat.Linkage));
		OutReason = Problem.empty() ? FString(TEXT("the seat's 5-bar does not close with both motors at 0, its zero pose"))
									: TEXT("the seat's 5-bar is not one: ") + RammsCurb::FromLib(Problem);
		return false;
	}
	SeatState.ZeroPivot = RammsCurb::FromLib(Zero.pivot);
	SeatState.LinkAngle0 = Zero.link_angle;
	SeatState.HeightCm = Seat.HeightCm != 0.0f ? Seat.HeightCm : Zero.pivot.y();
	auto RangeOf = [&](FName Motor) {
		FRammsMotorSpec Spec;
		return Base->GetMotorSpec(Motor, Spec) ? Spec.ControlRange : FVector2D(1.0, 0.0);
	};
	bool bReaches = false;
	SeatState.XRange = RammsCurb::FromLib(rammp::curb::seat_reach_x(RammsCurb::GeometryToLib(Seat), SeatState.HeightCm, rammp::Vec2d{},
		RammsCurb::ToLib(RangeOf(Seat.Linkage.ProximalMotorA)), RammsCurb::ToLib(RangeOf(Seat.Linkage.ProximalMotorB)), bReaches));
	if (!bReaches)
	{
		OutReason = FString::Printf(TEXT("the seat cannot hold its pivot at %.1f cm (HeightCm) over its zero pose"), SeatState.HeightCm);
		return false;
	}
	SeatState.CrossingHeightCm = SeatState.HeightCm;
	SeatState.CrossingXRange = SeatState.XRange;
	// The rider's seat is put back within the seat's own controls' mode limits (RiderSeatTargets), which they author
	// against their own description of the seat: one that puts the pivot or the platform elsewhere than this one does,
	// where the seat stands, is said (once).
	if (Seat.bRestoreRiderSeat && !bSeatControlsMismatchSaid)
	{
		const URammsSeatMechanismController* SeatControls = GetOwner() ? GetOwner()->FindComponentByClass<URammsSeatMechanismController>() : nullptr;
		bool								 bTheirs = false, bTheirTilt = false;
		const FVector2D						 Theirs = SeatControls ? SeatControls->GetPivot(bTheirs) : FVector2D::ZeroVector;
		const float							 TheirTilt = SeatControls ? SeatControls->GetTiltDeg(bTheirTilt) : 0.0f;
		const rammp::curb::SeatPose			 Ours =
			rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), rammp::Vec2d(Base->GetMotorValue(Seat.Linkage.ProximalMotorA), Base->GetMotorValue(Seat.Linkage.ProximalMotorB)));
		const double OurTilt = Ours.valid ? FMath::RadiansToDegrees(rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(Seat), Ours.link_angle, SeatState.LinkAngle0,
								   Seat.TiltMotor.IsNone() ? 0.0 : static_cast<double>(Base->GetMotorValue(Seat.TiltMotor))))
										  : 0.0;
		if (SeatControls && SeatControls->ModeLimits.Num() > 0 && bTheirs && Ours.valid
			&& ((Theirs - RammsCurb::FromLib(Ours.pivot)).Size() > 0.01 || (bTheirTilt && FMath::Abs(static_cast<double>(TheirTilt) - OurTilt) > 0.01)))
		{
			bSeatControlsMismatchSaid = true;
			UE_LOG(LogRammsCurb, Warning,
				TEXT("[Curb] '%s': the seat's own controls describe another seat than Seat: where it stands they put its pivot at (%+.2f, %.2f) cm, "
					 "tilted %+.2f deg, the crossing at (%+.2f, %.2f) cm, %+.2f deg. The rider's seat is put back no further forward than their mode "
					 "limits (ModeLimits), read against the crossing's description"),
				*GetNameSafe(GetOwner()), Theirs.X, Theirs.Y, TheirTilt, Ours.pivot.x(), Ours.pivot.y(), OurTilt);
		}
	}
	// The rider's own seat, for the height the crossing holds (bHoldRiderHeight) and the one it hands back
	// (bRestoreRiderSeat).
	ReadRiderSeat();
	if (Seat.bHoldRiderHeight)
	{
		ChooseRiderHeight(RangeOf(Seat.Linkage.ProximalMotorA), RangeOf(Seat.Linkage.ProximalMotorB));
	}
	rammp::curb::ModelSeat& S = Model->seat;
	rammp::curb::model_seat_lumps(RammsCurb::GeometryToLib(Seat), Zero.pivot, S);
	S.height_cm = SeatState.HeightCm;
	S.x_range = RammsCurb::ToLib(SeatState.XRange);
	S.max_pitch_rad = FMath::DegreesToRadians(static_cast<double>(Seat.MaxPitchDeg));
	S.tilts = !Seat.TiltMotor.IsNone();
	S.shift_speed_cm_s = Seat.ShiftSpeedCmS;
	S.aft_speed_up_cm_s = Seat.AftSpeedUpCmS;
	S.fore_slow_down_cm_s = Seat.ForeSlowDownCmS;
	S.shift_accel_cm_s2 = Seat.ShiftAccelCmS2;
	if (Tuning.RobotMassKg > 0.0f && S.moving_mass_kg() >= Tuning.RobotMassKg)
	{
		OutReason = FString::Printf(TEXT("the seat's masses add up to %.1f kg, as much as the whole robot (RobotMassKg %.1f)"), S.moving_mass_kg(),
			Tuning.RobotMassKg);
		return false;
	}
	SeatState.bResolved = true;
	return true;
}

void URammsCurbNegotiationController::ReadRiderSeat()
{
	RiderSeat = FRiderSeat();
	const URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base || !Seat.IsSet())
	{
		return;
	}
	// From the motors' commands where they have them (a loaded servo sits short of its command), as the take-over
	// reads the rider's pitch (CommandSeat).
	bool	   bAll = true;
	const auto Commanded = [Base, &bAll](FName Motor) {
		float Value = 0.0f;
		if (Base->GetMotorCommand(Motor, Value))
		{
			return Value;
		}
		bAll = false;
		return Base->GetMotorValue(Motor);
	};
	const bool bTilts = !Seat.TiltMotor.IsNone();
	float	   Now[3] = { Commanded(Seat.Linkage.ProximalMotorA), Commanded(Seat.Linkage.ProximalMotorB), bTilts ? Commanded(Seat.TiltMotor) : 0.0f };
	// A level assist's seat trim folded into the tilt's command by a crossing before this one, there still: not the
	// rider's own setting.
	if (const URammsLevelAssistComponent* const LevelAssist = LevelAssistOf(*this); LevelAssist && bTilts)
	{
		Now[2] = static_cast<float>(rammp::curb::seat_tilt_less_trim(RammsCurb::GeometryToLib(Seat), Now[2], FMath::DegreesToRadians(static_cast<double>(LevelAssist->GetFoldedSeatTrimDeg()))));
	}
	// Commanded as the last crossing left it, nobody having set the seat since: the rider's seat is the one that
	// crossing found (rammp::curb::seat_own_pitch_at_take_over, for the pitch).
	if (bSeatKeptRider && bSeatKept && bAll && bTilts)
	{
		bool bSame = true;
		for (int32 i = 0; i < 3; ++i)
		{
			bSame = bSame && FMath::IsNearlyEqual(SeatKeptCommands[i], Now[i], 1e-5f);
		}
		if (bSame)
		{
			RiderSeat = SeatKeptRider;
			RiderSeat.bCommands = false;
			return;
		}
	}
	const rammp::curb::SeatPose Pose = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), rammp::Vec2d(Now[0], Now[1]));
	if (!Pose.valid)
	{
		return;
	}
	RiderSeat.bValid = true;
	RiderSeat.Pivot = RammsCurb::FromLib(Pose.pivot);
	RiderSeat.PitchRad = rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(Seat), Pose.link_angle, SeatState.LinkAngle0, Now[2]);
	RiderSeat.bCommands = bAll;
	FMemory::Memcpy(RiderSeat.Commands, Now, sizeof(Now));
}

void URammsCurbNegotiationController::ChooseRiderHeight(FVector2D RangeA, FVector2D RangeB)
{
	const double Crossing = SeatState.CrossingHeightCm;
	if (!RiderSeat.bValid)
	{
		SeatState.HeightNote = FString::Printf(TEXT("the rider's seat height could not be read: held at the crossing's %.1f cm"), Crossing);
		return;
	}
	const double Rider = RiderSeat.Pivot.Y;
	if (FMath::Abs(Rider - Crossing) <= RiderHeightSameCm)
	{
		return; // the crossing's own
	}
	// Where the seat stands against where its motors are commanded now: one that does not hold its place under its load
	// is not planned as if it held the rider's. (Commanded now, not the rider's seat: a seat still commanded as the last
	// crossing left it -- moved fore/aft, then faulted or stopped, no hand-back -- has the rider's seat that crossing
	// found, not where it is now.)
	if (const URammsRobotBaseComponent* Base = EnsureBase())
	{
		const rammp::curb::SeatPose Stands = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat),
			rammp::Vec2d(Base->GetMotorValue(Seat.Linkage.ProximalMotorA), Base->GetMotorValue(Seat.Linkage.ProximalMotorB)));
		const rammp::curb::SeatPose Commanded = CommandedSeatPose(*Base, Seat);
		const double				Off = Stands.valid && Commanded.valid ? rammp::length(Stands.pivot - Commanded.pivot) : 0.0;
		if (Off > RiderSeatHoldsCm)
		{
			SeatState.HeightNote = FString::Printf(TEXT("the seat stands %.1f cm from where it is commanded (it does not hold the rider's place under its load): held at the crossing's %.1f cm"),
				Off, Crossing);
			return;
		}
	}
	// From the rider's height toward the crossing's: the first the mechanism shifts at by MinRiderHeightReachCm (near
	// the top or the bottom of its reach the band it shifts over narrows to nothing).
	const double Toward = Crossing > Rider ? 1.0 : -1.0;
	const double Needed = FMath::Max(0.0, static_cast<double>(Seat.MinRiderHeightReachCm));
	for (double Z = Rider; (Crossing - Z) * Toward > RiderHeightSameCm; Z += Toward * RiderHeightSameCm)
	{
		// At the rider's own height the reach is scanned from the rider's own place (its motors' angles): their fore/aft
		// is in it, on the scan's grid through it, whether or not the zero pose's fore/aft is reached at that height -- a
		// crossing that finishes at the rider's fore/aft then leaves the hand-back nothing to move. Below it, from the zero
		// pose's.
		bool			bReaches = false;
		const FVector2D Hint = Z == Rider ? FVector2D(RiderSeat.Commands[0], RiderSeat.Commands[1]) : FVector2D::ZeroVector;
		const FVector2D Reach = RammsCurb::FromLib(
			rammp::curb::seat_reach_x(RammsCurb::GeometryToLib(Seat), Z, RammsCurb::ToLib(Hint), RammsCurb::ToLib(RangeA), RammsCurb::ToLib(RangeB), bReaches));
		if (bReaches && Reach.Y - Reach.X >= Needed - 1e-9)
		{
			SeatState.HeightCm = Z;
			SeatState.XRange = Reach;
			SeatState.bFallback = true;
			if (Z != Rider)
			{
				SeatState.HeightNote = FString::Printf(TEXT("the rider's %.1f cm is past where the seat shifts %.0f cm for a crossing: held at %.1f cm"), Rider, Needed, Z);
			}
			return;
		}
	}
	SeatState.HeightNote = FString::Printf(TEXT("the rider's %.1f cm is past where the seat shifts %.0f cm for a crossing: held at the crossing's %.1f cm"), Rider, Needed, Crossing);
}

bool URammsCurbNegotiationController::RiderSeatTargets(FName ModeId, TArray<FRammsStanceMotorTarget>& OutTargets, FVector2D* OutPivot) const
{
	OutTargets.Reset();
	const URammsRobotBaseComponent* Base = SeatState.bResolved ? EnsureBase() : nullptr;
	if (!Seat.bRestoreRiderSeat || !RiderSeat.bValid || !Base || ModeId.IsNone())
	{
		return false;
	}
	FVector2D Pivot = RiderSeat.Pivot;
	// The rider's own pitch against the chassis: as the crossing took the seat where it has (its take-over reads it
	// with a level assist's trim taken off), else as found.
	const double Pitch = SeatState.bCmd ? SeatState.PitchOwn : RiderSeat.PitchRad;
	// No further forward than the seat's limit in that mode.
	bool bClamped = false;
	if (const URammsSeatMechanismController* SeatControls = GetOwner() ? GetOwner()->FindComponentByClass<URammsSeatMechanismController>() : nullptr)
	{
		const FRammsSeatModeLimit* Limit = SeatControls->ModeLimits.FindByPredicate([ModeId](const FRammsSeatModeLimit& L) { return L.ModeId == ModeId; });
		if (Limit && Pivot.X > static_cast<double>(Limit->MaxForeAftCm) + RiderSeatLimitSlackCm)
		{
			Pivot.X = Limit->MaxForeAftCm;
			bClamped = true;
		}
	}
	const bool	bTilts = !Seat.TiltMotor.IsNone();
	const FName Motors[3] = { Seat.Linkage.ProximalMotorA, Seat.Linkage.ProximalMotorB, Seat.TiltMotor };
	const auto	WithinRanges = [Base, &Motors, bTilts](const float(&Angles)[3]) {
		 for (int32 i = 0; i < (bTilts ? 3 : 2); ++i)
		 {
			 FRammsMotorSpec Spec;
			 if (Base->GetMotorSpec(Motors[i], Spec) && Spec.ControlRange.X < Spec.ControlRange.Y
				 && (Angles[i] < Spec.ControlRange.X - 1e-4f || Angles[i] > Spec.ControlRange.Y + 1e-4f))
			 {
				 return false;
			 }
		 }
		 return true;
	};
	float Angles[3] = { 0.0f, 0.0f, 0.0f };
	if (!bClamped && RiderSeat.bCommands && FMath::Abs(Pitch - RiderSeat.PitchRad) <= 1e-6)
	{
		// The commands as the rider had them, to the bit.
		FMemory::Memcpy(Angles, RiderSeat.Commands, sizeof(Angles));
		if (!WithinRanges(Angles))
		{
			return false;
		}
	}
	else
	{
		// At the rider's height where the mechanism reaches it there (the rider's fore/aft, or the mode's limit), else
		// the nearest height toward the crossing's own that it does: a seat raised as far as it goes forward of the
		// limit comes back to the limit as high as it goes there.
		const FVector2D Hint = RiderSeat.bCommands ? FVector2D(RiderSeat.Commands[0], RiderSeat.Commands[1]) : SeatState.CmdAngles;
		const double	Toward = SeatState.CrossingHeightCm >= Pivot.Y ? 1.0 : -1.0;
		const double	Span = FMath::Abs(SeatState.CrossingHeightCm - Pivot.Y);
		bool			bSolved = false;
		for (double Moved = 0.0; Moved <= Span + 1e-9 && !bSolved; Moved += RiderHeightSameCm)
		{
			const FVector2D		 At(Pivot.X, Pivot.Y + Toward * Moved);
			FVector2D			  Solved = FVector2D::ZeroVector;
			rammp::curb::SeatPose Pose;
			if (!rammp::curb::seat_solve(RammsCurb::GeometryToLib(Seat), RammsCurb::ToLib(At), RammsCurb::ToLib(Hint), RammsCurb::LibOut(Solved), &Pose))
			{
				continue;
			}
			Angles[0] = static_cast<float>(Solved.X);
			Angles[1] = static_cast<float>(Solved.Y);
			Angles[2] = bTilts ? static_cast<float>(rammp::curb::seat_tilt_for(RammsCurb::GeometryToLib(Seat), Pose.link_angle, SeatState.LinkAngle0, Pitch)) : 0.0f;
			bSolved = WithinRanges(Angles);
			if (bSolved)
			{
				Pivot = At;
			}
		}
		if (!bSolved)
		{
			return false;
		}
	}
	for (int32 i = 0; i < (bTilts ? 3 : 2); ++i)
	{
		FRammsStanceMotorTarget& Target = OutTargets.AddDefaulted_GetRef();
		Target.MotorId = Motors[i];
		Target.Target = Angles[i];
	}
	if (OutPivot)
	{
		*OutPivot = Pivot;
	}
	return true;
}

void URammsCurbNegotiationController::SeatHeightIntoInput(const rammp::curb::CurbSchedule& Plan, rammp::curb::PlannerInput& Input) const
{
	if (Plan.seat_fallback && Input.seat_fallback.set)
	{
		Input.model.seat.height_cm = Input.seat_fallback.height_cm;
		Input.model.seat.x_range = Input.seat_fallback.x_range;
	}
	// Planned at the height it holds from here: a re-plan of it holds it too.
	Input.seat_fallback = rammp::curb::PlannerInput::SeatFallback();
}

void URammsCurbNegotiationController::AdoptSeatHeight(const rammp::curb::CurbSchedule& Plan, bool bForRun)
{
	if (!SeatState.bResolved || !Model)
	{
		return;
	}
	if (Plan.seat_fallback && SeatState.bFallback)
	{
		const double Was = SeatState.HeightCm;
		SeatState.HeightCm = SeatState.CrossingHeightCm;
		SeatState.XRange = SeatState.CrossingXRange;
		SeatState.bLowered = true;
		// (The height the plan fell back from: the rider's own, or the nearest to it where the seat shifts enough.)
		SeatState.HeightNote = RammsCurb::FromLib(Plan.seat_fallback_why)
			+ (RiderSeat.bValid && FMath::Abs(Was - RiderSeat.Pivot.Y) <= 1e-6
					? FString(TEXT(", the rider's"))
					: FString::Printf(TEXT(", the nearest to the rider's %.1f cm where the seat shifts %.0f cm"), RiderSeat.Pivot.Y,
						FMath::Max(0.0, static_cast<double>(Seat.MinRiderHeightReachCm))));
		Model->seat.height_cm = SeatState.HeightCm;
		Model->seat.x_range = RammsCurb::ToLib(SeatState.XRange);
		const FString Line = FString::Printf(TEXT("t=%5.2fs the seat to be %s from %.1f to the crossing's %.1f cm for this curb: %s"), Elapsed,
			Was > SeatState.HeightCm ? TEXT("lowered") : TEXT("raised"), Was, SeatState.HeightCm, *SeatState.HeightNote);
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *Line);
	}
	// Planned at the height it holds from here: re-plans hold it too.
	SeatState.bFallback = false;
	// (A look at a crossing -- CheckFeasibility, StartReplan -- leaves the last run's figures as they are.)
	if (Telemetry && bForRun)
	{
		const bool bRider = Seat.bHoldRiderHeight && RiderSeat.bValid;
		Telemetry->stats.set_seat(static_cast<float>(SeatState.HeightCm), bRider ? static_cast<float>(RiderSeat.Pivot.Y) : 0.0f,
			bRider && FMath::Abs(RiderSeat.Pivot.Y - SeatState.HeightCm) > RiderHeightSameCm);
	}
}

FString URammsCurbNegotiationController::SeatHeightWords() const
{
	// Held at another height than the rider's: the rider's did not fit (a plan fell back), or the seat does not hold it,
	// or the mechanism does not shift enough there.
	if (!SeatState.bResolved || !Seat.bHoldRiderHeight || !RiderSeat.bValid || SeatState.HeightNote.IsEmpty()
		|| FMath::Abs(RiderSeat.Pivot.Y - SeatState.HeightCm) <= RiderHeightSameCm)
	{
		return FString();
	}
	return FString::Printf(TEXT("seat %s to %.0f cm for this curb: %s"), RiderSeat.Pivot.Y > SeatState.HeightCm ? TEXT("lowered") : TEXT("raised"), SeatState.HeightCm,
		*SeatState.HeightNote);
}

void URammsCurbNegotiationController::MeasuredSeat(rammp::curb::MeasuredSeat& Out) const
{
	Out = rammp::curb::MeasuredSeat();
	const URammsRobotBaseComponent* Base = SeatState.bResolved ? EnsureBase() : nullptr;
	if (!Base)
	{
		return;
	}
	const FVector2D			   Angles(Base->GetMotorValue(Seat.Linkage.ProximalMotorA), Base->GetMotorValue(Seat.Linkage.ProximalMotorB));
	const rammp::curb::SeatPose P = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), RammsCurb::ToLib(Angles));
	if (!P.valid)
	{
		return;
	}
	Out.valid = true;
	Out.pivot = P.pivot;
	Out.pitch_rad = rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(Seat), P.link_angle, SeatState.LinkAngle0,
		Seat.TiltMotor.IsNone() ? 0.0 : static_cast<double>(Base->GetMotorValue(Seat.TiltMotor)));
}

void URammsCurbNegotiationController::CommandSeat(double X, float DeltaTime)
{
	URammsRobotBaseComponent* Base = SeatState.bResolved ? EnsureBase() : nullptr;
	if (!Base || !FMath::IsFinite(X))
	{
		return;
	}
	if (!SeatState.bCmd)
	{
		SeatState.CmdAngles = FVector2D(Base->GetMotorValue(Seat.Linkage.ProximalMotorA), Base->GetMotorValue(Seat.Linkage.ProximalMotorB));
		SeatState.bCmd = true;
		// The crossing takes the seat now, with the legs it already has: a level assist that was levelling puts its seat
		// trim into the tilt's own command first (the motor told nothing), so that the command read back below is where
		// the seat stands. Until this, the trim was still on the seat as the level assist left it -- a crossing that
		// never gets here (called off before it ran) has not touched the seat at all.
		URammsLevelAssistComponent* const LevelAssist = LevelAssistOf(*this);
		if (LevelAssist && !Seat.TiltMotor.IsNone())
		{
			LevelAssist->YieldSeatTo(this);
		}
		// The rider's attitude as the crossing found it -- level in the
		// outdoor stance, or wherever the seat's own controls had tilted it --
		// from the motors' commands where they have them (a loaded servo sits
		// short of its command).
		const auto Commanded = [Base](FName Motor) {
			float Value = 0.0f;
			return static_cast<double>(Base->GetMotorCommand(Motor, Value) ? Value : Base->GetMotorValue(Motor));
		};
		const rammp::curb::SeatPose Start = CommandedSeatPose(*Base, Seat);
		// (Against the base: the rider's own setting, which they are brought to
		// as the base levels in -- StepSeatPitchRef. Where the seat still stands
		// commanded as the last crossing left it, its tilt making up for the
		// base's pitch then, the setting is the one that crossing held, and the
		// pitch read back is only where the rider is now.)
		const bool	 bTilts = Start.valid && !Seat.TiltMotor.IsNone();
		const double Found = bTilts ? rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(Seat), Start.link_angle, SeatState.LinkAngle0, Commanded(Seat.TiltMotor)) : 0.0;
		// With the level assist's seat trim folded into it (above), the command
		// holds the rider's own setting AND that trim (their preference, a slope
		// past the legs' reach made up). The setting is the one without it; where
		// the rider is now (the reference the level-in starts from, below) is the
		// one with it, so nothing steps.
		const double FoldedTrim = bTilts && LevelAssist ? FMath::DegreesToRadians(static_cast<double>(LevelAssist->GetFoldedSeatTrimDeg())) : 0.0;
		float		 Now[3] = { 0.0f, 0.0f, 0.0f };
		const bool	 bRead = Base->GetMotorCommand(Seat.Linkage.ProximalMotorA, Now[0]) && Base->GetMotorCommand(Seat.Linkage.ProximalMotorB, Now[1])
			&& !Seat.TiltMotor.IsNone() && Base->GetMotorCommand(Seat.TiltMotor, Now[2]);
		// (Less the trim, the tilt may well be commanded as the last crossing
		// left it: the kept setting is then the rider's.)
		Now[2] = static_cast<float>(rammp::curb::seat_tilt_less_trim(RammsCurb::GeometryToLib(Seat), Now[2], FoldedTrim));
		SeatState.PitchOwn = rammp::curb::seat_own_pitch_at_take_over(bTilts && bRead && bSeatKept, SeatKeptPitchOwn, SeatKeptCommands, Now, Found - FoldedTrim);
		SeatState.PitchRef = bTilts ? Found + SeatPitchRad : 0.0;
		// Taken over at another height than the one the crossing holds (Seat.bHoldRiderHeight: the rider's, or the one
		// this crossing chose instead): walked there, not stepped. Without the switch the first command is at the
		// crossing's height at once, as it always was.
		SeatState.bHeightWalk = Seat.bHoldRiderHeight && Start.valid && FMath::Abs(Start.pivot.y() - SeatState.HeightCm) > RiderHeightSameCm;
		SeatState.CmdHeightCm = SeatState.bHeightWalk ? Start.pivot.y() : SeatState.HeightCm;
	}
	else if (SeatState.bHeightWalk)
	{
		const double Rate = static_cast<double>(Seat.ShiftSpeedCmS);
		const double Togo = SeatState.HeightCm - SeatState.CmdHeightCm;
		const double Step = Rate > 0.0 ? Rate * FMath::Max(0.0, static_cast<double>(DeltaTime)) : FMath::Abs(Togo);
		SeatState.CmdHeightCm += FMath::Clamp(Togo, -Step, Step);
		SeatState.bHeightWalk = FMath::Abs(SeatState.HeightCm - SeatState.CmdHeightCm) > 1e-9;
	}
	const FVector2D		 Target(FMath::Clamp(X, SeatState.XRange.X, SeatState.XRange.Y), SeatState.bHeightWalk ? SeatState.CmdHeightCm : SeatState.HeightCm);
	FVector2D			  Angles = FVector2D::ZeroVector;
	rammp::curb::SeatPose Pose;
	if (rammp::curb::seat_solve(RammsCurb::GeometryToLib(Seat), RammsCurb::ToLib(Target), RammsCurb::ToLib(SeatState.CmdAngles), RammsCurb::LibOut(Angles), &Pose))
	{
		SeatState.CmdAngles = Angles;
		Base->SetMotorCommand(Seat.Linkage.ProximalMotorA, static_cast<float>(Angles.X));
		Base->SetMotorCommand(Seat.Linkage.ProximalMotorB, static_cast<float>(Angles.Y));
	}
	else
	{
		Pose = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), RammsCurb::ToLib(SeatState.CmdAngles));
	}
	// The rider held at the reference (their own setting once the base has
	// levelled in, StepSeatPitchRef; the pitch the crossing found them at
	// until then): the platform pitched against the base's pitch, as far as
	// it turns.
	if (!Seat.TiltMotor.IsNone() && Pose.valid)
	{
		const double Max = FMath::DegreesToRadians(static_cast<double>(Seat.MaxPitchDeg));
		const double Pitch = FMath::Clamp(SeatState.PitchRef - static_cast<double>(SeatPitchRad), -Max, Max);
		Base->SetMotorCommand(Seat.TiltMotor, static_cast<float>(rammp::curb::seat_tilt_for(RammsCurb::GeometryToLib(Seat), Pose.link_angle, SeatState.LinkAngle0, Pitch)));
		// The setting held and the commands as they now stand (read back: a
		// command is clamped to its motor's range), for the next take-over.
		bSeatKept = Base->GetMotorCommand(Seat.Linkage.ProximalMotorA, SeatKeptCommands[0])
			&& Base->GetMotorCommand(Seat.Linkage.ProximalMotorB, SeatKeptCommands[1]) && Base->GetMotorCommand(Seat.TiltMotor, SeatKeptCommands[2]);
		SeatKeptPitchOwn = SeatState.PitchOwn;
		// ...and the rider's seat it took over, for a crossing that finds the seat as this one leaves it.
		SeatKeptRider = RiderSeat;
		SeatKeptRider.PitchRad = SeatState.PitchOwn;
		bSeatKeptRider = RiderSeat.bValid;
	}
}

bool URammsCurbNegotiationController::SeatHeightWalking() const
{
	const URammsRobotBaseComponent* Base = SeatState.bResolved && Seat.bHoldRiderHeight ? EnsureBase() : nullptr;
	if (!Base)
	{
		return false;
	}
	if (SeatState.bCmd)
	{
		return SeatState.bHeightWalk;
	}
	// Not taken over yet: walked from where its motors are commanded once it is, as CommandSeat finds it.
	const rammp::curb::SeatPose Start = CommandedSeatPose(*Base, Seat);
	return Start.valid && FMath::Abs(Start.pivot.y() - SeatState.HeightCm) > RiderHeightSameCm;
}

void URammsCurbNegotiationController::StepSeatPitchRef(float DeltaTime)
{
	if (!SeatState.bCmd || DeltaTime <= 0.0f || CVarRammsCurbSeatLevelsRider.GetValueOnGameThread() == 0)
	{
		return;
	}
	// From the level-in on: before it the base stands as the crossing found
	// it, and so does the rider.
	if (!Executor || !Executor->is_running() || !Executor->has_level_in_begun())
	{
		return;
	}
	const double MaxStep = FMath::DegreesToRadians(static_cast<double>(CrossingTuning().TiltRateDegPerSec)) * DeltaTime;
	SeatState.PitchRef = rammp::curb::seat_pitch_ref_step(SeatState.PitchRef, SeatState.PitchOwn, MaxStep);
}

// --- measurement ---------------------------------------------------------------

bool URammsCurbNegotiationController::Measure(FString& OutReason)
{
	const TCHAR* const Unlocated = TEXT("the robot's wheels and pivots cannot be located (is the simulation running?)");

	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base || LegState.Num() != Legs.Num())
	{
		OutReason = Unlocated;
		return false;
	}

	// Chassis attitude from the crank pivots (RammsCurb::AttitudeFromPivots: the level assist reads the base by the
	// same arithmetic).
	TArray<RammsCurb::FPivotSample, TInlineAllocator<4>> Pivots;
	RammsCurb::FPivotAttitude							 PivotAttitude;
	if (!RammsCurb::GatherPivots(*Base, Legs, Pivots) || !RammsCurb::AttitudeFromPivots(Pivots, PivotAttitude))
	{
		OutReason = Unlocated;
		return false;
	}
	const FVector	AllW = PivotAttitude.SumWorld;
	const FVector2D AllL = PivotAttitude.MeanLocal;
	const double	AllZ = PivotAttitude.MeanZ;
	const double	AllY = PivotAttitude.SumWheelY;
	const int32		NAll = PivotAttitude.Count;
	const double	Pitch = PivotAttitude.PitchRad;
	const double	Roll = PivotAttitude.RollRad;
	const FVector	Forward = PivotAttitude.Forward;
	const FVector	Side = PivotAttitude.Side;
	// (One pose that is no number would be in everything below, and stay in what is smoothed: the wheels' commands, the seat's.)
	if (!rammp::is_finite(RammsCurb::ToLib(AllW)) || !rammp::is_finite(RammsCurb::ToLib(Forward)) || !rammp::is_finite(Pitch) || !rammp::is_finite(Roll))
	{
		OutReason = TEXT("the robot's wheels and pivots are nowhere (their poses are no numbers)");
		return false;
	}
	MeasuredPitchDeg = static_cast<float>(FMath::RadiansToDegrees(Pitch));
	MeasuredRollDeg = static_cast<float>(FMath::RadiansToDegrees(Roll));
	// The whole chassis frame, for where its centre of mass is: the pivots'
	// mean placed where it sits on the chassis (fore/aft and up from their
	// crank pivots, across from their wheels, which share their side).
	{
		const rammp::curb::ChassisFrame Frame = rammp::curb::chassis_frame_from(RammsCurb::ToLib(Forward), Pitch, Roll, RammsCurb::ToLib(AllW / NAll),
			RammsCurb::ToLib(FVector(AllL.X, AllY / NAll, AllL.Y)));
		ChassisOriginWorld = RammsCurb::FromLib(Frame.origin);
		ChassisAxisX = RammsCurb::FromLib(Frame.x);
		ChassisAxisY = RammsCurb::FromLib(Frame.y);
		ChassisAxisZ = RammsCurb::FromLib(Frame.z);
	}
	const double OriginZ = AllZ - (AllL.X * FMath::Sin(Pitch) + AllL.Y * FMath::Cos(Pitch));
	MeasuredOriginZ = OriginZ;
	MeasuredBaseHeight = static_cast<float>(OriginZ - GroundZ - TerrainReferenceCmd);
	// The chassis origin over the ground: the pivots' middle, less where it
	// sits in the chassis frame (fore/aft from their crank pivots, across from
	// their wheels, which share their side).
	{
		const FVector2D Mid(AllW.X / NAll, AllW.Y / NAll);
		const FVector2D F(Forward.X, Forward.Y);
		const FVector2D Right(-F.Y, F.X);
		ChassisOriginXY = Mid - F * AllL.X - Right * (AllY / NAll);
	}

	if (!IsNegotiating())
	{
		Heading = Forward;
	}
	ChassisForward = Forward;
	// Signed in the robot's own frame -- positive when the path lies towards its
	// +Y wheels -- so the correction matches CommandWheels' use of Position.Y
	// whichever way round the legs' lateral axis was authored.
	HeadingErrorRad = Side.IsZero()
		? 0.0f
		: static_cast<float>(FMath::Atan2(FVector::DotProduct(Heading, Side), FVector::DotProduct(Heading, Forward)));

	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		FLegState&			 State = LegState[i];
		if (Leg.Kind == ERammsCurbLegKind::FourBar)
		{
			FVector2D WheelCenter = FVector2D::ZeroVector;
			float	  Reading = 0.0f;
			bool	  bClamped = false;
			if (!MeasureFourBar(*Base, Leg, WheelCenter, OutReason, &Reading, &bClamped))
			{
				return false;
			}
			if (bClamped && !State.bCrankClampLogged)
			{
				// Once a crossing: a crank held a hair past its stop reads so on
				// every tick until it moves.
				State.bCrankClampLogged = true;
				const FString Line = FString::Printf(TEXT("leg '%s': its crank reads %.3f rad, past its range %.3f..%.3f; "
														  "measured at the end of the range"),
					*Leg.Name.ToString(), Reading, Leg.FourBar.CrankRange.X, Leg.FourBar.CrankRange.Y);
				UE_LOG(LogRammsCurb, Warning, TEXT("[Curb] '%s' %s"), *GetNameSafe(GetOwner()), *Line);
				if (IsNegotiating())
				{
					StepLog.Add(FString::Printf(TEXT("t=%5.2fs %s"), Elapsed, *Line));
				}
				else
				{
					MeasureNotes.Add(Line);
				}
			}
			State.MeasuredX = static_cast<float>(WheelCenter.X);
			State.MeasuredZ = static_cast<float>(WheelCenter.Y);
			State.CrankAngle = Reading;
			State.bCrankClamped = bClamped;
		}
		else if (State.FiveBar)
		{
			// As for a 4-bar: joint angles that do not close the linkage put
			// the wheel nowhere, and an estimate of where is no basis for
			// settling a step or checking a limit.
			bool			bClosed = false;
			const FVector2D Endpoint = State.FiveBar->GetCurrentEndpointChecked(bClosed);
			if (!bClosed)
			{
				OutReason = FString::Printf(TEXT("leg '%s': its 5-bar's joint angles do not close the linkage"),
					*Leg.Name.ToString());
				return false;
			}
			State.MeasuredX = static_cast<float>(Endpoint.X);
			State.MeasuredZ = static_cast<float>(Endpoint.Y);
		}
		// Every wheel, not most of them: the braking limits and each axle's
		// progress are taken over the wheels that were measured, so one that
		// drops out would leave its mate to finish the axle alone.
		FTransform Wheel;
		if (!Base->GetMotorTransform(Leg.Wheel.MotorId, Wheel))
		{
			OutReason = FString::Printf(TEXT("the '%s' wheel cannot be located"), *Leg.Name.ToString());
			return false;
		}
		const FVector W = Wheel.GetLocation();
		const FQuat	  Turn = Wheel.GetRotation();
		const float	  Angle = Base->GetMotorValue(Leg.Wheel.MotorId), Rate = Base->GetMotorVelocity(Leg.Wheel.MotorId);
		if (!rammp::is_finite(RammsCurb::ToLib(W)) || !rammp::is_finite(Turn.X + Turn.Y + Turn.Z + Turn.W) || !rammp::is_finite(Angle) || !rammp::is_finite(Rate))
		{
			OutReason = FString::Printf(TEXT("the '%s' wheel is nowhere (its pose, or its motor's reading, is no number)"), *Leg.Name.ToString());
			return false;
		}
		State.bHasWorld = true;
		State.WheelWorld = W;
		State.WheelRotation = Turn;
		State.WheelAngle = Angle;
		State.WheelRate = Rate;
		State.Progress = static_cast<float>(FVector::DotProduct(Horizontal(W - EdgePoint), Heading));
		// The wheel's bottom over the surface it follows: UpdateWheelSurfaces,
		// which needs the step's goals.
	}
	// The seat, where the crossing has it: one that reads as nothing would be taken for a robot's that has none.
	if (SeatState.bResolved)
	{
		for (const FName& Motor : { Seat.Linkage.ProximalMotorA, Seat.Linkage.ProximalMotorB, Seat.TiltMotor })
		{
			if (!Motor.IsNone() && !rammp::is_finite(Base->GetMotorValue(Motor)))
			{
				OutReason = FString::Printf(TEXT("the seat's motor '%s' cannot be read (what it reads is no number)"), *Motor.ToString());
				return false;
			}
		}
	}
	return true;
}

// --- planning --------------------------------------------------------------------

float URammsCurbNegotiationController::GoalHeight(int32 LegIndex, const FAxleGoal& Goal, float BaseHeight, float Offset) const
{
	const FRammsCurbLeg& Leg = Legs[LegIndex];
	switch (Goal.Goal)
	{
		case ELegGoal::Support:
			return Goal.Level + Leg.WheelRadiusCm - BaseHeight - Tuning.PlantPreload
				- (Leg.Drive == ERammsCurbWheelDrive::Main ? Tuning.MainWheelPreload : 0.0f) + Offset;
		case ELegGoal::Hold:
			return LegState[LegIndex].InitialZ;
		default:
			return Goal.Level + Leg.WheelRadiusCm + Tuning.SwingClearance - BaseHeight + Offset;
	}
}

float URammsCurbNegotiationController::PlannedGoalHeight(int32 StepIdx, int32 LegIndex) const
{
	const FStep&	 S = Steps[StepIdx];
	const FAxleGoal& Goal = S.Axles[static_cast<int32>(Legs[LegIndex].Axle)];
	const float		 Offset = S.Span.Offset.IsValidIndex(LegIndex) ? static_cast<float>(0.5 * (S.Span.Offset[LegIndex].X + S.Span.Offset[LegIndex].Y))
																   : 0.0f;
	return GoalHeight(LegIndex, Goal, S.BaseHeight, Offset);
}

float URammsCurbNegotiationController::CommandedGoalHeight(int32 LegIndex, const FAxleGoal& Goal) const
{
	const FLegState& State = LegState[LegIndex];
	if (Goal.Goal == ELegGoal::Hold)
	{
		return State.InitialZ;
	}
	// Over the terrain as it is under the wheel now: a support leg on the
	// surface under its own wheel, a lifted one at the height that clears its
	// whole crossing (UpdateWheelSurfaces).
	float Z = GoalHeight(LegIndex, Goal, BaseHeightCmd + CorridorShiftCmd, State.TerrainOffset);
	if (Goal.Goal == ELegGoal::Support)
	{
		return Z + State.AttitudeDz;
	}
	// A lifted wheel is carried no lower than its leg reaches: past a
	// descent's lip the terrain under it may ask for less than that, and the
	// plan only made sure the leg reaches the most it asks (LegReachable).
	if (Legs[LegIndex].Kind == ERammsCurbLegKind::FourBar)
	{
		Z = FMath::Max(Z, State.HeightRange.X + Tuning.LegRangeMargin);
	}
	else if (State.FiveBar)
	{
		const FVector2D Reach = FiveBarReachAt(LegIndex, State.CmdX);
		if (Reach.X <= Reach.Y)
		{
			Z = FMath::Max(Z, static_cast<float>(Reach.X) + Tuning.LegRangeMargin);
		}
	}
	// Clearance is over the ground, not the chassis. Two axles carrying the
	// robot let it pitch a degree or three, and at the far end of a 90 cm
	// wheelbase that is the whole clearance; a slope across it rolls it too.
	// A lifted wheel the chassis has tipped towards the ground is lifted
	// further -- as far as the leg reaches, so the command never asks for more
	// than the leg can be measured doing.
	const float Wanted = Z + rammp::curb::swing_tilt_raise(State.ModelX, Legs[LegIndex].Wheel.Position.Y, FilteredPitchRad, FilteredRollRad);
	if (Wanted <= Z)
	{
		return Z;
	}
	if (Legs[LegIndex].Kind == ERammsCurbLegKind::FourBar)
	{
		return FMath::Max(Z, FMath::Min(Wanted, State.HeightRange.Y - Tuning.LegRangeMargin));
	}
	if (!State.FiveBar)
	{
		return Z;
	}
	auto Reaches = [&](float Height) {
		bool bReachable = false;
		State.FiveBar->SolveTarget(FVector2D(State.CmdX, Height + Tuning.LegRangeMargin), bReachable);
		return bReachable;
	};
	if (Reaches(Wanted))
	{
		return Wanted;
	}
	float Lo = Z, Hi = Wanted;
	for (int32 i = 0; i < 10; ++i)
	{
		const float Mid = 0.5f * (Lo + Hi);
		(Reaches(Mid) ? Lo : Hi) = Mid;
	}
	return Lo;
}

bool URammsCurbNegotiationController::LegReachable(int32 LegIndex, const FAxleGoal& Goal, float BaseHeight,
	float X, const FVector2D& Offset, FString* OutWhy) const
{
	const FRammsCurbLeg& Leg = Legs[LegIndex];
	const FLegState&	 State = LegState[LegIndex];
	if (Goal.Goal == ELegGoal::Hold)
	{
		return true; // where it already is
	}
	// The terrain moves the leg over Offset as the robot goes; it must reach
	// all of it.
	const float Z = GoalHeight(LegIndex, Goal, BaseHeight);
	const float ZLo = Z + static_cast<float>(Offset.X);
	const float ZHi = Z + static_cast<float>(Offset.Y);
	const float Margin = Tuning.LegRangeMargin;
	auto		Heights = [&]() {
		   return FMath::IsNearlyEqual(ZLo, ZHi, 0.05f) ? FString::Printf(TEXT("%.1f cm"), ZLo)
															: FString::Printf(TEXT("%.1f..%.1f cm"), ZLo, ZHi);
	};
	if (Goal.Goal == ELegGoal::Swing)
	{
		// A lifted wheel need only be carried high enough: the highest the
		// terrain asks of it. Where it asks less than the leg's lowest reach --
		// a wheel past a descent's lip, over the lower side -- it is carried at
		// that lowest reach instead, higher than it need be (CommandedGoalHeight).
		const FVector2D Reach = Leg.Kind == ERammsCurbLegKind::FourBar ? State.HeightRange : FiveBarReachAt(LegIndex, X);
		if (Reach.X > Reach.Y || FMath::Max(ZHi, static_cast<float>(Reach.X) + Margin) > Reach.Y - Margin)
		{
			if (OutWhy)
			{
				*OutWhy = FString::Printf(TEXT("leg '%s' (lifted) would need its wheel at %.1f cm; it reaches %.1f..%.1f%s"),
					*Leg.Name.ToString(), ZHi, Reach.X, Reach.Y,
					Leg.Kind == ERammsCurbLegKind::FiveBar ? *FString::Printf(TEXT(" at %.1f cm fore/aft"), X) : TEXT(""));
			}
			return false;
		}
		return true;
	}
	if (Leg.Kind == ERammsCurbLegKind::FourBar)
	{
		if (ZLo < State.HeightRange.X + Margin || ZHi > State.HeightRange.Y - Margin)
		{
			if (OutWhy)
			{
				*OutWhy = FString::Printf(TEXT("leg '%s' would need its wheel at %s; it reaches %.1f..%.1f"),
					*Leg.Name.ToString(), *Heights(), State.HeightRange.X, State.HeightRange.Y);
			}
			return false;
		}
		return true;
	}
	if (!State.FiveBar)
	{
		return false;
	}
	// The heights a 5-bar reaches at one fore/aft position are one stretch,
	// so its ends (with the margin) stand for everything between.
	for (const float Dz : { ZLo, ZLo - Margin, ZHi, ZHi + Margin })
	{
		bool bReachable = false;
		State.FiveBar->SolveTarget(FVector2D(X, Dz), bReachable);
		if (!bReachable)
		{
			if (OutWhy)
			{
				*OutWhy = FString::Printf(TEXT("leg '%s' cannot put its wheel at (%.1f, %.1f) cm%s"),
					*Leg.Name.ToString(), X, Dz,
					FMath::IsNearlyEqual(ZLo, ZHi, 0.05f) ? TEXT("") : *FString::Printf(TEXT(" (the terrain asks %s)"), *Heights()));
			}
			return false;
		}
	}
	return true;
}

bool URammsCurbNegotiationController::IsReachable(const FAxleGoal Axles[3], float BaseHeight,
	const TArray<float>& LegX, float ChassisFloor, const FGoalSpan* Span, FString* OutWhy) const
{
	if (BaseHeight < ChassisFloor - KINDA_SMALL_NUMBER)
	{
		if (OutWhy)
		{
			*OutWhy = FString::Printf(TEXT("the chassis must stay above %.1f cm to clear the step"), ChassisFloor);
		}
		return false;
	}
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const float		X = LegX.IsValidIndex(i) ? LegX[i] : 0.0f;
		const FVector2D Offset = Span && Span->Offset.IsValidIndex(i) ? Span->Offset[i] : FVector2D::ZeroVector;
		if (!LegReachable(i, Axles[static_cast<int32>(Legs[i].Axle)], BaseHeight, X, Offset, OutWhy))
		{
			return false;
		}
	}
	return true;
}

float URammsCurbNegotiationController::PlannedMargin(const FAxleGoal Goals[3], float BaseHeight, const TArray<float>& LegX,
	const FGoalSpan* Span, bool bStanding, TConstArrayView<FVector2D> SampleOffset) const
{
	if (!Model || Model->legs.size() != Legs.Num() || LegState.Num() != Legs.Num())
	{
		return TNumericLimits<float>::Max();
	}
	// Level, in the chassis frame: each surface's gradient along and across
	// the heading.
	const FVector2D H(Heading.X, Heading.Y);
	const FVector2D Right(-H.Y, H.X);
	auto			Local = [&](const FRammsCurbPlane& Plane) {
		   return FVector2D(FVector2D::DotProduct(Plane.Gradient, H), FVector2D::DotProduct(Plane.Gradient, Right));
	};
	TArray<rammp::curb::PoseLeg, TInlineAllocator<8>> Pose;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		const FLegState&	 State = LegState[i];
		const int32			 A = static_cast<int32>(Leg.Axle);
		const FAxleGoal&	 Goal = Goals[A];
		// The terrain under the wheel where the pose is held: the sample's
		// own offsets where given, else the whole stretch's.
		auto			Usable = [](const FVector2D& O) { return IsFinite(O) && O.X <= O.Y; };
		const bool		bSample = SampleOffset.IsValidIndex(i) && Usable(SampleOffset[i]);
		const bool		bOffset = bSample || (Span && Span->Offset.IsValidIndex(i) && Usable(Span->Offset[i]));
		const FVector2D Offset = bSample ? SampleOffset[i] : (bOffset ? Span->Offset[i] : FVector2D::ZeroVector);
		float			Z = GoalHeight(i, Goal, BaseHeight, static_cast<float>(0.5 * (Offset.X + Offset.Y)));
		const float		X = State.FiveBar ? (LegX.IsValidIndex(i) ? LegX[i] : State.InitialX) : 0.0f;
		if (Goal.Goal == ELegGoal::Swing)
		{
			// Carried no lower than the leg reaches (CommandedGoalHeight).
			const FVector2D Reach = State.FiveBar ? FiveBarReachAt(i, X) : State.HeightRange;
			if (Reach.X <= Reach.Y)
			{
				Z = FMath::Max(Z, static_cast<float>(Reach.X) + Tuning.LegRangeMargin);
			}
		}
		rammp::curb::PoseLeg& P = Pose.AddDefaulted_GetRef();
		P.xz = rammp::Vec2d(State.FiveBar ? X : Model->legs[i].four_bar.x_at(Z), Z);
		P.support = Goal.Goal == ELegGoal::Support || (Goal.Goal == ELegGoal::Hold && !bStartsLifted[A]);
		P.gradient = RammsCurb::ToLib(Local(Goal.bFar ? ActiveTerrain.Far : ActiveTerrain.Near));
	}
	// The seat where it stands: the per-axle gait never moves it (its centre of mass is not the seat's zero pose's).
	rammp::curb::MeasuredSeat SeatNow;
	MeasuredSeat(SeatNow);
	const rammp::curb::PoseMargin M = rammp::curb::pose_margin(*Model, RammsCurb::ToLib(Pose), SeatNow, Tuning.Acceleration, Tuning.Deceleration);
	return static_cast<float>(bStanding ? M.static_cm : M.dynamic_cm);
}

float URammsCurbNegotiationController::RequiredCentreShift(ERammsCurbAxle Axle, TArrayView<const FGoalSet> Sets, float BaseHeight,
	float MinMargin, bool bStanding) const
{
	if (Axle == ERammsCurbAxle::Center)
	{
		return 0.0f;
	}
	// Both centre wheels walked together towards the lifted axle, a quarter
	// centimetre at a time, until the model's margin is enough in every set.
	const float	  Sign = Axle == ERammsCurbAxle::Front ? 1.0f : -1.0f;
	TArray<float> LegX;
	for (int32 Step = 0; Step <= 120; ++Step)
	{
		const float Shift = 0.25f * Step;
		LegX.Init(Tuning.CenterOfMassX + Sign * Shift, Legs.Num());
		float Least = TNumericLimits<float>::Max();
		for (const FGoalSet& Set : Sets)
		{
			Least = FMath::Min(Least, PlannedMargin(Set.Goals, BaseHeight, LegX, Set.Span, bStanding));
		}
		if (Least >= MinMargin - KINDA_SMALL_NUMBER)
		{
			return Shift;
		}
	}
	return NAN;
}

bool URammsCurbNegotiationController::PlanLift(ERammsCurbAxle Axle, TArrayView<const FGoalSet> Sets, float ChassisFloor,
	float PreferredHeight, float PreferredCenterX, float MinMargin, bool bStanding, float& OutHeight, TArray<float>& OutLegX,
	float& OutShift, float& OutMargin, FString& OutReason) const
{
	auto OffsetOf = [](const FGoalSet& Set, int32 i) {
		return Set.Span && Set.Span->Offset.IsValidIndex(i) ? Set.Span->Offset[i] : FVector2D::ZeroVector;
	};
	// Where the centre wheels are placed from: the per-axle gait's own reference
	// (see BuildSteps); the margin they are checked on is the robot model's.
	const float			CenterOfMassX = Tuning.CenterOfMassX;
	const TArray<float> Candidates = CentreCandidates(Axle, PreferredCenterX, CenterOfMassX);
	const float			Wanted = Axle == ERammsCurbAxle::Center ? 0.0f : FMath::Abs(PreferredCenterX - CenterOfMassX);

	// The robot's stability margin with the legs placed: the least over the
	// sets, each held while it drives (or standing still, bStanding).
	auto MarginOf = [&](float H, const TArray<float>& LegX) {
		float Least = TNumericLimits<float>::Max();
		for (const FGoalSet& Set : Sets)
		{
			Least = FMath::Min(Least, PlannedMargin(Set.Goals, H, LegX, Set.Span, bStanding));
		}
		return Least;
	};

	// Each centre wheel is placed on its own, as near the preferred offset as
	// it reaches. The two 5-bars need not reach the same offsets -- on the
	// linkage chassis they are mirror images, one reaching far forward and the
	// other far aft -- and stability asks only that the robot's centre of mass
	// stays inside the contacts of the wheels on the ground (MarginOf).
	auto Place = [&](float H, TArray<float>& LegX, float& Shift) {
		LegX.Init(0.0f, Legs.Num());
		float Sum = 0.0f;
		int32 Count = 0;
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			const int32 A = static_cast<int32>(Legs[i].Axle);
			if (Legs[i].Kind != ERammsCurbLegKind::FiveBar)
			{
				for (const FGoalSet& Set : Sets)
				{
					if (!LegReachable(i, Set.Goals[A], H, 0.0f, OffsetOf(Set, i), nullptr))
					{
						return false;
					}
				}
				continue;
			}
			bool bPlaced = false;
			for (const float X : Candidates)
			{
				bool bAll = true;
				for (const FGoalSet& Set : Sets)
				{
					bAll = bAll && LegReachable(i, Set.Goals[A], H, X, OffsetOf(Set, i), nullptr);
				}
				if (bAll)
				{
					LegX[i] = X;
					Sum += X;
					++Count;
					bPlaced = true;
					break;
				}
			}
			if (!bPlaced)
			{
				return false;
			}
		}
		const float Mean = Count ? Sum / Count : CenterOfMassX;
		// Signed shift towards the side the robot must not tip away from.
		Shift = Axle == ERammsCurbAxle::Front ? Mean - CenterOfMassX
			: Axle == ERammsCurbAxle::Rear	  ? CenterOfMassX - Mean
											  : 0.0f;
		return true;
	};

	const float Step = 0.25f;
	const float Top = ChassisFloor + 60.0f;
	const float Keep = 1.0f; // stay this far from the edge of the feasible band when there is room
	float		BestCost = TNumericLimits<float>::Max();
	// The most margin any placement the legs reach left, when none left enough.
	float BestShort = -TNumericLimits<float>::Max();
	for (float H = ChassisFloor; H <= Top; H += Step)
	{
		TArray<float> LegX;
		float		  Shift = 0.0f;
		if (!Place(H, LegX, Shift))
		{
			continue;
		}
		const float Margin = MarginOf(H, LegX);
		if (Margin < MinMargin - KINDA_SMALL_NUMBER)
		{
			BestShort = FMath::Max(BestShort, Margin);
			continue;
		}
		// Prefer the chassis height nearest the last one, the full stability
		// margin, and room either side: a plan on the very edge of a leg's
		// travel leaves nothing for the chassis settling under load.
		TArray<float> Scratch;
		float		  Unused = 0.0f;
		const bool	  bRoomy = Place(H - Keep, Scratch, Unused) && Place(H + Keep, Scratch, Unused);
		const float	  Cost = FMath::Abs(H - PreferredHeight) + 2.0f * FMath::Max(0.0f, Wanted - Shift) + (bRoomy ? 0.0f : 100.0f);
		if (Cost < BestCost)
		{
			BestCost = Cost;
			OutHeight = H;
			OutLegX = LegX;
			OutShift = Shift;
			OutMargin = Margin;
		}
	}
	if (BestCost < TNumericLimits<float>::Max())
	{
		return true;
	}
	if (BestShort > -TNumericLimits<float>::Max())
	{
		OutReason = FString::Printf(TEXT("no chassis height lets the %s axle cross: wherever the legs reach, the robot stands at most "
										 "%.1f cm inside its wheels with it up (%.1f at least, %s)"),
			AxleName(Axle), BestShort, MinMargin, bStanding ? TEXT("standing still") : TEXT("braking or speeding up included"));
		return false;
	}

	// Say what stopped it: the legs' reach, the centre wheels the least shift
	// past the centre of mass that the robot model needs for the margin
	// (RequiredCentreShift: a 2-D margin, braking or speeding up included, is
	// not that many centimetres of shift).
	FString		  Why;
	const float	  H = FMath::Max(PreferredHeight, ChassisFloor);
	const float	  Needed = RequiredCentreShift(Axle, Sets, H, MinMargin, bStanding);
	const float	  Required = FMath::IsNaN(Needed) ? 0.0f : Needed;
	TArray<float> LegX;
	LegX.Init(CenterOfMassX + (Axle == ERammsCurbAxle::Rear ? -1.0f : 1.0f) * Required, Legs.Num());
	bool bAllReachable = true;
	for (const FGoalSet& Set : Sets)
	{
		bAllReachable = bAllReachable && IsReachable(Set.Goals, H, LegX, ChassisFloor, Set.Span, &Why);
	}
	if (bAllReachable)
	{
		const TCHAR* How = bStanding ? TEXT("standing still") : TEXT("braking or speeding up included");
		Why = FMath::IsNaN(Needed)
			? FString::Printf(TEXT("no shift of the centre wheels stands the robot %.1f cm inside its wheels (%s)"), MinMargin, How)
			: FString::Printf(TEXT("the centre wheels cannot stand %.1f cm past the centre of mass, which standing the robot %.1f cm inside "
								   "its wheels needs (%s)"),
				  Required, MinMargin, How);
	}

	// What binds: the chassis heights (plan) each leg allows over the stretch
	// each set of goals holds for, and the belly's floor -- the highest least
	// against the lowest most.
	float	Lo = ChassisFloor, Hi = TNumericLimits<float>::Max();
	FString LoWhy = FString::Printf(TEXT("the belly needs the chassis at %.1f cm or more"), ChassisFloor), HiWhy;
	auto	GoalName = [](const FAxleGoal& Goal) {
		   return Goal.Goal == ELegGoal::Swing ? TEXT("lifted") : (Goal.bFar ? TEXT("on the far side") : TEXT("on the near side"));
	};
	for (const FGoalSet& Set : Sets)
	{
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			const FAxleGoal& Goal = Set.Goals[static_cast<int32>(Legs[i].Axle)];
			if (Goal.Goal == ELegGoal::Hold)
			{
				continue;
			}
			float HMin = TNumericLimits<float>::Max(), HMax = -TNumericLimits<float>::Max();
			for (float HH = ChassisFloor - 40.0f; HH <= Top; HH += Step)
			{
				bool bOk = false;
				if (Legs[i].Kind == ERammsCurbLegKind::FiveBar)
				{
					for (const float X : Candidates)
					{
						if (LegReachable(i, Goal, HH, X, OffsetOf(Set, i), nullptr))
						{
							bOk = true;
							break;
						}
					}
				}
				else
				{
					bOk = LegReachable(i, Goal, HH, 0.0f, OffsetOf(Set, i), nullptr);
				}
				if (bOk)
				{
					HMin = FMath::Min(HMin, HH);
					HMax = FMath::Max(HMax, HH);
				}
			}
			if (HMin > HMax)
			{
				continue;
			}
			if (HMin > Lo)
			{
				Lo = HMin;
				LoWhy = FString::Printf(TEXT("leg '%s' (%s) needs the chassis at %.1f cm or more"), *Legs[i].Name.ToString(), GoalName(Goal), HMin);
			}
			if (HMax < Hi)
			{
				Hi = HMax;
				HiWhy = FString::Printf(TEXT("leg '%s' (%s) needs it at %.1f cm or less"), *Legs[i].Name.ToString(), GoalName(Goal), HMax);
			}
		}
	}
	if (Lo > Hi)
	{
		Why = FString::Printf(TEXT("%s, but %s (%s)"), *LoWhy, *HiWhy, *Why);
	}
	OutReason = FString::Printf(TEXT("no chassis height lets the %s axle cross: %s"), AxleName(Axle), *Why);
	return false;
}

bool URammsCurbNegotiationController::WheelsStandOnNear(FString& OutReason) const
{
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		if (!LegState[i].bHasWorld)
		{
			continue;
		}
		const FVector At = LegState[i].WheelWorld;
		const double  Near = ActiveTerrain.Near.HeightAt(FVector2D(At.X, At.Y));
		double		  Surface = 0.0;
		if (!TraceSurface(At, At.Z, FMath::Min(GroundZ, Near) - 60.0, Surface))
		{
			OutReason = FString::Printf(TEXT("nothing under the '%s' wheel; drive back onto solid ground first"),
				*Legs[i].Name.ToString());
			return false;
		}
		if (FMath::Abs(Surface - Near) > Tuning.MinStepHeight)
		{
			OutReason = FString::Printf(TEXT("the robot is standing across a step (the '%s' wheel is over ground "
											 "%+.1f cm from the surface the rest stand on); drive clear of it first"),
				*Legs[i].Name.ToString(), Surface - Near);
			return false;
		}
	}
	return true;
}

bool URammsCurbNegotiationController::BuildPlan(const FRammsCurbProfile& Profile, FString& OutReason)
{
	// A per-axle plan replaces any per-wheel one (its lines and tilt).
	DropPerWheelPlan();
	bPerWheelCrossing = false;
	// The profile first, before anything is resolved or measured. ClampMin
	// binds only the editor: a profile built in C++, Blueprint or Python can
	// carry anything, and an edge behind the front wheels would end the
	// approach at once and lift for a step that is not there.
	const float StepHeight = Profile.StepHeightCm;
	const bool	bTerrain = Profile.Terrain.bValid;
	if (!FMath::IsFinite(StepHeight) || !FMath::IsFinite(Profile.EdgeDistanceCm) || !FMath::IsFinite(Profile.EdgeSkewCm)
		|| !FMath::IsFinite(Profile.ApproachAngleDeg))
	{
		OutReason = TEXT("the step profile is not a number");
		return false;
	}
	if (bTerrain && !TerrainIsSound(Profile.Terrain))
	{
		OutReason = TEXT("the step profile's terrain is not a number, or its edge vectors are not unit and square");
		return false;
	}
	if (Profile.EdgeDistanceCm < 0.0f)
	{
		OutReason = TEXT("EdgeDistanceCm cannot be negative: the edge must be ahead of the front wheels");
		return false;
	}
	if (Profile.EdgeSkewCm < 0.0f)
	{
		OutReason = TEXT("EdgeSkewCm cannot be negative");
		return false;
	}
	if (!PerAxleAccepts(Profile, OutReason))
	{
		return false;
	}
	if (!ResolveLegs(OutReason))
	{
		return false;
	}
	if (FMath::Abs(StepHeight) < Tuning.MinStepHeight)
	{
		OutReason = FString::Printf(TEXT("a %.1f cm step is no step; just drive"), StepHeight);
		return false;
	}
	if (FMath::Abs(StepHeight) > Tuning.MaxStepHeight)
	{
		OutReason = FString::Printf(TEXT("a %.1f cm step exceeds the %.1f cm limit"), StepHeight, Tuning.MaxStepHeight);
		return false;
	}

	// Ground first: the lowest wheel bottom, which the plan's chassis heights
	// are reckoned from. No step is planned while this measures, so every
	// wheel counts as on the near side.
	GroundZ = 0.0;
	TerrainReference = 0.0;
	TerrainReferenceCmd = 0.0;
	EdgePoint = FVector::ZeroVector;
	Phase = ERammsCurbPhase::Idle;
	StepIndex = INDEX_NONE;
	PlanStepHeight = StepHeight;
	ActiveTerrain = FRammsCurbTerrain();
	MeasureNotes.Reset();
	if (Level)
	{
		Level->reset();
	}
	if (!Measure(OutReason))
	{
		return false;
	}
	double Lowest = TNumericLimits<double>::Max();
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		if (LegState[i].bHasWorld)
		{
			Lowest = FMath::Min(Lowest, LegState[i].WheelWorld.Z - Legs[i].WheelRadiusCm);
		}
	}
	GroundZ = Lowest;
	if (!Measure(OutReason))
	{
		return false;
	}

	// The terrain the crossing runs on: the one detected, or the level ground
	// and square edge a profile without one stands for (its edge at the near
	// end of a skewed one, where progress is reckoned from). Every leg takes
	// its height from it, each from the surface under its own wheel.
	if (!PlaceEdge(Profile, OutReason))
	{
		return false;
	}
	ActiveTerrain = bTerrain ? Profile.Terrain
							 : RammsCurb::FromLib(rammp::curb::level_terrain(GroundZ, StepHeight, rammp::Vec2d(EdgePoint.X, EdgePoint.Y), rammp::Vec2d(Heading.X, Heading.Y)));
	UpdateWheelSurfaces(0.0f);
	TerrainReferenceCmd = TerrainReference;
	UpdateWheelSurfaces(0.0f);

	// The gait starts with every wheel over the near surface. A robot already
	// standing across a step -- a retry after a crossing stopped halfway --
	// would have its wheels on the higher side sent down to the lower one.
	// With a detected terrain, every wheel must stand on its near surface (or
	// above it) and short of its edge; and whatever the terrain, the ground
	// traced under each wheel must be that surface, within MinStepHeight.
	if (bTerrain)
	{
		std::vector<rammp::curb::TerrainWheel> Wheels;
		GatherTerrainWheels(Wheels);
		if (!rammp::curb::check_wheels_on_near(RammsCurb::ToLib(Profile.Terrain), Wheels, rammp::Vec2d(Heading.X, Heading.Y), RammsCurb::LibOut(OutReason)))
		{
			return false;
		}
	}
	if (!WheelsStandOnNear(OutReason))
	{
		return false;
	}

	// The far side must be deep enough for the whole robot: seen so already,
	// or enough of it in view to start, the approach looking for the rest.
	bFarDepthPending = false;
	FarDepthWhy.Reset();
	FarDepthNeededCm = 0.0f;
	if (bTerrain)
	{
		rammp::curb::FarDepthNeed Need;
		GatherFarDepthNeed(Need);
		FarDepthNeededCm = Need.at(Profile.Terrain.ApproachAngleDeg);
		switch (rammp::curb::far_depth_verdict(RammsCurb::ToLib(Profile.Terrain), FarDepthNeededCm, RammsCurb::LibOut(FarDepthWhy).Pointer()))
		{
			case rammp::curb::FarDepth::ENOUGH:
				break;
			case rammp::curb::FarDepth::PENDING:
				bFarDepthPending = true;
				break;
			default:
				OutReason = FarDepthWhy;
				return false;
		}
	}

	// Where the legs are, and which carry the robot now.
	float SupportSum = 0.0f;
	int32 SupportCount = 0;
	int32 FrontCount = 0;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		FLegState& State = LegState[i];
		State.InitialZ = State.MeasuredZ;
		State.CmdZ = State.MeasuredZ;
		State.LagZ = State.MeasuredZ;
		State.LagX = State.MeasuredX;
		if (State.FiveBar)
		{
			State.InitialX = State.MeasuredX;
			State.CmdX = State.InitialX;
			State.ModelX = State.InitialX;
		}
		else
		{
			FVector2D WheelCenter = FVector2D::ZeroVector;
			if (!MeasureFourBar(*EnsureBase(), Legs[i], WheelCenter, OutReason))
			{
				return false;
			}
			State.ModelX = static_cast<float>(WheelCenter.X);
		}
		// A wheel on the ground puts the chassis its radius over its ground,
		// less how high its leg holds it: in the plan's terms, over the level
		// ground the terrain offset stands for.
		if (State.WheelBottom < 1.5f)
		{
			SupportSum += Legs[i].WheelRadiusCm + State.TerrainOffset - State.MeasuredZ;
			++SupportCount;
		}
		if (Legs[i].Axle == ERammsCurbAxle::Front && State.bHasWorld)
		{
			++FrontCount;
		}
	}
	if (SupportCount == 0 || FrontCount == 0)
	{
		OutReason = TEXT("cannot tell which wheels are on the ground");
		return false;
	}
	InitialBaseHeight = SupportSum / SupportCount;

	// An axle already clear of the ground at the start -- the front corners in
	// the differential stance -- is not put down just to be lifted again: it
	// stays up from the approach straight into its own crossing.
	for (int32 a = 0; a < 3; ++a)
	{
		bStartsLifted[a] = true;
	}
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		if (!LegState[i].bHasWorld || LegState[i].WheelBottom < Tuning.SwingClearance)
		{
			bStartsLifted[static_cast<int32>(Legs[i].Axle)] = false;
		}
	}

	if (!BuildSteps(Profile, OutReason))
	{
		return false;
	}
	bTerrainDetected = bTerrain;
	PlannedTerrain = ActiveTerrain;
	PlanLines.Append(MeasureNotes);
	if (bFarDepthPending)
	{
		const FString Line = FString::Printf(TEXT("far side: %s; the robot must see the rest before the front wheels are %.1f cm "
												  "from the edge (the commit point)"),
			*FarDepthWhy, -CommitTo);
		PlanLines.Add(Line);
		OutReason += TEXT("; ") + Line;
	}
	return true;
}

TArray<FString> URammsCurbNegotiationController::GetScheduleLines() const
{
	return Schedule ? RammsCurb::FromLib(Schedule->lines) : TArray<FString>();
}

FVector2D URammsCurbNegotiationController::GetPlannedTiltDeg() const
{
	return Tuning.Gait == ERammsCurbGait::PerWheel && Schedule && Schedule->is_valid() ? RammsCurb::FromLib(Schedule->planned_tilt_deg) : FVector2D::ZeroVector;
}

void URammsCurbNegotiationController::DropPerWheelPlan()
{
	++PlanGeneration;
	if (Schedule)
	{
		*Schedule = rammp::curb::CurbSchedule();
	}
}

void URammsCurbNegotiationController::EnsureFiveBarGrids()
{
	if (!FiveBarGrids)
	{
		return;
	}
	const FVector2D HipRange(CVarRammsCurbDevHipMin.GetValueOnGameThread(), CVarRammsCurbDevHipMax.GetValueOnGameThread());
	const bool		bDevHips = HipRange.X < HipRange.Y;
	bool			bSame = FiveBarGrids->keys.size() == Legs.Num() && FiveBarGrids->grids.size() == Legs.Num()
		&& (bDevHips ? RammsCurb::FromLib(FiveBarGrids->hip_range) == HipRange : FiveBarGrids->hip_range.x() >= FiveBarGrids->hip_range.y());
	for (int32 i = 0; bSame && i < Legs.Num(); ++i)
	{
		bSame = FiveBarGrids->keys[i] == static_cast<const void*>(LegState[i].FiveBar);
	}
	if (bSame)
	{
		return;
	}
	const double Started = FPlatformTime::Seconds();
	FiveBarGrids->keys.resize(Legs.Num());
	FiveBarGrids->grids.resize(Legs.Num());
	FiveBarGrids->hip_range = RammsCurb::ToLib(bDevHips ? HipRange : FVector2D(1.0, 0.0));
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const URamms5BarLinkageController* FiveBar = LegState[i].FiveBar;
		FiveBarGrids->keys[i] = FiveBar;
		FiveBarGrids->grids[i] = rammp::curb::FiveBarGrid();
		if (!FiveBar)
		{
			continue;
		}
		// The leg's own reachability -- its knees and hips -- on cells over
		// its height extent and 40 cm either side of the chassis' middle.
		const FVector2D Extent = LegState[i].HeightRange;
		if (bDevHips)
		{
			// The study's: the linkage's own geometry, both hips in the range asked.
			FRamms5BarLinkageSpec Spec = FiveBar->Linkage;
			if (FiveBar->KinematicTable && !FiveBar->LinkageRow.IsNone())
			{
				if (const FRamms5BarLinkageSpec* Row = FiveBar->KinematicTable->FindRow<FRamms5BarLinkageSpec>(FiveBar->LinkageRow, TEXT("DevHipRange")))
				{
					Spec = *Row;
				}
			}
			const double Hand = Spec.TranslationSign < 0.0f ? -1.0 : 1.0;
			FiveBarGrids->grids[i].build(
				[Spec, Hand, HipRange](double X, double Z) {
					bool			bReachable = false;
					const FVector2D A = URamms5BarKinematics::SolveIK(Spec, FVector2D(X * Hand, Z), bReachable);
					return bReachable && A.X >= HipRange.X && A.X <= HipRange.Y && A.Y >= HipRange.X && A.Y <= HipRange.Y;
				},
				rammp::Vec2d(-40.0, 40.0), rammp::Vec2d(Extent.X - 0.5, Extent.Y + 0.5));
			UE_LOG(LogRammsCurb, Warning, TEXT("[Curb] '%s': leg '%s' reach grid from its geometry with the hips in [%.2f, %.2f] rad (Ramms.Curb.DevHipMinRad/MaxRad, a study)"),
				*GetNameSafe(GetOwner()), *Legs[i].Name.ToString(), HipRange.X, HipRange.Y);
			continue;
		}
		FiveBarGrids->grids[i].build(
			[FiveBar](double X, double Z) {
				bool bReachable = false;
				FiveBar->SolveTarget(FVector2D(X, Z), bReachable);
				return bReachable;
			},
			rammp::Vec2d(-40.0, 40.0), rammp::Vec2d(Extent.X - 0.5, Extent.Y + 0.5));
	}
	FiveBarGrids->build_ms = 1000.0 * (FPlatformTime::Seconds() - Started);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': the 5-bar reach grids took %.1f ms"), *GetNameSafe(GetOwner()), FiveBarGrids->build_ms);
}

TArray<FName> URammsCurbNegotiationController::GetPlannerNames()
{
	TArray<FName> Names;
	for (const rammp::curb::CurbPlanner* P = rammp::curb::CurbPlanner::first(); P; P = P->next())
	{
		Names.Add(FName(*RammsCurb::FromLib(std::string(P->name()))));
	}
	Names.Sort([](const FName& A, const FName& B) { return A.ToString() < B.ToString(); });
	return Names;
}

bool URammsCurbNegotiationController::PlanPerWheel(const FRammsCurbProfile& Profile, FString& OutReason)
{
	DropPerWheelPlan();
	rammp::curb::PlannerInput In;
	if (!Schedule || !PreparePerWheel(Profile, In, OutReason))
	{
		return false;
	}
	FString DumpNote;
	RammsCurb::DumpPlannerInputIfAsked(In, DumpNote);
	if (!DumpNote.IsEmpty())
	{
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *DumpNote);
	}
	*Schedule = CrossingPlanner->plan(In);
	// (A look at a crossing, CheckFeasibility: not a run's.)
	AdoptSeatHeight(*Schedule, /*bForRun=*/false);
	AdoptSchedule();
	OutReason = RammsCurb::FromLib(Schedule->summary);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *OutReason);
	return Schedule->is_valid();
}

bool URammsCurbNegotiationController::StartReplan(const FRammsCurbProfile& Profile, FString& OutReason)
{
	if (IsNegotiating() || bStopping)
	{
		// Measuring for a plan resets what the crossing keeps (its phase, steps,
		// terrain and edge): a re-plan during one needs a measure of its own. The
		// same while a stopped crossing is braked to rest: its halt still runs
		// on that state.
		OutReason = IsNegotiating() ? TEXT("a re-plan during a crossing is not supported yet")
									: TEXT("braking to rest after the last crossing: try again once stopped");
		return false;
	}
	rammp::curb::PlannerInput In;
	if (!ReplanTask || !PreparePerWheel(Profile, In, OutReason))
	{
		return false;
	}
	ReplanTask->launch(In, *CrossingPlanner);
	SayIfHeld(*ReplanTask);
	ReplanGeneration = ++PlanGeneration;
	OutReason = TEXT("re-planning off the game thread");
	return true;
}

void URammsCurbNegotiationController::PollReplan()
{
	if (!ReplanTask || !Schedule || !ReplanTask->is_ready() || (bPerWheelCrossing && IsNegotiating()))
	{
		// A per-wheel crossing under way takes its own plans (StepPerWheel).
		return;
	}
	rammp::curb::CurbSchedule Done;
	ReplanTask->take(Done);
	if (ReplanGeneration != PlanGeneration || Tuning.Gait != ERammsCurbGait::PerWheel || IsNegotiating())
	{
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': a re-plan finished after %s; dropped"), *GetNameSafe(GetOwner()),
			ReplanGeneration != PlanGeneration ? TEXT("a newer plan") : TEXT("the gait or the crossing changed"));
		return;
	}
	*Schedule = MoveTemp(Done);
	// (The seat at the height that plan holds, as for a crossing's plan; a look, not a run.)
	AdoptSeatHeight(*Schedule, /*bForRun=*/false);
	AdoptSchedule();
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': re-planned off the game thread in %.0f ms (the launch held the tick %.2f ms): %s"),
		*GetNameSafe(GetOwner()), 1000.0 * ReplanTask->pending_seconds(), 1000.0 * ReplanTask->launch_seconds(), *RammsCurb::FromLib(Schedule->summary));
}

void URammsCurbNegotiationController::AdoptSchedule()
{
	PlanLines = RammsCurb::FromLib(Schedule->lines);
	PlanLines.Append(MeasureNotes);
	if (bFarDepthPending)
	{
		PlanLines.Add(FString::Printf(TEXT("far side: %s; the robot must see the rest on the approach"), *FarDepthWhy));
	}
	PlannedMinSpeed = static_cast<float>(Schedule->v_floor);
	PlannedMinMargin = static_cast<float>(Schedule->min_margin);
	bPlannedMargin = Schedule->is_valid();
}

float URammsCurbNegotiationController::CommandDelaySeconds() const
{
	if (CVarRammsCurbCommandDelayLag.GetValueOnGameThread() == 0)
	{
		return 0.0f;
	}
	// Without the physics-rate follower -- profiles stepped once a frame
	// (Ramms.Motor.PhysicsRateProfiles 0), or a backend that runs none (one with
	// no clock of its own, Chaos) -- each command reaches its servo half a frame
	// late on average.
	if (!RunsFollower())
	{
		return static_cast<float>(0.5 * CommandCadence.Interval);
	}
	return static_cast<float>(CommandCadence.SlewedDelay());
}

bool URammsCurbNegotiationController::RunsFollower() const
{
	static IConsoleVariable* const	Profiles = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Motor.PhysicsRateProfiles"));
	const URammsRobotBaseComponent* Base = EnsureBase();
	return !(Profiles && Profiles->GetInt() == 0) && Base && Base->GetSimulationTime() >= 0.0;
}

float URammsCurbNegotiationController::EffectiveServoLagSeconds() const
{
	return Tuning.ServoLagSeconds + CommandDelaySeconds();
}

bool URammsCurbNegotiationController::FiveBarHipTurns(const FLegState& State, FVector2D& OutPerCmX, FVector2D& OutPerCmZ) const
{
	OutPerCmX = OutPerCmZ = FVector2D::ZeroVector;
	if (!State.FiveBar || CVarRammsCurbHipRateWalk.GetValueOnGameThread() == 0 || (State.HipMaxRate.X <= 0.0f && State.HipMaxRate.Y <= 0.0f))
	{
		return false;
	}
	return FiveBarTurnsAt(State, FVector2D(State.CmdX, State.CmdZ), OutPerCmX, OutPerCmZ);
}

bool URammsCurbNegotiationController::FiveBarTurnsAt(const FLegState& State, const FVector2D& At, FVector2D& OutPerCmX, FVector2D& OutPerCmZ) const
{
	OutPerCmX = OutPerCmZ = FVector2D::ZeroVector;
	if (!State.FiveBar)
	{
		return false;
	}
	bool			bHere = false;
	const FVector2D Here = State.FiveBar->SolveTarget(At, bHere);
	if (!bHere)
	{
		return false;
	}
	// How far each hip turns per cm along Axis at the commanded pose: a probe
	// either side, the step halved where one side leaves the reach (near the
	// top of its travel a 5-bar's fore/aft band narrows to well under 2 cm),
	// one side alone at the edge.
	auto Turns = [&](const FVector2D& Axis, FVector2D& Out) {
		for (double HalfStepCm = 1.0; HalfStepCm >= 0.25 - 1e-9; HalfStepCm *= 0.5)
		{
			bool			bBack = false, bOn = false;
			const FVector2D Back = State.FiveBar->SolveTarget(At - Axis * HalfStepCm, bBack);
			const FVector2D On = State.FiveBar->SolveTarget(At + Axis * HalfStepCm, bOn);
			if (bBack && bOn)
			{
				Out = (On - Back) / (2.0 * HalfStepCm);
				return true;
			}
			if (HalfStepCm < 0.5 && (bBack || bOn))
			{
				Out = bOn ? (On - Here) / HalfStepCm : (Here - Back) / HalfStepCm;
				return true;
			}
		}
		return false;
	};
	return Turns(FVector2D(1.0, 0.0), OutPerCmX) && Turns(FVector2D(0.0, 1.0), OutPerCmZ);
}

bool URammsCurbNegotiationController::PreparePerWheel(const FRammsCurbProfile& Profile, rammp::curb::PlannerInput& In, FString& OutReason)
{
	CrossingPlanner = Planner.IsNone() ? &rammp::curb::per_wheel_planner() : rammp::curb::CurbPlanner::find(RammsCurb::ToLib(Planner));
	if (!CrossingPlanner)
	{
		FString There;
		for (const FName& Name : GetPlannerNames())
		{
			There += (There.IsEmpty() ? TEXT("") : TEXT(", ")) + Name.ToString();
		}
		OutReason = FString::Printf(TEXT("there is no curb planner '%s' (Planner): there are %s"), *Planner.ToString(), *There);
		return false;
	}
	const bool	bTerrain = Profile.Terrain.bValid;
	const float StepHeight = bTerrain ? Profile.Terrain.StepHeightCm : Profile.StepHeightCm;
	if (!FMath::IsFinite(StepHeight) || !FMath::IsFinite(Profile.EdgeDistanceCm) || !FMath::IsFinite(Profile.ApproachAngleDeg))
	{
		OutReason = TEXT("the step profile is not a number");
		return false;
	}
	if (bTerrain && !TerrainIsSound(Profile.Terrain))
	{
		OutReason = TEXT("the step profile's terrain is not a number, or its edge vectors are not unit and square");
		return false;
	}
	if (!bTerrain && Profile.EdgeDistanceCm < 0.0f)
	{
		OutReason = TEXT("EdgeDistanceCm cannot be negative: the edge must be ahead of the front wheels");
		return false;
	}
	if (!ResolveLegs(OutReason))
	{
		return false;
	}
	if (FMath::Abs(StepHeight) < Tuning.MinStepHeight)
	{
		OutReason = FString::Printf(TEXT("a %.1f cm step is no step; just drive"), StepHeight);
		return false;
	}
	if (FMath::Abs(StepHeight) > Tuning.MaxStepHeight)
	{
		OutReason = FString::Printf(TEXT("a %.1f cm step exceeds the %.1f cm limit"), StepHeight, Tuning.MaxStepHeight);
		return false;
	}
	if (Legs.Num() > rammp::curb::kMaxPlanLegs)
	{
		OutReason = FString::Printf(TEXT("the per-wheel planner takes at most %d legs"), rammp::curb::kMaxPlanLegs);
		return false;
	}

	// The robot as it stands: nothing planned per axle, no crossing (a per-wheel
	// one begins after this, BeginPerWheel).
	bPerWheelCrossing = false;
	GroundZ = 0.0;
	TerrainReference = 0.0;
	TerrainReferenceCmd = 0.0;
	EdgePoint = FVector::ZeroVector;
	Phase = ERammsCurbPhase::Idle;
	StepIndex = INDEX_NONE;
	Steps.Reset();
	PlanLines.Reset();
	PlanStepHeight = StepHeight;
	ActiveTerrain = FRammsCurbTerrain();
	MeasureNotes.Reset();
	if (Level)
	{
		Level->reset();
	}
	if (!Measure(OutReason))
	{
		return false;
	}
	double Lowest = TNumericLimits<double>::Max();
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		Lowest = FMath::Min(Lowest, LegState[i].WheelWorld.Z - Legs[i].WheelRadiusCm);
	}
	GroundZ = Lowest;
	if (!Measure(OutReason) || !PlaceEdge(Profile, OutReason))
	{
		return false;
	}
	ActiveTerrain = bTerrain ? Profile.Terrain
							 : RammsCurb::FromLib(rammp::curb::level_terrain(GroundZ, StepHeight, rammp::Vec2d(EdgePoint.X, EdgePoint.Y), rammp::Vec2d(Heading.X, Heading.Y)));
	if (bTerrain)
	{
		std::vector<rammp::curb::TerrainWheel> Wheels;
		GatherTerrainWheels(Wheels);
		if (!rammp::curb::check_wheels_on_near(RammsCurb::ToLib(Profile.Terrain), Wheels, rammp::Vec2d(Heading.X, Heading.Y), RammsCurb::LibOut(OutReason)))
		{
			return false;
		}
	}
	else if (!WheelsStandOnNear(OutReason))
	{
		// A profile without a terrain stands for level ground under every wheel,
		// and nothing has looked at the ground to say so. A robot standing across
		// a step (a retry by hand after a crossing stopped halfway) would be
		// planned with its wheels on the higher side taken as held in the air,
		// and the crossing would fault on its first tick ("terrain not as
		// detected") after the whole plan was made. A detected terrain keeps its
		// own check above and is not traced again here.
		return false;
	}
	bFarDepthPending = false;
	FarDepthWhy.Reset();
	FarDepthNeededCm = 0.0f;
	if (bTerrain)
	{
		rammp::curb::FarDepthNeed Need;
		GatherFarDepthNeed(Need);
		FarDepthNeededCm = Need.at(Profile.Terrain.ApproachAngleDeg);
		switch (rammp::curb::far_depth_verdict(RammsCurb::ToLib(Profile.Terrain), FarDepthNeededCm, RammsCurb::LibOut(FarDepthWhy).Pointer()))
		{
			case rammp::curb::FarDepth::ENOUGH:
				break;
			case rammp::curb::FarDepth::PENDING:
				bFarDepthPending = true;
				break;
			default:
				OutReason = FarDepthWhy;
				return false;
		}
	}

	// A crossing (or a look at one) planned afresh: the rider's preferences as
	// they are now (its re-plans keep these).
	CrossingPreferences = Preferences;
	if (!SeatState.HeightNote.IsEmpty())
	{
		MeasureNotes.Add(TEXT("seat: ") + SeatState.HeightNote);
	}
	FillPlannerInput(In);
	return true;
}

void URammsCurbNegotiationController::FillPlannerInput(rammp::curb::PlannerInput& In)
{
	// The planner's view of the robot: the model, each leg's tyre, preload,
	// where it is now and whether it is off the ground, each 5-bar's reach.
	EnsureFiveBarGrids();
	In = rammp::curb::PlannerInput();
	In.model = *Model;
	// The seat held at the rider's height: the crossing's own to fall back to, until a plan has (AdoptSeatHeight).
	if (SeatState.bResolved && SeatState.bFallback)
	{
		In.seat_fallback.set = true;
		In.seat_fallback.height_cm = SeatState.CrossingHeightCm;
		In.seat_fallback.x_range = RammsCurb::ToLib(SeatState.CrossingXRange);
	}
	In.terrain = RammsCurb::ToLib(ActiveTerrain);
	In.origin = RammsCurb::ToLib(ChassisOriginXY);
	In.origin_z = MeasuredOriginZ;
	In.heading = RammsCurb::ToLib(FVector2D(Heading.X, Heading.Y).GetSafeNormal());
	In.attitude_deg = rammp::Vec2d(MeasuredPitchDeg, MeasuredRollDeg);
	// The tuning as the rider's preferences shape it (FRammsCurbPreferences):
	// those the crossing was planned with (a re-plan keeps them).
	In.tuning = RammsCurb::ToLib(CrossingTuning());
	// The legs' lag the plan and its run take: the servos' own and the robot
	// base's command delay at this frame rate on top -- every position
	// command reaches its servo that much after it is sent (the follower's
	// delay, which the walks' leads once left out).
	In.command_delay_seconds = CommandDelaySeconds();
	In.follower = RunsFollower();
	In.tuning.servo_lag_seconds += static_cast<float>(In.command_delay_seconds);
	In.seat_reach_share = RammsCurb::SeatReachShare(CrossingPreferences);
	// Every stability margin at no less than the authored speeding up and
	// braking: a gentler smoothness slows the robot's moves, not its reserve
	// (the drive's catch-up ran past the gentler rates, and the poses planned
	// at them stood closer to tipping).
	In.margin_acceleration = FMath::Max(Tuning.Acceleration, In.tuning.acceleration);
	In.margin_deceleration = FMath::Max(Tuning.Deceleration, In.tuning.deceleration);
	// With the centre wheels taking over the balancing at the rear corners
	// (Ramms.Curb.ClimbCentreHandOff up a curb, DescentCentreHandOff down one):
	// fast enough a walk for a landed centre wheel to stand still under the
	// chassis.
	if (rammp::curb::centre_hand_off_on(In.terrain.step_height_cm >= 0.0f, In.model))
	{
		In.tuning.center_shift_speed = FMath::Max(In.tuning.center_shift_speed, static_cast<float>(rammp::curb::climb_centre_walk_speed_cm_s()));
	}
	TArray<rammp::curb::EntryWheel, TInlineAllocator<8>> Entry;
	const URammsRobotBaseComponent*						Base = EnsureBase();
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg&	Leg = Legs[i];
		const FLegState&		State = LegState[i];
		rammp::curb::PlannerLeg& L = In.legs.emplace_back();
		L.name = RammsCurb::ToLib(Leg.Name);
		L.tyre_width_cm = Leg.TyreWidthCm;
		L.preload_cm = Tuning.PlantPreload + (Leg.Drive == ERammsCurbWheelDrive::Main ? Tuning.MainWheelPreload : 0.0f);
		L.measured = rammp::Vec2d(State.MeasuredX, State.MeasuredZ);
		const double Bottom =
			State.WheelWorld.Z - Leg.WheelRadiusCm - ActiveTerrain.Near.HeightAt(FVector2D(State.WheelWorld.X, State.WheelWorld.Y));
		L.off_ground = Bottom > ContactToleranceCm;
		// (As every tick of the crossing measures it: until the first, which waits for the plan, the raised wheels of a
		// drive mode read as standing, and as wheels that do not turn.)
		LegState[i].WheelBottom = static_cast<float>(Bottom);
		L.max_crank_rate_rad_s = Leg.MaxCrankRateRadS;
		if (FiveBarGrids && rammp::has(FiveBarGrids->grids, i))
		{
			L.grid = FiveBarGrids->grids[i];
		}
		rammp::curb::EntryWheel& W = Entry.AddDefaulted_GetRef();
		W.main = Leg.Drive == ERammsCurbWheelDrive::Main;
		W.on_ground = !L.off_ground;
		W.joint_rate = Base ? Base->GetMotorVelocity(Leg.Wheel.MotorId) * (Leg.Wheel.bInvert ? -1.0f : 1.0f) : 0.0f;
		W.radius_cm = Leg.WheelRadiusCm;
		W.roll_forward = FMath::Cos(FMath::DegreesToRadians(Leg.Wheel.RollDirectionDeg));
	}
	BuildFinishStance(In.finish);
	In.entry_speed_cm_s = rammp::curb::entry_speed(RammsCurb::ToLib(Entry), Telemetry && Telemetry->motion.is_full(), Telemetry ? Telemetry->motion.get_speed() : 0.0f);
	// Moving (rolling on, or back on a slope the stance does not hold).
	const float Moving = Telemetry && Telemetry->motion.is_full() ? Telemetry->motion.get_speed() : 0.0f;
	In.on_the_move = In.entry_speed_cm_s > rammp::curb::kStopSpeedCmS || Moving < -rammp::curb::kStopSpeedCmS;
}

bool URammsCurbNegotiationController::PerAxleAccepts(const FRammsCurbProfile& Profile, FString& OutReason) const
{
	// Lifting both wheels of an axle together puts one of them over the curb
	// face while the other is still a skew short of it: past about 10 deg
	// there is no axle pose that serves both.
	const float Approach = Profile.Terrain.bValid ? Profile.Terrain.ApproachAngleDeg : Profile.ApproachAngleDeg;
	if (FMath::Abs(Approach) > rammp::curb::kPerAxleMaxApproachDeg)
	{
		OutReason = FString::Printf(TEXT("the per-axle gait lifts both wheels of an axle together, which works only within %.0f "
										 "deg of square; this edge is %+.1f deg off"),
			rammp::curb::kPerAxleMaxApproachDeg, Approach);
		return false;
	}
	return true;
}

bool URammsCurbNegotiationController::PlaceEdge(const FRammsCurbProfile& Profile, FString& OutReason)
{
	// The edge, along the heading the crossing holds, from where the front
	// wheels are now: progress is reckoned from its near end.
	FVector FrontSum = FVector::ZeroVector;
	int32	FrontCount = 0;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		if (Legs[i].Axle == ERammsCurbAxle::Front && LegState[i].bHasWorld)
		{
			FrontSum += LegState[i].WheelWorld;
			++FrontCount;
		}
	}
	if (FrontCount == 0)
	{
		OutReason = TEXT("the front wheels cannot be located");
		return false;
	}
	EdgePoint = Horizontal(FrontSum / FrontCount) + Heading * Profile.EdgeDistanceCm;
	// Measure() reckoned progress from the edge as it stood then (none yet):
	// against the edge just placed, so that the plan's first step -- and
	// GetWheelProgress after CheckFeasibility -- see where the wheels are.
	for (FLegState& State : LegState)
	{
		if (State.bHasWorld)
		{
			State.Progress = static_cast<float>(FVector::DotProduct(Horizontal(State.WheelWorld - EdgePoint), Heading));
		}
	}
	return true;
}

double URammsCurbNegotiationController::SwingCentreZ(int32 LegIndex, const FVector2D& At, float ToLandCm) const
{
	// The highest the wheel's rim would touch -- the higher surface reaching
	// FaceMargin out over the face on a climb, EdgeMargin past the lip on a
	// descent, so the tyre keeps that much from the corner sideways as well --
	// plus SwingClearance under it. Climbing, over the rest of the way to
	// where it lands; descending, over its footprint and a little ahead.
	const FRammsCurbLeg&					Leg = Legs[LegIndex];
	const bool								bClimb = PlanStepHeight > 0.0f;
	const double							Dilation = bClimb ? Tuning.FaceMargin : Tuning.EdgeMargin;
	const FVector2D							H(Heading.X, Heading.Y);
	const float								Ahead = bClimb ? FMath::Max(0.0f, ToLandCm) : rammp::curb::kDescentSwingLookCm;
	const int32								N = FMath::Max(2, FMath::CeilToInt(Ahead / SpanSampleCm) + 1);
	TArray<FVector2D, TInlineAllocator<64>> Path;
	for (int32 k = 0; k < N; ++k)
	{
		Path.Add(At + H * (Ahead * k / (N - 1)));
	}
	return rammp::curb::path_clearance_height(RammsCurb::ToLib(ActiveTerrain), RammsCurb::ToLib(Path), RammsCurb::ToLib(RollDirectionOf(Leg, Heading)), Leg.WheelRadiusCm, Leg.TyreWidthCm,
			   Dilation)
		+ Tuning.SwingClearance;
}

float URammsCurbNegotiationController::ToLandCm(int32 LegIndex) const
{
	const ERammsCurbAxle Axle = Legs[LegIndex].Axle;
	for (int32 k = FMath::Max(0, StepIndex); k < Steps.Num(); ++k)
	{
		if (Steps[k].Phase == ERammsCurbPhase::Advance && Steps[k].Axle == Axle)
		{
			return FMath::Max(0.0f, Steps[k].AdvanceTo - AxleProgress(Axle));
		}
	}
	return 0.0f;
}

FVector2D URammsCurbNegotiationController::BellyHalfExtent() const
{
	// As tuned, or the corner crank pivots fore/aft and the corner wheels
	// across.
	return RammsCurb::FromLib(rammp::curb::belly_half_extent_of(RammsCurb::ToLib(Legs), RammsCurb::ToLib(Tuning)));
}

double URammsCurbNegotiationController::BellyTopAt(const FVector2D& Origin) const
{
	// The highest ground under the belly plate with the chassis origin over
	// Origin, facing the heading: the surface under each point of the plate,
	// and the higher side's lip where the plate crosses the edge.
	const FVector2D Half = BellyHalfExtent();
	const FVector2D H(Heading.X, Heading.Y);
	const FVector2D Right(-H.Y, H.X);
	const double	NH = FVector2D::DotProduct(ActiveTerrain.EdgeNormal, H);
	double			Top = -TNumericLimits<double>::Max();
	for (int32 b = -1; b <= 1; ++b)
	{
		const FVector2D Line = Origin + Right * (b * Half.Y);
		for (int32 a = -2; a <= 2; ++a)
		{
			Top = FMath::Max(Top, ActiveTerrain.SurfaceAt(Line + H * (0.5 * a * Half.X)));
		}
		if (FMath::Abs(NH) > 1e-6)
		{
			const double X = -ActiveTerrain.DistancePastEdge(Line) / NH;
			if (FMath::Abs(X) <= Half.X)
			{
				const FVector2D P = Line + H * X;
				Top = FMath::Max(Top, FMath::Max(ActiveTerrain.Near.HeightAt(P), ActiveTerrain.Far.HeightAt(P)));
			}
		}
	}
	return Top;
}

void URammsCurbNegotiationController::SpanGoals(const FAxleGoal Goals[3], const TArray<float>& LegX, float FiveBarSpreadCm,
	float SFrom, float STo, float SLand, FGoalSpan& Out) const
{
	// The chassis moved along the heading by s, every 2 cm over the stretch
	// (and a little either side): each wheel's surface over the reference
	// the chassis height is planned on, and the belly's ground.
	const int32 NumLegs = Legs.Num();
	Out.Offset.Init(FVector2D(TNumericLimits<double>::Max(), -TNumericLimits<double>::Max()), NumLegs);
	Out.Floor = -TNumericLimits<float>::Max();
	const FVector2D H(Heading.X, Heading.Y);
	const float		Lo = FMath::Min(SFrom, STo) - SpanSlackCm;
	const float		Hi = FMath::Max(SFrom, STo) + SpanSlackCm;
	const int32		N = FMath::Max(2, FMath::CeilToInt((Hi - Lo) / SpanSampleCm) + 1);
	Out.SampleFrom = Lo;
	Out.SampleTo = Hi;
	Out.SampleFloor.SetNum(N);
	Out.SampleReference.SetNum(N);
	Out.SampleOffset.Init(FVector2D(NAN, NAN), N * NumLegs);

	TArray<rammp::curb::TerrainLeg, TInlineAllocator<8>> Wheels;
	TArray<double, TInlineAllocator<8>>					Offsets;
	Wheels.SetNum(NumLegs);
	Offsets.SetNum(NumLegs);
	for (int32 k = 0; k < N; ++k)
	{
		const double S = Lo + (Hi - Lo) * k / (N - 1);
		for (int32 i = 0; i < NumLegs; ++i)
		{
			const FRammsCurbLeg&	Leg = Legs[i];
			const FLegState&		State = LegState[i];
			const float				Dx = State.FiveBar && LegX.IsValidIndex(i) ? LegX[i] - State.MeasuredX : 0.0f;
			rammp::curb::TerrainLeg& W = Wheels[i];
			const FAxleGoal&		Goal = Goals[static_cast<int32>(Leg.Axle)];
			W.xy = RammsCurb::ToLib(FVector2D(State.WheelWorld.X, State.WheelWorld.Y) + H * (S + Dx));
			// A lifted wheel counts the surface under it; a planted one the
			// one it stands on.
			W.far_side = Goal.Goal == ELegGoal::Swing ? ActiveTerrain.DistancePastEdge(RammsCurb::FromLib(W.xy)) >= 0.0 : Goal.bFar;
			W.radius_cm = Leg.WheelRadiusCm;
			W.contact_width_cm = rammp::curb::contact_width(Leg.TyreWidthCm, Leg.ContactWidthCm);
			W.roll_direction = RammsCurb::ToLib(RollDirectionOf(Leg, Heading));
		}
		const double D = rammp::curb::terrain_offsets(RammsCurb::ToLib(ActiveTerrain), RammsCurb::ToLib(Wheels), GroundZ, PlanStepHeight, rammp::Vec2d{}, RammsCurb::ToLib(Offsets));
		for (int32 i = 0; i < NumLegs; ++i)
		{
			const FRammsCurbLeg& Leg = Legs[i];
			const FAxleGoal&	 Goal = Goals[static_cast<int32>(Leg.Axle)];
			FVector2D&			 Range = Out.Offset[i];
			FVector2D&			 Here = Out.SampleOffset[k * NumLegs + i];
			// Into the stretch's range, and (bHere) this sample's.
			auto Add = [&Range, &Here](double V, bool bHere = true) {
				Range.X = FMath::Min(Range.X, V);
				Range.Y = FMath::Max(Range.Y, V);
				if (bHere)
				{
					Here.X = FMath::IsNaN(Here.X) ? V : FMath::Min(Here.X, V);
					Here.Y = FMath::IsNaN(Here.Y) ? V : FMath::Max(Here.Y, V);
				}
			};
			switch (Goal.Goal)
			{
				case ELegGoal::Hold:
					Add(0.0, /*bHere=*/false);
					break;
				case ELegGoal::Swing:
				{
					// Carried clear of the terrain over the world, against a
					// reference that moves with the wheels -- up to where it
					// lands, past which it is planted, not carried: the
					// stretch's slack beyond the landing is not its.
					if (S > SLand && Range.X <= Range.Y)
					{
						break;
					}
					const double LevelZ = Goal.Level + Leg.WheelRadiusCm + Tuning.SwingClearance;
					const double Clear = SwingCentreZ(i, RammsCurb::FromLib(Wheels[i].xy), static_cast<float>(FMath::Max(0.0, SLand - S))) - GroundZ;
					Add(Clear - D - LevelZ);
					break;
				}
				default:
				{
					Add(Offsets[i]);
					if (LegState[i].FiveBar && FiveBarSpreadCm > 0.0f)
					{
						// Walked fore/aft, the wheel stands a little higher or
						// lower on its surface.
						const double At = rammp::curb::surface_height(RammsCurb::ToLib(ActiveTerrain), Goal.bFar, Wheels[i].xy);
						for (const double Sign : { -1.0, 1.0 })
						{
							Add(Offsets[i] + rammp::curb::surface_height(RammsCurb::ToLib(ActiveTerrain), Goal.bFar, Wheels[i].xy + RammsCurb::ToLib(H * (Sign * FiveBarSpreadCm)))
								- At);
						}
					}
					break;
				}
			}
		}
		// The belly over the highest ground under it.
		const float Floor = static_cast<float>(BellyTopAt(ChassisOriginXY + H * S) - GroundZ - D) + Tuning.ChassisClearance
			- Tuning.ChassisUnderside;
		Out.SampleFloor[k] = Floor;
		Out.SampleReference[k] = static_cast<float>(D);
		Out.Floor = FMath::Max(Out.Floor, Floor);
	}
}

FVector2D URammsCurbNegotiationController::FiveBarReachAt(int32 LegIndex, float X) const
{
	const FLegState& State = LegState[LegIndex];
	if (!State.FiveBar)
	{
		return FVector2D(1.0, 0.0);
	}
	const int64 Key = (static_cast<int64>(LegIndex) << 32) | static_cast<uint32>(FMath::RoundToInt(X * 10.0f));
	if (const FVector2D* Found = FiveBarReachCache.Find(Key))
	{
		return *Found;
	}
	auto Reaches = [&](double Z) {
		bool bReachable = false;
		State.FiveBar->SolveTarget(FVector2D(X, Z), bReachable);
		return bReachable;
	};
	// A reachable height first, scanning the leg's extent; then each end of
	// the stretch around it, by halving.
	const double Lo0 = State.HeightRange.X - 1.0, Hi0 = State.HeightRange.Y + 1.0;
	double		 Inside = TNumericLimits<double>::Max();
	for (double Z = Lo0; Z <= Hi0; Z += 0.5)
	{
		if (Reaches(Z))
		{
			Inside = Z;
			break;
		}
	}
	FVector2D Reach(1.0, 0.0);
	if (Inside < TNumericLimits<double>::Max())
	{
		double A = Lo0, B = Inside;
		for (int32 n = 0; n < 16; ++n)
		{
			const double M = 0.5 * (A + B);
			(Reaches(M) ? B : A) = M;
		}
		Reach.X = B;
		double C = Inside, E = Hi0;
		for (double Z = Inside; Z <= Hi0; Z += 0.5)
		{
			if (!Reaches(Z))
			{
				E = Z;
				break;
			}
			C = Z;
		}
		for (int32 n = 0; n < 16; ++n)
		{
			const double M = 0.5 * (C + E);
			(Reaches(M) ? C : E) = M;
		}
		Reach.Y = C;
	}
	FiveBarReachCache.Add(Key, Reach);
	return Reach;
}

FVector2D URammsCurbNegotiationController::CorridorAt(const FAxleGoal Goals[3], TConstArrayView<FVector2D> Offset, float Floor,
	const TArray<float>& LegX, int32* OutLo, int32* OutHi) const
{
	// Each leg's goal height falls one for one as the chassis rises, so each
	// allows a stretch of chassis heights -- over the least and most the
	// terrain puts its wheel at; the belly a least one. A lifted leg bounds it
	// from below only: a chassis higher than it needs carries the wheel at
	// the leg's lowest reach, higher than it need be.
	const float Margin = Tuning.LegRangeMargin;
	double		Lo = Floor, Hi = TNumericLimits<double>::Max();
	int32		LoLeg = -1, HiLeg = -1;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FAxleGoal& Goal = Goals[static_cast<int32>(Legs[i].Axle)];
		if (Goal.Goal == ELegGoal::Hold || !Offset.IsValidIndex(i) || !IsFinite(Offset[i]))
		{
			continue;
		}
		const double ALo = GoalHeight(i, Goal, 0.0f, static_cast<float>(Offset[i].X));
		const double AHi = GoalHeight(i, Goal, 0.0f, static_cast<float>(Offset[i].Y));
		FVector2D	 Z = LegState[i].HeightRange;
		if (LegState[i].FiveBar)
		{
			Z = FiveBarReachAt(i, LegX.IsValidIndex(i) ? LegX[i] : LegState[i].InitialX);
		}
		if (Z.X > Z.Y)
		{
			Lo = 1.0;
			Hi = 0.0;
			LoLeg = HiLeg = i;
			break;
		}
		if (AHi - (Z.Y - Margin) > Lo)
		{
			Lo = AHi - (Z.Y - Margin);
			LoLeg = i;
		}
		if (Goal.Goal != ELegGoal::Swing && ALo - (Z.X + Margin) < Hi)
		{
			Hi = ALo - (Z.X + Margin);
			HiLeg = i;
		}
	}
	if (OutLo)
	{
		*OutLo = LoLeg;
	}
	if (OutHi)
	{
		*OutHi = HiLeg;
	}
	return FVector2D(Lo, Hi);
}

float URammsCurbNegotiationController::FCorridorPath::At(float Travel) const
{
	if (!IsValid())
	{
		return 0.0f;
	}
	const float K = FMath::Clamp((Travel - From) / Step, 0.0f, static_cast<float>(Heights.Num() - 1));
	const int32 I = FMath::Min(FMath::FloorToInt(K), Heights.Num() - 1);
	const int32 J = FMath::Min(I + 1, Heights.Num() - 1);
	return FMath::Lerp(Heights[I], Heights[J], K - I);
}

bool URammsCurbNegotiationController::PlanLiftCorridor(ERammsCurbAxle Axle, TArrayView<const FGoalSet> Sets, float PreferredHeight,
	float PreferredCenterX, float MinMargin, float& OutHeight, TArray<float>& OutLegX, float& OutShift, float& OutMargin,
	FCorridorPath& OutPath, FString& OutReason) const
{
	// The centre wheels' offsets, best first, as PlanLift tries them; both at
	// one offset here.
	// Where the centre wheels are placed from: the per-axle gait's own reference
	// (see BuildSteps); the margin they are checked on is the robot model's.
	const float			CenterOfMassX = Tuning.CenterOfMassX;
	const TArray<float> Candidates = CentreCandidates(Axle, PreferredCenterX, CenterOfMassX);
	const float			Wanted = Axle == ERammsCurbAxle::Center ? 0.0f : FMath::Abs(PreferredCenterX - CenterOfMassX);
	const int32			NumLegs = Legs.Num();
	auto				Name = [this](int32 Leg) {
		   return Legs.IsValidIndex(Leg) ? FString::Printf(TEXT("leg '%s'"), *Legs[Leg].Name.ToString()) : FString(TEXT("the belly"));
	};

	// One grid over every set's stretch. The chassis may rise or sink by at
	// most Rate between samples: BaseHeightSpeed over the time the robot
	// takes between them at the most it may come in at.
	float From = TNumericLimits<float>::Max(), To = -TNumericLimits<float>::Max();
	for (const FGoalSet& Set : Sets)
	{
		if (Set.Span && Set.Span->SampleFloor.Num() >= 2)
		{
			From = FMath::Min(From, Set.Span->SampleFrom);
			To = FMath::Max(To, Set.Span->SampleTo);
		}
	}
	if (From >= To)
	{
		OutReason = FString::Printf(TEXT("no chassis path lets the %s axle cross: nothing to plan it over"), AxleName(Axle));
		return false;
	}
	const int32 N = FMath::Max(2, FMath::CeilToInt((To - From) / SpanSampleCm) + 1);
	const float Ds = (To - From) / (N - 1);
	// (The per-axle gait runs at the authored speed -- the rider's preferences
	// shape the per-wheel gait only -- and plans at it.)
	const float VPlan = FMath::Max3(Tuning.DriveSpeed, MeasuredWheelSpeed(), 1.0f);
	const float Rate = Tuning.BaseHeightSpeed * Ds / VPlan;
	const float Half = 0.5f * Tuning.MinCorridorCm;

	float	BestCost = TNumericLimits<float>::Max();
	FString FirstWhy;
	for (const float X : Candidates)
	{
		TArray<float> LegX;
		LegX.Init(0.0f, NumLegs);
		for (int32 i = 0; i < NumLegs; ++i)
		{
			if (LegState[i].FiveBar)
			{
				LegX[i] = X;
			}
		}
		const float Shift = Axle == ERammsCurbAxle::Front ? X - CenterOfMassX
			: Axle == ERammsCurbAxle::Rear				  ? CenterOfMassX - X
														  : 0.0f;

		// At each sample, the heights (world, over GroundZ) every set that
		// may be in force there allows.
		TArray<FVector2D> Band;
		TArray<double>	  Wish;
		Band.SetNum(N);
		Wish.Init(NAN, N);
		double Narrowest = TNumericLimits<double>::Max();
		bool   bOk = true;
		for (int32 k = 0; k < N && bOk; ++k)
		{
			const float S = From + Ds * k;
			double		Lo = -TNumericLimits<double>::Max(), Hi = TNumericLimits<double>::Max();
			int32		LoLeg = -1, HiLeg = -1;
			double		Reference = 0.0;
			bool		bAny = false;
			for (const FGoalSet& Set : Sets)
			{
				const FGoalSpan* Span = Set.Span;
				const int32		 M = Span ? Span->SampleFloor.Num() : 0;
				if (M < 2 || S < Span->SampleFrom - 1e-3f || S > Span->SampleTo + 1e-3f)
				{
					continue;
				}
				const int32		J = FMath::Clamp(FMath::RoundToInt((S - Span->SampleFrom) / (Span->SampleTo - Span->SampleFrom) * (M - 1)), 0, M - 1);
				int32			SetLo = -1, SetHi = -1;
				const FVector2D C = CorridorAt(Set.Goals, TConstArrayView<FVector2D>(Span->SampleOffset.GetData() + J * NumLegs, NumLegs),
					Span->SampleFloor[J], LegX, &SetLo, &SetHi);
				const double	D = Span->SampleReference[J];
				if (!bAny)
				{
					Reference = D;
					bAny = true;
				}
				if (C.X + D > Lo)
				{
					Lo = C.X + D;
					LoLeg = SetLo;
				}
				if (C.Y + D < Hi)
				{
					Hi = C.Y + D;
					HiLeg = SetHi;
				}
			}
			if (!bAny)
			{
				// None in force here (none should be: the sets' stretches
				// overlap); the path holds.
				Band[k] = FVector2D(-1e6, 1e6);
				continue;
			}
			if (Hi - Lo < Tuning.MinCorridorCm)
			{
				bOk = false;
				if (FirstWhy.IsEmpty())
				{
					FirstWhy = FString::Printf(TEXT("%s needs the chassis at %.1f cm or more where %s needs it at %.1f cm or less, a "
													"corridor of %.1f cm (%.1f at least)"),
						*Name(LoLeg), Lo - Reference, *Name(HiLeg), Hi - Reference, Hi - Lo, Tuning.MinCorridorCm);
				}
				break;
			}
			Band[k] = FVector2D(Lo + Half, Hi - Half);
			Narrowest = FMath::Min(Narrowest, Hi - Lo);
			// The preferred height over the terrain there, a margin in from
			// the band's sides where it has room.
			const double Keep = FMath::Min(static_cast<double>(Tuning.LegRangeMargin), 0.5 * (Band[k].Y - Band[k].X));
			Wish[k] = FMath::Clamp(PreferredHeight + Reference, Band[k].X + Keep, Band[k].Y - Keep);
		}
		if (!bOk)
		{
			continue;
		}

		// A path inside every band, moving no faster than Rate a sample, as
		// near the preferred height as that lets it (rammp::curb::corridor_path).
		std::vector<float> Path;
		int32			   Stuck = INDEX_NONE;
		if (!rammp::curb::corridor_path(RammsCurb::ToLib(Band), RammsCurb::ToLib(Wish), Rate, Path, Stuck))
		{
			if (FirstWhy.IsEmpty())
			{
				FirstWhy = FString::Printf(TEXT("its corridor moves faster than the chassis can follow (BaseHeightSpeed %.0f cm/s at "
												"%.0f cm/s), %.0f cm into the axle's crossing"),
					Tuning.BaseHeightSpeed, VPlan, From + Ds * Stuck);
			}
			continue;
		}

		// The robot's stability margin along the path: each set, at each
		// sample its stretch reaches, at the path's height there over that
		// set's terrain reference, each leg over the terrain at that sample
		// (as CorridorAt bounds it), not the middle of its whole stretch's.
		float Margin = TNumericLimits<float>::Max();
		for (const FGoalSet& Set : Sets)
		{
			const FGoalSpan* Span = Set.Span;
			const int32		 M = Span ? Span->SampleFloor.Num() : 0;
			if (M < 2)
			{
				continue;
			}
			for (int32 k = 0; k < N; ++k)
			{
				const float S = From + Ds * k;
				if (S < Span->SampleFrom - 1e-3f || S > Span->SampleTo + 1e-3f)
				{
					continue;
				}
				const int32 J = FMath::Clamp(FMath::RoundToInt((S - Span->SampleFrom) / (Span->SampleTo - Span->SampleFrom) * (M - 1)), 0, M - 1);
				Margin = FMath::Min(Margin, PlannedMargin(Set.Goals, Path[k] - Span->SampleReference[J], LegX, Span, false, TConstArrayView<FVector2D>(Span->SampleOffset.GetData() + J * NumLegs, NumLegs)));
			}
		}
		if (Margin < MinMargin - KINDA_SMALL_NUMBER)
		{
			if (FirstWhy.IsEmpty())
			{
				FirstWhy = FString::Printf(TEXT("with its centre wheels %+.1f cm fore/aft the robot stands only %.1f cm inside its wheels "
												"(%.1f at least, braking or speeding up included)"),
					X, Margin, MinMargin);
			}
			continue;
		}

		// The full stability margin first, then the widest corridor.
		const float Cost = 2.0f * FMath::Max(0.0f, Wanted - Shift) - 0.01f * static_cast<float>(Narrowest);
		if (Cost >= BestCost)
		{
			continue;
		}
		BestCost = Cost;
		OutLegX = LegX;
		OutShift = Shift;
		OutMargin = Margin;
		OutPath.From = From;
		OutPath.Step = Ds;
		OutPath.Heights = RammsCurb::FromLib(Path);
		// The step's plan height: the path's where the first set begins, over
		// that set's terrain reference.
		const FGoalSpan* First = Sets[0].Span;
		const float		 Start = First ? First->SampleFrom : From;
		const float		 Reference = First && First->SampleReference.Num() > 0 ? First->SampleReference[0] : 0.0f;
		OutHeight = OutPath.At(Start) - Reference;
	}
	if (BestCost < TNumericLimits<float>::Max())
	{
		return true;
	}
	OutReason = FString::Printf(TEXT("no chassis path lets the %s axle cross: %s"), AxleName(Axle),
		FirstWhy.IsEmpty() ? TEXT("the centre wheels cannot shift far enough past the centre of mass") : *FirstWhy);
	return false;
}

bool URammsCurbNegotiationController::BuildSteps(const FRammsCurbProfile& Profile, FString& OutReason)
{
	const float StepHeight = Profile.StepHeightCm;
	if (!PerAxleAccepts(Profile, OutReason))
	{
		return false;
	}
	if (!PlaceEdge(Profile, OutReason))
	{
		return false;
	}
	PlanStepHeight = StepHeight;
	// Every span's travel, and a corridor path's, is measured from here.
	PlanOriginXY = ChassisOriginXY;

	TArray<float> InitialLegX;
	for (const FLegState& State : LegState)
	{
		InitialLegX.Add(State.InitialX);
	}

	float FrontRadius = 0.0f;
	float AxleRadius[3] = { 0.0f, 0.0f, 0.0f };
	for (const FRammsCurbLeg& Leg : Legs)
	{
		float& R = AxleRadius[static_cast<int32>(Leg.Axle)];
		R = FMath::Max(R, Leg.WheelRadiusCm);
	}
	FrontRadius = AxleRadius[0];

	const bool	bClimb = StepHeight > 0.0f;
	const float High = FMath::Max(0.0f, StepHeight);

	Steps.Reset();
	PlanLines.Reset();
	bPlannedMargin = false;
	PlannedMinMargin = 0.0f;
	// The least stability margin a pose the plan holds leaves (PlannedMargin):
	// each axle's lift, and the stance the robot drove up in with an axle up.
	auto NotePlannedMargin = [this](float Margin) {
		PlannedMinMargin = bPlannedMargin ? FMath::Min(PlannedMinMargin, Margin) : Margin;
		bPlannedMargin = true;
	};
	// The per-axle gait places its centre wheels StabilityMargin either side
	// of its own 1-D reference, CenterOfMassX (deprecated with the gait), as
	// it always has: the placement is a preference its timing was tuned on.
	// Moved by the robot model's few millimetres of centre of mass, the plans
	// moved with it and were no steadier for it. What a placement must pass
	// is the robot model's 2-D margin (PlanLift, PlannedMargin).
	const float CenterOfMassX = Tuning.CenterOfMassX;

	// Where along the chassis' travel from here (s, cm along the heading)
	// each axle's steps can come: its wheels' braking points, which its lift
	// must be done by, and where it has advanced to its landing. Each set of
	// goals is checked over every s it can hold at, each leg on the terrain
	// under its own wheel there.
	float Progress0[3], SBrake[3], AdvanceTo[3], SAdv[3];
	for (int32 a = 0; a < 3; ++a)
	{
		Progress0[a] = TNumericLimits<float>::Max();
		SBrake[a] = TNumericLimits<float>::Max();
	}
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		if (!LegState[i].bHasWorld)
		{
			continue;
		}
		const int32 a = static_cast<int32>(Legs[i].Axle);
		const float Brake = bClimb ? -Tuning.FaceMargin - Legs[i].WheelRadiusCm : -Tuning.EdgeMargin;
		Progress0[a] = FMath::Min(Progress0[a], LegState[i].Progress);
		SBrake[a] = FMath::Min(SBrake[a], Brake - LegState[i].Progress);
	}
	for (int32 a = 0; a < 3; ++a)
	{
		// Past the edge where it is farthest: progress is measured from its
		// near end, and a wheel landing short of its own stretch of edge lands
		// on the corner.
		AdvanceTo[a] = (bClimb ? Tuning.LandingOverlap : AxleRadius[a] + Tuning.DropClearance) + Profile.EdgeSkewCm;
		SAdv[a] = AdvanceTo[a] - Progress0[a];
	}
	const float SettleTo = AxleRadius[2] + Tuning.FinishClearance + Profile.EdgeSkewCm;
	const float SSettle = SettleTo - Progress0[2];
	// Where the gait's first Prepare begins, PrepareDistance short of the
	// front wheels' first window; the level-in starts earlier still, so that
	// the base is level before any wheel is kLevelBeforeEdgeCm from its edge.
	const float PrepareFrom = (bClimb ? -(FrontRadius + Tuning.FaceMargin) : -Tuning.EdgeMargin) - Tuning.PrepareDistance;
	const float ApproachDeg = Profile.Terrain.bValid ? Profile.Terrain.ApproachAngleDeg : Profile.ApproachAngleDeg;
	const float VPlan = FMath::Max(Tuning.DriveSpeed, MeasuredWheelSpeed());
	const float EarliestLevelIn = FMath::Min(PrepareFrom, -rammp::curb::level_in_start_cm(rammp::curb::kLevelInPlanSeconds, VPlan, ApproachDeg));
	// Where each axle's legs may start to move for it: the level-in for the
	// front, the axle before's landing for the others (moved on below when
	// that landing is).
	float SFromNext = FMath::Max(0.0f, EarliestLevelIn - Progress0[0]);

	// A stance with every wheel down, as near the given height as the legs
	// allow. The robot may have started in one that is neither: the
	// differential stance holds the front corners clear and pitches the
	// chassis, and the gait's heights are all reckoned for a level chassis.
	auto AllDown = [this](float SupportLevel, bool bFar, float NearHeight, const TArray<float>& LegX, const FGoalSpan& Span,
					   float& OutHeight) {
		FAxleGoal Down[3];
		for (int32 a = 0; a < 3; ++a)
		{
			Down[a] = { ELegGoal::Support, SupportLevel, bFar };
		}
		for (float D = 0.0f; D < 20.0f; D += 0.25f)
		{
			for (const float H : { NearHeight + D, NearHeight - D })
			{
				if (IsReachable(Down, H, LegX, -1000.0f, &Span, nullptr))
				{
					OutHeight = H;
					return true;
				}
			}
		}
		return false;
	};

	// Approach in the stance the robot is driving in -- outdoors, the
	// differential stance, front corners up -- and change it only once close.
	FStep Approach;
	Approach.Phase = ERammsCurbPhase::Approach;
	for (int32 a = 0; a < 3; ++a)
	{
		Approach.Axles[a] = { ELegGoal::Hold, 0.0f, false };
	}
	Approach.LegX = InitialLegX;
	Approach.BaseHeight = InitialBaseHeight;
	Approach.Span.Offset.Init(FVector2D::ZeroVector, Legs.Num());

	// An axle already clear of the ground at the start (bStartsLifted, as
	// BuildPlan measured it) stays up from the approach into its own crossing.
	bool bHasLegs[3] = { false, false, false };
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		bHasLegs[static_cast<int32>(Legs[i].Axle)] = true;
	}

	// The approach carries the stance's lifted axle up all the way to the
	// edge, standing on the other two: the stance is planned like a lift of
	// it, and its margin -- the legs where they started -- counts with the
	// lifts'. A front axle kept up into its own crossing then has its centre
	// wheels moved from there to the lift's offsets, past no margin below
	// either end.
	ApproachLiftedAxle = INDEX_NONE;
	int32 LiftedAxles = 0;
	for (int32 a = 0; a < 3; ++a)
	{
		if (bHasLegs[a] && bStartsLifted[a])
		{
			ApproachLiftedAxle = a;
			++LiftedAxles;
		}
	}
	if (LiftedAxles != 1)
	{
		ApproachLiftedAxle = INDEX_NONE;
	}
	if (LiftedAxles > 0)
	{
		NotePlannedMargin(PlannedMargin(Approach.Axles, Approach.BaseHeight, InitialLegX, &Approach.Span, /*bStanding=*/false));
	}
	Approach.ApproachTo = PrepareFrom;
	Approach.SpeedFraction = 1.0f;
	Steps.Add(Approach);

	float Height = Approach.BaseHeight;
	for (int32 AxleIndex = 0; AxleIndex < 3; ++AxleIndex)
	{
		const ERammsCurbAxle Axle = static_cast<ERammsCurbAxle>(AxleIndex);
		FAxleGoal			 Before[3], Swing[3], After[3];
		for (int32 a = 0; a < 3; ++a)
		{
			Before[a] = { ELegGoal::Support, a < AxleIndex ? StepHeight : 0.0f, a < AxleIndex };
		}
		FMemory::Memcpy(Swing, Before, sizeof(Before));
		FMemory::Memcpy(After, Before, sizeof(Before));
		Swing[AxleIndex] = { ELegGoal::Swing, High, true };
		After[AxleIndex] = { ELegGoal::Support, StepHeight, true };
		if (AxleIndex == 0 && bStartsLifted[0])
		{
			Before[0] = Swing[0];
		}

		// While a corner axle is up the robot stands on the centre wheels and
		// the other corner, so the centre wheels go past the centre of mass
		// towards that corner.
		float Preferred = CenterOfMassX;
		if (Axle == ERammsCurbAxle::Front)
		{
			Preferred += Tuning.StabilityMargin;
		}
		else if (Axle == ERammsCurbAxle::Rear)
		{
			Preferred -= Tuning.StabilityMargin;
		}

		// What the terrain asks of each leg over each set of goals: the centre
		// wheels taken anywhere between the offsets PlanLift may pick. Where
		// no pose serves the axle landing where the gait means it to, it lands
		// a little further on: a robot standing on a slope may not reach the
		// lower surface with the landed wheels just past the edge while its
		// belly is still over the high side behind.
		const bool	  bCentreLift = Axle == ERammsCurbAxle::Center;
		const float	  SpanX = bCentreLift ? Preferred : 0.5f * (Preferred + CenterOfMassX);
		const float	  Spread = bCentreLift ? 10.5f : 0.5f * FMath::Abs(Preferred - CenterOfMassX) + 0.5f;
		TArray<float> SpanLegX;
		SpanLegX.Init(SpanX, Legs.Num());
		const float	  SFromA = SFromNext;
		FGoalSpan	  BeforeSpan, SwingSpan, AfterSpan;
		float		  LiftHeight = 0.0f, DriveHeight = 0.0f;
		float		  LiftShift = 0.0f, DriveShift = 0.0f;
		float		  LiftMargin = 0.0f, DriveMargin = 0.0f;
		TArray<float> LiftLegX, DriveLegX;
		bool		  bOnePose = false, bPlanned = false, bCorridor = false;
		FCorridorPath CorridorPath;
		FString		  FirstReason, CorridorReason, LaterReason;
		float		  Extra = 0.0f;

		// Plan the axle's crossing with it landing Extra further on than the
		// gait means it to, the goals after the landing holding until the next
		// axle lifts: at one chassis height (or the legacy lift-then-drive
		// pair), or (bByCorridor) the chassis following a path through its
		// corridor.
		auto PlanLanding = [&](bool bByCorridor, FString& OutWhy) {
			const float SLand = SAdv[AxleIndex] + Extra;
			const float SUntil = FMath::Max(SLand, AxleIndex < 2 ? SBrake[AxleIndex + 1] : SSettle);
			SpanGoals(Before, SpanLegX, Spread, SFromA, SBrake[AxleIndex], SLand, BeforeSpan);
			SpanGoals(Swing, SpanLegX, Spread, SFromA, SLand, SLand, SwingSpan);
			SpanGoals(After, SpanLegX, Spread, SLand, SUntil, SLand, AfterSpan);
			const float ChassisFloor = FMath::Max3(BeforeSpan.Floor, SwingSpan.Floor, AfterSpan.Floor);

			// One pose for the whole crossing when there is one. When there is
			// not, lift from a pose that still reaches the ground behind, with
			// the robot stopped, then move to one it can drive on two axles
			// from.
			const FGoalSet All[] = { { Before, &BeforeSpan }, { Swing, &SwingSpan }, { After, &AfterSpan } };
			const FGoalSet Off[] = { { Before, &BeforeSpan }, { Swing, &SwingSpan } };
			const FGoalSet On[] = { { Swing, &SwingSpan }, { After, &AfterSpan } };
			bCorridor = false;
			if (!bByCorridor)
			{
				bOnePose = PlanLift(Axle, All, ChassisFloor, Height, Preferred, Tuning.MinStabilityMargin, /*bStanding=*/false, LiftHeight,
					LiftLegX, LiftShift, LiftMargin, OutWhy);
				if (bOnePose)
				{
					DriveHeight = LiftHeight;
					DriveLegX = LiftLegX;
					DriveMargin = LiftMargin;
					return true;
				}
				// Lifted standing still, on the smaller margin; then driven on.
				FString Why;
				return PlanLift(Axle, Off, ChassisFloor, Height, Preferred, FMath::Min(Tuning.LiftOffMargin, Tuning.MinStabilityMargin),
						   /*bStanding=*/true, LiftHeight, LiftLegX, LiftShift, LiftMargin, Why)
					&& PlanLift(Axle, On, ChassisFloor, LiftHeight, Preferred, Tuning.MinStabilityMargin, /*bStanding=*/false, DriveHeight,
						DriveLegX, DriveShift, DriveMargin, Why);
			}
			// No one height over the terrain reference serves the whole of a
			// set's stretch: a path for the chassis inside the corridor of
			// heights every leg and the belly allow wherever the robot may be,
			// at least Tuning.MinCorridorCm wide everywhere, with the robot
			// moving on throughout.
			bOnePose = bCorridor = PlanLiftCorridor(Axle, All, Height, Preferred, Tuning.MinStabilityMargin, LiftHeight, LiftLegX,
				LiftShift, LiftMargin, CorridorPath, OutWhy);
			if (bCorridor)
			{
				DriveHeight = LiftHeight;
				DriveLegX = LiftLegX;
				DriveMargin = LiftMargin;
			}
			return bCorridor;
		};

		// How far (cm, chassis travel) the robot would still have to go to
		// end this axle's Advance -- its wheels in their swing pose, their
		// measured progress at the landing -- once the next axle's nearest
		// wheel, where this axle's plan holds it (a centre wheel at this
		// plan's fore/aft offset), is NextLiftRoomCm short of its braking
		// point. Positive: that braking cap would hold the robot short of the
		// landing for good. 0 or less: room enough.
		auto AdvanceShort = [&]() {
			const float SLand = SAdv[AxleIndex] + Extra;
			const float Target = AdvanceTo[AxleIndex] + Extra;
			const int32 NumLegs = Legs.Num();
			const int32 M = SwingSpan.SampleFloor.Num();
			const int32 K = M > 1 ? FMath::Clamp(FMath::FloorToInt((SLand - SwingSpan.SampleFrom) / (SwingSpan.SampleTo - SwingSpan.SampleFrom) * (M - 1)), 0, M - 1)
								  : 0;
			// The plan height where it lands: the corridor's path there, over
			// the terrain reference, or the height it drives on.
			const float Reference = SwingSpan.SampleReference.IsValidIndex(K) ? SwingSpan.SampleReference[K] : 0.0f;
			const float Land = bCorridor ? CorridorPath.At(SLand) - Reference : DriveHeight;
			float		SEnd = -TNumericLimits<float>::Max();
			for (int32 i = 0; i < NumLegs; ++i)
			{
				const FLegState& State = LegState[i];
				if (Legs[i].Axle != Axle || !State.bHasWorld)
				{
					continue;
				}
				float Dx = 0.0f;
				if (State.FiveBar)
				{
					Dx = DriveLegX.IsValidIndex(i) ? DriveLegX[i] - State.MeasuredX : 0.0f;
				}
				else if (Legs[i].Kind == ERammsCurbLegKind::FourBar)
				{
					// A 4-bar carries its wheel fore/aft with its height: in the
					// swing pose the plan holds it at by the landing, as low as
					// its leg reaches at least.
					float Offset = NAN;
					for (int32 k = K; k >= 0 && FMath::IsNaN(Offset); --k)
					{
						const int32 Idx = k * NumLegs + i;
						Offset = SwingSpan.SampleOffset.IsValidIndex(Idx) ? static_cast<float>(SwingSpan.SampleOffset[Idx].Y) : 0.0f;
					}
					const float Z = FMath::Clamp(GoalHeight(i, Swing[AxleIndex], Land, FMath::IsNaN(Offset) ? 0.0f : Offset),
						State.HeightRange.X + Tuning.LegRangeMargin, State.HeightRange.Y - Tuning.LegRangeMargin);
					Dx = FourBarX(i, Z, State.MeasuredX) - State.MeasuredX;
				}
				SEnd = FMath::Max(SEnd, Target - (State.Progress + Dx));
			}
			float SNext = TNumericLimits<float>::Max();
			for (int32 i = 0; i < NumLegs; ++i)
			{
				const FLegState& State = LegState[i];
				if (static_cast<int32>(Legs[i].Axle) != AxleIndex + 1 || !State.bHasWorld)
				{
					continue;
				}
				const float Brake = bClimb ? -Tuning.FaceMargin - Legs[i].WheelRadiusCm : -Tuning.EdgeMargin;
				const float Dx = State.FiveBar && DriveLegX.IsValidIndex(i) ? DriveLegX[i] - State.MeasuredX : 0.0f;
				SNext = FMath::Min(SNext, Brake - (State.Progress + Dx));
			}
			return SEnd == -TNumericLimits<float>::Max() || SNext == TNumericLimits<float>::Max() ? 0.0f
																								  : SEnd - (SNext - NextLiftRoomCm);
		};

		// The least of the centre wheels' fore/aft offsets in this plan.
		auto CentresAt = [&]() {
			float Least = TNumericLimits<float>::Max();
			for (int32 i = 0; i < Legs.Num(); ++i)
			{
				if (LegState[i].FiveBar && DriveLegX.IsValidIndex(i))
				{
					Least = FMath::Min(Least, DriveLegX[i]);
				}
			}
			return Least;
		};

		// The landing where the gait means it to, then further on, a step at
		// a time up to MaxExtraLandingCm: each at one chassis height, then with
		// the chassis following its corridor. Whichever plans first, and also
		// ends its Advance before the next axle reaches its braking point.
		const bool bCorridorAllowed = CVarRammsCurbCorridor.GetValueOnGameThread() != 0;
		for (int32 Landing = 0; Landing < NumExtraLandings && !bPlanned; ++Landing)
		{
			Extra = ExtraLandingStepCm * Landing;
			for (int32 ByCorridor = 0; ByCorridor < (bCorridorAllowed ? 2 : 1) && !bPlanned; ++ByCorridor)
			{
				FString Why;
				bPlanned = PlanLanding(ByCorridor == 1, Why);
				if (Landing == 0)
				{
					(ByCorridor == 0 ? FirstReason : CorridorReason) = Why;
				}
				const float Short = bPlanned && AxleIndex < 2 ? AdvanceShort() : 0.0f;
				if (Short <= 0.0f)
				{
					continue;
				}
				bPlanned = false;
				if (LaterReason.IsEmpty())
				{
					// The front axle's centre wheels stand forward of the centre
					// of mass while it is up; say what standing them as far aft
					// as the robot model's MinStabilityMargin lets them would
					// leave.
					const FGoalSet Held[] = { { Before, &BeforeSpan }, { Swing, &SwingSpan }, { After, &AfterSpan } };
					const float	   Need = AxleIndex == 0 ? RequiredCentreShift(Axle, Held, DriveHeight, Tuning.MinStabilityMargin, false) : NAN;
					const float	   Aft = FMath::IsNaN(Need) ? 0.0f : FMath::Max(0.0f, CentresAt() - (CenterOfMassX + Need));
					LaterReason = FString::Printf(TEXT("landing %s, the %s wheels would reach their braking point %.1f cm before the %s axle "
													   "has landed%s"),
						Extra > 0.0f ? *FString::Printf(TEXT("%.0f cm further on"), Extra) : TEXT("where it should"),
						AxleName(static_cast<ERammsCurbAxle>(AxleIndex + 1)), Short, AxleName(Axle),
						Aft > 0.0f ? *FString::Printf(TEXT(" (%.1f cm with them %.1f cm past the centre of mass, as far aft as a %.1f cm "
														   "margin lets them stand)"),
										 Short - Aft, Need, Tuning.MinStabilityMargin)
								   : TEXT(""));
				}
			}
		}
		if (!bPlanned)
		{
			// Why it cannot land where the gait means it to, and (the first
			// landing that planned but left no room) why not later.
			OutReason = CorridorReason.IsEmpty() ? FirstReason : FString::Printf(TEXT("%s; and %s"), *FirstReason, *CorridorReason);
			if (!LaterReason.IsEmpty())
			{
				OutReason += FString::Printf(TEXT("; nor does a later landing help: %s"), *LaterReason);
			}
			return false;
		}
		NotePlannedMargin(LiftMargin);
		if (!bOnePose)
		{
			NotePlannedMargin(DriveMargin);
		}
		SFromNext = SAdv[AxleIndex] + Extra;
		Height = DriveHeight;

		FStep S;
		S.Axle = Axle;
		S.BaseHeight = LiftHeight;
		S.LegX = LiftLegX;
		S.bFollowCorridor = bCorridor;
		if (bCorridor)
		{
			S.Corridor = CorridorPath;
		}

		S.Phase = ERammsCurbPhase::Prepare;
		FMemory::Memcpy(S.Axles, Before, sizeof(Before));
		S.SpeedFraction = Tuning.OverlapSpeedFraction;
		S.Span = BeforeSpan;
		Steps.Add(S);

		// Lifting off on a reduced margin is done standing still.
		S.Phase = ERammsCurbPhase::Lift;
		FMemory::Memcpy(S.Axles, Swing, sizeof(Swing));
		S.SpeedFraction = bOnePose ? Tuning.OverlapSpeedFraction : 0.0f;
		S.Span = SwingSpan;
		Steps.Add(S);

		if (!bOnePose)
		{
			S.Phase = ERammsCurbPhase::Shift;
			S.BaseHeight = DriveHeight;
			S.LegX = DriveLegX;
			Steps.Add(S);
		}

		S.Phase = ERammsCurbPhase::Advance;
		S.AdvanceTo = AdvanceTo[AxleIndex] + Extra;
		S.SpeedFraction = 1.0f;
		Steps.Add(S);

		S.Phase = ERammsCurbPhase::Plant;
		FMemory::Memcpy(S.Axles, After, sizeof(After));
		S.SpeedFraction = Tuning.OverlapSpeedFraction;
		S.Span = AfterSpan;
		Steps.Add(S);
	}

	// Every wheel across: back to the starting ride height over the new ground,
	// all wheels down, then the starting stance.
	FStep Settle;
	Settle.Phase = ERammsCurbPhase::Settle;
	for (int32 a = 0; a < 3; ++a)
	{
		Settle.Axles[a] = { ELegGoal::Support, StepHeight, true };
	}
	Settle.LegX = InitialLegX;
	// Settle while driving clear of the edge, so the robot is not left with a
	// wheel on its lip.
	Settle.Axle = ERammsCurbAxle::Rear;
	Settle.AdvanceTo = SettleTo;
	Settle.SpeedFraction = Tuning.OverlapSpeedFraction;
	SpanGoals(Settle.Axles, InitialLegX, 0.5f, SFromNext, SSettle, SSettle, Settle.Span);
	if (!AllDown(StepHeight, true, InitialBaseHeight + StepHeight, InitialLegX, Settle.Span, Settle.BaseHeight))
	{
		OutReason = TEXT("no level stance with every wheel down is reachable on the far side");
		return false;
	}
	Steps.Add(Settle);

	const float Cruise = Tuning.DriveSpeed;
	PlannedMinSpeed = Cruise;
	for (const FStep& S : Steps)
	{
		PlannedMinSpeed = FMath::Min(PlannedMinSpeed, Cruise * S.SpeedFraction);
	}

	// The level-in: the approach ends, and the first Prepare brings the base
	// level from the stance the robot drove up in, where that is predicted to
	// be done level_in_margin_cm before any wheel is kLevelBeforeEdgeCm from its
	// edge, at the speed it may come in at. That Prepare still ends no sooner
	// than it used to begin.
	PlannedLevelInSeconds = Steps.Num() > 1 ? StepSeconds(1, /*bPlanned=*/true) : 0.0f;
	const float LevelTo = -rammp::curb::level_in_start_cm(PlannedLevelInSeconds, VPlan, ApproachDeg);
	// The commit point: where the gait's legs first move for the
	// edge, the approach's end before the level-in moves it. The level-in
	// readies nothing for the edge, so the far side need only be seen by
	// here; while it is not, the approach does not end (StepComplete).
	CommitTo = Steps[0].ApproachTo;
	if (Steps.Num() > 1 && LevelTo < Steps[0].ApproachTo)
	{
		Steps[1].GateTo = FMath::Max(Steps[1].GateTo, Steps[0].ApproachTo);
		Steps[0].ApproachTo = LevelTo;
	}

	for (const FStep& S : Steps)
	{
		FString Line = FString::Printf(TEXT("%-8s"), PhaseName(S.Phase));
		if (PhaseNamesAxle(S.Phase))
		{
			Line += FString::Printf(TEXT(" %-6s"), AxleName(S.Axle));
		}
		Line += FString::Printf(TEXT(" chassis %.1f cm, centre wheels"), S.BaseHeight);
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			if (Legs[i].Kind == ERammsCurbLegKind::FiveBar && S.LegX.IsValidIndex(i))
			{
				Line += FString::Printf(TEXT(" %+.1f"), S.LegX[i]);
			}
		}
		Line += TEXT(" cm");
		if (S.Phase == ERammsCurbPhase::Advance || S.Phase == ERammsCurbPhase::Settle)
		{
			Line += FString::Printf(TEXT(", until %.1f cm past the edge"), S.AdvanceTo);
		}
		if (S.Phase == ERammsCurbPhase::Approach)
		{
			Line += FString::Printf(TEXT(", until the front wheels are %.1f cm from the edge, then levelling in (%.2f s)"), -S.ApproachTo,
				PlannedLevelInSeconds);
		}
		if (S.GateTo > -TNumericLimits<float>::Max())
		{
			Line += FString::Printf(TEXT(", not ending before the %s wheels are %.1f cm from the edge"), AxleName(S.Axle), -S.GateTo);
		}
		if (S.bFollowCorridor)
		{
			Line += TEXT(", the chassis following its corridor");
		}
		// What the terrain does to the legs, where it does anything.
		double Lo = 0.0, Hi = 0.0;
		for (const FVector2D& O : S.Span.Offset)
		{
			Lo = FMath::Min(Lo, O.X);
			Hi = FMath::Max(Hi, O.Y);
		}
		if (Hi - Lo > 0.05)
		{
			Line += FString::Printf(TEXT(", terrain %+.1f..%+.1f cm"), Lo, Hi);
		}
		PlanLines.Add(Line);
	}
	OutReason = FString::Printf(TEXT("%s a %.1f cm step %.1f cm ahead: %d steps, chassis %.1f..%.1f cm"),
		bClimb ? TEXT("climb") : TEXT("descend"), FMath::Abs(StepHeight), Profile.EdgeDistanceCm, Steps.Num(),
		InitialBaseHeight, Height);
	return true;
}

bool URammsCurbNegotiationController::CheckFeasibility(FRammsCurbProfile Profile, FString& OutReason)
{
	// Refused, too, while a stopped crossing is still being braked to rest:
	// planning resolves the legs afresh and clears the crossing's state, which
	// would take the halt under way with it (its executor no longer ticked, its
	// load caps and braking limits gone, its fault phase read as idle), and it
	// plans on the game thread while the wheels are still turning.
	if (const URammsRobotBaseComponent* StopBase = EnsureBase(); StopBase && StopBase->IsStopActive())
	{
		OutReason = StopBase->IsPowerLost() ? TEXT("the robot has no power") : TEXT("the robot's emergency stop is set");
		return false;
	}
	if (IsNegotiating() || bStopping)
	{
		OutReason = IsNegotiating() ? TEXT("a manoeuvre is already running")
									: TEXT("braking to rest after the last crossing: try again once stopped");
		return false;
	}
	const bool bFeasible = Tuning.Gait == ERammsCurbGait::PerWheel ? PlanPerWheel(Profile, OutReason)
																   : !StickBarsPerAxle(OutReason) && BuildPlan(Profile, OutReason);
	if (!bFeasible)
	{
		Status = OutReason;
	}
	return bFeasible;
}

// --- running -------------------------------------------------------------------

void URammsCurbNegotiationController::HandLegsBackFor(FName NextModeId)
{
	URammsLevelAssistComponent* const LevelAssist = LevelAssistOf(*this);
	if (!LevelAssist)
	{
		return;
	}
	// Against the stance the selector is about to ramp the legs to. A mode with no stance of its own leaves them as
	// they are: an empty stance says so (a null one would say "nothing was begun", which is a refusal's).
	FRammsDriveStance	   Stance;
	const IRammsDriveMode* Next = FindDriveMode(NextModeId);
	if (!Next || !Next->GetRequiredStance(Stance))
	{
		Stance = FRammsDriveStance();
	}
	LevelAssist->ResumeFrom(this, &Stance);
}

void URammsCurbNegotiationController::HandBackTo(FName NextModeId)
{
	// (A hand-back already made for this switch -- Finish makes it early, to read the stance change's time after it
	// -- is not made twice: the level assist takes the legs back from whoever has them, once.)
	HandLegsBackFor(NextModeId);
	SetActiveModeThroughSelector(NextModeId);
}

void URammsCurbNegotiationController::SetActiveModeThroughSelector(FName ModeId)
{
	AActor* Owner = GetOwner();
	if (!Owner)
	{
		return;
	}
	if (URammsDriveModeSelector* Selector = Owner->FindComponentByClass<URammsDriveModeSelector>())
	{
		if (Selector->GetActiveModeId() != ModeId)
		{
			Selector->SetActiveMode(ModeId);
		}
		return;
	}
	// No selector: switch the modes directly, the way it would -- standing the
	// others down first, then the one asked for -- and hand it the robot's
	// speed, as the selector would, so that a robot rolling on at Done keeps
	// rolling. (No stance ramp here: that is the selector's.)
	IRammsDriveMode* Incoming = nullptr;
	for (UActorComponent* Component : Owner->GetComponents())
	{
		if (IRammsDriveMode* Mode = Cast<IRammsDriveMode>(Component))
		{
			if (Mode->GetDriveModeId() == ModeId)
			{
				Incoming = Mode;
			}
			else
			{
				Mode->SetDriveModeActive(false);
			}
		}
	}
	if (Incoming)
	{
		Incoming->SetDriveModeActive(true);
	}
	if (URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this))
	{
		Surface->RebuildControlSurface();
	}
	if (Incoming && Incoming != this && Telemetry && Telemetry->motion.is_full())
	{
		const FRammsDriveMotion Measured(Telemetry->motion.get_speed(), 0.0f, 0.0f);
		Incoming->SeedMotion(Incoming->GetCarriableMotion(Measured), 0.0f);
	}
}

FName URammsCurbNegotiationController::OtherActiveModeId() const
{
	const AActor* Owner = GetOwner();
	if (!Owner)
	{
		return NAME_None;
	}
	if (const URammsDriveModeSelector* Selector = Owner->FindComponentByClass<URammsDriveModeSelector>())
	{
		const FName Active = Selector->GetActiveModeId();
		return Active != GetDriveModeId() ? Active : NAME_None;
	}
	for (UActorComponent* Component : Owner->GetComponents())
	{
		const IRammsDriveMode* Mode = Cast<IRammsDriveMode>(Component);
		if (Mode && Mode != this && Mode->IsDriveModeActive())
		{
			return Mode->GetDriveModeId();
		}
	}
	return NAME_None;
}

FName URammsCurbNegotiationController::FallbackModeId() const
{
	const AActor* Owner = GetOwner();
	if (!Owner)
	{
		return NAME_None;
	}
	if (const URammsDriveModeSelector* Selector = Owner->FindComponentByClass<URammsDriveModeSelector>())
	{
		if (!Selector->InitialModeId.IsNone() && Selector->InitialModeId != GetDriveModeId())
		{
			return Selector->InitialModeId;
		}
		for (const FName Id : Selector->GetAvailableModeIds())
		{
			if (Id != GetDriveModeId())
			{
				return Id;
			}
		}
		return NAME_None;
	}
	for (UActorComponent* Component : Owner->GetComponents())
	{
		const IRammsDriveMode* Mode = Cast<IRammsDriveMode>(Component);
		if (Mode && Mode != this)
		{
			return Mode->GetDriveModeId();
		}
	}
	return NAME_None;
}

FRammsDriveMotion URammsCurbNegotiationController::GetCarriableMotion(const FRammsDriveMotion& Motion) const
{
	return RammsDrive::DifferentialCarriable(Motion, /*MaxYawDegS=*/0.0);
}

bool URammsCurbNegotiationController::MovingSidewaysIntoCrossing(FString& OutWhy) const
{
	const AActor*				   Owner = GetOwner();
	const URammsDriveModeSelector* Selector = Owner ? Owner->FindComponentByClass<URammsDriveModeSelector>() : nullptr;
	if (!Selector)
	{
		return false;
	}
	// As the selector would judge a switch to this mode: only a motion the
	// active mode drives and this one cannot carry. A slide the active mode
	// cannot carry either (the differential's, on a cross slope) is not
	// sideways driving, and its main wheels are already down.
	const FRammsDriveMotion Measured = Selector->GetMeasuredMotion();
	if (RammsDrive::IsAtRest(Measured))
	{
		return false;
	}
	const FName			   ActiveId = Selector->GetActiveModeId();
	const IRammsDriveMode* Active = nullptr;
	for (UActorComponent* Component : Owner->GetComponents())
	{
		const IRammsDriveMode* Mode = Cast<IRammsDriveMode>(Component);
		if (Mode && Mode != this && Mode->GetDriveModeId() == ActiveId)
		{
			Active = Mode;
			break;
		}
	}
	if (!Active)
	{
		return false;
	}
	RammsDrive::FHandOverLimits Limits;
	Limits.MaxSidewaysCmS = Selector->HandOverMaxSidewaysSpeed;
	if (!RammsDrive::NeedsHandOverBetween(Measured, Active->GetCarriableMotion(Measured), GetCarriableMotion(Measured), Limits))
	{
		return false;
	}
	OutWhy = FString::Printf(TEXT("moving sideways %.1f cm/s in %s, over the %.1f cm/s a hand-over allows (HandOverMaxSidewaysSpeed): a crossing "
								  "drives on the main wheels, which cannot move sideways; stop the sideways motion first"),
		FMath::Abs(Measured.RightCmPerSecond), *ActiveId.ToString(), Limits.MaxSidewaysCmS);
	return true;
}

bool URammsCurbNegotiationController::BeginNegotiation(FRammsCurbProfile Profile, FString& OutReason)
{
	// Refused, too, while a stopped crossing is still being braked to rest: a
	// start that was then refused further on would already have ended the
	// halted executor and cleared the state its braking runs on.
	if (const URammsRobotBaseComponent* StopBase = EnsureBase(); StopBase && StopBase->IsStopActive())
	{
		OutReason = StopBase->IsPowerLost() ? TEXT("the robot has no power") : TEXT("the robot's emergency stop is set");
		return false;
	}
	if (IsNegotiating() || bStopping)
	{
		OutReason = IsNegotiating() ? TEXT("a manoeuvre is already running")
									: TEXT("braking to rest after the last crossing: try again once stopped");
		return false;
	}
	{
		FString Sideways;
		if (MovingSidewaysIntoCrossing(Sideways))
		{
			OutReason = Sideways;
			UE_LOG(LogRammsCurb, Warning, TEXT("[Curb] '%s' will not attempt it: %s"), *GetNameSafe(GetOwner()), *OutReason);
			Status = OutReason;
			return false;
		}
	}
	if (Tuning.Gait == ERammsCurbGait::PerWheel)
	{
		return BeginPerWheel(Profile, OutReason);
	}
	if (StickBarsPerAxle(OutReason))
	{
		UE_LOG(LogRammsCurb, Warning, TEXT("[Curb] '%s' will not attempt it: %s"), *GetNameSafe(GetOwner()), *OutReason);
		Status = OutReason;
		return false;
	}
	// The level assist's offsets into the legs' commands before the plan reads one (the refusals above read none of
	// them, and one of them is for a crossing already running, which must not hand its legs back).
	URammsLevelAssistComponent* const LevelAssist = LevelAssistOf(*this);
	if (LevelAssist)
	{
		LevelAssist->YieldTo(this);
	}
	if (!BuildPlan(Profile, OutReason))
	{
		UE_LOG(LogRammsCurb, Warning, TEXT("[Curb] '%s' will not attempt it: %s"), *GetNameSafe(GetOwner()), *OutReason);
		Status = OutReason;
		if (LevelAssist)
		{
			LevelAssist->ResumeFrom(this, nullptr); // nothing was begun: the legs back as they were
		}
		return false;
	}
	StartPerAxleCrossing(Profile);
	return true;
}

void URammsCurbNegotiationController::StartPerAxleCrossing(const FRammsCurbProfile& Profile)
{
	bPerWheelCrossing = false;
	bAwaitingPlan = false;
	bReplanning = false;
	EndExecutor();
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': crossing per axle"), *GetNameSafe(GetOwner()));
	for (const FString& Line : PlanLines)
	{
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb]   %s"), *Line);
	}
	// The per-axle gait plans a level chassis and no timing.
	StartCrossingCommon(Profile, PlannedMinSpeed, 0.0f, 0.0f);
	EnterStep(0);
	if (bFarDepthPending)
	{
		const FString Line = FString::Printf(TEXT("t=%5.2fs far side not yet confirmed: %s"), Elapsed, *FarDepthWhy);
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	}
}

void URammsCurbNegotiationController::StartCrossingCommon(const FRammsCurbProfile& Profile, float PlannedMinSpeedCmS,
	float PlannedTiltDeg, float PlannedSeconds)
{
	// The leg and wheel rates start at rest, and from the first measurement
	// the gait's own ticks take: this one (the plan's) was made off the
	// physics clock those ticks keep.
	for (FLegState& State : LegState)
	{
		State.bHasLastWheel = false;
		State.LagRate = FVector2D::ZeroVector;
	}
	if (Drive)
	{
		Drive->feeds.assign(Legs.Num(), rammp::curb::WheelFeed());
		Drive->has_last_chassis = false;
		Drive->stall.reset();
		Drive->commit_rest.reset();
		Drive->stick.reset();
	}
	StickPausedSeconds = 0.0;
	PausedStillSeconds = 0.0;
	StickWhy.Reset();
	CancelledWhy.Reset();
	bHandBackWaiting = false;
	bRetryPending = false;
	bRetryable = false;
	bTerrainGiven = false;

	// The per-wheel gait's speed trim starts at 0. (A seed from the drive mode's
	// wheel speed commands found none on drive modes that command wheel torque,
	// and the chassis' own speed is what the trim's follower starts from below.)
	SpeedTrim = 0.0;
	MaxAbsSpeedTrim = 0.0;
	MaxAbsCrossTrackCm = 0.0;
	bRestHold = false;
	// A crossing before this one stopped: nothing of it runs on.
	bStopping = false;
	StopElapsed = 0.0;
	// (Nor the rider's seat it put back: this crossing has the seat now.)
	bRiderSeatRestored = false;
	LookMismatches = 0;
	LookFailures = 0;
	LookDoubtSeconds = 0.0;
	LastLookSeconds = -1.0;
	UnmeasuredSeconds = 0.0f;
	MeasureWatch->reset();
	LookMismatchCm = 0.0;
	PendingRefitCm = FVector2D::ZeroVector;
	bPendingHeading = false;
	CrossTrackCm = 0.0;
	CrossTrackSteerRad = 0.0;
	CrossTrackOrigin = ChassisOriginXY;
	LateralTrim = 0.0;
	LateralCmd = 0.0;
	bLateralDriven = false;
	WheelsFollowingLegs = -1;
	bSlopedDrive = false;

	// Take over the wheels from whatever mode has them, and remember it -- only
	// when it is another mode: a retry after an abort or a fault starts with
	// this one still selected, and must still hand back to the one before.
	const FName Other = OtherActiveModeId();
	if (!Other.IsNone())
	{
		PreviousModeId = Other;
		// The stick's X as that mode has it, while it still offers its drive
		// controls (StickSideAxis): what the rider holds drives the same control
		// in the crossing, and again in the mode handed back to.
		StickSideAxis = NAME_None;
		if (const URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this))
		{
			const FRammsControlSurface Offered = Surface->DescribeControlSurface();
			if (const FRammsControlAxis* Forward = Offered.Find(RammsControlIds::Drive::Forward()))
			{
				StickSideAxis = Forward->PairedAxis;
			}
		}
	}
	// A hand-over hold still running from the crossing before lets go first:
	// this crossing takes the wheels (and the brakes the hold set itself).
	EndHandOverHold(TEXT("a crossing takes the wheels"));
	SetActiveModeThroughSelector(GetDriveModeId());
	bDriveModeActive = true;
	bHandBackPending = bSelectedByHand = false;

	ActiveProfile = Profile;
	LastSimTime = -1.0;
	// The drive stance's own tilt over the ground it stands on, for the stance
	// ramp at the hand-back (GetStanceChangeMinSeconds).
	bStanceAttitudeKnown = ActiveTerrain.bValid;
	StanceAttitudeOverGround = bStanceAttitudeKnown ? FVector2D(MeasuredPitchDeg, MeasuredRollDeg) - GroundAttitudeDeg(ActiveTerrain.Near) : FVector2D::ZeroVector;
	FilteredPitchRad = FMath::DegreesToRadians(MeasuredPitchDeg);
	SeatPitchRad = FilteredPitchRad;
	FilteredRollRad = FMath::DegreesToRadians(MeasuredRollDeg);
	BaseHeightCmd = InitialBaseHeight;
	CorridorShiftCmd = 0.0f;
	// The level base starts afresh: no trim, no bias, not yet levelled in.
	if (Level)
	{
		Level->reset();
	}
	// From the speed the robot has, not from a standstill: a crossing asked for
	// on the move carries on at it, and the ramp takes it from there.
	DriveSpeed = MeasuredWheelSpeed();
	Elapsed = 0.0;
	StepElapsed = 0.0;
	LiveMarginCm = 0.0f;
	HoldSeconds = 0.0;
	RunawaySeconds = 0.0;
	RunawayCommand = DriveSpeed;
	TurnedAtSeconds = 0.0;
	TurnRefused.Reset();
	bBackedOut = false;
	// The command as the chassis follows it starts at the chassis' signed speed:
	// a robot rolling back (DriveSpeed is never below 0) is coming out of that,
	// and a follower started at the command would read its whole recovery as a
	// shortfall for the trim to make up -- which then drives it on forward.
	TrimFollowA = TrimFollowB = Telemetry && Telemetry->motion.is_full() ? static_cast<double>(Telemetry->motion.get_speed()) : static_cast<double>(DriveSpeed);
	CountedHolds = 0;
	CountedPlannedStops = 0;
	StepLog.Reset();
	if (Telemetry)
	{
		Telemetry->stats.begin(PlannedMinSpeedCmS, PlannedTiltDeg, PlannedSeconds,
			bPlannedMargin ? std::optional<float>(PlannedMinMargin) : std::optional<float>(), (bPerWheelCrossing ? CrossingTuning() : Tuning).DriveSpeed * rammp::curb::kCruiseFloorFraction);
		FVector2D Centre, Forward;
		if (LocateChassis(Centre, Forward))
		{
			Telemetry->start_position = RammsCurb::ToLib(Centre);
			Telemetry->start_forward = RammsCurb::ToLib(Forward);
		}
	}
	// The plan's own detection looked from here: the approach looks again
	// from kRedetectEveryCm on.
	{
		FVector2D Centre, Forward;
		bHasLastLook = LocateChassis(Centre, Forward);
		LastLookCentre = Centre;
		LastLookFailure.Reset();
	}
}

bool URammsCurbNegotiationController::NegotiateStepAhead(FString& OutReason)
{
	// Refused before looking, and without touching Status: mid-crossing the
	// before-start detection fails (the robot is across the step), and its
	// reason would replace the running crossing's status -- which the per-axle
	// gait builds its fault text from -- or a fault's own reason while the
	// robot brakes to rest.
	if (const URammsRobotBaseComponent* StopBase = EnsureBase(); StopBase && StopBase->IsStopActive())
	{
		OutReason = StopBase->IsPowerLost() ? TEXT("the robot has no power") : TEXT("the robot's emergency stop is set");
		return false;
	}
	if (IsNegotiating() || bStopping)
	{
		OutReason = IsNegotiating() ? TEXT("a manoeuvre is already running")
									: TEXT("braking to rest after the last crossing: try again once stopped");
		return false;
	}
	FRammsCurbProfile Profile;
	if (!DetectStepAhead(Profile, OutReason))
	{
		Status = OutReason;
		UE_LOG(LogRammsCurb, Warning, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *OutReason);
		return false;
	}
	return BeginNegotiation(Profile, OutReason);
}

bool URammsCurbNegotiationController::BeginNegotiationOnTerrain(FRammsCurbTerrain Terrain, FString& OutReason)
{
#if UE_BUILD_SHIPPING
	OutReason = TEXT("BeginNegotiationOnTerrain is for development and testing only");
	return false;
#else
	if (!Terrain.bValid)
	{
		OutReason = TEXT("the terrain given is not valid");
		Status = OutReason;
		return false;
	}
	// Refused before measuring: measuring resolves the legs afresh, which would
	// reset the crossing under way (its legs' state, its load caps, its report)
	// -- or the halt of one still being braked to rest.
	if (const URammsRobotBaseComponent* StopBase = EnsureBase(); StopBase && StopBase->IsStopActive())
	{
		OutReason = StopBase->IsPowerLost() ? TEXT("the robot has no power") : TEXT("the robot's emergency stop is set");
		return false;
	}
	if (IsNegotiating() || bStopping)
	{
		OutReason = IsNegotiating() ? TEXT("a manoeuvre is already running")
									: TEXT("braking to rest after the last crossing: try again once stopped");
		return false;
	}
	// The profile a detection of this terrain would give, from where the robot
	// stands (its legacy fields; the crossing runs on the terrain itself).
	FRammsCurbProfile Profile;
	Profile.Terrain = Terrain;
	Profile.StepHeightCm = Terrain.StepHeightCm;
	Profile.ApproachAngleDeg = Terrain.ApproachAngleDeg;
	FString	  Unused;
	FVector2D Centre, Forward;
	if (ResolveLegs(Unused) && Measure(Unused) && LocateChassis(Centre, Forward))
	{
		std::vector<rammp::curb::TerrainWheel> Wheels;
		GatherTerrainWheels(Wheels);
		rammp::curb::fill_legacy_profile(RammsCurb::ToLib(Terrain), Wheels, RammsCurb::ToLib(Centre), RammsCurb::ToLib(Forward), RammsCurb::LibOut(Profile));
	}
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': beginning on a terrain given rather than detected (development: fault injection)"),
		*GetNameSafe(GetOwner()));
	const bool bBegun = BeginNegotiation(Profile, OutReason);
	if (bBegun)
	{
		bTerrainGiven = true; // a refusal (one already running) leaves the running crossing's as it is
	}
	return bBegun;
#endif
}

void URammsCurbNegotiationController::Abort()
{
	CancelRetry(TEXT("stopped"));
	if (IsNegotiating())
	{
		Finish(ERammsCurbPhase::Aborted, TEXT("aborted"));
	}
	else if (bStopping)
	{
		// Asked again while a per-wheel crossing is being braked to rest (after a
		// fault or an abort): every wheel braked at once, as the per-axle gait
		// does.
		EndStopping(TEXT("Abort called while braking to rest: every wheel braked at once"), EStopEnd::Asked);
	}
}

bool URammsCurbNegotiationController::StepStick(float DeltaTime, double& OutScale, double& OutTurn, bool& bOutPaused)
{
	OutScale = 1.0;
	OutTurn = 0.0;
	bOutPaused = false;
	if (!CancelledWhy.IsEmpty() && !Stick.bRequired)
	{
		// (No longer driven by the stick, there is none to wait for: it does not go on over the curb instead.)
		CancelByRider(CancelledWhy);
		return false;
	}
	if (!Stick.bRequired || !bPerWheelCrossing || !Drive)
	{
		return true;
	}
	rammp::curb::StickGate& Gate = Drive->stick;
	// Where the crossing is: no leg yet moved for the curb (its plan still
	// coming, or rolling up in the drive stance); levelled in, or levelling,
	// with no wheel yet begun to cross; or crossing, to the end of Settle --
	// and in that, whether nothing left needs the robot to travel (the rear
	// wheels can touch down on the far surface), or it is finishing in place;
	// and whether it may turn.
	const bool				bRunning = !bAwaitingPlan && Executor && Executor->is_running();
	const bool				bCanSteer = CanSteer();
	const bool				bAtRest =
		Way() * DriveSpeed <= 0.0 && Telemetry && Telemetry->motion.is_full() && FMath::Abs(Telemetry->motion.get_speed()) < rammp::curb::kStopSpeedCmS;
	// (On its way back out, the stick is read the other way round.)
	Gate.step(RammsCurb::ToLib(Stick), Way() * StickInput.X, StickInput.Y, StickInput.Z, DeltaTime, bCanSteer, bAtRest);
	rammp::curb::StickStage Stage;
	Stage.legs_moved = bRunning && Executor->has_level_in_begun();
	Stage.crossing = bRunning && (Executor->has_crossing_begun() || Executor->get_phase() == rammp::curb::ExecPhase::SETTLE);
	Stage.levelled = Level && Level->levelled;
	Stage.at_rest = bAtRest;
	Stage.rear_can_land = bRunning && Executor->can_finish_in_place();
	Stage.finishing_in_place = bRunning && Executor->is_finishing_in_place();
	Stage.can_steer = bCanSteer;
	Stage.going_back = IsBackingOut();
	Stage.can_turn_about = bRunning && !bReplanning && Executor->can_turn_about();
	if (!CancelledWhy.IsEmpty())
	{
		// Cancelled with the stick held back (below): held here until it is let go.
		if (!rammp::curb::hand_back_waits(Gate, /*going_back=*/true, StickInput.X, RammsControlInput::CentreBand))
		{
			CancelByRider(CancelledWhy);
			return false;
		}
		bOutPaused = true;
		StickPausedSeconds += DeltaTime;
		return true;
	}
	const rammp::curb::StickDecision Decision = rammp::curb::decide_stick(RammsCurb::ToLib(Stick), Gate, Stage);
	OutTurn = Decision.turn;
	switch (Decision.action)
	{
		case rammp::curb::StickAction::GO:
			OutScale = Decision.scale;
			// (Held part way, it takes that much longer: the timeouts leave that out as they do a pause.)
			StickPausedSeconds += DeltaTime * (1.0 - FMath::Clamp(Decision.scale, 0.0, 1.0));
			StickWhy.Reset();
			TurnRefused.Reset();
			return true;
		case rammp::curb::StickAction::CANCEL:
			if (Stage.legs_moved)
			{
				// (Only the stick held back cancels it by now: the drive mode handed back to would reverse the robot
				// at its own speed at once, its legs still on their way to that mode's stance.)
				CancelledWhy = RammsCurb::FromLib(Decision.why);
				StickWhy = TEXT("Cancelled -- release the stick to drive");
				const FString Line = FString::Printf(TEXT("t=%5.2fs cancelled (%s): handed back once the stick is let go"), Elapsed, *CancelledWhy);
				StepLog.Add(Line);
				UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
				bOutPaused = true;
				StickPausedSeconds += DeltaTime;
				return true;
			}
			CancelByRider(RammsCurb::FromLib(Decision.why));
			return false;
		case rammp::curb::StickAction::FINISH_IN_PLACE:
			// Out of forward (for Stick.FinishInPlaceConfirmSeconds) once nothing
			// left needs the robot to travel: braked to rest, the rest of the
			// crossing made where it stands, and handed back at Done as any finish
			// is -- the drive mode then takes the stick as it is held (never pulled
			// back: hand_back_waits). Not a pause: the robot is not waiting on the
			// rider, so this time counts towards the crossing's timeout. (Asked of
			// the executor once: from then on it is finishing in place.)
			if (bRunning
				&& (Executor->is_finishing_in_place()
					|| Executor->finish_in_place(RammsCurb::ToLib(FString::Printf(TEXT("the rider's stick %s"), *RammsCurb::FromLib(rammp::curb::stick_intent_name(Gate.get_intent())))))))
			{
				OutScale = 0.0;
				if (StickWhy != RammsCurb::FromLib(Decision.why))
				{
					StickWhy = RammsCurb::FromLib(Decision.why);
				}
				return true;
			}
			// Refused by the executor (never, from a stage it gave): a plain pause.
			bOutPaused = true;
			StickPausedSeconds += DeltaTime;
			StickWhy = TEXT("Paused: push the stick forward to go on");
			return true;
		case rammp::curb::StickAction::TURN_ABOUT:
			// (Paused for this tick still: the way it then goes begins at rest.)
			bOutPaused = true;
			StickPausedSeconds += DeltaTime;
			if (TurnRefused.IsEmpty() && !TurnAbout(RammsCurb::FromLib(Decision.why)))
			{
				StickWhy = TurnRefused;
			}
			return true;
		default:
			break;
	}
	bOutPaused = true;
	StickPausedSeconds += DeltaTime;
	// (Refused the way back, it says why for as long as the stick asks for it.)
	TurnRefused = Gate.get_intent() == rammp::curb::StickIntent::BACK ? TurnRefused : FString();
	StickWhy = TurnRefused.IsEmpty() ? RammsCurb::FromLib(Decision.why) : TurnRefused;
	return true;
}

bool URammsCurbNegotiationController::IsBackingOut() const
{
	return bPerWheelCrossing && Executor && Executor->is_running() && Executor->is_going_back();
}

double URammsCurbNegotiationController::Way() const
{
	return IsBackingOut() ? -1.0 : 1.0;
}

bool URammsCurbNegotiationController::TurnAbout(const FString& Why)
{
	FString Refused;
	if (!Executor->turn_about(RammsCurb::LibOut(Refused)))
	{
		TurnRefused = FString::Printf(TEXT("Paused: it cannot go %s from here (%s)"), IsBackingOut() ? TEXT("on") : TEXT("back"), *Refused);
		const FString Line = FString::Printf(TEXT("t=%5.2fs %s"), Elapsed, *TurnRefused);
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
		return false;
	}
	// The stick is read afresh, the other way round (Way); what is learnt and watched of the speed begins again from
	// rest; and the crossing has its time again from here.
	Drive->stick.reset();
	Drive->stall.reset();
	TrimFollowA = TrimFollowB = SpeedTrim = 0.0;
	RunawaySeconds = RunawayCommand = 0.0;
	DriveSpeed = 0.0f;
	TurnedAtSeconds = Elapsed - StickPausedSeconds;
	StickWhy = FString::Printf(TEXT("Paused: %s"), *Why);
	const FString Line = FString::Printf(TEXT("t=%5.2fs %s"), Elapsed, *Why);
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	return true;
}

bool URammsCurbNegotiationController::CanSteer() const
{
	return Stick.bRequired && bPerWheelCrossing && !bAwaitingPlan && Executor && Executor->is_running() && Executor->can_steer();
}

void URammsCurbNegotiationController::FollowSteering()
{
	Heading = FVector(RammsCurb::FromLib(Executor->get_heading()), 0.0);
	CrossTrackOrigin = RammsCurb::FromLib(Executor->get_line_origin());
	HeadingErrorRad = 0.0f;
}

void URammsCurbNegotiationController::ResetAssistStops()
{
	for (const TPimplPtr<RammsCurb::FAssistStop>* const Stop : { &AssistStop, &AssistStopBehind })
	{
		if (Stop->IsValid())
		{
			(*Stop)->Reset();
		}
	}
}

void URammsCurbNegotiationController::StepAssist(float DeltaTime)
{
	if (!AssistWatch.IsValid())
	{
		AssistWatch = MakePimpl<RammsCurb::FAssistWatch>();
	}
	if (!AssistStop.IsValid())
	{
		AssistStop = MakePimpl<RammsCurb::FAssistStop>();
	}
	if (!AssistStopBehind.IsValid())
	{
		AssistStopBehind = MakePimpl<RammsCurb::FAssistStop>(true);
	}
	const URammsRobotBaseComponent* const Base = EnsureBase();
	const FVector						  Rider = RammsCurb::RiderStick(URammsRobotControlSurfaceComponent::FindGoverningSurface(this));
	RammsCurb::FAssistStop::FTick		  Tick;
	Tick.Dt = DeltaTime;
	Tick.Clock = Base ? Base->GetSimulationTime() : -1.0;
	Tick.Frame = GetWorld() ? GetWorld()->GetDeltaSeconds() : 0.0;
	Tick.Forward = Rider.X;
	Tick.Turn = Rider.Y;
	Tick.Slide = Rider.Z;
	Tick.bWatchLooks = AssistWatch->Step(Assist, Stick, Tick.Forward, DeltaTime);
	// The stop short of a step that is not crossed: held, or let go at the rider's word. (Nothing of it, nor of the way the
	// robot goes, is asked while it stands and the rider does not drive it forward.)
	IRammsDriveMode* Mode = nullptr;
	const bool		 bAhead = AssistStop->WantsTicks(Tick), bBehind = AssistStopBehind->WantsTicks(Tick);
	if (Assist.bEnabled && (bAhead || bBehind))
	{
		Mode = RammsCurb::ActiveDriveMode(GetOwner(), this);
		Mode = Mode && AssistSlowPlace(Tick.At, Tick.Heading) ? Mode : nullptr;
	}
	const auto Brakes = [&](bool bGoingBack) {
		RammsCurb::FAssistBrakes	Out = RammsCurb::BrakesNow(GetOwner(), this, Mode, Tuning.Deceleration, 2.0 * rammp::curb::kDriveLagSeconds, DeltaTime, bGoingBack);
		rammp::curb::StepInWayInput In;
		double						Ground = 0.0;
		FString						NoMatter;
		if (WayInput(In, Ground, NoMatter))
		{
			RammsCurb::SetBrakesOfWheels(Out, In);
		}
		return Out;
	};
	const auto Log = [this]() {
		for (RammsCurb::FAssistStop* const Stop : { AssistStopBehind.Get(), AssistStop.Get() })
		{
			if (FString News; Stop->TakeNews(News))
			{
				UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': curb assist: %s"), *GetNameSafe(GetOwner()), *News);
			}
		}
	};
	// Where it backs first: what it is stopped for there, it is not turned into either.
	AssistStopBehind->StepBehind(
		Assist, Stick, Tick, bBehind ? Mode : nullptr, [&]() { return Brakes(true); }, [this](float RangeCm) { return StepInTheWay(RangeCm, nullptr, true); },
		[this](float RangeCm) { return WayOver(RangeCm, true); });
	Tick.Behind = AssistStopBehind.Get();
	const bool bLook = AssistStop->Step(Assist, Stick, Tick, bAhead ? Mode : nullptr);
	Log();
	if (AssistStop->IsDrivingOn())
	{
		// (Asked as slowly as Assist.OverrideSpeedCmS says instead, as the same requester: nothing to withdraw.)
		bAssistSlowing = false;
		AssistSlowLastTime = -1.0;
		if (AssistStop->WantsWayOver())
		{
			AssistStop->SetWayOver(WayOver(RammsCurb::FAssistStop::WayOverRangeCm));
		}
		return;
	}
	// Slowing for a step seen at the last look, between looks.
	StepAssistSlowDown();
	if (AssistStop->WantsLookBeside(Tick))
	{
		AssistStop->LookBeside(Assist, Tick, Brakes(false), Mode, [&](float ReachCm, double Turn, double Slide, bool bDropsOnly) { return StepBeside(Mode, ReachCm, Turn, Slide, nullptr, bDropsOnly); });
	}
	if (!bLook && !Tick.bWatchLooks)
	{
		return;
	}
	const float					  Reach = bLook ? AssistStop->BeginLook(Assist, Brakes(false)) : 0.0f;
	FString						  Why;
	RammsCurb::FCurbEdge		  Edge;
	const RammsCurb::EAssistFound Found = Tick.bWatchLooks ? LookToCross(Reach, Why, Edge) : RammsCurb::EAssistFound::NotAsked;
	if (!bLook)
	{
		return; // (nobody to be stopped: no other drive mode has the robot)
	}
	AssistStop->Found(Found, Why, AssistWatch->IsWaitingForLetGo(), Assist,
		[&]() { return StepInTheWay(Reach, Found == RammsCurb::EAssistFound::Clear ? &Edge : nullptr); });
	Log();
}

RammsCurb::EAssistFound URammsCurbNegotiationController::LookToCross(float StopReachCm, FString& Why, RammsCurb::FCurbEdge& Edge)
{
	// The rider drives forward with curb assist on: a step this controller crosses, within reach, is begun. One it
	// will not cross the robot is stopped short of (StepAssist: the status says why); none in range, nothing.
	FRammsCurbProfile Profile;
	if (!LookForStep(StopReachCm, Profile, Why))
	{
		EndAssistSlowDown();
		return bLookFoundNoStep ? RammsCurb::EAssistFound::NoneAcross : RammsCurb::EAssistFound::Refused;
	}
	Edge.At = FVector2D(Profile.Terrain.EdgePoint.X, Profile.Terrain.EdgePoint.Y);
	Edge.Across = Profile.Terrain.EdgeNormal;
	// A step ahead: faster than a crossing can be begun from, the robot is slowed for it from here, to be at
	// Assist.EntrySpeedCmS by the time it is within reach (StepAssistSlowDown, every tick until the next look).
	{
		FVector2D Here, Ahead;
		if (Assist.EntrySpeedCmS > 0.0f && AssistSlowPlace(Here, Ahead))
		{
			if (!bAssistSlowing)
			{
				AssistSlowLastTime = -1.0; // (its speed taken afresh from the next tick)
			}
			else
			{
				// The way driven is measured from here on: carried over so the speed is not lost at a look.
				AssistSlowLastAlong -= FVector2D::DotProduct(Here - AssistSlowFromXY, AssistSlowHeading);
			}
			bAssistSlowing = true;
			AssistSlowEdgeCm = Profile.EdgeDistanceCm;
			AssistSlowFromXY = Here;
			AssistSlowHeading = Ahead;
			StepAssistSlowDown();
		}
	}
	// Where a crossing stopped with nothing across, pushing forward again tries again: the robot may have rolled on
	// closer to the edge than a crossing would begin from, which it can still do.
	const bool bRetry = RetryHere();
	if (!bRetry && Profile.EdgeDistanceCm > Assist.TriggerDistanceCm)
	{
		return RammsCurb::EAssistFound::Clear;
	}
	// Within reach but still well over the entry speed (the step seen late, or a drive slower to slow than asked): not
	// begun yet, the slow-down going on -- begun now, its plan could not fit and the crossing would stop the robot hard.
	// Begun once it is down to a quarter over the entry speed, or at the least distance.
	if (!bRetry && bAssistSlowing && Assist.EntrySpeedCmS > 0.0f && AssistSlowSpeedCmS > 1.25f * Assist.EntrySpeedCmS
		&& Profile.EdgeDistanceCm > Assist.MinDistanceCm + 0.5f * (Assist.TriggerDistanceCm - Assist.MinDistanceCm))
	{
		UE_LOG(LogRammsCurb, Verbose, TEXT("[Curb] '%s': curb assist: %.0f cm/s, slowing for the step %.0f cm ahead before beginning it"),
			*GetNameSafe(GetOwner()), AssistSlowSpeedCmS, Profile.EdgeDistanceCm);
		return RammsCurb::EAssistFound::Clear;
	}
	if (!bRetry && Profile.EdgeDistanceCm < Assist.MinDistanceCm)
	{
		// The status says why (each look's distance differs as the robot drives on: the log has it at Verbose).
		Status = Why = FString::Printf(TEXT("the step ahead is %.0f cm away, closer than %.0f: back off to cross it"), Profile.EdgeDistanceCm,
			Assist.MinDistanceCm);
		UE_LOG(LogRammsCurb, Verbose, TEXT("[Curb] '%s': curb assist: %s"), *GetNameSafe(GetOwner()), *Status);
		return RammsCurb::EAssistFound::Refused;
	}
	if (!RammsCurb::HeldStraight(URammsRobotControlSurfaceComponent::FindGoverningSurface(this), Stick, Why))
	{
		return RammsCurb::EAssistFound::Refused;
	}
	if (const rammp::curb::StepInWay Nearer = bRetry ? rammp::curb::StepInWay() : StepInTheWay(Profile.EdgeDistanceCm + Profile.EdgeSkewCm, &Edge); Nearer.found)
	{
		Status = Why = FString::Printf(TEXT("%s is in the way of the step to cross"), *RammsCurb::StepWords(Nearer));
		return RammsCurb::EAssistFound::Refused;
	}
	if (!BeginNegotiation(Profile, Why))
	{
		Status = Why;
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': curb assist: not crossing the step ahead: %s"), *GetNameSafe(GetOwner()), *Why);
		AssistWatch->CrossingEnded(false);
		AssistStop->Refused(StepInTheWay(Tuning.DetectRange, nullptr), Why); // here: it would be refused again further on
		return RammsCurb::EAssistFound::Done;
	}
	bRetriedOnce = false; // the rider's own start, made: a fault in it is tried again once, as any
	EndAssistSlowDown();
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': curb assist began the crossing (edge %.0f cm ahead, %.0f cm/s)"), *GetNameSafe(GetOwner()),
		Profile.EdgeDistanceCm, AssistSlowSpeedCmS);
	return RammsCurb::EAssistFound::Done;
}

bool URammsCurbNegotiationController::AssistSlowPlace(FVector2D& OutXY, FVector2D& OutHeading) const
{
	const URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base || Legs.Num() == 0)
	{
		return false;
	}
	FVector2D All = FVector2D::ZeroVector, Fronts = FVector2D::ZeroVector, Rears = FVector2D::ZeroVector;
	int32	  NAll = 0, NFront = 0, NRear = 0;
	for (const FRammsCurbLeg& Leg : Legs)
	{
		FTransform Wheel;
		if (!Base->GetMotorTransform(Leg.Wheel.MotorId, Wheel))
		{
			return false;
		}
		const FVector2D XY(Wheel.GetLocation().X, Wheel.GetLocation().Y);
		All += XY;
		++NAll;
		if (Leg.Axle == ERammsCurbAxle::Front)
		{
			Fronts += XY;
			++NFront;
		}
		else if (Leg.Axle == ERammsCurbAxle::Rear)
		{
			Rears += XY;
			++NRear;
		}
	}
	if (NFront == 0 || NRear == 0)
	{
		return false;
	}
	OutXY = All / NAll;
	OutHeading = Fronts / NFront - Rears / NRear;
	return OutHeading.Normalize();
}

void URammsCurbNegotiationController::EndAssistSlowDown()
{
	if (bAssistSlowing)
	{
		if (IRammsDriveMode* Mode = RammsCurb::ActiveDriveMode(GetOwner(), this))
		{
			Mode->SetDriveSpeedScale(RammsCurb::AssistRequester(), 1.0f, 0.0f); // withdrawn
		}
	}
	bAssistSlowing = false;
	AssistSlowLastTime = -1.0;
}

void URammsCurbNegotiationController::StepAssistSlowDown()
{
	if (!bAssistSlowing)
	{
		return;
	}
	const AActor*							  Owner = GetOwner();
	IRammsDriveMode*						  Mode = RammsCurb::ActiveDriveMode(Owner, this);
	FVector2D								  Here, Ahead;
	const bool								  bPlaced = AssistSlowPlace(Here, Ahead);
	const URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this);
	const float								  Forward = Surface ? Surface->GetControlValue(RammsControlIds::Drive::Forward()) : 0.0f;
	// Not for a robot the rider is not driving forward, nor with curb assist off, nor once the step is reached.
	const double Along = bPlaced ? FVector2D::DotProduct(Here - AssistSlowFromXY, AssistSlowHeading) : 0.0;
	const float	 EdgeCm = AssistSlowEdgeCm - static_cast<float>(Along);
	if (!bPlaced || !Mode || !Assist.bEnabled || Assist.EntrySpeedCmS <= 0.0f || Forward < Stick.EngageFraction || EdgeCm < 0.0f)
	{
		EndAssistSlowDown();
		return;
	}
	const float Asked = Mode->GetAskedSpeedCmS();
	// Braked at the crossing's own deceleration (Tuning.Deceleration), never harder than what the robot's stop brakes at
	// as it stands now (a differential drive says): a drive asked to go slower slows through its speed loop, not its
	// stop, and that loop, closed once a frame, follows a gentle curve but not its stop's (at that, the robot was still
	// at twice the entry speed at the reach).
	float Decel = Tuning.Deceleration;
	if (const URammsDifferentialDriveController* Differential = Cast<URammsDifferentialDriveController>(Mode))
	{
		Decel = FMath::Min(Decel, Differential->GetStopDecelerationNowCmS2(1.0f));
	}
	// Its speed from the way it drives, tick to tick on the backend's clock (the legs' state, which the wheels' own measure
	// reads, is a crossing's); until there are two ticks, what the stick asks.
	const URammsRobotBaseComponent* ClockBase = EnsureBase();
	const double					Now = ClockBase && ClockBase->GetSimulationTime() >= 0.0 ? ClockBase->GetSimulationTime() : (GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0);
	if (AssistSlowLastTime >= 0.0 && Now > AssistSlowLastTime)
	{
		AssistSlowSpeedCmS = static_cast<float>((Along - AssistSlowLastAlong) / (Now - AssistSlowLastTime));
	}
	else if (AssistSlowLastTime < 0.0 || Now < AssistSlowLastTime)
	{
		AssistSlowSpeedCmS = FMath::Max(0.0f, Asked);
	}
	if (Now != AssistSlowLastTime)
	{
		AssistSlowLastAlong = Along;
		AssistSlowLastTime = Now;
	}
	const float Speed = FMath::Max(0.0f, AssistSlowSpeedCmS);
	// (A speed loop asked for less answers later than the drive command a crossing gives: twice the lag a crossing allows.)
	const float Cap = RammsCurb::AssistEntryCapCmS(EdgeCm, Assist.TriggerDistanceCm, Assist.EntrySpeedCmS, Speed, Decel, 2.0f * rammp::curb::kDriveLagSeconds);
	if (Asked <= 0.0f || Cap >= Asked)
	{
		Mode->SetDriveSpeedScale(RammsCurb::AssistRequester(), 1.0f, 0.0f); // nothing to slow (kept watching until the next look)
		return;
	}
	// Renewed every tick; lapses on its own a little after it is no longer asked.
	Mode->SetDriveSpeedScale(RammsCurb::AssistRequester(), Cap / Asked, 0.25f);
}

void URammsCurbNegotiationController::CancelByRider(const FString& Why)
{
	// Nothing has crossed: the drive mode the crossing came from takes the robot
	// back, its legs to that mode's stance (the selector's ramp).
	bHandBackOnFinish = true;
	Finish(ERammsCurbPhase::Aborted, FString::Printf(TEXT("cancelled: %s"), *Why), /*bRampDown=*/false);
}

void URammsCurbNegotiationController::EnterStep(int32 Index)
{
	StepIndex = Index;
	StepElapsed = 0.0;
	const FStep& S = Steps[Index];
	Phase = S.Phase;
	Status = PhaseNamesAxle(S.Phase) ? FString::Printf(TEXT("%s %s"), PhaseName(S.Phase), AxleName(S.Axle))
									 : FString(PhaseName(S.Phase));
	FString		Line = FString::Printf(TEXT("t=%5.2fs %-14s chassis %.1f (measured %.1f) cm, pitch %+.1f deg, speed %.1f cm/s"),
			Elapsed, *Status, S.BaseHeight, MeasuredBaseHeight, MeasuredPitchDeg, DriveSpeed);
	const float Deadline = DeadlineCap();
	if (Deadline < TNumericLimits<float>::Max())
	{
		Line += FString::Printf(TEXT(", deadline %.1f cm/s"), Deadline);
	}
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	// A step planned at a standstill after one that was not is a stop the plan
	// makes; the steps after it at a standstill are the same stop.
	if (Telemetry && S.SpeedFraction <= 0.0f && (Index == 0 || Steps[Index - 1].SpeedFraction > 0.0f))
	{
		Telemetry->stats.add_planned_stop();
	}
}

void URammsCurbNegotiationController::Finish(ERammsCurbPhase EndPhase, const FString& Why, bool bRampDown)
{
	// Whether a start from here begins it again (no wheel has begun to cross), and whether it does so by itself: a
	// fault, the first, not about the robot itself, on terrain it detected.
	const bool bBegun = CrossingBegun();
	// A plan refused at rest is not tried again: nothing has moved, and the same
	// plan from the same place is refused again (on a hard curb, seconds more).
	const bool bRefusal = bRefusedAtRest;
	bRefusedAtRest = false;
	bRetryable = EndPhase != ERammsCurbPhase::Done && !bBegun && !bFaultSafety;
	bRetryPending = EndPhase == ERammsCurbPhase::Faulted && bRetryable && bRetryOnceAfterFault && !bFaultSafety && !bRetriedOnce && !bTerrainGiven
		&& !bRefusal && CancelledWhy.IsEmpty();
	if (EndPhase == ERammsCurbPhase::Done)
	{
		bRetriedOnce = false;
	}
	if (bRetryPending)
	{
		FirstFaultWhy = Why;
		RetryWaitSeconds = RetryElapsedSeconds = 0.0;
		RetryLastTime = -1.0;
	}
	bFaultSafety = false;
	{
		FVector2D Centre, Forward;
		RetryAtXY = LocateChassis(Centre, Forward) ? Centre : ChassisOriginXY;
	}
	Phase = EndPhase;
	Status = EndStatus = Why;
	// One that did not finish, however it was begun (curb assist, Cross curb ahead, a script): curb assist starts no
	// other until the stick is let go -- held, it would restart this one at once, past the safety faults and the one
	// retry. One that did is behind the robot.
	if (!AssistWatch.IsValid())
	{
		AssistWatch = MakePimpl<RammsCurb::FAssistWatch>();
	}
	AssistWatch->CrossingEnded(EndPhase == ERammsCurbPhase::Done);
	if (!bRefusal)
	{
		ResetAssistStops(); // (refused at rest: below, once the robot is handed back)
	}
	const FString Line = FString::Printf(TEXT("t=%5.2fs %s: %s"), Elapsed, PhaseName(EndPhase), *Why);
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	// What each wheel feed learnt about the link its wheel hangs from: how
	// much of a leg's motion turns up as the wheel's turn.
	for (int32 i = 0; Drive && i < Legs.Num() && i < Drive->feeds.size(); ++i)
	{
		const FVector2D Gains = RammsCurb::FromLib(Drive->feeds[i].get_fit().get_gains());
		if (!Gains.IsNearlyZero(1e-3))
		{
			const FString Fit = FString::Printf(TEXT("        %s: the link its wheel hangs from turned %+.3f rad per cm the leg "
													 "moved fore/aft, %+.3f per cm up (fitted)"),
				*Legs[i].Name.ToString(), Gains.X, Gains.Y);
			StepLog.Add(Fit);
			UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Fit);
		}
		// ...and, for a leg with two links it could hang from, which it is.
		float		Sense = 1.0f;
		const int32 Link = LegState.IsValidIndex(i) && LegState[i].FiveBar ? Drive->feeds[i].get_carrier_link(Sense) : INDEX_NONE;
		if (Link != INDEX_NONE)
		{
			const FString Told = FString::Printf(TEXT("        %s: its wheel hangs from arm %s's distal link (the link's turn %s the carrier's)"),
				*Legs[i].Name.ToString(), Link == 0 ? TEXT("A") : TEXT("B"), Sense > 0.0f ? TEXT("is") : TEXT("is the opposite of"));
			StepLog.Add(Told);
			UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Told);
		}
	}
	// And what the level base learnt: the attitude loop's trim, and how far
	// the planted wheels found each surface off the plane detected.
	if (Level && Level->levelled)
	{
		const FVector2D Trim = RammsCurb::FromLib(Level->attitude.get_integral());
		const FVector2D Bias = RammsCurb::FromLib(Level->get_bias());
		const FString	LevelLine = FString::Printf(TEXT("        level: attitude trim %+.2f deg pitch, %+.2f deg roll; surfaces off "
														   "their planes by %+.2f cm (near), %+.2f cm (far)"),
			  Trim.X, Trim.Y, Bias.X, Bias.Y);
		StepLog.Add(LevelLine);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *LevelLine);
	}
	if (bPerWheelCrossing && Executor && Executor->is_running())
	{
		// What the per-wheel executor counted.
		const rammp::curb::ExecCounts& C = Executor->get_counts();
		const FString				   Counted = FString::Printf(TEXT("        per wheel: %d lifts on the plan's position, %d ahead of it on time, %d once blocked, "
																					   "%d aborted; %d holds, %d planned stops; a hard braking cap bound on %d ticks; a "
																					   "forbidden set off the ground on %d ticks, a loaded wheel in its window on %d"),
							 C.lifts_on_position, C.lifts_on_time, C.lifts_blocked, C.lifts_aborted, C.holds, C.planned_stops, C.braking_ticks, C.forbidden_ticks,
							 C.window_ticks);
		StepLog.Add(Counted);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Counted);
		// What the runtime checks saw.
		const FString Checked = FString::Printf(TEXT("        checks: the terrain traced at most %+.2f cm off %s; the base at most %.2f deg off its "
													 "planned attitude; %d actions late, %d holds on the measured margin, %d ticks slowed for the "
													 "attitude, %d re-plans asked"),
			C.terrain_off_cm,
			C.terrain_off_plane == INDEX_NONE
				? TEXT("its planes")
				: *FString::Printf(TEXT("the %s plane, %.0f cm ahead of its wheel"), C.terrain_off_plane == 1 ? TEXT("far") : TEXT("near"), C.terrain_off_ahead_cm),
			C.attitude_off_deg, C.late_actions, C.margin_holds, C.attitude_slow_ticks, C.replan_asks);
		StepLog.Add(Checked);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Checked);
		// What the motors put out, and the load caps.
		LogMotorEfforts();
	}
	if (bPerWheelCrossing)
	{
		const FString Steered = FString::Printf(TEXT("        speed trim %+.1f cm/s at the end (at most %.1f either way); off the line "
													 "%+.1f cm at the end (at most %.1f either way), sideways trim %+.1f cm/s"),
			SpeedTrim, MaxAbsSpeedTrim, CrossTrackCm, MaxAbsCrossTrackCm, LateralTrim);
		StepLog.Add(Steered);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Steered);
	}
	// The crossing is over: nothing of it runs on into the next -- but for a
	// fault or an abort, which brakes the robot to rest first (StepStopping):
	// a per-wheel crossing's executor halted to do it (legs on their targets,
	// braked never over the hard braking caps).
	// (The per-axle gait, whose braking caps are its steps', brakes at once.)
	const bool bGentle = EndPhase != ERammsCurbPhase::Done && bRampDown && bDriveModeActive && bPerWheelCrossing;
	const bool bHalting = bGentle && bPerWheelCrossing && Executor && Executor->is_running();
	if (bHalting)
	{
		Executor->halt(RammsCurb::ToLib(Why));
	}
	else
	{
		EndExecutor();
	}
	bAwaitingPlan = false;
	bPlanningAtRest = false;
	bReplanning = false;
	// A plan still being made is this crossing's: it is not adopted once the
	// crossing has ended (PollReplan drops it as older than this), where it
	// would replace the plan lines and figures read back with the crossing
	// that ran.
	++PlanGeneration;
	if (!bGentle)
	{
		DriveSpeed = 0.0f;
	}
	if (Telemetry)
	{
		Telemetry->stats.end(Elapsed, MeasuredPitchDeg, MeasuredRollDeg);
	}

	const bool bHandBack = EndPhase == ERammsCurbPhase::Done || bHandBackOnFinish;
	bHandBackOnFinish = false;
	if (bHandBack)
	{
		// Back to the mode it came from -- on a slope only to one that holds the
		// robot still with no command, or it would roll away (back over the curb
		// it has just climbed); with none, held here, its wheels held.
		FString		Note;
		const FName Next = HandBackModeId(Note);
		if (!Note.IsEmpty())
		{
			const FString NoteLine = FString::Printf(TEXT("t=%5.2fs %s"), Elapsed, *Note);
			StepLog.Add(NoteLine);
			UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *NoteLine);
		}
		if (!Next.IsNone())
		{
			// The legs back to the level assist first, where the robot has one that is levelling: it takes the pose's
			// plane back out of the legs' commands, so how long the stance change must take, and where the selector
			// starts each leg's ramp from, are read after it.
			HandLegsBackFor(Next);
			// The selector ramps the legs to that mode's stance no faster than the
			// base may turn (GetStanceChangeMinSeconds).
			const float	  Ramp = GetStanceChangeMinSeconds();
			const FString HandLine = FString::Printf(TEXT("t=%5.2fs handing back to '%s'%s"), Elapsed, *Next.ToString(),
				Ramp > 0.0f ? *FString::Printf(TEXT(", its stance taken over %.2f s at least (the base turning to it within TiltRateDegPerSec / TiltAccelDegPerSec2)"), Ramp)
							: TEXT(""));
			StepLog.Add(HandLine);
			UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *HandLine);
			StopWheels(/*bRelease=*/true);
			// The crossing done with the rider's stick held at all backward (never
			// back itself: StepPerWheel waits for that to be let go): its forward is
			// not handed on -- not carried across by the selector (which carries
			// only what this mode reads back, now 0), and not driven by the stick
			// again until it has been back to centre (RequireCentre: the bindings
			// held off centre wait). Its sideways part is, and drives on.
			const bool bRecentre = EndPhase == ERammsCurbPhase::Done && bPerWheelCrossing && Stick.bRequired && rammp::curb::hand_back_needs_centre(StickInput.X, RammsControlInput::CentreBand);
			if (bRecentre)
			{
				StickInput.X = 0.0;
			}
			{
				TGuardValue<bool> Own(bOwnHandBack, true); // a refusal at rest hands back and may still be tried again
				// The rider's own seat put back, in that mode's stance change (Seat.bRestoreRiderSeat;
				// GetHandOverStanceTargets, read as the selector is asked for the switch).
				HandOverSeatTargets.Reset();
				HandOverSeatMode = NAME_None;
				bHandOverSeatTaken = false;
				FVector2D RiderPivot;
				if (RiderSeatTargets(Next, HandOverSeatTargets, &RiderPivot))
				{
					HandOverSeatMode = Next;
					const double  Pitch = SeatState.bCmd ? SeatState.PitchOwn : RiderSeat.PitchRad;
					const FString SeatLine = FString::Printf(TEXT("t=%5.2fs the seat back where the rider had it: pivot (%+.1f, %.1f) cm, tilt %+.1f deg%s"), Elapsed,
						RiderPivot.X, RiderPivot.Y, FMath::RadiansToDegrees(Pitch),
						(RiderPivot - RiderSeat.Pivot).Size() > 1e-3
							? *FString::Printf(TEXT(" (no further forward than '%s' puts it, as high as it goes there; the rider had it at (%+.1f, %.1f))"), *Next.ToString(),
								  RiderSeat.Pivot.X, RiderSeat.Pivot.Y)
							: TEXT(""));
					StepLog.Add(SeatLine);
					UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *SeatLine);
				}
				HandBackTo(Next);
				// The rider's seat put back only where the mode handed back to took it (its selector asked for it as the
				// switch was asked for): the seat's own controls go on with a hold this crossing interrupted after that.
				bRiderSeatRestored = bHandOverSeatTaken;
				bHandOverSeatTaken = false;
				HandOverSeatTargets.Reset();
				HandOverSeatMode = NAME_None;
			}
			// The fallback wheels kept from rolling free until that mode has the
			// robot (ramms.Curb.HandOverOmniHold).
			BeginHandOverHold(Next);
			if (bRefusal && Assist.bEnabled && Assist.bStopAtRefused)
			{
				// The rider's stick is still held forward, more likely than not: curb assist keeps the robot where the
				// crossing was refused it (StepAssist, from its next tick on).
				if (!AssistStop.IsValid())
				{
					AssistStop = MakePimpl<RammsCurb::FAssistStop>();
				}
				AssistStop->Refused(StepInTheWay(Tuning.DetectRange, nullptr), Why);
			}
			if (bRecentre)
			{
				if (URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this))
				{
					Surface->RequireCentre(RammsControlIds::Drive::Forward());
				}
				const FString CentreLine = FString::Printf(TEXT("t=%5.2fs the stick held back of centre: drive.forward waits for it to come back to centre"), Elapsed);
				StepLog.Add(CentreLine);
				UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *CentreLine);
			}
			// The slope's pull handed over with the robot: a mode that holds it
			// still takes it up at once instead of finding it as the robot sags
			// back (IRammsDriveMode::SeedGroundSlope).
			IRammsDriveMode* Mode = FindDriveMode(Next);
			if (Mode && Mode->IsDriveModeActive() && ActiveTerrain.bValid)
			{
				const bool	 bFar = ActiveTerrain.DistancePastEdge(ChassisOriginXY) >= 0.0;
				const double Grade = GroundAttitudeDeg(bFar ? ActiveTerrain.Far : ActiveTerrain.Near).X;
				Mode->SeedGroundSlope(static_cast<float>(Grade), Tuning.RobotMassKg);
				const FString SeedLine = FString::Printf(TEXT("t=%5.2fs '%s' told the ground's grade along the heading, %+.2f deg"), Elapsed, *Next.ToString(), Grade);
				StepLog.Add(SeedLine);
				UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *SeedLine);
			}
		}
		else
		{
			StopWheels(/*bRelease=*/false);
		}
	}
	else if (bGentle)
	{
		// Hold, but braked to rest first at Deceleration rather than snapping
		// the wheels' speed loops to 0; the legs stay on their targets. The
		// robot may be standing across the curb on two axles; letting anything
		// go here is how it would fall.
		bStopping = true;
		StopElapsed = 0.0;
		// The runaway watch starts afresh on the braking (StepStopping).
		RunawaySeconds = 0.0;
		const FString Braking = FString::Printf(TEXT("t=%5.2fs braking to rest from %.1f cm/s%s"), Elapsed, DriveSpeed,
			bHalting ? TEXT(", the legs holding their targets") : TEXT(""));
		StepLog.Add(Braking);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Braking);
	}
	else
	{
		// Hold: brake the wheels and leave the legs on their last targets.
		StopWheels(/*bRelease=*/false);
	}
}

void URammsCurbNegotiationController::StepStopping(float DeltaTime)
{
	FString Unmeasured;
	if (!MeasureThisTick(DeltaTime, Unmeasured))
	{
		StopElapsed += DeltaTime;
		EndStopping(FString::Printf(TEXT("cannot measure the robot (%s)"), *Unmeasured));
		return;
	}
	if (DeltaTime < 0.0f)
	{
		return;
	}
	StopElapsed += DeltaTime;
	if (rammp::curb::over_max_tilt(MeasuredPitchDeg, MeasuredRollDeg, Tuning.MaxTiltDeg))
	{
		EndStopping(FString::Printf(TEXT("inclined %.1f deg, over MaxTiltDeg %.1f"), rammp::curb::inclination_deg(MeasuredPitchDeg, MeasuredRollDeg),
			Tuning.MaxTiltDeg));
		return;
	}
	for (FLegState& State : LegState)
	{
		if (State.bHasWorld)
		{
			State.Progress = static_cast<float>(ActiveTerrain.DistancePastEdge(FVector2D(State.WheelWorld.X, State.WheelWorld.Y)));
		}
	}
	AdvanceLegLag(DeltaTime);
	// The wheels' feed-forward (each leg's fore/aft rate, its link's turn) from
	// this tick's measurement, as while crossing: left as it was on the last
	// tick of the crossing, it would go on driving the wheels by what the legs
	// were doing then -- a robot rolling away with its speed at 0.
	TrackLegRates(DeltaTime);
	const float Moving = Telemetry && Telemetry->motion.is_full() ? Telemetry->motion.get_speed() : 0.0f;
	bool		bAtRest = false;
	float		YawRate = 0.0f;
	bool		bSteering = false;
	if (bPerWheelCrossing && Executor && Executor->is_running() && Executor->is_halted())
	{
		// The halted executor: the speed braked to rest, never over the hard
		// braking caps; every leg to its target.
		rammp::curb::ExecMeasure M;
		ReadLegEfforts(DeltaTime);
		GatherExecMeasure(DeltaTime, M, /*bProbes=*/false); // (nothing left to check)
		rammp::curb::ExecCommand Cmd;
		const bool				 bWasSteering = Executor->is_steering();
		Executor->tick(M, *Level, Cmd);
		CommandPerWheelLegs(RammsCurb::FromLib(Cmd.leg_z), RammsCurb::FromLib(Cmd.leg_x));
		ApplyLoadCaps(Cmd);
		CommandSeat(Cmd.seat_x, DeltaTime);
		DriveSpeed = static_cast<float>(Cmd.drive_speed);
		// (A turn under way is brought to rest with the robot.)
		bSteering = Cmd.steering;
		YawRate = static_cast<float>(Cmd.yaw_rate);
		if (bSteering || bWasSteering)
		{
			FollowSteering();
		}
		std::vector<std::string> Lines;
		Executor->take_log(Lines);
		for (const std::string& Line : Lines)
		{
			const FString Stamped = FString::Printf(TEXT("t=%5.2fs %s"), Elapsed + StopElapsed, *RammsCurb::FromLib(Line));
			StepLog.Add(Stamped);
			UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Stamped);
		}
		bAtRest = Executor->is_stopped();
	}
	else
	{
		// No executor (the per-axle gait, or a per-wheel crossing whose plan had
		// not come): the speed ramped down at Deceleration, each wheel still
		// braked short of its window where there is a terrain.
		DriveSpeed = FMath::Max(0.0f, DriveSpeed - Tuning.Deceleration * DeltaTime);
		if (bPerWheelCrossing && ActiveTerrain.bValid)
		{
			DriveSpeed = FMath::Max(0.0f, FMath::Min(DriveSpeed, AwaitingBrakingCap()));
		}
		bAtRest = DriveSpeed <= 0.0f && (!Telemetry || !Telemetry->motion.is_full() || FMath::Abs(Moving) < rammp::curb::kStopSpeedCmS);
	}
	// Braked to rest through the wheels the crossing drives only while they
	// hold the robot: one running away from the command as it falls, or
	// rolling back, is not held by them (nothing on the ground drives it, or
	// the wheels not driven roll free on a slope) -- every wheel is braked at
	// once.
	if (Telemetry && Telemetry->motion.is_full())
	{
		const rammp::curb::Runaway Runaway =
			rammp::curb::runaway_step(RunawayCommand, RunawaySeconds, Way() * DriveSpeed, Way() * Moving, true, true, DeltaTime);
		if (Runaway != rammp::curb::Runaway::NONE)
		{
			EndStopping(FString::Printf(TEXT("%s at %.1f cm/s for %.1f s while braking to rest (commanded %.1f cm/s): every wheel braked at once"),
				Runaway == rammp::curb::Runaway::BACK ? TEXT("rolling back") : TEXT("running away"), Moving, RunawaySeconds, DriveSpeed));
			return;
		}
	}
	PredictLegRates(DeltaTime);
	CommandWheels(DriveSpeed, bSteering ? YawRate : Tuning.HeadingGain * HeadingErrorRad);
	if (bAtRest)
	{
		EndStopping(FString::Printf(TEXT("at rest (%.1f cm/s)"), Moving), EStopEnd::AtRest);
	}
	else if (StopElapsed > StopTimeoutSeconds)
	{
		const bool bLegsLate = FMath::Abs(Moving) < rammp::curb::kStopSpeedCmS && Executor && Executor->is_halted() && !Executor->are_legs_home();
		// The chassis measured at rest with a leg short of where the halt sent it is at rest: a retry plans from the
		// legs as measured. Not at rest after the time allowed is not.
		EndStopping(bLegsLate ? FString::Printf(TEXT("at rest, but a leg not on its target after %.0f s: the wheels braked"), StopTimeoutSeconds)
							  : FString::Printf(TEXT("not at rest after %.0f s (%.1f cm/s measured): the wheels braked"), StopTimeoutSeconds, Moving),
			bLegsLate ? EStopEnd::AtRest : EStopEnd::Abnormal);
	}
}

void URammsCurbNegotiationController::EndStopping(const FString& Why, EStopEnd How)
{
	if (How != EStopEnd::AtRest)
	{
		// Braked to rest is the only way out of a stop that a retry may follow. One that ended neither at rest nor at
		// the rider's asking is not tried again from where it stands at all, by itself or by hand.
		CancelRetry(Why, /*bForgetHere=*/How == EStopEnd::Abnormal);
	}
	bStopping = false;
	DriveSpeed = 0.0f;
	StopWheels(/*bRelease=*/false);
	EndExecutor();
	const FString Line = FString::Printf(TEXT("t=%5.2fs stopped: %s; the wheels braked, the legs held"), Elapsed + StopElapsed, *Why);
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
}

void URammsCurbNegotiationController::SetDriveModeActive(bool bActive)
{
	if (!bActive && !bOwnHandBack)
	{
		// The rider's choice of mode stands, whether this mode had the robot or not: the selector stands down every
		// mode but the one chosen, so choosing another after a refusal at rest handed the robot back comes here too,
		// with this mode already inactive.
		CancelRetry(TEXT("another drive mode was selected"));
		// The rider leaving the mode the crossing handed back to: the hand-over
		// hold lets go of its brakes and its own commands now, before the
		// incoming mode takes the wheels and writes (or brakes) its own (the
		// selector stands every other mode down first). With a selector, the
		// mode it brings up decides, whichever mode had the robot (this one, picked
		// by hand meanwhile, too): the hold goes on when it is the mode handed
		// back to again (its stance put back). Without one, the mode left active.
		// (Not the hand-back's own switch: bOwnHandBack.)
		const URammsDriveModeSelector* Selector = GetOwner() ? GetOwner()->FindComponentByClass<URammsDriveModeSelector>() : nullptr;
		const bool					   bLeaving = Selector ? Selector->GetActivatingModeId() != HandOverModeId : OtherActiveModeId() == HandOverModeId;
		if (bHandOverHold && !HandOverModeId.IsNone() && bLeaving)
		{
			EndHandOverHold(TEXT("another drive mode was selected"));
		}
	}
	if (bDriveModeActive == bActive)
	{
		return;
	}
	if (bActive)
	{
		// The selector still reports the outgoing mode while it switches.
		const FName Other = OtherActiveModeId();
		if (!Other.IsNone())
		{
			PreviousModeId = Other;
		}
		// BeginNegotiation clears this straight after selecting the mode; any
		// other way in -- the mode list, cycling, a selector whose initial mode
		// is this -- leaves the robot in a mode with nothing to do.
		bHandBackPending = true;
		// From another mode, the operator chose it (the initial mode has none before it): the hand-back tries the
		// curb ahead first.
		bSelectedByHand = !Other.IsNone();
	}
	bDriveModeActive = bActive;
	// The stick at rest either way: taken over, the selector carries over what
	// the operator holds (after this); stood down, nothing reaches it.
	StickInput = FVector::ZeroVector;
	if (!bActive)
	{
		bHandBackPending = bSelectedByHand = false;
		if (IsNegotiating())
		{
			// The other mode takes the robot over at once: nothing to brake for.
			Finish(ERammsCurbPhase::Aborted, TEXT("another drive mode was selected"), /*bRampDown=*/false);
		}
		if (bStopping)
		{
			bStopping = false;
			EndExecutor();
		}
		if (bWheelsDriven)
		{
			StopWheels(/*bRelease=*/true);
		}
		ReleaseWheelBrakes();
	}
}

float URammsCurbNegotiationController::AxleProgress(ERammsCurbAxle Axle) const
{
	float Least = TNumericLimits<float>::Max();
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		if (Legs[i].Axle == Axle && LegState[i].bHasWorld)
		{
			Least = FMath::Min(Least, LegState[i].Progress);
		}
	}
	return Least;
}

bool URammsCurbNegotiationController::LegsSettled() const
{
	for (const FLegState& State : LegState)
	{
		if (FMath::Abs(State.MeasuredZ - State.CmdZ) > Tuning.SettleTolerance)
		{
			return false;
		}
		// A 5-bar's fore/aft offset is what keeps the centre of mass between
		// the two axles that will carry the robot, so it too has to be measured
		// where it was sent before the next step lifts an axle or drives on it.
		if (State.FiveBar && FMath::Abs(State.MeasuredX - State.CmdX) > Tuning.SettleTolerance)
		{
			return false;
		}
	}
	return true;
}

void URammsCurbNegotiationController::CommandLegs(float RampStep)
{
	URammsRobotBaseComponent* Base = EnsureBase();
	const FStep&			  S = Steps[StepIndex];
	BaseHeightCmd = StepToward(BaseHeightCmd, S.BaseHeight, Tuning.BaseHeightSpeed * RampStep);

	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		FLegState&			 State = LegState[i];
		const FAxleGoal&	 Goal = S.Axles[static_cast<int32>(Leg.Axle)];
		const float			 GoalZ = CommandedGoalHeight(i, Goal);
		const float			 PrevZ = State.CmdZ;
		State.GoalZ = GoalZ;
		State.CmdZ = StepToward(State.CmdZ, GoalZ, Tuning.LegSpeed * RampStep);

		if (Leg.Kind == ERammsCurbLegKind::FourBar)
		{
			bool		bReachable = false;
			float		WheelX = 0.0f;
			const float Crank = URamms4BarKinematics::SolveCrankForHeight(Leg.FourBar, State.CmdZ, bReachable, WheelX);
			Base->SetMotorCommand(Leg.FourBar.CrankMotor, Crank);
			State.ModelX = WheelX;
		}
		else if (State.FiveBar)
		{
			const float TargetX = S.LegX.IsValidIndex(i) ? S.LegX[i] : State.InitialX;
			const float GoalX = StepToward(State.CmdX, TargetX, Tuning.CenterShiftSpeed * RampStep);
			const float PrevCmdX = State.CmdX;
			// A 5-bar's region is curved, so a straight move between two
			// reachable points can cross an unreachable corner. Take whichever
			// half of the move the linkage accepts and finish it next frame.
			if (State.FiveBar->SetEndpointTarget(FVector2D(GoalX, State.CmdZ)))
			{
				State.CmdX = GoalX;
			}
			else if (State.FiveBar->SetEndpointTarget(FVector2D(PrevCmdX, State.CmdZ)))
			{
			}
			else if (State.FiveBar->SetEndpointTarget(FVector2D(GoalX, PrevZ)))
			{
				State.CmdX = GoalX;
				State.CmdZ = PrevZ;
			}
			else
			{
				State.CmdZ = PrevZ;
			}
			State.ModelX = State.CmdX;
		}
	}
}

bool URammsCurbNegotiationController::BrakingLimit(int32 LegIndex, float& OutDistanceCm) const
{
	const FLegState& State = LegState[LegIndex];
	if (!State.bHasWorld)
	{
		return false;
	}
	const float		StepHeight = ActiveProfile.StepHeightCm;
	const float		R = Legs[LegIndex].WheelRadiusCm;
	const FVector2D P(State.WheelWorld.X, State.WheelWorld.Y);
	const FVector2D Bias = Level ? RammsCurb::FromLib(Level->get_bias()) : FVector2D::ZeroVector;
	// Each against the surfaces under the wheel itself: its bottom over the
	// curb top, or nearer the higher surface than the lower one.
	const double Bottom = State.WheelWorld.Z - R;
	const double Middle = 0.5 * (ActiveTerrain.Near.HeightAt(P) + Bias.X + ActiveTerrain.Far.HeightAt(P) + Bias.Y);
	const bool	 bClear = Bottom >= ClearBottomZ(LegIndex);
	if (StepHeight > 0.0f)
	{
		// A wheel on the high side is past the face and limits nothing. Any
		// other wheel not yet clear of the curb top must stop short of it.
		const bool bOnTop = State.Progress > 0.0f && Bottom > Middle;
		if (bClear || bOnTop)
		{
			return false;
		}
		OutDistanceCm = -Tuning.FaceMargin - (State.Progress + R);
		return true;
	}
	// A wheel still on the high side, carrying, must not roll off it. One
	// already out past the edge -- an axle being lowered, which Advance left a
	// radius and more beyond it -- is not on the high side whatever its height
	// on the way down, and limits nothing; nor does a lifted one past the lip,
	// which got there clear and carries nothing (its rim curves away from the
	// lip, so it is carried lower as it goes on).
	if (LegGoal(LegIndex).Goal == ELegGoal::Swing && State.Progress >= 0.0f)
	{
		return false;
	}
	const bool bOnTop = Bottom > Middle && State.Progress < R;
	if (bClear || !bOnTop)
	{
		return false;
	}
	OutDistanceCm = -Tuning.EdgeMargin - State.Progress;
	return true;
}

float URammsCurbNegotiationController::StepSeconds(int32 Index, bool bPlanned) const
{
	// Every leg moves at once: the step lasts as long as its slowest move, the
	// command's ramp and then the servo lag's tail down to SettleTolerance,
	// which is when StepComplete lets the gait on. The current step's goals
	// are over the terrain as it is now; a later one's over what its plan
	// expects there.
	const FStep& S = Steps[Index];
	const bool	 bLive = !bPlanned && Index == StepIndex;
	const FStep* Before = Index > 0 ? &Steps[Index - 1] : nullptr;
	const float	 Tau = EffectiveServoLagSeconds();
	const float	 Tol = Tuning.SettleTolerance;
	const float	 FromBase = bLive ? BaseHeightCmd : (Before ? Before->BaseHeight : InitialBaseHeight);
	// A corridor's shift off the plan height comes back to 0 alongside (and
	// StepComplete waits for it) where this step does not follow one.
	const float ShiftBack = bLive && !S.bFollowCorridor ? FMath::Abs(CorridorShiftCmd) : 0.0f;
	const float BaseSeconds = FMath::Max(FMath::Abs(S.BaseHeight - FromBase), ShiftBack) / Tuning.BaseHeightSpeed;
	float		Seconds = BaseSeconds;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FLegState& State = LegState[i];
		const int32		 A = static_cast<int32>(Legs[i].Axle);
		const float		 ToZ = bLive ? GoalHeight(i, S.Axles[A], S.BaseHeight, State.TerrainOffset) : PlannedGoalHeight(Index, i);
		const float		 FromZ = bLive ? State.CmdZ : (Before ? PlannedGoalHeight(Index - 1, i) : State.InitialZ);
		// A support leg's goal moves with the chassis, so its command can be
		// no quicker than the chassis' ramp.
		const float Dz = FMath::Abs(ToZ - FromZ);
		const float Ramp = FMath::Max(BaseSeconds, Dz / Tuning.LegSpeed);
		const float Rate = Ramp > KINDA_SMALL_NUMBER ? Dz / Ramp : Tuning.LegSpeed;
		Seconds = FMath::Max(Seconds,
			rammp::curb::leg_move_seconds(Dz, Rate, bLive ? State.MeasuredZ - State.CmdZ : 0.0f, Tau, Tol));
		if (State.FiveBar)
		{
			const float ToX = S.LegX.IsValidIndex(i) ? S.LegX[i] : State.InitialX;
			const float FromX = bLive ? State.CmdX : (Before && Before->LegX.IsValidIndex(i) ? Before->LegX[i] : State.InitialX);
			Seconds = FMath::Max(Seconds, rammp::curb::leg_move_seconds(ToX - FromX, Tuning.CenterShiftSpeed, bLive ? State.MeasuredX - State.CmdX : 0.0f, Tau, Tol));
		}
	}
	return Seconds;
}

float URammsCurbNegotiationController::LiftClearSeconds(int32 Index) const
{
	// The lifted wheels need only come clear (what lets their braking limit
	// go), not finish the step: clear is SwingClearance / 2 short of the swing
	// height the step sends them to.
	const FStep& S = Steps[Index];
	const bool	 bLive = Index == StepIndex;
	float		 Seconds = 0.0f;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		if (Legs[i].Axle != S.Axle)
		{
			continue;
		}
		const FLegState& State = LegState[i];
		if (bLive)
		{
			// From where the wheel is measured over the terrain.
			const float Need = static_cast<float>(ClearBottomZ(i) - (State.WheelWorld.Z - Legs[i].WheelRadiusCm));
			Seconds = FMath::Max(Seconds, rammp::curb::leg_reach_seconds(State.MeasuredZ, State.CmdZ, Tuning.LegSpeed, State.MeasuredZ + Need, EffectiveServoLagSeconds()));
			continue;
		}
		const float ClearZ = PlannedGoalHeight(Index, i) - 0.5f * Tuning.SwingClearance;
		const float FromZ = Index > 0 ? PlannedGoalHeight(Index - 1, i) : State.InitialZ;
		Seconds = FMath::Max(Seconds, rammp::curb::leg_reach_seconds(FromZ, FromZ, Tuning.LegSpeed, ClearZ, EffectiveServoLagSeconds()));
	}
	return Seconds;
}

float URammsCurbNegotiationController::DeadlineCap() const
{
	const float None = TNumericLimits<float>::Max();
	if (!Steps.IsValidIndex(StepIndex) || LegState.Num() != Legs.Num())
	{
		return None;
	}
	// The next lift whose axle a braking limit still holds back. An axle
	// already clear -- the front corners the drive stance carries up, on a
	// descent -- needs no deadline; the one after it does.
	auto Held = [this](ERammsCurbAxle Axle) {
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			float Distance = 0.0f;
			if (Legs[i].Axle == Axle && BrakingLimit(i, Distance))
			{
				return true;
			}
		}
		return false;
	};
	int32 Lift = INDEX_NONE;
	for (int32 k = StepIndex; k < Steps.Num(); ++k)
	{
		if (Steps[k].Phase == ERammsCurbPhase::Lift && Held(Steps[k].Axle))
		{
			Lift = k;
			break;
		}
	}
	if (Lift == INDEX_NONE)
	{
		return None;
	}

	// The room: how far the chassis can go before that axle's nearest wheel
	// reaches its braking point, plus however far the leg carries the wheel
	// aft (relative to the chassis) before it lifts -- a centre wheel walked
	// aft arrives that much later.
	const FStep& L = Steps[Lift];
	float		 Room = None;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		float Distance = 0.0f;
		if (Legs[i].Axle != L.Axle || !BrakingLimit(i, Distance))
		{
			continue;
		}
		const FLegState& State = LegState[i];
		float			 LiftX = State.MeasuredX;
		if (State.FiveBar)
		{
			LiftX = L.LegX.IsValidIndex(i) ? L.LegX[i] : State.InitialX;
		}
		else if (Legs[i].Kind == ERammsCurbLegKind::FourBar)
		{
			// A 4-bar carries its wheel fore/aft as it lifts it.
			LiftX = FourBarX(i, PlannedGoalHeight(Lift, i) - 0.5f * Tuning.SwingClearance, State.MeasuredX);
		}
		Room = FMath::Min(Room, Distance + (State.MeasuredX - LiftX));
	}
	if (Room == None)
	{
		return None;
	}

	// The work in front of the lift: the steps before it, each waiting on its
	// legs or on distance, then the lift itself up to clear.
	rammp::curb::DeadlineChain Chain;
	for (int32 k = StepIndex; k <= Lift; ++k)
	{
		const FStep& S = Steps[k];
		if (k == Lift)
		{
			Chain.add_time(LiftClearSeconds(k));
		}
		else if (S.Phase == ERammsCurbPhase::Approach)
		{
			Chain.add_gate(S.ApproachTo - AxleProgress(ERammsCurbAxle::Front));
		}
		else if (S.Phase == ERammsCurbPhase::Advance)
		{
			Chain.add_gate(S.AdvanceTo - AxleProgress(S.Axle));
		}
		else
		{
			Chain.add_time(StepSeconds(k));
			// The level-in's Prepare also ends no sooner than the front
			// wheels reach where it used to begin.
			if (S.GateTo > -TNumericLimits<float>::Max())
			{
				Chain.add_gate(S.GateTo - AxleProgress(S.Axle));
			}
		}
	}
	return Chain.speed(Room, Tuning.Deceleration);
}

float URammsCurbNegotiationController::ComputeDriveSpeed(float DeltaTime) const
{
	// Towards the step's speed, no faster than the deadline lets the next lift
	// keep up, ramped at Acceleration / Deceleration: every term moves
	// continuously, and none of them asks for a standstill. The braking caps
	// of the hard stops ahead are limits on top, and the only terms that reach
	// zero (rammp::curb::next_drive_speed).
	TArray<float, TInlineAllocator<8>> Braking;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		float Distance = 0.0f;
		if (BrakingLimit(i, Distance))
		{
			Braking.Add(Distance);
		}
	}
	// A far side not yet seen deep enough: the approach cannot end, and the
	// robot comes to rest at its end, the commit point. Braked on the
	// distance less what the chassis, running a lag behind its command, will
	// still cover, so that the command falls at Deceleration and the chassis
	// follows it to rest there -- not on the raw distance, which the chassis
	// eats into faster than the command slows, so that the command collapses
	// to 0 over the last few cm with the chassis still rolling.
	if (bFarDepthPending)
	{
		Braking.Add(rammp::curb::lag_braking_distance(FarDepthStopDistance(), MeasuredWheelSpeed(), rammp::curb::kDriveLagSeconds));
	}
	// A level-in that is late slows the robot rather than faulting it: it
	// goes no nearer the edge than the line the base must be level by.
	const float Deadline = FMath::Min(DeadlineCap(), LateLevelCap());
	return rammp::curb::next_drive_speed(RammsCurb::ToLib(Tuning), DriveSpeed, Steps[StepIndex].SpeedFraction, Deadline, RammsCurb::ToLib(Braking), DeltaTime);
}

float URammsCurbNegotiationController::MeasuredWheelSpeed() const
{
	const URammsRobotBaseComponent*						Base = EnsureBase();
	TArray<rammp::curb::EntryWheel, TInlineAllocator<8>> Wheels;
	for (int32 i = 0; Base && i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg&	Leg = Legs[i];
		const FLegState&		State = LegState[i];
		rammp::curb::EntryWheel& Wheel = Wheels.AddDefaulted_GetRef();
		Wheel.main = Leg.Drive == ERammsCurbWheelDrive::Main;
		Wheel.on_ground = State.bHasWorld && State.WheelBottom <= ContactToleranceCm;
		Wheel.joint_rate = Base->GetMotorVelocity(Leg.Wheel.MotorId) * (Leg.Wheel.bInvert ? -1.0f : 1.0f);
		Wheel.radius_cm = Leg.WheelRadiusCm;
		Wheel.roll_forward = FMath::Cos(FMath::DegreesToRadians(Leg.Wheel.RollDirectionDeg));
	}
	// With no main wheel on the ground: the chassis' own measured speed.
	return rammp::curb::entry_speed(RammsCurb::ToLib(Wheels), Telemetry && Telemetry->motion.is_full(),
		Telemetry ? Telemetry->motion.get_speed() : 0.0f);
}

namespace
{
	// A 5-bar's spec as its controller resolves it: the table's row where it
	// has one, else its own.
	const FRamms5BarLinkageSpec* FiveBarSpecOf(const URamms5BarLinkageController* FiveBar)
	{
		if (!FiveBar)
		{
			return nullptr;
		}
		const FRamms5BarLinkageSpec* Spec = &FiveBar->Linkage;
		if (FiveBar->KinematicTable && !FiveBar->LinkageRow.IsNone())
		{
			if (const FRamms5BarLinkageSpec* Row = FiveBar->KinematicTable->FindRow<FRamms5BarLinkageSpec>(FiveBar->LinkageRow, TEXT("FiveBarSpecOf")))
			{
				Spec = Row;
			}
		}
		const bool bSigns = FMath::IsFinite(Spec->AngleSignA) && FMath::IsFinite(Spec->AngleSignB) && !FMath::IsNearlyZero(Spec->AngleSignA)
			&& !FMath::IsNearlyZero(Spec->AngleSignB);
		return bSigns ? Spec : nullptr;
	}

	// The directions of a 5-bar's two distal links (rammp::curb::five_bar_links_at)
	// with its endpoint at At (the robot's x-z, cm). False where its kinematics
	// do not solve there.
	bool FiveBarLinkAngles(const URamms5BarLinkageController* FiveBar, const FVector2D& At, FVector2D& OutAngles)
	{
		OutAngles = FVector2D::ZeroVector;
		const FRamms5BarLinkageSpec* Spec = FiveBarSpecOf(FiveBar);
		return Spec && rammp::curb::five_bar_links_at(RammsCurb::GeometryToLib(*Spec), RammsCurb::ToLib(At), RammsCurb::LibOut(OutAngles));
	}

	// Where a 5-bar's hips will have its endpoint a tick on, by the hips' own
	// motion profiles: the feed keeps a copy of each hip's follower (the robot
	// base steps the motor's own every physics step: its setpoint runs a
	// command interval behind its commands along the line through them, within
	// the motor's speed and acceleration), given the commands just sent at the
	// simulation's time (rammp::curb::WheelFeed::follow_motors). The motion is
	// between where the copies' setpoints stand and where they will a tick on:
	// the commands' doing alone, nothing measured in it. OutLegRate: the
	// endpoint's rates over the tick (cm/s, the robot's x-z); OutLinkRate: its
	// two distal links' turn rates (rad/s). False without the commands, the
	// motors' specs, a simulation clock or a pose.
	bool FiveBarProfiledMotion(const URammsRobotBaseComponent& Base, const URamms5BarLinkageController* FiveBar, rammp::curb::WheelFeed& Feed,
		float Dt, const rammp::motion::CommandInterval& Cadence, FVector2D& OutLegRate, FVector2D& OutLinkRate)
	{
		OutLegRate = OutLinkRate = FVector2D::ZeroVector;
		const FRamms5BarLinkageSpec* Spec = FiveBarSpecOf(FiveBar);
		const double				 Now = Base.GetSimulationTime();
		float						 CmdA = 0.0f, CmdB = 0.0f;
		FRammsMotorSpec				 MotorA, MotorB;
		// (A hip the base does not run a profile for -- not a position motor, or
		// one with neither a speed nor an acceleration limit, whose commands go
		// straight through -- has no follower to copy.)
		const auto Profiled = [](const FRammsMotorSpec& Motor) {
			return Motor.Type == ERammsActuatorType::Position && (Motor.MaxVelocity > 0.0f || Motor.MaxAcceleration > 0.0f);
		};
		if (!Spec || Dt <= 0.0f || Now < 0.0 || !Base.GetMotorCommand(Spec->ProximalMotorA, CmdA) || !Base.GetMotorCommand(Spec->ProximalMotorB, CmdB)
			|| !Base.GetMotorSpec(Spec->ProximalMotorA, MotorA) || !Base.GetMotorSpec(Spec->ProximalMotorB, MotorB) || !Profiled(MotorA) || !Profiled(MotorB))
		{
			Feed.forget_motors();
			return false;
		}
		const FVector2D Measured(Base.GetMotorValue(Spec->ProximalMotorA), Base.GetMotorValue(Spec->ProximalMotorB));
		FVector2D		Hips = FVector2D::ZeroVector, Next = FVector2D::ZeroVector;
		if (!Feed.follow_motors(Now, Dt, rammp::Vec2d(CmdA, CmdB), RammsCurb::ToLib(Measured), rammp::Vec2d(MotorA.MaxVelocity, MotorB.MaxVelocity),
				rammp::Vec2d(MotorA.MaxAcceleration, MotorB.MaxAcceleration), RammsCurb::LibOut(Hips), RammsCurb::LibOut(Next), &Cadence))
		{
			return false;
		}
		FVector2D						  End0 = FVector2D::ZeroVector, End1 = FVector2D::ZeroVector, Links0 = FVector2D::ZeroVector, Links1 = FVector2D::ZeroVector;
		const rammp::linkage::FiveBarSpec Linkage = RammsCurb::GeometryToLib(*Spec);
		if (!rammp::curb::five_bar_pose(Linkage, RammsCurb::ToLib(Hips), RammsCurb::LibOut(End0), RammsCurb::LibOut(Links0))
			|| !rammp::curb::five_bar_pose(Linkage, RammsCurb::ToLib(Next), RammsCurb::LibOut(End1), RammsCurb::LibOut(Links1)))
		{
			return false;
		}
		OutLegRate = (End1 - End0) / Dt;
		OutLinkRate = FVector2D(FMath::UnwindRadians(Links1.X - Links0.X), FMath::UnwindRadians(Links1.Y - Links0.Y)) / Dt;
		return true;
	}
} // namespace

void URammsCurbNegotiationController::TrackLegRates(float DeltaTime)
{
	// The axis a wheel rolling forward along its roll direction d turns about
	// is Up x d: the chassis' right for d forward. Its world turn about that
	// axis, less its joint's, is the turn of the link it hangs from -- the
	// joint's as the backend's speed loop sees it: from its angle where the
	// backend reports one, else from its rate (rammp::curb::carrier_rate).
	if (!Drive)
	{
		return;
	}
	Drive->feeds.resize(Legs.Num());
	const FVector Forward = ChassisForward;
	const FVector Right = FVector::CrossProduct(FVector::UpVector, Forward);
	// The chassis' own rotation, for its turn over the tick about each wheel's
	// axis: a carrier's measured turn is its link's in the world, and the
	// links are told apart by their turn against the chassis.
	const FQuat Chassis = FRotationMatrix::MakeFromXZ(ChassisAxisX, ChassisAxisZ).ToQuat();
	const bool	bChassisTurn = Drive->has_last_chassis && DeltaTime > 0.0f && DeltaTime <= MaxWheelTurnSampleSeconds;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg&   Leg = Legs[i];
		FLegState&			   State = LegState[i];
		rammp::curb::WheelFeed& Feed = Drive->feeds[i];
		if (!State.bHasWorld)
		{
			continue;
		}
		float		  Carrier = 0.0f;
		const double  Theta = FMath::DegreesToRadians(Leg.Wheel.RollDirectionDeg);
		const FVector Axis = (Right * FMath::Cos(Theta) - Forward * FMath::Sin(Theta)).GetSafeNormal();
		if (State.bHasLastWheel && DeltaTime > 0.0f && DeltaTime <= MaxWheelTurnSampleSeconds)
		{
			const double  World = rammp::curb::turn_about(RammsCurb::ToLib(State.LastWheelRotation), RammsCurb::ToLib(State.WheelRotation), RammsCurb::ToLib(Axis));
			const float	  Sense = Leg.Wheel.bInvert ? -1.0f : 1.0f;
			Carrier = rammp::curb::carrier_rate(World, Sense * State.LastWheelAngle, Sense * State.WheelAngle,
				Sense * State.LastWheelRate, Sense * State.WheelRate, DeltaTime);
		}
		else
		{
			// Nothing to measure a rate over, or a gap too long to trust a turn
			// across: start the leg's rates again from here (the link its wheel
			// hangs from stays told).
			Feed.forget_rates();
		}
		Feed.measure(DeltaTime, rammp::Vec2d(State.MeasuredX, State.MeasuredZ), Carrier, RammsCurb::ToLib(State.LagRate));
		// A 5-bar's wheel hangs from one of its two distal links: their
		// directions where the leg is measured, for the feed to tell which.
		if (State.FiveBar)
		{
			FVector2D  Links;
			const bool bLinks = FiveBarLinkAngles(State.FiveBar, FVector2D(State.MeasuredX, State.MeasuredZ), Links);
			const double ChassisRate = bChassisTurn ? rammp::curb::turn_about(Drive->last_chassis, RammsCurb::ToLib(Chassis), RammsCurb::ToLib(Axis)) / DeltaTime : 0.0;
			Feed.measure_links(DeltaTime, RammsCurb::ToLib(Links), bLinks, static_cast<float>(ChassisRate));
		}
		State.LastWheelRotation = State.WheelRotation;
		State.LastWheelAngle = State.WheelAngle;
		State.LastWheelRate = State.WheelRate;
		State.bHasLastWheel = true;
	}
	Drive->last_chassis = RammsCurb::ToLib(Chassis);
	Drive->has_last_chassis = true;
}

void URammsCurbNegotiationController::PredictLegRates(float DeltaTime)
{
	if (!Drive || DeltaTime <= 0.0f)
	{
		return;
	}
	Drive->feeds.resize(Legs.Num());
	const float Tau = EffectiveServoLagSeconds();
	// (The hips' followers are copied only where the base runs them: with its profiles stepped once a frame, or on a backend
	// with no clock of its own, the link feed below stands.)
	const URammsRobotBaseComponent* ProfileBase = CVarRammsCurbKinematicWheelFeed.GetValueOnGameThread() >= 2 && RunsFollower() ? EnsureBase() : nullptr;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FLegState& State = LegState[i];
		const float		 NextZ = rammp::curb::lag_step(State.LagZ, State.CmdZ, DeltaTime, Tau);
		const float		 NextX = State.FiveBar ? rammp::curb::lag_step(State.LagX, State.CmdX, DeltaTime, Tau)
											   : (Legs[i].Kind == ERammsCurbLegKind::FourBar ? FourBarX(i, NextZ, State.LagX) : State.LagX);
		Drive->feeds[i].predict(RammsCurb::ToLib((FVector2D(NextX, NextZ) - FVector2D(State.LagX, State.LagZ)) / DeltaTime));
		// ...and how fast that turns the links its wheel may hang from.
		if (State.FiveBar)
		{
			FVector2D  From = FVector2D::ZeroVector, To = FVector2D::ZeroVector;
			const bool bLinks = FiveBarLinkAngles(State.FiveBar, FVector2D(State.LagX, State.LagZ), From)
				&& FiveBarLinkAngles(State.FiveBar, FVector2D(NextX, NextZ), To);
			Drive->feeds[i].predict_links(
				RammsCurb::ToLib(FVector2D(FMath::UnwindRadians(To.X - From.X), FMath::UnwindRadians(To.Y - From.Y)) / DeltaTime), bLinks);
			// ...and the leg's own motion over the tick, by its hips' profiles
			// run on the commands just sent (ramms.Curb.KinematicWheelFeed 2).
			FVector2D  LegRate = FVector2D::ZeroVector, LinkRate = FVector2D::ZeroVector;
			const bool bMotion = ProfileBase && FiveBarProfiledMotion(*ProfileBase, State.FiveBar, Drive->feeds[i], DeltaTime, RammsCurb::ToLib(CommandCadence), LegRate, LinkRate);
			Drive->feeds[i].predict_motion(RammsCurb::ToLib(LegRate), RammsCurb::ToLib(LinkRate), bMotion);
		}
	}
}

float URammsCurbNegotiationController::FourBarX(int32 LegIndex, float Z, float Fallback) const
{
	bool  bReachable = false;
	float WheelX = 0.0f;
	URamms4BarKinematics::SolveCrankForHeight(Legs[LegIndex].FourBar, Z, bReachable, WheelX);
	return bReachable ? WheelX : Fallback;
}

URammsCurbNegotiationController::FAxleGoal URammsCurbNegotiationController::LegGoal(int32 LegIndex) const
{
	if (Steps.IsValidIndex(StepIndex) && Legs.IsValidIndex(LegIndex))
	{
		return Steps[StepIndex].Axles[static_cast<int32>(Legs[LegIndex].Axle)];
	}
	// Before any step: where it stands, on the near side.
	return { ELegGoal::Hold, 0.0f, false };
}

bool URammsCurbNegotiationController::IsLegPlanted(int32 LegIndex) const
{
	// On the ground means both: the step wants the wheel down, and it is --
	// measured, within a wheel's settling of the surface it follows. The step
	// alone would hand drive back while a landing wheel is still in the air,
	// and the measurement alone would keep it on a wheel being lifted.
	const FLegState& State = LegState[LegIndex];
	if (bPerWheelCrossing)
	{
		// The per-wheel gait: its wheel's state (Planted or Loading); before its
		// plan has come, the drive stance's wheels on the ground.
		if (Executor && Executor->is_running())
		{
			return State.bHasWorld && Executor->is_support(LegIndex);
		}
		return State.bHasWorld && State.WheelBottom <= ContactToleranceCm;
	}
	return LegGoal(LegIndex).Goal != ELegGoal::Swing && State.bHasWorld && State.WheelBottom <= ContactToleranceCm;
}

void URammsCurbNegotiationController::CommandWheels(float Speed, float YawRate, float Trim, float Lateral)
{
	URammsRobotBaseComponent* Base = EnsureBase();
	bHoldingWheels = false;
	// A wheel driven at a speed is not braked; one left to roll free must not be.
	ReleaseWheelBrakes();
	// Drive on the main wheels whenever they are planted, as the differential
	// mode does, side by side: a side whose main wheel is off the ground hands
	// its drive to that side's fallback wheels (rammp::curb::drive_roles).
	TArray<rammp::curb::DriveWheel, TInlineAllocator<8>> Roles;
	TArray<bool, TInlineAllocator<8>>					Driven;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		rammp::curb::DriveWheel& W = Roles.AddDefaulted_GetRef();
		W.role = RammsCurb::ToLib(Legs[i].Drive);
		W.plus_y = IsPlusY(Legs[i]);
		W.planted = IsLegPlanted(i);
	}
	Driven.Init(false, Legs.Num());
	rammp::curb::drive_roles(RammsCurb::ToLib(Roles), RammsCurb::ToLib(Driven));
	// The per-wheel gait drives its fallback wheels as well whenever they carry
	// (ramms.Curb.DriveAllWheels; or on a slope only): every wheel on the ground
	// keeps its authority, and none is left to roll free -- on a slope the main
	// wheels alone may not carry enough of the robot's weight to hold it there,
	// and a wheel already driven takes the load at once when a main wheel
	// lifts.
	if (bPerWheelCrossing && (bSlopedDrive || CVarRammsCurbDriveAllWheels.GetValueOnGameThread() != 0))
	{
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			Driven[i] = Driven[i] || (Legs[i].Drive == ERammsCurbWheelDrive::Fallback && Roles[i].planted);
		}
	}
	// The per-wheel gait spins a lifted wheel that has a motor at its ground
	// speed, so that it lands without a jolt (it carries nothing up there).
	if (bPerWheelCrossing && Tuning.bPrespinLiftedWheels)
	{
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			Driven[i] = Driven[i] || (Legs[i].Drive != ERammsCurbWheelDrive::Passive && !Roles[i].planted && LegState[i].bHasWorld);
		}
	}
	const bool bCarrierTerm = CVarRammsCurbCarrierSpin.GetValueOnGameThread() != 0;
	const int32 FeedMode = CVarRammsCurbKinematicWheelFeed.GetValueOnGameThread();
	const bool	bFollowLegs = CVarRammsCurbWheelFollow.GetValueOnGameThread() != 0;
	// Sideways only through wheels on both sides that roll partly sideways and
	// carry -- through one side alone it would turn the robot -- and only with
	// no main wheel carrying: a main wheel's tread holds the robot sideways
	// itself, and pushing against it would scrub (and wind the integral up).
	{
		bool bSide[2] = { false, false };
		bool bMainCarries = false;
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			const double Dy = FMath::Sin(FMath::DegreesToRadians(Legs[i].Wheel.RollDirectionDeg));
			bMainCarries = bMainCarries || (Legs[i].Drive == ERammsCurbWheelDrive::Main && Roles[i].planted);
			if (Driven[i] && Roles[i].planted && FMath::Abs(Dy) > LateralAuthorityShare)
			{
				bSide[Roles[i].plus_y ? 0 : 1] = true;
			}
		}
		bLateralDriven = bSide[0] && bSide[1] && !bMainCarries;
	}
	const double Sideways = bLateralDriven ? Lateral : 0.0;
	// (ramms.Curb.GravityFeed: see the switch.) Gravity's pull along the
	// ground, each straight-rolling driven wheel's share (N*m), fed forward on
	// its speed loop. Standing across a slope, the wheels that hold the robot
	// sideways hold it where they stand, and the pull acts at the centre of
	// mass: ahead of or behind those wheels it turns the robot about them,
	// more as they walk away from under it.
	TArray<float, TInlineAllocator<8>> GravityFeed;
	GravityFeed.Init(0.0f, Legs.Num());
	const int32 GravityMode = CVarRammsCurbGravityFeed.GetValueOnGameThread();
	if (GravityMode != 0 && bPerWheelCrossing && ActiveTerrain.bValid)
	{
		TArray<FName, TInlineAllocator<8>> Motors;
		for (const FRammsCurbLeg& Leg : Legs)
		{
			Motors.Add(Leg.Wheel.MotorId);
		}
		FRammsGroundSupport Support;
		if (Base->GetGroundSupport(Motors, 0.1f, Support) && Support.Wheels.Num() == Legs.Num())
		{
			TArray<RammsDrive::FSupportWheel, TInlineAllocator<8>> Wheels;
			for (int32 i = 0; i < Legs.Num(); ++i)
			{
				RammsDrive::FSupportWheel& W = Wheels.AddDefaulted_GetRef();
				const FRammsWheelGround&   G = Support.Wheels[i];
				W.Point = G.Point;
				W.NormalForceN = G.bBearing ? G.NormalForceN : 0.0;
				W.Gradient = (ActiveTerrain.DistancePastEdge(FVector2D(G.Point.X, G.Point.Y)) < 0.0 ? ActiveTerrain.Near : ActiveTerrain.Far).Gradient;
				// (A wheel that rolls partly sideways is left to its loop.)
				const bool bAhead = FMath::Abs(FMath::Sin(FMath::DegreesToRadians(Legs[i].Wheel.RollDirectionDeg))) < 0.2;
				W.bDriven = Driven[i] && Roles[i].planted && bAhead;
				W.bHoldsSideways = Legs[i].Drive == ERammsCurbWheelDrive::Main;
			}
			TArray<double> Forces;
			if (GravityMode >= 3)
			{
				// From the mass: the pull at the centre of mass about where the
				// wheels that hold sideways stand (their middle, not their loads'
				// centre, which swings as the robot rocks), on the surface under them.
				TArray<FVector, TInlineAllocator<8>> Points;
				TArray<int32, TInlineAllocator<8>>	 Index;
				FVector								 HeldAt = FVector::ZeroVector;
				FVector2D							 Gradient = FVector2D::ZeroVector;
				int32								 NumHolding = 0;
				for (int32 i = 0; i < Legs.Num(); ++i)
				{
					if (Wheels[i].bHoldsSideways && Roles[i].planted && Support.Wheels[i].bBearing)
					{
						HeldAt += Wheels[i].Point;
						Gradient += Wheels[i].Gradient;
						++NumHolding;
					}
					if (Wheels[i].bDriven && Support.Wheels[i].bBearing)
					{
						Points.Add(Wheels[i].Point);
						Index.Add(i);
					}
				}
				Forces.Init(0.0, Legs.Num());
				if (NumHolding > 0)
				{
					TArray<double> Turn;
					RammsDrive::GravityTurnForces(Points, HeldAt / NumHolding, Support.CentreOfMass, Support.MassKg, Gradient / NumHolding, ChassisAxisX, Turn);
					for (int32 k = 0; k < Index.Num(); ++k)
					{
						Forces[Index[k]] = Turn[k];
					}
				}
			}
			else
			{
				RammsDrive::GravityWheelForces(Wheels, ChassisAxisX, Forces, /*bAlong=*/GravityMode == 1);
			}
			for (int32 i = 0; i < Legs.Num(); ++i)
			{
				// Within what the tyre grips, where its friction is known.
				double Force = Forces[i];
				if (Support.Wheels[i].Friction > 0.0f)
				{
					const double Most = Support.Wheels[i].Friction * Wheels[i].NormalForceN;
					Force = FMath::Clamp(Force, -Most, Most);
				}
				GravityFeed[i] = static_cast<float>(Force * Legs[i].WheelRadiusCm / 100.0);
			}
		}
	}
	int32 NumFollowed = 0, NumDriven = 0;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		const FLegState&	 State = LegState[i];
		const bool			 bDriven = Driven[i];
		if (!bDriven)
		{
			// Rolling free: no speed loop, no torque.
			Base->ClearMotorVelocityCommand(Leg.Wheel.MotorId);
			Base->SetMotorCommand(Leg.Wheel.MotorId, 0.0f);
			continue;
		}
		const rammp::curb::WheelFeed* Feed = Drive && rammp::has(Drive->feeds, i) ? &Drive->feeds[i] : nullptr;
		const double				 Theta = FMath::DegreesToRadians(Leg.Wheel.RollDirectionDeg);
		const double				 Dx = FMath::Cos(Theta);
		const double				 Dy = FMath::Sin(Theta);
		// The wheel's centre moves over the ground at the chassis speed plus
		// however fast its leg carries it fore/aft; a wheel that does not roll
		// along with its leg drags the robot instead. And the motor turns the
		// wheel relative to the link it hangs from: when that link turns too --
		// a 5-bar's as it walks the wheel fore/aft, a swing arm's as it lifts --
		// the wheel's turn over the ground is the sum of the two, so the link's
		// share comes off the joint's.
		// Where the wheel's speed loop can follow its leg itself it does, every
		// physics step, and the command carries nothing for the leg
		// (ramms.Curb.WheelFollow). Elsewhere the leg's part is in the command:
		// as measured over the tick gone, brought up to the tick to come
		// (rammp::curb::wheel_leg_part; ramms.Curb.KinematicWheelFeed).
		// A carrying wheel takes the speed trim too (what its speed loop needs to
		// carry the robot's load at the speed asked); a lifted one spun up to
		// land goes at the ground speed alone.
		// (The per-wheel gait's wheels only, which it was measured on: the older
		// per-axle crossings command their wheels as they always did.)
		const bool					   bFollowed = bFollowLegs && bPerWheelCrossing && Base->CanFollowMotorLeg(Leg.Wheel.MotorId);
		const rammp::curb::WheelLegPart LegPart = rammp::curb::wheel_leg_part(Feed, FeedMode, bCarrierTerm, bFollowed);
		const double					Vx = Speed + (Roles[i].planted ? Trim : 0.0f) + LegPart.leg_x_rate;
		// A wheel rolling partly sideways (an omni hub turned off the heading)
		// moves the chassis sideways too: it is asked the sideways speed.
		const double Ground = Dx * Vx + Dy * Sideways + YawRate * (State.MeasuredX * Dy - Leg.Wheel.Position.Y * Dx);
		double		 Rate = Ground / FMath::Max(Leg.WheelRadiusCm, 0.1f);
		Rate -= LegPart.carrier_rate;
		Base->SetMotorVelocityCommand(Leg.Wheel.MotorId, static_cast<float>(Leg.Wheel.bInvert ? -Rate : Rate));
		++NumDriven;
		if (bFollowed)
		{
			Base->SetMotorVelocityLegFollow(Leg.Wheel.MotorId, Leg.WheelRadiusCm);
			++NumFollowed;
		}
		if (GravityFeed[i] != 0.0f)
		{
			Base->SetMotorVelocityFeedForward(Leg.Wheel.MotorId, Leg.Wheel.bInvert ? -GravityFeed[i] : GravityFeed[i]);
		}
	}
	bWheelsDriven = true;
	// (Said once, and again if it changes: which way the wheels are told of their legs.)
	if (NumDriven > 0 && (WheelsFollowingLegs < 0 || (WheelsFollowingLegs > 0) != (NumFollowed > 0)))
	{
		const FString Line = NumFollowed > 0
			? FString::Printf(TEXT("t=%5.2fs the driven wheels' speed loops follow their own legs (%d of %d)"), Elapsed, NumFollowed, NumDriven)
			: FString::Printf(TEXT("t=%5.2fs the driven wheels are told their legs' motion once a tick (%s)"), Elapsed,
				  !bFollowLegs ? TEXT("ramms.Curb.WheelFollow 0") : (bPerWheelCrossing ? TEXT("their loops cannot follow them") : TEXT("not the per-wheel gait")));
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	}
	if (NumDriven > 0)
	{
		WheelsFollowingLegs = NumFollowed;
	}
}

float URammsCurbNegotiationController::PerWheelSteering(float DeltaTime, double TrimCapCmS)
{
	// The speed trim: the chassis' measured speed against its command as it
	// can follow it (the command through the chassis' lag and the speed
	// window's).
	const bool	 bValid = Telemetry && Telemetry->motion.is_full();
	// (In the way the robot goes: backing out, all of it with its sign changed.)
	const double Going = Way(), Commanded = Going * DriveSpeed;
	SpeedTrim *= Going;
	const double Followed = rammp::curb::speed_follow_step(TrimFollowA, TrimFollowB, Commanded, DeltaTime);
	// On a grade only: the surface under any of the wheels (the steepest), along
	// the heading -- the wheels that drive may stand on one surface while the
	// chassis origin is over the other.
	const FVector2D H = FVector2D(Heading.X, Heading.Y).GetSafeNormal();
	double			Along = 0.0, Any = 0.0;
	for (const FLegState& State : LegState)
	{
		if (State.bHasWorld)
		{
			const FVector2D XY(State.WheelWorld.X, State.WheelWorld.Y);
			const FVector2D Grad = (ActiveTerrain.DistancePastEdge(XY) < 0.0 ? ActiveTerrain.Near : ActiveTerrain.Far).Gradient;
			Along = FMath::Max(Along, FMath::Abs(FVector2D::DotProduct(Grad, H)));
			Any = FMath::Max(Any, Grad.Size());
		}
	}
	const double Steep = FMath::Tan(FMath::DegreesToRadians(rammp::curb::kSpeedTrimGradeDeg));
	const bool	 bOnGrade = Along > Steep;
	bSlopedDrive = Any > Steep && CVarRammsCurbSlopeFallbackDrive.GetValueOnGameThread() != 0;
	if (CVarRammsCurbSpeedTrim.GetValueOnGameThread() != 0)
	{
		const double Measured = bValid ? Going * Telemetry->motion.get_speed() : 0.0;
		// (Development, ramms.Curb.SpeedTrimLevel: on level ground too, where the
		// chassis also runs short of its command at low speeds; bounded there,
		// a larger trim from a grade fading down to the bound.)
		const bool bTrimLevel = CVarRammsCurbSpeedTrimLevel.GetValueOnGameThread() != 0;
		SpeedTrim = rammp::curb::speed_trim_step(SpeedTrim, Commanded, Followed, Measured, bValid, bOnGrade || bTrimLevel, DeltaTime);
		if (bTrimLevel && !bOnGrade && FMath::Abs(SpeedTrim) > rammp::curb::kSpeedTrimLevelMaxCmS)
		{
			SpeedTrim = FMath::Sign(SpeedTrim)
				* FMath::Max(rammp::curb::kSpeedTrimLevelMaxCmS, FMath::Abs(SpeedTrim) * FMath::Exp(-DeltaTime / rammp::curb::kSpeedTrimFadeSeconds));
		}
		// The trim carries a grade's load at the speed asked; it does not take the
		// chassis past the hard braking cap: running faster than that, the trim
		// forward goes.
		if (bValid)
		{
			SpeedTrim = rammp::curb::speed_trim_under_cap(SpeedTrim, Measured, Commanded, TrimCapCmS);
		}
	}
	else
	{
		SpeedTrim = 0.0;
	}
	SpeedTrim *= Going;
	// The cross-track correction: the heading held turned back towards the line
	// the crossing began on, by how far the chassis has drifted off it sideways.
	// Sideways is square to the line (the heading held), on the side of the
	// chassis' own +Y (the legs' frame the wheels are driven in) -- not the
	// chassis' +Y itself, which turns with the robot's yaw and over a few
	// metres would read the travel as an offset.
	FVector2D Side(-H.Y, H.X);
	if (FVector2D::DotProduct(Side, FVector2D(ChassisAxisY.X, ChassisAxisY.Y)) < 0.0)
	{
		Side = -Side;
	}
	CrossTrackCm = FVector2D::DotProduct(ChassisOriginXY - CrossTrackOrigin, Side);
	// (Rolling backward the heading takes it back to the line the other way round.)
	CrossTrackSteerRad = Going * rammp::curb::cross_track_steer(CrossTrackCm, Tuning.CrossTrackGainDegPerCm, Tuning.MaxCrossTrackSteerDeg);
	// And, where the robot has wheels that roll it sideways (bLateralDriven,
	// as of the last tick's drive roles), a sideways speed back onto the line.
	LateralCmd = Tuning.CrossTrackGainDegPerCm > 0.0f && CVarRammsCurbSideways.GetValueOnGameThread() != 0
		? rammp::curb::lateral_speed(LateralTrim, CrossTrackCm, bLateralDriven, DeltaTime)
		: 0.0;
	MaxAbsSpeedTrim = FMath::Max(MaxAbsSpeedTrim, FMath::Abs(SpeedTrim));
	MaxAbsCrossTrackCm = FMath::Max(MaxAbsCrossTrackCm, FMath::Abs(CrossTrackCm));
	return static_cast<float>(Tuning.HeadingGain * (HeadingErrorRad + CrossTrackSteerRad));
}

bool URammsCurbNegotiationController::DrivesFallbackWheels(FName ModeId) const
{
	const AActor* Owner = GetOwner();
	if (!Owner || ModeId.IsNone())
	{
		return false;
	}
	for (UActorComponent* Component : Owner->GetComponents())
	{
		const IRammsDriveMode* Mode = Cast<IRammsDriveMode>(Component);
		if (Mode && Mode->GetDriveModeId() == ModeId && Component->IsA<URammsHolonomicDriveController>())
		{
			return true;
		}
	}
	return false;
}

void URammsCurbNegotiationController::BeginHandOverHold(FName ModeId)
{
	HandOverWheels.Reset();
	bHandOverHold = false;
	HandOverModeId = ModeId;
	if (CVarRammsCurbHandOverOmniHold.GetValueOnGameThread() == 0 || !bPerWheelCrossing || ModeId.IsNone())
	{
		return;
	}
	// A mode that drives the omni wheels itself (the holonomic one) holds them;
	// the others leave them to roll.
	if (DrivesFallbackWheels(ModeId))
	{
		return;
	}
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		if (Legs[i].Drive == ERammsCurbWheelDrive::Fallback && !Legs[i].Wheel.MotorId.IsNone())
		{
			HandOverWheels.Add(i);
		}
	}
	if (HandOverWheels.Num() == 0)
	{
		return;
	}
	bHandOverHold = true;
	bHandOverBraked = false;
	HandOverElapsed = HandOverSettledFor = HandOverTrackedFor = 0.0;
	const FString Line = FString::Printf(TEXT("t=%5.2fs the hand-over: %d fallback wheel(s) held -- braked while '%s' asks no motion, else driven "
											  "with its wheels -- until the robot settles or the main wheels have it"),
		Elapsed, HandOverWheels.Num(), *ModeId.ToString());
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	StepHandOverHold(0.0f);
}

void URammsCurbNegotiationController::EndHandOverHold(const TCHAR* Why, bool bLeaveCommands)
{
	if (!bHandOverHold)
	{
		return;
	}
	bHandOverHold = false;
	if (URammsRobotBaseComponent* Base = EnsureBase())
	{
		for (const int32 i : HandOverWheels)
		{
			const FName Motor = Legs[i].Wheel.MotorId;
			// (Leaving the commands, the brakes only if the hold has them on: any
			// other brake there now is the new mode's.)
			if (!bLeaveCommands || bHandOverBraked)
			{
				Base->SetMotorBrake(Motor, false);
			}
			if (!bLeaveCommands)
			{
				Base->ClearMotorVelocityCommand(Motor);
				Base->SetMotorCommand(Motor, 0.0f);
			}
		}
	}
	bHandOverBraked = false;
	const FString Line = FString::Printf(TEXT("t=%5.2fs the hand-over: the fallback wheels let go after %.2f s (%s)"), Elapsed, HandOverElapsed, Why);
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	HandOverWheels.Reset();
}

void URammsCurbNegotiationController::StepHandOverHold(float DeltaTime)
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!bHandOverHold || !Base)
	{
		return;
	}
	if (bDriveModeActive)
	{
		// A crossing has the wheels again.
		EndHandOverHold(TEXT("the curb mode selected again"));
		return;
	}
	// Another mode has the robot now (switched outside the selector, which ends
	// the hold as it stands this mode down). (None while the hand-back's own
	// switch is still pending: the selector reports the outgoing mode until it
	// completes.) One that drives the fallback wheels has its own commands on
	// them; any other leaves the hold's, so they are cleared.
	const FName ActiveNow = OtherActiveModeId();
	if (!ActiveNow.IsNone() && ActiveNow != HandOverModeId)
	{
		EndHandOverHold(TEXT("another drive mode was selected"), /*bLeaveCommands=*/DrivesFallbackWheels(ActiveNow));
		return;
	}
	HandOverElapsed += DeltaTime;
	// The motion the mode asks of its own (main) wheels: the chassis' forward
	// speed and turn rate their speed commands make (each wheel's ground speed
	// is the forward speed less the turn rate times its offset across).
	double SumW = 0.0, SumWY = 0.0, SumWYY = 0.0, SumV = 0.0, SumVY = 0.0;
	int32  Mains = 0, Commanded = 0, Tracking = 0;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		if (Leg.Drive != ERammsCurbWheelDrive::Main)
		{
			continue;
		}
		++Mains;
		float Cmd = 0.0f;
		if (!Base->GetMotorVelocityCommand(Leg.Wheel.MotorId, Cmd))
		{
			continue;
		}
		++Commanded;
		const double Sign = Leg.Wheel.bInvert ? -1.0 : 1.0;
		const double V = Sign * Cmd * Leg.WheelRadiusCm;
		const double Y = Leg.Wheel.Position.Y;
		SumW += 1.0;
		SumWY += Y;
		SumWYY += Y * Y;
		SumV += V;
		SumVY += V * Y;
		Tracking += FMath::Abs(Base->GetMotorVelocity(Leg.Wheel.MotorId) - Cmd) <= HandOverTrackRadS ? 1 : 0;
	}
	// Least squares for V = Vx - Yaw * Y over the commanded main wheels.
	double Vx = 0.0, Yaw = 0.0;
	if (SumW > 0.0)
	{
		const double Det = SumW * SumWYY - SumWY * SumWY;
		if (FMath::Abs(Det) > 1e-6)
		{
			Vx = (SumV * SumWYY - SumVY * SumWY) / Det;
			Yaw = -(SumW * SumVY - SumWY * SumV) / Det;
		}
		else
		{
			Vx = SumV / SumW;
		}
	}
	const double				   Moving = Telemetry && Telemetry->motion.is_full() ? FMath::Abs(Telemetry->motion.get_speed()) : 0.0;
	const URammsDriveModeSelector* Selector = GetOwner() ? GetOwner()->FindComponentByClass<URammsDriveModeSelector>() : nullptr;
	// A mode that is not asking its wheels a speed while the robot still rolls
	// (braking it to rest on its own hold) gives the held wheels no motion to
	// roll with: braked they would drag it round, and rolled at the measured
	// speed -- which lags a hard stop -- they braked with it at their limit
	// and turned the robot further on a cross slope. They roll free until it
	// is still (braked then).
	const bool bModeBraking = Commanded == 0 && Moving >= rammp::curb::kStopSpeedCmS;
	// Let go: settled, or the main wheels have the robot (on their commands for
	// a moment, the stance change done), or after the longest the hold may run.
	const bool bStanceDone = !Selector || !Selector->IsSwitchingMode();
	HandOverSettledFor = Moving < rammp::curb::kStopSpeedCmS && FMath::Abs(Vx) < rammp::curb::kStopSpeedCmS ? HandOverSettledFor + DeltaTime : 0.0;
	HandOverTrackedFor = bStanceDone && Mains > 0 && Commanded == Mains && Tracking == Mains ? HandOverTrackedFor + DeltaTime : 0.0;
	if (HandOverSettledFor >= HandOverSettleSeconds)
	{
		EndHandOverHold(TEXT("the robot settled"));
		return;
	}
	if (HandOverTrackedFor >= HandOverTrackSeconds)
	{
		EndHandOverHold(TEXT("the main wheels carry on their commands"));
		return;
	}
	if (HandOverElapsed >= HandOverHoldMaxSeconds)
	{
		EndHandOverHold(TEXT("the longest the hold runs"));
		return;
	}
	// Held: braked while the robot is still and the mode asks no motion, else
	// rolled at the speed its wheels are asked, or the robot moves (a held
	// wheel that did not roll would drag the robot).
	const bool bStill = FMath::Abs(Vx) < rammp::curb::kStopSpeedCmS && FMath::Abs(Yaw) < 0.01 && Moving < rammp::curb::kStopSpeedCmS;
	for (const int32 i : HandOverWheels)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		const FName			 Motor = Leg.Wheel.MotorId;
		if (bModeBraking)
		{
			Base->SetMotorBrake(Motor, false);
			Base->ClearMotorVelocityCommand(Motor);
			Base->SetMotorCommand(Motor, 0.0f);
			continue;
		}
		if (bStill && Base->SetMotorBrake(Motor, true))
		{
			// The brake alone: no torque of its own.
			Base->SetMotorCommand(Motor, 0.0f);
			continue;
		}
		Base->SetMotorBrake(Motor, false);
		const double Theta = FMath::DegreesToRadians(Leg.Wheel.RollDirectionDeg);
		const double Dx = FMath::Cos(Theta);
		const double Dy = FMath::Sin(Theta);
		const double X = LegState.IsValidIndex(i) ? LegState[i].MeasuredX : 0.0;
		const double Ground = bStill ? 0.0 : Dx * Vx + Yaw * (X * Dy - Leg.Wheel.Position.Y * Dx);
		const double Rate = Ground / FMath::Max(Leg.WheelRadiusCm, 0.1f);
		Base->SetMotorVelocityCommand(Motor, static_cast<float>(Leg.Wheel.bInvert ? -Rate : Rate));
	}
	bHandOverBraked = bStill;
}

void URammsCurbNegotiationController::StopWheels(bool bRelease)
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base)
	{
		return;
	}
	if (!bRelease)
	{
		// Braked: every wheel held where it stands (HoldWheels), each tick from
		// here until the wheels are driven or let go.
		HoldWheels();
		return;
	}
	bHoldingWheels = false;
	ReleaseWheelBrakes();
	for (const FRammsCurbLeg& Leg : Legs)
	{
		Base->ClearMotorVelocityCommand(Leg.Wheel.MotorId);
		Base->SetMotorCommand(Leg.Wheel.MotorId, 0.0f);
	}
	bWheelsDriven = false;
}

void URammsCurbNegotiationController::HoldWheels()
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base)
	{
		return;
	}
	// Latched afresh where they are: braked again only once at rest.
	ReleaseWheelBrakes();
	WheelHoldAngles.SetNum(Legs.Num());
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		WheelHoldAngles[i] = Legs[i].Wheel.MotorId.IsNone() ? 0.0 : Base->GetMotorValue(Legs[i].Wheel.MotorId);
	}
	bHoldingWheels = true;
	StepWheelHold();
}

void URammsCurbNegotiationController::ReleaseWheelBrakes()
{
	if (URammsRobotBaseComponent* Base = EnsureBase())
	{
		RammsDrive::ReleaseBrakes(*Base, BrakedWheels);
	}
	BrakedWheels.Reset();
}

void URammsCurbNegotiationController::StepWheelHold()
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base || !bHoldingWheels)
	{
		return;
	}
	// At rest, the wheels' brakes take the robot where they have them -- an omni
	// wheel's speed loop gives way to a slope's pull across its hub, and three
	// braked corners turned off the heading hold it in place and heading. A
	// brake that lets the robot move hands it back to the speed loops, from
	// where it is.
	const bool	 bMeasured = Telemetry && Telemetry->motion.is_full();
	const double Moving = bMeasured ? FMath::Abs(Telemetry->motion.get_speed()) : 0.0;
	if (BrakedWheels.Num() > 0 && Moving > RammsDrive::BrakeSlipCmS)
	{
		ReleaseWheelBrakes();
		for (int32 i = 0; i < Legs.Num() && i < WheelHoldAngles.Num(); ++i)
		{
			WheelHoldAngles[i] = Legs[i].Wheel.MotorId.IsNone() ? 0.0 : Base->GetMotorValue(Legs[i].Wheel.MotorId);
		}
	}
	else if (BrakedWheels.Num() == 0 && bMeasured && Moving < RammsDrive::BrakeAtRestCmS && CVarRammsCurbHoldBrakes.GetValueOnGameThread() != 0)
	{
		TArray<FName, TInlineAllocator<8>> Motors;
		for (const FRammsCurbLeg& Leg : Legs)
		{
			Motors.Add(Leg.Wheel.MotorId);
		}
		RammsDrive::EngageBrakes(*Base, Motors, BrakedWheels);
	}
	// Every other wheel's speed loop asked back towards the angle it was
	// latched at (the loop's integral carries a slope's pull), in the motor's
	// own sense. A backend that reports no angle reads 0 throughout: the wheel
	// is held at rate 0, braked.
	for (int32 i = 0; i < Legs.Num() && i < WheelHoldAngles.Num(); ++i)
	{
		const FName Motor = Legs[i].Wheel.MotorId;
		if (Motor.IsNone() || BrakedWheels.Contains(Motor))
		{
			continue;
		}
		RammsDrive::FWheelHold Hold;
		Hold.Latch(WheelHoldAngles[i]);
		Base->SetMotorVelocityCommand(Motor, static_cast<float>(Hold.Rate(Base->GetMotorValue(Motor))));
	}
	bWheelsDriven = true;
}

IRammsDriveMode* URammsCurbNegotiationController::FindDriveMode(FName ModeId) const
{
	const AActor* Owner = GetOwner();
	if (!Owner || ModeId.IsNone())
	{
		return nullptr;
	}
	for (UActorComponent* Component : Owner->GetComponents())
	{
		IRammsDriveMode* Mode = Cast<IRammsDriveMode>(Component);
		if (Mode && Mode->GetDriveModeId() == ModeId)
		{
			return Mode;
		}
	}
	return nullptr;
}

bool URammsCurbNegotiationController::BuildFinishStance(rammp::curb::FinishStance& Out) const
{
	Out = rammp::curb::FinishStance();
	if (CVarRammsCurbFinishInStance.GetValueOnGameThread() == 0)
	{
		return false;
	}
	// The mode the crossing is set to hand back to: the one it came from, else
	// the fallback (on a slope that one does not hold still on, the end may hand
	// to a holding mode first -- HandBackModeId -- whose stance change then
	// takes the robot on from this one). Planned before the crossing records
	// the mode it came from (StartCrossingCommon): the one that has the robot
	// now, where another does (a re-plan or a retry, with this one in control,
	// keeps the recorded one).
	const FName Active = OtherActiveModeId();
	FName		Next = !ReturnModeId.IsNone() ? ReturnModeId : (!Active.IsNone() ? Active : PreviousModeId);
	if (Next.IsNone() || Next == GetDriveModeId())
	{
		Next = FallbackModeId();
	}
	const IRammsDriveMode* Mode = FindDriveMode(Next);
	FRammsDriveStance	   Stance;
	if (!Mode || !Mode->GetRequiredStance(Stance) || Stance.IsEmpty())
	{
		return false;
	}
	auto TargetOf = [&Stance](FName MotorId, double& OutValue) {
		for (const FRammsStanceMotorTarget& T : Stance.MotorTargets)
		{
			if (!MotorId.IsNone() && T.MotorId == MotorId)
			{
				OutValue = T.Target;
				return true;
			}
		}
		return false;
	};
	// Each leg where the stance holds it (the chassis frame, cm): a corner from
	// its crank's target, a 5-bar from the stance's linkage pose (or where it
	// is), and its wheel's bottom there.
	const int32	   N = Legs.Num();
	TArray<double> Z, Bottom;
	TArray<uint8>  Known;
	Z.Init(0.0, N);
	Bottom.Init(0.0, N);
	Known.Init(0, N);
	double Lowest = TNumericLimits<double>::Max();
	for (int32 i = 0; i < N; ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		const FLegState&	 State = LegState[i];
		double				 LegZ = 0.0;
		if (Leg.Kind == ERammsCurbLegKind::FourBar)
		{
			double Crank = 0.0;
			if (!TargetOf(Leg.FourBar.CrankMotor, Crank))
			{
				continue;
			}
			bool			bValid = false;
			const FVector2D C = URamms4BarKinematics::ComputeWheelCenter(Leg.FourBar, static_cast<float>(Crank), bValid);
			if (!bValid)
			{
				continue;
			}
			LegZ = C.Y;
		}
		else if (State.FiveBar)
		{
			LegZ = Stance.bHasLinkageHeight ? Stance.LinkageHeightCm : State.CmdZ;
		}
		else
		{
			continue;
		}
		Z[i] = LegZ;
		Bottom[i] = LegZ - Leg.WheelRadiusCm;
		Known[i] = 1;
		Lowest = FMath::Min(Lowest, Bottom[i]);
	}
	if (Lowest == TNumericLimits<double>::Max())
	{
		return false;
	}
	// The wheels the stance carries the robot on are its lowest (its stances
	// stand level); a wheel whose bottom sits FinishStanceLiftedCm or more over
	// theirs is off the ground in it.
	constexpr double LiftedCm = 1.5;
	Out.lift.assign(N, 0);
	Out.lift_z.assign(N, 0.0);
	int32 NumLifted = 0;
	for (int32 i = 0; i < N; ++i)
	{
		if (Known[i] && Bottom[i] - Lowest >= LiftedCm)
		{
			Out.lift[i] = 1;
			Out.lift_z[i] = Z[i];
			++NumLifted;
		}
	}
	if (NumLifted == N)
	{
		return false;
	}
	if (Stance.bHasLinkageTranslation)
	{
		Out.has_centre_x = true;
		Out.centre_x = Stance.LinkageTranslationCm;
	}
	// The seat's pivot where the rider had it (Seat.bRestoreRiderSeat: where the hand-back takes it, within that mode's
	// limit), else where the stance's 5-bar motor targets put it.
	TArray<FRammsStanceMotorTarget> RiderTargets;
	FVector2D						RiderPivot;
	if (Seat.IsSet() && RiderSeatTargets(Next, RiderTargets, &RiderPivot))
	{
		Out.has_seat_x = true;
		Out.seat_x = RiderPivot.X;
	}
	else if (Seat.IsSet())
	{
		double A = 0.0, B = 0.0;
		if (TargetOf(Seat.Linkage.ProximalMotorA, A) && TargetOf(Seat.Linkage.ProximalMotorB, B))
		{
			const rammp::curb::SeatPose Pose = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), rammp::Vec2d(A, B));
			if (Pose.valid)
			{
				Out.has_seat_x = true;
				Out.seat_x = Pose.pivot.x();
			}
		}
	}
	Out.valid = true;
	return true;
}

bool URammsCurbNegotiationController::GetHandOverStanceTargets(FName IncomingModeId, TArray<FRammsStanceMotorTarget>& OutTargets) const
{
	if (HandOverSeatMode.IsNone() || IncomingModeId != HandOverSeatMode || HandOverSeatTargets.Num() == 0)
	{
		return false;
	}
	OutTargets = HandOverSeatTargets;
	bHandOverSeatTaken = true;
	return true;
}

bool URammsCurbNegotiationController::ModeHoldsStill(FName ModeId) const
{
	const IRammsDriveMode* Mode = FindDriveMode(ModeId);
	return Mode && Mode->HoldsRobotStill();
}

FName URammsCurbNegotiationController::HoldingModeId() const
{
	const AActor* Owner = GetOwner();
	if (!Owner)
	{
		return NAME_None;
	}
	// In the selector's order where there is one.
	if (const URammsDriveModeSelector* Selector = Owner->FindComponentByClass<URammsDriveModeSelector>())
	{
		for (const FName Id : Selector->GetAvailableModeIds())
		{
			if (Id != GetDriveModeId() && ModeHoldsStill(Id))
			{
				return Id;
			}
		}
		return NAME_None;
	}
	for (UActorComponent* Component : Owner->GetComponents())
	{
		const IRammsDriveMode* Mode = Cast<IRammsDriveMode>(Component);
		if (Mode && Mode != this && Mode->HoldsRobotStill())
		{
			return Mode->GetDriveModeId();
		}
	}
	return NAME_None;
}

FName URammsCurbNegotiationController::HandBackModeId(FString& OutNote) const
{
	OutNote.Reset();
	FName Next = !ReturnModeId.IsNone() ? ReturnModeId : PreviousModeId;
	if (Next.IsNone() || Next == GetDriveModeId())
	{
		Next = FallbackModeId();
	}
	if (Next.IsNone())
	{
		return Next;
	}
	// The ground under the robot: the plane the chassis stands over.
	double Slope = 0.0;
	if (ActiveTerrain.bValid)
	{
		const bool bFar = ActiveTerrain.DistancePastEdge(ChassisOriginXY) >= 0.0;
		Slope = (bFar ? ActiveTerrain.Far : ActiveTerrain.Near).SlopeDeg();
	}
	if (Slope <= HandBackLevelDeg || ModeHoldsStill(Next))
	{
		return Next;
	}
	const FName Holding = HoldingModeId();
	if (!Holding.IsNone())
	{
		OutNote = FString::Printf(TEXT("'%s' does not hold the robot still on this %.1f deg slope: handing back to '%s', which does"),
			*Next.ToString(), Slope, *Holding.ToString());
		return Holding;
	}
	OutNote = FString::Printf(TEXT("no drive mode holds the robot still on this %.1f deg slope ('%s' does not): held here, every wheel held, "
								   "until another mode is selected"),
		Slope, *Next.ToString());
	return NAME_None;
}

FVector2D URammsCurbNegotiationController::GroundAttitudeDeg(const FRammsCurbPlane& Plane) const
{
	// Standing on Plane facing as the chassis does now: nose up by the plane's
	// rise along the heading, its +Y side up by its rise across it.
	const FVector2D Ahead = FVector2D(ChassisAxisX.X, ChassisAxisX.Y).GetSafeNormal();
	const FVector2D Side = FVector2D(ChassisAxisY.X, ChassisAxisY.Y).GetSafeNormal();
	return FVector2D(FMath::RadiansToDegrees(FMath::Atan(FVector2D::DotProduct(Plane.Gradient, Ahead))),
		FMath::RadiansToDegrees(FMath::Atan(FVector2D::DotProduct(Plane.Gradient, Side))));
}

float URammsCurbNegotiationController::GetStanceChangeMinSeconds() const
{
	if (!bDriveModeActive)
	{
		return 0.0f;
	}
	// From the attitude the base has now to the one a drive stance takes on the
	// ground under it -- the ground's, plus the stance's own tilt over the
	// ground it stood on as the crossing began -- where that is known: what
	// the stance ramp turns the base by with nothing levelling it.
	const bool	 bGroundKnown = bStanceAttitudeKnown && ActiveTerrain.bValid;
	const bool	 bFar = bGroundKnown && ActiveTerrain.DistancePastEdge(ChassisOriginXY) >= 0.0;
	const double GroundTurn = bGroundKnown
		? ((GroundAttitudeDeg(bFar ? ActiveTerrain.Far : ActiveTerrain.Near) + StanceAttitudeOverGround) - FVector2D(MeasuredPitchDeg, MeasuredRollDeg)).Size()
		: 0.0;
	FVector2D LeftDeg = FVector2D::ZeroVector;
	if (const URammsLevelAssistComponent* const LevelAssist = LevelAssistOf(*this); LevelAssist && LevelAssist->GetHandBackTurnDeg(LeftDeg))
	{
		// The level assist has the legs back and carries the pose's plane on as its offsets: the stance ramp no longer
		// turns the base to the ground's attitude. What it does still turn the base by is what of that plane the assist
		// could NOT take out of the legs' commands (a slope past what it may correct in that stance: the crossing's own
		// level reach is the larger). The ramp is timed for that turn, within the same tilt limits: nothing where the
		// whole plane was taken out.
		// (A level assist that took nothing back out at the hand-back, though it is on, falls through to the turn to the
		// ground's attitude below: the whole pose is then in the commands the ramp takes to the stance.)
		// And never for more than the turn to the ground's attitude, where that is known: levelled or not, the ramp
		// cannot turn the base further than that. What is left of a pose's plane says so only for a pose that IS a drive
		// stance with a plane on it. A crossing stopped part way (a fault, a simulation reset under it) hands back legs
		// wherever it had them; the plane fitted through those is tens of degrees and no turn of the base at all, and a
		// ramp timed for it took a quarter of a minute, with levelling (begun again from nothing) waiting for it.
		const double Turn = bGroundKnown ? FMath::Min(LeftDeg.Size(), GroundTurn) : LeftDeg.Size();
		return static_cast<float>(HandBackRampSpare * RammsDrive::StanceTurnSeconds(Turn, Tuning.TiltRateDegPerSec, Tuning.TiltAccelDegPerSec2));
	}
	if (!bGroundKnown)
	{
		return 0.0f;
	}
	// No faster than the base may turn (pitch and roll together, as a planned
	// tilt), on the selector's S-curve, with a little to spare for the legs'
	// geometry and lag.
	return static_cast<float>(HandBackRampSpare * RammsDrive::StanceTurnSeconds(GroundTurn, Tuning.TiltRateDegPerSec, Tuning.TiltAccelDegPerSec2));
}

bool URammsCurbNegotiationController::StepComplete() const
{
	const FStep& S = Steps[StepIndex];
	switch (S.Phase)
	{
		case ERammsCurbPhase::Approach:
			// Not with the far side still unconfirmed: the robot drives on in
			// its own stance and comes to rest at the commit point, which lies
			// at or beyond the approach's end. The level-in, which would raise
			// and walk the legs while it brakes (carrying the chassis on ahead
			// of its wheels), waits for the far side; once it is seen, a
			// level-in begun late slows the robot (LateLevelCap).
			return !bFarDepthPending && AxleProgress(ERammsCurbAxle::Front) >= S.ApproachTo;
		case ERammsCurbPhase::Advance:
			return AxleProgress(S.Axle) >= S.AdvanceTo;
		case ERammsCurbPhase::Settle:
			if (AxleProgress(S.Axle) < S.AdvanceTo)
			{
				return false;
			}
			break;
		default:
			break;
	}
	// The level-in's Prepare: no sooner than the front wheels reach where it
	// used to begin; and the base level within kLevelInToleranceDeg, which the
	// first lift waits for.
	if (S.GateTo > -TNumericLimits<float>::Max() && AxleProgress(S.Axle) < S.GateTo)
	{
		return false;
	}
	if (S.Phase == ERammsCurbPhase::Prepare && Level && !Level->levelled)
	{
		return false;
	}
	if (!FMath::IsNearlyEqual(BaseHeightCmd, S.BaseHeight, 1e-3f))
	{
		return false;
	}
	// A step that does not follow a corridor brings the chassis back to its
	// planned height first: the next lift's reach was planned there.
	if (!S.bFollowCorridor && !FMath::IsNearlyZero(CorridorShiftCmd, 1e-3f))
	{
		return false;
	}
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		// Each leg's command at the goal it ramped towards this tick: over the
		// terrain under its wheel, which moves as the robot does.
		if (!FMath::IsNearlyEqual(LegState[i].CmdZ, LegState[i].GoalZ, 1e-3f))
		{
			return false;
		}
		const float TargetX = S.LegX.IsValidIndex(i) ? S.LegX[i] : LegState[i].InitialX;
		if (LegState[i].FiveBar && !FMath::IsNearlyEqual(LegState[i].CmdX, TargetX, 1e-3f))
		{
			return false;
		}
	}
	return LegsSettled();
}

void URammsCurbNegotiationController::StepPlan(float DeltaTime)
{
	// The clocks and the pitch filter take every simulated second, so elapsed
	// time and the timeouts stay the physics' own; only the ramps are held to
	// MaxRampStep.
	FString Unmeasured;
	if (!MeasureThisTick(DeltaTime, Unmeasured))
	{
		// Every check below reads the measurement -- tilt, the step timeout,
		// where each leg is -- and skipping them would leave the wheels rolling
		// on at their last speed with nothing watching. Stop and hold, as a
		// tilt does.
		FaultHard(FString::Printf(TEXT("cannot measure the robot during %s: %s"), *Status, *Unmeasured));
		return;
	}
	if (DeltaTime < 0.0f)
	{
		return;
	}
	Elapsed += DeltaTime;
	StepElapsed += DeltaTime;
	const float RampStep = FMath::Min(DeltaTime, MaxRampStep);
	// Against the commands that stood over the time just simulated, before
	// this tick replaces them.
	const float LegError = AdvanceLegLag(DeltaTime);
	TrackLegRates(DeltaTime);
	const float PitchRad = FMath::DegreesToRadians(MeasuredPitchDeg);
	const float RollRad = FMath::DegreesToRadians(MeasuredRollDeg);
	FilteredPitchRad += (PitchRad - FilteredPitchRad) * FMath::Clamp(DeltaTime / 0.15f, 0.0f, 1.0f);
	SeatPitchRad += (PitchRad - SeatPitchRad) * FMath::Clamp(DeltaTime / SeatPitchFilterSeconds, 0.0f, 1.0f);
	StepSeatPitchRef(DeltaTime);
	FilteredRollRad += (RollRad - FilteredRollRad) * FMath::Clamp(DeltaTime / 0.15f, 0.0f, 1.0f);

	if (rammp::curb::over_max_tilt(MeasuredPitchDeg, MeasuredRollDeg, Tuning.MaxTiltDeg))
	{
		FaultHard(
			FString::Printf(TEXT("inclined %.1f deg (%.1f deg pitch / %.1f deg roll) during %s, over MaxTiltDeg %.1f"),
				rammp::curb::inclination_deg(MeasuredPitchDeg, MeasuredRollDeg), MeasuredPitchDeg, MeasuredRollDeg, *Status, Tuning.MaxTiltDeg));
		return;
	}
	const float Timeout = Phase == ERammsCurbPhase::Approach ? Tuning.ApproachTimeout : Tuning.StepTimeout;
	if (StepElapsed > Timeout)
	{
		FString Lagging;
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			const FLegState& State = LegState[i];
			if (FMath::Abs(State.MeasuredZ - State.CmdZ) > Tuning.SettleTolerance)
			{
				Lagging += FString::Printf(TEXT(" %s(%.1f vs %.1f)"), *Legs[i].Name.ToString(), State.MeasuredZ, State.CmdZ);
			}
			if (State.FiveBar && FMath::Abs(State.MeasuredX - State.CmdX) > Tuning.SettleTolerance)
			{
				Lagging += FString::Printf(TEXT(" %s(fore/aft %.1f vs %.1f)"), *Legs[i].Name.ToString(), State.MeasuredX, State.CmdX);
			}
		}
		// A level-in that never brought the base within kLevelInToleranceDeg
		// says so: the first lift waits for it.
		FString NotLevel;
		if (Phase == ERammsCurbPhase::Prepare && Level && !Level->levelled)
		{
			NotLevel = FString::Printf(TEXT("; not levelled in: the base is at %+.2f deg pitch, %+.2f deg roll (within %.1f needed)%s"),
				Level->filtered_attitude_deg.x(), Level->filtered_attitude_deg.y(), rammp::curb::kLevelInToleranceDeg,
				Level->attitude_active ? TEXT(", the attitude loop running") : TEXT(", the legs not yet on the terrain"));
		}
		Finish(ERammsCurbPhase::Faulted,
			FString::Printf(TEXT("%s took longer than %.0f s%s%s%s"), *Status, Timeout,
				Lagging.IsEmpty() ? TEXT("") : TEXT("; legs off target:"), *Lagging, *NotLevel));
		return;
	}
	// The speed that stood over the time just measured, against how far the
	// chassis went: driving that gets nowhere is wheels slipping, or something
	// holding the robot, not a crossing.
	if (Drive && Telemetry
		&& Drive->stall.tick(DriveSpeed, Telemetry->motion.get_speed(), Telemetry->motion.is_full(), DeltaTime, Tuning.StallSeconds))
	{
		Finish(ERammsCurbPhase::Faulted,
			FString::Printf(TEXT("stalled during %s: commanded %.1f cm/s, but the chassis moved at %.1f cm/s for %.1f s "
								 "(wheels slipping, or something holding it)"),
				*Status, DriveSpeed, Telemetry->motion.get_speed(), Drive->stall.get_seconds()));
		return;
	}

	// The approach looks at the terrain again as it closes in, until the
	// first lift -- Steps[1] is the first Prepare, the last step before an
	// axle leaves the ground -- and for as long as the far side has not been
	// seen deep enough (which holds the approach short of its end, the commit
	// point). Stopped there with it still unseen, the crossing refuses.
	if (bTerrainDetected && (StepIndex <= 1 || bFarDepthPending))
	{
		LookAgain(false);
		if (!IsNegotiating())
		{
			return;
		}
	}
	// At the commit point with the far side still unconfirmed: the braking
	// cap brings the command to 0 there, and the wheels stay driven by it
	// until the chassis, a lag behind its command, has come to rest (one
	// that stopped a little short creeps on, as the cap allows); then it
	// looks once more and refuses if it still has not seen enough. Refusing
	// on the command alone would hard-brake a chassis still rolling.
	const bool			   bHeldAtCommit = bFarDepthPending && FarDepthStopDistance() <= FarDepthStopCm;
	const float				ChassisSpeed = Telemetry ? Telemetry->motion.get_speed() : 0.0f;
	const rammp::curb::Rest Rest = Drive
		? Drive->commit_rest.tick(bHeldAtCommit, ChassisSpeed, Telemetry && Telemetry->motion.is_full(), DeltaTime,
			FarDepthStoppedCmS, FarDepthRestSeconds)
		: rammp::curb::Rest::MOVING;
	if (Rest != rammp::curb::Rest::MOVING)
	{
		LookAgain(true);
		if (!IsNegotiating())
		{
			return;
		}
		if (bFarDepthPending)
		{
			Finish(ERammsCurbPhase::Faulted,
				Rest == rammp::curb::Rest::RESTED
					? FString::Printf(TEXT("stopped short of the edge: %s"), *FarDepthWhy)
					: FString::Printf(TEXT("held short of the edge for %.1f s without coming to rest (%.1f cm/s): %s"),
						Drive->commit_rest.get_seconds(), ChassisSpeed, *FarDepthWhy));
			return;
		}
	}

	// Every leg over the terrain under its own wheel, the base turned by the
	// attitude loop; then whether the level-in is done.
	UpdateWheelSurfaces(DeltaTime);
	UpdateAttitude(DeltaTime);
	UpdateCorridor(DeltaTime);
	CommandLegs(RampStep);
	UpdateLevelIn();
	// The next tick is taken to be as long as this one.
	PredictLegRates(DeltaTime);
	DriveSpeed = ComputeDriveSpeed(RampStep);
	CommandWheels(DriveSpeed, Tuning.HeadingGain * HeadingErrorRad);
	RecordRunTick(DeltaTime, LegError);

	if (StepComplete())
	{
		if (StepIndex + 1 < Steps.Num())
		{
			EnterStep(StepIndex + 1);
		}
		else
		{
			Finish(ERammsCurbPhase::Done,
				FString::Printf(TEXT("%s %.1f cm in %.1f s"), ActiveProfile.StepHeightCm > 0.0f ? TEXT("climbed") : TEXT("descended"),
					FMath::Abs(ActiveProfile.StepHeightCm), Elapsed));
		}
	}
}

// --- the per-wheel crossing ------------------------------------------------------

bool URammsCurbNegotiationController::BeginPerWheel(const FRammsCurbProfile& Profile, FString& OutReason)
{
	// First of all, the level assist's offsets into the legs' commands: everything below that reads a command (and the
	// crossing's "last commands", which its level-in starts from) must read the pose the robot is in. Nothing moves.
	URammsLevelAssistComponent* const LevelAssist = LevelAssistOf(*this);
	if (LevelAssist)
	{
		LevelAssist->YieldTo(this);
	}
	auto Refuse = [this, &OutReason, LevelAssist](const FString& Why) {
		OutReason = Why;
		UE_LOG(LogRammsCurb, Warning, TEXT("[Curb] '%s' will not attempt it: %s"), *GetNameSafe(GetOwner()), *Why);
		Status = Why;
		if (LevelAssist)
		{
			LevelAssist->ResumeFrom(this, nullptr); // nothing was begun: the legs back as they were
		}
		return false;
	};
	// Nothing of a crossing before this one runs on.
	EndExecutor();
	rammp::curb::PlannerInput In;
	if (!PreparePerWheel(Profile, In, OutReason))
	{
		return Refuse(OutReason);
	}
	{
		// Development: the crossing's planner input to a file, when asked.
		FString DumpNote;
		RammsCurb::DumpPlannerInputIfAsked(In, DumpNote);
		if (!DumpNote.IsEmpty())
		{
			UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *DumpNote);
		}
	}
	bTerrainDetected = Profile.Terrain.bValid;
	PlannedTerrain = ActiveTerrain;
	// Rolling back (on a slope the drive stance does not hold) is moving too:
	// the entry speed the plan starts from is never below 0.
	const bool bRollingBack = Telemetry && Telemetry->motion.is_full() && Telemetry->motion.get_speed() < -rammp::curb::kStopSpeedCmS;
	const bool bOnTheMove = In.entry_speed_cm_s > rammp::curb::kStopSpeedCmS || bRollingBack;
	// The plan takes tens of milliseconds to a few seconds (a tilt or a stop
	// looked for), too long to hold the game thread for, so it is made off it:
	// on the move while the robot rolls on in its stance at the speed it has
	// (braked, rolling back), braked short of every wheel's window and of the
	// line its level-in must be done by until it comes; at rest with the robot
	// held where it stands, braked in its stance. The plan's own fallback chain
	// decides: level, else the least tilt within MaxPlannedTiltDeg at the floor
	// speed or more, else a level planned stop (bAllowPlannedStop), else a
	// refusal naming the binding wheel -- which comes on a later tick
	// (TakeCrossingPlan).
	*CrossingInput = In;
	ReplanTask->launch(In, *CrossingPlanner);
	SayIfHeld(*ReplanTask);
	ReplanGeneration = ++PlanGeneration;
	PlanLines.Reset();
	if (!bOnTheMove)
	{
		PlanLines.Add(TEXT("per-wheel gait: planning at rest, off the game thread (the robot held where it stands)"));
	}
	else if (bRollingBack)
	{
		PlanLines.Add(FString::Printf(TEXT("per-wheel gait: planning on the move (rolling back at %.1f cm/s), off the game thread"),
			Telemetry->motion.get_speed()));
	}
	else
	{
		PlanLines.Add(FString::Printf(TEXT("per-wheel gait: planning on the move (entry %.1f cm/s), off the game thread"), In.entry_speed_cm_s));
	}
	PlanLines.Append(MeasureNotes);
	for (FLegState& State : LegState)
	{
		State.InitialZ = State.CmdZ = State.LagZ = State.GoalZ = State.MeasuredZ;
		State.InitialX = State.CmdX = State.LagX = State.ModelX = State.MeasuredX;
	}
	bPerWheelCrossing = true;
	bAwaitingPlan = true;
	bPlanningAtRest = !bOnTheMove;
	bReplanning = false;
	StartCrossingCommon(Profile, 0.0f, 0.0f, 0.0f);
	if (bPlanningAtRest)
	{
		// Held in its stance where it stands until the plan comes: every wheel
		// held at the angle it is at now.
		DriveSpeed = 0.0f;
		HoldWheels();
	}
	Phase = ERammsCurbPhase::Approach;
	Status = bPlanningAtRest ? TEXT("Approach: planning at rest") : TEXT("Approach: planning on the move");
	OutReason = PlanLines[0];
	const FString Line = FString::Printf(TEXT("t=%5.2fs %s"), Elapsed, *OutReason);
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *OutReason);
	return true;
}

bool URammsCurbNegotiationController::StartPerWheelRun(const rammp::curb::PlannerInput& Input, FString& OutReason)
{
	rammp::curb::ExecMeasure M;
	GatherExecMeasure(0.0f, M);
	// The load caps (Ramms.Curb.LoadCap), and the crossing's report of what the
	// motors put out, from here.
	PrimeMotorEfforts();
	if (Executor)
	{
		Executor->set_load_caps(CVarRammsCurbLoadCap.GetValueOnGameThread() != 0);
	}
	if (bAwaitingPlan && !bPlanningAtRest)
	{
		// (Slowed while the plan was made: the speed measured, over the last moments, is behind what it is told by now, and
		// begun from it the command would jump back up.)
		M.speed_cm_s = FMath::Min(static_cast<double>(M.speed_cm_s), static_cast<double>(DriveSpeed));
	}
	if (!Executor || !Executor->begin(Input, *Schedule, M, RammsCurb::LibOut(OutReason)))
	{
		return false;
	}
	bPerWheelCrossing = true;
	bAwaitingPlan = false;
	bPlanningAtRest = false;
	if (Telemetry)
	{
		Telemetry->stats.set_plan(static_cast<float>(Schedule->v_floor), static_cast<float>(Schedule->planned_max_tilt_deg),
			static_cast<float>(Schedule->planned_crossing_seconds),
			Schedule->is_valid() ? std::optional<float>(static_cast<float>(Schedule->min_margin)) : std::optional<float>());
	}
	SetPerWheelCommit();
	if (PlanLines.Num() == 0 || !PlanLines[0].StartsWith(TEXT("per-wheel gait")))
	{
		PlanLines.Insert(TEXT("per-wheel gait"), 0);
	}
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': crossing per wheel: %s"), *GetNameSafe(GetOwner()), *RammsCurb::FromLib(Schedule->summary));
	for (const std::string& Line : Schedule->lines)
	{
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb]   %s"), *RammsCurb::FromLib(Line));
	}
	std::vector<std::string> Lines;
	Executor->take_log(Lines);
	for (const std::string& Line : Lines)
	{
		StepLog.Add(FString::Printf(TEXT("t=%5.2fs %s"), Elapsed, *RammsCurb::FromLib(Line)));
	}
	Phase = ERammsCurbPhase::Approach;
	Status = TEXT("Approach");
	return true;
}

void URammsCurbNegotiationController::SetPerWheelCommit()
{
	PerWheelCommitS = TNumericLimits<double>::Max();
	for (const rammp::curb::WheelPlan& W : Schedule->wheels)
	{
		PerWheelCommitS = FMath::Min(PerWheelCommitS, (W.held_from_start ? W.s_clear : W.s_lift_start) - 5.0);
	}
}

void URammsCurbNegotiationController::GatherExecMeasure(float DeltaTime, rammp::curb::ExecMeasure& Out, bool bProbes) const
{
	Out.dt = DeltaTime;
	Out.origin_xy = RammsCurb::ToLib(ChassisOriginXY);
	Out.origin_z = MeasuredOriginZ;
	Out.forward = RammsCurb::ToLib(FVector2D(ChassisForward.X, ChassisForward.Y).GetSafeNormal());
	Out.frame.origin = RammsCurb::ToLib(ChassisOriginWorld);
	Out.frame.x = RammsCurb::ToLib(ChassisAxisX);
	Out.frame.y = RammsCurb::ToLib(ChassisAxisY);
	Out.frame.z = RammsCurb::ToLib(ChassisAxisZ);
	Out.attitude_deg = rammp::Vec2d(MeasuredPitchDeg, MeasuredRollDeg);
	Out.speed_cm_s = Telemetry ? Telemetry->motion.get_speed() : 0.0f;
	Out.speed_valid = Telemetry && Telemetry->motion.is_full();
	Out.legs.resize(Legs.Num());
	MeasuredSeat(Out.seat);
	Out.seat_to_height = SeatHeightWalking();
	RammsMotion::FollowSettings(Out.follow_delay_intervals, Out.follow_jitter_margin);
	Out.probes.clear();
	const FVector2D Forward = RammsCurb::FromLib(Out.forward);
	for (int32 i = 0; i < Legs.Num() && i < LegState.Num(); ++i)
	{
		const FLegState&	 State = LegState[i];
		rammp::curb::ExecLeg& L = Out.legs[i];
		L.wheel_world = RammsCurb::ToLib(State.WheelWorld);
		L.xz = rammp::Vec2d(State.MeasuredX, State.MeasuredZ);
		L.lag_z = State.LagZ;
		L.lag_x = State.LagX;
		L.lag_x_known = State.FiveBar != nullptr;
		L.valid = State.bHasWorld;
		FVector2D  TurnPerCmX = FVector2D::ZeroVector, TurnPerCmZ = FVector2D::ZeroVector;
		const bool bHipTurns = FiveBarHipTurns(State, TurnPerCmX, TurnPerCmZ);
		L.hip_turn_per_cm_x = RammsCurb::ToLib(TurnPerCmX);
		L.hip_turn_per_cm_z = RammsCurb::ToLib(TurnPerCmZ);
		L.hip_max_rate = RammsCurb::ToLib(bHipTurns ? State.HipMaxRate : FVector2D::ZeroVector);
		// (With its hips' turns per cm known, their accelerations bound its walk's as well.)
		L.hip_max_accel = L.hip_max_rate == rammp::Vec2d{} ? rammp::Vec2d{} : RammsCurb::ToLib(State.HipMaxAccel);
		L.load_n = State.LoadN;
		L.load = State.bLoad;
		L.cap_bound_share = State.CapBoundShare;
		L.tau_mean_nm = RammsCurb::ToLib(State.TauMeanNm);
		if (!State.bHasWorld)
		{
			continue;
		}
		// The terrain monitor's traces (the executor's runtime checks): straight
		// down at each of rammp::curb::kProbeAheadCm along the heading from the
		// wheel's centre, from ProbeAboveCm over it to ProbeBelowCm under it.
		for (int32 k = 0; bProbes && k < rammp::curb::kNumProbes; ++k)
		{
			rammp::curb::TerrainProbe& P = Out.probes.emplace_back();
			P.leg = i;
			// (Ahead the way it goes: on its way back out, behind the wheel.)
			P.ahead_cm = Way() * rammp::curb::kProbeAheadCm[k];
			P.xy = RammsCurb::ToLib(FVector2D(State.WheelWorld.X, State.WheelWorld.Y) + Forward * P.ahead_cm);
			P.above_z = State.WheelWorld.Z + ProbeAboveCm;
			P.below_z = State.WheelWorld.Z - ProbeBelowCm;
			P.hit = TraceSurface(FVector(P.xy.x(), P.xy.y(), 0.0), P.above_z, P.below_z, P.z);
		}
	}
}

float URammsCurbNegotiationController::AwaitingBrakingCap(double* OutLevelRoomCm) const
{
	// Before the plan: no wheel goes into its window -- each braked, allowing
	// for the chassis running a lag behind its command, short of where a
	// loaded wheel may not be.
	const bool		bClimb = ActiveTerrain.StepHeightCm > 0.0f;
	const FVector2D H(Heading.X, Heading.Y);
	const double	Cos = FMath::Max(0.1, FVector2D::DotProduct(H, ActiveTerrain.EdgeNormal));
	const float		Speed = MeasuredWheelSpeed();
	float			Cap = TNumericLimits<float>::Max();
	double			ToFirst = TNumericLimits<double>::Max();
	for (int32 i = 0; i < Legs.Num() && i < LegState.Num(); ++i)
	{
		if (!LegState[i].bHasWorld)
		{
			continue;
		}
		double Up = 0.0, Down = 0.0, Eps = 0.0, Lambda = 0.0;
		rammp::curb::keep_off_window(Legs[i].WheelRadiusCm, Legs[i].TyreWidthCm, RammsCurb::ToLib(RollDirectionOf(Legs[i], ChassisForward)),
			RammsCurb::ToLib(ActiveTerrain.EdgeNormal), bClimb, RammsCurb::ToLib(Tuning), Up, Down, Eps, Lambda);
		const double Distance = (Up - LegState[i].Progress) / Cos;
		ToFirst = FMath::Min(ToFirst, Distance);
		Cap = FMath::Min(Cap, rammp::curb::braking_speed(rammp::curb::lag_braking_distance(static_cast<float>(Distance), Speed, rammp::curb::kDriveLagSeconds), Tuning.Deceleration));
	}
	// Nor past the latest the level-in may begin: the line it must be done by,
	// kLevelBeforeEdgeCm (along the edge's normal) short of the first wheel's
	// window, where a level-in begun standing still ends (awaiting_plan_cap).
	// Already past that line (asked for nearer the curb than it allows): only the
	// windows -- braked to rest for a line behind it, the robot pitched onto its
	// fronts and the level-in that followed began from a stop; the executor's
	// own level-in cap has it on time for what needs the base level.
	const bool bPastLine = ToFirst <= rammp::curb::kLevelBeforeEdgeCm / Cos;
	if (ToFirst < TNumericLimits<double>::Max() && !bPastLine)
	{
		Cap = FMath::Min(Cap, rammp::curb::awaiting_plan_cap(static_cast<float>(ToFirst), static_cast<float>(rammp::curb::kLevelBeforeEdgeCm / Cos), Speed, Tuning.Deceleration));
	}
	if (OutLevelRoomCm)
	{
		*OutLevelRoomCm = ToFirst < TNumericLimits<double>::Max() && !bPastLine
			? ToFirst - rammp::curb::kLevelBeforeEdgeCm / Cos - rammp::curb::kLevelCapMarginCm
			: TNumericLimits<double>::Max();
	}
	return Cap;
}

void URammsCurbNegotiationController::TakeCrossingPlan()
{
	rammp::curb::CurbSchedule Done;
	if (!ReplanTask || !ReplanTask->take(Done))
	{
		return;
	}
	*Schedule = MoveTemp(Done);
	// The seat at the height its plan holds: the input it runs on, the model and the seat's state.
	SeatHeightIntoInput(*Schedule, *CrossingInput);
	AdoptSeatHeight(*Schedule);
	AdoptSchedule();
	const FString Line = FString::Printf(TEXT("t=%5.2fs planned %s in %.0f ms: %s"), Elapsed, bPlanningAtRest ? TEXT("at rest") : TEXT("on the move"),
		1000.0 * ReplanTask->pending_seconds(), *RammsCurb::FromLib(Schedule->summary));
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	if (!Schedule->is_valid())
	{
		if (bPlanningAtRest)
		{
			// Planned at rest, nothing has moved: say why, and hand the robot back
			// to the mode it came from, as a refusal in the call would have left it.
			bHandBackOnFinish = true;
			bRefusedAtRest = true;
			Finish(ERammsCurbPhase::Faulted, FString::Printf(TEXT("refused at rest: %s"), *RammsCurb::FromLib(Schedule->summary)), /*bRampDown=*/false);
			return;
		}
		// Nothing has moved but the wheels: stop, and say why. (The per-axle gait
		// is not handed a crossing here: started this late, the robot has rolled
		// on towards the edge in its drive stance.)
		Finish(ERammsCurbPhase::Faulted, FString::Printf(TEXT("refused on the move: %s"), *RammsCurb::FromLib(Schedule->summary)));
		return;
	}
	FString Why;
	if (!StartPerWheelRun(*CrossingInput, Why))
	{
		Finish(ERammsCurbPhase::Faulted, FString::Printf(TEXT("the plan made on the move cannot be run: %s"), *Why));
	}
}

void URammsCurbNegotiationController::LaunchPerWheelReplan(const FString& Why)
{
	if (!ReplanTask || !ReplanInput || !CrossingPlanner)
	{
		return;
	}
	FillPlannerInput(*ReplanInput);
	ReplanTerrain = ActiveTerrain;
	ReplanTask->launch(*ReplanInput, *CrossingPlanner);
	SayIfHeld(*ReplanTask);
	ReplanGeneration = ++PlanGeneration;
	bReplanning = true;
	const FString Line = FString::Printf(TEXT("t=%5.2fs re-planning off the game thread: %s"), Elapsed, *Why);
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
}

void URammsCurbNegotiationController::TakePerWheelReplan()
{
	rammp::curb::CurbSchedule Done;
	if (!ReplanTask || !ReplanTask->take(Done))
	{
		return;
	}
	bReplanning = false;
	if (!Done.is_valid() && !(Executor && Executor->has_crossing_begun()))
	{
		Finish(ERammsCurbPhase::Faulted, FString::Printf(TEXT("the terrain looked at again cannot be crossed: %s"), *RammsCurb::FromLib(Done.summary)));
		return;
	}
	FString Why;
	// (Its seat at the height that plan holds, for the executor to run it on.)
	if (Done.is_valid())
	{
		SeatHeightIntoInput(Done, *ReplanInput);
	}
	else
	{
		// (With a wheel already over, or on its way, it could not be adopted anyhow: the plan in force is still good.)
		Why = TEXT("none found: ") + RammsCurb::FromLib(Done.summary);
	}
	if (!Done.is_valid() || !Executor->adopt(*ReplanInput, Done, RammsCurb::LibOut(Why)))
	{
		// The plan in force stays, and so do the terrain and the line it runs
		// on: what a runtime trigger's ask changed for the re-plan is undone.
		const bool bUndo = !PendingRefitCm.IsZero() || bPendingHeading;
		if (bUndo)
		{
			ActiveTerrain.Near.Origin.Z -= PendingRefitCm.X;
			ActiveTerrain.Far.Origin.Z -= PendingRefitCm.Y;
			ActiveTerrain.EdgePoint.Z -= PendingRefitCm.X;
			ActiveTerrain.StepHeightCm -= static_cast<float>(PendingRefitCm.Y - PendingRefitCm.X);
			if (bPendingHeading)
			{
				Heading = PendingHeadingWas;
				CrossTrackOrigin = PendingCrossTrackOriginWas;
			}
		}
		const FString Line = FString::Printf(TEXT("t=%5.2fs a re-plan came too late (%s); kept the plan in force%s"), Elapsed, *Why,
			bUndo ? TEXT(", and the terrain and heading it runs on") : TEXT(""));
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
		PendingRefitCm = FVector2D::ZeroVector;
		bPendingHeading = false;
		return;
	}
	// A runtime trigger's re-fitted surfaces: their planes are now where the
	// traces measured them, and their biases start again from there.
	if (Level)
	{
		Level->refitted(RammsCurb::ToLib(PendingRefitCm));
	}
	PendingRefitCm = FVector2D::ZeroVector;
	bPendingHeading = false;
	*Schedule = MoveTemp(Done);
	AdoptSeatHeight(*Schedule);
	AdoptSchedule();
	SetPerWheelCommit(); // (it may lift sooner than the one before)
	*CrossingInput = *ReplanInput;
	PlannedTerrain = ReplanTerrain;
	if (Telemetry)
	{
		Telemetry->stats.add_replan(static_cast<float>(Schedule->v_floor), std::optional<float>(static_cast<float>(Schedule->min_margin)));
	}
	const FString Line = FString::Printf(TEXT("t=%5.2fs re-planned in %.0f ms: %s"), Elapsed, 1000.0 * ReplanTask->pending_seconds(),
		*RammsCurb::FromLib(Schedule->summary));
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
}

void URammsCurbNegotiationController::CommandPerWheelLegs(const TArray<double>& LegZ, const TArray<double>& LegX)
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base)
	{
		return;
	}
	for (int32 i = 0; i < Legs.Num() && i < LegZ.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		FLegState&			 State = LegState[i];
		const float			 Z = static_cast<float>(LegZ[i]);
		if (Leg.Kind == ERammsCurbLegKind::FourBar)
		{
			bool		bReachable = false;
			float		WheelX = 0.0f;
			const float Crank = URamms4BarKinematics::SolveCrankForHeight(Leg.FourBar, Z, bReachable, WheelX);
			Base->SetMotorCommand(Leg.FourBar.CrankMotor, Crank);
			State.CmdZ = Z;
			State.ModelX = WheelX;
		}
		else if (State.FiveBar)
		{
			// A 5-bar's region is curved: a straight move between two reachable
			// points can cross an unreachable corner. Take whichever part of the
			// move the linkage accepts, and tell the executor.
			const float X = LegX.IsValidIndex(i) ? static_cast<float>(LegX[i]) : State.CmdX;
			const float PrevX = State.CmdX;
			const float PrevZ = State.CmdZ;
			if (State.FiveBar->SetEndpointTarget(FVector2D(X, Z)))
			{
				State.CmdX = X;
				State.CmdZ = Z;
			}
			else if (State.FiveBar->SetEndpointTarget(FVector2D(PrevX, Z)))
			{
				State.CmdZ = Z;
			}
			else if (State.FiveBar->SetEndpointTarget(FVector2D(X, PrevZ)))
			{
				State.CmdX = X;
			}
			if (!FMath::IsNearlyEqual(State.CmdX, X, 1e-3f) || !FMath::IsNearlyEqual(State.CmdZ, Z, 1e-3f))
			{
				Executor->set_commanded(i, State.CmdX, State.CmdZ);
			}
			State.ModelX = State.CmdX;
		}
	}
}

bool URammsCurbNegotiationController::StickBarsPerAxle(FString& OutReason) const
{
	if (Stick.bRequired)
	{
		OutReason = TEXT("the per-axle gait does not read the rider's stick: not begun with Stick.bRequired (cross per wheel, or turn "
						 "Stick.bRequired off)");
	}
	return Stick.bRequired;
}

bool URammsCurbNegotiationController::MeasureThisTick(float& DeltaTime, FString& OutUnmeasured)
{
	const bool bMeasured = Measure(OutUnmeasured);
	if (MeasureWatch->tick(!bMeasured, DeltaTime) == rammp::monitor::Verdict::FAULT)
	{
		return false;
	}
	OutUnmeasured.Reset();
	if (!bMeasured)
	{
		// A reading or two lost: the commands stand, and the next one measured is this much longer.
		UnmeasuredSeconds += DeltaTime;
		DeltaTime = -1.0f;
		return true;
	}
	DeltaTime += UnmeasuredSeconds;
	UnmeasuredSeconds = 0.0f;
	return true;
}

void URammsCurbNegotiationController::StepPerWheel(float DeltaTime)
{
	const RammsCurb::FSurfaceTraceBatch Batch(SurfaceTraceParams, GetOwner());
	FString Unmeasured;
	if (!MeasureThisTick(DeltaTime, Unmeasured))
	{
		FaultHard(FString::Printf(TEXT("cannot measure the robot during %s: %s"), *Status, *Unmeasured));
		return;
	}
	if (DeltaTime < 0.0f)
	{
		return;
	}
	Elapsed += DeltaTime;
	StepElapsed += DeltaTime;
	// Each wheel's progress is its distance past the edge, along the edge's
	// normal (GetWheelProgress).
	for (FLegState& State : LegState)
	{
		if (State.bHasWorld)
		{
			State.Progress = static_cast<float>(ActiveTerrain.DistancePastEdge(FVector2D(State.WheelWorld.X, State.WheelWorld.Y)));
		}
	}
	const float LegError = AdvanceLegLag(DeltaTime);
	TrackLegRates(DeltaTime);
	const float PitchRad = FMath::DegreesToRadians(MeasuredPitchDeg);
	const float RollRad = FMath::DegreesToRadians(MeasuredRollDeg);
	FilteredPitchRad += (PitchRad - FilteredPitchRad) * FMath::Clamp(DeltaTime / 0.15f, 0.0f, 1.0f);
	SeatPitchRad += (PitchRad - SeatPitchRad) * FMath::Clamp(DeltaTime / SeatPitchFilterSeconds, 0.0f, 1.0f);
	StepSeatPitchRef(DeltaTime);
	FilteredRollRad += (RollRad - FilteredRollRad) * FMath::Clamp(DeltaTime / 0.15f, 0.0f, 1.0f);
	if (rammp::curb::over_max_tilt(MeasuredPitchDeg, MeasuredRollDeg, Tuning.MaxTiltDeg))
	{
		FaultHard(
			FString::Printf(TEXT("inclined %.1f deg (%.1f deg pitch / %.1f deg roll) during %s, over MaxTiltDeg %.1f"),
				rammp::curb::inclination_deg(MeasuredPitchDeg, MeasuredRollDeg), MeasuredPitchDeg, MeasuredRollDeg, *Status, Tuning.MaxTiltDeg));
		return;
	}
	// Timeouts: the approach, a hold, the whole crossing -- none of them
	// counting the time the rider's stick has held it paused.
	const double Active = Elapsed - StickPausedSeconds;
	if (Phase == ERammsCurbPhase::Approach && Active > Tuning.ApproachTimeout)
	{
		Finish(ERammsCurbPhase::Faulted, FString::Printf(TEXT("the approach took longer than %.0f s (%s)"), Tuning.ApproachTimeout, *Status));
		return;
	}
	// A pause is no hold, and leaves the time a hold has already run as it is:
	// letting go of the stick and pushing it again does not restart the hold's
	// timeout.
	HoldSeconds = rammp::curb::step_hold_seconds(Phase == ERammsCurbPhase::Hold, Phase == ERammsCurbPhase::Paused, HoldSeconds, DeltaTime);
	if (HoldSeconds > rammp::curb::kHoldTimeoutSeconds)
	{
		Finish(ERammsCurbPhase::Faulted, FString::Printf(TEXT("held for %.1f s: %s"), HoldSeconds, *Status));
		return;
	}
	// Running away: the chassis much faster than its command as it can follow
	// it (the command through the drive's lag and half the speed's measuring
	// window), levelling in or crossing -- nothing on the ground drives it (on
	// a slope, its driven wheels lifted, or the stance not holding it); or
	// rolling back while a wheel is off the ground for its crossing (a wheel
	// set down short of where the plan has it). Stop before it tilts over or
	// meets the face. (Before the level-in, in the drive stance, a robot on a
	// slope rolls as it would in its drive mode, and a crossing begun rolling
	// back brakes from there.)
	bool bLevelling = false, bCrossingUp = false;
	if (!bAwaitingPlan && Executor && Executor->is_running())
	{
		const rammp::curb::ExecPhase ExecPhase = Executor->get_phase();
		const bool					 bCrossing = ExecPhase == rammp::curb::ExecPhase::CROSS || ExecPhase == rammp::curb::ExecPhase::HOLD;
		bLevelling = bCrossing || ExecPhase == rammp::curb::ExecPhase::PREPARE;
		for (int32 i = 0; bCrossing && i < LegState.Num() && i < Executor->get_wheels().size(); ++i)
		{
			const ERammsCurbWheelState St = RammsCurb::FromLib(Executor->get_wheels()[i].state);
			bCrossingUp = bCrossingUp || St == ERammsCurbWheelState::Lifting || St == ERammsCurbWheelState::Clear
				|| St == ERammsCurbWheelState::Planting;
		}
	}
	// While the plan of a crossing begun on the move is made, too: the wheels
	// are this mode's then, braked short of every window, and a chassis that
	// goes on faster than that is not held by them.
	const float				   Moving = Telemetry && Telemetry->motion.is_full() ? Telemetry->motion.get_speed() : 0.0f;
	const rammp::curb::Runaway Runaway = rammp::curb::runaway_step(RunawayCommand, RunawaySeconds, Way() * DriveSpeed, Way() * Moving,
		bLevelling || bAwaitingPlan, bCrossingUp, DeltaTime);
	if (Runaway != rammp::curb::Runaway::NONE)
	{
		// The wheels this crossing drives do not hold the robot: braking it to
		// rest through them, the rest rolling free, would let it go on. Every
		// wheel is braked at once.
		FaultHard(
			Runaway == rammp::curb::Runaway::BACK
				? FString::Printf(TEXT("rolled back during %s at %.1f cm/s for %.1f s with a wheel off the ground (nothing on the ground holds "
									   "it); every wheel braked at once"),
					*Status, Moving, RunawaySeconds)
				: FString::Printf(TEXT("ran away during %s: commanded %.1f cm/s (%.1f as the chassis follows it), but the chassis moved at "
									   "%.1f cm/s for %.1f s (nothing on the ground drives it); every wheel braked at once"),
					*Status, DriveSpeed, RunawayCommand, Moving, RunawaySeconds),
			/*bRampDown=*/false);
		return;
	}
	if (Executor && Executor->is_running())
	{
		// (Sent the other way, the time it takes from there.)
		const double Limit = Tuning.ApproachTimeout + 2.0 * Executor->get_plan().planned_crossing_seconds + 10.0;
		if (Active - TurnedAtSeconds > Limit)
		{
			Finish(ERammsCurbPhase::Faulted, FString::Printf(TEXT("the crossing took longer than %.0f s (%s)"), Limit, *Status));
			return;
		}
	}
	if (Drive && Telemetry
		&& Drive->stall.tick(Way() * DriveSpeed, Way() * Telemetry->motion.get_speed(), Telemetry->motion.is_full(), DeltaTime, Tuning.StallSeconds))
	{
		Finish(ERammsCurbPhase::Faulted,
			FString::Printf(TEXT("stalled during %s: commanded %.1f cm/s, but the chassis moved at %.1f cm/s for %.1f s "
								 "(wheels slipping, or something holding it)"),
				*Status, DriveSpeed, Telemetry->motion.get_speed(), Drive->stall.get_seconds()));
		return;
	}

	// The rider's stick: the share of the plan's speed it asks, or a pause; a
	// cancel ends the crossing here.
	double StickScale = 1.0;
	double StickTurn = 0.0;
	bool   bStickPaused = false;
	if (!StepStick(DeltaTime, StickScale, StickTurn, bStickPaused))
	{
		return;
	}
	// Done with the stick pulled back: not handed back -- the mode handed back
	// to would reverse the robot at once, over the curb it has just crossed --
	// but held here, at rest, until the stick leaves back (below). So too where
	// it has backed out, which ends with the stick held back: that mode would
	// reverse it on, at its own speed.
	const auto IsHandBackWaiting = [this]() {
		return Executor && Executor->get_phase() == rammp::curb::ExecPhase::DONE && Stick.bRequired && Drive
			&& rammp::curb::hand_back_waits(Drive->stick, IsBackingOut(), StickInput.X, RammsControlInput::CentreBand);
	};
	const bool bPausedByStick = bStickPaused;
	bStickPaused = bStickPaused || IsHandBackWaiting();
	const TCHAR* Planning = bPlanningAtRest ? TEXT("planning at rest") : TEXT("planning on the move");

	// The plan of a crossing begun on the move.
	if (bAwaitingPlan)
	{
		if (ReplanTask && ReplanTask->is_ready())
		{
			TakeCrossingPlan();
			if (!IsNegotiating())
			{
				return;
			}
		}
		if (bAwaitingPlan)
		{
			Phase = bStickPaused ? ERammsCurbPhase::Paused : ERammsCurbPhase::Approach;
			Status = bStickPaused ? FString::Printf(TEXT("%s (%s)"), *StickWhy, Planning) : FString::Printf(TEXT("Approach: %s"), Planning);
		}
		if (bAwaitingPlan && bPlanningAtRest)
		{
			// Held where it stands, in its stance, until the plan comes.
			TArray<double> Z, X;
			for (const FLegState& State : LegState)
			{
				Z.Add(State.CmdZ);
				X.Add(State.CmdX);
			}
			CommandPerWheelLegs(Z, X);
			PredictLegRates(DeltaTime);
			DriveSpeed = 0.0f;
			if (!bHoldingWheels)
			{
				HoldWheels();
			}
			StepWheelHold();
			RecordRunTick(DeltaTime, LegError);
			return;
		}
		if (bAwaitingPlan)
		{
			// Rolling on in its stance, legs held, short of every window.
			for (FLegState& State : LegState)
			{
				State.WheelBottom = State.bHasWorld ? static_cast<float>(State.WheelWorld.Z - ActiveTerrain.Near.HeightAt(FVector2D(State.WheelWorld.X, State.WheelWorld.Y))) : 0.0f;
			}
			for (int32 i = 0; i < Legs.Num(); ++i)
			{
				LegState[i].WheelBottom -= Legs[i].WheelRadiusCm;
			}
			TArray<double> Z, X;
			for (const FLegState& State : LegState)
			{
				Z.Add(State.CmdZ);
				X.Add(State.CmdX);
			}
			CommandPerWheelLegs(Z, X);
			PredictLegRates(DeltaTime);
			double		LevelRoom = TNumericLimits<double>::Max();
			const float Cap = AwaitingBrakingCap(&LevelRoom);
			// Slowed from the ask on to the speed that leaves the level-in, from the
			// stance it rolls in, its room in hand: a plan that comes late then
			// finds the robot slower but still with room to level in on the move,
			// rather than at the line, where it must stop to.
			if (LevelRoom < TNumericLimits<double>::Max() && CVarRammsCurbAwaitLevelRoom.GetValueOnGameThread() != 0)
			{
				bool bCornersUp = false;
				for (const FLegState& State : LegState)
				{
					bCornersUp = bCornersUp || (!State.FiveBar && State.bHasWorld && State.WheelBottom > LevelInCornerUpCm);
				}
				// (At the rates the plan coming and its run level in and brake with.)
				const FRammsCurbTuning Crossing = CrossingTuning();
				const float			   LevelIn = rammp::curb::awaiting_level_in_seconds(FVector2D(MeasuredPitchDeg, MeasuredRollDeg).Size(),
							   Crossing.TiltRateDegPerSec, Crossing.TiltAccelDegPerSec2, EffectiveServoLagSeconds(),
					   bCornersUp ? rammp::curb::kLevelInCornersDownSeconds : 0.0f);
				DriveSpeed = rammp::curb::awaiting_level_in_step(DriveSpeed, static_cast<float>(LevelRoom), LevelIn, Crossing.Deceleration, DeltaTime);
			}
			// The rider's stick: let go, braked to rest; held part way, slowed to
			// its share of the drive speed -- at Deceleration either way.
			if (bStickPaused || StickScale < 1.0)
			{
				const FRammsCurbTuning Crossing = CrossingTuning();
				const float			   Want = bStickPaused ? 0.0f : static_cast<float>(StickScale) * Crossing.DriveSpeed;
				DriveSpeed = FMath::Min(DriveSpeed, FMath::Max(Want, DriveSpeed - Crossing.Deceleration * DeltaTime));
			}
			DriveSpeed = FMath::Max(0.0f, FMath::Min(DriveSpeed, Cap));
			const float YawRate = PerWheelSteering(DeltaTime, Cap);
			CommandWheels(DriveSpeed, YawRate, static_cast<float>(SpeedTrim), static_cast<float>(LateralCmd));
			RecordRunTick(DeltaTime, LegError);
			return;
		}
	}

	// Before any wheel has begun to cross: look at the terrain again every
	// kRedetectEveryCm, and re-plan off the game thread when it has moved; for as
	// long as the far side is unconfirmed, too. (Not once it is cancelled, only the stick to be let go: StepStick.)
	const bool bCancelled = !CancelledWhy.IsEmpty();
	const auto IsBrakedForLook = [this, bCancelled]() { return IsLookInDoubt() && !bCancelled && !IsBackingOut(); };
	LookDoubtSeconds = IsBrakedForLook() ? LookDoubtSeconds + (bStickPaused ? 0.0 : DeltaTime) : 0.0;
	// (And on while the robot can still stop short of the edge, though wheels it holds up are on their way over by name and
	// the plan stands: for what comes in its way.)
	if (bTerrainDetected && !bCancelled && !IsBackingOut() && (Executor->can_stop_short() || bFarDepthPending))
	{
		LookAgain(false);
		if (!IsNegotiating())
		{
			return;
		}
	}
	if (bReplanning && !bCancelled && ReplanTask && ReplanTask->is_ready())
	{
		TakePerWheelReplan();
		if (!IsNegotiating())
		{
			return;
		}
	}
	// The commit point: with the far side unconfirmed the robot comes to rest a
	// little short of the first lift, looks once more there, and refuses if it
	// still has not seen enough.
	double CommitCap = TNumericLimits<double>::Max();
	if (bFarDepthPending && !bCancelled && !IsBackingOut())
	{
		const double SNow = Executor->get_s();
		CommitCap = rammp::curb::braking_speed(
			rammp::curb::lag_braking_distance(static_cast<float>(PerWheelCommitS - SNow), MeasuredWheelSpeed(), rammp::curb::kDriveLagSeconds),
			Tuning.Deceleration);
		Executor->set_external_cap(IsLookInDoubt() ? 0.0 : CommitCap);
		const bool			   bHeld = PerWheelCommitS - SNow <= FarDepthStopCm;
		const float				ChassisSpeed = Telemetry ? Telemetry->motion.get_speed() : 0.0f;
		const rammp::curb::Rest Rest = Drive ? Drive->commit_rest.tick(bHeld, ChassisSpeed, Telemetry && Telemetry->motion.is_full(), DeltaTime,
										   FarDepthStoppedCmS, FarDepthRestSeconds)
											 : rammp::curb::Rest::MOVING;
		if (Rest != rammp::curb::Rest::MOVING)
		{
			LookAgain(true);
			if (!IsNegotiating())
			{
				return;
			}
			if (bFarDepthPending)
			{
				Finish(ERammsCurbPhase::Faulted, FString::Printf(TEXT("stopped short of the edge: %s"), *FarDepthWhy));
				return;
			}
		}
	}
	else
	{
		// Braked for as long as the last look had something in the way, or no terrain to go by: it would be driven into on
		// the way to the third.
		Executor->set_external_cap(IsBrakedForLook() ? 0.0 : TNumericLimits<double>::Max());
	}
	// (And no wheel lifts meanwhile, as where the rider lets go.)
	const bool bBrakedForLook = IsBrakedForLook();

	// The executor: wheel states, leg commands, the speed -- and its runtime
	// checks, on the terrain traced ahead of and under every wheel.
	rammp::curb::ExecMeasure M;
	ReadLegEfforts(DeltaTime);
	GatherExecMeasure(DeltaTime, M);
	RecordDebugProbes(M);
	rammp::curb::ExecCommand Cmd;
	Executor->set_operator(StickScale, bStickPaused || bBrakedForLook, StickTurn);
	const bool bWasSteering = Executor->is_steering();
	Executor->tick(M, *Level, Cmd);
	if (Cmd.steering || bWasSteering)
	{
		FollowSteering();
	}
	CommandPerWheelLegs(RammsCurb::FromLib(Cmd.leg_z), RammsCurb::FromLib(Cmd.leg_x));
	ApplyLoadCaps(Cmd);
	CommandSeat(Cmd.seat_x, DeltaTime);
	// A re-plan a runtime trigger asks for before any wheel has begun to cross:
	// the surfaces re-fitted by what the traces found, the heading held the
	// chassis' own where it turned from the plan's -- undone if the re-plan
	// comes too late to be adopted (TakePerWheelReplan). The ask is taken only
	// when a re-plan can be launched: one left while another runs is dropped
	// when that is adopted (it was against the planes it replaces), and taken
	// once it is not.
	if (!bReplanning && !bAwaitingPlan)
	{
		rammp::curb::Executor::ReplanAsk Ask;
		if (Executor->take_replan_ask(Ask))
		{
			ActiveTerrain.Near.Origin.Z += Ask.refit_cm.x();
			ActiveTerrain.Far.Origin.Z += Ask.refit_cm.y();
			ActiveTerrain.EdgePoint.Z += Ask.refit_cm.x();
			ActiveTerrain.StepHeightCm += static_cast<float>(Ask.refit_cm.y() - Ask.refit_cm.x());
			PendingRefitCm = RammsCurb::FromLib(Ask.refit_cm);
			bPendingHeading = Ask.heading;
			if (Ask.heading)
			{
				PendingHeadingWas = Heading;
				PendingCrossTrackOriginWas = CrossTrackOrigin;
				Heading = Horizontal(FVector(ChassisForward.X, ChassisForward.Y, 0.0)).GetSafeNormal();
				CrossTrackOrigin = ChassisOriginXY;
			}
			LaunchPerWheelReplan(RammsCurb::FromLib(Ask.why));
		}
	}
	const TArray<rammp::curb::ExecWheel>& Wheels = RammsCurb::FromLib(Executor->get_wheels());
	for (int32 i = 0; i < Legs.Num() && i < Wheels.Num(); ++i)
	{
		FLegState& State = LegState[i];
		State.GoalZ = static_cast<float>(Wheels[i].target_z);
		State.AttitudeDz = static_cast<float>(Wheels[i].attitude_dz);
		State.WheelBottom = static_cast<float>(Wheels[i].bottom_cm);
		// (Backing out, the surface it is on its way to is the near one.)
		const bool bAcross = Wheels[i].plane == 1 || (Wheels[i].state != rammp::curb::WheelState::PLANTED && Wheels[i].past_edge_cm >= 0.0);
		State.bOnFar = bAcross != IsBackingOut();
	}
	// The chassis height over the surface under its origin, measured and
	// commanded (GetBaseHeight).
	{
		const double Under = ActiveTerrain.SurfaceAt(ChassisOriginXY);
		MeasuredBaseHeight = static_cast<float>(MeasuredOriginZ - Under);
		BaseHeightCmd = static_cast<float>(Executor->get_base_command() - Under);
		CorridorShiftCmd = 0.0f;
	}
	std::vector<std::string> Lines;
	Executor->take_log(Lines);
	for (const std::string& Line : Lines)
	{
		const FString Stamped = FString::Printf(TEXT("t=%5.2fs %s"), Elapsed, *RammsCurb::FromLib(Line));
		StepLog.Add(Stamped);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Stamped);
	}
	switch (Executor->get_phase())
	{
		case rammp::curb::ExecPhase::APPROACH:
			Phase = ERammsCurbPhase::Approach;
			break;
		case rammp::curb::ExecPhase::PREPARE:
			Phase = ERammsCurbPhase::Prepare;
			break;
		case rammp::curb::ExecPhase::CROSS:
			Phase = ERammsCurbPhase::Cross;
			break;
		case rammp::curb::ExecPhase::HOLD:
			Phase = ERammsCurbPhase::Hold;
			break;
		case rammp::curb::ExecPhase::SETTLE:
			Phase = ERammsCurbPhase::Settle;
			break;
		case rammp::curb::ExecPhase::HALTED:
			// A runtime check faulted (below).
			break;
		default:
			Phase = ERammsCurbPhase::Settle;
			break;
	}
	Status = RammsCurb::FromLib(Executor->get_status());
	// Paused by the rider's stick: whatever the executor is at (before Done, or
	// a fault), the crossing waits on the rider. Finishing in place, its phase
	// is the executor's (crossing, settling), and the rider's line says what it
	// does and that the stick takes over at the end.
	const bool bFinishingInPlace = Executor->is_finishing_in_place();
	if (bStickPaused && Executor->get_phase() != rammp::curb::ExecPhase::HALTED && Executor->get_phase() != rammp::curb::ExecPhase::DONE)
	{
		Phase = ERammsCurbPhase::Paused;
		Status = StickWhy;
	}
	else if (bFinishingInPlace && !StickWhy.IsEmpty() && Executor->get_phase() != rammp::curb::ExecPhase::HALTED
		&& Executor->get_phase() != rammp::curb::ExecPhase::DONE)
	{
		Status = StickWhy;
	}
	else if (bBrakedForLook && Executor->get_phase() != rammp::curb::ExecPhase::HALTED)
	{
		Status = FString::Printf(TEXT("Waiting: something is in the way, or the ground ahead is not as it was found%s"),
			LookFailures > 0 ? *FString::Printf(TEXT(" (%s)"), *LastLookFailure) : TEXT(""));
	}
	const bool bHandBackWait = IsHandBackWaiting();
	if (bHandBackWait)
	{
		Status = RammsCurb::FromLib(rammp::curb::hand_back_wait_why());
	}
	if (Telemetry)
	{
		const rammp::curb::ExecCounts& C = Executor->get_counts();
		for (; CountedHolds < C.holds; ++CountedHolds)
		{
			Telemetry->stats.add_hold();
		}
		for (; CountedPlannedStops < C.planned_stops; ++CountedPlannedStops)
		{
			Telemetry->stats.add_planned_stop();
		}
	}
	// The next tick is taken to be as long as this one.
	PredictLegRates(DeltaTime);
	DriveSpeed = static_cast<float>(Cmd.drive_speed);
	float YawRate = PerWheelSteering(DeltaTime, FMath::Min(Executor->get_diag().braking, CommitCap));
	if (Cmd.steering)
	{
		YawRate = static_cast<float>(Cmd.yaw_rate);
		LateralCmd = 0.0;
	}
	// Held still (the command at rest: a level-in standing still, a planned
	// stop, a hold, a cap at zero; paused, or finishing in place, to the end of
	// Settle -- and done, waiting for the stick to leave back): the chassis
	// held where it was when that began, the wheels rolling as the legs move
	// the base over them.
	float	   WheelSpeed = DriveSpeed;
	const auto ExecPhase = Executor->get_phase();
	const bool bStickStopped = bStickPaused || bFinishingInPlace || bHandBackWait || bBrakedForLook;
	const bool bStill = CVarRammsCurbRestHold.GetValueOnGameThread() != 0 && Telemetry && Telemetry->motion.has_sample() && Way() * Cmd.drive_speed <= 0.0
		&& (ExecPhase == rammp::curb::ExecPhase::PREPARE || ExecPhase == rammp::curb::ExecPhase::CROSS || ExecPhase == rammp::curb::ExecPhase::HOLD
			|| (bStickStopped
				&& (ExecPhase == rammp::curb::ExecPhase::APPROACH || ExecPhase == rammp::curb::ExecPhase::SETTLE || ExecPhase == rammp::curb::ExecPhase::DONE)));
	if (bStill)
	{
		const FVector2D At = RammsCurb::FromLib(Telemetry->motion.get_position());
		// Paused by the rider (or finishing in place), held where the chassis
		// comes to rest, not where the command reached 0: the chassis runs on a
		// drive lag past that, and held there it would be rolled back after every
		// pause. Followed forward only: rolling back, it is brought back to where
		// it stopped.
		const bool bSettling = bStickStopped && Telemetry->motion.is_full() && Way() * Telemetry->motion.get_speed() >= rammp::curb::kStopSpeedCmS;
		if (!bRestHold || bSettling)
		{
			bRestHold = true;
			RestHoldAt = At;
		}
		WheelSpeed = static_cast<float>(rammp::curb::rest_hold_speed(FVector2D::DotProduct(At - RestHoldAt, FVector2D(Heading.X, Heading.Y).GetSafeNormal())));
	}
	else
	{
		bRestHold = false;
	}
	// Paused by the rider (or done, waiting for the stick to leave back) with
	// nothing moving -- at rest, no wheel lifting, landing or taking load, the
	// level-in done or not begun -- for kPauseHoldSeconds: every wheel held
	// where it stands, braked where it has a brake, until the stick takes the
	// robot on.
	bool bQuiet = (bStickPaused || bHandBackWait || bBrakedForLook) && bStill && Telemetry->motion.is_full()
		&& FMath::Abs(Telemetry->motion.get_speed()) < rammp::curb::kStopSpeedCmS && (!Executor->has_level_in_begun() || Level->levelled);
	for (const rammp::curb::ExecWheel& W : Executor->get_wheels())
	{
		bQuiet = bQuiet && W.state != rammp::curb::WheelState::LIFTING && W.state != rammp::curb::WheelState::PLANTING
			&& W.state != rammp::curb::WheelState::LOADING;
	}
	PausedStillSeconds = bQuiet ? PausedStillSeconds + DeltaTime : 0.0;
	if (PausedStillSeconds >= rammp::curb::kPauseHoldSeconds)
	{
		if (!bHoldingWheels)
		{
			HoldWheels();
		}
		StepWheelHold();
	}
	else
	{
		CommandWheels(WheelSpeed, YawRate, static_cast<float>(SpeedTrim), static_cast<float>(LateralCmd));
	}
	RecordRunTick(DeltaTime, LegError);
	if (Executor->has_fault())
	{
		// A runtime check: the executor has halted itself; it brakes the robot
		// to rest from here (StepStopping), naming the check.
		bFaultSafety = Executor->is_safety_fault();
		Finish(ERammsCurbPhase::Faulted, RammsCurb::FromLib(Executor->get_fault_why()));
		return;
	}
	if (Executor->get_phase() == rammp::curb::ExecPhase::DONE)
	{
		if (bHandBackWait)
		{
			// Waiting on the rider, not on the crossing: no part of its timeout.
			if (!bPausedByStick)
			{
				StickPausedSeconds += DeltaTime;
			}
			if (!bHandBackWaiting)
			{
				bHandBackWaiting = true;
				const FString Line = FString::Printf(TEXT("t=%5.2fs done, the stick pulled back: not handed back until it leaves back"), Elapsed);
				StepLog.Add(Line);
				UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
			}
			return;
		}
		if (IsBackingOut())
		{
			bBackedOut = true;
			Finish(ERammsCurbPhase::Done, FString::Printf(TEXT("backed out of the crossing, in %.1f s"), Elapsed));
			return;
		}
		Finish(ERammsCurbPhase::Done, FString::Printf(TEXT("%s %.1f cm in %.1f s%s"), ActiveTerrain.StepHeightCm > 0.0f ? TEXT("climbed") : TEXT("descended"), FMath::Abs(ActiveTerrain.StepHeightCm), Elapsed, bFinishingInPlace ? TEXT(", finished in place") : TEXT("")));
	}
}

// --- the level base --------------------------------------------------------------

void URammsCurbNegotiationController::UpdateWheelSurfaces(float DeltaTime)
{
	if (LegState.Num() != Legs.Num())
	{
		return;
	}
	const FVector2D Bias = Level ? RammsCurb::FromLib(Level->get_bias()) : FVector2D::ZeroVector;
	// Each wheel where it will be a servo lag from now, so the legs follow the
	// terrain without falling behind it (none while planning: nothing moves).
	const float		Ahead = DeltaTime > 0.0f ? DriveSpeed * EffectiveServoLagSeconds() : 0.0f;
	const FVector2D Forward(ChassisForward.X, ChassisForward.Y);

	TArray<rammp::curb::TerrainLeg, TInlineAllocator<8>> Wheels;
	TArray<double, TInlineAllocator<8>>					Offsets;
	Wheels.SetNum(Legs.Num());
	Offsets.SetNum(Legs.Num());
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg&	Leg = Legs[i];
		const FLegState&		State = LegState[i];
		rammp::curb::TerrainLeg& W = Wheels[i];
		const FAxleGoal			Goal = LegGoal(i);
		W.xy = RammsCurb::ToLib(FVector2D(State.WheelWorld.X, State.WheelWorld.Y) + Forward * Ahead);
		// A lifted wheel counts the surface under it; a planted one the one
		// its step says it stands on (near until its axle crosses, far after).
		W.far_side = Goal.Goal == ELegGoal::Swing ? ActiveTerrain.DistancePastEdge(RammsCurb::FromLib(W.xy)) >= 0.0 : Goal.bFar;
		W.radius_cm = Leg.WheelRadiusCm;
		W.contact_width_cm = rammp::curb::contact_width(Leg.TyreWidthCm, Leg.ContactWidthCm);
		W.roll_direction = RammsCurb::ToLib(RollDirectionOf(Leg, ChassisForward));
	}
	TerrainReference = rammp::curb::terrain_offsets(RammsCurb::ToLib(ActiveTerrain), RammsCurb::ToLib(Wheels), GroundZ, PlanStepHeight, RammsCurb::ToLib(Bias), RammsCurb::ToLib(Offsets));
	// The chassis follows the reference no faster than it may rise or sink; a
	// plan (no time) leaves it where BuildPlan put it.
	if (DeltaTime > 0.0f)
	{
		TerrainReferenceCmd = StepToward(static_cast<float>(TerrainReferenceCmd), static_cast<float>(TerrainReference),
			Tuning.BaseHeightSpeed * FMath::Min(DeltaTime, MaxRampStep));
	}
	MeasuredBaseHeight = static_cast<float>(MeasuredOriginZ - GroundZ - TerrainReferenceCmd);

	TArray<float, TInlineAllocator<8>> NearResiduals, FarResiduals;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg&   Leg = Legs[i];
		FLegState&			   State = LegState[i];
		const FAxleGoal		   Goal = LegGoal(i);
		const bool			   bFar = Wheels[i].far_side;
		const FRammsCurbPlane& Plane = bFar ? ActiveTerrain.Far : ActiveTerrain.Near;
		const float			   PlaneBias = static_cast<float>(bFar ? Bias.Y : Bias.X);
		const double		   Rho = rammp::curb::wheel_centre_height(Leg.WheelRadiusCm, Wheels[i].contact_width_cm, RammsCurb::ToLib(Plane.Gradient),
					  Wheels[i].roll_direction);
		State.bOnFar = bFar;
		if (!State.bHasWorld)
		{
			continue;
		}
		// Its bottom over the surface it follows, where it is now.
		const double Raw = State.WheelWorld.Z - Rho - Plane.HeightAt(FVector2D(State.WheelWorld.X, State.WheelWorld.Y));
		State.WheelBottom = static_cast<float>(Raw - PlaneBias);
		switch (Goal.Goal)
		{
			case ELegGoal::Swing:
			{
				// Carried clear of the terrain on its way (SwingCentreZ), over
				// the world: against the commanded reference, which moves.
				const double LevelZ = Goal.Level + Leg.WheelRadiusCm + Tuning.SwingClearance;
				const double Clear = SwingCentreZ(i, RammsCurb::FromLib(Wheels[i].xy), ToLandCm(i)) - GroundZ;
				State.TerrainOffset = static_cast<float>(Clear - TerrainReferenceCmd - LevelZ);
				break;
			}
			default:
				State.TerrainOffset = static_cast<float>(Offsets[i] + TerrainReference - TerrainReferenceCmd);
				// A planted wheel says where its surface is.
				if (FMath::Abs(Raw) <= ContactToleranceCm)
				{
					(Goal.bFar ? FarResiduals : NearResiduals).Add(static_cast<float>(Raw));
				}
				break;
		}
	}
	if (Level && DeltaTime > 0.0f)
	{
		Level->near_bias.tick(RammsCurb::ToLib(NearResiduals), DeltaTime);
		Level->far_bias.tick(RammsCurb::ToLib(FarResiduals), DeltaTime);
	}
}

double URammsCurbNegotiationController::ClearBottomZ(int32 LegIndex) const
{
	const FLegState& State = LegState[LegIndex];
	const FVector2D	 P(State.WheelWorld.X, State.WheelWorld.Y);
	const FVector2D	 Bias = Level ? RammsCurb::FromLib(Level->get_bias()) : FVector2D::ZeroVector;
	const double	 Half = 0.5 * Tuning.SwingClearance;
	if (ActiveProfile.StepHeightCm > 0.0f)
	{
		// The curb top where this wheel crosses its edge.
		const FVector2D Lip = FVector2D(ActiveTerrain.EdgePoint.X, ActiveTerrain.EdgePoint.Y)
			+ ActiveTerrain.EdgeDirection * ActiveTerrain.AlongEdge(P);
		return ActiveTerrain.Far.HeightAt(Lip) + Bias.Y + Half;
	}
	return ActiveTerrain.Near.HeightAt(P) + Bias.X + Half;
}

void URammsCurbNegotiationController::UpdateAttitude(float DeltaTime)
{
	if (!Level || LegState.Num() != Legs.Num())
	{
		return;
	}
	// The loop runs from the level-in on, once the support legs are where the
	// terrain wants them (UpdateLevelIn): before, the base holds the stance
	// the robot drove up in, or is on its way from it. The integral waits for
	// three wheels carrying the robot and none landing.
	bool bIntegrate = false;
	if (Steps.IsValidIndex(StepIndex))
	{
		const FStep& S = Steps[StepIndex];
		int32		 Planted = 0;
		bool		 bLoading = false;
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			if (!IsLegPlanted(i))
			{
				continue;
			}
			if (S.Phase == ERammsCurbPhase::Plant && Legs[i].Axle == S.Axle)
			{
				bLoading = true;
			}
			else
			{
				++Planted;
			}
		}
		bIntegrate = Planted >= rammp::curb::kMinPlantedForIntegral && !bLoading;
	}
	// The per-axle gait holds the base level: a planned attitude of 0.
	const FVector2D Correction = RammsCurb::FromLib(
		Level->tick_attitude(rammp::Vec2d(MeasuredPitchDeg, MeasuredRollDeg), rammp::Vec2d{}, DeltaTime, bIntegrate, RammsCurb::ToLib(Tuning)));

	// Each support leg's share: a pure rotation about their middle.
	TArray<FVector2D, TInlineAllocator<8>> XY;
	TArray<bool, TInlineAllocator<8>>	   Support;
	TArray<float, TInlineAllocator<8>>	   Dz;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		XY.Add(FVector2D(LegState[i].MeasuredX, Legs[i].Wheel.Position.Y));
		Support.Add(LegGoal(i).Goal == ELegGoal::Support);
	}
	Dz.Init(0.0f, Legs.Num());
	rammp::curb::attitude_offsets(RammsCurb::ToLib(XY), RammsCurb::ToLib(Support), RammsCurb::ToLib(Correction), RammsCurb::ToLib(Dz));
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		LegState[i].AttitudeDz = Dz[i];
	}
}

void URammsCurbNegotiationController::UpdateCorridor(float DeltaTime)
{
	// Off the plan's height only for a step that follows its corridor: along
	// the path planned for it, a servo lag ahead (as the legs look ahead), and
	// never outside the corridor where the robot is now -- on the terrain
	// under the wheels as it is now, the support legs as the attitude loop
	// turns them, each 5-bar where it is sent, the belly over the ground under
	// it a servo lag from now. Any other step brings it back to 0, and does not
	// end before it has (StepComplete).
	float Target = 0.0f;
	if (Steps.IsValidIndex(StepIndex) && Steps[StepIndex].bFollowCorridor && LegState.Num() == Legs.Num())
	{
		const FStep&	S = Steps[StepIndex];
		const FVector2D H(Heading.X, Heading.Y);
		const float		Ahead = DriveSpeed * EffectiveServoLagSeconds();
		if (S.Corridor.IsValid())
		{
			const float Travel = static_cast<float>(FVector2D::DotProduct(ChassisOriginXY - PlanOriginXY, H)) + Ahead;
			Target = S.Corridor.At(Travel) - BaseHeightCmd - static_cast<float>(TerrainReferenceCmd);
		}
		TArray<FVector2D, TInlineAllocator<8>> Offset;
		TArray<float>						   LegX;
		for (int32 i = 0; i < Legs.Num(); ++i)
		{
			const FLegState& State = LegState[i];
			const FAxleGoal& Goal = S.Axles[static_cast<int32>(Legs[i].Axle)];
			const float		 Here = Goal.Goal == ELegGoal::Hold
					 ? NAN
					 : State.TerrainOffset + (Goal.Goal == ELegGoal::Support ? State.AttitudeDz : 0.0f);
			Offset.Add(FVector2D(Here, Here));
			LegX.Add(State.FiveBar ? State.CmdX : 0.0f);
		}
		const FVector2D Forward(ChassisForward.X, ChassisForward.Y);
		const float		Floor = static_cast<float>(BellyTopAt(ChassisOriginXY + Forward * Ahead) - GroundZ - TerrainReferenceCmd)
			+ Tuning.ChassisClearance - Tuning.ChassisUnderside;
		const FVector2D C = CorridorAt(S.Axles, Offset, Floor, LegX);
		if (C.X <= C.Y)
		{
			Target = FMath::Clamp(Target, static_cast<float>(C.X) - BaseHeightCmd, static_cast<float>(C.Y) - BaseHeightCmd);
		}
		else if (!S.Corridor.IsValid())
		{
			Target = static_cast<float>(0.5 * (C.X + C.Y)) - BaseHeightCmd;
		}
	}
	CorridorShiftCmd = StepToward(CorridorShiftCmd, Target, Tuning.BaseHeightSpeed * FMath::Min(DeltaTime, MaxRampStep));
}

void URammsCurbNegotiationController::UpdateLevelIn()
{
	if (!Level || Level->levelled || LegState.Num() != Legs.Num())
	{
		return;
	}
	// Under way once the first Prepare has begun; the support legs' commands
	// where the terrain wants them; then the attitude loop trims the base
	// level (rammp::curb::LevelState::tick_level_in).
	bool bCaughtUp = true;
	for (int32 i = 0; i < Legs.Num() && bCaughtUp; ++i)
	{
		bCaughtUp = LegGoal(i).Goal != ELegGoal::Support || FMath::Abs(LegState[i].CmdZ - LegState[i].GoalZ) <= CaughtUpCm;
	}
	const bool		bWasActive = Level->attitude_active;
	const bool		bDone = Level->tick_level_in(StepIndex >= 1, bCaughtUp);
	const FVector2D Attitude = RammsCurb::FromLib(Level->filtered_attitude_deg);
	if (Level->attitude_active && !bWasActive)
	{
		const FString Line = FString::Printf(TEXT("t=%5.2fs levelling in: legs on the terrain, pitch %+.2f, roll %+.2f deg; the "
												  "attitude loop takes the rest"),
			Elapsed, Attitude.X, Attitude.Y);
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	}
	if (bDone)
	{
		const FString Line = FString::Printf(TEXT("t=%5.2fs level: pitch %+.2f, roll %+.2f deg, the front wheels %.1f cm from the edge"),
			Elapsed, Attitude.X, Attitude.Y, -AxleProgress(ERammsCurbAxle::Front));
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	}
}

float URammsCurbNegotiationController::LevelInSeconds() const
{
	if (!Level || Level->levelled)
	{
		return 0.0f;
	}
	if (StepIndex < 1)
	{
		return PlannedLevelInSeconds;
	}
	// Under way: the support legs' commands catching up with where the
	// terrain wants them, and their servos' tail.
	float Seconds = EffectiveServoLagSeconds();
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FLegState& State = LegState[i];
		if (LegGoal(i).Goal == ELegGoal::Support)
		{
			Seconds = FMath::Max(Seconds, rammp::curb::leg_move_seconds(State.GoalZ - State.CmdZ, Tuning.LegSpeed, State.MeasuredZ - State.CmdZ, EffectiveServoLagSeconds(), 0.5f * Tuning.SettleTolerance));
		}
	}
	return Seconds;
}

float URammsCurbNegotiationController::LateLevelCap() const
{
	if (!Level || Level->levelled || Steps.Num() < 2 || !Steps.IsValidIndex(StepIndex))
	{
		return TNumericLimits<float>::Max();
	}
	// The lead wheel's distance to its edge along the heading: the front
	// axle's progress is reckoned from the near end of the edge.
	const float Distance = -AxleProgress(ERammsCurbAxle::Front);
	const float Gate = StepIndex == 0 ? FMath::Max(0.0f, Steps[0].ApproachTo - AxleProgress(ERammsCurbAxle::Front)) : 0.0f;
	// The chassis runs a lag behind its command: braked on the raw distance
	// it would come to rest past the line, by that lag times its speed.
	return rammp::curb::late_level_speed(Distance, ActiveTerrain.ApproachAngleDeg, Gate, LevelInSeconds(), Tuning.Deceleration,
		MeasuredWheelSpeed(), rammp::curb::kDriveLagSeconds);
}

void URammsCurbNegotiationController::TickComponent(float DeltaTime, ELevelTick TickType,
	FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (bStoppedAstride)
	{
		// No longer astride the curb where the stop left it: back at its start after a simulation reset (a person's stop
		// stays through one), or a crossing begun or finished since.
		const URammsRobotBaseComponent* AstrideBase = EnsureBase();
		const double					AstrideNow = AstrideBase ? AstrideBase->GetSimulationTime() : -1.0;
		if ((AstrideNow >= 0.0 && StoppedAstrideAt >= 0.0 && AstrideNow < StoppedAstrideAt - 1e-9) || (IsNegotiating() && CrossingBegun()) || Phase == ERammsCurbPhase::Done)
		{
			bStoppedAstride = false;
		}
	}
	// The frames' interval and jitter, as the robot base's follower measures
	// its commands' (a frame longer than its longest line -- the first after a
	// level loads, a hitch -- is no interval there, and none here): on the
	// simulation's clock where the backend keeps one, as the follower stamps
	// them (a simulator that cannot keep up runs slower than the game), and its
	// delay slewed as the follower slews its own.
	{
		const URammsRobotBaseComponent* CadenceBase = EnsureBase();
		const double					CadenceNow = CadenceBase ? CadenceBase->GetSimulationTime() : -1.0;
		double							Gap = DeltaTime;
		if (CadenceNow >= 0.0)
		{
			if (CadenceSimTime >= 0.0 && CadenceNow < CadenceSimTime)
			{
				// A reset (the clock gone back): the follower starts again from its
				// next commands, and so does this.
				CommandCadence = RammsMotion::FCommandInterval();
			}
			Gap = CadenceSimTime >= 0.0 && CadenceNow > CadenceSimTime ? CadenceNow - CadenceSimTime : 0.0;
			CadenceSimTime = CadenceNow;
		}
		CommandCadence.Add(Gap);
		CommandCadence.Advance(Gap);
	}
	// The debug view, after whatever this tick does (it returns from several
	// places).
	ON_SCOPE_EXIT
	{
		TickDebugView(DeltaTime);
	};
	TrackChassisMotion();
	PollReplan();
	if (const URammsRobotBaseComponent* StopBase = EnsureBase(); StopBase && StopBase->IsStopActive())
	{
		// The robot is stopped (its emergency stop, a power loss): no hand-back, no curb assist, no retry, no
		// hold of its own. The clocks start afresh when the stop is left.
		LastSimTime = IdleSimTime = IdleHoldSimTime = -1.0;
		return;
	}
	if (bHandBackPending)
	{
		bHandBackPending = false;
		const bool bByHand = bSelectedByHand;
		bSelectedByHand = false;
		if (bByHand && bDriveModeActive && !IsNegotiating() && !bStopping)
		{
			// Selected by hand: the crossing it is for, as Cross curb ahead starts it. Refused (no curb ahead, or one
			// it cannot cross), the reason is the status line's "Not crossing: ..." -- a prompt on the HUD -- and the
			// robot is handed back below.
			FString Why;
			if (NegotiateStepAhead(Why))
			{
				bRetriedOnce = false; // the rider's own start, as curb.negotiate's
			}
			else if (Status != Why)
			{
				Status = Why; // NegotiateStepAhead refuses some starts without setting it (the robot stopped)
			}
		}
		if (bDriveModeActive && !IsNegotiating())
		{
			FName Next = !PreviousModeId.IsNone() ? PreviousModeId : FallbackModeId();
			if (Next == GetDriveModeId())
			{
				Next = FallbackModeId();
			}
			if (!Next.IsNone())
			{
				UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': selected with no crossing to run; back to '%s'"),
					*GetNameSafe(GetOwner()), *Next.ToString());
				HandBackTo(Next);
			}
		}
	}
	const bool bCrossing = IsNegotiating() && bDriveModeActive && (bPerWheelCrossing || Steps.IsValidIndex(StepIndex));
	if (!bCrossing && !(bStopping && bDriveModeActive))
	{
		// Timed against the physics where it keeps a clock, as a crossing is:
		// with the physics locked to the frames the world's frame is not the
		// physics' step, and a hold timed by the world's let the wheels go at a
		// different physics time with the frame rate (from the crossing's last
		// tick on its first, from its own after).
		float IdleStep = DeltaTime;
		{
			const URammsRobotBaseComponent* ClockBase = EnsureBase();
			const double					SimNow = ClockBase ? ClockBase->GetSimulationTime() : -1.0;
			if (SimNow >= 0.0)
			{
				const double From = IdleSimTime >= 0.0 ? IdleSimTime : LastSimTime;
				IdleStep = From >= 0.0 && SimNow >= From ? static_cast<float>(SimNow - From) : 0.0f;
			}
			IdleSimTime = SimNow;
		}
		// After a hand-back: the fallback wheels held until the mode handed back
		// to has the robot (BeginHandOverHold).
		StepHandOverHold(IdleStep);
		if (bRetryPending && !IsNegotiating() && !bStopping)
		{
			StepRetry(IdleStep);
		}
		else if (!IsNegotiating() && !bStopping && (!bDriveModeActive || RetryHere()))
		{
			// Another drive mode has the robot -- or this one holds it where a crossing stopped with nothing across:
			// curb assist watches for a curb to cross (pushing forward again there tries again).
			StepAssist(IdleStep);
		}
		// Held in this mode after a crossing stopped (a fault, an abort, or no
		// mode to hand back to that holds the robot): the wheels held where they
		// stand.
		if (bHoldingWheels && bDriveModeActive)
		{
			const URammsRobotBaseComponent* Base = EnsureBase();
			const double					Now = Base ? Base->GetSimulationTime() : -1.0;
			if (Now >= 0.0 && IdleHoldSimTime >= 0.0 && Now < IdleHoldSimTime)
			{
				// The physics was reset: the robot is back at its start pose, every
				// wheel's angle with it. Held where it is now -- not asked back to
				// the angles from before, a run's worth of wheel travel away -- and
				// handed back as after a reset mid-crossing.
				HoldWheels();
				bHandBackPending = true;
				CancelRetry(TEXT("the simulation was reset"), /*bForgetHere=*/true);
				const FString Line = FString::Printf(TEXT("t=%5.2fs the simulation was reset while the wheels were held: held again where they are"), Elapsed + StopElapsed);
				StepLog.Add(Line);
				UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
			}
			IdleHoldSimTime = Now;
			StepWheelHold();
		}
		else
		{
			IdleHoldSimTime = -1.0;
		}
		LastSimTime = -1.0;
		return;
	}

	IdleSimTime = -1.0;
	// Time the gait against the physics, not the game. A simulator that cannot
	// keep up falls behind the game clock -- the lift-drive's roller model
	// steps at about a quarter of real time -- and every leg ramp, speed and
	// timeout here would otherwise run that many times too fast for it.
	float Step = DeltaTime;
	if (const URammsRobotBaseComponent* Base = EnsureBase())
	{
		const double Now = Base->GetSimulationTime();
		if (Now >= 0.0 && LastSimTime >= 0.0 && Now < LastSimTime)
		{
			// The physics was reset: the robot is back at its start pose and
			// the plan -- edge, ground, every leg target -- no longer applies.
			// No one asked for the stop, so it is a fault rather than an
			// Abort; but nothing is left standing across a step to hold, so
			// the mode from before takes the robot back too.
			if (IsNegotiating())
			{
				FaultHard(TEXT("the simulation was reset"), /*bRampDown=*/false);
			}
			else
			{
				// Braking to rest after a fault or an abort: nothing left to brake.
				bStopping = false;
				StopWheels(/*bRelease=*/false);
				EndExecutor();
				CancelRetry(TEXT("the simulation was reset"), /*bForgetHere=*/true);
				const FString Line = FString::Printf(TEXT("t=%5.2fs the simulation was reset while braking to rest"), Elapsed + StopElapsed);
				StepLog.Add(Line);
				UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
			}
			LastSimTime = -1.0;
			bHandBackPending = true;
			return;
		}
		if (Now >= 0.0)
		{
			Step = LastSimTime >= 0.0 ? static_cast<float>(Now - LastSimTime) : 0.0f;
			LastSimTime = Now;
		}
	}
	if (Step > 0.0f)
	{
		if (bStopping)
		{
			StepStopping(Step);
		}
		else if (bPerWheelCrossing)
		{
			StepPerWheel(Step);
		}
		else
		{
			StepPlan(Step);
		}
	}
}

// --- telemetry -------------------------------------------------------------------

bool URammsCurbNegotiationController::LocateChassis(FVector2D& OutCentre, FVector2D& OutForward) const
{
	const URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base)
	{
		return false;
	}
	FVector Front = FVector::ZeroVector, Rear = FVector::ZeroVector;
	int32	NFront = 0, NRear = 0;
	for (const FRammsCurbLeg& Leg : Legs)
	{
		if (Leg.Kind != ERammsCurbLegKind::FourBar || Leg.Axle == ERammsCurbAxle::Center || Leg.FourBar.CrankMotor.IsNone())
		{
			continue;
		}
		FTransform Pivot;
		if (!Base->GetMotorTransform(Leg.FourBar.CrankMotor, Pivot))
		{
			return false;
		}
		const bool bFront = Leg.Axle == ERammsCurbAxle::Front;
		(bFront ? Front : Rear) += Pivot.GetLocation();
		++(bFront ? NFront : NRear);
	}
	if (NFront == 0 || NRear == 0)
	{
		return false;
	}
	Front /= NFront;
	Rear /= NRear;
	const FVector Along = Horizontal(Front - Rear);
	if (Along.IsNearlyZero())
	{
		return false;
	}
	const FVector Forward = Along.GetSafeNormal();
	OutCentre = FVector2D(0.5 * (Front.X + Rear.X), 0.5 * (Front.Y + Rear.Y));
	OutForward = FVector2D(Forward.X, Forward.Y);
	return true;
}

void URammsCurbNegotiationController::TrackChassisMotion()
{
	// Measured on every tick, crossing or not, so that a crossing begun on the
	// move has a full window behind it from its first tick.
	const URammsRobotBaseComponent* Base = EnsureBase();
	FVector2D						Centre, Forward;
	if (!Telemetry || !Base || !LocateChassis(Centre, Forward))
	{
		return;
	}
	double Now = Base->GetSimulationTime();
	if (Now < 0.0)
	{
		const UWorld* World = GetWorld();
		if (!World)
		{
			return;
		}
		Now = World->GetTimeSeconds();
	}
	Telemetry->motion.add(Now, RammsCurb::ToLib(Centre), RammsCurb::ToLib(Forward));
	FTransform Platform;
	if (Seat.IsSet() && !Seat.TiltMotor.IsNone() && Base->GetMotorTransform(Seat.TiltMotor, Platform))
	{
		const FVector At = Platform.GetLocation();
		Telemetry->rider.add(Now, rammp::Vec2d(At.X, At.Y), RammsCurb::ToLib(Forward));
	}
}

float URammsCurbNegotiationController::AdvanceLegLag(float DeltaTime)
{
	// First order: each leg closes on its command with the servos' time
	// constant. A leg that lags more than that -- stalled, overloaded, pressed
	// into the ground -- shows as error.
	const float Tau = EffectiveServoLagSeconds();
	float		Worst = 0.0f;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		FLegState&		State = LegState[i];
		const FVector2D Before(State.LagX, State.LagZ);
		State.LagZ = rammp::curb::lag_step(State.LagZ, State.CmdZ, DeltaTime, Tau);
		float Error = FMath::Abs(State.MeasuredZ - State.LagZ);
		if (State.FiveBar)
		{
			State.LagX = rammp::curb::lag_step(State.LagX, State.CmdX, DeltaTime, Tau);
			Error = FMath::Sqrt(FMath::Square(Error) + FMath::Square(State.MeasuredX - State.LagX));
		}
		else if (Legs[i].Kind == ERammsCurbLegKind::FourBar)
		{
			// A 4-bar carries its wheel fore/aft with its height; the error is
			// still its height's alone.
			State.LagX = FourBarX(i, State.LagZ, State.LagX);
		}
		State.LagRate = DeltaTime > 0.0f ? (FVector2D(State.LagX, State.LagZ) - Before) / DeltaTime : FVector2D::ZeroVector;
		Worst = FMath::Max(Worst, Error);
	}
	return Worst;
}

bool URammsCurbNegotiationController::MeasureSwingClearance(float& OutCm) const
{
	// The per-axle gait carries an axle across, clear, in Shift and Advance:
	// it has finished lifting and does not yet go down. The per-wheel gait,
	// each wheel while it is Clear.
	if (LegState.Num() != Legs.Num())
	{
		return false;
	}
	const bool	   bPerWheel = bPerWheelCrossing && Executor && Executor->is_running() && Executor->get_wheels().size() == Legs.Num();
	ERammsCurbAxle CarriedAxle = ERammsCurbAxle::Front;
	if (!bPerWheel)
	{
		if ((Phase != ERammsCurbPhase::Shift && Phase != ERammsCurbPhase::Advance) || !Steps.IsValidIndex(StepIndex))
		{
			return false;
		}
		const FStep& S = Steps[StepIndex];
		if (S.Axles[static_cast<int32>(S.Axle)].Goal != ELegGoal::Swing)
		{
			return false;
		}
		CarriedAxle = S.Axle;
	}
	bool bAny = false;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FLegState& State = LegState[i];
		const bool		 bCarried = bPerWheel ? Executor->get_wheels()[i].state == rammp::curb::WheelState::CLEAR : Legs[i].Axle == CarriedAxle;
		if (!bCarried || !State.bHasWorld)
		{
			continue;
		}
		// The wheel's rim against the terrain under it, along its rolling
		// direction: at offset U from the centre the rim is sqrt(R^2 - U^2)
		// below it, so a lip a radius ahead is cleared by the centre alone.
		const double  R = Legs[i].WheelRadiusCm;
		const FVector C = State.WheelWorld;
		double		  Need = -TNumericLimits<double>::Max();
		for (int32 k = 0; k < SwingClearanceSamples; ++k)
		{
			const double U = -R + 2.0 * R * k / (SwingClearanceSamples - 1);
			double		 Z = 0.0;
			if (TraceSurface(C + Heading * U, C.Z + 2.0 * R, C.Z - R - 100.0, Z))
			{
				Need = FMath::Max(Need, Z + FMath::Sqrt(FMath::Max(0.0, R * R - U * U)));
			}
		}
		if (Need == -TNumericLimits<double>::Max())
		{
			continue;
		}
		const float Gap = static_cast<float>(C.Z - Need);
		OutCm = bAny ? FMath::Min(OutCm, Gap) : Gap;
		bAny = true;
	}
	return bAny;
}

bool URammsCurbNegotiationController::MeasureStabilityMargin(float& OutCm) const
{
	RammsCurb::FStabilityReading Reading;
	if (!MeasureStability(Reading))
	{
		return false;
	}
	OutCm = static_cast<float>(Reading.Margin.dynamic_cm);
	return true;
}

bool URammsCurbNegotiationController::MeasureStability(RammsCurb::FStabilityReading& Out, bool bSeatAtZero) const
{
	// Two-dimensional, in the world: the robot model's centre of mass at the
	// legs as measured and the seat as measured (its mechanism and its rider
	// move with its pivot, the rider turns with its platform), through the
	// chassis as measured, straight down; the contacts of the wheels planted,
	// each where its tread, as the chassis tilts it, meets the surface it
	// stands on; braking or speeding up along the chassis' heading.
	Out = RammsCurb::FStabilityReading();
	if (!Model || Model->legs.size() != Legs.Num() || LegState.Num() != Legs.Num())
	{
		return false;
	}
	Out.bCrossing = true;
	Out.Frame.origin = RammsCurb::ToLib(ChassisOriginWorld);
	Out.Frame.x = RammsCurb::ToLib(ChassisAxisX);
	Out.Frame.y = RammsCurb::ToLib(ChassisAxisY);
	Out.Frame.z = RammsCurb::ToLib(ChassisAxisZ);
	TArray<FVector2D, TInlineAllocator<8>>				   XZ;
	TArray<rammp::curb::MeasuredWheel, TInlineAllocator<8>> Wheels;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FLegState& State = LegState[i];
		XZ.Add(FVector2D(State.MeasuredX, State.MeasuredZ));
		rammp::curb::MeasuredWheel& W = Wheels.AddDefaulted_GetRef();
		W.centre = RammsCurb::ToLib(State.WheelWorld);
		W.support = State.bHasWorld && IsLegPlanted(i);
		W.gradient = RammsCurb::ToLib((State.bOnFar ? ActiveTerrain.Far : ActiveTerrain.Near).Gradient);
		Out.Support.Add(W.support);
	}
	MeasuredSeat(Out.Seat);
	// (The running crossing's, as its plan and executor take them -- the
	// slider moved since shapes the next crossing.)
	FVector2D MarginDyn = RammsCurb::MarginDynamics(Tuning, IsNegotiating() ? (bPerWheelCrossing ? CrossingTuning() : Tuning) : GetCrossingTuning());
	if (bPerWheelCrossing && Executor && Executor->is_running())
	{
		const rammp::curb::PlannerInput& EIn = Executor->get_input();
		MarginDyn = FVector2D(FMath::Max(static_cast<double>(EIn.tuning.acceleration), EIn.margin_acceleration),
			FMath::Max(static_cast<double>(EIn.tuning.deceleration), EIn.margin_deceleration));
	}
	Out.Heading = FVector2D(ChassisForward.X, ChassisForward.Y);
	Out.Acceleration = MarginDyn.X;
	Out.Deceleration = MarginDyn.Y;
	Out.Margin = rammp::curb::measured_margin(*Model, Out.Frame, RammsCurb::ToLib(XZ), RammsCurb::ToLib(Wheels), Out.Seat, RammsCurb::ToLib(Out.Heading),
		Out.Acceleration, Out.Deceleration, &Out.Contacts);
	if (bSeatAtZero)
	{
		Out.MarginSeatAtZero =
			rammp::curb::measured_margin(*Model, Out.Frame, RammsCurb::ToLib(XZ), RammsCurb::ToLib(Wheels), rammp::curb::MeasuredSeat(), RammsCurb::ToLib(Out.Heading), Out.Acceleration, Out.Deceleration);
	}
	Out.bValid = Out.Margin.support > 0;
	return Out.bValid;
}

bool URammsCurbNegotiationController::MeasureIdleStability(RammsCurb::FStabilityReading& Out, bool bSeatAtZero)
{
	Out = RammsCurb::FStabilityReading();
	const URammsRobotBaseComponent* Base = EnsureBase();
	const AActor*					Owner = GetOwner();
	if (!DebugState || !Base || !Owner)
	{
		return false;
	}
	RammsCurb::FDebugViewState& S = *DebugState;
	// Legs, Tuning or Seat set since the model was built, by any path (the Details panel, a script, a Blueprint): built
	// again from them, as the next crossing's would be.
	bool bSame = S.bIdleModelTried && S.IdleLegs.Num() == Legs.Num()
		&& FRammsCurbTuning::StaticStruct()->CompareScriptStruct(&S.IdleTuning, &Tuning, PPF_None)
		&& FRammsCurbSeat::StaticStruct()->CompareScriptStruct(&S.IdleSeat, &Seat, PPF_None);
	for (int32 i = 0; bSame && i < Legs.Num(); ++i)
	{
		bSame = FRammsCurbLeg::StaticStruct()->CompareScriptStruct(&S.IdleLegs[i], &Legs[i], PPF_None);
	}
	if (!bSame)
	{
		// The model as the crossing builds its own (ResolveLegs, ResolveSeat), built here apart from it: each 5-bar's
		// zero pose from its controller, the seat's lumps at its zero pose. Built again whenever what it is built
		// from changes, and whenever the crossing resolves its legs (its own model is built afresh then).
		S.bIdleModelTried = true;
		S.IdleLegs = Legs;
		S.IdleTuning = Tuning;
		S.IdleSeat = Seat;
		S.bIdleModel = false;
		S.IdleModelWhy.Reset();
		S.IdleModel = rammp::curb::RobotModel();
		S.IdleFiveBars.Init(nullptr, Legs.Num());
		TArray<FVector2D> ZeroPoses;
		ZeroPoses.Init(FVector2D::ZeroVector, Legs.Num());
		for (int32 i = 0; i < Legs.Num() && S.IdleModelWhy.IsEmpty(); ++i)
		{
			if (Legs[i].Kind != ERammsCurbLegKind::FiveBar)
			{
				continue;
			}
			for (UActorComponent* Component : Owner->GetComponents())
			{
				const URamms5BarLinkageController* FiveBar = Cast<URamms5BarLinkageController>(Component);
				if (FiveBar && FiveBar->GetFName() == Legs[i].FiveBarComponent)
				{
					S.IdleFiveBars[i] = FiveBar;
					RammsCurb::FiveBarZeroPose(*FiveBar, ZeroPoses[i]);
					break;
				}
			}
			if (!S.IdleFiveBars[i].IsValid())
			{
				S.IdleModelWhy = FString::Printf(TEXT("leg '%s': no 5-bar controller named '%s'"), *Legs[i].Name.ToString(), *Legs[i].FiveBarComponent.ToString());
			}
		}
		if (S.IdleModelWhy.IsEmpty() && rammp::curb::build_robot_model(RammsCurb::ToLib(Legs), RammsCurb::ToLib(Tuning), RammsCurb::ToLib(ZeroPoses), S.IdleModel, RammsCurb::LibOut(S.IdleModelWhy)))
		{
			if (Seat.IsSet())
			{
				const rammp::curb::SeatPose Zero = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), rammp::Vec2d{});
				if (Zero.valid)
				{
					rammp::curb::model_seat_lumps(RammsCurb::GeometryToLib(Seat), Zero.pivot, S.IdleModel.seat);
					S.IdleSeatLinkAngle0 = Zero.link_angle;
				}
			}
			S.bIdleModel = true;
		}
		else
		{
			// Said once for this build (the view's robot layer shows it too); tried again once what it is built from
			// changes, or a crossing resolves its legs.
			UE_LOG(LogRammsCurb, Warning, TEXT("%s: the curb debug view cannot measure the centre of mass while no crossing runs: %s"), *GetNameSafe(Owner),
				*S.IdleModelWhy);
		}
	}
	if (!S.bIdleModel || S.IdleModel.legs.size() != Legs.Num())
	{
		return false;
	}

	// The chassis from its crank pivots, as Measure has it.
	TArray<RammsCurb::FPivotSample, TInlineAllocator<4>> Pivots;
	RammsCurb::FPivotAttitude							 A;
	if (!RammsCurb::GatherPivots(*Base, Legs, Pivots) || !RammsCurb::AttitudeFromPivots(Pivots, A) || A.Count <= 0)
	{
		return false;
	}
	Out.Frame = rammp::curb::chassis_frame_from(RammsCurb::ToLib(A.Forward), A.PitchRad, A.RollRad, RammsCurb::ToLib(A.SumWorld / A.Count),
		RammsCurb::ToLib(FVector(A.MeanLocal.X, A.SumWheelY / A.Count, A.MeanLocal.Y)));

	// Each leg where its motors put it, its wheel where it is, on the ground where it stands on it.
	TArray<FVector2D, TInlineAllocator<8>>				   XZ;
	TArray<rammp::curb::MeasuredWheel, TInlineAllocator<8>> Wheels;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		FVector2D			 At = FVector2D::ZeroVector;
		if (Leg.Kind == ERammsCurbLegKind::FourBar)
		{
			FString Unused;
			if (!MeasureFourBar(*Base, Leg, At, Unused))
			{
				return false;
			}
		}
		else
		{
			const URamms5BarLinkageController* FiveBar = S.IdleFiveBars.IsValidIndex(i) ? S.IdleFiveBars[i].Get() : nullptr;
			bool							   bClosed = false;
			At = FiveBar ? FiveBar->GetCurrentEndpointChecked(bClosed) : FVector2D::ZeroVector;
			if (!bClosed)
			{
				return false;
			}
		}
		FTransform Wheel;
		if (!Base->GetMotorTransform(Leg.Wheel.MotorId, Wheel))
		{
			return false;
		}
		XZ.Add(At);
		rammp::curb::MeasuredWheel& W = Wheels.AddDefaulted_GetRef();
		W.centre = RammsCurb::ToLib(Wheel.GetLocation());
		// On the ground when its bottom is within the contact tolerance of the surface traced under it; the surface's
		// slope from the trace too (its normal there), as the crossing takes its contacts' from the terrain it found --
		// never from the physics, so the model's reading is its own whatever the view compares it with.
		double	Ground = 0.0;
		FVector N = FVector::ZeroVector;
		W.support = TraceSurface(RammsCurb::FromLib(W.centre), W.centre.z() + Leg.WheelRadiusCm, W.centre.z() - Leg.WheelRadiusCm - 100.0, Ground, &N)
			&& W.centre.z() - Leg.WheelRadiusCm - Ground <= ContactToleranceCm;
		W.gradient = RammsCurb::ToLib(W.support && N.Z > 0.1 ? FVector2D(-N.X / N.Z, -N.Y / N.Z) : FVector2D::ZeroVector);
		Out.Support.Add(W.support);
	}

	// The seat, as MeasuredSeat reads it.
	if (S.IdleModel.seat.has)
	{
		const FVector2D			   Angles(Base->GetMotorValue(Seat.Linkage.ProximalMotorA), Base->GetMotorValue(Seat.Linkage.ProximalMotorB));
		const rammp::curb::SeatPose P = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Seat), RammsCurb::ToLib(Angles));
		if (P.valid)
		{
			Out.Seat.valid = true;
			Out.Seat.pivot = P.pivot;
			Out.Seat.pitch_rad = rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(Seat), P.link_angle, S.IdleSeatLinkAngle0,
				Seat.TiltMotor.IsNone() ? 0.0 : static_cast<double>(Base->GetMotorValue(Seat.TiltMotor)));
		}
	}
	const FVector2D MarginDyn = RammsCurb::MarginDynamics(Tuning, GetCrossingTuning());
	Out.Heading = FVector2D(A.Forward.X, A.Forward.Y).GetSafeNormal();
	Out.Acceleration = MarginDyn.X;
	Out.Deceleration = MarginDyn.Y;
	Out.Margin = rammp::curb::measured_margin(S.IdleModel, Out.Frame, RammsCurb::ToLib(XZ), RammsCurb::ToLib(Wheels), Out.Seat, RammsCurb::ToLib(Out.Heading),
		Out.Acceleration, Out.Deceleration, &Out.Contacts);
	if (bSeatAtZero)
	{
		Out.MarginSeatAtZero = rammp::curb::measured_margin(S.IdleModel, Out.Frame, RammsCurb::ToLib(XZ), RammsCurb::ToLib(Wheels), rammp::curb::MeasuredSeat(), RammsCurb::ToLib(Out.Heading),
			Out.Acceleration, Out.Deceleration);
	}
	Out.bValid = Out.Margin.support > 0;
	return Out.bValid;
}

void URammsCurbNegotiationController::RecordRunTick(float DeltaTime, float LegErrorCm)
{
	if (!Telemetry)
	{
		return;
	}
	rammp::curb::RunTick T;
	T.delta_seconds = DeltaTime;
	T.elapsed = Elapsed;
	// (The way it goes: backing out is no standing still.)
	T.commanded_speed = Way() * DriveSpeed;
	T.measured_speed = Way() * Telemetry->motion.get_speed();
	T.measured_speed_valid = Telemetry->motion.is_full();
	T.pitch_deg = MeasuredPitchDeg;
	T.roll_deg = MeasuredRollDeg;
	// The gait holds the chassis level once the level-in has brought it there
	// from the stance the robot drove up in, which the approach holds whatever
	// its attitude. Until then the attitude is that stance's, or on its way
	// from it, and no error.
	T.attitude_planned = Level && Level->levelled;
	if (bPerWheelCrossing && Executor && Executor->is_running())
	{
		// The per-wheel plan's attitude where the robot is (a planned tilt).
		T.planned_pitch_deg = static_cast<float>(Executor->get_planned_attitude().x());
		T.planned_roll_deg = static_cast<float>(Executor->get_planned_attitude().y());
	}
	for (const FLegState& State : LegState)
	{
		if (FMath::Abs(State.CmdZ - State.InitialZ) > LegMovedCm
			|| (State.FiveBar && FMath::Abs(State.CmdX - State.InitialX) > LegMovedCm))
		{
			T.legs_moved = true;
			break;
		}
	}
	T.leg_error_cm = LegErrorCm;
	float Cm = 0.0f;
	if (MeasureSwingClearance(Cm))
	{
		T.swing_clearance_cm = Cm;
	}
	if (MeasureStabilityMargin(Cm))
	{
		T.measured_margin_cm = Cm;
		LiveMarginCm = Cm;
	}
	if (Telemetry->motion.has_sample())
	{
		const FVector2D F0 = RammsCurb::FromLib(Telemetry->start_forward);
		const FVector2D F = RammsCurb::FromLib(Telemetry->motion.get_forward());
		const FVector2D D = RammsCurb::FromLib(Telemetry->motion.get_position() - Telemetry->start_position);
		// Towards +Y of the starting heading: its right, in Unreal's frame.
		T.lateral_drift_cm = static_cast<float>(D.Y * F0.X - D.X * F0.Y);
		T.yaw_change_deg = FMath::FindDeltaAngleDegrees(static_cast<float>(FMath::RadiansToDegrees(FMath::Atan2(F0.Y, F0.X))),
			static_cast<float>(FMath::RadiansToDegrees(FMath::Atan2(F.Y, F.X))));
	}
	Telemetry->stats.tick(T);
}

// --- detection -------------------------------------------------------------------

bool URammsCurbNegotiationController::TraceSurface(const FVector& At, double AboveZ, double BelowZ, double& OutZ, FVector* OutNormal) const
{
	const AActor* Owner = GetOwner();
	const UWorld* World = GetWorld();
	if (!Owner || !World)
	{
		return false;
	}
	const RammsCurb::FSurfaceTraceBatch Batch(SurfaceTraceParams, Owner); // (this one alone, where there is none about it)
	FHitResult							Hit;
	if (!World->LineTraceSingleByChannel(Hit, FVector(At.X, At.Y, AboveZ), FVector(At.X, At.Y, BelowZ), ECC_Visibility,
			*SurfaceTraceParams))
	{
		return false;
	}
	OutZ = Hit.ImpactPoint.Z;
	if (OutNormal)
	{
		*OutNormal = Hit.ImpactNormal;
	}
	return true;
}

bool URammsCurbNegotiationController::DetectStepAhead(FRammsCurbProfile& OutProfile, FString& OutReason) const
{
	return LookForStep(0.0f, OutProfile, OutReason);
}

bool URammsCurbNegotiationController::LookForStep(float AtLeastCm, FRammsCurbProfile& OutProfile, FString& OutReason) const
{
	FRammsCurbTerrain			Terrain;
	rammp::curb::TerrainFitInput In;
	const bool					 bFound = DetectTerrain(/*bBeforeStart=*/true, Terrain, OutReason, &In, AtLeastCm);
	DetectionText = OutReason;
	bLookFoundNoStep = !bFound && OutReason.StartsWith(TEXT("no step within"));
	if (!bFound)
	{
		return false;
	}
	rammp::curb::fill_legacy_profile(RammsCurb::ToLib(Terrain), In.wheels, In.origin, In.heading, RammsCurb::LibOut(OutProfile));
	return true;
}

bool URammsCurbNegotiationController::DetectTerrainAhead(FRammsCurbTerrain& OutTerrain, FString& OutReason) const
{
	const bool bFound = DetectTerrain(/*bBeforeStart=*/true, OutTerrain, OutReason, nullptr);
	DetectionText = OutReason;
	return bFound;
}

void URammsCurbNegotiationController::GatherTerrainWheels(std::vector<rammp::curb::TerrainWheel>& Out) const
{
	Out.clear();
	for (int32 i = 0; i < Legs.Num() && i < LegState.Num(); ++i)
	{
		if (!LegState[i].bHasWorld)
		{
			continue;
		}
		const FRammsCurbLeg&	  Leg = Legs[i];
		rammp::curb::TerrainWheel& W = Out.emplace_back();
		W.name = RammsCurb::ToLib(Leg.Name);
		W.centre = RammsCurb::ToLib(LegState[i].WheelWorld);
		W.radius_cm = Leg.WheelRadiusCm;
		W.tyre_width_cm = Leg.TyreWidthCm;
		W.contact_width_cm = rammp::curb::contact_width(Leg.TyreWidthCm, Leg.ContactWidthCm);
		W.front = Leg.Axle == ERammsCurbAxle::Front;
	}
}

void URammsCurbNegotiationController::GatherFarDepthNeed(rammp::curb::FarDepthNeed& Out) const
{
	// The corner wheels bound the robot fore and aft: the front ones as far
	// forward as their 4-bars carry them, the rear ones as far aft, at any
	// height (the crossing moves them through all of it).
	double FrontX = -TNumericLimits<double>::Max(), RearX = TNumericLimits<double>::Max();
	double YLo = TNumericLimits<double>::Max(), YHi = -TNumericLimits<double>::Max();
	float  RearRadius = 0.0f;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		if (Leg.Axle == ERammsCurbAxle::Center)
		{
			continue;
		}
		YLo = FMath::Min(YLo, static_cast<double>(Leg.Wheel.Position.Y));
		YHi = FMath::Max(YHi, static_cast<double>(Leg.Wheel.Position.Y));
		double XLo = TNumericLimits<double>::Max(), XHi = -TNumericLimits<double>::Max();
		if (Leg.Kind == ERammsCurbLegKind::FourBar)
		{
			const int32 Samples = 64;
			for (int32 s = 0; s <= Samples; ++s)
			{
				bool			bValid = false;
				const float		Crank = FMath::Lerp(Leg.FourBar.CrankRange.X, Leg.FourBar.CrankRange.Y, float(s) / Samples);
				const FVector2D C = URamms4BarKinematics::ComputeWheelCenter(Leg.FourBar, Crank, bValid);
				if (bValid)
				{
					XLo = FMath::Min(XLo, C.X);
					XHi = FMath::Max(XHi, C.X);
				}
			}
		}
		if (XLo > XHi && LegState.IsValidIndex(i))
		{
			XLo = XHi = LegState[i].MeasuredX;
		}
		if (XLo > XHi)
		{
			continue;
		}
		if (Leg.Axle == ERammsCurbAxle::Front)
		{
			FrontX = FMath::Max(FrontX, XHi);
		}
		else
		{
			RearX = FMath::Min(RearX, XLo);
			RearRadius = FMath::Max(RearRadius, Leg.WheelRadiusCm);
		}
	}
	Out = rammp::curb::FarDepthNeed();
	if (FrontX > RearX)
	{
		Out.wheelbase_cm = static_cast<float>(FrontX - RearX);
	}
	if (YHi > YLo)
	{
		Out.track_cm = static_cast<float>(YHi - YLo);
	}
	Out.extra_cm = RearRadius + Tuning.FinishClearance + rammp::curb::kFarDepthMarginCm;
}

bool URammsCurbNegotiationController::LocateForLook(const URammsRobotBaseComponent& Base, rammp::curb::TerrainFitInput& Out, double& OutGround,
	FString& OutReason) const
{
	// The chassis from its corner crank pivots -- their centroid and the
	// heading from the rear ones to the front -- and every wheel: all of them,
	// or no answer, since a wheel that cannot be located would leave the scan
	// short of the robot's footprint.
	Out.wheels.clear();
	FVector	  FrontPivots = FVector::ZeroVector, RearPivots = FVector::ZeroVector;
	FVector2D PivotSum = FVector2D::ZeroVector;
	int32	  NF = 0, NR = 0;
	OutGround = TNumericLimits<double>::Max();
	for (const FRammsCurbLeg& Leg : Legs)
	{
		FTransform Xf;
		if (Leg.Kind == ERammsCurbLegKind::FourBar && Leg.Axle != ERammsCurbAxle::Center)
		{
			if (Leg.FourBar.CrankMotor.IsNone() || !Base.GetMotorTransform(Leg.FourBar.CrankMotor, Xf))
			{
				OutReason = FString::Printf(TEXT("the '%s' crank pivot cannot be located"), *Leg.Name.ToString());
				return false;
			}
			const FVector P = Xf.GetLocation();
			(Leg.Axle == ERammsCurbAxle::Front ? FrontPivots : RearPivots) += P;
			++(Leg.Axle == ERammsCurbAxle::Front ? NF : NR);
			PivotSum += FVector2D(P.X, P.Y);
		}
		if (!Base.GetMotorTransform(Leg.Wheel.MotorId, Xf))
		{
			OutReason = FString::Printf(TEXT("the '%s' wheel cannot be located"), *Leg.Name.ToString());
			return false;
		}
		rammp::curb::TerrainWheel& W = Out.wheels.emplace_back();
		W.name = RammsCurb::ToLib(Leg.Name);
		W.centre = RammsCurb::ToLib(Xf.GetLocation());
		W.radius_cm = Leg.WheelRadiusCm;
		W.tyre_width_cm = Leg.TyreWidthCm;
		W.contact_width_cm = rammp::curb::contact_width(Leg.TyreWidthCm, Leg.ContactWidthCm);
		W.front = Leg.Axle == ERammsCurbAxle::Front;
		OutGround = FMath::Min(OutGround, W.centre.z() - Leg.WheelRadiusCm);
	}
	if (NF == 0 || NR == 0 || Out.wheels.size() == 0)
	{
		OutReason = TEXT("the robot's wheels and pivots cannot be located yet");
		return false;
	}
	const FVector Along = Horizontal(FrontPivots / NF - RearPivots / NR);
	if (Along.IsNearlyZero())
	{
		OutReason = TEXT("the robot's heading cannot be told from its pivots");
		return false;
	}
	Out.origin = RammsCurb::ToLib(PivotSum / (NF + NR));
	Out.heading = RammsCurb::ToLib(FVector2D(Along.X, Along.Y).GetSafeNormal());
	return true;
}

double URammsCurbNegotiationController::LookReachCm(float RangeCm) const
{
	return Tuning.MaxStepHeight
		+ (FMath::Max(Tuning.DetectRange, RangeCm) + DetectBehindCm) * FMath::Tan(FMath::DegreesToRadians(FMath::Min(Tuning.MaxSurfaceSlopeDeg, 45.0f)))
		+ DetectTraceMarginCm;
}

bool URammsCurbNegotiationController::WayInput(rammp::curb::StepInWayInput& Out, double& OutGround, FString& OutReason) const
{
	URammsRobotBaseComponent* const Base = EnsureBase();
	rammp::curb::TerrainFitInput	From;
	if (!Base || !LocateForLook(*Base, From, OutGround, OutReason))
	{
		return false;
	}
	Out.origin = From.origin;
	Out.heading = From.heading;
	Out.wheels = MoveTemp(From.wheels);
	return true;
}

rammp::curb::StepInWay URammsCurbNegotiationController::StepInTheWay(float RangeCm, const RammsCurb::FCurbEdge* Before, bool bBehind) const
{
	return StepBeside(nullptr, RangeCm, 0.0, 0.0, Before, false, bBehind);
}

rammp::curb::StepInWay URammsCurbNegotiationController::StepBeside(const IRammsDriveMode* Mode, float ReachCm, double Turn, double Slide, const RammsCurb::FCurbEdge* Before, bool bDropsOnly, bool bBehind) const
{
	rammp::curb::StepInWay Out;
	LookFor(ReachCm, Before, bBehind, [&](const rammp::curb::StepInWayInput& All, const auto& SurfaceAt) {
		rammp::curb::StepInWayInput In = All;
		In.drops_only = bDropsOnly;
		if (Mode == nullptr)
		{
			Out = rammp::curb::step_in_way(In, SurfaceAt);
			return;
		}
		// It turns about the middle of its centre wheels where they drive it, and about its own where its corner ones do.
		FVector2D Centers = FVector2D::ZeroVector;
		int32	  Num = 0;
		if (const URammsRobotBaseComponent* const Base = EnsureBase(); Base && Cast<URammsHolonomicDriveController>(Mode) == nullptr)
		{
			for (const FRammsCurbLeg& Leg : Legs)
			{
				FTransform Wheel;
				if (Leg.Axle == ERammsCurbAxle::Center && Base->GetMotorTransform(Leg.Wheel.MotorId, Wheel))
				{
					Centers += FVector2D(Wheel.GetLocation().X, Wheel.GetLocation().Y);
					++Num;
				}
			}
		}
		const rammp::Vec2d Right(-In.heading.y(), In.heading.x());
		Out = rammp::curb::step_beside(In, Num > 0 ? RammsCurb::ToLib(Centers / Num) : In.origin, Turn, Right * Slide, SurfaceAt);
	});
	return Out;
}

double URammsCurbNegotiationController::WayOver(float RangeCm, bool bBehind) const
{
	double Out = 0.0;
	LookFor(RangeCm, nullptr, bBehind, [&Out](const rammp::curb::StepInWayInput& In, const auto& SurfaceAt) { Out = rammp::curb::way_over(In, SurfaceAt); });
	return Out;
}

template <typename FLook>
void URammsCurbNegotiationController::LookFor(float ReachCm, const RammsCurb::FCurbEdge* Before, bool bBehind, const FLook& Look) const
{
	const UWorld* const			World = GetWorld();
	rammp::curb::StepInWayInput In;
	double						Ground = 0.0;
	FString						Why;
	if (!World || !WayInput(In, Ground, Why))
	{
		return;
	}
	if (bBehind)
	{
		In.heading = In.heading * -1.0; // the way it goes
	}
	RammsCurb::SetWayInput(In, Assist, ReachCm, Before);
	const RammsCurb::FSurfaceTraceBatch Batch(SurfaceTraceParams, GetOwner());
	const auto							SurfaceAt = [this, World, Ground, Reach = LookReachCm(ReachCm)](const rammp::Vec2d& At, double& OutZ) {
		 FHitResult Hit;
		 if (!World->LineTraceSingleByChannel(Hit, FVector(At.x(), At.y(), Ground + Reach), FVector(At.x(), At.y(), Ground - Reach), ECC_Visibility, *SurfaceTraceParams))
		 {
			 return false;
		 }
		 OutZ = Hit.ImpactPoint.Z;
		 return true;
	};
	Look(In, SurfaceAt);
}

bool URammsCurbNegotiationController::DetectTerrain(bool bBeforeStart, FRammsCurbTerrain& OutTerrain, FString& OutReason,
	rammp::curb::TerrainFitInput* OutInput, float AtLeastCm) const
{
	OutTerrain = FRammsCurbTerrain();
	URammsRobotBaseComponent* Base = EnsureBase();
	const AActor*			  Owner = GetOwner();
	const UWorld*			  World = GetWorld();
	// (Every trace of the look with one gathering of what it passes through.)
	const RammsCurb::FSurfaceTraceBatch Batch(SurfaceTraceParams, Owner);
	if (!Owner || !World || !Base)
	{
		OutReason = TEXT("no world or robot base to look from");
		return false;
	}

	rammp::curb::TerrainFitInput In;
	In.set_tuning(RammsCurb::ToLib(Tuning));
	In.check_wheels = bBeforeStart;
	In.detect_range_cm = FMath::Max(In.detect_range_cm, AtLeastCm);
	if (!bBeforeStart)
	{
		// (What was taken on at a limit is not in doubt for reading a little past it from nearer by.)
		In.max_step_height_cm += LookAgainStepCm;
		In.min_step_height_cm = FMath::Max(0.0f, In.min_step_height_cm - LookAgainStepCm);
		In.max_surface_slope_deg += LookAgainDeg;
		In.max_approach_deg += LookAgainDeg;
	}
	double Ground = 0.0;
	if (!LocateForLook(*Base, In, Ground, OutReason))
	{
		return false;
	}
	if (bBeforeStart)
	{
		GatherFarDepthNeed(In.far_depth_need);
	}

	// Trace straight down past the robot itself, over a band about the lowest
	// wheel bottom wide enough for the steepest surfaces the detection accepts
	// across the whole scan, and the largest step.
	const double				 Reach = LookReachCm(AtLeastCm);
	const FCollisionQueryParams& Params = *SurfaceTraceParams;
	// The debug view's sensing and terrain layers draw every trace a scan
	// makes; recorded only while one of them is on.
	TArray<RammsCurb::FDebugScanSample>* Record = nullptr;
	if (DebugState && IsInGameThread() && (DebugView.Sensing != ERammsCurbSensingView::Off || DebugView.bTerrain))
	{
		DebugState->Capture.Reset();
		Record = &DebugState->Capture;
	}
	auto SurfaceAt = [&](const rammp::Vec2d& At, double& OutZ) {
		const FVector2D P = RammsCurb::FromLib(At);
		FHitResult Hit;
		const bool bHit = World->LineTraceSingleByChannel(Hit, FVector(P.X, P.Y, Ground + Reach), FVector(P.X, P.Y, Ground - Reach),
			ECC_Visibility, Params);
		if (Record)
		{
			Record->Add({ P, Ground + Reach, Ground - Reach, bHit ? Hit.ImpactPoint.Z : Ground - Reach, bHit });
		}
		if (!bHit)
		{
			return false;
		}
		OutZ = Hit.ImpactPoint.Z;
		return true;
	};
	rammp::curb::TerrainFitReport Report;
	const double				 Start = FPlatformTime::Seconds();
	const bool					  bFound = rammp::curb::fit_terrain(In, SurfaceAt, RammsCurb::LibOut(OutTerrain), RammsCurb::LibOut(OutReason), &Report);
	const double				 Ms = 1000.0 * (FPlatformTime::Seconds() - Start);
	UE_LOG(LogRammsCurb, Verbose, TEXT("[Curb] '%s' detection: %d traces in %.1f ms: %s"), *GetNameSafe(Owner), Report.traces, Ms,
		*OutReason);
	if (Record)
	{
		RammsCurb::FDebugScan& Scan = DebugState->Scan;
		Scan.bValid = true;
		Scan.Time = World->GetTimeSeconds();
		Scan.bPreview = DebugState->bPreviewScan;
		Scan.bFound = bFound;
		Scan.Why = OutReason;
		Scan.Terrain = bFound ? OutTerrain : FRammsCurbTerrain();
		Scan.Origin = RammsCurb::FromLib(In.origin);
		Scan.Heading = RammsCurb::FromLib(In.heading);
		Scan.Samples = MoveTemp(DebugState->Capture);
		Scan.Lanes = Report.lanes;
		Scan.TrackHalfWidthCm = Report.track_half_width_cm;
		Scan.Ms = Ms;
		Scan.ResidualCm = Tuning.MaxPlaneResidualCm;
		DebugState->Capture.Reset();
	}
	if (OutInput)
	{
		*OutInput = MoveTemp(In);
	}
	return bFound;
}

bool URammsCurbNegotiationController::IsLookInDoubt() const
{
	return bPerWheelCrossing && (LookFailures > 0 || LookMismatches > 0) && Executor && Executor->can_stop_short();
}

void URammsCurbNegotiationController::LookAgain(bool bForce)
{
	FVector2D Centre, Forward;
	if (!LocateChassis(Centre, Forward))
	{
		return;
	}
	// (After one that found something in its way, or nothing to go by, the robot brakes: it looks again at once, not further on.)
	const bool bSoon = IsLookInDoubt() && FMath::Abs(Elapsed - LastLookSeconds) >= LookInDoubtSeconds;
	if (!bForce && !bSoon && bHasLastLook && FVector2D::Distance(Centre, LastLookCentre) < rammp::curb::kRedetectEveryCm)
	{
		return;
	}
	LastLookSeconds = Elapsed;
	LastLookCentre = Centre;
	bHasLastLook = true;

	auto Note = [this](const FString& What) {
		const FString Line = FString::Printf(TEXT("t=%5.2fs %s"), Elapsed, *What);
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	};
	// With legs moving the robot no longer stands as it did at the start, so
	// the look does not check it does; and it measures the far depth without
	// judging it, which is the verdict below.
	const bool		  bBeforeLift = bPerWheelCrossing ? (Executor && !Executor->has_crossing_begun()) : StepIndex <= 1;
	// (With the wheels the drive stance holds up on their way over by name, the robot can still stop short: what comes in its
	// way counts as before, though the plan stands. The per-axle gait does not wait.)
	const bool		  bCanStop = bPerWheelCrossing ? (Executor && Executor->can_stop_short()) : StepIndex <= 1;
	const bool		  bWaitedOut = !bPerWheelCrossing || LookDoubtSeconds >= LookDoubtMostSeconds;
	FRammsCurbTerrain Seen;
	FString			  Why;
	if (!DetectTerrain(/*bBeforeStart=*/false, Seen, Why, nullptr))
	{
		if (Why != LastLookFailure)
		{
			Note(FString::Printf(TEXT("looked again and found nothing to use (%s); keeping the terrain it has"), *Why));
			LastLookFailure = Why;
		}
		// One such look is a glitch; one after another, for as long as somebody takes to pass, there is something it
		// cannot cross, or it no longer sees what it is about to.
		if (bCanStop && ++LookFailures >= LookMismatchLooks && bWaitedOut)
		{
			Finish(ERammsCurbPhase::Faulted,
				FString::Printf(TEXT("terrain not as detected: looking again on the approach, %d times in a row, %s"), LookFailures, *Why));
		}
		return;
	}
	LastLookFailure.Reset();
	LookFailures = 0;
	// A look that moved anything more than kRedetectRejectCm (the traces and fits
	// good to kTerrainToleranceCm) is thrown away: a glitch, not a refinement.
	// But one look after another finding a surface or the edge further off
	// than TerrainMismatchCm is no glitch: the terrain is not as the crossing
	// was planned on, and it stops.
	const rammp::curb::TerrainChange Change = rammp::curb::compare_terrain(RammsCurb::ToLib(ActiveTerrain), RammsCurb::ToLib(Seen));
	if (Change.max_cm() > rammp::curb::kRedetectRejectCm + rammp::curb::kTerrainToleranceCm || Change.max_deg() > rammp::curb::kRedetectRejectDeg)
	{
		Note(FString::Printf(TEXT("looked again and threw it away: it moved %s"), *RammsCurb::FromLib(Change.describe())));
		if (bPerWheelCrossing && bCanStop && Change.max_cm() > Tuning.TerrainMismatchCm + rammp::curb::kTerrainToleranceCm)
		{
			++LookMismatches;
			LookMismatchCm = FMath::Max(LookMismatchCm, Change.max_cm());
			if (LookMismatches >= LookMismatchLooks && bWaitedOut)
			{
				Finish(ERammsCurbPhase::Faulted,
					FString::Printf(TEXT("terrain not as detected: looking again on the approach, %d times in a row, the terrain was %s from the one the "
										 "crossing runs on (up to %.1f cm, more than TerrainMismatchCm %.1f)"),
						LookMismatches, *RammsCurb::FromLib(Change.describe()), LookMismatchCm, Tuning.TerrainMismatchCm));
			}
		}
		else
		{
			LookMismatches = 0;
		}
		return;
	}
	LookMismatches = 0;
	// Before the first lift the whole terrain is refined; after it -- the far
	// side still unconfirmed -- only how deep that is.
	FRammsCurbTerrain Blended = RammsCurb::FromLib(rammp::curb::blend_terrain(
		RammsCurb::ToLib(ActiveTerrain), RammsCurb::ToLib(Seen), rammp::curb::kRedetectBlend, rammp::Vec2d(Heading.X, Heading.Y)));
	if (bForce)
	{
		// (At rest short of the edge, how deep it is now is what counts: what passed over it earlier is gone.)
		Blended.FarDepthCm = Seen.FarDepthCm;
		Blended.bFarDepthObserved = Seen.bFarDepthObserved;
	}
	if (bBeforeLift)
	{
		ActiveTerrain = Blended;
	}
	else
	{
		ActiveTerrain.FarDepthCm = Blended.FarDepthCm;
		ActiveTerrain.bFarDepthObserved = Blended.bFarDepthObserved;
	}

	if (bCanStop && ActiveTerrain.bFarDepthObserved && ActiveTerrain.FarDepthCm < FarDepthNeededCm)
	{
		// Its end in view now, nearer than the robot needs: taken to be deep enough before, it is not any more, and the
		// robot stops at the commit point.
		bFarDepthPending = true;
	}
	if (bFarDepthPending)
	{
		FString Verdict;
		switch (rammp::curb::far_depth_verdict(RammsCurb::ToLib(ActiveTerrain), FarDepthNeededCm, RammsCurb::LibOut(Verdict).Pointer()))
		{
			case rammp::curb::FarDepth::ENOUGH:
				bFarDepthPending = false;
				FarDepthWhy.Reset();
				Note(FString::Printf(TEXT("far side confirmed: %.0f cm deep%s, the robot needs %.0f"), ActiveTerrain.FarDepthCm,
					ActiveTerrain.bFarDepthObserved ? TEXT("") : TEXT(" at least"), FarDepthNeededCm));
				break;
			case rammp::curb::FarDepth::TOO_SHALLOW:
				// Seen to be too shallow: the stop at the commit point stands,
				// and the crossing refuses there.
				if (FarDepthWhy != Verdict)
				{
					Note(FString::Printf(TEXT("far side: %s; stopping short of the edge"), *Verdict));
				}
				FarDepthWhy = Verdict;
				break;
			default:
				FarDepthWhy = Verdict;
				break;
		}
	}

	const rammp::curb::TerrainChange Drift = rammp::curb::compare_terrain(RammsCurb::ToLib(PlannedTerrain), RammsCurb::ToLib(ActiveTerrain));
	if (bBeforeLift && (Drift.max_cm() > rammp::curb::kReplanCm || Drift.max_deg() > rammp::curb::kReplanDeg) && bPerWheelCrossing)
	{
		if (!bReplanning && !bAwaitingPlan)
		{
			LaunchPerWheelReplan(FString::Printf(TEXT("the terrain having moved %s"), *RammsCurb::FromLib(Drift.describe())));
		}
	}
	else if (bBeforeLift && (Drift.max_cm() > rammp::curb::kReplanCm || Drift.max_deg() > rammp::curb::kReplanDeg))
	{
		FString Failed;
		if (!Replan(Failed))
		{
			Finish(ERammsCurbPhase::Faulted, FString::Printf(TEXT("the terrain looked at again cannot be crossed: %s"), *Failed));
		}
	}
}

bool URammsCurbNegotiationController::Replan(FString& OutReason)
{
	FVector2D Centre, Forward;
	if (!LocateChassis(Centre, Forward))
	{
		OutReason = TEXT("the chassis cannot be located");
		return false;
	}
	std::vector<rammp::curb::TerrainWheel> Wheels;
	GatherTerrainWheels(Wheels);
	FRammsCurbProfile Profile = ActiveProfile;
	rammp::curb::fill_legacy_profile(RammsCurb::ToLib(ActiveTerrain), Wheels, RammsCurb::ToLib(Centre), rammp::Vec2d(Heading.X, Heading.Y), RammsCurb::LibOut(Profile));
	if (FMath::Abs(Profile.StepHeightCm) < Tuning.MinStepHeight || FMath::Abs(Profile.StepHeightCm) > Tuning.MaxStepHeight)
	{
		OutReason = FString::Printf(TEXT("the step is now %.1f cm"), Profile.StepHeightCm);
		return false;
	}

	// The old plan stays if the new one fails.
	const TArray<FStep>				OldSteps = Steps;
	const TArray<FString>			OldLines = PlanLines;
	const FVector					OldEdge = EdgePoint;
	const float						OldMinSpeed = PlannedMinSpeed;
	const float						OldMinMargin = PlannedMinMargin;
	const bool						bOldMargin = bPlannedMargin;
	const int32						OldLifted = ApproachLiftedAxle;
	const float						OldLevelIn = PlannedLevelInSeconds;
	const float						OldStepHeight = PlanStepHeight;
	const FVector2D					OldOrigin = PlanOriginXY;
	const float						OldCommit = CommitTo;
	const rammp::curb::TerrainChange Drift = rammp::curb::compare_terrain(RammsCurb::ToLib(PlannedTerrain), RammsCurb::ToLib(ActiveTerrain));
	const double					Start = FPlatformTime::Seconds();
	FString							Summary;
	if (!BuildSteps(Profile, Summary))
	{
		Steps = OldSteps;
		PlanLines = OldLines;
		EdgePoint = OldEdge;
		PlannedMinSpeed = OldMinSpeed;
		PlannedMinMargin = OldMinMargin;
		bPlannedMargin = bOldMargin;
		ApproachLiftedAxle = OldLifted;
		PlannedLevelInSeconds = OldLevelIn;
		PlanStepHeight = OldStepHeight;
		PlanOriginXY = OldOrigin;
		CommitTo = OldCommit;
		for (FLegState& State : LegState)
		{
			if (State.bHasWorld)
			{
				State.Progress = static_cast<float>(FVector::DotProduct(Horizontal(State.WheelWorld - EdgePoint), Heading));
			}
		}
		OutReason = Summary;
		return false;
	}
	const double Ms = 1000.0 * (FPlatformTime::Seconds() - Start);
	ActiveProfile = Profile;
	PlannedTerrain = ActiveTerrain;
	if (bFarDepthPending)
	{
		PlanLines.Add(FString::Printf(TEXT("far side: %s; the robot must see the rest before the front wheels are %.1f cm from the "
										   "edge (the commit point)"),
			*FarDepthWhy, -CommitTo));
	}
	if (Telemetry)
	{
		Telemetry->stats.add_replan(PlannedMinSpeed, bPlannedMargin ? std::optional<float>(PlannedMinMargin) : std::optional<float>());
	}
	const FString Line = FString::Printf(TEXT("t=%5.2fs re-planned in %.1f ms, the terrain having moved %s: %s"), Elapsed, Ms,
		*RammsCurb::FromLib(Drift.describe()), *Summary);
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	for (const FString& Plan : PlanLines)
	{
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb]   %s"), *Plan);
	}
	return true;
}

float URammsCurbNegotiationController::FarDepthStopDistance() const
{
	// The commit point is where the per-axle gait's legs start to move for
	// the first axle, PrepareDistance short of its first window (CommitTo:
	// the approach's end before the level-in moved it earlier), and nothing
	// has yet been readied for the edge. Measured as the approach's end is,
	// by the trailing front wheel along the heading from the edge's near end.
	// Braking to a stop there leaves the servo and wheel-loop lag (a few cm
	// at cruise) well short of any window.
	if (Steps.Num() > 0 && Steps[0].Phase == ERammsCurbPhase::Approach)
	{
		return CommitTo - AxleProgress(ERammsCurbAxle::Front);
	}
	// A plan with no approach: each wheel's first window -- on a climb
	// FaceMargin short of the face at its tyre's front, on a descent
	// EdgeMargin short of the lip at its centre.
	const bool bClimb = ActiveProfile.StepHeightCm > 0.0f;
	float	   Least = TNumericLimits<float>::Max();
	for (int32 i = 0; i < Legs.Num() && i < LegState.Num(); ++i)
	{
		if (!LegState[i].bHasWorld)
		{
			continue;
		}
		const float Window = bClimb ? -Tuning.FaceMargin - Legs[i].WheelRadiusCm : -Tuning.EdgeMargin;
		Least = FMath::Min(Least, Window - LegState[i].Progress);
	}
	return Least;
}

// --- control surface -----------------------------------------------------------

void URammsCurbNegotiationController::DescribeControls(FRammsControlSurface& OutSurface) const
{
	// Offered whatever mode is active, which the drive-mode contract allows
	// for Ids no other mode uses. Starting a manoeuvre is what switches the
	// robot into this mode, and the mode selected by hand hands straight back,
	// so gating this on bDriveModeActive would leave the action unreachable.
	// Nothing moves until the mode is live: the claims and the gait wait.
	const FName Group(TEXT("Curb"));

	FRammsControlAxis Negotiate;
	Negotiate.Id = NegotiateControlId();
	Negotiate.Group = Group;
	Negotiate.DisplayName = NSLOCTEXT("Ramms", "CurbNegotiate", "Cross curb ahead");
	Negotiate.Kind = ERammsControlKind::Action;
	Negotiate.Units = ERammsControlUnits::None;
	Negotiate.bReadback = false;
	Negotiate.Order = 0;
	OutSurface.Add(Negotiate);

	FRammsControlAxis Stop = Negotiate;
	Stop.Id = AbortControlId();
	Stop.DisplayName = NSLOCTEXT("Ramms", "CurbAbort", "Stop curb crossing");
	Stop.Order = 1;
	OutSurface.Add(Stop);

	OutSurface.Add(RammsCurb::MakeOverrideControl(2));

	FRammsControlAxis State;
	State.Id = PhaseControlId();
	State.Group = Group;
	State.DisplayName = NSLOCTEXT("Ramms", "CurbPhase", "Curb crossing");
	State.Kind = ERammsControlKind::Enum;
	State.Units = ERammsControlUnits::None;
	State.bReadOnly = true;
	State.Order = 4;
	const UEnum* PhaseEnum = StaticEnum<ERammsCurbPhase>();
	for (int32 i = 0; i < PhaseEnum->NumEnums() - 1; ++i)
	{
		State.EnumLabels.Add(PhaseEnum->GetDisplayNameTextByIndex(i));
	}
	State.Range = FVector2D(0.0, FMath::Max(0, State.EnumLabels.Num() - 1));
	OutSurface.Add(State);
	OutSurface.Add(RammsCurb::MakeStatusControl(3));

	OutSurface.Add(RammsCurb::MakeAssistControl(Assist.bEnabled, 5));
	// The rider's preferences: how the next crossing runs.
	RammsCurb::DescribePreferenceControls(OutSurface, Preferences, 6);

	// The rider's stick (Stick), while a crossing has the robot: the drive
	// controls every drive mode offers, so that the stick a rider holds reaches
	// whichever mode has the robot. Strafe too: pushed sideways is a pause (or,
	// past where the rear wheels can touch down, finishes in place). Forward
	// paired as the mode the crossing came from pairs it (StickSideAxis,
	// RammsCurb::StickPairs): a stick held to the side then drives the same
	// control on into the mode handed back to, rather than waiting there for
	// centre. Either way the crossing reads turn and strafe alike.
	if (bDriveModeActive && Stick.bRequired)
	{
		const RammsCurb::FStickPairs Pairs = RammsCurb::StickPairs(StickSideAxis);
		FRammsControlAxis			 Forward;
		Forward.Id = RammsControlIds::Drive::Forward();
		Forward.Group = RammsControlIds::Groups::Drive();
		Forward.DisplayName = NSLOCTEXT("Ramms", "CurbStickForward", "Forward");
		Forward.Kind = ERammsControlKind::Continuous;
		Forward.Units = ERammsControlUnits::Normalized;
		Forward.Range = FVector2D(-1.0, 1.0);
		Forward.Order = 0;
		Forward.PairedAxis = Pairs.Forward;
		OutSurface.Add(Forward);

		FRammsControlAxis Turn = Forward;
		Turn.Id = RammsControlIds::Drive::Turn();
		Turn.DisplayName = NSLOCTEXT("Ramms", "CurbStickTurn", "Turn");
		Turn.Order = 1;
		Turn.PairedAxis = Pairs.Turn;
		OutSurface.Add(Turn);

		FRammsControlAxis Strafe = Forward;
		Strafe.Id = RammsControlIds::Drive::Strafe();
		Strafe.DisplayName = NSLOCTEXT("Ramms", "CurbStickStrafe", "Strafe");
		Strafe.Order = 2;
		Strafe.PairedAxis = Pairs.Strafe;
		OutSurface.Add(Strafe);
	}

	// The debug view's switches (DebugView), a group of their own: every layer's, described as RAMMP Gen1's are
	// (RammsCurbScope), so a switch reads the same on either robot.
	RammsCurb::DescribeViewControls(OutSurface, DebugView, RammsCurb::ViewLayer::All);
}

namespace
{
	/** The stick's component a drive control Id names (X forward, Y turn, Z
	 *  strafe), else null. */
	template <typename TVector>
	auto StickAxis(TVector& Stick, FName Id) -> decltype(&Stick.X)
	{
		return Id == RammsControlIds::Drive::Forward() ? &Stick.X
			: Id == RammsControlIds::Drive::Turn()	   ? &Stick.Y
			: Id == RammsControlIds::Drive::Strafe()   ? &Stick.Z
													   : nullptr;
	}
} // namespace

bool URammsCurbNegotiationController::ApplyControl(FName Id, float Value)
{
	if (bDriveModeActive && Stick.bRequired)
	{
		if (double* Axis = StickAxis(StickInput, Id))
		{
			// (No number is no push: clamped, it read as full forward.)
			*Axis = FMath::IsFinite(Value) ? FMath::Clamp(static_cast<double>(Value), -1.0, 1.0) : 0.0;
			return true;
		}
	}
	const int32 Index = FMath::RoundToInt(Value);
	if (Id == RammsCurb::AssistControlId())
	{
		if ((Index != 0) != Assist.bEnabled)
		{
			Assist.bEnabled = Index != 0;
			UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': curb assist %s"), *GetNameSafe(GetOwner()), Assist.bEnabled ? TEXT("on") : TEXT("off"));
		}
		return true;
	}
	if (RammsCurb::ApplyPreferenceControl(Preferences, Id, Value))
	{
		return true;
	}
	// The debug view's switches.
	return RammsCurb::ApplyViewControl(DebugView, RammsCurb::ViewLayer::All, Id, Value);
}

FRammsCurbTuning URammsCurbNegotiationController::GetCrossingTuning() const
{
	return RammsCurb::ApplyPreferences(Tuning, Preferences);
}

FRammsCurbTuning URammsCurbNegotiationController::CrossingTuning() const
{
	return RammsCurb::ApplyPreferences(Tuning, CrossingPreferences);
}

bool URammsCurbNegotiationController::ReadControlText(FName Id, FText& OutText) const
{
	if (Id != RammsCurb::StatusControlId())
	{
		return false;
	}
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	OutText = FText::FromString(GetStatusLine(Severity));
	return true;
}

FString URammsCurbNegotiationController::GetStatusLine(ERammsControlTextSeverity& OutSeverity) const
{
	using ESeverity = ERammsControlTextSeverity;
	OutSeverity = ESeverity::Info;
	if (const URammsRobotBaseComponent* StopBase = EnsureBase(); StopBase && StopBase->IsStopActive())
	{
		OutSeverity = ESeverity::Fault;
		return StopBase->IsPowerLost() ? TEXT("Stopped: power lost.") : TEXT("Stopped: emergency stop.");
	}
	if (IsNegotiating())
	{
		const float	  Step = ActiveTerrain.bValid ? ActiveTerrain.StepHeightCm : ActiveProfile.StepHeightCm;
		const FString Crossing = FString::Printf(TEXT("%s %.1f cm"), Step >= 0.0f ? TEXT("up") : TEXT("down"), FMath::Abs(Step));
		if (Phase == ERammsCurbPhase::Paused)
		{
			OutSeverity = ESeverity::Attention;
			const FString& Why = StickWhy.IsEmpty() ? Status : StickWhy;
			return Why.StartsWith(TEXT("Paused")) || !CancelledWhy.IsEmpty() ? Why : TEXT("Paused: ") + Why; // the stick's reason may say so itself
		}
		if (Phase == ERammsCurbPhase::Hold)
		{
			// The executor's "Hold: <what for>".
			FString For = Status;
			For.RemoveFromStart(TEXT("Hold"));
			For.RemoveFromStart(TEXT(": "));
			if (For.IsEmpty())
			{
				For = TEXT("a wheel's turn to go on");
			}
			OutSeverity = ESeverity::Attention;
			return HoldSeconds >= 1.0 ? FString::Printf(TEXT("Waiting (%.0f of %.0f s): %s"), HoldSeconds, rammp::curb::kHoldTimeoutSeconds, *For)
									  : TEXT("Waiting: ") + For;
		}
		const FString SeatWords = SeatHeightWords();
		return FString::Printf(TEXT("Crossing %s: %s"), *Crossing, *Status) + (SeatWords.IsEmpty() ? FString() : TEXT("; ") + SeatWords);
	}
	if (bRetryPending)
	{
		OutSeverity = ESeverity::Attention;
		return TEXT("Faulted, trying again: ") + FirstFaultWhy;
	}
	// Stopped astride the curb by the robot's stop: said first, whatever was asked since.
	const FString Astride = AstrideWords(), Stopped = RammsCurb::FAssistStop::Words(Assist, AssistStop.Get(), AssistStopBehind.Get());
	if (!Astride.IsEmpty())
	{
		OutSeverity = ESeverity::Attention;
		return !Stopped.IsEmpty()					   ? Astride + TEXT(" ") + Stopped
			: !Status.IsEmpty() && Status != EndStatus ? Astride + TEXT(" Not crossing: ") + Status
													   : Astride;
	}
	// Curb assist has stopped the robot short of a curb it does not cross, or lets the rider drive on over it.
	if (!Stopped.IsEmpty())
	{
		OutSeverity = ESeverity::Attention;
		return Stopped;
	}
	// A start refused since the last crossing ended says why; else how that one ended.
	if (!Status.IsEmpty() && Status != EndStatus)
	{
		OutSeverity = ESeverity::Attention;
		return TEXT("Not crossing: ") + Status;
	}
	const FString Again = RetryHere() ? (Assist.bEnabled ? FString(TEXT(" Cross curb ahead, or let go of the stick and push forward again, to try again."))
														 : FString(TEXT(" Cross curb ahead to try again.")))
									  : FString();
	switch (Phase)
	{
		case ERammsCurbPhase::Done:
		{
			const FString SeatWords = SeatHeightWords();
			return TEXT("Done: ") + Status + (SeatWords.IsEmpty() ? FString() : TEXT("; ") + SeatWords);
		}
		case ERammsCurbPhase::Aborted:
			OutSeverity = ESeverity::Attention;
			return (bStopping ? TEXT("Stopping: ") : TEXT("Stopped: ")) + Status + TEXT(".") + Again;
		case ERammsCurbPhase::Faulted:
			OutSeverity = ESeverity::Fault;
			return (bRetriedOnce ? FString(TEXT("Faulted again: ")) : FString(TEXT("Faulted: "))) + Status + (bStopping ? TEXT(" (braking to rest)") : TEXT(".")) + Again;
		default:
			return Assist.bEnabled ? TEXT("Ready: drive at a curb to cross it") : TEXT("Ready");
	}
}

bool URammsCurbNegotiationController::CrossingBegun() const
{
	if (!IsNegotiating())
	{
		return false;
	}
	if (bPerWheelCrossing)
	{
		return Executor && Executor->is_running() && Executor->has_crossing_begun();
	}
	// Per axle: any step reached so far past an approach or a prepare. Each axle has its own Prepare, so the current
	// step alone does not say whether an earlier axle has already gone over.
	for (int32 i = 0; i <= StepIndex && i < Steps.Num(); ++i)
	{
		if (Steps[i].Phase != ERammsCurbPhase::Approach && Steps[i].Phase != ERammsCurbPhase::Prepare)
		{
			return true;
		}
	}
	return false;
}

FString URammsCurbNegotiationController::AstrideWords() const
{
	FVector2D Centre, Forward;
	if (!bStoppedAstride || IsNegotiating() || Phase == ERammsCurbPhase::Done || !LocateChassis(Centre, Forward) || FVector2D::Distance(Centre, StoppedAstrideXY) > 50.0)
	{
		return FString();
	}
	{
		// Back at its start since (a simulation reset): astride nothing.
		const URammsRobotBaseComponent* Base = EnsureBase();
		const double					Now = Base ? Base->GetSimulationTime() : -1.0;
		if (Now >= 0.0 && StoppedAstrideAt >= 0.0 && Now < StoppedAstrideAt - 1e-9)
		{
			return FString();
		}
	}
	// What is so, and what is not yet: this crossing is not taken up again, and the planner needs every wheel on one
	// level to begin one -- a drive stance only sets the raised wheels down on whichever level is under each.
	// (A drive mode selected here takes its stance with each raised wheel set down on whatever is under it: measured,
	// that can roll the robot off the curb and pitch the rider sharply.)
	return FString::Printf(TEXT("Stopped astride the curb (%s): this crossing is not taken up again, and none can be planned from here (the planner "
								"needs every wheel on one level). Nothing moves unless asked. Neither going on nor backing off is in the rider's "
								"controls yet: it has to be lifted clear (in the simulator, sim.reset puts it back at its start -- still stopped where "
								"the stop was set at the robot's own controls: reset it there). Selecting a drive mode here sets each raised wheel "
								"down on whatever is under it, which can roll the robot and pitch it sharply."),
		*StoppedAstrideWhy);
}

bool URammsCurbNegotiationController::RetryHere() const
{
	FVector2D Centre, Forward;
	return bRetryable && !IsNegotiating() && LocateChassis(Centre, Forward) && FVector2D::Distance(Centre, RetryAtXY) <= 50.0;
}

void URammsCurbNegotiationController::FaultHard(const FString& Why, bool bRampDown)
{
	bFaultSafety = true;
	Finish(ERammsCurbPhase::Faulted, Why, bRampDown);
}

void URammsCurbNegotiationController::CancelRetry(const FString& Why, bool bForgetHere)
{
	if (bForgetHere && bRetryable && !bRetryPending)
	{
		// Nothing pending (the retry made, or never one), but a start from here still counted as one: the status says
		// why it no longer does.
		bRetryable = false;
		Status = EndStatus = FString::Printf(TEXT("%s; then %s, so not tried again from here"), *EndStatus, *Why);
		const FString Line = FString::Printf(TEXT("t=%5.2fs not tried again from here: %s"), Elapsed, *Why);
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *Line);
		return;
	}
	if (bForgetHere)
	{
		bRetryable = false;
	}
	if (!bRetryPending)
	{
		return;
	}
	bRetryPending = false;
	Status = EndStatus = FString::Printf(TEXT("%s (not tried again: %s)"), *FirstFaultWhy, *Why);
	const FString Line = FString::Printf(TEXT("t=%5.2fs not trying again: %s"), Elapsed, *Why);
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *Line);
}

void URammsCurbNegotiationController::StepRetry(float DeltaTime)
{
	// Only from measured rest: the chassis, looked at on the simulation's clock where it keeps one, under
	// StopSpeedCmS for half a second. One not at rest within RetryRestTimeoutSeconds is not made.
	constexpr double RetryRestSeconds = 0.5;
	constexpr double RetryRestTimeoutSeconds = 10.0;
	FVector2D		 Centre, Forward;
	if (!LocateChassis(Centre, Forward))
	{
		CancelRetry(TEXT("the robot cannot be located"));
		return;
	}
	if (FVector2D::Distance(Centre, RetryAtXY) > 50.0)
	{
		// Handed back (a plan refused at rest) and driven on by the rider: not here, where it stopped.
		CancelRetry(TEXT("the robot was driven away from where it stopped"));
		return;
	}
	const URammsRobotBaseComponent* Base = EnsureBase();
	const double					SimNow = Base ? Base->GetSimulationTime() : -1.0;
	const double					Now = SimNow >= 0.0 ? SimNow : (GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0);
	if (RetryLastTime >= 0.0 && Now > RetryLastTime)
	{
		const double Dt = Now - RetryLastTime;
		const double Speed = FVector2D::Distance(Centre, RetryLastXY) / Dt;
		RetryWaitSeconds = Speed < rammp::curb::kStopSpeedCmS ? RetryWaitSeconds + Dt : 0.0;
		RetryElapsedSeconds += Dt;
	}
	else if (RetryLastTime >= 0.0 && Now < RetryLastTime)
	{
		CancelRetry(TEXT("the simulation was reset"), /*bForgetHere=*/true);
		return;
	}
	RetryLastTime = Now;
	RetryLastXY = Centre;
	if (RetryWaitSeconds < RetryRestSeconds)
	{
		if (RetryElapsedSeconds > RetryRestTimeoutSeconds)
		{
			CancelRetry(FString::Printf(TEXT("not at rest within %.0f s"), RetryRestTimeoutSeconds));
		}
		return;
	}
	bRetryPending = false;
	bRetriedOnce = true;
	const FString First = FirstFaultWhy;
	const FString Line = FString::Printf(TEXT("t=%5.2fs trying again once, from where it came to rest (the fault: %s)"), Elapsed, *First);
	StepLog.Add(Line);
	UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *Line);
	FString Why;
	if (!NegotiateStepAhead(Why))
	{
		// Still a fault: the first one, and why the second try did not begin.
		Phase = ERammsCurbPhase::Faulted;
		Status = EndStatus = FString::Printf(TEXT("%s; tried again, not begun: %s"), *First, *Why);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] '%s': %s"), *GetNameSafe(GetOwner()), *Status);
	}
}

bool URammsCurbNegotiationController::ReadTarget(FName Id, float& OutTarget) const
{
	// A switch's target is what it is set to, however it was set (the panel
	// steps from it).
	if (Id == RammsCurb::AssistControlId() || RammsCurb::ReadPreferenceControl(Preferences, Id, OutTarget))
	{
		return ReadControl(Id, OutTarget);
	}
	return RammsCurb::ReadViewControl(DebugView, RammsCurb::ViewLayer::All, Id, OutTarget);
}

bool URammsCurbNegotiationController::TriggerControl(FName Id)
{
	if (Id == NegotiateControlId())
	{
		FString	   Reason;
		const bool bStarted = NegotiateStepAhead(Reason);
		if (bStarted)
		{
			bRetriedOnce = false; // the rider's own start, made: a fault in it is tried again once, as any (a refusal leaves the count)
		}
		return bStarted;
	}
	if (Id == AbortControlId())
	{
		Abort();
		return true;
	}
	if (Id == RammsCurb::OverrideControlId())
	{
		RammsCurb::FAssistStop* const Stop = IsNegotiating() ? nullptr : RammsCurb::FAssistStop::Stopped(AssistStop.Get(), AssistStopBehind.Get());
		return Stop && Stop->DriveOn();
	}
	if (Id == RammsCurb::AssistControlId())
	{
		return ApplyControl(Id, Assist.bEnabled ? 0.0f : 1.0f); // a button on the switch flips it
	}
	return false;
}

bool URammsCurbNegotiationController::ReleaseControl(FName Id)
{
	if (bDriveModeActive && Stick.bRequired)
	{
		if (double* Axis = StickAxis(StickInput, Id))
		{
			*Axis = 0.0;
			return true;
		}
	}
	return false;
}

bool URammsCurbNegotiationController::ReadControl(FName Id, float& OutValue) const
{
	if (bDriveModeActive && Stick.bRequired)
	{
		if (const double* Axis = StickAxis(StickInput, Id))
		{
			OutValue = static_cast<float>(*Axis);
			return true;
		}
	}
	if (Id == PhaseControlId())
	{
		OutValue = static_cast<float>(Phase);
		return true;
	}
	if (Id == RammsCurb::StatusControlId())
	{
		ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
		GetStatusLine(Severity);
		OutValue = static_cast<float>(Severity);
		return true;
	}
	if (Id == RammsCurb::AssistControlId())
	{
		OutValue = Assist.bEnabled ? 1.0f : 0.0f;
		return true;
	}
	if (RammsCurb::ReadPreferenceControl(Preferences, Id, OutValue))
	{
		return true;
	}
	// The debug view's switches.
	return RammsCurb::ReadViewControl(DebugView, RammsCurb::ViewLayer::All, Id, OutValue);
}

void URammsCurbNegotiationController::GetClaimedMotorIds(TArray<FName>& OutIds) const
{
	if (!bDriveModeActive)
	{
		return;
	}
	for (const FRammsCurbLeg& Leg : Legs)
	{
		OutIds.AddUnique(Leg.Wheel.MotorId);
		if (Leg.Kind == ERammsCurbLegKind::FourBar)
		{
			OutIds.AddUnique(Leg.FourBar.CrankMotor);
		}
	}
}

// --- what the legs' motors put out, and their load caps -----------------------

void URammsCurbNegotiationController::PrimeMotorEfforts()
{
	EffortStats.Reset();
	SnapshotAgeMs.Reset();
	bLoadCapsRefused = false;
	LoadCapWouldBindTicks = LoadCapTicks = LoadCapSends = 0;
	MaxLoadShareOfW = 0.0f;
	MaxLoadLeg = INDEX_NONE;
	MaxLoadAt = 0.0f;
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base)
	{
		return;
	}
	auto Add = [&](FName Motor, const FString& Role, int32 Group) {
		if (Motor.IsNone() || EffortStats.ContainsByPredicate([Motor](const FMotorEffortStats& S) { return S.Motor == Motor; }))
		{
			return;
		}
		FMotorEffortStats& S = EffortStats.AddDefaulted_GetRef();
		S.Motor = Motor;
		S.Role = Role;
		S.Group = Group;
		FRammsMotorEffort Unused;
		Base->GetMotorEffort(Motor, 0.0, Unused); // its backend starts recording it
	};
	for (int32 i = 0; i < Legs.Num() && i < LegState.Num(); ++i)
	{
		const FLegState& S = LegState[i];
		for (int32 k = 0; k < S.NumLoadMotors; ++k)
		{
			Add(S.LoadMotors[k], S.NumLoadMotors == 1 ? TEXT("crank") : (k == 0 ? TEXT("hip A") : TEXT("hip B")), i);
		}
	}
	if (Seat.IsSet())
	{
		Add(Seat.Linkage.ProximalMotorA, TEXT("A"), -1);
		Add(Seat.Linkage.ProximalMotorB, TEXT("B"), -1);
		Add(Seat.TiltMotor, TEXT("tilt"), -1);
	}
	for (const FRammsCurbLeg& Leg : Legs)
	{
		Add(Leg.Wheel.MotorId, Leg.Name.ToString(), -2);
	}
}

void URammsCurbNegotiationController::ReadLegEfforts(float DeltaTime)
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base || LegState.Num() != Legs.Num())
	{
		return;
	}
	const bool	 bCrossing = bPerWheelCrossing && Executor && Executor->is_running();
	const double Window = FMath::Clamp(static_cast<double>(DeltaTime), 0.002, 0.5);
	const double MinJz = FMath::Max(1e-3, static_cast<double>(CVarRammsCurbLoadCapMinJz.GetValueOnGameThread()));
	const double Weight = Model && Model->mass_kg > 0.0 ? Model->mass_kg * 9.80665 : 0.0;
	double		 Latest = -1.0;
	bool		 bWouldBind = false;
	using FMotorEffortRead = TPair<FName, FRammsMotorEffort>;
	TArray<FMotorEffortRead, TInlineAllocator<12>> Read; // each motor's, read once
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		const FRammsCurbLeg& Leg = Legs[i];
		FLegState&			 S = LegState[i];
		S.bJacobian = false;
		S.bLoad = false;
		S.CapBoundShare = 0.0f;
		S.TauMeanNm = S.TauPeakNm = FVector2D::ZeroVector;
		// The leg's Jacobian where it is measured.
		if (Leg.Kind == ERammsCurbLegKind::FourBar)
		{
			FVector2D Rate = FVector2D::ZeroVector;
			if (rammp::curb::four_bar_wheel_rate(RammsCurb::GeometryToLib(Leg.FourBar), S.CrankAngle, RammsCurb::LibOut(Rate)))
			{
				S.JxCmPerRad = FVector2D(Rate.X, 0.0);
				S.JzCmPerRad = FVector2D(Rate.Y, 0.0);
				S.bJacobian = true;
			}
		}
		else if (S.FiveBar)
		{
			// The hips per cm (the inverse) probed about the measured pose, and
			// inverted: rows hips A, B; columns x, z.
			FVector2D PerX = FVector2D::ZeroVector, PerZ = FVector2D::ZeroVector;
			if (FiveBarTurnsAt(S, FVector2D(S.MeasuredX, S.MeasuredZ), PerX, PerZ))
			{
				const double Det = PerX.X * PerZ.Y - PerZ.X * PerX.Y;
				if (FMath::Abs(Det) > 1e-6)
				{
					S.TurnPerCmX = PerX;
					S.TurnPerCmZ = PerZ;
					S.JxCmPerRad = FVector2D(PerZ.Y, -PerZ.X) / Det;
					S.JzCmPerRad = FVector2D(-PerX.Y, PerX.X) / Det;
					S.bJacobian = true;
				}
			}
		}
		// What its motors put out over the frame.
		bool bRead = S.NumLoadMotors > 0;
		for (int32 k = 0; k < S.NumLoadMotors; ++k)
		{
			FRammsMotorEffort E;
			if (!Base->GetMotorEffort(S.LoadMotors[k], Window, E))
			{
				bRead = false;
				continue;
			}
			Read.Emplace(S.LoadMotors[k], E);
			S.TauMeanNm[k] = E.MeanNm;
			S.TauPeakNm[k] = E.PeakNm;
			Latest = FMath::Max(Latest, E.LatestTime);
			if (S.SentCapNm[k] != 0.0 && E.Seconds > 0.0)
			{
				// At the cap only where it narrows the motor's own range (a cap
				// past the rating leaves the rating in force).
				const double At = S.SentCapNm[k] > 0.0 ? (E.UpperNm < E.RatedUpperNm - 1e-6 ? E.AtUpperSeconds : 0.0)
													   : (E.LowerNm > E.RatedLowerNm + 1e-6 ? E.AtLowerSeconds : 0.0);
				S.CapBoundShare = FMath::Max(S.CapBoundShare, static_cast<float>(At / E.Seconds));
			}
			// The shadow caps (worked out last tick, not sent) against the frame's
			// peak.
			const double Cap = S.TorqueCapNm[k];
			bWouldBind = bWouldBind || (Cap != 0.0 && S.SentCapNm[k] == 0.0 && E.PeakNm * FMath::Sign(Cap) > FMath::Abs(Cap));
		}
		// The load its wheel carries: F = -J^-T tau (x100, N from N*m and cm).
		if (bRead && S.bJacobian)
		{
			if (S.NumLoadMotors == 1)
			{
				if (FMath::Abs(S.JzCmPerRad.X) >= MinJz && !S.bCrankClamped)
				{
					S.LoadN = static_cast<float>(-100.0 * S.TauMeanNm.X / S.JzCmPerRad.X);
					S.bLoad = true;
				}
			}
			else
			{
				S.LoadN = static_cast<float>(-100.0 * (S.TurnPerCmZ.X * S.TauMeanNm.X + S.TurnPerCmZ.Y * S.TauMeanNm.Y));
				S.bLoad = true;
			}
		}
		if (bCrossing && S.bLoad && Weight > 0.0 && S.LoadN / Weight > MaxLoadShareOfW)
		{
			MaxLoadShareOfW = static_cast<float>(S.LoadN / Weight);
			MaxLoadLeg = i;
			MaxLoadAt = static_cast<float>(Elapsed);
		}
	}
	if (!bCrossing)
	{
		return;
	}
	LoadCapWouldBindTicks += bWouldBind ? 1 : 0;
	// How far behind the physics this tick's measurements are: the published
	// snapshot's time against the latest physics step recorded.
	const double Snapshot = Base->GetSimulationTime();
	if (Latest >= 0.0 && Snapshot >= 0.0)
	{
		SnapshotAgeMs.Add(static_cast<float>((Latest - Snapshot) * 1000.0));
	}
	// The crossing's stats of every motor reported.
	for (FMotorEffortStats& St : EffortStats)
	{
		FRammsMotorEffort			  E;
		const FMotorEffortRead* const Known = Read.FindByPredicate([&St](const FMotorEffortRead& R) { return R.Key == St.Motor; });
		if (Known)
		{
			E = Known->Value;
		}
		if ((!Known && !Base->GetMotorEffort(St.Motor, Window, E)) || E.Seconds <= 0.0)
		{
			continue;
		}
		St.PeakAbsNm = FMath::Max(St.PeakAbsNm, FMath::Abs(E.PeakNm));
		St.FrameMeanAbs.Add(static_cast<float>(FMath::Abs(E.MeanNm)));
		St.RatedSeconds += E.AtRatedSeconds;
		St.CapSeconds += (E.UpperNm < E.RatedUpperNm - 1e-6 ? E.AtUpperSeconds : 0.0) + (E.LowerNm > E.RatedLowerNm + 1e-6 ? E.AtLowerSeconds : 0.0);
		St.Seconds += E.Seconds;
		const double Rated = FMath::Max(FMath::Abs(E.RatedLowerNm), FMath::Abs(E.RatedUpperNm));
		if (Rated < 1e20)
		{
			St.RatedNm = Rated;
		}
	}
}

void URammsCurbNegotiationController::ApplyLoadCaps(const rammp::curb::ExecCommand& Cmd)
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base || LegState.Num() != Legs.Num())
	{
		return;
	}
	const int32	 Mode = CVarRammsCurbLoadCap.GetValueOnGameThread();
	const double Ratio = FMath::Max(0.0, static_cast<double>(CVarRammsCurbLoadCapTractionRatio.GetValueOnGameThread()));
	const double MinJz = FMath::Max(1e-3, static_cast<double>(CVarRammsCurbLoadCapMinJz.GetValueOnGameThread()));
	const float	 Unbounded = TNumericLimits<float>::Max();
	bool		 bInForce = false;
	for (int32 i = 0; i < Legs.Num(); ++i)
	{
		FLegState&	 S = LegState[i];
		const double CapN = rammp::has(Cmd.leg_load_cap_n, i) ? Cmd.leg_load_cap_n[i] : 0.0;
		FVector2D	 Want = FVector2D::ZeroVector;
		if (Mode != 0 && CapN > 0.0 && S.bJacobian)
		{
			// The drive's reaction on a 5-bar's hips: the link its wheel hangs from
			// turns as the hips do (the wheel feed's fit), so the wheel's drive
			// torque leans on them.
			const FVector2D Gains = S.FiveBar && Drive && rammp::has(Drive->feeds, i) ? RammsCurb::FromLib(Drive->feeds[i].get_fit().get_gains()) : FVector2D::ZeroVector;
			for (int32 k = 0; k < S.NumLoadMotors; ++k)
			{
				const double Reaction = Legs[i].WheelRadiusCm * FMath::Abs(Gains.X * S.JxCmPerRad[k] + Gains.Y * S.JzCmPerRad[k]);
				double		 CapNm = 0.0;
				int32		 Sign = 0;
				if (rammp::curb::press_torque_cap(S.JxCmPerRad[k], S.JzCmPerRad[k], CapN, Ratio, Reaction, MinJz, CapNm, Sign))
				{
					Want[k] = Sign * CapNm;
				}
			}
		}
		S.TorqueCapNm = Want;
		for (int32 k = 0; k < S.NumLoadMotors; ++k)
		{
			const FName	 Motor = S.LoadMotors[k];
			const double Sent = S.SentCapNm[k];
			const double To = Mode == 1 && !bLoadCapsRefused ? Want[k] : 0.0;
			if (To == 0.0)
			{
				if (Sent != 0.0)
				{
					Base->ClearMotorTorqueLimit(Motor);
					S.SentCapNm[k] = 0.0;
				}
				continue;
			}
			bInForce = true;
			// Sent only when it moves enough to matter: the backend's table is
			// locked against the physics thread for each one.
			const bool bResend = Sent == 0.0 || FMath::Sign(Sent) != FMath::Sign(To) || FMath::Abs(To - Sent) > FMath::Max(1.0, 0.03 * FMath::Abs(Sent));
			if (!bResend)
			{
				continue;
			}
			const bool bOk = To > 0.0 ? Base->SetMotorTorqueLimit(Motor, -Unbounded, static_cast<float>(To))
									  : Base->SetMotorTorqueLimit(Motor, static_cast<float>(To), Unbounded);
			if (!bOk)
			{
				bLoadCapsRefused = true;
				const FString Line = TEXT("load caps unsupported on this backend: the legs keep their full torque");
				StepLog.Add(FString::Printf(TEXT("t=%5.2fs %s"), Elapsed, *Line));
				UE_LOG(LogRammsCurb, Warning, TEXT("[Curb] '%s' %s"), *GetNameSafe(GetOwner()), *Line);
				ClearLoadCaps();
				return;
			}
			S.SentCapNm[k] = To;
			++LoadCapSends;
		}
	}
	LoadCapTicks += bInForce ? 1 : 0;
}

void URammsCurbNegotiationController::ClearLoadCaps()
{
	URammsRobotBaseComponent* Base = BaseComponent;
	for (FLegState& S : LegState)
	{
		for (int32 k = 0; k < S.NumLoadMotors; ++k)
		{
			if (Base && !S.LoadMotors[k].IsNone())
			{
				Base->ClearMotorTorqueLimit(S.LoadMotors[k]);
			}
		}
		S.SentCapNm = S.TorqueCapNm = FVector2D::ZeroVector;
	}
}

void URammsCurbNegotiationController::EndExecutor()
{
	if (Executor)
	{
		Executor->end();
	}
	ClearLoadCaps();
}

void URammsCurbNegotiationController::LogMotorEfforts()
{
	auto Emit = [this](const FString& Line) {
		StepLog.Add(Line);
		UE_LOG(LogRammsCurb, Log, TEXT("[Curb] %s"), *Line);
	};
	auto Describe = [](const FMotorEffortStats& St) {
		TArray<float> Means = St.FrameMeanAbs;
		Means.Sort();
		const float P99 = Means.Num() > 0 ? Means[FMath::Clamp(FMath::CeilToInt(0.99 * Means.Num()) - 1, 0, Means.Num() - 1)] : 0.0f;
		// (A motor with no force limit of its own -- one held to its command's
		// range instead -- has no rating to sit at.)
		const FString Rating = St.RatedNm > 0.0 ? FString::Printf(TEXT("%.2f s at its %.0f N*m rating"), St.RatedSeconds, St.RatedNm)
												: FString(TEXT("no force limit of its own"));
		return FString::Printf(TEXT("%s peak |tau| %.0f N*m, p99 (frame means) %.0f, %s%s"), *St.Role, St.PeakAbsNm, P99, *Rating,
			St.CapSeconds > 0.0 ? *FString::Printf(TEXT(", %.2f s at its load cap"), St.CapSeconds) : TEXT(""));
	};
	bool bAny = false;
	for (const FMotorEffortStats& St : EffortStats)
	{
		bAny = bAny || St.Seconds > 0.0;
	}
	if (!bAny)
	{
		Emit(TEXT("        motors: no effort readings from this backend"));
	}
	else
	{
		// One line a leg (its load motors), one for the seat, one for the wheels.
		TArray<int32> Groups;
		for (const FMotorEffortStats& St : EffortStats)
		{
			Groups.AddUnique(St.Group);
		}
		for (const int32 G : Groups)
		{
			FString Parts;
			for (const FMotorEffortStats& St : EffortStats)
			{
				if (St.Group == G && St.Seconds > 0.0)
				{
					Parts += (Parts.IsEmpty() ? TEXT("") : TEXT("; ")) + Describe(St);
				}
			}
			if (!Parts.IsEmpty())
			{
				const FString Who = G >= 0 && Legs.IsValidIndex(G) ? Legs[G].Name.ToString() : G == -1 ? TEXT("seat")
																									   : TEXT("wheels");
				Emit(FString::Printf(TEXT("        motors: %s %s"), *Who, *Parts));
			}
		}
	}
	const int32					  Mode = CVarRammsCurbLoadCap.GetValueOnGameThread();
	const rammp::curb::ExecCounts  NoCounts;
	const rammp::curb::ExecCounts& C = Executor ? Executor->get_counts() : NoCounts;
	const TCHAR*				  How = Mode == 0 ? TEXT("off") : bLoadCapsRefused ? TEXT("unsupported")
						 : Mode == 1											   ? TEXT("on")
																				   : TEXT("shadow");
	const FString				  Most = MaxLoadLeg != INDEX_NONE && Legs.IsValidIndex(MaxLoadLeg)
						? FString::Printf(TEXT("most on one wheel %s %.0f%% of W (estimated) at %.2f s"), *Legs[MaxLoadLeg].Name.ToString(), 100.0f * MaxLoadShareOfW, MaxLoadAt)
						: FString(TEXT("no wheel's load estimated"));
	Emit(FString::Printf(TEXT("        load caps: %s; sent %d times, in force on %d ticks; bound on %d ticks, released %d times, off on %d ticks (no static "
							  "share); the shadow caps would bind on %d ticks; %s"),
		How, LoadCapSends, LoadCapTicks, C.load_cap_bound_ticks, C.load_cap_releases, C.load_cap_off_ticks, LoadCapWouldBindTicks, *Most));
	if (SnapshotAgeMs.Num() > 0)
	{
		TArray<float> Ages = SnapshotAgeMs;
		Ages.Sort();
		const auto At = [&Ages](double Q) { return Ages[FMath::Clamp(FMath::CeilToInt(Q * Ages.Num()) - 1, 0, Ages.Num() - 1)]; };
		Emit(FString::Printf(TEXT("        physics readings: median %.1f ms behind the physics (p90 %.1f, max %.1f)"), At(0.5), At(0.9), Ages.Last()));
	}
}

// --- IRammsStopParticipant ----------------------------------------------------

bool URammsCurbNegotiationController::AllowsControlWhileStopped(FName Id) const
{
	return Id.ToString().StartsWith(TEXT("curb.view."));
}

void URammsCurbNegotiationController::OnRobotStopped(ERammsStopCause Cause)
{
	ResetAssistStops();
	const FString Why = Cause == ERammsStopCause::EmergencyStop ? TEXT("emergency stop") : TEXT("power lost");
	// Ended astride the curb (a wheel already across): said for as long as the robot stands there.
	{
		FVector2D Centre, Forward;
		// (Not with every wheel across, only its stance to finish.)
		const bool bAcross = bPerWheelCrossing && Executor
			&& (Executor->get_phase() == rammp::curb::ExecPhase::SETTLE || Executor->get_phase() == rammp::curb::ExecPhase::DONE);
		if (IsNegotiating() && CrossingBegun() && !bAcross && LocateChassis(Centre, Forward))
		{
			bStoppedAstride = true;
			StoppedAstrideXY = Centre;
			StoppedAstrideWhy = Why;
			const URammsRobotBaseComponent* AstrideBase = EnsureBase();
			StoppedAstrideAt = AstrideBase ? AstrideBase->GetSimulationTime() : -1.0;
		}
		else if (IsNegotiating())
		{
			bStoppedAstride = false;
		}
	}
	// Nothing is tried again by itself from here, and nothing pending is handed back.
	CancelRetry(Why, /*bForgetHere=*/true);
	bHandBackPending = false;
	if (IsNegotiating())
	{
		// Ended where it stands, without braking to rest first (the stop has the wheels on their brakes) and
		// without a hand-back: the legs are left where the robot base holds them, a plan still being made is
		// dropped (Finish).
		bHandBackOnFinish = false;
		Finish(ERammsCurbPhase::Aborted, Why, /*bRampDown=*/false);
	}
	else if (bStopping)
	{
		EndStopping(Why, EStopEnd::Asked);
	}
	EndHandOverHold(TEXT("the robot was stopped"), /*bLeaveCommands=*/true);
	// Its own requests on the wheels' brakes go (the stop's hold them); it holds nothing itself meanwhile.
	ReleaseWheelBrakes();
	bHoldingWheels = false;
	StickInput = FVector::ZeroVector;
	DriveSpeed = 0.0f;
}

void URammsCurbNegotiationController::OnRobotStopCleared()
{
	LastSimTime = IdleSimTime = IdleHoldSimTime = -1.0;
	if (bDriveModeActive && !IsNegotiating())
	{
		// This mode has the robot: its wheels held where they stand, braked once at rest (StepWheelHold). The
		// crossing is not taken up again.
		HoldWheels();
	}
}

void URammsCurbNegotiationController::OnRobotPowerRestored()
{
	// As at BeginPlay: nothing running, nothing planned, nothing to try again; the switches as authored.
	EndExecutor();
	DropPerWheelPlan();
	++PlanGeneration;
	bAwaitingPlan = bPlanningAtRest = bReplanning = false;
	Phase = ERammsCurbPhase::Idle;
	Status.Reset();
	EndStatus.Reset();
	StickWhy.Reset();
	CancelledWhy.Reset();
	bRetryPending = bRetryable = bRetriedOnce = false;
	bStopping = false;
	bHoldingWheels = false;
	bHandOverHold = bHandOverBraked = false;
	bHandBackPending = bHandBackOnFinish = false;
	StickInput = FVector::ZeroVector;
	DriveSpeed = 0.0f;
	ReleaseWheelBrakes();
	if (AssistWatch.IsValid())
	{
		AssistWatch->Reset();
	}
	ResetAssistStops();
	Assist = AuthoredAssist;
	Preferences = AuthoredPreferences;
	LastSimTime = IdleSimTime = IdleHoldSimTime = -1.0;
}
