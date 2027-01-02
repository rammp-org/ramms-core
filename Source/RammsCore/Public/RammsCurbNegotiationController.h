// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "Components/ActorComponent.h"
#include "CoreMinimal.h"
#include "RammsControlContributor.h"
#include "RammsCurbNegotiationTypes.h"
#include "RammsDriveMode.h"
#include "RammsHUDPanelProvider.h"
#include "RammsMotionProfile.h"
#include "Templates/PimplPtr.h"

#include "RammsRobotStop.h"
#include <vector>
#include "RammsCurbNegotiationController.generated.h"

class URammsRobotBaseComponent;
class URamms5BarLinkageController;
class UCanvas;
/** The automation tests' way to the controller's private steps (the end of a crossing, the seat's take-over), which no
 *  public call reaches without a whole crossing run in a simulator. Defined only in the plugin's own tests. */
struct FRammsCurbControllerTestAccess;
class APlayerController;
struct FCollisionQueryParams;
// The curb planner and executor are a library's, rammp-mobility (Private/Curb/RammsCurbLibrary.h).
namespace rammp::curb
{
	struct CurbSchedule;
	struct DriveState;
	struct ExecCommand;
	struct ExecMeasure;
	struct FarDepthNeed;
	struct FinishStance;
	struct FiveBarGridCache;
	struct LevelState;
	struct PlannerInput;
	struct RobotModel;
	struct RunTelemetry;
	struct StepInWay;
	struct StepInWayInput;
	struct TerrainFitInput;
	struct TerrainWheel;
	class CurbPlanner;
	class Executor;
	class PlanTask;
} // namespace rammp::curb
namespace rammp::monitor
{
	struct ReadingWatch;
} // namespace rammp::monitor
namespace rammp::stability
{
	struct MeasuredSeat;
} // namespace rammp::stability
namespace RammsCurb
{
	struct FDebugPainter;
	struct FDebugViewState;
	struct FStabilityReading;
	class FAssistStop;
	class FAssistWatch;
	enum class EAssistFound : uint8;
	struct FCurbEdge;
} // namespace RammsCurb

/*
 * (Design notes, kept out of the class doc comment: UHT copies a class's doc comment into one tooltip string, which
 * MSVC caps at about 16 KB; the short summary just above the class is the tooltip.)
 *
 * The RAMMP Gen2 curb controller (the lift-drive base; URammsRammpGen1CurbController is Gen1's).
 *
 * Climbs or descends a curb by coordinating every leg and wheel of a robot
 * whose wheels each hang on a leg that can lift it: three axles, the corner
 * wheels on crank-driven 4-bars and the centre wheels on 5-bars, with drive
 * motors on the wheels (FRammsCurbLeg). The crossing keeps the robot rolling
 * and its base level wherever the legs can span the terrain, and refuses,
 * before anything moves, a crossing they cannot.
 *
 * The gait (Tuning.Gait PerWheel, the default). Every wheel crosses on its
 * own. Before anything moves the whole crossing is planned in the chassis'
 * travel along its heading (the per-wheel planner): from the terrain -- the
 * plane the robot stands on, the plane past the edge and a straight edge at
 * any angle between them -- and from what each leg can reach, how fast it
 * moves (Tuning.LegSpeed, LegAcceleration, each crank's
 * FRammsCurbLeg::MaxCrankRateRadS) and how far its servo runs behind its
 * command (ServoLagSeconds), it places each wheel's lift, carry and landing
 * windows, the chassis height and the centre wheels' fore/aft path over the
 * whole crossing, and the speed at every point, so that every lifted wheel
 * clears the terrain under it (SwingClearance), the belly clears the higher
 * surface (ChassisClearance), every carrying leg stays inside its reach
 * (LegRangeMargin) and the robot stays inside its wheels at every instant
 * (below). Its speed envelope never drops under a floor, MinSpeedFraction of
 * DriveSpeed: legs move while the robot rolls, and their moves overlap one
 * another. The planner's fallbacks are, in order: a level crossing at the
 * floor or faster; a slower level crossing (never under the floor); the base
 * tilted by the least inclination that keeps every pose, at most
 * MaxPlannedTiltDeg, eased in and out within TiltRateDegPerSec and
 * TiltAccelDegPerSec2 over only the stretch that needs it and back to level
 * after; a level crossing with planned stops (bAllowPlannedStop); else a
 * refusal that names the leg and the limit that bind. A crossing's plan is
 * made off the game thread (BeginNegotiation; CheckFeasibility plans in the
 * call), sampled on grids laid on the terrain so that the same terrain plans
 * the same whether the robot stands a little nearer or further, and checked
 * over the whole crossing before it is kept.
 *
 * The plan is then run against the robot as measured, each wheel on its own
 * state machine (Planted, Lifting, Clear, Planting, Loading, Held; see
 * GetWheelStatus) triggered by that wheel's measured distance past the edge,
 * not by time: a lift begins only where the wheels it must not be off the
 * ground with are down and the robot as measured, with that wheel up, still
 * stands inside its wheels; a landing is found by the wheel touching the
 * surface (or its leg stopping above where its servo lag model has it), then
 * takes load before the legs that carry with it lead it on. Each leg is
 * commanded a servo lag ahead along the plan, as a trapezoid at LegSpeed and
 * LegAcceleration; each lifted wheel with a motor is spun up to the ground
 * speed it will land at (bPrespinLiftedWheels). The speed is the plan's,
 * capped by each lift's deadline (the speed at which the wheel reaches its
 * window just as the leg work in front of its lift is done, predicted from
 * the legs' speeds, servo lag and how far each is behind its command now),
 * ramped at Acceleration and Deceleration. Every stop is a braking curve
 * against a hard limit -- no wheel not yet clear of the curb goes into its
 * window climbing, no loaded wheel on the high side does descending. Along
 * the way the robot slows rather than stops: besides those limits, only a
 * stop the plan itself has, a level-in it has to make standing still, a hold
 * (phase Hold: waiting on a lift permit, a re-plan or the terrain) and a
 * fault ever bring it to a standstill.
 *
 * The robot drives up to the curb in its drive mode's stance and is levelled
 * in from it -- every leg moved to its level target on an S-curve within
 * LegSpeed / LegAcceleration and the base's turn within TiltRateDegPerSec /
 * TiltAccelDegPerSec2 -- timed so that the base is level before the first
 * wheel is near its edge (made standing still first where, on the way, it
 * would have to be made under the floor speed). Rolling, a plan still being
 * made slows the robot so that its level-in keeps room; a level-in that runs
 * late slows it further rather than faulting. Once every wheel is on the far
 * side the robot rolls on until its rear tyres are FinishClearance past the
 * edge (Settle) and the crossing is Done, with the base back to level.
 *
 * The per-axle gait (Tuning.Gait PerAxle), kept as an option: both wheels of
 * an axle cross together, one axle at a time, front to rear -- Prepare (every
 * wheel down; the chassis to a height that lets this axle clear the step
 * while the other two reach their ground, the centre wheels shifted fore/aft
 * to keep the centre of mass between the axles that will carry it), Lift,
 * Advance (driving on the other two to the landing spot) and Plant -- then
 * Settle. Its chassis heights and centre shifts are planned from the terrain
 * and what each leg can reach; where no one height serves a step it lands an
 * axle further on, or follows a path through the corridor of heights every
 * leg and the belly allow (at least Tuning.MinCorridorCm wide and no steeper
 * than BaseHeightSpeed). It plans in the call, keeps the base level (never
 * tilts or plans a stop), and paces itself by the next axle's deadline the
 * same way; a step ends when the legs are measured where they were sent.
 *
 * The base is held level against gravity in both gaits. Every leg that
 * carries the robot takes its height from the plane under its own wheel --
 * the near surface until the wheel crosses, the far one after -- where the
 * wheel will be a servo lag from now, so sloped and twisted surfaces move the
 * legs, not the chassis. Lifted wheels are carried clear of the terrain on
 * their way. A gentle attitude loop (Tuning.AttitudeProportionalGain,
 * AttitudeIntegralGain) trims what is left as a pure rotation of the support
 * legs, and each surface's height is corrected by where its planted wheels
 * find it.
 *
 * Every plan keeps the robot standing well inside its wheels. The robot's
 * centre of mass (Tuning.CenterOfMass, moved by the mass each leg carries with
 * its wheel, FRammsCurbLeg::MovingMassKg against Tuning.RobotMassKg) must stay
 * at least Tuning.MinStabilityMargin inside the contacts of the wheels on the
 * ground in every pose of the plan, allowing for the shift of braking at
 * Deceleration or speeding up at Acceleration (h a / g, its height h over the
 * contacts): a two-dimensional margin, so a lift is checked across the robot
 * as well as along it. Each wheel touches where its tread meets the surface:
 * on a slope across it, at its uphill rim. The same margin is measured on
 * every tick of a crossing (GetStabilityMargin, and the run stats); the
 * per-wheel gait holds, then faults, under MinLiveStabilityMarginCm, and
 * checks the stance it drives up in against it before it begins.
 *
 * The robot drives as it does in differential mode, on its main drive wheels
 * (FRammsCurbLeg::Drive Main), with each other wheel driving or rolling free
 * by its role, side by side: a Fallback wheel takes over only while the Main
 * wheel on its side is off the ground, an Assist wheel helps throughout, a
 * Passive one only rolls. Each
 * driven wheel turns at the ground speed its centre has: the chassis' plus its
 * leg's measured fore/aft rate. A wheel motor that commands its joint relative
 * to the link it hangs from (MuJoCo's hinge) does not turn the wheel over the
 * ground at that rate when the link turns too -- as a 5-bar's (or a swing
 * arm's) does when its leg moves -- so the link's turn is measured each tick
 * (the wheel's world turn less its joint's) and taken off the command, or
 * walking the centre wheels under load drives the chassis backwards. The
 * joint's turn is the one the backend's speed loop holds: its angle's change
 * where the backend reports the angle, else its reported rate. A backend whose
 * wheel rate is the wheel's own spin in the world (Chaos, for a torque-driven
 * wheel) reports no angle, and its loop already turns the wheel over the
 * ground at the commanded rate, so there the link's turn comes out near 0, as
 * it should. Both rates are for the tick to come: what was measured
 * over the last, plus the change the servo lag model predicts under the leg
 * commands just sent (the link's share of it fitted to what was measured), so
 * that a walk starting or ending is met as it happens rather than a tick late.
 * A crossing whose commanded speed stays up while the chassis does not move
 * for Tuning.StallSeconds faults as a stall.
 *
 * Progress is measured, not dead-reckoned: each wheel's position comes from
 * the robot base (GetMotorTransform on its drive motor), and the chassis'
 * attitude from the corner crank pivots, which are fixed on the chassis.
 *
 * The step is found by tracing the world (DetectTerrainAhead): two planes,
 * the near surface the robot stands on and the far one past the edge, and a
 * straight edge between them at any angle to the heading, so neither a slope
 * nor an angle is taken for a step. The crossing begins once the far side is
 * seen to be deep enough for the whole robot, or at least
 * rammp::curb::kMinPlanFarDepthCm of it is; the approach then looks again every
 * rammp::curb::kRedetectEveryCm of travel until the first lift begins, blending
 * what it sees into the terrain (a look that moved anything by more than
 * 2 cm or 2 deg is thrown away), and rebuilds the plan when the terrain moved
 * by more than 0.5 cm or 0.5 deg from the one it was built on. The far side
 * must be seen deep enough before the approach ends -- the commit point,
 * where the legs first move for the edge, a PrepareDistance short of the
 * first wheels' window. Until it is, the approach cannot end: the robot
 * brakes at Tuning.Deceleration to rest at that point, allowing for its
 * chassis running a lag behind the command, and once at rest looks once more
 * and refuses if it still has not seen enough. The per-wheel gait crosses an
 * edge up to Tuning.MaxApproachDeg off square; the per-axle gait lifts both
 * wheels of an axle at once, so it crosses one at most
 * rammp::curb::kPerAxleMaxApproachDeg off square. It refuses a start with any
 * wheel over ground more than Tuning.MinStepHeight off the near surface.
 *
 * The rider drives the per-wheel crossing with the stick (Stick, on by
 * default): while it runs it takes the drive controls every drive mode
 * offers (drive.forward, drive.turn, drive.strafe), and it moves only while
 * the stick is held forward -- held part way, at that share of the plan's
 * speed. Let go, or pushed any other way, it pauses (phase Paused): braked
 * to rest at Tuning.Deceleration, the rate every planned pose keeps its
 * margin under, so that it can stop anywhere; no new lift or level-in
 * begins, those under way finish (a lift to clear, a landing to loaded),
 * the legs then hold and, once nothing moves, the wheels are held, braked
 * where they have brakes -- for as long as it takes: a pause is no hold,
 * times nothing out and restarts no hold's timeout. The stick held forward
 * again goes on from there. Before any leg has moved for the curb, pulled
 * back or pushed to the side for Stick.ReleaseSeconds cancels the
 * crossing; levelled in with no wheel yet lifted, held back for
 * Stick.CancelHoldSeconds, the robot at rest, does -- either way handing
 * the robot back to the drive mode it came from (phase Aborted), which
 * takes the legs back to its stance: once the legs have moved, only as the
 * stick is let go ("Cancelled -- release the stick to drive"), or that mode
 * would reverse the robot at its own speed at once.
 *
 * Backing out (Stick.bBackOut, on by default): once a wheel has begun to
 * cross, the stick held back for Stick.CancelHoldSeconds, the robot at rest,
 * sends it back the way it came (rammp::curb::Executor::turn_about): over
 * the plan's own poses, last first, as a crossing the other way that starts
 * in the middle, with every check a crossing has, at 10 cm/s at the most, for
 * as long as the stick is held back. Let go, it pauses, as ever; held forward
 * for Stick.ReleaseSeconds from there, it goes on over the curb again. Clear
 * of the edge where it came from, it rests there ("Finished -- release the
 * stick to drive") until the stick, still back, has come to centre, and is
 * Done ("backed out of the crossing", DidBackOut). From a few places there is
 * no way back that every check passes, or a wheel that has just landed by the
 * edge does not lift clear of it again from where it stands: then it says so
 * and stays paused, and forward goes on. And
 * nothing here looks at what is behind the robot. Nothing else but forward
 * moves it then, to either side only as the crossing ends (CanSteer).
 *
 * Finishing in place: once the crossing (up or down) is far enough on that
 * the rear wheels can touch down on the far surface -- nothing left of it
 * needs the robot to travel (rammp::curb::Executor::can_finish_in_place) -- the
 * stick out of forward (let go, sideways or back) for
 * Stick.FinishInPlaceConfirmSeconds no longer pauses the crossing but
 * finishes it where the robot stands: braked to rest as a pause brakes it,
 * the wheels still up set down where they are, the centre wheels walked home,
 * the chassis, the base and the seat taken to the plan's end pose, each at
 * its own rate; then handed back to the drive mode as any finish is ("...,
 * finished in place"). A pause until the confirm, from which forward goes on
 * along the plan; once begun, it holds to the end whatever the stick (forward
 * again would pull the legs, off the plan's schedule, back to it). Held
 * forward throughout, nothing changes: the pose is finished along the moving
 * path.
 *
 * Finishing in the drive stance (Ramms.Curb.FinishInStance, on by default):
 * the crossing ends in the stance of the drive mode it hands back to rather
 * than on every wheel. Once every wheel stands on the far side, while the
 * robot rolls on, the centre wheels walk to the stance's fore/aft and the
 * seat comes back to the stance's pivot -- level, along the line its crossing
 * holds, as everywhere in the crossing -- and the wheels the stance has off
 * the ground (the outdoor stance's front corners) go up together as soon as
 * the robot, as measured with them up, stands MinStabilityMargin inside the
 * wheels left down. Done waits for all of it, so the hand-back's stance
 * change has next to nothing left to move.
 *
 * At Done the stick carries on into the drive mode handed back to: held
 * forward, it drives on; held to the side, the mode turns (differential) or
 * strafes (holonomic) as its own stick mapping has it -- the crossing pairs
 * the stick's X as that mode does (StickSideAxis), so a stick held through
 * the hand-back is not made to come back to centre first. Never pulled back:
 * with the stick reading back the crossing is not handed back at all (the
 * mode would reverse the robot over the curb just crossed) but held, at rest,
 * "Finished -- release the stick to drive", until it leaves back
 * (rammp::curb::hand_back_waits); and handed back with the stick held at all
 * backward of centre (back and to the side), drive.forward is not passed on
 * -- not carried across by the selector, and a gamepad stick or key the
 * player's input bindings drive (URammsControlInputComponent) must come back
 * to centre before it drives the robot forward or back again
 * (rammp::curb::hand_back_needs_centre,
 * URammsRobotControlSurfaceComponent::RequireCentre); its sideways part
 * drives on. (A source that sets drive.forward itself -- a touch panel, a
 * script -- is not held to that: only the wait on back.) The per-axle gait
 * does not read the stick, so it is not begun while the stick is required.
 *
 * It is a drive mode ("curb"): while it runs, the other modes stand down and
 * it owns the wheels and cranks. Starting a manoeuvre selects it through the
 * robot's URammsDriveModeSelector -- on the move too: the crossing carries on
 * at the speed the robot has -- and finishing one hands back to the mode that
 * was active without stopping: the robot rolls on, the mode it returns to is
 * handed its motion (IRammsDriveMode::SeedMotion), and the selector ramps the
 * legs from where the crossing left them to that mode's stance, no faster
 * than the base may turn to the attitude that stance takes on the ground
 * (GetStanceChangeMinSeconds: within Tuning.TiltRateDegPerSec and
 * TiltAccelDegPerSec2). On a robot whose level assist is on
 * (URammsLevelAssistComponent) the legs are handed back to it first: it goes
 * on holding the base level from the pose the crossing left, and the stance
 * ramp turns the base only by what of that pose the level assist may not
 * carry (nothing, inside its reach: the ramp is timed for that turn). On ground sloping more than a degree it hands back
 * only to a mode that holds the robot still with no command
 * (IRammsDriveMode::HoldsRobotStill) -- another such mode if the one it came
 * from does not, else it keeps the robot here, its wheels held. One
 * stopped by Abort, or by a tilt, step-timeout, stall or measurement fault, keeps
 * the robot held in this mode -- per wheel, braked to rest at
 * Tuning.Deceleration (twice that where a wheel is about to meet the curb)
 * rather than at once, the legs holding their targets, then the wheels
 * braked: each held at the angle it stopped at, its speed loop asked back
 * to it, so that on a slope the robot stays put; per axle, braked at once; a
 * retry that succeeds still hands back to the mode from before. A simulation
 * reset faults it too, but hands back as well: the robot is at its start
 * pose, with nothing across a step to hold.
 *
 * The per-wheel gait checks itself as it runs, every tick (see the executor's
 * runtime checks, Private/Curb): it traces the terrain ahead of and under
 * every wheel against the planes it planned on (Tuning.TerrainMismatchCm),
 * checks each landing (LandingToleranceCm), the base against its planned
 * attitude (AttitudeFaultDeg), the robot's measured stability margin
 * (MinLiveStabilityMarginCm: a hold, then a fault), each clear wheel's rim
 * against the traced terrain, each leg against its servo lag model and each
 * lift, landing and level-in against its planned time; and before any wheel
 * has begun to cross it re-plans when the terrain, the heading or a wheel's
 * window moved from the plan. Each fault names the check, the wheel and the
 * numbers (GetStatusText).
 * Selected by hand with nothing to cross, it hands straight back -- there is
 * nothing to drive in it.
 *
 * Like the other controllers it holds only configuration, and commands motors
 * by Id through the sibling URammsRobotBaseComponent; nothing here is MuJoCo-
 * specific. Of a wheel motor it assumes only that the rate the base reports is
 * the one its speed loop holds, and that the angle it reports, where it
 * reports one (not 0), is that rate's integral.
 */
/**
 * The RAMMP Gen2 curb controller: climbs or descends a curb by coordinating every leg and wheel of the
 * lift-drive base, planned before anything moves (see the design notes above).
 */
UCLASS(ClassGroup = (Ramms), meta = (BlueprintSpawnableComponent))
class RAMMSCORE_API URammsCurbNegotiationController : public UActorComponent, public IRammsControlContributor, public IRammsDriveMode, public IRammsHUDPanelProvider, public IRammsStopParticipant
{
	GENERATED_BODY()

public:
	URammsCurbNegotiationController();

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType,
		FActorComponentTickFunction* ThisTickFunction) override;

	/** Every leg the gait moves: two per axle. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	TArray<FRammsCurbLeg> Legs;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FRammsCurbTuning Tuning;

	/** Which of the library's planners plans the per-wheel crossings
	 *  (Tuning.Gait PerWheel), by its name: "per-wheel", the search over the
	 *  centre wheels' walks, the speed and the tilt; "steady", one speed and one
	 *  height, level, planned in a fraction of the time, refusing what needs more; or one
	 *  added to it (rammp::curb::CurbPlanner). The next crossing's: one under way
	 *  is planned again by the one that planned it. A name there is not refuses
	 *  the crossing; none is "per-wheel". */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb", meta = (GetOptions = "GetPlannerNames"))
	FName Planner = TEXT("per-wheel");

	/** The planners there are, by name. */
	UFUNCTION(BlueprintPure, Category = "Curb")
	static TArray<FName> GetPlannerNames();

	/** The seat the crossing moves, where the robot has one (FRammsCurbSeat):
	 *  its pivot shifted fore and aft for the centre of mass, its platform
	 *  pitched against the base's to keep the rider level. Unset: no seat. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FRammsCurbSeat Seat;

	/** How the rider's stick drives a per-wheel crossing (FRammsCurbStick):
	 *  with Stick.bRequired, it moves only while the stick is held forward. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FRammsCurbStick Stick;

	/** Curb assist (curb.assist, Off/On): on, driving forward at a curb this
	 *  controller can cross (DetectStepAhead finds it, its edge within
	 *  Assist.TriggerDistanceCm) begins the crossing, on the move; at one
	 *  it does not cross, the robot is stopped (Assist.bStopAtRefused). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FRammsCurbAssist Assist;

	/** How the rider likes crossings run (FRammsCurbPreferences): speed, smoothness, tilt and seat travel, the sliders
	 *  curb.pref.* on the control surface -- the first three 0.5 each the tuning as it is set, seat travel at rest at 1.
	 *  They shape the next crossing planned (its planner and executor take Tuning so shaped, its planner the seat's
	 *  reach), not one under way. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FRammsCurbPreferences Preferences;

	/** Tuning as Preferences shape it: what a crossing is planned and run with. */
	UFUNCTION(BlueprintPure, Category = "Curb")
	FRammsCurbTuning GetCrossingTuning() const;

	/** Drive mode to hand back to when done. None returns to whichever mode
	 *  was active when the manoeuvre began. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FName ReturnModeId;

	/** What the debug view draws: the terrain sensed and fitted, the plan, the
	 *  robot's state, graphs (FRammsCurbDebugView). Also switched from the
	 *  robot's control panel, the "Curb view" group. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Debug")
	FRammsCurbDebugView DebugView;

	/**
	 * Plan the manoeuvre for this step without moving: true when every leg
	 * can reach what each step of the gait asks of it. OutReason says why
	 * not, or summarises the plan. With Tuning.Gait PerWheel (the default)
	 * the plan is made in the call, on the game thread, which stalls for as
	 * long as it takes: tens to a few hundred milliseconds for a level plan,
	 * several seconds -- ten or more on a hard case -- where it has to look
	 * for a tilt or a stop (its lines say how long). Ask it of a robot
	 * standing still, and not every frame; BeginNegotiation plans off the
	 * game thread.
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Curb")
	bool CheckFeasibility(FRammsCurbProfile Profile, FString& OutReason);

	/**
	 * Plan and start. False, with a reason, when the crossing cannot start
	 * from here before any plan is made -- the robot cannot be measured or is
	 * not on the near side, the active drive mode is moving it sideways (see
	 * GetCarriableMotion), the profile is not one this gait takes, the per-axle
	 * gait asked for with Stick.bRequired (it does not read the stick) -- and with
	 * the per-axle gait (Tuning.Gait PerAxle), whose plan is made in the call,
	 * when that plan refuses; nothing moves then. The per-wheel gait plans off
	 * the game thread (a plan takes tens of milliseconds to a few seconds),
	 * at rest or on the move: true means the crossing has begun with its plan
	 * being made (phase Approach), the robot held in its stance -- at rest,
	 * every wheel held where it stands; on the move, rolling on, braked short
	 * of where its level-in would have to begin -- and a refusal by the plan
	 * comes on a later tick: the phase Faulted, the status "refused at rest:
	 * <why>" (the robot handed back to the mode it came from: nothing has
	 * moved) or "refused on the move: <why>" (braked to rest and held in this
	 * mode). CheckFeasibility answers in the call instead (and stalls the
	 * game thread while it plans).
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Curb")
	bool BeginNegotiation(FRammsCurbProfile Profile, FString& OutReason);

	/**
	 * Look for a step ahead by tracing the world below the robot's path, and
	 * report it as a profile: DetectTerrainAhead, with the profile's fields
	 * derived from the terrain it found (which the profile carries). False
	 * when there is none within Tuning.DetectRange, or when what is there is
	 * not a step this will try.
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Curb")
	bool DetectStepAhead(FRammsCurbProfile& OutProfile, FString& OutReason) const;

	/**
	 * Find the terrain ahead by tracing the world in lanes along the robot's
	 * heading, across its width and Tuning.DetectRange past its front wheels:
	 * the plane it stands on, a straight edge, and the plane beyond it. False,
	 * with why, when there is no step there this controller will cross --
	 * none in range, a ramp or a bend rather than a face, an edge that is not
	 * straight or more than Tuning.MaxApproachDeg off square, a step outside
	 * Tuning.MinStepHeight..MaxStepHeight anywhere along the robot's footprint,
	 * a surface steeper than Tuning.MaxSurfaceSlopeDeg or not a plane, a far
	 * side seen to be too shallow for the robot (or too little of it in
	 * view), or the robot not standing on the near side. OutReason otherwise
	 * describes what it found. See GetDetectionText.
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Curb")
	bool DetectTerrainAhead(FRammsCurbTerrain& OutTerrain, FString& OutReason) const;

	/** The terrain the current (or last) crossing is planned on: as detected,
	 *  then refined as the approach looked again; for a profile given without
	 *  one, the level ground and square edge it stands for. Not valid before
	 *  any plan. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FRammsCurbTerrain GetActiveTerrain() const { return ActiveTerrain; }

	/** What the last DetectTerrainAhead or DetectStepAhead found, or why it
	 *  found nothing to cross -- also when it returned false, which leaves a
	 *  script no other way to read the reason. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FString GetDetectionText() const { return DetectionText; }

	/** DetectStepAhead, then BeginNegotiation on what it found. */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Curb")
	bool NegotiateStepAhead(FString& OutReason);

	/**
	 * Development and test only (not in shipping builds): BeginNegotiation on
	 * the terrain given rather than one detected -- for fault injection, a
	 * terrain off from the world's, to see the crossing's runtime checks find
	 * it. The crossing runs as on a detected terrain: the approach looks again
	 * as it closes in, and the terrain monitor traces ahead of every wheel.
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Curb", meta = (DevelopmentOnly))
	bool BeginNegotiationOnTerrain(FRammsCurbTerrain Terrain, FString& OutReason);

	/** Stop driving and hold the legs where they are sent: the per-wheel gait
	 *  braked to rest at Tuning.Deceleration (twice that where a wheel is
	 *  about to meet the curb), the per-axle gait at once. Called again while
	 *  the per-wheel gait is braking to rest (after an abort or a fault),
	 *  every wheel is braked at once. */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Curb")
	void Abort();

	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	ERammsCurbPhase GetPhase() const { return Phase; }

	/** The axle the current step is about (meaningful for Prepare / Lift /
	 *  Advance / Plant). */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	ERammsCurbAxle GetPhaseAxle() const;

	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	bool IsNegotiating() const;

	/** Whether the rider's stick turns the robot now (Tuning.SteerOutDegPerSec):
	 *  as a per-wheel crossing comes off the curb, every wheel down on the far
	 *  side or up and clear on its way there. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	bool CanSteer() const;

	/** Whether the robot is on its way back out of a crossing (Stick.bBackOut). */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	bool IsBackingOut() const;

	/** Whether the last crossing ended where it began, backed out of: Done all the same, the robot in its drive
	 *  stance clear of the curb. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	bool DidBackOut() const { return bBackedOut; }

	/** Whether the last crossing's hand-back put the rider's own seat back
	 *  (Seat.bRestoreRiderSeat: the mode handed back to took the seat's
	 *  motors to the rider's, GetHandOverStanceTargets) and no crossing has
	 *  had the seat since -- none negotiating, none braking to rest after a
	 *  fault. The seat's own controls go on with a hold that crossing
	 *  interrupted only then (URammsSeatMechanismController). */
	bool HasRestoredRiderSeat() const;

	/** One line: where it is, or why it stopped. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FString GetStatusText() const { return Status; }

	/** What curb.status shows: what the crossing is doing, or how the last one ended, and why -- "Crossing up 12.0
	 *  cm: ...", "Paused: ...", "Waiting: ...", "Faulted: ... Cross curb ahead to try again" -- and how much it needs
	 *  the rider. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FString GetStatusLine(ERammsControlTextSeverity& OutSeverity) const;

	/** A fault before any wheel has begun to cross -- the far side not yet confirmed, a plan refused on the move, a
	 *  hold that lasted, the terrain not as detected -- is tried again once by itself, from where the robot came to
	 *  rest, once it has stood measured at rest for half a second. Not a plan refused at rest (nothing has moved: the
	 *  same plan again would be refused again), not one about the robot itself (a tilt, near tipping, the base off
	 *  its planned attitude, a runaway, a robot it cannot measure), and not on a terrain given rather than detected
	 *  (BeginNegotiationOnTerrain). A stop that does not end at rest, another drive mode selected, Stop, or
	 *  a reset cancels it. A second fault stays a fault; Cross curb ahead, or curb assist and the stick pushed
	 *  forward again, tries again by hand. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	bool bRetryOnceAfterFault = true;

	/** Seconds since BeginNegotiation (frozen once it ends). */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	float GetElapsedSeconds() const { return static_cast<float>(Elapsed); }

	/** The profile the current (or last) manoeuvre was planned for. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FRammsCurbProfile GetActiveProfile() const { return ActiveProfile; }

	/** The planned steps, one line each, and a log of each step as it began. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	TArray<FString> GetPlanDescription() const { return PlanLines; }

	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	TArray<FString> GetStepLog() const { return StepLog; }

	/** Chassis pitch and roll (deg, positive nose up / +Y side up -- the side
	 *  of the legs whose Wheel.Position.Y is positive) as last measured. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FVector2D GetMeasuredTiltDeg() const { return FVector2D(MeasuredPitchDeg, MeasuredRollDeg); }

	/** Chassis origin height (cm) above the ground the crossing plans its
	 *  chassis height over, as last measured; and the height the plan is
	 *  commanding. That ground is the ground the crossing started on, carried
	 *  along with the surfaces under the wheels where they slope; on level
	 *  ground, the ground it started on. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FVector2D GetBaseHeight() const { return FVector2D(MeasuredBaseHeight, BaseHeightCmd + CorridorShiftCmd); }

	/** Each leg's wheel position along the path relative to the step edge
	 *  (cm, positive past it), in Legs order, as last measured -- it keeps the
	 *  last crossing's values once that ends. Empty until a plan has been
	 *  built. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	TArray<float> GetWheelProgress() const;

	/** Each leg's wheel-centre height in the chassis frame (cm), in Legs
	 *  order: X commanded, Y measured. Empty when never planned. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	TArray<FVector2D> GetLegHeights() const;

	/** Each wheel's bottom above the surface it follows (cm), in Legs order,
	 *  as last measured: planted, the near surface until its axle crosses the
	 *  edge and the far one after; lifted, the surface under it. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	TArray<float> GetWheelClearance() const;

	/** How the current crossing is going, or how the last one went: speeds,
	 *  stops, attitude, margins and timing, counted on every controller tick
	 *  to Done -- the speeds once the robot is moving. See FRammsCurbRunStats. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FRammsCurbRunStats GetRunStats() const;

	/** Chassis ground speed (cm/s): X the drive speed the crossing commands
	 *  (0 when none runs), Y the speed measured along the chassis heading over
	 *  the last 0.3 s of simulated time -- measured whether or not a crossing
	 *  runs. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FVector2D GetDriveSpeed() const;

	/** Each wheel's part in the crossing, in Legs order, as last measured: its
	 *  state, the surface it is on or headed for, where it is against the
	 *  edge, and how high it is over the ground under it (traced on each
	 *  call). The per-axle gait moves a wheel with its axle, so both wheels of
	 *  an axle share a state. Empty until a crossing has begun, and after a
	 *  plan made without crossing (CheckFeasibility). */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	TArray<FRammsCurbWheelStatus> GetWheelStatus() const;

	/** The robot's stability margin as last measured in a crossing (cm): how
	 *  far inside the contacts of its wheels on the ground (their convex hull)
	 *  its centre of mass stands, projected straight down, less the shift of
	 *  braking at Tuning.Deceleration or speeding up at Tuning.Acceleration
	 *  (whichever leaves less); negative outside. The centre of mass is the
	 *  robot model's (Tuning.CenterOfMass, each leg's MovingMassKg, the
	 *  seat's MechanismMassKg and PayloadMassKg) at the measured legs and
	 *  seat. It keeps the last crossing's value once that ends; 0 before any
	 *  (the debug view's graphs measure it afresh while no crossing runs). */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	float GetStabilityMargin() const { return LiveMarginCm; }

	/** The per-wheel gait's plan (Tuning.Gait PerWheel), one line per event in
	 *  the order of the chassis' travel -- each wheel's lift and landing, the
	 *  level-in, any planned tilt or stop, with the chassis height, the base's
	 *  attitude, the centre wheels' fore/aft and the speed there -- then a
	 *  summary: the plan's class (level, tilt, planned stop) and its floor
	 *  speed, least margin, narrowest corridor and timing, or why it refused.
	 *  Empty before any per-wheel plan. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	TArray<FString> GetScheduleLines() const;

	/** The base tilt (deg; X pitch nose up, Y roll +Y side up) the last
	 *  per-wheel plan calls for at its largest, each axis signed as planned:
	 *  0 when it plans the base level, and for the per-axle gait. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FVector2D GetPlannedTiltDeg() const;

	// --- IRammsDriveMode ------------------------------------------------------
	virtual FName GetDriveModeId() const override { return FName("curb"); }
	virtual FText GetDriveModeDisplayName() const override
	{
		return NSLOCTEXT("Ramms", "DriveModeCurb", "Curb");
	}
	virtual bool IsDriveModeActive() const override { return bDriveModeActive; }
	virtual void SetDriveModeActive(bool bActive) override;
	/** Its forward speed and any yaw rate, no sideways speed: a crossing
	 *  drives on the main wheels, which cannot move sideways. A crossing asked
	 *  for while the active drive mode moves the robot sideways faster than
	 *  the selector's HandOverMaxSidewaysSpeed is refused, and a mode handed
	 *  back to is held to this until its stance is in place. */
	virtual FRammsDriveMotion GetCarriableMotion(const FRammsDriveMotion& Motion) const override;
	/**
	 * How long the selector's ramp from where a crossing left the legs to the
	 * next mode's stance should take, at least, so that the base turns from
	 * its attitude now to the one that stance takes on the ground under it no
	 * faster than Tuning.TiltRateDegPerSec and TiltAccelDegPerSec2: that
	 * attitude is the ground's plus the stance's own tilt over the ground it
	 * stood on as the crossing began. 0 before any crossing.
	 */
	virtual float GetStanceChangeMinSeconds() const override;
	/** As the crossing hands the robot back (finished, called off, refused at
	 *  rest) with Seat.bRestoreRiderSeat: the seat's three motors at the rider's
	 *  own seat from before the crossing, no further forward than the seat's
	 *  limit in IncomingModeId (URammsSeatMechanismController::ModeLimits).
	 *  Nothing at any other time (a hand-back after a simulation reset, a mode
	 *  picked by hand). */
	virtual bool GetHandOverStanceTargets(FName IncomingModeId, TArray<FRammsStanceMotorTarget>& OutTargets) const override;

	// --- IRammsControlContributor --------------------------------------------
	virtual void DescribeControls(FRammsControlSurface& OutSurface) const override;
	/** The debug view's switches are writable (the "Curb view" group), and
	 *  while a crossing has the robot with Stick.bRequired, the drive controls
	 *  (the stick; released, at rest). */
	virtual bool  ApplyControl(FName Id, float Value) override;
	virtual bool  TriggerControl(FName Id) override;
	virtual bool  ReleaseControl(FName Id) override;
	virtual bool  ReadControl(FName Id, float& OutValue) const override;
	virtual bool  ReadTarget(FName Id, float& OutTarget) const override;
	virtual bool  ReadControlText(FName Id, FText& OutText) const override;
	virtual void  GetClaimedMotorIds(TArray<FName>& OutIds) const override;
	virtual int32 GetControlOrder() const override { return 5; }

	// --- IRammsStopParticipant: the robot's emergency stop and power loss (RammsRobotStop.h) ---
	//
	// A crossing under way when the robot is stopped ends there (Aborted) and
	// is never taken up again by itself: after the reset this mode holds its
	// wheels where they stand; after a power loss the controller is idle, as
	// at spawn, with its switches as authored, and a crossing must be asked
	// for again. No crossing starts while the robot is stopped.
	virtual void  OnRobotStopped(ERammsStopCause Cause) override;
	virtual void  OnRobotPowerRestored() override;
	virtual void  OnRobotStopCleared() override;
	virtual int32 GetStopOrder() const override { return -10; }
	/** The debug view's controls move nothing of the robot: usable while it is stopped. */
	virtual bool AllowsControlWhileStopped(FName Id) const override;

private:
	/** curb.assist and the crossing preferences as authored (copied at BeginPlay): what a power loss returns them to. */
	FRammsCurbAssist	  AuthoredAssist;
	FRammsCurbPreferences AuthoredPreferences;

public:
	/** Control Ids this contributes. */
	static FName NegotiateControlId() { return FName(TEXT("curb.negotiate")); }
	static FName AbortControlId() { return FName(TEXT("curb.abort")); }
	static FName PhaseControlId() { return FName(TEXT("curb.phase")); }
	/** The debug view's switches (DebugView): Sensing takes 0 Off, 1 Live,
	 *  2 Live + trail; the others 0 off, 1 on. */
	static FName ViewSensingControlId() { return FName(TEXT("curb.view.sensing")); }
	static FName ViewTerrainControlId() { return FName(TEXT("curb.view.terrain")); }
	static FName ViewPlanControlId() { return FName(TEXT("curb.view.plan")); }
	static FName ViewRobotControlId() { return FName(TEXT("curb.view.robot")); }
	static FName ViewGraphsControlId() { return FName(TEXT("curb.view.graphs")); }
	static FName ViewLabelsControlId() { return FName(TEXT("curb.view.labels")); }

	// --- IRammsHUDPanelProvider ------------------------------------------------
	/** The debug view's colour key and graphs as a HUD panel ("Curb view"),
	 *  wanted while there is something to show; with no HUD to host it they
	 *  are drawn over the viewport instead. */
	virtual void GetHUDPanels(TArray<FRammsHUDPanelDesc>& OutPanels) const override;

private:
	friend struct ::FRammsCurbControllerTestAccess;

	/** What a leg is asked to do during a step. */
	enum class ELegGoal : uint8
	{
		/** On the ground at a level. */
		Support,
		/** Clear of the ground, above a level. */
		Swing,
		/** Where it was when the manoeuvre began: the robot approaches the
		 *  step in the stance it was driving in. */
		Hold,
	};

	/** An axle's goal: what its legs do, and on which surface. Level is the
	 *  height of that surface in the level-ground plan (0 the near side,
	 *  the step height the far side; a lifted axle's, the higher of the two);
	 *  each leg follows the real surface under its own wheel. */
	struct FAxleGoal
	{
		ELegGoal Goal = ELegGoal::Support;
		float	 Level = 0.0f;
		/** On the far surface, or (lifted) headed for it. */
		bool bFar = false;
	};

	/** What the terrain does to each leg over the stretch of the crossing one
	 *  set of goals holds for (see SpanGoals). */
	struct FGoalSpan
	{
		/** The least and most each leg's wheel sits above where the
		 *  level-ground plan puts it (cm, chassis frame). */
		TArray<FVector2D> Offset;
		/** The least chassis height (cm, plan) that keeps the belly
		 *  ChassisClearance over the higher surface under it. */
		float Floor = 0.0f;
		/** The same at each sample along the stretch, evenly from SampleFrom
		 *  to SampleTo (cm of chassis travel from where the plan was made,
		 *  about SpanSampleCm apart): its belly floor, each leg's least and
		 *  most offset there ([sample * legs + leg]; a 5-bar's over the
		 *  fore/aft spread; NaN where the leg has none there -- a lifted wheel
		 *  past where it lands), and the terrain reference there (cm over
		 *  GroundZ: a plan height H puts the chassis origin at GroundZ + H +
		 *  this). */
		float			  SampleFrom = 0.0f;
		float			  SampleTo = 0.0f;
		TArray<float>	  SampleFloor;
		TArray<FVector2D> SampleOffset;
		TArray<float>	  SampleReference;
	};

	/** The chassis height a step that follows its corridor is planned to
	 *  hold: its world height (cm over GroundZ) every Step cm of chassis
	 *  travel from From, measured from where the plan was made
	 *  (PlanOriginXY) along the heading. */
	struct FCorridorPath
	{
		float		  From = 0.0f;
		float		  Step = 0.0f;
		TArray<float> Heights;

		bool IsValid() const { return Heights.Num() > 0 && Step > 0.0f; }
		/** The height at Travel, between the samples; held beyond either end. */
		float At(float Travel) const;
	};

	/** One set of goals, as PlanLift weighs it: the goals and their span. */
	struct FGoalSet
	{
		const FAxleGoal* Goals = nullptr;
		const FGoalSpan* Span = nullptr;
	};

	/** One step of the plan. */
	struct FStep
	{
		ERammsCurbPhase Phase = ERammsCurbPhase::Idle;
		ERammsCurbAxle	Axle = ERammsCurbAxle::Front;
		FAxleGoal		Axles[3];
		float			BaseHeight = 0.0f;
		/** Fore/aft target (cm) for each 5-bar leg, in Legs order. */
		TArray<float> LegX;
		/** Advance: the axle's wheels end the step this far past the edge. */
		float AdvanceTo = 0.0f;
		/** Approach: the front wheels end the step this far past the edge. */
		float ApproachTo = 0.0f;
		/** The step does not end before the front wheels are this far past
		 *  the edge (the level-in: where the gait's first Prepare began before
		 *  the base was levelled ahead of it). */
		float GateTo = -TNumericLimits<float>::Max();
		float SpeedFraction = 0.0f;
		/** What the terrain does to each leg over this step (planned). */
		FGoalSpan Span;
		/** No one chassis height over the terrain reference serves the whole
		 *  step: the chassis follows Corridor, a path inside the corridor of
		 *  heights every leg and the belly allow wherever the robot may be in
		 *  this axle's crossing (PlanLiftCorridor), and is kept inside the
		 *  corridor where the robot is (CorridorAt). */
		bool		  bFollowCorridor = false;
		FCorridorPath Corridor;
	};

	/** A leg's live state. */
	struct FLegState
	{
		URamms5BarLinkageController* FiveBar = nullptr;
		FVector2D					 HeightRange = FVector2D::ZeroVector;
		float						 InitialX = 0.0f;
		float						 InitialZ = 0.0f;
		float						 CmdZ = 0.0f;
		float						 CmdX = 0.0f;
		/** The wheel's fore/aft position (cm, chassis frame) at its
		 *  commanded height and fore/aft target. */
		float ModelX = 0.0f;
		/** Measured wheel centre (cm, chassis frame): a 5-bar's fore/aft
		 *  position, a 4-bar's from its crank. */
		float MeasuredX = 0.0f;
		float MeasuredZ = 0.0f;
		float Progress = 0.0f;
		/** The wheel's bottom above the surface it follows (cm). */
		float WheelBottom = 0.0f;
		/** The height the leg's command ramps towards this tick. */
		float GoalZ = 0.0f;
		/** A 5-bar's hip motors' MaxVelocity (rad/s; A, B; 0 where unbounded). */
		FVector2D HipMaxRate = FVector2D::ZeroVector;
		/** ...and their MaxAcceleration (rad/s^2; 0 where unbounded). */
		FVector2D HipMaxAccel = FVector2D::ZeroVector;
		/** The surface the wheel follows: the far one (or, lifted, headed
		 *  for it); else the near one. */
		bool bOnFar = false;
		/** How much higher (cm, chassis frame) the terrain puts the wheel than
		 *  the level-ground plan does, against the commanded reference: for a
		 *  support leg, its own surface (rammp::curb::terrain_offsets); for a
		 *  lifted one, the height it is carried clear of the terrain at. */
		float TerrainOffset = 0.0f;
		/** The attitude loop's rotation of this leg (cm), while it supports. */
		float AttitudeDz = 0.0f;
		/** Its crank was read past an end of its range this crossing, and
		 *  that was logged. */
		bool bCrankClampLogged = false;
		/** Measured wheel centre, world. */
		FVector WheelWorld = FVector::ZeroVector;
		/** The wheel's world rotation, and its joint's angle (rad; 0 from a
		 *  backend that reports none) and rate (rad/s) in the motor's sense,
		 *  as last measured, and those of the tick before. */
		FQuat WheelRotation = FQuat::Identity;
		float WheelAngle = 0.0f;
		float WheelRate = 0.0f;
		FQuat LastWheelRotation = FQuat::Identity;
		float LastWheelAngle = 0.0f;
		float LastWheelRate = 0.0f;
		bool  bHasLastWheel = false;
		/** Where the servo lag model puts the wheel centre (chassis frame; a
		 *  4-bar's fore/aft from its modelled height), and how fast it moved
		 *  it over the last tick (cm/s: x, z). */
		float	  LagX = 0.0f;
		float	  LagZ = 0.0f;
		FVector2D LagRate = FVector2D::ZeroVector;
		bool	  bHasWorld = false;

		/** The motors that carry the wheel: a 4-bar's crank (one), a 5-bar's
		 *  hips A and B (two). */
		FName LoadMotors[2];
		int32 NumLoadMotors = 0;
		/** A 4-bar's crank as last read (rad, the motor's sense), and that it
		 *  read past an end of its range (pressed against its stop, which then
		 *  carries some of the load). */
		float CrankAngle = 0.0f;
		bool  bCrankClamped = false;
		/** The leg's Jacobian at its measured pose (ReadLegEfforts): how far
		 *  its wheel moves (cm, chassis x and z) per radian of each load motor
		 *  (A, B; a 4-bar's in X only); a 5-bar's hips per cm of fore/aft and
		 *  of height (rad/cm, A and B), the inverse. */
		bool	  bJacobian = false;
		FVector2D JxCmPerRad = FVector2D::ZeroVector;
		FVector2D JzCmPerRad = FVector2D::ZeroVector;
		FVector2D TurnPerCmX = FVector2D::ZeroVector;
		FVector2D TurnPerCmZ = FVector2D::ZeroVector;
		/** What its load motors put out over the last frame (N*m, the robot's
		 *  sense; A, B): the mean and the peak; the most of the frame either sat
		 *  at the load cap sent it; the load its wheel carries, from the mean
		 *  through the Jacobian (N; the leg's own weight below its motors not
		 *  counted), and that it could be read. */
		FVector2D TauMeanNm = FVector2D::ZeroVector;
		FVector2D TauPeakNm = FVector2D::ZeroVector;
		float	  CapBoundShare = 0.0f;
		float	  LoadN = 0.0f;
		bool	  bLoad = false;
		/** Each load motor's press-side torque cap (ApplyLoadCaps; N*m, signed:
		 *  + bounds its push from above, - from below, 0 none) as worked out
		 *  this tick, and as last sent to it. */
		FVector2D TorqueCapNm = FVector2D::ZeroVector;
		FVector2D SentCapNm = FVector2D::ZeroVector;
	};

	/** One motor's effort over a crossing, for the Finish line "motors:"
	 *  (what the motors actually needed). */
	struct FMotorEffortStats
	{
		FName	Motor;
		FString Role;
		/** The line it is reported on: its leg's index; -1 the seat, -2 the
		 *  wheels. */
		int32 Group = 0;
		/** Its own rating (N*m; the larger end), as its readings report it. */
		double		  RatedNm = 0.0;
		double		  PeakAbsNm = 0.0;
		TArray<float> FrameMeanAbs;
		double		  RatedSeconds = 0.0;
		double		  CapSeconds = 0.0;
		double		  Seconds = 0.0;
	};

	URammsRobotBaseComponent* EnsureBase() const;
	bool					  ResolveLegs(FString& OutReason);
	bool					  IsPlusY(const FRammsCurbLeg& Leg) const { return Leg.Wheel.Position.Y > 0.0f; }

	/** Measure the robot as it starts, check it can start here, and build
	 *  Steps for a profile (BuildSteps). */
	bool BuildPlan(const FRammsCurbProfile& Profile, FString& OutReason);

	/** The per-wheel gait (Tuning.Gait PerWheel): measure the robot, check it
	 *  can start here, and plan the crossing on the profile's terrain (or the
	 *  level ground and square edge a profile without one stands for) with
	 *  Planner. The plan is kept (GetScheduleLines); nothing moves. */
	bool PlanPerWheel(const FRammsCurbProfile& Profile, FString& OutReason);

	/** PlanPerWheel's checks and the planner's input, without planning. */
	bool PreparePerWheel(const FRammsCurbProfile& Profile, rammp::curb::PlannerInput& OutInput, FString& OutReason);

	/** How far (s) behind the frame it is sent in a position command reaches
	 *  its servo: the robot base's physics-rate follower runs its delay behind
	 *  its commands (RammsMotion::FFollower: FCommandInterval::Delay of the
	 *  frames, CommandCadence here); without it (Ramms.Motor.
	 *  PhysicsRateProfiles 0) one step a frame, half a frame late. */
	float CommandDelaySeconds() const;

	/** The legs' position commands go through the robot base's physics-rate
	 *  follower: physics-rate profiles on (Ramms.Motor.PhysicsRateProfiles)
	 *  and a backend that keeps its own clock (MuJoCo; Chaos runs none). */
	bool RunsFollower() const;

	/** The legs' lag behind their commands (s): Tuning.ServoLagSeconds, the
	 *  servos' own, and CommandDelaySeconds on top. */
	float EffectiveServoLagSeconds() const;

	/** A 5-bar's hips at its commanded pose (rammp::curb::ExecLeg::
	 *  hip_turn_per_cm_x / hip_turn_per_cm_z): how far each turns per cm of fore/aft
	 *  and of height. False for any other leg, or where the hips are
	 *  unbounded, the pose unreachable, or no probe about it reaches. */
	bool FiveBarHipTurns(const FLegState& State, FVector2D& OutPerCmX, FVector2D& OutPerCmZ) const;
	/** FiveBarHipTurns' probes at any pose At (chassis x-z, cm), ungated. */
	bool FiveBarTurnsAt(const FLegState& State, const FVector2D& At, FVector2D& OutPerCmX, FVector2D& OutPerCmZ) const;

	// --- what the legs' motors put out, and their load caps ----------------------

	/** Every motor the crossing's report covers (the legs', the seat's, the
	 *  wheels'), each read once so its backend starts recording it. */
	void PrimeMotorEfforts();
	/** This tick's readings of the legs' motors (FLegState::TauMeanNm and
	 *  on), over the frame just gone (DeltaTime), and the crossing's stats. */
	void ReadLegEfforts(float DeltaTime);
	/** The executor's load caps (ExecCommand::leg_load_cap_n) as each load
	 *  motor's press-side torque cap (Ramms.Curb.LoadCap: 1 sent to the
	 *  motors, 2 worked out and counted only). */
	void ApplyLoadCaps(const rammp::curb::ExecCommand& Cmd);
	/** Every load cap sent taken off. */
	void ClearLoadCaps();
	/** The executor ended, and its load caps taken off with it. */
	void EndExecutor();
	/** The crossing's "motors:", "load caps:" and "physics readings:" lines. */
	void LogMotorEfforts();

	TArray<FMotorEffortStats> EffortStats;
	/** How far behind the physics the measurements were (ms; per tick). */
	TArray<float> SnapshotAgeMs;
	/** This backend cannot take the load caps (refused once this crossing). */
	bool bLoadCapsRefused = false;
	/** Ticks the shadow caps would have bound (a load motor's frame peak past
	 *  its cap), ticks the caps were sent, and how many times one was sent. */
	int32 LoadCapWouldBindTicks = 0;
	int32 LoadCapTicks = 0;
	int32 LoadCapSends = 0;
	/** The most one wheel carried (share of the weight, estimated) this
	 *  crossing: which, and when (s). */
	float MaxLoadShareOfW = 0.0f;
	int32 MaxLoadLeg = INDEX_NONE;
	float MaxLoadAt = 0.0f;

	/** The frames' interval and jitter, smoothed as the follower smooths its
	 *  commands': how often position commands go out, and how evenly -- on the
	 *  simulation's clock, as the follower stamps them, where the backend has
	 *  one (CadenceSimTime: the last frame's), else the game's. */
	RammsMotion::FCommandInterval CommandCadence;
	double						  CadenceSimTime = -1.0;

	/** The rider's preferences the crossing under way was planned with (taken
	 *  as its first plan is prepared): its re-plans keep them, the sliders
	 *  moved since shape the next crossing. */
	FRammsCurbPreferences CrossingPreferences;
	/** Tuning as CrossingPreferences shape it. */
	FRammsCurbTuning CrossingTuning() const;

	/** A per-wheel re-plan: the same input, planned off the game thread
	 *  (rammp::curb::PlanTask), the schedule swapped in by PollReplan when it is
	 *  done. A plan takes longer than a tick; a re-plan must not stall one.
	 *  Only between crossings: it measures the robot as PlanPerWheel does,
	 *  which resets what a crossing under way keeps. */
	bool StartReplan(const FRammsCurbProfile& Profile, FString& OutReason);

	/** Take a finished re-plan (each tick): adopted while the gait is PerWheel,
	 *  no crossing runs and no plan has been made since it was launched;
	 *  otherwise dropped. */
	void PollReplan();

	/** The schedule's lines and figures into what the controller reports. */
	void AdoptSchedule();

	/** Each 5-bar leg's knee-limited reach on a grid, from its controller's
	 *  SolveTarget: built once per set of legs (rammp::curb::FiveBarGridCache). */
	void EnsureFiveBarGrids();

	/** Build Steps for a profile from the state measured as the crossing
	 *  began: the edge placed from where the front wheels are now. Also how a
	 *  crossing re-plans on the approach. */
	bool BuildSteps(const FRammsCurbProfile& Profile, FString& OutReason);

	/** Whether the per-axle gait can cross an edge at the profile's angle. */
	bool PerAxleAccepts(const FRammsCurbProfile& Profile, FString& OutReason) const;

	/** Place the edge the per-axle gait reckons progress from: the profile's
	 *  EdgeDistanceCm ahead of the front wheels along the heading. Every
	 *  wheel's progress is taken against it. False when the front wheels
	 *  cannot be located. */
	bool PlaceEdge(const FRammsCurbProfile& Profile, FString& OutReason);

	/** What the terrain does to each leg while one set of goals holds, with
	 *  each 5-bar at LegX (and anywhere within FiveBarSpreadCm of it,
	 *  fore/aft): the chassis moved along the heading from where it is now by
	 *  SFrom..STo (cm), the wheels lifted in it landing once it has gone
	 *  SLand (SwingCentreZ). */
	void SpanGoals(const FAxleGoal Goals[3], const TArray<float>& LegX, float FiveBarSpreadCm, float SFrom, float STo,
		float SLand, FGoalSpan& Out) const;

	/** How high (cm, world) a lifted wheel's centre must be carried at At
	 *  (world xy), ToLandCm along the heading short of where it lands:
	 *  SwingClearance over the terrain its rim could touch (the higher side
	 *  reaching FaceMargin out over a climb's face, EdgeMargin past a
	 *  descent's lip). Climbing, over the rest of its way to the landing:
	 *  it is carried at the curb top's height from the lift on. Descending,
	 *  over its own footprint and rammp::curb::kDescentSwingLookCm ahead: it
	 *  follows the high side it is leaving, and nothing ahead rises sharply.
	 *  On level ground both are the higher surface plus the radius. */
	double SwingCentreZ(int32 LegIndex, const FVector2D& At, float ToLandCm) const;

	/** How far (cm, along the heading) leg LegIndex's axle has still to go
	 *  to its landing (its Advance step's end); 0 with none ahead. */
	float ToLandCm(int32 LegIndex) const;

	/** Measure where every wheel's surface is now, and what that makes of
	 *  each leg against the plan's level ground: the plane it follows (by its
	 *  step's goal), its bottom over it, the reference the chassis height is
	 *  planned over, each leg's terrain offset, and (DeltaTime > 0) each
	 *  surface's bias from its planted wheels. */
	void UpdateWheelSurfaces(float DeltaTime);

	/** Leg LegIndex's goal in the current step (Hold before any). */
	FAxleGoal LegGoal(int32 LegIndex) const;

	/** On the ground and carrying: not lifted, and its bottom within reach
	 *  of the surface it follows. */
	bool IsLegPlanted(int32 LegIndex) const;

	/** How high (cm, world) a wheel's bottom must be to count as clear of
	 *  the curb: SwingClearance / 2 over the curb top at its stretch of edge
	 *  (a climb), or over the surface it stands on (a descent). */
	double ClearBottomZ(int32 LegIndex) const;

	/** The attitude loop for this tick: the correction, and each support
	 *  leg's share of it (FLegState::AttitudeDz). */
	void UpdateAttitude(float DeltaTime);

	/** Latch the level-in done once the base is level and the support legs'
	 *  commands are where the terrain wants them. */
	void UpdateLevelIn();

	/** Seconds (predicted) until the level-in is done; 0 once it is. */
	float LevelInSeconds() const;

	/** The speed cap (cm/s) on a level-in that is late: the robot goes no
	 *  nearer the edge than the line the base must be level by. */
	float LateLevelCap() const;

	/** DetectTerrainAhead's work: OutInput, when given, gets what it looked
	 *  from (the wheels, the chassis centre and heading). bBeforeStart: make
	 *  the checks a crossing makes before it starts -- the robot stands on the
	 *  near side, short of the edge, and the far side is deep enough for it,
	 *  or enough of it in view to start; a look again on the approach only
	 *  measures, and the controller judges the far depth itself. It looks as
	 *  far as Tuning.DetectRange, and no less than AtLeastCm. */
	bool DetectTerrain(bool bBeforeStart, FRammsCurbTerrain& OutTerrain, FString& OutReason,
		rammp::curb::TerrainFitInput* OutInput, float AtLeastCm = 0.0f) const;
	/** DetectStepAhead's work, looking no less far than AtLeastCm. */
	bool LookForStep(float AtLeastCm, FRammsCurbProfile& OutProfile, FString& OutReason) const;

	/** Every wheel as the terrain detection sees it, from the last
	 *  measurement. */
	void GatherTerrainWheels(std::vector<rammp::curb::TerrainWheel>& Out) const;
	/** Where a look ahead is from: every wheel, the chassis' middle and heading, and the lowest wheel's bottom. False, with
	 *  why, when one cannot be located. */
	bool LocateForLook(const URammsRobotBaseComponent& Base, rammp::curb::TerrainFitInput& Out, double& OutGround, FString& OutReason) const;
	/** How far above and below that it traces (cm), looking RangeCm ahead or as far as Tuning.DetectRange: enough for the
	 *  steepest surfaces the detection accepts across the whole scan, and the largest step. */
	double LookReachCm(float RangeCm) const;
	/** The last look before a start (DetectStepAhead) found no step at all, rather than one it does not cross. */
	mutable bool bLookFoundNoStep = false;

	/** How deep the far side must be for this robot (rammp::curb::FarDepthNeed). */
	void GatherFarDepthNeed(rammp::curb::FarDepthNeed& Out) const;

	/** On the approach: look at the terrain again once the chassis has gone
	 *  rammp::curb::kRedetectEveryCm since the last look (or now, bForce), blend
	 *  it in, confirm the far depth, and re-plan when it moved. */
	void LookAgain(bool bForce);
	/** The last look, with no wheel over the edge yet, found something in the way, or no terrain that is as the crossing's: the robot
	 *  brakes until one does, or until enough of them in a row have not. */
	bool IsLookInDoubt() const;

	/** Rebuild the plan on ActiveTerrain; false, with why, when it cannot be
	 *  crossed. */
	bool Replan(FString& OutReason);

	/** While the far depth is unconfirmed: how far (cm, along the heading) the
	 *  chassis may go before the commit point (CommitTo) -- where the per-axle
	 *  gait's legs start to move for the first axle, PrepareDistance short of
	 *  that axle's first window. The approach does not end while the far
	 *  depth is pending, nor does the level-in begin. */
	float FarDepthStopDistance() const;

	/** Leg height (cm) a step asks for at chassis height BaseHeight on level
	 *  ground, plus Offset: how much higher the terrain puts its wheel. */
	float GoalHeight(int32 LegIndex, const FAxleGoal& Goal, float BaseHeight, float Offset = 0.0f) const;

	/** GoalHeight at the commanded chassis height over the terrain as it is
	 *  now, as actually sent: support legs on the surface under their own
	 *  wheel and turned by the attitude loop, lifted wheels raised further for
	 *  the chassis' measured pitch and roll. */
	float CommandedGoalHeight(int32 LegIndex, const FAxleGoal& Goal) const;

	/** A planned step's leg height at its own chassis height, the terrain
	 *  offset the middle of what it plans for that leg. */
	float PlannedGoalHeight(int32 StepIdx, int32 LegIndex) const;

	/** Whether one leg can hold a goal at BaseHeight, a 5-bar at fore/aft X,
	 *  over the terrain offsets Offset (least, most) the goal meets. */
	bool LegReachable(int32 LegIndex, const FAxleGoal& Goal, float BaseHeight, float X, const FVector2D& Offset,
		FString* OutWhy) const;

	/** Whether every leg can hold a step's goals at BaseHeight, each 5-bar at
	 *  its entry in LegX, over the terrain offsets of Span (none: level). */
	bool IsReachable(const FAxleGoal Axles[3], float BaseHeight, const TArray<float>& LegX, float ChassisFloor,
		const FGoalSpan* Span, FString* OutWhy) const;

	/** The chassis heights (cm, plan) at which every leg reaches its goal in
	 *  Goals, each 5-bar at LegX, over the terrain offsets Offset (per leg,
	 *  the least and most; NaN for none), with the belly over Floor: (least,
	 *  most); least > most when there are none. A lifted leg bounds it from
	 *  below only. OutLo/OutHi name the legs that bound it (-1: the belly, or
	 *  nothing). */
	FVector2D CorridorAt(const FAxleGoal Goals[3], TConstArrayView<FVector2D> Offset, float Floor, const TArray<float>& LegX,
		int32* OutLo = nullptr, int32* OutHi = nullptr) const;

	/** The heights (cm, chassis frame) a 5-bar leg's wheel reaches at fore/aft
	 *  X (least, most; least > most where none), from its controller. */
	FVector2D FiveBarReachAt(int32 LegIndex, float X) const;

	/** Half the belly plate (cm): Tuning.ChassisHalfExtent, or what stands
	 *  in for it. */
	FVector2D BellyHalfExtent() const;

	/** The highest ground (cm, world) under the belly plate with the chassis
	 *  origin over Origin (world xy), facing the heading. */
	double BellyTopAt(const FVector2D& Origin) const;

	/**
	 * PlanLift where no one chassis height over the terrain reference serves
	 * every set over its whole stretch: a path for the chassis' height along
	 * its travel (OutPath). At each sample, every set whose stretch reaches
	 * it may be the one in force -- a step ends when its legs are done, not
	 * at a set distance -- so the path keeps inside all their corridors
	 * (CorridorAt, in world height), Tuning.MinCorridorCm / 2 in from either
	 * side (a corridor narrower than MinCorridorCm fails), and moves no faster
	 * than Tuning.BaseHeightSpeed at the speed the robot may come in at;
	 * failing that, it fails. The path keeps as near PreferredHeight (plan)
	 * as that lets it, and LegRangeMargin further in from the corridor's
	 * sides where there is room. The centre wheels at one fore/aft offset.
	 * OutHeight: the step's plan height, the path's where the first set
	 * begins.
	 */
	bool PlanLiftCorridor(ERammsCurbAxle Axle, TArrayView<const FGoalSet> Sets, float PreferredHeight, float PreferredCenterX,
		float MinMargin, float& OutHeight, TArray<float>& OutLegX, float& OutShift, float& OutMargin, FCorridorPath& OutPath,
		FString& OutReason) const;

	/** For a step that follows its corridor: the chassis' offset from its
	 *  plan height (CorridorShiftCmd) moved towards its planned path a servo
	 *  lag ahead, kept inside the corridor at the terrain as it is now; for
	 *  any other step, back towards 0. */
	void UpdateCorridor(float DeltaTime);

	/** Pick the chassis height and centre-wheel offsets that hold every one
	 *  of Sets while Axle is lifted, each 5-bar as near PreferredCenterX as it
	 *  reaches, with the robot's stability margin (PlannedMargin) at least
	 *  MinMargin in each: braking or speeding up as it drives, or standing
	 *  still (bStanding). OutShift: the centre wheels' mean past the centre of
	 *  mass towards PreferredCenterX; OutMargin: the least margin. */
	bool PlanLift(ERammsCurbAxle Axle, TArrayView<const FGoalSet> Sets, float ChassisFloor, float PreferredHeight,
		float PreferredCenterX, float MinMargin, bool bStanding, float& OutHeight, TArray<float>& OutLegX, float& OutShift,
		float& OutMargin, FString& OutReason) const;

	/**
	 * The robot's stability margin (cm, rammp::curb::pose_margin) in a planned
	 * pose: the chassis level at plan height BaseHeight, each leg at its goal
	 * in Goals over the middle of its terrain offsets -- SampleOffset's (one
	 * per leg: a corridor sample's, FGoalSpan::SampleOffset) where that has a
	 * range for it, else the whole stretch's Span gives it -- (a lifted leg at
	 * its carry height, a held one where it began), each 5-bar at its LegX;
	 * the support legs those whose goal is Support, or Hold for an axle that
	 * began on the ground. With the shift of braking or speeding up unless
	 * bStanding.
	 */
	float PlannedMargin(const FAxleGoal Goals[3], float BaseHeight, const TArray<float>& LegX, const FGoalSpan* Span,
		bool bStanding, TConstArrayView<FVector2D> SampleOffset = TConstArrayView<FVector2D>()) const;

	/**
	 * The least shift (cm) of the centre wheels past Tuning.CenterOfMassX,
	 * towards the axle Axle lifts, that the robot model needs for a margin of
	 * MinMargin (PlannedMargin) in every one of Sets at plan height
	 * BaseHeight, whatever the legs reach; NaN when no shift up to 30 cm
	 * gives it, 0 for the centre axle (the robot then stands on its corners).
	 * For refusal reasons that say what a placement would need.
	 */
	float RequiredCentreShift(ERammsCurbAxle Axle, TArrayView<const FGoalSet> Sets, float BaseHeight, float MinMargin, bool bStanding) const;

	/** Measure the chassis and every wheel; false, with why, when the robot
	 *  cannot be measured: a wheel or pivot with no transform (none yet), or
	 *  joint readings where a 4-bar or 5-bar linkage does not close. */
	bool Measure(FString& OutReason);

	/** World height of the surface under At, tracing down from AboveZ to
	 *  BelowZ past the robot itself, and its normal there where OutNormal
	 *  is given; false when nothing is there. */
	bool TraceSurface(const FVector& At, double AboveZ, double BelowZ, double& OutZ, FVector* OutNormal = nullptr) const;

	/** Whether the ground traced under every measured wheel is the active
	 *  terrain's near surface, within MinStepHeight; false, with why, when
	 *  nothing is under a wheel or the robot is standing across a step. */
	bool WheelsStandOnNear(FString& OutReason) const;

	/** The mode to hand the robot to when there is no better choice: the
	 *  selector's initial mode, or else the first mode that is not this. */
	FName FallbackModeId() const;

	/** The active drive mode when it is not this one, else None. */
	FName OtherActiveModeId() const;

	/** True, with why, when the active drive mode is moving the robot sideways
	 *  (as the selector measures it) more than this mode carries: a crossing
	 *  would put the main wheels down sliding. */
	bool MovingSidewaysIntoCrossing(FString& OutWhy) const;

	void EnterStep(int32 Index);
	void StepPlan(float DeltaTime);
	bool LegsSettled() const;
	bool StepComplete() const;
	/** The drive speed for this tick: the ramp towards the step's speed
	 *  under the deadline cap, clamped by the braking caps. */
	float ComputeDriveSpeed(float DeltaTime) const;
	/** Whether a hard stop holds a wheel back -- one not yet clear of the
	 *  curb top short of the face, a loaded one on the high side short of the
	 *  lip -- and how far (cm, along the heading) it has left to it. */
	bool BrakingLimit(int32 LegIndex, float& OutDistanceCm) const;
	/** The deadline cap (cm/s): the speed at which the next axle to be lifted
	 *  reaches its braking point as the leg work in front of it ends; none
	 *  (the largest float) with no lift ahead. */
	float DeadlineCap() const;
	/** Predicted seconds for step Index's legs to reach its goals and settle:
	 *  from where they are now for the current step (unless bPlanned), from
	 *  the step before's goals for a later one. */
	float StepSeconds(int32 Index, bool bPlanned = false) const;
	/** Predicted seconds until the axle step Index lifts is clear of the curb
	 *  top (a climb) or the surface it stands on (a descent). */
	float LiftClearSeconds(int32 Index) const;
	/** Feed each wheel's feed-forward this tick's measurement against the
	 *  last: its leg's rates, and the turn of the link it hangs from (the
	 *  wheel's world turn about its axle less its joint's). After
	 *  AdvanceLegLag, whose model rates it takes. */
	void TrackLegRates(float DeltaTime);
	/** Tell each wheel's feed-forward what the servo lag model makes of the
	 *  leg commands just sent, over a tick of DeltaTime. */
	void PredictLegRates(float DeltaTime);
	/** A 4-bar leg's wheel fore/aft (cm, chassis frame) at wheel height Z;
	 *  Fallback where the leg cannot reach Z. */
	float FourBarX(int32 LegIndex, float Z, float Fallback) const;
	/** The ground speed (cm/s) of the planted main wheels, from their wheel
	 *  rates (with none planted, the chassis' measured speed): where a
	 *  crossing begun on the move starts its drive speed, and the speed the
	 *  commit point's braking allows the chassis' lag for. */
	float MeasuredWheelSpeed() const;
	/** Ramp every leg towards the step's goals by at most RampStep's worth. */
	void CommandLegs(float RampStep);
	/** Drive the wheels at Speed (cm/s) and YawRate (rad/s); the carrying
	 *  driven wheels Trim (cm/s) faster (the per-wheel gait's speed trim); the
	 *  chassis Lateral (cm/s) towards its +Y, through the wheels that roll
	 *  partly sideways. */
	void CommandWheels(float Speed, float YawRate, float Trim = 0.0f, float Lateral = 0.0f);
	/** The per-wheel crossing's speed trim and cross-track steer, one tick
	 *  (SpeedTrim, CrossTrackCm, CrossTrackSteerRad); the yaw rate to drive
	 *  at. TrimCapCmS: the hard braking cap binding now (cm/s), which the
	 *  speed trim never takes the wheels past. */
	float PerWheelSteering(float DeltaTime, double TrimCapCmS);
	void  StopWheels(bool bRelease);
	/** The crossing ends: Done hands back; a fault or an abort brakes the robot
	 *  to rest first (bRampDown: StepStopping, the per-wheel executor halted)
	 *  -- not a simulation reset or another mode selected, which let go at
	 *  once. */
	void Finish(ERammsCurbPhase EndPhase, const FString& Why, bool bRampDown = true);
	/** The rider's stick, one tick of a per-wheel crossing (Stick): the share
	 *  of the plan's speed it asks (OutScale), how far to the side it asks to
	 *  turn where the crossing can steer (OutTurn, -1..1, positive to the
	 *  right) and whether it pauses the
	 *  crossing -- or has it finish in place, the executor told so
	 *  (rammp::curb::Executor::FINISH_IN_PLACE; OutScale 0, not paused). False
	 *  when it has cancelled the crossing (handed back). */
	bool StepStick(float DeltaTime, double& OutScale, double& OutTurn, bool& bOutPaused);
	/** The executor has turned the robot as the stick asks: the heading held,
	 *  and the line kept to, are where the robot is now -- and stay there once
	 *  it goes straight again. */
	void FollowSteering();
	/** Which way the robot goes along its heading: 1, or -1 on its way back out of a crossing. */
	double Way() const;
	/** The crossing the other way (rammp::curb::Executor::turn_about): back out of it, or on again. False, and why in
	 *  TurnRefused, where it cannot. */
	bool TurnAbout(const FString& Why);
	/** The rider has cancelled the crossing with the stick: handed back to
	 *  the drive mode it came from. */
	void CancelByRider(const FString& Why);
	/** After a fault or an abort: one tick of braking the robot to rest, the
	 *  legs holding their targets; the wheels braked once it is at rest. */
	void StepStopping(float DeltaTime);
	/** How a braking stop ended: braked to rest, at the rider's asking (Abort), or neither -- a tilt, a runaway, a
	 *  robot it cannot measure, not at rest in time. */
	enum class EStopEnd : uint8
	{
		AtRest,
		Asked,
		Abnormal
	};
	/** Anything but AtRest cancels a pending retry; Abnormal also ends a start from where it stopped counting as one
	 *  (RetryHere). */
	void  EndStopping(const FString& Why, EStopEnd How = EStopEnd::Abnormal);
	void  SetActiveModeThroughSelector(FName ModeId);
	float AxleProgress(ERammsCurbAxle Axle) const;
	/** Hand the robot back to the drive mode NextModeId: the legs to the robot's level assist first (HandLegsBackFor),
	 *  then the mode selected. Every hand-back goes through this. */
	void HandBackTo(FName NextModeId);
	/** Tell the robot's level assist, where it has one, that the legs are about to be ramped to NextModeId's stance
	 *  (URammsLevelAssistComponent::ResumeFrom): it goes on levelling from the pose the crossing left. Before the mode
	 *  is selected, and before GetStanceChangeMinSeconds is read for the switch. Once per hand-back: a second call
	 *  changes nothing. */
	void HandLegsBackFor(FName NextModeId);

	// --- telemetry ---
	/** The chassis' horizontal centre and heading (world) from its corner
	 *  crank pivots; false when they cannot be located. */
	bool LocateChassis(FVector2D& OutCentre, FVector2D& OutForward) const;
	/** Feed the chassis-speed window: every tick, crossing or not. */
	void TrackChassisMotion();
	/** Run each leg's servo lag model on over DeltaTime under the commands
	 *  still standing, and return the largest leg error against it. */
	float AdvanceLegLag(float DeltaTime);
	/** Count this tick in the run stats. */
	void RecordRunTick(float DeltaTime, float LegErrorCm);
	/** The least gap between a lifted, clear wheel and the terrain under it,
	 *  when one is being carried across; false when none is. */
	bool MeasureSwingClearance(float& OutCm) const;
	/** The robot's stability margin as measured this tick (GetStabilityMargin):
	 *  MeasureStability's dynamic margin; false when no wheel is planted. */
	bool MeasureStabilityMargin(float& OutCm) const;
	/** The robot's stability as the crossing measures it this tick, and as the
	 *  debug view draws and graphs it while one runs: the robot model's centre
	 *  of mass at the measured legs and the seat as measured (MeasuredSeat),
	 *  through the measured chassis pose, against the contacts of the wheels
	 *  planted (IsLegPlanted), braking or speeding up as the crossing's plan and
	 *  executor take it; with bSeatAtZero, the same with the seat at its zero
	 *  pose too (Out.MarginSeatAtZero). False when no wheel is planted. */
	bool MeasureStability(RammsCurb::FStabilityReading& Out, bool bSeatAtZero = false) const;
	/** The same measured afresh while no crossing runs, for the debug view and
	 *  the stability trace alone (nothing of the crossing's state is touched):
	 *  a model of the robot built from Legs, Tuning and Seat (again whenever
	 *  any of them differs from what it was built from, however it was set,
	 *  and after each crossing resolves its legs), the legs, the chassis and
	 *  the seat read from the motors now, a wheel planted where its bottom is
	 *  within ContactToleranceCm of the ground traced under it, on that
	 *  surface as the trace finds it (its normal there) -- nothing from the
	 *  physics. */
	bool MeasureIdleStability(RammsCurb::FStabilityReading& Out, bool bSeatAtZero);
	/** This tick's reading for the debug view and the stability trace (the
	 *  crossing's while one is measured, else MeasureIdleStability), and the
	 *  physics' own where the backend reports it and bPhysics asks; kept in
	 *  DebugState for the layers and the graphs to draw. */
	void ReadDebugStability(bool bPhysics);
	/** One line of the stability trace (RammsCurb::StabilityTracePath). */
	void WriteStabilityTrace(const FString& Path) const;

	UPROPERTY(Transient)
	mutable TObjectPtr<URammsRobotBaseComponent> BaseComponent = nullptr;

	TArray<FLegState> LegState;
	TArray<FStep>	  Steps;
	int32			  StepIndex = INDEX_NONE;
	double			  StepElapsed = 0.0;
	double			  Elapsed = 0.0;

	ERammsCurbPhase	  Phase = ERammsCurbPhase::Idle;
	FRammsCurbProfile ActiveProfile;
	FString			  Status = TEXT("Idle");
	TArray<FString>	  PlanLines;
	TArray<FString>	  StepLog;
	/** What measuring the robot for a plan noticed (a crank read past its
	 *  stop), for the plan's lines. */
	TArray<FString> MeasureNotes;

	/** The step edge: a point on it and the horizontal heading it is crossed
	 *  along (world). */
	FVector EdgePoint = FVector::ZeroVector;
	FVector Heading = FVector::ForwardVector;
	/** The chassis' own horizontal forward, as last measured (Heading is the
	 *  one it holds). */
	FVector ChassisForward = FVector::ForwardVector;
	/** The chassis' origin and axes in the world, as last measured (X forward,
	 *  Y towards +Y, Z up out of the belly). */
	FVector ChassisOriginWorld = FVector::ZeroVector;
	FVector ChassisAxisX = FVector::ForwardVector;
	FVector ChassisAxisY = FVector::RightVector;
	FVector ChassisAxisZ = FVector::UpVector;
	/** World height of the ground the manoeuvre started on: the lowest wheel
	 *  bottom. The plan's chassis heights are reckoned from it, plus the
	 *  terrain reference (TerrainReferenceCmd). */
	double GroundZ = 0.0;
	/** The terrain reference (rammp::curb::terrain_offsets): the mean height of
	 *  the wheels' surfaces over GroundZ, less their levels in the plan; as
	 *  measured, and as commanded (followed at BaseHeightSpeed). The chassis'
	 *  world height is GroundZ + BaseHeightCmd + TerrainReferenceCmd. */
	double TerrainReference = 0.0;
	double TerrainReferenceCmd = 0.0;
	/** The chassis origin's world height, as last measured. */
	double MeasuredOriginZ = 0.0;
	/** The chassis origin (world xy), as last measured. */
	FVector2D ChassisOriginXY = FVector2D::ZeroVector;

	/** The physics clock at the last tick, or negative when the backend keeps
	 *  none; every rate and timeout here is in simulated seconds. */
	double LastSimTime = -1.0;
	/** Pitch and roll, low-passed, for keeping lifted wheels clear on a
	 *  tilted chassis. */
	float FilteredPitchRad = 0.0f;
	/** The base's pitch filtered slower, for the seat's tilt: it compensates
	 *  a pitch held, not a bump's brief dip (SeatPitchFilterSeconds). */
	float SeatPitchRad = 0.0f;
	float FilteredRollRad = 0.0f;

	float BaseHeightCmd = 0.0f;
	float InitialBaseHeight = 0.0f;
	float DriveSpeed = 0.0f;
	float MeasuredBaseHeight = 0.0f;
	/** How far (cm) the chassis is held off its planned height to stay in a
	 *  step's corridor (bFollowCorridor); 0 otherwise. */
	float CorridorShiftCmd = 0.0f;
	/** The chassis origin (world xy) where the steps were last built: the
	 *  plan's travel is measured from it along the heading. */
	FVector2D PlanOriginXY = FVector2D::ZeroVector;
	/** FiveBarReachAt's answers, by leg and fore/aft position (mm). */
	mutable TMap<int64, FVector2D> FiveBarReachCache;
	/** The level-in's predicted duration (s), as planned. */
	float PlannedLevelInSeconds = 0.0f;
	/** The step height (cm) the steps are planned for: the far surface's
	 *  level in the plan. */
	float PlanStepHeight = 0.0f;
	float MeasuredPitchDeg = 0.0f;
	float MeasuredRollDeg = 0.0f;
	/** Heading error, robot frame, positive when the path lies towards +Y. */
	float HeadingErrorRad = 0.0f;

	/** The mode that had the robot before this one; kept across retries. */
	FName PreviousModeId;
	bool  bDriveModeActive = false;
	bool  bWheelsDriven = false;
	/** The crossing ending now hands the robot back, as Done does (a refusal
	 *  at rest: nothing moved). */
	bool bHandBackOnFinish = false;
	/** Selected without a manoeuvre to run (picked from the mode list): hand
	 *  the robot back on the next tick, outside the selector's switch. */
	bool bHandBackPending = false;
	/** That selection was the operator's, from another mode (the mode list, the mode button), not the selector's
	 *  initial mode: the pending hand-back first tries the curb ahead, as curb.negotiate does, and hands back only
	 *  when that is refused -- saying why, which a hand-back alone never did. */
	bool bSelectedByHand = false;

	/** The wheels held where they stand (StopWheels without letting go): each
	 *  wheel's speed loop asked back towards the angle it was latched at
	 *  (rad, the motor's sense), every tick, until the wheels are driven or
	 *  let go. */
	bool		   bHoldingWheels = false;
	TArray<double> WheelHoldAngles;
	/** The wheels the hold has braked (their parking brakes,
	 *  URammsRobotBaseComponent::SetMotorBrake) once the robot came to rest
	 *  under it; their speed loops are off while they are. Opened when the
	 *  wheels are driven or let go, or when they slip. */
	TArray<FName> BrakedWheels;
	/** The physics clock at the last tick the wheels were held with no
	 *  crossing running (-1 otherwise): a reset is seen there too. */
	double IdleHoldSimTime = -1.0;
	/** The physics clock at the last tick with no crossing running (-1
	 *  before one): what the hand-over hold and the curb assist are timed by. */
	double IdleSimTime = -1.0;
	/** Latch every wheel where it stands and hold it (bHoldingWheels). */
	void HoldWheels();
	/** One tick of holding the wheels latched: on their brakes once the robot
	 *  is at rest, where they have them (RammsDrive::BrakeAtRestCmS), each
	 *  other wheel's speed loop asked back towards its angle. */
	void StepWheelHold();
	/** Open the brakes the hold closed (BrakedWheels). */
	void ReleaseWheelBrakes();
	/**
	 * The hand-over (ramms.Curb.HandOverOmniHold): after a crossing hands the
	 * robot back to a mode that does not drive its fallback wheels (the omni
	 * corners under the differential mode), those wheels are kept from rolling
	 * free until that mode has the robot -- braked while the mode asks no
	 * motion, else driven at the speed the mode's own wheels are asked -- and
	 * let go once the robot has settled, or its main wheels stand on the
	 * ground with their speed loops on their commands (not soft any more), or
	 * after HandOverHoldMaxSeconds. The legs (as FRammsCurbLeg) held, how long
	 * the hold has run, and how long each release condition has held.
	 */
	TArray<int32> HandOverWheels;
	bool		  bHandOverHold = false;
	/** The mode the robot was handed back to: the hold ends once another has it. */
	FName  HandOverModeId;
	bool   bHandOverBraked = false;
	double HandOverElapsed = 0.0;
	double HandOverSettledFor = 0.0;
	double HandOverTrackedFor = 0.0;
	/** Begin the hold for a hand-back to ModeId (when it applies). */
	void BeginHandOverHold(FName ModeId);
	/** ModeId drives the fallback (omni) wheels itself: the holonomic mode. */
	bool DrivesFallbackWheels(FName ModeId) const;
	/** One tick of it while another mode has the robot. */
	void StepHandOverHold(float DeltaTime);
	/** Let the held wheels go: no command, no brake -- or (bLeaveCommands: another
	 *  mode has the robot now, and its commands) only the brakes the hold set. */
	void EndHandOverHold(const TCHAR* Why, bool bLeaveCommands = false);
	/** Whether the drive mode ModeId holds the robot still with no command
	 *  (IRammsDriveMode::HoldsRobotStill); and the first such mode, or None. */
	bool  ModeHoldsStill(FName ModeId) const;
	FName HoldingModeId() const;
	/** The drive stance the crossing finishes in (Ramms.Curb.FinishInStance
	 *  on): the stance of the mode it is set to hand back to, in the legs'
	 *  terms -- which wheels it has off the ground and how high, the centre
	 *  wheels' fore/aft, the seat's pivot. False (Out not valid) with no such
	 *  stance. */
	bool BuildFinishStance(rammp::curb::FinishStance& Out) const;
	/** The drive mode ModeId on this actor, or null. */
	IRammsDriveMode* FindDriveMode(FName ModeId) const;
	/** The mode a crossing that has ended hands the robot back to: the one it
	 *  came from (or ReturnModeId), as long as the robot stands on ground
	 *  sloping no more than HandBackLevelDeg or that mode holds it still;
	 *  else a mode that does; else None -- it stays here, its wheels held. */
	FName HandBackModeId(FString& OutNote) const;

	/** The base's attitude (deg: pitch, roll) over the ground it stood on as
	 *  the crossing began -- its drive stance's own tilt -- for the hand-back's
	 *  stance ramp (GetStanceChangeMinSeconds). */
	FVector2D StanceAttitudeOverGround = FVector2D::ZeroVector;
	bool	  bStanceAttitudeKnown = false;
	/** The attitude (deg: pitch nose up, roll +Y side up) a stance standing
	 *  on Plane takes, the chassis facing as it does now. */
	FVector2D GroundAttitudeDeg(const FRammsCurbPlane& Plane) const;

	/** The stability margin last measured in a crossing (GetStabilityMargin). */
	float LiveMarginCm = 0.0f;

	/** What the last plan called for, for the run stats: its slowest step,
	 *  and the least stability margin it allowed (when it planned one). */
	float PlannedMinSpeed = 0.0f;
	float PlannedMinMargin = 0.0f;
	bool  bPlannedMargin = false;
	/** The one axle the stance the robot drove up in holds off the ground,
	 *  which the approach keeps up (ERammsCurbAxle as int), or INDEX_NONE. */
	int32 ApproachLiftedAxle = INDEX_NONE;
	/** Which axles were clear of the ground as the crossing began (front,
	 *  centre, rear). */
	bool bStartsLifted[3] = { false, false, false };

	/** The terrain the crossing runs on (GetActiveTerrain), and the one its
	 *  steps were last built on. */
	FRammsCurbTerrain ActiveTerrain;
	FRammsCurbTerrain PlannedTerrain;
	/** ActiveTerrain was detected, so the approach can look again; a profile
	 *  given without a terrain was not. */
	bool bTerrainDetected = false;
	/** The far side has not yet been seen as deep as the robot needs
	 *  (FarDepthNeededCm): the approach must see it before it ends (the
	 *  commit point), or come to rest there and refuse, saying FarDepthWhy. */
	bool	bFarDepthPending = false;
	float	FarDepthNeededCm = 0.0f;
	FString FarDepthWhy;
	/** The commit point (cm past the edge, the front wheels): the approach's
	 *  end as the per-axle gait sets it, PrepareDistance short of the front
	 *  wheels' first window -- kept when the level-in moves the approach's end
	 *  earlier, since the level-in readies nothing for the edge (and does not
	 *  begin while the far side is unconfirmed). */
	float CommitTo = 0.0f;
	/** Where the chassis was at the last look, and what the last failed look
	 *  said (logged once while it keeps saying it). */
	FVector2D LastLookCentre = FVector2D::ZeroVector;
	bool	  bHasLastLook = false;
	FString	  LastLookFailure;

	/** What the last detection called from outside found, or why not. */
	mutable FString DetectionText;

	// --- the debug view (DebugView; RammsCurbNegotiationDebug.cpp) ---------------

	/** What the view keeps between frames: the last detection scan's traces
	 *  (mutable: a detection is const and records them as it makes them), the
	 *  terrain monitor's probes and their trail, the graphs' samples, the
	 *  labels and the panel and overlay they are drawn in (Private/Curb; the
	 *  last four as RAMMP Gen1's are, RammsCurbScope). */
	mutable TPimplPtr<RammsCurb::FDebugViewState> DebugState;
	/** The graphs' and colour key's draw over the viewport (UDebugDrawService). */
	FDelegateHandle DebugDrawHandle;

	/** Once a tick, whatever path the tick took: the preview scan, the graphs'
	 *  sample, and the world layers drawn. */
	void TickDebugView(float DeltaTime);
	/** The terrain monitor's probes of this tick, for the sensing layer. */
	void RecordDebugProbes(const rammp::curb::ExecMeasure& Measure);
	/** The layers, in the world. */
	void DrawDebugSensing(const UWorld* World) const;
	void DrawDebugTerrain(const UWorld* World) const;
	void DrawDebugPlan(const UWorld* World) const;
	void DrawDebugRobot(const UWorld* World) const;
	/** The world layers' labels over the viewport, and the colour key and the
	 *  graphs too while no HUD hosts them as a panel. */
	void DrawDebugOverlay(UCanvas* Canvas, APlayerController* Player);
	/** The colour key and the graphs, Width wide (Height tall, or as tall as
	 *  they need when 0), from the painter's origin down; their height. */
	float PaintDebugPanel(const RammsCurb::FDebugPainter& Painter, float Width, float Height, bool bDraw) const;
	/** A layer drawn in the world wants its colour key. */
	bool WantsDebugKey() const;

	/** The world layers' labels, on the player's screen under the HUD's panels
	 *  (the debug canvas would draw them over the panels): a Slate overlay,
	 *  there while labels are; the viewport canvas without a game viewport. */
	void UpdateDebugLabelOverlay(bool bWanted);
	/** The terrain the view shows: the crossing's while one runs or after, else
	 *  the last scan's. */
	const FRammsCurbTerrain* DebugTerrain() const;
	/** The chassis' pitch and roll (deg) from its corner pivots, crossing or
	 *  not; false when they cannot be located. */
	bool MeasureDebugAttitude(FVector2D& OutPitchRoll) const;

	/** The measured chassis speed and the run stats (Private/Curb). */
	TPimplPtr<rammp::curb::RunTelemetry> Telemetry;

	/** The stall watch and each wheel's feed-forward (Private/Curb). */
	TPimplPtr<rammp::curb::DriveState> Drive;

	/** Curb assist (Assist): when it looks ahead. */
	TPimplPtr<RammsCurb::FAssistWatch> AssistWatch;
	/** ...and its stop short of a step that is not crossed (Assist.bStopAtRefused). */
	TPimplPtr<RammsCurb::FAssistStop> AssistStop;
	/** The same for where the robot backs (Assist.bStopBehind). */
	TPimplPtr<RammsCurb::FAssistStop> AssistStopBehind;
	/** Neither of them has anything of the robot any more. */
	void ResetAssistStops();

	/** A wheel has begun to cross (the per-wheel executor's, or the per-axle gait past its last Prepare). */
	bool CrossingBegun() const;
	/** The last crossing stopped (a fault, an abort) with no wheel across, and the robot stands within 50 cm of where
	 *  it did: pushing forward again with curb assist on tries again, at whatever distance the edge is. */
	bool RetryHere() const;
	/** The pending retry (bRetryOnceAfterFault), once the robot has stood measured at rest half a second. */
	void StepRetry(float DeltaTime);
	/** Drop a pending retry, saying why it was not made. bForgetHere (an abnormal stop, a reset): nor does a start from
	 *  where it stopped count as one any more (RetryHere), pending or not -- what stopped it may still be there. */
	void CancelRetry(const FString& Why, bool bForgetHere = false);
	/** Finish as a fault about the robot itself (a tilt, a runaway, unmeasured, a reset): never tried again. */
	void	  FaultHard(const FString& Why, bool bRampDown = true);
	bool	  bFaultSafety = false;
	bool	  bRetryable = false;
	bool	  bRetryPending = false;
	bool	  bRetriedOnce = false;		 // the retry was made: a second fault stays one
	bool	  bRefusedAtRest = false;	 // the end Finish is told is a plan refused at rest: never tried again
	bool	  bTerrainGiven = false;	 // BeginNegotiationOnTerrain: development fault injection, never retried
	double	  RetryWaitSeconds = 0.0;	 // measured at rest for so long
	double	  RetryElapsedSeconds = 0.0; // since it became pending: one not at rest in time is not made
	double	  RetryLastTime = -1.0;		 // the last look at the chassis (s, the simulation's clock where it keeps one)
	FVector2D RetryLastXY = FVector2D::ZeroVector;
	bool	  bOwnHandBack = false; // Finish handing the robot back itself: not a rider's mode change
	FVector2D RetryAtXY = FVector2D::ZeroVector;
	/** The robot's stop (its emergency stop, a power loss) ended a crossing with a wheel already across: the robot stands
	 *  astride the curb where the chassis stood (XY), for the reason given. The crossing is not taken up again, and the
	 *  planner cannot begin one there: the status says so (AstrideWords) while the robot stands within 50 cm of it --
	 *  until a simulation reset since (StoppedAstrideAt, on the simulation's clock), or a crossing begun or done. */
	bool	  bStoppedAstride = false;
	FVector2D StoppedAstrideXY = FVector2D::ZeroVector;
	FString	  StoppedAstrideWhy;
	double	  StoppedAstrideAt = -1.0;
	/** Stopped astride the curb, and still there: what the status says of it (empty: not). */
	FString	  AstrideWords() const;
	FString	  FirstFaultWhy;
	FString	  EndStatus = TEXT("Idle"); // Status as the last crossing ended (Status's own start): a refusal since then replaces it
	/** Another drive mode has the robot: with curb assist on and the rider
	 *  driving forward, look for a curb to cross and begin it. */
	void StepAssist(float DeltaTime);
	/** The watch looks: a crossing of the step ahead begun, if it is one to cross; why not, if it is not. StopReachCm: how
	 *  far ahead one that is not matters by now. */
	RammsCurb::EAssistFound LookToCross(float StopReachCm, FString& Why, RammsCurb::FCurbEdge& Edge);
	/** The nearest step in the way of the wheels, within RangeCm of their centres, whether or not the detection makes a curb
	 *  of it (rammp::curb::step_in_way); up to the edge Before, where that is to be crossed. bBehind: going back. */
	rammp::curb::StepInWay StepInTheWay(float RangeCm, const RammsCurb::FCurbEdge* Before, bool bBehind = false) const;
	/** The same for Mode turning the robot on the spot, or sliding it (rammp::curb::step_beside; 1: to the right). No Mode:
	 *  ahead. */
	rammp::curb::StepInWay StepBeside(const IRammsDriveMode* Mode, float ReachCm, double Turn, double Slide, const RammsCurb::FCurbEdge* Before, bool bDropsOnly = false, bool bBehind = false) const;
	/** How far it has to go until all of it is over the step ahead (rammp::curb::way_over; cm, 0: none within RangeCm). */
	double WayOver(float RangeCm, bool bBehind = false) const;
	/** Look(In, SurfaceAt) for any of them, as far as ReachCm. */
	template <typename FLook>
	void LookFor(float ReachCm, const RammsCurb::FCurbEdge* Before, bool bBehind, const FLook& Look) const;
	/** Where the robot is and its wheels are, for any; and the height of the ground. */
	bool WayInput(rammp::curb::StepInWayInput& Out, double& OutGround, FString& OutReason) const;
	/** Curb assist slowing the robot to Assist.EntrySpeedCmS for a step ahead: every tick between looks, the edge's
	 *  distance from the last look less the way driven since (along the heading then), the drive mode that has the
	 *  robot asked to go no faster than the braking curve allows (SetDriveSpeedScale), or the ask withdrawn. */
	void StepAssistSlowDown();
	void EndAssistSlowDown();
	/** Where the robot stands for that and which way it heads, from its wheels as the base reads them (the actor of a
	 *  simulated robot need not move with it): the wheels' middle, and from the rear axle's to the front's. */
	bool	  AssistSlowPlace(FVector2D& OutXY, FVector2D& OutHeading) const;
	bool	  bAssistSlowing = false;
	float	  AssistSlowEdgeCm = 0.0f;
	FVector2D AssistSlowFromXY = FVector2D::ZeroVector;
	FVector2D AssistSlowHeading = FVector2D(1.0, 0.0);
	double	  AssistSlowLastAlong = 0.0; // the way driven since the look, last tick (cm), and when (s; under 0: not yet)
	double	  AssistSlowLastTime = -1.0;
	float	  AssistSlowSpeedCmS = 0.0f; // the robot's speed along the heading, tick to tick (cm/s)

	/** The level base: the attitude loop, the surfaces' biases and whether
	 *  the level-in is done (Private/Curb). */
	TPimplPtr<rammp::curb::LevelState> Level;

	/** The robot not measured on a tick or two (MeasureThisTick), and the time since it was (s). */
	TPimplPtr<rammp::monitor::ReadingWatch> MeasureWatch;
	float									UnmeasuredSeconds = 0.0f;
	/** What the batch of traces under way passes through (RammsCurb::FSurfaceTraceBatch); null outside one. */
	mutable const FCollisionQueryParams* SurfaceTraceParams = nullptr;

	/** The robot model: each 4-bar's table, the centre of mass and the legs'
	 *  moving masses, the belly (Private/Curb); built with the legs. */
	TPimplPtr<rammp::curb::RobotModel> Model;

	/** The seat as resolved (ResolveSeat) and commanded (CommandSeat). */
	struct FSeatState
	{
		bool bResolved = false;
		/** The pivot at the zero pose and arm A's distal link angle there (the
		 *  platform level), the height the crossing holds the pivot at and the
		 *  fore/aft it can be held at there. */
		FVector2D ZeroPivot = FVector2D::ZeroVector;
		double	  LinkAngle0 = 0.0;
		double	  HeightCm = 0.0;
		FVector2D XRange = FVector2D(1.0, 0.0);
		/** The 5-bar motor angles last commanded: the solver's hint. */
		FVector2D CmdAngles = FVector2D::ZeroVector;
		bool	  bCmd = false;
		/** The platform's pitch in the world (rad) the tilt holds against the
		 *  base's pitch: as the crossing took the seat over, then brought to
		 *  PitchOwn as the base levels in (StepSeatPitchRef). */
		double PitchRef = 0.0;
		/** The platform's pitch against the base (rad) as the crossing took
		 *  the seat over -- level in the outdoor stance, or wherever the seat's
		 *  own controls had tilted it: the rider's own setting, and their pitch
		 *  in the world once the base is level. */
		double PitchOwn = 0.0;
		/** The crossing's own height (FRammsCurbSeat::HeightCm, else the zero
		 *  pose's) and its reach there. Where HeightCm is the rider's instead
		 *  (FRammsCurbSeat::bHoldRiderHeight), a plan may fall back to it
		 *  (bFallback: PlannerInput::seat_fallback), and once one has, the crossing
		 *  holds it (bLowered; HeightNote says why the rider's did not fit). */
		double	  CrossingHeightCm = 0.0;
		FVector2D CrossingXRange = FVector2D(1.0, 0.0);
		bool	  bFallback = false;
		bool	  bLowered = false;
		FString	  HeightNote;
		/** The height (cm) the seat has been walked to so far, from where the
		 *  rider had it to HeightCm at ShiftSpeedCmS (bHeightWalk); HeightCm once
		 *  there. */
		double CmdHeightCm = 0.0;
		bool   bHeightWalk = false;
	};
	FSeatState SeatState;

	/** The rider's own seat as a crossing found it (ResolveSeat): its pivot and
	 *  its platform's pitch against the chassis, from the motors' commands --
	 *  or the one the last crossing found, where the seat still stands as that
	 *  crossing left it (SeatKeptCommands) -- and, read now, those commands
	 *  (arm A, arm B, tilt, the tilt less a level assist's folded trim). */
	struct FRiderSeat
	{
		bool	  bValid = false;
		FVector2D Pivot = FVector2D::ZeroVector;
		double	  PitchRad = 0.0;
		bool	  bCommands = false;
		float	  Commands[3] = { 0.0f, 0.0f, 0.0f };
	};
	FRiderSeat RiderSeat;
	/** The rider's seat the last crossing that commanded the seat found, kept
	 *  with SeatKeptCommands. */
	FRiderSeat SeatKeptRider;
	bool	   bSeatKeptRider = false;
	/** What GetHandOverStanceTargets gives, for which mode, while Finish hands
	 *  the robot back (Seat.bRestoreRiderSeat); whether the selector took it
	 *  (asked for it as the switch was asked for); and whether the last
	 *  crossing's hand-back so put the rider's seat back (HasRestoredRiderSeat;
	 *  cleared as a crossing begins). */
	FName							HandOverSeatMode;
	TArray<FRammsStanceMotorTarget> HandOverSeatTargets;
	mutable bool					bHandOverSeatTaken = false;
	bool							bRiderSeatRestored = false;
	/** The seat's own controls found describing another seat than Seat (their
	 *  mode limits, which the restore keeps to, are in their geometry): said
	 *  once (ResolveSeat). */
	bool bSeatControlsMismatchSaid = false;

	/** The rider's seat as the motors are commanded now, into RiderSeat. */
	void ReadRiderSeat();
	/** Whether the seat is still being walked to the height the crossing
	 *  holds it at (Seat.bHoldRiderHeight; CommandSeat: SeatState.bHeightWalk),
	 *  or will be once taken over -- commanded at another height now: the
	 *  executor holds the level-in (and so every lift) and the seat's fore/aft
	 *  until it is there (ExecMeasure::seat_to_height). */
	bool SeatHeightWalking() const;
	/** Seat.bHoldRiderHeight: SeatState's height and reach the rider's, within
	 *  the heights where the mechanism shifts MinRiderHeightReachCm or more,
	 *  the crossing's own as the fallback. RangeA / RangeB: the motors'. */
	void ChooseRiderHeight(FVector2D RangeA, FVector2D RangeB);
	/** The seat's motor targets that put the rider's seat (RiderSeat) back in
	 *  ModeId: its pivot no further forward than the seat's limit there, the
	 *  platform at the rider's pitch against the chassis; where that pivot is
	 *  (OutPivot). False without Seat.bRestoreRiderSeat or a rider's seat, or
	 *  where the mechanism cannot be put there within its motors' ranges. */
	bool RiderSeatTargets(FName ModeId, TArray<FRammsStanceMotorTarget>& OutTargets, FVector2D* OutPivot = nullptr) const;
	/** A plan's seat height as the input it is to run on has it: one that fell
	 *  back (CurbSchedule::seat_fallback) holds the crossing's own height. */
	void SeatHeightIntoInput(const rammp::curb::CurbSchedule& Plan, rammp::curb::PlannerInput& Input) const;
	/** The seat height of the plan taken into SeatState and the model (and,
	 *  bForRun, the run's stats -- not a look at a crossing's: CheckFeasibility,
	 *  StartReplan): a plan that fell back holds the crossing's own height, the
	 *  seat taken there as the crossing takes it. */
	void AdoptSeatHeight(const rammp::curb::CurbSchedule& Plan, bool bForRun = true);
	/** What the status says of the seat's height: that the crossing lowered (or
	 *  raised) it from the rider's, and why; empty otherwise. */
	FString SeatHeightWords() const;

	/** The rider's setting kept from one crossing to the next (not SeatState's,
	 *  which ResolveSeat begins afresh each crossing): the PitchOwn last held,
	 *  and the seat's motors' commands (arm A, arm B, tilt) as last sent. A
	 *  take-over that finds those commands still standing -- no stance and
	 *  none of the seat's own controls has commanded the seat since -- keeps
	 *  the setting: a crossing leaves the tilt making up for the base's pitch
	 *  at its last tick, and a retry from there would read that back as the
	 *  rider's own (rammp::curb::seat_own_pitch_at_take_over). */
	bool   bSeatKept = false;
	double SeatKeptPitchOwn = 0.0;
	float  SeatKeptCommands[3] = { 0.0f, 0.0f, 0.0f };

	/** Resolve the seat -- its motors in the registry, its zero pose, its
	 *  reach at its crossing height -- into SeatState and the model's seat; a
	 *  robot without one resolves to none. */
	bool ResolveSeat(FString& OutReason);
	/** The seat as measured now: its motors read through the kinematics. */
	void MeasuredSeat(rammp::stability::MeasuredSeat& Out) const;
	/** Hold the seat's pivot at fore/aft X (cm, chassis frame) at its
	 *  crossing height, the platform pitched against the base's (filtered)
	 *  pitch to keep the rider level; nothing on a robot without a seat. Taken
	 *  over at another height (the rider's, where the crossing holds its own),
	 *  the pivot is walked to that one at Seat.ShiftSpeedCmS, DeltaTime (s) a
	 *  call. */
	void CommandSeat(double X, float DeltaTime = 0.0f);
	/** The rider levelled with the base (ramms.Curb.SeatLevelsRider): once
	 *  the level-in has begun, the pitch the tilt holds (SeatState.PitchRef)
	 *  is turned from the one the crossing found -- on a sloping start, the
	 *  slope's -- to the rider's own (PitchOwn), no faster than the base may
	 *  turn (TiltRateDegPerSec). DeltaTime of the physics. */
	void StepSeatPitchRef(float DeltaTime);

	/** The last per-wheel plan (Private/Curb). */
	TPimplPtr<rammp::curb::CurbSchedule> Schedule;

	/** The 5-bar legs' reach grids the per-wheel planner uses (Private/Curb). */
	TPimplPtr<rammp::curb::FiveBarGridCache> FiveBarGrids;

	/** A per-wheel re-plan under way off the game thread (Private/Curb). */
	TPimplPtr<rammp::curb::PlanTask> ReplanTask;

	/** Who plans the crossing asked for or under way, Planner as it was when
	 *  it was (PreparePerWheel): one of the library's, there as long as it is. */
	const rammp::curb::CurbPlanner* CrossingPlanner = nullptr;

	/** Every plan made (either gait) or begun takes the next number; a re-plan
	 *  is adopted only if no other came after the one it was launched as. */
	int32 PlanGeneration = 0;
	int32 ReplanGeneration = INDEX_NONE;

	/** Forget the per-wheel plan and any re-plan under way (a per-axle plan or
	 *  crossing replaces it). */
	void DropPerWheelPlan();

	// --- the per-wheel crossing (Tuning.Gait PerWheel) ---------------------------

	/** The per-wheel gait's executor (Private/Curb), and the input its plan was
	 *  made from. */
	TPimplPtr<rammp::curb::Executor>	 Executor;
	TPimplPtr<rammp::curb::PlannerInput> CrossingInput;
	/** The input of a re-plan under way (bReplanning), and the terrain it was
	 *  launched on. */
	TPimplPtr<rammp::curb::PlannerInput> ReplanInput;
	FRammsCurbTerrain					ReplanTerrain;

	/** The crossing under way (or the last) runs the per-wheel gait. */
	bool bPerWheelCrossing = false;
	/** Its plan is being made off the game thread: begun on the move, the
	 *  robot holds its speed and stance until it comes (braked short of every
	 *  wheel's window and of the line its level-in must be done by); begun at
	 *  rest (bPlanningAtRest), it is held where it stands. */
	bool bAwaitingPlan = false;
	bool bPlanningAtRest = false;
	/** A re-plan on the approach (the terrain looked at again moved) is under
	 *  way off the game thread. */
	bool bReplanning = false;
	/** Seconds the crossing has been in Hold, and the executor's holds and
	 *  planned stops already counted in the run stats. */
	double HoldSeconds = 0.0;
	/** The rider's stick as the drive controls last set it (X forward, Y
	 *  turn, Z strafe; each -1..1); the crossing's seconds it has held the
	 *  crossing paused (left out of the approach's and the crossing's
	 *  timeouts), and how long the robot has stood paused with nothing moving
	 *  (its wheels held from rammp::curb::kPauseHoldSeconds on); why it pauses. */
	FVector StickInput = FVector::ZeroVector;
	double	StickPausedSeconds = 0.0;
	double	PausedStillSeconds = 0.0;
	FString StickWhy;
	/** Cancelled by the stick held back once the legs had moved for the curb: handed back as it is let go (why, for
	 *  the log). */
	FString CancelledWhy;
	/** Done, but the hand-back held while the stick reads back
	 *  (rammp::curb::hand_back_waits; logged once). */
	bool bHandBackWaiting = false;
	/** What a stick's X drives while this mode has the robot (the control it
	 *  pairs drive.forward with): as in the mode the crossing took the robot
	 *  from -- drive.turn on a differential drive, drive.strafe on a holonomic
	 *  one -- so that a stick held through the take-over and the hand-back
	 *  drives the same control throughout. A stick held while what it drives
	 *  changes waits for centre (URammsControlInputComponent): held to the side
	 *  as a crossing finishes in place, it would otherwise do nothing in the
	 *  mode handed back to. None: drive.turn. */
	FName StickSideAxis;
	/** Seconds the chassis has run away: kRunawayCmS faster than its command as
	 *  the chassis can follow it (RunawayCommand: the command through
	 *  kRunawayLagSeconds), or rolling back faster than kRollBackCmS. */
	double RunawaySeconds = 0.0;
	double RunawayCommand = 0.0;
	/** Backed out of its last crossing; why it could not turn about, while the stick still asks for that; and when it
	 *  last did (s of the crossing, its pauses left out). */
	bool	bBackedOut = false;
	FString TurnRefused;
	double	TurnedAtSeconds = 0.0;
	/** The per-wheel crossing's speed trim (cm/s): an integral of the chassis
	 *  speed's shortfall against its command (as the chassis can follow it),
	 *  added to what the carrying driven wheels are asked -- the wheels' own
	 *  speed loops hold no load without an error, which on a grade is the
	 *  robot rolling away (rammp::curb::speed_trim_step). */
	double SpeedTrim = 0.0;
	/** The per-wheel crossing holding the robot still (the executor's command
	 *  and target at rest: a level-in standing still, a planned stop, a hold):
	 *  the chassis held where it was when that began (world xy, the measured
	 *  crank pivots' midpoint), rammp::curb::rest_hold_speed. */
	bool	  bRestHold = false;
	FVector2D RestHoldAt = FVector2D::ZeroVector;
	/** The command as the measured speed follows it (two lag stages), started
	 *  at the chassis' signed measured speed. */
	double TrimFollowA = 0.0;
	double TrimFollowB = 0.0;
	/** The most the speed trim reached either way (cm/s); the most the chassis
	 *  drifted off its line either way (cm). Logged. */
	double MaxAbsSpeedTrim = 0.0;
	double MaxAbsCrossTrackCm = 0.0;
	/** The chassis' sideways distance (cm, towards its +Y) from the line the
	 *  per-wheel crossing was planned along, and the heading correction it
	 *  asks (rad, the sense of HeadingErrorRad). */
	double CrossTrackCm = 0.0;
	double CrossTrackSteerRad = 0.0;
	/** The chassis origin (world xy) where the crossing began: the line the
	 *  cross-track correction holds runs from it along Heading. */
	FVector2D CrossTrackOrigin = FVector2D::ZeroVector;
	/** The sideways speed asked (cm/s, towards +Y) and its integral (cm/s);
	 *  whether carrying driven wheels on both sides roll partly sideways (omni
	 *  hubs turned more than LateralAuthorityShare off the heading), as of the
	 *  last wheel command -- through one side alone the sideways speed would
	 *  turn the robot, so it is asked only then. */
	double					LateralCmd = 0.0;
	double					LateralTrim = 0.0;
	bool					bLateralDriven = false;
	static constexpr double LateralAuthorityShare = 0.2;
	/** How many driven wheels' speed loops followed their own legs at the last
	 *  wheel command (ramms.Curb.WheelFollow; -1 before a crossing's first):
	 *  said in the run log when it changes between none and some. */
	int32 WheelsFollowingLegs = -1;
	/** The surface under the chassis slopes (any way) more than
	 *  rammp::curb::kSpeedTrimGradeDeg: the fallback wheels drive too whenever they
	 *  carry. */
	bool  bSlopedDrive = false;
	int32 CountedHolds = 0;
	int32 CountedPlannedStops = 0;
	/** While the far side is unconfirmed: where (chassis travel along the plan,
	 *  cm) the robot must come to rest -- short of the first lift. */
	double PerWheelCommitS = 0.0;
	/** A fault or an abort is braking the robot to rest (StepStopping), and for
	 *  how long (simulated s). */
	bool   bStopping = false;
	double StopElapsed = 0.0;
	/** Looks again on the approach in a row that found a surface further off
	 *  the one the crossing runs on than TerrainMismatchCm (thrown away), and
	 *  the largest of them (cm): enough of them, and the terrain is not as
	 *  detected. */
	int32  LookMismatches = 0;
	/** Those in a row that found nothing to use. */
	int32  LookFailures = 0;
	double LookMismatchCm = 0.0;
	/** How long (simulated s) the looks have been in doubt (IsLookInDoubt) with the stick held forward. */
	double LookDoubtSeconds = 0.0;
	/** When (Elapsed) the last look was. */
	double LastLookSeconds = -1.0;
	/** What a runtime trigger's re-plan under way changed as it was launched:
	 *  the re-fit (cm; X near, Y far) moved into ActiveTerrain -- once the
	 *  re-plan is adopted, the re-fitted planes' biases start again --, and
	 *  whether the heading held (and the cross-track line's origin) became
	 *  the chassis' own, and what they were. All of it undone if the re-plan
	 *  comes too late to be adopted. */
	FVector2D PendingRefitCm = FVector2D::ZeroVector;
	bool	  bPendingHeading = false;
	FVector	  PendingHeadingWas = FVector::ForwardVector;
	FVector2D PendingCrossTrackOriginWas = FVector2D::ZeroVector;

	/** BeginNegotiation with the per-wheel gait: planned off the game thread,
	 *  a robot at rest held where it stands meanwhile (bPlanningAtRest), one on
	 *  the move (or rolling back) rolling on in its stance; the plan's refusal
	 *  comes on a later tick (TakeCrossingPlan). The plan's own fallback chain
	 *  decides what runs: level, else its least tilt within MaxPlannedTiltDeg,
	 *  else a level planned stop, else a refusal. */
	bool BeginPerWheel(const FRammsCurbProfile& Profile, FString& OutReason);
	/** The per-axle crossing (BuildPlan done): take the robot over and start. */
	void StartPerAxleCrossing(const FRammsCurbProfile& Profile);
	/** What every crossing does as it starts: the drive mode, the clocks, the
	 *  run stats (with the plan's figures), the looks again. */
	void StartCrossingCommon(const FRammsCurbProfile& Profile, float PlannedMinSpeedCmS, float PlannedTiltDeg,
		float PlannedSeconds);
	/** The per-wheel crossing on *Schedule, made from Input: the executor
	 *  begins from the robot as it is measured. */
	bool StartPerWheelRun(const rammp::curb::PlannerInput& Input, FString& OutReason);
	/** The planner's input from the robot as measured now and ActiveTerrain
	 *  (PreparePerWheel's last part, without its checks and resets). */
	void FillPlannerInput(rammp::curb::PlannerInput& Out);
	/** Where the plan's first lift is, less 5 cm: PerWheelCommitS. */
	void SetPerWheelCommit();
	/** One tick of the per-wheel crossing. */
	void StepPerWheel(float DeltaTime);
	/** Measure, with a reading or two lost ridden out (MeasureWatch): then true, DeltaTime -1 -- nothing to go by this
	 *  tick, the commands stand -- and the next one measured is given the time since the last. False: lost for too
	 *  long, and why. */
	bool MeasureThisTick(float& DeltaTime, FString& OutUnmeasured);
	/** Whether the rider's stick, required (Stick.bRequired), keeps the per-axle gait, which does not read it, from
	 *  being begun: with no one holding it, it would cross. */
	bool StickBarsPerAxle(FString& OutReason) const;
	/** The executor's measurement from the controller's. */
	void GatherExecMeasure(float DeltaTime, rammp::curb::ExecMeasure& Out, bool bProbes = true) const;
	/** While the plan of a crossing begun on the move is being made: each
	 *  wheel's braking cap short of its window (cm/s); and, where asked, the
	 *  room (cm, along the heading) to the line the level-in must be done by. */
	float AwaitingBrakingCap(double* OutLevelRoomCm = nullptr) const;
	/** The per-wheel crossing's plan arrived off the game thread: run it, or
	 *  end with the plan's refusal (Faulted: at rest handing the robot back,
	 *  on the move braking it to rest). */
	void TakeCrossingPlan();
	/** The per-wheel crossing's re-plan arrived: adopt it if no wheel has begun
	 *  to cross. */
	void TakePerWheelReplan();
	/** Launch a re-plan of the per-wheel crossing on ActiveTerrain. */
	void LaunchPerWheelReplan(const FString& Why);
	/** Send each leg the executor's command (a 5-bar's partial move taken back
	 *  to the executor). */
	void CommandPerWheelLegs(const TArray<double>& LegZ, const TArray<double>& LegX);
};
