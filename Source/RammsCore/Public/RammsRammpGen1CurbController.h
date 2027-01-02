// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "Components/ActorComponent.h"
#include "CoreMinimal.h"
#include "RammsControlContributor.h"
#include "RammsCurbNegotiationTypes.h"
#include "RammsDriveMode.h"
#include "RammsHUDPanelProvider.h"
#include "Templates/PimplPtr.h"
#include "RammsRobotStop.h"
#include "RammsRammpGen1CurbController.generated.h"

class URammsRobotBaseComponent;
class USceneComponent;
class UCanvas;
class APlayerController;
struct FCollisionQueryParams;
/** The automation tests' way to the controller's private steps (a crossing committed, begun and ended), which no
 *  public call reaches without a whole crossing run in a simulator. Defined only in the plugin's own tests. */
struct FRammsRammpGen1CurbTestAccess;
namespace rammp::curb
{
	class StickGate;
	struct StepInWay;
	struct StepInWayInput;
} // namespace rammp::curb
namespace RammsCurb
{
	class FAssistStop;
	class FAssistWatch;
	enum class EAssistFound : uint8;
	struct FCurbEdge;
	struct FDebugPainter;
} // namespace RammsCurb
namespace RammsRammpGen1Curb
{
	class FCrossingMeter;
	struct FViewState;
	struct FWheelSample;
} // namespace RammsRammpGen1Curb

/** Where a RAMMP Gen1 curb crossing is (curb.phase). */
UENUM(BlueprintType)
enum class ERammsRammpGen1CurbPhase : uint8
{
	Idle	  UMETA(DisplayName = "Idle"),
	Level	  UMETA(DisplayName = "Chassis to crossing height"),
	Approach  UMETA(DisplayName = "Approach"),
	FrontUp	  UMETA(DisplayName = "Front omni wheels up"),
	ToEdge	  UMETA(DisplayName = "Drive to the edge"),
	FrontDown UMETA(DisplayName = "Front omni wheels down"),
	DriveUp	  UMETA(DisplayName = "Drive wheels up"),
	DriveOver UMETA(DisplayName = "Drive wheels over the edge"),
	DriveDown UMETA(DisplayName = "Drive wheels down"),
	PullAft	  UMETA(DisplayName = "Drive wheels aft"),
	RearUp	  UMETA(DisplayName = "Rear omni wheels up"),
	RearOver  UMETA(DisplayName = "Rear omni wheels over the edge"),
	Lower	  UMETA(DisplayName = "Chassis down"),
	RearDown  UMETA(DisplayName = "Rear omni wheels down"),
	ClearEdge UMETA(DisplayName = "Clear the edge"),
	Recentre  UMETA(DisplayName = "Translators back"),
	Restore	  UMETA(DisplayName = "Back to the starting pose"),
	Done	  UMETA(DisplayName = "Done"),
	Aborted	  UMETA(DisplayName = "Aborted"),
};

/** How a RAMMP Gen1 crossing moves (curb.style). */
UENUM(BlueprintType)
enum class ERammsRammpGen1CurbStyle : uint8
{
	/** It stops for each step: each pair is lifted, carried over and set down in turn, every touchdown found in small steps. */
	Stepped UMETA(DisplayName = "Stop and step"),
	/** It rolls through the crossing, moving each pair as it reaches the edge, as the real robot's own sequence does.
	 *  Needs the powered front omni wheels (they keep it rolling while the drive wheels are up); without them it steps. */
	Blended UMETA(DisplayName = "Rolling"),
};

/** One support's height table (see RammsRammpGen1Curb::FSupportTable): its wheels' bottom height (cm, chassis
 *  level) from the reference pose as its joint turns (rad), unloaded. Written from the MJCF. */
USTRUCT(BlueprintType)
struct RAMMSCORE_API FRammsRammpGen1SupportTable
{
	GENERATED_BODY()

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	TArray<float> AngleRad;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	TArray<float> HeightCm;
};

/** The RAMMP Gen1's geometry, motors and crossing settings. ramms-sim's Scripts/rammp_gen1_mujoco/make_rammp_gen1_pawn.py
 *  writes them from mujoco/rammp_gen1 (export_curb_config.py); the defaults are its names. */
USTRUCT(BlueprintType)
struct RAMMSCORE_API FRammsRammpGen1CurbConfig
{
	GENERATED_BODY()

	// --- motors (robot base registry ids); lifts in the base's units: rad, cm for the translators
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName DriveLeft = "drive_l";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName DriveRight = "drive_r";
	/** The front omni wheels' hub motors (powered-front variant); None when they are passive. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName FrontOmniLeft = "front_omni_l";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName FrontOmniRight = "front_omni_r";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName ElevatorLeft = "elevator_l";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName ElevatorRight = "elevator_r";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName TranslatorLeft = "translator_l";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName TranslatorRight = "translator_r";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName FrontArm = "front_arm";
	/** The rear support's driven joint (on the RAMMP Gen1, the suspension arm the rear actuator turns). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Motors")
	FName RearLift = "rear_lift";

	// --- the bodies (the owner's scene components by name) whose positions are measured: wheel hubs
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Bodies")
	FName ChassisBody = "chassis";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Bodies")
	FName DriveWheelLeftBody = "drive_wheel_l";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Bodies")
	FName DriveWheelRightBody = "drive_wheel_r";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Bodies")
	FName FrontOmniLeftBody = "front_omni_l";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Bodies")
	FName FrontOmniRightBody = "front_omni_r";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Bodies")
	FName RearOmniLeftBody = "rear_omni_l";
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Bodies")
	FName RearOmniRightBody = "rear_omni_r";

	// --- geometry
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Geometry", meta = (ClampMin = "1.0"))
	float DriveWheelRadiusCm = 18.4f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Geometry", meta = (ClampMin = "1.0"))
	float FrontOmniRadiusCm = 7.66f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Geometry", meta = (ClampMin = "1.0"))
	float RearOmniRadiusCm = 10.11f;
	/** The frame's lowest point above the ground at the reference pose. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Geometry", meta = (ClampMin = "0.0"))
	float BellyClearanceCm = 5.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Geometry")
	FRammsRammpGen1SupportTable DriveTable;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Geometry")
	FRammsRammpGen1SupportTable FrontTable;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Geometry")
	FRammsRammpGen1SupportTable RearTable;

	// --- the mass model for the rear-lift rule: the chassis-fixed mass (rider included) and its centre of
	// mass ahead of the chassis origin, and each drive assembly, which rides its translator
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Mass", meta = (ClampMin = "0.0"))
	float FixedMassKg = 133.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Mass")
	float FixedComAheadCm = 30.0f;
	/** The chassis-fixed mass's centre of mass above the chassis origin (cm), at the reference pose: pitched or rolled, its
	 *  ground point is not under the chassis origin's line (the seat and its rider sit well above it). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Mass")
	float FixedComUpCm = 0.0f;
	/** The chassis-fixed mass's centre of mass to the right (+Y) of the chassis origin (cm), at the reference pose. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Mass")
	float FixedComRightCm = 0.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Mass", meta = (ClampMin = "0.0"))
	float DriveAssemblyMassKg = 14.5f;
	/** A drive assembly's centre of mass ahead of its wheel's hub (cm; negative behind), at the reference pose. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Mass")
	float DriveAssemblyComFromHubCm = 0.0f;

	// --- the actuators' speeds (deg/s, cm/s), as the robot moves them
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Speeds", meta = (ClampMin = "0.1"))
	float ElevatorSpeedDegS = 6.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Speeds", meta = (ClampMin = "0.1"))
	float FrontArmSpeedDegS = 6.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Speeds", meta = (ClampMin = "0.1"))
	float RearLiftSpeedDegS = 8.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Speeds", meta = (ClampMin = "0.1"))
	float TranslatorSpeedCmS = 2.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Speeds", meta = (ClampMin = "1.0"))
	float ApproachSpeedCmS = 25.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Speeds", meta = (ClampMin = "1.0"))
	float CreepSpeedCmS = 15.0f;

	// --- the crossing
	/** A lifted support's clearance over the level it crosses. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "0.0"))
	float ClearanceCm = 3.0f;
	/** The frame's clearance over the upper level. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "0.0"))
	float FrameMarginCm = 2.0f;
	/** Where the translators go for the rear lift (cm, negative is aft). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing")
	float AftCm = -30.0f;
	/** Descents: the lifted drive wheels' centres this far past their radius beyond the edge before they
	 *  swing down, so the swing arms and motors trailing them clear it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "0.0"))
	float LandMarginCm = 12.0f;
	/** The rule: the centre of mass at least this far ahead of the drive axle before the rear lifts. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "0.0"))
	float RuleComMarginCm = 3.0f;
	/** A wheel is down when its bottom is within this of the surface under it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "0.1"))
	float TouchToleranceCm = 0.8f;
	/** How far a touchdown goes on past contact, so the support takes load. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "0.0"))
	float TouchPreloadCm = 1.0f;
	/** Steps smaller than this are driven over; larger than this are refused. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "0.5"))
	float MinStepCm = 3.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "1.0"))
	float MaxStepCm = 17.0f;
	/** How far ahead of the front omni wheels the curb is looked for. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "10.0"))
	float ScanAheadCm = 150.0f;
	/** The most the curb's edge may be off square to the heading (deg). Each pair of wheels goes over it together, so
	 *  the further off square, the further the leading wheel of a pair has gone before the other reaches it: from 8 deg on
	 *  the front omni wheels are not yet far enough over a low curb to be set down when the drive wheels must stop for
	 *  it. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "0.0", ClampMax = "45.0"))
	float MaxApproachDeg = 7.0f;
	/** The sprung rear's lift is trimmed against the chassis's pitch while its wheels are down (rad/s per
	 *  rad of pitch), no faster than RearLiftSpeedDegS. It has to level the chassis while the translators
	 *  re-centre after a climb, or the rear sags as the drive wheels move forward and the frame meets the curb. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Crossing", meta = (ClampMin = "0.0"))
	float LevelGain = 8.0f;

	// --- the rolling crossing (Style Blended): the real robot's own sequence, from videos of it crossing a 15 cm curb,
	// keeps moving at about the translators' speed and takes each pair over in 2-2.5 s
	/** Its speed through the crossing (cm/s); ApproachSpeedCmS until the front omni wheels are BlendNearCm from the edge. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "1.0"))
	float CrawlSpeedCmS = 12.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "0.0"))
	float BlendNearCm = 30.0f;
	/** How fast its speed changes (cm/s^2). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "1.0"))
	float BlendAccelCmS2 = 50.0f;
	/** Held short of the edge for a pair not up yet: cm/s per cm left to where it must stop. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "0.1"))
	float BlendStopGain = 2.0f;
	/** A lifted pair is ready for the edge once its lower wheel is this far above the upper level. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "0.0"))
	float BlendClearCm = 1.0f;
	/** Climbs: the drive wheels start up when they are this far from the curb's face. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "0.0"))
	float BlendLeadUpCm = 5.0f;
	/** Descents: the drive wheels start up off the upper level when their hubs are this far from the edge. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "0.0"))
	float BlendLeadDownCm = 10.0f;
	/** How far behind the drive wheels' speed command the chassis runs (s), taken as first order: the speed loops, the
	 *  tyres and the drive wheels' plates. A crossing begun on the move (curb assist) is braked to rest this much of
	 *  its speed short of each stop short of the edge, and curb assist starts it early enough for that. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "0.0"))
	float DriveLagSeconds = 0.25f;
	/** A crossing begun on the move rolls on through a stop short of the edge whose wait -- the chassis to reach its
	 *  crossing height, a lifted pair to clear the level -- its lifts will have ended by the time it gets there: slowed
	 *  only as far as gets it there this long (s) after they are due (the chassis' lag allowed for), and never faster
	 *  than it could still brake to rest short of the curb's face or edge should they not come. A stop it would have to
	 *  crawl to slower than a quarter of CrawlSpeedCmS to arrive in time, or whose wait cannot be foreseen (a touchdown, the
	 *  rear-lift rule), it brakes to rest at, as before. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "0.05"))
	float RollThroughMarginSeconds = 0.2f;
	/** Begun on the move, its slowdown to the speed it settles at eases off over about this long (s) as it nears it,
	 *  rather than braking firmly right down to it: the drive wheels' speed loops, braked hard to a speed and left
	 *  there, run the chassis on down below it, to rest and back. 0: no easing. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Blended", meta = (ClampMin = "0.0"))
	float TakeOverEaseSeconds = 0.4f;

	// --- faults: a crossing that has stopped getting anywhere says so within seconds, rather than waiting out its
	// phase's minute
	/** Driven at 3 cm/s or more while the chassis moves under 0.5 cm/s for this long (s): something holds the robot (a
	 *  wheel against the curb's face, the frame on its edge, the wheels slipping). It faults. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Faults", meta = (ClampMin = "0.5"))
	float StallSeconds = 3.0f;
	/** Rolling: held short of the edge for a pair that is not up off the level it is leaving, with no lift moving, for
	 *  this long (s): it is not going to get there. It faults. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Faults", meta = (ClampMin = "0.5"))
	float WaitSeconds = 5.0f;

	// --- the measurements (GetStats): where the rider is, and the frame's underside, in the chassis frame
	/** The body the rider sits on (the owner's scene component by name); the chassis when it has none. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Measurements")
	FName SeatBody = "seat";
	/** The rider's centre of mass from that body's origin, in its frame (cm). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Measurements")
	FVector RiderOffsetCm = FVector(0.0, 0.0, 25.0);
	/** The frame's underside, a flat box under the chassis: from FrameBackCm to FrameFrontCm along it, FrameBottomCm
	 *  from its origin, FrameHalfWidthCm either side (the MJCF's chassis_frame and caster-arm mount boxes). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Measurements")
	float FrameBackCm = -5.0f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Measurements")
	float FrameFrontCm = 59.6f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Measurements")
	float FrameBottomCm = -3.5f;
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Measurements", meta = (ClampMin = "0.0"))
	float FrameHalfWidthCm = 16.5f;
};

/**
 * How the last RAMMP Gen1 crossing went (URammsRammpGen1CurbController::GetStats), measured on every tick
 * (simulated time) from its start to its end -- done, stopped or cancelled -- and kept until the next one starts.
 * Lengths cm, attitudes deg, accelerations m/s^2. ramms-sim's curb_sequence.py prints the same measures for the
 * MuJoCo reference.
 */
USTRUCT(BlueprintType)
struct RAMMSCORE_API FRammsRammpGen1CurbStats
{
	GENERATED_BODY()

	/** Seconds from the start to the end. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Time")
	float CrossingSeconds = 0.0f;
	/** Seconds from the front omni wheels reaching the edge to the rear omni wheels down on the far level (0 when it
	 *  did not get there). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Time")
	float EdgeToRearDownSeconds = 0.0f;
	/** Seconds from the front omni wheels reaching the edge to the end. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Time")
	float EdgeToEndSeconds = 0.0f;
	/** Times the chassis's measured speed stayed under 2 cm/s for 0.2 s or more, once it had first moved (5 cm/s). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Time")
	int32 Stops = 0;
	/** Seconds under 2 cm/s, once it had first moved. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Time")
	float SecondsStopped = 0.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Chassis")
	float MaxAbsPitchDeg = 0.0f;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Chassis")
	float MaxAbsRollDeg = 0.0f;
	/** Largest inclination from level, whichever way it leans: atan(sqrt(tan^2 pitch + tan^2 roll)). */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Chassis")
	float MaxInclinationDeg = 0.0f;
	/** Largest pitch rate (deg/s), low-passed at about 50 ms. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Chassis")
	float MaxPitchRateDegS = 0.0f;

	/** The rider's acceleration (at Config.RiderOffsetCm on Config.SeatBody; gravity left out, low-passed at about
	 *  50 ms, since the wheels' and rollers' contacts shake the chassis at the physics step's scale): its peak, fore/aft
	 *  along the heading and vertical, and their RMS over the crossing. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Rider")
	float PeakRiderAccelMS2 = 0.0f;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Rider")
	float PeakRiderForeAftAccelMS2 = 0.0f;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Rider")
	float PeakRiderVerticalAccelMS2 = 0.0f;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Rider")
	float RmsRiderAccelMS2 = 0.0f;

	/** Least stability margin: how far inside the wheels on the ground (each within Config.TouchToleranceCm of the
	 *  surface under it) the centre of mass of the config's mass model stands, straight down; and in which phase. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Margins")
	float MinStabilityMarginCm = 0.0f;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Margins")
	ERammsRammpGen1CurbPhase MinMarginPhase = ERammsRammpGen1CurbPhase::Idle;
	/** Least height of the frame's underside (Config.Frame*) over the curb's edge while it is over it (negative: into
	 *  it), and in which phase; bFrameMeasured false when the frame never got over the edge. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Margins")
	float MinFrameClearanceCm = 0.0f;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Margins")
	ERammsRammpGen1CurbPhase MinClearancePhase = ERammsRammpGen1CurbPhase::Idle;
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Curb|Margins")
	bool bFrameMeasured = false;
};

/**
 * The RAMMP Gen1 curb controller (URammsCurbNegotiationController is Gen2's): a stop-and-step sequence
 * with a level chassis, the reference being ramms-sim's mujoco/rammp_gen1/curb_sequence.py. The chassis rides just under the curb's height (from every support's reach)
 * so its frame clears the edge; each pair of supports -- front omni wheels, drive wheels, rear omni wheels --
 * is lifted over the edge and set down in turn, every touchdown lowered from the wheels' measured height to
 * contact and a little past. The rule: the rear omni wheels are not lifted until both drive wheels are down
 * on the far level, translated aft, with the centre of mass ahead of their axle; the crossing aborts if it
 * does not hold. With hub motors on the front omni wheels, they pull the robot forward while the drive wheels
 * are up (and the translators bring them aft); without, the translators carry the drive wheels over and then,
 * braked, pull the chassis over them. The sprung rear's lift is trimmed against the chassis's pitch.
 * Front omni wheels that start off the ground (the outdoor stance) stay up, at least as high as the crossing needs,
 * until they go down over the edge. A finished crossing puts every lift back where it found it (each lift's last
 * command), so the robot ends in the stance it started in.
 *
 * Style Blended (the default; curb.style) is how the real robot's own sequence crosses, and the reference's
 * --sequence blended: the same order and rule, but it keeps rolling at Config.CrawlSpeedCmS and moves each pair as it
 * reaches the edge -- held short of it, slowing to a stop, only while a pair reaching it is not up yet. Each
 * touchdown is one move, to contact and the preload. The drive wheels go over with the translators where they are and
 * are drawn aft once down, as it rolls on to the rear's step; the translators re-centre as it rolls on after it. The
 * phase (curb.phase) is the step begun last: pairs overlap. It needs the powered front omni wheels, which keep it
 * rolling while the drive wheels are up; without them a crossing steps. Begun on the move (curb assist at speed), it
 * slows from that speed along the robot's braking curves, and rolls on through a stop whose wait its lifts will have
 * ended by the time it gets there rather than braking to rest at it (Config.RollThroughMarginSeconds).
 *
 * The rider's stick drives a crossing (Stick): it goes on only while drive.forward is held, pauses when it is let go,
 * and before any wheel has lifted for the curb, held back, cancels it. Curb assist (Assist, curb.assist) starts one when
 * the rider drives forward at a curb it can cross: within Config.MaxApproachDeg of square, the edge within
 * Assist.TriggerDistanceCm. At one it does not cross it stops the robot (Assist.bStopAtRefused), until the rider drives
 * on all the same (the stick let go and held forward, or curb.override).
 *
 * Controls: curb.negotiate (start, at a curb ahead within ScanAheadCm), curb.abort, curb.phase, curb.assist (Off/On;
 * a button on it flips it), curb.style (Stop and step / Rolling: the next crossing's), and while a crossing has the
 * robot drive.forward / turn / strafe (the stick). It is the
 * "curb" drive mode: starting selects it (through the owner's URammsDriveModeSelector when it has one), and a
 * finished or stopped crossing hands back to ReturnModeId once both drive wheels are on the ground. Stopped
 * with them up, nothing in that mode would hold the robot, so it holds the wheels (the powered front omni
 * wheels' hubs at rest) and leaves the lifts to the operator until they are down. Selected by hand (a panel,
 * the mode button) it starts the crossing ahead, as curb.negotiate does; with none to run it says why (the
 * status) and hands straight back. As a selector's initial mode it starts nothing and hands back. Another mode
 * being selected aborts it. The rear-lift rule's mass model has the robot's arm stowed: where the control
 * surface has one, a crossing stows it (arm.stow) and holds its arm.* rate axes at rest until it ends.
 *
 * Its debug view (DebugView, the "Curb view" switches; RammsRammpGen1CurbDebug.cpp) is drawn as Gen2's is: the curb it
 * finds (Terrain), the robot as the crossing sees it (Robot: each wheel and its lift, the wheels on the ground and the
 * centre of mass over them, the frame over the edge, the attitude, the step and what sets the speed), and strip charts
 * of the speeds, the tilt, the margins, the lifts and the translators (Graphs), in the HUD's "Curb view" panel
 * (IRammsHUDPanelProvider) or over the viewport.
 */
UCLASS(ClassGroup = (Ramms), meta = (BlueprintSpawnableComponent))
class RAMMSCORE_API URammsRammpGen1CurbController : public UActorComponent, public IRammsControlContributor, public IRammsDriveMode, public IRammsHUDPanelProvider, public IRammsStopParticipant
{
	GENERATED_BODY()

public:
	URammsRammpGen1CurbController();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FRammsRammpGen1CurbConfig Config;

	/** The drive mode a finished crossing hands back to. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FName ReturnModeId = "differential";

	/** The rider's stick in a crossing. With Stick.bRequired (the default) a crossing goes on only while the stick is
	 *  held forward (drive.forward, which the curb mode takes while it has the robot) and pauses -- the lifts held where
	 *  they are, the wheels braked -- when it is let go or pushed any other way. Before any wheel has lifted for the
	 *  curb, pulled back (or, before anything has moved, pushed sideways) it cancels: the lifts go back where the
	 *  crossing found them and the robot is handed back. It goes at the planned speeds: the stick's share is not
	 *  applied. Off, a crossing runs to its end once begun. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FRammsCurbStick Stick;

	/** Curb assist (curb.assist, Off/On): on, driving forward at a curb this controller can cross starts the crossing. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	FRammsCurbAssist Assist;

	/** How a crossing moves (curb.style): rolling through it as the real robot does, or stopping for each step. A
	 *  crossing under way keeps the style it started with. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb")
	ERammsRammpGen1CurbStyle Style = ERammsRammpGen1CurbStyle::Blended;

	/** What the debug view draws (FRammsCurbDebugView): the curb found (bTerrain), the robot's state (bRobot), graphs
	 *  (bGraphs) and labels (bLabels); Sensing and bPlan are Gen2's and draw nothing here. Also switched from the robot's
	 *  control panel, the "Curb view" group. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Curb|Debug")
	FRammsCurbDebugView DebugView;

	/** Start a crossing of the curb ahead. False, with the reason, when it cannot. */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Curb")
	bool StartCrossing(FString& OutReason);

	/** Stop where it is: the lifts hold, the drive wheels brake. It hands back once the drive wheels are down. */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Curb")
	void Abort(const FString& Reason);

	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	ERammsRammpGen1CurbPhase GetPhase() const { return Phase; }

	/** The last crossing's outcome, or why it stopped. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FString GetStatus() const { return Status; }

	/** What curb.status shows: what the crossing is doing, or how the last one ended, and why -- "Crossing up 15.0
	 *  cm: Drive to the edge", "Paused: ...", "Waiting: the front omni wheels to clear the curb", "Faulted: ... Cross
	 *  the curb ahead to try again" -- and how much it needs the rider. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FString GetStatusLine(ERammsControlTextSeverity& OutSeverity) const;

	/** How the last crossing went (or the one under way, so far): its times, stops, attitude, the rider's
	 *  acceleration and the least margins. Logged when it ends. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	FRammsRammpGen1CurbStats GetStats() const;

	/** What the last crossing (or the one under way) did, step by step, as it was logged. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	TArray<FString> GetPhaseLog() const { return PhaseLog; }

	/** The curb ahead's step (cm, positive up) and the crossing height the last start chose. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Curb")
	void GetCrossing(float& OutStepCm, float& OutCrossingHeightCm) const
	{
		OutStepCm = StepCm;
		OutCrossingHeightCm = CrossingHeightCm;
	}

	// --- IRammsControlContributor
	virtual void DescribeControls(FRammsControlSurface& OutSurface) const override;
	virtual bool ApplyControl(FName Id, float Value) override;
	virtual bool ReleaseControl(FName Id) override;
	virtual bool TriggerControl(FName Id) override;
	virtual bool ReadControl(FName Id, float& OutValue) const override;
	virtual bool ReadTarget(FName Id, float& OutTarget) const override;
	virtual bool ReadControlText(FName Id, FText& OutText) const override;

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
	FRammsCurbAssist		 AuthoredAssist;
	ERammsRammpGen1CurbStyle AuthoredStyle = ERammsRammpGen1CurbStyle::Blended;

public:
	virtual void GetClaimedMotorIds(TArray<FName>& OutIds) const override;

	// --- IRammsDriveMode
	virtual FName GetDriveModeId() const override { return FName("curb"); }
	virtual FText GetDriveModeDisplayName() const override;
	virtual bool  IsDriveModeActive() const override { return bModeActive; }
	virtual void  SetDriveModeActive(bool bActive) override;

	// --- IRammsHUDPanelProvider
	/** The debug view's colour key and graphs as a HUD panel ("Curb view", as Gen2's), wanted while there is something to
	 *  show; with no HUD to host it they are drawn over the viewport instead. */
	virtual void GetHUDPanels(TArray<FRammsHUDPanelDesc>& OutPanels) const override;

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

private:
	friend struct ::FRammsRammpGen1CurbTestAccess;

	enum class ESupport : uint8
	{
		Drive,
		Front,
		Rear
	};

	/** One lift motor's command, ramped toward its goal at its speed. */
	struct FLift
	{
		FName Motor;
		float Cmd = 0.0f;
		float Goal = 0.0f;
		float Rate = 0.0f;	  // this move's rate (base units/s)
		float MaxRate = 0.0f; // its actuator's
	};

	enum ELiftIndex : int32
	{
		ElevatorL,
		ElevatorR,
		TranslatorL,
		TranslatorR,
		FrontArmLift,
		RearLiftLift,
		NumLifts
	};

	/** The curb ahead, as a crossing of it would run (PlanAhead), until one is started on it (Commit). */
	struct FPlan
	{
		FVector EdgePoint = FVector::ZeroVector;
		FVector EdgeNormal = FVector::ForwardVector;
		float	EdgeAheadCm = 0.0f;
		float	ApproachDeg = 0.0f;
		float	StepCm = 0.0f;
		float	NearZ = 0.0f;
		float	HeightCm = 0.0f;
		/** What the robot stops at as it is started (cm/s^2, its drive mode's; 0: not known): a crossing begun on the
		 *  move slows by it. */
		float StopDecelCmS2 = 0.0f;
	};

	// Starting: what stops a start, the curb ahead, and the start on it.
	bool CanStart(FString& OutReason) const;
	bool PlanAhead(FPlan& OutPlan, FString& OutReason, float NoFurtherCm = TNumericLimits<float>::Max()) const;
	bool Commit(const FPlan& Plan, FString& OutReason);
	/** The lifts taken from the robot's level assist for a crossing, and handed back to it (nothing on a robot with
	 *  none, or with it switched off). */
	void YieldLiftsToCrossing();
	void HandLiftsBackFromCrossing();

	// The sequence.
	void Begin();
	void Step(float Dt);
	void EnterPhase(ERammsRammpGen1CurbPhase Next);
	void Finish(bool bAborted, const FString& Why);
	bool SelectMode(FName ModeId);

	// The rider's stick (Stick) and curb assist (Assist).
	bool  StepStick(float Dt, bool& bOutPaused); // false: the rider cancelled the crossing
	/** Slowing to rest (bSteppedSlowing): a tick of it, the wheels held once it is there. */
	void  StepSlowing(float Dt);
	void  PauseCrossing();
	void  ResumeCrossing();
	void  CancelByRider(const FString& Why);
	void  StepAssist(float Dt);
	/** The watch looks: a crossing of the curb ahead begun, if it is one to cross; why not, if it is not. */
	RammsCurb::EAssistFound LookToCross(float TickSeconds, float StopReachCm, FString& Why, RammsCurb::FCurbEdge& Edge);
	/** The nearest step in the way of the wheels, within RangeCm of their hubs (rammp::curb::step_in_way); up to the edge
	 *  Before, where that is to be crossed. bBehind: going back. */
	rammp::curb::StepInWay StepInTheWay(float RangeCm, const RammsCurb::FCurbEdge* Before, bool bBehind = false) const;
	/** The same for the robot turned on the spot, or slid (rammp::curb::step_beside; 1: to the right); neither: ahead. */
	rammp::curb::StepInWay StepBeside(float ReachCm, double Turn, double Slide, const RammsCurb::FCurbEdge* Before, bool bDropsOnly = false, bool bBehind = false) const;
	/** How far it has to go until all of it is over the step ahead (rammp::curb::way_over; cm, 0: none within RangeCm). */
	double WayOver(float RangeCm, bool bBehind = false) const;
	/** Look(In, SurfaceAt) for any of them, as far as ReachCm. */
	template <typename FLook>
	void LookFor(float ReachCm, const RammsCurb::FCurbEdge* Before, bool bBehind, const FLook& Look) const;
	/** Where the robot is and its wheels are, for any. */
	bool				   WayInput(rammp::curb::StepInWayInput& Out) const;
	void				   LogAssistStop();
	void				   ResetAssistStops();
	float RiderForward() const; // the drive.forward the rider holds, as the drive mode that has the robot reads it
	float ForwardSpeedCmS() const; // the drive wheels' speed along the heading (cm/s)
	float StopDecelNow() const;	   // what the drive mode that has the robot would stop it at now (cm/s^2; 0: not known)

	// Primitives: lift moves (synchronised ramps), touchdowns, driving.
	void StartMove(const TMap<int32, float>& Goals, float SettleSeconds);
	bool StartHeights(const TArray<TPair<ESupport, float>>& HeightsCm, float SettleSeconds);
	/** A lifted pair whose move has ended short of clear of the upper level -- the lifts that carry the robot meanwhile have
	 *  sagged (a heavy rider, a grade) -- sent on up by what is wanting. False: it is clear, or has no further to go. */
	bool RaisedFurther(ESupport S);
	/** That, for a lifted pair on its way across in the stepped style: as the robot rolls on downhill its chassis sinks. */
	void KeepClear(ESupport S);
	bool Moving() const;
	void StartTouchdown(ESupport Support, float LevelZ);
	bool StepTouchdown(float Dt);
	/** bApproach: SpeedCmS is the approach speed, which SpeedSetBy says (bDriveApproach). */
	void DriveAt(float SpeedCmS, bool bDriveWheels, bool bFrontOmni, bool bApproach = false);
	void HoldWheels(bool bFrontHubsToo = false); // the front omni wheels' hubs freewheel unless asked
	void ReleaseWheels();
	void HoldFrontHubs(bool bHold); // the powered front omni wheels' hubs alone: at rest, or freewheeling
	void StowArm();				   // arm.stow, and the arm's rate axes gathered for HoldArm
	void HoldArm();				   // those axes at rest under this controller's source: no operator input moves the arm
	bool SwitchedToByHand() const; // activated by a switch from another mode, not as the initial mode
	/** The front omni wheels on their way down off an edge, and it has not rolled far enough on for them to go lower. */
	bool FrontArmWaits() const;
	void StepLifts(float Dt);

	// Sensing.
	USceneComponent*				   Body(FName Name) const;
	FVector							   BodyPos(FName Name) const;
	bool							   SurfaceZ(const FVector& At, float& OutZ) const;
	/** What the batch of traces under way passes through (RammsCurb::FSurfaceTraceBatch); null outside one. */
	mutable const FCollisionQueryParams* SurfaceTraceParams = nullptr;
	float							   Along(const FVector& P) const;  // past the edge, square to it (cm, negative before it)
	float							   LaggingAlong(ESupport S) const; // the pair's hub further back
	float							   LeadingAlong(ESupport S) const; // the pair's hub further on
	float							   Radius(ESupport S) const;
	/** The higher wheel's bottom above the ground under its hub; OutLower, the lower wheel's. */
	float TouchGap(ESupport S, float LevelZ, float* OutLower = nullptr) const;
	/** A touchdown's look: the higher wheel's gap, StandsAboveCm read off the lower one as it comes to stand (true: that
	 *  has just been, by the lift having gone on; once its move has ended, less far on will do).
	 *  bOutOneStands: the lower one does, by the same. */
	bool							   FeelForGround(ESupport S, float LevelZ, float& LowestGapCm, float& HeightAtLowestCm, float& OutGapCm, bool& bOutOneStands, bool bEnded = false);
	float							   HeightNow(ESupport S) const;			// its table height at the joint's angle
	float							   PitchRad() const;					// positive nose up
	float							   ComAheadOfAxleCm() const;
	const FRammsRammpGen1SupportTable& TableOf(ESupport S) const;
	bool							   AngleFor(ESupport S, float HeightCm, float& OutAngle, FString& OutWhy) const;
	TArray<int32>					   LiftsOf(ESupport S) const;
	float							   TranslatorReachCm() const;
	bool							   IsCrossing() const;
	bool							   DriveWheelsLoaded();	   // both down on the ground under them, taking load
	/** Whether both bear load, where the backend says what the robot stands on (false: it does not say). */
	bool ReadDriveWheelLoads(bool& bOutLoaded) const;
	/** The backend says that they do not both. */
	bool							   DriveWheelsBearNothing() const;
	bool							   FrontOffGround() const; // both front omni wheels clear of the ground under them
	void							   StopLevelling();		   // the rear's levelling trim into its lift's command, and off

	/** The rear-lift rule, as measured (logged when it holds); bOutDriveAbove: a drive wheel is above the far level. */
	bool CheckRearLift(FString& OutWhy, bool& bOutDriveAbove);
	/** This tick's measurements (GetStats), while a crossing runs. */
	void   MeasureTick();
	double SimNow() const; // the backend's clock, or the world's when it keeps none
	/** Every wheel as measured, in this order: the drive wheels, the front omni wheels, the rear omni wheels (by ESupport),
	 *  left then right. */
	void SampleWheels(TArray<RammsRammpGen1Curb::FWheelSample>& Out) const;
	/** SampleWheels' wheels, measured once a tick (at the first call in it) and kept for the rest of it: the crossing's
	 *  measurements, the graphs and the robot layer each want them. */
	const TArray<RammsRammpGen1Curb::FWheelSample>& WheelsThisTick() const;
	/** The centre of mass of the config's mass model (world): the chassis-fixed mass at its place on the chassis
	 *  (FixedComLocal), and each drive assembly at its hub. */
	FVector ComNow() const;
	/** The chassis-fixed mass's centre of mass in the chassis's frame (cm): FixedComAheadCm, FixedComRightCm, FixedComUpCm. */
	FVector FixedComLocal() const;
	/** The physics' own centre of mass and what bears, where the backend reports them and Ramms.Curb.DebugPhysicsCom or the
	 *  stability trace asks (RammsRammpGen1CurbDebug.cpp): kept in DebugState for the robot layer and the graphs. */
	void ReadDebugPhysics();
	/** One line of the stability trace (RammsCurb::StabilityTracePath). */
	void WriteStabilityTrace(const FString& Path) const;
	/** Where the frame's underside (Config.Frame*) crosses the edge's line, its least height over the upper level (cm,
	 *  negative: into the curb); false while it is not over the edge. */
	bool FrameOverEdge(float& OutClearanceCm) const;
	/** A support's height (its table's, cm) at its lift's angle, measured or as last commanded -- by this controller in a
	 *  crossing, by whichever controller has the lifts otherwise; false for a command when none has been given. */
	bool LiftHeightCm(ESupport S, bool bCommanded, float& OutCm) const;
	/** What sets the chassis's speed in a crossing now, in words (the debug view's): put together when asked, from what the
	 *  drive or the rolling speed law noted on the last tick. */
	FString SpeedSetBy() const;

	TPimplPtr<RammsRammpGen1Curb::FCrossingMeter> Meter;

	// The debug view (DebugView; RammsRammpGen1CurbDebug.cpp).
	/** What the view keeps between frames: the graphs, the labels and the panel and overlay they are drawn in, the speeds'
	 *  windows, the look ahead (Private/Curb). Mutable: the HUD's panel reaches it through a const call. */
	mutable TPimplPtr<RammsRammpGen1Curb::FViewState> DebugState;
	/** The labels', and with no HUD to host them the colour key's and the graphs', draw over the viewport
	 *  (UDebugDrawService). */
	FDelegateHandle DebugDrawHandle;
	/** Once a tick, whatever path the tick took: the look ahead, the graphs' sample, the world layers drawn. */
	void TickDebugView(float DeltaTime);
	/** The layers, in the world. */
	void DrawDebugTerrain(const UWorld* World) const;
	void DrawDebugRobot(const UWorld* World) const;
	/** The labels over the viewport, and the colour key and the graphs too while no HUD hosts them as a panel. */
	void DrawDebugOverlay(UCanvas* Canvas, APlayerController* Player);
	/** The colour key and the graphs, Width wide (Height tall, or as tall as they need when 0), from the painter's origin
	 *  down; their height. */
	float PaintDebugPanel(const RammsCurb::FDebugPainter& Painter, float Width, float Height, bool bDraw) const;
	/** A layer drawn in the world wants its colour key. */
	bool WantsDebugKey() const;
	/** The rear-lift rule's centre of mass ahead of the drive axle (cm), Com the centre of mass: in a crossing as the rule
	 *  measures it, along the edge's normal (bAsModelled: the rule's own figure, from the mass model; else Com's, against
	 *  the drive hubs); along the chassis's heading otherwise. */
	float ComAheadForView(const FVector& Com, bool bAsModelled = true) const;

	// The rolling crossing (Style Blended). Each pair's state, by ESupport.
	enum class EPair : uint8
	{
		Near,	  // on the level it is leaving
		Lifting,  // going up off it
		Up,		  // its lower wheel clear of the upper level
		Lowering, // touching down on the far level
		Pressing, // the drive wheels set down again (drawn aft, they carried less)
		Far		  // down on the far level
	};
	struct FBlendTouch
	{
		bool  bActive = false;
		bool  bPreload = false; // contact made: on past it by the preload
		float LevelZ = 0.0f;
		float PlanCm = 0.0f; // the support's height for contact, as measured when it began
		float LowestGapCm = 1.0e9f, HeightAtLowestCm = 0.0f; // RammsRammpGen1Curb::StandsOnHigherGround's
	};
	/** What the rolling speed law held to on a tick (the debug view's: SpeedSetBy). */
	enum class EBlendSpeed : uint8
	{
		Starting, // no tick of the law yet
		Approach, // the approach speed, the front omni wheels still short of BlendNearCm from the edge
		Crawl,	  // the crawl speed
		Slowing,  // under it, for a stop short of the edge (BlendStop)
		Rolling,  // under it, to roll through a stop short of the edge as what it waits for comes (begun on the move)
		Held,	  // stopped short of the edge for it
		Stopping  // after the crossing, to rest in the starting pose
	};
	/** A stop short of the edge the rolling crossing makes, and what it waits for (BlendStopWords puts it in words). */
	enum class EBlendStopFor : uint8
	{
		None,
		Height,			// the chassis to reach its crossing height
		Clear,			// Support's pair to clear the level at LevelZ
		FrontDownFirst, // the front omni wheels down on the far level, before the drive wheels go up
		DriveDownFirst	// the drive wheels down on the far level and the translators aft, before the rear omni wheels go up
	};
	struct FBlendStop
	{
		EBlendStopFor For = EBlendStopFor::None;
		ESupport	  Support = ESupport::Front;
		float		  LevelZ = 0.0f;
	};
	/** A stop's words: what it waits for, as the status and the debug view say it. */
	FString BlendStopWords(const FBlendStop& Stop) const;
	/** Rolling at SpeedCmS: the drive wheels (unless free) at it plus the translators' speed, the front omni wheels' hubs at it. */
	void RollAt(float SpeedCmS);
	/** The log; Display becomes the phase. */
	void NoteBlended(ERammsRammpGen1CurbPhase Display, const FString& What);

	/** SeedCmS: the forward speed the robot has as the crossing takes it over (cm/s; 0 from rest): its speed starts there. */
	void BeginBlended(float SeedCmS);
	void StepBlended(float Dt);
	/** False when the touchdown could not be started: the crossing has been ended (Finish), and the caller must leave it so. */
	bool  StartBlendTouch(ESupport S, float LevelZ);
	bool  StepBlendTouch(ESupport S);				   // true the tick it finishes
	float LowGap(ESupport S, float LevelZ) const;	   // the lower wheel's bottom above LevelZ
	float CmdHeight(ESupport S) const;				   // its table height at the lift's command
	float TimeToTouch(ESupport S, float LevelZ) const; // its lift's time to lower it onto LevelZ at full speed (s)
	void  RearGateBlended(float LiftCm);
	/** Begun on the move (Config.RollThroughMarginSeconds): how long (s) until the lifts' moves have ended, settling too;
	 *  and until the pair's lower wheel is Config.BlendClearCm over LevelZ, as measured, on the move its lifts are making
	 *  (under 0: that move does not take it there). */
	float MoveSecondsLeft() const;
	float SecondsToClear(ESupport S, float LevelZ) const;

	UPROPERTY(Transient)
	TObjectPtr<URammsRobotBaseComponent> Base;

	ERammsRammpGen1CurbPhase Phase = ERammsRammpGen1CurbPhase::Idle;
	FString					 Status;
	bool					 bModeActive = false;
	bool					 bStartPending = false;	 // asked to start; begins once the mode is active
	bool					 bHoldUntilDown = false; // stopped with the drive wheels up: no hand-back until they are down
	bool					 bStoppedWheelsUp = false; // the robot's last stop latched with the drive wheels up
	double					 StoppedAtSimTime = -1.0;  // the backend's clock as that stop latched
	bool					 bHubsUntilDown = false;   // power came back with them still up and another mode has the robot: the front hubs are held until they are down
	bool					 bDriveWheelsUp = false; // lifted by this crossing, not yet touched down again
	bool					 bHoldContact[2] = { false, false };
	float					 HoldContactCm[2] = { 0.0f, 0.0f }; // each drive wheel's table height where it met the ground
	bool					 bHandBackWarned = false;
	bool					 bPowered = false; // the front omni wheels have hub motors
	bool					 bClimb = true;
	float					 StepCm = 0.0f;			  // signed: positive up
	float					 CrossingHeightCm = 0.0f; // above the lower level, from the reference pose
	float					 NearZ = 0.0f, FarZ = 0.0f;
	FVector					 EdgePoint = FVector::ZeroVector;
	FVector					 EdgeNormal = FVector::ForwardVector; // square to the edge, onto the far level (Along measures along it)

	// A crossing faulted or stopped with the stick held forward: it must come back to centre before it drives the mode
	// handed back to.
	bool bCentreOnHandBack = false;

	// The stick and curb assist.
	FVector							   StickInput = FVector::ZeroVector; // drive.forward, .turn, .strafe while the curb mode has the robot
	TPimplPtr<rammp::curb::StickGate>  StickGate;
	TPimplPtr<RammsCurb::FAssistWatch> AssistWatch;
	TPimplPtr<RammsCurb::FAssistStop>  AssistStop; // ...and its stop short of a curb that is not crossed (Assist.bStopAtRefused)
	TPimplPtr<RammsCurb::FAssistStop>  AssistStopBehind; // ...and the same for where the robot backs (Assist.bStopBehind)
	bool							   bStickPaused = false;
	bool							   bLegsMoved = false;	   // the stick has let the crossing go on at least once
	bool							   bCancelling = false;	   // the rider cancelled: the lifts going back, then the hand-back
	bool							   bFrontHubsHeld = false; // HoldWheels has the powered front omni wheels' hubs at rest
	FString							   StickWhy, CancelWhy, CrossingStatus;
	float							   SavedDriveCmS = 0.0f; // the drive a pause stopped, for the resume
	bool							   bSavedDriveWheels = false, bSavedDriveFront = false, bSavedFrontHubs = false, bSavedDriveApproach = false;

	FLift Lifts[NumLifts];
	float StartCmd[NumLifts] = {}; // where the crossing found each lift (its last command): a finished crossing returns there
	// The robot's level assist was told this crossing takes the lifts (URammsLevelAssistComponent::YieldTo) and has
	// not been handed them back: told once for as long as this mode holds them, and handed back once.
	bool  bLevelYielded = false;
	bool  bFrontUp = false;		   // the front omni wheels started off the ground: they stay up until they go down over the edge
	float SettleLeft = 0.0f;
	float PhaseSeconds = 0.0f;
	bool  bLevel = false; // trim the rear lift against the pitch
	float RearTrimRad = 0.0f;
	/** How the road lies along the robot (rad, nose up), as read with all of it on the near level and then on the far:
	 *  what the chassis is trimmed to. */
	float GroundPitchRad = 0.0f;
	/** The rear pair's gap over the ground as measured (cm, the higher wheel's), and what it was as that was read, standing:
	 *  how far off it is, measured a little wrong or not, is the difference. */
	float RearGapCm() const;
	float RearStoodAtCm = 0.0f;
	void  ReadGroundPitch();
	/** Twice how far (cm) off the level a wheel comes down to the ground under it may be, that far past the edge: half the
	 *  step, and more for a road that rises or falls. */
	float LandingWindowCm(float PastEdgeCm) const;

	// The rolling crossing.
	bool		bBlended = false; // this crossing rolls (Style Blended, the front omni wheels powered)
	EPair		PairState[3] = { EPair::Near, EPair::Near, EPair::Near };
	FBlendTouch BlendTouch[3];
	float		StandsAboveCm[3] = {}; // how far above the ground as measured each pair was found to stand (0: on it)
	bool		bRaised = false;	 // the chassis at its crossing height
	bool		bDriveFree = false;	 // the drive wheels freewheel: their arms are lifting them off the ground
	bool		bPressed = false;	 // the drive wheels have been set down again once
	int32		BlendEnd = 0;		 // after the rear is down: 1 translators back, 2 to the stance, 3 stopping
	float		BlendV = 0.0f;		 // the speed it rolls at (cm/s)
	float		BlendWantCmS = 0.0f; // what its speed law asked for on the last tick, before the acceleration limit (cm/s)
	double		BlendFrontAt = -1.0; // when the front omni wheels reached the edge, and the rear's touchdown (s)
	double		BlendRearOn = -1.0;
	// What the speed law held to on its last tick, the stop short of the edge that slowed or held it (if one did), and the
	// front omni wheels' distance short of the edge then (cm): the debug view's, put in words by SpeedSetBy when asked.
	EBlendSpeed BlendSpeed = EBlendSpeed::Starting;
	FBlendStop	BlendStop;
	float		BlendFrontNearCm = 0.0f;

	// Begun on the move and still above what its speed law asks: it slows more firmly until it first is not, and is
	// braked to each stop short of the edge at BlendBrakeCmS2 (what the robot stopped at as it was started), allowing for
	// the chassis' lag (Config.DriveLagSeconds); ChassisRunCmS is the chassis' own speed, tick to tick (cm/s).
	bool  bBlendSeeded = false;
	bool  bBlendOnTheMove = false; // begun on the move: its stops are rolled through where their waits will be over in time
	// A stepped crossing begun on the move, or one let go of on the move: slowing to rest at what the robot stops at (the
	// speed now, cm/s), not yet still.
	bool  bSteppedSlowing = false;
	float SteppedSlowCmS = 0.0f;
	float BlendBrakeCmS2 = 0.0f;
	float CommitStopDecelCmS2 = 0.0f; // the start's (FPlan::StopDecelCmS2), for the crossing it begins
	float ChassisRunCmS = 0.0f;
	// ...taken between the poses read and when they were taken (the backend's GetTransformTime; under 0: no such clock).
	float  ChassisPoseAlong = 0.0f;
	double ChassisPoseAt = -1.0;
	// Curb assist's look at the backend's clock: the step between ticks it times the take-over by (s; under 0: none yet).
	double AssistLastSim = -1.0;

	// Touchdown.
	ESupport TouchSupport = ESupport::Drive;
	float	 TouchLevelZ = 0.0f;
	int32	 TouchStage = 0; // 0 lowering to contact, 1 preload, 2 settle
	float	 TouchTargetCm = 0.0f;
	float	 TouchPlanCm = 0.0f; // the first target: the search goes no more than 4 cm past it
	float	 TouchLowestGapCm = 1.0e9f, TouchHeightAtLowestCm = 0.0f; // RammsRammpGen1Curb::StandsOnHigherGround's

	// Driving (cm/s along the heading; 0 holds).
	float		  DriveCmS = 0.0f;
	bool		  bDriveWheels = false, bDriveFront = false;
	bool		  bDriveApproach = false; // DriveCmS is the approach speed (DriveAt's bApproach), not the creep
	TArray<FName> Braked;
	TArray<FName> ArmAxes; // the arm's rate axes, held at rest while a crossing runs
	double		  LastSimTime = -1.0;
	float		  PhaseValue = 0.0f; // a phase's own number (a translator goal, a target distance)

	// Body's lookups: it runs many times a tick, on a pawn with hundreds of components.
	mutable TMap<FName, TWeakObjectPtr<USceneComponent>> BodyCache;

	TArray<FString> PhaseLog;

	// How the last crossing ended, and the watches that end one that has stopped getting anywhere.
	enum class EEnd : uint8
	{
		None,
		Done,
		Stopped,   // Abort, or another drive mode selected
		Cancelled, // by the rider's stick
		Faulted
	};
	/** A wheel has gone up for the curb: a crossing stopped from here cannot simply begin again where it stands. */
	bool CrossedAny() const;
	/** The last crossing stopped with nothing across, and the robot is still where it stopped: a start looks for the
	 *  curb from behind the drive wheels (the front omni wheels may already be over the edge). */
	bool RetryHere() const;
	/** The chassis's commanded speed along the heading (cm/s): the drive less the translators', or the front omni
	 *  wheels' pull. */
	float CommandedSpeedCmS() const;
	/** Driven but not moving for Config.StallSeconds: a fault. False when it faulted. */
	bool	WatchStall(float Dt);
	FString RetryHint() const;

	/**
	 * A crossing the robot's stop ended (its emergency stop, a power loss) with a wheel already gone up for the curb, as
	 * it stood. It is never taken up by itself; asked again where it stopped (curb.negotiate, the curb mode selected, curb
	 * assist with the stick pushed forward) it is taken up from there, in the direction it was going: every pair, lift and
	 * touchdown as the stop left it, paused until the stick goes on as a crossing the stick paused is. Only where the robot
	 * stands as it stopped -- within TakeUpLeftCm and TakeUpTurnedDeg, each pair on the level it stood on (its hubs within
	 * TakeUpPairCm of their height) -- with every lift where the stop left it (not after the rider has moved it, backed it
	 * off or turned it by hand): else a crossing is planned afresh, or refused as ever. Kept through a power restore, and
	 * while the take-up asked for is on its way (until it has gone on from where it stopped); forgotten at a simulation
	 * reset, and once the robot has been driven more than StoppedCrossingLeftCm off where it stopped (it is no longer
	 * astride the curb).
	 */
	struct FStoppedCrossing
	{
		bool					 bValid = false;
		ERammsRammpGen1CurbPhase Phase = ERammsRammpGen1CurbPhase::Idle;
		float					 Goal[NumLifts] = {};
		float					 Rate[NumLifts] = {};
		float					 HeldAt[NumLifts] = {}; // each lift's command as the stop held it (its reading where none)
		float					 SettleLeft = 0.0f;
		bool					 bLevel = false;
		float					 DriveCmS = 0.0f;
		bool					 bDriveWheels = false, bDriveFront = false, bDriveApproach = false, bFrontHubs = false;
		bool					 bCancelling = false;
		FString					 CancelWhy, CrossingStatus;
		FVector					 ChassisAt = FVector::ZeroVector;
		double					 StoppedAt = -1.0;
		/** The chassis' heading (deg, world yaw) and each pair's hubs' height (cm, world: drive, front, rear) as it stopped. */
		float YawDeg = 0.0f;
		float PairZ[3] = {};
		bool  bPairZ = false;
		/** Taken up: kept until the crossing has gone on from where it stopped (a phase on, a lift moved, the robot moved),
		 *  so that one ended before that -- another stop, a mode selected by hand -- is still there to take up. */
		bool bTakenUp = false;
	};
	FStoppedCrossing	   Stopped;
	static constexpr float StoppedCrossingLeftCm = 50.0f;
	static constexpr float TakeUpLeftCm = 5.0f;
	static constexpr float TakeUpTurnedDeg = 3.0f;
	static constexpr float TakeUpPairCm = 3.0f;
	bool				   bTakeUpPending = false; // asked to take it up; done as the mode begins (Begin)
	/** The stopped crossing can be taken up now; else why not (empty: there is none). bOutLiftsMoved: why not is a lift
	 *  moved since (put back, it can). */
	bool CanTakeUpStopped(FString& OutWhy, bool* bOutLiftsMoved = nullptr) const;
	/** Begin, for a stopped crossing taken up. */
	void TakeUpStopped();
	/** The crossing as the stop finds it, kept to be taken up (OnRobotStopped). */
	void RecordStoppedCrossing();
	/** Each pair's hubs' height (cm, world: drive, front, rear). False: a body is missing. */
	bool PairHeights(float OutZ[3]) const;
	/** The chassis' heading (deg, world yaw). */
	float ChassisYawDeg() const;
	/** Every pair on the far level, only the lifts on their way back to the starting pose (Recentre, Restore). */
	bool IsAcrossButForTheLifts() const;

	EEnd	LastEnd = EEnd::None;
	EEnd	PendingEnd = EEnd::None; // set by an Abort before its Finish: a stop, not a fault
	bool	bRetryable = false;
	FVector RetryAt = FVector::ZeroVector; // the chassis where it stopped
	FString StartRefusal;				   // why the last start was refused; cleared when one is made
	FString WaitWhy;					   // rolling: what a stop short of the edge holds it for, while one does
	float	HeldSeconds = 0.0f;			   // held for it with nothing moving
	float	StalledSeconds = 0.0f;
	float	FrontCreepCmS = 0.0f; // DriveOver, powered: the front omni wheels' pull while they pull
	float	ChassisAlong = 0.0f;
	float	ChassisSpeedCmS = 0.0f; // measured along EdgeNormal, filtered
	bool	bChassisSpeedValid = false;
};
