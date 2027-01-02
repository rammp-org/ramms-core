// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "RammsDifferentialDriveTypes.h"
#include "RammsControlContributor.h"
#include "RammsDriveMode.h"
#include "RammsRobotStop.h"
#include "Templates/PimplPtr.h"
#include "RammsDifferentialDriveController.generated.h"

class UPrimitiveComponent;
struct FBodyInstance;
class URammsRobotBaseComponent;

namespace RammsDrive
{
	struct FCarry;
	struct FDriveGround;
	struct FDriveHold;
	struct FSpeedScaleRequests;
	struct FTorqueHold;
	struct FWheelAngle;
} // namespace RammsDrive

/** Which of its bounds set how hard the differential drive's last stop braked (GetLastStopBound). */
UENUM(BlueprintType)
enum class ERammsStopBound : uint8
{
	/** Nothing has been braked to rest by the hold yet. */
	None,
	/** The programmed deceleration (BrakeDeceleration). */
	Programmed,
	/** The share of the drive motors' torque a stop may ask for (BrakeMotorTorqueShare). */
	MotorTorque,
	/** What the drive wheels grip. */
	Grip,
	/** What keeps the robot's other wheels on the ground (BrakePitchShare). */
	Pitch
};

/**
 * Differential drive controller component for powered wheelchair simulation
 * Manages motor control, applies forces to wheels, tracks odometry
 */
UCLASS(ClassGroup = (Ramms), meta = (BlueprintSpawnableComponent))
class RAMMSCORE_API URammsDifferentialDriveController : public UActorComponent, public IRammsControlContributor, public IRammsDriveMode, public IRammsStopParticipant
{
	GENERATED_BODY()

public:
	URammsDifferentialDriveController();

protected:
	virtual void BeginPlay() override;

public:
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	// ========== Drive Configuration ==========

	/** Control mode selection */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Control")
	EDriveControlMode ControlMode = EDriveControlMode::TorqueControl;

	/** Name of the skeletal mesh component containing the wheel bones (leave empty to auto-find first skeletal mesh) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Wheels")
	FName SkeletalMeshComponentName = NAME_None;

	/**
	 * Left drive-motor Id in the robot's motor registry, used when a
	 * URammsRobotBaseComponent is present on the actor — physics I/O then routes
	 * through it (Chaos or MuJoCo) instead of touching a wheel bone directly.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Wheels")
	FName LeftMotorId = FName("left_motor");

	/** Right drive-motor Id (see LeftMotorId). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Wheels")
	FName RightMotorId = FName("right_motor");

	/** With a base component: replace TrackWidth with the measured separation
	 *  of the two drive motors on the first tick it's available (the measured
	 *  value is logged either way, so it can be checked against TrackWidth). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Wheels")
	bool bUseMotorSeparationAsTrackWidth = false;

	/** Left wheel bone name — the fallback Chaos path when no base component is present. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Wheels")
	FName LeftWheelBoneName = FName("left_motor");

	/** Right wheel bone name — the fallback Chaos path when no base component is present. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Wheels")
	FName RightWheelBoneName = FName("right_motor");

	/** Wheel radius in cm */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Wheels", meta = (ClampMin = "1.0"))
	float WheelRadius = 18.0f;

	/** Distance between left and right wheels in cm */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Wheels", meta = (ClampMin = "10.0"))
	float TrackWidth = 60.0f;

	// ========== Motor Configuration ==========

	/** Motor parameters for left wheel */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Motor")
	FMotorParameters LeftMotorParams;

	/** Motor parameters for right wheel */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Motor")
	FMotorParameters RightMotorParams;

	// ========== Torque Control Settings ==========

	/** Torque multiplier for torque control mode */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Torque Control", meta = (ClampMin = "0.0"))
	float TorqueMultiplier = 1.0f;

	/** Resistive torque coefficient - opposes wheel motion (simulates back-EMF and friction) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Torque Control", meta = (ClampMin = "0.0"))
	float ResistiveTorqueCoefficient = 0.5f;

	/** Maximum turning speed (angular velocity) in degrees per second. Torque
	 *  control damps a turn faster than this; velocity control asks for it at
	 *  full steer (0: the stick's steer mixed straight into MaxVelocity). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Torque Control", meta = (ClampMin = "0.0"))
	float MaxTurningSpeed = 90.0f;

	// ========== Velocity Control Settings ==========

	/** Maximum target velocity in cm/s */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Velocity Control", meta = (ClampMin = "0.0"))
	float MaxVelocity = 200.0f;

	/**
	 * Driven by speed (VelocityControl), the two drive wheels push the robot no harder than leaves its other wheels on the
	 * ground: the share of the load on them that the push may take off them, where the weight is thrown onto the drive wheels
	 * alone. A robot with nothing on the ground ahead of them, thrown into full reverse from rest or from full speed ahead,
	 * pitches over onto its front, and so does one whose stick is eased at speed down a slope. Under 1 every wheel stays
	 * down; 0: driven as hard as the motors can. Pulled back to stop, the robot brakes as hard as it does with the stick let
	 * go, where BrakePitchShare is the same. On a slope steeper than the share has it stand on, it is pushed hard enough to be
	 * held there and to change its speed by 30 cm/s^2, and no harder: it slows down little there. While those other wheels bear
	 * nothing it is half the share, so that they come down again: a robot that stands on its drive wheels alone sets off and
	 * slows half as quickly. Only the push along its way is held to it, not how it turns. Needs the backend to say what the
	 * robot stands on (MuJoCo), as BrakePitchShare does; where something bears on the side the weight goes to, there is
	 * nothing to hold it to.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Velocity Control", meta = (ClampMin = "0.0", ClampMax = "2.0"))
	double DrivePitchShare = 0.8;

	/** PID Proportional gain */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Velocity Control|PID", meta = (ClampMin = "0.0"))
	float PID_Kp = 10.0f;

	/** PID Integral gain */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Velocity Control|PID", meta = (ClampMin = "0.0"))
	float PID_Ki = 0.5f;

	/** PID Derivative gain */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Velocity Control|PID", meta = (ClampMin = "0.0"))
	float PID_Kd = 1.0f;

	/** Maximum integral windup value */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Velocity Control|PID", meta = (ClampMin = "0.0"))
	float PID_IntegralMax = 100.0f;

	// ========== Braking ==========

	/** Enable automatic braking when input is at rest */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking")
	bool bEnableAutoBraking = false;

	/** Input magnitude threshold below which brakes engage */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float BrakingThreshold = 0.01f;

	/** Brake torque to apply when braking (N*m) - acts as damping coefficient */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking", meta = (ClampMin = "0.0"))
	float BrakeTorque = 2.0f;

	/** Velocity threshold below which brakes engage (cm/s) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking", meta = (ClampMin = "0.0"))
	float BrakingVelocityThreshold = 5.0f;

	/**
	 * How hard (cm/s^2) the drive brakes slow the robot, with the input at centre: auto-braking
	 * (bEnableAutoBraking), and on the way to the parking brakes (ParkingBrakeSpeed). The two
	 * drive wheels are brought to rest down a ramp of rate at this deceleration, rather than as
	 * hard as BrakeTorque can stop them, as a power chair's controller decelerates when its stick
	 * is let go. BrakeTorque becomes the gain that keeps each wheel on the ramp. Without
	 * the ramp, the Chaos chair stopped from 1.8 m/s in 0.2 s, at over 1 g, and pitched up to 8 deg
	 * onto its front casters. At the default it stops from 1.8 m/s in about half a metre, peaking
	 * at about 0.7 g (the wheels lag the ramp, then catch it up), pitching under a degree. A turn
	 * under way slows at the same rate. Downhill, the ramp holds the robot to it: the wheels run
	 * on ahead of the ramp, and BrakeTorque brakes them harder. 0 brakes as hard as BrakeTorque
	 * can, as before. The torque hold (bHoldWhenIdle where the backend simulates the wheels'
	 * joints: MuJoCo) brakes its target to rest at this deceleration too, eased in over
	 * BrakeRampInSeconds, at most what the drive motors can brake VehicleMass at (four
	 * fifths of their torque) and, where the backend says what the robot stands on, what
	 * the drive wheels grip with the weight moving along the robot as it brakes (Gravity
	 * loads, below); at 0 it brakes gently (30 cm/s^2), as before.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking", meta = (ClampMin = "0.0"))
	float BrakeDeceleration = 750.0f;

	/** How long (s) braking takes to reach BrakeDeceleration from none, so that letting go of the
	 *  stick does not jerk the robot (0: at once). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking", meta = (ClampMin = "0.0"))
	float BrakeRampInSeconds = 0.1f;

	/**
	 * The normal stop (the stick let go), per robot: the most of the drive motors' torque its
	 * deceleration may ask for; the rest is left to the loop that keeps the wheels on the
	 * braking target. With BrakeDeceleration (the programmed deceleration, as a power chair's
	 * controller has one) and BrakeRampInSeconds (its soft start) this is what a robot's stop is
	 * authored with; BrakeDeceleration at its default asks for more than any of these robots'
	 * motors give, so this share and the two bounds below decide. Always within what the drive
	 * wheels grip. The console variable ramms.Drive.BrakeTorqueShare, set over 0, takes its
	 * place on every robot (A/B runs). Only the torque hold reads it (bHoldWhenIdle on a backend
	 * that simulates the wheels' joints): on the Chaos backend a stop is the brake ramp at
	 * BrakeDeceleration and this does nothing. (A double, so that the default is the same number
	 * the drive braked with before it could be authored.)
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking", meta = (ClampMin = "0.05", ClampMax = "1.0"))
	double BrakeMotorTorqueShare = 0.8;

	/**
	 * The normal stop: braking the way that throws the weight onto the drive wheels, the share
	 * of the load on the robot's other supports that it may take off them. Under 1 every wheel
	 * stays on the ground (the default leaves a fifth of their load on them); 0: the stop is not
	 * kept within it, and the other wheels may lift. The console variable
	 * ramms.Drive.BrakePitchShare, set to 0 or more, takes its place on every robot. Needs the
	 * backend to say what the robot stands on (MuJoCo): on the Chaos backend it does nothing.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking", meta = (ClampMin = "0.0", ClampMax = "2.0"))
	double BrakePitchShare = 0.8;

	/** How hard (cm/s^2) the torque hold's last stop braked at most: the least of the programmed
	 *  deceleration, the motor torque share, the wheels' grip and the pitch share. 0 before any. */
	UFUNCTION(BlueprintPure, Category = "Drive|Braking")
	float GetLastStopDecelerationCmS2() const { return static_cast<float>(LastStopDecel); }

	/** Which of them it was. */
	UFUNCTION(BlueprintPure, Category = "Drive|Braking")
	ERammsStopBound GetLastStopBound() const { return LastStopBound; }

	/** How hard (cm/s^2) a stop begun now would brake, heading forward (TravelSign above 0) or back: as the torque
	 *  hold's stop does (GetLastStopDecelerationCmS2), the least of the programmed deceleration, the motor torque share
	 *  and, where the backend says this tick what the robot stands on, the wheels' grip and the pitch share; where the
	 *  hold does not run (a backend that does not simulate the wheels' joints), the programmed deceleration. A curb
	 *  crossing begun on the move slows the robot by it. 0 for a TravelSign of 0. */
	UFUNCTION(BlueprintPure, Category = "Drive|Braking")
	float GetStopDecelerationNowCmS2(float TravelSign = 1.0f) const;

	/**
	 * With the input at centre, bring the robot to rest -- both drive wheels
	 * braked together from its forward speed, at no more than 30 cm/s^2
	 * (twice that while a slope pulls them on; a turn under way stops) --
	 * and hold it there: each wheel is given the
	 * torque that keeps it at the angle it stopped at (a stiff loop on its
	 * angle, with an integral that takes a slope's pull; the two never more
	 * than half a centimetre of travel apart in what they bring back), so on
	 * a slope the robot stays where it stopped instead of rolling away. Like a brake rather than a drive, with a robot base the
	 * holding torque may reach the actuator's whole range (its registry
	 * ControlRange), not only the motor parameters' MaxTorque the input
	 * scales to. Moving the input off centre lets go: in VelocityControl the
	 * two speed loops begin with the wheels' loads (Gravity loads, below);
	 * in TorqueControl the holding torque fades out over half a second into
	 * the control mode's own rather than dropping at once (the input is a
	 * torque there: one smaller than a slope's pull lets the robot roll back
	 * once the hold has faded, as it would have without it). Nothing is held
	 * for the first second
	 * after the mode's first tick: the robot is being put down as it
	 * spawns, its legs jumping into the initial stance (a leg carrying
	 * its wheel fore/aft), and a wheel held meanwhile would drag the chassis
	 * instead of rolling with its leg. While on, this takes the place of auto-braking
	 * (bEnableAutoBraking). Off, the wheels are left to the control mode with
	 * the input at centre, as before.
	 *
	 * The hold is a torque loop on each wheel's angle with gains from
	 * VehicleMass and WheelRadius, so it runs only where the robot base's
	 * backend simulates both drive wheels' joints -- reports their angles and
	 * applies a torque in N.m (URammsRobotBaseComponent::SimulatesMotorJoint:
	 * MuJoCo). Where that backend brakes both drive wheels too
	 * (URammsRobotBaseComponent::HasMotorBrake: MuJoCo), the hold closes the
	 * brakes once it has the robot at rest, and they hold it from then on --
	 * on a slope across it too -- the motors beneath them holding the slope's
	 * pull along its way. On the Chaos backend, whose wheel torque is an acceleration
	 * change and whose wheels report no angle, and without a robot base, this
	 * has no torque hold: the robot is held by its drive wheels' parking brakes
	 * instead (ParkingBrakeSpeed), and HoldsRobotStill() is false.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking")
	bool bHoldWhenIdle = true;

	/**
	 * Where the wheels cannot be held with torque (the Chaos backend), bHoldWhenIdle
	 * engages the drive wheels' parking brakes (URammsRobotBaseComponent::SetMotorBrake)
	 * once the input is at centre and the treads have slowed below this speed (cm/s), or
	 * the robot turns back against the way it was going when let go (on a slope it passes
	 * through rest in a frame) --
	 * as a power chair's electromagnetic brakes close when it stops -- and releases them
	 * the moment it is driven again. Without them a robot stopped on a ramp rolls back
	 * down it. Until they close the drive brakes to rest (ApplyBrakes), auto-braking
	 * or not; this is above BrakingVelocityThreshold, where that braking stops, so the
	 * robot is caught rather than left creeping. With the brake ramp (BrakeDeceleration),
	 * the drive brakes stiffen once it has come to rest, and the parking brakes close at the
	 * latest three quarters of a second after it, however fast the robot still creeps: down a
	 * slope, the drive brakes alone hold it short of rest.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Braking", meta = (ClampMin = "0.0"))
	float ParkingBrakeSpeed = 6.0f;

	/** Whether the drive wheels' parking brakes are engaged (ParkingBrakeSpeed). */
	UFUNCTION(BlueprintPure, Category = "Drive|Braking")
	bool IsParkingBrakeEngaged() const { return bParkingBrake; }

	// ========== Gravity loads ==========
	//
	// On a slope the two drive wheels hold the robot against gravity's pull
	// along the ground: its part along the robot's way shared between them, its
	// turning moment about them (the centre of mass is seldom over the drive
	// axle) as a difference between them. Where the robot base's backend says
	// what the robot stands on and where its mass is (URammsRobotBaseComponent::
	// GetGroundSupport: MuJoCo), the drive works those two loads out each tick
	// -- from the robot's mass and centre of mass as simulated and the points
	// its wheels bear on, no figure of the robot's set here -- and:
	//  - in velocity control feeds them forward on the two wheel torques, so
	//    that the speed loops do not have to find a slope with their integrals
	//    (over a crest, at the foot of a ramp, turning on a slope across it);
	//  - begins a hold with them (bHoldWhenIdle), rather than letting the robot
	//    sag while the hold's integral finds them;
	//  - keeps the hold's braking within what the drive wheels grip as the
	//    weight moves along the robot (stopping from reverse with the other
	//    wheels behind, it moves off them), and within what leaves the other
	//    wheels on the ground where it moves onto the drive wheels instead
	//    (RammsDrive::GripBrakingDecel).
	// And when a hold lets go the speed loops begin with those loads (not from
	// nothing, and not with what each wheel was held with: RammsDrive::
	// ReleaseLoads says why): without them a robot started across a slope
	// turns downhill while the two loops find the turning moment. A side
	// asked for more than its motor has takes the same off both sides'
	// speeds, so that what the two sides hold against each other stands. Zero
	// on level ground. What the robot stands on need not be one plane: each
	// thing that bears is taken on its own surface (RammsDrive::FDriveGround),
	// so a level step, the foot of a ramp or a twist asks only what it does.
	//
	// And where that backend runs a speed loop at the physics rate
	// (URammsRobotBaseComponent::SetMotorVelocityServo: MuJoCo), the part of
	// each of this drive's loops that answers a wheel's rate runs there: the
	// speed loops of velocity control (with a carried motion's pull), and the
	// torque hold's rate term. Closed once a game tick, with gains sized for a
	// wheel's share of the robot, they were past stable on a wheel that had let
	// go of the ground (stopping from reverse, touching down with the stick
	// held) and threw it from one torque limit to the other.
	//
	// Where the backend cannot say or do these (Chaos; no robot base) none of
	// it runs and the drive is as it was. ramms.Drive.Fixes turns each off for
	// A/B runs.

	/** Whether the drive knows what the robot stands on this tick (see above). */
	UFUNCTION(BlueprintPure, Category = "Drive|Gravity")
	bool IsGroundKnown() const { return bGravityKnown; }

	/** The torque (N*m: X left, Y right) gravity asks of the two drive wheels where the robot stands, as fed
	 *  forward in velocity control; zero on level ground, and where the ground is not known. */
	UFUNCTION(BlueprintPure, Category = "Drive|Gravity")
	FVector2D GetGravityWheelTorques() const { return GravityTorque; }

	/** The ground under the drive wheels as the drive has it (deg: X its rise ahead, Y its fall to the right);
	 *  zero where not known. */
	UFUNCTION(BlueprintPure, Category = "Drive|Gravity")
	FVector2D GetGroundSlopeDeg() const { return GroundSlopeDeg; }

	/** Where the drive has the robot's centre of mass from the middle between the drive wheels' bearing points
	 *  (cm: X ahead along the ground, Y to the right, Z above the ground), and where the rest of the robot bears
	 *  behind them (cm; negative ahead); zero where the ground is not known. */
	UFUNCTION(BlueprintPure, Category = "Drive|Gravity")
	FVector GetCentreOfMassOffsetCm() const;
	UFUNCTION(BlueprintPure, Category = "Drive|Gravity")
	float GetSupportBehindCm() const;

	/** Whether the wheels' speed loops (velocity control) or the hold's rate term ran at the physics rate in the
	 *  robot base's backend this tick, rather than once a tick here. */
	UFUNCTION(BlueprintPure, Category = "Drive|Gravity")
	bool UsesPhysicsRateLoops() const { return bServoLoops; }

	// ========== Slip/Traction ==========

	/** Enable slip/traction modeling */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Traction")
	bool bEnableSlipModeling = false;

	/** Base traction coefficient (multiplied by surface friction) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Traction", meta = (ClampMin = "0.1", ClampMax = "2.0"))
	float TractionCoefficient = 1.0f;

	/** Use physical material friction from ground surface */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Traction")
	bool bUsePhysicalMaterialFriction = true;

	/** Enable load-dependent traction (wheels with more weight get more grip) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Traction")
	bool bEnableLoadDependentTraction = true;

	/** Mass of the vehicle (kg) - used for load calculations */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Traction", meta = (ClampMin = "1.0"))
	float VehicleMass = 100.0f;

	/** Slip ratio where peak traction occurs (typically 0.1-0.15) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Traction", meta = (ClampMin = "0.01", ClampMax = "0.3"))
	float PeakSlipRatio = 0.15f;

	/** Enable lateral slip resistance (reduces torque when sliding sideways) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Traction")
	bool bEnableLateralSlipResistance = true;

	/** Lateral velocity threshold before slip resistance kicks in (cm/s) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Traction", meta = (ClampMin = "0.0"))
	float LateralSlipThreshold = 10.0f;

	// ========== Input ==========

	/** Current drive input (2D joystick style) */
	UPROPERTY(BlueprintReadOnly, Category = "Drive|Input")
	FVector2D DriveInput = FVector2D::ZeroVector;

	/** Input dead zone */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Input", meta = (ClampMin = "0.0", ClampMax = "0.5"))
	float InputDeadZone = 0.05f;

	/**
	 * How long an external drive input (SetExternalDriveInput — access devices,
	 * autonomy) holds priority over the player path. While an external input is
	 * fresher than this window, plain SetDriveInput calls (the pawn's per-tick
	 * joystick write) are ignored — the arbitration a physical assistive
	 * wheelchair performs between its local joystick and alternative inputs.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Input", meta = (ClampMin = "0.05"))
	float ExternalInputHoldSeconds = 0.3f;

	// ========== State ==========

	/** Left wheel state */
	UPROPERTY(BlueprintReadOnly, Category = "Drive|State")
	FRammsWheelState LeftWheelState;

	/** Right wheel state */
	UPROPERTY(BlueprintReadOnly, Category = "Drive|State")
	FRammsWheelState RightWheelState;

	/** Current odometry data */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Drive|State")
	FOdometryData Odometry;

	/** Is braking currently engaged */
	UPROPERTY(BlueprintReadOnly, Category = "Drive|State")
	bool bIsBraking = false;

	/** Velocity threshold for odometry updates (cm/s) - movements below this are ignored to prevent drift */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Odometry", meta = (ClampMin = "0.0"))
	float OdometryVelocityThreshold = 0.5f;

	// ========== Blueprint API ==========

	/**
	 * Set drive input from 2D joystick (the player path — the pawn writes this
	 * every tick from Enhanced Input). Ignored while an external input session
	 * is active (see SetExternalDriveInput).
	 * @param Input - Joystick input (X = turn, Y = forward/back), -1 to 1
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Differential Drive")
	void SetDriveInput(FVector2D Input);

	/**
	 * Set drive input from an external source (access devices via RammsAccess,
	 * scripted control, autonomy). Takes priority over SetDriveInput for
	 * ExternalInputHoldSeconds after each call; when the external stream stops,
	 * the hold expires and the player path resumes automatically.
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Differential Drive")
	void SetExternalDriveInput(FVector2D Input);

	/** True while an external input session holds drive priority. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Differential Drive")
	bool IsExternalDriveActive() const;

	/**
	 * Get current odometry data
	 */
	UFUNCTION(BlueprintPure, Category = "Ramms|Differential Drive")
	FOdometryData GetOdometry() const { return Odometry; }

	/**
	 * Reset odometry to given position and orientation
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Differential Drive")
	void ResetOdometry(FVector Position = FVector::ZeroVector, FRotator Orientation = FRotator::ZeroRotator);

	/**
	 * Get left wheel state
	 */
	UFUNCTION(BlueprintPure, Category = "Ramms|Differential Drive")
	FRammsWheelState GetLeftWheelState() const { return LeftWheelState; }

	/**
	 * Get right wheel state
	 */
	UFUNCTION(BlueprintPure, Category = "Ramms|Differential Drive")
	FRammsWheelState GetRightWheelState() const { return RightWheelState; }

	/**
	 * Set control mode
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Differential Drive")
	void SetControlMode(EDriveControlMode Mode) { ControlMode = Mode; }

	/**
	 * Enable or disable slip modeling
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Differential Drive")
	void SetSlipModelingEnabled(bool bEnabled) { bEnableSlipModeling = bEnabled; }

	// ========== Debug ==========

	/** Enable debug logging */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Debug")
	bool bEnableDebugLogging = false;

	/** Enable on-screen debug display */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive|Debug")
	bool bEnableDebugDisplay = false;

private:
	// Cached skeletal mesh component reference
	UPROPERTY(Transient)
	USkeletalMeshComponent* SkeletalMeshComponent = nullptr;

	/** Sibling robot base component, if this actor has one. When set, wheel
	 *  physics I/O (velocity read, torque command, braking) routes through it
	 *  by motor Id instead of the direct Chaos wheel-bone path. */
	UPROPERTY(Transient)
	URammsRobotBaseComponent* BaseComponent = nullptr;

	/** True when wheel I/O should route through the base component: one is
	 *  present AND it resolved a physics backend. Otherwise the direct Chaos
	 *  wheel-bone path is used (so a misconfigured backend degrades to the
	 *  legacy behaviour rather than a silent no-op). */
	bool UsesBase() const;

	/** Set once the drive-motor separation has been read from the base. */
	bool bTrackWidthMeasured = false;

	/** Wall-clock time of the last SetExternalDriveInput call (-1 = never). */
	double LastExternalInputSeconds = -1.0;

	/** When the drive input, by any path (SetDriveInput, SetExternalDriveInput, the control surface), was last off
	 *  centre: on the robot base's stop clock (-1: never), and the frame. A stop is not left within its quiet time
	 *  of it (IsStopClearBlocked). */
	double LastOffCentreSeconds = -1.0;
	uint64 LastOffCentreFrame = 0;

	/** Shared input application (store + debug log + anti-windup reset) for the
	 *  player and external input paths — keeps both sources consistent. */
	void ApplyDriveInputInternal(FVector2D Input, const TCHAR* SourceLabel);

	// PID state for velocity control
	float LeftIntegralError = 0.0f;
	float LeftPreviousError = 0.0f;
	float RightIntegralError = 0.0f;
	float RightPreviousError = 0.0f;

	// Previous wheel rotations for odometry
	float PreviousLeftRotation = 0.0f;
	float PreviousRightRotation = 0.0f;

	/** Get body instance for a specific bone */
	FBodyInstance* GetBoneBodyInstance(FName BoneName);

	/** Update wheel state from physics (base component by MotorId when present,
	 *  else the Chaos wheel bone). */
	void UpdateWheelState(FName MotorId, FName BoneName, FRammsWheelState& OutState); /** The wheel's Chaos body: through the base's Chaos mesh / ChaosName when a
																					   *  base drives this robot, else the legacy mesh / bone name. */
	FBodyInstance* GetWheelBody(FName MotorId, FName BoneName);

	/** One-time notice that slip modeling has no Chaos contact body on this backend. */
	bool bWarnedNoContactBody = false;

	/** Update controller in torque control mode */
	void UpdateTorqueControl(float DeltaTime);

	/** Update controller in velocity control mode */
	void UpdateVelocityControl(float DeltaTime);

	/** Calculate PID control output */
	float CalculatePID(float Error, float& IntegralError, float& PreviousError, float DeltaTime);

	/** Apply torque to wheel with motor and slip modeling (commanded through the
	 *  base component by MotorId when present, else the Chaos wheel bone). */
	void ApplyWheelTorque(FName MotorId, FName BoneName, float RequestedTorque, const FMotorParameters& MotorParams, FRammsWheelState& WheelState);

	/** Update odometry from wheel movements */
	void UpdateOdometry(float DeltaTime);

	/** Check if braking should be applied */
	bool ShouldApplyBrakes() const;

	/** Apply brake torque to both wheels; DeltaSeconds is the physics clock's step since the
	 *  last tick (0 if it has not advanced), which the brake ramp (BrakeDeceleration) moves on by. */
	void ApplyBrakes(float DeltaSeconds);

	/** Debug log current state */
	void DebugLogState();

	// --- IRammsControlContributor: "drive.forward" / "drive.turn" -------------
	virtual void  DescribeControls(FRammsControlSurface& OutSurface) const override;
	virtual bool  ApplyControl(FName Id, float Value) override;
	virtual bool  ReleaseControl(FName Id) override;
	virtual bool  ReadControl(FName Id, float& OutValue) const override;
	virtual bool  ReadTarget(FName Id, float& OutTarget) const override { return ReadControl(Id, OutTarget); }
	virtual void  GetClaimedMotorIds(TArray<FName>& OutIds) const override;
	virtual int32 GetControlOrder() const override { return 0; }

public:
	// --- IRammsDriveMode ------------------------------------------------------

	/** The stance this mode needs: centre wheels down and carrying load. They
	 *  are the treaded tyres, and they have to overcome the omni wheels'
	 *  friction to steer the base, which they only do with weight on them. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drive")
	FRammsDriveStance PlantedStance;

	virtual FName GetDriveModeId() const override { return FName("differential"); }
	virtual FText GetDriveModeDisplayName() const override
	{
		return NSLOCTEXT("Ramms", "DriveModeDifferential", "Differential");
	}
	virtual bool IsDriveModeActive() const override { return bDriveModeActive; }
	virtual void SetDriveModeActive(bool bActive) override;
	virtual bool GetRequiredStance(FRammsDriveStance& OutStance) const override
	{
		OutStance = PlantedStance;
		return !OutStance.IsEmpty();
	}
	/** Its forward speed and its yaw rate up to MaxTurningSpeed: a
	 *  differential drive cannot move sideways. */
	virtual FRammsDriveMotion GetCarriableMotion(const FRammsDriveMotion& Motion) const override;
	/**
	 * For HoldSeconds while its operator holds the stick where it was when
	 * the mode took over, adds to its control mode's torque a pull towards
	 * the wheel speeds Motion needs (half the motor's stall torque per rad/s
	 * of error), then fades that out over half a second, leaving the
	 * operator's command -- which in torque control is a torque, an
	 * acceleration from the speed the robot has, not a speed. Moving the stick
	 * by more than a tenth of its travel either way ends the hold (into the
	 * fade); letting it go to centre ends the carry at once, the mode braking
	 * as it would. An input not yet heard on the first tick after the switch
	 * is given that tick (no auto-brake on it): its operator may write it on
	 * its own tick.
	 */
	virtual void SeedMotion(const FRammsDriveMotion& Motion, float HoldSeconds) override;
	/** Drives on as it is (it has nothing to take off: no mode it hands over
	 *  to carries less than forward and turning) until the selector hands
	 *  over; bounded by a mode that carries more, there is nothing to keep
	 *  within either. */
	virtual bool BeginHandOver(const IRammsDriveMode& Other) override { return bDriveModeActive; }
	/** While held, drives nothing: no torque (its wheels are still going
	 *  down), only the brakes closed where a torque hold closes them too
	 *  (HasHoldBrakes); they are held once down (bHoldWhenIdle). */
	virtual void HoldForStance(bool bHold) override { bHeldForStance = bHold && bDriveModeActive; }
	/** bHoldWhenIdle, where the backend lets it hold (CanHoldWithTorque). */
	virtual bool HoldsRobotStill() const override;
	/** Stood down at rest with bHoldWhenIdle, its wheels held where they are
	 *  until released (the holding torque, as with no input) -- carrying on
	 *  with what its own hold held the moment it was stood down, rather than
	 *  finding a slope's pull again as the robot sags. */
	virtual void HoldWheelsWhileInactive(bool bHold) override;

	// --- IRammsStopParticipant: the robot's emergency stop and power loss (RammsRobotStop.h) ---
	/** Its holds end and its own brake request goes (the stop's holds the wheels); both inputs are zeroed. While
	 *  the stop is latched its tick measures and drives nothing. */
	virtual void OnRobotStopped(ERammsStopCause Cause) override;
	/** Cold, as at BeginPlay: its first second is the spawn's (brakes closed, no torque), then the hold. */
	virtual void OnRobotPowerRestored() override;
	/** The active mode closes its own brakes at once; its next tick begins the hold on them, the motors taking
	 *  a slope's pull beneath. */
	virtual void OnRobotStopCleared() override;
	/** The input written straight to this component (SetDriveInput: a pawn's tick) is off centre. */
	virtual bool  IsStopClearBlocked(FString& OutWhy) const override;
	virtual int32 GetStopOrder() const override { return 10; }
	/** The hold it begins within SeedValidSeconds starts with each drive
	 *  wheel's share of the slope's pull (RammsDrive::GroundHoldTorque, from
	 *  RobotMassKg if given, else VehicleMass), and eases its braking to rest
	 *  rather than stopping short (no roll-back from the loop after the stop). */
	virtual void SeedGroundSlope(float ForwardGradeDeg, float RobotMassKg) override;
	/** In velocity control, both wheels' speeds are given at the least of the
	 *  live requests' scales, after the stick's own mix and top speed: the
	 *  curve the operator steers is kept, at a slower pace. Never under a
	 *  tenth, and an operator holding the stick is always driven (the scale
	 *  comes after the dead zone, and plays no part in whether the mode
	 *  brakes or holds). Not applied in torque control: there the stick asks
	 *  a push, not a speed, and a push scaled down might no longer hold the
	 *  slope the robot is on. Not active, it takes no request; standing down
	 *  or taking over drops them all. */
	virtual void SetDriveSpeedScale(FName Requester, float Scale01, float HoldSeconds) override;
	virtual bool HoldBack(FName Requester, ERammsDriveWays Ways, float HoldSeconds) override;
	/** Not where nothing would brake it: in torque control, with neither
	 *  bEnableAutoBraking nor bHoldWhenIdle. */
	virtual bool CanHoldBack() const override;
	/** The scale the live requests leave this mode at now (1: none). */
	float GetDriveSpeedScale() const;
	/** The forward speed the stick asks (velocity control: the mean of the
	 *  two sides' speeds as the stick mixes them, before any request to go
	 *  slower); negative in torque control, where it asks no speed. */
	virtual float GetAskedSpeedCmS() const override;

private:
	/** Inactive modes contribute nothing: no controls, no claims, no commands. */
	bool bDriveModeActive = true;
	/** HoldForStance: its wheels are still going down. */
	bool bHeldForStance = false;
	/** The drive wheels' parking brakes are engaged (ParkingBrakeSpeed). */
	bool bParkingBrake = false;
	/** Forward tread speed (cm/s) when the robot was let go to park, signed;
	 *  0 until then. Turning back against it closes the brakes. */
	float ParkFromSpeed = 0.0f;
	/** Engage / release both drive wheels' parking brakes through the base;
	 *  engaged only if both take it. */
	void SetParkingBrake(bool bEngage);

	/** The brake ramp (BrakeDeceleration): braking under way, its target rates (rad/s:
	 *  forward, the wheels' mean, and turning, half their difference, right less left), and how
	 *  long (s) it has braked. bBrakeRampStepped: ApplyBrakes stepped it this tick; a tick
	 *  that does not ends it. */
	bool   bBrakeRamp = false;
	bool   bBrakeRampStepped = false;
	double BrakeRampForward = 0.0;
	double BrakeRampTurn = 0.0;
	double BrakeRampElapsed = 0.0;
	/** How long (s) the ramp's targets have been at rest. */
	double BrakeRampRestSeconds = 0.0;
	/** Down a slope, damping at BrakeTorque holds the wheels short of rest: the 1:8 ramp's pull
	 *  kept the chair creeping at 10-17 cm/s, above ParkingBrakeSpeed, for up to two seconds. Once
	 *  the ramp is at rest the damping rises, to BrakeRestDampingScale times BrakeTorque over
	 *  BrakeRestStiffenSeconds, bringing the creep down to where the parking brakes close; failing
	 *  that, they close BrakeRestCloseSeconds after it came to rest, however fast it creeps
	 *  (closing them at once from a creep jolted the chair 1.6 deg). */
	static constexpr double BrakeRestDampingScale = 5.0;
	static constexpr double BrakeRestStiffenSeconds = 0.25;
	static constexpr double BrakeRestCloseSeconds = 0.75;
	/** Braked down the ramp, how long (s, the physics clock) the treads must have read slow or
	 *  turned back, over at least two readings, before the parking brakes close, and how long and
	 *  over how many readings they have: braked hard, one tick's reading of a wheel can swing
	 *  through rest with the robot still well under way. */
	static constexpr double ParkDebounceSeconds = 0.03;
	double					ParkSlowSeconds = 0.0;
	int32					ParkSlowTicks = 0;
	/** One tick of the brake ramp, begun from the wheels' rates if not under way (each the
	 *  further from rest of the smoothed rate and this tick's): each target brought DeltaSeconds
	 *  nearer rest, and never more than half a rad/s further from rest than those rates. The
	 *  target rate (rad/s) of each wheel out. */
	void StepBrakeRamp(double DeltaSeconds, double& OutLeft, double& OutRight);

	/** The requests to go slower this mode holds (SetDriveSpeedScale). */
	TPimplPtr<RammsDrive::FSpeedScaleRequests> SpeedRequests;

	/** Held back (HoldBack), and what it drives of the operator's input meanwhile, as of this tick. */
	TPimplPtr<RammsDrive::FDriveHold>	DriveHold;
	FVector2D							HeldInput = FVector2D::ZeroVector;
	/** The operator's input as it is driven: DriveInput, or what of it is while the drive is held back. */
	const FVector2D& OperatorInput() const;

	/** A motion handed over by the selector, pulled towards (SeedMotion). */
	TPimplPtr<RammsDrive::FCarry> Carry;
	/** The first tick of a carry: its operator may not have been heard yet. */
	bool bFirstCarryTick = false;
	/** The input the operator held when the carry began (once heard), and
	 *  whether it has been. */
	FVector2D CarryInput = FVector2D::ZeroVector;
	bool	  bCarryInputSet = false;
	/** How far (normalised, either axis) the input may move from CarryInput
	 *  before the hold ends. */
	static constexpr double CarryInputTolerance = 0.1;
	/** The wheel rates (rad/s) the carried motion needs, left and right. */
	FVector2D CarryWheelRates = FVector2D::ZeroVector;
	/** How much of the carried motion's pull this tick applies (1 holding,
	 *  falling to 0 as it fades). */
	float CarryWeight = 0.0f;
	/** How long the pull takes to fade after the hold (s). */
	static constexpr double CarryFadeSeconds = 0.5;
	/** Add the carried motion's pull to the control mode's wheel torques. */
	void AddCarryTorque(float& LeftTorque, float& RightTorque) const;
	/** The clock (simulated where there is one) of the last tick. */
	double LastTickTime = -1.0;
	/** The physics clock, or the world's when there is none. */
	double Now() const;
	/** True while the operator's input is off centre (past InputDeadZone). */
	bool IsOperatorCommanding() const;
	/** Stop holding a carried motion and leave the wheels to the control mode. */
	void EndCarry();

	/** bHoldWhenIdle: each drive wheel held still (left, right), and the
	 *  angle each is at (rad: the backend's reading while it follows the
	 *  wheel's rate, else the rate integrated -- RammsDrive::FWheelAngle). */
	TPimplPtr<RammsDrive::FTorqueHold> HoldLeft;
	TPimplPtr<RammsDrive::FTorqueHold> HoldRight;
	TPimplPtr<RammsDrive::FWheelAngle> LeftAngleSource;
	TPimplPtr<RammsDrive::FWheelAngle> RightAngleSource;
	double							   LeftAngle = 0.0;
	double							   RightAngle = 0.0;
	/** The hold runs only on a robot base whose backend simulates both drive
	 *  wheels' joints (their angles, a torque in N.m): its gains are physical. */
	bool CanHoldWithTorque() const;
	/** Both drive wheels have brakes there too (URammsRobotBaseComponent::HasMotorBrake:
	 *  MuJoCo) and ramms.Drive.HoldBrakes is on: the hold brakes the robot to
	 *  rest with torque and then closes them. A loop closed once a game tick
	 *  holds a slope's pull along the robot; it gives way, by design
	 *  (HoldTurnErrorCm), to a slope across it turning the robot about its
	 *  wheels, which the brakes hold every physics step. */
	bool HasHoldBrakes() const;
	/** One tick of holding still (the hold, or HoldWheelsWhileInactive): the
	 *  torque hold until it has both wheels at rest, then (bBrakes) the
	 *  brakes, the motors beneath them holding BrakedAlongTorque. */
	void HoldStill(double DeltaSeconds, bool bBrakes);
	/** The hold has the robot at rest: its targets stopped, the robot's way
	 *  (the treads' mean, smoothed) slower than HoldBrakeSpeedCmS. */
	bool					IsHoldAtRest() const;
	static constexpr double HoldBrakeSpeedCmS = 2.0;
	/** Braked, the robot's way faster than this (cm/s): the brakes have given
	 *  way, and the torque hold takes it again (HoldStill). */
	static constexpr double HoldBrakeSlipCmS = 4.0;
	/** What the hold held along the robot's way as the brakes closed (N.m,
	 *  each wheel: the two sides' mean, a slope's pull). The motors go on
	 *  holding it under the brakes, so letting go hands it on to the control
	 *  mode as any hold's release does (ReleaseHold). */
	double BrakedAlongTorque = 0.0;
	/** A slope's pull handed over (SeedGroundSlope): each wheel's holding
	 *  torque (N.m), for a hold begun before SeedExpires (the clock). */
	double					SeedTorque = 0.0;
	double					SeedExpires = -1.0;
	static constexpr double SeedValidSeconds = 3.0;
	/** What the hold held the moment the mode was stood down (N.m, left,
	 *  right), for HoldWheelsWhileInactive to carry on with; valid while
	 *  bStoodDownHeld. */
	FVector2D StoodDownIntegral = FVector2D::ZeroVector;
	bool	  bStoodDownHeld = false;
	/** Start the hold on both wheels: braking from Forward (rad/s, each),
	 *  holding InitialLeft / InitialRight (N.m) from the start, the braking
	 *  eased to rest with bEase (RammsDrive::FTorqueHold::bEaseToRest). */
	void BeginHold(double ForwardLeft, double ForwardRight, double InitialLeft, double InitialRight, bool bEase = false);
	/** The simulation was reset (the clock went back): every hold ends. */
	void ResetHoldState();
	/** Each drive wheel's rate (rad/s) smoothed over HoldRateSmoothSeconds: a
	 *  hold begun on a moving robot brakes both wheels from their mean (the
	 *  robot's forward rate) -- one tick's rate reads up to a rad/s off on a
	 *  loaded wheel, and two sides braked each from its own would leave the
	 *  robot to turn as each wheel is brought back to where its own braking
	 *  ended; a turn under way stops at once. A hold begun at rest (stood
	 *  down through a switch) brakes each from its own. */
	double					SmoothLeftRate = 0.0;
	double					SmoothRightRate = 0.0;
	static constexpr double HoldRateSmoothSeconds = 0.15;

	/** The smoothed rates have taken a reading since the first tick or the last reset. */
	bool bSmoothRatesSet = false;
	/** How fast the two smoothed rates' mean changes (rad/s^2): the robot's acceleration along its way, at the wheels. */
	double ForwardAcceleration = 0.0;
	/** The most (cm, of tread travel) the two held wheels' errors may differ
	 *  by: beyond it their targets are moved together (RammsDrive::BoundTurnError),
	 *  so the hold never turns the robot back by more than this, whatever the
	 *  wheels did meanwhile (slipped while braking, dragged by a leg). */
	static constexpr double HoldTurnErrorCm = 0.5;
	/** The holding torque at the moment the operator took over (N.m, left,
	 *  right: the two sides' mean, what held the robot along its way),
	 *  fading out over HoldReleaseSeconds from ReleaseElapsed 0. */
	FVector2D ReleaseTorque = FVector2D::ZeroVector;
	double	  ReleaseElapsed = -1.0;
	/** Stood down, its wheels held (HoldWheelsWhileInactive). */
	bool bHoldInactive = false;
	/** The clock at its first tick: nothing is held for
	 *  RammsDrive::SpawnSettleSeconds after it (the robot being put down). */
	double					FirstTickTime = -1.0;
	static constexpr double HoldReleaseSeconds = 0.5;
	static constexpr double HoldDecelerationCmS2 = 30.0;
	/** One tick of holding still: the torque to each wheel. */
	void StepHold(double DeltaSeconds);
	/** The most torque (N.m) the hold may give a drive wheel: the motor model's, or with a robot base the whole range
	 *  its actuator takes, if more (a slope's pull on a wheel can be more than the stick's torque). */
	double HoldTorqueNm(FName MotorId, const FMotorParameters& Motor) const;
	/** Let go of a hold, its torque fading out into the control mode's. */
	void ReleaseHold();
	/** Add what is left of a released hold's torque. */
	void AddReleaseTorque(float& LeftTorque, float& RightTorque) const;

	/** What the robot stands on this tick, reduced (RammsDrive::FDriveGround), the torque gravity asks of each
	 *  drive wheel there (N.m: left, right), the ground's slope (deg), and whether each drive wheel bears. */
	TPimplPtr<RammsDrive::FDriveGround> DriveGround;
	bool								bGravityKnown = false;
	bool								bSupportKnown = false;
	bool								bLeftBears = true;
	bool								bRightBears = true;
	FVector2D							GravityTorque = FVector2D::ZeroVector;
	FVector2D							GroundSlopeDeg = FVector2D::ZeroVector;
	/** The last reading's torques (N.m: left, right), and how much of them is fed forward (0..1): GravityTorque
	 *  is their product. A reading that drops out stands a moment, then fades out, and one that returns fades
	 *  in (UpdateGround), so bGravityFed (something is fed forward) can stand after bGravityKnown (read this
	 *  tick) has gone. GravityUnknownSeconds: how long there has been no reading. */
	FVector2D GravityModel = FVector2D::ZeroVector;

	/** The most torque (Nm) the two drive wheels may push the robot with between them ahead (X) and back (Y), its other wheels
	 *  staying down (DrivePitchShare); below 0: no bound. As last read, PitchTorqueAge (s) ago. */
	FVector2D PitchTorque = FVector2D(-1.0, -1.0);
	double	  PitchTorqueAge = 0.0;
	/** Reads it, and gives it as half a wheel's: what each side's torque may be on average, ahead (X) and back (Y). */
	FVector2D StepPitchTorque(double DeltaSeconds);
	double	  GravityBlend = 0.0;
	double	  GravityUnknownSeconds = 0.0;
	/** What the fade put on the feed this tick (N.m: left, right; taken off it: negative): handed to the speed
	 *  loops' integrals the other way, so the wheels' torque does not change by the fade. */
	FVector2D GravityFadeDelta = FVector2D::ZeroVector;
	bool	  bGravityFed = false;
	bool	  bGravityEverKnown = false;
	/** Read what the robot stands on (once a tick; DeltaSeconds of the physics' time since the last). */
	void UpdateGround(double DeltaSeconds);
	/** Nothing fed forward and nothing kept: the drive does not have the robot, or the simulation was reset. */
	void ResetGravityFeed();
	/** A hold lets go, or the brakes open, into velocity control: hand what the wheels were held with (Held, N.m:
	 *  left, right; RammsDrive::ReleaseLoads) to the speed loops -- their integrals begin with it on the loops'
	 *  next tick, or, where they have no integral, what is not fed forward anyway fades out (AddReleaseTorque). */
	void HandOnHeldLoads(const FVector2D& Held);
	/** A loop of this drive ran in the backend at the physics rate this tick. */
	bool bServoLoops = false;
	/** The speed loops of velocity control are running in the backend, begun by this drive and not ended since
	 *  (by a hold, the brakes, another mode having the wheels): their integrals are this drive's own. */
	bool bSpeedLoopsLive = false;
	/** What the two speed loops begin with on the next velocity-control tick (N.m: left, right): what each wheel
	 *  was held with when a hold let go or the brakes opened (RammsDrive::ReleaseLoads). Dropped by a tick that
	 *  does not drive. */
	FVector2D PendingSeed = FVector2D::ZeroVector;
	bool	  bPendingSeed = false;
	/** What each wheel is held with now (N.m: left, right), braked or under the torque hold; false where
	 *  nothing holds them. */
	bool HeldLoads(FVector2D& OutHeld) const;
	/** The most (cm/s^2) the hold begun last may brake at for the wheels' grip and for the rest of the robot to
	 *  stay down (RammsDrive::GripBrakingDecel); under 0: no limit. Read once for the hold, where the robot
	 *  stands as it begins (HoldTravelSign: the way it was travelling) or on the first tick after on which the
	 *  ground is known (bHoldGripRead). */
	double HoldGripDecel = -1.0;
	double HoldTravelSign = 0.0;
	bool   bHoldGripRead = false;
	void   ReadHoldGrip();
	/** The read-outs of the last stop (GetLastStopDecelerationCmS2, GetLastStopBound); bHoldGripByPitch: the
	 *  bound read for the hold was the pitching one, not the tyres'. They command nothing. */
	double			LastStopDecel = 0.0;
	ERammsStopBound LastStopBound = ERammsStopBound::None;
	bool			bHoldGripByPitch = false;

public:
private:
	/** The two drive axes as last set through the control surface. */
	FVector2D ControlDriveInput = FVector2D::ZeroVector;
};
