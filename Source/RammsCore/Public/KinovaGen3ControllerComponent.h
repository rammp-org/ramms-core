// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "RammsRobotStop.h"
#include "KinovaGen3ControllerComponent.generated.h"

class USkeletalMesh;
class USkeletalMeshComponent;
struct FConstraintInstance;
class URammsJointPoseAsset;

/**
 * Control mode for arm joints
 */
UENUM(BlueprintType)
enum class EJointControlMode : uint8
{
	PositionControl UMETA(DisplayName = "Position Control"),
	VelocityControl UMETA(DisplayName = "Velocity Control"),
	TorqueControl	UMETA(DisplayName = "Torque Control")
};

/**
 * Control mode for the arm (joint-level vs end-effector level)
 */
UENUM(BlueprintType)
enum class EArmControlMode : uint8
{
	JointControl	   UMETA(DisplayName = "Joint Control (Direct)"),
	EndEffectorControl UMETA(DisplayName = "End Effector Control (IK)")
};

/**
 * Reference frame the IK target is tracked in. Decides what happens when the
 * arm's base moves (arm mounted on a driving vehicle / RAMMP Gen1):
 *  - World: the target is a fixed world pose (a door handle, a shelf). The
 *    arm continuously compensates for base motion to keep reaching it.
 *  - Base: the target rides the arm's mount — it keeps the same pose relative
 *    to the base as the vehicle drives (natural for teleoperation from the
 *    operator's on-robot perspective).
 */
UENUM(BlueprintType)
enum class EEndEffectorTargetFrame : uint8
{
	World UMETA(DisplayName = "World (fixed in space)"),
	Base  UMETA(DisplayName = "Arm Base (rides the moving base)")
};

/**
 * IK solver selection
 */
UENUM(BlueprintType)
enum class EIKSolverType : uint8
{
	DLS	   UMETA(DisplayName = "Damped Least Squares (DLS)"),
	FABRIK UMETA(DisplayName = "FABRIK"),
	CCD	   UMETA(DisplayName = "CCD")
};

/**
 * Which angular axis of the constraint is being controlled
 */
UENUM(BlueprintType)
enum class EConstraintAxis : uint8
{
	Swing1 UMETA(DisplayName = "Swing1 (secondary rotation)"),
	Swing2 UMETA(DisplayName = "Swing2 (tertiary rotation)"),
	Twist  UMETA(DisplayName = "Twist (primary rotation)")
};

/**
 * Configuration for a single revolute joint
 */
USTRUCT(BlueprintType)
struct RAMMSCORE_API FRevoluteJointConfig
{
	GENERATED_BODY()

	/** Bone name for this joint */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint")
	FName BoneName = NAME_None;

	/** Physics constraint name (if different from bone name) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint")
	FName ConstraintName = NAME_None;

	/** Which constraint axis is controlled (auto-detected or manual) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint")
	EConstraintAxis ControlledAxis = EConstraintAxis::Twist;

	/** Invert rotation axis direction for IK (if axis points backwards) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint")
	bool bInvertAxisForIK = false;

	/** Angle offset (degrees) - calibration between constraint zero and reference skeleton pose */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint")
	float AngleOffset = 0.0f;

	/** Computed Frame1 rotation offset (degrees) - automatic offset from constraint Frame1 orientation */
	float ComputedFrameOffset = 0.0f;

	/** True if ConstraintBone1 corresponds to the child bone (not the skeletal parent).
	 *  Affects CRest and AxisLocal derivation. */
	bool bConstraintBonesReversed = false;

	/** Constraint angle sign: +1 if ConstraintBone1=child (UE5 Body1=child convention aligned),
	 *  -1 if ConstraintBone1=parent (inverted from UE5 convention).
	 *  UE5 Chaos computes R_rel = Frame1(child).GetRelativeTransform(Frame2(parent)),
	 *  so θ_raw = +α when Body1 IS the child. */
	float ConstraintAngleSign = 1.0f;

	/** Target angle in degrees */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint")
	float TargetAngle = 0.0f;

	/** Current angle in degrees (read from constraint, runtime) */
	UPROPERTY(BlueprintReadOnly, Category = "Joint")
	float CurrentAngle = 0.0f;

	/** Smoothed angle for speed limiting (interpolates toward TargetAngle) */
	float SmoothedAngle = 0.0f;

	/** Tracks whether SmoothedAngle has been initialized from the current joint angle */
	bool bSmoothedAngleInitialized = false;

	/** Last angle actually sent to the constraint drive (for dead-band filtering) */
	float LastCommandedConstraintAngle = 0.0f;

	/** Maximum angular velocity (degrees/sec) Note: On the Kinova Gen3 7DoF
		large actuators (joints 1-4) have a max speed of ~79.64 deg/s, while the
		smaller actuators (joints 5-7) can reach ~69.91 deg/s. The default value
		is set to 69.91 to match the small joints, but you may want to adjust
		this for the larger joints or for different robot models. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint", meta = (ClampMin = "0.1"))
	float MaxAngularSpeed = 69.91f;

	/** Speed multiplier (0-1) for dynamic speed adjustment */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float SpeedMultiplier = 1.0f;

	/** Maximum torque (N⋅m) Note: on the Kinova Gen3 7DoF, the large joints
		(1-4) have a much higher max torque (~39 N⋅m) compared to the smaller
		joints (5-7) which max out around ~9.0 N⋅m. The default value is set to
		39.0 N⋅m to match the larger joints, but you may want to adjust this for
		the smaller joints or for different robot models.
		*/
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint", meta = (ClampMin = "0.1"))
	float MaxTorque = 39.0f; // Kinova Gen3 typical max torque

	/** Angular position drive strength (spring constant) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint|PD Control", meta = (ClampMin = "0.0"))
	float PositionStrength = 5000000.0f;

	/** Angular position drive damping (velocity-dependent resistance; reduces oscillation/jitter).
	 *  Keep well below PositionStrength to avoid preventing the drive from reaching its target.
	 *  Typical: 5-20% of PositionStrength. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint|PD Control", meta = (ClampMin = "0.0"))
	float PositionDamping = 500000.0f;

	/** Minimum angle limit (degrees) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint|Limits")
	float MinAngleLimit = -180.0f;

	/** Maximum angle limit (degrees) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint|Limits")
	float MaxAngleLimit = 180.0f;

	/** Enable software limits */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Joint|Limits")
	bool bEnableSoftwareLimits = true;
};

/**
 * End-effector state information
 */
USTRUCT(BlueprintType)
struct RAMMSCORE_API FEndEffectorState
{
	GENERATED_BODY()

	/** End-effector position in world space */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "End Effector")
	FVector Position = FVector::ZeroVector;

	/** End-effector rotation in world space */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "End Effector")
	FRotator Rotation = FRotator::ZeroRotator;

	/** Linear velocity (cm/s) */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "End Effector")
	FVector LinearVelocity = FVector::ZeroVector;

	/** Angular velocity (degrees/s) */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "End Effector")
	FVector AngularVelocity = FVector::ZeroVector;
};

/** Fired when all joints have reached their target angles (within tolerance) in JointControl mode */
DECLARE_DYNAMIC_MULTICAST_DELEGATE(FOnJointTargetsReached);

/** Fired when the end effector has reached its target pose (within tolerance) in EndEffectorControl mode */
DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnPoseTargetReached, float, PositionError, float, RotationError);

/** Fired when the end effector reaches the pose of the assigned TargetActor (EndEffectorControl mode with TargetActor set) */
DECLARE_DYNAMIC_MULTICAST_DELEGATE_ThreeParams(FOnTargetActorPoseReached, AActor*, ReachedActor, float, PositionError, float, RotationError);

/**
 * Controller component for Kinova Gen3 robotic arm
 * Manages joint control, applies forces, tracks forward kinematics
 */
UCLASS(ClassGroup = (Ramms), meta = (BlueprintSpawnableComponent))
class RAMMSCORE_API UKinovaGen3ControllerComponent : public UActorComponent, public IRammsStopParticipant
{
	GENERATED_BODY()

public:
	UKinovaGen3ControllerComponent();

#if WITH_EDITOR
	virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
#endif

protected:
	virtual void BeginPlay() override;

public:
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	// ========== Configuration ==========

	/** Name of the skeletal mesh component containing the arm bones (leave empty to auto-find first skeletal mesh) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Configuration")
	FName SkeletalMeshComponentName = FName("ArmSkMesh");

	/** When enabled, automatically populates joints when SkeletalMeshComponentName changes */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Configuration")
	bool bAutoPopulateOnSkeletalMeshChange = true;

	/** Name of the end-effector bone (typically the wrist or tool flange) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Configuration")
	FName EndEffectorBoneName = FName("end_effector");

	/** Arm control mode (joint control vs end effector IK control) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control")
	EArmControlMode ArmControlMode = EArmControlMode::JointControl;

	/** Control mode for all joints */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control")
	EJointControlMode ControlMode = EJointControlMode::PositionControl;

	/** Optional target actor to follow for IK (if set, overrides TargetEndEffectorTransform) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Target")
	AActor* TargetActor = nullptr;

	/** Target end effector transform (world space) - used when ArmControlMode is EndEffectorControl and TargetActor is null.
	 *  With TargetFrame == Base this is DERIVED each tick from TargetEndEffectorBaseFrame and the live base pose. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Target")
	FTransform TargetEndEffectorTransform;

	/** Frame the IK target is tracked in (see EEndEffectorTargetFrame). Switch via
	 *  SetEndEffectorTargetFrame to preserve the current world pose across the change. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Arm|Control|End Effector|Target")
	EEndEffectorTargetFrame TargetFrame = EEndEffectorTargetFrame::World;

	/** Canonical target when TargetFrame == Base: pose relative to the arm's base
	 *  (first joint's parent body — see GetArmBaseTransform). Kept in sync by every
	 *  target setter/nudge; the world-space target is re-derived from it each tick. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Arm|Control|End Effector|Target")
	FTransform TargetEndEffectorBaseFrame;

	/** IK solver technique */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver")
	EIKSolverType IKSolverType = EIKSolverType::DLS;

	/** How close the arm must be to its target to count as on it (cm): the solve's
	 *  success (bLastIKSuccess) and the teleop's stall check. How closely each solve
	 *  converges is IKConvergencePositionTolerance. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|Common", meta = (ClampMin = "0.01"))
	float IKPositionTolerance = 1.0f;

	/** How close the arm must be to its target's orientation to count as on it
	 *  (degrees); see IKPositionTolerance. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|Common", meta = (ClampMin = "0.1"))
	float IKRotationTolerance = 5.0f;

	/**
	 * How closely each DLS / CCD solve converges on its target before it stops
	 * iterating (cm); never looser than IKPositionTolerance. A solve stopped as
	 * soon as it was within IKPositionTolerance left each frame's solution
	 * anywhere in that band -- the band moving with the target, the arm stepping
	 * about in it: with 1 cm the RAMMP Gen1's end effector shook 3.8 mm RMS (11 mm at
	 * worst) while it moved, at 0.05 cm 0.7 mm (3.4 mm), at the same frame time.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|Common", meta = (ClampMin = "0.001"))
	float IKConvergencePositionTolerance = 0.05f;

	/** How closely each DLS / CCD solve converges on its target's orientation
	 *  (degrees); never looser than IKRotationTolerance. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|Common", meta = (ClampMin = "0.01"))
	float IKConvergenceRotationTolerance = 0.5f;

	/** Task-space mask: control which DOFs [X, Y, Z, Roll, Pitch, Yaw] */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|Common")
	TArray<bool> TaskSpaceMask = { true, true, true, true, true, true };

	/** Threshold for detecting target position changes (cm). Smaller = more sensitive. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|Target Change", meta = (ClampMin = "0.0"))
	float IKTargetChangePosThreshold = 0.01f;

	/** Threshold for detecting target rotation changes (degrees). Smaller = more sensitive. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|Target Change", meta = (ClampMin = "0.0"))
	float IKTargetChangeRotThreshold = 0.1f;

	/** Smoothing speed (VInterp/QInterp rate) applied to the IK target before solving. Higher =
	 *  snappier, lower = smoother/more lag. 0 disables target smoothing. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|Smoothing", meta = (ClampMin = "0.0"))
	float TargetSmoothingSpeed = 25.0f;

	/** If the open-loop IK seed diverges from the measured joint angle by more than this many
	 *  degrees (e.g. the arm is physically blocked), that joint's seed is pulled back to reality.
	 *  0 disables the resync guard. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|Smoothing", meta = (ClampMin = "0.0"))
	float IKSeedResyncDivergenceDeg = 15.0f;

	/**
	 * Max speed (deg/s) at which the COMMANDED IK solution may travel, per joint.
	 * Each solve's output is clamped against the previously commanded solution, so
	 * solver reconfigurations (redundant-arm null-space slides, local-minimum hops)
	 * become slow bounded motion instead of near-instant full-arm swings — swinging
	 * the arm's inertia at full drive stiffness kicks large reaction torques into
	 * the vehicle chassis (measured: a 2.5 mm EE nudge commanding a 45° joint-1
	 * sweep spun the stationary RAMMP Gen1 chassis at 575 deg/s). 0 = unlimited.
	 *
	 * The default matches the Gen3's joint speed (FRevoluteJointConfig::MaxAngularSpeed,
	 * 69.91 deg/s). Below it the cap, not the joints, limits how fast the arm can follow a
	 * moving target: at 45 deg/s the Map_ArmTest arm lagged its 25 cm/s circular target by
	 * ~30 cm; at 70 it tracks within ~2 cm, and the RAMMP Gen1 chassis disturbance while the
	 * arm moves is unchanged (~1.8 deg/s RMS).
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver", meta = (ClampMin = "0.0"))
	float MaxIKSolutionSpeedDegPerSecond = 70.0f;

	/** IK iterations per frame (DLS performs multiple iterations internally) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|DLS", meta = (ClampMin = "1", ClampMax = "500", EditCondition = "IKSolverType == EIKSolverType::DLS"))
	int32 MaxIKIterations = 300;

	/** DLS damping factor (0.01-1.0, higher = more stable but slower convergence) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|DLS", meta = (ClampMin = "0.01", ClampMax = "1.0", EditCondition = "IKSolverType == EIKSolverType::DLS"))
	float IKDampingFactor = 0.1f;

	/** Maximum joint velocity step per iteration (radians, prevents large jumps) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|DLS", meta = (ClampMin = "0.01", ClampMax = "1.0", EditCondition = "IKSolverType == EIKSolverType::DLS"))
	float IKStepClip = 0.2f;

	/** Joint weights for DLS (empty = equal weights, higher = prefer not to move this joint) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|DLS", meta = (EditCondition = "IKSolverType == EIKSolverType::DLS"))
	TArray<float> JointWeights;

	/** Enable null-space optimization for redundant manipulators */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|DLS", meta = (EditCondition = "IKSolverType == EIKSolverType::DLS"))
	bool bEnableNullSpaceOptimization = false;

	/** Null-space gain (0-1, strength of bias toward preferred joint configuration) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|DLS", meta = (ClampMin = "0.0", ClampMax = "1.0", EditCondition = "IKSolverType == EIKSolverType::DLS && bEnableNullSpaceOptimization"))
	float NullSpaceGain = 0.1f;

	/** Preferred joint angles for null-space optimization (degrees) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|DLS", meta = (EditCondition = "IKSolverType == EIKSolverType::DLS && bEnableNullSpaceOptimization"))
	TArray<float> NullSpaceBias;

	/** Maximum FABRIK iterations per solve */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|FABRIK", meta = (ClampMin = "1", ClampMax = "500", EditCondition = "IKSolverType == EIKSolverType::FABRIK"))
	int32 FABRIKMaxIterations = 200;

	/** Position convergence tolerance for FABRIK (cm) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|FABRIK", meta = (ClampMin = "0.01", EditCondition = "IKSolverType == EIKSolverType::FABRIK"))
	float FABRIKPositionTolerance = 1.0f;

	/** Angle gain multiplier for per-joint scalar DLS (1.0 = optimal step, >1 more aggressive) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|FABRIK", meta = (ClampMin = "0.1", ClampMax = "5.0", EditCondition = "IKSolverType == EIKSolverType::FABRIK"))
	float FABRIKAngleGain = 1.0f;

	/** Maximum angle step per joint per iteration (degrees) - like DLS StepClip */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|FABRIK", meta = (ClampMin = "0.1", ClampMax = "45.0", EditCondition = "IKSolverType == EIKSolverType::FABRIK"))
	float FABRIKMaxAngleStepDeg = 12.0f;

	/** Maximum "escape" step (deg) to move off joint limits if stuck */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|FABRIK", meta = (ClampMin = "0.0", ClampMax = "20.0", EditCondition = "IKSolverType == EIKSolverType::FABRIK"))
	float FABRIKLimitEscapeDeg = 2.0f;

	/** Orientation refinement iterations after position solve */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|FABRIK", meta = (ClampMin = "0", ClampMax = "50", EditCondition = "IKSolverType == EIKSolverType::FABRIK"))
	int32 FABRIKOrientationIterations = 10;

	/** Orientation refinement gain (scaled relative to position gain) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|FABRIK", meta = (ClampMin = "0.1", ClampMax = "2.0", EditCondition = "IKSolverType == EIKSolverType::FABRIK"))
	float FABRIKOrientationGain = 0.5f;

	/** Maximum CCD iterations per solve */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|CCD", meta = (ClampMin = "1", ClampMax = "500", EditCondition = "IKSolverType == EIKSolverType::CCD"))
	int32 CCDMaxIterations = 100;

	/** CCD position gain (scales the exact hinge-plane angle; 1.0 = full correction) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|CCD", meta = (ClampMin = "0.1", ClampMax = "5.0", EditCondition = "IKSolverType == EIKSolverType::CCD"))
	float CCDPositionGain = 1.0f;

	/** CCD orientation gain (blended with position; 0 = position only) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|CCD", meta = (ClampMin = "0.0", ClampMax = "5.0", EditCondition = "IKSolverType == EIKSolverType::CCD"))
	float CCDOrientationGain = 0.3f;

	/** Maximum CCD angle step per joint per iteration (degrees) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|End Effector|Solver|CCD", meta = (ClampMin = "0.1", ClampMax = "45.0", EditCondition = "IKSolverType == EIKSolverType::CCD"))
	float CCDMaxAngleStepDeg = 12.0f;

	/** Joint configurations (5-7 joints for Kinova Gen3) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Joints")
	TArray<FRevoluteJointConfig> Joints;

	// ========== State ==========

	/** Current end-effector state */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Arm|State")
	FEndEffectorState EndEffectorState;

	/** Last IK solve result (for debugging) */
	float LastIKPositionError = 0.0f;
	float LastIKRotationError = 0.0f;
	int32 LastIKIterations = 0;
	bool  bLastIKSuccess = false;

	/** Monotonically increments every time UpdateInverseKinematics actually runs a solve.
	 *  Lets external tooling (e.g. teleop diagnostics) tell "solver idle / latched satisfied"
	 *  apart from "solver active but arm not tracking". */
	UPROPERTY(BlueprintReadOnly, Category = "Arm|State")
	int32 IKSolveCount = 0;

	/** Actual skeletal mesh error (from previous frame) vs IK solver prediction */
	float LastActualPosError = 0.0f;
	float LastActualRotError = 0.0f;
	bool  bLastIKSolverSuccess = false; // What the IK solver reported (before actual check)

	/** FK model validation (for debugging FK mismatch) */
	float	LastFKvsActualError = 0.0f;
	FVector LastFKEndEffectorPos = FVector::ZeroVector;
	FVector LastActualEndEffectorPos = FVector::ZeroVector;

	/** Cached target transform to detect changes and avoid unnecessary IK solving */
	FTransform	  LastIKTargetTransform = FTransform::Identity;
	/** Full base transform at the last solve — both translation AND rotation of the
	 *  base must trigger re-solves (a vehicle yawing in place sweeps the arm without
	 *  moving the base location). */
	FTransform	  LastSolveBaseTransform = FTransform::Identity;
	bool		  bIKTargetInitialized = false;
	bool		  bIKTargetSatisfied = false;
	EIKSolverType LastIKSolverType = EIKSolverType::DLS;
	bool		  bIKSolverTypeInitialized = false;

	/** Commit a new world-space target in the ACTIVE frame: updates the world target,
	 *  mirrors it into the base frame when TargetFrame == Base, and resets the
	 *  solved/reached latches. Absolute world-pose mutators funnel through here. */
	void CommitWorldTarget(const FTransform& NewWorldTarget);

	/** Commit a new base-frame target directly, refreshing the derived world target.
	 *  Relative nudges in Base mode MUST use this instead of round-tripping through
	 *  world space: re-anchoring last tick's derived world pose against this tick's
	 *  base pose leaks one tick of base motion into the target per nudge — a steady
	 *  drift while driving that walks the target off (and into the chassis). */
	void CommitBaseFrameTarget(const FTransform& NewBaseFrameTarget);

	/** TargetActor observed last tick — swap detection resets the reached latch. */
	TWeakObjectPtr<AActor> LastObservedTargetActor;

	/** Open-loop IK seed: last commanded joint solution, used as the solver seed instead of the
	 *  noisy measured angle to keep physics drive ripple out of the IK feedback loop. */
	TArray<float> IKSeedAngles;
	bool		  bIKSeedInitialized = false;

	/** Solver-facing target, slewed toward TargetEndEffectorTransform for smooth IK tracking.
	 *  With TargetFrame == Base the smoothing runs in the BASE frame (SmoothedIKTargetBase)
	 *  and this world transform is re-derived from the live base pose each tick — base
	 *  motion is tracked rigidly, only operator/target input is smoothed. */
	FTransform SmoothedIKTarget = FTransform::Identity;
	FTransform SmoothedIKTargetBase = FTransform::Identity;
	bool	   bSmoothedIKTargetInitialized = false;

	// ========== Events ==========

	/** Fired once when all joints reach their target angles (JointControl mode).
	 *  Re-fires if targets change and are reached again. */
	UPROPERTY(BlueprintAssignable, Category = "Ramms|Kinova Gen3|Events")
	FOnJointTargetsReached OnJointTargetsReached;

	/** Fired once when the end effector reaches its target pose (EndEffectorControl mode).
	 *  Includes the final position and rotation error. Re-fires if target changes and is reached again. */
	UPROPERTY(BlueprintAssignable, Category = "Ramms|Kinova Gen3|Events")
	FOnPoseTargetReached OnPoseTargetReached;

	/** Fired once when the end effector reaches the assigned TargetActor's pose (EndEffectorControl
	 *  mode, TargetActor set). Same tolerances/latch as OnPoseTargetReached; additionally carries
	 *  the actor. Re-fires when the actor moves beyond tolerance (or is swapped) and is reached again. */
	UPROPERTY(BlueprintAssignable, Category = "Ramms|Kinova Gen3|Events")
	FOnTargetActorPoseReached OnTargetActorPoseReached;

	/** Per-joint angle tolerance (degrees) for the OnJointTargetsReached event */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|Events", meta = (ClampMin = "0.01"))
	float JointTargetReachedTolerance = 1.0f;

	/** Position tolerance (cm) for the OnPoseTargetReached event */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|Events", meta = (ClampMin = "0.01"))
	float PoseTargetPositionTolerance = 1.0f;

	/** Rotation tolerance (degrees) for the OnPoseTargetReached event */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Control|Events", meta = (ClampMin = "0.1"))
	float PoseTargetRotationTolerance = 5.0f;

	/** True while all joints are within tolerance of their targets */
	UPROPERTY(BlueprintReadOnly, Category = "Arm|State")
	bool bJointTargetsReached = false;

	/** True while the end effector is within tolerance of its target pose */
	UPROPERTY(BlueprintReadOnly, Category = "Arm|State")
	bool bPoseTargetReached = false;

	// ========== Blueprint API ==========

	/**
	 * Set target angle for a specific joint by index
	 * @param JointIndex - Index of the joint in the Joints array
	 * @param TargetAngle - Target angle in degrees
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetJointTarget(int32 JointIndex, float TargetAngle);

	/**
	 * Set target angles for all joints.
	 *
	 * Uses TArray<double> instead of TArray<float> to work around a
	 * UE Remote Control API deserialization bug where TArray<float>
	 * values get doubled with a zero prepended on certain components.
	 *
	 * @param TargetAngles - Array of target angles in degrees (must match joint count)
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetAllJointTargets(const TArray<double>& TargetAngles);

	/**
	 * Set joint targets from a pose asset by index
	 * @param PoseAsset - The pose asset containing the target pose
	 * @param PoseIndex - Index of the pose in the asset
	 * @return True if the pose was found and applied
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	bool SetJointTargetsFromPoseIndex(URammsJointPoseAsset* PoseAsset, int32 PoseIndex = 0);

	/**
	 * Set joint targets from a pose asset by name
	 * @param PoseAsset - The pose asset containing the target pose
	 * @param PoseName - Name of the pose to apply
	 * @param bSnapToTargets - If true, snap the joints straight to the pose (bypassing the
	 *        speed-limited drive ramp) and immediately fire OnJointTargetsReached, instead of
	 *        driving toward it over time.
	 * @return True if the pose was found and applied
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	bool SetJointTargetsFromPoseName(URammsJointPoseAsset* PoseAsset, const FString& PoseName, bool bSnapToTargets = false);

	/**
	 * Capture the current joint angles into a pose asset at the given index.
	 * If PoseIndex == -1, appends a new pose. Editor-only (modifies asset on disk).
	 * @return True if successfully captured
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3", meta = (DevelopmentOnly))
	bool CaptureCurrentPose(URammsJointPoseAsset* PoseAsset, const FString& PoseName, int32 PoseIndex = -1);

	/**
	 * Get the current joint angles as an array of floats (works in packaged builds).
	 * @param OutAngles - Populated with current joint angles in degrees
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void GetCurrentJointAngles(TArray<float>& OutAngles) const;

	/**
	 * Set speed multiplier for a specific joint
	 * @param JointIndex - Index of the joint in the Joints array
	 * @param SpeedMultiplier - Speed multiplier (0-1)
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetJointSpeedMultiplier(int32 JointIndex, float SpeedMultiplier);

	/**
	 * Set max angular speed for a specific joint
	 * @param JointIndex - Index of the joint in the Joints array
	 * @param MaxSpeed - Maximum angular speed in degrees/sec
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetJointMaxSpeed(int32 JointIndex, float MaxSpeed);

	/**
	 * Get current joint angle
	 * @param JointIndex - Index of the joint in the Joints array
	 * @return Current angle in degrees
	 */
	UFUNCTION(BlueprintPure, Category = "Ramms|Kinova Gen3")
	float GetJointAngle(int32 JointIndex) const;

	/**
	 * Get all current joint angles
	 * @return Array of current angles in degrees
	 */
	UFUNCTION(BlueprintPure, Category = "Ramms|Kinova Gen3")
	TArray<float> GetAllJointAngles() const;

	/**
	 * Get end-effector state
	 */
	UFUNCTION(BlueprintPure, Category = "Ramms|Kinova Gen3")
	FEndEffectorState GetEndEffectorState() const
	{
		return EndEffectorState;
	}

	/** Get the current end-effector target transform used by IK control (world space).
	 *  For base-frame targets this derives from the LIVE base pose rather than the
	 *  cached tick value, so callers that tick before this component (teleop debug
	 *  draw, follow-camera rigs) don't trail the moving vehicle by a frame. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Kinova Gen3")
	FTransform GetEndEffectorTargetTransform() const
	{
		// Base-frame derivation needs a resolved mesh: GetArmBaseTransform()
		// returns Identity without one, which would return the base-frame pose
		// as if it were world space. Fall back to the cached world target.
		if (TargetFrame == EEndEffectorTargetFrame::Base && TargetActor == nullptr && SkeletalMeshComponent != nullptr)
		{
			return TargetEndEffectorBaseFrame * GetArmBaseTransform();
		}
		return TargetEndEffectorTransform;
	}

	/** Live end-effector pose read straight from the skeletal mesh socket. The cached
	 *  EndEffectorState is one tick stale for components that tick before this one
	 *  (e.g. the teleop component) — use this for lag-free debug/display reads. */
	UFUNCTION(BlueprintPure, Category = "Ramms|Kinova Gen3")
	FTransform GetLiveEndEffectorTransform() const;

	/**
	 * The arm's base transform (world space): the first joint's parent body if it
	 * exists, else that bone's socket, else the skeletal mesh component transform.
	 * This is the frame Base-mode targets and the base-relative setters use, and
	 * matches the frame the IK solver anchors its FK chain to.
	 */
	UFUNCTION(BlueprintPure, Category = "Ramms|Kinova Gen3")
	FTransform GetArmBaseTransform() const;

	/**
	 * Switch the frame the IK target is tracked in. The current world-space target
	 * pose is preserved across the switch (only future base motion behaves
	 * differently). See EEndEffectorTargetFrame for semantics on a moving base.
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetEndEffectorTargetFrame(EEndEffectorTargetFrame NewFrame);

	UFUNCTION(BlueprintPure, Category = "Ramms|Kinova Gen3")
	EEndEffectorTargetFrame GetEndEffectorTargetFrame() const
	{
		return TargetFrame;
	}

	/**
	 * Set target end effector transform (world space) for IK control.
	 * Switches TargetFrame to World: the target is a fixed world pose the arm
	 * keeps reaching for even while the base drives (door handles, shelves).
	 * @param TargetTransform - Desired end effector transform in world space
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetEndEffectorTarget(const FTransform& TargetTransform);

	/**
	 * Set target end effector position (world space) for IK control, preserving current orientation
	 * @param TargetPosition - Desired end effector position in world space
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetEndEffectorTargetPosition(const FVector& TargetPosition);

	/**
	 * Set target end effector rotation (world space) for IK control, preserving current position
	 * @param TargetRotation - Desired end effector rotation in world space
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetEndEffectorTargetRotation(const FRotator& TargetRotation);

	/**
	 * Set target end effector transform relative to the arm base (GetArmBaseTransform).
	 * Switches TargetFrame to Base: the target CONTINUOUSLY TRACKS the base — as the
	 * vehicle drives, the end effector holds this pose relative to the mount.
	 * @param RelativeTransform - Target transform relative to arm base
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetEndEffectorTargetRelativeToBase(const FTransform& RelativeTransform);

	/**
	 * Set target end effector position relative to the arm base (GetArmBaseTransform),
	 * preserving the current base-relative target rotation. Switches TargetFrame to
	 * Base — the target continuously tracks the moving base.
	 * @param RelativePosition - Target position relative to arm base
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetEndEffectorTargetPositionRelativeToBase(const FVector& RelativePosition);

	/**
	 * Set target end effector transform relative to the owner actor
	 * @param RelativeTransform - Target transform relative to owner actor
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetEndEffectorTargetRelativeToActor(const FTransform& RelativeTransform);

	/**
	 * Set target end effector position relative to the owner actor
	 * @param RelativePosition - Target position relative to owner actor
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetEndEffectorTargetPositionRelativeToActor(const FVector& RelativePosition);

	/**
	 * Move end effector by offset from current target position
	 * @param Offset - Offset in world space
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void MoveEndEffectorTargetBy(const FVector& Offset);

	/**
	 * Move end effector by offset in its current orientation frame
	 * @param LocalOffset - Offset in end effector's local space (forward, right, up)
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void MoveEndEffectorTargetByLocal(const FVector& LocalOffset);

	/**
	 * Rotate the end-effector target by a world-space delta rotation
	 * @param DeltaRotation - World-space delta rotation in degrees
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void RotateEndEffectorTargetBy(const FRotator& DeltaRotation);

	/**
	 * Rotate the end-effector target in its local frame
	 * @param LocalDeltaRotation - Local-frame delta rotation in degrees
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void RotateEndEffectorTargetByLocal(const FRotator& LocalDeltaRotation);

	/**
	 * Snap the current IK target to the live end-effector pose.
	 * Useful before starting teleoperation so incremental commands begin from the current arm state.
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SnapEndEffectorTargetToCurrentPose();

	// --- IRammsStopParticipant: the robot's emergency stop and power loss (RammsRobotStop.h) ---
	//
	// On a robot with a robot base. Stopped, the arm stops where it is: every joint's target becomes the angle it
	// reads, the end-effector target is not followed, and joint targets set meanwhile are ignored. Afterwards the
	// end-effector target is taken afresh from the pose the arm is in. (This arm drives its joints' constraints
	// itself: they hold alike under an emergency stop and a power loss; there is no separate brake to model.)
	virtual void OnRobotStopped(ERammsStopCause Cause) override;
	virtual void OnRobotPowerRestored() override;
	virtual void OnRobotStopCleared() override;

private:
	/** The robot is stopped: the joints hold where they were, nothing new is followed. */
	bool bStopHeld = false;

public:
	/**
	 * Apply normalized teleoperation input to the end-effector target.
	 * LinearInput is X/Y/Z in the chosen frame, AngularInput is Pitch/Yaw/Roll.
	 * Inputs are expected in the range [-1, 1].
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void ApplyEndEffectorTeleopInput(
		const FVector&	LinearInput,
		const FRotator& AngularInput,
		float			DeltaTimeSeconds,
		bool			bInputIsLocalFrame = true,
		float			LinearSpeedCmPerSecond = 20.0f,
		float			AngularSpeedDegPerSecond = 45.0f);

	/**
	 * Set control mode for all joints
	 */
	UFUNCTION(BlueprintCallable, Category = "Ramms|Kinova Gen3")
	void SetControlMode(EJointControlMode Mode)
	{
		ControlMode = Mode;
	}

	/**
	 * Auto-populate joints from all physics constraints on the skeletal mesh (clears existing joints)
	 * Use this in the editor to automatically configure the Joints array
	 */
	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Ramms|Kinova Gen3")
	void AutoPopulateJointsFromConstraints();

	/**
	 * Auto-populate joints from all physics constraints on the skeletal mesh
	 * @param bOverwriteExisting - If true, clears existing joints first
	 */
	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Ramms|Kinova Gen3")
	void AutoPopulateJoints(bool bOverwriteExisting = true);

	/** Build joints from a skeletal mesh's PhysicsAsset constraints (editor-safe) */
	bool BuildJointsFromPhysicsAsset(USkeletalMesh* SkeletalMeshAsset, TArray<FRevoluteJointConfig>& OutJoints) const;

	/**
	 * Validate FK accuracy by comparing FK prediction to actual bone positions
	 * Returns maximum error in cm across all joints
	 */
	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Ramms|Kinova Gen3|Debug")
	float ValidateForwardKinematics();

	/**
	 * Auto-calibrate angle offsets to make FK match actual bone positions
	 * Computes what offsets are needed to make FK accurate
	 */
	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Ramms|Kinova Gen3|Debug")
	void AutoCalibrateFK();

	/**
	 * Print detailed FK diagnostic information
	 */
	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Ramms|Kinova Gen3|Debug")
	void PrintFKDiagnostics();

	/**
	 * Validate FABRIK solution against physics asset constraints
	 * Returns maximum constraint violation in degrees
	 */
	UFUNCTION(BlueprintCallable, CallInEditor, Category = "Ramms|Kinova Gen3|Debug")
	float ValidateFABRIKConstraints();

	// ========== Debug ==========

	/** Enable debug logging */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Debug")
	bool bEnableDebugLogging = false;

	/** If true, keep per-joint TargetAngle values set in editor when PIE begins */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Joint Control")
	bool bPreserveJointTargetsOnBeginPlay = true;

	/** If true (and bPreserveJointTargetsOnBeginPlay is true), snap constraints
	 *  directly to their per-joint TargetAngle on BeginPlay so the arm starts
	 *  in the desired configuration without having to drive there over time. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Joint Control")
	bool bSnapToTargetsOnBeginPlay = true;

	/** Enable on-screen debug display */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Debug")
	bool bEnableDebugDisplay = false;

	/** Show joint coordinate frames */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Arm|Debug")
	bool bShowJointFrames = false;

private:
	// Cached skeletal mesh component reference
	UPROPERTY(Transient)
	USkeletalMeshComponent* SkeletalMeshComponent = nullptr;

	// Cached IK data (computed once per frame in UpdateInverseKinematics)
	FTransform		   CachedEndEffectorOffset = FTransform::Identity;
	TArray<FTransform> CachedJointLocalTransforms;
	TArray<FVector>	   CachedJointAxesLocal;

	// FK local transforms are derived from constraint/skeleton rest-pose data
	bool  bFKLocalTransformsCalibrated = false;
	int32 FKCalibrationTickCounter = 0;

	/** Update joint positions using position control */
	void UpdatePositionControl(float DeltaTime);

	/** Update joint using velocity control */
	void UpdateVelocityControl(float DeltaTime);

	/** Update joint using torque control */
	void UpdateTorqueControl(float DeltaTime);

	/** Update using inverse kinematics to reach end effector target */
	void UpdateInverseKinematics(float DeltaTime);

	/** Initialize constraint drives for all joints (one-time setup) */
	void InitializeJointConstraints();

	/** Apply settings to a revolute joint */
	void ApplyJointSettings(FRevoluteJointConfig& Joint, float DeltaTime);

	/** Snap all joints directly to their current TargetAngle (bypass the speed-limited ramp),
	 *  command the constraint drives, wake the bodies, and broadcast OnJointTargetsReached. */
	void SnapJointsToCurrentTargets();

	/** Update end-effector state from forward kinematics */
	void UpdateEndEffectorState();

	/** Calculate forward kinematics for end effector given joint angles */
	FTransform CalculateForwardKinematics(const TArray<float>& JointAngles) const;

	/** Clamp angle to joint limits if enabled */
	float ClampToLimits(const FRevoluteJointConfig& Joint, float Angle) const;

	/** Get the current angle from a constraint for a specific axis */
	float GetConstraintAngle(FConstraintInstance* Constraint, EConstraintAxis Axis) const;

	/** Set the target angle on a constraint for a specific axis */
	void SetConstraintAngle(FConstraintInstance* Constraint, EConstraintAxis Axis, float AngleDegrees) const;

	/** Check if a constraint axis is free or limited (not locked) */
	bool IsAxisFreeOrLimited(FConstraintInstance* Constraint, EConstraintAxis Axis) const;

	/** Get the angular range (in degrees) for a constraint axis */
	float GetConstraintAxisRange(FConstraintInstance* Constraint, EConstraintAxis Axis) const;

	/** Detect if an axis should be inverted for IK based on constraint frame orientation */
	bool ShouldInvertAxisForIK(FConstraintInstance* Constraint, FName BoneName, EConstraintAxis Axis) const;

	/** Debug visualization */
	void DebugDraw();
};
