// Copyright Epic Games, Inc. All Rights Reserved.

#include "KinovaGen3ControllerComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "PhysicsEngine/ConstraintInstance.h"
#include "PhysicsEngine/PhysicsAsset.h"
#include "PhysicsEngine/PhysicsConstraintTemplate.h"
#include "DrawDebugHelpers.h"
#include "RammsIKLibrary.h"
#include "RammsJointPoseAsset.h"
#include "Engine/Engine.h"
#include "Engine/SkeletalMesh.h"
#include "Engine/SkeletalMeshSocket.h"
#include "Engine/BlueprintGeneratedClass.h"
#include "UObject/UnrealType.h"
#include "Engine/SCS_Node.h"
#if WITH_EDITOR
	#include "Engine/SimpleConstructionScript.h"
	#include "Kismet2/BlueprintEditorUtils.h"
	#include "ScopedTransaction.h"
#endif

UKinovaGen3ControllerComponent::UKinovaGen3ControllerComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

#if WITH_EDITOR
void UKinovaGen3ControllerComponent::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
	Super::PostEditChangeProperty(PropertyChangedEvent);

	FName PropertyName = (PropertyChangedEvent.Property != nullptr) ? PropertyChangedEvent.Property->GetFName() : NAME_None;

	// Auto-populate joints when skeletal mesh component name changes
	if (PropertyName == GET_MEMBER_NAME_CHECKED(UKinovaGen3ControllerComponent, SkeletalMeshComponentName))
	{
		if (bAutoPopulateOnSkeletalMeshChange && SkeletalMeshComponentName != NAME_None)
		{
			UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] SkeletalMeshComponentName changed to %s, auto-populating joints..."), *SkeletalMeshComponentName.ToString());
			AutoPopulateJoints(true);
		}
	}
}
#endif

void UKinovaGen3ControllerComponent::BeginPlay()
{
	Super::BeginPlay();

	// Find the skeletal mesh component
	AActor* Owner = GetOwner();
	if (!Owner)
	{
		Owner = GetTypedOuter<AActor>();
	}
	if (Owner)
	{
		if (SkeletalMeshComponentName != NAME_None)
		{
			TArray<USkeletalMeshComponent*> SkeletalMeshes;
			Owner->GetComponents<USkeletalMeshComponent>(SkeletalMeshes);

			for (USkeletalMeshComponent* SkelMesh : SkeletalMeshes)
			{
				if (SkelMesh && SkelMesh->GetFName() == SkeletalMeshComponentName)
				{
					SkeletalMeshComponent = SkelMesh;
					break;
				}
			}
		}
		else
		{
			SkeletalMeshComponent = Owner->FindComponentByClass<USkeletalMeshComponent>();
		}

		if (!SkeletalMeshComponent)
		{
			UE_LOG(LogTemp, Warning, TEXT("KinovaGen3Controller: Failed to find skeletal mesh component on %s"), *Owner->GetName());
		}
		else
		{
			UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Found skeletal mesh component: %s"), *SkeletalMeshComponent->GetName());

			// Initialize current angles from current constraint positions
			for (FRevoluteJointConfig& Joint : Joints)
			{
				if (Joint.BoneName == NAME_None)
					continue;

				FName				 ConstraintToUse = Joint.ConstraintName != NAME_None ? Joint.ConstraintName : Joint.BoneName;
				FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);

				if (Constraint)
				{
					// Auto-detect best axis: pick the one with largest range
					// Only auto-detect if still on default (Twist) or if that axis is locked
					if (Joint.ControlledAxis == EConstraintAxis::Twist && !IsAxisFreeOrLimited(Constraint, EConstraintAxis::Twist))
					{
						// Twist is default but not available, pick axis with largest range
						float TwistRange = GetConstraintAxisRange(Constraint, EConstraintAxis::Twist);
						float Swing1Range = GetConstraintAxisRange(Constraint, EConstraintAxis::Swing1);
						float Swing2Range = GetConstraintAxisRange(Constraint, EConstraintAxis::Swing2);

						if (Swing2Range >= Swing1Range && Swing2Range >= TwistRange && Swing2Range > 0.0f)
						{
							Joint.ControlledAxis = EConstraintAxis::Swing2;
						}
						else if (Swing1Range >= TwistRange && Swing1Range > 0.0f)
						{
							Joint.ControlledAxis = EConstraintAxis::Swing1;
						}
						// Otherwise stays as Twist
					}

					// Auto-detect axis inversion by checking constraint frame orientation
					if (!Joint.bInvertAxisForIK) // Only auto-detect if not manually set
					{
						Joint.bInvertAxisForIK = ShouldInvertAxisForIK(Constraint, Joint.BoneName, Joint.ControlledAxis);
					}

					// Detect constraint bone order: if ConstraintBone1 is the child bone,
					// the constraint frame ordering is "reversed" from skeletal hierarchy.
					// UE5 Chaos convention: Body1/Frame1 = "child", Body2/Frame2 = "parent".
					// R_rel = Frame1_world.GetRelativeTransform(Frame2_world)
					//       = (Body2*F2)^-1 * (Body1*F1)
					// When CB1=child bone, UE5's convention is ALIGNED → θ_raw = +α, sign = +1.
					// When CB1=parent bone, UE5's convention is INVERTED → θ_raw = -α, sign = -1.
					{
						FName ParentBone = SkeletalMeshComponent->GetParentBone(Joint.BoneName);
						bool  bCB1IsChild = (Constraint->ConstraintBone1 == Joint.BoneName || (ParentBone != NAME_None && Constraint->ConstraintBone2 == ParentBone));
						Joint.bConstraintBonesReversed = bCB1IsChild;

						// Angle sign: +1 when UE5 convention is aligned (CB1=child), -1 when inverted
						Joint.ConstraintAngleSign = bCB1IsChild ? 1.0f : -1.0f;
					}

					// Get current angular position
					Joint.CurrentAngle = Joint.ConstraintAngleSign * GetConstraintAngle(Constraint, Joint.ControlledAxis);
					if (!bPreserveJointTargetsOnBeginPlay || ArmControlMode == EArmControlMode::EndEffectorControl)
					{
						Joint.TargetAngle = Joint.CurrentAngle;
					}
					Joint.SmoothedAngle = Joint.CurrentAngle;
					Joint.bSmoothedAngleInitialized = true;

					if (bEnableDebugLogging)
					{
						UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Initialized joint %s on %s axis at %.2f degrees (inverted=%d)"),
							*Joint.BoneName.ToString(),
							Joint.ControlledAxis == EConstraintAxis::Twist ? TEXT("Twist") : Joint.ControlledAxis == EConstraintAxis::Swing1 ? TEXT("Swing1")
																																			 : TEXT("Swing2"),
							Joint.CurrentAngle,
							Joint.bInvertAxisForIK);
					}
				}
				else
				{
					UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Could not find constraint for joint %s"),
						*Joint.BoneName.ToString());
				}
			}

			// Initialize constraint drives (stiffness, damping, max force) and cache joint axes
			// InitializeJointConstraints();

			// Set each joint's drive target to its CURRENT angle so physics doesn't
			// snap to the asset's default drive target on begin play.
			for (FRevoluteJointConfig& Joint : Joints)
			{
				if (Joint.BoneName == NAME_None)
					continue;
				FName				 ConstraintToUse = Joint.ConstraintName != NAME_None ? Joint.ConstraintName : Joint.BoneName;
				FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);
				if (Constraint)
				{
					const float InitConstraintAngle = Joint.ConstraintAngleSign * (Joint.CurrentAngle + Joint.AngleOffset);
					SetConstraintAngle(Constraint, Joint.ControlledAxis, InitConstraintAngle);
					Joint.LastCommandedConstraintAngle = InitConstraintAngle;
				}
			}

			// Initialize null-space bias to zeros if not set
			if (NullSpaceBias.Num() != Joints.Num())
			{
				NullSpaceBias.SetNum(Joints.Num());
				for (int32 i = 0; i < Joints.Num(); i++)
				{
					NullSpaceBias[i] = 0.0f; // Default to zero (no bias)
				}

				if (bEnableDebugLogging)
				{
					UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Initialized null-space bias with %d zeros"), NullSpaceBias.Num());
				}
			}

			UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Initialized with %d joints"), Joints.Num());

			// --- Snap joints to their editor-set TargetAngle immediately ---
			if (bPreserveJointTargetsOnBeginPlay && bSnapToTargetsOnBeginPlay
				&& ArmControlMode == EArmControlMode::JointControl)
			{
				for (FRevoluteJointConfig& Joint : Joints)
				{
					if (Joint.BoneName == NAME_None)
						continue;

					FName				 ConstraintToUse = Joint.ConstraintName != NAME_None ? Joint.ConstraintName : Joint.BoneName;
					FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);
					if (!Constraint)
						continue;

					// Clamp if software limits are enabled
					float SnapAngle = Joint.TargetAngle;
					if (Joint.bEnableSoftwareLimits)
					{
						SnapAngle = ClampToLimits(Joint, SnapAngle);
					}

					// Set smoothed angle so the speed limiter doesn't fight on the first tick
					Joint.SmoothedAngle = SnapAngle;

					// Command the physics constraint directly (apply sign for swapped constraints)
					const float ConstraintAngle = Joint.ConstraintAngleSign * (SnapAngle + Joint.AngleOffset);
					SetConstraintAngle(Constraint, Joint.ControlledAxis, ConstraintAngle);
				}

				UE_LOG(LogTemp, Log, TEXT("[KinovaGen3] Snapped %d joints to editor TargetAngle values"), Joints.Num());
			}
		}
	}
}

void UKinovaGen3ControllerComponent::InitializeJointConstraints()
{
	if (!SkeletalMeshComponent)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot initialize constraints: No skeletal mesh"));
		return;
	}

	int32 InitializedCount = 0;

	for (FRevoluteJointConfig& Joint : Joints)
	{
		if (Joint.BoneName == NAME_None)
			continue;

		FName				 ConstraintToUse = Joint.ConstraintName != NAME_None ? Joint.ConstraintName : Joint.BoneName;
		FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);

		if (!Constraint)
		{
			UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot find constraint for joint %s"), *Joint.BoneName.ToString());
			continue;
		}

		// Configure angular drive - MUST use TwistAndSwing mode for individual axis control
		Constraint->SetAngularDriveMode(EAngularDriveMode::TwistAndSwing);

		// Enable only the specific axis we're controlling.
		// Also enable velocity drive so that PositionDamping acts as proper velocity
		// feedback (damps joint velocity toward 0) rather than fighting the orientation drive.
		if (Joint.ControlledAxis == EConstraintAxis::Twist)
		{
			Constraint->SetOrientationDriveTwistAndSwing(true, false);
			Constraint->SetAngularVelocityDriveTwistAndSwing(true, false);
		}
		else
		{
			Constraint->SetOrientationDriveTwistAndSwing(false, true);
			Constraint->SetAngularVelocityDriveTwistAndSwing(false, true);
		}

		// Set drive parameters (Spring, Damping, MaxForce)
		Constraint->SetAngularDriveParams(Joint.PositionStrength, Joint.PositionDamping, Joint.MaxTorque);

		InitializedCount++;

		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Initialized constraint for joint %s: Axis=%d, Strength=%.0f, Damping=%.0f, MaxTorque=%.1f"),
				*Joint.BoneName.ToString(),
				(int32)Joint.ControlledAxis,
				Joint.PositionStrength,
				Joint.PositionDamping,
				Joint.MaxTorque);
		}
	}

	UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Initialized %d joint constraints"), InitializedCount);

	// ============================================================================
	// Pre-compute and cache joint axes for FK/IK
	// ============================================================================

	// Now compute the axes using the CONSTRAINT Frame1/Frame2 orientation
	// Both axes and local transforms come from constraint frames for consistency
	CachedJointAxesLocal.SetNum(Joints.Num());

	for (int32 i = 0; i < Joints.Num(); i++)
	{
		FName				 ConstraintToUse = Joints[i].ConstraintName != NAME_None ? Joints[i].ConstraintName : Joints[i].BoneName;
		FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);

		if (!Constraint)
		{
			CachedJointAxesLocal[i] = FVector::XAxisVector;
			continue;
		}

		FTransform Frame1 = Constraint->GetRefFrame(EConstraintFrame::Frame1);

		// Axis directly from Frame1 (in parent body's local frame)
		FVector AxisLocal;
		switch (Joints[i].ControlledAxis)
		{
			case EConstraintAxis::Swing1:
				AxisLocal = Frame1.GetUnitAxis(EAxis::Z);
				break;
			case EConstraintAxis::Swing2:
				AxisLocal = Frame1.GetUnitAxis(EAxis::Y);
				break;
			case EConstraintAxis::Twist:
			default:
				AxisLocal = Frame1.GetUnitAxis(EAxis::X);
				break;
		}

		if (Joints[i].bInvertAxisForIK)
		{
			AxisLocal = -AxisLocal;
		}

		CachedJointAxesLocal[i] = AxisLocal;

		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Verbose, TEXT("[Gen3] Cached J%d Axis: (%.3f, %.3f, %.3f)"),
				i, CachedJointAxesLocal[i].X, CachedJointAxesLocal[i].Y, CachedJointAxesLocal[i].Z);
		}
	}

	UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Cached %d joint axes for FK/IK"), CachedJointAxesLocal.Num());
}

void UKinovaGen3ControllerComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (!SkeletalMeshComponent)
	{
		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] TickComponent: No skeletal mesh component"));
		}
		return;
	}

	if (Joints.Num() == 0)
	{
		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] TickComponent: No joints configured"));
		}
		return;
	}

	// Update control based on arm control mode (stopped, no end-effector target is followed: the joints hold
	// the angles they were stopped at)
	if (ArmControlMode == EArmControlMode::EndEffectorControl && !bStopHeld)
	{
		// If solver type changes, force a fresh solve
		if (!bIKSolverTypeInitialized || IKSolverType != LastIKSolverType)
		{
			bIKSolverTypeInitialized = true;
			LastIKSolverType = IKSolverType;
			bIKTargetInitialized = false;
			bIKTargetSatisfied = false;
			bIKSeedInitialized = false;
			bSmoothedIKTargetInitialized = false;
		}

		const FTransform BaseNow = GetArmBaseTransform();

		// Assigning/swapping/clearing the TargetActor is a new command: reset the
		// solved/reached latches so the reached events re-arm for the new goal.
		if (TargetActor != LastObservedTargetActor.Get())
		{
			LastObservedTargetActor = TargetActor;
			bIKTargetSatisfied = false;
			bPoseTargetReached = false;
			bSmoothedIKTargetInitialized = false;
		}

		// Keep target in sync with actor if provided (world semantics — the actor
		// already defines the target's motion, base frame does not apply).
		if (IsValid(TargetActor))
		{
			TargetEndEffectorTransform = TargetActor->GetActorTransform();
		}
		else if (TargetFrame == EEndEffectorTargetFrame::Base)
		{
			// Base-frame target: re-derive the world target from the live base pose
			// every tick so it rides the moving vehicle.
			TargetEndEffectorTransform = TargetEndEffectorBaseFrame * BaseNow;
		}

		// Slew the solver-facing target toward the raw desired target so IK tracks a smooth goal
		// instead of snapping to noisy per-tick input. With a base-frame target the smoothing
		// runs in the BASE frame: base motion is tracked rigidly (no lag while driving), only
		// target/operator input is smoothed.
		const bool bSmoothInBaseFrame = (TargetFrame == EEndEffectorTargetFrame::Base) && !(IsValid(TargetActor));
		if (!bSmoothedIKTargetInitialized)
		{
			SmoothedIKTarget = TargetEndEffectorTransform;
			SmoothedIKTargetBase = TargetEndEffectorBaseFrame;
			bSmoothedIKTargetInitialized = true;
		}
		if (TargetSmoothingSpeed > 0.0f)
		{
			if (bSmoothInBaseFrame)
			{
				const FVector SmLoc = FMath::VInterpTo(SmoothedIKTargetBase.GetLocation(), TargetEndEffectorBaseFrame.GetLocation(), DeltaTime, TargetSmoothingSpeed);
				const FQuat	  SmRot = FMath::QInterpTo(SmoothedIKTargetBase.GetRotation(), TargetEndEffectorBaseFrame.GetRotation(), DeltaTime, TargetSmoothingSpeed);
				SmoothedIKTargetBase = FTransform(SmRot, SmLoc);
				SmoothedIKTarget = SmoothedIKTargetBase * BaseNow;
			}
			else
			{
				const FVector SmLoc = FMath::VInterpTo(SmoothedIKTarget.GetLocation(), TargetEndEffectorTransform.GetLocation(), DeltaTime, TargetSmoothingSpeed);
				const FQuat	  SmRot = FMath::QInterpTo(SmoothedIKTarget.GetRotation(), TargetEndEffectorTransform.GetRotation(), DeltaTime, TargetSmoothingSpeed);
				SmoothedIKTarget = FTransform(SmRot, SmLoc);
			}
		}
		else
		{
			SmoothedIKTarget = TargetEndEffectorTransform;
			SmoothedIKTargetBase = TargetEndEffectorBaseFrame;
		}

		// Only solve IK while we are moving toward a target or the target has changed.
		// Compare in the target's ACTIVE frame: a base-frame target riding a driving
		// vehicle changes its WORLD pose every tick, but that's base motion (handled
		// by bBaseMoved below), not a new command — treating it as a target change
		// would permanently reset the pose-reached latch and spam OnPoseTargetReached.
		const FTransform ActiveFrameTarget = (bSmoothInBaseFrame) ? TargetEndEffectorBaseFrame : TargetEndEffectorTransform;
		bool			 bTargetChanged = false;
		if (!bIKTargetInitialized)
		{
			bTargetChanged = true;
			bIKTargetInitialized = true;
		}
		else
		{
			const float PosDelta = FVector::Dist(ActiveFrameTarget.GetLocation(), LastIKTargetTransform.GetLocation());
			const float RotDelta = FMath::RadiansToDegrees(
				ActiveFrameTarget.GetRotation().AngularDistance(LastIKTargetTransform.GetRotation()));
			bTargetChanged = (PosDelta > IKTargetChangePosThreshold) || (RotDelta > IKTargetChangeRotThreshold);
		}

		if (bTargetChanged)
		{
			bIKTargetSatisfied = false;
			bPoseTargetReached = false;
			LastIKTargetTransform = ActiveFrameTarget;
		}

		// Detect base movement — if the base is moving, always re-solve to avoid
		// "bang-bang" jitter from intermittent solve/skip cycles. Rotation counts:
		// a vehicle yawing in place sweeps the whole arm through the world without
		// moving the base location, and both target frames need fresh solves then
		// (World: the target's pose relative to the arm changed; Base: the world
		// target itself moved).
		const float BaseMoveThreshold = 0.1f;	// cm — avoid re-solving on micro-movements
		const float BaseTurnThresholdDeg = 0.1f; // deg
		const bool	bBaseMoved =
			 FVector::DistSquared(BaseNow.GetLocation(), LastSolveBaseTransform.GetLocation()) > (BaseMoveThreshold * BaseMoveThreshold)
			 || FMath::RadiansToDegrees(BaseNow.GetRotation().AngularDistance(LastSolveBaseTransform.GetRotation())) > BaseTurnThresholdDeg;

		// Keep solving while the smoothed target is still catching up to the raw target.
		const float SmToRawPos = FVector::Dist(SmoothedIKTarget.GetLocation(), TargetEndEffectorTransform.GetLocation());
		const float SmToRawRot = FMath::RadiansToDegrees(SmoothedIKTarget.GetRotation().AngularDistance(TargetEndEffectorTransform.GetRotation()));
		const bool	bSmoothingCatchingUp = (SmToRawPos > IKTargetChangePosThreshold) || (SmToRawRot > IKTargetChangeRotThreshold);

		// Base motion only requires re-solving for WORLD-anchored targets (the arm
		// must chase the fixed world pose from its new base). A base-frame target's
		// joint solution is base-invariant — driving with a riding target commands
		// NO joint changes at all, so skipping those solves both saves work and
		// keeps the drives perfectly quiet while the vehicle moves.
		if (!bIKTargetSatisfied || (bBaseMoved && !bSmoothInBaseFrame) || bSmoothingCatchingUp)
		{
			UpdateInverseKinematics(DeltaTime);
			bIKTargetSatisfied = bLastIKSuccess && !bSmoothingCatchingUp;
			LastSolveBaseTransform = BaseNow;
		}
	}

	// Update joint control based on mode
	switch (ControlMode)
	{
		case EJointControlMode::PositionControl:
			UpdatePositionControl(DeltaTime);
			break;
		case EJointControlMode::VelocityControl:
			UpdateVelocityControl(DeltaTime);
			break;
		case EJointControlMode::TorqueControl:
			UpdateTorqueControl(DeltaTime);
			break;
	}

	// Update end-effector state
	UpdateEndEffectorState();

	// ========== Target-reached event checks ==========
	if (ArmControlMode == EArmControlMode::JointControl)
	{
		// Check if all joints are within tolerance of their targets
		bool bAllReached = true;
		for (const FRevoluteJointConfig& Joint : Joints)
		{
			if (FMath::Abs(FMath::FindDeltaAngleDegrees(Joint.CurrentAngle, Joint.TargetAngle)) > JointTargetReachedTolerance)
			{
				bAllReached = false;
				break;
			}
		}

		if (bAllReached && !bJointTargetsReached)
		{
			bJointTargetsReached = true;
			OnJointTargetsReached.Broadcast();
		}
		else if (!bAllReached)
		{
			bJointTargetsReached = false;
		}
	}
	else if (ArmControlMode == EArmControlMode::EndEffectorControl)
	{
		// Check actual EE vs target pose
		FTransform ActualEE = SkeletalMeshComponent->GetSocketTransform(EndEffectorBoneName, RTS_World);
		float	   PosErr = FVector::Dist(ActualEE.GetLocation(), TargetEndEffectorTransform.GetLocation());
		float	   RotErr = FMath::RadiansToDegrees(
				 ActualEE.GetRotation().AngularDistance(TargetEndEffectorTransform.GetRotation()));

		bool bReached = (PosErr <= PoseTargetPositionTolerance) && (RotErr <= PoseTargetRotationTolerance);

		if (bReached && !bPoseTargetReached)
		{
			bPoseTargetReached = true;
			OnPoseTargetReached.Broadcast(PosErr, RotErr);
			if (IsValid(TargetActor))
			{
				OnTargetActorPoseReached.Broadcast(TargetActor, PosErr, RotErr);
			}
		}
		else if (!bReached)
		{
			bPoseTargetReached = false;
		}
	}

	// Keep the arm's bodies awake while it still needs to move toward its target.
	// Chaos auto-sleeps low-velocity bodies after ~1-2s; once asleep, constraint-drive
	// target changes no longer move them, so the arm freezes short of the goal even
	// though IK keeps solving (active solver, small solver error, large actual error).
	// Waking each tick while off-target lets the drive keep pulling; when the arm is
	// genuinely at its target it's allowed to sleep and hold position normally.
	const bool bArmAtTarget = (ArmControlMode == EArmControlMode::EndEffectorControl)
		? bPoseTargetReached
		: bJointTargetsReached;
	if (!bArmAtTarget)
	{
		SkeletalMeshComponent->WakeAllRigidBodies();
	}

	// Debug visualization
	if (bEnableDebugDisplay || bShowJointFrames)
	{
		DebugDraw();
	}
}

void UKinovaGen3ControllerComponent::UpdatePositionControl(float DeltaTime)
{
	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] UpdatePositionControl: %d joints"), Joints.Num());
	}

	for (FRevoluteJointConfig& Joint : Joints)
	{
		if (Joint.BoneName == NAME_None)
			continue;

		FName				 ConstraintToUse = Joint.ConstraintName != NAME_None ? Joint.ConstraintName : Joint.BoneName;
		FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);

		if (!Constraint)
		{
			if (bEnableDebugLogging)
			{
				UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] UpdatePositionControl: Cannot find constraint %s"), *ConstraintToUse.ToString());
			}
			continue;
		}

		// Read current angle from physics (subtract offsets to get FK angle)
		// Joint.CurrentAngle = GetConstraintAngle(Constraint, Joint.ControlledAxis)
		// 	- Joint.ComputedFrameOffset - Joint.AngleOffset;
		Joint.CurrentAngle = Joint.ConstraintAngleSign * GetConstraintAngle(Constraint, Joint.ControlledAxis)
			- Joint.AngleOffset;

		// Note: In IK mode, TargetAngle is set by IK solver directly
		// We still apply it through ApplyJointSettings which handles clamping

		// Apply to constraint drive
		ApplyJointSettings(Joint, DeltaTime);
	}
}

void UKinovaGen3ControllerComponent::UpdateVelocityControl(float DeltaTime)
{
	// Similar to position control but with velocity-based PD control
	// For now, use position control (can be extended later)
	UpdatePositionControl(DeltaTime);
}

void UKinovaGen3ControllerComponent::UpdateTorqueControl(float DeltaTime)
{
	// Torque control mode - apply torques directly based on error
	for (FRevoluteJointConfig& Joint : Joints)
	{
		if (Joint.BoneName == NAME_None)
			continue;

		FName				 ConstraintToUse = Joint.ConstraintName != NAME_None ? Joint.ConstraintName : Joint.BoneName;
		FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);

		if (!Constraint)
		{
			if (bEnableDebugLogging)
			{
				UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] UpdateTorqueControl: Cannot find constraint %s"), *ConstraintToUse.ToString());
			}
			continue;
		}

		// Get current angle from physics
		Joint.CurrentAngle = Joint.ConstraintAngleSign * GetConstraintAngle(Constraint, Joint.ControlledAxis);

		// Calculate error
		float AngleError = Joint.TargetAngle - Joint.CurrentAngle;
		while (AngleError > 180.0f)
			AngleError -= 360.0f;
		while (AngleError < -180.0f)
			AngleError += 360.0f;

		// Simple P controller for torque
		float Torque = AngleError * 0.1f; // Proportional gain
		Torque = FMath::Clamp(Torque, -Joint.MaxTorque, Joint.MaxTorque);

		// Apply torque (this would need to be done through body instance)
		// For now, fall back to position control
		ApplyJointSettings(Joint, DeltaTime);
	}
}

void UKinovaGen3ControllerComponent::ApplyJointSettings(FRevoluteJointConfig& Joint, float DeltaTime)
{
	if (!SkeletalMeshComponent)
		return;

	FName				 ConstraintToUse = Joint.ConstraintName != NAME_None ? Joint.ConstraintName : Joint.BoneName;
	FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);

	if (!Constraint)
	{
		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot find constraint: %s"), *ConstraintToUse.ToString());
		}
		return;
	}

	// Clamp to limits if enabled
	float TargetForDrive = Joint.TargetAngle;
	if (Joint.bEnableSoftwareLimits)
	{
		TargetForDrive = ClampToLimits(Joint, TargetForDrive);
	}

	// Enforce max speed (deg/sec) by limiting setpoint change per tick.
	// Use current joint angle as the start to smoothly lerp toward the target.
	if (!Joint.bSmoothedAngleInitialized)
	{
		Joint.SmoothedAngle = Joint.CurrentAngle;
		Joint.bSmoothedAngleInitialized = true;
	}

	const float MaxDeltaDeg = Joint.MaxAngularSpeed * Joint.SpeedMultiplier * DeltaTime;
	if (MaxDeltaDeg > 0.0f)
	{
		const float DeltaDeg = FMath::FindDeltaAngleDegrees(Joint.SmoothedAngle, TargetForDrive);
		const float ClampedDelta = FMath::Clamp(DeltaDeg, -MaxDeltaDeg, MaxDeltaDeg);
		Joint.SmoothedAngle = Joint.SmoothedAngle + ClampedDelta;
	}
	else
	{
		Joint.SmoothedAngle = TargetForDrive;
	}

	if (Joint.bEnableSoftwareLimits)
	{
		Joint.SmoothedAngle = ClampToLimits(Joint, Joint.SmoothedAngle);
	}

	TargetForDrive = Joint.SmoothedAngle;

	// Add offsets when commanding (FK angle -> constraint angle), apply sign for swapped constraints
	const float ConstraintAngle = Joint.ConstraintAngleSign * (TargetForDrive + Joint.AngleOffset);

	// Dead-band: only update the constraint drive if the commanded angle actually changed.
	// This avoids micro-corrections that cascade into end-effector jitter with parent-dominates.
	const float DriveDeadBand = 0.01f; // degrees
	if (FMath::Abs(ConstraintAngle - Joint.LastCommandedConstraintAngle) > DriveDeadBand)
	{
		SetConstraintAngle(Constraint, Joint.ControlledAxis, ConstraintAngle);
		Joint.LastCommandedConstraintAngle = ConstraintAngle;
	}

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Joint %s: Current=%.2f Target=%.2f"),
			*Joint.BoneName.ToString(),
			Joint.CurrentAngle,
			TargetForDrive);
	}
}

void UKinovaGen3ControllerComponent::UpdateEndEffectorState()
{
	if (!SkeletalMeshComponent)
	{
		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] UpdateEndEffectorState: No skeletal mesh"));
		}
		return;
	}

	if (EndEffectorBoneName == NAME_None)
	{
		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] UpdateEndEffectorState: EndEffectorBoneName is None"));
		}
		return;
	}

	// Check if it's a valid bone or socket
	bool bIsBone = SkeletalMeshComponent->GetBoneIndex(EndEffectorBoneName) != INDEX_NONE;
	bool bIsSocket = SkeletalMeshComponent->DoesSocketExist(EndEffectorBoneName);

	if (!bIsBone && !bIsSocket)
	{
		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] UpdateEndEffectorState: '%s' is neither a bone nor a socket"), *EndEffectorBoneName.ToString());
		}
		return;
	}

	// Get transform in world space (works for both bones and sockets)
	FTransform EndEffectorTransform = SkeletalMeshComponent->GetSocketTransform(EndEffectorBoneName, RTS_World);

	// Update position and rotation
	FVector PreviousPosition = EndEffectorState.Position;
	EndEffectorState.Position = EndEffectorTransform.GetLocation();
	EndEffectorState.Rotation = EndEffectorTransform.Rotator();

	// Estimate velocities (simple finite difference)
	float DeltaTime = GetWorld()->GetDeltaSeconds();
	if (DeltaTime > SMALL_NUMBER)
	{
		EndEffectorState.LinearVelocity = (EndEffectorState.Position - PreviousPosition) / DeltaTime;

		// Angular velocity would require storing previous rotation
		// For now, leave it as zero (can be improved)
	}
}

float UKinovaGen3ControllerComponent::ClampToLimits(const FRevoluteJointConfig& Joint, float Angle) const
{
	// Check if this is a free joint (unlimited rotation): range >= 359 degrees
	const float Range = Joint.MaxAngleLimit - Joint.MinAngleLimit;
	if (Range >= 359.0f)
	{
		// Free joint: wrap angle to [-180, 180] instead of clamping
		return FMath::UnwindDegrees(Angle);
	}

	// Constrained joint: clamp to limits
	return FMath::Clamp(Angle, Joint.MinAngleLimit, Joint.MaxAngleLimit);
}

float UKinovaGen3ControllerComponent::GetConstraintAngle(FConstraintInstance* Constraint, EConstraintAxis Axis) const
{
	if (!Constraint)
		return 0.0f;

	// Get the current angle from the constraint's physics state
	switch (Axis)
	{
		case EConstraintAxis::Twist:
			return FMath::RadiansToDegrees(Constraint->GetCurrentTwist());
		case EConstraintAxis::Swing1:
			return FMath::RadiansToDegrees(Constraint->GetCurrentSwing1());
		case EConstraintAxis::Swing2:
			return FMath::RadiansToDegrees(Constraint->GetCurrentSwing2());
		default:
			return 0.0f;
	}
}

void UKinovaGen3ControllerComponent::SetConstraintAngle(FConstraintInstance* Constraint, EConstraintAxis Axis, float AngleDegrees) const
{
	if (!Constraint)
		return;

	// Ensure angular drives are enabled and configured for this axis
	// (Safety check - drives should be configured in InitializeJointConstraints, but we ensure it here)
	Constraint->SetAngularDriveMode(EAngularDriveMode::TwistAndSwing);

	if (Axis == EConstraintAxis::Twist)
	{
		Constraint->SetOrientationDriveTwistAndSwing(true, false);
		Constraint->SetAngularVelocityDriveTwistAndSwing(true, false);
	}
	else // Swing1 or Swing2
	{
		Constraint->SetOrientationDriveTwistAndSwing(false, true);
		Constraint->SetAngularVelocityDriveTwistAndSwing(false, true);
	}

	// SetAngularOrientationTarget expects a quaternion representing the target orientation
	// of the child body (Frame2) relative to the parent body (Frame1), in Frame1's coordinate system.
	// Since our angle is already in Frame1's axes (Twist=X, Swing1=Z, Swing2=Y), we just create
	// a rotation quaternion around the appropriate axis.

	float AngleRadians = FMath::DegreesToRadians(AngleDegrees);
	FQuat TargetQuat = FQuat::Identity;

	switch (Axis)
	{
		case EConstraintAxis::Swing1:
			TargetQuat = FQuat(FVector(0, 0, 1), AngleRadians); // Z-axis
			break;
		case EConstraintAxis::Swing2:
			TargetQuat = FQuat(FVector(0, 1, 0), AngleRadians); // Y-axis
			break;
		case EConstraintAxis::Twist:
			TargetQuat = FQuat(FVector(1, 0, 0), AngleRadians); // X-axis
			break;
	}

	Constraint->SetAngularOrientationTarget(TargetQuat);
	Constraint->SetAngularVelocityTarget(FVector::ZeroVector);
}

bool UKinovaGen3ControllerComponent::IsAxisFreeOrLimited(FConstraintInstance* Constraint, EConstraintAxis Axis) const
{
	if (!Constraint)
		return false;

	EAngularConstraintMotion Motion;

	switch (Axis)
	{
		case EConstraintAxis::Twist:
			Motion = Constraint->GetAngularTwistMotion();
			break;
		case EConstraintAxis::Swing1:
			Motion = Constraint->GetAngularSwing1Motion();
			break;
		case EConstraintAxis::Swing2:
			Motion = Constraint->GetAngularSwing2Motion();
			break;
		default:
			return false;
	}

	return Motion == EAngularConstraintMotion::ACM_Free || Motion == EAngularConstraintMotion::ACM_Limited;
}

float UKinovaGen3ControllerComponent::GetConstraintAxisRange(FConstraintInstance* Constraint, EConstraintAxis Axis) const
{
	if (!Constraint)
		return 0.0f;

	EAngularConstraintMotion Motion;
	float					 Limit1 = 0.0f;
	float					 Limit2 = 0.0f;

	switch (Axis)
	{
		case EConstraintAxis::Twist:
			Motion = Constraint->GetAngularTwistMotion();
			Limit1 = Constraint->GetAngularTwistLimit();
			Limit2 = Limit1; // Twist is symmetric
			break;
		case EConstraintAxis::Swing1:
			Motion = Constraint->GetAngularSwing1Motion();
			Limit1 = Constraint->GetAngularSwing1Limit();
			Limit2 = Limit1; // Swing is symmetric
			break;
		case EConstraintAxis::Swing2:
			Motion = Constraint->GetAngularSwing2Motion();
			Limit1 = Constraint->GetAngularSwing2Limit();
			Limit2 = Limit1; // Swing is symmetric
			break;
		default:
			return 0.0f;
	}

	if (Motion == EAngularConstraintMotion::ACM_Locked)
		return 0.0f;

	if (Motion == EAngularConstraintMotion::ACM_Free)
		return 360.0f; // Full rotation

	// ACM_Limited - return the range
	return Limit1 + Limit2;
}

bool UKinovaGen3ControllerComponent::ShouldInvertAxisForIK(FConstraintInstance* Constraint, FName BoneName, EConstraintAxis Axis) const
{
	if (!Constraint || !SkeletalMeshComponent)
		return false;

	// Get constraint frames
	FTransform ConstraintFrame1 = Constraint->GetRefFrame(EConstraintFrame::Frame1);

	// Get parent body to transform constraint frame to world space
	FBodyInstance* ParentBody = nullptr;
	int32		   BoneIndex = SkeletalMeshComponent->GetBoneIndex(BoneName);
	if (BoneIndex != INDEX_NONE)
	{
		FName ParentBoneName = SkeletalMeshComponent->GetParentBone(BoneName);
		if (ParentBoneName != NAME_None)
		{
			ParentBody = SkeletalMeshComponent->GetBodyInstance(ParentBoneName);
		}
	}

	if (!ParentBody)
		return false; // Can't determine without parent body

	// Transform constraint frame to world space
	FTransform ParentWorldTransform = ParentBody->GetUnrealWorldTransform();
	FTransform ConstraintWorldFrame = ConstraintFrame1 * ParentWorldTransform;

	// Get bone transform for comparison
	FTransform BoneTransform = SkeletalMeshComponent->GetSocketTransform(BoneName, RTS_World);

	// Get the axis direction in world space
	FVector AxisDirection;
	switch (Axis)
	{
		case EConstraintAxis::Twist:
			AxisDirection = ConstraintWorldFrame.GetUnitAxis(EAxis::X);
			break;
		case EConstraintAxis::Swing1:
			AxisDirection = ConstraintWorldFrame.GetUnitAxis(EAxis::Z);
			break;
		case EConstraintAxis::Swing2:
			AxisDirection = ConstraintWorldFrame.GetUnitAxis(EAxis::Y);
			break;
		default:
			return false;
	}

	// Get the "forward" direction of the bone (positive X by convention)
	FVector BoneForward = BoneTransform.GetUnitAxis(EAxis::X);

	// If the axis is pointing more backwards than forwards relative to bone direction,
	// we should invert it for IK
	float DotProduct = FVector::DotProduct(AxisDirection, BoneForward);

	// Invert if axis points significantly backwards (dot product < -0.5 means > 120 degrees)
	return DotProduct < -0.3f;
}

void UKinovaGen3ControllerComponent::AutoPopulateJoints(bool bOverwriteExisting)
{
	UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] AutoPopulateJoints: Template=%d Outer=%s Owner=%s"),
		IsTemplate() ? 1 : 0, *GetNameSafe(GetOuter()), *GetNameSafe(GetOwner()));

	USkeletalMeshComponent* TempSkeletalMesh = SkeletalMeshComponent;

	// If not already set, try to find it
	if (!TempSkeletalMesh)
	{
		AActor* Owner = GetOwner();
		if (Owner)
		{
			// print the name of the owner actor for debugging
			UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] AutoPopulateJoints: Owner actor is %s"), *Owner->GetName());

			if (SkeletalMeshComponentName != NAME_None)
			{
				TArray<USkeletalMeshComponent*> SkeletalMeshes;
				Owner->GetComponents<USkeletalMeshComponent>(SkeletalMeshes);

				for (USkeletalMeshComponent* SkelMesh : SkeletalMeshes)
				{
					if (SkelMesh && SkelMesh->GetFName() == SkeletalMeshComponentName)
					{
						TempSkeletalMesh = SkelMesh;
						break;
					}
				}
			}
			else
			{
				TempSkeletalMesh = Owner->FindComponentByClass<USkeletalMeshComponent>();
			}
		}
		else
		{
			// Try SCS node template directly
			if (USCS_Node* OwningNode = GetTypedOuter<USCS_Node>())
			{
				USkeletalMeshComponent* TemplateSkel = Cast<USkeletalMeshComponent>(OwningNode->ComponentTemplate);
				if (TemplateSkel && (SkeletalMeshComponentName == NAME_None || TemplateSkel->GetFName() == SkeletalMeshComponentName))
				{
					TempSkeletalMesh = TemplateSkel;
				}
			}

			// Blueprint editor/template path: find component on the CDO
			UObject*				  OuterObj = GetOuter();
			UBlueprintGeneratedClass* BPGC = Cast<UBlueprintGeneratedClass>(OuterObj);
			AActor*					  CDOActor = BPGC ? Cast<AActor>(BPGC->GetDefaultObject()) : nullptr;

			if (!CDOActor && OuterObj)
			{
				UClass*	 OuterClass = OuterObj->GetClass();
				UObject* CDOObj = OuterClass ? OuterClass->GetDefaultObject() : nullptr;
				CDOActor = Cast<AActor>(CDOObj);
			}

			if (CDOActor)
			{
				if (bEnableDebugLogging)
				{
					TArray<UActorComponent*> CDOComponents;
					CDOActor->GetComponents(CDOComponents);
					UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] CDO component dump (%d components):"), CDOComponents.Num());
					for (UActorComponent* Comp : CDOComponents)
					{
						USkeletalMeshComponent* SkelComp = Cast<USkeletalMeshComponent>(Comp);
						UE_LOG(LogTemp, Verbose, TEXT("  - %s (%s)"), *GetNameSafe(Comp), SkelComp ? TEXT("SkeletalMeshComponent") : TEXT("Other"));
					}
				}

				if (SkeletalMeshComponentName != NAME_None)
				{
					TArray<USkeletalMeshComponent*> SkeletalMeshes;
					CDOActor->GetComponents<USkeletalMeshComponent>(SkeletalMeshes);

					for (USkeletalMeshComponent* SkelMesh : SkeletalMeshes)
					{
						if (SkelMesh && SkelMesh->GetFName() == SkeletalMeshComponentName)
						{
							TempSkeletalMesh = SkelMesh;
							break;
						}
					}
				}
				else
				{
					TempSkeletalMesh = CDOActor->FindComponentByClass<USkeletalMeshComponent>();
				}
			}

			// If still not found, scan SCS nodes on the blueprint class directly
			if (!TempSkeletalMesh && BPGC && BPGC->SimpleConstructionScript)
			{
				const TArray<USCS_Node*> SCSNodes = BPGC->SimpleConstructionScript->GetAllNodes();
				if (bEnableDebugLogging)
				{
					UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] SCS node dump (%d nodes):"), SCSNodes.Num());
				}
				for (USCS_Node* Node : SCSNodes)
				{
					if (!Node)
					{
						continue;
					}
					UActorComponent*		TemplateComp = Node->ComponentTemplate;
					USkeletalMeshComponent* SkelTemplate = Cast<USkeletalMeshComponent>(TemplateComp);
					if (bEnableDebugLogging)
					{
						UE_LOG(LogTemp, Verbose, TEXT("  - %s (%s)"),
							*GetNameSafe(TemplateComp),
							SkelTemplate ? TEXT("SkeletalMeshComponent") : TEXT("Other"));
					}

					if (!SkelTemplate)
					{
						continue;
					}

					const FName	  TemplateName = SkelTemplate->GetFName();
					const FName	  VariableName = Node->GetVariableName();
					const FString TemplateNameStr = TemplateName.ToString();
					const FString TargetNameStr = SkeletalMeshComponentName.ToString();
					const FString TemplateBase = TemplateNameStr.Replace(TEXT("_GEN_VARIABLE"), TEXT(""));

					const bool bNameMatch =
						SkeletalMeshComponentName == NAME_None || TemplateName == SkeletalMeshComponentName || VariableName == SkeletalMeshComponentName || TemplateBase == TargetNameStr;

					if (bNameMatch)
					{
						TempSkeletalMesh = SkelTemplate;
						break;
					}
				}
			}
		}
	}

	if (!TempSkeletalMesh)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot auto-populate joints: No skeletal mesh component (Owner=%s Outer=%s OuterClass=%s)"),
			*GetNameSafe(GetOwner()),
			*GetNameSafe(GetOuter()),
			*GetNameSafe(GetOuter() ? GetOuter()->GetClass() : nullptr));
		return;
	}

	UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] AutoPopulateJoints called on %s"), *TempSkeletalMesh->GetName());
	UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] SkeletalMesh: %s"), TempSkeletalMesh->GetSkeletalMeshAsset() ? *TempSkeletalMesh->GetSkeletalMeshAsset()->GetName() : TEXT("None"));
	UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Physics enabled: %d"), TempSkeletalMesh->IsSimulatingPhysics());

	if (bOverwriteExisting)
	{
		Joints.Empty();
	}

	TArray<FRevoluteJointConfig> NewJoints;
	if (!bOverwriteExisting)
	{
		NewJoints = Joints;
	}

	// Get all physics constraints from the skeletal mesh (runtime) or physics asset (editor/CDO)
	TArray<FConstraintInstanceAccessor> ConstraintAccessors;
	TempSkeletalMesh->GetConstraints(false, ConstraintAccessors);

	UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Found %d constraint accessors on skeletal mesh"), ConstraintAccessors.Num());

	auto AddJointFromConstraint = [&](FConstraintInstance* Constraint) {
		if (!Constraint)
		{
			return;
		}

		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Checking constraint: %s"), *Constraint->JointName.ToString());

		// Check if any axis is free or limited (indicating a revolute joint)
		bool bHasFreeAxis = IsAxisFreeOrLimited(Constraint, EConstraintAxis::Twist) || IsAxisFreeOrLimited(Constraint, EConstraintAxis::Swing1) || IsAxisFreeOrLimited(Constraint, EConstraintAxis::Swing2);

		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3]   Has free axis: %d (Twist:%d Swing1:%d Swing2:%d)"),
			bHasFreeAxis,
			IsAxisFreeOrLimited(Constraint, EConstraintAxis::Twist),
			IsAxisFreeOrLimited(Constraint, EConstraintAxis::Swing1),
			IsAxisFreeOrLimited(Constraint, EConstraintAxis::Swing2));

		if (!bHasFreeAxis)
		{
			return;
		}

		// Create a joint config for this constraint
		FRevoluteJointConfig NewJoint;

		// Get joint name from the constraint
		NewJoint.ConstraintName = Constraint->JointName;
		NewJoint.BoneName = Constraint->JointName;

		// Auto-detect which axis is controlled
		if (IsAxisFreeOrLimited(Constraint, EConstraintAxis::Twist))
		{
			NewJoint.ControlledAxis = EConstraintAxis::Twist;
		}
		else
		{
			// For swing axes, pick the one with larger motion range
			bool bSwing1Free = IsAxisFreeOrLimited(Constraint, EConstraintAxis::Swing1);
			bool bSwing2Free = IsAxisFreeOrLimited(Constraint, EConstraintAxis::Swing2);

			if (bSwing1Free && bSwing2Free)
			{
				// Both are free/limited - pick the one with larger range
				float Swing1Limit = Constraint->GetAngularSwing1Limit();
				float Swing2Limit = Constraint->GetAngularSwing2Limit();

				if (Swing2Limit > Swing1Limit)
				{
					NewJoint.ControlledAxis = EConstraintAxis::Swing2;
				}
				else
				{
					NewJoint.ControlledAxis = EConstraintAxis::Swing1;
				}
			}
			else if (bSwing1Free)
			{
				NewJoint.ControlledAxis = EConstraintAxis::Swing1;
			}
			else if (bSwing2Free)
			{
				NewJoint.ControlledAxis = EConstraintAxis::Swing2;
			}
		}

		// Read limits from constraint if they exist
		switch (NewJoint.ControlledAxis)
		{
			case EConstraintAxis::Twist:
				if (Constraint->GetAngularTwistMotion() == EAngularConstraintMotion::ACM_Limited)
				{
					NewJoint.MinAngleLimit = -Constraint->GetAngularTwistLimit();
					NewJoint.MaxAngleLimit = Constraint->GetAngularTwistLimit();
				}
				else if (Constraint->GetAngularTwistMotion() == EAngularConstraintMotion::ACM_Free)
				{
					// Free rotation - set very large limits for IK
					NewJoint.MinAngleLimit = -180.0f;
					NewJoint.MaxAngleLimit = 180.0f;
				}
				break;
			case EConstraintAxis::Swing1:
				if (Constraint->GetAngularSwing1Motion() == EAngularConstraintMotion::ACM_Limited)
				{
					NewJoint.MinAngleLimit = -Constraint->GetAngularSwing1Limit();
					NewJoint.MaxAngleLimit = Constraint->GetAngularSwing1Limit();
				}
				else if (Constraint->GetAngularSwing1Motion() == EAngularConstraintMotion::ACM_Free)
				{
					NewJoint.MinAngleLimit = -180.0f;
					NewJoint.MaxAngleLimit = 180.0f;
				}
				break;
			case EConstraintAxis::Swing2:
				if (Constraint->GetAngularSwing2Motion() == EAngularConstraintMotion::ACM_Limited)
				{
					NewJoint.MinAngleLimit = -Constraint->GetAngularSwing2Limit();
					NewJoint.MaxAngleLimit = Constraint->GetAngularSwing2Limit();
				}
				else if (Constraint->GetAngularSwing2Motion() == EAngularConstraintMotion::ACM_Free)
				{
					NewJoint.MinAngleLimit = -180.0f;
					NewJoint.MaxAngleLimit = 180.0f;
				}
				break;
		}

		// Detect constraint bone order for auto-detected joints
		// UE5 Chaos: Body1/Frame1 = "child", Body2/Frame2 = "parent".
		// When CB1=child bone, UE5 convention is aligned → sign = +1.
		{
			FName		   ParentBone = NAME_None;
			USkeletalMesh* SkelMeshAsset = TempSkeletalMesh ? TempSkeletalMesh->GetSkeletalMeshAsset() : nullptr;
			if (SkelMeshAsset)
			{
				const FReferenceSkeleton& RefSkel = SkelMeshAsset->GetRefSkeleton();
				int32					  BoneIdx = RefSkel.FindBoneIndex(NewJoint.BoneName);
				if (BoneIdx != INDEX_NONE)
				{
					int32 ParentIdx = RefSkel.GetParentIndex(BoneIdx);
					if (ParentIdx != INDEX_NONE)
					{
						ParentBone = RefSkel.GetBoneName(ParentIdx);
					}
				}
			}
			bool bCB1IsChild = (Constraint->ConstraintBone1 == NewJoint.BoneName || (ParentBone != NAME_None && Constraint->ConstraintBone2 == ParentBone));
			NewJoint.bConstraintBonesReversed = bCB1IsChild;
			NewJoint.ConstraintAngleSign = bCB1IsChild ? 1.0f : -1.0f;
		}

		// Initialize current angle (apply sign for swapped constraints)
		NewJoint.CurrentAngle = NewJoint.ConstraintAngleSign * GetConstraintAngle(Constraint, NewJoint.ControlledAxis);
		NewJoint.TargetAngle = NewJoint.CurrentAngle;

		NewJoints.Add(NewJoint);

		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Added joint: %s (Constraint: %s, Axis: %s, Limits: %.1f to %.1f)"),
			*NewJoint.BoneName.ToString(),
			*NewJoint.ConstraintName.ToString(),
			NewJoint.ControlledAxis == EConstraintAxis::Twist ? TEXT("Twist") : NewJoint.ControlledAxis == EConstraintAxis::Swing1 ? TEXT("Swing1")
																																   : TEXT("Swing2"),
			NewJoint.MinAngleLimit, NewJoint.MaxAngleLimit);
	};

	if (ConstraintAccessors.Num() > 0)
	{
		for (FConstraintInstanceAccessor& Accessor : ConstraintAccessors)
		{
			AddJointFromConstraint(Accessor.Get());
		}
	}
	else
	{
		// Fallback: use physics asset constraints (works in BP editor/when not simulating)
		USkeletalMesh* SkelAsset = TempSkeletalMesh->GetSkeletalMeshAsset();
		UPhysicsAsset* PhysAsset = SkelAsset ? SkelAsset->GetPhysicsAsset() : nullptr;
		if (!PhysAsset)
		{
			UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] No physics asset found for skeletal mesh"));
			return;
		}

		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Using PhysicsAsset '%s' with %d constraints"), *PhysAsset->GetName(), PhysAsset->ConstraintSetup.Num());
		for (UPhysicsConstraintTemplate* Template : PhysAsset->ConstraintSetup)
		{
			if (!Template)
			{
				continue;
			}
			AddJointFromConstraint(&Template->DefaultInstance);
		}
	}

	Joints = NewJoints;

	UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Auto-populated %d joints"), Joints.Num());

#if WITH_EDITOR
	// Mark this component as modified so the blueprint saves the changes
	Modify();

	// If we're a component template in a blueprint, mark the blueprint as modified
	if (IsTemplate())
	{
		if (UBlueprint* Blueprint = Cast<UBlueprint>(GetOuter()->GetClass()->ClassGeneratedBy))
		{
			FBlueprintEditorUtils::MarkBlueprintAsStructurallyModified(Blueprint);
		}
	}
#endif
}

void UKinovaGen3ControllerComponent::AutoPopulateJointsFromConstraints()
{
	UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] AutoPopulateJointsFromConstraints invoked. IsTemplate=%d Outer=%s"),
		IsTemplate() ? 1 : 0,
		*GetNameSafe(GetOuter()));
	AutoPopulateJoints(true);
}

void UKinovaGen3ControllerComponent::DebugDraw()
{
	if (!SkeletalMeshComponent)
		return;

	UWorld* World = GetWorld();
	if (!World)
		return;

	// 0 life means single frame, >0 means persistent for that many seconds, negative means infinite
	const float DebugLife = 0.0f;
	const bool	bPersistent = false; // Set to true if you want the debug lines to persist for a while
	if (bPersistent)
	{
		FlushPersistentDebugLines(World);
	}

	// Always draw a small beacon so we can confirm debug draw is active
	DrawDebugSphere(World, SkeletalMeshComponent->GetComponentLocation(), 2.0f, 8, FColor::White, bPersistent, DebugLife, 0, 1.5f);

	// Draw joint frames
	if (bShowJointFrames)
	{
		for (int32 JointIdx = 0; JointIdx < Joints.Num(); JointIdx++)
		{
			const FRevoluteJointConfig& Joint = Joints[JointIdx];
			if (Joint.BoneName == NAME_None)
				continue;

			int32 BoneIndex = SkeletalMeshComponent->GetBoneIndex(Joint.BoneName);
			if (BoneIndex == INDEX_NONE)
				continue;

			// Get bone transform in world space
			FTransform BoneTransform = SkeletalMeshComponent->GetSocketTransform(Joint.BoneName, RTS_World);
			FVector	   Origin = BoneTransform.GetLocation();

			// Draw coordinate frame
			float AxisLength = 10.0f;
			DrawDebugLine(World, Origin, Origin + BoneTransform.GetUnitAxis(EAxis::X) * AxisLength, FColor::Red, bPersistent, DebugLife, 0, 1.0f);
			DrawDebugLine(World, Origin, Origin + BoneTransform.GetUnitAxis(EAxis::Y) * AxisLength, FColor::Green, bPersistent, DebugLife, 0, 1.0f);
			DrawDebugLine(World, Origin, Origin + BoneTransform.GetUnitAxis(EAxis::Z) * AxisLength, FColor::Blue, bPersistent, DebugLife, 0, 1.0f);

			// Draw the actual rotation axis for this joint (in IK mode, show which axis it rotates around)
			if (ArmControlMode == EArmControlMode::EndEffectorControl)
			{
				FName				 ConstraintToUse = Joint.ConstraintName != NAME_None ? Joint.ConstraintName : Joint.BoneName;
				FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);

				if (Constraint)
				{
					// Get constraint frames
					FTransform ConstraintFrame1 = Constraint->GetRefFrame(EConstraintFrame::Frame1);
					FTransform ConstraintFrame2 = Constraint->GetRefFrame(EConstraintFrame::Frame2);

					// Get parent and child body transforms
					FBodyInstance* ParentBody = nullptr;
					if (BoneIndex != INDEX_NONE)
					{
						int32 ParentIndex = SkeletalMeshComponent->GetBoneIndex(SkeletalMeshComponent->GetParentBone(Joint.BoneName));
						if (ParentIndex != INDEX_NONE)
						{
							ParentBody = SkeletalMeshComponent->GetBodyInstance(SkeletalMeshComponent->GetBoneName(ParentIndex));
						}
					}

					// Transform constraint frame to world space
					FTransform ConstraintWorld1;
					if (ParentBody)
					{
						FTransform ParentWorldTransform = ParentBody->GetUnrealWorldTransform();
						ConstraintWorld1 = ConstraintFrame1 * ParentWorldTransform;
					}
					else
					{
						ConstraintWorld1 = ConstraintFrame2 * BoneTransform;
					}

					// Visualize ALL THREE constraint axes to verify alignment
					FVector XAxis = ConstraintWorld1.GetUnitAxis(EAxis::X); // Twist
					FVector YAxis = ConstraintWorld1.GetUnitAxis(EAxis::Y); // Swing2
					FVector ZAxis = ConstraintWorld1.GetUnitAxis(EAxis::Z); // Swing1

					float DebugAxisLen = AxisLength * 2.0f;

					// Draw all three axes with labels
					DrawDebugLine(World, Origin, Origin + XAxis * DebugAxisLen, FColor::Red, bPersistent, DebugLife, 0, 3.0f);
					DrawDebugString(World, Origin + XAxis * DebugAxisLen, TEXT("X(Twist)"), nullptr, FColor::Red, DebugLife, false, 1.0f);

					DrawDebugLine(World, Origin, Origin + YAxis * DebugAxisLen, FColor::Green, bPersistent, DebugLife, 0, 3.0f);
					DrawDebugString(World, Origin + YAxis * DebugAxisLen, TEXT("Y(Swing2)"), nullptr, FColor::Green, DebugLife, false, 1.0f);

					DrawDebugLine(World, Origin, Origin + ZAxis * DebugAxisLen, FColor::Blue, bPersistent, DebugLife, 0, 3.0f);
					DrawDebugString(World, Origin + ZAxis * DebugAxisLen, TEXT("Z(Swing1)"), nullptr, FColor::Blue, DebugLife, false, 1.0f);

					// Also highlight the axis being used for THIS joint in magenta
					// CORRECT MAPPING: Twist=X, Swing1=Z, Swing2=Y
					FVector ActiveAxis;
					FString AxisName;
					switch (Joint.ControlledAxis)
					{
						case EConstraintAxis::Twist:
							ActiveAxis = XAxis;
							AxisName = TEXT("Twist(X)");
							break;
						case EConstraintAxis::Swing1:
							ActiveAxis = ZAxis;
							AxisName = TEXT("Swing1(Z)");
							break;
						case EConstraintAxis::Swing2:
							ActiveAxis = YAxis;
							AxisName = TEXT("Swing2(Y)");
							break;
					}

					// Apply inversion if configured
					if (Joint.bInvertAxisForIK)
					{
						ActiveAxis = -ActiveAxis;
						AxisName += TEXT(" [INV]");
					}

					DrawDebugLine(World, Origin, Origin + ActiveAxis * DebugAxisLen * 1.2f, FColor::Magenta, bPersistent, DebugLife, 0, 5.0f);
					DrawDebugString(World, Origin + ActiveAxis * DebugAxisLen * 1.2f, AxisName, nullptr, FColor::Magenta, DebugLife, true, 1.2f);
				}
			}

			// Draw a small label with joint name
			DrawDebugString(World, Origin, Joint.BoneName.ToString(), nullptr, FColor::White, DebugLife, true, 0.8f);
		}
	}

	// Draw end-effector
	if (EndEffectorBoneName != NAME_None)
	{
		DrawDebugSphere(World, EndEffectorState.Position, 2.0f, 8, FColor::Yellow, bPersistent, DebugLife, 0, 2.0f);

		// Draw end-effector frame
		FTransform EndEffectorTransform = SkeletalMeshComponent->GetSocketTransform(EndEffectorBoneName, RTS_World);
		FVector	   Origin = EndEffectorTransform.GetLocation();
		float	   AxisLength = 15.0f;
		DrawDebugLine(World, Origin, Origin + EndEffectorTransform.GetUnitAxis(EAxis::X) * AxisLength, FColor::Red, bPersistent, DebugLife, 0, 2.0f);
		DrawDebugLine(World, Origin, Origin + EndEffectorTransform.GetUnitAxis(EAxis::Y) * AxisLength, FColor::Green, bPersistent, DebugLife, 0, 2.0f);
		DrawDebugLine(World, Origin, Origin + EndEffectorTransform.GetUnitAxis(EAxis::Z) * AxisLength, FColor::Blue, bPersistent, DebugLife, 0, 2.0f);
	}

	// Draw IK target when in end effector control mode
	if (ArmControlMode == EArmControlMode::EndEffectorControl)
	{
		FVector TargetPos = TargetEndEffectorTransform.GetLocation();
		FQuat	TargetRot = TargetEndEffectorTransform.GetRotation();

		// Draw target position as cyan sphere
		DrawDebugSphere(World, TargetPos, 2.0f, 12, FColor::Cyan, bPersistent, DebugLife, 0, 3.0f);

		// Draw target orientation frame
		float TargetAxisLength = 20.0f;
		DrawDebugLine(World, TargetPos, TargetPos + TargetRot.GetAxisX() * TargetAxisLength, FColor::Red, bPersistent, DebugLife, 0, 3.0f);
		DrawDebugLine(World, TargetPos, TargetPos + TargetRot.GetAxisY() * TargetAxisLength, FColor::Green, bPersistent, DebugLife, 0, 3.0f);
		DrawDebugLine(World, TargetPos, TargetPos + TargetRot.GetAxisZ() * TargetAxisLength, FColor::Blue, bPersistent, DebugLife, 0, 3.0f);

		// Draw line from current to target end effector
		if (EndEffectorBoneName != NAME_None)
		{
			DrawDebugLine(World, EndEffectorState.Position, TargetPos, FColor::Cyan, bPersistent, DebugLife, 0, 1.0f);
		}

		// Draw label
		DrawDebugString(World, TargetPos + FVector(0, 0, 15), TEXT("IK Target"), nullptr, FColor::Cyan, DebugLife, true, 1.0f);

		// ===== DEBUG: Draw FK skeleton to verify FK computation =====
		if (Joints.Num() > 0)
		{
			// Use cached IK data for debug drawing to ensure exact consistency
			// with the FK model used by the IK solver
			bool bUseCachedData = (CachedJointAxesLocal.Num() == Joints.Num()
				&& CachedJointLocalTransforms.Num() == Joints.Num());

			TArray<FTransform> JointLocalTransforms;
			TArray<FVector>	   JointAxesLocal;
			TArray<float>	   CurrentAngles;

			// Get base transform (runtime) — use body transform to match FK chain's CRest.Rot convention
			FTransform BaseTransform = FTransform::Identity;
			if (Joints[0].BoneName != NAME_None)
			{
				FName ParentBoneName = SkeletalMeshComponent->GetParentBone(Joints[0].BoneName);
				if (ParentBoneName != NAME_None)
				{
					FBodyInstance* BaseBody = SkeletalMeshComponent->GetBodyInstance(ParentBoneName);
					if (BaseBody)
					{
						BaseTransform = BaseBody->GetUnrealWorldTransform();
					}
					else
					{
						BaseTransform = SkeletalMeshComponent->GetSocketTransform(ParentBoneName, RTS_World);
					}
				}
				else
				{
					BaseTransform = SkeletalMeshComponent->GetComponentTransform();
				}
			}

			if (bUseCachedData)
			{
				JointLocalTransforms = CachedJointLocalTransforms;
				JointAxesLocal = CachedJointAxesLocal;
				for (const FRevoluteJointConfig& Joint : Joints)
				{
					CurrentAngles.Add(Joint.CurrentAngle);
				}
			}
			else
			{
				// Fallback: compute from scratch (before IK has run)
				for (int32 JointIndex = 0; JointIndex < Joints.Num(); JointIndex++)
				{
					const FRevoluteJointConfig& Joint = Joints[JointIndex];
					if (Joint.BoneName == NAME_None)
						continue;

					int32 BoneIndex = SkeletalMeshComponent->GetBoneIndex(Joint.BoneName);
					if (BoneIndex == INDEX_NONE)
						continue;

					const FReferenceSkeleton& RefSkeleton = SkeletalMeshComponent->GetSkeletalMeshAsset()->GetRefSkeleton();
					JointLocalTransforms.Add(RefSkeleton.GetRefBonePose()[BoneIndex]);
					JointAxesLocal.Add(FVector::XAxisVector);
					CurrentAngles.Add(Joint.CurrentAngle);
				}
			}

			// Get end effector offset
			FTransform EndEffectorOffset = FTransform::Identity;
			if (bUseCachedData)
			{
				EndEffectorOffset = CachedEndEffectorOffset;
			}
			else if (EndEffectorBoneName != NAME_None && Joints.Num() > 0)
			{
				const FReferenceSkeleton& RefSkeleton = SkeletalMeshComponent->GetSkeletalMeshAsset()->GetRefSkeleton();
				int32					  LastJointBoneIndex = SkeletalMeshComponent->GetBoneIndex(Joints.Last().BoneName);
				int32					  EEBoneIndex = SkeletalMeshComponent->GetBoneIndex(EndEffectorBoneName);

				if (LastJointBoneIndex != INDEX_NONE && EEBoneIndex != INDEX_NONE)
				{
					auto GetRefPoseAccum = [&RefSkeleton](int32 TargetBoneIdx) -> FTransform {
						TArray<int32> Chain;
						int32		  Cur = TargetBoneIdx;
						while (Cur != INDEX_NONE)
						{
							Chain.Add(Cur);
							Cur = RefSkeleton.GetParentIndex(Cur);
						}

						FTransform Accum = FTransform::Identity;
						for (int32 k = Chain.Num() - 1; k >= 0; --k)
						{
							Accum = RefSkeleton.GetRefBonePose()[Chain[k]] * Accum; // CORRECT ORDER
						}
						return Accum;
					};

					FTransform LastJointRefPose = GetRefPoseAccum(LastJointBoneIndex);
					FTransform EERefPose = GetRefPoseAccum(EEBoneIndex);

					FVector PosDiff = EERefPose.GetTranslation() - LastJointRefPose.GetTranslation();
					FVector LocalOffset = LastJointRefPose.InverseTransformVector(PosDiff);
					EndEffectorOffset = FTransform(FQuat::Identity, LocalOffset);
				}
			}

			// Draw FK chain using RammsIKLibrary
			FVector BasePosWorld = BaseTransform.GetLocation();
			DrawDebugSphere(World, BasePosWorld, 2.0f, 8, FColor::Orange, bPersistent, DebugLife, 0, 2.0f);
			DrawDebugString(World, BasePosWorld, TEXT("FK Base"), nullptr, FColor::Orange, DebugLife, true, 0.8f);

			// FVector PrevPosWorld = BasePosWorld;

			// Build FK incrementally to draw each joint
			FTransform CurrentTransform = BaseTransform;
			FVector	   PrevPosWorld = BaseTransform.GetLocation();

			for (int32 i = 0; i < JointAxesLocal.Num(); i++)
			{
				// 1. Apply joint local transform (translation + rotation from reference pose)
				//    This must match the FK logic in FABRIK!
				FTransform JointFrame = JointLocalTransforms[i] * CurrentTransform;

				FVector JointPivotWorld = JointFrame.GetLocation();

				// Draw link from previous position to this joint pivot
				DrawDebugLine(World, PrevPosWorld, JointPivotWorld, FColor::Orange, bPersistent, DebugLife, 0, 3.0f);

				// Draw joint pivot sphere
				DrawDebugSphere(World, JointPivotWorld, 2.0f, 8, FColor::Orange, bPersistent, DebugLife, 0, 2.0f);
				DrawDebugString(World, JointPivotWorld, FString::Printf(TEXT("J%d"), i), nullptr, FColor::Orange, DebugLife, true, 0.8f);

				// 2. Rotate at this joint pivot
				//    JointAxesLocal[i] is in parent frame, so transform via CurrentTransform (parent)
				FVector WorldAxis = CurrentTransform.TransformVectorNoScale(JointAxesLocal[i]).GetSafeNormal();
				float	AngleRad = FMath::DegreesToRadians(CurrentAngles[i]);
				FQuat	JointRotation(WorldAxis, AngleRad);
				JointFrame.SetRotation(JointRotation * JointFrame.GetRotation());

				// Update for next iteration
				CurrentTransform = JointFrame;

				// Draw joint axis after rotation
				DrawDebugLine(World, JointPivotWorld, JointPivotWorld + WorldAxis * 15.0f, FColor::Purple, bPersistent, DebugLife, 0, 4.0f);

				PrevPosWorld = JointPivotWorld;
			}

			// Draw FK end effector
			FTransform FKEndEffectorWorld = URammsIKLibrary::ComputeForwardKinematics(
				BaseTransform, CurrentAngles, JointLocalTransforms, JointAxesLocal, EndEffectorOffset, false);

			DrawDebugLine(World, PrevPosWorld, FKEndEffectorWorld.GetLocation(), FColor::Orange, bPersistent, DebugLife, 0, 3.0f);
			DrawDebugSphere(World, FKEndEffectorWorld.GetLocation(), 2.0f, 12, FColor::Orange, bPersistent, DebugLife, 0, 3.0f);
			DrawDebugString(World, FKEndEffectorWorld.GetLocation(), TEXT("FK EE"), nullptr, FColor::Orange, DebugLife, true, 1.0f);
		}
	}

	// On-screen debug text
	if (bEnableDebugDisplay)
	{
		FString DebugText = FString::Printf(TEXT("Kinova Gen3 Arm\nArm Mode: %s\nControl Mode: %s\nJoints: %d\n"),
			ArmControlMode == EArmControlMode::JointControl ? TEXT("Joint Control") : TEXT("IK Control"),
			ControlMode == EJointControlMode::PositionControl ? TEXT("Position") : ControlMode == EJointControlMode::VelocityControl ? TEXT("Velocity")
																																	 : TEXT("Torque"),
			Joints.Num());

		if (ArmControlMode == EArmControlMode::EndEffectorControl)
		{
			if (IsValid(TargetActor))
			{
				DebugText += FString::Printf(TEXT("IK Target: Tracking '%s'\n"), *TargetActor->GetName());
			}
			else
			{
				DebugText += TEXT("IK Target: Manual\n");
			}
		}

		for (int32 i = 0; i < Joints.Num(); ++i)
		{
			const FRevoluteJointConfig& Joint = Joints[i];
			DebugText += FString::Printf(TEXT("J%d (%s): %.1f° → %.1f°\n"),
				i, *Joint.BoneName.ToString(), Joint.CurrentAngle, Joint.TargetAngle);
		}

		DebugText += FString::Printf(TEXT("\nEnd Effector: (%.1f, %.1f, %.1f)"),
			EndEffectorState.Position.X, EndEffectorState.Position.Y, EndEffectorState.Position.Z);

		// Add IK status if in IK mode
		if (ArmControlMode == EArmControlMode::EndEffectorControl)
		{
			FVector TargetPos = TargetEndEffectorTransform.GetLocation();

			DebugText += FString::Printf(TEXT("\n\n== IK Status =="));
			DebugText += FString::Printf(TEXT("\nFinal Status: %s"), bLastIKSuccess ? TEXT("SUCCESS") : TEXT("FAILED"));
			DebugText += FString::Printf(TEXT("\n[IK Solver Prediction]"));
			DebugText += FString::Printf(TEXT("\n  Solver Says: %s"), bLastIKSolverSuccess ? TEXT("SUCCESS") : TEXT("FAILED"));
			DebugText += FString::Printf(TEXT("\n  FK Error: %.2f cm | %.2f°"), LastIKPositionError, LastIKRotationError);
			DebugText += FString::Printf(TEXT("\n  Iterations: %d"), LastIKIterations);
			DebugText += FString::Printf(TEXT("\n[Actual Skeletal Mesh]"));
			DebugText += FString::Printf(TEXT("\n  Actual Error: %.2f cm | %.2f°"), LastActualPosError, LastActualRotError);
			DebugText += FString::Printf(TEXT("\n  Tolerances: %.2f cm | %.2f°"), IKPositionTolerance, IKRotationTolerance);
			DebugText += FString::Printf(TEXT("\n[FK Model Validation]"));
			DebugText += FString::Printf(TEXT("\n  FK vs Actual: %.2f cm ⚠"), LastFKvsActualError);
			DebugText += FString::Printf(TEXT("\n  FK EE: (%.1f, %.1f, %.1f)"), LastFKEndEffectorPos.X, LastFKEndEffectorPos.Y, LastFKEndEffectorPos.Z);
			DebugText += FString::Printf(TEXT("\n  Actual EE: (%.1f, %.1f, %.1f)"), LastActualEndEffectorPos.X, LastActualEndEffectorPos.Y, LastActualEndEffectorPos.Z);
			DebugText += FString::Printf(TEXT("\n  Target: (%.1f, %.1f, %.1f)"), TargetPos.X, TargetPos.Y, TargetPos.Z);
		}

		GEngine->AddOnScreenDebugMessage(-1, 0.0f, FColor::Cyan, DebugText);
	}
}

// ========== Blueprint API ==========

void UKinovaGen3ControllerComponent::SetJointTarget(int32 JointIndex, float TargetAngle)
{
	if (bStopHeld)
	{
		return; // the robot is stopped
	}
	if (Joints.IsValidIndex(JointIndex))
	{
		Joints[JointIndex].TargetAngle = TargetAngle;
		bJointTargetsReached = false;

		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Set joint %d (%s) target to %.2f degrees"),
				JointIndex, *Joints[JointIndex].BoneName.ToString(), TargetAngle);
		}
	}
}

void UKinovaGen3ControllerComponent::SetAllJointTargets(const TArray<double>& TargetAngles)
{
	if (bStopHeld)
	{
		return; // the robot is stopped
	}
	int32 NumToSet = FMath::Min(TargetAngles.Num(), Joints.Num());

	if (TargetAngles.Num() != Joints.Num())
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] SetAllJointTargets: received %d values but have %d joints"),
			TargetAngles.Num(), Joints.Num());
	}

	for (int32 i = 0; i < NumToSet; ++i)
	{
		Joints[i].TargetAngle = static_cast<float>(TargetAngles[i]);
	}

	bJointTargetsReached = false;
}

bool UKinovaGen3ControllerComponent::SetJointTargetsFromPoseIndex(URammsJointPoseAsset* PoseAsset, int32 PoseIndex)
{
	if (!PoseAsset)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] SetJointTargetsFromPoseIndex: null PoseAsset"));
		return false;
	}

	TArray<float> Angles;
	if (!PoseAsset->GetPoseByIndex(PoseIndex, Angles))
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] SetJointTargetsFromPoseIndex: index %d out of range (asset has %d poses)"),
			PoseIndex, PoseAsset->GetNumPoses());
		return false;
	}

	TArray<double> AnglesD;
	AnglesD.Reserve(Angles.Num());
	for (float A : Angles)
	{
		AnglesD.Add(static_cast<double>(A));
	}
	SetAllJointTargets(AnglesD);
	return true;
}

bool UKinovaGen3ControllerComponent::SetJointTargetsFromPoseName(URammsJointPoseAsset* PoseAsset, const FString& PoseName, bool bSnapToTargets)
{
	if (!PoseAsset)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] SetJointTargetsFromPoseName: null PoseAsset"));
		return false;
	}

	TArray<float> Angles;
	if (!PoseAsset->GetPoseByName(PoseName, Angles))
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] SetJointTargetsFromPoseName: pose '%s' not found"), *PoseName);
		return false;
	}

	TArray<double> AnglesD;
	AnglesD.Reserve(Angles.Num());
	for (float A : Angles)
	{
		AnglesD.Add(static_cast<double>(A));
	}
	SetAllJointTargets(AnglesD);

	if (bSnapToTargets)
	{
		SnapJointsToCurrentTargets();
	}

	return true;
}

void UKinovaGen3ControllerComponent::SnapJointsToCurrentTargets()
{
	if (!SkeletalMeshComponent)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] SnapJointsToCurrentTargets: No skeletal mesh component; cannot snap"));
		return;
	}

	for (FRevoluteJointConfig& Joint : Joints)
	{
		if (Joint.BoneName == NAME_None)
		{
			continue;
		}

		FName				 ConstraintToUse = Joint.ConstraintName != NAME_None ? Joint.ConstraintName : Joint.BoneName;
		FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);
		if (!Constraint)
		{
			continue;
		}

		// Clamp to software limits if enabled
		float SnapAngle = Joint.TargetAngle;
		if (Joint.bEnableSoftwareLimits)
		{
			SnapAngle = ClampToLimits(Joint, SnapAngle);
		}

		// Seed the speed limiter and reported angle so we don't ramp toward the target.
		Joint.SmoothedAngle = SnapAngle;
		Joint.bSmoothedAngleInitialized = true;
		Joint.CurrentAngle = SnapAngle;

		// Command the constraint drive directly (apply offset + sign as the per-tick path does).
		const float ConstraintAngle = Joint.ConstraintAngleSign * (SnapAngle + Joint.AngleOffset);
		SetConstraintAngle(Constraint, Joint.ControlledAxis, ConstraintAngle);
		Joint.LastCommandedConstraintAngle = ConstraintAngle;
	}

	// Wake the bodies so the snapped drive targets take effect even if the arm had gone to sleep.
	SkeletalMeshComponent->WakeAllRigidBodies();

	// Refresh the cached end-effector state so anything that reads GetEndEffectorState() right
	// after the snap gets a real pose instead of the stale default (e.g. (0,0,0) before the
	// first tick). NOTE: this reflects the pose at snap time; the fully-settled pose is what the
	// tick-fired OnJointTargetsReached will report once physics has stepped.
	UpdateEndEffectorState();

	// Do NOT broadcast OnJointTargetsReached here. Even though the drive targets are set, the
	// bodies have not stepped yet and EndEffectorState is still stale (e.g. (0,0,0) if no tick
	// has run). Leave bJointTargetsReached = false so the tick's reached-detection fires the
	// event once the snapped pose has physically settled — by then UpdateEndEffectorState() has
	// run and GetEndEffectorState() returns the correct pose. The snap bypasses the speed ramp,
	// so that happens within a frame or two rather than over the full drive time.
	bJointTargetsReached = false;

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Snapped %d joints to their targets; OnJointTargetsReached will fire from the tick once settled"), Joints.Num());
	}
}

bool UKinovaGen3ControllerComponent::CaptureCurrentPose(URammsJointPoseAsset* PoseAsset, const FString& PoseName, int32 PoseIndex)
{
	if (!PoseAsset)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] CaptureCurrentPose: null PoseAsset"));
		return false;
	}

	FRammsJointPose NewPose;
	NewPose.PoseName = PoseName;
	NewPose.JointAngles.Reserve(Joints.Num());
	for (const FRevoluteJointConfig& Joint : Joints)
	{
		NewPose.JointAngles.Add(Joint.CurrentAngle);
	}

	if (PoseIndex < 0 || !PoseAsset->Poses.IsValidIndex(PoseIndex))
	{
		PoseAsset->Poses.Add(MoveTemp(NewPose));
	}
	else
	{
		PoseAsset->Poses[PoseIndex] = MoveTemp(NewPose);
	}

	PoseAsset->MarkPackageDirty();
	return true;
}

void UKinovaGen3ControllerComponent::GetCurrentJointAngles(TArray<float>& OutAngles) const
{
	OutAngles.Reset(Joints.Num());
	for (const FRevoluteJointConfig& Joint : Joints)
	{
		OutAngles.Add(Joint.CurrentAngle);
	}
}

void UKinovaGen3ControllerComponent::SetJointSpeedMultiplier(int32 JointIndex, float SpeedMultiplier)
{
	if (Joints.IsValidIndex(JointIndex))
	{
		Joints[JointIndex].SpeedMultiplier = FMath::Clamp(SpeedMultiplier, 0.0f, 1.0f);
	}
}

void UKinovaGen3ControllerComponent::SetJointMaxSpeed(int32 JointIndex, float MaxSpeed)
{
	if (Joints.IsValidIndex(JointIndex))
	{
		Joints[JointIndex].MaxAngularSpeed = FMath::Max(0.1f, MaxSpeed);
	}
}

float UKinovaGen3ControllerComponent::GetJointAngle(int32 JointIndex) const
{
	if (Joints.IsValidIndex(JointIndex))
	{
		return Joints[JointIndex].CurrentAngle;
	}
	return 0.0f;
}

TArray<float> UKinovaGen3ControllerComponent::GetAllJointAngles() const
{
	TArray<float> Angles;
	Angles.Reserve(Joints.Num());

	for (const FRevoluteJointConfig& Joint : Joints)
	{
		Angles.Add(Joint.CurrentAngle);
	}

	return Angles;
}

FTransform UKinovaGen3ControllerComponent::GetLiveEndEffectorTransform() const
{
	if (SkeletalMeshComponent && EndEffectorBoneName != NAME_None)
	{
		return SkeletalMeshComponent->GetSocketTransform(EndEffectorBoneName, RTS_World);
	}
	return TargetEndEffectorTransform;
}

FTransform UKinovaGen3ControllerComponent::GetArmBaseTransform() const
{
	// Single source of truth for "the arm's base": the first joint's parent BODY
	// (matches the FK chain anchor in UpdateInverseKinematics — body, not bone,
	// because the FK chain tracks body rotations via CRest.Rot), falling back to
	// the socket, then the component transform.
	if (!SkeletalMeshComponent)
	{
		return FTransform::Identity;
	}
	if (Joints.Num() > 0 && Joints[0].BoneName != NAME_None)
	{
		const FName ParentBone = SkeletalMeshComponent->GetParentBone(Joints[0].BoneName);
		if (ParentBone != NAME_None)
		{
			if (FBodyInstance* BaseBody = SkeletalMeshComponent->GetBodyInstance(ParentBone))
			{
				return BaseBody->GetUnrealWorldTransform();
			}
			return SkeletalMeshComponent->GetSocketTransform(ParentBone, RTS_World);
		}
	}
	return SkeletalMeshComponent->GetComponentTransform();
}

void UKinovaGen3ControllerComponent::CommitWorldTarget(const FTransform& NewWorldTarget)
{
	TargetEndEffectorTransform = NewWorldTarget;
	if (TargetFrame == EEndEffectorTargetFrame::Base)
	{
		// Keep the canonical base-frame target in sync so the world target keeps
		// deriving to this same pose as the base moves.
		TargetEndEffectorBaseFrame = NewWorldTarget.GetRelativeTransform(GetArmBaseTransform());
	}
	bIKTargetInitialized = false;
	bIKTargetSatisfied = false;
	bPoseTargetReached = false;
}

void UKinovaGen3ControllerComponent::CommitBaseFrameTarget(const FTransform& NewBaseFrameTarget)
{
	TargetEndEffectorBaseFrame = NewBaseFrameTarget;
	TargetEndEffectorTransform = NewBaseFrameTarget * GetArmBaseTransform();
	bIKTargetInitialized = false;
	bIKTargetSatisfied = false;
	bPoseTargetReached = false;
}

void UKinovaGen3ControllerComponent::SetEndEffectorTargetFrame(EEndEffectorTargetFrame NewFrame)
{
	if (TargetFrame == NewFrame)
	{
		return;
	}
	TargetFrame = NewFrame;
	// Preserve the current world pose across the switch; only future base motion
	// behaves differently. Re-committing also refreshes the base-frame mirror and
	// re-seeds smoothing in the new frame.
	bSmoothedIKTargetInitialized = false;
	CommitWorldTarget(TargetEndEffectorTransform);
}

void UKinovaGen3ControllerComponent::SetEndEffectorTarget(const FTransform& TargetTransform)
{
	TargetFrame = EEndEffectorTargetFrame::World;
	CommitWorldTarget(TargetTransform);
}

void UKinovaGen3ControllerComponent::SetEndEffectorTargetPosition(const FVector& TargetPosition)
{
	FTransform NewTarget = TargetEndEffectorTransform;
	NewTarget.SetLocation(TargetPosition);
	TargetFrame = EEndEffectorTargetFrame::World;
	CommitWorldTarget(NewTarget);
}

void UKinovaGen3ControllerComponent::SetEndEffectorTargetRotation(const FRotator& TargetRotation)
{
	FTransform NewTarget = TargetEndEffectorTransform;
	NewTarget.SetRotation(TargetRotation.Quaternion());
	TargetFrame = EEndEffectorTargetFrame::World;
	CommitWorldTarget(NewTarget);
}

void UKinovaGen3ControllerComponent::SetEndEffectorTargetRelativeToBase(const FTransform& RelativeTransform)
{
	if (!SkeletalMeshComponent)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot set target: No skeletal mesh component"));
		return;
	}

	// Base-frame target: tracks the moving base continuously (the world target is
	// re-derived from the live base pose every tick).
	TargetFrame = EEndEffectorTargetFrame::Base;
	TargetEndEffectorBaseFrame = RelativeTransform;
	TargetEndEffectorTransform = RelativeTransform * GetArmBaseTransform();
	bIKTargetInitialized = false;
	bIKTargetSatisfied = false;
	bPoseTargetReached = false;

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Set base-frame IK target (tracks moving base): World Pos=(%.1f, %.1f, %.1f)"),
			TargetEndEffectorTransform.GetLocation().X,
			TargetEndEffectorTransform.GetLocation().Y,
			TargetEndEffectorTransform.GetLocation().Z);
	}
}

void UKinovaGen3ControllerComponent::SetEndEffectorTargetPositionRelativeToBase(const FVector& RelativePosition)
{
	if (!SkeletalMeshComponent)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot set target: No skeletal mesh component"));
		return;
	}

	const FTransform BaseTransform = GetArmBaseTransform();
	// Preserve the current base-relative rotation; if we were in World mode, derive
	// it from the current world target so nothing visibly jumps at the switch.
	FTransform NewBaseFrameTarget = (TargetFrame == EEndEffectorTargetFrame::Base)
		? TargetEndEffectorBaseFrame
		: TargetEndEffectorTransform.GetRelativeTransform(BaseTransform);
	NewBaseFrameTarget.SetLocation(RelativePosition);

	TargetFrame = EEndEffectorTargetFrame::Base;
	TargetEndEffectorBaseFrame = NewBaseFrameTarget;
	TargetEndEffectorTransform = NewBaseFrameTarget * BaseTransform;
	bIKTargetInitialized = false;
	bIKTargetSatisfied = false;
	bPoseTargetReached = false;

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Set base-frame IK target position (tracks moving base): World Pos=(%.1f, %.1f, %.1f)"),
			TargetEndEffectorTransform.GetLocation().X,
			TargetEndEffectorTransform.GetLocation().Y,
			TargetEndEffectorTransform.GetLocation().Z);
	}
}

void UKinovaGen3ControllerComponent::SetEndEffectorTargetRelativeToActor(const FTransform& RelativeTransform)
{
	AActor* Owner = GetOwner();
	if (!Owner)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot set target: No owner actor"));
		return;
	}

	// Convert from actor-relative to world space (one-shot snapshot — for a target
	// that keeps tracking a moving base, use SetEndEffectorTargetRelativeToBase).
	FTransform ActorTransform = Owner->GetActorTransform();
	TargetFrame = EEndEffectorTargetFrame::World;
	CommitWorldTarget(RelativeTransform * ActorTransform);

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Set IK target relative to actor: World Pos=(%.1f, %.1f, %.1f)"),
			TargetEndEffectorTransform.GetLocation().X,
			TargetEndEffectorTransform.GetLocation().Y,
			TargetEndEffectorTransform.GetLocation().Z);
	}
}

void UKinovaGen3ControllerComponent::SetEndEffectorTargetPositionRelativeToActor(const FVector& RelativePosition)
{
	AActor* Owner = GetOwner();
	if (!Owner)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot set target: No owner actor"));
		return;
	}

	// Convert position from actor-relative to world space, preserve current rotation
	// (one-shot snapshot — use SetEndEffectorTargetPositionRelativeToBase to track
	// a moving base).
	FTransform ActorTransform = Owner->GetActorTransform();
	FVector	   WorldPosition = ActorTransform.TransformPosition(RelativePosition);
	FTransform NewTarget = TargetEndEffectorTransform;
	NewTarget.SetLocation(WorldPosition);
	TargetFrame = EEndEffectorTargetFrame::World;
	CommitWorldTarget(NewTarget);

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Set IK target position relative to actor: World Pos=(%.1f, %.1f, %.1f)"),
			WorldPosition.X, WorldPosition.Y, WorldPosition.Z);
	}
}

void UKinovaGen3ControllerComponent::MoveEndEffectorTargetBy(const FVector& Offset)
{
	// Move target by world-space offset, applied natively in the ACTIVE frame.
	if (TargetFrame == EEndEffectorTargetFrame::Base)
	{
		// Rotate the world delta into the base frame and mutate the canonical
		// base-frame target — never re-anchor a derived world pose (see
		// CommitBaseFrameTarget for the drift this avoids).
		FTransform NewTarget = TargetEndEffectorBaseFrame;
		NewTarget.SetLocation(NewTarget.GetLocation() + GetArmBaseTransform().GetRotation().Inverse().RotateVector(Offset));
		CommitBaseFrameTarget(NewTarget);
	}
	else
	{
		FTransform NewTarget = TargetEndEffectorTransform;
		NewTarget.SetLocation(NewTarget.GetLocation() + Offset);
		CommitWorldTarget(NewTarget);
	}

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Moved IK target by (%.1f, %.1f, %.1f) to (%.1f, %.1f, %.1f)"),
			Offset.X, Offset.Y, Offset.Z,
			TargetEndEffectorTransform.GetLocation().X,
			TargetEndEffectorTransform.GetLocation().Y,
			TargetEndEffectorTransform.GetLocation().Z);
	}
}

void UKinovaGen3ControllerComponent::MoveEndEffectorTargetByLocal(const FVector& LocalOffset)
{
	// Move target by offset in the target's own (end-effector) orientation.
	if (TargetFrame == EEndEffectorTargetFrame::Base)
	{
		// EE-local axes expressed in the base frame — pure base-frame math, no
		// world round-trip.
		FTransform NewTarget = TargetEndEffectorBaseFrame;
		NewTarget.SetLocation(NewTarget.GetLocation() + NewTarget.GetRotation().RotateVector(LocalOffset));
		CommitBaseFrameTarget(NewTarget);
	}
	else
	{
		FQuat	CurrentRotation = TargetEndEffectorTransform.GetRotation();
		FVector WorldOffset = CurrentRotation.RotateVector(LocalOffset);

		FTransform NewTarget = TargetEndEffectorTransform;
		NewTarget.SetLocation(NewTarget.GetLocation() + WorldOffset);
		CommitWorldTarget(NewTarget);
	}

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Moved IK target by local (%.1f, %.1f, %.1f) to world (%.1f, %.1f, %.1f)"),
			LocalOffset.X, LocalOffset.Y, LocalOffset.Z,
			TargetEndEffectorTransform.GetLocation().X,
			TargetEndEffectorTransform.GetLocation().Y,
			TargetEndEffectorTransform.GetLocation().Z);
	}
}

void UKinovaGen3ControllerComponent::RotateEndEffectorTargetBy(const FRotator& DeltaRotation)
{
	const FQuat WorldDelta = DeltaRotation.Quaternion();
	if (TargetFrame == EEndEffectorTargetFrame::Base)
	{
		// Conjugate the world-axis delta into the base frame, then apply to the
		// canonical base-frame target.
		const FQuat BaseRot = GetArmBaseTransform().GetRotation();
		const FQuat BaseFrameDelta = (BaseRot.Inverse() * WorldDelta * BaseRot).GetNormalized();
		FTransform	NewTarget = TargetEndEffectorBaseFrame;
		NewTarget.SetRotation((BaseFrameDelta * NewTarget.GetRotation()).GetNormalized());
		CommitBaseFrameTarget(NewTarget);
	}
	else
	{
		const FQuat UpdatedRotation = (WorldDelta * TargetEndEffectorTransform.GetRotation()).GetNormalized();
		FTransform	NewTarget = TargetEndEffectorTransform;
		NewTarget.SetRotation(UpdatedRotation);
		CommitWorldTarget(NewTarget);
	}

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Rotated IK target by world delta (Pitch=%.2f Yaw=%.2f Roll=%.2f)"),
			DeltaRotation.Pitch, DeltaRotation.Yaw, DeltaRotation.Roll);
	}
}

void UKinovaGen3ControllerComponent::RotateEndEffectorTargetByLocal(const FRotator& LocalDeltaRotation)
{
	const FQuat LocalDelta = LocalDeltaRotation.Quaternion();
	if (TargetFrame == EEndEffectorTargetFrame::Base)
	{
		// EE-local delta composes on the right in any frame — pure base-frame math.
		FTransform NewTarget = TargetEndEffectorBaseFrame;
		NewTarget.SetRotation((NewTarget.GetRotation() * LocalDelta).GetNormalized());
		CommitBaseFrameTarget(NewTarget);
	}
	else
	{
		const FQuat UpdatedRotation = (TargetEndEffectorTransform.GetRotation() * LocalDelta).GetNormalized();
		FTransform	NewTarget = TargetEndEffectorTransform;
		NewTarget.SetRotation(UpdatedRotation);
		CommitWorldTarget(NewTarget);
	}

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[KinovaGen3] Rotated IK target by local delta (Pitch=%.2f Yaw=%.2f Roll=%.2f)"),
			LocalDeltaRotation.Pitch, LocalDeltaRotation.Yaw, LocalDeltaRotation.Roll);
	}
}

void UKinovaGen3ControllerComponent::SnapEndEffectorTargetToCurrentPose()
{
	if (!SkeletalMeshComponent)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot snap IK target: No skeletal mesh component"));
		return;
	}

	if (EndEffectorBoneName == NAME_None)
	{
		UE_LOG(LogTemp, Warning, TEXT("[KinovaGen3] Cannot snap IK target: EndEffectorBoneName is None"));
		return;
	}

	// Commit in the ACTIVE frame (snap must not kick a base-frame teleop target
	// back into world mode — the whole point on a moving base is to re-anchor
	// the target at the current pose and keep riding the vehicle).
	CommitWorldTarget(SkeletalMeshComponent->GetSocketTransform(EndEffectorBoneName, RTS_World));

	// Force the IK seed and smoothed target to resync to this freshly snapped pose.
	bIKSeedInitialized = false;
	bSmoothedIKTargetInitialized = false;
}

void UKinovaGen3ControllerComponent::ApplyEndEffectorTeleopInput(
	const FVector&	LinearInput,
	const FRotator& AngularInput,
	float			DeltaTimeSeconds,
	bool			bInputIsLocalFrame,
	float			LinearSpeedCmPerSecond,
	float			AngularSpeedDegPerSecond)
{
	if (DeltaTimeSeconds <= SMALL_NUMBER)
	{
		return;
	}

	ArmControlMode = EArmControlMode::EndEffectorControl;

	const FVector ClampedLinearInput(
		FMath::Clamp(LinearInput.X, -1.0f, 1.0f),
		FMath::Clamp(LinearInput.Y, -1.0f, 1.0f),
		FMath::Clamp(LinearInput.Z, -1.0f, 1.0f));
	const FRotator ClampedAngularInput(
		FMath::Clamp(AngularInput.Pitch, -1.0f, 1.0f),
		FMath::Clamp(AngularInput.Yaw, -1.0f, 1.0f),
		FMath::Clamp(AngularInput.Roll, -1.0f, 1.0f));

	const FVector  LinearDelta = ClampedLinearInput * FMath::Max(0.0f, LinearSpeedCmPerSecond) * DeltaTimeSeconds;
	const FRotator AngularDelta(
		ClampedAngularInput.Pitch * FMath::Max(0.0f, AngularSpeedDegPerSecond) * DeltaTimeSeconds,
		ClampedAngularInput.Yaw * FMath::Max(0.0f, AngularSpeedDegPerSecond) * DeltaTimeSeconds,
		ClampedAngularInput.Roll * FMath::Max(0.0f, AngularSpeedDegPerSecond) * DeltaTimeSeconds);

	const bool bHasLinearInput = !LinearDelta.IsNearlyZero();
	const bool bHasAngularInput = !AngularDelta.IsNearlyZero();
	if (!bHasLinearInput && !bHasAngularInput)
	{
		return;
	}

	if (bHasLinearInput)
	{
		if (bInputIsLocalFrame)
		{
			MoveEndEffectorTargetByLocal(LinearDelta);
		}
		else
		{
			MoveEndEffectorTargetBy(LinearDelta);
		}
	}

	if (bHasAngularInput)
	{
		if (bInputIsLocalFrame)
		{
			RotateEndEffectorTargetByLocal(AngularDelta);
		}
		else
		{
			RotateEndEffectorTargetBy(AngularDelta);
		}
	}
}

void UKinovaGen3ControllerComponent::UpdateInverseKinematics(float DeltaTime)
{
	if (!SkeletalMeshComponent || Joints.Num() == 0)
		return;

	// Count every solve that actually executes so external diagnostics can detect
	// whether the satisfied-latch in TickComponent has stopped re-solving.
	++IKSolveCount;

	if (bEnableDebugLogging && GFrameCounter % 60 == 0)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[Gen3] *** UpdateInverseKinematics CALLED ***"));
	}

	// Debug: Log joint order once
	static bool bLoggedJointOrder = false;
	if (bEnableDebugLogging && !bLoggedJointOrder)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[Gen3] Joint order (should be base->EE):"));
		for (int32 i = 0; i < Joints.Num(); i++)
		{
			UE_LOG(LogTemp, Verbose, TEXT("  [%d]: %s"), i, *Joints[i].BoneName.ToString());
		}
		bLoggedJointOrder = true;
	}

	// ============================================================================
	// STEP 1: Extract Robot Geometry from Reference Skeleton
	// ============================================================================
	// We extract the robot's link lengths and joint axes from the reference skeleton
	// (bind pose) in a NEUTRAL coordinate frame (identity base).
	// This gives us the robot's pure geometry independent of its world position.

	const FReferenceSkeleton& RefSkeleton = SkeletalMeshComponent->GetSkeletalMeshAsset()->GetRefSkeleton();

	// Helper: Get accumulated reference pose transform from root, starting with identity
	auto GetRefTransform = [&RefSkeleton](int32 BoneIdx) -> FTransform {
		TArray<int32> Chain;
		for (int32 Cur = BoneIdx; Cur != INDEX_NONE; Cur = RefSkeleton.GetParentIndex(Cur))
		{
			Chain.Add(Cur);
		}

		FTransform T = FTransform::Identity; // Neutral base
		for (int32 k = Chain.Num() - 1; k >= 0; --k)
		{
			T = RefSkeleton.GetRefBonePose()[Chain[k]] * T; // Parent-to-world order
		}
		return T;
	};

	// Get reference transforms for all joints
	TArray<FTransform> JointRefTransforms;
	JointRefTransforms.SetNum(Joints.Num());
	for (int32 i = 0; i < Joints.Num(); i++)
	{
		int32 BoneIdx = SkeletalMeshComponent->GetBoneIndex(Joints[i].BoneName);
		if (BoneIdx == INDEX_NONE)
			return;
		JointRefTransforms[i] = GetRefTransform(BoneIdx);
	}

	// Get base reference transform (parent of first joint)
	FTransform BaseRefTransform = FTransform::Identity;
	FName	   FirstJointParent = NAME_None;
	if (Joints.Num() > 0 && Joints[0].BoneName != NAME_None)
	{
		FirstJointParent = SkeletalMeshComponent->GetParentBone(Joints[0].BoneName);
		if (FirstJointParent != NAME_None)
		{
			int32 ParentIdx = SkeletalMeshComponent->GetBoneIndex(FirstJointParent);
			if (ParentIdx != INDEX_NONE)
			{
				BaseRefTransform = GetRefTransform(ParentIdx);

				if (bEnableDebugLogging)
				{
					FVector	 BaseLoc = BaseRefTransform.GetLocation();
					FRotator BaseRot = BaseRefTransform.Rotator();
					UE_LOG(LogTemp, Verbose, TEXT("[Gen3] BaseRef '%s': Loc=(%.1f, %.1f, %.1f) Rot=(P:%.1f, Y:%.1f, R:%.1f)"),
						*FirstJointParent.ToString(), BaseLoc.X, BaseLoc.Y, BaseLoc.Z,
						BaseRot.Pitch, BaseRot.Yaw, BaseRot.Roll);
				}
			}
		}
	}

	// ============================================================================
	// STEP 2 & 3: Compute Joint Local Transforms and Axes from Constraint Frames
	// ============================================================================
	// Both local transforms and rotation axes are derived from the physics
	// constraint Frame1/Frame2, handling the swapped bone ordering (CB1=child,
	// CB2=parent) found on the Kinova Gen3:
	//
	// For swapped constraints:
	//   CRest.Rot = (Frame1⁻¹ * Frame2).Rot  (parent body → child body at rest)
	//   AxisLocal = Frame2.Rot * e            (axis from parent-side frame)
	//
	// For normal constraints:
	//   CRest.Rot = (Frame2⁻¹ * Frame1).Rot
	//   AxisLocal = Frame1.Rot * e
	//
	// BoneRef.Pos is in the parent BONE frame, but FK uses body-frame rotations,
	// so positions are corrected using a body-to-bone rotation accumulator.
	// This ensures the FK chain exactly matches physics body transforms at any
	// joint configuration — no runtime calibration needed.

	TArray<FTransform> JointLocalTransforms;
	JointLocalTransforms.SetNum(Joints.Num());

	if (bFKLocalTransformsCalibrated)
	{
		// Use cached transforms computed on first tick
		JointLocalTransforms = CachedJointLocalTransforms;
	}
	else
	{
		CachedJointAxesLocal.SetNum(Joints.Num());

		// Body-to-bone rotation accumulator: tracks R_btob = Body^-1 * Bone at
		// each joint's parent.  BoneRef.Pos is in the parent BONE frame, but the
		// FK chain uses body-frame rotations (CRest.Rot), so positions must be
		// expressed in the parent BODY frame.  At the base, body ≈ bone (0.02°).
		FQuat BodyToBoneAccum = FQuat::Identity;

		for (int32 i = 0; i < Joints.Num(); i++)
		{
			int32	   BoneIdx = SkeletalMeshComponent->GetBoneIndex(Joints[i].BoneName);
			FTransform BoneRef = RefSkeleton.GetRefBonePose()[BoneIdx];

			FName				 ConstraintToUse = Joints[i].ConstraintName != NAME_None ? Joints[i].ConstraintName : Joints[i].BoneName;
			FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);

			if (!Constraint)
			{
				JointLocalTransforms[i] = BoneRef;
				CachedJointAxesLocal[i] = FVector::XAxisVector;
				BodyToBoneAccum = BoneRef.GetRotation().Inverse() * BodyToBoneAccum * BoneRef.GetRotation();
				continue;
			}

			FTransform Frame1 = Constraint->GetRefFrame(EConstraintFrame::Frame1);
			FTransform Frame2 = Constraint->GetRefFrame(EConstraintFrame::Frame2);

			bool bSwapped = Joints[i].bConstraintBonesReversed;

			// CRest: the rest-pose rotation from parent body to child body.
			// When CB1=child (bSwapped=true): Body1=child, Frame1 on child, Frame2 on parent
			//   CRest = Frame1⁻¹ * Frame2 (parent body frame → child body frame)
			// When CB1=parent (bSwapped=false): Body1=parent, Frame1 on parent, Frame2 on child
			//   CRest = Frame2⁻¹ * Frame1
			FTransform ConstraintRest = bSwapped
				? Frame1.Inverse() * Frame2
				: Frame2.Inverse() * Frame1;

			// Unit axis in constraint frame (Swing1=Z, Swing2=Y, Twist=X)
			FVector AxisInFrame;
			switch (Joints[i].ControlledAxis)
			{
				case EConstraintAxis::Swing1:
					AxisInFrame = FVector::ZAxisVector;
					break;
				case EConstraintAxis::Swing2:
					AxisInFrame = FVector::YAxisVector;
					break;
				case EConstraintAxis::Twist:
				default:
					AxisInFrame = FVector::XAxisVector;
					break;
			}

			// Axis in parent body frame: from the parent-side constraint frame.
			// Normal:  Frame1 is on parent → AxisLocal = Frame1.Rot * e
			// Swapped: Frame2 is on parent → AxisLocal = Frame2.Rot * e
			FVector AxisLocal = bSwapped
				? Frame2.GetRotation().RotateVector(AxisInFrame)
				: Frame1.GetRotation().RotateVector(AxisInFrame);
			CachedJointAxesLocal[i] = AxisLocal;

			// Position: rotate BoneRef.Pos from parent bone frame to parent body frame
			// using the accumulated body-to-bone transform.
			FVector CorrectedPos = BodyToBoneAccum.RotateVector(BoneRef.GetLocation());

			JointLocalTransforms[i] = FTransform(ConstraintRest.GetRotation(), CorrectedPos);

			if (bEnableDebugLogging)
			{
				float RotDiff = FMath::RadiansToDegrees(
					(ConstraintRest.GetRotation() * BoneRef.GetRotation().Inverse()).GetAngle());

				UE_LOG(LogTemp, Warning, TEXT("[Gen3] J%d Reversed=%d AngleSign=%.0f CRest_vs_BoneRef=%.2f° AxisLocal=(%.3f,%.3f,%.3f) BoneRefPos=(%.2f,%.2f,%.2f) CorrPos=(%.2f,%.2f,%.2f)"),
					i, bSwapped ? 1 : 0, Joints[i].ConstraintAngleSign, RotDiff,
					AxisLocal.X, AxisLocal.Y, AxisLocal.Z,
					BoneRef.GetLocation().X, BoneRef.GetLocation().Y, BoneRef.GetLocation().Z,
					CorrectedPos.X, CorrectedPos.Y, CorrectedPos.Z);
			}

			// Update body-to-bone accumulator for next joint:
			// R_btob(i) = CRest(i).Rot⁻¹ * R_btob(parent) * BoneRef(i).Rot
			BodyToBoneAccum = ConstraintRest.GetRotation().Inverse() * BodyToBoneAccum * BoneRef.GetRotation();
		} // end for loop in STEP 2+3

		// Transforms are derived purely from constraint/skeleton rest data — cache immediately
		CachedJointLocalTransforms = JointLocalTransforms;
		bFKLocalTransformsCalibrated = true;
	} // end else (!bFKLocalTransformsCalibrated)

	TArray<FVector> JointAxesLocal = CachedJointAxesLocal;

	// Axes are now pre-computed at initialization and cached!
	// Just log them if debug is enabled
	if (bEnableDebugLogging)
	{
		for (int32 i = 0; i < FMath::Min(7, JointAxesLocal.Num()); i++)
		{
			UE_LOG(LogTemp, Verbose, TEXT("[Gen3] J%d AxisJoint (cached): (%.3f, %.3f, %.3f)"),
				i, JointAxesLocal[i].X, JointAxesLocal[i].Y, JointAxesLocal[i].Z);
		}
	}

	// ============================================================================
	// STEP 4: Compute End Effector Offset
	// ============================================================================

	FTransform EndEffectorOffset = FTransform::Identity;
	if (EndEffectorBoneName != NAME_None)
	{
		int32 EEBoneIdx = SkeletalMeshComponent->GetBoneIndex(EndEffectorBoneName);

		if (bEnableDebugLogging)
		{
			UE_LOG(LogTemp, Verbose, TEXT("[Gen3] EE '%s': IsBone=%d"), *EndEffectorBoneName.ToString(), EEBoneIdx != INDEX_NONE);
		}

		if (EEBoneIdx != INDEX_NONE)
		{
			// It's a bone - compute offset from last joint to EE in reference skeleton
			FTransform LastJointRef = JointRefTransforms.Last();
			FTransform EERefWorld = GetRefTransform(EEBoneIdx);
			EndEffectorOffset = EERefWorld.GetRelativeTransform(LastJointRef);

			if (bEnableDebugLogging)
			{
				UE_LOG(LogTemp, Verbose, TEXT("[Gen3]   LastJoint ref: Loc=(%.1f, %.1f, %.1f)"),
					LastJointRef.GetLocation().X, LastJointRef.GetLocation().Y, LastJointRef.GetLocation().Z);
				UE_LOG(LogTemp, Verbose, TEXT("[Gen3]   EE ref: Loc=(%.1f, %.1f, %.1f)"),
					EERefWorld.GetLocation().X, EERefWorld.GetLocation().Y, EERefWorld.GetLocation().Z);
				UE_LOG(LogTemp, Verbose, TEXT("[Gen3]   EE Offset: Loc=(%.1f, %.1f, %.1f) Rot=(%.1f, %.1f, %.1f)"),
					EndEffectorOffset.GetLocation().X, EndEffectorOffset.GetLocation().Y, EndEffectorOffset.GetLocation().Z,
					EndEffectorOffset.Rotator().Pitch, EndEffectorOffset.Rotator().Yaw, EndEffectorOffset.Rotator().Roll);
			}
		}
		else
		{
			// It's a socket - use socket's local transform relative to LAST JOINT
			USkeletalMeshSocket const* Socket = SkeletalMeshComponent->GetSkeletalMeshAsset()->FindSocket(EndEffectorBoneName);
			if (Socket)
			{
				FName LastJointBoneName = Joints.Last().BoneName;

				// Check if socket parent matches last joint
				if (Socket->BoneName == LastJointBoneName)
				{
					// Socket attached to last joint - build transform the same way Unreal does for sockets
					// Sockets apply: Rotation first, then Translation in the LOCAL (rotated) space
					FQuat	SocketQuat = FQuat(Socket->RelativeRotation);
					FVector SocketScale = Socket->RelativeScale;

					// Create transform: rotation + scale, then translation
					EndEffectorOffset = FTransform(SocketQuat, FVector::ZeroVector, SocketScale);
					EndEffectorOffset.SetTranslation(Socket->RelativeLocation);

					if (bEnableDebugLogging)
					{
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Socket parent matches last joint: '%s'"), *Socket->BoneName.ToString());
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Socket RelativeLocation: (%.2f, %.2f, %.2f)"),
							Socket->RelativeLocation.X, Socket->RelativeLocation.Y, Socket->RelativeLocation.Z);
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Socket RelativeRotation: (%.2f, %.2f, %.2f)"),
							Socket->RelativeRotation.Pitch, Socket->RelativeRotation.Yaw, Socket->RelativeRotation.Roll);

						// Test: compare FK-computed EE position vs actual socket position (pre-calibration)
						// Note: uses previous tick's calibrated transforms; post-calibration accuracy shown in FK Model Validation below
						FTransform TestBaseTransform = SkeletalMeshComponent->GetComponentTransform();
						if (FirstJointParent != NAME_None)
						{
							FBodyInstance* TestBaseBody = SkeletalMeshComponent->GetBodyInstance(FirstJointParent);
							if (TestBaseBody)
							{
								TestBaseTransform = TestBaseBody->GetUnrealWorldTransform();
							}
							else
							{
								TestBaseTransform = SkeletalMeshComponent->GetSocketTransform(FirstJointParent, RTS_World);
							}
						}
						TArray<float> TestAngles;
						TestAngles.SetNum(Joints.Num());
						for (int32 ti = 0; ti < Joints.Num(); ti++)
						{
							TestAngles[ti] = Joints[ti].CurrentAngle;
						}
						FTransform FKLastJointTest = URammsIKLibrary::ComputeForwardKinematics(
							TestBaseTransform, TestAngles, JointLocalTransforms, JointAxesLocal, FTransform::Identity, false);
						FTransform FKSocketTest = EndEffectorOffset * FKLastJointTest;
						FTransform ActualSocketTest = SkeletalMeshComponent->GetSocketTransform(EndEffectorBoneName, RTS_World);
						float	   TestError = FVector::Dist(FKSocketTest.GetLocation(), ActualSocketTest.GetLocation());
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Test FK socket (pre-calib): (%.2f, %.2f, %.2f)"),
							FKSocketTest.GetLocation().X, FKSocketTest.GetLocation().Y, FKSocketTest.GetLocation().Z);
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Test Actual socket: (%.2f, %.2f, %.2f)"),
							ActualSocketTest.GetLocation().X, ActualSocketTest.GetLocation().Y, ActualSocketTest.GetLocation().Z);
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Test error: %.2f cm"), TestError);
					}
				}
				else
				{
					// Socket attached to different bone - need to compute offset from last joint to socket in REFERENCE POSE
					// RefSkeleton already declared earlier in the function

					// Get reference pose transform for socket's parent bone
					int32	   SocketParentBoneIdx = SkeletalMeshComponent->GetBoneIndex(Socket->BoneName);
					FTransform SocketParentRefWorld = GetRefTransform(SocketParentBoneIdx);

					// Apply socket's relative transform to get socket's reference world position
					FQuat	   SocketRelativeQuat = FQuat(Socket->RelativeRotation);
					FTransform SocketRelativeTransform(SocketRelativeQuat, Socket->RelativeLocation, Socket->RelativeScale);
					FTransform SocketRefWorld = SocketRelativeTransform * SocketParentRefWorld;

					// Get last joint's reference pose
					FTransform LastJointRef = JointRefTransforms.Last();

					// Compute offset from last joint to socket in reference pose
					EndEffectorOffset = SocketRefWorld.GetRelativeTransform(LastJointRef);

					if (bEnableDebugLogging)
					{
						UE_LOG(LogTemp, Warning, TEXT("[Gen3]   Socket parent '%s' (idx %d) != last joint '%s' - computing offset from reference pose"),
							*Socket->BoneName.ToString(), SocketParentBoneIdx, *LastJointBoneName.ToString());
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Socket parent ref world: Loc=(%.2f, %.2f, %.2f)"),
							SocketParentRefWorld.GetLocation().X, SocketParentRefWorld.GetLocation().Y, SocketParentRefWorld.GetLocation().Z);
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Socket ref world: Loc=(%.2f, %.2f, %.2f)"),
							SocketRefWorld.GetLocation().X, SocketRefWorld.GetLocation().Y, SocketRefWorld.GetLocation().Z);
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Last joint ref: Loc=(%.2f, %.2f, %.2f)"),
							LastJointRef.GetLocation().X, LastJointRef.GetLocation().Y, LastJointRef.GetLocation().Z);
						UE_LOG(LogTemp, Log, TEXT("[Gen3]   Computed offset: Loc=(%.2f, %.2f, %.2f) Rot=(%.2f, %.2f, %.2f)"),
							EndEffectorOffset.GetLocation().X, EndEffectorOffset.GetLocation().Y, EndEffectorOffset.GetLocation().Z,
							EndEffectorOffset.Rotator().Pitch, EndEffectorOffset.Rotator().Yaw, EndEffectorOffset.Rotator().Roll);
					}
				}
			}
		}

		if (bEnableDebugLogging)
		{
			FVector	 EEOffset = EndEffectorOffset.GetLocation();
			FRotator EERot = EndEffectorOffset.Rotator();
			UE_LOG(LogTemp, Verbose, TEXT("[Gen3] EE offset (final): Loc=(%.1f, %.1f, %.1f) Rot=(%.1f, %.1f, %.1f)"),
				EEOffset.X, EEOffset.Y, EEOffset.Z, EERot.Pitch, EERot.Yaw, EERot.Roll);
		}
	}

	// Cache for use by diagnostic functions
	CachedEndEffectorOffset = EndEffectorOffset;
	CachedJointAxesLocal = JointAxesLocal;

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Log, TEXT("[Gen3] EndEffectorOffset being used: Loc=(%.2f, %.2f, %.2f) Rot=(%.2f, %.2f, %.2f)"),
			EndEffectorOffset.GetLocation().X, EndEffectorOffset.GetLocation().Y, EndEffectorOffset.GetLocation().Z,
			EndEffectorOffset.Rotator().Pitch, EndEffectorOffset.Rotator().Yaw, EndEffectorOffset.Rotator().Roll);
	}

	// ============================================================================
	// STEP 5: Get Current State
	// ============================================================================

	// Get CURRENT base transform (where robot actually is now)
	// Use BODY transform (not bone/socket transform) because the FK chain tracks
	// body rotations via CRest.Rot. If there's a body-to-bone rotation offset on
	// the base bone, using the bone transform would cause accumulated FK rotation error.
	// GetArmBaseTransform implements exactly this chain and is the same frame the
	// base-relative target APIs use, so target and solve stay consistent on a
	// moving base.
	const FTransform BaseTransform = GetArmBaseTransform();

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[Gen3] BaseRefTransform: Loc=(%.1f, %.1f, %.1f) Rot=(%.1f, %.1f, %.1f)"),
			BaseRefTransform.GetLocation().X, BaseRefTransform.GetLocation().Y, BaseRefTransform.GetLocation().Z,
			BaseRefTransform.Rotator().Pitch, BaseRefTransform.Rotator().Yaw, BaseRefTransform.Rotator().Roll);
		UE_LOG(LogTemp, Verbose, TEXT("[Gen3] BaseTransform (current): Loc=(%.1f, %.1f, %.1f) Rot=(%.1f, %.1f, %.1f)"),
			BaseTransform.GetLocation().X, BaseTransform.GetLocation().Y, BaseTransform.GetLocation().Z,
			BaseTransform.Rotator().Pitch, BaseTransform.Rotator().Yaw, BaseTransform.Rotator().Roll);
	}

	// ============================================================================
	// STEP 5b: One-time FK chain validation (deferred 2 ticks for physics settle)
	// ============================================================================
	// Validates the FK chain against actual physics body positions at startup.
	// No calibration — transforms are derived from constraint/skeleton rest data.
	if (bEnableDebugLogging && FKCalibrationTickCounter < 3)
	{
		FKCalibrationTickCounter++;
		if (FKCalibrationTickCounter == 3)
		{
			UE_LOG(LogTemp, Warning, TEXT("[Gen3] === FK CHAIN VALIDATION (tick %d) ==="), FKCalibrationTickCounter);

			// DIAGNOSTIC: Compare CRest derivation methods
			// Method A: from constraint frames (what we use)
			// Method B: from actual body transforms at runtime
			UE_LOG(LogTemp, Warning, TEXT("[Gen3] --- CRest DERIVATION COMPARISON ---"));
			for (int32 i = 0; i < Joints.Num(); i++)
			{
				FName				 ConstraintToUse = Joints[i].ConstraintName != NAME_None ? Joints[i].ConstraintName : Joints[i].BoneName;
				FConstraintInstance* C = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);
				if (!C)
					continue;

				bool	   bSwapped = Joints[i].bConstraintBonesReversed;
				FTransform F1 = C->GetRefFrame(EConstraintFrame::Frame1);
				FTransform F2 = C->GetRefFrame(EConstraintFrame::Frame2);

				// Method A: CRest from constraint frames
				FTransform CRestATrans = bSwapped
					? (F1.Inverse() * F2)
					: (F2.Inverse() * F1);
				FQuat	   CRestA = CRestATrans.GetRotation();

				// Method B: CRest from actual body transforms
				FBodyInstance* ChildBody = SkeletalMeshComponent->GetBodyInstance(Joints[i].BoneName);
				FName		   ParentBoneName = SkeletalMeshComponent->GetParentBone(Joints[i].BoneName);
				FBodyInstance* ParentBody = (ParentBoneName != NAME_None) ? SkeletalMeshComponent->GetBodyInstance(ParentBoneName) : nullptr;

				FQuat CRestB = FQuat::Identity;
				FQuat ParentBodyQ = FQuat::Identity;
				FQuat ChildBodyQ = FQuat::Identity;
				FQuat ChildBoneQ = FQuat::Identity;
				if (ChildBody && ParentBody)
				{
					ParentBodyQ = ParentBody->GetUnrealWorldTransform().GetRotation();
					ChildBodyQ = ChildBody->GetUnrealWorldTransform().GetRotation();
					ChildBoneQ = SkeletalMeshComponent->GetSocketTransform(Joints[i].BoneName, RTS_World).GetRotation();
					CRestB = ParentBodyQ.Inverse() * ChildBodyQ;
				}

				float AB_Diff = FMath::RadiansToDegrees((CRestA * CRestB.Inverse()).GetAngle());
				float BodyBoneDiff = FMath::RadiansToDegrees((ChildBodyQ * ChildBoneQ.Inverse()).GetAngle());

				// Also compute Frame1 and Frame2 in world space via their respective bodies
				FQuat F1_World = FQuat::Identity;
				FQuat F2_World = FQuat::Identity;
				if (bSwapped && ChildBody && ParentBody)
				{
					// Swapped: F1 on child body, F2 on parent body
					F1_World = ChildBodyQ * F1.GetRotation();
					F2_World = ParentBodyQ * F2.GetRotation();
				}
				else if (ParentBody && ChildBody)
				{
					// Normal: F1 on parent body, F2 on child body
					F1_World = ParentBodyQ * F1.GetRotation();
					F2_World = ChildBodyQ * F2.GetRotation();
				}
				float F1F2_WorldDiff = FMath::RadiansToDegrees((F1_World * F2_World.Inverse()).GetAngle());

				UE_LOG(LogTemp, Warning, TEXT("[Gen3] J%d CRestA=(%.4f,%.4f,%.4f,%.4f) CRestB=(%.4f,%.4f,%.4f,%.4f) A_vs_B=%.2f° BodyVsBone=%.2f° F1F2World=%.2f° CB1=%s CB2=%s"),
					i,
					CRestA.X, CRestA.Y, CRestA.Z, CRestA.W,
					CRestB.X, CRestB.Y, CRestB.Z, CRestB.W,
					AB_Diff, BodyBoneDiff, F1F2_WorldDiff,
					*C->ConstraintBone1.ToString(), *C->ConstraintBone2.ToString());

				// Log the actual axis comparison in world space
				FVector AxisInFrame;
				switch (Joints[i].ControlledAxis)
				{
					case EConstraintAxis::Swing1:
						AxisInFrame = FVector::ZAxisVector;
						break;
					case EConstraintAxis::Swing2:
						AxisInFrame = FVector::YAxisVector;
						break;
					default:
						AxisInFrame = FVector::XAxisVector;
						break;
				}
				FVector AxisViaF1 = F1.GetRotation().RotateVector(AxisInFrame);
				FVector AxisViaF2 = F2.GetRotation().RotateVector(AxisInFrame);
				// Axis in world via parent body
				FVector AxisF2_World = ParentBody ? ParentBodyQ.RotateVector(AxisViaF2) : FVector::ZeroVector;
				// Axis in world via child body (Frame1 is on child for swapped)
				FVector AxisF1_World = ChildBody ? ChildBodyQ.RotateVector(AxisViaF1) : FVector::ZeroVector;

				UE_LOG(LogTemp, Warning, TEXT("[Gen3] J%d F1local=(%.3f,%.3f,%.3f,%.3f) F2local=(%.3f,%.3f,%.3f,%.3f) AxisF1=(%.3f,%.3f,%.3f) AxisF2=(%.3f,%.3f,%.3f) F1dot=%.4f AxisF1W=(%.3f,%.3f,%.3f) AxisF2W=(%.3f,%.3f,%.3f) WDot=%.4f"),
					i,
					F1.GetRotation().X, F1.GetRotation().Y, F1.GetRotation().Z, F1.GetRotation().W,
					F2.GetRotation().X, F2.GetRotation().Y, F2.GetRotation().Z, F2.GetRotation().W,
					AxisViaF1.X, AxisViaF1.Y, AxisViaF1.Z,
					AxisViaF2.X, AxisViaF2.Y, AxisViaF2.Z,
					FVector::DotProduct(AxisViaF1, AxisViaF2),
					AxisF1_World.X, AxisF1_World.Y, AxisF1_World.Z,
					AxisF2_World.X, AxisF2_World.Y, AxisF2_World.Z,
					FVector::DotProduct(AxisF1_World, AxisF2_World));
			}

			// FK chain walk with body rotation comparison
			UE_LOG(LogTemp, Warning, TEXT("[Gen3] --- FK CHAIN WALK vs BODY ---"));
			FTransform T = BaseTransform;
			for (int32 i = 0; i < Joints.Num(); i++)
			{
				FVector AxisW = T.TransformVectorNoScale(JointAxesLocal[i]);

				// FK rotation BEFORE joint angle (after CRest advance)
				FTransform T_pre = JointLocalTransforms[i] * T;
				FQuat	   FK_PreAngle = T_pre.GetRotation();

				// FK rotation AFTER joint angle
				float AngleRad = FMath::DegreesToRadians(Joints[i].CurrentAngle);
				FQuat R_joint(AxisW, AngleRad);
				FQuat FK_PostAngle = (R_joint * FK_PreAngle).GetNormalized();

				// Actual body rotation
				FBodyInstance* JointBody = SkeletalMeshComponent->GetBodyInstance(Joints[i].BoneName);
				FQuat		   ActBodyQ = JointBody ? JointBody->GetUnrealWorldTransform().GetRotation() : FQuat::Identity;
				FTransform	   ActualBoneTransform = SkeletalMeshComponent->GetSocketTransform(Joints[i].BoneName, RTS_World);
				FQuat		   ActBoneQ = ActualBoneTransform.GetRotation();

				float PreVsBody = FMath::RadiansToDegrees((FK_PreAngle * ActBodyQ.Inverse()).GetAngle());
				float PostVsBody = FMath::RadiansToDegrees((FK_PostAngle * ActBodyQ.Inverse()).GetAngle());
				float BodyVsBone = FMath::RadiansToDegrees((ActBodyQ * ActBoneQ.Inverse()).GetAngle());
				float PosErr = FVector::Dist(T_pre.GetLocation(), ActualBoneTransform.GetLocation());
				float BodyPosErr = JointBody ? FVector::Dist(T_pre.GetLocation(), JointBody->GetUnrealWorldTransform().GetLocation()) : -1.0f;

				UE_LOG(LogTemp, Warning, TEXT("[Gen3] J%d PreVsBody=%.1f° PostVsBody=%.1f° BodyVsBone=%.1f° BonePosErr=%.2fcm BodyPosErr=%.2fcm Angle=%.1f°"),
					i, PreVsBody, PostVsBody, BodyVsBone, PosErr, BodyPosErr, Joints[i].CurrentAngle);

				UE_LOG(LogTemp, Warning, TEXT("[Gen3] J%d FKpre=(%.4f,%.4f,%.4f,%.4f) FKpost=(%.4f,%.4f,%.4f,%.4f) Body=(%.4f,%.4f,%.4f,%.4f) Bone=(%.4f,%.4f,%.4f,%.4f)"),
					i,
					FK_PreAngle.X, FK_PreAngle.Y, FK_PreAngle.Z, FK_PreAngle.W,
					FK_PostAngle.X, FK_PostAngle.Y, FK_PostAngle.Z, FK_PostAngle.W,
					ActBodyQ.X, ActBodyQ.Y, ActBodyQ.Z, ActBodyQ.W,
					ActBoneQ.X, ActBoneQ.Y, ActBoneQ.Z, ActBoneQ.W);

				// Update T for next joint
				T = T_pre;
				T.SetRotation(FK_PostAngle);
			}
			FTransform FK_EE_Val = EndEffectorOffset * T;
			FTransform ActualEE_Val = SkeletalMeshComponent->GetSocketTransform(EndEffectorBoneName, RTS_World);
			float	   EEErr = FVector::Dist(FK_EE_Val.GetLocation(), ActualEE_Val.GetLocation());
			UE_LOG(LogTemp, Warning, TEXT("[Gen3] FK EE=(%.2f,%.2f,%.2f) ActEE=(%.2f,%.2f,%.2f) EEErr=%.2fcm"),
				FK_EE_Val.GetLocation().X, FK_EE_Val.GetLocation().Y, FK_EE_Val.GetLocation().Z,
				ActualEE_Val.GetLocation().X, ActualEE_Val.GetLocation().Y, ActualEE_Val.GetLocation().Z,
				EEErr);
		}
	}

	// All solvers use the same bone-derived kinematic chain
	const TArray<FTransform>& JointLocalTransformsForSolver = JointLocalTransforms;
	const TArray<FVector>&	  JointAxesLocalForSolver = JointAxesLocal;
	const FTransform&		  EndEffectorOffsetForSolver = EndEffectorOffset;

	// Get current joint angles (in degrees)
	TArray<float>	  CurrentAngles;
	TArray<FVector2D> JointLimits;
	CurrentAngles.SetNum(Joints.Num());
	JointLimits.SetNum(Joints.Num());

	for (int32 i = 0; i < Joints.Num(); i++)
	{
		CurrentAngles[i] = Joints[i].CurrentAngle;
		JointLimits[i] = FVector2D(Joints[i].MinAngleLimit, Joints[i].MaxAngleLimit);
	}

	// Open-loop IK seed: use the last COMMANDED joint solution as the solver seed instead of the
	// measured angle (CurrentAngles). Measured angles carry physics drive ripple; feeding them back
	// makes the DLS solution wander every tick -> high-frequency jitter. Resync per-joint to the
	// measured value on first solve, and pull any joint whose seed has diverged too far (arm blocked).
	if (IKSeedAngles.Num() != Joints.Num() || !bIKSeedInitialized)
	{
		IKSeedAngles.SetNum(Joints.Num());
		for (int32 i = 0; i < Joints.Num(); i++)
		{
			IKSeedAngles[i] = CurrentAngles[i];
		}
		bIKSeedInitialized = true;
	}
	else if (IKSeedResyncDivergenceDeg > 0.0f)
	{
		for (int32 i = 0; i < Joints.Num(); i++)
		{
			if (FMath::Abs(FMath::FindDeltaAngleDegrees(IKSeedAngles[i], CurrentAngles[i])) > IKSeedResyncDivergenceDeg)
			{
				IKSeedAngles[i] = CurrentAngles[i];
			}
		}
	}
	TArray<float> SeedAngles = IKSeedAngles;

	// NOTE: CurrentAngles are the MEASURED constraint angles (populated from Joints[i].CurrentAngle),
	// not IK target angles. The DLS solver is seeded from SeedAngles (the open-loop commanded solution
	// built above), NOT from these — CurrentAngles are used only for the seed resync/divergence check
	// and for the FK validation below, which reads actual angles from the constraints.

	// ============================================================================
	// STEP 7: Solve IK Using Bone Transforms (bypasses FK coordinate frame issues)
	// ============================================================================

	// Get current bone world transforms
	TArray<FTransform> CurrentBoneTransforms;
	CurrentBoneTransforms.SetNum(Joints.Num());
	for (int32 i = 0; i < Joints.Num(); i++)
	{
		// Use bone name to get world transform
		// CurrentBoneTransforms[i] = SkeletalMeshComponent->GetSocketTransform(Joints[i].BoneName, RTS_World);

		const int32 BoneIdx = SkeletalMeshComponent->GetBoneIndex(Joints[i].BoneName);
		if (BoneIdx != INDEX_NONE)
		{
			const FTransform BoneCS = SkeletalMeshComponent->GetBoneTransform(BoneIdx);			// component space
			CurrentBoneTransforms[i] = BoneCS * SkeletalMeshComponent->GetComponentTransform(); // world
		}
		else
		{
			CurrentBoneTransforms[i] = FTransform::Identity; // keep deterministic
		}

		// // OR
		// const int32 BoneIdx = SkeletalMeshComponent->GetBoneIndex(Joints[i].BoneName);
		// FTransform BoneCS = SkeletalMeshComponent->GetBoneTransform(BoneIdx); // component space
		// CurrentBoneTransforms[i] = BoneCS * SkeletalMeshComponent->GetComponentTransform();
	}

	// Compute joint axes in world space from current bone orientations
	// Axes are stored in parent frame, so use parent bone's current orientation
	TArray<FVector> JointAxesWorld;
	JointAxesWorld.SetNum(Joints.Num());
	for (int32 i = 0; i < Joints.Num(); i++)
	{
		// Axis is in parent frame: use parent bone's current world orientation
		FTransform ParentBoneTransform = (i == 0) ? BaseTransform : CurrentBoneTransforms[i - 1];
		JointAxesWorld[i] = ParentBoneTransform.GetRotation().RotateVector(JointAxesLocal[i]).GetSafeNormal();

		if (JointAxesWorld[i].IsNearlyZero())
		{
			// Fallback to something stable rather than injecting zeros into the Jacobian
			JointAxesWorld[i] = FVector::XAxisVector;
		}
	}

	// Convert bool mask -> float weights expected by IK library
	const bool		bDoPos = (TaskSpaceMask.Num() > 0) ? TaskSpaceMask[0] : true;
	const bool		bDoRot = (TaskSpaceMask.Num() > 1) ? TaskSpaceMask[1] : true;
	const FVector2D TaskMaskWeights(bDoPos ? 1.0f : 0.0f, bDoRot ? 1.0f : 0.0f);

	const float StepClipDeg = FMath::RadiansToDegrees(IKStepClip);

	// Solve in the target's ACTIVE frame. For a base-frame target the entire solve
	// runs relative to the base body (identity base, base-frame target): the joint
	// solution is then mathematically independent of base motion — driving the
	// vehicle cannot perturb the commanded joint angles, which removes end-effector
	// lag while driving AND stops per-tick joint-target churn from pumping drive
	// torques into the chassis (the world round-trip only cancels if every base
	// read is perfectly consistent; solving in the base frame removes the
	// cancellation requirement entirely). World / TargetActor targets still solve
	// in world space, where chasing a fixed world pose from a moving base is the
	// intended behavior.
	const bool bSolveInBaseFrame = (TargetFrame == EEndEffectorTargetFrame::Base) && !(IsValid(TargetActor));
	const bool bUseSmoothedTarget = (TargetSmoothingSpeed > 0.0f && bSmoothedIKTargetInitialized);
	const FTransform SolveBase = bSolveInBaseFrame ? FTransform::Identity : BaseTransform;
	const FTransform SolveTarget = bSolveInBaseFrame
		? (bUseSmoothedTarget ? SmoothedIKTargetBase : TargetEndEffectorBaseFrame)
		: (bUseSmoothedTarget ? SmoothedIKTarget : TargetEndEffectorTransform);

	FIKSolveResult IKResult;

	// Each solve converges well inside the on-target tolerances (see
	// IKConvergencePositionTolerance).
	const float SolvePosTol = FMath::Min(IKConvergencePositionTolerance, IKPositionTolerance);
	const float SolveRotTol = FMath::Min(IKConvergenceRotationTolerance, IKRotationTolerance);
	if (IKSolverType == EIKSolverType::FABRIK)
	{
		// Use FABRIK solver with hard joint limits
		IKResult = URammsIKLibrary::SolveIK_FABRIK(
			SolveBase,
			SeedAngles,
			JointLocalTransformsForSolver,
			JointAxesLocalForSolver,
			JointLimits,
			EndEffectorOffsetForSolver,
			SolveTarget,
			TaskSpaceMask,
			FABRIKMaxIterations,
			FABRIKPositionTolerance,
			IKRotationTolerance,
			FABRIKAngleGain,
			FABRIKMaxAngleStepDeg,
			FABRIKLimitEscapeDeg,
			FABRIKOrientationIterations,
			FABRIKOrientationGain);
	}
	else if (IKSolverType == EIKSolverType::CCD)
	{
		IKResult = URammsIKLibrary::SolveIK_CCD(
			SolveBase,
			SeedAngles,
			JointLocalTransformsForSolver,
			JointAxesLocalForSolver,
			JointLimits,
			EndEffectorOffsetForSolver,
			SolveTarget,
			TaskSpaceMask,
			CCDMaxIterations,
			SolvePosTol,
			SolveRotTol,
			CCDPositionGain,
			CCDOrientationGain,
			CCDMaxAngleStepDeg);
	}
	else
	{
		// Use DLS solver (original)
		IKResult = URammsIKLibrary::SolveIK_FKChain(
			SolveBase,
			SeedAngles,
			JointLocalTransforms,
			JointAxesLocal,
			EndEffectorOffset,
			SolveTarget,
			JointLimits,
			TaskSpaceMask,
			JointWeights,
			bEnableNullSpaceOptimization,
			NullSpaceGain,
			NullSpaceBias,
			IKDampingFactor,
			StepClipDeg,
			MaxIKIterations,
			SolvePosTol,
			SolveRotTol);
	}

	// Rate-limit the commanded solution against the previous one (see
	// MaxIKSolutionSpeedDegPerSecond). The seed advances to the CLAMPED value so
	// commanded target and solver seed stay coherent: the next solve continues
	// from what was actually commanded and converges over multiple ticks.
	const float MaxSolutionStepDeg = (MaxIKSolutionSpeedDegPerSecond > 0.0f && DeltaTime > 0.0f)
		? MaxIKSolutionSpeedDegPerSecond * DeltaTime
		: 0.0f;
	for (int32 i = 0; i < FMath::Min(IKResult.JointAngles.Num(), Joints.Num()); i++)
	{
		float NewAngle = IKResult.JointAngles[i];
		if (MaxSolutionStepDeg > 0.0f && i < SeedAngles.Num())
		{
			const float Delta = FMath::FindDeltaAngleDegrees(SeedAngles[i], NewAngle);
			NewAngle = SeedAngles[i] + FMath::Clamp(Delta, -MaxSolutionStepDeg, MaxSolutionStepDeg);
		}
		Joints[i].TargetAngle = NewAngle;
		IKSeedAngles[i] = NewAngle; // advance the open-loop seed (clamped)
	}

	LastIKPositionError = IKResult.PositionError;
	LastIKRotationError = IKResult.RotationError;
	LastIKIterations = IKResult.IterationsUsed;
	bLastIKSolverSuccess = IKResult.bSuccess; // What the IK solver thinks

	// Validate FK model: Compare FK prediction vs actual skeletal mesh
	// NOTE: CurrentAngles comes from Joints[i].CurrentAngle which was already updated by
	// UpdatePositionControl earlier this tick using GetConstraintAngle() - Joint.AngleOffset
	// So these ARE the actual physics constraint angles, not just the IK targets.
	FTransform FK_EE = URammsIKLibrary::ComputeForwardKinematics(
		BaseTransform, CurrentAngles, JointLocalTransforms, JointAxesLocal, EndEffectorOffset, false);
	FTransform ActualEE = SkeletalMeshComponent->GetSocketTransform(EndEffectorBoneName, RTS_World);

	LastFKvsActualError = FVector::Dist(FK_EE.GetLocation(), ActualEE.GetLocation());
	LastFKEndEffectorPos = FK_EE.GetLocation();
	LastActualEndEffectorPos = ActualEE.GetLocation();

	if (bEnableDebugLogging && GFrameCounter % 60 == 0)
	{
		UE_LOG(LogTemp, Warning, TEXT("[Gen3] FK Model Validation:"));
		UE_LOG(LogTemp, Warning, TEXT("  BaseTransform: (%.2f, %.2f, %.2f)"), BaseTransform.GetLocation().X, BaseTransform.GetLocation().Y, BaseTransform.GetLocation().Z);
		UE_LOG(LogTemp, Warning, TEXT("  FK EE: (%.2f, %.2f, %.2f)"), FK_EE.GetLocation().X, FK_EE.GetLocation().Y, FK_EE.GetLocation().Z);
		UE_LOG(LogTemp, Warning, TEXT("  Actual EE: (%.2f, %.2f, %.2f)"), ActualEE.GetLocation().X, ActualEE.GetLocation().Y, ActualEE.GetLocation().Z);
		UE_LOG(LogTemp, Warning, TEXT("  Delta: (%.2f, %.2f, %.2f)"),
			FK_EE.GetLocation().X - ActualEE.GetLocation().X,
			FK_EE.GetLocation().Y - ActualEE.GetLocation().Y,
			FK_EE.GetLocation().Z - ActualEE.GetLocation().Z);
		UE_LOG(LogTemp, Warning, TEXT("  Error: %.2f cm"), LastFKvsActualError);

		// Check if BaseTransform matches actual first joint parent (body transform)
		FTransform ActualBase = SkeletalMeshComponent->GetComponentTransform();
		if (FirstJointParent != NAME_None)
		{
			FBodyInstance* BaseBody = SkeletalMeshComponent->GetBodyInstance(FirstJointParent);
			ActualBase = BaseBody ? BaseBody->GetUnrealWorldTransform() : SkeletalMeshComponent->GetSocketTransform(FirstJointParent, RTS_World);
		}
		float BaseError = FVector::Dist(BaseTransform.GetLocation(), ActualBase.GetLocation());
		UE_LOG(LogTemp, Warning, TEXT("  BaseTransform Error: %.2f cm"), BaseError);

		// Check last joint position - is FK computing it correctly?
		FTransform LastJointActual = SkeletalMeshComponent->GetSocketTransform(Joints.Last().BoneName, RTS_World);
		FTransform FK_LastJoint = URammsIKLibrary::ComputeForwardKinematics(
			BaseTransform, CurrentAngles, JointLocalTransforms, JointAxesLocal, FTransform::Identity, false);
		float LastJointError = FVector::Dist(FK_LastJoint.GetLocation(), LastJointActual.GetLocation());

		UE_LOG(LogTemp, Warning, TEXT("  Last Joint FK: (%.2f, %.2f, %.2f)"),
			FK_LastJoint.GetLocation().X, FK_LastJoint.GetLocation().Y, FK_LastJoint.GetLocation().Z);
		UE_LOG(LogTemp, Warning, TEXT("  Last Joint Actual: (%.2f, %.2f, %.2f)"),
			LastJointActual.GetLocation().X, LastJointActual.GetLocation().Y, LastJointActual.GetLocation().Z);
		UE_LOG(LogTemp, Warning, TEXT("  Last Joint Error: %.2f cm"), LastJointError);

		// Log current vs target angles
		UE_LOG(LogTemp, Warning, TEXT("  Joint Angles (Current vs Target):"));
		for (int32 i = 0; i < FMath::Min(Joints.Num(), 3); i++)
		{
			UE_LOG(LogTemp, Warning, TEXT("    J%d: %.2f° vs %.2f° (diff: %.2f°)"),
				i, Joints[i].CurrentAngle, Joints[i].TargetAngle,
				Joints[i].CurrentAngle - Joints[i].TargetAngle);
		}

		// Per-joint FK vs Actual position comparison
		{
			// Manually step through FK to get per-joint positions
			FTransform T = BaseTransform;
			UE_LOG(LogTemp, Warning, TEXT("  Per-joint FK vs Actual:"));
			for (int32 i = 0; i < Joints.Num(); i++)
			{
				// FK step: extract axis, apply bone transform, apply rotation
				FVector AxisW = T.TransformVectorNoScale(JointAxesLocal[i]).GetSafeNormal();
				T = JointLocalTransforms[i] * T;
				FVector FKPos = T.GetLocation();
				float	AngleRad = FMath::DegreesToRadians(CurrentAngles[i]);
				FQuat	R(AxisW, AngleRad);
				T.SetRotation((R * T.GetRotation()).GetNormalized());

				// Actual position from skeleton
				FTransform ActualJointTransform = SkeletalMeshComponent->GetSocketTransform(Joints[i].BoneName, RTS_World);
				FVector	   ActualPos = ActualJointTransform.GetLocation();
				float	   JointErr = FVector::Dist(FKPos, ActualPos);

				// Rotation difference (FK body-frame vs bone-frame)
				FQuat FKRot = T.GetRotation();
				FQuat ActRot = ActualJointTransform.GetRotation();
				float RotErr = FMath::RadiansToDegrees((ActRot * FKRot.Inverse()).GetAngle());

				// Compare FK axis with physics constraint axis
				FName				 ConstraintToUse = Joints[i].ConstraintName != NAME_None ? Joints[i].ConstraintName : Joints[i].BoneName;
				FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintToUse);
				float				 AxisDot = 0.0f;
				if (Constraint)
				{
					// Get constraint Frame1 in world space via parent body.
					// Always use Frame1 here (matching the FK chain's axis derivation)
					// so the AxisDot reflects FK self-consistency, not physics truth.
					FName		   ParentBoneName = SkeletalMeshComponent->GetParentBone(Joints[i].BoneName);
					FBodyInstance* ParentBody = (ParentBoneName != NAME_None)
						? SkeletalMeshComponent->GetBodyInstance(ParentBoneName)
						: nullptr;
					if (ParentBody)
					{
						FTransform ParentBodyWorld = ParentBody->GetUnrealWorldTransform();
						FTransform Frame1 = Constraint->GetRefFrame(EConstraintFrame::Frame1);
						FTransform F1World = Frame1 * ParentBodyWorld;
						FVector	   PhysicsAxisW;
						switch (Joints[i].ControlledAxis)
						{
							case EConstraintAxis::Swing1:
								PhysicsAxisW = F1World.GetUnitAxis(EAxis::Z);
								break;
							case EConstraintAxis::Swing2:
								PhysicsAxisW = F1World.GetUnitAxis(EAxis::Y);
								break;
							default:
								PhysicsAxisW = F1World.GetUnitAxis(EAxis::X);
								break;
						}
						AxisDot = FVector::DotProduct(AxisW, PhysicsAxisW);
					}

					// Compare FK T.Rot with actual body rotation for this joint
					FBodyInstance* JointBody = SkeletalMeshComponent->GetBodyInstance(Joints[i].BoneName);
					if (JointBody)
					{
						FQuat FKBodyQ = T.GetRotation();
						FQuat ActBodyQ = JointBody->GetUnrealWorldTransform().GetRotation();
						float BodyRotDiff = FMath::RadiansToDegrees((ActBodyQ * FKBodyQ.Inverse()).GetAngle());
						// Also log constraint bone names to verify parent/child assignment
						UE_LOG(LogTemp, Warning, TEXT("    J%d Body: FKQ=(%.3f,%.3f,%.3f,%.3f) ActQ=(%.3f,%.3f,%.3f,%.3f) Diff=%.1f° CB1=%s CB2=%s"),
							i,
							FKBodyQ.X, FKBodyQ.Y, FKBodyQ.Z, FKBodyQ.W,
							ActBodyQ.X, ActBodyQ.Y, ActBodyQ.Z, ActBodyQ.W,
							BodyRotDiff,
							*Constraint->ConstraintBone1.ToString(),
							*Constraint->ConstraintBone2.ToString());
					}
				}

				UE_LOG(LogTemp, Warning, TEXT("    J%d: PosErr=%.2fcm RotErr=%.1f° AxisDot=%.3f Angle=%.1f°"),
					i, JointErr, RotErr, AxisDot, Joints[i].CurrentAngle);
			}
		}
	}

	// Check actual convergence using physical end effector position
	// This accounts for FK/IK coordinate frame mismatches and physics constraints
	float ActualPosError = FVector::Dist(ActualEE.GetLocation(), TargetEndEffectorTransform.GetLocation());
	FQuat ActualRotError = TargetEndEffectorTransform.GetRotation() * ActualEE.GetRotation().Inverse();
	float ActualRotErrorDeg = FMath::RadiansToDegrees(ActualRotError.GetAngle());

	LastActualPosError = ActualPosError;
	LastActualRotError = ActualRotErrorDeg;

	// IK is successful if ACTUAL physical arm is within tolerance, not FK prediction
	// Note: ActualEE reflects the previous frame's pose (before new joint targets are applied)
	bLastIKSuccess = (ActualPosError < IKPositionTolerance) && (ActualRotErrorDeg < IKRotationTolerance);

	if (bEnableDebugLogging && GFrameCounter % 60 == 0)
	{
		UE_LOG(LogTemp, Verbose, TEXT("[Gen3] IK: IKSuccess=%d PosErr=%.2fcm RotErr=%.2fdeg Iter=%d | ActualSuccess=%d ActualPosErr=%.2fcm"),
			IKResult.bSuccess, IKResult.PositionError, IKResult.RotationError, IKResult.IterationsUsed,
			bLastIKSuccess, ActualPosError);
	}
}

// ============================================================================
// FK Diagnostics and Calibration
// ============================================================================

float UKinovaGen3ControllerComponent::ValidateForwardKinematics()
{
	if (!SkeletalMeshComponent || Joints.Num() == 0)
	{
		UE_LOG(LogTemp, Error, TEXT("[Gen3] ValidateFK: No skeletal mesh or joints"));
		return -1.0f;
	}

	// Get base transform — use body transform to match FK chain's CRest.Rot convention
	FName	   FirstJointParent = SkeletalMeshComponent->GetParentBone(Joints[0].BoneName);
	FTransform BaseTransform = SkeletalMeshComponent->GetComponentTransform();
	if (FirstJointParent != NAME_None)
	{
		FBodyInstance* BaseBody = SkeletalMeshComponent->GetBodyInstance(FirstJointParent);
		BaseTransform = BaseBody ? BaseBody->GetUnrealWorldTransform() : SkeletalMeshComponent->GetSocketTransform(FirstJointParent, RTS_World);
	}

	// Read current angles from constraints
	TArray<float> CurrentAngles;
	CurrentAngles.SetNum(Joints.Num());
	for (int32 i = 0; i < Joints.Num(); i++)
	{
		FName				 ConstraintName = (Joints[i].ConstraintName != NAME_None) ? Joints[i].ConstraintName : Joints[i].BoneName;
		FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintName);
		if (Constraint)
		{
			CurrentAngles[i] = Joints[i].ConstraintAngleSign * GetConstraintAngle(Constraint, Joints[i].ControlledAxis) - Joints[i].AngleOffset;
		}
		else
		{
			CurrentAngles[i] = 0.0f;
		}
	}

	// Get joint local transforms and axes (simplified version of UpdateIK code)
	TArray<FTransform> JointLocalTransforms;
	TArray<FVector>	   JointAxesLocal;
	JointLocalTransforms.SetNum(Joints.Num());
	JointAxesLocal.SetNum(Joints.Num());

	const FReferenceSkeleton& RefSkeleton = SkeletalMeshComponent->GetSkeletalMeshAsset()->GetRefSkeleton();
	auto					  GetRefTransform = [&RefSkeleton](int32 BoneIdx) -> FTransform {
		 TArray<int32> Chain;
		 for (int32 Cur = BoneIdx; Cur != INDEX_NONE; Cur = RefSkeleton.GetParentIndex(Cur))
			 Chain.Add(Cur);
		 FTransform T = FTransform::Identity;
		 for (int32 k = Chain.Num() - 1; k >= 0; --k)
			 T = RefSkeleton.GetRefBonePose()[Chain[k]] * T;
		 return T;
	};

	TArray<FTransform> JointRefTransforms;
	JointRefTransforms.SetNum(Joints.Num());
	for (int32 i = 0; i < Joints.Num(); i++)
	{
		int32 BoneIdx = SkeletalMeshComponent->GetBoneIndex(Joints[i].BoneName);
		if (BoneIdx != INDEX_NONE)
			JointRefTransforms[i] = GetRefTransform(BoneIdx);
	}

	FTransform BaseRefTransform = FTransform::Identity;
	if (FirstJointParent != NAME_None)
	{
		int32 ParentIdx = SkeletalMeshComponent->GetBoneIndex(FirstJointParent);
		if (ParentIdx != INDEX_NONE)
			BaseRefTransform = GetRefTransform(ParentIdx);
	}

	if (bEnableDebugLogging && GFrameCounter % 60 == 0)
	{
		UE_LOG(LogTemp, Warning, TEXT("[Gen3] *** About to compute JointLocalTransforms: Joints.Num()=%d ***"), Joints.Num());
	}

	for (int32 i = 0; i < Joints.Num(); i++)
	{
		FTransform ParentTransform = (i == 0) ? BaseRefTransform : JointRefTransforms[i - 1];
		FTransform ThisTransform = JointRefTransforms[i];

		// Compute LOCAL transform: from parent frame to joint frame
		// This must include BOTH translation AND rotation from the reference skeleton
		JointLocalTransforms[i] = ThisTransform.GetRelativeTransform(ParentTransform);

		if (bEnableDebugLogging && i == 0 && GFrameCounter % 60 == 0)
		{
			UE_LOG(LogTemp, Warning, TEXT("[Gen3] *** UpdateInverseKinematics JointLocalTransforms computation ***"));
		}

		if (bEnableDebugLogging && i < 3)
		{
			UE_LOG(LogTemp, Log, TEXT("[Gen3] IK J%d LocalTransform: Loc=(%.2f, %.2f, %.2f) Rot=(%.2f, %.2f, %.2f)"),
				i,
				JointLocalTransforms[i].GetLocation().X, JointLocalTransforms[i].GetLocation().Y, JointLocalTransforms[i].GetLocation().Z,
				JointLocalTransforms[i].Rotator().Pitch, JointLocalTransforms[i].Rotator().Yaw, JointLocalTransforms[i].Rotator().Roll);
		}

		// Get joint axis from constraint (same logic as UpdateIK)
		FName				 ConstraintName = (Joints[i].ConstraintName != NAME_None) ? Joints[i].ConstraintName : Joints[i].BoneName;
		FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintName);

		FVector AxisJoint = FVector::XAxisVector; // Default
		if (Constraint)
		{
			const FTransform Frame1 = Constraint->GetRefFrame(EConstraintFrame::Frame1);

			// EMPIRICAL AXIS EXTRACTION (match UpdateInverseKinematics)
			FTransform ParentRefTransform = (i == 0) ? BaseRefTransform : JointRefTransforms[i - 1];
			FTransform ThisRefTransform = JointRefTransforms[i];
			FTransform LocalRef = ThisRefTransform.GetRelativeTransform(ParentRefTransform);

			FVector AxisLocal = FVector::XAxisVector;
			switch (Joints[i].ControlledAxis)
			{
				case EConstraintAxis::Twist:
					AxisLocal = LocalRef.GetUnitAxis(EAxis::X);
					break;
				case EConstraintAxis::Swing1:
					AxisLocal = LocalRef.GetUnitAxis(EAxis::Z);
					break;
				case EConstraintAxis::Swing2:
					AxisLocal = LocalRef.GetUnitAxis(EAxis::Y);
					break;
			}

			FVector AxisParent = AxisLocal.GetSafeNormal();

			if (Joints[i].bInvertAxisForIK)
				AxisParent = -AxisParent;

			// Frame1 axis is ALREADY in parent space - use directly (no transform!)
			AxisJoint = AxisParent;
		}

		JointAxesLocal[i] = AxisJoint;
	}

	// Compute FK using the SAME EndEffectorOffset as IK solver (cached)
	FTransform FK_EE = URammsIKLibrary::ComputeForwardKinematics(
		BaseTransform, CurrentAngles, CachedJointLocalTransforms, CachedJointAxesLocal, CachedEndEffectorOffset, false);

	// Get actual EE position
	FTransform Actual_EE = SkeletalMeshComponent->GetSocketTransform(EndEffectorBoneName, RTS_World);

	float Error = FVector::Dist(FK_EE.GetLocation(), Actual_EE.GetLocation());

	UE_LOG(LogTemp, Warning, TEXT("=== FK Validation ==="));
	UE_LOG(LogTemp, Warning, TEXT("[Gen3] FK End Effector:     (%.1f, %.1f, %.1f)"),
		FK_EE.GetLocation().X, FK_EE.GetLocation().Y, FK_EE.GetLocation().Z);
	UE_LOG(LogTemp, Warning, TEXT("[Gen3] Actual End Effector: (%.1f, %.1f, %.1f)"),
		Actual_EE.GetLocation().X, Actual_EE.GetLocation().Y, Actual_EE.GetLocation().Z);
	UE_LOG(LogTemp, Warning, TEXT("[Gen3] FK Error: %.2f cm"), Error);

	if (Error > 5.0f)
	{
		UE_LOG(LogTemp, Error, TEXT("[Gen3] FK ERROR TOO LARGE! Calibration needed."));
	}
	else if (Error > 1.0f)
	{
		UE_LOG(LogTemp, Warning, TEXT("[Gen3] FK error is acceptable but could be better."));
	}
	else
	{
		UE_LOG(LogTemp, Display, TEXT("[Gen3] FK is accurate!"));
	}

	return Error;
}

void UKinovaGen3ControllerComponent::AutoCalibrateFK()
{
	if (!SkeletalMeshComponent || Joints.Num() == 0)
	{
		UE_LOG(LogTemp, Error, TEXT("[Gen3] AutoCalibrateFK: No skeletal mesh or joints"));
		return;
	}

	UE_LOG(LogTemp, Warning, TEXT("=== Auto-Calibrating FK ==="));

	// Get base transform — use body transform to match FK chain's CRest.Rot convention
	FName	   FirstJointParent = SkeletalMeshComponent->GetParentBone(Joints[0].BoneName);
	FTransform BaseTransform = SkeletalMeshComponent->GetComponentTransform();
	if (FirstJointParent != NAME_None)
	{
		FBodyInstance* BaseBody = SkeletalMeshComponent->GetBodyInstance(FirstJointParent);
		BaseTransform = BaseBody ? BaseBody->GetUnrealWorldTransform() : SkeletalMeshComponent->GetSocketTransform(FirstJointParent, RTS_World);
	}

	// For each joint, compute what offset would make FK match actual position
	for (int32 i = 0; i < Joints.Num(); i++)
	{
		FName				 ConstraintName = (Joints[i].ConstraintName != NAME_None) ? Joints[i].ConstraintName : Joints[i].BoneName;
		FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintName);

		if (!Constraint)
		{
			UE_LOG(LogTemp, Warning, TEXT("[Gen3] Joint %d: No constraint found"), i);
			continue;
		}

		// Get actual bone transform
		FTransform ActualBone = SkeletalMeshComponent->GetBoneTransform(Joints[i].BoneName, RTS_World);

		// Read raw constraint angle (without any offsets)
		float RawConstraintAngle = GetConstraintAngle(Constraint, Joints[i].ControlledAxis);

		// Get Frame1 rotation to check if there's a coordinate frame issue
		FQuat	 Frame1Rot = Constraint->GetRefFrame(EConstraintFrame::Frame1).GetRotation();
		FRotator Frame1Rotator = Frame1Rot.Rotator();

		// For now, just log the info - user can manually set offsets
		UE_LOG(LogTemp, Warning, TEXT("[Gen3] Joint %d (%s):"), i, *Joints[i].BoneName.ToString());
		UE_LOG(LogTemp, Warning, TEXT("  Raw Constraint Angle: %.2f°"), RawConstraintAngle);
		UE_LOG(LogTemp, Warning, TEXT("  Current Offset: %.2f°"), Joints[i].AngleOffset);
		UE_LOG(LogTemp, Warning, TEXT("  Frame1 Rotation: P=%.1f Y=%.1f R=%.1f"),
			Frame1Rotator.Pitch, Frame1Rotator.Yaw, Frame1Rotator.Roll);

		// Check if Frame1 has significant rotation on the controlled axis
		float AxisRotation = 0.0f;
		switch (Joints[i].ControlledAxis)
		{
			case EConstraintAxis::Twist:
				AxisRotation = Frame1Rotator.Roll;
				break;
			case EConstraintAxis::Swing1:
				AxisRotation = Frame1Rotator.Pitch;
				break;
			case EConstraintAxis::Swing2:
				AxisRotation = Frame1Rotator.Yaw;
				break;
		}

		if (FMath::Abs(AxisRotation) > 5.0f)
		{
			UE_LOG(LogTemp, Warning, TEXT("  -> Frame1 has %.1f° rotation on controlled axis!"), AxisRotation);
			UE_LOG(LogTemp, Warning, TEXT("  -> Suggested offset: %.2f° (add to current: %.2f°)"),
				-AxisRotation, Joints[i].AngleOffset - AxisRotation);
		}
	}

	UE_LOG(LogTemp, Warning, TEXT("=== Calibration Analysis Complete ==="));
	UE_LOG(LogTemp, Warning, TEXT("Review the logs above and manually adjust AngleOffset values in the details panel."));
	UE_LOG(LogTemp, Warning, TEXT("Then run ValidateForwardKinematics() to check if FK is accurate."));
}

void UKinovaGen3ControllerComponent::PrintFKDiagnostics()
{
	if (!SkeletalMeshComponent || Joints.Num() == 0)
	{
		UE_LOG(LogTemp, Error, TEXT("[Gen3] PrintFKDiagnostics: No skeletal mesh or joints"));
		return;
	}

	UE_LOG(LogTemp, Warning, TEXT("=== FK Diagnostics ==="));

	// Validate FK first
	float FKError = ValidateForwardKinematics();

	// Print each joint's info
	for (int32 i = 0; i < Joints.Num(); i++)
	{
		FName				 ConstraintName = (Joints[i].ConstraintName != NAME_None) ? Joints[i].ConstraintName : Joints[i].BoneName;
		FConstraintInstance* Constraint = SkeletalMeshComponent->FindConstraintInstance(ConstraintName);

		UE_LOG(LogTemp, Warning, TEXT("\nJoint %d: %s"), i, *Joints[i].BoneName.ToString());
		UE_LOG(LogTemp, Warning, TEXT("  Constraint: %s"), *ConstraintName.ToString());
		UE_LOG(LogTemp, Warning, TEXT("  Current Angle: %.2f°"), Joints[i].CurrentAngle);
		UE_LOG(LogTemp, Warning, TEXT("  Target Angle: %.2f°"), Joints[i].TargetAngle);
		UE_LOG(LogTemp, Warning, TEXT("  Angle Offset: %.2f°"), Joints[i].AngleOffset);

		if (Constraint)
		{
			float RawAngle = GetConstraintAngle(Constraint, Joints[i].ControlledAxis);
			UE_LOG(LogTemp, Warning, TEXT("  Raw Constraint Angle: %.2f°"), RawAngle);

			FQuat	 Frame1Rot = Constraint->GetRefFrame(EConstraintFrame::Frame1).GetRotation();
			FRotator Frame1Rotator = Frame1Rot.Rotator();
			UE_LOG(LogTemp, Warning, TEXT("  Frame1 Rotation: P=%.1f° Y=%.1f° R=%.1f°"),
				Frame1Rotator.Pitch, Frame1Rotator.Yaw, Frame1Rotator.Roll);
		}
		else
		{
			UE_LOG(LogTemp, Error, TEXT("  Constraint NOT FOUND!"));
		}
	}

	UE_LOG(LogTemp, Warning, TEXT("\n=== End FK Diagnostics ==="));
}

float UKinovaGen3ControllerComponent::ValidateFABRIKConstraints()
{
	if (!SkeletalMeshComponent || Joints.Num() == 0)
	{
		UE_LOG(LogTemp, Error, TEXT("[Gen3] ValidateFABRIK: No skeletal mesh or joints"));
		return -1.0f;
	}

	float MaxViolation = 0.0f;
	int32 ViolationCount = 0;

	UE_LOG(LogTemp, Warning, TEXT("=== FABRIK Constraint Validation ==="));

	for (int32 i = 0; i < Joints.Num(); i++)
	{
		const FRevoluteJointConfig& Joint = Joints[i];
		float						CurrentAngle = Joint.CurrentAngle;

		// Check if current angle violates limits
		bool bViolatesMin = (CurrentAngle < Joint.MinAngleLimit);
		bool bViolatesMax = (CurrentAngle > Joint.MaxAngleLimit);

		if (bViolatesMin || bViolatesMax)
		{
			float Violation = 0.0f;
			if (bViolatesMin)
			{
				Violation = Joint.MinAngleLimit - CurrentAngle;
			}
			else
			{
				Violation = CurrentAngle - Joint.MaxAngleLimit;
			}

			MaxViolation = FMath::Max(MaxViolation, Violation);
			ViolationCount++;

			UE_LOG(LogTemp, Warning, TEXT("[Joint %d: %s] CONSTRAINT VIOLATION!"), i, *Joint.BoneName.ToString());
			UE_LOG(LogTemp, Warning, TEXT("  Current: %.2f° | Limits: [%.2f°, %.2f°] | Violation: %.2f°"),
				CurrentAngle, Joint.MinAngleLimit, Joint.MaxAngleLimit, Violation);
		}
		else
		{
			float MinMargin = CurrentAngle - Joint.MinAngleLimit;
			float MaxMargin = Joint.MaxAngleLimit - CurrentAngle;
			float MinToLimit = FMath::Min(MinMargin, MaxMargin);

			UE_LOG(LogTemp, Log, TEXT("[Joint %d: %s] OK - Angle: %.2f° | Limits: [%.2f°, %.2f°] | Margin: %.2f°"),
				i, *Joint.BoneName.ToString(), CurrentAngle, Joint.MinAngleLimit, Joint.MaxAngleLimit, MinToLimit);
		}
	}

	if (ViolationCount > 0)
	{
		UE_LOG(LogTemp, Error, TEXT("=== VALIDATION FAILED: %d joints violate constraints, max violation: %.2f° ==="),
			ViolationCount, MaxViolation);
	}
	else
	{
		UE_LOG(LogTemp, Log, TEXT("=== VALIDATION PASSED: All joints within constraints ==="));
	}

	return MaxViolation;
}

// --- IRammsStopParticipant ----------------------------------------------------

void UKinovaGen3ControllerComponent::OnRobotStopped(ERammsStopCause /*Cause*/)
{
	// Every joint held at the angle it reads now; nothing new is followed until the stop is left.
	TArray<float> Angles;
	GetCurrentJointAngles(Angles);
	for (int32 i = 0; i < Joints.Num() && i < Angles.Num(); ++i)
	{
		Joints[i].TargetAngle = Angles[i];
	}
	bJointTargetsReached = false;
	bStopHeld = true;
}

void UKinovaGen3ControllerComponent::OnRobotPowerRestored()
{
	// (Its joints' drives held it meanwhile: nothing to bring back.)
}

void UKinovaGen3ControllerComponent::OnRobotStopCleared()
{
	bStopHeld = false;
	// The end-effector target from the pose the arm is in: one set while stopped is not followed.
	if (ArmControlMode == EArmControlMode::EndEffectorControl && SkeletalMeshComponent && EndEffectorBoneName != NAME_None)
	{
		SnapEndEffectorTargetToCurrentPose();
	}
}
