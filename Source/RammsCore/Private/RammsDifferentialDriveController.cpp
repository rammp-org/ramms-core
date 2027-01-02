// Copyright Epic Games, Inc. All Rights Reserved.

#include "RammsDifferentialDriveController.h"

#include "RammsControlIds.h"
#include "RammsDifferentialDriveLibrary.h"
#include "RammsDriveHandOver.h"
#include "RammsRobotBaseComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "DrawDebugHelpers.h"

URammsDifferentialDriveController::URammsDifferentialDriveController()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;

	// Centre wheels down and carrying load, which is where the 5-bar sits when
	// the robot is standing on them.
	PlantedStance.bHasLinkageHeight = true;
	PlantedStance.LinkageHeightCm = 12.7f;

	Carry = MakePimpl<RammsDrive::FCarry>();
	SpeedRequests = MakePimpl<RammsDrive::FSpeedScaleRequests>();
	DriveHold = MakePimpl<RammsDrive::FDriveHold>();
	DriveGround = MakePimpl<RammsDrive::FDriveGround>();
	HoldLeft = MakePimpl<RammsDrive::FTorqueHold>();
	HoldRight = MakePimpl<RammsDrive::FTorqueHold>();
	LeftAngleSource = MakePimpl<RammsDrive::FWheelAngle>();
	RightAngleSource = MakePimpl<RammsDrive::FWheelAngle>();
}

void URammsDifferentialDriveController::BeginPlay()
{
	Super::BeginPlay();

	// Find the skeletal mesh component
	AActor* Owner = GetOwner();
	if (Owner)
	{
		// A sibling robot base component, when present, owns the physics I/O:
		// wheel state, torque, and braking route through it by motor Id (Chaos or
		// MuJoCo). Without one, the controller keeps the direct Chaos wheel-bone
		// path below, so existing blueprints keep driving.
		BaseComponent = Owner->FindComponentByClass<URammsRobotBaseComponent>();
		if (BaseComponent)
		{
			UE_LOG(LogTemp, Log,
				TEXT("[DiffDrive] Driving via RammsRobotBaseComponent '%s' (motors '%s' / '%s')."),
				*BaseComponent->GetName(), *LeftMotorId.ToString(), *RightMotorId.ToString());
			// A robot has one base component; with several, "the first" is an
			// arbitrary (and easily unconfigured) one — say so rather than drive
			// through it silently.
			TArray<URammsRobotBaseComponent*> Bases;
			Owner->GetComponents<URammsRobotBaseComponent>(Bases);
			if (Bases.Num() > 1)
			{
				UE_LOG(LogTemp, Warning,
					TEXT("[DiffDrive] '%s' has %d RammsRobotBaseComponents; using '%s'. Remove the extras."),
					*Owner->GetName(), Bases.Num(), *BaseComponent->GetName());
			}
		}

		// If a specific component name is provided, find it by name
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
			// Auto-find the first skeletal mesh component
			SkeletalMeshComponent = Owner->FindComponentByClass<USkeletalMeshComponent>();
		}

		if (!SkeletalMeshComponent && !BaseComponent)
		{
			// Only a problem on the direct Chaos path; a base-component robot
			// (e.g. a MuJoCo articulation) has no wheel skeletal mesh to find.
			UE_LOG(LogTemp, Warning, TEXT("RammsDifferentialDriveController: Failed to find skeletal mesh component on %s"), *Owner->GetName());
		}
		else
		{
			// Set max angular velocity on wheel body instances (through the
			// base's Chaos mapping when a base drives this robot)
			FBodyInstance* LeftBodyInst = GetWheelBody(LeftMotorId, LeftWheelBoneName);
			if (LeftBodyInst)
			{
				float MaxAngularVelRad = URammsDifferentialDriveLibrary::RPMToRadPerSec(LeftMotorParams.MaxRPM);
				LeftBodyInst->SetMaxAngularVelocityInRadians(MaxAngularVelRad, false, true);

				if (bEnableDebugLogging)
				{
					UE_LOG(LogTemp, Log, TEXT("[DiffDrive] Set left wheel max angular velocity: %.1f RPM (%.3f rad/s)"),
						LeftMotorParams.MaxRPM, MaxAngularVelRad);
				}
			}

			FBodyInstance* RightBodyInst = GetWheelBody(RightMotorId, RightWheelBoneName);
			if (RightBodyInst)
			{
				float MaxAngularVelRad = URammsDifferentialDriveLibrary::RPMToRadPerSec(RightMotorParams.MaxRPM);
				RightBodyInst->SetMaxAngularVelocityInRadians(MaxAngularVelRad, false, true);

				if (bEnableDebugLogging)
				{
					UE_LOG(LogTemp, Log, TEXT("[DiffDrive] Set right wheel max angular velocity: %.1f RPM (%.3f rad/s)"),
						RightMotorParams.MaxRPM, MaxAngularVelRad);
				}
			}
		}

		// Initialize odometry with actor's current transform
		Odometry = URammsDifferentialDriveLibrary::ResetOdometry(
			Owner->GetActorLocation(),
			Owner->GetActorRotation());
	}

	// Initialize previous wheel rotations
	PreviousLeftRotation = 0.0f;
	PreviousRightRotation = 0.0f;
}

void URammsDifferentialDriveController::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	// Once, when the base can report it: the measured drive-motor separation,
	// projected onto the robot's lateral axis (a track width is the distance
	// between the wheel centrelines, not the 3D distance between staggered or
	// unequal-height motors). Logged for comparison with TrackWidth; adopted
	// only if opted in.
	if (!bTrackWidthMeasured && UsesBase())
	{
		FTransform LeftXf, RightXf;
		if (GetOwner() && BaseComponent->GetMotorTransform(LeftMotorId, LeftXf) && BaseComponent->GetMotorTransform(RightMotorId, RightXf))
		{
			const FVector Delta = RightXf.GetLocation() - LeftXf.GetLocation();
			const float	  Lateral = FMath::Abs(FVector::DotProduct(Delta, GetOwner()->GetActorRightVector()));
			if (Lateral > 0.0f)
			{
				bTrackWidthMeasured = true;
				UE_LOG(LogTemp, Log, TEXT("[DiffDrive] Measured lateral drive-motor separation %.2f cm (TrackWidth %.2f cm)%s"),
					Lateral, TrackWidth, bUseMotorSeparationAsTrackWidth ? TEXT(" — adopting as TrackWidth.") : TEXT("."));
				if (bUseMotorSeparationAsTrackWidth)
				{
					TrackWidth = Lateral;
				}
			}
		}
	}

	// Update wheel states
	UpdateWheelState(LeftMotorId, LeftWheelBoneName, LeftWheelState);
	UpdateWheelState(RightMotorId, RightWheelBoneName, RightWheelState);

	bServoLoops = false;

	const double T = Now();
	double		 Dt = 0.0;
	if (RammsDrive::AdvanceHoldClock(T, FirstTickTime, LastTickTime, Dt))
	{
		// The simulation was reset: the robot is back at its start pose, every
		// wheel's angle with it, and nothing held before stands.
		ResetHoldState();
	}
	UpdateGround(Dt);
	{
		// What it is to drive this tick: what its operator asks, less the ways it is held back from (HoldBack).
		const FVector Held = DriveHold->Step(FVector(DriveInput.Y, 0.0, DriveInput.X), 0.5 * (LeftWheelState.LinearVelocity + RightWheelState.LinearVelocity), T);
		HeldInput = FVector2D(Held.Z, Held.X);
	}
	// The control loops' step: the physics' own where the base keeps a clock
	// (what its wheels turned over since the last tick), the frame's without
	// one. With the physics locked to the frames, or slower than the game, the
	// frame's time is not the time the wheels had, and a speed loop integrated
	// over it ran with a gain that changed with the frame rate.
	const bool	bSimClock = UsesBase() && BaseComponent->GetSimulationTime() >= 0.0;
	const float ControlDt = bSimClock ? static_cast<float>(Dt) : DeltaTime;
	// (The loops' own step no longer than a frame's may be: the physics' clock
	// runs on through a hitch or a paused world, and a speed error integrated
	// over the whole gap in one step would be a kick. The odometry and the
	// brakes take the time that passed.)
	constexpr float MaxLoopStepSeconds = 0.4f; // what the engine holds a frame's DeltaTime to
	const float		LoopDt = bSimClock ? FMath::Min(ControlDt, MaxLoopStepSeconds) : DeltaTime;
	// Each drive wheel's angle, for holding it still: the backend's reading
	// while it follows the wheel's rate, else the rate integrated.
	const bool bCanHold = CanHoldWithTorque();
	if (bCanHold)
	{
		LeftAngle = LeftAngleSource->Update(BaseComponent->GetMotorValue(LeftMotorId), LeftWheelState.AngularVelocity, Dt);
		RightAngle = RightAngleSource->Update(BaseComponent->GetMotorValue(RightMotorId), RightWheelState.AngularVelocity, Dt);
	}
	{
		// A tick the physics clock has not advanced over adds nothing new: the filter keeps what it
		// has, except to take its first reading (at the first tick, or after a reset).
		const double Share = Dt > 0.0 ? FMath::Min(1.0, Dt / HoldRateSmoothSeconds) : (bSmoothRatesSet ? 0.0 : 1.0);
		const double ForwardWas = 0.5 * (SmoothLeftRate + SmoothRightRate);
		const bool	 bHadRates = bSmoothRatesSet;
		SmoothLeftRate += Share * (LeftWheelState.AngularVelocity - SmoothLeftRate);
		SmoothRightRate += Share * (RightWheelState.AngularVelocity - SmoothRightRate);
		bSmoothRatesSet = true;
		if (Dt > 0.0)
		{
			ForwardAcceleration = bHadRates ? (0.5 * (SmoothLeftRate + SmoothRightRate) - ForwardWas) / Dt : 0.0;
		}
	}
	if (ReleaseElapsed >= 0.0)
	{
		ReleaseElapsed += Dt;
		if (ReleaseElapsed >= HoldReleaseSeconds)
		{
			ReleaseElapsed = -1.0;
		}
	}
	if (UsesBase() && BaseComponent->IsStopActive())
	{
		// The robot is stopped (its emergency stop, a power loss): measured as ever, nothing driven. Its wheels
		// are the stop's, on their brakes.
		bIsBraking = true;
		LeftWheelState.AppliedTorque = RightWheelState.AppliedTorque = 0.0f;
		LeftWheelState.TargetAngularVelocity = RightWheelState.TargetAngularVelocity = 0.0f;
		bPendingSeed = false;
		bSpeedLoopsLive = false;
		bBrakeRamp = false;
		bBrakeRampStepped = false;
		UpdateOdometry(ControlDt);
		return;
	}
	CarryWeight = 0.0f;
	bool bCarryGrace = false;
	bool bKeepSeed = false;
	bool bLoopsStand = false;
	if (bDriveModeActive && Carry && Carry->bActive)
	{
		// A motion handed over on a switch: held while the stance changes and
		// the operator holds the stick where it was, then faded out (see
		// AddCarryTorque). The first tick is the operator's to be heard on.
		bCarryGrace = bFirstCarryTick;
		bFirstCarryTick = false;
		const bool bCommanding = IsOperatorCommanding();
		if (bCommanding && !bCarryInputSet)
		{
			CarryInput = OperatorInput();
			bCarryInputSet = true;
		}
		if (!bCommanding && !bCarryGrace)
		{
			// Nobody driving: speed carries across a switch, it does not keep
			// a robot moving that nobody is driving.
			EndCarry();
		}
		else
		{
			const bool bAsBefore = !bCarryInputSet || (OperatorInput() - CarryInput).GetAbsMax() <= CarryInputTolerance;
			Carry->Step(Dt, bCarryGrace || bAsBefore);
			CarryWeight = Carry->bHolding ? 1.0f : static_cast<float>(1.0 - RammsDrive::CarryBlend(Carry->SinceHold, CarryFadeSeconds));
			if (CarryWeight <= 0.0f)
			{
				EndCarry();
			}
		}
	}

	// Actuate only while this is the live drive mode. Zeroing the input on
	// stand-down is not enough on its own: the braking and control paths run
	// every frame regardless of what was commanded, so an inactive controller
	// went on writing its motors -- over the holonomic mode's wheels, and over
	// the raw per-motor axes the low-level mode hands out. Wheel state and
	// odometry above and below this still update, so the estimate stays live
	// while another mode drives.
	//
	// Holding still (bHoldWhenIdle): with the input at centre each drive wheel
	// braked to rest and held where it stopped -- not while its wheels are
	// still going down (HoldForStance: in the air the hold's gains, set for a
	// loaded wheel, would spin it), and not on a carry's first tick, which is
	// its operator's to be heard on. The input off centre lets go, the holding
	// torque fading into the control mode's.
	const bool bHold = bDriveModeActive && bHoldWhenIdle && bCanHold && RammsDrive::HoldWhenIdleEnabled() && !bHeldForStance
		&& !IsOperatorCommanding() && !bCarryGrace && T - FirstTickTime >= RammsDrive::SpawnSettleSeconds;
	if (!bHold && !(bHoldInactive && !bDriveModeActive) && (HoldLeft->bActive || HoldRight->bActive))
	{
		ReleaseHold();
	}
	// No torque hold on this backend (CanHoldWithTorque): park on the drive
	// wheels' brakes instead once the robot has slowed at centre, under the
	// same conditions the hold has; driving releases them first.
	const bool bWantPark = bDriveModeActive && bHoldWhenIdle && !bCanHold && UsesBase() && RammsDrive::HoldWhenIdleEnabled()
		&& !bHeldForStance && !IsOperatorCommanding() && !bCarryGrace && T - FirstTickTime >= RammsDrive::SpawnSettleSeconds;
	// A torque hold closes the brakes where there are some (HasHoldBrakes) and
	// keeps them closed for as long as it holds. Before it can hold -- the
	// robot being put down at its spawn, its wheels going down (HoldForStance)
	// -- they are closed too, as a power chair's stay closed until it is
	// driven: left free there, a robot put down across a slope turned some
	// 10 deg before anything held it. A brake does not spin a wheel in the air.
	// It does resist a leg that carries its wheel fore/aft as the legs jump
	// into the spawn's stance: a robot whose legs do that is dragged round
	// against it (one turned 7.5 deg on level ground), and wants
	// ramms.Drive.HoldBrakes 0.
	const bool bHoldBrakes = bCanHold && HasHoldBrakes();
	const bool bBrakeUntilHeld = bHoldBrakes && bDriveModeActive && bHoldWhenIdle && RammsDrive::HoldWhenIdleEnabled() && !IsOperatorCommanding()
		&& !bCarryGrace && (bHeldForStance || T - FirstTickTime < RammsDrive::SpawnSettleSeconds);
	const bool bHeldOnBrakes = bHoldBrakes && (bHold || bBrakeUntilHeld || (bHoldInactive && !bDriveModeActive));
	if (!bWantPark)
	{
		if (!bHeldOnBrakes)
		{
			// Braked with no hold begun yet (closed until it could hold) and now
			// driven: the loops begin with what the brakes held.
			FVector2D Held;
			if (bParkingBrake && !bPendingSeed && bDriveModeActive && IsOperatorCommanding() && ControlMode == EDriveControlMode::VelocityControl
				&& (RammsDrive::DriveFixes() & RammsDrive::FixGravity) != 0 && HeldLoads(Held))
			{
				HandOnHeldLoads(Held);
			}
			SetParkingBrake(false);
		}
		ParkFromSpeed = 0.0f;
		ParkSlowSeconds = 0.0;
		ParkSlowTicks = 0;
	}
	else if (!bParkingBrake)
	{
		// Closed once the treads are slow, or the moment the robot turns back
		// against the way it was going when let go: stopped on a slope, it
		// passes through rest in a frame and gravity takes it back down, often
		// never as slowly as ParkingBrakeSpeed again with the braking against it.
		const float Forward = 0.5f * (LeftWheelState.LinearVelocity + RightWheelState.LinearVelocity);
		if (ParkFromSpeed == 0.0f)
		{
			ParkFromSpeed = FMath::Abs(Forward) > ParkingBrakeSpeed ? Forward : SMALL_NUMBER;
		}
		const bool bSlow = FMath::Max(FMath::Abs(LeftWheelState.LinearVelocity), FMath::Abs(RightWheelState.LinearVelocity)) < ParkingBrakeSpeed;
		const bool bTurnedBack = FMath::Abs(ParkFromSpeed) > ParkingBrakeSpeed && Forward * ParkFromSpeed < 0.0f;
		// The brake ramp at rest a while: a slope's pull can hold the robot short of
		// ParkingBrakeSpeed under the drive brakes alone.
		const bool bRampAtRest = bBrakeRamp && BrakeRampRestSeconds >= BrakeRestCloseSeconds;
		// Braked down the ramp, slow or turned back for ParkDebounceSeconds of the physics clock
		// and at least two readings running (at 30 fps one tick is longer than that), and not
		// while the ramp itself is above ParkingBrakeSpeed: braked hard, a wheel's reading can
		// swing through rest for a tick (-1.7 rad/s with the chair still at 88 cm/s, its front
		// casters raised), and the brakes closing on it stopped the chair outright and pitched it
		// 6 deg. Without the ramp, at once, as before.
		const double Radius = FMath::Max(WheelRadius, 1.0f);
		const bool	 bRampMoving = bBrakeRamp && FMath::Max(FMath::Abs(BrakeRampForward), FMath::Abs(BrakeRampTurn)) * Radius > ParkingBrakeSpeed;
		const bool	 bStopped = (bSlow || bTurnedBack) && !bRampMoving;
		ParkSlowSeconds = bStopped ? ParkSlowSeconds + Dt : 0.0;
		ParkSlowTicks = bStopped ? ParkSlowTicks + (Dt > 0.0 ? 1 : 0) : 0;
		const bool bDebounced = ParkSlowSeconds >= ParkDebounceSeconds && ParkSlowTicks >= 2;
		// Whether the ramp brakes, not whether it has started: on the first tick at centre it has
		// not (ApplyBrakes starts it below), and a closing then would skip the debounce.
		if ((bStopped && (BrakeDeceleration <= 0.0f || bDebounced)) || bRampAtRest)
		{
			SetParkingBrake(true);
		}
	}
	if (bParkingBrake && !bHeldOnBrakes)
	{
		// Held by the brakes: no wheel torque to fight them.
		bIsBraking = true;
		LeftWheelState.AppliedTorque = 0.0f;
		RightWheelState.AppliedTorque = 0.0f;
	}
	else if (bHold)
	{
		if (!HoldLeft->bActive || !HoldRight->bActive)
		{
			// Braked straight: both sides from the robot's forward rate (their
			// mean), not each from its own -- with nobody driving, a turn the
			// robot was making stops at once rather than running on while it
			// brakes. Begun on a hand-back that told it the ground
			// (SeedGroundSlope), the slope's pull is held from the start, not
			// found as the robot sags back, and the braking is eased to rest
			// (FTorqueHold::bEaseToRest): stopped short, the loop rolls the
			// robot back a little after it stops.
			const double Forward = 0.5 * (SmoothLeftRate + SmoothRightRate);
			const bool	 bHandedOver = SeedExpires >= 0.0 && T <= SeedExpires;
			const double Seed = bHandedOver ? SeedTorque : 0.0;
			// What gravity asks of each wheel where the robot stands, where known:
			// the whole of it without a slope handed over, else its difference
			// between the two sides about the slope handed over.
			const bool	 bGravity = bGravityFed && (RammsDrive::DriveFixes() & RammsDrive::FixGravity) != 0;
			const double GravityTurn = bGravity ? 0.5 * (GravityTorque.Y - GravityTorque.X) : 0.0;
			const double GravityAlong = bGravity && !bHandedOver ? 0.5 * (GravityTorque.X + GravityTorque.Y) : 0.0;
			// Eased to rest, and settled where the robot stops (FTorqueHold::SettleSeconds),
			// with the brake ramp (BrakeDeceleration) too: braked that hard the wheels run
			// on past the target's stop, and the loop pulled the robot back over a
			// centimetre after it stopped.
			BeginHold(Forward, Forward, Seed + GravityAlong - GravityTurn, Seed + GravityAlong + GravityTurn, bHandedOver || BrakeDeceleration > 0.0f);
			SeedExpires = -1.0;
			ReleaseElapsed = -1.0;
			if (bParkingBrake)
			{
				// Begun on the brakes (closed until it could hold): the motors
				// take the slope's pull handed over beneath them.
				BrakedAlongTorque = Seed + GravityAlong;
			}
		}
		bIsBraking = true;
		HoldStill(Dt, bHoldBrakes);
	}
	else if (bBrakeUntilHeld)
	{
		// Braked, no torque (the hold that follows starts from the brakes).
		if (!bParkingBrake)
		{
			BrakedAlongTorque = 0.0;
			SetParkingBrake(true);
		}
		bIsBraking = true;
		BaseComponent->SetMotorCommand(LeftMotorId, 0.0f);
		BaseComponent->SetMotorCommand(RightMotorId, 0.0f);
		LeftWheelState.AppliedTorque = RightWheelState.AppliedTorque = 0.0f;
	}
	else if (bDriveModeActive && bHeldForStance)
	{
		// Its wheels are still going down (HoldForStance): drive nothing. A
		// tread spun up in the air touches down spinning.
		bIsBraking = false;
		ApplyWheelTorque(LeftMotorId, LeftWheelBoneName, 0.0f, LeftMotorParams, LeftWheelState);
		ApplyWheelTorque(RightMotorId, RightWheelBoneName, 0.0f, RightMotorParams, RightWheelState);
	}
	else if (bDriveModeActive)
	{
		// Check for braking -- not on a carry's first tick, which is its
		// operator's to be heard on. Parking (bWantPark) brakes to rest first,
		// auto-braking or not, as a power chair decelerates before its brakes
		// close: left to roll, a robot let go going down a ramp never slowed
		// to ParkingBrakeSpeed.
		bIsBraking = !bCarryGrace && (ShouldApplyBrakes() || bWantPark);

		if (bIsBraking)
		{
			// The physics clock's step: 0 when it has not advanced, and nor does the brake ramp.
			ApplyBrakes(static_cast<float>(Dt));
		}
		else if (ControlDt > 0.0f || !bSimClock)
		{
			// Update based on control mode. (Not on a tick the physics has not
			// stepped since the last: there is nothing new to control over, and
			// the commands sent then stand.)
			switch (ControlMode)
			{
				case EDriveControlMode::TorqueControl:
					UpdateTorqueControl(LoopDt);
					break;

				case EDriveControlMode::VelocityControl:
					UpdateVelocityControl(LoopDt);
					bLoopsStand = true;
					break;
			}
		}
		else
		{
			// Driving, but the physics has not stepped: what a hold handed on waits for the
			// loops' next tick (dropped here, a start on such a tick began from nothing).
			bKeepSeed = bPendingSeed;
			bLoopsStand = ControlMode == EDriveControlMode::VelocityControl;
		}
	}
	else if (bHoldInactive)
	{
		// Stood down at rest while the next mode's wheels go down: these still
		// carry the robot, held where they are (again where a reset put them).
		if (!HoldLeft->bActive || !HoldRight->bActive)
		{
			BeginHold(SmoothLeftRate, SmoothRightRate, 0.0, 0.0);
		}
		bIsBraking = true;
		HoldStill(Dt, bHoldBrakes);
	}
	else
	{
		bIsBraking = false;
	}

	// What a hold was holding is for the speed loops' first tick after it; a tick that did not drive
	// drops it (one that would have driven but for the physics not having stepped keeps it).
	if (!bKeepSeed)
	{
		bPendingSeed = false;
	}
	// A tick on which something else had the wheels (a hold, the brakes, another mode) ends the speed loops:
	// their next tick begins them afresh.
	if (!bLoopsStand)
	{
		bSpeedLoopsLive = false;
	}

	// A tick without braking ends the brake ramp: the next braking starts from the robot's speed then.
	if (!bBrakeRampStepped)
	{
		bBrakeRamp = false;
	}
	bBrakeRampStepped = false;

	// Update odometry
	UpdateOdometry(ControlDt);

	// Debug logging
	if (bEnableDebugLogging || bEnableDebugDisplay)
	{
		DebugLogState();
	}
}

void URammsDifferentialDriveController::ApplyDriveInputInternal(FVector2D Input, const TCHAR* SourceLabel)
{
	DriveInput = Input;
	if (!URammsDifferentialDriveLibrary::ApplyDeadZone2D(Input, InputDeadZone).IsNearlyZero())
	{
		// (On the clock a stop's quiet time runs on: a reset waits that long after the stick is let go, whichever way
		// it reached this drive.)
		const URammsRobotBaseComponent* Governing = BaseComponent ? BaseComponent : URammsRobotBaseComponent::FindGoverningBase(this);
		LastOffCentreSeconds = Governing ? Governing->GetStopClockSeconds() : FPlatformTime::Seconds();
		LastOffCentreFrame = Governing ? Governing->GetStopFrameCounter() : GFrameCounter;
	}

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Log, TEXT("[DiffDrive] %s: X=%.3f, Y=%.3f"), SourceLabel, Input.X, Input.Y);
	}

	// Reset integral terms when input changes significantly (prevents windup)
	if (Input.SizeSquared() < 0.01f)
	{
		LeftIntegralError = 0.0f;
		RightIntegralError = 0.0f;
	}
}

void URammsDifferentialDriveController::SetDriveInput(FVector2D Input)
{
	// The pawn writes this every tick from its input bindings (BP Event Tick →
	// Enhanced Input values) — while an external access/autonomy session holds
	// priority, those per-tick writes must not clobber the external command.
	if (IsExternalDriveActive())
	{
		return;
	}
	ApplyDriveInputInternal(Input, TEXT("SetDriveInput"));
}

void URammsDifferentialDriveController::SetExternalDriveInput(FVector2D Input)
{
	LastExternalInputSeconds = FPlatformTime::Seconds();
	ApplyDriveInputInternal(Input, TEXT("SetExternalDriveInput"));
}

bool URammsDifferentialDriveController::IsExternalDriveActive() const
{
	return LastExternalInputSeconds >= 0.0
		&& (FPlatformTime::Seconds() - LastExternalInputSeconds) < ExternalInputHoldSeconds;
}

void URammsDifferentialDriveController::ResetOdometry(FVector Position, FRotator Orientation)
{
	Odometry = URammsDifferentialDriveLibrary::ResetOdometry(Position, Orientation);
	PreviousLeftRotation = LeftWheelState.TotalRotation;
	PreviousRightRotation = RightWheelState.TotalRotation;
}

bool URammsDifferentialDriveController::UsesBase() const
{
	return BaseComponent && BaseComponent->HasBackend();
}

FBodyInstance* URammsDifferentialDriveController::GetWheelBody(FName MotorId, FName BoneName)
{
	if (UsesBase())
	{
		if (USkeletalMeshComponent* BaseMesh = BaseComponent->GetChaosSkeletalMesh())
		{
			const FName ChaosBone = BaseComponent->GetChaosName(MotorId);
			return ChaosBone.IsNone() ? nullptr : BaseMesh->GetBodyInstance(ChaosBone);
		}
		return nullptr;
	}
	return GetBoneBodyInstance(BoneName);
}

FBodyInstance* URammsDifferentialDriveController::GetBoneBodyInstance(FName BoneName)
{
	if (!SkeletalMeshComponent || BoneName == NAME_None)
	{
		return nullptr;
	}

	return SkeletalMeshComponent->GetBodyInstance(BoneName);
}

void URammsDifferentialDriveController::UpdateWheelState(FName MotorId, FName BoneName, FRammsWheelState& OutState)
{
	// The contact-dependent fields (lateral velocity, load, surface friction,
	// slip) need the wheel's simulating Chaos body; the generic motor interface
	// doesn't expose contact data and MuJoCo resolves contact itself. On the
	// base path the body is the one the base's Chaos mapping names (its mesh
	// and the motor's ChaosName), not this controller's legacy bone fields.
	USkeletalMeshComponent* ContactMesh = SkeletalMeshComponent;
	FName					ContactBone = BoneName;
	if (UsesBase())
	{
		if (USkeletalMeshComponent* BaseMesh = BaseComponent->GetChaosSkeletalMesh())
		{
			ContactMesh = BaseMesh;
		}
		ContactBone = BaseComponent->GetChaosName(MotorId);
	}
	FBodyInstance* BodyInst = (ContactMesh && ContactBone != NAME_None) ? ContactMesh->GetBodyInstance(ContactBone) : nullptr;
	const bool	   bHaveBody = BodyInst && BodyInst->IsInstanceSimulatingPhysics();
	const int32	   BoneIndex = bHaveBody ? ContactMesh->GetBoneIndex(ContactBone) : INDEX_NONE;

	if (UsesBase())
	{
		// Base-component path: the wheel joint velocity comes by motor Id.
		OutState.AngularVelocity = BaseComponent->GetMotorVelocity(MotorId);
		OutState.LinearVelocity = OutState.AngularVelocity * WheelRadius;
		if (BoneIndex == INDEX_NONE)
		{
			// No Chaos wheel body to read contact from (MuJoCo, or no bone
			// mapping): neutral contact state, so traction modeling is a
			// pass-through. Say so once if it was asked for.
			OutState.LateralVelocity = 0.0f;
			OutState.SlipRatio = 0.0f;
			OutState.SuspensionLoad = 0.0f;
			OutState.SurfaceFriction = 1.0f;
			if (bEnableSlipModeling && !bWarnedNoContactBody)
			{
				bWarnedNoContactBody = true;
				UE_LOG(LogTemp, Warning, TEXT("[DiffDrive] '%s': slip modeling is enabled but wheel '%s' (motor '%s') has no simulating Chaos body to read contact from — traction modeling is bypassed on this backend."),
					*GetName(), *ContactBone.ToString(), *MotorId.ToString());
			}
			return;
		}
	}
	else
	{
		if (BoneIndex == INDEX_NONE)
		{
			return;
		}

		// Get angular velocity in radians per second
		// Assuming wheel spins around its local Y axis (standard for UE wheel components)
		FVector AngularVelocity = BodyInst->GetUnrealWorldAngularVelocityInRadians();
		// Relative to the body the wheel is mounted on, as an encoder reads it
		// (see FRammsChaosActuationBackend::GetVelocity): the chassis pitching
		// about the axle is not the wheel turning.
		for (FName Mount = ContactMesh->GetParentBone(ContactBone); Mount != NAME_None; Mount = ContactMesh->GetParentBone(Mount))
		{
			const FBodyInstance* MountBody = ContactMesh->GetBodyInstance(Mount);
			if (MountBody && MountBody->IsInstanceSimulatingPhysics())
			{
				AngularVelocity -= MountBody->GetUnrealWorldAngularVelocityInRadians();
				break;
			}
		}

		// Convert to local space to extract the rotation speed around the
		// wheel's spin axis (typically Y axis)
		FTransform SpinTransform = ContactMesh->GetBoneTransform(BoneIndex);
		FVector	   LocalAngularVelocity = SpinTransform.InverseTransformVectorNoScale(AngularVelocity);
		OutState.AngularVelocity = LocalAngularVelocity.Y;

		// Calculate linear velocity at contact point
		OutState.LinearVelocity = OutState.AngularVelocity * WheelRadius;
	}

	// Contact state from the Chaos wheel body (both paths from here on).
	FTransform BoneTransform = ContactMesh->GetBoneTransform(BoneIndex);

	// Get actual linear velocity of the wheel
	FVector WheelVelocity = BodyInst->GetUnrealWorldVelocity();
	FVector ForwardDir = BoneTransform.GetUnitAxis(EAxis::X);
	FVector RightDir = BoneTransform.GetUnitAxis(EAxis::Y);
	float	ActualLinearVel = FVector::DotProduct(WheelVelocity, ForwardDir);

	// Calculate lateral (sideways) velocity for slip resistance
	OutState.LateralVelocity = FVector::DotProduct(WheelVelocity, RightDir);

	// Calculate suspension load (normal force on wheel)
	if (bEnableLoadDependentTraction)
	{
		// Estimate load based on vehicle mass and vertical acceleration
		// Assuming equal weight distribution between wheels
		float GravityForce = VehicleMass * 980.665f;   // Convert kg to Newtons (g = 9.80665 m/s²)
		OutState.SuspensionLoad = GravityForce * 0.5f; // Split between two wheels

		// TODO: Could improve by reading actual suspension compression/force
	}
	else
	{
		OutState.SuspensionLoad = 0.0f;
	}

	// Query surface friction from physical material
	OutState.SurfaceFriction = 1.0f; // Default
	if (bUsePhysicalMaterialFriction)
	{
		// Raycast down from wheel to find ground material
		FVector WheelLocation = BoneTransform.GetLocation();
		FVector TraceStart = WheelLocation;
		FVector TraceEnd = WheelLocation - FVector(0, 0, WheelRadius * 2.0f);

		FHitResult			  HitResult;
		FCollisionQueryParams QueryParams;
		QueryParams.AddIgnoredActor(GetOwner());

		if (GetWorld()->LineTraceSingleByChannel(HitResult, TraceStart, TraceEnd, ECC_Visibility, QueryParams))
		{
			if (HitResult.PhysMaterial.IsValid())
			{
				OutState.SurfaceFriction = HitResult.PhysMaterial->Friction;
			}
		}
	}

	// Calculate slip if enabled
	if (bEnableSlipModeling && FMath::Abs(OutState.LinearVelocity) > SMALL_NUMBER)
	{
		OutState.SlipRatio = URammsDifferentialDriveLibrary::CalculateSlipRatio(
			OutState.LinearVelocity,
			ActualLinearVel);
	}
	else
	{
		OutState.SlipRatio = 0.0f;
	}
}

void URammsDifferentialDriveController::UpdateTorqueControl(float DeltaTime)
{
	// Convert joystick input to differential drive commands (torque values)
	FDifferentialDriveCommand Command = URammsDifferentialDriveLibrary::JoystickToDifferentialDrive(
		OperatorInput(),
		1.0f, // Max value is 1.0, we'll scale by max torque later
		InputDeadZone);

	// Scale to actual torque values
	float LeftTorque = Command.LeftCommand * LeftMotorParams.MaxTorque * TorqueMultiplier;
	float RightTorque = Command.RightCommand * RightMotorParams.MaxTorque * TorqueMultiplier;

	// Get actual angular velocity of the wheelchair base for debug display
	float CurrentTurningSpeed = 0.0f;
	if (AActor* Owner = GetOwner())
	{
		if (UPrimitiveComponent* RootPrimitive = Cast<UPrimitiveComponent>(Owner->GetRootComponent()))
		{
			if (RootPrimitive->IsSimulatingPhysics())
			{
				FVector AngularVelocity = RootPrimitive->GetPhysicsAngularVelocityInDegrees();
				CurrentTurningSpeed = AngularVelocity.Z;
			}
		}
	}

	float AbsTurningSpeed = FMath::Abs(CurrentTurningSpeed);

	// Apply turning speed limit using damping if enabled
	if (MaxTurningSpeed > 0.0f && AbsTurningSpeed > MaxTurningSpeed)
	{
		float TurnSpeedError = AbsTurningSpeed - MaxTurningSpeed;
		float DampingStrength = 0.5f; // Gentler damping - Nm per degree/s of overspeed
		float TurnDampingTorque = TurnSpeedError * DampingStrength;

		// Only apply damping if we're significantly over the limit (>10% overshoot)
		if (TurnSpeedError > MaxTurningSpeed * 0.1f)
		{
			// Oppose the turn: a positive (clockwise / right) yaw rate comes from
			// the left wheel outrunning the right, so take torque from the
			// left and give it to the right.
			float TurnDirection = FMath::Sign(CurrentTurningSpeed);
			LeftTorque -= TurnDirection * TurnDampingTorque;
			RightTorque += TurnDirection * TurnDampingTorque;

			if (bEnableDebugLogging)
			{
				UE_LOG(LogTemp, Log, TEXT("[DiffDrive] Damping turn: %.1f deg/s (max: %.1f), damping torque: %.2f Nm"),
					AbsTurningSpeed, MaxTurningSpeed, TurnDampingTorque);
			}
		}
	}

	// Apply resistive torque that opposes motion (simulates back-EMF, friction, drag).
	// Not below the brakes' deadband (ApplyBrakes): a parked robot's wheels read a
	// few hundredths of a rad/s of solver noise, and answering it put a torque on
	// them every frame, which kept the robot from ever coming to rest (each torque
	// wakes it; it nearly slept and was jolted awake again, rocking at ~2-4 Hz).
	constexpr float ResistiveDeadband = 0.1f; // rad/s
	const auto		Resistive = [this](float AngVel) {
		return FMath::Abs(AngVel) > ResistiveDeadband ? -AngVel * ResistiveTorqueCoefficient : 0.0f;
	};
	float LeftResistiveTorque = Resistive(LeftWheelState.AngularVelocity);
	float RightResistiveTorque = Resistive(RightWheelState.AngularVelocity);

	// Add resistive torque to commanded torque
	LeftTorque += LeftResistiveTorque;
	RightTorque += RightResistiveTorque;

	if (bEnableDebugLogging)
	{
		float LeftRPM = URammsDifferentialDriveLibrary::RadPerSecToRPM(LeftWheelState.AngularVelocity);
		float RightRPM = URammsDifferentialDriveLibrary::RadPerSecToRPM(RightWheelState.AngularVelocity);

		UE_LOG(LogTemp, Log, TEXT("[DiffDrive] TorqueControl - LeftCmd=%.3f, RightCmd=%.3f, LeftTorque=%.3f Nm, RightTorque=%.3f Nm, LeftRPM=%.1f, RightRPM=%.1f, TurnSpeed=%.1f deg/s"),
			Command.LeftCommand, Command.RightCommand, LeftTorque, RightTorque, LeftRPM, RightRPM, AbsTurningSpeed);
	}

	// Store target for debugging
	LeftWheelState.TargetAngularVelocity = Command.LeftCommand;
	RightWheelState.TargetAngularVelocity = Command.RightCommand;

	// Apply torques to wheels
	AddCarryTorque(LeftTorque, RightTorque);
	AddReleaseTorque(LeftTorque, RightTorque);
	ApplyWheelTorque(LeftMotorId, LeftWheelBoneName, LeftTorque, LeftMotorParams, LeftWheelState);
	ApplyWheelTorque(RightMotorId, RightWheelBoneName, RightTorque, RightMotorParams, RightWheelState);
}

FVector2D URammsDifferentialDriveController::StepPitchTorque(double DeltaSeconds)
{
	if ((RammsDrive::DriveFixes() & RammsDrive::FixGrip) == 0)
	{
		PitchTorque = FVector2D(-1.0, -1.0);
	}
	else if (bGravityKnown)
	{
		const double Radius = FMath::Max(WheelRadius, 1.0f) / 100.0;
		const auto	 Most = [this, Radius](double Sign) {
			  const double Force = RammsDrive::PitchDrivingForce(*DriveGround, Sign, DrivePitchShare, HoldDecelerationCmS2);
			  return Force < 0.0 ? -1.0 : Force * Radius;
		};
		PitchTorque = FVector2D(Most(1.0), Most(-1.0));
		PitchTorqueAge = 0.0;
	}
	else
	{
		constexpr double StandsSeconds = 0.25; // a reading drops out for a moment (UpdateGround): the last one stands for it
		PitchTorqueAge += DeltaSeconds;
		if (PitchTorqueAge > StandsSeconds)
		{
			PitchTorque = FVector2D(-1.0, -1.0);
		}
	}
	return FVector2D(PitchTorque.X < 0.0 ? UE_BIG_NUMBER : 0.5 * PitchTorque.X, PitchTorque.Y < 0.0 ? UE_BIG_NUMBER : 0.5 * PitchTorque.Y);
}

void URammsDifferentialDriveController::UpdateVelocityControl(float DeltaTime)
{
	// Convert joystick input to differential drive commands (velocity values).
	// With a MaxTurningSpeed, full steer asks for that yaw rate rather than
	// MaxVelocity at the wheels: a turn in place at full wheel speed can ask
	// more than the motors have against the tyres' scrub, and once both sides
	// saturate they slip unevenly and the robot drifts while it turns.
	FDifferentialDriveCommand VelocityCommand;
	if (MaxTurningSpeed > 0.0f)
	{
		const FVector2D Input = URammsDifferentialDriveLibrary::ApplyDeadZone2D(OperatorInput(), InputDeadZone);
		const float		Forward = FMath::Clamp(Input.Y, -1.0f, 1.0f) * MaxVelocity;
		const float		Turn = FMath::Clamp(Input.X, -1.0f, 1.0f) * FMath::DegreesToRadians(MaxTurningSpeed) * TrackWidth * 0.5f;
		VelocityCommand = FDifferentialDriveCommand(Forward + Turn, Forward - Turn);
		// Over MaxVelocity on either side: both scaled alike, keeping the curvature.
		const float Most = FMath::Max(FMath::Abs(VelocityCommand.LeftCommand), FMath::Abs(VelocityCommand.RightCommand));
		if (Most > MaxVelocity && Most > UE_SMALL_NUMBER)
		{
			VelocityCommand.LeftCommand *= MaxVelocity / Most;
			VelocityCommand.RightCommand *= MaxVelocity / Most;
		}
	}
	else
	{
		VelocityCommand = URammsDifferentialDriveLibrary::JoystickToDifferentialDrive(OperatorInput(), MaxVelocity, InputDeadZone);
	}
	// Asked to go slower (SetDriveSpeedScale): both sides alike, after the
	// stick's own mix and its top speed, so the curve is the one steered.
	RammsDrive::ScaleWheelSpeeds(VelocityCommand.LeftCommand, VelocityCommand.RightCommand, SpeedRequests->Get(Now()));

	// Convert linear velocities to angular velocities
	float LeftTargetAngularVel = VelocityCommand.LeftCommand / WheelRadius;
	float RightTargetAngularVel = VelocityCommand.RightCommand / WheelRadius;

	// Store targets
	LeftWheelState.TargetAngularVelocity = LeftTargetAngularVel;
	RightWheelState.TargetAngularVelocity = RightTargetAngularVel;

	// Calculate velocity errors
	float LeftError = LeftTargetAngularVel - LeftWheelState.AngularVelocity;
	float RightError = RightTargetAngularVel - RightWheelState.AngularVelocity;

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Log, TEXT("[DiffDrive] VelocityControl - LeftTarget=%.3f rad/s, LeftActual=%.3f rad/s, LeftError=%.3f"),
			LeftTargetAngularVel, LeftWheelState.AngularVelocity, LeftError);
		UE_LOG(LogTemp, Log, TEXT("[DiffDrive] VelocityControl - RightTarget=%.3f rad/s, RightActual=%.3f rad/s, RightError=%.3f"),
			RightTargetAngularVel, RightWheelState.AngularVelocity, RightError);
	}

	// How hard the two sides may push the robot, on average, its other wheels staying on the ground (DrivePitchShare).
	const FVector2D MostPush = StepPitchTorque(DeltaTime);
	// What of the two sides' torques is over that: the same off both, so that it turns as it did.
	const auto OverPush = [&MostPush](float LeftAsked, float RightAsked) {
		const double Mean = 0.5 * (static_cast<double>(LeftAsked) + RightAsked);
		return static_cast<float>(Mean - FMath::Clamp(Mean, -MostPush.Y, MostPush.X));
	};

	// What the loops are given beside the wheels' speed errors: gravity's loads
	// where the robot stands (zero on the flat, and where the ground is not
	// known), and a carried motion's pull.
	const int32 Fixes = RammsDrive::DriveFixes();
	const bool	bGravity = bGravityFed && (Fixes & RammsDrive::FixGravity) != 0;
	float		LeftExtra = bGravity ? static_cast<float>(GravityTorque.X) : 0.0f;
	float		RightExtra = bGravity ? static_cast<float>(GravityTorque.Y) : 0.0f;
	if (bGravity && bGravityKnown)
	{
		// And what the robot's own speeding up or slowing asks of the two sides
		// with its centre of mass off the middle between them (a base kept level
		// across a slope): the force that gives its mass the acceleration its
		// wheels show (their smoothed rates' change over the tick; not the
		// torques applied, part of which goes to the other wheels' drag), split
		// so that it does not turn.
		const double Radius = FMath::Max(WheelRadius, 1.0f) / 100.0;
		const double Net = DriveGround->MassKg * Radius * ForwardAcceleration;
		const double Most = 0.25 * FMath::Min(LeftMotorParams.MaxTorque, RightMotorParams.MaxTorque) * TorqueMultiplier;
		const float	 Half = static_cast<float>(FMath::Clamp(0.5 * Radius * RammsDrive::AccelerationTurnForce(*DriveGround, Net), -Most, Most));
		LeftExtra -= Half;
		RightExtra += Half;
	}
	// A hold has just let go: the loops begin with what each wheel was held
	// with (less what is fed forward anyway), not from nothing.
	const bool	bSeed = bPendingSeed && PID_Ki > 0.0f;
	const float LeftSeed = bSeed ? static_cast<float>(PendingSeed.X) - (bGravity ? static_cast<float>(GravityTorque.X) : 0.0f) : 0.0f;
	const float RightSeed = bSeed ? static_cast<float>(PendingSeed.Y) - (bGravity ? static_cast<float>(GravityTorque.Y) : 0.0f) : 0.0f;
	bPendingSeed = false;
	// What a fading ground reading took off the feed this tick, or put back on it
	// (UpdateGround), goes to the loops' integrals or comes from them: the
	// wheels' torque is the same, whichever carries it. (Not with a seed, which
	// already begins the integrals with all that is not fed forward.)
	const bool	bFade = (Fixes & RammsDrive::FixGravity) != 0 && !bSeed && PID_Ki > 0.0f && !GravityFadeDelta.IsNearlyZero(1e-6);
	const float LeftFade = bFade ? static_cast<float>(GravityFadeDelta.X) : 0.0f;
	const float RightFade = bFade ? static_cast<float>(GravityFadeDelta.Y) : 0.0f;

	// The loops at the physics rate, where the robot base's backend runs one:
	// closed once a game tick, a gain sized for the wheel's share of the robot
	// is past stable on a wheel that has let go of the ground (the proportional
	// gain times the tick over a free wheel's own inertia is several times the
	// 2 past which such a loop grows), and the wheel is thrown from one torque
	// limit to the other as it touches down. Not with slip modelling (its
	// traction limits are worked out here each tick).
	if ((Fixes & RammsDrive::FixPhysicsRate) != 0 && UsesBase() && !bEnableSlipModeling && DeltaTime >= SMALL_NUMBER)
	{
		// What is left of a released hold's torque (AddReleaseTorque) is fed forward with the rest.
		float LeftRelease = 0.0f, RightRelease = 0.0f;
		AddReleaseTorque(LeftRelease, RightRelease);
		// A motion carried across a switch (SeedMotion) pulls each wheel towards
		// its speed, and that pull is a loop on the wheel's rate too: it joins
		// this one (its gain on the loop's, the difference of the two targets
		// fed forward), no stiffer than the hold's own rate term -- what the
		// wheel's share of the robot takes. Its gain is half the motor's stall
		// torque per rad/s: with a strong motor, added once a tick, it was past
		// stable on wheels carrying the robot (each frame's torque the opposite
		// of the last and larger, to the motors' limit within a second).
		const double Radius = FMath::Max(WheelRadius, 1.0f);
		const float	 MostCarryGain = static_cast<float>(RammsDrive::TorqueHoldGains(0.5 * FMath::Max(VehicleMass, 1.0f) * FMath::Square(Radius / 100.0), 0.0, Radius, 0.0).Kd);
		// One wheel's loop, as it stands before it is handed down: the motor's
		// torque at this speed either way (its curve), its gain with a carried
		// motion's pull, what is fed forward (with the error-rate term, where a
		// robot has one, once a tick as before), and what the loop would ask now.
		struct FSide
		{
			float Lo = 0.0f, Hi = 0.0f, Kp = 0.0f, FeedForward = 0.0f, Asked = 0.0f, Integral = 0.0f;
		};
		// The loops' first tick since something else had the wheels: their integrals begin with the seed, or
		// from nothing -- not with what a loop left on the motor by whoever drove it last holds (another mode's
		// speed loop on the same wheel: under the loads fed forward here it would hold the slope twice).
		const bool bBegin = !bSpeedLoopsLive;
		const auto Side = [this, DeltaTime, bSeed, bBegin, MostCarryGain](FName MotorId, const FMotorParameters& Motor, const FRammsWheelState& Wheel, float Target, float Error,
							  float PreviousError, float Extra, float Seed, float CarryRate, float Fade) {
			FSide		S;
			const float RPM = URammsDifferentialDriveLibrary::RadPerSecToRPM(Wheel.AngularVelocity);
			S.Hi = URammsDifferentialDriveLibrary::EvaluateMotorTorque(RPM, Motor, UE_BIG_NUMBER);
			S.Lo = URammsDifferentialDriveLibrary::EvaluateMotorTorque(RPM, Motor, -UE_BIG_NUMBER);
			const float CarryGain = CarryWeight > 0.0f ? CarryWeight * FMath::Min(0.5f * Motor.MaxTorque * TorqueMultiplier, MostCarryGain) : 0.0f;
			S.Kp = PID_Kp + CarryGain;
			S.FeedForward = Extra + CarryGain * (CarryRate - Target) + PID_Kd * (Error - PreviousError) / DeltaTime;
			float Integral = Seed;
			if (!bSeed && !bBegin)
			{
				BaseComponent->GetMotorVelocityServoIntegral(MotorId, Integral);
				Integral -= Fade;
			}
			S.Integral = Integral;
			S.Asked = S.Kp * Error + Integral + S.FeedForward;
			return S;
		};
		FSide Left = Side(LeftMotorId, LeftMotorParams, LeftWheelState, LeftTargetAngularVel, LeftError, LeftPreviousError, LeftExtra + LeftRelease,
			LeftSeed, static_cast<float>(CarryWheelRates.X), LeftFade);
		FSide Right = Side(RightMotorId, RightMotorParams, RightWheelState, RightTargetAngularVel, RightError, RightPreviousError,
			RightExtra + RightRelease, RightSeed, static_cast<float>(CarryWheelRates.Y), RightFade);
		// Pushed harder than leaves its other wheels on the ground, both sides' speeds are asked that much less: as far from the
		// speeds the wheels have as gives that push, whatever the stick asks. (Torque, not pace: a speed that is led up to the
		// one asked for runs ahead of the robot, and with the stick pulled back it would be driven on the way it went until it
		// met it.)
		const float Turning = 0.5f * (Left.Asked - Right.Asked);
		const float Push = Left.Kp > 0.0f && Right.Kp > 0.0f ? OverPush(Left.Asked, Right.Asked) : 0.0f;
		const float LeftPush = Push != 0.0f ? Push / Left.Kp : 0.0f, RightPush = Push != 0.0f ? Push / Right.Kp : 0.0f;
		Left.Asked -= Push;
		Right.Asked -= Push;
		// One side asked for more than its motor has: both sides' speeds are
		// asked that much less, so that what the two sides hold against each
		// other stands (a slope's turning moment, a turn being steered) and the
		// robot speeds up as fast as the weaker side lets it. Clamped each on
		// its own, the side that needs more (the uphill wheel across a slope)
		// lost it, and a full-stick start across a slope turned the robot.
		float LeftShift = 0.0f, RightShift = 0.0f; // rad/s, taken off the targets: the same torque off both sides
		if (Left.Kp > 0.0f && Right.Kp > 0.0f)
		{
			const float Over = FMath::Max3(Left.Asked - Left.Hi, Right.Asked - Right.Hi, 0.0f);
			const float Under = FMath::Max3(Left.Lo - Left.Asked, Right.Lo - Right.Asked, 0.0f);
			// (Both ways at once -- a turn in place past both motors -- is left to the clamps.)
			const float Torque = (Over > 0.0f && Under <= 0.0f) ? Over : ((Under > 0.0f && Over <= 0.0f) ? -Under : 0.0f);
			LeftShift = Torque / Left.Kp;
			RightShift = Torque / Right.Kp;
			// Only ever to slow the robot along the way it is asked to go, and at most to
			// a stand. Asked to turn on the spot (no way asked at all) with one motor past
			// its limit -- across a slope, once the turn has it facing up or down -- the
			// same taken off both sides' speeds is a speed asked the other way: the robot
			// rolls off down the slope, the motor asks for more the faster it rolls, and
			// more is taken off. And taken off so as to add to the speed asked, it drives
			// the robot on past what its operator asked for. Both are left to the clamps.
			const float Way = 0.5f * (LeftTargetAngularVel + RightTargetAngularVel);
			const float Off = 0.5f * (LeftShift + RightShift);
			const float Share = (Way * Off > 0.0f) ? FMath::Min(1.0f, FMath::Abs(Way) / FMath::Abs(Off)) : 0.0f;
			LeftShift *= Share;
			RightShift *= Share;
		}
		// Nor more than that push within the tick, at the physics rate (a wheel that lets go of the ground, or a long tick).
		if (MostPush.Y < UE_BIG_NUMBER)
		{
			Left.Lo = FMath::Max(Left.Lo, FMath::Min(static_cast<float>(-MostPush.Y) + Turning, 0.0f));
			Right.Lo = FMath::Max(Right.Lo, FMath::Min(static_cast<float>(-MostPush.Y) - Turning, 0.0f));
		}
		if (MostPush.X < UE_BIG_NUMBER)
		{
			Left.Hi = FMath::Min(Left.Hi, FMath::Max(static_cast<float>(MostPush.X) + Turning, 0.0f));
			Right.Hi = FMath::Min(Right.Hi, FMath::Max(static_cast<float>(MostPush.X) - Turning, 0.0f));
		}
		const auto Servo = [this, bSeed, bFade, bBegin](FName MotorId, const FSide& S, FRammsWheelState& Wheel, float Target, float Shift, float PushShift, float Seed) {
			FRammsVelocityGains Gains;
			Gains.Kp = S.Kp;
			Gains.Ki = PID_Ki;
			Gains.MaxIntegralTorque = PID_Ki * PID_IntegralMax;
			FRammsVelocityServoExtras Extras;
			Extras.FeedForwardTorque = S.FeedForward;
			Extras.bSetIntegral = bSeed || bFade || bBegin;
			Extras.Integral = bSeed ? Seed : S.Integral;
			// (The loop's gain changes as a carried motion's pull fades: what its integral holds stands.)
			Extras.bKeepIntegral = true;
			if (!(S.Lo < S.Hi) || !BaseComponent->SetMotorVelocityServo(MotorId, Target - Shift - PushShift, Gains, S.Lo, S.Hi, Extras))
			{
				return false;
			}
			Wheel.AppliedTorque = FMath::Clamp(S.Asked - S.Kp * Shift, S.Lo, S.Hi);
			return true;
		};
		float	   LeftPrevious = LeftError, RightPrevious = RightError;
		const bool bLeft = Servo(LeftMotorId, Left, LeftWheelState, LeftTargetAngularVel, LeftShift, LeftPush, LeftSeed);
		const bool bRight = bLeft && Servo(RightMotorId, Right, RightWheelState, RightTargetAngularVel, RightShift, RightPush, RightSeed);
		if (bLeft && bRight)
		{
			LeftPreviousError = LeftPrevious;
			RightPreviousError = RightPrevious;
			// (The loops' integrals are the backend's; these start afresh if the loops come back here.)
			LeftIntegralError = RightIntegralError = 0.0f;
			bServoLoops = true;
			bSpeedLoopsLive = true;
			return;
		}
		// One wheel refused (the backend runs no such loop, or not yet): both here.
	}
	if (bSeed)
	{
		LeftIntegralError = LeftSeed / PID_Ki;
		RightIntegralError = RightSeed / PID_Ki;
	}
	else if (bFade)
	{
		LeftIntegralError -= LeftFade / PID_Ki;
		RightIntegralError -= RightFade / PID_Ki;
	}

	const float LeftIntegralWas = LeftIntegralError, RightIntegralWas = RightIntegralError;
	// Calculate PID control outputs (torque)
	float LeftTorque = CalculatePID(LeftError, LeftIntegralError, LeftPreviousError, DeltaTime);
	float RightTorque = CalculatePID(RightError, RightIntegralError, RightPreviousError, DeltaTime);

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Log, TEXT("[DiffDrive] VelocityControl - PID Output: LeftTorque=%.3f Nm, RightTorque=%.3f Nm"),
			LeftTorque, RightTorque);
	}

	// Apply torques to wheels
	LeftTorque += LeftExtra;
	RightTorque += RightExtra;
	AddCarryTorque(LeftTorque, RightTorque);
	AddReleaseTorque(LeftTorque, RightTorque);
	if (const float Push = OverPush(LeftTorque, RightTorque); Push != 0.0f)
	{
		LeftTorque -= Push;
		RightTorque -= Push;
		// (Nor do the loops' integrals grow on what is not given: they would drive the robot on with it once the stick is back.)
		LeftIntegralError = LeftIntegralWas;
		RightIntegralError = RightIntegralWas;
	}
	ApplyWheelTorque(LeftMotorId, LeftWheelBoneName, LeftTorque, LeftMotorParams, LeftWheelState);
	ApplyWheelTorque(RightMotorId, RightWheelBoneName, RightTorque, RightMotorParams, RightWheelState);
}

void URammsDifferentialDriveController::UpdateGround(double DeltaSeconds)
{
	bGravityKnown = false;
	bSupportKnown = false;
	bLeftBears = bRightBears = true;
	GroundSlopeDeg = FVector2D::ZeroVector;
	*DriveGround = RammsDrive::FDriveGround();
	if (!UsesBase() || (!bDriveModeActive && !bHoldInactive)
		|| (RammsDrive::DriveFixes() & (RammsDrive::FixGravity | RammsDrive::FixGrip | RammsDrive::FixPhysicsRate)) == 0)
	{
		// Not this drive's robot to read: nothing is fed forward, and nothing is kept for later.
		ResetGravityFeed();
		return;
	}
	// Over a tenth of a second of the physics: one step's contact forces swing
	// far wider than what a wheel carries.
	constexpr float		WindowSeconds = 0.1f;
	FRammsGroundSupport Support;
	const FName			Wheels[] = { LeftMotorId, RightMotorId };
	if (BaseComponent->GetGroundSupport(Wheels, WindowSeconds, Support) && Support.Wheels.Num() == 2)
	{
		bSupportKnown = true;
		bLeftBears = Support.Wheels[0].bBearing;
		bRightBears = Support.Wheels[1].bBearing;
		*DriveGround = RammsDrive::ReduceGround(Support);
	}
	if (DriveGround->bValid)
	{
		bGravityKnown = true;
		GroundSlopeDeg = FVector2D(DriveGround->GradeDeg, DriveGround->CrossFallDeg);
		// Within what each motor has (what the stick's full torque is).
		const double	MostLeft = LeftMotorParams.MaxTorque * TorqueMultiplier;
		const double	MostRight = RightMotorParams.MaxTorque * TorqueMultiplier;
		const FVector2D Torques = RammsDrive::GravityWheelTorques(*DriveGround, WheelRadius);
		GravityModel = FVector2D(FMath::Clamp(Torques.X, -MostLeft, MostLeft), FMath::Clamp(Torques.Y, -MostRight, MostRight));
	}
	// A reading drops out when a drive wheel bears nothing for a moment (a bump,
	// a kerb's edge, the robot rocking as it brakes). The slope has not gone
	// with it: the last reading stands for GravityHoldOverSeconds of the
	// physics' time, and only then fades out, over GravityBlendSeconds; a
	// reading that returns after that fades in as long. Stepped off the wheels
	// in one tick, and back on over what the loops' integrals had found
	// meanwhile, the whole of gravity's torque was a jolt each way. And what
	// the fade takes off the wheels or puts back on them is handed to the speed
	// loops' integrals, or taken from them, tick by tick (GravityFadeDelta,
	// UpdateVelocityControl), so that the wheels' torque does not change by
	// the fade at all where the loops have integrals. (The first reading since
	// the drive took the robot stands at once: there is nothing it steps from.)
	constexpr double GravityHoldOverSeconds = 0.25;
	constexpr double GravityBlendSeconds = 0.2;
	const double	 Dt = FMath::Max(DeltaSeconds, 0.0);
	const double	 BlendWas = GravityBlend;
	GravityUnknownSeconds = bGravityKnown ? 0.0 : GravityUnknownSeconds + Dt;
	GravityFadeDelta = FVector2D::ZeroVector;
	if (bGravityKnown && !bGravityEverKnown)
	{
		bGravityEverKnown = true;
		GravityBlend = 1.0;
	}
	else
	{
		const bool	 bStands = bGravityKnown || (bGravityEverKnown && GravityUnknownSeconds <= GravityHoldOverSeconds);
		const double Step = Dt / GravityBlendSeconds;
		GravityBlend = bStands ? FMath::Min(1.0, GravityBlend + Step) : FMath::Max(0.0, GravityBlend - Step);
		GravityFadeDelta = (GravityBlend - BlendWas) * GravityModel;
	}
	bGravityFed = GravityBlend > 0.0;
	GravityTorque = GravityBlend * GravityModel;
}

void URammsDifferentialDriveController::ResetGravityFeed()
{
	bGravityFed = false;
	bGravityEverKnown = false;
	GravityUnknownSeconds = 0.0;
	GravityFadeDelta = FVector2D::ZeroVector;
	GravityBlend = 0.0;
	GravityModel = FVector2D::ZeroVector;
	GravityTorque = FVector2D::ZeroVector;
	PitchTorque = FVector2D(-1.0, -1.0);
	PitchTorqueAge = 0.0;
}

void URammsDifferentialDriveController::HandOnHeldLoads(const FVector2D& Held)
{
	const FVector2D Loads = RammsDrive::ReleaseLoads(Held, GravityTorque, bGravityFed);
	if (PID_Ki > 0.0f)
	{
		// The loops' integrals begin with them (less what is fed forward anyway).
		PendingSeed = Loads;
		bPendingSeed = true;
		ReleaseTorque = FVector2D::ZeroVector;
		ReleaseElapsed = -1.0;
		return;
	}
	// Loops with no integral have nothing to begin with them: what is not fed
	// forward anyway fades out over HoldReleaseSeconds, as a released hold's
	// torque always did.
	bPendingSeed = false;
	ReleaseTorque = Loads - (bGravityFed ? GravityTorque : FVector2D::ZeroVector);
	ReleaseElapsed = 0.0;
}

FVector URammsDifferentialDriveController::GetCentreOfMassOffsetCm() const
{
	return bGravityKnown ? 100.0 * FVector(DriveGround->CentreAheadM, DriveGround->CentreRightM, DriveGround->CentreHeightM) : FVector::ZeroVector;
}

float URammsDifferentialDriveController::GetSupportBehindCm() const
{
	return bGravityKnown ? static_cast<float>(100.0 * DriveGround->SupportBehindM) : 0.0f;
}

bool URammsDifferentialDriveController::HeldLoads(FVector2D& OutHeld) const
{
	if (!UsesBase())
	{
		return false;
	}
	if (bParkingBrake)
	{
		// Braked: the motor's torque beneath the brake and what the brake holds.
		float Left = 0.0f, Right = 0.0f;
		if (!BaseComponent->GetMotorBrakeLoad(LeftMotorId, Left) || !BaseComponent->GetMotorBrakeLoad(RightMotorId, Right))
		{
			return false;
		}
		const double Along = (HoldLeft->bActive && HoldRight->bActive) ? BrakedAlongTorque : 0.0;
		OutHeld = FVector2D(Along + Left, Along + Right);
		return true;
	}
	if (!HoldLeft->bActive || !HoldRight->bActive)
	{
		return false;
	}
	// Under the torque hold: at rest its whole torque is the wheel's load; still
	// braking, only its integral is (the rest brakes the robot).
	const auto Load = [](const RammsDrive::FTorqueHold& Hold) {
		return Hold.bFree ? 0.0 : (Hold.TargetRate == 0.0 ? Hold.LastTorque : Hold.Integral);
	};
	OutHeld = FVector2D(Load(*HoldLeft), Load(*HoldRight));
	return true;
}

double URammsDifferentialDriveController::HoldTorqueNm(FName MotorId, const FMotorParameters& Motor) const
{
	// A brake, not a drive: with a robot base the hold may use the whole torque
	// the actuator takes (its registry range), not only the MaxTorque the stick
	// scales to -- a slope's pull on a wheel can be more than that. Without
	// one, the motor model's.
	double			Most = Motor.MaxTorque * TorqueMultiplier;
	FRammsMotorSpec Spec;
	if (UsesBase() && BaseComponent->GetMotorSpec(MotorId, Spec) && Spec.ControlRange.X < Spec.ControlRange.Y)
	{
		Most = FMath::Max(Most, FMath::Min(FMath::Abs(static_cast<double>(Spec.ControlRange.X)), FMath::Abs(static_cast<double>(Spec.ControlRange.Y))));
	}
	return Most;
}

float URammsDifferentialDriveController::GetStopDecelerationNowCmS2(float TravelSign) const
{
	if (TravelSign == 0.0f)
	{
		return 0.0f;
	}
	// As StepHold brakes a stop's targets: the programmed deceleration, within the grip and pitching bounds (read
	// here from this tick's ground, as ReadHoldGrip reads them when a hold begins), then the motors' torque share.
	const bool bRamp = BrakeDeceleration > 0.0f;
	double	   Decel = bRamp ? static_cast<double>(BrakeDeceleration) : HoldDecelerationCmS2;
	if (!CanHoldWithTorque())
	{
		return static_cast<float>(Decel);
	}
	if ((RammsDrive::DriveFixes() & RammsDrive::FixGrip) != 0 && bGravityKnown)
	{
		const double Bound = RammsDrive::GripBrakingDecel(*DriveGround, TravelSign > 0.0f ? 1.0 : -1.0, RammsDrive::BrakingGripShare,
			RammsDrive::BrakingPitchShareNow(BrakePitchShare));
		if (Bound >= 0.0)
		{
			Decel = FMath::Min(Decel, FMath::Max(Bound, HoldDecelerationCmS2));
		}
	}
	const double Radius = FMath::Max(WheelRadius, 1.0f);
	const double Inertia = 0.5 * FMath::Max(VehicleMass, 1.0f) * FMath::Square(Radius / 100.0);
	const double TorqueShare = RammsDrive::TorqueDecelShareNow(BrakeMotorTorqueShare);
	const double Left = RammsDrive::TorqueHoldGains(Inertia, HoldTorqueNm(LeftMotorId, LeftMotorParams), Radius, Decel, 0.0, 0.0, TorqueShare).Decel;
	const double Right = RammsDrive::TorqueHoldGains(Inertia, HoldTorqueNm(RightMotorId, RightMotorParams), Radius, Decel, 0.0, 0.0, TorqueShare).Decel;
	return static_cast<float>(FMath::Min(Left, Right) * Radius);
}

void URammsDifferentialDriveController::StepHold(double DeltaSeconds)
{
	// The wheel's share of the robot about its axle: half the mass at the
	// wheel's radius. The loop's gains follow from it (RammsDrive::TorqueHoldGains).
	const double Radius = FMath::Max(WheelRadius, 1.0f);
	const double Inertia = 0.5 * FMath::Max(VehicleMass, 1.0f) * FMath::Square(Radius / 100.0);
	const auto	 HoldTorque = [this](FName MotorId, const FMotorParameters& Motor) { return HoldTorqueNm(MotorId, Motor); };
	// Braked to rest as the brake ramp brakes (BrakeDeceleration, eased in over
	// BrakeRampInSeconds and, the stick let go, eased out as long), so a robot stops
	// alike on either backend; without the ramp, gently, as before (HoldDecelerationCmS2).
	const int32	 Fixes = RammsDrive::DriveFixes();
	const bool	 bRamp = BrakeDeceleration > 0.0f;
	double		 Decel = bRamp ? static_cast<double>(BrakeDeceleration) : HoldDecelerationCmS2;
	// No harder than the drive wheels grip and the rest of the robot stays down
	// with the weight moving along the robot as it brakes (as worked out when
	// the hold began, where the ground is known -- or on the first tick after
	// on which it is, while the targets still brake: a hold begun on a tick
	// without a reading was not bounded at all), nor, for that, softer than
	// the gentle braking without a ramp.
	if (HoldLeft->TargetRate != 0.0 || HoldRight->TargetRate != 0.0)
	{
		ReadHoldGrip();
	}
	const bool bGrip = (Fixes & RammsDrive::FixGrip) != 0 && HoldGripDecel >= 0.0;
	if (bGrip)
	{
		Decel = FMath::Min(Decel, FMath::Max(HoldGripDecel, HoldDecelerationCmS2));
	}
	const double RampIn = bRamp ? static_cast<double>(BrakeRampInSeconds) : 0.0;
	// (The robot's own stop: the share of the motors' torque its deceleration may ask for.)
	const double				 TorqueShare = RammsDrive::TorqueDecelShareNow(BrakeMotorTorqueShare);
	RammsDrive::FTorqueHoldGains GainsL = RammsDrive::TorqueHoldGains(Inertia, HoldTorque(LeftMotorId, LeftMotorParams), Radius, Decel, RampIn, RampIn, TorqueShare);
	RammsDrive::FTorqueHoldGains GainsR = RammsDrive::TorqueHoldGains(Inertia, HoldTorque(RightMotorId, RightMotorParams), Radius, Decel, RampIn, RampIn, TorqueShare);
	GainsL.bLegacyTiming = GainsR.bLegacyTiming = (Fixes & RammsDrive::FixHoldTiming) == 0;
	if (HoldLeft->TargetRate != 0.0 || HoldRight->TargetRate != 0.0)
	{
		// What this stop brakes at and which bound set it: read-outs only.
		const double Programmed = bRamp ? static_cast<double>(BrakeDeceleration) : HoldDecelerationCmS2;
		LastStopDecel = FMath::Min(GainsL.Decel, GainsR.Decel) * Radius;
		LastStopBound = LastStopDecel < Decel - 1e-6 ? ERammsStopBound::MotorTorque
													 : (bGrip && Decel < Programmed ? (bHoldGripByPitch ? ERammsStopBound::Pitch : ERammsStopBound::Grip) : ERammsStopBound::Programmed);
	}
	if (bGrip)
	{
		GainsL.MaxDecel = GainsR.MaxDecel = FMath::Max(HoldGripDecel, HoldDecelerationCmS2) / Radius;
	}
	// Braked as one with the robot's centre of mass off the middle between the
	// two wheels (a base kept level across a slope), the braking wants more of
	// the side the mass is nearer to, or it turns the robot: that side's share
	// fed forward, from the braking the targets did over the last tick.
	if (bGravityKnown && (Fixes & RammsDrive::FixGravity) != 0 && HoldLeft->bActive && HoldRight->bActive && !HoldLeft->bFree && !HoldRight->bFree)
	{
		const double Braking = 0.5 * (HoldLeft->ServoAcceleration + HoldRight->ServoAcceleration); // rad/s^2
		const double Net = DriveGround->MassKg * (Radius / 100.0) * Braking;
		const double Half = 0.5 * (Radius / 100.0) * RammsDrive::AccelerationTurnForce(*DriveGround, Net);
		HoldLeft->FeedForward = -Half;
		HoldRight->FeedForward = Half;
	}
	// A wheel the ground does not bear is let go of (FTorqueHold::bBearing), where the backend says.
	if (bSupportKnown && (Fixes & RammsDrive::FixPhysicsRate) != 0)
	{
		HoldLeft->bBearing = bLeftBears;
		HoldRight->bBearing = bRightBears;
		// ...and held again the moment it bears, where the rate term runs at the physics rate.
		HoldLeft->bRearmBearing = HoldRight->bRearmBearing = true;
	}
	// The two sides held as one robot: braked alike, on their mean rate, and
	// neither turning it back by more than HoldTurnErrorCm of tread travel
	// against the other.
	double PairLeft = 0.0, PairRight = 0.0;
	RammsDrive::StepTorqueHoldPair(*HoldLeft, LeftAngle, LeftWheelState.AngularVelocity, *HoldRight, RightAngle, RightWheelState.AngularVelocity,
		DeltaSeconds, GainsL, GainsR, HoldTurnErrorCm / Radius, PairLeft, PairRight);
	const float LeftTorque = static_cast<float>(PairLeft);
	const float RightTorque = static_cast<float>(PairRight);
	LeftWheelState.TargetAngularVelocity = static_cast<float>(HoldLeft->TargetRate);
	RightWheelState.TargetAngularVelocity = static_cast<float>(HoldRight->TargetRate);
	if (UsesBase())
	{
		// Straight to the actuator (its range clamps it), past the motor model:
		// where the backend runs a loop at the physics rate, the part that
		// answers the wheel's rate there (FTorqueHold::ServoDamping), the rest
		// fed forward; else the whole torque, once a tick.
		const auto Command = [this, Fixes](FName MotorId, const RammsDrive::FTorqueHold& Hold, const RammsDrive::FTorqueHoldGains& Gains, float Torque) {
			if ((Fixes & RammsDrive::FixPhysicsRate) != 0 && Hold.bActive && !Hold.bFree && Hold.ServoDamping > 0.0 && Gains.MaxTorque > 0.0)
			{
				FRammsVelocityGains Loop;
				Loop.Kp = static_cast<float>(Hold.ServoDamping);
				FRammsVelocityServoExtras Extras;
				Extras.TargetAcceleration = static_cast<float>(Hold.ServoAcceleration);
				Extras.FeedForwardTorque = static_cast<float>(Hold.ServoStatic);
				// (Its integral is the hold's own, in what is fed forward: none of the speed loop's stays under it.)
				Extras.bSetIntegral = true;
				Extras.Integral = 0.0f;
				if (BaseComponent->SetMotorVelocityServo(MotorId, static_cast<float>(Hold.ServoRate), Loop, -static_cast<float>(Gains.MaxTorque),
						static_cast<float>(Gains.MaxTorque), Extras))
				{
					bServoLoops = true;
					return;
				}
			}
			BaseComponent->SetMotorCommand(MotorId, Torque);
		};
		Command(LeftMotorId, *HoldLeft, GainsL, LeftTorque);
		Command(RightMotorId, *HoldRight, GainsR, RightTorque);
		LeftWheelState.AppliedTorque = LeftTorque;
		RightWheelState.AppliedTorque = RightTorque;
	}
	else
	{
		ApplyWheelTorque(LeftMotorId, LeftWheelBoneName, LeftTorque, LeftMotorParams, LeftWheelState);
		ApplyWheelTorque(RightMotorId, RightWheelBoneName, RightTorque, RightMotorParams, RightWheelState);
	}
	// The control mode's own state starts afresh when the hold lets go.
	LeftIntegralError = RightIntegralError = 0.0f;
}

bool URammsDifferentialDriveController::CanHoldWithTorque() const
{
	return UsesBase() && BaseComponent->SimulatesMotorJoint(LeftMotorId) && BaseComponent->SimulatesMotorJoint(RightMotorId);
}

bool URammsDifferentialDriveController::HasHoldBrakes() const
{
	return UsesBase() && RammsDrive::HoldBrakesEnabled() && BaseComponent->HasMotorBrake(LeftMotorId) && BaseComponent->HasMotorBrake(RightMotorId);
}

bool URammsDifferentialDriveController::IsHoldAtRest() const
{
	// The robot's way, not each wheel: the two turning against each other at
	// rest is a slope across the robot turning it, which the brakes are for.
	const double Slow = HoldBrakeSpeedCmS / FMath::Max(WheelRadius, 1.0f);
	return HoldLeft->bActive && HoldRight->bActive && !HoldLeft->bFree && !HoldRight->bFree && HoldLeft->TargetRate == 0.0
		&& HoldRight->TargetRate == 0.0 && FMath::Abs(0.5 * (SmoothLeftRate + SmoothRightRate)) < Slow;
}

void URammsDifferentialDriveController::HoldStill(double DeltaSeconds, bool bBrakes)
{
	const double Forward = 0.5 * (SmoothLeftRate + SmoothRightRate);
	if (bBrakes && bParkingBrake && FMath::Abs(Forward) * FMath::Max(WheelRadius, 1.0f) > HoldBrakeSlipCmS)
	{
		// The brakes give way (a slope steeper than they hold): the hold takes
		// the robot again from where it is and brakes it to rest.
		SetParkingBrake(false);
		BeginHold(Forward, Forward, BrakedAlongTorque, BrakedAlongTorque);
	}
	if (bBrakes && bParkingBrake)
	{
		// Braked: the motors go on holding the slope's pull beneath the brakes,
		// and the hold's loop waits (its integral would only wind up against them).
		const float Along = static_cast<float>(BrakedAlongTorque);
		BaseComponent->SetMotorCommand(LeftMotorId, Along);
		BaseComponent->SetMotorCommand(RightMotorId, Along);
		// What it applies, for a release to hand on (ReleaseHold).
		HoldLeft->LastTorque = HoldRight->LastTorque = BrakedAlongTorque;
		LeftWheelState.AppliedTorque = RightWheelState.AppliedTorque = Along;
		LeftWheelState.TargetAngularVelocity = RightWheelState.TargetAngularVelocity = 0.0f;
		LeftIntegralError = RightIntegralError = 0.0f;
		return;
	}
	StepHold(DeltaSeconds);
	if (bBrakes && IsHoldAtRest())
	{
		BrakedAlongTorque = 0.5 * (HoldLeft->LastTorque + HoldRight->LastTorque);
		SetParkingBrake(true);
	}
}

bool URammsDifferentialDriveController::HoldsRobotStill() const
{
	return bHoldWhenIdle && CanHoldWithTorque() && RammsDrive::HoldWhenIdleEnabled();
}

void URammsDifferentialDriveController::BeginHold(double ForwardLeft, double ForwardRight, double InitialLeft, double InitialRight, bool bEase)
{
	HoldLeft->Begin(LeftAngle, ForwardLeft, InitialLeft, bEase);
	HoldRight->Begin(RightAngle, ForwardRight, InitialRight, bEase);
	// What the wheels grip braking from this way, as the robot stands now:
	// worked out once for the braking (the loads it follows from move as the
	// robot brakes).
	const double Travel = 0.5 * (ForwardLeft + ForwardRight);
	HoldTravelSign = Travel > 0.0 ? 1.0 : (Travel < 0.0 ? -1.0 : 0.0);
	bHoldGripRead = false;
	HoldGripDecel = -1.0;
	ReadHoldGrip();
}

void URammsDifferentialDriveController::ReadHoldGrip()
{
	if (bHoldGripRead || HoldTravelSign == 0.0 || !bGravityKnown)
	{
		return;
	}
	// (Nothing to say where the robot stands this tick -- the rest of it off the ground for a moment: asked again on the next.)
	const double Bound = RammsDrive::GripBrakingDecel(*DriveGround, HoldTravelSign, RammsDrive::BrakingGripShare, RammsDrive::BrakingPitchShareNow(BrakePitchShare));
	if (Bound >= 0.0)
	{
		bHoldGripRead = true;
		HoldGripDecel = Bound;
		// (For the read-out: was it the tyres or the pitching that bound it?)
		const double Tyres = RammsDrive::GripBrakingDecel(*DriveGround, HoldTravelSign, RammsDrive::BrakingGripShare, 0.0);
		bHoldGripByPitch = Tyres < 0.0 || Bound < Tyres - 1e-9;
	}
}

void URammsDifferentialDriveController::ResetHoldState()
{
	HoldLeft->End();
	HoldRight->End();
	ReleaseElapsed = -1.0;
	LeftAngleSource->Reset();
	RightAngleSource->Reset();
	SmoothLeftRate = SmoothRightRate = 0.0;
	bSmoothRatesSet = false;
	SeedExpires = -1.0;
	bStoodDownHeld = false;
	bPendingSeed = false;
	bSpeedLoopsLive = false;
	ResetGravityFeed();
	// Its wheels are back where a reset put them; brake them afresh once at rest.
	SetParkingBrake(false);
}

void URammsDifferentialDriveController::SeedGroundSlope(float ForwardGradeDeg, float RobotMassKg)
{
	SeedExpires = -1.0;
	if (!bDriveModeActive || !CanHoldWithTorque())
	{
		return;
	}
	// Each drive wheel's share of the pull: the two carry the robot along its
	// way (its other wheels, stood on, roll free), as far as the actuator goes.
	const double Mass = RobotMassKg > 0.0f ? RobotMassKg : FMath::Max(VehicleMass, 1.0f);
	double		 Most = FMath::Max(LeftMotorParams.MaxTorque, RightMotorParams.MaxTorque) * TorqueMultiplier;
	for (const FName MotorId : { LeftMotorId, RightMotorId })
	{
		FRammsMotorSpec Spec;
		if (BaseComponent->GetMotorSpec(MotorId, Spec) && Spec.ControlRange.X < Spec.ControlRange.Y)
		{
			Most = FMath::Max(Most, FMath::Min(FMath::Abs(static_cast<double>(Spec.ControlRange.X)), FMath::Abs(static_cast<double>(Spec.ControlRange.Y))));
		}
	}
	SeedTorque = FMath::Clamp(RammsDrive::GroundHoldTorque(Mass, ForwardGradeDeg, WheelRadius, 2), -Most, Most);
	SeedExpires = Now() + SeedValidSeconds;
}

void URammsDifferentialDriveController::HoldWheelsWhileInactive(bool bHold)
{
	if (bDriveModeActive)
	{
		bHoldInactive = false;
		return;
	}
	if (bHold && bHoldWhenIdle && CanHoldWithTorque() && RammsDrive::HoldWhenIdleEnabled())
	{
		// Carrying on with what this mode's own hold held as it was stood down
		// (on a slope, the slope's pull): begun again from zero, the robot
		// would sag a centimetre or two before the integral found it.
		const FVector2D Carried = bStoodDownHeld ? StoodDownIntegral : FVector2D::ZeroVector;
		bStoodDownHeld = false;
		BeginHold(SmoothLeftRate, SmoothRightRate, Carried.X, Carried.Y);
		bHoldInactive = true;
		// And at once: standing down wrote no torque to these wheels, and the
		// next tick is a frame away.
		StepHold(0.0);
		return;
	}
	if (bHoldInactive)
	{
		// Let go, as standing down does.
		bHoldInactive = false;
		HoldLeft->End();
		HoldRight->End();
		SetParkingBrake(false);
		if (UsesBase())
		{
			for (const FName MotorId : { LeftMotorId, RightMotorId })
			{
				BaseComponent->ClearMotorVelocityCommand(MotorId);
				BaseComponent->SetMotorCommand(MotorId, 0.0f);
			}
		}
	}
}

void URammsDifferentialDriveController::SetParkingBrake(bool bEngage)
{
	if (bEngage == bParkingBrake || !UsesBase())
	{
		return;
	}
	if (!bEngage)
	{
		BaseComponent->SetMotorBrake(LeftMotorId, false);
		BaseComponent->SetMotorBrake(RightMotorId, false);
		bParkingBrake = false;
		return;
	}
	const bool bLeft = BaseComponent->SetMotorBrake(LeftMotorId, true);
	const bool bRight = BaseComponent->SetMotorBrake(RightMotorId, true);
	bParkingBrake = bLeft && bRight;
	if (!bParkingBrake)
	{
		// One side alone would slew the robot about the braked wheel.
		BaseComponent->SetMotorBrake(LeftMotorId, false);
		BaseComponent->SetMotorBrake(RightMotorId, false);
	}
}

void URammsDifferentialDriveController::ReleaseHold()
{
	// Only what held the robot along its way (the two sides' mean: a slope's
	// pull) fades out into the control mode's torque; what the two sides held
	// against each other -- the robot a little twisted between them -- goes at
	// once: faded out, it would turn the robot as it moves off.
	// In velocity control the two speed loops begin with the wheels' loads
	// instead (RammsDrive::ReleaseLoads: gravity's where the ground is known,
	// else what held the robot along its way), and nothing is faded -- unless
	// the loops have no integral to begin with them (HandOnHeldLoads).
	FVector2D Held;
	if (bDriveModeActive && ControlMode == EDriveControlMode::VelocityControl && (RammsDrive::DriveFixes() & RammsDrive::FixGravity) != 0
		&& HeldLoads(Held))
	{
		HandOnHeldLoads(Held);
		HoldLeft->End();
		HoldRight->End();
		return;
	}
	const double Left = HoldLeft->bActive ? HoldLeft->LastTorque : 0.0;
	const double Right = HoldRight->bActive ? HoldRight->LastTorque : 0.0;
	const double Along = (HoldLeft->bActive && HoldRight->bActive) ? 0.5 * (Left + Right) : 0.0;
	ReleaseTorque = (HoldLeft->bActive && HoldRight->bActive) ? FVector2D(Along, Along) : FVector2D(Left, Right);
	ReleaseElapsed = 0.0;
	HoldLeft->End();
	HoldRight->End();
}

void URammsDifferentialDriveController::AddReleaseTorque(float& LeftTorque, float& RightTorque) const
{
	if (ReleaseElapsed < 0.0)
	{
		return;
	}
	// What held the robot fades into the operator's command over
	// HoldReleaseSeconds: on a slope it was holding the slope's pull, and
	// dropped at once the robot would lurch back before the command took up.
	const double Weight = 1.0 - RammsDrive::SmoothStep(ReleaseElapsed / HoldReleaseSeconds);
	LeftTorque += static_cast<float>(Weight * ReleaseTorque.X);
	RightTorque += static_cast<float>(Weight * ReleaseTorque.Y);
}

void URammsDifferentialDriveController::AddCarryTorque(float& LeftTorque, float& RightTorque) const
{
	if (CarryWeight <= 0.0f)
	{
		return;
	}
	// On top of the operator's command, a pull towards the wheel speeds of the
	// motion handed over: the operator's torque is what holds the robot at the
	// operator's speed, so near it this asks little, and it fades out to the
	// operator's command alone with no step. Proportional only, half the
	// motor's stall torque per rad/s of error: the wheels are on the ground
	// by the time a mode is handed the robot (the selector puts them down
	// first), and on a loaded wheel that is far slower than a game tick.
	const auto Pull = [this](float Target, const FRammsWheelState& Wheel, const FMotorParameters& Motor) {
		return CarryWeight * 0.5f * Motor.MaxTorque * TorqueMultiplier * (Target - Wheel.AngularVelocity);
	};
	LeftTorque += Pull(static_cast<float>(CarryWheelRates.X), LeftWheelState, LeftMotorParams);
	RightTorque += Pull(static_cast<float>(CarryWheelRates.Y), RightWheelState, RightMotorParams);
}

float URammsDifferentialDriveController::CalculatePID(
	float  Error,
	float& IntegralError,
	float& PreviousError,
	float  DeltaTime)
{
	if (DeltaTime < SMALL_NUMBER)
	{
		return 0.0f;
	}

	// Proportional term
	float P = PID_Kp * Error;

	// Integral term with anti-windup
	IntegralError += Error * DeltaTime;
	IntegralError = FMath::Clamp(IntegralError, -PID_IntegralMax, PID_IntegralMax);
	float I = PID_Ki * IntegralError;

	// Derivative term
	float Derivative = (Error - PreviousError) / DeltaTime;
	float D = PID_Kd * Derivative;

	// Update previous error
	PreviousError = Error;

	return P + I + D;
}

void URammsDifferentialDriveController::ApplyWheelTorque(
	FName					MotorId,
	FName					BoneName,
	float					RequestedTorque,
	const FMotorParameters& MotorParams,
	FRammsWheelState&		WheelState)
{
	// The direct Chaos path needs a simulating wheel body; the base-component
	// path commands by motor Id and has no bone body to guard on.
	if (!UsesBase())
	{
		FBodyInstance* BodyInst = GetBoneBodyInstance(BoneName);
		if (!BodyInst || !BodyInst->IsInstanceSimulatingPhysics())
		{
			WheelState.AppliedTorque = 0.0f;
			return;
		}
	}

	// Convert angular velocity to RPM for motor curve evaluation
	float CurrentRPM = URammsDifferentialDriveLibrary::RadPerSecToRPM(WheelState.AngularVelocity);

	// Apply motor torque curve
	float AvailableTorque = URammsDifferentialDriveLibrary::EvaluateMotorTorque(
		CurrentRPM,
		MotorParams,
		RequestedTorque);

	// Apply slip/traction modeling if enabled
	if (bEnableSlipModeling)
	{
		// Calculate traction multiplier from slip using realistic tire curve
		float TractionMultiplier = URammsDifferentialDriveLibrary::GetTractionMultiplierFromSlip(
			WheelState.SlipRatio,
			PeakSlipRatio);

		// Calculate available grip force if load-dependent traction is enabled
		if (bEnableLoadDependentTraction && WheelState.SuspensionLoad > 0.0f)
		{
			// Available grip force (Newtons)
			float AvailableGripForce = URammsDifferentialDriveLibrary::CalculateAvailableGrip(
				WheelState.SuspensionLoad,
				WheelState.SurfaceFriction,
				TractionCoefficient);

			// Convert grip force to maximum torque
			// Torque = Force × Radius, convert cm to m
			float MaxTorqueFromGrip = (AvailableGripForce * (WheelRadius / 100.0f)) * TractionMultiplier;

			// Limit available torque to what grip can support
			AvailableTorque = FMath::Min(FMath::Abs(AvailableTorque), MaxTorqueFromGrip) * FMath::Sign(AvailableTorque);
		}
		else
		{
			// Simple traction multiplier without load dependency
			AvailableTorque *= TractionMultiplier;
		}

		// Apply lateral slip resistance (reduces torque when sliding sideways)
		if (bEnableLateralSlipResistance && FMath::Abs(WheelState.LateralVelocity) > LateralSlipThreshold)
		{
			// Reduce torque proportionally to lateral velocity
			float LateralSlipFactor = FMath::Clamp(
				1.0f - (FMath::Abs(WheelState.LateralVelocity) - LateralSlipThreshold) / 100.0f,
				0.3f,
				1.0f);
			AvailableTorque *= LateralSlipFactor;
		}
	}

	WheelState.AppliedTorque = AvailableTorque;

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Log, TEXT("[DiffDrive] ApplyTorque to %s: Requested=%.3f Nm, Available=%.3f Nm, CurrentRPM=%.1f, Slip=%.3f, Load=%.1f N, Friction=%.2f, LatVel=%.1f cm/s"),
			*BoneName.ToString(), RequestedTorque, AvailableTorque, CurrentRPM, WheelState.SlipRatio,
			WheelState.SuspensionLoad, WheelState.SurfaceFriction, WheelState.LateralVelocity);
	}

	// Base-component path: command the computed torque (N·m) by motor Id; the
	// resolved backend (Chaos torque about the wheel's spin axis, or MuJoCo
	// <motor> ctrl) applies it and clamps to the motor's range.
	if (UsesBase())
	{
		BaseComponent->SetMotorCommand(MotorId, AvailableTorque);
		return;
	}

	// Direct Chaos path: torque about the wheel bone's local Y (spin) axis.
	FBodyInstance* BodyInst = GetBoneBodyInstance(BoneName);
	int32		   BoneIndex = SkeletalMeshComponent->GetBoneIndex(BoneName);
	if (!BodyInst || BoneIndex == INDEX_NONE)
	{
		return;
	}

	FTransform BoneTransform = SkeletalMeshComponent->GetBoneTransform(BoneIndex);

	// Apply torque around wheel's local Y axis (spin axis)
	FVector LocalTorque = FVector(0.0f, AvailableTorque, 0.0f);
	FVector WorldTorque = BoneTransform.TransformVectorNoScale(LocalTorque);

	// Convert Newton-meters to Unreal units (N*m to kg*cm²/s²)
	// 1 N*m = 100 kg*cm²/s² in UE units
	WorldTorque *= 100.0f;

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Log, TEXT("[DiffDrive] Final WorldTorque for %s: X=%.1f, Y=%.1f, Z=%.1f (UE units)"),
			*BoneName.ToString(), WorldTorque.X, WorldTorque.Y, WorldTorque.Z);
	}

	// A zero torque would still wake the body (see FRammsChaosActuationBackend::SetCommand).
	if (!WorldTorque.IsNearlyZero())
	{
		BodyInst->AddTorqueInRadians(WorldTorque, false, true);
	}
}

void URammsDifferentialDriveController::UpdateOdometry(float DeltaTime)
{
	// Check if both wheels are moving slowly enough to ignore
	float AvgVelocity = (FMath::Abs(LeftWheelState.LinearVelocity) + FMath::Abs(RightWheelState.LinearVelocity)) * 0.5f;
	if (AvgVelocity < OdometryVelocityThreshold)
	{
		// Movement too small - ignore to prevent odometry drift
		return;
	}

	// Calculate wheel rotation deltas
	float LeftDelta = LeftWheelState.TotalRotation - PreviousLeftRotation;
	float RightDelta = RightWheelState.TotalRotation - PreviousRightRotation;

	// Update total rotations based on angular velocity
	LeftWheelState.TotalRotation += LeftWheelState.AngularVelocity * DeltaTime;
	RightWheelState.TotalRotation += RightWheelState.AngularVelocity * DeltaTime;

	// Recalculate deltas with updated values
	LeftDelta = LeftWheelState.TotalRotation - PreviousLeftRotation;
	RightDelta = RightWheelState.TotalRotation - PreviousRightRotation;

	// Update odometry
	Odometry = URammsDifferentialDriveLibrary::UpdateOdometry(
		Odometry,
		LeftDelta,
		RightDelta,
		TrackWidth,
		WheelRadius,
		DeltaTime);

	// Store current rotations for next frame
	PreviousLeftRotation = LeftWheelState.TotalRotation;
	PreviousRightRotation = RightWheelState.TotalRotation;
}

bool URammsDifferentialDriveController::ShouldApplyBrakes() const
{
	if (!bEnableAutoBraking)
	{
		return false;
	}

	// Check if input is below threshold
	bool bInputAtRest = OperatorInput().SizeSquared() < (BrakingThreshold * BrakingThreshold);

	// Check if velocity is above threshold (don't brake if already stopped)
	float AvgVelocity = (FMath::Abs(LeftWheelState.LinearVelocity) + FMath::Abs(RightWheelState.LinearVelocity)) * 0.5f;
	bool  bIsMoving = AvgVelocity > BrakingVelocityThreshold;

	bool bShouldBrake = bInputAtRest && bIsMoving;

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Log, TEXT("[DiffDrive] Brake Check - InputAtRest: %s, AvgVel: %.3f cm/s, Threshold: %.3f, IsMoving: %s, ShouldBrake: %s"),
			bInputAtRest ? TEXT("YES") : TEXT("NO"),
			AvgVelocity,
			BrakingVelocityThreshold,
			bIsMoving ? TEXT("YES") : TEXT("NO"),
			bShouldBrake ? TEXT("YES") : TEXT("NO"));
	}

	return bShouldBrake;
}

void URammsDifferentialDriveController::StepBrakeRamp(double DeltaSeconds, double& OutLeft, double& OutRight)
{
	// The wheels' forward and turning rates (rad/s), each the further from rest of the smoothed
	// rate and this tick's: one tick's reading of a loaded wheel can be a rad/s low, and a ramp
	// pulled down to it would brake harder than the ramp; the smoothed rate lags a wheel still
	// speeding up when the stick is let go, and a ramp begun from it would brake at once, before
	// BrakeRampInSeconds. Opposite signs (a rate passing through rest) take the smoothed one.
	auto FurtherFromRest = [](double Smoothed, double Now) {
		return Smoothed * Now > 0.0 && FMath::Abs(Now) > FMath::Abs(Smoothed) ? Now : Smoothed;
	};
	const double Forward = FurtherFromRest(0.5 * (SmoothLeftRate + SmoothRightRate), 0.5 * (LeftWheelState.AngularVelocity + RightWheelState.AngularVelocity));
	const double Turn = FurtherFromRest(0.5 * (SmoothRightRate - SmoothLeftRate), 0.5 * (RightWheelState.AngularVelocity - LeftWheelState.AngularVelocity));
	if (!bBrakeRamp)
	{
		// From the two sides' mean, not each wheel's own: braked separately, the two sides
		// would slow differently and turn the robot.
		bBrakeRamp = true;
		BrakeRampForward = Forward;
		BrakeRampTurn = Turn;
		BrakeRampElapsed = 0.0;
		BrakeRampRestSeconds = 0.0;
	}
	else if (DeltaSeconds <= 0.0)
	{
		// The physics clock has not moved: nor do the targets (no step, no catch-up to a reading
		// taken without simulated motion); the damping goes on against them.
		bBrakeRampStepped = true;
		OutLeft = BrakeRampForward - BrakeRampTurn;
		OutRight = BrakeRampForward + BrakeRampTurn;
		return;
	}
	else
	{
		BrakeRampElapsed += DeltaSeconds;
	}
	bBrakeRampStepped = true;

	const double RampIn = BrakeRampInSeconds > 0.0f ? FMath::Min(1.0, BrakeRampElapsed / BrakeRampInSeconds) : 1.0;
	const double Step = BrakeDeceleration / FMath::Max(WheelRadius, 1.0f) * RampIn * DeltaSeconds;
	// Towards rest by Step, and no more than CatchUpRadS further from rest than the wheels are:
	// a target left ahead of wheels that stopped short would no longer brake them.
	constexpr double CatchUpRadS = 0.5;

	auto Toward = [Step](double Target, double Actual) {
		const double Sign = Target >= 0.0 ? 1.0 : -1.0;
		const double Magnitude = FMath::Max(0.0, FMath::Abs(Target) - Step);
		return Sign * FMath::Min(Magnitude, FMath::Max(0.0, Sign * Actual) + CatchUpRadS);
	};
	BrakeRampForward = Toward(BrakeRampForward, Forward);
	BrakeRampTurn = Toward(BrakeRampTurn, Turn);
	BrakeRampRestSeconds = BrakeRampForward == 0.0 && BrakeRampTurn == 0.0 ? BrakeRampRestSeconds + DeltaSeconds : 0.0;
	OutLeft = BrakeRampForward - BrakeRampTurn;
	OutRight = BrakeRampForward + BrakeRampTurn;
}

void URammsDifferentialDriveController::ApplyBrakes(float DeltaSeconds)
{
	// Apply braking by applying damping torque proportional to the wheel's rate off
	// the brake ramp (BrakeDeceleration; rest itself without one). Add a deadband to
	// prevent oscillation at very low speeds.
	const float BrakeDeadband = 0.1f; // rad/s - don't apply brakes below this angular velocity

	double LeftTarget = 0.0;
	double RightTarget = 0.0;
	float  Damping = BrakeTorque;
	if (BrakeDeceleration > 0.0f)
	{
		StepBrakeRamp(DeltaSeconds, LeftTarget, RightTarget);
		// At rest, stiffening: a slope's pull is not left to creep the robot on (BrakeRestDampingScale).
		const double Stiffen = FMath::Min(1.0, BrakeRampRestSeconds / BrakeRestStiffenSeconds);
		Damping = BrakeTorque * static_cast<float>(1.0 + (BrakeRestDampingScale - 1.0) * Stiffen);
	}
	// Each wheel's target between rest and the wheel's own spin, so the brakes only ever slow it:
	// a wheel slowed below its share of the ramp (one side over a bump) is left alone, not
	// driven forward with the stick centred.
	auto Braking = [](double Target, float Spin) {
		return Target * Spin > 0.0 ? FMath::Sign(Spin) * FMath::Min(FMath::Abs(Target), static_cast<double>(FMath::Abs(Spin))) : 0.0;
	};
	LeftTarget = Braking(LeftTarget, LeftWheelState.AngularVelocity);
	RightTarget = Braking(RightTarget, RightWheelState.AngularVelocity);

	// Base-component path: damping torque proportional to the spin velocity off
	// the ramp, by motor Id -- BrakeTorque is the damping coefficient (per rad/s),
	// the same law the direct Chaos path applies below (the backend clamps the
	// command to the motor's range).
	if (UsesBase())
	{
		auto BrakeMotor = [this, BrakeDeadband, Damping](FName MotorId, FRammsWheelState& WheelState, double Target) {
			const float Error = WheelState.AngularVelocity - static_cast<float>(Target);
			if (FMath::Abs(Error) > BrakeDeadband)
			{
				const float BrakeCmd = -Error * Damping;
				BaseComponent->SetMotorCommand(MotorId, BrakeCmd);
				WheelState.AppliedTorque = BrakeCmd;
			}
			else
			{
				BaseComponent->SetMotorCommand(MotorId, 0.0f);
				WheelState.AppliedTorque = 0.0f;
			}
		};
		BrakeMotor(LeftMotorId, LeftWheelState, LeftTarget);
		BrakeMotor(RightMotorId, RightWheelState, RightTarget);

		// Reset PID integral terms while braking (as the direct path does), so
		// velocity control doesn't surge on stale error when braking ends.
		LeftIntegralError = 0.0f;
		RightIntegralError = 0.0f;
		return;
	}

	// Direct Chaos path: the damping torque about the body's whole angular velocity,
	// scaled to the share of the wheel's spin that is off the ramp.
	auto BrakeBody = [this, BrakeDeadband, Damping](FName BoneName, FRammsWheelState& WheelState, double Target, const TCHAR* Side) {
		FBodyInstance* BodyInst = GetBoneBodyInstance(BoneName);
		if (!BodyInst || !BodyInst->IsInstanceSimulatingPhysics())
		{
			return;
		}
		const FVector AngVel = BodyInst->GetUnrealWorldAngularVelocityInRadians();
		const float	  Spin = WheelState.AngularVelocity;
		const float	  Error = Spin - static_cast<float>(Target);
		// Only apply braking above deadband to prevent oscillation
		if (AngVel.Size() > BrakeDeadband && FMath::Abs(Error) > BrakeDeadband)
		{
			// The target lies between rest and the wheel's spin (Braking), so this is 0..1.
			const float	  OffRamp = FMath::Abs(Spin) > KINDA_SMALL_NUMBER ? FMath::Clamp(Error / Spin, 0.0f, 1.0f) : 1.0f;
			const FVector DampingTorque = -AngVel * Damping * OffRamp * 100.0f; // Convert to UE units
			BodyInst->AddTorqueInRadians(DampingTorque, false, true);
			WheelState.AppliedTorque = -FMath::Sign(WheelState.AngularVelocity) * Damping * OffRamp;

			if (bEnableDebugLogging)
			{
				UE_LOG(LogTemp, Log, TEXT("[DiffDrive] Applying %s brake: Damping=%.3f Nm (AngVel: %.3f rad/s, ramp %.3f rad/s)"),
					Side, Damping * OffRamp, WheelState.AngularVelocity, Target);
			}
		}
		else
		{
			// Below deadband - just zero out the applied torque
			WheelState.AppliedTorque = 0.0f;
		}
	};
	BrakeBody(LeftWheelBoneName, LeftWheelState, LeftTarget, TEXT("LEFT"));
	BrakeBody(RightWheelBoneName, RightWheelState, RightTarget, TEXT("RIGHT"));

	// Reset PID integral terms while braking
	LeftIntegralError = 0.0f;
	RightIntegralError = 0.0f;
}

void URammsDifferentialDriveController::DebugLogState()
{
	AActor* Owner = GetOwner();
	FString OwnerName = Owner ? Owner->GetName() : TEXT("None");

	if (bEnableDebugLogging)
	{
		UE_LOG(LogTemp, Log, TEXT("========== DiffDrive Debug [%s] =========="), *OwnerName);
		UE_LOG(LogTemp, Log, TEXT("Input: X=%.3f, Y=%.3f"), DriveInput.X, DriveInput.Y);
		UE_LOG(LogTemp, Log, TEXT("Control Mode: %s"), ControlMode == EDriveControlMode::TorqueControl ? TEXT("Torque") : TEXT("Velocity"));
		UE_LOG(LogTemp, Log, TEXT("Braking: %s"), bIsBraking ? TEXT("YES") : TEXT("NO"));
		UE_LOG(LogTemp, Log, TEXT("SkeletalMesh: %s"), SkeletalMeshComponent ? *SkeletalMeshComponent->GetName() : TEXT("NULL"));
		UE_LOG(LogTemp, Log, TEXT("Left Wheel [%s]:"), *LeftWheelBoneName.ToString());
		UE_LOG(LogTemp, Log, TEXT("  AngularVel: %.3f rad/s (%.1f RPM)"), LeftWheelState.AngularVelocity, URammsDifferentialDriveLibrary::RadPerSecToRPM(LeftWheelState.AngularVelocity));
		UE_LOG(LogTemp, Log, TEXT("  LinearVel: %.3f cm/s"), LeftWheelState.LinearVelocity);
		UE_LOG(LogTemp, Log, TEXT("  Target: %.3f rad/s"), LeftWheelState.TargetAngularVelocity);
		UE_LOG(LogTemp, Log, TEXT("  Torque: %.3f Nm"), LeftWheelState.AppliedTorque);
		UE_LOG(LogTemp, Log, TEXT("Right Wheel [%s]:"), *RightWheelBoneName.ToString());
		UE_LOG(LogTemp, Log, TEXT("  AngularVel: %.3f rad/s (%.1f RPM)"), RightWheelState.AngularVelocity, URammsDifferentialDriveLibrary::RadPerSecToRPM(RightWheelState.AngularVelocity));
		UE_LOG(LogTemp, Log, TEXT("  LinearVel: %.3f cm/s"), RightWheelState.LinearVelocity);
		UE_LOG(LogTemp, Log, TEXT("  Target: %.3f rad/s"), RightWheelState.TargetAngularVelocity);
		UE_LOG(LogTemp, Log, TEXT("  Torque: %.3f Nm"), RightWheelState.AppliedTorque);
		UE_LOG(LogTemp, Log, TEXT("Parameters: WheelRadius=%.1f cm, TrackWidth=%.1f cm, MaxTorque=%.1f Nm"),
			WheelRadius, TrackWidth, LeftMotorParams.MaxTorque);
		UE_LOG(LogTemp, Log, TEXT("=========================================="));
	}

	if (bEnableDebugDisplay && Owner)
	{
		// Get actual turning speed from root component
		float CurrentTurningSpeed = 0.0f;
		if (UPrimitiveComponent* RootPrimitive = Cast<UPrimitiveComponent>(Owner->GetRootComponent()))
		{
			if (RootPrimitive->IsSimulatingPhysics())
			{
				FVector AngularVelocity = RootPrimitive->GetPhysicsAngularVelocityInDegrees();
				CurrentTurningSpeed = AngularVelocity.Z;
			}
		}

		FVector ActorLocation = Owner->GetActorLocation();
		FString DebugText = FString::Printf(
			TEXT("Input: %.2f, %.2f | Mode: %s | Braking: %s\n")
				TEXT("Left: %.1f RPM, %.1f Nm | Right: %.1f RPM, %.1f Nm\n")
					TEXT("Turn Speed: %.1f deg/s (Max: %.1f)\n")
						TEXT("Odom Pos: X=%.0f Y=%.0f Yaw=%.1f°\n")
							TEXT("Odom Vel: %.1f cm/s | Dist: %.1f cm"),
			DriveInput.X, DriveInput.Y,
			ControlMode == EDriveControlMode::TorqueControl ? TEXT("Torque") : TEXT("Velocity"),
			bIsBraking ? TEXT("ON") : TEXT("OFF"),
			URammsDifferentialDriveLibrary::RadPerSecToRPM(LeftWheelState.AngularVelocity), LeftWheelState.AppliedTorque,
			URammsDifferentialDriveLibrary::RadPerSecToRPM(RightWheelState.AngularVelocity), RightWheelState.AppliedTorque,
			CurrentTurningSpeed, MaxTurningSpeed,
			Odometry.Position.X, Odometry.Position.Y, Odometry.Orientation.Yaw,
			Odometry.LinearVelocity.Size(), Odometry.TotalDistance);

		DrawDebugString(GetWorld(), ActorLocation + FVector(0, 0, 100), DebugText, nullptr, FColor::Yellow, 0.0f, true, 1.2f);
	}
}

// --- control surface -----------------------------------------------------------

void URammsDifferentialDriveController::SetDriveModeActive(bool bActive)
{
	if (bDriveModeActive == bActive)
	{
		return;
	}
	// Stood down, the next mode drives these wheels; activated, a hold of
	// them while inactive ends and this mode's own begins afresh.
	SetParkingBrake(false);
	bDriveModeActive = bActive;
	// Either way the surface's two axes start from rest. ApplyControl composes
	// one axis with the other's last value, so a latch left from before a
	// switch (a turn held when a curb crossing took over) would come back with
	// the next single-axis command -- and nothing would let go of it: the
	// surface drops a hold whose control changed hands without releasing it,
	// trusting the mode that stood down to have let go itself.
	ControlDriveInput = FVector2D::ZeroVector;
	bHeldForStance = false;
	bHoldInactive = false;
	// Nobody's request to go slower outlives a change of mode: whoever asked
	// was asking of the drive as it was.
	SpeedRequests->Reset();
	DriveHold->Reset();
	EndCarry();
	// Standing down while holding the robot: what the hold held, for a hold
	// of these wheels through the switch to carry on with
	// (HoldWheelsWhileInactive).
	bStoodDownHeld = !bActive && HoldLeft->bActive && HoldRight->bActive && !HoldLeft->bFree && !HoldRight->bFree;
	StoodDownIntegral = bStoodDownHeld ? FVector2D(HoldLeft->Integral, HoldRight->Integral) : FVector2D::ZeroVector;
	HoldLeft->End();
	HoldRight->End();
	ReleaseElapsed = -1.0;
	SeedExpires = -1.0;
	bPendingSeed = false;
	// (The ground is read afresh by whichever mode has the robot next, and the speed loops begin afresh: the
	// wheels were another mode's meanwhile.)
	bSpeedLoopsLive = false;
	ResetGravityFeed();
	if (!bActive)
	{
		// Straight to ApplyDriveInputInternal, not SetDriveInput: that one
		// returns early while an external session holds priority, so the
		// stand-down would be a no-op exactly when something else is driving.
		// A mode being switched away from stops, whoever was commanding it.
		ApplyDriveInputInternal(FVector2D::ZeroVector, TEXT("SetDriveModeActive"));
		// And lets go of its wheels. A torque written last stays in the
		// actuator until something writes over it, so a wheel the next mode
		// lifts clear would go on spinning up in the air, and one it rolls on
		// would be dragged or pushed by this mode's last command.
		if (UsesBase())
		{
			for (const FName MotorId : { LeftMotorId, RightMotorId })
			{
				BaseComponent->ClearMotorVelocityCommand(MotorId);
				BaseComponent->SetMotorCommand(MotorId, 0.0f);
			}
		}
	}
}

void URammsDifferentialDriveController::SetDriveSpeedScale(FName Requester, float Scale01, float HoldSeconds)
{
	if (bDriveModeActive)
	{
		SpeedRequests->Set(Requester, Scale01, HoldSeconds, Now());
	}
}

bool URammsDifferentialDriveController::HoldBack(FName Requester, ERammsDriveWays Ways, float HoldSeconds)
{
	const bool bTakes = CanHoldBack();
	DriveHold->Set(Requester, Ways, bTakes ? HoldSeconds : 0.0f, Now());
	return bTakes;
}

bool URammsDifferentialDriveController::CanHoldBack() const
{
	return bDriveModeActive
		&& (ControlMode == EDriveControlMode::VelocityControl || bEnableAutoBraking || (bHoldWhenIdle && UsesBase() && RammsDrive::HoldWhenIdleEnabled()));
}

float URammsDifferentialDriveController::GetDriveSpeedScale() const
{
	return static_cast<float>(SpeedRequests->Get(Now()));
}

float URammsDifferentialDriveController::GetAskedSpeedCmS() const
{
	if (!bDriveModeActive || ControlMode != EDriveControlMode::VelocityControl)
	{
		return -1.0f;
	}
	// The stick's own mix, as UpdateVelocityControl makes it.
	FDifferentialDriveCommand Asked;
	if (MaxTurningSpeed > 0.0f)
	{
		const FVector2D Input = URammsDifferentialDriveLibrary::ApplyDeadZone2D(DriveInput, InputDeadZone);
		const float		Forward = FMath::Clamp(Input.Y, -1.0f, 1.0f) * MaxVelocity;
		const float		Turn = FMath::Clamp(Input.X, -1.0f, 1.0f) * FMath::DegreesToRadians(MaxTurningSpeed) * TrackWidth * 0.5f;
		Asked = FDifferentialDriveCommand(Forward + Turn, Forward - Turn);
		const float Most = FMath::Max(FMath::Abs(Asked.LeftCommand), FMath::Abs(Asked.RightCommand));
		if (Most > MaxVelocity && Most > UE_SMALL_NUMBER)
		{
			Asked.LeftCommand *= MaxVelocity / Most;
			Asked.RightCommand *= MaxVelocity / Most;
		}
	}
	else
	{
		Asked = URammsDifferentialDriveLibrary::JoystickToDifferentialDrive(DriveInput, MaxVelocity, InputDeadZone);
	}
	return FMath::Abs(0.5f * (Asked.LeftCommand + Asked.RightCommand));
}

FRammsDriveMotion URammsDifferentialDriveController::GetCarriableMotion(const FRammsDriveMotion& Motion) const
{
	return RammsDrive::DifferentialCarriable(Motion, MaxTurningSpeed);
}

void URammsDifferentialDriveController::SeedMotion(const FRammsDriveMotion& Motion, float HoldSeconds)
{
	EndCarry();
	if (!bDriveModeActive || !Carry || HoldSeconds <= 0.0f)
	{
		// Nothing to hold: the control mode carries on from the speed the
		// robot has.
		return;
	}
	const FRammsDriveMotion Carriable = GetCarriableMotion(Motion);
	const FVector2D			Ground = RammsDrive::DifferentialWheelSpeeds(Carriable, TrackWidth);
	CarryWheelRates = Ground / FMath::Max(WheelRadius, 1.0f);
	// Begun whether or not the input is off centre yet: an operator whose
	// stick reaches this mode on its own tick, or through the control surface
	// after the switch rebuilt it, is heard on the first tick; one who is not
	// driving by then ends it there (TickComponent).
	Carry->Begin(Carriable, HoldSeconds, /*bOperatorCommanding=*/true);
	bFirstCarryTick = true;
	bCarryInputSet = IsOperatorCommanding();
	CarryInput = OperatorInput();
}

void URammsDifferentialDriveController::EndCarry()
{
	bFirstCarryTick = false;
	bCarryInputSet = false;
	if (!Carry || !Carry->bActive)
	{
		return;
	}
	Carry->End();
	CarryWeight = 0.0f;
}

bool URammsDifferentialDriveController::IsOperatorCommanding() const
{
	return !URammsDifferentialDriveLibrary::ApplyDeadZone2D(OperatorInput(), InputDeadZone).IsNearlyZero();
}

const FVector2D& URammsDifferentialDriveController::OperatorInput() const
{
	return DriveHold->IsHolding() ? HeldInput : DriveInput;
}

double URammsDifferentialDriveController::Now() const
{
	if (UsesBase())
	{
		const double Sim = BaseComponent->GetSimulationTime();
		if (Sim >= 0.0)
		{
			return Sim;
		}
	}
	const UWorld* World = GetWorld();
	return World ? World->GetTimeSeconds() : 0.0;
}

void URammsDifferentialDriveController::DescribeControls(FRammsControlSurface& OutSurface) const
{
	if (!bDriveModeActive)
	{
		// Another drive mode owns these Ids right now -- or none does, and the
		// low-level mode is handing the motors out individually.
		return;
	}
	const FName		  DriveForwardId = RammsControlIds::Drive::Forward();
	const FName		  DriveTurnId = RammsControlIds::Drive::Turn();
	FRammsControlAxis Forward;
	Forward.Id = DriveForwardId;
	Forward.Group = RammsControlIds::Groups::Drive();
	Forward.DisplayName = NSLOCTEXT("Ramms", "DriveForward", "Forward");
	Forward.Kind = ERammsControlKind::Continuous;
	Forward.Units = ERammsControlUnits::Normalized;
	Forward.Range = FVector2D(-1.0, 1.0);
	Forward.Order = 0;
	Forward.PairedAxis = DriveTurnId;
	OutSurface.Add(Forward);

	FRammsControlAxis Turn = Forward;
	Turn.Id = DriveTurnId;
	Turn.DisplayName = NSLOCTEXT("Ramms", "DriveTurn", "Turn");
	Turn.Order = 1;
	Turn.PairedAxis = DriveForwardId;
	OutSurface.Add(Turn);
}

bool URammsDifferentialDriveController::ApplyControl(FName Id, float Value)
{
	if (!bDriveModeActive)
	{
		return false;
	}
	const FName DriveForwardId = RammsControlIds::Drive::Forward();
	const FName DriveTurnId = RammsControlIds::Drive::Turn();
	if (Id == DriveForwardId)
	{
		ControlDriveInput.Y = Value;
	}
	else if (Id == DriveTurnId)
	{
		ControlDriveInput.X = Value;
	}
	else
	{
		return false;
	}
	// Through the external hold: the surface has already arbitrated between
	// its sources, and the hold makes the command outrank any legacy per-tick
	// joystick writer (the chair pawn's tick) for ExternalInputHoldSeconds
	// after each call — releasing pushes zero the same way, so the legacy
	// path resumes once the hold lapses.
	SetExternalDriveInput(ControlDriveInput);
	return true;
}

bool URammsDifferentialDriveController::ReleaseControl(FName Id)
{
	return ApplyControl(Id, 0.0f);
}

bool URammsDifferentialDriveController::ReadControl(FName Id, float& OutValue) const
{
	const FName DriveForwardId = RammsControlIds::Drive::Forward();
	const FName DriveTurnId = RammsControlIds::Drive::Turn();
	if (Id == DriveForwardId)
	{
		OutValue = static_cast<float>(DriveInput.Y);
		return true;
	}
	if (Id == DriveTurnId)
	{
		OutValue = static_cast<float>(DriveInput.X);
		return true;
	}
	return false;
}

void URammsDifferentialDriveController::GetClaimedMotorIds(TArray<FName>& OutIds) const
{
	if (!bDriveModeActive)
	{
		// Standing down: let the wheels show as raw motor axes instead.
		return;
	}
	OutIds.Add(LeftMotorId);
	OutIds.Add(RightMotorId);
}

// --- IRammsStopParticipant ----------------------------------------------------

void URammsDifferentialDriveController::OnRobotStopped(ERammsStopCause /*Cause*/)
{
	// Whatever it was doing ends where it is: a hold, a release fading, a seed waiting, the speed loops, the brake
	// ramp, a carried motion, anyone's request to go slower. Its own request on the brakes goes: the stop's
	// holds the wheels, and this one opens nothing (URammsRobotBaseComponent::SetMotorBrake).
	HoldLeft->End();
	HoldRight->End();
	ReleaseElapsed = -1.0;
	SeedExpires = -1.0;
	bPendingSeed = false;
	bSpeedLoopsLive = false;
	bStoodDownHeld = false;
	bBrakeRamp = false;
	bBrakeRampStepped = false;
	ParkFromSpeed = 0.0f;
	ParkSlowSeconds = 0.0;
	ParkSlowTicks = 0;
	BrakedAlongTorque = 0.0;
	EndCarry();
	SpeedRequests->Reset();
	DriveHold->Reset();
	SetParkingBrake(false);
	ControlDriveInput = FVector2D::ZeroVector;
	ApplyDriveInputInternal(FVector2D::ZeroVector, TEXT("the robot was stopped"));
	bIsBraking = true;
	LeftWheelState.AppliedTorque = RightWheelState.AppliedTorque = 0.0f;
}

void URammsDifferentialDriveController::OnRobotPowerRestored()
{
	// As at BeginPlay: nothing held, nothing remembered of the ground, the spawn's second before it holds.
	ResetHoldState();
	bHeldForStance = false;
	bHoldInactive = false;
	bBrakeRamp = false;
	bBrakeRampStepped = false;
	EndCarry();
	SpeedRequests->Reset();
	DriveHold->Reset();
	ControlDriveInput = FVector2D::ZeroVector;
	ApplyDriveInputInternal(FVector2D::ZeroVector, TEXT("power restored"));
	if (CanHoldWithTorque())
	{
		// Its first second is the spawn's again: on the brakes with no torque, then its hold.
		FirstTickTime = LastTickTime = -1.0;
	}
	// (Where it cannot hold with torque it parks on its brakes, and does so at once (OnRobotStopCleared): the
	// spawn's second there is a second of braking by the motors alone, which holds nothing on a slope.)
}

void URammsDifferentialDriveController::OnRobotStopCleared()
{
	// The stop's brakes stay closed until a wheel is driven; this mode's own close with them now, where it has
	// the robot (or holds its wheels through a switch): its next tick begins its hold on them -- the motors
	// taking a slope's pull beneath -- and from there it lets go as it always does.
	BrakedAlongTorque = 0.0;
	if (UsesBase() && ((bDriveModeActive && !bHeldForStance) || (bHoldInactive && !bDriveModeActive)))
	{
		SetParkingBrake(true);
	}
}

bool URammsDifferentialDriveController::IsStopClearBlocked(FString& OutWhy) const
{
	// Whether or not this mode has the robot now: an input held to it while another mode has it (a crossing stopped with
	// the curb mode active) is kept, and the robot would be driven on it the moment this mode is handed the robot back
	// after the reset.
	if (IsOperatorCommanding())
	{
		OutWhy = TEXT("the drive input");
		return true;
	}
	// Let go within the quiet time: as the control surface's own inputs are judged, so is this one on every path that
	// reaches it without passing the surface (the pawn's SetDriveInput, a script's SetExternalDriveInput).
	const URammsRobotBaseComponent* Governing = BaseComponent ? BaseComponent : URammsRobotBaseComponent::FindGoverningBase(this);
	if (Governing && LastOffCentreSeconds >= 0.0 && Governing->IsWithinStopQuietTime(LastOffCentreSeconds, LastOffCentreFrame))
	{
		OutWhy = TEXT("the drive input (just let go)");
		return true;
	}
	return false;
}
