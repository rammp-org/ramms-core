// Copyright Epic Games, Inc. All Rights Reserved.

#include "RammsRobotBaseComponent.h"
#include "RammsMotionProfile.h"
#include "Components/SkeletalMeshComponent.h"
#include "RammsActuationBackend.h"
#include "RammsActuationBackendRegistry.h"
#include "RammsChaosActuationBackend.h"
#include "RammsDriveModeSelector.h"
#include "RammsRobotControlSurfaceComponent.h"
#include "Stop/RammsStopLatch.h"
#include "Components/ChildActorComponent.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "UObject/UObjectIterator.h"

namespace
{
	TAutoConsoleVariable<int32> CVarPhysicsRateProfiles(TEXT("Ramms.Motor.PhysicsRateProfiles"), 1,
		TEXT("1 (the default): a profiled position motor's setpoint is eased every physics step by a backend that can "
			 "(MuJoCo), each command reached along a line over the time since the one before. 0: once per game tick "
			 "here, as before -- a staircase at the frame rate."),
		ECVF_Default);
} // namespace

namespace RammsStop
{
	/** The robot base's stops: the latches, the rest watch, and what the backend was last told. */
	struct FBaseState
	{
		FLatch		 Latch;
		FRestWatch	 Rest;
		FJointTravel Travel;
		/** The backend keeps the stop itself (IRammsActuationBackend::SetMotorStops); false: the base carries it
		 *  out with the calls it has. */
		bool bBackendStops = false;
		/** After a reset or restore: the wheels' stop brakes still closed, until a wheel is driven. */
		bool bBrakesLinger = false;
		/** Without bBackendStops: the wheel brakes the stop closed (the backend has one brake a wheel, shared
		 *  with the controllers' own requests). */
		TSet<FName> StopBrakes;
		/** Without bBackendStops, over a power loss: what each braked position actuator's drive stands commanded
		 *  at (the robot's sense; the drive is its brake there and is told nothing), and the ones let go for
		 *  want of a brake, to be commanded again where they read as power comes back. */
		TMap<FName, float> FallbackHeld;
		TSet<FName>		   FallbackReleased;
		/** Wheels a stop could not brake though their rows say they have a brake (the backend has none for
		 *  them): they are free, and the status says so. */
		TArray<FName> UnbrakedWheels;
		/** Position motors an emergency stop holds within their torque limits (limited as it latched), until the
		 *  backend has said where each is pinned; and those pinned short of the setpoint they were held at: as
		 *  the stop is left each begins from that place, its profile with it (the one the stop froze stands at
		 *  the old setpoint). */
		TSet<FName> Standing;
		TSet<FName> Stood;
		/** What the backend was last sent; sent again every tick while a latch is set. */
		FRammsStopRequest Request;
		double			  LastClock = -1.0;
		/** A note for the status line (a refusal, "reset", "power restored") and until when (real time). */
		FString Note;
		bool	bNoteIsRefusal = false;
		double	NoteUntil = 0.0;
		/** What a pending restore waits for. */
		FString Waiting;
		/** Whether what the stop holds is holding (FHoldWatch), and the position motors it samples, in its order. */
		FHoldWatch	  Hold;
		TArray<FName> HoldOrder;
		/** Wheels and actuators the stop leaves without a brake, as they are authored (the status names them). */
		TArray<FName> NoBrake;
		/** After a stop, until they bear again: the wheels that bore the robot as it stopped, and since when (on the
		 *  rest watch's clock) each has borne nothing (negative: it bears). */
		bool		   bTipWatch = false;
		TArray<FName>  TipWheels;
		TArray<double> TipOffSince;
		FString		   Tipped;
		/** Each latch as set by a person at the robot's own controls (keyboard, gamepad, touch): then only a person
		 *  there undoes it (the console's developer override excepted). */
		bool bEStopByPerson = false;
		bool bPowerLossByPerson = false;
		/** The clock the quiet time runs on (null: real time); a test's. */
		TFunction<double()> Clock;
		/** The frame count the quiet time waits on too: this component's own ticks (once a frame in play), or a test's. */
		TFunction<uint64()> Frame;
		uint64				Ticks = 0;
		/** The simulation's clock as this component last saw it, every tick, and the frame (GetStopFrameCounter) it last
		 *  saw it go back in (a simulation reset): an input noted before that is from before the reset, however its
		 *  time compares with the clock begun again. */
		double LastSeenClock = -1.0;
		bool   bResetSeen = false;
		uint64 ResetFrame = 0;
		/** A simulation reset kept the stop: the hold watch begins once the robot has come to rest at its start (it is put
		 *  down there, and drops onto its wheels: not a slide, nor "it went N cm since the stop"). */
		bool bHoldWatchAfterRest = false;
		/** What the refusal on the status line was refused for, so that it goes once that no longer holds. */
		enum class ERefusal : uint8
		{
			None,
			/** No power. */
			NoPower,
			/** A motion input off centre (or just let go). */
			Input,
			/** The robot not yet at rest. */
			Moving,
			/** Anything else (a person's stop asked by another): said for its time. */
			Other
		};
		ERefusal Refusal = ERefusal::None;
		/** A simulation reset kept the latches (a person's): the robot is back at its start, still stopped. */
		bool bKeptThroughReset = false;

		bool NeedsStep() const { return Latch.IsActive() || bBrakesLinger || bTipWatch; }
	};
} // namespace RammsStop

URammsRobotBaseComponent::URammsRobotBaseComponent()
	: StopState(MakePimpl<RammsStop::FBaseState>())
{
	// Ticks only to close the velocity loop; see SetMotorVelocityCommand.
	// PrePhysics, so the torque it writes is applied in the same step as the
	// commands the drive controllers wrote a moment earlier.
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;

	// Defaults tuned on an omni-wheel base in PIE: the gain sits where the loop
	// tracks a steady command closely, and falls away quickly either side. A
	// robot whose wheels differ can override these per motor in its registry
	// row.
	DefaultVelocityGains.Kp = 2.5f;
	DefaultVelocityGains.Ki = 5.0f;
	DefaultVelocityGains.MaxIntegralTorque = 10.0f;
}

URammsRobotBaseComponent::~URammsRobotBaseComponent()
{
	// IRammsActuationBackend has a virtual destructor; complete type here.
	delete Backend_;
	Backend_ = nullptr;
}

void URammsRobotBaseComponent::BeginPlay()
{
	Super::BeginPlay();

	// bCanEverTick is serialised on the Blueprint's component template, so a
	// robot authored before this component ticked keeps the old false however
	// the CDO is set -- and its velocity loop would never run, leaving every
	// torque-actuated wheel with no command at all. Turn it on for this
	// instance rather than asking everyone to re-save their Blueprints. (The
	// 5-bar does the same for its jog axes.)
	// TickGroup is serialised the same way, so an old template also keeps
	// TG_DuringPhysics -- enabling its tick without this would run the
	// velocity loop inside the physics phase. Set unconditionally, and before
	// registering, since registration reads it.
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
	if (!PrimaryComponentTick.bCanEverTick)
	{
		PrimaryComponentTick.bCanEverTick = true;
		PrimaryComponentTick.SetTickFunctionEnable(true);
		PrimaryComponentTick.RegisterTickFunction(GetComponentLevel());
	}
	LoadMotorRegistry();
	EnsureBackend();
}

void URammsRobotBaseComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	ClearAllMotorTorqueLimits();
	if (Backend_ && StopState->bBackendStops && StopState->NeedsStep())
	{
		// Lifted in the model before the backend goes: a stop left standing would outlive the robot.
		Backend_->SetMotorStops(FRammsStopRequest());
	}
	*StopState = RammsStop::FBaseState();
	LastPushed.Reset();
	ControllerBrakes.Reset();
	delete Backend_;
	Backend_ = nullptr;
	bBackendResolved = false;
	bMotorsLoaded = false;
	PositionProfiles.Reset();
	LastCommands.Reset();
	CommandOffsets.Reset();
	CommandOffsetLayer.Reset();
	Super::EndPlay(EndPlayReason);
}

void URammsRobotBaseComponent::LoadMotorRegistry() const
{
	// Idempotent, and callable from any accessor: a sibling component may query
	// or command motors from its own BeginPlay before ours has run, and those
	// calls must already see the configured type / range / direction / names.
	if (bMotorsLoaded)
	{
		return;
	}
	bMotorsLoaded = true;
	Motors.Reset();
	MotorOrder.Reset();
	if (!MotorTable)
	{
		return;
	}

	static const FString Context(TEXT("RammsRobotBaseComponent"));
	MotorTable->ForeachRow<FRammsMotorSpec>(Context,
		[this](const FName& RowName, const FRammsMotorSpec& Row) {
			// Id defaults to the row name when the row leaves it unset.
			FRammsMotorSpec Spec = Row;
			if (Spec.Id.IsNone())
			{
				Spec.Id = RowName;
			}
			// A duplicate Id would silently replace an earlier row and make the
			// routing depend on table iteration order: keep the first, report it.
			if (Motors.Contains(Spec.Id))
			{
				UE_LOG(LogTemp, Error,
					TEXT("RammsRobotBaseComponent on '%s': motor table '%s' row '%s' duplicates motor Id '%s' — row ignored (first definition wins)."),
					GetOwner() ? *GetOwner()->GetName() : TEXT("?"), *MotorTable->GetName(),
					*RowName.ToString(), *Spec.Id.ToString());
				return;
			}
			Motors.Add(Spec.Id, Spec);
			MotorOrder.Add(Spec.Id);
		});

	// Non-const delegate on a const path: the registry is logically const state
	// loaded lazily; announcing it doesn't change the component.
	const_cast<URammsRobotBaseComponent*>(this)->OnMotorRegistryLoaded.Broadcast(const_cast<URammsRobotBaseComponent*>(this));
}

void URammsRobotBaseComponent::EnsureBackend() const
{
	if (bBackendResolved)
	{
		return;
	}
	// Only resolve inside a running game world: backends look up live actors /
	// components, which don't exist for the CDO or an editor-preview instance.
	const UWorld* World = GetWorld();
	if (!World || !World->IsGameWorld())
	{
		return;
	}
	// The registry must be in place before a backend initializes against it.
	LoadMotorRegistry();
	bBackendResolved = true;

	// Resolve the backend once.
	//  - Mujoco: the MuJoCo backend from the registry (RammsMujocoSupport).
	//  - Chaos:  the Chaos articulation backend from the registry (the robot's
	//            articulation switched to Chaos), else the native Chaos
	//            skeletal backend (RammsCore, deprecated).
	//  - Auto:   try MuJoCo first (an articulation on/under this actor), else
	//            fall back to the skeletal Chaos backend.
	// Initialize() decides whether a backend can actually drive this robot; a
	// backend that can't is discarded, and an unresolved backend leaves motor
	// commands as safe no-ops.
	URammsRobotBaseComponent& Self = *const_cast<URammsRobotBaseComponent*>(this);

	if (Backend == ERammsPhysicsBackend::Mujoco || Backend == ERammsPhysicsBackend::Auto)
	{
		if (IRammsActuationBackend* Mj = RammsActuationBackends::CreateMujocoBackend(Self))
		{
			if (Mj->Initialize(Self))
			{
				Backend_ = Mj;
			}
			else
			{
				delete Mj;
			}
		}
	}

	if (Backend == ERammsPhysicsBackend::Chaos)
	{
		if (IRammsActuationBackend* Art = RammsActuationBackends::CreateChaosArticulationBackend(Self))
		{
			if (Art->Initialize(Self))
			{
				Backend_ = Art;
			}
			else
			{
				delete Art;
			}
		}
	}

	if (!Backend_ && (Backend == ERammsPhysicsBackend::Chaos || Backend == ERammsPhysicsBackend::Auto))
	{
		IRammsActuationBackend* Chaos = new FRammsChaosActuationBackend();
		if (Chaos->Initialize(Self))
		{
			Backend_ = Chaos;
		}
		else
		{
			delete Chaos;
		}
	}

	if (!Backend_)
	{
		UE_LOG(LogTemp, Warning,
			TEXT("RammsRobotBaseComponent on '%s': no actuation backend resolved for mode %d (motor commands are no-ops)."),
			GetOwner() ? *GetOwner()->GetName() : TEXT("?"), static_cast<int32>(Backend));
	}
}

bool URammsRobotBaseComponent::HasBackend() const
{
	EnsureBackend();
	return Backend_ != nullptr;
}

double URammsRobotBaseComponent::GetSimulationTime() const
{
	EnsureBackend();
	return Backend_ ? Backend_->GetSimulationTime() : -1.0;
}

double URammsRobotBaseComponent::GetTransformTime() const
{
	EnsureBackend();
	return Backend_ ? Backend_->GetTransformTime() : -1.0;
}

bool URammsRobotBaseComponent::ReleaseMotor(FName MotorId)
{
	if (IsStopActive())
	{
		return false;
	}
	// Letting go means letting go: a loop still driving this motor would put
	// it straight back under command on the next tick.
	EnsureBackend();
	DropVelocityDrive(MotorId);
	DropPositionProfile(MotorId);
	LastCommands.Remove(MotorId);
	// (It is no longer where it was last told: a stop holds it where the backend has parked it.)
	LastPushed.Remove(MotorId);
	if (FCommandOffset* Layered = CommandOffsets.Find(MotorId))
	{
		// Its offset goes with its command: one left standing would be added
		// to whatever commands the motor next, from a layer that may not know
		// it was let go.
		*Layered = FCommandOffset();
	}
	return Backend_ && Backend_->ReleaseMotor(MotorId);
}

bool URammsRobotBaseComponent::SetMotorBrake(FName MotorId, bool bEngaged)
{
	EnsureBackend();
	if (bEngaged)
	{
		// A braked wheel is not also driven at a speed.
		DropVelocityDrive(MotorId);
	}
	// The controllers' own request on this brake, apart from a stop's: it passes while a stop is latched (a
	// controller's abort keeps its books true), and neither opens what the stop closed.
	if (bEngaged)
	{
		ControllerBrakes.Add(MotorId);
	}
	else
	{
		ControllerBrakes.Remove(MotorId);
		if (StopState->StopBrakes.Contains(MotorId))
		{
			// (A backend with one brake a wheel: the stop's request keeps it closed.)
			return Backend_ && Backend_->HasMotorBrake(MotorId);
		}
	}
	return Backend_ && Backend_->SetMotorBrake(MotorId, bEngaged);
}

// --- velocity loop ------------------------------------------------------------

void URammsRobotBaseComponent::SetMotorVelocityCommand(FName MotorId, float RadiansPerSecond)
{
	if (MotorId.IsNone())
	{
		return;
	}
	LoadMotorRegistry();
	if (GetMotorType(MotorId) == ERammsActuatorType::Position)
	{
		// A position servo holds an angle; asking it for a speed would mean
		// integrating one here and fighting whatever else is holding it.
		if (!WarnedVelocityOnPosition.Contains(MotorId))
		{
			WarnedVelocityOnPosition.Add(MotorId);
			UE_LOG(LogTemp, Warning,
				TEXT("RammsRobotBaseComponent on '%s': motor '%s' is a Position actuator, so it "
					 "cannot be velocity-driven; command it with SetMotorCommand instead."),
				*GetNameSafe(GetOwner()), *MotorId.ToString());
		}
		return;
	}
	if (IsStopActive())
	{
		return;
	}
	if (RadiansPerSecond != 0.0f)
	{
		NoteWheelDriven(MotorId);
	}
	// (A caller's own loop on it ends: the base's takes the motor.)
	VelocityServos.Remove(MotorId);
	FVelocityDrive& Drive = VelocityDrives.FindOrAdd(MotorId);
	Drive.Target = RadiansPerSecond;
	Drive.FeedForward = 0.0f;
	Drive.bFollowLeg = false;
	Drive.RollRadiusCm = 0.0f;
	LastCommands.Remove(MotorId);
}

void URammsRobotBaseComponent::SetDefaultVelocityGains(float Kp, float Ki, float MaxIntegralTorque)
{
	DefaultVelocityGains.Kp = FMath::Max(0.0f, Kp);
	DefaultVelocityGains.Ki = FMath::Max(0.0f, Ki);
	DefaultVelocityGains.MaxIntegralTorque = FMath::Max(0.0f, MaxIntegralTorque);
	// Whatever the old gains had accumulated means nothing under new ones. A
	// loop the backend runs keeps its integral where this cannot zero it, so
	// stop that loop instead; the next tick starts it again from zero, with
	// the gains now in force.
	for (TPair<FName, FVelocityDrive>& Pair : VelocityDrives)
	{
		Pair.Value.Integral = 0.0f;
		if (Backend_)
		{
			Backend_->ClearVelocityDrive(Pair.Key);
		}
	}
	PeakVelocityError = 0.0f;
}

void URammsRobotBaseComponent::ClearMotorVelocityCommand(FName MotorId)
{
	DropVelocityDrive(MotorId);
}

void URammsRobotBaseComponent::DropVelocityDrive(FName MotorId)
{
	const int32 Dropped = VelocityDrives.Remove(MotorId) + VelocityServos.Remove(MotorId);
	if (Dropped > 0 && Backend_)
	{
		Backend_->ClearVelocityDrive(MotorId);
	}
}

bool URammsRobotBaseComponent::SetMotorVelocityServo(FName MotorId, float RadiansPerSecond, const FRammsVelocityGains& Gains, float MinNm, float MaxNm,
	const FRammsVelocityServoExtras& Extras)
{
	EnsureBackend();
	if (!Backend_ || MotorId.IsNone() || GetMotorType(MotorId) != ERammsActuatorType::Torque || IsStopActive())
	{
		return false;
	}
	if (RadiansPerSecond != 0.0f || Extras.FeedForwardTorque != 0.0f || (Extras.bSetIntegral && Extras.Integral != 0.0f))
	{
		NoteWheelDriven(MotorId);
	}
	// The robot's sense to the joint's: every signed quantity turned with the
	// motor's Direction, the range's ends trading places with it.
	const float				  Sign = DirectionOf(MotorId);
	FRammsVelocityServoExtras Joint = Extras;
	Joint.TargetAcceleration *= Sign;
	Joint.FeedForwardTorque *= Sign;
	Joint.Integral *= Sign;
	float Lo = 0.0f, Hi = 0.0f;
	if (MinNm < MaxNm)
	{
		Lo = FMath::Min(MinNm * Sign, MaxNm * Sign);
		Hi = FMath::Max(MinNm * Sign, MaxNm * Sign);
	}
	// The base's own loop on this motor ends: one motor, one loop.
	const bool bHadDrive = VelocityDrives.Remove(MotorId) > 0;
	if (!Backend_->SetVelocityServo(MotorId, RadiansPerSecond * Sign, Gains, Lo, Hi, Joint))
	{
		if (bHadDrive || VelocityServos.Remove(MotorId) > 0)
		{
			Backend_->ClearVelocityDrive(MotorId);
		}
		return false;
	}
	VelocityServos.Add(MotorId);
	LastCommands.Remove(MotorId);
	return true;
}

bool URammsRobotBaseComponent::GetMotorVelocityServoIntegral(FName MotorId, float& OutNm) const
{
	EnsureBackend();
	float Joint = 0.0f;
	if (!Backend_ || MotorId.IsNone() || !Backend_->GetVelocityDriveIntegral(MotorId, Joint))
	{
		return false;
	}
	OutNm = Joint * DirectionOf(MotorId);
	return true;
}

bool URammsRobotBaseComponent::GetMotorBrakeLoad(FName MotorId, float& OutNm) const
{
	EnsureBackend();
	float Joint = 0.0f;
	if (!Backend_ || MotorId.IsNone() || !Backend_->GetMotorBrakeLoad(MotorId, Joint))
	{
		return false;
	}
	OutNm = Joint * DirectionOf(MotorId);
	return true;
}

bool URammsRobotBaseComponent::GetGroundSupport(TConstArrayView<FName> WheelMotors, float WindowSeconds, FRammsGroundSupport& Out) const
{
	EnsureBackend();
	return Backend_ && Backend_->GetGroundSupport(WheelMotors, WindowSeconds, Out);
}

bool URammsRobotBaseComponent::PeekGroundSupport(TConstArrayView<FName> WheelMotors, float WindowSeconds, FRammsGroundSupport& Out) const
{
	EnsureBackend();
	return Backend_ && Backend_->PeekGroundSupport(WheelMotors, WindowSeconds, Out);
}

void URammsRobotBaseComponent::SetMotorVelocityFeedForward(FName MotorId, float TorqueNm)
{
	if (IsStopActive())
	{
		return;
	}
	if (FVelocityDrive* Drive = VelocityDrives.Find(MotorId))
	{
		if (TorqueNm != 0.0f)
		{
			NoteWheelDriven(MotorId);
		}
		Drive->FeedForward = TorqueNm;
	}
}

bool URammsRobotBaseComponent::CanFollowMotorLeg(FName MotorId) const
{
	EnsureBackend();
	return Backend_ && !MotorId.IsNone() && GetMotorType(MotorId) == ERammsActuatorType::Torque && Backend_->CanFollowLeg(MotorId);
}

void URammsRobotBaseComponent::SetMotorVelocityLegFollow(FName MotorId, float RollRadiusCm)
{
	if (IsStopActive())
	{
		return;
	}
	if (FVelocityDrive* Drive = VelocityDrives.Find(MotorId))
	{
		Drive->bFollowLeg = true;
		Drive->RollRadiusCm = FMath::Max(0.0f, RollRadiusCm);
	}
}

bool URammsRobotBaseComponent::GetMotorVelocityCommand(FName MotorId, float& OutRadiansPerSecond) const
{
	if (const FVelocityDrive* Drive = VelocityDrives.Find(MotorId))
	{
		OutRadiansPerSecond = Drive->Target;
		return true;
	}
	OutRadiansPerSecond = 0.0f;
	return false;
}

FRammsVelocityGains URammsRobotBaseComponent::GainsFor(FName MotorId) const
{
	FRammsMotorSpec Spec;
	if (GetMotorSpec(MotorId, Spec) && Spec.VelocityGains.IsSet())
	{
		return Spec.VelocityGains;
	}
	return DefaultVelocityGains;
}

void URammsRobotBaseComponent::StepVelocityDrives(float DeltaTime)
{
	if (VelocityDrives.Num() == 0 || DeltaTime <= 0.0f)
	{
		return;
	}
	EnsureBackend();
	if (!WriteBackend())
	{
		return;
	}

	for (TPair<FName, FVelocityDrive>& Pair : VelocityDrives)
	{
		const FName		MotorId = Pair.Key;
		FVelocityDrive& Drive = Pair.Value;

		FRammsMotorSpec Spec;
		const bool		bHasSpec = GetMotorSpec(MotorId, Spec);
		const bool		bBounded = bHasSpec && Spec.ControlRange.X < Spec.ControlRange.Y;

		if (GetMotorType(MotorId) == ERammsActuatorType::Velocity)
		{
			// The actuator closes its own loop; hand it the rate -- clamped to
			// the authored range like any other command, since for a Velocity
			// actuator that range is in rad/s and SetMotorCommand would have
			// enforced it. (min >= max still means "defer to the backend".)
			float Rate = Drive.Target;
			if (bBounded)
			{
				Rate = FMath::Clamp(Rate, static_cast<float>(Spec.ControlRange.X),
					static_cast<float>(Spec.ControlRange.Y));
			}
			Backend_->SetCommand(MotorId, Rate * DirectionOf(MotorId));
			continue;
		}

		// Torque actuator. Everything here is in the robot's sense --
		// GetMotorVelocity already un-applies Direction -- and the sign is put
		// back on the way out.
		const FRammsVelocityGains Gains = GainsFor(MotorId);
		const float				  Error = Drive.Target - GetMotorVelocity(MotorId);
		PeakVelocityError = FMath::Max(PeakVelocityError, FMath::Abs(Error));

		// A backend that can run the loop at the physics rate does; it gets
		// the target and the torque range in the joint's sense.
		{
			const float Sign = DirectionOf(MotorId);
			float		Lo = 0.0f, Hi = 0.0f;
			if (bBounded)
			{
				Lo = FMath::Min(Spec.ControlRange.X * Sign, Spec.ControlRange.Y * Sign);
				Hi = FMath::Max(Spec.ControlRange.X * Sign, Spec.ControlRange.Y * Sign);
			}
			if (Drive.FeedForward != 0.0f || Drive.bFollowLeg)
			{
				// With a torque fed forward, or its leg to follow: the backend's loop with it, where it runs one.
				FRammsVelocityServoExtras Extras;
				Extras.FeedForwardTorque = Drive.FeedForward * Sign;
				Extras.bFollowLeg = Drive.bFollowLeg;
				Extras.RollRadiusCm = Drive.RollRadiusCm;
				if (Backend_->SetVelocityServo(MotorId, Drive.Target * Sign, Gains, Lo, Hi, Extras))
				{
					continue;
				}
			}
			if (Backend_->SetVelocityDrive(MotorId, Drive.Target * Sign, Gains, Lo, Hi))
			{
				continue;
			}
		}

		// Otherwise close it here, once per tick.

		float Integral = Drive.Integral + Gains.Ki * Error * DeltaTime;
		if (Gains.MaxIntegralTorque > 0.0f)
		{
			Integral = FMath::Clamp(Integral, -Gains.MaxIntegralTorque, Gains.MaxIntegralTorque);
		}

		float Torque = Gains.Kp * Error + Integral + Drive.FeedForward;

		// Clamp to the motor's authored range, and stop integrating once there
		// -- otherwise a wheel that cannot reach its target winds the integral
		// up and lurches when the load comes off.
		if (bBounded)
		{
			const float Clamped = FMath::Clamp(Torque,
				static_cast<float>(Spec.ControlRange.X), static_cast<float>(Spec.ControlRange.Y));
			if (Clamped != Torque)
			{
				Integral = Drive.Integral; // saturated: hold, do not accumulate
			}
			Torque = Clamped;
		}
		Drive.Integral = Integral;

		Backend_->SetCommand(MotorId, Torque * DirectionOf(MotorId));
	}
}

void URammsRobotBaseComponent::TickComponent(float DeltaTime, ELevelTick TickType,
	FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	++StopState->Ticks; // (the frames a stop's quiet time counts: GetStopFrameCounter)
	{
		// The simulation's clock watched every tick, a stop or none: a reset since an input was noted makes it old.
		const double Sim = GetSimulationTime();
		if (Sim >= 0.0 && StopState->LastSeenClock >= 0.0 && Sim < StopState->LastSeenClock - 1e-9)
		{
			StopState->bResetSeen = true;
			StopState->ResetFrame = GetStopFrameCounter();
		}
		StopState->LastSeenClock = Sim;
	}
	if (StopState->NeedsStep())
	{
		// A stop latched (or its brakes still closed): no loop, no profile, no offset is stepped; the stop is kept.
		StepStop();
		if (IsStopActive())
		{
			return;
		}
	}
	else
	{
		// No stop is being stepped, so the physics clock is not being watched: a clock that has run back
		// since (a simulation reset) must not be taken for a reset DURING the next stop.
		StopState->LastClock = -1.0;
	}
	// First: a profile stepped here below starts from this frame's command.
	FlushCommandOffsets();
	StepPositionProfiles(DeltaTime);
	StepVelocityDrives(DeltaTime);
}

void URammsRobotBaseComponent::StepPositionProfiles(float DeltaTime)
{
	if (PositionProfiles.Num() == 0)
	{
		return;
	}
	EnsureBackend();
	if (!WriteBackend())
	{
		return;
	}
	for (TPair<FName, FPositionProfile>& Pair : PositionProfiles)
	{
		const FName		  MotorId = Pair.Key;
		FPositionProfile& P = Pair.Value;
		if (P.bInBackend)
		{
			continue;
		}
		FRammsMotorSpec Spec;
		if (!GetMotorSpec(MotorId, Spec))
		{
			continue;
		}
		RammsMotion::StepToward(P.Setpoint, P.Rate, P.Target, Spec.MaxVelocity, Spec.MaxAcceleration, DeltaTime);
		Backend_->SetCommand(MotorId, static_cast<float>(P.Setpoint) * DirectionOf(MotorId));
	}
}

USkeletalMeshComponent* URammsRobotBaseComponent::GetChaosSkeletalMesh() const
{
	AActor* Owner = GetOwner();
	if (!Owner)
	{
		return nullptr;
	}
	if (ChaosSkeletalMeshComponentName.IsNone())
	{
		return Owner->FindComponentByClass<USkeletalMeshComponent>();
	}
	TArray<USkeletalMeshComponent*> Meshes;
	Owner->GetComponents<USkeletalMeshComponent>(Meshes);
	for (USkeletalMeshComponent* Candidate : Meshes)
	{
		if (Candidate && Candidate->GetFName() == ChaosSkeletalMeshComponentName)
		{
			return Candidate;
		}
	}
	return nullptr;
}

FName URammsRobotBaseComponent::GetChaosName(FName MotorId) const
{
	LoadMotorRegistry();
	if (const FRammsMotorSpec* Spec = Motors.Find(MotorId))
	{
		if (!Spec->ChaosName.IsNone())
		{
			return Spec->ChaosName;
		}
	}
	return MotorId;
}

TArray<FName> URammsRobotBaseComponent::GetMotorIds() const
{
	LoadMotorRegistry();
	return MotorOrder;
}

TArray<FRammsMotorSpec> URammsRobotBaseComponent::GetMotorSpecs() const
{
	LoadMotorRegistry();
	TArray<FRammsMotorSpec> Out;
	Out.Reserve(MotorOrder.Num());
	for (const FName& Id : MotorOrder)
	{
		if (const FRammsMotorSpec* Spec = Motors.Find(Id))
		{
			Out.Add(*Spec);
		}
	}
	return Out;
}

int32 URammsRobotBaseComponent::GetMotorCount() const
{
	LoadMotorRegistry();
	return MotorOrder.Num();
}

FName URammsRobotBaseComponent::FindMotorIdByChaosName(FName ChaosName) const
{
	LoadMotorRegistry();
	if (ChaosName.IsNone())
	{
		return NAME_None;
	}
	for (const TPair<FName, FRammsMotorSpec>& Pair : Motors)
	{
		if (Pair.Value.ChaosName == ChaosName)
		{
			return Pair.Key;
		}
	}
	return Motors.Contains(ChaosName) ? ChaosName : NAME_None;
}

bool URammsRobotBaseComponent::GetMotorSpec(FName MotorId, FRammsMotorSpec& OutSpec) const
{
	LoadMotorRegistry();
	if (const FRammsMotorSpec* Spec = Motors.Find(MotorId))
	{
		OutSpec = *Spec;
		return true;
	}
	return false;
}

bool URammsRobotBaseComponent::HasMotor(FName MotorId) const
{
	LoadMotorRegistry();
	return Motors.Contains(MotorId);
}

ERammsActuatorType URammsRobotBaseComponent::GetMotorType(FName MotorId) const
{
	LoadMotorRegistry();
	const FRammsMotorSpec* Spec = Motors.Find(MotorId);
	return Spec ? Spec->Type : ERammsActuatorType::Torque;
}

float URammsRobotBaseComponent::DirectionOf(FName MotorId) const
{
	const FRammsMotorSpec* Spec = Motors.Find(MotorId);
	return (Spec && Spec->Direction < 0.0f) ? -1.0f : 1.0f;
}

void URammsRobotBaseComponent::SetMotorCommand(FName MotorId, float Value)
{
	EnsureBackend();
	if (!WriteBackend())
	{
		return;
	}

	const FRammsMotorSpec* Spec = Motors.Find(MotorId);
	if (!Spec && !WarnedUnregistered.Contains(MotorId))
	{
		WarnedUnregistered.Add(MotorId);
		UE_LOG(LogTemp, Warning,
			TEXT("RammsRobotBaseComponent on '%s': motor '%s' is not in the motor registry%s; routing by Id as-is (Torque, unbounded, Direction +1)."),
			GetOwner() ? *GetOwner()->GetName() : TEXT("?"), *MotorId.ToString(),
			MotorTable ? TEXT("") : TEXT(" (no MotorTable set)"));
	}

	// A direct command wins: whoever wrote this wants THIS value, not the
	// output of a loop that would overwrite it on the next tick.
	DropVelocityDrive(MotorId);

	// Clamp in the robot's sense to the authored range when one is set (a
	// range with min >= max means "no clamp here" — defer to the backend /
	// actuator's own range), then map to the engine's joint sign.
	if (Spec && Spec->ControlRange.X < Spec->ControlRange.Y)
	{
		Value = FMath::Clamp(Value, static_cast<float>(Spec->ControlRange.X),
			static_cast<float>(Spec->ControlRange.Y));
	}
	if (Value != 0.0f && (!Spec || Spec->Type != ERammsActuatorType::Position))
	{
		NoteWheelDriven(MotorId);
	}
	LastCommands.Add(MotorId, Value);
	if (FCommandOffset* Layered = CommandOffsets.Find(MotorId))
	{
		// Claimed for the offset layer: told once, in the tick, as the sum.
		// Told here it would get the bare baseline now and the sum a moment
		// later, and a servo eased at the physics rate would start for the
		// first.
		Layered->Effective = ClampToControlRange(Spec, Value + Layered->Offset);
		if (IsPastOwnTick())
		{
			// Written after this frame's tick, by a controller that ticks in a
			// later group: the frame's last word on this motor, told now with
			// its offset, as it would be told now with nothing claimed. Kept
			// for the next tick it would lose to whoever writes the motor
			// earlier in that frame, every frame.
			Layered->bDirty = false;
			Layered->bToldLate = true;
			PushCommand(MotorId, Spec, Layered->Effective);
			return;
		}
		Layered->bDirty = true;
		return;
	}
	PushCommand(MotorId, Spec, Value);
}

bool URammsRobotBaseComponent::IsPastOwnTick() const
{
	const UWorld* World = GetWorld();
	return World && World->bInTick && World->TickGroup > PrimaryComponentTick.GetActualTickGroup();
}

void URammsRobotBaseComponent::PushCommand(FName MotorId, const FRammsMotorSpec* Spec, float Value)
{
	if (!WriteBackend())
	{
		return;
	}
	LastPushed.Add(MotorId, Value);
	// A profiled position servo is eased to the value from where it stands;
	// the first command to it holds the joint where it is, so nothing jumps.
	// The backend eases it every physics step where it can, else
	// StepPositionProfiles does once per tick, from this tick on.
	if (Spec && Spec->Type == ERammsActuatorType::Position && (Spec->MaxVelocity > 0.0f || Spec->MaxAcceleration > 0.0f))
	{
		const float		  Direction = DirectionOf(MotorId);
		FPositionProfile* P = PositionProfiles.Find(MotorId);
		const bool		  bNew = P == nullptr;
		if (bNew)
		{
			P = &PositionProfiles.Add(MotorId);
			P->Setpoint = GetMotorValue(MotorId);
			P->Rate = 0.0;
		}
		P->Target = Value;
		const bool	bPhysicsRate = CVarPhysicsRateProfiles.GetValueOnGameThread() != 0;
		const float StartFrom = P->bInBackend ? NAN : static_cast<float>(P->Setpoint) * Direction;
		if (bPhysicsRate && Backend_->SetPositionProfile(MotorId, Value * Direction, Spec->MaxVelocity, Spec->MaxAcceleration, StartFrom))
		{
			P->bInBackend = true;
			return;
		}
		if (P->bInBackend)
		{
			// The backend has let go of it (its model not compiled), or was told
			// to: carry on here from where the joint is, not a setpoint stale
			// since then.
			if (!bPhysicsRate)
			{
				Backend_->ClearPositionProfile(MotorId);
			}
			P->bInBackend = false;
			P->Setpoint = GetMotorValue(MotorId);
			P->Rate = 0.0;
		}
		if (bNew)
		{
			Backend_->SetCommand(MotorId, static_cast<float>(P->Setpoint) * Direction);
		}
		return;
	}
	DropPositionProfile(MotorId);
	Backend_->SetCommand(MotorId, Value * DirectionOf(MotorId));
}

float URammsRobotBaseComponent::ClampToControlRange(const FRammsMotorSpec* Spec, float Value)
{
	// As SetMotorCommand clamps: a range with min >= max is no range.
	return (Spec && Spec->ControlRange.X < Spec->ControlRange.Y)
		? FMath::Clamp(Value, static_cast<float>(Spec->ControlRange.X), static_cast<float>(Spec->ControlRange.Y))
		: Value;
}

bool URammsRobotBaseComponent::ClaimCommandOffsetLayer(const UObject* Layer, TConstArrayView<FName> MotorIds)
{
	if (!Layer || IsStopActive())
	{
		return false;
	}
	LoadMotorRegistry();
	if (CommandOffsets.Num() > 0 && !CommandOffsetLayer.IsValid())
	{
		// The last holder was collected without releasing.
		DropCommandOffsetLayer();
	}
	if (CommandOffsetLayer.IsValid() && CommandOffsetLayer.Get() != Layer)
	{
		return false;
	}
	for (const FName& MotorId : MotorIds)
	{
		// An offset is an angle or a length added to one: it means nothing on
		// a torque or a speed, and a motor with no row has no type to go by.
		const FRammsMotorSpec* Spec = Motors.Find(MotorId);
		if (!Spec || Spec->Type != ERammsActuatorType::Position)
		{
			return false;
		}
	}
	CommandOffsetLayer = Layer;
	for (const FName& MotorId : MotorIds)
	{
		if (!CommandOffsets.Contains(MotorId))
		{
			FCommandOffset& Layered = CommandOffsets.Add(MotorId);
			if (const float* Baseline = LastCommands.Find(MotorId))
			{
				Layered.Effective = *Baseline;
			}
		}
	}
	return true;
}

void URammsRobotBaseComponent::ReleaseCommandOffsetLayer(const UObject* Layer)
{
	if (Layer && CommandOffsetLayer.Get() == Layer)
	{
		if (IsStopActive())
		{
			// Given up while a stop is latched: no motor is told anything, so each offset becomes part of its
			// motor's baseline (the motor stays where the stop holds it) and the layer goes.
			for (const TPair<FName, FCommandOffset>& Pair : CommandOffsets)
			{
				if (float* Baseline = LastCommands.Find(Pair.Key))
				{
					*Baseline = Pair.Value.Effective;
				}
			}
			CommandOffsets.Reset();
			CommandOffsetLayer.Reset();
			return;
		}
		DropCommandOffsetLayer();
	}
}

void URammsRobotBaseComponent::DropCommandOffsetLayer()
{
	// Taken out first: from here each motor is commanded at once again, this
	// last command included.
	const TMap<FName, FCommandOffset> Dropped = MoveTemp(CommandOffsets);
	CommandOffsets.Reset();
	CommandOffsetLayer.Reset();
	for (const TPair<FName, FCommandOffset>& Pair : Dropped)
	{
		const float* Baseline = LastCommands.Find(Pair.Key);
		if (!Baseline)
		{
			continue;
		}
		if (Pair.Value.Offset != 0.0f)
		{
			UE_LOG(LogTemp, Warning,
				TEXT("RammsRobotBaseComponent on '%s': the command offset layer was given up with an offset of %g still on motor '%s'; it steps to its baseline."),
				*GetNameSafe(GetOwner()), Pair.Value.Offset, *Pair.Key.ToString());
		}
		if (Backend_ && (Pair.Value.bDirty || Pair.Value.Effective != *Baseline))
		{
			PushCommand(Pair.Key, Motors.Find(Pair.Key), *Baseline);
		}
	}
}

bool URammsRobotBaseComponent::SetMotorCommandOffset(FName MotorId, float Offset, const UObject* Layer)
{
	FCommandOffset* Layered = (Layer && CommandOffsetLayer.Get() == Layer) ? CommandOffsets.Find(MotorId) : nullptr;
	if (!Layered || !FMath::IsFinite(Offset) || IsStopActive())
	{
		return false;
	}
	Layered->Offset = Offset;
	if (const float* Baseline = LastCommands.Find(MotorId))
	{
		Layered->Effective = ClampToControlRange(Motors.Find(MotorId), *Baseline + Offset);
		Layered->bDirty = true;
	}
	return true;
}

bool URammsRobotBaseComponent::RebaseMotorCommand(FName MotorId, float NewBaseline, const UObject* Layer)
{
	FCommandOffset* Layered = (Layer && CommandOffsetLayer.Get() == Layer) ? CommandOffsets.Find(MotorId) : nullptr;
	float*			Baseline = LastCommands.Find(MotorId);
	if (!Layered || !Baseline || !FMath::IsFinite(NewBaseline) || IsStopActive())
	{
		return false;
	}
	// A baseline is always within the range, as SetMotorCommand leaves it.
	*Baseline = ClampToControlRange(Motors.Find(MotorId), NewBaseline);
	// Effective stays: what the motor is told does not change, to the bit, and
	// a write still waiting to be told is still waiting.
	Layered->Offset = Layered->Effective - *Baseline;
	return true;
}

bool URammsRobotBaseComponent::GetMotorEffectiveCommand(FName MotorId, float& OutValue) const
{
	const float* Baseline = LastCommands.Find(MotorId);
	if (!Baseline)
	{
		return false;
	}
	const FCommandOffset* Layered = CommandOffsets.Find(MotorId);
	OutValue = Layered ? Layered->Effective : *Baseline;
	return true;
}

float URammsRobotBaseComponent::GetMotorCommandOffset(FName MotorId) const
{
	const FCommandOffset* Layered = CommandOffsets.Find(MotorId);
	return Layered ? Layered->Offset : 0.0f;
}

void URammsRobotBaseComponent::FlushCommandOffsets()
{
	if (CommandOffsets.Num() == 0)
	{
		return;
	}
	if (!CommandOffsetLayer.IsValid())
	{
		// Collected without releasing: its offsets must not stay on for good.
		DropCommandOffsetLayer();
		return;
	}
	if (!Backend_)
	{
		return;
	}
	for (TPair<FName, FCommandOffset>& Pair : CommandOffsets)
	{
		FCommandOffset& Layered = Pair.Value;
		if (Layered.bToldLate)
		{
			// Its last writer of the frame ticks after this: what is waiting
			// here (an earlier writer's value, a new offset) is not that
			// writer's word, and goes out with its next write -- or at the next
			// tick, if it does not write again.
			Layered.bToldLate = false;
			continue;
		}
		if (!Layered.bDirty)
		{
			continue;
		}
		Layered.bDirty = false;
		if (LastCommands.Contains(Pair.Key))
		{
			PushCommand(Pair.Key, Motors.Find(Pair.Key), Layered.Effective);
		}
	}
}

void URammsRobotBaseComponent::DropPositionProfile(FName MotorId)
{
	FPositionProfile Removed;
	if (PositionProfiles.RemoveAndCopyValue(MotorId, Removed) && Removed.bInBackend && Backend_)
	{
		Backend_->ClearPositionProfile(MotorId);
	}
}

bool URammsRobotBaseComponent::GetMotorCommand(FName MotorId, float& OutValue) const
{
	const float* Value = LastCommands.Find(MotorId);
	if (!Value)
	{
		return false;
	}
	OutValue = *Value;
	return true;
}

float URammsRobotBaseComponent::GetMotorValue(FName MotorId) const
{
	EnsureBackend();
	return Backend_ ? Backend_->GetValue(MotorId) * DirectionOf(MotorId) : 0.0f;
}

float URammsRobotBaseComponent::GetMotorVelocity(FName MotorId) const
{
	EnsureBackend();
	return Backend_ ? Backend_->GetVelocity(MotorId) * DirectionOf(MotorId) : 0.0f;
}

bool URammsRobotBaseComponent::SimulatesMotorJoint(FName MotorId) const
{
	EnsureBackend();
	return Backend_ ? Backend_->SimulatesMotorJoint(MotorId) : false;
}

bool URammsRobotBaseComponent::HasMotorBrake(FName MotorId) const
{
	EnsureBackend();
	return Backend_ && Backend_->HasMotorBrake(MotorId);
}

bool URammsRobotBaseComponent::SetMotorTorqueLimit(FName MotorId, float MinNm, float MaxNm)
{
	EnsureBackend();
	if (!Backend_ || MotorId.IsNone())
	{
		return false;
	}
	if (!(MinNm < MaxNm))
	{
		ClearMotorTorqueLimit(MotorId);
		return true;
	}
	if (IsStopActive())
	{
		return false;
	}
	// The robot's sense to the joint's: a reversed motor's range is mirrored.
	const bool	Reversed = DirectionOf(MotorId) < 0.0f;
	const float Lo = Reversed ? -MaxNm : MinNm;
	const float Hi = Reversed ? -MinNm : MaxNm;
	if (!Backend_->SetMotorTorqueLimit(MotorId, Lo, Hi))
	{
		return false;
	}
	TorqueLimited.Add(MotorId);
	return true;
}

void URammsRobotBaseComponent::ClearMotorTorqueLimit(FName MotorId)
{
	if (TorqueLimited.Remove(MotorId) > 0 && Backend_)
	{
		Backend_->SetMotorTorqueLimit(MotorId, 0.0f, 0.0f);
	}
}

void URammsRobotBaseComponent::ClearAllMotorTorqueLimits()
{
	if (Backend_)
	{
		for (const FName& MotorId : TorqueLimited)
		{
			Backend_->SetMotorTorqueLimit(MotorId, 0.0f, 0.0f);
		}
	}
	TorqueLimited.Reset();
}

bool URammsRobotBaseComponent::GetMotorEffort(FName MotorId, double WindowSeconds, FRammsMotorEffort& Out) const
{
	EnsureBackend();
	if (!Backend_ || MotorId.IsNone() || !Backend_->GetMotorEffort(MotorId, WindowSeconds, Out))
	{
		return false;
	}
	if (DirectionOf(MotorId) < 0.0f)
	{
		// The joint's sense to the robot's: the forces negated, the limits
		// mirrored (lower and upper trade places).
		Out.MeanNm = -Out.MeanNm;
		Out.PeakNm = -Out.PeakNm;
		Out.LastNm = -Out.LastNm;
		const double Lower = Out.LowerNm, RatedLower = Out.RatedLowerNm;
		Out.LowerNm = -Out.UpperNm;
		Out.UpperNm = -Lower;
		Out.RatedLowerNm = -Out.RatedUpperNm;
		Out.RatedUpperNm = -RatedLower;
		Swap(Out.AtLowerSeconds, Out.AtUpperSeconds);
	}
	return true;
}

bool URammsRobotBaseComponent::GetMotorTransform(FName MotorId, FTransform& OutWorld) const
{
	EnsureBackend();
	return Backend_ ? Backend_->GetMotorTransform(MotorId, OutWorld) : false;
}

float URammsRobotBaseComponent::GetMotorSeparation(FName MotorIdA, FName MotorIdB) const
{
	FTransform A, B;
	if (GetMotorTransform(MotorIdA, A) && GetMotorTransform(MotorIdB, B))
	{
		return FVector::Dist(A.GetLocation(), B.GetLocation());
	}
	return -1.0f;
}

namespace
{
	/** A torque for the console: N*m, or inf where a side is unbounded. */
	FString TorqueText(double Nm)
	{
		return Nm >= 1e30 ? FString(TEXT("inf")) : Nm <= -1e30 ? FString(TEXT("-inf"))
															   : FString::Printf(TEXT("%.1f"), Nm);
	}

	/** Every robot base playing in World (dev console commands). */
	template <typename FnType>
	int32 ForEachRobotBase(UWorld* World, FnType&& Fn)
	{
		int32 Count = 0;
		for (TObjectIterator<URammsRobotBaseComponent> It; It; ++It)
		{
			URammsRobotBaseComponent* Base = *It;
			if (IsValid(Base) && Base->GetWorld() == World && Base->HasBegunPlay())
			{
				Fn(*Base);
				++Count;
			}
		}
		return Count;
	}

	FAutoConsoleCommandWithWorldAndArgs CmdMotorTorqueLimit(TEXT("Ramms.Motor.TorqueLimit"),
		TEXT("Ramms.Motor.TorqueLimit <Motor> <MinNm> <MaxNm> | <Motor> clear: a motor's torque limit in the robot's sense "
			 "(a drive's per-direction limit, within its own rating), on every robot in this world that has it. A side "
			 "given as inf keeps the motor's own limit there. Dev bench only: the curb controller sets and clears its own."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			if (Args.Num() < 2)
			{
				UE_LOG(LogTemp, Display, TEXT("Ramms.Motor.TorqueLimit <Motor> <MinNm> <MaxNm> | <Motor> clear"));
				return;
			}
			const FName Motor(*Args[0]);
			const bool	bClear = Args[1].Equals(TEXT("clear"), ESearchCase::IgnoreCase);
			if (!bClear && Args.Num() < 3)
			{
				UE_LOG(LogTemp, Display, TEXT("Ramms.Motor.TorqueLimit <Motor> <MinNm> <MaxNm> | <Motor> clear"));
				return;
			}
			// Any inf on a side (inf, +inf, -inf) leaves that side unbounded: the
			// motor's own limit there.
			const float Max = TNumericLimits<float>::Max();
			const auto	Parse = [](const FString& S, float Unbounded) {
				 return S.Equals(TEXT("inf"), ESearchCase::IgnoreCase) || S.Equals(TEXT("+inf"), ESearchCase::IgnoreCase)
						 || S.Equals(TEXT("-inf"), ESearchCase::IgnoreCase)
					 ? Unbounded
					 : FCString::Atof(*S);
			};
			const float Lo = bClear ? 0.0f : Parse(Args[1], -Max);
			const float Hi = bClear ? 0.0f : Parse(Args[2], Max);
			if (!bClear && !(Lo < Hi))
			{
				UE_LOG(LogTemp, Display, TEXT("Ramms.Motor.TorqueLimit: min %s is not under max %s (use 'clear' to clear a limit)"),
					*TorqueText(Lo), *TorqueText(Hi));
				return;
			}
			const int32 N = ForEachRobotBase(World, [&](URammsRobotBaseComponent& Base) {
				const bool bOk = bClear ? (Base.ClearMotorTorqueLimit(Motor), true) : Base.SetMotorTorqueLimit(Motor, Lo, Hi);
				UE_LOG(LogTemp, Display, TEXT("Ramms.Motor.TorqueLimit: %s '%s' %s"), *GetNameSafe(Base.GetOwner()), *Motor.ToString(),
					bClear	  ? TEXT("cleared")
						: bOk ? *FString::Printf(TEXT("limited to [%s, %s] N*m"), *TorqueText(Lo), *TorqueText(Hi))
							  : TEXT("not limited (unsupported)"));
			});
			if (N == 0)
			{
				UE_LOG(LogTemp, Display, TEXT("Ramms.Motor.TorqueLimit: no robot playing in this world"));
			}
		}));

	FAutoConsoleCommandWithWorldAndArgs CmdMotorEffort(TEXT("Ramms.Motor.Effort"),
		TEXT("Ramms.Motor.Effort <Motor> [WindowSeconds=0.1]: what a motor put out over the last window of simulated time "
			 "(mean, peak, last; its limits; time at them), in the robot's sense. The first call on a motor starts recording it."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>& Args, UWorld* World) {
			if (Args.Num() < 1)
			{
				UE_LOG(LogTemp, Display, TEXT("Ramms.Motor.Effort <Motor> [WindowSeconds=0.1]"));
				return;
			}
			const FName	 Motor(*Args[0]);
			const double Window = Args.Num() > 1 ? FCString::Atod(*Args[1]) : 0.1;
			const int32	 N = ForEachRobotBase(World, [&](URammsRobotBaseComponent& Base) {
				 FRammsMotorEffort E;
				 if (!Base.GetMotorEffort(Motor, Window, E))
				 {
					 UE_LOG(LogTemp, Display, TEXT("Ramms.Motor.Effort: %s '%s' no readings (yet, or unsupported)"), *GetNameSafe(Base.GetOwner()),
						 *Motor.ToString());
					 return;
				 }
				 UE_LOG(LogTemp, Display,
					 TEXT("Ramms.Motor.Effort: %s '%s' over %.3f s: mean %.1f, peak %.1f, last %.1f N*m; limits [%s, %s] (rated [%s, %s]); "
						   "%.3f s at lower, %.3f s at upper, %.3f s at rated; t %.3f"),
					 *GetNameSafe(Base.GetOwner()), *Motor.ToString(), E.Seconds, E.MeanNm, E.PeakNm, E.LastNm, *TorqueText(E.LowerNm),
					 *TorqueText(E.UpperNm), *TorqueText(E.RatedLowerNm), *TorqueText(E.RatedUpperNm), E.AtLowerSeconds, E.AtUpperSeconds,
					 E.AtRatedSeconds, E.LatestTime);
			 });
			if (N == 0)
			{
				UE_LOG(LogTemp, Display, TEXT("Ramms.Motor.Effort: no robot playing in this world"));
			}
		}));
} // namespace

// --- the emergency stop and a simulated power loss ------------------------------------------

namespace
{
	bool IsWheelMotor(const FRammsMotorSpec& Spec)
	{
		return Spec.Type != ERammsActuatorType::Position;
	}

	float JointSign(const FRammsMotorSpec& Spec)
	{
		return Spec.Direction < 0.0f ? -1.0f : 1.0f;
	}

	enum class EStopRequestKind : uint8
	{
		/** Wheels off and braked; position actuators held; the rest of the robot held. */
		EmergencyStop,
		/** Everything off and braked. */
		PowerLoss,
		/** Nothing stopped; the wheels' brakes left closed (and, where Commands has a motor, the command it begins with). */
		Linger
	};

	/** A wheel's stop entry. */
	FRammsMotorStop WheelStop(const FRammsMotorSpec& Spec, ERammsMotorStop Stop)
	{
		FRammsMotorStop Entry;
		Entry.MotorId = Spec.Id;
		Entry.Stop = Stop;
		Entry.bBrake = Spec.bHasPowerLossBrake;
		Entry.BrakeTorque = Spec.EStopBrakeTorque > 0.0f ? Spec.EStopBrakeTorque : 0.0f;
		return Entry;
	}

	/** The robot's stop of a kind. Commands: per position motor, in the joint's sense, where an emergency stop
	 *  pins it or what it begins with as the stop lifts. */
	FRammsStopRequest MakeStopRequest(EStopRequestKind Kind, const TArray<FRammsMotorSpec>& Specs, const FRammsStopSettings& Settings, const TMap<FName, float>* Commands)
	{
		FRammsStopRequest Request;
		for (const FRammsMotorSpec& Spec : Specs)
		{
			if (IsWheelMotor(Spec))
			{
				if (Kind != EStopRequestKind::Linger || Spec.bHasPowerLossBrake)
				{
					Request.Motors.Add(WheelStop(Spec, Kind == EStopRequestKind::Linger ? ERammsMotorStop::None : ERammsMotorStop::Off));
				}
				continue;
			}
			const float*	Command = Commands ? Commands->Find(Spec.Id) : nullptr;
			FRammsMotorStop Entry;
			Entry.MotorId = Spec.Id;
			Entry.Command = Command ? *Command : NAN;
			switch (Kind)
			{
				case EStopRequestKind::EmergencyStop:
					Entry.Stop = ERammsMotorStop::Hold;
					break;
				case EStopRequestKind::PowerLoss:
					Entry.Stop = ERammsMotorStop::Off;
					Entry.bBrake = Spec.bHasPowerLossBrake;
					Entry.BrakeTorque = Spec.BrakeTorque > 0.0f ? Spec.BrakeTorque
																: (Settings.UnratedActuatorBrakeTorque > 0.0f ? Settings.UnratedActuatorBrakeTorque : FRammsMotorStop::NoSlip);
					Entry.Command = NAN;
					break;
				default:
					if (!Command)
					{
						continue;
					}
					break;
			}
			Request.Motors.Add(Entry);
		}
		if (Kind == EStopRequestKind::EmergencyStop)
		{
			Request.Others.Stop = ERammsMotorStop::Hold;
		}
		else if (Kind == EStopRequestKind::PowerLoss)
		{
			Request.Others.Stop = ERammsMotorStop::Off;
			Request.Others.bBrake = true;
			Request.Others.BrakeTorque = FRammsMotorStop::NoSlip;
			Request.OthersWithoutBrake = Settings.ActuatorsWithoutPowerLossBrake;
		}
		return Request;
	}
} // namespace

IRammsActuationBackend* URammsRobotBaseComponent::WriteBackend() const
{
	return StopState->Latch.IsActive() ? nullptr : Backend_;
}

ERammsStopState URammsRobotBaseComponent::GetStopState() const
{
	return StopState->Latch.State();
}

bool URammsRobotBaseComponent::IsStopActive() const
{
	return StopState->Latch.IsActive();
}

bool URammsRobotBaseComponent::IsEmergencyStopped() const
{
	return StopState->Latch.bEStop;
}

bool URammsRobotBaseComponent::IsPowerLost() const
{
	return StopState->Latch.bPowerLost;
}

bool URammsRobotBaseComponent::IsPowerRestorePending() const
{
	return StopState->Latch.bPowerLost && StopState->Latch.bRestoreAsked;
}

bool URammsRobotBaseComponent::AreStopBrakesClosed() const
{
	return (StopState->Latch.IsActive() || StopState->bBrakesLinger) && StopState->UnbrakedWheels.Num() == 0;
}

URammsRobotBaseComponent* URammsRobotBaseComponent::FindGoverningBase(const UActorComponent* Component)
{
	const AActor* Actor = Component ? Component->GetOwner() : nullptr;
	for (int32 Depth = 0; Actor != nullptr && Depth <= URammsRobotControlSurfaceComponent::MaxChildActorGatherDepth; ++Depth)
	{
		if (URammsRobotBaseComponent* Base = Actor->FindComponentByClass<URammsRobotBaseComponent>())
		{
			return Base;
		}
		// Up the actors that carry it, as GatherStopParticipants goes down them: as a child actor, else attached.
		const AActor* Carrier = Actor->GetParentActor();
		Actor = Carrier ? Carrier : Actor->GetAttachParentActor();
	}
	return nullptr;
}

void URammsRobotBaseComponent::GatherStopParticipants(TArray<UObject*>& Out) const
{
	Out.Reset();
	TSet<const AActor*> Visited;
	const auto			Gather = [&Out, &Visited](const auto& Self, const AActor* Actor, int32 Depth) -> void {
		 if (!Actor || Visited.Contains(Actor))
		 {
			 return;
		 }
		 Visited.Add(Actor);
		 TArray<UActorComponent*> Own;
		 Actor->GetComponents(Own);
		 for (UActorComponent* Component : Own)
		 {
			 if (Component && Component->GetClass()->ImplementsInterface(URammsStopParticipant::StaticClass()))
			 {
				 Out.Add(Component);
			 }
		 }
		 if (Depth >= URammsRobotControlSurfaceComponent::MaxChildActorGatherDepth)
		 {
			 return;
		 }
		 // The actors it carries: as child actors, and attached under it (a robot's articulation is an actor of
		 // its own, with the arm's controller on it). One with its own robot base is its own robot, with its own
		 // stops.
		 TArray<AActor*> Carried;
		 Actor->GetAttachedActors(Carried, /*bResetArray=*/true, /*bRecursivelyIncludeAttachedActors=*/false);
		 for (UActorComponent* Component : Own)
		 {
			 const UChildActorComponent* AsChild = Cast<UChildActorComponent>(Component);
			 if (AActor* Child = AsChild ? AsChild->GetChildActor() : nullptr)
			 {
				 Carried.AddUnique(Child);
			 }
		 }
		 for (const AActor* Child : Carried)
		 {
			 if (Child && !Child->FindComponentByClass<URammsRobotBaseComponent>())
			 {
				 Self(Self, Child, Depth + 1);
			 }
		 }
	};
	Gather(Gather, GetOwner(), 0);
	Out.StableSort([](const UObject& A, const UObject& B) {
		return Cast<IRammsStopParticipant>(&A)->GetStopOrder() < Cast<IRammsStopParticipant>(&B)->GetStopOrder();
	});
}

void URammsRobotBaseComponent::SetStopNote(const FString& Note, bool bRefusal)
{
	StopState->Note = Note;
	StopState->bNoteIsRefusal = bRefusal;
	StopState->NoteUntil = FPlatformTime::Seconds() + StopSettings.StatusNoteSeconds;
	// (A refusal for something that passes -- the stick held, the robot still moving, no power -- is told so by whoever
	// refused it, and goes once it has passed: StepRefusalNote.)
	StopState->Refusal = bRefusal ? RammsStop::FBaseState::ERefusal::Other : RammsStop::FBaseState::ERefusal::None;
}

void URammsRobotBaseComponent::StepRefusalNote()
{
	using ERefusal = RammsStop::FBaseState::ERefusal;
	RammsStop::FBaseState& S = *StopState;
	if (!S.bNoteIsRefusal || S.Note.IsEmpty() || S.Refusal == ERefusal::None || S.Refusal == ERefusal::Other || FPlatformTime::Seconds() >= S.NoteUntil)
	{
		return;
	}
	bool bGone = false;
	if (S.Refusal == ERefusal::NoPower)
	{
		bGone = !S.Latch.bPowerLost;
	}
	else
	{
		RammsStop::FLeaveConditions Conditions;
		FillLeaveConditions(Conditions);
		bGone = S.Refusal == ERefusal::Input ? Conditions.bInputsCentred : (Conditions.bAtRest || Conditions.bSlipWaived);
	}
	if (bGone)
	{
		// (Let go of the stick, or at rest now: "Not reset: drive.forward is held" is no longer so, and not said.)
		S.Note.Reset();
		S.bNoteIsRefusal = false;
		S.Refusal = ERefusal::None;
	}
}

void URammsRobotBaseComponent::NotifyStopState(ERammsStopState Before)
{
	const ERammsStopState Now = StopState->Latch.State();
	if (Now != Before)
	{
		UE_LOG(LogTemp, Log, TEXT("RammsRobotBaseComponent on '%s': stop state %s -> %s"), *GetNameSafe(GetOwner()), *UEnum::GetValueAsString(Before), *UEnum::GetValueAsString(Now));
		OnStopStateChanged.Broadcast(this, Now, Before);
	}
}

namespace
{
	/** A person at the robot's own controls. */
	bool IsPersonSource(ERammsControlSource Source)
	{
		return Source == ERammsControlSource::Keyboard || Source == ERammsControlSource::Gamepad || Source == ERammsControlSource::Touch;
	}
} // namespace

void URammsRobotBaseComponent::TriggerEmergencyStop()
{
	TriggerEmergencyStopBy(ERammsControlSource::Script);
}

void URammsRobotBaseComponent::TriggerEmergencyStopBy(ERammsControlSource Source)
{
	// (Set, or set again, by a person: a person's from here. Set again by anything else: whoever set it first.)
	StopState->bEStopByPerson = IsPersonSource(Source) || (StopState->bEStopByPerson && StopState->Latch.bEStop);
	const ERammsStopState	 Before = StopState->Latch.State();
	const bool				 bWasSet = StopState->Latch.bEStop;
	const RammsStop::EAction Action = StopState->Latch.TriggerEStop();
	if (bWasSet)
	{
		return; // fired twice: once
	}
	if (Before == ERammsStopState::Running)
	{
		StopState->bKeptThroughReset = false; // (a stop of its own, not one a simulation reset kept)
	}
	if (Action == RammsStop::EAction::ApplyEStop)
	{
		ApplyEmergencyStop();
	}
	else
	{
		// With no power the motors are already off and braked: the controllers are told of the new latch only.
		TArray<UObject*> Participants;
		GatherStopParticipants(Participants);
		for (UObject* Participant : Participants)
		{
			Cast<IRammsStopParticipant>(Participant)->OnRobotStopped(ERammsStopCause::EmergencyStop);
		}
	}
	NotifyStopState(Before);
}

void URammsRobotBaseComponent::SimulatePowerLoss()
{
	SimulatePowerLossBy(ERammsControlSource::Script);
}

void URammsRobotBaseComponent::SimulatePowerLossBy(ERammsControlSource Source)
{
	StopState->bPowerLossByPerson = IsPersonSource(Source) || (StopState->bPowerLossByPerson && StopState->Latch.bPowerLost);
	const ERammsStopState	 Before = StopState->Latch.State();
	if (Before == ERammsStopState::Running)
	{
		StopState->bKeptThroughReset = false;
	}
	const RammsStop::EAction Action = StopState->Latch.LosePower();
	if (Action == RammsStop::EAction::ApplyPowerLoss)
	{
		ApplyPowerLoss();
	}
	NotifyStopState(Before);
}

void URammsRobotBaseComponent::FillLeaveConditions(RammsStop::FLeaveConditions& Conditions) const
{
	if (const URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this))
	{
		Conditions.bInputsCentred = Surface->AreMotionInputsQuiet(StopSettings.ResetQuietSeconds, &Conditions.InputHeld);
	}
	if (Conditions.bInputsCentred)
	{
		TArray<UObject*> Participants;
		GatherStopParticipants(Participants);
		for (UObject* Participant : Participants)
		{
			FString Why;
			if (Cast<IRammsStopParticipant>(Participant)->IsStopClearBlocked(Why))
			{
				Conditions.bInputsCentred = false;
				Conditions.InputHeld = Why;
				break;
			}
		}
	}
	const RammsStop::FRestWatch& Rest = StopState->Rest;
	Conditions.bAtRest = Rest.IsAtRest(StopSettings);
	Conditions.bSlipWaived = Rest.IsSlipping(StopSettings);
	if (Rest.SpeedCmS > StopSettings.ResetRestSpeedCmS)
	{
		Conditions.Moving = FString::Printf(TEXT("%.0f cm/s"), Rest.SpeedCmS);
	}
	else if (Rest.YawRateDegS > StopSettings.ResetRestYawDegS)
	{
		Conditions.Moving = FString::Printf(TEXT("turning %.0f deg/s"), Rest.YawRateDegS);
	}
	else if (Rest.JointRate > StopSettings.ResetRestJointRate)
	{
		Conditions.Moving = TEXT("an actuator is still moving");
	}
	else
	{
		Conditions.Moving = TEXT("coming to rest");
	}
}

FString URammsRobotBaseComponent::WhyStopCannotBeLeft(bool bForReset) const
{
	RammsStop::FLeaveConditions Conditions;
	FillLeaveConditions(Conditions);
	return RammsStop::WhyNotLeave(StopState->Latch, Conditions, bForReset);
}

bool URammsRobotBaseComponent::ResetEmergencyStop(FString& OutRefusal)
{
	// (A Blueprint, a script: not a person at the robot's own controls.)
	return ResetEmergencyStopBy(ERammsControlSource::Script, OutRefusal);
}

bool URammsRobotBaseComponent::ResetEmergencyStopBy(ERammsControlSource Source, FString& OutRefusal)
{
	OutRefusal.Reset();
	if (StopState->Latch.bEStop && StopState->bEStopByPerson && !IsPersonSource(Source))
	{
		// A stop a person set at the robot's own controls is a person's to undo: by priority a remote tool or
		// autonomy outranks the person who stopped the robot, so no source's rank may decide it.
		OutRefusal = TEXT("Not reset: the emergency stop was set at the robot's own controls; reset it there.");
		SetStopNote(OutRefusal, /*bRefusal=*/true);
		return false;
	}
	return ResetEmergencyStopOverride(OutRefusal);
}

bool URammsRobotBaseComponent::IsEmergencyStopSetByPerson() const
{
	return StopState->Latch.bEStop && StopState->bEStopByPerson;
}

bool URammsRobotBaseComponent::IsPowerLossSetByPerson() const
{
	return StopState->Latch.bPowerLost && StopState->bPowerLossByPerson;
}

bool URammsRobotBaseComponent::ResetEmergencyStopOverride(FString& OutRefusal)
{
	OutRefusal.Reset();
	if (!StopState->Latch.IsActive())
	{
		return true; // none set
	}
	RammsStop::FLeaveConditions Conditions;
	FillLeaveConditions(Conditions);
	const ERammsStopState Before = StopState->Latch.State();
	FString				  Why;
	if (StopState->Latch.Reset(Conditions, Why) != RammsStop::EAction::LeaveWarm)
	{
		OutRefusal = FString::Printf(TEXT("Not reset: %s"), *Why);
		SetStopNote(OutRefusal, /*bRefusal=*/true);
		// (What it was refused for, as WhyNotLeave orders the reasons: the note goes once that has passed.)
		using ERefusal = RammsStop::FBaseState::ERefusal;
		StopState->Refusal = StopState->Latch.bPowerLost ? ERefusal::NoPower
			: !Conditions.bInputsCentred				 ? ERefusal::Input
			: !Conditions.bAtRest						 ? ERefusal::Moving
														 : ERefusal::Other;
		return false;
	}
	StopState->bEStopByPerson = false;
	LeaveStopWarm();
	SetStopNote(TEXT("Emergency stop reset. Brakes stay closed until you drive."), /*bRefusal=*/false);
	NotifyStopState(Before);
	return true;
}

bool URammsRobotBaseComponent::RestorePower(FString& OutNote)
{
	return RestorePowerBy(ERammsControlSource::Script, OutNote);
}

bool URammsRobotBaseComponent::RestorePowerBy(ERammsControlSource Source, FString& OutNote)
{
	OutNote.Reset();
	if (StopState->Latch.bPowerLost && StopState->bPowerLossByPerson && !IsPersonSource(Source))
	{
		OutNote = TEXT("Power not restored: it was cut at the robot's own controls; restore it there.");
		SetStopNote(OutNote, /*bRefusal=*/true);
		return false;
	}
	return RestorePowerOverride(OutNote);
}

bool URammsRobotBaseComponent::RestorePowerOverride(FString& OutNote)
{
	OutNote.Reset();
	if (!StopState->Latch.bPowerLost)
	{
		return true; // power is on
	}
	StopState->Latch.AskRestore();
	// (It completes in this component's tick: the rest watch and the inputs are judged there.)
	const FString Why = WhyStopCannotBeLeft(/*bForReset=*/false);
	OutNote = Why.IsEmpty() ? FString(TEXT("Power is coming back.")) : FString::Printf(TEXT("Power comes back once it can: %s"), *Why);
	StopState->Waiting = Why;
	return true;
}

void URammsRobotBaseComponent::ApplyEmergencyStop()
{
	EnsureBackend();
	LoadMotorRegistry();
	RammsStop::FBaseState& S = *StopState;
	S.Rest.Reset(0.0);
	S.Travel.Reset();
	S.Note.Reset();
	// The loops and the torque limits go; no motor is told anything by this component from here. A motor whose
	// torque was limited (a crossing's cap on how hard a landing leg presses) may stand well short of its
	// setpoint: held at that setpoint with the limit gone it would press for it with all it has, in the step the
	// stop latches. It is held within its limit instead: at its setpoint only as far as the limit lets it press
	// where it stands (the backend takes the limit with the stop, before the limits are lifted below); where
	// that is not its setpoint, its command is taken from the backend once it is known (StepStop), at the
	// latest as the stop is left.
	VelocityDrives.Reset();
	VelocityServos.Reset();
	S.UnbrakedWheels.Reset();
	S.Standing = TorqueLimited;
	S.Stood.Reset();
	if (Backend_)
	{
		const TArray<FRammsMotorSpec> Specs = GetMotorSpecs();
		// Where each position actuator is held: a profile this component eases, at its setpoint (no lead); one the
		// backend eases, where the backend freezes it; an unprofiled one where it is commanded now, which the
		// backend says (not the value this component last told it: a motor let go since is parked elsewhere, and
		// so is one whose control something has written past this component).
		TMap<FName, float> Pins;
		for (const FRammsMotorSpec& Spec : Specs)
		{
			if (IsWheelMotor(Spec))
			{
				continue;
			}
			if (const FPositionProfile* Profile = PositionProfiles.Find(Spec.Id))
			{
				if (!Profile->bInBackend)
				{
					Pins.Add(Spec.Id, static_cast<float>(Profile->Setpoint) * JointSign(Spec));
				}
			}
		}
		S.Request = MakeStopRequest(EStopRequestKind::EmergencyStop, Specs, StopSettings, &Pins);
		for (FRammsMotorStop& Entry : S.Request.Motors)
		{
			Entry.bWithinTorqueLimit = Entry.Stop == ERammsMotorStop::Hold && S.Standing.Contains(Entry.MotorId);
		}
		TArray<float> HeldAt;
		S.bBackendStops = Backend_->SetMotorStops(S.Request, &HeldAt);
		// (Only now: the backend has taken each limit with its motor's hold.)
		ClearAllMotorTorqueLimits();
		// What the backend holds each at is the stop's from here: sent again every tick, it must not follow
		// whatever is commanded meanwhile.
		for (int32 i = 0; i < S.Request.Motors.Num(); ++i)
		{
			FRammsMotorStop& Entry = S.Request.Motors[i];
			if (Entry.Stop == ERammsMotorStop::Hold && !FMath::IsFinite(Entry.Command) && HeldAt.IsValidIndex(i) && FMath::IsFinite(HeldAt[i]))
			{
				Entry.Command = HeldAt[i];
			}
		}
		// The books: every position actuator's command is what it is held at, so that whoever commands it next
		// begins there. A motor under the offset layer keeps its offset's plane: frozen, not dropped.
		for (int32 i = 0; i < S.Request.Motors.Num(); ++i)
		{
			const FRammsMotorStop& Entry = S.Request.Motors[i];
			const FRammsMotorSpec* Spec = Motors.Find(Entry.MotorId);
			if (!Spec || Entry.Stop != ERammsMotorStop::Hold)
			{
				continue;
			}
			if (!FMath::IsFinite(Entry.Command))
			{
				continue; // the backend cannot say: it stays where its actuator holds it, the books as they were
			}
			BookHeldCommand(Entry.MotorId, *Spec, Entry.Command * JointSign(*Spec));
		}
		if (!S.bBackendStops)
		{
			// A backend without stops of its own: the wheels' loops ended, their motors at nothing and their brakes
			// closed; a servo eased here told its setpoint once more. The rest keep the commands they have.
			for (const FRammsMotorSpec& Spec : Specs)
			{
				if (IsWheelMotor(Spec))
				{
					Backend_->ClearVelocityDrive(Spec.Id);
					Backend_->SetCommand(Spec.Id, 0.0f);
					CloseFallbackStopBrake(Spec);
				}
				else if (const FPositionProfile* Profile = PositionProfiles.Find(Spec.Id))
				{
					if (!Profile->bInBackend)
					{
						Backend_->SetCommand(Spec.Id, static_cast<float>(Profile->Setpoint) * JointSign(Spec));
					}
				}
			}
		}
	}
	BeginHoldWatch();
	TArray<UObject*> Participants;
	GatherStopParticipants(Participants);
	for (UObject* Participant : Participants)
	{
		Cast<IRammsStopParticipant>(Participant)->OnRobotStopped(ERammsStopCause::EmergencyStop);
	}
}

double URammsRobotBaseComponent::StopWatchClock() const
{
	// The clock the rest watch goes by: the poses' own, else the simulation's, else the world's.
	double Time = Backend_ ? Backend_->GetTransformTime() : -1.0;
	if (Time < 0.0)
	{
		Time = Backend_ ? Backend_->GetSimulationTime() : -1.0;
	}
	if (Time < 0.0)
	{
		Time = GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0;
	}
	return Time;
}

void URammsRobotBaseComponent::BeginHoldWatch(bool bLimitsInForce)
{
	RammsStop::FBaseState& S = *StopState;
	S.bHoldWatchAfterRest = false;
	// What does not hold is said from the latch on (the status line): the watch starts over, its first sample now.
	S.Hold = RammsStop::FHoldWatch();
	S.HoldOrder.Reset();
	// The wheels and actuators this stop leaves without a brake, as authored: free, and said so. A wheel has its
	// row's brake in either stop; a position actuator is held under power in an emergency stop, by its power-off
	// brake without power; the actuators with no row are braked but for those StopSettings names.
	S.NoBrake.Reset();
	for (const FName& MotorId : MotorOrder)
	{
		const FRammsMotorSpec* Spec = Motors.Find(MotorId);
		if (Spec && !Spec->bHasPowerLossBrake && (IsWheelMotor(*Spec) || S.Latch.bPowerLost))
		{
			S.NoBrake.AddUnique(MotorId);
		}
	}
	if (S.Latch.bPowerLost)
	{
		for (const FName& Name : StopSettings.ActuatorsWithoutPowerLossBrake)
		{
			S.NoBrake.AddUnique(Name);
		}
	}
	// The position actuators whose stop can let them move, judged for giving way: without power, one with no brake or
	// with a rated one (a friction brake slips past its figure); a brake that does not slip is its joint pinned where it
	// stands. An emergency stop holds each under power -- one whose torque was limited as it latched (a crossing's
	// capped landing leg) only as hard as that limit lets it press where it stands, so that one is judged too. Each in
	// its own units: a slide's in cm, a hinge's in rad (FHoldWatch). (A pinned joint still swings on its own springs in
	// a hard stop -- Gen1's sprung translators by over a centimetre and back -- which is not giving way.)
	{
		TArray<bool, TInlineAllocator<16>> Judged;
		TArray<bool, TInlineAllocator<16>> Linear;
		for (const FName& MotorId : MotorOrder)
		{
			const FRammsMotorSpec* Spec = Motors.Find(MotorId);
			if (Spec && !IsWheelMotor(*Spec))
			{
				const bool bRated = Spec->BrakeTorque > 0.0f || StopSettings.UnratedActuatorBrakeTorque > 0.0f;
				const bool bLimited = bLimitsInForce && !S.Latch.bPowerLost && S.Standing.Contains(MotorId);
				Judged.Add((S.Latch.bPowerLost && (!Spec->bHasPowerLossBrake || bRated)) || bLimited);
				Linear.Add(Backend_ && Backend_->IsMotorLinear(MotorId));
			}
		}
		S.Hold.SetJudged(Judged);
		S.Hold.SetLinear(Linear);
	}
	SampleHold(StopWatchClock());
	// The wheels that bear the robot as it stops: one that bears nothing once it is at rest has tipped off it.
	S.bTipWatch = false;
	S.TipWheels.Reset();
	S.TipOffSince.Reset();
	S.Tipped.Reset();
	TArray<FName> Wheels;
	for (const FName& MotorId : MotorOrder)
	{
		const FRammsMotorSpec* Spec = Motors.Find(MotorId);
		if (Spec && IsWheelMotor(*Spec))
		{
			Wheels.Add(MotorId);
		}
	}
	FRammsGroundSupport Ground;
	if (Wheels.Num() > 0 && GetGroundSupport(Wheels, 0.1f, Ground) && Ground.Wheels.Num() == Wheels.Num() && Ground.MassKg > 0.0f)
	{
		const double Weight = Ground.MassKg * 9.81;
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			// (A share of the weight worth the name: a wheel brushing the ground bore nothing.)
			if (Ground.Wheels[i].bBearing && Ground.Wheels[i].NormalForceN > 0.02 * Weight)
			{
				S.TipWheels.Add(Wheels[i]);
				S.TipOffSince.Add(-1.0);
			}
		}
		S.bTipWatch = S.TipWheels.Num() > 0;
	}
}

void URammsRobotBaseComponent::SampleHold(double Time)
{
	RammsStop::FBaseState&				 S = *StopState;
	TArray<float, TInlineAllocator<16>>	 Values;
	TArray<FName>						 Order;
	TArray<FVector, TInlineAllocator<2>> Hubs;
	for (const FName& MotorId : MotorOrder)
	{
		const FRammsMotorSpec* Spec = Motors.Find(MotorId);
		if (!Spec)
		{
			continue;
		}
		if (!IsWheelMotor(*Spec))
		{
			Order.Add(MotorId);
			Values.Add(GetMotorValue(MotorId));
		}
		else if (Hubs.Num() < 2)
		{
			FTransform World;
			if (GetMotorTransform(MotorId, World))
			{
				Hubs.Add(World.GetLocation());
			}
		}
	}
	FVector Place = GetOwner() ? GetOwner()->GetActorLocation() : FVector::ZeroVector;
	if (Hubs.Num() == 2)
	{
		Place = 0.5 * (Hubs[0] + Hubs[1]);
	}
	else if (Hubs.Num() == 1)
	{
		Place = Hubs[0];
	}
	S.HoldOrder = MoveTemp(Order);
	S.Hold.Sample(Time, Place, Values);
}

void URammsRobotBaseComponent::StepTipWatch(double Time)
{
	RammsStop::FBaseState& S = *StopState;
	if (!S.bTipWatch)
	{
		return;
	}
	FRammsGroundSupport Ground;
	if (!GetGroundSupport(S.TipWheels, 0.1f, Ground) || Ground.Wheels.Num() != S.TipWheels.Num() || Ground.MassKg <= 0.0f)
	{
		return; // (nothing to read this tick: as it was)
	}
	const double Weight = Ground.MassKg * 9.81;
	bool		 bAllBear = true;
	S.Tipped.Reset();
	for (int32 i = 0; i < S.TipWheels.Num(); ++i)
	{
		const bool bBears = Ground.Wheels[i].bBearing && Ground.Wheels[i].NormalForceN > 0.005 * Weight;
		bAllBear &= bBears;
		if (bBears)
		{
			S.TipOffSince[i] = -1.0;
			continue;
		}
		if (S.TipOffSince[i] < 0.0 || Time < S.TipOffSince[i])
		{
			S.TipOffSince[i] = Time;
		}
		// Off for half a second: not a wheel lifting for a moment as the robot pitches under its brakes.
		if (Time - S.TipOffSince[i] >= 0.5)
		{
			S.Tipped += (S.Tipped.IsEmpty() ? TEXT("") : TEXT(", ")) + S.TipWheels[i].ToString();
		}
	}
	if (bAllBear && !S.Latch.IsActive())
	{
		// Back on every wheel it stood on: nothing more to watch until the next stop.
		S.bTipWatch = false;
		S.TipWheels.Reset();
		S.TipOffSince.Reset();
	}
}

void URammsRobotBaseComponent::ApplyPowerLoss()
{
	EnsureBackend();
	LoadMotorRegistry();
	RammsStop::FBaseState& S = *StopState;
	if (!S.Latch.bEStop)
	{
		S.Rest.Reset(0.0);
		S.Travel.Reset();
	}
	S.Note.Reset();
	VelocityDrives.Reset();
	VelocityServos.Reset();
	// (No motor has power to be limited. A brake that does not slip closes where its joint stands, under what
	// the motor carried within its limit: nothing presses harder for the limit going.)
	ClearAllMotorTorqueLimits();
	S.FallbackHeld.Reset();
	S.FallbackReleased.Reset();
	S.Standing.Reset();
	S.Stood.Reset();
	if (!S.Latch.bEStop)
	{
		S.UnbrakedWheels.Reset();
	}
	if (Backend_)
	{
		const TArray<FRammsMotorSpec> Specs = GetMotorSpecs();
		S.Request = MakeStopRequest(EStopRequestKind::PowerLoss, Specs, StopSettings, nullptr);
		S.bBackendStops = Backend_->SetMotorStops(S.Request);
		if (!S.bBackendStops)
		{
			// A backend without stops of its own: a wheel as at an emergency stop; a braked servo's drive is its
			// brake there, and is left standing at the command it has (told nothing: commanded where it reads,
			// a loaded drive that reads short of its command would give up that much at every power cycle); one
			// without a brake let go.
			for (const FRammsMotorSpec& Spec : Specs)
			{
				if (IsWheelMotor(Spec))
				{
					Backend_->ClearVelocityDrive(Spec.Id);
					Backend_->SetCommand(Spec.Id, 0.0f);
					CloseFallbackStopBrake(Spec);
					continue;
				}
				const FPositionProfile* Profile = PositionProfiles.Find(Spec.Id);
				const float*			Pushed = LastPushed.Find(Spec.Id);
				// (What its drive stands at: a profile's setpoint, which is what the drive was last told; else the
				// last command. Neither: nothing commands it, and nothing will.)
				const bool	bCommanded = Profile != nullptr || Pushed != nullptr;
				const float StandsAt = Profile && !Profile->bInBackend ? static_cast<float>(Profile->Setpoint) : (Pushed ? *Pushed : 0.0f);
				if (!bCommanded)
				{
					continue;
				}
				if (Spec.bHasPowerLossBrake)
				{
					if (Profile && Profile->bInBackend)
					{
						// (A profile the backend was easing: its setpoint is the backend's to know. Where the
						// joint reads, then.)
						Backend_->ClearPositionProfile(Spec.Id);
						const float Reads = Backend_->GetValue(Spec.Id);
						Backend_->SetCommand(Spec.Id, Reads);
						S.FallbackHeld.Add(Spec.Id, Reads * JointSign(Spec));
					}
					else
					{
						S.FallbackHeld.Add(Spec.Id, StandsAt);
					}
				}
				else
				{
					Backend_->ClearPositionProfile(Spec.Id);
					Backend_->ReleaseMotor(Spec.Id);
					S.FallbackReleased.Add(Spec.Id);
				}
			}
		}
		// The controllers are about to forget the brakes they closed: their requests go (the stop's stay).
		for (const FName& MotorId : ControllerBrakes)
		{
			if (!S.StopBrakes.Contains(MotorId))
			{
				Backend_->SetMotorBrake(MotorId, false);
			}
		}
		for (const TPair<FName, FPositionProfile>& Pair : PositionProfiles)
		{
			if (Pair.Value.bInBackend)
			{
				Backend_->ClearPositionProfile(Pair.Key);
			}
		}
	}
	// ...and this component forgets every command, without telling a motor.
	ControllerBrakes.Reset();
	PositionProfiles.Reset();
	LastCommands.Reset();
	LastPushed.Reset();
	CommandOffsets.Reset();
	CommandOffsetLayer.Reset();
	BeginHoldWatch();
	TArray<UObject*> Participants;
	GatherStopParticipants(Participants);
	for (UObject* Participant : Participants)
	{
		Cast<IRammsStopParticipant>(Participant)->OnRobotStopped(ERammsStopCause::PowerLoss);
	}
}

void URammsRobotBaseComponent::LeaveStopWarm()
{
	RammsStop::FBaseState& S = *StopState;
	if (Backend_ && S.bBackendStops)
	{
		const TArray<FRammsMotorSpec> Specs = GetMotorSpecs();
		// A motor held short of its pin with its force cut at its range (a joint blocked at its rating), or one
		// held where it stood whose place the base has not yet taken (StepStop), begins from the command under
		// which it gives the force it gives where it stands: un-pinned on another, it would step.
		TMap<FName, float> Begin; // the joint's sense
		for (const FRammsMotorSpec& Spec : Specs)
		{
			FRammsMotorStopState State;
			const float*		 Booked = LastPushed.Find(Spec.Id);
			if (IsWheelMotor(Spec) || !Booked || !Backend_->GetMotorStopState(Spec.Id, State) || !State.bHeld || !State.bResumeKnown)
			{
				continue;
			}
			const float Robot = ClampToControlRange(&Spec, State.ResumeCommand * JointSign(Spec));
			if (FMath::Abs(Robot - *Booked) > 1.0e-4f)
			{
				Begin.Add(Spec.Id, Robot * JointSign(Spec));
				BookHeldCommand(Spec.Id, Spec, Robot);
			}
			else if (S.Stood.Contains(Spec.Id))
			{
				// (Held where it stood, its command already that place: it begins there all the same, so that
				// its profile does.)
				Begin.Add(Spec.Id, *Booked * JointSign(Spec));
			}
		}
		// Every servo un-pinned on the command it was pinned at, or begins with (nothing steps); the wheels'
		// brakes left closed.
		S.Request = MakeStopRequest(EStopRequestKind::Linger, Specs, StopSettings, Begin.Num() > 0 ? &Begin : nullptr);
		Backend_->SetMotorStops(S.Request);
		S.Standing.Reset();
		S.Stood.Reset();
		for (const FRammsMotorSpec& Spec : Specs)
		{
			const float* Value = Begin.Find(Spec.Id);
			if (FPositionProfile* Profile = Value ? PositionProfiles.Find(Spec.Id) : nullptr)
			{
				// (Its profile starts over there: the one the stop froze stands at the old setpoint.)
				Profile->bInBackend = false;
				PushCommand(Spec.Id, &Spec, *Value * JointSign(Spec));
			}
		}
	}
	S.bBrakesLinger = true;
	TArray<UObject*> Participants;
	GatherStopParticipants(Participants);
	for (UObject* Participant : Participants)
	{
		Cast<IRammsStopParticipant>(Participant)->OnRobotStopCleared();
	}
}

void URammsRobotBaseComponent::LeaveStopCold()
{
	RammsStop::FBaseState&		  S = *StopState;
	const bool					  bStillEmergencyStopped = S.Latch.bEStop;
	const TArray<FRammsMotorSpec> Specs = GetMotorSpecs();
	// What each position actuator begins with: the command under which its servo carries what its brake carries
	// now, so that nothing sags as the brakes hand over; where the backend cannot say, where the joint reads.
	TMap<FName, float> Resume;		// the robot's sense
	TMap<FName, float> ResumeJoint; // the joint's
	if (Backend_)
	{
		for (const FRammsMotorSpec& Spec : Specs)
		{
			if (IsWheelMotor(Spec))
			{
				continue;
			}
			if (!S.bBackendStops)
			{
				// A backend whose drives were the brakes: each begins with the command its drive has stood at
				// all along; one let go for want of a brake, where it reads; one nothing commanded, nothing.
				if (const float* Held = S.FallbackHeld.Find(Spec.Id))
				{
					Resume.Add(Spec.Id, *Held);
					ResumeJoint.Add(Spec.Id, *Held * JointSign(Spec));
					continue;
				}
				if (!S.FallbackReleased.Contains(Spec.Id))
				{
					continue;
				}
			}
			FRammsMotorStopState State;
			const float			 Joint = Backend_->GetMotorStopState(Spec.Id, State) && State.bInForce ? State.ResumeCommand : Backend_->GetValue(Spec.Id);
			const float			 Robot = ClampToControlRange(&Spec, Joint * JointSign(Spec));
			Resume.Add(Spec.Id, Robot);
			ResumeJoint.Add(Spec.Id, Robot * JointSign(Spec));
		}
	}
	// The books first (no motor is told yet): each position actuator commanded where it resumes, a profiled one's
	// profile standing there, so that a controller starting cold reads the commands it will take over from.
	for (const FRammsMotorSpec& Spec : Specs)
	{
		if (const float* Value = Resume.Find(Spec.Id))
		{
			LastCommands.Add(Spec.Id, *Value);
			LastPushed.Add(Spec.Id, *Value);
			if (Spec.MaxVelocity > 0.0f || Spec.MaxAcceleration > 0.0f)
			{
				FPositionProfile& Profile = PositionProfiles.FindOrAdd(Spec.Id);
				Profile.Target = Profile.Setpoint = *Value;
				Profile.Rate = 0.0;
				Profile.bInBackend = false;
			}
		}
	}
	// The controllers go cold before the motors come back; every write of theirs is still refused.
	TArray<UObject*> Participants;
	GatherStopParticipants(Participants);
	for (UObject* Participant : Participants)
	{
		Cast<IRammsStopParticipant>(Participant)->OnRobotPowerRestored();
	}
	// Only now is power back.
	{
		RammsStop::FLeaveConditions Met;
		FString						Unused;
		S.Latch.StepRestore(Met, Unused);
	}
	if (Backend_)
	{
		if (S.bBackendStops)
		{
			// The motors back in the step that stages each its resume command; under an emergency stop, from
			// switched off to held there.
			S.Request = MakeStopRequest(bStillEmergencyStopped ? EStopRequestKind::EmergencyStop : EStopRequestKind::Linger, Specs, StopSettings, &ResumeJoint);
			Backend_->SetMotorStops(S.Request);
		}
		else
		{
			// (A backend whose drives were the brakes: a servo let go for want of a brake is commanded where it
			// reads, with the power back -- under an emergency stop too, which holds every servo under power.)
			for (const FRammsMotorSpec& Spec : Specs)
			{
				if (S.FallbackReleased.Contains(Spec.Id) && ResumeJoint.Contains(Spec.Id))
				{
					Backend_->SetCommand(Spec.Id, ResumeJoint.FindRef(Spec.Id));
				}
			}
		}
	}
	S.FallbackHeld.Reset();
	S.FallbackReleased.Reset();
	if (bStillEmergencyStopped)
	{
		return;
	}
	if (Backend_ && S.bBackendStops)
	{
		// A profiled actuator's profile into the backend, from the resume command: not from the joint, which
		// reads short of it by what the brake carried.
		for (const FRammsMotorSpec& Spec : Specs)
		{
			const float* Value = Resume.Find(Spec.Id);
			if (Value && PositionProfiles.Contains(Spec.Id))
			{
				PushCommand(Spec.Id, &Spec, *Value);
			}
		}
	}
	S.bBrakesLinger = true;
	for (UObject* Participant : Participants)
	{
		if (IsValid(Participant))
		{
			Cast<IRammsStopParticipant>(Participant)->OnRobotStopCleared();
		}
	}
}

void URammsRobotBaseComponent::LiftStopBrakes()
{
	RammsStop::FBaseState& S = *StopState;
	S.bBrakesLinger = false;
	if (!S.Latch.IsActive())
	{
		// (Nothing of a stop is stepped from here: the physics clock is no longer watched.)
		S.LastClock = -1.0;
	}
	if (Backend_)
	{
		if (S.bBackendStops)
		{
			S.Request = FRammsStopRequest();
			Backend_->SetMotorStops(S.Request);
		}
		else
		{
			for (const FName& MotorId : S.StopBrakes)
			{
				if (!ControllerBrakes.Contains(MotorId))
				{
					Backend_->SetMotorBrake(MotorId, false);
				}
			}
		}
	}
	S.StopBrakes.Reset();
	S.UnbrakedWheels.Reset();
}

void URammsRobotBaseComponent::BookHeldCommand(FName MotorId, const FRammsMotorSpec& Spec, float Held)
{
	// The books: the motor's command is what it is held at, so that whoever commands it next begins there. A
	// motor under the offset layer keeps its offset's plane: frozen, not dropped.
	if (FPositionProfile* Profile = PositionProfiles.Find(MotorId))
	{
		Profile->Target = Profile->Setpoint = Held;
		Profile->Rate = 0.0;
	}
	LastPushed.Add(MotorId, Held);
	float* Baseline = LastCommands.Find(MotorId);
	if (FCommandOffset* Layered = CommandOffsets.Find(MotorId))
	{
		if (Baseline)
		{
			Layered->Effective = Held;
			*Baseline = ClampToControlRange(&Spec, Held - Layered->Offset);
			Layered->Offset = Held - *Baseline;
		}
		Layered->bDirty = false;
		Layered->bToldLate = false;
	}
	else if (Baseline)
	{
		*Baseline = Held;
	}
}

void URammsRobotBaseComponent::CloseFallbackStopBrake(const FRammsMotorSpec& Spec)
{
	RammsStop::FBaseState& S = *StopState;
	if (!Spec.bHasPowerLossBrake)
	{
		return; // authored without one: free by intent
	}
	if (Backend_->SetMotorBrake(Spec.Id, true))
	{
		S.StopBrakes.Add(Spec.Id);
		return;
	}
	// Its row says it has a brake and the backend has none for it: it is unpowered and free. Said, not passed
	// over: the status must not read "stopped and held".
	if (!S.UnbrakedWheels.Contains(Spec.Id))
	{
		S.UnbrakedWheels.Add(Spec.Id);
		UE_LOG(LogTemp, Warning, TEXT("RammsRobotBaseComponent on '%s': the stop cannot brake wheel motor '%s' (the backend has no brake for it): it is unpowered and free."),
			*GetNameSafe(GetOwner()), *Spec.Id.ToString());
	}
}

void URammsRobotBaseComponent::NoteStopRefusal(const FString& Why)
{
	SetStopNote(Why, /*bRefusal=*/true);
}

void URammsRobotBaseComponent::NoteWheelDriven(FName MotorId)
{
	if (StopState->bBrakesLinger && !StopState->Latch.IsActive())
	{
		LiftStopBrakes();
	}
}

void URammsRobotBaseComponent::SampleRest()
{
	// The chassis from the first two wheel motors' poses (a robot sliding on locked wheels is not at rest), on the
	// clock those poses are of; the position actuator that travelled furthest over the rest time (not the fastest
	// at this instant: a held joint that trembles under a rocking load is at rest).
	const double						 Time = StopWatchClock();
	TArray<FVector, TInlineAllocator<2>> Hubs;
	TArray<float, TInlineAllocator<16>>	 Joints;
	for (const FName& MotorId : MotorOrder)
	{
		const FRammsMotorSpec* Spec = Motors.Find(MotorId);
		if (!Spec)
		{
			continue;
		}
		if (!IsWheelMotor(*Spec))
		{
			Joints.Add(GetMotorValue(MotorId));
		}
		else if (Hubs.Num() < 2)
		{
			FTransform World;
			if (GetMotorTransform(MotorId, World))
			{
				Hubs.Add(World.GetLocation());
			}
		}
	}
	FVector Place = GetOwner() ? GetOwner()->GetActorLocation() : FVector::ZeroVector;
	double	Yaw = GetOwner() ? GetOwner()->GetActorRotation().Yaw : 0.0;
	if (Hubs.Num() == 2)
	{
		Place = 0.5 * (Hubs[0] + Hubs[1]);
		const FVector Across = Hubs[1] - Hubs[0];
		if (Across.SizeSquared2D() > 1.0)
		{
			Yaw = FMath::RadiansToDegrees(FMath::Atan2(Across.Y, Across.X));
		}
	}
	else if (Hubs.Num() == 1)
	{
		Place = Hubs[0];
	}
	const double JointRate = StopState->Travel.Sample(Time, Joints, StopSettings.ResetRestSeconds);
	StopState->Rest.Sample(Time, Place, Yaw, JointRate, StopSettings);
	// (The hold watch on the same samples' clock; after a simulation reset that kept the stop, from once the robot has
	// come to rest at its start.)
	if (!StopState->bHoldWatchAfterRest)
	{
		SampleHold(Time);
	}
	else if (StopState->Rest.IsAtRest(StopSettings))
	{
		StopState->bHoldWatchAfterRest = false;
		BeginHoldWatch(/*bLimitsInForce=*/false);
	}
}

void URammsRobotBaseComponent::StepStop()
{
	EnsureBackend();
	RammsStop::FBaseState& S = *StopState;
	// A simulation reset (the physics clock ran backwards): the robot is back at its start.
	const double Clock = Backend_ ? Backend_->GetSimulationTime() : -1.0;
	const bool	 bWentBack = Clock >= 0.0 && S.LastClock >= 0.0 && Clock < S.LastClock - 1e-9;
	S.LastClock = Clock;
	if (bWentBack)
	{
		// Back at its start: whatever it rested on since the stop is not where it stands now.
		S.bTipWatch = false;
		S.TipWheels.Reset();
		S.TipOffSince.Reset();
		S.Tipped.Reset();
	}
	if (bWentBack && (S.Latch.IsActive() || S.bBrakesLinger))
	{
		// A latch set by a person at the robot's own controls stays through the reset, whoever asked for it: undone only
		// there. The rest go with it (unless the robot is authored to keep every latch).
		const bool bKeepAll = !StopSettings.bClearOnSimulationReset;
		const bool bKeepEStop = S.Latch.bEStop && (S.bEStopByPerson || bKeepAll);
		const bool bKeepPower = S.Latch.bPowerLost && (S.bPowerLossByPerson || bKeepAll);
		if (bKeepEStop || bKeepPower)
		{
			KeepStopThroughSimulationReset(bKeepEStop, bKeepPower);
		}
		else if (!bKeepAll)
		{
			ClearStopsForSimulationReset();
			return;
		}
	}
	if (!S.Latch.IsActive())
	{
		StepTipWatch(StopWatchClock());
		return; // only the wheels' brakes linger, or the robot is watched until it stands on its wheels again
	}
	SampleRest();
	StepTipWatch(StopWatchClock());
	StepRefusalNote();
	if (Backend_ && S.bBackendStops)
	{
		// A motor held within its torque limit: where it is pinned, once the backend says (a physics step has run
		// on the hold). Where that is not the setpoint it was held at, its command is that from here; either way
		// the stop names the place when it is sent again, with no limit to take it by a second time.
		for (auto It = S.Standing.CreateIterator(); It; ++It)
		{
			const FRammsMotorSpec* Spec = Motors.Find(*It);
			FRammsMotorStopState   State;
			if (!Spec || S.Latch.bPowerLost)
			{
				It.RemoveCurrent();
				continue;
			}
			if (!Backend_->GetMotorStopState(*It, State) || !State.bHeld || !State.bResumeKnown)
			{
				continue;
			}
			const float	 Joint = ClampToControlRange(Spec, State.ResumeCommand * JointSign(*Spec)) * JointSign(*Spec);
			const float* Booked = LastPushed.Find(*It);
			if (!Booked || FMath::Abs(Joint * JointSign(*Spec) - *Booked) > 1.0e-4f)
			{
				BookHeldCommand(*It, *Spec, Joint * JointSign(*Spec));
				S.Stood.Add(*It);
			}
			if (FRammsMotorStop* Entry = S.Request.Motors.FindByPredicate([Id = *It](const FRammsMotorStop& E) { return E.MotorId == Id; }))
			{
				Entry->Command = Joint;
				Entry->bWithinTorqueLimit = false;
			}
			It.RemoveCurrent();
		}
		// Sent again: a model compiled since, or late, is stopped all the same.
		Backend_->SetMotorStops(S.Request);
	}
	if (S.Latch.bPowerLost && S.Latch.bRestoreAsked)
	{
		S.Waiting = WhyStopCannotBeLeft(/*bForReset=*/false);
		if (S.Waiting.IsEmpty())
		{
			const ERammsStopState Before = S.Latch.State();
			S.bPowerLossByPerson = false;
			LeaveStopCold();
			SetStopNote(S.Latch.bEStop ? TEXT("Power restored: the emergency stop is still set.") : TEXT("Power restored. Brakes stay closed until you drive."), /*bRefusal=*/false);
			NotifyStopState(Before);
		}
	}
}

void URammsRobotBaseComponent::ClearStopsForSimulationReset()
{
	RammsStop::FBaseState& S = *StopState;
	const ERammsStopState  Before = S.Latch.State();
	const bool			   bWasLatched = S.Latch.Clear();
	S.bBrakesLinger = false;
	if (Backend_)
	{
		if (S.bBackendStops)
		{
			S.Request = FRammsStopRequest();
			Backend_->SetMotorStops(S.Request);
		}
		else
		{
			for (const FName& MotorId : S.StopBrakes)
			{
				if (!ControllerBrakes.Contains(MotorId))
				{
					Backend_->SetMotorBrake(MotorId, false);
				}
			}
		}
	}
	S.StopBrakes.Reset();
	S.UnbrakedWheels.Reset();
	S.FallbackHeld.Reset();
	S.FallbackReleased.Reset();
	S.Standing.Reset();
	S.Stood.Reset();
	S.Note.Reset();
	S.bEStopByPerson = S.bPowerLossByPerson = false;
	S.bTipWatch = false;
	S.TipWheels.Reset();
	S.TipOffSince.Reset();
	S.Tipped.Reset();
	S.NoBrake.Reset();
	// (The latches are clear from here: the limits the stop kept go with it.)
	ClearAllMotorTorqueLimits();
	if (bWasLatched)
	{
		// Every controller starts over on that event by itself; told here too, so that none waits on a latch.
		TArray<UObject*> Participants;
		GatherStopParticipants(Participants);
		for (UObject* Participant : Participants)
		{
			Cast<IRammsStopParticipant>(Participant)->OnRobotPowerRestored();
		}
		for (UObject* Participant : Participants)
		{
			if (IsValid(Participant))
			{
				Cast<IRammsStopParticipant>(Participant)->OnRobotStopCleared();
			}
		}
	}
	NotifyStopState(Before);
}

void URammsRobotBaseComponent::KeepStopThroughSimulationReset(bool bKeepEStop, bool bKeepPower)
{
	RammsStop::FBaseState& S = *StopState;
	const ERammsStopState  Before = S.Latch.State();
	// A latch not kept goes with the reset (a script's power loss under a person's emergency stop, or the other way).
	const bool bPowerBack = S.Latch.bPowerLost && !bKeepPower;
	S.Latch.bEStop = bKeepEStop;
	S.bEStopByPerson = bKeepEStop && S.bEStopByPerson;
	S.Latch.bPowerLost = bKeepPower;
	S.Latch.bRestoreAsked = bKeepPower && S.Latch.bRestoreAsked;
	S.bPowerLossByPerson = bKeepPower && S.bPowerLossByPerson;
	S.bBrakesLinger = false;
	S.bKeptThroughReset = true;
	// Back at its start: what it was held at, what it rested on and how far it went belong to where it was.
	S.Rest.Reset(0.0);
	S.Travel.Reset();
	S.Waiting.Reset();
	S.Standing.Reset();
	S.Stood.Reset();
	S.FallbackHeld.Reset();
	S.FallbackReleased.Reset();
	VelocityDrives.Reset();
	VelocityServos.Reset();
	ClearAllMotorTorqueLimits();
	if (bPowerBack)
	{
		// (Power came back with the reset: the controllers start cold, as at a restore; the emergency stop holds them.)
		ControllerBrakes.Reset();
		PositionProfiles.Reset();
		LastCommands.Reset();
		LastPushed.Reset();
		CommandOffsets.Reset();
		CommandOffsetLayer.Reset();
	}
	if (Backend_ && S.bBackendStops)
	{
		// Every actuator the stop holds is pinned afresh where it stands now, at the start: what it was held at before
		// the reset is a run's worth of travel away, and held there it would be driven back to it.
		const TArray<FRammsMotorSpec> Specs = GetMotorSpecs();
		S.Request = MakeStopRequest(bKeepPower ? EStopRequestKind::PowerLoss : EStopRequestKind::EmergencyStop, Specs, StopSettings, nullptr);
		S.Request.bWhereTheyStand = true;
		Backend_->SetMotorStops(S.Request);
		S.Request.bWhereTheyStand = false; // (once: the requests after it are as ever)
	}
	// (What it holds is watched from once it has come to rest at the start: StepStop.)
	S.Hold = RammsStop::FHoldWatch();
	S.HoldOrder.Reset();
	S.NoBrake.Reset();
	S.bTipWatch = false;
	S.TipWheels.Reset();
	S.TipOffSince.Reset();
	S.Tipped.Reset();
	S.bHoldWatchAfterRest = true;
	if (Backend_ && S.bBackendStops && !bKeepPower)
	{
		// Under power, each held position actuator's command is taken from where the backend has pinned it, once it
		// says (StepStop), so that whoever commands it after the reset begins there. (After the hold watch has begun:
		// none of them is held within a torque limit.)
		for (const FName& MotorId : MotorOrder)
		{
			const FRammsMotorSpec* Spec = Motors.Find(MotorId);
			if (Spec && !IsWheelMotor(*Spec))
			{
				S.Standing.Add(MotorId);
			}
		}
	}
	TArray<UObject*> Participants;
	GatherStopParticipants(Participants);
	if (bPowerBack)
	{
		for (UObject* Participant : Participants)
		{
			Cast<IRammsStopParticipant>(Participant)->OnRobotPowerRestored();
		}
	}
	UE_LOG(LogTemp, Log, TEXT("RammsRobotBaseComponent on '%s': the simulation was reset under a stop that stays (%s): every actuator held where it stands at the start"),
		*GetNameSafe(GetOwner()), *UEnum::GetValueAsString(S.Latch.State()));
	NotifyStopState(Before);
}

double URammsRobotBaseComponent::GetStopClockSeconds() const
{
	if (StopState->Clock)
	{
		return StopState->Clock();
	}
	// The simulation's clock where it keeps one (the world's else): the robot's own time, so that a slow frame-locked
	// frame is not a quiet time gone by, and a test's rig steps it as it steps the robot.
	const double Simulated = GetSimulationTime();
	return Simulated >= 0.0 ? Simulated : (GetWorld() ? GetWorld()->GetTimeSeconds() : FPlatformTime::Seconds());
}

void URammsRobotBaseComponent::SetStopClockForTesting(TFunction<double()> Clock)
{
	StopState->Clock = MoveTemp(Clock);
}

uint64 URammsRobotBaseComponent::GetStopFrameCounter() const
{
	// This component's own ticks: once a frame in play, as GFrameCounter counts; once a step in a test's rig, which ticks
	// it by hand within one engine frame.
	return StopState->Frame ? StopState->Frame() : StopState->Ticks;
}

void URammsRobotBaseComponent::SetStopFrameForTesting(TFunction<uint64()> Frame)
{
	StopState->Frame = MoveTemp(Frame);
}

bool URammsRobotBaseComponent::IsWithinStopQuietTime(double LastOffCentreSeconds, uint64 LastOffCentreFrame) const
{
	// The quiet time on the robot's own clock (GetStopClockSeconds). A clock gone back since (a simulation reset): the
	// input is from before it, and long gone.
	const double Since = GetStopClockSeconds() - LastOffCentreSeconds;
	if (Since < 0.0 || (StopState->bResetSeen && LastOffCentreFrame < StopState->ResetFrame))
	{
		return false; // (noted before a simulation reset, whose clock has begun again: long gone)
	}
	// ...and not in the last three frames either, as the control surface judges its own inputs: one frame slower than
	// the quiet time (an unlocked stall, a slow frame-locked frame) is not a quiet time gone by. (Not under a test's
	// clock with no test's frame count: a test runs in one frame.)
	const bool	 bFrames = !StopState->Clock || StopState->Frame;
	const uint64 Now = GetStopFrameCounter();
	return Since < StopSettings.ResetQuietSeconds || (bFrames && Now >= LastOffCentreFrame && Now - LastOffCentreFrame < 3);
}

FString URammsRobotBaseComponent::GetStopStatus(ERammsControlTextSeverity& OutSeverity) const
{
	const RammsStop::FBaseState& S = *StopState;
	RammsStop::FStatus			 Status;
	Status.State = S.Latch.State();
	Status.bRestoreAsked = S.Latch.bPowerLost && S.Latch.bRestoreAsked;
	Status.bStill = S.Rest.IsStill();
	Status.bSlipping = Status.bSlipWaived = S.Rest.IsSlipping(StopSettings);
	Status.SpeedCmS = S.Rest.SpeedCmS;
	if (FPlatformTime::Seconds() < S.NoteUntil)
	{
		Status.Note = S.Note;
		Status.bNoteIsRefusal = S.bNoteIsRefusal;
	}
	Status.Waiting = S.Waiting;
	Status.bBrakesLinger = S.bBrakesLinger;
	Status.bEStopAtControls = S.Latch.bEStop && S.bEStopByPerson;
	Status.bPowerLossAtControls = S.Latch.bPowerLost && S.bPowerLossByPerson;
	Status.bKeptThroughReset = S.bKeptThroughReset && S.Latch.IsActive();
	for (const FName& MotorId : S.UnbrakedWheels)
	{
		Status.Unbraked += (Status.Unbraked.IsEmpty() ? TEXT("") : TEXT(", ")) + MotorId.ToString();
	}
	// What the robot does under the stop, as it is this frame (FHoldWatch): every line says it, a refusal's included.
	Status.Tipped = S.Tipped;
	if (S.Latch.IsActive())
	{
		Status.SpeedCmS = S.Hold.SpeedCmS;
		Status.bSlowing = S.Hold.bSlowing;
		Status.bSliding = S.Hold.bSliding;
		Status.bGaining = S.Hold.bGaining;
		Status.GoneCm = S.Hold.GoneCm;
		for (int32 i = 0; i < S.HoldOrder.Num() && i < S.Hold.GaveWay.Num(); ++i)
		{
			if (S.Hold.GaveWay[i])
			{
				Status.GaveWay += FString::Printf(TEXT("%s%s moved %.2f"), Status.GaveWay.IsEmpty() ? TEXT("") : TEXT(", "), *S.HoldOrder[i].ToString(),
					S.Hold.FromLatch.IsValidIndex(i) ? S.Hold.FromLatch[i] : 0.0f);
			}
		}
		for (const FName& Name : S.NoBrake)
		{
			Status.NoBrake += (Status.NoBrake.IsEmpty() ? TEXT("") : TEXT(", ")) + Name.ToString();
		}
	}
	if (!S.Latch.IsActive())
	{
		// Left out of a drive stance (stopped in a mode switch, or the power back with the joints elsewhere): the
		// robot does not drive until a drive mode is selected, and says so for as long.
		const AActor*				   Owner = GetOwner();
		const URammsDriveModeSelector* Selector = Owner ? Owner->FindComponentByClass<URammsDriveModeSelector>() : nullptr;
		Status.bStancePending = Selector && Selector->IsStancePending();
	}
	else
	{
		if (const URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this))
		{
			Status.bInputHeld = !Surface->AreMotionInputsQuiet(StopSettings.ResetQuietSeconds, &Status.InputHeld);
		}
	}
	return RammsStop::StatusLine(Status, OutSeverity);
}

namespace
{
	FAutoConsoleCommandWithWorldAndArgs CmdStopEStop(TEXT("Ramms.Stop.EStop"), TEXT("The emergency stop, on every robot playing in this world (reset with Ramms.Stop.Reset)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			ForEachRobotBase(World, [](URammsRobotBaseComponent& Base) { Base.TriggerEmergencyStop(); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdStopReset(TEXT("Ramms.Stop.Reset"),
		TEXT("A developer's override: reset the emergency stop on every robot playing in this world, whoever set it -- one set at a robot's own "
			 "controls too, which nothing else but those controls resets. Still refused while a motion input is off centre or the robot still "
			 "moves."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			ForEachRobotBase(World, [](URammsRobotBaseComponent& Base) {
				FString	   Why;
				const bool bReset = Base.ResetEmergencyStopOverride(Why);
				UE_LOG(LogTemp, Display, TEXT("Ramms.Stop.Reset: %s %s"), *GetNameSafe(Base.GetOwner()), bReset ? TEXT("reset") : *Why);
			});
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdStopPowerLoss(TEXT("Ramms.Stop.PowerLoss"), TEXT("A simulated power loss on every robot playing in this world (Ramms.Stop.PowerRestore brings it back)."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			ForEachRobotBase(World, [](URammsRobotBaseComponent& Base) { Base.SimulatePowerLoss(); });
		}));
	FAutoConsoleCommandWithWorldAndArgs CmdStopPowerRestore(TEXT("Ramms.Stop.PowerRestore"),
		TEXT("A developer's override: power back on every robot playing in this world, whoever cut it (one cut at a robot's own controls too); "
			 "it completes once the motion inputs are at centre and the robot is at rest."),
		FConsoleCommandWithWorldAndArgsDelegate::CreateLambda([](const TArray<FString>&, UWorld* World) {
			ForEachRobotBase(World, [](URammsRobotBaseComponent& Base) {
				FString Note;
				Base.RestorePowerOverride(Note);
				UE_LOG(LogTemp, Display, TEXT("Ramms.Stop.PowerRestore: %s %s"), *GetNameSafe(Base.GetOwner()), *Note);
			});
		}));
} // namespace
