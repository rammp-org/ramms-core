// Copyright Epic Games, Inc. All Rights Reserved.

#include "RammsSeatMechanismController.h"

#include "Curb/RammsCurbLibrary.h"
#include "Engine/DataTable.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "RammsCurbNegotiationController.h"
#include "RammsDriveMode.h"
#include "RammsDriveModeSelector.h"
#include "RammsRobotBaseComponent.h"

namespace
{
	/** How long (simulated s) one ask to go slower stands: renewed every tick while the seat is forward, so a seat
	 *  controller that stops asking (stood down, torn down) leaves nothing behind for long. */
	constexpr float SpeedLimitHoldSeconds = 0.25f;

	/** How long (simulated s) seat.status tells of a move forward kept back. */
	constexpr double KeptBackNoteSeconds = 3.0;

	/** A target this far (cm) past the limit is noted as kept back (closer is the limit itself, in float). */
	constexpr double KeptBackNoteCm = 1e-3;

	/** The top speed (cm/s) a limit's table gives Forward cm forward of it: straight between its points, the first
	 *  point's speed before it and the last's past it; never below 0. */
	float TopSpeedAt(const TArray<FVector2D>& Points, double Forward)
	{
		check(Points.Num() > 0);
		double Speed = Points.Last().Y;
		if (Forward <= Points[0].X)
		{
			Speed = Points[0].Y;
		}
		else
		{
			for (int32 i = 1; i < Points.Num(); ++i)
			{
				if (Forward <= Points[i].X)
				{
					const double Span = Points[i].X - Points[i - 1].X;
					const double Along = Span > UE_SMALL_NUMBER ? (Forward - Points[i - 1].X) / Span : 1.0;
					Speed = FMath::Lerp(Points[i - 1].Y, Points[i].Y, FMath::Clamp(Along, 0.0, 1.0));
					break;
				}
			}
		}
		return static_cast<float>(FMath::Max(Speed, 0.0));
	}

	UActorComponent* ActiveDriveModeComponent(const AActor* Owner)
	{
		if (Owner)
		{
			for (UActorComponent* Component : Owner->GetComponents())
			{
				if (const IRammsDriveMode* Mode = Cast<IRammsDriveMode>(Component); Mode && Mode->IsDriveModeActive())
				{
					return Component;
				}
			}
		}
		return nullptr;
	}
} // namespace

URammsSeatMechanismController::URammsSeatMechanismController()
{
	// The jog stick integrates a rate into the pivot each frame.
	PrimaryComponentTick.bCanEverTick = true;
}

void URammsSeatMechanismController::BeginPlay()
{
	Super::BeginPlay();

	FRamms5BarLinkageSpec Resolved = Linkage;
	if (KinematicTable && !LinkageRow.IsNone())
	{
		static const FString Context(TEXT("RammsSeatMechanismController"));
		if (const FRamms5BarLinkageSpec* Row = KinematicTable->FindRow<FRamms5BarLinkageSpec>(LinkageRow, Context))
		{
			Resolved = *Row;
		}
		else
		{
			UE_LOG(LogTemp, Warning, TEXT("RammsSeatMechanismController on '%s': row '%s' not found in the kinematic table; using the inline linkage."),
				*GetNameSafe(GetOwner()), *LinkageRow.ToString());
		}
	}
	Mechanism = FRammsCurbSeat();
	Mechanism.Linkage = Resolved;
	Mechanism.PivotBeyondEndpointCm = PivotBeyondEndpointCm;
	Mechanism.TiltMotor = TiltMotor;
	Mechanism.TiltAngleSign = TiltAngleSign < 0.0f ? -1.0f : 1.0f;
	Mechanism.MaxPitchDeg = MaxTiltDeg;

	const rammp::curb::SeatPose Zero = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Mechanism), rammp::Vec2d{});
	bResolved = Mechanism.IsSet() && Zero.valid;
	LinkAngle0 = Zero.link_angle;
	if (!bResolved)
	{
		UE_LOG(LogTemp, Warning, TEXT("RammsSeatMechanismController on '%s': the seat's 5-bar is unset or does not close at its zero pose; no seat controls."),
			*GetNameSafe(GetOwner()));
	}
	bRegionMeasured = false;
	CachedOutline.Reset();
	EnsureBase();
}

URammsRobotBaseComponent* URammsSeatMechanismController::EnsureBase() const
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

bool URammsSeatMechanismController::IsBusy() const
{
	const AActor*						   Owner = GetOwner();
	const URammsCurbNegotiationController* Curb = Owner ? Owner->FindComponentByClass<URammsCurbNegotiationController>() : nullptr;
	return Curb && Curb->IsNegotiating();
}

IRammsDriveMode* URammsSeatMechanismController::ActiveDriveMode() const
{
	return Cast<IRammsDriveMode>(ActiveDriveModeComponent(GetOwner()));
}

const FRammsSeatModeLimit* URammsSeatMechanismController::ActiveLimit(FName* OutModeId) const
{
	const IRammsDriveMode* Mode = ActiveDriveMode();
	const FName			   Id = Mode ? Mode->GetDriveModeId() : NAME_None;
	if (OutModeId)
	{
		*OutModeId = Id;
	}
	return Id.IsNone() ? nullptr : ModeLimits.FindByPredicate([Id](const FRammsSeatModeLimit& Limit) { return Limit.ModeId == Id; });
}

FVector2D URammsSeatMechanismController::WithinLimit(FVector2D Target, bool& bClamped) const
{
	bClamped = false;
	if (const FRammsSeatModeLimit* Limit = ActiveLimit(); Limit && FMath::IsFinite(Target.X) && Target.X > Limit->MaxForeAftCm)
	{
		bClamped = Target.X > Limit->MaxForeAftCm + KeptBackNoteCm;
		Target.X = Limit->MaxForeAftCm;
	}
	return Target;
}

void URammsSeatMechanismController::NoteKeptBack(double AskedX)
{
	KeptBackAt = ClockNow();
	KeptBackAskedX = AskedX;
}

double URammsSeatMechanismController::ClockNow() const
{
	const URammsRobotBaseComponent* Base = EnsureBase();
	if (Base && Base->GetSimulationTime() >= 0.0)
	{
		return Base->GetSimulationTime();
	}
	const UWorld* World = GetWorld();
	return World ? World->GetTimeSeconds() : 0.0;
}

bool URammsSeatMechanismController::GetForeAftLimit(float& OutMaxForeAftCm) const
{
	const FRammsSeatModeLimit* Limit = ActiveLimit();
	OutMaxForeAftCm = Limit ? Limit->MaxForeAftCm : 0.0f;
	return Limit != nullptr;
}

float URammsSeatMechanismController::GetDriveSpeedLimit() const
{
	return SpeedLimitCmS;
}

void URammsSeatMechanismController::WithdrawSpeedLimit()
{
	if (IRammsDriveMode* Mode = Cast<IRammsDriveMode>(SlowedMode.Get()))
	{
		Mode->SetDriveSpeedScale(SpeedLimitRequester(), 1.0f, 0.0f); // withdrawn
	}
	SlowedMode = nullptr;
	SpeedLimitCmS = -1.0f;
}

void URammsSeatMechanismController::StepSpeedLimit()
{
	UActorComponent* ModeComponent = ActiveDriveModeComponent(GetOwner());
	IRammsDriveMode* Mode = Cast<IRammsDriveMode>(ModeComponent);
	if (SlowedMode.IsValid() && SlowedMode.Get() != ModeComponent)
	{
		WithdrawSpeedLimit(); // asked of a mode no longer active (it dropped it as it stood down)
	}
	FName							 ModeId;
	const FRammsSeatModeLimit* const Limit = ActiveLimit(&ModeId);
	FVector2D						 Pivot;
	double							 Pitch = 0.0;
	// Where its motors are commanded (by anyone: a stance bringing it back, a crossing, this): what the seat is put
	// at, not how far its loaded linkage gives as the robot brakes.
	if (!Mode || !Limit || Limit->TopSpeedByForwardCm.Num() == 0 || !CommandedPose(Pivot, Pitch))
	{
		ForwardOfLimitCm = 0.0f;
		WithdrawSpeedLimit();
		return;
	}
	ForwardOfLimitCm = static_cast<float>(Pivot.X - Limit->MaxForeAftCm);
	if (!(ForwardOfLimitCm > Limit->ToleranceCm))
	{
		WithdrawSpeedLimit();
		return;
	}
	const float Cap = TopSpeedAt(Limit->TopSpeedByForwardCm, ForwardOfLimitCm);
	const float Asked = Mode->GetAskedSpeedCmS();
	// Under what the operator asks, the rest of the way: a mode that cannot say what that is (its stick asks a
	// torque) is asked for the least it gives.
	const float Scale = Asked < 0.0f ? 0.0f : (Asked > Cap ? Cap / Asked : 1.0f);
	SpeedLimitCmS = Cap;
	SlowedMode = ModeComponent;
	Mode->SetDriveSpeedScale(SpeedLimitRequester(), Scale, SpeedLimitHoldSeconds); // (1: nothing to slow, withdrawn)
}

double URammsSeatMechanismController::CommandOf(FName MotorId) const
{
	const URammsRobotBaseComponent* Base = EnsureBase();
	if (!Base || MotorId.IsNone())
	{
		return 0.0;
	}
	float Commanded = 0.0f;
	return Base->GetMotorCommand(MotorId, Commanded) ? static_cast<double>(Commanded) : static_cast<double>(Base->GetMotorValue(MotorId));
}

FVector2D URammsSeatMechanismController::CommandedAngles() const
{
	return FVector2D(CommandOf(Mechanism.Linkage.ProximalMotorA), CommandOf(Mechanism.Linkage.ProximalMotorB));
}

bool URammsSeatMechanismController::CommandedPose(FVector2D& OutPivot, double& OutPitchRad) const
{
	if (!bResolved || !EnsureBase())
	{
		return false;
	}
	const rammp::curb::SeatPose Pose = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Mechanism), RammsCurb::ToLib(CommandedAngles()));
	if (!Pose.valid)
	{
		return false;
	}
	OutPivot = RammsCurb::FromLib(Pose.pivot);
	OutPitchRad = rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(Mechanism), Pose.link_angle, LinkAngle0, CommandOf(Mechanism.TiltMotor));
	return true;
}

bool URammsSeatMechanismController::WithinRange(FName MotorId, double Angle) const
{
	FRammsMotorSpec					Spec;
	const URammsRobotBaseComponent* Base = EnsureBase();
	if (Base && Base->GetMotorSpec(MotorId, Spec) && Spec.ControlRange.X < Spec.ControlRange.Y)
	{
		return Angle >= Spec.ControlRange.X && Angle <= Spec.ControlRange.Y;
	}
	return true;
}

bool URammsSeatMechanismController::Reachable(FVector2D Target, FVector2D Hint, FVector2D& OutAngles) const
{
	if (!bResolved || !FMath::IsFinite(Target.X) || !FMath::IsFinite(Target.Y))
	{
		return false;
	}
	const rammp::curb::SeatSpec Lib = RammsCurb::GeometryToLib(Mechanism);
	const auto					Solves = [&](const rammp::Vec2d& From) {
		 rammp::Vec2d Angles = RammsCurb::ToLib(OutAngles);
		 const bool	  bSolved = rammp::curb::seat_solve(Lib, RammsCurb::ToLib(Target), From, Angles);
		 OutAngles = RammsCurb::FromLib(Angles);
		 return bSolved && WithinRange(Mechanism.Linkage.ProximalMotorA, OutAngles.X) && WithinRange(Mechanism.Linkage.ProximalMotorB, OutAngles.Y);
	};
	// From the hint (the mechanism's own branch), else from the zero pose for
	// a target too far for Newton to walk to from where the seat is.
	return Solves(RammsCurb::ToLib(Hint)) || Solves(rammp::Vec2d{});
}

bool URammsSeatMechanismController::OwnsSeat() const
{
	const URammsRobotBaseComponent* Base = EnsureBase();
	float							A = 0.0f;
	float							B = 0.0f;
	return bHolding && Base && Base->GetMotorCommand(Mechanism.Linkage.ProximalMotorA, A)
		&& Base->GetMotorCommand(Mechanism.Linkage.ProximalMotorB, B) && FMath::IsNearlyEqual(A, HeldAngles.X, 1e-4)
		&& FMath::IsNearlyEqual(B, HeldAngles.Y, 1e-4);
}

bool URammsSeatMechanismController::TakeOver()
{
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!bResolved || !Base || bSuspended || IsBusy())
	{
		return false;
	}
	if (OwnsSeat())
	{
		return true;
	}
	FVector2D Pivot;
	double	  Pitch = 0.0;
	if (!CommandedPose(Pivot, Pitch))
	{
		return false;
	}
	const double	Max = FMath::DegreesToRadians(static_cast<double>(MaxTiltDeg));
	const FVector2D Angles = CommandedAngles();
	// Kept as the floats the base stores, so OwnsSeat compares like with like.
	HeldAngles = FVector2D(static_cast<float>(Angles.X), static_cast<float>(Angles.Y));
	PivotNow = PivotGoal = Pivot;
	bHoldInterrupted = false;
	TiltNowRad = TiltGoalRad = FMath::Clamp(Pitch, -Max, Max);
	bLinkFiltered = false;
	bHolding = true;
	// Commanded where it already was: a 5-bar nobody had commanded yet (its
	// angles read where they stand) is held from here on.
	Base->SetMotorCommand(Mechanism.Linkage.ProximalMotorA, static_cast<float>(HeldAngles.X));
	Base->SetMotorCommand(Mechanism.Linkage.ProximalMotorB, static_cast<float>(HeldAngles.Y));
	return true;
}

bool URammsSeatMechanismController::SetPivotTarget(FVector2D TargetXZ)
{
	if (!TakeOver())
	{
		return false;
	}
	// No further forward than the active drive mode lets the seat be.
	bool			bKept = false;
	const FVector2D Goal = WithinLimit(TargetXZ, bKept);
	if (bKept)
	{
		NoteKeptBack(TargetXZ.X);
	}
	FVector2D Angles;
	if (!Reachable(Goal, HeldAngles, Angles))
	{
		return false;
	}
	PivotGoal = Goal;
	return true;
}

bool URammsSeatMechanismController::SetTiltDeg(float Deg)
{
	if (Mechanism.TiltMotor.IsNone() || !FMath::IsFinite(Deg) || !TakeOver())
	{
		return false;
	}
	TiltGoalRad = FMath::DegreesToRadians(FMath::Clamp(static_cast<double>(Deg), -static_cast<double>(MaxTiltDeg), static_cast<double>(MaxTiltDeg)));
	return true;
}

bool URammsSeatMechanismController::ResetSeat()
{
	if (!TakeOver())
	{
		return false;
	}
	bool			bKept = false;
	const FVector2D Rest = WithinLimit(RestPivot, bKept);
	if (bKept)
	{
		NoteKeptBack(RestPivot.X);
	}
	FVector2D Angles;
	if (!Reachable(Rest, HeldAngles, Angles))
	{
		return false;
	}
	PivotGoal = Rest;
	if (!Mechanism.TiltMotor.IsNone())
	{
		TiltGoalRad = FMath::DegreesToRadians(
			FMath::Clamp(static_cast<double>(RestTiltDeg), -static_cast<double>(MaxTiltDeg), static_cast<double>(MaxTiltDeg)));
	}
	return true;
}

FVector2D URammsSeatMechanismController::GetPivot(bool& bValid) const
{
	const URammsRobotBaseComponent* Base = EnsureBase();
	bValid = false;
	if (!bResolved || !Base)
	{
		return FVector2D::ZeroVector;
	}
	const rammp::curb::SeatPose Pose = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Mechanism),
		RammsCurb::ToLib(FVector2D(Base->GetMotorValue(Mechanism.Linkage.ProximalMotorA), Base->GetMotorValue(Mechanism.Linkage.ProximalMotorB))));
	bValid = Pose.valid;
	return RammsCurb::FromLib(Pose.pivot);
}

float URammsSeatMechanismController::GetTiltDeg(bool& bValid) const
{
	const URammsRobotBaseComponent* Base = EnsureBase();
	bValid = false;
	if (!bResolved || !Base)
	{
		return 0.0f;
	}
	const rammp::curb::SeatPose Pose = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Mechanism),
		RammsCurb::ToLib(FVector2D(Base->GetMotorValue(Mechanism.Linkage.ProximalMotorA), Base->GetMotorValue(Mechanism.Linkage.ProximalMotorB))));
	bValid = Pose.valid;
	const double Tilt = Mechanism.TiltMotor.IsNone() ? 0.0 : static_cast<double>(Base->GetMotorValue(Mechanism.TiltMotor));
	return static_cast<float>(FMath::RadiansToDegrees(rammp::curb::seat_platform_pitch(RammsCurb::GeometryToLib(Mechanism), Pose.link_angle, LinkAngle0, Tilt)));
}

void URammsSeatMechanismController::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	if (bSuspended || DeltaTime <= 0.0f)
	{
		if (bSuspended)
		{
			WithdrawSpeedLimit();
		}
		return;
	}
	// Whoever has put the seat where it is -- a stance bringing it back, a crossing that ended part way, this -- the
	// active mode drives no faster than its limit allows while it stands forward of it.
	StepSpeedLimit();
	if (const URammsRobotBaseComponent* StopBase = EnsureBase(); StopBase && StopBase->IsStopActive())
	{
		// The robot is stopped: the seat stays where it is held; nothing of a stick is saved up.
		Jog = FVector2D::ZeroVector;
		bHolding = false;
		return;
	}
	if (IsBusy())
	{
		// A crossing has the seat: the stick's deflection is dropped, not
		// saved up for when it hands the seat back, and the hold ends --
		// kept to go on with should the seat be handed back where it held it.
		Jog = FVector2D::ZeroVector;
		bHoldInterrupted = bHoldInterrupted || bHolding;
		bHolding = false;
		return;
	}
	if (bHoldInterrupted && !bHolding)
	{
		// The crossing over, its hand-back has put the rider's own seat back (FRammsCurbSeat::bRestoreRiderSeat) and
		// with it the seat's 5-bar where this held it: the hold goes on, its goals as they were -- the tilt kept against
		// the loaded link's sag again. Not after any other end of a crossing (a stance's seat, a crossing that never
		// restored the rider's, one still braking to rest after a fault): the next command here takes the seat, as
		// before.
		const URammsRobotBaseComponent*		   Base = EnsureBase();
		const AActor*						   Owner = GetOwner();
		const URammsDriveModeSelector*		   Selector = Owner ? Owner->FindComponentByClass<URammsDriveModeSelector>() : nullptr;
		const URammsCurbNegotiationController* Curb = Owner ? Owner->FindComponentByClass<URammsCurbNegotiationController>() : nullptr;
		float								   A = 0.0f, B = 0.0f;
		// (Not while a stance change still moves it: only where the hand-back has left it.)
		if (Base && Curb && Curb->HasRestoredRiderSeat() && !(Selector && Selector->IsSwitchingMode())
			&& Base->GetMotorCommand(Mechanism.Linkage.ProximalMotorA, A) && Base->GetMotorCommand(Mechanism.Linkage.ProximalMotorB, B)
			&& FMath::IsNearlyEqual(A, HeldAngles.X, 1e-4) && FMath::IsNearlyEqual(B, HeldAngles.Y, 1e-4))
		{
			bHolding = true;
			bHoldInterrupted = false;
			bLinkFiltered = false;
		}
	}
	StepHold(DeltaTime);
}

void URammsSeatMechanismController::StepHold(float DeltaTime)
{
	if (!Jog.IsNearlyZero() && TakeOver())
	{
		// The stick moves the goal; against the edge of the reach -- or the
		// active drive mode's forward limit -- it slides along it on whichever
		// axis still moves.
		const FVector2D Step = Jog * (JogRateCmPerSecond * DeltaTime);
		FVector2D		Angles;
		bool			bKeptForward = false;
		for (const FVector2D& Try : { Step, FVector2D(Step.X, 0.0), FVector2D(0.0, Step.Y) })
		{
			if (Try.IsNearlyZero())
			{
				continue;
			}
			bool			bKept = false;
			const FVector2D To = WithinLimit(PivotGoal + Try, bKept);
			bKeptForward |= bKept && Try.X > 0.0;
			if (!(To - PivotGoal).IsNearlyZero(1e-6) && Reachable(To, HeldAngles, Angles))
			{
				PivotGoal = To;
				break;
			}
		}
		if (bKeptForward)
		{
			NoteKeptBack(PivotGoal.X + Step.X);
		}
	}
	URammsRobotBaseComponent* Base = EnsureBase();
	if (!bHolding || !Base)
	{
		return;
	}
	if (!OwnsSeat())
	{
		// Someone else has commanded the 5-bar (a drive-mode stance, a curb
		// crossing): theirs now, until the next command here.
		bHolding = false;
		return;
	}
	{
		// A goal set before a drive mode with a forward limit came in: taken
		// back to it (at its height, else the rest pivot's), not walked on to.
		bool	  bKept = false;
		FVector2D Kept = WithinLimit(PivotGoal, bKept);
		if (bKept)
		{
			FVector2D Angles;
			bool	  bRestKept = false;
			if (!Reachable(Kept, HeldAngles, Angles))
			{
				Kept = WithinLimit(RestPivot, bRestKept);
			}
			if (Reachable(Kept, HeldAngles, Angles))
			{
				NoteKeptBack(PivotGoal.X);
				PivotGoal = Kept;
			}
		}
	}

	// The pivot walked toward its goal, all three motors solved at each step.
	const FVector2D Delta = PivotGoal - PivotNow;
	if (!Delta.IsNearlyZero(1e-6))
	{
		const double	MaxStep = static_cast<double>(PivotSpeedCmPerSecond) * DeltaTime;
		const FVector2D Next = Delta.Size() <= MaxStep ? PivotGoal : PivotNow + Delta.GetSafeNormal() * MaxStep;
		FVector2D		Angles;
		if (Reachable(Next, HeldAngles, Angles))
		{
			HeldAngles = FVector2D(static_cast<float>(Angles.X), static_cast<float>(Angles.Y));
			PivotNow = Next;
			Base->SetMotorCommand(Mechanism.Linkage.ProximalMotorA, static_cast<float>(HeldAngles.X));
			Base->SetMotorCommand(Mechanism.Linkage.ProximalMotorB, static_cast<float>(HeldAngles.Y));
		}
		else
		{
			// The straight way leaves the reach: it stops where it got to.
			PivotGoal = PivotNow;
		}
	}

	if (Mechanism.TiltMotor.IsNone())
	{
		return;
	}
	const double TiltStep = FMath::DegreesToRadians(static_cast<double>(TiltSpeedDegPerSecond)) * DeltaTime;
	TiltNowRad += FMath::Clamp(TiltGoalRad - TiltNowRad, -TiltStep, TiltStep);
	// The tilt from the link where it stands, not where it was sent: the
	// loaded 5-bar sits short of its command, by enough near the top of its
	// travel to pitch the platform several degrees.
	const rammp::curb::SeatPose Measured = rammp::curb::seat_forward(RammsCurb::GeometryToLib(Mechanism),
		RammsCurb::ToLib(FVector2D(Base->GetMotorValue(Mechanism.Linkage.ProximalMotorA), Base->GetMotorValue(Mechanism.Linkage.ProximalMotorB))));
	const double				Link = Measured.valid ? Measured.link_angle : rammp::curb::seat_forward(RammsCurb::GeometryToLib(Mechanism), RammsCurb::ToLib(HeldAngles)).link_angle;
	if (!bLinkFiltered)
	{
		FilteredLinkAngle = Link;
		bLinkFiltered = true;
	}
	else
	{
		const double Alpha = LinkFilterSeconds > 0.0f ? FMath::Clamp(DeltaTime / static_cast<double>(LinkFilterSeconds), 0.0, 1.0) : 1.0;
		FilteredLinkAngle += FMath::FindDeltaAngleRadians(FilteredLinkAngle, Link) * Alpha;
	}
	Base->SetMotorCommand(Mechanism.TiltMotor, static_cast<float>(rammp::curb::seat_tilt_for(RammsCurb::GeometryToLib(Mechanism), FilteredLinkAngle, LinkAngle0, TiltNowRad)));
}

bool URammsSeatMechanismController::MeasureRegion() const
{
	if (bRegionMeasured)
	{
		return CachedOutline.Num() >= 3;
	}
	const URammsRobotBaseComponent* Base = EnsureBase();
	if (!bResolved || !Base)
	{
		return false;
	}
	bRegionMeasured = true;
	CachedOutline.Reset();
	CachedRows.Reset();
	// The image of the motors' ranges, sampled: every pose the 5-bar closes in
	// with its knees inside their ranges (seat_solve from the pose itself checks
	// them), binned by the pivot's height. Sampling the motors rather than
	// scanning targets needs no seed and finds every part of the region.
	auto RangeOf = [Base](FName Motor) {
		FRammsMotorSpec Spec;
		return Base->GetMotorSpec(Motor, Spec) && Spec.ControlRange.X < Spec.ControlRange.Y ? Spec.ControlRange : FVector2D(-PI, PI);
	};
	const FVector2D		   RangeA = RangeOf(Mechanism.Linkage.ProximalMotorA);
	const FVector2D		   RangeB = RangeOf(Mechanism.Linkage.ProximalMotorB);
	const int32			   N = FMath::Max(RegionSamples, 8);
	const rammp::curb::SeatSpec Lib = RammsCurb::GeometryToLib(Mechanism);
	TMap<int32, FVector2D> Rows; // height (cm, rounded) -> fore/aft min, max
	for (int32 i = 0; i <= N; ++i)
	{
		for (int32 j = 0; j <= N; ++j)
		{
			const FVector2D			   Angles(FMath::Lerp(RangeA.X, RangeA.Y, static_cast<double>(i) / N), FMath::Lerp(RangeB.X, RangeB.Y, static_cast<double>(j) / N));
			const rammp::curb::SeatPose Pose = rammp::curb::seat_forward(Lib, RammsCurb::ToLib(Angles));
			rammp::Vec2d				Check;
			if (!Pose.valid || !rammp::curb::seat_solve(Lib, Pose.pivot, RammsCurb::ToLib(Angles), Check))
			{
				continue;
			}
			const int32 Key = FMath::RoundToInt32(Pose.pivot.y());
			if (FVector2D* Row = Rows.Find(Key))
			{
				Row->X = FMath::Min(Row->X, Pose.pivot.x());
				Row->Y = FMath::Max(Row->Y, Pose.pivot.x());
			}
			else
			{
				Rows.Add(Key, FVector2D(Pose.pivot.x(), Pose.pivot.x()));
			}
		}
	}
	if (Rows.Num() < 2)
	{
		return false;
	}
	TArray<int32> Heights;
	Rows.GetKeys(Heights);
	Heights.Sort();
	// Up the aft edge, down the forward one.
	for (const int32 Z : Heights)
	{
		CachedOutline.Add(FVector2D(Rows[Z].X, Z));
		CachedRows.Add(FVector(Z, Rows[Z].X, Rows[Z].Y));
	}
	for (int32 k = Heights.Num() - 1; k >= 0; --k)
	{
		CachedOutline.Add(FVector2D(Rows[Heights[k]].Y, Heights[k]));
	}
	ExtentZ = FVector2D(Heights[0], Heights.Last());
	ExtentX = FVector2D(TNumericLimits<double>::Max(), TNumericLimits<double>::Lowest());
	for (const TPair<int32, FVector2D>& Row : Rows)
	{
		ExtentX.X = FMath::Min(ExtentX.X, Row.Value.X);
		ExtentX.Y = FMath::Max(ExtentX.Y, Row.Value.Y);
	}
	return true;
}

TArray<FVector2D> URammsSeatMechanismController::GetReachableOutline(bool& bValid) const
{
	bValid = MeasureRegion();
	return bValid ? CachedOutline : TArray<FVector2D>();
}

TArray<FVector2D> URammsSeatMechanismController::OutlineWithin(double X) const
{
	// The rows that reach X or aft of it, their forward edge cut at X; the whole region where too little is left to
	// draw.
	TArray<FVector, TInlineAllocator<128>> Kept;
	for (const FVector& Row : CachedRows)
	{
		if (Row.Y <= X)
		{
			Kept.Add(Row);
		}
	}
	if (Kept.Num() < 2)
	{
		return CachedOutline;
	}
	TArray<FVector2D> Out;
	for (const FVector& Row : Kept)
	{
		Out.Add(FVector2D(Row.Y, Row.X));
	}
	for (int32 k = Kept.Num() - 1; k >= 0; --k)
	{
		Out.Add(FVector2D(FMath::Min(Kept[k].Z, X), Kept[k].X));
	}
	return Out;
}

FString URammsSeatMechanismController::GetStatusLine() const
{
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	return StatusLine(Severity);
}

FString URammsSeatMechanismController::StatusLine(ERammsControlTextSeverity& OutSeverity) const
{
	OutSeverity = ERammsControlTextSeverity::Info;
	if (!bResolved)
	{
		return TEXT("Seat: no mechanism to move.");
	}
	if (IsBusy())
	{
		return TEXT("Seat: the curb crossing has it.");
	}
	FName							 ModeId;
	const FRammsSeatModeLimit* const Limit = ActiveLimit(&ModeId);
	if (!Limit)
	{
		return ModeId.IsNone() ? FString(TEXT("Seat: its whole reach.")) : FString::Printf(TEXT("Seat: its whole reach in the %s mode."), *ModeId.ToString());
	}
	if (SpeedLimitCmS >= 0.0f)
	{
		OutSeverity = ERammsControlTextSeverity::Attention;
		return FString::Printf(TEXT("Seat %.0f cm forward of where the %s mode keeps it: driving held under %.0f cm/s until it is back."),
			ForwardOfLimitCm, *ModeId.ToString(), SpeedLimitCmS);
	}
	const double Now = ClockNow();
	if (KeptBackAt >= 0.0 && Now >= KeptBackAt && Now - KeptBackAt < KeptBackNoteSeconds)
	{
		OutSeverity = ERammsControlTextSeverity::Attention;
		return FString::Printf(TEXT("Seat kept back: the %s mode puts it no further forward than %.1f cm (asked for %.1f); a rider forward can tip "
									"the robot over when it stops hard."),
			*ModeId.ToString(), Limit->MaxForeAftCm, KeptBackAskedX);
	}
	return FString::Printf(TEXT("Seat: up, down and tilt free; no further forward than %.1f cm in the %s mode."), Limit->MaxForeAftCm, *ModeId.ToString());
}

void URammsSeatMechanismController::DescribeControls(FRammsControlSurface& OutSurface) const
{
	if (bSuspended || !bResolved || !EnsureBase() || !MeasureRegion())
	{
		return;
	}
	bool			bPivot = false;
	const FVector2D Now = GetPivot(bPivot);

	// The pivot: a pad over the region it reaches.
	FRammsControlAxis Height;
	Height.Id = HeightControlId();
	Height.Group = Group();
	Height.DisplayName = NSLOCTEXT("RammsSeat", "Height", "Seat height");
	Height.Kind = ERammsControlKind::Position;
	Height.Units = ERammsControlUnits::Centimeters;
	Height.Range = ExtentZ;
	Height.DefaultValue = bPivot ? FMath::Clamp(static_cast<float>(Now.Y), static_cast<float>(ExtentZ.X), static_cast<float>(ExtentZ.Y)) : static_cast<float>(ExtentZ.X);
	Height.Order = 0;
	Height.PairedAxis = ForeAftControlId();
	// (In a drive mode with a forward limit, the pad's region is what it lets the seat reach.)
	float Limit = 0.0f;
	Height.RegionOutline = GetForeAftLimit(Limit) ? OutlineWithin(Limit) : CachedOutline;
	OutSurface.Add(Height);

	FRammsControlAxis ForeAft = Height;
	ForeAft.Id = ForeAftControlId();
	ForeAft.DisplayName = NSLOCTEXT("RammsSeat", "ForeAft", "Seat fore/aft");
	ForeAft.Range = ExtentX;
	ForeAft.DefaultValue = bPivot ? FMath::Clamp(static_cast<float>(Now.X), static_cast<float>(ExtentX.X), static_cast<float>(ExtentX.Y)) : static_cast<float>(ExtentX.X);
	ForeAft.Order = 1;
	ForeAft.PairedAxis = HeightControlId();
	ForeAft.RegionOutline.Reset();
	OutSurface.Add(ForeAft);

	// A rate stick for the same two, which never has to claim a range.
	FRammsControlAxis Up;
	Up.Id = JogUpControlId();
	Up.Group = Group();
	Up.DisplayName = NSLOCTEXT("RammsSeat", "JogUp", "Seat jog up");
	Up.Kind = ERammsControlKind::Continuous;
	Up.Units = ERammsControlUnits::Normalized;
	Up.Range = FVector2D(-1.0, 1.0);
	Up.bReadback = false;
	Up.Order = 2;
	Up.PairedAxis = JogForeAftControlId();
	OutSurface.Add(Up);

	FRammsControlAxis Fwd = Up;
	Fwd.Id = JogForeAftControlId();
	Fwd.DisplayName = NSLOCTEXT("RammsSeat", "JogForeAft", "Seat jog fore/aft");
	Fwd.Order = 3;
	Fwd.PairedAxis = JogUpControlId();
	OutSurface.Add(Fwd);

	// Back to rest -- only when the mechanism reaches it, since a button that
	// always refuses is worse than none.
	FVector2D Check;
	bool	  bRestKept = false;
	if (Reachable(WithinLimit(RestPivot, bRestKept), CommandedAngles(), Check))
	{
		FRammsControlAxis Reset;
		Reset.Id = ResetControlId();
		Reset.Group = Group();
		Reset.DisplayName = NSLOCTEXT("RammsSeat", "Reset", "Seat reset");
		Reset.Kind = ERammsControlKind::Action;
		Reset.bReadback = false;
		Reset.Order = 4;
		OutSurface.Add(Reset);
	}

	// The tilt, on its own: the pivot's controls above keep it.
	if (!Mechanism.TiltMotor.IsNone())
	{
		bool			  bTilt = false;
		const float		  TiltNow = GetTiltDeg(bTilt);
		FRammsControlAxis Tilt;
		Tilt.Id = TiltControlId();
		Tilt.Group = Group();
		Tilt.DisplayName = NSLOCTEXT("RammsSeat", "Tilt", "Seat tilt");
		Tilt.Kind = ERammsControlKind::Position;
		Tilt.Units = ERammsControlUnits::Degrees;
		Tilt.Range = FVector2D(-MaxTiltDeg, MaxTiltDeg);
		Tilt.DefaultValue = bTilt ? FMath::Clamp(TiltNow, -MaxTiltDeg, MaxTiltDeg) : 0.0f;
		Tilt.Order = 5;
		OutSurface.Add(Tilt);
	}

	// What limits the seat now, and why a move was kept back.
	FRammsControlAxis Status;
	Status.Id = StatusControlId();
	Status.Group = Group();
	Status.DisplayName = NSLOCTEXT("RammsSeat", "Status", "Seat status");
	Status.Kind = ERammsControlKind::Text;
	Status.Units = ERammsControlUnits::None;
	Status.bReadOnly = true;
	Status.Order = 6;
	Status.Range = FVector2D(0.0, static_cast<double>(ERammsControlTextSeverity::Fault));
	OutSurface.Add(Status);
}

bool URammsSeatMechanismController::ApplyControl(FName Id, float Value)
{
	if (bSuspended)
	{
		return false;
	}
	if (Id == HeightControlId() || Id == ForeAftControlId())
	{
		// On the goal, so a pad's two axes written one after the other compose.
		if (!TakeOver())
		{
			return false;
		}
		FVector2D Goal = PivotGoal;
		(Id == HeightControlId() ? Goal.Y : Goal.X) = Value;
		return SetPivotTarget(Goal);
	}
	if (Id == TiltControlId())
	{
		return SetTiltDeg(Value);
	}
	if (Id == JogUpControlId() || Id == JogForeAftControlId())
	{
		const bool	bUp = Id == JogUpControlId();
		const float Clamped = FMath::Clamp(Value, -1.0f, 1.0f);
		bool&		bSuppressed = bUp ? bSuppressJogY : bSuppressJogX;
		// Held through a reset: swallowed until it comes back to neutral
		// (URamms5BarLinkageController's reasons).
		if (bSuppressed)
		{
			if (FMath::Abs(Clamped) > JogNeutralThreshold)
			{
				return true;
			}
			bSuppressed = false;
		}
		(bUp ? Jog.Y : Jog.X) = Clamped;
		return true;
	}
	return false;
}

bool URammsSeatMechanismController::TriggerControl(FName Id)
{
	if (bSuspended || Id != ResetControlId())
	{
		return false;
	}
	Jog = FVector2D::ZeroVector;
	bSuppressJogX = true;
	bSuppressJogY = true;
	return ResetSeat();
}

bool URammsSeatMechanismController::ReleaseControl(FName Id)
{
	// Letting go of the stick stops the seat where it got to; letting go of a
	// position holds it where it was put -- a seat under its rider is never
	// let go of.
	if (Id == JogUpControlId())
	{
		Jog.Y = 0.0f;
		bSuppressJogY = false;
		return true;
	}
	if (Id == JogForeAftControlId())
	{
		Jog.X = 0.0f;
		bSuppressJogX = false;
		return true;
	}
	return Id == HeightControlId() || Id == ForeAftControlId() || Id == TiltControlId();
}

bool URammsSeatMechanismController::ReadControl(FName Id, float& OutValue) const
{
	bool bValid = false;
	if (Id == HeightControlId() || Id == ForeAftControlId())
	{
		const FVector2D Pivot = GetPivot(bValid);
		OutValue = static_cast<float>(Id == HeightControlId() ? Pivot.Y : Pivot.X);
		return bValid;
	}
	if (Id == TiltControlId())
	{
		OutValue = GetTiltDeg(bValid);
		return bValid;
	}
	if (Id == StatusControlId())
	{
		// A Text control's value: how much its words need the reader.
		ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
		StatusLine(Severity);
		OutValue = static_cast<float>(Severity);
		return true;
	}
	return false;
}

bool URammsSeatMechanismController::ReadControlText(FName Id, FText& OutText) const
{
	if (Id != StatusControlId())
	{
		return false;
	}
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	OutText = FText::FromString(StatusLine(Severity));
	return true;
}

bool URammsSeatMechanismController::ReadTarget(FName Id, float& OutTarget) const
{
	// Holding: where it is going. Otherwise where it was last sent, by anyone.
	FVector2D Pivot = PivotGoal;
	double	  Pitch = TiltGoalRad;
	if (!OwnsSeat() && !CommandedPose(Pivot, Pitch))
	{
		return false;
	}
	if (Id == HeightControlId() || Id == ForeAftControlId())
	{
		OutTarget = static_cast<float>(Id == HeightControlId() ? Pivot.Y : Pivot.X);
		return true;
	}
	if (Id == TiltControlId())
	{
		OutTarget = static_cast<float>(FMath::RadiansToDegrees(Pitch));
		return true;
	}
	return false;
}

void URammsSeatMechanismController::GetClaimedMotorIds(TArray<FName>& OutIds) const
{
	if (bSuspended || !bResolved)
	{
		return;
	}
	OutIds.Add(Mechanism.Linkage.ProximalMotorA);
	OutIds.Add(Mechanism.Linkage.ProximalMotorB);
	if (!Mechanism.TiltMotor.IsNone())
	{
		OutIds.Add(Mechanism.TiltMotor);
	}
}

void URammsSeatMechanismController::SetContributionSuspended(bool bInSuspended)
{
	// Standing down stops the stick and offers nothing, but lets go of no
	// motor: the seat carries its rider, and the motors keep their last
	// commands until whoever now drives them by hand moves them.
	bSuspended = bInSuspended;
	if (bSuspended)
	{
		Jog = FVector2D::ZeroVector;
		bHolding = false;
		bHoldInterrupted = false;
	}
}

// --- IRammsStopParticipant ----------------------------------------------------

void URammsSeatMechanismController::OnRobotStopped(ERammsStopCause /*Cause*/)
{
	// It holds nothing: the seat stays where the stop holds it, and its next command takes over from the
	// motors' commands as they then are (TakeOver).
	Jog = FVector2D::ZeroVector;
	bHolding = false;
	bHoldInterrupted = false;
}

void URammsSeatMechanismController::OnRobotPowerRestored()
{
	Jog = FVector2D::ZeroVector;
	bHolding = false;
	bHoldInterrupted = false;
}

void URammsSeatMechanismController::OnRobotStopCleared()
{
	Jog = FVector2D::ZeroVector;
	bHolding = false;
	bHoldInterrupted = false;
}
