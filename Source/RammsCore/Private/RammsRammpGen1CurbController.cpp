// Copyright Epic Games, Inc. All Rights Reserved.

#include "RammsRammpGen1CurbController.h"

#include "Curb/RammsCurbAssist.h"
#include "Curb/RammsCurbScope.h"
#include "Curb/RammsCurbLibrary.h"
#include "Curb/RammsRammpGen1Curb.h"
#include "Curb/RammsRammpGen1CurbMeter.h"
#include "Curb/RammsRammpGen1CurbView.h"
#include "Curb/RammsSurfaceTraces.h"
#include "Debug/DebugDrawService.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "Misc/ScopeExit.h"
#include "RammsControlIds.h"
#include "RammsControlInputResolve.h"
#include "RammsDifferentialDriveController.h"
#include "RammsDriveHandOver.h"
#include "RammsDriveModeSelector.h"
#include "RammsLevelAssistComponent.h"
#include "RammsMotorSpec.h"
#include "RammsRobotBaseComponent.h"
#include "RammsRobotControlSurfaceComponent.h"

DEFINE_LOG_CATEGORY_STATIC(LogRammsRammpGen1Curb, Log, All);

namespace
{
	/** The rolling crossing's stops short of the edge (cm): the front omni wheels' foremost point until the chassis is
	 *  at its crossing height, either way (the first: curb assist measures the room it starts a crossing on the move
	 *  with to it); climbing, until they are clear of the curb's top; descending, the drive wheels' hubs (they bear on
	 *  the upper level under them) until the front omni wheels are down on the road. A crossing taken over on the move
	 *  brakes to each at what the robot stops at. */
	constexpr float RammpGen1CurbHeightStopCm = 5.0f;
	constexpr float RammpGen1CurbFrontClearStopCm = 2.0f;
	constexpr float RammpGen1CurbDriveDownStopCm = 2.0f;
	/** Climbing, the front omni wheels are set down on the curb once their hubs are far enough past its face for the
	 *  tyres to pass its corner this far above it (cm; RammsRammpGen1Curb::LandHubPastCm: 3.8 cm for their 7.66 cm
	 *  radius). They waited to be wholly past it, 2 cm clear (hubs 9.7 cm past): the drive wheels are held 1 cm short of
	 *  the face until the front omni wheels are down, and at a 4 in curb's crossing height that left 2.4 cm of the
	 *  wheels' spacing to spare, which an approach under 3 deg off square used up (the lagging front wheel and the
	 *  leading drive wheel are half their tracks apart across the path): the crossing held there with nothing moving,
	 *  and faulted. Now 8.3 cm square: enough to about 9.5 deg off square there, 8 at a 2 in curb (MaxApproachDeg is
	 *  7). */
	constexpr float RammpGen1CurbFrontLandCornerCm = 1.0f;
	// The face is taken to be at the edge point, where the ground is half way up the rise: a vertical face's corner. A
	// battered (sloping) face's corner lies half its run further on, which comes off this clearance (a 1.3 cm batter
	// leaves about 0.4 cm).
	/** Rolled through, a stop is never passed faster than the robot could still brake to rest this far short of the face
	 *  or edge its own stop is short of (cm), should what it waits for not come. */
	constexpr float RammpGen1CurbRollKeepOffCm = 0.5f;
	/** The centre of mass is at least this far behind the drive axle for a crossing to begin (cm). */
	constexpr float RammpGen1CurbStartComBehindCm = 6.0f;
	/** ...and the translators at most this far forward (cm): the drive wheels nearer the front omni wheels, those are not
	 *  far enough over the edge to be set down when the drive wheels come to it. */
	constexpr float RammpGen1CurbStartForwardCm = 10.0f;
	/** The most (deg) the ground may fall across its path: more, and it slides sideways on its omni wheels while its
	 *  drive wheels are up. */
	constexpr float RammpGen1CurbMostAcrossDeg = 2.0f;
	/** The least room (cm) for the drive wheels to rise between a curb's edge and the front omni wheels past it, square
	 *  to the edge, less a centimetre each way, as the robot stands before it: with less, one or the other touches. Up to a
	 *  5 cm curb; less by so much for each cm it is higher, and never less than the last. */
	constexpr float RammpGen1CurbStandingRoomCm = 3.8f;
	constexpr float RammpGen1CurbRoomPerStep = 0.26f;
	constexpr float RammpGen1CurbLeastRoomCm = 1.2f;
	/** The steepest road (deg) the chassis is trimmed to lie along: steeper is a reading that is wrong. */
	constexpr float RammpGen1CurbMostGradeDeg = 6.0f;
	/** How much nearer the edge the frame comes half way over ground that falls away past it, by the robot's length and the
	 *  bend: a quarter by its wheels alone, and more as it leans. */
	constexpr float RammpGen1CurbCrestShare = 0.35f;
	constexpr float RammpGen1CurbCrestShareSteppedUp = 0.6f; // its front wheels half a robot's length further on
	/** How much further down its front wheels have to go for it, descending: set down as it rolls off the edge, or (the
	 *  stepped style) before it, and then half a robot's length downhill. */
	constexpr float RammpGen1CurbLostBlended = 0.1f;
	constexpr float RammpGen1CurbLostStepped = 0.28f;
	/** How far (cm) off the ground one of a pair may be left with the other down. */
	constexpr float RammpGen1CurbOneWheelCm = 2.0f;
	/** Going down, the front omni wheels are let down no faster than it rolls on: this far (cm) for each cm past the edge,
	 *  from so many past it. Their arm trails them, and straight down (let go on the way, or stopped) it came down on the
	 *  edge. */
	constexpr float RammpGen1CurbFrontDownPerCm = 0.9f;
	constexpr float RammpGen1CurbFrontDownFromCm = 1.5f;
	/** How far (cm) off the ground the levelling draws rear wheels that carry nothing. */
	constexpr float RammpGen1CurbRearHangsCm = 0.3f;
	/** With front omni wheels that are not powered: the steepest road (deg) along its path, with its drive wheels up
	 *  nothing holding it there, and the most (deg) off square, nothing turning it back. */
	constexpr float RammpGen1CurbFreeGradeDeg = 0.4f;
	constexpr float RammpGen1CurbFreeApproachDeg = 3.0f;
	/** The furthest (cm) past a crossing's own lift the drive wheels go on up when the lifts that carry it have sagged. */
	constexpr float RammpGen1CurbMostFurtherUpCm = 6.0f;
	/** As wide as its tyres are taken to be for what is in their way (cm): the drive wheels', the widest. */
	constexpr float RammpGen1CurbTyreCm = 7.5f;
	/** A curb it crosses, met as far off square as it may be, is this much further off on its middle line than on one side (cm). */
	constexpr float RammpGen1CurbSideFirstCm = 10.0f;
	/** The step's edge bows at most this much between the drive wheels' lines (cm). */
	constexpr float RammpGen1CurbEdgeBowCm = 2.0f;
	/** Let go of the stick at up to this speed (cm/s) the wheels are braked at once; faster, the robot is slowed first. */
	constexpr float RammpGen1CurbBrakeAtOnceCmS = 20.0f;
	/** ...and is rolled through only where that is no slower than this share of the crawl speed: a stop it would have to
	 *  creep to slower still to get there in time, it brakes to rest at and waits. */
	constexpr float RammpGen1CurbRollFloorShare = 0.25f;

	TAutoConsoleVariable<int32> CVarRammpGen1CurbRollThrough(TEXT("Ramms.Curb.Gen1RollThrough"), 1,
		TEXT("Development: 1 (the default) a RAMMP Gen1 rolling crossing begun on the move rolls on through a stop short of the "
			 "edge whose wait its lifts will have ended by the time it gets there (FRammsRammpGen1CurbConfig::"
			 "RollThroughMarginSeconds), and eases its slowdown into the speed it settles at (TakeOverEaseSeconds); a stepped crossing "
			 "begun on the move is slowed to rest at what the robot stops at as it levels. 0: it brakes to rest at every stop and slows "
			 "at its firm rate right down, and a stepped one brakes at once, as before. Kept for comparison."),
		ECVF_Default);

	FName RammpGen1CurbNegotiateId()
	{
		return FName("curb.negotiate");
	}
	FName RammpGen1CurbAbortId()
	{
		return FName("curb.abort");
	}
	FName RammpGen1CurbPhaseId()
	{
		return FName("curb.phase");
	}
	FName RammpGen1CurbStyleId()
	{
		return FName("curb.style");
	}

	/** (Of the config's own numbers: it is looked up several times a tick.) */
	RammsRammpGen1Curb::FSupportTableView RammpGen1CurbTable(const FRammsRammpGen1SupportTable& T)
	{
		return { T.AngleRad, T.HeightCm };
	}

	/** The phase's label. Its UMETA DisplayName is editor-only metadata: a packaged build would show the raw name
	 *  ("FrontUp") in the status, the phase log and the curb.phase labels. */
	const TCHAR* RammpGen1CurbPhaseLabel(ERammsRammpGen1CurbPhase P)
	{
		using EPhase = ERammsRammpGen1CurbPhase;
		switch (P)
		{
			case EPhase::Idle:
				return TEXT("Idle");
			case EPhase::Level:
				return TEXT("Chassis to crossing height");
			case EPhase::Approach:
				return TEXT("Approach");
			case EPhase::FrontUp:
				return TEXT("Front omni wheels up");
			case EPhase::ToEdge:
				return TEXT("Drive to the edge");
			case EPhase::FrontDown:
				return TEXT("Front omni wheels down");
			case EPhase::DriveUp:
				return TEXT("Drive wheels up");
			case EPhase::DriveOver:
				return TEXT("Drive wheels over the edge");
			case EPhase::DriveDown:
				return TEXT("Drive wheels down");
			case EPhase::PullAft:
				return TEXT("Drive wheels aft");
			case EPhase::RearUp:
				return TEXT("Rear omni wheels up");
			case EPhase::RearOver:
				return TEXT("Rear omni wheels over the edge");
			case EPhase::Lower:
				return TEXT("Chassis down");
			case EPhase::RearDown:
				return TEXT("Rear omni wheels down");
			case EPhase::ClearEdge:
				return TEXT("Clear the edge");
			case EPhase::Recentre:
				return TEXT("Translators back");
			case EPhase::Restore:
				return TEXT("Back to the starting pose");
			case EPhase::Done:
				return TEXT("Done");
			case EPhase::Aborted:
				return TEXT("Aborted");
		}
		return TEXT("?");
	}

	FString RammpGen1CurbPhaseName(ERammsRammpGen1CurbPhase P)
	{
		return RammpGen1CurbPhaseLabel(P);
	}

	/** The level assist on Component's robot, where it has one: a crossing takes the lifts from it before it reads a
	 *  command (URammsLevelAssistComponent::YieldTo) and hands them back before the robot goes to another mode. */
	URammsLevelAssistComponent* RammpGen1LevelAssistOf(const UActorComponent& Component)
	{
		const AActor* Owner = Component.GetOwner();
		return Owner ? Owner->FindComponentByClass<URammsLevelAssistComponent>() : nullptr;
	}
} // namespace

URammsRammpGen1CurbController::URammsRammpGen1CurbController()
	: DebugState(MakePimpl<RammsRammpGen1Curb::FViewState>())
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

void URammsRammpGen1CurbController::BeginPlay()
{
	Super::BeginPlay();
	SetTickGroup(TG_PrePhysics);
	AuthoredAssist = Assist;
	AuthoredStyle = Style;
	Base = GetOwner() ? GetOwner()->FindComponentByClass<URammsRobotBaseComponent>() : nullptr;
	if (Base)
	{
		Base->AddTickPrerequisiteComponent(this); // it sees this frame's commands
	}
	const FName Motors[NumLifts] = { Config.ElevatorLeft, Config.ElevatorRight, Config.TranslatorLeft, Config.TranslatorRight, Config.FrontArm,
		Config.RearLift };
	const float Rates[NumLifts] = { FMath::DegreesToRadians(Config.ElevatorSpeedDegS), FMath::DegreesToRadians(Config.ElevatorSpeedDegS),
		Config.TranslatorSpeedCmS, Config.TranslatorSpeedCmS, FMath::DegreesToRadians(Config.FrontArmSpeedDegS),
		FMath::DegreesToRadians(Config.RearLiftSpeedDegS) };
	for (int32 i = 0; i < NumLifts; ++i)
	{
		Lifts[i].Motor = Motors[i];
		Lifts[i].MaxRate = Rates[i];
	}
	bPowered = Base && !Config.FrontOmniLeft.IsNone() && Base->HasMotor(Config.FrontOmniLeft) && Base->HasMotor(Config.FrontOmniRight);
	// The debug view's labels, colour key and graphs, over the game viewport; drawn only while DebugView asks for them
	// (and the key and graphs only while no HUD hosts them as a panel).
	DebugDrawHandle = UDebugDrawService::Register(TEXT("Game"),
		FDebugDrawDelegate::CreateUObject(this, &URammsRammpGen1CurbController::DrawDebugOverlay));
}

void URammsRammpGen1CurbController::EndPlay(const EEndPlayReason::Type Reason)
{
	if (DebugDrawHandle.IsValid())
	{
		UDebugDrawService::Unregister(DebugDrawHandle);
		DebugDrawHandle.Reset();
	}
	if (DebugState)
	{
		RammsCurb::UpdateLabelOverlay(*DebugState, *this, false);
	}
	if (bModeActive)
	{
		ReleaseWheels();
	}
	Super::EndPlay(Reason);
}

// --- controls ------------------------------------------------------------------------------------

void URammsRammpGen1CurbController::DescribeControls(FRammsControlSurface& OutSurface) const
{
	const FName		  Group("Curb");
	FRammsControlAxis Go;
	Go.Id = RammpGen1CurbNegotiateId();
	Go.Group = Group;
	Go.DisplayName = NSLOCTEXT("Ramms", "RammpGen1CurbGo", "Cross the curb ahead");
	Go.Kind = ERammsControlKind::Action;
	Go.Units = ERammsControlUnits::None;
	Go.bReadback = false;
	Go.Order = 0;
	OutSurface.Add(Go);

	FRammsControlAxis Stop = Go;
	Stop.Id = RammpGen1CurbAbortId();
	Stop.DisplayName = NSLOCTEXT("Ramms", "RammpGen1CurbStop", "Stop curb crossing");
	Stop.Order = 1;
	OutSurface.Add(Stop);

	OutSurface.Add(RammsCurb::MakeOverrideControl(2));

	FRammsControlAxis State;
	State.Id = RammpGen1CurbPhaseId();
	State.Group = Group;
	State.DisplayName = NSLOCTEXT("Ramms", "RammpGen1CurbPhase", "Curb crossing");
	State.Kind = ERammsControlKind::Enum;
	State.Units = ERammsControlUnits::None;
	State.bReadOnly = true;
	State.Order = 4;
	const UEnum* PhaseEnum = StaticEnum<ERammsRammpGen1CurbPhase>();
	for (int32 i = 0; i < PhaseEnum->NumEnums() - 1; ++i)
	{
		State.EnumLabels.Add(FText::FromString(RammpGen1CurbPhaseLabel(static_cast<ERammsRammpGen1CurbPhase>(PhaseEnum->GetValueByIndex(i)))));
	}
	State.Range = FVector2D(0.0, FMath::Max(0, State.EnumLabels.Num() - 1));
	OutSurface.Add(State);
	OutSurface.Add(RammsCurb::MakeStatusControl(3));

	OutSurface.Add(RammsCurb::MakeAssistControl(Assist.bEnabled, 5));

	// How the next crossing moves: a switch the panel steps (a crossing under way keeps the style it started with).
	FRammsControlAxis StyleAxis;
	StyleAxis.Id = RammpGen1CurbStyleId();
	StyleAxis.Group = Group;
	StyleAxis.DisplayName = NSLOCTEXT("Ramms", "RammpGen1CurbStyle", "Curb crossing style");
	StyleAxis.Kind = ERammsControlKind::Enum;
	StyleAxis.Units = ERammsControlUnits::None;
	StyleAxis.EnumLabels = { NSLOCTEXT("Ramms", "RammpGen1CurbStyleStepped", "Stop and step"),
		NSLOCTEXT("Ramms", "RammpGen1CurbStyleBlended", "Rolling") };
	StyleAxis.Range = FVector2D(0.0, 1.0);
	StyleAxis.Order = 6;
	OutSurface.Add(StyleAxis);

	// The rider's stick (Stick), while a crossing has the robot: the drive controls every drive mode offers, so that
	// the stick a rider holds reaches whichever mode has the robot. Strafe too: pushed sideways is a pause.
	if (bModeActive && Stick.bRequired)
	{
		FRammsControlAxis Forward;
		Forward.Id = RammsControlIds::Drive::Forward();
		Forward.Group = RammsControlIds::Groups::Drive();
		Forward.DisplayName = NSLOCTEXT("Ramms", "RammpGen1CurbStickForward", "Forward");
		Forward.Kind = ERammsControlKind::Continuous;
		Forward.Units = ERammsControlUnits::Normalized;
		Forward.Range = FVector2D(-1.0, 1.0);
		Forward.Order = 0;
		Forward.PairedAxis = RammsControlIds::Drive::Turn();
		OutSurface.Add(Forward);

		FRammsControlAxis Turn = Forward;
		Turn.Id = RammsControlIds::Drive::Turn();
		Turn.DisplayName = NSLOCTEXT("Ramms", "RammpGen1CurbStickTurn", "Turn");
		Turn.Order = 1;
		Turn.PairedAxis = RammsControlIds::Drive::Forward();
		OutSurface.Add(Turn);

		FRammsControlAxis Strafe = Forward;
		Strafe.Id = RammsControlIds::Drive::Strafe();
		Strafe.DisplayName = NSLOCTEXT("Ramms", "RammpGen1CurbStickStrafe", "Strafe");
		Strafe.Order = 2;
		Strafe.PairedAxis = FName();
		OutSurface.Add(Strafe);
	}

	// The debug view's switches (DebugView), a group of their own: those of the layers it has.
	RammsCurb::DescribeViewControls(OutSurface, DebugView, RammsRammpGen1Curb::ViewLayers);
}

namespace
{
	/** The stick's component a drive control Id names (X forward, Y turn, Z strafe), else null. */
	template <typename TVector>
	auto RammpGen1StickAxis(TVector& Stick, FName Id) -> decltype(&Stick.X)
	{
		return Id == RammsControlIds::Drive::Forward() ? &Stick.X
			: Id == RammsControlIds::Drive::Turn()	   ? &Stick.Y
			: Id == RammsControlIds::Drive::Strafe()   ? &Stick.Z
													   : nullptr;
	}
} // namespace

bool URammsRammpGen1CurbController::ApplyControl(FName Id, float Value)
{
	if (bModeActive && Stick.bRequired)
	{
		if (double* Axis = RammpGen1StickAxis(StickInput, Id))
		{
			// (No number is no push: clamped, it read as full forward.)
			*Axis = FMath::IsFinite(Value) ? FMath::Clamp(static_cast<double>(Value), -1.0, 1.0) : 0.0;
			return true;
		}
	}
	if (Id == RammsCurb::AssistControlId())
	{
		const bool bOn = FMath::RoundToInt(Value) != 0;
		if (bOn != Assist.bEnabled)
		{
			Assist.bEnabled = bOn;
			UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb assist %s"), *GetNameSafe(GetOwner()), bOn ? TEXT("on") : TEXT("off"));
		}
		return true;
	}
	if (Id == RammpGen1CurbStyleId())
	{
		const ERammsRammpGen1CurbStyle To = FMath::RoundToInt(Value) != 0 ? ERammsRammpGen1CurbStyle::Blended : ERammsRammpGen1CurbStyle::Stepped;
		if (To != Style)
		{
			Style = To;
			UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb crossings %s%s"), *GetNameSafe(GetOwner()),
				To == ERammsRammpGen1CurbStyle::Blended ? TEXT("roll") : TEXT("stop and step"), IsCrossing() ? TEXT(" from the next one") : TEXT(""));
		}
		return true;
	}
	return RammsCurb::ApplyViewControl(DebugView, RammsRammpGen1Curb::ViewLayers, Id, Value);
}

bool URammsRammpGen1CurbController::ReleaseControl(FName Id)
{
	if (bModeActive && Stick.bRequired)
	{
		if (double* Axis = RammpGen1StickAxis(StickInput, Id))
		{
			*Axis = 0.0;
			return true;
		}
	}
	return false;
}

bool URammsRammpGen1CurbController::ReadTarget(FName Id, float& OutTarget) const
{
	// The switches' targets are what they are set to, however they were set (the panel steps from them).
	return (Id == RammsCurb::AssistControlId() || Id == RammpGen1CurbStyleId()) ? ReadControl(Id, OutTarget)
																				: RammsCurb::ReadViewControl(DebugView, RammsRammpGen1Curb::ViewLayers, Id, OutTarget);
}

bool URammsRammpGen1CurbController::TriggerControl(FName Id)
{
	if (Id == RammpGen1CurbNegotiateId())
	{
		FString Why;
		if (!StartCrossing(Why))
		{
			UE_LOG(LogRammsRammpGen1Curb, Warning, TEXT("%s: curb crossing refused: %s"), *GetNameSafe(GetOwner()), *Why);
			Status = StartRefusal = Why;
			return false;
		}
		return true;
	}
	if (Id == RammpGen1CurbAbortId())
	{
		Abort(TEXT("stopped"));
		return true;
	}
	if (Id == RammsCurb::OverrideControlId())
	{
		RammsCurb::FAssistStop* const Stop = IsCrossing() ? nullptr : RammsCurb::FAssistStop::Stopped(AssistStop.Get(), AssistStopBehind.Get());
		return Stop && Stop->DriveOn();
	}
	if (Id == RammsCurb::AssistControlId())
	{
		return ApplyControl(Id, Assist.bEnabled ? 0.0f : 1.0f); // a button on the switch flips it
	}
	return false;
}

bool URammsRammpGen1CurbController::ReadControl(FName Id, float& OutValue) const
{
	if (bModeActive && Stick.bRequired)
	{
		if (const double* Axis = RammpGen1StickAxis(StickInput, Id))
		{
			OutValue = static_cast<float>(*Axis);
			return true;
		}
	}
	if (Id == RammpGen1CurbPhaseId())
	{
		OutValue = static_cast<float>(Phase);
		return true;
	}
	if (Id == RammsCurb::AssistControlId())
	{
		OutValue = Assist.bEnabled ? 1.0f : 0.0f;
		return true;
	}
	if (Id == RammpGen1CurbStyleId())
	{
		OutValue = Style == ERammsRammpGen1CurbStyle::Blended ? 1.0f : 0.0f;
		return true;
	}
	if (Id == RammsCurb::StatusControlId())
	{
		ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
		GetStatusLine(Severity);
		OutValue = static_cast<float>(Severity);
		return true;
	}
	return RammsCurb::ReadViewControl(DebugView, RammsRammpGen1Curb::ViewLayers, Id, OutValue);
}

bool URammsRammpGen1CurbController::ReadControlText(FName Id, FText& OutText) const
{
	if (Id != RammsCurb::StatusControlId())
	{
		return false;
	}
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	OutText = FText::FromString(GetStatusLine(Severity));
	return true;
}

FString URammsRammpGen1CurbController::GetStatusLine(ERammsControlTextSeverity& OutSeverity) const
{
	using ESeverity = ERammsControlTextSeverity;
	OutSeverity = ESeverity::Info;
	if (Base && Base->IsStopActive())
	{
		OutSeverity = ESeverity::Fault;
		return Base->IsPowerLost() ? TEXT("Stopped: power lost.") : TEXT("Stopped: emergency stop.");
	}
	if (bStartPending)
	{
		return TEXT("Starting: ") + Status;
	}
	if (IsCrossing())
	{
		const FString Crossing = FString::Printf(TEXT("%s %.1f cm"), bClimb ? TEXT("up") : TEXT("down"), FMath::Abs(StepCm));
		if (bCancelling)
		{
			OutSeverity = ESeverity::Attention;
			return TEXT("Cancelling: the lifts going back where they were");
		}
		if (bStickPaused)
		{
			OutSeverity = ESeverity::Attention;
			return StickWhy.StartsWith(TEXT("Paused")) ? StickWhy : TEXT("Paused: ") + StickWhy; // the stick's reason may say so itself
		}
		if (!WaitWhy.IsEmpty())
		{
			OutSeverity = ESeverity::Attention;
			return HeldSeconds >= 1.0f
				? FString::Printf(TEXT("Waiting, nothing moving (%.0f of %.0f s): %s"), HeldSeconds, Config.WaitSeconds, *WaitWhy)
				: TEXT("Waiting: ") + WaitWhy;
		}
		if (StalledSeconds >= 1.0f)
		{
			OutSeverity = ESeverity::Attention;
			return FString::Printf(TEXT("Not moving (%.0f of %.0f s): driven at %.0f cm/s in %s"), StalledSeconds, Config.StallSeconds,
				CommandedSpeedCmS(), RammpGen1CurbPhaseLabel(Phase));
		}
		return FString::Printf(TEXT("Crossing %s: %s"), *Crossing, RammpGen1CurbPhaseLabel(Phase));
	}
	// Curb assist has stopped the robot short of a curb it does not cross, or lets the rider drive on over it.
	if (const FString Words = RammsCurb::FAssistStop::Words(Assist, AssistStop.Get(), AssistStopBehind.Get()); !Words.IsEmpty())
	{
		OutSeverity = ESeverity::Attention;
		return Words;
	}
	if (!StartRefusal.IsEmpty())
	{
		OutSeverity = ESeverity::Attention;
		return TEXT("Not crossing: ") + StartRefusal;
	}
	switch (LastEnd)
	{
		case EEnd::Done:
			return TEXT("Done: ") + Status;
		case EEnd::Cancelled:
			return TEXT("Cancelled: ") + CancelWhy;
		case EEnd::Stopped:
			OutSeverity = ESeverity::Attention;
			return (Status == TEXT("stopped") ? FString(TEXT("Stopped.")) : TEXT("Stopped: ") + Status + TEXT(".")) + RetryHint();
		case EEnd::Faulted:
			OutSeverity = ESeverity::Fault;
			return TEXT("Faulted: ") + Status + TEXT(".") + RetryHint();
		default:
			return Assist.bEnabled ? TEXT("Ready: drive at a curb to cross it") : TEXT("Ready");
	}
}

FString URammsRammpGen1CurbController::RetryHint() const
{
	if (Stopped.bValid)
	{
		// Stopped astride the curb: both ways off it, said.
		FString		  Why;
		bool		  bLiftsMoved = false;
		const bool	  bTakeUp = CanTakeUpStopped(Why, &bLiftsMoved);
		const FString On = Assist.bEnabled ? TEXT("select the curb mode (curb.negotiate), or let go of the stick and push it forward again")
										   : TEXT("select the curb mode (curb.negotiate)");
		using EPhase = ERammsRammpGen1CurbPhase;
		if (!Stopped.bCancelling && (Stopped.Phase == EPhase::Recentre || Stopped.Phase == EPhase::Restore))
		{
			// Every pair already on the far level, only the lifts on their way back to where the crossing found them: not
			// astride the curb, and nothing to back off from.
			return bTakeUp ? FString::Printf(TEXT(" Across the curb, every wheel on the far level; the lifts were going back to the starting pose. To finish, %s: "
												  "they go on back there."),
								 *On)
						   : FString::Printf(TEXT(" Across the curb, every wheel on the far level; the lifts were going back to the starting pose, and %s: that is not "
												  "taken up."),
								 *Why);
		}
		// (Backing off is not one of the crossing's moves: once a wheel has lifted for the curb the stick only pauses it.
		// By hand it is, measured frame-locked on the 15 cm curb: a climb stopped up to the rear omni wheels' lift backs
		// off with the drive wheels set down to their stance, each pair on the top dropping off it; a descent stopped
		// before the drive wheels go over the edge backs off with them down and the front omni wheels up to their
		// stance; one stopped later cannot be backed up the curb by the drive.)
		const uint8		   At = static_cast<uint8>(Stopped.Phase);
		const TCHAR* const Back = bClimb
			? (At <= static_cast<uint8>(EPhase::RearUp)
					  ? TEXT("To back off instead: set the drive wheels down to where they were before the crossing with the lift controls "
							 "(lift.motor_swing_arm_l and _r); the drive then has the robot, to drive it back slowly (each pair on the curb's "
							 "top drops off it as it leaves; with curb assist on, once the stick is let go and then held back).")
					  : TEXT("It cannot be backed off from here (the rear omni wheels are over the curb or on it): go on."))
			: (At <= static_cast<uint8>(EPhase::DriveUp)
					  ? TEXT("To back off instead: set the drive wheels down and the front omni wheels up to where they were before the "
							 "crossing with the lift controls (lift.motor_swing_arm_l and _r, lift.front_caster_swing_arm); the drive then has "
							 "the robot, to drive it back (with curb assist on, once the stick is let go and then held back).")
					  : TEXT("It cannot be backed off from here (the drive wheels are over the edge: the drive cannot back it up the curb): go "
							 "on, or get help."));
		if (bTakeUp)
		{
			return FString::Printf(TEXT(" Astride the curb. To go on, %s: the crossing is taken up where it stopped, going on while the stick is held "
										"forward. %s"),
				*On, Back);
		}
		// (Put back, a lift moved since lets it be taken up again; a robot moved or turned off where it stopped, or with a pair
		// on another level, is another crossing's to plan.)
		const FString Only = bLiftsMoved
			? FString(TEXT(" (put the lifts back where the stop left them to take it up)"))
			: FString::Printf(TEXT(" (only where it stopped, within %.0f cm and %.0f deg, each pair on the level it stood on)"), TakeUpLeftCm, TakeUpTurnedDeg);
		return FString::Printf(TEXT(" Astride the curb, and %s: it is not taken up%s. %s"), *Why, *Only, Back);
	}
	if (bHoldUntilDown || bHubsUntilDown)
	{
		return FString(); // the status already says what it holds for
	}
	if (RetryHere())
	{
		return Assist.bEnabled ? TEXT(" Cross the curb ahead, or let go of the stick and push forward again, to try again.")
							   : TEXT(" Cross the curb ahead to try again.");
	}
	return bRetryable ? FString() : FString(TEXT(" A wheel had gone up for the curb: the lifts are the operator's to finish by hand."));
}

bool URammsRammpGen1CurbController::CrossedAny() const
{
	if (bDriveWheelsUp)
	{
		return true;
	}
	if (bBlended)
	{
		return PairState[static_cast<int32>(ESupport::Drive)] != EPair::Near;
	}
	using EPhase = ERammsRammpGen1CurbPhase;
	// (A cancel's Restore sorts after DriveUp but is before any wheel lifted for the curb: the stick cancels only then.)
	if (bCancelling)
	{
		return false;
	}
	return static_cast<uint8>(Phase) >= static_cast<uint8>(EPhase::DriveUp) && Phase != EPhase::Done && Phase != EPhase::Aborted;
}

bool URammsRammpGen1CurbController::RetryHere() const
{
	return bRetryable && Body(Config.ChassisBody) && FVector::Dist2D(BodyPos(Config.ChassisBody), RetryAt) <= 50.0f;
}

float URammsRammpGen1CurbController::CommandedSpeedCmS() const
{
	if (bBlended)
	{
		return BlendV;
	}
	if (FrontCreepCmS > 0.0f)
	{
		return FrontCreepCmS;
	}
	if (bDriveFront)
	{
		return DriveCmS;
	}
	if (bDriveWheels)
	{
		// The drive wheels ride the translators' plates: the chassis goes at their speed less the plates'.
		const FLift& T = Lifts[TranslatorL];
		const float	 PlateCmS = FMath::IsNearlyEqual(T.Cmd, T.Goal, 1.0e-5f) ? 0.0f : FMath::Sign(T.Goal - T.Cmd) * T.Rate;
		return DriveCmS - PlateCmS;
	}
	return 0.0f;
}

bool URammsRammpGen1CurbController::WatchStall(float Dt)
{
	if (Dt <= 0.0f)
	{
		return true;
	}
	const float AlongNow = Along(BodyPos(Config.ChassisBody));
	// Its own speed, tick to tick, over the time between the poses read (URammsRobotBaseComponent::GetTransformTime):
	// a simulator stepping on its own thread hands a tick poses that may be a frame older than the clock it reads, and
	// over the clock's step the speed swings -- read a frame late, then caught up, to three times what it is, which the
	// braking curves below took for a robot they could not stop and cut the drive to rest. The same poses as the last
	// tick: the speed as it was. With no such clock, over the tick.
	const double PoseAt = Base->GetTransformTime();
	if (!bChassisSpeedValid)
	{
		ChassisRunCmS = 0.0f;
		ChassisPoseAlong = AlongNow;
		ChassisPoseAt = PoseAt;
	}
	else if (PoseAt < 0.0 || ChassisPoseAt < 0.0)
	{
		ChassisRunCmS = (AlongNow - ChassisAlong) / Dt;
	}
	else if (PoseAt > ChassisPoseAt + 1.0e-4)
	{
		ChassisRunCmS = static_cast<float>((AlongNow - ChassisPoseAlong) / (PoseAt - ChassisPoseAt));
		ChassisPoseAlong = AlongNow;
		ChassisPoseAt = PoseAt;
	}
	if (bChassisSpeedValid)
	{
		ChassisSpeedCmS += FMath::Clamp(Dt / 0.25f, 0.0f, 1.0f) * ((AlongNow - ChassisAlong) / Dt - ChassisSpeedCmS);
	}
	ChassisAlong = AlongNow;
	bChassisSpeedValid = true;
	const float Commanded = CommandedSpeedCmS();
	StalledSeconds = RammsRammpGen1Curb::StepStallSeconds(Commanded, ChassisSpeedCmS, StalledSeconds, Dt);
	if (StalledSeconds < Config.StallSeconds)
	{
		return true;
	}
	Finish(true, FString::Printf(TEXT("stalled in %s: driven at %.0f cm/s, the chassis moved %.1f cm/s for %.1f s (a wheel against the curb, "
									  "the frame on its edge, or the wheels slipping)"),
					 RammpGen1CurbPhaseLabel(Phase), Commanded, ChassisSpeedCmS, StalledSeconds));
	return false;
}

void URammsRammpGen1CurbController::GetClaimedMotorIds(TArray<FName>& OutIds) const
{
	if (!bModeActive)
	{
		return;
	}
	OutIds.Append({ Config.DriveLeft, Config.DriveRight });
	if (bPowered)
	{
		OutIds.Append({ Config.FrontOmniLeft, Config.FrontOmniRight });
	}
	// The lifts only while a crossing runs: stopped, they are the operator's (the RAMMP Gen1 controller takes them
	// back at their last commands).
	if (bStartPending || IsCrossing())
	{
		for (const FLift& L : Lifts)
		{
			OutIds.Add(L.Motor);
		}
	}
}

FText URammsRammpGen1CurbController::GetDriveModeDisplayName() const
{
	return NSLOCTEXT("Ramms", "RammpGen1CurbMode", "Curb crossing");
}

void URammsRammpGen1CurbController::SetDriveModeActive(bool bActive)
{
	if (bActive == bModeActive)
	{
		return;
	}
	bModeActive = bActive;
	LastSimTime = -1.0;
	bHandBackWarned = false;
	if (bActive && !bStartPending && SwitchedToByHand())
	{
		// Selected by hand (the panel, the mode button) rather than by a start: start the crossing it is for. With
		// none to run -- no curb ahead, or one it cannot cross -- it says why and hands straight back.
		FString Why;
		if (!StartCrossing(Why))
		{
			UE_LOG(LogRammsRammpGen1Curb, Warning, TEXT("%s: curb crossing refused: %s"), *GetNameSafe(GetOwner()), *Why);
			Status = StartRefusal = Why;
		}
	}
	if (!bActive)
	{
		// (Taken from it by hand with the drive wheels up, or down but not yet carrying load: the front hubs, all that
		// holds the robot, stay held until they do, as after a power loss.)
		bHubsUntilDown |= bPowered && (bHoldUntilDown || (IsCrossing() && (bDriveWheelsUp || DriveWheelsBearNothing())));
		if (IsCrossing())
		{
			if (Meter.IsValid())
			{
				Meter->End(SimNow());
			}
			LastEnd = EEnd::Stopped;
			bRetryable = !CrossedAny();
			RetryAt = BodyPos(Config.ChassisBody);
			WaitWhy.Reset();
			Phase = ERammsRammpGen1CurbPhase::Aborted;
			Status = FString(TEXT("another drive mode was selected"))
				+ (bHubsUntilDown ? TEXT(" (the drive wheels are up: the front hubs are held until they are down; the lifts are free)") : TEXT(""));
			UE_LOG(LogRammsRammpGen1Curb, Warning, TEXT("%s: curb crossing aborted: %s"), *GetNameSafe(GetOwner()), *Status);
			if (!AssistWatch.IsValid())
			{
				AssistWatch = MakePimpl<RammsCurb::FAssistWatch>();
			}
			AssistWatch->CrossingEnded(false); // however it was begun: no other until the stick is let go
			ResetAssistStops();
		}
		bStartPending = bTakeUpPending = false;
		bHoldUntilDown = false;
		// (Switched away from by hand with the lifts still this mode's: there is no hand-back, and the level assist
		// starts again from the pose as it stands once it sees this mode gone.)
		bLevelYielded = false;
		bCentreOnHandBack = false; // this mode's own hand-back has taken it already; any other switch is the operator's
		StickInput = FVector::ZeroVector;
		ReleaseWheels();
		if (bHubsUntilDown)
		{
			HoldFrontHubs(true); // (power came back with the drive wheels up: held whichever mode has the robot)
		}
	}
}

void URammsRammpGen1CurbController::YieldLiftsToCrossing()
{
	// Once for as long as this mode holds the lifts: told again while it still holds them (a crossing started again
	// where one stopped), the level assist would count a take-over inside a take-over, and the one hand-back would
	// only end the inner one.
	URammsLevelAssistComponent* const LevelAssist = RammpGen1LevelAssistOf(*this);
	if (LevelAssist && !bLevelYielded)
	{
		// Its whole plane, pitch and roll, goes into the lifts' commands, no motor told anything: the commands the
		// crossing reads as it begins are then the pose the robot is in, each elevator's own, and what it puts back
		// at its end.
		LevelAssist->YieldTo(this);
		bLevelYielded = true;
	}
}

void URammsRammpGen1CurbController::HandLiftsBackFromCrossing()
{
	if (!bLevelYielded)
	{
		return;
	}
	bLevelYielded = false;
	if (URammsLevelAssistComponent* const LevelAssist = RammpGen1LevelAssistOf(*this))
	{
		LevelAssist->ResumeFrom(this, nullptr);
	}
}

bool URammsRammpGen1CurbController::SwitchedToByHand() const
{
	// Mid-switch the selector still reports the mode it is leaving. The initial selection, as the robot is put
	// down, leaves none: that is not an operator asking to cross.
	const AActor*				   Owner = GetOwner();
	const URammsDriveModeSelector* Selector = Owner ? Owner->FindComponentByClass<URammsDriveModeSelector>() : nullptr;
	if (!Selector)
	{
		return false;
	}
	const FName From = Selector->GetActiveModeId();
	return !From.IsNone() && From != GetDriveModeId();
}

bool URammsRammpGen1CurbController::SelectMode(FName ModeId)
{
	AActor* Owner = GetOwner();
	if (!Owner)
	{
		return false;
	}
	if (URammsDriveModeSelector* Selector = Owner->FindComponentByClass<URammsDriveModeSelector>())
	{
		return Selector->SetActiveMode(ModeId);
	}
	// No selector: switch the owner's drive modes directly.
	bool bFound = false;
	for (UActorComponent* C : Owner->GetComponents())
	{
		if (IRammsDriveMode* Mode = Cast<IRammsDriveMode>(C))
		{
			bFound |= Mode->GetDriveModeId() == ModeId;
		}
	}
	if (!bFound)
	{
		return false;
	}
	for (UActorComponent* C : Owner->GetComponents())
	{
		if (IRammsDriveMode* Mode = Cast<IRammsDriveMode>(C))
		{
			if (Mode->GetDriveModeId() != ModeId)
			{
				Mode->SetDriveModeActive(false);
			}
		}
	}
	for (UActorComponent* C : Owner->GetComponents())
	{
		if (IRammsDriveMode* Mode = Cast<IRammsDriveMode>(C))
		{
			if (Mode->GetDriveModeId() == ModeId)
			{
				Mode->SetDriveModeActive(true);
			}
		}
	}
	if (URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this))
	{
		Surface->RebuildControlSurface();
	}
	return true;
}

// --- starting and stopping -----------------------------------------------------------------------

bool URammsRammpGen1CurbController::StartCrossing(FString& OutReason)
{
	// A crossing the robot's stop ended astride the curb, asked for again: taken up from where it stands.
	if (Stopped.bValid)
	{
		FString Why;
		if (CanTakeUpStopped(Why))
		{
			StartRefusal.Reset();
			YieldLiftsToCrossing(); // (as Commit does, before this mode is selected)
			bStartPending = bTakeUpPending = true;
			if (!bModeActive && !SelectMode(GetDriveModeId()))
			{
				bStartPending = bTakeUpPending = false;
				HandLiftsBackFromCrossing();
				OutReason = TEXT("could not select the curb drive mode");
				return false;
			}
			return true;
		}
		if (!Why.IsEmpty() && (Base && !Base->IsStopActive()) && !IsCrossing() && !bStartPending)
		{
			// Moved off where it stopped, or a lift moved since: the stopped crossing is not taken up, and a fresh one
			// is planned (or refused) as ever.
			UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: the stopped crossing is not taken up: %s"), *GetNameSafe(GetOwner()), *Why);
			Stopped = FStoppedCrossing();
		}
	}
	FPlan Plan;
	return CanStart(OutReason) && PlanAhead(Plan, OutReason) && Commit(Plan, OutReason);
}

bool URammsRammpGen1CurbController::CanTakeUpStopped(FString& OutWhy, bool* bOutLiftsMoved) const
{
	OutWhy.Reset();
	if (bOutLiftsMoved)
	{
		*bOutLiftsMoved = false;
	}
	if (!Stopped.bValid || !Base)
	{
		return false;
	}
	if (Base->IsStopActive())
	{
		OutWhy = Base->IsPowerLost() ? TEXT("the robot has no power") : TEXT("the robot's emergency stop is set");
		return false;
	}
	if (IsCrossing() || bStartPending)
	{
		OutWhy = TEXT("a crossing is already under way");
		return false;
	}
	const double Now = Base->GetSimulationTime();
	if (Now >= 0.0 && Stopped.StoppedAt >= 0.0 && Now < Stopped.StoppedAt - 1e-9)
	{
		OutWhy = TEXT("the simulation was reset since");
		return false;
	}
	// Where it stopped, as it stood: the crossing goes on from the phase it was in, with each pair on the level it was on and
	// the edge where it was (a turn on the spot, or backing a pair off the curb's top, is another crossing's to plan).
	if (!Body(Config.ChassisBody))
	{
		OutWhy = TEXT("the robot has no chassis to place");
		return false;
	}
	const float Moved = static_cast<float>(FVector::Dist2D(BodyPos(Config.ChassisBody), Stopped.ChassisAt));
	if (Moved > TakeUpLeftCm)
	{
		OutWhy = FString::Printf(TEXT("the robot has been moved %.0f cm off where its crossing stopped"), Moved);
		return false;
	}
	const float Turned = FMath::Abs(FMath::FindDeltaAngleDegrees(Stopped.YawDeg, ChassisYawDeg()));
	if (Turned > TakeUpTurnedDeg)
	{
		OutWhy = FString::Printf(TEXT("the robot has been turned %.0f deg from the heading its crossing stopped on"), Turned);
		return false;
	}
	float Z[3] = {};
	if (Stopped.bPairZ && PairHeights(Z))
	{
		const TCHAR* const Names[3] = { TEXT("drive wheels"), TEXT("front omni wheels"), TEXT("rear omni wheels") };
		for (int32 Pair = 0; Pair < 3; ++Pair)
		{
			if (FMath::Abs(Z[Pair] - Stopped.PairZ[Pair]) > TakeUpPairCm)
			{
				OutWhy = FString::Printf(TEXT("the %s are not on the level they stood on as it stopped (%.0f cm %s)"), Names[Pair], FMath::Abs(Z[Pair] - Stopped.PairZ[Pair]),
					Z[Pair] < Stopped.PairZ[Pair] ? TEXT("lower") : TEXT("higher"));
				return false;
			}
		}
	}
	for (int32 i = 0; i < NumLifts; ++i)
	{
		float Now_ = 0.0f;
		if (!Base->GetMotorCommand(Lifts[i].Motor, Now_))
		{
			Now_ = Base->GetMotorValue(Lifts[i].Motor);
		}
		// (Held through the stop within its servo's give; moved by hand, a lift goes further.)
		if (FMath::Abs(Now_ - Stopped.HeldAt[i]) > 0.05f)
		{
			OutWhy = FString::Printf(TEXT("a lift (%s) was moved since the crossing stopped"), *Lifts[i].Motor.ToString());
			if (bOutLiftsMoved)
			{
				*bOutLiftsMoved = true;
			}
			return false;
		}
	}
	return true;
}

bool URammsRammpGen1CurbController::PairHeights(float OutZ[3]) const
{
	const FName Pairs[3][2] = { { Config.DriveWheelLeftBody, Config.DriveWheelRightBody }, { Config.FrontOmniLeftBody, Config.FrontOmniRightBody },
		{ Config.RearOmniLeftBody, Config.RearOmniRightBody } };
	for (int32 Pair = 0; Pair < 3; ++Pair)
	{
		if (!Body(Pairs[Pair][0]) || !Body(Pairs[Pair][1]))
		{
			return false;
		}
		OutZ[Pair] = static_cast<float>(0.5 * (BodyPos(Pairs[Pair][0]).Z + BodyPos(Pairs[Pair][1]).Z));
	}
	return true;
}

float URammsRammpGen1CurbController::ChassisYawDeg() const
{
	const USceneComponent* Chassis = Body(Config.ChassisBody);
	if (!Chassis)
	{
		return 0.0f;
	}
	const FVector Fwd = Chassis->GetForwardVector();
	return static_cast<float>(FMath::RadiansToDegrees(FMath::Atan2(Fwd.Y, Fwd.X)));
}

bool URammsRammpGen1CurbController::IsAcrossButForTheLifts() const
{
	using EPhase = ERammsRammpGen1CurbPhase;
	return !bCancelling && (Phase == EPhase::Recentre || Phase == EPhase::Restore);
}

void URammsRammpGen1CurbController::RecordStoppedCrossing()
{
	Stopped = FStoppedCrossing();
	Stopped.bValid = true;
	Stopped.Phase = Phase;
	for (int32 i = 0; i < NumLifts; ++i)
	{
		Stopped.Goal[i] = Lifts[i].Goal;
		Stopped.Rate[i] = Lifts[i].Rate;
		float Held = 0.0f;
		Stopped.HeldAt[i] = Base->GetMotorCommand(Lifts[i].Motor, Held) ? Held : Base->GetMotorValue(Lifts[i].Motor);
	}
	Stopped.SettleLeft = SettleLeft;
	Stopped.bLevel = bLevel;
	// (The drive it was making, as a pause keeps it: a pause the stick made already keeps it.)
	Stopped.DriveCmS = bStickPaused ? SavedDriveCmS : DriveCmS;
	Stopped.bDriveWheels = bStickPaused ? bSavedDriveWheels : bDriveWheels;
	Stopped.bDriveFront = bStickPaused ? bSavedDriveFront : bDriveFront;
	Stopped.bDriveApproach = bStickPaused ? bSavedDriveApproach : bDriveApproach;
	Stopped.bFrontHubs = bStickPaused ? bSavedFrontHubs : bFrontHubsHeld;
	Stopped.bCancelling = bCancelling;
	Stopped.CancelWhy = CancelWhy;
	Stopped.CrossingStatus = CrossingStatus;
	Stopped.ChassisAt = BodyPos(Config.ChassisBody);
	Stopped.YawDeg = ChassisYawDeg();
	Stopped.bPairZ = PairHeights(Stopped.PairZ);
	Stopped.StoppedAt = Base->GetSimulationTime();
}

void URammsRammpGen1CurbController::TakeUpStopped()
{
	if (!Meter.IsValid())
	{
		Meter = MakePimpl<RammsRammpGen1Curb::FCrossingMeter>();
	}
	Meter->Begin(SimNow());
	bRetryable = false;
	bCentreOnHandBack = false;
	bHoldUntilDown = bHubsUntilDown = bStoppedWheelsUp = false;
	bHoldContact[0] = bHoldContact[1] = false;
	WaitWhy.Reset();
	StartRefusal.Reset();
	HeldSeconds = StalledSeconds = FrontCreepCmS = 0.0f;
	bChassisSpeedValid = false;
	// Every lift from where the stop held it, on to where it was going; the crossing's pairs, touchdowns, edge and
	// stance to return to as they were.
	for (int32 i = 0; i < NumLifts; ++i)
	{
		FLift& L = Lifts[i];
		float  Now = 0.0f;
		if (!Base->GetMotorCommand(L.Motor, Now))
		{
			Now = Base->GetMotorValue(L.Motor);
		}
		L.Cmd = Now;
		L.Goal = Stopped.Goal[i];
		L.Rate = Stopped.Rate[i] > 0.0f ? Stopped.Rate[i] : L.MaxRate;
	}
	SettleLeft = Stopped.SettleLeft;
	bLevel = Stopped.bLevel;
	RearTrimRad = 0.0f;
	if (!StickGate.IsValid())
	{
		StickGate = MakePimpl<rammp::curb::StickGate>();
	}
	StickGate->reset();
	bLegsMoved = true;
	bCancelling = Stopped.bCancelling;
	CancelWhy = Stopped.CancelWhy;
	CrossingStatus = Stopped.CrossingStatus;
	Status = CrossingStatus;
	Phase = Stopped.Phase;
	PhaseSeconds = 0.0f;
	// Paused, as the stick pauses a crossing: its drive kept for when the stick goes on; the wheels braked (with the
	// drive wheels up, the powered front omni wheels' hubs hold the robot); rolling, it pulls away again from rest.
	BlendV = 0.0f;
	bBlendSeeded = false;
	SavedDriveCmS = Stopped.DriveCmS;
	bSavedDriveWheels = Stopped.bDriveWheels;
	bSavedDriveFront = Stopped.bDriveFront;
	bSavedDriveApproach = Stopped.bDriveApproach;
	bSavedFrontHubs = Stopped.bFrontHubs || bDriveWheelsUp;
	HoldWheels(true);
	bStickPaused = true;
	StickWhy = TEXT("Paused: taken up where it stopped; push the stick forward to go on");
	PhaseLog.Add(FString::Printf(TEXT("%.1fs taken up where the robot's stop left it, in %s (%s)"), Base->GetSimulationTime(), *RammpGen1CurbPhaseName(Phase),
		Stick.bRequired ? TEXT("paused until the stick goes on") : TEXT("going on: the stick does not gate it")));
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
	if (!Stick.bRequired)
	{
		// Where the stick does not gate a crossing, it goes on at once, as such a crossing begins: not said to be paused.
		ResumeCrossing();
	}
	StowArm();
	// Kept until the crossing has gone on from where it stopped (StepTakenUp): one ended before that is taken up again.
	Stopped.bTakenUp = true;
}

bool URammsRammpGen1CurbController::CanStart(FString& OutReason) const
{
	if (Base && Base->IsStopActive())
	{
		OutReason = Base->IsPowerLost() ? TEXT("the robot has no power") : TEXT("the robot's emergency stop is set");
		return false;
	}
	if (IsCrossing() || bStartPending)
	{
		OutReason = TEXT("a crossing is already under way");
		return false;
	}
	if ((bModeActive && bHoldUntilDown) || bHubsUntilDown)
	{
		OutReason = TEXT("the last crossing stopped with the drive wheels up: lower them first");
		return false;
	}
	if (!Base || !Base->HasBackend())
	{
		OutReason = TEXT("no robot base with a backend");
		return false;
	}
	for (const FRammsRammpGen1SupportTable* T : { &Config.DriveTable, &Config.FrontTable, &Config.RearTable })
	{
		if (!RammpGen1CurbTable(*T).IsValid())
		{
			OutReason = TEXT("a support has no height table (Config.*Table)");
			return false;
		}
	}
	for (FName Name : { Config.ChassisBody, Config.DriveWheelLeftBody, Config.DriveWheelRightBody, Config.FrontOmniLeftBody,
			 Config.FrontOmniRightBody, Config.RearOmniLeftBody, Config.RearOmniRightBody })
	{
		if (!Body(Name))
		{
			OutReason = FString::Printf(TEXT("no body component '%s'"), *Name.ToString());
			return false;
		}
	}
	return true;
}

bool URammsRammpGen1CurbController::PlanAhead(FPlan& OutPlan, FString& OutReason, float NoFurtherCm) const
{
	// The curb ahead: the ground along the heading from under the front omni wheels, on the robot's centre line and on
	// the lines its drive wheels run on, which give the edge's angle; each must find the same step. An edge that
	// begins further than NoFurtherCm along the centre line is not looked for (curb assist's reach).
	const RammsCurb::FSurfaceTraceBatch Batch(SurfaceTraceParams, GetOwner());
	const USceneComponent*				Chassis = Body(Config.ChassisBody);
	FVector								Fwd = Chassis->GetForwardVector();
	Fwd.Z = 0.0;
	if (!Fwd.Normalize())
	{
		OutReason = TEXT("the chassis has no heading");
		return false;
	}
	const FVector Right(-Fwd.Y, Fwd.X, 0.0); // the heading turned 90 deg right (Unreal: Z up, left-handed)
	const FVector FrontHubs = 0.5 * (BodyPos(Config.FrontOmniLeftBody) + BodyPos(Config.FrontOmniRightBody));
	// Trying again where a crossing stopped, the front omni wheels may already be over the edge: look from behind the
	// drive wheels instead, and say how far ahead of the front omni wheels it is as before (negative: behind them).
	float Back = 0.0f;
	if (RetryHere())
	{
		const FVector DriveHubs = 0.5 * (BodyPos(Config.DriveWheelLeftBody) + BodyPos(Config.DriveWheelRightBody));
		Back = FMath::Max(0.0f, static_cast<float>((FrontHubs - DriveHubs) | Fwd) + Config.DriveWheelRadiusCm + 5.0f);
	}
	const FVector From = FrontHubs - Fwd * Back;
	const float	  HalfTrack = FMath::Max(10.0f, 0.5f * FMath::Abs(static_cast<float>((BodyPos(Config.DriveWheelRightBody) - BodyPos(Config.DriveWheelLeftBody)) | Right)));
	const auto	  FindAt = [this, From, Fwd, Right](float Lateral, float ToCm, RammsRammpGen1Curb::FStep& OutStep, FString& OutWhy) {
		   const FVector Line = From + Right * Lateral;
		   const auto	 SurfaceAt = [this, Line, Fwd](float D, float& OutZ) { return SurfaceZ(Line + Fwd * D, OutZ); };
		   return RammsRammpGen1Curb::FindStep(SurfaceAt, 0.0f, ToCm, 2.0f, Config.MinStepCm, OutStep, OutWhy);
	};
	const float				  ToCm = NoFurtherCm < TNumericLimits<float>::Max() ? NoFurtherCm : Config.ScanAheadCm;
	const float				  SidesToCm = FMath::Max(ToCm, Config.ScanAheadCm);
	RammsRammpGen1Curb::FStep Found, Left, RightStep;
	if (!FindAt(0.0f, ToCm + Back, Found, OutReason))
	{
		OutReason = TEXT("no curb ahead: ") + OutReason;
		return false;
	}
	FString SideWhy;
	if (!FindAt(-HalfTrack, SidesToCm + Back, Left, SideWhy) || !FindAt(HalfTrack, SidesToCm + Back, RightStep, SideWhy)
		|| FMath::Abs(Left.HeightCm - Found.HeightCm) > 2.0f || FMath::Abs(RightStep.HeightCm - Found.HeightCm) > 2.0f)
	{
		OutReason = FString::Printf(TEXT("the %.1f cm step %.0f cm ahead does not run straight across the robot's path"), Found.HeightCm,
			Found.EdgeDistCm - Back);
		return false;
	}
	if (const float Bow = Found.EdgeDistCm - 0.5f * (Left.EdgeDistCm + RightStep.EdgeDistCm); FMath::Abs(Bow) > RammpGen1CurbEdgeBowCm)
	{
		// (The pairs' wheels are placed by a straight edge between where the outer lines meet it.)
		OutReason = FString::Printf(TEXT("the edge of the step %.0f cm ahead is not straight: %.1f cm %s between the drive wheels"),
			Found.EdgeDistCm - Back, FMath::Abs(Bow), Bow > 0.0f ? TEXT("further off") : TEXT("nearer"));
		return false;
	}
	const RammsRammpGen1Curb::FEdgeFrame Edge = RammsRammpGen1Curb::EdgeFrame(Fwd, Left.EdgeDistCm, RightStep.EdgeDistCm, HalfTrack);
	if (FMath::Abs(Edge.OffSquareDeg) > Config.MaxApproachDeg)
	{
		OutReason = FString::Printf(TEXT("the curb ahead is %.0f deg off square (at most %.0f): turn to face it"), FMath::Abs(Edge.OffSquareDeg),
			Config.MaxApproachDeg);
		return false;
	}
	if (!bPowered)
	{
		// (Of the road before the edge and of what is past it: with the front omni wheels across, they stand on that.)
		const auto GradeTo = [this](const FVector& A, const FVector& B) {
			float		Za = 0.0f, Zb = 0.0f;
			const float Length = static_cast<float>(FVector::Dist2D(A, B));
			return Length > 1.0f && SurfaceZ(A, Za) && SurfaceZ(B, Zb) ? FMath::RadiansToDegrees(FMath::Atan2(Zb - Za, Length)) : 0.0f;
		};
		const FVector RearAt = 0.5 * (BodyPos(Config.RearOmniLeftBody) + BodyPos(Config.RearOmniRightBody));
		const float	  Near = RetryHere() ? 0.0f : GradeTo(RearAt, FrontHubs);
		const float	  Far = GradeTo(From + Fwd * (Found.EdgeDistCm + 6.0f), From + Fwd * (Found.EdgeDistCm + 60.0f));
		const float	  Grade = FMath::Abs(Far) > FMath::Abs(Near) ? Far : Near;
		if (FMath::Abs(Grade) > RammpGen1CurbFreeGradeDeg || FMath::Abs(Edge.OffSquareDeg) > RammpGen1CurbFreeApproachDeg)
		{
			OutReason = FMath::Abs(Grade) > RammpGen1CurbFreeGradeDeg
				? FString::Printf(TEXT("the road goes %s %.1f deg here: with front omni wheels that are not powered, nothing would hold the robot once its drive wheels are up"),
					Grade > 0.0f ? TEXT("up") : TEXT("down"), FMath::Abs(Grade))
				: FString::Printf(TEXT("the curb ahead is %.0f deg off square (at most %.0f with front omni wheels that are not powered): turn to face it"),
					FMath::Abs(Edge.OffSquareDeg), RammpGen1CurbFreeApproachDeg);
			return false;
		}
	}
	if (FMath::Abs(Found.HeightCm) > Config.MaxStepCm)
	{
		OutReason = FString::Printf(TEXT("the step ahead is %.1f cm, more than %.0f"), Found.HeightCm, Config.MaxStepCm);
		return false;
	}
	// Room for all of it on the far side, and nothing in the way there: the front omni wheels are this far past the edge
	// when the rear ones come down.
	const FVector RearHubs = 0.5 * (BodyPos(Config.RearOmniLeftBody) + BodyPos(Config.RearOmniRightBody));
	const float	  NeedCm = static_cast<float>((FrontHubs - RearHubs) | Fwd) + Config.RearOmniRadiusCm + Config.FrontOmniRadiusCm + 10.0f;
	for (const TPair<float, float>& Line : { TPair<float, float>(-HalfTrack, Left.EdgeDistCm), TPair<float, float>(0.0f, Found.EdgeDistCm),
			 TPair<float, float>(HalfTrack, RightStep.EdgeDistCm) })
	{
		float Before = 0.0f;
		for (float Past = 4.0f; Past <= NeedCm; Past += 2.0f)
		{
			float Z = 0.0f;
			if (!SurfaceZ(From + Right * Line.Key + Fwd * (Line.Value + Past), Z) || (Past > 4.0f && FMath::Abs(Z - Before) > Config.MinStepCm))
			{
				OutReason = FString::Printf(TEXT("the ground beyond the %.1f cm step is %.0f cm deep, or something stands on it there: the robot needs %.0f"),
					Found.HeightCm, Past, NeedCm);
				return false;
			}
			Before = Z;
		}
	}
	// With its drive wheels up the robot stands on omni wheels, whose rollers hold nothing sideways: on ground that falls
	// across its path it would slide off it.
	{
		// (Both lines at the same distance along the path, short of the nearer edge and past the further: turned to it, they
		// meet it at different ones, and a grade along the path would read as a fall across it.)
		const auto Across = [this, &From, &Fwd, &Right, HalfTrack](float Ahead) {
			float LeftZ = 0.0f, RightZ = 0.0f;
			return SurfaceZ(From - Right * HalfTrack + Fwd * Ahead, LeftZ) && SurfaceZ(From + Right * HalfTrack + Fwd * Ahead, RightZ)
				? FMath::RadiansToDegrees(FMath::Atan2(FMath::Abs(LeftZ - RightZ), 2.0f * HalfTrack))
				: 0.0f;
		};
		const float Deg = FMath::Max(Across(FMath::Max(0.0f, FMath::Min(Left.EdgeDistCm, RightStep.EdgeDistCm) - 4.0f)), Across(FMath::Max(Left.EdgeDistCm, RightStep.EdgeDistCm) + 6.0f));
		if (Deg > RammpGen1CurbMostAcrossDeg)
		{
			OutReason = FString::Printf(TEXT("the ground falls %.1f deg across the robot's path (at most %.0f): it would slide sideways with its drive wheels up"),
				Deg, RammpGen1CurbMostAcrossDeg);
			return false;
		}
	}
	// Up a curb, the drive wheels rise between the edge and the front omni wheels that stand past it: turned to the edge,
	// or with the translators forward, there may be no room for them there.
	if (Found.HeightCm > 0.0f)
	{
		const auto	Along = [this, &Edge](FName Name) { return static_cast<float>(BodyPos(Name) | Edge.Normal); };
		const float Room = FMath::Min(Along(Config.FrontOmniLeftBody), Along(Config.FrontOmniRightBody))
			- FMath::Max(Along(Config.DriveWheelLeftBody), Along(Config.DriveWheelRightBody)) - Config.DriveWheelRadiusCm - 1.0f;
		// (Higher up, the front arms hold their wheels further forward, the crossing's stance being higher.)
		const float NeedRoom = FMath::Max(RammpGen1CurbLeastRoomCm, RammpGen1CurbStandingRoomCm - RammpGen1CurbRoomPerStep * FMath::Max(0.0f, Found.HeightCm - 5.0f));
		if (Room < NeedRoom)
		{
			OutReason = FString::Printf(TEXT("the drive wheels are %.1f cm too near the front omni wheels to climb at %.0f deg off square: turn to face the curb, or the translators are to go back first"),
				NeedRoom - Room, FMath::Abs(Edge.OffSquareDeg));
			return false;
		}
	}
	const RammsRammpGen1Curb::FSupportTableView Tables[] = { RammpGen1CurbTable(Config.DriveTable), RammpGen1CurbTable(Config.FrontTable),
		RammpGen1CurbTable(Config.RearTable) };
	// Where the ground falls away past the edge more than before it, the edge stands up between the wheels: the frame is
	// that much nearer it half way over.
	const auto GradeBetween = [this, &From, &Fwd](float A, float B, float& OutGrade) {
		float Za = 0.0f, Zb = 0.0f;
		if (B - A < 10.0f || !SurfaceZ(From + Fwd * A, Za) || !SurfaceZ(From + Fwd * B, Zb))
		{
			return false;
		}
		OutGrade = (Zb - Za) / (B - A);
		return true;
	};
	float Before = 0.0f, Past = 0.0f, Crest = 0.0f, Lost = 0.0f, Height = 0.0f;
	if (GradeBetween(static_cast<float>((RearHubs - From) | Fwd), Found.EdgeDistCm - 4.0f, Before)
		&& GradeBetween(Found.EdgeDistCm + 6.0f, Found.EdgeDistCm + NeedCm, Past))
	{
		const float Bend = FMath::Clamp(static_cast<float>((FrontHubs - RearHubs) | Fwd) * (Before - Past), 0.0f, 15.0f);
		const bool	bRolling = bPowered && Style == ERammsRammpGen1CurbStyle::Blended; // as Begin decides
		Crest = Bend * (!bRolling && Found.HeightCm > 0.0f ? RammpGen1CurbCrestShareSteppedUp : RammpGen1CurbCrestShare);
		Lost = Found.HeightCm > 0.0f ? 0.0f : Bend * (bRolling ? RammpGen1CurbLostBlended : RammpGen1CurbLostStepped);
	}
	if (!RammsRammpGen1Curb::CrossingHeight(Tables, Found.HeightCm, Config.ClearanceCm, Config.BellyClearanceCm, Config.FrameMarginCm, Height,
			OutReason, Crest, Lost))
	{
		return false;
	}

	// The front omni wheels leave the ground first, and the robot then stands on the drive and rear ones: its centre of
	// mass well behind the drive axle, or it goes down on its front arm as they lift, or as they roll off an edge.
	const float ComAhead = ComAheadForView(ComNow());
	if (ComAhead > -RammpGen1CurbStartComBehindCm)
	{
		OutReason = FString::Printf(TEXT("the centre of mass is %.1f cm %s the drive axle (at least %.0f behind it): the translators are to go forward first (they are at %.0f cm)"),
			FMath::Abs(ComAhead), ComAhead > 0.0f ? TEXT("ahead of") : TEXT("behind"), RammpGen1CurbStartComBehindCm, Base->GetMotorValue(Config.TranslatorLeft));
		return false;
	}
	const float Forward = FMath::Max(Base->GetMotorValue(Config.TranslatorLeft), Base->GetMotorValue(Config.TranslatorRight));
	if (Forward > RammpGen1CurbStartForwardCm)
	{
		OutReason = FString::Printf(TEXT("the translators are %.0f cm forward (at most %.0f to begin a crossing): they are to go back first"), Forward, RammpGen1CurbStartForwardCm);
		return false;
	}
	OutPlan.EdgePoint = From + Fwd * Found.EdgeDistCm;
	OutPlan.EdgeNormal = Edge.Normal;
	OutPlan.EdgeAheadCm = FMath::Min3(Found.EdgeDistCm, Left.EdgeDistCm, RightStep.EdgeDistCm) - Back;
	OutPlan.ApproachDeg = Edge.OffSquareDeg;
	OutPlan.StepCm = Found.HeightCm;
	OutPlan.NearZ = Found.NearZ;
	OutPlan.HeightCm = Height;
	UE_LOG(LogRammsRammpGen1Curb, Verbose, TEXT("crossing height %.1f cm, %.1f of it for a crest"), Height, Crest);
	return true;
}

bool URammsRammpGen1CurbController::Commit(const FPlan& Plan, FString& OutReason)
{
	StartRefusal.Reset();
	// What the robot stops at, read now, while the drive mode that has it still reads the ground it stands on.
	CommitStopDecelCmS2 = Plan.StopDecelCmS2 > 0.0f ? Plan.StopDecelCmS2 : StopDecelNow();
	EdgePoint = Plan.EdgePoint;
	EdgeNormal = Plan.EdgeNormal;
	StepCm = Plan.StepCm;
	bClimb = StepCm > 0.0f;
	NearZ = Plan.NearZ;
	FarZ = Plan.NearZ + Plan.StepCm;
	CrossingHeightCm = Plan.HeightCm;
	Status = FString::Printf(TEXT("%s %.1f cm, %.0f cm ahead, %.0f deg off square; crossing height %.1f cm"), bClimb ? TEXT("up") : TEXT("down"),
		FMath::Abs(StepCm), Plan.EdgeAheadCm, FMath::Abs(Plan.ApproachDeg), CrossingHeightCm);
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb crossing: %s%s"), *GetNameSafe(GetOwner()), *Status,
		bPowered ? TEXT(", the front omni wheels powered") : TEXT(""));

	// The lifts from the robot's level assist, where it has one, HERE: before this mode is selected, not when the
	// crossing begins on the next tick. From the moment it is selected this mode claims the lifts, and the level
	// assist's own tick, which comes before that next one, would take it for a take-over nobody announced: it folds
	// its plane into the commands too, but no longer knows what they were, and the hand-back could not take the plane
	// back out. (The crossing reads the lifts' commands when it begins; by then they are the pose the robot is in.)
	YieldLiftsToCrossing();
	bStartPending = true;
	if (!bModeActive && !SelectMode(GetDriveModeId()))
	{
		bStartPending = bTakeUpPending = false;
		HandLiftsBackFromCrossing(); // nothing was begun: the lifts as they were
		OutReason = TEXT("could not select the curb drive mode");
		return false;
	}
	return true;
}

void URammsRammpGen1CurbController::Abort(const FString& Reason)
{
	if (IsCrossing())
	{
		PendingEnd = EEnd::Stopped;
		Finish(true, Reason);
	}
	else if (bStartPending)
	{
		// Not begun: nothing has moved, and with nothing to run the mode hands back.
		bStartPending = bTakeUpPending = false;
		Phase = ERammsRammpGen1CurbPhase::Aborted;
		Status = Reason;
		LastEnd = EEnd::Stopped;
		bRetryable = false;
	}
}

FRammsRammpGen1CurbStats URammsRammpGen1CurbController::GetStats() const
{
	return Meter.IsValid() ? Meter->GetStats() : FRammsRammpGen1CurbStats();
}

double URammsRammpGen1CurbController::SimNow() const
{
	const double Now = Base ? Base->GetSimulationTime() : -1.0;
	return Now >= 0.0 ? Now : (GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0);
}

void URammsRammpGen1CurbController::Finish(bool bAborted, const FString& Why)
{
	// How it ended, and whether a start where it stands begins it again: nothing gone up for the curb yet.
	LastEnd = !bAborted ? EEnd::Done : PendingEnd != EEnd::None ? PendingEnd
		: bCancelling											? EEnd::Cancelled
																: EEnd::Faulted;
	PendingEnd = EEnd::None;
	// Faulted or stopped with the rider's stick still held forward (a crossing only goes on while it is, so at a fault
	// it is): handed back as it is, the stick would drive the other mode on at once, from wherever the crossing stopped
	// and toward what stopped it. The hand-back (TickComponent) makes it come back to centre first. Noted here rather
	// than read from LastEnd there: the hand-back also runs for a mode selected by hand with nothing to run, when
	// LastEnd is an older crossing's.
	bCentreOnHandBack = (LastEnd == EEnd::Faulted || LastEnd == EEnd::Stopped) && Stick.bRequired
		&& StickInput.X > static_cast<double>(RammsControlInput::CentreBand);
	bRetryable = (LastEnd == EEnd::Faulted || LastEnd == EEnd::Stopped) && !CrossedAny();
	RetryAt = BodyPos(Config.ChassisBody);
	WaitWhy.Reset();
	StartRefusal.Reset(); // a start refused while this one ran says nothing about how it ended
	HeldSeconds = StalledSeconds = 0.0f;
	if (Meter.IsValid() && Meter->IsOn())
	{
		Meter->End(SimNow());
		PhaseLog.Add(TEXT("        ") + Meter->Summary());
		UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
	}
	Phase = bAborted ? ERammsRammpGen1CurbPhase::Aborted : ERammsRammpGen1CurbPhase::Done;
	Status = Why;
	// One that did not finish, however it was begun: curb assist starts no other until the stick is let go (held, it would
	// restart this one at once). One that did is behind the robot.
	if (!AssistWatch.IsValid())
	{
		AssistWatch = MakePimpl<RammsCurb::FAssistWatch>();
	}
	AssistWatch->CrossingEnded(!bAborted);
	ResetAssistStops();
	bCancelling = bStickPaused = false;
	// Braked where it stands, it hands back on the next tick: the other mode holds it from there. Stopped with
	// the drive wheels up (lifted and not yet touched down: a wheel a few millimetres over the curb reads as on
	// it), that mode would hold nothing that carries load: it holds on the front omni wheels' hubs until the
	// operator has the drive wheels down. (Down but not yet carrying load, as a touchdown begins to press, they hold
	// nothing either.)
	bHoldUntilDown = bDriveWheelsUp || (bAborted && bPowered && DriveWheelsBearNothing());
	bHoldContact[0] = bHoldContact[1] = false;
	HoldWheels(bHoldUntilDown);
	ArmAxes.Reset(); // the arm is the operator's again once the hold lapses
	// The lifts stay where they are; the rear keeps its trim.
	StopLevelling();
	for (FLift& L : Lifts)
	{
		L.Goal = L.Cmd;
	}
	SettleLeft = 0.0f;
	if (bHoldUntilDown)
	{
		Status += TEXT(" (the drive wheels are up: holding until they are down; the lifts are free)");
	}
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb crossing %s: %s"), *GetNameSafe(GetOwner()), bAborted ? TEXT("aborted") : TEXT("done"), *Status);
}

void URammsRammpGen1CurbController::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	// The debug view, after whatever this tick does (it returns from several places).
	ON_SCOPE_EXIT
	{
		TickDebugView(DeltaTime);
	};
	if (!Base)
	{
		return;
	}
	if (Stopped.bValid && Stopped.StoppedAt >= 0.0)
	{
		// A simulation reset since the crossing stopped (under the stop too: a person's stop stays through one): the robot
		// is back at its start, astride nothing.
		const double Now = Base->GetSimulationTime();
		if (Now >= 0.0 && Now < Stopped.StoppedAt - 1e-9)
		{
			Stopped = FStoppedCrossing();
			bTakeUpPending = false;
		}
	}
	if (Base->IsStopActive())
	{
		// The robot is stopped (its emergency stop, a power loss): no crossing, no hand-back, no curb assist.
		LastSimTime = -1.0;
		return;
	}
	if (Stopped.bValid && !IsCrossing() && !bStartPending && Body(Config.ChassisBody)
		&& FVector::Dist2D(BodyPos(Config.ChassisBody), Stopped.ChassisAt) > StoppedCrossingLeftCm)
	{
		// Driven off where its crossing stopped (backed off, by hand): no longer astride the curb, and not taken up.
		UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: driven off where the crossing stopped: it is not taken up"), *GetNameSafe(GetOwner()));
		Stopped = FStoppedCrossing();
	}
	if (!bModeActive)
	{
		if (bHubsUntilDown)
		{
			// Power came back with the drive wheels up: the front hubs stay held under the other mode until the
			// operator has the drive wheels down and carrying load.
			if (!DriveWheelsLoaded())
			{
				return;
			}
			bHubsUntilDown = false;
			HoldFrontHubs(false);
			// (Still astride the curb, the status says so; else nothing of the crossing before is told any more.)
			LastEnd = Stopped.bValid ? EEnd::Stopped : EEnd::None;
			Status = Stopped.bValid ? FString(TEXT("power lost")) : FString();
			StartRefusal.Reset(); // (a start refused for them being up)
			UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: the drive wheels are down: the front hubs are free again"), *GetNameSafe(GetOwner()));
		}
		StepAssist(DeltaTime); // another drive mode has the robot: curb assist watches for a curb to cross
		return;
	}
	// The backend's clock when it keeps one (a simulator behind real time is slower than the game); the game's
	// when it does not.
	float		 Dt = DeltaTime;
	const double Now = Base->GetSimulationTime();
	if (Now >= 0.0)
	{
		Dt = LastSimTime < 0.0 ? 0.0f : static_cast<float>(Now - LastSimTime);
		LastSimTime = Now;
		if (Dt < 0.0f)
		{
			if (IsCrossing())
			{
				Finish(true, TEXT("the simulation was reset"));
			}
			Stopped = FStoppedCrossing(); // back at its start: nothing stopped astride any more
			bTakeUpPending = false;
			return;
		}
	}
	Dt = FMath::Min(Dt, 0.1f);
	if (bStartPending)
	{
		bStartPending = false;
		Begin();
		return;
	}
	if (IsCrossing())
	{
		const RammsCurb::FSurfaceTraceBatch Batch(SurfaceTraceParams, GetOwner());
		Step(Dt);
		MeasureTick();
		if (Stopped.bValid && Stopped.bTakenUp && IsCrossing())
		{
			// A crossing taken up where it stopped, once it has gone on from there (a phase on, a lift moved, the robot
			// moved): what it was taken up from is no longer how the robot stands.
			bool bOn = Phase != Stopped.Phase || FVector::Dist2D(BodyPos(Config.ChassisBody), Stopped.ChassisAt) > TakeUpLeftCm;
			for (int32 i = 0; i < NumLifts && !bOn; ++i)
			{
				bOn = FMath::Abs(Lifts[i].Cmd - Stopped.HeldAt[i]) > 0.05f;
			}
			if (bOn)
			{
				Stopped = FStoppedCrossing();
			}
		}
		return;
	}
	// Stopped astride the curb by the robot's stop, this mode still holding the robot: curb assist takes the crossing up
	// when the rider pushes forward again, as it starts one from another mode.
	if (Stopped.bValid && Assist.bEnabled)
	{
		if (!AssistWatch.IsValid())
		{
			AssistWatch = MakePimpl<RammsCurb::FAssistWatch>();
		}
		FString TakeWhy;
		if (AssistWatch->Step(Assist, Stick, RiderForward(), Dt) && CanTakeUpStopped(TakeWhy))
		{
			FString Why;
			if (StartCrossing(Why))
			{
				return;
			}
			Status = StartRefusal = Why;
		}
	}
	// Nothing to run (finished, stopped, or the mode selected by hand): hand back, unless a crossing stopped with
	// the drive wheels up and they are not down yet.
	if (bHoldUntilDown && !DriveWheelsLoaded())
	{
		return;
	}
	if (bHoldUntilDown)
	{
		// Down and carrying load: what the status said it held for is over.
		Status.ReplaceInline(TEXT(" (the drive wheels are up: holding until they are down; the lifts are free)"), TEXT(""));
		StartRefusal.Reset(); // (a start refused for them being up)
	}
	bHoldUntilDown = false;
	// A crossing that faulted or stopped with the stick held forward: its forward is not handed on. Not carried across
	// by the selector (this mode reads it back as 0 from here), and not driven by the stick again until it has been
	// back to centre (RequireCentre, asked once the other mode has the robot: the bindings held off centre wait).
	// Without it the mode handed back to would drive on at the stick's full share, toward what stopped the crossing.
	const bool bCentre = bCentreOnHandBack;
	if (bCentre)
	{
		StickInput.X = 0.0;
	}
	// The lifts back to the robot's level assist first, where a crossing took them from it: the plane it was levelling
	// by comes back out of the lifts' commands (which the crossing has put back where it found them, the plane in
	// them), so the mode handed back to finds each lift at its own stance, and levelling goes on from where it stood.
	HandLiftsBackFromCrossing();
	if (!SelectMode(ReturnModeId))
	{
		bCentreOnHandBack = bCentre; // still this mode's robot: asked again when the hand-back is made
		if (!bHandBackWarned)
		{
			bHandBackWarned = true;
			UE_LOG(LogRammsRammpGen1Curb, Warning, TEXT("%s: the curb mode cannot hand back to '%s'"), *GetNameSafe(GetOwner()), *ReturnModeId.ToString());
		}
		return;
	}
	bCentreOnHandBack = false;
	if (bCentre)
	{
		if (URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this))
		{
			Surface->RequireCentre(RammsControlIds::Drive::Forward());
		}
		PhaseLog.Add(TEXT("        the stick held forward as the crossing stopped: drive.forward waits for it to come back to centre"));
		UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
	}
}

// --- the sequence --------------------------------------------------------------------------------

void URammsRammpGen1CurbController::Begin()
{
	if (bTakeUpPending)
	{
		// A crossing the robot's stop ended, asked for again where it stopped (StartCrossing): taken up as it stood.
		bTakeUpPending = false;
		FString Why;
		if (Stopped.bValid && CanTakeUpStopped(Why))
		{
			TakeUpStopped();
			return;
		}
		Finish(true, TEXT("the stopped crossing could not be taken up: ") + Why);
		return;
	}
	// A crossing begun afresh: one a stop ended before is not taken up any more, nor a touchdown it was in.
	Stopped = FStoppedCrossing();
	for (FBlendTouch& T : BlendTouch)
	{
		T = FBlendTouch();
	}
	if (!Meter.IsValid())
	{
		Meter = MakePimpl<RammsRammpGen1Curb::FCrossingMeter>();
	}
	Meter->Begin(SimNow());
	// Trying again where the last crossing stopped with nothing across (read before the retry is spent).
	const bool bRetry = RetryHere();
	bRetryable = false;
	bCentreOnHandBack = false;
	WaitWhy.Reset();
	HeldSeconds = StalledSeconds = FrontCreepCmS = 0.0f;
	bChassisSpeedValid = false;
	// Each lift taken over at its last command (a loaded servo sits short of it: re-commanded where it sags, it
	// would sag further), else where it stands (rad, cm).
	float LiftNow[NumLifts] = {};
	// A retry finds the lifts where the stopped attempt left them -- the chassis at the crossing height, the front omni
	// wheels perhaps raised -- which is not the stance the rider started in: it keeps the first attempt's starting
	// commands as what it goes back to. Only while every lift is still where that attempt left it (Finish folded the
	// rear's trim into its command, so each compares with its own): moved by hand since, or the robot driven off and
	// back in another stance, where they are now is the stance to return to.
	bool bRetryKeep = bRetry;
	for (int32 i = 0; i < NumLifts; ++i)
	{
		if (!Base->GetMotorCommand(Lifts[i].Motor, LiftNow[i]))
		{
			LiftNow[i] = Base->GetMotorValue(Lifts[i].Motor);
		}
		bRetryKeep = bRetryKeep && FMath::IsNearlyEqual(LiftNow[i], Lifts[i].Cmd, 1.0e-3f);
	}
	for (int32 i = 0; i < NumLifts; ++i)
	{
		FLift& L = Lifts[i];
		if (!bRetryKeep)
		{
			StartCmd[i] = LiftNow[i]; // where a finished crossing puts it back
		}
		L.Cmd = L.Goal = LiftNow[i];
		L.Rate = L.MaxRate;
	}
	bFrontUp = FrontOffGround();
	RearTrimRad = 0.0f;
	GroundPitchRad = 0.0f;
	for (float& Above : StandsAboveCm)
	{
		Above = 0.0f;
	}
	if (LeadingAlong(ESupport::Front) < 0.0f)
	{
		ReadGroundPitch(); // all of it on the near level
	}
	bLevel = true;
	bDriveWheelsUp = false;
	if (!StickGate.IsValid())
	{
		StickGate = MakePimpl<rammp::curb::StickGate>();
	}
	StickGate->reset();
	bStickPaused = bLegsMoved = bCancelling = false;
	StickWhy.Reset();
	CancelWhy.Reset();
	CrossingStatus = Status;
	SettleLeft = 0.0f;
	// The wheel radii divide the drive speeds (cm/s to rad/s); the editor's ClampMin does not stop a script or a
	// Blueprint setting 0.
	if (Config.DriveWheelRadiusCm <= 0.0f || Config.FrontOmniRadiusCm <= 0.0f)
	{
		Finish(true, TEXT("the curb config's wheel radii must be above 0"));
		return; // the lifts hold where they stand
	}
	// Rolling needs the powered front omni wheels: with the drive wheels up, nothing else keeps the robot moving.
	bBlended = Style == ERammsRammpGen1CurbStyle::Blended && bPowered;
	// Taken over on the move (curb assist starts a crossing while the rider drives at the curb), a crossing that rolls
	// carries on from the speed the robot has: braked here and started from rest, the drive wheels would lock at that
	// speed and the speed loops pull it to a stop, a hard jolt for the rider, only to roll on again. Under 2 cm/s it is
	// at rest, and begins as a crossing asked for at rest does. A stepped crossing taken over on the move is slowed to
	// rest at what the robot stops at (CommitStopDecelCmS2) as it levels, rather than braked at once (the brakes stop it
	// in a fraction of a second, the rider pitched forward and the chassis rocked back, then rolled back), and steps on
	// once at rest and level (SteppedSlowCmS).
	const float ForwardCmS = ForwardSpeedCmS();
	const float SeedCmS = bBlended && ForwardCmS > 2.0f ? ForwardCmS : 0.0f;
	bSteppedSlowing = !bBlended && ForwardCmS > 2.0f && CVarRammpGen1CurbRollThrough.GetValueOnGameThread() != 0;
	SteppedSlowCmS = bSteppedSlowing ? ForwardCmS : 0.0f;
	if (SeedCmS > 0.0f || bSteppedSlowing)
	{
		// Nothing braked or commanded: RollAt (or the stepped slowdown) commands every wheel on the first step.
		DriveCmS = 0.0f;
		bDriveWheels = bDriveFront = bFrontHubsHeld = bDriveApproach = false;
	}
	else
	{
		HoldWheels();
	}
	PhaseLog.Reset();
	if (bRetryKeep)
	{
		PhaseLog.Add(TEXT("        a retry: the lifts go back to where the first attempt found them"));
	}
	if (bFrontUp)
	{
		PhaseLog.Add(TEXT("        the front omni wheels start up: they stay up until they go down over the edge"));
	}
	if (SeedCmS > 0.0f)
	{
		PhaseLog.Add(FString::Printf(TEXT("        taken over at %.0f cm/s: it rolls on from that speed"), SeedCmS));
	}
	if (bSteppedSlowing)
	{
		PhaseLog.Add(FString::Printf(TEXT("        taken over at %.0f cm/s: slowed to rest at %.0f cm/s^2 as it levels"), SteppedSlowCmS,
			CommitStopDecelCmS2 > 0.0f ? CommitStopDecelCmS2 : 3.0f * Config.BlendAccelCmS2));
	}
	StowArm();
	if (Style == ERammsRammpGen1CurbStyle::Blended && !bPowered)
	{
		PhaseLog.Add(TEXT("        rolling needs the powered front omni wheels: this crossing stops and steps"));
	}
	if (bBlended)
	{
		BeginBlended(SeedCmS);
		return;
	}
	EnterPhase(ERammsRammpGen1CurbPhase::Level);
}

void URammsRammpGen1CurbController::StowArm()
{
	// The rear-lift rule's mass model has the arm stowed. Where the robot has an arm on its control surface, it is
	// stowed (arm.stow) as the crossing starts and its rate axes (arm.*) held at rest under this controller's source
	// until the end, so no operator input moves it in between.
	ArmAxes.Reset();
	URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this);
	if (!Surface)
	{
		return;
	}
	bool bStow = false;
	for (const FRammsControlAxis& Axis : Surface->DescribeControlSurface().Axes)
	{
		if (!Axis.Id.ToString().StartsWith(TEXT("arm.")))
		{
			continue;
		}
		if (Axis.Kind == ERammsControlKind::Continuous && !Axis.bReadOnly)
		{
			ArmAxes.Add(Axis.Id);
		}
		bStow |= Axis.Id == FName("arm.stow");
	}
	// The robot's own commands (the Internal calls): not an Autonomy client being there, so they keep no client's
	// commands alive, and the drive deadman does not watch them -- the hold on the arm lapses on its own once the
	// crossing stops renewing it (HoldArm, every step).
	if (bStow && Surface->TriggerControlInternal(FName("arm.stow"), ERammsControlSource::Autonomy))
	{
		PhaseLog.Add(TEXT("        the arm stowed for the crossing"));
	}
	HoldArm();
}

void URammsRammpGen1CurbController::HoldArm()
{
	if (ArmAxes.Num() == 0)
	{
		return;
	}
	if (URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this))
	{
		for (const FName Id : ArmAxes)
		{
			Surface->SetControlInternal(Id, 0.0f, ERammsControlSource::Autonomy);
		}
	}
}

void URammsRammpGen1CurbController::EnterPhase(ERammsRammpGen1CurbPhase Next)
{
	const float H = CrossingHeightCm, Hs = FMath::Abs(StepCm), Lift = Hs + Config.ClearanceCm - H;
	PhaseLog.Add(FString::Printf(TEXT("%.1fs %s -> %s (pitch %+.1f deg)"), Base ? Base->GetSimulationTime() : 0.0, *RammpGen1CurbPhaseName(Phase),
		*RammpGen1CurbPhaseName(Next), FMath::RadiansToDegrees(PitchRad())));
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
	Phase = Next;
	PhaseSeconds = 0.0f;
	PhaseValue = 0.0f;
	TouchStage = 0;
	FrontCreepCmS = 0.0f;
	bool bOk = true;
	switch (Next)
	{
		case ERammsRammpGen1CurbPhase::Level:
		{
			// Climbing, every support on the road holds the chassis H up; descending, on the upper level, H - step.
			// Front omni wheels that started up stay up, rather than being set down only to be lifted again at the
			// curb: where they are, or higher if the crossing needs it -- climbing, clear of the curb's top; descending,
			// of the upper level.
			const float B = bClimb ? -H : Hs - H;
			// (Tried again with them on the curb already: they stand on its top, not on the road.)
			const float Front = bFrontUp						 ? FMath::Max(HeightNow(ESupport::Front), bClimb ? Lift : B + Config.ClearanceCm)
				: bClimb && LaggingAlong(ESupport::Front) > 0.0f ? Hs - H
																 : B;
			bOk = StartHeights({ { ESupport::Drive, B }, { ESupport::Front, Front }, { ESupport::Rear, B } }, 0.5f);
			break;
		}
		case ERammsRammpGen1CurbPhase::Approach:
			DriveAt(Config.ApproachSpeedCmS, true, false, /*bApproach=*/true);
			break;
		case ERammsRammpGen1CurbPhase::FrontUp:
			bOk = StartHeights({ { ESupport::Front, Lift } }, 0.5f);
			break;
		case ERammsRammpGen1CurbPhase::ToEdge:
			DriveAt(Config.CreepSpeedCmS, true, false);
			break;
		case ERammsRammpGen1CurbPhase::FrontDown:
			StartTouchdown(ESupport::Front, FarZ);
			break;
		case ERammsRammpGen1CurbPhase::DriveUp:
			bDriveWheelsUp = true; // until their touchdown is done
			// The front omni wheels' hubs hold the robot from here: braked, the drive wheels grip the road as their
			// arms swing them up and push the chassis back, and once they are off it nothing else stops it rolling.
			HoldWheels(true);
			bOk = StartHeights({ { ESupport::Drive, Lift } }, 0.5f);
			break;
		case ERammsRammpGen1CurbPhase::DriveOver:
		{
			const float Past = bClimb ? 0.65f * Config.DriveWheelRadiusCm : Config.DriveWheelRadiusCm + Config.LandMarginCm;
			PhaseValue = Past;
			if (bPowered)
			{
				// The front omni wheels pull the robot forward while the translators bring the drive wheels aft.
				StartMove({ { TranslatorL, Config.AftCm }, { TranslatorR, Config.AftCm } }, 0.0f);
			}
			else
			{
				const float To = FMath::Min(TranslatorReachCm(), Lifts[TranslatorL].Cmd + (Past - LaggingAlong(ESupport::Drive)));
				StartMove({ { TranslatorL, To }, { TranslatorR, To } }, 0.5f);
			}
			break;
		}
		case ERammsRammpGen1CurbPhase::DriveDown:
			// (Held by the front omni wheels' hubs until the drive wheels carry load: they are let go in the next phase.)
			HoldWheels(true);
			StartTouchdown(ESupport::Drive, FarZ);
			break;
		case ERammsRammpGen1CurbPhase::PullAft:
			HoldWheels(); // braked and loaded, the drive wheels hold: the chassis moves over them
			StartMove({ { TranslatorL, Config.AftCm }, { TranslatorR, Config.AftCm } }, 1.0f);
			break;
		case ERammsRammpGen1CurbPhase::RearUp:
		{
			// The rule, before the rear omni wheels come up: each drive wheel past the edge, over the far level and
			// down on it.
			FString Why;
			bool	bAbove = false;
			if (!CheckRearLift(Why, bAbove))
			{
				Finish(true, TEXT("rear-lift rule not met: ") + Why);
				return;
			}
			// The rear leaves the ground: its trim goes into its command.
			StopLevelling();
			bOk = StartHeights({ { ESupport::Rear, Lift } }, 0.5f);
			break;
		}
		case ERammsRammpGen1CurbPhase::RearOver:
			DriveAt(Config.CreepSpeedCmS, true, bPowered);
			break;
		case ERammsRammpGen1CurbPhase::Lower:
		{
			// Past the edge, everything under the frame is over the road: down on the drive and front wheels, so the
			// sprung rear, which reaches least, has less to reach.
			const float Drop = 0.5f * H;
			bOk = StartHeights({ { ESupport::Drive, HeightNow(ESupport::Drive) + Drop }, { ESupport::Front, HeightNow(ESupport::Front) + Drop } }, 0.5f);
			break;
		}
		case ERammsRammpGen1CurbPhase::RearDown:
			StartTouchdown(ESupport::Rear, FarZ);
			break;
		case ERammsRammpGen1CurbPhase::ClearEdge:
			DriveAt(Config.CreepSpeedCmS, true, bPowered);
			break;
		case ERammsRammpGen1CurbPhase::Recentre:
			// The translators back where they started while the drive wheels roll at the plates' speed: the chassis
			// stays put.
			StartMove({ { TranslatorL, StartCmd[TranslatorL] }, { TranslatorR, StartCmd[TranslatorR] } }, 0.0f);
			break;
		case ERammsRammpGen1CurbPhase::Restore:
			// Every lift back where the crossing found it. The rear's levelling trim goes into its command and out with
			// this move, so the rear ends at its own starting angle and the chassis at the pitch it started with.
			HoldWheels();
			StopLevelling();
			StartMove({ { ElevatorL, StartCmd[ElevatorL] }, { ElevatorR, StartCmd[ElevatorR] }, { FrontArmLift, StartCmd[FrontArmLift] },
						  { RearLiftLift, StartCmd[RearLiftLift] } },
				1.5f);
			break;
		default:
			break;
	}
	if (!bOk)
	{
		Finish(true, Status);
	}
}

void URammsRammpGen1CurbController::Step(float Dt)
{
	HoldArm();
	// The rider's stick (Stick): held forward, the crossing goes on; let go or pushed any other way, it pauses where it
	// is, the clock stopped; before any wheel has lifted for the curb, held back it cancels. A cancelled crossing's
	// lifts go back without it.
	bool bPaused = false;
	if (!bCancelling && !StepStick(Dt, bPaused))
	{
		return; // cancelled
	}
	if (bPaused)
	{
		if (!bStickPaused)
		{
			PauseCrossing();
		}
		StepLifts(0.0f); // every lift held where it is
		StepSlowing(Dt); // (let go on the move: slowed to rest)
		// Stopped by the rider, not held by anything: no stall, no wait.
		bChassisSpeedValid = false;
		StalledSeconds = HeldSeconds = 0.0f;
		return;
	}
	if (bStickPaused)
	{
		ResumeCrossing();
	}
	bLegsMoved = true;
	PhaseSeconds += Dt;
	StepLifts(Dt);
	if (!WatchStall(Dt))
	{
		return;
	}
	if (bBlended && !bCancelling) // a cancelled crossing's lifts go back as a stepped one's do (Restore)
	{
		StepBlended(Dt);
		return;
	}

	// Taken over on the move: slowed to rest, then held, as a stepped crossing holds its wheels while it levels.
	StepSlowing(Dt);

	// Driving: the drive wheels (and the powered front omni wheels) at the speed asked; nothing else commanded.
	if (!FMath::IsNearlyZero(DriveCmS))
	{
		if (bDriveWheels)
		{
			const float W = DriveCmS / Config.DriveWheelRadiusCm;
			Base->SetMotorVelocityCommand(Config.DriveLeft, W);
			Base->SetMotorVelocityCommand(Config.DriveRight, W);
		}
		if (bDriveFront && bPowered)
		{
			const float W = DriveCmS / Config.FrontOmniRadiusCm;
			Base->SetMotorVelocityCommand(Config.FrontOmniLeft, W);
			Base->SetMotorVelocityCommand(Config.FrontOmniRight, W);
		}
	}

	const float Hs = FMath::Abs(StepCm);
	const auto	Arrive = [this](bool bThere, ERammsRammpGen1CurbPhase Next) {
		 // A drive to a mark: stop there, settle, then the next phase.
		 if (PhaseValue == 0.0f && bThere)
		 {
			 HoldWheels();
			 SettleLeft = 0.8f;
			 PhaseValue = 1.0f;
		 }
		 if (PhaseValue != 0.0f && !Moving())
		 {
			 EnterPhase(Next);
		 }
	};
	const auto RearGuard = [this]() {
		// While the chassis is pulled forward the rear omni wheels must stay clear of the curb.
		const float Near = LeadingAlong(ESupport::Rear) + (bClimb ? Config.RearOmniRadiusCm + 2.0f : 3.0f);
		if (Near > 0.0f)
		{
			Finish(true, TEXT("the rear omni wheels reached the curb while the chassis was pulled forward"));
			return false;
		}
		return true;
	};
	const float TimeLimit = 60.0f;
	if (PhaseSeconds > TimeLimit)
	{
		Finish(true, FString::Printf(TEXT("%s did not finish in %.0f s"), *RammpGen1CurbPhaseName(Phase), TimeLimit));
		return;
	}

	switch (Phase)
	{
		case ERammsRammpGen1CurbPhase::Level:
			if (!Moving() && !bSteppedSlowing)
			{
				EnterPhase(ERammsRammpGen1CurbPhase::Approach);
			}
			break;
		case ERammsRammpGen1CurbPhase::Approach:
			// Climbing: until the front omni wheels are 5 cm short of the face; descending: the drive wheels 7 cm short of the edge.
			if (bClimb)
			{
				const bool bAtFace = LeadingAlong(ESupport::Front) + Config.FrontOmniRadiusCm >= -5.0f;
				if (!bFrontUp)
				{
					Arrive(bAtFace, ERammsRammpGen1CurbPhase::FrontUp);
				}
				else if (bAtFace)
				{
					EnterPhase(ERammsRammpGen1CurbPhase::ToEdge); // already up: on at the creep, without a stop
				}
			}
			else
			{
				Arrive(LeadingAlong(ESupport::Drive) >= -7.0f, ERammsRammpGen1CurbPhase::FrontDown);
			}
			break;
		case ERammsRammpGen1CurbPhase::FrontUp:
			if (!Moving() && !RaisedFurther(ESupport::Front))
			{
				EnterPhase(ERammsRammpGen1CurbPhase::ToEdge);
			}
			break;
		case ERammsRammpGen1CurbPhase::ToEdge:
			Arrive(LeadingAlong(ESupport::Drive) + Config.DriveWheelRadiusCm >= -3.0f, ERammsRammpGen1CurbPhase::FrontDown);
			break;
		case ERammsRammpGen1CurbPhase::FrontDown:
			if (StepTouchdown(Dt))
			{
				EnterPhase(ERammsRammpGen1CurbPhase::DriveUp);
			}
			break;
		case ERammsRammpGen1CurbPhase::DriveUp:
			if (!Moving() && !RaisedFurther(ESupport::Drive))
			{
				EnterPhase(ERammsRammpGen1CurbPhase::DriveOver);
			}
			break;
		case ERammsRammpGen1CurbPhase::DriveOver:
			if (bPowered)
			{
				if (!RearGuard())
				{
					return;
				}
				// The front omni wheels' speed, commanded here: forward until the drive wheels are at their mark,
				// then held at zero (left to freewheel, the robot would coast on: nothing else holds it with the
				// drive wheels up). Stopped there with the translators aft, it settles, then the drive wheels go down.
				const bool	bThere = LaggingAlong(ESupport::Drive) >= PhaseValue;
				const float W = bThere ? 0.0f : Config.CreepSpeedCmS / Config.FrontOmniRadiusCm;
				FrontCreepCmS = bThere ? 0.0f : Config.CreepSpeedCmS;
				Base->SetMotorVelocityCommand(Config.FrontOmniLeft, W);
				Base->SetMotorVelocityCommand(Config.FrontOmniRight, W);
				if (!bThere)
				{
					KeepClear(ESupport::Drive);
				}
				if (TouchStage == 0 && bThere && !Moving())
				{
					TouchStage = 1;
					SettleLeft = 0.8f;
				}
				else if (TouchStage == 1 && !Moving())
				{
					EnterPhase(ERammsRammpGen1CurbPhase::DriveDown);
				}
			}
			else if (!Moving())
			{
				// The translators carried the drive wheels over: down once both hubs are at the mark. Short of it
				// (the chassis gave as they moved), on by the shortfall, as far as the translators reach.
				const float Short = PhaseValue - LaggingAlong(ESupport::Drive);
				const float Reach = TranslatorReachCm();
				if (Short <= 0.5f)
				{
					EnterPhase(ERammsRammpGen1CurbPhase::DriveDown);
				}
				else if (Lifts[TranslatorL].Cmd >= Reach - 0.01f)
				{
					Finish(true, FString::Printf(TEXT("the translators' reach leaves the drive wheels %.1f cm short of their mark"), Short));
				}
				else
				{
					const float To = FMath::Min(Reach, Lifts[TranslatorL].Cmd + Short);
					StartMove({ { TranslatorL, To }, { TranslatorR, To } }, 0.5f);
				}
			}
			break;
		case ERammsRammpGen1CurbPhase::DriveDown:
			if (StepTouchdown(Dt))
			{
				bDriveWheelsUp = false;
				EnterPhase(bPowered ? ERammsRammpGen1CurbPhase::RearUp : ERammsRammpGen1CurbPhase::PullAft);
			}
			break;
		case ERammsRammpGen1CurbPhase::PullAft:
			if (!RearGuard())
			{
				return;
			}
			if (!Moving())
			{
				EnterPhase(ERammsRammpGen1CurbPhase::RearUp);
			}
			break;
		case ERammsRammpGen1CurbPhase::RearUp:
			if (!Moving() && !RaisedFurther(ESupport::Rear))
			{
				EnterPhase(ERammsRammpGen1CurbPhase::RearOver);
			}
			break;
		case ERammsRammpGen1CurbPhase::RearOver:
			if (PhaseValue == 0.0f) // (not once it has come to its mark and settles)
			{
				KeepClear(ESupport::Rear);
			}
			Arrive(LaggingAlong(ESupport::Rear) - Config.RearOmniRadiusCm >= 3.0f, bClimb ? ERammsRammpGen1CurbPhase::RearDown : ERammsRammpGen1CurbPhase::Lower);
			break;
		case ERammsRammpGen1CurbPhase::Lower:
		{
			// Lowering on the braked drive wheels swings them on their arms, which can roll the robot back: if a rear
			// omni wheel came back over the edge, creep on until both are past it again, braked and settled there,
			// before setting them down. PhaseValue: 0 lowering or creeping, 1 settling where they were past.
			const bool bPast = LaggingAlong(ESupport::Rear) - Config.RearOmniRadiusCm >= 3.0f;
			if (Moving())
			{
				break;
			}
			if (PhaseValue == 0.0f)
			{
				if (bPast)
				{
					HoldWheels();
					SettleLeft = 0.8f;
					PhaseValue = 1.0f;
				}
				else if (FMath::IsNearlyZero(DriveCmS))
				{
					DriveAt(Config.CreepSpeedCmS, true, bPowered);
				}
				break;
			}
			if (!bPast)
			{
				PhaseValue = 0.0f; // rolled back while settling: creep on again
				break;
			}
			EnterPhase(ERammsRammpGen1CurbPhase::RearDown);
			break;
		}
		case ERammsRammpGen1CurbPhase::RearDown:
			if (StepTouchdown(Dt))
			{
				Meter->MarkRearDown(SimNow());
				bLevel = true;
				ReadGroundPitch(); // all of it on the far level
				EnterPhase(bClimb ? ERammsRammpGen1CurbPhase::Recentre : ERammsRammpGen1CurbPhase::ClearEdge);
			}
			break;
		case ERammsRammpGen1CurbPhase::ClearEdge:
			Arrive(LaggingAlong(ESupport::Rear) - Config.RearOmniRadiusCm >= 15.0f, ERammsRammpGen1CurbPhase::Recentre);
			break;
		case ERammsRammpGen1CurbPhase::Recentre:
		{
			const FLift& T = Lifts[TranslatorL];
			const float	 PlateCmS = FMath::IsNearlyEqual(T.Cmd, T.Goal) ? 0.0f : FMath::Sign(T.Goal - T.Cmd) * T.Rate;
			if (FMath::IsNearlyZero(PlateCmS))
			{
				if (!FMath::IsNearlyZero(DriveCmS))
				{
					HoldWheels();
				}
			}
			else if (!FMath::IsNearlyEqual(DriveCmS, PlateCmS))
			{
				// The chassis is to stay put while the drive wheels roll under it: the front omni wheels' hubs hold it, or
				// what the plates and the wheels differ by has it creep -- on a grade, off down it.
				DriveAt(PlateCmS, true, false);
				HoldFrontHubs(true);
			}
			if (!Moving())
			{
				EnterPhase(ERammsRammpGen1CurbPhase::Restore);
			}
			break;
		}
		case ERammsRammpGen1CurbPhase::Restore:
			if (!Moving())
			{
				if (bCancelling)
				{
					Finish(true, TEXT("cancelled: ") + CancelWhy);
				}
				else
				{
					Finish(false, FString::Printf(TEXT("crossed %s %.1f cm"), bClimb ? TEXT("up") : TEXT("down"), Hs));
				}
			}
			break;
		default:
			break;
	}
}

// --- the rolling crossing (Style Blended) ---------------------------------------------------------

void URammsRammpGen1CurbController::BeginBlended(float SeedCmS)
{
	const float H = CrossingHeightCm, Hs = FMath::Abs(StepCm), Lift = Hs + Config.ClearanceCm - H;
	const float B = bClimb ? -H : Hs - H;
	// As the stepped crossing levels, but on the way: front omni wheels that started up stay up, at least as high as the
	// crossing needs. Climbing, ones that started down go up for it now: it rides its drive and rear wheels to the curb,
	// as in the outdoor stance.
	const float Front = bClimb ? (bFrontUp ? FMath::Max(HeightNow(ESupport::Front), Lift) : Lift)
							   : (bFrontUp ? FMath::Max(HeightNow(ESupport::Front), B + Config.ClearanceCm) : B);
	for (EPair& P : PairState)
	{
		P = EPair::Near;
	}
	for (FBlendTouch& T : BlendTouch)
	{
		T = FBlendTouch();
	}
	bRaised = bDriveFree = bPressed = false;
	BlendEnd = 0;
	BlendWantCmS = BlendFrontNearCm = 0.0f;
	// From the speed it was taken over at (0 from rest). Begun on the move it may be well above what the speed law asks
	// this close to the curb: until it first is not, it slows more firmly than a crossing otherwise changes speed
	// (StepBlended).
	BlendV = SeedCmS;
	bBlendSeeded = bBlendOnTheMove = SeedCmS > 2.0f;
	BlendBrakeCmS2 = CommitStopDecelCmS2 > 0.0f ? CommitStopDecelCmS2 : 3.0f * Config.BlendAccelCmS2;
	BlendSpeed = EBlendSpeed::Starting;
	BlendStop = FBlendStop();
	BlendFrontAt = BlendRearOn = -1.0;
	NoteBlended(ERammsRammpGen1CurbPhase::Level, TEXT("rolling: to the crossing height on the way"));
	if (!StartHeights({ { ESupport::Drive, B }, { ESupport::Front, Front }, { ESupport::Rear, B } }, 0.0f))
	{
		Finish(true, Status);
	}
}

void URammsRammpGen1CurbController::NoteBlended(ERammsRammpGen1CurbPhase Display, const FString& What)
{
	PhaseLog.Add(FString::Printf(TEXT("%.1fs %s [%s] (pitch %+.1f deg, %.0f cm/s)"), Base ? Base->GetSimulationTime() : 0.0, *What,
		*RammpGen1CurbPhaseName(Display), FMath::RadiansToDegrees(PitchRad()), BlendV));
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
	if (Display != Phase)
	{
		Phase = Display;
		PhaseSeconds = 0.0f;
	}
}

void URammsRammpGen1CurbController::StepBlended(float Dt)
{
	using EPhase = ERammsRammpGen1CurbPhase;
	const float TimeLimit = 60.0f;
	if (PhaseSeconds > TimeLimit)
	{
		Finish(true, FString::Printf(TEXT("%s did not finish in %.0f s (rolling)"), *RammpGen1CurbPhaseName(Phase), TimeLimit));
		return;
	}
	const float H = CrossingHeightCm, Hs = FMath::Abs(StepCm), Lift = Hs + Config.ClearanceCm - H;
	const float UpperZ = FMath::Max(NearZ, FarZ);
	const float RD = Config.DriveWheelRadiusCm, RF = Config.FrontOmniRadiusCm, RR = Config.RearOmniRadiusCm;
	EPair&		PD = PairState[static_cast<int32>(ESupport::Drive)];
	EPair&		PF = PairState[static_cast<int32>(ESupport::Front)];
	EPair&		PR = PairState[static_cast<int32>(ESupport::Rear)];

	bool bTouched[3] = { false, false, false };
	for (int32 i = 0; i < 3; ++i)
	{
		bTouched[i] = StepBlendTouch(static_cast<ESupport>(i));
		if (!IsCrossing())
		{
			return;
		}
	}
	const bool bDriveTouched = bTouched[static_cast<int32>(ESupport::Drive)], bFrontTouched = bTouched[static_cast<int32>(ESupport::Front)],
			   bRearTouched = bTouched[static_cast<int32>(ESupport::Rear)];
	const auto TranslatorsAt = [this](float L, float R) {
		return FMath::IsNearlyEqual(Lifts[TranslatorL].Cmd, L, 1.0e-3f) && FMath::IsNearlyEqual(Lifts[TranslatorR].Cmd, R, 1.0e-3f);
	};

	if (!bRaised && !Moving())
	{
		bRaised = true;
		NoteBlended(EPhase::Approach, TEXT("at the crossing height, rolling on"));
	}
	const float FrontLead = LeadingAlong(ESupport::Front) + RF; // the front omni wheels' foremost point past the edge
	if (BlendFrontAt < 0.0 && FrontLead >= 0.0f)
	{
		BlendFrontAt = Base->GetSimulationTime();
		NoteBlended(EPhase::ToEdge, bClimb ? TEXT("front omni wheels at the curb face") : TEXT("front omni wheels at the edge"));
	}

	// Each pair as it reaches the edge.
	if (bClimb)
	{
		// The front omni wheels: up (they may start up); down on the curb once far enough over it that their tyres pass
		// its corner (RammpGen1CurbFrontLandCornerCm).
		if (PF == EPair::Near && LowGap(ESupport::Front, FarZ) >= Config.BlendClearCm)
		{
			PF = EPair::Up;
		}
		if (PF == EPair::Up && LaggingAlong(ESupport::Front) >= RammsRammpGen1Curb::LandHubPastCm(RF, RammpGen1CurbFrontLandCornerCm))
		{
			if (!StartBlendTouch(ESupport::Front, FarZ))
			{
				return; // it could not start, and the crossing has ended: nothing below may take it up again
			}
			PF = EPair::Lowering;
			NoteBlended(EPhase::FrontDown, TEXT("front omni wheels over the curb: down on it"));
		}
		if (bFrontTouched)
		{
			PF = EPair::Far;
			NoteBlended(Phase, TEXT("front omni wheels on the curb"));
		}
		// The drive wheels: up as they near the face, freewheeling (braked, they would grip the road as their arms
		// swing them up and push the chassis back); the powered front omni wheels roll it on. Down once over the curb.
		if (PD == EPair::Near && PF == EPair::Far && LeadingAlong(ESupport::Drive) + RD >= -Config.BlendLeadUpCm)
		{
			bDriveFree = bDriveWheelsUp = true;
			if (!StartHeights({ { ESupport::Drive, Lift } }, 0.0f))
			{
				Finish(true, Status);
				return;
			}
			PD = EPair::Lifting;
			NoteBlended(EPhase::DriveUp, TEXT("drive wheels up"));
		}
		if (PD == EPair::Lifting && LowGap(ESupport::Drive, UpperZ) >= Config.BlendClearCm)
		{
			PD = EPair::Up;
			NoteBlended(Phase, TEXT("drive wheels clear of the curb"));
		}
		if (PD == EPair::Up && LaggingAlong(ESupport::Drive) >= 0.65f * RD)
		{
			bDriveFree = false; // spinning at its speed, they meet the curb at it
			if (!StartBlendTouch(ESupport::Drive, FarZ))
			{
				return; // it could not start, and the crossing has ended: nothing below may take it up again
			}
			PD = EPair::Lowering;
			NoteBlended(EPhase::DriveDown, TEXT("drive wheels over the curb: down on it"));
		}
	}
	else
	{
		// The front omni wheels: down to the road once wholly past the edge.
		if (PF == EPair::Near && bRaised && LaggingAlong(ESupport::Front) - RF >= 2.0f)
		{
			if (!StartBlendTouch(ESupport::Front, FarZ))
			{
				return; // it could not start, and the crossing has ended: nothing below may take it up again
			}
			PF = EPair::Lowering;
			NoteBlended(EPhase::FrontDown, TEXT("front omni wheels past the edge: down to the road"));
		}
		if (bFrontTouched)
		{
			PF = EPair::Far;
			NoteBlended(Phase, TEXT("front omni wheels on the road"));
		}
		// The drive wheels: up off the upper level as they near the edge, freewheeling; down as they roll off it,
		// starting early enough that they land where their swing arms and motors, trailing them, clear it.
		if (PD == EPair::Near && PF == EPair::Far && LeadingAlong(ESupport::Drive) >= -Config.BlendLeadDownCm)
		{
			bDriveFree = bDriveWheelsUp = true;
			if (!StartHeights({ { ESupport::Drive, Lift } }, 0.0f))
			{
				Finish(true, Status);
				return;
			}
			PD = EPair::Lifting;
			NoteBlended(EPhase::DriveUp, TEXT("drive wheels up off the upper level"));
		}
		if (PD == EPair::Lifting && LowGap(ESupport::Drive, UpperZ) >= Config.BlendClearCm)
		{
			PD = EPair::Up;
			NoteBlended(Phase, TEXT("drive wheels clear of the upper level"));
		}
		const float Lag = LaggingAlong(ESupport::Drive);
		if (PD == EPair::Up && Lag >= 0.3f * RD && Lag + BlendV * TimeToTouch(ESupport::Drive, FarZ) >= RD + Config.LandMarginCm)
		{
			bDriveFree = false;
			if (!StartBlendTouch(ESupport::Drive, FarZ))
			{
				return; // it could not start, and the crossing has ended: nothing below may take it up again
			}
			PD = EPair::Lowering;
			NoteBlended(EPhase::DriveDown, TEXT("drive wheels rolling off the edge: down to the road"));
		}
	}
	if (bDriveTouched)
	{
		if (PD == EPair::Pressing)
		{
			NoteBlended(Phase, TEXT("drive wheels down on the far level again"));
		}
		else
		{
			// Down: the translators draw them aft as it rolls on to the rear's step.
			bDriveWheelsUp = false;
			StartMove({ { TranslatorL, Config.AftCm }, { TranslatorR, Config.AftCm } }, 0.0f);
			NoteBlended(EPhase::PullAft, bClimb ? TEXT("drive wheels on the curb: translators aft (rolling)") : TEXT("drive wheels on the road: translators aft (rolling)"));
		}
		PD = EPair::Far;
	}
	// The rear omni wheels: up once the rule holds; down once past the edge (descending, the chassis down on the drive
	// and front wheels with them: the sprung rear reaches least).
	if (PR == EPair::Near && PD == EPair::Far && TranslatorsAt(Config.AftCm, Config.AftCm))
	{
		RearGateBlended(Lift);
		if (!IsCrossing())
		{
			return;
		}
	}
	if (PR == EPair::Lifting && LowGap(ESupport::Rear, UpperZ) >= Config.BlendClearCm)
	{
		PR = EPair::Up;
		NoteBlended(Phase, bClimb ? TEXT("rear omni wheels clear of the curb") : TEXT("rear omni wheels clear of the upper level"));
	}
	if (PD == EPair::Lifting && !Moving())
	{
		RaisedFurther(ESupport::Drive);
	}
	if (PR == EPair::Lifting && !Moving())
	{
		// The move has ended with the pair short of clear: the loaded lifts have sagged (a heavy rider). On up by what is
		// wanting, and with the rear at the end of its travel, the chassis up on the drive wheels. (Neither left to give,
		// it is held short of the edge, and faults for it: WaitSeconds.)
		const float Short = Config.BlendClearCm + 0.3f - LowGap(ESupport::Rear, UpperZ);
		const float Top = RammpGen1CurbTable(Config.RearTable).MaxHeight() - 0.02f;
		const float RearCmd = CmdHeight(ESupport::Rear), DriveCmd = CmdHeight(ESupport::Drive);
		if (RearCmd < Top - 0.05f)
		{
			StartHeights({ { ESupport::Rear, FMath::Min(Top, RearCmd + Short) } }, 0.2f);
		}
		else if (DriveCmd > BlendTouch[static_cast<int32>(ESupport::Drive)].PlanCm - 4.0f)
		{
			StartHeights({ { ESupport::Drive, DriveCmd - 0.3f } }, 0.2f);
		}
	}
	if (PR == EPair::Up && LaggingAlong(ESupport::Rear) - RR >= 3.0f)
	{
		if (!bClimb && !StartHeights({ { ESupport::Drive, HeightNow(ESupport::Drive) + 0.5f * H }, { ESupport::Front, HeightNow(ESupport::Front) + 0.5f * H } }, 0.0f))
		{
			Finish(true, Status);
			return;
		}
		if (!StartBlendTouch(ESupport::Rear, FarZ))
		{
			return; // it could not start, and the crossing has ended: nothing below may take it up again
		}
		PR = EPair::Lowering;
		NoteBlended(EPhase::RearDown, bClimb ? TEXT("rear omni wheels over the curb: down on it") : TEXT("rear omni wheels past the edge: down, the chassis down"));
	}
	if (bRearTouched)
	{
		PR = EPair::Far;
		bLevel = true;
		ReadGroundPitch(); // all of it on the far level
		BlendRearOn = Base->GetSimulationTime();
		Meter->MarkRearDown(SimNow());
		BlendEnd = 1;
		StartMove({ { TranslatorL, StartCmd[TranslatorL] }, { TranslatorR, StartCmd[TranslatorR] } }, 0.0f);
		NoteBlended(EPhase::Recentre, TEXT("rear omni wheels down: translators back (rolling)"));
	}
	// Rolling on: the translators back, the rear trimmed level; then every lift back where the crossing found it (the
	// front arm and elevators moved there while the rear is still at its crossing height tip the chassis); then it stops.
	if (BlendEnd == 1 && TranslatorsAt(StartCmd[TranslatorL], StartCmd[TranslatorR]))
	{
		StopLevelling();
		StartMove({ { ElevatorL, StartCmd[ElevatorL] }, { ElevatorR, StartCmd[ElevatorR] }, { FrontArmLift, StartCmd[FrontArmLift] },
					  { RearLiftLift, StartCmd[RearLiftLift] } },
			0.0f);
		BlendEnd = 2;
		NoteBlended(EPhase::Restore, TEXT("translators back: the lifts to the starting pose (rolling)"));
	}
	else if (BlendEnd == 2 && !Moving())
	{
		BlendEnd = 3;
		NoteBlended(Phase, TEXT("in the starting pose: stopping"));
	}

	// Its speed: the crawl (faster on the approach), held short of the edge for a pair reaching it that is not up off
	// the level it is leaving, and short of the curb until the chassis is at its crossing height.
	const float FrontNear = -FrontLead;
	const bool	bApproach = FrontNear > Config.BlendNearCm;
	const float Cruise = bApproach ? Config.ApproachSpeedCmS : Config.CrawlSpeedCmS;
	float		Want = Cruise;
	// The stop that slows it most, if one does (nothing put in words here: BlendStopWords, when asked), and whether it
	// holds it there.
	FBlendStop Lowest;
	bool	   bHeld = false;
	// Begun on the move and still faster than the law asks: also braked to rest short of each stop at what the robot
	// stopped at as it was started, allowing for the chassis running on behind its command (the law's own caps are
	// gentler than the robot's braking, and its speed changes no faster than three times BlendAccelCmS2: from a drive
	// mode's top speed that ran the front omni wheels into the curb's face before they were up, and the drive wheels off
	// its edge before the front omni wheels were down). The stop for the crossing height too: going down, a robot that
	// ran past it reached the edge with the chassis still high, and the front omni wheels could not reach the road. Its
	// own speed, tick to tick, or what it is told if more.
	float		BrakeCap = TNumericLimits<float>::Max();
	float		StopsCap = TNumericLimits<float>::Max(); // the stops' own caps alone (Want is the cruise as well)
	const float RunCmS = FMath::Max(ChassisRunCmS, BlendV);
	// Begun on the move, a stop whose wait its lifts will have ended by the time it gets there (ReadySeconds, at least 0;
	// under 0: not foreseen) is rolled through rather than braked to rest at: no faster than gets it there
	// Config.RollThroughMarginSeconds after they are due, the chassis' lag allowed for (rammp::curb::arrival_speed) -- and
	// within BlendNearCm of the edge it is at the crawl at most, which is time it takes anyway -- nor than it could still
	// brake to rest RoomCm past the stop, short of the face or edge, at what it stops at (that bound held hard, every
	// tick), should what it waits for not come; a stop it would have to crawl to slower than a quarter of the crawl speed to
	// arrive in time, it brakes to rest at, as before. The arrival is the law's to slow to, as the stops' own caps are
	// (a cap held hard drops the command at once, and the drive wheels' speed loops, braked hard to a speed, run the
	// chassis on down below it); the bound is held hard.
	const bool bRollThrough = bBlendOnTheMove && CVarRammpGen1CurbRollThrough.GetValueOnGameThread() != 0;
	float	   RollBound = TNumericLimits<float>::Max();
	bool	   bLowestRolled = false;
	const auto StopAt = [this, &Want, &Lowest, &bHeld, &BrakeCap, &StopsCap, &RollBound, &bLowestRolled, RunCmS, FrontNear, bRollThrough](
							float Lead, float At, const FBlendStop& Stop, float ReadySeconds, float RoomCm) {
		const float Distance = At - Lead;
		float		Cap = FMath::Max(0.0f, Config.BlendStopGain * Distance);
		bool		bThrough = false;
		if (bRollThrough && ReadySeconds >= 0.0f)
		{
			const float Due = ReadySeconds + Config.RollThroughMarginSeconds;
			const float Crawl = FMath::Max(Config.CrawlSpeedCmS, 1.0f);
			// The part of the way still short of BlendNearCm from the edge; past that it goes at the crawl at most, which
			// leaves the part before it the time that is left over (a little less, for the chassis running on into the
			// crawl from the speed it comes in at: what it is held to, or the approach speed and what the chassis runs
			// over its command while still slowing firmly from the take-over).
			const float Outside = FMath::Clamp(FrontNear - Config.BlendNearCm, 0.0f, FMath::Max(0.0f, Distance));
			float		Arrive = TNumericLimits<float>::Max();
			if (Outside <= 0.0f)
			{
				Arrive = rammp::curb::arrival_speed(Distance, RunCmS, Due, Config.DriveLagSeconds, BlendBrakeCmS2);
			}
			else
			{
				float Enter = FMath::Min(RunCmS, Config.ApproachSpeedCmS + (bBlendSeeded ? 3.0f * Config.BlendAccelCmS2 * Config.DriveLagSeconds : 0.0f));
				for (int32 Pass = 0; Pass < 2; ++Pass)
				{
					const float Crawling = FMath::Max(0.0f, Distance - Outside - FMath::Max(0.0f, Enter - Crawl) * Config.DriveLagSeconds) / Crawl;
					Arrive = Due > Crawling ? rammp::curb::arrival_speed(Outside, RunCmS, Due - Crawling, Config.DriveLagSeconds, BlendBrakeCmS2) : TNumericLimits<float>::Max();
					Enter = FMath::Min(Enter, Arrive);
				}
			}
			if (Arrive >= RammpGen1CurbRollFloorShare * Crawl)
			{
				bThrough = true;
				const float Bound = rammp::curb::braking_speed(rammp::curb::lag_braking_distance(Distance + RoomCm, RunCmS, Config.DriveLagSeconds), BlendBrakeCmS2);
				RollBound = FMath::Min(RollBound, Bound);
				Cap = FMath::Min(Arrive, Bound);
			}
		}
		StopsCap = FMath::Min(StopsCap, Cap);
		if (Cap < Want)
		{
			Want = Cap;
			Lowest = Stop;
			bHeld = Cap < 0.5f;
			bLowestRolled = bThrough;
		}
		if (bBlendSeeded && !bThrough)
		{
			BrakeCap = FMath::Min(BrakeCap, rammp::curb::braking_speed(rammp::curb::lag_braking_distance(Distance, RunCmS, Config.DriveLagSeconds), BlendBrakeCmS2));
		}
	};
	const auto NotUp = [](EPair P) { return P == EPair::Near || P == EPair::Lifting; };
	// What each stop waits for, foreseen where it is the lifts' own moves: the crossing height, the end of the move to it;
	// a lifted pair clear of the level, its move's rise (the front omni wheels', climbing, the end of the move to the
	// crossing height at the latest: that leaves them ClearanceCm over the curb). Touchdowns and the rear-lift rule are not
	// foreseen.
	const float ToHeight = bRaised ? 0.0f : MoveSecondsLeft();
	const auto	ClearIn = [this](EPair P, ESupport S, float LevelZ) { return P == EPair::Lifting ? SecondsToClear(S, LevelZ) : -1.0f; };
	const float KeepOff = RammpGen1CurbRollKeepOffCm;
	if (!bRaised)
	{
		StopAt(FrontLead, -RammpGen1CurbHeightStopCm, { EBlendStopFor::Height }, ToHeight, RammpGen1CurbHeightStopCm - KeepOff);
	}
	if (bClimb)
	{
		if (PF == EPair::Near)
		{
			float FrontIn = SecondsToClear(ESupport::Front, FarZ);
			if (!bRaised && Config.ClearanceCm >= Config.BlendClearCm)
			{
				FrontIn = FrontIn >= 0.0f ? FMath::Min(FrontIn, ToHeight) : ToHeight;
			}
			StopAt(FrontLead, -RammpGen1CurbFrontClearStopCm, { EBlendStopFor::Clear, ESupport::Front, FarZ }, FrontIn, RammpGen1CurbFrontClearStopCm - KeepOff);
		}
		if (NotUp(PD))
		{
			StopAt(LeadingAlong(ESupport::Drive) + RD, -1.0f,
				PD == EPair::Lifting ? FBlendStop{ EBlendStopFor::Clear, ESupport::Drive, UpperZ } : FBlendStop{ EBlendStopFor::FrontDownFirst },
				ClearIn(PD, ESupport::Drive, UpperZ), 1.0f - KeepOff);
		}
		if (NotUp(PR))
		{
			StopAt(LeadingAlong(ESupport::Rear) + RR, -3.0f,
				PR == EPair::Lifting ? FBlendStop{ EBlendStopFor::Clear, ESupport::Rear, UpperZ } : FBlendStop{ EBlendStopFor::DriveDownFirst },
				ClearIn(PR, ESupport::Rear, UpperZ), 3.0f - KeepOff);
		}
	}
	else
	{
		// On the upper level a pair touches it under its hubs.
		if (NotUp(PD))
		{
			StopAt(LeadingAlong(ESupport::Drive), -RammpGen1CurbDriveDownStopCm,
				PD == EPair::Lifting ? FBlendStop{ EBlendStopFor::Clear, ESupport::Drive, UpperZ } : FBlendStop{ EBlendStopFor::FrontDownFirst },
				ClearIn(PD, ESupport::Drive, UpperZ), RammpGen1CurbDriveDownStopCm - KeepOff);
		}
		if (NotUp(PR))
		{
			StopAt(LeadingAlong(ESupport::Rear), -2.0f,
				PR == EPair::Lifting ? FBlendStop{ EBlendStopFor::Clear, ESupport::Rear, UpperZ } : FBlendStop{ EBlendStopFor::DriveDownFirst },
				ClearIn(PR, ESupport::Rear, UpperZ), 2.0f - KeepOff);
		}
	}
	if (BlendEnd == 3)
	{
		Want = 0.0f;
		bHeld = false;
	}
	// What set the speed, for SpeedSetBy to put in words when the debug view asks.
	BlendWantCmS = Want;
	BlendStop = Lowest;
	BlendFrontNearCm = FrontNear;
	BlendSpeed = BlendEnd == 3	? EBlendSpeed::Stopping
		: bHeld					? EBlendSpeed::Held
		: Want < Cruise - 0.01f ? (bLowestRolled ? EBlendSpeed::Rolling : EBlendSpeed::Slowing)
		: bApproach				? EBlendSpeed::Approach
								: EBlendSpeed::Crawl;
	// Held there, the status says what for; held with nothing moving -- no lift going anywhere, so nothing that could
	// bring what it waits for -- for Config.WaitSeconds, it is not coming, and the crossing faults rather than wait out
	// the phase's minute.
	// (Creeping up on it and not getting there -- too slow a command for the stall watch -- is as held.)
	const bool bCreeping = Want < 3.0f && Lowest.For != EBlendStopFor::None && BlendV < 3.0f && bChassisSpeedValid && ChassisSpeedCmS < 0.2f;
	if ((bHeld && BlendV <= 0.5f) || bCreeping)
	{
		const FString HoldFor = BlendStopWords(Lowest);
		WaitWhy = HoldFor;
		HeldSeconds = Moving() ? 0.0f : HeldSeconds + Dt;
		if (HeldSeconds >= Config.WaitSeconds)
		{
			Finish(true, FString::Printf(TEXT("held short of the edge %.0f s for %s, with nothing moving"), HeldSeconds, *HoldFor));
			return;
		}
	}
	else
	{
		WaitWhy.Reset();
		HeldSeconds = 0.0f;
	}
	const float MaxDv = Config.BlendAccelCmS2 * Dt;
	// Begun on the move and still faster than the law asks: down to it at three times that rate. At the usual one, from a
	// drive mode's top speed it would take more road than curb assist starts a crossing with, and overrun the stops short
	// of the edge. Only until its speed first meets what is asked: from then on, and in any crossing begun from rest, it
	// changes speed as it always has.
	if (bBlendSeeded && BlendV <= Want)
	{
		bBlendSeeded = false;
	}
	// Begun on the move, still on the approach: it comes down to the approach speed BlendNearCm short of the edge,
	// along a braking curve at that firmer rate, the chassis' run on behind its command allowed for -- not to it at
	// once wherever it was taken over (curb assist starts a fast robot further out than a slow one: rolling the extra
	// distance at the approach speed cost seconds), never faster than it was going, nor than the stops ask.
	float Toward = Want;
	if (bBlendSeeded && bApproach && BlendEnd != 3)
	{
		const float Ahead = FMath::Max(0.0f, rammp::curb::lag_braking_distance(FrontNear - Config.BlendNearCm, RunCmS, Config.DriveLagSeconds));
		const float Curve = FMath::Sqrt(FMath::Square(Config.ApproachSpeedCmS) + 2.0f * 3.0f * Config.BlendAccelCmS2 * Ahead);
		Toward = FMath::Min3(FMath::Max(Want, Curve), StopsCap, BlendV);
		BlendWantCmS = Toward;
	}
	// ...eased off as it nears the speed it settles at (Config.TakeOverEaseSeconds): braked firmly right down to it and
	// left there, the drive wheels' speed loops run the chassis on down below it, to rest and back (rolling, the roll
	// then stops; the hard caps below keep the stops whatever the easing leaves).
	float Down = bBlendSeeded ? 3.0f * MaxDv : MaxDv;
	if (bBlendSeeded && bRollThrough && Config.TakeOverEaseSeconds > 0.0f)
	{
		Down = FMath::Clamp((BlendV - Want) / Config.TakeOverEaseSeconds * Dt, 0.5f * MaxDv, 3.0f * MaxDv);
	}
	BlendV += FMath::Clamp(Toward - BlendV, -Down, MaxDv);
	if (bBlendSeeded && BlendV > BrakeCap)
	{
		BlendV = BrakeCap; // braking at what the robot stops at, its lag allowed for: the stop short of the edge is kept
	}
	if (BlendV > RollBound)
	{
		BlendV = RollBound; // rolling through: it could still brake to rest short of the face or edge
	}
	if (BlendEnd == 3 && BlendV <= 0.01f)
	{
		BlendV = 0.0f;
		HoldWheels();
		const double Now = Base->GetSimulationTime();
		PhaseLog.Add(FString::Printf(TEXT("        rolling: the front omni wheels at the %s -> the rear omni wheels down %.1f s, -> stopped %.1f s"),
			bClimb ? TEXT("curb face") : TEXT("edge"), BlendRearOn - BlendFrontAt, Now - BlendFrontAt));
		UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
		Finish(false, FString::Printf(TEXT("crossed %s %.1f cm"), bClimb ? TEXT("up") : TEXT("down"), Hs));
		return;
	}
	RollAt(BlendV);
}

void URammsRammpGen1CurbController::RearGateBlended(float LiftCm)
{
	FString Why;
	bool	bAbove = false;
	if (CheckRearLift(Why, bAbove))
	{
		StopLevelling(); // the rear leaves the ground: its trim goes into its command
		if (!StartHeights({ { ESupport::Rear, LiftCm } }, 0.0f))
		{
			Finish(true, Status);
			return;
		}
		PairState[static_cast<int32>(ESupport::Rear)] = EPair::Lifting;
		NoteBlended(ERammsRammpGen1CurbPhase::RearUp, bClimb ? TEXT("rear omni wheels up") : TEXT("rear omni wheels up off the upper level"));
	}
	else if (bAbove && !bPressed)
	{
		// Drawn aft under the chassis, the drive wheels carry less (the front omni wheels take it) and can come off the
		// ground: down again, once. A stepped crossing sets them down after the translators are aft, so never needs this.
		bPressed = true;
		if (!StartBlendTouch(ESupport::Drive, FarZ))
		{
			return; // it could not start, and the crossing has ended: nothing below may take it up again
		}
		PairState[static_cast<int32>(ESupport::Drive)] = EPair::Pressing;
		NoteBlended(Phase, TEXT("drive wheels down again (") + Why + TEXT(")"));
	}
	else
	{
		Finish(true, TEXT("rear-lift rule not met: ") + Why);
	}
}

void URammsRammpGen1CurbController::RollAt(float SpeedCmS)
{
	if (Braked.Num() > 0)
	{
		RammsDrive::ReleaseBrakes(*Base, Braked);
	}
	DriveCmS = 0.0f; // the stepped drive's: rolling, the wheels are commanded here, every tick
	bDriveWheels = bDriveFront = bFrontHubsHeld = bDriveApproach = false;
	const FLift& T = Lifts[TranslatorL];
	const float	 PlateCmS = FMath::IsNearlyEqual(T.Cmd, T.Goal, 1.0e-5f) ? 0.0f : FMath::Sign(T.Goal - T.Cmd) * T.Rate;
	for (FName M : { Config.DriveLeft, Config.DriveRight })
	{
		if (bDriveFree)
		{
			Base->ClearMotorVelocityCommand(M);
			Base->SetMotorCommand(M, 0.0f);
		}
		else
		{
			// The chassis's speed plus the plates': the chassis keeps its speed while the translators move.
			Base->SetMotorVelocityCommand(M, (SpeedCmS + PlateCmS) / Config.DriveWheelRadiusCm);
		}
	}
	for (FName M : { Config.FrontOmniLeft, Config.FrontOmniRight })
	{
		Base->SetMotorVelocityCommand(M, SpeedCmS / Config.FrontOmniRadiusCm);
	}
}

bool URammsRammpGen1CurbController::StartBlendTouch(ESupport S, float LevelZ)
{
	FBlendTouch& T = BlendTouch[static_cast<int32>(S)];
	T.bActive = true;
	T.bPreload = false;
	T.LowestGapCm = 1.0e9f;
	T.HeightAtLowestCm = 0.0f;
	StandsAboveCm[static_cast<int32>(S)] = 0.0f;
	T.LevelZ = LevelZ;
	T.PlanCm = HeightNow(S) - TouchGap(S, LevelZ); // where both its wheels meet the ground, as measured
	// One move at the lift's speed, on past that (up to 4 cm, as far as it reaches): StepBlendTouch stops it at contact.
	const RammsRammpGen1Curb::FSupportTableView Table = RammpGen1CurbTable(TableOf(S));
	if (!StartHeights({ { S, FMath::Max(Table.MinHeight() + 0.01f, T.PlanCm - 4.0f) } }, 0.0f))
	{
		// Ended here. The caller is told, so that it does not go on to note the touchdown as begun: that would put the
		// phase back to a crossing's, and the crossing would roll on with its brakes released after its fault.
		T.bActive = false;
		Finish(true, Status);
		return false;
	}
	return true;
}

bool URammsRammpGen1CurbController::StepBlendTouch(ESupport S)
{
	FBlendTouch& T = BlendTouch[static_cast<int32>(S)];
	if (!T.bActive)
	{
		return false;
	}
	bool bArrived = true;
	for (int32 Index : LiftsOf(S))
	{
		bArrived &= FMath::IsNearlyEqual(Lifts[Index].Cmd, Lifts[Index].Goal, 1.0e-5f);
	}
	const TCHAR* Name = S == ESupport::Drive ? TEXT("drive wheels") : S == ESupport::Front ? TEXT("front omni wheels")
																						   : TEXT("rear omni wheels");
	// (Felt for to the end of the preload: a pair let down by the numbers, just within the tolerance, may stand so too.)
	float	   Gap = 0.0f;
	bool	   bOneStands = false;
	const bool bStands = FeelForGround(S, T.LevelZ, T.LowestGapCm, T.HeightAtLowestCm, Gap, bOneStands, bArrived);
	if (!T.bPreload)
	{
		if (Gap <= Config.TouchToleranceCm)
		{
			// Both down: on past contact by the preload, from wherever the command is, so it takes load.
			T.bPreload = true;
			// (Found to stand by the lift having gone on, it has pressed by so much already.)
			const float Pressed = bStands ? RammsRammpGen1Curb::StandsAfterCm : 0.0f;
			const float Target = FMath::Min(HeightNow(S), CmdHeight(S)) - FMath::Max(0.0f, Config.TouchPreloadCm - Pressed);
			float		Angle = 0.0f;
			FString		Why;
			if (AngleFor(S, Target, Angle, Why))
			{
				StartHeights({ { S, Target } }, 0.0f);
			}
			else
			{
				for (int32 Index : LiftsOf(S))
				{
					Lifts[Index].Goal = Lifts[Index].Cmd; // at its reach: as far as it goes
				}
			}
		}
		else if (bArrived && !Moving()) // nothing else moving either: descending, the chassis comes down with the rear
		{
			// One of the pair on the ground and pressed onto it, the other a little off: ground that falls across its path
			// one way before the edge and the other way past it, which a pair on one arm cannot follow. It bears on the one.
			if (S != ESupport::Drive && bOneStands && Gap <= RammpGen1CurbOneWheelCm)
			{
				PhaseLog.Add(FString::Printf(TEXT("        the %s are down on one, the other %.1f cm off the ground"), Name, Gap));
				T.bActive = false;
				return true;
			}
			Finish(true, FString::Printf(TEXT("the %s did not touch down (%.1f cm above the ground)"), Name, Gap));
		}
		return false;
	}
	if (!bArrived)
	{
		return false;
	}
	T.bActive = false;
	const float Past = T.PlanCm - HeightNow(S);
	if (Past > 0.2f)
	{
		PhaseLog.Add(FString::Printf(TEXT("        the %s touched down %.1f cm past where they were measured to meet the level"), Name, Past));
	}
	return true;
}

float URammsRammpGen1CurbController::LowGap(ESupport S, float LevelZ) const
{
	const FName Left = S == ESupport::Drive ? Config.DriveWheelLeftBody : S == ESupport::Front ? Config.FrontOmniLeftBody
																							   : Config.RearOmniLeftBody;
	const FName Right = S == ESupport::Drive ? Config.DriveWheelRightBody : S == ESupport::Front ? Config.FrontOmniRightBody
																								 : Config.RearOmniRightBody;
	const float Lowest = FMath::Min(BodyPos(Left).Z, BodyPos(Right).Z);
	return static_cast<float>(Lowest - Radius(S) - LevelZ);
}

float URammsRammpGen1CurbController::CmdHeight(ESupport S) const
{
	float				Angle = 0.0f;
	const TArray<int32> Ids = LiftsOf(S);
	for (int32 Index : Ids)
	{
		Angle += Lifts[Index].Cmd;
	}
	return RammpGen1CurbTable(TableOf(S)).HeightAt(Angle / Ids.Num());
}

float URammsRammpGen1CurbController::TimeToTouch(ESupport S, float LevelZ) const
{
	const RammsRammpGen1Curb::FSupportTableView Table = RammpGen1CurbTable(TableOf(S));
	float									To = 0.0f;
	if (!Table.AngleFor(FMath::Max(Table.MinHeight() + 0.01f, HeightNow(S) - TouchGap(S, LevelZ)), To))
	{
		return 0.0f;
	}
	const TArray<int32> Ids = LiftsOf(S);
	float				From = 0.0f;
	for (int32 Index : Ids)
	{
		From += Lifts[Index].Cmd;
	}
	From /= Ids.Num();
	return FMath::Abs(To - From) / FMath::Max(Lifts[Ids[0]].MaxRate, KINDA_SMALL_NUMBER);
}

float URammsRammpGen1CurbController::MoveSecondsLeft() const
{
	// Every lift's command ramps to its goal at its rate (StepLifts), then the move's settle runs down.
	float Ramp = 0.0f;
	for (const FLift& L : Lifts)
	{
		Ramp = FMath::Max(Ramp, FMath::Abs(L.Goal - L.Cmd) / FMath::Max(L.Rate, KINDA_SMALL_NUMBER));
	}
	return Ramp + SettleLeft;
}

float URammsRammpGen1CurbController::SecondsToClear(ESupport S, float LevelZ) const
{
	// As measured, the rise still wanted; the lifts' command climbs at the move's rate and the joints follow it a servo's
	// lag behind, rising as fast: that rise takes as long at the commanded height's rate. A move whose goal leaves the
	// wheels short of it does not get there; one commanded there already has only the servo to wait for.
	const float Rise = Config.BlendClearCm - LowGap(S, LevelZ);
	if (Rise <= 0.0f)
	{
		return 0.0f;
	}
	const TArray<int32> Ids = LiftsOf(S);
	float				Cmd = 0.0f, Goal = 0.0f;
	for (int32 Index : Ids)
	{
		Cmd += Lifts[Index].Cmd;
		Goal += Lifts[Index].Goal;
	}
	Cmd /= Ids.Num();
	Goal /= Ids.Num();
	const RammsRammpGen1Curb::FSupportTableView Table = RammpGen1CurbTable(TableOf(S));
	const float								GoalH = Table.HeightAt(Goal), CmdH = Table.HeightAt(Cmd);
	if (GoalH < HeightNow(S) + Rise)
	{
		return -1.0f;
	}
	const float RampLeft = FMath::Abs(Goal - Cmd) / FMath::Max(Lifts[Ids[0]].Rate, KINDA_SMALL_NUMBER);
	if (RampLeft <= KINDA_SMALL_NUMBER || GoalH - CmdH <= KINDA_SMALL_NUMBER)
	{
		return 0.0f;
	}
	return Rise / ((GoalH - CmdH) / RampLeft);
}

// --- primitives ----------------------------------------------------------------------------------

// --- the rider's stick and curb assist ------------------------------------------------------------

bool URammsRammpGen1CurbController::StepStick(float Dt, bool& bOutPaused)
{
	bOutPaused = false;
	if (!Stick.bRequired)
	{
		return true;
	}
	rammp::curb::StickGate& Gate = *StickGate;
	Gate.step(RammsCurb::ToLib(Stick), StickInput.X, StickInput.Y, StickInput.Z, Dt);
	// Where the crossing is: nothing moved yet; levelling to the crossing height; at it, driving up to the curb with no
	// wheel lifted for it or over it (front omni wheels that started up are not lifted for it: until they reach the
	// edge, going back to the stance lowers them onto the road they left); or crossing, to the end.
	using EPhase = ERammsRammpGen1CurbPhase;
	rammp::curb::StickStage Stage;
	Stage.legs_moved = bLegsMoved;
	Stage.levelled = Phase != EPhase::Level;
	Stage.crossing = Phase == EPhase::FrontUp
		|| (Phase == EPhase::ToEdge && (!bFrontUp || LeadingAlong(ESupport::Front) + Config.FrontOmniRadiusCm > 0.0f))
		|| static_cast<uint8>(Phase) >= static_cast<uint8>(EPhase::FrontDown);
	const float Still = 2.0f / Config.DriveWheelRadiusCm; // rad/s: under 2 cm/s
	Stage.at_rest = FMath::IsNearlyZero(DriveCmS) && FMath::Abs(Base->GetMotorVelocity(Config.DriveLeft)) < Still
		&& FMath::Abs(Base->GetMotorVelocity(Config.DriveRight)) < Still;
	auto Spec = RammsCurb::ToLib(Stick);
	Spec.back_out = false; // (this crossing has no way back out: pulled back, it says so)
	const rammp::curb::StickDecision Decision = rammp::curb::decide_stick(Spec, Gate, Stage);
	switch (Decision.action)
	{
		case rammp::curb::StickAction::GO:
			StickWhy.Reset();
			return true;
		case rammp::curb::StickAction::CANCEL:
			CancelByRider(RammsCurb::FromLib(Decision.why));
			return false;
		default:
			bOutPaused = true;
			StickWhy = RammsCurb::FromLib(Decision.why);
			Status = StickWhy;
			return true;
	}
}

void URammsRammpGen1CurbController::StepSlowing(float Dt)
{
	// Slowed to rest at what the robot stops at, every wheel at the speed as it falls, and at 0 until the drive wheels are
	// all but still (braked running on, the chassis would be thrown as by braking at once); then held.
	if (!bSteppedSlowing)
	{
		return;
	}
	const float Decel = CommitStopDecelCmS2 > 0.0f ? CommitStopDecelCmS2 : 3.0f * Config.BlendAccelCmS2;
	SteppedSlowCmS = FMath::Max(0.0f, SteppedSlowCmS - Decel * Dt);
	if (SteppedSlowCmS <= 0.0f && FMath::Abs(ForwardSpeedCmS()) <= 2.0f)
	{
		bSteppedSlowing = false;
		HoldWheels(bStickPaused);
		return;
	}
	RammsDrive::ReleaseBrakes(*Base, Braked);
	for (FName M : { Config.DriveLeft, Config.DriveRight })
	{
		Base->SetMotorVelocityCommand(M, SteppedSlowCmS / Config.DriveWheelRadiusCm);
	}
	if (bPowered)
	{
		for (FName M : { Config.FrontOmniLeft, Config.FrontOmniRight })
		{
			Base->SetMotorVelocityCommand(M, SteppedSlowCmS / Config.FrontOmniRadiusCm);
		}
	}
}

void URammsRammpGen1CurbController::PauseCrossing()
{
	// The drive it was making is kept for the resume; the wheels braked (with the drive wheels up, the powered front
	// omni wheels' hubs hold the robot); the lifts are held where they are by Step.
	bStickPaused = true;
	BlendV = 0.0f; // rolling, it pulls away again from rest
	// (Faster than it crosses at -- curb assist had just taken it over: braked at once, the wheels would lock at that
	// speed and throw the rider forward.)
	const float Run = ForwardSpeedCmS();
	bSteppedSlowing = !bDriveWheelsUp && Run > RammpGen1CurbBrakeAtOnceCmS;
	SteppedSlowCmS = bSteppedSlowing ? Run : 0.0f;
	SavedDriveCmS = DriveCmS;
	bSavedDriveWheels = bDriveWheels;
	bSavedDriveFront = bDriveFront;
	bSavedFrontHubs = bFrontHubsHeld;
	bSavedDriveApproach = bDriveApproach;
	if (!bSteppedSlowing)
	{
		// (The front hubs with them always: a brake holds a wheel, and what little load a drive wheel may have as it comes
		// up or down is no hold.)
		HoldWheels(true);
	}
	PhaseLog.Add(FString::Printf(TEXT("        paused by the stick in %s: %s"), *RammpGen1CurbPhaseName(Phase), *StickWhy));
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
}

void URammsRammpGen1CurbController::ResumeCrossing()
{
	bStickPaused = false;
	if (bSteppedSlowing && bBlended)
	{
		BlendV = SteppedSlowCmS; // pushed on again while still slowing: on from there
		bBlendSeeded = true;
	}
	bSteppedSlowing = bSteppedSlowing && !bBlended && Phase == ERammsRammpGen1CurbPhase::Level;
	if (!FMath::IsNearlyZero(SavedDriveCmS))
	{
		DriveAt(SavedDriveCmS, bSavedDriveWheels, bSavedDriveFront, bSavedDriveApproach);
		if (bSavedFrontHubs && !bSavedDriveFront)
		{
			HoldFrontHubs(true); // (recentring: the hubs hold the chassis while the drive wheels roll)
		}
	}
	else
	{
		HoldWheels(bSavedFrontHubs);
	}
	Status = CrossingStatus;
	PhaseLog.Add(FString::Printf(TEXT("        the stick goes on in %s"), *RammpGen1CurbPhaseName(Phase)));
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
}

void URammsRammpGen1CurbController::CancelByRider(const FString& Why)
{
	// No wheel has lifted for the curb: the lifts go back where the crossing found them (the translators have not
	// moved), then it hands back.
	bCancelling = true;
	bStickPaused = false;
	CancelWhy = TEXT("the stick held back before any wheel lifted for the curb: the lifts back where they were");
	PhaseLog.Add(TEXT("        cancelled by the stick: ") + Why);
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
	EnterPhase(ERammsRammpGen1CurbPhase::Restore);
}

float URammsRammpGen1CurbController::RiderForward() const
{
	const URammsRobotControlSurfaceComponent* Surface = URammsRobotControlSurfaceComponent::FindGoverningSurface(this);
	return Surface ? Surface->GetControlValue(RammsControlIds::Drive::Forward()) : 0.0f;
}

float URammsRammpGen1CurbController::ForwardSpeedCmS() const
{
	return Base ? 0.5f * (Base->GetMotorVelocity(Config.DriveLeft) + Base->GetMotorVelocity(Config.DriveRight)) * Config.DriveWheelRadiusCm : 0.0f;
}

float URammsRammpGen1CurbController::StopDecelNow() const
{
	// The differential drive that has the robot (curb assist starts a crossing from it), else the owner's first: how
	// hard its stop would brake going forward, as the robot stands now.
	const AActor* Owner = GetOwner();
	if (!Owner)
	{
		return 0.0f;
	}
	TInlineComponentArray<URammsDifferentialDriveController*> Drives(Owner);
	const URammsDifferentialDriveController*				  Pick = nullptr;
	for (const URammsDifferentialDriveController* D : Drives)
	{
		if (D && (Pick == nullptr || static_cast<const IRammsDriveMode*>(D)->IsDriveModeActive()))
		{
			Pick = D;
		}
	}
	return Pick ? Pick->GetStopDecelerationNowCmS2(1.0f) : 0.0f;
}

void URammsRammpGen1CurbController::ResetAssistStops()
{
	for (const TPimplPtr<RammsCurb::FAssistStop>* const Stop : { &AssistStop, &AssistStopBehind })
	{
		if (Stop->IsValid())
		{
			(*Stop)->Reset();
		}
	}
	AssistLastSim = -1.0; // (the time that a crossing took is none of the next tick's)
}

void URammsRammpGen1CurbController::StepAssist(float Dt)
{
	if (!AssistWatch.IsValid())
	{
		AssistWatch = MakePimpl<RammsCurb::FAssistWatch>();
	}
	// A tick's step on the backend's clock (a simulator behind real time, or locked to the frame, steps by its own), which
	// a crossing's take-over is timed by below; the game's where it keeps none.
	const double Now = Base ? Base->GetSimulationTime() : -1.0;
	const bool	 bClock = Now >= 0.0 && AssistLastSim >= 0.0;
	const float	 TickSeconds = bClock && Now > AssistLastSim ? static_cast<float>(FMath::Min(Now - AssistLastSim, 0.1)) : Dt;
	// (A frame the simulation took no step in is no time to the stop short of a curb, nor to a stick held to drive on.)
	const bool bStepped = !bClock || Now != AssistLastSim;
	const double Since = bClock && Now > AssistLastSim ? Now - AssistLastSim : Dt; // (all of it: how fast the robot goes is told by it)
	AssistLastSim = Now;
	if (!AssistStop.IsValid())
	{
		AssistStop = MakePimpl<RammsCurb::FAssistStop>();
	}
	if (!AssistStopBehind.IsValid())
	{
		AssistStopBehind = MakePimpl<RammsCurb::FAssistStop>(true);
	}
	const FVector				  Rider = RammsCurb::RiderStick(URammsRobotControlSurfaceComponent::FindGoverningSurface(this));
	RammsCurb::FAssistStop::FTick Tick;
	Tick.Dt = bStepped ? Since : 0.0;
	Tick.Clock = Now;
	Tick.Frame = Dt;
	Tick.Forward = Rider.X;
	Tick.Turn = Rider.Y;
	Tick.Slide = Rider.Z;
	Tick.bWatchLooks = AssistWatch->Step(Assist, Stick, Tick.Forward, Dt);
	// The stop short of a curb that is not crossed: held, or let go at the rider's word. (Nothing of it, nor of the way the
	// robot goes, is asked while it stands and the rider does not drive it.)
	IRammsDriveMode* Mode = nullptr;
	const bool		 bAhead = AssistStop->WantsTicks(Tick), bBehind = AssistStopBehind->WantsTicks(Tick);
	if (const USceneComponent* const Chassis = Body(Config.ChassisBody); Chassis && Assist.bEnabled && (bAhead || bBehind))
	{
		Mode = RammsCurb::ActiveDriveMode(GetOwner(), this);
		const FVector At = BodyPos(Config.ChassisBody), Fwd = Chassis->GetForwardVector();
		Tick.At = FVector2D(At.X, At.Y);
		Tick.Heading = FVector2D(Fwd.X, Fwd.Y).GetSafeNormal();
	}
	const auto Brakes = [&](bool bGoingBack) {
		RammsCurb::FAssistBrakes	Out = RammsCurb::BrakesNow(GetOwner(), this, Mode, 3.0 * Config.BlendAccelCmS2, Config.DriveLagSeconds, TickSeconds, bGoingBack);
		rammp::curb::StepInWayInput In;
		if (WayInput(In))
		{
			RammsCurb::SetBrakesOfWheels(Out, In);
		}
		return Out;
	};
	// Where it backs first: what it is stopped for there, it is not turned into either.
	AssistStopBehind->StepBehind(
		Assist, Stick, Tick, bBehind ? Mode : nullptr, [&]() { return Brakes(true); }, [this](float RangeCm) { return StepInTheWay(RangeCm, nullptr, true); },
		[this](float RangeCm) { return WayOver(RangeCm, true); });
	Tick.Behind = AssistStopBehind.Get();
	const bool bLook = AssistStop->Step(Assist, Stick, Tick, bAhead ? Mode : nullptr);
	LogAssistStop();
	if (AssistStop->IsDrivingOn())
	{
		if (AssistStop->WantsWayOver())
		{
			AssistStop->SetWayOver(WayOver(RammsCurb::FAssistStop::WayOverRangeCm));
		}
		return;
	}
	if (AssistStop->WantsLookBeside(Tick))
	{
		AssistStop->LookBeside(Assist, Tick, Brakes(false), Mode, [this](float ReachCm, double Turn, double Slide, bool bDropsOnly) { return StepBeside(ReachCm, Turn, Slide, nullptr, bDropsOnly); });
	}
	if (!bLook && !Tick.bWatchLooks)
	{
		return;
	}
	const float					  Reach = bLook ? AssistStop->BeginLook(Assist, Brakes(false)) : 0.0f;
	FString						  Why;
	RammsCurb::FCurbEdge		  Edge;
	const RammsCurb::EAssistFound Found = Tick.bWatchLooks ? LookToCross(TickSeconds, Reach, Why, Edge) : RammsCurb::EAssistFound::NotAsked;
	if (bLook)
	{
		AssistStop->Found(Found, Why, AssistWatch->IsWaitingForLetGo(), Assist,
			[&]() { return StepInTheWay(Reach, Found == RammsCurb::EAssistFound::Clear ? &Edge : nullptr); });
		LogAssistStop();
	}
}

void URammsRammpGen1CurbController::LogAssistStop()
{
	for (RammsCurb::FAssistStop* const Stop : { AssistStopBehind.Get(), AssistStop.Get() })
	{
		if (FString News; Stop->TakeNews(News))
		{
			UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb assist: %s"), *GetNameSafe(GetOwner()), *News);
		}
	}
}

bool URammsRammpGen1CurbController::WayInput(rammp::curb::StepInWayInput& Out) const
{
	const USceneComponent* const Chassis = Body(Config.ChassisBody);
	if (!Chassis)
	{
		return false;
	}
	const FVector At = BodyPos(Config.ChassisBody), Fwd = Chassis->GetForwardVector();
	Out.origin = RammsCurb::ToLib(FVector2D(At.X, At.Y));
	Out.heading = RammsCurb::ToLib(FVector2D(Fwd.X, Fwd.Y).GetSafeNormal());
	for (const TPair<FName, float>& Wheel : { TPair<FName, float>(Config.DriveWheelLeftBody, Config.DriveWheelRadiusCm), TPair<FName, float>(Config.DriveWheelRightBody, Config.DriveWheelRadiusCm),
			 TPair<FName, float>(Config.FrontOmniLeftBody, Config.FrontOmniRadiusCm), TPair<FName, float>(Config.FrontOmniRightBody, Config.FrontOmniRadiusCm),
			 TPair<FName, float>(Config.RearOmniLeftBody, Config.RearOmniRadiusCm), TPair<FName, float>(Config.RearOmniRightBody, Config.RearOmniRadiusCm) })
	{
		if (!Body(Wheel.Key))
		{
			return false;
		}
		rammp::curb::TerrainWheel& W = Out.wheels.emplace_back();
		W.centre = RammsCurb::ToLib(BodyPos(Wheel.Key));
		W.radius_cm = Wheel.Value;
		W.tyre_width_cm = RammpGen1CurbTyreCm;
	}
	return true;
}

rammp::curb::StepInWay URammsRammpGen1CurbController::StepInTheWay(float RangeCm, const RammsCurb::FCurbEdge* Before, bool bBehind) const
{
	return StepBeside(RangeCm, 0.0, 0.0, Before, false, bBehind);
}

rammp::curb::StepInWay URammsRammpGen1CurbController::StepBeside(float ReachCm, double Turn, double Slide, const RammsCurb::FCurbEdge* Before, bool bDropsOnly, bool bBehind) const
{
	rammp::curb::StepInWay Out;
	LookFor(ReachCm, Before, bBehind, [&](const rammp::curb::StepInWayInput& All, const auto& SurfaceAt) {
		rammp::curb::StepInWayInput In = All;
		In.drops_only = bDropsOnly;
		if (Turn == 0.0 && Slide == 0.0)
		{
			Out = rammp::curb::step_in_way(In, SurfaceAt);
			return;
		}
		// (It turns about the middle of its drive wheels.)
		const FVector	   Pivot = 0.5 * (BodyPos(Config.DriveWheelLeftBody) + BodyPos(Config.DriveWheelRightBody));
		const rammp::Vec2d Right(-In.heading.y(), In.heading.x());
		Out = rammp::curb::step_beside(In, rammp::Vec2d(Pivot.X, Pivot.Y), Turn, Right * Slide, SurfaceAt);
	});
	return Out;
}

double URammsRammpGen1CurbController::WayOver(float RangeCm, bool bBehind) const
{
	double Out = 0.0;
	LookFor(RangeCm, nullptr, bBehind, [&Out](const rammp::curb::StepInWayInput& In, const auto& SurfaceAt) { Out = rammp::curb::way_over(In, SurfaceAt); });
	return Out;
}

template <typename FLook>
void URammsRammpGen1CurbController::LookFor(float ReachCm, const RammsCurb::FCurbEdge* Before, bool bBehind, const FLook& Look) const
{
	rammp::curb::StepInWayInput In;
	if (!WayInput(In))
	{
		return;
	}
	if (bBehind)
	{
		In.heading = In.heading * -1.0; // the way it goes
	}
	RammsCurb::SetWayInput(In, Assist, ReachCm, Before);
	const RammsCurb::FSurfaceTraceBatch Batch(SurfaceTraceParams, GetOwner());
	const auto							SurfaceAt = [this, HubZ = BodyPos(Config.FrontOmniLeftBody).Z](const rammp::Vec2d& P, double& OutZ) {
		 float		Z = 0.0f;
		 const bool bHit = SurfaceZ(FVector(P.x(), P.y(), HubZ), Z);
		 OutZ = Z;
		 return bHit;
	};
	Look(In, SurfaceAt);
}

RammsCurb::EAssistFound URammsRammpGen1CurbController::LookToCross(float TickSeconds, float StopReachCm, FString& Why, RammsCurb::FCurbEdge& Edge)
{
	using RammsCurb::EAssistFound;
	// The rider drives forward with curb assist on: a curb this controller can cross, within reach, is crossed. One it
	// cannot the robot is stopped short of (StepAssist: the status says why); none in range, nothing.
	// Only as far ahead as it would start one: the side lines and the crossing's plan are not worked out for a curb
	// further off. A refusal is the status (the debug log has each look's: they change with every look as the robot
	// drives on).
	// Where a crossing stopped with nothing across, pushing forward again tries it again, from where it stands: the
	// curb may be under the robot by now, so neither the reach nor the least distance applies.
	// Stopped astride the curb by the robot's stop: pushing forward again takes that crossing up where it stopped.
	{
		FString TakeWhy;
		if (CanTakeUpStopped(TakeWhy))
		{
			if (StartCrossing(Why))
			{
				UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb assist took up the stopped crossing"), *GetNameSafe(GetOwner()));
				return EAssistFound::Done;
			}
			Status = StartRefusal = Why;
			return EAssistFound::Refused;
		}
	}
	const bool bRetry = RetryHere();
	// The room the robot needs from its speed: on at it until the next look, while the crossing takes it over (the tick
	// this one commits it, the tick it begins, then its first command) and the chassis runs on behind that, then braked
	// at what it stops at -- to rest the assist's margin short of the crossing's first stop short of the curb: the front
	// omni wheels' foremost point RammpGen1CurbHeightStopCm short of the edge until the chassis is at its crossing
	// height, either way. (Its stops that keep a wheel off the curb come later: climbing, the front omni tyres 2 cm short
	// of the face until they are clear of its top; descending, the drive wheels' hubs, which bear on the upper level,
	// 2 cm short of the edge until the front omni wheels are down.) Reached for that much further ahead than the
	// assist's own reach while it is fast; begun once the edge is within that reach, or the room left would not do by
	// the next look. A crossing begun with too little room still brakes to its stops as hard as the robot stops
	// (StepBlended): it is never the worse for being begun.
	const float SpeedCmS = FMath::Max(0.0f, ForwardSpeedCmS());
	const float StopDecel = StopDecelNow();
	const float NeedCm = RammsCurb::AssistStopRoomCm(SpeedCmS, StopDecel > 0.0f ? StopDecel : 3.0f * Config.BlendAccelCmS2,
		Assist.ScanIntervalSeconds + 2.0f * TickSeconds + Config.DriveLagSeconds, Assist.StopMarginCm);
	const float HubsToStopCm = Config.FrontOmniRadiusCm + RammpGen1CurbHeightStopCm;
	FPlan		Plan;
	// (And as far as the robot would have to be stopped for it, were it one that is not crossed: one that its middle line meets a
	// little later than a side one counts too.)
	const float ReachCm = FMath::Max(RammsCurb::AssistReachCm(Assist, NeedCm, HubsToStopCm), StopReachCm + RammpGen1CurbSideFirstCm);
	if (!CanStart(Why) || !PlanAhead(Plan, Why, bRetry ? TNumericLimits<float>::Max() : ReachCm))
	{
		if (!Why.StartsWith(TEXT("no curb ahead")))
		{
			Status = StartRefusal = Why;
			UE_LOG(LogRammsRammpGen1Curb, Verbose, TEXT("%s: curb assist: not crossing the curb ahead: %s"), *GetNameSafe(GetOwner()), *Why);
			return EAssistFound::Refused;
		}
		StartRefusal.Reset(); // no curb in reach: what stopped the last look no longer stands
		return EAssistFound::NoneAcross;
	}
	Edge.At = FVector2D(Plan.EdgePoint.X, Plan.EdgePoint.Y);
	Edge.Across = FVector2D(Plan.EdgeNormal.X, Plan.EdgeNormal.Y);
	if (!bRetry && (Plan.EdgeAheadCm > Config.ScanAheadCm || !RammsCurb::AssistStartsNow(Assist, Plan.EdgeAheadCm, Plan.EdgeAheadCm - HubsToStopCm, NeedCm)))
	{
		return EAssistFound::Clear;
	}
	if (!bRetry && Plan.EdgeAheadCm < Assist.MinDistanceCm)
	{
		Status = StartRefusal = Why = FString::Printf(TEXT("the curb ahead is %.0f cm away, closer than %.0f: back off to cross it"), Plan.EdgeAheadCm,
			Assist.MinDistanceCm);
		UE_LOG(LogRammsRammpGen1Curb, Verbose, TEXT("%s: curb assist: not crossing the curb ahead: %s"), *GetNameSafe(GetOwner()), *Status);
		return EAssistFound::Refused;
	}
	if (!RammsCurb::HeldStraight(URammsRobotControlSurfaceComponent::FindGoverningSurface(this), Stick, Why))
	{
		return EAssistFound::Refused;
	}
	if (const rammp::curb::StepInWay Nearer = bRetry ? rammp::curb::StepInWay() : StepInTheWay(Plan.EdgeAheadCm + RammpGen1CurbSideFirstCm, &Edge); Nearer.found)
	{
		Status = StartRefusal = Why = FString::Printf(TEXT("%s is in the way of the curb to cross"), *RammsCurb::StepWords(Nearer));
		return EAssistFound::Refused;
	}
	Plan.StopDecelCmS2 = StopDecel;
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb assist: %.0f cm/s, the front omni wheels %.0f cm from the crossing's first stop (it needs %.0f, braking at %.0f cm/s^2)"),
		*GetNameSafe(GetOwner()), SpeedCmS, Plan.EdgeAheadCm - HubsToStopCm, NeedCm, StopDecel);
	if (!Commit(Plan, Why))
	{
		Status = StartRefusal = Why;
		AssistWatch->CrossingEnded(false);
		return EAssistFound::Refused;
	}
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb assist started the crossing"), *GetNameSafe(GetOwner()));
	return EAssistFound::Done;
}

void URammsRammpGen1CurbController::StartMove(const TMap<int32, float>& Goals, float SettleSeconds)
{
	float T = 0.0f;
	for (const TPair<int32, float>& G : Goals)
	{
		const FLift& L = Lifts[G.Key];
		T = FMath::Max(T, FMath::Abs(G.Value - L.Cmd) / FMath::Max(L.MaxRate, KINDA_SMALL_NUMBER));
	}
	for (const TPair<int32, float>& G : Goals)
	{
		FLift& L = Lifts[G.Key];
		L.Goal = G.Value;
		L.Rate = T > 0.0f ? FMath::Max(FMath::Abs(G.Value - L.Cmd) / T, KINDA_SMALL_NUMBER) : L.MaxRate;
	}
	SettleLeft = SettleSeconds;
}

void URammsRammpGen1CurbController::KeepClear(ESupport S)
{
	bool bArrived = true;
	for (int32 Index : LiftsOf(S))
	{
		bArrived &= FMath::IsNearlyEqual(Lifts[Index].Cmd, Lifts[Index].Goal, 1.0e-5f);
	}
	// (Going down, until it is over the lower level.)
	if (bArrived && (bClimb || LaggingAlong(S) < 5.0f))
	{
		RaisedFurther(S);
	}
}

bool URammsRammpGen1CurbController::RaisedFurther(ESupport S)
{
	const float Gap = LowGap(S, FMath::Max(NearZ, FarZ));
	if (Gap >= Config.BlendClearCm)
	{
		return false;
	}
	const float Lift = FMath::Abs(StepCm) + Config.ClearanceCm - CrossingHeightCm;
	const float Top = FMath::Min(RammpGen1CurbTable(TableOf(S)).MaxHeight() - 0.02f, Lift + RammpGen1CurbMostFurtherUpCm);
	const float Cmd = CmdHeight(S);
	return Cmd < Top - 0.05f && StartHeights({ { S, FMath::Min(Top, Cmd + Config.BlendClearCm + 0.3f - Gap) } }, 0.2f);
}

bool URammsRammpGen1CurbController::StartHeights(const TArray<TPair<ESupport, float>>& HeightsCm, float SettleSeconds)
{
	TMap<int32, float> Goals;
	for (const TPair<ESupport, float>& H : HeightsCm)
	{
		float Angle = 0.0f;
		if (!AngleFor(H.Key, H.Value, Angle, Status))
		{
			return false;
		}
		for (int32 Index : LiftsOf(H.Key))
		{
			Goals.Add(Index, Angle);
		}
	}
	StartMove(Goals, SettleSeconds);
	return true;
}

bool URammsRammpGen1CurbController::Moving() const
{
	if (SettleLeft > 0.0f)
	{
		return true;
	}
	for (const FLift& L : Lifts)
	{
		if (!FMath::IsNearlyEqual(L.Cmd, L.Goal, 1.0e-5f))
		{
			return true;
		}
	}
	return false;
}

bool URammsRammpGen1CurbController::FrontArmWaits() const
{
	const FBlendTouch& T = BlendTouch[static_cast<int32>(ESupport::Front)];
	// (With its drive wheels come to where they wait for these to be down, it rolls no further.)
	if (!bBlended || bClimb || !IsCrossing() || !T.bActive || T.bPreload || LeadingAlong(ESupport::Drive) > -RammpGen1CurbDriveDownStopCm - 2.0f)
	{
		return false;
	}
	const float Past = LaggingAlong(ESupport::Front) - Config.FrontOmniRadiusCm;
	return -LowGap(ESupport::Front, NearZ) > RammpGen1CurbFrontDownPerCm * FMath::Max(0.0f, Past - RammpGen1CurbFrontDownFromCm);
}

void URammsRammpGen1CurbController::StepLifts(float Dt)
{
	bool	   bReached = true;
	const bool bFrontWaits = FrontArmWaits();
	for (FLift& L : Lifts)
	{
		if (bFrontWaits && &L == &Lifts[FrontArmLift])
		{
			bReached = false;
			continue;
		}
		L.Cmd += FMath::Clamp(L.Goal - L.Cmd, -L.Rate * Dt, L.Rate * Dt);
		bReached &= FMath::IsNearlyEqual(L.Cmd, L.Goal, 1.0e-5f);
	}
	if (bReached && SettleLeft > 0.0f)
	{
		SettleLeft = FMath::Max(0.0f, SettleLeft - Dt);
	}
	if (bLevel)
	{
		// The sprung rear sags as it takes load: its lift trimmed against the pitch (nose up: the rear is low,
		// its wheels go down), no faster than the lift can move (not the last move's rate, which a short move
		// leaves near zero) and inside the motor's range.
		const float MaxStep = Lifts[RearLiftLift].MaxRate * Dt;
		// (To lie along the road, not level against its grade: that hung the drive wheels clear of it, and the robot rolled
		// off down it.)
		float Trim = FMath::Clamp(Config.LevelGain * (PitchRad() - GroundPitchRad) * Dt, -MaxStep, MaxStep);
		if (Trim < 0.0f && LaggingAlong(ESupport::Rear) > 0.0f)
		{
			// Nose down, all across: the rear's wheels are drawn up to bring its tail down -- which they do while they carry
			// it. With its centre of mass between its drive and front wheels (the translators aft) they only leave the
			// ground, for it to fall back onto as the translators come forward: so no further up than
			// RammpGen1CurbRearHangsCm off where they came to stand. (Before they cross they are to go up, and may.)
			Trim *= FMath::Clamp(1.0f - (RearGapCm() - RearStoodAtCm) / RammpGen1CurbRearHangsCm, 0.0f, 1.0f);
		}
		RearTrimRad += Trim;
		FRammsMotorSpec Spec;
		if (Base->GetMotorSpec(Config.RearLift, Spec) && Spec.ControlRange.X < Spec.ControlRange.Y)
		{
			const float C = Lifts[RearLiftLift].Cmd;
			RearTrimRad = FMath::Clamp(RearTrimRad, Spec.ControlRange.X - C, Spec.ControlRange.Y - C);
		}
	}
	for (int32 i = 0; i < NumLifts; ++i)
	{
		Base->SetMotorCommand(Lifts[i].Motor, Lifts[i].Cmd + (i == RearLiftLift && bLevel ? RearTrimRad : 0.0f));
	}
}

void URammsRammpGen1CurbController::StartTouchdown(ESupport Support, float LevelZ)
{
	TouchSupport = Support;
	TouchLevelZ = LevelZ;
	TouchStage = 0;
	TouchLowestGapCm = 1.0e9f;
	TouchHeightAtLowestCm = 0.0f;
	StandsAboveCm[static_cast<int32>(Support)] = 0.0f;
	// Lowered by the measured gap (no higher than it can go: drawn up as far as that, and by the numbers in the ground).
	TouchTargetCm = TouchPlanCm = FMath::Min(HeightNow(Support) - TouchGap(Support, LevelZ), RammpGen1CurbTable(TableOf(Support)).MaxHeight() - 0.01f);
	if (!StartHeights({ { Support, TouchTargetCm } }, 0.3f))
	{
		Finish(true, Status);
	}
}

bool URammsRammpGen1CurbController::StepTouchdown(float Dt)
{
	if (Moving())
	{
		return false;
	}
	float	   G = 0.0f;
	bool	   bOne = false;
	const bool bStands = FeelForGround(TouchSupport, TouchLevelZ, TouchLowestGapCm, TouchHeightAtLowestCm, G, bOne);
	if (TouchStage == 0)
	{
		if (G <= Config.TouchToleranceCm)
		{
			// Down: on past contact by the preload, so it takes load.
			TouchStage = 1;
			FString		Why;
			float		Angle = 0.0f;
			const float Target = HeightNow(TouchSupport) - FMath::Max(0.0f, Config.TouchPreloadCm - (bStands ? RammsRammpGen1Curb::StandsAfterCm : 0.0f));
			if (AngleFor(TouchSupport, Target, Angle, Why))
			{
				StartHeights({ { TouchSupport, Target } }, 1.0f);
			}
			else
			{
				SettleLeft = 1.0f; // at its reach: as far as it goes
			}
			return false;
		}
		// Not yet: 5 mm further, up to 4 cm past the plan (measured from the plan: the support follows each step).
		TouchTargetCm -= 0.5f;
		if (TouchTargetCm < TouchPlanCm - 4.0f || !StartHeights({ { TouchSupport, TouchTargetCm } }, 0.2f))
		{
			Finish(true, FString::Printf(TEXT("the %s did not touch down (%.1f cm above the ground)"), TouchSupport == ESupport::Drive ? TEXT("drive wheels") : TouchSupport == ESupport::Front ? TEXT("front omni wheels")
																																																: TEXT("rear omni wheels"),
							 G));
		}
		return false;
	}
	return true;
}

void URammsRammpGen1CurbController::DriveAt(float SpeedCmS, bool bDrive, bool bFront, bool bApproach)
{
	RammsDrive::ReleaseBrakes(*Base, Braked);
	DriveCmS = SpeedCmS;
	bDriveApproach = bApproach;
	bDriveWheels = bDrive;
	bDriveFront = bFront && bPowered;
	bFrontHubsHeld = false;
	if (!bDrive)
	{
		Base->SetMotorVelocityCommand(Config.DriveLeft, 0.0f);
		Base->SetMotorVelocityCommand(Config.DriveRight, 0.0f);
	}
	if (bPowered && !bDriveFront)
	{
		for (FName M : { Config.FrontOmniLeft, Config.FrontOmniRight })
		{
			Base->ClearMotorVelocityCommand(M);
			Base->SetMotorCommand(M, 0.0f); // freewheel
		}
	}
}

void URammsRammpGen1CurbController::HoldWheels(bool bFrontHubsToo)
{
	if (!Base)
	{
		return;
	}
	DriveCmS = 0.0f;
	bDriveWheels = bDriveFront = bDriveApproach = false;
	bFrontHubsHeld = bPowered && bFrontHubsToo;
	const FName Drive[] = { Config.DriveLeft, Config.DriveRight };
	for (FName M : Drive)
	{
		Base->ClearMotorVelocityCommand(M); // a braked wheel is held by its brake alone
	}
	RammsDrive::EngageBrakes(*Base, Drive, Braked);
	for (FName M : Drive)
	{
		if (!Braked.Contains(M))
		{
			Base->SetMotorVelocityCommand(M, 0.0f); // no brake: its speed loop holds it at rest
		}
	}
	if (bPowered)
	{
		for (FName M : { Config.FrontOmniLeft, Config.FrontOmniRight })
		{
			if (bFrontHubsToo)
			{
				// (Not cleared first: its speed loop goes on from the torque it holds the robot with. From none, the robot
				// rolled off down a grade until the loop had wound up again.)
				Base->SetMotorVelocityCommand(M, 0.0f);
			}
			else
			{
				Base->ClearMotorVelocityCommand(M);
				Base->SetMotorCommand(M, 0.0f); // freewheel
			}
		}
	}
}

void URammsRammpGen1CurbController::ReleaseWheels()
{
	if (!Base)
	{
		return;
	}
	RammsDrive::ReleaseBrakes(*Base, Braked);
	DriveCmS = 0.0f;
	bDriveWheels = bDriveFront = bFrontHubsHeld = bDriveApproach = false;
	TArray<FName> Wheels = { Config.DriveLeft, Config.DriveRight };
	if (bPowered)
	{
		Wheels.Append({ Config.FrontOmniLeft, Config.FrontOmniRight });
	}
	for (FName M : Wheels)
	{
		Base->ClearMotorVelocityCommand(M);
		Base->SetMotorCommand(M, 0.0f);
	}
}

// --- sensing -------------------------------------------------------------------------------------

USceneComponent* URammsRammpGen1CurbController::Body(FName Name) const
{
	if (const TWeakObjectPtr<USceneComponent>* Cached = BodyCache.Find(Name))
	{
		if (USceneComponent* C = Cached->Get())
		{
			return C;
		}
	}
	if (const AActor* Owner = GetOwner())
	{
		TInlineComponentArray<USceneComponent*> Scene(Owner);
		for (USceneComponent* C : Scene)
		{
			if (C && C->GetFName() == Name)
			{
				BodyCache.Add(Name, C);
				return C;
			}
		}
	}
	return nullptr;
}

FVector URammsRammpGen1CurbController::BodyPos(FName Name) const
{
	const USceneComponent* C = Body(Name);
	return C ? C->GetComponentLocation() : FVector::ZeroVector;
}

bool URammsRammpGen1CurbController::SurfaceZ(const FVector& At, float& OutZ) const
{
	const UWorld* World = GetWorld();
	if (!World)
	{
		return false;
	}
	// (Nor what it carries on actors of its own, the rider: a look from behind the drive wheels passes under the
	// rider's feet, which are not the ground.)
	const RammsCurb::FSurfaceTraceBatch Batch(SurfaceTraceParams, GetOwner());
	FHitResult							Hit;
	if (!SurfaceTraceParams
		|| !World->LineTraceSingleByChannel(Hit, At + FVector(0, 0, 60), At - FVector(0, 0, 120), ECC_Visibility, *SurfaceTraceParams))
	{
		return false;
	}
	OutZ = Hit.ImpactPoint.Z;
	return true;
}

float URammsRammpGen1CurbController::Along(const FVector& P) const
{
	FVector D = P - EdgePoint;
	D.Z = 0.0;
	return static_cast<float>(D | EdgeNormal);
}

float URammsRammpGen1CurbController::LaggingAlong(ESupport S) const
{
	switch (S)
	{
		case ESupport::Drive:
			return FMath::Min(Along(BodyPos(Config.DriveWheelLeftBody)), Along(BodyPos(Config.DriveWheelRightBody)));
		case ESupport::Front:
			return FMath::Min(Along(BodyPos(Config.FrontOmniLeftBody)), Along(BodyPos(Config.FrontOmniRightBody)));
		default:
			return FMath::Min(Along(BodyPos(Config.RearOmniLeftBody)), Along(BodyPos(Config.RearOmniRightBody)));
	}
}

float URammsRammpGen1CurbController::LeadingAlong(ESupport S) const
{
	switch (S)
	{
		case ESupport::Drive:
			return FMath::Max(Along(BodyPos(Config.DriveWheelLeftBody)), Along(BodyPos(Config.DriveWheelRightBody)));
		case ESupport::Front:
			return FMath::Max(Along(BodyPos(Config.FrontOmniLeftBody)), Along(BodyPos(Config.FrontOmniRightBody)));
		default:
			return FMath::Max(Along(BodyPos(Config.RearOmniLeftBody)), Along(BodyPos(Config.RearOmniRightBody)));
	}
}

float URammsRammpGen1CurbController::Radius(ESupport S) const
{
	return S == ESupport::Drive ? Config.DriveWheelRadiusCm : S == ESupport::Front ? Config.FrontOmniRadiusCm
																				   : Config.RearOmniRadiusCm;
}

float URammsRammpGen1CurbController::LandingWindowCm(float PastEdgeCm) const
{
	return FMath::Abs(StepCm) + 0.2f * FMath::Max(0.0f, PastEdgeCm);
}

void URammsRammpGen1CurbController::ReadGroundPitch()
{
	const FVector Front = 0.5 * (BodyPos(Config.FrontOmniLeftBody) + BodyPos(Config.FrontOmniRightBody));
	const FVector Rear = 0.5 * (BodyPos(Config.RearOmniLeftBody) + BodyPos(Config.RearOmniRightBody));
	float		  FrontZ = 0.0f, RearZ = 0.0f;
	const float	  Length = static_cast<float>(FVector::Dist2D(Front, Rear));
	const bool	  bRead = Length > 1.0f && SurfaceZ(Front, FrontZ) && SurfaceZ(Rear, RearZ);
	const float	  Pitch = bRead ? FMath::Atan2(FrontZ - RearZ, Length) : 0.0f;
	GroundPitchRad = FMath::Abs(Pitch) <= FMath::DegreesToRadians(RammpGen1CurbMostGradeDeg) ? Pitch : 0.0f;
	RearStoodAtCm = RearGapCm();
}

float URammsRammpGen1CurbController::RearGapCm() const
{
	float Highest = -TNumericLimits<float>::Max(), Ground = 0.0f;
	for (const FName Name : { Config.RearOmniLeftBody, Config.RearOmniRightBody })
	{
		const FVector Hub = BodyPos(Name);
		if (!SurfaceZ(Hub, Ground))
		{
			return 0.0f;
		}
		Highest = FMath::Max(Highest, static_cast<float>(Hub.Z) - Config.RearOmniRadiusCm - Ground);
	}
	return Highest;
}

float URammsRammpGen1CurbController::TouchGap(ESupport S, float LevelZ, float* OutLower) const
{
	const FName Left = S == ESupport::Drive ? Config.DriveWheelLeftBody : S == ESupport::Front ? Config.FrontOmniLeftBody
																							   : Config.RearOmniLeftBody;
	const FName Right = S == ESupport::Drive ? Config.DriveWheelRightBody : S == ESupport::Front ? Config.FrontOmniRightBody
																								 : Config.RearOmniRightBody;
	float		Highest = -TNumericLimits<float>::Max(), Lowest = TNumericLimits<float>::Max();
	for (const FName Name : { Left, Right })
	{
		const FVector Hub = BodyPos(Name);
		float		  Ground = 0.0f;
		const bool	  bFound = SurfaceZ(Hub, Ground);
		const float	  Gap = RammsRammpGen1Curb::WheelGapOverGround(static_cast<float>(Hub.Z) - Radius(S), bFound, Ground, LevelZ, LandingWindowCm(Along(Hub)));
		Highest = FMath::Max(Highest, Gap);
		Lowest = FMath::Min(Lowest, Gap);
	}
	if (OutLower)
	{
		*OutLower = Lowest;
	}
	return Highest;
}

bool URammsRammpGen1CurbController::FeelForGround(ESupport S, float LevelZ, float& LowestGapCm, float& HeightAtLowestCm, float& OutGapCm, bool& bOutOneStands, bool bEnded)
{
	float&		Above = StandsAboveCm[static_cast<int32>(S)];
	float		Lower = 0.0f;
	const float Higher = TouchGap(S, LevelZ, &Lower);
	const bool	bGoneOn = RammsRammpGen1Curb::StandsOnHigherGround(Lower, HeightNow(S), LowestGapCm, HeightAtLowestCm, bEnded ? 0.2f : RammsRammpGen1Curb::StandsAfterCm);
	Above = FMath::Min(Above, FMath::Max(0.0f, Lower)); // (lower than where it stood, it did not stand there)
	OutGapCm = Higher - Above;
	bOutOneStands = bGoneOn;
	bool bLoaded = true;
	if (Above > 0.0f || Lower <= 0.1f || !bGoneOn || (S == ESupport::Drive && ReadDriveWheelLoads(bLoaded) && !bLoaded))
	{
		return false;
	}
	Above = Lower;
	OutGapCm -= Above;
	PhaseLog.Add(FString::Printf(TEXT("        the %s stand %.1f cm above where the ground was measured"),
		S == ESupport::Drive ? TEXT("drive wheels") : S == ESupport::Front ? TEXT("front omni wheels")
																		   : TEXT("rear omni wheels"),
		Above));
	return true;
}

const FRammsRammpGen1SupportTable& URammsRammpGen1CurbController::TableOf(ESupport S) const
{
	return S == ESupport::Drive ? Config.DriveTable : S == ESupport::Front ? Config.FrontTable
																		   : Config.RearTable;
}

TArray<int32> URammsRammpGen1CurbController::LiftsOf(ESupport S) const
{
	switch (S)
	{
		case ESupport::Drive:
			return { ElevatorL, ElevatorR };
		case ESupport::Front:
			return { FrontArmLift };
		default:
			return { RearLiftLift };
	}
}

float URammsRammpGen1CurbController::TranslatorReachCm() const
{
	FRammsMotorSpec Spec;
	return Base && Base->GetMotorSpec(Config.TranslatorLeft, Spec) && Spec.ControlRange.X < Spec.ControlRange.Y ? Spec.ControlRange.Y - 1.0f : 39.0f;
}

bool URammsRammpGen1CurbController::IsCrossing() const
{
	return Phase != ERammsRammpGen1CurbPhase::Idle && Phase != ERammsRammpGen1CurbPhase::Done && Phase != ERammsRammpGen1CurbPhase::Aborted;
}

bool URammsRammpGen1CurbController::ReadDriveWheelLoads(bool& bOutLoaded) const
{
	const FName			Wheels[2] = { Config.DriveLeft, Config.DriveRight };
	FRammsGroundSupport Ground;
	if (!Base || !Base->GetGroundSupport(Wheels, 0.1f, Ground) || Ground.Wheels.Num() != 2 || !(Ground.MassKg > 0.0f))
	{
		return false;
	}
	const double Share = 0.05 * Ground.MassKg * 9.81;
	bOutLoaded = Ground.Wheels[0].bBearing && Ground.Wheels[0].NormalForceN > Share && Ground.Wheels[1].bBearing && Ground.Wheels[1].NormalForceN > Share;
	return true;
}

bool URammsRammpGen1CurbController::DriveWheelsBearNothing() const
{
	bool bLoaded = true;
	return ReadDriveWheelLoads(bLoaded) && !bLoaded;
}

bool URammsRammpGen1CurbController::DriveWheelsLoaded()
{
	// Read from the robot where the backend says what it stands on: each drive wheel bearing a twentieth of its weight
	// or more -- however the wheels came down (set down by hand with the lift controls, at a rate this tick never saw
	// them touch at).
	if (bool bLoaded = false; ReadDriveWheelLoads(bLoaded))
	{
		return bLoaded;
	}
	// Else each on the ground under it and lowered on past where it first met it by half the preload: carrying load,
	// not hovering a few millimetres over it.
	const FName								Wheels[2] = { Config.DriveWheelLeftBody, Config.DriveWheelRightBody };
	const int32								Elevators[2] = { ElevatorL, ElevatorR };
	const RammsRammpGen1Curb::FSupportTableView Table = RammpGen1CurbTable(Config.DriveTable);
	bool									bLoaded = true;
	for (int32 i = 0; i < 2; ++i)
	{
		const USceneComponent* Wheel = Body(Wheels[i]);
		float				   Ground = 0.0f;
		if (!Wheel || !SurfaceZ(Wheel->GetComponentLocation(), Ground)
			|| Wheel->GetComponentLocation().Z - Config.DriveWheelRadiusCm - Ground > Config.TouchToleranceCm)
		{
			bHoldContact[i] = false;
			bLoaded = false;
			continue;
		}
		const float Height = Table.HeightAt(Base->GetMotorValue(Lifts[Elevators[i]].Motor));
		if (!bHoldContact[i])
		{
			bHoldContact[i] = true;
			HoldContactCm[i] = Height;
		}
		bLoaded &= Height <= HoldContactCm[i] - 0.5f * Config.TouchPreloadCm;
	}
	return bLoaded;
}

bool URammsRammpGen1CurbController::FrontOffGround() const
{
	for (FName Name : { Config.FrontOmniLeftBody, Config.FrontOmniRightBody })
	{
		const FVector Hub = BodyPos(Name);
		float		  Ground = 0.0f;
		if (!SurfaceZ(Hub, Ground) || Hub.Z - Config.FrontOmniRadiusCm - Ground <= Config.TouchToleranceCm)
		{
			return false;
		}
	}
	return true;
}

bool URammsRammpGen1CurbController::CheckRearLift(FString& OutWhy, bool& bOutDriveAbove)
{
	RammsRammpGen1Curb::FRearLiftCheck Check;
	const FName						   Wheels[2] = { Config.DriveWheelLeftBody, Config.DriveWheelRightBody };
	bOutDriveAbove = false;
	// What they were found to stand above the ground as measured, allowed for while they still do: no more than the lower
	// one is up now, and nothing where the robot reads that they carry no load.
	float Above = StandsAboveCm[static_cast<int32>(ESupport::Drive)];
	if (bool bLoaded = true; Above > 0.0f)
	{
		float Lower = 0.0f;
		TouchGap(ESupport::Drive, FarZ, &Lower);
		Above = ReadDriveWheelLoads(bLoaded) && !bLoaded ? 0.0f : FMath::Min(Above, FMath::Max(0.0f, Lower));
	}
	for (int32 i = 0; i < 2; ++i)
	{
		const FVector Hub = BodyPos(Wheels[i]);
		float		  Ground = 0.0f;
		Check.PastEdgeCm[i] = Along(Hub);
		Check.bGroundFound[i] = SurfaceZ(Hub, Ground);
		Check.GroundCm[i] = Ground - FarZ;
		Check.GapCm[i] = static_cast<float>(Hub.Z) - Config.DriveWheelRadiusCm - FarZ - Above;
		// As a touchdown measures it (the ground under the wheel within half the step, else the far level): a trace
		// into a drain is not ground the wheel could be pressed down onto.
		bOutDriveAbove |= RammsRammpGen1Curb::WheelGapOverGround(Check.GapCm[i], Check.bGroundFound[i], Check.GroundCm[i], 0.0f, LandingWindowCm(Check.PastEdgeCm[i])) > Config.TouchToleranceCm;
	}
	Check.StepCm = LandingWindowCm(FMath::Min(Check.PastEdgeCm[0], Check.PastEdgeCm[1]));
	Check.TouchToleranceCm = Config.TouchToleranceCm;
	Check.PreloadCm = Config.TouchPreloadCm;
	Check.TranslatorCm[0] = Base->GetMotorValue(Config.TranslatorLeft);
	Check.TranslatorCm[1] = Base->GetMotorValue(Config.TranslatorRight);
	Check.AftCm = Config.AftCm;
	Check.ComAheadOfAxleCm = ComAheadOfAxleCm();
	Check.MinComMarginCm = Config.RuleComMarginCm;
	if (!RammsRammpGen1Curb::RearLiftAllowed(Check, OutWhy))
	{
		return false;
	}
	PhaseLog.Add(FString::Printf(TEXT("        rear-lift rule met: drive wheels down %.1f / %.1f cm past the edge, translators %.1f / %.1f cm, centre of mass %+.1f cm ahead of their axle"),
		Check.PastEdgeCm[0], Check.PastEdgeCm[1], Check.TranslatorCm[0], Check.TranslatorCm[1], Check.ComAheadOfAxleCm));
	UE_LOG(LogRammsRammpGen1Curb, Log, TEXT("%s: curb %s"), *GetNameSafe(GetOwner()), *PhaseLog.Last());
	return true;
}

void URammsRammpGen1CurbController::MeasureTick()
{
	const USceneComponent* Chassis = Body(Config.ChassisBody);
	if (!Meter.IsValid() || !Meter->IsOn() || !Chassis)
	{
		return;
	}
	const FTransform				 T = Chassis->GetComponentTransform();
	RammsRammpGen1Curb::FMeterSample S;
	S.TimeS = SimNow();
	S.ChassisPos = T.GetLocation();
	const FVector F = Chassis->GetForwardVector();
	S.Heading = FVector2D(F.X, F.Y).GetSafeNormal();
	S.PitchDeg = FMath::RadiansToDegrees(PitchRad());
	S.RollDeg = static_cast<float>(T.Rotator().Roll);
	const USceneComponent* Seat = Body(Config.SeatBody);
	S.RiderPos = (Seat ? Seat->GetComponentTransform() : T).TransformPosition(Config.RiderOffsetCm);
	S.Phase = Phase;

	// The wheels on the ground: each hub within the touch tolerance of the surface under it, touching it there (this
	// tick's sample, which the debug view draws from too).
	TArray<RammsRammpGen1Curb::FWheelSample> Own;
	if (!DebugState)
	{
		SampleWheels(Own);
	}
	const TArray<RammsRammpGen1Curb::FWheelSample>& Wheels = DebugState ? WheelsThisTick() : Own;
	for (const FVector& Contact : RammsRammpGen1Curb::GroundContacts(Wheels, Config.TouchToleranceCm))
	{
		S.Contacts.Add(FVector2D(Contact.X, Contact.Y));
	}
	// The centre of mass, from the config's mass model.
	const FVector Com = ComNow();
	S.ComXY = FVector2D(Com.X, Com.Y);
	// The frame's underside over the edge.
	S.bFrameOverEdge = FrameOverEdge(S.FrameClearanceCm);
	Meter->Add(S);
	if (LeadingAlong(ESupport::Front) + Config.FrontOmniRadiusCm >= 0.0f)
	{
		Meter->MarkFrontAtEdge(S.TimeS);
	}
}

void URammsRammpGen1CurbController::SampleWheels(TArray<RammsRammpGen1Curb::FWheelSample>& Out) const
{
	const TPair<FName, float> Wheels[] = { { Config.DriveWheelLeftBody, Config.DriveWheelRadiusCm }, { Config.DriveWheelRightBody, Config.DriveWheelRadiusCm },
		{ Config.FrontOmniLeftBody, Config.FrontOmniRadiusCm }, { Config.FrontOmniRightBody, Config.FrontOmniRadiusCm },
		{ Config.RearOmniLeftBody, Config.RearOmniRadiusCm }, { Config.RearOmniRightBody, Config.RearOmniRadiusCm } };
	Out.Reset();
	for (const TPair<FName, float>& W : Wheels)
	{
		RammsRammpGen1Curb::FWheelSample& Sample = Out.AddDefaulted_GetRef();
		Sample.Hub = BodyPos(W.Key);
		Sample.RadiusCm = W.Value;
		Sample.bGroundFound = SurfaceZ(Sample.Hub, Sample.GroundZ);
	}
}

const TArray<RammsRammpGen1Curb::FWheelSample>& URammsRammpGen1CurbController::WheelsThisTick() const
{
	// The bodies do not move within this component's tick (the backend steps after it, this its tick prerequisite): a
	// sample is good for the frame it was made in, at the backend's time it was made at. DebugState is made with the
	// component; its callers make sure of it.
	RammsRammpGen1Curb::FViewState& S = *DebugState;
	const double					Sim = SimNow();
	if (S.Wheels.Num() == 0 || S.WheelsFrame != GFrameCounter || S.WheelsSimTime != Sim)
	{
		SampleWheels(S.Wheels);
		S.WheelsFrame = GFrameCounter;
		S.WheelsSimTime = Sim;
	}
	return S.Wheels;
}

FVector URammsRammpGen1CurbController::ComNow() const
{
	// The chassis-fixed mass (seat, rider and arm included) at its place on the chassis -- ahead of its origin, above it
	// and to its right -- and each drive assembly at its hub, or as far ahead of it as its own centre of mass sits.
	const USceneComponent* Chassis = Body(Config.ChassisBody);
	if (!Chassis)
	{
		return FVector::ZeroVector;
	}
	const FVector Fixed = Chassis->GetComponentTransform().TransformPosition(FixedComLocal());
	const FVector Off = Chassis->GetForwardVector() * Config.DriveAssemblyComFromHubCm;
	return RammsRammpGen1Curb::CentreOfMassAt(Config.FixedMassKg, Fixed, Config.DriveAssemblyMassKg, BodyPos(Config.DriveWheelLeftBody) + Off,
		BodyPos(Config.DriveWheelRightBody) + Off);
}

FVector URammsRammpGen1CurbController::FixedComLocal() const
{
	return FVector(Config.FixedComAheadCm, Config.FixedComRightCm, Config.FixedComUpCm);
}

bool URammsRammpGen1CurbController::FrameOverEdge(float& OutClearanceCm) const
{
	// On each side, where the frame's bottom edge crosses the edge line, its height over the upper level.
	const USceneComponent* Chassis = Body(Config.ChassisBody);
	if (!Chassis)
	{
		return false;
	}
	const FTransform T = Chassis->GetComponentTransform();
	const float		 UpperZ = FMath::Max(NearZ, FarZ);
	bool			 bOver = false;
	float			 Least = 0.0f;
	for (const float Side : { -Config.FrameHalfWidthCm, Config.FrameHalfWidthCm })
	{
		const FVector Back = T.TransformPosition(FVector(Config.FrameBackCm, Side, Config.FrameBottomCm));
		const FVector Front = T.TransformPosition(FVector(Config.FrameFrontCm, Side, Config.FrameBottomCm));
		const float	  A0 = Along(Back), A1 = Along(Front);
		if ((A0 <= 0.0f) == (A1 <= 0.0f) || FMath::IsNearlyEqual(A0, A1))
		{
			continue;
		}
		const float Clear = static_cast<float>(FMath::Lerp(Back.Z, Front.Z, A0 / (A0 - A1))) - UpperZ;
		if (!bOver || Clear < Least)
		{
			bOver = true;
			Least = Clear;
		}
	}
	if (bOver)
	{
		OutClearanceCm = Least;
	}
	return bOver;
}

bool URammsRammpGen1CurbController::LiftHeightCm(ESupport S, bool bCommanded, float& OutCm) const
{
	if (!Base)
	{
		return false;
	}
	const TArray<int32> Ids = LiftsOf(S);
	float				Angle = 0.0f;
	for (int32 Index : Ids)
	{
		float A = 0.0f;
		if (!bCommanded)
		{
			A = Base->GetMotorValue(Lifts[Index].Motor);
		}
		// What the motor is told: its command with whatever the robot's level assist has on top of it (nothing in a
		// crossing, which takes the lifts with that folded in; outside one, the levelling the view should show).
		else if (!Base->GetMotorEffectiveCommand(Lifts[Index].Motor, A))
		{
			return false;
		}
		Angle += A;
	}
	OutCm = RammpGen1CurbTable(TableOf(S)).HeightAt(Angle / Ids.Num());
	return true;
}

FString URammsRammpGen1CurbController::SpeedSetBy() const
{
	using EPhase = ERammsRammpGen1CurbPhase;
	if (bStickPaused)
	{
		return TEXT("the stick: paused");
	}
	if (bCancelling)
	{
		return TEXT("cancelling: the lifts going back where they were, the wheels held");
	}
	if (bBlended)
	{
		// What the rolling speed law noted on its last tick, put in words now.
		switch (BlendSpeed)
		{
			case EBlendSpeed::Stopping:
				return TEXT("stopping: in the starting pose");
			case EBlendSpeed::Held:
				return TEXT("held short of the edge for ") + BlendStopWords(BlendStop);
			case EBlendSpeed::Slowing:
				return TEXT("slowing short of the edge for ") + BlendStopWords(BlendStop);
			case EBlendSpeed::Rolling:
				return TEXT("rolling on to get there as it is ready, for ") + BlendStopWords(BlendStop);
			case EBlendSpeed::Approach:
				return FString::Printf(TEXT("the approach speed (the front omni wheels %.0f cm from the edge)"), BlendFrontNearCm);
			case EBlendSpeed::Crawl:
				return TEXT("the crawl speed");
			case EBlendSpeed::Starting:
			default:
				return TEXT("starting");
		}
	}
	// Stepping: the drive a phase asked for, or held while the lifts move.
	if (FrontCreepCmS > 0.0f)
	{
		return TEXT("the front omni wheels' pull at the creep speed, the translators bringing the drive wheels aft");
	}
	if (Phase == EPhase::DriveOver && bPowered)
	{
		return TEXT("held by the front omni wheels' hubs: the drive wheels at their mark");
	}
	if (bDriveWheels || bDriveFront)
	{
		if (Phase == EPhase::Recentre)
		{
			return TEXT("the translators' plates: the drive wheels roll with them, the chassis stays");
		}
		return bDriveApproach ? TEXT("the approach speed") : TEXT("the creep speed");
	}
	return FString::Printf(TEXT("held for %s%s"), RammpGen1CurbPhaseLabel(Phase), Moving() ? TEXT(": the lifts moving") : TEXT(""));
}

FString URammsRammpGen1CurbController::BlendStopWords(const FBlendStop& Stop) const
{
	switch (Stop.For)
	{
		case EBlendStopFor::Height:
			return TEXT("the chassis to reach its crossing height");
		case EBlendStopFor::Clear:
		{
			const TCHAR* Who = Stop.Support == ESupport::Front ? TEXT("front omni wheels")
				: Stop.Support == ESupport::Drive			   ? TEXT("drive wheels")
															   : TEXT("rear omni wheels");
			return FString::Printf(TEXT("the %s to clear %s (%.1f cm to go)"), Who, bClimb ? TEXT("the curb") : TEXT("the upper level"),
				FMath::Max(0.0f, Config.BlendClearCm - LowGap(Stop.Support, Stop.LevelZ)));
		}
		case EBlendStopFor::FrontDownFirst:
			return bClimb ? TEXT("the front omni wheels to be down on the curb, before the drive wheels go up")
						  : TEXT("the front omni wheels to be down on the road, before the drive wheels go up");
		case EBlendStopFor::DriveDownFirst:
			return bClimb ? TEXT("the drive wheels down on the curb and the translators aft, before the rear omni wheels go up")
						  : TEXT("the drive wheels down on the road and the translators aft, before the rear omni wheels go up");
		case EBlendStopFor::None:
		default:
			return FString();
	}
}

void URammsRammpGen1CurbController::StopLevelling()
{
	if (!bLevel)
	{
		return;
	}
	Lifts[RearLiftLift].Cmd += RearTrimRad;
	Lifts[RearLiftLift].Goal = Lifts[RearLiftLift].Cmd;
	RearTrimRad = 0.0f;
	bLevel = false;
}

float URammsRammpGen1CurbController::HeightNow(ESupport S) const
{
	float				Angle = 0.0f;
	const TArray<int32> Ids = LiftsOf(S);
	for (int32 Index : Ids)
	{
		Angle += Base->GetMotorValue(Lifts[Index].Motor);
	}
	return RammpGen1CurbTable(TableOf(S)).HeightAt(Angle / Ids.Num());
}

bool URammsRammpGen1CurbController::AngleFor(ESupport S, float HeightCm, float& OutAngle, FString& OutWhy) const
{
	const RammsRammpGen1Curb::FSupportTableView T = RammpGen1CurbTable(TableOf(S));
	if (T.AngleFor(HeightCm, OutAngle))
	{
		return true;
	}
	OutWhy = FString::Printf(TEXT("the %s cannot reach %.1f cm (%.1f..%.1f)"),
		S == ESupport::Drive ? TEXT("drive wheels") : S == ESupport::Front ? TEXT("front omni wheels")
																		   : TEXT("rear omni wheels"),
		HeightCm,
		T.MinHeight(), T.MaxHeight());
	return false;
}

float URammsRammpGen1CurbController::PitchRad() const
{
	const USceneComponent* Chassis = Body(Config.ChassisBody);
	return Chassis ? FMath::Asin(FMath::Clamp(static_cast<float>(Chassis->GetForwardVector().Z), -1.0f, 1.0f)) : 0.0f;
}

float URammsRammpGen1CurbController::ComAheadOfAxleCm() const
{
	const USceneComponent* Chassis = Body(Config.ChassisBody);
	if (!Chassis)
	{
		return 0.0f;
	}
	const float Fixed = Along(Chassis->GetComponentTransform().TransformPosition(FixedComLocal()));
	const float L = Along(BodyPos(Config.DriveWheelLeftBody)), R = Along(BodyPos(Config.DriveWheelRightBody));
	const float Off = Config.DriveAssemblyComFromHubCm;
	return RammsRammpGen1Curb::CentreOfMass(Config.FixedMassKg, Fixed, Config.DriveAssemblyMassKg, L + Off, R + Off) - 0.5f * (L + R);
}

// --- IRammsStopParticipant ----------------------------------------------------

bool URammsRammpGen1CurbController::AllowsControlWhileStopped(FName Id) const
{
	return Id.ToString().StartsWith(TEXT("curb.view."));
}

void URammsRammpGen1CurbController::OnRobotStopped(ERammsStopCause Cause)
{
	ResetAssistStops();
	// A crossing with a wheel already gone up for the curb, as the stop finds it: taken up from here when it is asked
	// for again (FStoppedCrossing). One with nothing across yet is begun again from where it stands (RetryHere).
	if (IsCrossing() && CrossedAny() && Base)
	{
		RecordStoppedCrossing();
	}
	else if ((IsCrossing() || bStartPending) && !(bTakeUpPending && Stopped.bValid))
	{
		Stopped = FStoppedCrossing(); // nothing across: the retry where it stands is the way on
	}
	// (A take-up asked for and not yet begun -- the curb mode's stance still being taken -- keeps the crossing it was
	// to take up: the robot still stands astride the curb where that one stopped.)
	bTakeUpPending = false;
	// A crossing (or one asked for and not begun) ends where it stands: every lift left where the robot base
	// holds it. With the drive wheels up it holds on the front hubs until they are down (Finish).
	Abort(Cause == ERammsStopCause::EmergencyStop ? TEXT("emergency stop") : TEXT("power lost"));
	StickInput = FVector::ZeroVector;
	// (Kept through a power restore, which makes this controller cold and may hand the robot to another mode.)
	bStoppedWheelsUp = bHoldUntilDown || bHubsUntilDown;
	StoppedAtSimTime = Base ? Base->GetSimulationTime() : -1.0;
}

void URammsRammpGen1CurbController::OnRobotStopCleared()
{
	// Its lifts' commands are what the robot base holds them at: nothing moves when its tick goes on.
	if (Base)
	{
		for (FLift& L : Lifts)
		{
			float Command = 0.0f;
			if (!L.Motor.IsNone() && Base->GetMotorCommand(L.Motor, Command))
			{
				L.Cmd = L.Goal = Command;
			}
		}
		// A stopped crossing kept to be taken up: where the stop has left each lift, held -- not where it read as
		// the latch was set (a lift moving then ran on by its frame and its braking) -- is what a lift moved by hand
		// since is told from.
		if (Stopped.bValid)
		{
			for (int32 i = 0; i < NumLifts; ++i)
			{
				float Held = 0.0f;
				Stopped.HeldAt[i] = Base->GetMotorCommand(Lifts[i].Motor, Held) ? Held : Base->GetMotorValue(Lifts[i].Motor);
			}
		}
	}
	LastSimTime = -1.0;
	if (bHubsUntilDown && bModeActive)
	{
		// Power is back and this mode still has the robot: as after an emergency stop.
		bHubsUntilDown = false;
		bHoldUntilDown = true;
	}
	if (bHoldUntilDown)
	{
		// A crossing stopped with the drive wheels up holds on the front hubs until they are down: asked as the
		// stop latched (Finish), the robot base refused it, and nothing asks again while the wheels stay up.
		HoldWheels(true);
	}
	else if (bHubsUntilDown)
	{
		// Power is back and another mode has the robot (the selector's cold start): that mode drives the drive
		// wheels, which carry nothing while they are up. The front hubs are held at rest under it.
		HoldFrontHubs(true);
	}
}

void URammsRammpGen1CurbController::HoldFrontHubs(bool bHold)
{
	if (!Base || !bPowered)
	{
		return;
	}
	for (FName M : { Config.FrontOmniLeft, Config.FrontOmniRight })
	{
		if (bHold)
		{
			Base->SetMotorVelocityCommand(M, 0.0f); // (from the torque it has: HoldWheels)
		}
		else
		{
			Base->ClearMotorVelocityCommand(M);
			Base->SetMotorCommand(M, 0.0f); // freewheel
		}
	}
	bFrontHubsHeld = bHold;
}

void URammsRammpGen1CurbController::OnRobotPowerRestored()
{
	// As at BeginPlay: idle, the lifts where their brakes held them (the base's commands), nothing to hand back or
	// try again, the switches as authored. A crossing must be asked for again. One thing is not forgotten: a
	// robot that lost power with its drive wheels up still stands on its front omni wheels, and their hubs are
	// held until the operator has the drive wheels down -- whichever mode has the robot by then (a drive mode
	// selector makes its first mode the active one as power comes back, and that mode's stick turns only the
	// lifted drive wheels). The hold is asked as the stop is left (OnRobotStopCleared). Not after a simulation
	// reset, which has the robot back at its start.
	const double Now = Base ? Base->GetSimulationTime() : -1.0;
	const bool	 bResetSince = Now >= 0.0 && StoppedAtSimTime >= 0.0 && Now < StoppedAtSimTime - 1e-9;
	bHubsUntilDown = bStoppedWheelsUp && !bResetSince && bPowered;
	// (The crossing the stop ended stays where it stood, to be taken up when asked -- not after a simulation reset.)
	if (bResetSince)
	{
		Stopped = FStoppedCrossing();
	}
	bTakeUpPending = false;
	bStoppedWheelsUp = false;
	bHoldUntilDown = false;
	bHoldContact[0] = bHoldContact[1] = false;
	bStartPending = false;
	bHandBackWarned = false;
	bCentreOnHandBack = false;
	bRetryable = false;
	PendingEnd = EEnd::None;
	Phase = ERammsRammpGen1CurbPhase::Idle;
	Status.Reset();
	if (bHubsUntilDown)
	{
		LastEnd = EEnd::Stopped;
		Status = TEXT("power lost (the drive wheels are up: the front hubs are held until they are down; the lifts are free)");
	}
	else if (Stopped.bValid)
	{
		LastEnd = EEnd::Stopped; // astride the curb still: the status says how to go on, or back off
		Status = TEXT("power lost");
	}
	else
	{
		LastEnd = EEnd::None; // nothing of the crossing before is told any more
	}
	StartRefusal.Reset();
	WaitWhy.Reset();
	StickInput = FVector::ZeroVector;
	if (Base)
	{
		for (FLift& L : Lifts)
		{
			float Command = 0.0f;
			if (!L.Motor.IsNone() && Base->GetMotorCommand(L.Motor, Command))
			{
				L.Cmd = L.Goal = Command;
			}
		}
	}
	if (AssistWatch.IsValid())
	{
		AssistWatch->Reset();
	}
	ResetAssistStops();
	if (Meter.IsValid())
	{
		Meter.Reset();
	}
	Assist = AuthoredAssist;
	Style = AuthoredStyle;
	LastSimTime = -1.0;
}
