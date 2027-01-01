// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbAssist.h"

#include "RammsControlIds.h"
#include "RammsCurbNegotiationTypes.h"
#include "RammsDifferentialDriveController.h"
#include "RammsDriveMode.h"
#include "RammsHolonomicDriveController.h"
#include "RammsRobotControlSurfaceComponent.h"

namespace RammsCurb
{
	FName AssistControlId()
	{
		return FName("curb.assist");
	}

	FRammsControlAxis MakeAssistControl(bool bOn, int32 Order)
	{
		FRammsControlAxis Switch;
		Switch.Id = AssistControlId();
		Switch.Group = FName("Curb");
		Switch.DisplayName = NSLOCTEXT("Ramms", "CurbAssist", "Curb assist");
		Switch.Kind = ERammsControlKind::Enum;
		Switch.Units = ERammsControlUnits::None;
		Switch.Order = Order;
		Switch.EnumLabels = { NSLOCTEXT("Ramms", "CurbAssistOff", "Off"), NSLOCTEXT("Ramms", "CurbAssistOn", "On") };
		Switch.Range = FVector2D(0.0, 1.0);
		Switch.DefaultValue = bOn ? 1.0f : 0.0f;
		return Switch;
	}

	FName OverrideControlId()
	{
		return FName("curb.override");
	}

	FRammsControlAxis MakeOverrideControl(int32 Order)
	{
		FRammsControlAxis Go;
		Go.Id = OverrideControlId();
		Go.Group = FName("Curb");
		Go.DisplayName = NSLOCTEXT("Ramms", "CurbOverride", "Drive on over the curb");
		Go.Kind = ERammsControlKind::Action;
		Go.Units = ERammsControlUnits::None;
		Go.bReadback = false;
		Go.Order = Order;
		return Go;
	}

	FName StatusControlId()
	{
		return FName("curb.status");
	}

	FRammsControlAxis MakeStatusControl(int32 Order)
	{
		FRammsControlAxis Status;
		Status.Id = StatusControlId();
		Status.Group = FName("Curb");
		Status.DisplayName = NSLOCTEXT("Ramms", "CurbStatus", "Curb status");
		Status.Kind = ERammsControlKind::Text;
		Status.Units = ERammsControlUnits::None;
		Status.bReadOnly = true;
		Status.Order = Order;
		Status.Range = FVector2D(0.0, static_cast<double>(ERammsControlTextSeverity::Fault));
		return Status;
	}

	float AssistStopRoomCm(float SpeedCmS, float DecelCmS2, float RunOnSeconds, float MarginCm)
	{
		const double V = FMath::Max(0.0, static_cast<double>(SpeedCmS));
		const double A = FMath::Max(1.0, static_cast<double>(DecelCmS2));
		return static_cast<float>(V * FMath::Max(0.0, static_cast<double>(RunOnSeconds)) + V * V / (2.0 * A) + FMath::Max(0.0f, MarginCm));
	}

	bool AssistStartsNow(const FRammsCurbAssist& Assist, float EdgeAheadCm, float RoomCm, float NeedCm)
	{
		return EdgeAheadCm <= Assist.TriggerDistanceCm || RoomCm <= NeedCm;
	}

	float AssistReachCm(const FRammsCurbAssist& Assist, float NeedCm, float HubsToStopCm)
	{
		return FMath::Max(Assist.TriggerDistanceCm, NeedCm + FMath::Max(0.0f, HubsToStopCm));
	}

	float AssistEntryCapCmS(float EdgeAheadCm, float TriggerCm, float EntryCmS, float SpeedCmS, float DecelCmS2, float LagSeconds)
	{
		const double Entry = FMath::Max(0.0, static_cast<double>(EntryCmS));
		const double Room = static_cast<double>(EdgeAheadCm) - static_cast<double>(TriggerCm) - FMath::Max(0.0, static_cast<double>(SpeedCmS)) * FMath::Max(0.0, static_cast<double>(LagSeconds));
		return static_cast<float>(FMath::Sqrt(Entry * Entry + 2.0 * FMath::Max(1.0, static_cast<double>(DecelCmS2)) * FMath::Max(0.0, Room)));
	}

	void FAssistWatch::Reset()
	{
		bArmed = true;
		ScanLeft = 0.0;
	}

	bool FAssistWatch::Step(const FRammsCurbAssist& Assist, const FRammsCurbStick& Stick, double Forward, double Dt)
	{
		if (!Assist.bEnabled)
		{
			Reset();
			return false;
		}
		if (!bArmed)
		{
			bArmed = Forward < Stick.ReleaseFraction; // let go (or pulled back): it may look again
			ScanLeft = 0.0;
			return false;
		}
		if (Forward < Stick.EngageFraction)
		{
			ScanLeft = 0.0; // the next push forward looks at once
			return false;
		}
		ScanLeft -= Dt;
		if (ScanLeft > 1.0e-6) // the interval to within rounding: ticks that add up to it do not wait one more
		{
			return false;
		}
		ScanLeft = Assist.ScanIntervalSeconds;
		return true;
	}

	void FAssistWatch::CrossingEnded(bool bFinished)
	{
		bArmed = bFinished;
		ScanLeft = 0.0;
	}

	FString StepWords(const rammp::curb::StepInWay& Step)
	{
		if (!Step.found)
		{
			return TEXT("no step ahead");
		}
		if (Step.out_of_view)
		{
			return FString::Printf(TEXT("a drop %.0f cm ahead with no ground in view below it"), Step.ahead_cm);
		}
		return FString::Printf(TEXT("a %.0f cm step %s %.0f cm ahead"), FMath::Abs(Step.height_cm), Step.height_cm > 0.0f ? TEXT("up") : TEXT("down"), Step.ahead_cm);
	}

	namespace
	{
		/** The stick further forward than this drives the robot (the drive modes' dead zone is as wide). */
		constexpr double DrivesForward = 0.05;
		/** What the drive mode is asked each tick stands a little longer than one (s). */
		constexpr float AskSeconds = 0.25f;
		/** As fast as a robot picks up speed, until it is seen how fast (cm/s^2). */
		constexpr double SetsOffCmS2 = 150.0;
		/** How long after it is asked to a differential drive's stop takes hold (s). */
		constexpr double StopLagSeconds = 0.05;
		/** No look goes further ahead than this (cm): where a robot that hardly brakes needs more, it is stopped for what it sees. */
		constexpr double FurthestLookCm = 1000.0;
		/** Stopped, what it is stopped for may read this much further off at the next look (cm): the robot rocks as it stops. */
		constexpr float StoppedMoreCm = 10.0f;
	} // namespace

	IRammsDriveMode* ActiveDriveMode(const AActor* Owner, const UObject* Self)
	{
		if (!Owner)
		{
			return nullptr;
		}
		for (UActorComponent* C : Owner->GetComponents())
		{
			IRammsDriveMode* Mode = Cast<IRammsDriveMode>(C);
			if (Mode && C != Self && Mode->IsDriveModeActive())
			{
				return Mode;
			}
		}
		return nullptr;
	}

	bool HeldStraight(const URammsRobotControlSurfaceComponent* Surface, const FRammsCurbStick& Stick, FString& OutWhy)
	{
		if (!Surface || !Stick.bRequired)
		{
			return true;
		}
		const double Forward = Surface->GetControlValue(RammsControlIds::Drive::Forward());
		const double Side = FMath::Sqrt(FMath::Square(static_cast<double>(Surface->GetControlValue(RammsControlIds::Drive::Turn())))
			+ FMath::Square(static_cast<double>(Surface->GetControlValue(RammsControlIds::Drive::Strafe()))));
		if (FMath::RadiansToDegrees(FMath::Atan2(Side, Forward)) <= Stick.ForwardSectorDeg)
		{
			return true;
		}
		OutWhy = TEXT("the stick is held to one side: straight ahead it takes the robot over the curb");
		return false;
	}

	FName AssistRequester()
	{
		return FName(TEXT("curb.assist"));
	}

	FAssistBrakes BrakesOf(const IRammsDriveMode* Mode, double ElseDecelCmS2, double LagSeconds, double TickSeconds, double RadiusCm)
	{
		FAssistBrakes Out;
		Out.DecelCmS2 = ElseDecelCmS2;
		Out.LagSeconds = TickSeconds + LagSeconds;
		Out.RadiusCm = RadiusCm;
		if (const URammsDifferentialDriveController* Differential = Cast<URammsDifferentialDriveController>(Mode))
		{
			Out.DecelCmS2 = Differential->GetStopDecelerationNowCmS2(1.0f);
			Out.EaseInSeconds = Differential->BrakeDeceleration > 0.0f ? Differential->BrakeRampInSeconds : 0.0f;
			Out.LagSeconds = TickSeconds + StopLagSeconds; // (its stop is a torque on its wheels: no speed for them to follow)
		}
		else if (const URammsHolonomicDriveController* Holonomic = Cast<URammsHolonomicDriveController>(Mode))
		{
			// (Its stop is never softer, but where one that is has been set.)
			Out.DecelCmS2 = Holonomic->StopDeceleration > 0.0f ? FMath::Min(Holonomic->StopDeceleration, Holonomic->HandOverAcceleration) : Holonomic->HandOverAcceleration;
		}
		return Out;
	}

	void FAssistStop::Reset(IRammsDriveMode* Mode)
	{
		if (bAsking && Mode)
		{
			Mode->HoldBackForward(AssistRequester(), 0.0f);
			Mode->SetDriveSpeedScale(AssistRequester(), 1.0f, 0.0f);
		}
		*this = FAssistStop();
	}

	bool FAssistStop::Step(const FRammsCurbAssist& Assist, const FRammsCurbStick& Stick, const FTick& Tick, IRammsDriveMode* Mode)
	{
		if (!Assist.bEnabled || !Assist.bStopAtRefused || !Mode)
		{
			Reset(Mode);
			return false;
		}
		if (Tick.Dt > 0.0)
		{
			// (Put elsewhere since, it did not drive there, and what it saw is not ahead of it.)
			const double Along = bPlaced ? FVector2D::DotProduct(Tick.At - LastAt, Tick.Heading) : 0.0;
			const bool	 bDrove = FMath::Abs(Along) < 50.0;
			SpeedCmS = bDrove ? Along / Tick.Dt : 0.0;
			Seen.bValid = Seen.bValid && bDrove;
			Seen.Step.ahead_cm -= static_cast<float>(Along);
			if (Core.is_stopped())
			{
				StoppedAheadCm = FMath::Max(0.0f, StoppedAheadCm - static_cast<float>(Along)); // (on, while it is braked; or back)
			}
			TickSeconds = Tick.Dt;
			LastAt = Tick.At;
			bPlaced = true;
		}
		const rammp::curb::StopShortState Was = Core.get_state();
		rammp::curb::StopShortSpec		  Spec;
		Spec.override_hold_seconds = Assist.OverrideHoldSeconds;
		Spec.override_reach_cm += StoppedAheadCm; // (past it: wherever the robot drives on from)
		rammp::curb::StopShort::Tick T;
		T.dt = Tick.Dt;
		T.forward = Tick.Forward;
		T.speed_cm_s = SpeedCmS;
		T.at = ToLib(Tick.At);
		T.heading = ToLib(Tick.Heading);
		Core.step(Spec, ToLib(Stick), T);
		if (Was != Core.get_state())
		{
			if (Core.is_overridden())
			{
				News = TEXT("the stick held forward: driving on over it");
			}
			// What was seen is behind the robot, to one side of it, or what the rider drives on over: looked at afresh.
			Seen = FSeen();
			LookLeft = 0.0;
		}
		const bool bDriven = Tick.Forward > DrivesForward;
		AskedCmS = Mode->GetAskedSpeedCmS();
		Seen.bValid = Seen.bValid && bDriven;
		StopIfDue(Assist);
		Ask(Assist, Mode);
		if (!bDriven)
		{
			LookLeft = 0.0; // the next push looks at once
			bSaid = false;
			LookSpeedCmS = SpeedCmS;
			return false;
		}
		LookLeft -= Tick.Dt;
		if (LookLeft > 1.0e-6 && !Tick.bWatchLooks)
		{
			return false;
		}
		LookLeft = Assist.ScanIntervalSeconds;
		return true;
	}

	void FAssistStop::Ask(const FRammsCurbAssist& Assist, IRammsDriveMode* Mode)
	{
		if (Core.is_stopped())
		{
			bAsking = true;
			if (!Mode->HoldBackForward(AssistRequester(), AskSeconds))
			{
				Core.reset(); // (a mode that cannot be held back: not said to be stopped)
			}
			return;
		}
		if (!bAsking && !Core.is_overridden())
		{
			return;
		}
		Mode->HoldBackForward(AssistRequester(), 0.0f);
		const float Asked = Mode->GetAskedSpeedCmS();
		const bool	bSlowly = Core.is_overridden() && Assist.OverrideSpeedCmS > 0.0f;
		Mode->SetDriveSpeedScale(AssistRequester(), bSlowly && Asked > Assist.OverrideSpeedCmS ? Assist.OverrideSpeedCmS / Asked : 1.0f, AskSeconds);
		bAsking = Core.is_overridden();
	}

	float FAssistStop::BeginLook(const FRammsCurbAssist& Assist, const FAssistBrakes& Brakes)
	{
		GainCmS2 = FMath::Max(SetsOffCmS2, (SpeedCmS - LookSpeedCmS) / FMath::Max(0.02, static_cast<double>(Assist.ScanIntervalSeconds)));
		LookSpeedCmS = SpeedCmS;
		Braked = Brakes;
		const double Need = FMath::Min(RoomCm(Assist, Assist.ScanIntervalSeconds), FurthestLookCm);
		return static_cast<float>(Core.is_stopped() ? FMath::Max(Need, static_cast<double>(StoppedAheadCm + StoppedMoreCm)) : Need);
	}

	void FAssistStop::Found(EAssistFound What, const FString& InWhy, bool bWaiting, const FRammsCurbAssist& Assist, TFunctionRef<rammp::curb::StepInWay()> InTheWay)
	{
		if (What == EAssistFound::Done || Core.is_overridden())
		{
			return;
		}
		Seen = FSeen();
		if (What != EAssistFound::Clear)
		{
			Seen.Step = InTheWay();
		}
		if (!Seen.Step.found)
		{
			Core.clear();
			return;
		}
		Seen.bValid = true;
		Seen.What = What;
		Seen.Why = What == EAssistFound::NoneAcross ? StepWords(Seen.Step) + TEXT(" on one side of the robot's way: turn to face it")
			: What == EAssistFound::NotAsked		? StepWords(Seen.Step) + (bWaiting ? TEXT(", and the stick still held forward from the crossing before") : TEXT(": push the stick further forward to see whether it can be crossed"))
													: InWhy;
		if (!Core.is_stopped())
		{
			StopIfDue(Assist);
		}
		else if (What != EAssistFound::NotAsked && (!bSaid || What != Said))
		{
			// Said once, and again on the next push or for another reason: how far off it is changes with every look. (Not
			// looked at to be crossed, it is stopped for what was said then.)
			Refused(Seen.Step, Seen.Why);
			Said = What;
		}
	}

	double FAssistStop::RoomCm(const FRammsCurbAssist& Assist, double AfterSeconds) const
	{
		// The speed it may have by the time it brakes, the stick asking for more: gained as since the last look, or as it sets off.
		const double Fastest = AskedCmS < 0.0 ? TNumericLimits<double>::Max() : AskedCmS;
		const double Then = FMath::Max(SpeedCmS, FMath::Min(Fastest, SpeedCmS + GainCmS2 * (AfterSeconds + TickSeconds + Braked.LagSeconds)));
		return Braked.RadiusCm + rammp::curb::stop_room(Then, Braked.DecelCmS2, Braked.EaseInSeconds, AfterSeconds + Braked.LagSeconds, Assist.StopShortCm);
	}

	void FAssistStop::StopIfDue(const FRammsCurbAssist& Assist)
	{
		// What a look has seen, as near as it is by now: between looks too, or a robot that picks up speed would be stopped far
		// too soon, for what it may do before the next.
		if (Seen.bValid && !Core.is_stopped() && Seen.Step.ahead_cm <= RoomCm(Assist, 0.0))
		{
			Refused(Seen.Step, Seen.Why);
			Said = Seen.What;
		}
	}

	void FAssistStop::Refused(const rammp::curb::StepInWay& Step, const FString& InWhy)
	{
		if (!Step.found || Core.is_overridden())
		{
			return;
		}
		if (!Core.is_stopped())
		{
			Core.stop();
			StoppedAheadCm = Step.ahead_cm;
			News = FString::Printf(TEXT("stopping the robot short of it: %s"), *InWhy);
		}
		Why = InWhy;
		Said = EAssistFound::Refused;
		bSaid = true;
	}

	bool FAssistStop::DriveOn()
	{
		if (!Core.drive_on())
		{
			return false;
		}
		News = TEXT("driving on over it, as asked");
		return true;
	}

	FString FAssistStop::Words(const FRammsCurbAssist& Assist) const
	{
		if (Core.is_stopped())
		{
			return FString::Printf(TEXT("Stopped: %s. Turn or back away; or, to drive on all the same, let go of the stick and then hold it forward for %.2g s."), *Why,
				Assist.OverrideHoldSeconds);
		}
		return Core.is_overridden() ? TEXT("Driving on as asked, not crossing: ") + Why : FString();
	}

	bool FAssistStop::TakeNews(FString& OutNews)
	{
		OutNews = MoveTemp(News);
		News.Reset();
		return !OutNews.IsEmpty();
	}

	FStickPairs StickPairs(FName SideAxis)
	{
		FStickPairs Out;
		if (SideAxis == RammsControlIds::Drive::Strafe())
		{
			Out.Forward = RammsControlIds::Drive::Strafe();
			Out.Strafe = RammsControlIds::Drive::Forward();
		}
		else
		{
			Out.Forward = RammsControlIds::Drive::Turn();
			Out.Turn = RammsControlIds::Drive::Forward();
		}
		return Out;
	}
} // namespace RammsCurb
