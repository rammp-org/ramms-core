// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbAssist.h"

#include "RammsControlIds.h"
#include "RammsCurbNegotiationTypes.h"
#include "RammsDifferentialDriveController.h"
#include "RammsDriveMode.h"
#include "RammsDriveModeSelector.h"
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

	FString StepWords(const rammp::curb::StepInWay& Step, bool bHowFar, bool bBehind)
	{
		if (!Step.found)
		{
			return bBehind ? TEXT("no step behind") : TEXT("no step ahead");
		}
		const FString Ahead = bHowFar ? FString::Printf(TEXT(" %.0f cm %s"), Step.ahead_cm, bBehind ? TEXT("behind") : TEXT("ahead")) : FString();
		if (Step.out_of_view)
		{
			return FString::Printf(TEXT("a drop%s with no ground in view below it"), *Ahead);
		}
		return FString::Printf(TEXT("a %.0f cm step %s%s"), FMath::Abs(Step.height_cm), Step.height_cm > 0.0f ? TEXT("up") : TEXT("down"), *Ahead);
	}

	namespace
	{
		/** The stick further forward than this drives the robot (the drive modes' dead zone is as wide). */
		constexpr double DrivesForward = 0.05;
		/** What the drive mode is asked each tick stands this long (s), or for so many ticks where they are longer: it may have
		 *  ticked already on this one. */
		constexpr double AskedForSeconds = 0.25;
		constexpr double AskedForTicks = 3.0;
		/** As fast as a holonomic drive picks up speed: it drives what it is asked at once (cm/s^2). */
		constexpr double AtOnceCmS2 = 800.0;
		/** How long after it is asked to a differential drive's stop takes hold (s). */
		constexpr double StopLagSeconds = 0.05;
		/** No look goes further ahead than this (cm): where a robot that hardly brakes needs more, it is stopped for what it sees. */
		constexpr double FurthestLookCm = 1000.0;
		/** Stopped, what it is stopped for may read this much further off at the next look (cm): the robot rocks as it stops. */
		constexpr float StoppedMoreCm = 10.0f;
		/** Stopped this much further off than it is to stand (cm), it is let closer: this fast at least (cm/s), and as fast as it
		 *  stops from in this share of what is left. From further off than the last (cm), as any other time. */
		constexpr double CloserFromCm = 20.0;
		constexpr double CloserLeastCmS = 20.0;
		constexpr double CloserShare = 0.5;
		constexpr double CloserToCm = 200.0;
		/** Followed this long after it has come to rest (s), slower than this (cm/s). */
		constexpr double FollowSeconds = 0.5;
		constexpr double AtRestCmS = 3.0;
		/** It was put elsewhere where it is further off than it can have driven: this (cm), and so fast (cm/s). */
		constexpr double PutElsewhereCm = 50.0;
		constexpr double FasterThanCmS = 300.0;
		/** Turning or sliding stopped short of a step, the robot's tyres keep this far off it (cm); what they gain before it is
		 *  looked for again, this often (s), at most (cm/s^2). The furthest a wheel is from where a robot turns about (cm). */
		constexpr double BesideShortCm = 3.0;
		constexpr double BesideHeldMostCm = 30.0; // as far as it is remembered what it was held from
		constexpr double BesideHeldMoreCm = 4.0; // once it is held back, before it is let go that way again
		constexpr double BesideSeconds = 0.05;
		constexpr double BesideGainCmS2 = 100.0;
		constexpr double RimCm = 60.0;
		/** Within this of where it was last stopped (cm), a robot is kept from being turned into what it stopped for too. */
		constexpr double NearCm = 150.0;
		/** Slower ahead than this (cm/s), it turns where it is, or nearly. */
		constexpr double AsideOnlyCmS = 30.0;
		/** Driven on, the robot is over the curb with its rearmost wheels this far past it (cm). */
		constexpr double OverCm = 20.0;
		/** The rider is told that driving over a drop of more than this may tip the robot over (cm): nothing looks at whether it does. */
		constexpr float TipsFromCm = 10.0f;
		/** Turned this far from how it was stopped, what it was stopped for is no longer that way (the cosine of 60 deg). */
		constexpr double TurnedAwayCos = 0.5;
		/** Turned or moved this much since the reason was last given, it is given again (the cosine of 1 deg; cm). */
		constexpr double SaidAgainCos = 0.99985;
		constexpr double SaidAgainCm = 2.0;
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

	FVector RiderStick(const URammsRobotControlSurfaceComponent* Surface)
	{
		return Surface ? FVector(Surface->GetControlValue(RammsControlIds::Drive::Forward()), Surface->GetControlValue(RammsControlIds::Drive::Turn()),
				   Surface->GetControlValue(RammsControlIds::Drive::Strafe()))
					   : FVector::ZeroVector;
	}

	void SetWayInput(rammp::curb::StepInWayInput& In, const FRammsCurbAssist& Assist, float RangeCm, const FCurbEdge* Before)
	{
		In.range_cm = RangeCm;
		In.least_cm = Assist.StopLeastStepCm;
		In.most_rise_cm = Assist.StopMostRiseCm;
		if (Before)
		{
			In.until_normal = ToLib(Before->Across);
			In.until_cm = static_cast<float>(FVector2D::DotProduct(Before->At - FromLib(In.origin), Before->Across));
		}
	}

	void SetBrakesOfWheels(FAssistBrakes& Brakes, const rammp::curb::StepInWayInput& In)
	{
		double Foremost = -TNumericLimits<double>::Max(), Rearmost = TNumericLimits<double>::Max(), Radius = 0.0;
		for (const rammp::curb::TerrainWheel& W : In.wheels)
		{
			const double Along = rammp::dot(rammp::xy(W.centre) - In.origin, In.heading);
			Foremost = FMath::Max(Foremost, Along);
			Rearmost = FMath::Min(Rearmost, Along);
			Radius = FMath::Max(Radius, static_cast<double>(W.radius_cm));
		}
		if (!In.wheels.empty())
		{
			Brakes.RadiusCm = Radius;
			Brakes.LengthCm = Foremost - Rearmost;
		}
	}

	FName AssistRequester(bool bBehind)
	{
		return bBehind ? FName(TEXT("curb.assist.back")) : FName(TEXT("curb.assist"));
	}

	FAssistBrakes BrakesOf(const IRammsDriveMode* Mode, double ElseDecelCmS2, double LagSeconds, double TickSeconds, bool bBehind)
	{
		FAssistBrakes Out;
		Out.DecelCmS2 = ElseDecelCmS2;
		Out.LagSeconds = TickSeconds + LagSeconds;
		if (const URammsDifferentialDriveController* Differential = Cast<URammsDifferentialDriveController>(Mode))
		{
			Out.DecelCmS2 = Differential->GetStopDecelerationNowCmS2(bBehind ? -1.0f : 1.0f);
			Out.EaseInSeconds = Differential->BrakeDeceleration > 0.0f ? Differential->BrakeRampInSeconds : 0.0f;
			Out.LagSeconds = TickSeconds + StopLagSeconds; // (its stop is a torque on its wheels: no speed for them to follow)
		}
		else if (const URammsHolonomicDriveController* Holonomic = Cast<URammsHolonomicDriveController>(Mode))
		{
			// (Its stop is never softer, but where one that is has been set.)
			Out.GainCmS2 = AtOnceCmS2;
			Out.DecelCmS2 = Holonomic->StopDeceleration > 0.0f ? FMath::Min(Holonomic->StopDeceleration, Holonomic->HandOverAcceleration) : Holonomic->HandOverAcceleration;
		}
		return Out;
	}

	FAssistBrakes BrakesNow(const AActor* Owner, const UObject* Self, const IRammsDriveMode* Mode, double ElseDecelCmS2, double LagSeconds, double TickSeconds, bool bBehind)
	{
		FAssistBrakes						 Out = BrakesOf(Mode, ElseDecelCmS2, LagSeconds, TickSeconds, bBehind);
		const URammsDriveModeSelector* const Selector = Owner ? Owner->FindComponentByClass<URammsDriveModeSelector>() : nullptr;
		if (!Selector || !Selector->IsSwitchingMode())
		{
			return Out;
		}
		for (const UActorComponent* C : Owner->GetComponents())
		{
			const IRammsDriveMode* const Other = Cast<IRammsDriveMode>(C);
			if (Other && Other != Mode && C != Self && (C->IsA<URammsDifferentialDriveController>() || C->IsA<URammsHolonomicDriveController>()))
			{
				const FAssistBrakes Its = BrakesOf(Other, ElseDecelCmS2, LagSeconds, TickSeconds, bBehind);
				Out.DecelCmS2 = FMath::Min(Out.DecelCmS2, Its.DecelCmS2);
				Out.EaseInSeconds = FMath::Max(Out.EaseInSeconds, Its.EaseInSeconds);
				Out.LagSeconds = FMath::Max(Out.LagSeconds, Its.LagSeconds);
				Out.GainCmS2 = FMath::Max(Out.GainCmS2, Its.GainCmS2);
			}
		}
		return Out;
	}

	void FAssistStop::Reset(IRammsDriveMode* Mode)
	{
		if (bHolding && Mode)
		{
			Mode->HoldBack(AssistRequester(bBehind), ERammsDriveWays::None, 0.0f);
		}
		if (bScaling && Mode)
		{
			Mode->SetDriveSpeedScale(AssistRequester(bBehind), 1.0f, 0.0f);
		}
		*this = FAssistStop(bBehind);
	}

	void FAssistStop::StepBehind(const FRammsCurbAssist& Assist, const FRammsCurbStick& Stick, const FTick& Tick, IRammsDriveMode* Mode, TFunctionRef<FAssistBrakes()> Brakes,
		TFunctionRef<rammp::curb::StepInWay(float)> InTheWay, TFunctionRef<double(float)> WayOver)
	{
		check(bBehind);
		const bool bLook = Step(Assist, Stick, Tick, Assist.bStopBehind ? Mode : nullptr);
		if (WantsWayOver())
		{
			SetWayOver(WayOver(WayOverRangeCm));
		}
		if (bLook && !IsDrivingOn())
		{
			const float Reach = BeginLook(Assist, Brakes());
			Found(EAssistFound::Refused, TEXT("curbs are crossed going forward only"), false, Assist, [&]() { return InTheWay(Reach); });
		}
	}

	bool FAssistStop::Step(const FRammsCurbAssist& Assist, const FRammsCurbStick& Stick, const FTick& AsItIs, IRammsDriveMode* Mode)
	{
		// (Backing is going forward the other way round.)
		FTick Tick = AsItIs;
		if (bBehind)
		{
			Tick.Forward = -AsItIs.Forward;
			Tick.Heading = -AsItIs.Heading;
			Tick.bWatchLooks = false;
		}
		if (!Assist.bEnabled || !Assist.bStopAtRefused || !Mode || !Mode->CanHoldBack())
		{
			Reset(Mode);
			return false;
		}
		// The simulation was set back, or the robot put elsewhere: nothing that was held or seen is of where it is now.
		if ((Tick.Clock >= 0.0 && Tick.Clock < LastClock)
			|| (bPlaced && FVector2D::Distance(Tick.At, LastAt) > PutElsewhereCm + FasterThanCmS * FMath::Max(Tick.Dt, Tick.Frame)))
		{
			Reset(Mode);
		}
		LastClock = Tick.Clock;
		ShortCm = Assist.StopShortCm;
		bDrivenNow = Tick.Forward > DrivesForward;
		SinceDriven = bDrivenNow ? 0.0 : SinceDriven + Tick.Dt;
		bBackingOn = Tick.Behind != nullptr && Tick.Behind->IsDrivingOn();
		AskSeconds = static_cast<float>(FMath::Max(AskedForSeconds, AskedForTicks * FMath::Max(Tick.Dt, Tick.Frame)));
		const bool bDriven = bDrivenNow;
		if (Tick.Dt > 0.0)
		{
			if (bPlaced)
			{
				const FVector2D Right(-Tick.Heading.Y, Tick.Heading.X);
				const double	Along = FVector2D::DotProduct(Tick.At - LastAt, Tick.Heading);
				SpeedCmS = Along / Tick.Dt;
				SlideCmS = FMath::Abs(FVector2D::DotProduct(Tick.At - LastAt, Right)) / Tick.Dt;
				RimCmS = RimCm * FMath::Abs(FVector2D::CrossProduct(LastHeading, Tick.Heading)) / Tick.Dt;
				Seen.Step.ahead_cm -= static_cast<float>(Along);
				if (Core.is_stopped() || bCloser)
				{
					StoppedAheadCm = FMath::Max(0.0f, StoppedAheadCm - static_cast<float>(Along)); // (on, while it is braked; or back)
				}
				if (!bSpeedKnown)
				{
					LookLeft = 0.0; // looked from a standstill until now
				}
				bSpeedKnown = true;
			}
			RestSeconds = !bDriven && FMath::Abs(SpeedCmS) < AtRestCmS ? RestSeconds + Tick.Dt : 0.0;
			TickSeconds = Tick.Dt;
			LastAt = Tick.At;
			LastHeading = Tick.Heading;
			bPlaced = true;
		}
		bFollowing = RestSeconds < FollowSeconds;
		if (Core.is_stopped())
		{
			StoppedAt = Tick.At;
			bStoppedHere = true;
			if (!StoppedHeading.IsSet())
			{
				StoppedHeading = Tick.Heading;
			}
		}
		const rammp::curb::StopShortState Was = Core.get_state();
		rammp::curb::StopShortSpec		  Spec;
		Spec.override_hold_seconds = Assist.OverrideHoldSeconds;
		Spec.override_reach_cm = (WayOverCm > 0.0 ? WayOverCm : StoppedAheadCm + Braked.LengthCm) + OverCm; // (until all of it is past it)
		rammp::curb::StopShort::Tick T;
		T.dt = Tick.Dt;
		T.forward = Tick.Forward;
		T.turn = Tick.Turn;
		T.strafe = Tick.Slide;
		T.speed_cm_s = SpeedCmS;
		T.at = ToLib(Tick.At);
		T.heading = ToLib(Tick.Heading);
		Core.step(Spec, ToLib(Stick), T);
		if (Core.is_overridden() && Tick.Forward < -DrivesForward)
		{
			Core.reset(); // the rider goes the other way instead: it was no word for that, nor to turn a wheel over what is there
		}
		if (Was != Core.get_state())
		{
			if (Core.is_overridden())
			{
				News = bBehind ? TEXT("the stick held back: backing on over it") : TEXT("the stick held forward: driving on over it");
				bWayOverDue = true;
			}
			// What was seen is behind the robot, to one side of it, or what the rider drives on over: looked at afresh.
			Seen = FSeen();
			LookLeft = 0.0;
			bCloser = Was == rammp::curb::StopShortState::STOPPED && !Core.is_overridden(); // (backed away from it)
		}
		AskedCmS = Mode->GetAskedSpeedCmS();
		Seen.bValid = Seen.bValid && bDriven;
		bCloser = bCloser && StoppedAheadCm < CloserToCm;
		// Braked harder than it was reckoned to (down a slope), it stands further off than it need: on, slowly.
		if (bStoppedDriving && Core.is_resting() && Seen.bValid && AskedCmS > 0.0 && Seen.Step.ahead_cm > Seen.Step.tyre_cm + Assist.StopShortCm + CloserFromCm)
		{
			StoppedAheadCm = Seen.Step.ahead_cm;
			StoppedTyreCm = Seen.Step.tyre_cm;
			Core.clear();
			bCloser = true;
		}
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
			bHolding = true;
			// (To the sides it is held for what is ahead and behind alike, by the one that looks ahead.)
			Mode->HoldBack(AssistRequester(bBehind), bBehind ? ERammsDriveWays::Back : ERammsDriveWays::Forward | (ERammsDriveWays::Sides & ~BesideFree), AskSeconds);
			return;
		}
		if (Core.is_overridden() || IsBackingOn())
		{
			BesideAsked = BesideFree = ERammsDriveWays::None;
			bBesideHeld = false;
		}
		// Not stopped, it may be turned or slid over an edge beside it all the same.
		const ERammsDriveWays Held = BesideAsked & ~BesideFree;
		if (bHolding || Held != ERammsDriveWays::None)
		{
			Mode->HoldBack(AssistRequester(bBehind), Held, AskSeconds);
			bHolding = Held != ERammsDriveWays::None;
		}
		// (Going back, as fast as it is asked.)
		const float Most = !bDrivenNow ? 0.0f
			: Core.is_overridden()	   ? Assist.OverrideSpeedCmS
			: bCloser				   ? static_cast<float>(CloserCmS())
									   : 0.0f;
		if (bScaling || Most > 0.0f)
		{
			const float Asked = Mode->GetAskedSpeedCmS();
			Mode->SetDriveSpeedScale(AssistRequester(bBehind), Most > 0.0f && Asked > Most ? Most / Asked : 1.0f, AskSeconds);
			bScaling = Most > 0.0f;
		}
	}

	float FAssistStop::BeginLook(const FRammsCurbAssist& Assist, const FAssistBrakes& Brakes)
	{
		GainCmS2 = FMath::Max(Brakes.GainCmS2, (SpeedCmS - LookSpeedCmS) / FMath::Max(0.02, static_cast<double>(Assist.ScanIntervalSeconds)));
		LookSpeedCmS = SpeedCmS;
		Braked = Brakes;
		const double Need = FMath::Min(RoomCm(Assist, Brakes.RadiusCm, Assist.ScanIntervalSeconds), FurthestLookCm);
		return static_cast<float>(Core.is_stopped() || bCloser ? FMath::Max(Need, static_cast<double>(StoppedAheadCm + StoppedMoreCm)) : Need);
	}

	void FAssistStop::Found(EAssistFound What, const FString& InWhy, bool bWaiting, const FRammsCurbAssist& Assist, TFunctionRef<rammp::curb::StepInWay()> InTheWay)
	{
		if (What == EAssistFound::Done || Core.is_overridden())
		{
			return;
		}
		Seen = FSeen();
		Seen.Step = InTheWay();
		if (!Seen.Step.found)
		{
			// (Somebody stands between: what it is stopped for is there still, unless the robot looks another way by now.)
			if (!Seen.Step.hidden || (StoppedHeading.IsSet() && FVector2D::DotProduct(LastHeading, StoppedHeading.GetValue()) < TurnedAwayCos))
			{
				Core.clear();
				bCloser = false;
			}
			return;
		}
		Seen.bValid = true;
		Seen.What = What;
		Seen.Why = What == EAssistFound::NoneAcross ? TEXT("it does not run right across the robot's way: turn to face it")
			: What == EAssistFound::Clear			? TEXT("it is in the way of the curb ahead")
			: What == EAssistFound::NotAsked		? (bWaiting ? TEXT("the stick is still held forward from the crossing before") : TEXT("push the stick further forward to see whether it can be crossed"))
													: *InWhy;
		if (!Core.is_stopped())
		{
			if (bCloser)
			{
				StoppedAheadCm = Seen.Step.ahead_cm;
				StoppedTyreCm = Seen.Step.tyre_cm;
			}
			StopIfDue(Assist);
		}
		else if (What != EAssistFound::NotAsked && (!bSaid || What != Said || FVector2D::Distance(LastAt, SaidAt) > SaidAgainCm || FVector2D::DotProduct(LastHeading, SaidHeading) < SaidAgainCos))
		{
			// Said once, and again on the next push, for another reason, or once the robot has been turned or moved: standing
			// still, the numbers in it waver with every look. (Not looked at to be crossed, it is stopped for what was said
			// then.)
			Refused(Seen.Step, Seen.Why);
			Said = What;
		}
	}

	bool FAssistStop::WantsTicks(const FTick& Tick) const
	{
		if (bBehind)
		{
			return Tick.Forward < 0.0 || Core.get_state() != rammp::curb::StopShortState::CLEAR || bCloser || bFollowing || IsNearStop();
		}
		return Tick.Forward > 0.0 || Core.get_state() != rammp::curb::StopShortState::CLEAR || bCloser || bFollowing || BesideAsked != ERammsDriveWays::None
			|| IsNearStop() || FMath::Abs(Tick.Turn) > DrivesForward || FMath::Abs(Tick.Slide) > DrivesForward;
	}

	bool FAssistStop::IsNearStop() const
	{
		return bStoppedHere && FVector2D::Distance(LastAt, StoppedAt) < NearCm;
	}

	bool FAssistStop::WantsLookBeside(const FTick& Tick) const
	{
		return !Core.is_overridden() && !IsBackingOn()
			&& (Core.is_stopped() || BesideAsked != ERammsDriveWays::None || FMath::Abs(Tick.Turn) > DrivesForward || FMath::Abs(Tick.Slide) > DrivesForward);
	}

	void FAssistStop::LookBeside(const FRammsCurbAssist& Assist, const FTick& Tick, const FAssistBrakes& Brakes, IRammsDriveMode* Mode,
		TFunctionRef<rammp::curb::StepInWay(float, double, double, bool)> Beside)
	{
		if (!Mode || !bPlaced || !WantsLookBeside(Tick))
		{
			return;
		}
		// Near what it was stopped for, whatever that is; elsewhere for a drop alone, and only as it turns or slides where it
		// is, or goes aside more than ahead, or is asked to: under way, its wheels go ahead more than aside. (Held, it does not turn: that is
		// looked at on.)
		const bool			  bBehindToo = Tick.Behind != nullptr && (Tick.Behind->IsAtStop() || Tick.Behind->IsNearStop());
		const bool			  bNear = IsAtStop() || IsNearStop() || bBehindToo;
		const bool			  bLooks = bNear || (BesideAsked & ~BesideFree) != ERammsDriveWays::None || SpeedCmS < FMath::Max(AsideOnlyCmS, RimCmS)
			|| FMath::Max(FMath::Abs(Tick.Turn), FMath::Abs(Tick.Slide)) >= Tick.Forward;
		const double		  Turn = bLooks && FMath::Abs(Tick.Turn) > DrivesForward ? FMath::Sign(Tick.Turn) : 0.0;
		const double		  Slide = bLooks && FMath::Abs(Tick.Slide) > DrivesForward ? FMath::Sign(Tick.Slide) : 0.0;
		const ERammsDriveWays TurnWay = Turn > 0.0 ? ERammsDriveWays::TurnRight : Turn < 0.0 ? ERammsDriveWays::TurnLeft
																							 : ERammsDriveWays::None;
		const ERammsDriveWays SlideWay = Slide > 0.0 ? ERammsDriveWays::SlideRight : Slide < 0.0 ? ERammsDriveWays::SlideLeft
																								 : ERammsDriveWays::None;
		BesideLeft -= Tick.Dt;
		if ((TurnWay | SlideWay) == BesideAsked && BesideLeft > 1.0e-6)
		{
			return;
		}
		const ERammsDriveWays Kept = BesideAsked & ~BesideFree;
		BesideAsked = TurnWay | SlideWay;
		BesideLeft = BesideSeconds;
		BesideFree = ERammsDriveWays::None;
		// Whether that way is free, as far as a wheel goes until it is stopped. Held, as far as it was held from, and more: at
		// rest it needs less room than it did, and would be let go again at once.
		const auto Free = [&](double CmS, ERammsDriveWays Way, double& HeldCm, double TurnBy, double SlideBy) {
			const bool	 bHeld = EnumHasAnyFlags(Kept, Way);
			const double After = BesideSeconds + Brakes.LagSeconds;
			const double Need = rammp::curb::stop_room(CmS + BesideGainCmS2 * After, Brakes.DecelCmS2, Brakes.EaseInSeconds, After, BesideShortCm);
			HeldCm = bHeld ? FMath::Max(FMath::Min(HeldCm, BesideHeldMostCm), Need) : Need;
			const rammp::curb::StepInWay Step = Beside(static_cast<float>(HeldCm + (bHeld ? BesideHeldMoreCm : 0.0)), TurnBy, SlideBy, !bNear);
			if (!Step.found)
			{
				return true;
			}
			BesideFor = StepWords(Step, false);
			return false;
		};
		if (Turn != 0.0 && Free(RimCmS, TurnWay, TurnHeldCm, Turn, 0.0))
		{
			BesideFree |= TurnWay;
		}
		// (A robot that slides drifts on a little too: not with what it stopped for as near as that.)
		const bool bDriftsBack = Tick.Behind != nullptr && Tick.Behind->IsTooNearToSlide(Assist);
		const bool bDrifts = bDriftsBack || IsTooNearToSlide(Assist);
		if (Slide != 0.0 && Free(SlideCmS, SlideWay, SlideHeldCm, 0.0, Slide) && !bDrifts)
		{
			BesideFree |= SlideWay;
		}
		else if (Slide != 0.0 && bDrifts)
		{
			BesideFor = bDriftsBack ? Tick.Behind->StoppedFor : StoppedFor;
		}
		bBesideHeld = BesideFree != BesideAsked;
		Ask(Assist, Mode);
	}

	double FAssistStop::RoomCm(const FRammsCurbAssist& Assist, double TyreCm, double AfterSeconds) const
	{
		// The speed it may have by the time it brakes, the stick asking for more: gained as since the last look, or as it sets off.
		const double Fastest = AskedCmS < 0.0 ? TNumericLimits<double>::Max() : bCloser ? FMath::Min(AskedCmS, CloserCmS())
																						: AskedCmS;
		const double Then = FMath::Max(SpeedCmS, FMath::Min(Fastest, SpeedCmS + GainCmS2 * (AfterSeconds + TickSeconds + Braked.LagSeconds)));
		return TyreCm + rammp::curb::stop_room(Then, Braked.DecelCmS2, Braked.EaseInSeconds, AfterSeconds + TickSeconds + Braked.LagSeconds, Assist.StopShortCm);
	}

	double FAssistStop::CloserCmS() const
	{
		const double Left = CloserShare * (static_cast<double>(StoppedAheadCm) - StoppedTyreCm - ShortCm);
		const double A = FMath::Max(1.0, Braked.DecelCmS2), T = A * (Braked.LagSeconds + Braked.EaseInSeconds + TickSeconds);
		return FMath::Max(CloserLeastCmS, FMath::Sqrt(T * T + 2.0 * A * FMath::Max(0.0, Left)) - T);
	}

	void FAssistStop::StopIfDue(const FRammsCurbAssist& Assist)
	{
		// What a look has seen, as near as it is by now: between looks too, or a robot that picks up speed would be stopped far
		// too soon, for what it may do before the next.
		if (Seen.bValid && !Core.is_stopped() && Seen.Step.ahead_cm <= RoomCm(Assist, Seen.Step.tyre_cm, 0.0))
		{
			Refused(Seen.Step, Seen.Why);
			Said = Seen.What;
			bStoppedDriving = true;
		}
	}

	void FAssistStop::Refused(const rammp::curb::StepInWay& Step, const FString& InWhy)
	{
		if (!Step.found || Core.is_overridden())
		{
			return;
		}
		StoppedFor = StepWords(Step, false);
		bMayTip = Step.out_of_view || Step.height_cm < -TipsFromCm;
		if (!Core.is_stopped())
		{
			Core.stop();
			StoppedHeading.Reset();
			bCloser = bStoppedDriving = false;
			StoppedAheadCm = Step.ahead_cm;
			StoppedTyreCm = Step.tyre_cm;
			News = FString::Printf(TEXT("stopping the robot short of %s: %s"), *StepWords(Step, true, bBehind), *InWhy);
		}
		Why = InWhy;
		Said = EAssistFound::Refused;
		bSaid = true;
		SaidAt = LastAt;
		SaidHeading = LastHeading;
	}

	bool FAssistStop::DriveOn()
	{
		if (!Core.drive_on())
		{
			return false;
		}
		News = bBehind ? TEXT("backing on over it, as asked") : TEXT("driving on over it, as asked");
		bWayOverDue = true;
		return true;
	}

	void FAssistStop::SetWayOver(double Cm)
	{
		bWayOverDue = false;
		WayOverCm = Cm;
	}

	FAssistStop* FAssistStop::Stopped(FAssistStop* Ahead, FAssistStop* Behind)
	{
		const bool bAhead = Ahead && Ahead->IsStopped(), bBack = Behind && Behind->IsStopped();
		if (bAhead && bBack)
		{
			return Behind->SinceDriven < Ahead->SinceDriven ? Behind : Ahead;
		}
		return bAhead ? Ahead : bBack ? Behind
									  : nullptr;
	}

	FString FAssistStop::Words(const FRammsCurbAssist& Assist, const FAssistStop* Ahead, const FAssistStop* Behind)
	{
		const bool	  bBoth = Ahead && Behind && Ahead->IsStopped() && Behind->IsStopped();
		const FString Front = Ahead ? Ahead->Words(Assist, bBoth) : FString(), Back = Behind ? Behind->Words(Assist, bBoth) : FString();
		// (Kept from turning, that is what the rider asks for now.)
		const bool bFront = !Front.IsEmpty() && (Back.IsEmpty() || Ahead->bBesideHeld || Ahead->SinceDriven <= Behind->SinceDriven);
		return bFront ? Front : Back;
	}

	FString FAssistStop::Words(const FRammsCurbAssist& Assist, bool bHeldTheOtherWay) const
	{
		const TCHAR* const Risk = bMayTip ? TEXT(", though it may tip over") : TEXT("");
		if (bBehind)
		{
			return Core.is_overridden() ? FString::Printf(TEXT("Backing on over %s, as asked: not crossing it, %s"), *StoppedFor, *Why)
				: Core.is_stopped()		? FString::Printf(TEXT("Stopped short of %s behind: %s. %s; or, to back on all the same%s, let go of the stick and then hold it back for %.2g s."),
						  *StoppedFor, *Why, bHeldTheOtherWay ? TEXT("Turn") : TEXT("Turn or drive forward"), Risk, Assist.OverrideHoldSeconds)
				: bCloser && bDrivenNow ? FString::Printf(TEXT("Backing up to %s slowly, to stop short of it: %s"), *StoppedFor, *Why)
										: FString();
		}
		if (Core.is_overridden())
		{
			return FString::Printf(TEXT("Driving on over %s, as asked: not crossing it, %s"), *StoppedFor, *Why);
		}
		if (!Core.is_stopped())
		{
			return bBesideHeld			? FString::Printf(TEXT("Not that way: a wheel goes over %s. Move clear of it first, or turn the other way."), *BesideFor)
				: bCloser && bDrivenNow ? FString::Printf(TEXT("Going up to %s slowly, to stop short of it: %s"), *StoppedFor, *Why)
										: FString();
		}
		if (bBesideHeld)
		{
			return FString::Printf(TEXT("Stopped short of %s: that way a wheel goes over %s. Move clear of it first, or turn the other way."), *StoppedFor,
				BesideFor == StoppedFor ? TEXT("it") : *BesideFor);
		}
		return FString::Printf(TEXT("Stopped short of %s: %s. %s; or, to drive on all the same%s, let go of the stick and then hold it forward for %.2g s."),
			*StoppedFor, *Why, bHeldTheOtherWay ? TEXT("Turn") : TEXT("Turn or back away"), Risk, Assist.OverrideHoldSeconds);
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
