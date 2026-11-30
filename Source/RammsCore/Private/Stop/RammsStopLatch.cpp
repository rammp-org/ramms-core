// Copyright Epic Games, Inc. All Rights Reserved.

#include "Stop/RammsStopLatch.h"

namespace RammsStop
{
	EAction FLatch::TriggerEStop()
	{
		if (bEStop)
		{
			return EAction::None;
		}
		bEStop = true;
		// With no power the motors are already off and braked: the latch is what is new.
		return bPowerLost ? EAction::None : EAction::ApplyEStop;
	}

	EAction FLatch::LosePower()
	{
		bRestoreAsked = false;
		if (bPowerLost)
		{
			return EAction::None;
		}
		bPowerLost = true;
		return EAction::ApplyPowerLoss;
	}

	FString WhyNotLeave(const FLatch& Latch, const FLeaveConditions& Conditions, bool bReset)
	{
		if (bReset && Latch.bPowerLost)
		{
			return TEXT("no power; restore power first");
		}
		if (!Conditions.bInputsCentred)
		{
			return Conditions.InputHeld.IsEmpty() ? FString(TEXT("a motion input is held off centre"))
												  : FString::Printf(TEXT("%s is held off centre"), *Conditions.InputHeld);
		}
		if (!Conditions.bAtRest && !Conditions.bSlipWaived)
		{
			return Conditions.Moving.IsEmpty() ? FString(TEXT("still moving")) : FString::Printf(TEXT("still moving (%s)"), *Conditions.Moving);
		}
		return FString();
	}

	EAction FLatch::Reset(const FLeaveConditions& Conditions, FString& OutRefusal)
	{
		OutRefusal.Reset();
		if (!bEStop && !bPowerLost)
		{
			return EAction::None;
		}
		OutRefusal = WhyNotLeave(*this, Conditions, /*bReset=*/true);
		if (!OutRefusal.IsEmpty())
		{
			return EAction::None;
		}
		if (!bEStop)
		{
			return EAction::None; // (unreachable: with power on and no e-stop nothing is latched)
		}
		bEStop = false;
		return EAction::LeaveWarm;
	}

	void FLatch::AskRestore()
	{
		if (bPowerLost)
		{
			bRestoreAsked = true;
		}
	}

	EAction FLatch::StepRestore(const FLeaveConditions& Conditions, FString& OutWaiting)
	{
		OutWaiting.Reset();
		if (!bPowerLost || !bRestoreAsked)
		{
			return EAction::None;
		}
		OutWaiting = WhyNotLeave(*this, Conditions, /*bReset=*/false);
		if (!OutWaiting.IsEmpty())
		{
			return EAction::None;
		}
		bPowerLost = false;
		bRestoreAsked = false;
		return bEStop ? EAction::LeaveColdStillEStopped : EAction::LeaveCold;
	}

	bool FLatch::Clear()
	{
		const bool bWas = IsActive();
		bEStop = bPowerLost = bRestoreAsked = false;
		return bWas;
	}

	void FRestWatch::Reset(double Time)
	{
		bHasSample = false;
		bStill = false;
		LastTime = Time;
		StillSince = MovingSince = Time;
		SpeedCmS = YawRateDegS = JointRate = 0.0;
		Chassis.Reset();
		Span = 0.0;
	}

	void FRestWatch::Sample(double Time, const FVector& Place, double YawDeg, double InJointRate, const FRammsStopSettings& Settings)
	{
		// The chassis is judged by how far it went over the rest time, not from one sample to the next: a pose read
		// with a little noise at a high tick rate is a robot at rest.
		const double Window = FMath::Max(static_cast<double>(Settings.ResetRestSeconds), 0.05);
		if (bHasSample && Time < LastTime - 1e-6)
		{
			// The clock went back (a simulation reset; or the first sample after the watch began again was a pose from
			// before the reset, the poses' clock a frame behind it): begun again from this sample. (Else no sample would
			// count until the clock begun again passed the old one: seconds of "coming to rest" for a robot at rest.)
			bHasSample = false;
		}
		if (!bHasSample)
		{
			bHasSample = true;
			LastTime = StillSince = MovingSince = Time;
			Origin = Place;
			LastYaw = YawDeg;
			Turned = 0.0;
			JointRate = FMath::Abs(InJointRate);
			Chassis.Reset();
			const float First[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
			Chassis.Sample(Time, First, Window);
			Span = 0.0;
			return;
		}
		const double Dt = Time - LastTime;
		if (Dt <= 1e-6)
		{
			// The clock has not moved (a paused simulation, a tick with no physics step): nothing new to judge.
			return;
		}
		Turned += FMath::FindDeltaAngleDegrees(LastYaw, YawDeg);
		const FVector Gone = Place - Origin;
		const float	  Now[4] = { static_cast<float>(Gone.X), static_cast<float>(Gone.Y), static_cast<float>(Gone.Z), static_cast<float>(Turned) };
		Chassis.Sample(Time, Now, Window);
		TArray<float, TInlineAllocator<16>> Ranges;
		Chassis.GetRanges(Ranges);
		Span = Chassis.GetSpan();
		if (Ranges.Num() == 4 && Span > 1e-9)
		{
			SpeedCmS = FVector(Ranges[0], Ranges[1], Ranges[2]).Size() / Span;
			YawRateDegS = Ranges[3] / Span;
		}
		JointRate = FMath::Abs(InJointRate);
		LastTime = Time;
		LastYaw = YawDeg;
		const bool bNow = SpeedCmS <= Settings.ResetRestSpeedCmS && YawRateDegS <= Settings.ResetRestYawDegS && JointRate <= Settings.ResetRestJointRate;
		if (bNow && !bStill)
		{
			// (Still over the sample just taken: since its start.)
			StillSince = Time - Dt;
		}
		if (!bNow && bStill)
		{
			MovingSince = Time - Dt;
		}
		bStill = bNow;
	}

	bool FRestWatch::IsAtRest(const FRammsStopSettings& Settings) const
	{
		return bStill && Span >= Settings.ResetRestSeconds - 1e-9;
	}

	bool FRestWatch::IsSlipping(const FRammsStopSettings& Settings) const
	{
		return Settings.SlipResetSeconds > 0.0f && bHasSample && !bStill && LastTime - MovingSince >= Settings.SlipResetSeconds - 1e-9;
	}

	double FJointTravel::Sample(double Time, TConstArrayView<float> Values, double WindowSeconds)
	{
		if (WindowSeconds <= 0.0 || Values.Num() == 0)
		{
			History.Reset();
			return 0.0;
		}
		if (History.Num() > 0 && (History.Last().Values.Num() != Values.Num() || Time < History.Last().Time))
		{
			History.Reset(); // another set of actuators, or the clock ran back: nothing to compare with
		}
		if (History.Num() == 0 || Time > History.Last().Time)
		{
			FEntry& Entry = History.AddDefaulted_GetRef();
			Entry.Time = Time;
			Entry.Values.Append(Values.GetData(), Values.Num());
		}
		// Kept: the samples of the window and the one before them, so that what is compared spans the whole
		// window (a joint at a steady rate reads that rate or a little over, never under).
		int32 Old = 0;
		while (Old < History.Num() - 1 && History[Old + 1].Time <= Time - WindowSeconds + 1e-9)
		{
			++Old;
		}
		if (Old > 0)
		{
			History.RemoveAt(0, Old, EAllowShrinking::No);
		}
		TArray<float, TInlineAllocator<16>> Ranges;
		GetRanges(Ranges);
		double Most = 0.0;
		for (const float Range : Ranges)
		{
			Most = FMath::Max(Most, static_cast<double>(Range));
		}
		// Over the time what is kept spans: a steady rate reads as itself, a window or less of history alike.
		const double Span = GetSpan();
		return Span > 1e-9 ? Most / Span : 0.0;
	}

	void FJointTravel::GetRanges(TArray<float, TInlineAllocator<16>>& OutRanges) const
	{
		OutRanges.Reset();
		if (History.Num() == 0)
		{
			return;
		}
		for (int32 Joint = 0; Joint < History[0].Values.Num(); ++Joint)
		{
			float Low = History[0].Values[Joint];
			float High = Low;
			for (const FEntry& Entry : History)
			{
				Low = FMath::Min(Low, Entry.Values[Joint]);
				High = FMath::Max(High, Entry.Values[Joint]);
			}
			OutRanges.Add(High - Low);
		}
	}

	void FHoldWatch::Reset(double Time)
	{
		*this = FHoldWatch();
		Start = Time;
	}

	const FHoldWatch::FEntry& FHoldWatch::At(double Time) const
	{
		const FEntry* Found = &History[0];
		for (const FEntry& Entry : History)
		{
			if (Entry.Time > Time + 1e-9)
			{
				break;
			}
			Found = &Entry;
		}
		return *Found;
	}

	void FHoldWatch::Sample(double Time, const FVector& Place, TConstArrayView<float> Values)
	{
		if (!bHasStart || (History.Num() > 0 && (Time < History.Last().Time - 1e-9 || History.Last().Values.Num() != Values.Num())))
		{
			// The latch's own sample (or the clock ran back, or another set of actuators): where each was as it stopped.
			const TArray<bool, TInlineAllocator<16>> KeptJudged = Judged;
			const TArray<bool, TInlineAllocator<16>> KeptLinear = Linear;
			*this = FHoldWatch();
			Judged = KeptJudged;
			Linear = KeptLinear;
			bHasStart = true;
			Start = Time;
			StartPlace = Place;
			AtLatch.Append(Values.GetData(), Values.Num());
			GaveWay.Init(false, Values.Num());
			FromLatch.Init(0.0f, Values.Num());
		}
		else if (History.Num() > 0 && Time <= History.Last().Time + 1e-9)
		{
			return; // the clock has not moved (a paused simulation): nothing new to judge
		}
		FEntry& Entry = History.AddDefaulted_GetRef();
		Entry.Time = Time;
		Entry.Place = Place;
		Entry.Values.Append(Values.GetData(), Values.Num());
		// Kept: three quarter-seconds and the sample before them.
		int32 Old = 0;
		while (Old < History.Num() - 1 && History[Old + 1].Time <= Time - 3.0 * Quarter + 1e-9)
		{
			++Old;
		}
		if (Old > 0)
		{
			History.RemoveAt(0, Old, EAllowShrinking::No);
		}
		const double Since = Time - Start;
		GoneCm = FVector::Dist(Place, StartPlace);
		if (!bTravelTaken && Since >= 0.1 - 1e-9)
		{
			// The way it went as the stop took hold (nothing: it stood).
			bTravelTaken = true;
			const FVector Gone = Place - StartPlace;
			TravelDir = Gone.Size() > 0.5 ? Gone.GetSafeNormal() : FVector::ZeroVector;
		}

		// The chassis: its speed over each of the last three quarter-seconds (as much of each as has been seen).
		const auto Speed = [this](double From, double To) {
			const FEntry& A = At(From);
			const FEntry& B = At(To);
			const double  Span = B.Time - A.Time;
			return Span > 1e-6 ? FVector::Dist(B.Place, A.Place) / Span : 0.0;
		};
		const double S0 = Speed(Time - Quarter, Time);
		const double S1 = Speed(Time - 2.0 * Quarter, Time - Quarter);
		const double S2 = Speed(Time - 3.0 * Quarter, Time - 2.0 * Quarter);
		SpeedCmS = S0;
		bSlowing = S0 < S1 - SlowingCmS;
		if (Since < 2.0 * Quarter - 1e-9 && History.Num() >= 3)
		{
			// No quarter before this one to compare with yet: its last frame's speed against its first frame's after the
			// latch, at the same 20 cm/s^2 (so a robot braking hard from speed is said to brake from the first frames).
			const FEntry& A = History[0];
			const FEntry& B = History[1];
			const FEntry& Y = History[History.Num() - 2];
			const FEntry& Z = History.Last();
			const double  Gap = 0.5 * (Z.Time + Y.Time) - 0.5 * (B.Time + A.Time);
			if (B.Time - A.Time > 1e-6 && Z.Time - Y.Time > 1e-6 && Gap > 1e-6)
			{
				const double First = FVector::Dist(B.Place, A.Place) / (B.Time - A.Time);
				const double Now = FVector::Dist(Z.Place, Y.Place) / (Z.Time - Y.Time);
				bSlowing = Now < First - SlowingCmS / Quarter * Gap;
			}
		}
		// Not braking down: two quarter-seconds over SlideCmS, neither slower than the one before by more than
		// SlowingCmS, and onward -- the way it went as the stop began, or downhill: not rocking back. Said once it has
		// been so for a fifth of a second.
		const FVector Last = Place - At(Time - Quarter).Place;
		const bool	  bOnward = FVector::DotProduct(Last, TravelDir) > 0.0 || Last.Z < -0.05 * Last.Size();
		const bool	  bNow = Since >= SlideAfterSeconds && S0 > SlideCmS && S1 > SlideCmS && S0 >= S1 - SlowingCmS && S1 >= S2 - SlowingCmS && bOnward;
		if (!bNow)
		{
			SlideSince = -1.0;
		}
		else if (SlideSince < 0.0)
		{
			SlideSince = Time;
		}
		bSliding = bNow && Time - SlideSince >= 0.2 - 1e-9;
		bGaining = bSliding && S0 > S1 + 1.0;

		// Each actuator: given way once, said for as long as the latch stands.
		if (!bSettleTaken && Since >= SettleSeconds - 1e-9)
		{
			AtSettle.Reset();
			AtSettle.Append(Values.GetData(), Values.Num());
			bSettleTaken = true;
		}
		const FEntry& Ago = At(Time - Quarter);
		const bool	  bQuarterSettled = bSettleTaken && Ago.Time >= Start + SettleSeconds - 1e-9 && Time - Ago.Time >= Quarter - 1e-9;
		for (int32 i = 0; i < Values.Num(); ++i)
		{
			FromLatch[i] = FMath::Abs(Values[i] - AtLatch[i]);
			if (Judged.IsValidIndex(i) && !Judged[i])
			{
				continue; // held where it cannot slip: not judged
			}
			// (In its own units: a slide's in cm, a hinge's in rad.)
			const bool bSlide = Linear.IsValidIndex(i) && Linear[i];
			bool	   bGave = FromLatch[i] > (bSlide ? EarlyGiveWayCm : EarlyGiveWay);
			if (bSettleTaken)
			{
				bGave |= FMath::Abs(Values[i] - AtSettle[i]) > (bSlide ? SettledGiveWayCm : SettledGiveWay);
				bGave |= bQuarterSettled && FMath::Abs(Values[i] - Ago.Values[i]) > (bSlide ? MovingGiveWayCm : MovingGiveWay);
			}
			GaveWay[i] = GaveWay[i] || bGave;
		}
	}

	FString StatusLine(const FStatus& S, ERammsControlTextSeverity& OutSeverity)
	{
		using ESeverity = ERammsControlTextSeverity;
		// What does not hold comes first, every frame it is so, whatever else there is to say: neither a refusal
		// nor a restore waiting is said in its place.
		FString	   Warn;
		const auto Add = [&Warn](const FString& Words) { Warn += (Warn.IsEmpty() ? TEXT("") : TEXT(" ")) + Words; };
		if (S.State != ERammsStopState::Running)
		{
			if (!S.Unbraked.IsEmpty())
			{
				Add(FString::Printf(TEXT("NO BRAKE on %s: it rolls free."), *S.Unbraked));
			}
			if (!S.NoBrake.IsEmpty())
			{
				Add(FString::Printf(TEXT("NO BRAKE on %s (as authored): free."), *S.NoBrake));
			}
			if (S.bSliding)
			{
				Add(FString::Printf(TEXT("NOT HOLDING: sliding at %.0f cm/s%s, %.0f cm since the stop: the wheel brakes do not hold it."), S.SpeedCmS,
					S.bGaining ? TEXT(" and gaining speed") : TEXT(""), S.GoneCm));
			}
			else if (S.bSlipping)
			{
				Add(FString::Printf(TEXT("NOT HOLDING: the brakes are not holding on this slope (%.0f cm/s)."), S.SpeedCmS));
			}
			if (!S.GaveWay.IsEmpty())
			{
				Add(FString::Printf(TEXT("NOT HOLDING: %s since the stop."), *S.GaveWay));
			}
		}
		const FString Tipped = S.Tipped.IsEmpty() ? FString()
												  : FString::Printf(TEXT("It %s tipped off %s, which bore it as it stopped."),
														S.State != ERammsStopState::Running && S.bStill ? TEXT("rests") : TEXT("is"), *S.Tipped);
		if (!Tipped.IsEmpty() && S.State != ERammsStopState::Running)
		{
			Add(Tipped);
		}
		const auto Join = [](std::initializer_list<FString> Parts) {
			FString Out;
			for (const FString& Part : Parts)
			{
				if (!Part.IsEmpty())
				{
					Out += (Out.IsEmpty() ? TEXT("") : TEXT(" ")) + Part;
				}
			}
			return Out;
		};
		// How it moves now, where it does: braking only while its speed falls (at 20 cm/s^2 or more).
		FString Motion;
		if (!S.bStill && !S.bSliding && !S.bSlipping)
		{
			Motion = S.SpeedCmS < 1.0 ? FString(TEXT("coming to rest."))
				: S.bSlowing		  ? FString::Printf(TEXT("braking (%.0f cm/s)."), S.SpeedCmS)
									  : FString::Printf(TEXT("moving (%.0f cm/s)."), S.SpeedCmS);
		}
		if (!S.bSliding && S.GoneCm >= 10.0 && S.State != ERammsStopState::Running)
		{
			// (It slid, or rolled, a good way since the stop: said, though it brakes or rests now.)
			Motion = Join({ Motion, FString::Printf(TEXT("It went %.0f cm since the stop."), S.GoneCm) });
		}
		const FString Refusal = S.bNoteIsRefusal && !S.Note.IsEmpty() ? S.Note : FString();
		// A simulation reset that kept the stop, and who may undo it: said for as long as it stands. (Only then: a stop
		// set at the robot's own controls is otherwise said to be so by a refusal, to whoever asks elsewhere.)
		const FString Kept = S.bKeptThroughReset ? FString(TEXT("Back at its start (the simulation was reset), still stopped.")) : FString();
		const FString There = !S.bKeptThroughReset						  ? FString()
			: S.bEStopAtControls && S.bPowerLossAtControls				  ? FString(TEXT("Both were set at the robot's own controls: undo them there."))
			: S.bEStopAtControls && S.State != ERammsStopState::PowerLost ? FString(TEXT("It was set at the robot's own controls: reset it there."))
			: S.bPowerLossAtControls									  ? FString(TEXT("The power was cut at the robot's own controls: restore it there."))
																		  : FString();
		switch (S.State)
		{
			case ERammsStopState::Running:
			{
				OutSeverity = ESeverity::Info;
				FString Line = S.Note.IsEmpty() ? FString(TEXT("Ready")) : S.Note;
				if (S.bStancePending)
				{
					OutSeverity = ESeverity::Attention;
					Line = TEXT("Select a drive mode to go on: the robot was stopped out of its stance.");
				}
				if (!Tipped.IsEmpty())
				{
					// (Running, the robot may drive on as it is: tipped, not said to rest.)
					OutSeverity = ESeverity::Attention;
					Line = Join({ Line.EndsWith(TEXT(".")) ? Line : Line + TEXT("."), Tipped });
				}
				return Line;
			}
			case ERammsStopState::EmergencyStop:
			{
				OutSeverity = ESeverity::Fault;
				FString Main;
				if (S.bStill && Warn.IsEmpty())
				{
					Main = S.bInputHeld ? TEXT("stopped and held. Let go of the stick, then reset.") : TEXT("stopped and held. Reset to go on.");
				}
				else if (S.bStill)
				{
					Main = S.bInputHeld ? TEXT("At rest now. Let go of the stick, then reset.") : TEXT("At rest now. Reset to go on.");
				}
				const FString Waiver = S.bSlipWaived ? FString(TEXT("Reset to let the drive hold it.")) : FString();
				return TEXT("EMERGENCY STOP: ") + Join({ Warn, Kept, Motion, Main, There, Waiver, Refusal });
			}
			case ERammsStopState::PowerLost:
			case ERammsStopState::PowerLostEmergencyStop:
			default:
			{
				OutSeverity = ESeverity::Fault;
				const bool	  bBoth = S.State == ERammsStopState::PowerLostEmergencyStop;
				const FString Head = bBoth ? TEXT("POWER LOST (emergency stop set): ") : TEXT("POWER LOST: ");
				if (S.bRestoreAsked)
				{
					const FString Waiting = FString::Printf(TEXT("Power back: waiting: %s"), S.Waiting.IsEmpty() ? TEXT("for the robot to come to rest") : *S.Waiting);
					return Warn.IsEmpty() && Motion.IsEmpty() && Kept.IsEmpty() ? Waiting : Head + Join({ Warn, Kept, Motion, Waiting });
				}
				FString Main;
				if (Warn.IsEmpty() && S.bStill)
				{
					Main = bBoth ? TEXT("restore power, then reset.") : TEXT("motors off, brakes closed. Restore power.");
				}
				else
				{
					Main = bBoth ? TEXT("Restore power, then reset.") : TEXT("Restore power.");
				}
				return Head + Join({ Warn, Kept, Motion, Main, There, Refusal });
			}
		}
	}
} // namespace RammsStop
