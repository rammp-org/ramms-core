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

	FString StatusLine(const FStatus& S, ERammsControlTextSeverity& OutSeverity)
	{
		using ESeverity = ERammsControlTextSeverity;
		switch (S.State)
		{
			case ERammsStopState::Running:
				OutSeverity = ESeverity::Info;
				return S.Note.IsEmpty() ? FString(TEXT("Ready")) : S.Note;
			case ERammsStopState::EmergencyStop:
				OutSeverity = ESeverity::Fault;
				if (S.bNoteIsRefusal && !S.Note.IsEmpty())
				{
					return FString::Printf(TEXT("EMERGENCY STOP: %s"), *S.Note);
				}
				if (S.bSlipping)
				{
					return FString::Printf(TEXT("EMERGENCY STOP: the brakes are not holding on this slope (%.0f cm/s).%s"), S.SpeedCmS,
						S.bSlipWaived ? TEXT(" Reset to let the drive hold it.") : TEXT(""));
				}
				if (!S.Unbraked.IsEmpty())
				{
					return FString::Printf(TEXT("EMERGENCY STOP: motors off, but NO BRAKE on %s: it rolls free."), *S.Unbraked);
				}
				if (!S.bStill)
				{
					return FString::Printf(TEXT("EMERGENCY STOP: braking (%.0f cm/s)"), S.SpeedCmS);
				}
				return S.bInputHeld ? FString(TEXT("EMERGENCY STOP: stopped and held. Let go of the stick, then reset."))
									: FString(TEXT("EMERGENCY STOP: stopped and held. Reset to go on."));
			case ERammsStopState::PowerLost:
			case ERammsStopState::PowerLostEmergencyStop:
			default:
				OutSeverity = ESeverity::Fault;
				if (S.bRestoreAsked)
				{
					return FString::Printf(TEXT("Power back: waiting: %s"), S.Waiting.IsEmpty() ? TEXT("for the robot to come to rest") : *S.Waiting);
				}
				if (!S.Unbraked.IsEmpty())
				{
					return FString::Printf(TEXT("POWER LOST: motors off, but NO BRAKE on %s: it rolls free."), *S.Unbraked);
				}
				if (S.bSlipping)
				{
					return FString::Printf(TEXT("POWER LOST: the brakes are not holding on this slope (%.0f cm/s)"), S.SpeedCmS);
				}
				return S.State == ERammsStopState::PowerLostEmergencyStop ? FString(TEXT("POWER LOST (emergency stop set): restore power, then reset."))
																		  : FString(TEXT("POWER LOST: motors off, brakes closed. Restore power."));
		}
	}
} // namespace RammsStop
