// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbAssist.h"

#include "RammsControlIds.h"
#include "RammsCurbNegotiationTypes.h"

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
