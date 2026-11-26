// Copyright Epic Games, Inc. All Rights Reserved.

#include "Stop/RammsStopControls.h"

namespace RammsStop
{
	FName GroupName()
	{
		return FName("Safety");
	}
	FName EStopControlId()
	{
		return FName("safety.estop");
	}
	FName ResetControlId()
	{
		return FName("safety.reset");
	}
	FName PowerLossControlId()
	{
		return FName("safety.power_loss");
	}
	FName PowerRestoreControlId()
	{
		return FName("safety.power_restore");
	}
	FName StateControlId()
	{
		return FName("safety.state");
	}
	FName StatusControlId()
	{
		return FName("safety.status");
	}

	void DescribeControls(FRammsControlSurface& OutSurface)
	{
		int32	   Order = 0;
		const auto Action = [&](FName Id, const FText& Name) {
			FRammsControlAxis Axis;
			Axis.Id = Id;
			Axis.Group = GroupName();
			Axis.DisplayName = Name;
			Axis.Kind = ERammsControlKind::Action;
			Axis.Units = ERammsControlUnits::None;
			Axis.Order = Order++;
			OutSurface.Add(Axis);
		};
		Action(EStopControlId(), NSLOCTEXT("Ramms", "SafetyEStop", "Emergency stop"));
		Action(ResetControlId(), NSLOCTEXT("Ramms", "SafetyReset", "Reset emergency stop"));
		Action(PowerLossControlId(), NSLOCTEXT("Ramms", "SafetyPowerLoss", "Simulate power loss"));
		Action(PowerRestoreControlId(), NSLOCTEXT("Ramms", "SafetyPowerRestore", "Restore power"));

		FRammsControlAxis State;
		State.Id = StateControlId();
		State.Group = GroupName();
		State.DisplayName = NSLOCTEXT("Ramms", "SafetyState", "Stop state");
		State.Kind = ERammsControlKind::Enum;
		State.Units = ERammsControlUnits::None;
		State.bReadOnly = true;
		State.Order = Order++;
		State.EnumLabels = { NSLOCTEXT("Ramms", "SafetyRunning", "Running"), NSLOCTEXT("Ramms", "SafetyEStopped", "E-stop"), NSLOCTEXT("Ramms", "SafetyPowerLost", "Power lost"),
			NSLOCTEXT("Ramms", "SafetyPowerLostEStop", "Power lost, e-stop set") };
		State.Range = FVector2D(0.0, 3.0);
		State.DefaultValue = 0.0f;
		OutSurface.Add(State);

		FRammsControlAxis Status;
		Status.Id = StatusControlId();
		Status.Group = GroupName();
		Status.DisplayName = NSLOCTEXT("Ramms", "SafetyStatus", "Stop status");
		Status.Kind = ERammsControlKind::Text;
		Status.Units = ERammsControlUnits::None;
		Status.bReadOnly = true;
		Status.Order = Order++;
		Status.Range = FVector2D(0.0, static_cast<double>(ERammsControlTextSeverity::Fault));
		OutSurface.Add(Status);
	}
} // namespace RammsStop
