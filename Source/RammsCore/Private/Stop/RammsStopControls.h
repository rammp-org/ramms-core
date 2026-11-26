// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "RammsControlTypes.h"

// The Safety group every robot with a robot base carries on its control
// surface: the two stops' triggers and what they read. Appended by the surface
// itself (URammsRobotControlSurfaceComponent::RebuildControlSurface), after the
// raw motors, so that no pawn is re-authored for it and no existing control
// moves.

namespace RammsStop
{
	FName GroupName();
	FName EStopControlId();		   // safety.estop: Action
	FName ResetControlId();		   // safety.reset: Action
	FName PowerLossControlId();	   // safety.power_loss: Action
	FName PowerRestoreControlId(); // safety.power_restore: Action
	FName StateControlId();		   // safety.state: Enum, read-only (ERammsStopState's order)
	FName StatusControlId();	   // safety.status: Text with severity

	/** The six controls, in that order. */
	void DescribeControls(FRammsControlSurface& OutSurface);
} // namespace RammsStop
