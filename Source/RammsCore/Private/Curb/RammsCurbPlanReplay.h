// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "Curb/RammsCurbLibrary.h"

namespace RammsCurb
{
	/**
	 * A planner input to a file and back (development: a plan made in the
	 * game replayed off it). The robot model, legs and their reach grids are
	 * written as they are, the tuning and the terrain by property name, so a
	 * file outlives fields added to those. False, with why, on a file that
	 * cannot be written or read, or is not one of these.
	 */
	bool SavePlannerInput(const rammp::curb::PlannerInput& In, const FString& Path, FString& OutWhy);
	bool LoadPlannerInput(const FString& Path, rammp::curb::PlannerInput& Out, FString& OutWhy);

	/** Development (not in shipping builds): where the console variable
	 *  Ramms.Curb.PlanDumpPath names a file, write In there and clear it;
	 *  OutNote says so (or why not). */
	void DumpPlannerInputIfAsked(const rammp::curb::PlannerInput& In, FString& OutNote);
} // namespace RammsCurb
