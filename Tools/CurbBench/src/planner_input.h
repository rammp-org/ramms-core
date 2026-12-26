// A planner's input, from the file RammsCore writes one to (Ramms.Curb.PlanDumpPath; Private/Curb/RammsCurbPlanReplay.cpp),
// and the tuning's fields by name.

#pragma once

#include "Curb/RammsCurbPlanner.h"

namespace CurbBench
{
	/** False, with why, when it cannot be read. */
	bool LoadInput(const std::string& Path, RammsCurb::FPlannerInput& Out, std::string& OutWhy);

	/** Set the tuning's field Name from Value ("16", "true", "1.5,0,30" for a vector). False when there is none. */
	bool SetTuning(FRammsCurbTuning& Tuning, const std::string& Name, const std::string& Value);

	/** A made-up robot of RammsCore's own planner tests: 100 kg, two centre 5-bars, four corner 4-bars, no seat. Standing level
	 *  on flat ground under the world's origin, heading +X. */
	RammsCurb::FPlannerInput MadeUpRobot();
} // namespace CurbBench
