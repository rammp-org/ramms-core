// A planner's input, from the file RammsCore writes one to (Ramms.Curb.PlanDumpPath; Private/Curb/RammsCurbPlanReplay.cpp),
// and the tuning's fields by name.

#pragma once

#include "rammp_curb/planner.hpp"

#include <string>

namespace CurbBench
{
	/** False, with why, when it cannot be read, or what it holds cannot be planned from (a damaged file). */
	bool LoadInput(const std::string& Path, rammp::curb::PlannerInput& Out, std::string& OutWhy);

	/** The library's name of the tuning's field Name, by either name it has; empty where there is none. */
	std::string TuningField(const std::string& Name);

	/** Set the tuning's field Name, RammsCore's name for it (StepClearance) or the library's (step_clearance), from Value ("16", "true",
	 *  "1.5,0,30" for a vector). False when there is none. */
	bool SetTuning(rammp::curb::Tuning& Tuning, const std::string& Name, const std::string& Value);

	/** A curb that is made up: its edge GapCm ahead of the robot's origin and ApproachDeg off square (+: the right wheels meet it first),
	 *  its surfaces' slopes across the edge and along it. */
	struct FCurb
	{
		double		 StepCm = 0.0, ApproachDeg = 0.0, GapCm = 120.0, FarDepthCm = 300.0;
		rammp::Vec2d NearDeg, FarDeg;
	};
	/** The robot of an input, as it stood on its own near surface -- as high over it, and as far off its slope: a drive stance may be
	 *  pitched -- on this curb's: at the world's origin, heading +X, at rest. */
	void StandBefore(const FCurb& Curb, rammp::curb::PlannerInput& In);

	/** A made-up robot of RammsCore's own planner tests: 100 kg, two centre 5-bars, four corner 4-bars, no seat. Standing level
	 *  on flat ground under the world's origin, heading +X. */
	rammp::curb::PlannerInput MadeUpRobot();
} // namespace CurbBench
