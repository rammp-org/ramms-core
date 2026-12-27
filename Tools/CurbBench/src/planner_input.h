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

	/** A curb that is made up: its edge GapCm ahead of the robot's origin and ApproachDeg off square (+: the right wheels meet it first),
	 *  its surfaces' slopes across the edge and along it. */
	struct FCurb
	{
		double	  StepCm = 0.0, ApproachDeg = 0.0, GapCm = 120.0, FarDepthCm = 300.0;
		FVector2D NearDeg = FVector2D(0.0, 0.0), FarDeg = FVector2D(0.0, 0.0);
	};
	/** The robot of an input, as it stood on its own near surface -- as high over it, and as far off its slope: a drive stance may be
	 *  pitched -- on this curb's: at the world's origin, heading +X, at rest. */
	void StandBefore(const FCurb& Curb, RammsCurb::FPlannerInput& In);

	/** A made-up robot of RammsCore's own planner tests: 100 kg, two centre 5-bars, four corner 4-bars, no seat. Standing level
	 *  on flat ground under the world's origin, heading +X. */
	RammsCurb::FPlannerInput MadeUpRobot();
} // namespace CurbBench
