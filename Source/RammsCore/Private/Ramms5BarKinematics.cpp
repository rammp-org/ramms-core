// Copyright Epic Games, Inc. All Rights Reserved.

#include "Ramms5BarKinematics.h"

#include "Curb/RammsCurbLibrary.h"

// The kinematics are rammp-mobility's (rammp_linkage/five_bar.hpp), which the
// curb planner solves its legs with too.

namespace
{
	// What every target of a linkage is refused for, said once: the table it
	// comes from needs fixing.
	void WarnOfProblem(const FRamms5BarLinkageSpec& Spec, const rammp::linkage::FiveBarSpec& Lib)
	{
		static bool bWarned = false;
		if (bWarned)
		{
			return;
		}
		const std::string Problem = rammp::linkage::problem(Lib);
		if (!Problem.empty())
		{
			bWarned = true;
			UE_LOG(LogTemp, Error, TEXT("Ramms5BarKinematics: linkage (motors '%s' / '%s'): %s. Its targets are reported unreachable until that is fixed."),
				*Spec.ProximalMotorA.ToString(), *Spec.ProximalMotorB.ToString(), *RammsCurb::FromLib(Problem));
		}
	}
} // namespace

FVector2D URamms5BarKinematics::SolveIK(const FRamms5BarLinkageSpec& Spec, FVector2D TargetXZ, bool& bReachable)
{
	const rammp::linkage::FiveBarSpec Lib = RammsCurb::GeometryToLib(Spec);
	WarnOfProblem(Spec, Lib);
	return RammsCurb::FromLib(rammp::linkage::solve_ik(Lib, RammsCurb::ToLib(TargetXZ), bReachable));
}

FVector2D URamms5BarKinematics::ComputeEndpoint(const FRamms5BarLinkageSpec& Spec, FVector2D JointAnglesAB, bool& bValid)
{
	const rammp::linkage::FiveBarSpec Lib = RammsCurb::GeometryToLib(Spec);
	WarnOfProblem(Spec, Lib);
	return RammsCurb::FromLib(rammp::linkage::compute_endpoint(Lib, RammsCurb::ToLib(JointAnglesAB), bValid));
}
