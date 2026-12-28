// Copyright Epic Games, Inc. All Rights Reserved.

#include "Ramms4BarKinematics.h"

#include "Curb/RammsCurbLibrary.h"

// The kinematics are rammp-mobility's (rammp_linkage/four_bar.hpp), which the
// curb planner solves its legs with too.

FVector2D URamms4BarKinematics::ComputeWheelCenter(const FRamms4BarLegSpec& Spec, float CrankAngle, bool& bValid)
{
	return RammsCurb::FromLib(rammp::linkage::compute_wheel_center(RammsCurb::GeometryToLib(Spec), CrankAngle, bValid));
}

float URamms4BarKinematics::SolveCrankForHeight(const FRamms4BarLegSpec& Spec, float Z, bool& bReachable, float& OutWheelX)
{
	return rammp::linkage::solve_crank_for_height(RammsCurb::GeometryToLib(Spec), Z, bReachable, OutWheelX);
}

FVector2D URamms4BarKinematics::GetHeightRange(const FRamms4BarLegSpec& Spec)
{
	return RammsCurb::FromLib(rammp::linkage::get_height_range(RammsCurb::GeometryToLib(Spec)));
}
