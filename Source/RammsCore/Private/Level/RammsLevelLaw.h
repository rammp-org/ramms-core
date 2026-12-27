// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"

THIRD_PARTY_INCLUDES_START
#include "rammp_level/law.hpp"
THIRD_PARTY_INCLUDES_END

/**
 * The self-levelling law, as RammsCore uses it. The law is a library of its
 * own, rammp-mobility (Private/ThirdParty/rammp-mobility, a copy that
 * Scripts/sync_rammp_mobility.py makes; its types.hpp has the units and the
 * signs, its law.hpp what one step does): plain C++, the same in Unreal, in a
 * parallel simulation and on a robot. A change to it is made and tested there.
 *
 * Here: the names RammsCore gives its types, and the way between its vectors
 * and Unreal's. What makes a robot's joints into the law's legs is the plants'
 * (RammsLevelPlant.h), and what runs it is URammsLevelAssistComponent.
 */
namespace RammsLevel
{
	using FTuning = rammp::level::Tuning;
	using FCarryTuning = rammp::level::CarryTuning;
	using FClearTuning = rammp::level::ClearTuning;
	using FSpeedCapTuning = rammp::level::SpeedCapTuning;
	using FLegReach = rammp::level::LegReach;
	using FLegValues = rammp::level::LegValues;
	using FClearancePoint = rammp::level::ClearancePoint;
	using FInputs = rammp::level::Inputs;
	using FOutputs = rammp::level::Outputs;
	using FLawState = rammp::level::LawState;
	using FAdoption = rammp::level::Adoption;
	using FPreferenceSplit = rammp::level::PreferenceSplit;
	using FMotionSense = rammp::level::MotionSense;
	using EState = rammp::level::State;
	using EMode = rammp::level::Mode;
	using EAction = rammp::level::Action;
	using EStatus = rammp::level::Status;
	using EReachLimit = rammp::level::ReachLimit;

	static_assert(std::is_same_v<rammp::Real, double>, "Unreal's vectors, and the replay of a run to the last bit, are in double");

	inline rammp::Vec2 ToLaw(const FVector2D& V)
	{
		return rammp::Vec2(V.X, V.Y);
	}
	inline rammp::Vec3 ToLaw(const FVector& V)
	{
		return rammp::Vec3(V.X, V.Y, V.Z);
	}
	inline FVector2D FromLaw(const rammp::Vec2& V)
	{
		return FVector2D(V.x(), V.y());
	}

	/** An array where it is, as the law takes one. */
	template <typename T, typename AllocatorT>
	std::span<T> ToLaw(TArray<T, AllocatorT>& Values)
	{
		return std::span<T>(Values.GetData(), static_cast<std::size_t>(Values.Num()));
	}
	template <typename T, typename AllocatorT>
	std::span<const T> ToLaw(const TArray<T, AllocatorT>& Values)
	{
		return std::span<const T>(Values.GetData(), static_cast<std::size_t>(Values.Num()));
	}
	/** The law's value per leg, where it is. */
	inline TConstArrayView<double> FromLaw(const FLegValues& Values)
	{
		return TConstArrayView<double>(Values.data(), rammp::count(Values));
	}
} // namespace RammsLevel
