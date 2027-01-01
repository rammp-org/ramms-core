// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "RammsCurbNegotiationTypes.h"
#include "RammsMotionProfile.h"

THIRD_PARTY_INCLUDES_START
#include "rammp_curb/curb_planner.hpp"
#include "rammp_curb/executor.hpp"
#include "rammp_curb/level.hpp"
#include "rammp_curb/load_share.hpp"
#include "rammp_curb/plan_task.hpp"
#include "rammp_curb/planner.hpp"
#include "rammp_curb/robot_model.hpp"
#include "rammp_curb/run_stats.hpp"
#include "rammp_curb/safety.hpp"
#include "rammp_curb/schedule.hpp"
#include "rammp_curb/seat.hpp"
#include "rammp_curb/speed_law.hpp"
#include "rammp_curb/stick.hpp"
#include "rammp_curb/stop_short.hpp"
#include "rammp_curb/terrain_fit.hpp"
#include "rammp_linkage/five_bar.hpp"
#include "rammp_linkage/four_bar.hpp"
#include "rammp_support/lists.hpp"
#include "rammp_support/setting.hpp"
THIRD_PARTY_INCLUDES_END

class URamms5BarLinkageController;

/**
 * The curb planner and executor, as RammsCore uses them. They are a library's,
 * rammp-mobility (Private/ThirdParty/rammp-mobility, a copy that
 * Scripts/sync_rammp_mobility.py makes): plain C++, the same in Unreal, in a
 * parallel simulation and on a robot. A change to them is made and tested
 * there.
 *
 * Here: the way between the types a robot's Blueprint has them set by
 * (RammsCurbNegotiationTypes.h, RammsCurbTerrain.h, the linkage specs) and the
 * library's, which have the same fields under its own names; and between
 * Unreal's vectors, strings and arrays and the standard ones. ToLib makes the
 * library's of Unreal's, FromLib the other way.
 *
 * The library's settings (rammp::Setting, "Curb.X") are console variables here,
 * Ramms.Curb.X, and its work side by side and in the background runs on
 * Unreal's tasks: AttachLibrary.
 */
namespace RammsCurb
{
	/** The library at home here: its settings console variables, its work on the engine's threads. Once, as the module starts. */
	void AttachLibrary();
	/** Its settings are no longer console variables, and its work is done where it is asked for. As the module ends. */
	void DetachLibrary();

	inline rammp::Vec2d ToLib(const FVector2D& V)
	{
		return rammp::Vec2d(V.X, V.Y);
	}
	inline rammp::Vec3d ToLib(const FVector& V)
	{
		return rammp::Vec3d(V.X, V.Y, V.Z);
	}
	inline rammp::curb::Quat ToLib(const FQuat& Q)
	{
		return rammp::curb::Quat(Q.W, Q.X, Q.Y, Q.Z);
	}
	inline FVector2D FromLib(const rammp::Vec2d& V)
	{
		return FVector2D(V.x(), V.y());
	}
	inline FVector FromLib(const rammp::Vec3d& V)
	{
		return FVector(V.x(), V.y(), V.z());
	}

	inline std::string ToLib(const FString& S)
	{
		return std::string(TCHAR_TO_UTF8(*S));
	}
	inline std::string ToLib(FName Name)
	{
		return Name.IsNone() ? std::string() : ToLib(Name.ToString());
	}
	inline FString FromLib(const std::string& S)
	{
		return FString(UTF8_TO_TCHAR(S.c_str()));
	}
	inline FString FromLib(const char* S)
	{
		return FString(UTF8_TO_TCHAR(S));
	}

	/** A linkage, and a seat, without its motors' names, which its kinematics do not read (and which take an allocation each to make):
	 *  for what is asked every tick. */
	rammp::linkage::FourBarSpec GeometryToLib(const FRamms4BarLegSpec& From);
	rammp::linkage::FiveBarSpec GeometryToLib(const FRamms5BarLinkageSpec& From);
	rammp::curb::SeatSpec		GeometryToLib(const FRammsCurbSeat& From);

	rammp::linkage::FourBarSpec	   ToLib(const FRamms4BarLegSpec& From);
	rammp::linkage::FiveBarSpec	   ToLib(const FRamms5BarLinkageSpec& From);
	rammp::curb::WheelSpec		   ToLib(const FRammsOmniWheelSpec& From);
	rammp::curb::LegSpec		   ToLib(const FRammsCurbLeg& From);
	rammp::curb::SeatSpec		   ToLib(const FRammsCurbSeat& From);
	rammp::curb::StickSpec		   ToLib(const FRammsCurbStick& From);
	rammp::curb::Plane			   ToLib(const FRammsCurbPlane& From);
	rammp::curb::Terrain		   ToLib(const FRammsCurbTerrain& From);
	rammp::curb::ProfileSpec	   ToLib(const FRammsCurbProfile& From);
	rammp::curb::Tuning			   ToLib(const FRammsCurbTuning& From);
	rammp::motion::CommandInterval ToLib(const RammsMotion::FCommandInterval& From);
	FRammsCurbPlane				   FromLib(const rammp::curb::Plane& From);
	FRammsCurbTerrain			   FromLib(const rammp::curb::Terrain& From);
	FRammsCurbProfile			   FromLib(const rammp::curb::ProfileSpec& From);
	FRammsCurbTuning			   FromLib(const rammp::curb::Tuning& From);
	FRammsCurbRunStats			   FromLib(const rammp::curb::RunStats& From);
	rammp::curb::Axle			   ToLib(ERammsCurbAxle From);
	rammp::curb::WheelDrive		   ToLib(ERammsCurbWheelDrive From);
	rammp::curb::LegKind		   ToLib(ERammsCurbLegKind From);
	rammp::curb::Gait			   ToLib(ERammsCurbGait From);
	ERammsCurbAxle				   FromLib(rammp::curb::Axle From);
	ERammsCurbWheelState		   FromLib(rammp::curb::WheelState From);
	ERammsCurbGait				   FromLib(rammp::curb::Gait From);

	/** It is one of Unreal's types, or one of a robot's Blueprint, and the library has its own. */
	template <typename T>
	concept TInLib = requires(const T& Value)
	{
		ToLib(Value);
	};
	template <typename T>
	concept TInUnreal = requires(const T& Value)
	{
		FromLib(Value);
	};

	/** An array of what is the same in both (numbers, the library's own types), where it is. */
	template <typename T, typename AllocatorT>
	requires(!TInLib<T>)
		std::span<T> ToLib(TArray<T, AllocatorT>& Values)
	{
		return std::span<T>(Values.GetData(), static_cast<std::size_t>(Values.Num()));
	}
	template <typename T, typename AllocatorT>
	requires(!TInLib<T>)
		std::span<const T> ToLib(const TArray<T, AllocatorT>& Values)
	{
		return std::span<const T>(Values.GetData(), static_cast<std::size_t>(Values.Num()));
	}
	template <typename T>
	requires(!TInLib<T>)
		std::span<const T> ToLib(TConstArrayView<T> Values)
	{
		return std::span<const T>(Values.GetData(), static_cast<std::size_t>(Values.Num()));
	}
	/** An array of what the library has its own type for (a robot's legs, wheels' positions): a copy. */
	template <TInLib T, typename AllocatorT>
	auto ToLib(const TArray<T, AllocatorT>& Values)
	{
		std::vector<decltype(ToLib(std::declval<const T&>()))> Out;
		Out.reserve(static_cast<std::size_t>(Values.Num()));
		for (const T& Value : Values)
		{
			Out.push_back(ToLib(Value));
		}
		return Out;
	}
	template <TInLib T>
	auto ToLib(TConstArrayView<T> Values)
	{
		std::vector<decltype(ToLib(std::declval<const T&>()))> Out;
		Out.reserve(static_cast<std::size_t>(Values.Num()));
		for (const T& Value : Values)
		{
			Out.push_back(ToLib(Value));
		}
		return Out;
	}
	template <typename T>
	requires(!TInUnreal<T>)
		TArray<T> FromLib(const std::vector<T>& Values)
	{
		return TArray<T>(Values.data(), static_cast<int32>(Values.size()));
	}
	template <TInUnreal T>
	auto FromLib(const std::vector<T>& Values)
	{
		TArray<decltype(FromLib(std::declval<const T&>()))> Out;
		Out.Reserve(static_cast<int32>(Values.size()));
		for (const T& Value : Values)
		{
			Out.Add(FromLib(Value));
		}
		return Out;
	}

	/**
	 * A 5-bar leg's wheel centre at its zero pose (chassis x-z, cm), as
	 * rammp::curb::build_robot_model takes it: both hips at 0, on the spec its
	 * controller resolves (its table's row, else its inline one). False when
	 * the linkage does not close there.
	 */
	bool FiveBarZeroPose(const URamms5BarLinkageController& FiveBar, FVector2D& Out);

	/**
	 * One of Unreal's for the library to write to: given in a call, as
	 * LibOut(Reason), it takes what Reason was and gives it back what the library
	 * made of it when the call's statement (or its condition) is done: not to be
	 * read in the same one after the call.
	 */
	template <typename UnrealT>
	class TLibOut
	{
	public:
		using FLib = std::remove_cvref_t<decltype(ToLib(std::declval<const UnrealT&>()))>;

		explicit TLibOut(UnrealT& InValue)
			: Value(InValue), Lib(ToLib(static_cast<const UnrealT&>(InValue))) {}
		~TLibOut() { Value = FromLib(Lib); }
		TLibOut(const TLibOut&) = delete;
		TLibOut& operator=(const TLibOut&) = delete;

		operator FLib&() { return Lib; }
		/** For what takes a pointer. */
		FLib* Pointer() { return &Lib; }

	private:
		UnrealT& Value;
		FLib	 Lib;
	};
	template <typename UnrealT>
	TLibOut<UnrealT> LibOut(UnrealT& Value)
	{
		return TLibOut<UnrealT>(Value);
	}
} // namespace RammsCurb
