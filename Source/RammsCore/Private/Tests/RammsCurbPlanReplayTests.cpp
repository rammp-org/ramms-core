// Copyright Epic Games, Inc. All Rights Reserved.

// A planner's input written to a file and read back (Private/Curb/RammsCurbPlanReplay): what a crossing is planned again from off the
// game, in the editor (ramms.Curb.PlanReplay) and without it (Tools/CurbBench).

#include "Curb/RammsCurbPlanReplay.h"
#include "HAL/FileManager.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

#include <limits>
#include <type_traits>

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsCurbPlanReplayTests
{
	/** Every number of an input but its terrain's and its tuning's, whose names are written with them (Ramms.Curb.Library has those). */
	std::vector<double> NumbersOf(rammp::curb::PlannerInput& In)
	{
		std::vector<double> Out;
		const auto			One = [&Out](const auto& Value) {
			 using T = std::decay_t<decltype(Value)>;
			 if constexpr (std::is_same_v<T, rammp::Vec2d>)
			 {
				 Out.insert(Out.end(), { Value.x(), Value.y() });
			 }
			 else if constexpr (std::is_same_v<T, rammp::Vec3d>)
			 {
				 Out.insert(Out.end(), { Value.x(), Value.y(), Value.z() });
			 }
			 else if constexpr (std::is_arithmetic_v<T> || std::is_enum_v<T>)
			 {
				 Out.push_back(static_cast<double>(Value));
			 }
			 else
			 {
				 Out.push_back(static_cast<double>(Value.size()));
				 Out.insert(Out.end(), Value.begin(), Value.end());
			 }
		};
		const auto All = [&One](const auto&... Values) { (One(Values), ...); };
		for (rammp::curb::ModelLeg& L : In.model.legs)
		{
			All(L.kind, L.axle, L.y, L.radius_cm, L.contact_width_cm, L.moving_mass_kg, L.zero_pose, L.roll_direction);
			L.four_bar.fields(One);
		}
		All(In.model.center_of_mass, In.model.mass_kg, In.model.belly_half_extent, In.model.belly_underside_cm);
		const rammp::curb::ModelSeat& S = In.model.seat;
		All(S.has, S.zero_pivot, S.mechanism_mass_kg, S.payload_mass_kg, S.payload_offset, S.height_cm, S.x_range, S.max_pitch_rad, S.tilts, S.shift_speed_cm_s,
			S.aft_speed_up_cm_s, S.fore_slow_down_cm_s, S.shift_accel_cm_s2);
		for (rammp::curb::PlannerLeg& L : In.legs)
		{
			All(L.tyre_width_cm, L.preload_cm, L.measured, L.off_ground, L.max_crank_rate_rad_s);
			L.grid.fields(One);
		}
		All(In.origin, In.origin_z, In.heading, In.attitude_deg, In.entry_speed_cm_s, In.try_no_walk, In.try_knots, In.try_search, In.on_the_move);
		All(In.finish.valid, In.finish.lift, In.finish.lift_z, In.finish.has_centre_x, In.finish.centre_x, In.finish.has_seat_x, In.finish.seat_x);
		All(In.seat_reach_share, In.margin_acceleration, In.margin_deceleration, In.command_delay_seconds);
		All(In.seat_fallback.set, In.seat_fallback.height_cm, In.seat_fallback.x_range);
		return Out;
	}

	/** One with something in every field: a 4-bar's leg and a 5-bar's, a seat, no number twice. */
	rammp::curb::PlannerInput MadeUp()
	{
		rammp::curb::PlannerInput In;
		double					  Next = 1.0;
		const auto				  N = [&Next]() { return Next += 1.0625; };
		const auto				  V = [&N]() { const double X = N(); return rammp::Vec2d(X, N()); };

		rammp::linkage::FourBarSpec Spec;
		Spec.crank_pivot = rammp::Vec2d(24.0, 6.0);
		Spec.crank_arm = Spec.rocker_pin = rammp::Vec2d(15.0, 0.0);
		Spec.rocker_pivot = rammp::Vec2d(24.0, 0.0);
		Spec.coupler_length = 6.0f;
		Spec.wheel_on_rocker = rammp::Vec2d(21.0, -2.0);
		Spec.wheel_offset = rammp::Vec2d{};
		Spec.crank_angle_sign = Spec.rocker_angle_sign = 1.0f;
		Spec.crank_range = rammp::Vec2d(-0.7, 0.7);
		Spec.rocker_range = rammp::Vec2d(-1.2, 1.2);
		for (int32 i = 0; i < 2; ++i)
		{
			rammp::curb::ModelLeg& M = In.model.legs.emplace_back();
			M.kind = i ? rammp::curb::LegKind::FIVE_BAR : rammp::curb::LegKind::FOUR_BAR;
			M.axle = i ? rammp::curb::Axle::CENTER : rammp::curb::Axle::REAR;
			M.y = N();
			M.radius_cm = N();
			M.contact_width_cm = N();
			M.moving_mass_kg = N();
			M.zero_pose = V();
			M.roll_direction = V();
			rammp::curb::PlannerLeg& L = In.legs.emplace_back();
			L.name = i ? "left_center" : "rear_left";
			L.tyre_width_cm = N();
			L.preload_cm = N();
			L.measured = V();
			L.off_ground = i == 0;
			L.max_crank_rate_rad_s = N();
			if (i == 0)
			{
				M.four_bar.build(Spec);
			}
			else
			{
				L.grid.build([](double X, double Z) { return X * X + 2.0 * Z * Z + X * Z < 400.0; }, rammp::Vec2d(-25.0, 22.0), rammp::Vec2d(-17.0, 19.0));
			}
		}
		In.model.center_of_mass = rammp::Vec3d(N(), N(), N());
		In.model.mass_kg = N();
		In.model.belly_half_extent = V();
		In.model.belly_underside_cm = N();
		rammp::curb::ModelSeat& S = In.model.seat;
		S.has = S.tilts = true;
		S.zero_pivot = V();
		S.mechanism_mass_kg = N();
		S.payload_mass_kg = N();
		S.payload_offset = V();
		S.height_cm = N();
		S.x_range = V();
		S.max_pitch_rad = N();
		S.shift_speed_cm_s = N();
		S.aft_speed_up_cm_s = N();
		S.fore_slow_down_cm_s = N();
		S.shift_accel_cm_s2 = N();
		In.terrain.valid = true;
		In.terrain.step_height_cm = 12.5f;
		In.terrain.near_side.gradient = V();
		In.terrain.far_side.origin = rammp::Vec3d(N(), N(), N());
		In.tuning.leg_speed = 41.5f;
		In.tuning.allow_planned_stop = !In.tuning.allow_planned_stop;
		In.tuning.center_of_mass = rammp::Vec3d(N(), N(), N());
		In.origin = V();
		In.origin_z = N();
		In.heading = V();
		In.attitude_deg = V();
		In.entry_speed_cm_s = N();
		In.try_no_walk = In.try_search = false;
		In.on_the_move = true;
		In.finish.valid = In.finish.has_centre_x = In.finish.has_seat_x = true;
		In.finish.lift.assign({ 1, 0 });
		In.finish.lift_z.assign({ N(), N() });
		In.finish.centre_x = N();
		In.finish.seat_x = N();
		In.seat_reach_share = N();
		In.margin_acceleration = N();
		In.margin_deceleration = N();
		In.command_delay_seconds = N();
		In.seat_fallback.set = true;
		In.seat_fallback.height_cm = N();
		In.seat_fallback.x_range = V();
		return In;
	}
} // namespace RammsCurbPlanReplayTests

// Catches: a field of an input that is not written, or not read where it was written; one written another way than the files there are
// already (their version says how); and a file cut short read as one that is whole.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlanReplayFile,
	"Ramms.Curb.PlanReplay.FileAndBack",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlanReplayFile::RunTest(const FString& Parameters)
{
	using namespace RammsCurbPlanReplayTests;
	const FString			  Path = FPaths::Combine(FPaths::AutomationTransientDir(), TEXT("RammsCurbPlanReplay.planin"));
	rammp::curb::PlannerInput In = MadeUp(), Back;
	FString					  Why;
	if (!TestTrue(TEXT("written"), RammsCurb::SavePlannerInput(In, Path, Why)) || !TestTrue(TEXT("read"), RammsCurb::LoadPlannerInput(Path, Back, Why)))
	{
		AddError(Why);
		return false;
	}
	const std::vector<double> Was = NumbersOf(In), Is = NumbersOf(Back);
	TestEqual(TEXT("as many numbers"), static_cast<int32>(Is.size()), static_cast<int32>(Was.size()));
	TestTrue(FString::Printf(TEXT("the same %d numbers"), static_cast<int32>(Was.size())), Is == Was);
	TestTrue(TEXT("the legs' names"), Back.legs.size() == 2 && Back.legs[0].name == "rear_left" && Back.legs[1].name == "left_center");
	TestTrue(TEXT("the terrain"), Back.terrain.valid && Back.terrain.step_height_cm == 12.5f && Back.terrain.near_side.gradient == In.terrain.near_side.gradient && Back.terrain.far_side.origin.z() == In.terrain.far_side.origin.z());
	TestTrue(TEXT("the tuning"), Back.tuning.leg_speed == 41.5f && Back.tuning.allow_planned_stop == In.tuning.allow_planned_stop && Back.tuning.center_of_mass.z() == In.tuning.center_of_mass.z());

	// How it is written, as the bench without Unreal reads it: its mark, its version, how many legs, and the first of them.
	TArray<uint8> Bytes;
	FFileHelper::LoadFileToArray(Bytes, *Path);
	int32  Head[3] = {};
	double Y = 0.0;
	if (TestTrue(TEXT("more than its beginning"), Bytes.Num() > 22))
	{
		FMemory::Memcpy(Head, Bytes.GetData(), sizeof(Head));
		FMemory::Memcpy(&Y, Bytes.GetData() + 14, sizeof(Y));
		TestTrue(TEXT("its beginning"), Head[0] == 0x49504352 && Head[1] == 9 && Head[2] == 2 && Bytes[12] == 0 && Bytes[13] == 2 && Y == In.model.legs[0].y);
	}
	// Cut short, it is none.
	Bytes.SetNum(Bytes.Num() - 20);
	FFileHelper::SaveArrayToFile(Bytes, *Path);
	TestFalse(TEXT("cut short: not read"), RammsCurb::LoadPlannerInput(Path, Back, Why));

	// With a list said to be less than nothing long, or longer than the file, it is none either (the first leg's table: its heights'
	// count stands after the mark, the version, the legs' count, two bytes and eight numbers).
	RammsCurb::SavePlannerInput(In, Path, Why);
	for (const int32 Said : { -1, MIN_int32, MAX_int32, 100000 })
	{
		FFileHelper::LoadFileToArray(Bytes, *Path);
		const TArray<uint8> Sound = Bytes;
		FMemory::Memcpy(Bytes.GetData() + 14 + 8 * sizeof(double), &Said, sizeof(Said));
		FFileHelper::SaveArrayToFile(Bytes, *Path);
		TestFalse(FString::Printf(TEXT("a list said to be %d long: not read"), Said), RammsCurb::LoadPlannerInput(Path, Back, Why));
		FFileHelper::SaveArrayToFile(Sound, *Path);
	}
	TestTrue(TEXT("(and as it was: read)"), RammsCurb::LoadPlannerInput(Path, Back, Why));

	// Damaged in the middle -- a grid that says it is wider than it is, a table with one list shorter -- it is refused with why, not
	// planned from past the ends of its lists.
	const auto Damaged = [&](const TCHAR* What, const TCHAR* Word, auto&& Damage) {
		rammp::curb::PlannerInput Bad = MadeUp();
		Damage(Bad);
		TestTrue(TEXT("written"), RammsCurb::SavePlannerInput(Bad, Path, Why));
		TestTrue(FString::Printf(TEXT("%s: refused (%s)"), What, *Why), !RammsCurb::LoadPlannerInput(Path, Back, Why) && Why.Contains(Word));
	};
	Damaged(TEXT("a wider grid"), TEXT("grid"), [](rammp::curb::PlannerInput& Bad) {
		int32 Field = 0;
		Bad.legs[1].grid.fields([&Field](auto& Value) {
			if constexpr (std::is_same_v<std::decay_t<decltype(Value)>, int>)
			{
				Value += Field == 4 ? 3 : 0;
			}
			++Field;
		});
	});
	Damaged(TEXT("a table that lacks a height"), TEXT("table"), [](rammp::curb::PlannerInput& Bad) {
		bool bFirst = true;
		Bad.model.legs[0].four_bar.fields([&bFirst](std::vector<double>& Values) {
			Values.resize(Values.size() - (bFirst ? 1 : 0));
			bFirst = false;
		});
	});
	Damaged(TEXT("a tuning with a speed that is none"), TEXT("tuning"), [](rammp::curb::PlannerInput& Bad) { Bad.tuning.leg_speed = std::numeric_limits<float>::infinity(); });
	Damaged(TEXT("a height that is none"), TEXT("number"), [](rammp::curb::PlannerInput& Bad) { Bad.origin_z = std::numeric_limits<double>::infinity(); });
	IFileManager::Get().Delete(*Path, false, true, true);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
