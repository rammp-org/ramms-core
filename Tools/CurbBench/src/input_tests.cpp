// The curbs the bench makes up, the robot standing before them, and the files a robot is read from (planner_input.h).
#include "planner_input.h"

#include "rammp_curb/executor.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/setting.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

using rammp::Vec2d;
using rammp::Vec3d;
using namespace rammp::curb;

namespace
{
	int GFailed = 0;

	void Say(bool bOk, const char* Format, double A, double B)
	{
		if (!bOk)
		{
			std::printf("FAIL  ");
			std::printf(Format, A, B);
			std::printf("\n");
			++GFailed;
		}
	}
	/** The least distance (cm) of a wheel's bottom over the near surface, and the most. */
	Vec2d Gaps(const PlannerInput& In)
	{
		Vec2d		 Out(1e9, -1e9);
		const double P = rammp::deg_to_rad(In.attitude_deg.x()), R = rammp::deg_to_rad(In.attitude_deg.y());
		for (int i = 0; i < rammp::count(In.legs); ++i)
		{
			const ChassisFrame F = chassis_frame_from(Vec3d(In.heading.x(), In.heading.y(), 0.0), P, R, Vec3d(In.origin.x(), In.origin.y(), In.origin_z), Vec3d{});
			const Vec3d		   W = F.to_world(Vec3d(In.legs[i].measured.x(), In.model.legs[i].y, In.legs[i].measured.y()));
			const Vec2d		   G = In.terrain.near_side.gradient;
			const double	   Gap = (W.z() - In.terrain.near_side.height_at(Vec2d(W.x(), W.y()))) / std::sqrt(1.0 + G.magnitude_squared()) - In.model.legs[i].radius_cm;
			Out = Vec2d(rammp::min(Out.x(), Gap), rammp::max(Out.y(), Gap));
		}
		return Out;
	}

	/** An input as Unreal writes it (RammsCurbPlanReplay.cpp's SerializeInput, version 9), for reading it back. */
	struct FWriter
	{
		std::string Bytes;

		template <typename T>
		requires std::is_arithmetic_v<T>
		void Put(T V)
		{
			Bytes.append(reinterpret_cast<const char*>(&V), sizeof(V));
		}
		void Put(bool V) { Put<std::uint32_t>(V); }
		void Put(const Vec2d& V) { All(V.x(), V.y()); }
		void Put(const Vec3d& V) { All(V.x(), V.y(), V.z()); }
		void Put(const char* V)
		{
			const std::string Text(V);
			Put(static_cast<std::int32_t>(Text.size() + 1));
			Bytes.append(Text.c_str(), Text.size() + 1);
		}
		template <typename T>
		void Put(const std::vector<T>& V)
		{
			Put(static_cast<std::int32_t>(V.size()));
			for (const T& One : V)
			{
				Put(One);
			}
		}
		void Put(const std::vector<bool>& V)
		{
			Put(static_cast<std::int32_t>(V.size()));
			std::vector<std::uint32_t> Words((V.size() + 31) / 32);
			for (std::size_t i = 0; i < V.size(); ++i)
			{
				Words[i / 32] |= static_cast<std::uint32_t>(V[i]) << (i % 32);
			}
			for (const std::uint32_t Word : Words)
			{
				Put(Word);
			}
		}
		template <typename... T>
		void All(const T&... V)
		{
			(Put(V), ...);
		}
		void Put(const FWriter& V) { Bytes += V.Bytes; }
		/** A flag is in its tag. */
		void Flag(const char* Name, bool V) { All(Name, "BoolProperty", std::int32_t{ 0 }, std::int32_t{ 0 }, static_cast<std::uint8_t>(V ? 0x10 : 0)); }
		/** A property of a reflected struct: its name, its type (and a struct's), its size, its value. */
		template <typename T>
		void Property(const char* Name, const char* Type, const char* Struct, const T& V)
		{
			All(Name, Type, static_cast<std::int32_t>(Struct ? 1 : 0));
			if (Struct)
			{
				All(Struct, std::int32_t{ 0 });
			}
			FWriter Value;
			Value.Put(V);
			All(static_cast<std::int32_t>(Value.Bytes.size()), std::uint8_t{ 0 });
			Bytes += Value.Bytes;
		}
	};
	std::string Written(PlannerInput In)
	{
		FWriter W;
		W.All(std::uint32_t{ 0x49504352 }, std::int32_t{ 9 }, static_cast<std::int32_t>(In.model.legs.size()));
		const auto Field = [&W](auto& V) { W.Put(V); };
		for (ModelLeg& L : In.model.legs)
		{
			W.All(static_cast<std::uint8_t>(L.kind), static_cast<std::uint8_t>(L.axle), L.y, L.radius_cm, L.contact_width_cm, L.moving_mass_kg, L.zero_pose, L.roll_direction);
			L.four_bar.fields(Field);
		}
		const ModelSeat& S = In.model.seat;
		W.All(In.model.center_of_mass, In.model.mass_kg, In.model.belly_half_extent, In.model.belly_underside_cm);
		W.All(S.has, S.zero_pivot, S.mechanism_mass_kg, S.payload_mass_kg, S.payload_offset, S.height_cm, S.x_range, S.max_pitch_rad, S.tilts, S.shift_speed_cm_s);
		W.All(S.aft_speed_up_cm_s, S.fore_slow_down_cm_s, S.shift_accel_cm_s2, static_cast<std::int32_t>(In.legs.size()));
		for (PlannerLeg& L : In.legs)
		{
			W.All(L.name.c_str(), L.tyre_width_cm, L.preload_cm, L.measured, L.off_ground, L.max_crank_rate_rad_s);
			L.grid.fields(Field);
		}
		const Terrain& T = In.terrain;
		W.Property("StepHeightCm", "FloatProperty", nullptr, T.step_height_cm);
		W.Flag("bValid", T.valid);
		W.Property("EdgePoint", "StructProperty", "Vector", T.edge_point);
		W.Property("EdgeDirection", "StructProperty", "Vector2D", T.edge_direction);
		W.Property("EdgeNormal", "StructProperty", "Vector2D", T.edge_normal);
		W.Property("ApproachAngleDeg", "FloatProperty", nullptr, T.approach_angle_deg);
		W.Property("StepHeightRangeCm", "StructProperty", "Vector2D", T.step_height_range_cm);
		W.Property("FarDepthCm", "FloatProperty", nullptr, T.far_depth_cm);
		W.Property("SomethingNew", "DoubleProperty", nullptr, 3.0); // (one this does not know)
		for (const Plane* P : { &T.near_side, &T.far_side })
		{
			FWriter Inner;
			Inner.Property("Origin", "StructProperty", "Vector", P->origin);
			Inner.Property("Gradient", "StructProperty", "Vector2D", P->gradient);
			Inner.Put("None");
			W.Property(P == &T.near_side ? "Near" : "Far", "StructProperty", "RammsCurbPlane", Inner);
		}
		W.Put("None");
		W.Property("LegSpeed", "FloatProperty", nullptr, In.tuning.leg_speed);
		W.Put("None");
		W.All(In.origin, In.origin_z, In.heading, In.attitude_deg, In.entry_speed_cm_s, In.try_no_walk, In.try_knots, In.try_search, In.on_the_move);
		W.All(In.finish.valid, In.finish.lift, In.finish.lift_z, In.finish.has_centre_x, In.finish.centre_x, In.finish.has_seat_x, In.finish.seat_x);
		W.All(In.seat_reach_share, In.margin_acceleration, In.margin_deceleration, In.command_delay_seconds);
		W.All(In.seat_fallback.set, In.seat_fallback.height_cm, In.seat_fallback.x_range);
		return W.Bytes;
	}

	/** An input's file read back; cut anywhere, refused; and with any of its bytes changed, refused or one that can be planned from. */
	void ReadsFiles()
	{
		const std::string Path = "input_tests.planin";
		const auto		  Load = [&Path](const std::string& Bytes, PlannerInput& Out, std::string& Why) {
			   std::ofstream(Path, std::ios::binary).write(Bytes.data(), static_cast<std::streamsize>(Bytes.size()));
			   return CurbBench::LoadInput(Path, Out, Why);
		};
		PlannerInput In = CurbBench::MadeUpRobot(), Back;
		CurbBench::FCurb Curb;
		Curb.StepCm = 12.5;
		Curb.ApproachDeg = 10.0;
		CurbBench::StandBefore(Curb, In);
		In.tuning.leg_speed = 41.5f;
		In.finish.lift = { 1, 0, 0, 0, 0, 0 };
		In.seat_reach_share = 0.75;
		In.seat_fallback.x_range = Vec2d(-4.0, 6.0);
		const std::string Whole = Written(In);
		std::string		  Why;
		Say(Load(Whole, Back, Why), "a file read (%.0f bytes of %.0f)", static_cast<double>(Whole.size()), 0.0);
		Say(Written(Back) == Whole, "and what is read is what was written (%.0f legs, %.0f)", static_cast<double>(Back.legs.size()), 6.0);

		for (std::size_t At = 0; At < Whole.size(); At += 1 + At / 40)
		{
			Say(!Load(Whole.substr(0, At), Back, Why) && !Why.empty(), "cut after %.0f bytes of %.0f: refused", static_cast<double>(At), static_cast<double>(Whole.size()));
		}
		// (What a list's length, a size or a number becomes: nothing, a lot, less than nothing.)
		int Refused = 0, Read = 0, Planned = 0;
		for (std::size_t At = 0; At < Whole.size(); At += 1 + At / 60)
		{
			for (const char To : { '\0', '\x7f', '\xff' })
			{
				std::string Bad = Whole;
				Bad[At] = To;
				const bool bRead = Load(Bad, Back, Why);
				Refused += bRead ? 0 : 1;
				if (bRead && ++Read % 40 == 0) // one to plan from: it comes back from that, with a plan or without
				{
					Planned += plan_crossing(Back).is_valid() ? 1 : 0;
				}
			}
		}
		Say(Refused > 20 && Planned > 15, "many of those are refused, and many planned: %.0f and %.0f", Refused, Planned);

		for (const float None : { std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity() })
		{
			PlannerInput Lost = In;
			Lost.tuning.leg_speed = None;
			Say(!Load(Written(Lost), Back, Why), "a tuning with a number that is none: refused (%.0f %.0f)", None, 0.0);
		}
		// A type with more parts than any has, and a text that is less than nothing long.
		FWriter Parts, Text;
		Parts.All("StepHeightCm", "FloatProperty", std::int32_t{ 0x7fffffff });
		Text.Put(std::int32_t{ -2147483647 - 1 });
		const std::size_t Terrain = Whole.find("StepHeightCm") - 4;
		for (const std::string& Odd : { Parts.Bytes, Text.Bytes })
		{
			Say(!Load(Whole.substr(0, Terrain) + Odd + Whole.substr(Terrain + Odd.size()), Back, Why), "a property that is none: refused (%.0f %.0f)", 0.0, 0.0);
		}
		Say(!CurbBench::LoadInput(".", Back, Why), "a folder: refused (%.0f %.0f)", 0.0, 0.0);
		PlannerInput Wide = In;
		int			 Field = 0;
		Wide.legs[2].grid.fields([&Field](auto& V) {
			if constexpr (std::is_same_v<std::decay_t<decltype(V)>, int>)
			{
				V += Field == 4 ? 1 : 0;
			}
			++Field;
		});
		Say(!Load(Written(Wide), Back, Why) && Why.find("grid") != std::string::npos, "a grid that is not as wide as it says: refused (%.0f %.0f)", 0.0, 0.0);
		std::remove(Path.c_str());
	}
} // namespace

int main()
{
	// A robot pitched on level ground, its legs as long as that takes: it stands as well before a curb, on any slope, whichever way it was
	// heading. (Stood flat there, with the legs of its pitched stance, its rear wheels were in the air.)
	PlannerInput Pitched = CurbBench::MadeUpRobot();
	Pitched.attitude_deg = Vec2d(3.5, 0.0);
	for (int i = 0; i < rammp::count(Pitched.legs); ++i)
	{
		Vec2d& Leg = Pitched.legs[i].measured;
		Leg = Vec2d(Leg.x(), Leg.y() - Leg.x() * std::tan(rammp::deg_to_rad(3.5)));
	}
	const Vec2d Was = Gaps(Pitched), Flat = Gaps(CurbBench::MadeUpRobot()); // (its wheels are pressed in by their preloads)
	Say(std::fabs(Was.x() - Flat.x()) < 0.1 && std::fabs(Was.y() - Flat.y()) < 0.1, "it stands on its wheels to begin with: %.2f to %.2f cm", Was.x(), Was.y());
	PlannerInput Turned = Pitched;
	Turned.heading = Vec2d(0.6, 0.8);
	for (const PlannerInput& Robot : { Pitched, Turned })
	{
		for (const double Rise : { 0.0, 4.0, -4.0 })
		{
			for (const double Side : { 0.0, 3.0 })
			{
				PlannerInput	 In = Robot;
				CurbBench::FCurb Curb;
				Curb.StepCm = 12.0;
				Curb.ApproachDeg = 10.0;
				Curb.NearDeg = Curb.FarDeg = Vec2d(Rise, Side);
				CurbBench::StandBefore(Curb, In);
				const Vec2d Is = Gaps(In);
				Say(std::fabs(Is.x() - Was.x()) < 0.15 && std::fabs(Is.y() - Was.y()) < 0.15, "its wheels as far off the ground as they were: %.2f to %.2f cm", Is.x(), Is.y());
				Say(std::fabs(In.attitude_deg.x() - 3.5 - (Rise * std::cos(rammp::deg_to_rad(10.0)) - Side * std::sin(rammp::deg_to_rad(10.0)))) < 0.1,
					"its pitch over the slope kept: %.2f deg on a slope of %.0f", In.attitude_deg.x(), Rise);
			}
		}
	}
	// One that stood on a slope stands flat on level ground.
	PlannerInput	 Sloped = CurbBench::MadeUpRobot();
	CurbBench::FCurb Slope, Level;
	Slope.NearDeg = Slope.FarDeg = Vec2d(5.0, 2.0);
	Slope.StepCm = Level.StepCm = 10.0;
	CurbBench::StandBefore(Slope, Sloped);
	CurbBench::StandBefore(Level, Sloped);
	const double Stood = CurbBench::MadeUpRobot().origin_z;
	Say(std::fabs(Sloped.origin_z - Stood) < 1e-9, "from a slope to level ground: %.3f cm high, not %.3f", Sloped.origin_z, Stood);
	Say(rammp::length(Sloped.attitude_deg) < 1e-9, "from a slope to level ground: %.3f deg of pitch, %.3f of roll", Sloped.attitude_deg.x(), Sloped.attitude_deg.y());

	ReadsFiles();

	// A field of the tuning by either name it has, and what is none.
	rammp::curb::Tuning Tuning;
	Say(CurbBench::SetTuning(Tuning, "LegSpeed", "41") && Tuning.leg_speed == 41.0f, "RammsCore's name: %.1f, not %.1f", Tuning.leg_speed, 41.0);
	Say(CurbBench::SetTuning(Tuning, "leg_speed", "42") && Tuning.leg_speed == 42.0f, "the library's name: %.1f, not %.1f", Tuning.leg_speed, 42.0);
	Say(CurbBench::SetTuning(Tuning, "bAllowPlannedStop", "false") && !Tuning.allow_planned_stop, "a switch: %.0f, not %.0f", Tuning.allow_planned_stop, 0.0);
	Say(CurbBench::SetTuning(Tuning, "CenterOfMass", "1,2,3") && Tuning.center_of_mass.z() == 3.0, "a vector: %.1f, not %.1f", Tuning.center_of_mass.z(), 3.0);
	Say(!CurbBench::SetTuning(Tuning, "NoSuchField", "1") && !CurbBench::SetTuning(Tuning, "LegSpeed", "fast"), "no such field, no number (%.0f %.0f)", 0.0, 0.0);
	Say(CurbBench::TuningField("bAllowPlannedStop") == "allow_planned_stop" && CurbBench::TuningField("allow_planned_stop") == "allow_planned_stop" && CurbBench::TuningField("NoSuchField").empty(),
		"both names are one field's (%.0f %.0f)", 0.0, 0.0);
	std::printf(GFailed ? "%d wrong\n" : "the curbs, the files and the names are as they should be\n", GFailed);
	return GFailed ? 1 : 0;
}
