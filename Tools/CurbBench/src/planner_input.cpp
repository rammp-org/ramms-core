#include "planner_input.h"

#include "rammp_math/math.hpp"

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <type_traits>
#include <vector>

namespace CurbBench
{
	namespace
	{
		using rammp::Vec2d;
		using rammp::Vec3d;
		using namespace rammp::curb;

		// The tuning's fields: made from its declaration by CMakeLists.txt, one TUNING(type, name) a line.
		struct FField
		{
			const char* Name;
			bool (*Set)(Tuning&, const std::string&);
		};

		bool Parse(double& Out, const std::string& S)
		{
			char* End = nullptr;
			Out = std::strtod(S.c_str(), &End);
			return End != S.c_str() && *End == 0 && std::isfinite(Out);
		}
		std::vector<double> Numbers(const std::string& S)
		{
			std::vector<double> Out;
			std::stringstream	In(S);
			for (std::string Part; std::getline(In, Part, ',');)
			{
				double V = 0.0;
				if (!Parse(V, Part))
				{
					return {};
				}
				Out.push_back(V);
			}
			return Out;
		}
		bool SetField(float& F, const std::string& S)
		{
			double	   V = 0.0;
			const bool bOk = Parse(V, S);
			F = static_cast<float>(V);
			return bOk && std::isfinite(F);
		}
		bool SetField(bool& F, const std::string& S)
		{
			double V = 0.0;
			if (Parse(V, S))
			{
				F = V != 0.0;
				return true;
			}
			F = S == "true" || S == "True";
			return F || S == "false" || S == "False";
		}
		bool SetField(Vec2d& F, const std::string& S)
		{
			const std::vector<double> V = Numbers(S);
			F = V.size() == 2 ? Vec2d(V[0], V[1]) : F;
			return V.size() == 2;
		}
		bool SetField(Vec3d& F, const std::string& S)
		{
			const std::vector<double> V = Numbers(S);
			F = V.size() == 3 ? Vec3d(V[0], V[1], V[2]) : F;
			return V.size() == 3;
		}
		bool SetField(Gait& F, const std::string& S)
		{
			F = S.find("PerAxle") != std::string::npos ? Gait::PER_AXLE : Gait::PER_WHEEL;
			return F == Gait::PER_AXLE || S.find("PerWheel") != std::string::npos;
		}

		const FField Fields[] = {
#define TUNING(Type, Field) { #Field, [](Tuning& T, const std::string& V) { return SetField(T.Field, V); } },
#include "curb_tuning_fields.inc"
#undef TUNING
		};

		/** A field's name in RammsCore (MaxPlannedTiltDeg, bAllowPlannedStop) and in the library (max_planned_tilt_deg,
		 *  allow_planned_stop), as one. */
		std::string Plain(const std::string& Name)
		{
			std::string Out;
			for (std::size_t i = Name.size() > 1 && Name[0] == 'b' && std::isupper(static_cast<unsigned char>(Name[1])) ? 1 : 0; i < Name.size(); ++i)
			{
				if (Name[i] != '_')
				{
					Out += static_cast<char>(std::tolower(static_cast<unsigned char>(Name[i])));
				}
			}
			return Out;
		}

		// --- The file's bytes -------------------------------------------------------
		//
		// Unreal's archive: numbers as they are in memory, little end first; a flag as four bytes; an array as how many it has, then
		// each.

		struct FReader
		{
			std::vector<char> Bytes;
			std::size_t		  At = 0;
			bool			  bError = false;

			void Take(void* Out, std::size_t Size)
			{
				if (bError || Size > Bytes.size() - At)
				{
					bError = true;
					return;
				}
				if (Size > 0) // (none: Out, an empty list's, may be a null pointer)
				{
					std::memcpy(Out, Bytes.data() + At, Size);
					At += Size;
				}
			}
			template <typename T>
			requires std::is_arithmetic_v<T>
				FReader& operator<<(T& V)
			{
				Take(&V, sizeof(V));
				return *this;
			}
			FReader& operator<<(bool& V)
			{
				std::uint32_t Word = V;
				Take(&Word, sizeof(Word));
				V = Word != 0;
				return *this;
			}
			FReader& operator<<(Vec2d& V)
			{
				double X = 0.0, Y = 0.0;
				*this << X << Y;
				V = Vec2d(X, Y);
				return *this;
			}
			FReader& operator<<(Vec3d& V)
			{
				double X = 0.0, Y = 0.0, Z = 0.0;
				*this << X << Y << Z;
				V = Vec3d(X, Y, Z);
				return *this;
			}
			/** How many follow, each of so many bytes or more. */
			std::size_t Count(std::size_t Each)
			{
				std::int32_t N = 0;
				*this << N;
				if (N < 0 || (Bytes.size() - At) / Each < static_cast<std::size_t>(N))
				{
					bError = true;
					return 0;
				}
				return static_cast<std::size_t>(N);
			}
			template <typename T>
			requires std::is_arithmetic_v<T>
				FReader& operator<<(std::vector<T>& V)
			{
				V.resize(Count(sizeof(T)));
				Take(V.data(), V.size() * sizeof(T));
				return *this;
			}
			/** Each a bit, in words of 32. */
			FReader& operator<<(std::vector<bool>& V)
			{
				std::int32_t N = 0;
				*this << N;
				if (N < 0 || (Bytes.size() - At) / 4 < (static_cast<std::size_t>(N) + 31) / 32)
				{
					bError = true;
					return *this;
				}
				V.resize(static_cast<std::size_t>(N));
				std::uint32_t Word = 0;
				for (std::size_t i = 0; i < V.size(); ++i)
				{
					if (i % 32 == 0)
					{
						*this << Word;
					}
					V[i] = (Word >> (i % 32)) & 1;
				}
				return *this;
			}
			FReader& operator<<(FourBarTable& V)
			{
				V.fields([this](auto& Value) { *this << Value; });
				return *this;
			}
			FReader& operator<<(FiveBarGrid& V)
			{
				V.fields([this](auto& Value) { *this << Value; });
				return *this;
			}
		};

		// --- Unreal's tagged properties ------------------------------------------
		//
		// A reflected struct in such a file is a list of its properties, each with its name, its type and its size, up to one
		// named None. So one written by another version still reads: what it has and this does not is passed over.

		std::string ReadString(FReader& Ar)
		{
			std::int32_t N = 0;
			Ar << N;
			if (N < 0) // two bytes a character
			{
				std::string Out;
				for (std::int64_t i = 0; i < -std::int64_t{ N } && !Ar.bError; ++i)
				{
					std::uint16_t C = 0;
					Ar << C;
					Out += C && C < 128 ? static_cast<char>(C) : (C ? '?' : '\0');
				}
				return Out.substr(0, Out.find('\0'));
			}
			if (static_cast<std::size_t>(N) > Ar.Bytes.size() - Ar.At)
			{
				Ar.bError = true;
				return {};
			}
			std::string Out(N, '\0');
			Ar.Take(Out.data(), Out.size());
			return Out.substr(0, Out.find('\0'));
		}

		struct FTag
		{
			std::string Name;
			/** The type, and a struct's name. */
			std::string	 Type, Struct;
			std::int32_t Size = 0;
			bool		 bTrue = false;
		};

		bool ReadTag(FReader& Ar, FTag& Tag)
		{
			Tag = FTag();
			Tag.Name = ReadString(Ar);
			if (Ar.bError || Tag.Name.empty() || Tag.Name == "None")
			{
				return false;
			}
			// The type's name, then what it is of, each with how many of those follow it.
			std::int32_t Left = 1;
			for (std::int32_t i = 0; Left > 0 && !Ar.bError; ++i)
			{
				const std::string Name = ReadString(Ar);
				std::int32_t	  Inner = 0;
				Ar << Inner;
				if (Inner < 0 || Inner > 8) // (a map has two, and a struct its name and its guid)
				{
					Ar.bError = true;
					return false;
				}
				Left += Inner - 1;
				(i == 0 ? Tag.Type : Tag.Struct) = i < 2 ? Name : Tag.Struct;
			}
			std::uint8_t Flags = 0;
			Ar << Tag.Size << Flags;
			Tag.bTrue = (Flags & 0x10) != 0;
			if (Flags & 0x01) // an element of a fixed array
			{
				std::int32_t Index = 0;
				Ar << Index;
			}
			if (Flags & 0x02) // a guid
			{
				std::uint32_t Guid[4];
				Ar.Take(Guid, sizeof(Guid));
			}
			return !Ar.bError;
		}

		/** A simple property's value, as SetTuning takes it. */
		std::string ReadValue(FReader& Ar, const FTag& Tag)
		{
			char Text[160];
			if (Tag.Type == "BoolProperty")
			{
				return Tag.bTrue ? "1" : "0";
			}
			if (Tag.Type == "FloatProperty")
			{
				float V = 0.0f;
				Ar << V;
				std::snprintf(Text, sizeof(Text), "%.9g", V);
				return Text;
			}
			if (Tag.Type == "DoubleProperty")
			{
				double V = 0.0;
				Ar << V;
				std::snprintf(Text, sizeof(Text), "%.17g", V);
				return Text;
			}
			if (Tag.Type == "IntProperty")
			{
				std::int32_t V = 0;
				Ar << V;
				return std::to_string(V);
			}
			if (Tag.Type == "EnumProperty" || Tag.Type == "NameProperty" || Tag.Type == "ByteProperty")
			{
				return ReadString(Ar);
			}
			if (Tag.Struct == "Vector" || Tag.Struct == "Vector2D")
			{
				double V[3] = {};
				for (std::int32_t i = 0; i < (Tag.Struct == "Vector" ? 3 : 2); ++i)
				{
					Ar << V[i];
				}
				std::snprintf(Text, sizeof(Text), Tag.Struct == "Vector" ? "%.17g,%.17g,%.17g" : "%.17g,%.17g", V[0], V[1], V[2]);
				return Text;
			}
			return {};
		}

		template <typename F>
		void ReadStruct(FReader& Ar, F&& Take)
		{
			for (FTag Tag; ReadTag(Ar, Tag);)
			{
				const std::size_t End = Ar.At + static_cast<std::size_t>(rammp::max(0, Tag.Size));
				if (Tag.Size < 0 || End > Ar.Bytes.size())
				{
					Ar.bError = true;
					return;
				}
				if (Tag.Size > 0 || Tag.Type == "BoolProperty") // (a flag is in its tag)
				{
					Take(Tag);
				}
				Ar.At = End;
			}
		}

		void ReadPlane(FReader& Ar, Plane& P)
		{
			ReadStruct(Ar, [&](const FTag& Tag) {
				const std::string V = ReadValue(Ar, Tag);
				Ar.bError |= !(Tag.Name == "Origin" ? SetField(P.origin, V)
						: Tag.Name == "Gradient"	? SetField(P.gradient, V)
						: Tag.Name == "FitRmsCm"	? SetField(P.fit_rms_cm, V)
						: Tag.Name == "FitMaxCm"	? SetField(P.fit_max_cm, V)
													: true); // (one this does not know: another version's)
			});
		}
		void ReadTerrain(FReader& Ar, Terrain& T)
		{
			ReadStruct(Ar, [&](const FTag& Tag) {
				if (Tag.Name == "Near" || Tag.Name == "Far")
				{
					ReadPlane(Ar, Tag.Name == "Near" ? T.near_side : T.far_side);
					return;
				}
				const std::string V = ReadValue(Ar, Tag);
				Ar.bError |= !(Tag.Name == "bValid"		  ? SetField(T.valid, V)
						: Tag.Name == "EdgePoint"		  ? SetField(T.edge_point, V)
						: Tag.Name == "EdgeDirection"	  ? SetField(T.edge_direction, V)
						: Tag.Name == "EdgeNormal"		  ? SetField(T.edge_normal, V)
						: Tag.Name == "ApproachAngleDeg"  ? SetField(T.approach_angle_deg, V)
						: Tag.Name == "EdgeFitResidualCm" ? SetField(T.edge_fit_residual_cm, V)
						: Tag.Name == "StepHeightCm"	  ? SetField(T.step_height_cm, V)
						: Tag.Name == "StepHeightRangeCm" ? SetField(T.step_height_range_cm, V)
						: Tag.Name == "FarDepthCm"		  ? SetField(T.far_depth_cm, V)
						: Tag.Name == "bFarDepthObserved" ? SetField(T.far_depth_observed, V)
														  : true);
			});
		}

		/** RammsCurbPlanReplay.cpp's SerializeInput, reading. */
		bool ReadInput(FReader& Ar, PlannerInput& In)
		{
			std::uint32_t Magic = 0;
			std::int32_t  Version = 0;
			Ar << Magic << Version;
			if (Magic != 0x49504352 || Version < 1 || Version > 9)
			{
				return false;
			}
			std::int32_t N = 0;
			Ar << N;
			if (N < 0 || N > 64)
			{
				return false;
			}
			In.model.legs.resize(static_cast<std::size_t>(N));
			for (ModelLeg& L : In.model.legs)
			{
				std::uint8_t Kind = 0, Axle = 0;
				Ar << Kind << Axle << L.y << L.radius_cm << L.contact_width_cm << L.moving_mass_kg << L.zero_pose << L.roll_direction << L.four_bar;
				L.kind = static_cast<LegKind>(Kind); // (what is none of them, problem() says)
				L.axle = static_cast<rammp::curb::Axle>(Axle);
			}
			Ar << In.model.center_of_mass << In.model.mass_kg << In.model.belly_half_extent << In.model.belly_underside_cm;
			ModelSeat& S = In.model.seat;
			if (Version >= 3)
			{
				Ar << S.has << S.zero_pivot << S.mechanism_mass_kg << S.payload_mass_kg << S.payload_offset << S.height_cm << S.x_range << S.max_pitch_rad
				   << S.tilts << S.shift_speed_cm_s;
			}
			if (Version >= 4)
			{
				Ar << S.aft_speed_up_cm_s << S.fore_slow_down_cm_s << S.shift_accel_cm_s2;
			}
			Ar << N;
			if (N < 0 || N > 64)
			{
				return false;
			}
			In.legs.resize(static_cast<std::size_t>(N));
			for (PlannerLeg& L : In.legs)
			{
				L.name = ReadString(Ar);
				Ar << L.tyre_width_cm << L.preload_cm << L.measured << L.off_ground << L.max_crank_rate_rad_s << L.grid;
			}
			ReadTerrain(Ar, In.terrain);
			ReadStruct(Ar, [&](const FTag& Tag) {
				const std::string V = ReadValue(Ar, Tag);
				Ar.bError |= !TuningField(Tag.Name).empty() && !SetTuning(In.tuning, Tag.Name, V);
			});
			Ar << In.origin << In.origin_z << In.heading << In.attitude_deg << In.entry_speed_cm_s << In.try_no_walk << In.try_knots << In.try_search;
			if (Version >= 2)
			{
				Ar << In.on_the_move;
			}
			if (Version >= 5)
			{
				FinishStance& F = In.finish;
				Ar << F.valid << F.lift << F.lift_z << F.has_centre_x << F.centre_x << F.has_seat_x << F.seat_x;
			}
			if (Version >= 6)
			{
				Ar << In.seat_reach_share;
			}
			if (Version >= 7)
			{
				Ar << In.margin_acceleration << In.margin_deceleration;
			}
			if (Version >= 8)
			{
				Ar << In.command_delay_seconds;
			}
			if (Version >= 9)
			{
				Ar << In.seat_fallback.set << In.seat_fallback.height_cm << In.seat_fallback.x_range;
			}
			return !Ar.bError;
		}
	} // namespace

	std::string TuningField(const std::string& Name)
	{
		const std::string Asked = Plain(Name);
		for (const FField& F : Fields)
		{
			if (Asked == Plain(F.Name))
			{
				return F.Name;
			}
		}
		return {};
	}

	bool SetTuning(rammp::curb::Tuning& Tuning, const std::string& Name, const std::string& Value)
	{
		const std::string Asked = TuningField(Name);
		for (const FField& F : Fields)
		{
			if (Asked == F.Name)
			{
				return F.Set(Tuning, Value);
			}
		}
		return false;
	}

	bool LoadInput(const std::string& Path, PlannerInput& Out, std::string& OutWhy)
	{
		std::ifstream In(Path, std::ios::binary);
		if (!In)
		{
			OutWhy = "cannot read " + Path;
			return false;
		}
		FReader Ar;
		try
		{
			Ar.Bytes.assign(std::istreambuf_iterator<char>(In), std::istreambuf_iterator<char>());
		}
		catch (const std::ios_base::failure&) // a folder
		{
			OutWhy = "cannot read " + Path;
			return false;
		}
		Out = PlannerInput();
		if (!ReadInput(Ar, Out))
		{
			OutWhy = Path + " is not a planner input, or not a version of one this reads";
			return false;
		}
		if (const std::string Problem = problem(Out); !Problem.empty())
		{
			OutWhy = Path + " is damaged: " + Problem;
			return false;
		}
		return true;
	}

	namespace
	{
		double Rad(double Deg)
		{
			return rammp::deg_to_rad(Deg);
		}
		/** The attitude (deg: X pitch, Y roll) of a base standing flat on a surface, heading that way. */
		Vec2d FlatOn(const Vec2d& Gradient, const Vec2d& Heading)
		{
			const double Ahead = rammp::dot(Gradient, Heading), Right = rammp::dot(Gradient, Vec2d(-Heading.y(), Heading.x()));
			return Vec2d(rammp::rad_to_deg(std::atan(Ahead)), rammp::rad_to_deg(std::atan2(Right, std::sqrt(1.0 + Ahead * Ahead))));
		}
	} // namespace

	void StandBefore(const FCurb& Curb, PlannerInput& In)
	{
		const double A = Rad(Curb.ApproachDeg);
		const Vec2d	 N(std::cos(A), std::sin(A)), E(-N.y(), N.x());
		const double Height = (In.origin_z - In.terrain.near_side.height_at(In.origin)) / std::sqrt(1.0 + In.terrain.near_side.gradient.magnitude_squared()); // off the plane
		const Vec2d	 Off = In.attitude_deg - FlatOn(In.terrain.near_side.gradient, rammp::unit(In.heading));
		const Vec2d	 NearG = N * std::tan(Rad(Curb.NearDeg.x())) + E * std::tan(Rad(Curb.NearDeg.y()));
		const Vec2d	 FarG = N * std::tan(Rad(Curb.FarDeg.x())) + E * std::tan(Rad(Curb.FarDeg.y()));
		const Vec2d	 At(Curb.GapCm, 0.0);

		Terrain T;
		T.valid = true;
		T.edge_normal = N;
		T.edge_direction = E;
		T.approach_angle_deg = static_cast<float>(rammp::rad_to_deg(A));
		T.near_side.gradient = NearG;
		T.edge_point = Vec3d(At.x(), At.y(), T.near_side.height_at(At));
		T.far_side.origin = Vec3d(At.x(), At.y(), T.edge_point.z() + Curb.StepCm);
		T.far_side.gradient = FarG;
		T.step_height_cm = static_cast<float>(Curb.StepCm);
		const double Half = 45.0; // the stretch of edge under the robot, either side
		T.step_height_range_cm = Vec2d(rammp::min(T.step_at(-Half), T.step_at(Half)), rammp::max(T.step_at(-Half), T.step_at(Half)));
		T.far_depth_cm = static_cast<float>(Curb.FarDepthCm);
		In.terrain = T;

		In.origin = Vec2d{};
		In.heading = Vec2d(1.0, 0.0);
		In.origin_z = Height * std::sqrt(1.0 + NearG.magnitude_squared()); // as far off it, its legs as they were
		In.attitude_deg = FlatOn(NearG, In.heading) + Off;
		In.entry_speed_cm_s = 0.0;
		In.on_the_move = false;
	}

	PlannerInput MadeUpRobot()
	{
		constexpr double  Radius = 9.0, Stand = 14.0;
		const char* const Names[] = { "front_left", "front_right", "left_center", "right_center", "rear_left", "rear_right" };

		PlannerInput In;
		RobotModel&	 M = In.model;
		M.center_of_mass = Vec3d(0.0, 0.0, 12.0);
		M.mass_kg = 100.0;
		M.belly_half_extent = Vec2d(36.0, 17.0);
		M.belly_underside_cm = 2.5;
		for (std::int32_t i = 0; i < 6; ++i)
		{
			const bool	 bCentre = i == 2 || i == 3;
			const double Sign = i < 2 ? 1.0 : -1.0;
			ModelLeg&	 L = M.legs.emplace_back();
			L.kind = bCentre ? LegKind::FIVE_BAR : LegKind::FOUR_BAR;
			L.axle = i < 2 ? rammp::curb::Axle::FRONT : (i < 4 ? rammp::curb::Axle::CENTER : rammp::curb::Axle::REAR);
			L.y = (i % 2 == 0 ? -1.0 : 1.0) * (bCentre ? 27.0 : 25.0);
			L.radius_cm = Radius;
			L.contact_width_cm = 6.0;
			L.moving_mass_kg = bCentre ? 7.0 : 6.0;
			PlannerLeg& P = In.legs.emplace_back();
			P.name = Names[i];
			P.tyre_width_cm = 6.0;
			P.preload_cm = In.tuning.plant_preload + (bCentre ? In.tuning.main_wheel_preload : 0.0f);
			const double Z = Radius - P.preload_cm - Stand;
			if (bCentre)
			{
				// Its reach a dome, 14 cm high and 15 cm low at its middle.
				L.zero_pose = Vec2d(0.0, -3.0);
				P.grid.build(
					[](double X, double H) { return std::fabs(X) <= 26.0 && H <= 14.0 - X * X / 80.0 && H >= -15.0 + X * X / 80.0; },
					Vec2d(-30.0, 30.0), Vec2d(-20.0, 20.0));
				P.measured = Vec2d(0.0, Z);
			}
			else
			{
				// A parallelogram whose wheel swings on a 21 cm arm, 45 cm out at mid height.
				rammp::linkage::FourBarSpec Spec;
				Spec.crank_pivot = Vec2d(24.0 * Sign, 6.0);
				Spec.crank_arm = Vec2d(15.0 * Sign, 0.0);
				Spec.crank_angle_sign = static_cast<float>(Sign);
				Spec.coupler_length = 6.0f;
				Spec.rocker_pivot = Vec2d(24.0 * Sign, 0.0);
				Spec.rocker_pin = Vec2d(15.0 * Sign, 0.0);
				Spec.rocker_angle_sign = static_cast<float>(Sign);
				Spec.wheel_on_rocker = Vec2d(21.0 * Sign, -2.0);
				Spec.wheel_offset = Vec2d{};
				Spec.crank_range = Vec2d(-0.7, 0.7);
				Spec.rocker_range = Vec2d(-1.2, 1.2);
				L.four_bar.build(Spec);
				L.zero_pose = Vec2d(L.four_bar.x_at(-2.0), -2.0);
				P.measured = Vec2d(L.four_bar.x_at(Z), Z);
			}
		}
		In.origin_z = Stand;
		In.heading = Vec2d(1.0, 0.0);
		In.terrain.valid = true;
		return In;
	}
} // namespace CurbBench
