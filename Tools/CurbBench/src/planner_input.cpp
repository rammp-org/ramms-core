#include "planner_input.h"

#include <fstream>
#include <sstream>

namespace CurbBench
{
	namespace
	{
		// The tuning's fields: made from its declaration by CMakeLists.txt, one TUNING(type, name) a line.
		struct FField
		{
			const char* Name;
			bool (*Set)(FRammsCurbTuning&, const std::string&);
		};

		bool Parse(double& Out, const std::string& S)
		{
			char* End = nullptr;
			Out = std::strtod(S.c_str(), &End);
			return End != S.c_str() && *End == 0 && !std::isnan(Out);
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
			return bOk;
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
		bool SetField(FVector2D& F, const std::string& S)
		{
			const std::vector<double> V = Numbers(S);
			F = V.size() == 2 ? FVector2D(V[0], V[1]) : F;
			return V.size() == 2;
		}
		bool SetField(FVector& F, const std::string& S)
		{
			const std::vector<double> V = Numbers(S);
			F = V.size() == 3 ? FVector(V[0], V[1], V[2]) : F;
			return V.size() == 3;
		}
		bool SetField(ERammsCurbGait& F, const std::string& S)
		{
			F = S.find("PerAxle") != std::string::npos ? ERammsCurbGait::PerAxle : ERammsCurbGait::PerWheel;
			return F == ERammsCurbGait::PerAxle || S.find("PerWheel") != std::string::npos;
		}

		const FField Fields[] = {
#define TUNING(Type, Field) { #Field, [](FRammsCurbTuning& T, const std::string& V) { return SetField(T.Field, V); } },
#include "curb_tuning_fields.inc"
#undef TUNING
		};

		// --- Unreal's tagged properties ------------------------------------------
		//
		// A reflected struct in such a file is a list of its properties, each with its name, its type and its size, up to one
		// named None. So one written by another version still reads: what it has and this does not is passed over.

		std::string ReadString(FArchive& Ar)
		{
			int32 N = 0;
			Ar << N;
			if (N < 0) // two bytes a character
			{
				std::string Out;
				for (int32 i = 0; i < -N && !Ar.bError; ++i)
				{
					uint16 C = 0;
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
			Ar.Serialize(Out.data(), N);
			return Out.substr(0, Out.find('\0'));
		}

		struct FTag
		{
			std::string Name;
			/** The type, and a struct's name. */
			std::string Type, Struct;
			int32		Size = 0;
			bool		bTrue = false;
		};

		bool ReadTag(FArchive& Ar, FTag& Tag)
		{
			Tag = FTag();
			Tag.Name = ReadString(Ar);
			if (Ar.bError || Tag.Name.empty() || Tag.Name == "None")
			{
				return false;
			}
			// The type's name, then what it is of, each with how many of those follow it.
			int32 Left = 1;
			for (int32 i = 0; Left > 0 && !Ar.bError; ++i)
			{
				const std::string Name = ReadString(Ar);
				int32			  Inner = 0;
				Ar << Inner;
				Left += Inner - 1;
				(i == 0 ? Tag.Type : Tag.Struct) = i < 2 ? Name : Tag.Struct;
			}
			uint8 Flags = 0;
			Ar << Tag.Size << Flags;
			Tag.bTrue = (Flags & 0x10) != 0;
			if (Flags & 0x01) // an element of a fixed array
			{
				int32 Index = 0;
				Ar << Index;
			}
			if (Flags & 0x02) // a guid
			{
				uint32 Guid[4];
				Ar.Serialize(Guid, sizeof(Guid));
			}
			return !Ar.bError;
		}

		/** A simple property's value, as SetTuning takes it. */
		std::string ReadValue(FArchive& Ar, const FTag& Tag)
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
				int32 V = 0;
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
				for (int32 i = 0; i < (Tag.Struct == "Vector" ? 3 : 2); ++i)
				{
					Ar << V[i];
				}
				std::snprintf(Text, sizeof(Text), Tag.Struct == "Vector" ? "%.17g,%.17g,%.17g" : "%.17g,%.17g", V[0], V[1], V[2]);
				return Text;
			}
			return {};
		}

		template <typename F>
		void ReadStruct(FArchive& Ar, F&& Take)
		{
			for (FTag Tag; ReadTag(Ar, Tag);)
			{
				const std::size_t End = Ar.At + static_cast<std::size_t>(FMath::Max(0, Tag.Size));
				Take(Tag);
				if (End > Ar.Bytes.size())
				{
					Ar.bError = true;
					return;
				}
				Ar.At = End;
			}
		}

		void ReadPlane(FArchive& Ar, FRammsCurbPlane& P)
		{
			ReadStruct(Ar, [&](const FTag& Tag) {
				const std::string V = ReadValue(Ar, Tag);
				Tag.Name == "Origin"		 ? SetField(P.Origin, V)
					: Tag.Name == "Gradient" ? SetField(P.Gradient, V)
					: Tag.Name == "FitRmsCm" ? SetField(P.FitRmsCm, V)
					: Tag.Name == "FitMaxCm" ? SetField(P.FitMaxCm, V)
											 : false;
			});
		}
		void ReadTerrain(FArchive& Ar, FRammsCurbTerrain& T)
		{
			ReadStruct(Ar, [&](const FTag& Tag) {
				if (Tag.Name == "Near" || Tag.Name == "Far")
				{
					ReadPlane(Ar, Tag.Name == "Near" ? T.Near : T.Far);
					return;
				}
				const std::string V = ReadValue(Ar, Tag);
				Tag.Name == "bValid"				  ? SetField(T.bValid, V)
					: Tag.Name == "EdgePoint"		  ? SetField(T.EdgePoint, V)
					: Tag.Name == "EdgeDirection"	  ? SetField(T.EdgeDirection, V)
					: Tag.Name == "EdgeNormal"		  ? SetField(T.EdgeNormal, V)
					: Tag.Name == "ApproachAngleDeg"  ? SetField(T.ApproachAngleDeg, V)
					: Tag.Name == "EdgeFitResidualCm" ? SetField(T.EdgeFitResidualCm, V)
					: Tag.Name == "StepHeightCm"	  ? SetField(T.StepHeightCm, V)
					: Tag.Name == "StepHeightRangeCm" ? SetField(T.StepHeightRangeCm, V)
					: Tag.Name == "FarDepthCm"		  ? SetField(T.FarDepthCm, V)
					: Tag.Name == "bFarDepthObserved" ? SetField(T.bFarDepthObserved, V)
													  : false;
			});
		}

		/** RammsCurbPlanReplay.cpp's SerializeInput, reading. */
		bool ReadInput(FArchive& Ar, RammsCurb::FPlannerInput& In)
		{
			uint32 Magic = 0;
			int32  Version = 0;
			Ar << Magic << Version;
			if (Magic != 0x49504352 || Version < 1 || Version > 9)
			{
				return false;
			}
			int32 N = 0;
			Ar << N;
			if (N < 0 || N > 64)
			{
				return false;
			}
			In.Model.Legs.SetNum(N);
			for (RammsCurb::FModelLeg& L : In.Model.Legs)
			{
				uint8 Kind = 0, Axle = 0;
				Ar << Kind << Axle << L.Y << L.RadiusCm << L.ContactWidthCm << L.MovingMassKg << L.ZeroPose << L.RollDirection << L.FourBar;
				L.Kind = static_cast<ERammsCurbLegKind>(Kind);
				L.Axle = static_cast<ERammsCurbAxle>(Axle);
			}
			Ar << In.Model.CenterOfMass << In.Model.MassKg << In.Model.BellyHalfExtent << In.Model.BellyUndersideCm;
			RammsCurb::FModelSeat& S = In.Model.Seat;
			if (Version >= 3)
			{
				Ar << S.bHas << S.ZeroPivot << S.MechanismMassKg << S.PayloadMassKg << S.PayloadOffset << S.HeightCm << S.XRange << S.MaxPitchRad
				   << S.bTilts << S.ShiftSpeedCmS;
			}
			if (Version >= 4)
			{
				Ar << S.AftSpeedUpCmS << S.ForeSlowDownCmS << S.ShiftAccelCmS2;
			}
			Ar << N;
			if (N < 0 || N > 64)
			{
				return false;
			}
			In.Legs.SetNum(N);
			for (RammsCurb::FPlannerLeg& L : In.Legs)
			{
				L.Name = FName(ReadString(Ar).c_str());
				Ar << L.TyreWidthCm << L.PreloadCm << L.Measured << L.bOffGround << L.MaxCrankRateRadS << L.Grid;
			}
			ReadTerrain(Ar, In.Terrain);
			ReadStruct(Ar, [&](const FTag& Tag) { SetTuning(In.Tuning, Tag.Name, ReadValue(Ar, Tag)); });
			Ar << In.Origin << In.OriginZ << In.Heading << In.AttitudeDeg << In.EntrySpeedCmS << In.bTryNoWalk << In.bTryKnots << In.bTrySearch;
			if (Version >= 2)
			{
				Ar << In.bOnTheMove;
			}
			if (Version >= 5)
			{
				RammsCurb::FFinishStance& F = In.Finish;
				Ar << F.bValid << F.Lift << F.LiftZ << F.bHasCentreX << F.CentreX << F.bHasSeatX << F.SeatX;
			}
			if (Version >= 6)
			{
				Ar << In.SeatReachShare;
			}
			if (Version >= 7)
			{
				Ar << In.MarginAcceleration << In.MarginDeceleration;
			}
			if (Version >= 8)
			{
				Ar << In.CommandDelaySeconds;
			}
			if (Version >= 9)
			{
				Ar << In.SeatFallback.bSet << In.SeatFallback.HeightCm << In.SeatFallback.XRange;
			}
			return !Ar.IsError();
		}
	} // namespace

	bool SetTuning(FRammsCurbTuning& Tuning, const std::string& Name, const std::string& Value)
	{
		for (const FField& F : Fields)
		{
			if (Name == F.Name)
			{
				return F.Set(Tuning, Value);
			}
		}
		return false;
	}

	bool LoadInput(const std::string& Path, RammsCurb::FPlannerInput& Out, std::string& OutWhy)
	{
		std::ifstream In(Path, std::ios::binary);
		if (!In)
		{
			OutWhy = "cannot read " + Path;
			return false;
		}
		FArchive Ar;
		Ar.bLoading = true;
		Ar.Bytes.assign(std::istreambuf_iterator<char>(In), std::istreambuf_iterator<char>());
		Out = RammsCurb::FPlannerInput();
		if (!ReadInput(Ar, Out))
		{
			OutWhy = Path + " is not a planner input, or not a version of one this reads";
			return false;
		}
		return true;
	}

	namespace
	{
		double Rad(double Deg)
		{
			return FMath::DegreesToRadians(Deg);
		}
		/** The attitude (deg: X pitch, Y roll) of a base standing flat on a surface, heading that way. */
		FVector2D FlatOn(const FVector2D& Gradient, const FVector2D& Heading)
		{
			const double Ahead = FVector2D::DotProduct(Gradient, Heading), Right = FVector2D::DotProduct(Gradient, FVector2D(-Heading.Y, Heading.X));
			return FVector2D(FMath::RadiansToDegrees(std::atan(Ahead)), FMath::RadiansToDegrees(std::atan2(Right, std::sqrt(1.0 + Ahead * Ahead))));
		}
	} // namespace

	void StandBefore(const FCurb& Curb, RammsCurb::FPlannerInput& In)
	{
		const double	A = Rad(Curb.ApproachDeg);
		const FVector2D N(std::cos(A), std::sin(A)), E(-N.Y, N.X);
		const double	Height = (In.OriginZ - In.Terrain.Near.HeightAt(In.Origin)) / std::sqrt(1.0 + In.Terrain.Near.Gradient.SizeSquared()); // off the plane
		const FVector2D Off = In.AttitudeDeg - FlatOn(In.Terrain.Near.Gradient, In.Heading.GetSafeNormal());
		const FVector2D NearG = N * std::tan(Rad(Curb.NearDeg.X)) + E * std::tan(Rad(Curb.NearDeg.Y));
		const FVector2D FarG = N * std::tan(Rad(Curb.FarDeg.X)) + E * std::tan(Rad(Curb.FarDeg.Y));
		const FVector2D At(Curb.GapCm, 0.0);

		FRammsCurbTerrain T;
		T.bValid = true;
		T.EdgeNormal = N;
		T.EdgeDirection = E;
		T.ApproachAngleDeg = static_cast<float>(FMath::RadiansToDegrees(A));
		T.Near.Gradient = NearG;
		T.EdgePoint = FVector(At, T.Near.HeightAt(At));
		T.Far.Origin = FVector(At, T.EdgePoint.Z + Curb.StepCm);
		T.Far.Gradient = FarG;
		T.StepHeightCm = static_cast<float>(Curb.StepCm);
		const double Half = 45.0; // the stretch of edge under the robot, either side
		T.StepHeightRangeCm = FVector2D(FMath::Min(T.StepAt(-Half), T.StepAt(Half)), FMath::Max(T.StepAt(-Half), T.StepAt(Half)));
		T.FarDepthCm = static_cast<float>(Curb.FarDepthCm);
		In.Terrain = T;

		In.Origin = FVector2D::ZeroVector;
		In.Heading = FVector2D(1.0, 0.0);
		In.OriginZ = Height * std::sqrt(1.0 + NearG.SizeSquared()); // as far off it, its legs as they were
		In.AttitudeDeg = FlatOn(NearG, In.Heading) + Off;
		In.EntrySpeedCmS = 0.0;
		In.bOnTheMove = false;
	}

	RammsCurb::FPlannerInput MadeUpRobot()
	{
		constexpr double Radius = 9.0, Stand = 14.0;
		const char*		 Names[] = { "front_left", "front_right", "left_center", "right_center", "rear_left", "rear_right" };

		RammsCurb::FPlannerInput In;
		RammsCurb::FRobotModel&	 M = In.Model;
		M.CenterOfMass = FVector(0.0, 0.0, 12.0);
		M.MassKg = 100.0;
		M.BellyHalfExtent = FVector2D(36.0, 17.0);
		M.BellyUndersideCm = 2.5;
		for (int32 i = 0; i < 6; ++i)
		{
			const bool			  bCentre = i == 2 || i == 3;
			const double		  Sign = i < 2 ? 1.0 : -1.0;
			RammsCurb::FModelLeg& L = M.Legs.AddDefaulted_GetRef();
			L.Kind = bCentre ? ERammsCurbLegKind::FiveBar : ERammsCurbLegKind::FourBar;
			L.Axle = i < 2 ? ERammsCurbAxle::Front : (i < 4 ? ERammsCurbAxle::Center : ERammsCurbAxle::Rear);
			L.Y = (i % 2 == 0 ? -1.0 : 1.0) * (bCentre ? 27.0 : 25.0);
			L.RadiusCm = Radius;
			L.ContactWidthCm = 6.0;
			L.MovingMassKg = bCentre ? 7.0 : 6.0;
			RammsCurb::FPlannerLeg& P = In.Legs.AddDefaulted_GetRef();
			P.Name = Names[i];
			P.TyreWidthCm = 6.0;
			P.PreloadCm = In.Tuning.PlantPreload + (bCentre ? In.Tuning.MainWheelPreload : 0.0f);
			const double Z = Radius - P.PreloadCm - Stand;
			if (bCentre)
			{
				// Its reach a dome, 14 cm high and 15 cm low at its middle.
				L.ZeroPose = FVector2D(0.0, -3.0);
				P.Grid.Build(
					[](double X, double H) { return FMath::Abs(X) <= 26.0 && H <= 14.0 - X * X / 80.0 && H >= -15.0 + X * X / 80.0; },
					FVector2D(-30.0, 30.0), FVector2D(-20.0, 20.0));
				P.Measured = FVector2D(0.0, Z);
			}
			else
			{
				// A parallelogram whose wheel swings on a 21 cm arm, 45 cm out at mid height.
				FRamms4BarLegSpec Spec;
				Spec.CrankPivot = FVector2D(24.0 * Sign, 6.0);
				Spec.CrankArm = FVector2D(15.0 * Sign, 0.0);
				Spec.CrankAngleSign = static_cast<float>(Sign);
				Spec.CouplerLength = 6.0f;
				Spec.RockerPivot = FVector2D(24.0 * Sign, 0.0);
				Spec.RockerPin = FVector2D(15.0 * Sign, 0.0);
				Spec.RockerAngleSign = static_cast<float>(Sign);
				Spec.WheelOnRocker = FVector2D(21.0 * Sign, -2.0);
				Spec.WheelOffset = FVector2D::ZeroVector;
				Spec.CrankRange = FVector2D(-0.7, 0.7);
				Spec.RockerRange = FVector2D(-1.2, 1.2);
				L.FourBar.Build(Spec);
				L.ZeroPose = FVector2D(L.FourBar.XAt(-2.0), -2.0);
				P.Measured = FVector2D(L.FourBar.XAt(Z), Z);
			}
		}
		In.OriginZ = Stand;
		In.Heading = FVector2D(1.0, 0.0);
		In.Terrain.bValid = true;
		return In;
	}
} // namespace CurbBench
