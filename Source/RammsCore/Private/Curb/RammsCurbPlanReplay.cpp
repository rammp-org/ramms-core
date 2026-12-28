// Copyright Epic Games, Inc. All Rights Reserved.

// The per-wheel planner's input to a file and back, and two development
// tools on it: a console variable that has the curb controller write each
// per-wheel plan's input to a file, and a console command that plans such
// files off the game -- so a plan made in the game can be made again,
// exactly, as often as wanted (the planner is pure: the same input gives the
// same plan). The tools are not in shipping builds.

#include "Curb/RammsCurbPlanReplay.h"

#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/MemoryReader.h"
#include "Serialization/MemoryWriter.h"
#include "Serialization/ObjectAndNameAsStringProxyArchive.h"
#include "UObject/UnrealType.h"

#if !UE_BUILD_SHIPPING
	#include "Dom/JsonObject.h"
	#include "Serialization/JsonSerializer.h"
	#include "Serialization/JsonWriter.h"
#endif

namespace RammsCurb
{
	namespace
	{
		constexpr uint32 PlanInputMagic = 0x49504352; // "RCPI"
		/** 2: the robot moving as it asked (PlannerInput::on_the_move); a version-1
		 *  file reads with it false. */
		constexpr int32 PlanInputVersion = 9; // 3: the model's seat; 4: its aft speed-up, fore slow-down and shift easing; 5: the finish stance; 6: the seat reach share; 7: the margin dynamics; 8: the command delay; 9: the seat's fallback height

		/** A reflected struct by property name (tagged), so that a file written
		 *  before a field was added still reads, the field at its default. */
		template <typename TStruct>
		void SerializeTagged(FArchive& Ar, TStruct& Value)
		{
			FObjectAndNameAsStringProxyArchive Proxy(Ar, false);
			TStruct::StaticStruct()->SerializeItem(Proxy, &Value, nullptr);
		}

		/** The library's own types, written as what they were before they were the
		 *  library's: a file keeps its format. */
		template <typename TUnreal, typename TLib>
		void SerializeAs(FArchive& Ar, TLib& Value)
		{
			TUnreal Unreal = FromLib(Value);
			Ar << Unreal;
			Value = ToLib(Unreal);
		}
		void Field(FArchive& Ar, rammp::Vec2d& V)
		{
			SerializeAs<FVector2D>(Ar, V);
		}
		void Field(FArchive& Ar, rammp::Vec3d& V)
		{
			SerializeAs<FVector>(Ar, V);
		}
		template <typename T>
		requires std::is_arithmetic_v<T>
		void Field(FArchive& Ar, T& V)
		{
			Ar << V;
		}
		/** How many follow, of so many bits each. More than there is left of a file that is being read: it is damaged, and there are none. */
		int32 Count(FArchive& Ar, std::size_t Now, int64 Bits)
		{
			int32 Num = static_cast<int32>(Now);
			Ar << Num;
			if (Ar.IsLoading() && (Ar.IsError() || Num < 0 || Bits * Num > 8 * (Ar.TotalSize() - Ar.Tell())))
			{
				Ar.SetError();
				return 0;
			}
			return Num;
		}
		/** (As a TArray and a TBitArray are written.) */
		template <typename T>
		requires std::is_arithmetic_v<T>
		void Field(FArchive& Ar, std::vector<T>& Values)
		{
			Values.resize(Count(Ar, Values.size(), 8 * sizeof(T)));
			if (!Values.empty())
			{
				Ar.Serialize(Values.data(), Values.size() * sizeof(T));
			}
		}
		void Field(FArchive& Ar, std::vector<bool>& Values)
		{
			Values.resize(Count(Ar, Values.size(), 1));
			std::vector<uint32> Words((Values.size() + 31) / 32);
			for (std::size_t i = 0; i < Values.size(); ++i)
			{
				Words[i / 32] |= static_cast<uint32>(Values[i]) << (i % 32);
			}
			if (!Words.empty())
			{
				Ar.Serialize(Words.data(), Words.size() * sizeof(uint32));
			}
			for (std::size_t i = 0; i < Values.size(); ++i)
			{
				Values[i] = ((Words[i / 32] >> (i % 32)) & 1) != 0;
			}
		}
		/** A name, unless it is said to be longer than what is left. */
		void Field(FArchive& Ar, std::string& Value)
		{
			if (Ar.IsLoading())
			{
				const int64 At = Ar.Tell();
				int32		Num = 0;
				Ar << Num;
				if (Ar.IsError() || FMath::Abs(static_cast<int64>(Num)) * (Num < 0 ? 2 : 1) > Ar.TotalSize() - Ar.Tell())
				{
					Ar.SetError();
					return;
				}
				Ar.Seek(At);
			}
			FString Text = FromLib(Value);
			Ar << Text;
			Value = ToLib(Text);
		}
		void Field(FArchive& Ar, rammp::curb::FourBarTable& Table)
		{
			Table.fields([&Ar](auto& Value) { Field(Ar, Value); });
		}
		void Field(FArchive& Ar, rammp::curb::FiveBarGrid& Grid)
		{
			Grid.fields([&Ar](auto& Value) { Field(Ar, Value); });
		}
		/** One after another. */
		template <typename... TValues>
		void Fields(FArchive& Ar, TValues&... Values)
		{
			(Field(Ar, Values), ...);
		}

		bool SerializeInput(FArchive& Ar, rammp::curb::PlannerInput& In)
		{
			uint32 Magic = PlanInputMagic;
			int32  Version = PlanInputVersion;
			Ar << Magic << Version;
			if (Magic != PlanInputMagic || Version < 1 || Version > PlanInputVersion)
			{
				return false;
			}
			int32 NumModelLegs = In.model.legs.size();
			Ar << NumModelLegs;
			if (Ar.IsLoading())
			{
				if (NumModelLegs < 0 || NumModelLegs > 64)
				{
					return false;
				}
				In.model.legs.resize(NumModelLegs);
			}
			for (rammp::curb::ModelLeg& L : In.model.legs)
			{
				uint8 Kind = static_cast<uint8>(L.kind);
				uint8 Axle = static_cast<uint8>(L.axle);
				Fields(Ar, Kind, Axle, L.y, L.radius_cm, L.contact_width_cm, L.moving_mass_kg, L.zero_pose, L.roll_direction, L.four_bar);
				L.kind = static_cast<rammp::curb::LegKind>(Kind);
				L.axle = static_cast<rammp::curb::Axle>(Axle);
			}
			Fields(Ar, In.model.center_of_mass, In.model.mass_kg, In.model.belly_half_extent, In.model.belly_underside_cm);
			if (Version >= 3)
			{
				rammp::curb::ModelSeat& S = In.model.seat;
				Fields(Ar, S.has, S.zero_pivot, S.mechanism_mass_kg, S.payload_mass_kg, S.payload_offset, S.height_cm, S.x_range, S.max_pitch_rad, S.tilts,
					S.shift_speed_cm_s);
			}
			if (Version >= 4)
			{
				rammp::curb::ModelSeat& S = In.model.seat;
				Ar << S.aft_speed_up_cm_s << S.fore_slow_down_cm_s << S.shift_accel_cm_s2;
			}
			int32 NumLegs = In.legs.size();
			Ar << NumLegs;
			if (Ar.IsLoading())
			{
				if (NumLegs < 0 || NumLegs > 64)
				{
					return false;
				}
				In.legs.resize(NumLegs);
			}
			for (rammp::curb::PlannerLeg& L : In.legs)
			{
				Fields(Ar, L.name, L.tyre_width_cm, L.preload_cm, L.measured, L.off_ground, L.max_crank_rate_rad_s, L.grid);
			}
			if (Ar.IsError()) // (the tagged structs' own reading takes what it finds)
			{
				return false;
			}
			FRammsCurbTerrain Terrain = FromLib(In.terrain);
			FRammsCurbTuning  Tuning = FromLib(In.tuning);
			SerializeTagged(Ar, Terrain);
			SerializeTagged(Ar, Tuning);
			In.terrain = ToLib(Terrain);
			In.tuning = ToLib(Tuning);
			Fields(Ar, In.origin, In.origin_z, In.heading, In.attitude_deg, In.entry_speed_cm_s, In.try_no_walk, In.try_knots, In.try_search);
			if (Version >= 2)
			{
				Ar << In.on_the_move;
			}
			if (Version >= 5)
			{
				rammp::curb::FinishStance& F = In.finish;
				Fields(Ar, F.valid, F.lift, F.lift_z, F.has_centre_x, F.centre_x, F.has_seat_x, F.seat_x);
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
				Fields(Ar, In.seat_fallback.set, In.seat_fallback.height_cm, In.seat_fallback.x_range);
			}
			return !Ar.IsError();
		}

		/** Every number of a reflected struct's, and of those in it, is one. */
		bool AllNumbers(const UStruct* Struct, const void* Of)
		{
			for (TFieldIterator<FProperty> It(Struct); It; ++It)
			{
				const void* const Value = It->ContainerPtrToValuePtr<void>(Of);
				if (const FNumericProperty* Number = CastField<FNumericProperty>(*It); Number && Number->IsFloatingPoint() && !rammp::is_finite(Number->GetFloatingPointPropertyValue(Value)))
				{
					return false;
				}
				if (const FStructProperty* Inner = CastField<FStructProperty>(*It); Inner && !AllNumbers(Inner->Struct, Value))
				{
					return false;
				}
			}
			return true;
		}
	} // namespace

	bool SavePlannerInput(const rammp::curb::PlannerInput& In, const FString& Path, FString& OutWhy)
	{
		TArray<uint8>  Bytes;
		FMemoryWriter  Writer(Bytes);
		rammp::curb::PlannerInput& Copy = const_cast<rammp::curb::PlannerInput&>(In); // saving reads it only
		if (!SerializeInput(Writer, Copy))
		{
			OutWhy = TEXT("the planner input could not be written");
			return false;
		}
		if (!FFileHelper::SaveArrayToFile(Bytes, *Path))
		{
			OutWhy = FString::Printf(TEXT("cannot write %s"), *Path);
			return false;
		}
		return true;
	}

	bool LoadPlannerInput(const FString& Path, rammp::curb::PlannerInput& Out, FString& OutWhy)
	{
		TArray<uint8> Bytes;
		if (!FFileHelper::LoadFileToArray(Bytes, *Path))
		{
			OutWhy = FString::Printf(TEXT("cannot read %s"), *Path);
			return false;
		}
		FMemoryReader Reader(Bytes);
		Out = rammp::curb::PlannerInput();
		if (!SerializeInput(Reader, Out))
		{
			OutWhy = FString::Printf(TEXT("%s is not a planner input (or not this version of one)"), *Path);
			return false;
		}
		if (const FRammsCurbTuning Tuning = FromLib(Out.tuning); !AllNumbers(FRammsCurbTuning::StaticStruct(), &Tuning))
		{
			OutWhy = FString::Printf(TEXT("%s is damaged: its tuning has a number that is none"), *Path);
			return false;
		}
		if (const std::string Problem = rammp::curb::problem(Out); !Problem.empty())
		{
			OutWhy = FString::Printf(TEXT("%s is damaged: %s"), *Path, *FromLib(Problem));
			return false;
		}
		return true;
	}

#if !UE_BUILD_SHIPPING
	namespace
	{
		TAutoConsoleVariable<FString> CVarCurbPlanDumpPath(TEXT("Ramms.Curb.PlanDumpPath"), TEXT(""),
			TEXT("Development: the curb controller writes the next per-wheel plan's input to this file (ramms.Curb.PlanReplay plans it again "
				 "off the game), then clears it."),
			ECVF_Default);

		TAutoConsoleVariable<float> CVarCurbReplayExecDt(TEXT("Ramms.Curb.ReplayExecDt"), 0.0f,
			TEXT("Development: with a tick (s) over 0, ramms.Curb.PlanReplay also runs the executor closed round its kinematic robot "
				 "(exec_dry_run) on each plan at that tick, and writes what it did (the least commanded speed, holds, the log and a trace)."),
			ECVF_Default);

		TAutoConsoleVariable<int32> CVarCurbReplayExecTrace(TEXT("Ramms.Curb.ReplayExecTrace"), 1,
			TEXT("Development: the executor replay's trace takes a line every this many ticks (0: none)."), ECVF_Default);

		TAutoConsoleVariable<float> CVarCurbReplayShiftCm(TEXT("Ramms.Curb.ReplayShiftCm"), 0.0f,
			TEXT("Development: ramms.Curb.PlanReplay plans each input with the robot this far (cm) further back along its heading -- the "
				 "same pose, its chassis origin on the near surface there -- to see how a plan depends on where it starts."),
			ECVF_Default);

		TAutoConsoleVariable<float> CVarCurbReplayCrankRate(TEXT("Ramms.Curb.ReplayCrankRateRadS"), -1.0f,
			TEXT("Development: ramms.Curb.PlanReplay plans each input with every leg's MaxCrankRateRadS set to this (rad/s; 0 no limit) "
				 "instead of the one recorded; negative, the default, keeps the recorded one. A leg field, which the replay's "
				 "Field=Value overrides of FRammsCurbTuning cannot reach."),
			ECVF_Default);

		TAutoConsoleVariable<FString> CVarCurbReplaySeat(TEXT("Ramms.Curb.ReplaySeat"), TEXT(""),
			TEXT("Development: ramms.Curb.PlanReplay plans each input with the seat's ForeSlowDownCmS and ShiftAccelCmS2 set to these "
				 "(\"25,60\"; empty, the default, keeps the recorded ones -- a version-3 input recorded neither). Seat fields, which "
				 "the replay's Field=Value overrides of FRammsCurbTuning cannot reach."),
			ECVF_Default);

		TAutoConsoleVariable<FString> CVarCurbReplayPlanner(TEXT("Ramms.Curb.ReplayPlanner"), TEXT(""),
			TEXT("Development: ramms.Curb.PlanReplay plans each input with this planner (the names a controller's Planner takes); empty, "
				 "the default, with the per-wheel one."),
			ECVF_Default);

		/**
		 * ramms.Curb.PlanReplay <file or folder> <out.json> [Field=Value ...]:
		 * plan each planner input (a file, or every *.planin in a folder, in name
		 * order) and write, per input, its plan's class, summary, figures and
		 * lines (with Ramms.Curb.PlanDebug 1, the per-sample ones too). Each
		 * Field=Value sets that FRammsCurbTuning field (by its name, the value as
		 * the property's text) on every input before it is planned: the same
		 * robot states planned with another tuning.
		 */
		void RunPlanReplay(const TArray<FString>& Args, FOutputDevice& Ar)
		{
			if (Args.Num() < 2)
			{
				Ar.Log(TEXT("usage: ramms.Curb.PlanReplay <file or folder> <out.json> [TuningField=Value ...]"));
				return;
			}
			TArray<TPair<FProperty*, FString>> Overrides;
			for (int32 a = 2; a < Args.Num(); ++a)
			{
				FString	   Field, Value;
				FProperty* Property = Args[a].Split(TEXT("="), &Field, &Value) ? FRammsCurbTuning::StaticStruct()->FindPropertyByName(FName(*Field)) : nullptr;
				if (!Property)
				{
					Ar.Logf(TEXT("ramms.Curb.PlanReplay: '%s' is not FRammsCurbTuning Field=Value"), *Args[a]);
					return;
				}
				Overrides.Emplace(Property, Value);
			}
			const FString					Asked = CVarCurbReplayPlanner.GetValueOnGameThread();
			const rammp::curb::CurbPlanner* Planner = Asked.IsEmpty() ? &rammp::curb::per_wheel_planner() : rammp::curb::CurbPlanner::find(ToLib(Asked));
			if (!Planner)
			{
				Ar.Logf(TEXT("ramms.Curb.PlanReplay: there is no planner '%s'"), *Asked);
				return;
			}
			TArray<FString> Files;
			if (IFileManager::Get().DirectoryExists(*Args[0]))
			{
				IFileManager::Get().FindFiles(Files, *FPaths::Combine(Args[0], TEXT("*.planin")), true, false);
				Files.Sort();
				for (FString& F : Files)
				{
					F = FPaths::Combine(Args[0], F);
				}
			}
			else
			{
				Files.Add(Args[0]);
			}
			TArray<TSharedPtr<FJsonValue>> Rows;
			for (const FString& File : Files)
			{
				TSharedRef<FJsonObject> Row = MakeShared<FJsonObject>();
				Row->SetStringField(TEXT("file"), FPaths::GetCleanFilename(File));
				rammp::curb::PlannerInput In;
				FString		  Why;
				if (!LoadPlannerInput(File, In, Why))
				{
					Row->SetStringField(TEXT("error"), Why);
					Rows.Add(MakeShared<FJsonValueObject>(Row));
					continue;
				}
				FRammsCurbTuning Tuning = FromLib(In.tuning);
				for (const TPair<FProperty*, FString>& O : Overrides)
				{
					if (!O.Key->ImportText_InContainer(*O.Value, &Tuning, nullptr, PPF_None))
					{
						Row->SetStringField(TEXT("error"), FString::Printf(TEXT("cannot set %s to '%s'"), *O.Key->GetName(), *O.Value));
					}
				}
				In.tuning = ToLib(Tuning);
				const double CrankRate = CVarCurbReplayCrankRate.GetValueOnGameThread();
				if (CrankRate >= 0.0)
				{
					for (rammp::curb::PlannerLeg& L : In.legs)
					{
						L.max_crank_rate_rad_s = CrankRate;
					}
					Row->SetNumberField(TEXT("crank_rate"), CrankRate);
				}
				const FString SeatArgs = CVarCurbReplaySeat.GetValueOnGameThread();
				if (!SeatArgs.IsEmpty())
				{
					FString Fore, Accel;
					if (SeatArgs.Split(TEXT(","), &Fore, &Accel))
					{
						In.model.seat.fore_slow_down_cm_s = FCString::Atod(*Fore);
						In.model.seat.shift_accel_cm_s2 = FCString::Atod(*Accel);
						Row->SetStringField(TEXT("seat"), SeatArgs);
					}
				}
				const double Shift = CVarCurbReplayShiftCm.GetValueOnGameThread();
				if (Shift != 0.0)
				{
					// Further back along the heading by Shift, at the near surface's
					// height there; the pose, the attitude and the terrain as recorded.
					const rammp::Vec2d Was = In.origin;
					In.origin -= rammp::unit(In.heading) * Shift;
					In.origin_z += In.terrain.near_side.height_at(In.origin) - In.terrain.near_side.height_at(Was);
					Row->SetNumberField(TEXT("shift_cm"), Shift);
				}
				const double					Started = FPlatformTime::Seconds();
				const rammp::curb::CurbSchedule S = Planner->plan(In);
				Row->SetNumberField(TEXT("wall_ms"), 1000.0 * (FPlatformTime::Seconds() - Started));
				{
					// What the input held (the start the plan was made from), to tell two
					// starts apart.
					TSharedRef<FJsonObject> Start = MakeShared<FJsonObject>();
					Start->SetNumberField(TEXT("to_edge_cm"),
						-In.terrain.distance_past_edge(In.origin) / FMath::Max(1e-3, rammp::dot(rammp::unit(In.heading), In.terrain.edge_normal)));
					Start->SetNumberField(TEXT("origin_z"), In.origin_z);
					Start->SetNumberField(TEXT("pitch"), In.attitude_deg.x());
					Start->SetNumberField(TEXT("roll"), In.attitude_deg.y());
					Start->SetNumberField(TEXT("entry_speed"), In.entry_speed_cm_s);
					Start->SetNumberField(TEXT("seat_reach_share"), In.seat_reach_share);
					Start->SetNumberField(TEXT("margin_acceleration"), In.margin_acceleration);
					Start->SetNumberField(TEXT("margin_deceleration"), In.margin_deceleration);
					Start->SetNumberField(TEXT("heading_deg"), FMath::RadiansToDegrees(FMath::Atan2(In.heading.y(), In.heading.x())));
					Start->SetNumberField(TEXT("step_cm"), In.terrain.step_height_cm);
					Start->SetNumberField(TEXT("approach_deg"), In.terrain.approach_angle_deg);
					TArray<TSharedPtr<FJsonValue>> Legs;
					for (const rammp::curb::PlannerLeg& L : In.legs)
					{
						Legs.Add(MakeShared<FJsonValueString>(FString::Printf(TEXT("%s %.2f %.2f%s"), *FromLib(L.name), L.measured.x(), L.measured.y(),
							L.off_ground ? TEXT(" off") : TEXT(""))));
					}
					Start->SetArrayField(TEXT("legs"), Legs);
					Row->SetObjectField(TEXT("start"), Start);
				}
				Row->SetStringField(TEXT("planner"), FromLib(std::string(Planner->name())));
				Row->SetStringField(TEXT("class"), FromLib(rammp::curb::plan_class_name(S.plan_class)));
				Row->SetStringField(TEXT("summary"), FromLib(S.summary));
				Row->SetNumberField(TEXT("floor"), S.v_floor);
				Row->SetNumberField(TEXT("tilt"), S.planned_max_tilt_deg);
				Row->SetNumberField(TEXT("pitch"), S.planned_tilt_deg.x());
				Row->SetNumberField(TEXT("roll"), S.planned_tilt_deg.y());
				Row->SetNumberField(TEXT("stops"), S.planned_stops);
				Row->SetNumberField(TEXT("margin"), S.min_margin);
				Row->SetNumberField(TEXT("corridor"), S.narrowest_corridor_cm);
				Row->SetNumberField(TEXT("seconds"), S.planned_crossing_seconds);
				Row->SetNumberField(TEXT("plan_ms"), S.plan_ms);
				Row->SetNumberField(TEXT("approach_margin"), S.approach_margin_cm);
				Row->SetBoolField(TEXT("level_in_at_rest"), S.level_in_at_rest);
				TArray<TSharedPtr<FJsonValue>> Lines;
				for (const std::string& L : S.lines)
				{
					Lines.Add(MakeShared<FJsonValueString>(FromLib(L)));
				}
				Row->SetArrayField(TEXT("schedule"), Lines);
				const double ExecDt = CVarCurbReplayExecDt.GetValueOnGameThread();
				if (ExecDt > 0.0 && S.is_valid())
				{
					// The executor on this plan, closed round its kinematic robot at the
					// tick asked (the controller ticks once per frame).
					rammp::curb::ExecDryRunOptions Options;
					Options.dt = ExecDt;
					Options.planner = Planner;
					Options.trace_every = FMath::Max(0, CVarCurbReplayExecTrace.GetValueOnGameThread());
					const rammp::curb::ExecDryRunResult R = rammp::curb::exec_dry_run(In, S, Options);
					TSharedRef<FJsonObject> Exec = MakeShared<FJsonObject>();
					Exec->SetBoolField(TEXT("done"), R.done);
					Exec->SetNumberField(TEXT("seconds"), R.seconds);
					Exec->SetNumberField(TEXT("min_speed"), R.min_speed_cm_s);
					Exec->SetNumberField(TEXT("stops"), R.stops);
					Exec->SetNumberField(TEXT("holds"), R.counts.holds);
					Exec->SetNumberField(TEXT("deadline_legs"), R.counts.deadline_legs);
					Exec->SetNumberField(TEXT("braking_ticks"), R.counts.braking_ticks);
					Exec->SetNumberField(TEXT("max_tilt"), R.max_tilt_deg);
					Exec->SetNumberField(TEXT("deadline_under_plan"), R.max_deadline_under_plan_cm_s);
					Exec->SetNumberField(TEXT("final_pitch"), R.final_attitude_deg.x());
					Exec->SetNumberField(TEXT("final_roll"), R.final_attitude_deg.y());
					Exec->SetNumberField(TEXT("min_margin"), R.min_margin_cm);
					Exec->SetBoolField(TEXT("faulted"), R.faulted);
					Exec->SetStringField(TEXT("fault"), FromLib(R.fault_why));
					auto Strings = [](const std::vector<std::string>& In) {
						TArray<TSharedPtr<FJsonValue>> Out;
						for (const std::string& L : In)
						{
							Out.Add(MakeShared<FJsonValueString>(FromLib(L)));
						}
						return Out;
					};
					Exec->SetArrayField(TEXT("notes"), Strings(R.notes));
					Exec->SetArrayField(TEXT("log"), Strings(R.log));
					Exec->SetArrayField(TEXT("trace"), Strings(R.trace));
					Row->SetObjectField(TEXT("exec"), Exec);
				}
				Rows.Add(MakeShared<FJsonValueObject>(Row));
				Ar.Logf(TEXT("ramms.Curb.PlanReplay: %s: %s (%.1f ms)"), *FPaths::GetCleanFilename(File), *FromLib(S.summary), S.plan_ms);
			}
			FString					  Text;
			TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&Text);
			FJsonSerializer::Serialize(Rows, Writer);
			if (!FFileHelper::SaveStringToFile(Text, *Args[1]))
			{
				Ar.Logf(TEXT("ramms.Curb.PlanReplay: cannot write %s"), *Args[1]);
				return;
			}
			Ar.Logf(TEXT("ramms.Curb.PlanReplay: %d plans to %s"), Rows.Num(), *Args[1]);
		}

		FAutoConsoleCommandWithArgsAndOutputDevice CmdCurbPlanReplay(TEXT("ramms.Curb.PlanReplay"),
			TEXT("Development: ramms.Curb.PlanReplay <planner input file, or a folder of *.planin> <out.json> -- plans each input "
				 "(Ramms.Curb.PlanDumpPath writes them) and writes the plans."),
			FConsoleCommandWithArgsAndOutputDeviceDelegate::CreateStatic(&RunPlanReplay));
	} // namespace

	void DumpPlannerInputIfAsked(const rammp::curb::PlannerInput& In, FString& OutNote)
	{
		const FString Path = CVarCurbPlanDumpPath.GetValueOnGameThread();
		if (Path.IsEmpty())
		{
			return;
		}
		FString Why;
		OutNote = SavePlannerInput(In, Path, Why) ? FString::Printf(TEXT("planner input written to %s"), *Path) : Why;
		CVarCurbPlanDumpPath->Set(TEXT(""), ECVF_SetByConsole);
	}
#else
	void DumpPlannerInputIfAsked(const rammp::curb::PlannerInput& In, FString& OutNote)
	{
	}
#endif
} // namespace RammsCurb
