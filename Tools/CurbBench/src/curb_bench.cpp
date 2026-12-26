// Plans and dry-runs curb crossings, one per core, with RammsCore's own planner and executor, without Unreal.
//
//     curb_bench [-j THREADS] [--cvar NAME=VALUE ...] < cases > results
//
// A case is a line of key=value, a result a line of JSON, in the order asked. README.md has the keys. Nothing but robot= plans
// the crossing recorded in that file, exactly as ramms.Curb.PlanReplay does in Unreal.

#include "Curb/RammsCurbDryRun.h"
#include "Curb/RammsCurbExecutor.h"
#include "Curb/RammsCurbPlanner.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "planner_input.h"

#include <cctype>
#include <condition_variable>
#include <iostream>
#include <map>
#include <stdexcept>
#include <thread>

namespace
{
	using namespace RammsCurb;

	/** One JSON object, written as it is filled. */
	class FJson
	{
	public:
		FJson& Add(const char* Key, const std::string& V)
		{
			Name(Key);
			Quote(V);
			return *this;
		}
		FJson& Add(const char* Key, const FString& V) { return Add(Key, V.Str()); }
		FJson& Add(const char* Key, const char* V) { return Add(Key, std::string(V)); }
		FJson& Add(const char* Key, bool V) { return Raw(Key, V ? "true" : "false"); }
		FJson& Add(const char* Key, int32 V) { return Raw(Key, std::to_string(V)); }
		FJson& Add(const char* Key, int64 V) { return Raw(Key, std::to_string(V)); }
		/** A number there is none of (never measured) is null. */
		FJson& Add(const char* Key, double V)
		{
			char Text[40];
			std::snprintf(Text, sizeof(Text), "%.7g", V);
			return Raw(Key, std::isfinite(V) && std::fabs(V) < 1e300 ? Text : "null");
		}
		FJson& Add(const char* Key, const TArray<FString>& Lines)
		{
			Name(Key);
			Text += '[';
			for (int32 i = 0; i < Lines.Num(); ++i)
			{
				Text += i ? "," : "";
				Quote(Lines[i].Str());
			}
			Text += ']';
			return *this;
		}
		FJson& Raw(const char* Key, const std::string& V)
		{
			Name(Key);
			Text += V;
			return *this;
		}
		std::string Str() const { return Text + "}"; }

	private:
		void Name(const char* Key)
		{
			Text += Text.size() > 1 ? "," : "";
			Quote(Key);
			Text += ':';
		}
		void Quote(const std::string& S)
		{
			Text += '"';
			for (const char C : S)
			{
				char Code[8];
				if (C == '"' || C == '\\')
				{
					Text += '\\';
					Text += C;
				}
				else if (static_cast<unsigned char>(C) < 0x20)
				{
					std::snprintf(Code, sizeof(Code), "\\u%04x", C);
					Text += Code;
				}
				else
				{
					Text += C;
				}
			}
			Text += '"';
		}
		std::string Text = "{";
	};

	/** A case's keys. Every one must be asked for, so that a key misspelt is an error rather than a case like the others. */
	class FCase
	{
	public:
		explicit FCase(const std::string& Line)
		{
			// Words apart by spaces, but for what is in quotes: robot="C:/Unreal Projects/a.planin".
			std::string Word;
			bool		bQuoted = false;
			for (const char C : Line + " ")
			{
				if (C == '"')
				{
					bQuoted = !bQuoted;
				}
				else if (bQuoted || !std::isspace(static_cast<unsigned char>(C)))
				{
					Word += C;
				}
				else if (!Word.empty())
				{
					const std::size_t At = Word.find('=');
					if (At == std::string::npos)
					{
						throw std::runtime_error("'" + Word + "' is not key=value");
					}
					const std::string Key = Word.substr(0, At);
					if (At + 1 == Word.size() || !Values.emplace(Key, Word.substr(At + 1)).second)
					{
						throw std::runtime_error("'" + Key + (At + 1 == Word.size() ? "=' has no value" : "' is given twice"));
					}
					Word.clear();
				}
			}
			if (bQuoted)
			{
				throw std::runtime_error("a quote is not closed");
			}
		}
		bool		Has(const char* Key) const { return Values.count(Key) != 0; }
		std::string Text(const char* Key, const std::string& Default = {})
		{
			auto It = Values.find(Key);
			if (It == Values.end())
			{
				return Default;
			}
			const std::string V = It->second;
			Values.erase(It);
			return V;
		}
		double Number(const char* Key, double Default = 0.0)
		{
			const std::string V = Text(Key);
			if (V.empty())
			{
				return Default;
			}
			char*		 End = nullptr;
			const double N = std::strtod(V.c_str(), &End);
			if (*End || !std::isfinite(N))
			{
				throw std::runtime_error(std::string(Key) + "=" + V + " is not a number");
			}
			return N;
		}
		/** The keys that begin with Prefix, without it, taken out. */
		std::map<std::string, std::string> Prefixed(const std::string& Prefix)
		{
			std::map<std::string, std::string> Out;
			for (auto It = Values.begin(); It != Values.end();)
			{
				if (It->first.compare(0, Prefix.size(), Prefix) == 0)
				{
					Out[It->first.substr(Prefix.size())] = It->second;
					It = Values.erase(It);
				}
				else
				{
					++It;
				}
			}
			return Out;
		}
		void AllTaken() const
		{
			if (!Values.empty())
			{
				throw std::runtime_error("no key '" + Values.begin()->first + "'");
			}
		}

	private:
		std::map<std::string, std::string> Values;
	};

	double Rad(double Deg)
	{
		return FMath::DegreesToRadians(Deg);
	}

	/** Stand the robot, as it stood on its own near surface, on a curb of the case's: at the world's origin, heading +X. */
	void Place(FCase& C, FPlannerInput& In)
	{
		const double	Step = C.Number("step"), A = Rad(C.Number("approach"));
		const FVector2D N(std::cos(A), std::sin(A)), E(-N.Y, N.X);
		const double	Height = In.OriginZ - In.Terrain.Near.HeightAt(In.Origin);
		const FVector2D NearG = N * std::tan(Rad(C.Number("near_rise"))) + E * std::tan(Rad(C.Number("near_side")));
		const FVector2D FarG = N * std::tan(Rad(C.Number("far_rise"))) + E * std::tan(Rad(C.Number("far_side")));
		const FVector2D At(C.Number("gap", 120.0), 0.0);

		FRammsCurbTerrain T;
		T.bValid = true;
		T.EdgeNormal = N;
		T.EdgeDirection = E;
		T.ApproachAngleDeg = static_cast<float>(FMath::RadiansToDegrees(A));
		T.Near.Gradient = NearG;
		T.EdgePoint = FVector(At, T.Near.HeightAt(At));
		T.Far.Origin = FVector(At, T.EdgePoint.Z + Step);
		T.Far.Gradient = FarG;
		T.StepHeightCm = static_cast<float>(Step);
		const double Half = 45.0; // the stretch of edge under the robot, either side
		T.StepHeightRangeCm = FVector2D(FMath::Min(T.StepAt(-Half), T.StepAt(Half)), FMath::Max(T.StepAt(-Half), T.StepAt(Half)));
		T.FarDepthCm = static_cast<float>(C.Number("far_depth", 300.0));
		In.Terrain = T;

		In.Origin = FVector2D::ZeroVector;
		In.Heading = FVector2D(1.0, 0.0);
		In.OriginZ = Height * std::sqrt(1.0 + NearG.SizeSquared()); // as far from the plane as it was, its legs as they were
		In.AttitudeDeg = FVector2D(FMath::RadiansToDegrees(std::atan(NearG.X)),
			FMath::RadiansToDegrees(std::atan2(NearG.Y, std::sqrt(1.0 + NearG.X * NearG.X))));
		In.EntrySpeedCmS = 0.0;
		In.bOnTheMove = false;
	}

	/** What the case has otherwise than the recording. */
	void Change(FCase& C, FPlannerInput& In)
	{
		if (C.Has("step"))
		{
			Place(C, In);
		}
		if (C.Has("entry"))
		{
			In.EntrySpeedCmS = C.Number("entry");
			In.bOnTheMove = In.EntrySpeedCmS > 0.0;
		}
		for (const auto& [Name, Value] : C.Prefixed("T."))
		{
			if (Value.find("inf") != std::string::npos || !CurbBench::SetTuning(In.Tuning, Name, Value))
			{
				throw std::runtime_error("no tuning T." + Name + "=" + Value);
			}
		}
	}

	/** The rider as he is: load= times what the seat is planned for, ahead= and side= of where (cm; side + to the right). False
	 *  where the case has none of them. */
	bool ChangeRider(FCase& C, FRobotModel& M)
	{
		if (!C.Has("load") && !C.Has("ahead") && !C.Has("side"))
		{
			return false;
		}
		if (!M.Seat.bHas)
		{
			throw std::runtime_error("load=, ahead= and side= need a robot with a seat");
		}
		const double Load = C.Number("load", 1.0), Ahead = C.Number("ahead"), Side = C.Number("side");
		// The model's masses and center of mass are the whole robot's, the rider at the seat's zero pose.
		const double  Was = M.Seat.PayloadMassKg, Is = Was * Load;
		const FVector At(M.Seat.ZeroPivot.X + M.Seat.PayloadOffset.X, 0.0, M.Seat.ZeroPivot.Y + M.Seat.PayloadOffset.Y);
		M.CenterOfMass = (M.CenterOfMass * M.MassKg - At * Was + (At + FVector(Ahead, Side, 0.0)) * Is) / (M.MassKg - Was + Is);
		M.MassKg += Is - Was;
		M.Seat.PayloadMassKg = Is;
		M.Seat.PayloadOffset.X += Ahead;
		return true;
	}

	FExecDryRunOptions Disturb(FCase& C)
	{
		FExecDryRunOptions O;
		O.Dt = C.Number("dt", 1.0 / 60.0);
		O.LagScale = C.Number("lag_scale", O.LagScale);
		O.DriveLag = C.Number("drive_lag", O.DriveLag);
		O.TrueOffsetCm = FVector2D(C.Number("true_near"), C.Number("true_far"));
		O.RidgeHeightCm = C.Number("ridge");
		O.RidgePastEdgeCm = C.Number("ridge_past");
		O.KickAtSeconds = C.Number("kick_at", O.KickAtSeconds);
		O.KickDeg = FVector2D(C.Number("kick_pitch"), C.Number("kick_roll"));
		O.SeatPitchOffDeg = C.Number("seat_sag");
		O.StickScale = C.Number("stick", O.StickScale);
		O.TraceEvery = static_cast<int32>(C.Number("trace"));
		return O;
	}

	std::string Run(const std::string& Line, const std::map<std::string, FPlannerInput>& Robots)
	{
		FJson Out;
		try
		{
			FCase C(Line);
			Out.Add("id", C.Text("id"));
			FPlannerInput	   In = Robots.at(C.Text("robot", "made_up"));
			const bool		   bLines = C.Number("lines") != 0.0;
			const bool		   bExec = C.Number("exec", 1.0) != 0.0;
			FExecDryRunOptions Options = Disturb(C);
			Change(C, In);
			FRobotModel True = In.Model;
			const bool	bTold = C.Number("told") != 0.0;
			if (ChangeRider(C, True))
			{
				In.Model = bTold ? True : In.Model;
				Options.TrueModel = &True;
			}
			C.AllTaken();

			const double		Began = FPlatformTime::Seconds();
			const FCurbSchedule Plan = PlanCrossing(In);
			const double		Planned = FPlatformTime::Seconds();
			Out.Add("class", PlanClassName(Plan.Class)).Add("summary", Plan.Summary).Add("floor", Plan.VFloor).Add("margin", Plan.MinMargin);
			Out.Add("corridor", Plan.NarrowestCorridorCm).Add("tilt", Plan.PlannedMaxTiltDeg).Add("stops", Plan.PlannedStops);
			Out.Add("seconds", Plan.PlannedCrossingSeconds).Add("work", Plan.PlanWork).Add("plan_ms", 1000.0 * (Planned - Began));
			if (bLines)
			{
				Out.Add("schedule", Plan.Lines);
			}
			if (Plan.IsValid())
			{
				const FDryRunResult D = DryRun(In, Plan);
				FJson				Dry;
				Dry.Add("done", D.bCompleted).Add("seconds", D.Seconds).Add("clearance", D.MinSwingClearanceCm).Add("margin", D.MinMarginCm);
				Dry.Add("attitude", D.MaxAttitudeErrorDeg).Add("stops", D.Stops);
				Dry.Add("broken", D.KeepOffViolations + D.ForbiddenSets + D.KneeViolations).Add("notes", D.Notes);
				Out.Raw("dry", Dry.Str());
			}
			if (Plan.IsValid() && bExec)
			{
				const FExecDryRunResult R = ExecDryRun(In, Plan, Options);
				FJson					Exec;
				Exec.Add("done", R.bDone).Add("seconds", R.Seconds).Add("clearance", R.MinSwingClearanceCm).Add("margin", R.MinMarginCm);
				Exec.Add("tilt", R.MaxTiltDeg).Add("stops", R.Stops).Add("min_speed", R.MinSpeedCmS).Add("holds", R.Counts.Holds);
				Exec.Add("max_hold", R.MaxHoldSeconds).Add("keep_off", R.KeepOffViolations).Add("into_terrain", R.IntoTerrain);
				Exec.Add("replans", R.Replans).Add("faulted", R.bFaulted).Add("why", R.FaultWhy).Add("notes", R.Notes);
				if (!R.bDone && R.Log.Num() > 0) // what it was last at
				{
					Exec.Add("last", R.Log.Last());
				}
				if (bLines)
				{
					Exec.Add("log", R.Log).Add("trace", R.Trace);
				}
				Out.Raw("exec", Exec.Str());
			}
			Out.Add("run_ms", 1000.0 * (FPlatformTime::Seconds() - Planned));
		}
		catch (const std::exception& Error)
		{
			Out.Add("error", Error.what());
		}
		return Out.Str();
	}

	int Usage()
	{
		std::fprintf(stderr, "curb_bench [-j THREADS] [--cvar NAME=VALUE ...] [--cvars] < cases > results\n");
		return 2;
	}
} // namespace

int main(int argc, char** argv)
{
	unsigned Threads = std::max(1u, std::thread::hardware_concurrency());
	for (int i = 1; i < argc; ++i)
	{
		const std::string Arg = argv[i];
		if (Arg == "--cvars") // what there is, and what it is
		{
			for (const IConsoleVariable* V : IConsoleManager::Get().Variables)
			{
				std::printf("%s=%g  %s\n", V->Name.c_str(), V->GetNumber(), V->Help.c_str());
			}
			return 0;
		}
		if (i + 1 >= argc || (Arg != "-j" && Arg != "--cvar"))
		{
			return Usage();
		}
		const std::string Value = argv[++i];
		if (Arg == "-j")
		{
			Threads = static_cast<unsigned>(std::max(1, std::atoi(Value.c_str())));
			continue;
		}
		const std::size_t At = Value.find('=');
		IConsoleVariable* Var = IConsoleManager::Get().FindConsoleVariable(Value.substr(0, At).c_str());
		if (!Var || At == std::string::npos || !Var->SetText(Value.c_str() + At + 1))
		{
			std::fprintf(stderr, Var ? "%s is no value for it\n" : "no console variable %s\n", Value.c_str());
			return 2;
		}
	}

	std::vector<std::string>			 Cases;
	std::map<std::string, FPlannerInput> Robots;
	Robots["made_up"] = CurbBench::MadeUpRobot();
	for (std::string Line; std::getline(std::cin, Line);)
	{
		if (Line.empty() || Line[0] == '#')
		{
			continue;
		}
		Cases.push_back(Line);
		try
		{
			const std::string Robot = FCase(Line).Text("robot", "made_up");
			std::string		  Why;
			if (!Robots.count(Robot) && !CurbBench::LoadInput(Robot, Robots[Robot], Why))
			{
				std::fprintf(stderr, "%s\n", Why.c_str());
				return 2;
			}
		}
		catch (const std::exception&) // said in its result
		{
		}
	}

	// Each result is written as soon as those before it are, so that a long run can be watched, and read as far as it got.
	std::vector<std::string> Results(Cases.size());
	std::vector<char>		 Done(Cases.size(), 0);
	std::atomic<std::size_t> Next{ 0 };
	std::mutex				 Lock;
	std::size_t				 Written = 0;
	bool					 bWrong = false;
	auto					 Work = [&]() {
		for (std::size_t i = Next++; i < Cases.size(); i = Next++)
		{
			std::string					R = Run(Cases[i], Robots);
			std::lock_guard<std::mutex> Held(Lock);
			bWrong |= R.find("\"error\":") != std::string::npos;
			Results[i] = std::move(R);
			Done[i] = 1;
			for (; Written < Cases.size() && Done[Written]; ++Written)
			{
				std::fwrite(Results[Written].data(), 1, Results[Written].size(), stdout);
				std::fputc('\n', stdout);
				Results[Written].clear();
			}
			std::fflush(stdout);
		}
	};
	std::vector<std::thread> Pool;
	for (unsigned t = 0; t < Threads && t < Cases.size(); ++t)
	{
		Pool.emplace_back(Work);
	}
	for (std::thread& T : Pool)
	{
		T.join();
	}
	return bWrong ? 3 : 0; // (3: all told, some of them errors)
}
