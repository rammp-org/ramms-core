// Plans and dry-runs curb crossings, one per core, with the planner and executor RammsCore's controller has (rammp-mobility's, the
// copy in ThirdParty), without Unreal.
//
//     curb_bench [-j THREADS] [--cvar NAME=VALUE ...] < cases > results
//     curb_bench --cvars; curb_bench --planners     what there is to set, and to plan with
//
// A case is a line of key=value, a result a line of JSON, in the order asked. README.md has the keys. Nothing but robot= plans
// the crossing recorded in that file, exactly as ramms.Curb.PlanReplay does in Unreal.

#include "planner_input.h"
#include "rammp_curb/check_plan.hpp"
#include "rammp_curb/curb_planner.hpp"
#include "rammp_curb/executor.hpp"
#include "rammp_curb/planner.hpp"
#include "rammp_curb_sim/dry_run.hpp"
#include "rammp_math/math.hpp"
#include "rammp_support/clock.hpp"
#include "rammp_support/setting.hpp"

#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace
{
	using rammp::Vec2d;
	using rammp::Vec3d;
	using namespace rammp::curb;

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
		FJson& Add(const char* Key, const char* V) { return Add(Key, std::string(V)); }
		FJson& Add(const char* Key, bool V) { return Raw(Key, V ? "true" : "false"); }
		FJson& Add(const char* Key, std::int32_t V) { return Raw(Key, std::to_string(V)); }
		FJson& Add(const char* Key, std::int64_t V) { return Raw(Key, std::to_string(V)); }
		/** A number there is none of (never measured) is null. */
		FJson& Add(const char* Key, double V)
		{
			char Text[40];
			std::snprintf(Text, sizeof(Text), "%.7g", V);
			return Raw(Key, std::isfinite(V) && std::fabs(V) < 1e300 ? Text : "null");
		}
		FJson& Add(const char* Key, const std::vector<std::string>& Lines)
		{
			Name(Key);
			Text += '[';
			for (std::size_t i = 0; i < Lines.size(); ++i)
			{
				Text += i ? "," : "";
				Quote(Lines[i]);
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

	/** The curb of the case, with the robot standing before it. */
	void Place(FCase& C, PlannerInput& In)
	{
		CurbBench::FCurb Curb;
		Curb.StepCm = C.Number("step");
		Curb.ApproachDeg = C.Number("approach");
		Curb.GapCm = C.Number("gap", Curb.GapCm);
		Curb.FarDepthCm = C.Number("far_depth", Curb.FarDepthCm);
		Curb.NearDeg = Vec2d(C.Number("near_rise"), C.Number("near_side"));
		Curb.FarDeg = Vec2d(C.Number("far_rise"), C.Number("far_side"));
		if (std::fabs(Curb.GapCm) > 2000.0 || std::fabs(Curb.StepCm) > 200.0)
		{
			throw std::runtime_error("a curb this far off, or this high, is none to plan for (gap=, step=: cm)");
		}
		CurbBench::StandBefore(Curb, In);
	}

	/** What the case has otherwise than the recording. */
	void Change(FCase& C, PlannerInput& In)
	{
		if (C.Has("step"))
		{
			Place(C, In);
		}
		if (C.Has("entry"))
		{
			In.entry_speed_cm_s = C.Number("entry");
			In.on_the_move = In.entry_speed_cm_s > 0.0;
		}
		std::set<std::string> Given;
		for (const auto& [Name, Value] : C.Prefixed("T."))
		{
			if (!Given.insert(CurbBench::TuningField(Name)).second)
			{
				throw std::runtime_error("T." + Name + " is given twice, under either of its names");
			}
			if (Value.find("inf") != std::string::npos || !CurbBench::SetTuning(In.tuning, Name, Value))
			{
				throw std::runtime_error("no tuning T." + Name + "=" + Value);
			}
		}
	}

	/** The rider as he is: load= times what the seat is planned for, ahead= and side= of where (cm; side + to the right). False
	 *  where the case has none of them. */
	bool ChangeRider(FCase& C, RobotModel& M)
	{
		if (!C.Has("load") && !C.Has("ahead") && !C.Has("side"))
		{
			return false;
		}
		if (!M.seat.has)
		{
			throw std::runtime_error("load=, ahead= and side= need a robot with a seat");
		}
		const double Load = C.Number("load", 1.0), Ahead = C.Number("ahead"), Side = C.Number("side");
		// The model's masses and center of mass are the whole robot's, the rider at the seat's zero pose.
		const double Was = M.seat.payload_mass_kg, Is = Was * Load;
		const Vec3d	 At(M.seat.zero_pivot.x() + M.seat.payload_offset.x(), 0.0, M.seat.zero_pivot.y() + M.seat.payload_offset.y());
		M.center_of_mass = (M.center_of_mass * M.mass_kg - At * Was + (At + Vec3d(Ahead, Side, 0.0)) * Is) / (M.mass_kg - Was + Is);
		M.mass_kg += Is - Was;
		M.seat.payload_mass_kg = Is;
		M.seat.payload_offset.x(M.seat.payload_offset.x() + Ahead);
		return true;
	}

	ExecDryRunOptions Disturb(FCase& C)
	{
		ExecDryRunOptions O;
		O.dt = C.Number("dt", 1.0 / 60.0);
		O.lag_scale = C.Number("lag_scale", O.lag_scale);
		O.drive_lag = C.Number("drive_lag", O.drive_lag);
		O.true_offset_cm = Vec2d(C.Number("true_near"), C.Number("true_far"));
		O.ridge_height_cm = C.Number("ridge");
		O.ridge_past_edge_cm = C.Number("ridge_past");
		O.kick_at_seconds = C.Number("kick_at", O.kick_at_seconds);
		O.kick_deg = Vec2d(C.Number("kick_pitch"), C.Number("kick_roll"));
		O.seat_pitch_off_deg = C.Number("seat_sag");
		O.stick_scale = C.Number("stick", O.stick_scale);
		O.trace_every = static_cast<std::int32_t>(C.Number("trace"));
		return O;
	}

	/** The planner a case names, which its result then does too; the one a crossing is planned with where it names none. */
	const CurbPlanner& PlannerOf(FCase& C, FJson& Out)
	{
		if (!C.Has("planner"))
		{
			return per_wheel_planner();
		}
		const std::string  Name = C.Text("planner");
		const CurbPlanner* Found = CurbPlanner::find(Name);
		if (!Found)
		{
			std::string There;
			for (const CurbPlanner* P = CurbPlanner::first(); P; P = P->next())
			{
				There += (There.empty() ? "" : ", ") + std::string(P->name());
			}
			throw std::runtime_error("no planner " + Name + "; there are " + There);
		}
		Out.Add("planner", std::string(Found->name()));
		return *Found;
	}

	std::string Run(const std::string& Line, const std::map<std::string, PlannerInput>& Robots)
	{
		FJson Out;
		try
		{
			FCase C(Line);
			Out.Add("id", C.Text("id"));
			PlannerInput	  In = Robots.at(C.Text("robot", "made_up"));
			const CurbPlanner& Planner = PlannerOf(C, Out);
			const bool		  bLines = C.Number("lines") != 0.0;
			const bool		  bExec = C.Number("exec", 1.0) != 0.0;
			const bool		   bCheck = C.Number("check") != 0.0;
			ExecDryRunOptions Options = Disturb(C);
			Options.planner = &Planner;
			Change(C, In);
			RobotModel True = In.model;
			const bool bTold = C.Number("told") != 0.0;
			if (ChangeRider(C, True))
			{
				In.model = bTold ? True : In.model;
				Options.true_model = &True;
			}
			C.AllTaken();

			const double	   Began = rammp::clock_seconds();
			const CurbSchedule Plan = Planner.plan(In);
			const double	   Planned = rammp::clock_seconds();
			Out.Add("class", plan_class_name(Plan.plan_class)).Add("summary", Plan.summary).Add("floor", Plan.v_floor).Add("margin", Plan.min_margin);
			Out.Add("corridor", Plan.narrowest_corridor_cm).Add("tilt", Plan.planned_max_tilt_deg).Add("stops", Plan.planned_stops);
			Out.Add("seconds", Plan.planned_crossing_seconds).Add("work", Plan.plan_work).Add("plan_ms", 1000.0 * (Planned - Began));
			if (bLines)
			{
				Out.Add("schedule", Plan.lines);
			}
			if (Plan.is_valid() && bCheck)
			{
				const PlanCheck Found = check_plan(In, Plan);
				Out.Add("check", (Found.is_ok() ? rehearse_plan(In, Plan) : Found).wrong);
			}
			if (Plan.is_valid())
			{
				const DryRunResult D = dry_run(In, Plan);
				FJson			   Dry;
				Dry.Add("done", D.completed).Add("seconds", D.seconds).Add("clearance", D.min_swing_clearance_cm).Add("margin", D.min_margin_cm);
				Dry.Add("attitude", D.max_attitude_error_deg).Add("stops", D.stops);
				Dry.Add("broken", D.keep_off_violations + D.forbidden_sets + D.knee_violations).Add("notes", D.notes);
				Out.Raw("dry", Dry.Str());
			}
			if (Plan.is_valid() && bExec)
			{
				const ExecDryRunResult R = exec_dry_run(In, Plan, Options);
				FJson				   Exec;
				Exec.Add("done", R.done).Add("seconds", R.seconds).Add("clearance", R.min_swing_clearance_cm).Add("margin", R.min_margin_cm);
				Exec.Add("tilt", R.max_tilt_deg).Add("stops", R.stops).Add("min_speed", R.min_speed_cm_s).Add("holds", R.counts.holds);
				Exec.Add("max_hold", R.max_hold_seconds).Add("keep_off", R.keep_off_violations).Add("into_terrain", R.into_terrain);
				Exec.Add("replans", R.replans).Add("faulted", R.faulted).Add("why", R.fault_why).Add("notes", R.notes);
				if (!R.replan_refused.empty())
				{
					Exec.Add("replan_refused", R.replan_refused);
				}
				if (!R.done && !R.log.empty()) // what it was last at
				{
					Exec.Add("last", R.log.back());
				}
				if (bLines)
				{
					Exec.Add("log", R.log).Add("trace", R.trace);
				}
				Out.Raw("exec", Exec.Str());
			}
			Out.Add("run_ms", 1000.0 * (rammp::clock_seconds() - Planned));
		}
		catch (const std::exception& Error)
		{
			Out.Add("error", Error.what());
		}
		return Out.Str();
	}

	/** The library's setting of a console variable's name: Ramms.Curb.X is Curb.X there, and here either will do. */
	rammp::AnySetting* FindSetting(const std::string& Name)
	{
		constexpr std::string_view Ramms = "ramms.";
		bool					   bRamms = Name.size() > Ramms.size();
		for (std::size_t i = 0; bRamms && i < Ramms.size(); ++i)
		{
			bRamms = std::tolower(static_cast<unsigned char>(Name[i])) == Ramms[i];
		}
		return rammp::AnySetting::find(std::string_view(Name).substr(bRamms ? Ramms.size() : 0));
	}

	int Usage()
	{
		std::fprintf(stderr, "curb_bench [-j THREADS] [--cvar NAME=VALUE ...] [--cvars] [--planners] < cases > results\n");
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
			for (const rammp::AnySetting* S = rammp::AnySetting::first(); S; S = S->next())
			{
				std::printf("Ramms.%.*s=%g  %.*s\n", static_cast<int>(S->name().size()), S->name().data(), S->number(), static_cast<int>(S->help().size()), S->help().data());
			}
			return 0;
		}
		if (Arg == "--planners") // what there is to name in a case
		{
			for (const CurbPlanner* P = CurbPlanner::first(); P; P = P->next())
			{
				std::printf("%.*s  %.*s\n", static_cast<int>(P->name().size()), P->name().data(), static_cast<int>(P->help().size()), P->help().data());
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
		const std::size_t  At = Value.find('=');
		rammp::AnySetting* Setting = FindSetting(Value.substr(0, At));
		char*			   End = nullptr;
		const double	   Number = At == std::string::npos ? 0.0 : std::strtod(Value.c_str() + At + 1, &End);
		if (!Setting || !End || End == Value.c_str() + At + 1 || *End || !std::isfinite(Number))
		{
			std::fprintf(stderr, Setting ? "%s is no value for it\n" : "no console variable %s\n", Value.c_str());
			return 2;
		}
		Setting->set_number(Number);
	}

	std::vector<std::string>			Cases;
	std::map<std::string, PlannerInput> Robots;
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
