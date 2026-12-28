// Copyright Epic Games, Inc. All Rights Reserved.

// What the curb planner's and executor's library has of the program it runs in: its settings as console variables, and its work on
// Unreal's threads.

#include "Curb/RammsCurbLibrary.h"

#include "Async/ParallelFor.h"
#include "HAL/IConsoleManager.h"
#include "Tasks/Task.h"

#include <atomic>
#include <memory>
#include <string>

THIRD_PARTY_INCLUDES_START
#include "rammp_support/setting.hpp"
#include "rammp_support/workers.hpp"
THIRD_PARTY_INCLUDES_END

namespace RammsCurb
{
	namespace
	{
		class FEngineWorkers : public rammp::Workers
		{
			class FJob : public Job
			{
			public:
				FJob(std::shared_ptr<std::atomic<bool>> InBegun, UE::Tasks::TTask<bool> InTask)
					: Begun(MoveTemp(InBegun)), Task(MoveTemp(InTask)) {}
				bool is_done() override { return Task.IsCompleted(); }
				void wait() override { Task.Wait(); }
				/** Not begun yet, it is not any more; waited for either way: the task is this module's code. */
				void drop() override
				{
					Begun->exchange(true);
					Task.Wait();
				}

			private:
				std::shared_ptr<std::atomic<bool>> Begun;
				UE::Tasks::TTask<bool>			   Task;
			};

		public:
			void for_each(int Count, const std::function<void(int)>& Body) override
			{
				ParallelFor(Count, [&Body](int32 i) { Body(i); });
			}
			std::shared_ptr<Job> start(std::function<void()> Work) override
			{
				// (A plan: it takes longer than a tick, and the frame does not wait for it.)
				auto Begun = std::make_shared<std::atomic<bool>>(false);
				auto Task = UE::Tasks::Launch(
					UE_SOURCE_LOCATION,
					[Begun, Work = MoveTemp(Work)]() {
						if (!Begun->exchange(true))
						{
							Work();
						}
						return true;
					},
					UE::Tasks::ETaskPriority::BackgroundHigh);
				return std::make_shared<FJob>(MoveTemp(Begun), MoveTemp(Task));
			}
		};

		/** The console variables of the library's settings, to take back. */
		TArray<IConsoleVariable*>& Variables()
		{
			static TArray<IConsoleVariable*> Registered;
			return Registered;
		}

		/** A setting's help as the console has it: the settings it names (Curb.PreferFloor) by their names there. */
		FString HelpOf(const rammp::AnySetting& Setting)
		{
			const auto		  IsLetter = [](char C) { return (C >= 'a' && C <= 'z') || (C >= 'A' && C <= 'Z'); };
			const std::string Group = "Curb.";
			std::string		  Out(Setting.help());
			for (std::size_t At = 0; (At = Out.find(Group, At)) != std::string::npos; At += Group.size())
			{
				const std::size_t Next = At + Group.size();
				if (Next < Out.size() && IsLetter(Out[Next]) && (At == 0 || (Out[At - 1] != '.' && !IsLetter(Out[At - 1]))))
				{
					Out.insert(At, "Ramms.");
					At += 6;
				}
			}
			return FromLib(Out);
		}

		void Forward(IConsoleVariable& Variable, rammp::AnySetting& Setting)
		{
			Setting.set_number(Setting.is_whole() ? static_cast<double>(Variable.GetInt()) : static_cast<double>(Variable.GetFloat()));
		}
	} // namespace

	void AttachLibrary()
	{
		static FEngineWorkers Workers;
		rammp::Workers::use(&Workers);
		if (Variables().Num() > 0)
		{
			return;
		}
		for (rammp::AnySetting* Setting = rammp::AnySetting::first(); Setting; Setting = Setting->next())
		{
			const FString	  Name = TEXT("Ramms.") + FromLib(std::string(Setting->name()));
			const FString	  Help = HelpOf(*Setting);
			IConsoleVariable* Variable = Setting->is_whole()
				? IConsoleManager::Get().RegisterConsoleVariable(*Name, static_cast<int32>(Setting->default_number()), *Help, ECVF_Default)
				: IConsoleManager::Get().RegisterConsoleVariable(*Name, static_cast<float>(Setting->default_number()), *Help, ECVF_Default);
			if (!ensureMsgf(Variable, TEXT("%s is a console variable, or a command, already"), *Name))
			{
				continue;
			}
			// (It has a value already where a file of settings or the command line gave it one.)
			Forward(*Variable, *Setting);
			Variable->SetOnChangedCallback(FConsoleVariableDelegate::CreateLambda([Setting](IConsoleVariable* Changed) { Forward(*Changed, *Setting); }));
			Variables().Add(Variable);
		}
	}

	void DetachLibrary()
	{
		for (IConsoleVariable* Variable : Variables())
		{
			IConsoleManager::Get().UnregisterConsoleObject(Variable, /*bKeepState=*/true);
		}
		Variables().Reset();
		rammp::Workers::use(nullptr);
	}
} // namespace RammsCurb
