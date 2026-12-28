// Copyright Epic Games, Inc. All Rights Reserved.

// What the curb planner's and executor's library has of the program it runs in: its settings as console variables, and its work on
// Unreal's threads.

#include "Curb/RammsCurbLibrary.h"

#include "Async/ParallelFor.h"
#include "HAL/IConsoleManager.h"
#include "Tasks/Task.h"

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
				explicit FJob(UE::Tasks::TTask<bool> InTask)
					: Task(MoveTemp(InTask)) {}
				bool is_done() override { return Task.IsCompleted(); }
				void wait() override { Task.Wait(); }

			private:
				UE::Tasks::TTask<bool> Task;
			};

		public:
			void for_each(int Count, const std::function<void(int)>& Body) override
			{
				ParallelFor(Count, [&Body](int32 i) { Body(i); });
			}
			std::shared_ptr<Job> start(std::function<void()> Work) override
			{
				// (A plan: it takes longer than a tick, and the frame does not wait for it.)
				return std::make_shared<FJob>(UE::Tasks::Launch(
					UE_SOURCE_LOCATION,
					[Work = MoveTemp(Work)]() {
						Work();
						return true;
					},
					UE::Tasks::ETaskPriority::BackgroundHigh));
			}
		};

		/** The console variables of the library's settings, to take back. */
		TArray<IConsoleVariable*>& Variables()
		{
			static TArray<IConsoleVariable*> Registered;
			return Registered;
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
			const FString	  Help = FromLib(std::string(Setting->help()));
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
