#pragma once
#include "CoreMinimal.h"
#include "HAL/PlatformTime.h"

/** How long (s, by the program's clock) work takes that was launched: until then it says that it is not done. */
inline double GShimTaskSeconds = 0.0;

namespace UE::Tasks
{
	enum class ETaskPriority
	{
		Normal,
		High,
		BackgroundHigh,
		BackgroundNormal,
		BackgroundLow
	};

	/** Work that waits until its result is asked for, and then is done by the thread that asks: started early in the
	 *  engine to have it sooner, it is not done at all here where nobody turns out to want it. */
	template <typename R>
	class TTask
	{
	public:
		bool IsValid() const { return Fn != nullptr || Result.has_value(); }
		/** Asked whether it is done, it is: it is done then. (But for the time it is to take.) */
		bool IsCompleted() const
		{
			if (!Result && GShimTaskSeconds > 0.0 && FPlatformTime::Seconds() < Began + GShimTaskSeconds)
			{
				return false;
			}
			GetResult();
			return true;
		}
		bool Wait() const
		{
			GetResult();
			return true;
		}
		R&	 GetResult() const
		{
			if (!Result)
			{
				Result.emplace(Fn());
				Fn = nullptr;
			}
			return *Result;
		}
		mutable std::function<R()> Fn;
		mutable std::optional<R>   Result;
		double					   Began = 0.0;
	};

	template <typename F>
	auto Launch(const char*, F&& Body, ETaskPriority = ETaskPriority::Normal)
	{
		TTask<std::invoke_result_t<F>> Task;
		Task.Fn = std::forward<F>(Body);
		Task.Began = FPlatformTime::Seconds();
		return Task;
	}

	template <typename R>
	TTask<R> MakeCompletedTask(R Value)
	{
		TTask<R> Task;
		Task.Result.emplace(MoveTemp(Value));
		return Task;
	}
} // namespace UE::Tasks
