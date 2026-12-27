#pragma once
#include <chrono>
#include <functional>
/** The clock on the wall, or, where whoever runs the world has set one, its own: simulated time goes by no other. */
inline std::function<double()> GShimClock;
struct FPlatformTime
{
	static double Seconds()
	{
		return GShimClock ? GShimClock() : std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
	}
};
