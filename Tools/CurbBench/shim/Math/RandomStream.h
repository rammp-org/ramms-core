#pragma once
#include "CoreMinimal.h"
/** Numbers that repeat for a seed (not the numbers Unreal's stream gives for it). */
class FRandomStream
{
public:
	explicit FRandomStream(int32 Seed)
		: State(static_cast<uint32>(Seed)) {}
	void   Initialize(int32 Seed) { State = static_cast<uint32>(Seed); }
	double GetFraction() { return FRand(); }
	double FRand() { return static_cast<double>(Next() >> 11) * 0x1.0p-53; }
	double FRandRange(double Lo, double Hi) { return Lo + (Hi - Lo) * FRand(); }
	int32  RandRange(int32 Lo, int32 Hi) { return Lo + static_cast<int32>(Next() % static_cast<uint64>(Hi - Lo + 1)); }
	int32  RandHelper(int32 N) { return N > 0 ? RandRange(0, N - 1) : 0; }

private:
	uint64 Next()
	{
		uint64 Z = (State += 0x9E3779B97F4A7C15ull);
		Z = (Z ^ (Z >> 30)) * 0xBF58476D1CE4E5B9ull;
		Z = (Z ^ (Z >> 27)) * 0x94D049BB133111EBull;
		return Z ^ (Z >> 31);
	}
	uint64 State;
};
