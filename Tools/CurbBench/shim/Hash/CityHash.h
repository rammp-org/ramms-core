// A 64-bit hash under the name of the one the curb code asks for. It keys its caches with it, within one plan, so any good one does.
#pragma once
#include "CoreMinimal.h"
inline uint64 CityHash64WithSeed(const char* P, std::size_t N, uint64 Seed)
{
	auto Mix = [](uint64 H) {
		H = (H ^ (H >> 30)) * 0xBF58476D1CE4E5B9ull;
		H = (H ^ (H >> 27)) * 0x94D049BB133111EBull;
		return H ^ (H >> 31);
	};
	uint64 H = Mix(Seed ^ (N * 0x9E3779B97F4A7C15ull));
	for (; N >= 8; N -= 8, P += 8)
	{
		uint64 W;
		std::memcpy(&W, P, 8);
		H = Mix(H ^ W) + 0x9E3779B97F4A7C15ull;
	}
	uint64 W = 0;
	std::memcpy(&W, P, N);
	return Mix(H ^ W ^ (static_cast<uint64>(N) << 56));
}
inline uint64 CityHash64(const char* P, std::size_t N)
{
	return CityHash64WithSeed(P, N, 0x5bd1e995ull);
}
