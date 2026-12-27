#pragma once
#include "CoreMinimal.h"
/** On the calling thread, in order: the bench runs a crossing per core. */
template <typename F>
void ParallelFor(int32 Num, F&& Body)
{
	for (int32 i = 0; i < Num; ++i)
	{
		Body(i);
	}
}
