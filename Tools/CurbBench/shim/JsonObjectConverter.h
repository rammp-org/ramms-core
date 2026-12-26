#pragma once
#include "CoreMinimal.h"
struct FJsonObjectConverter
{
	template <typename... A>
	static bool UStructToJsonObjectString(A&&...)
	{
		return false;
	}
};
