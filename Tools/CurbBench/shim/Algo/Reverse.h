#pragma once
#include "CoreMinimal.h"
namespace Algo
{
	template <typename C>
	void Reverse(C& Container)
	{
		std::reverse(Container.begin(), Container.end());
	}
} // namespace Algo
