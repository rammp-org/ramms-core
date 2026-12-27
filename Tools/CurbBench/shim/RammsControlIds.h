// The drive's control ids, as RammsControl has them.
#pragma once
#include "CoreMinimal.h"
namespace RammsControlIds::Drive
{
	inline FName Forward()
	{
		return FName(TEXT("drive.forward"));
	}
	inline FName Turn()
	{
		return FName(TEXT("drive.turn"));
	}
	inline FName Strafe()
	{
		return FName(TEXT("drive.strafe"));
	}
} // namespace RammsControlIds::Drive
