// The part of the 5-bar's component the robot model reads. Without Unreal there are no components: a model comes from a planner input.
#pragma once
#include "CoreMinimal.h"
#include "Ramms5BarLinkageSpec.h"
struct FShimNoTable
{
	template <typename Row>
	const Row* FindRow(const FName&, const FString&, bool) const
	{
		return nullptr;
	}
};
class URamms5BarLinkageController
{
public:
	FRamms5BarLinkageSpec Linkage;
	const FShimNoTable*	  KinematicTable = nullptr;
	FName				  LinkageRow;
};
