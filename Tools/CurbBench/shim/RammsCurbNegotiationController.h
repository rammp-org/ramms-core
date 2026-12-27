// For the tests: the controller's defaults are its tuning's, as far as they ask.
#pragma once
#include "CoreMinimal.h"
#include "RammsCurbNegotiationTypes.h"
class URammsCurbNegotiationController
{
public:
	FRammsCurbTuning Tuning;
};
template <typename T>
const T* GetDefault()
{
	static const T Default;
	return &Default;
}
struct FShimEnum
{
	bool IsValidEnumValue(int64) const { return true; }
};
template <typename E>
const FShimEnum* StaticEnum()
{
	static const FShimEnum Enum;
	return &Enum;
}
