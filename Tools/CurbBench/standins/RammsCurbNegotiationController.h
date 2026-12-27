// For the tests: the controller's defaults are its tuning's, as far as they ask.
#pragma once
#include "RammsCurbNegotiationTypes.h"
class URammsCurbNegotiationController : public UObject
{
public:
	static UClass* StaticClass()
	{
		static UClass C("RammsCurbNegotiationController", UObject::StaticClass(), nullptr);
		return &C;
	}
	FRammsCurbTuning Tuning;
};
