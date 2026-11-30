// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbStabilityView.h"

#include "HAL/IConsoleManager.h"
#include "Misc/FileHelper.h"
#include "RammsActuationBackend.h"

namespace
{
	TAutoConsoleVariable<int32> CVarRammsCurbDebugPhysicsCom(TEXT("Ramms.Curb.DebugPhysicsCom"), 0,
		TEXT("1: the curb debug view's robot layer and graphs show the physics' own centre of mass, support and margin (the\n")
			TEXT("backend's ground support: MuJoCo) beside the model's, to hold the model against. 0 (default): the model's only."),
		ECVF_Default);

#if !UE_BUILD_SHIPPING
	TAutoConsoleVariable<FString> CVarRammsCurbStabilityTrace(TEXT("Ramms.Curb.StabilityTrace"), TEXT(""),
		TEXT("Development: a file each curb controller appends a line of JSON to every tick -- its model's centre of mass\n")
			TEXT("(with the seat where measured, and at its zero pose), its contacts and margins, and the physics' own centre of\n")
				TEXT("mass, bearing points and margins. Empty (default): off."),
		ECVF_Default);
#endif
} // namespace

namespace RammsCurb
{
	bool WantsPhysicsCentreOfMass()
	{
		return CVarRammsCurbDebugPhysicsCom.GetValueOnGameThread() != 0;
	}

	bool PhysicsStabilityOf(const FRammsGroundSupport& CentreOf, const FRammsGroundSupport& Bearing, const FVector2D& Heading, double Acceleration,
		double Deceleration, FPhysicsStability& Out)
	{
		Out = FPhysicsStability();
		const double Mass = CentreOf.MassKg > 0.0f ? CentreOf.MassKg : Bearing.MassKg;
		if (!(Mass > 0.0))
		{
			return false;
		}
		Out.bValid = true;
		Out.CentreOfMass = CentreOf.CentreOfMass;
		Out.MassKg = Mass;
		Out.Margin.CenterOfMass = Out.CentreOfMass;
		const double Least = PhysicsBearShare * Mass * GravityCmS2 / 100.0;
		const auto	 Take = [&](const FRammsWheelGround& G, int32 Wheel) {
			  if (G.bBearing && G.NormalForceN >= Least)
			  {
				  Out.Points.Add(G.Point);
				  Out.Wheel.Add(Wheel);
			  }
		};
		for (int32 i = 0; i < Bearing.Wheels.Num(); ++i)
		{
			Take(Bearing.Wheels[i], i);
		}
		for (const FRammsWheelGround& Other : Bearing.Others)
		{
			Take(Other, INDEX_NONE);
		}
		Out.Margin.Support = Out.Points.Num();
		if (Out.Points.Num() == 0)
		{
			Out.Margin.StaticCm = Out.Margin.DynamicCm = TNumericLimits<double>::Lowest();
			return false;
		}
		TArray<FVector2D, TInlineAllocator<16>> Flat;
		double									Ground = 0.0;
		for (const FVector& P : Out.Points)
		{
			Flat.Add(FVector2D(P.X, P.Y));
			Ground += P.Z;
		}
		const FSupportHull Hull(Flat);
		const FVector2D	   C(Out.CentreOfMass.X, Out.CentreOfMass.Y);
		Out.Margin.HeightCm = Out.CentreOfMass.Z - Ground / Out.Points.Num();
		Out.Margin.StaticCm = Hull.Margin(C);
		Out.Margin.DynamicCm = DynamicMargin(Hull, C, Out.Margin.HeightCm, Heading, Acceleration, Deceleration);
		return true;
	}

	FVector ToChassis(const FChassisFrame& Frame, const FVector& World)
	{
		const FVector D = World - Frame.Origin;
		return FVector(FVector::DotProduct(D, Frame.X), FVector::DotProduct(D, Frame.Y), FVector::DotProduct(D, Frame.Z));
	}

	FString StabilityTracePath()
	{
#if UE_BUILD_SHIPPING
		return FString();
#else
		return CVarRammsCurbStabilityTrace.GetValueOnGameThread();
#endif
	}

	void AppendStabilityTrace(const FString& Path, const FString& Line)
	{
		if (!Path.IsEmpty())
		{
			FFileHelper::SaveStringToFile(Line + TEXT("\n"), *Path, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM, &IFileManager::Get(),
				FILEWRITE_Append);
		}
	}

	FString TraceVector(const FVector& V)
	{
		return FString::Printf(TEXT("[%.2f,%.2f,%.2f]"), V.X, V.Y, V.Z);
	}

	FString TraceFrame(const FChassisFrame& Frame)
	{
		return FString::Printf(TEXT("{\"o\":%s,\"x\":[%.5f,%.5f,%.5f],\"y\":[%.5f,%.5f,%.5f],\"z\":[%.5f,%.5f,%.5f]}"), *TraceVector(Frame.Origin),
			Frame.X.X, Frame.X.Y, Frame.X.Z, Frame.Y.X, Frame.Y.Y, Frame.Y.Z, Frame.Z.X, Frame.Z.Y, Frame.Z.Z);
	}

	FString TraceMargin(const FPoseMargin& M)
	{
		const auto Num = [](double V) { return V > -1e8 ? FString::Printf(TEXT("%.2f"), V) : FString(TEXT("null")); };
		return FString::Printf(TEXT("{\"com\":%s,\"h\":%.2f,\"static\":%s,\"dynamic\":%s,\"n\":%d}"), *TraceVector(M.CenterOfMass), M.HeightCm,
			*Num(M.StaticCm), *Num(M.DynamicCm), M.Support);
	}
} // namespace RammsCurb
