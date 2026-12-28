// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbStabilityView.h"

#include "GenericPlatform/GenericPlatformFile.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformFileManager.h"
#include "Misc/Paths.h"
#include "RammsActuationBackend.h"

DEFINE_LOG_CATEGORY_STATIC(LogRammsCurbStability, Log, All);

// The development stability trace: in development and debug builds, not in Shipping or Test ones.
#define RAMMS_CURB_STABILITY_TRACE !(UE_BUILD_SHIPPING || UE_BUILD_TEST)

namespace
{
	TAutoConsoleVariable<int32> CVarRammsCurbDebugPhysicsCom(TEXT("Ramms.Curb.DebugPhysicsCom"), 0,
		TEXT("1: the curb debug view's robot layer and graphs show the physics' own centre of mass, support and margin (the\n")
			TEXT("backend's ground support: MuJoCo) beside the model's, to hold the model against. 0 (default): the model's only."),
		ECVF_Default);

#if RAMMS_CURB_STABILITY_TRACE
	TAutoConsoleVariable<FString> CVarRammsCurbStabilityTrace(TEXT("Ramms.Curb.StabilityTrace"), TEXT(""),
		TEXT("Development: a file each curb controller appends a line of JSON to every tick -- its model's centre of mass\n")
			TEXT("(with the seat where measured, and at its zero pose), its contacts and margins, and the physics' own centre of\n")
				TEXT("mass, bearing points and margins. A relative path is under the project's Saved folder. Empty (default): off."),
		FConsoleVariableDelegate::CreateLambda([](IConsoleVariable*) { RammsCurb::CloseStabilityTrace(); }), ECVF_Default);
#endif

	/** The trace's file: the one open (game thread only), and the last path that could not be written (warned once). */
	struct FTraceFile
	{
		FString					Path;
		TUniquePtr<IFileHandle> Handle;
		FString					Failed;
	};

	FTraceFile& TraceFile()
	{
		static FTraceFile File;
		return File;
	}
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
		Out.bCentreOfMass = true;
		Out.CentreOfMass = CentreOf.CentreOfMass;
		Out.MassKg = Mass;
		Out.Margin.center_of_mass = ToLib(Out.CentreOfMass);
		const double Least = PhysicsBearShare * Mass * rammp::curb::kGravityCmS2 / 100.0;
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
		Out.Margin.support = Out.Points.Num();
		if (Out.Points.Num() == 0)
		{
			// (No figure: nothing to measure a margin against.)
			Out.Margin.static_cm = Out.Margin.dynamic_cm = TNumericLimits<double>::Lowest();
			return false;
		}
		TArray<FVector2D, TInlineAllocator<16>> Flat;
		double									Ground = 0.0;
		for (const FVector& P : Out.Points)
		{
			Flat.Add(FVector2D(P.X, P.Y));
			Ground += P.Z;
		}
		const auto					   FlatPoints = ToLib(Flat);
		const rammp::curb::SupportHull Hull(FlatPoints);
		const rammp::Vec2d			   C(Out.CentreOfMass.X, Out.CentreOfMass.Y);
		Out.Margin.height_cm = Out.CentreOfMass.Z - Ground / Out.Points.Num();
		Out.Margin.static_cm = Hull.margin(C);
		Out.Margin.dynamic_cm = rammp::curb::dynamic_margin(Hull, C, Out.Margin.height_cm, ToLib(Heading), Acceleration, Deceleration);
		Out.bValid = true;
		return true;
	}

	FVector ToChassis(const rammp::curb::ChassisFrame& Frame, const FVector& World)
	{
		const FVector D = World - FromLib(Frame.origin);
		return FVector(FVector::DotProduct(D, FromLib(Frame.x)), FVector::DotProduct(D, FromLib(Frame.y)), FVector::DotProduct(D, FromLib(Frame.z)));
	}

	FString StabilityTracePath()
	{
#if RAMMS_CURB_STABILITY_TRACE
		return CVarRammsCurbStabilityTrace.GetValueOnGameThread();
#else
		return FString();
#endif
	}

	FString ResolveStabilityTracePath(const FString& Path)
	{
		FString Full = FPaths::ConvertRelativePathToFull(FPaths::IsRelative(Path) ? FPaths::Combine(FPaths::ProjectSavedDir(), Path) : Path);
		FPaths::NormalizeFilename(Full);
		FPaths::CollapseRelativeDirectories(Full);
		return Full;
	}

	bool AppendStabilityTrace(const FString& Path, const FString& Line)
	{
		if (Path.IsEmpty())
		{
			return false;
		}
		FTraceFile&	  F = TraceFile();
		const FString Full = ResolveStabilityTracePath(Path);
		if (!F.Handle || F.Path != Full)
		{
			F.Handle.Reset();
			F.Path = Full;
			IPlatformFile& Files = FPlatformFileManager::Get().GetPlatformFile();
			Files.CreateDirectoryTree(*FPaths::GetPath(Full));
			F.Handle.Reset(Files.OpenWrite(*Full, /*bAppend=*/true, /*bAllowRead=*/true));
		}
		const FTCHARToUTF8 Utf8(*(Line + TEXT("\n")));
		if (F.Handle && F.Handle->Write(reinterpret_cast<const uint8*>(Utf8.Get()), Utf8.Length()))
		{
			return true;
		}
		F.Handle.Reset();
		if (F.Failed != Full)
		{
			F.Failed = Full;
			UE_LOG(LogRammsCurbStability, Warning, TEXT("Ramms.Curb.StabilityTrace: cannot write '%s'; the trace is not kept (said once for this path)"), *Full);
		}
		return false;
	}

	void CloseStabilityTrace()
	{
		FTraceFile& F = TraceFile();
		F.Handle.Reset();
		F.Path.Reset();
		F.Failed.Reset();
	}

	FString TraceVector(const FVector& V)
	{
		return FString::Printf(TEXT("[%.2f,%.2f,%.2f]"), V.X, V.Y, V.Z);
	}

	FString TraceFrame(const rammp::curb::ChassisFrame& Frame)
	{
		return FString::Printf(TEXT("{\"o\":%s,\"x\":[%.5f,%.5f,%.5f],\"y\":[%.5f,%.5f,%.5f],\"z\":[%.5f,%.5f,%.5f]}"), *TraceVector(FromLib(Frame.origin)),
			Frame.x.x(), Frame.x.y(), Frame.x.z(), Frame.y.x(), Frame.y.y(), Frame.y.z(), Frame.z.x(), Frame.z.y(), Frame.z.z());
	}

	FString TraceMargin(const rammp::curb::PoseMargin& M)
	{
		const auto Num = [&M](double V) { return M.support > 0 && V > -1e8 ? FString::Printf(TEXT("%.2f"), V) : FString(TEXT("null")); };
		return FString::Printf(TEXT("{\"com\":%s,\"h\":%s,\"static\":%s,\"dynamic\":%s,\"n\":%d}"), *TraceVector(FromLib(M.center_of_mass)), *Num(M.height_cm),
			*Num(M.static_cm), *Num(M.dynamic_cm), M.support);
	}
} // namespace RammsCurb
