// Copyright Epic Games, Inc. All Rights Reserved.

using UnrealBuildTool;

public class RammsCore : ModuleRules
{
	public RammsCore(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = ModuleRules.PCHUsageMode.UseExplicitOrSharedPCHs;
		
        // Suppress compiler warning C4702 for unreachable code, might be needed for eigen
        PublicDefinitions.Add("EIGEN_IGNORE_UNREACHABLE_CODE_WARNING=1");

		// espp's headers use M_PI, which Microsoft's <math.h> defines only when asked to.
		if (Target.Platform == UnrealTargetPlatform.Win64)
		{
			PrivateDefinitions.Add("_USE_MATH_DEFINES=1");
		}

		PublicIncludePaths.AddRange(
			new string[] {
				// ... add public include paths required here ...
			}
			);
				
		
		PrivateIncludePaths.AddRange(
			new string[] {
				// Access Renderer Private headers for FViewInfo / FRayTracingScene.
				// Needed to get RDG-tracked TLAS SRV for proper RDG dependency ordering
				// in the GPU sensor ray trace pipeline.
				System.IO.Path.Combine(EngineDirectory, "Source", "Runtime", "Renderer", "Private"),
				System.IO.Path.Combine(EngineDirectory, "Source", "Runtime", "Renderer", "Internal"),
				// The self-levelling law (rammp-mobility) and the vectors it computes with (espp): copies, made by
				// Scripts/sync_rammp_mobility.py. Its sources are built as this module's own.
				System.IO.Path.Combine(ModuleDirectory, "Private", "ThirdParty", "rammp-mobility", "include"),
				System.IO.Path.Combine(ModuleDirectory, "Private", "ThirdParty", "rammp-mobility", "espp"),
			}
			);
			
		
		PublicDependencyModuleNames.AddRange(
			new string[]
			{
				"Core",
				// Public headers expose UActorComponent / UDataTable / FKey, so
				// consumers of this module need these on their include path too.
				"CoreUObject",
				"Engine",
				"InputCore",
				// IPlatformInputDeviceMapper, for the editor-only input test
				// helper that injects key state (RammsInputTestLibrary).
				"ApplicationCore",
				// The control-surface model (its own plugin): contributor /
				// provider / sink types appear in public headers here.
				"RammsControl",
				// URammsRobotSettings (a UDeveloperSettings) is in a public header.
				"DeveloperSettings",
			}
			);
			
		
		PrivateDependencyModuleNames.AddRange(
			new string[]
			{
				"Slate",
				"SlateCore",
				// URammsRobotCatalog finds robot definitions through it.
				"AssetRegistry",
				"PhysicsCore",
				// The Chaos IMU provider: a physics-rate callback on the world's solver reading
				// the tracked bodies' particles (RammsChaosImuProvider).
				"Chaos",
				"ChaosCore",
				"AnimationCore",
				"RHI",
				"RHICore",
				"RenderCore",
				"Renderer",
				"Projects",
				// ... add private dependencies that you statically link with here ...	
                "Eigen",
				"Json",
				"JsonUtilities", // control surface as JSON for Remote Control
				"EnhancedInput", // URammsControlInputComponent
				// The sensor rig's cameras: UIntrinsicSceneCaptureComponent2D
				// registered with UCameraCaptureSubsystem, streamed by a
				// URammsStreamSourceComponent. Private: the public headers
				// forward-declare (or use base classes) so consumers of this
				// module need neither. Neither plugin depends on RammsCore.
				"CameraCapture",
				"RammsStreaming",
			}
			);

		if (Target.bBuildEditor)
		{
			PrivateDependencyModuleNames.AddRange(
				new string[]
				{
					"UnrealEd"
				}
				);
		}
		
		
		DynamicallyLoadedModuleNames.AddRange(
			new string[]
			{
				// ... add any modules that your module loads dynamically here ...
			}
			);
	}
}
