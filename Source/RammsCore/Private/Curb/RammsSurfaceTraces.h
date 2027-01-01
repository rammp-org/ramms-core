// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CollisionQueryParams.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

namespace RammsCurb
{
	/**
	 * What a robot's traces of the ground pass through: itself, and what is attached to it (its rider, on an actor of
	 * their own). Gathered once for a batch of traces -- a look at the terrain ahead makes some 1800 -- for as long as
	 * this lives: Slot is where the robot's own trace function finds it (null: it gathers them for each). A batch inside
	 * another uses the outer one's.
	 */
	class FSurfaceTraceBatch
	{
	public:
		FSurfaceTraceBatch(const FCollisionQueryParams*& InSlot, const AActor* Robot)
			: Slot(InSlot), bOuter(InSlot == nullptr && Robot != nullptr)
		{
			if (bOuter)
			{
				Params = Gather(*Robot);
				Slot = &Params;
			}
		}
		~FSurfaceTraceBatch()
		{
			if (bOuter)
			{
				Slot = nullptr;
			}
		}
		FSurfaceTraceBatch(const FSurfaceTraceBatch&) = delete;
		FSurfaceTraceBatch& operator=(const FSurfaceTraceBatch&) = delete;

		static FCollisionQueryParams Gather(const AActor& Robot)
		{
			FCollisionQueryParams Out(SCENE_QUERY_STAT(RammsSurface), /*bTraceComplex=*/false, &Robot);
			TArray<AActor*>		  Attached;
			Robot.GetAttachedActors(Attached, /*bResetArray=*/true, /*bRecursivelyIncludeAttachedActors=*/true);
			Out.AddIgnoredActors(Attached);
			return Out;
		}

	private:
		const FCollisionQueryParams*& Slot;
		FCollisionQueryParams		  Params;
		bool						  bOuter = false;
	};
} // namespace RammsCurb
