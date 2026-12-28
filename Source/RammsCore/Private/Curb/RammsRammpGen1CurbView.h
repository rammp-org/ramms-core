// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Curb/RammsCurbLibrary.h"
#include "Curb/RammsCurbScope.h"
#include "Curb/RammsCurbStabilityView.h"
#include "Curb/RammsRammpGen1Curb.h"

/**
 * What the RAMMP Gen1 curb controller's debug view (URammsRammpGen1CurbController::DebugView, drawn in
 * RammsRammpGen1CurbDebug.cpp) keeps between frames, beyond the graphs, the labels and the panel every curb controller's
 * view keeps (RammsCurb::FDebugScope). Nothing here feeds back into the controller (the wheels' sample, shared with the
 * crossing's measurements, is only what they would have measured themselves).
 */
namespace RammsRammpGen1Curb
{
	/** The layers the view has, and offers switches for ("Curb view"): Gen1 finds a curb (its edge and the two levels) and
	 *  has a robot to show, but no scan of planes to show and no plan made ahead of the crossing. */
	inline constexpr uint8 ViewLayers = RammsCurb::ViewLayer::Terrain | RammsCurb::ViewLayer::Robot | RammsCurb::ViewLayer::Graphs
		| RammsCurb::ViewLayer::Labels;

	/** A curb as the terrain layer draws it: the one a crossing runs on, or, while none runs, the one a crossing asked for
	 *  now would cross (or why there is none). */
	struct FViewCurb
	{
		/** A look has been made. */
		bool bValid = false;
		/** It found a curb a crossing would take; else Why says why not. */
		bool	bFound = false;
		FString Why;
		/** Game time of the look (s). */
		double Time = -1.0;
		/** A point on the edge, and square to it in the ground plane, onto the far level. */
		FVector EdgePoint = FVector::ZeroVector;
		FVector EdgeNormal = FVector::ForwardVector;
		/** The step (cm, positive up), the near level's height, and the crossing height chosen for it. */
		float StepCm = 0.0f;
		float NearZ = 0.0f;
		float HeightCm = 0.0f;
	};

	/** What the view keeps between frames. */
	struct FViewState : RammsCurb::FDebugScope
	{
		/** The chassis' and the rider's ground speed, along the chassis' heading, sampled while the view is on (the rider
		 *  at the config's RiderOffsetCm on its SeatBody, as the measurements take it). */
		rammp::curb::MotionWindow ChassisMotion;
		rammp::curb::MotionWindow RiderMotion;

		/** The terrain layer's last look ahead, while no crossing runs. */
		FViewCurb Preview;

		/** The wheels as measured this tick (URammsRammpGen1CurbController::WheelsThisTick), and when: the frame and the
		 *  backend's time. One sample a tick serves the crossing's measurements, the graphs and the robot layer alike: the
		 *  same traces, made once (the bodies do not move within the controller's tick). */
		TArray<FWheelSample> Wheels;
		uint64				 WheelsFrame = MAX_uint64;
		double				 WheelsSimTime = -1.0;

		/** The physics' own centre of mass and what bears, this tick (URammsRammpGen1CurbController::ReadDebugPhysics),
		 *  where asked for and reported. */
		RammsCurb::FPhysicsStability Physics;
	};
} // namespace RammsRammpGen1Curb
