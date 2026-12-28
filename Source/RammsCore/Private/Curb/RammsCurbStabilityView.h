// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Curb/RammsCurbLibrary.h"

struct FRammsGroundSupport;

/**
 * The robot's stability as the curb controllers' debug views draw and graph it, and the development trace writes it
 * (both controllers: URammsCurbNegotiationController, URammsRammpGen1CurbController): the controller's own model --
 * the very centre of mass, contacts and margins its crossing decides by -- and, where the backend reports what the
 * robot stands on (IRammsActuationBackend::GetGroundSupport: MuJoCo), the physics' own, to hold the model against.
 * Read-only: nothing here changes what a controller does. Not reflected, not exported.
 */
namespace RammsCurb
{
	/** The debug views draw the physics' own centre of mass and margin beside the model's (console variable
	 *  Ramms.Curb.DebugPhysicsCom, 0 by default). */
	bool WantsPhysicsCentreOfMass();

	/** A wheel or other body bears when it carries at least this share of the robot's weight: one touching with less
	 *  is grazing a curb's face or just set down. */
	inline constexpr double PhysicsBearShare = 0.01;

	/** The robot's stability as its controller's model has it this tick. */
	struct FStabilityReading
	{
		bool bValid = false;
		/** From the crossing's own measurement (its legs, its support -- what it decides by); else measured afresh for
		 *  the view while no crossing runs. */
		bool		  bCrossing = false;
		rammp::curb::ChassisFrame Frame;
		/** The seat as measured (bValid false: the robot has none, or it does not read). */
		rammp::curb::MeasuredSeat Seat;
		/** The margins (CenterOfMass in the world): with the seat where it is measured. */
		rammp::curb::PoseMargin Margin;
		/** The same with the seat at its zero pose, level: what the model gives without the seat's measure. */
		rammp::curb::PoseMargin MarginSeatAtZero;
		/** Each leg's wheel: on the ground carrying the robot, and its contact (world; meaningful where it supports). */
		TArray<bool, TInlineAllocator<8>>	 Support;
		rammp::SmallVector<rammp::Vec3d, 8>	 Contacts;
		/** The heading the dynamic margin brakes or speeds up along (unit, horizontal) and at what (cm/s^2). */
		FVector2D Heading = FVector2D(1.0, 0.0);
		double	  Acceleration = 0.0;
		double	  Deceleration = 0.0;
	};

	/** The robot's stability as the physics has it. */
	struct FPhysicsStability
	{
		/** Something bears (Margin.Support > 0): the points and the margins are the physics'. Without it the centre of
		 *  mass may still be known (bCentreOfMass) -- the robot in the air off a curb, or its first frames after a
		 *  spawn or a reset -- but there is no support to measure a margin against. */
		bool bValid = false;
		/** The physics said where the robot's mass is (CentreOfMass, MassKg). */
		bool bCentreOfMass = false;
		/** The whole robot's centre of mass (world) and mass (kg). */
		FVector CentreOfMass = FVector::ZeroVector;
		double	MassKg = 0.0;
		/** Where it bears (world): each wheel and each other body carrying PhysicsBearShare of its weight or more, and
		 *  which wheel each is (INDEX_NONE: another body). */
		TArray<FVector, TInlineAllocator<16>> Points;
		TArray<int32, TInlineAllocator<16>>	  Wheel;
		/** The margins: standing (hull_margin of the centre of mass's ground point inside the bearing points) and braking
		 *  or speeding up (dynamic_margin, its height over the points' mean height); Support the points. */
		rammp::curb::PoseMargin Margin;
	};

	/**
	 * The physics' stability from what it reports: its centre of mass (CentreOf, read over the shortest window: where
	 * the mass is now) over what bears (Bearing, averaged over a window: one step's contact forces swing too much to tell
	 * a wheel that bears from one that grazes), braking or speeding up along Heading at Acceleration and Deceleration.
	 * False with no mass, or nothing bearing (Out.bValid false; with a mass, Out.bCentreOfMass and the centre of mass
	 * are still set, Out.Margin.Support 0 and its margins no figure).
	 */
	bool PhysicsStabilityOf(const FRammsGroundSupport& CentreOf, const FRammsGroundSupport& Bearing, const FVector2D& Heading, double Acceleration,
		double Deceleration, FPhysicsStability& Out);

	/** Where a world point is in a chassis frame (cm). */
	FVector ToChassis(const rammp::curb::ChassisFrame& Frame, const FVector& World);

	/** The development stability trace (console variable Ramms.Curb.StabilityTrace, a file path; empty off): the file
	 *  each controller appends a line of JSON to every tick, as set, or empty. Development and debug builds only: always
	 *  empty in Shipping and Test builds (a file written every tick has no place in a build made to be measured). */
	FString StabilityTracePath();
	/** Where the trace for Path is written: a relative path under the project's Saved folder (not the engine's working
	 *  directory), made absolute and normalized; an absolute path as it is. */
	FString ResolveStabilityTracePath(const FString& Path);
	/** One line appended to the trace at Path (ResolveStabilityTracePath), through one file handle kept open while the
	 *  path stays the same and shared by every controller writing it; each line is handed to the operating system as it
	 *  is written, so a reader sees it at once. False where it cannot be written: warned once for that path. */
	bool AppendStabilityTrace(const FString& Path, const FString& Line);
	/** The trace's file closed (setting the console variable does it; a later line opens it again, appending). */
	void CloseStabilityTrace();
	/** JSON for a vector, rounded to 0.01 cm. */
	FString TraceVector(const FVector& V);
	/** JSON for the trace: a frame, a margin. */
	FString TraceFrame(const rammp::curb::ChassisFrame& Frame);
	FString TraceMargin(const rammp::curb::PoseMargin& Margin);
} // namespace RammsCurb
