// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"

#include "RammsDriveStance.generated.h"

/** One actuator held at one value for the duration of a stance. */
USTRUCT(BlueprintType)
struct RAMMSCORE_API FRammsStanceMotorTarget
{
	GENERATED_BODY()

	/** Registry motor Id (a crank, a hip). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance")
	FName MotorId;

	/** Target in the actuator's own units -- radians for a hinge. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance")
	float Target = 0.0f;
};

/**
 * The pose a drive mode needs the robot standing in.
 *
 * Switching drive mode is not only a software matter on this hardware: the
 * lift-drive runs holonomic on its corner omni wheels with the treaded centre
 * tyres clear of the ground, and differential on those centre tyres with
 * weight on them. Which wheels touch is a function of the whole leg, not of
 * one number -- the 5-bar endpoint height sets where the centre wheels sit,
 * and the front and rear cranks set how far the corners reach down.
 *
 * Those interact. With the cranks driven to about 1.15 rad the corners carry
 * the robot, and the centre wheels clear at an endpoint height of 13 cm --
 * 10 to 11 cm is enough in practice. With the cranks left where they are it
 * takes about 15 cm to get the same clearance, which is near the top of the
 * 5-bar's travel and a worse place to operate.
 *
 * So a mode describes a stance rather than a height, and the selector commands
 * the whole thing.
 */
USTRUCT(BlueprintType)
struct RAMMSCORE_API FRammsDriveStance
{
	GENERATED_BODY()

	/** False when the mode does not care where the linkages are. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance")
	bool bHasLinkageHeight = false;

	/** 5-bar endpoint height (cm) every linkage should hold. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance", meta = (EditCondition = "bHasLinkageHeight"))
	float LinkageHeightCm = 0.0f;

	/** False when the mode does not care where the endpoint sits fore/aft. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance")
	bool bHasLinkageTranslation = false;

	/** 5-bar endpoint fore/aft position (cm). Where along the robot the wheel
	 *  carries matters as much as how low it sits: the lift-drive wants its
	 *  centre wheels further forward when they are the ones driving. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance", meta = (EditCondition = "bHasLinkageTranslation"))
	float LinkageTranslationCm = 0.0f;

	/**
	 * Other actuators the stance depends on, by registry Id.
	 *
	 * Left empty in code on purpose: which motors these are, and what angles
	 * they want, is the robot's geometry rather than the controller's, so they
	 * are authored on the robot's Blueprint. A mode with none of these still
	 * works -- it just needs whatever linkage height clears the wheels on its
	 * own.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance")
	TArray<FRammsStanceMotorTarget> MotorTargets;

	/**
	 * Motors of MotorTargets moved first, on their own, when the robot is taken
	 * into this stance from a pose no drive mode set -- where a curb crossing
	 * left the legs, the low-level mode -- before the rest of the stance moves.
	 * A seat that carries the rider's mass is the case: brought back to where
	 * this stance carries it while every wheel is still down, before the
	 * corners go up (with the mass still forward, lifting the front corners
	 * tips the robot onto them). Empty (the default): everything together, as
	 * before. A change from one drive mode's stance to another's keeps its two
	 * stages (wheels down before wheels up) and moves these with the rest --
	 * unless bLeadsBeforeHandOver.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance")
	TArray<FName> LeadMotorIds;

	/**
	 * In a change from another drive mode's stance too, LeadMotorIds move in
	 * the change's first stage -- with this stance's wheels going down, while
	 * the outgoing mode still drives (at rest, while this mode is held for its
	 * wheels) -- rather than with the rest after the hand-over, so that this
	 * mode never drives before they are where it carries them. A seat
	 * carrying the rider is the case: a mode whose wheels cannot take the
	 * rider forward (a differential drive on centre tyres, its front corners
	 * up) takes over once the seat is back, where the mode it comes from (a
	 * holonomic drive on all four corners) could carry it forward. The
	 * hand-over waits for them. False (the default): with the rest, as before.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance")
	bool bLeadsBeforeHandOver = false;

	/**
	 * The fastest the lead motors turn in their own stage (rad/s, at the
	 * stage's S-curve peak), slower than the selector moves stance motors
	 * otherwise. A seat brought back aft under a rider who is driving on: its
	 * shift subtracts from the rider's speed over the ground, and at the
	 * selector's own rate it carried the rider backward for a moment. 0 (the
	 * default): the selector's rate.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Stance", meta = (ClampMin = "0.0", Units = "rad/s"))
	float LeadMaxMotorRate = 0.0f;

	bool IsEmpty() const
	{
		return !bHasLinkageHeight && !bHasLinkageTranslation && MotorTargets.Num() == 0;
	}
};
