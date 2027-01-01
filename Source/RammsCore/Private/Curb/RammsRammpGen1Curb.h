// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Templates/Function.h"

/**
 * The RAMMP Gen1 curb crossing's arithmetic, kept free of the engine so it is tested on its own
 * (URammsRammpGen1CurbController runs it; ramms-sim's mujoco/rammp_gen1/curb_sequence.py is the reference).
 */
namespace RammsRammpGen1Curb
{
	/** A support's height table: how far its wheels' bottom rises (cm, chassis level) from the reference
	 *  pose as its joint turns (rad). Heights fall as the angle rises (positive puts the wheels down). */
	struct FSupportTableView
	{
		TConstArrayView<float> AngleRad;
		TConstArrayView<float> HeightCm;

		bool  IsValid() const;
		float MinHeight() const;
		float MaxHeight() const;
		/** The angle for a height, interpolated; false outside the table. */
		bool AngleFor(float HeightCm, float& OutAngleRad) const;
		/** The height at an angle, interpolated and clamped to the table. */
		float HeightAt(float AngleRad) const;
	};

	/** One with its own numbers. */
	struct FSupportTable
	{
		TArray<float> AngleRad;
		TArray<float> HeightCm;

		FSupportTableView View() const { return { AngleRad, HeightCm }; }
						  operator FSupportTableView() const { return View(); }

		bool  IsValid() const { return View().IsValid(); }
		float MinHeight() const { return View().MinHeight(); }
		float MaxHeight() const { return View().MaxHeight(); }
		bool  AngleFor(float Height, float& OutAngleRad) const { return View().AngleFor(Height, OutAngleRad); }
		float HeightAt(float Angle) const { return View().HeightAt(Angle); }
	};

	/**
	 * The chassis's height for a crossing (cm above the lower level, from its reference pose), a
	 * quarter of the way up the band where every support reaches the lower level, a lifted support clears
	 * the upper level by ClearanceCm, and the frame (BellyCm off the ground at the reference pose) clears
	 * the upper level by FrameMarginCm. The band's top is what a sprung support's sag and the touchdowns
	 * eat into, so the height stays near its bottom. Over ground that falls away past the edge the frame comes
	 * CrestCm nearer it half way: no lower than clears it by the margin then too. Going down there, the front wheels have
	 * ReachLostCm further to go: no higher than lets them (the frame half a centimetre short of its margin, if need be).
	 * False, with the reason, when no height works.
	 */
	bool CrossingHeight(TConstArrayView<FSupportTableView> Supports, float StepCm, float ClearanceCm, float BellyCm,
		float FrameMarginCm, float& OutHeightCm, FString& OutReason, float CrestCm = 0.0f, float ReachLostCm = 0.0f);

	/** Where the ground steps, along a line: SurfaceAt(distance, OutZ) samples it (false: nothing there). */
	struct FStep
	{
		float EdgeDistCm = 0.0f; // from the line's start
		float HeightCm = 0.0f;	 // the far level minus the near one: positive up
		float NearZ = 0.0f;
	};

	/**
	 * The first step of at least MinStepCm whose edge begins between FromCm and ToCm, sampled every StepCm:
	 * a run of intervals steeper than 1:4 (so a ramp is never a step), its height the ground just after the
	 * run minus the ground just before, its edge bisected to a millimetre. The far level must hold for 10 cm past
	 * the run: within a centimetre, or, where the ground slopes back toward the near level (a gutter past a descent's
	 * edge, a sidewalk falling away past a climb's), up to about 10 deg. False, with the reason, when there is no step,
	 * the ground past it is not level (a strip, a second step, ground rising on away from a climb's edge) or the ground
	 * is missing at any sample up to there.
	 */
	bool FindStep(TFunctionRef<bool(float DistCm, float& OutZ)> SurfaceAt, float FromCm, float ToCm, float StepCm, float MinStepCm,
		FStep& OutStep, FString& OutReason);

	/** The rule before the rear omni wheels come up, as measured. Pairs are left, right. */
	struct FRearLiftCheck
	{
		// Each drive wheel: its hub past the edge along the heading, and the ground under its hub and its bottom,
		// both from the far level (cm). It is down when its bottom is on that ground, which on a road or sidewalk
		// sloping away from the edge (a gutter) is not the far level found at the edge.
		float PastEdgeCm[2] = { 0.0f, 0.0f };
		bool  bGroundFound[2] = { false, false };
		float GroundCm[2] = { 0.0f, 0.0f };
		float GapCm[2] = { 0.0f, 0.0f };
		float StepCm = 0.0f;		   // the ground under a wheel is the far level within half the step
		float TouchToleranceCm = 0.8f; // a bottom this far above the far level is down on it,
		float PreloadCm = 1.0f;		   // and this far (and the tolerance) below it, pressed in
		float TranslatorCm[2] = { 0.0f, 0.0f };
		float AftCm = -30.0f; // where the translators are taken for it
		float AftToleranceCm = 5.0f;
		float ComAheadOfAxleCm = 0.0f; // the centre of mass ahead of the drive axle, along the heading
		float MinComMarginCm = 3.0f;
	};

	/**
	 * A wheel's bottom (BottomZ) over the ground under its hub, for a touchdown on the level LevelZ of a StepCm step: the
	 * ground traced there when it is within half the step (at least 1 cm) of that level, else the level itself -- a
	 * trace further off is not that level's ground (the other level, past an edge the hub has not cleared; a drain;
	 * something under the wheel that is not the ground). On a road sloping away from the edge (a gutter) the ground
	 * under the wheel, not the level found at the edge, is what it lands on.
	 */
	float WheelGapOverGround(float BottomZ, bool bGroundFound, float GroundZ, float LevelZ, float StepCm);

	/**
	 * Whether a pair being lowered stands on ground that is higher than it was measured to be: that leaves a gap by the
	 * numbers for good, and what the lift still goes down raises the chassis. It does once the pair's height under the
	 * chassis (HeightCm, which falls as the lift goes down) has gone on by AfterCm with its lower wheel (GapCm) no
	 * lower, within 2 cm of the ground as measured (less than the least step: a wheel on the edge it is to clear is not
	 * down). The last two are kept from call to call, from 1e9 and 0: the least gap so far, and the height it was at.
	 */
	constexpr float StandsAfterCm = 0.7f;
	bool			StandsOnHigherGround(float GapCm, float HeightCm, float& LowestGapCm, float& HeightAtLowestCm, float AfterCm = StandsAfterCm);

	/**
	 * How far past a curb's face (cm) a wheel of RadiusCm needs its hub to be set straight down on the curb's top with
	 * its tyre passing the corner at least CornerCm above it: sqrt(2 R c - c^2), the half chord of the tyre CornerCm up
	 * from its lowest point (the radius for a CornerCm at or over it; 0 for none). A tyre lowered from above never
	 * touches the corner with its hub past it by that much; it does not have to be wholly past the face.
	 */
	float LandHubPastCm(float RadiusCm, float CornerCm);

	/** The rear omni wheels are not lifted until both drive wheels are past the edge, over the far level and
	 *  down on the ground under them, translated aft, with the centre of mass ahead of their axle. False, with the
	 *  reason, when not. */
	bool RearLiftAllowed(const FRearLiftCheck& In, FString& OutReason);

	/** The centre of mass along the heading from the chassis-fixed mass and the two drive assemblies
	 *  (which ride the translators), each at its distance along the heading. */
	float CentreOfMass(float FixedMassKg, float FixedDistCm, float DriveAssemblyKg, float LeftDistCm, float RightDistCm);

	/** The same centre of mass in space: the chassis-fixed mass at FixedAt and the two drive assemblies at
	 *  LeftAt and RightAt; zero with no mass. */
	FVector CentreOfMassAt(float FixedMassKg, const FVector& FixedAt, float DriveAssemblyKg, const FVector& LeftAt,
		const FVector& RightAt);

	/** A wheel as measured: its hub, its radius, and the ground straight under its hub, when a trace found any. */
	struct FWheelSample
	{
		FVector Hub = FVector::ZeroVector;
		float	RadiusCm = 0.0f;
		bool	bGroundFound = false;
		float	GroundZ = 0.0f;

		/** Its bottom over the ground under it (cm, negative: pressed into it); 0 with no ground found. */
		float GapCm() const { return bGroundFound ? static_cast<float>(Hub.Z) - RadiusCm - GroundZ : 0.0f; }
		/** On the ground: there is ground under it, and its bottom is within ToleranceCm of it. */
		bool IsDown(float ToleranceCm) const { return bGroundFound && GapCm() <= ToleranceCm; }
	};

	/** Where the wheels that are down (FWheelSample::IsDown) touch the ground: under each one's hub, at the
	 *  ground's height there. */
	TArray<FVector> GroundContacts(TConstArrayView<FWheelSample> Wheels, float ToleranceCm);

	/** The stability margin with no wheel on the ground: the robot is off it, the lowest margin there is. */
	inline constexpr float NoSupportMarginCm = -1.0e4f;

	/** The stability margin (cm): how far inside the wheels on the ground -- the convex hull of where they touch
	 *  it, Contacts -- the centre of mass stands, straight down (rammp::curb::hull_margin: negative outside it, and
	 *  with fewer than three contacts off one line, at best 0); NoSupportMarginCm with none. */
	float SupportMarginCm(TConstArrayView<FVector2D> Contacts, const FVector2D& ComXY);

	/** An edge's frame, from where two lines parallel to the heading -- HalfTrackCm either side of the robot's centre
	 *  line, left and right -- meet it, each that far along the heading. */
	struct FEdgeFrame
	{
		/** How far off square the edge is (deg): positive when the right line meets it nearer. */
		float OffSquareDeg = 0.0f;
		/** Square to the edge, in the ground plane, onto the far level: the heading turned toward the side that meets
		 *  it nearer (in Unreal's frame, a positive angle about Z turns toward +Y, the right). */
		FVector Normal = FVector::ForwardVector;
	};
	FEdgeFrame EdgeFrame(const FVector& Heading, float LeftDistCm, float RightDistCm, float HalfTrackCm);

	/** The stall watch's clock, one tick on: Seconds plus Dt while the chassis is driven at 3 cm/s or more (CommandedCmS)
	 *  and moves under 0.5 cm/s (ChassisCmS); 0 as soon as either is not so. The controller faults once it reaches its
	 *  StallSeconds. */
	float StepStallSeconds(float CommandedCmS, float ChassisCmS, float Seconds, float Dt);
} // namespace RammsRammpGen1Curb
