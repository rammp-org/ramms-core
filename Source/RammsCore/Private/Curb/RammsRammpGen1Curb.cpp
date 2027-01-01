// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsRammpGen1Curb.h"

#include "Curb/RammsCurbLibrary.h"

namespace RammsRammpGen1Curb
{
	bool FSupportTableView::IsValid() const
	{
		return AngleRad.Num() >= 2 && AngleRad.Num() == HeightCm.Num();
	}

	float FSupportTableView::MinHeight() const
	{
		return IsValid() ? FMath::Min(HeightCm[0], HeightCm.Last()) : 0.0f;
	}

	float FSupportTableView::MaxHeight() const
	{
		return IsValid() ? FMath::Max(HeightCm[0], HeightCm.Last()) : 0.0f;
	}

	bool FSupportTableView::AngleFor(float Height, float& OutAngleRad) const
	{
		if (!IsValid())
		{
			return false;
		}
		for (int32 i = 1; i < HeightCm.Num(); ++i)
		{
			const float H0 = HeightCm[i - 1], H1 = HeightCm[i];
			if ((Height - H0) * (Height - H1) <= 0.0f)
			{
				const float A = FMath::IsNearlyEqual(H0, H1) ? 0.0f : (Height - H0) / (H1 - H0);
				OutAngleRad = FMath::Lerp(AngleRad[i - 1], AngleRad[i], A);
				return true;
			}
		}
		return false;
	}

	float FSupportTableView::HeightAt(float Angle) const
	{
		if (!IsValid())
		{
			return 0.0f;
		}
		if (Angle <= AngleRad[0])
		{
			return HeightCm[0];
		}
		if (!(Angle <= AngleRad.Last()))
		{
			return HeightCm.Last();
		}
		// The first entry at or past it, the angles rising through the table.
		int32 Below = 0, i = AngleRad.Num() - 1;
		while (i - Below > 1)
		{
			const int32 Mid = (Below + i) / 2;
			(Angle <= AngleRad[Mid] ? i : Below) = Mid;
		}
		const float Span = AngleRad[i] - AngleRad[i - 1];
		return FMath::Lerp(HeightCm[i - 1], HeightCm[i], Span > 0.0f ? (Angle - AngleRad[i - 1]) / Span : 0.0f);
	}

	bool CrossingHeight(TConstArrayView<FSupportTableView> Supports, float StepCm, float ClearanceCm, float BellyCm,
		float FrameMarginCm, float& OutHeightCm, FString& OutReason, float CrestCm, float ReachLostCm)
	{
		const float Step = FMath::Abs(StepCm);
		float		Lo = Step + FrameMarginCm - BellyCm;
		float		Hi = TNumericLimits<float>::Max();
		for (const FSupportTableView& S : Supports)
		{
			if (!S.IsValid())
			{
				OutReason = TEXT("a support has no height table");
				return false;
			}
			Hi = FMath::Min(Hi, -S.MinHeight());					 // reaches the lower level
			Lo = FMath::Max(Lo, Step + ClearanceCm - S.MaxHeight()); // lifted, clears the upper one
		}
		if (Lo > Hi)
		{
			OutReason = FString::Printf(TEXT("no crossing height works for a %.1f cm step: the frame and the lifts need %.1f cm, the supports reach the lower level only from %.1f cm"),
				Step, Lo, Hi);
			return false;
		}
		const float OverCrest = Step + FrameMarginCm - BellyCm + CrestCm;
		const float Reach = Hi - ReachLostCm;
		const float Need = FMath::Max(Lo, OverCrest);
		if (Need > Reach + (ReachLostCm > 0.0f ? 0.5f : 0.0f))
		{
			OutReason = FString::Printf(TEXT("no crossing height works for a %.1f cm step where the ground falls away past it: %s %.1f cm, the supports reach the lower level only from %.1f cm"),
				Step, OverCrest > Lo ? TEXT("with that the frame needs") : TEXT("the frame and the lifts need"), Need, Reach);
			return false;
		}
		OutHeightCm = Lo + 0.25f * (Hi - Lo);
		if (CrestCm > 0.0f)
		{
			// (Half as much again where the reach allows: the ground is seldom just where it was measured.)
			OutHeightCm = FMath::Min(FMath::Max(Lo, Reach), FMath::Max(OutHeightCm, FMath::Max(OverCrest, FMath::Min(OverCrest + 0.5f * CrestCm, Reach - 0.3f))));
		}
		return true;
	}

	bool FindStep(TFunctionRef<bool(float, float&)> SurfaceAt, float FromCm, float ToCm, float StepCm, float MinStepCm, FStep& OutStep,
		FString& OutReason)
	{
		// An edge is a run of sample intervals steeper than 1:4, all rising or all falling: a curb's face is near
		// vertical, a ramp 1:12 or gentler, so a ramp never adds up to a step however long it runs. Its height is
		// the run's rise, from the ground just before it to the ground just after, and the far level must hold for
		// LevelCheckCm past it: a strip, or a second step, is not a curb. "Level" allows the far surface to slope back
		// toward the near level by up to LevelSlope (about 10 deg, LevelSlopeNoiseCm allowing for sampling): a road
		// falling 6 deg toward its curb (a gutter, going down) is 1.05 cm off a level line 10 cm out, which a flat
		// centimetre's tolerance alone refused, so a descent onto one was never begun. The other way -- a sidewalk or
		// driveway that keeps rising past a curb, a road that keeps falling past an edge -- keeps the flat centimetre.
		constexpr float SteepSlope = 0.25f;
		constexpr float LevelCheckCm = 10.0f;
		constexpr float LevelToleranceCm = 1.0f;
		constexpr float LevelSlope = 0.15f;		  // tan 8.5 deg
		constexpr float LevelSlopeNoiseCm = 0.3f; // so 10 cm out a slope of 0.18 (10 deg) still passes, 0.2 (11 deg) not
		const auto		Sample = [&](float D, float& OutZ) {
			 if (SurfaceAt(D, OutZ))
			 {
				 return true;
			 }
			 OutReason = FString::Printf(TEXT("no ground %.0f cm along the scan"), D);
			 return false;
		};
		float PrevD = FromCm, PrevZ = 0.0f;
		if (!Sample(FromCm, PrevZ))
		{
			return false;
		}
		float RunD = FromCm, RunZ = PrevZ; // where the current run began
		int32 RunSign = 0;				   // +1 rising, -1 falling, 0 no run
		bool  bFound = false;
		for (float D = FromCm + StepCm; D <= ToCm + LevelCheckCm + 100.0f; D += StepCm)
		{
			if (RunSign == 0 && PrevD >= ToCm - KINDA_SMALL_NUMBER)
			{
				break; // no edge begins within the scan
			}
			float Z = 0.0f;
			if (!Sample(D, Z))
			{
				return false;
			}
			const float Dz = Z - PrevZ;
			const int32 Sign = FMath::Abs(Dz) > SteepSlope * StepCm ? (Dz > 0.0f ? 1 : -1) : 0;
			if (Sign != 0 && Sign == RunSign)
			{
				PrevD = D;
				PrevZ = Z;
				continue; // the run goes on
			}
			if (RunSign != 0 && FMath::Abs(PrevZ - RunZ) >= MinStepCm)
			{
				bFound = true; // the run ended at PrevD, high enough to be a step
				break;
			}
			RunSign = Sign; // a run, or level ground, from PrevD
			RunD = PrevD;
			RunZ = PrevZ;
			PrevD = D;
			PrevZ = Z;
		}
		if (!bFound)
		{
			OutReason = FString::Printf(TEXT("no step of %.0f cm or more within %.0f cm"), MinStepCm, ToCm - FromCm);
			return false;
		}
		const float NearZ = RunZ, FarZ = PrevZ;
		for (float D = PrevD + StepCm; D <= PrevD + LevelCheckCm + KINDA_SMALL_NUMBER; D += StepCm)
		{
			float Z = 0.0f;
			if (!Sample(D, Z))
			{
				return false;
			}
			const float Off = Z - FarZ;
			const bool	bBack = Off * (FarZ - NearZ) < 0.0f; // back toward the near level
			const float Allowed = bBack ? FMath::Max(LevelToleranceCm, LevelSlope * (D - PrevD) + LevelSlopeNoiseCm) : LevelToleranceCm;
			if (FMath::Abs(Off) > Allowed)
			{
				OutReason = FString::Printf(TEXT("the ground %.0f cm past the %.1f cm edge at %.0f cm is %.1f cm off its level: not a curb"),
					D - PrevD, FarZ - NearZ, RunD, Z - FarZ);
				return false;
			}
		}
		// The edge lies in the run: bisect it, to a millimetre, where the ground is past half the rise.
		const float Half = 0.5f * FMath::Abs(FarZ - NearZ);
		float		A = RunD, B = PrevD;
		while (B - A > 0.1f)
		{
			const float M = 0.5f * (A + B);
			float		Zm = 0.0f;
			if (!Sample(M, Zm))
			{
				return false;
			}
			((Zm - NearZ) * RunSign >= Half ? B : A) = M;
		}
		OutStep.EdgeDistCm = 0.5f * (A + B);
		OutStep.HeightCm = FarZ - NearZ;
		OutStep.NearZ = NearZ;
		return true;
	}

	float WheelGapOverGround(float BottomZ, bool bGroundFound, float GroundZ, float LevelZ, float StepCm)
	{
		const float Within = FMath::Max(1.0f, 0.5f * FMath::Abs(StepCm));
		const float Under = bGroundFound && FMath::Abs(GroundZ - LevelZ) <= Within ? GroundZ : LevelZ;
		return BottomZ - Under;
	}

	bool StandsOnHigherGround(float GapCm, float HeightCm, float& LowestGapCm, float& HeightAtLowestCm, float AfterCm)
	{
		if (GapCm < LowestGapCm - 0.05f)
		{
			LowestGapCm = GapCm;
			HeightAtLowestCm = HeightCm;
		}
		return GapCm <= 2.0f && HeightAtLowestCm - HeightCm >= AfterCm;
	}

	float LandHubPastCm(float RadiusCm, float CornerCm)
	{
		const float R = FMath::Max(0.0f, RadiusCm);
		const float C = FMath::Clamp(CornerCm, 0.0f, R);
		return FMath::Sqrt(FMath::Max(0.0f, 2.0f * R * C - C * C));
	}

	bool RearLiftAllowed(const FRearLiftCheck& In, FString& OutReason)
	{
		for (int32 i = 0; i < 2; ++i)
		{
			const TCHAR* Side = i ? TEXT("right") : TEXT("left");
			if (In.PastEdgeCm[i] < 0.0f)
			{
				OutReason = FString::Printf(TEXT("the %s drive wheel is %.1f cm short of the edge"), Side, -In.PastEdgeCm[i]);
				return false;
			}
			if (!In.bGroundFound[i] || FMath::Abs(In.GroundCm[i]) > 0.5f * FMath::Abs(In.StepCm))
			{
				OutReason = In.bGroundFound[i]
					? FString::Printf(TEXT("the ground under the %s drive wheel is %.1f cm off the far level"), Side, In.GroundCm[i])
					: FString::Printf(TEXT("no ground under the %s drive wheel"), Side);
				return false;
			}
			const float Down = In.GapCm[i] - In.GroundCm[i]; // its bottom over the ground under it
			if (Down > In.TouchToleranceCm || Down < -(In.PreloadCm + In.TouchToleranceCm))
			{
				OutReason = FString::Printf(TEXT("the %s drive wheel is %.1f cm %s the ground under it, not down on it"), Side, FMath::Abs(Down),
					Down > 0.0f ? TEXT("above") : TEXT("below"));
				return false;
			}
		}
		for (int32 i = 0; i < 2; ++i)
		{
			if (In.TranslatorCm[i] > In.AftCm + In.AftToleranceCm)
			{
				OutReason = FString::Printf(TEXT("the %s translator is at %.1f cm, not aft (%.0f cm)"), i ? TEXT("right") : TEXT("left"),
					In.TranslatorCm[i], In.AftCm);
				return false;
			}
		}
		if (In.ComAheadOfAxleCm < In.MinComMarginCm)
		{
			OutReason = FString::Printf(TEXT("the centre of mass is %.1f cm ahead of the drive axle (needs %.1f)"), In.ComAheadOfAxleCm,
				In.MinComMarginCm);
			return false;
		}
		return true;
	}

	float CentreOfMass(float FixedMassKg, float FixedDistCm, float DriveAssemblyKg, float LeftDistCm, float RightDistCm)
	{
		const float Total = FixedMassKg + 2.0f * DriveAssemblyKg;
		return Total > 0.0f ? (FixedMassKg * FixedDistCm + DriveAssemblyKg * (LeftDistCm + RightDistCm)) / Total : 0.0f;
	}

	FVector CentreOfMassAt(float FixedMassKg, const FVector& FixedAt, float DriveAssemblyKg, const FVector& LeftAt, const FVector& RightAt)
	{
		const float Total = FixedMassKg + 2.0f * DriveAssemblyKg;
		return Total > 0.0f ? (FixedMassKg * FixedAt + DriveAssemblyKg * (LeftAt + RightAt)) / Total : FVector::ZeroVector;
	}

	TArray<FVector> GroundContacts(TConstArrayView<FWheelSample> Wheels, float ToleranceCm)
	{
		TArray<FVector> Out;
		for (const FWheelSample& W : Wheels)
		{
			if (W.IsDown(ToleranceCm))
			{
				Out.Add(FVector(W.Hub.X, W.Hub.Y, W.GroundZ));
			}
		}
		return Out;
	}

	float SupportMarginCm(TConstArrayView<FVector2D> Contacts, const FVector2D& ComXY)
	{
		return Contacts.Num() > 0 ? static_cast<float>(rammp::curb::hull_margin(RammsCurb::ToLib(Contacts), RammsCurb::ToLib(ComXY))) : NoSupportMarginCm;
	}

	FEdgeFrame EdgeFrame(const FVector& Heading, float LeftDistCm, float RightDistCm, float HalfTrackCm)
	{
		FEdgeFrame Out;
		FVector	   Fwd(Heading.X, Heading.Y, 0.0);
		if (!Fwd.Normalize() || HalfTrackCm <= 0.0f)
		{
			return Out;
		}
		// The edge runs from the left line's point to the right line's; square to it, onto the far level, is the
		// heading turned by atan((left - right) / track) toward the right.
		Out.OffSquareDeg = FMath::RadiansToDegrees(FMath::Atan2(LeftDistCm - RightDistCm, 2.0f * HalfTrackCm));
		Out.Normal = Fwd.RotateAngleAxis(Out.OffSquareDeg, FVector::UpVector);
		Out.Normal.Z = 0.0;
		Out.Normal.Normalize();
		return Out;
	}

	float StepStallSeconds(float CommandedCmS, float ChassisCmS, float Seconds, float Dt)
	{
		return CommandedCmS >= 3.0f && ChassisCmS < 0.5f ? Seconds + Dt : 0.0f;
	}
} // namespace RammsRammpGen1Curb
