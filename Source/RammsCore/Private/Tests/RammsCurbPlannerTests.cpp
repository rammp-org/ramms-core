// Tests for the curb controller's per-wheel planner (Private/Curb/RammsCurbPlanner),
// its kinematic dry run (Private/Curb/RammsCurbDryRun) and its executor
// (Private/Curb/RammsCurbExecutor), closed round a kinematic robot.
//
// Every number is made up -- the made-up six-wheeled robot of
// the terrain, level and stability tests: corner wheels on parallelogram 4-bars
// 45 cm fore and aft of the middle (at mid height) and +-25 cm across, a pair of
// centre wheels on 5-bars +-27 cm across whose reach is a made-up dome, 9 cm
// wheels, a made-up 100 kg with 6 / 7 kg moving with each corner / centre wheel
// -- on analytic planes: no robot's own.

#include "CoreMinimal.h"
#include "HAL/IConsoleManager.h"
#include "Misc/AutomationTest.h"
#include "Algo/Reverse.h"
#include "Misc/ScopeExit.h"

#include "Curb/RammsCurbDryRun.h"
#include "Curb/RammsCurbExecutor.h"
#include "Curb/RammsCurbPlanTask.h"
#include "Curb/RammsCurbPlanner.h"
#include "Curb/RammsCurbRobotModel.h"
#include "Curb/RammsCurbSchedule.h"
#include "Curb/RammsCurbSpeedLaw.h"
#include "Curb/RammsCurbTerrainFit.h"
#include "RammsCurbNegotiationController.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	/** Leg order: front -Y, front +Y, centre -Y, centre +Y, rear -Y, rear +Y. */
	constexpr int32	 PlanFL = 0, PlanFR = 1, PlanCL = 2, PlanCR = 3, PlanRL = 4, PlanRR = 5;
	const TCHAR*	 PlanLegName[6] = { TEXT("front_left"), TEXT("front_right"), TEXT("left_center"), TEXT("right_center"),
			TEXT("rear_left"), TEXT("rear_right") };
	constexpr double PlanCornerY = 25.0;
	constexpr double PlanCentreY = 27.0;
	constexpr double PlanRadius = 9.0;
	/** The chassis origin's height over flat ground the robot stands at. */
	constexpr double PlanStandCm = 14.0;

	/** Set a console variable for a test, at its own priority where that is
	 *  above code's -- a variable last set at the console (as the PIE runner's
	 *  --cvar leaves one) ignores a lower-priority set -- and say whether it
	 *  took. */
	template <typename ValueType>
	bool SetTestCVar(IConsoleVariable* Var, ValueType Value)
	{
		if (!Var)
		{
			return false;
		}
		const uint32 Was = static_cast<uint32>(Var->GetFlags()) & ECVF_SetByMask;
		const uint32 By = FMath::Max(Was, static_cast<uint32>(ECVF_SetByCode));
		Var->Set(Value, static_cast<EConsoleVariableFlags>(By));
		return FMath::IsNearlyEqual(Var->GetFloat(), static_cast<float>(Value));
	}

	/** The chassis rising under each lift (Ramms.Curb.RiseEarly 0) for the
	 *  tests of what the executor does when a landing is late or a lift
	 *  stalls under a rising chassis; restored after. */
	struct FScopedRiseEarlyOff
	{
		IConsoleVariable* Var = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.RiseEarly"));
		int32			  Was = 1;
		FScopedRiseEarlyOff()
		{
			if (Var)
			{
				Was = Var->GetInt();
				SetTestCVar(Var, 0);
			}
		}
		~FScopedRiseEarlyOff()
		{
			if (Var)
			{
				SetTestCVar(Var, Was);
			}
		}
	};
	/** A float console variable set for a scope (by code), restored after. */
	struct FScopedCVarFloat
	{
		IConsoleVariable* Var = nullptr;
		float			  Was = 0.0f;
		bool			  bSet = false;
		FScopedCVarFloat(const TCHAR* Name, float Value)
			: Var(IConsoleManager::Get().FindConsoleVariable(Name))
		{
			if (Var)
			{
				Was = Var->GetFloat();
				bSet = SetTestCVar(Var, Value);
			}
		}
		~FScopedCVarFloat()
		{
			SetTestCVar(Var, Was);
		}
	};
	/** An int console variable set for a scope (by code), restored after. */
	struct FScopedCVarInt
	{
		IConsoleVariable* Var = nullptr;
		int32			  Was = 0;
		bool			  bSet = false;
		FScopedCVarInt(const TCHAR* Name, int32 Value)
			: Var(IConsoleManager::Get().FindConsoleVariable(Name))
		{
			if (Var)
			{
				Was = Var->GetInt();
				bSet = SetTestCVar(Var, Value);
			}
		}
		~FScopedCVarInt()
		{
			if (Var)
			{
				SetTestCVar(Var, Was);
			}
		}
	};
	/** The near edge this far ahead of the chassis origin, along +X. */
	constexpr double PlanEdgeCm = 120.0;

	/** A made-up parallelogram 4-bar whose wheel swings on a 21 cm arm about
	 *  a rocker pivot 24 cm fore (Sign +1) or aft (-1) of the middle: the wheel
	 *  45 cm out at mid height, -15 .. +12 cm high over +-0.7 rad of crank. */
	FRamms4BarLegSpec PlanCornerLeg(double Sign)
	{
		FRamms4BarLegSpec Spec;
		Spec.CrankMotor = TEXT("test_crank");
		Spec.CrankPivot = FVector2D(24.0 * Sign, 6.0);
		Spec.CrankArm = FVector2D(15.0 * Sign, 0.0);
		Spec.CrankAngleSign = static_cast<float>(Sign);
		Spec.CouplerLength = 6.0f;
		Spec.RockerPivot = FVector2D(24.0 * Sign, 0.0);
		Spec.RockerPin = FVector2D(15.0 * Sign, 0.0);
		Spec.RockerAngleSign = static_cast<float>(Sign);
		Spec.WheelOnRocker = FVector2D(21.0 * Sign, -2.0);
		Spec.WheelOffset = FVector2D::ZeroVector;
		Spec.CrankRange = FVector2D(-0.7, 0.7);
		Spec.RockerRange = FVector2D(-1.2, 1.2);
		return Spec;
	}

	/** The made-up centre 5-bar's reach: a dome, 14 cm high and 15 cm low at
	 *  its middle, closing in by x^2 / 80 either side. */
	bool PlanCentreReach(double X, double Z)
	{
		return FMath::Abs(X) <= 26.0 && Z <= 14.0 - X * X / 80.0 && Z >= -15.0 + X * X / 80.0;
	}

	/** The robot, standing level on flat ground PlanStandCm under its chassis
	 *  origin at the world origin, heading +X, every wheel down. */
	RammsCurb::FPlannerInput PlanRobot()
	{
		RammsCurb::FPlannerInput In;
		RammsCurb::FRobotModel&	 M = In.Model;
		M.CenterOfMass = FVector(0.0, 0.0, 12.0);
		M.MassKg = 100.0;
		M.BellyHalfExtent = FVector2D(36.0, 17.0);
		M.BellyUndersideCm = 2.5;
		In.Tuning = FRammsCurbTuning();
		for (int32 i = 0; i < 6; ++i)
		{
			const bool			  bCentre = i == PlanCL || i == PlanCR;
			const double		  Y = (i % 2 == 0 ? -1.0 : 1.0) * (bCentre ? PlanCentreY : PlanCornerY);
			RammsCurb::FModelLeg& L = M.Legs.AddDefaulted_GetRef();
			L.Kind = bCentre ? ERammsCurbLegKind::FiveBar : ERammsCurbLegKind::FourBar;
			L.Axle = i < 2 ? ERammsCurbAxle::Front : (i < 4 ? ERammsCurbAxle::Center : ERammsCurbAxle::Rear);
			L.Y = Y;
			L.RadiusCm = PlanRadius;
			L.ContactWidthCm = 6.0;
			L.MovingMassKg = bCentre ? 7.0 : 6.0;
			L.RollDirection = FVector2D(1.0, 0.0);
			RammsCurb::FPlannerLeg& P = In.Legs.AddDefaulted_GetRef();
			P.Name = PlanLegName[i];
			P.TyreWidthCm = 6.0;
			P.PreloadCm = In.Tuning.PlantPreload + (bCentre ? In.Tuning.MainWheelPreload : 0.0f);
			const double Z = PlanRadius - P.PreloadCm - PlanStandCm;
			if (bCentre)
			{
				L.ZeroPose = FVector2D(0.0, -3.0);
				P.Grid.Build([](double X, double Zc) { return PlanCentreReach(X, Zc); }, FVector2D(-30.0, 30.0), FVector2D(-20.0, 20.0));
				P.Measured = FVector2D(0.0, Z);
			}
			else
			{
				L.FourBar.Build(PlanCornerLeg(i < 2 ? 1.0 : -1.0));
				L.ZeroPose = FVector2D(L.FourBar.XAt(-2.0), -2.0);
				P.Measured = FVector2D(L.FourBar.XAt(Z), Z);
			}
		}
		In.Origin = FVector2D::ZeroVector;
		In.OriginZ = PlanStandCm;
		In.Heading = FVector2D(1.0, 0.0);
		In.EntrySpeedCmS = 0.0;
		return In;
	}

	/** Two planes and an edge: the near one through the world origin at height
	 *  0 sloping NearGrad, the far one Step above it at the edge, sloping
	 *  FarGrad; the edge PlanEdgeCm ahead on the robot's path, its normal
	 *  ApproachDeg off the heading (positive: the +Y wheels meet it first). */
	FRammsCurbTerrain PlanTerrain(double Step, double ApproachDeg, const FVector2D& NearGrad = FVector2D::ZeroVector,
		const FVector2D& FarGrad = FVector2D::ZeroVector)
	{
		FRammsCurbTerrain T;
		T.bValid = true;
		const double A = FMath::DegreesToRadians(ApproachDeg);
		T.EdgeNormal = FVector2D(FMath::Cos(A), FMath::Sin(A));
		T.EdgeDirection = FVector2D(-T.EdgeNormal.Y, T.EdgeNormal.X);
		T.ApproachAngleDeg = static_cast<float>(ApproachDeg);
		T.Near.Origin = FVector::ZeroVector;
		T.Near.Gradient = NearGrad;
		const FVector2D E(PlanEdgeCm, 0.0);
		T.EdgePoint = FVector(E.X, E.Y, T.Near.HeightAt(E));
		T.Far.Origin = FVector(E.X, E.Y, T.Near.HeightAt(E) + Step);
		T.Far.Gradient = FarGrad;
		T.StepHeightCm = static_cast<float>(Step);
		T.StepHeightRangeCm = FVector2D(Step, Step);
		T.FarDepthCm = 300.0f;
		return T;
	}

	/** The robot on Terrain, its legs standing on the near plane under them. */
	RammsCurb::FPlannerInput PlanOn(const FRammsCurbTerrain& Terrain)
	{
		RammsCurb::FPlannerInput In = PlanRobot();
		In.Terrain = Terrain;
		// Stand each leg on the plane under its wheel, the chassis level.
		for (int32 i = 0; i < 6; ++i)
		{
			RammsCurb::FPlannerLeg& P = In.Legs[i];
			const FVector2D			XY(P.Measured.X, In.Model.Legs[i].Y);
			const double			Z = Terrain.Near.HeightAt(XY) + PlanRadius - P.PreloadCm - PlanStandCm;
			P.Measured.Y = Z;
			if (In.Model.Legs[i].Kind == ERammsCurbLegKind::FourBar)
			{
				P.Measured.X = In.Model.Legs[i].FourBar.XAt(Z);
			}
		}
		In.OriginZ = PlanStandCm;
		return In;
	}

	/** A curb-like test terrain on the made-up robot: the climb (bUp) onto a
	 *  sidewalk 15.24 cm (6 in) up, or the descent off one. Square or Oblique30
	 *  / ObliqueNeg30 (the edge 30 deg off square, the +Y / -Y wheels first) on
	 *  flat ground; else square on with one 6 deg grade: RoadFalls (the road
	 *  falling towards the curb, a gutter), RoadRises (rising towards it),
	 *  StreetGrade (along the curb, under every surface), SidewalkRises (the
	 *  sidewalk rising away from the road), SidewalkTwisted (the sidewalk's own
	 *  grade along the curb). */
	FRammsCurbTerrain PlanScenario(const FString& Id, bool bUp)
	{
		const double	A = Id == TEXT("ObliqueNeg30") ? -30.0 : (Id == TEXT("Oblique30") ? 30.0 : 0.0);
		const FVector2D Nrm(FMath::Cos(FMath::DegreesToRadians(A)), FMath::Sin(FMath::DegreesToRadians(A)));
		const FVector2D Edge(-Nrm.Y, Nrm.X);
		const double	Six = FMath::Tan(FMath::DegreesToRadians(6.0));
		FVector2D		NearG = FVector2D::ZeroVector, FarG = FVector2D::ZeroVector;
		if (Id == TEXT("RoadFalls"))
		{
			// The roads fall towards the curb on either side.
			(bUp ? NearG : FarG) = Nrm * (bUp ? -Six : Six);
		}
		else if (Id == TEXT("RoadRises"))
		{
			// The roads rise towards the curb on either side.
			(bUp ? NearG : FarG) = Nrm * (bUp ? Six : -Six);
		}
		else if (Id == TEXT("StreetGrade"))
		{
			// A grade along the curb, under every surface.
			NearG = FarG = Edge * Six;
		}
		else if (Id == TEXT("SidewalkRises"))
		{
			// The sidewalk rising away from the road.
			(bUp ? FarG : NearG) = Nrm * Six;
		}
		else if (Id == TEXT("SidewalkTwisted"))
		{
			// The sidewalk's own grade along the curb.
			(bUp ? FarG : NearG) = Edge * Six;
		}
		return PlanTerrain(bUp ? 15.24 : -15.24, A, NearG, FarG);
	}

	/** A plan's query at a sample: its sets off the ground and on the far side,
	 *  the centre wheels' fore/aft, its attitude. */
	RammsCurb::FInstantQuery PlanQueryAt(const RammsCurb::FCurbSchedule& S, const RammsCurb::FScheduleSample& Sm)
	{
		RammsCurb::FInstantQuery Q;
		Q.S = Sm.S;
		Q.PitchDeg = Sm.PitchDeg;
		Q.RollDeg = Sm.RollDeg;
		Q.Airborne = Sm.AirborneMask;
		for (int32 i = 0; i < S.Wheels.Num(); ++i)
		{
			if (!((Sm.AirborneMask >> i) & 1u) && Sm.S >= S.Wheels[i].SLoaded)
			{
				Q.OnFar |= 1u << i;
			}
			// Off the ground from its touchdown until loaded (a sample stands for
			// half a sample either side): touching down.
			if (((Sm.AirborneMask >> i) & 1u) && Sm.S + 0.5 * S.SampleCm >= S.Wheels[i].SDown)
			{
				Q.Touching |= 1u << i;
			}
		}
		Q.X[PlanCL] = Sm.X[0];
		Q.X[PlanCR] = Sm.X[1];
		// A planned seat is held where the plan has it; otherwise each instant
		// chooses, as the planner's did.
		if (S.bSeatPlanned)
		{
			Q.SeatX = Sm.SeatX;
		}
		return Q;
	}

	/** A sample's wheels off the ground for the gait: its airborne set less
	 *  the centre wheels down, not yet loaded, its plan has carry for their
	 *  rear's lift (FWheelPlan::TouchSufficesMask). */
	uint32 GaitAirborne(const RammsCurb::FPlanModel& M, const RammsCurb::FCurbSchedule& S, const RammsCurb::FScheduleSample& Sm)
	{
		RammsCurb::FInstantQuery Q;
		Q.Airborne = Sm.AirborneMask;
		RammsCurb::CarryTouchingCentres(M, Q, S.CarriedAt(Sm.S, Sm.AirborneMask));
		return Q.Airborne;
	}

	/** Every sample from the level-in on, as the planner says it verified it:
	 *  re-evaluated with the per-instant model at the planned height. */
	void PlanCheckSamples(FAutomationTestBase& Test, const RammsCurb::FPlannerInput& In, const RammsCurb::FCurbSchedule& S,
		const TCHAR* What)
	{
		RammsCurb::FPlannerInput At = In;
		RammsCurb::AtPlanOrigin(At, S);
		const RammsCurb::FPlanModel M(At);
		const FRammsCurbTuning&		T = In.Tuning;
		int32						Bad = 0;
		for (const RammsCurb::FScheduleSample& Sm : S.Samples)
		{
			if (Sm.bApproach)
			{
				continue;
			}
			RammsCurb::FInstantQuery Q = PlanQueryAt(S, Sm);
			RammsCurb::CarryTouchingCentres(M, Q, S.CarriedAt(Sm.S, Q.Airborne));
			const RammsCurb::FInstantResult R = M.Evaluate(Q, Sm.B, true);
			FString							Why;
			if (!R.bReach)
			{
				Why += TEXT(" a leg cannot reach;");
			}
			if (R.Margin < T.MinStabilityMargin - 1e-6)
			{
				Why += FString::Printf(TEXT(" margin %.3f;"), R.Margin);
			}
			if (!FMath::IsNearlyEqual(R.Margin, Sm.Margin, 1e-6))
			{
				Why += FString::Printf(TEXT(" margin %.4f against the planned %.4f;"), R.Margin, Sm.Margin);
			}
			if (Sm.B < R.Lo - 1e-6 || Sm.B > R.Hi + 1e-6)
			{
				Why += FString::Printf(TEXT(" chassis %.2f outside %.2f..%.2f;"), Sm.B, R.Lo, R.Hi);
			}
			if (Sm.BHi - Sm.BLo < T.MinCorridorCm - 1e-6)
			{
				Why += FString::Printf(TEXT(" corridor %.2f;"), Sm.BHi - Sm.BLo);
			}
			for (int32 i = 0; i < S.Wheels.Num(); ++i)
			{
				const RammsCurb::FWheelPlan& W = S.Wheels[i];
				const double				 D = M.DistancePast(i, Sm.S, R.LegX[i]);
				if (!((Sm.AirborneMask >> i) & 1u) && D > W.DUp + 1e-6 && D < W.DDown - 1e-6)
				{
					Why += FString::Printf(TEXT(" %s on the ground in its window (%.1f);"), PlanLegName[i], D);
				}
			}
			if (RammsCurb::IsForbiddenSet(In.Model, GaitAirborne(M, S, Sm), In.Terrain.StepHeightCm >= 0.0f))
			{
				Why += FString::Printf(TEXT(" forbidden set %x;"), Sm.AirborneMask);
			}
			if (!Why.IsEmpty() && Bad++ < 5)
			{
				Test.AddError(FString::Printf(TEXT("%s at %.0f cm:%s"), What, Sm.S, *Why));
			}
		}
		Test.TestEqual(FString::Printf(TEXT("%s: samples that fail re-evaluation"), What), Bad, 0);
	}

	/** The rate limits, between samples in time at the planned speed (each
	 *  sample-to-sample step taken at its mean speed, as the planner times it;
	 *  the walks, as the planner bounds them, at the faster end's). The tilt
	 *  everywhere, to the limits themselves (its S-curves are exact in time);
	 *  the chassis and the walks from the level-in on, but over a planned
	 *  stop's dwell (a re-pose at rest, through which the tilt holds). */
	void PlanCheckRates(FAutomationTestBase& Test, const RammsCurb::FPlannerInput& In, const RammsCurb::FCurbSchedule& S,
		const TCHAR* What)
	{
		const FRammsCurbTuning& T = In.Tuning;
		const double			Floor = T.MinSpeedFraction * T.DriveSpeed;
		int32					Bad = 0;
		FVector2D				LastRate = FVector2D::ZeroVector;
		double					LastDt = 0.0;
		for (int32 k = 1; k < S.Samples.Num(); ++k)
		{
			const RammsCurb::FScheduleSample& A = S.Samples[k - 1];
			const RammsCurb::FScheduleSample& B = S.Samples[k];
			const double					  V = FMath::Max(0.5, FMath::Max(A.V, B.V));
			const double					  Dt = S.SampleCm / V;
			const double					  DtMean = S.SampleCm / FMath::Max(0.5, 0.5 * (A.V + B.V));
			FString							  Why;
			// The base's turn, pitch and roll together.
			const FVector2D Rate((B.PitchDeg - A.PitchDeg) / DtMean, (B.RollDeg - A.RollDeg) / DtMean);
			if (Rate.Size() > T.TiltRateDegPerSec * (1.0 + 1e-6) + 1e-6)
			{
				Why += FString::Printf(TEXT(" tilt rate %+.3f / %+.3f deg/s;"), Rate.X, Rate.Y);
			}
			// The rate's change between steps, over the time between their
			// middles.
			const double Accel = LastDt > 0.0 ? ((Rate - LastRate) / (0.5 * (DtMean + LastDt))).Size() : 0.0;
			if (Accel > T.TiltAccelDegPerSec2 * (1.0 + 1e-6) + 1e-6)
			{
				Why += FString::Printf(TEXT(" tilt acceleration %.3f deg/s^2;"), Accel);
			}
			if ((A.bStop || B.bStop) && Rate.Size() > 1e-9)
			{
				Why += TEXT(" tilt changing through a planned stop;");
			}
			LastRate = Rate;
			LastDt = DtMean;
			if (!A.bApproach && !A.bStop)
			{
				if (FMath::Abs(B.B - A.B) > T.BaseHeightSpeed * Dt + 1e-6)
				{
					Why += FString::Printf(TEXT(" chassis %.2f cm/s;"), FMath::Abs(B.B - A.B) / Dt);
				}
				const bool bNearRest = FMath::Min(A.V, B.V) < 0.5 * Floor && S.PlannedStops > 0;
				for (int32 Side = 0; Side < 2; ++Side)
				{
					const int32	 Leg = Side == 0 ? PlanCL : PlanCR;
					const double Dx = B.X[Side] - A.X[Side];
					const bool	 bAir = ((A.AirborneMask >> Leg) & 1u) && ((B.AirborneMask >> Leg) & 1u);
					// (A planted wheel's aft walk within the planner's own rule: up a
					// curb with the hand-off it may stand still on the ground.)
					const double AftMost = bAir || bNearRest
						? T.CenterShiftSpeed * Dt
						: FMath::Min(T.CenterShiftSpeed * Dt, RammsCurb::MaxAftWalkPerCmNow(In.Terrain.StepHeightCm >= 0.0f, In.Model) * S.SampleCm);
					if (Dx > T.CenterShiftSpeed * Dt + 1e-6 || -Dx > AftMost + 1e-6)
					{
						Why += FString::Printf(TEXT(" %s walks %.2f cm in %.3f s;"), PlanLegName[Leg], Dx, Dt);
					}
				}
			}
			if (!Why.IsEmpty() && Bad++ < 5)
			{
				Test.AddError(FString::Printf(TEXT("%s at %.0f cm:%s"), What, B.S, *Why));
			}
		}
		Test.TestEqual(FString::Printf(TEXT("%s: samples over a rate limit"), What), Bad, 0);
	}

	/** Each wheel's crossing in order: lift, clear, land, down, loaded. */
	void PlanCheckWheels(FAutomationTestBase& Test, const RammsCurb::FCurbSchedule& S, const TCHAR* What)
	{
		for (int32 i = 0; i < S.Wheels.Num(); ++i)
		{
			const RammsCurb::FWheelPlan& W = S.Wheels[i];
			Test.TestTrue(FString::Printf(TEXT("%s: %s lifts (%.1f), is clear (%.1f), lands (%.1f), is down (%.1f) and loaded (%.1f) in order"),
							  What, PlanLegName[i], W.SLiftStart, W.SClear, W.SLand, W.SDown, W.SLoaded),
				W.SLiftStart <= W.SClear && W.SClear < W.SLand && W.SLand <= W.SDown && W.SDown <= W.SLoaded);
		}
	}

	FString PlanDump(const RammsCurb::FCurbSchedule& S)
	{
		FString Out = FString::Printf(TEXT("class %s: %s\n"), RammsCurb::PlanClassName(S.Class), *S.Summary);
		for (const FString& L : S.Lines)
		{
			Out += L + TEXT("\n");
		}
		return Out;
	}

	/** The plan, with its lines as test info. */
	RammsCurb::FCurbSchedule PlanAndLog(FAutomationTestBase& Test, const RammsCurb::FPlannerInput& In, const TCHAR* What)
	{
		RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		Test.AddInfo(FString::Printf(TEXT("%s: %s"), What, *PlanDump(S)));
		return S;
	}

	/** The highest centre-wheel fore/aft (each side) while both front corners
	 *  are off the ground; -inf where they never are together. */
	FVector2D PlanCentresWithFrontsUp(const RammsCurb::FCurbSchedule& S)
	{
		FVector2D Most(-TNumericLimits<double>::Max(), -TNumericLimits<double>::Max());
		for (const RammsCurb::FScheduleSample& Sm : S.Samples)
		{
			if (!Sm.bApproach && ((Sm.AirborneMask >> PlanFL) & 1u) && ((Sm.AirborneMask >> PlanFR) & 1u))
			{
				Most.X = FMath::Max(Most.X, Sm.X[0]);
				Most.Y = FMath::Max(Most.Y, Sm.X[1]);
			}
		}
		return Most;
	}
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerFlatSquareUp,
	"Ramms.Curb.Planner.FlatSquareUp",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerFlatSquareUp::RunTest(const FString& Parameters)
{
	// The made-up legs are what the tests take them for.
	RammsCurb::FFourBarTable Front, Rear;
	TestTrue(TEXT("front 4-bar builds"), Front.Build(PlanCornerLeg(1.0)));
	TestTrue(TEXT("rear 4-bar builds"), Rear.Build(PlanCornerLeg(-1.0)));
	TestTrue(TEXT("front reaches -14..11"), Front.HeightRange().X < -14.0 && Front.HeightRange().Y > 11.0);
	TestTrue(TEXT("rear mirrors front"), FMath::IsNearlyEqual(Front.XAt(-2.0), -Rear.XAt(-2.0), 1e-6));

	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up"));
	TestEqual(TEXT("planned level"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("level")));
	TestTrue(TEXT("at or above the floor"), S.VFloor >= In.Tuning.MinSpeedFraction * In.Tuning.DriveSpeed - 1e-6);
	TestTrue(TEXT("margin at least MinStabilityMargin"), S.MinMargin >= In.Tuning.MinStabilityMargin - 1e-6);
	TestTrue(TEXT("corridor at least MinCorridorCm"), S.NarrowestCorridorCm >= In.Tuning.MinCorridorCm - 1e-6);
	TestEqual(TEXT("no tilt"), S.PlannedMaxTiltDeg, 0.0);
	TestEqual(TEXT("no planned stop"), S.PlannedStops, 0);
	PlanCheckWheels(*this, S, TEXT("Square up"));
	// Front, then centre, then rear, both sides together (square on).
	TestTrue(TEXT("the front corners clear before the centre wheels, they before the rears"),
		S.Wheels[PlanFL].SClear < S.Wheels[PlanCL].SClear && S.Wheels[PlanCL].SClear < S.Wheels[PlanRL].SClear
			&& S.Wheels[PlanFR].SClear < S.Wheels[PlanCR].SClear && S.Wheels[PlanCR].SClear < S.Wheels[PlanRR].SClear);
	TestTrue(TEXT("square on, the two sides together"), FMath::Abs(S.Wheels[PlanFL].SClear - S.Wheels[PlanFR].SClear) <= 1.0);
	PlanCheckSamples(*this, In, S, TEXT("Square up"));
	PlanCheckRates(*this, In, S, TEXT("Square up"));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerFlatSquareDown,
	"Ramms.Curb.Planner.FlatSquareDown",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerFlatSquareDown::RunTest(const FString& Parameters)
{
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), false));
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square down"));
	TestEqual(TEXT("planned level"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("level")));
	TestTrue(TEXT("at or above the floor"), S.VFloor >= In.Tuning.MinSpeedFraction * In.Tuning.DriveSpeed - 1e-6);
	PlanCheckWheels(*this, S, TEXT("Square down"));
	// Descending, a wheel lifts off the high side just short of the lip and
	// lands a radius and DropClearance past it: its window is the lip's.
	const RammsCurb::FWheelPlan& F = S.Wheels[PlanFL];
	TestNearlyEqual(TEXT("descending, a wheel's window opens EdgeMargin short of the lip"), F.DUp, -static_cast<double>(In.Tuning.EdgeMargin),
		1e-6);
	TestNearlyEqual(TEXT("and closes DropClearance plus its radius past it"), F.DDown, In.Tuning.DropClearance + PlanRadius, 1e-6);
	PlanCheckSamples(*this, In, S, TEXT("Square down"));
	PlanCheckRates(*this, In, S, TEXT("Square down"));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerAngle30,
	"Ramms.Curb.Planner.Angle30",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerAngle30::RunTest(const FString& Parameters)
{
	for (const bool bNeg : { false, true })
	{
		const TCHAR*				   Id = bNeg ? TEXT("ObliqueNeg30") : TEXT("Oblique30");
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, Id);
		TestEqual(FString::Printf(TEXT("%s: planned level"), Id), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("level")));
		TestTrue(FString::Printf(TEXT("%s: at or above the floor"), Id), S.VFloor >= In.Tuning.MinSpeedFraction * In.Tuning.DriveSpeed - 1e-6);
		PlanCheckWheels(*this, S, Id);
		// The side whose wheels meet the edge first leads on every axle: +Y at
		// +30 deg, -Y at -30.
		const int32 Pairs[3][2] = { { PlanFL, PlanFR }, { PlanCL, PlanCR }, { PlanRL, PlanRR } };
		for (const auto& Pair : Pairs)
		{
			const int32 First = bNeg ? Pair[0] : Pair[1], Second = bNeg ? Pair[1] : Pair[0];
			TestTrue(FString::Printf(TEXT("%s: %s crosses before %s"), Id, PlanLegName[First], PlanLegName[Second]),
				S.Wheels[First].SClear < S.Wheels[Second].SClear - 10.0);
		}
		// Each wheel's window from its own axle: (w_t / 2) |sin 30| = 1.5 cm wider
		// on the far side, and R cos 30 + 1.5 on the near one.
		const RammsCurb::FWheelPlan& W = S.Wheels[PlanFR];
		TestNearlyEqual(FString::Printf(TEXT("%s: lambda"), Id), W.Lambda, 1.5, 1e-6);
		TestNearlyEqual(FString::Printf(TEXT("%s: eps"), Id), W.Eps, PlanRadius * FMath::Cos(FMath::DegreesToRadians(30.0)) + 1.5, 1e-6);
		PlanCheckSamples(*this, In, S, Id);
		PlanCheckRates(*this, In, S, Id);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerAngleNeg30,
	"Ramms.Curb.Planner.AngleNeg30",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerAngleNeg30::RunTest(const FString& Parameters)
{
	// A -30 deg plan is the +30 deg one mirrored: the same timing, sides
	// swapped.
	const RammsCurb::FCurbSchedule P = RammsCurb::PlanCrossing(PlanOn(PlanScenario(TEXT("Oblique30"), true)));
	const RammsCurb::FCurbSchedule N = RammsCurb::PlanCrossing(PlanOn(PlanScenario(TEXT("ObliqueNeg30"), true)));
	TestEqual(TEXT("both level"), FString(RammsCurb::PlanClassName(N.Class)), FString(RammsCurb::PlanClassName(P.Class)));
	const int32 Mirror[6] = { PlanFR, PlanFL, PlanCR, PlanCL, PlanRR, PlanRL };
	for (int32 i = 0; i < 6; ++i)
	{
		TestNearlyEqual(FString::Printf(TEXT("%s's window entry mirrors"), PlanLegName[i]), N.Wheels[i].SClear, P.Wheels[Mirror[i]].SClear,
			1.0);
		TestNearlyEqual(FString::Printf(TEXT("%s's landing mirrors"), PlanLegName[i]), N.Wheels[i].SLand, P.Wheels[Mirror[i]].SLand, 1.0);
	}
	TestNearlyEqual(TEXT("the same floor"), N.VFloor, P.VFloor, 1.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerNoForbiddenSets,
	"Ramms.Curb.Planner.NoForbiddenSets",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerNoForbiddenSets::RunTest(const FString& Parameters)
{
	// The forbidden sets are the model's, not a table: standing still on
	// flat ground, a same-side corner and centre, both fronts and a centre, a
	// centre and both rears leave the robot under the margin, every single
	// wheel and the centre pair do not ...
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FPlanModel	   M(In);
	auto						   Margin = [&](uint32 Up) {
		  RammsCurb::FInstantQuery Q;
		  Q.S = 0.0;
		  Q.Airborne = Up;
		  return M.Evaluate(Q, PlanStandCm).Margin;
	};
	const uint32 Forbidden[] = { (1u << PlanFL) | (1u << PlanCL), (1u << PlanFR) | (1u << PlanCR), (1u << PlanCL) | (1u << PlanRL),
		(1u << PlanCR) | (1u << PlanRR), (1u << PlanFL) | (1u << PlanFR) | (1u << PlanCL),
		(1u << PlanCL) | (1u << PlanRL) | (1u << PlanRR) };
	for (const uint32 Up : Forbidden)
	{
		TestTrue(FString::Printf(TEXT("set %x: the model forbids it (%.2f cm)"), Up, Margin(Up)), Margin(Up) < In.Tuning.MinStabilityMargin);
		TestTrue(FString::Printf(TEXT("set %x: so does IsForbiddenSet"), Up), RammsCurb::IsForbiddenSet(In.Model, Up, true));
	}
	for (int32 i = 0; i < 6; ++i)
	{
		TestTrue(FString::Printf(TEXT("%s alone is allowed (%.2f cm)"), PlanLegName[i], Margin(1u << i)),
			Margin(1u << i) >= In.Tuning.MinStabilityMargin);
	}
	TestTrue(TEXT("both centres are allowed"), Margin((1u << PlanCL) | (1u << PlanCR)) >= In.Tuning.MinStabilityMargin);
	// ... and no plan ever lifts one.
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("ObliqueNeg30") })
	{
		for (const bool bUp : { true, false })
		{
			const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(PlanOn(PlanScenario(Id, bUp)));
			int32						   Count = 0;
			for (const RammsCurb::FScheduleSample& Sm : S.Samples)
			{
				Count += !Sm.bApproach && RammsCurb::IsForbiddenSet(In.Model, Sm.AirborneMask, bUp);
			}
			TestEqual(FString::Printf(TEXT("%s %s: samples with a forbidden set up"), Id, bUp ? TEXT("up") : TEXT("down")), Count, 0);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerVerifyEveryCm,
	"Ramms.Curb.Planner.VerifyEveryCm",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerVerifyEveryCm::RunTest(const FString& Parameters)
{
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Oblique30"), false));
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Oblique30 down"));
	TestTrue(TEXT("planned"), S.IsValid());
	TestEqual(TEXT("one sample per cm"), S.SampleCm, 1.0);
	bool bSpaced = S.Samples.Num() > 100;
	for (int32 k = 0; k < S.Samples.Num(); ++k)
	{
		bSpaced = bSpaced && FMath::IsNearlyEqual(S.Samples[k].S, static_cast<double>(k), 1e-9);
	}
	TestTrue(TEXT("every sample 1 cm on from the last"), bSpaced);
	TestTrue(TEXT("past the last landing"), S.Samples.Last().S >= S.Wheels[PlanRL].SLoaded && S.Samples.Last().S >= S.Wheels[PlanRR].SLoaded);
	PlanCheckSamples(*this, In, S, TEXT("Oblique30 down"));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerFloorRespected,
	"Ramms.Curb.Planner.FloorRespected",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerFloorRespected::RunTest(const FString& Parameters)
{
	// A floor the crossing cannot keep, no tilt and no stop: refused, saying so.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.Tuning.MinSpeedFraction = 0.95f;
	In.Tuning.MaxPlannedTiltDeg = 0.0f;
	In.Tuning.bAllowPlannedStop = false;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, floor 95 %"));
	TestEqual(TEXT("refused"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("refused")));
	TestTrue(TEXT("naming the floor"), S.Summary.Contains(TEXT("floor")));
	// A slow crossing allowed: planned level, under that floor.
	In.Tuning.bAllowSlowCrossing = true;
	const RammsCurb::FCurbSchedule Slow = PlanAndLog(*this, In, TEXT("Square up, floor 95 %, slow allowed"));
	TestEqual(TEXT("planned level when allowed slow"), FString(RammsCurb::PlanClassName(Slow.Class)), FString(TEXT("level")));
	TestTrue(TEXT("and slower than that floor"), Slow.VFloor < 0.95 * In.Tuning.DriveSpeed);
	// Slow, never stopped: a cap that would bring it to rest is no plan (a stop
	// is planned, counted and said, or not made).
	bool bRisenSlow = false, bMoving = true;
	for (int32 k = 0; k + 1 < Slow.Samples.Num(); ++k)
	{
		bRisenSlow = bRisenSlow || Slow.Samples[k + 1].V <= Slow.Samples[k].V;
		bMoving = bMoving && (!bRisenSlow || Slow.Samples[k].bStop || Slow.Samples[k].V > RammsCurb::StopSpeedCmS);
	}
	TestTrue(FString::Printf(TEXT("never at rest but at a planned stop (floor %.2f cm/s, %d planned)"), Slow.VFloor, Slow.PlannedStops), bMoving);
	// The default floor holds every planned speed once risen.
	const RammsCurb::FPlannerInput D = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule P = RammsCurb::PlanCrossing(D);
	const double				   Floor = D.Tuning.MinSpeedFraction * D.Tuning.DriveSpeed;
	bool						   bRisen = false, bOk = true;
	for (int32 k = 0; k + 1 < P.Samples.Num(); ++k)
	{
		bRisen = bRisen || P.Samples[k + 1].V <= P.Samples[k].V;
		bOk = bOk && (!bRisen || P.Samples[k].V >= Floor - 1e-6);
	}
	TestTrue(TEXT("never under the floor once risen"), bOk);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerFloorHeadroom,
	"Ramms.Curb.Planner.FloorHeadroom",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerFloorHeadroom::RunTest(const FString& Parameters)
{
	// The planner keeps headroom over the floor where the crossing has it: of
	// level plans the one with the most floor up to Ramms.Curb.PreferFloor's
	// share of it (the walking knots tried on while the best is under that),
	// then the widest corridor, then the most margin -- never a lower floor,
	// nor a class worse, than the first level plan found gives, on every test
	// terrain both ways.
	IConsoleVariable* Prefer = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.PreferFloor"));
	if (!TestNotNull(TEXT("Ramms.Curb.PreferFloor"), Prefer))
	{
		return true;
	}
	const float PreferWas = Prefer->GetFloat();
	int32		Higher = 0;
	auto		Rank = [](RammsCurb::EPlanClass C) {
		   return C == RammsCurb::EPlanClass::Level ? 3 : (C == RammsCurb::EPlanClass::Tilt ? 2 : (C == RammsCurb::EPlanClass::PlannedStop ? 1 : 0));
	};
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("ObliqueNeg30"), TEXT("RoadFalls"), TEXT("SidewalkRises"), TEXT("SidewalkTwisted") })
	{
		for (const bool bUp : { true, false })
		{
			const FString				   What = FString::Printf(TEXT("%s %s"), Id, bUp ? TEXT("up") : TEXT("down"));
			const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
			SetTestCVar(Prefer, 0.0f);
			const RammsCurb::FCurbSchedule Before = RammsCurb::PlanCrossing(In);
			SetTestCVar(Prefer, PreferWas > 0.0f ? PreferWas : 1.3f);
			const RammsCurb::FCurbSchedule After = RammsCurb::PlanCrossing(In);
			TestTrue(FString::Printf(TEXT("%s: %s floor %.2f, then %s floor %.2f: no class worse"), *What, RammsCurb::PlanClassName(Before.Class),
						 Before.VFloor, RammsCurb::PlanClassName(After.Class), After.VFloor),
				Rank(After.Class) >= Rank(Before.Class));
			if (Before.Class == RammsCurb::EPlanClass::Level && After.Class == RammsCurb::EPlanClass::Level)
			{
				TestTrue(FString::Printf(TEXT("%s: level both, the floor no lower (%.2f, then %.2f)"), *What, Before.VFloor, After.VFloor),
					After.VFloor >= Before.VFloor - 0.05);
				Higher += After.VFloor > Before.VFloor + 0.25 ? 1 : 0;
				PlanCheckSamples(*this, In, After, *What);
			}
		}
	}
	SetTestCVar(Prefer, PreferWas);
	// Reported, not required: on this made-up robot the preference raises the
	// floor on none of these terrains (the count is 0), so nothing here would
	// fail were the planner to stop reading Ramms.Curb.PreferFloor. A terrain
	// on which it does raise the floor would let the count be required.
	AddInfo(FString::Printf(TEXT("a higher floor on %d of the level crossings"), Higher));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerAnchorPlanOrigin,
	"Ramms.Curb.Planner.AnchorPlanOrigin",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerAnchorPlanOrigin::RunTest(const FString& Parameters)
{
	// The plan's origin moved back along the heading, under a sample, so that
	// the travel from it to the edge is a whole number of samples and the
	// phase's share of one -- on a road falling towards the edge at an angle,
	// the origin's height following the near surface -- and left as it is with
	// no terrain, heading away from the edge, past it, or already so.
	const FRammsCurbTerrain Terrain = PlanScenario(TEXT("RoadFalls"), true);
	for (const double Phase : { 0.0, 0.25, 0.5 })
	{
		for (const double Start : { 0.0, 0.1, 0.37, 0.5, 0.93 })
		{
			RammsCurb::FPlannerInput In = PlanOn(Terrain);
			In.Origin = FVector2D(-Start, 0.0);
			In.OriginZ = PlanStandCm + Terrain.Near.HeightAt(In.Origin);
			const RammsCurb::FPlannerInput Was = In;
			const bool					   bMoved = RammsCurb::AnchorPlanOrigin(In, 1.0, Phase);
			const double				   ToEdge = -In.Terrain.DistancePastEdge(In.Origin);
			const double				   Whole = ToEdge - Phase;
			const double				   Back = FVector2D::DotProduct(Was.Origin - In.Origin, In.Heading);
			const FString				   What = FString::Printf(TEXT("phase %.2f, from %.2f cm back: %.4f cm to the edge, moved %.4f back"), Phase, Start, ToEdge, Back);
			TestTrue(What + TEXT(": the edge a whole number of samples and the phase on"), FMath::IsNearlyEqual(Whole, FMath::RoundToDouble(Whole), 1e-6));
			TestTrue(What + TEXT(": moved back under a sample, along the heading"), Back >= -1e-9 && Back < 1.0 && FMath::Abs(In.Origin.Y - Was.Origin.Y) < 1e-9);
			TestTrue(What + TEXT(": moved only where it was not so"), bMoved == (Back > 1e-9));
			TestEqual(What + TEXT(": the origin's height on the near surface"), In.OriginZ - Terrain.Near.HeightAt(In.Origin), PlanStandCm, 1e-6);
		}
	}
	RammsCurb::FPlannerInput Away = PlanOn(Terrain);
	Away.Origin = FVector2D(-0.3, 0.0);
	Away.Heading = FVector2D(-1.0, 0.0);
	TestFalse(TEXT("heading away from the edge: unchanged"), RammsCurb::AnchorPlanOrigin(Away, 1.0, 0.0));
	RammsCurb::FPlannerInput Past = PlanOn(Terrain);
	Past.Origin = FVector2D(PlanEdgeCm + 10.3, 0.0);
	TestFalse(TEXT("past the edge: unchanged"), RammsCurb::AnchorPlanOrigin(Past, 1.0, 0.0));
	RammsCurb::FPlannerInput None = PlanRobot();
	None.Origin = FVector2D(-0.3, 0.0);
	TestFalse(TEXT("no terrain: unchanged"), RammsCurb::AnchorPlanOrigin(None, 1.0, 0.0));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerStartShiftSamePlan,
	"Ramms.Curb.Planner.StartShiftSamePlan",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerStartShiftSamePlan::RunTest(const FString& Parameters)
{
	// A start a fraction of a sample further back draws the same plan: the
	// same class, and its tilt and floor within 0.05 -- its samples lie on the
	// terrain (two grids, Ramms.Curb.AnchorGrid 2), not on wherever the robot
	// stands. Planned from where it stands (AnchorGrid 0) the plans move with
	// the start: the test tells the two apart. (Without the rise from the
	// stance, Ramms.Curb.RiseFromStance: that ramps the chassis from where the
	// robot stands, so the start's own fraction of a sample shows in it.)
	FScopedCVarInt	  NoRise(TEXT("Ramms.Curb.RiseFromStance"), 0);
	IConsoleVariable* Grid = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.AnchorGrid"));
	if (!TestNotNull(TEXT("Ramms.Curb.AnchorGrid"), Grid))
	{
		return true;
	}
	const int32 GridWas = Grid->GetInt();
	int32		Moved[2] = { 0, 0 };
	for (const int32 Mode : { 2, 0 })
	{
		SetTestCVar(Grid, Mode);
		for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("RoadFalls"), TEXT("SidewalkRises") })
		{
			for (const bool bUp : { true, false })
			{
				RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
				In.Tuning.MaxPlannedTiltDeg = 6.0f;
				const RammsCurb::FCurbSchedule First = RammsCurb::PlanCrossing(In);
				for (int32 Tenth = 1; Tenth <= 9; ++Tenth)
				{
					RammsCurb::FPlannerInput Back = In;
					Back.Origin.X -= 0.1 * Tenth;
					Back.OriginZ += In.Terrain.Near.HeightAt(Back.Origin) - In.Terrain.Near.HeightAt(In.Origin);
					const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(Back);
					const bool					   bSame = S.Class == First.Class && FMath::Abs(S.PlannedMaxTiltDeg - First.PlannedMaxTiltDeg) <= 0.05
						&& FMath::Abs(S.VFloor - First.VFloor) <= 0.05;
					Moved[Mode == 2 ? 0 : 1] += bSame ? 0 : 1;
					if (Mode == 2)
					{
						TestTrue(FString::Printf(TEXT("%s %s, %.1f cm back: %s %.2f deg floor %.2f, against %s %.2f deg floor %.2f"), Id, bUp ? TEXT("up") : TEXT("down"),
									 0.1 * Tenth, RammsCurb::PlanClassName(S.Class), S.PlannedMaxTiltDeg, S.VFloor, RammsCurb::PlanClassName(First.Class),
									 First.PlannedMaxTiltDeg, First.VFloor),
							bSame);
					}
				}
			}
		}
	}
	SetTestCVar(Grid, GridWas);
	AddInfo(FString::Printf(TEXT("plans that moved with a start a fraction of a sample back: %d on the grids, %d from where the robot stands"), Moved[0],
		Moved[1]));
	TestTrue(TEXT("planned from where the robot stands, some plan moves with the start (the test tells the grids from that)"), Moved[1] > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerIsBetterPlan,
	"Ramms.Curb.Planner.IsBetterPlan",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerIsBetterPlan::RunTest(const FString& Parameters)
{
	// Of two plans of one crossing the planner's later stage ranks first --
	// level at its own speeds, level slowed, tilt, planned stops, refused --
	// then the less inclined (by over 0.05 deg), the fewer stops, the one
	// with its centre wheels held where its floor is at least
	// Ramms.Curb.CentreGroundHoldFloorShare of the other's, the higher floor
	// (by over 0.05 cm/s); a plan that does not say its stage ranks by its
	// class. Never both better than each other.
	using RammsCurb::EPlanClass;
	using RammsCurb::EPlanStage;
	auto Plan = [](EPlanClass Class, EPlanStage Stage, double Tilt, int32 Stops, double Floor) {
		RammsCurb::FCurbSchedule S;
		S.Class = Class;
		S.Stage = Stage;
		S.PlannedMaxTiltDeg = Tilt;
		S.PlannedStops = Stops;
		S.VFloor = Floor;
		return S;
	};
	const RammsCurb::FCurbSchedule Level = Plan(EPlanClass::Level, EPlanStage::Level, 0.0, 0, 9.0);
	const RammsCurb::FCurbSchedule LevelFaster = Plan(EPlanClass::Level, EPlanStage::Level, 0.0, 0, 12.0);
	const RammsCurb::FCurbSchedule LevelAlike = Plan(EPlanClass::Level, EPlanStage::Level, 0.0, 0, 12.04);
	const RammsCurb::FCurbSchedule Slowed = Plan(EPlanClass::Level, EPlanStage::LevelSlowed, 0.0, 0, 14.0);
	const RammsCurb::FCurbSchedule Tilt1 = Plan(EPlanClass::Tilt, EPlanStage::Tilt, 1.0, 0, 8.0);
	const RammsCurb::FCurbSchedule Tilt15 = Plan(EPlanClass::Tilt, EPlanStage::Tilt, 1.5, 0, 14.0);
	const RammsCurb::FCurbSchedule Tilt1Alike = Plan(EPlanClass::Tilt, EPlanStage::Tilt, 1.04, 0, 9.0);
	const RammsCurb::FCurbSchedule Stop1 = Plan(EPlanClass::PlannedStop, EPlanStage::Stops, 0.0, 1, 9.0);
	const RammsCurb::FCurbSchedule Stop2 = Plan(EPlanClass::PlannedStop, EPlanStage::Stops, 0.0, 2, 14.0);
	const RammsCurb::FCurbSchedule Refused = Plan(EPlanClass::Refused, EPlanStage::Refused, 0.0, 0, 0.0);
	const RammsCurb::FCurbSchedule TiltNoStage = Plan(EPlanClass::Tilt, EPlanStage::Refused, 0.5, 0, 9.0);
	const RammsCurb::FCurbSchedule LevelNoStage = Plan(EPlanClass::Level, EPlanStage::Refused, 0.0, 0, 9.0);
	// Held: its centre wheels standing on the ground (at the default share,
	// 0.9 of the other's floor kept).
	RammsCurb::FCurbSchedule HeldNear = Plan(EPlanClass::Level, EPlanStage::Level, 0.0, 0, 11.0);
	HeldNear.bCentresHeld = true;
	RammsCurb::FCurbSchedule HeldSlow = Plan(EPlanClass::Level, EPlanStage::Level, 0.0, 0, 10.0);
	HeldSlow.bCentresHeld = true;
	FScopedCVarFloat Share(TEXT("Ramms.Curb.CentreGroundHoldFloorShare"), 0.9f);
	struct FCase
	{
		const TCHAR*					What;
		const RammsCurb::FCurbSchedule& A;
		const RammsCurb::FCurbSchedule& B;
		bool							bABetter;
		bool							bBBetter;
	};
	const FCase Cases[] = {
		{ TEXT("level at its speeds over level slowed, whatever their floors"), Level, Slowed, true, false },
		{ TEXT("level slowed over tilted"), Slowed, Tilt1, true, false },
		{ TEXT("tilted over planned stops"), Tilt15, Stop1, true, false },
		{ TEXT("planned stops over refused"), Stop2, Refused, true, false },
		{ TEXT("the higher floor of two level plans"), LevelFaster, Level, true, false },
		{ TEXT("two level plans' floors within 0.05: neither"), LevelFaster, LevelAlike, false, false },
		{ TEXT("the less inclined of two tilted plans, whatever their floors"), Tilt1, Tilt15, true, false },
		{ TEXT("two tilts within 0.05: the higher floor"), Tilt1Alike, Tilt1, true, false },
		{ TEXT("the fewer stops, whatever their floors"), Stop1, Stop2, true, false },
		{ TEXT("two refusals: neither"), Refused, Refused, false, false },
		{ TEXT("no stage said: by class, level over tilted"), LevelNoStage, TiltNoStage, true, false },
		{ TEXT("no stage said: tilted under level slowed"), TiltNoStage, Slowed, false, true },
		{ TEXT("held over a faster unheld plan within the share"), HeldNear, LevelFaster, true, false },
		{ TEXT("held but under the share: the higher floor"), HeldSlow, LevelFaster, false, true },
		{ TEXT("a held level plan over one slowed: the stage first"), HeldNear, Slowed, true, false },
	};
	for (const FCase& C : Cases)
	{
		TestTrue(FString::Printf(TEXT("%s: the first better %s"), C.What, C.bABetter ? TEXT("yes") : TEXT("no")), RammsCurb::IsBetterPlan(C.A, C.B) == C.bABetter);
		TestTrue(FString::Printf(TEXT("%s: the second better %s"), C.What, C.bBBetter ? TEXT("yes") : TEXT("no")), RammsCurb::IsBetterPlan(C.B, C.A) == C.bBBetter);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerGridsKeepTheRule,
	"Ramms.Curb.Planner.GridsKeepTheRule",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerGridsKeepTheRule::RunTest(const FString& Parameters)
{
	// The two grids planned side by side, each stopping early where it cannot
	// be kept, keep the plan the rule gives on the two grids each planned to
	// the end on its own: the better of them (IsBetterPlan) -- on the move, and
	// at rest with Ramms.Curb.GridBudgetAtRest, of those not over their work
	// budget against the other's (OverGridBudget).
	// Standing, rolling on and rolling back (moving, no entry speed), on
	// every test terrain both ways, three times over (the threads' timing
	// differs; the plan kept may not); with the
	// default budget and with none to spare (Ramms.Curb.GridBudget 1,
	// GridBudgetWork 0: on the move the grid that worked more is not kept,
	// and stops as soon as it has worked more than the other's finished plan).
	IConsoleVariable* Grid = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.AnchorGrid"));
	IConsoleVariable* Phase = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.AnchorPhase"));
	IConsoleVariable* Share = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.GridBudget"));
	IConsoleVariable* Spare = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.GridBudgetWork"));
	IConsoleVariable* AtRest = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.GridBudgetAtRest"));
	if (!TestNotNull(TEXT("Ramms.Curb.AnchorGrid"), Grid) || !TestNotNull(TEXT("Ramms.Curb.AnchorPhase"), Phase)
		|| !TestNotNull(TEXT("Ramms.Curb.GridBudget"), Share) || !TestNotNull(TEXT("Ramms.Curb.GridBudgetWork"), Spare)
		|| !TestNotNull(TEXT("Ramms.Curb.GridBudgetAtRest"), AtRest))
	{
		return true;
	}
	const bool	bBudgetAtRest = AtRest->GetInt() != 0;
	const int32 GridWas = Grid->GetInt();
	const float PhaseWas = Phase->GetFloat();
	const float ShareWas = Share->GetFloat();
	const int32 SpareWas = Spare->GetInt();
	TestTrue(TEXT("no budget against nothing more"), !RammsCurb::OverGridBudget(0, 0));
	for (const int64 Theirs : { int64(0), int64(1000), int64(100000), int64(5000000) })
	{
		for (const int64 Mine : { int64(0), int64(1000), int64(100000), int64(5000000), int64(50000000) })
		{
			TestFalse(FString::Printf(TEXT("%lld and %lld: never both over"), static_cast<long long>(Mine), static_cast<long long>(Theirs)),
				RammsCurb::OverGridBudget(Mine, Theirs) && RammsCurb::OverGridBudget(Theirs, Mine));
		}
	}
	TestTrue(TEXT("ten times the other's work and more is over"), RammsCurb::OverGridBudget(10000000, 1000000));
	int32 Compared = 0, OverBudget = 0;
	for (const bool bTight : { false, true })
	{
		SetTestCVar(Share, bTight ? 1.0f : ShareWas);
		SetTestCVar(Spare, bTight ? 0 : SpareWas);
		for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("RoadFalls"), TEXT("RoadRises"), TEXT("SidewalkTwisted") })
		{
			for (const bool bUp : { true, false })
			{
				// Standing, rolling on, rolling back (no entry speed, but moving).
				for (const FVector2D Start : { FVector2D(0.0, 0.0), FVector2D(20.0, 1.0), FVector2D(0.0, 1.0) })
				{
					const double			 Entry = Start.X;
					const bool				 bMoving = Start.Y > 0.5;
					RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
					In.EntrySpeedCmS = Entry;
					In.bOnTheMove = bMoving;
					In.Tuning.MaxPlannedTiltDeg = 6.0f;
					// Each grid alone, to the end.
					SetTestCVar(Grid, 1);
					RammsCurb::FCurbSchedule Alone[2];
					for (int32 i = 0; i < 2; ++i)
					{
						SetTestCVar(Phase, i == 0 ? 0.0f : 0.5f);
						Alone[i] = RammsCurb::PlanCrossing(In);
					}
					SetTestCVar(Phase, PhaseWas);
					bool bKeepable[2];
					for (int32 i = 0; i < 2; ++i)
					{
						bKeepable[i] = Alone[i].IsValid()
							&& !((bMoving || Entry > RammsCurb::StopSpeedCmS || bBudgetAtRest) && Alone[1 - i].IsValid()
								&& RammsCurb::OverGridBudget(Alone[i].PlanWork, Alone[1 - i].PlanWork));
						OverBudget += Alone[i].IsValid() && !bKeepable[i] ? 1 : 0;
					}
					const int32						Keep = bKeepable[0] != bKeepable[1] ? (bKeepable[1] ? 1 : 0) : (RammsCurb::IsBetterPlan(Alone[1], Alone[0]) ? 1 : 0);
					const RammsCurb::FCurbSchedule& Want = Alone[Keep];
					SetTestCVar(Grid, 2);
					for (int32 Again = 0; Again < 3; ++Again)
					{
						const RammsCurb::FCurbSchedule Got = RammsCurb::PlanCrossing(In);
						const FString				   What = FString::Printf(TEXT("%s%s %s at %.0f cm/s%s (try %d): kept %s %.2f deg floor %.2f from %+.2f (work %lld), the rule %s %.2f deg floor "
																									"%.2f from %+.2f (work %lld / %lld)"),
							 bTight ? TEXT("no spare budget: ") : TEXT(""), Id, bUp ? TEXT("up") : TEXT("down"), Entry, bMoving ? TEXT(", moving") : TEXT(""), Again + 1, RammsCurb::PlanClassName(Got.Class),
											 Got.PlannedMaxTiltDeg, Got.VFloor, Got.Origin.X, static_cast<long long>(Got.PlanWork), RammsCurb::PlanClassName(Want.Class),
											 Want.PlannedMaxTiltDeg, Want.VFloor, Want.Origin.X, static_cast<long long>(Alone[0].PlanWork), static_cast<long long>(Alone[1].PlanWork));
						TestTrue(What, Got.Class == Want.Class && Got.Stage == Want.Stage && Got.PlannedMaxTiltDeg == Want.PlannedMaxTiltDeg && Got.VFloor == Want.VFloor && Got.PlannedStops == Want.PlannedStops && Got.Origin.Equals(Want.Origin, 1e-9) && Got.Samples.Num() == Want.Samples.Num());
						++Compared;
					}
				}
			}
		}
	}
	SetTestCVar(Grid, GridWas);
	SetTestCVar(Share, ShareWas);
	SetTestCVar(Spare, SpareWas);
	AddInfo(FString::Printf(TEXT("%d plans compared; %d grid plans over their budget"), Compared, OverBudget));
	TestTrue(FString::Printf(TEXT("with no budget to spare, some grid plan over it (%d)"), OverBudget), OverBudget > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerWalkingWidensGap,
	"Ramms.Curb.Planner.WalkingWidensGap",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerWalkingWidensGap::RunTest(const FString& Parameters)
{
	// Climbing square on, both front corners are up together: the robot stands
	// on its centre and rear wheels, the centre of mass over the centre pair --
	// only the centre wheels walking forward keeps it inside them.
	RammsCurb::FPlannerInput NoWalk = PlanOn(PlanScenario(TEXT("Square"), true));
	NoWalk.bTryKnots = NoWalk.bTrySearch = false;
	const RammsCurb::FCurbSchedule A = PlanAndLog(*this, NoWalk, TEXT("Square up, the centre wheels not walking"));
	TestNotEqual(TEXT("not level without walking"), FString(RammsCurb::PlanClassName(A.Class)), FString(TEXT("level")));
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule B = RammsCurb::PlanCrossing(In);
	TestEqual(TEXT("level walking"), FString(RammsCurb::PlanClassName(B.Class)), FString(TEXT("level")));
	const FVector2D Fwd = PlanCentresWithFrontsUp(B);
	TestTrue(FString::Printf(TEXT("the centre wheels forward with the front corners up (%.1f / %.1f cm)"), Fwd.X, Fwd.Y),
		Fwd.X >= 4.0 && Fwd.Y >= 4.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerDPFallbackFindsPlan,
	"Ramms.Curb.Planner.DPFallbackFindsPlan",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerDPFallbackFindsPlan::RunTest(const FString& Parameters)
{
	// With neither standing still nor the knots, the search over the centre
	// wheels' paths alone finds the level crossing.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.bTryNoWalk = In.bTryKnots = false;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, the search alone"));
	TestEqual(TEXT("level"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("level")));
	bool bSearch = false;
	for (const FString& L : S.Lines)
	{
		bSearch = bSearch || L.StartsWith(TEXT("centre wheels: search"));
	}
	TestTrue(TEXT("found by the search"), bSearch);
	const FVector2D Fwd = PlanCentresWithFrontsUp(S);
	TestTrue(FString::Printf(TEXT("forward with the front corners up (%.1f / %.1f cm)"), Fwd.X, Fwd.Y), Fwd.X >= 4.0 && Fwd.Y >= 4.0);
	PlanCheckSamples(*this, In, S, TEXT("the search's plan"));
	PlanCheckRates(*this, In, S, TEXT("the search's plan"));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerSpanTooLargeRefuses,
	"Ramms.Curb.Planner.SpanTooLargeRefuses",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerSpanTooLargeRefuses::RunTest(const FString& Parameters)
{
	// A step the legs cannot span at any attitude: refused, naming the leg or
	// the belly that binds and where.
	RammsCurb::FPlannerInput	   In = PlanOn(PlanTerrain(30.0, 0.0));
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("a 30 cm step"));
	TestEqual(TEXT("refused"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("refused")));
	TestTrue(TEXT("naming what binds"),
		S.Summary.Contains(TEXT("leg '")) || S.Summary.Contains(TEXT("belly")) || S.Summary.Contains(TEXT("inside its wheels")));
	TestTrue(TEXT("and where"), S.Summary.Contains(TEXT(" cm on (")));
	TestTrue(TEXT("and the tilt it would need"), S.Summary.Contains(TEXT("MaxPlannedTiltDeg")));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerLeastTiltMinimal,
	"Ramms.Curb.Planner.LeastTiltMinimal",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerLeastTiltMinimal::RunTest(const FString& Parameters)
{
	// Roads rising 6 deg into the curb: the front corner must swing high over
	// the edge while the rear corners stand on road far below -- no level
	// pose. The planner tilts the least that keeps one, held only over the
	// stretch that needs it, and comes back to level.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("RoadRises"), true));
	In.Tuning.MaxPlannedTiltDeg = 6.0f;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("RoadRises up"));
	TestEqual(TEXT("tilted"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("tilt")));
	if (S.Class != RammsCurb::EPlanClass::Tilt)
	{
		return true;
	}
	const double t = S.PlannedMaxTiltDeg;
	TestTrue(TEXT("within MaxPlannedTiltDeg"), t <= In.Tuning.MaxPlannedTiltDeg + 1e-6);
	{
		// A ring's (its inclination on the grid) or a square's (its larger axis
		// on the grid).
		FVector2D Most = FVector2D::ZeroVector;
		for (const RammsCurb::FScheduleSample& Sm : S.Samples)
		{
			Most = RammsCurb::InclinationDeg(Sm.PitchDeg, Sm.RollDeg) > RammsCurb::InclinationDeg(Most.X, Most.Y) ? FVector2D(Sm.PitchDeg, Sm.RollDeg) : Most;
		}
		auto OnGrid = [](double V) { return FMath::IsNearlyEqual(V / RammsCurb::TiltGridDeg, FMath::RoundToDouble(V / RammsCurb::TiltGridDeg), 1e-6); };
		TestTrue(FString::Printf(TEXT("its inclination (%.4f) or its larger axis (%+.4f/%+.4f) on the 0.25 deg grid"), t, Most.X, Most.Y),
			OnGrid(t) || OnGrid(FMath::Max(FMath::Abs(Most.X), FMath::Abs(Most.Y))));
	}
	TestEqual(TEXT("level again at the end"), S.Samples.Last().PitchDeg + FMath::Abs(S.Samples.Last().RollDeg), 0.0);
	TestEqual(TEXT("level at the start"), S.Samples[0].PitchDeg + FMath::Abs(S.Samples[0].RollDeg), 0.0);
	// Least: a quarter degree less inclination, in no direction on its ring,
	// keeps a pose at every held sample.
	RammsCurb::FPlannerInput At = In;
	RammsCurb::AtPlanOrigin(At, S);
	const RammsCurb::FPlanModel M(At);
	const double				Less = t - RammsCurb::TiltGridDeg;
	bool						bAnyHolds = false;
	{
		for (const FVector2D D : RammsCurb::TiltCandidates(Less, RammsCurb::TiltGridDeg))
		{
			if (bAnyHolds)
			{
				break;
			}
			bool bAll = true;
			for (const RammsCurb::FScheduleSample& Sm : S.Samples)
			{
				if (Sm.bApproach || RammsCurb::InclinationDeg(Sm.PitchDeg, Sm.RollDeg) < t - 1e-9)
				{
					continue;
				}
				RammsCurb::FInstantQuery Q = PlanQueryAt(S, Sm);
				Q.PitchDeg = D.X;
				Q.RollDeg = D.Y;
				const RammsCurb::FInstantResult R = M.Evaluate(Q, Sm.B);
				bool							bHere = R.Width() >= In.Tuning.MinCorridorCm && R.bReach && R.Margin >= In.Tuning.MinStabilityMargin;
				for (int32 p = 0; p <= 12 && !bHere && R.Width() >= In.Tuning.MinCorridorCm; ++p)
				{
					RammsCurb::FInstantResult Rp = R;
					M.PoseAt(Q, R.Lo + 0.25 + (FMath::Min(R.Hi, R.Lo + 60.0) - R.Lo - 0.5) * p / 12.0, Rp);
					bHere = Rp.bReach && Rp.Margin >= In.Tuning.MinStabilityMargin;
				}
				bAll = bAll && bHere;
				if (!bAll)
				{
					break;
				}
			}
			bAnyHolds = bAnyHolds || bAll;
		}
	}
	TestFalse(FString::Printf(TEXT("%.2f deg less than the planned %.2f keeps no pose over the held stretch"), RammsCurb::TiltGridDeg, t),
		bAnyHolds);
	PlanCheckSamples(*this, In, S, TEXT("RoadRises up"));
	PlanCheckRates(*this, In, S, TEXT("RoadRises up"));
	// At the default limit it is not allowed that much: refused, naming it.
	RammsCurb::FPlannerInput Tight = In;
	Tight.Tuning.MaxPlannedTiltDeg = static_cast<float>(FMath::Max(0.25, t - 0.5));
	Tight.Tuning.bAllowPlannedStop = false;
	const RammsCurb::FCurbSchedule R = RammsCurb::PlanCrossing(Tight);
	TestEqual(TEXT("over the limit: refused"), FString(RammsCurb::PlanClassName(R.Class)), FString(TEXT("refused")));
	TestTrue(TEXT("naming MaxPlannedTiltDeg"), R.Summary.Contains(TEXT("MaxPlannedTiltDeg")));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerInclinationBound,
	"Ramms.Curb.Planner.InclinationBound",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerInclinationBound::RunTest(const FString& Parameters)
{
	// The inclination is the angle the base's plane makes with the horizontal:
	// the chassis frame's up axis against the vertical, whichever way it leans.
	for (const FVector2D A : { FVector2D(3.0, 0.0), FVector2D(0.0, -2.5), FVector2D(3.5, 3.5), FVector2D(-4.0, 1.5) })
	{
		const RammsCurb::FChassisFrame F = RammsCurb::ChassisFrameFrom(FVector(0.6, 0.8, 0.0), FMath::DegreesToRadians(A.X), FMath::DegreesToRadians(A.Y),
			FVector::ZeroVector, FVector::ZeroVector);
		const double				   Up = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(F.Z.Z, -1.0, 1.0)));
		TestTrue(FString::Printf(TEXT("pitch %+.1f, roll %+.1f: inclined %.4f deg, the frame's up axis %.4f off the vertical"), A.X, A.Y,
					 RammsCurb::InclinationDeg(A.X, A.Y), Up),
			FMath::IsNearlyEqual(RammsCurb::InclinationDeg(A.X, A.Y), Up, 1e-6));
	}
	TestTrue(TEXT("3.5 deg of pitch and of roll is 4.94 deg of inclination"), FMath::IsNearlyEqual(RammsCurb::InclinationDeg(3.5, 3.5), 4.943, 1e-3));
	// The safety limit MaxTiltDeg is an inclination too: 9 deg of pitch and of
	// roll is past 12 (12.7 deg), 11.9 of pitch alone is not.
	TestTrue(TEXT("9 / 9 is past a 12 deg MaxTiltDeg"), RammsCurb::OverMaxTilt(9.0, 9.0, 12.0));
	TestFalse(TEXT("11.9 of pitch alone is not"), RammsCurb::OverMaxTilt(11.9, 0.0, 12.0));
	TestTrue(TEXT("12.1 of roll alone is"), RammsCurb::OverMaxTilt(0.0, -12.1, 12.0));

	// Roads rising 6 deg into a curb met 30 deg off square: the least tilt that
	// spans them leans the base along the edge's normal -- in pitch and roll at
	// once, so its inclination is more than either.
	const double			 Six = FMath::Tan(FMath::DegreesToRadians(6.0));
	const FVector2D			 Nrm(FMath::Cos(FMath::DegreesToRadians(30.0)), FMath::Sin(FMath::DegreesToRadians(30.0)));
	const FRammsCurbTerrain	 Terrain = PlanTerrain(15.24, 30.0, Nrm * Six, FVector2D::ZeroVector);
	RammsCurb::FPlannerInput In = PlanOn(Terrain);
	In.Tuning.MaxPlannedTiltDeg = 8.0f;
	In.Tuning.bAllowPlannedStop = false;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("roads rising into an oblique curb"));
	if (!TestEqual(TEXT("tilted"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("tilt"))))
	{
		return true;
	}
	double MaxIncl = 0.0, MaxAxis = 0.0, InclAt = 0.0;
	for (const RammsCurb::FScheduleSample& Sm : S.Samples)
	{
		const double Incl = RammsCurb::InclinationDeg(Sm.PitchDeg, Sm.RollDeg);
		MaxAxis = FMath::Max(MaxAxis, FMath::Max(FMath::Abs(Sm.PitchDeg), FMath::Abs(Sm.RollDeg)));
		if (Incl > MaxIncl)
		{
			MaxIncl = Incl;
			InclAt = Sm.S;
		}
	}
	TestNearlyEqual(TEXT("the plan's largest tilt is its largest inclination"), S.PlannedMaxTiltDeg, MaxIncl, 1e-9);
	TestTrue(FString::Printf(TEXT("inclined %.2f deg at most (at %.0f cm), within MaxPlannedTiltDeg"), MaxIncl, InclAt),
		MaxIncl <= In.Tuning.MaxPlannedTiltDeg + 1e-6);
	TestTrue(FString::Printf(TEXT("leaning in pitch and roll at once: inclined %.2f deg, its larger axis %.2f"), MaxIncl, MaxAxis), MaxIncl > MaxAxis + 0.1);
	PlanCheckSamples(*this, In, S, TEXT("oblique rising roads"));
	PlanCheckRates(*this, In, S, TEXT("oblique rising roads"));

	// The limit bounds the inclination, not each axis: under a limit the
	// plan's larger axis keeps within but its inclination does not, there is
	// no plan -- no tilt inclining the base less keeps a pose -- and the
	// refusal names MaxPlannedTiltDeg (and the inclination it would need).
	RammsCurb::FPlannerInput Tight = In;
	Tight.Tuning.MaxPlannedTiltDeg = static_cast<float>(0.5 * (MaxAxis + MaxIncl));
	TestTrue(FString::Printf(TEXT("a limit of %.2f deg would hold the plan's pitch and roll each (%.2f at most), not its inclination (%.2f)"),
				 Tight.Tuning.MaxPlannedTiltDeg, MaxAxis, MaxIncl),
		MaxAxis <= Tight.Tuning.MaxPlannedTiltDeg && Tight.Tuning.MaxPlannedTiltDeg < MaxIncl);
	const RammsCurb::FCurbSchedule R = PlanAndLog(*this, Tight, TEXT("the same under a limit its inclination exceeds"));
	TestEqual(TEXT("refused"), FString(RammsCurb::PlanClassName(R.Class)), FString(TEXT("refused")));
	TestTrue(TEXT("naming MaxPlannedTiltDeg"), R.Summary.Contains(TEXT("MaxPlannedTiltDeg")));

	// The executor holds a plan to the same bound: the tilted plan, run on the
	// tighter limit, does not begin; on its own, it runs inclined as planned.
	const RammsCurb::FExecDryRunResult Over = RammsCurb::ExecDryRun(Tight, S);
	TestFalse(TEXT("the executor does not run a plan over the limit"), Over.bDone);
	TestTrue(FString::Printf(TEXT("and says so (%s)"), Over.Notes.Num() ? *Over.Notes[0] : TEXT("nothing")),
		Over.Notes.Num() > 0 && Over.Notes[0].Contains(TEXT("MaxPlannedTiltDeg")));
	const RammsCurb::FDryRunResult Run = RammsCurb::DryRun(In, S);
	TestNearlyEqual(TEXT("the dry run inclines the base as planned"), Run.MaxPlannedTiltDeg, S.PlannedMaxTiltDeg, 1e-6);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerPlannedStopWhenAllowed,
	"Ramms.Curb.Planner.PlannedStopWhenAllowed",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerPlannedStopWhenAllowed::RunTest(const FString& Parameters)
{
	// A floor the crossing cannot keep and no tilt: with planned stops allowed,
	// level with a stop where it cannot roll; without, refused.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.Tuning.MinSpeedFraction = 0.8f;
	In.Tuning.MaxPlannedTiltDeg = 0.0f;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, floor 80 %"));
	TestEqual(TEXT("a planned stop"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("planned stop")));
	TestTrue(TEXT("at least one stop"), S.PlannedStops >= 1);
	bool bRest = false;
	for (const RammsCurb::FScheduleSample& Sm : S.Samples)
	{
		bRest = bRest || (Sm.bStop && Sm.V == 0.0);
	}
	TestTrue(TEXT("at rest at the stop"), bRest);
	TestEqual(TEXT("level"), S.PlannedMaxTiltDeg, 0.0);
	PlanCheckSamples(*this, In, S, TEXT("the stopping plan"));
	In.Tuning.bAllowPlannedStop = false;
	const RammsCurb::FCurbSchedule R = RammsCurb::PlanCrossing(In);
	TestEqual(TEXT("refused without"), FString(RammsCurb::PlanClassName(R.Class)), FString(TEXT("refused")));
	TestTrue(TEXT("saying stops are not allowed"), R.Summary.Contains(TEXT("bAllowPlannedStop")));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerRespectsRateLimits,
	"Ramms.Curb.Planner.RespectsRateLimits",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerRespectsRateLimits::RunTest(const FString& Parameters)
{
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("RoadFalls"), TEXT("SidewalkRises") })
	{
		for (const bool bUp : { true, false })
		{
			const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
			const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
			const FString				   What = FString::Printf(TEXT("%s %s"), Id, bUp ? TEXT("up") : TEXT("down"));
			TestTrue(FString::Printf(TEXT("%s planned (%s)"), *What, *S.Summary), S.IsValid());
			PlanCheckRates(*this, In, S, *What);
		}
	}
	// A tilted plan's tilt eases in and out within TiltRateDegPerSec and
	// TiltAccelDegPerSec2.
	RammsCurb::FPlannerInput Tilt = PlanOn(PlanScenario(TEXT("RoadRises"), true));
	Tilt.Tuning.MaxPlannedTiltDeg = 6.0f;
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(Tilt);
	TestTrue(TEXT("RoadRises tilted"), S.Class == RammsCurb::EPlanClass::Tilt);
	PlanCheckRates(*this, Tilt, S, TEXT("RoadRises up"));
	return true;
}

namespace
{
	/** The least and most planned speed from a little after the first wheel's
	 *  lift (a held wheel's landing) to a little before the last wheel's load. */
	FVector2D PlanCrossingSpeeds(const RammsCurb::FCurbSchedule& S, double InsetCm)
	{
		double First = TNumericLimits<double>::Max(), Last = -TNumericLimits<double>::Max();
		for (const RammsCurb::FWheelPlan& W : S.Wheels)
		{
			First = FMath::Min(First, W.bHeldFromStart ? W.SLand : W.SLiftStart);
			Last = FMath::Max(Last, W.SLoaded);
		}
		FVector2D Out(TNumericLimits<double>::Max(), 0.0);
		for (const RammsCurb::FScheduleSample& Sm : S.Samples)
		{
			if (Sm.S >= First + InsetCm && Sm.S <= Last - InsetCm && !Sm.bStop)
			{
				Out.X = FMath::Min(Out.X, Sm.V);
				Out.Y = FMath::Max(Out.Y, Sm.V);
			}
		}
		return Out;
	}

	/** The largest change of the planned acceleration from one sample to the
	 *  next (cm/s^2). */
	double PlanMostAccelStep(const RammsCurb::FCurbSchedule& S)
	{
		double Most = 0.0, Prev = 0.0;
		for (int32 k = 0; k + 1 < S.Samples.Num(); ++k)
		{
			const double A = (FMath::Square(S.Samples[k + 1].V) - FMath::Square(S.Samples[k].V)) / (2.0 * S.SampleCm);
			if (k > 0)
			{
				Most = FMath::Max(Most, FMath::Abs(A - Prev));
			}
			Prev = A;
		}
		return Most;
	}
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerSteadyCrossingSpeed,
	"Ramms.Curb.Planner.SteadyCrossingSpeed",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerSteadyCrossingSpeed::RunTest(const FString& Parameters)
{
	// Fast enough to cruise faster than the hand-offs allow, so the free plan
	// surges between them; CrossingSpeedRatio 1 holds one pace instead.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.Tuning.DriveSpeed = 60.0f;
	const RammsCurb::FCurbSchedule Free = RammsCurb::PlanCrossing(In);
	TestTrue(FString::Printf(TEXT("free: planned (%s)"), *Free.Summary), Free.IsValid());
	const FVector2D FreeV = PlanCrossingSpeeds(Free, 5.0);
	AddInfo(FString::Printf(TEXT("free: %.1f .. %.1f cm/s within the crossing"), FreeV.X, FreeV.Y));
	TestTrue(TEXT("free: the speed rises between hand-offs"), FreeV.Y > 1.2 * FreeV.X);

	In.Tuning.CrossingSpeedRatio = 1.0f;
	const RammsCurb::FCurbSchedule Steady = PlanAndLog(*this, In, TEXT("Square up, steady"));
	TestTrue(FString::Printf(TEXT("steady: planned (%s)"), *Steady.Summary), Steady.IsValid());
	const FVector2D SteadyV = PlanCrossingSpeeds(Steady, 5.0);
	AddInfo(FString::Printf(TEXT("steady: %.1f .. %.1f cm/s within the crossing"), SteadyV.X, SteadyV.Y));
	TestTrue(TEXT("steady: one pace within the crossing"), SteadyV.Y <= SteadyV.X * 1.02 + 0.2);
	TestTrue(TEXT("steady: at or above the floor"), Steady.VFloor >= In.Tuning.MinSpeedFraction * In.Tuning.DriveSpeed - 1e-6);
	PlanCheckWheels(*this, Steady, TEXT("Square up, steady"));
	PlanCheckSamples(*this, In, Steady, TEXT("Square up, steady"));
	PlanCheckRates(*this, In, Steady, TEXT("Square up, steady"));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerSpeedSmoothing,
	"Ramms.Curb.Planner.SpeedSmoothing",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerSpeedSmoothing::RunTest(const FString& Parameters)
{
	for (const bool bUp : { true, false })
	{
		RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), bUp));
		In.Tuning.DriveSpeed = 60.0f;
		const FString				   What = bUp ? TEXT("Square up") : TEXT("Square down");
		const RammsCurb::FCurbSchedule Rough = RammsCurb::PlanCrossing(In);
		In.Tuning.SpeedSmoothingCm = 40.0f;
		const RammsCurb::FCurbSchedule Smooth = RammsCurb::PlanCrossing(In);
		TestTrue(FString::Printf(TEXT("%s smoothed: planned (%s)"), *What, *Smooth.Summary), Smooth.IsValid());
		const double RoughStep = PlanMostAccelStep(Rough), SmoothStep = PlanMostAccelStep(Smooth);
		AddInfo(FString::Printf(TEXT("%s: the acceleration changes by at most %.1f cm/s^2 a sample, %.1f smoothed"), *What, RoughStep, SmoothStep));
		TestTrue(FString::Printf(TEXT("%s: smoothing softens the changes of acceleration"), *What), SmoothStep < 0.5 * RoughStep);
		PlanCheckWheels(*this, Smooth, *What);
		PlanCheckSamples(*this, In, Smooth, *What);
		PlanCheckRates(*this, In, Smooth, *What);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerBrakingLead,
	"Ramms.Curb.Planner.BrakingLead",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerBrakingLead::RunTest(const FString& Parameters)
{
	// With BrakingDeceleration every lift begins at least the drive's lag plus
	// the braking time from the fastest speed over its window before the
	// window (BrakeLeadSeconds), so the executor's hard caps never bind on a
	// lift made on time; without it, only as early as the leg's rise needs.
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
	{
		RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
		In.Tuning.LegSpeed = 60.0f;
		In.Tuning.LegAcceleration = 800.0f;
		const RammsCurb::FCurbSchedule Plain = RammsCurb::PlanCrossing(In);
		In.Tuning.BrakingDeceleration = 120.0f;
		const FString				   What = FString::Printf(TEXT("%s up, braking at 120"), Id);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
		if (!TestTrue(FString::Printf(TEXT("%s: planned (%s)"), *What, *S.Summary), S.IsValid()) || !Plain.IsValid())
		{
			continue;
		}
		for (int32 i = 0; i < S.Wheels.Num(); ++i)
		{
			const RammsCurb::FWheelPlan& W = S.Wheels[i];
			if (W.bHeldFromStart)
			{
				continue;
			}
			double VUp = 0.0;
			for (const RammsCurb::FScheduleSample& Sm : S.Samples)
			{
				if (Sm.S >= W.SClear && Sm.S <= W.SLand)
				{
					VUp = FMath::Max(VUp, Sm.V);
				}
			}
			const double Lead = RammsCurb::BrakeLeadSeconds(VUp, RammsCurb::DriveLagSeconds, In.Tuning);
			TestTrue(FString::Printf(TEXT("%s: %s lifts at least the braking lead ahead (%.2f >= %.2f s at %.1f cm/s)"), *What, PlanLegName[i], W.TLiftMin, Lead, VUp),
				W.TLiftMin >= Lead - 1e-6);
			// (Within a sample: the two plans may be kept from different sample
			// grids, half a sample apart, and each lift begins on its own grid's.)
			TestTrue(FString::Printf(TEXT("%s: %s no later than without (%.1f <= %.1f)"), *What, PlanLegName[i], W.SLiftStart, Plain.Wheels[i].SLiftStart),
				W.SLiftStart <= Plain.Wheels[i].SLiftStart + S.SampleCm);
		}
		PlanCheckWheels(*this, S, *What);
		PlanCheckSamples(*this, In, S, *What);
		const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, RammsCurb::FExecDryRunOptions());
		TestTrue(FString::Printf(TEXT("%s: the dry run crosses (ended %s: %s)"), *What, RammsCurb::ExecPhaseName(R.EndPhase), *R.FaultWhy), R.bDone);
		AddInfo(FString::Printf(TEXT("%s: a hard braking cap bound on %d ticks"), *What, R.Counts.BrakingTicks));
		TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerEasedLifts,
	"Ramms.Curb.Planner.EasedLifts",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerEasedLifts::RunTest(const FString& Parameters)
{
	// With LiftEaseSeconds, lifts begin earlier where the robot stands with the
	// wheel up, the leg rising slower -- clear by the window all the same, the
	// plan verifying, and the executor's dry run crossing with no wheel on the
	// ground inside its window and no lift before the wheels it waits on.
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
	{
		RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
		In.Tuning.LegSpeed = 60.0f;
		In.Tuning.LegAcceleration = 800.0f;
		const RammsCurb::FCurbSchedule Plain = RammsCurb::PlanCrossing(In);
		In.Tuning.LiftEaseSeconds = 1.5f;
		const FString				   What = FString::Printf(TEXT("%s up, eased"), Id);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
		if (!TestTrue(FString::Printf(TEXT("%s: planned (%s)"), *What, *S.Summary), S.IsValid()) || !Plain.IsValid())
		{
			continue;
		}
		int32 Eased = 0, Held = 0;
		for (int32 i = 0; i < S.Wheels.Num(); ++i)
		{
			const RammsCurb::FWheelPlan& W = S.Wheels[i];
			const RammsCurb::FWheelPlan& Q = Plain.Wheels[i];
			if (W.bHeldFromStart && !Q.bHeldFromStart)
			{
				++Held;
			}
			else if (W.TEase > 1e-6)
			{
				++Eased;
				TestTrue(FString::Printf(TEXT("%s: %s begins earlier (%.1f against %.1f)"), *What, PlanLegName[i], W.SLiftStart, Q.SLiftStart), W.SLiftStart < Q.SLiftStart);
				TestTrue(FString::Printf(TEXT("%s: %s rises slower (%.1f cm/s)"), *What, PlanLegName[i], W.LiftSpeed),
					W.LiftSpeed > 0.0 && W.LiftSpeed < In.Tuning.LegSpeed);
				TestTrue(FString::Printf(TEXT("%s: %s clear by the same window"), *What, PlanLegName[i]), FMath::IsNearlyEqual(W.SClear, Q.SClear, 1.0));
				TestTrue(FString::Printf(TEXT("%s: %s keeps the fast lead (%.2f s)"), *What, PlanLegName[i], W.TLiftMin), W.TLiftMin > 0.0 && W.TLiftMin <= W.TLift + 1e-6);
			}
		}
		AddInfo(FString::Printf(TEXT("%s: %d lifts eased, %d corners kept up from the start"), *What, Eased, Held));
		// Square on, every lift waits on the landing just before it (fronts,
		// centres, rears): nothing to ease. At an angle the wheels cross one by
		// one and some lifts have room.
		if (FCString::Strcmp(Id, TEXT("Oblique30")) == 0)
		{
			TestTrue(FString::Printf(TEXT("%s: some lift eased or corner kept up"), *What), Eased + Held > 0);
		}
		PlanCheckWheels(*this, S, *What);
		PlanCheckSamples(*this, In, S, *What);
		PlanCheckRates(*this, In, S, *What);
		const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, RammsCurb::FExecDryRunOptions());
		TestTrue(FString::Printf(TEXT("%s: the dry run crosses (ended %s: %s)"), *What, RammsCurb::ExecPhaseName(R.EndPhase), *R.FaultWhy), R.bDone);
		TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
		TestEqual(FString::Printf(TEXT("%s: lifted wheels into the terrain"), *What), R.IntoTerrain, 0);
		TestEqual(FString::Printf(TEXT("%s: lifts before the wheels they wait on had landed"), *What), R.EarlyLifts, 0);
		TestEqual(FString::Printf(TEXT("%s: ticks with a forbidden set off the ground"), *What), R.Counts.ForbiddenTicks, 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerEarlyWalks,
	"Ramms.Curb.Planner.EarlyWalks",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerEarlyWalks::RunTest(const FString& Parameters)
{
	// With Ramms.Curb.WalkEarly the centre wheels walk between their planned
	// positions as gentle ramps over the whole stretch: the same walk spread
	// over more samples, no step larger than the late walk's.
	IConsoleVariable* Early = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.WalkEarly"));
	if (!TestNotNull(TEXT("Ramms.Curb.WalkEarly"), Early))
	{
		return true;
	}
	const int32 Was = Early->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Early, Was);
	};
	auto Measure = [&](const RammsCurb::FCurbSchedule& S, int32& OutSamples, double& OutMaxStep) {
		OutSamples = 0;
		OutMaxStep = 0.0;
		for (int32 k = 1; k < S.Samples.Num(); ++k)
		{
			for (int32 Side = 0; Side < 2; ++Side)
			{
				const double D = FMath::Abs(S.Samples[k].X[Side] - S.Samples[k - 1].X[Side]);
				OutSamples += D > 0.02;
				OutMaxStep = FMath::Max(OutMaxStep, D);
			}
		}
	};
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
	{
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
		SetTestCVar(Early, 0);
		const RammsCurb::FCurbSchedule Late = RammsCurb::PlanCrossing(In);
		SetTestCVar(Early, 1);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, Id);
		if (!TestTrue(FString::Printf(TEXT("%s: planned early (%s)"), Id, *S.Summary), S.IsValid()) || !Late.IsValid())
		{
			continue;
		}
		int32  LateN = 0, EarlyN = 0;
		double LateStep = 0.0, EarlyStep = 0.0;
		Measure(Late, LateN, LateStep);
		Measure(S, EarlyN, EarlyStep);
		AddInfo(FString::Printf(TEXT("%s: the centre wheels walk on %d samples (%d late), the largest step %.2f cm (%.2f late)"), Id, EarlyN, LateN,
			EarlyStep, LateStep));
		if (LateN > 0)
		{
			TestTrue(FString::Printf(TEXT("%s: the walks spread over more samples"), Id), EarlyN > LateN);
			TestTrue(FString::Printf(TEXT("%s: no larger a step"), Id), EarlyStep <= LateStep + 0.05);
		}
		PlanCheckWheels(*this, S, Id);
		PlanCheckSamples(*this, In, S, Id);
		PlanCheckRates(*this, In, S, Id);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerLowerEarly,
	"Ramms.Curb.Planner.LowerEarly",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerLowerEarly::RunTest(const FString& Parameters)
{
	// (Against the level-in's own step down: without Ramms.Curb.RiseFromStance,
	// which ramps both from the stance's height.)
	FScopedCVarInt NoRise(TEXT("Ramms.Curb.RiseFromStance"), 0);
	// Down a curb with Ramms.Curb.LowerEarly the chassis lowers on the wheels
	// still on the top: by the first touchdown it has come down at least as
	// far as it would have, and further where it would have lowered under the
	// landings; nowhere up to the last landing is it higher.
	IConsoleVariable* Early = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.LowerEarly"));
	if (!TestNotNull(TEXT("Ramms.Curb.LowerEarly"), Early))
	{
		return true;
	}
	const int32 Was = Early->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Early, Was);
	};
	auto At = [](const RammsCurb::FCurbSchedule& S, double Travel) {
		for (const RammsCurb::FScheduleSample& X : S.Samples)
		{
			if (X.S >= Travel)
			{
				return X.B;
			}
		}
		return S.Samples.Num() > 0 ? S.Samples.Last().B : 0.0;
	};
	// The descents on which the late plan lowers under its landings, so that
	// lowering early has something to bring forward: on none, the test would
	// pass with the switch doing nothing.
	int32 Further = 0;
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("RoadFalls") })
	{
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, false));
		SetTestCVar(Early, 0);
		const RammsCurb::FCurbSchedule Late = RammsCurb::PlanCrossing(In);
		SetTestCVar(Early, 1);
		const FString				   What = FString::Printf(TEXT("%s down"), Id);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
		if (!TestTrue(FString::Printf(TEXT("%s: planned early (%s)"), *What, *S.Summary), S.IsValid()) || !Late.IsValid() || S.Wheels.Num() == 0)
		{
			continue;
		}
		double FirstDown = TNumericLimits<double>::Max(), LastLoaded = 0.0;
		for (const RammsCurb::FWheelPlan& W : S.Wheels)
		{
			FirstDown = FMath::Min(FirstDown, W.SDown);
			LastLoaded = FMath::Max(LastLoaded, W.SLoaded);
		}
		const double Start = At(Late, S.LevelFromS);
		const double LateDrop = Start - At(Late, FirstDown), EarlyDrop = Start - At(S, FirstDown);
		const double LateUnder = At(Late, FirstDown) - At(Late, LastLoaded);
		AddInfo(FString::Printf(TEXT("%s: down %.2f cm by the first touchdown (%.2f late, which lowers %.2f cm more by the last landing)"), *What,
			EarlyDrop, LateDrop, LateUnder));
		TestTrue(FString::Printf(TEXT("%s: down no less by the first touchdown"), *What), EarlyDrop >= LateDrop - 0.05);
		if (LateUnder > 1.0)
		{
			++Further;
			TestTrue(FString::Printf(TEXT("%s: down further by the first touchdown"), *What), EarlyDrop > LateDrop + 0.5);
		}
		bool bNoHigher = true;
		for (const RammsCurb::FScheduleSample& X : S.Samples)
		{
			bNoHigher = bNoHigher && (X.S > LastLoaded || X.B <= At(Late, X.S) + 0.05);
		}
		TestTrue(FString::Printf(TEXT("%s: nowhere higher up to the last landing"), *What), bNoHigher);
		PlanCheckWheels(*this, S, *What);
		PlanCheckSamples(*this, In, S, *What);
		PlanCheckRates(*this, In, S, *What);
	}
	TestTrue(FString::Printf(TEXT("lowering early had further to lower on some descent (%d)"), Further), Further > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerTouchdownSpeed,
	"Ramms.Curb.Planner.TouchdownSpeed",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerTouchdownSpeed::RunTest(const FString& Parameters)
{
	// No touchdown band (Ramms.Curb.TouchdownBandCm) but where one is set below.
	const FScopedCVarFloat NoBand(TEXT("Ramms.Curb.TouchdownBandCm"), 0.0f);
	if (!TestTrue(TEXT("the touchdown band set to 0 for the test"), NoBand.bSet))
	{
		return true;
	}
	FRammsCurbTuning T;
	T.ServoLagSeconds = 0.05f;
	TestTrue(TEXT("off: no limit"), RammsCurb::TouchdownSpeedCap(1.0, T) > 1e6);
	T.TouchdownSpeed = 15.0f;
	TestNearlyEqual(TEXT("at the ground: TouchdownSpeed"), RammsCurb::TouchdownSpeedCap(0.0, T), 15.0, 1e-4);
	TestNearlyEqual(TEXT("2 cm up: plus 2 cm over the lag"), RammsCurb::TouchdownSpeedCap(2.0, T), 15.0 + 2.0 / 0.05, 1e-4);
	TestNearlyEqual(TEXT("under the ground: TouchdownSpeed"), RammsCurb::TouchdownSpeedCap(-1.0, T), 15.0, 1e-4);
	T.ServoLagSeconds = 0.0f;
	TestNearlyEqual(TEXT("no lag: the least lag shapes it"), RammsCurb::TouchdownSpeedCap(1.0, T), 15.0 + 1.0 / RammsCurb::MinTouchdownLagSeconds, 1e-4);

	// The time to come down under the cap, against the cap integrated.
	T.ServoLagSeconds = 0.05f;
	for (const double Down : { 0.5, 2.0, 15.0 })
	{
		double			 H = Down, Time = 0.0;
		constexpr double Dt = 1e-5;
		while (H > 0.0)
		{
			H -= FMath::Min(60.0, RammsCurb::TouchdownSpeedCap(H, T)) * Dt;
			Time += Dt;
		}
		const double Said = RammsCurb::DescentSeconds(Down, 60.0, T);
		TestTrue(FString::Printf(TEXT("%.1f cm down: %.4f s, integrated %.4f s"), Down, Said, Time), FMath::Abs(Said - Time) <= 0.002 + 0.01 * Time);
		TestTrue(FString::Printf(TEXT("%.1f cm down: slower than at 60 cm/s"), Down), Said > Down / 60.0);
	}
	FRammsCurbTuning Off;
	TestNearlyEqual(TEXT("off: down at Speed"), RammsCurb::DescentSeconds(15.0, 60.0, Off), 0.25, 1e-9);

	// A touchdown band (Ramms.Curb.TouchdownBandCm): through it at TouchdownSpeed,
	// above it slowing onto it; the time to come down still the cap integrated.
	const double Before15 = RammsCurb::DescentSeconds(15.0, 60.0, T);
	{
		const FScopedCVarFloat Band(TEXT("Ramms.Curb.TouchdownBandCm"), 1.0f);
		TestTrue(TEXT("band: set to 1 cm"), Band.bSet);
		TestNearlyEqual(TEXT("band: in it, TouchdownSpeed"), RammsCurb::TouchdownSpeedCap(0.6, T), 15.0, 1e-4);
		TestNearlyEqual(TEXT("band: 2 cm up, plus 1 cm over the lag"), RammsCurb::TouchdownSpeedCap(2.0, T), 15.0 + 1.0 / 0.05, 1e-4);
		for (const double Down : { 0.5, 2.0, 15.0 })
		{
			double			 H = Down, Time = 0.0;
			constexpr double Dt = 1e-5;
			while (H > 0.0)
			{
				H -= FMath::Min(60.0, RammsCurb::TouchdownSpeedCap(H, T)) * Dt;
				Time += Dt;
			}
			const double Said = RammsCurb::DescentSeconds(Down, 60.0, T);
			TestTrue(FString::Printf(TEXT("band: %.1f cm down: %.4f s, integrated %.4f s"), Down, Said, Time), FMath::Abs(Said - Time) <= 0.002 + 0.01 * Time);
		}
		TestNearlyEqual(TEXT("band: 0.5 cm down, all of it at TouchdownSpeed"), RammsCurb::DescentSeconds(0.5, 60.0, T), 0.5 / 15.0, 1e-9);
		TestTrue(TEXT("band: a landing takes longer than without"), RammsCurb::DescentSeconds(15.0, 60.0, T) > Before15);
	}
	TestNearlyEqual(TEXT("no band: as before"), RammsCurb::DescentSeconds(15.0, 60.0, T), Before15, 1e-12);

	// The planner times each landing with it: never sooner than without.
	for (const bool bUp : { true, false })
	{
		RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), bUp));
		In.Tuning.LegSpeed = 60.0f;
		In.Tuning.LegAcceleration = 800.0f;
		const FString				   What = bUp ? TEXT("Square up") : TEXT("Square down");
		const RammsCurb::FCurbSchedule Hard = RammsCurb::PlanCrossing(In);
		In.Tuning.TouchdownSpeed = 15.0f;
		const RammsCurb::FCurbSchedule Soft = RammsCurb::PlanCrossing(In);
		TestTrue(FString::Printf(TEXT("%s soft: planned (%s)"), *What, *Soft.Summary), Soft.IsValid());
		double HardPlant = 0.0, SoftPlant = 0.0;
		for (int32 i = 0; i < Soft.Wheels.Num() && i < Hard.Wheels.Num(); ++i)
		{
			HardPlant += Hard.Wheels[i].TPlant;
			SoftPlant += Soft.Wheels[i].TPlant;
		}
		AddInfo(FString::Printf(TEXT("%s: landings %.2f s in all, %.2f s soft"), *What, HardPlant, SoftPlant));
		TestTrue(FString::Printf(TEXT("%s: soft landings take longer"), *What), SoftPlant > HardPlant);
		PlanCheckWheels(*this, Soft, *What);
		PlanCheckSamples(*this, In, Soft, *What);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerPlanInStep,
	"Ramms.Curb.Planner.PlanInStep",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerPlanInStep::RunTest(const FString& Parameters)
{
	// With Ramms.Curb.PlanInStep a plan is waited for where it is asked: ready
	// as Launch returns, in every run, and the plan the same input gives
	// synchronously. Off (the default), Launch returns with the plan under way.
	IConsoleVariable* InStep = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.PlanInStep"));
	if (!TestNotNull(TEXT("Ramms.Curb.PlanInStep"), InStep))
	{
		return true;
	}
	const int32 Was = InStep->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(InStep, Was);
	};
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Oblique30"), true));
	const RammsCurb::FCurbSchedule Sync = RammsCurb::PlanCrossing(In);
	SetTestCVar(InStep, 1);
	for (int32 Run = 0; Run < 3; ++Run)
	{
		RammsCurb::FPlanTask Task;
		Task.Launch(In);
		TestTrue(FString::Printf(TEXT("run %d: ready as Launch returns"), Run), Task.IsReady());
		RammsCurb::FCurbSchedule Got;
		TestTrue(FString::Printf(TEXT("run %d: taken at once"), Run), Task.Take(Got));
		TestEqual(FString::Printf(TEXT("run %d: the same floor"), Run), Got.VFloor, Sync.VFloor);
		TestEqual(FString::Printf(TEXT("run %d: as many samples"), Run), Got.Samples.Num(), Sync.Samples.Num());
		// (Against the plan's own time: a launch that took the wait in would be
		// as long as the plan, and a pending time that left it out shorter.)
		TestTrue(FString::Printf(TEXT("run %d: the launch's time leaves the wait out (%.2f ms launch, the plan %.1f ms)"), Run, 1000.0 * Task.LaunchSeconds(),
					 Got.PlanMs),
			Task.LaunchSeconds() < 0.001 * Got.PlanMs);
		TestTrue(FString::Printf(TEXT("run %d: the pending time has it (%.1f ms pending, the plan %.1f ms)"), Run, 1000.0 * Task.PendingSeconds(), Got.PlanMs),
			Task.PendingSeconds() >= 0.001 * Got.PlanMs - 0.001);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerSteadyPath,
	"Ramms.Curb.Planner.SteadyPath",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerSteadyPath::RunTest(const FString& Parameters)
{
	// The planned chassis height takes nothing it gives back at once
	// (Ramms.Curb.HeightSteadySeconds). First the levelling itself, on paths
	// of 0.1 s samples and a 1 s window.
	auto Steady = [](TConstArrayView<double> Path, double Window, bool bRisesKept = false) {
		TArray<double> Seconds, Out;
		Seconds.Init(0.1, Path.Num());
		RammsCurb::SteadyPath(Path, Seconds, Window, bRisesKept, TConstArrayView<FVector2D>(), Out);
		return Out;
	};
	auto Flat = [](std::initializer_list<TPair<int32, double>> Runs) {
		TArray<double> Path;
		for (const TPair<int32, double>& Run : Runs)
		{
			for (int32 i = 0; i < Run.Key; ++i)
			{
				Path.Add(Run.Value);
			}
		}
		return Path;
	};
	auto Same = [&](const TCHAR* What, const TArray<double>& Got, const TArray<double>& Want) {
		bool bSame = Got.Num() == Want.Num();
		for (int32 k = 0; bSame && k < Got.Num(); ++k)
		{
			bSame = FMath::IsNearlyEqual(Got[k], Want[k], 1e-9);
		}
		TestTrue(What, bSame);
	};
	// A rise given back within the window is cut to the higher of its sides;
	// one held for the window or longer stays.
	Same(TEXT("a 0.5 s rise between 10 and 14 is cut to 14"), Steady(Flat({ { 20, 10.0 }, { 5, 17.0 }, { 20, 14.0 } }), 1.0),
		Flat({ { 20, 10.0 }, { 25, 14.0 } }));
	Same(TEXT("a 1.5 s rise stays"), Steady(Flat({ { 20, 10.0 }, { 15, 17.0 }, { 20, 14.0 } }), 1.0),
		Flat({ { 20, 10.0 }, { 15, 17.0 }, { 20, 14.0 } }));
	// A dip made up within the window is filled to the lower of its sides.
	Same(TEXT("a 0.5 s dip between 14 and 12 is filled to 12"), Steady(Flat({ { 20, 14.0 }, { 5, 8.0 }, { 20, 12.0 } }), 1.0),
		Flat({ { 20, 14.0 }, { 25, 12.0 } }));
	// The ends keep their heights, however short their own stretch; a path that
	// only rises is left alone; and a window of 0 changes nothing.
	Same(TEXT("a short stretch at either end stays"), Steady(Flat({ { 3, 12.0 }, { 30, 10.0 }, { 3, 13.0 } }), 1.0),
		Flat({ { 3, 12.0 }, { 30, 10.0 }, { 3, 13.0 } }));
	// A rise, a short dip and more rise (the chassis under a climb's rear
	// lift): with the rises kept the dip is filled up to the rise; without, the
	// rise is cut down to the dip. Either way the path turns round no more.
	Same(TEXT("rises kept: the dip after a rise is filled up to it"), Steady(Flat({ { 20, 10.0 }, { 5, 15.0 }, { 8, 14.0 }, { 20, 17.0 } }), 1.0, true),
		Flat({ { 20, 10.0 }, { 13, 15.0 }, { 20, 17.0 } }));
	Same(TEXT("rises cut: the rise before a dip is cut down to it"), Steady(Flat({ { 20, 10.0 }, { 5, 15.0 }, { 8, 14.0 }, { 20, 17.0 } }), 1.0, false),
		Flat({ { 20, 10.0 }, { 13, 14.0 }, { 20, 17.0 } }));
	Same(TEXT("rises kept: a short rise with nothing to hold it up is cut all the same"), Steady(Flat({ { 20, 10.0 }, { 5, 17.0 }, { 20, 14.0 } }), 1.0, true),
		Flat({ { 20, 10.0 }, { 25, 14.0 } }));
	// ...and under a ceiling over the dip (what a halt's wheels could still
	// reach), it cannot be filled: the rise is cut, as without rises kept.
	{
		const TArray<double> Path = Flat({ { 20, 10.0 }, { 5, 15.0 }, { 8, 14.0 }, { 20, 17.0 } });
		TArray<double>		 Seconds, Out;
		TArray<FVector2D>	 Limits;
		Seconds.Init(0.1, Path.Num());
		Limits.Init(FVector2D(0.0, 100.0), Path.Num());
		for (int32 k = 25; k < 33; ++k)
		{
			Limits[k].Y = 14.0;
		}
		RammsCurb::SteadyPath(Path, Seconds, 1.0, true, Limits, Out);
		Same(TEXT("rises kept, a ceiling over the dip: the rise is cut down to it"), Out, Flat({ { 20, 10.0 }, { 13, 14.0 }, { 20, 17.0 } }));
	}
	TArray<double> Ramp;
	for (int32 k = 0; k < 40; ++k)
	{
		Ramp.Add(10.0 + 0.2 * k);
	}
	Same(TEXT("a ramp stays"), Steady(Ramp, 1.0), Ramp);
	Same(TEXT("a window of 0 changes nothing"), Steady(Flat({ { 20, 10.0 }, { 5, 17.0 }, { 20, 14.0 } }), 0.0),
		Flat({ { 20, 10.0 }, { 5, 17.0 }, { 20, 14.0 } }));
	// Samples of uneven length, as a plan's are (the robot speeds up, and a stop
	// is a window of its own): a path that only falls or only rises stays as
	// it is, whichever is kept, and so does a rise or a dip held for the window
	// whose last samples are shorter than its first.
	{
		auto Uneven = [&](const TCHAR* What, const TArray<double>& Path, const TArray<double>& Seconds) {
			for (const bool bRisesKept : { false, true })
			{
				TArray<double> Out;
				RammsCurb::SteadyPath(Path, Seconds, 1.0, bRisesKept, TConstArrayView<FVector2D>(), Out);
				Same(*FString::Printf(TEXT("%s (%s)"), What, bRisesKept ? TEXT("rises kept") : TEXT("rises cut")), Out, Path);
			}
		};
		auto Reversed = [](TArray<double> Path) {
			Algo::Reverse(Path);
			return Path;
		};
		TArray<double> Falling, SpeedingUp;
		for (int32 k = 0; k <= 10; ++k)
		{
			Falling.Add(10.0 - k);
			SpeedingUp.Add(k < 2 ? 1.0 : 0.25);
		}
		Uneven(TEXT("uneven samples: a fall stays"), Falling, SpeedingUp);
		Uneven(TEXT("uneven samples: a rise stays"), Reversed(Falling), SpeedingUp);
		TArray<double> AfterStop = Flat({ { 11, 30.0 } }), StopSeconds = Flat({ { 10, 0.1 }, { 1, 1.0 } });
		for (int32 k = 1; k <= 30; ++k)
		{
			AfterStop.Add(30.0 - 0.2 * k);
			StopSeconds.Add(0.1);
		}
		Uneven(TEXT("after a stop's sample: a fall stays"), AfterStop, StopSeconds);
		TArray<double> Mirror;
		for (const double V : AfterStop)
		{
			Mirror.Add(60.0 - V);
		}
		Uneven(TEXT("after a stop's sample: a rise stays"), Mirror, StopSeconds);
		const TArray<double> PlateauSeconds = Flat({ { 6, 0.5 }, { 2, 0.5 }, { 2, 0.2 }, { 6, 0.5 } });
		Uneven(TEXT("uneven samples: a rise held 1.4 s stays"), Flat({ { 6, 10.0 }, { 4, 17.0 }, { 6, 14.0 } }), PlateauSeconds);
		Uneven(TEXT("uneven samples: a dip held 1.4 s stays"), Flat({ { 6, 14.0 }, { 4, 8.0 }, { 6, 12.0 } }), PlateauSeconds);
	}

	// Then a plan: with the window the square climb's chassis height turns
	// round no more often than without it and travels no further in all, stays
	// in every sample's corridor, and the plan is as fast.
	IConsoleVariable* Window = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.HeightSteadySeconds"));
	if (!TestNotNull(TEXT("Ramms.Curb.HeightSteadySeconds"), Window))
	{
		return true;
	}
	const float Was = Window->GetFloat();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Window, Was);
	};
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	auto						   Measure = [&](const RammsCurb::FCurbSchedule& Plan, int32& OutTurns, double& OutTravel, bool& bInside) {
		  OutTurns = 0;
		  OutTravel = 0.0;
		  bInside = true;
		  int32 Last = 0;
		  for (int32 k = 1; k < Plan.Samples.Num(); ++k)
		  {
			  const RammsCurb::FScheduleSample& A = Plan.Samples[k - 1];
			  const RammsCurb::FScheduleSample& B = Plan.Samples[k];
			  if (B.bApproach)
			  {
				  continue;
			  }
			  bInside &= B.BLo > B.BHi || (B.B >= B.BLo - 1e-6 && B.B <= B.BHi + 1e-6);
			  const double Step = B.B - A.B;
			  const int32  Dir = Step > 0.01 ? 1 : (Step < -0.01 ? -1 : 0);
			  OutTravel += FMath::Abs(Step);
			  if (Dir != 0)
			  {
				  OutTurns += Last != 0 && Dir != Last ? 1 : 0;
				  Last = Dir;
			  }
		  }
	};
	SetTestCVar(Window, 0.0f);
	const RammsCurb::FCurbSchedule Before = RammsCurb::PlanCrossing(In);
	SetTestCVar(Window, 1.5f);
	const RammsCurb::FCurbSchedule After = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("both plans are made"), Before.Class != RammsCurb::EPlanClass::Refused && After.Class != RammsCurb::EPlanClass::Refused))
	{
		return true;
	}
	int32  Turns0 = 0, Turns1 = 0;
	double Travel0 = 0.0, Travel1 = 0.0;
	bool   bInside0 = true, bInside1 = true;
	Measure(Before, Turns0, Travel0, bInside0);
	Measure(After, Turns1, Travel1, bInside1);
	AddInfo(FString::Printf(TEXT("the chassis height turns round %d times and travels %.1f cm without the window, %d and %.1f with it"), Turns0,
		Travel0, Turns1, Travel1));
	TestTrue(TEXT("no more turns with the window"), Turns1 <= Turns0);
	TestTrue(TEXT("no more travel with the window"), Travel1 <= Travel0 + 1e-6);
	// (And it does something: a plan the window left as it was would pass the
	// two above.)
	TestTrue(TEXT("the window takes something out of the square climb's height"), Turns1 < Turns0 || Travel1 < Travel0 - 0.1);
	TestTrue(TEXT("inside every sample's corridor (where it was without the window)"), bInside1 || !bInside0);
	TestTrue(FString::Printf(TEXT("as fast (floor %.2f against %.2f cm/s)"), After.VFloor, Before.VFloor), After.VFloor >= Before.VFloor - 0.5);

	// Up the curb and down it: the levelled height is no nearer its corridor's
	// edge than the slack rising early keeps (2 cm), or than the corridor's
	// middle where it is narrower than twice that -- but for where the path
	// already was at least as near without the window (compared where the two
	// plans have a sample at the same travel). And the descent's height turns
	// round no more often for the window, nor travels further.
	for (const bool bClimb : { true, false })
	{
		const RammsCurb::FPlannerInput Way = PlanOn(PlanScenario(TEXT("Square"), bClimb));
		SetTestCVar(Window, 0.0f);
		const RammsCurb::FCurbSchedule Raw = RammsCurb::PlanCrossing(Way);
		SetTestCVar(Window, 1.5f);
		const RammsCurb::FCurbSchedule Levelled = RammsCurb::PlanCrossing(Way);
		const TCHAR*				   What = bClimb ? TEXT("climb") : TEXT("descent");
		if (!TestTrue(FString::Printf(TEXT("%s: both plans are made"), What), Raw.Class != RammsCurb::EPlanClass::Refused && Levelled.Class != RammsCurb::EPlanClass::Refused))
		{
			continue;
		}
		int32  T0 = 0, T1 = 0;
		double D0 = 0.0, D1 = 0.0;
		bool   bIn0 = true, bIn1 = true;
		Measure(Raw, T0, D0, bIn0);
		Measure(Levelled, T1, D1, bIn1);
		TestTrue(FString::Printf(TEXT("%s: no more turns with the window (%d against %d)"), What, T1, T0), T1 <= T0);
		TestTrue(FString::Printf(TEXT("%s: no more travel with the window (%.1f against %.1f cm)"), What, D1, D0), D1 <= D0 + 1e-6);
		int32 Nearer = 0, Compared = 0;
		for (const RammsCurb::FScheduleSample& L : Levelled.Samples)
		{
			if (L.bApproach || L.BLo > L.BHi)
			{
				continue;
			}
			const RammsCurb::FScheduleSample* R = Raw.Samples.FindByPredicate([&](const RammsCurb::FScheduleSample& S) { return FMath::IsNearlyEqual(S.S, L.S, 1e-6); });
			if (!R || R->bApproach || !FMath::IsNearlyEqual(R->BLo, L.BLo, 1e-6) || !FMath::IsNearlyEqual(R->BHi, L.BHi, 1e-6))
			{
				continue;
			}
			++Compared;
			const double Inset = FMath::Min(2.0, 0.5 * (FMath::Min(L.BHi, L.BLo + 80.0) - L.BLo));
			const bool	 bLow = L.B < L.BLo + Inset - 1e-6 && L.B < R->B - 1e-6;
			const bool	 bHigh = L.B > FMath::Min(L.BHi, L.BLo + 80.0) - Inset + 1e-6 && L.B > R->B + 1e-6;
			Nearer += bLow || bHigh ? 1 : 0;
		}
		TestTrue(FString::Printf(TEXT("%s: samples compared (%d)"), What, Compared), Compared > 20);
		TestEqual(FString::Printf(TEXT("%s: samples the window moved nearer their corridor's edge than its slack"), What), Nearer, 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerAsyncMatchesSync,
	"Ramms.Curb.Planner.AsyncMatchesSync",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerAsyncMatchesSync::RunTest(const FString& Parameters)
{
	// A re-plan runs off the game thread on a copy of its input: the caller is
	// held only for the copy, the plan is the one the same input gives
	// synchronously, and a second launch drops the first's result.
	RammsCurb::FPlannerInput	   In = PlanOn(PlanScenario(TEXT("Oblique30"), true));
	const RammsCurb::FCurbSchedule Sync = RammsCurb::PlanCrossing(In);
	RammsCurb::FPlanTask		   Task;
	TestFalse(TEXT("nothing pending at first"), Task.IsPending());
	Task.Launch(In);
	// The input may change (or go) once launched.
	In.Terrain.StepHeightCm = 99.0f;
	In.Legs.Reset();
	TestTrue(TEXT("pending once launched"), Task.IsPending());
	Task.Wait();
	RammsCurb::FCurbSchedule Async;
	if (TestTrue(TEXT("taken once done"), Task.Take(Async)))
	{
		// The caller was not held for the plan: against the plan's own time, not
		// a time on the clock, which a busy machine (the game thread descheduled
		// between the launch's two clock readings) would fail with the plan right.
		TestTrue(FString::Printf(TEXT("the launch held the caller %.2f ms, the plan %.1f ms"), 1000.0 * Task.LaunchSeconds(), Async.PlanMs),
			Task.LaunchSeconds() < 0.001 * Async.PlanMs);
	}
	TestFalse(TEXT("nothing pending once taken"), Task.IsPending());
	TestEqual(TEXT("the same class"), static_cast<int32>(Async.Class), static_cast<int32>(Sync.Class));
	TestEqual(TEXT("the same floor"), Async.VFloor, Sync.VFloor);
	TestEqual(TEXT("as many samples"), Async.Samples.Num(), Sync.Samples.Num());
	bool bSame = Async.Samples.Num() == Sync.Samples.Num();
	for (int32 k = 0; bSame && k < Sync.Samples.Num(); ++k)
	{
		const RammsCurb::FScheduleSample& A = Async.Samples[k];
		const RammsCurb::FScheduleSample& S = Sync.Samples[k];
		bSame = A.V == S.V && A.B == S.B && A.X[0] == S.X[0] && A.X[1] == S.X[1] && A.AirborneMask == S.AirborneMask && A.PitchDeg == S.PitchDeg
			&& A.RollDeg == S.RollDeg;
	}
	TestTrue(TEXT("sample for sample the same plan"), bSame);
	AddInfo(FString::Printf(TEXT("planned in %.1f ms off the game thread, %.1f ms on it"), Async.PlanMs, Sync.PlanMs));
	// Only the latest counts.
	Task.Launch(PlanOn(PlanScenario(TEXT("Square"), true)));
	Task.Launch(PlanOn(PlanScenario(TEXT("Square"), false)));
	Task.Wait();
	RammsCurb::FCurbSchedule Latest;
	TestTrue(TEXT("the latest taken"), Task.Take(Latest));
	TestTrue(TEXT("and it is the descent's"), Latest.IsValid() && Latest.Wheels.Num() == 6 && Latest.Wheels[PlanFL].DUp < 0.0 && FMath::IsNearlyEqual(Latest.Wheels[PlanFL].DUp, -static_cast<double>(FRammsCurbTuning().EdgeMargin), 1e-6));
	return true;
}

// --- the dry runs ---------------------------------------------------------------

namespace
{
	/** A plan's dry run, and what it must keep: it completes; never under the
	 *  floor once risen, nor stopped, away from the planned stops it makes
	 *  (each of them); no wheel loaded inside its window, no forbidden set off
	 *  the ground, no 5-bar out of reach; lifted wheels clear; the lagging
	 *  robot stands; the base within 0.5 deg of the planned attitude -- and
	 *  tilted as much as the plan tilts it. */
	RammsCurb::FDryRunResult PlanDryRunOf(FAutomationTestBase& Test, const FString& What, const RammsCurb::FPlannerInput& In,
		const RammsCurb::FCurbSchedule& S, const RammsCurb::FDryRunOptions& Options = RammsCurb::FDryRunOptions())
	{
		const RammsCurb::FDryRunResult R = RammsCurb::DryRun(In, S, Options);
		for (const FString& N : R.Notes)
		{
			Test.AddInfo(FString::Printf(TEXT("%s: %s"), *What, *N));
		}
		const double Floor = In.Tuning.MinSpeedFraction * In.Tuning.DriveSpeed;
		Test.TestTrue(FString::Printf(TEXT("%s: completes (%.1f s)"), *What, R.Seconds), R.bCompleted);
		Test.TestTrue(FString::Printf(TEXT("%s: never under the floor once risen, but at a planned stop (%.2f cm/s)"), *What, R.MinSpeedCmS),
			R.MinSpeedCmS >= Floor - 1e-6);
		Test.TestEqual(FString::Printf(TEXT("%s: stops not planned"), *What), R.Stops, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: planned stops made"), *What), R.PlannedStops, S.PlannedStops);
		Test.TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: forbidden sets off the ground"), *What), R.ForbiddenSets, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: 5-bars commanded out of reach"), *What), R.KneeViolations, 0);
		Test.TestTrue(FString::Printf(TEXT("%s: lifted wheels clear the terrain (least %.2f cm)"), *What, R.MinSwingClearanceCm),
			R.MinSwingClearanceCm >= 0.0);
		Test.TestTrue(FString::Printf(TEXT("%s: the base within 0.5 deg of the plan (%.2f)"), *What, R.MaxAttitudeErrorDeg),
			R.MaxAttitudeErrorDeg <= 0.5);
		Test.TestTrue(FString::Printf(TEXT("%s: the lagging robot stands (least margin %.2f cm)"), *What, R.MinMarginCm), R.MinMarginCm >= 0.0);
		Test.TestNearlyEqual(FString::Printf(TEXT("%s: the base tilted as planned"), *What), R.MaxPlannedTiltDeg, S.PlannedMaxTiltDeg, 1e-6);
		Test.AddInfo(FString::Printf(TEXT("%s: %.1f s, least %.1f cm/s, clearance %.2f cm, margin %.2f cm, attitude %.2f deg, tilt %.2f deg, %d "
										  "planned stops (%.2f s at rest)"),
			*What, R.Seconds, R.MinSpeedCmS, R.MinSwingClearanceCm, R.MinMarginCm, R.MaxAttitudeErrorDeg, R.MaxPlannedTiltDeg, R.PlannedStops,
			R.PlannedDwellSeconds));
		return R;
	}

	void PlanDryRun(FAutomationTestBase& Test, const TCHAR* Id, bool bUp)
	{
		const FString				   What = FString::Printf(TEXT("%s %s"), Id, bUp ? TEXT("up") : TEXT("down"));
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
		const RammsCurb::FCurbSchedule S = PlanAndLog(Test, In, *What);
		if (!Test.TestTrue(FString::Printf(TEXT("%s planned"), *What), S.IsValid()))
		{
			return;
		}
		PlanDryRunOf(Test, What, In, S);
	}
} // namespace

	#define RAMMS_CURB_DRY_RUN(Name, Id, bUp)                                                \
		IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbDryRun##Name, "Ramms.Curb.DryRun." #Name, \
			EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)        \
		bool FRammsCurbDryRun##Name::RunTest(const FString& Parameters)                      \
		{                                                                                    \
			PlanDryRun(*this, TEXT(Id), bUp);                                                \
			return true;                                                                     \
		}

RAMMS_CURB_DRY_RUN(SquareUp, "Square", true)
RAMMS_CURB_DRY_RUN(SquareDown, "Square", false)
RAMMS_CURB_DRY_RUN(Oblique30Up, "Oblique30", true)
RAMMS_CURB_DRY_RUN(Oblique30Down, "Oblique30", false)
RAMMS_CURB_DRY_RUN(ObliqueNeg30Up, "ObliqueNeg30", true)
RAMMS_CURB_DRY_RUN(ObliqueNeg30Down, "ObliqueNeg30", false)
RAMMS_CURB_DRY_RUN(RoadFallsUp, "RoadFalls", true)
RAMMS_CURB_DRY_RUN(RoadFallsDown, "RoadFalls", false)
RAMMS_CURB_DRY_RUN(StreetGradeDown, "StreetGrade", false)
RAMMS_CURB_DRY_RUN(SidewalkRisesUp, "SidewalkRises", true)
RAMMS_CURB_DRY_RUN(SidewalkRisesDown, "SidewalkRises", false)
RAMMS_CURB_DRY_RUN(SidewalkTwistedUp, "SidewalkTwisted", true)
RAMMS_CURB_DRY_RUN(SidewalkTwistedDown, "SidewalkTwisted", false)

	#undef RAMMS_CURB_DRY_RUN

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbDryRunRoadRisesTilted,
	"Ramms.Curb.DryRun.RoadRisesTilted",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbDryRunRoadRisesTilted::RunTest(const FString& Parameters)
{
	// A tilted plan dry-run with its tilt: the legs reach for their surfaces
	// from the tilted base, and the base the lagging support legs give stays
	// within 0.5 deg of the planned attitude.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("RoadRises"), true));
	In.Tuning.MaxPlannedTiltDeg = 6.0f;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("RoadRises up"));
	if (!TestEqual(TEXT("tilted"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("tilt"))))
	{
		return true;
	}
	PlanDryRunOf(*this, TEXT("RoadRises up"), In, S);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbDryRunPlannedStop,
	"Ramms.Curb.DryRun.PlannedStop",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbDryRunPlannedStop::RunTest(const FString& Parameters)
{
	// A plan with planned stops dry-run: the robot brakes onto each, rests while
	// the centre wheels and the chassis re-pose, and goes on -- no other stop,
	// nothing violated.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.Tuning.MinSpeedFraction = 0.8f;
	In.Tuning.MaxPlannedTiltDeg = 0.0f;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, floor 80 %"));
	if (!TestEqual(TEXT("a planned stop"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("planned stop"))))
	{
		return true;
	}
	double Dwell = 0.0;
	bool   bOnlyAtStops = true;
	for (const RammsCurb::FScheduleSample& Sm : S.Samples)
	{
		Dwell += Sm.bStop ? Sm.DwellSeconds : 0.0;
		bOnlyAtStops = bOnlyAtStops && (Sm.bStop || Sm.DwellSeconds == 0.0);
	}
	TestTrue(TEXT("a dwell only at a stop"), bOnlyAtStops);
	TestTrue(FString::Printf(TEXT("the stops rest a while (%.2f s)"), Dwell), Dwell > 0.0);
	PlanCheckRates(*this, In, S, TEXT("Square up, floor 80 %"));
	PlanDryRunOf(*this, TEXT("Square up, floor 80 %"), In, S);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerTiltProfileBlends,
	"Ramms.Curb.Planner.TiltProfileBlends",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerTiltProfileBlends::RunTest(const FString& Parameters)
{
	// Two stretches leaning the same way, closer than two easings: straight from
	// the larger to the smaller (no stop at the larger's level, no dip), the
	// base's turn (pitch and roll together) within the rate and its change
	// everywhere; level before the first and after the last. Then too close
	// for even that at the speed: a gap named, and the speed that would let
	// it.
	const double Rate = 3.0, Accel = 4.0;
	const int32	 N = 400;
	auto		 Run = [&](double Speed, TArray<FVector2D>& Out, TArray<RammsCurb::FTiltGap>& Tight, uint8 Mode = 0) {
		TArray<double> Seconds, S;
		for (int32 k = 0; k < N; ++k)
		{
			Seconds.Add(k / Speed);
			S.Add(k);
		}
		const RammsCurb::FTiltHold Holds[2] = { { 120, 165, FVector2D(3.5, -3.5) }, { 203, 260, FVector2D(1.25, -1.25) } };
		const uint8				   Modes[3] = { Mode, Mode, Mode };
		return RammsCurb::TiltProfile(Seconds, S, Holds, Rate, Accel, Out, &Tight, Modes);
	};
	// The base's turn (pitch and roll together) within the rate and its
	// change at every sample, at Speed; the largest rate of either axis and of
	// the two together.
	auto Smooth = [&](const TArray<FVector2D>& T, double Speed, double* OutAxis = nullptr, double* OutTotal = nullptr) {
		const double D = 1.0 / Speed;
		bool		 bOk = true;
		double		 Axis = 0.0, Total = 0.0;
		for (int32 k = 1; k < T.Num(); ++k)
		{
			const FVector2D R = (T[k] - T[k - 1]) / D;
			Axis = FMath::Max(Axis, R.GetAbsMax());
			Total = FMath::Max(Total, R.Size());
			bOk = bOk && R.Size() <= Rate * (1.0 + 1e-9) + 1e-9;
			if (k > 1)
			{
				bOk = bOk && ((T[k] - 2.0 * T[k - 1] + T[k - 2]) / (D * D)).Size() <= Accel * (1.0 + 1e-9) + 1e-9;
			}
		}
		if (OutAxis)
		{
			*OutAxis = Axis;
		}
		if (OutTotal)
		{
			*OutTotal = Total;
		}
		return bOk;
	};
	TArray<FVector2D>			Tilt;
	TArray<RammsCurb::FTiltGap> Tight;
	TestTrue(TEXT("at 20 cm/s every easing fits"), Run(20.0, Tilt, Tight));
	TestEqual(TEXT("none too tight"), Tight.Num(), 0);
	int32 Bad = 0;
	for (int32 k = 0; k < N; ++k)
	{
		for (int32 a = 0; a < 2; ++a)
		{
			const double V = a == 0 ? Tilt[k].X : Tilt[k].Y;
			const double Sign = a == 0 ? 1.0 : -1.0;
			if (k >= 120 && k <= 165 && !FMath::IsNearlyEqual(V, 3.5 * Sign, 1e-12))
			{
				++Bad;
			}
			if (k >= 203 && k <= 260 && !FMath::IsNearlyEqual(V, 1.25 * Sign, 1e-12))
			{
				++Bad;
			}
			if (k > 165 && k < 203 && (FMath::Abs(V) < 1.25 - 1e-12 || FMath::Abs(V) > 3.5 + 1e-12))
			{
				++Bad;
			}
		}
	}
	TestEqual(TEXT("held exactly, and between the two levels between them"), Bad, 0);
	TestTrue(TEXT("within the rate and its change"), Smooth(Tilt, 20.0));
	TestTrue(TEXT("level at either end"), Tilt[0].IsNearlyZero(1e-12) && Tilt.Last().IsNearlyZero(1e-12));
	// Out of the larger early: already easing at the sample after it.
	TestTrue(FString::Printf(TEXT("easing out of the larger tilt as it ends (%.4f)"), Tilt[166].X), Tilt[166].X < 3.5 && Tilt[166].X > 3.4);
	// At 35 cm/s the 38 cm between them is 1.09 s, under the 1.81 s the change
	// (3.18 deg of turn) takes; at 20 cm/s, 1.90 s, it fits.
	TestFalse(TEXT("at 35 cm/s it does not fit"), Run(35.0, Tilt, Tight));
	if (TestEqual(TEXT("one gap"), Tight.Num(), 1))
	{
		const double Need = RammsCurb::SCurveSeconds((FVector2D(3.5, -3.5) - FVector2D(1.25, -1.25)).Size(), Rate, Accel);
		TestEqual(TEXT("between the stretches"), Tight[0].First, 165);
		TestEqual(TEXT("to the next"), Tight[0].Last, 203);
		TestNearlyEqual(TEXT("needing the change's time"), Tight[0].NeedSeconds, Need, 1e-9);
		TestNearlyEqual(TEXT("and fitting at 38 cm over that"), Tight[0].CapCmS, 38.0 / Need, 1e-9);
	}
	// Not hurried but run into the stretches -- within the limits still:
	// centred on the gap (into both), ending as the later begins (into the
	// earlier only), beginning as the earlier ends (into the later only).
	TestTrue(TEXT("centred: within the limits"), Smooth(Tilt, 35.0));
	TestTrue(TEXT("centred: into both stretches"), Tilt[165].X < 3.5 - 1e-6 && Tilt[203].X > 1.25 + 1e-6);
	TArray<RammsCurb::FTiltGap> Ignored;
	Run(35.0, Tilt, Ignored, 1);
	TestTrue(TEXT("late: within the limits"), Smooth(Tilt, 35.0));
	TestTrue(TEXT("late: the later stretch whole, into the earlier"), FMath::IsNearlyEqual(Tilt[203].X, 1.25, 1e-12) && Tilt[165].X < 3.5 - 1e-6);
	Run(35.0, Tilt, Ignored, 2);
	TestTrue(TEXT("early: within the limits"), Smooth(Tilt, 35.0));
	TestTrue(TEXT("early: the earlier stretch whole, into the later"), FMath::IsNearlyEqual(Tilt[165].X, 3.5, 1e-12) && Tilt[203].X > 1.25 + 1e-6);

	// Between two tilts that turn pitch and roll different ways -- +3 / +1
	// then +1 / +3 -- the base goes along the straight way between them
	// (pitch plus roll stays 4), never leaning further than either; each axis
	// on its own S-curve, out of its larger early and into its larger late,
	// would dip towards +1 / +1 between them. The easing is timed by the whole
	// turn: a diagonal tilt eased in from level turns the base (pitch and roll
	// together) at the rate, each axis at 1 / sqrt(2) of it.
	{
		TArray<double> Seconds, S;
		for (int32 k = 0; k < N; ++k)
		{
			Seconds.Add(k / 10.0);
			S.Add(k);
		}
		const RammsCurb::FTiltHold Holds[2] = { { 150, 180, FVector2D(3.0, 1.0) }, { 200, 230, FVector2D(1.0, 3.0) } };
		TArray<FVector2D>		   Way;
		RammsCurb::TiltProfile(Seconds, S, Holds, Rate, Accel, Way);
		bool   bStraight = true;
		double MostOff = 0.0;
		for (int32 k = 181; k < 200; ++k)
		{
			bStraight = bStraight && FMath::IsNearlyEqual(Way[k].X + Way[k].Y, 4.0, 1e-9);
			MostOff = FMath::Max(MostOff, RammsCurb::InclinationDeg(Way[k].X, Way[k].Y));
		}
		TestTrue(TEXT("between two tilts: along the straight way (pitch + roll 4)"), bStraight);
		TestTrue(FString::Printf(TEXT("between two tilts: inclined at most %.4f deg, either end %.4f"), MostOff, RammsCurb::InclinationDeg(3.0, 1.0)),
			MostOff <= RammsCurb::InclinationDeg(3.0, 1.0) + 1e-9);
		TestTrue(TEXT("between two tilts: within the rate and its change"), Smooth(Way, 10.0));
		const RammsCurb::FTiltHold Diag[1] = { { 150, 180, FVector2D(2.0, 2.0) } };
		TArray<FVector2D>		   In;
		RammsCurb::TiltProfile(Seconds, S, Diag, Rate, Accel, In);
		double Axis = 0.0, Total = 0.0;
		TestTrue(TEXT("diagonal: within the rate and its change"), Smooth(In, 10.0, &Axis, &Total));
		TestTrue(FString::Printf(TEXT("diagonal: the base turning at the rate (%.4f), pitch and roll each at 1 / sqrt(2) of it (%.4f)"), Total, Axis),
			FMath::IsNearlyEqual(Total, Rate, 0.02) && FMath::IsNearlyEqual(Axis, Rate / UE_DOUBLE_SQRT_2, 0.01));
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerTiltCandidatesOrder,
	"Ramms.Curb.Planner.TiltCandidatesOrder",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerTiltCandidatesOrder::RunTest(const FString& Parameters)
{
	// The tilts of one size are one inclination -- the base's total tilt, not
	// its larger axis -- on a ring about the grid apart along it: the four
	// along the axes first, then by how far they lean from the nearest axis,
	// the diagonals last.
	const TArray<FVector2D> C = RammsCurb::TiltCandidates(1.0, 0.25);
	// A quarter of the ring is pi/2 x 1.0 deg long: ceil(6.28) = 7 steps.
	TestEqual(TEXT("the ring about 0.25 deg apart"), C.Num(), 28);
	bool bOnRing = true, bUnique = true;
	for (int32 i = 0; i < C.Num(); ++i)
	{
		bOnRing = bOnRing && FMath::IsNearlyEqual(RammsCurb::InclinationDeg(C[i].X, C[i].Y), 1.0, 1e-9);
		for (int32 j = 0; j < i; ++j)
		{
			bUnique = bUnique && !C[i].Equals(C[j], 1e-9);
		}
	}
	TestTrue(TEXT("every one inclines the base 1.0 deg"), bOnRing);
	TestTrue(TEXT("no tilt twice"), bUnique);
	bool bAxesFirst = C.Num() >= 4;
	for (int32 i = 0; i < 4 && i < C.Num(); ++i)
	{
		bAxesFirst = bAxesFirst && FMath::Min(FMath::Abs(C[i].X), FMath::Abs(C[i].Y)) == 0.0 && FMath::Max(FMath::Abs(C[i].X), FMath::Abs(C[i].Y)) == 1.0;
	}
	TestTrue(TEXT("along the axes first, exactly"), bAxesFirst);
	// How far each leans from the nearest axis (deg of azimuth, in tan space).
	auto FromAxis = [](const FVector2D& D) {
		const double A = FMath::RadiansToDegrees(FMath::Atan2(FMath::Abs(FMath::Tan(FMath::DegreesToRadians(D.Y))), FMath::Abs(FMath::Tan(FMath::DegreesToRadians(D.X)))));
		return FMath::Min(A, 90.0 - A);
	};
	bool bOrdered = true;
	for (int32 i = 1; i < C.Num(); ++i)
	{
		bOrdered = bOrdered && FromAxis(C[i]) >= FromAxis(C[i - 1]) - 1e-9;
	}
	TestTrue(TEXT("never nearer an axis than the one before"), bOrdered);
	TestTrue(FString::Printf(TEXT("the last within half a step of a diagonal (%.2f deg from an axis)"), FromAxis(C.Last())),
		C.Num() > 0 && FromAxis(C.Last()) >= 45.0 - 0.5 * 90.0 / 7.0 - 1e-9);
	// A larger ring has more of them, still about the grid apart.
	TestEqual(TEXT("5 deg: 4 x ceil(31.4)"), RammsCurb::TiltCandidates(5.0, 0.25).Num(), 128);
	TestEqual(TEXT("nothing at 0"), RammsCurb::TiltCandidates(0.0, 0.25).Num(), 0);
	// A tilt made larger keeps the way it leans.
	const FVector2D Larger = RammsCurb::TiltAtInclination(FVector2D(1.0, -2.0), 4.0);
	TestTrue(FString::Printf(TEXT("made 4 deg: (%+.4f, %+.4f)"), Larger.X, Larger.Y),
		FMath::IsNearlyEqual(RammsCurb::InclinationDeg(Larger.X, Larger.Y), 4.0, 1e-9) && Larger.X > 0.0 && Larger.Y < 0.0
			&& FMath::IsNearlyEqual(FMath::Tan(FMath::DegreesToRadians(Larger.Y)) / FMath::Tan(FMath::DegreesToRadians(Larger.X)),
				FMath::Tan(FMath::DegreesToRadians(-2.0)) / FMath::Tan(FMath::DegreesToRadians(1.0)), 1e-9));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerTiltEscalation,
	"Ramms.Curb.Planner.TiltEscalation",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerTiltEscalation::RunTest(const FString& Parameters)
{
	// The tilt search's order (SearchTilts): every try by the inclination it
	// comes to, least first; of one size a least tilt before one made larger;
	// a candidate's escalations only once its least tilt's plan has failed; a
	// tilt set planned once never again; none over the limit.
	using namespace RammsCurb;
	const double Steps[] = { 0.25, 0.5, 1.0 };
	auto		 AllStand = [](int32, int32, const FVector2D&) { return true; };
	auto		 Name = [](const FTiltTry& T) { return FString::Printf(TEXT("%d+%.2f"), T.Candidate, T.More); };
	auto		 Join = [](const TArray<FString>& A) { return FString::Join(A, TEXT(" ")); };
	// Two candidates, one stretch each, whose least tilts incline the base 2.0
	// and 2.25 deg. The first verifies only 0.5 larger, the second at its
	// least: the second's 2.25 is taken -- before the first's 2.0 made 0.25
	// larger, which comes to the same.
	{
		const TArray<FTiltSearchCandidate> C = { { 0, ETiltPick::Ring, { FVector2D(2.0, 0.0) } }, { 1, ETiltPick::Ring, { FVector2D(0.0, 2.25) } } };
		TArray<FString>					   Order;
		const FTiltSearchResult			   R = SearchTilts(C, 3.5, 0.25, Steps, 99, AllStand, [&](const FTiltTry& T, TArray<int32>& Failing) {
			   Order.Add(Name(T));
			   Failing = { 0 };
			   return T.Candidate == 1 ? T.More == 0.0 : T.More >= 0.5;
		   });
		TestTrue(TEXT("the second candidate's least tilt is taken"), R.bFound && R.Planned.Candidate == 1 && R.Planned.More == 0.0 && R.Planned.Size == 2.25);
		TestEqual(TEXT("planned after the first's least tilt only"), Join(Order), FString(TEXT("0+0.00 1+0.00")));
	}
	// A candidate whose least tilt is far larger comes after the others made
	// larger to less than it: 1.0 deg made 0.25, 0.5 and 1.0 larger is tried
	// before another candidate's 3.0; at a limit of 3.5 that one's 1.0 larger
	// is cut (named), and a tilt set two ways agree on is planned once.
	{
		const TArray<FTiltSearchCandidate> C = { { 0, ETiltPick::Ring, { FVector2D(1.0, 0.0) } }, { 1, ETiltPick::Ring, { FVector2D(3.0, 0.0) } } };
		TArray<FString>					   Order;
		const FTiltSearchResult			   R = SearchTilts(C, 3.5, 0.25, Steps, 99, AllStand, [&](const FTiltTry& T, TArray<int32>& Failing) {
			   Order.Add(Name(T));
			   Failing = { 0 };
			   return false;
		   });
		TestFalse(TEXT("nothing verifies"), R.bFound);
		TestEqual(TEXT("by the inclination they come to, each once"), Join(Order), FString(TEXT("0+0.00 0+0.25 0+0.50 0+1.00 1+0.00 1+0.25 1+0.50")));
		TestEqual(TEXT("seven plans"), R.Plans, 7);
		TestNearlyEqual(TEXT("the least tilt over the limit not tried: 4.0"), R.CutDeg, 4.0, 1e-9);
		TestFalse(TEXT("not cut short"), R.bCapped);
	}
	// A least tilt over the limit is not tried, and named.
	{
		const TArray<FTiltSearchCandidate> C = { { 0, ETiltPick::Ring, { FVector2D(0.0, -4.0) } } };
		int32							   Plans = 0;
		const FTiltSearchResult			   R = SearchTilts(C, 3.5, 0.25, Steps, 99, AllStand, [&](const FTiltTry&, TArray<int32>&) { return ++Plans < 0; });
		TestTrue(TEXT("over the limit: no plan, 4.0 named"), !R.bFound && Plans == 0 && FMath::IsNearlyEqual(R.CutDeg, 4.0, 1e-9));
	}
	// What a candidate's escalation comes to: its stretches' inclinations 1.5,
	// 2.75 and 0.25, the first failing. Made 1.0 larger it is still the 2.75 of
	// the second stretch -- tried at that size, before another candidate's
	// 3.0; made 1.5 larger it comes to 3.0, after that candidate's least tilt.
	{
		const double					   Big[] = { 1.0, 1.5 };
		const TArray<FTiltSearchCandidate> C = { { 0, ETiltPick::Ring, { FVector2D(1.5, 0.0), FVector2D(0.0, 2.75), FVector2D(0.25, 0.0) } },
			{ 1, ETiltPick::Ring, { FVector2D(3.0, 0.0) } } };
		TArray<FString>					   Order;
		TArray<double>					   Sizes;
		SearchTilts(C, 5.0, 0.25, Big, 99, AllStand, [&](const FTiltTry& T, TArray<int32>& Failing) {
			Order.Add(Name(T));
			Sizes.Add(T.Size);
			Failing = { 0 };
			return false;
		});
		TestEqual(TEXT("the least, its 2.75 made larger, the other's 3.0, then its 3.0, then the other's made larger"), Join(Order),
			FString(TEXT("0+0.00 0+1.00 1+0.00 0+1.50 1+1.00 1+1.50")));
		TestTrue(TEXT("at 2.75, 2.75, 3.0, 3.0, 4.0 and 4.5"), Sizes.Num() == 6 && FMath::IsNearlyEqual(Sizes[1], 2.75, 1e-9) && FMath::IsNearlyEqual(Sizes[3], 3.0, 1e-9) && FMath::IsNearlyEqual(Sizes[4], 4.0, 1e-9) && FMath::IsNearlyEqual(Sizes[5], 4.5, 1e-9));
	}
	// Two picks of one candidate plan, both verifying: the square's 3.55 deg
	// (+2.25 / +2.75) goes before the ring's 3.75, a fifth of a degree more;
	// a square's 3.748 (-3.0 / +2.25) is alike to the ring's 3.75, and the
	// ring's goes first.
	{
		const FVector2D					   Ring375 = TiltAtInclination(FVector2D(1.0, 1.7), 3.75);
		const TArray<FTiltSearchCandidate> C = { { 0, ETiltPick::Ring, { Ring375 } }, { 0, ETiltPick::Square, { FVector2D(2.25, 2.75) } } };
		const FTiltSearchResult			   R = SearchTilts(C, 5.0, 0.25, Steps, 99, AllStand, [&](const FTiltTry&, TArray<int32>&) { return true; });
		TestTrue(FString::Printf(TEXT("the square's 3.55 first (%.3f)"), R.Planned.Size), R.bFound && R.Planned.Candidate == 1);
		const TArray<FTiltSearchCandidate> D = { { 0, ETiltPick::Ring, { Ring375 } }, { 0, ETiltPick::Square, { FVector2D(-3.0, 2.25) } } };
		const FTiltSearchResult			   Q = SearchTilts(D, 5.0, 0.25, Steps, 99, AllStand, [&](const FTiltTry&, TArray<int32>&) { return true; });
		TestTrue(FString::Printf(TEXT("a square's 3.748 alike to the ring's 3.75: the ring's first (%.4f)"), Q.Planned.Size), Q.bFound && Q.Planned.Candidate == 0);
	}
	// At most MaxPlans larger tries, the least inclined first, and saying so;
	// every candidate's least tilt is planned regardless -- a far larger one
	// that verifies is found past the cap, never left for a planned stop.
	{
		const TArray<FTiltSearchCandidate> C = { { 0, ETiltPick::Ring, { FVector2D(1.0, 0.0) } }, { 1, ETiltPick::Ring, { FVector2D(3.0, 0.0) } } };
		TArray<FString>					   Order;
		const FTiltSearchResult			   R = SearchTilts(C, 3.5, 0.25, Steps, 2, AllStand, [&](const FTiltTry& T, TArray<int32>& Failing) {
			   Order.Add(Name(T));
			   Failing = { 0 };
			   return false;
		   });
		TestTrue(TEXT("two larger tries, then cut short"), !R.bFound && R.Plans == 4 && R.bCapped);
		TestEqual(TEXT("the two least inclined larger ones, and every least tilt"), Join(Order), FString(TEXT("0+0.00 0+0.25 0+0.50 1+0.00")));
		const FTiltSearchResult Late = SearchTilts(C, 3.5, 0.25, Steps, 2, AllStand, [&](const FTiltTry& T, TArray<int32>& Failing) {
			Failing = { 0 };
			return T.Candidate == 1 && T.More == 0.0;
		});
		TestTrue(TEXT("a least tilt past the cap that verifies is taken"), Late.bFound && Late.Planned.Candidate == 1 && Late.Planned.More == 0.0);
	}

	// A stretch made larger takes a tilt of its larger inclination that keeps
	// a pose, not its found tilt made larger: one that keeps a pose wherever
	// the roll is at least 3 deg, found at (+1.0, +2.57) on the ring of 2.75,
	// is (0, +3.0) at 3.0 -- not (+1.09, +2.80).
	{
		FVector2D  At = FVector2D::ZeroVector;
		const bool bFound = RammsCurb::LeastInclinationAt(3.0, 0.25, [](const FVector2D& D) { return D.Y >= 3.0 - 1e-9; }, At);
		TestTrue(FString::Printf(TEXT("the least inclination at 3.0 deg: (%+.2f, %+.2f)"), At.X, At.Y), bFound && At.Equals(FVector2D(0.0, 3.0), 1e-9));
		TestFalse(TEXT("none when nothing of that size keeps a pose"),
			RammsCurb::LeastInclinationAt(3.0, 0.25, [](const FVector2D&) { return false; }, At));
		// Of the ring's tilts that keep a pose, the one furthest from one that
		// does not: where pitch and roll must both be at least 1 deg, the arc
		// that stands runs from about 20 to 70 deg round the ring, and the
		// tilt taken is its middle, near the diagonal -- not the first of the
		// arc in the ring's order (about +2.75 / +1.2).
		const bool bArc = RammsCurb::LeastInclinationAt(3.0, 0.25, [](const FVector2D& D) { return D.X >= 1.0 && D.Y >= 1.0; }, At);
		TestTrue(FString::Printf(TEXT("the middle of the arc that stands: (%+.2f, %+.2f)"), At.X, At.Y),
			bArc && At.X >= 1.0 && At.Y >= 1.0 && FMath::Abs(At.X - At.Y) < 0.25 && FMath::IsNearlyEqual(RammsCurb::InclinationDeg(At.X, At.Y), 3.0, 1e-9));
		// A ring that stands all round: the first, along an axis.
		RammsCurb::LeastInclinationAt(3.0, 0.25, [](const FVector2D&) { return true; }, At);
		TestTrue(FString::Printf(TEXT("all round: the first (%+.2f, %+.2f)"), At.X, At.Y), At.Equals(FVector2D(3.0, 0.0), 1e-9));
	}

	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerTiltPicks,
	"Ramms.Curb.Planner.TiltPicks",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerTiltPicks::RunTest(const FString& Parameters)
{
	// The square of a larger axis: the four along the axes first, then
	// leaning further from them a grid step of the smaller axis at a time,
	// the corners last; every one that large on its larger axis.
	using namespace RammsCurb;
	const TArray<FVector2D> Sq = SquareCandidates(1.0, 0.25);
	TestEqual(TEXT("4 + 3 x 8 + 4 of them"), Sq.Num(), 32);
	bool bSize = true, bOrder = true;
	for (int32 i = 0; i < Sq.Num(); ++i)
	{
		bSize = bSize && PickSize(ETiltPick::Square, Sq[i]) == 1.0;
		bOrder = bOrder && (i == 0 || FMath::Min(FMath::Abs(Sq[i].X), FMath::Abs(Sq[i].Y)) >= FMath::Min(FMath::Abs(Sq[i - 1].X), FMath::Abs(Sq[i - 1].Y)));
	}
	TestTrue(TEXT("each 1.0 on its larger axis"), bSize);
	TestTrue(TEXT("never nearer an axis than the one before"), bOrder);
	TestTrue(TEXT("along the axes first"), Sq.Num() > 3 && Sq[0] == FVector2D(1.0, 0.0) && Sq[3] == FVector2D(0.0, -1.0));

	// Where a stretch keeps a pose only pitched 1.8 deg nose down or more and
	// rolled 1.5 or more: the square's least is -2.0 / +1.5 (its larger axis
	// 2.0, 2.4993 deg of inclination) -- a grid value of each axis -- and the
	// ring's least on the ring of 2.5, the middle of its arc that stands.
	auto	   Stands = [](const FVector2D& D) { return D.X <= -1.8 && D.Y >= 1.5; };
	FVector2D  Square, Ring;
	const bool bSquare = PickLeastTilt(ETiltPick::Square, 0.25, 5.0, Stands, Square);
	const bool bRing = PickLeastTilt(ETiltPick::Ring, 0.25, 5.0, Stands, Ring);
	TestTrue(FString::Printf(TEXT("the square's least: (%+.3f, %+.3f)"), Square.X, Square.Y), bSquare && Square == FVector2D(-2.0, 1.5));
	TestTrue(FString::Printf(TEXT("the ring's least: (%+.3f, %+.3f), %.3f deg"), Ring.X, Ring.Y, InclinationDeg(Ring.X, Ring.Y)),
		bRing && Stands(Ring) && FMath::IsNearlyEqual(InclinationDeg(Ring.X, Ring.Y), 2.5, 1e-9));
	TestNearlyEqual(TEXT("sizes: the square's its larger axis"), PickSize(ETiltPick::Square, Square), 2.0, 1e-12);
	TestNearlyEqual(TEXT("sizes: the ring's its inclination"), PickSize(ETiltPick::Ring, Ring), 2.5, 1e-9);
	// The square never takes a tilt inclining the base over the limit: at 2.4
	// its 2.0 has none (-2.0 / +1.5 inclines it 2.4993).
	FVector2D Out;
	TestFalse(TEXT("none within a 2.4 deg limit"), PickTiltAt(ETiltPick::Square, 2.0, 0.25, 2.4, Stands, Out));
	// Made larger, each keeps the way it leans: the square by its larger axis,
	// the ring by its inclination.
	TestTrue(TEXT("the square's made 2.5 on its larger axis"), ScaledTilt(ETiltPick::Square, Square, 2.5).Equals(FVector2D(-2.5, 1.875), 1e-12));
	const FVector2D R3 = ScaledTilt(ETiltPick::Ring, Ring, 3.0);
	TestTrue(TEXT("the ring's made 3.0 deg of inclination"), FMath::IsNearlyEqual(InclinationDeg(R3.X, R3.Y), 3.0, 1e-9) && R3.X < 0.0 && R3.Y > 0.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerTiltSearchSharedRoll,
	"Ramms.Curb.Planner.TiltSearchSharedRoll",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerTiltSearchSharedRoll::RunTest(const FString& Parameters)
{
	// Two stretches whose plan verifies only when they share their roll (the
	// easing between them turning the pitch alone): the first keeps a pose
	// rolled 1.5 deg or more and not pitched nose up, the second only pitched
	// 1.8 nose down or more and rolled 1.5 or more. Each stretch's least by
	// the ring -- (0, +1.5) and the middle of the second's arc on the ring of
	// 2.5, rolled about +1.59 -- do not share it, nor any of those made
	// larger; the square's -- (0, +1.5) and (-2.0, +1.5) -- do. The search
	// tries both picks, the least inclined first (by the 0.25 deg step the
	// inclination lies in; of one step the ring's first), and takes the
	// square's: 2.4993 deg, in the second plan.
	using namespace RammsCurb;
	const double Steps[] = { 0.25, 0.5, 1.0 };
	auto		 Stands = [](int32 Stretch, const FVector2D& D) {
		return Stretch == 0 ? D.Y >= 1.5 - 1e-12 && D.X <= 1e-12 : D.X <= -1.8 && D.Y >= 1.5;
	};
	auto Least = [&](ETiltPick Pick) {
		FTiltSearchCandidate C;
		C.Pick = Pick;
		for (int32 r = 0; r < 2; ++r)
		{
			FVector2D T = FVector2D::ZeroVector;
			TestTrue(TEXT("each stretch has a least tilt"), PickLeastTilt(Pick, 0.25, 3.0, [&](const FVector2D& D) { return Stands(r, D); }, T));
			C.Tilts.Add(T);
		}
		return C;
	};
	const FTiltSearchCandidate ByRing = Least(ETiltPick::Ring), BySquare = Least(ETiltPick::Square);
	auto					   Verifies = [&](const FTiltTry& T, TArray<int32>& Failing) {
		  Failing = { 0, 1 };
		  return Stands(0, T.Tilts[0]) && Stands(1, T.Tilts[1]) && FMath::Abs(T.Tilts[0].Y - T.Tilts[1].Y) < 1e-9;
	};
	auto							   StandsC = [&](int32, int32 r, const FVector2D& D) { return Stands(r, D); };
	const TArray<FTiltSearchCandidate> RingOnly = { ByRing };
	const FTiltSearchResult			   A = SearchTilts(RingOnly, 3.0, 0.25, Steps, 99, StandsC, Verifies);
	TestFalse(FString::Printf(TEXT("by the ring alone, no plan within 3 deg (%d tried)"), A.Plans), A.bFound);
	const TArray<FTiltSearchCandidate> Both = { ByRing, BySquare };
	const FTiltSearchResult			   B = SearchTilts(Both, 3.0, 0.25, Steps, 99, StandsC, Verifies);
	const FVector2D					   P0 = B.Planned.Tilts.Num() > 0 ? B.Planned.Tilts[0] : FVector2D::ZeroVector;
	const FVector2D					   P1 = B.Planned.Tilts.Num() > 1 ? B.Planned.Tilts[1] : FVector2D::ZeroVector;
	TestTrue(FString::Printf(TEXT("by both: the square's, sharing its roll (%+.2f/%+.2f, %+.2f/%+.2f)"), P0.X, P0.Y, P1.X, P1.Y),
		B.bFound && B.Planned.Candidate == 1 && B.Planned.More == 0.0);
	TestTrue(FString::Printf(TEXT("at %.4f deg, in the second plan (%d), after the ring's of the same step"), B.Planned.Size, B.Plans),
		FMath::IsNearlyEqual(B.Planned.Size, InclinationDeg(-2.0, 1.5), 1e-9) && B.Plans == 2);
	TestNearlyEqual(TEXT("2.4993 deg is alike to 2.5 (TiltOrderDeg)"), TiltStep(B.Planned.Size, TiltOrderDeg), 2.5, 1e-12);
	TestNearlyEqual(TEXT("2.5 is in its own step"), TiltStep(2.5, TiltOrderDeg), 2.5, 1e-12);
	TestTrue(TEXT("3.55 goes before 3.75"), TiltStep(3.55, TiltOrderDeg) < TiltStep(3.75, TiltOrderDeg));
	TestTrue(TEXT("2.66 goes before 2.75"), TiltStep(2.66, TiltOrderDeg) < TiltStep(2.75, TiltOrderDeg));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerRollingEntry,
	"Ramms.Curb.Planner.RollingEntry",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerRollingEntry::RunTest(const FString& Parameters)
{
	// Rolling in at 35 cm/s with a long level-in (the centre wheels held 20 cm
	// up in the drive stance): the plan starts at the entry speed and asks no
	// harder braking than Deceleration -- the level-in's cap is reached on the
	// braking curve, not at once -- and its dry run, from 35 cm/s, keeps it.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	for (const int32 Leg : { PlanCL, PlanCR })
	{
		In.Legs[Leg].Measured.Y += 20.0;
		In.Legs[Leg].bOffGround = true;
	}
	In.EntrySpeedCmS = 35.0;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, rolling in"));
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	TestNearlyEqual(TEXT("from the entry speed"), S.Samples[0].V, 35.0, 1e-6);
	const double Dec = In.Tuning.Deceleration;
	bool		 bBrake = true;
	bool		 bCapped = false;
	for (const RammsCurb::FScheduleSample& Sm : S.Samples)
	{
		bBrake = bBrake && Sm.V >= FMath::Sqrt(FMath::Max(0.0, 35.0 * 35.0 - 2.0 * Dec * Sm.S)) - 0.01;
		bCapped = bCapped || (Sm.S <= S.LevelFromS && Sm.V < 35.0 - 1.0);
	}
	TestTrue(TEXT("never slower than braking at Deceleration from it"), bBrake);
	TestTrue(TEXT("and slowed for the level-in"), bCapped);
	// The level-in: as long as it takes, unless the floor holds it shorter.
	double Seconds = 0.0;
	for (int32 k = 1; k < S.Samples.Num() && k <= FMath::RoundToInt(S.LevelFromS / S.SampleCm); ++k)
	{
		Seconds += S.SampleCm / FMath::Max(0.5, 0.5 * (S.Samples[k].V + S.Samples[k - 1].V));
	}
	TestTrue(FString::Printf(TEXT("the level-in has its %.2f s (%.2f)"), S.LevelInSeconds, Seconds), Seconds >= S.LevelInSeconds - 0.02);
	PlanDryRunOf(*this, TEXT("Square up, rolling in"), In, S);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerCrankRateLengthensLift,
	"Ramms.Curb.Planner.CrankRateLengthensLift",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerCrankRateLengthensLift::RunTest(const FString& Parameters)
{
	// Corners whose cranks may turn only 0.6 rad/s (well under LegSpeed 30 on
	// the made-up 4-bar): their lifts begin earlier and their landings take
	// longer than with no limit.
	const RammsCurb::FPlannerInput Free = PlanOn(PlanScenario(TEXT("Square"), true));
	RammsCurb::FPlannerInput	   Slow = Free;
	for (const int32 Leg : { PlanFL, PlanFR, PlanRL, PlanRR })
	{
		Slow.Legs[Leg].MaxCrankRateRadS = 0.6;
	}
	// (Timed whether or not the slower legs still make a plan.)
	const RammsCurb::FCurbSchedule A = RammsCurb::PlanCrossing(Free);
	const RammsCurb::FCurbSchedule B = PlanAndLog(*this, Slow, TEXT("Square up, cranks at 0.6 rad/s"));
	if (!TestTrue(TEXT("both timed"), A.Wheels.Num() == 6 && B.Wheels.Num() == 6))
	{
		return true;
	}
	for (const int32 Leg : { PlanFL, PlanRL })
	{
		TestTrue(FString::Printf(TEXT("%s lifts longer (%.2f s against %.2f)"), PlanLegName[Leg], B.Wheels[Leg].TLift, A.Wheels[Leg].TLift),
			B.Wheels[Leg].TLift > A.Wheels[Leg].TLift + 0.05);
		TestTrue(FString::Printf(TEXT("%s lands longer (%.2f s against %.2f)"), PlanLegName[Leg], B.Wheels[Leg].TPlant, A.Wheels[Leg].TPlant),
			B.Wheels[Leg].TPlant > A.Wheels[Leg].TPlant + 0.01);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerDriveStanceChecked,
	"Ramms.Curb.Planner.DriveStanceChecked",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerDriveStanceChecked::RunTest(const FString& Parameters)
{
	// A drive stance with its rear corners up and its centre wheels a little
	// aft: it keeps more standing still than braking or speeding up. With
	// MinStabilityMargin between the two: standing still, the robot levels in
	// first, before it moves; rolling, at once as it rolls on (the stance over
	// MinLiveStabilityMarginCm); with that floor between the two too, at once
	// holding its speed; with it over both, refused, naming the stance. With
	// room to spare, none of these.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	for (const int32 Leg : { PlanRL, PlanRR })
	{
		In.Legs[Leg].Measured.Y += 8.0;
		In.Legs[Leg].bOffGround = true;
	}
	for (const int32 Leg : { PlanCL, PlanCR })
	{
		In.Legs[Leg].Measured.X = -6.0;
	}
	const RammsCurb::FPlanModel M(In);
	TArray<FVector2D>			XZ;
	uint32						Support = 0;
	for (int32 i = 0; i < 6; ++i)
	{
		XZ.Add(In.Legs[i].Measured);
		Support |= (In.Legs[i].bOffGround ? 0u : 1u) << i;
	}
	const double Dynamic = M.PoseMarginAt(XZ, Support, 0, 0.0, In.OriginZ, 0.0, 0.0, true);
	const double Static = M.PoseMarginAt(XZ, Support, 0, 0.0, In.OriginZ, 0.0, 0.0, false);
	if (!TestTrue(FString::Printf(TEXT("the stance keeps more standing (%.2f cm) than braking or speeding up (%.2f)"), Static, Dynamic),
			Static > Dynamic + 0.2 && Dynamic > In.Tuning.MinLiveStabilityMarginCm))
	{
		return true;
	}
	In.Tuning.MinStabilityMargin = static_cast<float>(0.5 * (Static + Dynamic));
	const RammsCurb::FCurbSchedule Rest = PlanAndLog(*this, In, TEXT("from a marginal stance, standing"));
	TestTrue(TEXT("standing: levels in standing still"), Rest.bLevelInAtRest && Rest.LevelFromS == 0.0);
	TestFalse(TEXT("and is not refused for the stance"), Rest.Summary.Contains(TEXT("drive stance")));
	TestNearlyEqual(TEXT("its margin reported"), Rest.ApproachMarginCm, Dynamic, 1e-9);
	In.EntrySpeedCmS = 20.0;
	const RammsCurb::FCurbSchedule Rolling = PlanAndLog(*this, In, TEXT("from a marginal stance, rolling"));
	TestTrue(TEXT("rolling: levels in at once"), Rolling.bLevelInAtOnce && !Rolling.bLevelInAtRest && !Rolling.bHoldSpeedThroughLevelIn);
	TestFalse(TEXT("and is not refused for the stance"), Rolling.Summary.Contains(TEXT("drive stance")));
	In.Tuning.MinLiveStabilityMarginCm = static_cast<float>(0.5 * (Static + Dynamic));
	In.Tuning.MinStabilityMargin = static_cast<float>(Static + 0.1);
	const RammsCurb::FCurbSchedule Hold = PlanAndLog(*this, In, TEXT("from a marginal stance, rolling, steady only"));
	TestTrue(TEXT("rolling with the floor at a steady speed only: levels in at once, holding its speed"), Hold.bHoldSpeedThroughLevelIn);
	bool bHeld = true;
	for (const RammsCurb::FScheduleSample& Sm : Hold.Samples)
	{
		bHeld = bHeld && (Sm.S > Hold.LevelFromS + 1e-9 || FMath::IsNearlyEqual(Sm.V, 20.0, 0.01));
	}
	TestTrue(TEXT("its speed held through the level-in"), Hold.IsValid() ? bHeld : true);
	In.Tuning.MinLiveStabilityMarginCm = static_cast<float>(Static + 0.1);
	const RammsCurb::FCurbSchedule No = PlanAndLog(*this, In, TEXT("from a stance under the floor, rolling"));
	TestEqual(TEXT("under the floor, rolling: refused"), FString(RammsCurb::PlanClassName(No.Class)), FString(TEXT("refused")));
	TestTrue(TEXT("naming the stance and MinLiveStabilityMarginCm"), No.Summary.Contains(TEXT("drive stance")) && No.Summary.Contains(TEXT("MinLiveStabilityMarginCm")));
	const RammsCurb::FCurbSchedule Ample = RammsCurb::PlanCrossing(PlanOn(PlanScenario(TEXT("Square"), true)));
	TestFalse(TEXT("a stance with room to spare levels in on the way"), Ample.bLevelInAtRest || Ample.bLevelInAtOnce || Ample.bHoldSpeedThroughLevelIn);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerLevelInAtRestWhenSlow,
	"Ramms.Curb.Planner.LevelInAtRestWhenSlow",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerLevelInAtRestWhenSlow::RunTest(const FString& Parameters)
{
	// Standing still on a road falling 6 deg towards the curb in a drive stance
	// pitched 6 deg nose down, the robot levels in as soon as the crossing
	// begins (Back: cm further from the curb than the test terrain's start,
	// negative nearer). Close to the curb its room is too short to level in on the way at
	// the floor speed: it levels in standing still instead, before it moves
	// (Ramms.Curb.LevelInAtRestShare); with the switch off it levels in on the
	// way, as before. Further back it has the room, and levels in on the way
	// either way; rolling, never standing still. No plan a class worse.
	IConsoleVariable* Share = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.LevelInAtRestShare"));
	if (!TestNotNull(TEXT("Ramms.Curb.LevelInAtRestShare"), Share))
	{
		return true;
	}
	const float ShareWas = Share->GetFloat();
	auto		Rank = [](RammsCurb::EPlanClass C) {
		   return C == RammsCurb::EPlanClass::Level ? 3 : (C == RammsCurb::EPlanClass::Tilt ? 2 : (C == RammsCurb::EPlanClass::PlannedStop ? 1 : 0));
	};
	int32 AtRest = 0, OnTheWay = 0;
	for (const double Back : { -25.0, -15.0, 0.0, 40.0, 160.0 })
	{
		RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("RoadFalls"), true));
		In.AttitudeDeg = FVector2D(-6.0, 0.0);
		const FVector2D Was = In.Origin;
		In.Origin -= In.Heading * Back;
		In.OriginZ += In.Terrain.Near.HeightAt(In.Origin) - In.Terrain.Near.HeightAt(Was);
		SetTestCVar(Share, 0.0f);
		const RammsCurb::FCurbSchedule Off = RammsCurb::PlanCrossing(In);
		const float					   ShareOn = ShareWas > 0.0f ? ShareWas : 1.3f;
		SetTestCVar(Share, ShareOn);
		const RammsCurb::FCurbSchedule On = RammsCurb::PlanCrossing(In);
		const FString				   What = FString::Printf(TEXT("%.0f cm back"), Back);
		AddInfo(FString::Printf(TEXT("%s: switch off: %s, level-in by %.1f cm over %.2f s%s; on: %s%s"), *What, RammsCurb::PlanClassName(Off.Class),
			Off.LevelFromS, Off.LevelInSeconds, Off.bLevelInAtRest ? TEXT(" standing still") : TEXT(""), RammsCurb::PlanClassName(On.Class),
			On.bLevelInAtRest ? TEXT(", standing still") : TEXT("")));
		TestFalse(FString::Printf(TEXT("%s: off, the level-in on the way"), *What), Off.bLevelInAtRest);
		TestTrue(FString::Printf(TEXT("%s: no class worse"), *What), Rank(On.Class) >= Rank(Off.Class));
		if (On.bLevelInAtRest)
		{
			++AtRest;
			TestEqual(FString::Printf(TEXT("%s: standing still, level from the start"), *What), On.LevelFromS, 0.0);
			// What the switch holds against: the room on the way at the floor speed
			// from rest (rising at Acceleration) is shorter than the level-in's time.
			const double Floor = In.Tuning.MinSpeedFraction * In.Tuning.DriveSpeed;
			const double Acc = In.Tuning.Acceleration;
			const double C = ShareOn * Floor;
			const double TRise = C / Acc, DRise = 0.5 * Acc * TRise * TRise;
			const double Time = Off.LevelFromS <= DRise ? FMath::Sqrt(2.0 * Off.LevelFromS / Acc) : TRise + (Off.LevelFromS - DRise) / C;
			TestTrue(FString::Printf(TEXT("%s: on the way it would take %.2f s at %.1f cm/s, under the level-in's %.2f s"), *What, Time, C, Off.LevelInSeconds),
				Time < Off.LevelInSeconds);
		}
		else
		{
			++OnTheWay;
		}
		In.EntrySpeedCmS = 20.0;
		const RammsCurb::FCurbSchedule Rolling = RammsCurb::PlanCrossing(In);
		TestFalse(FString::Printf(TEXT("%s, rolling: never standing still"), *What), Rolling.bLevelInAtRest);
	}
	SetTestCVar(Share, ShareWas);
	TestTrue(FString::Printf(TEXT("close: standing still (%d starts)"), AtRest), AtRest > 0);
	TestTrue(FString::Printf(TEXT("further back: on the way (%d starts)"), OnTheWay), OnTheWay > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerPlannedStopRePoses,
	"Ramms.Curb.Planner.PlannedStopRePoses",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerPlannedStopRePoses::RunTest(const FString& Parameters)
{
	// Centre wheels that walk only 2 cm/s, no tilt: rolling, they cannot get
	// where the crossing needs them in time, so the robot stops, rests while
	// they re-pose -- further than they could walk at any speed the plan rolls
	// at -- and goes on. The rest lasts as long as the walk; the dry run makes
	// it.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), false));
	In.Tuning.CenterShiftSpeed = 2.0f;
	In.Tuning.MaxPlannedTiltDeg = 0.0f;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square down, slow centre wheels"));
	if (!TestEqual(TEXT("a planned stop"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("planned stop"))))
	{
		return true;
	}
	double Most = 0.0, Dwell = 0.0;
	for (int32 k = 0; k + 1 < S.Samples.Num(); ++k)
	{
		const RammsCurb::FScheduleSample& A = S.Samples[k];
		const RammsCurb::FScheduleSample& B = S.Samples[k + 1];
		if (!A.bStop)
		{
			continue;
		}
		const double Move = FMath::Max(FMath::Abs(B.X[0] - A.X[0]), FMath::Abs(B.X[1] - A.X[1]));
		Most = FMath::Max(Most, Move);
		Dwell += A.DwellSeconds;
		TestTrue(FString::Printf(TEXT("the rest at %.0f cm lasts the walk (%.2f s for %.1f cm)"), A.S, A.DwellSeconds, Move),
			A.DwellSeconds >= Move / In.Tuning.CenterShiftSpeed - 1e-9);
	}
	// Rolling 1 cm at the floor speed or more, a wheel walks under 0.3 cm.
	TestTrue(FString::Printf(TEXT("the centre wheels re-pose at rest (%.1f cm)"), Most), Most >= 5.0);
	PlanCheckSamples(*this, In, S, TEXT("Square down, slow centre wheels"));
	PlanCheckRates(*this, In, S, TEXT("Square down, slow centre wheels"));
	const RammsCurb::FDryRunResult R = PlanDryRunOf(*this, TEXT("Square down, slow centre wheels"), In, S);
	TestTrue(FString::Printf(TEXT("the dry run rests while they walk (%.1f s, the plan %.1f s)"), R.PlannedDwellSeconds, Dwell),
		R.PlannedDwellSeconds >= 0.9 * (Dwell - S.PlannedStops * (In.Tuning.ServoLagSeconds + RammsCurb::LegSettleSeconds)));
	return true;
}

// --- the executor (Private/Curb/RammsCurbExecutor), closed round a kinematic robot -----

namespace
{
	/** What every executor run keeps: done, never under the floor once risen,
	 *  never stopped, never held; no wheel on the ground in its window, no
	 *  lifted wheel into the terrain, no forbidden set off the ground; the robot
	 *  standing; the base within a degree of the plan. */
	RammsCurb::FExecDryRunResult ExecRunOf(FAutomationTestBase& Test, const FString& What, const RammsCurb::FPlannerInput& In,
		const RammsCurb::FCurbSchedule& S, const RammsCurb::FExecDryRunOptions& Options = RammsCurb::FExecDryRunOptions(),
		bool bExpectFluid = true)
	{
		RammsCurb::FExecDryRunOptions Traced = Options;
		Traced.TraceEvery = 6;
		const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, Traced);
		for (const FString& N : R.Notes)
		{
			Test.AddInfo(FString::Printf(TEXT("%s: %s"), *What, *N));
		}
		const double Floor = In.Tuning.MinSpeedFraction * In.Tuning.DriveSpeed;
		Test.TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: lifted wheels into the terrain"), *What), R.IntoTerrain, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: ticks with a forbidden set off the ground"), *What), R.Counts.ForbiddenTicks, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: ticks with a loaded wheel in its window"), *What), R.Counts.WindowTicks, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: lifts before the wheels they wait on had landed"), *What), R.EarlyLifts, 0);
		Test.TestTrue(FString::Printf(TEXT("%s: the robot stands (least margin %.2f cm)"), *What, R.MinMarginCm),
			R.MinMarginCm >= In.Tuning.MinLiveStabilityMarginCm);
		// The plan's margin where the robot is (the debug view's planned series): none in the approach, whose samples are
		// the drive stance's and carry no margin of their own; the plan's from then on.
		Test.TestEqual(FString::Printf(TEXT("%s: ticks of the approach with a planned margin"), *What), R.PlanMarginTicksInApproach, 0);
		// ... nor in the level-in where the robot is still at the plan's level-in samples (the drive stance, or on its
		// way from it).
		Test.TestEqual(FString::Printf(TEXT("%s: ticks of the level-in at its own samples with a planned margin (of %d)"), *What, R.LevelInTicksAtApproachSamples),
			R.PlanMarginTicksInLevelIn, 0);
		if (R.bDone)
		{
			Test.TestTrue(FString::Printf(TEXT("%s: a planned margin after the approach (%d ticks)"), *What, R.PlanMarginTicksAfterApproach),
				R.PlanMarginTicksAfterApproach > 0);
		}
		if (bExpectFluid)
		{
			Test.TestTrue(FString::Printf(TEXT("%s: done (%.1f s, ended %s)"), *What, R.Seconds, RammsCurb::ExecPhaseName(R.EndPhase)), R.bDone);
			Test.TestTrue(FString::Printf(TEXT("%s: never under the floor once risen (%.2f cm/s)"), *What, R.MinSpeedCmS), R.MinSpeedCmS >= Floor - 1e-6);
			Test.TestEqual(FString::Printf(TEXT("%s: stops"), *What), R.Stops, 0);
			Test.TestEqual(FString::Printf(TEXT("%s: holds"), *What), R.Counts.Holds, 0);
			// (With no hold there is none to time; kept beside the count so that a
			// run allowed its holds later is still held to the controller's limit.)
			Test.TestTrue(FString::Printf(TEXT("%s: no hold longer than the controller allows (%.2f s of %.0f)"), *What, R.MaxHoldSeconds,
							  RammsCurb::HoldTimeoutSeconds),
				R.MaxHoldSeconds <= RammsCurb::HoldTimeoutSeconds);
			// The kinematic robot's base is a rigid fit to its support legs, which a
			// change of the set on the ground tilts at once (the legs then follow a
			// servo lag behind): within 2 deg, the band a crossing's base is held
			// to in simulation.
			Test.TestTrue(FString::Printf(TEXT("%s: the base within 2 deg of the plan (%.2f)"), *What, R.MaxTiltDeg), R.MaxTiltDeg <= 2.0);
		}
		if (Test.HasAnyErrors())
		{
			// What it did, for whoever reads the failure.
			for (const FString& L : R.Log)
			{
				Test.AddInfo(FString::Printf(TEXT("%s log: %s"), *What, *L));
			}
			for (const FString& L : R.Trace)
			{
				Test.AddInfo(FString::Printf(TEXT("%s trace: %s"), *What, *L));
			}
		}
		Test.AddInfo(FString::Printf(TEXT("%s: %.1f s, ended %s, least %.1f cm/s, %d stops, %d holds (the longest %.2f s), lifts %d on position / "
										  "%d on time / %d once blocked, braking cap on %d ticks, clearance %.2f cm, margin %.2f cm, tilt %.2f deg"),
			*What, R.Seconds, RammsCurb::ExecPhaseName(R.EndPhase), R.MinSpeedCmS, R.Stops, R.Counts.Holds, R.MaxHoldSeconds,
			R.Counts.LiftsOnPosition, R.Counts.LiftsOnTime, R.Counts.LiftsBlocked, R.Counts.BrakingTicks, R.MinSwingClearanceCm, R.MinMarginCm,
			R.MaxTiltDeg));
		if (R.MaxHoldSeconds > RammsCurb::HoldTimeoutSeconds)
		{
			// The dry run has no hold clock of its own and goes on; the controller
			// faults a crossing held this long. A disturbed run is not failed for
			// it here (it is asked only what it is asked), but it is said.
			Test.AddInfo(FString::Printf(TEXT("%s: held %.2f s, longer than the %.0f s the controller allows a hold: it would have faulted this crossing"),
				*What, R.MaxHoldSeconds, RammsCurb::HoldTimeoutSeconds));
		}
		return R;
	}

	void ExecRun(FAutomationTestBase& Test, const TCHAR* Id, bool bUp)
	{
		const FString				   What = FString::Printf(TEXT("%s %s"), Id, bUp ? TEXT("up") : TEXT("down"));
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
		const RammsCurb::FCurbSchedule S = PlanAndLog(Test, In, *What);
		if (!Test.TestTrue(FString::Printf(TEXT("%s planned"), *What), S.IsValid()))
		{
			return;
		}
		ExecRunOf(Test, What, In, S);
	}

	/** The robot in a drive stance: its front corners Up cm higher than on the
	 *  ground, off it, and its centre wheels 8 cm forward to carry it. */
	RammsCurb::FPlannerInput FrontsUp(RammsCurb::FPlannerInput In, double Up)
	{
		for (const int32 Leg : { PlanFL, PlanFR })
		{
			In.Legs[Leg].Measured.Y += Up;
			In.Legs[Leg].Measured.X = In.Model.Legs[Leg].FourBar.XAt(In.Legs[Leg].Measured.Y);
			In.Legs[Leg].bOffGround = true;
		}
		for (const int32 Leg : { PlanCL, PlanCR })
		{
			In.Legs[Leg].Measured.X = 8.0;
		}
		return In;
	}

	/** The robot in a tilted stance on flat ground: each leg's height moved so
	 *  that its wheel stays on the ground under a base pitched PitchDeg (nose
	 *  up) and rolled RollDeg (+Y up) about its origin. */
	RammsCurb::FPlannerInput TiltedStance(RammsCurb::FPlannerInput In, double PitchDeg, double RollDeg)
	{
		const double Tp = FMath::Tan(FMath::DegreesToRadians(PitchDeg));
		const double Tr = FMath::Tan(FMath::DegreesToRadians(RollDeg));
		for (int32 i = 0; i < 6; ++i)
		{
			RammsCurb::FPlannerLeg& P = In.Legs[i];
			const double			Z0 = P.Measured.Y;
			const double			Y = In.Model.Legs[i].Y;
			for (int32 Pass = 0; Pass < 3; ++Pass)
			{
				P.Measured.Y = Z0 - P.Measured.X * Tp - Y * Tr;
				if (In.Model.Legs[i].Kind == ERammsCurbLegKind::FourBar)
				{
					P.Measured.X = In.Model.Legs[i].FourBar.XAt(P.Measured.Y);
				}
			}
		}
		In.AttitudeDeg = FVector2D(PitchDeg, RollDeg);
		return In;
	}
} // namespace

	#define RAMMS_CURB_EXEC_RUN(Name, Id, bUp)                                                   \
		IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutor##Name, "Ramms.Curb.Executor." #Name, \
			EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)            \
		bool FRammsCurbExecutor##Name::RunTest(const FString& Parameters)                        \
		{                                                                                        \
			ExecRun(*this, TEXT(Id), bUp);                                                       \
			return true;                                                                         \
		}

RAMMS_CURB_EXEC_RUN(SquareUp, "Square", true)
RAMMS_CURB_EXEC_RUN(SquareDown, "Square", false)
RAMMS_CURB_EXEC_RUN(Oblique30Up, "Oblique30", true)
RAMMS_CURB_EXEC_RUN(Oblique30Down, "Oblique30", false)
RAMMS_CURB_EXEC_RUN(ObliqueNeg30Up, "ObliqueNeg30", true)
RAMMS_CURB_EXEC_RUN(ObliqueNeg30Down, "ObliqueNeg30", false)
RAMMS_CURB_EXEC_RUN(RoadFallsUp, "RoadFalls", true)
RAMMS_CURB_EXEC_RUN(SidewalkRisesDown, "SidewalkRises", false)

	#undef RAMMS_CURB_EXEC_RUN

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorDeadlineKeepsPlan,
	"Ramms.Curb.Executor.DeadlineKeepsPlan",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorDeadlineKeepsPlan::RunTest(const FString& Parameters)
{
	// A rising centre wheel the plan walks aft reaches each point of its
	// profile that much more travel on, as the plan timed its lift: its
	// deadline takes that walk (Ramms.Curb.LiftWalk), and holds the robot
	// under the plan's own speed no more than with the wheel taken to move
	// 1:1 with the chassis -- and less, where a lift walks -- on every test
	// terrain, the legs as the plan takes them to be. (Some of what a deadline
	// takes off the plan's speed is its braking ahead of a lift the plan's
	// look-ahead has not reached yet: that is alike either way.)
	IConsoleVariable* Walk = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.LiftWalk"));
	if (!TestNotNull(TEXT("Ramms.Curb.LiftWalk"), Walk))
	{
		return true;
	}
	const int32 WalkWas = Walk->GetInt();
	int32		Less = 0;
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("ObliqueNeg30"), TEXT("RoadFalls"), TEXT("SidewalkRises"), TEXT("SidewalkTwisted") })
	{
		const FString				   What = FString::Printf(TEXT("%s up"), Id);
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
		const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		if (!S.IsValid() || S.PlannedStops > 0)
		{
			continue;
		}
		SetTestCVar(Walk, 1);
		const RammsCurb::FExecDryRunResult On = ExecRunOf(*this, What, In, S, RammsCurb::FExecDryRunOptions(), /*bExpectFluid=*/false);
		SetTestCVar(Walk, 0);
		const RammsCurb::FExecDryRunResult Off = RammsCurb::ExecDryRun(In, S);
		TestTrue(FString::Printf(TEXT("%s: a deadline under the plan by at most %.2f cm/s with the walk, %.2f taken 1:1; the least command %.2f / %.2f"),
					 *What, On.MaxDeadlineUnderPlanCmS, Off.MaxDeadlineUnderPlanCmS, On.MinSpeedCmS, Off.MinSpeedCmS),
			On.bDone && On.MaxDeadlineUnderPlanCmS <= Off.MaxDeadlineUnderPlanCmS + 0.05 && On.MinSpeedCmS >= Off.MinSpeedCmS - 0.05);
		Less += On.MaxDeadlineUnderPlanCmS < Off.MaxDeadlineUnderPlanCmS - 0.5 ? 1 : 0;
	}
	SetTestCVar(Walk, WalkWas);
	TestTrue(FString::Printf(TEXT("held less under the plan where a lift walks (%d terrains)"), Less), Less > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorDoneLevelAfterTilt,
	"Ramms.Curb.Executor.DoneLevelAfterTilt",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorDoneLevelAfterTilt::RunTest(const FString& Parameters)
{
	// A tilted plan eases its tilt out over its last samples: the crossing is
	// done only where the plan's base is back to level, and only once the base
	// itself (its legs carrying it round a servo lag behind) is within
	// DoneAttitudeToleranceDeg of it -- so a tilted crossing ends level, not
	// still inclined.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("RoadRises"), true));
	In.Tuning.MaxPlannedTiltDeg = 6.0f;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("RoadRises up"));
	if (!TestEqual(TEXT("tilted"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("tilt"))))
	{
		return true;
	}
	const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, TEXT("RoadRises up, tilted"), In, S, RammsCurb::FExecDryRunOptions(), /*bExpectFluid=*/false);
	TestTrue(FString::Printf(TEXT("done (%.1f s)"), R.Seconds), R.bDone);
	TestTrue(FString::Printf(TEXT("the plan's base level where it is done (%+.3f / %+.3f deg)"), R.FinalPlannedAttitudeDeg.X, R.FinalPlannedAttitudeDeg.Y),
		RammsCurb::InclinationDeg(R.FinalPlannedAttitudeDeg.X, R.FinalPlannedAttitudeDeg.Y) <= RammsCurb::DonePlanTiltDeg + 1e-6);
	TestTrue(FString::Printf(TEXT("the base within %.2f deg of it at Done (%+.2f / %+.2f deg)"), RammsCurb::DoneAttitudeToleranceDeg, R.FinalAttitudeDeg.X,
				 R.FinalAttitudeDeg.Y),
		FMath::Abs(R.FinalAttitudeDeg.X - R.FinalPlannedAttitudeDeg.X) <= RammsCurb::DoneAttitudeToleranceDeg
			&& FMath::Abs(R.FinalAttitudeDeg.Y - R.FinalPlannedAttitudeDeg.Y) <= RammsCurb::DoneAttitudeToleranceDeg);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorLegLag50,
	"Ramms.Curb.Executor.LegLag50",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorLegLag50::RunTest(const FString& Parameters)
{
	// Legs half as slow again as the plan takes them to be: the lifts come
	// late, so the deadlines slow the robot -- it still crosses, nothing
	// violated, and no slower than it has to be (it may dip under the plan).
	for (const bool bUp : { true, false })
	{
		const FString				   What = FString::Printf(TEXT("Square %s, legs lagging 50 %% more"), bUp ? TEXT("up") : TEXT("down"));
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), bUp));
		const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		RammsCurb::FExecDryRunOptions  Options;
		Options.LagScale = 1.5;
		const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, What, In, S, Options, /*bExpectFluid=*/false);
		TestTrue(FString::Printf(TEXT("%s: done (%.1f s)"), *What, R.Seconds), R.bDone);
		TestEqual(FString::Printf(TEXT("%s: stops"), *What), R.Stops, 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorLegStall,
	"Ramms.Curb.Executor.LegStall",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorLegStall::RunTest(const FString& Parameters)
{
	// A front corner whose lift stops 3 cm up, short of clear, climbing: the
	// hard braking cap brings the robot to rest short of its window -- the
	// wheel never meets the face -- and the runtime checks fault, naming the
	// wheel (its leg off its servo lag model, or its lift overrunning); the
	// executor halts and the robot stays at rest there.
	const FScopedRiseEarlyOff	   RiseUnderTheLifts;
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	RammsCurb::FExecDryRunOptions  Options;
	Options.StallLeg = PlanFL;
	Options.StallAtCm = 3.0;
	Options.MaxSeconds = 20.0;
	const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, TEXT("Square up, front_left stalling"), In, S, Options, /*bExpectFluid=*/false);
	TestFalse(TEXT("not done"), R.bDone);
	TestTrue(FString::Printf(TEXT("faulted, naming the wheel: %s"), *R.FaultWhy), R.bFaulted && R.FaultWhy.Contains(TEXT("front_left")));
	TestEqual(TEXT("halted"), FString(RammsCurb::ExecPhaseName(R.EndPhase)), FString(TEXT("Halted")));
	TestTrue(FString::Printf(TEXT("the braking cap bound (%d ticks)"), R.Counts.BrakingTicks), R.Counts.BrakingTicks > 0);
	TestTrue(FString::Printf(TEXT("at rest at its window, FaceMargin short of the face: %.2f cm past the edge, the window from %.2f"),
				 R.FinalPastEdgeCm.IsValidIndex(PlanFL) ? R.FinalPastEdgeCm[PlanFL] : 0.0, S.Wheels[PlanFL].DUp),
		R.FinalPastEdgeCm.IsValidIndex(PlanFL) && R.FinalPastEdgeCm[PlanFL] <= S.Wheels[PlanFL].DUp + 0.5 && R.FinalSpeedCmS < 0.5);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorTakesOverHeldLegs,
	"Ramms.Curb.Executor.TakesOverHeldLegs",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorTakesOverHeldLegs::RunTest(const FString& Parameters)
{
	// While the plan is made the controller holds each leg at its command, and
	// a leg under load settles a little off it (the longer the plan takes, the
	// further). The executor begins with each leg's command where it was held
	// -- not where the leg measures, which would move the stance by the settle
	// as the crossing begins, and so make the approach stance turn on how long
	// the plan took. Made-up settle of 0.5 cm on every leg; with
	// Ramms.Curb.TakeOverHeldLegs 0 (the measured heights) the commands jump
	// by it.
	IConsoleVariable* TakeOver = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.TakeOverHeldLegs"));
	if (!TestNotNull(TEXT("Ramms.Curb.TakeOverHeldLegs"), TakeOver))
	{
		return true;
	}
	const int32 Was = TakeOver->GetInt();
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
	{
		for (const bool bUp : { true, false })
		{
			const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
			const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
			if (!TestTrue(FString::Printf(TEXT("%s %s planned"), Id, bUp ? TEXT("up") : TEXT("down")), S.IsValid()))
			{
				continue;
			}
			RammsCurb::FExecDryRunOptions Options;
			Options.BeginOffCm = 0.5;
			Options.MaxSeconds = 30.0;
			for (const int32 Mode : { 1, 0 })
			{
				SetTestCVar(TakeOver, Mode);
				const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, Options);
				const FString					   What = FString::Printf(TEXT("%s %s, every leg settled 0.5 cm off its held command (TakeOverHeldLegs %d): the commands moved %.3f cm as "
																									"the crossing began; %s"),
										 Id, bUp ? TEXT("up") : TEXT("down"), Mode, R.BeginLegJumpCm, R.bDone ? TEXT("done") : *FString::Printf(TEXT("ended %s"), RammsCurb::ExecPhaseName(R.EndPhase)));
				if (Mode == 1)
				{
					TestTrue(What + TEXT(": taken over where held"), R.BeginLegJumpCm <= 0.02);
					TestTrue(What + TEXT(": crossed"), R.bDone);
				}
				else
				{
					TestTrue(What + TEXT(": from the measurement, by the settle"), R.BeginLegJumpCm >= 0.45);
				}
			}
		}
	}
	SetTestCVar(TakeOver, Was);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorWalkedRoom,
	"Ramms.Curb.Executor.WalkedRoom",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorWalkedRoom::RunTest(const FString& Parameters)
{
	// A planted centre wheel's hard braking cap takes the walk the plan has it
	// make as room (WalkedRoomCm) -- only the walk it is sure to make
	// (WalkAheadCm). Following its command, the plan's own walk from its point
	// here on; lagging that walk, not the lag as well; stalled (off its servo
	// lag model, or off the plan by more than LagFreeCm), no walk aft at all:
	// the room is then as the wheel moves with the chassis, so the robot is
	// brought to rest short of the window and not carried in by a walk the
	// leg is not making. Forward, it is taken to catch up to the plan.
	using RammsCurb::WalkAheadCm;
	using RammsCurb::WalkTracking;
	TestTrue(TEXT("following: on its lag model and near the plan"), WalkTracking(4.6, 4.5, true, 4.55));
	TestFalse(TEXT("off its lag model by more than TrackingErrorCm: not following"), WalkTracking(4.6, 4.5, true, 5.5));
	TestFalse(TEXT("off the plan by more than LagFreeCm: not following"), WalkTracking(8.0, 4.5, false, 0.0));
	TestEqual(TEXT("following an aft walk half a cm behind: the plan's walk from its own point"), WalkAheadCm(5.0, 4.5, 0.0, true), -4.5, 1e-12);
	TestEqual(TEXT("ahead of an aft walk: from where it is"), WalkAheadCm(4.0, 4.5, 0.0, true), -4.0, 1e-12);
	TestEqual(TEXT("behind a forward walk: catching up to the plan's there"), WalkAheadCm(4.0, 4.5, 8.0, true), 4.0, 1e-12);
	TestEqual(TEXT("stalled, the plan walking aft: no walk"), WalkAheadCm(8.0, 0.0, -2.0, false), 0.0, 1e-12);
	TestEqual(TEXT("stalled, the plan forward of it: taken to get there"), WalkAheadCm(0.0, 2.0, 5.0, false), 5.0, 1e-12);
	// A wheel 10 cm short of its window (square on), the plan walking it 6 cm
	// aft over the next 20 cm of travel, from a leg 6 cm forward of the plan
	// (stalled where the walk began) or on it.
	const double PastEdge = -20.0, Window = -10.0, OneToOne = 10.0;
	auto		 PlanX = [](double S) { return 6.0 - 6.0 * FMath::Clamp(S / 20.0, 0.0, 1.0); };
	const double PlanS = 12.0; // the plan's travel now: its fore/aft here 2.4
	for (const bool bStalled : { false, true })
	{
		const double XNow = bStalled ? 6.0 : PlanX(PlanS);
		const bool	 bTracking = WalkTracking(XNow, PlanX(PlanS), false, 0.0);
		const double Room = RammsCurb::WalkedRoomCm(PastEdge, Window, 1.0, OneToOne,
			[&](double A) { return WalkAheadCm(XNow, PlanX(PlanS), PlanX(PlanS + A), bTracking); });
		if (bStalled)
		{
			TestEqual(TEXT("stalled 3.6 cm forward of the plan: the room as the wheel moves with the chassis"), Room, OneToOne, 1e-9);
		}
		else
		{
			// It walks the rest, 2.4 cm, by the time it has gone 8 more cm: there
			// it is 10 - 2.4 = 7.6 short; at 12.4 cm of travel past here it comes
			// to the window. Less the margin kept for the leg's lag.
			TestEqual(TEXT("following: the room its walk gives, less TouchMarginCm"), Room, 12.5 - RammsCurb::TouchMarginCm, 1e-9);
		}
	}
	// Its window a step and less on, and no walk yet: the room 1:1 is there all
	// the same, not less by the margin kept for a walk.
	for (const double Room : { 0.0, 0.1, 0.39, 0.5, 0.9, 3.3 })
	{
		TestEqual(FString::Printf(TEXT("standing %.2f cm short of its window: that is its room"), Room),
			RammsCurb::WalkedRoomCm(Window - Room, Window, 1.0, Room, [](double) { return 0.0; }), Room, 1e-9);
	}
	// Walking forward it is there sooner than 1:1, and the 1:1 room is not its.
	const double Forward = RammsCurb::WalkedRoomCm(-12.75, Window, 1.0, 1.99, [](double A) { return 0.39 * A; });
	TestTrue(FString::Printf(TEXT("walking forward into its window within its 1:1 room: %.2f cm, not 1.99"), Forward), Forward <= 1.99);
	const double Within = RammsCurb::WalkedRoomCm(-12.09, Window, 1.0, 1.99, [](double A) { return 0.39 * A; });
	TestTrue(FString::Printf(TEXT("its window 1.50 cm on: a room of %.2f cm"), Within), Within <= 1.5 + 1e-9);
	// Forward into its window and back out of it by the end of its 1:1 room:
	// it goes no further than where it comes to it.
	const double There = RammsCurb::WalkedRoomCm(-15.0, Window, 1.0, 4.9, [](double A) { return A < 3.0 ? 3.0 * FMath::Min(A, 1.0) : 3.0 * FMath::Max(0.0, 4.0 - A); });
	TestTrue(FString::Printf(TEXT("forward into its window and back: a room of %.2f cm"), There), There <= 2.0 + 1e-9);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorHeldShort,
	"Ramms.Curb.Executor.HeldShort",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorHeldShort::RunTest(const FString& Parameters)
{
	// A robot at rest a little short of where a wheel lifts, held by that
	// wheel's braking cap: the lift begins there. (As it was found: at 144.22 cm
	// for a lift at 144.63, until the hold timed out.)
	using RammsCurb::IsHeldShortOfLift;
	TestTrue(TEXT("0.41 cm short, held by that wheel's cap"), IsHeldShortOfLift(144.22, 144.63, true, 0.0));
	TestTrue(TEXT("0.99 cm short"), IsHeldShortOfLift(143.64, 144.63, true, 0.0));
	TestFalse(TEXT("1.5 cm short: it comes nearer, or its deadline says so"), IsHeldShortOfLift(143.13, 144.63, true, 0.0));
	TestFalse(TEXT("held for another wheel"), IsHeldShortOfLift(144.22, 144.63, false, 0.0));
	TestFalse(TEXT("its cap lets it go on: held by something else"), IsHeldShortOfLift(144.22, 144.63, true, 9.0));
	TestFalse(TEXT("there already: the plan's position itself"), IsHeldShortOfLift(144.63, 144.63, true, 0.0));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorStalledWalkStopsShort,
	"Ramms.Curb.Executor.StalledWalkStopsShort",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorStalledWalkStopsShort::RunTest(const FString& Parameters)
{
	// A centre wheel the plan walks aft while it is planted, its fore/aft
	// stalled as the walk begins: the robot never carries it, planted, into
	// its window (its braking cap takes no walk the leg is not making; the
	// other wheels' lifts wait for it to be back on its planned fore/aft), and
	// holds. On every test terrain whose plan so walks a centre wheel.
	int32 Runs = 0;
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("ObliqueNeg30"), TEXT("RoadFalls"), TEXT("SidewalkRises") })
	{
		for (const bool bUp : { true, false })
		{
			const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
			const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
			if (!S.IsValid())
			{
				continue;
			}
			for (const int32 Leg : { PlanCL, PlanCR })
			{
				// How far the plan walks the wheel aft while it is planted, from the
				// most forward it is before its lift.
				const int32					 Side = Leg == PlanCL ? 0 : 1;
				const RammsCurb::FWheelPlan& W = S.Wheels[Leg];
				double						 Fore = -TNumericLimits<double>::Max(), AtLift = 0.0;
				for (const RammsCurb::FScheduleSample& Sm : S.Samples)
				{
					if (Sm.S <= W.SLiftStart)
					{
						Fore = FMath::Max(Fore, Sm.X[Side]);
						AtLift = Sm.X[Side];
					}
				}
				if (Fore - AtLift < 2.0)
				{
					continue;
				}
				++Runs;
				RammsCurb::FExecDryRunOptions Options;
				Options.StallXLeg = Leg;
				Options.StallXAfterCm = 0.5;
				Options.MaxSeconds = 25.0;
				const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, Options);
				const double					   Most = R.MaxNearCarryPastEdgeCm.IsValidIndex(Leg) ? R.MaxNearCarryPastEdgeCm[Leg] : 0.0;
				const FString					   What = FString::Printf(TEXT("%s %s, %s stalled after a %.1f cm walk aft: carried to %.2f cm past the edge, its window from %.2f; ended %s"),
										 Id, bUp ? TEXT("up") : TEXT("down"), PlanLegName[Leg], Fore - AtLift, Most, W.DUp, RammsCurb::ExecPhaseName(R.EndPhase));
				for (const FString& N : R.Notes)
				{
					AddInfo(FString::Printf(TEXT("%s: %s"), *What, *N));
				}
				TestTrue(What + TEXT(": short of the window"), Most <= W.DUp + 0.05 && R.KeepOffViolations == 0);
				TestFalse(What + TEXT(": not done"), R.bDone);
			}
		}
	}
	TestTrue(FString::Printf(TEXT("crossings whose plan walks a planted centre wheel aft (%d)"), Runs), Runs > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorRollingEntry,
	"Ramms.Curb.Executor.RollingEntry",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorRollingEntry::RunTest(const FString& Parameters)
{
	// Begun on the move, faster than the drive speed: it carries on from there,
	// never stopping, never under the floor.
	for (const double Entry : { 20.0, 45.0 })
	{
		RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
		In.EntrySpeedCmS = Entry;
		const FString				   What = FString::Printf(TEXT("Square up, rolling in at %.0f cm/s"), Entry);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
		if (TestTrue(FString::Printf(TEXT("%s: planned"), *What), S.IsValid()))
		{
			ExecRunOf(*this, What, In, S);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorHeldCorners,
	"Ramms.Curb.Executor.HeldCorners",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorHeldCorners::RunTest(const FString& Parameters)
{
	// A drive stance with the front corners up. Near the edge, whose lifts would
	// come soon after the level-in, they stay up and are carried across (Held,
	// then clear, then down past the window); far from it, they are set down
	// first in the level-in, before any other leg moves.
	{
		const RammsCurb::FPlannerInput In = FrontsUp(PlanOn(PlanScenario(TEXT("Square"), true)), 6.0);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, front corners up"));
		if (TestTrue(TEXT("planned"), S.IsValid()) && TestTrue(TEXT("the front corners held from the start"), S.Wheels[PlanFL].bHeldFromStart && S.Wheels[PlanFR].bHeldFromStart))
		{
			const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, TEXT("Square up, front corners up"), In, S);
			bool							   bCarried = false, bSetDown = false;
			for (const FString& L : R.Log)
			{
				bCarried = bCarried || (L.Contains(TEXT("front_left")) && L.Contains(TEXT("held -> clear")));
				bSetDown = bSetDown || L.Contains(TEXT("set down for the level-in"));
			}
			TestTrue(TEXT("carried up from the drive stance, clear"), bCarried);
			TestFalse(TEXT("not set down"), bSetDown);
		}
	}
	{
		// A road falling 6 deg towards the curb, its edge 60 cm further on: the
		// level-in begins as the crossing does, long before the front corners'
		// lifts.
		FRammsCurbTerrain T = PlanScenario(TEXT("RoadFalls"), true);
		const FVector2D	  Shift = T.EdgeNormal * 60.0;
		const FVector2D	  Edge(T.EdgePoint.X + Shift.X, T.EdgePoint.Y + Shift.Y);
		T.EdgePoint = FVector(Edge.X, Edge.Y, T.Near.HeightAt(Edge));
		T.Far.Origin = FVector(Edge.X, Edge.Y, T.Near.HeightAt(Edge) + T.StepHeightCm);
		const RammsCurb::FPlannerInput In = FrontsUp(PlanOn(T), 6.0);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("RoadFalls up, front corners up"));
		if (TestTrue(TEXT("planned on the falling road"), S.IsValid()) && TestFalse(TEXT("the front corners not held"), S.Wheels[PlanFL].bHeldFromStart))
		{
			const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, TEXT("RoadFalls up, front corners up"), In, S);
			int32							   SetDown = INDEX_NONE, Down = INDEX_NONE, OnTerrain = INDEX_NONE;
			for (int32 k = 0; k < R.Log.Num(); ++k)
			{
				const FString& L = R.Log[k];
				SetDown = SetDown == INDEX_NONE && L.Contains(TEXT("set down for the level-in")) ? k : SetDown;
				Down = Down == INDEX_NONE && L.Contains(TEXT("loading -> planted")) ? k : Down;
				OnTerrain = OnTerrain == INDEX_NONE && L.Contains(TEXT("legs on the terrain")) ? k : OnTerrain;
			}
			TestTrue(FString::Printf(TEXT("set down first (lines %d, %d), then the other legs on the terrain (%d)"), SetDown, Down, OnTerrain),
				SetDown != INDEX_NONE && Down > SetDown && OnTerrain > Down);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorMustBeDown,
	"Ramms.Curb.Executor.MustBeDown",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorMustBeDown::RunTest(const FString& Parameters)
{
	// Front legs that land late (a plant three times as slow as planned): the
	// centre wheels, which may not lift before the fronts have taken load, wait
	// -- their deadline slowing the robot -- and never lift with a front still
	// up (ExecRunOf counts any such lift); nothing violated, and the crossing
	// done.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("the centre wheels wait for the fronts"), ((S.Wheels[PlanCL].MustBeDownMask | S.Wheels[PlanCR].MustBeDownMask) & ((1u << PlanFL) | (1u << PlanFR))) != 0))
	{
		return true;
	}
	RammsCurb::FExecDryRunOptions Options;
	Options.SlowPlantLegs = (1u << PlanFL) | (1u << PlanFR);
	Options.SlowPlantScale = 3.0;
	const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, TEXT("Square up, fronts landing slowly"), In, S, Options, /*bExpectFluid=*/false);
	TestTrue(FString::Printf(TEXT("done (%.1f s)"), R.Seconds), R.bDone);
	bool bWaited = false;
	for (const FString& L : R.Log)
	{
		bWaited = bWaited || L.Contains(TEXT("waits for 'front_"));
	}
	const uint32 Centres = (1u << PlanCL) | (1u << PlanCR);
	TestTrue(FString::Printf(TEXT("a centre wheel's lift waited for a front, or its deadline slowed the robot for it (deadline legs %x)"), R.Counts.DeadlineLegs),
		bWaited || (R.Counts.DeadlineLegs & Centres) != 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorLateLandingHoldsCentres,
	"Ramms.Curb.Executor.LateLandingHoldsCentres",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorLateLandingHoldsCentres::RunTest(const FString& Parameters)
{
	// Front legs landing late enough that the centre wheels hold their
	// fore/aft for them (the walk the plan makes from there is for the robot
	// standing on the fronts): a centre wheel's deadline must not count the
	// aft walk it is not making as room, or the robot runs on towards its
	// window and only the hard braking cap stops it there (a hold): the
	// deadline slows it instead. (Counting that walk, the 5x slower landings
	// had the braking cap bind on 5 and 18 ticks and held the oblique
	// crossing.)
	const FScopedRiseEarlyOff RiseUnderTheLifts;
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
	{
		for (const double Scale : { 3.0, 5.0 })
		{
			const FString				   What = FString::Printf(TEXT("%s up, fronts landing %.0fx slower"), Id, Scale);
			const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
			const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
			if (!TestTrue(FString::Printf(TEXT("%s: planned"), *What), S.IsValid()))
			{
				continue;
			}
			RammsCurb::FExecDryRunOptions Options;
			Options.SlowPlantLegs = (1u << PlanFL) | (1u << PlanFR);
			Options.SlowPlantScale = Scale;
			const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, What, In, S, Options, /*bExpectFluid=*/false);
			bool							   bHeld = false;
			for (const FString& L : R.Log)
			{
				bHeld = bHeld || L.Contains(TEXT("the centre wheels hold their fore/aft"));
			}
			AddInfo(FString::Printf(TEXT("%s: centres held %d, done %d, holds %d, braking cap on %d ticks, deadline legs %x"), *What, bHeld ? 1 : 0,
				R.bDone ? 1 : 0, R.Counts.Holds, R.Counts.BrakingTicks, R.Counts.DeadlineLegs));
			TestTrue(FString::Printf(TEXT("%s: done (%.1f s)"), *What, R.Seconds), R.bDone);
			TestTrue(FString::Printf(TEXT("%s: the centre wheels held their fore/aft for the late landing"), *What), bHeld);
			TestEqual(FString::Printf(TEXT("%s: holds"), *What), R.Counts.Holds, 0);
			TestTrue(FString::Printf(TEXT("%s: slowed by the deadline, the hard braking cap bound on %d ticks (2 at most)"), *What, R.Counts.BrakingTicks),
				R.Counts.BrakingTicks <= 2);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorBlockedLiftHoldsChassis,
	"Ramms.Curb.Executor.BlockedLiftHoldsChassis",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorBlockedLiftHoldsChassis::RunTest(const FString& Parameters)
{
	// A lift that waits on a late landing: its wheel still carries where the
	// plan has it up, and the plan's chassis height there is for it up. The
	// chassis is held no higher than that leg reaches on the ground, so the base
	// does not tip over its corner while the robot waits. Climbs: the plan
	// raises the chassis there for the rear corners' lifts. (Without the hold
	// the base tilted 1.28 deg on the square climb and 0.88 on the oblique
	// ones, against 1.07 and 0.59 with it.)
	struct FCase
	{
		const TCHAR* Id;
		double		 MaxTiltDeg;
	};
	const FScopedRiseEarlyOff RiseUnderTheLifts;
	for (const FCase& C : { FCase{ TEXT("Square"), 1.15 }, FCase{ TEXT("Oblique30"), 0.7 }, FCase{ TEXT("ObliqueNeg30"), 0.7 } })
	{
		const FString				   What = FString::Printf(TEXT("%s up, centres landing 5x slower"), C.Id);
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(C.Id, true));
		const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		if (!TestTrue(FString::Printf(TEXT("%s: planned"), *What), S.IsValid()))
		{
			continue;
		}
		RammsCurb::FExecDryRunOptions Options;
		Options.SlowPlantLegs = (1u << PlanCL) | (1u << PlanCR);
		Options.SlowPlantScale = 5.0;
		const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, What, In, S, Options, /*bExpectFluid=*/false);
		bool							   bCeiling = false;
		for (const FString& L : R.Log)
		{
			bCeiling = bCeiling || L.Contains(TEXT("under the plan's height: '"));
		}
		AddInfo(FString::Printf(TEXT("%s: chassis held %d, done %d, holds %d, tilt %.2f deg, lifts blocked %d"), *What, bCeiling ? 1 : 0, R.bDone ? 1 : 0,
			R.Counts.Holds, R.MaxTiltDeg, R.Counts.LiftsBlocked));
		TestTrue(FString::Printf(TEXT("%s: done (%.1f s)"), *What, R.Seconds), R.bDone);
		TestTrue(FString::Printf(TEXT("%s: the chassis held under the plan's height for the waiting lift"), *What), bCeiling);
		TestTrue(FString::Printf(TEXT("%s: the base within %.2f deg (%.2f)"), *What, C.MaxTiltDeg, R.MaxTiltDeg), R.MaxTiltDeg <= C.MaxTiltDeg);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorBehindOrigin,
	"Ramms.Curb.Executor.BehindOrigin",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorBehindOrigin::RunTest(const FString& Parameters)
{
	// Planned at rest, begun a little behind where it was planned (the robot
	// rolled back in the meantime): it drives up to the plan and crosses --
	// never resting at the plan's first sample, never held -- on flat ground
	// and on a road falling towards the curb, whose level-in begins at once.
	struct FCase
	{
		const TCHAR* Id;
		double		 Behind;
	};
	for (const FCase& C : { FCase{ TEXT("Square"), 3.0 }, FCase{ TEXT("Square"), 10.0 }, FCase{ TEXT("RoadFalls"), 8.0 } })
	{
		const FString				   What = FString::Printf(TEXT("%s up, begun %.0f cm behind its plan"), C.Id, C.Behind);
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(C.Id, true));
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
		if (!TestTrue(FString::Printf(TEXT("%s: planned"), *What), S.IsValid()))
		{
			continue;
		}
		TestTrue(FString::Printf(TEXT("%s: planned from rest"), *What), S.Samples[0].V <= 1e-6);
		RammsCurb::FExecDryRunOptions Options;
		Options.StartTravelCm = -C.Behind;
		const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, What, In, S, Options);
		bool							   bHeld = false;
		for (const FString& L : R.Log)
		{
			bHeld = bHeld || L.Contains(TEXT("hold:"));
		}
		TestFalse(FString::Printf(TEXT("%s: no hold logged"), *What), bHeld);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorLevelInTurnRate,
	"Ramms.Curb.Executor.LevelInTurnRate",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorLevelInTurnRate::RunTest(const FString& Parameters)
{
	// From a drive stance pitched 4 deg and rolled 2 deg: the level-in turns
	// the base no faster than TiltRateDegPerSec, all the way (the attitude loop
	// and the level check wait for the ramp to end), and the crossing is made.
	const RammsCurb::FPlannerInput In = TiltedStance(PlanOn(PlanScenario(TEXT("Square"), true)), 4.0, 2.0);
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, from a tilted stance"));
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	const double Need = RammsCurb::SCurveSeconds(1.0, In.Tuning.TiltRateDegPerSec / 4.0, In.Tuning.TiltAccelDegPerSec2 / 4.0);
	TestTrue(FString::Printf(TEXT("the plan gives the level-in the S-curve's time (%.2f s, the S-curve %.2f s)"), S.LevelInSeconds, Need),
		S.LevelInSeconds >= Need);
	const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, TEXT("Square up, from a tilted stance"), In, S);
	TestTrue(FString::Printf(TEXT("the base turned at most %.2f deg/s levelling in (TiltRateDegPerSec %.1f)"), R.MaxLevelInTurnDegS,
				 In.Tuning.TiltRateDegPerSec),
		R.MaxLevelInTurnDegS > 0.5 && R.MaxLevelInTurnDegS <= In.Tuning.TiltRateDegPerSec * 1.05);
	int32 From = INDEX_NONE, OnTerrain = INDEX_NONE, Level = INDEX_NONE;
	for (int32 k = 0; k < R.Log.Num(); ++k)
	{
		From = From == INDEX_NONE && R.Log[k].Contains(TEXT("the legs to the terrain over")) ? k : From;
		OnTerrain = OnTerrain == INDEX_NONE && R.Log[k].Contains(TEXT("legs on the terrain")) ? k : OnTerrain;
		Level = Level == INDEX_NONE && R.Log[k].Contains(TEXT("level: pitch")) ? k : Level;
	}
	TestTrue(FString::Printf(TEXT("the ramp, then the legs on the terrain, then level (lines %d, %d, %d)"), From, OnTerrain, Level),
		From != INDEX_NONE && OnTerrain > From && Level >= OnTerrain);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorCornerSetDownInStance,
	"Ramms.Curb.Executor.CornerSetDownInStance",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorCornerSetDownInStance::RunTest(const FString& Parameters)
{
	// A drive stance rolled 4 deg and pitched 2 with its front corners up, far
	// enough from the edge that the level-in sets them down first. Each is set
	// down, and takes its load, where the stance has its wheel's ground -- not
	// at the plan's level pose, which would have it reach for a chassis that is
	// not there yet and jack the base round over the legs that hold the stance
	// -- so the base turns no faster than TiltRateDegPerSec all through the
	// level-in, its first stage included.
	FRammsCurbTerrain T = PlanScenario(TEXT("RoadFalls"), true);
	const FVector2D	  Shift = T.EdgeNormal * 150.0;
	const FVector2D	  Edge(T.EdgePoint.X + Shift.X, T.EdgePoint.Y + Shift.Y);
	T.EdgePoint = FVector(Edge.X, Edge.Y, T.Near.HeightAt(Edge));
	T.Far.Origin = FVector(Edge.X, Edge.Y, T.Near.HeightAt(Edge) + T.StepHeightCm);
	const RammsCurb::FPlannerInput In = FrontsUp(TiltedStance(PlanOn(T), 2.0, 4.0), 6.0);
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("RoadFalls up, a rolled stance, front corners up"));
	if (!TestTrue(TEXT("planned"), S.IsValid()) || !TestFalse(TEXT("the front corners set down in the level-in"), S.Wheels[PlanFL].bHeldFromStart))
	{
		return true;
	}
	const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, TEXT("RoadFalls up, a rolled stance, front corners up"), In, S,
		RammsCurb::FExecDryRunOptions(), /*bExpectFluid=*/false);
	TestTrue(FString::Printf(TEXT("done (%.1f s)"), R.Seconds), R.bDone);
	TestTrue(FString::Printf(TEXT("the base turned at most %.2f deg/s levelling in, the corners' set-down included (TiltRateDegPerSec %.1f)"),
				 R.MaxLevelInTurnDegS, In.Tuning.TiltRateDegPerSec),
		R.MaxLevelInTurnDegS <= In.Tuning.TiltRateDegPerSec * 1.05);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorLegStallDown,
	"Ramms.Curb.Executor.LegStallDown",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorLegStallDown::RunTest(const FString& Parameters)
{
	// Descending, a front corner whose lift never leaves the ground: it is
	// loaded, so the hard braking cap brings the robot to rest before the
	// wheel rolls off the lip -- short of the drop edge, within its window's
	// EdgeMargin -- and the executor holds, naming the wheel.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), false));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	RammsCurb::FExecDryRunOptions Options;
	Options.StallLeg = PlanFL;
	Options.StallAtCm = 0.0;
	Options.MaxSeconds = 20.0;
	Options.TraceEvery = 6;
	const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, Options);
	const RammsCurb::FWheelPlan&	   W = S.Wheels[PlanFL];
	const double					   Most = R.MaxNearCarryPastEdgeCm.IsValidIndex(PlanFL) ? R.MaxNearCarryPastEdgeCm[PlanFL] : 1e9;
	// (The executor holds, and the controller's hold timeout faults it -- or,
	// where its leg is sent further up than LegErrorFaultCm off its servo lag
	// model, as with the chassis lowered early from the stance
	// (Ramms.Curb.RiseFromStance), the executor faults it there itself.)
	TestFalse(TEXT("not done"), R.bDone);
	const FString End = RammsCurb::ExecPhaseName(R.EndPhase);
	bool		  bOnTheLeg = false;
	for (const FString& Line : R.Log)
	{
		bOnTheLeg = bOnTheLeg || (Line.Contains(TEXT("fault: 'front_left' (lifting)")) && Line.Contains(TEXT("servo lag model")));
	}
	TestTrue(FString::Printf(TEXT("held, or halted on the stalled leg (%s)"), *End), End == TEXT("Hold") || (End == TEXT("Halted") && bOnTheLeg));
	TestTrue(FString::Printf(TEXT("a hold counted (%d)"), R.Counts.Holds), R.Counts.Holds >= 1);
	TestTrue(FString::Printf(TEXT("the braking cap bound (%d ticks)"), R.Counts.BrakingTicks), R.Counts.BrakingTicks > 0);
	TestTrue(FString::Printf(TEXT("loaded, it never reached the drop edge: at most %.2f cm past the edge (the edge at %.2f, its window from %.2f)"),
				 Most, -W.Lambda, W.DUp),
		Most < -W.Lambda && Most > W.DUp - 30.0);
	TestTrue(FString::Printf(TEXT("at rest (%.2f cm/s)"), R.FinalSpeedCmS), R.FinalSpeedCmS < 0.5);
	TestEqual(TEXT("lifted wheels into the terrain"), R.IntoTerrain, 0);
	TestEqual(TEXT("ticks with a forbidden set off the ground"), R.Counts.ForbiddenTicks, 0);
	bool bNamed = false;
	for (const FString& L : R.Log)
	{
		bNamed = bNamed || (L.Contains(TEXT("hold")) && L.Contains(TEXT("front_left")));
	}
	TestTrue(TEXT("the hold names the wheel"), bNamed);
	AddInfo(FString::Printf(TEXT("%.1f s, ended %s, %d holds, braking cap on %d ticks, a loaded wheel in its window on %d ticks (executor) / %d "
								 "(dry run), front_left at most %.2f cm past the edge loaded"),
		R.Seconds, RammsCurb::ExecPhaseName(R.EndPhase), R.Counts.Holds, R.Counts.BrakingTicks, R.Counts.WindowTicks, R.KeepOffViolations, Most));
	if (HasAnyErrors())
	{
		for (const FString& L : R.Log)
		{
			AddInfo(FString::Printf(TEXT("log: %s"), *L));
		}
		for (const FString& L : R.Trace)
		{
			AddInfo(FString::Printf(TEXT("trace: %s"), *L));
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorPlannedStopNoHold,
	"Ramms.Curb.Executor.PlannedStopNoHold",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorPlannedStopNoHold::RunTest(const FString& Parameters)
{
	// A plan with a planned stop (centre wheels that walk only 2 cm/s): the
	// robot brakes onto it, rests while they re-pose and goes on -- the stop
	// counted as a planned stop, never as a hold, braking into it included.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), false));
	In.Tuning.CenterShiftSpeed = 2.0f;
	In.Tuning.MaxPlannedTiltDeg = 0.0f;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square down, slow centre wheels"));
	if (!TestEqual(TEXT("a planned stop"), FString(RammsCurb::PlanClassName(S.Class)), FString(TEXT("planned stop"))))
	{
		return true;
	}
	const RammsCurb::FExecDryRunResult R = ExecRunOf(*this, TEXT("Square down, a planned stop"), In, S, RammsCurb::FExecDryRunOptions(),
		/*bExpectFluid=*/false);
	TestTrue(FString::Printf(TEXT("done (%.1f s)"), R.Seconds), R.bDone);
	TestTrue(FString::Printf(TEXT("its planned stops made (%d of %d)"), R.Counts.PlannedStops, S.PlannedStops), R.Counts.PlannedStops >= S.PlannedStops);
	TestEqual(TEXT("holds"), R.Counts.Holds, 0);
	if (HasAnyErrors())
	{
		for (const FString& L : S.Lines)
		{
			AddInfo(FString::Printf(TEXT("plan: %s"), *L));
		}
		for (const FString& L : R.Log)
		{
			AddInfo(FString::Printf(TEXT("log: %s"), *L));
		}
		for (const FString& L : R.Trace)
		{
			AddInfo(FString::Printf(TEXT("trace: %s"), *L));
		}
	}
	return true;
}

namespace
{
	/** A disturbed run (the runtime checks): the executor round the kinematic
	 *  robot as Options disturb it, checked for what must hold whatever it
	 *  does -- no wheel on the ground in its window, no lifted one into the
	 *  terrain (as it is), no forbidden set, no lift before the wheels it
	 *  waits on -- with what it did as info, and its log on a failure. */
	RammsCurb::FExecDryRunResult ExecDisturbed(FAutomationTestBase& Test, const FString& What, const RammsCurb::FPlannerInput& In,
		const RammsCurb::FCurbSchedule& S, const RammsCurb::FExecDryRunOptions& Options)
	{
		const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, Options);
		Test.TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: lifted wheels into the terrain"), *What), R.IntoTerrain, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: ticks with a forbidden set off the ground"), *What), R.Counts.ForbiddenTicks, 0);
		Test.TestEqual(FString::Printf(TEXT("%s: lifts before the wheels they wait on had landed"), *What), R.EarlyLifts, 0);
		Test.AddInfo(FString::Printf(TEXT("%s: %.1f s, ended %s, done %d, faulted %d (%s) at %.2f s, halted %d, at rest %d, braking at most %.0f cm/s^2, "
										  "inclined at most %.2f deg (%.2f once halted), %d re-plans, clearance %s cm"),
			*What, R.Seconds, RammsCurb::ExecPhaseName(R.EndPhase), R.bDone ? 1 : 0, R.bFaulted ? 1 : 0, *R.FaultWhy, R.FaultAt, R.bHalted ? 1 : 0,
			R.bStopped ? 1 : 0, R.HaltBrakingCmS2, R.MaxInclinationDeg, R.HaltedInclinationDeg, R.Replans,
			R.MinSwingClearanceCm < 1e6 ? *FString::Printf(TEXT("%.2f"), R.MinSwingClearanceCm) : TEXT("-")));
		if (Test.HasAnyErrors())
		{
			for (const FString& L : R.Log)
			{
				Test.AddInfo(FString::Printf(TEXT("%s log: %s"), *What, *L));
			}
		}
		return R;
	}

	/** A fault ended the run cleanly: named (Contains), the robot halted and
	 *  brought to rest, braked no harder than twice Deceleration, upright
	 *  (within MaxIncl of level once halted). */
	void ExpectCleanFault(FAutomationTestBase& Test, const FString& What, const RammsCurb::FExecDryRunResult& R, const TCHAR* Contains,
		const FRammsCurbTuning& T, double MaxIncl = 5.0)
	{
		Test.TestTrue(FString::Printf(TEXT("%s: faulted, '%s' (%s)"), *What, Contains, *R.FaultWhy), R.bFaulted && R.FaultWhy.Contains(Contains));
		Test.TestTrue(FString::Printf(TEXT("%s: halted and at rest (%.2f cm/s)"), *What, R.FinalSpeedCmS), R.bHalted && R.bStopped && R.FinalSpeedCmS < 0.5);
		Test.TestTrue(FString::Printf(TEXT("%s: braked at most twice Deceleration (%.0f cm/s^2)"), *What, R.HaltBrakingCmS2),
			R.HaltBrakingCmS2 <= 2.0 * T.Deceleration + 1.0);
		Test.TestTrue(FString::Printf(TEXT("%s: upright once halted (%.2f deg)"), *What, R.HaltedInclinationDeg), R.HaltedInclinationDeg < MaxIncl);
	}
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorTerrainOff2cm,
	"Ramms.Curb.Executor.TerrainOff2cm",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorTerrainOff2cm::RunTest(const FString& Parameters)
{
	// The far surface off by what a plane's bias takes up (MaxPlaneBiasCm): the
	// traces ahead find it, its bias takes it up (lifted wheels carried that much
	// higher over a higher one), and the crossing is made, up and down -- no
	// fault. Off by 2 cm (TerrainMismatchCm), seen only once the front wheels
	// have begun to cross -- too late to re-plan -- more than a bias takes up: a
	// clean fault, naming it. Planned as the floor alone picks
	// (Ramms.Curb.PlantedWalkFloorShare 1, Ramms.Curb.WalkEarly 0,
	// Ramms.Curb.ChoreographyRearDuringLift 0): a walk that keeps the centre
	// wheels up longer, or begun earlier, can have the traces see the far
	// surface in time to re-plan, which is not what this tests.
	IConsoleVariable* Share = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.PlantedWalkFloorShare"));
	IConsoleVariable* Early = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.WalkEarly"));
	IConsoleVariable* RearLift = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.ChoreographyRearDuringLift"));
	const float		  ShareWas = Share ? Share->GetFloat() : 1.0f;
	const int32		  EarlyWas = Early ? Early->GetInt() : 1;
	const int32		  RearLiftWas = RearLift ? RearLift->GetInt() : 1;
	if (Share)
	{
		SetTestCVar(Share, 1.0f);
	}
	if (Early)
	{
		SetTestCVar(Early, 0);
	}
	if (RearLift)
	{
		SetTestCVar(RearLift, 0);
	}
	ON_SCOPE_EXIT
	{
		if (Share)
		{
			SetTestCVar(Share, ShareWas);
		}
		if (Early)
		{
			SetTestCVar(Early, EarlyWas);
		}
		if (RearLift)
		{
			SetTestCVar(RearLift, RearLiftWas);
		}
	};
	for (const bool bUp : { true, false })
	{
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), bUp));
		const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		if (!TestTrue(TEXT("planned"), S.IsValid()))
		{
			continue;
		}
		for (const double Off : { 1.4, -1.4, 2.0, -2.0 })
		{
			const FString				  What = FString::Printf(TEXT("Square %s, the far surface %+.1f cm"), bUp ? TEXT("up") : TEXT("down"), Off);
			RammsCurb::FExecDryRunOptions Options;
			Options.TrueOffsetCm = FVector2D(0.0, Off);
			const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
			if (FMath::Abs(Off) <= RammsCurb::MaxPlaneBiasCm)
			{
				TestTrue(FString::Printf(TEXT("%s: done, no fault (%s)"), *What, *R.FaultWhy), R.bDone && !R.bFaulted);
			}
			else
			{
				TestFalse(FString::Printf(TEXT("%s: not done"), *What), R.bDone);
				ExpectCleanFault(*this, What, R, TEXT("a plane's bias takes up"), In.Tuning);
			}
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorTerrainOff5cm,
	"Ramms.Curb.Executor.TerrainOff5cm",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorTerrainOff5cm::RunTest(const FString& Parameters)
{
	// The far surface 5 cm off: the traces ahead see it before any wheel
	// reaches it, and the crossing faults -- "terrain not as detected" -- the
	// robot braked to rest short of every window, upright; no wheel meets the
	// face or lands on what is not there.
	for (const bool bUp : { true, false })
	{
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), bUp));
		const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		if (!TestTrue(TEXT("planned"), S.IsValid()))
		{
			continue;
		}
		for (const double Off : { 5.0, -5.0 })
		{
			const FString				  What = FString::Printf(TEXT("Square %s, the far surface %+.0f cm"), bUp ? TEXT("up") : TEXT("down"), Off);
			RammsCurb::FExecDryRunOptions Options;
			Options.TrueOffsetCm = FVector2D(0.0, Off);
			const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
			TestFalse(FString::Printf(TEXT("%s: not done"), *What), R.bDone);
			ExpectCleanFault(*this, What, R, TEXT("terrain not as detected"), In.Tuning);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorNearRefit,
	"Ramms.Curb.Executor.NearRefit",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorNearRefit::RunTest(const FString& Parameters)
{
	// The surface the robot stands on 1.5 cm lower than planned (and so the
	// curb 1.5 cm taller): before any wheel has begun to cross, the traces find
	// it more than ReplanTerrainCm off, the near plane is re-fitted and the
	// crossing re-planned on it, and made.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	RammsCurb::FExecDryRunOptions Options;
	Options.TrueOffsetCm = FVector2D(-1.5, 0.0);
	const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, TEXT("Square up, the near surface 1.5 cm low"), In, S, Options);
	TestTrue(FString::Printf(TEXT("done, no fault (%s)"), *R.FaultWhy), R.bDone && !R.bFaulted);
	TestTrue(FString::Printf(TEXT("re-planned on the near surface re-fitted (%d: %s)"), R.Replans, R.ReplanWhy.Num() ? *R.ReplanWhy[0] : TEXT("")),
		R.Replans >= 1 && R.ReplanWhy.Num() > 0 && R.ReplanWhy[0].Contains(TEXT("near surface")));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorReplanBias,
	"Ramms.Curb.Executor.ReplanBias",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorReplanBias::RunTest(const FString& Parameters)
{
	// A runtime trigger's re-plan on a surface re-fitted to what the traces
	// found, adopted at once and after the time a plan made off the game thread
	// takes (0.15 s): the re-fitted surface's bias, from the adoption on, is
	// where that surface truly lies off its new plane (within a few mm) -- not
	// the old bias moved by the re-fit, which is right only where the old one
	// had caught up with the surface (one still catching up -- here through the
	// planted wheels, about 0.4 cm of 1.5 after 0.15 s -- would be left wrong
	// by the rest). The surface the robot stands on 1.5 cm low and 1.2 cm high,
	// seen from the start. (A far surface is seen by the traces only once the
	// front wheels are within 30 cm of the edge, after their lifts on this
	// robot: no re-plan, the bias takes it up -- TerrainOff2cm.)
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	for (const double Off : { -1.5, 1.2 })
	{
		for (const double Delay : { 0.0, 0.15 })
		{
			const FString				  What = FString::Printf(TEXT("Square up, the near surface %+.1f cm, re-plans adopted %.2f s after the ask"), Off, Delay);
			RammsCurb::FExecDryRunOptions Options;
			Options.TrueOffsetCm = FVector2D(Off, 0.0);
			Options.ReplanDelaySeconds = Delay;
			const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
			TestTrue(FString::Printf(TEXT("%s: done, no fault (%s)"), *What, *R.FaultWhy), R.bDone && !R.bFaulted);
			TestTrue(FString::Printf(TEXT("%s: re-planned (%d)"), *What, R.Replans), R.Replans >= 1);
			TestTrue(FString::Printf(TEXT("%s: the re-fitted surface's bias where the surface is (off by at most %.2f cm)"), *What, R.ReplanBiasErrorCm),
				R.ReplanBiasErrorCm <= 0.25);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorTracedTouchdown,
	"Ramms.Curb.Executor.TracedTouchdown",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorTracedTouchdown::RunTest(const FString& Parameters)
{
	// The sidewalk 0.45 cm higher than planned -- under what a bias follows from
	// the traces ahead (here blind), so the first wheels land with none: each
	// touches down where the trace under it finds the surface, as it reaches
	// it, rather than pressing its leg on until it stalls or the plan's
	// surface is reached.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	RammsCurb::FExecDryRunOptions Options;
	Options.TrueOffsetCm = FVector2D(0.0, 0.45);
	Options.bProbeAhead = false;
	const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, TEXT("Square up, the sidewalk 0.45 cm high"), In, S, Options);
	TestTrue(FString::Printf(TEXT("done, no fault (%s)"), *R.FaultWhy), R.bDone && !R.bFaulted);
	int32 Traced = 0;
	for (const FString& L : R.Log)
	{
		Traced += L.Contains(TEXT("touched down (on the surface traced under it)")) ? 1 : 0;
	}
	TestTrue(FString::Printf(TEXT("wheels touched down on the surface traced under them: %d"), Traced), Traced >= 1);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorLoadTouchdown,
	"Ramms.Curb.Executor.LoadTouchdown",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorLoadTouchdown::RunTest(const FString& Parameters)
{
	// The sidewalk 1 cm higher than planned and no traces to say so: a wheel set
	// down on it stands on it 1 cm early. By default its leg's load says so
	// (Ramms.Curb.LoadTouchN); without that, or on a robot that does not read
	// its legs' loads, it is down only once its leg has stopped.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	const auto Run = [&](const FString& What, double Higher, double LoadNPerCm, int32& ByLoad, double& FirstDownAt) {
		RammsCurb::FExecDryRunOptions Options;
		Options.bProbes = false;
		Options.TrueOffsetCm = FVector2D(0.0, Higher);
		Options.LoadNPerCm = LoadNPerCm;
		const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
		TestTrue(FString::Printf(TEXT("%s: done, no fault (%s)"), *What, *R.FaultWhy), R.bDone && !R.bFaulted);
		ByLoad = 0;
		FirstDownAt = -1.0;
		for (const FString& L : R.Log)
		{
			ByLoad += L.Contains(TEXT("touched down (its leg carrying")) ? 1 : 0;
			if (FirstDownAt < 0.0 && L.Contains(TEXT("touched down (")))
			{
				FirstDownAt = FCString::Atod(*L.Mid(2));
			}
		}
	};
	int32  ByLoad = 0, ByLoadOff = 0, ByLoadUnread = 0, ByLoadFlat = 0;
	double At = 0.0, AtOff = 0.0, AtUnread = 0.0, AtFlat = 0.0;
	Run(TEXT("Square up, the sidewalk 1 cm high"), 1.0, 2000.0, ByLoad, At);
	TestTrue(FString::Printf(TEXT("wheels down by their legs' loads: %d"), ByLoad), ByLoad >= 2);
	Run(TEXT("Square up, the sidewalk 1 cm high, no loads read"), 1.0, 0.0, ByLoadUnread, AtUnread);
	TestEqual(TEXT("no loads read: none down by it"), ByLoadUnread, 0);
	{
		FScopedCVarFloat Off(TEXT("Ramms.Curb.LoadTouchN"), 0.0f);
		Run(TEXT("Square up, the sidewalk 1 cm high, LoadTouchN 0"), 1.0, 2000.0, ByLoadOff, AtOff);
		TestEqual(TEXT("LoadTouchN 0: none down by it"), ByLoadOff, 0);
	}
	TestTrue(FString::Printf(TEXT("the first wheel known to be down sooner: at %.2f s, not %.2f (LoadTouchN 0) or %.2f (no loads read)"), At, AtOff, AtUnread),
		At > 0.0 && At < AtOff - 0.05 && At < AtUnread - 0.05);
	// Where the sidewalk is where it was planned, the surface itself says it first.
	Run(TEXT("Square up, the sidewalk as planned"), 0.0, 2000.0, ByLoadFlat, AtFlat);
	TestEqual(TEXT("the sidewalk as planned: none down by its load"), ByLoadFlat, 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorFalseLoad,
	"Ramms.Curb.Executor.FalseLoad",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorFalseLoad::RunTest(const FString& Parameters)
{
	// A load read of a wheel that is still in the air on its way down. A jolt
	// (under LoadTouchSeconds) is not taken for the ground. One that stays is:
	// the wheel is taken for down, the robot does not stand on it, and the dry
	// run says so (its margin).
	int32  Fooled = 0;
	double Least = TNumericLimits<double>::Max(), LeastSound = TNumericLimits<double>::Max();
	for (const TCHAR* Name : { TEXT("Square"), TEXT("Oblique30"), TEXT("ObliqueNeg30") })
	{
		for (const bool bUp : { true, false })
		{
			const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Name, bUp));
			const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
			if (!TestTrue(TEXT("planned"), S.IsValid()))
			{
				return true;
			}
			const auto Run = [&](const TCHAR* What, double Seconds, int32& ByLoad) {
				RammsCurb::FExecDryRunOptions Options;
				Options.LoadNPerCm = 2000.0;
				Options.FalseLoadN = 400.0;
				Options.FalseLoadSeconds = Seconds;
				const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, FString::Printf(TEXT("%s %s, %s"), Name, bUp ? TEXT("up") : TEXT("down"), What), In, S, Options);
				ByLoad = 0;
				for (const FString& L : R.Log)
				{
					ByLoad += L.Contains(TEXT("touched down (its leg carrying")) ? 1 : 0;
				}
				return R;
			};
			int32							   None = 0, Jolted = 0, By = 0;
			const RammsCurb::FExecDryRunResult Sound = Run(TEXT("its loads as they are"), 0.0, None);
			const RammsCurb::FExecDryRunResult Jolt = Run(TEXT("each wheel's load jolted on its way down"), 0.04, Jolted);
			const RammsCurb::FExecDryRunResult False = Run(TEXT("a load read of each wheel all its way down"), 10.0, By);
			TestEqual(TEXT("none down by its load"), None, 0);
			TestEqual(TEXT("none by a jolt"), Jolted, 0);
			TestTrue(FString::Printf(TEXT("done, no fault (%s)"), *Jolt.FaultWhy), Jolt.bDone && !Jolt.bFaulted);
			TestNearlyEqual(TEXT("a jolt changes nothing"), Jolt.MinMarginCm, Sound.MinMarginCm, 1e-6);
			AddInfo(FString::Printf(TEXT("margin %.2f cm, with a false load %.2f, %d wheels down by it"), Sound.MinMarginCm, False.MinMarginCm, By));
			Fooled += By;
			Least = FMath::Min(Least, False.MinMarginCm);
			LeastSound = FMath::Min(LeastSound, Sound.MinMarginCm);
		}
	}
	{
		// What is no such load: too little of it, one that pulls, one of a robot that reads none; and one from high over the
		// ground is believed only where the ground may be (LandingToleranceCm).
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
		const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		const auto					   Downs = [&](double LoadN, bool bHigh, double LoadNPerCm) {
			RammsCurb::FExecDryRunOptions Options;
			Options.LoadNPerCm = LoadNPerCm;
			Options.FalseLoadN = LoadN;
			Options.FalseLoadSeconds = 10.0;
			Options.bFalseLoadHigh = bHigh;
			TArray<double> Over;
			for (const FString& L : ExecDisturbed(*this, FString::Printf(TEXT("a load of %.0f N read%s"), LoadN, bHigh ? TEXT(" all the way down") : TEXT("")), In, S, Options).Log)
			{
				const int32 At = L.Contains(TEXT("touched down (its leg carrying")) ? L.Find(TEXT("its bottom ")) : INDEX_NONE;
				if (At != INDEX_NONE)
				{
					Over.Add(FCString::Atod(*L.Mid(At + 11)));
				}
			}
			return Over;
		};
		TestEqual(TEXT("250 N: none down by it"), Downs(250.0, false, 2000.0).Num(), 0);
		TestEqual(TEXT("400 N of pull: none down by it"), Downs(-400.0, false, 2000.0).Num(), 0);
		TestEqual(TEXT("400 N, no loads read: none down by it"), Downs(400.0, false, 0.0).Num(), 0);
		const TArray<double> High = Downs(400.0, true, 2000.0);
		TestTrue(FString::Printf(TEXT("400 N from the start: %d wheels down by it"), High.Num()), High.Num() >= 3);
		for (const double Over : High)
		{
			TestTrue(FString::Printf(TEXT("none further up than it may land: %.2f cm"), Over), Over <= In.Tuning.LandingToleranceCm + RammsCurb::TerrainToleranceCm);
		}
	}
	TestTrue(FString::Printf(TEXT("a load that is not there is believed: %d wheels"), Fooled), Fooled >= 20);
	TestTrue(FString::Printf(TEXT("and the robot does not stand on those: %.1f cm, not %.1f"), Least, LeastSound), Least < 0.0 && LeastSound > 2.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorLoadedBias,
	"Ramms.Curb.Executor.LoadedBias",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorLoadedBias::RunTest(const FString& Parameters)
{
	// The sidewalk 1 cm higher than planned and no traces to say so. The first
	// axle down on it, carrying, says where it is (Ramms.Curb.BiasLoadedWheels):
	// the next is set down there, and is not pressed on towards a surface 1 cm
	// under it, which lifts the robot off its other wheels.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	// How high over the surface as then known each wheel was when it was down.
	const auto Run = [&](const FString& What, double LoadNPerCm = 2000.0) {
		RammsCurb::FExecDryRunOptions Options;
		Options.bProbes = false;
		Options.TrueOffsetCm = FVector2D(0.0, 1.0);
		Options.LoadNPerCm = LoadNPerCm;
		const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
		TestTrue(FString::Printf(TEXT("%s: done, no fault (%s)"), *What, *R.FaultWhy), R.bDone && !R.bFaulted);
		TArray<double> Over;
		for (const FString& L : R.Log)
		{
			const int32 At = L.Contains(TEXT("touched down (")) ? L.Find(TEXT("its bottom ")) : INDEX_NONE;
			if (At != INDEX_NONE)
			{
				Over.Add(FCString::Atod(*L.Mid(At + 11)));
			}
		}
		return Over;
	};
	const TArray<double> Over = Run(TEXT("Square up, the sidewalk 1 cm high"));
	const TArray<double> OverUnread = Run(TEXT("Square up, the sidewalk 1 cm high, no loads read"), 0.0);
	FScopedCVarFloat	 Off(TEXT("Ramms.Curb.BiasLoadedWheels"), 0.0f);
	const TArray<double> OverOff = Run(TEXT("Square up, the sidewalk 1 cm high, BiasLoadedWheels 0"));
	if (TestTrue(TEXT("six wheels down"), Over.Num() == 6 && OverOff.Num() == 6))
	{
		TestTrue(FString::Printf(TEXT("the first axle finds it high: %+.2f, %+.2f cm"), Over[0], Over[1]), Over[0] > 0.7 && Over[1] > 0.5);
		TestTrue(FString::Printf(TEXT("the second is set down on it: %+.2f, %+.2f cm"), Over[2], Over[3]), FMath::Max(Over[2], Over[3]) < 0.4);
		TestTrue(FString::Printf(TEXT("BiasLoadedWheels 0: the second finds it high too: %+.2f, %+.2f cm"), OverOff[2], OverOff[3]),
			FMath::Min(OverOff[2], OverOff[3]) > 0.5);
		TestTrue(TEXT("no loads read: so it does, two wheels that may both float say nothing"),
			OverUnread.Num() == 6 && FMath::Min(OverUnread[2], OverUnread[3]) > 0.5);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorBiasOnBump,
	"Ramms.Curb.Executor.BiasOnBump",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorBiasOnBump::RunTest(const FString& Parameters)
{
	// A ridge across the sidewalk, as high as a surface may be off, and the
	// first axle standing on it, carrying, as the next is set down beside it.
	// The traces find the surface where it is and the wheels on something: the
	// next are set down on the surface, and are not taken for down over it.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	double Least = TNumericLimits<double>::Max();
	for (const double Past : { 42.0, 45.0, 48.0 })
	{
		RammsCurb::FExecDryRunOptions Options;
		Options.LoadNPerCm = 2000.0;
		Options.RidgeHeightCm = 1.4;
		Options.RidgeWidthCm = 20.0;
		Options.RidgePastEdgeCm = Past;
		const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, FString::Printf(TEXT("Square up, a ridge %.0f cm past the edge"), Past), In, S, Options);
		TestTrue(FString::Printf(TEXT("done, no fault (%s)"), *R.FaultWhy), R.bDone && !R.bFaulted);
		Least = FMath::Min(Least, R.MinMarginCm);
	}
	TestTrue(FString::Printf(TEXT("it stands on its wheels all the way: %.2f cm"), Least), Least > 2.0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorRidge,
	"Ramms.Curb.Executor.Ridge",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorRidge::RunTest(const FString& Parameters)
{
	// A ridge 2.5 cm high and 4 cm wide across the sidewalk, 25 cm past the
	// edge -- more than TerrainMismatchCm on a surface planned flat: the
	// crossing either makes it or faults naming it, never meeting it with a
	// wheel in the air or falling.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	RammsCurb::FExecDryRunOptions Options;
	Options.RidgeHeightCm = 2.5;
	Options.RidgePastEdgeCm = 25.0;
	Options.RidgeWidthCm = 4.0;
	const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, TEXT("Square up, a ridge past the edge"), In, S, Options);
	TestTrue(FString::Printf(TEXT("done, or faulted on the terrain (%s)"), *R.FaultWhy),
		R.bDone || (R.bFaulted && R.FaultWhy.Contains(TEXT("terrain not as detected"))));
	if (R.bFaulted)
	{
		ExpectCleanFault(*this, TEXT("a ridge"), R, TEXT("terrain not as detected"), In.Tuning);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorLandingChecks,
	"Ramms.Curb.Executor.LandingChecks",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorLandingChecks::RunTest(const FString& Parameters)
{
	// The landing check, with the traces ahead blind (the terrain monitor sees
	// nothing ahead to stop for): a front wheel set down on a sidewalk 2.2 cm
	// higher than planned is stopped by it more than LandingToleranceCm above
	// where it was to land -- a fault, naming it, and, halted, both front
	// legs held where they met the sidewalk, their commands no more than
	// PlantProbeCm under where their legs stood then (the faulting one at
	// once, the other once the halt sees it pressing) rather than sent on down
	// to where the plan has the surface (2.2 cm deeper: jacking the robot up
	// on them); one
	// coming down where a pit 3 cm deep begins just past its window finds no
	// ground there (the trace under it) -- lifted clear again, a fault, naming
	// it. With LandingToleranceCm raised to 2.5, a sidewalk 2.0 cm high is
	// within it: touched down, not left pressing on until its plant's timeout.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	{
		RammsCurb::FExecDryRunOptions Options;
		Options.bProbes = false;
		Options.TrueOffsetCm = FVector2D(0.0, 2.2);
		const FString					   What = TEXT("Square up, the sidewalk 2.2 cm high, no traces");
		const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
		ExpectCleanFault(*this, What, R, TEXT("above where it was to land"), In.Tuning);
		TestTrue(FString::Printf(TEXT("%s: a front wheel named"), *What), R.FaultWhy.Contains(TEXT("front_")));
		if (TestEqual(FString::Printf(TEXT("%s: a hold for every wheel"), *What), R.HaltHeldPressCm.Num(), In.Legs.Num()))
		{
			for (const int32 Leg : { PlanFL, PlanFR })
			{
				TestTrue(FString::Printf(TEXT("%s: '%s' held where it met the sidewalk, its command %.2f cm under its leg then (at most %.2f)"), *What,
							 *In.Legs[Leg].Name.ToString(), R.HaltHeldPressCm[Leg], RammsCurb::PlantProbeCm),
					R.HaltHeldPressCm[Leg] >= 0.0 && R.HaltHeldPressCm[Leg] <= RammsCurb::PlantProbeCm + 1e-3);
			}
		}
	}
	{
		RammsCurb::FPlannerInput Wide = In;
		Wide.Tuning.LandingToleranceCm = 2.5f;
		RammsCurb::FExecDryRunOptions Options;
		Options.bProbes = false;
		Options.TrueOffsetCm = FVector2D(0.0, 2.0);
		const FString					   What = TEXT("Square up, the sidewalk 2.0 cm high, no traces, LandingToleranceCm 2.5");
		const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, Wide, S, Options);
		int32							   Down = 0;
		for (const FString& L : R.Log)
		{
			Down += L.Contains(TEXT("front_")) && L.Contains(TEXT("touched down")) ? 1 : 0;
		}
		TestTrue(FString::Printf(TEXT("%s: the front wheels touched down (%d)"), *What, Down), Down >= 2);
		TestFalse(FString::Printf(TEXT("%s: no landing left to its timeout (%s)"), *What, *R.FaultWhy), R.FaultWhy.Contains(TEXT("did not touch down")));
	}
	{
		RammsCurb::FExecDryRunOptions Options;
		Options.bProbeAhead = false;
		Options.RidgeHeightCm = -3.0;
		Options.RidgePastEdgeCm = S.Wheels[PlanFL].DDown + 1.0;
		Options.RidgeWidthCm = 30.0;
		const FString					   What = TEXT("Square up, a pit where the fronts land, traces under the wheels only");
		const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
		ExpectCleanFault(*this, What, R, TEXT("found no ground where it was to land"), In.Tuning);
		bool bLifted = false;
		for (const FString& L : R.Log)
		{
			bLifted = bLifted || L.Contains(TEXT("lifted clear again"));
		}
		TestTrue(FString::Printf(TEXT("%s: the wheel lifted clear again"), *What), bLifted);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorAttitudeFault,
	"Ramms.Curb.Executor.AttitudeFault",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorAttitudeFault::RunTest(const FString& Parameters)
{
	// The base measured off its planned attitude half-way through the crossing
	// (a slip the model does not have), which the attitude loop -- at most
	// MaxAttitudeCorrectionDeg (3) -- cannot take out: 8 deg, still over
	// AttitudeFaultDeg after it -- a fault within half a second, the robot
	// braked to rest; 3.5 deg, over half of it until the loop has taken it
	// out -- the robot slowed to half the plan's speed meanwhile, the crossing
	// made.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	const RammsCurb::FExecDryRunResult Nominal = RammsCurb::ExecDryRun(In, S);
	if (!TestTrue(TEXT("the crossing undisturbed is made"), Nominal.bDone))
	{
		return true;
	}
	const double At = 0.5 * Nominal.Seconds;
	{
		RammsCurb::FExecDryRunOptions Options;
		Options.KickAtSeconds = At;
		Options.KickDeg = FVector2D(8.0, 0.0);
		const FString					   What = TEXT("Square up, 8 deg off its attitude");
		const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
		ExpectCleanFault(*this, What, R, TEXT("off its planned attitude"), In.Tuning, 10.0);
		TestTrue(FString::Printf(TEXT("%s: within half a second (%.2f s after)"), *What, R.FaultAt - At), R.FaultAt - At <= 0.5);
	}
	{
		RammsCurb::FExecDryRunOptions Options;
		Options.KickAtSeconds = At;
		Options.KickDeg = FVector2D(0.0, 3.5);
		const FString					   What = TEXT("Square up, 3.5 deg off its attitude");
		const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
		TestTrue(FString::Printf(TEXT("%s: done, no fault (%s)"), *What, *R.FaultWhy), R.bDone && !R.bFaulted);
		TestTrue(FString::Printf(TEXT("%s: slowed for it (%d ticks)"), *What, R.Counts.AttitudeSlowTicks), R.Counts.AttitudeSlowTicks > 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorHaltBrakes,
	"Ramms.Curb.Executor.HaltBrakes",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorHaltBrakes::RunTest(const FString& Parameters)
{
	// Halted (an abort) at points through the crossing, up and down: the robot
	// braked to rest at Deceleration -- not snapped, and never harder than
	// twice it -- no wheel on the ground in its window, none into the terrain,
	// upright; not a fault.
	for (const bool bUp : { true, false })
	{
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Oblique30"), bUp));
		const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		if (!TestTrue(TEXT("planned"), S.IsValid()))
		{
			continue;
		}
		const RammsCurb::FExecDryRunResult Nominal = RammsCurb::ExecDryRun(In, S);
		for (const double Share : { 0.3, 0.5, 0.7 })
		{
			const FString				  What = FString::Printf(TEXT("Oblique30 %s, halted %.0f %% through"), bUp ? TEXT("up") : TEXT("down"), 100.0 * Share);
			RammsCurb::FExecDryRunOptions Options;
			Options.HaltAtSeconds = Share * Nominal.Seconds;
			const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
			TestTrue(FString::Printf(TEXT("%s: halted, at rest, no fault"), *What), R.bHalted && R.bStopped && !R.bFaulted && R.FinalSpeedCmS < 0.5);
			TestTrue(FString::Printf(TEXT("%s: braked at most twice Deceleration (%.0f cm/s^2)"), *What, R.HaltBrakingCmS2),
				R.HaltBrakingCmS2 <= 2.0 * In.Tuning.Deceleration + 1.0);
			TestTrue(FString::Printf(TEXT("%s: upright (%.2f deg)"), *What, R.HaltedInclinationDeg), R.HaltedInclinationDeg < 5.0);
		}
	}
	// Halted as it begins, rolling in, before the executor's first tick has
	// worked out a braking cap: braked at Deceleration, not at twice it -- no
	// cap is taken to be under the command where none has been worked out (the
	// robot is 60 cm and more short of its first wheel's window).
	{
		RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
		In.EntrySpeedCmS = 20.0;
		const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		if (TestTrue(TEXT("planned rolling in"), S.IsValid()))
		{
			const FString				  What = TEXT("Square up, rolling in at 20 cm/s, halted at once");
			RammsCurb::FExecDryRunOptions Options;
			Options.HaltAtSeconds = 0.0;
			const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
			TestTrue(FString::Printf(TEXT("%s: halted, at rest, no fault"), *What), R.bHalted && R.bStopped && !R.bFaulted && R.FinalSpeedCmS < 0.5);
			TestTrue(FString::Printf(TEXT("%s: braked at Deceleration, not twice it (%.0f cm/s^2 of %.0f)"), *What, R.HaltBrakingCmS2,
						 static_cast<double>(In.Tuning.Deceleration)),
				R.HaltBrakingCmS2 > 0.0 && R.HaltBrakingCmS2 <= static_cast<double>(In.Tuning.Deceleration) + 1.0);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorPlantOnHold,
	"Ramms.Curb.Executor.PlantOnHold",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorPlantOnHold::RunTest(const FString& Parameters)
{
	// Halted just after the front corners have begun to lift, short of their
	// windows: with bPlantOnHold they are set down again on the road (the robot
	// then standing on every wheel) -- on it when the halt is over, not left in
	// the air where they were as the robot came to rest; without it they stay
	// up where they are. (With the chassis rising under each lift: risen
	// early, a halt as the fronts lift leaves them short of the road by the
	// rise -- the executor does not yet lower the chassis for a plant on
	// hold.)
	const FScopedRiseEarlyOff	   RiseUnderTheLifts;
	RammsCurb::FPlannerInput	   In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	for (const bool bPlant : { true, false })
	{
		In.Tuning.bPlantOnHold = bPlant;
		const FString				  What = FString::Printf(TEXT("Square up, halted as the fronts lift, bPlantOnHold %d"), bPlant ? 1 : 0);
		RammsCurb::FExecDryRunOptions Options;
		Options.HaltAtTravelCm = FMath::Max(S.Wheels[PlanFL].SLiftStart, S.Wheels[PlanFR].SLiftStart) + 3.0;
		const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, In, S, Options);
		bool							   bSetDown = false;
		for (const FString& L : R.Log)
		{
			bSetDown = bSetDown || (L.Contains(TEXT("front_")) && L.Contains(TEXT("set down on hold over the near surface")));
		}
		TestTrue(FString::Printf(TEXT("%s: halted at rest"), *What), R.bHalted && R.bStopped && !R.bFaulted);
		TestEqual(FString::Printf(TEXT("%s: a front corner set down on hold"), *What), bSetDown, bPlant);
		if (R.FinalBottomCm.Num() == In.Legs.Num())
		{
			const double Highest = FMath::Max(R.FinalBottomCm[PlanFL], R.FinalBottomCm[PlanFR]);
			if (bPlant)
			{
				TestTrue(FString::Printf(TEXT("%s: the front corners on the road when the halt is over (bottoms %+.2f / %+.2f cm)"), *What,
							 R.FinalBottomCm[PlanFL], R.FinalBottomCm[PlanFR]),
					Highest <= RammsCurb::TouchCm);
			}
			else
			{
				TestTrue(FString::Printf(TEXT("%s: a front corner still up (bottoms %+.2f / %+.2f cm)"), *What, R.FinalBottomCm[PlanFL],
							 R.FinalBottomCm[PlanFR]),
					Highest > RammsCurb::TouchCm);
			}
		}
	}
	{
		// Standing in a drive stance with the front corners 6 cm up, halted at
		// once: the robot is at rest long before the corners are down. The halt
		// is over only once they are on the road where they were sent -- not as
		// the robot came to rest, which would leave them where their commands
		// then were, in the air. (The base settles 1.1 deg nose up on the first
		// tick; the corners' targets follow the road under them.)
		RammsCurb::FPlannerInput	   Up = FrontsUp(PlanOn(PlanScenario(TEXT("Square"), true)), 6.0);
		const RammsCurb::FCurbSchedule SU = RammsCurb::PlanCrossing(Up);
		if (TestTrue(TEXT("planned with the front corners up"), SU.IsValid()))
		{
			Up.Tuning.bPlantOnHold = true;
			const FString				  What = TEXT("Square up, the front corners 6 cm up, halted at once, bPlantOnHold 1");
			RammsCurb::FExecDryRunOptions Options;
			Options.HaltAtSeconds = 0.0;
			const RammsCurb::FExecDryRunResult R = ExecDisturbed(*this, What, Up, SU, Options);
			TestTrue(FString::Printf(TEXT("%s: halted at rest"), *What), R.bHalted && R.bStopped && !R.bFaulted);
			if (TestEqual(FString::Printf(TEXT("%s: a bottom for every wheel"), *What), R.FinalBottomCm.Num(), Up.Legs.Num()))
			{
				TestTrue(FString::Printf(TEXT("%s: the front corners on the road (bottoms %+.2f / %+.2f cm)"), *What, R.FinalBottomCm[PlanFL],
							 R.FinalBottomCm[PlanFR]),
					FMath::Max(R.FinalBottomCm[PlanFL], R.FinalBottomCm[PlanFR]) <= RammsCurb::TouchCm);
			}
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorPredictedLiftMargin,
	"Ramms.Curb.Executor.PredictedLiftMargin",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorPredictedLiftMargin::RunTest(const FString& Parameters)
{
	// The live lift permit's look ahead: a centre wheel lifting on the plan's
	// position, the wheels the plan has up then up, nothing late -- the plan's
	// own sets, nothing to check. With its own side's front corner still up
	// past where the plan has it down -- a same-side corner and centre off the
	// ground together -- the plan's poses over its lift stand under
	// MinStabilityMargin, and it may not lift.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return true;
	}
	RammsCurb::FPlannerInput AtPlan = In;
	RammsCurb::AtPlanOrigin(AtPlan, S);
	const RammsCurb::FPlanModel	 M(AtPlan);
	const RammsCurb::FWheelPlan& C = S.Wheels[PlanCL];
	TestTrue(FString::Printf(TEXT("the left centre lifts after the left front has taken load (%.1f, %.1f)"), C.SLiftStart, S.Wheels[PlanFL].SLoaded),
		C.SLiftStart >= S.Wheels[PlanFL].SLoaded);
	double		   At = 0.0;
	const double   Never = -TNumericLimits<double>::Max();
	TArray<double> UpUntil;
	UpUntil.Init(Never, 6);
	const double None = RammsCurb::PredictedLiftMargin(M, S, PlanCL, C.SLiftStart, UpUntil, At);
	TestEqual(TEXT("on the plan's position, nothing late: nothing to check"), None, TNumericLimits<double>::Max());
	UpUntil[PlanFL] = C.SLiftStart + 20.0;
	const double Late = RammsCurb::PredictedLiftMargin(M, S, PlanCL, C.SLiftStart, UpUntil, At);
	TestTrue(FString::Printf(TEXT("the left front up 20 cm more: %.2f cm at %.0f cm, under MinStabilityMargin %.1f"), Late, At,
				 In.Tuning.MinStabilityMargin),
		Late < In.Tuning.MinStabilityMargin && At < C.SLiftStart + 20.0);
	UpUntil[PlanFL] = C.SLiftStart - 1.0;
	const double Down = RammsCurb::PredictedLiftMargin(M, S, PlanCL, C.SLiftStart, UpUntil, At);
	TestEqual(TEXT("the left front down before the lift begins: nothing to check"), Down, TNumericLimits<double>::Max());

	// A plan that lifts the left rear the moment the left centre has taken
	// load: from the left centre's own lift position (either sample parity),
	// nothing late, the sets are the plan's own up to its landing -- the
	// sample where it has taken load and the rear is up is not one with it up.
	RammsCurb::FCurbSchedule Tight = S;
	for (RammsCurb::FScheduleSample& Sm : Tight.Samples)
	{
		if (Sm.S >= C.SLoaded && Sm.S < C.SLoaded + 10.0)
		{
			Sm.AirborneMask |= 1u << PlanRL;
		}
	}
	UpUntil[PlanFL] = Never;
	for (const double Off : { 0.0, Tight.SampleCm })
	{
		const double Next = RammsCurb::PredictedLiftMargin(M, Tight, PlanCL, C.SLiftStart + Off, UpUntil, At);
		TestEqual(FString::Printf(TEXT("the left rear lifting as the left centre takes load (from %.1f): nothing to check"), C.SLiftStart + Off), Next,
			TNumericLimits<double>::Max());
	}
	return true;
}

// The per-wheel gait is the default: a controller added with its tuning left
// alone crosses wheel by wheel, and the per-axle gait is still there to ask
// for.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerDefaultGaitPerWheel,
	"Ramms.Curb.Planner.DefaultGaitPerWheel",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbPlannerDefaultGaitPerWheel::RunTest(const FString& Parameters)
{
	TestEqual(TEXT("the tuning's default gait is per wheel"), FRammsCurbTuning().Gait, ERammsCurbGait::PerWheel);
	const URammsCurbNegotiationController* Default = GetDefault<URammsCurbNegotiationController>();
	TestTrue(TEXT("so is a controller's as constructed"), Default && Default->Tuning.Gait == ERammsCurbGait::PerWheel);
	TestTrue(TEXT("the per-axle gait is still an option"), StaticEnum<ERammsCurbGait>()->IsValidEnumValue(static_cast<int64>(ERammsCurbGait::PerAxle)));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorSeatServesBlockedLift,
	"Ramms.Curb.Executor.SeatServesBlockedLift",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorSeatServesBlockedLift::RunTest(const FString& Parameters)
{
	// A seat whose platform sags nose-up under its load stands the rider's
	// mass aft of where the plan has it, and a corner's lift that is due with
	// the seat forward is refused on the margin the robot would stand with.
	// Left to its plan (Ramms.Curb.SeatServesBlockedLift 0) the seat goes on
	// back aft with the travel -- the plan has the wheel up by then -- while
	// the robot creeps to the wheel's deadline and rests there, where nothing
	// changes any more. Sent for the blocked lift (1, the default) the seat
	// brings the mass over the wheels that will carry it until the lift may
	// begin, and the crossing is made.
	IConsoleVariable* Serve = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.SeatServesBlockedLift"));
	if (!TestNotNull(TEXT("Ramms.Curb.SeatServesBlockedLift"), Serve))
	{
		return true;
	}
	const int32 ServeWas = Serve->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Serve, ServeWas);
	};
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.Tuning.LegSpeed = 60.0f;
	In.Tuning.LegAcceleration = 800.0f;
	In.Tuning.CenterShiftSpeed = 45.0f;
	RammsCurb::FModelSeat& Seat = In.Model.Seat;
	Seat.bHas = true;
	Seat.ZeroPivot = FVector2D(0.0, 30.0);
	Seat.MechanismMassKg = 5.0;
	Seat.PayloadMassKg = 40.0;
	Seat.PayloadOffset = FVector2D(0.0, 40.0);
	Seat.HeightCm = 40.0;
	Seat.XRange = FVector2D(-20.0, 27.0);
	Seat.ShiftSpeedCmS = 30.0;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, seated"));
	if (!TestTrue(FString::Printf(TEXT("planned (%s)"), *S.Summary), S.IsValid()) || !TestTrue(TEXT("its seat planned"), S.bSeatPlanned))
	{
		return true;
	}
	const auto Run = [&](int32 On, double PitchOffDeg) {
		SetTestCVar(Serve, On);
		RammsCurb::FExecDryRunOptions Options;
		Options.SeatPitchOffDeg = PitchOffDeg;
		Options.MaxSeconds = 30.0;
		return RammsCurb::ExecDryRun(In, S, Options);
	};
	const auto Served = [](const RammsCurb::FExecDryRunResult& R) {
		return R.Log.ContainsByPredicate([](const FString& L) { return L.Contains(TEXT("for a blocked lift")); });
	};
	// As planned (no sag): nothing blocked on the margin, nothing for the seat
	// to serve, and the two runs are the same run.
	{
		const RammsCurb::FExecDryRunResult Off = Run(0, 0.0), On = Run(1, 0.0);
		TestTrue(TEXT("no sag: crossed either way"), Off.bDone && On.bDone);
		TestFalse(TEXT("no sag: the seat never left its plan"), Served(On));
		TestEqual(TEXT("no sag: the same run"), On.Seconds, Off.Seconds);
	}
	// The more it sags the longer the lift waits: served, the crossing is made
	// wherever it is made left to its plan and takes no longer, and at the
	// deepest sags it is the quicker (or the only one made).
	bool bShown = false;
	for (const double Deg : { 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0 })
	{
		const RammsCurb::FExecDryRunResult Off = Run(0, Deg), On = Run(1, Deg);
		AddInfo(FString::Printf(TEXT("platform %.0f deg nose-up: left to its plan %s in %.2f s (%d lifts blocked, %d holds, least margin %.2f cm); "
									 "served %s in %.2f s (%d lifts blocked, %d holds, least margin %.2f cm)%s"),
			Deg, Off.bDone ? TEXT("crossed") : TEXT("did not cross"), Off.Seconds, Off.Counts.LiftsBlocked, Off.Counts.Holds, Off.MinMarginCm,
			On.bDone ? TEXT("crossed") : TEXT("did not cross"), On.Seconds, On.Counts.LiftsBlocked, On.Counts.Holds, On.MinMarginCm,
			Served(On) ? TEXT("; the seat sent for a blocked lift") : TEXT("")));
		TestTrue(FString::Printf(TEXT("%.0f deg: served, it crosses wherever it crossed left to its plan"), Deg), On.bDone || !Off.bDone);
		if (Off.Counts.LiftsBlocked > 0 || !Off.bDone)
		{
			TestTrue(FString::Printf(TEXT("%.0f deg: a lift blocked on the margin, the seat sent for it"), Deg), Served(On));
		}
		if (On.bDone)
		{
			TestFalse(FString::Printf(TEXT("%.0f deg: served, no fault (%s)"), Deg, *On.FaultWhy), On.bFaulted);
			TestEqual(FString::Printf(TEXT("%.0f deg: served, no wheel on the ground inside its window"), Deg), On.KeepOffViolations, 0);
		}
		if (On.bDone && Off.bDone)
		{
			TestTrue(FString::Printf(TEXT("%.0f deg: served, no longer (%.2f s against %.2f)"), Deg, On.Seconds, Off.Seconds), On.Seconds <= Off.Seconds + 0.03);
		}
		bShown = bShown || (On.bDone && (!Off.bDone || On.Seconds <= Off.Seconds - 0.1));
	}
	TestTrue(TEXT("a sag at which the seat sent for the blocked lift makes the crossing quicker, or makes it at all"), bShown);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorSeatServeStays,
	"Ramms.Curb.Executor.SeatServeStays",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorSeatServeStays::RunTest(const FString& Parameters)
{
	// A seat that is to stay where it is (sent for a blocked lift with nowhere
	// better to go, or at the margin the lift goes on at) is sent toward where
	// it comes to rest from the rate it has (SeatRestAt), so the executor's
	// easing brings it to rest: its command's speed never changes by more than
	// the easing's a tick, it never turns back, and it stops within a tick's
	// travel of where a steady slowing from that rate would.
	const double Accel = 60.0, Dt = 0.0625, ShiftRate = 30.0;
	for (const double Rate0 : { 30.0, 12.0, -20.0, 2.0 })
	{
		double X = 5.0, Rate = Rate0;
		double MostChange = 0.0;
		bool   bTurned = false;
		int32  Ticks = 0;
		for (; Ticks < 200 && Rate != 0.0; ++Ticks)
		{
			// (The executor's easing toward what the seat is sent to.)
			const double Want = RammsCurb::SeatRestAt(X, Rate, Accel, Dt);
			const double Togo = Want - X;
			const double Goal = FMath::Sign(Togo) * FMath::Min(ShiftRate, FMath::Sqrt(2.0 * Accel * FMath::Abs(Togo)));
			const double Eased = Rate + FMath::Clamp(Goal - Rate, -Accel * Dt, Accel * Dt);
			const double Next = Eased * Togo >= 0.0 && FMath::Abs(Eased * Dt) >= FMath::Abs(Togo) ? Want : X + Eased * Dt;
			const double NewRate = (Next - X) / Dt;
			MostChange = FMath::Max(MostChange, FMath::Abs(NewRate - Rate));
			bTurned |= NewRate * Rate0 < -1e-9;
			X = Next;
			Rate = NewRate;
		}
		const double Steady = 5.0 + FMath::Sign(Rate0) * Rate0 * Rate0 / (2.0 * Accel);
		TestTrue(FString::Printf(TEXT("from %+.0f cm/s: at rest (after %d ticks)"), Rate0, Ticks), Rate == 0.0);
		TestTrue(FString::Printf(TEXT("from %+.0f cm/s: its speed changed by %.2f cm/s a tick at most (the easing's %.2f)"), Rate0, MostChange, Accel * Dt),
			MostChange <= Accel * Dt + 1e-9);
		TestFalse(FString::Printf(TEXT("from %+.0f cm/s: never turned back"), Rate0), bTurned);
		TestTrue(FString::Printf(TEXT("from %+.0f cm/s: stopped at %+.2f cm, a steady slowing's %+.2f"), Rate0, X, Steady),
			FMath::Abs(X - Steady) <= FMath::Abs(Rate0) * Dt + 1e-9);
	}
	// Without an easing it stays where it is.
	TestEqual(TEXT("no easing: where it is"), RammsCurb::SeatRestAt(5.0, 30.0, 0.0, Dt), 5.0);
	TestEqual(TEXT("no tick: where it is"), RammsCurb::SeatRestAt(5.0, 30.0, Accel, 0.0), 5.0);
	TestEqual(TEXT("at rest: where it is"), RammsCurb::SeatRestAt(5.0, 0.0, Accel, Dt), 5.0);

	// Where the seat is sent for a blocked lift (SeatServeMove), on margins
	// that rise 0.5 cm per cm forward from 1.0 where the seat is, the lift's
	// floor at 3.0 and a reach of -20..27 cm.
	{
		const FVector2D Reach(-20.0, 27.0);
		const auto		Rising = [](double D) { return 1.0 + 0.5 * D; };
		const auto		Falling = [](double D) { return 1.0 - 0.5 * D; };
		const auto		Flat = [](double) { return 1.0; };
		TestEqual(TEXT("the least whole probe that reaches the floor"), RammsCurb::SeatServeMove(0.0, Reach, 3.0, 1.0, Rising), 4.0, 1e-9);
		TestEqual(TEXT("aft where aft raises it"), RammsCurb::SeatServeMove(0.0, Reach, 3.0, 1.0, Falling), -4.0, 1e-9);
		TestEqual(TEXT("nowhere better: no move"), RammsCurb::SeatServeMove(0.0, Reach, 3.0, 1.0, Flat), 0.0, 0.0);
		// The floor out of reach: the best there is, the end of the reach.
		TestEqual(TEXT("the floor out of reach: to the end"), RammsCurb::SeatServeMove(24.5, Reach, 3.0, 1.0, Rising), 2.5, 1e-9);
		// Within a probe of the end: that end is still somewhere to go (a probe
		// of a whole centimetre from there fell outside the reach, and the seat
		// was told it had nowhere better).
		TestEqual(TEXT("0.4 cm from the forward end: to the end"), RammsCurb::SeatServeMove(26.6, Reach, 3.0, 1.0, Rising), 0.4, 1e-9);
		TestEqual(TEXT("0.4 cm from the aft end: to the end"), RammsCurb::SeatServeMove(-19.6, Reach, 3.0, 1.0, Falling), -0.4, 1e-9);
		TestEqual(TEXT("at the end, the margin better past it: no move"), RammsCurb::SeatServeMove(27.0, Reach, 3.0, 1.0, Rising), 0.0, 0.0);
	}

	// And in a crossing (the sagging seat of SeatServesBlockedLift, eased): the
	// seat is sent for a blocked lift once for each lift blocked and handed
	// back to its plan once -- not back and forth from tick to tick, as it was
	// before the serve kept it where the lift goes on.
	IConsoleVariable* Serve = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.SeatServesBlockedLift"));
	if (!TestNotNull(TEXT("Ramms.Curb.SeatServesBlockedLift"), Serve))
	{
		return true;
	}
	const int32 ServeWas = Serve->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Serve, ServeWas);
	};
	SetTestCVar(Serve, 1);
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.Tuning.LegSpeed = 60.0f;
	In.Tuning.LegAcceleration = 800.0f;
	In.Tuning.CenterShiftSpeed = 45.0f;
	RammsCurb::FModelSeat& Seat = In.Model.Seat;
	Seat.bHas = true;
	Seat.ZeroPivot = FVector2D(0.0, 30.0);
	Seat.MechanismMassKg = 5.0;
	Seat.PayloadMassKg = 40.0;
	Seat.PayloadOffset = FVector2D(0.0, 40.0);
	Seat.HeightCm = 40.0;
	Seat.XRange = FVector2D(-20.0, 27.0);
	Seat.ShiftSpeedCmS = 30.0;
	Seat.ShiftAccelCmS2 = 60.0;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, seated, eased"));
	if (!TestTrue(FString::Printf(TEXT("planned (%s)"), *S.Summary), S.IsValid()) || !TestTrue(TEXT("its seat planned"), S.bSeatPlanned))
	{
		return true;
	}
	bool bServed = false;
	for (const double Deg : { 20.0, 30.0, 40.0 })
	{
		RammsCurb::FExecDryRunOptions Options;
		Options.SeatPitchOffDeg = Deg;
		Options.MaxSeconds = 30.0;
		const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, Options);
		int32							   Sent = 0, Back = 0;
		for (const FString& L : R.Log)
		{
			Sent += L.Contains(TEXT("for a blocked lift")) ? 1 : 0;
			Back += L.Contains(TEXT("seat back on its plan")) ? 1 : 0;
		}
		AddInfo(FString::Printf(TEXT("platform %.0f deg nose-up, eased: %s in %.2f s; the seat sent for a blocked lift %d times, back on its plan %d times, %d lifts blocked"),
			Deg, R.bDone ? TEXT("crossed") : TEXT("did not cross"), R.Seconds, Sent, Back, R.Counts.LiftsBlocked));
		bServed |= Sent > 0;
		TestTrue(FString::Printf(TEXT("%.0f deg: sent for a blocked lift once for each lift blocked at most (%d for %d)"), Deg, Sent, R.Counts.LiftsBlocked),
			Sent <= FMath::Max(1, R.Counts.LiftsBlocked));
		TestTrue(FString::Printf(TEXT("%.0f deg: each time handed back once (%d back for %d sent)"), Deg, Back, Sent), Back <= Sent && Back >= Sent - 1);
		if (R.bDone)
		{
			TestFalse(FString::Printf(TEXT("%.0f deg: no fault (%s)"), Deg, *R.FaultWhy), R.bFaulted);
		}
	}
	TestTrue(TEXT("a sag at which the seat was sent for a blocked lift"), bServed);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerSeatHome,
	"Ramms.Curb.Planner.SeatHome",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerSeatHome::RunTest(const FString& Parameters)
{
	// Where the seat is free, among the fore/afts that keep the pose well
	// enough the one nearest home wins, and home follows the crossing: the
	// aft end of the reach until a wheel stands on the far side, the forward
	// end while some do and others are still to come, the aft end again once
	// every wheel is across (the outdoor stance's seat). On level ground with
	// a light seat every fore/aft keeps the pose, so the seat sits at home.
	// That is without the centre hand-off (Ramms.Curb.ClimbCentreHandOff 0);
	// with it (the default), home is the aft end throughout -- the seat goes
	// forward only as far as a pose needs.
	TOptional<FScopedCVarInt> NoHandOff;
	NoHandOff.Emplace(TEXT("Ramms.Curb.ClimbCentreHandOff"), 0);
	RammsCurb::FPlannerInput In = PlanOn(PlanTerrain(0.0, 0.0));
	RammsCurb::FModelSeat&	 Seat = In.Model.Seat;
	Seat.bHas = true;
	Seat.ZeroPivot = FVector2D(16.5, 30.0);
	Seat.MechanismMassKg = 2.0;
	Seat.PayloadMassKg = 3.0;
	Seat.PayloadOffset = FVector2D(0.0, 40.0);
	Seat.HeightCm = 40.0;
	Seat.XRange = FVector2D(-20.0, 27.0);
	Seat.ShiftSpeedCmS = 30.0;
	const RammsCurb::FPlanModel M(In);
	auto						SeatAt = [&](uint32 OnFar) {
		   RammsCurb::FInstantQuery Q;
		   Q.S = 0.0;
		   Q.OnFar = OnFar;
		   return M.Evaluate(Q, PlanStandCm).SeatX;
	};
	const uint32 Fronts = (1u << PlanFL) | (1u << PlanFR);
	const uint32 All = (1u << 6) - 1u;
	TestEqual(TEXT("no wheel across: the aft end of the reach"), SeatAt(0u), -20.0, 1e-6);
	TestEqual(TEXT("the fronts across: the forward end"), SeatAt(Fronts), 27.0, 1e-6);
	TestEqual(TEXT("the fronts and centres across: still the forward end"), SeatAt(Fronts | (1u << PlanCL) | (1u << PlanCR)), 27.0, 1e-6);
	TestEqual(TEXT("every wheel across: the aft end again"), SeatAt(All), -20.0, 1e-6);
	// The rears landing on the far side but not yet loaded: not across, so
	// the seat stays at the forward end for them.
	{
		RammsCurb::FInstantQuery Q;
		Q.S = 0.0;
		Q.Airborne = (1u << PlanRL) | (1u << PlanRR);
		Q.Touching = Q.Airborne;
		Q.OnFar = All;
		TestEqual(TEXT("the rears landing: still the forward end"), M.Evaluate(Q, PlanStandCm).SeatX, 27.0, 1e-6);
	}
	// Held somewhere: there, whatever the crossing's phase.
	RammsCurb::FInstantQuery Q;
	Q.S = 0.0;
	Q.SeatX = 5.0;
	TestEqual(TEXT("held at 5: at 5"), M.Evaluate(Q, PlanStandCm).SeatX, 5.0, 1e-6);
	// With the hand-off: the aft end in every phase (every fore/aft keeps the
	// pose here).
	NoHandOff.Reset();
	FScopedCVarInt				HandOff(TEXT("Ramms.Curb.ClimbCentreHandOff"), 1);
	const RammsCurb::FPlanModel MH(In);
	auto						SeatAtH = [&](uint32 OnFar) {
		   RammsCurb::FInstantQuery QH;
		   QH.S = 0.0;
		   QH.OnFar = OnFar;
		   return MH.Evaluate(QH, PlanStandCm).SeatX;
	};
	TestEqual(TEXT("hand-off: no wheel across, the aft end"), SeatAtH(0u), -20.0, 1e-6);
	TestEqual(TEXT("hand-off: the fronts across, still the aft end"), SeatAtH(Fronts), -20.0, 1e-6);
	TestEqual(TEXT("hand-off: every wheel across, the aft end"), SeatAtH(All), -20.0, 1e-6);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerEasedLiftsWaitForTheSeat,
	"Ramms.Curb.Planner.EasedLiftsWaitForTheSeat",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerEasedLiftsWaitForTheSeat::RunTest(const FString& Parameters)
{
	// A lift is eased earlier only where the robot stands with the seat where
	// it can be by then -- following the plan's seat no faster than it shifts
	// -- not where the instant would put it. The plain plan does not depend on
	// the seat's speed, so square on (every lift waiting on the landing before
	// it) a slow seat's lifts begin no earlier than an instant one's; at an
	// angle the lifts ease into one another's room, and only the plans are
	// checked. (A seated crossing's dry run: Ramms.Curb.Planner.
	// SeatReturnInHandBack.) Without the centre hand-off: with it the plan
	// kept -- which walk, held or not -- weighs the seat's speed.
	FScopedCVarInt NoHandOff(TEXT("Ramms.Curb.ClimbCentreHandOff"), 0);
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
	{
		RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
		In.Tuning.LegSpeed = 60.0f;
		In.Tuning.LegAcceleration = 800.0f;
		In.Tuning.LiftEaseSeconds = 3.0f;
		RammsCurb::FModelSeat& Seat = In.Model.Seat;
		Seat.bHas = true;
		Seat.ZeroPivot = FVector2D(0.0, 30.0);
		Seat.MechanismMassKg = 5.0;
		Seat.PayloadMassKg = 40.0;
		Seat.PayloadOffset = FVector2D(0.0, 40.0);
		Seat.HeightCm = 40.0;
		Seat.XRange = FVector2D(-20.0, 27.0);
		RammsCurb::FCurbSchedule Plans[2];
		const double			 Speeds[2] = { 1000.0, 5.0 };
		for (int32 j = 0; j < 2; ++j)
		{
			Seat.ShiftSpeedCmS = Speeds[j];
			const FString What = FString::Printf(TEXT("%s up, the seat at %.0f cm/s"), Id, Speeds[j]);
			Plans[j] = PlanAndLog(*this, In, *What);
			if (!TestTrue(FString::Printf(TEXT("%s: planned (%s)"), *What, *Plans[j].Summary), Plans[j].IsValid()))
			{
				continue;
			}
			PlanCheckWheels(*this, Plans[j], *What);
			PlanCheckSamples(*this, In, Plans[j], *What);
		}
		if (!Plans[0].IsValid() || !Plans[1].IsValid())
		{
			continue;
		}
		int32 Later = 0;
		for (int32 i = 0; i < Plans[0].Wheels.Num(); ++i)
		{
			const RammsCurb::FWheelPlan& Fast = Plans[0].Wheels[i];
			const RammsCurb::FWheelPlan& Slow = Plans[1].Wheels[i];
			if (Fast.bHeldFromStart || Slow.bHeldFromStart)
			{
				continue;
			}
			if (FCString::Strcmp(Id, TEXT("Square")) == 0)
			{
				TestTrue(FString::Printf(TEXT("%s: %s lifts no earlier with the slow seat (%.1f against %.1f)"), Id, PlanLegName[i], Slow.SLiftStart, Fast.SLiftStart),
					Slow.SLiftStart >= Fast.SLiftStart - 1.0);
			}
			Later += Slow.SLiftStart > Fast.SLiftStart + 1.0 ? 1 : 0;
		}
		AddInfo(FString::Printf(TEXT("%s: %d lifts begin later with the slow seat"), Id, Later));
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerWorkBudget,
	"Ramms.Curb.Planner.WorkBudget",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerWorkBudget::RunTest(const FString& Parameters)
{
	// Ramms.Curb.PlanWorkBudget: once no plan is level at its own speeds, a grid
	// whose work passes the budget gives up and the crossing is refused, saying
	// so; a level plan is never given up for it.
	IConsoleVariable* Budget = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.PlanWorkBudget"));
	if (!TestNotNull(TEXT("Ramms.Curb.PlanWorkBudget"), Budget))
	{
		return false;
	}
	const int32 Was = Budget->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Budget, Was);
	};
	RammsCurb::FPlannerInput Level = PlanOn(PlanScenario(TEXT("Square"), true));
	// A floor the crossing cannot keep, no tilt and no stop (Ramms.Curb.Planner.
	// FloorRespected): every fallback search runs, and none plans.
	RammsCurb::FPlannerInput Fallback = Level;
	Fallback.Tuning.MinSpeedFraction = 0.95f;
	Fallback.Tuning.MaxPlannedTiltDeg = 0.0f;
	Fallback.Tuning.bAllowPlannedStop = false;

	SetTestCVar(Budget, 1);
	const RammsCurb::FCurbSchedule Kept = PlanAndLog(*this, Level, TEXT("Square up, budget 1"));
	TestEqual(TEXT("a level plan is never given up for the budget"), FString(RammsCurb::PlanClassName(Kept.Class)), FString(TEXT("level")));
	const RammsCurb::FCurbSchedule Over = PlanAndLog(*this, Fallback, TEXT("Square up, floor 95 %, budget 1"));
	TestEqual(TEXT("past the budget in the fallback searches: refused"), FString(RammsCurb::PlanClassName(Over.Class)), FString(TEXT("refused")));
	TestTrue(FString::Printf(TEXT("...saying so (%s)"), *Over.Summary), Over.Summary.Contains(TEXT("planning budget")));

	SetTestCVar(Budget, 0);
	const RammsCurb::FCurbSchedule Unbounded = PlanAndLog(*this, Fallback, TEXT("Square up, floor 95 %, no budget"));
	TestEqual(TEXT("no budget: refused all the same"), FString(RammsCurb::PlanClassName(Unbounded.Class)), FString(TEXT("refused")));
	TestFalse(FString::Printf(TEXT("...for its own reason (%s)"), *Unbounded.Summary), Unbounded.Summary.Contains(TEXT("planning budget")));
	TestTrue(FString::Printf(TEXT("...after more work (%lld against %lld)"), static_cast<long long>(Unbounded.PlanWork), static_cast<long long>(Over.PlanWork)),
		Unbounded.PlanWork > Over.PlanWork);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerWorkBudgetKeepsPlanInHand,
	"Ramms.Curb.Planner.WorkBudgetKeepsPlanInHand",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerWorkBudgetKeepsPlanInHand::RunTest(const FString& Parameters)
{
	// Ramms.Curb.PlanWorkBudget refuses a crossing no fallback search has found
	// a plan for; it does not refuse one whose plan is in hand. A crossing with
	// no level plan and a tilted one, whose slowed second search for a lesser
	// tilt runs after the tilted plan is found: with the budget just under the
	// work the crossing takes unbudgeted -- past the work the tilted plan was
	// found at -- the crossing is planned, tilted, and with the hold and the
	// seat path the unbudgeted plan has. A budget far under the work that finds
	// the plan still refuses; a budget over the crossing's work changes nothing.
	//
	// One grid planned one evaluation at a time (Ramms.Curb.AnchorGrid 1,
	// Ramms.Curb.PlanForks 1), so that the work is one count, the same every
	// run, and nothing but the budget can stop the planner.
	IConsoleVariable* Budget = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.PlanWorkBudget"));
	if (!TestNotNull(TEXT("Ramms.Curb.PlanWorkBudget"), Budget))
	{
		return false;
	}
	for (const TCHAR* Name : { TEXT("Ramms.Curb.PlanForks"), TEXT("Ramms.Curb.AnchorGrid"), TEXT("Ramms.Curb.SlowBeforeTilt") })
	{
		if (!TestNotNull(Name, IConsoleManager::Get().FindConsoleVariable(Name)))
		{
			return false;
		}
	}
	const int32 Was = Budget->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Budget, Was);
	};
	FScopedCVarInt OneAtATime(TEXT("Ramms.Curb.PlanForks"), 1);
	FScopedCVarInt OneGrid(TEXT("Ramms.Curb.AnchorGrid"), 1);
	FScopedCVarInt SlowedPass(TEXT("Ramms.Curb.SlowBeforeTilt"), 1);

	// The road rising into the curb (Ramms.Curb.DryRun.RoadRisesTilted): no
	// plan is level, the least tilt plans.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("RoadRises"), true));
	In.Tuning.MaxPlannedTiltDeg = 6.0f;
	auto Tilted = [](const RammsCurb::FCurbSchedule& S) { return S.IsValid() && S.Stage == RammsCurb::EPlanStage::Tilt; };
	auto ForTheBudget = [](const RammsCurb::FCurbSchedule& S) { return !S.IsValid() && S.Summary.Contains(TEXT("no plan within the planning budget")); };
	auto SamePlan = [](const RammsCurb::FCurbSchedule& P, const RammsCurb::FCurbSchedule& Q) {
		bool bSame = P.Class == Q.Class && P.Stage == Q.Stage && P.PlanWork == Q.PlanWork && P.PlannedMaxTiltDeg == Q.PlannedMaxTiltDeg
			&& P.VFloor == Q.VFloor && P.bSeatPlanned == Q.bSeatPlanned && P.bCentresHeld == Q.bCentresHeld && P.Samples.Num() == Q.Samples.Num();
		for (int32 k = 0; bSame && k < P.Samples.Num(); ++k)
		{
			const RammsCurb::FScheduleSample& A = P.Samples[k];
			const RammsCurb::FScheduleSample& B = Q.Samples[k];
			bSame = A.V == B.V && A.B == B.B && A.X[0] == B.X[0] && A.X[1] == B.X[1] && A.AirborneMask == B.AirborneMask && A.PitchDeg == B.PitchDeg
				&& A.RollDeg == B.RollDeg;
		}
		return bSame;
	};

	SetTestCVar(Budget, 0);
	const RammsCurb::FCurbSchedule Unbudgeted = PlanAndLog(*this, In, TEXT("RoadRises up, no budget"));
	if (!TestTrue(FString::Printf(TEXT("no budget: a tilted plan (%s)"), *Unbudgeted.Summary), Tilted(Unbudgeted)))
	{
		return true;
	}
	// (The tilt search's line twice: at the plans' speeds, and again slowed for
	// a lesser tilt -- the pass a budget used to refuse the plan in hand for.)
	int32 Searches = 0;
	for (const FString& L : Unbudgeted.Lines)
	{
		Searches += L.StartsWith(TEXT("tilt search:")) ? 1 : 0;
	}
	TestTrue(FString::Printf(TEXT("no budget: the slowed search for a lesser tilt ran (%d tilt searches)"), Searches), Searches >= 2);
	const int64 W0 = Unbudgeted.PlanWork;
	if (!TestTrue(FString::Printf(TEXT("no budget: work enough to budget (%lld instants)"), static_cast<long long>(W0)), W0 > 10000 && W0 < 100000000))
	{
		return true;
	}

	// Just under the unbudgeted work: the plan is in hand by then, and is kept.
	SetTestCVar(Budget, static_cast<int32>(W0 - 1));
	const RammsCurb::FCurbSchedule Under = PlanAndLog(*this, In, TEXT("RoadRises up, the budget one under its work"));
	TestTrue(FString::Printf(TEXT("the budget one under its work: not refused (%s)"), *Under.Summary), Under.IsValid());
	TestFalse(TEXT("...and not for the budget"), Under.Summary.Contains(TEXT("no plan within the planning budget")));
	TestTrue(TEXT("...a tilted plan"), Tilted(Under));
	TestTrue(FString::Printf(TEXT("...tilted within the limit (%.2f deg of %.2f)"), Under.PlannedMaxTiltDeg, static_cast<double>(In.Tuning.MaxPlannedTiltDeg)),
		Under.PlannedMaxTiltDeg <= static_cast<double>(In.Tuning.MaxPlannedTiltDeg) + 1e-6);

	// Budgets from there down: a crossing that plans is the tilted one, no less
	// tilted than unbudgeted (only the search for a lesser tilt is cut short),
	// with the unbudgeted plan's seat path and ground hold -- not one put out
	// without them because the budget ran out as they were made; a crossing
	// that does not plan is refused for the budget, and says so.
	int32		Planned = 0, Refused = 0;
	const int64 Budgets[] = { W0 - 1, W0 - 100, W0 - 1000, W0 - 5000, 9 * W0 / 10, 8 * W0 / 10, 7 * W0 / 10, 6 * W0 / 10, W0 / 2 };
	for (const int64 Limit : Budgets)
	{
		SetTestCVar(Budget, static_cast<int32>(Limit));
		const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
		const FString				   What = FString::Printf(TEXT("budget %lld of %lld"), static_cast<long long>(Limit), static_cast<long long>(W0));
		if (!S.IsValid())
		{
			++Refused;
			TestTrue(FString::Printf(TEXT("%s: refused for the budget (%s)"), *What, *S.Summary), ForTheBudget(S));
			continue;
		}
		++Planned;
		TestTrue(FString::Printf(TEXT("%s: a tilted plan (%s)"), *What, *S.Summary), Tilted(S));
		TestTrue(FString::Printf(TEXT("%s: tilted %.2f deg, within the limit and no less than unbudgeted (%.2f)"), *What, S.PlannedMaxTiltDeg,
					 Unbudgeted.PlannedMaxTiltDeg),
			S.PlannedMaxTiltDeg <= static_cast<double>(In.Tuning.MaxPlannedTiltDeg) + 1e-6 && S.PlannedMaxTiltDeg >= Unbudgeted.PlannedMaxTiltDeg - 1e-6);
		TestTrue(FString::Printf(TEXT("%s: the seat planned as unbudgeted"), *What), S.bSeatPlanned == Unbudgeted.bSeatPlanned);
		TestTrue(FString::Printf(TEXT("%s: the centre wheels held as unbudgeted"), *What), S.bCentresHeld == Unbudgeted.bCentresHeld);
	}
	AddInfo(FString::Printf(TEXT("of %d budgets under the crossing's work, %d planned and %d were refused"), static_cast<int32>(UE_ARRAY_COUNT(Budgets)), Planned,
		Refused));

	// Far under the work that finds the tilted plan: nothing in hand, refused.
	SetTestCVar(Budget, static_cast<int32>(W0 / 10));
	const RammsCurb::FCurbSchedule Tenth = PlanAndLog(*this, In, TEXT("RoadRises up, the budget a tenth of its work"));
	TestTrue(FString::Printf(TEXT("the budget a tenth of its work: refused for the budget (%s)"), *Tenth.Summary), ForTheBudget(Tenth));

	// Over the crossing's work (and at the default, where that is over it):
	// the plan sample for sample the unbudgeted one, for the same work.
	SetTestCVar(Budget, static_cast<int32>(W0 + 1));
	TestTrue(TEXT("the budget one over its work: the unbudgeted plan"), SamePlan(RammsCurb::PlanCrossing(In), Unbudgeted));
	if (W0 < 600000)
	{
		SetTestCVar(Budget, 600000);
		TestTrue(TEXT("the budget at its default: the unbudgeted plan"), SamePlan(RammsCurb::PlanCrossing(In), Unbudgeted));
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerFinishInStance,
	"Ramms.Curb.Planner.FinishInStance",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerFinishInStance::RunTest(const FString& Parameters)
{
	// A seated crossing finishing in a drive stance that has the front corners
	// off the ground (FPlannerInput::Finish): once every wheel is across, the
	// seat comes to the stance's pivot and the centre wheels to its fore/aft
	// while the robot rolls on, the fronts go up once the robot stands inside
	// the wheels left down, and Done waits for all of it.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.Tuning.LegSpeed = 60.0f;
	In.Tuning.LegAcceleration = 800.0f;
	RammsCurb::FModelSeat& Seat = In.Model.Seat;
	Seat.bHas = true;
	Seat.ZeroPivot = FVector2D(0.0, 30.0);
	Seat.MechanismMassKg = 5.0;
	Seat.PayloadMassKg = 40.0;
	Seat.PayloadOffset = FVector2D(0.0, 40.0);
	Seat.HeightCm = 40.0;
	Seat.XRange = FVector2D(-20.0, 27.0);
	Seat.ShiftSpeedCmS = 30.0;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square up, seated"));
	if (!TestTrue(FString::Printf(TEXT("planned (%s)"), *S.Summary), S.IsValid()))
	{
		return false;
	}
	const RammsCurb::FExecDryRunResult Plain = RammsCurb::ExecDryRun(In, S);
	TestTrue(FString::Printf(TEXT("with no finish stance: done (ended %s: %s)"), RammsCurb::ExecPhaseName(Plain.EndPhase), *Plain.FaultWhy), Plain.bDone);

	// The stance: the fronts 5 cm up, the centre wheels 3 cm forward of where
	// they start, the seat at the aft end of its reach.
	const int32				  N = In.Legs.Num();
	RammsCurb::FFinishStance& F = In.Finish;
	F.bValid = true;
	F.Lift.Init(0, N);
	F.LiftZ.Init(0.0, N);
	int32 Fronts = 0;
	for (int32 i = 0; i < N; ++i)
	{
		const RammsCurb::FModelLeg& L = In.Model.Legs[i];
		if (L.Axle == ERammsCurbAxle::Front)
		{
			F.Lift[i] = 1;
			F.LiftZ[i] = FMath::Min(L.FourBar.HeightRange().Y - 0.5, In.Legs[i].Measured.Y + 5.0);
			++Fronts;
		}
		else if (L.Kind == ERammsCurbLegKind::FiveBar)
		{
			F.bHasCentreX = true;
			F.CentreX = In.Legs[i].Measured.X + 3.0;
		}
	}
	F.bHasSeatX = true;
	F.SeatX = -20.0;
	const RammsCurb::FExecDryRunResult Finished = RammsCurb::ExecDryRun(In, S);
	TestTrue(FString::Printf(TEXT("finishing in the stance: done (ended %s: %s)"), RammsCurb::ExecPhaseName(Finished.EndPhase), *Finished.FaultWhy),
		Finished.bDone);
	int32 Lifted = 0, Across = INDEX_NONE, FirstLift = INDEX_NONE, GivenUp = 0;
	for (int32 k = 0; k < Finished.Log.Num(); ++k)
	{
		const FString& Line = Finished.Log[k];
		if (Across == INDEX_NONE && Line.Contains(TEXT("every wheel on the far side")))
		{
			Across = k;
		}
		if (Line.Contains(TEXT("lifted into the drive stance")))
		{
			++Lifted;
			FirstLift = FirstLift == INDEX_NONE ? k : FirstLift;
		}
		GivenUp += Line.Contains(TEXT("left down, for the hand-back")) ? 1 : 0;
	}
	TestEqual(TEXT("...each front lifted into the stance"), Lifted, Fronts);
	TestTrue(TEXT("...once every wheel was across"), Across != INDEX_NONE && FirstLift > Across);
	TestEqual(TEXT("...none left to the hand-back"), GivenUp, 0);
	TestTrue(FString::Printf(TEXT("...and no wheel was set down again (%d keep-off ticks, %d into the terrain)"), Finished.KeepOffViolations,
				 Finished.IntoTerrain),
		Finished.KeepOffViolations == 0 && Finished.IntoTerrain == 0);
	AddInfo(FString::Printf(TEXT("done in %.2f s finishing in the stance, %.2f s on every wheel"), Finished.Seconds, Plain.Seconds));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerChoreographyRearDuringLift,
	"Ramms.Curb.Planner.ChoreographyRearDuringLift",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerChoreographyRearDuringLift::RunTest(const FString& Parameters)
{
	// The centre wheels' aft stand due once the rear corners are clear
	// (Ramms.Curb.ChoreographyRearDuringLift 1) or as they leave the ground
	// (0): either way the plan verifies, keeps its centre wheels inside
	// their reach and crosses in the dry run with no wheel inside its window.
	// And the switch does something: on some climb a centre wheel stands
	// somewhere else as the first rear corner begins its lift.
	IConsoleVariable* Var = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.ChoreographyRearDuringLift"));
	if (!TestNotNull(TEXT("the console variable exists"), Var))
	{
		return true;
	}
	const int32 Was = Var->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Var, Was);
	};
	// Each centre wheel's fore/aft as the first rear corner begins its lift,
	// by switch setting and terrain (and whether that plan was made).
	const TCHAR* Ids[2] = { TEXT("Square"), TEXT("Oblique30") };
	FVector2D	 AtRearLift[2][2] = { { FVector2D::ZeroVector, FVector2D::ZeroVector }, { FVector2D::ZeroVector, FVector2D::ZeroVector } };
	bool		 bPlanned[2][2] = { { false, false }, { false, false } };
	for (const int32 On : { 0, 1 })
	{
		SetTestCVar(Var, On);
		for (int32 Terrain = 0; Terrain < 2; ++Terrain)
		{
			const TCHAR*			 Id = Ids[Terrain];
			RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
			In.Tuning.LegSpeed = 60.0f;
			In.Tuning.LegAcceleration = 800.0f;
			const FString				   What = FString::Printf(TEXT("%s up, the aft stand %s"), Id, On ? TEXT("once the rears are clear") : TEXT("before they lift"));
			const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
			if (!TestTrue(FString::Printf(TEXT("%s: planned (%s)"), *What, *S.Summary), S.IsValid()))
			{
				continue;
			}
			if (S.Wheels.Num() == 6 && S.Samples.Num() > 0)
			{
				const double RearLift = FMath::Min(S.Wheels[PlanRL].SLiftStart, S.Wheels[PlanRR].SLiftStart);
				FVector2D	 X(S.Samples[0].X[0], S.Samples[0].X[1]);
				for (const RammsCurb::FScheduleSample& Sm : S.Samples)
				{
					if (Sm.S <= RearLift)
					{
						X = FVector2D(Sm.X[0], Sm.X[1]);
					}
				}
				AtRearLift[On][Terrain] = X;
				bPlanned[On][Terrain] = true;
				AddInfo(FString::Printf(TEXT("%s: the centre wheels at %+.1f / %+.1f cm as the first rear lifts (%.1f cm on)"), *What, X.X, X.Y, RearLift));
			}
			PlanCheckWheels(*this, S, *What);
			PlanCheckSamples(*this, In, S, *What);
			PlanCheckRates(*this, In, S, *What);
			const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, RammsCurb::FExecDryRunOptions());
			TestTrue(FString::Printf(TEXT("%s: the dry run crosses (ended %s: %s)"), *What, RammsCurb::ExecPhaseName(R.EndPhase), *R.FaultWhy), R.bDone);
			TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
		}
	}
	// A switch the planner no longer read would give the same plans both ways
	// and pass everything above.
	int32 Differs = 0;
	for (int32 Terrain = 0; Terrain < 2; ++Terrain)
	{
		if (bPlanned[0][Terrain] && bPlanned[1][Terrain])
		{
			const FVector2D Moved = AtRearLift[1][Terrain] - AtRearLift[0][Terrain];
			Differs += FMath::Max(FMath::Abs(Moved.X), FMath::Abs(Moved.Y)) > 0.5 ? 1 : 0;
		}
	}
	TestTrue(FString::Printf(TEXT("the switch moves a centre wheel's stand as the first rear lifts on some climb (%d)"), Differs), Differs > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerChoreographyDown,
	"Ramms.Curb.Planner.ChoreographyDown",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerChoreographyDown::RunTest(const FString& Parameters)
{
	// Down a curb with Ramms.Curb.ChoreographyDown each centre wheel stands
	// where it began while its own side's front corner is up, and walks aft
	// to lift only from as that front begins to set down; whether or not the
	// walk is kept, the plan verifies and crosses in the dry run with no
	// wheel inside its window. (This robot, with no seat to hold its mass
	// aft, cannot stand on its centre wheels where they began with its
	// fronts up: the walk is planned and not kept.)
	IConsoleVariable* Var = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.ChoreographyDown"));
	if (!TestNotNull(TEXT("Ramms.Curb.ChoreographyDown"), Var))
	{
		return true;
	}
	const int32 Was = Var->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Var, Was);
	};
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("RoadFalls") })
	{
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, false));
		SetTestCVar(Var, 0);
		const RammsCurb::FCurbSchedule Off = RammsCurb::PlanCrossing(In);
		SetTestCVar(Var, 1);
		const FString				   What = FString::Printf(TEXT("%s down"), Id);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
		if (!TestTrue(FString::Printf(TEXT("%s: planned (%s)"), *What, *S.Summary), S.IsValid()) || !Off.IsValid() || S.Wheels.Num() != 6
			|| S.Samples.Num() == 0)
		{
			continue;
		}
		const bool bWalked = S.Lines.ContainsByPredicate([](const FString& L) { return L.Contains(TEXT("centre wheels: choreography down")); });
		AddInfo(FString::Printf(TEXT("%s: floor %.1f cm/s (%.1f without), %s"), *What, S.VFloor, Off.VFloor,
			bWalked ? TEXT("the walk kept") : TEXT("the walk not kept")));
		TestTrue(FString::Printf(TEXT("%s: a floor no lower than without"), *What), S.VFloor >= Off.VFloor - 0.25);
		const int32 Fronts[2] = { PlanFL, PlanFR };
		const int32 Centres[2] = { PlanCL, PlanCR };
		for (int32 Side = 0; Side < 2; ++Side)
		{
			const double X0 = S.Samples[0].X[Side];
			const double SLand = S.Wheels[Fronts[Side]].SLand;
			const double SLift = S.Wheels[Centres[Side]].SLiftStart;
			double		 Least = TNumericLimits<double>::Max(), AtLift = X0;
			for (const RammsCurb::FScheduleSample& Sm : S.Samples)
			{
				if (Sm.S >= S.LevelFromS && Sm.S < SLand)
				{
					Least = FMath::Min(Least, Sm.X[Side]);
				}
				if (Sm.S <= SLift)
				{
					AtLift = Sm.X[Side];
				}
			}
			AddInfo(FString::Printf(TEXT("%s: %s from %+.1f cm, %+.1f at its lift (its front sets down from %.0f cm)"), *What,
				PlanLegName[Centres[Side]], X0, AtLift, SLand));
			if (bWalked && Least < TNumericLimits<double>::Max())
			{
				TestTrue(FString::Printf(TEXT("%s: %s no further aft while its front is up"), *What, PlanLegName[Centres[Side]]), Least >= X0 - 0.05);
			}
		}
		PlanCheckWheels(*this, S, *What);
		PlanCheckSamples(*this, In, S, *What);
		PlanCheckRates(*this, In, S, *What);
		const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, RammsCurb::FExecDryRunOptions());
		TestTrue(FString::Printf(TEXT("%s: the dry run crosses (ended %s: %s)"), *What, RammsCurb::ExecPhaseName(R.EndPhase), *R.FaultWhy), R.bDone);
		TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerChoreographyUp,
	"Ramms.Curb.Planner.ChoreographyUp",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerChoreographyUp::RunTest(const FString& Parameters)
{
	// Up a curb Ramms.Curb.ChoreographyUp tries the descent's walk as well and
	// keeps it only where it plans a faster floor: a climb's floor is never
	// lower with it, and where the walk is kept it is faster and stands each
	// centre wheel where it began while its own front is up. Either way the
	// plan verifies and crosses in the dry run with no wheel inside its window.
	IConsoleVariable* Var = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.ChoreographyUp"));
	if (!TestNotNull(TEXT("Ramms.Curb.ChoreographyUp"), Var))
	{
		return true;
	}
	const int32 Was = Var->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Var, Was);
	};
	int32 Kept = 0;
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30"), TEXT("RoadRises") })
	{
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
		SetTestCVar(Var, 0);
		const RammsCurb::FCurbSchedule Off = RammsCurb::PlanCrossing(In);
		SetTestCVar(Var, 1);
		const FString				   What = FString::Printf(TEXT("%s up"), Id);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
		if (!TestTrue(FString::Printf(TEXT("%s: planned (%s)"), *What, *S.Summary), S.IsValid()) || !Off.IsValid() || S.Wheels.Num() != 6
			|| S.Samples.Num() == 0)
		{
			continue;
		}
		const bool bWalked = S.Lines.ContainsByPredicate([](const FString& L) { return L.Contains(TEXT("centre wheels: choreography up")); });
		AddInfo(FString::Printf(TEXT("%s: floor %.1f cm/s (%.1f without), %s"), *What, S.VFloor, Off.VFloor,
			bWalked ? TEXT("the walk kept") : TEXT("the walk not kept")));
		TestTrue(FString::Printf(TEXT("%s: a floor no lower than without"), *What), S.VFloor >= Off.VFloor - 0.05);
		if (bWalked)
		{
			++Kept;
			TestTrue(FString::Printf(TEXT("%s: kept only faster"), *What), S.VFloor > Off.VFloor + 0.25);
			const int32 Fronts[2] = { PlanFL, PlanFR };
			for (int32 Side = 0; Side < 2; ++Side)
			{
				const double X0 = S.Samples[0].X[Side];
				const double SLand = S.Wheels[Fronts[Side]].SLand;
				bool		 bStays = true;
				for (const RammsCurb::FScheduleSample& Sm : S.Samples)
				{
					bStays = bStays && (Sm.S < S.LevelFromS || Sm.S >= SLand || Sm.X[Side] >= X0 - 0.05);
				}
				TestTrue(FString::Printf(TEXT("%s: centre %d no further aft while its front is up"), *What, Side), bStays);
			}
		}
		PlanCheckWheels(*this, S, *What);
		PlanCheckSamples(*this, In, S, *What);
		PlanCheckRates(*this, In, S, *What);
		const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, RammsCurb::FExecDryRunOptions());
		TestTrue(FString::Printf(TEXT("%s: the dry run crosses (ended %s: %s)"), *What, RammsCurb::ExecPhaseName(R.EndPhase), *R.FaultWhy), R.bDone);
		TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
	}
	// Reported, not required: on this seat-less made-up robot the walk is tried
	// and kept on none of these climbs (the count is 0), so what is asked of a
	// kept walk above is asked of nothing, and nothing here would fail were the
	// planner to stop reading Ramms.Curb.ChoreographyUp. A robot or terrain on
	// which the walk is kept would let the count be required.
	AddInfo(FString::Printf(TEXT("the walk kept on %d of the climbs"), Kept));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerCentreGroundHold,
	"Ramms.Curb.Planner.CentreGroundHold",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerCentreGroundHold::RunTest(const FString& Parameters)
{
	// Up a curb with the hand-off and Ramms.Curb.CentreGroundHoldCm, a seated
	// robot's centre wheel, once it carries on the far level, stands still on
	// the ground until the last rear corner has landed there: it never walks
	// aft faster than the travel, stands at least as far aft as without the
	// hold, and the plan verifies and crosses in the dry run. Off (0), no
	// plan is held.
	IConsoleVariable* HandOff = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.ClimbCentreHandOff"));
	IConsoleVariable* Hold = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.CentreGroundHoldCm"));
	if (!TestNotNull(TEXT("Ramms.Curb.ClimbCentreHandOff"), HandOff) || !TestNotNull(TEXT("Ramms.Curb.CentreGroundHoldCm"), Hold))
	{
		return true;
	}
	const int32 HandOffWas = HandOff->GetInt();
	const float HoldWas = Hold->GetFloat();
	ON_SCOPE_EXIT
	{
		SetTestCVar(HandOff, HandOffWas);
		SetTestCVar(Hold, HoldWas);
	};
	SetTestCVar(HandOff, 1);
	auto IsHeld = [](const RammsCurb::FCurbSchedule& S) {
		return S.Lines.ContainsByPredicate([](const FString& L) { return L.StartsWith(TEXT("centre wheels:")) && L.Contains(TEXT(" held")); });
	};
	// The climbs on which the hold is kept: on none, everything asked of a
	// held plan below would be asked of nothing, and the test would pass with
	// the hold never planned.
	int32 Kept = 0;
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
	{
		RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, true));
		In.Tuning.LegSpeed = 60.0f;
		In.Tuning.LegAcceleration = 800.0f;
		In.Tuning.CenterShiftSpeed = 45.0f;
		RammsCurb::FModelSeat& Seat = In.Model.Seat;
		Seat.bHas = true;
		Seat.ZeroPivot = FVector2D(0.0, 30.0);
		Seat.MechanismMassKg = 5.0;
		Seat.PayloadMassKg = 40.0;
		Seat.PayloadOffset = FVector2D(0.0, 40.0);
		Seat.HeightCm = 40.0;
		Seat.XRange = FVector2D(-20.0, 27.0);
		Seat.ShiftSpeedCmS = 30.0;
		SetTestCVar(Hold, 0.0f);
		const RammsCurb::FCurbSchedule Off = RammsCurb::PlanCrossing(In);
		SetTestCVar(Hold, 30.0f);
		const FString				   What = FString::Printf(TEXT("%s up, seated, the centre wheels held"), Id);
		const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
		if (!TestTrue(FString::Printf(TEXT("%s: planned (%s)"), *What, *S.Summary), S.IsValid()) || !Off.IsValid() || S.Wheels.Num() != 6)
		{
			continue;
		}
		TestFalse(FString::Printf(TEXT("%s: off, no plan held"), Id), IsHeld(Off));
		const bool bHeld = IsHeld(S);
		AddInfo(FString::Printf(TEXT("%s: %s; floor %.1f cm/s (%.1f without)"), *What, bHeld ? TEXT("the hold kept") : TEXT("the hold not kept"), S.VFloor,
			Off.VFloor));
		if (bHeld)
		{
			++Kept;
			const double LastRear = FMath::Max(S.Wheels[PlanRL].SLoaded, S.Wheels[PlanRR].SLoaded);
			const int32	 Centres[2] = { PlanCL, PlanCR };
			for (int32 Side = 0; Side < 2; ++Side)
			{
				const double From = S.Wheels[Centres[Side]].SLoaded + 1.0;
				bool		 bNoFaster = true;
				double		 Least = TNumericLimits<double>::Max(), LeastOff = TNumericLimits<double>::Max();
				for (int32 k = 1; k < S.Samples.Num(); ++k)
				{
					const RammsCurb::FScheduleSample& A = S.Samples[k - 1];
					const RammsCurb::FScheduleSample& B = S.Samples[k];
					if (A.S >= From && B.S <= LastRear)
					{
						bNoFaster = bNoFaster && B.X[Side] - A.X[Side] >= -(B.S - A.S) - 0.05;
						Least = FMath::Min(Least, B.X[Side]);
					}
				}
				for (const RammsCurb::FScheduleSample& Sm : Off.Samples)
				{
					if (Sm.S >= From && Sm.S <= LastRear)
					{
						LeastOff = FMath::Min(LeastOff, Sm.X[Side]);
					}
				}
				TestTrue(FString::Printf(TEXT("%s: centre %d walks aft no faster than the travel while it carries"), *What, Side), bNoFaster);
				TestTrue(FString::Printf(TEXT("%s: centre %d as far aft as without the hold (%.1f, %.1f without)"), *What, Side, Least, LeastOff),
					Least <= LeastOff + 0.05);
			}
		}
		PlanCheckWheels(*this, S, *What);
		PlanCheckSamples(*this, In, S, *What);
		PlanCheckRates(*this, In, S, *What);
		const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, RammsCurb::FExecDryRunOptions());
		TestTrue(FString::Printf(TEXT("%s: the dry run crosses (ended %s: %s)"), *What, RammsCurb::ExecPhaseName(R.EndPhase), *R.FaultWhy), R.bDone);
		TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
	}
	TestTrue(FString::Printf(TEXT("the hold kept on some climb (%d)"), Kept), Kept > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerRearLiftAtCentreTouchdown,
	"Ramms.Curb.Planner.RearLiftAtCentreTouchdown",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerRearLiftAtCentreTouchdown::RunTest(const FString& Parameters)
{
	// With the centre hand-off and Ramms.Curb.RearLiftAtCentreTouchdown, a
	// seated robot's rear corner may lift once its side's centre wheel has
	// touched down: a rear that lifts before that wheel's load marks it
	// (TouchSufficesMask) and lifts no sooner than its touchdown; every plan
	// verifies and crosses in the dry run with no early lift, and some rear
	// lifts before its centre's load where it may. Off, no plan marks a
	// touchdown enough.
	for (const TCHAR* Name : { TEXT("Ramms.Curb.ClimbCentreHandOff"), TEXT("Ramms.Curb.DescentCentreHandOff"), TEXT("Ramms.Curb.RearLiftAtCentreTouchdown") })
	{
		if (!TestNotNull(Name, IConsoleManager::Get().FindConsoleVariable(Name)))
		{
			return true;
		}
	}
	FScopedCVarInt Up(TEXT("Ramms.Curb.ClimbCentreHandOff"), 1);
	FScopedCVarInt Down(TEXT("Ramms.Curb.DescentCentreHandOff"), 1);
	int32		   BeforeLoad = 0;
	for (const bool bUp : { true, false })
	{
		for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
		{
			RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
			In.Tuning.LegSpeed = 60.0f;
			In.Tuning.LegAcceleration = 800.0f;
			In.Tuning.CenterShiftSpeed = 45.0f;
			RammsCurb::FModelSeat& Seat = In.Model.Seat;
			Seat.bHas = true;
			Seat.ZeroPivot = FVector2D(0.0, 30.0);
			Seat.MechanismMassKg = 5.0;
			Seat.PayloadMassKg = 40.0;
			Seat.PayloadOffset = FVector2D(0.0, 40.0);
			Seat.HeightCm = 40.0;
			Seat.XRange = FVector2D(-20.0, 27.0);
			Seat.ShiftSpeedCmS = 30.0;
			const FString			 What = FString::Printf(TEXT("%s %s, seated, rear lifts at the centres' touchdown"), Id, bUp ? TEXT("up") : TEXT("down"));
			RammsCurb::FCurbSchedule Off, S;
			{
				FScopedCVarInt Touch(TEXT("Ramms.Curb.RearLiftAtCentreTouchdown"), 0);
				Off = RammsCurb::PlanCrossing(In);
			}
			{
				FScopedCVarInt Touch(TEXT("Ramms.Curb.RearLiftAtCentreTouchdown"), 1);
				S = PlanAndLog(*this, In, *What);
			}
			bool bOffMarks = false;
			for (const RammsCurb::FWheelPlan& W : Off.Wheels)
			{
				bOffMarks |= W.TouchSufficesMask != 0;
			}
			TestFalse(FString::Printf(TEXT("%s: off, no touchdown marked enough"), *What), bOffMarks);
			if (!TestTrue(FString::Printf(TEXT("%s: planned (%s)"), *What, *S.Summary), S.IsValid()) || S.Wheels.Num() != 6)
			{
				continue;
			}
			int32 Marked = 0;
			for (int32 j = 0; j < S.Wheels.Num(); ++j)
			{
				for (int32 c = 0; c < S.Wheels.Num(); ++c)
				{
					if ((S.Wheels[j].TouchSufficesMask >> c) & 1u)
					{
						++Marked;
						TestTrue(FString::Printf(TEXT("%s: %s lifts no sooner than %s touches down (%.1f, %.1f)"), *What, PlanLegName[j], PlanLegName[c],
									 S.Wheels[j].SLiftStart, S.Wheels[c].SDown),
							S.Wheels[j].SLiftStart >= S.Wheels[c].SDown - S.SampleCm - 1e-6);
						TestTrue(FString::Printf(TEXT("%s: %s marked only for a rear"), *What, PlanLegName[j]), j == PlanRL || j == PlanRR);
						BeforeLoad += S.Wheels[j].SLiftStart < S.Wheels[c].SLoaded - S.SampleCm ? 1 : 0;
					}
				}
			}
			AddInfo(FString::Printf(TEXT("%s: %d rear lift(s) at a touchdown; floor %.1f cm/s (%.1f off)"), *What, Marked, S.VFloor, Off.IsValid() ? Off.VFloor : 0.0));
			PlanCheckWheels(*this, S, *What);
			PlanCheckSamples(*this, In, S, *What);
			PlanCheckRates(*this, In, S, *What);
			const RammsCurb::FDryRunResult D = RammsCurb::DryRun(In, S, RammsCurb::FDryRunOptions());
			TestEqual(FString::Printf(TEXT("%s: the kinematic dry run finds no forbidden set"), *What), D.ForbiddenSets, 0);
			const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, RammsCurb::FExecDryRunOptions());
			TestTrue(FString::Printf(TEXT("%s: the dry run crosses (ended %s: %s)"), *What, RammsCurb::ExecPhaseName(R.EndPhase), *R.FaultWhy), R.bDone);
			TestEqual(FString::Printf(TEXT("%s: no lift before a wheel it waits for"), *What), R.EarlyLifts, 0);
			TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *What), R.KeepOffViolations, 0);
		}
	}
	TestTrue(FString::Printf(TEXT("some rear lifts before its centre wheel's load (%d)"), BeforeLoad), BeforeLoad > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorStickPause,
	"Ramms.Curb.Executor.StickPause",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorStickPause::RunTest(const FString& Parameters)
{
	// The rider lets go of the stick anywhere along a crossing: the robot brakes
	// to rest at Deceleration -- which every planned pose keeps its margin under
	// -- begins no lift and no level-in meanwhile, finishes those under way, and
	// stands; held forward again two seconds later, it goes on and crosses. And
	// held part way the whole time, it crosses slower, keeping the same.
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
	{
		for (const bool bUp : { true, false })
		{
			const FString				   What = FString::Printf(TEXT("%s %s"), Id, bUp ? TEXT("up") : TEXT("down"));
			const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
			const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
			if (!TestTrue(FString::Printf(TEXT("%s planned"), *What), S.IsValid()))
			{
				continue;
			}
			const RammsCurb::FExecDryRunResult Free = RammsCurb::ExecDryRun(In, S);
			if (!TestTrue(FString::Printf(TEXT("%s: crosses with the stick held (%s)"), *What, *Free.FaultWhy), Free.bDone))
			{
				continue;
			}
			const FRammsCurbTuning& T = In.Tuning;
			// Braked from the drive speed at Deceleration, the chassis a drive lag
			// and a tick behind the command.
			const double Braking = T.DriveSpeed * T.DriveSpeed / (2.0 * T.Deceleration) + T.DriveSpeed * 0.3 + 2.0;
			auto		 Check = [&](const RammsCurb::FExecDryRunResult& R, const FString& How) {
				TestTrue(FString::Printf(TEXT("%s: crosses (%.1f s, ended %s%s%s)"), *How, R.Seconds, RammsCurb::ExecPhaseName(R.EndPhase),
							 R.bFaulted ? TEXT(": ") : TEXT(""), *R.FaultWhy),
							R.bDone && !R.bFaulted);
				TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *How), R.KeepOffViolations, 0);
				TestEqual(FString::Printf(TEXT("%s: lifted wheels into the terrain"), *How), R.IntoTerrain, 0);
				TestEqual(FString::Printf(TEXT("%s: ticks with a forbidden set off the ground"), *How), R.Counts.ForbiddenTicks, 0);
				TestEqual(FString::Printf(TEXT("%s: ticks with a loaded wheel in its window"), *How), R.Counts.WindowTicks, 0);
				TestEqual(FString::Printf(TEXT("%s: lifts before the wheels they wait on had landed"), *How), R.EarlyLifts, 0);
				TestTrue(FString::Printf(TEXT("%s: the robot stands (least margin %.2f cm)"), *How, R.MinMarginCm),
							R.MinMarginCm >= T.MinLiveStabilityMarginCm);
				TestTrue(FString::Printf(TEXT("%s: the base within 2 deg of the plan (%.2f)"), *How, R.MaxTiltDeg), R.MaxTiltDeg <= 2.0);
				TestEqual(FString::Printf(TEXT("%s: lifts or level-ins begun with the stick let go"), *How), R.BegunWhilePaused, 0);
			};
			const double SEnd = Free.DoneAtCm;
			int32		 Runs = 0;
			for (double At = 0.0; At < SEnd; At += 15.0)
			{
				RammsCurb::FExecDryRunOptions O;
				O.PauseAtTravelCm = At;
				O.PauseSeconds = 2.0;
				const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, O);
				const FString					   How = FString::Printf(TEXT("%s, let go at %.0f cm"), *What, At);
				Check(R, How);
				// Let go within its braking distance of the end, it is done before it
				// stops (and the drive mode it hands back to brakes it).
				if (At + Braking < SEnd)
				{
					TestTrue(FString::Printf(TEXT("%s: came to rest (%.2f s at rest)"), *How, R.PausedRestSeconds), R.PausedRestSeconds >= 0.5);
				}
				TestTrue(FString::Printf(TEXT("%s: stopped within its braking distance (%.1f cm, %.1f allowed)"), *How, R.PausedTravelCm, Braking),
					R.PausedTravelCm <= Braking);
				if (HasAnyErrors())
				{
					for (const FString& L : R.Log)
					{
						AddInfo(FString::Printf(TEXT("%s log: %s"), *How, *L));
					}
					return true;
				}
				++Runs;
			}
			AddInfo(FString::Printf(TEXT("%s: let go at %d points along %.0f cm, each paused 2 s and crossed"), *What, Runs, SEnd));
			RammsCurb::FExecDryRunOptions Half;
			Half.StickScale = 0.5;
			const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, S, Half);
			Check(R, What + TEXT(", held half way"));
			TestTrue(FString::Printf(TEXT("%s, held half way: slower (%.1f s against %.1f)"), *What, R.Seconds, Free.Seconds), R.Seconds > Free.Seconds + 1.0);
			// Held low, a lift aimed over the rise to come reaches its height long
			// before the chassis rises to its window, and waits up there past its
			// own timing: lifted, which the lift watchdog must not fault.
			RammsCurb::FExecDryRunOptions Low;
			Low.StickScale = 0.15;
			Low.MaxSeconds = 300.0;
			const RammsCurb::FExecDryRunResult RL = RammsCurb::ExecDryRun(In, S, Low);
			Check(RL, What + TEXT(", held low"));
			// ...and let go along the climb, such a lift is aimed over the robot as
			// it stands at once: it has its time to get up there from then.
			if (bUp)
			{
				for (double At = 0.0; At < RL.DoneAtCm; At += 10.0)
				{
					RammsCurb::FExecDryRunOptions O = Low;
					O.PauseAtTravelCm = At;
					O.PauseSeconds = 2.0;
					Check(RammsCurb::ExecDryRun(In, S, O), FString::Printf(TEXT("%s, held low, let go at %.0f cm"), *What, At));
				}
			}
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorFinishInPlace,
	"Ramms.Curb.Executor.FinishInPlace",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorFinishInPlace::RunTest(const FString& Parameters)
{
	// The rider lets go for good once the rear wheels can touch down on the far
	// surface (anywhere from where the executor first may finish in place to
	// the plan's end): the robot brakes to rest within its braking distance of
	// where the stick was let go -- a pause through the confirm, then finishing
	// in place -- sets the wheels still up down where it stands, takes the
	// centre wheels home and the base and the seat to the plan's end there, and
	// is done -- every wheel on the ground on the far side, no lift begun --
	// the stick held forward again meanwhile changing nothing (the executor
	// keeps to the finish). Let go where the plan has plenty of travel left, it
	// ends short of the plan's end. And with the plan's landing of the last
	// wheel further on than the robot will come to rest (a plan whose landing
	// lags the robot's own geometry), that wheel is set down where it is.
	const double Confirm = FRammsCurbStick().FinishInPlaceConfirmSeconds;
	int32		 TotalShort = 0;
	for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
	{
		for (const bool bUp : { true, false })
		{
			const FString				   What = FString::Printf(TEXT("%s %s"), Id, bUp ? TEXT("up") : TEXT("down"));
			const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
			const RammsCurb::FCurbSchedule S = RammsCurb::PlanCrossing(In);
			if (!TestTrue(FString::Printf(TEXT("%s planned"), *What), S.IsValid()))
			{
				continue;
			}
			const RammsCurb::FExecDryRunResult Free = RammsCurb::ExecDryRun(In, S);
			if (!TestTrue(FString::Printf(TEXT("%s: crosses with the stick held (%s)"), *What, *Free.FaultWhy), Free.bDone))
			{
				continue;
			}
			const FRammsCurbTuning& T = In.Tuning;
			// Braked from the drive speed at Deceleration, the chassis a drive lag
			// and a tick behind the command.
			const double Braking = T.DriveSpeed * T.DriveSpeed / (2.0 * T.Deceleration) + T.DriveSpeed * 0.3 + 2.0;
			// Where the executor first could finish in place, held forward: the last
			// wheel (a rear) past its window over the far surface, every other across.
			const double SPoint = Free.CanFinishFromCm;
			if (!TestTrue(FString::Printf(TEXT("%s: may finish in place from somewhere (%.1f cm)"), *What, SPoint), SPoint >= 0.0))
			{
				continue;
			}
			const double SEnd = Free.DoneAtCm;
			int32		 Runs = 0, ShortOfEnd = 0;

			// The travel while a let-go is confirmed (the release, then the confirm,
			// at the drive speed): let go closer than this to the plan's end, the
			// crossing may reach its end, moving, before finishing in place locks in.
			const double ConfirmTravel = T.DriveSpeed * (FRammsCurbStick().ReleaseSeconds + Confirm) + 2.0;

			// One let-go: done in place, within its braking distance of where the
			// stick was let go, every wheel down on the far side, nothing unsafe. Let
			// go within ConfirmTravel of the end, it may instead finish along the plan.
			auto LetGo = [&](const RammsCurb::FCurbSchedule& Plan, double At, const FString& How) {
				RammsCurb::FExecDryRunOptions O;
				O.FinishInPlaceAtTravelCm = At;
				O.FinishInPlaceConfirmSeconds = Confirm;
				const RammsCurb::FExecDryRunResult R = RammsCurb::ExecDryRun(In, Plan, O);
				TestTrue(FString::Printf(TEXT("%s: done (%.1f s, ended %s%s%s)"), *How, R.Seconds, RammsCurb::ExecPhaseName(R.EndPhase),
							 R.bFaulted ? TEXT(": ") : TEXT(""), *R.FaultWhy),
					R.bDone && !R.bFaulted);
				const bool bMayFinishMoving = At + ConfirmTravel >= SEnd;
				if (!bMayFinishMoving || R.InPlaceAtCm >= 0.0)
				{
					TestTrue(FString::Printf(TEXT("%s: finished in place (let go at %.1f cm, from %.1f)"), *How, R.LetGoAtCm, R.InPlaceAtCm),
						R.LetGoAtCm >= 0.0 && R.InPlaceAtCm >= R.LetGoAtCm);
					TestTrue(FString::Printf(TEXT("%s: stopped within its braking distance of where the stick was let go (%.1f cm, %.1f allowed)"), *How,
								 R.FinalTravelCm - R.LetGoAtCm, Braking),
						R.FinalTravelCm - R.LetGoAtCm <= Braking);
					TestTrue(FString::Printf(TEXT("%s: at rest (%.2f cm/s)"), *How, R.FinalSpeedCmS), R.FinalSpeedCmS < RammsCurb::StopSpeedCmS);
				}
				TestEqual(FString::Printf(TEXT("%s: wheels on the ground inside their windows"), *How), R.KeepOffViolations, 0);
				TestEqual(FString::Printf(TEXT("%s: lifted wheels into the terrain"), *How), R.IntoTerrain, 0);
				TestEqual(FString::Printf(TEXT("%s: ticks with a forbidden set off the ground"), *How), R.Counts.ForbiddenTicks, 0);
				TestEqual(FString::Printf(TEXT("%s: ticks with a loaded wheel in its window"), *How), R.Counts.WindowTicks, 0);
				TestEqual(FString::Printf(TEXT("%s: lifts begun with the stick let go"), *How), R.BegunWhilePaused, 0);
				TestTrue(FString::Printf(TEXT("%s: the robot stands (least margin %.2f cm)"), *How, R.MinMarginCm), R.MinMarginCm >= T.MinLiveStabilityMarginCm);
				TestTrue(FString::Printf(TEXT("%s: the base within 2 deg of the plan (%.2f)"), *How, R.MaxTiltDeg), R.MaxTiltDeg <= 2.0);
				// Every wheel set down on the far side: its centre past the edge, its
				// bottom on (or pressed into) the surface under it.
				for (int32 i = 0; i < R.FinalPastEdgeCm.Num() && i < R.FinalBottomCm.Num(); ++i)
				{
					TestTrue(FString::Printf(TEXT("%s: '%s' on the ground on the far side (%.1f cm past the edge, its bottom %+.2f cm)"), *How,
								 *In.Legs[i].Name.ToString(), R.FinalPastEdgeCm[i], R.FinalBottomCm[i]),
						R.FinalPastEdgeCm[i] >= 0.0 && R.FinalBottomCm[i] <= 1.0);
				}
				return R;
			};
			// A run that failed: its log, to read.
			auto Dump = [&](const RammsCurb::FExecDryRunResult& R, const FString& How) {
				for (const FString& L : R.Log)
				{
					AddInfo(FString::Printf(TEXT("%s log: %s"), *How, *L));
				}
			};

			// Let go from where it first may finish in place, every 10 cm to the end.
			for (double At = SPoint; At < SEnd; At += 10.0)
			{
				const FString					   How = FString::Printf(TEXT("%s, let go at %.0f cm"), *What, At);
				const RammsCurb::FExecDryRunResult R = LetGo(S, At, How);
				if (HasAnyErrors())
				{
					Dump(R, How);
					return true;
				}
				ShortOfEnd += R.FinalTravelCm < SEnd - 1.0 ? 1 : 0;
				++Runs;
			}
			TestTrue(FString::Printf(TEXT("%s: let go somewhere from where it may finish in place (%.0f cm) to the end (%.0f)"), *What, SPoint, SEnd), Runs > 0);
			// Let go there with more of the plan left than the braking takes: it ends
			// short of the plan's end, where it stands.
			if (SPoint + Braking < SEnd - 1.0)
			{
				TestTrue(FString::Printf(TEXT("%s: finished short of the plan's end (%.0f cm) let go at %.0f, %.0f braking"), *What, SEnd, SPoint, Braking),
					ShortOfEnd > 0);
			}
			TotalShort += ShortOfEnd;
			AddInfo(FString::Printf(TEXT("%s: let go at %d points from %.0f to %.0f cm, each finished in place; %d short of the plan's end"), *What, Runs,
				SPoint, SEnd, ShortOfEnd));

			// The plan's landing of the last wheel (and its touchdown and load) moved
			// on past where the robot will rest: along the plan it would wait for
			// that travel; finishing in place, the wheel is set down where it is.
			RammsCurb::FCurbSchedule Late = S;
			double					 LastLand = -TNumericLimits<double>::Max();
			for (const RammsCurb::FWheelPlan& P : Late.Wheels)
			{
				LastLand = FMath::Max(LastLand, P.SLand);
			}
			const double Shift = Braking + 10.0;
			for (RammsCurb::FWheelPlan& P : Late.Wheels)
			{
				if (P.SLand >= LastLand - 0.5)
				{
					P.SLand += Shift;
					P.SDown += Shift;
					P.SLoaded += Shift;
				}
			}
			const FString					   How = FString::Printf(TEXT("%s, the last landing %.0f cm on, let go at %.0f cm"), *What, Shift, SPoint);
			const RammsCurb::FExecDryRunResult R = LetGo(Late, SPoint, How);
			TestTrue(FString::Printf(TEXT("%s: at rest short of the plan's landing (%.1f cm, the landing %.1f)"), *How, R.FinalTravelCm, LastLand + Shift),
				R.FinalTravelCm < LastLand + Shift - 1.0);
			TestTrue(FString::Printf(TEXT("%s: set down where it was, short of the plan's landing (%d)"), *How, R.Counts.InPlaceLandings),
				R.Counts.InPlaceLandings > 0);
			if (HasAnyErrors())
			{
				Dump(R, How);
				return true;
			}
		}
	}
	TestTrue(TEXT("finished in place short of the plan's end somewhere"), TotalShort > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerForksPlanTheSame,
	"Ramms.Curb.Planner.ForksPlanTheSame",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerForksPlanTheSame::RunTest(const FString& Parameters)
{
	// Ramms.Curb.PlanForks: the candidate plans made at once, side by side, on
	// forks of the planner, are taken in the order one at a time takes them --
	// the plan is the same, sample for sample, level or tilted, where no work
	// budget decides (these crossings: far inside them). The work counted
	// differs, and is logged.
	IConsoleVariable* Forks = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.PlanForks"));
	if (!TestNotNull(TEXT("Ramms.Curb.PlanForks"), Forks))
	{
		return false;
	}
	const int32 Was = Forks->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Forks, Was);
	};
	struct FCase
	{
		const TCHAR* Id;
		bool		 bUp;
	};
	const FCase Cases[] = { { TEXT("Square"), true }, { TEXT("Square"), false }, { TEXT("Oblique30"), true }, { TEXT("StreetGrade"), true },
		{ TEXT("StreetGrade"), false }, { TEXT("SidewalkTwisted"), true }, { TEXT("RoadFalls"), true } };
	for (const FCase& C : Cases)
	{
		const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(C.Id, C.bUp));
		const FString				   What = FString::Printf(TEXT("%s %s"), C.Id, C.bUp ? TEXT("up") : TEXT("down"));
		SetTestCVar(Forks, 1);
		const RammsCurb::FCurbSchedule One = RammsCurb::PlanCrossing(In);
		SetTestCVar(Forks, 8);
		const RammsCurb::FCurbSchedule Side = RammsCurb::PlanCrossing(In);
		TestEqual(What + TEXT(": the class"), FString(RammsCurb::PlanClassName(Side.Class)), FString(RammsCurb::PlanClassName(One.Class)));
		TestEqual(What + TEXT(": the floor"), Side.VFloor, One.VFloor);
		if (!TestEqual(What + TEXT(": the samples"), Side.Samples.Num(), One.Samples.Num()))
		{
			continue;
		}
		int32 Differ = 0;
		for (int32 k = 0; k < One.Samples.Num(); ++k)
		{
			const RammsCurb::FScheduleSample& A = One.Samples[k];
			const RammsCurb::FScheduleSample& B = Side.Samples[k];
			Differ += A.V != B.V || A.B != B.B || A.PitchDeg != B.PitchDeg || A.RollDeg != B.RollDeg || A.X[0] != B.X[0] || A.X[1] != B.X[1]
					|| A.SeatX != B.SeatX || A.AirborneMask != B.AirborneMask
				? 1
				: 0;
		}
		TestEqual(What + FString::Printf(TEXT(": samples that differ (%s, floor %.1f; work %lld one at a time, %lld side by side)"), RammsCurb::PlanClassName(One.Class), One.VFloor, static_cast<long long>(One.PlanWork), static_cast<long long>(Side.PlanWork)),
			Differ, 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerCentreSearchWalksFromLevelIn,
	"Ramms.Curb.Planner.CentreSearchWalksFromLevelIn",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerCentreSearchWalksFromLevelIn::RunTest(const FString& Parameters)
{
	// Ramms.Curb.CentreSearchWalk: the search over the centre wheels' paths
	// (here alone: no knots, no no-walk plan) walks neither centre wheel before
	// the level-in begins -- the executor holds the drive stance's until then.
	IConsoleVariable* Walk = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.CentreSearchWalk"));
	if (!TestNotNull(TEXT("Ramms.Curb.CentreSearchWalk"), Walk))
	{
		return false;
	}
	const int32 Was = Walk->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(Walk, Was);
	};
	if (!TestTrue(TEXT("Ramms.Curb.CentreSearchWalk set to 1"), SetTestCVar(Walk, 1)))
	{
		return true;
	}
	int32		 Searched = 0;
	const TCHAR* Ids[] = { TEXT("Square"), TEXT("Oblique30"), TEXT("StreetGrade") };
	for (const TCHAR* Id : Ids)
	{
		for (const bool bUp : { true, false })
		{
			RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
			In.bTryKnots = false;
			In.bTryNoWalk = false;
			const FString				   What = FString::Printf(TEXT("%s %s, the search alone"), Id, bUp ? TEXT("up") : TEXT("down"));
			const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
			if (!S.IsValid() || S.Samples.Num() == 0)
			{
				AddInfo(What + TEXT(": no plan to look at"));
				continue;
			}
			// (A plan made by the centre-path search, not by a fallback.)
			if (!S.bCentresSearched)
			{
				AddInfo(What + TEXT(": planned without the centre-path search"));
				continue;
			}
			++Searched;
			double Most = 0.0;
			for (const RammsCurb::FScheduleSample& Sm : S.Samples)
			{
				if (Sm.S < S.LevelInFromS - 1e-6)
				{
					Most = FMath::Max(Most, FMath::Max(FMath::Abs(Sm.X[0] - S.Samples[0].X[0]), FMath::Abs(Sm.X[1] - S.Samples[0].X[1])));
				}
			}
			TestTrue(What + FString::Printf(TEXT(": the centre wheels walk %.2f cm before the level-in begins at %.1f cm"), Most, S.LevelInFromS),
				Most < 1e-6);
		}
	}
	// Something looked at: a broken search planning nothing would pass otherwise.
	TestTrue(FString::Printf(TEXT("the centre-path search planned %d of the 6 crossings"), Searched), Searched > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbExecutorLoadCaps,
	"Ramms.Curb.Executor.LoadCaps",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbExecutorLoadCaps::RunTest(const FString& Parameters)
{
	// The load caps worked out every tick (the kinematic robot takes no notice
	// of them) change no target: the run with them is the run without, tick
	// for tick, but for their own lines. Each wheel's cap follows its state --
	// none in the air, at least the floor carrying or landing -- and the
	// carrying wheels' shares carry the robot's weight. On the landing legs only
	// (Ramms.Curb.LoadCapLegs 0, the default) and on every carrying leg (1).
	IConsoleVariable* const LegsVar = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.LoadCapLegs"));
	if (!TestNotNull(TEXT("Ramms.Curb.LoadCapLegs"), LegsVar))
	{
		return true;
	}
	const int32 LegsWas = LegsVar->GetInt();
	ON_SCOPE_EXIT
	{
		SetTestCVar(LegsVar, static_cast<float>(LegsWas));
	};
	for (const int32 AllLegs : { 0, 1 })
		for (const TCHAR* Id : { TEXT("Square"), TEXT("Oblique30") })
		{
			if (!TestTrue(FString::Printf(TEXT("Ramms.Curb.LoadCapLegs set to %d"), AllLegs), SetTestCVar(LegsVar, static_cast<float>(AllLegs))))
			{
				continue;
			}
			for (const bool bUp : { true, false })
			{
				const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(Id, bUp));
				const FString				   What = FString::Printf(TEXT("%s %s, %s"), Id, bUp ? TEXT("up") : TEXT("down"), AllLegs ? TEXT("every carrying leg") : TEXT("landing legs"));
								 const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, *What);
				if (!TestTrue(FString::Printf(TEXT("%s: planned (%s)"), *What, *S.Summary), S.IsValid()))
				{
					continue;
				}
				RammsCurb::FExecDryRunOptions Off;
				Off.TraceEvery = 1;
				RammsCurb::FExecDryRunOptions On = Off;
				On.bLoadCaps = true;
				const RammsCurb::FExecDryRunResult A = RammsCurb::ExecDryRun(In, S, Off);
				const RammsCurb::FExecDryRunResult B = RammsCurb::ExecDryRun(In, S, On);
				TestTrue(FString::Printf(TEXT("%s: both cross"), *What), A.bDone && B.bDone);
				TestEqual(FString::Printf(TEXT("%s: as long"), *What), B.Seconds, A.Seconds);
				TestTrue(FString::Printf(TEXT("%s: tick for tick the same (%d / %d trace lines)"), *What, A.Trace.Num(), B.Trace.Num()), A.Trace == B.Trace);
				TArray<FString> BLog = B.Log;
				BLog.RemoveAll([](const FString& Line) { return Line.Contains(TEXT("load cap")); });
				TestTrue(FString::Printf(TEXT("%s: the same log, but for the caps' lines"), *What), BLog == A.Log);
				TestEqual(FString::Printf(TEXT("%s: no caps without them"), *What), A.LoadCapTicks, 0);
				TestTrue(FString::Printf(TEXT("%s: caps worked out (%d ticks)"), *What, B.LoadCapTicks), B.LoadCapTicks > 0);
				TestEqual(FString::Printf(TEXT("%s: every cap by its wheel's state"), *What), B.LoadCapRuleBreaks, 0);
				TestTrue(FString::Printf(TEXT("%s: the shares carry the weight (at most %.3f N off)"), *What, B.MaxShareSumErrN), B.MaxShareSumErrN < 1.0);
			}
		}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerShapedCentreWalk,
	"Ramms.Curb.Planner.ShapedCentreWalk",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerShapedCentreWalk::RunTest(const FString& Parameters)
{
	// The executor's centre walks on a made-up robot whose centre legs have hips (each turning a made-up amount per
	// cm of walk, its motor changing its rate no harder than 20 rad/s^2): a climb taken at an angle, where the two
	// centre wheels walk at different times and one turns back. As before, a walk's command changes its rate in one
	// tick; within the hips' acceleration (Ramms.Curb.HipAccelWalk) it changes no harder than its bound, the crossing
	// is made all the same, and with the plan's corners rounded (Ramms.Curb.WalkSmoothSeconds) the command stays
	// nearer the plan's own walk.
	const RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Oblique30"), true));
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Oblique30 up"));
	if (!TestTrue(TEXT("planned"), S.IsValid()))
	{
		return false;
	}
	RammsCurb::FExecDryRunOptions Hips;
	Hips.CentreHipTurnPerCmX = FVector2D(0.2, -0.05);
	Hips.CentreHipMaxAccel = FVector2D(20.0, 20.0);
	const double				 Bound = 0.5 * 20.0 / 0.2; // cm/s^2
	RammsCurb::FExecDryRunResult Plain, Shaped, Rounded, NoHips;
	{
		FScopedCVarFloat Share(TEXT("Ramms.Curb.HipAccelWalk"), 0.0f);
		FScopedCVarFloat Smooth(TEXT("Ramms.Curb.WalkSmoothSeconds"), 0.0f);
		if (!TestTrue(TEXT("the switches are set by code (run in a fresh editor: a console set outranks the test's)"), Share.bSet && Smooth.bSet))
		{
			return false;
		}
		Plain = ExecRunOf(*this, TEXT("as before"), In, S, Hips);
	}
	{
		FScopedCVarFloat Share(TEXT("Ramms.Curb.HipAccelWalk"), 0.5f);
		FScopedCVarFloat Smooth(TEXT("Ramms.Curb.WalkSmoothSeconds"), 0.0f);
		Shaped = ExecRunOf(*this, TEXT("within the hips' acceleration"), In, S, Hips);
	}
	{
		FScopedCVarFloat Share(TEXT("Ramms.Curb.HipAccelWalk"), 0.5f);
		FScopedCVarFloat Smooth(TEXT("Ramms.Curb.WalkSmoothSeconds"), 0.1f);
		Rounded = ExecRunOf(*this, TEXT("within the hips' acceleration, the plan's corners rounded"), In, S, Hips);
		// Legs with no hips told (any other leg): nothing bounds their walk and nothing is rounded -- the old run.
		NoHips = RammsCurb::ExecDryRun(In, S, RammsCurb::FExecDryRunOptions());
	}
	AddInfo(FString::Printf(TEXT("the centre walks' commands changed their rate by %.0f cm/s^2 at most as before, %.0f within the hips' acceleration (bound %.0f), %.0f with the corners rounded; "
								 "stood %.2f / %.2f / %.2f cm off the plan's walk at most; the crossings took %.2f / %.2f / %.2f s"),
		Plain.MaxCentreWalkAccelCmS2, Shaped.MaxCentreWalkAccelCmS2, Bound, Rounded.MaxCentreWalkAccelCmS2, Plain.MaxCentreWalkOffCm, Shaped.MaxCentreWalkOffCm, Rounded.MaxCentreWalkOffCm,
		Plain.Seconds, Shaped.Seconds, Rounded.Seconds));
	TestTrue(FString::Printf(TEXT("as before, a walk's command changes its rate in one tick (%.0f cm/s^2, the hips' bound %.0f)"), Plain.MaxCentreWalkAccelCmS2, Bound),
		Plain.MaxCentreWalkAccelCmS2 > 4.0 * Bound);
	TestTrue(FString::Printf(TEXT("within the hips' acceleration it changes no harder than the bound (%.1f of %.0f cm/s^2)"), Shaped.MaxCentreWalkAccelCmS2, Bound),
		Shaped.MaxCentreWalkAccelCmS2 > 0.0 && Shaped.MaxCentreWalkAccelCmS2 <= Bound * 1.001);
	TestTrue(FString::Printf(TEXT("...with the corners rounded too (%.1f)"), Rounded.MaxCentreWalkAccelCmS2), Rounded.MaxCentreWalkAccelCmS2 > 0.0 && Rounded.MaxCentreWalkAccelCmS2 <= Bound * 1.001);
	// (As before the command runs a servo lag ahead of the plan's walk; bounded it comes up to that lead more slowly, and with the
	// corners rounded it is walked to the plan's mean about the place, not the plan's own: three different walks.)
	TestTrue(FString::Printf(TEXT("the three walks differ: %.3f cm off the plan's walk at most as before, %.3f bounded, %.3f with the corners rounded"), Plain.MaxCentreWalkOffCm,
				 Shaped.MaxCentreWalkOffCm, Rounded.MaxCentreWalkOffCm),
		FMath::Abs(Shaped.MaxCentreWalkOffCm - Plain.MaxCentreWalkOffCm) > 0.02 && FMath::Abs(Rounded.MaxCentreWalkOffCm - Shaped.MaxCentreWalkOffCm) > 0.02);
	TestTrue(FString::Printf(TEXT("slowing in time for where the plan's walk stops, the command never leaves the span the plan walks (%.3f and %.3f cm past it; %.3f as before)"),
				 Shaped.MaxCentreWalkPastCm, Rounded.MaxCentreWalkPastCm, Plain.MaxCentreWalkPastCm),
		Shaped.MaxCentreWalkPastCm <= 1e-6 && Rounded.MaxCentreWalkPastCm <= 1e-6 && Plain.MaxCentreWalkPastCm <= 1e-6);
	TestTrue(FString::Printf(TEXT("the crossing takes no more than 0.25 s longer (%.2f and %.2f s against %.2f)"), Shaped.Seconds, Rounded.Seconds, Plain.Seconds),
		Shaped.Seconds <= Plain.Seconds + 0.25 && Rounded.Seconds <= Plain.Seconds + 0.25);
	TestTrue(FString::Printf(TEXT("legs with no hips told are walked as before (%.0f cm/s^2, %.3f s against %.3f)"), NoHips.MaxCentreWalkAccelCmS2, NoHips.Seconds, Plain.Seconds),
		NoHips.MaxCentreWalkAccelCmS2 == Plain.MaxCentreWalkAccelCmS2 && NoHips.Seconds == Plain.Seconds);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerShapedWalkAtPlannedStop,
	"Ramms.Curb.Planner.TheShapedWalkLeavesAPlannedStopsReposeToTheStop",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerShapedWalkAtPlannedStop::RunTest(const FString& Parameters)
{
	// A plan with a planned stop (centre wheels that walk only 2 cm/s): the plan's centre fore/aft STEPS at the stop,
	// by the re-pose it makes there at rest. A walk read ahead across that step -- by the mean about the place
	// (Ramms.Curb.WalkSmoothSeconds), or looking for where the walk ends -- begins the re-pose while the robot still
	// rolls. Catches that: as each stop's rest begins, the centre wheels' commands stand where the plan stops, the
	// re-pose still to make; with the walk as before 2026-11-26 (the switches off) as with it shaped and rounded.
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), false));
	In.Tuning.CenterShiftSpeed = 2.0f;
	In.Tuning.MaxPlannedTiltDeg = 0.0f;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("Square down, slow centre wheels"));
	if (!TestTrue(TEXT("a plan with a planned stop"), S.IsValid() && S.PlannedStops >= 1))
	{
		return true;
	}
	// How far the plan re-poses a centre wheel at a stop (the step in its fore/aft there).
	double Step = 0.0;
	for (int32 k = 0; k + 1 < S.Samples.Num(); ++k)
	{
		if (S.Samples[k].bStop)
		{
			Step = FMath::Max3(Step, FMath::Abs(S.Samples[k + 1].X[0] - S.Samples[k].X[0]), FMath::Abs(S.Samples[k + 1].X[1] - S.Samples[k].X[1]));
		}
	}
	if (!TestTrue(FString::Printf(TEXT("the plan re-poses a centre wheel at a stop by a step worth the name (%.2f cm)"), Step), Step >= 2.0))
	{
		return true;
	}
	RammsCurb::FExecDryRunOptions Hips;
	Hips.CentreHipTurnPerCmX = FVector2D(0.2, -0.05);
	Hips.CentreHipMaxAccel = FVector2D(20.0, 20.0);
	RammsCurb::FExecDryRunResult Plain, Rounded;
	{
		FScopedCVarFloat Share(TEXT("Ramms.Curb.HipAccelWalk"), 0.0f);
		FScopedCVarFloat Smooth(TEXT("Ramms.Curb.WalkSmoothSeconds"), 0.0f);
		if (!TestTrue(TEXT("the switches are set by code (run in a fresh editor: a console set outranks the test's)"), Share.bSet && Smooth.bSet))
		{
			return false;
		}
		Plain = ExecRunOf(*this, TEXT("a planned stop, the walk as before"), In, S, Hips, /*bExpectFluid=*/false);
	}
	{
		FScopedCVarFloat Share(TEXT("Ramms.Curb.HipAccelWalk"), 1.0f);
		FScopedCVarFloat Smooth(TEXT("Ramms.Curb.WalkSmoothSeconds"), 0.1f);
		Rounded = ExecRunOf(*this, TEXT("a planned stop, the walk shaped and rounded"), In, S, Hips, /*bExpectFluid=*/false);
	}
	AddInfo(FString::Printf(TEXT("the plan re-poses %.2f cm at a stop; as the rest began the centre commands stood %.3f cm from the pose the plan stops in as before, %.3f shaped and rounded; %d and %d stops made"),
		Step, Plain.Counts.ReposeBeforeStopCm, Rounded.Counts.ReposeBeforeStopCm, Plain.Counts.PlannedStops, Rounded.Counts.PlannedStops));
	TestTrue(FString::Printf(TEXT("both runs make the plan's stops (%d and %d of %d) and finish"), Plain.Counts.PlannedStops, Rounded.Counts.PlannedStops, S.PlannedStops),
		Plain.bDone && Rounded.bDone && Plain.Counts.PlannedStops >= S.PlannedStops && Rounded.Counts.PlannedStops >= S.PlannedStops);
	TestTrue(FString::Printf(TEXT("shaped and rounded: none of the re-pose is walked before the robot rests (%.3f cm of %.2f)"), Rounded.Counts.ReposeBeforeStopCm, Step),
		Rounded.Counts.ReposeBeforeStopCm <= 0.25);
	TestTrue(FString::Printf(TEXT("...no more of it than as before (%.3f cm then)"), Plain.Counts.ReposeBeforeStopCm), Rounded.Counts.ReposeBeforeStopCm <= Plain.Counts.ReposeBeforeStopCm + 0.1);
	return true;
}

// Catches: a seat height no crossing plans at kept all the same (no fallback planned, or the refusal at the rider's
// height put out); a fallback planned and put out where the rider's height plans; a refusal at both heights that loses
// the crossing height's own reason or plans anything; the fallback's plan not said to be one, or not why; the height and
// reach a plan holds the seat at not said; the sequential fallback (Ramms.Curb.PlanForks 1) other than the forked one;
// and a plan made under MinStabilityMargin or past MaxPlannedTiltDeg (what lets a made plan stand at its height).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbPlannerSeatFallsBack,
	"Ramms.Curb.Planner.SeatFallsBackToTheCrossingHeight",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbPlannerSeatFallsBack::RunTest(const FString& Parameters)
{
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.Tuning.LegSpeed = 60.0f;
	In.Tuning.LegAcceleration = 800.0f;
	In.Tuning.CenterShiftSpeed = 45.0f;
	RammsCurb::FModelSeat& Seat = In.Model.Seat;
	Seat.bHas = true;
	Seat.ZeroPivot = FVector2D(0.0, 30.0);
	Seat.MechanismMassKg = 5.0;
	Seat.PayloadMassKg = 40.0;
	Seat.PayloadOffset = FVector2D(0.0, 40.0);
	Seat.HeightCm = 40.0;
	Seat.XRange = FVector2D(-20.0, 27.0);
	Seat.ShiftSpeedCmS = 30.0;
	const FVector2D Reach40 = Seat.XRange;
	const auto		WithFallback = [&](double RiderHeight, double FallbackHeight) {
		 RammsCurb::FPlannerInput Out = In;
		 Out.Model.Seat.HeightCm = RiderHeight;
		 Out.SeatFallback.bSet = true;
		 Out.SeatFallback.HeightCm = FallbackHeight;
		 Out.SeatFallback.XRange = Reach40;
		 return Out;
	};
	// A plan made keeps MinStabilityMargin and MaxPlannedTiltDeg: the planner refuses any that does not, so a made plan
	// at the rider's height is one the crossing may be held to, and only a refusal falls back.
	const auto Keeps = [&](const RammsCurb::FCurbSchedule& Plan, const TCHAR* What) {
		TestTrue(*FString::Printf(TEXT("%s: made within MinStabilityMargin (%.2f cm, %.2f at least) and MaxPlannedTiltDeg (%.2f deg, %.2f at most)"), What, Plan.MinMargin,
					 In.Tuning.MinStabilityMargin, Plan.PlannedMaxTiltDeg, In.Tuning.MaxPlannedTiltDeg),
			Plan.MinMargin >= In.Tuning.MinStabilityMargin - 1e-6 && Plan.PlannedMaxTiltDeg <= In.Tuning.MaxPlannedTiltDeg + 1e-6);
	};
	// The crossing at its own height, as before: the reference.
	const RammsCurb::FCurbSchedule At40 = PlanAndLog(*this, In, TEXT("seated at 40 cm"));
	if (!TestTrue(FString::Printf(TEXT("planned at 40 cm (%s)"), *At40.Summary), At40.IsValid()))
	{
		return true;
	}
	TestTrue(TEXT("no fallback asked: held at its own height, said so"), !At40.bSeatFallback && At40.SeatHeightCm == 40.0 && At40.SeatXRange == Reach40);
	Keeps(At40, TEXT("at 40 cm"));

	// At the rider's 45 cm, 40 to fall back to: it plans, and is held there.
	const RammsCurb::FPlannerInput Rider45 = WithFallback(45.0, 40.0);
	const RammsCurb::FCurbSchedule At45 = PlanAndLog(*this, Rider45, TEXT("seated at the rider's 45 cm"));
	TestTrue(FString::Printf(TEXT("the rider's 45 cm plans: held there (%s)"), *At45.Summary), At45.IsValid() && !At45.bSeatFallback && At45.SeatHeightCm == 45.0);
	if (At45.IsValid())
	{
		Keeps(At45, TEXT("at the rider's 45 cm"));
	}

	// The rider's seat ten metres up: no crossing plans there; the crossing's 40 cm is planned and put out, and why.
	const RammsCurb::FPlannerInput High = WithFallback(1000.0, 40.0);
	RammsCurb::FPlannerInput	   Alone = High;
	Alone.SeatFallback = RammsCurb::FPlannerInput::FSeatFallback();
	const RammsCurb::FCurbSchedule Refused = PlanAndLog(*this, Alone, TEXT("seated at 1000 cm, nothing to fall back to"));
	TestFalse(TEXT("(at 1000 cm alone: refused)"), Refused.IsValid());
	const auto Fell = [&](const RammsCurb::FCurbSchedule& Plan, const TCHAR* What) {
		TestTrue(*FString::Printf(TEXT("%s: fell back to the crossing's 40 cm (%s; %s)"), What, *Plan.Summary, *Plan.SeatFallbackWhy),
			Plan.IsValid() && Plan.bSeatFallback && Plan.SeatHeightCm == 40.0 && Plan.SeatXRange == Reach40 && Plan.SeatFallbackWhy.Contains(TEXT("no crossing plans with the seat at 1000.0 cm")));
		TestTrue(*FString::Printf(TEXT("%s: ... the crossing's own plan at 40 cm"), What), Plan.Class == At40.Class && Plan.Samples.Num() == At40.Samples.Num() && FMath::IsNearlyEqual(Plan.VFloor, At40.VFloor, 1e-9) && FMath::IsNearlyEqual(Plan.MinMargin, At40.MinMargin, 1e-9));
	};
	Fell(PlanAndLog(*this, High, TEXT("seated at the rider's 1000 cm, 40 to fall back to")), TEXT("forked"));
	{
		// The fallback planned after the first rather than beside it: the same.
		FScopedCVarInt OneFork(TEXT("Ramms.Curb.PlanForks"), 1);
		Fell(PlanAndLog(*this, High, TEXT("seated at the rider's 1000 cm, 40 to fall back to, one fork")), TEXT("one fork"));
	}

	// Neither height plans: refused, with the fallback height's own reason and the rider's said with it.
	RammsCurb::FPlannerInput Low1200 = High;
	Low1200.Model.Seat.HeightCm = 1200.0;
	Low1200.SeatFallback = RammsCurb::FPlannerInput::FSeatFallback();
	const RammsCurb::FCurbSchedule At1200 = PlanAndLog(*this, Low1200, TEXT("seated at 1200 cm, nothing to fall back to"));
	const RammsCurb::FCurbSchedule Neither = PlanAndLog(*this, WithFallback(1000.0, 1200.0), TEXT("seated at 1000 cm, 1200 to fall back to"));
	TestFalse(*FString::Printf(TEXT("neither height plans: refused (%s)"), *Neither.Summary), Neither.IsValid());
	TestTrue(TEXT("... not said to fall back"), !Neither.bSeatFallback);
	TestTrue(*FString::Printf(TEXT("... the fallback height's own reason, the rider's said with it (%s)"), *Neither.Summary),
		!At1200.IsValid() && Neither.Summary.StartsWith(At1200.Summary) && Neither.Summary.Contains(TEXT("and no crossing plans with the seat at 1000.0 cm")));
	TestTrue(TEXT("... held at the fallback's height"), Neither.SeatHeightCm == 1200.0);
	return true;
}

// Catches: a crossing whose seat is still on its way to the height the plan holds it at (taken over at the rider's,
// walked to the crossing's) levelling in -- and so lifting -- before it is there, or shifting the seat fore and aft
// meanwhile; and one with the seat there waiting all the same.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbDryRunSeatToHeight,
	"Ramms.Curb.DryRun.LevelInWaitsForTheSeatHeight",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbDryRunSeatToHeight::RunTest(const FString& Parameters)
{
	RammsCurb::FPlannerInput In = PlanOn(PlanScenario(TEXT("Square"), true));
	In.Tuning.LegSpeed = 60.0f;
	In.Tuning.LegAcceleration = 800.0f;
	In.Tuning.CenterShiftSpeed = 45.0f;
	RammsCurb::FModelSeat& Seat = In.Model.Seat;
	Seat.bHas = true;
	Seat.ZeroPivot = FVector2D(0.0, 30.0);
	Seat.MechanismMassKg = 5.0;
	Seat.PayloadMassKg = 40.0;
	Seat.PayloadOffset = FVector2D(0.0, 40.0);
	Seat.HeightCm = 40.0;
	Seat.XRange = FVector2D(-20.0, 27.0);
	Seat.ShiftSpeedCmS = 30.0;
	const RammsCurb::FCurbSchedule S = PlanAndLog(*this, In, TEXT("seated at 40 cm"));
	if (!TestTrue(FString::Printf(TEXT("planned (%s)"), *S.Summary), S.IsValid()))
	{
		return true;
	}
	// The seat 6 cm off where the plan begins it (toward the middle of its reach), so that it has somewhere to shift to.
	RammsCurb::FExecDryRunOptions Options;
	Options.SeatStartOffCm = S.Samples[0].SeatX - 6.0 >= Seat.XRange.X + 1.0 ? -6.0 : 6.0;
	const RammsCurb::FExecDryRunResult There = RammsCurb::ExecDryRun(In, S, Options);
	AddInfo(FString::Printf(TEXT("the seat at the plan's height: the level-in began at %.3f s; done %d in %.2f s"), There.LevelInBegunSeconds, There.bDone, There.Seconds));
	if (!TestTrue(TEXT("(the seat at the plan's height: the crossing is done, levelled in)"), There.bDone && There.LevelInBegunSeconds >= 0.0))
	{
		return true;
	}
	// The seat on its way to the plan's height for a second past then.
	Options.SeatToHeightSeconds = There.LevelInBegunSeconds + 1.0;
	const RammsCurb::FExecDryRunResult Walking = RammsCurb::ExecDryRun(In, S, Options);
	AddInfo(FString::Printf(TEXT("the seat on its way for %.3f s: the level-in began at %.3f s, the seat shifted %.3f cm meanwhile; done %d in %.2f s"), Options.SeatToHeightSeconds,
		Walking.LevelInBegunSeconds, Walking.SeatShiftedToHeightCm, Walking.bDone, Walking.Seconds));
	TestTrue(TEXT("the level-in waits for the seat's height"), Walking.LevelInBegunSeconds >= Options.SeatToHeightSeconds - 1e-9);
	TestTrue(TEXT("... the seat not shifted fore and aft meanwhile"), Walking.SeatShiftedToHeightCm <= 1e-9);
	TestTrue(TEXT("... and the crossing done all the same"), Walking.bDone && !Walking.bFaulted);
	TestTrue(TEXT("the seat at the plan's height: no wait"), There.LevelInBegunSeconds < Options.SeatToHeightSeconds - 0.5);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
