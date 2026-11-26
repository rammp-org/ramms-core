// Copyright Epic Games, Inc. All Rights Reserved.

// A leg's fore/aft command and the two motors that make it. A made-up leg:
// its wheel's fore/aft and height each a blend of two hip angles (as a 5-bar's
// are, about one pose), each hip a position motor that follows its own
// command a command interval behind, within a speed and an acceleration
// (RammsMotion::FFollower, stepped at a physics rate). The walk is commanded
// once a tick as the curb executor commands a centre wheel's: a target that
// stands, walks aft, turns back in one tick and stops in one tick.
//
// What it shows: a walk that changes its rate in one tick asks each hip for
// more acceleration than its motor has; each falls behind its command by its
// own time, and for that long the wheel is off the line the two commands
// describe together -- off its commanded height, though the height was never
// asked to move. A walk whose rate changes no harder than the hips can follow
// (RammsCurb::ShapedStep at RammsCurb::HipWalkAccelCmS2) keeps the wheel at
// its height.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "Curb/RammsCurbExecutor.h"
#include "RammsMotionProfile.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsCurbWalkShapeTests
{
	/** The made-up leg: how far each hip (A, B) turns per cm of the wheel's fore/aft and per cm of its height (rad/cm). */
	const FVector2D PerCmX(0.1, -0.04);
	const FVector2D PerCmZ(0.02, 0.09);
	/** Its hips' motors (rad/s, rad/s^2). */
	constexpr double HipMaxRate = 5.0;
	constexpr double HipMaxAccel = 50.0;

	FVector2D HipsFor(double X, double Z)
	{
		return FVector2D(PerCmX.X * X + PerCmZ.X * Z, PerCmX.Y * X + PerCmZ.Y * Z);
	}

	/** Where the wheel is (cm: fore/aft, height) with the hips at A and B. */
	FVector2D WheelAt(double A, double B)
	{
		const double Det = PerCmX.X * PerCmZ.Y - PerCmZ.X * PerCmX.Y;
		return FVector2D((PerCmZ.Y * A - PerCmZ.X * B) / Det, (PerCmX.X * B - PerCmX.Y * A) / Det);
	}

	RammsCurb::FExecLeg Leg()
	{
		RammsCurb::FExecLeg L;
		L.HipTurnPerCmX = PerCmX;
		L.HipTurnPerCmZ = PerCmZ;
		L.HipMaxRate = FVector2D(HipMaxRate, HipMaxRate);
		L.HipMaxAccel = FVector2D(HipMaxAccel, HipMaxAccel);
		return L;
	}

	/** Where the plan has the wheel's fore/aft at time T (cm): it stands, walks aft at 30 cm/s, turns back at once at
	 *  45 cm/s, and stops at once where it began. */
	double PlanAt(double T)
	{
		if (T < 0.5)
		{
			return 0.0;
		}
		if (T < 1.0)
		{
			return -30.0 * (T - 0.5);
		}
		return FMath::Min(0.0, -15.0 + 45.0 * (T - 1.0));
	}

	struct FRun
	{
		/** The most the wheel stood off its commanded height (cm), and off its commanded fore/aft a command interval before. */
		double MostHeightOff = 0.0;
		/** The hardest either hip's command changed its rate from one tick to the next (rad/s^2). */
		double MostHipAsk = 0.0;
		/** The most the command stood off the plan, and past its two ends (cm); the most the plan as it was read
		 *  (its mean about the place) stood off the plan's own. */
		double MostBehind = 0.0;
		double MostPast = 0.0;
		double MostOffPlan = 0.0;
		/** The hardest the command's rate changed (cm/s^2), and its largest step (cm). */
		double MostAccel = 0.0;
		double MostStep = 0.0;
		/** Where the command and the wheel ended (cm). */
		double EndCommand = 0.0;
		double EndWheel = 0.0;
		/** When the wheel was last further than 0.5 cm from where the plan ends (s). */
		double SettledAt = 0.0;
	};

	/** Where the plan's walk next stops or turns back, seen from time T with the command at Cmd: the end of the way
	 *  the plan goes on from its target now, as the executor reads it off its plan's samples. */
	double StopAfter(double T, double Cmd)
	{
		double		 Stop = PlanAt(T);
		const double Way = Stop >= Cmd ? 1.0 : -1.0;
		for (int32 k = 1; k <= 400; ++k)
		{
			const double X = PlanAt(T + 0.01 * k);
			if ((X - Stop) * Way <= 1e-3)
			{
				break;
			}
			Stop = X;
		}
		return Stop;
	}

	/** The walk at Tick seconds a tick, the walk's command within Share of the hips' acceleration (0: as the plan has it, one step a tick within MaxStep);
	 *  bSeeStop: told where the plan's walk next stops or turns back; SmoothSeconds: the plan read as its mean over that long either side. */
	FRun Walk(double Tick, double Share, bool bSeeStop = true, double SmoothSeconds = 0.0, double HeightCm = 6.0, double MaxRateCmS = 50.0)
	{
		FRun					  Run;
		const RammsCurb::FExecLeg L = Leg();
		const double			  Accel = RammsCurb::HipWalkAccelCmS2(L, Share);
		RammsMotion::FFollower	  Hip[2];
		const FVector2D			  Rest = HipsFor(0.0, HeightCm);
		Hip[0].Reset(Rest.X);
		Hip[1].Reset(Rest.Y);
		double			 Cmd = 0.0, Rate = 0.0, TargetWas = 0.0;
		FVector2D		 LastAsk = Rest, LastAskRate = FVector2D::ZeroVector;
		constexpr double Physics = 0.001;
		const int32		 Steps = FMath::RoundToInt32(Tick / Physics);
		for (int32 k = 0; k * Tick < 2.6; ++k)
		{
			// (Each tick's time from its count: the commands come exactly a tick apart.)
			double Now = k * Tick;
			// (The plan against time here: the robot travels at a steady speed.)
			const double Target = RammsCurb::MeanAbout([](double At) { return PlanAt(At); }, Now, SmoothSeconds, 0.005);
			Run.MostOffPlan = FMath::Max(Run.MostOffPlan, FMath::Abs(Target - PlanAt(Now)));
			const double Was = Cmd;
			const double RateWas = Rate;
			const double Stop = StopAfter(Now, Cmd);
			RammsCurb::ShapedStep(Cmd, Rate, TargetWas, Target, MaxRateCmS * Tick, Accel, Tick, bSeeStop ? &Stop : nullptr);
			TargetWas = Target;
			Run.MostStep = FMath::Max(Run.MostStep, FMath::Abs(Cmd - Was));
			Run.MostAccel = FMath::Max(Run.MostAccel, FMath::Abs(Rate - RateWas) / Tick);
			Run.MostBehind = FMath::Max(Run.MostBehind, FMath::Abs(Cmd - PlanAt(Now)));
			Run.MostPast = FMath::Max(Run.MostPast, FMath::Max(Cmd - 0.0, -15.0 - Cmd));
			const FVector2D Ask = HipsFor(Cmd, HeightCm);
			const FVector2D AskRate = (Ask - LastAsk) / Tick;
			if (k > 0)
			{
				Run.MostHipAsk = FMath::Max(Run.MostHipAsk, FMath::Max(FMath::Abs(AskRate.X - LastAskRate.X), FMath::Abs(AskRate.Y - LastAskRate.Y)) / Tick);
			}
			LastAsk = Ask;
			LastAskRate = AskRate;
			Hip[0].Command(Ask.X, Now);
			Hip[1].Command(Ask.Y, Now);
			for (int32 s = 0; s < Steps; ++s)
			{
				const double A = Hip[0].Step(Now, Tick / Steps, HipMaxRate, HipMaxAccel);
				const double B = Hip[1].Step(Now, Tick / Steps, HipMaxRate, HipMaxAccel);
				Now = k * Tick + (s + 1) * Tick / Steps;
				const FVector2D Wheel = WheelAt(A, B);
				Run.MostHeightOff = FMath::Max(Run.MostHeightOff, FMath::Abs(Wheel.Y - HeightCm));
				Run.EndWheel = Wheel.X;
				if (FMath::Abs(Wheel.X) > 0.5 && Now > 1.0)
				{
					Run.SettledAt = Now;
				}
			}
		}
		Run.EndCommand = Cmd;
		return Run;
	}
} // namespace RammsCurbWalkShapeTests

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbWalkShapeStep, "Ramms.Curb.WalkShape.Step", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbWalkShapeStep::RunTest(const FString& Parameters)
{
	using namespace RammsCurbWalkShapeTests;
	// How hard the walk may change its rate: the hip a cm of walk turns most bounds it.
	const RammsCurb::FExecLeg L = Leg();
	TestTrue(TEXT("the hip that turns most per cm bounds the walk: 50 rad/s^2 over 0.1 rad/cm"), FMath::IsNearlyEqual(RammsCurb::HipWalkAccelCmS2(L, 1.0), 500.0, 1e-9));
	TestTrue(TEXT("at half the motors' acceleration, half"), FMath::IsNearlyEqual(RammsCurb::HipWalkAccelCmS2(L, 0.5), 250.0, 1e-9));
	TestTrue(TEXT("no share, no bound"), RammsCurb::HipWalkAccelCmS2(L, 0.0) == 0.0 && RammsCurb::HipWalkAccelCmS2(L, -1.0) == 0.0);
	{
		RammsCurb::FExecLeg One = L;
		One.HipMaxAccel = FVector2D(0.0, 50.0);
		TestTrue(TEXT("one hip unbounded: the other's alone (50 over 0.04)"), FMath::IsNearlyEqual(RammsCurb::HipWalkAccelCmS2(One, 1.0), 50.0 / 0.04, 1e-6));
		One.HipMaxAccel = FVector2D::ZeroVector;
		TestTrue(TEXT("neither bounded (or any other leg): no bound"), RammsCurb::HipWalkAccelCmS2(One, 1.0) == 0.0 && RammsCurb::HipWalkAccelCmS2(RammsCurb::FExecLeg(), 1.0) == 0.0);
	}

	// With no bound the step is the old one: toward the target within the tick's most.
	{
		double Cmd = 2.0, Rate = 7.0;
		RammsCurb::ShapedStep(Cmd, Rate, 0.0, 10.0, 1.5, 0.0, 0.05);
		TestTrue(TEXT("no bound: the tick's most toward the target, whatever its rate was"), Cmd == 3.5 && FMath::IsNearlyEqual(Rate, 30.0, 1e-9));
		RammsCurb::ShapedStep(Cmd, Rate, 10.0, 4.0, 1.5, 0.0, 0.05);
		TestTrue(TEXT("...onto it when it is nearer than that"), Cmd == 4.0 && FMath::IsNearlyEqual(Rate, 10.0, 1e-9));
		RammsCurb::ShapedStep(Cmd, Rate, 4.0, 9.0, 0.0, 0.0, 0.05);
		TestTrue(TEXT("...and held, it stays, at once"), Cmd == 4.0 && Rate == 0.0);
		RammsCurb::ShapedStep(Cmd, Rate, 4.0, 9.0, 1.5, 0.0, 0.0);
		TestTrue(TEXT("a tick of no time moves nothing"), Cmd == 4.0 && Rate == 0.0);
	}
	// Bounded: from rest toward a target that moves away at 20 cm/s, the rate changes by no more than the bound a
	// tick; it closes on the target and then moves with it.
	{
		const double Dt = 0.0625, Accel = 160.0;
		double		 Cmd = 0.0, Rate = 0.0, Target = 0.0, Most = 0.0;
		for (int32 k = 0; k < 40; ++k)
		{
			const double Was = Target;
			Target += 20.0 * Dt;
			const double RateWas = Rate;
			RammsCurb::ShapedStep(Cmd, Rate, Was, Target, 50.0 * Dt, Accel, Dt);
			Most = FMath::Max(Most, FMath::Abs(Rate - RateWas) / Dt);
		}
		TestTrue(FString::Printf(TEXT("its rate changes no harder than the bound (%.1f of 160 cm/s^2)"), Most), Most <= Accel + 1e-6);
		TestTrue(FString::Printf(TEXT("it comes to move with the target, on it (%.4f cm off, at %.2f cm/s)"), Cmd - Target, Rate),
			FMath::IsNearlyEqual(Cmd, Target, 1e-6) && FMath::IsNearlyEqual(Rate, 20.0, 1e-6));
		// The target stops dead: passed by no more than the stopping distance, and come back to.
		double Past = 0.0;
		for (int32 k = 0; k < 40; ++k)
		{
			RammsCurb::ShapedStep(Cmd, Rate, Target, Target, 50.0 * Dt, Accel, Dt);
			Past = FMath::Max(Past, Cmd - Target);
		}
		TestTrue(FString::Printf(TEXT("a target that stops is passed by its stopping distance (%.2f cm; 20^2 / (2 x 160) = 1.25) and come back to (%.4f off)"), Past, Cmd - Target),
			Past > 0.3 && Past <= 1.25 + 1e-6 && FMath::IsNearlyEqual(Cmd, Target, 1e-6) && Rate == 0.0);
		// Held while it moves: brought to rest at the bound, not stopped in a tick.
		Cmd = 0.0;
		Rate = 30.0;
		RammsCurb::ShapedStep(Cmd, Rate, 5.0, 6.0, 0.0, Accel, Dt);
		TestTrue(FString::Printf(TEXT("held at 30 cm/s it slows by the bound (to %.1f cm/s), moving on meanwhile (%.3f cm)"), Rate, Cmd),
			FMath::IsNearlyEqual(Rate, 20.0, 1e-9) && FMath::IsNearlyEqual(Cmd, 25.0 * Dt, 1e-9));
		for (int32 k = 0; k < 4; ++k)
		{
			RammsCurb::ShapedStep(Cmd, Rate, 5.0, 6.0, 0.0, Accel, Dt);
		}
		TestTrue(TEXT("...and stays once at rest"), Rate == 0.0 && FMath::IsNearlyEqual(Cmd, (25.0 + 15.0 + 5.0) * Dt, 1e-9));
		// Told where the target's way ends, it slows in time and arrives at rest: not past it.
		{
			double		 C = 0.0, V = 0.0, To = 0.0, Furthest = 0.0, Hardest = 0.0;
			const double End = 12.0;
			for (int32 k = 0; k < 60; ++k)
			{
				const double Was = To;
				To = FMath::Min(End, To + 30.0 * Dt);
				const double VWas = V;
				RammsCurb::ShapedStep(C, V, Was, To, 50.0 * Dt, Accel, Dt, &End);
				Furthest = FMath::Max(Furthest, C);
				Hardest = FMath::Max(Hardest, FMath::Abs(V - VWas) / Dt);
			}
			TestTrue(FString::Printf(TEXT("told where its target's way ends it arrives there at rest, not past it (furthest %.4f of 12 cm, %.0f cm/s^2 at most)"), Furthest, Hardest),
				Furthest <= End && C == End && V == 0.0 && Hardest <= 1.5 * Accel);
		}
		// No faster than the tick's most, when the target runs away faster.
		Cmd = Rate = 0.0;
		Target = 0.0;
		double Fastest = 0.0;
		for (int32 k = 0; k < 40; ++k)
		{
			const double Was = Target;
			Target += 80.0 * Dt;
			const double Before = Cmd;
			RammsCurb::ShapedStep(Cmd, Rate, Was, Target, 50.0 * Dt, Accel, Dt);
			Fastest = FMath::Max(Fastest, (Cmd - Before) / Dt);
		}
		TestTrue(FString::Printf(TEXT("a target faster than the walk's most is chased at the most (%.2f of 50 cm/s)"), Fastest), Fastest <= 50.0 + 1e-6 && Fastest > 49.0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbWalkShapeHips, "Ramms.Curb.WalkShape.Hips", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbWalkShapeHips::RunTest(const FString& Parameters)
{
	using namespace RammsCurbWalkShapeTests;
	for (const double Tick : { 0.0625, 1.0 / 30.0 })
	{
		const FRun Plain = Walk(Tick, 0.0);
		const FRun Shaped = Walk(Tick, 0.5);
		const FRun Blind = Walk(Tick, 0.5, /*bSeeStop=*/false);
		AddInfo(FString::Printf(TEXT("%.0f ticks/s: as the plan has it the hips are asked %.0f rad/s^2 (their motors have %.0f) and the wheel leaves its height by %.2f cm; within half the "
									 "motors' acceleration, %.0f rad/s^2 and %.2f cm, the command %.1f cm behind the plan at most and %.2f cm past its ends, settled %.2f s against %.2f s"),
			1.0 / Tick, Plain.MostHipAsk, HipMaxAccel, Plain.MostHeightOff, Shaped.MostHipAsk, Shaped.MostHeightOff, Shaped.MostBehind, Shaped.MostPast, Shaped.SettledAt, Plain.SettledAt));
		// The fault: a walk that turns back in one tick asks the hips for more than their motors have, and the wheel
		// leaves the height it was never asked to leave.
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: the plan's walk asks a hip for %.0f rad/s^2, its motor has %.0f"), 1.0 / Tick, Plain.MostHipAsk, HipMaxAccel), Plain.MostHipAsk > 1.5 * HipMaxAccel);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: ...and the wheel is off its height by %.2f cm meanwhile"), 1.0 / Tick, Plain.MostHeightOff), Plain.MostHeightOff > 0.8);
		// The walk's command within what the hips follow.
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: shaped, no hip is asked more than half its motor's acceleration (%.1f rad/s^2)"), 1.0 / Tick, Shaped.MostHipAsk),
			Shaped.MostHipAsk <= 0.5 * HipMaxAccel + 1e-6);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: the walk's own rate changes no harder than its bound (%.0f of 250 cm/s^2), a tick's step no more than its most (%.2f cm)"), 1.0 / Tick,
					 Shaped.MostAccel, Shaped.MostStep),
			Shaped.MostAccel <= 250.0 + 1e-6 && Shaped.MostStep <= 50.0 * Tick + 1e-9);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: the wheel stays at its height (%.2f cm off, against %.2f)"), 1.0 / Tick, Shaped.MostHeightOff, Plain.MostHeightOff),
			Shaped.MostHeightOff < 0.25 * Plain.MostHeightOff && Shaped.MostHeightOff < 0.3);
		// What it costs: the command runs behind the plan where the plan turns in one tick, and passes the plan's
		// ends by its stopping distance; it arrives where the plan ends, a little later.
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: told where the plan's walk stops and turns, the command does not pass the plan's ends (%.3f cm)"), 1.0 / Tick, Shaped.MostPast),
			Shaped.MostPast <= 1e-9);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: not told, it passes them by its stopping distances at most (%.2f cm), the wheel still at its height (%.2f cm off)"), 1.0 / Tick,
					 Blind.MostPast, Blind.MostHeightOff),
			Blind.MostPast > 0.5 && Blind.MostPast <= 45.0 * 45.0 / (2.0 * 250.0) + 1e-6 && Blind.MostHeightOff < 0.5 * Plain.MostHeightOff && Blind.MostHipAsk <= 0.5 * HipMaxAccel + 1e-6);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: both arrive where the plan ends (%.3f and %.3f cm; the wheel %.3f and %.3f)"), 1.0 / Tick, Plain.EndCommand, Shaped.EndCommand, Plain.EndWheel,
					 Shaped.EndWheel),
			FMath::Abs(Plain.EndCommand) < 0.01 && FMath::Abs(Shaped.EndCommand) < 0.01 && FMath::Abs(Plain.EndWheel) < 0.05 && FMath::Abs(Shaped.EndWheel) < 0.05);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: the shaped walk is home within 0.35 s of the plain one (%.2f s against %.2f s)"), 1.0 / Tick, Shaped.SettledAt, Plain.SettledAt),
			Shaped.SettledAt < Plain.SettledAt + 0.35);
	}
	// The plan's mean about a place: the plan's own along a straight stretch, inside a corner by a quarter of the half
	// width times the change of slope, never outside the plan's range.
	{
		auto Mean = [](double At, double Half) { return RammsCurb::MeanAbout([](double S) { return PlanAt(S); }, At, Half, 0.005); };
		TestTrue(TEXT("along a straight stretch the mean is the plan's own"), FMath::IsNearlyEqual(Mean(0.75, 0.1), PlanAt(0.75), 1e-9) && FMath::IsNearlyEqual(Mean(0.2, 0.1), 0.0, 1e-12));
		TestTrue(FString::Printf(TEXT("about the corner where the walk turns back (30 cm/s aft to 45 ahead) it lies inside it by 0.1 x 75 / 4 (%.4f cm)"), Mean(1.0, 0.1) - PlanAt(1.0)),
			FMath::IsNearlyEqual(Mean(1.0, 0.1) - PlanAt(1.0), 0.1 * 75.0 / 4.0, 1e-6));
		TestTrue(TEXT("no width: the plan's own"), Mean(1.0, 0.0) == PlanAt(1.0) && Mean(1.0, -1.0) == PlanAt(1.0));
		double Least = 0.0, Most = -100.0;
		for (int32 k = 0; k <= 300; ++k)
		{
			const double X = Mean(0.01 * k, 0.1);
			Least = FMath::Min(Least, X);
			Most = FMath::Max(Most, X);
		}
		TestTrue(FString::Printf(TEXT("the mean stays within what the plan spans (%.3f .. %.3f of -15 .. 0 cm)"), Least, Most), Least >= -15.0 - 1e-9 && Most <= 1e-9);
	}
	// Read so, the command need not fall behind the plan at each corner to keep the hips within their means.
	for (const double Tick : { 0.0625, 1.0 / 30.0 })
	{
		const FRun Shaped = Walk(Tick, 0.5);
		const FRun Rounded = Walk(Tick, 0.5, /*bSeeStop=*/true, /*SmoothSeconds=*/0.1);
		AddInfo(FString::Printf(TEXT("%.0f ticks/s: the plan read as its mean over 0.1 s either side: the command %.2f cm off the plan at most (%.2f read as planned), the plan as read %.2f cm off "
									 "its own, the wheel %.2f cm off its height, hips asked %.1f rad/s^2, settled at %.2f s (%.2f s)"),
			1.0 / Tick, Rounded.MostBehind, Shaped.MostBehind, Rounded.MostOffPlan, Rounded.MostHeightOff, Rounded.MostHipAsk, Rounded.SettledAt, Shaped.SettledAt));
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: rounded, the command stays nearer the plan (%.2f cm against %.2f)"), 1.0 / Tick, Rounded.MostBehind, Shaped.MostBehind),
			Rounded.MostBehind < 0.6 * Shaped.MostBehind);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: ...the hips still within half their motors' acceleration (%.1f rad/s^2), the wheel at its height (%.2f cm off)"), 1.0 / Tick, Rounded.MostHipAsk,
					 Rounded.MostHeightOff),
			Rounded.MostHipAsk <= 0.5 * HipMaxAccel + 1e-6 && Rounded.MostHeightOff < 0.3);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: ...and it is home no later than the plan read as planned (%.2f s against %.2f s)"), 1.0 / Tick, Rounded.SettledAt, Shaped.SettledAt),
			Rounded.SettledAt <= Shaped.SettledAt + 0.02);
	}
	// A walk the hips can follow as planned is left as it is: slow enough, the shaped command is the plan's.
	{
		// (The same plan at a tenth of the speeds: 3 and 4.5 cm/s, turned in one tick: 7.5 cm/s in a sixteenth of a
		// second is 120 cm/s^2, under the 250.)
		const RammsCurb::FExecLeg L = Leg();
		const double			  Accel = RammsCurb::HipWalkAccelCmS2(L, 0.5);
		double					  Cmd = 0.0, Rate = 0.0, Was = 0.0, Most = 0.0;
		for (int32 k = 0; k < 40; ++k)
		{
			const double Target = 0.1 * PlanAt(0.0625 * k);
			RammsCurb::ShapedStep(Cmd, Rate, Was, Target, 50.0 * 0.0625, Accel, 0.0625);
			Was = Target;
			Most = FMath::Max(Most, FMath::Abs(Cmd - Target));
		}
		TestTrue(FString::Printf(TEXT("a walk within the hips' means is followed as planned (%.4f cm off at most)"), Most), Most < 0.3);
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
