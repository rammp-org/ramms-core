// Tests for the level assist's keeping of carried wheels off the ground
// (RammsLevel::FClearance and FClearTuning; FLaw::Step's CLEARANCE step and
// the last word on the legs' rate; Allocate's limit for a lifted leg).
//
// A robot that drives on two axles carries its third pair of wheels off the
// ground. Levelled on a slope those wheels cannot follow the plane (they are
// at the top of their travel already), so they are kept clear by the ride
// height and, where that is not enough, by cutting the correction. These
// tests are of what goes wrong when the plane through the standing wheels is
// taken for the ground under the carried ones: a ride height that never
// arrives because a stopped leg is counted as moving; joints that sag; the
// foot of a ramp, where the ground ahead is steeper than the ground under the
// robot; and a model that is simply wrong, which a wheel that bears shows.
// Every number is made up -- the made-up six-wheeled robot of the curb's
// tests (corners 90 cm apart fore/aft and 50 across, the middle pair 54
// across), on 9 cm wheels -- no robot's own.
//
// Beside each test is the one change to the law it must catch. Each dry run
// is made twice where it can be: with the rule under test switched off, where
// the fault must show, and with it on.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "Level/RammsLevelAllocate.h"
#include "Level/RammsLevelDryRun.h"
#include "Level/RammsLevelLaw.h"
#include "Level/RammsLevelLoop.h"
#include "Level/RammsLevelPlant.h"
#include "Level/RammsLevelTypes.h"
#include "RammsActuationBackend.h"

#if WITH_DEV_AUTOMATION_TESTS

// Named, not anonymous: the other level tests share a unity file and may
// well call their own helpers the same.
namespace RammsLevelClearTests
{
	using namespace RammsLevel;

	/** The made-up robot's wheels (chassis x, y): front, centre, rear, each side. */
	const FVector2D WheelXY[6] = { { 45.0, -25.0 }, { 45.0, 25.0 }, { 0.0, -27.0 }, { 0.0, 27.0 }, { -45.0, -25.0 }, { -45.0, 25.0 } };

	/** How far the front pair is ahead of the middle of the four that stand,
	 *  and of the nearest of them (cm). */
	constexpr double FrontArmCm = 67.5;
	constexpr double FrontLeverCm = 45.0;
	constexpr double SpanCm = 45.0;

	double TanDeg(double Deg)
	{
		return FMath::Tan(FMath::DegreesToRadians(Deg));
	}

	/**
	 * The six legs with the pair at RaisedX (45: the front; -45: the rear)
	 * carried ClearCm clear of the ground and UpCm short of its retract stop,
	 * moving at RaisedRateCmS; the other four standing with 12 cm of travel
	 * either way at 60 cm/s. Through SupportMask: who stands is filled in.
	 */
	TArray<FLegReach> RaisedPairLegs(double ClearCm, double UpCm, double RaisedRateCmS = 60.0, double RaisedX = 45.0)
	{
		TArray<FLegReach> Out;
		for (const FVector2D& P : WheelXY)
		{
			FLegReach& L = Out.AddDefaulted_GetRef();
			const bool bRaised = P.X == RaisedX;
			L.XY = P;
			L.BaseZ = bRaised ? -30.0 + ClearCm : -30.0;
			L.MeasuredZ = L.BaseZ;
			L.MinZ = -42.0;
			L.MaxZ = bRaised ? L.BaseZ + UpCm : -18.0;
			L.MaxRateCmS = bRaised ? RaisedRateCmS : 60.0;
			L.RadiusCm = 9.0;
		}
		SupportMask(Out, TConstArrayView<bool>(), FTuning());
		return Out;
	}

	/** The ground's pitch (deg) under legs standing SpanCm apart, the leading
	 *  one D cm past a break of BreakDeg from level ground. */
	double PitchPast(double D, double BreakDeg)
	{
		return FMath::RadiansToDegrees(FMath::Atan(FMath::Clamp(D, 0.0, SpanCm) * TanDeg(BreakDeg) / SpanCm));
	}

	/** One tick of the clearance keeper on Legs: the ground at PitchDeg (and
	 *  RollDeg), the chassis going ForwardCmS and turning YawDegPerSec. */
	void Feed(FClearance& Clear, const TArray<FLegReach>& Legs, double PitchDeg, double ForwardCmS, double Dt, double RollDeg = 0.0, double YawDegPerSec = 0.0)
	{
		FClearInputs In;
		In.GroundDeg = FVector2D(PitchDeg, RollDeg);
		In.bGroundKnown = true;
		In.ForwardCmS = ForwardCmS;
		In.bForwardKnown = true;
		In.YawRateDegPerSec = YawDegPerSec;
		In.MaxBreakDeg = 12.0;
		Clear.Tick(Legs, In, 2.5, Dt);
	}

	/** A carried leg's rise as Apply gives it, on a copy of the legs. */
	double RiseOf(const FClearance& Clear, const TArray<FLegReach>& Legs, int32 Index)
	{
		TArray<FLegReach> Copy = Legs;
		Clear.Apply(Copy);
		return Copy[Index].GroundRiseCm;
	}

	/** Every rule off: the law as it was. */
	FClearTuning AsItWas()
	{
		FClearTuning Out;
		Out.bRealMoves = false;
		Out.bSag = false;
		Out.bAhead = false;
		Out.bBearing = false;
		return Out;
	}

	/**
	 * A toy base for FLaw::Step: the ground under it has the attitude
	 * GroundDeg; each leg's joint follows its command (baseline + offset, kept
	 * within its travel) with a first-order lag, and stands SagCm off it; the
	 * base reads the ground less the plane the standing joints make.
	 */
	struct FRig
	{
		TArray<FLegReach> Legs;
		FLegValues		  Offset;
		FLegValues		  SagCm;
		FVector2D		  GroundDeg = FVector2D::ZeroVector;
		/** The share of each offset the joints make (a leg model that is off). */
		double	JointShare = 1.0;
		FTuning Tuning;
		FState	State;
		FInputs In;

		explicit FRig(const TArray<FLegReach>& InLegs)
			: Legs(InLegs)
		{
			Offset.Init(0.0, Legs.Num());
			SagCm.Init(0.0, Legs.Num());
			In.bEnable = true;
			// (The rig's ground is changed under a base that stands where it
			// is: its law takes the reading for the ground at once.)
			State.Ground.Tuning.BreakDeg = 0.0;
		}

		FVector2D Attitude() const { return GroundDeg - MeasuredCorrection(Legs); }

		/** The offsets' own ride height (cm): how far the legs that stand have been let out together. */
		double RideOfOffsets() const
		{
			double Sum = 0.0;
			int32  Count = 0;
			for (int32 Index = 0; Index < Legs.Num(); ++Index)
			{
				if (Legs[Index].bSupport)
				{
					Sum += Offset[Index];
					++Count;
				}
			}
			return Count > 0 ? -Sum / Count : 0.0;
		}

		/** How far the carried leg Index is over the plane the standing legs' COMMANDS make (cm). */
		double ClearanceByCommands(int32 Index) const
		{
			TArray<FVector2D, TInlineAllocator<8>> XY;
			FLegValues							   Bottoms;
			TArray<bool, TInlineAllocator<8>>	   Use;
			for (int32 Leg = 0; Leg < Legs.Num(); ++Leg)
			{
				XY.Add(Legs[Leg].XY);
				Bottoms.Add(Legs[Leg].BaseZ + Offset[Leg] + SagCm[Leg] - Legs[Leg].RadiusCm);
				Use.Add(Legs[Leg].bSupport);
			}
			FVector2D PlaneDeg = FVector2D::ZeroVector;
			double	  HeightCm = 0.0;
			FitPlane(XY, Bottoms, Use, TConstArrayView<bool>(), PlaneDeg, HeightCm);
			return Bottoms[Index] - (HeightCm + PlaneRise(XY[Index], true, PlaneDeg));
		}

		FOutputs Step(double Dt)
		{
			const double Share = FMath::Clamp(Dt / 0.05, 0.0, 1.0);
			for (int32 Index = 0; Index < Legs.Num(); ++Index)
			{
				const double Target = FMath::Clamp(Legs[Index].BaseZ + Offset[Index] * JointShare, Legs[Index].MinZ, Legs[Index].MaxZ) + SagCm[Index];
				Legs[Index].MeasuredZ += (Target - Legs[Index].MeasuredZ) * Share;
			}
			In.Legs = Legs;
			In.AttitudeDeg = Attitude();
			In.bAttitudeValid = true;
			const FOutputs Out = FLaw::Step(In, Dt, Tuning, State);
			if (Out.bWrite && Out.Dz.Num() == Legs.Num())
			{
				Offset = Out.Dz;
			}
			return Out;
		}
	};

	constexpr double Frame = 1.0 / 16.0;

	// ---- the dry run's robots and courses ----

	/** The six-wheeled robot on its centre and rear legs, the front pair
	 *  carried ClearCm clear, UpCm short of its retract stop and slow
	 *  (FrontRateCmS); the legs it stands on quick. */
	DryRun::FRobot RaisedFrontRobot(double ClearCm, double UpCm, double FrontRateCmS)
	{
		DryRun::FRobot Robot = DryRun::MakeSixWheelRobot();
		for (int32 Index = 0; Index < Robot.Legs.Num(); ++Index)
		{
			DryRun::FRobotLeg& Leg = Robot.Legs[Index];
			Leg.MaxRateCmS = Index < 2 ? FrontRateCmS : 60.0;
			Leg.MaxAccelCmS2 = 600.0;
			if (Index < 2)
			{
				Leg.StanceZ = -30.0 + ClearCm;
				Leg.MaxZ = Leg.StanceZ + UpCm;
			}
		}
		Robot.CentreOfMass = FVector(-18.0, 0.0, 10.0);
		Robot.bSeat = false;
		return Robot;
	}

	/** Flat, then a grade of Deg from X = 150 for LengthCm, then flat. */
	DryRun::FGround Ramp(double Deg, double LengthCm)
	{
		const FVector2D Knots[2] = { { 150.0, 0.0 }, { 150.0 + LengthCm, LengthCm * TanDeg(Deg) } };
		return DryRun::Profile(MakeArrayView(Knots));
	}

	DryRun::FOptions RunOptions(double SpeedCmS, double DistanceCm, const FClearTuning& Clear, bool bOn = true)
	{
		DryRun::FOptions Options;
		Options.FrameSeconds = 1.0 / 30.0;
		Options.SpeedCmS = SpeedCmS;
		Options.DistanceCm = DistanceCm;
		Options.MaxSeconds = 120.0;
		Options.Clear = Clear;
		Options.bEnabledAtStart = bOn;
		Options.bKeepTrace = true;
		return Options;
	}

	FString Figures(const TCHAR* What, const DryRun::FResult& R)
	{
		return FString::Printf(TEXT("%s | the carried wheels: least %.2f cm over the ground, on it %.2f s in all (%.2f s at a stretch), said for %.2f s | base %.2f deg off at most, %.2f at the end | least scale %.2f, mean %.1f cm/s | status %d"), What,
			R.MinCarriedGapCm, R.CarriedTouchSeconds, R.LongestCarriedTouchSeconds, R.CarriedBearsSaidSeconds, R.PeakTiltDeg, R.FinalTiltDeg, R.MinSpeedScale, R.MeanSpeedCmS, static_cast<int32>(R.FinalStatus));
	}
} // namespace RammsLevelClearTests

// Catches: the ground ahead read with the wrong sign (a crest taken for a
// foot), from the wrong side (the wheels behind held clear instead of the
// ones ahead), as the whole break for as long as it lasts (rather than the
// part still to come), from a robot that is not travelling, or from the
// chassis' own turning on a cross fall.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearGroundAhead,
	"Ramms.Level.Clear.TheGroundAheadIsThePartOfABreakStillToCome",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearGroundAhead::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	const TArray<FLegReach> Legs = RaisedPairLegs(12.0, 0.0);
	const double			Dt = 1.0 / 30.0;
	const double			Speed = 30.0;

	// The foot of an 8 deg ramp met from level ground at 30 cm/s.
	{
		FClearance Clear;
		double	   D = -30.0;
		double	   FoundAtCm = -1.0;
		double	   MostAhead = 0.0;
		double	   WorstErrorDeg = 0.0;
		double	   AtHalf = -1.0;
		double	   MostPast = 0.0;
		for (; D < 90.0; D += Speed * Dt)
		{
			// (A reading with a tenth of a degree of noise on it: the largest
			// it reads the break as is then more than the break.)
			Feed(Clear, Legs, PitchPast(D, 8.0) + ((FMath::RoundToInt32(D / (Speed * Dt)) & 1) ? 0.05 : -0.05), Speed, Dt);
			MostPast = D >= SpanCm + 2.0 ? FMath::Max(MostPast, Clear.GetAheadDeg()) : MostPast;
			if (FoundAtCm < 0.0 && Clear.IsInBreak())
			{
				FoundAtCm = D;
			}
			MostAhead = FMath::Max(MostAhead, Clear.GetAheadDeg());
			if (D >= 20.0 && D <= 45.0)
			{
				WorstErrorDeg = FMath::Max(WorstErrorDeg, FMath::Abs(Clear.GetAheadDeg() - (8.0 - PitchPast(D, 8.0))));
			}
			if (AtHalf < 0.0 && D >= 22.5)
			{
				AtHalf = Clear.GetAheadDeg();
				TestNearlyEqual(TEXT("A foot, half way over it: the front pair's ground is nearer by its lever times what is still to come"), RiseOf(Clear, Legs, 0), FrontLeverCm * TanDeg(AtHalf), 1.0e-6);
				TestEqual(TEXT("... the legs that stand have none"), RiseOf(Clear, Legs, 2) + RiseOf(Clear, Legs, 4), 0.0);
			}
		}
		AddInfo(FString::Printf(TEXT("the foot of 8 deg at 30 cm/s | a break from %.1f cm past it; half way %.2f deg still to come (4.0 true); most %.2f; off the true remainder by %.2f deg at most from 20 cm on"), FoundAtCm, AtHalf, MostAhead, WorstErrorDeg));
		TestTrue(FString::Printf(TEXT("A foot: read as a break within a hand's breadth of travel (%.1f cm)"), FoundAtCm), FoundAtCm >= 0.0 && FoundAtCm <= 8.0);
		TestTrue(FString::Printf(TEXT("... half way over it, half of it still to come (%.2f deg)"), AtHalf), AtHalf >= 3.5 && AtHalf <= 5.2);
		TestTrue(FString::Printf(TEXT("... never more than the break (%.2f deg)"), MostAhead), MostAhead <= 8.0 + 0.3);
		TestTrue(FString::Printf(TEXT("... most of it read while most of it is still to come (%.2f deg at most)"), MostAhead), MostAhead >= 4.5);
		TestTrue(FString::Printf(TEXT("... the part still to come all the way over it (%.2f deg off at most)"), WorstErrorDeg), WorstErrorDeg <= 1.3);
		TestTrue(FString::Printf(TEXT("... none of it left to come once the whole of it is under the robot, whatever the reading's noise made of its size (%.2f deg)"), MostPast), MostPast <= 0.3);
		TestTrue(TEXT("... and nothing once it is behind"), !Clear.IsInBreak() && Clear.GetAheadDeg() == 0.0);
		TestEqual(TEXT("... which way: forward"), Clear.GetWay(), 1.0);
	}

	// A crest: the ground falls away from the plane on both sides.
	{
		FClearance Clear;
		double	   Most = 0.0;
		for (double D = -30.0; D < 90.0; D += Speed * Dt)
		{
			Feed(Clear, Legs, -PitchPast(D, 8.0), Speed, Dt);
			Most = FMath::Max(Most, Clear.GetAheadDeg());
		}
		TestTrue(TEXT("A crest: nothing is ahead"), Most == 0.0 && !Clear.IsInBreak());
	}

	// Backing: the same foot met rear first by a robot that carries its REAR
	// pair. The ground's pitch falls as the rear climbs; the slope dP/dx is
	// the same sign, and the wheels ahead are the ones behind the chassis.
	{
		const TArray<FLegReach> RearRaised = RaisedPairLegs(12.0, 0.0, 60.0, -45.0);
		FClearance				Clear;
		double					AtHalf = -1.0;
		for (double D = -30.0; D < 90.0; D += Speed * Dt)
		{
			Feed(Clear, RearRaised, -PitchPast(D, 8.0), -Speed, Dt);
			if (AtHalf < 0.0 && D >= 22.5)
			{
				AtHalf = Clear.GetAheadDeg();
				TestNearlyEqual(TEXT("Backing onto a foot: the rear pair, which leads, has the ground nearer"), RiseOf(Clear, RearRaised, 4), FrontLeverCm * TanDeg(AtHalf), 1.0e-6);
			}
		}
		TestTrue(FString::Printf(TEXT("Backing onto a foot: half of it still to come half way (%.2f deg)"), AtHalf), AtHalf >= 3.5 && AtHalf <= 5.2);
		TestEqual(TEXT("... which way: backing"), Clear.GetWay(), -1.0);

		// A ground whose pitch turns 8 deg within 20 cm and then no more (not a
		// single break under a span of 45: the reading is of a 12 deg one, the
		// sharpest it may be). What has turned is then what says how much is
		// left: 12 - 8 = 4 deg, where the distance alone would say 6.7. Driven
		// forward and backed over alike.
		for (const double Sense : { 1.0, -1.0 })
		{
			const TArray<FLegReach>& Robot = Sense > 0.0 ? Legs : RearRaised;
			FClearance				 Quick;
			double					 AtEnd = -1.0;
			for (double D = -30.0; D < 21.0; D += Speed * Dt)
			{
				Feed(Quick, Robot, Sense * 8.0 * FMath::Clamp(D / 20.0, 0.0, 1.0), Sense * Speed, Dt);
				AtEnd = Quick.GetAheadDeg();
			}
			TestTrue(FString::Printf(TEXT("%s: a turn made within less than a span: what is left is the break less what has turned (%.2f deg)"), Sense > 0.0 ? TEXT("Forward") : TEXT("Backing"), AtEnd),
				AtEnd >= 3.0 && AtEnd <= 5.0);
		}

		// ... and the same robot going FORWARD off that ramp (its carried pair
		// behind it, the pitch rising as the front comes down onto the flat):
		// a foot all the same, and the wheels behind it are not ahead.
		FClearance Forward;
		double	   MostRise = 0.0;
		bool	   bBreak = false;
		for (double D = 90.0; D > -30.0; D -= Speed * Dt)
		{
			// (The chassis frame turned end for end: +x is down the ramp.)
			Feed(Forward, RearRaised, -PitchPast(D, 8.0), Speed, Dt);
			MostRise = FMath::Max(MostRise, RiseOf(Forward, RearRaised, 4));
			bBreak = bBreak || Forward.IsInBreak();
		}
		TestTrue(TEXT("(coming off the ramp reads as a break: the pass is not empty)"), bBreak);
		TestTrue(TEXT("Wheels carried behind the standing legs are not ahead of them"), MostRise == 0.0);
	}

	// Stopped half way over the foot: what was read stands. Turned back: gone.
	{
		FClearance Clear;
		double	   D = -30.0;
		for (; D < 22.5; D += Speed * Dt)
		{
			Feed(Clear, Legs, PitchPast(D, 8.0), Speed, Dt);
		}
		const double Held = Clear.GetAheadDeg();
		for (int32 Index = 0; Index < 60; ++Index)
		{
			// (A base that is not travelling, its reading rocking a little.)
			Feed(Clear, Legs, PitchPast(D, 8.0) + ((Index & 1) ? 0.2 : -0.2), 0.0, Dt);
		}
		TestTrue(FString::Printf(TEXT("Stopped on a break: what was read stands (%.2f deg, was %.2f)"), Clear.GetAheadDeg(), Held), Held > 3.0 && Clear.GetAheadDeg() == Held);
		// (A crawl under the speed it is read at changes nothing either.)
		for (int32 Index = 0; Index < 30; ++Index)
		{
			D += 2.0 * Dt;
			Feed(Clear, Legs, PitchPast(D, 8.0), 2.0, Dt);
		}
		TestTrue(TEXT("... nor is it read at a crawl"), Clear.GetAheadDeg() == Held);
		Feed(Clear, Legs, PitchPast(D, 8.0), -Speed, Dt);
		Feed(Clear, Legs, PitchPast(D - Speed * Dt, 8.0), -Speed, Dt);
		TestTrue(TEXT("Turned back: what is ahead now is ground it came over"), Clear.GetAheadDeg() == 0.0 && !Clear.IsInBreak());
	}

	// Turning on a 6 deg cross fall at 20 deg/s while driving: the chassis'
	// own turning swings 2 deg/s of the fall into its pitch. Not a break.
	{
		FClearance	 Clear;
		const double SwingDegPerSec = 6.0 * FMath::DegreesToRadians(20.0);
		bool		 bBreak = false;
		for (int32 Index = 0; Index < 90; ++Index)
		{
			Feed(Clear, Legs, SwingDegPerSec * Index * Dt, Speed, Dt, 6.0, 20.0);
			bBreak = bBreak || Clear.IsInBreak();
		}
		TestFalse(TEXT("The chassis' own turning on a cross fall is not a break"), bBreak);
		// (The same pitch with no turning to explain it is one.)
		FClearance Straight;
		for (int32 Index = 0; Index < 90; ++Index)
		{
			Feed(Straight, Legs, SwingDegPerSec * Index * Dt, Speed, Dt, 6.0, 0.0);
			bBreak = bBreak || Straight.IsInBreak();
		}
		TestTrue(TEXT("... which the same pitch, driven straight, would be"), bBreak);
	}

	// Switched off: nothing.
	{
		FClearance Clear;
		Clear.Tuning.bAhead = false;
		double Most = 0.0;
		for (double D = -30.0; D < 60.0; D += Speed * Dt)
		{
			Feed(Clear, Legs, PitchPast(D, 8.0), Speed, Dt);
			Most = FMath::Max(Most, RiseOf(Clear, Legs, 0));
		}
		TestEqual(TEXT("Switched off: no ground is ahead"), Most, 0.0);
	}
	return true;
}

// Catches: a lip, a seam or a paving joint under one pair of the standing
// wheels read as the foot of a ramp (the plane turns as sharply over its
// first centimetres, and by no more than the lip's own height), and what it
// reads as taken from the carried wheels' clearance in one step; and a real
// foot no longer read in time for it.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearLip,
	"Ramms.Level.Clear.ALipUnderOnePairOfWheelsIsNotABreak",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearLip::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	const TArray<FLegReach> Legs = RaisedPairLegs(12.0, 0.0);
	// How high a wheel of 9 cm rides D cm past where it first touches a lip of
	// LipCm (it climbs the lip's corner on its own round), and the ground's
	// pitch with the leading standing pair that far on and the trailing pair
	// a span behind.
	const auto Rides = [](double D, double LipCm) {
		const double Radius = 9.0;
		const double Reach = FMath::Sqrt(FMath::Max(0.0, 2.0 * Radius * LipCm - LipCm * LipCm));
		if (D <= 0.0)
		{
			return 0.0;
		}
		if (D >= Reach)
		{
			return LipCm;
		}
		return FMath::Sqrt(Radius * Radius - FMath::Square(Reach - D)) - (Radius - LipCm);
	};
	const auto PitchOver = [&Rides](double D, double LipCm) { return FMath::RadiansToDegrees(FMath::Atan((Rides(D, LipCm) - Rides(D - SpanCm, LipCm)) / SpanCm)); };
	struct FRead
	{
		bool   bBreak = false;
		double MostAheadDeg = 0.0;
		double MostRiseCm = 0.0;
		double MostStepCm = 0.0; // the most the front pair's ground was taken higher in one tick
	};
	const auto Drive = [&](double LipCm, double SpeedCmS, double Dt, double MinRiseCm) {
		FClearance Clear;
		Clear.Tuning.AheadMinRiseCm = MinRiseCm;
		FRead  Out;
		double Was = 0.0;
		for (double D = -20.0; D < 120.0; D += SpeedCmS * Dt)
		{
			Feed(Clear, Legs, PitchOver(D, LipCm), SpeedCmS, Dt);
			const double Rise = RiseOf(Clear, Legs, 0);
			Out.bBreak = Out.bBreak || Clear.IsInBreak();
			Out.MostAheadDeg = FMath::Max(Out.MostAheadDeg, Clear.GetAheadDeg());
			Out.MostRiseCm = FMath::Max(Out.MostRiseCm, Rise);
			Out.MostStepCm = FMath::Max(Out.MostStepCm, Rise - Was);
			Was = Rise;
		}
		return Out;
	};
	const double Speeds[2] = { 30.0, 60.0 };
	const double Ticks[2] = { 1.0 / 30.0, 1.0 / 16.0 };
	bool		 bWasRead = false;
	for (const double LipCm : { 0.3, 0.5 })
	{
		for (int32 Case = 0; Case < 2; ++Case)
		{
			const FRead Now = Drive(LipCm, Speeds[Case], Ticks[Case], FClearTuning().AheadMinRiseCm);
			const FRead Was = Drive(LipCm, Speeds[Case], Ticks[Case], 0.0);
			AddInfo(FString::Printf(TEXT("a lip of %.0f mm at %.0f cm/s, %.0f fps | read as a break %d (as it was %d) | still ahead %.2f deg (%.2f) | the carried wheels' ground taken %.2f cm higher (%.2f), %.2f cm in one tick (%.2f)"), LipCm * 10.0, Speeds[Case],
				1.0 / Ticks[Case], Now.bBreak ? 1 : 0, Was.bBreak ? 1 : 0, Now.MostAheadDeg, Was.MostAheadDeg, Now.MostRiseCm, Was.MostRiseCm, Now.MostStepCm, Was.MostStepCm));
			TestTrue(FString::Printf(TEXT("A lip of %.0f mm under the leading wheels, then the trailing ones, at %.0f cm/s: no break, nothing taken (%.2f cm)"), LipCm * 10.0, Speeds[Case], Now.MostRiseCm), !Now.bBreak && Now.MostRiseCm == 0.0);
			bWasRead = bWasRead || (Was.bBreak && Was.MostStepCm >= 0.8);
		}
	}
	TestTrue(TEXT("(As it was, such a lip read as a break and took most of a centimetre in one tick)"), bWasRead);
	// (What a 1 cm threshold reads as: said, not asserted -- the plane really turns by a centimetre's rise there.)
	{
		const FRead Now = Drive(1.0, 30.0, 1.0 / 30.0, FClearTuning().AheadMinRiseCm);
		const FRead Was = Drive(1.0, 30.0, 1.0 / 30.0, 0.0);
		AddInfo(FString::Printf(TEXT("a threshold of 10 mm at 30 cm/s | read as a break %d (as it was %d) | still ahead %.2f deg (%.2f) | taken %.2f cm (%.2f), %.2f cm in one tick (%.2f)"), Now.bBreak ? 1 : 0, Was.bBreak ? 1 : 0, Now.MostAheadDeg, Was.MostAheadDeg,
			Now.MostRiseCm, Was.MostRiseCm, Now.MostStepCm, Was.MostStepCm));
		TestTrue(FString::Printf(TEXT("A 10 mm threshold: no more is taken for it than was (%.2f cm against %.2f)"), Now.MostRiseCm, Was.MostRiseCm), Now.MostRiseCm <= Was.MostRiseCm + 1.0e-9);
	}
	// What is taken for a break (a threshold, a short ramp up to a landing: the plane turns and turns back within a
	// span) is believed no further than it still reads: never more still to come than the reading stands at, and
	// what it may be off by before the break is taken for over.
	{
		const auto Landing = [](double D, double RiseCm, double RunCm) { return FMath::Clamp(D / RunCm, 0.0, 1.0) * RiseCm; };
		int32	   Believed = 0;
		double	   WorstOverDeg = 0.0;
		double	   MostAheadDeg = 0.0;
		for (const double RiseCm : { 1.0, 2.0, 3.0 })
		{
			for (int32 Case = 0; Case < 2; ++Case)
			{
				for (const bool bRamp : { false, true })
				{
					FClearance Clear;
					for (double D = -20.0; D < 140.0; D += Speeds[Case] * Ticks[Case])
					{
						const double PitchDeg = bRamp ? FMath::RadiansToDegrees(FMath::Atan((Landing(D, RiseCm, 12.0) - Landing(D - SpanCm, RiseCm, 12.0)) / SpanCm)) : PitchOver(D, RiseCm);
						Feed(Clear, Legs, PitchDeg, Speeds[Case], Ticks[Case]);
						if (Clear.IsInBreak())
						{
							++Believed;
							MostAheadDeg = FMath::Max(MostAheadDeg, Clear.GetAheadDeg());
							WorstOverDeg = FMath::Max(WorstOverDeg, Clear.GetAheadDeg() - (Clear.GetBreakNowDeg() + Clear.Tuning.AheadEndDeg));
						}
					}
				}
			}
		}
		AddInfo(FString::Printf(TEXT("thresholds and landings of 1 to 3 cm | read as a break on %d ticks | most still ahead %.2f deg | most over what it reads as %.4f deg"), Believed, MostAheadDeg, WorstOverDeg));
		TestTrue(TEXT("(some of those are read as breaks)"), Believed > 0 && MostAheadDeg > 0.0);
		TestTrue(FString::Printf(TEXT("A break is believed no further than it still reads (%.4f deg over)"), WorstOverDeg), WorstOverDeg <= 1.0e-9);
	}
	// A real foot is still read in time: of 12 deg, of 8 and of 5, at a walk
	// and at speed. How far past the foot, and how much of the break is read
	// as still to come half the span on.
	for (const double BreakDeg : { 12.0, 8.0, 5.0 })
	{
		for (int32 Case = 0; Case < 2; ++Case)
		{
			FClearance Clear;
			double	   FoundAtCm = -1.0;
			double	   AtHalf = -1.0;
			for (double D = -20.0; D < 60.0; D += Speeds[Case] * Ticks[Case])
			{
				Feed(Clear, Legs, PitchPast(D, BreakDeg), Speeds[Case], Ticks[Case]);
				if (FoundAtCm < 0.0 && Clear.IsInBreak())
				{
					FoundAtCm = D;
				}
				if (AtHalf < 0.0 && D >= 0.5 * SpanCm)
				{
					AtHalf = Clear.GetAheadDeg();
				}
			}
			const double TrueLeft = BreakDeg - PitchPast(0.5 * SpanCm, BreakDeg);
			AddInfo(FString::Printf(TEXT("a foot of %.0f deg at %.0f cm/s, %.0f fps | read as a break %.1f cm past it | half the span on, %.2f deg still to come (%.2f true)"), BreakDeg, Speeds[Case], 1.0 / Ticks[Case], FoundAtCm, AtHalf, TrueLeft));
			// (Believed once the plane has turned 0.6 cm of rise more than when it first read as one, a tick late at most:
			// within 0.6 / tan(break), the 2.5 cm a gentle break takes to read as one at all, and two ticks.)
			const double Latest = 2.5 + 0.6 / TanDeg(BreakDeg) + 2.0 * Speeds[Case] * Ticks[Case];
			TestTrue(FString::Printf(TEXT("A foot of %.0f deg at %.0f cm/s: read within %.1f cm of it (%.1f)"), BreakDeg, Speeds[Case], Latest, FoundAtCm), FoundAtCm >= 0.0 && FoundAtCm <= Latest);
			TestTrue(FString::Printf(TEXT("... half the span on, most of what is still to come is read, and no more than there is (%.2f deg of %.2f)"), AtHalf, TrueLeft), AtHalf >= 0.6 * TrueLeft && AtHalf <= TrueLeft + 0.8);
		}
	}
	return true;
}

// Catches: a carried wheel's load not acted on (or acted on only once the
// model agrees), a standing leg or a leg being set down taken for one, a
// load too small to be a wheel on the ground, and what was found kept for
// good or dropped at once.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearBearing,
	"Ramms.Level.Clear.ACarriedWheelThatBearsIsOnTheGround",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearBearing::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	const double Dt = 1.0 / 30.0;
	// Levelled on 6 deg: the plane asks the front pair 7.09 cm, it has 0.3 cm
	// of travel, so by the law's count it has 12 - 6.79 = 5.21 cm of
	// clearance: 2.71 over the least it is kept at.
	const double	  LawHasCm = 12.0 - (FrontArmCm * TanDeg(6.0) - 0.3);
	TArray<FLegReach> Legs = RaisedPairLegs(12.0, 0.3);
	const auto		  Loads = [&Legs](double FrontLeft, double Others) {
		   for (int32 Index = 0; Index < Legs.Num(); ++Index)
		   {
			   Legs[Index].LoadN = Index == 0 ? FrontLeft : (Index == 1 ? 0.0 : Others);
		   }
	};
	FClearInputs In;
	In.CorrectionDeg = FVector2D(6.0, 0.0);
	In.ForwardCmS = 30.0;
	In.bForwardKnown = true;

	FClearance Clear;
	Loads(0.0, 500.0);
	Clear.Tick(Legs, In, 2.5, Dt);
	TestTrue(TEXT("Nothing bears that should not: nothing found"), !Clear.IsBearing() && Clear.GetFoundCm(0) == 0.0);

	// Too little to be a wheel on the ground: 50 of 2050 N.
	Loads(50.0, 500.0);
	Clear.Tick(Legs, In, 2.5, Dt);
	TestTrue(TEXT("A carried wheel that bears a fortieth of the load is not on the ground"), !Clear.IsBearing() && Clear.GetFoundCm(0) == 0.0);

	// 300 of 2300 N: it is on the ground. At once the ground is taken as high
	// as leaves the leg its least clearance by the law's own count, and then
	// higher at 4 cm/s.
	Loads(300.0, 500.0);
	Clear.Tick(Legs, In, 2.5, Dt);
	TestTrue(TEXT("A carried wheel that bears is said to"), Clear.IsBearing());
	TestNearlyEqual(TEXT("... the ground under it found where the law's own limit binds, and a tick's rise"), Clear.GetFoundCm(0), LawHasCm - 2.5 + 4.0 * Dt, 1.0e-6);
	TestEqual(TEXT("... under that wheel alone"), Clear.GetFoundCm(1), 0.0);
	TestNearlyEqual(TEXT("... and given with the leg"), RiseOf(Clear, Legs, 0), Clear.GetFoundCm(0), 1.0e-9);
	for (int32 Index = 0; Index < 30; ++Index)
	{
		Clear.Tick(Legs, In, 2.5, Dt);
	}
	TestNearlyEqual(TEXT("... 4 cm/s higher for as long as it bears"), Clear.GetFoundCm(0), LawHasCm - 2.5 + 4.0 * 31 * Dt, 1.0e-6);
	for (int32 Index = 0; Index < 200; ++Index)
	{
		Clear.Tick(Legs, In, 2.5, Dt);
	}
	TestNearlyEqual(TEXT("... and no higher than all the clearance its stance gave it"), Clear.GetFoundCm(0), 12.0, 1.0e-9);

	// Clear again: forgotten as the robot moves on -- to nothing over the travel
	// that brings the legs it stands on onto that ground and past it (the 45 cm
	// the wheel is carried beyond them, and their span of 45).
	Loads(0.0, 500.0);
	Clear.Tick(Legs, In, 2.5, Dt);
	TestTrue(TEXT("Clear of the ground: not bearing"), !Clear.IsBearing());
	for (int32 Index = 0; Index < 49; ++Index)
	{
		Clear.Tick(Legs, In, 2.5, Dt);
	}
	TestNearlyEqual(TEXT("... what was found is forgotten with the distance travelled: half way there after 50 of the 90 cm"), Clear.GetFoundCm(0), 12.0 - (12.0 / (FrontLeverCm + SpanCm)) * 30.0 * 50 * Dt, 1.0e-6);
	{
		// (As it was: 0.02 cm a cm, which keeps 12 cm of clearance written off for six metres.)
		FClearance Slow;
		Slow.Tuning.BearForgetSpans = 0.0;
		Loads(300.0, 500.0);
		for (int32 Index = 0; Index < 300; ++Index)
		{
			Slow.Tick(Legs, In, 2.5, Dt);
		}
		Loads(0.0, 500.0);
		for (int32 Index = 0; Index < 50; ++Index)
		{
			Slow.Tick(Legs, In, 2.5, Dt);
		}
		TestNearlyEqual(TEXT("... (with the span's rule off: 0.02 cm a cm, as it was)"), Slow.GetFoundCm(0), 12.0 - 0.02 * 30.0 * 50 * Dt, 1.0e-6);
		// A body transient is not ground: with the attitude not believed to be the ground's (a base braked
		// hard, pitching onto the wheels it carries) a load finds nothing.
		FClearance	 Braked;
		FClearInputs Hard = In;
		Hard.BodyTrust = 0.2;
		Loads(300.0, 500.0);
		for (int32 Index = 0; Index < 30; ++Index)
		{
			Braked.Tick(Legs, Hard, 2.5, Dt);
		}
		TestTrue(TEXT("A base braked hard, pitched onto a wheel it carries: that is the body, nothing is found"), !Braked.IsBearing() && Braked.GetFoundCm(0) == 0.0);
		Braked.Tuning.BearMinTrust = 0.0;
		Braked.Tick(Legs, Hard, 2.5, Dt);
		TestTrue(TEXT("... (with that rule off the same load is taken for ground, as it was)"), Braked.IsBearing() && Braked.GetFoundCm(0) > 0.0);
		Loads(0.0, 500.0);
	}
	In.ForwardCmS = 0.0;
	const double Standing = Clear.GetFoundCm(0);
	for (int32 Index = 0; Index < 50; ++Index)
	{
		Clear.Tick(Legs, In, 2.5, Dt);
	}
	TestEqual(TEXT("... and kept by a robot that stands where it found it"), Clear.GetFoundCm(0), Standing);

	// A stance being changed sets wheels down on purpose.
	Loads(300.0, 500.0);
	In.bStanceMoving = true;
	Clear.Tick(Legs, In, 2.5, Dt);
	TestTrue(TEXT("A wheel being set down by a stance change is not one that has met the ground"), !Clear.IsBearing() && Clear.GetFoundCm(0) == 0.0);
	In.bStanceMoving = false;

	// A leg that stands bears, of course.
	Clear.Tick(Legs, In, 2.5, Dt);
	TestTrue(TEXT("(bearing again)"), Clear.IsBearing() && Clear.GetFoundCm(0) > 0.0);
	Legs[0].bSupport = true;
	Clear.Tick(Legs, In, 2.5, Dt);
	TestTrue(TEXT("A leg that stands has nothing found under it"), !Clear.IsBearing() && Clear.GetFoundCm(0) == 0.0);
	Legs[0].bSupport = false;

	// A plant that cannot say; and the rule switched off.
	for (FLegReach& Leg : Legs)
	{
		Leg.LoadN = -1.0;
	}
	Clear.Tick(Legs, In, 2.5, Dt);
	TestTrue(TEXT("Loads not known: nothing bears"), !Clear.IsBearing());
	Loads(300.0, 500.0);
	FClearance Off;
	Off.Tuning.bBearing = false;
	Off.Tick(Legs, In, 2.5, Dt);
	TestTrue(TEXT("Switched off: nothing bears, nothing found"), !Off.IsBearing() && Off.GetFoundCm(0) == 0.0 && RiseOf(Off, Legs, 0) == 0.0);
	return true;
}

// Catches: the chassis' speed along its heading taken unsigned, or along the
// world's axis rather than its own, or made up where no heading is known.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearForwardSpeed,
	"Ramms.Level.Clear.MotionSenseSaysWhichWayTheChassisIsGoing",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearForwardSpeed::RunTest(const FString& Parameters)
{
	using namespace RammsLevel;

	FMotionSense Motion;
	Motion.Tick(FVector(0.0, 0.0, 5.0), FVector2D(1.0, 0.0), 0.0);
	TestFalse(TEXT("One reading: no way known yet"), Motion.HasForward());
	Motion.Tick(FVector(3.0, 0.0, 5.0), FVector2D(1.0, 0.0), 0.1);
	TestTrue(TEXT("Going forward: known"), Motion.HasForward());
	TestNearlyEqual(TEXT("Going forward: +30 cm/s"), Motion.GetForwardCmS(), 30.0, 1.0e-9);
	Motion.Tick(FVector(1.0, 0.0, 5.0), FVector2D(1.0, 0.0), 0.2);
	TestNearlyEqual(TEXT("Backing: -20 cm/s"), Motion.GetForwardCmS(), -20.0, 1.0e-9);
	TestNearlyEqual(TEXT("... with the speed still 20"), Motion.GetSpeedCmS(), 20.0, 1.0e-9);
	// Heading +Y, moving +Y: forward; moving -X: sideways, no forward speed.
	Motion.Tick(FVector(1.0, 4.0, 5.0), FVector2D(0.0, 1.0), 0.3);
	Motion.Tick(FVector(1.0, 8.0, 5.0), FVector2D(0.0, 1.0), 0.4);
	TestNearlyEqual(TEXT("Along its own heading, wherever that points"), Motion.GetForwardCmS(), 40.0, 1.0e-9);
	Motion.Tick(FVector(-2.0, 8.0, 5.0), FVector2D(0.0, 1.0), 0.5);
	TestNearlyEqual(TEXT("Carried sideways: no forward speed"), Motion.GetForwardCmS(), 0.0, 1.0e-9);
	TestNearlyEqual(TEXT("... though it moves"), Motion.GetSpeedCmS(), 30.0, 1.0e-9);
	Motion.Tick(FVector(-2.0, 12.0, 5.0), FVector2D::ZeroVector, 0.6);
	TestTrue(TEXT("No heading: the way is not known"), !Motion.HasForward() && Motion.GetForwardCmS() == 0.0);
	return true;
}

// Catches: a body's load given to the wrong wheel, to a wheel it is nowhere
// near, or counted twice.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearLoadsByPlace,
	"Ramms.Level.Clear.ABodysLoadIsTheWheelsItBearsAt",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearLoadsByPlace::RunTest(const FString& Parameters)
{
	using namespace RammsLevel;

	// Two 15 cm wheels and a pair of 6 cm ones, centres in the world.
	const FVector Centres[4] = { { 0.0, -28.0, 15.0 }, { 0.0, 28.0, 15.0 }, { 45.0, -22.0, 10.0 }, { 45.0, 22.0, 10.0 } };
	const double  Radii[4] = { 15.0, 15.0, 6.0, 6.0 };
	const auto	  Body = [](const FVector& Point, float N) {
		   FRammsWheelGround Out;
		   Out.bBearing = true;
		   Out.NormalForceN = N;
		   Out.Point = Point;
		   return Out;
	};
	FRammsGroundSupport Support;
	// The two big wheels as wheels asked about; a small wheel and the chassis among the rest.
	Support.Wheels.Add(Body(FVector(0.5, -28.0, 0.0), 700.0f));
	Support.Wheels.Add(Body(FVector(-0.5, 28.0, 0.2), 650.0f));
	Support.Others.Add(Body(FVector(45.0, 22.5, 4.2), 120.0f));
	Support.Others.Add(Body(FVector(20.0, 0.0, 0.0), 300.0f)); // the chassis on a lip: nobody's wheel
	FRammsWheelGround NotBearing = Body(FVector(45.0, -22.0, 4.0), 80.0f);
	NotBearing.bBearing = false;
	Support.Others.Add(NotBearing);
	FLegValues Loads;
	WheelLoadsByPlace(Support, MakeArrayView(Centres), MakeArrayView(Radii), Loads);
	if (TestEqual(TEXT("One load per wheel"), Loads.Num(), 4))
	{
		TestEqual(TEXT("The left drive wheel's"), Loads[0], 700.0);
		TestEqual(TEXT("The right drive wheel's"), Loads[1], 650.0);
		TestEqual(TEXT("A body that does not bear gives a wheel nothing"), Loads[2], 0.0);
		TestEqual(TEXT("The small wheel that bears, found by where it bears"), Loads[3], 120.0);
	}
	// What the ground carries of a body, by the surface it bears on: all of it on level ground or where the
	// backend does not say; the upward part on a slope; nothing on a face too steep to stand on.
	{
		const auto On = [&Body](const FVector& Normal, float N) {
			FRammsWheelGround Out = Body(FVector::ZeroVector, N);
			Out.Normal = Normal;
			return Out;
		};
		TestEqual(TEXT("No surface said: all of its force is the ground's"), GroundLoadN(On(FVector::ZeroVector, 200.0f)), 200.0);
		TestEqual(TEXT("Level ground: all of it"), GroundLoadN(On(FVector(0.0, 0.0, 1.0), 200.0f)), 200.0);
		TestNearlyEqual(TEXT("A 12 deg ramp: the upward part"), GroundLoadN(On(FVector(-FMath::Sin(FMath::DegreesToRadians(12.0)), 0.0, FMath::Cos(FMath::DegreesToRadians(12.0))), 200.0f)), 200.0 * FMath::Cos(FMath::DegreesToRadians(12.0)), 1.0e-3);
		TestEqual(TEXT("A kerb's face: none of it is ground"), GroundLoadN(On(FVector(-1.0, 0.0, 0.0), 400.0f)), 0.0);
		TestEqual(TEXT("A kerb's corner taken at 45 deg: none"), GroundLoadN(On(FVector(-0.7071, 0.0, 0.7071), 400.0f)), 0.0);
		TestEqual(TEXT("A wall leant on from below (a normal that points down): none"), GroundLoadN(On(FVector(0.0, 0.0, -1.0), 400.0f)), 0.0);
		FRammsWheelGround Off = On(FVector(0.0, 0.0, 1.0), 200.0f);
		Off.bBearing = false;
		TestEqual(TEXT("A body that does not bear: none"), GroundLoadN(Off), 0.0);
		// By place: the small wheel pushed against a kerb's face gets nothing; set down on the ground, its load.
		FRammsGroundSupport Pushed;
		FRammsWheelGround	Face = Body(FVector(50.5, 22.0, 10.0), 350.0f);
		Face.Normal = FVector(-1.0, 0.0, 0.0);
		Pushed.Others.Add(Face);
		FRammsWheelGround Down = Body(FVector(45.0, -22.0, 4.1), 90.0f);
		Down.Normal = FVector(0.0, 0.0, 1.0);
		Pushed.Others.Add(Down);
		FLegValues ByPlace;
		WheelLoadsByPlace(Pushed, MakeArrayView(Centres), MakeArrayView(Radii), ByPlace);
		TestTrue(TEXT("By place: a wheel pushed against a kerb's face bears on no ground; one set down bears its load"), ByPlace.Num() == 4 && ByPlace[3] == 0.0 && ByPlace[2] == 90.0);
	}
	return true;
}

// Catches: a carried leg's clearance counted as its stance gave it where the
// ground is known to lie higher under it; and that rise not bought back by
// the ride height.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearAllocate,
	"Ramms.Level.Clear.AllocateCountsAGroundThatLiesHigherUnderACarriedLeg",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearAllocate::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	FTuning Tuning;
	Tuning.MaxCorrectionDeg = FVector2D(20.0, 20.0);
	// 0.3 cm of travel and 12 - 2.5 cm of clearance to lose: 9.8 cm, and 8 deg
	// asks the front pair 9.49.
	TArray<FLegReach> Legs = RaisedPairLegs(12.0, 0.3);
	FAllocation		  Whole = Allocate(Legs, TConstArrayView<FClearancePoint>(), FVector2D(8.0, 0.0), Tuning, 0.0, 0.0);
	TestEqual(TEXT("8 deg nose up fits the front pair's clearance"), Whole.Fraction, 1.0);

	// The ground 3 cm higher under the front pair: 6.8 cm to lose, 5.75 deg.
	Legs[0].GroundRiseCm = 3.0;
	Legs[1].GroundRiseCm = 3.0;
	const FAllocation Cut = Allocate(Legs, TConstArrayView<FClearancePoint>(), FVector2D(8.0, 0.0), Tuning, 0.0, 0.0);
	const double	  FitsDeg = FMath::RadiansToDegrees(FMath::Atan(6.8 / FrontArmCm));
	TestNearlyEqual(TEXT("With the ground 3 cm higher under it: the correction cut to what leaves its clearance"), Cut.AppliedDeg.X, FitsDeg, 0.01);
	TestTrue(TEXT("... said as a raised wheel's clearance"), Cut.Limit == EReachLimit::LiftedClearance && (Cut.LimitingLeg == 0 || Cut.LimitingLeg == 1));
	const FTiltGoal Goal = WantedTiltGoalWithLimit(FVector2D(8.0, 0.0), Legs, TConstArrayView<FClearancePoint>(), Tuning);
	TestTrue(FString::Printf(TEXT("... and the base's wanted tilt takes the rest (%.2f deg)"), Goal.GoalDeg.X), Goal.GoalDeg.X >= 8.0 - FitsDeg - 0.05 && Goal.Limit == EReachLimit::LiftedClearance);

	// With 3 cm of ride height allowed: the chassis is raised by what is short.
	Tuning.RideHeightUpCm = 3.0;
	const FAllocation Raised = Allocate(Legs, TConstArrayView<FClearancePoint>(), FVector2D(8.0, 0.0), Tuning, 0.0, 10.0);
	TestEqual(TEXT("With ride height allowed: all of it fits"), Raised.Fraction, 1.0);
	TestNearlyEqual(TEXT("... the chassis raised by what the front pair is short"), Raised.HeightCm, FrontArmCm * TanDeg(8.0) - 6.8, 0.01);

	// A rise that is not one.
	Legs[0].GroundRiseCm = -5.0;
	Legs[1].GroundRiseCm = -5.0;
	Tuning.RideHeightUpCm = 0.0;
	const FAllocation Same = Allocate(Legs, TConstArrayView<FClearancePoint>(), FVector2D(9.0, 0.0), Tuning, 0.0, 0.0);
	TestNearlyEqual(TEXT("A ground taken LOWER under a carried leg buys no clearance"), Same.AppliedDeg.X, FMath::RadiansToDegrees(FMath::Atan(9.8 / FrontArmCm)), 0.01);
	return true;
}

// Catches: a leg stopped at the end of its travel counted, in the last word
// on the legs' rate, as moving by the ride height still held back. On a
// carried pair that is slow and on its retract stop -- the pair the ride
// height is raised for -- that holds every step to a crawl, the ride height
// falls further behind the allocation with every step while the plane does
// not, and the pair is set down on the slope.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearRealMoves,
	"Ramms.Level.Clear.AStoppedLegDoesNotHoldTheRideHeightBack",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearRealMoves::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	// The front pair 12 cm clear, on its stop, and slow (3 cm/s). 11 deg nose
	// up asks it 13.1 cm; it may lose 9.5: the chassis must come up 3.6 cm.
	const double NeededCm = FrontArmCm * TanDeg(11.0) - 9.5;
	double		 LagCm[2] = { 0.0, 0.0 };
	double		 LeastClearCm[2] = { 1.0e6, 1.0e6 };
	double		 EndClearCm[2] = { 0.0, 0.0 };
	double		 EndOffDeg[2] = { 0.0, 0.0 };
	for (int32 Pass = 0; Pass < 2; ++Pass)
	{
		FRig Rig(RaisedPairLegs(12.0, 0.0, 3.0));
		Rig.Tuning.MaxCorrectionDeg = FVector2D(20.0, 20.0);
		Rig.Tuning.RideHeightUpCm = 4.0;
		Rig.State.Clear.Tuning = AsItWas();
		Rig.State.Clear.Tuning.bRealMoves = Pass == 1;
		Rig.In.SpeedCmS = 30.0;
		Rig.In.bStick = true;
		// The ground comes up 11 deg at 4 deg/s, and stays.
		for (int32 Index = 0; Index < 16 * 9; ++Index)
		{
			Rig.GroundDeg.X = FMath::Min(11.0, 4.0 * Index * Frame);
			const FOutputs Out = Rig.Step(Frame);
			// (Reset by the law's own start: the test's switches go back on.)
			Rig.State.Clear.Tuning = AsItWas();
			Rig.State.Clear.Tuning.bRealMoves = Pass == 1;
			LagCm[Pass] = FMath::Max(LagCm[Pass], Out.RideCm - Rig.RideOfOffsets());
			LeastClearCm[Pass] = FMath::Min(LeastClearCm[Pass], Rig.ClearanceByCommands(0));
		}
		EndClearCm[Pass] = Rig.ClearanceByCommands(0);
		EndOffDeg[Pass] = Inclination(Rig.Attitude());
	}
	AddInfo(FString::Printf(TEXT("11 deg nose up coming on at 4 deg/s, the front pair on its stop, %.2f cm of ride height needed | as it was: the offsets' ride height %.2f cm behind the allocation's at most, the pair %.2f cm over the standing legs' plane at least (%.2f at the end), base %.2f deg off | now: %.2f cm behind, %.2f cm at least (%.2f at the end), %.2f deg off"),
		NeededCm, LagCm[0], LeastClearCm[0], EndClearCm[0], EndOffDeg[0], LagCm[1], LeastClearCm[1], EndClearCm[1], EndOffDeg[1]));
	TestTrue(FString::Printf(TEXT("As it was: the ride height falls far behind the allocation's (%.2f cm)"), LagCm[0]), LagCm[0] >= 1.5);
	TestTrue(FString::Printf(TEXT("As it was: the front pair is brought down to the standing legs' plane (%.2f cm over it)"), LeastClearCm[0]), LeastClearCm[0] <= 1.0);
	TestTrue(FString::Printf(TEXT("Now: the ride height keeps pace with the allocation's (%.2f cm behind at most)"), LagCm[1]), LagCm[1] <= 0.6);
	TestTrue(FString::Printf(TEXT("Now: the front pair keeps its clearance (%.2f cm at least)"), LeastClearCm[1]), LeastClearCm[1] >= 2.5 - 0.6);
	TestNearlyEqual(TEXT("Now: ... and rests on it"), EndClearCm[1], 2.5, 0.15);
	TestTrue(FString::Printf(TEXT("Now: level (%.2f deg off)"), EndOffDeg[1]), EndOffDeg[1] <= 0.3);
	return true;
}

// Catches: a ride height that follows a correction still being trimmed
// counted as "held back" for the hair of it left over every step: the
// integral is then held on every step the correction moves at all, and a
// base that needs a trim (a leg model a little off, what a grade break wound
// into the integral) rests off level instead of being trimmed.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearHeightHair,
	"Ramms.Level.Clear.ARideHeightInUseDoesNotHoldTheIntegral",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearHeightHair::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	// On 10 deg nose up with the front pair on its stop: 2.4 cm of ride height
	// in use, and more or less of it with every hundredth of a degree the
	// correction moves. The joints make nine tenths of their offsets: the
	// integral has a degree to find.
	double OffDeg[2] = { 0.0, 0.0 };
	double TrimDeg[2] = { 0.0, 0.0 };
	int32  Held[2] = { 0, 0 };
	for (int32 Pass = 0; Pass < 2; ++Pass)
	{
		FRig Rig(RaisedPairLegs(12.0, 0.0));
		Rig.Tuning.MaxCorrectionDeg = FVector2D(20.0, 20.0);
		Rig.Tuning.RideHeightUpCm = 6.0;
		Rig.JointShare = 0.9;
		Rig.GroundDeg = FVector2D(10.0, 0.0);
		Rig.In.SpeedCmS = 30.0;
		Rig.In.bStick = true;
		FOutputs Out;
		for (int32 Index = 0; Index < 16 * 12; ++Index)
		{
			Rig.State.Clear.Tuning = AsItWas();
			Rig.State.Clear.Tuning.bRealMoves = Pass == 1;
			Out = Rig.Step(Frame);
			Held[Pass] += Index >= 16 * 10 && Out.bRateLimited ? 1 : 0;
		}
		OffDeg[Pass] = Inclination(Rig.Attitude());
		TrimDeg[Pass] = Rig.State.Loop.GetIntegral().X;
	}
	AddInfo(FString::Printf(TEXT("10 deg nose up, 2.4 cm of ride height in use, joints that make 0.9 of their offsets, after 12 s | as it was: %.2f deg off level, the integral at %.2f deg, the legs said to be outrun on %d of the last 32 frames | now: %.2f deg off, %.2f deg, %d frames"),
		OffDeg[0], TrimDeg[0], Held[0], OffDeg[1], TrimDeg[1], Held[1]));
	TestTrue(FString::Printf(TEXT("As it was: the base rests off level, outside the loop's dead band (%.2f deg)"), OffDeg[0]), OffDeg[0] >= 0.3);
	TestTrue(FString::Printf(TEXT("As it was: ... the legs said to be outrun while they all but stand still (%d frames of 32)"), Held[0]), Held[0] >= 16);
	TestTrue(FString::Printf(TEXT("Now: trimmed to the dead band (%.2f deg off)"), OffDeg[1]), OffDeg[1] <= 0.2);
	TestTrue(FString::Printf(TEXT("Now: ... by the integral (%.2f deg)"), TrimDeg[1]), TrimDeg[1] >= 0.6);
	TestEqual(TEXT("Now: ... and nothing said of the legs being outrun"), Held[1], 0);
	return true;
}

// Catches: a carried leg's clearance counted from the standing legs'
// commands where their joints stand off them under the load (the chassis is
// then lower, and the ground nearer the carried wheel, than the baselines
// say).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearSag,
	"Ramms.Level.Clear.ACarriedLegsClearanceIsCountedFromWhereTheJointsSag",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearSag::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	// The four legs it stands on have joints that stand 0.8 cm retracted under
	// the load: the chassis sits 0.8 cm lower than its commands say, and so
	// does the front pair over the ground. Parked 9 deg nose up, the front pair
	// on its stop and 12 cm clear by its baseline: 9.5 cm to lose by the
	// commands (8.01 deg), 8.7 by the joints (7.34 deg).
	double AppliedDeg[2] = { 0.0, 0.0 };
	double TrueClearCm[2] = { 0.0, 0.0 };
	for (int32 Pass = 0; Pass < 2; ++Pass)
	{
		FRig Rig(RaisedPairLegs(12.0, 0.0));
		Rig.SagCm[2] = Rig.SagCm[3] = Rig.SagCm[4] = Rig.SagCm[5] = 0.8;
		for (int32 Index = 0; Index < Rig.Legs.Num(); ++Index)
		{
			Rig.Legs[Index].MeasuredZ = Rig.Legs[Index].BaseZ + Rig.SagCm[Index];
		}
		Rig.Tuning.MaxCorrectionDeg = FVector2D(20.0, 20.0);
		Rig.GroundDeg = FVector2D(9.0, 0.0);
		FOutputs Out;
		for (int32 Index = 0; Index < 16 * 12; ++Index)
		{
			Rig.State.Clear.Tuning = AsItWas();
			Rig.State.Clear.Tuning.bSag = Pass == 1;
			Out = Rig.Step(Frame);
		}
		AppliedDeg[Pass] = Out.AppliedDeg.X;
		TrueClearCm[Pass] = Rig.ClearanceByCommands(0);
		if (Pass == 1)
		{
			TestTrue(TEXT("With the sag counted: said as being at reach, on a raised wheel's clearance"), Out.Status == EStatus::AtReach && Out.ReachLimit == EReachLimit::LiftedClearance);
		}
	}
	AddInfo(FString::Printf(TEXT("parked 9 deg nose up, the standing legs' joints 0.8 cm retracted under the load | by the commands: %.2f deg corrected, the front pair really %.2f cm clear | by the joints: %.2f deg, %.2f cm"), AppliedDeg[0], TrueClearCm[0],
		AppliedDeg[1], TrueClearCm[1]));
	TestNearlyEqual(TEXT("By the commands alone: 8.0 deg corrected"), AppliedDeg[0], FMath::RadiansToDegrees(FMath::Atan(9.5 / FrontArmCm)), 0.15);
	TestTrue(FString::Printf(TEXT("... which leaves the front pair under its least clearance (%.2f cm)"), TrueClearCm[0]), TrueClearCm[0] <= 2.5 - 0.6);
	TestNearlyEqual(TEXT("By the joints: 7.3 deg corrected"), AppliedDeg[1], FMath::RadiansToDegrees(FMath::Atan(8.7 / FrontArmCm)), 0.15);
	TestNearlyEqual(TEXT("... and the front pair really at its least clearance"), TrueClearCm[1], 2.5, 0.25);
	return true;
}

// Catches: a carried wheel on the ground left there (the correction that
// holds it down kept, the drive at full speed, a rest declared, nothing
// said), and what it took to lift it kept for good.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearBrakedLaw,
	"Ramms.Level.Clear.TheLawDoesNotTakeABrakedBodyForGround",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearBrakedLaw::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	// The law itself: braked hard, the base pitches onto a wheel it carries. While the ground's reading is not
	// believed for that (the body's transient), the load on that wheel is the body's too: nothing bears. Once the
	// reading is believed again and the wheel still bears, it does.
	FRig Rig(RaisedPairLegs(12.0, 0.3));
	Rig.Tuning.MaxCorrectionDeg = FVector2D(20.0, 20.0);
	Rig.GroundDeg = FVector2D(6.0, 0.0);
	Rig.In.SpeedCmS = 30.0;
	Rig.In.ForwardCmS = 30.0;
	Rig.In.bForwardKnown = true;
	Rig.In.AskedSpeedCmS = 30.0;
	Rig.In.bStick = true;
	const auto Switches = [&Rig]() {
		Rig.State.Clear.Tuning = AsItWas();
		Rig.State.Clear.Tuning.bBearing = true;
	};
	const auto Loads = [&Rig](double FrontLeft) {
		for (int32 Index = 0; Index < Rig.Legs.Num(); ++Index)
		{
			Rig.Legs[Index].LoadN = Index == 0 ? FrontLeft : (Index == 1 ? 0.0 : 500.0);
		}
	};
	Loads(0.0);
	FOutputs Out;
	for (int32 Index = 0; Index < 16 * 6; ++Index)
	{
		Switches();
		Out = Rig.Step(Frame);
	}
	TestTrue(TEXT("levelled on 6 deg, nothing bears"), Out.Status == EStatus::Levelling && !Out.bCarriedBears);
	TestTrue(TEXT("(the rule is on: a body's transient is not taken for ground)"), Rig.State.Clear.Tuning.BearMinTrust > 0.0);
	// 30 to 5 cm/s in a tick (400 cm/s^2): not believed at all, then an eighth more a tick.
	Rig.In.SpeedCmS = Rig.In.ForwardCmS = 5.0;
	Loads(300.0);
	int32 FirstSaid = -1;
	for (int32 Index = 0; Index < 16; ++Index)
	{
		Switches();
		Out = Rig.Step(Frame);
		if (FirstSaid < 0 && Out.bCarriedBears)
		{
			FirstSaid = Index;
		}
	}
	AddInfo(FString::Printf(TEXT("braked from 30 to 5 cm/s in a tick with 300 N on a carried wheel: said to bear on tick %d after it"), FirstSaid));
	TestTrue(FString::Printf(TEXT("While the body's transient lasts the wheel is not taken to bear (first said on tick %d)"), FirstSaid), FirstSaid >= 3);
	TestTrue(TEXT("... and once the reading is believed again, it is"), FirstSaid >= 0 && FirstSaid <= 8);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearBearingLaw,
	"Ramms.Level.Clear.TheLawGivesABearingWheelItsClearanceBack",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearBearingLaw::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	for (int32 Pass = 0; Pass < 2; ++Pass)
	{
		const bool	 bRule = Pass == 1;
		const TCHAR* Case = bRule ? TEXT("the rule on") : TEXT("the rule off");
		FRig		 Rig(RaisedPairLegs(12.0, 0.3));
		Rig.Tuning.MaxCorrectionDeg = FVector2D(20.0, 20.0);
		Rig.GroundDeg = FVector2D(6.0, 0.0);
		Rig.In.SpeedCmS = 30.0;
		Rig.In.ForwardCmS = 30.0;
		Rig.In.bForwardKnown = true;
		Rig.In.AskedSpeedCmS = 30.0;
		Rig.In.bStick = true;
		const auto Switches = [&Rig, bRule]() {
			Rig.State.Clear.Tuning = AsItWas();
			Rig.State.Clear.Tuning.bBearing = bRule;
		};
		const auto Loads = [&Rig](double FrontLeft) {
			for (int32 Index = 0; Index < Rig.Legs.Num(); ++Index)
			{
				Rig.Legs[Index].LoadN = Index == 0 ? FrontLeft : (Index == 1 ? 0.0 : 500.0);
			}
		};
		Loads(0.0);
		FOutputs Out;
		for (int32 Index = 0; Index < 16 * 6; ++Index)
		{
			Switches();
			Out = Rig.Step(Frame);
		}
		TestTrue(FString::Printf(TEXT("%s: levelled on 6 deg, inside reach, nothing said"), Case), Inclination(Rig.Attitude()) <= 0.3 && Out.Status == EStatus::Levelling && !Out.bCarriedBears && Out.SpeedScale >= 0.99);

		// The front left wheel is on the ground all the same (the model is wrong).
		Loads(300.0);
		double LeastScale = 1.0;
		bool   bSaid = false;
		// (The rig's drive answers the scale: a drive is led down, never asked
		// for much less than the speed there is.)
		const auto Drive = [&Rig](const FOutputs& Last) { Rig.In.SpeedCmS = Rig.In.ForwardCmS = 30.0 * Last.SpeedScale; };
		for (int32 Index = 0; Index < 16 * 2; ++Index)
		{
			Switches();
			Out = Rig.Step(Frame);
			Drive(Out);
			LeastScale = FMath::Min(LeastScale, Out.SpeedScale);
			bSaid = bSaid || Out.bCarriedBears;
		}
		AddInfo(FString::Printf(TEXT("%s | a carried wheel bearing 300 N for 2 s on 6 deg | corrected %.2f deg, base %.2f deg off, least scale %.2f, said %d, status %d (limit %d)"), Case, Out.AppliedDeg.X, Inclination(Rig.Attitude()), LeastScale, bSaid ? 1 : 0,
			static_cast<int32>(Out.Status), static_cast<int32>(Out.ReachLimit)));
		if (!bRule)
		{
			TestTrue(TEXT("The rule off: the wheel is left on the ground, the correction as it was"), Out.AppliedDeg.X >= 5.8 && !bSaid && LeastScale >= 0.99);
			continue;
		}
		TestTrue(TEXT("A carried wheel bears: said"), bSaid && Out.bCarriedBears);
		// 2 s at 4 cm/s, from the 2.71 cm the law's count had over: all of the
		// clearance its stance gave it. The correction is what its travel alone follows.
		TestTrue(FString::Printf(TEXT("... the correction given back (%.2f deg left)"), Out.AppliedDeg.X), Out.AppliedDeg.X <= 1.5);
		TestTrue(TEXT("... as a raised wheel's clearance, at reach"), (Out.Status == EStatus::AtReach || Out.Status == EStatus::PastReach) && Out.ReachLimit == EReachLimit::LiftedClearance);
		TestTrue(FString::Printf(TEXT("... the drive asked for its slowest (%.2f)"), LeastScale), LeastScale <= Rig.Tuning.MinSpeedScale + 0.01);

		// It comes clear, and the robot drives on: what was found is forgotten
		// with the distance, and the base comes back to level.
		Loads(0.0);
		double DrivenCm = 0.0;
		for (int32 Index = 0; Index < 16 * 90 && !(Inclination(Rig.Attitude()) <= 0.3 && Out.SpeedScale >= 0.99); ++Index)
		{
			Switches();
			Out = Rig.Step(Frame);
			Drive(Out);
			DrivenCm += Rig.In.SpeedCmS * Frame;
		}
		AddInfo(FString::Printf(TEXT("%s | clear again: level and at full speed %.0f cm on"), Case, DrivenCm));
		TestTrue(FString::Printf(TEXT("Clear again and driven on (%.0f cm): level again (%.2f deg off, %.2f corrected)"), DrivenCm, Inclination(Rig.Attitude()), Out.AppliedDeg.X), Inclination(Rig.Attitude()) <= 0.3 && !Out.bCarriedBears);
		TestTrue(FString::Printf(TEXT("... and the drive let go (%.2f)"), Out.SpeedScale), Out.SpeedScale >= 0.99);
	}

	// Standing at rest, levelled, nothing being written: a carried wheel that
	// comes to bear (the ground under it rises, something is pushed under it)
	// ends the rest, and is given its clearance back all the same.
	{
		FRig Rig(RaisedPairLegs(12.0, 0.3));
		Rig.Tuning.MaxCorrectionDeg = FVector2D(20.0, 20.0);
		Rig.GroundDeg = FVector2D(6.0, 0.0);
		for (int32 Index = 0; Index < Rig.Legs.Num(); ++Index)
		{
			Rig.Legs[Index].LoadN = Index < 2 ? 0.0 : 500.0;
		}
		FOutputs Out;
		for (int32 Index = 0; Index < 16 * 8; ++Index)
		{
			Out = Rig.Step(Frame);
		}
		TestTrue(TEXT("At rest on 6 deg: settled, nothing written"), Out.Status == EStatus::Settled && Out.bQuiet && !Out.bWrite);
		Rig.Legs[0].LoadN = 300.0;
		Out = Rig.Step(Frame);
		Out = Rig.Step(Frame);
		TestTrue(TEXT("A carried wheel comes to bear: the rest is over, and it is said"), !Out.bQuiet && Out.bWrite && Out.bCarriedBears);
		for (int32 Index = 0; Index < 16 * 2; ++Index)
		{
			Out = Rig.Step(Frame);
		}
		TestTrue(FString::Printf(TEXT("... and the correction is given back (%.2f deg left)"), Out.AppliedDeg.X), Out.AppliedDeg.X <= 1.5);
	}
	return true;
}

// Catches, on a made-up robot driven up a ramp its raised front wheels could
// not clear if it were levelled all the way: the ride height that never
// arrives (the stopped pair counted as moving), on the ramp itself.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearDryRunRamp,
	"Ramms.Level.Clear.DryRun.RaisedWheelsStayOffARampTheRideHeightIsRaisedFor",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearDryRunRamp::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	// The front pair 12 cm clear, 0.3 cm short of its stop, 3 cm/s. An 11 deg
	// ramp asks it 13.1 cm, it may lose 9.8: 3.3 cm of ride height, of 4 allowed.
	const DryRun::FRobot  Robot = RaisedFrontRobot(12.0, 0.3, 3.0);
	const DryRun::FGround Course = Ramp(11.0, 500.0);
	DryRun::FOptions	  Was = RunOptions(30.0, 560.0, AsItWas());
	Was.Tuning.RideHeightUpCm = 4.0;
	Was.Tuning.MaxCorrectionDeg = FVector2D(20.0, 20.0);
	DryRun::FOptions Now = Was;
	Now.Clear = FClearTuning();
	DryRun::FOptions OffOptions = Was;
	OffOptions.bEnabledAtStart = false;
	const DryRun::FResult Before = DryRun::Run(Robot, Course, Was);
	const DryRun::FResult After = DryRun::Run(Robot, Course, Now);
	const DryRun::FResult Off = DryRun::Run(Robot, Course, OffOptions);
	AddInfo(Figures(TEXT("an 11 deg ramp at 30 cm/s, 4 cm of ride height allowed, the assist off"), Off));
	AddInfo(Figures(TEXT("... on, as it was"), Before));
	AddInfo(Figures(TEXT("... on, now"), After));
	double MostRide[2] = { 0.0, 0.0 };
	double EndTilt[2] = { 0.0, 0.0 };
	for (int32 Which = 0; Which < 2; ++Which)
	{
		for (const DryRun::FSample& Sample : (Which == 0 ? Before : After).Trace)
		{
			MostRide[Which] = FMath::Max(MostRide[Which], Sample.Out.RideCm);
			if (Sample.TravelCm >= 450.0)
			{
				EndTilt[Which] = FMath::Max(EndTilt[Which], Inclination(Sample.TrueAttitudeDeg));
			}
		}
	}
	TestTrue(TEXT("Off: the raised wheels clear this ramp"), Off.CarriedTouchSeconds == 0.0 && Off.MinCarriedGapCm >= 2.0);
	TestTrue(FString::Printf(TEXT("As it was: the levelled robot sets its raised wheels down on the ramp (%.2f s on it)"), Before.CarriedTouchSeconds), Before.CarriedTouchSeconds >= 1.0);
	TestTrue(FString::Printf(TEXT("... while its allocation believes the chassis raised (%.2f cm)"), MostRide[0]), MostRide[0] >= 3.0);
	TestTrue(FString::Printf(TEXT("Now: never on the ground (%.2f s), %.2f cm over it at least"), After.CarriedTouchSeconds, After.MinCarriedGapCm), After.CarriedTouchSeconds == 0.0 && After.MinCarriedGapCm >= 1.5);
	TestTrue(FString::Printf(TEXT("Now: level on the ramp (%.2f deg off at most from 3 m up it)"), EndTilt[1]), EndTilt[1] <= 0.5);
	TestTrue(TEXT("Now: every pose a stable rest, no fault"), After.UnstableFrames == 0 && !After.bEverFaulted);
	return true;
}

// Catches, on a made-up robot whose raised front wheels clear the foot of a
// ramp by half a centimetre when it is NOT levelled: the levelled robot
// setting them down on the ramp's foot (the plane through the standing wheels
// taken for the ground ahead of them), on a slope its legs level in full once
// the whole robot is on it; and, with that rule off, a wheel that has come
// down left there for want of the load being acted on.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelClearDryRunFoot,
	"Ramms.Level.Clear.DryRun.TheFootOfARampIsNoWorseLevelledThanNot",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelClearDryRunFoot::RunTest(const FString& Parameters)
{
	using namespace RammsLevelClearTests;

	// The front pair 6 cm clear and on its stop. At the foot of 7 deg the
	// ground 45 cm ahead of the centre wheels is 5.5 cm up: not levelled, the
	// pair clears it by half a centimetre. Levelled, it may lose 3.5 cm to the
	// plane (2.97 deg), and has none to lose while the foot passes.
	const DryRun::FRobot  Robot = RaisedFrontRobot(6.0, 0.0, 3.0);
	const DryRun::FGround Course = Ramp(7.0, 400.0);
	for (const double Speed : { 20.0, 60.0 })
	{
		DryRun::FOptions Was = RunOptions(Speed, 420.0, AsItWas());
		Was.Tuning.MaxCorrectionDeg = FVector2D(20.0, 20.0);
		Was.bLegLoads = true;
		DryRun::FOptions OffOptions = Was;
		OffOptions.bEnabledAtStart = false;
		DryRun::FOptions Ahead = Was;
		Ahead.Clear.bRealMoves = true;
		Ahead.Clear.bAhead = true;
		DryRun::FOptions Bearing = Was;
		Bearing.Clear.bRealMoves = true;
		Bearing.Clear.bBearing = true;
		DryRun::FOptions All = Was;
		All.Clear = FClearTuning();
		const DryRun::FResult Off = DryRun::Run(Robot, Course, OffOptions);
		const DryRun::FResult Before = DryRun::Run(Robot, Course, Was);
		const DryRun::FResult WithAhead = DryRun::Run(Robot, Course, Ahead);
		const DryRun::FResult WithBearing = DryRun::Run(Robot, Course, Bearing);
		const DryRun::FResult Whole = DryRun::Run(Robot, Course, All);
		const FString		  Case = FString::Printf(TEXT("the foot of 7 deg at %.0f cm/s"), Speed);
		AddInfo(Figures(*(Case + TEXT(", the assist off")), Off));
		AddInfo(Figures(*(Case + TEXT(", on, as it was")), Before));
		AddInfo(Figures(*(Case + TEXT(", on, the ground ahead counted")), WithAhead));
		AddInfo(Figures(*(Case + TEXT(", on, a bearing wheel acted on (alone)")), WithBearing));
		AddInfo(Figures(*(Case + TEXT(", on, now")), Whole));

		TestTrue(*FString::Printf(TEXT("%s, off: the raised wheels clear the foot, just (%.2f cm)"), *Case, Off.MinCarriedGapCm), Off.CarriedTouchSeconds == 0.0 && Off.MinCarriedGapCm >= 0.3 && Off.MinCarriedGapCm <= 0.8);
		// (How far under the unlevelled robot's the clearance may come: what
		// the legs take off it in the first centimetres of a break, before any
		// turning of the plane can have been read.)
		const double FirstSignCm = 0.25;
		if (Speed <= 20.0)
		{
			// At a walk the legs keep the base level through the foot, and as
			// it was that sets the raised wheels down on it. (At speed the
			// legs lag the ground, and the lag is what kept them off.)
			TestTrue(*FString::Printf(TEXT("%s, as it was: levelled, they are set down on it (%.2f s)"), *Case, Before.CarriedTouchSeconds), Before.CarriedTouchSeconds >= 0.3);
			// A bearing wheel acted on, with nothing looking ahead: a touch, and no more.
			TestTrue(*FString::Printf(TEXT("%s, a bearing wheel acted on: said (%.2f s)"), *Case, WithBearing.CarriedBearsSaidSeconds), WithBearing.CarriedBearsSaidSeconds > 0.0);
			TestTrue(*FString::Printf(TEXT("%s, ... and on the ground for a touch only (%.2f s at a stretch; %.2f as it was)"), *Case, WithBearing.LongestCarriedTouchSeconds, Before.LongestCarriedTouchSeconds),
				WithBearing.LongestCarriedTouchSeconds <= 0.35 && WithBearing.LongestCarriedTouchSeconds <= 0.5 * Before.LongestCarriedTouchSeconds);
		}
		// The ground ahead counted: no worse than not levelled.
		TestTrue(*FString::Printf(TEXT("%s, the ground ahead counted: never on the ground (%.2f s)"), *Case, WithAhead.CarriedTouchSeconds), WithAhead.CarriedTouchSeconds == 0.0);
		TestTrue(*FString::Printf(TEXT("%s, ... and as clear of the foot as not levelled (%.2f cm, %.2f off)"), *Case, WithAhead.MinCarriedGapCm, Off.MinCarriedGapCm), WithAhead.MinCarriedGapCm >= Off.MinCarriedGapCm - FirstSignCm);
		// All of it: as the ground ahead alone, and on the slope the legs level what their reach allows.
		TestTrue(*FString::Printf(TEXT("%s, now: never on the ground (%.2f s), %.2f cm clear at least"), *Case, Whole.CarriedTouchSeconds, Whole.MinCarriedGapCm), Whole.CarriedTouchSeconds == 0.0 && Whole.MinCarriedGapCm >= Off.MinCarriedGapCm - FirstSignCm);
		TestTrue(*FString::Printf(TEXT("%s, now: nothing said of a wheel on the ground (%.2f s)"), *Case, Whole.CarriedBearsSaidSeconds), Whole.CarriedBearsSaidSeconds == 0.0);
		double OnSlopeDeg = 0.0;
		double OnSlopeCorrection = 0.0;
		for (const DryRun::FSample& Sample : Whole.Trace)
		{
			if (Sample.TravelCm >= 330.0)
			{
				OnSlopeDeg = FMath::Max(OnSlopeDeg, Inclination(Sample.TrueAttitudeDeg));
				OnSlopeCorrection = Sample.Out.AppliedDeg.X;
			}
		}
		// (2.97 of the 7 deg is what the pair's clearance allows on the steady slope.)
		TestTrue(*FString::Printf(TEXT("%s, now: on the slope the legs level what the raised wheels' clearance allows again (%.2f deg corrected, %.2f off)"), *Case, OnSlopeCorrection, OnSlopeDeg),
			OnSlopeCorrection >= 2.7 && OnSlopeDeg <= 7.0 - 2.7 + 0.3);
		TestTrue(*FString::Printf(TEXT("%s, now: every pose a stable rest, no fault"), *Case), Whole.UnstableFrames == 0 && !Whole.bEverFaulted);
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
