// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbLibrary.h"
#include "Curb/RammsCurbAssist.h"
#include "Misc/AutomationTest.h"
#include "RammsCurbNegotiationTypes.h"
#include "RammsDriveHandOver.h"
#include "RammsDriveMode.h"

#if WITH_DEV_AUTOMATION_TESTS

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbAssistWatchTest, "Ramms.Curb.Assist.Watch",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbAssistWatchTest::RunTest(const FString& Parameters)
{
	FRammsCurbAssist Assist;
	FRammsCurbStick	 Stick; // engage 0.25, release 0.15
	Assist.ScanIntervalSeconds = 0.1f;
	const double			AssistTick = 0.02;
	RammsCurb::FAssistWatch Watch;

	// Off: it never looks, however the stick is held.
	Assist.bEnabled = false;
	TestFalse(TEXT("off: no look"), Watch.Step(Assist, Stick, 1.0, AssistTick));

	// On: at rest, or forward under EngageFraction, no look; pushed forward, it looks at once, then every interval.
	Assist.bEnabled = true;
	TestFalse(TEXT("at rest: no look"), Watch.Step(Assist, Stick, 0.0, AssistTick));
	TestFalse(TEXT("forward 0.2: no look"), Watch.Step(Assist, Stick, 0.2, AssistTick));
	TestFalse(TEXT("pulled back: no look"), Watch.Step(Assist, Stick, -1.0, AssistTick));
	TestTrue(TEXT("forward: looks at once"), Watch.Step(Assist, Stick, 0.6, AssistTick));
	int32 Looks = 0;
	for (int32 i = 0; i < 50; ++i) // 1 s
	{
		Looks += Watch.Step(Assist, Stick, 0.6, AssistTick) ? 1 : 0;
	}
	TestTrue(FString::Printf(TEXT("about every 0.1 s (%d looks in 1 s)"), Looks), Looks >= 9 && Looks <= 11);

	// A crossing it began that finished: it looks again at once, the stick still forward.
	Watch.CrossingEnded(true);
	TestFalse(TEXT("finished: not waiting for a let-go"), Watch.IsWaitingForLetGo());
	TestTrue(TEXT("finished: looks again"), Watch.Step(Assist, Stick, 0.6, AssistTick));

	// One that did not finish: no look while the stick stays forward, nor while it is eased off but over the release
	// share; once let go, the next push forward looks.
	Watch.CrossingEnded(false);
	TestTrue(TEXT("unfinished: waits for a let-go"), Watch.IsWaitingForLetGo());
	for (int32 i = 0; i < 100; ++i)
	{
		if (Watch.Step(Assist, Stick, 1.0, AssistTick))
		{
			AddError(TEXT("looked with the stick held forward after an unfinished crossing"));
			break;
		}
	}
	TestFalse(TEXT("eased to 0.2: still waiting"), Watch.Step(Assist, Stick, 0.2, AssistTick));
	TestTrue(TEXT("eased to 0.2: still waiting (state)"), Watch.IsWaitingForLetGo());
	TestFalse(TEXT("let go: no look yet"), Watch.Step(Assist, Stick, 0.0, AssistTick));
	TestFalse(TEXT("let go: armed again"), Watch.IsWaitingForLetGo());
	TestTrue(TEXT("pushed again: looks"), Watch.Step(Assist, Stick, 0.6, AssistTick));

	// Switched off while waiting: switched on again, it is not waiting.
	Watch.CrossingEnded(false);
	Assist.bEnabled = false;
	Watch.Step(Assist, Stick, 1.0, AssistTick);
	Assist.bEnabled = true;
	TestTrue(TEXT("off and on: looks"), Watch.Step(Assist, Stick, 1.0, AssistTick));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbAssistControlTest, "Ramms.Curb.Assist.Control",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbAssistControlTest::RunTest(const FString& Parameters)
{
	const FRammsControlAxis Off = RammsCurb::MakeAssistControl(false, 3);
	const FRammsControlAxis On = RammsCurb::MakeAssistControl(true, 3);
	TestEqual(TEXT("id"), Off.Id, FName("curb.assist"));
	TestEqual(TEXT("group"), Off.Group, FName("Curb"));
	TestTrue(TEXT("a writable enum (a button on it steps it)"), Off.Kind == ERammsControlKind::Enum && !Off.bReadOnly);
	TestEqual(TEXT("two choices"), Off.EnumLabels.Num(), 2);
	TestEqual(TEXT("off shows 0"), Off.DefaultValue, 0.0f);
	TestEqual(TEXT("on shows 1"), On.DefaultValue, 1.0f);
	return true;
}

// Catches: the room curb assist starts a crossing on the move with not growing with the speed (run on for the next
// look, the take-over and the lag, then the braking distance, with the margin); a start that waits for the fixed reach
// while the robot is too fast to stop by then, or starts a slow robot further out than the reach; the look not reaching
// as far as the speed needs; and the speed a robot is slowed to for a step ahead (RAMMP Gen2) not coming down to the
// entry speed at the reach on a braking curve that allows for the lag -- driven down it, a robot that lags its command
// by that much and brakes as hard is there at the entry speed.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbAssistRoomTest, "Ramms.Curb.Assist.RoomFromTheSpeed",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbAssistRoomTest::RunTest(const FString& Parameters)
{
	using namespace RammsCurb;
	// From rest the margin alone; the run on and the braking distance add.
	TestEqual(TEXT("at rest: the margin"), AssistStopRoomCm(0.0f, 200.0f, 0.5f, 5.0f), 5.0f, 1e-4f);
	TestEqual(TEXT("100 cm/s, 0.5 s on, 200 cm/s^2: 50 + 25 + 5"), AssistStopRoomCm(100.0f, 200.0f, 0.5f, 5.0f), 80.0f, 1e-3f);
	TestEqual(TEXT("going backward needs no room"), AssistStopRoomCm(-50.0f, 200.0f, 0.5f, 5.0f), 5.0f, 1e-4f);
	TestTrue(TEXT("no deceleration: no real stop"), AssistStopRoomCm(10.0f, 0.0f, 0.0f, 0.0f) >= 49.9f);
	TestTrue(TEXT("faster needs more"), AssistStopRoomCm(120.0f, 212.0f, 0.475f, 5.0f) > AssistStopRoomCm(60.0f, 212.0f, 0.475f, 5.0f) + 30.0f);

	FRammsCurbAssist Assist; // reach 80
	TestTrue(TEXT("within the reach: started"), AssistStartsNow(Assist, 79.0f, 60.0f, 20.0f));
	TestFalse(TEXT("beyond the reach with room to spare: not yet"), AssistStartsNow(Assist, 120.0f, 100.0f, 90.0f));
	TestTrue(TEXT("beyond the reach, too fast to wait for it: started"), AssistStartsNow(Assist, 120.0f, 100.0f, 101.0f));
	TestEqual(TEXT("the look reaches as far as the assist does when slow"), AssistReachCm(Assist, 20.0f, 13.0f), 80.0f, 1e-4f);
	TestEqual(TEXT("...and as far as the speed needs when fast"), AssistReachCm(Assist, 100.0f, 13.0f), 113.0f, 1e-4f);

	// The entry cap: at and inside the reach, the entry speed; further out, a braking curve less the lag's run.
	TestEqual(TEXT("at the reach: the entry speed"), AssistEntryCapCmS(80.0f, 80.0f, 60.0f, 120.0f, 200.0f, 0.15f), 60.0f, 1e-3f);
	TestEqual(TEXT("inside it: the entry speed"), AssistEntryCapCmS(40.0f, 80.0f, 60.0f, 60.0f, 200.0f, 0.15f), 60.0f, 1e-3f);
	TestEqual(TEXT("further: sqrt(60^2 + 2 200 (130 - 80 - 0.15 100))"), AssistEntryCapCmS(130.0f, 80.0f, 60.0f, 100.0f, 200.0f, 0.15f), FMath::Sqrt(3600.0f + 400.0f * 35.0f), 1e-2f);
	// Driven down it from 150 cm/s: the robot follows the cap as a first-order lag of 0.15 s, braking no harder than
	// 200 cm/s^2; at the reach it goes no faster than the entry speed and half what the lag holds it over its command
	// while it brakes (200 x 0.15 / 2 = 15 cm/s), and it was slowed (from 150, not let run on).
	double		 X = 0.0, V = 150.0;
	const double Edge = 400.0, Lag = 0.15, Dt = 1.0 / 30.0;
	double		 AtReach = -1.0;
	for (int32 i = 0; i < 300 && AtReach < 0.0; ++i)
	{
		const double Ahead = Edge - X;
		if (Ahead <= 80.0)
		{
			AtReach = V;
			break;
		}
		const double Asked = FMath::Min(150.0, static_cast<double>(AssistEntryCapCmS(static_cast<float>(Ahead), 80.0f, 60.0f, static_cast<float>(V), 200.0f, static_cast<float>(Lag))));
		V += FMath::Clamp((Asked - V) * (1.0 - FMath::Exp(-Dt / Lag)), -200.0 * Dt, 200.0 * Dt);
		X += V * Dt;
	}
	TestTrue(FString::Printf(TEXT("slowed from 150: at the reach at %.1f cm/s (entry 60)"), AtReach), AtReach >= 0.0 && AtReach <= 75.0);

	// The speed that gets the chassis to a point no sooner than a time: with no lag, the distance over the time; with one,
	// the run on from a faster speed taken off, and rolling on at it, there just as the time runs out.
	TestEqual(TEXT("arrival, no lag: 60 cm in 2 s"), rammp::curb::arrival_speed(60.0f, 100.0f, 2.0f, 0.0f), 30.0f, 1e-3f);
	TestEqual(TEXT("arrival: there already"), rammp::curb::arrival_speed(0.0f, 10.0f, 1.0f, 0.25f), 0.0f, 1e-6f);
	TestEqual(TEXT("arrival: so fast it gets there sooner even stopped now"), rammp::curb::arrival_speed(20.0f, 120.0f, 2.0f, 0.25f), 0.0f, 1e-6f);
	{
		const double K = 0.25 * (1.0 - FMath::Exp(-8.0));
		TestEqual(TEXT("arrival from 100 cm/s, 0.25 s lag: (60 - 100 k) / (2 - k)"), rammp::curb::arrival_speed(60.0f, 100.0f, 2.0f, 0.25f), static_cast<float>((60.0 - 100.0 * K) / (2.0 - K)), 1e-2f);
	}
	for (const double From : { 100.0, 20.0 })
	{
		// Held at it from now, the lagging chassis gets 60 cm on in 2 s, not before.
		const float	 C = rammp::curb::arrival_speed(60.0f, static_cast<float>(From), 2.0f, 0.25f);
		double		 X2 = 0.0, V2 = From, T2 = 0.0;
		const double Step = 1.0 / 1000.0;
		while (X2 < 60.0 && T2 < 10.0)
		{
			V2 += (C - V2) * (1.0 - FMath::Exp(-Step / 0.25));
			X2 += V2 * Step;
			T2 += Step;
		}
		TestTrue(FString::Printf(TEXT("arrival from %.0f cm/s: held at %.1f cm/s it gets there at %.3f s (2 s asked)"), From, C, T2), FMath::Abs(T2 - 2.0) < 0.01);
	}
	// ...and braking no harder than 212 cm/s^2: a big slowdown runs on further than the lag alone says. Held at it, the
	// chassis braked at most that hard gets there no sooner than asked (and not much later).
	TestEqual(TEXT("arrival from 150 cm/s braked at most 212: 56 cm is too short to take 3 s"), rammp::curb::arrival_speed(56.0f, 150.0f, 3.0f, 0.25f, 212.0f), 0.0f, 1e-6f);
	for (const double From : { 90.0, 120.0, 40.0 })
	{
		const float	 Lagged = rammp::curb::arrival_speed(56.0f, static_cast<float>(From), 3.0f, 0.25f);
		const float	 C = rammp::curb::arrival_speed(56.0f, static_cast<float>(From), 3.0f, 0.25f, 212.0f);
		double		 X2 = 0.0, V2 = From, T2 = 0.0;
		const double Step = 1.0 / 1000.0;
		while (X2 < 56.0 && T2 < 10.0)
		{
			V2 += FMath::Clamp((C - V2) * (1.0 - FMath::Exp(-Step / 0.25)), -212.0 * Step, 212.0 * Step);
			X2 += V2 * Step;
			T2 += Step;
		}
		TestTrue(FString::Printf(TEXT("arrival from %.0f cm/s braked at most 212: held at %.1f cm/s (%.1f by the lag alone) it gets there at %.3f s (3 s asked)"), From, C, Lagged, T2),
			C <= Lagged + 1e-3f && T2 >= 3.0 - 0.01 && T2 <= 3.5);
	}
	TestEqual(TEXT("arrival: too fast to get there no sooner even braked at once"), rammp::curb::arrival_speed(30.0f, 150.0f, 2.0f, 0.25f, 212.0f), 0.0f, 1e-6f);
	return true;
}

namespace
{
	/**
	 * A robot on made-up ground under a drive mode that does as it is asked at once, and brakes at Decel: held back as the
	 * real ones are (RammsDrive::FDriveHold). Its front wheels are 25 cm ahead of where it turns about and its rear ones 60
	 * behind, 50 cm apart, 10 cm in radius.
	 */
	struct FAssistTestDrive : public IRammsDriveMode
	{
		bool				   bCan = true;
		float				   Top = 100.0f;
		double				   Decel = 200.0;
		FVector				   Stick = FVector::ZeroVector; // forward, turning right, sliding right
		RammsDrive::FDriveHold Hold;
		RammsDrive::FSpeedScaleRequests Slower;
		double				   Clock = 0.0;
		double				   Speed = 0.0;
		double				   Slide = 0.0;
		double				   Turn = 0.0;
		FVector2D			   At = FVector2D::ZeroVector;
		double				   Yaw = 0.0;

		virtual FName GetDriveModeId() const override { return FName(TEXT("made_up")); }
		virtual FText GetDriveModeDisplayName() const override { return FText::GetEmpty(); }
		virtual bool  IsDriveModeActive() const override { return true; }
		virtual void  SetDriveModeActive(bool) override {}
		virtual bool  CanHoldBack() const override { return bCan; }
		virtual bool  HoldBack(FName Requester, ERammsDriveWays Ways, float HoldSeconds) override
		{
			Hold.Set(Requester, Ways, bCan ? HoldSeconds : 0.0f, Clock);
			return bCan;
		}
		virtual void  SetDriveSpeedScale(FName Requester, float Scale01, float HoldSeconds) override { Slower.Set(Requester, Scale01, HoldSeconds, Clock); }
		virtual float GetAskedSpeedCmS() const override { return static_cast<float>(FMath::Abs(Stick.X)) * Top; }

		FVector2D Heading() const { return FVector2D(FMath::Cos(Yaw), FMath::Sin(Yaw)); }
		FVector2D Wheel(int32 Index) const
		{
			const double Along = Index < 2 ? 25.0 : -60.0, Across = Index % 2 == 0 ? -25.0 : 25.0;
			return At + Heading() * Along + FVector2D(-Heading().Y, Heading().X) * Across;
		}

		void Go(double Dt)
		{
			const FVector To = Hold.Step(FVector(Stick.X, Stick.Z, Stick.Y), Speed, Clock);
			const double  Forward = To.X * Top * Slower.Get(Clock);
			Speed = Speed > 0.0 && Forward < Speed ? FMath::Max(Forward, Speed - Decel * Dt)
				: Speed < 0.0 && Forward > Speed   ? FMath::Min(Forward, Speed + Decel * Dt)
												   : Forward;
			Slide = To.Y * 50.0;
			Turn = To.Z * 1.0;
			Yaw += Turn * Dt;
			At += (Heading() * Speed + FVector2D(-Heading().Y, Heading().X) * Slide) * Dt;
		}
	};

	/** That robot driven by a rider with curb assist on, towards a step: and the controller's part in it, to look when it is
	 *  asked to (rammp::curb::step_in_way on the made-up ground). */
	struct FAssistRide
	{
		FRammsCurbAssist	   Assist;
		FRammsCurbStick		   Stick;
		FAssistTestDrive	   Drive;
		RammsCurb::FAssistStop Stop;
		RammsCurb::FAssistStop Behind{ true };
		/** The ground is Height higher (or lower) from a line through EdgeAt on, whose way across is AcrossDeg round; and as high
		 *  as BlockHeight over a square about BlockAt, BlockHalf to each side. */
		FVector2D				EdgeAt = FVector2D(325.0, 0.0);
		double					AcrossDeg = 0.0;
		double					Height = -25.0;
		FVector2D				BlockAt = FVector2D::ZeroVector;
		double					BlockHalf = 10.0;
		double					BlockHeight = 0.0;
		RammsCurb::EAssistFound Says = RammsCurb::EAssistFound::Refused;
		bool					bWatchLooks = true;
		bool					bSaysHowFarOff = false;
		/** The drive ticks before the controller, not after it. */
		bool   bDriveFirst = false;
		double Dt = 1.0 / 60.0;
		/** What the controller makes of how it brakes (cm/s^2). */
		double DecelSaid = 200.0;
		int32  Looks = 0;
		/** The nearest that a wheel's centre has been to the edge, short of it (cm; below 0: past it). */
		double Least = 1.0e6;

		FAssistRide() { Assist.bEnabled = true; }

		FVector2D Across() const { return FVector2D(FMath::Cos(FMath::DegreesToRadians(AcrossDeg)), FMath::Sin(FMath::DegreesToRadians(AcrossDeg))); }
		/** How far the nearest wheel's centre is short of the edge (cm), and the furthest one. */
		double Short() const { return FMath::Min(FMath::Min(ShortOf(0), ShortOf(1)), FMath::Min(ShortOf(2), ShortOf(3))); }
		double Last() const { return FMath::Max(FMath::Max(ShortOf(0), ShortOf(1)), FMath::Max(ShortOf(2), ShortOf(3))); }
		double ShortOf(int32 Index) const { return FVector2D::DotProduct(EdgeAt - Drive.Wheel(Index), Across()); }
		bool   Ground(const rammp::Vec2d& P, double& Z) const
		{
			const FVector2D At = RammsCurb::FromLib(P);
			const bool		bOnBlock = BlockHeight != 0.0 && FMath::Abs(At.X - BlockAt.X) < BlockHalf && FMath::Abs(At.Y - BlockAt.Y) < BlockHalf;
			Z = bOnBlock ? BlockHeight : FVector2D::DotProduct(At - EdgeAt, Across()) >= 0.0 ? Height
																							 : 0.0;
			return true;
		}
		template <typename FLook>
		void LookFor(float RangeCm, const RammsCurb::FCurbEdge* Before, bool bBehind, const FLook& To) const
		{
			rammp::curb::StepInWayInput In;
			In.origin = RammsCurb::ToLib(Drive.At);
			In.heading = RammsCurb::ToLib(bBehind ? -Drive.Heading() : Drive.Heading());
			for (int32 Index = 0; Index < 4; ++Index)
			{
				rammp::curb::TerrainWheel W;
				W.centre = RammsCurb::ToLib(FVector(Drive.Wheel(Index), 10.0));
				W.front = Index < 2;
				In.wheels.push_back(W);
			}
			RammsCurb::SetWayInput(In, Assist, RangeCm, Before);
			To(In, [this](const rammp::Vec2d& P, double& Z) { return Ground(P, Z); });
		}
		rammp::curb::StepInWay Look(float RangeCm, double Turn, double Slide, const RammsCurb::FCurbEdge* Before, bool bDropsOnly = false, bool bBehind = false) const
		{
			rammp::curb::StepInWay Out;
			LookFor(RangeCm, Before, bBehind, [&](rammp::curb::StepInWayInput& In, const auto& Surface) {
				In.drops_only = bDropsOnly;
				Out = Turn == 0.0 && Slide == 0.0 ? rammp::curb::step_in_way(In, Surface)
												  : rammp::curb::step_beside(In, In.origin, Turn, rammp::Vec2d(-Drive.Heading().Y * Slide, Drive.Heading().X * Slide), Surface);
			});
			return Out;
		}
		double Over(float RangeCm, bool bBehind) const
		{
			double Out = 0.0;
			LookFor(RangeCm, nullptr, bBehind, [&Out](const rammp::curb::StepInWayInput& In, const auto& Surface) { Out = rammp::curb::way_over(In, Surface); });
			return Out;
		}
		void Tick(const FVector& Held)
		{
			Drive.Clock += Dt;
			Drive.Stick = Held;
			if (bDriveFirst)
			{
				Drive.Go(Dt);
			}
			RammsCurb::FAssistStop::FTick T;
			T.Dt = T.Frame = Dt;
			T.Clock = Drive.Clock;
			T.Forward = Held.X;
			T.Turn = Held.Y;
			T.Slide = Held.Z;
			T.At = Drive.At;
			T.Heading = Drive.Heading();
			RammsCurb::FAssistBrakes Brakes;
			Brakes.DecelCmS2 = DecelSaid;
			Brakes.LagSeconds = 2.0 * Dt;
			Brakes.LengthCm = 85.0;
			Behind.StepBehind(
				Assist, Stick, T, Behind.WantsTicks(T) ? &Drive : nullptr, [&]() { return Brakes; }, [this](float RangeCm) { return Look(RangeCm, 0.0, 0.0, nullptr, false, true); },
				[this](float RangeCm) { return Over(RangeCm, true); });
			T.Behind = &Behind;
			// (Not followed while it stands and is left alone: as the controllers have it.)
			FAssistTestDrive* const Mode = Stop.WantsTicks(T) ? &Drive : nullptr;
			const bool				bLook = Stop.Step(Assist, Stick, T, Mode);
			if (Stop.WantsWayOver())
			{
				Stop.SetWayOver(Over(RammsCurb::FAssistStop::WayOverRangeCm, false));
			}
			Stop.LookBeside(Assist, T, Brakes, Mode, [this](float ReachCm, double Turn, double Slide, bool bDropsOnly) { return Look(ReachCm, Turn, Slide, nullptr, bDropsOnly); });
			if (bLook)
			{
				++Looks;
				const float					  Reach = Stop.BeginLook(Assist, Brakes);
				const RammsCurb::EAssistFound Found = bWatchLooks ? Says : RammsCurb::EAssistFound::NotAsked;
				const RammsCurb::FCurbEdge	  Edge{ EdgeAt, Across() };
				const double				  Off = AcrossDeg - FMath::RadiansToDegrees(Drive.Yaw);
				Stop.Found(Found, bSaysHowFarOff ? FString::Printf(TEXT("the curb is %.0f deg off square"), Off) : FString(TEXT("it is too high")), false, Assist, [&]() { return Look(Reach, 0.0, 0.0, Found == RammsCurb::EAssistFound::Clear ? &Edge : nullptr); });
			}
			if (!bDriveFirst)
			{
				Drive.Go(Dt);
			}
			Least = FMath::Min(Least, Short());
		}
		void For(double Seconds, double Forward, double Turn = 0.0, double Slide = 0.0)
		{
			for (int32 i = FMath::RoundToInt(Seconds / Dt); i > 0; --i)
			{
				Tick(FVector(Forward, Turn, Slide));
			}
		}
		FString Words() const { return RammsCurb::FAssistStop::Words(Assist, &Stop, &Behind); }
	};
} // namespace

// Catches: a robot not stopped short of a curb that is not crossed, or stopped further off than it needs; one that says
// nothing of why; a way on that is not slow, or does not end, or ends with the robot still on the edge; a mode that cannot be
// held back said to be stopped; and anything asked of the drive once nothing is the matter, with the switch off, or while the
// rider does not drive.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbAssistStopTest, "Ramms.Curb.Assist.StopsShortOfWhatIsNotCrossed",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbAssistStopTest::RunTest(const FString& Parameters)
{
	using namespace RammsCurb;
	{
		FAssistRide R;
		R.For(1.0, 1.0);
		TestTrue(TEXT("a metre on: not yet"), !R.Stop.IsStopped() && !R.Drive.Hold.IsHolding() && R.Words().IsEmpty());
		R.For(10.0, 1.0);
		const double Short = R.Short() - 10.0;
		TestTrue(FString::Printf(TEXT("stopped %.1f cm short of it (15 asked)"), Short), R.Stop.IsStopped() && R.Drive.Speed == 0.0 && Short >= 14.0 && Short <= 30.0);
		TestTrue(TEXT("...says for what, why, and how to go on: ") + R.Words(),
			R.Words().StartsWith(TEXT("Stopped short of a 25 cm step down: it is too high.")) && R.Words().Contains(TEXT("though it may tip over, let go")) && R.Words().Contains(TEXT("for 1 s")));
		FString News;
		TestTrue(TEXT("...and the log: ") + News, R.Stop.TakeNews(News) && News.Contains(TEXT("too high")));
		TestFalse(TEXT("...once"), R.Stop.TakeNews(News));
		const FVector2D At = R.Drive.At;
		R.For(0.4, 0.0);
		R.For(0.6, 1.0);
		R.For(0.4, 0.0);
		TestTrue(TEXT("a tap: it stays"), R.Stop.IsStopped() && R.Drive.At == At);
		R.For(1.2, 1.0);
		TestTrue(TEXT("held for a second: on, slowly"), R.Stop.IsDrivingOn() && R.Drive.At.X > At.X && R.Drive.Speed > 39.0 && R.Drive.Speed < 41.0);
		TestTrue(TEXT("...and says so: ") + R.Words(), R.Words().StartsWith(TEXT("Driving on over a 25 cm step down, as asked")));
		R.Stop.TakeNews(News);
		for (int32 i = 0; i < 1200 && R.Stop.IsDrivingOn(); ++i)
		{
			R.Tick(FVector(1.0, 0.0, 0.0));
		}
		TestTrue(FString::Printf(TEXT("until all of it is over: its rear wheels %.0f cm past it (20)"), -R.Last()), FMath::Abs(R.Last() + 20.0) < 3.0);
		R.For(1.0, 1.0);
		TestTrue(TEXT("...at the stick's speed again"), !R.Stop.IsStopped() && R.Drive.Speed == 100.0 && R.Words().IsEmpty());
		TestFalse(TEXT("...and not stopped for what is behind it: ") + News, R.Stop.TakeNews(News));
	}
	for (const double AcrossDeg : { 45.0, -60.0 })
	{
		// Met at an angle, its far side is over long after the near one.
		FAssistRide R;
		R.AcrossDeg = AcrossDeg;
		R.For(10.0, 1.0);
		TestTrue(TEXT("stopped at an angle, and driven on"), R.Stop.IsStopped() && R.Stop.DriveOn());
		for (int32 i = 0; i < 1200 && R.Stop.IsDrivingOn(); ++i)
		{
			R.Tick(FVector(1.0, 0.0, 0.0));
		}
		TestTrue(FString::Printf(TEXT("%.0f deg off square: until its last wheel is over, %.0f cm past it"), AcrossDeg, -R.Last()), R.Last() < -5.0 && R.Last() > -25.0);
		R.For(1.0, 1.0);
		TestTrue(TEXT("...and not stopped again on the edge"), !R.Stop.IsStopped() && R.Drive.Speed == 100.0);
	}
	{
		FAssistRide R;
		R.For(10.0, 1.0);
		const double X = R.Drive.At.X;
		TestTrue(TEXT("curb.override: on"), R.Stop.IsStopped() && R.Stop.DriveOn());
		TestFalse(TEXT("...not twice"), R.Stop.DriveOn());
		R.Assist.OverrideSpeedCmS = 0.0f;
		R.For(0.2, 1.0);
		TestTrue(TEXT("...as fast as asked, where that is set"), R.Drive.At.X > X && R.Drive.Speed == 100.0);
		TestFalse(TEXT("nothing stopped: nothing to drive on over"), FAssistRide().Stop.DriveOn());
		// Pressed before the robot was ever held back: no faster for that.
		FAssistRide			   Soon;
		rammp::curb::StepInWay Step;
		Step.found = true;
		Step.ahead_cm = 40.0f;
		Soon.Stop.Refused(Step, TEXT("it is too high"));
		TestTrue(TEXT("stopped, and driven on at once"), Soon.Stop.DriveOn());
		Soon.For(0.5, 1.0);
		TestTrue(FString::Printf(TEXT("...at %.0f cm/s"), Soon.Drive.Speed), Soon.Stop.IsDrivingOn() && Soon.Drive.Speed > 39.0 && Soon.Drive.Speed < 41.0);
	}
	{
		// Creeping up to it, with the stick too little forward for the watch to look: stopped all the same.
		FAssistRide R;
		R.bWatchLooks = false;
		R.For(30.0, 0.2);
		TestTrue(TEXT("creeping: stopped, and why: ") + R.Words(), R.Stop.IsStopped() && R.Short() > 24.0 && R.Words().Contains(TEXT("further forward")));
		// Pushed further, it is one that is crossed: let go.
		R.bWatchLooks = true;
		R.Says = EAssistFound::Clear;
		R.For(0.2, 1.0);
		TestFalse(TEXT("one to cross after all: let go"), R.Stop.IsStopped());
	}
	{
		FAssistRide R;
		R.Drive.bCan = false;
		R.For(10.0, 1.0);
		TestTrue(TEXT("a mode that cannot be held back: not said to be stopped"), !R.Stop.IsStopped() && R.Words().IsEmpty() && R.Short() < 0.0);
		FAssistRide Off;
		Off.Assist.bStopAtRefused = false;
		Off.For(10.0, 1.0);
		TestTrue(TEXT("switched off: driven on, unasked"), !Off.Stop.IsStopped() && Off.Looks == 0 && Off.Short() < 0.0);
		FAssistRide Later;
		Later.For(10.0, 1.0);
		Later.Assist.bEnabled = false;
		Later.For(1.0, 1.0);
		TestTrue(TEXT("curb assist switched off while it stands: let go"), !Later.Stop.IsStopped() && Later.Drive.Speed == 100.0);
	}
	{
		// A block in the way of a curb that is to be crossed; and the curb itself is none.
		FAssistRide R;
		R.Says = EAssistFound::Clear;
		R.BlockAt = FVector2D(200.0, -25.0);
		R.BlockHeight = 18.0;
		R.For(10.0, 1.0);
		TestTrue(TEXT("a block before a curb to cross: stopped for it: ") + R.Words(),
			R.Stop.IsStopped() && R.Drive.Wheel(0).X + 10.0 < 190.0 - 14.0 && R.Words().StartsWith(TEXT("Stopped short of a 18 cm step up: it is in the way of the curb ahead")));
		FAssistRide Clear;
		Clear.Says = EAssistFound::Clear;
		Clear.For(2.9, 1.0);
		TestTrue(TEXT("nothing in the way of it: on to it"), !Clear.Stop.IsStopped() && Clear.Drive.Speed == 100.0);
		// Somebody steps in between: what it is stopped for is there still.
		FAssistRide Hidden;
		Hidden.For(10.0, 1.0);
		Hidden.BlockHalf = 40.0;
		Hidden.BlockAt = Hidden.Drive.At + FVector2D(25.0 + 12.0 + 40.0, 0.0);
		Hidden.BlockHeight = 150.0;
		const FVector2D Stood = Hidden.Drive.At;
		Hidden.For(1.0, 1.0);
		TestTrue(TEXT("somebody stands before it: it stays stopped"), Hidden.Stop.IsStopped() && Hidden.Drive.At == Stood);
	}
	const FRammsControlAxis Go = MakeOverrideControl(2);
	TestTrue(TEXT("curb.override: a button"), Go.Id == FName("curb.override") && Go.Group == FName("Curb") && Go.Kind == ERammsControlKind::Action);
	return true;
}

// Catches: a robot that drives on over a curb it was stopped for though nobody asked it to: a stick that drops out for a
// moment, as it brakes or stopped, or that wavers; one turned aside and pushed forward again; one backed off and brought on
// again. A stop forgotten because the stick touched its middle at speed, or that lapses between long frames; and a word to
// drive on that outlives the simulation being set back, or the robot being put elsewhere.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbAssistStaysTest, "Ramms.Curb.Assist.StaysStoppedUntilAskedToDriveOn",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbAssistStaysTest::RunTest(const FString& Parameters)
{
	using namespace RammsCurb;
	for (const double Out : { 1.0 / 60.0, 0.1, 0.2 })
	{
		for (double At = 2.0; At < 6.0; At += 0.35)
		{
			FAssistRide R;
			R.For(At, 1.0);
			R.For(Out, 0.0);
			R.For(8.0, 1.0);
			TestTrue(FString::Printf(TEXT("the stick dropped out for %.2f s at %.2f s: stopped still, never nearer than %.1f cm"), Out, At, R.Least), R.Stop.IsStopped() && R.Least > 22.0);
		}
	}
	{
		// The stick at its middle for a tick at full speed, when the step is as near as it brakes from.
		for (double At = 2.3; At < 3.0; At += 0.05)
		{
			FAssistRide R;
			R.For(At, 1.0);
			R.For(R.Dt, 0.0);
			R.For(6.0, 1.0);
			TestTrue(FString::Printf(TEXT("through the middle at %.2f s: %.1f cm short at the least"), At, R.Least), R.Stop.IsStopped() && R.Least > 22.0);
		}
	}
	{
		FAssistRide R;
		R.For(6.0, 1.0);
		R.For(0.6, 0.6, 0.8);
		R.For(4.0, 1.0);
		TestTrue(FString::Printf(TEXT("turned %.0f deg aside and pushed forward: another try at it, and stopped"), FMath::RadiansToDegrees(R.Drive.Yaw)), R.Stop.IsStopped() && R.Least > 20.0);
		R.For(0.5, 0.0);
		R.For(1.3, 1.0);
		TestTrue(TEXT("let go and held from there: on"), R.Stop.IsDrivingOn());
	}
	{
		FAssistRide R;
		R.For(6.0, 1.0);
		R.For(0.4, -0.5);
		TestTrue(TEXT("backed off: let go"), !R.Stop.IsStopped() && !R.Drive.Hold.IsHolding());
		R.For(0.1, -1.0);
		TestTrue(FString::Printf(TEXT("...as fast as asked (%.0f cm/s), and nothing said of going up to it: "), R.Drive.Speed) + R.Words(), R.Drive.Slower.Get(R.Drive.Clock) == 1.0f && R.Words().IsEmpty());
		R.Drive.At.X += 10.0;
		const int32 Looks = R.Looks;
		R.For(0.1, -0.5);
		TestEqual(TEXT("backing: no looks"), R.Looks, Looks);
		R.For(0.5, 0.0);
		double Fastest = 0.0;
		bool   bSaidSlowly = false;
		for (int32 i = 0; i < 360; ++i)
		{
			R.Tick(FVector(1.0, 0.0, 0.0));
			Fastest = FMath::Max(Fastest, R.Drive.Speed);
			bSaidSlowly = bSaidSlowly || R.Words().StartsWith(TEXT("Going up to"));
		}
		TestTrue(FString::Printf(TEXT("...and brought on again: stopped again, never nearer than %.1f cm"), R.Least), R.Stop.IsStopped() && R.Least > 22.0 && R.Short() < 45.0);
		TestTrue(FString::Printf(TEXT("...slowly (%.0f cm/s), and says so"), Fastest), bSaidSlowly && Fastest < 90.0);
	}
	{
		// Turned with the stick still forward, the reason is that of where it looks now; standing still, it does not waver.
		FAssistRide R;
		R.AcrossDeg = 30.0;
		R.bSaysHowFarOff = true;
		R.For(8.0, 0.6);
		const FString First = R.Words();
		TestTrue(TEXT("says how far off square: ") + First, First.Contains(TEXT("30 deg off")));
		R.For(0.3, 0.6, 0.7);
		R.For(0.3, 0.6);
		TestTrue(TEXT("...and turned, how far now: ") + R.Words(), R.Stop.IsStopped() && R.Words().Contains(FString::Printf(TEXT("%.0f deg off"), 30.0 - FMath::RadiansToDegrees(R.Drive.Yaw))));
	}
	{
		// It brakes three times as hard as it is reckoned to: a long way off, and then let closer.
		FAssistRide R;
		R.Drive.Decel = 600.0;
		R.DecelSaid = 80.0;
		R.For(20.0, 1.0);
		TestTrue(FString::Printf(TEXT("stopped too far off at first: let closer, to %.1f cm"), R.Short()), R.Stop.IsStopped() && R.Short() > 24.0 && R.Short() < 46.0);
	}
	for (const bool bDriveFirst : { false, true })
	{
		for (const double Dt : { 1.0 / 240.0, 1.0 / 10.0, 0.3 })
		{
			FAssistRide R;
			R.Dt = Dt;
			R.bDriveFirst = bDriveFirst;
			R.EdgeAt.X = 625.0;
			R.For(18.0, 1.0);
			const double Short = R.Short();
			R.For(6.0, 1.0);
			TestTrue(FString::Printf(TEXT("ticks of %.3f s, the drive %s: stopped %.1f cm short, and stays"), Dt, bDriveFirst ? TEXT("first") : TEXT("after"), Short),
				R.Stop.IsStopped() && R.Least > 10.0 && R.Short() == Short);
		}
	}
	{
		FAssistRide R;
		R.For(6.0, 1.0);
		TestTrue(TEXT("driven on"), R.Stop.DriveOn());
		R.For(0.1, 1.0);
		R.Drive = FAssistTestDrive(); // (its clock too)
		R.Least = 1.0e6;
		R.For(8.0, 1.0);
		TestTrue(FString::Printf(TEXT("the simulation set back: stopped as the first time, %.1f cm short"), R.Least), R.Stop.IsStopped() && R.Least > 22.0);
		TestTrue(TEXT("driven on again"), R.Stop.DriveOn());
		R.For(0.1, 1.0);
		R.Drive.Clock = 0.0;
		R.For(6.0, 0.3);
		TestTrue(FString::Printf(TEXT("set back to hardly any way off: stopped, %.1f cm short"), R.Least), R.Stop.IsStopped() && R.Least > 12.0);
		TestTrue(TEXT("and on once more"), R.Stop.DriveOn());
		R.For(0.1, 1.0);
		R.Drive.At.X -= 250.0;
		R.Least = 1.0e6;
		R.For(8.0, 1.0);
		TestTrue(FString::Printf(TEXT("put elsewhere: stopped as the first time, %.1f cm short"), R.Least), R.Stop.IsStopped() && R.Least > 22.0);
	}
	return true;
}

// Catches: a wheel that goes over the edge as the robot, stopped short of it, turns on the spot or slides; and one held that
// could go: turned the other way, or backed away first.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbAssistBesideTest, "Ramms.Curb.Assist.HeldFromTurningAWheelOver",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbAssistBesideTest::RunTest(const FString& Parameters)
{
	using namespace RammsCurb;
	for (const double AcrossDeg : { -70.0, -55.0, -40.0, 0.0, 40.0, 55.0, 70.0 })
	{
		for (const double Turn : { -1.0, -0.4, 0.4, 1.0 })
		{
			FAssistRide R;
			R.AcrossDeg = AcrossDeg;
			R.For(8.0, 0.6);
			TestTrue(FString::Printf(TEXT("the edge %.0f deg round: stopped %.1f cm short"), AcrossDeg, R.Short()), R.Stop.IsStopped() && R.Least > 10.0);
			const bool bTowards = Turn * AcrossDeg > 0.0;
			R.For(0.5, 0.0);
			R.For(10.0, 0.0, Turn);
			TestTrue(FString::Printf(TEXT("the edge %.0f deg round, turned at %.1f to %.0f deg: %.1f cm short at the least"), AcrossDeg, Turn, FMath::RadiansToDegrees(R.Drive.Yaw), R.Least), R.Least > 6.0);
			if (bTowards && FMath::Abs(AcrossDeg) >= 55.0)
			{
				TestTrue(TEXT("...held, and says so: ") + R.Words(), R.Drive.Turn == 0.0 && R.Words().Contains(TEXT("a wheel goes over it")));
				const double Yaw = R.Drive.Yaw;
				R.For(0.5, 0.0, -Turn);
				TestTrue(TEXT("...the other way it turns"), FMath::Abs(R.Drive.Yaw - Yaw) > 0.1);
			}
		}
	}
	// Backed away from it as it is told to, and then turned: the same.
	for (const double AcrossDeg : { -70.0, -40.0, 0.0, 40.0, 70.0 })
	{
		for (const double Turn : { -1.0, 1.0 })
		{
			FAssistRide R;
			R.AcrossDeg = AcrossDeg;
			R.For(8.0, 0.6);
			for (int32 i = 0; i < 120 && R.Stop.IsStopped(); ++i)
			{
				R.Tick(FVector(-0.3, 0.0, 0.0));
			}
			TestFalse(TEXT("backed away: no longer stopped"), R.Stop.IsStopped());
			R.For(2.0, 0.0);
			R.For(8.0, 0.0, Turn);
			TestTrue(FString::Printf(TEXT("backed away from an edge %.0f deg round and turned at %.0f to %.0f deg: %.1f cm short at the least"), AcrossDeg, Turn, FMath::RadiansToDegrees(R.Drive.Yaw), R.Least), R.Least > 3.0 && FMath::Abs(R.Drive.Yaw) > 0.3); // (its tyre 3 cm less)
			if (R.Drive.Turn == 0.0)
			{
				TestTrue(TEXT("...held, and says so: ") + R.Words(), R.Words().Contains(TEXT("a wheel goes over")));
			}
			R.For(3.0, 0.0);
			R.Drive.At -= R.Across() * 40.0;
			const double Yaw = R.Drive.Yaw;
			R.For(0.5, 0.0, Turn);
			TestTrue(TEXT("...and with room for it, turned"), FMath::Abs(R.Drive.Yaw - Yaw) > 0.3);
		}
	}
	// The stick rolled from forward round to the side: what is ahead is clear by then, and the edge is beside it still.
	for (const double AcrossDeg : { 65.0, 75.0, -75.0 })
	{
		for (const double Forward : { 0.0, 0.2 })
		{
			FAssistRide R;
			R.AcrossDeg = AcrossDeg;
			R.For(8.0, 0.6);
			const double Away = AcrossDeg > 0.0 ? -1.0 : 1.0;
			R.For(0.3, 0.5, 0.4 * Away);
			R.For(0.3, 0.3, 0.8 * Away);
			for (int32 i = 0; i < 600 && FMath::Abs(R.Drive.Yaw) < 2.5; ++i)
			{
				R.Tick(FVector(Forward * (R.Short() < 40.0 ? 1.0 : 0.0), Away, 0.0));
			}
			TestTrue(FString::Printf(TEXT("the edge %.0f deg round, rolled round to %.1f forward and turned away to %.0f deg: %.1f cm short at the least"), AcrossDeg, Forward, FMath::RadiansToDegrees(R.Drive.Yaw), R.Least), R.Least > 2.5);
		}
	}
	{
		// A drop beside it that it was never stopped for; and a rise there, which is left to the rider.
		for (const double Height : { -25.0, 12.0 })
		{
			FAssistRide R;
			R.EdgeAt = FVector2D(0.0, 40.0);
			R.AcrossDeg = 90.0;
			R.Height = Height;
			R.For(0.7, 0.0, -1.0); // (its rear swings out to it)
			TestTrue(FString::Printf(TEXT("turned beside one of %.0f cm: %.1f cm short at the least"), Height, R.Least), Height < 0.0 ? R.Least > 2.5 && R.Drive.Turn == 0.0 : R.Drive.Yaw < -0.6 && R.Least < 0.0);
			TestTrue(TEXT("...and says so: ") + R.Words(), R.Words().StartsWith(TEXT("Not that way: a wheel goes over a 25 cm step down")) == (Height < 0.0));
			R.For(0.3, 0.0);
			TestTrue(TEXT("...no longer, the stick let go"), R.Words().IsEmpty() && !R.Drive.Hold.IsHolding());
			if (Height > 0.0)
			{
				continue;
			}
			// On ahead it is driven while it is kept from turning.
			const FVector2D From = R.Drive.At;
			R.For(0.5, 0.2, -1.0);
			TestTrue(TEXT("...and driven ahead all the same"), FVector2D::Distance(R.Drive.At, From) > 5.0);
		}
	}
	{
		// Driven on slowly along a drop, the stick held hard away from it all the while: held, not by turns held and let go.
		FAssistRide R;
		R.EdgeAt = FVector2D(0.0, 33.0);
		R.AcrossDeg = 90.0;
		int32 Changes = 0;
		bool  bWas = false;
		for (int32 i = 0; i < 180; ++i)
		{
			R.Tick(FVector(0.45, -1.0, 0.0));
			Changes += bWas != R.Drive.Hold.IsHolding() ? 1 : 0;
			bWas = R.Drive.Hold.IsHolding();
		}
		TestTrue(FString::Printf(TEXT("along a drop, turned away from it: held %d times over, %.1f cm short at the least"), Changes, R.Least), Changes <= 1 && R.Least > 2.5);
	}
	for (const double RestSeconds : { 0.0, 5.0 })
	{
		// Near what it was stopped for, a rise counts too: after standing there for a while as well.
		FAssistRide R;
		R.AcrossDeg = 65.0;
		R.Height = 12.0;
		R.For(8.0, 0.6);
		R.For(0.6, 0.0, -0.5);
		R.For(0.2, 0.2);
		TestFalse(TEXT("turned from a rise: let go"), R.Stop.IsStopped());
		R.For(RestSeconds, 0.0);
		R.For(4.0, 0.0, -1.0);
		TestTrue(FString::Printf(TEXT("...and its rear not turned into it after %.0f s: %.1f cm short at the least"), RestSeconds, R.Least), R.Least > 2.5);
	}
	for (const double Slide : { -1.0, 1.0 })
	{
		FAssistRide R;
		R.AcrossDeg = 45.0;
		R.For(8.0, 0.6);
		R.For(0.5, 0.0);
		R.For(8.0, 0.0, 0.0, Slide);
		TestTrue(FString::Printf(TEXT("slid at %.0f: %.1f cm short at the least"), Slide, R.Least), R.Least > 6.0);
		TestTrue(TEXT("...held only the way that takes it over: ") + R.Words(), (R.Drive.Slide == 0.0) == (Slide > 0.0));
	}
	return true;
}

// Catches: a robot that backs off an edge, or into a curb, unseen; the way on over it, and the way away from it, held as it is
// not ahead; what is stopped for ahead taken for what is behind, in what is held, in what is said and for curb.override; and a
// robot that, stopped short of what is behind it, is turned or slid into it.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbAssistBehindTest, "Ramms.Curb.Assist.StopsShortOfWhatIsBehind",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbAssistBehindTest::RunTest(const FString& Parameters)
{
	using namespace RammsCurb;
	// A robot with its back to the edge: Yaw half a turn round, and 35 cm nearer (its rear wheels are so much further out).
	const auto Turned = [](FAssistRide& R) { R.Drive.Yaw = UE_DOUBLE_PI; R.EdgeAt.X += 35.0; };
	for (const double Height : { -25.0, -5.0, 5.0, 18.0 })
	{
		for (const double Back : { 1.0, 0.5, 0.15 })
		{
			FAssistRide R;
			R.Height = Height;
			Turned(R);
			R.For(3.0 / Back + 4.0, -Back);
			const double Short = R.Short() - 10.0;
			TestTrue(FString::Printf(TEXT("backed at %.2f to one of %.0f cm: stopped %.1f cm short of it (15 asked)"), Back, Height, Short), R.Behind.IsStopped() && !R.Stop.IsStopped() && R.Drive.Speed == 0.0 && Short >= 14.0 && Short <= 30.0);
			TestTrue(TEXT("...says for what, why, and how to go on: ") + R.Words(),
				R.Words().StartsWith(FString::Printf(TEXT("Stopped short of a %.0f cm step %s behind: curbs are crossed going forward only."), FMath::Abs(Height), Height > 0.0 ? TEXT("up") : TEXT("down"))) && R.Words().Contains(TEXT("hold it back for 1 s")));
			TestEqual(TEXT("...and, for a deep drop, that it may tip over: ") + R.Words(), R.Words().Contains(TEXT("though it may tip over")), Height < -10.0);
		}
	}
	{
		FAssistRide R;
		Turned(R);
		R.For(10.0, -1.0);
		FString News;
		TestTrue(TEXT("the log: ") + News, R.Behind.TakeNews(News) && News.Contains(TEXT("behind")) && !R.Stop.TakeNews(News));
		const FVector2D At = R.Drive.At;
		R.For(0.1, 0.0);
		R.For(3.0, -1.0);
		TestTrue(TEXT("let go for a moment, and held back again: it stays"), R.Behind.IsStopped() && R.Drive.At == At);
		R.For(0.4, 0.0);
		R.For(0.8, -1.0);
		R.For(0.4, 0.0);
		TestTrue(TEXT("a tap: it stays"), R.Behind.IsStopped() && R.Drive.At == At);
		R.For(1.2, -1.0);
		TestTrue(TEXT("held back for a second: on, slowly"), R.Behind.IsDrivingOn() && R.Drive.At.X > At.X && R.Drive.Speed < -39.0 && R.Drive.Speed > -41.0);
		TestTrue(TEXT("...and says so: ") + R.Words(), R.Words().StartsWith(TEXT("Backing on over a 25 cm step down, as asked")));
		for (int32 i = 0; i < 1200 && R.Behind.IsDrivingOn(); ++i)
		{
			R.Tick(FVector(-1.0, 0.0, 0.0));
		}
		TestTrue(FString::Printf(TEXT("until all of it is over: its front wheels %.0f cm past it (20)"), -R.Last()), FMath::Abs(R.Last() + 20.0) < 3.0);
		R.For(1.0, -1.0);
		TestTrue(TEXT("...at the stick's speed again"), !R.Behind.IsStopped() && R.Drive.Speed == -100.0 && R.Words().IsEmpty());
	}
	{
		// Forward is the way out: at once, and as fast as it is asked; and back again it is stopped as the first time.
		FAssistRide R;
		Turned(R);
		R.For(8.0, -1.0);
		const double Short = R.Short();
		R.For(0.5, 1.0);
		TestTrue(FString::Printf(TEXT("driven forward from it: at %.0f cm/s, %.0f cm on"), R.Drive.Speed, R.Short() - Short), R.Drive.Speed == 100.0 && R.Short() - Short > 45.0 && !R.Behind.IsStopped() && R.Words().IsEmpty());
		R.Least = 1.0e6;
		R.For(8.0, -1.0);
		TestTrue(FString::Printf(TEXT("and back: stopped, %.1f cm short"), R.Least), R.Behind.IsStopped() && R.Least > 22.0);
		TestTrue(TEXT("curb.override is for that"), FAssistStop::Stopped(&R.Stop, &R.Behind) == &R.Behind && R.Behind.DriveOn());
		R.For(0.5, -1.0);
		TestTrue(TEXT("...on over it"), R.Behind.IsDrivingOn() && R.Drive.Speed < -39.0 && R.Drive.Speed > -41.0);
	}
	{
		// Between two edges, hardly any further apart than it is long: held from both, and the word is for the one it is given for.
		FAssistRide R;
		R.BlockAt = FVector2D(-110.0, 0.0);
		R.BlockHalf = 20.0;
		R.BlockHeight = 12.0;
		R.EdgeAt.X = 51.0;
		R.Drive.At.X = -2.0;
		R.Drive.Stick = FVector::ZeroVector;
		R.BlockAt.Y = 25.0;
		R.For(2.0, 0.3);
		TestTrue(TEXT("the edge ahead: stopped: ") + R.Words(), R.Stop.IsStopped() && R.Words().Contains(TEXT("25 cm step down:")));
		R.For(2.0, -0.3);
		TestTrue(TEXT("...and the block behind: ") + R.Words(), R.Behind.IsStopped() && R.Words().Contains(TEXT("12 cm step up behind")));
		TestTrue(TEXT("for both, and forward is said to be no way out of it: ") + R.Words(), R.Stop.IsStopped() && !R.Words().Contains(TEXT("drive forward")));
		TestTrue(TEXT("curb.override is for the one it was last driven to"), FAssistStop::Stopped(&R.Stop, &R.Behind) == &R.Behind);
		R.For(0.1, 0.3);
		TestTrue(TEXT("...either of them: ") + R.Words(), FAssistStop::Stopped(&R.Stop, &R.Behind) == &R.Stop && !R.Words().Contains(TEXT("behind")) && !R.Words().Contains(TEXT("back away")));
		const double X = R.Drive.At.X;
		R.For(1.5, -0.3);
		R.For(1.5, 0.3);
		TestTrue(TEXT("neither over the one nor into the other"), R.Least > 10.0 && FMath::Abs(R.Drive.At.X - X) < 15.0 && R.Drive.Wheel(3).X - 10.0 > -90.0);
	}
	// Stopped short of it at an angle, and then turned or slid: no wheel over it, nor into it.
	for (const double Height : { -25.0, 12.0 })
	{
		for (const double AcrossDeg : { -65.0, -40.0, 0.0, 40.0, 65.0 })
		{
			for (const FVector& Aside : { FVector(0.0, 1.0, 0.0), FVector(0.0, -1.0, 0.0), FVector(0.0, 0.0, 1.0), FVector(0.0, 0.0, -1.0) })
			{
				FAssistRide R;
				R.Height = Height;
				R.AcrossDeg = AcrossDeg;
				Turned(R);
				R.For(8.0, -0.6);
				TestTrue(FString::Printf(TEXT("%.0f cm, %.0f deg round: stopped %.1f cm short"), Height, AcrossDeg, R.Short()), R.Behind.IsStopped() && R.Least > 10.0);
				R.For(0.5, 0.0);
				R.For(8.0, 0.0, Aside.Y, Aside.Z);
				TestTrue(FString::Printf(TEXT("...then turned %.0f or slid %.0f: %.1f cm short at the least: "), Aside.Y, Aside.Z, R.Least) + R.Words(), R.Least > 2.5);
			}
		}
	}
	{
		// Backing on over it at the rider's word, it is turned as they ask.
		FAssistRide R;
		R.AcrossDeg = 20.0;
		Turned(R);
		R.For(8.0, -1.0);
		TestTrue(TEXT("backs on"), R.Behind.DriveOn());
		R.For(1.0, -1.0);
		const double Yaw = R.Drive.Yaw;
		R.For(0.5, -0.5, 0.3);
		TestTrue(TEXT("...and turns"), FMath::Abs(R.Drive.Yaw - Yaw) > 0.1);
	}
	for (const double Back : { 1.0, 0.5 })
	{
		// Forward on the very tick that it is stopped on, as in a turn in three moves: it stands for no longer than that, and the stop is
		// over all the same once it is clear of it.
		FAssistRide R;
		Turned(R);
		for (int32 i = 0; i < 1200 && !R.Behind.IsStopped(); ++i)
		{
			R.Tick(FVector(-Back, 0.0, 0.0));
		}
		R.For(2.0, 1.0);
		TestTrue(TEXT("stopped, and forward at once: clear of it, it is over: ") + R.Words(), !R.Behind.IsStopped() && R.Words().IsEmpty() && R.Drive.Speed == 100.0);
		// So another step behind it, further on, is stopped for as the first one was; and the first push back there is no word.
		R.For(1.0, 0.0);
		R.EdgeAt.X = R.Drive.At.X + 60.0 + 25.0;
		R.Least = 1.0e6;
		R.For(4.0, -0.6);
		TestTrue(FString::Printf(TEXT("...one behind it there: it stays, %.1f cm short: "), R.Least) + R.Words(), R.Behind.IsStopped() && R.Least > 10.0);
	}
	{
		// The word to back on is for that, and no longer than the rider backs: driven forward instead and turned, no wheel goes over
		// an edge that is beside it.
		for (const double Turn : { -1.0, 1.0 })
		{
			FAssistRide R;
			R.BlockAt = FVector2D(-110.0, 0.0);
			R.BlockHalf = 20.0;
			R.BlockHeight = 6.0;
			R.BlockAt.Y = 25.0;
			R.EdgeAt = FVector2D(0.0, Turn * 40.0);
			R.AcrossDeg = Turn * 90.0;
			R.For(3.0, -0.3);
			TestTrue(TEXT("stopped for a block behind, and the word given: ") + R.Words(), R.Behind.IsStopped() && R.Behind.DriveOn());
			R.For(0.1, -0.3);
			TestTrue(TEXT("...on"), R.Behind.IsDrivingOn());
			R.For(0.3, 0.3);
			TestTrue(TEXT("...forward instead: no more, nor said: ") + R.Words(), !R.Behind.IsDrivingOn() && R.Words().IsEmpty());
			R.For(1.0, 0.0, -Turn);
			R.For(1.0, 0.0, Turn);
			TestTrue(FString::Printf(TEXT("...and turned beside an edge: %.1f cm short at the least"), R.Least), R.Least > 2.5);
		}
	}
	{
		// Somebody behind it as it is turned away: what it was stopped for is not that way.
		FAssistRide R;
		Turned(R);
		R.For(8.0, -1.0);
		R.For(0.5, 0.0);
		R.Drive.Yaw = 0.5 * UE_DOUBLE_PI;
		R.BlockAt = FVector2D(R.Drive.At.X, -115.0);
		R.BlockHalf = 30.0;
		R.BlockHeight = 170.0;
		R.For(0.5, -0.1);
		TestTrue(TEXT("turned square away from it, somebody behind: no longer stopped: ") + R.Words(), !R.Behind.IsStopped());
		FAssistRide Still;
		Still.EdgeAt.X = -360.0;
		Still.AcrossDeg = 180.0;
		Still.For(8.0, -1.0);
		Still.For(0.5, 0.0);
		Still.BlockAt = FVector2D(Still.EdgeAt.X - 20.0, 0.0);
		Still.BlockHalf = 30.0;
		Still.BlockHeight = 170.0;
		Still.For(0.5, -0.1);
		TestTrue(TEXT("...between it and what it was stopped for: still: ") + Still.Words(), Still.Behind.IsStopped());
		// Stopped a second time, facing another way, it is that way that it has turned away from or not.
		FAssistRide Twice;
		Turned(Twice);
		Twice.For(8.0, -1.0);
		Twice.For(1.0, 1.0);
		Twice.For(0.5, 0.0);
		TestFalse(TEXT("driven away from the first: ") + Twice.Words(), Twice.Behind.IsStopped());
		Twice.Drive.Yaw = 0.5 * UE_DOUBLE_PI;
		Twice.AcrossDeg = -90.0;
		Twice.EdgeAt = FVector2D(Twice.Drive.At.X, Twice.Drive.At.Y - 200.0);
		Twice.For(4.0, -1.0);
		Twice.For(0.5, 0.0);
		TestTrue(TEXT("...and stopped for another: ") + Twice.Words(), Twice.Behind.IsStopped());
		Twice.BlockAt = FVector2D(Twice.Drive.At.X, Twice.EdgeAt.Y - 20.0);
		Twice.BlockHalf = 30.0;
		Twice.BlockHeight = 170.0;
		Twice.For(0.5, -0.1);
		TestTrue(TEXT("...somebody between it and that one: still: ") + Twice.Words(), Twice.Behind.IsStopped());
	}
	// Driven on over what is ahead at the rider's word, and back instead, to an edge at an angle behind it: it is not turned or slid
	// over that one. And the word stands where the robot is stopped behind as well, and drives forward.
	for (const double Height : { -25.0, 12.0 })
	{
		for (const FVector& Aside : { FVector(0.0, 1.0, 0.0), FVector(0.0, -1.0, 0.0), FVector(0.0, 0.0, 1.0), FVector(0.0, 0.0, -1.0) })
		{
			for (const double AcrossDeg : { 120.0, -120.0 })
			{
				FAssistRide R;
				R.Height = Height;
				R.AcrossDeg = AcrossDeg;
				R.EdgeAt = FVector2D(-150.0, 0.0);
				R.BlockAt = FVector2D(110.0, 25.0);
				R.BlockHeight = 15.0;
				R.For(4.0, 0.5);
				TestTrue(TEXT("stopped for the block ahead, and driven on: ") + R.Words(), R.Stop.IsStopped() && R.Stop.DriveOn());
				R.For(0.3, 0.5);
				TestTrue(TEXT("...on"), R.Stop.IsDrivingOn());
				for (int32 i = 0; i < 600 && !R.Behind.IsStopped(); ++i)
				{
					R.Tick(FVector(-1.0, 0.0, 0.0));
				}
				TestTrue(TEXT("...and back, to what is behind: ") + R.Words(), R.Behind.IsStopped() && !R.Stop.IsDrivingOn());
				R.For(1.0, -1.0);
				R.For(6.0, 0.0, Aside.Y, Aside.Z);
				TestTrue(FString::Printf(TEXT("...turned %.0f or slid %.0f there: %.1f cm short at the least: "), Aside.Y, Aside.Z, R.Least) + R.Words(), R.Least > 2.5);
			}
		}
	}
	{
		FAssistRide R;
		R.BlockAt = FVector2D(-110.0, 25.0);
		R.BlockHalf = 20.0;
		R.BlockHeight = 12.0;
		R.EdgeAt.X = 51.0;
		R.Drive.At.X = -2.0;
		R.For(2.0, 0.3);
		R.For(2.0, -0.3);
		TestTrue(TEXT("between two: stopped for the one behind"), R.Behind.IsStopped());
		R.For(0.1, 0.3);
		R.For(0.5, 0.0);
		R.For(1.5, 0.3);
		R.For(0.5, 0.0);
		R.For(1.5, 0.3);
		TestTrue(TEXT("...and on over the one ahead at the rider's word: ") + R.Words(), R.Stop.IsDrivingOn() && R.Short() < 20.0);
	}
	{
		FAssistRide Off;
		Off.Assist.bStopBehind = false;
		Turned(Off);
		Off.For(10.0, -1.0);
		TestTrue(TEXT("switched off behind: backed on, unasked"), !Off.Behind.IsStopped() && Off.Short() < 0.0);
		FAssistRide All;
		All.Assist.bStopAtRefused = false;
		Turned(All);
		All.For(10.0, -1.0);
		TestTrue(TEXT("...and with all of it off"), !All.Behind.IsStopped() && All.Short() < 0.0);
		FAssistRide Flat;
		Flat.Height = 0.0;
		Turned(Flat);
		Flat.For(5.0, -1.0);
		TestTrue(TEXT("nothing behind: as asked"), !Flat.Behind.IsStopped() && Flat.Drive.Speed == -100.0 && !Flat.Drive.Hold.IsHolding() && Flat.Words().IsEmpty());
	}
	for (const double Dt : { 1.0 / 240.0, 1.0 / 10.0, 0.3 })
	{
		FAssistRide R;
		R.Dt = Dt;
		R.EdgeAt.X = 625.0;
		Turned(R);
		R.For(18.0, -1.0);
		const double Short = R.Short();
		R.For(6.0, -1.0);
		TestTrue(FString::Printf(TEXT("ticks of %.3f s: stopped %.1f cm short, and stays"), Dt, Short), R.Behind.IsStopped() && R.Least > 10.0 && R.Short() == Short);
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
