// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbLibrary.h"
#include "Curb/RammsCurbAssist.h"
#include "Misc/AutomationTest.h"
#include "RammsCurbNegotiationTypes.h"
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
	/** A drive mode that does as it is asked, a tick later: its speed follows the stick at once, and held back or slowed, as said. */
	struct FAssistTestDrive : public IRammsDriveMode
	{
		bool  bCan = true;
		float Top = 100.0f;
		float Stick = 0.0f;
		float Scale = 1.0f;
		float HeldFor = 0.0f;
		float Speed = 0.0f;
		float X = 0.0f;

		virtual FName GetDriveModeId() const override { return FName(TEXT("made_up")); }
		virtual FText GetDriveModeDisplayName() const override { return FText::GetEmpty(); }
		virtual bool  IsDriveModeActive() const override { return true; }
		virtual void  SetDriveModeActive(bool) override {}
		virtual bool  HoldBackForward(FName, float HoldSeconds) override
		{
			HeldFor = bCan ? HoldSeconds : 0.0f;
			return bCan;
		}
		virtual void  SetDriveSpeedScale(FName, float Scale01, float) override { Scale = Scale01; }
		virtual float GetAskedSpeedCmS() const override { return FMath::Abs(Stick) * Top; }

		void Go(float Dt)
		{
			const float To = HeldFor > 0.0f ? FMath::Min(0.0f, Stick * Top) : Stick * Top * Scale;
			// (Stopped at 200 cm/s^2; off as it is asked.)
			Speed = To < Speed ? FMath::Max(To, Speed - 200.0f * Dt) : To;
			HeldFor -= Dt;
			X += Speed * Dt;
		}
	};
} // namespace

// Catches: a robot not stopped short of a curb that is not crossed, or stopped further off than it needs, or for one it
// can go over, or for a wall; a stop that lets go while the stick is held, or to a quick tap; a way on that is not slow,
// or does not end; one that says nothing of why; a mode that cannot be held back said to be stopped; and anything asked of
// the drive once nothing is the matter, with the switch off, or while the rider does not drive.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbAssistStopTest, "Ramms.Curb.Assist.StopsShortOfWhatIsNotCrossed",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbAssistStopTest::RunTest(const FString& Parameters)
{
	using namespace RammsCurb;
	FRammsCurbAssist Assist;
	Assist.bEnabled = true;
	const FRammsCurbStick Stick;
	const float			  Dt = 1.0f / 60.0f;
	// A road with a step 300 cm ahead of the front wheels' centres (10 cm in radius), which the controller says it does not
	// cross; the controller's part in it: look when asked to.
	struct FRide
	{
		FAssistTestDrive Drive;
		FAssistStop		 Stop;
		float			 StepAt = 300.0f;
		float			 Height = 25.0f;
		EAssistFound	 Says = EAssistFound::Refused;
		int32			 Looks = 0;
		bool			 bWatchLooks = true;
	};
	const auto For = [&](FRide& R, float Seconds, float Forward) {
		for (int32 i = FMath::RoundToInt(Seconds / Dt); i > 0; --i)
		{
			R.Drive.Stick = Forward;
			FAssistStop::FTick T;
			T.Dt = Dt;
			T.Forward = Forward;
			T.At = FVector2D(R.Drive.X, 0.0);
			if (R.Stop.Step(Assist, Stick, T, &R.Drive) && !R.Stop.IsDrivingOn())
			{
				++R.Looks;
				FAssistBrakes Brakes;
				Brakes.DecelCmS2 = 200.0;
				Brakes.LagSeconds = 2.0 * Dt;
				const float RangeCm = R.Stop.BeginLook(Assist, Brakes);
				R.Stop.Found(R.bWatchLooks ? R.Says : EAssistFound::NotAsked, TEXT("it is too high"), false, Assist, [&]() {
					rammp::curb::StepInWay Step;
					Step.ahead_cm = R.StepAt - R.Drive.X;
					Step.height_cm = R.Height;
					Step.found = Step.ahead_cm >= 0.0f && Step.ahead_cm <= RangeCm;
					return Step;
				});
			}
			R.Drive.Go(Dt);
		}
	};
	{
		FRide R;
		For(R, 1.0f, 1.0f);
		TestTrue(TEXT("a metre on: not yet"), !R.Stop.IsStopped() && R.Drive.HeldFor <= 0.0f && R.Stop.Words(Assist).IsEmpty());
		For(R, 10.0f, 1.0f);
		const float Short = R.StepAt - R.Drive.X - 10.0f;
		TestTrue(FString::Printf(TEXT("stopped %.1f cm short of it (15 asked)"), Short), R.Stop.IsStopped() && R.Drive.Speed == 0.0f && Short >= 14.0f && Short <= 30.0f);
		TestTrue(TEXT("...says why, and how to go on: ") + R.Stop.Words(Assist), R.Stop.Words(Assist).StartsWith(TEXT("Stopped: it is too high.")) && R.Stop.Words(Assist).Contains(TEXT("for 1 s")));
		FString News;
		TestTrue(TEXT("...and the log"), R.Stop.TakeNews(News) && News.Contains(TEXT("too high")));
		TestFalse(TEXT("...once"), R.Stop.TakeNews(News));
		const float At = R.Drive.X;
		For(R, 0.3f, 0.0f);
		For(R, 0.6f, 1.0f);
		For(R, 0.3f, 0.0f);
		TestTrue(TEXT("a tap: it stays"), R.Stop.IsStopped() && R.Drive.X == At);
		For(R, 1.2f, 1.0f);
		TestTrue(TEXT("held for a second: on, slowly"), R.Stop.IsDrivingOn() && R.Drive.X > At && R.Drive.Speed > 39.0f && R.Drive.Speed < 41.0f);
		TestTrue(TEXT("...and says so: ") + R.Stop.Words(Assist), R.Stop.Words(Assist).Contains(TEXT("Driving on")));
		R.Stop.TakeNews(News);
		for (int32 i = 0; i < 1200 && R.Stop.IsDrivingOn(); ++i)
		{
			For(R, Dt, 1.0f);
		}
		TestTrue(FString::Printf(TEXT("over %.0f cm past it (200)"), R.Drive.X - R.StepAt), FMath::Abs(R.Drive.X - R.StepAt - 200.0f) < 5.0f);
		For(R, 1.0f, 1.0f);
		TestTrue(TEXT("...at the stick's speed again"), !R.Stop.IsStopped() && R.Drive.Speed == 100.0f && R.Stop.Words(Assist).IsEmpty());
		TestFalse(TEXT("...and not stopped for what is behind it: ") + News, R.Stop.TakeNews(News));
	}
	{
		FRide R;
		For(R, 10.0f, 1.0f);
		const float At = R.Drive.X;
		TestTrue(TEXT("curb.override: on"), R.Stop.IsStopped() && R.Stop.DriveOn());
		TestFalse(TEXT("...not twice"), R.Stop.DriveOn());
		Assist.OverrideSpeedCmS = 0.0f;
		For(R, 0.2f, 1.0f);
		TestTrue(TEXT("...as fast as asked, where that is set"), R.Drive.X > At && R.Drive.Speed == 100.0f);
		Assist.OverrideSpeedCmS = FRammsCurbAssist().OverrideSpeedCmS;
		TestFalse(TEXT("nothing stopped: nothing to drive on over"), FRide().Stop.DriveOn());
		// Pressed before the robot was ever held back: no faster for that.
		FRide				   Soon;
		rammp::curb::StepInWay Step;
		Step.found = true;
		Step.ahead_cm = 40.0f;
		Soon.Stop.Refused(Step, TEXT("it is too high"));
		TestTrue(TEXT("stopped, and driven on at once"), Soon.Stop.DriveOn());
		For(Soon, 0.5f, 1.0f);
		TestTrue(FString::Printf(TEXT("...at %.0f cm/s"), Soon.Drive.Speed), Soon.Stop.IsDrivingOn() && Soon.Drive.Speed > 39.0f && Soon.Drive.Speed < 41.0f);
	}
	{
		FRide R;
		For(R, 10.0f, 1.0f);
		For(R, 2.0f, -0.5f);
		TestTrue(TEXT("backed off: let go"), !R.Stop.IsStopped() && R.Drive.HeldFor <= 0.0f && R.Drive.Scale == 1.0f);
		const int32 Looks = R.Looks;
		For(R, 2.0f, -0.5f);
		TestEqual(TEXT("backing: no looks"), R.Looks, Looks);
	}
	{
		// Creeping up to it, with the stick too little forward for the watch to look: stopped all the same.
		FRide R;
		R.bWatchLooks = false;
		For(R, 30.0f, 0.2f);
		TestTrue(TEXT("creeping: stopped, and why: ") + R.Stop.Words(Assist), R.Stop.IsStopped() && R.Drive.X < R.StepAt - 20.0f && R.Stop.Words(Assist).Contains(TEXT("further forward")));
		// Pushed further, it is one that is crossed: let go.
		R.bWatchLooks = true;
		R.Says = EAssistFound::Clear;
		For(R, 0.2f, 1.0f);
		TestFalse(TEXT("one to cross after all: let go"), R.Stop.IsStopped());
	}
	{
		FRide R;
		R.Drive.bCan = false;
		For(R, 10.0f, 1.0f);
		TestTrue(TEXT("a mode that cannot be held back: not said to be stopped"), !R.Stop.IsStopped() && R.Stop.Words(Assist).IsEmpty() && R.Drive.X > R.StepAt);
		FRide Off;
		Assist.bStopAtRefused = false;
		For(Off, 10.0f, 1.0f);
		TestTrue(TEXT("switched off: driven on, unasked"), !Off.Stop.IsStopped() && Off.Looks == 0 && Off.Drive.X > Off.StepAt);
		Assist.bStopAtRefused = true;
		FRide Later;
		For(Later, 10.0f, 1.0f);
		Assist.bEnabled = false;
		For(Later, 1.0f, 1.0f);
		TestTrue(TEXT("curb assist switched off while it stands: let go"), !Later.Stop.IsStopped() && Later.Drive.Speed == 100.0f);
		Assist.bEnabled = true;
	}
	const FRammsControlAxis Go = MakeOverrideControl(2);
	TestTrue(TEXT("curb.override: a button"), Go.Id == FName("curb.override") && Go.Group == FName("Curb") && Go.Kind == ERammsControlKind::Action);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
