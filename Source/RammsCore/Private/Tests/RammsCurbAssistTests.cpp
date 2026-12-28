// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbLibrary.h"
#include "Curb/RammsCurbAssist.h"
#include "Misc/AutomationTest.h"
#include "RammsCurbNegotiationTypes.h"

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

#endif // WITH_DEV_AUTOMATION_TESTS
