// Copyright Epic Games, Inc. All Rights Reserved.

// The robot's two stop latches as plain state (Stop/RammsStopLatch.h): every
// transition, what a reset is refused for, what a restore waits for, when a
// robot counts as at rest, and that no sequence of events lets a robot move
// with a latch set or leave a stop with its stick held.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "Stop/RammsStopLatch.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsStopLatchTests
{
	using namespace RammsStop;

	FLeaveConditions Met()
	{
		return FLeaveConditions();
	}
	FLeaveConditions StickHeld()
	{
		FLeaveConditions C;
		C.bInputsCentred = false;
		C.InputHeld = TEXT("drive.forward (Gamepad)");
		return C;
	}
	FLeaveConditions Moving()
	{
		FLeaveConditions C;
		C.bAtRest = false;
		C.Moving = TEXT("12 cm/s");
		return C;
	}
} // namespace RammsStopLatchTests

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopLatchTransitions, "Ramms.Stop.Latch.Transitions", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopLatchTransitions::RunTest(const FString& Parameters)
{
	using namespace RammsStopLatchTests;
	FString Why;
	{
		FLatch L;
		TestTrue(TEXT("a robot starts running"), L.State() == ERammsStopState::Running && !L.IsActive());
		TestTrue(TEXT("the emergency stop applies itself"), L.TriggerEStop() == EAction::ApplyEStop && L.State() == ERammsStopState::EmergencyStop);
		TestTrue(TEXT("fired twice it does nothing more"), L.TriggerEStop() == EAction::None && L.State() == ERammsStopState::EmergencyStop);
		TestTrue(TEXT("a reset with everything in order leaves it warm"), L.Reset(Met(), Why) == EAction::LeaveWarm && Why.IsEmpty() && L.State() == ERammsStopState::Running);
		TestTrue(TEXT("a reset with nothing set does nothing and refuses nothing"), L.Reset(Met(), Why) == EAction::None && Why.IsEmpty());
	}
	{
		FLatch L;
		TestTrue(TEXT("a power loss applies itself"), L.LosePower() == EAction::ApplyPowerLoss && L.State() == ERammsStopState::PowerLost);
		TestTrue(TEXT("lost twice it does nothing more"), L.LosePower() == EAction::None);
		TestTrue(TEXT("no restore steps until one is asked"), L.StepRestore(Met(), Why) == EAction::None && L.State() == ERammsStopState::PowerLost);
		L.AskRestore();
		TestTrue(TEXT("a restore asked for completes cold"), L.StepRestore(Met(), Why) == EAction::LeaveCold && L.State() == ERammsStopState::Running && !L.bRestoreAsked);
		L.AskRestore();
		TestTrue(TEXT("a restore with power on is nothing"), !L.bRestoreAsked && L.StepRestore(Met(), Why) == EAction::None);
	}
	{
		// One during the other, both orders: both latches; power back leaves the emergency stop; the reset then runs.
		for (const bool bEStopFirst : { true, false })
		{
			FLatch L;
			if (bEStopFirst)
			{
				TestTrue(TEXT("e-stop first"), L.TriggerEStop() == EAction::ApplyEStop);
				TestTrue(TEXT("...then power lost: the power loss is applied over it"), L.LosePower() == EAction::ApplyPowerLoss);
			}
			else
			{
				TestTrue(TEXT("power lost first"), L.LosePower() == EAction::ApplyPowerLoss);
				TestTrue(TEXT("...then the e-stop: the latch is set and nothing physical changes"), L.TriggerEStop() == EAction::None && L.bEStop);
			}
			TestTrue(TEXT("both set"), L.State() == ERammsStopState::PowerLostEmergencyStop);
			TestTrue(TEXT("a reset without power is refused, saying so"), L.Reset(Met(), Why) == EAction::None && Why.Contains(TEXT("no power")) && L.bEStop);
			L.AskRestore();
			TestTrue(TEXT("power back leaves the emergency stop set"), L.StepRestore(Met(), Why) == EAction::LeaveColdStillEStopped && L.State() == ERammsStopState::EmergencyStop);
			TestTrue(TEXT("and the reset then leaves it"), L.Reset(Met(), Why) == EAction::LeaveWarm && L.State() == ERammsStopState::Running);
		}
	}
	{
		FLatch L;
		L.LosePower();
		L.AskRestore();
		TestTrue(TEXT("a power loss fired again takes back a pending restore"), L.LosePower() == EAction::None && !L.bRestoreAsked && L.StepRestore(Met(), Why) == EAction::None);
	}
	{
		FLatch L;
		L.TriggerEStop();
		L.LosePower();
		TestTrue(TEXT("a simulation reset clears both"), L.Clear() && L.State() == ERammsStopState::Running && !L.Clear());
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopLatchRefusals, "Ramms.Stop.Latch.Refusals", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopLatchRefusals::RunTest(const FString& Parameters)
{
	using namespace RammsStopLatchTests;
	FString Why;
	{
		FLatch L;
		L.TriggerEStop();
		const FLatch Before = L;
		TestTrue(TEXT("a reset with the stick held is refused"), L.Reset(StickHeld(), Why) == EAction::None);
		TestTrue(*FString::Printf(TEXT("...naming the control and its source (%s)"), *Why), Why.Contains(TEXT("drive.forward (Gamepad)")) && Why.Contains(TEXT("off centre")));
		TestTrue(TEXT("...and changes nothing"), L.bEStop == Before.bEStop && L.bPowerLost == Before.bPowerLost && L.bRestoreAsked == Before.bRestoreAsked);
		TestTrue(TEXT("a reset while still moving is refused"), L.Reset(Moving(), Why) == EAction::None && Why.Contains(TEXT("still moving")) && Why.Contains(TEXT("12 cm/s")) && L.bEStop);
		FLeaveConditions Slipping = Moving();
		Slipping.bSlipWaived = true;
		TestTrue(TEXT("...unless its brakes have been slipping long enough"), L.Reset(Slipping, Why) == EAction::LeaveWarm);
	}
	{
		// The stick is asked about before the rest: it is the one the rider can do something about.
		FLatch L;
		L.TriggerEStop();
		FLeaveConditions Both = StickHeld();
		Both.bAtRest = false;
		L.Reset(Both, Why);
		TestTrue(*FString::Printf(TEXT("held and moving: the stick is what is said (%s)"), *Why), Why.Contains(TEXT("off centre")));
	}
	{
		FLatch L;
		L.LosePower();
		L.AskRestore();
		TestTrue(TEXT("a restore waits while the stick is held"), L.StepRestore(StickHeld(), Why) == EAction::None && L.bPowerLost && L.bRestoreAsked && Why.Contains(TEXT("off centre")));
		TestTrue(TEXT("...and while the robot moves"), L.StepRestore(Moving(), Why) == EAction::None && L.bPowerLost && Why.Contains(TEXT("still moving")));
		TestTrue(TEXT("...and completes by itself once neither"), L.StepRestore(Met(), Why) == EAction::LeaveCold && Why.IsEmpty());
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopLatchEveryPath, "Ramms.Stop.Latch.EveryPath", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopLatchEveryPath::RunTest(const FString& Parameters)
{
	using namespace RammsStopLatchTests;
	// Every sequence of events to length 6, the stick held or not at each: motion is allowed only with no latch
	// set; a refused reset asks for no action; a restore that completed was asked for and found the stick at
	// centre; controllers start cold exactly once per power loss; and no path reaches Running from a stop while
	// the stick was held throughout.
	enum EEvent : int32
	{
		EStop,
		PowerLoss,
		ResetCentred,
		ResetHeld,
		AskRestore,
		StepCentred,
		StepHeld,
		Count
	};
	int64		  Paths = 0, Faults = 0;
	const int32	  Length = 6;
	TArray<int32> Events;
	Events.Init(0, Length);
	const auto Check = [&](bool bCondition, const TCHAR* What) {
		if (!bCondition && Faults++ < 5)
		{
			FString Path;
			for (const int32 E : Events)
			{
				Path += FString::Printf(TEXT("%d "), E);
			}
			AddError(FString::Printf(TEXT("%s on path %s"), What, *Path));
		}
	};
	for (int64 Code = 0, Total = FMath::RoundToInt64(FMath::Pow(static_cast<double>(Count), static_cast<double>(Length))); Code < Total; ++Code)
	{
		int64 Rest = Code;
		for (int32 k = 0; k < Length; ++k)
		{
			Events[k] = static_cast<int32>(Rest % Count);
			Rest /= Count;
		}
		FLatch	L;
		int32	PowerLosses = 0, ColdStarts = 0;
		bool	bCentredSinceStop = true; // the stick has been seen at centre since the last stop began
		FString Why;
		for (const int32 E : Events)
		{
			const bool bWasActive = L.IsActive();
			EAction	   Action = EAction::None;
			switch (E)
			{
				case EStop:
					Action = L.TriggerEStop();
					bCentredSinceStop = bWasActive && bCentredSinceStop; // a stop begins: the stick not yet seen at centre in it
					break;
				case PowerLoss:
					Action = L.LosePower();
					PowerLosses += Action == EAction::ApplyPowerLoss ? 1 : 0;
					bCentredSinceStop = bWasActive && bCentredSinceStop;
					break;
				case ResetCentred:
				case ResetHeld:
				{
					const bool bHeld = E == ResetHeld;
					bCentredSinceStop = bCentredSinceStop || !bHeld;
					Action = L.Reset(bHeld ? StickHeld() : Met(), Why);
					Check(!bHeld || Action == EAction::None, TEXT("a reset with the stick held did something"));
					Check(Action == EAction::None || Action == EAction::LeaveWarm, TEXT("a reset asked for something other than leaving warm"));
					Check(Action != EAction::None || !Why.IsEmpty() || !bWasActive, TEXT("a refused reset gave no reason"));
					break;
				}
				case AskRestore:
					L.AskRestore();
					break;
				case StepCentred:
				case StepHeld:
				{
					const bool bHeld = E == StepHeld;
					bCentredSinceStop = bCentredSinceStop || !bHeld;
					const bool bAsked = L.bRestoreAsked;
					Action = L.StepRestore(bHeld ? StickHeld() : Met(), Why);
					const bool bCold = Action == EAction::LeaveCold || Action == EAction::LeaveColdStillEStopped;
					ColdStarts += bCold ? 1 : 0;
					Check(!bCold || (bAsked && !bHeld), TEXT("power came back unasked, or with the stick held"));
					Check(Action == EAction::None || bCold, TEXT("a restore step asked for something other than a cold start"));
					break;
				}
				default:
					break;
			}
			if (bWasActive && !L.IsActive())
			{
				Check(bCentredSinceStop, TEXT("a stop was left with the stick held throughout"));
			}
			Check(ColdStarts <= PowerLosses, TEXT("more cold starts than power losses"));
		}
		// At the end: every power loss either still in force or answered by exactly one cold start.
		Check(ColdStarts == PowerLosses - (L.bPowerLost ? 1 : 0), TEXT("a power loss ended without its cold start"));
		++Paths;
	}
	AddInfo(FString::Printf(TEXT("%lld paths walked"), Paths));
	TestEqual(TEXT("no path breaks a rule"), Faults, static_cast<int64>(0));
	return true;
}

// Catches: a joint's travel read from its rate at an instant (a held joint that trembles is then never at rest), over
// more or less than the window, of the first joint only, or kept across another set of joints or a clock run back.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopJointTravel, "Ramms.Stop.Latch.JointTravel", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopJointTravel::RunTest(const FString& Parameters)
{
	using namespace RammsStop;
	const double Window = 0.5;
	for (const double Dt : { 1.0 / 16.0, 1.0 / 30.0, 1.0 / 120.0 })
	{
		// The second of two joints travels at 0.1 rad/s: read as that once a window has gone by, and as nothing a
		// window after it stops.
		FJointTravel Travel;
		double		 T = 50.0;
		float		 Joint = 1.0f;
		double		 Rate = 0.0;
		for (; T < 51.0; T += Dt)
		{
			Joint += static_cast<float>(0.1 * Dt);
			Rate = Travel.Sample(T, MakeArrayView({ 0.2f, Joint }), Window);
		}
		TestTrue(*FString::Printf(TEXT("%.0f fps: a joint travelling at 0.1 rad/s reads %.3f"), 1.0 / Dt, Rate), FMath::IsNearlyEqual(Rate, 0.1, 0.02));
		for (const double End = T + Window + 2.0 * Dt; T < End; T += Dt)
		{
			Rate = Travel.Sample(T, MakeArrayView({ 0.2f, Joint }), Window);
		}
		TestTrue(*FString::Printf(TEXT("%.0f fps: a window after it stops it reads %.4f"), 1.0 / Dt, Rate), Rate <= 1.0e-6);
		// It trembles: 0.003 rad either way each sample (0.1 rad/s and more at any instant).
		double Most = 0.0;
		for (int32 k = 0; k < 200; ++k, T += Dt)
		{
			Most = FMath::Max(Most, Travel.Sample(T, MakeArrayView({ 0.2f, Joint + ((k & 1) ? 0.003f : -0.003f) }), Window));
		}
		TestTrue(*FString::Printf(TEXT("%.0f fps: a joint trembling 0.003 rad either way reads %.4f at most"), 1.0 / Dt, Most), Most > 0.005 && Most <= 0.0125);
		// Another set of joints, or the clock run back: begun again.
		TestTrue(TEXT("another set of joints: begun again"), Travel.Sample(T, MakeArrayView({ 5.0f }), Window) == 0.0);
		TestTrue(TEXT("...and read from there, over the time gone by"), FMath::IsNearlyEqual(Travel.Sample(T + Dt, MakeArrayView({ 5.05f }), Window), 0.05 / Dt, 1.0e-3 * 0.05 / Dt));
		TestTrue(TEXT("the clock run back: begun again"), Travel.Sample(T - 10.0, MakeArrayView({ 9.0f }), Window) == 0.0);
		Travel.Reset();
		TestTrue(TEXT("reset: begun again"), Travel.Sample(T, MakeArrayView({ 7.0f }), Window) == 0.0);
		TestTrue(TEXT("no window, no reading"), Travel.Sample(T + Dt, MakeArrayView({ 8.0f }), 0.0) == 0.0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopRestWatch, "Ramms.Stop.Latch.RestWatch", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopRestWatch::RunTest(const FString& Parameters)
{
	using namespace RammsStopLatchTests;
	FRammsStopSettings Settings; // 0.5 s under 2 cm/s, 2 deg/s, 0.2 rad/s; slipping after 5 s
	{
		// Braking from 60 cm/s to rest over a second, then standing: at rest half a second after it stopped, not before.
		FRestWatch W;
		W.Reset(0.0);
		double X = 0.0, T = 100.0, RestAt = -1.0;
		for (int32 k = 0; k < 200; ++k)
		{
			const double Speed = FMath::Max(0.0, 60.0 - 60.0 * (T - 100.0));
			X += Speed * 0.0625;
			T += 0.0625;
			W.Sample(T, FVector(X, 0.0, 0.0), 0.0, 0.0, Settings);
			if (RestAt < 0.0 && W.IsAtRest(Settings))
			{
				RestAt = T - 100.0;
			}
		}
		// (At rest is half a second in which it moved under a centimetre: the last tenths of the braking count.)
		TestTrue(*FString::Printf(TEXT("at rest %.2f s in: within half a second or so of stopping at 1.0 s, not before"), RestAt), RestAt >= 1.3 && RestAt <= 1.7);
		TestTrue(TEXT("a robot that stopped is not slipping"), !W.IsSlipping(Settings));
	}
	{
		// Standing still from the start: at rest after half a second of samples, never taken to slip (the watch's
		// first sample is where its clock starts, whatever the clock reads).
		FRestWatch W;
		W.Reset(0.0);
		bool bEarly = false, bSlipped = false;
		for (int32 k = 0; k < 40; ++k)
		{
			W.Sample(5000.0 + 0.0625 * k, FVector(10.0, 20.0, 0.0), 30.0, 0.0, Settings);
			bEarly |= k < 7 && W.IsAtRest(Settings);
			bSlipped |= W.IsSlipping(Settings);
		}
		TestTrue(TEXT("standing: at rest, but not before half a second of it"), W.IsAtRest(Settings) && !bEarly);
		TestTrue(TEXT("standing: never taken to slip"), !bSlipped);
	}
	{
		// Creeping at 6 cm/s on brakes that do not hold: never at rest; slipping from five seconds on.
		FRestWatch W;
		W.Reset(0.0);
		double SlipAt = -1.0;
		bool   bRest = false;
		for (int32 k = 0; k < 160; ++k)
		{
			const double T = 0.0625 * k;
			W.Sample(T, FVector(6.0 * T, 0.0, 0.0), 0.0, 0.0, Settings);
			bRest |= W.IsAtRest(Settings);
			if (SlipAt < 0.0 && W.IsSlipping(Settings))
			{
				SlipAt = T;
			}
		}
		TestTrue(*FString::Printf(TEXT("creeping: never at rest, slipping from %.2f s"), SlipAt), !bRest && SlipAt >= 4.9 && SlipAt <= 5.2);
		FRammsStopSettings Never = Settings;
		Never.SlipResetSeconds = 0.0f;
		TestTrue(TEXT("with the exception off it is never taken to slip"), !W.IsSlipping(Never));
	}
	{
		// A chassis at rest with a joint still moving, or turning on the spot, is not at rest.
		FRestWatch W;
		W.Reset(0.0);
		for (int32 k = 0; k < 20; ++k)
		{
			W.Sample(0.0625 * k, FVector::ZeroVector, 0.0, 0.5, Settings);
		}
		TestTrue(TEXT("a joint moving at 0.5 rad/s: not at rest"), !W.IsAtRest(Settings));
		FRestWatch Turning;
		Turning.Reset(0.0);
		for (int32 k = 0; k < 20; ++k)
		{
			Turning.Sample(0.0625 * k, FVector::ZeroVector, 10.0 * 0.0625 * k, 0.0, Settings);
		}
		TestTrue(TEXT("turning on the spot at 10 deg/s: not at rest"), !Turning.IsAtRest(Settings));
		// Standing, its place and heading read with a little noise 120 times a second (2 cm/s and more from one
		// sample to the next): at rest.
		FRestWatch Noisy;
		Noisy.Reset(0.0);
		for (int32 k = 0; k < 240; ++k)
		{
			Noisy.Sample(7.0 + k / 120.0, FVector((k & 1) ? 0.02 : -0.02, (k % 3) == 0 ? 0.02 : 0.0, 0.0), (k & 1) ? 0.01 : -0.01, 0.0, Settings);
		}
		TestTrue(*FString::Printf(TEXT("a pose that trembles (read as %.2f cm/s, %.2f deg/s): at rest"), Noisy.SpeedCmS, Noisy.YawRateDegS), Noisy.IsAtRest(Settings));
		// A clock that does not advance judges nothing new.
		FRestWatch Paused;
		Paused.Reset(0.0);
		for (int32 k = 0; k < 20; ++k)
		{
			Paused.Sample(3.0, FVector::ZeroVector, 0.0, 0.0, Settings);
		}
		TestTrue(TEXT("a paused clock: no rest is counted"), !Paused.IsAtRest(Settings));
	}
	{
		// A simulation reset under a stop that stays: the watch starts over, and its first sample is a pose from before
		// the reset (unlocked, the poses' clock can be a frame behind the reset), at 8 s; the clock then begins again at
		// 0. Standing at its start, it is at rest half a second into the clock begun again -- not once that clock has
		// passed 8 s.
		FRestWatch W;
		W.Reset(0.0);
		W.Sample(8.0, FVector(400.0, 0.0, 0.0), 0.0, 0.0, Settings);
		double RestAt = -1.0;
		for (int32 k = 1; k < 40 && RestAt < 0.0; ++k)
		{
			W.Sample(0.0333 * k, FVector(100.0, 0.0, 0.0), 0.0, 0.0, Settings);
			if (W.IsAtRest(Settings))
			{
				RestAt = 0.0333 * k;
			}
		}
		TestTrue(*FString::Printf(TEXT("the clock gone back: begun again from it, at rest %.2f s in"), RestAt), RestAt >= 0.5 && RestAt <= 0.6);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopStatusWords, "Ramms.Stop.Latch.Status", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopStatusWords::RunTest(const FString& Parameters)
{
	using namespace RammsStopLatchTests;
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Fault;
	FStatus					  S;
	TestTrue(TEXT("running: Ready, and nothing to look at"), StatusLine(S, Severity) == TEXT("Ready") && Severity == ERammsControlTextSeverity::Info);
	S.State = ERammsStopState::EmergencyStop;
	S.bStill = false;
	S.SpeedCmS = 34.0;
	TestTrue(TEXT("e-stop, still moving: braking, with the speed, a fault"), StatusLine(S, Severity).Contains(TEXT("braking (34 cm/s)")) && Severity == ERammsControlTextSeverity::Fault);
	S.bStill = true;
	TestTrue(TEXT("e-stop at rest: reset to go on"), StatusLine(S, Severity).Contains(TEXT("Reset to go on")));
	S.bInputHeld = true;
	TestTrue(TEXT("e-stop at rest with the stick held: let go first"), StatusLine(S, Severity).Contains(TEXT("Let go of the stick")));
	S.Note = TEXT("Not reset: drive.forward (Gamepad) is held off centre");
	S.bNoteIsRefusal = true;
	TestTrue(TEXT("a refusal is said"), StatusLine(S, Severity).Contains(TEXT("Not reset: drive.forward")));
	S = FStatus();
	S.State = ERammsStopState::EmergencyStop;
	S.bStill = false;
	S.bSlipping = S.bSlipWaived = true;
	S.SpeedCmS = 6.0;
	TestTrue(TEXT("slipping is said, and that a reset lets the drive hold it"), StatusLine(S, Severity).Contains(TEXT("not holding")) && StatusLine(S, Severity).Contains(TEXT("Reset to let the drive hold it")));
	S = FStatus();
	S.State = ERammsStopState::PowerLost;
	TestTrue(TEXT("power lost: restore power"), StatusLine(S, Severity).Contains(TEXT("Restore power")) && Severity == ERammsControlTextSeverity::Fault);
	S.State = ERammsStopState::PowerLostEmergencyStop;
	TestTrue(TEXT("both: restore, then reset"), StatusLine(S, Severity).Contains(TEXT("restore power, then reset")));
	S.bRestoreAsked = true;
	S.Waiting = TEXT("drive.forward (Gamepad) is held off centre");
	TestTrue(TEXT("a pending restore says what it waits for"), StatusLine(S, Severity).Contains(TEXT("waiting")) && StatusLine(S, Severity).Contains(TEXT("drive.forward")));
	return true;
}

// Catches: a hold watch that takes braking from speed, or a robot rocking back on its springs after a stop, for a slide;
// one that misses a slide that keeps its speed or gains; a joint's run-on to its setpoint or its trembling taken for one
// giving way; a joint that falls (fast, or slowly) not said, or no longer said once it has stopped falling.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopHoldWatch, "Ramms.Stop.Latch.HoldWatch", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopHoldWatch::RunTest(const FString& Parameters)
{
	using namespace RammsStopLatchTests;
	const double Dt = 1.0 / 30.0;
	const float	 NoJoints[1] = { 0.0f };
	{
		// Braked from 100 cm/s at 400 cm/s^2: never a slide; said to brake from the first frames.
		FHoldWatch W;
		double	   X = 0.0, V = 100.0;
		bool	   bEver = false, bBrakingEarly = true;
		for (int32 k = 0; k <= 90; ++k)
		{
			W.Sample(k * Dt, FVector(X, 0.0, 0.0), NoJoints);
			bEver |= W.bSliding;
			if (k >= 3 && V > 0.0)
			{
				bBrakingEarly &= W.bSlowing;
			}
			X += V * Dt;
			V = FMath::Max(0.0, V - 400.0 * Dt);
		}
		TestFalse(TEXT("braking from speed is not a slide"), bEver);
		TestTrue(TEXT("...and it is said to brake from its first frames, while it slows"), bBrakingEarly);
	}
	{
		// At rest, then rocking back 4 cm over 0.35 s (Gen1 on its sprung translators), then at rest: never a slide.
		FHoldWatch W;
		bool	   bEver = false;
		for (int32 k = 0; k <= 90; ++k)
		{
			const double T = k * Dt;
			const double U = FMath::Clamp((T - 0.6) / 0.35, 0.0, 1.0);
			W.Sample(T, FVector(-2.0 * (1.0 - FMath::Cos(PI * U)), 0.0, 0.0), NoJoints);
			bEver |= W.bSliding;
		}
		TestFalse(TEXT("rocking back after the stop is not a slide"), bEver);
	}
	{
		// At rest on an 8 deg slope, then sliding down it at a steady 10 cm/s from 1 s: said, and within a second.
		FHoldWatch W;
		double	   SaidAt = -1.0;
		for (int32 k = 0; k <= 90; ++k)
		{
			const double T = k * Dt;
			const double Slid = 10.0 * FMath::Max(0.0, T - 1.0);
			W.Sample(T, FVector(Slid * 0.990, 0.0, -Slid * 0.139), NoJoints);
			if (W.bSliding && SaidAt < 0.0)
			{
				SaidAt = T;
			}
		}
		TestTrue(*FString::Printf(TEXT("a steady slide is said, within a second of it starting (at %.2f s)"), SaidAt), SaidAt > 1.0 && SaidAt <= 2.0);
		TestFalse(TEXT("...steady: not gaining speed"), W.bGaining);
	}
	{
		// At rest, then moving 10 cm/s across level ground, neither onward (it stood) nor downhill: the robot pushed, or
		// its springs settling -- not its brakes failing.
		FHoldWatch W;
		bool	   bEver = false;
		for (int32 k = 0; k <= 90; ++k)
		{
			const double T = k * Dt;
			W.Sample(T, FVector(10.0 * FMath::Max(0.0, T - 1.0), 0.0, 0.0), NoJoints);
			bEver |= W.bSliding;
		}
		TestFalse(TEXT("moving across level ground, neither onward nor downhill, is not a slide"), bEver);
	}
	{
		// Stopped heading down 12 deg, coming back up 7.6 cm at up to 14 cm/s as its rear wheels come down (Gen1): never
		// a slide.
		FHoldWatch W;
		bool	   bEver = false;
		double	   X = 0.0, V = 120.0;
		for (int32 k = 0; k <= 90; ++k)
		{
			const double T = k * Dt;
			const double Back = 7.6 * 0.5 * (1.0 - FMath::Cos(PI * FMath::Clamp((T - 1.0) / 0.8, 0.0, 1.0)));
			W.Sample(T, FVector((X - Back) * 0.978, 0.0, -(X - Back) * 0.208), NoJoints);
			bEver |= W.bSliding;
			X += V * Dt;
			V = FMath::Max(0.0, V - 300.0 * Dt);
		}
		TestFalse(TEXT("coming back up the slope after a stop heading down it is not a slide"), bEver);
	}
	{
		// Joints: one runs on 0.05 to its setpoint in the first 0.1 s, one trembles 0.005 about where it stands, one
		// moving at 13 a second as the stop latches runs on 0.96 (a translator, frame-locked: held where it cannot slip,
		// so not judged); all held. One falls at 1 rad/s from 0.6 s until it meets its end stop at 1.6 s; one drifts at
		// 0.15 rad/s; one falls at 2 rad/s from the latch.
		FHoldWatch W;
		const bool Judged[6] = { true, true, true, true, false, true };
		W.SetJudged(Judged);
		double EarlyAt = -1.0;
		bool   bHeldGave = false;
		double FellAt = -1.0, DriftAt = -1.0;
		for (int32 k = 0; k <= 150; ++k)
		{
			const double T = k * Dt;
			const float	 Values[6] = { static_cast<float>(0.05 * FMath::Min(1.0, T / 0.1)), static_cast<float>((k & 1) ? 0.005 : -0.005),
				 static_cast<float>(FMath::Clamp(T - 0.6, 0.0, 1.0)), static_cast<float>(0.15 * T), static_cast<float>(FMath::Min(0.96, 13.0 * T)),
				 static_cast<float>(FMath::Min(1.5, 2.0 * T)) };
			W.Sample(T, FVector::ZeroVector, Values);
			if (W.GaveWay[5] && EarlyAt < 0.0)
			{
				EarlyAt = T;
			}
			bHeldGave |= W.GaveWay[0] || W.GaveWay[1] || W.GaveWay[4];
			if (W.GaveWay[2] && FellAt < 0.0)
			{
				FellAt = T;
			}
			if (W.GaveWay[3] && DriftAt < 0.0)
			{
				DriftAt = T;
			}
		}
		TestFalse(TEXT("a joint's run-on (to its setpoint, or from speed), or its trembling, is holding"), bHeldGave);
		TestTrue(*FString::Printf(TEXT("a joint falling is said within 0.3 s of it starting to fall (at %.2f s)"), FellAt), FellAt > 0.6 && FellAt <= 0.9);
		TestTrue(TEXT("...and still said once it has met its end stop"), W.GaveWay[2] && W.FromLatch[2] > 0.99f);
		TestTrue(*FString::Printf(TEXT("a slow drift is said once it has gone a quarter (at %.2f s)"), DriftAt), DriftAt > 0.3 && DriftAt <= 2.5);
		TestTrue(*FString::Printf(TEXT("a joint falling from the latch is said within a fifth of a second (at %.2f s)"), EarlyAt), EarlyAt > 0.0 && EarlyAt <= 0.2);
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
