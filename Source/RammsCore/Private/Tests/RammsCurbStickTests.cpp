// Tests for the crossing's stick on the control surface (Private/Curb/RammsCurbAssist): handed back at Done, drive.forward is made to
// come back to centre where the stick is held at all backward, and the stick's X is paired as the mode handed back to pairs it.
//
// What the rider's stick means to a crossing, tick by tick, is the library's (rammp_curb/stick.hpp), and tested there.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "Curb/RammsCurbAssist.h"
#include "RammsControlIds.h"
#include "RammsControlInputResolve.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	/** A continuous drive control paired with Pair (none: unpaired). */
	FRammsControlAxis HandBackAxis(FName Id, FName Pair)
	{
		FRammsControlAxis Axis;
		Axis.Id = Id;
		Axis.Kind = ERammsControlKind::Continuous;
		Axis.PairedAxis = Pair;
		return Axis;
	}

	/** What a gamepad's drive stick (X turn, Y forward, Z turn: the drive map's
	 *  binding) feeds on Surface, as "x|y|z". */
	FString HandBackStickOn(const FRammsControlSurface& Surface)
	{
		TArray<FName> Ids[3] = { { RammsControlIds::Drive::Turn() }, { RammsControlIds::Drive::Forward() }, { RammsControlIds::Drive::Turn() } };
		RammsControlInput::ResolveStick(Surface, RammsControlIds::Drive::Forward(), Ids);
		TArray<FString> Parts;
		for (const TArray<FName>& Axis : Ids)
		{
			TArray<FString> Names;
			for (const FName& Id : Axis)
			{
				Names.Add(Id.ToString());
			}
			Parts.Add(FString::Join(Names, TEXT(",")));
		}
		return FString::Join(Parts, TEXT("|"));
	}
} // namespace

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbStickHandBack,
	"Ramms.Curb.Stick.HandBack",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbStickHandBack::RunTest(const FString& Parameters)
{
	// The re-centre, as a gamepad stick's forward axis takes it
	// (URammsControlInputComponent): asked while the stick is held, nothing
	// passes to drive.forward until it has come back within the centre band;
	// then the stick drives again. Asked while not held, nothing waits.
	{
		bool  bAwait = false;
		int32 Seen = 0;
		TestTrue(TEXT("asked while held back: waits"), RammsControlInput::TakeCentreRequest(1, Seen, true, bAwait) && bAwait);
		TestEqual(TEXT("asked: seen"), Seen, 1);
		TestEqual(TEXT("held back: nothing to drive.forward"), RammsControlInput::StepCentre(bAwait, -0.8f), 0.0f);
		TestEqual(TEXT("back and to the side: nothing"), RammsControlInput::StepCentre(bAwait, -0.5f), 0.0f);
		TestTrue(TEXT("still waiting"), bAwait);
		TestEqual(TEXT("back to centre: nothing yet"), RammsControlInput::StepCentre(bAwait, 0.05f), 0.0f);
		TestFalse(TEXT("back to centre: the wait over"), bAwait);
		TestEqual(TEXT("then pushed: the stick drives"), RammsControlInput::StepCentre(bAwait, -0.6f), -0.6f);
		TestFalse(TEXT("the same ask again: nothing new"), RammsControlInput::TakeCentreRequest(1, Seen, true, bAwait) || bAwait);
		TestFalse(TEXT("asked while not held: only noted"), RammsControlInput::TakeCentreRequest(2, Seen, false, bAwait) || bAwait);
		TestEqual(TEXT("asked while not held: seen"), Seen, 2);
	}

	// The stick's X on the crossing's surface (StickPairs) as on the surface of
	// the mode it took the robot from: the same control, so that a stick held
	// to the side through the take-over and the hand-back never waits for
	// centre, and drives on into the mode at Done.
	const FName Forward = RammsControlIds::Drive::Forward();
	const FName Turn = RammsControlIds::Drive::Turn();
	const FName Strafe = RammsControlIds::Drive::Strafe();
	auto		CurbSurface = [&](FName SideAxis) {
		   const RammsCurb::FStickPairs Pairs = RammsCurb::StickPairs(SideAxis);
		   FRammsControlSurface			Out;
		   Out.Add(HandBackAxis(Forward, Pairs.Forward));
		   Out.Add(HandBackAxis(Turn, Pairs.Turn));
		   Out.Add(HandBackAxis(Strafe, Pairs.Strafe));
		   return Out;
	};
	FRammsControlSurface Differential;
	Differential.Add(HandBackAxis(Forward, Turn));
	Differential.Add(HandBackAxis(Turn, Forward));
	FRammsControlSurface Holonomic;
	Holonomic.Add(HandBackAxis(Forward, Strafe));
	Holonomic.Add(HandBackAxis(Strafe, Forward));
	Holonomic.Add(HandBackAxis(Turn, NAME_None));
	const FString OnDifferential = HandBackStickOn(Differential), OnHolonomic = HandBackStickOn(Holonomic);
	const FString CurbFromDifferential = HandBackStickOn(CurbSurface(Turn)), CurbFromHolonomic = HandBackStickOn(CurbSurface(Strafe));
	TestTrue(FString::Printf(TEXT("from a differential drive: X turns there (%s)"), *OnDifferential), OnDifferential.StartsWith(TEXT("drive.turn|drive.forward")));
	TestTrue(FString::Printf(TEXT("from a holonomic drive: X strafes there (%s)"), *OnHolonomic), OnHolonomic.StartsWith(TEXT("drive.strafe|drive.forward")));
	TestEqual(TEXT("a crossing from a differential drive: X turns in it too"), CurbFromDifferential.Left(CurbFromDifferential.Find(TEXT("|"))),
		FString(TEXT("drive.turn")));
	TestEqual(TEXT("a crossing from a holonomic drive: X strafes in it too"), CurbFromHolonomic.Left(CurbFromHolonomic.Find(TEXT("|"))),
		FString(TEXT("drive.strafe")));
	TestEqual(TEXT("a crossing from nothing paired: X turns"), HandBackStickOn(CurbSurface(NAME_None)), CurbFromDifferential);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
