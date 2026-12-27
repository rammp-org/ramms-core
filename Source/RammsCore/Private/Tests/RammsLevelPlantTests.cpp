// Tests for what every plant of the level assist shares (Private/Level/
// RammsLevelPlant.h): which wheel bears what, from what the robot's physics
// says it stands on. (The Gen1's own plant: RammsLevelGen1PlantTests.cpp. The
// law's own tests are rammp-mobility's.)

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "Level/RammsLevelPlant.h"
#include "RammsActuationBackend.h"

#if WITH_DEV_AUTOMATION_TESTS

// Catches: a body's load given to the wrong wheel, to a wheel it is nowhere
// near, or counted twice.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelPlantLoadsByPlace,
	"Ramms.Level.Plant.ABodysLoadIsTheWheelsItBearsAt",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelPlantLoadsByPlace::RunTest(const FString& Parameters)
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
	if (TestEqual(TEXT("One load per wheel"), rammp::count(Loads), 4))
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
		TestTrue(TEXT("By place: a wheel pushed against a kerb's face bears on no ground; one set down bears its load"), rammp::count(ByPlace) == 4 && ByPlace[3] == 0.0 && ByPlace[2] == 90.0);
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
