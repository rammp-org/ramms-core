// The curbs the bench makes up, and the robot standing before them (planner_input.h).
#include "planner_input.h"

#include "Curb/RammsCurbExecutor.h"

#include <cstdio>

using namespace RammsCurb;

namespace
{
	int GFailed = 0;

	void Say(bool bOk, const char* Format, double A, double B)
	{
		if (!bOk)
		{
			std::printf("FAIL  ");
			std::printf(Format, A, B);
			std::printf("\n");
			++GFailed;
		}
	}
	/** The least distance (cm) of a wheel's bottom over the near surface, and the most. */
	FVector2D Gaps(const FPlannerInput& In)
	{
		FVector2D	 Out(1e9, -1e9);
		const double P = FMath::DegreesToRadians(In.AttitudeDeg.X), R = FMath::DegreesToRadians(In.AttitudeDeg.Y);
		for (int32 i = 0; i < In.Legs.Num(); ++i)
		{
			const FChassisFrame F = ChassisFrameFrom(FVector(In.Heading.X, In.Heading.Y, 0.0), P, R, FVector(In.Origin.X, In.Origin.Y, In.OriginZ), FVector::ZeroVector);
			const FVector		W = F.ToWorld(FVector(In.Legs[i].Measured.X, In.Model.Legs[i].Y, In.Legs[i].Measured.Y));
			const FVector2D		G = In.Terrain.Near.Gradient;
			const double		Gap = (W.Z - In.Terrain.Near.HeightAt(FVector2D(W.X, W.Y))) / std::sqrt(1.0 + G.SizeSquared()) - In.Model.Legs[i].RadiusCm;
			Out.X = FMath::Min(Out.X, Gap);
			Out.Y = FMath::Max(Out.Y, Gap);
		}
		return Out;
	}
} // namespace

int main()
{
	// A robot pitched on level ground, its legs as long as that takes: it stands as well before a curb, on any slope, whichever way it was
	// heading. (Stood flat there, with the legs of its pitched stance, its rear wheels were in the air.)
	FPlannerInput Pitched = CurbBench::MadeUpRobot();
	Pitched.AttitudeDeg = FVector2D(3.5, 0.0);
	for (int32 i = 0; i < Pitched.Legs.Num(); ++i)
	{
		FVector2D& Leg = Pitched.Legs[i].Measured;
		Leg.Y -= Leg.X * std::tan(FMath::DegreesToRadians(3.5));
	}
	const FVector2D Was = Gaps(Pitched), Flat = Gaps(CurbBench::MadeUpRobot()); // (its wheels are pressed in by their preloads)
	Say(FMath::Abs(Was.X - Flat.X) < 0.1 && FMath::Abs(Was.Y - Flat.Y) < 0.1, "it stands on its wheels to begin with: %.2f to %.2f cm", Was.X, Was.Y);
	FPlannerInput Turned = Pitched;
	Turned.Heading = FVector2D(0.6, 0.8);
	for (const FPlannerInput& Robot : { Pitched, Turned })
	{
		for (const double Rise : { 0.0, 4.0, -4.0 })
		{
			for (const double Side : { 0.0, 3.0 })
			{
				FPlannerInput	 In = Robot;
				CurbBench::FCurb Curb;
				Curb.StepCm = 12.0;
				Curb.ApproachDeg = 10.0;
				Curb.NearDeg = Curb.FarDeg = FVector2D(Rise, Side);
				CurbBench::StandBefore(Curb, In);
				const FVector2D Is = Gaps(In);
				Say(FMath::Abs(Is.X - Was.X) < 0.15 && FMath::Abs(Is.Y - Was.Y) < 0.15, "its wheels as far off the ground as they were: %.2f to %.2f cm", Is.X, Is.Y);
				Say(FMath::Abs(In.AttitudeDeg.X - 3.5 - (Rise * std::cos(FMath::DegreesToRadians(10.0)) - Side * std::sin(FMath::DegreesToRadians(10.0)))) < 0.1,
					"its pitch over the slope kept: %.2f deg on a slope of %.0f", In.AttitudeDeg.X, Rise);
			}
		}
	}
	// One that stood on a slope stands flat on level ground.
	FPlannerInput	 Sloped = CurbBench::MadeUpRobot();
	CurbBench::FCurb Slope, Level;
	Slope.NearDeg = Slope.FarDeg = FVector2D(5.0, 2.0);
	Slope.StepCm = Level.StepCm = 10.0;
	CurbBench::StandBefore(Slope, Sloped);
	CurbBench::StandBefore(Level, Sloped);
	const double Stood = CurbBench::MadeUpRobot().OriginZ;
	Say(FMath::Abs(Sloped.OriginZ - Stood) < 1e-9, "from a slope to level ground: %.3f cm high, not %.3f", Sloped.OriginZ, Stood);
	Say(Sloped.AttitudeDeg.Size() < 1e-9, "from a slope to level ground: %.3f deg of pitch, %.3f of roll", Sloped.AttitudeDeg.X, Sloped.AttitudeDeg.Y);
	std::printf(GFailed ? "%d wrong\n" : "the curbs are as they should be\n", GFailed);
	return GFailed ? 1 : 0;
}
