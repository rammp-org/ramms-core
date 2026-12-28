// The curbs the bench makes up, and the robot standing before them (planner_input.h).
#include "planner_input.h"

#include "rammp_curb/executor.hpp"
#include "rammp_math/math.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>

using rammp::Vec2d;
using rammp::Vec3d;
using namespace rammp::curb;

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
	Vec2d Gaps(const PlannerInput& In)
	{
		Vec2d		 Out(1e9, -1e9);
		const double P = rammp::deg_to_rad(In.attitude_deg.x()), R = rammp::deg_to_rad(In.attitude_deg.y());
		for (int i = 0; i < rammp::count(In.legs); ++i)
		{
			const ChassisFrame F = chassis_frame_from(Vec3d(In.heading.x(), In.heading.y(), 0.0), P, R, Vec3d(In.origin.x(), In.origin.y(), In.origin_z), Vec3d{});
			const Vec3d		   W = F.to_world(Vec3d(In.legs[i].measured.x(), In.model.legs[i].y, In.legs[i].measured.y()));
			const Vec2d		   G = In.terrain.near_side.gradient;
			const double	   Gap = (W.z() - In.terrain.near_side.height_at(Vec2d(W.x(), W.y()))) / std::sqrt(1.0 + G.magnitude_squared()) - In.model.legs[i].radius_cm;
			Out = Vec2d(rammp::min(Out.x(), Gap), rammp::max(Out.y(), Gap));
		}
		return Out;
	}
} // namespace

int main()
{
	// A robot pitched on level ground, its legs as long as that takes: it stands as well before a curb, on any slope, whichever way it was
	// heading. (Stood flat there, with the legs of its pitched stance, its rear wheels were in the air.)
	PlannerInput Pitched = CurbBench::MadeUpRobot();
	Pitched.attitude_deg = Vec2d(3.5, 0.0);
	for (int i = 0; i < rammp::count(Pitched.legs); ++i)
	{
		Vec2d& Leg = Pitched.legs[i].measured;
		Leg = Vec2d(Leg.x(), Leg.y() - Leg.x() * std::tan(rammp::deg_to_rad(3.5)));
	}
	const Vec2d Was = Gaps(Pitched), Flat = Gaps(CurbBench::MadeUpRobot()); // (its wheels are pressed in by their preloads)
	Say(std::fabs(Was.x() - Flat.x()) < 0.1 && std::fabs(Was.y() - Flat.y()) < 0.1, "it stands on its wheels to begin with: %.2f to %.2f cm", Was.x(), Was.y());
	PlannerInput Turned = Pitched;
	Turned.heading = Vec2d(0.6, 0.8);
	for (const PlannerInput& Robot : { Pitched, Turned })
	{
		for (const double Rise : { 0.0, 4.0, -4.0 })
		{
			for (const double Side : { 0.0, 3.0 })
			{
				PlannerInput	 In = Robot;
				CurbBench::FCurb Curb;
				Curb.StepCm = 12.0;
				Curb.ApproachDeg = 10.0;
				Curb.NearDeg = Curb.FarDeg = Vec2d(Rise, Side);
				CurbBench::StandBefore(Curb, In);
				const Vec2d Is = Gaps(In);
				Say(std::fabs(Is.x() - Was.x()) < 0.15 && std::fabs(Is.y() - Was.y()) < 0.15, "its wheels as far off the ground as they were: %.2f to %.2f cm", Is.x(), Is.y());
				Say(std::fabs(In.attitude_deg.x() - 3.5 - (Rise * std::cos(rammp::deg_to_rad(10.0)) - Side * std::sin(rammp::deg_to_rad(10.0)))) < 0.1,
					"its pitch over the slope kept: %.2f deg on a slope of %.0f", In.attitude_deg.x(), Rise);
			}
		}
	}
	// One that stood on a slope stands flat on level ground.
	PlannerInput	 Sloped = CurbBench::MadeUpRobot();
	CurbBench::FCurb Slope, Level;
	Slope.NearDeg = Slope.FarDeg = Vec2d(5.0, 2.0);
	Slope.StepCm = Level.StepCm = 10.0;
	CurbBench::StandBefore(Slope, Sloped);
	CurbBench::StandBefore(Level, Sloped);
	const double Stood = CurbBench::MadeUpRobot().origin_z;
	Say(std::fabs(Sloped.origin_z - Stood) < 1e-9, "from a slope to level ground: %.3f cm high, not %.3f", Sloped.origin_z, Stood);
	Say(rammp::length(Sloped.attitude_deg) < 1e-9, "from a slope to level ground: %.3f deg of pitch, %.3f of roll", Sloped.attitude_deg.x(), Sloped.attitude_deg.y());

	// A field of the tuning by either name it has, and what is none.
	rammp::curb::Tuning Tuning;
	Say(CurbBench::SetTuning(Tuning, "LegSpeed", "41") && Tuning.leg_speed == 41.0f, "RammsCore's name: %.1f, not %.1f", Tuning.leg_speed, 41.0);
	Say(CurbBench::SetTuning(Tuning, "leg_speed", "42") && Tuning.leg_speed == 42.0f, "the library's name: %.1f, not %.1f", Tuning.leg_speed, 42.0);
	Say(CurbBench::SetTuning(Tuning, "bAllowPlannedStop", "false") && !Tuning.allow_planned_stop, "a switch: %.0f, not %.0f", Tuning.allow_planned_stop, 0.0);
	Say(CurbBench::SetTuning(Tuning, "CenterOfMass", "1,2,3") && Tuning.center_of_mass.z() == 3.0, "a vector: %.1f, not %.1f", Tuning.center_of_mass.z(), 3.0);
	Say(!CurbBench::SetTuning(Tuning, "NoSuchField", "1") && !CurbBench::SetTuning(Tuning, "LegSpeed", "fast"), "no such field, no number (%.0f %.0f)", 0.0, 0.0);
	std::printf(GFailed ? "%d wrong\n" : "the curbs and the names are as they should be\n", GFailed);
	return GFailed ? 1 : 0;
}
