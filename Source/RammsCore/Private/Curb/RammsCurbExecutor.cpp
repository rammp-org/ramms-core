// Copyright Epic Games, Inc. All Rights Reserved.

#include "Curb/RammsCurbExecutor.h"
#include "Curb/RammsCurbLoadShare.h"

#include "Curb/RammsCurbRunStats.h"
#include "Curb/RammsCurbStick.h"
#include "Curb/RammsCurbTerrainFit.h"
#include "HAL/IConsoleManager.h"
#include "RammsMotionProfile.h"

namespace RammsCurb
{
	namespace
	{
		TAutoConsoleVariable<int32> CVarCurbLiftWalk(TEXT("Ramms.Curb.LiftWalk"), 1,
			TEXT("Development: 1 (the default) a rising centre wheel's deadline, and its touch distance for the hard braking cap, take "
				 "the walk the plan has it make while it rises; 0 the wheel taken to move with the chassis, as before. Kept for "
				 "comparison."),
			ECVF_Default);

		bool LiftWalkOn()
		{
			return CVarCurbLiftWalk.GetValueOnAnyThread() != 0;
		}

		TAutoConsoleVariable<int32> CVarCurbFinishWalkLagModel(TEXT("Ramms.Curb.FinishWalkLagModel"), 1,
			TEXT("1 (the default): into the finish stance, a centre wheel walking to the stance's fore/aft slows the robot only as far "
				 "as it trails its servo lag model -- a 5-bar dragged, not one following its command a servo lag behind (at the walk's "
				 "speed, more than LagFreeCm: the robot braked hard from its speed at every finish, rocking it on a grade). 0: as far "
				 "as it trails its command."),
			ECVF_Default);

		TAutoConsoleVariable<int32> CVarCurbLiftReachWalk(TEXT("Ramms.Curb.LiftReachWalk"), 1,
			TEXT("1 (the default): a centre wheel in the air on its way over (lifting or clear) whose 5-bar cannot reach its swing's top "
				 "(ZTop, the most its clearance profile asks over its window: it is clear only there) at the plan's fore/aft walks ahead "
				 "to the first fore/aft the plan has it at further on in its swing that does -- in the air it carries nothing. The planner weighs each instant's own clearance, "
				 "and may lift a centre wheel where its 5-bar reaches less, walking it on as it nears its window: held there short of its "
				 "top, the braking cap stopped the robot at the window until the plan's walk let it rise. 0: the plan's fore/aft, as "
				 "before."),
			ECVF_Default);

		TAutoConsoleVariable<int32> CVarCurbLiftMarginGuard(TEXT("Ramms.Curb.LiftMarginGuard"), 1,
			TEXT("1 (the default): a lift is let go only where the robot, measured with the wheel up, stands MarginReleaseCm more than "
				 "MinLiveStabilityMarginCm inside the wheels it keeps -- the margin at which a margin hold lets the robot go on -- so "
				 "that no lift leaves the robot in the band a hold would not yet release (a lift begun a tick short of its position "
				 "landed a run's measured margin on the live floor itself). 0: MinLiveStabilityMarginCm, as before."),
			ECVF_Default);

		TAutoConsoleVariable<int32> CVarCurbSeatServesBlockedLift(TEXT("Ramms.Curb.SeatServesBlockedLift"), 1,
			TEXT("1 (the default): while a wheel's lift is refused because the robot, measured with it up, would stand too little inside "
				 "its wheels, the seat is sent for where that leaves the margin the lift needs (and no further back than it is) rather "
				 "than on along its plan. The plan's seat goes by the travel and has the wheel up by then: followed, it took the mass "
				 "back off the wheels that would carry the robot while it crept to the wheel's deadline, and at rest there nothing "
				 "changed any more (a hold, then a fault). 0: the seat follows its plan whatever is blocked."),
			ECVF_Default);
		TAutoConsoleVariable<float> CVarCurbAttitudeIntegralGapCm(TEXT("Ramms.Curb.AttitudeIntegralGapCm"), 0.5f,
			TEXT("The attitude loop's integral is held while a wheel counted as carrying (planted or loading) stands more than this "
				 "(cm) off its surface: the stance is not the one the loop trims, and the integral wound up on a wheel lifted by a "
				 "rocking stance added its own swing to the base's as the stance came back. 0: held on the wheels' states alone, as "
				 "before."),
			ECVF_Default);

		TAutoConsoleVariable<int32> CVarCurbLoadCapLegs(TEXT("Ramms.Curb.LoadCapLegs"), 0,
			TEXT("The load caps (Ramms.Curb.LoadCap): 0 (the default) on the landing legs only (a wheel being set down, or loading); "
				 "1 on every leg carrying the robot as well. A planted leg's share, from the robot model's centre of mass with every "
				 "leg as stiff as the others, can be well under what it carries (the centre of mass near an axle, the robot braking): "
				 "capped at it, the leg cannot hold the base up."),
			ECVF_Default);
		TAutoConsoleVariable<float> CVarCurbLoadCapMargin(TEXT("Ramms.Curb.LoadCapMargin"), 1.0f,
			TEXT("A carrying leg's load cap: (1 + this) times the share of the weight it carries with the others as stiff as it."),
			ECVF_Default);
		TAutoConsoleVariable<float> CVarCurbLoadCapLandingMargin(TEXT("Ramms.Curb.LoadCapLandingMargin"), 1.0f,
			TEXT("A landing leg's load cap: (1 + this) times the share of the weight it will carry once down."), ECVF_Default);
		TAutoConsoleVariable<float> CVarCurbLoadCapFloorN(TEXT("Ramms.Curb.LoadCapFloorN"), 300.0f,
			TEXT("The least load cap (N): a leg's share can be small, and its leg must still hold its wheel on the ground."), ECVF_Default);
		TAutoConsoleVariable<float> CVarCurbLoadCapReleaseCm(TEXT("Ramms.Curb.LoadCapReleaseCm"), 1.5f,
			TEXT("A planted leg held this far (cm) over its command for Ramms.Curb.LoadCapReleaseSeconds, at its cap, has the cap taken "
				 "off until it next lifts (the model's share was too little: it could not carry its wheel)."),
			ECVF_Default);
		TAutoConsoleVariable<float> CVarCurbLoadCapReleaseSeconds(TEXT("Ramms.Curb.LoadCapReleaseSeconds"), 0.3f,
			TEXT("See Ramms.Curb.LoadCapReleaseCm (s)."), ECVF_Default);
		TAutoConsoleVariable<float> CVarCurbLoadCapOffSurfaceCm(TEXT("Ramms.Curb.LoadCapOffSurfaceCm"), 0.5f,
			TEXT("A carrying wheel standing more than this (cm) off its surface carries nothing: left out of the load shares (back in "
				 "under 0.6 of it)."),
			ECVF_Default);
		TAutoConsoleVariable<int32> CVarCurbLoadCapHoldIntegral(TEXT("Ramms.Curb.LoadCapHoldIntegral"), 1,
			TEXT("1 (the default): the attitude loop's integral is held while a carrying leg sits at its load cap (it cannot press "
				 "further, and the integral would wind up against it). 0: not."),
			ECVF_Default);
		TAutoConsoleVariable<int32> CVarCurbLoadCapLog(TEXT("Ramms.Curb.LoadCapLog"), 0,
			TEXT("1: a 'loads:' line every tick -- each leg's state, share, cap, estimated load and how much of the frame it sat at "
				 "its cap. 0 (the default): not."),
			ECVF_Default);
		TAutoConsoleVariable<int32> CVarCurbLoadCapWalkHold(TEXT("Ramms.Curb.LoadCapWalkHold"), 0,
			TEXT("1: a centre wheel carrying the robot that sits at its load cap for half the frame, or carries more than 0.7 of the "
				 "weight, does not walk aft (nor count its loading) until it carries less. 0 (the default): not."),
			ECVF_Default);
		TAutoConsoleVariable<float> CVarCurbLoadTouchN(TEXT("Ramms.Curb.LoadTouchN"), 300.0f,
			TEXT("A wheel being set down near its surface whose leg carries more than this (N, from its motors' efforts; 300 by default) "
				 "has touched down: on ground a little higher than it was seen, at once, rather than when the leg stalls or lifts the "
				 "robot. 0: not used. Without a backend that reads the motors' efforts it does nothing."),
			ECVF_Default);

		/** Of the frame a load motor sat at its load cap, the share at which
		 *  the leg counts as bound by it. */
		constexpr double LoadCapBoundShare = 0.2;

		TAutoConsoleVariable<int32> CVarCurbBiasLoadedWheels(TEXT("Ramms.Curb.BiasLoadedWheels"), 2,
			TEXT("How many wheels planted on a surface say how far it is off its plane (its bias), where each one's leg carries more "
				 "than Ramms.Curb.LoadTouchN: it stands on the ground, and the ground is where its bottom is. 2 by default: the first "
				 "axle down says it for the next one to be set down on. 0, or no loads read: three wheels, whatever they carry (two "
				 "that carry nothing may both float over it)."),
			ECVF_Default);

		TAutoConsoleVariable<int32> CVarCurbAttitudeSlowGentle(TEXT("Ramms.Curb.AttitudeSlowGentle"), 1,
			TEXT("1 (the default): the base off its planned attitude slows the robot braking at MarginHoldDecelShare of Deceleration, "
				 "as the margin hold does -- braking pitches the base onto its front wheels, and at a brisk smoothness's harder "
				 "braking it rocked the base further off as the rear corners lifted. 0: at Deceleration, as before."),
			ECVF_Default);

		TAutoConsoleVariable<int32> CVarCurbLevelInWalkRamp(TEXT("Ramms.Curb.LevelInWalkRamp"), 1,
			TEXT("1 (the default): the centre wheels' walk to the plan's fore/aft in the level-in eases along the level-in's own ramp, "
				 "the ramp no quicker than walks them at CenterShiftSpeed and speeds the walk up and down no harder than the drive's "
				 "Acceleration / Deceleration (a wheel carrying the robot, walked, pushes and then brakes the chassis through its "
				 "5-bar); slowing the robot only as far as they trail their servo lag model. 0: they walk at CenterShiftSpeed from the "
				 "ramp's start (a long loaded walk made in a few ticks at speed tipped the robot over its centre wheels)."),
			ECVF_Default);

		bool LevelInWalkRampOn()
		{
			return CVarCurbLevelInWalkRamp.GetValueOnAnyThread() != 0;
		}

		TAutoConsoleVariable<float> CVarCurbHipAccelWalk(TEXT("Ramms.Curb.HipAccelWalk"), 1.0f,
			TEXT("The share of a 5-bar's hip motors' MaxAcceleration its fore/aft command may ask of them (1, the default: all of it): "
				 "the walk's command changes its rate no harder than turns either hip that hard (RammsCurb::HipWalkAccelCmS2), closing "
				 "on the plan's fore/aft and moving with it, slowing in time for where the plan's walk stops or turns back. 0: its "
				 "rate changes in one tick, as before 2026-11-26 -- a walk that starts, stops or turns back in one tick asks a hip "
				 "for several times its motor's acceleration; each hip's own profile then falls behind its command by a different "
				 "time, the wheel leaves its commanded height for as long, and a leg carrying the robot tips it: on a slope across "
				 "the way, where the two centre wheels walk at different times, the robot rocked from one to the other."),
			ECVF_Default);

		TAutoConsoleVariable<float> CVarCurbWalkSmoothSeconds(TEXT("Ramms.Curb.WalkSmoothSeconds"), 0.1f,
			TEXT("With Ramms.Curb.HipAccelWalk: the plan's fore/aft a centre wheel is walked to is its mean over this long (s, 0.1 the "
				 "default) of travel either side of where the plan is read (a servo lag ahead), at the speed the robot travels. The "
				 "plan's walk has corners -- it starts, stops and turns back between two samples -- which no leg follows; read as its "
				 "mean about the place, a corner is rounded where it stands, the walk beginning that much before it and ending "
				 "that much after, instead of the command falling behind the plan at each corner and the robot being slowed for "
				 "it. 0: the plan's own."),
			ECVF_Default);

		TAutoConsoleVariable<int32> CVarCurbBrakeWalk(TEXT("Ramms.Curb.BrakeWalk"), 1,
			TEXT("Development: 1 (the default) a planted centre wheel's hard braking cap -- or a lifting one's still on the ground, to "
				 "its unloading room -- takes the walk the plan has it make with the travel (WalkedDistance), only the walk it is sure to "
				 "make (WalkAheadCm: none aft for a leg not following its command); 0 the wheel taken to move with the chassis, as "
				 "before. Kept for comparison."),
			ECVF_Default);

		bool BrakeWalkOn()
		{
			return CVarCurbBrakeWalk.GetValueOnAnyThread() != 0;
		}

		TAutoConsoleVariable<int32> CVarCurbEarlyLiftWaits(TEXT("Ramms.Curb.EarlyLiftWaits"), 1,
			TEXT("Development: 1 (the default) a lift due by the time left but short of the plan's position whose permit does not hold "
				 "waits for that position, unblocked; 0 it is blocked (its deadline slowing the robot), as before. Kept for comparison."),
			ECVF_Default);

		bool EarlyLiftWaitsOn()
		{
			return CVarCurbEarlyLiftWaits.GetValueOnAnyThread() != 0;
		}

		TAutoConsoleVariable<int32> CVarCurbLiftAtWindowHeight(TEXT("Ramms.Curb.LiftAtWindowHeight"), 1,
			TEXT("1 (the default): a lifted wheel short of its window is carried to its height over the chassis as the chassis will "
				 "stand when the wheel gets there (the plan's height, as far as the chassis rises by then), not as it stands now -- "
				 "while the chassis rises, aimed over it as it stood, the command overshot and came back down, and the crank's "
				 "profile, braking to meet a command coming back toward it, crawled the rest of the way. 0: over the chassis now, "
				 "as before (development A/B runs)."),
			ECVF_Default);

		bool LiftAtWindowHeightOn()
		{
			return CVarCurbLiftAtWindowHeight.GetValueOnAnyThread() != 0;
		}

		TAutoConsoleVariable<float> CVarCurbSpeedEaseSeconds(TEXT("Ramms.Curb.SpeedEaseSeconds"), 0.25f,
			TEXT("Over 0 (the default 0.25 s): the drive command closes on a speed the plan sets (its own, or the centre wheels' walk) "
				 "with its rate tapering over its last this many seconds -- no faster than (left)/(this) -- instead of at full "
				 "Acceleration / Deceleration up to it: the base's speed loop, a beat behind a command that stopped braking at once, "
				 "carried on braking below it, well under a low command at the end of a long brake. Deadlines, "
				 "holds, level-ins, stops and the stick ramp as before. 0: the plain ramp (development A/B runs)."),
			ECVF_Default);

		double SpeedEaseSeconds()
		{
			return FMath::Max(0.0, static_cast<double>(CVarCurbSpeedEaseSeconds.GetValueOnAnyThread()));
		}

		/** The least share of Acceleration / Deceleration an eased arrival keeps
		 *  (SpeedEaseSeconds), so that it gets there. */
		constexpr double SpeedEaseMinShare = 0.15;

		TAutoConsoleVariable<int32> CVarCurbTakeOverHeldLegs(TEXT("Ramms.Curb.TakeOverHeldLegs"), 1,
			TEXT("Development: 1 (the default) a crossing begins with each leg's command where the controller held it while the plan was "
				 "made (its servo lag model); 0 where the leg measures, as before (a leg settled off its command under load moves the "
				 "stance by that much as the crossing begins). Kept for comparison."),
			ECVF_Default);

		bool TakeOverHeldLegsOn()
		{
			return CVarCurbTakeOverHeldLegs.GetValueOnAnyThread() != 0;
		}

		/** A trapezoid tracker: the command C moving at Cv toward Target, at most
		 *  Speed, its speed changing by at most Accel. */
		void TrackTrapezoid(double& C, double& Cv, double Target, double Speed, double Accel, double Dt)
		{
			const double Gap = Target - C;
			const double Want = FMath::Sign(Gap) * FMath::Min(Speed, FMath::Sqrt(2.0 * Accel * FMath::Abs(Gap)));
			Cv += FMath::Clamp(Want - Cv, -Accel * Dt, Accel * Dt);
			C += Cv * Dt;
			if ((Target - C) * Gap <= 0.0 && FMath::Abs(Cv) <= Accel * Dt * 1.01)
			{
				C = Target;
				Cv = 0.0;
			}
		}

		double StepTowards(double Value, double Target, double MaxStep)
		{
			return Value + FMath::Clamp(Target - Value, -MaxStep, MaxStep);
		}
	} // namespace

	double HipWalkAccelCmS2(const FExecLeg& L, double Share)
	{
		double		 Least = TNumericLimits<double>::Max();
		const double Accels[2] = { L.HipMaxAccel.X, L.HipMaxAccel.Y };
		const double PerX[2] = { FMath::Abs(L.HipTurnPerCmX.X), FMath::Abs(L.HipTurnPerCmX.Y) };
		for (int32 k = 0; k < 2; ++k)
		{
			if (Accels[k] > 0.0 && PerX[k] > 1e-6)
			{
				Least = FMath::Min(Least, Share * Accels[k] / PerX[k]);
			}
		}
		return Share > 0.0 && Least < TNumericLimits<double>::Max() ? Least : 0.0;
	}

	double MeanAbout(TFunctionRef<double(double)> Walk, double SAt, double HalfCm, double StepCm)
	{
		if (!(HalfCm > 0.0))
		{
			return Walk(SAt);
		}
		const int32 Steps = FMath::Clamp(FMath::CeilToInt32(2.0 * HalfCm / FMath::Max(0.1, StepCm)), 2, 64);
		double		Sum = 0.0;
		for (int32 k = 0; k <= Steps; ++k)
		{
			const double X = Walk(SAt - HalfCm + 2.0 * HalfCm * k / Steps);
			Sum += k == 0 || k == Steps ? 0.5 * X : X;
		}
		return Sum / Steps;
	}

	void ShapedStep(double& Cmd, double& Rate, double TargetWas, double Target, double MaxStep, double Accel, double Dt, const double* StopAt)
	{
		if (!(Dt > 0.0))
		{
			return;
		}
		if (!(Accel > 0.0))
		{
			const double Was = Cmd;
			Cmd = StepTowards(Cmd, Target, FMath::Max(0.0, MaxStep));
			Rate = (Cmd - Was) / Dt;
			return;
		}
		double		 Most = FMath::Max(0.0, MaxStep) / Dt;
		const double Short = StopAt ? *StopAt - Cmd : 0.0;
		// (Brought to the place its way ends, where the step would carry it to or past it: it comes there all but
		// at rest, and a command left a hair past its target has to walk back to it.)
		const auto Land = [&]() {
			if (StopAt && Short != 0.0 && (*StopAt - Cmd) * Short <= 0.0)
			{
				Cmd = *StopAt;
				Rate = 0.0;
			}
		};
		if (StopAt)
		{
			// No faster than stops where the target's way ends: the fastest rate
			// this tick may end at and still stop there (as the motion profile
			// plans its own arrivals, RammsMotion::StepToward).
			const double Toward = *StopAt >= Cmd ? 1.0 : -1.0;
			const double Left = FMath::Abs(*StopAt - Cmd) - 0.5 * FMath::Max(0.0, Rate * Toward) * Dt;
			const double Half = 0.5 * Accel * Dt;
			Most = FMath::Min(Most, -Half + FMath::Sqrt(Half * Half + 2.0 * Accel * FMath::Max(0.0, Left)));
		}
		if (Most * Dt <= 1e-9)
		{
			// Held: to rest at the limit, over the mean of the two rates.
			const double Slower = StepTowards(Rate, 0.0, Accel * Dt);
			Cmd += 0.5 * (Rate + Slower) * Dt;
			Rate = Slower;
			Land();
			return;
		}
		RammsMotion::StepTowardMoving(Cmd, Rate, TargetWas, (Target - TargetWas) / Dt, Most, Accel, Dt);
		Land();
	}

	namespace
	{

		/** Whether every attitude Plan calls for inclines the base no more than
		 *  the tuning's MaxPlannedTiltDeg (its total tilt, not pitch and roll
		 *  each); the planner verified it, and a plan from elsewhere (an
		 *  older one, a file) is held to it too. False, with why, where one
		 *  does not. */
		bool PlannedAttitudeWithinLimit(const FCurbSchedule& Plan, const FRammsCurbTuning& Tuning, FString& OutWhy)
		{
			const double Limit = FMath::Max(0.0, static_cast<double>(Tuning.MaxPlannedTiltDeg));
			for (const FScheduleSample& Sm : Plan.Samples)
			{
				const double Incl = InclinationDeg(Sm.PitchDeg, Sm.RollDeg);
				if (Incl > Limit + 1e-3)
				{
					OutWhy = FString::Printf(TEXT("the plan inclines the base %.2f deg at %.0f cm (%+.2f pitch, %+.2f roll), over MaxPlannedTiltDeg %.2f"),
						Incl, Sm.S, Sm.PitchDeg, Sm.RollDeg, Limit);
					return false;
				}
			}
			return true;
		}

		bool IsAirborne(ERammsCurbWheelState State)
		{
			return State == ERammsCurbWheelState::Lifting || State == ERammsCurbWheelState::Clear || State == ERammsCurbWheelState::Planting
				|| State == ERammsCurbWheelState::Held;
		}

		/** The speeding up and braking (cm/s^2) a measured margin is taken at:
		 *  the crossing's, or FPlannerInput::MarginAcceleration / Deceleration
		 *  where more (the plan's margins are taken so too). */
		double MarginAccelOf(const FPlannerInput& In)
		{
			return FMath::Max(static_cast<double>(In.Tuning.Acceleration), In.MarginAcceleration);
		}

		double MarginDecelOf(const FPlannerInput& In)
		{
			return FMath::Max(static_cast<double>(In.Tuning.Deceleration), In.MarginDeceleration);
		}
	} // namespace

	const TCHAR* ExecPhaseName(EExecPhase Phase)
	{
		switch (Phase)
		{
			case EExecPhase::Approach:
				return TEXT("Approach");
			case EExecPhase::Prepare:
				return TEXT("Prepare");
			case EExecPhase::Cross:
				return TEXT("Cross");
			case EExecPhase::Hold:
				return TEXT("Hold");
			case EExecPhase::Settle:
				return TEXT("Settle");
			case EExecPhase::Halted:
				return TEXT("Halted");
			default:
				return TEXT("Done");
		}
	}

	const TCHAR* WheelStateName(ERammsCurbWheelState State)
	{
		switch (State)
		{
			case ERammsCurbWheelState::Planted:
				return TEXT("planted");
			case ERammsCurbWheelState::Lifting:
				return TEXT("lifting");
			case ERammsCurbWheelState::Clear:
				return TEXT("clear");
			case ERammsCurbWheelState::Planting:
				return TEXT("planting");
			case ERammsCurbWheelState::Loading:
				return TEXT("loading");
			default:
				return TEXT("held");
		}
	}

	const TCHAR* ExecTermName(EExecTerm Term)
	{
		switch (Term)
		{
			case EExecTerm::Plan:
				return TEXT("the plan's own speed");
			case EExecTerm::Deadline:
				return TEXT("a wheel's deadline");
			case EExecTerm::LevelIn:
				return TEXT("the level-in");
			case EExecTerm::Track:
				return TEXT("the centre wheels lagging their walk");
			case EExecTerm::PlannedStop:
				return TEXT("a planned stop");
			case EExecTerm::Attitude:
				return TEXT("the base off its planned attitude");
			case EExecTerm::Margin:
				return TEXT("the robot measured too near the edge of its wheels (MinLiveStabilityMarginCm)");
			case EExecTerm::Swing:
				return TEXT("a clear wheel's rim too near the terrain under it");
			case EExecTerm::Operator:
				return TEXT("the rider's stick");
			default:
				return TEXT("the far side unconfirmed (the commit point)");
		}
	}

	FExecutor::FExecutor() = default;
	FExecutor::~FExecutor() = default;

	/** The seat is not sent where the wheels now carrying the robot would
	 *  leave it under the live margin by this much (cm) over the minimum. */
	constexpr double SeatHoldMarginCm = 1.0;
	/** For this long (s) after the level-in reads level the chassis' steady
	 *  offset from its command is still taken from the measure. */
	constexpr double OffsetSettleSeconds = 0.75;
	/** The time constant (s) the steady offset follows the measure with after
	 *  that, while the chassis command is steady on every wheel. */
	constexpr double OffsetFollowSeconds = 0.5;
	/** Settle ends only once the seat is within this (cm) of the plan's end
	 *  fore/aft, sent and measured. */
	namespace
	{
		// A diagnostic: how often the run log takes the centre wheels' fore/aft.
		TAutoConsoleVariable<float> CVarCurbCentreLogCm(TEXT("Ramms.Curb.CentreLogCm"), 10.0f,
			TEXT("Development: the run log takes the centre wheels' fore/aft against the plan (plan, the target walked to, sent, "
				 "measured) every this much travel (cm; 10 by default, 0 every tick)."),
			ECVF_Default);

		TAutoConsoleVariable<int32> CVarCurbFinishCentreLead(TEXT("Ramms.Curb.FinishCentreLead"), 0,
			TEXT("1: finishing in the drive stance (Ramms.Curb.FinishInStance), the centre wheels are led forward of the "
				 "stance's fore/aft while the seat is still forward -- as far as lets the stance's lifted wheels (the front corners) go up "
				 "with the robot standing inside the centre wheels and the rear corners -- and come back to it as the seat comes back aft. "
				 "0 (the default): they walk straight to the stance's, and the lifted wheels wait for the seat."),
			ECVF_Default);
		bool						FinishCentreLeadOn()
		{
			return CVarCurbFinishCentreLead.GetValueOnAnyThread() != 0;
		}
	} // namespace

	constexpr double SeatSettleCm = 2.0;
	/** With the centre hand-off (up or down a curb): a carrying centre wheel walks aft up to this
	 *  much (cm/s) faster than MaxAftWalkPerCm of the chassis' speed (so that it
	 *  is not stuck at rest, and its command can lead the loaded 5-bar's lag);
	 *  and the seat this far (cm) behind the plan's
	 *  forward move before it slows the robot. */
	constexpr double PlantedWalkSlackCmS = 10.0;
	/** Into the finish stance, the centre wheels walk to its fore/aft carrying
	 *  the robot no faster than this (cm/s): walked faster, the treads under
	 *  them (the drive) dragged the robot down from its cruise. */
	constexpr double FinishWalkSpeedCmS = 20.0;
	constexpr double SeatLagFreeCm = 4.0;
	/** Settling into the finish stance: how long (s) its lift waits on the
	 *  margin once the seat and the centre wheels are where the stance has
	 *  them, before Done leaves it to the hand-back. */
	constexpr double FinishLiftWaitSeconds = 1.0;

	bool FExecutor::IsSupport(int32 Leg) const
	{
		return Wheels.IsValidIndex(Leg)
			&& (Wheels[Leg].State == ERammsCurbWheelState::Planted || Wheels[Leg].State == ERammsCurbWheelState::Loading);
	}

	bool FExecutor::IsDownFor(int32 Leg, int32 For) const
	{
		if (!Wheels.IsValidIndex(Leg) || !Plan.Wheels.IsValidIndex(For))
		{
			return false;
		}
		const FExecWheel& W = Wheels[Leg];
		if (W.State == ERammsCurbWheelState::Planted)
		{
			return true;
		}
		// Touched down on its surface (not held off it at its reach, nor only
		// timed or pressed down): its load to come as the lift begins.
		return ((Plan.Wheels[For].TouchSufficesMask >> Leg) & 1u) && W.State == ERammsCurbWheelState::Loading && !W.bReachClamped && W.BottomCm <= TouchCm;
	}

	bool FExecutor::HasCrossingBegun() const
	{
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			const ERammsCurbWheelState St = Wheels[i].State;
			if (St == ERammsCurbWheelState::Lifting || St == ERammsCurbWheelState::Clear || Wheels[i].Plane == 1
				|| (St == ERammsCurbWheelState::Planting && !Wheels[i].bLower))
			{
				return true;
			}
		}
		return false;
	}

	void FExecutor::TakeLog(TArray<FString>& Out)
	{
		Out.Append(MoveTemp(Pending));
		Pending.Reset();
	}

	void FExecutor::Log(const FString& Line)
	{
		Pending.Add(FString::Printf(TEXT("s %6.1f cm  v %5.1f  %s"), S, VCmd, *Line));
	}

	bool FExecutor::Begin(const FPlannerInput& InInput, const FCurbSchedule& InPlan, const FExecMeasure& Measure, FString& OutWhy)
	{
		bRunning = false;
		if (!InPlan.IsValid() || InPlan.Samples.Num() < 2 || InPlan.Wheels.Num() != InInput.Legs.Num()
			|| InInput.Model.Legs.Num() != InInput.Legs.Num() || Measure.Legs.Num() != InInput.Legs.Num())
		{
			OutWhy = TEXT("no plan to run, or one that does not fit the robot");
			return false;
		}
		if (!PlannedAttitudeWithinLimit(InPlan, InInput.Tuning, OutWhy))
		{
			return false;
		}
		M.Reset();
		In = InInput;
		AtPlanOrigin(In, InPlan);
		M = MakeUnique<FPlanModel>(In);
		Plan = InPlan;
		Counts = FExecCounts();
		bLoadCapsOffLogged = false;
		Pending.Reset();
		Centre[0] = Centre[1] = INDEX_NONE;
		const int32 N = In.Legs.Num();
		for (int32 i = 0; i < N; ++i)
		{
			if (M->IsCentre(i))
			{
				Centre[M->Side(i)] = i;
			}
		}
		Wheels.Reset();
		Wheels.SetNum(N);
		const bool bTakeOver = TakeOverHeldLegsOn();
		for (int32 i = 0; i < N; ++i)
		{
			FExecWheel&		W = Wheels[i];
			const FExecLeg& L = Measure.Legs[i];
			W.State = In.Legs[i].bOffGround ? ERammsCurbWheelState::Held : ERammsCurbWheelState::Planted;
			W.Plane = 0;
			W.bLower = In.Legs[i].bOffGround && !Plan.Wheels[i].bHeldFromStart;
			// Each leg's command taken over where the controller holds it (its
			// servo lag model), not where it measures: a leg held under load
			// settles a little off its command, the further the longer the plan
			// took, and taken from the measurement the stance would sink by that
			// much as the crossing begins -- the approach stance, and with it the
			// level-in, would turn on how long the plan took.
			W.CmdZ = W.TargetZ = bTakeOver && L.bValid ? L.LagZ : L.XZ.Y;
			W.CmdVz = 0.0;
			W.CmdX = bTakeOver && L.bValid && L.bLagX ? L.LagX : L.XZ.X;
			W.CmdVx = 0.0;
			W.bWalkToWas = false;
		}
		Phase = EExecPhase::Approach;
		Status = TEXT("Approach");
		Elapsed = 0.0;
		TickDt = 0.0;
		TickCadence = RammsMotion::FCommandInterval();
		// The follower's delay as the controller has it (In.CommandDelaySeconds,
		// slewed as the follower slews its own), to slew on from: a first tick
		// that came with a hitch does not leave the lag model long.
		TickCadence.Seed(In.CommandDelaySeconds);
		bRampAttitude = false;
		S = FVector2D::DotProduct(Measure.OriginXY - Plan.Origin, Plan.Heading);
		// From the speed the robot has (no faster than the plan was made for): the
		// drive may have slowed while the plan was being made, and from the
		// plan's entry speed the command jumped back up only to brake again.
		VCmd = FMath::Max(0.0, In.EntrySpeedCmS);
		if (Measure.bSpeedValid)
		{
			VCmd = FMath::Clamp(static_cast<double>(Measure.SpeedCmS), 0.0, VCmd);
		}
		VHat = VCmd;
		BCmd = BCmdLag = Measure.OriginZ;
		BOffset = 0.0;
		bLevelInBegun = false;
		BOffsetUntil = -1.0;
		// The seat command begins again from this run's first measure (kept
		// from the last run it would send the seat where that run left it).
		bSeatCmd = false;
		SeatCmdRate = 0.0;
		bSeatHeld = false;
		bSeatServing = false;
		SeatPlanLogged = 1.0e9;
		// The centre wheels' log line from this run's start (kept from the last
		// run it would wait out that run's whole travel first).
		CentreLoggedS = -1.0e9;
		bLoweredDown = false;
		LevelRampFrom = -1.0;
		BCmdRamp = 0.0;
		RampRate = RampAccel = 1.0;
		RampSpan = 0.0;
		bDwelling = false;
		DwellFor = 0.0;
		SResume = 0.0;
		bHolding = false;
		bCentresHeld = false;
		bReachLowering = false;
		bSupportCeiling = false;
		ReachLowerCm = 0.0;
		SlowBy.Reset();
		SlowAt = -1.0;
		LatestAxle = ERammsCurbAxle::Front;
		ExternalCap = TNumericLimits<double>::Max();
		OperatorScale = 1.0;
		bOperatorPaused = false;
		bSeatHeightWaitSaid = false;
		bFinishInPlace = false;
		FinishAttitude = FVector2D::ZeroVector;
		FinishSentAt = -1.0;
		FinishWaitFor = 0.0;
		CmdStillSeconds = 0.0;
		// The runtime checks start afresh.
		bFault = false;
		bSafetyFault = false;
		FaultWhy.Reset();
		bHalted = false;
		HaltDecel = 0.0;
		bHaltSetUp = false;
		bStopped = false;
		bLegsHome = false;
		AtRest.Reset();
		TerrainOff.Reset();
		PlantedHigh[0].Reset();
		PlantedHigh[1].Reset();
		AttitudeOff.Reset();
		AttitudeSlow.Reset();
		bAttitudeSlow = false;
		MarginWatch.Reset();
		bMarginHold = false;
		LiveMarginCm = 0.0;
		bSwingStop = false;
		LevelInFrom = -1.0;
		bReplanAsk = false;
		Replan = FReplanAsk();
		ReplanAskedAt = -TNumericLimits<double>::Max();
		SwingRaise = 0.0;
		SettledAt = -1.0;
		bLoggedBaseWait = false;
		bLoggedSeatWait = false;
		bLoggedStanceWait = false;
		StanceLiftWaited = 0.0;
		bStanceLiftGivenUp = false;
		FinishCentreGoal = 0.0;
		bFinishCentreGoal = false;
		bLoggedCentreLead = false;
		Diag = FExecDiag();
		// No hard braking cap applies until a tick has worked one out: left at
		// the struct's 0, a Halt before the first tick took any command over
		// EmergencyOverCmS for one over its cap, and braked the whole stop at
		// twice Deceleration.
		Diag.Braking = TNumericLimits<double>::Max();
		Prepare();
		bRunning = true;
		Log(FString::Printf(TEXT("per-wheel crossing begins: %s; the level-in from %.1f cm to %.1f (by %.1f at the latest), done at %.1f cm"),
			PlanClassName(Plan.Class), Plan.LevelInFromS, Plan.LevelFromS, Plan.LevelInLatestS, SEnd));
		return true;
	}

	bool FExecutor::Adopt(const FPlannerInput& InInput, const FCurbSchedule& InPlan, FString& OutWhy)
	{
		if (!bRunning)
		{
			OutWhy = TEXT("no crossing under way");
			return false;
		}
		if (HasCrossingBegun())
		{
			OutWhy = TEXT("a wheel has begun to cross: the plan in force is kept");
			return false;
		}
		if (!InPlan.IsValid() || InPlan.Samples.Num() < 2 || InPlan.Wheels.Num() != Wheels.Num() || InInput.Legs.Num() != Wheels.Num())
		{
			OutWhy = TEXT("the new plan does not fit the robot");
			return false;
		}
		if (!PlannedAttitudeWithinLimit(InPlan, InInput.Tuning, OutWhy))
		{
			return false;
		}
		// A new plan holding up from the start a wheel that is not up -- one
		// standing since the crossing began, or one the level-in has set down --
		// would never lift it (a planted wheel the plan holds from the start waits
		// for nothing); and once the level-in has begun, one setting down a corner
		// it keeps up was verified with that corner on the ground. Either way the
		// plan in force is kept. (A re-plan made at another speed may hold a
		// corner the other way, Ramms.Curb.HeldCornerLeadSeconds; one whose input
		// read a standing wheel off the ground may hold it.)
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			const FExecWheel& W = Wheels[i];
			const bool		  bHeld = InPlan.Wheels[i].bHeldFromStart;
			const bool		  bUp = W.State == ERammsCurbWheelState::Held && !(bLevelInBegun && W.bLower);
			if (bLevelInBegun ? bHeld != bUp : bHeld && W.State != ERammsCurbWheelState::Held)
			{
				OutWhy = FString::Printf(TEXT("the new plan %s '%s', which %s: the plan in force is kept"), bHeld ? TEXT("holds up") : TEXT("sets down"),
					*In.Legs[i].Name.ToString(),
					bUp														? TEXT("the level-in keeps up")
						: W.State == ERammsCurbWheelState::Held || W.bLower ? TEXT("the level-in has set down")
																			: TEXT("stands on the ground"));
				return false;
			}
		}
		// Where the robot is along the new plan: from where it was along the old
		// one (until the next tick measures it).
		const FVector2D Was = Plan.Origin + Plan.Heading * S;
		const double	SWas = S;
		M.Reset();
		In = InInput;
		AtPlanOrigin(In, InPlan);
		M = MakeUnique<FPlanModel>(In);
		Plan = InPlan;
		S = FVector2D::DotProduct(Was - Plan.Origin, Plan.Heading);
		// The re-plan throttle counts travel: carried into the new plan's frame.
		if (ReplanAskedAt > -TNumericLimits<double>::Max())
		{
			ReplanAskedAt += S - SWas;
		}
		// A planned stop the robot was resting at is the old plan's: the new
		// plan's own stops take over (one where the robot rests is entered
		// again on the next tick).
		SResume = 0.0;
		bDwelling = false;
		DwellFor = 0.0;
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			FExecWheel& W = Wheels[i];
			// A wheel held up whose new plan sets it down (or the other way) keeps
			// what the level-in already did with it.
			if (W.State == ERammsCurbWheelState::Held && !bLevelInBegun)
			{
				W.bLower = !Plan.Wheels[i].bHeldFromStart;
			}
			W.bBlocked = false;
			W.BlockedWhy.Reset();
			W.BlockedMarginSet = 0;
			W.bDriftLogged = false;
		}
		bReplanAsk = false;
		Prepare();
		Log(FString::Printf(TEXT("re-planned: %s; done at %.1f cm"), PlanClassName(Plan.Class), SEnd));
		return true;
	}

	void FExecutor::SetOperator(double Scale, bool bPaused)
	{
		// Finishing in place, the stick no longer moves the robot: it is braked to
		// rest where it is, and the crossing ends there.
		if (bFinishInPlace)
		{
			OperatorScale = 0.0;
			bOperatorPaused = false;
			return;
		}
		if (bRunning && !bHalted && bPaused != bOperatorPaused)
		{
			Log(bPaused ? FString(TEXT("pausing: the rider's stick is not held forward")) : FString(TEXT("the rider's stick held forward: going on")));
		}
		OperatorScale = FMath::Clamp(Scale, 0.0, 1.0);
		bOperatorPaused = bPaused;
	}

	bool FExecutor::CanFinishInPlace() const
	{
		// (Done already: nothing left to finish.)
		if (!bRunning || bHalted || Phase == EExecPhase::Done || Wheels.Num() == 0 || Plan.Wheels.Num() != Wheels.Num())
		{
			return false;
		}
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			const FExecWheel& W = Wheels[i];
			// Across: planted on the far surface, taking load there, or being set
			// down on it.
			if (W.Plane == 1)
			{
				continue;
			}
			// Off the ground for its crossing and past its window, over the far
			// surface: it may be set down where it is (LandingWork's gate is
			// behind it). A wheel still on the near side, or held up from the
			// drive stance, needs the robot to travel on.
			const bool bUp = W.State == ERammsCurbWheelState::Lifting || W.State == ERammsCurbWheelState::Clear;
			if (!bUp || W.LandedPastCm < Plan.Wheels[i].DDown)
			{
				return false;
			}
		}
		return true;
	}

	bool FExecutor::FinishInPlace(const FString& Why)
	{
		if (bFinishInPlace)
		{
			return true;
		}
		if (!CanFinishInPlace())
		{
			return false;
		}
		bFinishInPlace = true;
		OperatorScale = 0.0;
		bOperatorPaused = false;
		FinishSentAt = -1.0;
		// The attitude the base is taken to starts where the plan had it as of
		// the last tick, and moves on to the plan's end from there.
		FinishAttitude = PlannedAttitude;
		// A planned stop's re-pose is the plan's: the finish's own pose takes its
		// place.
		bDwelling = false;
		const FPlanAt End = Between(SEnd);
		Log(FString::Printf(TEXT("finishing in place (%s): braked to rest at %.1f cm, %.1f short of the plan's end; the wheels still up set down, "
								 "then the centre wheels home, the base to %+.2f / %+.2f deg and the seat to %+.1f cm where the robot stands"),
			*Why, S, FMath::Max(0.0, SEnd - S), End.Pitch, End.Roll, Plan.bSeatPlanned ? Plan.SeatEndX : End.SeatX));
		return true;
	}

	FExecutor::FPlanAt FExecutor::StepFinishPose(const FExecMeasure& Measure, double Dt, FVector2D& OutEndAttitude)
	{
		FPlanAt Out = Between(SEnd);
		// The chassis as high over the far surface where it stands as the plan has
		// it at its end: on a sloping far surface the plan's height there differs
		// from here by the surface's own rise along the travel still left.
		const FRammsCurbPlane& Far = M->GetTerrain().Far;
		Out.B += Far.HeightAt(Measure.OriginXY) - Far.HeightAt(Measure.OriginXY + Plan.Heading * (SEnd - S));
		// The seat where the plan ends it (a planned seat may still be on its way
		// there at the plan's last sample).
		if (Plan.bSeatPlanned)
		{
			Out.SeatX = Plan.SeatEndX;
		}
		// The base turned from where it was to the plan's end attitude no faster
		// than a planned tilt (the legs' servo lag behind it, as along the plan).
		OutEndAttitude = FVector2D(Out.Pitch, Out.Roll);
		const FVector2D Off = OutEndAttitude - FinishAttitude;
		const double	Step = FMath::Max(0.0, static_cast<double>(In.Tuning.TiltRateDegPerSec)) * FMath::Max(0.0, Dt);
		FinishAttitude = Off.Size() <= Step ? OutEndAttitude : FinishAttitude + Off.GetSafeNormal() * Step;
		Out.Pitch = FinishAttitude.X;
		Out.Roll = FinishAttitude.Y;
		return Out;
	}

	double FExecutor::WalkPlanCap() const
	{
		// The plan's fore/aft steps at a planned stop, by the re-pose it makes there at rest (Between gives the
		// next sample's from the stop on). Until the robot rests there that re-pose has not begun: the walk is
		// read no further than the stop.
		return Plan.Samples.IsValidIndex(NextStop) && !bDwelling ? Plan.Samples[NextStop].S - 1e-6 : TNumericLimits<double>::Max();
	}

	double FExecutor::WalkPlanAt(int32 Side, double SAt) const
	{
		return Between(FMath::Min(SAt, WalkPlanCap())).X[Side];
	}

	double FExecutor::MeanWalkAt(int32 Side, double SAt, double HalfCm) const
	{
		// (Steps of half a sample: the plan is a line between its samples -- short of a planned stop, where it
		// steps, and past which it is not read: WalkPlanAt.)
		return MeanAbout([this, Side](double At) { return WalkPlanAt(Side, At); }, SAt, HalfCm, 0.5 * Plan.SampleCm);
	}

	double FExecutor::EndCentreX(double PlanX) const
	{
		if (Phase != EExecPhase::Settle || !In.Finish.bValid || !In.Finish.bHasCentreX)
		{
			return PlanX;
		}
		return bFinishCentreGoal ? FinishCentreGoal : In.Finish.CentreX;
	}

	double FExecutor::MarginWithCentresAt(const FExecMeasure& Measure, uint32 Without, double Dx) const
	{
		const int32											  N = Wheels.Num();
		TArray<FVector2D, TInlineAllocator<MaxPlanLegs>>	  XZ;
		TArray<FMeasuredWheel, TInlineAllocator<MaxPlanLegs>> Ws;
		for (int32 i = 0; i < N; ++i)
		{
			const bool bCentre = M->IsCentre(i);
			XZ.Add(Measure.Legs[i].XZ + FVector2D(bCentre ? Dx : 0.0, 0.0));
			FMeasuredWheel& W = Ws.AddDefaulted_GetRef();
			W.Centre = Measure.Legs[i].WheelWorld + (bCentre ? Measure.Frame.X * Dx : FVector::ZeroVector);
			W.bSupport = IsSupport(i) && !((Without >> i) & 1u);
			W.Gradient = (Wheels[i].Plane == 1 ? M->GetTerrain().Far : M->GetTerrain().Near).Gradient;
		}
		const FPoseMargin R =
			MeasuredMargin(In.Model, Measure.Frame, XZ, Ws, Measure.Seat, Measure.Forward, MarginAccelOf(In), MarginDecelOf(In));
		return R.Support >= 3 ? R.DynamicCm : -1e9;
	}

	void FExecutor::StepStanceLift(const FExecMeasure& Measure, double Dt)
	{
		const FFinishStance& F = In.Finish;
		if (!F.bValid || bStanceLiftGivenUp)
		{
			return;
		}
		uint32 Mask = 0, Lifts = 0;
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			const FExecWheel& W = Wheels[i];
			if (F.LiftsLeg(i) && W.Plane == 1)
			{
				Lifts |= 1u << i;
				Mask |= !W.bStanceUp && W.State == ERammsCurbWheelState::Planted ? 1u << i : 0u;
			}
		}
		const FRammsCurbTuning& T = In.Tuning;
		const double			Need = FMath::Max(static_cast<double>(T.MinStabilityMargin), static_cast<double>(T.MinLiveStabilityMarginCm));
		// The centre wheels led forward of the stance while the seat is still
		// forward (Ramms.Curb.FinishCentreLead): the wheels the robot stands on
		// with the lifted ones up are the centre wheels and the rear corners, and
		// the further forward the centre wheels the further forward the mass may
		// be over them. Each tick, the least fore/aft from the stance's on --
		// within what both 5-bars reach where they stand -- that has the robot
		// SeatHoldMarginCm more than it needs inside them with those wheels up:
		// as the seat comes back aft it falls, and the centre wheels come back to
		// the stance's with it.
		if (F.bHasCentreX && FinishCentreLeadOn() && Lifts != 0)
		{
			double Hi = TNumericLimits<double>::Max(), Now = -TNumericLimits<double>::Max();
			for (int32 Side = 0; Side < 2; ++Side)
			{
				const int32 C = Centre[Side];
				if (C == INDEX_NONE)
				{
					continue;
				}
				Now = FMath::Max(Now, Measure.Legs[C].XZ.X);
				// The most forward this 5-bar stands its wheel at its height.
				double Most = F.CentreX;
				for (double X = F.CentreX; X <= F.CentreX + 40.0; X += 1.0)
				{
					const FVector2D R = M->Reach(C, X);
					const double	m = T.LegRangeMargin;
					if (R.X > R.Y || Wheels[C].CmdZ < R.X + m || Wheels[C].CmdZ > R.Y - m)
					{
						break;
					}
					Most = X;
				}
				Hi = FMath::Min(Hi, Most);
			}
			double Goal = F.CentreX;
			if (Hi < TNumericLimits<double>::Max() && Now > -TNumericLimits<double>::Max())
			{
				const double Want = Need + SeatHoldMarginCm;
				Goal = Hi;
				for (double X = F.CentreX; X <= Hi + 1e-6; X += 1.0)
				{
					if (MarginWithCentresAt(Measure, Lifts, X - Now) >= Want)
					{
						Goal = X;
						break;
					}
				}
			}
			if (Goal > F.CentreX + 0.5 && !bLoggedCentreLead)
			{
				bLoggedCentreLead = true;
				Log(FString::Printf(TEXT("into the drive stance: the centre wheels led to %+.1f cm (the stance's %+.1f) while the seat comes back, "
										 "for the robot to stand inside them with the lifted wheels up"),
					Goal, F.CentreX));
			}
			FinishCentreGoal = Goal;
			bFinishCentreGoal = true;
		}
		if (Mask == 0)
		{
			return;
		}
		// The wheels the stance keeps down carrying the robot, as measured -- the
		// seat where it is, the centre wheels where they are -- braking and
		// speeding up: as the planner asks of a pose with wheels off the ground.
		const double Margin = MarginWithout(Measure, Mask);
		if (Margin < Need)
		{
			if (!bLoggedStanceWait)
			{
				bLoggedStanceWait = true;
				Log(FString::Printf(TEXT("into the drive stance: its lifted wheels wait, the robot %.2f cm inside the wheels it keeps down "
										 "(%.1f needed) -- the seat and the centre wheels on their way"),
					Margin, Need));
			}
			// Waiting with nothing left to come (the seat and the centre wheels
			// there): for a while, then left to the hand-back.
			bool bThere = !F.bHasSeatX || !In.Model.Seat.Shifts() || !bSeatCmd || FMath::Abs(SeatCmdX - F.SeatX) <= SeatSettleCm;
			for (int32 Side = 0; Side < 2 && bThere; ++Side)
			{
				const int32 C = Centre[Side];
				bThere = C == INDEX_NONE || !F.bHasCentreX
					|| FMath::Abs(Wheels[C].CmdX - (bFinishCentreGoal ? FinishCentreGoal : F.CentreX)) <= ExecCaughtUpCm;
			}
			StanceLiftWaited = bThere ? StanceLiftWaited + FMath::Max(0.0, Dt) : 0.0;
			if (StanceLiftWaited >= FinishLiftWaitSeconds)
			{
				bStanceLiftGivenUp = true;
				Log(FString::Printf(TEXT("into the drive stance: the robot %.2f cm inside the wheels it keeps down with the seat and the centre "
										 "wheels there (%.1f needed): its wheels are left down, for the hand-back to lift"),
					Margin, Need));
			}
			return;
		}
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			if ((Mask >> i) & 1u)
			{
				Wheels[i].bStanceUp = true;
				SetState(i, ERammsCurbWheelState::Held,
					FString::Printf(TEXT("lifted into the drive stance, to %+.1f cm: the robot %.2f cm inside the wheels it keeps down"), F.LiftZ[i],
						Margin));
			}
		}
	}

	bool FExecutor::StanceLiftsDone() const
	{
		const FFinishStance& F = In.Finish;
		if (!F.bValid || bStanceLiftGivenUp)
		{
			return true;
		}
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			if (F.LiftsLeg(i) && (!Wheels[i].bStanceUp || FMath::Abs(Wheels[i].CmdZ - Wheels[i].TargetZ) > In.Tuning.SettleTolerance))
			{
				return false;
			}
		}
		return true;
	}

	void FExecutor::Halt(const FString& Why)
	{
		if (!bRunning || bHalted)
		{
			return;
		}
		bHalted = true;
		bHaltSetUp = false;
		bStopped = false;
		bLegsHome = false;
		AtRest.Reset();
		// Braked at Deceleration -- twice that where a hard braking cap was
		// already under the command (an imminent collision).
		const double Dec = FMath::Max(1.0, static_cast<double>(In.Tuning.Deceleration));
		HaltDecel = VCmd > Diag.Braking + EmergencyOverCmS ? 2.0 * Dec : Dec;
		Phase = EExecPhase::Halted;
		Status = FString::Printf(TEXT("Halted: %s"), *Why);
		Log(FString::Printf(TEXT("halted (%s): braking from %.1f cm/s at %.0f cm/s^2, every leg holding its target"), *Why, VCmd, HaltDecel));
	}

	void FExecutor::Fault(const FString& Why, bool bSafety)
	{
		if (!bRunning || bHalted)
		{
			return;
		}
		bFault = true;
		bSafetyFault = bSafety;
		FaultWhy = Why;
		Log(FString::Printf(TEXT("fault: %s"), *Why));
		Halt(Why);
	}

	bool FExecutor::TakeReplanAsk(FReplanAsk& Out)
	{
		if (!bReplanAsk)
		{
			return false;
		}
		bReplanAsk = false;
		Out = Replan;
		return true;
	}

	void FExecutor::AskReplan(const FString& Why, const FVector2D& RefitCm, bool bHeading)
	{
		if (bHalted || bReplanAsk || HasCrossingBegun() || S - ReplanAskedAt < ReplanEveryCm)
		{
			return;
		}
		bReplanAsk = true;
		Replan.Why = Why;
		Replan.RefitCm = RefitCm;
		Replan.bHeading = bHeading;
		ReplanAskedAt = S;
		++Counts.ReplanAsks;
		Log(FString::Printf(TEXT("re-plan asked: %s"), *Why));
	}

	double FExecutor::SwingRaiseCm(const FLevelState& Level) const
	{
		// The higher side -- a climb's far surface, a descent's near one -- found
		// above its plane: a lifted wheel goes over it that much higher.
		const FVector2D Bias = Level.GetBias();
		return FMath::Max(0.0, M && M->IsClimb() ? Bias.Y : Bias.X);
	}

	void FExecutor::MeasureWheels(const FExecMeasure& Measure, const FVector2D& Bias, double Dt)
	{
		const FRammsCurbTerrain& Terrain = M->GetTerrain();
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			FExecWheel&		W = Wheels[i];
			const FExecLeg& L = Measure.Legs[i];
			const FVector2D XY(L.WheelWorld.X, L.WheelWorld.Y);
			W.PastEdgeCm = Terrain.DistancePastEdge(XY);
			if (W.bMeasZ && Dt > 1e-6)
			{
				W.MeasVz += ((L.XZ.Y - W.MeasZ) / Dt - W.MeasVz) * FMath::Min(1.0, Dt / StallFilterSeconds);
			}
			W.MeasZ = L.XZ.Y;
			W.bMeasZ = true;
			W.PlantTopZ = FMath::Max(W.PlantTopZ, W.MeasZ);
			W.LandedPastCm = W.PastEdgeCm;
			if (!M->IsCentre(i))
			{
				const double Shift = M->CornerX(i, M->SupportZ(i, XY, true) - Measure.OriginZ) - L.XZ.X;
				W.LandedPastCm = Terrain.DistancePastEdge(XY + Measure.Forward * Shift);
			}
			const bool bFar = IsAirborne(W.State) && W.State != ERammsCurbWheelState::Planting ? W.PastEdgeCm >= 0.0 : W.Plane == 1;
			W.RawBottomCm = L.WheelWorld.Z - M->ContactCentreZ(i, XY, bFar, Measure.AttitudeDeg.X, Measure.AttitudeDeg.Y);
			W.BottomCm = W.RawBottomCm - (bFar ? Bias.Y : Bias.X);
		}
	}

	double PredictedLiftMargin(const FPlanModel& M, const FCurbSchedule& Plan, int32 Leg, double S, TConstArrayView<double> UpUntilS, double& OutAt)
	{
		// From S until the wheel has taken load again, at the plan's poses: it
		// up, and every late wheel -- up where the plan has it down by now --
		// still up until UpUntilS (one on time lands as the plan has it). Only
		// where those sets are not the plan's own -- there its verification
		// holds (a lift on the plan's position, no wheel late, checks nothing).
		OutAt = S;
		if (!Plan.Wheels.IsValidIndex(Leg) || Plan.Samples.Num() == 0)
		{
			return TNumericLimits<double>::Max();
		}
		const FWheelPlan& P = Plan.Wheels[Leg];
		const double	  Ds = Plan.SampleCm;
		const int32		  Last = Plan.Samples.Num() - 1;
		const int32		  K0 = FMath::Clamp(FMath::CeilToInt(S / Ds), 0, Last);
		const int32		  K1 = FMath::Clamp(FMath::CeilToInt(P.SLoaded / Ds), K0, Last);
		const int32		  NW = Plan.Wheels.Num();
		// The centre 5-bars, by side.
		int32 Centre[2] = { INDEX_NONE, INDEX_NONE };
		for (int32 j = 0; j < NW && j < M.NumLegs(); ++j)
		{
			if (M.IsCentre(j))
			{
				Centre[M.Side(j)] = j;
			}
		}
		// A plan whose rear lifts may follow a centre wheel's touchdown
		// (Ramms.Curb.RearLiftAtCentreTouchdown): such a wheel, down on time,
		// carries for its rear's lift as the plan has it.
		const bool bCarry = Plan.bTouchCarries;
		double	   Least = TNumericLimits<double>::Max();
		for (int32 k = K0; k <= K1; k += 2)
		{
			const FScheduleSample& Sm = Plan.Samples[k];
			if (Sm.S >= P.SLoaded)
			{
				// It has taken load here: down, as the plan has it (the plan may
				// lift the next wheel on this very sample).
				break;
			}
			if (Sm.bApproach)
			{
				continue;
			}
			uint32 Air = Sm.AirborneMask | (1u << Leg);
			for (int32 j = 0; j < NW && j < UpUntilS.Num(); ++j)
			{
				Air |= j != Leg && Sm.S < UpUntilS[j] ? 1u << j : 0u;
			}
			if (Air == Sm.AirborneMask)
			{
				continue;
			}
			FInstantQuery Q;
			Q.S = Sm.S;
			Q.PitchDeg = Sm.PitchDeg;
			Q.RollDeg = Sm.RollDeg;
			Q.Airborne = Air;
			for (int32 j = 0; j < NW; ++j)
			{
				const FWheelPlan& Pj = Plan.Wheels[j];
				Q.OnFar |= !((Air >> j) & 1u) && Sm.S >= Pj.SLoaded ? 1u << j : 0u;
				Q.Touching |= ((Sm.AirborneMask >> j) & 1u) && Sm.S + 0.5 * Ds >= Pj.SDown ? 1u << j : 0u;
			}
			for (int32 Side = 0; Side < 2; ++Side)
			{
				if (Centre[Side] != INDEX_NONE)
				{
					Q.X[Centre[Side]] = Sm.X[Side];
				}
			}
			if (bCarry)
			{
				// (Not a late wheel: one still up past its touchdown.)
				uint32 Carry = Plan.CarriedAt(Sm.S, Sm.AirborneMask);
				for (int32 j = 0; j < NW && j < UpUntilS.Num(); ++j)
				{
					Carry &= Sm.S < UpUntilS[j] ? ~(1u << j) : ~0u;
				}
				CarryTouchingCentres(M, Q, Carry);
			}
			const FInstantResult R = M.Evaluate(Q, Sm.B, /*bAtGuess=*/true);
			const double		 Margin = R.Support >= 3 ? R.Margin : -1e9;
			if (Margin < Least)
			{
				Least = Margin;
				OutAt = Sm.S;
			}
		}
		return Least;
	}

	double FExecutor::PredictedMargin(int32 Leg, const FExecMeasure& Measure, double& OutAt) const
	{
		// Each wheel up now that the plan has down by now: up until it has been
		// set down and loaded -- the travel to where it may be (LandingWork's
		// gate), then its work at the speed the robot has, LateWorkFactor times
		// as long (it is late: slower than planned).
		TArray<double, TInlineAllocator<MaxPlanLegs>> UpUntil;
		const double								  V = FMath::Max(FMath::Max(VHat, VCmd), 1.0);
		for (int32 j = 0; j < Wheels.Num(); ++j)
		{
			double Until = -TNumericLimits<double>::Max();
			if (j != Leg && !IsSupport(j) && S >= Plan.Wheels[j].SLoaded)
			{
				double Gate = 0.0, Work = 0.0;
				LandingWork(j, Measure, Gate, Work);
				Until = S + Gate + V * Work * LateWorkFactor;
			}
			UpUntil.Add(Until);
		}
		return PredictedLiftMargin(*M, Plan, Leg, S, UpUntil, OutAt);
	}

	void FExecutor::SetCommanded(int32 Leg, double X, double Z)
	{
		if (Wheels.IsValidIndex(Leg))
		{
			if (!FMath::IsNearlyEqual(Wheels[Leg].CmdX, X, 1e-4))
			{
				// (Not where it was sent: its walk begins again from rest there.)
				Wheels[Leg].CmdVx = 0.0;
				Wheels[Leg].bWalkToWas = false;
			}
			Wheels[Leg].CmdX = X;
			if (!FMath::IsNearlyEqual(Wheels[Leg].CmdZ, Z, 1e-4))
			{
				Wheels[Leg].CmdZ = Z;
				Wheels[Leg].CmdVz = 0.0;
			}
		}
	}

	FExecutor::FPlanAt FExecutor::Between(double SAt) const
	{
		FPlanAt				   Out;
		const int32			   Last = Plan.Samples.Num() - 1;
		const double		   U = FMath::Clamp(SAt / Plan.SampleCm, 0.0, static_cast<double>(Last));
		const int32			   K = FMath::Min(Last - 1, FMath::FloorToInt(U));
		const FScheduleSample& P0 = Plan.Samples[K];
		const FScheduleSample& P1 = Plan.Samples[K + 1];
		const double		   A = P0.bStop ? 1.0 : U - K;
		Out.B = FMath::Lerp(P0.B, P1.B, A);
		Out.Pitch = FMath::Lerp(P0.PitchDeg, P1.PitchDeg, A);
		Out.Roll = FMath::Lerp(P0.RollDeg, P1.RollDeg, A);
		Out.X[0] = FMath::Lerp(P0.X[0], P1.X[0], A);
		Out.X[1] = FMath::Lerp(P0.X[1], P1.X[1], A);
		Out.SeatX = FMath::Lerp(P0.SeatX, P1.SeatX, A);
		Out.V = FMath::Lerp(P0.V, P1.V, U - K);
		return Out;
	}

	double FExecutor::PlanSpeedAt(double SAt) const
	{
		return Between(FMath::Max(SAt, SResume + Plan.SampleCm)).V;
	}

	bool FExecutor::IsLiftStalledOnGround(int32 Leg, const FExecMeasure& Measure) const
	{
		const FExecWheel& W = Wheels[Leg];
		const FExecLeg&	  L = Measure.Legs[Leg];
		if (W.State != ERammsCurbWheelState::Lifting || W.BottomCm > TouchCm)
		{
			return false;
		}
		// Unloading, its leg is pressed up by the ground until the lag model has it
		// above where the ground holds it; still there once the model is
		// TrackingErrorCm above it, and not rising, it has stalled -- once it has
		// had UnloadSeconds to come off: in its first ticks a loaded leg's servos
		// are still starting, behind a lag model that has no start in it, and it
		// is not stalled.
		const bool bBehindModel = Elapsed - W.Since > UnloadSeconds && L.LagZ - L.XZ.Y > TrackingErrorCm && W.MeasVz <= StallSpeedCmS;
		return bBehindModel || Elapsed - W.Since > UnloadStallFactor * UnloadSeconds;
	}

	void FExecutor::Prepare()
	{
		const int32	 N = Wheels.Num();
		const double Ds = Plan.SampleCm;
		// Each lifted wheel's carry, as the planner timed it: the most its
		// clearance profile asks over its window -- a corner at the fore/aft its
		// 4-bar puts it at that height -- and where its drop begins.
		for (int32 i = 0; i < N; ++i)
		{
			const FWheelPlan& P = Plan.Wheels[i];
			FExecWheel&		  W = Wheels[i];
			auto			  XAt = [&](double At, double WorldZ) {
				 const FPlanAt A = Between(At);
				 return M->IsCentre(i) ? A.X[M->Side(i)] : M->CornerX(i, WorldZ - A.B);
			};
			W.ZTop = -TNumericLimits<double>::Max();
			for (int32 Pass = 0; Pass < 4; ++Pass)
			{
				double Top = -TNumericLimits<double>::Max();
				for (double At = P.SClear; At <= P.SLand + 1e-6; At += Ds)
				{
					const double ZAt = Pass == 0 ? In.Legs[i].Measured.Y + Between(At).B : W.ZTop;
					Top = FMath::Max(Top, M->ClearanceZ(i, M->WheelXY(i, At, XAt(At, ZAt))));
				}
				W.ZTop = Pass == 0 ? Top : FMath::Max(W.ZTop, Top);
			}
			W.SDrop = P.SLand;
			double ZMax = -TNumericLimits<double>::Max();
			for (double At = P.SLand; At >= P.SLand - 2.5 * M->Radius(i); At -= Ds)
			{
				const double Z = M->ClearanceZ(i, M->WheelXY(i, At, XAt(At, W.ZTop)));
				if (Z > ZMax + 1e-6)
				{
					ZMax = Z;
					W.SDrop = At;
				}
			}
		}
		// Done: past the last load, the centre wheels home (where they began),
		// every wheel's trailing tyre FinishClearance past the edge.
		double LastLoaded = 0.0;
		for (const FWheelPlan& P : Plan.Wheels)
		{
			LastLoaded = FMath::Max(LastLoaded, P.SLoaded);
		}
		const FRammsCurbTuning& T = In.Tuning;
		SEnd = Plan.Samples.Last().S;
		for (int32 k = FMath::Clamp(FMath::CeilToInt(LastLoaded / Ds), 0, Plan.Samples.Num() - 1); k < Plan.Samples.Num(); ++k)
		{
			const FScheduleSample& Sm = Plan.Samples[k];
			// The plan's tilt eased back to level there (a tilted plan eases out
			// over its last samples: done short of that, the base was still
			// inclined as the crossing ended).
			bool bHome = InclinationDeg(Sm.PitchDeg, Sm.RollDeg) <= DonePlanTiltDeg;
			for (int32 Side = 0; Side < 2 && bHome; ++Side)
			{
				if (Centre[Side] != INDEX_NONE)
				{
					bHome = FMath::Abs(Sm.X[Side] - In.Legs[Centre[Side]].Measured.X) <= 0.25;
				}
			}
			for (int32 i = 0; i < N && bHome; ++i)
			{
				double X = M->IsCentre(i) ? Sm.X[M->Side(i)] : In.Legs[i].Measured.X;
				if (!M->IsCentre(i))
				{
					for (int32 Pass = 0; Pass < 2; ++Pass)
					{
						X = M->CornerX(i, M->SupportZ(i, M->WheelXY(i, Sm.S, X), true) - Sm.B);
					}
				}
				bHome = M->DistancePast(i, Sm.S, X) - M->Radius(i) >= T.FinishClearance;
			}
			if (bHome)
			{
				SEnd = Sm.S;
				break;
			}
		}
		NextStop = INDEX_NONE;
		for (int32 k = 0; k < Plan.Samples.Num(); ++k)
		{
			if (Plan.Samples[k].bStop && Plan.Samples[k].S > S - 1.0)
			{
				NextStop = k;
				break;
			}
		}
	}

	double FExecutor::ReachRoom() const
	{
		// The chassis may come down below the plan's height as far as the plan's
		// corridor here lets every leg still reach (BLo, LegRangeMargin kept).
		// (The plan has no corridor before its level-in ends.)
		const FScheduleSample* Sm = Plan.SampleAt(S);
		if (!Sm || bDwelling || S < Plan.LevelFromS)
		{
			return 0.0;
		}
		return FMath::Max(0.0, Between(S).B - (Sm->BLo + In.Tuning.LegRangeMargin));
	}

	double FExecutor::ReachDrop() const
	{
		double Drop = 0.0;
		for (const FExecWheel& W : Wheels)
		{
			if ((W.State == ERammsCurbWheelState::Planting || W.State == ERammsCurbWheelState::Loading) && W.bReachClamped)
			{
				Drop = FMath::Max(Drop, W.ReachDeficitCm);
			}
		}
		return Drop;
	}

	double FExecutor::ReachGate(int32 Leg) const
	{
		// What the chassis cannot come down by here (ReachRoom) comes with travel.
		const double Need = Wheels[Leg].ReachDeficitCm - ReachRoom();
		if (Need <= 0.05)
		{
			return 0.0;
		}
		const double From = Between(S).B;
		for (double D = 0.0; D <= ReachGateCm; D += 1.0)
		{
			if (Between(S + D).B <= From - Need + 0.05)
			{
				return D;
			}
		}
		return 0.0;
	}

	double FExecutor::EasedLiftSpeed(int32 Leg, double TargetZ) const
	{
		const FRammsCurbTuning& T = In.Tuning;
		const FWheelPlan&		P = Plan.Wheels[Leg];
		const FExecWheel&		W = Wheels[Leg];
		const double			LegSpeed = FMath::Max(1.0, static_cast<double>(T.LegSpeed));
		if (P.LiftSpeed <= 0.0 || P.LiftSpeed >= LegSpeed)
		{
			return LegSpeed;
		}
		// The rise left over the time left to its window (less the servo lag
		// and a settle): no slower than keeps it clear in time.
		const double Cos = FMath::Max(0.1, M->NormalShare());
		const double ToWindow = FMath::Max(0.0, (P.DUp - W.PastEdgeCm) / Cos);
		const double Left = SecondsTo(S + ToWindow) - T.ServoLagSeconds - LegSettleSeconds;
		const double Rise = FMath::Max(0.0, TargetZ - W.CmdZ);
		const double Needed = Rise / FMath::Max(Left, static_cast<double>(MinDeadlineSeconds));
		return FMath::Clamp(FMath::Max(P.LiftSpeed, Needed), P.LiftSpeed, LegSpeed);
	}

	double FExecutor::SecondsTo(double SAt) const
	{
		const double Ds = Plan.SampleCm;
		double		 Seconds = 0.0;
		for (double At = S; At < SAt - 1e-6; At += Ds)
		{
			const double Step = FMath::Min(Ds, SAt - At);
			Seconds += Step / FMath::Max(0.5, FMath::Min(FMath::Max(VHat, VCmd), PlanSpeedAt(At + 0.5 * Step)));
		}
		return Seconds;
	}

	double FExecutor::RampedTarget(int32 Leg, double StanceZ, double Target, double Ramp, const FPlanAt& Ahead) const
	{
		// The ramp blends the stance into the terrain's targets at the chassis
		// height the ramp began at; the chassis' rise since (BCmd stepping at its
		// own rate toward the plan's height) is the leg's at once, as after the
		// level-in -- not held back by the ramp, which left the corners carried
		// up with it short of their window.
		const double Rise = M->LegZForWorldZ(Leg, 0.0, 0.0, BCmd, Ahead.Pitch, Ahead.Roll) - M->LegZForWorldZ(Leg, 0.0, 0.0, BCmdRamp, Ahead.Pitch, Ahead.Roll);
		return FMath::Lerp(StanceZ, Target - Rise, Ramp) + Rise;
	}

	double FExecutor::TickLeadCm() const
	{
		return FMath::Min(FMath::Max(VHat, VCmd) * TickDt, MaxTickLeadCm);
	}

	double FExecutor::HipWalkCmS(const FExecLeg& L, double HeightRateCmS)
	{
		double		 Most = TNumericLimits<double>::Max();
		const double Rates[2] = { L.HipMaxRate.X, L.HipMaxRate.Y };
		const double PerX[2] = { FMath::Abs(L.HipTurnPerCmX.X), FMath::Abs(L.HipTurnPerCmX.Y) };
		const double PerZ[2] = { FMath::Abs(L.HipTurnPerCmZ.X), FMath::Abs(L.HipTurnPerCmZ.Y) };
		for (int32 k = 0; k < 2; ++k)
		{
			if (Rates[k] > 0.0 && PerX[k] > 1e-6)
			{
				const double Left = HipRateShare * Rates[k] - PerZ[k] * FMath::Abs(HeightRateCmS);
				Most = FMath::Min(Most, FMath::Max(0.0, Left) / PerX[k]);
			}
		}
		return Most;
	}

	double FExecutor::FollowDelaySeconds() const
	{
		// The delay the follower runs (slewed), not the estimate it slews toward;
		// with none (FPlannerInput::bFollower), a command reaches its servo half
		// a tick late on average.
		return In.bFollower ? TickCadence.SlewedDelay() : 0.5 * TickCadence.Interval;
	}

	double FExecutor::LegStartSeconds() const
	{
		// (The follower's delay at this run's rate stands for the command delay the
		// controller put into the tuning's lag.)
		return 2.0 * FMath::Max(0.0, static_cast<double>(In.Tuning.ServoLagSeconds) - In.CommandDelaySeconds) + FollowDelaySeconds();
	}

	void FExecutor::SetState(int32 Leg, ERammsCurbWheelState NewState, const FString& Why)
	{
		FExecWheel& W = Wheels[Leg];
		if (W.State == NewState)
		{
			return;
		}
		Log(FString::Printf(TEXT("%-12s %s -> %s, %.1f cm past the edge (window %.1f..%.1f)%s%s"), *In.Legs[Leg].Name.ToString(),
			WheelStateName(W.State), WheelStateName(NewState), W.PastEdgeCm, Plan.Wheels[Leg].DUp, Plan.Wheels[Leg].DDown,
			Why.IsEmpty() ? TEXT("") : TEXT(": "), *Why));
		W.State = NewState;
		W.Since = Elapsed;
		W.PlantTopZ = W.MeasZ;
		W.Loading = 0.0;
		W.CapSagFor = 0.0;
		W.bWalkHoldLogged = false;
		if (NewState == ERammsCurbWheelState::Lifting || NewState == ERammsCurbWheelState::Planting)
		{
			W.bCapReleased = false;
		}
		W.PlantingFor = 0.0;
		W.SwingLow.Reset();
		W.LandHigh.Reset();
		W.NoGround.Reset();
		W.LoadTouch.Reset();
		W.Press.Reset();
		LatestAxle = M->Axle(Leg);
	}

	double FExecutor::ClampToReach(int32 Leg, double X, double Z) const
	{
		const double	m = In.Tuning.LegRangeMargin;
		const FVector2D R = M->Reach(Leg, X);
		if (R.X > R.Y)
		{
			return Z;
		}
		const double Lo = R.X + m, Hi = R.Y - m;
		return Lo <= Hi ? FMath::Clamp(Z, Lo, Hi) : 0.5 * (R.X + R.Y);
	}

	double FExecutor::SupportTarget(int32 Leg, const FExecMeasure& Measure, const FPlanAt& Ahead, double AheadCm, double Preload,
		const FVector2D& Bias) const
	{
		const FExecWheel& W = Wheels[Leg];
		const FExecLeg&	  L = Measure.Legs[Leg];
		const bool		  bFar = W.Plane == 1;
		// Where the wheel will be a servo lag from now.
		const FVector2D XY = FVector2D(L.WheelWorld.X, L.WheelWorld.Y) + Measure.Forward * AheadCm;
		const double	WorldZ = M->ContactCentreZ(Leg, XY, bFar, Ahead.Pitch, Ahead.Roll) + (bFar ? Bias.Y : Bias.X) - Preload;
		return M->LegZForWorldZ(Leg, L.XZ.X, WorldZ, BCmd, Ahead.Pitch, Ahead.Roll);
	}

	double FExecutor::SwingTarget(int32 Leg, const FExecMeasure& Measure, const FPlanAt& Ahead, double WorldZ, double ChassisRiseCm) const
	{
		const FExecLeg& L = Measure.Legs[Leg];
		const double	X = L.XZ.X;
		// In the planned attitude at the commanded height, and in the attitude
		// and at the height measured: whichever asks more (a tilt that lowers
		// the wheel raises it; one that raises it is not taken off). Each over
		// the chassis ChassisRiseCm higher than it stands (ChassisAtWindow).
		const double		 Rise = FMath::Max(0.0, ChassisRiseCm);
		const double		 Planned = M->LegZForWorldZ(Leg, X, WorldZ, BCmd + Rise, Ahead.Pitch, Ahead.Roll);
		const FChassisFrame& F = Measure.Frame;
		const double		 Measured =
			F.Z.Z > 0.1 ? (WorldZ - (Measure.OriginZ + Rise) - F.X.Z * X - F.Y.Z * M->LegY(Leg)) / F.Z.Z : Planned;
		return FMath::Max(Planned, Measured);
	}

	double FExecutor::ChassisRiseToWindow(int32 Leg) const
	{
		// Not while the rider holds the robot where it stands (the stick let go,
		// finishing in place): the chassis does not rise until it moves on, and
		// the lift goes clear over it as it stands. (A hold is the plan's own
		// wait: dropping the rise there would change the deadline the hold waits
		// on, and the hold flap. The lift watchdog judges a lift by the height
		// it is aimed at, so one waiting on the rise does not fault.)
		if (!LiftAtWindowHeightOn() || bOperatorPaused || bFinishInPlace)
		{
			return 0.0;
		}
		// How much higher the chassis will stand when this wheel reaches its
		// window: the plan's height there, as far as the chassis rises at
		// BaseHeightSpeed by then. A chassis coming down is not looked ahead to
		// (the wheel aimed over it as it stands is the higher, the safer).
		const FWheelPlan& P = Plan.Wheels[Leg];
		const FExecWheel& W = Wheels[Leg];
		const double	  Cos = FMath::Max(0.1, M->NormalShare());
		const double	  ToWindow = FMath::Max(0.0, (P.DUp - W.PastEdgeCm) / Cos);
		if (ToWindow <= 0.0)
		{
			return 0.0;
		}
		const double PlannedB = Between(S + ToWindow).B;
		if (PlannedB <= BCmd)
		{
			return 0.0;
		}
		const double BH = FMath::Max(0.1, static_cast<double>(In.Tuning.BaseHeightSpeed));
		return FMath::Min(PlannedB - BCmd, BH * SecondsTo(S + ToWindow));
	}

	double FExecutor::SwingWorldZ(int32 Leg, const FExecMeasure& Measure, double V) const
	{
		const FWheelPlan& P = Plan.Wheels[Leg];
		const FExecWheel& W = Wheels[Leg];
		const FExecLeg&	  L = Measure.Legs[Leg];
		const FVector2D	  XY(L.WheelWorld.X, L.WheelWorld.Y);
		const double	  Ahead = FMath::Max(0.0, V) * SwingAheadSeconds;
		const int32		  Steps = 6;
		double			  Z = -TNumericLimits<double>::Max();
		if (S < W.SDrop || (P.bHeldFromStart && S < P.SClear))
		{
			// Up to the most its window asks, as the plan carries it -- the higher
			// side found above its plane, that much higher.
			Z = W.ZTop + SwingRaise;
		}
		else
		{
			// Coming down as the terrain under it falls away, never under the far
			// surface's support (a climb's, raised as the far surface was found).
			Z = M->ContactCentreZ(Leg, XY, true) - M->Preload(Leg) + (M->IsClimb() ? SwingRaise : 0.0);
		}
		// And whatever its profile asks 0.3 s ahead, from where it is now, short of
		// where it may land.
		for (int32 k = 0; k <= Steps; ++k)
		{
			const FVector2D At = XY + Measure.Forward * (Ahead * k / Steps);
			if (k > 0 && M->GetTerrain().DistancePastEdge(At) > P.DDown)
			{
				break;
			}
			Z = FMath::Max(Z, M->ClearanceZ(Leg, At) + SwingRaise);
		}
		return Z;
	}

	void FExecutor::MeasuredWheels(const FExecMeasure& Measure, uint32 Without, uint32 With, TArray<FVector2D, TInlineAllocator<MaxPlanLegs>>& OutXZ,
		TArray<FMeasuredWheel, TInlineAllocator<MaxPlanLegs>>& OutWheels) const
	{
		const int32 N = Wheels.Num();
		OutXZ.Reset();
		OutWheels.Reset();
		for (int32 i = 0; i < N; ++i)
		{
			OutXZ.Add(Measure.Legs[i].XZ);
			FMeasuredWheel& W = OutWheels.AddDefaulted_GetRef();
			W.Centre = Measure.Legs[i].WheelWorld;
			W.bSupport = ((With >> i) & 1u) || (IsSupport(i) && !((Without >> i) & 1u));
			const bool bFar = (With >> i) & 1u ? Wheels[i].PastEdgeCm >= 0.0 : Wheels[i].Plane == 1;
			W.Gradient = (bFar ? M->GetTerrain().Far : M->GetTerrain().Near).Gradient;
		}
	}

	double FExecutor::MarginWithout(const FExecMeasure& Measure, uint32 Without, uint32 With) const
	{
		TArray<FVector2D, TInlineAllocator<MaxPlanLegs>>	  XZ;
		TArray<FMeasuredWheel, TInlineAllocator<MaxPlanLegs>> Ws;
		MeasuredWheels(Measure, Without, With, XZ, Ws);
		const FPoseMargin R =
			MeasuredMargin(In.Model, Measure.Frame, XZ, Ws, Measure.Seat, Measure.Forward, MarginAccelOf(In), MarginDecelOf(In));
		return R.Support >= 3 ? R.DynamicCm : -1e9;
	}

	double FExecutor::SeatMargin(const FExecMeasure& Measure, double SeatX) const
	{
		TArray<FVector2D, TInlineAllocator<MaxPlanLegs>>	  XZ;
		TArray<FMeasuredWheel, TInlineAllocator<MaxPlanLegs>> Ws;
		MeasuredWheels(Measure, 0, 0, XZ, Ws);
		FMeasuredSeat Seat;
		Seat.bValid = true;
		Seat.Pivot = FVector2D(SeatX, In.Model.Seat.HeightCm);
		Seat.PitchRad = Measure.Seat.bValid ? Measure.Seat.PitchRad : 0.0;
		const FPoseMargin R = MeasuredMargin(In.Model, Measure.Frame, XZ, Ws, Seat, Measure.Forward, MarginAccelOf(In), MarginDecelOf(In));
		return R.Support >= 3 ? R.DynamicCm : -1e9;
	}

	double FExecutor::SeatMarginWithout(const FExecMeasure& Measure, uint32 Without, double DeltaX) const
	{
		TArray<FVector2D, TInlineAllocator<MaxPlanLegs>>	  XZ;
		TArray<FMeasuredWheel, TInlineAllocator<MaxPlanLegs>> Ws;
		MeasuredWheels(Measure, Without, 0, XZ, Ws);
		// The seat as it is measured (a pivot behind its command, a platform
		// pitched by its linkage's sag: what the lift's permit reads), moved.
		FMeasuredSeat Seat = Measure.Seat;
		if (!Seat.bValid)
		{
			Seat.bValid = true;
			Seat.Pivot = FVector2D(SeatCmdX, In.Model.Seat.HeightCm);
			Seat.PitchRad = 0.0;
		}
		Seat.Pivot.X += DeltaX;
		const FPoseMargin R = MeasuredMargin(In.Model, Measure.Frame, XZ, Ws, Seat, Measure.Forward, MarginAccelOf(In), MarginDecelOf(In));
		return R.Support >= 3 ? R.DynamicCm : -1e9;
	}

	bool FExecutor::LoadShares(const FExecMeasure& Measure, uint32 Without, uint32 With, TArray<double, TInlineAllocator<MaxPlanLegs>>& OutShares) const
	{
		const int32 N = Wheels.Num();
		OutShares.Init(0.0, N);
		TArray<FVector2D, TInlineAllocator<MaxPlanLegs>>	  XZ;
		TArray<FMeasuredWheel, TInlineAllocator<MaxPlanLegs>> Ws;
		MeasuredWheels(Measure, Without, With, XZ, Ws);
		FVector								 Com = FVector::ZeroVector;
		TArray<FVector, TInlineAllocator<8>> Contacts;
		MeasuredContacts(In.Model, Measure.Frame, XZ, Ws, Measure.Seat, Com, Contacts);
		TArray<FVector2D, TInlineAllocator<8>> P;
		TArray<int32, TInlineAllocator<8>>	   Of;
		for (int32 i = 0; i < N && i < Contacts.Num(); ++i)
		{
			if (Ws[i].bSupport)
			{
				P.Add(FVector2D(Contacts[i].X, Contacts[i].Y));
				Of.Add(i);
			}
		}
		TArray<double> Shares;
		if (!MinNormLoadShares(P, FVector2D(Com.X, Com.Y), In.Model.MassKg * 9.80665, Shares))
		{
			return false;
		}
		for (int32 k = 0; k < Of.Num(); ++k)
		{
			OutShares[Of[k]] = Shares[k];
		}
		return true;
	}

	bool FExecutor::Overloaded(int32 Leg, const FExecMeasure& Measure, bool bCountCap) const
	{
		if (!bLoadCaps || CVarCurbLoadCapWalkHold.GetValueOnAnyThread() == 0 || !Measure.Legs.IsValidIndex(Leg) || !Wheels.IsValidIndex(Leg)
			|| M->Axle(Leg) != ERammsCurbAxle::Center)
		{
			return false;
		}
		const FExecLeg& L = Measure.Legs[Leg];
		const double	Weight = In.Model.MassKg * 9.80665;
		return (bCountCap && L.CapBoundShare >= 0.5) || (L.bLoad && Weight > 0.0 && L.LoadN > 0.7 * Weight);
	}

	void FExecutor::HoldLoadCaps(FExecCommand& Out) const
	{
		const int32 N = Wheels.Num();
		Out.LegLoadCapN.SetNum(N);
		Out.LegLoadShareN.SetNum(N);
		for (int32 i = 0; i < N; ++i)
		{
			Out.LegLoadCapN[i] = bRunning && bLoadCaps ? Wheels[i].LoadCapN : 0.0;
			Out.LegLoadShareN[i] = bRunning && bLoadCaps ? Wheels[i].LoadShareN : 0.0;
		}
	}

	void FExecutor::UpdateLoadCaps(const FExecMeasure& Measure, FExecCommand& Out, double Dt)
	{
		const int32 N = Wheels.Num();
		auto		NoCaps = [&]() {
			   for (FExecWheel& W : Wheels)
			   {
				   W.LoadCapN = W.LoadShareN = 0.0;
			   }
			   HoldLoadCaps(Out);
		};
		if (!bLoadCaps || !(In.Model.MassKg > 0.0) || Measure.Legs.Num() != N || N > 32)
		{
			NoCaps();
			return;
		}
		const double Weight = In.Model.MassKg * 9.80665;
		const double OffCm = FMath::Max(0.0, static_cast<double>(CVarCurbLoadCapOffSurfaceCm.GetValueOnAnyThread()));
		// A carrying wheel standing off its surface carries nothing: the others
		// share the weight without it.
		uint32 Off = 0;
		for (int32 i = 0; i < N; ++i)
		{
			FExecWheel& W = Wheels[i];
			if (!IsSupport(i) || OffCm <= 0.0)
			{
				W.bOffSurface = false;
			}
			else if (W.BottomCm > OffCm)
			{
				W.bOffSurface = true;
			}
			else if (W.BottomCm < 0.6 * OffCm)
			{
				W.bOffSurface = false;
			}
			Off |= IsSupport(i) && W.bOffSurface ? 1u << i : 0u;
		}
		TArray<double, TInlineAllocator<MaxPlanLegs>> Share;
		if (!LoadShares(Measure, Off, 0, Share))
		{
			NoCaps();
			++Counts.LoadCapOffTicks;
			if (!bLoadCapsOffLogged)
			{
				int32 Carrying = 0;
				for (int32 i = 0; i < N; ++i)
				{
					Carrying += IsSupport(i) && !((Off >> i) & 1u) ? 1 : 0;
				}
				Log(FString::Printf(TEXT("load caps off: the centre of mass outside the %d wheels carrying"), Carrying));
				bLoadCapsOffLogged = true;
			}
			return;
		}
		bLoadCapsOffLogged = false;
		const double Margin = FMath::Max(0.0, static_cast<double>(CVarCurbLoadCapMargin.GetValueOnAnyThread()));
		const double LandingMargin = FMath::Max(0.0, static_cast<double>(CVarCurbLoadCapLandingMargin.GetValueOnAnyThread()));
		const double Floor = FMath::Max(0.0, static_cast<double>(CVarCurbLoadCapFloorN.GetValueOnAnyThread()));
		const bool	 bAllLegs = CVarCurbLoadCapLegs.GetValueOnAnyThread() != 0;
		const double ReleaseCm = static_cast<double>(CVarCurbLoadCapReleaseCm.GetValueOnAnyThread());
		const double ReleaseSeconds = static_cast<double>(CVarCurbLoadCapReleaseSeconds.GetValueOnAnyThread());
		const double ArmSeconds = LoadSeconds + FMath::Max(0.0, static_cast<double>(In.Tuning.ServoLagSeconds));
		bool		 bBound = false;
		for (int32 i = 0; i < N; ++i)
		{
			FExecWheel&		W = Wheels[i];
			const FExecLeg& L = Measure.Legs[i];
			double			ShareN = Share[i];
			double			CapN = 0.0;
			switch (W.State)
			{
				case ERammsCurbWheelState::Planted:
					// (Off its surface it carries no share: held at the floor, as a
					// loading wheel is, for when it comes back down.)
					if (bAllLegs && !W.bCapReleased)
					{
						CapN = FMath::Max(Floor, (1.0 + Margin) * ShareN);
					}
					break;
				case ERammsCurbWheelState::Loading:
					CapN = FMath::Max(Floor, (1.0 + Margin) * ShareN);
					break;
				case ERammsCurbWheelState::Planting:
				{
					// The share it will carry once down.
					TArray<double, TInlineAllocator<MaxPlanLegs>> With;
					ShareN = LoadShares(Measure, Off, 1u << i, With) ? With[i] : 0.0;
					CapN = FMath::Max(Floor, (1.0 + LandingMargin) * ShareN);
					break;
				}
				default:
					ShareN = 0.0;
					break;
			}
			if (W.bStanceUp)
			{
				CapN = 0.0;
			}
			// A planted leg that sags over its command against its cap -- the
			// share too little for it -- has the cap taken off until it next
			// lifts or lands (never while landing or loading: that is the cap's
			// job).
			if (W.State == ERammsCurbWheelState::Planted && CapN > 0.0 && Elapsed - W.Since >= ArmSeconds)
			{
				// (A cap that was sent and found binding: a backend that reads no
				// efforts takes no caps either.)
				const bool bSag = L.XZ.Y - L.LagZ > ReleaseCm && L.CapBoundShare >= LoadCapBoundShare;
				W.CapSagFor = bSag ? W.CapSagFor + Dt : 0.0;
				if (W.CapSagFor > ReleaseSeconds)
				{
					W.bCapReleased = true;
					W.CapSagFor = 0.0;
					CapN = 0.0;
					++Counts.LoadCapReleases;
					Log(FString::Printf(TEXT("'%s' its load cap released: held %.1f cm over its command for %.2f s"), *In.Legs[i].Name.ToString(),
						L.XZ.Y - L.LagZ, ReleaseSeconds));
				}
			}
			else
			{
				W.CapSagFor = 0.0;
			}
			bBound = bBound || (IsSupport(i) && CapN > 0.0 && L.CapBoundShare >= LoadCapBoundShare);
			W.LoadShareN = ShareN;
			W.LoadCapN = CapN;
		}
		Counts.LoadCapBoundTicks += bBound ? 1 : 0;
		HoldLoadCaps(Out);
		if (CVarCurbLoadCapLog.GetValueOnAnyThread() != 0)
		{
			FString Line = TEXT("loads:");
			for (int32 i = 0; i < N; ++i)
			{
				const FExecWheel& W = Wheels[i];
				const FExecLeg&	  L = Measure.Legs[i];
				Line += FString::Printf(TEXT(" %s %s share %.0f cap %.0f load %s bound %.2f%s;"), *In.Legs[i].Name.ToString(), WheelStateName(W.State),
					W.LoadShareN, W.LoadCapN, L.bLoad ? *FString::Printf(TEXT("%.0f"), L.LoadN) : TEXT("-"), L.CapBoundShare,
					W.bOffSurface ? TEXT(" off") : TEXT(""));
			}
			Log(FString::Printf(TEXT("%s (W %.0f N)"), *Line, Weight));
		}
	}

	bool FExecutor::LiftPermit(int32 Leg, const FExecMeasure& Measure, const FLevelState& Level, FString& OutWhy, uint32* OutMarginSet) const
	{
		if (OutMarginSet)
		{
			*OutMarginSet = 0;
		}
		const FWheelPlan&		P = Plan.Wheels[Leg];
		const FRammsCurbTuning& T = In.Tuning;
		if (bOperatorPaused || bFinishInPlace)
		{
			OutWhy = bFinishInPlace ? TEXT("the crossing is finishing in place") : TEXT("the rider's stick is not held forward");
			return false;
		}
		if (!Level.bLevelled)
		{
			OutWhy = TEXT("the level-in is not done");
			return false;
		}
		if (bMarginHold)
		{
			OutWhy = FString::Printf(TEXT("the robot is measured %.2f cm inside its wheels, under MinLiveStabilityMarginCm %.1f: holding"), LiveMarginCm,
				T.MinLiveStabilityMarginCm);
			return false;
		}
		for (int32 j = 0; j < Wheels.Num(); ++j)
		{
			if (((P.MustBeDownMask >> j) & 1u) && !IsDownFor(j, Leg))
			{
				OutWhy = FString::Printf(TEXT("waits for '%s' to land (it is %s)"), *In.Legs[j].Name.ToString(), WheelStateName(Wheels[j].State));
				return false;
			}
		}
		uint32 Set = 1u << Leg;
		for (int32 j = 0; j < Wheels.Num(); ++j)
		{
			Set |= IsSupport(j) ? 0u : (1u << j);
		}
		if (IsForbiddenSet(In.Model, Set, In.Terrain.StepHeightCm >= 0.0f))
		{
			OutWhy = FString::Printf(TEXT("it would leave a set the gait never lifts together off the ground (mask %x)"), Set);
			return false;
		}
		// The plan has these off the ground together somewhere between here and
		// the wheel's window.
		const double Ds = Plan.SampleCm;
		const int32	 K0 = FMath::Clamp(FMath::FloorToInt(S / Ds) - 2, 0, Plan.Samples.Num() - 1);
		const int32	 K1 = FMath::Clamp(FMath::CeilToInt(P.SClear / Ds) + 2, K0, Plan.Samples.Num() - 1);
		bool		 bPlanned = false;
		for (int32 k = K0; k <= K1 && !bPlanned; ++k)
		{
			bPlanned = (Set & ~Plan.Samples[k].AirborneMask) == 0;
		}
		if (!bPlanned)
		{
			OutWhy = FString::Printf(TEXT("the plan never has these off the ground together here (mask %x)"), Set);
			return false;
		}
		// A centre wheel off its planned fore/aft (walking behind its plan) moves
		// the support the lift was planned with: the lift then waits unless the
		// robot, measured as it stands, keeps the planned margin with it up.
		// (Blocking on the offset alone braked a descent to a stop for a centre
		// wheel 2 cm behind its walk, with 18 cm of margin measured.)
		const FPlanAt Here = Between(S);
		const double  Margin = MarginWithout(Measure, Set);
		for (int32 Side = 0; Side < 2; ++Side)
		{
			const int32 C = Centre[Side];
			if (C != INDEX_NONE && C != Leg && FMath::Abs(Measure.Legs[C].XZ.X - Here.X[Side]) > PermitToleranceCm && Margin < T.MinStabilityMargin)
			{
				OutWhy = FString::Printf(TEXT("'%s' is %.1f cm off its planned fore/aft %.1f, and with it up the robot would stand %.2f cm "
											  "inside its wheels (MinStabilityMargin %.1f)"),
					*In.Legs[C].Name.ToString(), Measure.Legs[C].XZ.X - Here.X[Side], Here.X[Side], Margin, T.MinStabilityMargin);
				if (OutMarginSet && Margin < T.MinLiveStabilityMarginCm + (CVarCurbLiftMarginGuard.GetValueOnAnyThread() != 0 ? MarginReleaseCm : 0.0))
				{
					*OutMarginSet = Set;
				}
				return false;
			}
		}
		// (With Ramms.Curb.LiftMarginGuard, MarginReleaseCm over it: where a margin
		// hold would let the robot go on.)
		const double LiveFloor = T.MinLiveStabilityMarginCm + (CVarCurbLiftMarginGuard.GetValueOnAnyThread() != 0 ? MarginReleaseCm : 0.0);
		if (Margin < LiveFloor)
		{
			OutWhy = FString::Printf(TEXT("with it up the robot would stand %.2f cm inside its wheels (MinLiveStabilityMarginCm %.1f, %.2f to lift)"), Margin,
				T.MinLiveStabilityMarginCm, LiveFloor);
			if (OutMarginSet)
			{
				*OutMarginSet = Set;
			}
			return false;
		}
		// The chassis where it is sent (its steady offset, the preloads' and the
		// servos' sag, taken out): the lift's reach and clearance were planned
		// at that height.
		const double Off = Measure.OriginZ - BCmdLag - BOffset;
		if (FMath::Abs(Off) > PermitToleranceCm)
		{
			OutWhy = FString::Printf(TEXT("the chassis is %+.2f cm off its commanded height (more than %.1f)"), Off, PermitToleranceCm);
			return false;
		}
		// Over the time it will be up, at the plan's poses, with it up and every
		// wheel up now that the plan has down by then still up.
		double		 At = S;
		const double Predicted = PredictedMargin(Leg, Measure, At);
		if (Predicted < T.MinStabilityMargin)
		{
			OutWhy = FString::Printf(TEXT("with it up, and the wheels landing late still up, the plan's pose at %.0f cm would stand %.2f cm "
										  "inside its wheels (MinStabilityMargin %.1f)"),
				At, Predicted, T.MinStabilityMargin);
			return false;
		}
		return true;
	}

	double FExecutor::LiftDeadline(int32 Leg, const FExecMeasure& Measure) const
	{
		const FExecWheel&		W = Wheels[Leg];
		const FExecLeg&			L = Measure.Legs[Leg];
		const FWheelPlan&		P = Plan.Wheels[Leg];
		const FRammsCurbTuning& T = In.Tuning;
		const double			Cos = FMath::Max(0.1, M->NormalShare());
		const double			Span = FMath::Max(0.0, (P.DDown - W.PastEdgeCm) / Cos);
		if (!bLevelInBegun)
		{
			// Held in the drive stance: the level-in raises it (and the late level-in
			// cap times that).
			return TNumericLimits<double>::Max();
		}
		const FVector2D XY(L.WheelWorld.X, L.WheelWorld.Y);
		const double	Frame = L.WheelWorld.Z - L.XZ.Y - Measure.OriginZ;
		const double	Off = Measure.OriginZ - BCmd;
		// A centre wheel walks as the plan has it while it rises (unless the
		// centre wheels hold their fore/aft for a landing late): aft, it reaches
		// each point of its profile that much more travel on, which the planner
		// timed its lift with -- taken 1:1 with the chassis, the deadline held the
		// robot under the plan's speed at every such lift. Only the walk it is
		// sure to make (WalkAhead: none aft for a leg not following its command).
		const bool bWalks = M->IsCentre(Leg) && !bCentresHeld && LiftWalkOn();
		// The leg height (chassis frame) the profile asks at each point ahead from
		// its window on (short of it the wheel may still be rising from the ground,
		// as the plan has it), the chassis as the plan has it there; no height
		// where it asks none.
		constexpr double					  StepCm = 1.0;
		TArray<double, TInlineAllocator<128>> Need;
		for (double X = 0.0; X <= Span + 1e-6 && Need.Num() < 128; X += StepCm)
		{
			const double Along = X + (bWalks ? WalkAhead(Leg, Measure, X) : 0.0);
			if (W.PastEdgeCm + Along * Cos < P.DUp)
			{
				Need.Add(-TNumericLimits<double>::Max());
				continue;
			}
			const double World = M->ClearanceZ(Leg, XY + Plan.Heading * Along) + SwingRaise - ExecProfileToleranceCm;
			Need.Add(World - (Between(S + X).B + Off) - Frame);
		}
		// The leg's height in time: its command a trapezoid towards its target,
		// the leg following with the servo lag -- and a corner's no faster than
		// its crank turns it there (CrankRiseCmS, as PredictRise has it).
		constexpr double							   StepS = 0.01;
		constexpr int32								   MaxSteps = 400;
		const double								   Tau = FMath::Max(1e-3, static_cast<double>(T.ServoLagSeconds));
		const double								   CrankRate = M->IsCentre(Leg) ? 0.0 : static_cast<double>(In.Legs[Leg].MaxCrankRateRadS);
		TArray<double, TInlineAllocator<MaxSteps + 1>> H;
		{
			// (Held where it is while it unloads, as PredictRise has it.)
			const double Unload = UnloadLeft(Leg);
			double		 C = W.CmdZ, Cv = W.CmdVz, Hh = L.XZ.Y;
			H.Add(Hh);
			for (int32 k = 0; k < MaxSteps; ++k)
			{
				TrackTrapezoid(C, Cv, W.TargetZ, T.LegSpeed, T.LegAcceleration, StepS);
				double Step = k * StepS < Unload ? 0.0 : (C - Hh) * FMath::Min(1.0, StepS / Tau);
				if (CrankRate > 0.0)
				{
					const double Most = CrankRiseCmS(Leg, Hh, CrankRate) * StepS;
					Step = FMath::Clamp(Step, -Most, Most);
				}
				Hh += Step;
				H.Add(Hh);
			}
		}
		// What its leg cannot reach at any speed on the chassis as it is now comes
		// with the chassis rising along the plan -- with distance, not time --
		// and slowing would not bring it: the deadline asks only for what the leg
		// can reach, in time.
		for (double& N : Need)
		{
			N = FMath::Min(N, H.Last() - 0.01);
		}
		auto Clears = [&](double V) {
			for (int32 j = 0; j < Need.Num(); ++j)
			{
				const double Time = j * StepCm / FMath::Max(V, 1e-3);
				const double U = Time / StepS;
				const int32	 K = FMath::FloorToInt(U);
				const double Height = K >= MaxSteps ? H.Last() : FMath::Lerp(H[K], H[K + 1], U - K);
				if (Height < Need[j])
				{
					return false;
				}
			}
			return true;
		};
		const double Most = FMath::Max(FMath::Max(VCmd, VHat), 1.0);
		if (Clears(Most))
		{
			return TNumericLimits<double>::Max();
		}
		double Lo = 0.0, Hi = Most;
		for (int32 n = 0; n < 16; ++n)
		{
			const double Mid = 0.5 * (Lo + Hi);
			(Clears(Mid) ? Lo : Hi) = Mid;
		}
		return Lo;
	}

	double FExecutor::PredictRise(int32 Leg, const FExecMeasure& Measure, double Ahead, FRise& Sim) const
	{
		const FExecWheel&		W = Wheels[Leg];
		const FExecLeg&			L = Measure.Legs[Leg];
		const FRammsCurbTuning& T = In.Tuning;
		const double			Tau = FMath::Max(1e-3, static_cast<double>(T.ServoLagSeconds));
		const double			V = FMath::Max(1.0, VHat);
		const double			Frame = L.WheelWorld.Z - L.XZ.Y - Measure.OriginZ;
		const double			Off = Measure.OriginZ - BCmd;
		if (!Sim.bStarted)
		{
			Sim.bStarted = true;
			Sim.Time = 0.0;
			Sim.C = W.CmdZ;
			Sim.Cv = W.CmdVz;
			Sim.H = L.XZ.Y;
		}
		// A corner's crank turns no faster than its rate limit (its motor's
		// profile holds it there, whatever the command): the leg rises no
		// faster than that turns it at the height it is at -- slowly near the
		// crank's bottom, where a turn lifts the wheel little. Taken at the
		// command's own rate, a crank-bound lift read as rising in time until
		// late, and the braking cap then stopped the robot for it.
		const double CrankRate = M->IsCentre(Leg) ? 0.0 : static_cast<double>(In.Legs[Leg].MaxCrankRateRadS);
		// A lift still on the ground rises only once it has unloaded: its leg
		// held where it is for what is left of UnloadSeconds (its motor at its
		// torque as the robot's weight comes off it).
		const double	 Unload = UnloadLeft(Leg);
		constexpr double StepS = 0.01;
		for (; Sim.Time + StepS <= Ahead / V; Sim.Time += StepS)
		{
			// Headed for the height its target asks in the world, on the chassis as
			// the plan has it then, no higher than its leg reaches.
			const double B = Between(S + V * Sim.Time).B + Off;
			const double Target = ClampToReach(Leg, L.XZ.X, W.TargetZ + W.TargetRiseCm + (Measure.OriginZ - B));
			TrackTrapezoid(Sim.C, Sim.Cv, Target, T.LegSpeed, T.LegAcceleration, StepS);
			double Step = Sim.Time < Unload ? 0.0 : (Sim.C - Sim.H) * FMath::Min(1.0, StepS / Tau);
			if (CrankRate > 0.0)
			{
				const double Most = CrankRiseCmS(Leg, Sim.H, CrankRate) * StepS;
				Step = FMath::Clamp(Step, -Most, Most);
			}
			Sim.H += Step;
		}
		return Between(S + Ahead).B + Off + Sim.H + Frame;
	}

	double FExecutor::UnloadLeft(int32 Leg) const
	{
		const FExecWheel& W = Wheels[Leg];
		return W.State == ERammsCurbWheelState::Lifting && W.BottomCm <= TouchCm ? FMath::Max(0.0, UnloadSeconds - (Elapsed - W.Since)) : 0.0;
	}

	double FExecutor::CrankRiseCmS(int32 Leg, double Z, double CrankRateRadS) const
	{
		const double Turn = FMath::Abs(M->CornerCrank(Leg, Z + CrankSlopeCm) - M->CornerCrank(Leg, Z - CrankSlopeCm)) / (2.0 * CrankSlopeCm);
		return Turn > 1e-6 ? CrankRateRadS / Turn : TNumericLimits<double>::Max();
	}

	double FExecutor::PlantingTarget(int32 Leg, const FExecMeasure& Measure, double AheadCm, const FVector2D& Bias, double PressCm) const
	{
		const FExecWheel&	 W = Wheels[Leg];
		const FExecLeg&		 L = Measure.Legs[Leg];
		const bool			 bFar = W.Plane == 1;
		const FVector2D		 XY = FVector2D(L.WheelWorld.X, L.WheelWorld.Y) + Measure.Forward * AheadCm;
		const double		 WorldZ = M->ContactCentreZ(Leg, XY, bFar, Measure.AttitudeDeg.X, Measure.AttitudeDeg.Y) + (bFar ? Bias.Y : Bias.X) - PressCm;
		const FChassisFrame& F = Measure.Frame;
		// From the chassis as it will be a servo lag on, as the leg will: where
		// it is, moved by what the lag model has still to follow of the plan's
		// height (a chassis coming down would otherwise have the leg set down too
		// long, and lift the base as it lands).
		const double Origin = Measure.OriginZ + (BCmd - BCmdLag);
		return F.Z.Z > 0.1 ? (WorldZ - Origin - F.X.Z * L.XZ.X - F.Y.Z * M->LegY(Leg)) / F.Z.Z : W.CmdZ;
	}

	void FExecutor::LandingWork(int32 Leg, const FExecMeasure& Measure, double& OutGate, double& OutSeconds) const
	{
		const FWheelPlan& P = Plan.Wheels[Leg];
		const FExecWheel& W = Wheels[Leg];
		const double	  Cos = FMath::Max(0.1, M->NormalShare());
		OutGate = 0.0;
		OutSeconds = 0.0;
		switch (W.State)
		{
			case ERammsCurbWheelState::Planted:
				if (W.Plane == 1)
				{
					return;
				}
				// Still to cross: its landing is a distance away, then its plant.
				OutGate = FMath::Max(0.0, (P.DDown - W.LandedPastCm) / Cos);
				OutSeconds = P.TPlant + P.TLoad;
				return;
			case ERammsCurbWheelState::Loading:
				// A leg at its reach takes no load until the chassis comes down to it.
				OutGate = W.bReachClamped ? ReachGate(Leg) : 0.0;
				OutSeconds = FMath::Max(0.0, P.TLoad - W.Loading);
				return;
			case ERammsCurbWheelState::Planting:
			{
				// Coming down: what is left of its plant (the lag model's), then its
				// load; a leg at its reach, once the plan's chassis has come down to
				// it.
				const FRammsCurbTuning& T = In.Tuning;
				const double			Down = FMath::Max(0.0, Measure.Legs[Leg].XZ.Y - W.TargetZ);
				OutGate = W.bReachClamped ? ReachGate(Leg) : 0.0;
				OutSeconds = FMath::Min(P.TPlant, DescentSeconds(Down, T.LegSpeed, T) + T.ServoLagSeconds) + P.TLoad;
				return;
			}
			default: // Lifting, Clear, Held: it lands once past its window
				OutGate = FMath::Max(0.0, (P.DDown - W.LandedPastCm) / Cos);
				OutSeconds = P.TPlant + P.TLoad;
				return;
		}
	}

	double FExecutor::DeadlineCap(const FExecMeasure& Measure, int32& OutLeg) const
	{
		const FRammsCurbTuning& T = In.Tuning;
		const double			Cos = FMath::Max(0.1, M->NormalShare());
		const bool				bClimb = M->IsClimb();
		const double			Dec = FMath::Max(1.0, static_cast<double>(T.Deceleration));
		double					Cap = TNumericLimits<double>::Max();
		OutLeg = INDEX_NONE;
		auto Offer = [&](double V, int32 Leg) {
			if (V < Cap)
			{
				Cap = FMath::Max(0.0, V);
				OutLeg = Leg;
			}
		};
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			const FWheelPlan& P = Plan.Wheels[i];
			const FExecWheel& W = Wheels[i];
			// How far (along the heading) the wheel is from its window: where it
			// must be clear by. Past it, nothing to cap.
			const double Phys = (P.DUp - W.PastEdgeCm) / Cos;
			if (Phys <= 0.0)
			{
				continue;
			}
			// For a planted centre wheel, after the walk the plan has it make
			// before then, as far as it can make it (WalkCredit): walked aft before
			// its lift, it has that much more room (taken where it stands, forward
			// for the front corners' crossing, the deadline would hold the robot
			// under the plan's speed at every such hand-off); walked forward, less
			// -- down to none, which caps the speed to a stop rather than dropping
			// the wheel's caps while it is still short of its window.
			double Room = Phys;
			if (M->IsCentre(i) && W.State == ERammsCurbWheelState::Planted)
			{
				Room = FMath::Max(0.0, Phys + WalkCredit(i, Measure, Phys));
			}
			if (W.bStanceUp)
			{
				continue;
			}
			if (W.State == ERammsCurbWheelState::Lifting || (W.State == ERammsCurbWheelState::Held && !W.bLower))
			{
				// Rising (or carried up from the drive stance): clear by its window,
				// at the rate its leg rises -- on a descent it is off the ground
				// already, which is all its window asks.
				if (!bClimb)
				{
					continue;
				}
				Offer(LiftDeadline(i, Measure), i);
				continue;
			}
			if (W.State != ERammsCurbWheelState::Planted || W.Plane != 0 || P.bHeldFromStart)
			{
				continue;
			}
			// Its lift still to begin. Waiting for wheels to land first (its
			// MustBeDownMask): each such wheel's landing is a distance away (it is
			// set down past its own window), then its plant and load, then this
			// lift -- the gap the plan timed (its gap caps), braked down to from
			// now. Blocked otherwise: the lift from now. Neither: its own trigger
			// starts it in time.
			const double Lift = (bClimb ? (P.TLiftMin > 0.0 ? P.TLiftMin : P.TLift) : UnloadSeconds) + ExecGapMarginSeconds;
			for (int32 j = 0; j < Wheels.Num(); ++j)
			{
				if (!((P.MustBeDownMask >> j) & 1u) || IsDownFor(j, i))
				{
					continue;
				}
				double Gate = 0.0, Work = 0.0;
				LandingWork(j, Measure, Gate, Work);
				// (Down is enough for it: its load not waited for.)
				if ((P.TouchSufficesMask >> j) & 1u)
				{
					Work = FMath::Max(0.0, Work - Plan.Wheels[j].TLoad);
				}
				const double After = (Room - Gate) / FMath::Max(Work + Lift, static_cast<double>(MinDeadlineSeconds));
				Offer(After <= 0.0 ? 0.0 : FMath::Sqrt(After * After + 2.0 * Dec * Gate), i);
			}
			if (W.bBlocked)
			{
				Offer(Room / (Lift + T.ServoLagSeconds), i);
			}
		}
		return Cap;
	}

	double FExecutor::WalkCredit(int32 Leg, const FExecMeasure& Measure, double RoomCm) const
	{
		if (!M->IsCentre(Leg) || !Measure.Legs.IsValidIndex(Leg))
		{
			return 0.0;
		}
		double Walk = Measure.Legs[Leg].XZ.X - Between(Plan.Wheels[Leg].SClear).X[M->Side(Leg)];
		if (Walk > 0.0)
		{
			// Aft: room it has only once it has walked there -- not while the centre
			// wheels hold their fore/aft (a landing late), and no further than it
			// can walk while the chassis covers the room it has now.
			if (bCentresHeld)
			{
				return 0.0;
			}
			const double CSS = FMath::Max(0.1, static_cast<double>(In.Tuning.CenterShiftSpeed));
			const double V = FMath::Max(1.0, FMath::Max(VHat, VCmd));
			Walk = FMath::Min(Walk, CSS * FMath::Max(0.0, RoomCm) / V);
		}
		return Walk;
	}

	double FExecutor::SupportCeiling(int32 Leg, const FExecMeasure& Measure, const FPlanAt& Ahead, double AheadCm, const FVector2D& Bias) const
	{
		const FExecLeg& L = Measure.Legs[Leg];
		const FVector2D R = M->Reach(Leg, L.XZ.X);
		if (R.X > R.Y)
		{
			return TNumericLimits<double>::Max();
		}
		// The leg's support target is linear in the chassis height (its slope the
		// attitude's): at BCmd, and the chassis height at which it comes down to
		// the bottom of its reach, LegRangeMargin kept.
		const FExecWheel& W = Wheels[Leg];
		const bool		  bFar = W.Plane == 1;
		const FVector2D	  XY = FVector2D(L.WheelWorld.X, L.WheelWorld.Y) + Measure.Forward * AheadCm;
		const double	  WorldZ = M->ContactCentreZ(Leg, XY, bFar, Ahead.Pitch, Ahead.Roll) + (bFar ? Bias.Y : Bias.X) - M->Preload(Leg);
		const double	  Z0 = M->LegZForWorldZ(Leg, L.XZ.X, WorldZ, BCmd, Ahead.Pitch, Ahead.Roll);
		const double	  Z1 = M->LegZForWorldZ(Leg, L.XZ.X, WorldZ, BCmd + 1.0, Ahead.Pitch, Ahead.Roll);
		const double	  PerCm = Z0 - Z1; // the leg comes down this much (cm) per cm the chassis rises
		if (PerCm <= 1e-6)
		{
			return TNumericLimits<double>::Max();
		}
		return BCmd + (Z0 - (R.X + In.Tuning.LegRangeMargin)) / PerCm;
	}

	double FExecutor::TouchDistance(int32 Leg, const FExecMeasure& Measure) const
	{
		// Along the heading from where the wheel is, the first point at which the
		// terrain under its footprint -- not dilated, no clearance -- comes up to
		// its rim: the rim rising as its leg does, its command going on to where
		// it is headed and the leg following it with the servo lag -- while the
		// leg follows its lag model; at the height it is now when it does not
		// (stalled, or held down).
		const FExecLeg&			L = Measure.Legs[Leg];
		const FExecWheel&		W = Wheels[Leg];
		const FRammsCurbTuning& T = In.Tuning;
		const FVector2D			XY(L.WheelWorld.X, L.WheelWorld.Y);
		const FWheelPlan&		P = Plan.Wheels[Leg];
		const double			Cos = FMath::Max(0.1, M->NormalShare());
		const double			Span = FMath::Max(0.0, (P.DDown - W.PastEdgeCm) / Cos);
		FRise					Sim;
		// A centre wheel walks as the plan has it while it rises, as in its lift
		// deadline (LiftDeadline): aft, it meets each point that much more travel
		// on -- taken 1:1 with the chassis, a lift timed on its walk read as
		// headed into the face. Only the walk it is sure to make (WalkAhead).
		const bool	 bWalks = M->IsCentre(Leg) && !bCentresHeld && LiftWalkOn();
		const double Most = Span + (bWalks ? WalkedSearchCm : 0.0);
		for (double Ahead = 0.0; Ahead <= Most + 1e-6; Ahead += TouchStepCm)
		{
			const FVector2D At = XY + Plan.Heading * (Ahead + (bWalks ? WalkAhead(Leg, Measure, Ahead) : 0.0));
			if (Ahead > Span && M->GetTerrain().DistancePastEdge(At) >= P.DDown)
			{
				break;
			}
			// Only where its footprint reaches the edge: on its own side, the surface
			// it rises from (into which a preloaded wheel is pressed) is no
			// obstacle.
			if (M->GetTerrain().DistancePastEdge(At) + P.Eps < 0.0)
			{
				continue;
			}
			const double Z = PredictRise(Leg, Measure, Ahead, Sim);
			if (ClearanceHeight(M->GetTerrain(), At, M->RollDirection(Leg), M->Radius(Leg), M->TyreWidth(Leg), 0.0) + SwingRaise > Z)
			{
				return Ahead;
			}
		}
		return TNumericLimits<double>::Max();
	}

	double FExecutor::WalkedDistance(int32 Leg, const FExecMeasure& Measure, double OneToOneCm, double ToCm) const
	{
		if (!M->IsCentre(Leg) || bCentresHeld || !BrakeWalkOn() || !Measure.Legs.IsValidIndex(Leg))
		{
			return OneToOneCm;
		}
		// The plan's fore/aft is a function of the travel, so the walk goes on as
		// the robot brakes: the travel at which the wheel, walking so from where
		// it stands (WalkAhead: only the walk it is sure to make), comes to its
		// window (or ToCm past the edge) -- TouchMarginCm kept for the leg's lag.
		return WalkedRoomCm(Wheels[Leg].PastEdgeCm, ToCm < TNumericLimits<double>::Max() ? ToCm : Plan.Wheels[Leg].DUp,
			FMath::Max(0.1, M->NormalShare()), OneToOneCm, [&](double A) { return WalkAhead(Leg, Measure, A); });
	}

	bool FExecutor::IsOnBump(int32 Leg, TConstArrayView<FTerrainProbe> Probes, const FTerrainCheck& Check) const
	{
		const int32				 Plane = Wheels[Leg].Plane;
		const FRammsCurbTerrain& Terrain = M->GetTerrain();
		const auto&				 Surface = Plane == 1 ? Terrain.Far : Terrain.Near;
		for (const FTerrainProbe& P : Probes)
		{
			if (P.Leg == Leg && P.bHit && FMath::Abs(P.AheadCm) < 1e-6 && Check.Probes[Plane] >= MinProbesForBump
				&& P.Z - Surface.HeightAt(P.XY) > Check.MedianCm[Plane] + TerrainSeenCm)
			{
				return true;
			}
		}
		return false;
	}

	double WalkedRoomCm(double PastEdgeCm, double WindowCm, double Cos, double OneToOneCm, TFunctionRef<double(double)> Walk)
	{
		const double Most = OneToOneCm + WalkedSearchCm;
		// The room taken 1:1 is the least there is, where it does not walk forward
		// into its window within that. (TouchMarginCm less than a step past it
		// was less: a robot braked to rest on that stood short of where the
		// wheel lifts, and waited there for it to lift.)
		const double Least = PastEdgeCm + (OneToOneCm + Walk(OneToOneCm)) * Cos <= WindowCm + 1e-6 ? OneToOneCm : 0.0;
		for (double A = 0.0; A <= Most; A += TouchStepCm)
		{
			if (PastEdgeCm + (A + Walk(A)) * Cos >= WindowCm)
			{
				return FMath::Max(Least, A - (A > OneToOneCm ? TouchMarginCm : 0.0));
			}
		}
		return Most;
	}

	double FExecutor::WalkAhead(int32 Leg, const FExecMeasure& Measure, double AheadCm) const
	{
		const int32		Side = M->Side(Leg);
		const FExecLeg& L = Measure.Legs[Leg];
		const double	XHere = Between(S).X[Side];
		// A lift begun under LegStartSeconds ago: its 5-bar's servos still
		// starting the walk it began with it -- off a lag model that has no
		// start in it, and behind a plan that walks it aft at once -- but not
		// stalled: the plan's walk from here on credited. (Not credited, the
		// braking cap took the wheel 1:1 with the chassis into its window and
		// stopped the robot at a lift the plan had timed on that walk.)
		const FExecWheel& W = Wheels[Leg];
		const bool		  bStarting = W.State == ERammsCurbWheelState::Lifting && Elapsed - W.Since < LegStartSeconds();
		return WalkAheadCm(L.XZ.X, XHere, Between(S + AheadCm).X[Side], bStarting || WalkTracking(L.XZ.X, XHere, L.bLagX, L.LagX));
	}

	double FExecutor::BrakingCap(const FExecMeasure& Measure, int32& OutLeg) const
	{
		const FRammsCurbTuning& T = In.Tuning;
		const double			Cos = FMath::Max(0.1, M->NormalShare());
		const bool				bClimb = M->IsClimb();
		double					Cap = TNumericLimits<double>::Max();
		OutLeg = INDEX_NONE;
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			const FWheelPlan& P = Plan.Wheels[i];
			const FExecWheel& W = Wheels[i];
			if (W.PastEdgeCm >= P.DDown || W.bStanceUp)
			{
				continue;
			}
			double Distance = TNumericLimits<double>::Max();
			// Its room to where it may come (cm past the edge), where that is not
			// its window: a lifting wheel's still on the ground.
			double To = TNumericLimits<double>::Max();
			if (bClimb)
			{
				if (W.State == ERammsCurbWheelState::Lifting || (W.State == ERammsCurbWheelState::Held && !W.bLower))
				{
					// Rising as its lag model has it: on as far as its rim, rising so,
					// clears the curb. Not following its model (stalled, held down):
					// no nearer the face than FaceMargin, as on the ground.
					const FExecLeg& L = Measure.Legs[i];
					// Still rising (if slower than the lag model has it), or with the
					// model: its touch distance, predicted from where it is. Stalled
					// short of its command: its window, as on the ground.
					const bool bRising = W.MeasVz > StallSpeedCmS || W.CmdZ - L.XZ.Y <= TrackingErrorCm;
					const bool bStarting = W.State == ERammsCurbWheelState::Lifting && Elapsed - W.Since < LegStartSeconds();
					if (W.State == ERammsCurbWheelState::Lifting && W.Plane == 0 && W.BottomCm <= TouchCm && !IsLiftStalledOnGround(i, Measure))
					{
						// Lifting but still on the ground, unloading as it should: no
						// nearer the face than TouchMarginCm -- FaceMargin is the
						// unloading's room, as EdgeMargin is down a curb. (Its servos
						// still starting it reads off its lag model and not rising:
						// taken for stalled, its window braked the robot to rest at
						// every such lift.) Stalled there (IsLiftStalledOnGround): as
						// below -- its touch distance while its leg still follows its
						// model or rises, else its window.
						To = P.DUp + T.FaceMargin - TouchMarginCm;
						Distance = (To - W.PastEdgeCm) / Cos;
					}
					else if (FMath::Abs(L.XZ.Y - L.LagZ) <= TrackingErrorCm || bRising || bStarting)
					{
						// (Off the ground but its servos still starting -- off its lag
						// model and not rising yet, though nothing holds it: its rise
						// predicted, a follower's delay later, not its window -- which
						// braked the robot to rest on such a lift's second tick.)
						const double Touch = TouchDistance(i, Measure);
						if (Touch < TNumericLimits<double>::Max())
						{
							const double Late = bStarting ? FMath::Max(0.0, FollowDelaySeconds() - (Elapsed - W.Since)) : 0.0;
							Distance = Touch - TouchMarginCm - VHat * Late;
						}
					}
					else
					{
						Distance = (P.DUp - W.PastEdgeCm) / Cos - StopShortCm;
					}
				}
				else if (W.Plane == 0 && W.State != ERammsCurbWheelState::Clear)
				{
					// On the ground short of the face (or being set down there): no
					// nearer than FaceMargin.
					Distance = (P.DUp - W.PastEdgeCm) / Cos - StopShortCm;
				}
			}
			else if ((W.State == ERammsCurbWheelState::Planted || W.State == ERammsCurbWheelState::Loading) && W.Plane == 0)
			{
				// Loaded on the high side: it may not roll off the lip.
				Distance = (P.DUp - W.PastEdgeCm) / Cos - StopShortCm;
			}
			else if (W.State == ERammsCurbWheelState::Lifting && W.Plane == 0 && W.BottomCm <= TouchCm)
			{
				// Lifting, but still on the ground on the high side: loaded until it
				// is off. While its leg rises as the servo lag model has it
				// (unloading), no nearer the lip than the drop edge itself -- the
				// window's EdgeMargin is the unloading's room; stalled there, no
				// nearer than its window, as when planted.
				Distance = ((IsLiftStalledOnGround(i, Measure) ? P.DUp : -P.Lambda) - W.PastEdgeCm) / Cos;
			}
			if (Distance == TNumericLimits<double>::Max())
			{
				continue;
			}
			if (M->IsCentre(i) && Distance > 0.0
				&& (W.State == ERammsCurbWheelState::Planted || W.State == ERammsCurbWheelState::Loading || To < TNumericLimits<double>::Max()))
			{
				Distance = WalkedDistance(i, Measure, Distance, To);
			}
			const double V = BrakingSpeed(LagBrakingDistance(static_cast<float>(Distance), static_cast<float>(VHat), DriveLagSeconds),
				static_cast<float>(BrakingDecel(T)));
			if (V < Cap)
			{
				Cap = V;
				OutLeg = i;
			}
		}
		return Cap;
	}

	void FExecutor::Tick(const FExecMeasure& Measure, FLevelState& Level, FExecCommand& Out)
	{
		const int32 N = Wheels.Num();
		Out.LegZ.SetNum(N);
		Out.LegX.SetNum(N);
		// Last tick's load caps stay in force through any early return.
		HoldLoadCaps(Out);
		if (!bSeatCmd && bRunning && Measure.Legs.Num() == N && (Measure.Seat.bValid || !In.Model.Seat.bHas))
		{
			// The seat from where it stands, stepped toward the plan's from here
			// -- taken from the first measure of the run (a tick before the run
			// is on, or without the seat measured, would start it from the
			// zero pose and send the seat there).
			SeatCmdX = Measure.Seat.bValid ? Measure.Seat.Pivot.X : In.Model.Seat.ZeroPivot.X;
			bSeatCmd = true;
		}
		Out.SeatX = bSeatCmd ? SeatCmdX : (Measure.Seat.bValid ? Measure.Seat.Pivot.X : In.Model.Seat.ZeroPivot.X);
		if (!bRunning || Measure.Legs.Num() != N)
		{
			for (int32 i = 0; i < N; ++i)
			{
				Out.LegZ[i] = Wheels[i].CmdZ;
				Out.LegX[i] = Wheels[i].CmdX;
			}
			Out.DriveSpeed = 0.0;
			return;
		}
		const FRammsCurbTuning&	 T = In.Tuning;
		const FRammsCurbTerrain& Terrain = M->GetTerrain();
		const double			 Dt = FMath::Max(0.0, Measure.Dt);
		const double			 LegSpeed = FMath::Max(1.0, static_cast<double>(T.LegSpeed));
		const double			 LegAccel = FMath::Max(1.0, static_cast<double>(T.LegAcceleration));
		const double			 CSS = FMath::Max(0.1, static_cast<double>(T.CenterShiftSpeed));
		const double			 BH = FMath::Max(0.1, static_cast<double>(T.BaseHeightSpeed));
		const double			 Cos = FMath::Max(0.1, M->NormalShare());
		Elapsed += Dt;
		if (Dt > 1e-6)
		{
			// (A frame's hitch counted as no more than MaxInterpolationGapSeconds.)
			const double D = FMath::Min(Dt, RammsMotion::MaxInterpolationGapSeconds);
			TickDt = TickDt > 0.0 ? TickDt + (D - TickDt) * TickDtSmoothing : D;
			TickCadence.Add(Dt);
			TickCadence.Advance(Dt);
		}
		if (!bRampAttitude)
		{
			RampAttitudeDeg = Measure.AttitudeDeg;
			bRampAttitude = true;
		}
		else if (Dt > 1e-6)
		{
			RampAttitudeDeg += (Measure.AttitudeDeg - RampAttitudeDeg) * (1.0 - FMath::Exp(-Dt / RampAttitudeSeconds));
		}
		if (bHalted)
		{
			TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/false);
			return;
		}

		// Where the robot is along the plan, and how fast it goes.
		S = FVector2D::DotProduct(Measure.OriginXY - Plan.Origin, Plan.Heading);
		VHat = Measure.bSpeedValid ? FMath::Max(0.0, Measure.SpeedCmS) : VCmd;
		const double V = FMath::Max(VHat, VCmd);

		// What the traces make of the surfaces.
		// (A landing wheel's own probes are the landing check's: it is set
		// down where they look. The probes behind a wheel are swing
		// clearance's, over a lip it has left: the terrain behind the robot
		// -- a curb it has just climbed -- is none of the crossing's.)
		TArray<FTerrainProbe, TInlineAllocator<48>> Probes;
		for (const FTerrainProbe& Pr : Measure.Probes)
		{
			const ERammsCurbWheelState St = Wheels.IsValidIndex(Pr.Leg) ? Wheels[Pr.Leg].State : ERammsCurbWheelState::Planted;
			if (Pr.AheadCm >= 0.0 && St != ERammsCurbWheelState::Planting && St != ERammsCurbWheelState::Loading)
			{
				Probes.Add(Pr);
			}
		}
		const FTerrainCheck TC = CheckTerrain(Terrain, Probes, FVector2D::ZeroVector);

		// Each wheel against the edge and the surface it follows; the biases.
		// A surface's planted wheels' lowest bottom over its plane, whatever it
		// is (the bias takes those near it), says how far above it they all
		// stand.
		const FVector2D Bias = Level.GetBias();
		MeasureWheels(Measure, Bias, Dt);
		TArray<float, TInlineAllocator<8>> NearRes, FarRes;
		double							   LowestRaw[2] = { TNumericLimits<double>::Max(), TNumericLimits<double>::Max() };
		int32							   Standing[2] = { 0, 0 };
		bool							   bAllCarry[2] = { true, true };
		const double					   CarryN = static_cast<double>(CVarCurbLoadTouchN.GetValueOnAnyThread());
		for (int32 i = 0; i < N; ++i)
		{
			const FExecWheel& W = Wheels[i];
			if (W.State != ERammsCurbWheelState::Planted)
			{
				continue;
			}
			if (FMath::Abs(W.RawBottomCm) <= PlaneBiasSampleCm)
			{
				(W.Plane == 1 ? FarRes : NearRes).Add(static_cast<float>(W.RawBottomCm));
			}
			// (Not a wheel that stands on something: where the trace under it finds
			// it higher than the rest of its surface, that is not where the
			// surface is.)
			bAllCarry[W.Plane] = bAllCarry[W.Plane] && Measure.Legs[i].bLoad && CarryN > 0.0 && Measure.Legs[i].LoadN > CarryN && !IsOnBump(i, Probes, TC);
			LowestRaw[W.Plane] = FMath::Min(LowestRaw[W.Plane], W.RawBottomCm);
			++Standing[W.Plane];
		}
		// (How many wheels it takes to say it: fewer where they are known to stand on it, Ramms.Curb.BiasLoadedWheels.)
		const int32 LoadedEnough = CVarCurbBiasLoadedWheels.GetValueOnAnyThread();
		const auto	Enough = [&](int32 Plane) {
			 return LoadedEnough > 0 && bAllCarry[Plane] ? FMath::Min(LoadedEnough, MinWheelsForBias) : MinWheelsForBias;
		};
		Level.NearBias.Tick(NearRes, static_cast<float>(Dt), Enough(0));
		Level.FarBias.Tick(FarRes, static_cast<float>(Dt), Enough(1));

		// The terrain monitor: the probes ahead of and under each wheel against
		// the planes. Off by more than TerrainMismatchCm: the terrain is not as
		// detected. A surface they find off its plane, where too few wheels
		// stand on it to say, is taken up by its bias; before any wheel has begun
		// to cross, one off by more than ReplanTerrainCm is re-fitted and
		// re-planned.
		{
			// Once a wheel has begun to cross no re-plan is possible: a surface
			// further off than a plane's bias takes up cannot be crossed on this
			// plan either.
			const bool			bBegun = HasCrossingBegun();
			const double		Allowed = bBegun ? FMath::Min(static_cast<double>(T.TerrainMismatchCm), static_cast<double>(MaxPlaneBiasCm))
												 : static_cast<double>(T.TerrainMismatchCm);
			const double		Limit = Allowed + TerrainToleranceCm;
			if (TC.WorstLeg != INDEX_NONE && FMath::Abs(TC.WorstCm) > FMath::Abs(Counts.TerrainOffCm))
			{
				Counts.TerrainOffCm = TC.WorstCm;
				Counts.TerrainOffPlane = TC.WorstPlane;
				Counts.TerrainOffAheadCm = TC.WorstAheadCm;
			}
			if (TerrainOff.Tick(TC.WorstLeg != INDEX_NONE && FMath::Abs(TC.WorstCm) > Limit, Dt, TerrainMismatchSeconds))
			{
				const int32	  Leg = TC.WorstLeg;
				const bool	  bBias = Allowed < T.TerrainMismatchCm;
				const FString Beyond = bBias ? FString::Printf(TEXT("more than the %.1f cm a plane's bias takes up, with the crossing begun (too late to re-plan)"), Allowed)
											 : FString::Printf(TEXT("more than TerrainMismatchCm %.1f"), Allowed);
				Fault(FString::Printf(TEXT("terrain not as detected: the %s surface %.1f cm %s than detected %.0f cm %s '%s' (%s), %s"),
					TC.WorstPlane == 1 ? TEXT("far") : TEXT("near"), FMath::Abs(TC.WorstCm), TC.WorstCm > 0.0 ? TEXT("higher") : TEXT("lower"),
					FMath::Abs(TC.WorstAheadCm), TC.WorstAheadCm >= 0.0 ? TEXT("ahead of") : TEXT("behind"), *In.Legs[Leg].Name.ToString(),
					WheelStateName(Wheels[Leg].State), *Beyond));
				TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
				return;
			}
			FVector2D Refit = FVector2D::ZeroVector;
			for (int32 Plane = 0; Plane < 2; ++Plane)
			{
				const double Off = TC.MedianCm[Plane];
				if (TC.Probes[Plane] >= 2 && FMath::Abs(Off) >= TerrainSeenCm && Standing[Plane] < Enough(Plane))
				{
					(Plane == 1 ? Level.FarBias : Level.NearBias).Follow(static_cast<float>(Off), static_cast<float>(Dt));
				}
				if (TC.Probes[Plane] >= 3 && FMath::Abs(Off) > ReplanTerrainCm)
				{
					(Plane == 1 ? Refit.Y : Refit.X) = Off;
				}
				// Every wheel planted on it standing above it: it is higher than
				// detected.
				if (PlantedHigh[Plane].Tick(Standing[Plane] >= MinWheelsForBias && LowestRaw[Plane] > Limit, Dt, AttitudeFaultSeconds))
				{
					Fault(FString::Printf(TEXT("terrain not as detected: the %d wheels planted on the %s surface all stand at least %.1f cm above "
											   "it, more than TerrainMismatchCm %.1f"),
						Standing[Plane], Plane == 1 ? TEXT("far") : TEXT("near"), LowestRaw[Plane], T.TerrainMismatchCm));
					TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
					return;
				}
			}
			if (!Refit.IsZero() && !HasCrossingBegun())
			{
				AskReplan(FString::Printf(TEXT("the terrain traced ahead: the near surface %+.1f cm, the far %+.1f cm off its plane"), Refit.X,
							  Refit.Y),
					Refit);
			}
		}
		SwingRaise = SwingRaiseCm(Level);

		// The level-in begins where the plan has it (at once on a slope, or for a
		// stance that needs it) -- with the rider's stick held forward, and the
		// seat at the height the plan holds it at (FExecMeasure::bSeatToHeight:
		// until then the robot stands, or rolls on braked by the level-in's cap, in
		// its stance; no lift begins before the level-in is done).
		const bool bLevelInDue = !bLevelInBegun && !bOperatorPaused && (S >= Plan.LevelInFromS - 1e-6 || Plan.LevelInFromS <= 1e-6);
		if (bLevelInDue && Measure.bSeatToHeight != bSeatHeightWaitSaid)
		{
			bSeatHeightWaitSaid = Measure.bSeatToHeight;
			Log(Measure.bSeatToHeight ? FString(TEXT("the level-in waits for the seat to reach the height the plan holds it at"))
									  : FString(TEXT("the seat at the plan's height")));
		}
		if (bLevelInDue && !Measure.bSeatToHeight)
		{
			bLevelInBegun = true;
			LevelInFrom = Elapsed;
			BCmd = Measure.OriginZ;
			Phase = EExecPhase::Prepare;
			Log(FString::Printf(TEXT("levelling in from the drive stance (pitch %+.2f, roll %+.2f deg)%s"), Measure.AttitudeDeg.X,
				Measure.AttitudeDeg.Y, Plan.bLevelInAtRest ? TEXT(", standing still") : TEXT("")));
		}

		// The plan a servo lag ahead, and here. Finishing in place, both are the
		// pose the crossing ends in, where the robot stands (StepFinishPose): the
		// robot no longer travels along the plan.
		const double  AheadCm = VHat * T.ServoLagSeconds;
		FVector2D	  FinishEndAttitude = FVector2D::ZeroVector;
		const FPlanAt Ahead = bFinishInPlace ? StepFinishPose(Measure, Dt, FinishEndAttitude) : Between(S + AheadCm);
		const FPlanAt Here = bFinishInPlace ? Ahead : Between(S);
		PlannedAttitude = FVector2D(Here.Pitch, Here.Roll);
		// Short of where the plan's level-in is done, a plan whose centre paths are
		// the search's (Ramms.Curb.CentreSearchWalk): the centre wheels' fore/aft
		// there -- the search weighs none of their poses before it, and plans no
		// walk before the level-in begins: the level-in walks them to it.
		const bool	  bToLevelEnd = CentreSearchWalkOn() && Plan.bCentresSearched && LevelInWalkRampOn() && !bFinishInPlace && S + AheadCm < Plan.LevelFromS;
		const FPlanAt LevelEnd = bToLevelEnd ? Between(Plan.LevelFromS) : Ahead;

		// The base against its planned attitude, once it has been levelled in:
		// off by more than AttitudeFaultDeg for AttitudeFaultSeconds, a fault (a
		// slip, a wheel off an edge, a landing on something); off by half that,
		// filtered, for AttitudeSlowSeconds, half the plan's speed.
		if (Level.bLevelled)
		{
			const double Err = AttitudeErrorDeg(Measure.AttitudeDeg, PlannedAttitude);
			Counts.AttitudeOffDeg = FMath::Max(Counts.AttitudeOffDeg, Err);
			if (AttitudeOff.Tick(Err > T.AttitudeFaultDeg, Dt, AttitudeFaultSeconds))
			{
				Fault(FString::Printf(TEXT("the base %.1f deg off its planned attitude for %.2f s (pitch %+.1f, roll %+.1f deg; planned %+.1f / %+.1f), "
										   "more than AttitudeFaultDeg %.1f"),
						  Err, AttitudeOff.Seconds, Measure.AttitudeDeg.X, Measure.AttitudeDeg.Y, PlannedAttitude.X, PlannedAttitude.Y, T.AttitudeFaultDeg),
					/*bSafety=*/true);
				TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
				return;
			}
			const double Filtered = AttitudeErrorDeg(Level.FilteredAttitudeDeg, PlannedAttitude);
			const double Slow = 0.5 * T.AttitudeFaultDeg;
			if (!bAttitudeSlow && AttitudeSlow.Tick(Filtered > Slow, Dt, AttitudeSlowSeconds))
			{
				bAttitudeSlow = true;
				Log(FString::Printf(TEXT("the base %.1f deg off its planned attitude (half AttitudeFaultDeg): half the plan's speed"), Filtered));
			}
			else if (bAttitudeSlow && Filtered < Slow - 0.25)
			{
				bAttitudeSlow = false;
				AttitudeSlow.Reset();
				Log(FString::Printf(TEXT("the base back within %.1f deg of its planned attitude"), Slow - 0.25));
			}
		}

		// The measured margin, once levelled in: under MinLiveStabilityMarginCm the
		// robot holds (no wheel lifts, braked at half Deceleration) until it is
		// MarginReleaseCm back over it; under MarginFaultCm, a fault.
		LiveMarginCm = MarginWithout(Measure, 0);
		if (Level.bLevelled)
		{
			const bool bWasHolding = bMarginHold;
			if (MarginWatch.Tick(LiveMarginCm, T.MinLiveStabilityMarginCm, Dt) == EMarginWatch::Fault)
			{
				Fault(FString::Printf(TEXT("the robot measured %.2f cm inside its wheels for %.2f s, under %.1f: near tipping"), LiveMarginCm,
						  MarginWatch.Low.Seconds, MarginFaultCm),
					/*bSafety=*/true);
				TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
				return;
			}
			bMarginHold = MarginWatch.bHold;
			if (bMarginHold && !bWasHolding)
			{
				++Counts.MarginHolds;
				Log(FString::Printf(TEXT("the robot measured %.2f cm inside its wheels, under MinLiveStabilityMarginCm %.1f: no wheel lifts, braking"),
					LiveMarginCm, T.MinLiveStabilityMarginCm));
			}
			else if (!bMarginHold && bWasHolding)
			{
				Log(FString::Printf(TEXT("the robot measured %.2f cm inside its wheels again: going on"), LiveMarginCm));
			}
		}

		// Each leg against its servo lag model: off by LegErrorFaultCm for
		// LegErrorFaultSeconds, a fault naming it (a leg stalled, slipped, held).
		for (int32 i = 0; i < N; ++i)
		{
			const FExecLeg& L = Measure.Legs[i];
			const double	Err = L.bLagX ? FMath::Sqrt(FMath::Square(L.XZ.Y - L.LagZ) + FMath::Square(L.XZ.X - L.LagX)) : FMath::Abs(L.XZ.Y - L.LagZ);
			if (Wheels[i].LegError.Tick(L.bValid && Err > LegErrorFaultCm, Dt, LegErrorFaultSeconds))
			{
				Fault(FString::Printf(TEXT("'%s' (%s) %.1f cm off where its servo lag model has it for %.1f s, more than %.0f cm"),
					*In.Legs[i].Name.ToString(), WheelStateName(Wheels[i].State), Err, Wheels[i].LegError.Seconds, LegErrorFaultCm));
				TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
				return;
			}
		}

		// The level-in's watchdog: ActionTimeoutFactor times the time the plan
		// gives it, and the ramp's own once it is known, plus
		// ActionTimeoutExtraSeconds.
		if (bLevelInBegun && !Level.bLevelled && LevelInFrom >= 0.0)
		{
			const double Planned = FMath::Max(Plan.LevelInSeconds,
				LevelRampFrom >= 0.0 ? LevelRampFrom - LevelInFrom + RampSpan + T.ServoLagSeconds + LevelInSpareSeconds : 0.0);
			const double Took = Elapsed - LevelInFrom;
			if (Took > ActionTimeoutFactor * Planned + ActionTimeoutExtraSeconds)
			{
				Fault(FString::Printf(TEXT("the level-in took %.1f s, more than %.0f x its planned %.2f s + %.0f (pitch %+.2f, roll %+.2f deg%s)"), Took,
					ActionTimeoutFactor, Planned, ActionTimeoutExtraSeconds, Level.FilteredAttitudeDeg.X, Level.FilteredAttitudeDeg.Y,
					Level.bAttitudeActive ? TEXT(", the attitude loop running") : TEXT(", the legs not yet on the terrain")));
				TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
				return;
			}
		}

		// Re-plan triggers: the heading turned from the plan's, a wheel's window
		// moved from where the plan has it (both from where the plan was made,
		// as measured). Before any wheel has begun to cross, a re-plan; after,
		// none is possible -- the heading that far off faults, a window is
		// logged (every trigger works on measured distances).
		{
			const double Yaw = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(FVector2D::DotProduct(Measure.Forward, Plan.Heading), -1.0, 1.0)));
			if (Yaw > ReplanYawDeg)
			{
				if (!HasCrossingBegun())
				{
					AskReplan(FString::Printf(TEXT("the heading turned %.1f deg from the plan's"), Yaw), FVector2D::ZeroVector, /*bHeading=*/true);
				}
				else
				{
					Fault(FString::Printf(TEXT("the heading turned %.1f deg from the plan's after a wheel began to cross (more than %.0f): the plan "
											   "no longer fits"),
						Yaw, ReplanYawDeg));
					TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
					return;
				}
			}
			for (int32 i = 0; i < N; ++i)
			{
				const FWheelPlan& P = Plan.Wheels[i];
				FExecWheel&		  W = Wheels[i];
				if (W.State != ERammsCurbWheelState::Planted || W.Plane != 0 || P.bHeldFromStart || S >= P.SLiftStart)
				{
					continue;
				}
				const double Drift = (W.PastEdgeCm - M->DistancePast(i, S, Measure.Legs[i].XZ.X)) / Cos;
				if (FMath::Abs(Drift) <= ReplanWindowCm)
				{
					continue;
				}
				const FString Why = FString::Printf(TEXT("'%s' %.1f cm %s its window than the plan has it"), *In.Legs[i].Name.ToString(), FMath::Abs(Drift),
					Drift > 0.0 ? TEXT("nearer") : TEXT("further from"));
				if (!HasCrossingBegun())
				{
					AskReplan(Why, FVector2D::ZeroVector);
				}
				else if (!W.bDriftLogged)
				{
					W.bDriftLogged = true;
					Log(FString::Printf(TEXT("%s (no re-plan once a wheel has begun to cross: its lift goes on its measured distance)"), *Why));
				}
			}
		}

		// The chassis height: from where it stands to the plan's, then the plan's
		// a servo lag ahead; at a planned stop, to where it leaves from; finishing
		// in place, to the plan's end height where the robot stands. BaseTo: where
		// it is headed this tick.
		double BaseTo = BCmd;
		if (bLevelInBegun)
		{
			double To = bDwelling && Plan.Samples.IsValidIndex(NextStop + 1) ? Plan.Samples[NextStop + 1].B : Ahead.B;
			// A landing leg at its reach (set down a step, the chassis still a
			// little high) waits on the chassis, which the plan brings down with
			// travel. When the robot is held back meanwhile -- a lift that waits on
			// this landing has its deadline down at a standstill, a wait that would
			// never end -- the chassis comes down to the leg now instead, as far as
			// the plan's corridor here lets every other leg reach. Held down (the
			// most it has asked) while the wheel lands; then let go no faster than
			// the plan's own height comes down to it (or ReachReleaseCmS), never
			// back up in a step.
			bool bLanding = false;
			for (const FExecWheel& W : Wheels)
			{
				bLanding = bLanding || W.State == ERammsCurbWheelState::Planting || W.State == ERammsCurbWheelState::Loading;
			}
			const double Room = ReachRoom();
			const bool	 bHeldBack = VCmd <= HoldSpeedCmS + 1.0
				&& (bHolding || Diag.TargetBy == EExecTerm::Deadline || Diag.TargetBy == EExecTerm::Operator);
			if (!bLanding)
			{
				ReachLowerCm = FMath::Max(0.0, FMath::Min(ReachLowerCm - ReachReleaseCmS * Dt, Between(S).B - BCmd));
			}
			else if (ReachDrop() > 0.0 && bHeldBack && !bFinishInPlace)
			{
				ReachLowerCm = FMath::Max(ReachLowerCm, ReachDrop() + ReachDropExtraCm);
			}
			// Finishing in place, none: the chassis comes down to the plan's end
			// height, where every leg reaches its ground (the plan's corridor
			// there), and a landing leg at its reach waits on that as it would on
			// the plan's own travel.
			const double Drop = bFinishInPlace ? 0.0 : FMath::Min(ReachLowerCm, Room);
			if (Drop > 0.0)
			{
				To = FMath::Min(To, Between(S).B - Drop);
				if (!bReachLowering)
				{
					bReachLowering = true;
					Log(FString::Printf(TEXT("a landing leg at its reach: the chassis comes down %.2f cm below the plan to it"), Drop));
				}
			}
			else
			{
				bReachLowering = false;
			}
			// A wheel the plan has off the ground here that still carries (its lift
			// late, or waiting on another wheel's landing): the plan's height is
			// for that wheel up, and may be more than its leg reaches on the
			// ground -- the leg would bottom out, and the base tip over that
			// corner. The chassis no higher than it reaches, until it lifts.
			if (const FScheduleSample* Sm = Plan.SampleAt(S))
			{
				double Ceiling = TNumericLimits<double>::Max();
				int32  By = INDEX_NONE;
				for (int32 i = 0; i < N; ++i)
				{
					if (((Sm->AirborneMask >> i) & 1u) && IsSupport(i))
					{
						const double C = SupportCeiling(i, Measure, Ahead, AheadCm, Bias);
						if (C < Ceiling)
						{
							Ceiling = C;
							By = i;
						}
					}
				}
				// (Logged once it holds the chassis a little: 0.25 cm.)
				if (Ceiling < To)
				{
					if (!bSupportCeiling && To - Ceiling > 0.25)
					{
						bSupportCeiling = true;
						Log(FString::Printf(TEXT("the chassis held %.2f cm under the plan's height: '%s' still carries, at its reach"), Between(S).B - Ceiling,
							*In.Legs[By].Name.ToString()));
					}
					To = Ceiling;
				}
				else if (bSupportCeiling)
				{
					bSupportCeiling = false;
					Log(TEXT("the chassis follows the plan's height again"));
				}
			}
			// (Following the plan, with room to catch up with it; at rest -- a planned
			// stop, finishing in place -- at BaseHeightSpeed itself.)
			BCmd = StepTowards(BCmd, To, BH * Dt * (bDwelling || bFinishInPlace ? 1.0 : 1.5));
			BaseTo = To;
			if (!bLoweredDown)
			{
				// The level-in's first stage: the corners the stance holds up are
				// set down while every other leg holds the stance, so the chassis
				// is where it stands, not where the plan will have it -- a corner
				// set down to reach the plan's chassis height (above the stance's)
				// would jack its side up and could lift the main wheels off the
				// ground, and on a slope the robot would slide on its free-rolling
				// wheels.
				BCmd = Measure.OriginZ;
			}
		}
		else
		{
			BCmd = Measure.OriginZ;
		}
		BCmdLag = bLevelInBegun ? LagStep(static_cast<float>(BCmdLag), static_cast<float>(BCmd), static_cast<float>(Dt), T.ServoLagSeconds) : BCmd;

		// The attitude loop (once the level-in has the legs on the terrain), its
		// integral held with fewer than three wheels carrying or one loading.
		// (Held too while a carrying wheel stands off its surface,
		// Ramms.Curb.AttitudeIntegralGapCm: a rocking stance is not one to trim.)
		int32		 NumPlanted = 0;
		bool		 bAnyLoading = false;
		bool		 bCarrierOff = false;
		const double IntegralGap = static_cast<double>(CVarCurbAttitudeIntegralGapCm.GetValueOnAnyThread());
		// (And while a carrying leg sits at its load cap, Ramms.Curb.LoadCapHoldIntegral:
		// it cannot press further, and the integral would wind up against it.)
		bool	   bCapBound = false;
		const bool bHoldOnCap = bLoadCaps && CVarCurbLoadCapHoldIntegral.GetValueOnAnyThread() != 0;
		for (int32 i = 0; i < N; ++i)
		{
			NumPlanted += Wheels[i].State == ERammsCurbWheelState::Planted ? 1 : 0;
			bAnyLoading = bAnyLoading || Wheels[i].State == ERammsCurbWheelState::Loading;
			bCarrierOff = bCarrierOff || (IntegralGap > 0.0 && IsSupport(i) && Wheels[i].BottomCm > IntegralGap);
			bCapBound = bCapBound || (bHoldOnCap && IsSupport(i) && Wheels[i].LoadCapN > 0.0 && Measure.Legs[i].CapBoundShare >= LoadCapBoundShare);
		}
		const FVector2D Correction = Level.TickAttitude(Measure.AttitudeDeg, PlannedAttitude, static_cast<float>(Dt),
			NumPlanted >= MinPlantedForIntegral && !bAnyLoading && !bCarrierOff && !bCapBound, T);
		{
			TArray<FVector2D, TInlineAllocator<8>> XY;
			TArray<bool, TInlineAllocator<8>>	   Support;
			TArray<float, TInlineAllocator<8>>	   Dz;
			for (int32 i = 0; i < N; ++i)
			{
				XY.Add(FVector2D(Measure.Legs[i].XZ.X, M->LegY(i)));
				Support.Add(IsSupport(i));
			}
			Dz.Init(0.0f, N);
			AttitudeOffsets(XY, Support, Correction, Dz);
			for (int32 i = 0; i < N; ++i)
			{
				Wheels[i].AttitudeDz = Dz[i];
			}
			// The support legs are pressed into their surfaces by different amounts
			// (MainWheelPreload on the main wheels): standing on them, the base would
			// tilt by the plane that best fits those presses -- afresh whenever the
			// set on the ground changes unevenly. That plane's tilt is taken out of
			// their targets (its mean stays: every leg pressed by it), so the presses
			// share the load out among the legs without tilting the base, and the
			// attitude loop has only the rest to trim.
			double Sx = 0, Sy = 0, Sxx = 0, Syy = 0, Sxy = 0, Sp = 0, Sxp = 0, Syp = 0;
			int32  n = 0;
			for (int32 i = 0; i < N; ++i)
			{
				Wheels[i].PreloadTiltDz = 0.0;
				if (!Support[i])
				{
					continue;
				}
				const double X = XY[i].X, Y = XY[i].Y, P = M->Preload(i);
				Sx += X;
				Sy += Y;
				Sxx += X * X;
				Syy += Y * Y;
				Sxy += X * Y;
				Sp += P;
				Sxp += X * P;
				Syp += Y * P;
				++n;
			}
			if (n >= 3)
			{
				const double A11 = n, A12 = Sx, A13 = Sy, A22 = Sxx, A23 = Sxy, A33 = Syy;
				const double Det = A11 * (A22 * A33 - A23 * A23) - A12 * (A12 * A33 - A23 * A13) + A13 * (A12 * A23 - A22 * A13);
				if (FMath::Abs(Det) > 1e-6)
				{
					const double Bx = (A11 * (Sxp * A33 - A23 * Syp) - Sp * (A12 * A33 - A23 * A13) + A13 * (A12 * Syp - Sxp * A13)) / Det;
					const double Cy = (A11 * (A22 * Syp - Sxp * A23) - A12 * (A12 * Syp - Sxp * A13) + Sp * (A12 * A23 - A22 * A13)) / Det;
					const double Mean = (Bx * Sx + Cy * Sy) / n;
					for (int32 i = 0; i < N; ++i)
					{
						if (Support[i])
						{
							Wheels[i].PreloadTiltDz = Bx * XY[i].X + Cy * XY[i].Y - Mean;
						}
					}
				}
			}
		}

		// The wheels' states.
		for (int32 i = 0; i < N; ++i)
		{
			const FWheelPlan& P = Plan.Wheels[i];
			FExecWheel&		  W = Wheels[i];
			const FExecLeg&	  L = Measure.Legs[i];
			switch (W.State)
			{
				case ERammsCurbWheelState::Held:
					if (W.bStanceUp)
					{
						// Up in the stance the crossing finishes in: it stays there.
						break;
					}
					if (W.bLower)
					{
						if (bLevelInBegun)
						{
							W.Plane = 0;
							SetState(i, ERammsCurbWheelState::Planting, TEXT("set down for the level-in"));
						}
					}
					else if (bLevelInBegun && L.WheelWorld.Z >= W.ZTop + SwingRaise - ClearToleranceCm)
					{
						SetState(i, ERammsCurbWheelState::Clear, TEXT("carried up from the drive stance"));
					}
					break;
				case ERammsCurbWheelState::Planted:
				{
					if (W.Plane != 0 || P.bHeldFromStart)
					{
						break;
					}
					// On the plan's position; or sooner when the robot runs ahead of the
					// plan, by the time left to its window at the speeds it will run.
					// (A centre wheel after the walk the plan has it make first, as far
					// as it can make it, as the deadline takes it.)
					double ToWindow = (P.DUp - W.PastEdgeCm) / Cos;
					ToWindow += WalkCredit(i, Measure, ToWindow);
					const bool bOnPosition = S >= P.SLiftStart - 1e-6;
					// Or on the last tick short of it: begun on the first tick past it, a
					// lift ran up to a tick late against a plan that has no tick in it,
					// and its deadline and braking cap took that back from the speed
					// (to rest, where it came on top of a lift's start). A lift begun so
					// that its permit refuses waits, unblocked, as one on time does.
					const bool bOnTick = !bOnPosition && S + TickLeadCm() >= P.SLiftStart;
					const bool bOnTime = Level.bLevelled && VHat > 1.0 && SecondsTo(S + ToWindow) <= P.TLift;
					// Or the robot stands, braked to wait for this very lift, a little
					// short of the plan's position (HeldShortCm): it comes no nearer
					// with the wheel down, so the lift would wait on the travel and the
					// travel on the lift.
					const bool bHeldShort = !bOnPosition && bHolding && Diag.BrakingLeg == i && Diag.Braking < HoldSpeedCmS && S + HeldShortCm >= P.SLiftStart;
					if (!bOnPosition && !bOnTick && !bOnTime && !bHeldShort)
					{
						break;
					}
					FString Why;
					uint32	MarginSet = 0;
					if (LiftPermit(i, Measure, Level, Why, &MarginSet))
					{
						if (W.bBlocked)
						{
							++Counts.LiftsBlocked;
						}
						W.bBlocked = false;
						W.BlockedWhy.Reset();
						W.BlockedMarginSet = 0;
						++(bOnPosition || bOnTick || bHeldShort ? Counts.LiftsOnPosition : Counts.LiftsOnTime);
						SetState(i, ERammsCurbWheelState::Lifting,
							bOnPosition		 ? FString::Printf(TEXT("on the plan's position (%.1f)"), P.SLiftStart)
								: bOnTick	 ? FString::Printf(TEXT("on the plan's position (%.1f), the tick short of it"), P.SLiftStart)
								: bHeldShort ? FString::Printf(TEXT("the robot standing for it, short of the plan's position (%.1f)"), P.SLiftStart)
										  : FString::Printf(TEXT("ahead of the plan's position (%.1f): %.2f s to its window"), P.SLiftStart,
												SecondsTo(S + ToWindow)));
					}
					else if (!bOnPosition && EarlyLiftWaitsOn())
					{
						// Due only by the time left (short of the plan's position): its
						// lift may begin sooner where its permit holds, but where it does
						// not the wheel is not blocked yet -- the plan's own position is
						// still ahead, where the plan has the set it leaves off the ground
						// stand. Blocked there, its deadline would slow the robot for a
						// lift the plan has a little further on (to a crawl, at a set
						// whose predicted margin falls away just short of where the plan
						// lifts it).
						W.bBlocked = false;
						W.BlockedWhy.Reset();
						W.BlockedMarginSet = 0;
					}
					else
					{
						if (!W.bBlocked || W.BlockedWhy != Why)
						{
							Log(FString::Printf(TEXT("%-12s lift blocked: %s"), *In.Legs[i].Name.ToString(), *Why));
						}
						W.bBlocked = true;
						W.BlockedWhy = Why;
						// (Kept while it stays blocked: refused next for another reason
						// -- the stick let go, a centre wheel off its plan with the
						// margin over the live floor -- the seat does not go back for it.)
						if (MarginSet != 0)
						{
							W.BlockedMarginSet = MarginSet;
						}
					}
					break;
				}
				case ERammsCurbWheelState::Lifting:
					// Up at the height it is aimed at (aimed over the rise to come,
					// waiting on the chassis to rise to its window): lifted, as far as
					// the lift watchdog is concerned, which times it from the last
					// tick it stood there.
					if (L.WheelWorld.Z >= W.ZTop + SwingRaise - W.TargetRiseCm - ClearToleranceCm)
					{
						W.AtAimAt = Elapsed;
					}
					if (L.WheelWorld.Z >= W.ZTop + SwingRaise - ClearToleranceCm)
					{
						// Up and clear: a climb's lift that took LateActionSeconds longer
						// than planned is logged late.
						const double Took = Elapsed - W.Since;
						const bool	 bLate = M->IsClimb() && Took > P.TLift + LateActionSeconds;
						Counts.LateActions += bLate ? 1 : 0;
						SetState(i, ERammsCurbWheelState::Clear, bLate ? FString::Printf(TEXT("late: %.2f s against the %.2f s planned"), Took, P.TLift) : FString());
					}
					else if (W.PastEdgeCm >= P.DDown)
					{
						W.Plane = 1;
						SetState(i, ERammsCurbWheelState::Planting, TEXT("past its window before it was clear"));
					}
					else if (bFinishInPlace && W.LandedPastCm >= P.DDown)
					{
						// Finishing in place, past its window where it would land
						// (CanFinishInPlace took it for one that may be set down where
						// it is) though its centre is not yet: set down here. The robot
						// is braked to rest, so its centre gets no further, and past its
						// drop the wheel is no longer aimed at the height that would
						// make it Clear -- left Lifting it never landed, and the
						// crossing ended in a fault instead of finishing. Before the
						// abort below, which would plant it on the near plane.
						++Counts.InPlaceLandings;
						W.Plane = 1;
						SetState(i, ERammsCurbWheelState::Planting, TEXT("finishing in place: set down where it is, before it was clear"));
					}
					else if (W.BottomCm <= AbortWithinCm)
					{
						// Still near the ground: the robot measured with it (and every
						// other wheel off the ground) up must still stand; if not -- or
						// holding on the measured margin -- it goes back down, and its
						// lift waits for its permit again.
						const double Margin = MarginWithout(Measure, 0);
						if (Margin < T.MinLiveStabilityMarginCm - AbortHysteresisCm || bMarginHold)
						{
							++Counts.LiftsAborted;
							W.bBlocked = true;
							W.BlockedWhy = FString::Printf(TEXT("with it up the robot stood %.2f cm inside its wheels (MinLiveStabilityMarginCm %.1f)"),
								Margin, T.MinLiveStabilityMarginCm);
							SetState(i, ERammsCurbWheelState::Planted, FString::Printf(TEXT("lift aborted %.2f cm off the ground: %s"), W.BottomCm, *W.BlockedWhy));
						}
					}
					else if (M->IsClimb()
						// (From the lift's start, or the last tick it stood at its aim:
						// aimed higher at once, it has its time to get up there.)
						&& Elapsed - FMath::Max(W.Since, W.AtAimAt) > ActionTimeoutFactor * (P.TLiftMin > 0.0 ? P.TLiftMin : P.TLift) + P.TEase + ActionTimeoutExtraSeconds)
					{
						// A climb's lift is the leg's rise to clear the curb top: it
						// never got there.
						Fault(FString::Printf(TEXT("'%s' (lifting) took %.1f s and did not lift clear, more than %.0f x its planned %.2f s + %.2f eased + %.0f (%.1f cm "
												   "under the height that clears its window)"),
							*In.Legs[i].Name.ToString(), Elapsed - W.Since, ActionTimeoutFactor, P.TLiftMin > 0.0 ? P.TLiftMin : P.TLift, P.TEase, ActionTimeoutExtraSeconds,
							W.ZTop + SwingRaise - L.WheelWorld.Z));
						TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
						return;
					}
					break;
				case ERammsCurbWheelState::Clear:
				{
					// Past its window where it will be set down (the plan's landing) --
					// finishing in place, where it is: the robot no longer travels on
					// to the plan's position for it.
					// (On the tick nearest the plan's landing: half a tick ahead of it at
					// most.)
					const bool bOnLanding = S + 0.5 * TickLeadCm() >= P.SLand - 1.0;
					if (W.LandedPastCm >= P.DDown && (bOnLanding || bFinishInPlace))
					{
						// (Set down short of the plan's landing: one only finishing in
						// place lands.)
						const bool bShort = !bOnLanding;
						Counts.InPlaceLandings += bShort ? 1 : 0;
						W.Plane = 1;
						SetState(i, ERammsCurbWheelState::Planting,
							bShort ? FString::Printf(TEXT("finishing in place: set down where it is, %.1f cm short of the plan's landing"), P.SLand - S) : FString());
					}
					break;
				}
				case ERammsCurbWheelState::Planting:
				{
					// The trace under it: the ground there against where it is set
					// down to (Lower, cm: positive lower, negative higher).
					double Lower = 0.0;
					bool   bNone = false;
					bool   bSeen = false;
					for (const FTerrainProbe& Pr : Measure.Probes)
					{
						if (Pr.Leg != i || FMath::Abs(Pr.AheadCm) > 1e-3)
						{
							continue;
						}
						const double Expect = (W.Plane == 1 ? Terrain.Far : Terrain.Near).HeightAt(Pr.XY) + (W.Plane == 1 ? Bias.Y : Bias.X);
						if (Pr.bHit || (Expect <= Pr.AboveZ && Expect >= Pr.BelowZ))
						{
							bSeen = true;
							bNone = !Pr.bHit;
							Lower = Expect - (Pr.bHit ? Pr.Z : Pr.BelowZ);
						}
					}
					// Touchdown: its bottom on the surface -- as planned, or as the
					// trace under it finds it, within LandingToleranceCm above the
					// plan (a surface its bias has not taken up yet) -- or its leg
					// stopped above where the servo lag model has it, or stopped with
					// the model there. A leg still going down, if slower than the
					// model, is not down. Stopped (or pressing) within
					// LandingToleranceCm of its surface it is down; further above, the
					// landing check below faults: the two bands meet, so no landing
					// stopped short is left pressing on until its timeout.
					const bool bNear = W.BottomCm <= T.LandingToleranceCm + TerrainToleranceCm;
					const bool bOnTraced = bSeen && !bNone && Lower >= -(T.LandingToleranceCm + TerrainToleranceCm) && W.BottomCm + Lower <= TouchCm;
					const bool bTouch = W.BottomCm <= TouchCm || (bNear && bOnTraced);
					const bool bLegStopped = W.MeasVz > -StallSpeedCmS;
					// Its set-down begun: the leg come down PlantBegunCm from the highest
					// it was since the set-down was sent, or the servos given their start
					// (LegStartSeconds). Before that a leg not yet going down -- its
					// motors' profiles still a command interval behind and accelerating;
					// a 5-bar's two hips starting equal and opposite, which walks it
					// fore/aft before it comes down; a crank still turning up off its
					// swing -- has met nothing: read as stopped, it faulted as held up
					// over its landing on the second tick of a sound set-down.
					const bool bBegun = W.PlantTopZ - L.XZ.Y >= PlantBegunCm || Elapsed - W.Since >= LegStartSeconds();
					// A leg stopped at its reach has not touched down: it waits on the
					// chassis.
					const bool bStall = bBegun && bNear && bLegStopped && L.XZ.Y - L.LagZ >= StallCm && W.CmdZ < L.XZ.Y;
					const bool bModel = bNear && bLegStopped && !W.bReachClamped && L.LagZ <= W.TargetZ + 0.05 && W.Since + 0.5 < Elapsed;
					// Or pressing on the ground: its leg still going down, the wheel
					// not -- the leg lifting the robot instead (FPressWatch).
					const bool bPressing = W.Press.Tick(L.WheelWorld.Z, L.XZ.Y, Dt);
					const bool bPress = bNear && bPressing;
					// Or its leg carrying the robot (Ramms.Curb.LoadTouchN, its motors'
					// efforts), for longer than a jolt of it lasts (LoadTouchSeconds).
					const double LoadTouchN = static_cast<double>(CVarCurbLoadTouchN.GetValueOnAnyThread());
					const bool	 bLoadTouch = W.LoadTouch.Tick(LoadTouchN > 0.0 && bBegun && bNear && L.bLoad && L.LoadN > LoadTouchN, Dt, LoadTouchSeconds);
					// The landing check. Stopped by something above where it is to
					// land by more than LandingToleranceCm -- the lip, a thing lying
					// there -- (for TouchdownFaultSeconds), or pressing on it there:
					// a fault, naming it.
					const bool bAbove = W.BottomCm > T.LandingToleranceCm + TerrainToleranceCm;
					// (Not a 5-bar trailing its fore/aft as well: its motors are behind
					// both -- set down while walked aft, held still over the ground --
					// not its wheel stopped by something under it, which leaves its
					// fore/aft free.)
					const bool bXBehind = L.bLagX && FMath::Abs(L.XZ.X - L.LagX) >= XBehindCm;
					const bool bHeldUp = bBegun && bLegStopped && L.XZ.Y - L.LagZ >= StallCm && W.CmdZ < L.XZ.Y && bAbove && !bXBehind;
					if (W.LandHigh.Tick(bHeldUp, Dt, TouchdownFaultSeconds) || (bPressing && bAbove))
					{
						W.bLandFault = true;
						Fault(FString::Printf(TEXT("'%s' (planting) set down %.1f cm above where it was to land %.1f cm past the edge (on the lip, or "
												   "something on its surface), more than LandingToleranceCm %.1f"),
							*In.Legs[i].Name.ToString(), W.BottomCm, W.PastEdgeCm, T.LandingToleranceCm));
						TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
						return;
					}
					// Planting too long (its time at its reach, waiting on the chassis,
					// left out): ActionTimeoutFactor times its planned plant plus
					// ActionTimeoutExtraSeconds.
					W.PlantingFor += W.bReachClamped ? 0.0 : Dt;
					if (W.PlantingFor > ActionTimeoutFactor * P.TPlant + ActionTimeoutExtraSeconds)
					{
						W.bLandFault = true;
						Fault(FString::Printf(TEXT("'%s' (planting) took %.1f s and did not touch down, more than %.0f x its planned %.2f s + %.0f (its "
												   "bottom %+.1f cm over where it was to land)"),
							*In.Legs[i].Name.ToString(), W.PlantingFor, ActionTimeoutFactor, P.TPlant, ActionTimeoutExtraSeconds, W.BottomCm));
						TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
						return;
					}
					// No ground where it is to land: the trace under it finds the
					// surface more than LandingToleranceCm lower than it is set down
					// to (or nothing at all) -- before it touches, for
					// TouchdownFaultSeconds. Lifted clear again, and a fault.
					{
						if (W.NoGround.Tick(bSeen && Lower > T.LandingToleranceCm + TerrainToleranceCm, Dt, TouchdownFaultSeconds))
						{
							W.bRelift = true;
							Fault(FString::Printf(TEXT("'%s' (planting) found no ground where it was to land %.1f cm past the edge: the surface under it "
													   "%s%.1f cm lower than planned, more than LandingToleranceCm %.1f; lifted clear again"),
								*In.Legs[i].Name.ToString(), W.PastEdgeCm, bNone ? TEXT("at least ") : TEXT(""), Lower, T.LandingToleranceCm));
							TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
							return;
						}
					}
					if (bTouch || bStall || bModel || bPress || bLoadTouch)
					{
						// Down late by more than LateActionSeconds: logged.
						const double Took = Elapsed - W.Since;
						const bool	 bLate = W.Plane == 1 && Took > P.TPlant + LateActionSeconds;
						Counts.LateActions += bLate ? 1 : 0;
						// Down: its command back to where the leg stopped (it can go no
						// further), and from there to its load -- moved on as the legs
						// carrying the robot are: each runs its command ahead of where it
						// is by the servo lag of the chassis' motion (the chassis coming
						// down after a descent's landing, rising on a climb), and a leg
						// that joined them with no such lead would trail them by it, then
						// catch up only after its command had: the base would tip over its
						// corner.
						double Lead = 0.0, Rate = 0.0;
						int32  Carrying = 0;
						for (int32 j = 0; j < N; ++j)
						{
							if (j != i && Wheels[j].State == ERammsCurbWheelState::Planted)
							{
								Lead += Wheels[j].CmdZ - Measure.Legs[j].LagZ;
								Rate += Wheels[j].CmdVz;
								++Carrying;
							}
						}
						Lead = Carrying > 0 ? FMath::Clamp(Lead / Carrying, -TouchdownLeadMaxCm, TouchdownLeadMaxCm) : 0.0;
						W.CmdZ = FMath::Max(W.CmdZ, L.XZ.Y - FMath::Min(M->Preload(i), PlantProbeCm)) + Lead;
						W.CmdVz = Carrying > 0 ? Rate / Carrying : 0.0;
						W.TouchZ = W.CmdZ;
						SetState(i, ERammsCurbWheelState::Loading,
							FString::Printf(TEXT("touched down (%s), its bottom %+.2f cm%s"),
								bTouch			 ? (W.BottomCm <= TouchCm ? TEXT("on the surface") : TEXT("on the surface traced under it"))
									: bStall	 ? TEXT("its leg stopped")
									: bPress	 ? TEXT("pressing on the ground")
									: bLoadTouch ? *FString::Printf(TEXT("its leg carrying %.0f N"), L.LoadN)
												 : TEXT("the lag model there"),
								W.BottomCm,
								bLate ? *FString::Printf(TEXT("; late: %.2f s against the %.2f s planned"), Took, P.TPlant) : TEXT("")));
					}
					break;
				}
				case ERammsCurbWheelState::Loading:
					// Loaded once it has pressed down for LoadSeconds: not while its leg
					// is at its reach, unable to.
					W.Loading += W.bReachClamped || Overloaded(i, Measure, /*bCountCap=*/false) ? 0.0 : Dt;
					if (W.Loading >= LoadSeconds)
					{
						const FString Check = FMath::Abs(W.BottomCm) > T.SwingClearance * 0.6
							? FString::Printf(TEXT("landed %+.2f cm off the plane"), W.BottomCm)
							: FString();
						SetState(i, ERammsCurbWheelState::Planted, Check);
					}
					break;
				default:
					break;
			}
		}

		// The level-in's first stage: the corners the drive stance holds up and the
		// plan has down set down first, before any other leg moves.
		if (bLevelInBegun && !bLoweredDown)
		{
			bLoweredDown = true;
			for (int32 i = 0; i < N; ++i)
			{
				bLoweredDown = bLoweredDown && !(Wheels[i].bLower && Wheels[i].State != ERammsCurbWheelState::Planted);
			}
		}
		if (bLoweredDown && LevelRampFrom < 0.0)
		{
			// The level-in's second stage: every support leg from where the stance
			// has it to its level target, together, along one S-curve in time --
			// its rate and the rate's change bounded so that no leg moves faster
			// than LegSpeed / LegAcceleration and the base turns from the
			// stance's attitude to the plan's (pitch and roll together, along
			// the straight way between them) no faster than TiltRateDegPerSec /
			// TiltAccelDegPerSec2.
			LevelRampFrom = Elapsed;
			BCmdRamp = BCmd;
			double Move = 0.0;
			for (int32 i = 0; i < N; ++i)
			{
				FExecWheel& W = Wheels[i];
				W.StanceZ = W.CmdZ;
				if (IsSupport(i))
				{
					const double X = M->IsCentre(i) ? W.CmdX : Measure.Legs[i].XZ.X;
					const double To = ClampToReach(i, X, SupportTarget(i, Measure, Ahead, AheadCm, M->Preload(i), Bias) + W.PreloadTiltDz);
					Move = FMath::Max(Move, FMath::Abs(To - W.CmdZ));
				}
			}
			// (The attitude the base holds, over RampAttitudeSeconds: braking into
			// the crossing pitched it for a moment, and an S-curve sized for that
			// turn held the whole level-in -- and the chassis' rise with it --
			// back.)
			const FVector2D Off = (bRampAttitude ? RampAttitudeDeg : Measure.AttitudeDeg) - PlannedAttitude;
			const double	Turn = Off.Size();
			RampRate = FMath::Min(T.TiltRateDegPerSec / FMath::Max(Turn, 1e-3), LegSpeed / FMath::Max(Move, 1e-3));
			RampAccel = FMath::Min(T.TiltAccelDegPerSec2 / FMath::Max(Turn, 1e-3), LegAccel / FMath::Max(Move, 1e-3));
			// (The centre wheels carrying the robot walk to the plan's fore/aft
			// along the same ramp, Ramms.Curb.LevelInWalkRamp: no quicker than
			// CenterShiftSpeed walks the longest walk, and that walk sped up and
			// slowed no harder than the drive's Acceleration / Deceleration -- a
			// wheel carrying the robot, walked, pushes the chassis on and then
			// brakes it.)
			double Walk = 0.0;
			if (LevelInWalkRampOn())
			{
				for (int32 Side = 0; Side < 2; ++Side)
				{
					const int32 C = Centre[Side];
					if (C != INDEX_NONE)
					{
						Wheels[C].StanceX = Wheels[C].CmdX;
						Walk = IsSupport(C) ? FMath::Max(Walk, FMath::Abs(LevelEnd.X[Side] - Wheels[C].CmdX)) : Walk;
					}
				}
				if (Walk > 0.05)
				{
					RampRate = FMath::Min(RampRate, FMath::Max(0.1, static_cast<double>(T.CenterShiftSpeed)) / Walk);
					RampAccel = FMath::Min(RampAccel, FMath::Max(1.0, static_cast<double>(FMath::Min(T.Acceleration, T.Deceleration))) / Walk);
				}
			}
			RampRate = FMath::Max(RampRate, 1e-3);
			RampAccel = FMath::Max(RampAccel, 1e-3);
			RampSpan = SCurveSeconds(1.0, RampRate, RampAccel);
			Log(FString::Printf(TEXT("levelling in: the legs to the terrain over %.2f s (the base %.2f deg off the plan's attitude, the legs "
									 "%.2f cm at most off their targets, the centre wheels %.1f cm from their fore/aft)"),
				RampSpan, Turn, Move, Walk));
		}
		// The level-in's ramp: the share of the move done (0 to 1); done once
		// the ramp is complete and the base is level.
		double Ramp = 1.0, RampLeft = 0.0;
		bool   bRampDone = false;
		if (LevelRampFrom >= 0.0)
		{
			const double Into = Elapsed - LevelRampFrom;
			bRampDone = Into >= RampSpan;
			if (!Level.bLevelled)
			{
				Ramp = bRampDone ? 1.0 : SCurveShare(Into, 1.0, RampRate, RampAccel);
				RampLeft = FMath::Max(0.0, RampSpan - Into);
			}
		}
		else if (bLevelInBegun)
		{
			RampLeft = FMath::Max(0.05, Plan.LevelInSeconds - static_cast<double>(T.ServoLagSeconds) - 0.3);
		}

		// A wheel the plan has down by now still off the ground (landing late):
		// the centre wheels hold their fore/aft until it is down -- the walk the
		// plan makes from there on is for the robot standing on it. They then lag
		// the plan, which slows the robot and holds the lifts that need them.
		// Finishing in place, the plan's end has every wheel down, so the walk
		// home waits for each wheel still up to be set down.
		int32 LateLeg = INDEX_NONE;
		for (int32 j = 0; j < N && LateLeg == INDEX_NONE; ++j)
		{
			LateLeg = IsAirborne(Wheels[j].State) && !Wheels[j].bStanceUp && (S > Plan.Wheels[j].SLoaded || bFinishInPlace) ? j : INDEX_NONE;
		}
		if ((LateLeg != INDEX_NONE) != bCentresHeld)
		{
			bCentresHeld = LateLeg != INDEX_NONE;
			Log(bCentresHeld ? (bFinishInPlace ? FString::Printf(TEXT("the centre wheels hold their fore/aft: finishing in place, '%s' is still to be set down"),
													 *In.Legs[LateLeg].Name.ToString())
											   : FString::Printf(TEXT("the centre wheels hold their fore/aft: '%s' is not down where the plan has it (%.1f)"),
													 *In.Legs[LateLeg].Name.ToString(), Plan.Wheels[LateLeg].SLoaded))
							 : FString(TEXT("the centre wheels walk on")));
		}

		// The legs' targets and commands.
		bool bCaughtUp = true;
		for (int32 i = 0; i < N; ++i)
		{
			FExecWheel&		W = Wheels[i];
			const FExecLeg& L = Measure.Legs[i];
			const bool		bCentre = M->IsCentre(i);
			// (Not walked this tick, its target is where it is sent.)
			W.WalkTo = W.CmdX;
			bool bWalked = false;
			if (bCentre && bLevelInBegun && bLoweredDown)
			{
				// A 5-bar walks to the plan's fore/aft a servo lag ahead; at a planned
				// stop, to where the robot leaves from; finishing in place, home, at
				// CenterShiftSpeed itself (nothing to catch up with).
				const int32 Side = M->Side(i);
				// Every wheel across, into the stance the crossing finishes in: the
				// stance's fore/aft (EndCentreX).
				// (Short of where the level-in is done, where the plan has it there.)
				double To = bDwelling && Plan.Samples.IsValidIndex(NextStop + 1) ? Plan.Samples[NextStop + 1].X[Side] : EndCentreX(LevelEnd.X[Side]);
				// (Whether it is the plan's own walk a servo lag ahead that it follows: where that walk ends is then known.)
				const bool bPlanWalk = !bDwelling && !bFinishInPlace && !bToLevelEnd && EndCentreX(LevelEnd.X[Side]) == LevelEnd.X[Side];
				// How hard its walk's command may change its rate (Ramms.Curb.HipAccelWalk;
				// 0: nothing bounds it -- no hips told, or the switch off -- and it is
				// walked as it always was).
				const double WalkAccel = HipWalkAccelCmS2(L, static_cast<double>(CVarCurbHipAccelWalk.GetValueOnAnyThread()));
				// The plan's walk with its corners rounded (Ramms.Curb.WalkSmoothSeconds):
				// its mean over the travel of that long either side of where it is read.
				const double SmoothCm = bPlanWalk && WalkAccel > 0.0
					? FMath::Max(0.0, VHat) * FMath::Max(0.0, static_cast<double>(CVarCurbWalkSmoothSeconds.GetValueOnAnyThread()))
					: 0.0;
				if (SmoothCm > 0.05)
				{
					To = MeanWalkAt(Side, S + AheadCm, SmoothCm);
				}
				else if (bPlanWalk && WalkAccel > 0.0 && S + AheadCm > WalkPlanCap())
				{
					// (Too slow for a mean to round anything, a servo lag ahead is past a planned stop the robot
					// has not come to rest at: the pose it stops in, not the re-pose made there at rest.)
					To = WalkPlanAt(Side, S + AheadCm);
				}
				const double PlanTo = To;
				// Still in the air at its landing, not yet setting down: walked aft no
				// further than keeps it past the end of its window (or where it is,
				// short of that) -- the plan holds a landing wheel still over the
				// ground from just past there (Ramms.Curb.CentreGroundHoldFrom), and
				// that walk sent a servo lag ahead would hold it short of where its
				// landing may begin.
				const FWheelPlan& WP = Plan.Wheels[i];
				// In the air on its way over -- lifting or clear -- short of its
				// swing's top for its 5-bar's reach at that fore/aft
				// (Ramms.Curb.LiftReachWalk): the first fore/aft the plan has it at
				// further on in its swing that reaches it.
				W.bReachWalk = false;
				// (Off the ground: a wheel still taking its unloading on its tread is
				// not walked under the robot.)
				if (!bDwelling && !bFinishInPlace && W.Plane == 0
					&& (W.State == ERammsCurbWheelState::Clear || (W.State == ERammsCurbWheelState::Lifting && W.BottomCm > TouchCm))
					&& CVarCurbLiftReachWalk.GetValueOnAnyThread() != 0)
				{
					const double Top = W.ZTop + SwingRaise;
					auto		 Reaches = [&](double X) {
						const FVector2D R = M->Reach(i, X);
						return R.X <= R.Y && M->LegZForWorldZ(i, X, Top, BCmd, Ahead.Pitch, Ahead.Roll) <= R.Y - T.LegRangeMargin + 1e-6;
					};
					if (!Reaches(To))
					{
						for (double At = S + AheadCm; At <= WP.SLand + 1e-6; At += FMath::Max(0.5, Plan.SampleCm))
						{
							const double X = Between(At).X[Side];
							if (Reaches(X))
							{
								W.bReachWalk = FMath::Abs(X - To) > 0.05;
								if (W.bReachWalk && !W.bReachWalked)
								{
									W.bReachWalked = true;
									Log(FString::Printf(TEXT("%-12s walked to %+.1f cm, where the plan has it further on in its swing (%+.1f here): its "
															 "5-bar reaches its swing's top there"),
										*In.Legs[i].Name.ToString(), X, To));
								}
								To = X;
								break;
							}
						}
					}
				}
				if (!bDwelling && !bFinishInPlace && W.Plane == 0 && (W.State == ERammsCurbWheelState::Lifting || W.State == ERammsCurbWheelState::Clear)
					&& S + 0.5 * TickLeadCm() >= WP.SLand - 1.0 && To < W.CmdX && CentreHandOffOn(M->IsClimb(), In.Model))
				{
					// (The command runs a servo lag ahead of the wheel, which follows
					// that far behind it: the wheel past the window's end with the
					// command that much short of it.)
					const double Lead = FMath::Max(0.0, VHat) * FMath::Max(0.0, static_cast<double>(T.ServoLagSeconds)) * M->NormalShare();
					const double Need = WP.DDown + LandGateSlackCm - Lead;
					const double D = M->DistancePast(i, S, To);
					if (D < Need)
					{
						To = FMath::Max(To, FMath::Min(W.CmdX, To + (Need - D) / FMath::Max(0.1, M->NormalShare())));
					}
				}
				if (!bCentresHeld)
				{
					double Step = CSS * (bFinishInPlace ? 1.0 : 1.25) * Dt;
					// With the hand-off (Ramms.Curb.ClimbCentreHandOff / DescentCentreHandOff): a
					// wheel carrying the robot walks aft no faster than the chassis
					// travels -- it may stand still on the ground, but walked faster it
					// would push the chassis on through its 5-bar, whatever the wheels
					// are asked (the oblique climb up a grade ran away so).
					if (To < W.CmdX && IsSupport(i) && !bDwelling && CentreHandOffOn(M->IsClimb(), In.Model))
					{
						Step = FMath::Min(Step, (MaxAftWalkPerCmNow(M->IsClimb(), In.Model) * FMath::Max(0.0, VHat) + PlantedWalkSlackCmS) * Dt);
					}
					// One landing -- being set down, or in the air past where its landing
					// begins -- no faster than the plan walks it there (at least the
					// travel) and LandingWalkSlackCmS (the support's slack: less blocked
					// the rear's lift): all but still over the ground as it comes
					// down, not snapped aft after the landing gate above has held it.
					else if (To < W.CmdX && !bDwelling && CentreHandOffOn(M->IsClimb(), In.Model)
						&& (W.State == ERammsCurbWheelState::Planting
							|| ((W.State == ERammsCurbWheelState::Lifting || W.State == ERammsCurbWheelState::Clear) && S + 0.5 * TickLeadCm() >= WP.SLand - 1.0)))
					{
						const double PerCm = FMath::Max(1.0, Between(S).X[Side] - Between(S + 1.0).X[Side]);
						Step = FMath::Min(Step, (PerCm * FMath::Max(0.0, VHat) + LandingWalkSlackCmS) * Dt);
					}
					if (Phase == EExecPhase::Settle && In.Finish.bValid && In.Finish.bHasCentreX && IsSupport(i))
					{
						Step = FMath::Min(Step, FinishWalkSpeedCmS * Dt);
					}
					// No faster than its hips turn (FExecLeg::HipMaxRate), with what the
					// height's own move leaves them: walked past them, one hip falls behind
					// the other and the leg bends off its pose. (The plan's walk it then
					// lags slows the robot: the Track term.)
					Step = FMath::Min(Step, HipWalkCmS(L, W.CmdVz) * Dt);
					// Overloaded, it holds its fore/aft (Ramms.Curb.LoadCapWalkHold): walked
					// aft it would carry yet more.
					if (To < W.CmdX && IsSupport(i) && Overloaded(i, Measure, /*bCountCap=*/true))
					{
						Step = 0.0;
						if (!W.bWalkHoldLogged)
						{
							W.bWalkHoldLogged = true;
							Log(FString::Printf(TEXT("'%s' holds its walk aft: its leg carrying %s N (hips %+.0f / %+.0f N*m bound %.2f of the frame)"),
								*In.Legs[i].Name.ToString(), L.bLoad ? *FString::Printf(TEXT("%.0f"), L.LoadN) : TEXT("?"), L.TauMeanNm.X, L.TauMeanNm.Y,
								L.CapBoundShare));
						}
					}
					// In the level-in's ramp, a wheel carrying the robot walks along it
					// from where the stance had it (Ramms.Curb.LevelInWalkRamp).
					const bool bRampWalk = LevelInWalkRampOn() && LevelRampFrom >= 0.0 && !bRampDone && !Level.bLevelled && IsSupport(i) && !bDwelling
						&& !bFinishInPlace;
					// (Towards it no faster than Step: a re-plan adopted in the ramp, or
					// the hand-off's aft-walk cap, still bound each tick.)
					W.WalkTo = bRampWalk ? FMath::Lerp(W.StanceX, To, Ramp) : To;
					// Within what its hips follow (Ramms.Curb.HipAccelWalk): the walk's
					// rate changed no harder than turns either hip at that share of its
					// motor's acceleration. A walk that starts, stops or turns back in
					// one tick is beyond the motors' profiles, each hip falling behind
					// its command by its own time, and the wheel leaves the height it
					// is commanded for as long: under a leg that carries the robot,
					// that is the robot tipped.
					// Where its walk ends, for it to slow in time: the place it is sent,
					// or -- following the plan's own walk -- where the plan's walk next
					// stops or turns back.
					double StopAt = W.WalkTo;
					if (bPlanWalk && !bRampWalk && To == PlanTo)
					{
						const double Way = W.WalkTo >= W.CmdX ? 1.0 : -1.0;
						double		 At = S + AheadCm;
						for (int32 k = 0; k < 64; ++k)
						{
							At += FMath::Max(0.5, Plan.SampleCm);
							const double X = WalkPlanAt(Side, At);
							if ((X - StopAt) * Way <= 1e-3)
							{
								break;
							}
							StopAt = X;
						}
					}
					ShapedStep(W.CmdX, W.CmdVx, W.bWalkToWas ? W.WalkToWas : W.CmdX, W.WalkTo, Step,
						WalkAccel, Dt, &StopAt);
					W.WalkToWas = W.WalkTo;
					W.bWalkToWas = bWalked = true;
				}
				else if (W.CmdVx != 0.0)
				{
					// Held while it walks: brought to rest as its hips can (at once without the bound).
					ShapedStep(W.CmdX, W.CmdVx, W.CmdX, W.CmdX, 0.0, WalkAccel, Dt);
					W.bWalkToWas = false;
					bWalked = true;
				}
			}
			if (!bWalked)
			{
				// (Held, or not a centre leg: its walk begins again from rest.)
				W.CmdVx = 0.0;
				W.bWalkToWas = false;
			}
			if (!bLevelInBegun)
			{
				// The drive stance: hold.
				W.TargetZ = W.CmdZ;
				W.TargetRiseCm = 0.0;
				continue;
			}
			const bool bStage1 = !bLoweredDown && !W.bLower;
			// A corner set down in the first stage takes its load where it touched
			// down -- the rest of its preload pressed in from there, then held, as
			// every other leg holds the stance -- not in the plan's level pose,
			// which would have it reach for a chassis that is not there yet.
			const bool	 bStage1Corner = !bLoweredDown && W.bLower;
			const double Pressed = FMath::Min(M->Preload(i), PlantProbeCm);
			double		 Target = W.CmdZ;
			double		 Rise = 0.0;
			switch (W.State)
			{
				case ERammsCurbWheelState::Planted:
					if (bStage1Corner)
					{
						Target = W.TouchZ - (M->Preload(i) - Pressed);
					}
					else if (!bStage1)
					{
						Target = SupportTarget(i, Measure, Ahead, AheadCm, M->Preload(i), Bias) + W.AttitudeDz + W.PreloadTiltDz;
						if (Ramp < 1.0)
						{
							Target = RampedTarget(i, W.StanceZ, Target, Ramp, Ahead);
						}
					}
					break;
				case ERammsCurbWheelState::Loading:
					if (bStage1Corner)
					{
						Target = W.TouchZ - (M->Preload(i) - Pressed) * FMath::Clamp(W.Loading / LoadSeconds, 0.0, 1.0);
					}
					else if (!bStage1)
					{
						// Pressing its preload in over the load time.
						const double Probe = FMath::Min(M->Preload(i), PlantProbeCm);
						const double Press = FMath::Lerp(Probe, M->Preload(i), FMath::Clamp(W.Loading / LoadSeconds, 0.0, 1.0));
						Target = SupportTarget(i, Measure, Ahead, AheadCm, Press, Bias) + W.AttitudeDz + W.PreloadTiltDz;
						if (Ramp < 1.0)
						{
							Target = RampedTarget(i, W.StanceZ, Target, Ramp, Ahead);
						}
					}
					break;
				case ERammsCurbWheelState::Planting:
					Target = PlantingTarget(i, Measure, AheadCm, Bias, FMath::Min(M->Preload(i), PlantProbeCm));
					break;
				default: // Lifting, Clear, Held up
					if (W.bStanceUp)
					{
						// Up in the finish stance: its height there.
						Target = In.Finish.LiftZ[i];
					}
					else if (!bStage1)
					{
						Rise = ChassisRiseToWindow(i);
						Target = SwingTarget(i, Measure, Ahead, SwingWorldZ(i, Measure, V), Rise);
					}
					break;
			}
			const double X = bCentre ? W.CmdX : L.XZ.X;
			const double Wanted = Target;
			Target = ClampToReach(i, X, Target);
			W.ReachDeficitCm = FMath::Max(0.0, Target - Wanted);
			W.bReachClamped = W.ReachDeficitCm > 0.05;
			W.TargetZ = Target;
			W.TargetRiseCm = Rise;
			// A wheel being set down slows over its last few centimetres (its
			// target is Pressed under the ground it meets); an eased lift rises at
			// its planned speed, faster only where it would otherwise be late.
			double Speed = LegSpeed;
			if (W.State == ERammsCurbWheelState::Planting)
			{
				Speed = FMath::Min(LegSpeed, TouchdownSpeedCap(W.CmdZ - (Target + Pressed), T));
			}
			else if (W.State == ERammsCurbWheelState::Lifting)
			{
				Speed = EasedLiftSpeed(i, Target);
			}
			TrackTrapezoid(W.CmdZ, W.CmdVz, Target, Speed, LegAccel, Dt);
			W.CmdZ = ClampToReach(i, X, W.CmdZ);
			if (IsSupport(i) && FMath::Abs(W.CmdZ - Target) > ExecCaughtUpCm)
			{
				bCaughtUp = false;
			}
		}
		for (int32 i = 0; i < N; ++i)
		{
			Out.LegZ[i] = Wheels[i].CmdZ;
			Out.LegX[i] = Wheels[i].CmdX;
		}
		UpdateLoadCaps(Measure, Out, Dt);
		// The seat: toward the plan's pivot fore/aft a little ahead of here --
		// it shifts slower than the legs lift, so it is sent for where a coming
		// pose wants it early enough to be there -- at the seat's shift speed.
		// Until a wheel stands planted on the far side the lead sends it no
		// further forward than the plan has it here: the plan holds the mass
		// aft, over the wheels behind, while the fronts go over, and it moves
		// forward once they stand across, not as the plan's crossing pose is
		// neared.
		if (In.Model.Seat.Shifts() && bSeatCmd)
		{
			const FModelSeat& Seat = In.Model.Seat;
			const double	  SeatHere = Here.SeatX;
			double			  Want = SeatHere;
			if (bFinishInPlace)
			{
				// Finishing in place: where the plan ends it (Here, the finish's pose),
				// from where it is -- no lead: the robot no longer travels.
				Want = SeatHere;
			}
			else if (Plan.bSeatPlanned)
			{
				// A planned seat is one it can follow, the plan verified with it
				// there: followed a servo lag ahead, and past the plan's last
				// sample on to where it goes once the crossing is over.
				// (With the centre hand-off, up or down a curb, a forward move looked further ahead once
				// a wheel stands across: ClimbSeatLeadSeconds.)
				bool bAcross = false;
				for (const FExecWheel& Wh : Wheels)
				{
					bAcross |= Wh.Plane == 1 && (Wh.State == ERammsCurbWheelState::Planted || Wh.State == ERammsCurbWheelState::Loading);
				}
				const double Lead = bAcross && CentreHandOffOn(M->IsClimb(), In.Model) ? ClimbSeatLeadSeconds() : 0.0;
				double		 SeatAhead = S + FMath::Max(0.0, Measure.SpeedCmS) * T.ServoLagSeconds;
				Want = SeatAhead >= Plan.Samples.Last().S ? Plan.SeatEndX : Between(SeatAhead).SeatX;
				if (Lead > 0.0)
				{
					// The most forward the plan has it over that much more travel, not
					// only at its end: a seat whose plan peaks at a rear corner's lift
					// and comes back after it (the centre wheels held on the ground)
					// is led there too, not sent for its way back.
					const double Span = FMath::Max(0.0, Measure.SpeedCmS) * Lead;
					const int32	 Steps = FMath::Clamp(FMath::CeilToInt(Span / FMath::Max(0.1, Plan.SampleCm)), 1, 64);
					for (int32 j = 1; j <= Steps; ++j)
					{
						const double At = SeatAhead + Span * j / Steps;
						Want = FMath::Max(Want, At >= Plan.Samples.Last().S ? Plan.SeatEndX : Between(At).SeatX);
					}
				}
			}
			else
			{
				const double Lead = FMath::Min(40.0, FMath::Max(0.0, Measure.SpeedCmS) * (Seat.XRange.Y - Seat.XRange.X) / FMath::Max(1.0, Seat.ShiftSpeedCmS));
				Want = Between(S + Lead).SeatX;
				// The lead is for the forward move, so the lifts over the far
				// contacts begin with the mass there; the move back aft at the end
				// needs none, and taken early it brings the mass back while the
				// last axle is still up. So the lead applies forward only.
				if (Want < SeatHere)
				{
					Want = SeatHere;
				}
				bool bAcross = false;
				for (const FExecWheel& W : Wheels)
				{
					bAcross |= W.Plane == 1 && (W.State == ERammsCurbWheelState::Planted || W.State == ERammsCurbWheelState::Loading);
				}
				if (!bAcross)
				{
					Want = FMath::Min(Want, SeatHere);
				}
			}
			// Every wheel across, into the stance the crossing finishes in: the
			// stance's own seat (its pivot where the hand-back leaves it).
			if (Phase == EExecPhase::Settle && In.Finish.bValid && In.Finish.bHasSeatX)
			{
				Want = In.Finish.SeatX;
			}
			// Still on its way to the plan's height (FExecMeasure::bSeatToHeight): it stays where it is fore and aft,
			// its margins not yet the plan's (the shift's own hold below reads the plan's height).
			if (Measure.bSeatToHeight)
			{
				Want = SeatCmdX;
			}
			Want = FMath::Clamp(Want, Seat.XRange.X, Seat.XRange.Y);
			// A lift blocked on the margin the robot would stand with
			// (Ramms.Curb.SeatServesBlockedLift): the seat goes for where that
			// margin is the lift's, the nearest such place on the side that
			// raises it, and no further the other way than it is. The plan's seat
			// here is for the plan's support set, which has the wheel up by now.
			{
				uint32 Short = 0;
				for (const FExecWheel& Wh : Wheels)
				{
					Short |= Wh.bBlocked && Wh.State == ERammsCurbWheelState::Planted ? Wh.BlockedMarginSet : 0u;
				}
				bool		 bServe = false;
				double		 ServeWant = Want;
				const double Floor =
					T.MinLiveStabilityMarginCm + (CVarCurbLiftMarginGuard.GetValueOnAnyThread() != 0 ? MarginReleaseCm : 0.0) + SeatHoldMarginCm;
				// Where it comes to rest from the rate it has, eased (ShiftAccelCmS2)
				// where it has an easing: a seat that stays is not stopped in one
				// tick, half the robot's mass with it.
				const auto RestAt = [&]() { return SeatRestAt(SeatCmdX, SeatCmdRate, Seat.ShiftAccelCmS2, Dt); };
				if (Short != 0 && CVarCurbSeatServesBlockedLift.GetValueOnAnyThread() != 0 && Plan.bSeatPlanned && !bFinishInPlace && Phase != EExecPhase::Settle)
				{
					const double Now = SeatMarginWithout(Measure, Short, 0.0);
					if (Now < Floor)
					{
						const double Move = SeatServeMove(SeatCmdX, Seat.XRange, Floor, Now, [&](double D) { return SeatMarginWithout(Measure, Short, D); });
						if (Move != 0.0)
						{
							bServe = true;
							ServeWant = SeatCmdX + Move;
							ServeWant = Move > 0.0 ? FMath::Max(Want, ServeWant) : FMath::Min(Want, ServeWant);
						}
						if (!bServe)
						{
							// Nowhere better: it stays, rather than follow the plan away.
							bServe = true;
							ServeWant = RestAt();
						}
					}
					else if (SeatMarginWithout(Measure, Short, Want - SeatCmdX) < Floor)
					{
						// At the margin the seat goes on at, and the plan's seat would
						// take it back under it: it stays.
						bServe = true;
						ServeWant = RestAt();
					}
				}
				if (bServe != bSeatServing)
				{
					bSeatServing = bServe;
					Log(bServe ? FString::Printf(TEXT("seat sent to %+.1f cm (the plan's %+.1f) for a blocked lift: with it up the robot would stand %.2f cm inside its "
													  "wheels (%.2f for the seat to go on)"),
									 ServeWant, Want, SeatMarginWithout(Measure, Short, 0.0), Floor)
							   : FString::Printf(TEXT("seat back on its plan at %+.1f cm (toward %+.1f)"), SeatCmdX, Want));
				}
				if (bServe)
				{
					Want = FMath::Clamp(ServeWant, Seat.XRange.X, Seat.XRange.Y);
				}
			}
			// And only where the wheels now carrying the robot keep it inside the
			// live margin with the seat there: the plan's seat is for the plan's
			// support set, and a wheel still being set down (the level-in's
			// rears, a landing) carries nothing yet. The seat waits for it, and
			// moves on where moving makes the margin no worse.
			// Aft, with the drive making up the rider's speed: no faster than it can.
			const double ShiftRate = Want < SeatCmdX && Seat.AftSpeedUpCmS > 0.0 ? FMath::Min(Seat.ShiftSpeedCmS, Seat.AftSpeedUpCmS) : Seat.ShiftSpeedCmS;
			double		 Next = StepTowards(SeatCmdX, Want, ShiftRate * Dt);
			// Eased (ShiftAccelCmS2): its speed changed no faster than that, and
			// slowed in time to stop at Want, so that the drive taking it up or
			// giving it back keeps pace.
			if (Seat.ShiftAccelCmS2 > 0.0 && Dt > 0.0)
			{
				const double Togo = Want - SeatCmdX;
				const double Goal = FMath::Sign(Togo) * FMath::Min(ShiftRate, FMath::Sqrt(2.0 * Seat.ShiftAccelCmS2 * FMath::Abs(Togo)));
				const double Rate = StepTowards(SeatCmdRate, Goal, Seat.ShiftAccelCmS2 * Dt);
				Next = Rate * Togo >= 0.0 && FMath::Abs(Rate * Dt) >= FMath::Abs(Togo) ? Want : SeatCmdX + Rate * Dt;
			}
			bool bHold = false;
			if (!FMath::IsNearlyEqual(Next, SeatCmdX, 1e-9))
			{
				const double MarginNext = SeatMargin(Measure, Next);
				bHold = MarginNext < T.MinLiveStabilityMarginCm + SeatHoldMarginCm && MarginNext < SeatMargin(Measure, SeatCmdX) - 1e-6;
			}
			if (bHold != bSeatHeld)
			{
				bSeatHeld = bHold;
				Log(bHold ? FString::Printf(TEXT("seat held at %+.1f cm: sent toward %+.1f, the wheels carrying the robot would leave it %.2f cm inside them (MinLiveStabilityMarginCm %.1f)"),
								SeatCmdX, Want, SeatMargin(Measure, Next), T.MinLiveStabilityMarginCm)
						  : FString::Printf(TEXT("seat released at %+.1f cm toward %+.1f"), SeatCmdX, Want));
			}
			const double SeatWas = SeatCmdX;
			if (!bHold)
			{
				SeatCmdX = Next;
			}
			SeatCmdRate = Dt > 0.0 ? (SeatCmdX - SeatWas) / Dt : 0.0;
			const double PlanHere = Here.SeatX;
			if (FMath::Abs(PlanHere - SeatPlanLogged) >= 2.0)
			{
				SeatPlanLogged = PlanHere;
				Log(FString::Printf(TEXT("seat: the plan has it at %+.1f cm here (%+.1f wanted), sent %+.1f, measured %+.1f"), PlanHere, Want, SeatCmdX,
					Measure.Seat.bValid ? Measure.Seat.Pivot.X : 0.0));
			}
		}
		Out.SeatX = SeatCmdX;

		// The level-in is done once the ramp is complete and the support legs are
		// on the terrain, and the attitude loop (on from there) has the base
		// within LevelInToleranceDeg of the plan's.
		if (bLevelInBegun && !Level.bLevelled && bLoweredDown && bRampDone && bCaughtUp)
		{
			if (!Level.bAttitudeActive)
			{
				Level.bAttitudeActive = true;
				Log(FString::Printf(TEXT("levelling in: legs on the terrain, pitch %+.2f, roll %+.2f deg; the attitude loop takes the rest"),
					Level.FilteredAttitudeDeg.X, Level.FilteredAttitudeDeg.Y));
			}
			const FVector2D Err = Level.FilteredAttitudeDeg - PlannedAttitude;
			if (FMath::Abs(Err.X) <= LevelInToleranceDeg && FMath::Abs(Err.Y) <= LevelInToleranceDeg)
			{
				Level.bLevelled = true;
				BOffset = Measure.OriginZ - BCmdLag;
				BOffsetUntil = Elapsed + OffsetSettleSeconds;
				// How long it took against what the plan gave it (late by more than
				// LateActionSeconds: counted).
				const double Took = LevelInFrom >= 0.0 ? Elapsed - LevelInFrom : 0.0;
				const double Planned = FMath::Max(Plan.LevelInSeconds, LevelRampFrom >= 0.0 && LevelInFrom >= 0.0 ? LevelRampFrom - LevelInFrom + RampSpan + T.ServoLagSeconds + LevelInSpareSeconds : 0.0);
				const bool	 bLate = Took > Planned + LateActionSeconds;
				Counts.LateActions += bLate ? 1 : 0;
				Log(FString::Printf(TEXT("level: pitch %+.2f, roll %+.2f deg (planned %+.2f / %+.2f); the chassis %+.2f cm off its command; in %.2f s "
										 "(planned %.2f%s)"),
					Level.FilteredAttitudeDeg.X, Level.FilteredAttitudeDeg.Y, PlannedAttitude.X, PlannedAttitude.Y, BOffset, Took, Planned,
					bLate ? TEXT(", late") : TEXT("")));
			}
		}

		// The steady offset follows the chassis for OffsetSettleSeconds after
		// the level-in (a level-in that read level while the chassis was still
		// on its way up left an offset that then read as the chassis off its
		// command by that much the other way).
		if (Level.bLevelled && Elapsed < BOffsetUntil)
		{
			BOffset = Measure.OriginZ - BCmdLag;
		}
		else if (Level.bLevelled)
		{
			// And it follows, slowly, while the command is steady and no wheel is
			// being set down (a landing shifts the load): the legs' sag under
			// load changes with the chassis height and with which wheels carry,
			// and a lift permit is for what the chassis does against its command
			// now, not for how the stance settled at the level-in.
			bool bLanding = false;
			for (const FExecWheel& W : Wheels)
			{
				bLanding |= W.State == ERammsCurbWheelState::Planting || W.State == ERammsCurbWheelState::Loading;
			}
			if (!bLanding && FMath::Abs(BCmdLag - BCmdLagPrev) < 0.05)
			{
				BOffset += (Measure.OriginZ - BCmdLag - BOffset) * FMath::Min(1.0, Dt / OffsetFollowSeconds);
			}
		}
		BCmdLagPrev = BCmdLag;
		// The centre wheels' fore/aft against the plan, every CentreLogCm of
		// travel (for the run traces).
		const double CentreLogEvery = CVarCurbCentreLogCm.GetValueOnAnyThread();
		if (CentreLogEvery <= 0.0 || S - CentreLoggedS >= CentreLogEvery)
		{
			CentreLoggedS = S;
			FString Line = TEXT("centres:");
			for (int32 Side = 0; Side < 2; ++Side)
			{
				const int32 Leg = Centre[Side];
				if (Leg != INDEX_NONE && Wheels.IsValidIndex(Leg))
				{
					Line += FString::Printf(TEXT(" %s plan %+.1f sent %+.1f measured %+.1f;"), *In.Legs[Leg].Name.ToString(), Here.X[Side],
						Wheels[Leg].CmdX, Measure.Legs[Leg].XZ.X);
					// (Every tick, the diagnostic's: the target before the walk's caps, too.)
					if (CentreLogEvery <= 0.0)
					{
						Line += FString::Printf(TEXT(" to %+.2f plan2 %+.2f meas2 %+.2f;"), Wheels[Leg].WalkTo, Here.X[Side], Measure.Legs[Leg].XZ.X);
					}
				}
			}
			Log(Line);
		}

		// Swing clearance: a clear wheel's rim, inside its window, nearer than
		// SwingFaultCm to the terrain the probes find under it stops the robot;
		// still there after SwingFaultSeconds, a fault.
		bSwingStop = false;
		int32  SwingLeg = INDEX_NONE;
		double SwingGap = 0.0;
		for (int32 i = 0; i < N; ++i)
		{
			FExecWheel&		  W = Wheels[i];
			const FWheelPlan& P = Plan.Wheels[i];
			if (W.State != ERammsCurbWheelState::Clear || W.PastEdgeCm <= P.DUp || W.PastEdgeCm >= P.DDown)
			{
				W.SwingLow.Reset();
				continue;
			}
			const double Gap = RimGap(i, Measure.Legs[i].WheelWorld, M->Radius(i), M->RollDirection(i), M->TyreWidth(i), Measure.Probes);
			const bool	 bLow = Gap < SwingFaultCm;
			if (W.SwingLow.Tick(bLow, Dt, SwingFaultSeconds))
			{
				Fault(FString::Printf(TEXT("'%s' (clear) %.2f cm over the terrain under it, %.1f cm past the edge inside its window, for %.1f s (under "
										   "%.1f)"),
					*In.Legs[i].Name.ToString(), Gap, W.PastEdgeCm, W.SwingLow.Seconds, SwingFaultCm));
				TickHalted(Measure, Level, Out, Dt, /*bWheelsMeasured=*/true);
				return;
			}
			if (bLow && (!bSwingStop || Gap < SwingGap))
			{
				bSwingStop = true;
				SwingLeg = i;
				SwingGap = Gap;
			}
		}

		// Phases.
		bool bAllFar = true;
		for (int32 i = 0; i < N; ++i)
		{
			bAllFar = bAllFar && (Wheels[i].State == ERammsCurbWheelState::Planted || Wheels[i].bStanceUp) && Wheels[i].Plane == 1;
		}
		if (bAllFar && Phase != EExecPhase::Settle && Phase != EExecPhase::Done)
		{
			Phase = EExecPhase::Settle;
			Log(TEXT("every wheel on the far side: settling"));
		}
		// Into the drive stance the crossing finishes in (FPlannerInput::Finish):
		// every wheel across, the wheels the stance has off the ground go up as
		// soon as the robot stands inside the others -- the seat's return aft and
		// the centre wheels' walk to the stance's fore/aft making it so, if it
		// is not already -- while the robot rolls on.
		if (Phase == EExecPhase::Settle)
		{
			StepStanceLift(Measure, Dt);
		}
		else if (!bAllFar && Level.bLevelled && Phase == EExecPhase::Prepare)
		{
			Phase = EExecPhase::Cross;
		}

		// A planned stop: braked onto it, resting there while the centre wheels and
		// the chassis re-pose, then on.
		double StopCap = TNumericLimits<double>::Max();
		if (Plan.Samples.IsValidIndex(NextStop))
		{
			const double SStop = Plan.Samples[NextStop].S;
			if (bDwelling)
			{
				DwellFor += Dt;
				const FScheduleSample& To = Plan.Samples[FMath::Min(NextStop + 1, Plan.Samples.Num() - 1)];
				bool				   bThere = FMath::Abs(BCmd - To.B) < 0.05;
				for (int32 Side = 0; Side < 2 && bThere; ++Side)
				{
					const int32 C = Centre[Side];
					bThere = C == INDEX_NONE
						|| (FMath::Abs(Wheels[C].CmdX - To.X[Side]) < 0.05 && FMath::Abs(Measure.Legs[C].XZ.X - To.X[Side]) < T.SettleTolerance);
				}
				StopCap = 0.0;
				if (bThere || DwellFor > 10.0)
				{
					Log(FString::Printf(TEXT("planned stop over after %.2f s%s"), DwellFor, bThere ? TEXT("") : TEXT(" (the re-pose did not settle)")));
					bDwelling = false;
					SResume = FMath::Max(SResume, SStop);
					const int32 Was = NextStop;
					NextStop = INDEX_NONE;
					for (int32 k = Was + 1; k < Plan.Samples.Num(); ++k)
					{
						if (Plan.Samples[k].bStop && Plan.Samples[k].S > SStop)
						{
							NextStop = k;
							break;
						}
					}
					StopCap = TNumericLimits<double>::Max();
				}
			}
			else
			{
				StopCap = BrakingSpeed(LagBrakingDistance(static_cast<float>(SStop - S), static_cast<float>(VHat), DriveLagSeconds),
					T.Deceleration);
				// Not with the rider's stick let go: the re-pose waits for it. Nor
				// finishing in place, which makes its own.
				if (S >= SStop - 1.0 && VHat < HoldSpeedCmS && !bOperatorPaused && !bFinishInPlace)
				{
					// (How far the centre wheels' commands stand from the pose the plan stops in: the re-pose
					// is made at rest, from here on.)
					double Before = 0.0;
					for (int32 Side = 0; Side < 2; ++Side)
					{
						if (Centre[Side] != INDEX_NONE)
						{
							Before = FMath::Max(Before, FMath::Abs(Wheels[Centre[Side]].CmdX - Plan.Samples[NextStop].X[Side]));
						}
					}
					Counts.ReposeBeforeStopCm = FMath::Max(Counts.ReposeBeforeStopCm, Before);
					bDwelling = true;
					DwellFor = 0.0;
					++Counts.PlannedStops;
					Log(FString::Printf(TEXT("planned stop at %.1f cm: re-posing (%.2f s planned; the centre wheels' commands %.2f cm from the pose it stops in)"), SStop, Plan.Samples[NextStop].DwellSeconds, Before));
				}
			}
		}

		// The speed.
		double	  VTarget = TNumericLimits<double>::Max();
		EExecTerm By = EExecTerm::Plan;
		{
			// The plan's, a little ahead: its least over the next stretch -- read
			// from the plan's origin on when the robot stands behind it (it rolled
			// back after the plan was made): the speed the plan rises from rest at
			// there, so that the robot drives up to the plan rather than resting at
			// its first sample.
			// Likewise after a planned stop, from the stop on. Short of a planned
			// stop, no nearer it than its last sample before it: braking onto the
			// stop itself is the stop's cap (lag-aware), which brings the robot to
			// rest on it -- the stop's own sample, at rest, read a little ahead,
			// would leave it short of the stop, where it never begins to rest.
			const double From = FMath::Max(S, SResume);
			const double Look = 1.0 + V * SpeedAheadSeconds;
			double		 LookFrom = From + 1.0, LookTo = From + Look;
			if (Plan.Samples.IsValidIndex(NextStop) && !bDwelling)
			{
				const double Before = Plan.Samples[NextStop].S - Plan.SampleCm;
				LookFrom = FMath::Min(LookFrom, Before);
				LookTo = FMath::Min(LookTo, Before);
			}
			for (double At = LookFrom; At <= LookTo + 1e-6; At += Plan.SampleCm)
			{
				VTarget = FMath::Min(VTarget, Between(At).V);
			}
			VTarget = FMath::Min(VTarget, Between(LookTo).V);
		}
		// The seat shifting aft takes its speed off the rider's; the drive makes
		// it up (FModelSeat::AftSpeedUpCmS). Shifting forward it adds its speed;
		// the drive gives it up where the two together would pass the drive
		// speed (FModelSeat::ForeSlowDownCmS), down to the floor
		// (MinSpeedFraction).
		if (In.Model.Seat.AftSpeedUpCmS > 0.0 && bSeatCmd && SeatCmdRate < 0.0 && VTarget < TNumericLimits<double>::Max())
		{
			VTarget += FMath::Min(-SeatCmdRate, In.Model.Seat.AftSpeedUpCmS);
		}
		if (In.Model.Seat.ForeSlowDownCmS > 0.0 && bSeatCmd && SeatCmdRate > 0.0)
		{
			const double Floor = FMath::Clamp(static_cast<double>(T.MinSpeedFraction), 0.0, 1.0) * T.DriveSpeed;
			VTarget = FMath::Min(VTarget, FMath::Max(Floor, T.DriveSpeed - FMath::Min(SeatCmdRate, In.Model.Seat.ForeSlowDownCmS)));
		}
		Diag = FExecDiag();
		Diag.Plan = VTarget;
		auto Limit = [&VTarget, &By](double Cap, EExecTerm Term) {
			if (Cap < VTarget)
			{
				VTarget = Cap;
				By = Term;
			}
		};
		int32		 DeadlineLeg = INDEX_NONE;
		const double Deadline = DeadlineCap(Measure, DeadlineLeg);
		Limit(Deadline, EExecTerm::Deadline);
		Diag.Deadline = Deadline;
		Diag.DeadlineLeg = DeadlineLeg;
		Diag.LateLevel = TNumericLimits<double>::Max();
		Diag.Track = TNumericLimits<double>::Max();
		// A level-in that is late: no nearer than where it must be done by, and no
		// sooner than it can be.
		if (!Level.bLevelled)
		{ // On time for the line the plan has it done by (30 cm short of the first
			// window); braked, allowing for the chassis' lag, short of where the
			// first lift begins (no lift begins before the base is level).
			double FirstLift = TNumericLimits<double>::Max();
			// (And the first landing of a wheel carried up from the drive stance:
			// set down before the level-in is done, it would be lowered from the
			// stance's height.)
			double FirstNeed = TNumericLimits<double>::Max();
			for (const FWheelPlan& P : Plan.Wheels)
			{
				FirstLift = P.bHeldFromStart ? FirstLift : FMath::Min(FirstLift, P.SLiftStart);
				// (Short of where its set-down begins: SLand less its 1 cm and the
				// half tick it may begin early.)
				FirstNeed = FMath::Min(FirstNeed, P.bHeldFromStart ? P.SLand - 1.0 - 0.5 * MaxTickLeadCm : P.SLiftStart);
			}
			double Room = Plan.LevelInLatestS - LevelCapMarginCm - S;
			if (Room <= 0.0 && FirstNeed < TNumericLimits<double>::Max())
			{
				// Past that line (the crossing asked for nearer the curb than it
				// allows, on the move): on time for the first thing that needs the
				// base level -- not a target of no speed until it is, which brought
				// the robot to rest in the level-in.
				Room = FMath::Min(FirstNeed, Plan.Samples.Last().S) - LevelInStopShortCm - S;
			}
			// (Braked short of what needs the base level first: a lift, or a wheel
			// carried up from the drive stance landing.)
			const double StopRoom = LagBrakingDistance(static_cast<float>(FMath::Min(FirstNeed, Plan.Samples.Last().S) - LevelInStopShortCm - S),
				static_cast<float>(VHat), DriveLagSeconds);
			double		 Left = Plan.LevelInSeconds;
			if (bLevelInBegun)
			{
				Left = RampLeft + T.ServoLagSeconds;
				for (int32 i = 0; i < N; ++i)
				{
					if (IsSupport(i) || Wheels[i].bLower)
					{
						Left = FMath::Max(Left, static_cast<double>(LegMoveSeconds(static_cast<float>(Wheels[i].TargetZ - Wheels[i].CmdZ), static_cast<float>(LegSpeed), static_cast<float>(Measure.Legs[i].XZ.Y - Wheels[i].CmdZ), T.ServoLagSeconds, 0.5f * T.SettleTolerance)));
					}
				}
			}
			const double Gate = bLevelInBegun ? 0.0 : FMath::Max(0.0, Plan.LevelInFromS - S);
			const double OnTime = Room <= 0.0 ? 0.0 : FMath::Max(0.0, Room - Gate) / FMath::Max(Left, static_cast<double>(MinDeadlineSeconds));
			Diag.LateLevel = FMath::Min(OnTime, static_cast<double>(BrakingSpeed(static_cast<float>(StopRoom), T.Deceleration)));
			Limit(Diag.LateLevel, EExecTerm::LevelIn);
			if (Plan.bLevelInAtRest)
			{
				VTarget = 0.0;
				By = EExecTerm::LevelIn;
			}
			else if (Plan.bHoldSpeedThroughLevelIn)
			{
				VTarget = VCmd;
				By = EExecTerm::LevelIn;
			}
		}
		// The plan's speed where the robot is (no nearer its origin than its first
		// sample past it).
		const double PlanHereV = PlanSpeedAt(S);
		// The centre wheels lagging the plan slow the robot, continuously. (Into
		// the finish stance, every wheel across, the plan's fore/aft no longer
		// stands: lagging their own commands as they walk to the stance's --
		// past the servo lag they follow them with, Ramms.Curb.FinishWalkLagModel.)
		if (bLevelInBegun && bLoweredDown)
		{
			const bool bFinishWalk = Phase == EExecPhase::Settle && In.Finish.bValid && In.Finish.bHasCentreX;
			const bool bLagModel = bFinishWalk && CVarCurbFinishWalkLagModel.GetValueOnAnyThread() != 0;
			// (Walking along the level-in's ramp, Ramms.Curb.LevelInWalkRamp: their
			// ramped commands, past the servo lag they follow them with -- the
			// ramp itself is not a lag. So too short of where the plan's level-in
			// is done, walking to where the plan has them there:
			// Ramms.Curb.CentreSearchWalk.)
			const bool bRampWalk = LevelInWalkRampOn() && LevelRampFrom >= 0.0 && ((!bRampDone && !Level.bLevelled) || bToLevelEnd);
			double	   Lag = 0.0;
			for (int32 Side = 0; Side < 2; ++Side)
			{
				const int32 C = Centre[Side];
				if (C != INDEX_NONE)
				{
					const FExecLeg& L = Measure.Legs[C];
					// (A wheel walked ahead for its reach, Ramms.Curb.LiftReachWalk, still
					// in the air: against its own command -- ahead of the plan's walk, not
					// behind it.)
					const FExecWheel& CW = Wheels[C];
					const bool		  bAheadInAir = CW.bReachWalked && (CW.State == ERammsCurbWheelState::Lifting || CW.State == ERammsCurbWheelState::Clear);
					const double	  Want = bRampWalk || bAheadInAir ? (L.bLagX ? L.LagX : CW.CmdX) : !bFinishWalk ? Here.X[Side]
							 : bLagModel && L.bLagX																	? L.LagX
																													: Wheels[C].CmdX;
					Lag = FMath::Max(Lag, FMath::Abs(L.XZ.X - Want));
				}
			}
			// With the centre hand-off (up or down a curb), the seat behind where the plan has it
			// moving forward slows the robot the same way (half as much per cm,
			// past SeatLagFreeCm): it goes no further forward than a pose needs.
			if (Phase != EExecPhase::Settle && Plan.bSeatPlanned && In.Model.Seat.Shifts() && CentreHandOffOn(M->IsClimb(), In.Model))
			{
				const double SeatAt = Measure.Seat.bValid ? Measure.Seat.Pivot.X : SeatCmdX;
				Lag = FMath::Max(Lag, 0.5 * FMath::Max(0.0, Here.SeatX - SeatAt - SeatLagFreeCm));
			}
			if (Lag > LagFreeCm)
			{
				Diag.Track = PlanHereV * FMath::Clamp(1.0 - (Lag - LagFreeCm) / LagSlowCm, LagSlowFraction, 1.0);
				Limit(Diag.Track, EExecTerm::Track);
			}
		}
		Limit(StopCap, EExecTerm::PlannedStop);
		Limit(ExternalCap, EExecTerm::External);
		// The rider's stick: held part way, that share of the plan's speed; not
		// held forward -- or finishing in place, which the stick let go into -- a
		// stop, braked at Deceleration (below).
		if (bOperatorPaused || bFinishInPlace)
		{
			Limit(0.0, EExecTerm::Operator);
		}
		else if (OperatorScale < 1.0 && Diag.Plan < TNumericLimits<double>::Max())
		{
			Limit(FMath::Max(0.0, OperatorScale) * Diag.Plan, EExecTerm::Operator);
		}
		// The runtime checks' caps: the base off its planned attitude, half the
		// plan's speed; the measured margin under the floor, or a clear wheel's
		// rim at the terrain, a stop (braked, for the margin, at half
		// Deceleration: braking shifts the robot's weight forward).
		if (bAttitudeSlow)
		{
			Limit(AttitudeSlowShare * PlanHereV, EExecTerm::Attitude);
			++Counts.AttitudeSlowTicks;
		}
		if (bMarginHold)
		{
			Limit(0.0, EExecTerm::Margin);
		}
		if (bSwingStop)
		{
			Limit(0.0, EExecTerm::Swing);
		}
		// The hard braking caps: a limit on top of the ramp. Within
		// EmergencyOverCmS of one the command is clamped to it; further over (a
		// cap that has fallen fast: a stall, a wheel late), it brakes at twice
		// Deceleration down to it.
		int32		 BrakingLeg = INDEX_NONE;
		const double Braking = BrakingCap(Measure, BrakingLeg);
		const double Over = VCmd - Braking;
		// Down the braking cap's own curve (BrakingDecel) where it binds.
		const float Decel = Braking < VTarget ? static_cast<float>(BrakingDecel(T)) : T.Deceleration;
		// (The margin hold, and the base off its planned attitude --
		// Ramms.Curb.AttitudeSlowGentle -- braked gently: braking shifts the robot's
		// weight forward.)
		const bool	 bGentleTerm = By == EExecTerm::Margin || (By == EExecTerm::Attitude && CVarCurbAttitudeSlowGentle.GetValueOnAnyThread() != 0);
		const float	 DecelNow = Over > EmergencyOverCmS ? 2.0f * Decel : (bGentleTerm ? static_cast<float>(MarginHoldDecelShare) * T.Deceleration : Decel);
		const double Goal = FMath::Max(0.0, FMath::Min(VTarget, Braking));
		double		 AccelUse = T.Acceleration, DecelUse = DecelNow;
		// Closing on a speed the plan sets (not a braking cap, a deadline, a hold or
		// a stop), its rate tapering over the last SpeedEaseSeconds.
		const double Ease = SpeedEaseSeconds();
		if (Ease > 0.0 && (By == EExecTerm::Plan || By == EExecTerm::Track) && Goal <= Braking && Over <= 0.0)
		{
			AccelUse = FMath::Clamp((Goal - VCmd) / Ease, SpeedEaseMinShare * T.Acceleration, static_cast<double>(T.Acceleration));
			DecelUse = FMath::Clamp((VCmd - Goal) / Ease, SpeedEaseMinShare * DecelNow, static_cast<double>(DecelNow));
		}
		VCmd = RampSpeed(static_cast<float>(VCmd), static_cast<float>(Goal), static_cast<float>(AccelUse), static_cast<float>(DecelUse), static_cast<float>(Dt));
		if (VCmd > Braking && VCmd - Braking <= EmergencyOverCmS)
		{
			VCmd = Braking;
		}
		if (Over > 0.0)
		{
			++Counts.BrakingTicks;
		}
		VCmd = FMath::Max(0.0, VCmd);
		Out.DriveSpeed = VCmd;
		// How long the command has been at rest (finishing in place, with no
		// speed measured: at rest once it has been for UnmeasuredRestSeconds).
		CmdStillSeconds = VCmd <= 1e-6 ? CmdStillSeconds + Dt : 0.0;
		Diag.Braking = Braking;
		Diag.BrakingLeg = BrakingLeg;
		Diag.Target = VTarget;
		Diag.TargetBy = By;
		if (Wheels.IsValidIndex(DeadlineLeg) && By == EExecTerm::Deadline && Deadline < Diag.Plan - 0.05)
		{
			Counts.DeadlineLegs |= 1u << DeadlineLeg;
		}
		Diag.Command = VCmd;
		// What holds the robot under the plan's speed (or to a stop): the braking
		// cap where it binds, else the term that set the target.
		auto LegNamed = [&](int32 L) {
			return Wheels.IsValidIndex(L) ? FString::Printf(TEXT("'%s' (%s%s%s)"), *In.Legs[L].Name.ToString(), WheelStateName(Wheels[L].State),
												Wheels[L].bBlocked ? TEXT(", ") : TEXT(""), *Wheels[L].BlockedWhy)
										  : FString(TEXT("?"));
		};
		const bool bBrakingBinds = Braking <= FMath::Min(VTarget, VCmd + 0.5);
		auto	   Binding = [&]() {
			  if (bBrakingBinds)
			  {
				  return TEXT("the braking cap for ") + LegNamed(BrakingLeg);
			  }
			  if (By == EExecTerm::Deadline)
			  {
				  return TEXT("the deadline of ") + LegNamed(DeadlineLeg);
			  }
			  return FString(ExecTermName(By));
		};
		// Under the plan's speed by more than 2 cm/s: what holds it there, logged
		// when that changes (at most every 0.25 s) -- crossing, and levelling in
		// on the way.
		if ((Phase == EExecPhase::Cross || (Phase == EExecPhase::Prepare && PlanHereV > 0.0)) && VCmd < PlanHereV - 2.0 && Elapsed - SlowAt >= 0.25)
		{
			const FString Why = bBrakingBinds || By != EExecTerm::Plan ? Binding() : FString(TEXT("the ramp"));
			if (Why != SlowBy)
			{
				SlowBy = Why;
				SlowAt = Elapsed;
				Log(FString::Printf(TEXT("under the plan's %.1f cm/s%s: held by %s (%.1f)"), PlanHereV, Phase == EExecPhase::Prepare ? TEXT(", levelling in") : TEXT(""),
					*Why, VCmd));
			}
		}
		Diag.ChassisOffCm = Level.bLevelled ? Measure.OriginZ - BCmdLag - BOffset : 0.0;
		{
			const FScheduleSample* Sm = Plan.SampleAt(S);
			Diag.PlanMarginCm = Sm ? Sm->Margin : 0.0;
			Diag.bPlanMargin = Sm && !Sm->bApproach;
			Diag.LiveMarginCm = LiveMarginCm;
			Diag.PlanX = FVector2D(Here.X[0], Here.X[1]);
			Diag.LiveX = FVector2D(Centre[0] != INDEX_NONE ? Measure.Legs[Centre[0]].XZ.X : 0.0, Centre[1] != INDEX_NONE ? Measure.Legs[Centre[1]].XZ.X : 0.0);
		}

		// A hold: the robot braked to a stop to wait -- the command down at the
		// hold speed, and what brought it there a wait the plan does not make: a
		// hard braking cap, a wheel's deadline (a blocked or late lift), the
		// centre wheels lagging, the far side unconfirmed. Not the plan's own
		// speed (its rise from rest, its braking into a planned stop), a planned
		// stop, or the level-in the plan has it make. Over once no such wait
		// holds the target or the braking caps under HoldSpeedCmS + 1.
		const bool bWaitTerm = By == EExecTerm::Deadline || By == EExecTerm::Track || By == EExecTerm::External || By == EExecTerm::Margin
			|| By == EExecTerm::Swing;
		auto Waits = [&](double Under) { return Braking < Under || (VTarget < Under && bWaitTerm); };
		if (bOperatorPaused || bFinishInPlace)
		{
			// Paused by the rider, or finishing in place: whatever else would hold
			// the robot waits with it, and is no hold -- the robot is not waiting on
			// the crossing (finishing in place, nothing left of it needs travel).
			if (bHolding)
			{
				bHolding = false;
				Log(bFinishInPlace ? FString(TEXT("hold over: finishing in place")) : FString(TEXT("hold over: the rider's stick is not held forward")));
				// (A hold the robot settled under ends in Settle, not back in Cross.)
				Phase = Phase == EExecPhase::Settle ? Phase : (Level.bLevelled ? EExecPhase::Cross : EExecPhase::Prepare);
			}
		}
		else if (!bHolding && VCmd <= HoldSpeedCmS && Waits(HoldSpeedCmS) && !bDwelling && bLevelInBegun && Phase != EExecPhase::Settle)
		{
			bHolding = true;
			++Counts.Holds;
			Log(FString::Printf(TEXT("hold: braked to wait for %s"), *Binding()));
			Phase = EExecPhase::Hold;
		}
		else if (bHolding && !Waits(HoldSpeedCmS + 1.0))
		{
			bHolding = false;
			Log(FString::Printf(TEXT("hold over (now %s)"), *Binding()));
			Phase = Phase == EExecPhase::Settle ? Phase : (Level.bLevelled ? EExecPhase::Cross : EExecPhase::Prepare);
		}

		// The invariants, counted (never planned).
		{
			uint32 Air = 0;
			for (int32 i = 0; i < N; ++i)
			{
				Air |= IsSupport(i) ? 0u : (1u << i);
				const FWheelPlan& P = Plan.Wheels[i];
				// Loaded: carrying, or lifting but stalled on the ground.
				const bool bLoaded = IsSupport(i) || IsLiftStalledOnGround(i, Measure);
				if (bLoaded && Wheels[i].Plane == 0 && Wheels[i].PastEdgeCm > P.DUp + 0.5 && Wheels[i].PastEdgeCm < P.DDown - 0.5)
				{
					++Counts.WindowTicks;
				}
			}
			if (IsForbiddenSet(In.Model, Air, In.Terrain.StepHeightCm >= 0.0f))
			{
				++Counts.ForbiddenTicks;
			}
		}

		// Finishing in place, the plan's end is reached where the robot stands once
		// it has braked to rest (the rider let go: the drive mode is handed a robot
		// that has stopped, not one still rolling out its braking) -- with no
		// speed measured, once the command has been at rest for
		// UnmeasuredRestSeconds -- with every wheel down on the far side (Settle),
		// the base's attitude command at the end and the centre wheels free to
		// walk home; and then once the commands are where it ends: the centre
		// wheels home, the chassis' height and every support leg's within
		// SettleTolerance of where they are headed (the support legs' targets
		// carry the attitude loop's trim, and the chassis' its ceiling over a
		// leg's reach, both from what is measured: never quite still). The seat
		// and the legs following their commands are Done's own checks, below, as
		// at the plan's end. Whatever of all that is still not there
		// FinishInPlaceWaitSeconds after the commands could have got there (at
		// their own rates from where they were when the robot came to rest) is
		// let go, logged, rather than holding a robot that has finished until the
		// crossing's timeout faults it.
		bool bFinishPoseReached = false;
		bool bFinishWaitOver = false;
		bool bFinishThere = false;
		if (bFinishInPlace)
		{
			const bool bBrakedToRest = VCmd <= 1e-6
				&& (Measure.bSpeedValid ? FMath::Abs(Measure.SpeedCmS) < StopSpeedCmS : CmdStillSeconds >= UnmeasuredRestSeconds);
			const bool bSent = bBrakedToRest && Phase == EExecPhase::Settle && !bCentresHeld && (FinishAttitude - FinishEndAttitude).IsNearlyZero(1e-6);
			double	   CentreOff = 0.0;
			for (int32 Side = 0; Side < 2; ++Side)
			{
				const int32 C = Centre[Side];
				CentreOff = C == INDEX_NONE ? CentreOff : FMath::Max(CentreOff, FMath::Abs(Wheels[C].CmdX - EndCentreX(Here.X[Side])));
			}
			if (!bSent)
			{
				FinishSentAt = -1.0;
			}
			else if (FinishSentAt < 0.0)
			{
				// The moves left, each at its own rate, and FinishInPlaceWaitSeconds
				// more.
				const FModelSeat& Seat = In.Model.Seat;
				double			  Left = FMath::Max(FMath::Abs(BCmd - BaseTo) / BH, CentreOff / CSS);
				if (Seat.Shifts() && bSeatCmd)
				{
					const double SeatTo = FMath::Clamp(In.Finish.bValid && In.Finish.bHasSeatX ? In.Finish.SeatX : Here.SeatX, Seat.XRange.X, Seat.XRange.Y);
					const double SeatRate = SeatTo < SeatCmdX && Seat.AftSpeedUpCmS > 0.0 ? FMath::Min(Seat.ShiftSpeedCmS, Seat.AftSpeedUpCmS) : Seat.ShiftSpeedCmS;
					Left = FMath::Max(Left, FMath::Abs(SeatCmdX - SeatTo) / FMath::Max(0.1, SeatRate));
				}
				FinishSentAt = Elapsed;
				FinishWaitFor = Left + FinishInPlaceWaitSeconds;
			}
			bFinishWaitOver = FinishSentAt >= 0.0 && Elapsed - FinishSentAt >= FinishWaitFor;
			bFinishThere = CentreOff <= ExecCaughtUpCm && FMath::Abs(BCmd - BaseTo) <= T.SettleTolerance;
			for (int32 i = 0; i < N && bFinishThere; ++i)
			{
				bFinishThere = !IsSupport(i) || FMath::Abs(Wheels[i].CmdZ - Wheels[i].TargetZ) <= T.SettleTolerance;
			}
			bFinishPoseReached = bSent && (bFinishThere || bFinishWaitOver);
		}
		// Done: past where the plan ends the crossing (or, finishing in place, at
		// its end pose where the robot stands), every wheel on the far side and
		// every leg where it was sent.
		const TCHAR* const Waiting = bFinishInPlace ? TEXT("waiting") : TEXT("rolling on");
		if (Phase == EExecPhase::Settle && (bFinishInPlace ? bFinishPoseReached : S >= SEnd))
		{
			// A support leg pressed into its surface stops short of its command by
			// up to its preload.
			bool bSettled = true;
			for (int32 i = 0; i < N && bSettled; ++i)
			{
				bSettled = FMath::Abs(Measure.Legs[i].XZ.Y - Wheels[i].CmdZ) <= T.SettleTolerance + (IsSupport(i) ? M->Preload(i) : 0.0)
					&& (!M->IsCentre(i) || FMath::Abs(Measure.Legs[i].XZ.X - Wheels[i].CmdX) <= T.SettleTolerance);
			}
			// Into the finish stance: the centre wheels sent to its fore/aft, and its
			// lifted wheels up.
			for (int32 Side = 0; Side < 2 && bSettled; ++Side)
			{
				const int32 C = Centre[Side];
				bSettled = C == INDEX_NONE || FMath::Abs(Wheels[C].CmdX - EndCentreX(Wheels[C].CmdX)) <= ExecCaughtUpCm;
			}
			bSettled = bSettled && StanceLiftsDone();
			const bool bLegsFollow = bSettled;
			bool	   bSeatAway = false;
			// And the seat where the plan's end has it (back aft) -- the finish
			// stance's, with one --, measured there: handed back while it is still
			// on its way, the drive mode's stance change (the front corners up) and
			// the seat's own move met and rocked the robot.
			if (bSettled && In.Model.Seat.Shifts())
			{
				// (Finishing in place, Here is the finish's pose: the seat's end.)
				const double SeatEnd = In.Finish.bValid && In.Finish.bHasSeatX
					? FMath::Clamp(In.Finish.SeatX, In.Model.Seat.XRange.X, In.Model.Seat.XRange.Y)
					: (bFinishInPlace ? Here.SeatX : (Plan.bSeatPlanned ? Plan.SeatEndX : Between(S).SeatX));
				const bool	 bSeatThere = FMath::Abs(SeatCmdX - SeatEnd) <= SeatSettleCm
					&& (!Measure.Seat.bValid || FMath::Abs(Measure.Seat.Pivot.X - SeatEnd) <= SeatSettleCm);
				if (!bSeatThere)
				{
					bSettled = false;
					bSeatAway = true;
					if (!bLoggedSeatWait)
					{
						bLoggedSeatWait = true;
						Log(FString::Printf(TEXT("settled but the seat is at %+.1f cm (sent %+.1f) on its way to %+.1f: %s until it is there"),
							Measure.Seat.bValid ? Measure.Seat.Pivot.X : SeatCmdX, SeatCmdX, SeatEnd, Waiting));
					}
				}
			}
			// And the base back at the plan's attitude (level by SEnd): the legs
			// carry it round behind the plan, most of all at the end of a tilted
			// plan's easing out. Rolling on in Settle until it is, for a while
			// (finishing in place, waiting where it stands).
			if (SettledAt < 0.0)
			{
				SettledAt = Elapsed;
			}
			const FPlanAt End = bFinishInPlace ? Here : Between(S);
			const bool	  bBaseBack = FMath::Abs(Measure.AttitudeDeg.X - End.Pitch) <= DoneAttitudeToleranceDeg
				&& FMath::Abs(Measure.AttitudeDeg.Y - End.Roll) <= DoneAttitudeToleranceDeg;
			if (bSettled && !bBaseBack && Elapsed - SettledAt < DoneAttitudeWaitSeconds)
			{
				bSettled = false;
				if (!bLoggedBaseWait)
				{
					bLoggedBaseWait = true;
					Log(FString::Printf(TEXT("settled, the base %+.2f / %+.2f deg off the plan's attitude: %s until it is within %.2f"),
						Measure.AttitudeDeg.X - End.Pitch, Measure.AttitudeDeg.Y - End.Roll, Waiting, DoneAttitudeToleranceDeg));
				}
			}
			// Finishing in place, the wait over (above): done as it stands, saying
			// what was not there.
			if (!bSettled && bFinishInPlace && bFinishWaitOver)
			{
				TArray<FString> Short;
				if (!bFinishThere)
				{
					Short.Add(FString::Printf(TEXT("the chassis %+.2f cm off where it was headed, or a support leg's command off its target, by more than "
												   "SettleTolerance %.2f, or a centre wheel not home"),
						BCmd - BaseTo, T.SettleTolerance));
				}
				if (!bLegsFollow)
				{
					Short.Add(TEXT("a leg not on its command"));
				}
				if (bSeatAway)
				{
					Short.Add(FString::Printf(TEXT("the seat at %+.1f cm (sent %+.1f) short of %+.1f"), Measure.Seat.bValid ? Measure.Seat.Pivot.X : SeatCmdX,
						SeatCmdX, Here.SeatX));
				}
				if (Short.Num() == 0)
				{
					Short.Add(FString::Printf(TEXT("the base %+.2f / %+.2f deg off the end's attitude"), Measure.AttitudeDeg.X - End.Pitch,
						Measure.AttitudeDeg.Y - End.Roll));
				}
				Log(FString::Printf(TEXT("finishing in place: %.1f s after the robot came to rest (%.1f s allowed), not all there -- %s: done as it "
										 "stands"),
					Elapsed - FinishSentAt, FinishWaitFor, *FString::Join(Short, TEXT("; "))));
				bSettled = true;
			}
			if (bSettled)
			{
				Phase = EExecPhase::Done;
				Log(bLoggedBaseWait ? FString::Printf(TEXT("done%s (the base %+.2f / %+.2f deg off the plan's attitude, %.2f s past the end)"),
										  bFinishInPlace ? TEXT(" in place") : TEXT(""), Measure.AttitudeDeg.X - End.Pitch, Measure.AttitudeDeg.Y - End.Roll,
										  Elapsed - SettledAt)
									: FString(bFinishInPlace ? TEXT("done in place") : TEXT("done")));
			}
		}

		Status = ExecPhaseName(Phase);
		if (bOperatorPaused)
		{
			Status += TEXT(", paused: the rider's stick is not held forward");
		}
		else if (bFinishInPlace && Phase != EExecPhase::Done)
		{
			Status += TEXT(", finishing in place: the legs and the seat to the plan's end pose where the robot stands");
		}
		if (Phase == EExecPhase::Hold)
		{
			if (bMarginHold)
			{
				Status += FString::Printf(TEXT(": the robot measured %.2f cm inside its wheels (MinLiveStabilityMarginCm %.1f)"), LiveMarginCm,
					T.MinLiveStabilityMarginCm);
			}
			else if (bSwingStop && Wheels.IsValidIndex(SwingLeg))
			{
				Status += FString::Printf(TEXT(": '%s' (clear) %.2f cm over the terrain inside its window"), *In.Legs[SwingLeg].Name.ToString(), SwingGap);
			}
			else
			{
				for (int32 i = 0; i < N; ++i)
				{
					if (Wheels[i].bBlocked)
					{
						Status += FString::Printf(TEXT(": '%s' %s"), *In.Legs[i].Name.ToString(), *Wheels[i].BlockedWhy);
						break;
					}
				}
			}
		}
	}

	void FExecutor::TickHalted(const FExecMeasure& Measure, FLevelState& Level, FExecCommand& Out, double Dt, bool bWheelsMeasured)
	{
		const int32				N = Wheels.Num();
		const FRammsCurbTuning& T = In.Tuning;
		const double			LegSpeed = FMath::Max(1.0, static_cast<double>(T.LegSpeed));
		const double			LegAccel = FMath::Max(1.0, static_cast<double>(T.LegAcceleration));
		S = FVector2D::DotProduct(Measure.OriginXY - Plan.Origin, Plan.Heading);
		VHat = Measure.bSpeedValid ? FMath::Max(0.0, Measure.SpeedCmS) : VCmd;
		const FVector2D Bias = Level.GetBias();
		if (!bWheelsMeasured)
		{
			MeasureWheels(Measure, Bias, Dt);
		}
		Phase = EExecPhase::Halted;
		// (Halted, nothing walks: the walks' commands begin again from rest.)
		for (FExecWheel& W : Wheels)
		{
			W.CmdVx = 0.0;
			W.bWalkToWas = false;
		}
		if (!bHaltSetUp)
		{
			// Once: where the legs go while the robot stops. Every leg keeps the
			// target it had; a wheel that found no ground goes back up clear; with
			// bPlantOnHold, every wheel off the ground over a surface -- not inside
			// its window -- is set down on it, where the robot then stands.
			bHaltSetUp = true;
			const FPlanAt Here = Between(S);
			for (int32 i = 0; i < N; ++i)
			{
				FExecWheel&		W = Wheels[i];
				const FExecLeg& L = Measure.Legs[i];
				const double	X = M->IsCentre(i) ? W.CmdX : L.XZ.X;
				// (Halting, every target is over the chassis as it stands.)
				W.TargetRiseCm = 0.0;
				// A landing is set down just to touch; one held where it met the
				// ground presses no further.
				W.HaltPressCm = FMath::Min(M->Preload(i), PlantProbeCm);
				if (W.bRelift)
				{
					W.TargetZ = ClampToReach(i, X, SwingTarget(i, Measure, Here, W.ZTop + SwingRaise));
					SetState(i, ERammsCurbWheelState::Clear, TEXT("no ground where it was to land: lifted clear again"));
				}
				else if (W.State == ERammsCurbWheelState::Loading)
				{
					// Down, taking its load: it presses its preload in from where its
					// leg stands, no further -- its target was reckoned on the plane
					// and its bias, and a surface higher than they have it would have
					// the leg jack the robot up on it.
					W.TargetZ = FMath::Max(W.TargetZ, ClampToReach(i, X, L.XZ.Y - M->Preload(i)));
				}
			}
			if (T.bPlantOnHold)
			{
				uint32 Over = 0;
				for (int32 i = 0; i < N; ++i)
				{
					const FExecWheel& W = Wheels[i];
					const FWheelPlan& P = Plan.Wheels[i];
					const bool		  bUp = W.State == ERammsCurbWheelState::Lifting || W.State == ERammsCurbWheelState::Clear
						|| (W.State == ERammsCurbWheelState::Held && !W.bLower);
					Over |= bUp && !W.bRelift && (W.PastEdgeCm < P.DUp || W.PastEdgeCm > P.DDown) ? 1u << i : 0u;
				}
				if (Over != 0)
				{
					const double Margin = MarginWithout(Measure, 0, Over);
					if (Margin >= T.MinLiveStabilityMarginCm)
					{
						for (int32 i = 0; i < N; ++i)
						{
							if ((Over >> i) & 1u)
							{
								FExecWheel& W = Wheels[i];
								W.Plane = W.PastEdgeCm > Plan.Wheels[i].DDown ? 1 : 0;
								const double X = M->IsCentre(i) ? W.CmdX : Measure.Legs[i].XZ.X;
								W.TargetZ = ClampToReach(i, X, PlantingTarget(i, Measure, 0.0, Bias, M->Preload(i)));
								// Set down to stand on: its whole preload in.
								W.HaltPressCm = M->Preload(i);
								SetState(i, ERammsCurbWheelState::Planting,
									FString::Printf(TEXT("set down on hold over the %s surface (the robot then %.2f cm inside its wheels)"),
										W.Plane == 1 ? TEXT("far") : TEXT("near"), Margin));
							}
						}
					}
					else
					{
						Log(FString::Printf(TEXT("not set down on hold: with them down the robot would stand %.2f cm inside its wheels "
												 "(MinLiveStabilityMarginCm %.1f)"),
							Margin, T.MinLiveStabilityMarginCm));
					}
				}
			}
		}
		for (int32 i = 0; i < N; ++i)
		{
			FExecWheel&		W = Wheels[i];
			const FExecLeg& L = Measure.Legs[i];
			const double	X = M->IsCentre(i) ? W.CmdX : L.XZ.X;
			// A wheel being set down keeps going to its target only until it meets
			// the ground: on its surface; its leg stopped above where the servo
			// lag model has it, whatever the height (the lip, something lying
			// there) -- but not in the first two servo lags after it was turned
			// back down from a lift, while it still lags its model; or pressing
			// the robot up (FPressWatch; ticked only on the halt's own ticks, not
			// the one the main loop has already watched). Or its landing faulted,
			// which is where it met something. From there it is held HaltPressCm
			// in: its target, reckoned on the plane and its bias, may lie well
			// under a surface higher than they have it, and a leg sent on down to
			// it would jack its corner of the robot up. Until then its target
			// follows the surface under it.
			if (W.State == ERammsCurbWheelState::Planting && !W.bRelift && !W.bHaltHeld)
			{
				const bool bLegStopped = W.MeasVz > -StallSpeedCmS;
				const bool bTurning = Elapsed - W.Since < 2.0 * T.ServoLagSeconds;
				const bool bStalled = !bTurning && bLegStopped && L.XZ.Y - L.LagZ >= StallCm && W.CmdZ < L.XZ.Y;
				const bool bPressing = !bWheelsMeasured && W.Press.Tick(L.WheelWorld.Z, L.XZ.Y, Dt);
				if (W.bLandFault || W.BottomCm <= TouchCm || bStalled || bPressing)
				{
					W.bHaltHeld = true;
					W.HaltHeldAtZ = L.XZ.Y;
					W.CmdZ = W.TargetZ = ClampToReach(i, X, FMath::Max(W.CmdZ, L.XZ.Y - W.HaltPressCm));
					W.CmdVz = 0.0;
					Log(FString::Printf(TEXT("%-12s held where it met the ground (%s), its bottom %+.2f cm, %.1f cm in"), *In.Legs[i].Name.ToString(),
						W.bLandFault				? TEXT("its landing faulted")
							: W.BottomCm <= TouchCm ? TEXT("on its surface")
							: bPressing				? TEXT("pressing on the ground")
													: TEXT("its leg stopped"),
						W.BottomCm, W.HaltPressCm));
				}
				else
				{
					// On its way down: to the surface under it as the chassis now
					// stands (it may settle as it brakes), HaltPressCm in -- as the
					// landing's target follows it while crossing.
					W.TargetZ = ClampToReach(i, X, PlantingTarget(i, Measure, 0.0, Bias, W.HaltPressCm));
				}
			}
			const bool	 bSettingDown = W.State == ERammsCurbWheelState::Planting && !W.bHaltHeld;
			const double Speed = bSettingDown ? FMath::Min(LegSpeed, TouchdownSpeedCap(W.CmdZ - (W.TargetZ + W.HaltPressCm), T)) : LegSpeed;
			TrackTrapezoid(W.CmdZ, W.CmdVz, W.TargetZ, Speed, LegAccel, Dt);
			W.CmdZ = ClampToReach(i, X, W.CmdZ);
			Out.LegZ[i] = W.CmdZ;
			Out.LegX[i] = W.CmdX;
		}
		UpdateLoadCaps(Measure, Out, Dt);
		// The seat holds where it is -- eased to rest (ShiftAccelCmS2, where it
		// has an easing) from the rate its command had: stopped in one tick, a
		// seat on the move was halted with the rider's mass on it just as the
		// base braked.
		if (bSeatCmd && In.Model.Seat.Shifts() && In.Model.Seat.ShiftAccelCmS2 > 0.0 && Dt > 0.0)
		{
			const FModelSeat& Seat = In.Model.Seat;
			SeatCmdRate = StepTowards(SeatCmdRate, 0.0, Seat.ShiftAccelCmS2 * Dt);
			SeatCmdX = FMath::Clamp(SeatCmdX + SeatCmdRate * Dt, Seat.XRange.X, Seat.XRange.Y);
		}
		else
		{
			SeatCmdRate = 0.0;
		}
		Out.SeatX = bSeatCmd ? SeatCmdX : (Measure.Seat.bValid ? Measure.Seat.Pivot.X : In.Model.Seat.ZeroPivot.X);
		// Every leg on its target: its command there, and the leg where it was
		// sent -- or short of it by up to its preload on the ground, or stopped
		// short (a leg stalled against something gets no further). A wheel still
		// being set down is there only once its leg has stopped (at its target
		// in the air; one that meets the ground on the way is held there first,
		// above).
		bLegsHome = true;
		for (int32 i = 0; i < N && bLegsHome; ++i)
		{
			const FExecWheel& W = Wheels[i];
			const FExecLeg&	  L = Measure.Legs[i];
			const bool		  bStill = FMath::Abs(W.MeasVz) < StallSpeedCmS;
			const bool		  bLanding = W.State == ERammsCurbWheelState::Planting && !W.bHaltHeld;
			const double	  Short = IsSupport(i) || W.bHaltHeld ? M->Preload(i) : 0.0;
			const bool		  bThere = bLanding ? bStill && FMath::Abs(L.XZ.Y - W.CmdZ) <= T.SettleTolerance
												: FMath::Abs(L.XZ.Y - W.CmdZ) <= T.SettleTolerance + Short || bStill;
			bLegsHome = FMath::Abs(W.CmdZ - W.TargetZ) <= ExecCaughtUpCm && bThere
				&& (!M->IsCentre(i) || FMath::Abs(L.XZ.X - W.CmdX) <= T.SettleTolerance);
		}
		// Braked to rest at HaltDecel, never over the hard braking caps (twice
		// Deceleration down to one the command is over by more than
		// EmergencyOverCmS) -- and, halted (the terrain perhaps not as planned),
		// no wheel on the near side short of its window goes into it, lifted or
		// not: each braked short of its window.
		int32		 BrakingLeg = INDEX_NONE;
		double		 Braking = BrakingCap(Measure, BrakingLeg);
		const double Cos = FMath::Max(0.1, M->NormalShare());
		for (int32 i = 0; i < N; ++i)
		{
			const FExecWheel& W = Wheels[i];
			const FWheelPlan& P = Plan.Wheels[i];
			if (W.Plane != 0 || W.PastEdgeCm >= P.DUp)
			{
				continue;
			}
			const double Cap = BrakingSpeed(LagBrakingDistance(static_cast<float>((P.DUp - W.PastEdgeCm) / Cos), static_cast<float>(VHat), DriveLagSeconds),
				T.Deceleration);
			if (Cap < Braking)
			{
				Braking = Cap;
				BrakingLeg = i;
			}
		}
		// (Over a cap, at twice Deceleration -- not clamped to it: a halt never
		// brakes harder than that.)
		const double Decel = VCmd > Braking ? FMath::Max(HaltDecel, 2.0 * T.Deceleration) : HaltDecel;
		VCmd = FMath::Max(0.0, VCmd - Decel * Dt);
		Out.DriveSpeed = VCmd;
		Diag.Braking = Braking;
		Diag.BrakingLeg = BrakingLeg;
		Diag.Target = 0.0;
		Diag.Command = VCmd;
		LiveMarginCm = MarginWithout(Measure, 0);
		Diag.LiveMarginCm = LiveMarginCm;
		// Stopped once at rest with every leg on its target: a halt that ended
		// as the chassis came to rest would leave a leg still on its way -- a
		// wheel being set down on hold in the air -- where it then was.
		const bool bAtRest = VCmd <= 1e-6 && (!Measure.bSpeedValid || FMath::Abs(Measure.SpeedCmS) < StopSpeedCmS);
		if (!bStopped && AtRest.Tick(bAtRest && bLegsHome, Dt, MinStopSeconds))
		{
			bStopped = true;
			Log(FString::Printf(TEXT("halted at rest (%.1f cm/s measured), every leg on its target"), Measure.bSpeedValid ? Measure.SpeedCmS : 0.0));
		}
	}

	ERunaway RunawayStep(double& FollowedCmS, double& Seconds, double CommandCmS, double MeasuredCmS, bool bAheadArmed, bool bBackArmed, double Dt)
	{
		const double Step = FMath::Max(0.0, Dt);
		FollowedCmS += (CommandCmS - FollowedCmS) * FMath::Clamp(Step / RunawayLagSeconds, 0.0, 1.0);
		const bool bAhead = bAheadArmed && MeasuredCmS - FollowedCmS > RunawayCmS;
		const bool bBack = bBackArmed && MeasuredCmS < -RollBackCmS;
		Seconds = bAhead || bBack ? Seconds + Step : 0.0;
		if (Seconds > RunawaySeconds)
		{
			return bBack ? ERunaway::Back : ERunaway::Ahead;
		}
		return ERunaway::None;
	}

	// --- the closed-loop dry run ------------------------------------------------------------

	double SeatServeMove(double X, const FVector2D& Range, double Floor, double Now, TFunctionRef<double(double)> MarginAt)
	{
		// (Probed as far as its reach leaves: within a probe of an end of it,
		// that end is still somewhere to go.)
		const double ProbeCm = 1.0;
		const double ForeCm = FMath::Min(ProbeCm, Range.Y - X);
		const double AftCm = FMath::Min(ProbeCm, X - Range.X);
		const double Fore = ForeCm > 1e-3 ? MarginAt(ForeCm) : -1e9;
		const double Aft = AftCm > 1e-3 ? MarginAt(-AftCm) : -1e9;
		const double Dir = Fore > Now + 1e-3 * ForeCm && Fore >= Aft ? 1.0 : (Aft > Now + 1e-3 * AftCm ? -1.0 : 0.0);
		if (Dir == 0.0)
		{
			return 0.0;
		}
		// The least move that way that reaches the floor, or the best there
		// is, up to the end of its reach.
		const double Room = Dir > 0.0 ? Range.Y - X : X - Range.X;
		double		 Best = Now, BestAt = 0.0;
		for (double D = FMath::Min(ProbeCm, Room);; D = FMath::Min(D + ProbeCm, Room))
		{
			const double Mg = MarginAt(Dir * D);
			if (Mg > Best + 1e-6)
			{
				Best = Mg;
				BestAt = D;
			}
			if (Mg >= Floor || D >= Room - 1e-6)
			{
				break;
			}
		}
		return Dir * BestAt;
	}

	double SeatRestAt(double X, double Rate, double Accel, double Dt)
	{
		if (Accel <= 0.0 || Dt <= 0.0)
		{
			return X;
		}
		// A tick slower, and from there its stopping distance -- or, in the last
		// ticks, where that is under one tick's travel, the tick's travel itself:
		// the easing lands on a target it would pass within the tick, and landed
		// on the stopping distance alone it shed its last speed half as fast
		// again as Accel.
		const double Slower = FMath::Max(0.0, FMath::Abs(Rate) - Accel * Dt);
		return X + FMath::Sign(Rate) * Slower * FMath::Max(Slower / (2.0 * Accel), Dt);
	}

	/** The dry run's robot stands on a wheel the executor has for down while it is no further (cm) over the ground than this: what a leg
	 *  gives as it takes its load up, and gives up. One taken for down higher than that holds nothing up. */
	static constexpr double CarryWithinCm = 0.6;

	FExecDryRunResult ExecDryRun(const FPlannerInput& In, const FCurbSchedule& Plan, const FExecDryRunOptions& Options)
	{
		FExecDryRunResult Out;
		if (!Plan.IsValid() || Plan.Wheels.Num() != In.Legs.Num())
		{
			Out.Notes.Add(TEXT("no plan to run"));
			return Out;
		}
		// The world as it is: the plan's terrain, each surface offset as asked,
		// and a ridge on it. The robot stands and rolls on this one (MT); the
		// executor plans and acts on the plan's.
		FPlannerInput InTrue = In;
		InTrue.Terrain.Near.Origin.Z += Options.TrueOffsetCm.X;
		InTrue.Terrain.Far.Origin.Z += Options.TrueOffsetCm.Y;
		InTrue.Terrain.EdgePoint.Z += Options.TrueOffsetCm.X;
		InTrue.Terrain.StepHeightCm += static_cast<float>(Options.TrueOffsetCm.Y - Options.TrueOffsetCm.X);
		const FRammsCurbTerrain& TrueT = InTrue.Terrain;
		const FPlanModel		 M(InTrue);
		const FRammsCurbTuning&	 T = In.Tuning;
		const int32				 N = In.Legs.Num();
		const double			 Dt = FMath::Max(1e-4, Options.Dt);
		const double			 Tau = FMath::Max(1e-3, T.ServoLagSeconds * Options.LagScale);
		const double			 Floor = FMath::Clamp(static_cast<double>(T.MinSpeedFraction), 0.0, 1.0) * T.DriveSpeed;
		auto					 Note = [&](const FString& S) {
			if (Out.Notes.Num() < 12)
			{
				Out.Notes.Add(S);
			}
		};
		// The ridge across the far surface: its height where it is, and how much
		// it lifts a wheel whose centre is over XY (its rim meeting the ridge's
		// near or far side, or its top under the wheel's bottom).
		const bool bRidge = Options.RidgeHeightCm != 0.0 && Options.RidgeWidthCm > 0.0;
		auto	   RidgeAt = [&](const FVector2D& XY) {
			  const double D = TrueT.DistancePastEdge(XY);
			  return bRidge && D >= Options.RidgePastEdgeCm && D <= Options.RidgePastEdgeCm + Options.RidgeWidthCm ? Options.RidgeHeightCm : 0.0;
		};
		auto RidgeLift = [&](int32 i, const FVector2D& XY) {
			if (!bRidge)
			{
				return 0.0;
			}
			const double R = M.Radius(i);
			const double C = FMath::Max(0.1, FMath::Abs(FVector2D::DotProduct(M.RollDirection(i), TrueT.EdgeNormal)));
			const double D = TrueT.DistancePastEdge(XY);
			const double ULo = (Options.RidgePastEdgeCm - D) / C;
			const double UHi = (Options.RidgePastEdgeCm + Options.RidgeWidthCm - D) / C;
			const double U = FMath::Clamp(0.0, FMath::Min(ULo, UHi), FMath::Max(ULo, UHi));
			if (FMath::Abs(U) >= R)
			{
				return 0.0;
			}
			return FMath::Max(0.0, Options.RidgeHeightCm - (R - FMath::Sqrt(R * R - U * U)));
		};
		auto SurfaceTrue = [&](const FVector2D& XY) {
			return (TrueT.DistancePastEdge(XY) >= 0.0 ? TrueT.Far : TrueT.Near).HeightAt(XY) + RidgeAt(XY);
		};

		// The robot: each leg's height and a 5-bar's fore/aft as they follow their
		// commands, the chassis' travel, speed, height and attitude.
		TArray<FVector2D> Leg; // x, z (chassis frame)
		TArray<double>	  LagZ;
		TArray<double>	  Shown; // the leg height measured: held up by the ground
		Leg.SetNum(N);
		LagZ.SetNum(N);
		Shown.SetNum(N);
		// (The centre walks' commands from tick to tick, for how hard their rates change.)
		TArray<int32>  WalkSeen;
		TArray<double> WalkCmdWas, WalkRateWas;
		WalkSeen.Init(0, N);
		WalkCmdWas.Init(0.0, N);
		WalkRateWas.Init(0.0, N);
		TArray<double> FalseLoadFor; // (FExecDryRunOptions::FalseLoadN)
		FalseLoadFor.Init(0.0, N);
		// (...and the span of fore/aft the plan's walk has for each side.)
		FVector2D WalkSpan[2] = { FVector2D(TNumericLimits<double>::Max(), -TNumericLimits<double>::Max()), FVector2D(TNumericLimits<double>::Max(), -TNumericLimits<double>::Max()) };
		for (const FScheduleSample& Sm : Plan.Samples)
		{
			for (int32 Side = 0; Side < 2; ++Side)
			{
				WalkSpan[Side].X = FMath::Min(WalkSpan[Side].X, Sm.X[Side]);
				WalkSpan[Side].Y = FMath::Max(WalkSpan[Side].Y, Sm.X[Side]);
			}
		}
		for (int32 i = 0; i < N; ++i)
		{
			Leg[i] = In.Legs[i].Measured;
			LagZ[i] = Leg[i].Y;
			// (Settled off its held command: the leg itself there, as measured.)
			Leg[i].Y += Options.BeginOffCm;
			Shown[i] = Leg[i].Y;
		}
		const TArray<double> HeldZ = LagZ;
		bool				 bFirstTick = true;
		double				 Travel = Options.StartTravelCm, Speed = FMath::Max(0.0, In.EntrySpeedCmS), Time = 0.0;
		double				 OriginZ = In.OriginZ + Options.TrueOffsetCm.X;
		FVector2D			 Attitude = In.AttitudeDeg;
		const FVector2D		 H = In.Heading.GetSafeNormal();
		auto				 FrameOf = [&](double Z, const FVector2D& Att) {
			return ChassisFrameFrom(FVector(H.X, H.Y, 0.0), FMath::DegreesToRadians(Att.X), FMath::DegreesToRadians(Att.Y),
								FVector(In.Origin.X + H.X * Travel, In.Origin.Y + H.Y * Travel, Z), FVector::ZeroVector);
		};
		auto WheelAt = [&](const FChassisFrame& F, int32 i, double Z) {
			const double X = M.IsCentre(i) ? Leg[i].X : M.CornerX(i, Z);
			return F.ToWorld(FVector(X, M.LegY(i), Z));
		};
		auto		 WheelWorld = [&](const FChassisFrame& F, int32 i) { return WheelAt(F, i, Leg[i].Y); };
		FExecutor	 E;
		FLevelState	 Level;
		FExecMeasure Meas;
		// A seat that shifts follows its command a servo lag behind, from where
		// the plan starts it, and is measured there.
		const bool bSeat = In.Model.Seat.Shifts();
		double	   SeatSimX = bSeat && Plan.Samples.Num() > 0 ? Plan.Samples[0].SeatX + Options.SeatStartOffCm : 0.0;
		double	   SeatFirstCmdX = SeatSimX;
		auto	   MeasureNow = [&]() {
			  Meas.OriginXY = In.Origin + H * Travel;
			  Meas.OriginZ = OriginZ;
			  Meas.Forward = H;
			  Meas.Frame = FrameOf(OriginZ, Attitude);
			  // A kick: the attitude measured off from what the base does.
			  Meas.AttitudeDeg = Attitude + (Options.KickAtSeconds >= 0.0 && Time >= Options.KickAtSeconds ? Options.KickDeg : FVector2D::ZeroVector);
			  Meas.SpeedCmS = Speed;
			  Meas.bSpeedValid = true;
			  Meas.Seat.bValid = bSeat;
			  Meas.Seat.Pivot = FVector2D(SeatSimX, In.Model.Seat.HeightCm);
			  Meas.Seat.PitchRad = FMath::DegreesToRadians(Options.SeatPitchOffDeg);
			  Meas.bSeatToHeight = bSeat && Time < Options.SeatToHeightSeconds;
			  Meas.Legs.SetNum(N);
			  Meas.Probes.Reset();
			  for (int32 i = 0; i < N; ++i)
			  {
				  FExecLeg& L = Meas.Legs[i];
				  L.WheelWorld = WheelAt(Meas.Frame, i, Shown[i]);
				  L.XZ = FVector2D(M.IsCentre(i) ? Leg[i].X : M.CornerX(i, Shown[i]), Shown[i]);
				  L.LagZ = LagZ[i];
				  L.bValid = true;
				  L.bLoad = Options.LoadNPerCm > 0.0;
				  L.LoadN = Options.LoadNPerCm * FMath::Max(0.0, Shown[i] - LagZ[i]);
				  if (Options.FalseLoadN != 0.0 && E.GetWheels().Num() == N && E.GetWheels()[i].State == ERammsCurbWheelState::Planting
					  && (Options.bFalseLoadHigh || E.GetWheels()[i].BottomCm <= T.LandingToleranceCm + TerrainToleranceCm))
				  {
					  FalseLoadFor[i] += Dt;
					  L.LoadN = FalseLoadFor[i] <= Options.FalseLoadSeconds ? Options.FalseLoadN : L.LoadN;
				  }
				  if (M.IsCentre(i))
				  {
					  L.HipTurnPerCmX = Options.CentreHipTurnPerCmX;
					  L.HipMaxAccel = Options.CentreHipMaxAccel;
				  }
				  // The terrain as it is, traced along the heading from the wheel's
				  // centre.
				  for (int32 k = 0; Options.bProbes && k < NumProbes; ++k)
				  {
					  if (!Options.bProbeAhead && FMath::Abs(ProbeAheadCm[k]) > 1e-6)
					  {
						  continue;
					  }
					  FTerrainProbe& P = Meas.Probes.AddDefaulted_GetRef();
					  P.Leg = i;
					  P.AheadCm = ProbeAheadCm[k];
					  P.XY = FVector2D(L.WheelWorld.X, L.WheelWorld.Y) + H * ProbeAheadCm[k];
					  P.Z = SurfaceTrue(P.XY);
					  P.bHit = true;
					  P.AboveZ = L.WheelWorld.Z + 40.0;
					  P.BelowZ = L.WheelWorld.Z - 60.0;
				  }
			  }
		};
		MeasureNow();
		FString Why;
		E.SetLoadCaps(Options.bLoadCaps);
		if (!E.Begin(In, Plan, Meas, Why))
		{
			Out.Notes.Add(Why);
			return Out;
		}
		bool   bMoved = Speed >= 5.0, bRisen = Speed >= Floor, bRising = !bRisen;
		double Peak = Speed, StopFor = 0.0;
		Out.MinSpeedCmS = TNumericLimits<double>::Max();
		TArray<double> StallFrom;
		double		   MostForwardX = -TNumericLimits<double>::Max();
		bool		   bStalledX = false;
		Out.MaxNearCarryPastEdgeCm.Init(-TNumericLimits<double>::Max(), N);
		// The base's attitude over the last 0.3 s (time, pitch, roll) while levelling in.
		TArray<FVector> TurnHistory;
		uint32			Carry = 0;
		StallFrom.Init(TNumericLimits<double>::Max(), N);
		FExecCommand									  Cmd;
		TArray<ERammsCurbWheelState, TInlineAllocator<8>> Was;
		for (int32 i = 0; i < N; ++i)
		{
			Was.Add(ERammsCurbWheelState::Planted);
		}
		double HaltedFrom = -1.0, LastCmd = Speed, StoppedFor = 0.0;
		// The rider's stick: when it was let go (s; < 0 not yet), and where (cm).
		double PausedFrom = -1.0, PausedAtS = 0.0;
		// Let go for good (FinishInPlaceAtTravelCm): when (s; < 0 not yet), and
		// when the executor took up finishing in place.
		double LetGoFrom = -1.0, InPlaceFrom = -1.0;
		// How long the hold under way has lasted (s; StepHoldSeconds).
		double HoldFor = 0.0;
		// A re-plan made, waiting ReplanDelaySeconds to be adopted (as one made off
		// the game thread does); after its adoption, until when its re-fitted
		// surfaces' biases are watched against where those truly lie.
		bool				  bPending = false;
		double				  PendingAt = 0.0, WatchBiasUntil = -1.0;
		FPlannerInput		  PendingIn;
		FCurbSchedule		  PendingPlan;
		FExecutor::FReplanAsk PendingAsk;
		FVector2D			  WatchRefit = FVector2D::ZeroVector;
		while (Time < Options.MaxSeconds)
		{
			Meas.Dt = Dt;
			if (((Options.HaltAtSeconds >= 0.0 && Time >= Options.HaltAtSeconds) || E.GetS() >= Options.HaltAtTravelCm) && !E.IsHalted())
			{
				E.Halt(TEXT("aborted (dry run)"));
			}
			if (PausedFrom < 0.0 && E.GetS() >= Options.PauseAtTravelCm)
			{
				PausedFrom = Time;
				PausedAtS = E.GetS();
			}
			// Let go for good, as the controller's stick has it then: paused until
			// the executor may finish in place, then finishing in place.
			if (LetGoFrom < 0.0 && E.GetS() >= Options.FinishInPlaceAtTravelCm)
			{
				LetGoFrom = Time;
				Out.LetGoAtCm = E.GetS();
			}
			if (LetGoFrom >= 0.0 && InPlaceFrom < 0.0 && Time - LetGoFrom >= Options.FinishInPlaceConfirmSeconds - 1e-9 && E.CanFinishInPlace()
				&& E.FinishInPlace(TEXT("the stick let go (dry run)")))
			{
				InPlaceFrom = Time;
				Out.InPlaceAtCm = E.GetS();
			}
			const bool bInPlace = InPlaceFrom >= 0.0;
			const bool bPauseAsked = PausedFrom >= 0.0 && Time < PausedFrom + Options.PauseSeconds;
			const bool bPaused = bPauseAsked || (LetGoFrom >= 0.0 && !bInPlace);
			// Finishing in place, the stick held forward again: the executor keeps
			// to the finish (SetOperator ignored).
			E.SetOperator(bInPlace ? 1.0 : Options.StickScale, bPaused);
			const bool bLevelInWas = E.HasLevelInBegun();
			// Halted and stopped, the controller ends the executor (the wheels
			// braked): from there the legs hold their last commands.
			if (E.IsHalted() && E.IsStopped())
			{
				Cmd.DriveSpeed = 0.0;
			}
			else
			{
				E.Tick(Meas, Level, Cmd);
				// How hard the centre walks' commands changed their rates, and how far
				// they stood off the plan's own walk (crossing; not the walk home).
				if (E.GetPhase() == EExecPhase::Cross && Cmd.LegX.Num() == N)
				{
					for (int32 i = 0; i < N; ++i)
					{
						if (!M.IsCentre(i))
						{
							continue;
						}
						const double Rate = WalkSeen[i] > 0 ? (Cmd.LegX[i] - WalkCmdWas[i]) / Dt : 0.0;
						if (WalkSeen[i] > 1)
						{
							Out.MaxCentreWalkAccelCmS2 = FMath::Max(Out.MaxCentreWalkAccelCmS2, FMath::Abs(Rate - WalkRateWas[i]) / Dt);
						}
						Out.MaxCentreWalkOffCm = FMath::Max(Out.MaxCentreWalkOffCm, FMath::Abs(Cmd.LegX[i] - E.PlanCentreX(M.Side(i))));
						Out.MaxCentreWalkPastCm = FMath::Max(Out.MaxCentreWalkPastCm, FMath::Max(Cmd.LegX[i] - WalkSpan[M.Side(i)].Y, WalkSpan[M.Side(i)].X - Cmd.LegX[i]));
						WalkCmdWas[i] = Cmd.LegX[i];
						WalkRateWas[i] = Rate;
						++WalkSeen[i];
					}
				}
				else
				{
					WalkSeen.Init(0, N);
				}
				// The hold's time as the controller counts it (it faults a hold
				// over HoldTimeoutSeconds; the dry run only reports the longest).
				HoldFor = StepHoldSeconds(E.GetPhase() == EExecPhase::Hold, bPaused, HoldFor, Dt);
				Out.MaxHoldSeconds = FMath::Max(Out.MaxHoldSeconds, HoldFor);
				if (Options.bLoadCaps && Cmd.LegLoadCapN.Num() == N)
				{
					// Each wheel's cap by its state; the shares the weight.
					const double CapFloor = static_cast<double>(CVarCurbLoadCapFloorN.GetValueOnAnyThread());
					const bool	 bAllLegCaps = CVarCurbLoadCapLegs.GetValueOnAnyThread() != 0;
					bool		 bAny = false, bSolved = false;
					double		 Sum = 0.0;
					for (int32 i = 0; i < N; ++i)
					{
						const FExecWheel& W = E.GetWheels()[i];
						const double	  Cap = Cmd.LegLoadCapN[i];
						bAny = bAny || Cap > 0.0;
						bSolved = bSolved || Cmd.LegLoadShareN[i] > 0.0;
						Sum += E.IsSupport(i) && !W.bOffSurface ? Cmd.LegLoadShareN[i] : 0.0;
						const bool bAir = W.State == ERammsCurbWheelState::Lifting || W.State == ERammsCurbWheelState::Clear || W.State == ERammsCurbWheelState::Held;
						const bool bCarrying = (W.State == ERammsCurbWheelState::Planted && !W.bCapReleased && bAllLegCaps)
							|| W.State == ERammsCurbWheelState::Loading || W.State == ERammsCurbWheelState::Planting;
						if ((bAir && Cap != 0.0) || (E.IsRunning() && bCarrying && !W.bStanceUp && Cap < CapFloor - 1e-6 && Cmd.LegLoadShareN.ContainsByPredicate([](double V) { return V > 0.0; })))
						{
							++Out.LoadCapRuleBreaks;
						}
					}
					Out.LoadCapTicks += bAny ? 1 : 0;
					if (bSolved && E.IsRunning())
					{
						Out.MaxShareSumErrN = FMath::Max(Out.MaxShareSumErrN, FMath::Abs(Sum - In.Model.MassKg * 9.80665));
					}
				}
				if (bPaused && !bLevelInWas && E.HasLevelInBegun())
				{
					++Out.BegunWhilePaused;
					Note(FString::Printf(TEXT("%.2f s: the level-in began with the stick let go"), Time));
				}
				if (!bLevelInWas && E.HasLevelInBegun() && Out.LevelInBegunSeconds < 0.0)
				{
					Out.LevelInBegunSeconds = Time;
				}
				// (The seat's fore/aft against its first command while it is on its way to the plan's height.)
				if (bFirstTick)
				{
					SeatFirstCmdX = Cmd.SeatX;
				}
				if (Meas.bSeatToHeight)
				{
					Out.SeatShiftedToHeightCm = FMath::Max(Out.SeatShiftedToHeightCm, FMath::Abs(Cmd.SeatX - SeatFirstCmdX));
				}
				if (bFirstTick)
				{
					bFirstTick = false;
					for (int32 i = 0; i < N && i < Cmd.LegZ.Num(); ++i)
					{
						Out.BeginLegJumpCm = FMath::Max(Out.BeginLegJumpCm, FMath::Abs(Cmd.LegZ[i] - HeldZ[i]));
					}
				}
			}
			Time += Dt;
			if (E.IsHalted() && HaltedFrom < 0.0)
			{
				HaltedFrom = Time;
				Out.bHalted = true;
				Out.bFaulted = E.HasFault();
				Out.FaultWhy = E.GetFaultWhy();
				Out.FaultAt = Time;
				if (Out.bFaulted)
				{
					Note(FString::Printf(TEXT("%.2f s: fault: %s"), Time, *Out.FaultWhy));
				}
			}
			if (HaltedFrom >= 0.0)
			{
				Out.HaltBrakingCmS2 = FMath::Max(Out.HaltBrakingCmS2, (LastCmd - Cmd.DriveSpeed) / Dt);
			}
			LastCmd = Cmd.DriveSpeed;
			// A re-plan the executor asks for before the crossing has begun, made
			// as the controller makes it: from the robot as it stands, on the
			// plan's terrain re-fitted by what the traces found.
			FExecutor::FReplanAsk Ask;
			if (Options.bReplan && !bPending && E.TakeReplanAsk(Ask))
			{
				FPlannerInput InNow = E.GetInput();
				InNow.Terrain.Near.Origin.Z += Ask.RefitCm.X;
				InNow.Terrain.Far.Origin.Z += Ask.RefitCm.Y;
				InNow.Terrain.EdgePoint.Z += Ask.RefitCm.X;
				InNow.Terrain.StepHeightCm += static_cast<float>(Ask.RefitCm.Y - Ask.RefitCm.X);
				InNow.Origin = In.Origin + H * Travel;
				InNow.OriginZ = OriginZ;
				InNow.AttitudeDeg = Attitude;
				InNow.EntrySpeedCmS = Speed;
				for (int32 i = 0; i < N; ++i)
				{
					InNow.Legs[i].Measured = Meas.Legs[i].XZ;
					InNow.Legs[i].bOffGround = E.GetWheels()[i].State == ERammsCurbWheelState::Held;
				}
				PendingPlan = PlanCrossing(InNow);
				PendingIn = MoveTemp(InNow);
				PendingAsk = Ask;
				PendingAt = Time;
				bPending = true;
			}
			if (bPending && Time >= PendingAt + Options.ReplanDelaySeconds - 1e-9)
			{
				bPending = false;
				FString Refused;
				if (PendingPlan.IsValid() && E.Adopt(PendingIn, PendingPlan, Refused))
				{
					Level.Refitted(PendingAsk.RefitCm);
					++Out.Replans;
					Out.ReplanWhy.Add(PendingAsk.Why);
					WatchRefit = PendingAsk.RefitCm;
					WatchBiasUntil = Time + 0.5;
				}
				else
				{
					Note(FString::Printf(TEXT("%.2f s: a re-plan (%s) not adopted: %s"), Time, *PendingAsk.Why,
						PendingPlan.IsValid() ? *Refused : *PendingPlan.Summary));
				}
			}
			// The re-fitted surfaces' biases, from the re-plan's adoption on: each
			// against where its surface truly lies off its new plane.
			if (Time <= WatchBiasUntil)
			{
				const FRammsCurbTerrain& Now = E.GetInput().Terrain;
				if (!FMath::IsNearlyZero(WatchRefit.X, 1e-3))
				{
					Out.ReplanBiasErrorCm = FMath::Max(Out.ReplanBiasErrorCm, FMath::Abs(Level.NearBias.Get() - (TrueT.Near.Origin.Z - Now.Near.Origin.Z)));
				}
				if (!FMath::IsNearlyZero(WatchRefit.Y, 1e-3))
				{
					Out.ReplanBiasErrorCm = FMath::Max(Out.ReplanBiasErrorCm, FMath::Abs(Level.FarBias.Get() - (TrueT.Far.Origin.Z - Now.Far.Origin.Z)));
				}
			}
			for (int32 i = 0; i < N; ++i)
			{
				const ERammsCurbWheelState St = E.GetWheels()[i].State;
				if (St == ERammsCurbWheelState::Lifting && Was[i] == ERammsCurbWheelState::Planted)
				{
					if (bPaused || bInPlace)
					{
						++Out.BegunWhilePaused;
						Note(FString::Printf(TEXT("%.2f s: '%s' lifted with the stick let go%s"), Time, *In.Legs[i].Name.ToString(),
							bInPlace ? TEXT(", finishing in place") : TEXT("")));
					}
					for (int32 j = 0; j < N; ++j)
					{
						if (((Plan.Wheels[i].MustBeDownMask >> j) & 1u) && !E.IsDownFor(j, i))
						{
							++Out.EarlyLifts;
							Note(FString::Printf(TEXT("%.2f s: '%s' lifted with '%s' %s"), Time, *In.Legs[i].Name.ToString(), *In.Legs[j].Name.ToString(),
								WheelStateName(E.GetWheels()[j].State)));
						}
					}
				}
				Was[i] = St;
			}
			// The legs follow, a lag behind; the controller's lag model the
			// nominal lag.
			for (int32 i = 0; i < N; ++i)
			{
				const ERammsCurbWheelState St = E.GetWheels()[i].State;
				const bool				   bSlow = ((Options.SlowPlantLegs >> i) & 1u) && E.GetWheels()[i].Plane == 1
					&& (St == ERammsCurbWheelState::Planting || St == ERammsCurbWheelState::Loading);
				const double LegTau = bSlow ? Tau * FMath::Max(1.0, Options.SlowPlantScale) : Tau;
				double		 Z = Leg[i].Y + (Cmd.LegZ[i] - Leg[i].Y) * FMath::Min(1.0, Dt / LegTau);
				if (i == Options.StallLeg)
				{
					if (StallFrom[i] == TNumericLimits<double>::Max() && E.GetWheels()[i].State == ERammsCurbWheelState::Lifting)
					{
						StallFrom[i] = Leg[i].Y;
					}
					if (StallFrom[i] < TNumericLimits<double>::Max())
					{
						Z = FMath::Min(Z, StallFrom[i] + Options.StallAtCm);
					}
				}
				Leg[i].Y = Z;
				if (M.IsCentre(i))
				{
					if (i == Options.StallXLeg && !bStalledX)
					{
						MostForwardX = FMath::Max(MostForwardX, Cmd.LegX[i]);
						bStalledX = Cmd.LegX[i] < MostForwardX - Options.StallXAfterCm;
						if (bStalledX)
						{
							Note(FString::Printf(TEXT("%.2f s: '%s' fore/aft stalled at %+.2f cm"), Time, *In.Legs[i].Name.ToString(), Leg[i].X));
						}
					}
					if (i != Options.StallXLeg || !bStalledX)
					{
						Leg[i].X += (Cmd.LegX[i] - Leg[i].X) * FMath::Min(1.0, Dt / Tau);
					}
				}
				LagZ[i] += (Cmd.LegZ[i] - LagZ[i]) * FMath::Min(1.0, Dt / FMath::Max(1e-3, static_cast<double>(T.ServoLagSeconds)));
			}
			if (bSeat)
			{
				SeatSimX += (Cmd.SeatX - SeatSimX) * FMath::Min(1.0, Dt / FMath::Max(1e-3, static_cast<double>(T.ServoLagSeconds)));
			}
			Speed += (Cmd.DriveSpeed - Speed) * FMath::Min(1.0, Dt / FMath::Max(1e-3, Options.DriveLag));
			Travel += Speed * Dt;
			// The chassis on its support legs: a rigid base fitted by least squares
			// to where each support leg puts it (B + x tan(pitch) + y tan(roll) =
			// the contact's centre height less the leg's height), on the terrain as
			// it is (a ridge under a wheel holds it up).
			{
				// Every wheel the executor has carrying, and any other whose bottom is
				// on (or in) its surface -- a wheel being lifted still carries until it
				// leaves the ground, one being set down from when it touches.
				const FChassisFrame F0 = FrameOf(OriginZ, Attitude);
				auto				NeedAt = [&](int32 i, const FVector& W, const FVector2D& Att) {
					   const FVector2D XY(W.X, W.Y);
					   const bool	   bFar = E.IsSupport(i) ? E.GetWheels()[i].Plane == 1 : TrueT.DistancePastEdge(XY) >= 0.0;
					   return M.ContactCentreZ(i, XY, bFar, Att.X, Att.Y) + RidgeLift(i, XY);
				};
				Carry = 0;
				for (int32 i = 0; i < N; ++i)
				{
					const FVector W = WheelWorld(F0, i);
					// (A wheel the executor has for down carries where it is down, within what a leg gives as it takes up its
					// load: one taken for down in the air holds nothing up.)
					Carry |= (W.Z <= NeedAt(i, W, Attitude) + (E.IsSupport(i) ? CarryWithinCm : 1e-3) ? 1u : 0u) << i;
				}
				double Sx = 0, Sy = 0, Sxx = 0, Syy = 0, Sxy = 0, Sr = 0, Sxr = 0, Syr = 0;
				int32  n = 0;
				double SagCm = 0.0;
				for (int32 i = 0; i < N; ++i)
				{
					if (!((Carry >> i) & 1u))
					{
						continue;
					}
					SagCm += M.Preload(i);
					const FVector W = WheelWorld(F0, i);
					const double  Need = NeedAt(i, W, Attitude);
					const double  X = M.IsCentre(i) ? Leg[i].X : M.CornerX(i, Leg[i].Y);
					const double  Y = M.LegY(i);
					const double  R = Need - Leg[i].Y;
					Sx += X;
					Sy += Y;
					Sxx += X * X;
					Syy += Y * Y;
					Sxy += X * Y;
					Sr += R;
					Sxr += X * R;
					Syr += Y * R;
					++n;
				}
				SagCm = n > 0 ? SagCm / n : 0.0;
				if (n >= 3)
				{
					const double A11 = n, A12 = Sx, A13 = Sy, A22 = Sxx, A23 = Sxy, A33 = Syy;
					const double Det = A11 * (A22 * A33 - A23 * A23) - A12 * (A12 * A33 - A23 * A13) + A13 * (A12 * A23 - A22 * A13);
					if (FMath::Abs(Det) > 1e-9)
					{
						const double DetA = Sr * (A22 * A33 - A23 * A23) - A12 * (Sxr * A33 - A23 * Syr) + A13 * (Sxr * A23 - A22 * Syr);
						const double DetB = A11 * (Sxr * A33 - A23 * Syr) - Sr * (A12 * A33 - A23 * A13) + A13 * (A12 * Syr - Sxr * A13);
						const double DetC = A11 * (A22 * Syr - Sxr * A23) - A12 * (A12 * Syr - Sxr * A13) + Sr * (A12 * A23 - A22 * A13);
						// R = B + x sin(pitch) + y sin(roll): the frame's X and Y rise
						// with pitch (nose up) and roll (+Y up). The legs' servos sag
						// under the robot's weight, about as much as their mean preload
						// (a rigid fit alone would have the chassis ride that high).
						OriginZ = DetA / Det - SagCm;
						Attitude.X = FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(DetB / Det, -1.0, 1.0)));
						Attitude.Y = FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(DetC / Det, -1.0, 1.0)));
					}
				}
				// A carrying leg its servo presses into its surface is held on it: the
				// height measured is shorter than the servo's, its wheel on the
				// surface (as a real leg's encoder would read).
				const FChassisFrame F1 = FrameOf(OriginZ, Attitude);
				for (int32 i = 0; i < N; ++i)
				{
					Shown[i] = Leg[i].Y;
					if (!((Carry >> i) & 1u) || F1.Z.Z <= 0.1)
					{
						continue;
					}
					const FVector W = WheelWorld(F1, i);
					const double  Need = NeedAt(i, W, Attitude);
					if (W.Z < Need)
					{
						Shown[i] = Leg[i].Y + (Need - W.Z) / F1.Z.Z;
					}
				}
			}
			const double Incl = InclinationDeg(Attitude.X, Attitude.Y);
			Out.MaxInclinationDeg = FMath::Max(Out.MaxInclinationDeg, Incl);
			if (HaltedFrom >= 0.0)
			{
				Out.HaltedInclinationDeg = FMath::Max(Out.HaltedInclinationDeg, Incl);
			}
			// The base against the plan once levelled in (from the drive stance it
			// turns to the plan's attitude: MaxLevelInTurnDegS).
			if (E.GetPhase() != EExecPhase::Approach && E.GetPhase() != EExecPhase::Prepare && E.GetPhase() != EExecPhase::Halted)
			{
				Out.MaxTiltDeg = FMath::Max(Out.MaxTiltDeg, FMath::Max(FMath::Abs(Attitude.X - E.GetPlannedAttitude().X), FMath::Abs(Attitude.Y - E.GetPlannedAttitude().Y)));
			}
			// How fast the base turns while levelling in, over 0.3 s.
			if (E.GetPhase() == EExecPhase::Prepare)
			{
				TurnHistory.Add(FVector(Time, Attitude.X, Attitude.Y));
				while (TurnHistory.Num() > 1 && Time - TurnHistory[0].X > 0.3 + 1e-9)
				{
					TurnHistory.RemoveAt(0);
				}
				const double Span = Time - TurnHistory[0].X;
				if (Span >= 0.3 - 0.5 * Dt)
				{
					const double Turn = FVector2D(Attitude.X - TurnHistory[0].Y, Attitude.Y - TurnHistory[0].Z).Size();
					Out.MaxLevelInTurnDegS = FMath::Max(Out.MaxLevelInTurnDegS, Turn / Span);
				}
			}
			else
			{
				TurnHistory.Reset();
			}
			MeasureNow();
			// The checks, against the terrain as it is.
			for (int32 i = 0; i < N; ++i)
			{
				const FWheelPlan& P = Plan.Wheels[i];
				const FVector	  W = Meas.Legs[i].WheelWorld;
				const double	  D = TrueT.DistancePastEdge(FVector2D(W.X, W.Y));
				// On the ground on the near side: carrying, as the executor has it, or a
				// wheel it is lifting that still carries load.
				const bool bLoaded = E.GetWheels()[i].Plane == 0
					&& (E.IsSupport(i) || (E.GetWheels()[i].State == ERammsCurbWheelState::Lifting && ((Carry >> i) & 1u)));
				if (bLoaded)
				{
					Out.MaxNearCarryPastEdgeCm[i] = FMath::Max(Out.MaxNearCarryPastEdgeCm[i], D);
				}
				if (bLoaded && D > P.DUp + 1e-3 && D < P.DDown - 1e-3)
				{
					++Out.KeepOffViolations;
					Note(FString::Printf(TEXT("%.2f s: '%s' on the ground %.1f cm past the edge, inside %.1f..%.1f"), Time, *In.Legs[i].Name.ToString(), D,
						P.DUp, P.DDown));
				}
				if (!E.IsSupport(i) && D >= P.DUp && D <= P.DDown)
				{
					// Its rim against the terrain (no dilation, no clearance).
					const double Rim = FMath::Max(ClearanceHeight(TrueT, FVector2D(W.X, W.Y), M.RollDirection(i), M.Radius(i), M.TyreWidth(i), 0.0),
						D > 0.0 && bRidge ? M.ContactCentreZ(i, FVector2D(W.X, W.Y), true) + RidgeLift(i, FVector2D(W.X, W.Y)) : -TNumericLimits<double>::Max());
					const double Gap = W.Z - Rim;
					Out.MinSwingClearanceCm = FMath::Min(Out.MinSwingClearanceCm, Gap);
					if (Gap < 0.0)
					{
						++Out.IntoTerrain;
						Note(FString::Printf(TEXT("%.2f s: '%s' %.2f cm into the terrain, %.1f cm past the edge"), Time, *In.Legs[i].Name.ToString(), -Gap, D));
					}
				}
			}
			{
				TArray<FVector2D, TInlineAllocator<MaxPlanLegs>>	  XZ;
				TArray<FMeasuredWheel, TInlineAllocator<MaxPlanLegs>> Ws;
				for (int32 i = 0; i < N; ++i)
				{
					XZ.Add(Meas.Legs[i].XZ);
					FMeasuredWheel& W = Ws.AddDefaulted_GetRef();
					W.Centre = Meas.Legs[i].WheelWorld;
					W.bSupport = E.IsSupport(i) && ((Carry >> i) & 1u);
					W.Gradient = (E.GetWheels()[i].Plane == 1 ? TrueT.Far : TrueT.Near).Gradient;
				}
				const FPoseMargin R = MeasuredMargin(In.Model, Meas.Frame, XZ, Ws, Meas.Seat, H, MarginAccelOf(In), MarginDecelOf(In));
				if (R.Support >= 3)
				{
					Out.MinMarginCm = FMath::Min(Out.MinMarginCm, R.DynamicCm);
				}
				else if (R.Support > 0) // on two it has for down, or one: as far outside them as it is
				{
					Out.MinMarginCm = FMath::Min(Out.MinMarginCm, FMath::Min(0.0, R.DynamicCm));
				}
			}
			bMoved = bMoved || Speed >= 5.0;
			if (bRising)
			{
				Peak = FMath::Max(Peak, Speed);
				if (Speed >= Floor || Speed < Peak - 2.0)
				{
					bRising = false;
					bRisen = true;
				}
			}
			if (bPauseAsked)
			{
				Out.PausedTravelCm = FMath::Max(Out.PausedTravelCm, E.GetS() - PausedAtS);
				Out.PausedRestSeconds += FMath::Abs(Speed) < 0.5 ? Dt : 0.0;
			}
			if (bInPlace)
			{
				Out.InPlaceTravelCm = FMath::Max(Out.InPlaceTravelCm, E.GetS() - Out.InPlaceAtCm);
			}
			if (Out.CanFinishFromCm < 0.0 && E.CanFinishInPlace())
			{
				Out.CanFinishFromCm = E.GetS();
			}
			const bool bStopAhead = E.GetCounts().PlannedStops > 0 || Plan.PlannedStops > 0;
			if (bRisen && !bStopAhead && HaltedFrom < 0.0)
			{
				Out.MinSpeedCmS = FMath::Min(Out.MinSpeedCmS, Cmd.DriveSpeed);
			}
			if (bMoved && !bStopAhead && HaltedFrom < 0.0)
			{
				StopFor = Speed <= 2.0 ? StopFor + Dt : 0.0;
				if (StopFor >= 0.2 && StopFor - Dt < 0.2)
				{
					++Out.Stops;
				}
			}
			{
				const FExecDiag& Dg = E.GetDiag();
				if ((E.GetPhase() == EExecPhase::Cross || E.GetPhase() == EExecPhase::Hold) && Dg.TargetBy == EExecTerm::Deadline && HaltedFrom < 0.0)
				{
					Out.MaxDeadlineUnderPlanCmS = FMath::Max(Out.MaxDeadlineUnderPlanCmS, Dg.Plan - Dg.Target);
				}
				(E.GetPhase() == EExecPhase::Approach ? Out.PlanMarginTicksInApproach : Out.PlanMarginTicksAfterApproach) += Dg.bPlanMargin ? 1 : 0;
				const FScheduleSample* Here = Plan.SampleAt(E.GetS());
				if (E.GetPhase() == EExecPhase::Prepare && Here && Here->bApproach)
				{
					++Out.LevelInTicksAtApproachSamples;
					Out.PlanMarginTicksInLevelIn += Dg.bPlanMargin ? 1 : 0;
				}
			}
			if (Options.TraceEvery > 0 && (Out.Trace.Num() == 0 || FMath::RoundToInt(Time / Dt) % Options.TraceEvery == 0))
			{
				const FExecDiag& Dg = E.GetDiag();
				auto			 Cap = [](double V) { return V >= 1e6 ? FString(TEXT("-")) : FString::Printf(TEXT("%.1f"), V); };
				FString			 Line = FString::Printf(TEXT("t %5.2f s %6.1f v %5.1f cmd %5.1f [plan %s dead %s(%d) brake %s(%d) late %s track %s] %-7s att %+.2f/%+.2f off %+.2f m %.2f/%.2f x %+.1f/%+.1f (%+.1f/%+.1f) |"),
							 Time, E.GetS(), Speed, Cmd.DriveSpeed, *Cap(Dg.Plan), *Cap(Dg.Deadline), Dg.DeadlineLeg, *Cap(Dg.Braking), Dg.BrakingLeg,
							 *Cap(Dg.LateLevel), *Cap(Dg.Track), ExecPhaseName(E.GetPhase()), Attitude.X, Attitude.Y, Dg.ChassisOffCm, Dg.PlanMarginCm,
							 Dg.LiveMarginCm, Dg.LiveX.X, Dg.LiveX.Y, Dg.PlanX.X, Dg.PlanX.Y);
				for (int32 i = 0; i < N; ++i)
				{
					const FExecWheel&  W = E.GetWheels()[i];
					static const TCHAR Letters[] = TEXT("PLCDOH"); // planted, lifting, clear, down (planting), loading, held
					const int32		   St = static_cast<int32>(W.State);
					Line += FString::Printf(TEXT(" %c%+.1f/%+.1f/%+.1f"), St >= 0 && St < 6 ? Letters[St] : TEXT('?'), W.PastEdgeCm, W.BottomCm, Leg[i].Y - W.CmdZ);
				}
				Out.Trace.Add(Line);
			}
			if (E.GetPhase() == EExecPhase::Done)
			{
				Out.bDone = true;
				break;
			}
			if (HaltedFrom >= 0.0)
			{
				StoppedFor = E.IsStopped() ? StoppedFor + Dt : 0.0;
				if (StoppedFor >= Options.StoppedRunSeconds || Time - HaltedFrom > Options.HaltRunSeconds)
				{
					Out.bStopped = E.IsStopped();
					break;
				}
			}
		}
		Out.EndPhase = E.GetPhase();
		Out.FinalAttitudeDeg = Attitude;
		Out.FinalPlannedAttitudeDeg = E.GetPlannedAttitude();
		Out.Counts = E.GetCounts();
		Out.Seconds = Time;
		Out.FinalSpeedCmS = Speed;
		Out.FinalTravelCm = E.GetS();
		Out.DoneAtCm = E.GetEndS();
		for (int32 i = 0; i < N; ++i)
		{
			const FVector	W = Meas.Legs[i].WheelWorld;
			const FVector2D XY(W.X, W.Y);
			Out.FinalPastEdgeCm.Add(TrueT.DistancePastEdge(XY));
			Out.FinalBottomCm.Add(W.Z - (M.ContactCentreZ(i, XY, TrueT.DistancePastEdge(XY) >= 0.0, Attitude.X, Attitude.Y) + RidgeLift(i, XY)));
			const FExecWheel& EW = E.GetWheels()[i];
			Out.HaltHeldPressCm.Add(EW.bHaltHeld ? EW.HaltHeldAtZ - EW.CmdZ : -1.0);
		}
		if (Out.MinSpeedCmS == TNumericLimits<double>::Max())
		{
			Out.MinSpeedCmS = 0.0;
		}
		TArray<FString> Lines;
		E.TakeLog(Lines);
		for (const FString& L : Lines)
		{
			if (L.Contains(TEXT("blocked")) || L.Contains(TEXT("hold")) || L.Contains(TEXT("before it was clear")) || L.Contains(TEXT("fault"))
				|| L.Contains(TEXT("re-plan")))
			{
				Note(L);
			}
		}
		Out.Log = MoveTemp(Lines);
		return Out;
	}
} // namespace RammsCurb
