// Tests for a seat kept back in one drive mode (URammsSeatMechanismController::ModeLimits, FRammsSeatModeLimit): in a
// mode with a forward limit the seat's controls put its pivot no further forward than the limit, whoever asks; in a
// mode without one the seat has the mechanism's whole reach; and while the seat stands forward of the limit all the
// same -- a stance bringing it back, a crossing that ended part way -- the mode is asked to drive no faster than the
// limit's table allows, until it is back. A made-up robot: the command offset rig's base, a made-up 5-bar seat on its
// two hips, a differential drive and a holonomic drive. Every number is made up.
//
// Beside each test is what it must catch.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#include "Curb/RammsCurbLibrary.h"
#include "RammsDifferentialDriveController.h"
#include "RammsHolonomicDriveController.h"
#include "RammsRobotBaseComponent.h"
#include "RammsSeatMechanismController.h"
#include "Tests/RammsCommandOffsetRig.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsSeatModeLimitTests
{
	using namespace RammsCommandOffsetTests;

	const TCHAR* const Omnis[4] = { TEXT("wheel_fl"), TEXT("wheel_fr"), TEXT("wheel_rl"), TEXT("wheel_rr") };
	const FName		   Differential(TEXT("differential"));
	constexpr float	   Dt = 0.05f;

	/** The made-up registry and two drive wheels a differential drive turns, four omni wheels a holonomic drive turns. */
	inline TArray<FRammsMotorSpec> Motors()
	{
		TArray<FRammsMotorSpec> Specs = ToyMotors();
		Specs.Add(MotorRow(TEXT("left_motor"), ERammsActuatorType::Torque));
		Specs.Add(MotorRow(TEXT("right_motor"), ERammsActuatorType::Torque));
		for (const TCHAR* Id : Omnis)
		{
			Specs.Add(MotorRow(Id, ERammsActuatorType::Velocity));
		}
		return Specs;
	}

	/** The rig with a seat on the made-up 5-bar (its pivot the endpoint), a differential drive (60 cm/s at full stick)
	 *  and a holonomic drive, neither active; the backend's clock running. */
	struct FSeatRig : FRig
	{
		URammsSeatMechanismController*	   Seat = nullptr;
		URammsDifferentialDriveController* Diff = nullptr;
		URammsHolonomicDriveController*	   Holo = nullptr;
		/** A height the seat reaches well either side of Limit, and the limit used. */
		double	Z = 0.0;
		double	Limit = 0.0;
		double	AftMost = 0.0;
		double	ForeMost = 0.0;
		FString Problem;

		explicit FSeatRig(const TArray<FRammsSeatModeLimit>& Limits)
			: FRig(Motors())
		{
			if (Actor == nullptr || Base == nullptr)
			{
				Problem = TEXT("no rig");
				return;
			}
			Log->SimTime = 100.0;
			Diff = NewObject<URammsDifferentialDriveController>(Actor, TEXT("Differential"));
			Diff->ControlMode = EDriveControlMode::VelocityControl;
			Diff->MaxVelocity = 60.0f;
			Diff->WheelRadius = 10.0f;
			Diff->TrackWidth = 50.0f;
			Diff->MaxTurningSpeed = 40.0f;
			Diff->bHoldWhenIdle = false;
			BeginPlayOf(*Diff);
			Holo = NewObject<URammsHolonomicDriveController>(Actor, TEXT("Holonomic"));
			const FVector2D Places[4] = { { 30.0, -25.0 }, { 30.0, 25.0 }, { -30.0, -25.0 }, { -30.0, 25.0 } };
			const float		Rolls[4] = { 45.0f, -45.0f, -45.0f, 45.0f };
			for (int32 Index = 0; Index < 4; ++Index)
			{
				FRammsOmniWheelSpec& Omni = Holo->Drive.Wheels.AddDefaulted_GetRef();
				Omni.MotorId = Omnis[Index];
				Omni.Position = Places[Index];
				Omni.RollDirectionDeg = Rolls[Index];
			}
			Holo->bHoldWhenIdle = false;
			BeginPlayOf(*Holo);
			static_cast<IRammsDriveMode*>(Diff)->SetDriveModeActive(false);
			static_cast<IRammsDriveMode*>(Holo)->SetDriveModeActive(false);

			Seat = NewObject<URammsSeatMechanismController>(Actor, TEXT("Seat"));
			Seat->Linkage = ToyFiveBar();
			Seat->PivotSpeedCmPerSecond = 10.0f;
			Seat->JogRateCmPerSecond = 6.0f;
			Seat->ModeLimits = Limits;
			BeginPlayOf(*Seat);

			// A height 2 cm under where the seat stands at its zero pose, and the limit at its fore/aft there: every
			// place the tests put the seat is near it, on the branch the seat stands on.
			bool					bValid = false;
			const TArray<FVector2D> Outline = Seat->GetReachableOutline(bValid);
			const FVector2D			Home = Pivot();
			if (!bValid || Outline.Num() < 6)
			{
				Problem = TEXT("the made-up seat reaches nothing");
				return;
			}
			Z = FMath::RoundToDouble(Home.Y) - 2.0;
			Limit = FMath::RoundToDouble(Home.X);
			for (const FVector2D& P : { FVector2D(Limit - 4.0, Z), FVector2D(Limit + 11.0, Z), FVector2D(Limit, Z + 3.0), FVector2D(Limit, Z - 1.0),
					 FVector2D(Limit + 4.0, Z - 1.0) })
			{
				FVector2D Angles;
				if (!HipsFor(P, Angles))
				{
					Problem = FString::Printf(TEXT("the made-up seat (at %.1f, %.1f) does not reach (%.1f, %.1f)"), Home.X, Home.Y, P.X, P.Y);
					return;
				}
			}
			AftMost = TNumericLimits<double>::Max();
			ForeMost = TNumericLimits<double>::Lowest();
			for (const FVector2D& P : Outline)
			{
				if (FMath::IsNearlyEqual(P.Y, Z, 0.01))
				{
					AftMost = FMath::Min(AftMost, P.X);
					ForeMost = FMath::Max(ForeMost, P.X);
				}
			}
			if (!(ForeMost - Limit >= 11.0 && Limit - AftMost >= 4.0))
			{
				Problem = FString::Printf(TEXT("the made-up seat reaches %.1f .. %.1f cm at %.0f cm: too little either side of a limit"), AftMost, ForeMost, Z);
			}
		}

		bool IsReady() const { return FRig::IsReady() && Seat && Seat->HasBegunPlay() && Diff && Holo && Problem.IsEmpty(); }

		/** Only Mode active (none: both stood down). */
		void Activate(IRammsDriveMode* Mode) const
		{
			static_cast<IRammsDriveMode*>(Diff)->SetDriveModeActive(false);
			static_cast<IRammsDriveMode*>(Holo)->SetDriveModeActive(false);
			if (Mode)
			{
				Mode->SetDriveModeActive(true);
			}
		}

		/** Frames of the seat, then the drives, then the base, the backend's clock on by Dt each. */
		void Run(int32 Frames) const
		{
			for (int32 i = 0; i < Frames; ++i)
			{
				Log->SimTime += Dt;
				Seat->TickComponent(Dt, LEVELTICK_All, nullptr);
				Diff->TickComponent(Dt, LEVELTICK_All, nullptr);
				Holo->TickComponent(Dt, LEVELTICK_All, nullptr);
				Tick(Dt);
			}
		}

		FVector2D Pivot() const
		{
			bool bValid = false;
			return Seat->GetPivot(bValid);
		}

		float Target(FName Id) const
		{
			float Value = NAN;
			return static_cast<const IRammsControlContributor*>(Seat)->ReadTarget(Id, Value) ? Value : NAN;
		}

		/** The hips' angles that put the pivot at P (the seat's own kinematics). */
		bool HipsFor(const FVector2D& P, FVector2D& OutAngles) const
		{
			FRammsCurbSeat Mechanism;
			Mechanism.Linkage = ToyFiveBar();
			return rammp::curb::seat_solve(RammsCurb::GeometryToLib(Mechanism), RammsCurb::ToLib(P), rammp::Vec2d{}, RammsCurb::LibOut(OutAngles));
		}

		/** The seat's two motors commanded straight (as a drive stance or a crossing commands them), the seat
		 *  controller holding nothing. */
		bool CommandSeatAt(const FVector2D& P) const
		{
			FVector2D Angles;
			if (!HipsFor(P, Angles))
			{
				return false;
			}
			Base->SetMotorCommand(HipA, static_cast<float>(Angles.X));
			Base->SetMotorCommand(HipB, static_cast<float>(Angles.Y));
			return true;
		}

		FString Status(ERammsControlTextSeverity* OutSeverity = nullptr) const
		{
			FText Text;
			static_cast<const IRammsControlContributor*>(Seat)->ReadControlText(URammsSeatMechanismController::StatusControlId(), Text);
			float Severity = -1.0f;
			static_cast<const IRammsControlContributor*>(Seat)->ReadControl(URammsSeatMechanismController::StatusControlId(), Severity);
			if (OutSeverity)
			{
				*OutSeverity = static_cast<ERammsControlTextSeverity>(FMath::RoundToInt32(Severity));
			}
			return Text.ToString();
		}

		/** The pad's region as the seat describes it now: its fore-most point. */
		double DescribedForeMost() const
		{
			FRammsControlSurface Surface;
			Seat->DescribeControls(Surface);
			double Most = TNumericLimits<double>::Lowest();
			if (const FRammsControlAxis* Height = Surface.Find(URammsSeatMechanismController::HeightControlId()))
			{
				for (const FVector2D& P : Height->RegionOutline)
				{
					Most = FMath::Max(Most, P.X);
				}
			}
			return Most;
		}
	};

	/** A limit in the differential mode at X, with a table: 50 cm/s at the limit, 10 cm/s 10 cm forward of it. */
	inline TArray<FRammsSeatModeLimit> DifferentialLimit(double X)
	{
		FRammsSeatModeLimit Limit;
		Limit.ModeId = Differential;
		Limit.MaxForeAftCm = static_cast<float>(X);
		Limit.ToleranceCm = 0.5f;
		Limit.TopSpeedByForwardCm = { FVector2D(0.0, 50.0), FVector2D(10.0, 10.0) };
		return { Limit };
	}

	/** The limit's x for this rig (from a rig made without one: the made-up region decides it). */
	inline bool RigLimit(double& OutLimit, double& OutZ, FString& OutProblem)
	{
		const FSeatRig Probe({});
		OutLimit = Probe.Limit;
		OutZ = Probe.Z;
		OutProblem = Probe.Problem;
		return Probe.IsReady();
	}
} // namespace RammsSeatModeLimitTests

// Catches: a seat control that walks the pivot past the differential mode's limit -- an absolute target, the jog, the
// fore/aft axis, the reset to a rest pivot forward of it; a jog that, held against the limit, stops the seat rising
// too; a pad drawn over the region the mode will not let the seat reach; a seat.status that does not say why it was
// kept back; a seat at the limit counted as forward of it (the mode slowed for nothing).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsSeatModeLimitClamps,
	"Ramms.Seat.ModeLimit.ClampsForwardMovesInTheLimitedMode",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsSeatModeLimitClamps::RunTest(const FString& Parameters)
{
	using namespace RammsSeatModeLimitTests;
	double	L = 0.0, Z = 0.0;
	FString Problem;
	if (!TestTrue(TEXT("a made-up seat: ") + Problem, RigLimit(L, Z, Problem)))
	{
		return false;
	}
	const FSeatRig R(DifferentialLimit(L));
	if (!TestTrue(TEXT("the rig with the limit"), R.IsReady()))
	{
		return false;
	}
	// Put 2 cm aft of the limit with no mode active (no limit), then the differential mode in.
	TestTrue(TEXT("(placed aft of the limit)"), R.Seat->SetPivotTarget(FVector2D(L - 2.0, Z)));
	R.Run(80);
	TestEqual(TEXT("(placed 2 cm aft of the limit)"), R.Pivot().X, L - 2.0, 0.01);
	R.Activate(R.Diff);
	float Got = 0.0f;
	TestTrue(TEXT("the differential mode: a limit"), R.Seat->GetForeAftLimit(Got) && FMath::IsNearlyEqual(Got, static_cast<float>(L)));

	// An absolute target 5 cm forward of the limit: taken at the limit, said why.
	TestTrue(TEXT("a target forward of the limit: taken (at the limit)"), R.Seat->SetPivotTarget(FVector2D(L + 5.0, Z)));
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	const FString			  Kept = R.Status(&Severity);
	TestTrue(TEXT("... seat.status says it was kept back: ") + Kept, Kept.Contains(TEXT("kept back")) && Severity == ERammsControlTextSeverity::Attention);
	R.Run(80);
	TestTrue(FString::Printf(TEXT("... the pivot at the limit, not past it (%.3f, limit %.1f)"), R.Pivot().X, L), FMath::IsNearlyEqual(R.Pivot().X, L, 0.01));
	TestFalse(TEXT("... and seat.status back to the limit once the note is old: ") + R.Status(), R.Status().Contains(TEXT("kept back")));
	TestEqual(TEXT("... at the limit the mode is not slowed"), R.Diff->GetDriveSpeedScale(), 1.0f);
	TestTrue(TEXT("... and the seat asks no speed limit"), R.Seat->GetDriveSpeedLimit() < 0.0f);

	// The jog held forward against the limit: it stays; forward and up together: it rises at the limit.
	IRammsControlContributor* Controls = R.Seat;
	Controls->ApplyControl(URammsSeatMechanismController::JogForeAftControlId(), 1.0f);
	R.Run(40);
	TestTrue(FString::Printf(TEXT("the jog held forward for 2 s: still at the limit (%.3f)"), R.Pivot().X), R.Pivot().X <= L + 1e-3);
	const double Before = R.Pivot().Y;
	Controls->ApplyControl(URammsSeatMechanismController::JogUpControlId(), 1.0f);
	R.Run(10);
	TestTrue(FString::Printf(TEXT("forward and up: it rises (%.2f -> %.2f cm) ..."), Before, R.Pivot().Y), R.Pivot().Y > Before + 1.0);
	TestTrue(FString::Printf(TEXT("... at the limit (%.3f)"), R.Pivot().X), R.Pivot().X <= L + 1e-3);
	Controls->ReleaseControl(URammsSeatMechanismController::JogUpControlId());
	Controls->ReleaseControl(URammsSeatMechanismController::JogForeAftControlId());

	// The pad's fore/aft axis (a panel, a remote client): taken at the limit.
	Controls->ApplyControl(URammsSeatMechanismController::HeightControlId(), static_cast<float>(Z));
	TestTrue(TEXT("seat.fore_aft 3 cm forward of the limit: applied"), Controls->ApplyControl(URammsSeatMechanismController::ForeAftControlId(), static_cast<float>(L + 3.0)));
	TestEqual(TEXT("... its target the limit"), R.Target(URammsSeatMechanismController::ForeAftControlId()), static_cast<float>(L), 0.01f);
	R.Run(60);
	TestTrue(FString::Printf(TEXT("... and the seat there (%.3f)"), R.Pivot().X), R.Pivot().X <= L + 1e-3);

	// The reset to a rest pivot forward of the limit: to the limit at the rest height.
	R.Seat->RestPivot = FVector2D(L + 4.0, Z - 1.0);
	TestTrue(TEXT("the reset, its rest pivot forward of the limit: offered and taken"), Controls->TriggerControl(URammsSeatMechanismController::ResetControlId()));
	TestEqual(TEXT("... its target the limit"), R.Target(URammsSeatMechanismController::ForeAftControlId()), static_cast<float>(L), 0.01f);
	TestEqual(TEXT("... at the rest height"), R.Target(URammsSeatMechanismController::HeightControlId()), static_cast<float>(Z - 1.0), 0.01f);
	R.Run(60);
	TestTrue(FString::Printf(TEXT("... and the seat there (%.3f)"), R.Pivot().X), R.Pivot().X <= L + 1e-3);

	// The pad's region: cut at the limit.
	TestTrue(FString::Printf(TEXT("the pad's region ends at the limit (%.2f; the seat reaches %.2f)"), R.DescribedForeMost(), R.ForeMost),
		R.DescribedForeMost() <= L + 1e-3);
	TestEqual(TEXT("never slowed at the limit"), R.Diff->GetDriveSpeedScale(), 1.0f);
	return true;
}

// Catches: a limit that holds in every mode (the holonomic mode, or a curb crossing, kept from moving the seat forward
// as it must), one that holds with no mode active, a pad cut in a mode without a limit; and a seat walking on to a
// goal set before the limited mode came in.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsSeatModeLimitOtherModes,
	"Ramms.Seat.ModeLimit.WholeReachInOtherModes",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsSeatModeLimitOtherModes::RunTest(const FString& Parameters)
{
	using namespace RammsSeatModeLimitTests;
	double	L = 0.0, Z = 0.0;
	FString Problem;
	if (!TestTrue(TEXT("a made-up seat: ") + Problem, RigLimit(L, Z, Problem)))
	{
		return false;
	}
	const FSeatRig R(DifferentialLimit(L));
	if (!TestTrue(TEXT("the rig with the limit"), R.IsReady()))
	{
		return false;
	}
	float Got = 0.0f;
	TestFalse(TEXT("no mode active: no limit"), R.Seat->GetForeAftLimit(Got));
	R.Activate(R.Holo);
	TestFalse(TEXT("the holonomic mode: no limit"), R.Seat->GetForeAftLimit(Got));
	TestTrue(TEXT("the holonomic mode: a target 5 cm forward of the differential limit taken"), R.Seat->SetPivotTarget(FVector2D(L + 5.0, Z)));
	R.Run(120);
	TestEqual(TEXT("... and reached"), R.Pivot().X, L + 5.0, 0.01);
	IRammsControlContributor* Controls = R.Seat;
	Controls->ApplyControl(URammsSeatMechanismController::JogForeAftControlId(), 1.0f);
	R.Run(10);
	Controls->ReleaseControl(URammsSeatMechanismController::JogForeAftControlId());
	TestTrue(FString::Printf(TEXT("... the jog forward goes on past it (%.2f)"), R.Pivot().X), R.Pivot().X > L + 5.5);
	TestTrue(TEXT("... the pad's region the whole reach"), R.DescribedForeMost() >= R.ForeMost - 1e-3);
	TestTrue(TEXT("... seat.status: the whole reach: ") + R.Status(), R.Status().Contains(TEXT("whole reach")));
	TestEqual(TEXT("... the holonomic mode not slowed"), R.Holo->GetDriveSpeedScale(), 1.0f);

	// The differential mode comes in with the seat held forward (no stance to move it): taken back to the limit.
	const double Forward = R.Pivot().X;
	R.Activate(R.Diff);
	R.Run(120);
	TestTrue(FString::Printf(TEXT("the differential mode in with the seat held at %.2f: taken back to the limit (%.3f)"), Forward, R.Pivot().X),
		FMath::IsNearlyEqual(R.Pivot().X, L, 0.01));
	return true;
}

// Catches: a differential mode left to drive at full speed while the seat stands forward of its limit -- put there
// by something else (a stance, a crossing) -- or slowed by anything but the table (not straight between its points,
// not under what the operator asks); the limit read from where the loaded linkage sags to rather than where the seat
// is commanded (a hard stop would then slow the robot harder); the tolerance ignored (a seat at the limit slowing
// the robot); an ask left standing once the seat is back, or made of a mode without a limit.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsSeatModeLimitSlows,
	"Ramms.Seat.ModeLimit.SlowsTheModeWhileTheSeatComesBack",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsSeatModeLimitSlows::RunTest(const FString& Parameters)
{
	using namespace RammsSeatModeLimitTests;
	double	L = 0.0, Z = 0.0;
	FString Problem;
	if (!TestTrue(TEXT("a made-up seat: ") + Problem, RigLimit(L, Z, Problem)))
	{
		return false;
	}
	const FSeatRig R(DifferentialLimit(L));
	if (!TestTrue(TEXT("the rig with the limit"), R.IsReady()))
	{
		return false;
	}
	R.Activate(R.Diff);
	// The seat at the limit; the operator holds full stick: 60 cm/s asked.
	TestTrue(TEXT("(the seat commanded at the limit)"), R.CommandSeatAt(FVector2D(L, Z)));
	R.Diff->SetExternalDriveInput(FVector2D(0.0, 1.0));
	const auto LeftTarget = [&R]() { return R.Diff->GetLeftWheelState().TargetAngularVelocity; };
	R.Run(2);
	const float Full = LeftTarget();
	TestTrue(FString::Printf(TEXT("(driven at full speed: %.2f rad/s)"), Full), Full > 5.0f);
	TestEqual(TEXT("at the limit: not slowed"), R.Diff->GetDriveSpeedScale(), 1.0f);

	// The seat's motors commanded 8 cm forward of the limit by something else: kept under 50 - 4 x 8 = 18 cm/s.
	TestTrue(TEXT("(the seat commanded 8 cm forward)"), R.CommandSeatAt(FVector2D(L + 8.0, Z)));
	R.Run(2);
	TestEqual(TEXT("8 cm forward: the seat asks 18 cm/s"), R.Seat->GetDriveSpeedLimit(), 18.0f, 0.05f);
	TestEqual(TEXT("... the mode asked for 18 of the 60 the stick asks"), R.Diff->GetDriveSpeedScale(), 18.0f / 60.0f, 1e-3f);
	TestEqual(TEXT("... and its wheels driven at that share"), LeftTarget(), Full * 18.0f / 60.0f, 1e-3f);
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	const FString			  Line = R.Status(&Severity);
	TestTrue(TEXT("... seat.status says why: ") + Line, Line.Contains(TEXT("held under 18 cm/s")) && Severity == ERammsControlTextSeverity::Attention);

	// Coming back: 4 cm forward, 34 cm/s; past the table's last point, its last speed.
	TestTrue(TEXT("(4 cm forward)"), R.CommandSeatAt(FVector2D(L + 4.0, Z)));
	R.Run(2);
	TestEqual(TEXT("4 cm forward: 34 cm/s"), R.Seat->GetDriveSpeedLimit(), 34.0f, 0.05f);
	TestEqual(TEXT("... the mode asked for 34 of 60"), R.Diff->GetDriveSpeedScale(), 34.0f / 60.0f, 1e-3f);
	TestTrue(TEXT("(10.5 cm forward)"), R.CommandSeatAt(FVector2D(L + 10.5, Z)));
	R.Run(2);
	TestEqual(TEXT("10.5 cm forward, past the table: its last speed, 10 cm/s"), R.Seat->GetDriveSpeedLimit(), 10.0f, 0.05f);

	// The operator asks less than the limit: nothing asked of the mode.
	R.Diff->SetExternalDriveInput(FVector2D(0.0, 0.15));
	R.Run(2);
	TestEqual(TEXT("a little stick, under the 10 cm/s allowed: the mode not slowed"), R.Diff->GetDriveSpeedScale(), 1.0f);
	R.Diff->SetExternalDriveInput(FVector2D(0.0, 1.0));

	// Within the tolerance of the limit: back.
	TestTrue(TEXT("(0.3 cm forward)"), R.CommandSeatAt(FVector2D(L + 0.3, Z)));
	R.Run(2);
	TestTrue(TEXT("0.3 cm forward (tolerance 0.5): the seat asks nothing"), R.Seat->GetDriveSpeedLimit() < 0.0f);
	TestEqual(TEXT("... the mode at full speed"), R.Diff->GetDriveSpeedScale(), 1.0f);
	TestEqual(TEXT("... its wheels as before"), LeftTarget(), Full, 1e-3f);

	// Where the seat is commanded, not where its linkage gives: commanded at the limit, its joints reading 3 cm forward.
	FVector2D Sagged = FVector2D::ZeroVector;
	TestTrue(TEXT("(the seat commanded at the limit)"), R.CommandSeatAt(FVector2D(L, Z)) && R.HipsFor(FVector2D(L + 3.0, Z), Sagged));
	R.Log->Joints.Add(HipA, static_cast<float>(Sagged.X));
	R.Log->Joints.Add(HipB, static_cast<float>(Sagged.Y));
	R.Run(2);
	TestTrue(FString::Printf(TEXT("joints 3 cm forward of a seat commanded at the limit (%.2f): not slowed"), R.Pivot().X), R.Diff->GetDriveSpeedScale() == 1.0f);
	R.Log->Joints.Reset();

	// The holonomic mode, the seat forward: nothing asked of either mode.
	TestTrue(TEXT("(8 cm forward again)"), R.CommandSeatAt(FVector2D(L + 8.0, Z)));
	R.Run(2);
	TestTrue(TEXT("(the differential mode slowed)"), R.Diff->GetDriveSpeedScale() < 1.0f);
	R.Activate(R.Holo);
	R.Holo->SetDriveCommand(FVector(1.0, 0.0, 0.0));
	R.Run(2);
	TestEqual(TEXT("the holonomic mode, the seat forward: not slowed"), R.Holo->GetDriveSpeedScale(), 1.0f);
	TestTrue(TEXT("... the seat asks nothing"), R.Seat->GetDriveSpeedLimit() < 0.0f);
	R.Activate(R.Diff);
	R.Diff->SetExternalDriveInput(FVector2D(0.0, 1.0));
	R.Run(2);
	TestEqual(TEXT("back in the differential mode, the seat still forward: slowed again"), R.Diff->GetDriveSpeedScale(), 18.0f / 60.0f, 1e-3f);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
