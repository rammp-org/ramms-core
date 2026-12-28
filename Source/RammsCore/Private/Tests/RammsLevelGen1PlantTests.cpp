// Tests for the level assist on a robot of the Gen1 kind: where the flat ground a stance rests on lies
// (rammp::level::stance_ground, which support_mask judges who stands by on a robot whose stances do not stand level in
// its own frame), the chassis body's attitude (RammsLevel::FBodyAttitudeSource), the plant
// (RammsLevel::MakeGen1Plant: four legs on lift motors with height tables, the wheels' places read from the bodies,
// height offsets back onto the lifts, fold, unfold and rebase), and the component itself
// (URammsLevelAssistComponent) picking that plant, levelling pitch and roll with it, and a curb crossing
// (URammsRammpGen1CurbController) taking the lifts from it and handing them back.
//
// The robot is made up: two drive wheels on elevators and two pairs of small wheels on arms, each lift's wheels'
// height a straight line of its angle, on the command offset tests' rig (a robot base over a backend with no physics
// that records what it is told). Its bodies are scene components posed by hand each frame from what the lifts were
// told (the ground's slope with the plane the told heights make): a kinematic stand-in, enough for signs, sizes and
// what is and is not written. No robot's own numbers.
//
// Beside each test is what it must catch.

#include "CoreMinimal.h"
#include "HAL/IConsoleManager.h"
#include "Misc/AutomationTest.h"

#include "Components/BoxComponent.h"
#include "Components/SceneComponent.h"
#include "Curb/RammsRammpGen1CurbView.h"
#include "Level/RammsLevelAttitude.h"
#include "Level/RammsLevelControls.h"
#include "Level/RammsLevelLaw.h"
#include "Level/RammsLevelPlant.h"
#include "RammpGen1ControllerComponent.h"
#include "RammsDifferentialDriveController.h"
#include "RammsLevelAssistComponent.h"
#include "RammsRammpGen1CurbController.h"
#include "RammsRobotControlSurfaceComponent.h"
#include "Tests/RammsCommandOffsetRig.h"

#if WITH_DEV_AUTOMATION_TESTS

/** The automation tests' way to the Gen1 curb controller's private steps (declared a friend in its header): a
 *  crossing committed without a curb to find, and ended without one to cross. */
struct FRammsRammpGen1CurbTestAccess
{
	/** As StartCrossing commits a crossing of a step it found ahead: the curb mode selected, the crossing to begin on
	 *  the controller's next tick. */
	static bool Commit(URammsRammpGen1CurbController& Curb, FString& OutWhy)
	{
		URammsRammpGen1CurbController::FPlan Plan;
		Plan.EdgePoint = FVector(200.0, 0.0, 0.0);
		Plan.EdgeAheadCm = 120.0f;
		Plan.StepCm = 10.0f;
		return Curb.Commit(Plan, OutWhy);
	}
	static void	 Finish(URammsRammpGen1CurbController& Curb, bool bAborted, const TCHAR* Why) { Curb.Finish(bAborted, Why); }
	static bool	 IsCrossing(const URammsRammpGen1CurbController& Curb) { return Curb.IsCrossing(); }
	static bool	 CanStart(const URammsRammpGen1CurbController& Curb, FString& OutWhy) { return Curb.CanStart(OutWhy); }
	static bool	 IsStartPending(const URammsRammpGen1CurbController& Curb) { return Curb.bStartPending; }
	/** As a crossing has them once it has lifted the drive wheels and not yet set them down again. */
	static void	 SetDriveWheelsUp(URammsRammpGen1CurbController& Curb) { Curb.bDriveWheelsUp = true; }
	static bool	 IsHoldingUntilDown(const URammsRammpGen1CurbController& Curb) { return Curb.bHoldUntilDown; }
	static bool	 IsHoldingHubsUntilDown(const URammsRammpGen1CurbController& Curb) { return Curb.bHubsUntilDown; }
	static float StartCommand(const URammsRammpGen1CurbController& Curb, int32 Lift) { return Curb.StartCmd[Lift]; }
	/** As a crossing stands in Phase (with SetDriveWheelsUp: one that has lifted its drive wheels). */
	static void						SetPhase(URammsRammpGen1CurbController& Curb, ERammsRammpGen1CurbPhase Phase) { Curb.Phase = Phase; }
	static ERammsRammpGen1CurbPhase GetPhase(const URammsRammpGen1CurbController& Curb) { return Curb.Phase; }
	static float					LiftGoal(const URammsRammpGen1CurbController& Curb, int32 Lift) { return Curb.Lifts[Lift].Goal; }
	static void						SetLiftGoal(URammsRammpGen1CurbController& Curb, int32 Lift, float Goal) { Curb.Lifts[Lift].Goal = Goal; }
	static FName					LiftMotor(const URammsRammpGen1CurbController& Curb, int32 Lift) { return Curb.Lifts[Lift].Motor; }
	static bool						HasStoppedCrossing(const URammsRammpGen1CurbController& Curb) { return Curb.Stopped.bValid; }
	/** As a crossing the stick cancelled stands, its lifts going back where they were (Restore). */
	static void SetCancelling(URammsRammpGen1CurbController& Curb, bool bCancelling) { Curb.bCancelling = bCancelling; }
	/** As a crossing in the stop-and-step style runs (its phases say where it is; the rolling style's pairs do). */
	static void						SetStepped(URammsRammpGen1CurbController& Curb) { Curb.bBlended = false; }
	static bool						IsStickPaused(const URammsRammpGen1CurbController& Curb) { return Curb.bStickPaused; }
	static bool						IsTakeUpPending(const URammsRammpGen1CurbController& Curb) { return Curb.bTakeUpPending; }
	static bool						IsClimb(const URammsRammpGen1CurbController& Curb) { return Curb.bClimb; }
	/** The debug view's commanded height of the drive wheels (cm, the table's). */
	static bool DriveCommandedHeight(const URammsRammpGen1CurbController& Curb, float& OutCm)
	{
		return Curb.LiftHeightCm(URammsRammpGen1CurbController::ESupport::Drive, /*bCommanded=*/true, OutCm);
	}
	/** The lifts in the controller's own order: elevator left, elevator right, the two translators, the front arm, the
	 *  rear lift. */
	static constexpr int32 ElevatorL = URammsRammpGen1CurbController::ElevatorL;
	static constexpr int32 ElevatorR = URammsRammpGen1CurbController::ElevatorR;
	static constexpr int32 FrontArmLift = URammsRammpGen1CurbController::FrontArmLift;
	static constexpr int32 RearLiftLift = URammsRammpGen1CurbController::RearLiftLift;
	/** The mass model's centre of mass (world), and ahead of the drive axle as the rear-lift rule reads it (cm). */
	static FVector ComNow(const URammsRammpGen1CurbController& Curb) { return Curb.ComNow(); }
	static float   ComAheadOfAxle(const URammsRammpGen1CurbController& Curb) { return Curb.ComAheadOfAxleCm(); }
	/** The debug view's own tick (its graphs' sample, its layers drawn, their labels), and what it keeps. */
	static void									 TickDebugView(URammsRammpGen1CurbController& Curb, float Dt) { Curb.TickDebugView(Dt); }
	static const RammsRammpGen1Curb::FViewState& View(const URammsRammpGen1CurbController& Curb) { return *Curb.DebugState; }
};

namespace RammsLevelGen1Tests
{
	using RammsCommandOffsetTests::FRig;
	using RammsCommandOffsetTests::MotorRow;
	using RammsCommandOffsetTests::SameBits;
	using namespace RammsLevel;

	const FName ElevatorL(TEXT("elevator_l"));
	const FName ElevatorR(TEXT("elevator_r"));
	const FName RearLift(TEXT("rear_lift"));
	const FName FrontArm(TEXT("front_arm"));
	const FName TranslatorL(TEXT("translator_l"));
	const FName TranslatorR(TEXT("translator_r"));

	/** The legs' order everywhere: drive left, drive right, the rear pair, the front pair. */
	constexpr int32 DriveLeft = 0;
	constexpr int32 DriveRight = 1;
	constexpr int32 Rear = 2;
	constexpr int32 Front = 3;

	/** Where the wheels are on the made-up chassis (cm): fore and aft, and half the distance across. */
	constexpr double DriveX = 40.0;
	constexpr double DriveHalf = 28.0;
	constexpr double RearX = -30.0;
	constexpr double RearHalf = 10.0;
	constexpr double FrontX = 70.0;
	constexpr double FrontHalf = 16.0;
	/** The wheels' radii (cm). */
	constexpr double DriveRadius = 15.0;
	constexpr double SmallRadius = 6.0;
	/** Each lift's wheels' bottom height (cm) is a straight line of its angle (rad): this much per radian, falling as
	 *  the angle rises; and the rear pair's is this far below the others' with its lift at zero. */
	constexpr double DrivePerRad = 30.0;
	constexpr double PairPerRad = 20.0;
	constexpr double RearAtZero = -2.0;
	/** The stance: the drive wheels let down 4.5 cm, the rear pair at its zero, the front pair carried 4 cm up. On the
	 *  flat it stands on its drive wheels and its rear pair, two degrees nose up. */
	constexpr float StanceElevator = 0.15f;
	constexpr float StanceRear = 0.0f;
	constexpr float StanceFront = -0.2f;

	double DriveHeight(double Angle)
	{
		return -DrivePerRad * Angle;
	}
	double RearHeight(double Angle)
	{
		return RearAtZero - PairPerRad * Angle;
	}
	double FrontHeight(double Angle)
	{
		return -PairPerRad * Angle;
	}

	FRammsRammpGen1SupportTable LineTable(double FromRad, double ToRad, TFunctionRef<double(double)> HeightAt)
	{
		FRammsRammpGen1SupportTable Table;
		const int32					Steps = 24;
		for (int32 Index = 0; Index <= Steps; ++Index)
		{
			const double Angle = FMath::Lerp(FromRad, ToRad, static_cast<double>(Index) / Steps);
			Table.AngleRad.Add(static_cast<float>(Angle));
			Table.HeightCm.Add(static_cast<float>(HeightAt(Angle)));
		}
		return Table;
	}

	/** The made-up registry: the four lifts, bounded; the two translators; the wheels. */
	TArray<FRammsMotorSpec> Gen1Motors()
	{
		TArray<FRammsMotorSpec> Specs;
		Specs.Add(MotorRow(TEXT("elevator_l"), ERammsActuatorType::Position, FVector2D(-0.6, 0.6)));
		Specs.Add(MotorRow(TEXT("elevator_r"), ERammsActuatorType::Position, FVector2D(-0.6, 0.6)));
		Specs.Add(MotorRow(TEXT("rear_lift"), ERammsActuatorType::Position, FVector2D(-0.4, 0.6)));
		Specs.Add(MotorRow(TEXT("front_arm"), ERammsActuatorType::Position, FVector2D(-0.6, 0.6)));
		Specs.Add(MotorRow(TEXT("translator_l"), ERammsActuatorType::Position, FVector2D(-40.0, 40.0)));
		Specs.Add(MotorRow(TEXT("translator_r"), ERammsActuatorType::Position, FVector2D(-40.0, 40.0)));
		for (const TCHAR* Id : { TEXT("drive_l"), TEXT("drive_r"), TEXT("front_omni_l"), TEXT("front_omni_r") })
		{
			Specs.Add(MotorRow(Id, ERammsActuatorType::Velocity));
		}
		return Specs;
	}

	/**
	 * The rig with the made-up robot of the Gen1 kind on it: its bodies as scene components, a Gen1 curb controller
	 * that describes it (begun, so that it knows its lifts; it runs no crossing unless a test commits one), a
	 * differential drive mode to hand back to, and, with bWithLevel, the level assist.
	 */
	struct FGen1Rig : FRig
	{
		URammsRammpGen1CurbController*	   Curb = nullptr;
		URammsDifferentialDriveController* Drive = nullptr;
		URammsLevelAssistComponent*		   Level = nullptr;
		/** The lift controller the robot's rider moves the lifts with, where a test adds one (AddLiftController). */
		URammpGen1ControllerComponent* LiftController = nullptr;
		TMap<FName, USceneComponent*>  Bodies;
		/** The slope the robot stands on (deg; pitch, roll), where it is, which way it faces, and how far forward of
		 *  their middle its translators have its two drive wheels (cm). */
		FVector2D GroundDeg = FVector2D::ZeroVector;
		FVector	  Origin = FVector(0.0, 0.0, 30.0);
		double	  YawDeg = 0.0;
		double	  TranslatorCm[2] = { 0.0, 0.0 };

		/** Tune: changes to the curb controller's config before it begins (it reads the lifts' speeds then). */
		explicit FGen1Rig(bool bWithLevel = true, TFunction<void(FRammsRammpGen1CurbConfig&)> Tune = nullptr)
			: FRig(Gen1Motors())
		{
			if (Actor == nullptr || Base == nullptr)
			{
				return;
			}
			for (const TCHAR* Name : { TEXT("chassis"), TEXT("drive_wheel_l"), TEXT("drive_wheel_r"), TEXT("front_omni_l"), TEXT("front_omni_r"), TEXT("rear_omni_l"), TEXT("rear_omni_r") })
			{
				USceneComponent* Body = NewObject<USceneComponent>(Actor, Name);
				Body->RegisterComponent();
				Bodies.Add(Name, Body);
			}
			Curb = NewObject<URammsRammpGen1CurbController>(Actor, TEXT("Curb"));
			FRammsRammpGen1CurbConfig& Config = Curb->Config;
			Config.DriveTable = LineTable(-0.7, 0.7, DriveHeight);
			Config.RearTable = LineTable(-0.5, 0.7, RearHeight);
			Config.FrontTable = LineTable(-0.7, 0.7, FrontHeight);
			Config.DriveWheelRadiusCm = DriveRadius;
			Config.RearOmniRadiusCm = SmallRadius;
			Config.FrontOmniRadiusCm = SmallRadius;
			Config.ElevatorSpeedDegS = 18.0f;
			Config.RearLiftSpeedDegS = 26.0f;
			Config.FrontArmSpeedDegS = 30.0f;
			Config.FixedMassKg = 100.0f;
			Config.FixedComAheadCm = 25.0f;
			Config.DriveAssemblyMassKg = 10.0f;
			Config.DriveAssemblyComFromHubCm = 0.0f;
			Config.BellyClearanceCm = 5.0f;
			Config.FrameBackCm = -5.0f;
			Config.FrameFrontCm = 55.0f;
			Config.FrameHalfWidthCm = 15.0f;
			if (Tune)
			{
				Tune(Config);
			}
			BeginPlayOf(*Curb);
			Drive = NewObject<URammsDifferentialDriveController>(Actor, TEXT("Differential"));
			IRammsDriveMode* DriveMode = Drive;
			DriveMode->SetDriveModeActive(false);
			DriveMode->SetDriveModeActive(true);
			if (bWithLevel)
			{
				Level = NewObject<URammsLevelAssistComponent>(Actor, TEXT("LevelAssist"));
				Level->Tuning.MaxCorrectionDeg = FVector2D(10.0, 6.0);
				BeginPlayOf(*Level);
			}
			Stand();
		}

		bool IsReady() const { return FRig::IsReady() && Curb != nullptr && Curb->HasBegunPlay() && Bodies.Num() == 7; }

		/** Every lift commanded to the stance, as the lift controller would, and told. */
		void Stand()
		{
			if (!IsReady())
			{
				return;
			}
			Base->SetMotorCommand(ElevatorL, StanceElevator);
			Base->SetMotorCommand(ElevatorR, StanceElevator);
			Base->SetMotorCommand(RearLift, StanceRear);
			Base->SetMotorCommand(FrontArm, StanceFront);
			Tick();
			Pose();
		}

		static TArray<FName> Lifts() { return { ElevatorL, ElevatorR, RearLift, FrontArm }; }

		/** A leg's wheels' bottom height (cm) at what its lift is told (bEffective) or at its baseline. */
		double Height(int32 Leg, bool bEffective) const
		{
			const FName	 Id = Lifts()[Leg];
			const double Angle = bEffective ? Effective(Id) : Baseline(Id);
			return Leg == Rear ? RearHeight(Angle) : Leg == Front ? FrontHeight(Angle)
																  : DriveHeight(Angle);
		}
		/** How far each leg's wheels are retracted past its baseline by what its lift is told (cm). */
		double Dz(int32 Leg) const { return Height(Leg, true) - Height(Leg, false); }

		/** The chassis' attitude standing on its drive wheels and its rear pair with the lifts as told, on the ground's
		 *  slope (deg; pitch nose up, roll +Y up): the rear's wheels higher than the drive wheels' puts the nose up, the
		 *  +Y drive wheel higher than the other puts that side down. */
		FVector2D AttitudeDeg() const
		{
			const double DriveMean = 0.5 * (Height(DriveLeft, true) + Height(DriveRight, true));
			const double Pitch = FMath::RadiansToDegrees(FMath::Atan((Height(Rear, true) - DriveMean) / (DriveX - RearX)));
			const double Roll = FMath::RadiansToDegrees(FMath::Atan((Height(DriveLeft, true) - Height(DriveRight, true)) / (2.0 * DriveHalf)));
			return GroundDeg + FVector2D(Pitch, Roll);
		}

		/** Put the bodies in the world where a chassis at Deg has them. bMirrored: the chassis body is scaled -1 across
		 *  the robot (a mesh brought in mirrored), which turns none of its axes. */
		void PoseAt(const FVector2D& Deg, bool bMirrored = false) const
		{
			const double	 P = FMath::DegreesToRadians(Deg.X);
			const double	 R = FMath::DegreesToRadians(Deg.Y);
			const double	 Y0 = FMath::DegreesToRadians(YawDeg);
			const FVector	 ForwardHint(FMath::Cos(P) * FMath::Cos(Y0), FMath::Cos(P) * FMath::Sin(Y0), FMath::Sin(P));
			const FVector	 SideHint(-FMath::Cos(R) * FMath::Sin(Y0), FMath::Cos(R) * FMath::Cos(Y0), FMath::Sin(R));
			const FQuat		 Turn(FRotationMatrix::MakeFromXY(ForwardHint, SideHint));
			const FVector	 Forward = Turn.GetAxisX();
			const FVector	 Side = Turn.GetAxisY();
			USceneComponent* Chassis = Bodies.FindRef(TEXT("chassis"));
			Chassis->SetWorldLocationAndRotation(Origin, Turn);
			Chassis->SetWorldScale3D(FVector(1.0, bMirrored ? -1.0 : 1.0, 1.0));
			auto Place = [&](const TCHAR* Name, double X, double Y) {
				Bodies.FindRef(Name)->SetWorldLocation(Origin + Forward * X + Side * Y);
			};
			// "Left" is the -Y side.
			Place(TEXT("drive_wheel_l"), DriveX + TranslatorCm[0], -DriveHalf);
			Place(TEXT("drive_wheel_r"), DriveX + TranslatorCm[1], DriveHalf);
			Place(TEXT("rear_omni_l"), RearX, -RearHalf);
			Place(TEXT("rear_omni_r"), RearX, RearHalf);
			Place(TEXT("front_omni_l"), FrontX, -FrontHalf);
			Place(TEXT("front_omni_r"), FrontX, FrontHalf);
		}
		void Pose() const { PoseAt(AttitudeDeg()); }

		/**
		 * The robot's own lift controller on the four lifts, each named by its motor as the robot's asset script names
		 * them and turned at the lifts' speeds, begun and holding every lift where it is commanded now. Its motors are
		 * not public: they are set as a script sets them, by name.
		 */
		bool AddLiftController()
		{
			LiftController = NewObject<URammpGen1ControllerComponent>(Actor, TEXT("Lifts"));
			UClass*				  Class = URammpGen1ControllerComponent::StaticClass();
			const FArrayProperty* Angular = FindFProperty<FArrayProperty>(Class, TEXT("AngularMotors"));
			const FArrayProperty* Linear = FindFProperty<FArrayProperty>(Class, TEXT("LinearMotors"));
			const FBoolProperty*  FindConstraints = FindFProperty<FBoolProperty>(Class, TEXT("bAutoFindConstraints"));
			const FBoolProperty*  FindMesh = FindFProperty<FBoolProperty>(Class, TEXT("bAutoFindSkeletalMesh"));
			if (Angular == nullptr || Linear == nullptr || FindConstraints == nullptr || FindMesh == nullptr)
			{
				return false;
			}
			TArray<FAngularMotorConfig>& AngularMotors = *Angular->ContainerPtrToValuePtr<TArray<FAngularMotorConfig>>(LiftController);
			AngularMotors.Reset();
			Linear->ContainerPtrToValuePtr<TArray<FLinearMotorConfig>>(LiftController)->Reset();
			const float Speeds[4] = { 18.0f, 18.0f, 26.0f, 30.0f };
			for (int32 Index = 0; Index < 4; ++Index)
			{
				FAngularMotorConfig& Motor = AngularMotors.AddDefaulted_GetRef();
				Motor.ConstraintName = Motor.MotorId = Lifts()[Index];
				Motor.bEnabled = true;
				Motor.MaxSpeed = Speeds[Index];
			}
			// (This robot has no skeleton to look for constraints on.)
			FindConstraints->SetPropertyValue_InContainer(LiftController, false);
			FindMesh->SetPropertyValue_InContainer(LiftController, false);
			if (!BeginPlayOf(*LiftController))
			{
				return false;
			}
			LiftController->SyncTargetsToCommands();
			return true;
		}

		/** The lift controller's own tick. On the robot it comes after the base's, in a later tick group. */
		void LiftTick(float Dt = 1.0f / 30.0f) const
		{
			if (LiftController != nullptr)
			{
				static_cast<UActorComponent*>(LiftController)->TickComponent(Dt, LEVELTICK_All, nullptr);
			}
		}

		/** One frame: the level assist's tick, the base's, the chassis answering what the lifts were told, and the lift
		 *  controller's tick where the robot has one. */
		void Frame(float Dt = 1.0f / 30.0f) const
		{
			if (Level != nullptr)
			{
				Level->TickComponent(Dt, LEVELTICK_All, nullptr);
			}
			Tick(Dt);
			Pose();
			LiftTick(Dt);
		}
		void Frames(int32 Count, float Dt = 1.0f / 30.0f) const
		{
			for (int32 Index = 0; Index < Count; ++Index)
			{
				Frame(Dt);
			}
		}

		/** The curb controller's own tick (protected on it; a component's is not). */
		void CurbTick(float Dt = 1.0f / 30.0f) const { static_cast<UActorComponent*>(Curb)->TickComponent(Dt, LEVELTICK_All, nullptr); }

		/** How many commands the lifts, and every other motor, have been given in all. */
		int32 LiftPushes() const
		{
			int32 Count = 0;
			for (const FName& Id : Lifts())
			{
				Count += Log->CountFor(Id);
			}
			return Count;
		}
		int32 OtherPushes() const
		{
			int32 Count = 0;
			for (const TCHAR* Id : { TEXT("translator_l"), TEXT("translator_r"), TEXT("drive_l"), TEXT("drive_r"), TEXT("front_omni_l"), TEXT("front_omni_r") })
			{
				Count += Log->CountFor(Id);
			}
			return Count;
		}

		float Control(FName Id) const
		{
			float							Value = NAN;
			const IRammsControlContributor* Contributor = Level;
			return Contributor->ReadControl(Id, Value) ? Value : NAN;
		}
		EState	State() const { return static_cast<EState>(FMath::RoundToInt(Control(StateControlId()))); }
		FString Status() const
		{
			FText Words;
			static_cast<const IRammsControlContributor*>(Level)->ReadControlText(StatusControlId(), Words);
			return Words.ToString();
		}
	};

	/** Four made-up legs of that shape for stance_ground, their wheels' bottoms at the heights given (cm). */
	TArray<FLegReach, TInlineAllocator<4>> ShapeLegs(double DriveLeftBottom, double DriveRightBottom, double RearBottom, double FrontBottom)
	{
		TArray<FLegReach, TInlineAllocator<4>> Legs;
		auto								   Add = [&Legs](double X, double Y, double Radius, double Bottom, bool bRoll) {
			  FLegReach& Leg = Legs.AddDefaulted_GetRef();
			  Leg.xy = rammp::Vec2(X, Y);
			  Leg.radius_cm = Radius;
			  Leg.base_z = Leg.measured_z = Bottom + Radius;
			  Leg.min_z = Leg.base_z - 20.0;
			  Leg.max_z = Leg.base_z + 20.0;
			  Leg.roll = bRoll;
		};
		Add(DriveX, -DriveHalf, DriveRadius, DriveLeftBottom, true);
		Add(DriveX, DriveHalf, DriveRadius, DriveRightBottom, true);
		Add(RearX, 0.0, SmallRadius, RearBottom, false);
		Add(FrontX, 0.0, SmallRadius, FrontBottom, false);
		return Legs;
	}
	const double ShapeHalfTracks[4] = { 0.0, 0.0, RearHalf, FrontHalf };
} // namespace RammsLevelGen1Tests

// Catches: who stands judged from the lowest wheel bottom in the chassis' frame on a robot that stands nose up or
// nose down on the flat (the legs that carry then read as lifted); the ground taken through the wrong legs (a centre
// of mass on the other side of the drive axle rocks the robot onto the other pair); a pair taken for one wheel on the
// centre line (it then cannot hold the robot against roll, and the ground comes out rolled); and a robot that stands
// level in its own frame disturbed at all.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelStanceGround,
	"Ramms.Level.Allocate.StanceGroundIsWhereItRests",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelStanceGround::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	const FTuning	Tuning;
	const FVector2D Aft(27.5, 0.0);	 // between the rear pair and the drive wheels
	const FVector2D Fore(50.0, 0.0); // ahead of the drive wheels

	// The drive wheels 4.5 cm down, the rear pair 2 cm down, the front pair 4 cm up: on the flat it rests on the drive
	// wheels and the rear pair, the front pair in the air.
	{
		TArray<FLegReach, TInlineAllocator<4>> Legs = ShapeLegs(-4.5, -4.5, -2.0, 4.0);
		// By the lowest bottom alone only the drive wheels stand: the rear pair is 2.5 cm "up".
		rammp::level::support_mask(RammsLevel::ToLaw(Legs), {}, Tuning);
		TestFalse(TEXT("judged from the lowest wheel, the rear pair that carries reads as lifted"), Legs[Rear].support);
		TestTrue(TEXT("the ground it rests on is found"), rammp::level::stance_ground(RammsLevel::ToLaw(Legs), ShapeHalfTracks, RammsLevel::ToLaw(Aft)));
		rammp::level::support_mask(RammsLevel::ToLaw(Legs), {}, Tuning);
		TestTrue(TEXT("on the ground it rests on: both drive wheels and the rear pair stand"), Legs[DriveLeft].support && Legs[DriveRight].support && Legs[Rear].support);
		TestEqual(TEXT("... each carrying whole"), Legs[Rear].carry_share, 1.0, 1.0e-9);
		TestFalse(TEXT("... the front pair does not"), Legs[Front].support);
		// The ground under the front pair: the line from the rear's -2 at -30 through the drive's -4.5 at 40, at 70.
		const double GroundAtFront = -4.5 + (-4.5 - -2.0) / (DriveX - RearX) * (FrontX - DriveX);
		TestEqual(TEXT("... which is carried over it by its 4 cm and the stance's own lean"), Legs[Front].baseline_clearance_cm, 4.0 - GroundAtFront, 1.0e-6);
		TestEqual(TEXT("the ground under a leg that carries is its wheel bottom"), Legs[Rear].stance_ground_z, -2.0, 1.0e-9);
	}
	// The same wheels with the weight ahead of the drive wheels: it rocks onto the front pair, which is 4 cm up, and
	// the rear pair comes off the ground.
	{
		TArray<FLegReach, TInlineAllocator<4>> Legs = ShapeLegs(-4.5, -4.5, -2.0, 4.0);
		TestTrue(TEXT("weight forward: the ground is found"), rammp::level::stance_ground(RammsLevel::ToLaw(Legs), ShapeHalfTracks, RammsLevel::ToLaw(Fore)));
		rammp::level::support_mask(RammsLevel::ToLaw(Legs), {}, Tuning);
		TestTrue(TEXT("weight forward: the drive wheels and the front pair stand"), Legs[DriveLeft].support && Legs[DriveRight].support && Legs[Front].support);
		TestFalse(TEXT("... and the rear pair is in the air"), Legs[Rear].support);
	}
	// Every wheel down, the rear pair lowest and the drive wheels a little above the line from the rear to the front:
	// it rests on the two pairs (four wheels, which hold it against roll), the drive wheels just clear.
	{
		TArray<FLegReach, TInlineAllocator<4>> Legs = ShapeLegs(0.0, 0.0, -3.0, 0.0);
		TestTrue(TEXT("every wheel down: the ground is found"), rammp::level::stance_ground(RammsLevel::ToLaw(Legs), ShapeHalfTracks, RammsLevel::ToLaw(Aft)));
		rammp::level::support_mask(RammsLevel::ToLaw(Legs), {}, Tuning);
		const double Line = -3.0 + 3.0 * (DriveX - RearX) / (FrontX - RearX);
		TestEqual(TEXT("every wheel down: both drive wheels as far over the ground as each other"), Legs[DriveLeft].baseline_clearance_cm, Legs[DriveRight].baseline_clearance_cm, 1.0e-9);
		TestEqual(TEXT("... by their height over the line between the pairs"), Legs[DriveLeft].baseline_clearance_cm, 0.0 - Line, 1.0e-6);
		TestTrue(TEXT("... the pairs carry"), Legs[Rear].carry_share >= 1.0 - 1.0e-9 && Legs[Front].carry_share >= 1.0 - 1.0e-9);
		// Taken for single wheels on the centre line, the two pairs are a line: the ground then leans on one drive wheel.
		TArray<FLegReach, TInlineAllocator<4>> Single = ShapeLegs(0.0, 0.0, -3.0, 0.0);
		rammp::level::stance_ground(RammsLevel::ToLaw(Single), {}, RammsLevel::ToLaw(Aft));
		TestTrue(TEXT("(taken for single wheels the same legs rest rolled onto a drive wheel)"), FMath::Abs(Single[DriveLeft].stance_ground_z - Single[DriveRight].stance_ground_z) > 0.5);
	}
	// The drive wheels set apart in height (a roll correction in the stance): it rests on both and on one wheel of the
	// rear pair, and the pair's leg is on the ground at that wheel.
	{
		TArray<FLegReach, TInlineAllocator<4>> Legs = ShapeLegs(-2.5, -6.5, -2.0, 4.0);
		TestTrue(TEXT("drive wheels apart: the ground is found"), rammp::level::stance_ground(RammsLevel::ToLaw(Legs), ShapeHalfTracks, RammsLevel::ToLaw(Aft)));
		rammp::level::support_mask(RammsLevel::ToLaw(Legs), {}, Tuning);
		TestTrue(TEXT("drive wheels apart: three legs stand"), Legs[DriveLeft].support && Legs[DriveRight].support && Legs[Rear].support);
		TestEqual(TEXT("... the rear pair on the ground at one of its wheels"), Legs[Rear].baseline_clearance_cm, 0.0, 1.0e-6);
	}
	// A robot whose stance stands level: nothing to give, and nothing changes when it is given.
	{
		TArray<FLegReach, TInlineAllocator<4>> Level = ShapeLegs(-3.0, -3.0, -3.0, 1.0);
		TArray<FLegReach, TInlineAllocator<4>> Plain = Level;
		rammp::level::stance_ground(RammsLevel::ToLaw(Level), ShapeHalfTracks, RammsLevel::ToLaw(Aft));
		rammp::level::support_mask(RammsLevel::ToLaw(Level), {}, Tuning);
		rammp::level::support_mask(RammsLevel::ToLaw(Plain), {}, Tuning);
		for (int32 Leg = 0; Leg < 4; ++Leg)
		{
			TestTrue(FString::Printf(TEXT("a level stance, leg %d: the same with and without"), Leg),
				Level[Leg].support == Plain[Leg].support && FMath::IsNearlyEqual(Level[Leg].baseline_clearance_cm, Plain[Leg].baseline_clearance_cm, 1.0e-9) && Level[Leg].carry_share == Plain[Leg].carry_share);
		}
	}
	// A centre of mass no three wheels hold (the robot would tip): no ground, every leg's left at zero.
	{
		TArray<FLegReach, TInlineAllocator<4>> Legs = ShapeLegs(-4.5, -4.5, -2.0, 4.0);
		TestFalse(TEXT("a centre of mass beyond the wheels: no ground"), rammp::level::stance_ground(RammsLevel::ToLaw(Legs), ShapeHalfTracks, RammsLevel::ToLaw(FVector2D(120.0, 0.0))));
		TestTrue(TEXT("... and every leg's is zero"), Legs[0].stance_ground_z == 0.0 && Legs[1].stance_ground_z == 0.0 && Legs[2].stance_ground_z == 0.0 && Legs[3].stance_ground_z == 0.0);
	}
	return true;
}

// Catches: a pitch or a roll of the wrong sign, the two swapped, a reading that changes with a mirroring scale on the
// body, and a reading stamped with the clock's time where the pose is older.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAttitudeBodySigns,
	"Ramms.Level.Attitude.BodySigns",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAttitudeBodySigns::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R(/*bWithLevel=*/false);
	if (!TestTrue(TEXT("the made-up robot"), R.IsReady()))
	{
		return false;
	}
	FBodyAttitudeSource Source(*R.Base, *R.Curb);
	struct FPose
	{
		double Pitch, Roll, Yaw;
	};
	for (const FPose& Pose : { FPose{ 0.0, 0.0, 0.0 }, FPose{ 4.0, 0.0, 0.0 }, FPose{ 0.0, 3.0, 0.0 }, FPose{ -6.0, 2.5, 37.0 }, FPose{ 5.0, -4.0, -120.0 } })
	{
		for (const bool bMirrored : { false, true })
		{
			const FString Case = FString::Printf(TEXT("pitch %.1f roll %.1f yaw %.0f%s"), Pose.Pitch, Pose.Roll, Pose.Yaw, bMirrored ? TEXT(", the body scaled -1 across") : TEXT(""));
			R.YawDeg = Pose.Yaw;
			R.Origin = FVector(310.0, -45.0, 62.0);
			R.PoseAt(FVector2D(Pose.Pitch, Pose.Roll), bMirrored);
			FAttitude Read;
			if (!TestTrue(*(Case + TEXT(": read")), Source.Read(Read)))
			{
				return false;
			}
			// (Pitched and rolled at once, the rig's own pose is a few hundredths of a degree off the roll it was asked.)
			TestEqual(*(Case + TEXT(": nose up is a positive pitch")), Read.Deg.X, Pose.Pitch, 0.02);
			TestEqual(*(Case + TEXT(": the +Y side up is a positive roll")), Read.Deg.Y, Pose.Roll, Pose.Pitch != 0.0 && Pose.Roll != 0.0 ? 0.05 : 0.02);
			TestTrue(*(Case + TEXT(": where the chassis is")), Read.Position.Equals(R.Origin, 1.0e-6));
			const double Yaw = FMath::DegreesToRadians(Pose.Yaw);
			TestTrue(*(Case + TEXT(": its heading, level")), Read.Heading.Equals(FVector2D(FMath::Cos(Yaw), FMath::Sin(Yaw)), 1.0e-6));
		}
	}
	// The reading is as old as the pose it was made from.
	R.Log->SimTime = 12.0;
	R.Log->TransformTime = 11.95;
	FAttitude Read;
	TestTrue(TEXT("read on a backend with a clock"), Source.Read(Read));
	TestEqual(TEXT("the reading's time is the pose's, not the clock's"), Read.TimeSeconds, 11.95, 1.0e-9);
	return true;
}

// Catches: a leg's height not its table's at its lift's angle; an offset of the wrong sign or size on a lift (the
// height it was asked would not be the height it is told), or one that is not exactly nothing for no height asked;
// the wheels' places taken from the model and not from the bodies (a drive wheel its translator has moved would be
// levelled as if it had not); a pair that roll reaches; a travel past the motor's own range; a rate that is not the
// lift's speed through its table; and a translator or a wheel written.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelGen1PlantTable,
	"Ramms.Level.Gen1Plant.TableRoundTrip",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelGen1PlantTable::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R(/*bWithLevel=*/false);
	if (!TestTrue(TEXT("the made-up robot"), R.IsReady()))
	{
		return false;
	}
	TUniquePtr<IPlant> Plant = MakeGen1Plant(*R.Base, *R.Curb, R.Layer());
	FString			   Why;
	if (!TestTrue(*FString::Printf(TEXT("the plant finds the robot (%s)"), *Why), Plant->Resolve(Why)))
	{
		return false;
	}
	TArray<FName> Ids;
	Plant->LevelledMotorIds(Ids);
	TestTrue(TEXT("the four lifts are levelled, and nothing else"), Ids == FGen1Rig::Lifts());
	TestFalse(TEXT("no seat"), Plant->HasSeat());
	TestTrue(TEXT("the layer is taken"), R.Base->ClaimCommandOffsetLayer(R.Layer(), Ids));

	// The drive wheels where their translators have them: the left one 12 cm forward.
	R.TranslatorCm[0] = 12.0;
	R.Pose();
	FPlantLegs Legs;
	if (!TestTrue(TEXT("the legs are measured"), Plant->MeasureLegs(Legs)) || !TestEqual(TEXT("four legs"), Legs.Num(), 4))
	{
		return false;
	}
	TestTrue(TEXT("the left drive wheel where its translator has it"), RammsLevel::FromLaw(Legs[DriveLeft].xy).Equals(FVector2D(DriveX + 12.0, -DriveHalf), 1.0e-6));
	TestTrue(TEXT("the right one where it was"), RammsLevel::FromLaw(Legs[DriveRight].xy).Equals(FVector2D(DriveX, DriveHalf), 1.0e-6));
	TestTrue(TEXT("the rear pair at the middle of its two wheels"), RammsLevel::FromLaw(Legs[Rear].xy).Equals(FVector2D(RearX, 0.0), 1.0e-6));
	TestTrue(TEXT("the front pair at the middle of its two"), RammsLevel::FromLaw(Legs[Front].xy).Equals(FVector2D(FrontX, 0.0), 1.0e-6));
	TestTrue(TEXT("roll reaches the drive legs only"), Legs[DriveLeft].roll && Legs[DriveRight].roll && !Legs[Rear].roll && !Legs[Front].roll);
	// Heights: the table's at the baseline, with the wheel's radius.
	TestEqual(TEXT("a drive leg's height: its table's at its command, and its radius"), Legs[DriveLeft].base_z, DriveHeight(StanceElevator) + DriveRadius, 1.0e-4);
	TestEqual(TEXT("the rear pair's"), Legs[Rear].base_z, RearHeight(StanceRear) + SmallRadius, 1.0e-4);
	TestEqual(TEXT("the front pair's"), Legs[Front].base_z, FrontHeight(StanceFront) + SmallRadius, 1.0e-4);
	TestEqual(TEXT("measured where the joint is"), Legs[DriveRight].measured_z, Legs[DriveRight].base_z, 1.0e-6);
	// Travel: the table's, cut to the motor's own range (the elevators' +-0.6 of the table's +-0.7; the rear lift's
	// -0.4 of the table's -0.5).
	TestEqual(TEXT("a drive leg's lowest: its motor's range, not the table's end"), Legs[DriveLeft].min_z, DriveHeight(0.6) + DriveRadius, 1.0e-4);
	TestEqual(TEXT("a drive leg's highest"), Legs[DriveLeft].max_z, DriveHeight(-0.6) + DriveRadius, 1.0e-4);
	TestEqual(TEXT("the rear pair's highest: its motor's range"), Legs[Rear].max_z, RearHeight(-0.4) + SmallRadius, 1.0e-4);
	// Rates: the lift's speed through its table.
	TestEqual(TEXT("a drive leg's rate: 18 deg/s through 30 cm a radian"), Legs[DriveLeft].max_rate_cm_s, FMath::DegreesToRadians(18.0) * DrivePerRad, 1.0e-2);
	TestEqual(TEXT("the rear pair's: 26 deg/s through 20"), Legs[Rear].max_rate_cm_s, FMath::DegreesToRadians(26.0) * PairPerRad, 1.0e-2);
	TestEqual(TEXT("the front pair's: 30 deg/s through 20"), Legs[Front].max_rate_cm_s, FMath::DegreesToRadians(30.0) * PairPerRad, 1.0e-2);

	// No height asked is exactly no offset.
	const int32 Before = R.Log->Pushes.Num();
	Plant->ApplyOffsets(TArray<double>{ 0.0, 0.0, 0.0, 0.0 });
	for (const FName& Id : Ids)
	{
		TestTrue(*FString::Printf(TEXT("no height asked of %s is exactly no offset"), *Id.ToString()), R.Base->GetMotorCommandOffset(Id) == 0.0f);
	}
	// Heights asked: each lift is told the angle its table has for that height.
	const double Asked[4] = { 2.0, -1.5, 3.0, -2.5 };
	Plant->ApplyOffsets(MakeArrayView(Asked));
	for (int32 Leg = 0; Leg < 4; ++Leg)
	{
		TestEqual(*FString::Printf(TEXT("leg %d is told to the height asked"), Leg), R.Dz(Leg), Asked[Leg], 2.0e-3);
		TestTrue(*FString::Printf(TEXT("leg %d's own command stays"), Leg), SameBits(R.Baseline(Ids[Leg]), Leg == Rear ? StanceRear : Leg == Front ? StanceFront
																																				   : StanceElevator));
	}
	TestTrue(TEXT("a leg drawn up is a lift turned back (its table falls as its angle rises)"), R.Base->GetMotorCommandOffset(ElevatorL) < 0.0f && R.Base->GetMotorCommandOffset(ElevatorR) > 0.0f);
	// Past its travel: told to the end, and no further.
	const double Far[4] = { 40.0, 0.0, 0.0, 0.0 };
	Plant->ApplyOffsets(MakeArrayView(Far));
	TestEqual(TEXT("asked past its travel a lift goes to its end"), R.Effective(ElevatorL), -0.6f, 1.0e-4f);
	R.Tick();
	TestEqual(TEXT("neither translator nor any wheel was written"), R.OtherPushes(), 0);
	TestTrue(TEXT("(the lifts were)"), R.Log->Pushes.Num() > Before);

	// The frame's underside: four corners at the height the reference pose has them, each asking the tuning's clearance.
	FTuning Tuning;
	Tuning.min_belly_clearance_cm = 4.0;
	FPlantPoints Points;
	Plant->ClearancePoints(Tuning, Points);
	if (TestEqual(TEXT("four underside points"), Points.Num(), 4))
	{
		double MinX = 1.0e6, MaxX = -1.0e6, MaxY = 0.0;
		for (const FClearancePoint& Point : Points)
		{
			MinX = FMath::Min(MinX, Point.xy.x());
			MaxX = FMath::Max(MaxX, Point.xy.x());
			MaxY = FMath::Max(MaxY, FMath::Abs(Point.xy.y()));
			TestEqual(TEXT("an underside point at the frame's height over the reference ground"), Point.underside_z, 5.0, 1.0e-6);
			TestEqual(TEXT("... asking the tuning's clearance"), Point.min_cm, 4.0, 1.0e-9);
		}
		TestTrue(TEXT("the frame's box: from its back to its front, its half width either side"), FMath::IsNearlyEqual(MinX, -5.0) && FMath::IsNearlyEqual(MaxX, 55.0) && FMath::IsNearlyEqual(MaxY, 15.0));
	}
	return true;
}

// Catches: the plant leaving who stands to the lowest wheel bottom (this stance's rear pair, which carries, is then
// "lifted": two legs stand and the integral never runs); a ground worked out with the weight in the wrong place (the
// drive assemblies not taken where their translators have them, the chassis' own on its middle line where the curb
// controller has it across); and a hand-back's stance judged on the ground of the pose it is not in.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelGen1PlantStands,
	"Ramms.Level.Gen1Plant.StandsOnTheGroundItRestsOn",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelGen1PlantStands::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R(/*bWithLevel=*/false);
	if (!TestTrue(TEXT("the made-up robot"), R.IsReady()))
	{
		return false;
	}
	TUniquePtr<IPlant> Plant = MakeGen1Plant(*R.Base, *R.Curb, R.Layer());
	FString			   Why;
	if (!TestTrue(TEXT("the plant finds the robot"), Plant->Resolve(Why)))
	{
		return false;
	}
	const FTuning Tuning;
	FPlantLegs	  Legs;
	TestTrue(TEXT("measured"), Plant->MeasureLegs(Legs));
	rammp::level::support_mask(RammsLevel::ToLaw(Legs), {}, Tuning);
	TestTrue(TEXT("in the stance: both drive wheels and the rear pair stand"), Legs[DriveLeft].support && Legs[DriveRight].support && Legs[Rear].support);
	TestFalse(TEXT("... and the raised front pair does not"), Legs[Front].support);
	TestTrue(TEXT("... carried clear by more than its 4 cm (the stance leans nose up)"), Legs[Front].baseline_clearance_cm > 8.0);

	// The translators take the drive wheels 30 cm aft: the weight is then ahead of them, and with the front pair let
	// down the robot rests on the drive wheels and the front pair.
	R.TranslatorCm[0] = R.TranslatorCm[1] = -30.0;
	R.Base->SetMotorCommand(FrontArm, 0.15f);
	R.Tick();
	R.Pose();
	TestTrue(TEXT("measured again"), Plant->MeasureLegs(Legs));
	rammp::level::support_mask(RammsLevel::ToLaw(Legs), {}, Tuning);
	TestTrue(TEXT("drive wheels aft, the front pair down: it stands on the drive wheels and the front pair"), Legs[DriveLeft].support && Legs[DriveRight].support && Legs[Front].support);
	TestFalse(TEXT("... the rear pair off the ground"), Legs[Rear].support);

	// The drive assemblies are a good part of the weight, and go with their wheels. Here the chassis' own weight is
	// 5 cm ahead of drive wheels the translators have taken 20 cm forward, and the two assemblies are on their hubs:
	// the weight is ahead of the drive wheels, and the robot rests on them and the front pair. (Counted where the
	// model has the hubs with the translators at zero, the assemblies would put the weight behind the drive wheels.)
	R.TranslatorCm[0] = R.TranslatorCm[1] = 20.0;
	R.Curb->Config.FixedComAheadCm = static_cast<float>(DriveX + 20.0 + 5.0);
	R.Curb->Config.DriveAssemblyMassKg = 20.0f;
	R.Pose();
	TestTrue(TEXT("measured with the drive wheels forward"), Plant->MeasureLegs(Legs));
	rammp::level::support_mask(RammsLevel::ToLaw(Legs), {}, Tuning);
	TestTrue(TEXT("drive wheels forward, the weight just ahead of them: it stands on the drive wheels and the front pair"), Legs[DriveLeft].support && Legs[DriveRight].support && Legs[Front].support && !Legs[Rear].support);
	R.Curb->Config.FixedComAheadCm = 25.0f;
	R.Curb->Config.DriveAssemblyMassKg = 10.0f;
	R.Base->SetMotorCommand(FrontArm, StanceFront);

	// Back in the stance, and a pose that is the stance with a plane on it (as a fold leaves the lifts' commands): who
	// stands in the STANCE is judged on the ground the stance rests on.
	R.TranslatorCm[0] = R.TranslatorCm[1] = 0.0;
	R.Stand();
	// The chassis' weight where the curb controller has it across (its FixedComRightCm): carried far past the wheels'
	// track, no three wheels hold it and no ground is found.
	{
		TestTrue(TEXT("measured in the stance"), Plant->MeasureLegs(Legs));
		const FPlantLegs Middle = Legs;
		R.Curb->Config.FixedComRightCm = 200.0f;
		TestTrue(TEXT("measured with the chassis' weight far across"), Plant->MeasureLegs(Legs));
		bool bMiddle = false, bAcross = false;
		for (int32 Leg = 0; Leg < 4; ++Leg)
		{
			bMiddle |= Middle[Leg].stance_ground_z != 0.0;
			bAcross |= Legs[Leg].stance_ground_z != 0.0;
		}
		TestTrue(TEXT("(in the stance the ground it rests on is not the chassis' own plane)"), bMiddle);
		TestFalse(TEXT("the chassis' weight 200 cm across, past every wheel: no three wheels hold it, no ground"), bAcross);
		R.Curb->Config.FixedComRightCm = 0.0f;
	}
	const double StanceZ[4] = { DriveHeight(StanceElevator) + DriveRadius, DriveHeight(StanceElevator) + DriveRadius, RearHeight(StanceRear) + SmallRadius, FrontHeight(StanceFront) + SmallRadius };
	// A 5 deg nose-down plane in the commands: the drive legs let down, the rear pair drawn up.
	R.Base->SetMotorCommand(ElevatorL, StanceElevator + 0.1f);
	R.Base->SetMotorCommand(ElevatorR, StanceElevator + 0.1f);
	R.Base->SetMotorCommand(RearLift, StanceRear - 0.15f);
	R.Tick();
	TestTrue(TEXT("measured in the pose"), Plant->MeasureLegs(Legs));
	FPlantLegs InStance = Legs;
	for (int32 Leg = 0; Leg < 4; ++Leg)
	{
		InStance[Leg].base_z = StanceZ[Leg];
	}
	FPlantLegs OnThePosesGround = InStance;
	rammp::level::support_mask(RammsLevel::ToLaw(OnThePosesGround), {}, Tuning);
	TestFalse(TEXT("(on the pose's ground the stance's legs do not all read as standing)"), OnThePosesGround[DriveLeft].support && OnThePosesGround[Rear].support);
	Plant->RestLegsAt(MakeArrayView(StanceZ), InStance);
	rammp::level::support_mask(RammsLevel::ToLaw(InStance), {}, Tuning);
	TestTrue(TEXT("on the stance's own ground: both drive wheels and the rear pair stand in it"), InStance[DriveLeft].support && InStance[DriveRight].support && InStance[Rear].support && !InStance[Front].support);
	return true;
}

// Catches: a fold that tells a lift anything, or leaves an offset on; an unfold that is not exact; the heights before
// a fold forgotten; and a rebase that steps a lift, or leaves offsets that are not the heights taken out. (That the
// lift controller is told its lifts' commands moved under it is Ramms.Level.Assist.Gen1.LiftsJoggedByTheirRiderUnderThePlane's.)
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelGen1PlantFold,
	"Ramms.Level.Gen1Plant.FoldUnfoldAndRebase",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelGen1PlantFold::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R(/*bWithLevel=*/false);
	if (!TestTrue(TEXT("the made-up robot"), R.IsReady()))
	{
		return false;
	}
	TUniquePtr<IPlant> Plant = MakeGen1Plant(*R.Base, *R.Curb, R.Layer());
	FString			   Why;
	TArray<FName>	   Ids;
	if (!TestTrue(TEXT("the plant finds the robot"), Plant->Resolve(Why)))
	{
		return false;
	}
	Plant->LevelledMotorIds(Ids);
	TestTrue(TEXT("the layer is taken"), R.Base->ClaimCommandOffsetLayer(R.Layer(), Ids));
	FPlantLegs Legs;
	Plant->MeasureLegs(Legs);
	const double Asked[4] = { 2.0, -1.5, 3.0, -2.5 };
	Plant->ApplyOffsets(MakeArrayView(Asked));
	R.Tick();
	TMap<FName, float> Told, Offsets;
	for (const FName& Id : Ids)
	{
		Told.Add(Id, R.Effective(Id));
		Offsets.Add(Id, R.Base->GetMotorCommandOffset(Id));
	}
	const int32 Before = R.LiftPushes();

	// Fold: what each lift is told stays, to the bit; it is all its own command now.
	Plant->Fold();
	R.Tick();
	for (const FName& Id : Ids)
	{
		TestTrue(*FString::Printf(TEXT("fold: %s is told what it was, to the bit"), *Id.ToString()), SameBits(R.Effective(Id), Told[Id]));
		TestTrue(*FString::Printf(TEXT("fold: %s's own command is that now"), *Id.ToString()), SameBits(R.Baseline(Id), Told[Id]) && R.Base->GetMotorCommandOffset(Id) == 0.0f);
	}
	TestEqual(TEXT("fold: no lift was told anything"), R.LiftPushes(), Before);
	// The heights from before the fold are remembered: the stance's.
	FLegValues Folded;
	if (TestTrue(TEXT("the heights before the fold are remembered"), Plant->FoldedHeights(Folded)) && TestEqual(TEXT("... four"), rammp::count(Folded), 4))
	{
		TestEqual(TEXT("... a drive leg's: the stance's"), Folded[DriveLeft], DriveHeight(StanceElevator) + DriveRadius, 1.0e-4);
		TestEqual(TEXT("... the rear pair's"), Folded[Rear], RearHeight(StanceRear) + SmallRadius, 1.0e-4);
		TestEqual(TEXT("... the front pair's"), Folded[Front], FrontHeight(StanceFront) + SmallRadius, 1.0e-4);
	}
	// Unfold, nothing written since: exactly as it was.
	TestTrue(TEXT("unfold, nothing written since"), Plant->Unfold());
	for (const FName& Id : Ids)
	{
		TestTrue(*FString::Printf(TEXT("unfold: %s's offset as it was, to the bit"), *Id.ToString()), SameBits(R.Base->GetMotorCommandOffset(Id), Offsets[Id]));
		TestTrue(*FString::Printf(TEXT("unfold: %s told what it was"), *Id.ToString()), SameBits(R.Effective(Id), Told[Id]));
	}
	TestFalse(TEXT("a second unfold has nothing to undo"), Plant->Unfold());
	// Folded again, then a lift written by whoever took them: the fold stands.
	Plant->Fold();
	R.Base->SetMotorCommand(RearLift, 0.05f);
	TestFalse(TEXT("unfold after a lift was written: refused"), Plant->Unfold());
	R.Tick();

	// Rebase: each leg's own command moved to a height, what it is told staying; the rest is its offset.
	Plant->MeasureLegs(Legs);
	TMap<FName, float> ToldNow;
	for (const FName& Id : Ids)
	{
		ToldNow.Add(Id, R.Effective(Id));
	}
	const double Stance[4] = { DriveHeight(StanceElevator) + DriveRadius, DriveHeight(StanceElevator) + DriveRadius, RearHeight(StanceRear) + SmallRadius, FrontHeight(StanceFront) + SmallRadius };
	FLegValues	 Left;
	const int32	 BeforeRebase = R.LiftPushes();
	if (TestTrue(TEXT("rebase to the stance's heights"), Plant->RebaseLegs(MakeArrayView(Stance), Left)) && TestEqual(TEXT("... four offsets left"), rammp::count(Left), 4))
	{
		R.Tick();
		for (int32 Leg = 0; Leg < 4; ++Leg)
		{
			TestTrue(*FString::Printf(TEXT("rebase: leg %d is told what it was"), Leg), FMath::IsNearlyEqual(R.Effective(Ids[Leg]), ToldNow[Ids[Leg]], 1.0e-6f));
			TestEqual(*FString::Printf(TEXT("rebase: leg %d's own command is the stance's height"), Leg), R.Height(Leg, false) + (Leg <= DriveRight ? DriveRadius : SmallRadius), Stance[Leg], 2.0e-3);
			TestEqual(*FString::Printf(TEXT("rebase: leg %d's offset is the height taken out"), Leg), Left[Leg], R.Dz(Leg), 1.0e-4);
		}
		TestEqual(TEXT("rebase: no lift was told anything"), R.LiftPushes(), BeforeRebase);
	}
	return true;
}

// Catches: the backstop for a take-over nobody announced putting an offset into a command that was rewritten since
// the tick before (that command is where its writer wants the lift: the offset on top of it would be an error), or
// dropping one from a command that was not (the lift would step back by the whole plane); and a lift whose offset
// was cleared under the plant not noticed, so that it would be told its command bare.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelGen1PlantBackstop,
	"Ramms.Level.Gen1Plant.BackstopFoldsOrDropsAndALostOffsetIsSeen",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelGen1PlantBackstop::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R(/*bWithLevel=*/false);
	if (!TestTrue(TEXT("the made-up robot"), R.IsReady()))
	{
		return false;
	}
	TUniquePtr<IPlant> Plant = MakeGen1Plant(*R.Base, *R.Curb, R.Layer());
	FString			   Why;
	TArray<FName>	   Ids;
	if (!TestTrue(TEXT("the plant finds the robot"), Plant->Resolve(Why)))
	{
		return false;
	}
	Plant->LevelledMotorIds(Ids);
	TestTrue(TEXT("the layer is taken"), R.Base->ClaimCommandOffsetLayer(R.Layer(), Ids));
	FPlantLegs Legs;
	Plant->MeasureLegs(Legs);
	const double Asked[4] = { 2.0, -1.5, 3.0, -2.5 };
	Plant->ApplyOffsets(MakeArrayView(Asked));
	R.Tick();
	Plant->MeasureLegs(Legs);
	TestFalse(TEXT("every lift carries the offset it was given"), Plant->OffsetsLost());

	// Something clears one lift's offset under the plant.
	const float Given = R.Base->GetMotorCommandOffset(ElevatorR);
	R.Base->SetMotorCommandOffset(ElevatorR, 0.0f, R.Layer());
	Plant->MeasureLegs(Legs);
	TestTrue(TEXT("a lift whose offset was cleared is seen"), Plant->OffsetsLost());
	Plant->ApplyOffsets(MakeArrayView(Asked));
	TestTrue(TEXT("... and has it again once the offsets are applied"), SameBits(R.Base->GetMotorCommandOffset(ElevatorR), Given));
	R.Tick();
	Plant->MeasureLegs(Legs);
	TestFalse(TEXT("... nothing lost any more"), Plant->OffsetsLost());

	// A mode takes the lifts without a word: it has rewritten the rear lift's command this tick, and not the others.
	TMap<FName, float> Told;
	for (const FName& Id : Ids)
	{
		Told.Add(Id, R.Effective(Id));
	}
	R.Base->SetMotorCommand(RearLift, 0.07f);
	Plant->MeasureLegs(Legs);
	const int32 Before = R.LiftPushes();
	int32		Folded = 0, Dropped = 0;
	Plant->FoldOrZero(Folded, Dropped);
	TestEqual(TEXT("three lifts' offsets went into their commands"), Folded, 3);
	TestEqual(TEXT("one was dropped"), Dropped, 1);
	for (const FName& Id : Ids)
	{
		TestTrue(*FString::Printf(TEXT("%s carries no offset any more"), *Id.ToString()), R.Base->GetMotorCommandOffset(Id) == 0.0f);
		if (Id == RearLift)
		{
			TestTrue(TEXT("the rewritten rear lift's command is as its writer left it"), SameBits(R.Baseline(Id), 0.07f));
		}
		else
		{
			TestTrue(*FString::Printf(TEXT("%s, not rewritten: its command is now what it was told, to the bit"), *Id.ToString()), SameBits(R.Baseline(Id), Told[Id]));
		}
	}
	TestEqual(TEXT("no lift was told anything by it"), R.LiftPushes(), Before);
	return true;
}

// Catches: the component not finding a robot of this kind (no plant: it cannot be levelled), a pitch or a roll
// correction of the wrong sign on the lifts (the base would run away from level), roll given to a pair, the roll
// allowed (6 deg) not kept to, and a translator or a wheel written by levelling.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAssistGen1Levels,
	"Ramms.Level.Assist.Gen1.LevelsPitchAndRollOnTheLifts",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAssistGen1Levels::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	{
		FGen1Rig R;
		if (!TestTrue(TEXT("the made-up robot with a level assist"), R.IsReady() && R.Level != nullptr && R.Level->HasBegunPlay()))
		{
			return false;
		}
		// On the flat its stance stands two degrees nose up; switched on, that goes too.
		R.Frames(3);
		TestEqual(TEXT("off: the stance's own lean"), R.AttitudeDeg().X, FMath::RadiansToDegrees(FMath::Atan(2.5 / 70.0)), 1.0e-3);
		TestEqual(TEXT("off: nothing told"), R.LiftPushes(), 4);
		R.Level->SetAssistEnabled(true);
		R.Frames(240);
		TestTrue(*FString::Printf(TEXT("on the flat: levelling (state %d, '%s')"), static_cast<int32>(R.State()), *R.Status()), R.State() == EState::ACTIVE);
		TestTrue(*FString::Printf(TEXT("on the flat: level (%.3f, %.3f deg)"), R.AttitudeDeg().X, R.AttitudeDeg().Y), R.AttitudeDeg().Size() <= 0.1);

		// A grade with a cross fall.
		R.GroundDeg = FVector2D(3.0, -2.0);
		R.Pose();
		R.Frames(300);
		TestTrue(*FString::Printf(TEXT("on (3, -2) deg: level (%.3f, %.3f deg)"), R.AttitudeDeg().X, R.AttitudeDeg().Y), R.AttitudeDeg().Size() <= 0.1);
		// Nose up: the drive legs drawn up against the rear pair. +Y side down: the +Y drive leg let down, the other up.
		TestTrue(TEXT("the nose brought down: the drive legs drawn up against the rear pair"), 0.5 * (R.Dz(DriveLeft) + R.Dz(DriveRight)) - R.Dz(Rear) > 3.0);
		TestTrue(TEXT("the +Y side brought up: its drive leg let down, the other drawn up"), R.Dz(DriveRight) < R.Dz(DriveLeft) - 1.5);
		TestEqual(TEXT("the ride height kept: the standing legs' offsets about nothing"), (R.Dz(DriveLeft) + R.Dz(DriveRight) + R.Dz(Rear)) / 3.0, 0.0, 0.05);
		TestEqual(TEXT("neither translator nor any wheel was written"), R.OtherPushes(), 0);
	}
	{
		// Across a slope alone: the roll is the two elevators', and the pairs are left where they are.
		FGen1Rig R;
		R.GroundDeg = FVector2D(-FMath::RadiansToDegrees(FMath::Atan(2.5 / 70.0)), 4.0);
		R.Pose();
		R.Level->SetAssistEnabled(true);
		R.Frames(300);
		TestTrue(*FString::Printf(TEXT("across 4 deg: level (%.3f, %.3f deg)"), R.AttitudeDeg().X, R.AttitudeDeg().Y), R.AttitudeDeg().Size() <= 0.1);
		TestEqual(TEXT("across 4 deg: the +Y drive leg drawn up by half the track at that roll"), R.Dz(DriveRight), DriveHalf * FMath::Tan(FMath::DegreesToRadians(4.0)), 0.1);
		TestEqual(TEXT("... the other let down as far"), R.Dz(DriveLeft), -DriveHalf * FMath::Tan(FMath::DegreesToRadians(4.0)), 0.1);
		TestTrue(*FString::Printf(TEXT("... and neither pair moved for it (%.3f, %.3f cm)"), R.Dz(Rear), R.Dz(Front)), FMath::Abs(R.Dz(Rear)) <= 0.05 && FMath::Abs(R.Dz(Front)) <= 0.05);
	}
	{
		// Across more than the roll allowed: held at 6 deg, the rest left, and said.
		FGen1Rig R;
		R.GroundDeg = FVector2D(-FMath::RadiansToDegrees(FMath::Atan(2.5 / 70.0)), -9.0);
		R.Pose();
		R.Level->SetAssistEnabled(true);
		R.Frames(450);
		const double RollGiven = FMath::RadiansToDegrees(FMath::Atan((R.Dz(DriveRight) - R.Dz(DriveLeft)) / (2.0 * DriveHalf)));
		TestEqual(TEXT("across 9 deg: the roll correction held at the 6 allowed"), RollGiven, -6.0, 0.1);
		TestEqual(TEXT("... the base left the other 3"), R.AttitudeDeg().Y, -3.0, 0.15);
		TestTrue(*FString::Printf(TEXT("... and it says so ('%s')"), *R.Status()), R.Status().Contains(TEXT("reach")));
	}
	return true;
}

// Catches: a crossing that reads its lifts' commands before the level assist has put its plane into them (it would
// start from the stance, and step every lift by the plane on its first write); one that tells the level assist only
// once it has begun, a tick after its drive mode took the lifts (the level assist's own tick then takes the mode for a
// take-over nobody announced, and the commands as they were are lost to the hand-back); a hand-back that leaves the
// plane in the lifts' commands (switching off would not give the stance back, and the lift controller would hold the
// tilted pose as the rider's); a hand-back made after the mode is switched; and any lift told anything by either.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAssistGen1Crossing,
	"Ramms.Level.Assist.Gen1.CrossingTakesTheLiftsAndHandsThemBack",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAssistGen1Crossing::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R;
	if (!TestTrue(TEXT("the made-up robot with a level assist"), R.IsReady() && R.Level != nullptr))
	{
		return false;
	}
	IRammsDriveMode* CurbMode = R.Curb;
	IRammsDriveMode* DriveMode = R.Drive;
	R.GroundDeg = FVector2D(3.0, -2.0);
	R.Pose();
	R.Level->SetAssistEnabled(true);
	R.Frames(300);
	const TArray<FName> Ids = FGen1Rig::Lifts();
	if (!TestTrue(TEXT("levelled on the slope"), R.State() == EState::ACTIVE && R.AttitudeDeg().Size() <= 0.1))
	{
		return false;
	}
	TMap<FName, float> Told, Offsets;
	for (const FName& Id : Ids)
	{
		Told.Add(Id, R.Effective(Id));
		Offsets.Add(Id, R.Base->GetMotorCommandOffset(Id));
	}
	TestTrue(TEXT("(with offsets on the lifts)"), FMath::Abs(Offsets[ElevatorL]) > 0.02f && FMath::Abs(Offsets[RearLift]) > 0.02f);
	const int32 Before = R.LiftPushes();

	// A crossing is committed: the curb mode has the robot from here, and begins on its next tick.
	FString Why;
	if (!TestTrue(*FString::Printf(TEXT("a crossing is committed (%s)"), *Why), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why)))
	{
		return false;
	}
	TestTrue(TEXT("the curb mode has the robot"), CurbMode->IsDriveModeActive() && !DriveMode->IsDriveModeActive());
	TestTrue(TEXT("the level assist stands by from the moment it is committed"), R.State() == EState::YIELDED);
	for (const FName& Id : Ids)
	{
		TestTrue(*FString::Printf(TEXT("committed: %s's own command is what it was told, to the bit, with nothing on top"), *Id.ToString()),
			SameBits(R.Baseline(Id), Told[Id]) && R.Base->GetMotorCommandOffset(Id) == 0.0f);
	}
	// The frame between the commit and the crossing's first tick: the level assist's own tick sees the curb mode with
	// the lifts, and has already been told.
	R.Frame();
	TestTrue(TEXT("a frame on: standing by still"), R.State() == EState::YIELDED);
	// The crossing begins: it finds each lift at the levelled pose, each elevator's own.
	R.CurbTick();
	TestEqual(TEXT("the crossing found the left elevator where levelling had it"), FRammsRammpGen1CurbTestAccess::StartCommand(*R.Curb, FRammsRammpGen1CurbTestAccess::ElevatorL), Told[ElevatorL], 1.0e-6f);
	TestEqual(TEXT("... the right one at its own"), FRammsRammpGen1CurbTestAccess::StartCommand(*R.Curb, FRammsRammpGen1CurbTestAccess::ElevatorR), Told[ElevatorR], 1.0e-6f);
	TestEqual(TEXT("... the rear lift"), FRammsRammpGen1CurbTestAccess::StartCommand(*R.Curb, FRammsRammpGen1CurbTestAccess::RearLiftLift), Told[RearLift], 1.0e-6f);
	TestEqual(TEXT("... the front arm"), FRammsRammpGen1CurbTestAccess::StartCommand(*R.Curb, FRammsRammpGen1CurbTestAccess::FrontArmLift), Told[FrontArm], 1.0e-6f);
	TestTrue(TEXT("(the two elevators apart: the roll is in them)"), FMath::Abs(Told[ElevatorL] - Told[ElevatorR]) > 0.02f);
	R.Frame();
	TestEqual(TEXT("no lift was told anything by the take-over"), R.LiftPushes(), Before);

	// The crossing ends with every lift back where it found it (here: never moved), and hands the robot back.
	if (FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb))
	{
		FRammsRammpGen1CurbTestAccess::Finish(*R.Curb, /*bAborted=*/false, TEXT("the test's crossing is over"));
	}
	R.CurbTick();
	TestTrue(TEXT("the robot is handed back to the differential mode"), DriveMode->IsDriveModeActive() && !CurbMode->IsDriveModeActive());
	TestTrue(*FString::Printf(TEXT("levelling again at once (state %d)"), static_cast<int32>(R.State())), R.State() == EState::ACTIVE);
	// The plane is back out of the lifts' commands: each lift's own command is the stance's, its offset the plane's.
	TestEqual(TEXT("the elevators' own commands are the stance's again"), R.Baseline(ElevatorL), StanceElevator, 2.0e-4f);
	TestEqual(TEXT("... both"), R.Baseline(ElevatorR), StanceElevator, 2.0e-4f);
	TestEqual(TEXT("... the rear lift's"), R.Baseline(RearLift), StanceRear, 2.0e-4f);
	TestEqual(TEXT("... the front arm's"), R.Baseline(FrontArm), StanceFront, 2.0e-4f);
	for (const FName& Id : Ids)
	{
		TestTrue(*FString::Printf(TEXT("handed back: %s is told what it was"), *Id.ToString()), FMath::IsNearlyEqual(R.Effective(Id), Told[Id], 1.0e-6f));
	}
	TestEqual(TEXT("no lift was told anything by the hand-back"), R.LiftPushes(), Before);
	R.Frames(60);
	TestTrue(*FString::Printf(TEXT("level a while on (%.3f deg)"), R.AttitudeDeg().Size()), R.AttitudeDeg().Size() <= 0.1);
	// Switched off, the stance comes back exactly.
	R.Level->SetAssistEnabled(false);
	R.Frames(400);
	TestTrue(TEXT("switched off: off"), R.State() == EState::OFF);
	for (const FName& Id : Ids)
	{
		TestEqual(*FString::Printf(TEXT("switched off: %s back at the stance"), *Id.ToString()), R.Effective(Id), Id == RearLift ? StanceRear : Id == FrontArm ? StanceFront
																																							   : StanceElevator,
			2.0e-4f);
	}
	return true;
}

// Catches: a hand-back from a crossing that left the lifts moved (stopped part way, the chassis raised for the curb)
// starting again from nothing or stepping a lift, where the plane the pose makes over the stance is taken up and
// levelled on from; a second crossing started while the first's mode still holds the lifts counted as a take-over
// inside a take-over (the one hand-back would then end only the inner one, and levelling never come back); and a
// crossing after the curb mode was left by hand finding the level assist never told.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAssistGen1CrossingMoved,
	"Ramms.Level.Assist.Gen1.CrossingThatMovedTheLiftsIsLevelledOnFrom",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAssistGen1CrossingMoved::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R;
	if (!TestTrue(TEXT("the made-up robot with a level assist"), R.IsReady() && R.Level != nullptr))
	{
		return false;
	}
	IRammsDriveMode* CurbMode = R.Curb;
	IRammsDriveMode* DriveMode = R.Drive;
	R.GroundDeg = FVector2D(3.0, -2.0);
	R.Pose();
	R.Level->SetAssistEnabled(true);
	R.Frames(300);
	const TArray<FName> Ids = FGen1Rig::Lifts();
	if (!TestTrue(TEXT("levelled on the slope"), R.State() == EState::ACTIVE && R.AttitudeDeg().Size() <= 0.1))
	{
		return false;
	}
	FString Why;
	TestTrue(TEXT("a crossing is committed"), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why));
	R.Frame();
	R.CurbTick();
	// The crossing raises the chassis for the curb (both elevators let down further) and trims its rear lift, then
	// stops where it is.
	R.Base->SetMotorCommand(ElevatorL, R.Baseline(ElevatorL) + 0.05f);
	R.Base->SetMotorCommand(ElevatorR, R.Baseline(ElevatorR) + 0.05f);
	R.Base->SetMotorCommand(RearLift, R.Baseline(RearLift) + 0.02f);
	R.Frame();
	TestTrue(TEXT("standing by through the crossing"), R.State() == EState::YIELDED);
	FRammsRammpGen1CurbTestAccess::Finish(*R.Curb, /*bAborted=*/true, TEXT("the test's crossing stopped"));
	// Begun again where it stopped, while this mode still has the lifts: one take-over still, not two.
	TestTrue(TEXT("a crossing is committed again where the first stopped"), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why));
	R.Frame();
	R.CurbTick();
	if (FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb))
	{
		FRammsRammpGen1CurbTestAccess::Finish(*R.Curb, /*bAborted=*/true, TEXT("the test's second crossing stopped"));
	}
	TMap<FName, float> Told;
	for (const FName& Id : Ids)
	{
		Told.Add(Id, R.Effective(Id));
	}
	const int32 Before = R.LiftPushes();
	R.CurbTick();
	TestTrue(TEXT("the robot is handed back"), DriveMode->IsDriveModeActive() && !CurbMode->IsDriveModeActive());
	TestTrue(*FString::Printf(TEXT("levelling again at once, from the pose the crossing left (state %d)"), static_cast<int32>(R.State())), R.State() == EState::ACTIVE);
	for (const FName& Id : Ids)
	{
		TestTrue(*FString::Printf(TEXT("handed back: %s is told what it was"), *Id.ToString()), FMath::IsNearlyEqual(R.Effective(Id), Told[Id], 1.0e-6f));
	}
	TestEqual(TEXT("no lift was told anything by the hand-back"), R.LiftPushes(), Before);
	// The plane the pose makes over the stance is the level assist's again, the two elevators' difference in it.
	TestTrue(TEXT("the roll is out of the elevators' own commands"), FMath::Abs(R.Baseline(ElevatorL) - R.Baseline(ElevatorR)) <= 2.0e-4f);
	TestTrue(TEXT("... and on them as offsets"), R.Dz(DriveRight) < R.Dz(DriveLeft) - 1.5);
	// What the crossing left the base off level by is levelled out from there.
	R.Frames(150);
	TestTrue(*FString::Printf(TEXT("level again a while on (%.3f deg)"), R.AttitudeDeg().Size()), R.AttitudeDeg().Size() <= 0.1);

	// The curb mode left by hand in the middle of a crossing: no hand-back is made, and the level assist starts again
	// from the pose as it stands. The next crossing tells it as the first did.
	TestTrue(TEXT("a third crossing is committed"), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why));
	R.Frame();
	R.CurbTick();
	AddExpectedMessagePlain(TEXT("curb crossing aborted"), ELogVerbosity::Warning, EAutomationExpectedMessageFlags::Contains, 0);
	CurbMode->SetDriveModeActive(false);
	DriveMode->SetDriveModeActive(true);
	R.Frames(150);
	TestTrue(TEXT("left by hand: levelling again"), R.State() == EState::ACTIVE && R.AttitudeDeg().Size() <= 0.15);
	TestTrue(TEXT("a fourth crossing is committed"), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why));
	TestTrue(TEXT("... and the level assist stands by for it, told as before"), R.State() == EState::YIELDED);
	R.Frame();
	R.Curb->Abort(TEXT("the test is over"));
	R.CurbTick();
	R.CurbTick();
	return true;
}

// Catches: a crossing that ends on other ground than it began on (a kerb between a road's camber and a pavement's
// fall) handed back with the law as it stood on the ground it left: the law would take the base's new attitude for a
// knock and creep off it, the rider left tilted for seconds. Handed back as any other hand-back, the rider is walked
// to level at the tilt policy's pace -- with no lift stepped (a ride height the legs carried at the take-over
// included), and, where the crossing put every lift back, with the lifts' own commands still the stance's to the bit.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAssistGen1CrossingOtherGround,
	"Ramms.Level.Assist.Gen1.CrossingOntoOtherGroundIsLevelledAtTheRidersPace",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAssistGen1CrossingOtherGround::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	struct FCase
	{
		const TCHAR* Name;
		/** The crossing leaves every lift where it found it; else its rear lift trimmed. */
		bool bLiftsPutBack;
		/** The ground it starts on is past what the rear lift's travel levels: the chassis is let up for it. */
		bool	  bRaised;
		FVector2D NearDeg;
		FVector2D FarDeg;
	};
	const FCase Cases[3] = { { TEXT("every lift put back where it was found"), true, false, FVector2D(3.0, -2.0), FVector2D(-1.0, 2.0) },
		{ TEXT("the rear lift left trimmed"), false, false, FVector2D(3.0, -2.0), FVector2D(-1.0, 2.0) },
		{ TEXT("every lift put back, the chassis let up for the slope"), true, true, FVector2D(-13.0, 0.0), FVector2D(-7.0, 1.0) } };
	for (const FCase& Case : Cases)
	{
		const FString Name = Case.Name;
		FGen1Rig	  R;
		if (!TestTrue(TEXT("the made-up robot with a level assist"), R.IsReady() && R.Level != nullptr))
		{
			return false;
		}
		const float			Dt = 1.0f / 30.0f;
		const TArray<FName> Ids = FGen1Rig::Lifts();
		R.Level->Tuning.RideHeightUpCm = Case.bRaised ? 3.0f : 0.0f;
		R.GroundDeg = Case.NearDeg;
		R.Pose();
		R.Level->SetAssistEnabled(true);
		R.Frames(400, Dt);
		if (!TestTrue(*(Name + TEXT(": levelling on the near ground")), R.State() == EState::ACTIVE && (Case.bRaised || R.AttitudeDeg().Size() <= 0.1)))
		{
			return false;
		}
		// (Negative: every standing leg let down, the chassis up.)
		const double RideCm = (R.Dz(DriveLeft) + R.Dz(DriveRight) + R.Dz(Rear)) / 3.0;
		if (Case.bRaised)
		{
			TestTrue(*(Name + FString::Printf(TEXT(": (the legs carry a ride height: the standing legs' offsets are %.2f cm about)"), RideCm)), RideCm < -0.5);
		}
		FString Why;
		TestTrue(*(Name + TEXT(": a crossing is committed")), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why));
		R.Frame(Dt);
		R.CurbTick(Dt);
		// The crossing carries the robot onto ground that lies another way.
		R.GroundDeg = Case.FarDeg;
		if (!Case.bLiftsPutBack)
		{
			R.Base->SetMotorCommand(RearLift, R.Baseline(RearLift) + 0.02f);
		}
		R.Frames(10, Dt);
		const FVector2D Left = R.AttitudeDeg();
		TestTrue(*(Name + FString::Printf(TEXT(": (the far ground leaves the base %.2f deg off level)"), Left.Size())), Left.Size() > 3.0);
		if (FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb))
		{
			FRammsRammpGen1CurbTestAccess::Finish(*R.Curb, /*bAborted=*/false, TEXT("the test's crossing is over"));
		}
		TMap<FName, float> Told;
		for (const FName& Id : Ids)
		{
			Told.Add(Id, R.Effective(Id));
		}
		R.CurbTick(Dt);
		TestTrue(*(Name + TEXT(": handed back, levelling")), R.State() == EState::ACTIVE);
		for (const FName& Id : Ids)
		{
			TestTrue(*(Name + FString::Printf(TEXT(": handed back, %s is told what it was"), *Id.ToString())), FMath::IsNearlyEqual(R.Effective(Id), Told[Id], 1.0e-6f));
		}
		if (Case.bLiftsPutBack)
		{
			TestTrue(*(Name + TEXT(": the lifts' own commands are the stance's, to the bit")),
				SameBits(R.Baseline(ElevatorL), StanceElevator) && SameBits(R.Baseline(ElevatorR), StanceElevator) && SameBits(R.Baseline(RearLift), StanceRear) && SameBits(R.Baseline(FrontArm), StanceFront));
		}
		// From there to level: how fast the rider is turned over any 0.3 s, how long it takes, and the most any lift's
		// wheels are told to move in a frame.
		TArray<FVector2D> Trace;
		Trace.Add(R.AttitudeDeg());
		double Fastest = 0.0;
		double LargestStepCm = 0.0;
		int32  LevelAfter = INDEX_NONE;
		for (int32 Index = 1; Index <= 300; ++Index)
		{
			double Before[4];
			for (int32 Leg = 0; Leg < 4; ++Leg)
			{
				Before[Leg] = R.Height(Leg, true);
			}
			R.Frame(Dt);
			for (int32 Leg = 0; Leg < 4; ++Leg)
			{
				LargestStepCm = FMath::Max(LargestStepCm, FMath::Abs(R.Height(Leg, true) - Before[Leg]));
			}
			Trace.Add(R.AttitudeDeg());
			if (Index >= 9)
			{
				Fastest = FMath::Max(Fastest, (Trace[Index] - Trace[Index - 9]).Size() / (9 * Dt));
			}
			if (Trace[Index].Size() > (Case.bRaised ? 0.3 : 0.2))
			{
				LevelAfter = INDEX_NONE;
			}
			else if (LevelAfter == INDEX_NONE)
			{
				LevelAfter = Index;
			}
		}
		AddInfo(FString::Printf(TEXT("%s: %.2f deg off level at the hand-back, the rider turned at up to %.2f deg/s, level after %.2f s; a lift's wheels told to move %.3f cm in a frame at most"), *Name, Trace[0].Size(),
			Fastest, LevelAfter * Dt, LargestStepCm));
		TestTrue(*(Name + FString::Printf(TEXT(": no step of the base at the hand-back (%.2f deg, was %.2f)"), Trace[0].Size(), Left.Size())), (Trace[0] - Left).Size() <= 0.05);
		// (The lifts move their wheels at some 10 cm/s at most: a third of a centimetre in a frame.)
		TestTrue(*(Name + FString::Printf(TEXT(": no lift stepped afterwards (%.3f cm in a frame)"), LargestStepCm)), LargestStepCm <= 0.4);
		TestTrue(*(Name + FString::Printf(TEXT(": the rider is turned to level within the tilt policy's rate (%.2f deg/s)"), Fastest)), Fastest <= R.Level->Tuning.TiltRateDegPerSec + 0.5);
		TestTrue(*(Name + FString::Printf(TEXT(": level within 4 s (%.2f s)"), LevelAfter * Dt)), LevelAfter != INDEX_NONE && LevelAfter * Dt <= 4.0);
	}
	return true;
}

// Catches: a crossing called off before it began (its start refused, or stopped at once) leaving the level assist
// standing by, or levelling again from nothing: everything is as if nothing had been asked.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAssistGen1CalledOff,
	"Ramms.Level.Assist.Gen1.CrossingCalledOffBeforeItBeginsChangesNothing",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAssistGen1CalledOff::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R;
	if (!TestTrue(TEXT("the made-up robot with a level assist"), R.IsReady() && R.Level != nullptr))
	{
		return false;
	}
	IRammsDriveMode* CurbMode = R.Curb;
	IRammsDriveMode* DriveMode = R.Drive;
	R.GroundDeg = FVector2D(3.0, -2.0);
	R.Pose();
	R.Level->SetAssistEnabled(true);
	R.Frames(300);
	const TArray<FName> Ids = FGen1Rig::Lifts();
	TMap<FName, float>	Baselines, Offsets;
	for (const FName& Id : Ids)
	{
		Baselines.Add(Id, R.Baseline(Id));
		Offsets.Add(Id, R.Base->GetMotorCommandOffset(Id));
	}
	const int32 Before = R.LiftPushes();
	FString		Why;
	TestTrue(TEXT("a crossing is committed"), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why));
	TestTrue(TEXT("standing by"), R.State() == EState::YIELDED);
	// Stopped before its first tick: nothing has moved, and with nothing to run the mode hands back.
	R.Curb->Abort(TEXT("the test's rider thought better of it"));
	TestFalse(TEXT("nothing is pending"), FRammsRammpGen1CurbTestAccess::IsStartPending(*R.Curb) || FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb));
	R.CurbTick();
	TestTrue(TEXT("handed back"), DriveMode->IsDriveModeActive() && !CurbMode->IsDriveModeActive());
	TestTrue(TEXT("levelling, as before"), R.State() == EState::ACTIVE);
	for (const FName& Id : Ids)
	{
		TestTrue(*FString::Printf(TEXT("%s's own command as it was, to the bit"), *Id.ToString()), SameBits(R.Baseline(Id), Baselines[Id]));
		TestTrue(*FString::Printf(TEXT("%s's offset as it was, to the bit"), *Id.ToString()), SameBits(R.Base->GetMotorCommandOffset(Id), Offsets[Id]));
	}
	R.Frames(30);
	TestEqual(TEXT("no lift was told anything through it all"), R.LiftPushes(), Before);
	return true;
}

// Catches: a crossing on a robot whose level assist is switched off, or that has none, changed at all by the calls a
// crossing now makes to it: the same commands to the same motors in the same order, lift for lift.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAssistGen1OffIsAsBefore,
	"Ramms.Level.Assist.Gen1.CrossingWithTheAssistOffOrAbsentIsAsBefore",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAssistGen1OffIsAsBefore::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	TArray<TArray<RammsCommandOffsetTests::FPush>> Logs;
	for (const bool bWithLevel : { false, true })
	{
		FGen1Rig R(bWithLevel);
		if (!TestTrue(TEXT("the made-up robot"), R.IsReady()))
		{
			return false;
		}
		IRammsDriveMode* CurbMode = R.Curb;
		IRammsDriveMode* DriveMode = R.Drive;
		R.GroundDeg = FVector2D(3.0, -2.0);
		R.Pose();
		// (Switched off, its tick runs and finds the robot: off, it asks nothing.)
		R.Frames(5);
		FString Why;
		TestTrue(TEXT("a crossing is committed"), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why));
		R.Frame();
		R.CurbTick();
		R.Frame();
		for (const FName& Id : FGen1Rig::Lifts())
		{
			TestTrue(*FString::Printf(TEXT("%s: no offset on %s"), bWithLevel ? TEXT("switched off") : TEXT("no level assist"), *Id.ToString()), R.Base->GetMotorCommandOffset(Id) == 0.0f);
		}
		TestEqual(TEXT("the crossing found the elevators at the stance"), FRammsRammpGen1CurbTestAccess::StartCommand(*R.Curb, FRammsRammpGen1CurbTestAccess::ElevatorL), StanceElevator, 1.0e-6f);
		if (FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb))
		{
			FRammsRammpGen1CurbTestAccess::Finish(*R.Curb, /*bAborted=*/false, TEXT("the test's crossing is over"));
		}
		R.CurbTick();
		R.Frame();
		TestTrue(TEXT("handed back"), DriveMode->IsDriveModeActive() && !CurbMode->IsDriveModeActive());
		if (bWithLevel)
		{
			TestTrue(TEXT("the level assist is off still"), R.State() == EState::OFF && !R.Level->IsAssistEnabled());
		}
		Logs.Add(R.Log->Pushes);
	}
	if (TestEqual(TEXT("as many commands with a level assist switched off as with none"), Logs[1].Num(), Logs[0].Num()))
	{
		for (int32 Index = 0; Index < Logs[0].Num(); ++Index)
		{
			if (!RammsCommandOffsetTests::Matches(Logs[0][Index], Logs[1][Index]))
			{
				AddError(FString::Printf(TEXT("command %d differs: '%s' with none, '%s' with one switched off"), Index, *Logs[0][Index].ToString(), *Logs[1][Index].ToString()));
				break;
			}
		}
	}
	return true;
}

// Catches: the curb view's "command" mark and graph line showing a lift's own command while the level assist has an
// offset on it (off the measured height by the whole of the levelling), where they should show what it is told.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAssistGen1DebugView,
	"Ramms.Level.Assist.Gen1.CurbViewShowsWhatTheLiftsAreTold",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAssistGen1DebugView::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R;
	if (!TestTrue(TEXT("the made-up robot with a level assist"), R.IsReady() && R.Level != nullptr))
	{
		return false;
	}
	R.GroundDeg = FVector2D(4.0, 0.0);
	R.Pose();
	R.Level->SetAssistEnabled(true);
	R.Frames(300);
	float Shown = 0.0f;
	if (TestTrue(TEXT("the view has a commanded height for the drive wheels"), FRammsRammpGen1CurbTestAccess::DriveCommandedHeight(*R.Curb, Shown)))
	{
		const double Told = 0.5 * (R.Height(DriveLeft, true) + R.Height(DriveRight, true));
		const double Own = 0.5 * (R.Height(DriveLeft, false) + R.Height(DriveRight, false));
		TestTrue(TEXT("(levelling has the drive wheels well off their own command)"), FMath::Abs(Told - Own) > 1.0);
		TestEqual(TEXT("it is the height they are told to, levelling and all"), static_cast<double>(Shown), Told, 0.05);
	}
	return true;
}

// Catches: a lift its rider moves while the robot is levelled held against them, or told its own command bare (the
// plane dropped from under the rider for a frame); the base left off level on the stance as jogged; and the lift
// controller not told that a crossing's fold and hand-back moved its lifts' commands under it (its next move would
// start from where it last had the lift, the levelled pose, and step the lift's own command by the whole plane).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAssistGen1LiftJog,
	"Ramms.Level.Assist.Gen1.LiftsJoggedByTheirRiderUnderThePlane",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAssistGen1LiftJog::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R;
	if (!TestTrue(TEXT("the made-up robot with a level assist and its lift controller"), R.IsReady() && R.Level != nullptr && R.AddLiftController()))
	{
		return false;
	}
	const float Dt = 1.0f / 30.0f;
	R.GroundDeg = FVector2D(3.0, -2.0);
	R.Pose();
	R.Level->SetAssistEnabled(true);
	R.Frames(300, Dt);
	if (!TestTrue(TEXT("levelled on the slope, the lift controller ticking"), R.State() == EState::ACTIVE && R.AttitudeDeg().Size() <= 0.1))
	{
		return false;
	}
	TestTrue(TEXT("the lift controller wrote nothing meanwhile: the elevators' own commands are the stance's, to the bit"), SameBits(R.Baseline(ElevatorL), StanceElevator) && SameBits(R.Baseline(ElevatorR), StanceElevator));
	TestTrue(TEXT("(with the plane on them as offsets)"), FMath::Abs(R.Base->GetMotorCommandOffset(ElevatorL)) > 0.02f && FMath::Abs(R.Base->GetMotorCommandOffset(ElevatorR)) > 0.02f);

	// The rider lets both drive wheels down a further 3 deg of elevator. Frame by frame: the level assist, the base,
	// the chassis, then the lift controller.
	const float StanceDeg = FMath::RadiansToDegrees(StanceElevator);
	R.LiftController->SetAngularMotorTarget(ElevatorL, StanceDeg + 3.0f);
	R.LiftController->SetAngularMotorTarget(ElevatorR, StanceDeg + 3.0f);
	int32  Bare = 0;
	int32  NotTheSum = 0;
	float  LargestStep = 0.0f;
	double MostOff = 0.0;
	for (int32 Index = 0; Index < 30; ++Index)
	{
		R.Level->TickComponent(Dt, LEVELTICK_All, nullptr);
		R.Tick(Dt);
		for (const FName& Id : { ElevatorL, ElevatorR })
		{
			// What the base has just told the lift: its own command with the plane's offset, never the one without.
			const float Told = R.Log->LastFor(Id);
			Bare += FMath::IsNearlyEqual(Told, R.Baseline(Id), 5.0e-3f) ? 1 : 0;
			NotTheSum += FMath::IsNearlyEqual(Told, R.Effective(Id), 1.0e-5f) ? 0 : 1;
		}
		R.Pose();
		MostOff = FMath::Max(MostOff, R.AttitudeDeg().Size());
		const float Before = R.Baseline(ElevatorL);
		R.LiftTick(Dt);
		LargestStep = FMath::Max(LargestStep, FMath::Abs(R.Baseline(ElevatorL) - Before));
	}
	TestEqual(TEXT("jogged: no lift was ever told its own command bare"), Bare, 0);
	TestEqual(TEXT("... but always its command with its offset"), NotTheSum, 0);
	TestEqual(TEXT("the left elevator's own command went where its rider sent it"), R.Baseline(ElevatorL), StanceElevator + FMath::DegreesToRadians(3.0f), 1.0e-5f);
	TestEqual(TEXT("... the right one's too"), R.Baseline(ElevatorR), StanceElevator + FMath::DegreesToRadians(3.0f), 1.0e-5f);
	TestEqual(TEXT("... at the lift's own speed, 18 deg/s"), LargestStep, FMath::DegreesToRadians(18.0f) * Dt, 1.0e-4f);
	AddInfo(FString::Printf(TEXT("the base was at most %.2f deg off level while its drive wheels were let down"), MostOff));
	R.Frames(150, Dt);
	TestTrue(*FString::Printf(TEXT("level again on the stance as jogged (%.3f deg)"), R.AttitudeDeg().Size()), R.State() == EState::ACTIVE && R.AttitudeDeg().Size() <= 0.1);
	TestEqual(TEXT("neither translator nor any wheel was written"), R.OtherPushes(), 0);

	// A crossing takes the lifts and puts them back: the plane goes into the lifts' commands and comes back out.
	const float Jogged = R.Baseline(ElevatorL);
	FString		Why;
	TestTrue(TEXT("a crossing is committed"), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why));
	R.Frame(Dt);
	R.CurbTick(Dt);
	R.Frame(Dt);
	TestTrue(TEXT("(the crossing has the lifts at the levelled pose: the elevator's own command is off the stance)"), FMath::Abs(R.Baseline(ElevatorL) - Jogged) > 0.02f);
	if (FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb))
	{
		FRammsRammpGen1CurbTestAccess::Finish(*R.Curb, /*bAborted=*/false, TEXT("the test's crossing is over"));
	}
	R.CurbTick(Dt);
	TestTrue(TEXT("handed back, levelling"), R.State() == EState::ACTIVE);
	TestEqual(TEXT("the elevator's own command is the jogged stance's again"), R.Baseline(ElevatorL), Jogged, 2.0e-4f);
	R.Frames(5, Dt);
	// The rider moves the lift again: from where its command is now, at the lift's speed.
	const float Handed = R.Baseline(ElevatorL);
	R.LiftController->SetAngularMotorTarget(ElevatorL, StanceDeg + 5.0f);
	TestEqual(TEXT("asked to move again: the lift's own command does not jump to where the crossing had it"), R.Baseline(ElevatorL), Handed, 1.0e-5f);
	R.LiftTick(Dt);
	TestEqual(TEXT("... and its first step is one tick of the lift's speed from where it is"), R.Baseline(ElevatorL) - Handed, FMath::DegreesToRadians(18.0f) * Dt, 1.0e-4f);
	R.Frames(60, Dt);
	TestEqual(TEXT("... on to where its rider sent it"), R.Baseline(ElevatorL), StanceElevator + FMath::DegreesToRadians(5.0f), 1.0e-5f);
	TestTrue(*FString::Printf(TEXT("level on that stance too (%.3f deg)"), R.AttitudeDeg().Size()), R.AttitudeDeg().Size() <= 0.15);
	return true;
}

// Catches: the tilt its rider prefers asked of a seat this robot does not have (the pitch would then be nobody's:
// the chassis level, the rider not where they asked), or only its roll put in the chassis; a seat's read-outs shown
// for it; and the differential drive, which drives this robot, never asked to go slower while the lifts catch the
// ground up.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelAssistGen1Preference,
	"Ramms.Level.Assist.Gen1.PreferredTiltIsTheChassisAndTheDriveIsSlowed",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsLevelAssistGen1Preference::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R;
	if (!TestTrue(TEXT("the made-up robot with a level assist"), R.IsReady() && R.Level != nullptr))
	{
		return false;
	}
	IRammsControlContributor* Controls = R.Level;
	// (3 deg across: with the 1.5 preferred there is a degree and a half of roll to correct, which is past the band
	// under which this kind of robot corrects no roll at all.)
	R.GroundDeg = FVector2D(3.0, -3.0);
	R.Pose();
	R.Frames(3);
	{
		FRammsControlSurface Surface;
		Controls->DescribeControls(Surface);
		TestFalse(TEXT("a robot whose seat is fixed shows no seat trim and no rider's tilt of its own"),
			Surface.Axes.ContainsByPredicate([](const FRammsControlAxis& Axis) { return Axis.Id == RammsLevel::RiderTiltControlId() || Axis.Id == RammsLevel::SeatTrimControlId(); }));
		TestTrue(TEXT("... and both preferences"),
			Surface.Axes.ContainsByPredicate([](const FRammsControlAxis& Axis) { return Axis.Id == RammsLevel::PreferencePitchControlId(); })
				&& Surface.Axes.ContainsByPredicate([](const FRammsControlAxis& Axis) { return Axis.Id == RammsLevel::PreferenceRollControlId(); }));
	}
	TestTrue(TEXT("a preferred tilt: back 2 deg, and 1.5 deg to one side"), Controls->ApplyControl(RammsLevel::PreferencePitchControlId(), 2.0f) && Controls->ApplyControl(RammsLevel::PreferenceRollControlId(), -1.5f));
	R.Level->SetAssistEnabled(true);
	R.Frames(400);
	TestTrue(TEXT("levelling"), R.State() == EState::ACTIVE);
	TestEqual(TEXT("the chassis is pitched back by the preferred 2 deg: there is no seat to hold it"), R.AttitudeDeg().X, 2.0, 0.15);
	TestEqual(TEXT("... and rolled by the preferred 1.5"), R.AttitudeDeg().Y, -1.5, 0.15);
	TestTrue(TEXT("the wanted attitude a curb controller is given is that"), R.Level->GetTargetAttitudeDeg().Equals(FVector2D(2.0, -1.5), 0.01));
	TestEqual(TEXT("level.tilt reads the chassis' own tilt, which is the rider's: the preference"), static_cast<double>(R.Control(RammsLevel::TiltControlId())), rammp::level::inclination(RammsLevel::ToLaw(FVector2D(2.0, -1.5))), 0.2);
	// Back to none: the chassis level again.
	Controls->ApplyControl(RammsLevel::PreferencePitchControlId(), 0.0f);
	Controls->ApplyControl(RammsLevel::PreferenceRollControlId(), 0.0f);
	R.Frames(300);
	TestTrue(*FString::Printf(TEXT("no preference: level (%.3f deg)"), R.AttitudeDeg().Size()), R.AttitudeDeg().Size() <= 0.1);

	// The drive: the differential mode, asked nothing while the ground is steady, and to go slower when the ground
	// steps by more than the lifts follow in a frame.
	TestEqual(TEXT("level on steady ground: the differential drive at full speed"), R.Drive->GetDriveSpeedScale(), 1.0f);
	R.GroundDeg += FVector2D(2.5, 0.0);
	R.Pose();
	float LeastAsked = 1.0f;
	int32 Differing = 0;
	for (int32 Index = 0; Index < 12; ++Index)
	{
		R.Frame();
		LeastAsked = FMath::Min(LeastAsked, R.Drive->GetDriveSpeedScale());
		Differing += FMath::IsNearlyEqual(R.Drive->GetDriveSpeedScale(), R.Control(RammsLevel::SpeedScaleControlId()), 1.0e-6f) ? 0 : 1;
	}
	TestTrue(*FString::Printf(TEXT("the differential drive is asked to go slower (%.2f)"), LeastAsked), LeastAsked < 0.9f && LeastAsked >= R.Level->Tuning.MinSpeedScale - 1.0e-4f);
	TestEqual(TEXT("... by what level.speed_scale shows, on every frame"), Differing, 0);
	R.Frames(300);
	TestEqual(TEXT("level again: the drive at full speed"), R.Drive->GetDriveSpeedScale(), 1.0f);
	return true;
}

// ---- the robot's stops (RammsRobotStop.h): this robot's curb crossing and its lift controller in one ----

// Catches: a crossing that runs on through a stop, or is taken up again when the stop is left; one that may be
// started in a stop; a curb controller that tells a lift something while the robot is stopped, or does not say why
// it stopped.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopGen1Crossing, "Ramms.Stop.Curb.ACrossingEndsWhereItStands", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopGen1Crossing::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	// (The made-up backend has no wheel brakes, and the stop says so of each wheel.)
	AddExpectedError(TEXT("the stop cannot brake wheel motor"), EAutomationExpectedErrorFlags::Contains, 0);
	for (const bool bPowerLoss : { false, true })
	{
		const TCHAR* Kind = bPowerLoss ? TEXT("power loss") : TEXT("emergency stop");
		FGen1Rig	 R(/*bWithLevel=*/false);
		if (!TestTrue(TEXT("the made-up robot of the Gen1 kind"), R.IsReady()))
		{
			return false;
		}
		R.Log->SimTime = 100.0;
		const auto Run = [&R](int32 Frames) {
			for (int32 Index = 0; Index < Frames; ++Index)
			{
				// (The base's tick alone, not the rig's whole frame: that poses the chassis from what the lifts are
				// told, and with no power they are told nothing.)
				R.Log->SimTime += 1.0 / 30.0;
				R.CurbTick();
				R.Tick(1.0f / 30.0f);
			}
		};
		{
			// With nothing going on its status says the robot is stopped all the same (a rider who asks for a crossing
			// then reads why there is none).
			FGen1Rig Idle(/*bWithLevel=*/false);
			if (Idle.IsReady())
			{
				Idle.Log->SimTime = 100.0;
				Idle.CurbTick();
				Idle.Tick(1.0f / 30.0f);
				if (bPowerLoss)
				{
					Idle.Base->SimulatePowerLoss();
				}
				else
				{
					Idle.Base->TriggerEmergencyStop();
				}
				ERammsControlTextSeverity IdleSeverity = ERammsControlTextSeverity::Info;
				const FString			  IdleStatus = Idle.Curb->GetStatusLine(IdleSeverity);
				TestTrue(*FString::Printf(TEXT("%s with no crossing: the status says so (%s)"), Kind, *IdleStatus),
					IdleStatus.Contains(bPowerLoss ? TEXT("power lost") : TEXT("emergency stop")) && IdleSeverity == ERammsControlTextSeverity::Fault);
			}
		}
		FString Why;
		if (!TestTrue(*FString::Printf(TEXT("a crossing is committed (%s)"), *Why), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why)))
		{
			return false;
		}
		Run(3);
		if (!TestTrue(TEXT("the crossing has the robot"), FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb)))
		{
			return false;
		}
		if (bPowerLoss)
		{
			R.Base->SimulatePowerLoss();
		}
		else
		{
			R.Base->TriggerEmergencyStop();
		}
		TestFalse(*FString::Printf(TEXT("%s: the crossing is over at once"), Kind), FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb) || FRammsRammpGen1CurbTestAccess::IsStartPending(*R.Curb));
		Run(2);
		const int32				  Before = R.LiftPushes();
		ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
		const FString			  Status = R.Curb->GetStatusLine(Severity);
		TestTrue(*FString::Printf(TEXT("%s: its status says why it stopped (%s)"), Kind, *Status), Status.Contains(bPowerLoss ? TEXT("power lost") : TEXT("emergency stop")));
		TestTrue(*FString::Printf(TEXT("%s: no crossing may be started (%s)"), Kind, *Why), !R.Curb->StartCrossing(Why) && Why.Contains(bPowerLoss ? TEXT("no power") : TEXT("emergency stop")));
		TestFalse(*FString::Printf(TEXT("%s: nor committed past the question"), Kind), FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb) || FRammsRammpGen1CurbTestAccess::IsStartPending(*R.Curb));
		Run(60);
		TestEqual(*FString::Printf(TEXT("%s: no lift is told anything while it lasts"), Kind), R.LiftPushes(), Before);
		if (bPowerLoss)
		{
			FString Note;
			R.Base->RestorePower(Note);
		}
		bool bLeft = false;
		for (int32 Index = 0; Index < 120 && !bLeft; ++Index)
		{
			Run(1);
			bLeft = bPowerLoss ? !R.Base->IsStopActive() : R.Base->ResetEmergencyStop(Why);
		}
		if (!TestTrue(*FString::Printf(TEXT("%s: the stop is left (%s)"), Kind, *Why), bLeft))
		{
			return false;
		}
		Run(60);
		TestFalse(*FString::Printf(TEXT("%s: left, the crossing is not taken up again"), Kind), FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb) || FRammsRammpGen1CurbTestAccess::IsStartPending(*R.Curb));
		Why.Reset();
		FRammsRammpGen1CurbTestAccess::CanStart(*R.Curb, Why);
		TestFalse(*FString::Printf(TEXT("%s: left, a crossing is not refused for the stop (%s)"), Kind, *Why), Why.Contains(TEXT("emergency stop")) || Why.Contains(TEXT("no power")));
	}
	return true;
}

// Catches: a crossing the robot's stop ended astride the curb (a wheel gone up for it) that cannot be taken on again --
// refused for a flag ("lower them first") however the robot stands -- or that is taken up by itself, or moves anything
// before it is asked; one taken up somewhere other than where it stopped, or from lifts moved by hand since; a status
// that does not say how to go on, or how to back off (or that it cannot from where it stopped).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopGen1TakeUp, "Ramms.Stop.Curb.AStoppedCrossingIsTakenUpWhenAskedAgain", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopGen1TakeUp::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	using FAccess = FRammsRammpGen1CurbTestAccess;
	AddExpectedError(TEXT("the stop cannot brake wheel motor"), EAutomationExpectedErrorFlags::Contains, 0);
	for (int32 Case = 0; Case < 4; ++Case)
	{
		// 0: an emergency stop, taken up; 1: a power loss, taken up; 2: an emergency stop, a lift moved by hand since;
		// 3: an emergency stop, then the robot driven off where it stopped.
		const bool	 bPowerLoss = Case == 1;
		const TCHAR* Kind = Case == 0 ? TEXT("emergency stop") : (Case == 1 ? TEXT("power loss") : (Case == 2 ? TEXT("a lift moved since") : TEXT("driven off")));
		FGen1Rig	 R(/*bWithLevel=*/false);
		if (!TestTrue(TEXT("the made-up robot of the Gen1 kind"), R.IsReady()))
		{
			return false;
		}
		R.Log->SimTime = 100.0;
		const auto Run = [&R](int32 Frames) {
			for (int32 Index = 0; Index < Frames; ++Index)
			{
				R.Log->SimTime += 1.0 / 30.0;
				R.CurbTick();
				R.Tick(1.0f / 30.0f);
			}
		};
		FString Why;
		if (!TestTrue(*FString::Printf(TEXT("a crossing is committed (%s)"), *Why), FAccess::Commit(*R.Curb, Why)))
		{
			return false;
		}
		Run(3);
		if (!TestTrue(TEXT("the crossing has the robot"), FAccess::IsCrossing(*R.Curb)))
		{
			return false;
		}
		// As a crossing stands with its drive wheels lifted over the edge, its elevator still on its way.
		FAccess::SetDriveWheelsUp(*R.Curb);
		FAccess::SetPhase(*R.Curb, ERammsRammpGen1CurbPhase::DriveOver);
		const float Goal = FAccess::LiftGoal(*R.Curb, FAccess::ElevatorL) + 0.1f;
		FAccess::SetLiftGoal(*R.Curb, FAccess::ElevatorL, Goal);
		if (bPowerLoss)
		{
			R.Base->SimulatePowerLoss();
		}
		else
		{
			R.Base->TriggerEmergencyStop();
		}
		TestTrue(*FString::Printf(TEXT("%s: the crossing ends, kept to be taken up"), Kind), !FAccess::IsCrossing(*R.Curb) && FAccess::HasStoppedCrossing(*R.Curb));
		Run(30);
		if (bPowerLoss)
		{
			FString Note;
			R.Base->RestorePower(Note);
		}
		bool bLeft = false;
		for (int32 Index = 0; Index < 120 && !bLeft; ++Index)
		{
			Run(1);
			bLeft = bPowerLoss ? !R.Base->IsStopActive() : R.Base->ResetEmergencyStop(Why);
		}
		if (!TestTrue(*FString::Printf(TEXT("%s: the stop is left (%s)"), Kind, *Why), bLeft))
		{
			return false;
		}
		const int32 Before = R.LiftPushes();
		Run(60);
		TestFalse(*FString::Printf(TEXT("%s: not taken up by itself"), Kind), FAccess::IsCrossing(*R.Curb) || FAccess::IsStartPending(*R.Curb));
		TestEqual(*FString::Printf(TEXT("%s: nothing is moved until it is asked"), Kind), R.LiftPushes(), Before);
		ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
		FString					  Status = R.Curb->GetStatusLine(Severity);
		// (A climb with its drive wheels over the edge backs off by hand, its drive wheels set down; a descent there cannot.)
		const TCHAR* const BackWords = FAccess::IsClimb(*R.Curb) ? TEXT("To back off instead: set the drive wheels down") : TEXT("cannot be backed off from here");
		TestTrue(*FString::Printf(TEXT("%s: the status says it stands astride the curb, and both ways off it (%s)"), Kind, *Status),
			Status.Contains(TEXT("Astride the curb")) && Status.Contains(TEXT("go on")) && Status.Contains(BackWords));
		if (Case == 3)
		{
			// Backed off (by hand, the drive): more than half a metre from where it stopped it is no longer astride the curb.
			R.Origin.X -= 60.0;
			R.Pose();
			Run(5);
			Status = R.Curb->GetStatusLine(Severity);
			TestFalse(*FString::Printf(TEXT("driven off: the stopped crossing is forgotten, and not said (%s)"), *Status),
				FAccess::HasStoppedCrossing(*R.Curb) || Status.Contains(TEXT("Astride")));
			continue;
		}
		if (Case == 2)
		{
			// The rider backs off by hand: a lift moved. Asked again, the crossing is not taken up from lifts that are
			// not where it left them.
			const FName Elevator = FAccess::LiftMotor(*R.Curb, FAccess::ElevatorL);
			float		Command = 0.0f;
			R.Base->GetMotorCommand(Elevator, Command);
			R.Base->SetMotorCommand(Elevator, Command - 0.2f);
			Run(5);
			Status = R.Curb->GetStatusLine(Severity);
			TestTrue(*FString::Printf(TEXT("a lift moved: the status says it is not taken up (%s)"), *Status), Status.Contains(TEXT("not taken up")));
			R.Curb->StartCrossing(Why);
			Run(2);
			TestFalse(*FString::Printf(TEXT("...and asked again, it is not (%s)"), *Why), FAccess::GetPhase(*R.Curb) == ERammsRammpGen1CurbPhase::DriveOver || FAccess::HasStoppedCrossing(*R.Curb));
			continue;
		}
		TestTrue(*FString::Printf(TEXT("%s: asked again, it is taken up (%s)"), Kind, *Why), R.Curb->StartCrossing(Why));
		Run(2);
		TestTrue(*FString::Printf(TEXT("%s: ...where it stopped, in the phase it was in"), Kind), FAccess::IsCrossing(*R.Curb) && FAccess::GetPhase(*R.Curb) == ERammsRammpGen1CurbPhase::DriveOver);
		TestTrue(*FString::Printf(TEXT("%s: ...each lift on its way where it was going (%.3f for %.3f)"), Kind, FAccess::LiftGoal(*R.Curb, FAccess::ElevatorL), Goal),
			FMath::IsNearlyEqual(FAccess::LiftGoal(*R.Curb, FAccess::ElevatorL), Goal, 1.0e-5f));
		// Taken up once: asked again while it runs, nothing; kept until it has gone on from where it stopped (a stop or a
		// mode selected before that finds it still there to take up), then forgotten.
		TestFalse(*FString::Printf(TEXT("%s: ...asked again while it runs, it is not taken up a second time"), Kind), R.Curb->StartCrossing(Why));
		TestTrue(*FString::Printf(TEXT("%s: ...kept while it has not gone on from where it stopped"), Kind), FAccess::HasStoppedCrossing(*R.Curb) && FAccess::IsCrossing(*R.Curb));
		FAccess::SetPhase(*R.Curb, ERammsRammpGen1CurbPhase::DriveDown);
		Run(1);
		TestFalse(*FString::Printf(TEXT("%s: ...and forgotten once it has (a phase on)"), Kind), FAccess::HasStoppedCrossing(*R.Curb));
	}
	return true;
}

// Catches: a stopped crossing taken up with the robot turned on the spot since (a fresh plan would refuse it beyond its
// approach angle), moved a few centimetres more than a stop leaves it, or with a pair dropped off the curb's top; a hint
// that says "put the lifts back" whatever is wrong; an emergency stop between asking for the take-up and its start (the
// curb mode's stance still being taken) that forgets the crossing; a taken-up crossing ended before it went on that
// forgets it; a cancel's or a finished crossing's last restore kept as "astride the curb"; a take-up said to be paused for
// the stick where the stick does not gate a crossing.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopGen1TakeUpAsItStood, "Ramms.Stop.Curb.ATakeUpNeedsTheRobotAsItStopped", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopGen1TakeUpAsItStood::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	using FAccess = FRammsRammpGen1CurbTestAccess;
	AddExpectedError(TEXT("the stop cannot brake wheel motor"), EAutomationExpectedErrorFlags::Contains, 0);
	AddExpectedMessagePlain(TEXT("another drive mode was selected"), ELogVerbosity::Warning, EAutomationExpectedMessageFlags::Contains, 0);
	// 0: turned 25 deg on the spot; 1: moved 10 cm; 2: the rear omni wheels 15 cm lower (off the curb's top); 3: moved 2 cm
	// and turned 1 deg (as a stop and its reset leave it): taken up; 4: the e-stop lands between the ask and the start;
	// 5: taken up, then another mode selected before it went on; 6: the stick does not gate a crossing.
	for (int32 Case = 0; Case < 7; ++Case)
	{
		FGen1Rig R(/*bWithLevel=*/false);
		if (!TestTrue(TEXT("the made-up robot of the Gen1 kind"), R.IsReady()))
		{
			return false;
		}
		R.Log->SimTime = 100.0;
		const auto Run = [&R](int32 Frames) {
			for (int32 Index = 0; Index < Frames; ++Index)
			{
				R.Log->SimTime += 1.0 / 30.0;
				R.CurbTick();
				R.Tick(1.0f / 30.0f);
			}
		};
		const auto Leave = [&R, &Run]() {
			FString Why;
			for (int32 Index = 0; Index < 120; ++Index)
			{
				Run(1);
				if (R.Base->ResetEmergencyStop(Why))
				{
					return true;
				}
			}
			return false;
		};
		if (Case == 6)
		{
			R.Curb->Stick.bRequired = false;
		}
		FString Why;
		if (!TestTrue(*FString::Printf(TEXT("a crossing is committed (%s)"), *Why), FAccess::Commit(*R.Curb, Why)))
		{
			return false;
		}
		Run(3);
		FAccess::SetDriveWheelsUp(*R.Curb);
		FAccess::SetPhase(*R.Curb, ERammsRammpGen1CurbPhase::DriveOver);
		R.Base->TriggerEmergencyStop();
		Run(30);
		if (!TestTrue(TEXT("the stop is left"), Leave()) || !TestTrue(TEXT("...the crossing kept"), FAccess::HasStoppedCrossing(*R.Curb)))
		{
			return false;
		}
		ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
		if (Case <= 3)
		{
			const TCHAR* const Kind = Case == 0 ? TEXT("turned 25 deg") : Case == 1 ? TEXT("moved 10 cm")
				: Case == 2															? TEXT("a pair off the curb's top")
																					: TEXT("moved 2 cm, turned 1 deg");
			if (Case == 0 || Case == 3)
			{
				R.YawDeg += Case == 0 ? 25.0 : 1.0;
			}
			if (Case == 1 || Case == 3)
			{
				R.Origin.X += Case == 1 ? 10.0 : 2.0;
			}
			R.Pose();
			if (Case == 2)
			{
				for (const TCHAR* Name : { TEXT("rear_omni_l"), TEXT("rear_omni_r") })
				{
					USceneComponent* Body = R.Bodies.FindRef(Name);
					Body->SetWorldLocation(Body->GetComponentLocation() - FVector(0.0, 0.0, 15.0));
				}
			}
			Run(2);
			const FString Status = R.Curb->GetStatusLine(Severity);
			if (Case == 3)
			{
				TestTrue(*FString::Printf(TEXT("%s: the status says it can go on (%s)"), Kind, *Status), Status.Contains(TEXT("To go on")));
				TestTrue(*FString::Printf(TEXT("%s: asked, it is taken up (%s)"), Kind, *Why), R.Curb->StartCrossing(Why));
				Run(2);
				TestTrue(*FString::Printf(TEXT("%s: ...in the phase it stopped in"), Kind), FAccess::IsCrossing(*R.Curb) && FAccess::GetPhase(*R.Curb) == ERammsRammpGen1CurbPhase::DriveOver);
				continue;
			}
			TestTrue(*FString::Printf(TEXT("%s: the status says it is not taken up, and why -- not 'put the lifts back' (%s)"), Kind, *Status),
				Status.Contains(TEXT("not taken up")) && !Status.Contains(TEXT("put the lifts back"))
					&& Status.Contains(Case == 0 ? TEXT("turned") : Case == 1 ? TEXT("moved")
																			  : TEXT("rear omni wheels")));
			R.Curb->StartCrossing(Why);
			Run(2);
			TestFalse(*FString::Printf(TEXT("%s: asked, it is not taken up (%s)"), Kind, *Why), FAccess::IsCrossing(*R.Curb) && FAccess::GetPhase(*R.Curb) == ERammsRammpGen1CurbPhase::DriveOver);
			continue;
		}
		if (Case == 4)
		{
			// Asked, and stopped again before the take-up began (its tick not yet run): the crossing is still there.
			TestTrue(*FString::Printf(TEXT("the take-up is asked (%s)"), *Why), R.Curb->StartCrossing(Why) && FAccess::IsTakeUpPending(*R.Curb));
			R.Base->TriggerEmergencyStop();
			TestTrue(TEXT("an e-stop before it began: the stopped crossing is kept"), FAccess::HasStoppedCrossing(*R.Curb));
			Run(30);
			if (!TestTrue(TEXT("...the stop is left"), Leave()))
			{
				return false;
			}
			const FString Status = R.Curb->GetStatusLine(Severity);
			TestTrue(*FString::Printf(TEXT("...the status says astride, and how to go on (%s)"), *Status), Status.Contains(TEXT("Astride the curb")) && Status.Contains(TEXT("To go on")));
			TestTrue(*FString::Printf(TEXT("...asked again, it is taken up (%s)"), *Why), R.Curb->StartCrossing(Why));
			Run(2);
			TestTrue(TEXT("...in the phase it stopped in"), FAccess::IsCrossing(*R.Curb) && FAccess::GetPhase(*R.Curb) == ERammsRammpGen1CurbPhase::DriveOver);
			continue;
		}
		TestTrue(*FString::Printf(TEXT("asked, it is taken up (%s)"), *Why), R.Curb->StartCrossing(Why));
		Run(2);
		if (!TestTrue(TEXT("...in the phase it stopped in"), FAccess::IsCrossing(*R.Curb) && FAccess::GetPhase(*R.Curb) == ERammsRammpGen1CurbPhase::DriveOver))
		{
			return false;
		}
		const FString Status = R.Curb->GetStatusLine(Severity);
		if (Case == 6)
		{
			TestFalse(*FString::Printf(TEXT("the stick does not gate it: not said to be paused for the stick (%s)"), *Status), Status.Contains(TEXT("Paused")) || FAccess::IsStickPaused(*R.Curb));
			continue;
		}
		TestTrue(*FString::Printf(TEXT("paused for the stick (%s)"), *Status), Status.Contains(TEXT("Paused")));
		// Another mode selected by hand before it went on: the crossing it was taken up from is still there.
		static_cast<IRammsDriveMode*>(R.Curb)->SetDriveModeActive(false);
		Run(2);
		TestTrue(TEXT("ended before it went on: still there to take up"), FAccess::HasStoppedCrossing(*R.Curb) && !FAccess::IsCrossing(*R.Curb));
	}
	// The restore of a crossing: a cancel's (nothing went up for the curb) is not astride anything; a finished crossing's
	// last one (every pair on the far level) is not astride the curb either, and nothing to back off from.
	for (const bool bCancel : { true, false })
	{
		FGen1Rig R(/*bWithLevel=*/false);
		R.Log->SimTime = 100.0;
		const auto Run = [&R](int32 Frames) {
			for (int32 Index = 0; Index < Frames; ++Index)
			{
				R.Log->SimTime += 1.0 / 30.0;
				R.CurbTick();
				R.Tick(1.0f / 30.0f);
			}
		};
		FString Why;
		if (!TestTrue(TEXT("a crossing is committed"), R.IsReady() && FAccess::Commit(*R.Curb, Why)))
		{
			return false;
		}
		Run(3);
		FAccess::SetStepped(*R.Curb);
		FAccess::SetPhase(*R.Curb, ERammsRammpGen1CurbPhase::Restore);
		FAccess::SetCancelling(*R.Curb, bCancel);
		R.Base->TriggerEmergencyStop();
		bool bLeft = false;
		for (int32 Index = 0; Index < 150 && !bLeft; ++Index)
		{
			Run(1);
			bLeft = Index > 30 && R.Base->ResetEmergencyStop(Why);
		}
		ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
		const FString			  Status = R.Curb->GetStatusLine(Severity);
		if (bCancel)
		{
			TestTrue(*FString::Printf(TEXT("stopped in a cancel's restore: no crossing kept, not astride (%s)"), *Status),
				bLeft && !FAccess::HasStoppedCrossing(*R.Curb) && !Status.Contains(TEXT("Astride")));
		}
		else
		{
			TestTrue(*FString::Printf(TEXT("stopped in a finished crossing's restore: across, not astride, nothing to back off (%s)"), *Status),
				bLeft && Status.Contains(TEXT("Across the curb")) && !Status.Contains(TEXT("Astride")) && !Status.Contains(TEXT("back off")));
		}
	}
	return true;
}

// Catches: a lift's ramp running on beneath a stop (its place moving while no motor may be told, so that the lift
// steps to it, or goes on to its target, the moment the stop is reset).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopGen1Lifts, "Ramms.Stop.Lifts.ARampEndsWhereItWasHeld", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopGen1Lifts::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	// (The made-up backend has no wheel brakes, and the stop says so of each wheel.)
	AddExpectedError(TEXT("the stop cannot brake wheel motor"), EAutomationExpectedErrorFlags::Contains, 0);
	const float Dt = 1.0f / 30.0f;
	FGen1Rig	R(/*bWithLevel=*/false);
	if (!TestTrue(TEXT("the made-up robot of the Gen1 kind with its lift controller"), R.IsReady() && R.AddLiftController()))
	{
		return false;
	}
	R.Log->SimTime = 100.0;
	const auto Run = [&R, Dt](int32 Frames) {
		for (int32 Index = 0; Index < Frames; ++Index)
		{
			R.Log->SimTime += Dt;
			R.Frame(Dt);
		}
	};
	Run(5);
	const float Start = R.Baseline(ElevatorL);
	R.LiftController->SetAngularMotorTarget(ElevatorL, FMath::RadiansToDegrees(StanceElevator) + 9.0f); // half a second at the lift's speed
	Run(6);
	const float Moved = R.Baseline(ElevatorL) - Start;
	if (!TestTrue(*FString::Printf(TEXT("the lift is on its way (%.4f rad of %.4f)"), Moved, FMath::DegreesToRadians(9.0f)), Moved > 0.02f && Moved < FMath::DegreesToRadians(9.0f) - 0.02f))
	{
		return false;
	}
	R.Base->TriggerEmergencyStop();
	Run(2);
	const float Held = R.Baseline(ElevatorL);
	Run(60); // (two seconds: the ramp would have ended)
	TestEqual(TEXT("stopped: the lift is told nothing more"), R.Baseline(ElevatorL), Held, 1.0e-6f);
	R.LiftController->SetAngularMotorTarget(ElevatorL, FMath::RadiansToDegrees(StanceElevator) + 9.0f);
	Run(10);
	TestEqual(TEXT("stopped: nor when it is asked to move"), R.Baseline(ElevatorL), Held, 1.0e-6f);
	FString Why;
	bool	bReset = false;
	for (int32 Index = 0; Index < 120 && !bReset; ++Index)
	{
		Run(1);
		bReset = R.Base->ResetEmergencyStop(Why);
	}
	if (!TestTrue(*FString::Printf(TEXT("the stop is reset (%s)"), *Why), bReset))
	{
		return false;
	}
	Run(60);
	TestEqual(TEXT("reset: the lift stays where it was held, its old target forgotten"), R.Baseline(ElevatorL), Held, 1.0e-6f);
	// Asked again it goes, from there, at its speed.
	R.LiftController->SetAngularMotorTarget(ElevatorL, FMath::RadiansToDegrees(StanceElevator) + 9.0f);
	R.Log->SimTime += Dt;
	R.Frame(Dt);
	TestEqual(TEXT("reset: asked again, its first step is one tick of its speed from there"), R.Baseline(ElevatorL) - Held, FMath::DegreesToRadians(18.0f) * Dt, 2.0e-4f);
	return true;
}

// Catches, in the Gen1 kind's own plant (not the free function it calls): a wheel's load given to the wrong leg, the
// pair's two wheels not summed, the wheels' places taken in the chassis' frame where the loads are in the world's,
// a wheel pushed against a face taken for one standing on the ground, and loads made up where the backend cannot
// say what the robot stands on.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsLevelGen1PlantLoads, "Ramms.Level.Clear.TheGen1PlantReadsEachLegsLoadWhereItsWheelsBear", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsLevelGen1PlantLoads::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	using namespace RammsLevel;
	FGen1Rig R(/*bWithLevel=*/false);
	if (!TestTrue(TEXT("the made-up robot of the Gen1 kind"), R.IsReady()))
	{
		return false;
	}
	// Somewhere in the world that is not the origin, facing another way: a place taken in the wrong frame shows.
	R.Origin = FVector(400.0, -250.0, 30.0);
	R.YawDeg = 70.0;
	R.Pose();
	TUniquePtr<IPlant> Plant = MakeGen1Plant(*R.Base, *R.Curb, R.Layer());
	FString			   Why;
	FPlantLegs		   Legs;
	if (!TestTrue(*FString::Printf(TEXT("the plant resolves and measures (%s)"), *Why), Plant.IsValid() && Plant->Resolve(Why) && Plant->MeasureLegs(Legs) && Legs.Num() == 4))
	{
		return false;
	}
	TestTrue(TEXT("a backend that cannot say what the robot stands on: no leg's load is known"), Legs[DriveLeft].load_n < 0.0 && Legs[DriveRight].load_n < 0.0 && Legs[Rear].load_n < 0.0 && Legs[Front].load_n < 0.0);
	// Every wheel bears where it stands (under its centre, on level ground), each its own load; the right front
	// wheel instead pushed against a kerb's face ahead of it.
	const auto Under = [&R](const TCHAR* Body, double Radius, float N) {
		FRammsWheelGround Out;
		Out.bBearing = true;
		Out.NormalForceN = N;
		Out.Point = R.Bodies.FindRef(Body)->GetComponentLocation() - FVector(0.0, 0.0, Radius);
		Out.Normal = FVector(0.0, 0.0, 1.0);
		return Out;
	};
	TArray<FRammsWheelGround> Bodies;
	Bodies.Add(Under(TEXT("drive_wheel_l"), DriveRadius, 410.0f));
	Bodies.Add(Under(TEXT("drive_wheel_r"), DriveRadius, 380.0f));
	Bodies.Add(Under(TEXT("rear_omni_l"), SmallRadius, 90.0f));
	Bodies.Add(Under(TEXT("rear_omni_r"), SmallRadius, 110.0f));
	Bodies.Add(Under(TEXT("front_omni_l"), SmallRadius, 60.0f));
	FRammsWheelGround Face;
	Face.bBearing = true;
	Face.NormalForceN = 300.0f;
	const FVector Ahead = R.Bodies.FindRef(TEXT("chassis"))->GetForwardVector();
	Face.Point = R.Bodies.FindRef(TEXT("front_omni_r"))->GetComponentLocation() + Ahead * SmallRadius;
	Face.Normal = -Ahead;
	Bodies.Add(Face);
	// (The chassis itself on a lip, far from any wheel: nobody's.)
	FRammsWheelGround Belly;
	Belly.bBearing = true;
	Belly.NormalForceN = 500.0f;
	Belly.Point = R.Bodies.FindRef(TEXT("chassis"))->GetComponentLocation() + Ahead * 5.0 - FVector(0.0, 0.0, 12.0);
	Belly.Normal = FVector(0.0, 0.0, 1.0);
	Bodies.Add(Belly);
	R.Log->OtherBodies = Bodies;
	if (!TestTrue(TEXT("measured with what the robot stands on known"), Plant->MeasureLegs(Legs) && Legs.Num() == 4))
	{
		return false;
	}
	AddInfo(FString::Printf(TEXT("the legs' loads: drive left %.0f, drive right %.0f, the rear pair %.0f, the front pair %.0f N"), Legs[DriveLeft].load_n, Legs[DriveRight].load_n, Legs[Rear].load_n, Legs[Front].load_n));
	TestEqual(TEXT("the left drive wheel's leg bears its wheel's load"), Legs[DriveLeft].load_n, 410.0, 1.0e-3);
	TestEqual(TEXT("the right drive wheel's its own"), Legs[DriveRight].load_n, 380.0, 1.0e-3);
	TestEqual(TEXT("the rear pair: its two wheels' together"), Legs[Rear].load_n, 200.0, 1.0e-3);
	TestEqual(TEXT("the front pair: the wheel that stands on the ground, and nothing for the one pushed against a face"), Legs[Front].load_n, 60.0, 1.0e-3);
	// The front pair raised and bearing nothing: 0, known.
	Bodies.RemoveAt(4, 2);
	R.Log->OtherBodies = Bodies;
	TestTrue(TEXT("measured again"), Plant->MeasureLegs(Legs) && Legs.Num() == 4);
	TestEqual(TEXT("a pair that bears nothing reads nothing, known"), Legs[Front].load_n, 0.0);
	return true;
}

// Catches: a crossing stopped with its drive wheels in the air, whose hold on the front wheels' hubs the latched stop
// refused, never asking for that hold again once the stop is reset -- the robot then stands on hubs nothing holds
// but the stop's lingering brakes, which the first wheel driven lifts.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopGen1FrontHubs, "Ramms.Stop.Curb.StoppedWithItsDriveWheelsUpItHoldsItsFrontHubsAgain", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopGen1FrontHubs::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	// (The made-up backend has no wheel brakes, and the stop says so of each wheel.)
	AddExpectedError(TEXT("the stop cannot brake wheel motor"), EAutomationExpectedErrorFlags::Contains, 0);
	const FName FrontHubs[2] = { FName("front_omni_l"), FName("front_omni_r") };
	// Both stops: the emergency stop, reset; the power lost, restored (the controller goes cold then, and must
	// not forget what it stands on) -- with this mode still the robot's, and with another mode given the robot
	// as power comes back (what a drive mode selector does: its first mode drives only the lifted drive wheels).
	for (int32 Case = 0; Case < 3; ++Case)
	{
		const bool	 bPower = Case > 0;
		const bool	 bOtherMode = Case == 2;
		const TCHAR* Stop = bOtherMode ? TEXT("power lost, another mode then") : bPower ? TEXT("power lost")
																						: TEXT("emergency stop");
		FGen1Rig	 R(/*bWithLevel=*/false);
		if (!TestTrue(TEXT("the made-up robot of the Gen1 kind"), R.IsReady()))
		{
			return false;
		}
		R.Log->SimTime = 100.0;
		const auto Run = [&R](int32 Frames) {
			for (int32 Index = 0; Index < Frames; ++Index)
			{
				R.Log->SimTime += 1.0 / 30.0;
				R.CurbTick();
				R.Tick(1.0f / 30.0f);
			}
		};
		FString Why;
		if (!TestTrue(*FString::Printf(TEXT("a crossing is committed (%s)"), *Why), FRammsRammpGen1CurbTestAccess::Commit(*R.Curb, Why)))
		{
			return false;
		}
		Run(3);
		if (!TestTrue(TEXT("the crossing has the robot"), FRammsRammpGen1CurbTestAccess::IsCrossing(*R.Curb)))
		{
			return false;
		}
		FRammsRammpGen1CurbTestAccess::SetDriveWheelsUp(*R.Curb);
		if (bPower)
		{
			R.Base->SimulatePowerLoss();
		}
		else
		{
			R.Base->TriggerEmergencyStop();
		}
		TestTrue(*FString::Printf(TEXT("%s with the drive wheels up: it means to hold until they are down"), Stop), FRammsRammpGen1CurbTestAccess::IsHoldingUntilDown(*R.Curb));
		float Rate = 1.0f;
		TestFalse(TEXT("...and the latched stop refused its hold on the front hubs (the stop's brakes have them)"), R.Base->GetMotorVelocityCommand(FrontHubs[0], Rate) || R.Base->GetMotorVelocityCommand(FrontHubs[1], Rate));
		if (bOtherMode)
		{
			R.Curb->SetDriveModeActive(false);
		}
		bool bReset = false;
		for (int32 Index = 0; Index < 120 && !bReset; ++Index)
		{
			Run(1);
			if (bPower)
			{
				R.Base->RestorePower(Why);
				bReset = !R.Base->IsStopActive();
			}
			else
			{
				bReset = R.Base->ResetEmergencyStop(Why);
			}
		}
		if (!TestTrue(*FString::Printf(TEXT("%s: the stop is left (%s)"), Stop, *Why), bReset))
		{
			return false;
		}
		for (const FName Hub : FrontHubs)
		{
			Rate = 1.0f;
			TestTrue(*FString::Printf(TEXT("%s left: the hold on %s is asked again, at rest"), Stop, *Hub.ToString()), R.Base->GetMotorVelocityCommand(Hub, Rate) && Rate == 0.0f);
		}
		Run(30);
		TestTrue(*FString::Printf(TEXT("%s left: ...and it stands for as long as the drive wheels stay up"), Stop), (bOtherMode ? FRammsRammpGen1CurbTestAccess::IsHoldingHubsUntilDown(*R.Curb) : FRammsRammpGen1CurbTestAccess::IsHoldingUntilDown(*R.Curb)) && R.Base->GetMotorVelocityCommand(FrontHubs[0], Rate) && Rate == 0.0f);
		FString Refusal;
		TestFalse(*FString::Printf(TEXT("%s left: ...and no crossing is begun meanwhile (%s)"), Stop, *Refusal), FRammsRammpGen1CurbTestAccess::CanStart(*R.Curb, Refusal));
		if (bOtherMode)
		{
			// This mode selected and left again meanwhile (it has no crossing to run): leaving lets its wheels go,
			// but not the hubs the robot stands on.
			R.Curb->SetDriveModeActive(true);
			R.Curb->SetDriveModeActive(false);
			for (const FName Hub : FrontHubs)
			{
				Rate = 1.0f;
				TestTrue(*FString::Printf(TEXT("%s left: this mode selected and left again, the hold on %s stands"), Stop, *Hub.ToString()), R.Base->GetMotorVelocityCommand(Hub, Rate) && Rate == 0.0f);
			}
			TestTrue(TEXT("...and is still meant"), FRammsRammpGen1CurbTestAccess::IsHoldingHubsUntilDown(*R.Curb));
		}
	}
	return true;
}

namespace RammsLevelGen1Tests
{
	/** What one approach to the curb came to (RunApproach). */
	struct FApproachRun
	{
		bool	bReady = false;		// the rig and its ground were made
		bool	bTook = false;		// the crossing had the robot (the curb mode active)
		bool	bClear = false;		// climbing: the front omni wheels' bottom over the curb's top; descending: down on the road
		bool	bBad = false;		// climbing: they met the face first; descending: the drive wheels' hubs passed the edge first
		double	TookGapCm = 0.0;	// the gap (the front tyres to the face, or the drive hubs to the edge) as the crossing took over
		double	TookRoomCm = 0.0;	// ...the room then to its first stop (the front tyres ApproachFirstStopCm short of the face or edge)
		double	TookSpeedCmS = 0.0; // ...and the robot's speed then
		double	LeastGapCm = 0.0;	// ...and the least of it until clear
		double	BadCm = 0.0;		// how far past, at the most
		FString Ended, Trace;		// the crossing's phase and status at the end; a few frames of the run
		// From the take-over (s): the chassis at its crossing height; the front tyres more than half a centimetre past the
		// crossing's first stop (ApproachFirstStopCm short of the face or edge); at the face or edge. Under 0: not.
		double RaisedAt = -1.0;
		double PastStopAt = -1.0;
		double FaceAt = -1.0;
		double NearAt = -1.0;		  // ...and the front tyres within 10 cm of the face or edge
		double LeastSpeedCmS = 0.0;	  // the robot's least speed from the take-over until its crossing height
		double LeastFrontCm = 0.0;	  // ...and its front tyres' least gap to the face or edge till then
		bool   bPaused = false;		  // the stick let go paused the crossing
		double SlowAskedCmS = -1.0;	  // the most the drive wheels were told over the three ticks after it began (cm/s)
		double FirstRestGapCm = -1.0; // the gap as it first came to rest after the take-over (under 0: it did not)
	};

	/** RunApproach's robot and rider: the lifts' speeds (deg/s), the crossing's style, and the rider letting go of the
	 *  stick for LetGoSeconds once the front tyres are LetGoAtCm short of the face or edge after the take-over (the stick
	 *  then drives the crossing; under 0 it does not, and is never let go). */
	struct FApproachTune
	{
		float  ElevatorDegS = 4.0f;
		float  FrontArmDegS = 6.0f;
		bool   bStepped = false;
		double LetGoAtCm = -1.0;
		double LetGoSeconds = 1.0;
		/** From the take-over the lifts follow what they are told this far behind (s; a servo's lag, taken as first order;
		 *  0: at once), or with bLiftsStall stay where they were whatever they are told (stalled servos). */
		double LiftLagSeconds = 0.0;
		bool   bLiftsStall = false;
	};

	constexpr float	 ApproachStepCm = 14.0f;	 // the front omni wheels start 5.5 cm under its top
	constexpr double ApproachFaceX = 400.0;		 // the curb's face, climbing; the platform's edge, descending (square to +X)
	constexpr double ApproachLagSeconds = 0.25;	 // the robot: how far its chassis runs behind its drive's command (s)
	constexpr float	 ApproachBrakeCmS2 = 212.0f; // ...and the most it brakes at: what its drive's stop is authored at
	constexpr double ApproachFirstStopCm = 5.0;	 // a crossing's first stop: the front tyres this short until its crossing height

	/**
	 * The made-up robot of the Gen1 kind rolling at Speed (cm/s) toward a curb ApproachStepCm high (bClimb) or off a
	 * platform's edge, the front omni wheels' tyres StartCm short of it, at Fps frames a second, the rider's stick held
	 * forward. With bAssist curb assist starts the crossing; else it is asked for by hand (StartCrossing) once the tyres
	 * are AskCm short. The ground is two boxes the controller traces; the robot is driven along it by hand, at the
	 * rider's speed until the crossing has it, then as the crossing's command asks (the drive wheels' speed command, or
	 * with them let go, the front omni wheels'), through a first-order lag of ApproachLagSeconds, braking no harder than
	 * ApproachBrakeCmS2, its bodies posed where the lifts' commands put them, level on its drive wheels. The lifts are
	 * slow (the elevators 4 deg/s, the front arm 6, unless Tune says), so that a crossing taken over fast must stop short
	 * and wait for them, or roll on slowly enough to get there as they arrive: about three and a half seconds to its
	 * crossing height.
	 */
	FApproachRun RunApproach(bool bClimb, double Fps, double Speed, double StartCm, bool bAssist, double AskCm = -1.0, const FApproachTune& Tune = FApproachTune())
	{
		FApproachRun Out;
		FGen1Rig	 R(/*bWithLevel=*/false, [&Tune](FRammsRammpGen1CurbConfig& Config) {
			Config.ElevatorSpeedDegS = Tune.ElevatorDegS;
			Config.FrontArmSpeedDegS = Tune.FrontArmDegS;
		});
		if (!R.IsReady())
		{
			return Out;
		}
		const auto Box = [&R](const FVector& Centre, const FVector& Extent) {
			AActor*		   Ground = R.World->SpawnActor<AActor>();
			UBoxComponent* Shape = NewObject<UBoxComponent>(Ground, TEXT("Ground"));
			Shape->SetBoxExtent(Extent);
			Shape->SetCollisionProfileName(TEXT("BlockAll"));
			Shape->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
			Ground->SetRootComponent(Shape);
			Shape->SetWorldLocation(Centre);
			Shape->RegisterComponent();
		};
		Box(FVector(ApproachFaceX, 0.0, -50.0), FVector(1500.0, 600.0, 50.0));
		Box(FVector(bClimb ? ApproachFaceX + 750.0 : ApproachFaceX - 750.0, 0.0, 0.5 * (ApproachStepCm - 50.0)), FVector(750.0, 600.0, 0.5 * (ApproachStepCm + 50.0)));
		R.World->Tick(LEVELTICK_All, 0.01f); // (the scene's queries see what was added)
		const auto GroundAt = [bClimb](double X) { return (bClimb ? X >= ApproachFaceX : X <= ApproachFaceX) ? static_cast<double>(ApproachStepCm) : 0.0; };
		{
			FHitResult			  Hit;
			FCollisionQueryParams Params;
			const double		  Probe = ApproachFaceX + (bClimb ? 20.0 : -20.0);
			if (!R.World->LineTraceSingleByChannel(Hit, FVector(Probe, 0.0, 100.0), FVector(Probe, 0.0, -100.0), ECC_Visibility, Params)
				|| !FMath::IsNearlyEqual(Hit.ImpactPoint.Z, GroundAt(Probe), 0.1))
			{
				return Out;
			}
		}
		URammsRobotControlSurfaceComponent* Surface = NewObject<URammsRobotControlSurfaceComponent>(R.Actor, TEXT("Surface"));
		Surface->RegisterComponent();
		static_cast<UActorComponent*>(Surface)->BeginPlay();
		Surface->RebuildControlSurface();
		R.Curb->Assist.bEnabled = bAssist;
		// (The stick drives the crossing once begun: looked at only where the rider lets go of it.)
		const bool bLetGo = Tune.LetGoAtCm >= 0.0;
		R.Curb->Stick.bRequired = bLetGo;
		if (Tune.bStepped)
		{
			R.Curb->Style = ERammsRammpGen1CurbStyle::Stepped;
		}
		R.Drive->BrakeDeceleration = ApproachBrakeCmS2;
		Out.bReady = true;
		IRammsDriveMode* CurbMode = R.Curb;
		const double	 Dt = 1.0 / Fps;
		double			 X = ApproachFaceX - StartCm - FrontX - SmallRadius;
		double			 V = Speed;
		bool			 bAsked = false;
		double			 TookAt = 0.0, LetGoAt = -1.0;
		bool			 bLagging = false;
		double			 LiftAt[4] = { 0.0, 0.0, 0.0, 0.0 };
		Out.LeastGapCm = TNumericLimits<double>::Max();
		Out.LeastSpeedCmS = Out.LeastFrontCm = TNumericLimits<double>::Max();
		R.Log->SimTime = 50.0;
		for (int32 Frame = 0; Frame < FMath::RoundToInt32(40.0 * Fps); ++Frame)
		{
			R.Log->SimTime += Dt;
			// The wheels turn at the robot's speed (a joint's rate; the made-up robot's motors all turn forward).
			for (const TCHAR* Wheel : { TEXT("drive_l"), TEXT("drive_r") })
			{
				R.Log->Rates.Add(Wheel, static_cast<float>(V / DriveRadius));
			}
			for (const TCHAR* Wheel : { TEXT("front_omni_l"), TEXT("front_omni_r") })
			{
				R.Log->Rates.Add(Wheel, static_cast<float>(V / SmallRadius));
			}
			R.Origin = FVector(X, 0.0, 30.0);
			R.PoseAt(FVector2D::ZeroVector);
			const double DriveBottom = DriveHeight(R.Effective(ElevatorL));
			const double ZRef = GroundAt(X + DriveX) - DriveBottom;
			const double FrontBottom = ZRef + FrontHeight(R.Effective(FrontArm));
			const auto	 Lift = [&R](const TCHAR* Name, double Z) {
				  USceneComponent* Body = R.Bodies.FindRef(Name);
				  Body->SetWorldLocation(FVector(Body->GetComponentLocation().X, Body->GetComponentLocation().Y, Z));
			};
			Lift(TEXT("drive_wheel_l"), ZRef + DriveBottom + DriveRadius);
			Lift(TEXT("drive_wheel_r"), ZRef + DriveBottom + DriveRadius);
			Lift(TEXT("front_omni_l"), FrontBottom + SmallRadius);
			Lift(TEXT("front_omni_r"), FrontBottom + SmallRadius);
			Lift(TEXT("rear_omni_l"), ZRef + RearHeight(R.Effective(RearLift)) + SmallRadius);
			Lift(TEXT("rear_omni_r"), ZRef + RearHeight(R.Effective(RearLift)) + SmallRadius);
			Lift(TEXT("chassis"), ZRef + 30.0);
			// Where it stands: the front omni wheels' tyres' foremost point and their bottom; the drive wheels' hubs.
			const double FrontLead = X + FrontX + SmallRadius;
			const double DriveHub = X + DriveX;
			const double Gap = bClimb ? ApproachFaceX - FrontLead : ApproachFaceX - DriveHub;
			Out.bClear |= bClimb ? FrontBottom >= ApproachStepCm : (FrontLead > ApproachFaceX + SmallRadius && FrontBottom <= 0.8);
			if (!Out.bClear)
			{
				Out.LeastGapCm = FMath::Min(Out.LeastGapCm, Gap);
				if (Gap < 0.0)
				{
					Out.bBad = true;
					Out.BadCm = FMath::Max(Out.BadCm, -Gap);
				}
			}
			if (bClimb ? FrontLead > ApproachFaceX + 5.0 : (Out.bClear && !Out.bBad))
			{
				break; // over the curb's face; or the front omni wheels down on the road, the drive wheels short of the edge
			}
			if (Frame % FMath::Max(1, FMath::RoundToInt32(Fps / 4.0)) == 0)
			{
				Out.Trace += FString::Printf(TEXT("\n  %.2fs x %.1f v %.1f front lead %.1f bottom %.1f, drive hub %.1f, %s"), Frame * Dt, X, V, FrontLead - ApproachFaceX,
					FrontBottom, DriveHub - ApproachFaceX, *R.Curb->GetStatus());
			}
			if (Out.bTook)
			{
				// Taken over: when it is at its crossing height (the phase on from levelling), past its first stop, at the
				// face or edge; how slow it went until its crossing height.
				const double				   Since = Frame * Dt - TookAt;
				const ERammsRammpGen1CurbPhase Phase = FRammsRammpGen1CurbTestAccess::GetPhase(*R.Curb);
				if (Out.RaisedAt < 0.0 && Phase != ERammsRammpGen1CurbPhase::Idle && Phase != ERammsRammpGen1CurbPhase::Level)
				{
					Out.RaisedAt = Since;
				}
				if (Out.PastStopAt < 0.0 && FrontLead > ApproachFaceX - ApproachFirstStopCm + 0.5)
				{
					Out.PastStopAt = Since;
				}
				if (Out.FaceAt < 0.0 && FrontLead >= ApproachFaceX)
				{
					Out.FaceAt = Since;
				}
				if (Out.NearAt < 0.0 && FrontLead >= ApproachFaceX - 10.0)
				{
					Out.NearAt = Since;
				}
				if (Out.FirstRestGapCm < 0.0 && V < 0.5)
				{
					Out.FirstRestGapCm = FMath::Max(0.0, Gap);
				}
				if (Out.RaisedAt < 0.0)
				{
					Out.LeastSpeedCmS = FMath::Min(Out.LeastSpeedCmS, V);
					Out.LeastFrontCm = FMath::Min(Out.LeastFrontCm, ApproachFaceX - FrontLead);
				}
				if (bLetGo && LetGoAt < 0.0 && ApproachFaceX - FrontLead <= Tune.LetGoAtCm)
				{
					LetGoAt = Frame * Dt;
				}
				Out.bPaused |= FRammsRammpGen1CurbTestAccess::IsStickPaused(*R.Curb);
			}
			// The rider holds the stick forward; where told, lets go of it a while.
			const float Stick = LetGoAt >= 0.0 && Frame * Dt < LetGoAt + Tune.LetGoSeconds ? 0.0f : 1.0f;
			Surface->SetControl(RammsControlIds::Drive::Forward(), Stick);
			if (bLetGo && CurbMode->IsDriveModeActive())
			{
				static_cast<IRammsControlContributor*>(R.Curb)->ApplyControl(RammsControlIds::Drive::Forward(), Stick);
			}
			if (!bAssist && !bAsked && AskCm >= 0.0 && ApproachFaceX - FrontLead <= AskCm)
			{
				bAsked = true;
				FString Why;
				R.Curb->StartCrossing(Why);
			}
			R.CurbTick(static_cast<float>(Dt));
			if ((Tune.bLiftsStall || Tune.LiftLagSeconds > 0.0) && CurbMode->IsDriveModeActive())
			{
				// From where they were as the crossing took over, after (or never to) what they are told: the difference an
				// offset on their commands, so that the joints read where they are.
				const TArray<FName> Ids = FGen1Rig::Lifts();
				if (!bLagging)
				{
					bLagging = true;
					R.Base->ClaimCommandOffsetLayer(R.Layer(), Ids);
					for (int32 Index = 0; Index < 4; ++Index)
					{
						LiftAt[Index] = R.Effective(Ids[Index]);
					}
				}
				for (int32 Index = 0; Index < 4; ++Index)
				{
					if (!Tune.bLiftsStall)
					{
						LiftAt[Index] += (R.Baseline(Ids[Index]) - LiftAt[Index]) * (1.0 - FMath::Exp(-Dt / Tune.LiftLagSeconds));
					}
					R.Base->SetMotorCommandOffset(Ids[Index], static_cast<float>(LiftAt[Index] - R.Baseline(Ids[Index])), R.Layer());
				}
			}
			R.Tick(static_cast<float>(Dt));
			if (!Out.bTook && CurbMode->IsDriveModeActive())
			{
				Out.bTook = true;
				TookAt = Frame * Dt;
				Out.TookGapCm = Gap;
				Out.TookRoomCm = ApproachFaceX - FrontLead - ApproachFirstStopCm;
				Out.TookSpeedCmS = V;
			}
			if (CurbMode->IsDriveModeActive())
			{
				float  Rate = 0.0f;
				double Asked = V;
				if (R.Base->GetMotorVelocityCommand(TEXT("drive_l"), Rate))
				{
					Asked = Rate * DriveRadius;
				}
				else if (R.Base->GetMotorVelocityCommand(TEXT("front_omni_l"), Rate))
				{
					Asked = Rate * SmallRadius;
				}
				if (Frame * Dt - TookAt > 1.5 * Dt && Frame * Dt - TookAt < 4.5 * Dt)
				{
					Out.SlowAskedCmS = FMath::Max(Out.SlowAskedCmS, Asked);
				}
				const double Change = (Asked - V) * (1.0 - FMath::Exp(-Dt / ApproachLagSeconds));
				V = FMath::Max(0.0, V + FMath::Clamp(Change, -ApproachBrakeCmS2 * Dt, ApproachBrakeCmS2 * Dt));
			}
			X += V * Dt;
		}
		Out.Ended = FString::Printf(TEXT("[%s: %s]"), *UEnum::GetValueAsString(FRammsRammpGen1CurbTestAccess::GetPhase(*R.Curb)), *R.Curb->GetStatus());
		return Out;
	}

	/** A crossing taken over on the move: when it got to its crossing height, past its first stop and to the face or edge,
	 *  and how slowly it went till then. With bExpectRoll, its lifts at its crossing height in time for it to roll on to its
	 *  first stop as they get there: it was not brought to rest before its crossing height, and its front tyres went no
	 *  further than its first stop before then. */
	void TestRolledThrough(FAutomationTestBase& Test, const FString& Case, const FApproachRun& Run, bool bExpectRoll)
	{
		Test.AddInfo(FString::Printf(TEXT("%s: at its crossing height %.2f s after the take-over, past its first stop %.2f s, the front tyres at the face or edge %.2f s; "
										  "least speed till its crossing height %.1f cm/s"),
			*Case, Run.RaisedAt, Run.PastStopAt, Run.FaceAt, Run.LeastSpeedCmS));
		if (!bExpectRoll)
		{
			return;
		}
		Test.TestTrue(*FString::Printf(TEXT("%s: the front tyres not past the crossing's first stop before its crossing height (there %.2f s, past %.2f s)"), *Case, Run.RaisedAt,
						  Run.PastStopAt),
			Run.RaisedAt >= 0.0 && (Run.PastStopAt < 0.0 || Run.PastStopAt >= Run.RaisedAt));
		Test.TestTrue(*FString::Printf(TEXT("%s: rolled on, not brought to rest before its crossing height (least %.1f cm/s)"), *Case, Run.LeastSpeedCmS),
			Run.LeastSpeedCmS >= 2.0);
	}
} // namespace RammsLevelGen1Tests

// Catches: curb assist starting a crossing on the move at the same distance whatever the speed (and that distance taken
// from the front omni wheels' hubs, not their tyres), or with no allowance for the chassis running on behind the
// crossing's command: from a full stick the front omni wheels met a curb's face before they were up, and going down
// the drive wheels rolled off the edge before the front omni wheels were down. Each way, from a walk to past the top
// speed (a full-stick start runs over it), at 16 and 30 frames a second, each started a few centimetres apart so that
// some look ahead falls just short of where it would start the crossing (RunApproach). The crossing must also have been
// begun with room for the robot to stop short of its first stop at its own braking, the take-over's ticks and the
// chassis' lag run at speed (catches the room measured from the front omni wheels' hubs rather than their tyres, or no
// allowance for the take-over, even where this plant's margins keep the tyres off the face).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbGen1AssistApproach, "Ramms.Curb.RammpGen1.AssistBeginsInTimeToStopShortOfTheCurb",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbGen1AssistApproach::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	int32 Cases = 0;
	for (const bool bClimb : { true, false })
	{
		for (const double Fps : { 16.0, 30.0 })
		{
			for (const double Speed : { 30.0, 60.0, 90.0, 120.0, 150.0 })
			{
				for (const double Offset : { 0.0, 2.5, 5.0, 7.5, 10.0, 12.5 })
				{
					const FString	   Case = FString::Printf(TEXT("%s at %.0f cm/s, %.0f frames a second, started %.1f cm on"), bClimb ? TEXT("climbing") : TEXT("descending"), Speed, Fps, Offset);
					const FApproachRun Run = RunApproach(bClimb, Fps, Speed, 140.0 + Speed - Offset, /*bAssist=*/true);
					if (!TestTrue(*FString::Printf(TEXT("%s: the made-up robot and its ground can be traced"), *Case), Run.bReady))
					{
						return false;
					}
					++Cases;
					// Its lifts some three and a half seconds from its crossing height: curb assist takes it over at a walk with
					// room to roll on to its first stop as they get there; faster, where its look ahead falls late the room left
					// takes a near stop to use up that long, and it brakes to rest there (checked with room to spare in
					// ACrossingBegunOnTheMoveBrakesShortOfTheCurb).
					TestRolledThrough(*this, Case, Run, /*bExpectRoll=*/Speed <= 60.0);
					if (Run.bBad || !Run.bClear)
					{
						AddInfo(Case + Run.Trace);
					}
					// The room a stop from the take-over needs: on at the speed for the take-over's two ticks (selected, begun;
					// the first command the tick after) and the chassis' lag, then braked at the robot's own braking.
					const double StopNeedCm = Run.TookSpeedCmS * (2.0 / Fps + ApproachLagSeconds) + FMath::Square(Run.TookSpeedCmS) / (2.0 * ApproachBrakeCmS2);
					AddInfo(FString::Printf(TEXT("%s: taken over %.1f cm short at %.0f cm/s (room %.1f to the first stop, a stop needs %.1f), at least %.1f cm short%s"), *Case, Run.TookGapCm,
						Run.TookSpeedCmS, Run.TookRoomCm, StopNeedCm, Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT(", %.1f cm past"), Run.BadCm) : TEXT("")));
					TestTrue(*FString::Printf(TEXT("%s: curb assist began the crossing on the move %s"), *Case, *Run.Ended), Run.bTook);
					TestTrue(*FString::Printf(TEXT("%s: begun with room to stop short of the crossing's first stop at the robot's braking (room %.1f cm, needs %.1f)"), *Case,
								 Run.TookRoomCm, StopNeedCm),
						Run.TookRoomCm >= StopNeedCm - 0.25);
					TestTrue(*FString::Printf(TEXT("%s: %s (taken over %.0f cm short, at least %.1f cm short%s) %s"), *Case,
								 bClimb ? TEXT("the front omni wheels never met the curb's face before they cleared its top")
										: TEXT("the drive wheels' hubs stayed short of the edge until the front omni wheels were down"),
								 Run.TookGapCm, Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT("; %.1f cm past"), Run.BadCm) : TEXT(""), *Run.Ended),
						!Run.bBad && Run.bClear);
				}
			}
		}
	}
	TestEqual(TEXT("every case was run"), Cases, 120);
	return true;
}

// Catches: a crossing taken over on the move slowing no harder than its own gentle law (three times BlendAccelCmS2), not
// at what the robot stops at, or braked toward its stops with no allowance for the chassis running on behind its
// command: asked for by hand at speed with only the room a stop at the robot's braking needs (the take-over's two ticks
// and the chassis' lag run at speed, then braked to rest a few centimetres short of the crossing's first stop), it ran
// the front omni wheels into the curb's face, or the drive wheels off the edge. Each way, at 90 to 150 cm/s, 16 and
// 30 frames a second. Then, the rolling on through a stop: with room to spare it does not stop where its lifts will
// be there in time (and stays short of the stop till they are); with its lifts slow it still brakes to rest and waits;
// let go of the stick mid-roll it stops short; and the stepped style, which brakes at once, also stops short.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbGen1BegunOnTheMove, "Ramms.Curb.RammpGen1.ACrossingBegunOnTheMoveBrakesShortOfTheCurb",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsCurbGen1BegunOnTheMove::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	int32 Cases = 0;
	for (const bool bClimb : { true, false })
	{
		for (const double Fps : { 16.0, 30.0 })
		{
			for (const double Speed : { 90.0, 120.0, 150.0 })
			{
				const FString Case = FString::Printf(TEXT("%s at %.0f cm/s, %.0f frames a second"), bClimb ? TEXT("climbing") : TEXT("descending"), Speed, Fps);
				// Asked with the front omni wheels' tyres only this far short of the edge: the crossing's first stop, 5 cm
				// short until the chassis is at its crossing height, and the room to it the take-over's two ticks and the lag
				// at speed need, then braked at the robot's stop, 3 cm in hand.
				const double	   Need = Speed * (2.0 / Fps + ApproachLagSeconds) + Speed * Speed / (2.0 * ApproachBrakeCmS2) + 3.0;
				const FApproachRun Run = RunApproach(bClimb, Fps, Speed, 5.0 + Need + Speed * 0.5, /*bAssist=*/false, 5.0 + Need);
				if (!TestTrue(*FString::Printf(TEXT("%s: the made-up robot and its ground can be traced"), *Case), Run.bReady))
				{
					return false;
				}
				++Cases;
				TestRolledThrough(*this, Case, Run, /*bExpectRoll=*/false);
				if (Run.bBad || !Run.bClear)
				{
					AddInfo(Case + Run.Trace);
				}
				AddInfo(FString::Printf(TEXT("%s: asked %.1f cm short, taken over %.1f cm short, at least %.1f cm short%s"), *Case, 5.0 + Need, Run.TookGapCm, Run.LeastGapCm,
					Run.bBad ? *FString::Printf(TEXT(", %.1f cm past"), Run.BadCm) : TEXT("")));
				TestTrue(*FString::Printf(TEXT("%s: the crossing began %s"), *Case, *Run.Ended), Run.bTook);
				TestTrue(*FString::Printf(TEXT("%s: %s (at least %.1f cm short%s) %s"), *Case,
							 bClimb ? TEXT("the front omni wheels never met the curb's face before they cleared its top")
									: TEXT("the drive wheels' hubs stayed short of the edge until the front omni wheels were down"),
							 Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT("; %.1f cm past"), Run.BadCm) : TEXT(""), *Run.Ended),
					!Run.bBad && Run.bClear);
			}
		}
	}
	TestEqual(TEXT("every case was run"), Cases, 12);

	// Asked for with 40 cm to spare over that (as far as the look ahead reaches: up to 120 cm/s), so that it would reach
	// its first stop seconds before its lifts have it at its crossing height: it rolls on to get there as they do, never
	// brought to rest, never past it before then. Catches: braking to rest at a stop whose wait the lifts will have ended
	// by the time it gets there.
	int32 Spare = 0;
	for (const bool bClimb : { true, false })
	{
		for (const double Fps : { 16.0, 30.0 })
		{
			for (const double Speed : { 60.0, 90.0, 120.0 })
			{
				const FString	   Case = FString::Printf(TEXT("40 cm to spare, %s at %.0f cm/s, %.0f frames a second"), bClimb ? TEXT("climbing") : TEXT("descending"), Speed, Fps);
				const double	   Need = Speed * (2.0 / Fps + ApproachLagSeconds) + Speed * Speed / (2.0 * ApproachBrakeCmS2) + 3.0 + 40.0;
				const FApproachRun Run = RunApproach(bClimb, Fps, Speed, 5.0 + Need + Speed * 0.5, /*bAssist=*/false, 5.0 + Need);
				if (!TestTrue(*FString::Printf(TEXT("%s: the made-up robot and its ground can be traced"), *Case), Run.bReady))
				{
					return false;
				}
				++Spare;
				if (Run.bBad || !Run.bClear)
				{
					AddInfo(Case + Run.Trace);
				}
				TestTrue(*FString::Printf(TEXT("%s: the crossing began %s"), *Case, *Run.Ended), Run.bTook);
				TestTrue(*FString::Printf(TEXT("%s: no contact (at least %.1f cm short%s) %s"), *Case, Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT("; %.1f cm past"), Run.BadCm) : TEXT(""),
							 *Run.Ended),
					!Run.bBad && Run.bClear);
				TestRolledThrough(*this, Case, Run, /*bExpectRoll=*/true);
			}
		}
	}
	TestEqual(TEXT("every case with room to spare was run"), Spare, 12);

	// Its lifts too slow to be at its crossing height by the time it gets to its first stop at anything but a creep (the
	// elevators at 0.8 deg/s: about seventeen seconds): it still brakes to rest at that stop, as its braking curve has it
	// (within the centimetre or two that curve runs over from a full-stick take-over: its front tyres at least 1.5 cm short
	// of the face or edge), and waits there. Catches: a roll on through a stop whose lifts will not be there in time (held
	// only by the bound, half a centimetre short of the face or edge), or no floor under how slowly it rolls.
	int32 Slow = 0;
	for (const bool bClimb : { true, false })
	{
		for (const double Fps : { 16.0, 30.0 })
		{
			const double  Speed = 120.0;
			const FString Case = FString::Printf(TEXT("its lifts slow, %s at %.0f cm/s, %.0f frames a second"), bClimb ? TEXT("climbing") : TEXT("descending"), Speed, Fps);
			const double  Need = Speed * (2.0 / Fps + ApproachLagSeconds) + Speed * Speed / (2.0 * ApproachBrakeCmS2) + 3.0;
			FApproachTune Tune;
			Tune.ElevatorDegS = 0.8f;
			const FApproachRun Run = RunApproach(bClimb, Fps, Speed, 5.0 + Need + Speed * 0.5, /*bAssist=*/false, 5.0 + Need, Tune);
			if (!TestTrue(*FString::Printf(TEXT("%s: the made-up robot and its ground can be traced"), *Case), Run.bReady))
			{
				return false;
			}
			++Slow;
			if (Run.bBad || !Run.bClear)
			{
				AddInfo(Case + Run.Trace);
			}
			AddInfo(FString::Printf(TEXT("%s: at its crossing height %.2f s after the take-over, past its first stop %.2f s; till then least speed %.1f cm/s, the front tyres at "
										 "least %.1f cm short of the face or edge; at least %.1f cm short%s"),
				*Case, Run.RaisedAt, Run.PastStopAt, Run.LeastSpeedCmS, Run.LeastFrontCm, Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT(", %.1f cm past"), Run.BadCm) : TEXT("")));
			TestTrue(*FString::Printf(TEXT("%s: the crossing began %s"), *Case, *Run.Ended), Run.bTook);
			TestTrue(*FString::Printf(TEXT("%s: went on to its first stop at its own pace (within 10 cm of the face or edge %.2f s after the take-over) and braked to rest there to wait for its crossing height (least %.1f cm/s), its front tyres short of the face or edge (at least %.1f cm)"),
						 *Case, Run.NearAt, Run.LeastSpeedCmS, Run.LeastFrontCm),
				Run.RaisedAt >= 0.0 && Run.NearAt >= 0.0 && Run.NearAt < 4.0 && Run.NearAt < Run.RaisedAt && Run.LeastSpeedCmS < 1.0 && Run.LeastFrontCm >= 1.5);
			TestTrue(*FString::Printf(TEXT("%s: no contact (at least %.1f cm short%s) %s"), *Case, Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT("; %.1f cm past"), Run.BadCm) : TEXT(""),
						 *Run.Ended),
				!Run.bBad && Run.bClear);
		}
	}
	TestEqual(TEXT("every slow-lift case was run"), Slow, 4);

	// Its lifts a little slow (the elevators at 2.4 deg/s: about six seconds), asked for with only a stop's room at 90 and
	// 120 cm/s: from that speed with that room it could only get to its first stop as they arrive at a creep under its
	// floor, so it brakes to rest there as the stop's braking curve has it (its front tyres at least 1.5 cm short of the
	// face or edge) and waits. Catches: a roll through a stop that it cannot slow down for in time (it would run on past
	// it, held only by the bound, half a centimetre short of the face or edge).
	int32 Little = 0;
	for (const bool bClimb : { true, false })
	{
		for (const double Fps : { 16.0, 30.0 })
		{
			for (const double Speed : { 90.0, 120.0 })
			{
				const FString Case = FString::Printf(TEXT("its lifts a little slow, %s at %.0f cm/s, %.0f frames a second"), bClimb ? TEXT("climbing") : TEXT("descending"), Speed, Fps);
				const double  Need = Speed * (2.0 / Fps + ApproachLagSeconds) + Speed * Speed / (2.0 * ApproachBrakeCmS2) + 3.0;
				FApproachTune Tune;
				Tune.ElevatorDegS = 2.4f;
				const FApproachRun Run = RunApproach(bClimb, Fps, Speed, 5.0 + Need + Speed * 0.5, /*bAssist=*/false, 5.0 + Need, Tune);
				if (!TestTrue(*FString::Printf(TEXT("%s: the made-up robot and its ground can be traced"), *Case), Run.bReady))
				{
					return false;
				}
				++Little;
				if (Run.bBad || !Run.bClear)
				{
					AddInfo(Case + Run.Trace);
				}
				AddInfo(FString::Printf(TEXT("%s: at its crossing height %.2f s after the take-over, past its first stop %.2f s; till then least speed %.1f cm/s, the front tyres at least %.1f cm short of the face or edge; at least %.1f cm short%s %s"),
					*Case, Run.RaisedAt, Run.PastStopAt, Run.LeastSpeedCmS, Run.LeastFrontCm, Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT(", %.1f cm past"), Run.BadCm) : TEXT(""), *Run.Ended));
				TestTrue(*FString::Printf(TEXT("%s: the crossing began %s"), *Case, *Run.Ended), Run.bTook);
				TestTrue(*FString::Printf(TEXT("%s: braked to rest to wait for its crossing height (least %.1f cm/s), its front tyres held short of the face or edge (at least %.1f cm)"), *Case,
							 Run.LeastSpeedCmS, Run.LeastFrontCm),
					Run.RaisedAt >= 0.0 && Run.LeastSpeedCmS < 1.0 && Run.LeastFrontCm >= 1.5);
				TestTrue(*FString::Printf(TEXT("%s: no contact (at least %.1f cm short%s) %s"), *Case, Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT("; %.1f cm past"), Run.BadCm) : TEXT(""), *Run.Ended),
					!Run.bBad && Run.bClear);
			}
		}
	}
	TestEqual(TEXT("every little-slow case was run"), Little, 8);

	// With that room to spare, the rider lets go of the stick a second while it rolls on, at places from well short of its
	// first stop to past it: it pauses (braked) and stops short, then goes on when held forward again. Catches: a roll too
	// fast near a stop to stop short of the face or edge when it must, or one that passes its first stop before its
	// crossing height.
	int32 Paused = 0;
	for (const bool bClimb : { true, false })
	{
		for (const double Fps : { 16.0, 30.0 })
		{
			for (const double LetGoAtCm : { 40.0, 20.0, 10.0, 6.0, 3.0 })
			{
				const double  Speed = 120.0;
				const FString Case = FString::Printf(TEXT("let go %.0f cm short, %s at %.0f cm/s, %.0f frames a second"), LetGoAtCm, bClimb ? TEXT("climbing") : TEXT("descending"), Speed, Fps);
				const double  Need = Speed * (2.0 / Fps + ApproachLagSeconds) + Speed * Speed / (2.0 * ApproachBrakeCmS2) + 3.0 + 40.0;
				FApproachTune Tune;
				Tune.LetGoAtCm = LetGoAtCm;
				const FApproachRun Run = RunApproach(bClimb, Fps, Speed, 5.0 + Need + Speed * 0.5, /*bAssist=*/false, 5.0 + Need, Tune);
				if (!TestTrue(*FString::Printf(TEXT("%s: the made-up robot and its ground can be traced"), *Case), Run.bReady))
				{
					return false;
				}
				++Paused;
				if (Run.bBad || !Run.bClear)
				{
					AddInfo(Case + Run.Trace);
				}
				AddInfo(FString::Printf(TEXT("%s: at least %.1f cm short%s; at its crossing height %.2f s, past its first stop %.2f s"), *Case, Run.LeastGapCm,
					Run.bBad ? *FString::Printf(TEXT(", %.1f cm past"), Run.BadCm) : TEXT(""), Run.RaisedAt, Run.PastStopAt));
				TestTrue(*FString::Printf(TEXT("%s: the crossing began %s"), *Case, *Run.Ended), Run.bTook);
				TestTrue(*FString::Printf(TEXT("%s: the stick let go paused it"), *Case), Run.bPaused);
				TestTrue(*FString::Printf(TEXT("%s: never past its first stop before its crossing height (there %.2f s, past %.2f s)"), *Case, Run.RaisedAt, Run.PastStopAt),
					Run.RaisedAt >= 0.0 && (Run.PastStopAt < 0.0 || Run.PastStopAt >= Run.RaisedAt));
				TestTrue(*FString::Printf(TEXT("%s: no contact, and on across once held forward again (at least %.1f cm short%s) %s"), *Case, Run.LeastGapCm,
							 Run.bBad ? *FString::Printf(TEXT("; %.1f cm past"), Run.BadCm) : TEXT(""), *Run.Ended),
					!Run.bBad && Run.bClear);
			}
		}
	}
	TestEqual(TEXT("every let-go case was run"), Paused, 20);

	// With that room to spare, climbing, the lifts do not do as they are told: their servos run 2 s behind (the front
	// omni wheels clear the curb that much after the crossing foresees), or stall as it takes over (they never rise,
	// though the crossing's commands have them up and it is at its crossing height by them). It rolls on toward the curb
	// as for lifts that come, and stops short of the face all the same, then goes on once they are up (stalled, it waits
	// and faults). Catches: a roll through a stop with nothing to stop it short of the face should what it waits for not
	// come when foreseen.
	int32 Failing = 0;
	for (const bool bStall : { false, true })
	{
		for (const double Fps : { 16.0, 30.0 })
		{
			for (const double Speed : { 60.0, 90.0, 120.0 })
			{
				const FString Case = FString::Printf(TEXT("the lifts %s, climbing at %.0f cm/s, %.0f frames a second"), bStall ? TEXT("stalled") : TEXT("2 s behind"), Speed, Fps);
				const double  Need = Speed * (2.0 / Fps + ApproachLagSeconds) + Speed * Speed / (2.0 * ApproachBrakeCmS2) + 3.0 + 40.0;
				FApproachTune Tune;
				Tune.bLiftsStall = bStall;
				Tune.LiftLagSeconds = 2.0;
				const FApproachRun Run = RunApproach(/*bClimb=*/true, Fps, Speed, 5.0 + Need + Speed * 0.5, /*bAssist=*/false, 5.0 + Need, Tune);
				if (!TestTrue(*FString::Printf(TEXT("%s: the made-up robot and its ground can be traced"), *Case), Run.bReady))
				{
					return false;
				}
				++Failing;
				if (Run.bBad)
				{
					AddInfo(Case + Run.Trace);
				}
				AddInfo(FString::Printf(TEXT("%s: the front tyres at least %.1f cm short of the face%s %s"), *Case, Run.LeastGapCm,
					Run.bBad ? *FString::Printf(TEXT(", %.1f cm past"), Run.BadCm) : TEXT(""), *Run.Ended));
				TestTrue(*FString::Printf(TEXT("%s: the crossing began %s"), *Case, *Run.Ended), Run.bTook);
				TestTrue(*FString::Printf(TEXT("%s: the front omni wheels never met the face (at least %.1f cm short%s) %s"), *Case, Run.LeastGapCm,
							 Run.bBad ? *FString::Printf(TEXT("; %.1f cm past"), Run.BadCm) : TEXT(""), *Run.Ended),
					!Run.bBad && Run.LeastGapCm > 0.0 && Run.bClear != bStall);
			}
		}
	}
	TestEqual(TEXT("every case of lifts that do not do as told was run"), Failing, 12);

	// The stepped style, taken over on the move: it is slowed to rest at the robot's braking as it levels (not braked at
	// once: the brakes stop it in a fraction of a second), well short of the curb, then steps on (going down, its own
	// approach at ApproachSpeedCmS then ends its drive wheels' hubs within a centimetre or so of the edge on this plant's
	// lag, from rest as well: reported, not looked at here). Catches: the drive wheels told to stop on the tick the
	// crossing begins.
	int32 Stepped = 0;
	for (const bool bClimb : { true, false })
	{
		for (const double Fps : { 16.0, 30.0 })
		{
			for (const double Speed : { 90.0, 120.0, 150.0 })
			{
				const FString Case = FString::Printf(TEXT("stepped, %s at %.0f cm/s, %.0f frames a second"), bClimb ? TEXT("climbing") : TEXT("descending"), Speed, Fps);
				const double  Need = Speed * (2.0 / Fps + ApproachLagSeconds) + Speed * Speed / (2.0 * ApproachBrakeCmS2) + 3.0;
				FApproachTune Tune;
				Tune.bStepped = true;
				const FApproachRun Run = RunApproach(bClimb, Fps, Speed, 5.0 + Need + Speed * 0.5, /*bAssist=*/false, 5.0 + Need, Tune);
				if (!TestTrue(*FString::Printf(TEXT("%s: the made-up robot and its ground can be traced"), *Case), Run.bReady))
				{
					return false;
				}
				++Stepped;
				if (Run.bBad || !Run.bClear)
				{
					AddInfo(Case + Run.Trace);
				}
				AddInfo(FString::Printf(TEXT("%s: taken over %.1f cm short, at rest %.1f cm short, at least %.1f cm short%s; the front tyres at the face or edge %.2f s after the take-over %s"), *Case,
					Run.TookGapCm, Run.FirstRestGapCm, Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT(", %.1f cm past"), Run.BadCm) : TEXT(""), Run.FaceAt, *Run.Ended));
				TestTrue(*FString::Printf(TEXT("%s: the crossing began %s"), *Case, *Run.Ended), Run.bTook);
				TestTrue(*FString::Printf(TEXT("%s: brought to rest well short of the curb from its speed (%.1f cm short)"), *Case, Run.FirstRestGapCm), Run.FirstRestGapCm >= 5.0);
				if (bClimb)
				{
					TestTrue(*FString::Printf(TEXT("%s: no contact (at least %.1f cm short%s) %s"), *Case, Run.LeastGapCm, Run.bBad ? *FString::Printf(TEXT("; %.1f cm past"), Run.BadCm) : TEXT(""),
								 *Run.Ended),
						!Run.bBad && Run.bClear);
				}
				TestTrue(*FString::Printf(TEXT("%s: slowed from its speed, not stopped at once (told %.1f cm/s just after it began, at %.0f)"), *Case, Run.SlowAskedCmS, Run.TookSpeedCmS),
					Run.SlowAskedCmS > 0.6 * Run.TookSpeedCmS);
			}
		}
	}
	TestEqual(TEXT("every stepped case was run"), Stepped, 12);
	return true;
}

// Catches: a mass model that puts the chassis-fixed mass -- the seat, the rider and the arm -- at the chassis origin's
// height and on its middle line: pitched, its ground point is then where a centre of mass 30 cm up is not, and the
// rear-lift rule, the margin and the debug view's sphere read it there.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsRammpGen1CurbFixedMassHeight,
	"Ramms.Curb.RammpGen1.FixedMassHeight",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsRammpGen1CurbFixedMassHeight::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	FGen1Rig R(/*bWithLevel=*/false);
	if (!TestTrue(TEXT("the made-up Gen1"), R.IsReady()))
	{
		return false;
	}
	// Pitched 10 deg nose up, the drive axle square to the edge (Along's normal, +X).
	R.PoseAt(FVector2D(10.0, 0.0));
	const FVector Low = FRammsRammpGen1CurbTestAccess::ComNow(*R.Curb);
	const float	  LowAhead = FRammsRammpGen1CurbTestAccess::ComAheadOfAxle(*R.Curb);
	R.Curb->Config.FixedComUpCm = 30.0f;
	R.Curb->Config.FixedComRightCm = 2.0f;
	const FVector High = FRammsRammpGen1CurbTestAccess::ComNow(*R.Curb);
	const float	  HighAhead = FRammsRammpGen1CurbTestAccess::ComAheadOfAxle(*R.Curb);
	// The fixed 100 kg of 120 moved 30 up and 2 right on the chassis.
	const double  Share = 100.0 / 120.0;
	const FVector Expected = R.Bodies.FindRef(TEXT("chassis"))->GetComponentTransform().TransformVector(FVector(0.0, 2.0, 30.0)) * Share;
	TestTrue(*FString::Printf(TEXT("the centre of mass moved %s with the fixed mass's height and place across (%s expected)"), *(High - Low).ToString(), *Expected.ToString()),
		(High - Low).Equals(Expected, 1e-3));
	TestTrue(*FString::Printf(TEXT("... its ground point %.2f cm further aft, as 30 cm up pitched 10 deg nose up puts it"), Low.X - High.X),
		FMath::IsNearlyEqual(Low.X - High.X, Share * 30.0 * FMath::Sin(FMath::DegreesToRadians(10.0)), 1e-3));
	TestTrue(*FString::Printf(TEXT("the rear-lift rule reads it %.2f cm less ahead of the drive axle"), LowAhead - HighAhead),
		FMath::IsNearlyEqual(static_cast<double>(LowAhead - HighAhead), Low.X - High.X, 1e-3));
	return true;
}

// Catches: the physics' stability drawn as valid with nothing bearing (in the air off a curb, the first frames after a
// spawn or a reset): the view then printed the lowest double as its margin, drew a line down to a ground at z 0, and
// graphed it.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsRammpGen1CurbPhysicsNothingBears,
	"Ramms.Curb.RammpGen1.PhysicsWithNothingBearing",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FRammsRammpGen1CurbPhysicsNothingBears::RunTest(const FString& Parameters)
{
	using namespace RammsLevelGen1Tests;
	using RammsCurb::EGraphSeries;
	IConsoleVariable* Var = IConsoleManager::Get().FindConsoleVariable(TEXT("Ramms.Curb.DebugPhysicsCom"));
	if (!TestNotNull(TEXT("Ramms.Curb.DebugPhysicsCom"), Var))
	{
		return false;
	}
	const FString Was = Var->GetString();
	Var->Set(TEXT("1"), ECVF_SetByCode);
	FGen1Rig R(/*bWithLevel=*/false);
	bool	 bOk = TestTrue(TEXT("the made-up Gen1"), R.IsReady());
	if (bOk)
	{
		// The backend says where the robot's mass is, and that nothing of it bears.
		R.Log->MassKg = 120.0f;
		R.Log->CentreOfMass = R.Origin + FVector(20.0, 0.0, 30.0);
		R.Log->OtherBodies = TArray<FRammsWheelGround>();
		R.Curb->DebugView.bRobot = true;
		R.Curb->DebugView.bLabels = true;
		R.Curb->DebugView.bGraphs = true;
		FRammsRammpGen1CurbTestAccess::TickDebugView(*R.Curb, 1.0f / 30.0f);
		const RammsRammpGen1Curb::FViewState& View = FRammsRammpGen1CurbTestAccess::View(*R.Curb);
		TestTrue(TEXT("the view's physics: its centre of mass, no margin"), View.Physics.bCentreOfMass && !View.Physics.bValid && View.Physics.Margin.support == 0);
		TestTrue(TEXT("... no margin graphed, its distance ahead of the axle graphed"),
			View.Graph.Num() > 0 && !View.Graph.Last().Has(EGraphSeries::MarginPhysics) && View.Graph.Last().Has(EGraphSeries::ComAheadOfAxlePhysics));
		FString Physics;
		for (const RammsCurb::FDebugLabel& L : View.Labels)
		{
			Physics = L.Text.StartsWith(TEXT("centre of mass (physics")) ? L.Text : Physics;
			TestFalse(*FString::Printf(TEXT("no label prints a figure that is no figure ('%s...')"), *L.Text.Left(80)), L.Text.Contains(TEXT("179769")));
		}
		TestTrue(*FString::Printf(TEXT("... its label says none ('%s')"), *Physics), Physics.Contains(TEXT("margin none")));
	}
	Var->Set(*Was, ECVF_SetByCode);
	return bOk;
}

#endif // WITH_DEV_AUTOMATION_TESTS
