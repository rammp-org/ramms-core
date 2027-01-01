// Copyright Epic Games, Inc. All Rights Reserved.

// The robot base's emergency stop and simulated power loss, on a made-up robot
// over a backend that records everything it is told: two wheels, a profiled
// lift, an unprofiled hinge and a joint with no power-off brake. What the
// stop asks of the backend, that every motor write is refused while it is
// latched, where each position actuator is held, what the books say after,
// what a reset and a restore wait for, that the wheels' stop brakes outlive
// the stop until a wheel is driven -- on a backend that keeps a stop itself
// and on one that cannot -- and the control surface's Safety group over it.

#include "CoreMinimal.h"
#include "Engine/DataTable.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/AutomationTest.h"
#include "UObject/Package.h"

#include "RammsActuationBackend.h"
#include "RammsActuationBackendRegistry.h"
#include "RammsMotorSpec.h"
#include "RammsRobotBaseComponent.h"
#include "RammsRobotControlSurfaceComponent.h"
#include "RammsRobotStop.h"
#include "Components/ChildActorComponent.h"
#include "Engine/TargetPoint.h"
#include "GripperControllerComponent.h"
#include "RammpGen1ControllerComponent.h"
#include "RammsControlContributor.h"
#include "RammsCurbNegotiationController.h"
#include "RammsDifferentialDriveController.h"
#include "RammsHolonomicDriveController.h"
#include "HAL/IConsoleManager.h"
#include "RammsRammpGen1CurbController.h"
#include "RammsRobotCameraComponent.h"

#include <limits>

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsStopBaseTests
{
	const FName WheelL(TEXT("stop_wheel_l"));
	const FName WheelR(TEXT("stop_wheel_r"));
	const FName Lift(TEXT("stop_lift"));   // profiled: 0.5 units/s
	const FName Hinge(TEXT("stop_hinge")); // not profiled
	const FName Loose(TEXT("stop_loose")); // no power-off brake

	/** What the backend was told, and what it says back. */
	struct FRecorded
	{
		// what it can do
		bool bKeepsStops = true;
		bool bRunsProfiles = false;
		// its world
		double			   Time = 0.0;
		TMap<FName, float> Value; // each joint's reading
		TMap<FName, float> Rate;
		FVector			   WheelPlace = FVector::ZeroVector; // moved by a test to make the robot roll
		TMap<FName, float> Resume;							 // GetMotorStopState's resume command, per motor
		// what it was told
		int32				   Writes = 0; // SetCommand, SetVelocityDrive / Servo, SetPositionProfile, ReleaseMotor, SetMotorTorqueLimit with a range
		TMap<FName, float>	   Command;
		TMap<FName, bool>	   Brake;
		TMap<FName, float>	   ProfileTarget;
		TMap<FName, float>	   ProfileStart;
		TSet<FName>			   Released;
		int32				   StopCalls = 0;
		int32				   WhereTheyStandCalls = 0; // stops asked afresh where everything stands (a simulation reset kept)
		FRammsStopRequest	   LastStop;
		TMap<FName, float>	   HeldAt; // what a Hold on a profile it runs reports
		TMap<FName, float>	   Parked; // a motor let go: where the backend parked it (its reading then), until it is commanded again
		TMap<FName, FVector2D> Limit;  // the torque limits in force
		int32				   LimitClears = 0;
		TSet<FName>			   LimitedAtStop; // motors a stop was asked to hold within their torque limit, and still had one then
		/** The clock stands at this for the stop's GetMotorStopState: a held motor's resume is known. */
		bool bResumeKnown = true;
		/** The right wheel has no brake the backend can close (its row still says it has one). */
		bool				   bNoBrakeOnRight = false;
		/** The motors whose joints are slides (values in cm). */
		TSet<FName> Linear;
		/** What the robot stands on, where the backend says (GetGroundSupport): each wheel's load (N), a 100 kg robot. */
		bool				   bGround = false;
		TMap<FName, float>	   Bear;
		const FRammsMotorStop* Find(FName MotorId) const
		{
			return LastStop.Motors.FindByPredicate([MotorId](const FRammsMotorStop& E) { return E.MotorId == MotorId; });
		}
	};

	class FRecordingBackend final : public IRammsActuationBackend
	{
	public:
		explicit FRecordingBackend(TSharedRef<FRecorded> InR)
			: R(InR)
		{
		}
		virtual bool Initialize(URammsRobotBaseComponent&) override { return true; }
		virtual void SetCommand(FName MotorId, float Value) override
		{
			++R->Writes;
			R->Command.Add(MotorId, Value);
			R->Parked.Remove(MotorId);
		}
		virtual float GetValue(FName MotorId) const override { return R->Value.FindRef(MotorId); }
		virtual float GetVelocity(FName MotorId) const override { return R->Rate.FindRef(MotorId); }
		virtual bool  IsMotorLinear(FName MotorId) const override { return R->Linear.Contains(MotorId); }
		virtual bool  ReleaseMotor(FName MotorId) override
		{
			++R->Writes;
			R->Released.Add(MotorId);
			R->Parked.Add(MotorId, R->Value.FindRef(MotorId));
			return true;
		}
		virtual bool GetMotorTransform(FName MotorId, FTransform& OutWorld) const override
		{
			if (MotorId == WheelL || MotorId == WheelR)
			{
				OutWorld = FTransform(R->WheelPlace + FVector(0.0, MotorId == WheelL ? -30.0 : 30.0, 0.0));
				return true;
			}
			return false;
		}
		virtual double GetSimulationTime() const override { return R->Time; }
		virtual bool   SetVelocityDrive(FName MotorId, float, const FRammsVelocityGains&, float, float) override
		{
			++R->Writes;
			return true;
		}
		virtual bool SetVelocityServo(FName MotorId, float, const FRammsVelocityGains&, float, float, const FRammsVelocityServoExtras&) override
		{
			++R->Writes;
			return true;
		}
		virtual bool SetPositionProfile(FName MotorId, float Target, float, float, float StartFrom) override
		{
			if (!R->bRunsProfiles)
			{
				return false;
			}
			++R->Writes;
			R->ProfileTarget.Add(MotorId, Target);
			if (FMath::IsFinite(StartFrom))
			{
				R->ProfileStart.Add(MotorId, StartFrom);
			}
			return true;
		}
		virtual bool HasMotorBrake(FName MotorId) const override { return MotorId == WheelL || (MotorId == WheelR && !R->bNoBrakeOnRight); }
		virtual bool SetMotorBrake(FName MotorId, bool bEngaged) override
		{
			if (!HasMotorBrake(MotorId))
			{
				return false;
			}
			R->Brake.Add(MotorId, bEngaged);
			return true;
		}
		virtual bool SetMotorTorqueLimit(FName MotorId, float MinTorque, float MaxTorque) override
		{
			if (MinTorque < MaxTorque)
			{
				++R->Writes;
				R->Limit.Add(MotorId, FVector2D(MinTorque, MaxTorque));
			}
			else
			{
				R->LimitClears += R->Limit.Remove(MotorId);
			}
			return true;
		}
		virtual bool SetMotorStops(const FRammsStopRequest& Request, TArray<float>* OutHeldAt) override
		{
			if (OutHeldAt)
			{
				OutHeldAt->Init(NAN, Request.Motors.Num());
			}
			if (!R->bKeepsStops)
			{
				return false;
			}
			++R->StopCalls;
			R->WhereTheyStandCalls += Request.bWhereTheyStand ? 1 : 0;
			R->LastStop = Request;
			for (const FRammsMotorStop& Entry : Request.Motors)
			{
				if (Entry.bWithinTorqueLimit && R->Limit.Contains(Entry.MotorId))
				{
					R->LimitedAtStop.Add(Entry.MotorId);
				}
			}
			for (int32 i = 0; OutHeldAt && i < Request.Motors.Num(); ++i)
			{
				const FName MotorId = Request.Motors[i].MotorId;
				if (Request.Motors[i].Stop != ERammsMotorStop::Hold || FMath::IsFinite(Request.Motors[i].Command))
				{
					continue;
				}
				// Held with no place given: where a profile it runs froze; else where it is commanded now -- parked
				// where it was let go, or the last command it was given (none: it cannot say).
				if (const float* Held = R->HeldAt.Find(MotorId))
				{
					(*OutHeldAt)[i] = *Held;
				}
				else if (const float* Parked = R->Parked.Find(MotorId))
				{
					(*OutHeldAt)[i] = *Parked;
				}
				else if (const float* Told = R->Command.Find(MotorId))
				{
					(*OutHeldAt)[i] = *Told;
				}
			}
			return true;
		}
		virtual bool GetGroundSupport(TConstArrayView<FName> WheelMotors, float, FRammsGroundSupport& Out) const override
		{
			if (!R->bGround)
			{
				return false;
			}
			Out = FRammsGroundSupport();
			Out.MassKg = 100.0f;
			for (const FName& Wheel : WheelMotors)
			{
				FRammsWheelGround& G = Out.Wheels.AddDefaulted_GetRef();
				G.NormalForceN = R->Bear.FindRef(Wheel);
				G.bBearing = G.NormalForceN > 0.0f;
			}
			return true;
		}
		virtual bool GetMotorStopState(FName MotorId, FRammsMotorStopState& Out) const override
		{
			const FRammsMotorStop* Entry = R->Find(MotorId);
			if (!R->bKeepsStops || !Entry || (Entry->Stop == ERammsMotorStop::None && !Entry->bBrake))
			{
				return false;
			}
			Out.bInForce = true;
			Out.bHeld = Entry->Stop == ERammsMotorStop::Hold || (Entry->Stop == ERammsMotorStop::Off && Entry->bBrake && Entry->BrakeTorque == FRammsMotorStop::NoSlip);
			Out.bResumeKnown = R->bResumeKnown && R->Resume.Contains(MotorId);
			Out.ResumeCommand = R->Resume.Contains(MotorId) ? R->Resume[MotorId] : R->Value.FindRef(MotorId);
			return true;
		}

	private:
		TSharedRef<FRecorded> R;
	};

	/** A bare game world, an actor with a robot base over the recording backend, and (asked for) a control surface. */
	struct FStopRig
	{
		UWorld*								World = nullptr;
		AActor*								Actor = nullptr;
		URammsRobotBaseComponent*			Base = nullptr;
		URammsRobotControlSurfaceComponent* Surface = nullptr;
		TSharedRef<FRecorded>				R = MakeShared<FRecorded>();
		FRammsActuationBackendFactory		Previous;
		double								SurfaceClock = 1000.0;

		explicit FStopRig(bool bWithSurface = false, bool bKeepsStops = true, bool bRunsProfiles = false)
		{
			R->bKeepsStops = bKeepsStops;
			R->bRunsProfiles = bRunsProfiles;
			Previous = RammsActuationBackends::GetMujocoFactory();
			TSharedRef<FRecorded> Shared = R;
			RammsActuationBackends::RegisterMujocoFactory(
				FRammsActuationBackendFactory::CreateLambda([Shared](URammsRobotBaseComponent&) -> IRammsActuationBackend* { return new FRecordingBackend(Shared); }));
			World = UWorld::CreateWorld(EWorldType::Game, /*bInformEngineOfWorld=*/false);
			if (World == nullptr)
			{
				return;
			}
			GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
			Actor = World->SpawnActor<AActor>();
			if (Actor == nullptr)
			{
				return;
			}
			UDataTable* Table = NewObject<UDataTable>(GetTransientPackage());
			Table->RowStruct = FRammsMotorSpec::StaticStruct();
			const auto Row = [Table](FName Id, ERammsActuatorType Type, TFunctionRef<void(FRammsMotorSpec&)> Set) {
				FRammsMotorSpec Spec;
				Spec.Id = Id;
				Spec.Type = Type;
				Set(Spec);
				Table->AddRow(Id, Spec);
			};
			Row(WheelL, ERammsActuatorType::Torque, [](FRammsMotorSpec& S) {
				S.ControlRange = FVector2D(-50.0, 50.0);
				S.BrakeTorque = 80.0f;
			});
			Row(WheelR, ERammsActuatorType::Torque, [](FRammsMotorSpec& S) {
				S.ControlRange = FVector2D(-50.0, 50.0);
				S.BrakeTorque = 80.0f;
				S.EStopBrakeTorque = 120.0f;
			});
			Row(Lift, ERammsActuatorType::Position, [](FRammsMotorSpec& S) {
				S.ControlRange = FVector2D(-2.0, 2.0);
				S.MaxVelocity = 0.5f;
				S.BrakeTorque = 300.0f;
			});
			Row(Hinge, ERammsActuatorType::Position, [](FRammsMotorSpec& S) { S.ControlRange = FVector2D(-2.0, 2.0); });
			Row(Loose, ERammsActuatorType::Position, [](FRammsMotorSpec& S) {
				S.ControlRange = FVector2D(-2.0, 2.0);
				S.bHasPowerLossBrake = false;
			});
			Base = NewObject<URammsRobotBaseComponent>(Actor, TEXT("RobotBase"));
			Base->MotorTable = Table;
			Base->RegisterComponent();
			Base->BeginPlay();
			if (bWithSurface)
			{
				Surface = NewObject<URammsRobotControlSurfaceComponent>(Actor, TEXT("Surface"));
				Surface->RegisterComponent();
				static_cast<UActorComponent*>(Surface)->BeginPlay();
				Surface->SetClockForTesting([this]() { return SurfaceClock; });
				Surface->RebuildControlSurface();
			}
		}

		~FStopRig()
		{
			if (World != nullptr)
			{
				if (Actor != nullptr)
				{
					for (UActorComponent* Component : Actor->GetComponents())
					{
						if (Component && Component->HasBegunPlay())
						{
							Component->EndPlay(EEndPlayReason::Destroyed);
						}
					}
					Actor->Destroy();
				}
				GEngine->DestroyWorldContext(World);
				World->DestroyWorld(false);
			}
			if (Previous.IsBound())
			{
				RammsActuationBackends::RegisterMujocoFactory(Previous);
			}
			else
			{
				RammsActuationBackends::UnregisterMujocoFactory();
			}
		}

		bool IsReady() const { return Base && Base->HasBackend(); }

		/** Ticks of Dt over Seconds, the backend's clock and the surface's moving with them. */
		void Run(double Seconds, double Dt = 0.1)
		{
			for (int32 k = 0, n = FMath::RoundToInt32(Seconds / Dt); k < n; ++k)
			{
				R->Time += Dt;
				SurfaceClock += Dt;
				Base->TickComponent(static_cast<float>(Dt), LEVELTICK_All, nullptr);
			}
		}

		bool Reset(FString* OutWhy = nullptr)
		{
			FString	   Why;
			const bool bReset = Base->ResetEmergencyStop(Why);
			if (OutWhy)
			{
				*OutWhy = Why;
			}
			return bReset;
		}
	};
} // namespace RammsStopBaseTests

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseReachesEveryMotor, "Ramms.Stop.Base.StopReachesEveryMotor", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseReachesEveryMotor::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	{
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.Base->SetMotorCommand(Hinge, 0.7f);
		Rig.Base->TriggerEmergencyStop();
		const FRecorded& R = *Rig.R;
		TestEqual(TEXT("the emergency stop is one request for the whole robot"), R.StopCalls, 1);
		TestEqual(TEXT("...naming every motor of the registry"), R.LastStop.Motors.Num(), 5);
		for (const FName Wheel : { WheelL, WheelR })
		{
			const FRammsMotorStop* E = R.Find(Wheel);
			TestTrue(TEXT("a wheel: its motor off, its brake closed"), E && E->Stop == ERammsMotorStop::Off && E->bBrake);
		}
		TestTrue(TEXT("a wheel with no e-stop figure: braked as its row rates it (0)"), R.Find(WheelL) && R.Find(WheelL)->BrakeTorque == 0.0f);
		TestTrue(TEXT("a wheel with an e-stop figure: braked at it"), R.Find(WheelR) && R.Find(WheelR)->BrakeTorque == 120.0f);
		for (const FName Servo : { Lift, Hinge, Loose })
		{
			const FRammsMotorStop* E = R.Find(Servo);
			TestTrue(TEXT("a position actuator: held under power, no brake"), E && E->Stop == ERammsMotorStop::Hold && !E->bBrake);
		}
		TestTrue(TEXT("an unprofiled actuator: no place given, the backend holds it where it is commanded now"), R.Find(Hinge) && !FMath::IsFinite(R.Find(Hinge)->Command));
		TestTrue(TEXT("one never commanded: where it is commanded now (no place given)"), R.Find(Loose) && !FMath::IsFinite(R.Find(Loose)->Command));
		// What the backend said it holds each at is the stop's from the next sending on: it does not follow
		// whatever is staged meanwhile.
		Rig.Run(0.1);
		TestTrue(TEXT("...and sent again, the stop names the place the backend held it at: the value it was last told"), R.Find(Hinge) && R.Find(Hinge)->Command == 0.7f);
		TestTrue(TEXT("...one never commanded still has none"), R.Find(Loose) && !FMath::IsFinite(R.Find(Loose)->Command));
		TestTrue(TEXT("the rest of the robot is held too"), R.LastStop.Others.Stop == ERammsMotorStop::Hold);
		TestTrue(TEXT("the state says so"), Rig.Base->GetStopState() == ERammsStopState::EmergencyStop && Rig.Base->IsStopActive() && Rig.Base->AreStopBrakesClosed());
	}
	{
		FStopRig Rig;
		Rig.Base->StopSettings.ActuatorsWithoutPowerLossBrake = { FName(TEXT("arm_wrist")) };
		Rig.Base->SimulatePowerLoss();
		const FRecorded& R = *Rig.R;
		TestEqual(TEXT("a power loss names every motor too"), R.LastStop.Motors.Num(), 5);
		for (const FRammsMotorStop& E : R.LastStop.Motors)
		{
			TestTrue(TEXT("no power: every motor off"), E.Stop == ERammsMotorStop::Off);
		}
		TestTrue(TEXT("a wheel's brake as at an emergency stop"), R.Find(WheelR) && R.Find(WheelR)->bBrake && R.Find(WheelR)->BrakeTorque == 120.0f);
		TestTrue(TEXT("an actuator with a brake figure: braked at it"), R.Find(Lift) && R.Find(Lift)->bBrake && R.Find(Lift)->BrakeTorque == 300.0f);
		TestTrue(TEXT("one without a figure: its brake does not slip"), R.Find(Hinge) && R.Find(Hinge)->bBrake && R.Find(Hinge)->BrakeTorque == FRammsMotorStop::NoSlip);
		TestTrue(TEXT("one without a power-off brake: off and free"), R.Find(Loose) && !R.Find(Loose)->bBrake);
		TestTrue(TEXT("the rest of the robot: off, braked without slip, but for those named free"), R.LastStop.Others.Stop == ERammsMotorStop::Off && R.LastStop.Others.bBrake && R.LastStop.Others.BrakeTorque == FRammsMotorStop::NoSlip && R.LastStop.OthersWithoutBrake.Contains(FName(TEXT("arm_wrist"))));
		TestTrue(TEXT("the state says so"), Rig.Base->GetStopState() == ERammsStopState::PowerLost && Rig.Base->IsPowerLost());
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseGate, "Ramms.Stop.Base.GateRefusesEveryWriter", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseGate::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	for (const bool bPowerLoss : { false, true })
	{
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		UObject* const Layer = Rig.Actor;
		Rig.Base->SetMotorCommand(Lift, 0.2f);
		TestTrue(TEXT("before the stop the layer can be claimed"), Rig.Base->ClaimCommandOffsetLayer(Layer, { Lift }));
		Rig.Base->SetMotorVelocityCommand(WheelL, 3.0f);
		Rig.Run(0.5);
		if (bPowerLoss)
		{
			Rig.Base->SimulatePowerLoss();
		}
		else
		{
			Rig.Base->TriggerEmergencyStop();
		}
		const int32				 Writes = Rig.R->Writes;
		const TMap<FName, float> Commands = Rig.R->Command;
		float					 Before = 0.0f;
		const bool				 bHadCommand = Rig.Base->GetMotorCommand(Lift, Before);
		// Every mutator, then ten ticks: nothing reaches the backend but the stop itself, sent again.
		Rig.Base->SetMotorCommand(WheelL, 20.0f);
		Rig.Base->SetMotorCommand(Lift, 1.5f);
		Rig.Base->SetMotorVelocityCommand(WheelR, 4.0f);
		Rig.Base->SetMotorVelocityFeedForward(WheelR, 5.0f);
		Rig.Base->SetMotorVelocityLegFollow(WheelR, 12.0f);
		FRammsVelocityGains Gains;
		Gains.Kp = 2.0f;
		TestFalse(TEXT("a caller's speed loop is refused"), Rig.Base->SetMotorVelocityServo(WheelL, 2.0f, Gains, -10.0f, 10.0f, FRammsVelocityServoExtras()));
		TestFalse(TEXT("letting a motor go is refused"), Rig.Base->ReleaseMotor(Hinge));
		TestFalse(TEXT("an offset is refused"), Rig.Base->SetMotorCommandOffset(Lift, 0.3f, Layer));
		TestFalse(TEXT("a rebase is refused"), Rig.Base->RebaseMotorCommand(Lift, 0.1f, Layer));
		TestFalse(TEXT("a claim is refused"), Rig.Base->ClaimCommandOffsetLayer(Rig.Base, { Hinge }));
		TestFalse(TEXT("a torque limit is refused"), Rig.Base->SetMotorTorqueLimit(WheelL, -5.0f, 5.0f));
		Rig.Run(1.0);
		TestEqual(*FString::Printf(TEXT("%s: no motor write reached the backend"), bPowerLoss ? TEXT("power loss") : TEXT("e-stop")), Rig.R->Writes, Writes);
		TestTrue(TEXT("...and no command it holds changed"), Rig.R->Command.OrderIndependentCompareEqual(Commands));
		float After = 0.0f;
		TestTrue(TEXT("the books did not take the refused command either"), Rig.Base->GetMotorCommand(Lift, After) == (bHadCommand && !bPowerLoss) && (bPowerLoss || After == Before));
		float Rate = 0.0f;
		TestFalse(TEXT("no speed command stands"), Rig.Base->GetMotorVelocityCommand(WheelR, Rate));
		// A controller's own brake request passes (its books stay true) and opens nothing of the stop's.
		TestTrue(TEXT("a controller may still set and clear its own brake request"), Rig.Base->SetMotorBrake(WheelL, true) && Rig.Base->SetMotorBrake(WheelL, false));
		TestTrue(TEXT("the stop's request is still what the backend has"), Rig.R->Find(WheelL) && Rig.R->Find(WheelL)->bBrake && Rig.R->Find(WheelL)->Stop == ERammsMotorStop::Off);
		// Giving up the layer while stopped tells no motor anything.
		Rig.Base->ReleaseCommandOffsetLayer(Layer);
		TestEqual(TEXT("the layer given up while stopped: still no write"), Rig.R->Writes, Writes);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseFrozenProfile, "Ramms.Stop.Base.FrozenProfileStopsWhereItIs", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseFrozenProfile::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	{
		// A profile this component eases: asked to 1.0 at 0.5 /s, stopped a second in: held at 0.5, not at the
		// target, not where the (lagging) joint reads; the next command goes on from 0.5.
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.Base->SetMotorCommand(Lift, 1.0f);
		Rig.Run(1.0);
		Rig.R->Value.Add(Lift, 0.42f); // the joint lags its setpoint
		const float Told = Rig.R->Command.FindRef(Lift);
		TestTrue(*FString::Printf(TEXT("a second in the setpoint is at %.3f"), Told), FMath::IsNearlyEqual(Told, 0.5f, 1e-3f));
		Rig.Base->TriggerEmergencyStop();
		const FRammsMotorStop* E = Rig.R->Find(Lift);
		TestTrue(*FString::Printf(TEXT("held where its setpoint was (%.3f)"), E ? E->Command : -1.0f), E && E->Stop == ERammsMotorStop::Hold && FMath::IsNearlyEqual(E->Command, 0.5f, 1e-3f));
		float Command = 0.0f;
		TestTrue(TEXT("its command reads as where it is held"), Rig.Base->GetMotorCommand(Lift, Command) && FMath::IsNearlyEqual(Command, 0.5f, 1e-3f));
		Rig.Run(1.0);
		TestTrue(TEXT("nothing is eased on while stopped"), FMath::IsNearlyEqual(Rig.R->Command.FindRef(Lift), Told, 1e-6f));
		TestTrue(TEXT("the reset is taken once at rest"), Rig.Reset());
		Rig.Run(0.3);
		TestTrue(*FString::Printf(TEXT("after the reset nothing moves by itself (told %.3f)"), Rig.R->Command.FindRef(Lift)), FMath::IsNearlyEqual(Rig.R->Command.FindRef(Lift), 0.5f, 1e-3f));
		Rig.Base->SetMotorCommand(Lift, 1.0f);
		Rig.Run(0.2);
		TestTrue(*FString::Printf(TEXT("the next command goes on from where it was held (%.3f after 0.2 s)"), Rig.R->Command.FindRef(Lift)),
			FMath::IsNearlyEqual(Rig.R->Command.FindRef(Lift), 0.6f, 2e-2f));
	}
	{
		// A profile the backend eases: the backend says where it froze it, and the books take that.
		FStopRig Rig(false, true, /*bRunsProfiles=*/true);
		Rig.Base->SetMotorCommand(Lift, 1.0f);
		Rig.Run(0.5);
		Rig.R->HeldAt.Add(Lift, 0.25f);
		Rig.Base->TriggerEmergencyStop();
		const FRammsMotorStop* E = Rig.R->Find(Lift);
		TestTrue(TEXT("no place is given for a profile the backend eases: it freezes its own"), E && E->Stop == ERammsMotorStop::Hold && !FMath::IsFinite(E->Command));
		float Command = 0.0f;
		TestTrue(*FString::Printf(TEXT("the books take where the backend froze it (%.3f)"), Command), Rig.Base->GetMotorCommand(Lift, Command) && FMath::IsNearlyEqual(Command, 0.25f, 1e-6f));
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseNoRatchet, "Ramms.Stop.Base.RepeatedStopsDoNotRatchet", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseNoRatchet::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	// A loaded joint reads short of its command. Ten stops and resets: its command stays where it was, to the
	// bit; held at the reading instead, each cycle would let it sag by the difference once more.
	FStopRig Rig;
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	Rig.Base->SetMotorCommand(Hinge, 0.8f);
	Rig.Base->SetMotorCommand(Lift, 0.3f);
	Rig.Run(2.0);
	Rig.R->Value.Add(Hinge, 0.76f);
	Rig.R->Value.Add(Lift, 0.27f);
	for (int32 Cycle = 0; Cycle < 10; ++Cycle)
	{
		Rig.Base->TriggerEmergencyStop();
		Rig.Run(0.7);
		if (!Rig.Reset())
		{
			AddError(FString::Printf(TEXT("cycle %d: the reset was refused"), Cycle));
			return false;
		}
		Rig.Run(0.2);
	}
	float A = 0.0f, B = 0.0f;
	TestTrue(*FString::Printf(TEXT("the hinge's command after ten cycles: %.6f"), A), Rig.Base->GetMotorCommand(Hinge, A) && A == 0.8f);
	TestTrue(*FString::Printf(TEXT("the lift's command after ten cycles: %.6f"), B), Rig.Base->GetMotorCommand(Lift, B) && FMath::IsNearlyEqual(B, 0.3f, 1e-6f));
	TestTrue(TEXT("and what the backend was last told"), Rig.R->Command.FindRef(Hinge) == 0.8f && FMath::IsNearlyEqual(Rig.R->Command.FindRef(Lift), 0.3f, 1e-6f));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseOffsetLayer, "Ramms.Stop.Base.OffsetLayerSurvivesEStop", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseOffsetLayer::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig;
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	UObject* const Layer = Rig.Actor;
	Rig.Base->SetMotorCommand(Hinge, 0.3f);
	TestTrue(TEXT("claimed"), Rig.Base->ClaimCommandOffsetLayer(Layer, { Hinge }));
	TestTrue(TEXT("offset set"), Rig.Base->SetMotorCommandOffset(Hinge, 0.1f, Layer));
	Rig.Run(0.2);
	TestTrue(TEXT("the motor is told the sum"), FMath::IsNearlyEqual(Rig.R->Command.FindRef(Hinge), 0.4f, 1e-6f));
	const int32 Writes = Rig.R->Writes;
	Rig.Base->TriggerEmergencyStop();
	float Effective = 0.0f;
	TestTrue(TEXT("what it is told has not changed"), Rig.Base->GetMotorEffectiveCommand(Hinge, Effective) && FMath::IsNearlyEqual(Effective, 0.4f, 1e-6f));
	TestTrue(TEXT("the layer's offset is kept: frozen, not dropped"), FMath::IsNearlyEqual(Rig.Base->GetMotorCommandOffset(Hinge), 0.1f, 1e-6f));
	Rig.Run(0.7);
	TestTrue(TEXT("held at the sum it was told"), Rig.R->Find(Hinge) && FMath::IsNearlyEqual(Rig.R->Find(Hinge)->Command, 0.4f, 1e-6f));
	TestTrue(TEXT("reset"), Rig.Reset());
	Rig.Run(0.3);
	TestEqual(TEXT("nothing is told at the stop, while it lasts, or at the reset"), Rig.R->Writes, Writes);
	TestTrue(TEXT("the layer still holds its motor: an offset goes on from there"), Rig.Base->SetMotorCommandOffset(Hinge, 0.15f, Layer));
	Rig.Run(0.2);
	TestTrue(*FString::Printf(TEXT("and the motor is told the new sum (%.3f)"), Rig.R->Command.FindRef(Hinge)), FMath::IsNearlyEqual(Rig.R->Command.FindRef(Hinge), 0.45f, 1e-6f));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBasePowerLossForgets, "Ramms.Stop.Base.PowerLossForgetsWithoutTelling", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBasePowerLossForgets::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig;
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	UObject* const Layer = Rig.Actor;
	Rig.Base->SetMotorCommand(Hinge, 0.3f);
	Rig.Base->SetMotorCommand(Lift, 0.6f);
	Rig.Base->ClaimCommandOffsetLayer(Layer, { Hinge });
	Rig.Base->SetMotorCommandOffset(Hinge, 0.1f, Layer);
	Rig.Base->SetMotorBrake(WheelL, true);
	Rig.Run(0.5);
	const int32 Writes = Rig.R->Writes;
	Rig.Base->SimulatePowerLoss();
	float Unused = 0.0f;
	TestFalse(TEXT("no command is remembered"), Rig.Base->GetMotorCommand(Hinge, Unused) || Rig.Base->GetMotorCommand(Lift, Unused));
	TestEqual(TEXT("no offset is remembered"), Rig.Base->GetMotorCommandOffset(Hinge), 0.0f);
	TestEqual(TEXT("and no motor was told anything for it"), Rig.R->Writes, Writes);
	TestTrue(TEXT("a controller's brake request went with its memory (the stop's holds the wheel)"), Rig.R->Brake.Contains(WheelL) && !Rig.R->Brake[WheelL] && Rig.R->Find(WheelL)->bBrake);
	// Power back: the layer is free for whoever claims it next.
	FString Note;
	Rig.Base->RestorePower(Note);
	Rig.Run(1.0);
	TestTrue(TEXT("power is back"), Rig.Base->GetStopState() == ERammsStopState::Running);
	TestTrue(TEXT("the layer is free again"), Rig.Base->ClaimCommandOffsetLayer(Rig.Base, { Hinge }));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseRestoreSeeds, "Ramms.Stop.Base.RestoreSeedsProfileAtResume", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseRestoreSeeds::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	// Its brake carried the lift's load, the joint a little below where its servo held it. Power back: the lift
	// is commanded where its servo carries that load again (the backend's resume command), its profile starting
	// THERE -- not at the joint's reading, from which the servo would let it drop once.
	FStopRig Rig(false, true, /*bRunsProfiles=*/true);
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	Rig.Base->SetMotorCommand(Lift, 0.6f);
	Rig.Base->SetMotorCommand(Hinge, -0.4f);
	Rig.Run(2.0);
	Rig.R->Value.Add(Lift, 0.55f);
	Rig.R->Value.Add(Hinge, -0.43f);
	Rig.R->Resume.Add(Lift, 0.61f);
	Rig.R->Resume.Add(Hinge, -0.395f);
	Rig.Base->SimulatePowerLoss();
	Rig.R->ProfileTarget.Reset();
	Rig.R->ProfileStart.Reset();
	FString Note;
	TestTrue(TEXT("a restore is always accepted"), Rig.Base->RestorePower(Note));
	TestTrue(TEXT("...and pending until the robot has been at rest"), Rig.Base->IsPowerRestorePending() && Rig.Base->IsPowerLost());
	Rig.Run(1.0);
	TestTrue(TEXT("power is back by itself"), Rig.Base->GetStopState() == ERammsStopState::Running && !Rig.Base->IsPowerRestorePending());
	float Command = 0.0f;
	TestTrue(*FString::Printf(TEXT("the lift is commanded its resume command (%.3f)"), Command), Rig.Base->GetMotorCommand(Lift, Command) && FMath::IsNearlyEqual(Command, 0.61f, 1e-6f));
	TestTrue(TEXT("the hinge too"), Rig.Base->GetMotorCommand(Hinge, Command) && FMath::IsNearlyEqual(Command, -0.395f, 1e-6f));
	TestTrue(*FString::Printf(TEXT("the backend's profile starts at the resume command (target %.3f, from %.3f)"), Rig.R->ProfileTarget.FindRef(Lift), Rig.R->ProfileStart.FindRef(Lift)),
		FMath::IsNearlyEqual(Rig.R->ProfileTarget.FindRef(Lift), 0.61f, 1e-6f) && FMath::IsNearlyEqual(Rig.R->ProfileStart.FindRef(Lift), 0.61f, 1e-6f));
	const FRammsMotorStop* E = Rig.R->Find(Hinge);
	TestTrue(TEXT("the backend is given each actuator's command to begin with as the stop lifts"), E && E->Stop == ERammsMotorStop::None && FMath::IsNearlyEqual(E->Command, -0.395f, 1e-6f));
	TestTrue(TEXT("the wheels' brakes stay closed"), Rig.R->Find(WheelL) && Rig.R->Find(WheelL)->Stop == ERammsMotorStop::None && Rig.R->Find(WheelL)->bBrake && Rig.Base->AreStopBrakesClosed());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseLinger, "Ramms.Stop.Base.StopBrakesLingerUntilDriven", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseLinger::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	for (const bool bKeepsStops : { true, false })
	{
		FStopRig Rig(false, bKeepsStops);
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		const TCHAR* Kind = bKeepsStops ? TEXT("a backend that keeps stops") : TEXT("a backend that cannot");
		const auto	 Closed = [&](FName Wheel) {
			  return bKeepsStops ? (Rig.R->Find(Wheel) != nullptr && Rig.R->Find(Wheel)->bBrake) : Rig.R->Brake.FindRef(Wheel);
		};
		Rig.Base->SetMotorVelocityCommand(WheelL, 3.0f);
		Rig.Run(0.3);
		Rig.Base->TriggerEmergencyStop();
		TestTrue(*FString::Printf(TEXT("%s: stopped, both wheels braked"), Kind), Closed(WheelL) && Closed(WheelR));
		if (!bKeepsStops)
		{
			TestTrue(TEXT("...the wheels' motors at nothing"), Rig.R->Command.FindRef(WheelL) == 0.0f && Rig.R->Command.FindRef(WheelR) == 0.0f);
		}
		Rig.Run(0.7);
		TestTrue(*FString::Printf(TEXT("%s: reset"), Kind), Rig.Reset());
		TestTrue(*FString::Printf(TEXT("%s: after the reset the stop brakes are still closed"), Kind),
			Closed(WheelL) && Closed(WheelR) && Rig.Base->AreStopBrakesClosed() && !Rig.Base->IsStopActive());
		// Zero commands, a brake closed and opened by a controller: still closed.
		Rig.Base->SetMotorCommand(WheelL, 0.0f);
		Rig.Base->SetMotorVelocityCommand(WheelR, 0.0f);
		Rig.Base->SetMotorBrake(WheelL, true);
		Rig.Base->SetMotorBrake(WheelL, false);
		Rig.Base->SetMotorCommand(Hinge, 0.2f); // a position actuator moving is not the robot being driven
		Rig.Run(0.5);
		TestTrue(*FString::Printf(TEXT("%s: nothing but a wheel driven opens them (a controller's release does not)"), Kind), Closed(WheelL) && Closed(WheelR) && Rig.Base->AreStopBrakesClosed());
		// A controller that holds a wheel on its own brake keeps it when the stop's are lifted.
		Rig.Base->SetMotorBrake(WheelR, true);
		Rig.Base->SetMotorCommand(WheelL, 5.0f);
		TestTrue(*FString::Printf(TEXT("%s: a wheel given torque lifts the stop brakes, all together"), Kind), !Rig.Base->AreStopBrakesClosed());
		if (bKeepsStops)
		{
			TestTrue(TEXT("...the backend's stop is empty"), Rig.R->LastStop.IsEmpty());
		}
		else
		{
			TestTrue(TEXT("...the driven wheel's brake is open, the one a controller still holds is not"), !Rig.R->Brake.FindRef(WheelL) && Rig.R->Brake.FindRef(WheelR));
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseResetWaits, "Ramms.Stop.Base.ResetWaitsForRest", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseResetWaits::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig;
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	Rig.Base->TriggerEmergencyStop();
	FString Why;
	TestFalse(TEXT("a reset at once is refused: the robot has not been seen at rest"), Rig.Reset(&Why));
	TestTrue(*FString::Printf(TEXT("...and says so (%s)"), *Why), Why.Contains(TEXT("Not reset")) && Why.Contains(TEXT("moving")));
	// Still rolling on locked wheels: refused, with the speed.
	for (int32 k = 0; k < 10; ++k)
	{
		Rig.R->WheelPlace.X += 2.0; // 20 cm/s at 0.1 s a tick
		Rig.Run(0.1);
	}
	TestFalse(TEXT("sliding at 20 cm/s: refused"), Rig.Reset(&Why));
	TestTrue(*FString::Printf(TEXT("...with how fast (%s)"), *Why), Why.Contains(TEXT("20 cm/s")));
	TestTrue(TEXT("a refusal changes nothing"), Rig.Base->GetStopState() == ERammsStopState::EmergencyStop && Rig.R->Find(WheelL)->Stop == ERammsMotorStop::Off);
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	TestTrue(TEXT("the status carries the refusal"), Rig.Base->GetStopStatus(Severity).Contains(TEXT("Not reset")) && Severity == ERammsControlTextSeverity::Fault);
	Rig.Run(0.3);
	TestFalse(TEXT("0.3 s at rest is not yet half a second"), Rig.Reset());
	Rig.Run(0.4);
	TestTrue(TEXT("half a second at rest: reset"), Rig.Reset(&Why) && Why.IsEmpty() && Rig.Base->GetStopState() == ERammsStopState::Running);
	// A joint still moving holds the reset back too.
	Rig.Base->TriggerEmergencyStop();
	for (int32 k = 0; k < 10; ++k)
	{
		Rig.R->Value.Add(Hinge, Rig.R->Value.FindRef(Hinge) + 0.03f); // 0.3 rad/s at 0.1 s a tick
		Rig.Run(0.1);
	}
	TestFalse(TEXT("an actuator still moving: refused"), Rig.Reset(&Why));
	TestTrue(*FString::Printf(TEXT("...and says so (%s)"), *Why), Why.Contains(TEXT("actuator")));
	// Where it comes to rest it trembles (a held joint under a load that rocks: a few thousandths of a radian,
	// fast at any instant): that is at rest.
	for (int32 k = 0; k < 12; ++k)
	{
		Rig.R->Value.Add(Hinge, Rig.R->Value.FindRef(Hinge) + ((k & 1) ? 0.003f : -0.003f));
		Rig.R->Rate.Add(Hinge, (k & 1) ? 0.25f : -0.25f);
		Rig.Run(0.1);
	}
	TestTrue(*FString::Printf(TEXT("...and taken once it rests, though it trembles where it stands (%s)"), *Why), Rig.Reset(&Why));
	Rig.R->Rate.Add(Hinge, 0.0f);
	// Brakes that do not hold: after five seconds of creeping the reset is allowed, so that the drive can hold it.
	Rig.Base->TriggerEmergencyStop();
	bool bEarly = false;
	for (int32 k = 0; k < 60; ++k)
	{
		Rig.R->WheelPlace.X += 0.6; // 6 cm/s
		Rig.Run(0.1);
		if (k == 30)
		{
			bEarly = Rig.Base->WhyStopCannotBeLeft(true).IsEmpty();
		}
	}
	TestFalse(TEXT("creeping for three seconds: still refused"), bEarly);
	TestTrue(TEXT("creeping for six: the reset is allowed"), Rig.Reset());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseReasserts, "Ramms.Stop.Base.ReassertsUntilAccepted", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseReasserts::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	{
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.Base->TriggerEmergencyStop();
		const int32 Calls = Rig.R->StopCalls;
		Rig.Run(1.0);
		TestEqual(TEXT("the stop is sent again every tick while latched"), Rig.R->StopCalls, Calls + 10);
		TestTrue(TEXT("...the same stop"), Rig.R->LastStop.Motors.Num() == 5 && Rig.R->Find(WheelL)->Stop == ERammsMotorStop::Off);
		// Fired twice: once.
		const int32 Before = Rig.R->StopCalls;
		Rig.Base->TriggerEmergencyStop();
		Rig.Base->TriggerEmergencyStop();
		TestEqual(TEXT("fired again it does nothing"), Rig.R->StopCalls, Before);
		Rig.Reset();
		const int32 After = Rig.R->StopCalls;
		Rig.Run(1.0);
		TestEqual(TEXT("after the reset nothing more is sent"), Rig.R->StopCalls, After);
	}
	{
		// EndPlay while stopped: the stop is lifted in the backend first.
		FStopRig Rig;
		Rig.Base->TriggerEmergencyStop();
		Rig.Base->EndPlay(EEndPlayReason::Destroyed);
		TestTrue(TEXT("EndPlay while stopped lifts the stop in the backend"), Rig.R->LastStop.IsEmpty());
	}
	{
		// The physics clock running backwards (a simulation reset): both latches cleared, the stop lifted.
		FStopRig Rig;
		Rig.Base->TriggerEmergencyStop();
		Rig.Base->SimulatePowerLoss();
		Rig.Run(0.5);
		Rig.R->Time = 0.0;
		Rig.Base->TickComponent(0.1f, LEVELTICK_All, nullptr);
		TestTrue(TEXT("a simulation reset clears both latches and lifts the stop"), Rig.Base->GetStopState() == ERammsStopState::Running && Rig.R->LastStop.IsEmpty() && !Rig.Base->AreStopBrakesClosed());
		FStopRig Kept;
		Kept.Base->StopSettings.bClearOnSimulationReset = false;
		Kept.Base->TriggerEmergencyStop();
		Kept.Run(0.5);
		Kept.R->Time = 0.0;
		Kept.Base->TickComponent(0.1f, LEVELTICK_All, nullptr);
		TestTrue(TEXT("...unless the robot is authored to keep them"), Kept.Base->GetStopState() == ERammsStopState::EmergencyStop);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseBothOrders, "Ramms.Stop.Base.OneDuringTheOther", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseBothOrders::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	for (const bool bEStopFirst : { true, false })
	{
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.Base->SetMotorCommand(Hinge, 0.5f);
		Rig.Run(0.3);
		if (bEStopFirst)
		{
			Rig.Base->TriggerEmergencyStop();
			Rig.Base->SimulatePowerLoss();
		}
		else
		{
			Rig.Base->SimulatePowerLoss();
			Rig.Base->TriggerEmergencyStop();
		}
		TestTrue(TEXT("both latched: the motors in the power-loss condition"), Rig.Base->GetStopState() == ERammsStopState::PowerLostEmergencyStop && Rig.R->Find(Hinge)->Stop == ERammsMotorStop::Off);
		FString Why;
		TestFalse(TEXT("no reset without power"), Rig.Reset(&Why));
		TestTrue(*FString::Printf(TEXT("...saying so (%s)"), *Why), Why.Contains(TEXT("no power")));
		Rig.R->Resume.Add(Hinge, 0.51f);
		FString Note;
		Rig.Base->RestorePower(Note);
		Rig.Run(1.0);
		TestTrue(TEXT("power back: the emergency stop still set"), Rig.Base->GetStopState() == ERammsStopState::EmergencyStop);
		const FRammsMotorStop* E = Rig.R->Find(Hinge);
		TestTrue(TEXT("...the actuators from switched off to held, at their resume commands"), E && E->Stop == ERammsMotorStop::Hold && FMath::IsNearlyEqual(E->Command, 0.51f, 1e-6f));
		TestTrue(TEXT("...the wheels still off and braked"), Rig.R->Find(WheelL)->Stop == ERammsMotorStop::Off && Rig.R->Find(WheelL)->bBrake);
		const int32 Writes = Rig.R->Writes;
		Rig.Base->SetMotorCommand(Hinge, 1.0f);
		TestEqual(TEXT("...and still nothing may be commanded"), Rig.R->Writes, Writes);
		TestTrue(TEXT("the reset then leaves it"), Rig.Reset() && Rig.Base->GetStopState() == ERammsStopState::Running);
		float Command = 0.0f;
		TestTrue(TEXT("the hinge's command is where it resumed"), Rig.Base->GetMotorCommand(Hinge, Command) && FMath::IsNearlyEqual(Command, 0.51f, 1e-6f));
	}
	return true;
}

// --- the control surface's Safety group ------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopSurface, "Ramms.Stop.Surface.SafetyControls", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopSurface::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig(/*bWithSurface=*/true);
	if (!Rig.IsReady() || !Rig.Surface)
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	URammsRobotControlSurfaceComponent& S = *Rig.Surface;
	const FRammsControlSurface			Described = S.DescribeControlSurface();
	for (const TCHAR* Id : { TEXT("safety.estop"), TEXT("safety.reset"), TEXT("safety.power_loss"), TEXT("safety.power_restore"), TEXT("safety.state"), TEXT("safety.status") })
	{
		TestTrue(*FString::Printf(TEXT("a robot with a base carries %s"), Id), Described.Find(FName(Id)) != nullptr);
	}
	const FName WheelAxis(*FString::Printf(TEXT("motor.%s"), *WheelL.ToString()));
	const FName HingeAxis(*FString::Printf(TEXT("motor.%s"), *Hinge.ToString()));
	TestTrue(TEXT("the raw motors are still there"), Described.Find(WheelAxis) != nullptr && Described.Find(HingeAxis) != nullptr);
	TestTrue(TEXT("the Safety group comes after them (no existing control moved)"),
		Described.Axes.IndexOfByPredicate([](const FRammsControlAxis& A) { return A.Id == FName("safety.estop"); })
			> Described.Axes.IndexOfByPredicate([&](const FRammsControlAxis& A) { return A.Id == WheelAxis; }));
	TestEqual(TEXT("running: safety.state 0"), S.GetControlValue(FName("safety.state")), 0.0f);
	TestTrue(TEXT("running: Ready"), S.GetControlText(FName("safety.status")) == TEXT("Ready"));

	// A higher-priority source holds a wheel: the e-stop from a lower one goes through all the same.
	TestTrue(TEXT("autonomy drives a wheel"), S.SetControl(WheelAxis, 10.0f, ERammsControlSource::Autonomy));
	TestTrue(TEXT("the e-stop is never refused"), S.TriggerActionAtControls(FName("safety.estop"), ERammsControlSource::Keyboard));
	TestTrue(TEXT("the robot is stopped"), Rig.Base->GetStopState() == ERammsStopState::EmergencyStop && S.GetControlValue(FName("safety.state")) == 1.0f);
	TestTrue(TEXT("the status says so, as a fault"), S.GetControlText(FName("safety.status")).Contains(TEXT("EMERGENCY STOP")) && S.GetControlValue(FName("safety.status")) == static_cast<float>(ERammsControlTextSeverity::Fault));

	// The gate: nothing is commanded; an off-centre motion command is noted, and the reset waits for it to stop.
	Rig.Run(1.0);
	const int32 Writes = Rig.R->Writes;
	TestFalse(TEXT("a motion command is refused"), S.SetControl(WheelAxis, 10.0f, ERammsControlSource::Gamepad));
	TestFalse(TEXT("a position command is refused"), S.SetControl(HingeAxis, 0.5f, ERammsControlSource::Script));
	TestFalse(TEXT("a release is refused"), S.ReleaseControl(WheelAxis, ERammsControlSource::Gamepad));
	TestEqual(TEXT("...and nothing reached the backend"), Rig.R->Writes, Writes);
	FString Which;
	TestFalse(TEXT("the stick was just held off centre"), S.AreMotionInputsQuiet(0.3, &Which));
	TestTrue(*FString::Printf(TEXT("...and which is known (%s)"), *Which), Which.Contains(WheelAxis.ToString()) && Which.Contains(TEXT("Gamepad")));
	TestFalse(TEXT("the reset is refused while it is"), S.TriggerActionAtControls(FName("safety.reset"), ERammsControlSource::Touch));
	TestTrue(TEXT("...the state unchanged, the status naming the control"), Rig.Base->GetStopState() == ERammsStopState::EmergencyStop && S.GetControlText(FName("safety.status")).Contains(WheelAxis.ToString()));
	// The stick held on: every tick it asks again, and the reset goes on waiting.
	for (int32 k = 0; k < 5; ++k)
	{
		Rig.Run(0.1);
		S.SetControl(WheelAxis, 10.0f, ERammsControlSource::Gamepad);
	}
	TestFalse(TEXT("held for half a second more: still refused"), S.TriggerActionAtControls(FName("safety.reset"), ERammsControlSource::Touch));
	// A command AT centre is not the stick held.
	Rig.Run(0.2);
	S.SetControl(WheelAxis, 0.0f, ERammsControlSource::Gamepad);
	TestFalse(TEXT("0.2 s after letting go: not yet quiet"), S.AreMotionInputsQuiet(0.3));
	Rig.Run(0.2);
	TestTrue(TEXT("0.4 s after letting go: quiet (a command at centre does not count)"), S.AreMotionInputsQuiet(0.3));
	// Set by a person (the keyboard, at the robot's own controls): a script, a remote tool or autonomy does not undo it, whatever its priority.
	for (const ERammsControlSource Source : { ERammsControlSource::Script, ERammsControlSource::Remote, ERammsControlSource::Autonomy })
	{
		TestFalse(TEXT("a person's emergency stop is not reset by anything but a person"), S.TriggerControl(FName("safety.reset"), Source));
	}
	TestTrue(TEXT("...the state unchanged, the status saying where to reset it"), Rig.Base->GetStopState() == ERammsStopState::EmergencyStop && S.GetControlText(FName("safety.status")).Contains(TEXT("robot's own controls")));
	TestTrue(TEXT("the reset is taken from a person"), S.TriggerActionAtControls(FName("safety.reset"), ERammsControlSource::Touch) && Rig.Base->GetStopState() == ERammsStopState::Running);
	TestTrue(TEXT("the status notes it"), S.GetControlText(FName("safety.status")).Contains(TEXT("reset")));
	TestTrue(TEXT("a binding still held waits for its centre"), S.GetCentreRequests(WheelAxis) >= 1);
	TestTrue(TEXT("commands pass again"), S.SetControl(HingeAxis, 0.5f, ERammsControlSource::Script) && Rig.R->Command.FindRef(Hinge) == 0.5f);

	// The power loss and its restore, through the surface.
	TestTrue(TEXT("power loss"), S.TriggerControl(FName("safety.power_loss"), ERammsControlSource::Remote) && S.GetControlValue(FName("safety.state")) == 2.0f);
	TestTrue(TEXT("the status says so"), S.GetControlText(FName("safety.status")).Contains(TEXT("POWER LOST")));
	TestTrue(TEXT("the e-stop during it"), S.TriggerControl(FName("safety.estop"), ERammsControlSource::Remote) && S.GetControlValue(FName("safety.state")) == 3.0f);
	S.SetControl(WheelAxis, 10.0f, ERammsControlSource::Gamepad);
	TestTrue(TEXT("a restore is accepted with the stick held"), S.TriggerControl(FName("safety.power_restore"), ERammsControlSource::Remote));
	Rig.Run(0.2);
	TestTrue(TEXT("...and waits for it"), Rig.Base->IsPowerLost() && S.GetControlText(FName("safety.status")).Contains(TEXT("waiting")));
	Rig.Run(1.0);
	TestTrue(TEXT("...and completes once it has been at centre: the emergency stop still set"), S.GetControlValue(FName("safety.state")) == 1.0f);
	TestTrue(TEXT("then the reset"), S.TriggerControl(FName("safety.reset"), ERammsControlSource::Remote) && S.GetControlValue(FName("safety.state")) == 0.0f);
	return true;
}

// Catches: a stop fired after the physics clock has run back while no stop was being watched (a simulation reset
// between two stops) being taken for a reset DURING the stop and cleared a tick later, with no reset asked.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseAfterSimReset, "Ramms.Stop.Base.AStopAfterASimulationResetStays", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseAfterSimReset::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	for (const bool bPowerLoss : { false, true })
	{
		for (const bool bSameFrame : { false, true })
		{
			const FString What = FString::Printf(TEXT("%s%s"), bPowerLoss ? TEXT("power loss") : TEXT("e-stop"), bSameFrame ? TEXT(", the clock back in the frame the brakes lift") : TEXT(""));
			FStopRig Rig;
			if (!Rig.IsReady())
			{
				AddError(TEXT("the rig did not come up"));
				return false;
			}
			// A first stop late on the clock, reset, and driven off: nothing of a stop is stepped any more.
			Rig.R->Time = 50.0;
			Rig.Run(0.5);
			Rig.Base->TriggerEmergencyStop();
			Rig.Run(1.0);
			if (!TestTrue(*FString::Printf(TEXT("%s: the first stop is reset"), *What), Rig.Reset()))
			{
				return false;
			}
			Rig.Base->SetMotorVelocityCommand(WheelL, 2.0f);
			TestFalse(*FString::Printf(TEXT("%s: driven, the stop brakes are lifted"), *What), Rig.Base->AreStopBrakesClosed());
			if (!bSameFrame)
			{
				Rig.Run(0.5);
			}
			// The simulation is reset: its clock back to nothing. Unseen, as no stop is stepped.
			Rig.R->Time = 0.0;
			if (!bSameFrame)
			{
				Rig.Run(0.5);
			}
			// A second stop, early on the new clock.
			if (bPowerLoss)
			{
				Rig.Base->SimulatePowerLoss();
			}
			else
			{
				Rig.Base->TriggerEmergencyStop();
			}
			Rig.Run(1.0);
			TestTrue(*FString::Printf(TEXT("%s: the second stop stands a second on (state %d)"), *What, static_cast<int32>(Rig.Base->GetStopState())),
				Rig.Base->IsStopActive() && Rig.Base->GetStopState() == (bPowerLoss ? ERammsStopState::PowerLost : ERammsStopState::EmergencyStop));
			TestTrue(*FString::Printf(TEXT("%s: ...and the backend still has it"), *What), Rig.R->Find(WheelL) && Rig.R->Find(WheelL)->Stop == ERammsMotorStop::Off && Rig.R->Find(WheelL)->bBrake);
			// A reset of the simulation DURING a stop still clears it (the robot is back at its start).
			Rig.R->Time = 0.0;
			Rig.Run(0.2);
			TestFalse(*FString::Printf(TEXT("%s: the clock run back while it is latched does clear it"), *What), Rig.Base->IsStopActive());
			// ...and a stop cleared that way leaves no clock behind it either: late on the clock again, a stop, the
			// simulation reset during it (cleared), run on, reset once more unseen: the stop after that stays.
			Rig.R->Time = 80.0;
			Rig.Run(0.5);
			Rig.Base->TriggerEmergencyStop();
			Rig.Run(0.5);
			Rig.R->Time = 40.0;
			Rig.Run(0.2);
			TestFalse(*FString::Printf(TEXT("%s: (cleared by the reset during it)"), *What), Rig.Base->IsStopActive());
			Rig.Run(0.5);
			Rig.R->Time = 0.0;
			Rig.Base->TriggerEmergencyStop();
			Rig.Run(1.0);
			TestTrue(*FString::Printf(TEXT("%s: a stop after a reset that cleared one, and another reset unseen, stands"), *What), Rig.Base->IsStopActive());
		}
	}
	return true;
}

// Catches: an emergency stop pinning a motor that was let go (parked where it stood) back at the command it had
// before -- driven there with all it has, unprofiled, in the step the stop latches.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseReleased, "Ramms.Stop.Base.AMotorLetGoIsHeldWhereItWasParked", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseReleased::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig;
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	Rig.Base->SetMotorCommand(Hinge, 0.7f);
	Rig.Run(0.2);
	Rig.R->Value.Add(Hinge, 0.31f); // it has moved since, under its load
	TestTrue(TEXT("let go"), Rig.Base->ReleaseMotor(Hinge));
	Rig.Run(0.2);
	Rig.Base->TriggerEmergencyStop();
	TestTrue(TEXT("no place is given for it: the backend holds it where it is commanded now"), Rig.R->Find(Hinge) && Rig.R->Find(Hinge)->Stop == ERammsMotorStop::Hold && !FMath::IsFinite(Rig.R->Find(Hinge)->Command));
	Rig.Run(0.2);
	const FRammsMotorStop* E = Rig.R->Find(Hinge);
	TestTrue(*FString::Printf(TEXT("held where it was parked, not where it was last commanded (%.3f; parked 0.31, commanded 0.70)"), E ? E->Command : -1.0f), E && FMath::IsNearlyEqual(E->Command, 0.31f, 1e-6f));
	float Command = 0.0f;
	TestFalse(TEXT("it is still not commanded by anyone"), Rig.Base->GetMotorCommand(Hinge, Command));
	TestEqual(TEXT("the backend was told no new command for it"), Rig.R->Command.FindRef(Hinge), 0.7f);
	// One commanded again after being let go is held at that command.
	Rig.Run(0.7);
	TestTrue(TEXT("reset"), Rig.Reset());
	Rig.Base->SetMotorCommand(Hinge, 0.2f);
	Rig.Run(0.2);
	Rig.Base->TriggerEmergencyStop();
	Rig.Run(0.2);
	E = Rig.R->Find(Hinge);
	TestTrue(*FString::Printf(TEXT("commanded again, it is held at that command (%.3f)"), E ? E->Command : -1.0f), E && FMath::IsNearlyEqual(E->Command, 0.2f, 1e-6f));
	return true;
}

// Catches: an emergency stop that lifts a motor's torque limit and holds the motor at its setpoint (a crossing's
// landing leg, held short of its setpoint by its load cap, then presses for it with all it has in the step the stop
// latches); the place such a motor is held at never reaching the books (its next command would step); and a motor
// held short of its pin at its own rating un-pinned on that pin.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseTorqueLimits, "Ramms.Stop.Base.ATorqueLimitedMotorIsHeldWithinItsLimit", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseTorqueLimits::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	const float Unbounded = TNumericLimits<float>::Max();
	{
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		// The lift on its way to 1.0 under a limit that keeps it short of its setpoint; the hinge with no limit.
		Rig.Base->SetMotorCommand(Lift, 1.0f);
		Rig.Base->SetMotorCommand(Hinge, 0.8f);
		Rig.Run(1.0);
		Rig.R->Value.Add(Lift, 0.30f);
		TestTrue(TEXT("limited"), Rig.Base->SetMotorTorqueLimit(Lift, -Unbounded, 40.0f) && Rig.R->Limit.Contains(Lift));
		Rig.Base->TriggerEmergencyStop();
		TestTrue(TEXT("the emergency stop lifts the limit"), !Rig.R->Limit.Contains(Lift) && Rig.R->LimitClears == 1);
		const FRammsMotorStop* E = Rig.R->Find(Lift);
		TestTrue(*FString::Printf(TEXT("...and holds the limited motor within it: at its setpoint (%.3f) only as far as the limit lets it press, and said so"), E ? E->Command : -1.0f),
			E && E->Stop == ERammsMotorStop::Hold && E->bWithinTorqueLimit && FMath::IsNearlyEqual(E->Command, 0.5f, 1e-3f));
		TestTrue(TEXT("...the limit still in force as the backend was told (it takes the limit with the hold)"), Rig.R->LimitedAtStop.Contains(Lift));
		TestTrue(TEXT("a motor with no limit is held as ever"), Rig.R->Find(Hinge) && !Rig.R->Find(Hinge)->bWithinTorqueLimit);
		float Command = 0.0f;
		TestTrue(*FString::Printf(TEXT("until the backend says where it is pinned, its command is the setpoint it was held at (%.3f)"), Command),
			Rig.Base->GetMotorCommand(Lift, Command) && FMath::IsNearlyEqual(Command, 0.5f, 1e-3f));
		// A physics step on: the limit bound, and the backend has it pinned at 0.32, where it carries its load.
		Rig.R->Resume.Add(Lift, 0.32f);
		Rig.Run(0.2);
		TestTrue(*FString::Printf(TEXT("the backend having said, its command is where it is pinned (%.3f), not the setpoint it was short of"), Command),
			Rig.Base->GetMotorCommand(Lift, Command) && FMath::IsNearlyEqual(Command, 0.32f, 1e-6f));
		E = Rig.R->Find(Lift);
		TestTrue(*FString::Printf(TEXT("...and the stop, sent again, names that place (%.3f) and no limit"), E ? E->Command : -1.0f), E && E->Stop == ERammsMotorStop::Hold && !E->bWithinTorqueLimit && FMath::IsNearlyEqual(E->Command, 0.32f, 1e-6f));
		Rig.Run(0.7);
		const float Told = Rig.R->Command.FindRef(Lift);
		if (!TestTrue(TEXT("reset"), Rig.Reset()))
		{
			return false;
		}
		E = Rig.R->Find(Lift);
		TestTrue(*FString::Printf(TEXT("left: the request that lets it go names the place it begins at (%.3f): its profile starts there"), E ? E->Command : -1.0f),
			E && E->Stop == ERammsMotorStop::None && FMath::IsNearlyEqual(E->Command, 0.32f, 1e-6f));
		Rig.Run(0.3);
		TestTrue(*FString::Printf(TEXT("left: it is told where it was held, nothing eased on to the old setpoint (%.3f; %.3f before the stop)"), Rig.R->Command.FindRef(Lift), Told),
			FMath::IsNearlyEqual(Rig.R->Command.FindRef(Lift), 0.32f, 1e-6f));
		Rig.Base->SetMotorCommand(Lift, 1.0f);
		Rig.Run(0.2);
		TestTrue(*FString::Printf(TEXT("the next command goes on from there (%.3f after 0.2 s at 0.5 a second)"), Rig.R->Command.FindRef(Lift)), FMath::IsNearlyEqual(Rig.R->Command.FindRef(Lift), 0.42f, 2e-2f));
		TestTrue(TEXT("...and a limit may be set again"), Rig.Base->SetMotorTorqueLimit(Lift, -Unbounded, 40.0f) && Rig.R->Limit.Contains(Lift));
	}
	{
		// The same on a backend that eases the motor's profile itself: left, the profile is started over where the
		// motor was held (the one the stop froze stands at the old setpoint, and would be eased back to).
		FStopRig Rig(false, true, /*bRunsProfiles=*/true);
		Rig.Base->SetMotorCommand(Lift, 1.0f);
		Rig.Run(0.5);
		Rig.R->Value.Add(Lift, 0.30f);
		Rig.Base->SetMotorTorqueLimit(Lift, -Unbounded, 40.0f);
		Rig.Base->TriggerEmergencyStop();
		Rig.R->Resume.Add(Lift, 0.32f);
		Rig.Run(0.9);
		Rig.R->ProfileStart.Reset();
		Rig.R->ProfileTarget.Reset();
		if (!TestTrue(TEXT("reset (a backend that eases profiles)"), Rig.Reset()))
		{
			return false;
		}
		TestTrue(*FString::Printf(TEXT("left: its profile is started over where it was held (from %.3f to %.3f)"), Rig.R->ProfileStart.FindRef(Lift), Rig.R->ProfileTarget.FindRef(Lift)),
			Rig.R->ProfileStart.Contains(Lift) && FMath::IsNearlyEqual(Rig.R->ProfileStart.FindRef(Lift), 0.32f, 1e-6f) && FMath::IsNearlyEqual(Rig.R->ProfileTarget.FindRef(Lift), 0.32f, 1e-6f));
	}
	{
		// No limit, but held short of its pin with its force cut at its own rating (blocked): as the stop is left
		// it begins from the command under which it gives that same force where it stands.
		FStopRig Rig;
		Rig.Base->SetMotorCommand(Hinge, 0.8f);
		Rig.Run(0.2);
		Rig.R->Value.Add(Hinge, 0.55f);
		Rig.Base->TriggerEmergencyStop();
		Rig.Run(0.7);
		Rig.R->Resume.Add(Hinge, 0.57f);
		if (!TestTrue(TEXT("reset"), Rig.Reset()))
		{
			return false;
		}
		const FRammsMotorStop* E = Rig.R->Find(Hinge);
		TestTrue(*FString::Printf(TEXT("blocked short of its pin: let go on the command it carries its load at (%.3f)"), E ? E->Command : -1.0f), E && E->Stop == ERammsMotorStop::None && FMath::IsNearlyEqual(E->Command, 0.57f, 1e-6f));
		float Command = 0.0f;
		TestTrue(TEXT("...which is its command from there"), Rig.Base->GetMotorCommand(Hinge, Command) && FMath::IsNearlyEqual(Command, 0.57f, 1e-6f));
	}
	{
		// Held at its pin with nothing cut (the backend's resume is the pin): nothing changes at the reset.
		FStopRig Rig;
		Rig.Base->SetMotorCommand(Hinge, 0.8f);
		Rig.Run(0.2);
		Rig.Base->TriggerEmergencyStop();
		Rig.Run(0.7);
		Rig.R->Resume.Add(Hinge, 0.8f);
		const int32 Writes = Rig.R->Writes;
		TestTrue(TEXT("reset"), Rig.Reset());
		Rig.Run(0.3);
		float Command = 0.0f;
		TestTrue(TEXT("held at its pin: its command as it was"), Rig.Base->GetMotorCommand(Hinge, Command) && Command == 0.8f);
		TestEqual(TEXT("...and nothing is told"), Rig.R->Writes, Writes);
		TestTrue(TEXT("...the request gives it no place to begin"), Rig.R->Find(Hinge) == nullptr);
	}
	{
		// The backend cannot say what it carries (no step run since the stop): the command it was held at stands.
		FStopRig Rig;
		Rig.Base->SetMotorCommand(Hinge, 0.8f);
		Rig.Run(0.2);
		Rig.R->Value.Add(Hinge, 0.6f);
		Rig.Base->TriggerEmergencyStop();
		Rig.Run(0.7);
		Rig.R->bResumeKnown = false;
		Rig.R->Resume.Add(Hinge, 0.6f);
		TestTrue(TEXT("reset"), Rig.Reset());
		float Command = 0.0f;
		TestTrue(TEXT("what it carries not known: its command as it was held"), Rig.Base->GetMotorCommand(Hinge, Command) && Command == 0.8f);
	}
	{
		// A power loss: no motor has power to limit. Lifted at once, and nothing is held "where it stands" by the
		// base's asking: every braked actuator is, by its brake.
		FStopRig Rig;
		Rig.Base->SetMotorCommand(Lift, 1.0f);
		Rig.Run(0.5);
		TestTrue(TEXT("limited"), Rig.Base->SetMotorTorqueLimit(Lift, -Unbounded, 40.0f));
		Rig.Base->SimulatePowerLoss();
		TestTrue(TEXT("a power loss lifts the limit at once"), !Rig.R->Limit.Contains(Lift) && Rig.R->LimitClears == 1);
		TestTrue(TEXT("...the motor off behind its brake"), Rig.R->Find(Lift) && Rig.R->Find(Lift)->Stop == ERammsMotorStop::Off && Rig.R->Find(Lift)->bBrake && !Rig.R->Find(Lift)->bWithinTorqueLimit);
	}
	return true;
}

// Catches, on a backend that keeps no stop itself (the Chaos kind): a power loss commanding a loaded drive where it
// reads (it gives up what it stood short of its command by at every power cycle) and a second reading at the restore
// that the drive is not told; a drive let go for want of a brake left let go when power comes back under an emergency
// stop; a drive nothing commanded taken up by the stop; a wheel the backend cannot brake passed over without a word.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseFallbackServos, "Ramms.Stop.Base.ABackendWithoutStopsKeepsItsDrivesWhereTheyStand", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseFallbackServos::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	const auto Restore = [](FStopRig& Rig) {
		FString Note;
		Rig.Base->RestorePower(Note);
		for (int32 k = 0; k < 40 && Rig.Base->IsPowerLost(); ++k)
		{
			Rig.Run(0.1);
		}
		return !Rig.Base->IsPowerLost();
	};
	for (const bool bEStopToo : { false, true })
	{
		const TCHAR* What = bEStopToo ? TEXT("power loss under an emergency stop") : TEXT("power loss");
		FStopRig	 Rig(false, /*bKeepsStops=*/false);
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		// The lift eased half way to its target; the loose joint commanded; the hinge never commanded at all.
		Rig.Base->SetMotorCommand(Lift, 1.0f);
		Rig.Base->SetMotorCommand(Loose, 0.4f);
		Rig.Run(1.0);
		const float LiftTold = Rig.R->Command.FindRef(Lift);
		Rig.R->Value.Add(Lift, 0.42f); // each reads short of what it is told, under its load
		Rig.R->Value.Add(Loose, 0.37f);
		Rig.R->Value.Add(Hinge, 0.11f);
		if (bEStopToo)
		{
			Rig.Base->TriggerEmergencyStop();
			TestTrue(*FString::Printf(TEXT("%s: the emergency stop tells the eased lift its setpoint once more (%.3f)"), What, Rig.R->Command.FindRef(Lift)), Rig.R->Command.FindRef(Lift) == LiftTold);
			Rig.Run(0.5);
			TestTrue(*FString::Printf(TEXT("%s: ...and no more of its ramp"), What), Rig.R->Command.FindRef(Lift) == LiftTold);
		}
		Rig.Base->SimulatePowerLoss();
		Rig.Run(0.5);
		TestTrue(*FString::Printf(TEXT("%s: a braked drive stands at the command it had (%.3f), not where it reads (0.42)"), What, Rig.R->Command.FindRef(Lift)), Rig.R->Command.FindRef(Lift) == LiftTold);
		TestTrue(*FString::Printf(TEXT("%s: a drive with no brake is let go"), What), Rig.R->Released.Contains(Loose));
		TestFalse(*FString::Printf(TEXT("%s: one nothing commanded is not taken up"), What), Rig.R->Command.Contains(Hinge) || Rig.R->Released.Contains(Hinge));
		float Command = 0.0f;
		TestFalse(*FString::Printf(TEXT("%s: no command stands in the books"), What), Rig.Base->GetMotorCommand(Lift, Command));
		Rig.R->Command.Remove(Loose);
		if (!TestTrue(*FString::Printf(TEXT("%s: power comes back"), What), Restore(Rig)))
		{
			return false;
		}
		TestTrue(*FString::Printf(TEXT("%s: back, the braked drive's command is the one it stood at all along (%.3f), and it is told nothing new"), What, Command),
			Rig.Base->GetMotorCommand(Lift, Command) && Command == LiftTold && Rig.R->Command.FindRef(Lift) == LiftTold);
		TestTrue(*FString::Printf(TEXT("%s: the drive let go is commanded again where it reads (%.3f)"), What, Rig.R->Command.FindRef(Loose)),
			Rig.R->Command.Contains(Loose) && FMath::IsNearlyEqual(Rig.R->Command.FindRef(Loose), 0.37f, 1e-6f) && Rig.Base->GetMotorCommand(Loose, Command) && FMath::IsNearlyEqual(Command, 0.37f, 1e-6f));
		TestFalse(*FString::Printf(TEXT("%s: the one nothing commanded still is not"), What), Rig.R->Command.Contains(Hinge) || Rig.Base->GetMotorCommand(Hinge, Command));
		TestEqual(*FString::Printf(TEXT("%s: the emergency stop %s"), What, bEStopToo ? TEXT("still stands") : TEXT("was never set")), Rig.Base->IsEmergencyStopped(), bEStopToo);
		if (bEStopToo)
		{
			Rig.Run(0.7);
			TestTrue(*FString::Printf(TEXT("%s: then the reset"), What), Rig.Reset());
		}
		// The next command goes on from where the drive stood.
		Rig.Base->SetMotorCommand(Lift, 1.0f);
		Rig.Run(0.2);
		TestTrue(*FString::Printf(TEXT("%s: the lift's next move goes on from there (%.3f after 0.2 s)"), What, Rig.R->Command.FindRef(Lift)), FMath::IsNearlyEqual(Rig.R->Command.FindRef(Lift), LiftTold + 0.1f, 2e-2f));
	}
	AddExpectedError(TEXT("cannot brake wheel motor"), EAutomationExpectedErrorFlags::Contains, 0);
	for (const bool bPowerLoss : { false, true })
	{
		// A wheel whose row says it has a brake and the backend has none for it.
		FStopRig Rig(false, /*bKeepsStops=*/false);
		Rig.R->bNoBrakeOnRight = true;
		if (bPowerLoss)
		{
			Rig.Base->SimulatePowerLoss();
		}
		else
		{
			Rig.Base->TriggerEmergencyStop();
		}
		Rig.Run(0.7);
		ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
		const FString			  Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("a wheel that cannot be braked: the status names it (%s)"), *Status), Status.Contains(TEXT("NO BRAKE")) && Status.Contains(WheelR.ToString()));
		TestFalse(TEXT("...and the stop brakes do not read as closed"), Rig.Base->AreStopBrakesClosed());
		TestTrue(TEXT("...the other wheel is braked"), Rig.R->Brake.FindRef(WheelL));
	}
	return true;
}

// Catches: the Safety group published where a robot is authored without it; the simulated power loss published
// where it is left out; an action of it left reading back; a stop on the carrier not closing a carried actor's own
// surface; the controls a stop leaves usable (a contributor's AllowsControlWhileStopped) refused, or the others let
// through.
// Catches: a value that is no number taken as full travel (clamped to a range, it comes out at the range's end): a wheel
// or a stick told it ran away.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopSurfaceNoNumber, "Ramms.Stop.Surface.NoNumberIsNoPush", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopSurfaceNoNumber::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig(/*bWithSurface=*/true);
	if (!Rig.IsReady() || !Rig.Surface)
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	URammsRobotControlSurfaceComponent& S = *Rig.Surface;
	const FName							WheelAxis(*FString::Printf(TEXT("motor.%s"), *WheelL.ToString()));
	const FName							HingeAxis(*FString::Printf(TEXT("motor.%s"), *Hinge.ToString()));
	for (const float None : { std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity() })
	{
		float Target = -1.0f;
		TestTrue(TEXT("a wheel driven"), S.SetControl(WheelAxis, 10.0f, ERammsControlSource::Script));
		TestTrue(TEXT("...is at that"), S.GetControlTarget(WheelAxis, Target) && Target == 10.0f);
		S.SetControl(WheelAxis, None, ERammsControlSource::Script);
		TestTrue(TEXT("told no number: let go"), S.GetControlTarget(WheelAxis, Target) && Target == 0.0f);
		TestTrue(TEXT("a joint sent somewhere"), S.SetControl(HingeAxis, 0.5f, ERammsControlSource::Script));
		TestFalse(TEXT("told no number: refused"), S.SetControl(HingeAxis, None, ERammsControlSource::Script));
		TestTrue(TEXT("...and where it was sent"), S.GetControlTarget(HingeAxis, Target) && Target == 0.5f);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopSurfaceSwitches, "Ramms.Stop.Surface.WhatIsPublishedAndWhatAStopLeavesUsable", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopSurfaceSwitches::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	const TCHAR* const SafetyIds[6] = { TEXT("safety.estop"), TEXT("safety.reset"), TEXT("safety.power_loss"), TEXT("safety.power_restore"), TEXT("safety.state"), TEXT("safety.status") };
	{
		FStopRig Rig(/*bWithSurface=*/true);
		if (!Rig.IsReady() || !Rig.Surface)
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		URammsRobotControlSurfaceComponent& S = *Rig.Surface;
		for (const TCHAR* Id : SafetyIds)
		{
			const FRammsControlAxis* Axis = S.DescribeControlSurface().Find(FName(Id));
			TestTrue(*FString::Printf(TEXT("%s: published, an action with nothing to read back, the rest to read only"), Id),
				Axis != nullptr && (Axis->IsAction() ? !Axis->bReadback : Axis->bReadOnly));
		}
		// Without the simulated power loss.
		S.bExposeSimulatedPowerLoss = false;
		S.RebuildControlSurface();
		TestTrue(TEXT("the power loss left out: the emergency stop and its reset stay"), S.DescribeControlSurface().Find(FName("safety.estop")) && S.DescribeControlSurface().Find(FName("safety.reset")) && S.DescribeControlSurface().Find(FName("safety.state")) && S.DescribeControlSurface().Find(FName("safety.status")));
		TestTrue(TEXT("...and the two power controls are gone"), !S.DescribeControlSurface().Find(FName("safety.power_loss")) && !S.DescribeControlSurface().Find(FName("safety.power_restore")));
		TestFalse(TEXT("...and cannot be fired"), S.TriggerControl(FName("safety.power_loss"), ERammsControlSource::Remote) || Rig.Base->IsPowerLost());
		// Without the Safety group at all.
		S.bExposeSafetyControls = false;
		S.RebuildControlSurface();
		for (const TCHAR* Id : SafetyIds)
		{
			TestTrue(*FString::Printf(TEXT("the Safety group left out: no %s"), Id), S.DescribeControlSurface().Find(FName(Id)) == nullptr);
		}
		TestFalse(TEXT("...the emergency stop cannot be fired through the surface"), S.TriggerControl(FName("safety.estop"), ERammsControlSource::Keyboard) || Rig.Base->IsStopActive());
		// ...but a stop set in code still closes it.
		const FName HingeAxis(*FString::Printf(TEXT("motor.%s"), *Hinge.ToString()));
		TestTrue(TEXT("(before the stop a command passes)"), S.SetControl(HingeAxis, 0.3f, ERammsControlSource::Script));
		Rig.Base->TriggerEmergencyStop();
		TestFalse(TEXT("a stop set in code closes a surface that publishes no stop control"), S.SetControl(HingeAxis, 0.5f, ERammsControlSource::Script));
	}
	{
		// What a stop leaves usable: a camera's controls (a contributor that allows them); a motor's are refused.
		FStopRig					Rig(/*bWithSurface=*/true);
		URammsRobotCameraComponent* Camera = NewObject<URammsRobotCameraComponent>(Rig.Actor, TEXT("Camera"));
		Camera->RegisterComponent();
		URammsRobotControlSurfaceComponent& S = *Rig.Surface;
		S.RebuildControlSurface();
		const FName Zoom(TEXT("camera.zoom"));
		const FName HingeAxis(*FString::Printf(TEXT("motor.%s"), *Hinge.ToString()));
		if (!TestTrue(TEXT("the camera's zoom is on the surface"), S.DescribeControlSurface().Find(Zoom) != nullptr))
		{
			return false;
		}
		TestTrue(TEXT("(before the stop both pass)"), S.SetControl(Zoom, 0.5f, ERammsControlSource::Gamepad) && S.SetControl(HingeAxis, 0.3f, ERammsControlSource::Script));
		S.SetControl(Zoom, 0.0f, ERammsControlSource::Gamepad);
		Rig.Base->TriggerEmergencyStop();
		TestTrue(TEXT("stopped: the camera's zoom still passes"), S.SetControl(Zoom, 0.5f, ERammsControlSource::Gamepad));
		TestTrue(TEXT("...and can be let go"), S.ReleaseControl(Zoom, ERammsControlSource::Gamepad) || S.SetControl(Zoom, 0.0f, ERammsControlSource::Gamepad));
		TestFalse(TEXT("stopped: a motor's does not"), S.SetControl(HingeAxis, 0.5f, ERammsControlSource::Script));
		// (A camera control held off centre is no motion input the reset waits for.)
		S.SetControl(Zoom, 0.7f, ERammsControlSource::Gamepad);
		TestTrue(TEXT("a camera control held does not keep the reset waiting"), S.AreMotionInputsQuiet(0.3));
	}
	{
		// A surface on an actor the robot carries, with no robot base of its own: the carrier's stop closes it.
		FStopRig		 Rig(/*bWithSurface=*/false);
		USceneComponent* CarrierRoot = NewObject<USceneComponent>(Rig.Actor, TEXT("Root"));
		Rig.Actor->SetRootComponent(CarrierRoot);
		CarrierRoot->RegisterComponent();
		UChildActorComponent* Holder = NewObject<UChildActorComponent>(Rig.Actor, TEXT("Holder"));
		Holder->SetupAttachment(CarrierRoot);
		Holder->SetChildActorClass(ATargetPoint::StaticClass()); // (any actor class but the carrier's own)
		Holder->RegisterComponent();
		AActor* Child = Holder->GetChildActor();
		if (!TestNotNull(TEXT("a carried actor"), Child))
		{
			return false;
		}
		URammsRobotCameraComponent* Camera = NewObject<URammsRobotCameraComponent>(Child, TEXT("Camera"));
		Camera->RegisterComponent();
		URammsDifferentialDriveController* Drive = NewObject<URammsDifferentialDriveController>(Child, TEXT("Differential"));
		Drive->RegisterComponent();
		URammsRobotControlSurfaceComponent* Own = NewObject<URammsRobotControlSurfaceComponent>(Child, TEXT("Surface"));
		Own->RegisterComponent();
		static_cast<UActorComponent*>(Own)->BeginPlay();
		Own->RebuildControlSurface();
		const FName Forward(TEXT("drive.forward"));
		if (!TestTrue(TEXT("the carried actor's own surface has a drive and no Safety group"), Own->DescribeControlSurface().Find(Forward) != nullptr && Own->DescribeControlSurface().Find(FName("safety.estop")) == nullptr))
		{
			return false;
		}
		const bool bBefore = Own->SetControl(Forward, 0.5f, ERammsControlSource::Script);
		Own->SetControl(Forward, 0.0f, ERammsControlSource::Script);
		Rig.Base->TriggerEmergencyStop();
		TestTrue(TEXT("(before the carrier's stop its drive control passed)"), bBefore);
		TestFalse(TEXT("the carrier stopped: the carried surface's drive control is refused"), Own->SetControl(Forward, 0.5f, ERammsControlSource::Script));
		TestTrue(TEXT("...its camera's still passes"), Own->SetControl(FName("camera.zoom"), 0.5f, ERammsControlSource::Script));
	}
	{
		// The two curb controllers leave their debug view usable, and nothing else.
		const IRammsControlContributor* Gen2 = NewObject<URammsCurbNegotiationController>(GetTransientPackage());
		const IRammsControlContributor* Gen1 = NewObject<URammsRammpGen1CurbController>(GetTransientPackage());
		for (const IRammsControlContributor* Curb : { Gen2, Gen1 })
		{
			TestTrue(TEXT("a curb controller's view controls are usable while stopped"), Curb->AllowsControlWhileStopped(FName("curb.view.next")));
			TestFalse(TEXT("...its crossing is not"), Curb->AllowsControlWhileStopped(FName("curb.start")) || Curb->AllowsControlWhileStopped(FName("curb.assist")) || Curb->AllowsControlWhileStopped(FName("curb.viewer")));
		}
		const IRammsControlContributor* Drive = NewObject<URammsDifferentialDriveController>(GetTransientPackage());
		TestFalse(TEXT("a drive mode leaves nothing usable"), Drive->AllowsControlWhileStopped(FName("drive.forward")));
	}
	return true;
}

// Catches: the Chaos gripper moved while the robot is stopped (Open / Close are Blueprint-callable, and the arm's
// teleop keys call them straight), or a move the stop cut short taken up again when it is left; the lifts driven
// directly (not through the robot base) ramping on through a stop.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopDirectDrives, "Ramms.Stop.Base.WhatIsDrivenPastTheBaseStopsToo", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopDirectDrives::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig;
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	UGripperControllerComponent* Gripper = NewObject<UGripperControllerComponent>(Rig.Actor, TEXT("Gripper"));
	Gripper->RegisterComponent();
	TestTrue(TEXT("(the gripper begins open)"), Gripper->GetGripperState() == EGripperState::Open);
	Rig.Base->TriggerEmergencyStop();
	Gripper->Close();
	TestTrue(TEXT("stopped: Close does nothing"), Gripper->GetGripperState() == EGripperState::Open);
	Gripper->SetGripperState(EGripperState::Closed);
	Gripper->Toggle();
	TestTrue(TEXT("...nor SetGripperState, nor Toggle"), Gripper->GetGripperState() == EGripperState::Open);
	Rig.Run(0.7);
	TestTrue(TEXT("reset"), Rig.Reset());
	Gripper->Close();
	TestTrue(TEXT("left: Close closes"), Gripper->GetGripperState() == EGripperState::Closing);

	// The lifts driven directly: one angular motor on a constraint, not routed through the base.
	URammpGen1ControllerComponent* Lifts = NewObject<URammpGen1ControllerComponent>(Rig.Actor, TEXT("Lifts"));
	Lifts->bUseRobotBase = false;
	UClass*				  Class = URammpGen1ControllerComponent::StaticClass();
	const FArrayProperty* Angular = FindFProperty<FArrayProperty>(Class, TEXT("AngularMotors"));
	const FBoolProperty*  FindConstraints = FindFProperty<FBoolProperty>(Class, TEXT("bAutoFindConstraints"));
	const FBoolProperty*  FindMesh = FindFProperty<FBoolProperty>(Class, TEXT("bAutoFindSkeletalMesh"));
	if (!TestTrue(TEXT("the lift controller's motors can be set up"), Angular != nullptr && FindConstraints != nullptr && FindMesh != nullptr))
	{
		return false;
	}
	FindConstraints->SetPropertyValue_InContainer(Lifts, false);
	FindMesh->SetPropertyValue_InContainer(Lifts, false);
	TArray<FAngularMotorConfig>& Motors = *Angular->ContainerPtrToValuePtr<TArray<FAngularMotorConfig>>(Lifts);
	Motors.Reset();
	FAngularMotorConfig& Motor = Motors.AddDefaulted_GetRef();
	Motor.ConstraintName = FName("c_lift");
	Motor.bEnabled = true;
	Motor.MaxSpeed = 10.0f;
	Lifts->RegisterComponent();
	const FName Constraint(TEXT("c_lift"));
	Lifts->SetAngularMotorTarget(Constraint, 12.0f);
	TestEqual(TEXT("(running: a target is taken)"), Lifts->GetAngularMotors()[0].TargetAngle, 12.0f);
	Rig.Base->SimulatePowerLoss();
	const float Where = Lifts->GetAngularMotors()[0].CurrentAngle;
	TestEqual(TEXT("stopped: its ramp ends where it is"), Lifts->GetAngularMotors()[0].TargetAngle, Where);
	Lifts->SetAngularMotorTarget(Constraint, 20.0f);
	TestEqual(TEXT("stopped: a target is not taken"), Lifts->GetAngularMotors()[0].TargetAngle, Where);
	Lifts->TickComponent(0.5f, LEVELTICK_All, nullptr);
	TestEqual(TEXT("stopped: its tick ramps nothing"), Lifts->GetAngularMotors()[0].CurrentAngle, Where);
	return true;
}

// --- who may undo a stop; the quiet time on every input path; a status that says what does not hold --------------

// Catches: a reset asked by a Blueprint or a script (ResetEmergencyStop) undoing an emergency stop a person set at the
// robot's own controls, a restore likewise, the person's mark lost when the stop is fired again by anything else, and
// the console's reset not being the developer's override it says it is.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBasePersonsStop, "Ramms.Stop.Base.APersonsStopIsUndoneOnlyByAPerson", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBasePersonsStop::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig;
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	URammsRobotBaseComponent& B = *Rig.Base;
	FString					  Why;
	B.TriggerEmergencyStopBy(ERammsControlSource::Gamepad);
	Rig.Run(1.0);
	TestTrue(TEXT("set at the robot's own controls: so marked"), B.IsEmergencyStopSetByPerson());
	TestFalse(TEXT("the Blueprint reset (asked as a script) does not undo it"), B.ResetEmergencyStop(Why));
	TestTrue(*FString::Printf(TEXT("...and says where to reset it (%s)"), *Why), Why.Contains(TEXT("robot's own controls")) && B.IsEmergencyStopped());
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	TestTrue(TEXT("...on the status line too"), B.GetStopStatus(Severity).Contains(TEXT("robot's own controls")));
	for (const ERammsControlSource Source : { ERammsControlSource::Script, ERammsControlSource::Remote, ERammsControlSource::Autonomy })
	{
		TestFalse(TEXT("nor any source but a person"), B.ResetEmergencyStopBy(Source, Why));
	}
	TestTrue(TEXT("a person resets it"), B.ResetEmergencyStopBy(ERammsControlSource::Touch, Why) && !B.IsStopActive());
	// Set by a person, fired again by a script: still the person's.
	B.TriggerEmergencyStopBy(ERammsControlSource::Keyboard);
	B.TriggerEmergencyStop();
	Rig.Run(1.0);
	TestFalse(TEXT("fired again by a script, still a person's to undo"), B.ResetEmergencyStop(Why));
	// The console: a developer's override, whoever set it.
	IConsoleManager::Get().ProcessUserConsoleInput(TEXT("Ramms.Stop.Reset"), *GLog, Rig.World);
	TestFalse(TEXT("the console's Ramms.Stop.Reset resets it"), B.IsStopActive());
	// A script's own stop: a script may undo it.
	B.TriggerEmergencyStop();
	Rig.Run(1.0);
	TestTrue(TEXT("a stop a script set, a script resets"), B.ResetEmergencyStop(Why) && !B.IsStopActive());
	// A power loss cut by a person: restored only by a person, or by the console.
	B.SimulatePowerLossBy(ERammsControlSource::Touch);
	Rig.Run(1.0);
	FString Note;
	TestFalse(TEXT("the Blueprint restore does not bring back power a person cut"), B.RestorePower(Note));
	Rig.Run(1.0);
	TestTrue(*FString::Printf(TEXT("...power still off, and it says why (%s)"), *Note), B.IsPowerLost() && !B.IsPowerRestorePending() && Note.Contains(TEXT("robot's own controls")));
	TestTrue(TEXT("a person restores it"), B.RestorePowerBy(ERammsControlSource::Touch, Note));
	Rig.Run(1.0);
	TestFalse(TEXT("...and it comes back"), B.IsPowerLost());
	B.SimulatePowerLossBy(ERammsControlSource::Gamepad);
	Rig.Run(1.0);
	IConsoleManager::Get().ProcessUserConsoleInput(TEXT("Ramms.Stop.PowerRestore"), *GLog, Rig.World);
	Rig.Run(1.0);
	TestFalse(TEXT("the console's Ramms.Stop.PowerRestore brings it back"), B.IsPowerLost());
	return true;
}

// Catches: a stop set at one of the robot's own controls that another of them cannot undo -- the e-stop key's stop
// refused at the HUD's reset button (Touch), the HUD's at the reset key (Keyboard), the gamepad's at either -- or
// that a remote tool, a script or autonomy can. Through IRammsControlSink::TriggerAtControls, the entry the input
// component and the HUD's buttons take.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopSurfacePersonsEachOther, "Ramms.Stop.Surface.TheRobotsOwnControlsUndoEachOther", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopSurfacePersonsEachOther::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig(/*bWithSurface=*/true);
	if (!Rig.IsReady() || !Rig.Surface)
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	URammsRobotControlSurfaceComponent& S = *Rig.Surface;
	const FName							State(TEXT("safety.state"));
	const UEnum*						Sources = StaticEnum<ERammsControlSource>();
	const auto							Name = [Sources](ERammsControlSource Source) {
		 return Sources ? Sources->GetNameStringByValue(static_cast<int64>(Source)) : FString(TEXT("?"));
	};
	const ERammsControlSource People[] = { ERammsControlSource::Keyboard, ERammsControlSource::Gamepad, ERammsControlSource::Touch };
	const ERammsControlSource Others[] = { ERammsControlSource::Remote, ERammsControlSource::Script, ERammsControlSource::Autonomy };
	for (const bool bPower : { false, true })
	{
		const FName Set(bPower ? TEXT("safety.power_loss") : TEXT("safety.estop"));
		const FName Undo(bPower ? TEXT("safety.power_restore") : TEXT("safety.reset"));
		const float Stopped = bPower ? 2.0f : 1.0f;
		for (const ERammsControlSource By : People)
		{
			for (const ERammsControlSource Undoer : People)
			{
				const FString Case = FString::Printf(TEXT("%s by %s, %s by %s"), *Set.ToString(), *Name(By), *Undo.ToString(), *Name(Undoer));
				TestTrue(*FString::Printf(TEXT("%s: set"), *Case), IRammsControlSink::TriggerAtControls(&S, Set, By) && S.GetControlValue(State) == Stopped);
				Rig.Run(1.0);
				for (const ERammsControlSource Other : Others)
				{
					TestFalse(*FString::Printf(TEXT("%s: %s refused"), *Case, *Name(Other)), S.TriggerControl(Undo, Other));
					Rig.Run(bPower ? 1.0 : 0.0); // (a restore would complete in the tick)
					TestEqual(*FString::Printf(TEXT("%s: still stopped after %s's"), *Case, *Name(Other)), S.GetControlValue(State), Stopped);
				}
				TestTrue(*FString::Printf(TEXT("%s: taken"), *Case), IRammsControlSink::TriggerAtControls(&S, Undo, Undoer));
				Rig.Run(bPower ? 1.0 : 0.0);
				TestEqual(*FString::Printf(TEXT("%s: running again"), *Case), S.GetControlValue(State), 0.0f);
				Rig.Run(1.0);
			}
		}
	}
	return true;
}

// Catches: a person's stop undone by a call that names a person's source -- Remote Control's TriggerControl with
// Source=Gamepad, ramms-tools' --source Touch, a Blueprint's TriggerAction node -- when only the robot's own controls
// (IRammsControlSink::TriggerAtControls, C++ only) may; and a stop set by such a call taken for a person's.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopSurfaceNamedPerson, "Ramms.Stop.Surface.ACallNamingAPersonIsNotOne", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopSurfaceNamedPerson::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig(/*bWithSurface=*/true);
	if (!Rig.IsReady() || !Rig.Surface)
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	URammsRobotControlSurfaceComponent& S = *Rig.Surface;
	URammsRobotBaseComponent&			B = *Rig.Base;
	const FName							State(TEXT("safety.state"));
	const UEnum*						Sources = StaticEnum<ERammsControlSource>();
	const auto							Name = [Sources](ERammsControlSource Source) {
		 return Sources ? Sources->GetNameStringByValue(static_cast<int64>(Source)) : FString(TEXT("?"));
	};
	const ERammsControlSource People[] = { ERammsControlSource::Keyboard, ERammsControlSource::Gamepad, ERammsControlSource::Touch };
	for (const bool bPower : { false, true })
	{
		const FName Set(bPower ? TEXT("safety.power_loss") : TEXT("safety.estop"));
		const FName Undo(bPower ? TEXT("safety.power_restore") : TEXT("safety.reset"));
		const float Stopped = bPower ? 2.0f : 1.0f;
		// A person's stop, set at the robot's own controls.
		TestTrue(*FString::Printf(TEXT("%s at the gamepad"), *Set.ToString()), IRammsControlSink::TriggerAtControls(&S, Set, ERammsControlSource::Gamepad));
		Rig.Run(1.0);
		TestTrue(TEXT("...a person's"), bPower ? B.IsPowerLossSetByPerson() : B.IsEmergencyStopSetByPerson());
		for (const ERammsControlSource Named : People)
		{
			TestFalse(*FString::Printf(TEXT("%s by TriggerControl naming %s: refused"), *Undo.ToString(), *Name(Named)), S.TriggerControl(Undo, Named));
			TestFalse(*FString::Printf(TEXT("%s by the interface's TriggerAction naming %s: refused"), *Undo.ToString(), *Name(Named)),
				IRammsControlSink::Execute_TriggerAction(&S, Undo, Named));
			Rig.Run(bPower ? 1.0 : 0.0);
			TestEqual(*FString::Printf(TEXT("...still stopped (%s)"), *Name(Named)), S.GetControlValue(State), Stopped);
		}
		TestTrue(TEXT("...the status says where to undo it"), S.GetControlText(FName("safety.status")).Contains(TEXT("robot's own controls")));
		TestTrue(TEXT("undone at the robot's own controls"), IRammsControlSink::TriggerAtControls(&S, Undo, ERammsControlSource::Touch));
		Rig.Run(1.0);
		TestEqual(TEXT("...running"), S.GetControlValue(State), 0.0f);

		// A stop set by a call naming a person is not a person's: a script undoes it, as it would its own.
		TestTrue(*FString::Printf(TEXT("%s by TriggerControl naming the keyboard"), *Set.ToString()), S.TriggerControl(Set, ERammsControlSource::Keyboard) && S.GetControlValue(State) == Stopped);
		Rig.Run(1.0);
		TestFalse(TEXT("...not a person's"), bPower ? B.IsPowerLossSetByPerson() : B.IsEmergencyStopSetByPerson());
		TestTrue(TEXT("...a script undoes it"), S.TriggerControl(Undo, ERammsControlSource::Script));
		Rig.Run(1.0);
		TestEqual(TEXT("...running"), S.GetControlValue(State), 0.0f);
		Rig.Run(1.0);
	}
	return true;
}

// Catches: the quiet time a reset waits for after the stick is let go applying to the control surface's own inputs
// only -- the pawn's SetDriveInput, a script's SetExternalDriveInput or the holonomic mode's SetDriveCommand let go an
// instant before a reset let it through.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseQuietEveryPath, "Ramms.Stop.Base.TheQuietTimeCountsEveryInputPath", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseQuietEveryPath::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	// Paths 0-2 to the drive that has the robot; 3 and 4 to a drive that does not (another mode has it -- a crossing
	// stopped with the curb mode active): an input held there is someone driving all the same, and the robot would be
	// driven on it the moment that drive has the robot again.
	for (int32 Path = 0; Path < 5; ++Path)
	{
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		double Clock = 500.0;
		uint64 Frame = 1000;
		Rig.Base->SetStopClockForTesting([&Clock]() { return Clock; });
		Rig.Base->SetStopFrameForTesting([&Frame]() { return Frame; });
		URammsDifferentialDriveController* Diff = nullptr;
		URammsHolonomicDriveController*	   Holo = nullptr;
		const bool						   bInactive = Path >= 3;
		if (Path < 2 || Path == 3)
		{
			Diff = NewObject<URammsDifferentialDriveController>(Rig.Actor, TEXT("Diff"));
			Diff->LeftMotorId = WheelL;
			Diff->RightMotorId = WheelR;
			Diff->RegisterComponent();
			if (bInactive)
			{
				static_cast<IRammsDriveMode*>(Diff)->SetDriveModeActive(false);
			}
		}
		else
		{
			Holo = NewObject<URammsHolonomicDriveController>(Rig.Actor, TEXT("Holo"));
			Holo->RegisterComponent();
			if (bInactive)
			{
				static_cast<IRammsDriveMode*>(Holo)->SetDriveModeActive(false);
			}
		}
		const TCHAR* Name = Path == 0 ? TEXT("SetDriveInput")
			: Path == 1				  ? TEXT("SetExternalDriveInput")
			: Path == 2				  ? TEXT("SetDriveCommand")
			: Path == 3				  ? TEXT("SetDriveInput to a drive another mode has the robot from")
									  : TEXT("SetDriveCommand to a drive another mode has the robot from");
		const auto	 Push = [&](float Forward) {
			  if (Path == 0 || Path == 3)
			  {
				  Diff->SetDriveInput(FVector2D(0.0, Forward));
			  }
			  else if (Path == 1)
			  {
				  Diff->SetExternalDriveInput(FVector2D(0.0, Forward));
			  }
			  else
			  {
				  Holo->SetDriveCommand(FVector(Forward, 0.0, 0.0));
			  }
		};
		Push(0.8f);
		Rig.Base->TriggerEmergencyStop();
		Rig.Run(1.0);
		Clock += 1.0;
		Frame += 30;
		Push(0.8f); // held on through the stop
		FString Why;
		TestFalse(*FString::Printf(TEXT("%s held: the reset is refused"), Name), Rig.Reset(&Why));
		Push(0.0f);
		TestFalse(*FString::Printf(TEXT("%s let go this instant: refused (%s)"), Name, *Why), Rig.Reset(&Why));
		TestTrue(*FString::Printf(TEXT("...saying the input was just let go (%s)"), *Why), Why.Contains(TEXT("just let go")));
		Clock += 0.2;
		Frame += 6;
		TestFalse(*FString::Printf(TEXT("%s let go 0.2 s ago: still refused"), Name), Rig.Reset(&Why));
		// The quiet time gone by in time, but in one frame (a frame-locked frame slower than it, an unlocked stall):
		// not in the last three frames, as the control surface judges its own inputs.
		Push(0.8f);
		Push(0.0f);
		Clock += 0.35;
		Frame += 1;
		TestFalse(*FString::Printf(TEXT("%s let go 0.35 s ago, a frame ago: still refused (%s)"), Name, *Why), Rig.Reset(&Why));
		Frame += 1;
		TestFalse(*FString::Printf(TEXT("%s ...two frames ago: still refused"), Name), Rig.Reset(&Why));
		Frame += 1;
		TestTrue(*FString::Printf(TEXT("%s let go 0.35 s and three frames ago: reset (%s)"), Name, *Why), Rig.Reset(&Why));
	}
	return true;
}

// Catches: a simulation reset (asked by anyone: a script, a remote client, sim.reset) undoing a stop a person set at the
// robot's own controls; one that keeps it but leaves the actuators pinned where they were held before the reset (a run's
// worth of travel from the start, where they would be driven back to), or books their commands from there; a status
// that does not say the robot is back at its start, still stopped, and where to undo it.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseKeptThroughReset, "Ramms.Stop.Base.APersonsStopStaysThroughASimulationReset", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseKeptThroughReset::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	{
		// An emergency stop from the keyboard, the hinge held at 0.5; the simulation reset puts it back at 0.
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.Base->SetMotorCommand(Hinge, 0.5f);
		Rig.R->Value.Add(Hinge, 0.5f);
		URammsDifferentialDriveController* Diff = NewObject<URammsDifferentialDriveController>(Rig.Actor, TEXT("Diff"));
		Diff->LeftMotorId = WheelL;
		Diff->RightMotorId = WheelR;
		Diff->RegisterComponent();
		Rig.Run(0.3);
		Rig.Base->TriggerEmergencyStopBy(ERammsControlSource::Keyboard);
		Rig.Run(1.9);
		// The drive input off centre and let go just before the reset, at 2.2 s on the clock: the person's reset below
		// comes at 2.3 s on the clock the reset began again, a tenth of a second after that time, and the input is from
		// before the reset all the same.
		Diff->SetDriveInput(FVector2D(0.0, 0.8));
		Diff->SetDriveInput(FVector2D::ZeroVector);
		Rig.Run(0.1);
		const int32 Afresh = Rig.R->WhereTheyStandCalls;
		Rig.R->Time = 0.0;
		Rig.R->Value.Add(Hinge, 0.0f);
		Rig.R->Resume.Add(Hinge, 0.01f); // where the backend has pinned it at the start (its load over its stiffness)
		Rig.Base->TickComponent(0.1f, LEVELTICK_All, nullptr);
		TestTrue(TEXT("a person's emergency stop stays through a simulation reset"), Rig.Base->GetStopState() == ERammsStopState::EmergencyStop && Rig.Base->IsEmergencyStopSetByPerson());
		TestEqual(TEXT("...the stop asked once afresh, everything held where it stands now"), Rig.R->WhereTheyStandCalls, Afresh + 1);
		const FRammsMotorStop* Held = Rig.R->Find(Hinge);
		TestTrue(*FString::Printf(TEXT("...the hinge held where the backend pinned it at the start, not at 0.5 (%.3f)"), Held ? Held->Command : -1.0f),
			Held && Held->Stop == ERammsMotorStop::Hold && FMath::IsNearlyEqual(Held->Command, 0.01f, 1e-6f));
		float Command = 0.0f;
		TestTrue(*FString::Printf(TEXT("...and its command booked there (%.3f)"), Command), Rig.Base->GetMotorCommand(Hinge, Command) && FMath::IsNearlyEqual(Command, 0.01f, 1e-6f));
		FString Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("...the status: back at its start, still stopped, reset at the robot's own controls (%s)"), *Status),
			Status.Contains(TEXT("Back at its start")) && Status.Contains(TEXT("reset it there")));
		// Put down at its start, it drops onto its wheels (19 cm in a quarter-second) and comes to rest: not a slide,
		// and not "it went 19 cm since the stop".
		for (int32 k = 0; k < 3; ++k)
		{
			Rig.R->WheelPlace.Z -= 19.0 / 3.0;
			Rig.Run(0.1);
		}
		Rig.Run(1.0);
		Status = Rig.Base->GetStopStatus(Severity);
		TestFalse(*FString::Printf(TEXT("...its drop at the start is not said as travel since the stop (%s)"), *Status), Status.Contains(TEXT("It went")) || Status.Contains(TEXT("NOT HOLDING")));
		Rig.Run(1.0); // to 2.3 s on the clock begun again: a tenth of a second past the input's time before the reset
		TestTrue(TEXT("...(the clock a tenth past the input's)"), FMath::IsNearlyEqual(Rig.R->Time, 2.3, 1e-6));
		FString Why;
		TestFalse(*FString::Printf(TEXT("...a script's reset still refused (%s)"), *Why), Rig.Reset(&Why));
		const bool bTaken = Rig.Base->ResetEmergencyStopBy(ERammsControlSource::Keyboard, Why);
		TestTrue(*FString::Printf(TEXT("...a person's taken, the drive input let go before the reset not counted as just let go (%s)"), *Why),
			bTaken && Rig.Base->GetStopState() == ERammsStopState::Running);
		Status = Rig.Base->GetStopStatus(Severity);
		TestFalse(*FString::Printf(TEXT("...and the next status says nothing of the reset (%s)"), *Status), Status.Contains(TEXT("Back at its start")));
	}
	{
		// A power loss cut from the HUD stays; a script's emergency stop under it goes with the reset.
		FStopRig Rig;
		Rig.Base->SimulatePowerLossBy(ERammsControlSource::Touch);
		Rig.Base->TriggerEmergencyStop();
		Rig.Run(0.5);
		Rig.R->Time = 0.0;
		Rig.Base->TickComponent(0.1f, LEVELTICK_All, nullptr);
		TestTrue(TEXT("a person's power loss stays, the script's emergency stop goes"), Rig.Base->GetStopState() == ERammsStopState::PowerLost && Rig.Base->IsPowerLossSetByPerson());
		TestTrue(TEXT("...the motors as a power loss has them"), Rig.R->Find(Hinge) && Rig.R->Find(Hinge)->Stop == ERammsMotorStop::Off && Rig.R->WhereTheyStandCalls == 1);
		FString Note;
		TestFalse(TEXT("...a script's restore refused"), Rig.Base->RestorePower(Note));
		TestTrue(TEXT("...a person's accepted"), Rig.Base->RestorePowerBy(ERammsControlSource::Touch, Note));
		Rig.Run(1.0);
		TestTrue(TEXT("...and power comes back"), Rig.Base->GetStopState() == ERammsStopState::Running);
	}
	{
		// A person's emergency stop over a script's power loss: the power comes back with the reset, the stop stays.
		FStopRig Rig;
		Rig.Base->SimulatePowerLoss();
		Rig.Base->TriggerEmergencyStopBy(ERammsControlSource::Gamepad);
		Rig.Run(0.5);
		Rig.R->Time = 0.0;
		Rig.Base->TickComponent(0.1f, LEVELTICK_All, nullptr);
		TestTrue(TEXT("a person's emergency stop over a script's power loss: the stop stays, the power is back"),
			Rig.Base->GetStopState() == ERammsStopState::EmergencyStop && Rig.R->Find(Hinge) && Rig.R->Find(Hinge)->Stop == ERammsMotorStop::Hold);
	}
	{
		// A script's stop: the reset clears it, as ever.
		FStopRig Rig;
		Rig.Base->TriggerEmergencyStop();
		Rig.Run(0.5);
		Rig.R->Time = 0.0;
		Rig.Base->TickComponent(0.1f, LEVELTICK_All, nullptr);
		TestTrue(TEXT("a script's emergency stop is cleared by the reset"), Rig.Base->GetStopState() == ERammsStopState::Running && Rig.R->LastStop.IsEmpty() && Rig.R->WhereTheyStandCalls == 0);
	}
	return true;
}

// Catches: a reset's refusal kept on the status line after what it was refused for has passed ("Not reset: drive.forward
// is held off centre" after the stick is let go; "still moving" once at rest), until the next reset or its five seconds.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseRefusalGoes, "Ramms.Stop.Base.ARefusalGoesOnceItsReasonHasPassed", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseRefusalGoes::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	FStopRig Rig(/*bWithSurface=*/true);
	if (!Rig.IsReady() || !Rig.Surface)
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	URammsRobotControlSurfaceComponent& S = *Rig.Surface;
	const FName							WheelAxis(*FString::Printf(TEXT("motor.%s"), *WheelL.ToString()));
	S.TriggerActionAtControls(FName("safety.estop"), ERammsControlSource::Keyboard);
	Rig.Run(1.0);
	// The stick held: refused, and said.
	S.SetControl(WheelAxis, 10.0f, ERammsControlSource::Gamepad);
	TestFalse(TEXT("the stick held: the reset is refused"), S.TriggerActionAtControls(FName("safety.reset"), ERammsControlSource::Touch));
	FString Status = S.GetControlText(FName("safety.status"));
	TestTrue(*FString::Printf(TEXT("...and the status says why (%s)"), *Status), Status.Contains(TEXT("Not reset")) && Status.Contains(WheelAxis.ToString()));
	Rig.Run(0.1);
	TestTrue(TEXT("...while it is held, it stays said"), S.GetControlText(FName("safety.status")).Contains(TEXT("Not reset")));
	S.SetControl(WheelAxis, 0.0f, ERammsControlSource::Gamepad);
	Rig.Run(0.5);
	Status = S.GetControlText(FName("safety.status"));
	TestFalse(*FString::Printf(TEXT("let go (and the quiet time by): the refusal is no longer said (%s)"), *Status), Status.Contains(TEXT("Not reset")));
	TestTrue(*FString::Printf(TEXT("...the line as it is now (%s)"), *Status), Status.Contains(TEXT("Reset to go on")));
	// Still moving: refused; at rest, not said.
	for (int32 k = 0; k < 3; ++k)
	{
		Rig.R->WheelPlace.X += 1.0; // 10 cm/s
		Rig.Run(0.1);
	}
	TestFalse(TEXT("still moving: refused"), S.TriggerActionAtControls(FName("safety.reset"), ERammsControlSource::Touch));
	TestTrue(TEXT("...and said"), S.GetControlText(FName("safety.status")).Contains(TEXT("Not reset: still moving")));
	Rig.Run(1.0);
	Status = S.GetControlText(FName("safety.status"));
	TestFalse(*FString::Printf(TEXT("at rest: the refusal is no longer said (%s)"), *Status), Status.Contains(TEXT("Not reset")));
	// A person's stop asked by a script: that stands for as long as it is so, and is said for its time.
	TestFalse(TEXT("a script's reset of a person's stop: refused"), S.TriggerControl(FName("safety.reset"), ERammsControlSource::Script));
	Rig.Run(0.5);
	TestTrue(TEXT("...and still said"), S.GetControlText(FName("safety.status")).Contains(TEXT("robot's own controls")));
	return true;
}

// Catches: a position motor held within its torque limit under an emergency stop (a crossing's capped landing leg: held
// only as hard as the limit lets it press) not watched, so that it gives way with no NOT HOLDING; and one held under power
// with no limit called not holding for a swing.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseLimitedWatched, "Ramms.Stop.Base.AHoldWithinATorqueLimitIsWatched", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseLimitedWatched::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	for (const bool bLimited : { true, false })
	{
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.Base->SetMotorCommand(Hinge, 0.2f);
		if (bLimited)
		{
			Rig.Base->SetMotorTorqueLimit(Hinge, -5.0f, 5.0f);
		}
		Rig.Run(0.3);
		Rig.Base->TriggerEmergencyStop();
		for (int32 k = 0; k < 7; ++k)
		{
			Rig.R->Value.Add(Hinge, Rig.R->Value.FindRef(Hinge) + 0.1f); // giving way at 1 rad/s
			Rig.Run(0.1);
		}
		const FString Status = Rig.Base->GetStopStatus(Severity);
		if (bLimited)
		{
			TestTrue(*FString::Printf(TEXT("held within its torque limit and giving way: said (%s)"), *Status), Status.Contains(TEXT("NOT HOLDING")) && Status.Contains(TEXT("stop_hinge moved")));
		}
		else
		{
			TestFalse(*FString::Printf(TEXT("held under power with no limit: not judged (%s)"), *Status), Status.Contains(TEXT("stop_hinge moved")));
		}
	}
	return true;
}

// Catches: a slide judged for giving way in a hinge's figures (0.3 cm, 57 times tighter than 0.3 rad): a sprung slide
// held by a rated brake that swings a centimetre and a half through a hard stop and back called NOT HOLDING; and one that
// falls not called so.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseSlideUnits, "Ramms.Stop.Base.ASlideIsJudgedInItsOwnUnits", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseSlideUnits::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	for (const bool bFalls : { false, true })
	{
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.R->Linear.Add(Lift); // the lift a slide (cm), on its rated 300 N brake
		Rig.R->Value.Add(Lift, 10.0f);
		Rig.Run(0.3);
		Rig.Base->SimulatePowerLoss();
		// Swung 1.5 cm through the stop and back over half a second; or falling at 10 cm/s.
		const float Swing[10] = { 0.5f, 1.0f, 1.4f, 1.5f, 1.3f, 1.0f, 0.7f, 0.4f, 0.2f, 0.0f };
		for (int32 k = 0; k < 10; ++k)
		{
			Rig.R->Value.Add(Lift, bFalls ? 10.0f - 1.0f * (k + 1) : 10.0f - Swing[k]);
			Rig.Run(0.1);
		}
		const FString Status = Rig.Base->GetStopStatus(Severity);
		if (bFalls)
		{
			TestTrue(*FString::Printf(TEXT("a slide falling 10 cm: not holding (%s)"), *Status), Status.Contains(TEXT("NOT HOLDING")) && Status.Contains(TEXT("stop_lift moved")));
		}
		else
		{
			TestFalse(*FString::Printf(TEXT("a slide swinging 1.5 cm and back: holding (%s)"), *Status), Status.Contains(TEXT("stop_lift moved")));
		}
	}
	return true;
}

// Catches: a status that says "brakes closed" or "braking" while a joint without a brake (or one too weak) gives way, or
// the robot slides on its brakes gaining speed; one that says a wheel is not holding only after five seconds; a reset's
// refusal said in place of "not holding"; a robot that rests tipped off the wheels it stood on said to be held.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopBaseTruthfulStatus, "Ramms.Stop.Base.TheStatusSaysWhatDoesNotHold", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopBaseTruthfulStatus::RunTest(const FString& Parameters)
{
	using namespace RammsStopBaseTests;
	ERammsControlTextSeverity Severity = ERammsControlTextSeverity::Info;
	{
		// A power loss: the joint authored without a power-off brake falls.
		FStopRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.Run(0.3);
		Rig.Base->SimulatePowerLoss();
		FString Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("power lost: the joint with no power-off brake is named at once (%s)"), *Status), Status.Contains(TEXT("NO BRAKE on stop_loose")) && !Status.Contains(TEXT("brakes closed")));
		for (int32 k = 0; k < 7; ++k)
		{
			Rig.R->Value.Add(Loose, Rig.R->Value.FindRef(Loose) + 0.1f); // falling at 1 rad/s
			Rig.Run(0.1);
		}
		Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("...and once it moves on past a run-on, that it does not hold, within 0.7 s (%s)"), *Status), Status.Contains(TEXT("NOT HOLDING")) && Status.Contains(TEXT("stop_loose moved 0.70")));
		// Fallen to its end stop it moves no more: still said.
		Rig.Run(1.0);
		Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("...and still said once it has stopped falling (%s)"), *Status), Status.Contains(TEXT("stop_loose moved 0.70")));
		TestFalse(TEXT("...a joint that held is not named"), Status.Contains(TEXT("stop_hinge moved")));
	}
	{
		// An emergency stop at rest, then sliding on the brakes, gaining speed (too weak a brake on a slope).
		FStopRig Rig;
		Rig.Base->TriggerEmergencyStop();
		Rig.Run(1.0);
		FString Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("at rest, everything held: stopped and held (%s)"), *Status), Status.Contains(TEXT("stopped and held")));
		bool bSaidBraking = false;
		// (Down a slope: as it slides, its height falls by a seventh of its run.)
		const auto Slide = [&Rig](double Cm) {
			Rig.R->WheelPlace.X += Cm;
			Rig.R->WheelPlace.Z -= 0.14 * Cm;
		};
		for (int32 k = 0; k < 4; ++k)
		{
			Slide(0.1 * (k + 1)); // from rest: 1, 2, 3, 4 cm/s
			Rig.Run(0.1);
			bSaidBraking |= Rig.Base->GetStopStatus(Severity).Contains(TEXT("braking"));
		}
		TestFalse(TEXT("speeding up from rest: never said to be braking"), bSaidBraking);
		double SaidAt = -1.0;
		for (int32 k = 4; k < 20 && SaidAt < 0.0; ++k)
		{
			Slide(0.1 * (k + 1));
			Rig.Run(0.1);
			if (Rig.Base->GetStopStatus(Severity).Contains(TEXT("NOT HOLDING: sliding")))
			{
				SaidAt = 0.1 * (k + 1);
			}
		}
		Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("sliding and gaining speed: said within a second of the slide starting (%.1f s: %s)"), SaidAt, *Status), SaidAt > 0.0 && SaidAt <= 1.0 && Status.Contains(TEXT("gaining speed")));
		FString Why;
		Slide(2.0);
		Rig.Run(0.1);
		TestFalse(TEXT("a reset while it slides is refused"), Rig.Reset(&Why));
		Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("...and the refusal is said beside the slide, not in its place (%s)"), *Status), Status.Contains(TEXT("NOT HOLDING")) && Status.Contains(TEXT("Not reset")));
		// Braking down again: braking.
		for (int32 k = 0; k < 6; ++k)
		{
			Slide(1.5 - 0.25 * k); // 15 cm/s down to 2.5: braking at 125 cm/s^2
			Rig.Run(0.1);
		}
		Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("slowing: braking, and not said to slide (%s)"), *Status), Status.Contains(TEXT("braking")) && !Status.Contains(TEXT("sliding")));
	}
	{
		// A wheel that bore the robot as it stopped bears nothing once it is at rest: it rests tipped.
		FStopRig Rig;
		Rig.R->bGround = true;
		Rig.R->Bear = { { WheelL, 400.0f }, { WheelR, 400.0f } };
		Rig.Base->TriggerEmergencyStop();
		Rig.Run(0.6);
		Rig.R->Bear.Add(WheelR, 0.0f);
		Rig.Run(0.3);
		FString Status = Rig.Base->GetStopStatus(Severity);
		TestFalse(*FString::Printf(TEXT("a wheel off the ground for a moment is not said (%s)"), *Status), Status.Contains(TEXT("tipped")));
		Rig.Run(0.4);
		Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("off for half a second at rest: it rests tipped off it (%s)"), *Status), Status.Contains(TEXT("tipped off stop_wheel_r")));
		TestTrue(TEXT("reset"), Rig.Reset());
		Rig.Run(0.2);
		Status = Rig.Base->GetStopStatus(Severity);
		TestTrue(*FString::Printf(TEXT("...and after the reset, still said while it is so (%s)"), *Status), Status.Contains(TEXT("tipped off stop_wheel_r")) && Severity == ERammsControlTextSeverity::Attention);
		Rig.R->Bear.Add(WheelR, 400.0f);
		Rig.Run(0.2);
		Status = Rig.Base->GetStopStatus(Severity);
		TestFalse(*FString::Printf(TEXT("back on it: no more (%s)"), *Status), Status.Contains(TEXT("tipped")));
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
