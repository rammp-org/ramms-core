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
		FRammsStopRequest	   LastStop;
		TMap<FName, float>	   HeldAt; // what a Hold on a profile it runs reports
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
		}
		virtual float GetValue(FName MotorId) const override { return R->Value.FindRef(MotorId); }
		virtual float GetVelocity(FName MotorId) const override { return R->Rate.FindRef(MotorId); }
		virtual bool  ReleaseMotor(FName MotorId) override
		{
			++R->Writes;
			R->Released.Add(MotorId);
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
		virtual bool HasMotorBrake(FName MotorId) const override { return MotorId == WheelL || MotorId == WheelR; }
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
			R->LastStop = Request;
			for (int32 i = 0; OutHeldAt && i < Request.Motors.Num(); ++i)
			{
				if (const float* Held = R->HeldAt.Find(Request.Motors[i].MotorId))
				{
					if (Request.Motors[i].Stop == ERammsMotorStop::Hold && !FMath::IsFinite(Request.Motors[i].Command))
					{
						(*OutHeldAt)[i] = *Held;
					}
				}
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
		TestTrue(TEXT("an unprofiled actuator is held at the value it was last told"), R.Find(Hinge) && R.Find(Hinge)->Command == 0.7f);
		TestTrue(TEXT("one never commanded: where it is commanded now (no place given)"), R.Find(Loose) && !FMath::IsFinite(R.Find(Loose)->Command));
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
	TestTrue(TEXT("held at the sum it was told"), Rig.R->Find(Hinge) && FMath::IsNearlyEqual(Rig.R->Find(Hinge)->Command, 0.4f, 1e-6f));
	TestTrue(TEXT("what it is told has not changed"), Rig.Base->GetMotorEffectiveCommand(Hinge, Effective) && FMath::IsNearlyEqual(Effective, 0.4f, 1e-6f));
	TestTrue(TEXT("the layer's offset is kept: frozen, not dropped"), FMath::IsNearlyEqual(Rig.Base->GetMotorCommandOffset(Hinge), 0.1f, 1e-6f));
	Rig.Run(0.7);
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
	TestTrue(TEXT("the e-stop is never refused"), S.TriggerControl(FName("safety.estop"), ERammsControlSource::Keyboard));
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
	TestFalse(TEXT("the reset is refused while it is"), S.TriggerControl(FName("safety.reset"), ERammsControlSource::Script));
	TestTrue(TEXT("...the state unchanged, the status naming the control"), Rig.Base->GetStopState() == ERammsStopState::EmergencyStop && S.GetControlText(FName("safety.status")).Contains(WheelAxis.ToString()));
	// The stick held on: every tick it asks again, and the reset goes on waiting.
	for (int32 k = 0; k < 5; ++k)
	{
		Rig.Run(0.1);
		S.SetControl(WheelAxis, 10.0f, ERammsControlSource::Gamepad);
	}
	TestFalse(TEXT("held for half a second more: still refused"), S.TriggerControl(FName("safety.reset"), ERammsControlSource::Script));
	// A command AT centre is not the stick held.
	Rig.Run(0.2);
	S.SetControl(WheelAxis, 0.0f, ERammsControlSource::Gamepad);
	TestFalse(TEXT("0.2 s after letting go: not yet quiet"), S.AreMotionInputsQuiet(0.3));
	Rig.Run(0.2);
	TestTrue(TEXT("0.4 s after letting go: quiet (a command at centre does not count)"), S.AreMotionInputsQuiet(0.3));
	TestTrue(TEXT("the reset is taken"), S.TriggerControl(FName("safety.reset"), ERammsControlSource::Script) && Rig.Base->GetStopState() == ERammsStopState::Running);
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

#endif // WITH_DEV_AUTOMATION_TESTS
