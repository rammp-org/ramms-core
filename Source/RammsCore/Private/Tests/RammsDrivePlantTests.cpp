// Copyright Epic Games, Inc. All Rights Reserved.

// The differential drive on a made-up robot that can do what the pure pieces'
// toy wheel cannot: stand across a slope, throw its weight along itself as it
// brakes, and let go of the ground with a wheel. Two drive wheels with their
// own small inertia under a body with its centre of mass behind and above
// them, the rest of it on something that rolls behind; each tyre grips up to
// its load times a friction coefficient; the wheels' brakes are dry friction.
// The real URammsDifferentialDriveController drives it through a real robot
// base, over an actuation backend that is this plant, stepped at a physics
// rate between the controller's ticks -- with the speed loops a backend can
// run at that rate, or without them. Each fault is shown with ramms.Drive.Fixes
// off (the drive as it was) and gone with it on.

#include "CoreMinimal.h"
#include "Engine/DataTable.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "HAL/IConsoleManager.h"
#include "Misc/AutomationTest.h"
#include "UObject/Package.h"

#include "RammsActuationBackend.h"
#include "RammsActuationBackendRegistry.h"
#include "RammsDifferentialDriveController.h"
#include "RammsDriveHandOver.h"
#include "RammsDriveMotion.h"
#include "RammsMotorSpec.h"
#include "RammsRobotBaseComponent.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsDrivePlantTests
{
	constexpr double Gravity = 9.81;

	/** The made-up robot and the ground it stands on (SI units; angles rad). Wheel 0 is the left one. */
	struct FSlopeRobot
	{
		// --- the robot ---
		double Mass = 180.0;
		double Radius = 0.15;
		double Track = 0.60;
		double WheelInertia = 0.05;
		double YawInertia = 18.0;
		/** The centre of mass ahead of the drive axle (behind: negative) and above the ground. */
		double CentreAhead = -0.10;
		double CentreHeight = 0.50;
		/** Where the rest of the robot bears, behind the drive axle. */
		double SupportBehind = 0.45;
		double Friction = 0.9;
		double TorqueLimit = 80.0;
		double BrakeTorque = 100.0;
		/** How long the weight takes to move along the robot when the drive force changes (s). */
		double LoadLagSeconds = 0.03;

		// --- what the backend can do ---
		bool bPhysicsRateLoops = true;
		bool bReportsGround = true;

		// --- the ground: a plane rising Slope along the world's X, or a profile of it along X ---
		double					  Slope = 0.0;
		TFunction<double(double)> SlopeAt;
		bool					  bAirborne[2] = { false, false };

		// --- state ---
		double Time = 0.0;
		/** Where the drive axle's middle is on the plane (m: up the slope, across it), the heading (0: up the
		 *  slope; positive turns right), the speed ahead and the yaw rate. */
		double Up = 0.0;
		double Across = 0.0;
		double Heading = 0.0;
		double Speed = 0.0;
		double YawRate = 0.0;
		double Rate[2] = { 0.0, 0.0 };
		double Angle[2] = { 0.0, 0.0 };
		double Load[2] = { 0.0, 0.0 };
		double TyreForce[2] = { 0.0, 0.0 };
		double DriveForceLagged = 0.0;
		bool   bBraked[2] = { false, false };
		double BrakeLoad[2] = { 0.0, 0.0 };
		double Torque[2] = { 0.0, 0.0 };
		double Command[2] = { 0.0, 0.0 };
		struct FLoop
		{
			bool   bOn = false;
			double Target = 0.0, Acceleration = 0.0, Since = 0.0;
			double Kp = 0.0, Ki = 0.0, MaxIntegral = 0.0, Lo = 0.0, Hi = 0.0, FeedForward = 0.0, Integral = 0.0;
		};
		FLoop Loop[2];

		double SlopeNow() const { return SlopeAt ? SlopeAt(Up) : Slope; }

		/** One physics step. */
		void Step(double Dt)
		{
			const double Theta = SlopeNow();
			const double Weight = Mass * Gravity;
			const double Normal = Weight * FMath::Cos(Theta);
			// Gravity along the ground: ahead, and to the right.
			const double PullAhead = -Weight * FMath::Sin(Theta) * FMath::Cos(Heading);
			const double PullRight = Weight * FMath::Sin(Theta) * FMath::Sin(Heading);
			// The loads: the weight moves along the robot with the force the drive wheels put on the
			// ground (lagged), and across it with gravity's pull to one side.
			DriveForceLagged += (TyreForce[0] + TyreForce[1] - DriveForceLagged) * FMath::Min(1.0, Dt / LoadLagSeconds);
			const double OnDrive = FMath::Clamp(((CentreAhead + SupportBehind) * Normal - CentreHeight * DriveForceLagged) / SupportBehind, 0.0, Normal);
			const double RightShare = FMath::Clamp(0.5 + PullRight * CentreHeight / (Track * FMath::Max(OnDrive, 1.0)), 0.05, 0.95);
			Load[0] = bAirborne[0] ? 0.0 : OnDrive * (1.0 - RightShare);
			Load[1] = bAirborne[1] ? 0.0 : OnDrive * RightShare;
			// The motors: a loop at the physics rate where one was set, else the command.
			for (int32 i = 0; i < 2; ++i)
			{
				FLoop& L = Loop[i];
				double T = Command[i];
				if (L.bOn)
				{
					double Target = L.Target;
					if (L.Acceleration != 0.0 && L.Target != 0.0)
					{
						Target = L.Target + L.Acceleration * (L.Since + 0.5 * Dt);
						if (Target * L.Target < 0.0)
						{
							Target = 0.0;
						}
					}
					L.Since += Dt;
					const double Error = Target - Rate[i];
					double		 Integral = L.Integral + L.Ki * Error * Dt;
					if (L.MaxIntegral > 0.0)
					{
						Integral = FMath::Clamp(Integral, -L.MaxIntegral, L.MaxIntegral);
					}
					T = L.Kp * Error + Integral + L.FeedForward;
					if (L.Lo < L.Hi)
					{
						const double Clamped = FMath::Clamp(T, L.Lo, L.Hi);
						if (Clamped != T)
						{
							Integral = L.Integral;
						}
						T = Clamped;
					}
					L.Integral = Integral;
				}
				Torque[i] = FMath::Clamp(T, -TorqueLimit, TorqueLimit);
			}
			// The body constrained to roll where its drive wheels point (no side slip at them), the
			// centre of mass CentreAhead ahead of their line.
			const double Turning = YawInertia + Mass * CentreAhead * CentreAhead;
			const double SpeedFree = Speed + Dt * (PullAhead / Mass + CentreAhead * YawRate * YawRate);
			const double YawFree = YawRate + Dt * (CentreAhead * PullRight - Mass * CentreAhead * Speed * YawRate) / Turning;
			double		 RateFree[2];
			for (int32 i = 0; i < 2; ++i)
			{
				RateFree[i] = Rate[i] + Dt * Torque[i] / WheelInertia;
			}
			// Each tyre's force and each brake's torque: what keeps the tyre from slipping and the braked
			// wheel from turning, within what the tyre grips and the brake holds (projected Gauss-Seidel).
			double		 Force[2] = { TyreForce[0], TyreForce[1] };
			double		 Brake[2] = { BrakeLoad[0], BrakeLoad[1] };
			const double Side[2] = { 1.0, -1.0 }; // a force ahead at the left wheel turns the robot right
			const double Compliance = Radius * Radius / WheelInertia + 1.0 / Mass + Track * Track / (4.0 * Turning);
			double		 RateNew[2] = { 0.0, 0.0 }, SpeedNew = 0.0, YawNew = 0.0;
			auto		 Apply = [&]() {
				SpeedNew = SpeedFree + Dt * (Force[0] + Force[1]) / Mass;
				YawNew = YawFree + Dt * (Force[0] - Force[1]) * 0.5 * Track / Turning;
				for (int32 i = 0; i < 2; ++i)
				{
					RateNew[i] = RateFree[i] + Dt * ((bBraked[i] ? Brake[i] : 0.0) - Radius * Force[i]) / WheelInertia;
				}
			};
			for (int32 Pass = 0; Pass < 40; ++Pass)
			{
				for (int32 i = 0; i < 2; ++i)
				{
					Apply();
					const double Slip = Radius * RateNew[i] - (SpeedNew + Side[i] * YawNew * 0.5 * Track);
					const double Grip = Friction * Load[i];
					Force[i] = FMath::Clamp(Force[i] + Slip / (Dt * Compliance), -Grip, Grip);
					if (bBraked[i])
					{
						Apply();
						Brake[i] = FMath::Clamp(Brake[i] - WheelInertia * RateNew[i] / Dt, -BrakeTorque, BrakeTorque);
					}
					else
					{
						Brake[i] = 0.0;
					}
				}
			}
			Apply();
			for (int32 i = 0; i < 2; ++i)
			{
				TyreForce[i] = Force[i];
				BrakeLoad[i] = Brake[i];
				Rate[i] = RateNew[i];
				Angle[i] += Rate[i] * Dt;
			}
			Speed = SpeedNew;
			YawRate = YawNew;
			Up += Speed * FMath::Cos(Heading) * Dt;
			Across += Speed * FMath::Sin(Heading) * Dt;
			Heading += YawRate * Dt;
			Time += Dt;
		}

		/** How fast a tyre slides over the ground (m/s). */
		double SlipSpeed(int32 i) const { return Radius * Rate[i] - (Speed + (i == 0 ? 1.0 : -1.0) * YawRate * 0.5 * Track); }

		// The plane in the engine's axes (X ahead, Y right, Z up; cm).
		FVector UpSlope() const { return FVector(FMath::Cos(SlopeNow()), 0.0, FMath::Sin(SlopeNow())); }
		FVector NormalDir() const { return FVector(-FMath::Sin(SlopeNow()), 0.0, FMath::Cos(SlopeNow())); }
		FVector Ahead() const { return FMath::Cos(Heading) * UpSlope() + FMath::Sin(Heading) * FVector::RightVector; }
		FVector Right() const { return -FMath::Sin(Heading) * UpSlope() + FMath::Cos(Heading) * FVector::RightVector; }
		FVector AxleOnGround() const { return 100.0 * (Up * UpSlope() + Across * FVector::RightVector); }
		FVector WheelOnGround(int32 i) const { return AxleOnGround() + (i == 0 ? -1.0 : 1.0) * 50.0 * Track * Right(); }
	};

	const FName LeftMotor(TEXT("toy_left"));
	const FName RightMotor(TEXT("toy_right"));

	/** The plant as an actuation backend. */
	class FSlopeRobotBackend final : public IRammsActuationBackend
	{
	public:
		explicit FSlopeRobotBackend(TSharedRef<FSlopeRobot> InRobot)
			: Robot(InRobot)
		{
		}
		static int32 Index(FName MotorId) { return MotorId == LeftMotor ? 0 : (MotorId == RightMotor ? 1 : INDEX_NONE); }

		virtual bool Initialize(URammsRobotBaseComponent&) override { return true; }
		virtual void SetCommand(FName MotorId, float Value) override
		{
			const int32 i = Index(MotorId);
			if (i != INDEX_NONE)
			{
				Robot->Loop[i].bOn = false;
				Robot->Command[i] = Value;
			}
		}
		virtual float GetValue(FName MotorId) const override
		{
			const int32 i = Index(MotorId);
			return i != INDEX_NONE ? static_cast<float>(Robot->Angle[i]) : 0.0f;
		}
		virtual float GetVelocity(FName MotorId) const override
		{
			const int32 i = Index(MotorId);
			return i != INDEX_NONE ? static_cast<float>(Robot->Rate[i]) : 0.0f;
		}
		virtual bool GetMotorTransform(FName MotorId, FTransform& OutWorld) const override
		{
			const int32 i = Index(MotorId);
			if (i == INDEX_NONE)
			{
				return false;
			}
			OutWorld = FTransform(Robot->WheelOnGround(i) + 100.0 * Robot->Radius * Robot->NormalDir());
			return true;
		}
		virtual double GetSimulationTime() const override { return Robot->Time; }
		virtual bool   SetVelocityDrive(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains, float TorqueMin, float TorqueMax) override
		{
			return SetVelocityServo(MotorId, TargetRate, Gains, TorqueMin, TorqueMax, FRammsVelocityServoExtras());
		}
		virtual void ClearVelocityDrive(FName MotorId) override
		{
			const int32 i = Index(MotorId);
			if (i != INDEX_NONE && Robot->Loop[i].bOn)
			{
				Robot->Loop[i] = FSlopeRobot::FLoop();
				Robot->Command[i] = 0.0;
			}
		}
		virtual bool SetVelocityServo(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains, float TorqueMin, float TorqueMax,
			const FRammsVelocityServoExtras& Extras) override
		{
			const int32 i = Index(MotorId);
			if (i == INDEX_NONE || !Robot->bPhysicsRateLoops)
			{
				ClearVelocityDrive(MotorId);
				return false;
			}
			FSlopeRobot::FLoop& L = Robot->Loop[i];
			if (!L.bOn || (!Extras.bKeepIntegral && (L.Kp != Gains.Kp || L.Ki != Gains.Ki || L.MaxIntegral != Gains.MaxIntegralTorque)))
			{
				L.Integral = 0.0; // a new loop, or a retune
			}
			L.bOn = true;
			Robot->bBraked[i] = false; // a wheel driven at a speed is not also braked
			L.Target = TargetRate;
			L.Acceleration = Extras.TargetAcceleration;
			L.Since = 0.0;
			L.Kp = Gains.Kp;
			L.Ki = Gains.Ki;
			L.MaxIntegral = Gains.MaxIntegralTorque;
			L.Lo = TorqueMin;
			L.Hi = TorqueMax;
			L.FeedForward = Extras.FeedForwardTorque;
			if (Extras.bSetIntegral)
			{
				L.Integral = Extras.Integral;
			}
			return true;
		}
		virtual bool GetVelocityDriveIntegral(FName MotorId, float& OutTorque) const override
		{
			const int32 i = Index(MotorId);
			if (i == INDEX_NONE || !Robot->Loop[i].bOn)
			{
				return false;
			}
			OutTorque = static_cast<float>(Robot->Loop[i].Integral);
			return true;
		}
		virtual bool HasMotorBrake(FName MotorId) const override { return Index(MotorId) != INDEX_NONE; }
		virtual bool SetMotorBrake(FName MotorId, bool bEngaged) override
		{
			const int32 i = Index(MotorId);
			if (i == INDEX_NONE)
			{
				return false;
			}
			Robot->bBraked[i] = bEngaged;
			if (!bEngaged)
			{
				Robot->BrakeLoad[i] = 0.0;
			}
			return true;
		}
		virtual bool GetMotorBrakeLoad(FName MotorId, float& OutTorque) const override
		{
			const int32 i = Index(MotorId);
			if (i == INDEX_NONE || !Robot->bBraked[i])
			{
				return false;
			}
			OutTorque = static_cast<float>(Robot->BrakeLoad[i]);
			return true;
		}
		virtual bool GetGroundSupport(TConstArrayView<FName> WheelMotors, float, FRammsGroundSupport& Out) const override
		{
			if (!Robot->bReportsGround)
			{
				return false;
			}
			Out = FRammsGroundSupport();
			Out.MassKg = static_cast<float>(Robot->Mass);
			Out.CentreOfMass = Robot->AxleOnGround() + 100.0 * (Robot->CentreAhead * Robot->Ahead() + Robot->CentreHeight * Robot->NormalDir());
			double OnDrive = 0.0;
			for (const FName Motor : WheelMotors)
			{
				const int32		   i = Index(Motor);
				FRammsWheelGround& W = Out.Wheels.AddDefaulted_GetRef();
				if (i != INDEX_NONE)
				{
					W.NormalForceN = static_cast<float>(Robot->Load[i]);
					W.bBearing = Robot->Load[i] > 0.0;
					W.Point = Robot->WheelOnGround(i);
					W.Friction = static_cast<float>(Robot->Friction);
					OnDrive += Robot->Load[i];
				}
			}
			Out.OtherNormalForceN = static_cast<float>(FMath::Max(0.0, Robot->Mass * Gravity * FMath::Cos(Robot->SlopeNow()) - OnDrive));
			Out.OtherPoint = Robot->AxleOnGround() - 100.0 * Robot->SupportBehind * Robot->Ahead();
			return true;
		}

	private:
		TSharedRef<FSlopeRobot> Robot;
	};

	/** ramms.Drive.Fixes for a scope. */
	struct FScopedDriveFixes
	{
		IConsoleVariable* Variable = IConsoleManager::Get().FindConsoleVariable(TEXT("ramms.Drive.Fixes"));
		int32			  Was = 0;
		explicit FScopedDriveFixes(int32 Value)
		{
			if (Variable)
			{
				Was = Variable->GetInt();
				Variable->Set(Value, ECVF_SetByCode);
			}
		}
		~FScopedDriveFixes()
		{
			if (Variable)
			{
				Variable->Set(Was, ECVF_SetByCode);
			}
		}
	};

	constexpr int32 AllFixes = RammsDrive::FixHoldTiming | RammsDrive::FixPhysicsRate | RammsDrive::FixGravity | RammsDrive::FixGrip;

	/** A bare game world, an actor with a robot base over the plant and the differential drive on it. */
	struct FSlopeDriveRig
	{
		UWorld*							   World = nullptr;
		AActor*							   Actor = nullptr;
		URammsRobotBaseComponent*		   Base = nullptr;
		URammsDifferentialDriveController* Drive = nullptr;
		TSharedRef<FSlopeRobot>			   Robot = MakeShared<FSlopeRobot>();
		FRammsActuationBackendFactory	   Previous;
		double							   PhysicsStep = 0.002;
		/** Counted over every frame since ResetCounts: frames a wheel's torque stood at its actuator's limit, the
		 *  times such a torque changed sign from one frame to the next, the fastest a tyre slid (m/s). */
		int32  FramesAtLimit = 0;
		int32  LimitFlips = 0;
		double MostSlip = 0.0;
		double MostWheelRate = 0.0;
		double LastAtLimit[2] = { 0.0, 0.0 };

		FSlopeDriveRig()
		{
			Previous = RammsActuationBackends::GetMujocoFactory();
			TSharedRef<FSlopeRobot> Shared = Robot;
			RammsActuationBackends::RegisterMujocoFactory(FRammsActuationBackendFactory::CreateLambda(
				[Shared](URammsRobotBaseComponent&) -> IRammsActuationBackend* { return new FSlopeRobotBackend(Shared); }));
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
			for (const FName Motor : { LeftMotor, RightMotor })
			{
				FRammsMotorSpec Spec;
				Spec.Id = Motor;
				Spec.Type = ERammsActuatorType::Torque;
				Spec.ControlRange = FVector2D(-Robot->TorqueLimit, Robot->TorqueLimit);
				Spec.BrakeTorque = static_cast<float>(Robot->BrakeTorque);
				Table->AddRow(Motor, Spec);
			}
			Base = NewObject<URammsRobotBaseComponent>(Actor, TEXT("RobotBase"));
			Base->MotorTable = Table;
			Base->RegisterComponent();
			Base->BeginPlay();
			Drive = NewObject<URammsDifferentialDriveController>(Actor, TEXT("Drive"));
			Drive->LeftMotorId = LeftMotor;
			Drive->RightMotorId = RightMotor;
			Drive->WheelRadius = static_cast<float>(100.0 * Robot->Radius);
			Drive->TrackWidth = static_cast<float>(100.0 * Robot->Track);
			Drive->ControlMode = EDriveControlMode::VelocityControl;
			Drive->MaxVelocity = 60.0f;
			Drive->MaxTurningSpeed = 70.0f;
			Drive->PID_Kp = 8.0f;
			Drive->PID_Ki = 24.0f;
			Drive->PID_Kd = 0.0f;
			Drive->PID_IntegralMax = 35.0f / 24.0f;
			Drive->LeftMotorParams.MaxTorque = Drive->RightMotorParams.MaxTorque = 40.0f;
			Drive->LeftMotorParams.MaxRPM = Drive->RightMotorParams.MaxRPM = 300.0f;
			Drive->VehicleMass = static_cast<float>(Robot->Mass);
			Drive->BrakeDeceleration = 750.0f;
			Drive->BrakeRampInSeconds = 0.1f;
			Drive->bHoldWhenIdle = true;
			Drive->RegisterComponent();
			static_cast<UActorComponent*>(Drive)->BeginPlay();
		}

		~FSlopeDriveRig()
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

		bool IsReady() const { return Base && Drive && Base->HasBackend() && Drive->HasBegunPlay(); }

		void ResetCounts()
		{
			FramesAtLimit = LimitFlips = 0;
			MostSlip = MostWheelRate = 0.0;
			LastAtLimit[0] = LastAtLimit[1] = 0.0;
		}

		/** One frame: the drive's tick with the stick at Stick (X turn, Y ahead), then the physics over it. */
		void Frame(double Dt, const FVector2D& Stick)
		{
			Drive->SetDriveInput(Stick);
			Drive->TickComponent(static_cast<float>(Dt), LEVELTICK_All, nullptr);
			double AtLimit[2] = { 0.0, 0.0 };
			bool   bAny = false;
			for (int32 Steps = FMath::Max(1, FMath::RoundToInt32(Dt / PhysicsStep)), k = 0; k < Steps; ++k)
			{
				Robot->Step(Dt / Steps);
				for (int32 i = 0; i < 2; ++i)
				{
					MostSlip = FMath::Max(MostSlip, FMath::Abs(Robot->SlipSpeed(i)));
					MostWheelRate = FMath::Max(MostWheelRate, FMath::Abs(Robot->Rate[i]));
					if (FMath::Abs(Robot->Torque[i]) >= 0.995 * Robot->TorqueLimit)
					{
						AtLimit[i] = FMath::Sign(Robot->Torque[i]);
					}
				}
			}
			for (int32 i = 0; i < 2; ++i)
			{
				bAny = bAny || AtLimit[i] != 0.0;
				LimitFlips += (AtLimit[i] != 0.0 && LastAtLimit[i] != 0.0 && AtLimit[i] != LastAtLimit[i]) ? 1 : 0;
				LastAtLimit[i] = AtLimit[i];
			}
			FramesAtLimit += bAny ? 1 : 0;
		}

		void Run(double Seconds, double Dt, const FVector2D& Stick)
		{
			for (int32 Frames = FMath::RoundToInt32(Seconds / Dt), k = 0; k < Frames; ++k)
			{
				Frame(Dt, Stick);
			}
		}

		double HeadingDeg() const { return FMath::RadiansToDegrees(Robot->Heading); }
	};

	/** Stand across a slope of SlopeDeg until held, then drive at Stick for a second: how far the robot yawed in it (deg). */
	double StartAcrossSlope(int32 Fixes, double SlopeDeg, double Stick, double FrameDt, bool bPhysicsRateLoops, FString& OutNote, float MotorTorque = 40.0f)
	{
		FScopedDriveFixes Scope(Fixes);
		FSlopeDriveRig	  Rig;
		if (!Rig.IsReady())
		{
			return 1e9;
		}
		Rig.Robot->bPhysicsRateLoops = bPhysicsRateLoops;
		Rig.Drive->LeftMotorParams.MaxTorque = Rig.Drive->RightMotorParams.MaxTorque = MotorTorque;
		Rig.Drive->PID_IntegralMax = (MotorTorque - 5.0f) / Rig.Drive->PID_Ki;
		Rig.Robot->Slope = FMath::DegreesToRadians(SlopeDeg);
		Rig.Robot->Heading = 0.5 * UE_PI; // across it, the right side downhill
		Rig.Run(4.0, FrameDt, FVector2D::ZeroVector);
		const double	Stood = Rig.HeadingDeg();
		const bool		bBraked = Rig.Drive->IsParkingBrakeEngaged();
		const FVector2D Model = Rig.Drive->GetGravityWheelTorques();
		Rig.Run(1.0, FrameDt, FVector2D(0.0, Stick));
		OutNote = FString::Printf(TEXT("stood at %.2f deg (braked %d), gravity asks %.1f / %.1f N.m, after a second %.2f deg at %.2f m/s"), Stood - 90.0, bBraked ? 1 : 0,
			Model.X, Model.Y, Rig.HeadingDeg() - 90.0, Rig.Robot->Speed);
		return FMath::Abs(Rig.HeadingDeg() - Stood);
	}

	struct FSlopeStop
	{
		int32  FramesAtLimit = 0;
		int32  Flips = 0;
		double MostSlip = 0.0;
		double Distance = 0.0;
		double Seconds = 0.0;
		double Yaw = 0.0;
		double MostTorque = 0.0;
	};

	/** Drive at Stick (ahead positive) for three seconds on level ground, let go, and watch the stop. */
	FSlopeStop StopFrom(int32 Fixes, double Stick, double FrameDt, bool bPhysicsRateLoops = true)
	{
		FScopedDriveFixes Scope(Fixes);
		FSlopeDriveRig	  Rig;
		FSlopeStop		  Out;
		if (!Rig.IsReady())
		{
			Out.FramesAtLimit = 999;
			return Out;
		}
		Rig.Robot->bPhysicsRateLoops = bPhysicsRateLoops;
		Rig.Run(1.5, FrameDt, FVector2D::ZeroVector);
		Rig.Run(3.0, FrameDt, FVector2D(0.0, Stick));
		Rig.ResetCounts();
		const double From = Rig.Robot->Up, Heading = Rig.HeadingDeg(), T0 = Rig.Robot->Time;
		Out.Seconds = -1.0;
		for (int32 k = 0; k < FMath::RoundToInt32(3.0 / FrameDt); ++k)
		{
			Rig.Frame(FrameDt, FVector2D::ZeroVector);
			Out.MostTorque = FMath::Max(Out.MostTorque, FMath::Max(FMath::Abs(Rig.Robot->Torque[0]), FMath::Abs(Rig.Robot->Torque[1])));
			if (Out.Seconds < 0.0 && FMath::Abs(Rig.Robot->Speed) < 0.01)
			{
				Out.Seconds = Rig.Robot->Time - T0;
			}
		}
		Out.FramesAtLimit = Rig.FramesAtLimit;
		Out.Flips = Rig.LimitFlips;
		Out.MostSlip = Rig.MostSlip;
		Out.Distance = FMath::Abs(Rig.Robot->Up - From);
		Out.Yaw = Rig.HeadingDeg() - Heading;
		return Out;
	}
} // namespace RammsDrivePlantTests

using namespace RammsDrivePlantTests;

// --- the gravity loads, on made-up numbers ----------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDriveGravityLoads, "Ramms.Drive.Gravity.Loads", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDriveGravityLoads::RunTest(const FString& Parameters)
{
	FSlopeRobot Robot;
	const auto	Ground = [](FSlopeRobot& R) {
		 TSharedRef<FSlopeRobot> Shared = MakeShared<FSlopeRobot>(R);
		 Shared->Load[0] = Shared->Load[1] = 0.5 * (Shared->CentreAhead + Shared->SupportBehind) / Shared->SupportBehind * Shared->Mass * Gravity * FMath::Cos(Shared->Slope);
		 FSlopeRobotBackend	 Reader(Shared);
		 FRammsGroundSupport Support;
		 const FName		 Wheels[] = { LeftMotor, RightMotor };
		 Reader.GetGroundSupport(Wheels, 0.1f, Support);
		 return RammsDrive::ReduceGround(Support);
	};
	const double Radius = 100.0 * Robot.Radius;
	const double Weight = Robot.Mass * Gravity;

	// Level ground: nothing, whatever the heading.
	for (const double Heading : { 0.0, 0.7, 2.0 })
	{
		Robot.Slope = 0.0;
		Robot.Heading = Heading;
		const RammsDrive::FDriveGround G = Ground(Robot);
		const FVector2D				   T = RammsDrive::GravityWheelTorques(G, Radius);
		TestTrue(TEXT("level ground is known"), G.bValid);
		TestTrue(*FString::Printf(TEXT("level ground asks nothing of the wheels (%.4f, %.4f N.m)"), T.X, T.Y), FMath::Abs(T.X) < 1e-6 && FMath::Abs(T.Y) < 1e-6);
		TestTrue(TEXT("the geometry is read off the points"), FMath::IsNearlyEqual(G.CentreAheadM, Robot.CentreAhead, 1e-6) && FMath::IsNearlyEqual(G.CentreHeightM, Robot.CentreHeight, 1e-6) && FMath::IsNearlyEqual(G.SupportBehindM, Robot.SupportBehind, 1e-6));
	}
	// Facing up a 6 deg grade: each wheel half the pull, forward; down it, the same back.
	{
		Robot.Slope = FMath::DegreesToRadians(6.0);
		Robot.Heading = 0.0;
		const FVector2D T = RammsDrive::GravityWheelTorques(Ground(Robot), Radius);
		const double	Each = 0.5 * Weight * FMath::Sin(Robot.Slope) * Robot.Radius;
		TestTrue(*FString::Printf(TEXT("up a grade each wheel holds half the pull (%.2f, %.2f against %.2f N.m)"), T.X, T.Y, Each),
			FMath::IsNearlyEqual(T.X, Each, 1e-3) && FMath::IsNearlyEqual(T.Y, Each, 1e-3));
		TestTrue(TEXT("the same as RammsDrive::GroundHoldTorque"), FMath::IsNearlyEqual(T.X, RammsDrive::GroundHoldTorque(Robot.Mass, 6.0, Radius, 2), 1e-3));
		Robot.Heading = UE_PI;
		const FVector2D Down = RammsDrive::GravityWheelTorques(Ground(Robot), Radius);
		TestTrue(TEXT("facing down it they hold it back"), FMath::IsNearlyEqual(Down.X, -Each, 1e-3) && FMath::IsNearlyEqual(Down.Y, -Each, 1e-3));
	}
	// Across it, the right side downhill, the centre of mass behind the axle: no pull along, and the
	// uphill (left) wheel pushing more by the turning moment over half the track.
	{
		Robot.Heading = 0.5 * UE_PI;
		const RammsDrive::FDriveGround G = Ground(Robot);
		const FVector2D				   T = RammsDrive::GravityWheelTorques(G, Radius);
		const double				   Apart = Weight * FMath::Sin(Robot.Slope) * FMath::Abs(Robot.CentreAhead) * 2.0 * Robot.Radius / Robot.Track;
		TestTrue(*FString::Printf(TEXT("across a slope the two sides' mean is nothing (%.3f N.m)"), 0.5 * (T.X + T.Y)), FMath::Abs(T.X + T.Y) < 1e-3);
		TestTrue(*FString::Printf(TEXT("the uphill wheel pushes more by the turning moment (%.2f against %.2f N.m)"), T.X - T.Y, Apart), FMath::IsNearlyEqual(T.X - T.Y, Apart, 1e-3));
		TestTrue(*FString::Printf(TEXT("the ground falls %.2f deg to the right"), G.CrossFallDeg), FMath::IsNearlyEqual(G.CrossFallDeg, 6.0, 1e-3) && FMath::Abs(G.GradeDeg) < 1e-3);
		// The centre of mass over the axle: no turning moment.
		FSlopeRobot Over = Robot;
		Over.CentreAhead = 0.0;
		const FVector2D None = RammsDrive::GravityWheelTorques(Ground(Over), Radius);
		TestTrue(TEXT("none with the centre of mass over the axle"), FMath::Abs(None.X - None.Y) < 1e-3);
	}
	// Not known: a drive wheel off the ground, nothing else bearing, no backend reading.
	{
		FRammsGroundSupport Support;
		TestFalse(TEXT("no reading is not a ground"), RammsDrive::ReduceGround(Support).bValid);
		TestTrue(TEXT("and asks nothing"), RammsDrive::GravityWheelTorques(RammsDrive::ReduceGround(Support), Radius).IsZero());
	}
	// What two speed loops begin with: gravity's loads where they are known, else what held the robot along its
	// way (the two sides' mean) with their difference dropped.
	{
		const FVector2D Known = RammsDrive::ReleaseLoads(FVector2D(6.0, -2.0), FVector2D(8.0, -8.0), true);
		TestTrue(TEXT("with the ground known, gravity's loads"), FMath::IsNearlyEqual(Known.X, 8.0, 1e-9) && FMath::IsNearlyEqual(Known.Y, -8.0, 1e-9));
		const FVector2D Flat = RammsDrive::ReleaseLoads(FVector2D(6.0, -2.0), FVector2D::ZeroVector, true);
		TestTrue(TEXT("which on the flat is nothing, whatever the wheels were wound to"), Flat.IsZero());
		const FVector2D Unknown = RammsDrive::ReleaseLoads(FVector2D(9.0, -5.0), FVector2D::ZeroVector, false);
		TestTrue(TEXT("without it the two sides' mean, their difference dropped, as before"), FMath::IsNearlyEqual(Unknown.X, 2.0, 1e-9) && FMath::IsNearlyEqual(Unknown.Y, 2.0, 1e-9));
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDriveGravityWheelForces, "Ramms.Drive.Gravity.WheelForces", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDriveGravityWheelForces::RunTest(const FString& Parameters)
{
	// A made-up six-wheeled robot heading along the world's X: two main wheels that hold it sideways, two wheels
	// ahead and two behind that roll sideways freely; all driven. On ground that falls to the left (6 deg).
	const double Slope = FMath::Tan(FMath::DegreesToRadians(6.0));
	auto		 Wheel = [Slope](double X, double Y, double Load, bool bMain) {
		RammsDrive::FSupportWheel W;
		W.Point = FVector(X, Y, 0.0);
		W.NormalForceN = Load;
		W.Gradient = FVector2D(0.0, Slope);
		W.bDriven = true;
		W.bHoldsSideways = bMain;
		return W;
	};
	// The forces' sum along Ahead and their moment about the main wheels' middle, against what gravity asks.
	auto Check = [this](const TCHAR* What, const TArray<RammsDrive::FSupportWheel>& Wheels, double& OutMainDifference) {
		TArray<double> Forces;
		RammsDrive::GravityWheelForces(Wheels, FVector::ForwardVector, Forces);
		double	Sum = 0.0, Moment = 0.0, Asked = 0.0;
		FVector Centre = FVector::ZeroVector;
		double	Holding = 0.0;
		for (const RammsDrive::FSupportWheel& W : Wheels)
		{
			if (W.bHoldsSideways && W.NormalForceN > 0.0)
			{
				Centre += W.Point * W.NormalForceN;
				Holding += W.NormalForceN;
			}
		}
		Centre /= FMath::Max(Holding, 1.0);
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			const RammsDrive::FSupportWheel& W = Wheels[i];
			const FVector					 Arm = (W.Point - Centre) / 100.0;
			Sum += Forces[i];
			// (About the vertical: x Fy - y Fx.)
			Moment += -Arm.Y * Forces[i];
			const double K = FMath::Sqrt(1.0 + W.Gradient.SizeSquared());
			Asked -= Arm.X * (-W.Gradient.Y * W.NormalForceN / K);
			if (W.NormalForceN <= 0.0)
			{
				TestTrue(*FString::Printf(TEXT("%s: a wheel that bears nothing is fed nothing"), What), Forces[i] == 0.0);
			}
		}
		TestTrue(*FString::Printf(TEXT("%s: across the slope nothing is asked along the way (%.3f N)"), What, Sum), FMath::Abs(Sum) < 1e-6);
		TestTrue(*FString::Printf(TEXT("%s: the forces hold the turning moment (%.2f against %.2f N.m)"), What, Moment, Asked), FMath::IsNearlyEqual(Moment, Asked, 1e-6));
		OutMainDifference = Forces[0] - Forces[1];
	};
	// Standing on the main and rear wheels (the fronts lifted).
	TArray<RammsDrive::FSupportWheel> Standing = { Wheel(0, -30, 700, true), Wheel(0, 30, 700, true), Wheel(50, -25, 0, false), Wheel(50, 25, 0, false),
		Wheel(-50, -25, 300, false), Wheel(-50, 25, 300, false) };
	double							  MainStanding = 0.0, MainAlone = 0.0, MainFront = 0.0;
	Check(TEXT("on the main and rear wheels"), Standing, MainStanding);
	// The rear wheels risen, the fronts down (a kerb being climbed): the moment turns round, and the
	// main wheels are given it in the same call.
	TArray<RammsDrive::FSupportWheel> Rising = Standing;
	Rising[2].NormalForceN = Rising[3].NormalForceN = 200.0;
	Rising[4].NormalForceN = Rising[5].NormalForceN = 0.0;
	Rising[0].NormalForceN = Rising[1].NormalForceN = 800.0;
	Check(TEXT("on the main and front wheels"), Rising, MainFront);
	TestTrue(*FString::Printf(TEXT("the main wheels' share turns round with the wheels that bear (%.1f N apart, then %.1f)"), MainStanding, MainFront), MainStanding * MainFront < 0.0);
	// The main wheels alone drive (the others roll free): they hold it all, as a differential drive does.
	for (int32 i = 2; i < 6; ++i)
	{
		Standing[i].bDriven = false;
	}
	Check(TEXT("the main wheels alone driven"), Standing, MainAlone);
	TestTrue(*FString::Printf(TEXT("alone they hold more than shared (%.1f N apart against %.1f)"), MainAlone, MainStanding), FMath::Abs(MainAlone) > FMath::Abs(MainStanding));
	// Up a grade: the pull along the way, shared by load.
	{
		TArray<RammsDrive::FSupportWheel> Grade = { Wheel(0, -30, 700, true), Wheel(0, 30, 700, true), Wheel(-50, -25, 300, false), Wheel(-50, 25, 300, false) };
		for (RammsDrive::FSupportWheel& W : Grade)
		{
			W.Gradient = FVector2D(Slope, 0.0);
		}
		TArray<double> Forces;
		RammsDrive::GravityWheelForces(Grade, FVector::ForwardVector, Forces);
		const double K = FMath::Sqrt(1.0 + Slope * Slope);
		TestTrue(TEXT("up a grade each wheel pushes its load's share of the pull"),
			FMath::IsNearlyEqual(Forces[0], 700.0 * Slope / K, 1e-6) && FMath::IsNearlyEqual(Forces[2], 300.0 * Slope / K, 1e-6));
	}
	// Level ground: nothing.
	{
		TArray<RammsDrive::FSupportWheel> Level = { Wheel(0, -30, 700, true), Wheel(0, 30, 900, true), Wheel(-50, -25, 100, false), Wheel(-50, 25, 300, false) };
		for (RammsDrive::FSupportWheel& W : Level)
		{
			W.Gradient = FVector2D::ZeroVector;
		}
		TArray<double> Forces;
		RammsDrive::GravityWheelForces(Level, FVector::ForwardVector, Forces);
		TestTrue(TEXT("level ground asks nothing, however the loads lie"), FMath::Abs(Forces[0]) + FMath::Abs(Forces[1]) + FMath::Abs(Forces[2]) + FMath::Abs(Forces[3]) < 1e-9);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDriveGripBraking, "Ramms.Drive.Gravity.GripBraking", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDriveGripBraking::RunTest(const FString& Parameters)
{
	// The made-up robot on level ground: its other wheels behind the drive wheels, so stopping from reverse
	// throws the weight off the drive wheels and stopping from ahead onto them.
	RammsDrive::FDriveGround G;
	G.bValid = true;
	G.MassKg = 180.0;
	G.NormalWeightN = 180.0 * Gravity;
	G.CentreAheadM = -0.10;
	G.CentreHeightM = 0.50;
	G.SupportBehindM = 0.45;
	G.Friction = 0.9;
	G.LeftLoadN = G.RightLoadN = 0.5 * (0.35 / 0.45) * G.NormalWeightN;
	const double Back = RammsDrive::GripBrakingDecel(G, -1.0);
	const double Ahead = RammsDrive::GripBrakingDecel(G, 1.0);
	// By hand: N(F) = (0.35 W - 0.5 F) / 0.45; |F| <= 0.72 N.
	const double Mu = 0.8 * 0.9;
	const double ByHand = Mu * (0.35 / 0.45) * G.NormalWeightN / (1.0 + Mu * 0.5 / 0.45) / 180.0 * 100.0;
	TestTrue(*FString::Printf(TEXT("from reverse the tyres hold %.0f cm/s^2 (by hand %.0f)"), Back, ByHand), FMath::IsNearlyEqual(Back, ByHand, 0.5));
	TestTrue(*FString::Printf(TEXT("from ahead far more (%.0f)"), Ahead), Ahead > 2.0 * Back);
	TestTrue(TEXT("under a g of grip either way is no surprise"), Back < Mu * Gravity * 100.0);
	// An uneven pair: the lighter wheel lets go first.
	RammsDrive::FDriveGround Uneven = G;
	Uneven.LeftLoadN = 0.4 * (G.LeftLoadN + G.RightLoadN);
	Uneven.RightLoadN = 0.6 * (G.LeftLoadN + G.RightLoadN);
	TestTrue(TEXT("an unevenly loaded pair brakes less"), RammsDrive::GripBrakingDecel(Uneven, -1.0) < Back - 1.0);
	// Facing down a slope and backing up it... rolling back down a slope (travelling back, facing up): gravity pulls
	// the robot on, and the braking has that to hold too.
	RammsDrive::FDriveGround Slope = G;
	Slope.AlongForceN = -180.0 * Gravity * FMath::Sin(FMath::DegreesToRadians(6.0));
	TestTrue(TEXT("rolling back down a slope there is less to brake with"), RammsDrive::GripBrakingDecel(Slope, -1.0) < Back - 50.0);
	TestTrue(TEXT("driving up it the slope helps"), RammsDrive::GripBrakingDecel(Slope, 1.0) > Ahead);
	// Not known: no limit.
	RammsDrive::FDriveGround Unknown;
	TestTrue(TEXT("an unknown ground sets no limit"), RammsDrive::GripBrakingDecel(Unknown, -1.0) < 0.0);
	G.Friction = 0.0;
	TestTrue(TEXT("nor does an unknown friction"), RammsDrive::GripBrakingDecel(G, -1.0) < 0.0);
	return true;
}

// --- the torque hold's timing --------------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDriveHoldTiming, "Ramms.Drive.Hold.Timing", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDriveHoldTiming::RunTest(const FString& Parameters)
{
	// A wheel carrying 2 kg m^2 of the robot, braked from 2.4 rad/s at 40 rad/s^2, eased in over 0.1 s.
	const double Inertia = 2.0;
	auto		 FirstTorque = [Inertia](double Tick, bool bLegacy, double& OutBraking) {
		RammsDrive::FTorqueHoldGains Gains = RammsDrive::TorqueHoldGains(Inertia, 100.0, 15.0, 600.0, 0.1, 0.1);
		Gains.bLegacyTiming = bLegacy;
		RammsDrive::FTorqueHold Hold;
		Hold.Begin(0.0, -2.4);
		const double Torque = Hold.Step(0.0, -2.4, Tick, Gains);
		OutBraking = Inertia * (Hold.TargetRate + 2.4) / Tick;
		return Torque;
	};
	// The first step of a hold: the wheel is exactly on the target it began from, so the torque is the
	// braking fed forward and nothing else. As it was, the rate term charged the wheel for the slowing
	// the target was about to do and the angle term drove it on by the tick's travel.
	for (const double Tick : { 0.0625, 1.0 / 30.0, 1.0 / 60.0 })
	{
		double		 Braking = 0.0, LegacyBraking = 0.0;
		const double Now = FirstTorque(Tick, false, Braking);
		const double Was = FirstTorque(Tick, true, LegacyBraking);
		TestTrue(*FString::Printf(TEXT("at a %.1f ms tick the first step is the braking fed forward alone (%.2f against %.2f N.m)"), Tick * 1000.0, Now, Braking),
			FMath::IsNearlyEqual(Now, Braking, 1e-6));
		TestTrue(*FString::Printf(TEXT("as it was it asked for something else (%.2f against %.2f N.m)"), Was, LegacyBraking), FMath::Abs(Was - LegacyBraking) > 0.02 * LegacyBraking);
		if (Tick > 0.05)
		{
			TestTrue(TEXT("at a coarse tick, for more"), Was > 1.2 * LegacyBraking);
		}
	}
	// The ramp-in: the target's rate 0.1 s into the braking is the same whatever the tick, and what the
	// ramp's rise gives (half of that time's braking lost to it).
	const double Expected = -2.4 + 40.0 * (0.1 - 0.05);
	double		 Coarse = 0.0, Fine = 0.0, LegacyCoarse = 0.0;
	for (const TTuple<double, bool, double*> Case : { MakeTuple(0.05, false, &Coarse), MakeTuple(0.0125, false, &Fine), MakeTuple(0.05, true, &LegacyCoarse) })
	{
		RammsDrive::FTorqueHoldGains Gains = RammsDrive::TorqueHoldGains(Inertia, 100.0, 15.0, 600.0, 0.1, 0.0);
		Gains.bLegacyTiming = Case.Get<1>();
		RammsDrive::FTorqueHold Hold;
		Hold.Begin(0.0, -2.4);
		for (int32 k = 0; k < FMath::RoundToInt32(0.1 / Case.Get<0>()); ++k)
		{
			// (The wheel kept on its target: the catch-up never moves it.)
			Hold.Step(Hold.Target, Hold.TargetRate, Case.Get<0>(), Gains);
		}
		*Case.Get<2>() = Hold.TargetRate;
	}
	TestTrue(*FString::Printf(TEXT("the ramp-in is the same at a coarse and a fine tick (%.4f, %.4f, expected %.4f rad/s)"), Coarse, Fine, Expected),
		FMath::IsNearlyEqual(Coarse, Expected, 1e-6) && FMath::IsNearlyEqual(Fine, Expected, 1e-6));
	TestTrue(*FString::Printf(TEXT("as it was a coarse tick had braked further by then (%.4f)"), LegacyCoarse), LegacyCoarse > Expected + 0.3);
	// The torque taken apart for a loop at the physics rate adds up to the torque.
	{
		const RammsDrive::FTorqueHoldGains Gains = RammsDrive::TorqueHoldGains(Inertia, 100.0, 15.0, 600.0, 0.1, 0.1);
		RammsDrive::FTorqueHold			   Hold;
		Hold.Begin(0.0, -2.4);
		Hold.Step(0.0, -2.4, 0.05, Gains);
		const double Torque = Hold.Step(-0.11, -2.0, 0.05, Gains);
		TestTrue(TEXT("static part + damping x (reference - rate) is the torque"),
			FMath::IsNearlyEqual(Hold.ServoStatic + Hold.ServoDamping * (Hold.ServoRate + 2.0), Torque, 1e-9));
		TestTrue(TEXT("the reference moves on to the target's rate over the tick"), FMath::IsNearlyEqual(Hold.ServoRate + Hold.ServoAcceleration * 0.05, Hold.TargetRate, 1e-9));
	}
	// A wheel the ground does not bear is let go of, and held again with what it held when it bears.
	{
		const RammsDrive::FTorqueHoldGains Gains = RammsDrive::TorqueHoldGains(Inertia, 100.0, 15.0, 600.0);
		RammsDrive::FTorqueHold			   Hold;
		Hold.Begin(0.0, 0.0, 12.0);
		TestTrue(TEXT("held, it holds what it began with"), FMath::IsNearlyEqual(Hold.Step(0.0, 0.0, 0.05, Gains), 12.0, 1e-9));
		Hold.bBearing = false;
		Hold.Step(0.0, 0.0, 0.05, Gains);
		Hold.bBearing = false;
		TestTrue(TEXT("off the ground two ticks running it is let go of"), Hold.Step(0.0, 0.0, 0.05, Gains) == 0.0 && Hold.bFree);
		Hold.bBearing = false;
		TestTrue(TEXT("and stays let go of while it bears nothing"), Hold.Step(0.3, 0.0, 0.05, Gains) == 0.0);
		TestTrue(TEXT("bearing again it holds what it held, where it is"), FMath::IsNearlyEqual(Hold.Step(0.3, 0.0, 0.05, Gains), 12.0, 1e-9) && !Hold.bFree);
	}
	return true;
}

// --- the drive on the made-up robot ---------------------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantStartAcrossSlope, "Ramms.Drive.Plant.StartAcrossSlope", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantStartAcrossSlope::RunTest(const FString& Parameters)
{
	// Stood across a 6 deg slope on its brakes, then driven: the slope's turning moment is on the brakes
	// until they open, and the two speed loops must begin with it.
	for (const double FrameDt : { 0.0625, 1.0 / 30.0 })
	{
		for (const double Stick : { 0.5, 1.0 })
		{
			FString		 Note, WasNote, TickNote;
			const double Yaw = StartAcrossSlope(AllFixes, 6.0, Stick, FrameDt, true, Note);
			const double Was = StartAcrossSlope(0, 6.0, Stick, FrameDt, true, WasNote);
			const double PerTick = StartAcrossSlope(AllFixes, 6.0, Stick, FrameDt, false, TickNote);
			AddInfo(FString::Printf(TEXT("%.1f ms, stick %.1f: %s"), FrameDt * 1000.0, Stick, *Note));
			AddInfo(FString::Printf(TEXT("%.1f ms, stick %.1f, as it was: %s"), FrameDt * 1000.0, Stick, *WasNote));
			TestTrue(*FString::Printf(TEXT("at %.1f ms and stick %.1f the robot holds its heading through the start (%.2f deg in the first second)"), FrameDt * 1000.0, Stick, Yaw),
				Yaw < 1.0);
			TestTrue(*FString::Printf(TEXT("as it was it turned (%.2f deg): the fault is there to fix"), Was), Was > 4.0);
			TestTrue(*FString::Printf(TEXT("and with the loops closed here once a tick too (%.2f deg)"), PerTick), PerTick < 1.5);
		}
	}
	// Motors too weak for the start asked (full stick asks 32 N.m of each wheel's loop, the uphill one 4.6 more,
	// of 30): the two sides' difference stands and the robot speeds up as fast as the uphill motor lets it.
	// Clamped each on its own the uphill wheel lost what it needed and the robot turned.
	{
		FString		 Note;
		const double Yaw = StartAcrossSlope(AllFixes, 6.0, 1.0, 0.0625, true, Note, 30.0f);
		AddInfo(FString::Printf(TEXT("weak motors, full stick: %s"), *Note));
		TestTrue(*FString::Printf(TEXT("with a motor at its limit the heading still holds (%.2f deg in the first second)"), Yaw), Yaw < 1.0);
	}
	// Level ground: nothing is fed forward and the start is straight.
	{
		FString		 Note;
		const double Yaw = StartAcrossSlope(AllFixes, 0.0, 0.5, 0.0625, true, Note);
		TestTrue(*FString::Printf(TEXT("on level ground the start is straight (%.3f deg; %s)"), Yaw, *Note), Yaw < 0.05);
	}
	// A backend that says nothing of the ground: the drive is as it was (the fault, not something worse).
	{
		FScopedDriveFixes Scope(AllFixes);
		FSlopeDriveRig	  Rig;
		Rig.Robot->bReportsGround = false;
		Rig.Robot->Slope = FMath::DegreesToRadians(6.0);
		Rig.Robot->Heading = 0.5 * UE_PI;
		Rig.Run(4.0, 0.0625, FVector2D::ZeroVector);
		TestFalse(TEXT("no ground reading: the ground is not known"), Rig.Drive->IsGroundKnown());
		TestTrue(TEXT("and nothing is fed forward"), Rig.Drive->GetGravityWheelTorques().IsZero());
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantReverseStop, "Ramms.Drive.Plant.ReverseStop", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantReverseStop::RunTest(const FString& Parameters)
{
	// Let go of the stick going backwards: the braking throws the weight off the drive wheels.
	for (const double Stick : { -0.5, -1.0 })
	{
		for (const double FrameDt : { 0.0625, 1.0 / 30.0, 1.0 / 60.0 })
		{
			const FSlopeStop Now = StopFrom(AllFixes, Stick, FrameDt);
			AddInfo(FString::Printf(TEXT("stick %.1f at %.1f ms: %d frames at the limit, %d flips, slip %.1f cm/s, peak %.0f N.m, %.1f cm in %.2f s, yaw %.2f deg"), Stick,
				FrameDt * 1000.0, Now.FramesAtLimit, Now.Flips, Now.MostSlip * 100.0, Now.MostTorque, Now.Distance * 100.0, Now.Seconds, Now.Yaw));
			TestTrue(*FString::Printf(TEXT("stick %.1f at %.1f ms: no frame at the torque limit (%d), no flip (%d)"), Stick, FrameDt * 1000.0, Now.FramesAtLimit, Now.Flips),
				Now.FramesAtLimit == 0 && Now.Flips == 0);
			TestTrue(*FString::Printf(TEXT("the tyres hold (slid %.1f cm/s at most)"), Now.MostSlip * 100.0), Now.MostSlip < 0.05);
			TestTrue(*FString::Printf(TEXT("it stops (%.1f cm in %.2f s)"), Now.Distance * 100.0, Now.Seconds), Now.Seconds > 0.0 && Now.Seconds < 1.0 && Now.Distance < 0.25);
		}
		const FSlopeStop Was = StopFrom(0, Stick, 0.0625);
		AddInfo(FString::Printf(TEXT("stick %.1f at 62.5 ms, as it was: %d frames at the limit, %d flips, slip %.1f cm/s, peak %.0f N.m, %.1f cm in %.2f s, yaw %.2f deg"), Stick,
			Was.FramesAtLimit, Was.Flips, Was.MostSlip * 100.0, Was.MostTorque, Was.Distance * 100.0, Was.Seconds, Was.Yaw));
		TestTrue(*FString::Printf(TEXT("as it was the wheels let go (slid %.0f cm/s, %d frames at the torque limit): the fault is there to fix"), Was.MostSlip * 100.0,
					 Was.FramesAtLimit),
			Was.MostSlip > 0.2 && (Stick > -0.9 || (Was.MostSlip > 2.0 && Was.FramesAtLimit >= 1)));
	}
	// Forward stops were clean and stay so, no longer than they were by much.
	for (const double Stick : { 0.5, 1.0 })
	{
		const FSlopeStop Now = StopFrom(AllFixes, Stick, 0.0625);
		const FSlopeStop Was = StopFrom(0, Stick, 0.0625);
		AddInfo(FString::Printf(TEXT("forward stick %.1f: %.1f cm in %.2f s, peak %.0f N.m (was %.1f cm in %.2f s, peak %.0f)"), Stick, Now.Distance * 100.0, Now.Seconds,
			Now.MostTorque, Was.Distance * 100.0, Was.Seconds, Was.MostTorque));
		TestTrue(TEXT("a forward stop is clean"), Now.FramesAtLimit == 0 && Now.MostSlip < 0.05);
		TestTrue(TEXT("and little longer than it was"), Now.Distance < Was.Distance + 0.03);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantUnloadedWheel, "Ramms.Drive.Plant.UnloadedWheel", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantUnloadedWheel::RunTest(const FString& Parameters)
{
	// The stick held with the drive wheels off the ground, then set down (a mode switch with the stick
	// held): the speed loop must not throw a free wheel from one torque limit to the other.
	auto TouchDown = [](int32 Fixes, int32& OutFlips, double& OutMostRate) {
		FScopedDriveFixes Scope(Fixes);
		FSlopeDriveRig	  Rig;
		Rig.Drive->LeftMotorParams.MaxTorque = Rig.Drive->RightMotorParams.MaxTorque = 80.0f;
		Rig.Drive->PID_IntegralMax = 75.0f / 24.0f;
		Rig.Run(1.5, 0.0625, FVector2D::ZeroVector);
		Rig.Robot->bAirborne[0] = Rig.Robot->bAirborne[1] = true;
		Rig.ResetCounts();
		Rig.Run(1.0, 0.0625, FVector2D(0.0, 0.5));
		Rig.Robot->bAirborne[0] = Rig.Robot->bAirborne[1] = false;
		Rig.Run(3.0, 0.0625, FVector2D(0.0, 0.5));
		OutFlips = Rig.LimitFlips;
		OutMostRate = Rig.MostWheelRate;
		return Rig.Robot->Speed;
	};
	int32		 Flips = 0, WasFlips = 0;
	double		 MostRate = 0.0, WasMostRate = 0.0;
	const double Speed = TouchDown(AllFixes, Flips, MostRate);
	TouchDown(0, WasFlips, WasMostRate);
	const double Asked = 0.5 * 0.60 / 0.15; // rad/s at half stick
	AddInfo(FString::Printf(TEXT("off the ground and set down: %d flips, wheels at most %.1f rad/s (asked %.1f); as it was %d flips, %.1f rad/s"), Flips, MostRate, Asked,
		WasFlips, WasMostRate));
	TestTrue(*FString::Printf(TEXT("a free wheel is driven at the speed asked, not thrown about (%d flips, %.1f rad/s at most)"), Flips, MostRate), Flips == 0 && MostRate < 1.5 * Asked);
	TestTrue(*FString::Printf(TEXT("as it was it was thrown from limit to limit (%d flips, %.0f rad/s): the fault is there to fix"), WasFlips, WasMostRate),
		WasFlips >= 3 && WasMostRate > 5.0 * Asked);
	TestTrue(*FString::Printf(TEXT("set down, the robot drives at the speed asked (%.2f m/s)"), Speed), FMath::IsNearlyEqual(Speed, 0.30, 0.03));

	// Held still with one drive wheel off the ground: the hold lets go of it instead of spinning it.
	{
		FScopedDriveFixes Scope(AllFixes);
		FSlopeDriveRig	  Rig;
		Rig.Robot->Slope = FMath::DegreesToRadians(4.0);
		Rig.Run(1.2, 0.0625, FVector2D::ZeroVector);
		// (Torque alone: the brakes would hold a lifted wheel anyway.)
		IConsoleVariable* Brakes = IConsoleManager::Get().FindConsoleVariable(TEXT("ramms.Drive.HoldBrakes"));
		const int32		  BrakesWas = Brakes ? Brakes->GetInt() : 1;
		if (Brakes)
		{
			Brakes->Set(0, ECVF_SetByCode);
		}
		Rig.Run(2.0, 0.0625, FVector2D::ZeroVector);
		Rig.Robot->bAirborne[1] = true;
		Rig.ResetCounts();
		Rig.Run(2.0, 0.0625, FVector2D::ZeroVector);
		if (Brakes)
		{
			Brakes->Set(BrakesWas, ECVF_SetByCode);
		}
		TestTrue(*FString::Printf(TEXT("a held wheel lifted off the ground is not spun (%.2f rad/s at most)"), Rig.MostWheelRate), Rig.MostWheelRate < 1.0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantCarriedMotion, "Ramms.Drive.Plant.CarriedMotion", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantCarriedMotion::RunTest(const FString& Parameters)
{
	// The drive handed a robot on the move with the stick held (a mode switch): it pulls its wheels to the
	// speed carried for a while. With motors strong enough to slip a tyre, that pull closed once a tick was
	// past stable on wheels carrying the robot.
	auto Carry = [](int32 Fixes, int32& OutFlips, double& OutMostRate, double& OutLeast, double& OutMost) {
		FScopedDriveFixes Scope(Fixes);
		FSlopeDriveRig	  Rig;
		// (The pull's gain is half the stick's full torque per rad/s: 80 N.m per rad/s here, over the 2 kg m^2 the
		// wheel carries of the robot and a 62.5 ms tick 2.5, where over 2 grows.)
		Rig.Drive->LeftMotorParams.MaxTorque = Rig.Drive->RightMotorParams.MaxTorque = 160.0f;
		Rig.Drive->PID_IntegralMax = 75.0f / 24.0f;
		Rig.Robot->Slope = FMath::DegreesToRadians(6.0);
		Rig.Run(1.5, 0.0625, FVector2D::ZeroVector);
		Rig.Run(3.0, 0.0625, FVector2D(0.0, 0.3));
		// Stood down and at once made the mode again, handed the motion it had.
		const float Speed = static_cast<float>(100.0 * Rig.Robot->Speed);
		Rig.Drive->SetDriveModeActive(false);
		Rig.Drive->SetDriveModeActive(true);
		Rig.Drive->SeedMotion(FRammsDriveMotion(Speed, 0.0f, 0.0f), 1.5f);
		Rig.ResetCounts();
		OutLeast = 1e9;
		OutMost = -1e9;
		for (int32 k = 0; k < 64; ++k)
		{
			Rig.Frame(0.0625, FVector2D(0.0, 0.3));
			OutLeast = FMath::Min(OutLeast, Rig.Robot->Speed);
			OutMost = FMath::Max(OutMost, Rig.Robot->Speed);
		}
		OutFlips = Rig.LimitFlips;
		OutMostRate = Rig.MostWheelRate;
	};
	int32  Flips = 0, WasFlips = 0;
	double MostRate = 0.0, Least = 0.0, Most = 0.0, WasMostRate = 0.0, WasLeast = 0.0, WasMost = 0.0;
	Carry(AllFixes, Flips, MostRate, Least, Most);
	Carry(0, WasFlips, WasMostRate, WasLeast, WasMost);
	const double Asked = 0.3 * 0.60; // m/s
	AddInfo(FString::Printf(TEXT("carried at %.2f m/s: speed %.3f to %.3f m/s, wheels at most %.1f rad/s, %d flips; as it was %.3f to %.3f m/s, %.1f rad/s, %d flips"), Asked, Least, Most,
		MostRate, Flips, WasLeast, WasMost, WasMostRate, WasFlips));
	TestTrue(*FString::Printf(TEXT("the motion is carried on at the speed it had (%.3f to %.3f m/s)"), Least, Most), Least > 0.8 * Asked && Most < 1.25 * Asked);
	TestTrue(*FString::Printf(TEXT("no wheel thrown about (%d flips, %.1f rad/s at most)"), Flips, MostRate), Flips == 0 && MostRate < 1.5 * Asked / 0.15);
	TestTrue(*FString::Printf(TEXT("as it was the pull grew to the motors' limit (%d flips, wheels to %.0f rad/s): the fault is there to fix"), WasFlips, WasMostRate),
		WasFlips >= 3 && WasMostRate > 3.0 * Asked / 0.15);
	// And it is a pull: handed a motion faster than the stick asks, the robot is taken to it while the carry holds.
	{
		FScopedDriveFixes Scope(AllFixes);
		FSlopeDriveRig	  Rig;
		Rig.Run(1.5, 0.0625, FVector2D::ZeroVector);
		Rig.Run(3.0, 0.0625, FVector2D(0.0, 0.3));
		Rig.Drive->SetDriveModeActive(false);
		Rig.Drive->SetDriveModeActive(true);
		Rig.Drive->SeedMotion(FRammsDriveMotion(30.0f, 0.0f, 0.0f), 1.5f);
		Rig.Run(1.0, 0.0625, FVector2D(0.0, 0.3));
		TestTrue(*FString::Printf(TEXT("a carried motion faster than the stick's is pulled towards (%.3f m/s after a second; the stick asks 0.18, the carry 0.30)"), Rig.Robot->Speed),
			Rig.Robot->Speed > 0.19);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantGrade, "Ramms.Drive.Plant.Grade", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantGrade::RunTest(const FString& Parameters)
{
	// Level, then an 8 deg ramp from 1 m to 3 m, then level again (each change over 30 cm): the speed loops
	// alone stall at the foot and run on over the crest while their integrals find the grade and unwind.
	auto Course = [](int32 Fixes, double FrameDt, double& OutLeast, double& OutMost) {
		FScopedDriveFixes Scope(Fixes);
		FSlopeDriveRig	  Rig;
		Rig.Robot->SlopeAt = [](double Up) {
			const double In = FMath::Clamp((Up - 1.0) / 0.3, 0.0, 1.0);
			const double Out = FMath::Clamp((Up - 3.0) / 0.3, 0.0, 1.0);
			return FMath::DegreesToRadians(8.0) * (RammsDrive::SmoothStep(In) - RammsDrive::SmoothStep(Out));
		};
		Rig.Run(1.5, FrameDt, FVector2D::ZeroVector);
		OutLeast = 1e9;
		OutMost = 0.0;
		for (int32 k = 0; k < FMath::RoundToInt32(16.0 / FrameDt) && Rig.Robot->Up < 4.2; ++k)
		{
			Rig.Frame(FrameDt, FVector2D(0.0, 0.5));
			if (Rig.Robot->Up > 0.8)
			{
				OutLeast = FMath::Min(OutLeast, Rig.Robot->Speed);
				OutMost = FMath::Max(OutMost, Rig.Robot->Speed);
			}
		}
		return Rig.Robot->Up;
	};
	for (const double FrameDt : { 0.0625, 1.0 / 30.0 })
	{
		double		 Least = 0.0, Most = 0.0, WasLeast = 0.0, WasMost = 0.0;
		const double Reached = Course(AllFixes, FrameDt, Least, Most);
		Course(0, FrameDt, WasLeast, WasMost);
		AddInfo(FString::Printf(TEXT("%.1f ms: speed %.3f to %.3f m/s over the ramp (asked 0.300); as it was %.3f to %.3f"), FrameDt * 1000.0, Least, Most, WasLeast, WasMost));
		TestTrue(TEXT("the course is driven"), Reached >= 4.2);
		TestTrue(*FString::Printf(TEXT("the speed is kept at the foot (%.3f m/s at least)"), Least), Least > 0.27);
		TestTrue(*FString::Printf(TEXT("and over the crest (%.3f m/s at most)"), Most), Most < 0.33);
		TestTrue(*FString::Printf(TEXT("as it was it stalled and ran on (%.3f to %.3f m/s): the fault is there to fix"), WasLeast, WasMost), WasLeast < 0.24 && WasMost > 0.36);
	}
	// Stopping on the ramp: the hold begins with the slope's pull and the robot does not sag back.
	{
		auto Sag = [](int32 Fixes) {
			FScopedDriveFixes Scope(Fixes);
			FSlopeDriveRig	  Rig;
			Rig.Robot->Slope = FMath::DegreesToRadians(8.0);
			Rig.Run(1.5, 0.0625, FVector2D::ZeroVector);
			Rig.Run(3.0, 0.0625, FVector2D(0.0, 0.5));
			double Furthest = Rig.Robot->Up;
			for (int32 k = 0; k < 48; ++k)
			{
				Rig.Frame(0.0625, FVector2D::ZeroVector);
				Furthest = FMath::Max(Furthest, Rig.Robot->Up);
			}
			return Furthest - Rig.Robot->Up;
		};
		const double Now = Sag(AllFixes), Was = Sag(0);
		AddInfo(FString::Printf(TEXT("stopped on the ramp the robot comes back %.2f cm (as it was %.2f cm)"), Now * 100.0, Was * 100.0));
		TestTrue(*FString::Printf(TEXT("stopped on the ramp it does not sag back (%.2f cm)"), Now * 100.0), Now < 0.01);
	}
	// The hold begins with the slope's loads (on torque alone here: no brakes to take them): let go across a
	// slope, the robot is not turned while the hold finds the turning moment; let go heading up one, the
	// hold's torque is the slope's pull from its first tick.
	{
		IConsoleVariable* Brakes = IConsoleManager::Get().FindConsoleVariable(TEXT("ramms.Drive.HoldBrakes"));
		const int32		  BrakesWas = Brakes ? Brakes->GetInt() : 1;
		if (Brakes)
		{
			Brakes->Set(0, ECVF_SetByCode);
		}
		double Turned = 0.0, FirstTorque = 0.0, Pull = 0.0;
		{
			FScopedDriveFixes Scope(AllFixes);
			FSlopeDriveRig	  Rig;
			Rig.Robot->Slope = FMath::DegreesToRadians(6.0);
			Rig.Robot->Heading = 0.5 * UE_PI;
			Rig.Run(1.5, 0.0625, FVector2D::ZeroVector);
			Rig.Run(3.0, 0.0625, FVector2D(0.0, 0.5));
			const double Heading = Rig.HeadingDeg();
			double		 Most = 0.0;
			for (int32 k = 0; k < 48; ++k)
			{
				Rig.Frame(0.0625, FVector2D::ZeroVector);
				Most = FMath::Max(Most, FMath::Abs(Rig.HeadingDeg() - Heading));
			}
			Turned = Most;
		}
		{
			FScopedDriveFixes Scope(AllFixes);
			FSlopeDriveRig	  Rig;
			Rig.Robot->Slope = FMath::DegreesToRadians(8.0);
			Rig.Run(4.0, 0.0625, FVector2D::ZeroVector); // stood on the slope, held
			Pull = 0.5 * Rig.Robot->Mass * Gravity * FMath::Sin(Rig.Robot->Slope) * Rig.Robot->Radius;
			Rig.Run(2.0, 0.0625, FVector2D(0.0, 0.3));
			// The first tick of the hold: what it puts on the wheels beside braking them (nearly at rest here).
			Rig.Frame(0.0625, FVector2D::ZeroVector);
			Rig.Frame(0.0625, FVector2D::ZeroVector);
			FirstTorque = 0.5 * (Rig.Drive->GetLeftWheelState().AppliedTorque + Rig.Drive->GetRightWheelState().AppliedTorque);
		}
		if (Brakes)
		{
			Brakes->Set(BrakesWas, ECVF_SetByCode);
		}
		AddInfo(FString::Printf(TEXT("held on torque alone: turned %.2f deg at most let go across the slope; two ticks into a hold heading up 8 deg its torque is %.1f N.m (the slope's pull %.1f, the braking less)"),
			Turned, FirstTorque, Pull));
		TestTrue(*FString::Printf(TEXT("let go across a slope the hold does not let the robot turn (%.2f deg)"), Turned), Turned < 1.0);
		TestTrue(*FString::Printf(TEXT("let go heading up a slope the hold pushes against it from the start (%.1f N.m of %.1f)"), FirstTorque, Pull), FirstTorque > 0.3 * Pull);
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
