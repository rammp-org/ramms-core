// Copyright Epic Games, Inc. All Rights Reserved.

// A wheel on a leg that moves under the robot, and what its speed loop does
// with the leg's motion. A made-up robot: a body on two driven wheels that
// hold it sideways, each on a leg that walks it fore and aft under the body
// (the link the wheel hangs from turning as it walks, by a different amount
// on each side), and one more support ahead that rolls freely every way.
// Each tyre pushes the ground by how fast it slips, up to its load times a
// friction coefficient; the legs follow their commands within a speed and an
// acceleration, and can be made to shake as a leg does under a load that
// rocks. A real robot base drives the wheels through an actuation backend
// that is this plant, stepped at a physics rate between ticks of a small
// crossing controller that commands the wheels as the curb controller does
// (rammp::curb::wheel_leg_part, WheelFeed, RammsDrive::GravityTurnForces /
// GravityWheelForces).
//
// What it shows: told its leg's motion once a tick, from what was measured
// over the tick before, a wheel pushes the ground whenever its leg starts,
// stops or shakes, and two legs that walk at different times turn the robot;
// a loop that follows its leg every physics step does not. And on a slope
// across the way, the turning moment that grows as the wheels walk aft under
// the centre of mass, fed forward or left to the loops.

#include "CoreMinimal.h"
#include "Engine/DataTable.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/AutomationTest.h"
#include "UObject/Package.h"

#include "Curb/RammsCurbLibrary.h"
#include "RammsActuationBackend.h"
#include "RammsActuationBackendRegistry.h"
#include "RammsDriveHandOver.h"
#include "RammsMotorSpec.h"
#include "RammsRobotBaseComponent.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace RammsCurbWheelFollowTests
{
	constexpr double Gravity = 9.81;

	const FName LeftMotor(TEXT("walker_left"));
	const FName RightMotor(TEXT("walker_right"));
	const FName FrontMotor(TEXT("walker_front"));
	const FName ServoMotor(TEXT("walker_servo"));

	/** The made-up robot (SI units, angles rad). X is ahead, Y to the side, Z up; wheel 0 is the one at +Y. */
	struct FWalker
	{
		// --- the robot ---
		double Mass = 200.0;
		/** About the vertical through its centre of mass. */
		double YawInertia = 25.0;
		double Radius = 0.15;
		double Track = 0.6;
		double WheelInertia = 0.05;
		/** The centre of mass, and where the rest of the robot bears, ahead of where the legs stand at rest. */
		double CentreAhead = 0.05;
		double FrontAhead = 0.5;
		double Friction = 0.9;
		/** A tyre's push per m/s it slips (N s/m). */
		double SlipGain = 60000.0;
		/** The ground's rise per metre to the side (+Y): 0 level. */
		double CrossFall = 0.0;
		/** How far the link a wheel hangs from turns per metre its leg walks (rad/m), each side its own. */
		double LinkTurnPerM[2] = { -1.8, -5.6 };
		/** The legs' servos: towards the command within a speed (m/s) and an acceleration (m/s^2). */
		double LegSeconds = 0.05;
		double LegMaxRate = 0.9;
		double LegMaxAccel = 10.0;
		/** A leg giving under a load that rocks: its hub swung ShakeM (m) aft and back at ShakeHz between two times (whole swings). */
		double ShakeM[2] = { 0.0, 0.0 };
		double ShakeHz = 4.0;
		double ShakeFrom = 0.0, ShakeTo = 0.0;
		/** Whether its speed loops can follow their legs (IRammsActuationBackend::CanFollowLeg). */
		bool bCanFollow = true;

		// --- its state ---
		double Time = 0.0;
		double Travel = 0.0, Speed = 0.0;
		double Yaw = 0.0, YawRate = 0.0;
		double Spin[2] = { 0.0, 0.0 };	// the wheels' own, in the world
		double Angle[2] = { 0.0, 0.0 }; // the wheel joints' (against their links)
		double JointRate[2] = { 0.0, 0.0 };
		double Link[2] = { 0.0, 0.0 }; // the links' angles
		double Leg[2] = { 0.0, 0.0 };  // where each leg's servo has it, ahead of rest
		double LegRate[2] = { 0.0, 0.0 };
		double LegCommand[2] = { 0.0, 0.0 };
		double Hub[2] = { 0.0, 0.0 }; // ...and the hub, with the shake
		double HubRate[2] = { 0.0, 0.0 };
		double Push[2] = { 0.0, 0.0 }; // each tyre's push along the way (N)
		double Torque[2] = { 0.0, 0.0 };
		double Command[2] = { 0.0, 0.0 }; // a torque commanded outright
		double Load[2] = { 0.0, 0.0 };
		double FrontLoad = 0.0;

		struct FLoop
		{
			bool   bOn = false;
			double Target = 0.0, Kp = 0.0, Ki = 0.0, MaxIntegral = 0.0, Lo = 0.0, Hi = 0.0, Integral = 0.0, FeedForward = 0.0;
			bool   bFollowLeg = false;
			double RollRadius = 0.0;
		};
		FLoop Loop[2];

		static double SideOf(int32 i) { return i == 0 ? 0.5 : -0.5; }
		double		  MiddleAhead() const { return 0.5 * (Hub[0] + Hub[1]); }
		FVector2D	  Ahead() const { return FVector2D(FMath::Cos(Yaw), FMath::Sin(Yaw)); }
		FVector2D	  Aside() const { return FVector2D(-FMath::Sin(Yaw), FMath::Cos(Yaw)); }
		/** A point of the body (m ahead of the legs' rest, m to the side) in the world (cm). */
		FVector OnGround(double AheadM, double AsideM) const
		{
			const FVector2D P = Travel * FVector2D(1.0, 0.0) + AheadM * Ahead() + AsideM * Aside();
			return FVector(100.0 * P.X, 100.0 * P.Y, 100.0 * CrossFall * P.Y);
		}
		void Loads()
		{
			// The weight between the wheels and the support ahead, by where the centre of mass stands between them.
			const double Middle = MiddleAhead();
			FrontLoad = Mass * Gravity * FMath::Clamp((CentreAhead - Middle) / FMath::Max(FrontAhead - Middle, 0.01), 0.0, 1.0);
			Load[0] = Load[1] = 0.5 * (Mass * Gravity - FrontLoad);
		}

		void Step(double Dt)
		{
			Loads();
			for (int32 i = 0; i < 2; ++i)
			{
				// The leg's servo, then the shake on top.
				const double Wanted = FMath::Clamp((LegCommand[i] - Leg[i]) / LegSeconds, -LegMaxRate, LegMaxRate);
				LegRate[i] += FMath::Clamp(Wanted - LegRate[i], -LegMaxAccel * Dt, LegMaxAccel * Dt);
				Leg[i] += LegRate[i] * Dt;
				const bool	 bShaken = ShakeM[i] != 0.0 && Time >= ShakeFrom && Time < ShakeTo;
				const double Phase = 2.0 * UE_DOUBLE_PI * ShakeHz * (Time - ShakeFrom);
				// (From rest and back to rest over whole swings: a hub does not change its speed in no time.)
				Hub[i] = Leg[i] + (bShaken ? 0.5 * ShakeM[i] * (1.0 - FMath::Cos(Phase)) : 0.0);
				HubRate[i] = LegRate[i] + (bShaken ? 0.5 * ShakeM[i] * 2.0 * UE_DOUBLE_PI * ShakeHz * FMath::Sin(Phase) : 0.0);
				const double LinkRate = LinkTurnPerM[i] * HubRate[i];
				Link[i] += LinkRate * Dt;
				JointRate[i] = Spin[i] - LinkRate;

				// The wheel's motor: its loop, where one runs, on the joint's own rate.
				double Tau = Command[i];
				FLoop& L = Loop[i];
				if (L.bOn)
				{
					double Target = L.Target;
					if (L.bFollowLeg)
					{
						Target += FRammsVelocityServoExtras::LegFollowRate(LinkRate, FVector(HubRate[i], 0.0, 0.0), FVector(0.0, 1.0, 0.0), FVector::UpVector, L.RollRadius);
					}
					const double Error = Target - JointRate[i];
					double		 Integral = L.Integral + L.Ki * Error * Dt;
					if (L.MaxIntegral > 0.0)
					{
						Integral = FMath::Clamp(Integral, -L.MaxIntegral, L.MaxIntegral);
					}
					Tau = L.Kp * Error + Integral + L.FeedForward;
					if (L.Lo < L.Hi && (Tau < L.Lo || Tau > L.Hi))
					{
						Tau = FMath::Clamp(Tau, L.Lo, L.Hi);
						Integral = L.Integral;
					}
					L.Integral = Integral;
				}
				Torque[i] = Tau;

				// The tyre: it pushes by how fast it slips over the ground under its hub (the wheel's spin taken with
				// the push it gives, so that a stiff tyre does not ring at the step), up to what it grips.
				const double Under = Speed - YawRate * SideOf(i) * Track + HubRate[i];
				const double K = SlipGain * Radius;
				double		 Next = (Spin[i] + Dt / WheelInertia * (Tau + K * Under)) / (1.0 + Dt * K * Radius / WheelInertia);
				double		 Force = SlipGain * (Next * Radius - Under);
				const double Most = Friction * Load[i];
				if (FMath::Abs(Force) > Most)
				{
					Force = FMath::Clamp(Force, -Most, Most);
					Next = Spin[i] + Dt / WheelInertia * (Tau - Radius * Force);
				}
				Spin[i] = Next;
				Angle[i] += (Spin[i] - LinkRate) * Dt;
				Push[i] = Force;
			}
			// The body: along its way by the two pushes; about the vertical through the wheels' middle (they hold it
			// sideways there) by the pushes' difference and, on ground that falls to the side, by the slope's push on
			// the support ahead, which nothing holds there.
			const double Middle = MiddleAhead();
			const double Slope = CrossFall / FMath::Sqrt(1.0 + CrossFall * CrossFall);
			const double Moment = -(SideOf(0) * Track * Push[0] + SideOf(1) * Track * Push[1]) + (FrontAhead - Middle) * (-FrontLoad * Slope);
			const double About = YawInertia + Mass * FMath::Square(CentreAhead - Middle);
			Speed += Dt * (Push[0] + Push[1]) / Mass;
			YawRate += Dt * Moment / About;
			Yaw += YawRate * Dt;
			Travel += Speed * Dt;
			Time += Dt;
		}
	};

	static int32 Index(FName MotorId)
	{
		return MotorId == LeftMotor ? 0 : (MotorId == RightMotor ? 1 : INDEX_NONE);
	}

	/** The plant as an actuation backend. */
	class FWalkerBackend final : public IRammsActuationBackend
	{
	public:
		explicit FWalkerBackend(TSharedRef<FWalker> InRobot)
			: Robot(InRobot)
		{
		}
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
			return i != INDEX_NONE ? static_cast<float>(Robot->JointRate[i]) : 0.0f;
		}
		virtual bool GetMotorTransform(FName, FTransform& OutWorld) const override
		{
			OutWorld = FTransform::Identity;
			return false;
		}
		virtual double GetSimulationTime() const override { return Robot->Time; }
		virtual bool   SetVelocityDrive(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains, float TorqueMin, float TorqueMax) override
		{
			return SetVelocityServo(MotorId, TargetRate, Gains, TorqueMin, TorqueMax, FRammsVelocityServoExtras());
		}
		virtual void ClearVelocityDrive(FName MotorId) override
		{
			const int32 i = Index(MotorId);
			if (i != INDEX_NONE)
			{
				Robot->Loop[i] = FWalker::FLoop();
			}
		}
		virtual bool SetVelocityServo(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains, float TorqueMin, float TorqueMax,
			const FRammsVelocityServoExtras& Extras) override
		{
			const int32 i = Index(MotorId);
			if (i == INDEX_NONE)
			{
				return false;
			}
			FWalker::FLoop& L = Robot->Loop[i];
			if (!L.bOn || L.Kp != Gains.Kp || L.Ki != Gains.Ki)
			{
				L.Integral = 0.0;
			}
			L.bOn = true;
			L.Target = TargetRate;
			L.Kp = Gains.Kp;
			L.Ki = Gains.Ki;
			L.MaxIntegral = Gains.MaxIntegralTorque;
			L.Lo = TorqueMin;
			L.Hi = TorqueMax;
			L.FeedForward = Extras.FeedForwardTorque;
			// (A backend that cannot follow a leg ignores the asking.)
			L.bFollowLeg = Extras.bFollowLeg && Robot->bCanFollow;
			L.RollRadius = Extras.RollRadiusCm / 100.0;
			++Servos;
			return true;
		}
		/** (The servo's motor too, as far as this backend goes: that a position servo runs no speed loop to follow with is the base's to know.) */
		virtual bool CanFollowLeg(FName MotorId) const override { return Robot->bCanFollow && (Index(MotorId) != INDEX_NONE || MotorId == ServoMotor); }
		virtual bool GetGroundSupport(TConstArrayView<FName> WheelMotors, float, FRammsGroundSupport& Out) const override
		{
			Out = FRammsGroundSupport();
			Out.MassKg = static_cast<float>(Robot->Mass);
			Out.CentreOfMass = Robot->OnGround(Robot->CentreAhead, 0.0) + FVector(0.0, 0.0, 50.0);
			const FVector Normal = FVector(0.0, -Robot->CrossFall, 1.0).GetSafeNormal();
			for (const FName Motor : WheelMotors)
			{
				FRammsWheelGround& W = Out.Wheels.AddDefaulted_GetRef();
				const int32		   i = Index(Motor);
				if (i != INDEX_NONE)
				{
					W.NormalForceN = static_cast<float>(Robot->Load[i]);
					W.Point = Robot->OnGround(Robot->Hub[i], FWalker::SideOf(i) * Robot->Track);
				}
				else if (Motor == FrontMotor)
				{
					W.NormalForceN = static_cast<float>(Robot->FrontLoad);
					W.Point = Robot->OnGround(Robot->FrontAhead, 0.0);
				}
				W.bBearing = W.NormalForceN > 0.0f;
				W.Friction = static_cast<float>(Robot->Friction);
				W.Normal = Normal;
			}
			return true;
		}
		/** Loops handed down (SetVelocityServo), for the checks of what the base passes. */
		int32 Servos = 0;

	private:
		TSharedRef<FWalker> Robot;
	};

	/** A bare game world, an actor with a robot base over the plant, and the small crossing controller. */
	struct FWalkerRig
	{
		UWorld*						  World = nullptr;
		AActor*						  Actor = nullptr;
		URammsRobotBaseComponent*	  Base = nullptr;
		TSharedRef<FWalker>			  Robot = MakeShared<FWalker>();
		FRammsActuationBackendFactory Previous;
		double						  PhysicsStep = 0.001;

		// --- the controller's own state: each leg's feed as the curb controller keeps it ---
		rammp::curb::WheelFeed Feed[2];
		double				  Lag[2] = { 0.0, 0.0 }, LastLag[2] = { 0.0, 0.0 }, LastLink[2] = { 0.0, 0.0 };
		bool				  bMeasured = false;
		/** The legs' servo lag as the controller's model has it (s). */
		double ModelLagSeconds = 0.05;
		double HeadingGain = 2.0;

		// --- what a run showed, from MeasureFrom on ---
		double MeasureFrom = 0.9;
		double MostYawDeg = 0.0;
		double MostApartN = 0.0;
		double MostPushN = 0.0;

		FWalkerRig()
		{
			Previous = RammsActuationBackends::GetMujocoFactory();
			TSharedRef<FWalker> Shared = Robot;
			RammsActuationBackends::RegisterMujocoFactory(FRammsActuationBackendFactory::CreateLambda(
				[Shared](URammsRobotBaseComponent&) -> IRammsActuationBackend* { return new FWalkerBackend(Shared); }));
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
			for (const FName Motor : { LeftMotor, RightMotor, FrontMotor, ServoMotor })
			{
				FRammsMotorSpec Spec;
				Spec.Id = Motor;
				Spec.Type = Motor == ServoMotor ? ERammsActuatorType::Position : ERammsActuatorType::Torque;
				Spec.ControlRange = FVector2D(-40.0, 40.0);
				Spec.VelocityGains.Kp = 12.0f;
				Spec.VelocityGains.Ki = 40.0f;
				Spec.VelocityGains.MaxIntegralTorque = 30.0f;
				Table->AddRow(Motor, Spec);
			}
			Base = NewObject<URammsRobotBaseComponent>(Actor, TEXT("RobotBase"));
			Base->MotorTable = Table;
			Base->RegisterComponent();
			Base->BeginPlay();
		}

		~FWalkerRig()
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

		/**
		 * One tick of the controller and the physics over it: the legs told where to walk (m ahead of rest), the
		 * wheels commanded to roll the body at SpeedMS along the heading it began on.
		 * bFollow: the wheels' loops follow their legs where the base says they can; else the leg's part is in the
		 * command, out of each leg's feed. GravityFeed: the slope's turning moment fed forward on the two wheels --
		 * 0 not, 3 from the robot's mass (RammsDrive::GravityTurnForces), 2 from the loads the wheels bear
		 * (GravityWheelForces, the moment alone), 1 the loads' moment and the pull along the way too.
		 */
		void Tick(double Dt, double SpeedMS, const double LegCommandM[2], bool bFollow, int32 GravityFeed)
		{
			FWalker&	R = *Robot;
			const float DtF = static_cast<float>(Dt);
			// What the tick gone did, as measured at its end: each hub, how fast its link turned, what the model did.
			for (int32 i = 0; i < 2; ++i)
			{
				const float Carrier = bMeasured ? static_cast<float>((R.Link[i] - LastLink[i]) / Dt) : 0.0f;
				Feed[i].measure(DtF, RammsCurb::ToLib(FVector2D(100.0 * R.Hub[i], 0.0)), Carrier, RammsCurb::ToLib(FVector2D(100.0 * (Lag[i] - LastLag[i]) / Dt, 0.0)));
				LastLink[i] = R.Link[i];
				LastLag[i] = Lag[i];
			}
			bMeasured = true;
			// This tick's leg commands, and what the model has the legs do over it.
			for (int32 i = 0; i < 2; ++i)
			{
				R.LegCommand[i] = LegCommandM[i];
				const double Next = rammp::curb::lag_step(static_cast<float>(Lag[i]), static_cast<float>(LegCommandM[i]), DtF, static_cast<float>(ModelLagSeconds));
				Feed[i].predict(RammsCurb::ToLib(FVector2D(100.0 * (Next - Lag[i]) / Dt, 0.0)));
				Lag[i] = Next;
			}
			// The slope's pull on the wheels that roll straight ahead, by what the robot stands on.
			double FeedNm[2] = { 0.0, 0.0 };
			if (GravityFeed != 0)
			{
				const FName			Motors[3] = { LeftMotor, RightMotor, FrontMotor };
				FRammsGroundSupport Support;
				if (Base->GetGroundSupport(Motors, 0.1f, Support) && Support.Wheels.Num() == 3 && GravityFeed >= 3)
				{
					const FVector  Points[2] = { Support.Wheels[0].Point, Support.Wheels[1].Point };
					TArray<double> Forces;
					RammsDrive::GravityTurnForces(Points, 0.5 * (Points[0] + Points[1]), Support.CentreOfMass, Support.MassKg, FVector2D(0.0, R.CrossFall),
						FVector(R.Ahead().X, R.Ahead().Y, 0.0), Forces);
					FeedNm[0] = Forces[0] * R.Radius;
					FeedNm[1] = Forces[1] * R.Radius;
				}
				else if (Support.Wheels.Num() == 3)
				{
					TArray<RammsDrive::FSupportWheel> Wheels;
					for (int32 k = 0; k < 3; ++k)
					{
						RammsDrive::FSupportWheel& W = Wheels.AddDefaulted_GetRef();
						W.Point = Support.Wheels[k].Point;
						W.NormalForceN = Support.Wheels[k].bBearing ? Support.Wheels[k].NormalForceN : 0.0;
						W.Gradient = FVector2D(0.0, R.CrossFall);
						W.bDriven = k < 2;
						W.bHoldsSideways = k < 2;
					}
					TArray<double> Forces;
					RammsDrive::GravityWheelForces(Wheels, FVector(R.Ahead().X, R.Ahead().Y, 0.0), Forces, /*bAlong=*/GravityFeed == 1);
					FeedNm[0] = Forces[0] * R.Radius;
					FeedNm[1] = Forces[1] * R.Radius;
				}
			}
			// The wheels: the speed along the way, the turn back to the heading, and the leg's part.
			const double YawAsk = HeadingGain * (0.0 - R.Yaw);
			for (int32 i = 0; i < 2; ++i)
			{
				const FName					   Motor = i == 0 ? LeftMotor : RightMotor;
				const bool					   bFollowed = bFollow && Base->CanFollowMotorLeg(Motor);
				const rammp::curb::WheelLegPart Part = rammp::curb::wheel_leg_part(&Feed[i], 0, true, bFollowed);
				const double					Ground = 100.0 * SpeedMS + Part.leg_x_rate - YawAsk * 100.0 * FWalker::SideOf(i) * R.Track;
				const double					Rate = Ground / (100.0 * R.Radius) - Part.carrier_rate;
				Base->SetMotorVelocityCommand(Motor, static_cast<float>(Rate));
				if (bFollowed)
				{
					Base->SetMotorVelocityLegFollow(Motor, static_cast<float>(100.0 * R.Radius));
				}
				if (FeedNm[i] != 0.0)
				{
					Base->SetMotorVelocityFeedForward(Motor, static_cast<float>(FeedNm[i]));
				}
			}
			Base->TickComponent(DtF, LEVELTICK_All, nullptr);
			const int32 Steps = FMath::Max(1, FMath::RoundToInt32(Dt / PhysicsStep));
			for (int32 s = 0; s < Steps; ++s)
			{
				R.Step(Dt / Steps);
				if (R.Time >= MeasureFrom)
				{
					MostYawDeg = FMath::Max(MostYawDeg, FMath::Abs(FMath::RadiansToDegrees(R.Yaw)));
					MostApartN = FMath::Max(MostApartN, FMath::Abs(R.Push[0] - R.Push[1]));
					MostPushN = FMath::Max(MostPushN, FMath::Max(FMath::Abs(R.Push[0]), FMath::Abs(R.Push[1])));
				}
			}
		}

		/**
		 * A crossing's centre walk, as the legs of a robot on a slope across its way make it: rolling at SpeedMS,
		 * one leg walks aft as fast as the body goes ahead (its wheel stands on the ground) and the other later
		 * and faster; then both walk back. bWalk false: the legs stay where they are.
		 */
		void Run(double Dt, double SpeedMS, bool bFollow, int32 GravityFeed = 0, bool bWalk = true, double Seconds = 4.5)
		{
			double Command[2] = { 0.0, 0.0 };
			while (Robot->Time < Seconds - 1e-9)
			{
				const double T = Robot->Time;
				if (bWalk)
				{
					auto Towards = [Dt](double& Value, double To, double Rate) { Value += FMath::Clamp(To - Value, -Rate * Dt, Rate * Dt); };
					if (T >= 3.0)
					{
						Towards(Command[0], 0.0, 0.2);
						Towards(Command[1], 0.0, 0.2);
					}
					else
					{
						if (T >= 1.0)
						{
							Towards(Command[0], -0.21, SpeedMS);
						}
						if (T >= 1.45)
						{
							Towards(Command[1], -0.13, 0.55);
						}
					}
				}
				Tick(Dt, SpeedMS, Command, bFollow, GravityFeed);
			}
		}
	};
} // namespace RammsCurbWheelFollowTests

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbWheelFollowRate, "Ramms.Curb.WheelFollow.Rate", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbWheelFollowRate::RunTest(const FString& Parameters)
{
	// A wheel whose axle lies to the side (+Y), on a 12 cm radius: a spin of +w about it rolls the hub ahead (+X).
	const FVector Axis(0.0, 1.0, 0.0), Up = FVector::UpVector;
	const double  Radius = 0.12;
	auto		  Rate = [&](double CarrierTurn, const FVector& HubOverBody, const FVector& A = FVector(0.0, 1.0, 0.0), double R = 0.12) {
		 return FRammsVelocityServoExtras::LegFollowRate(CarrierTurn, HubOverBody, A, FVector::UpVector, R);
	};
	TestTrue(TEXT("a leg at rest asks nothing"), Rate(0.0, FVector::ZeroVector) == 0.0);
	TestTrue(TEXT("the link's turn comes off the joint's rate: the joint reads the wheel's spin against it"), FMath::IsNearlyEqual(Rate(0.7, FVector::ZeroVector), -0.7, 1e-12));
	TestTrue(TEXT("a hub carried ahead needs its speed over the radius more spin to roll"), FMath::IsNearlyEqual(Rate(0.0, FVector(0.3, 0.0, 0.0)), 0.3 / Radius, 1e-12));
	TestTrue(TEXT("carried aft, as much less"), FMath::IsNearlyEqual(Rate(0.0, FVector(-0.3, 0.0, 0.0)), -0.3 / Radius, 1e-12));
	TestTrue(TEXT("the two together"), FMath::IsNearlyEqual(Rate(-0.5, FVector(-0.2, 0.0, 0.0)), 0.5 - 0.2 / Radius, 1e-12));
	TestTrue(TEXT("a hub moved along its own axle, or up and down, turns the wheel by nothing"),
		FMath::IsNearlyZero(Rate(0.0, FVector(0.0, 0.4, 0.0)), 1e-12) && FMath::IsNearlyZero(Rate(0.0, FVector(0.0, 0.0, 0.4)), 1e-12));
	// A wheel that rolls at an angle to the way ahead takes the part of its hub's motion along its own rolling direction.
	const FVector Slanted = FVector(-1.0, 1.0, 0.0).GetSafeNormal(); // rolls along (+1, +1)
	TestTrue(TEXT("a wheel that rolls at 45 deg takes cos 45 of a hub carried ahead"),
		FMath::IsNearlyEqual(Rate(0.0, FVector(0.3, 0.0, 0.0), Slanted), 0.3 * FMath::Cos(UE_DOUBLE_PI / 4.0) / Radius, 1e-9));
	// The other way round the axle, the same motion is the other sense of the joint.
	TestTrue(TEXT("an axle the other way round reads the same motion with the other sign"),
		FMath::IsNearlyEqual(Rate(0.0, FVector(0.3, 0.0, 0.0), FVector(0.0, -1.0, 0.0)), -0.3 / Radius, 1e-12));
	TestTrue(TEXT("no rolling radius given: the link's turn alone"), FMath::IsNearlyEqual(Rate(0.7, FVector(0.3, 0.0, 0.0), Axis, 0.0), -0.7, 1e-12));
	TestTrue(TEXT("an axle that stands upright rolls nowhere"), FMath::IsNearlyEqual(Rate(0.7, FVector(0.3, 0.0, 0.0), Up), -0.7, 1e-12));

	// The leg's part of a command: out of the feed where the controller sends it, nothing where the loop follows.
	rammp::curb::WheelFeed Feed;
	for (int32 k = 0; k < 8; ++k)
	{
		// A leg walking aft at 20 cm/s, its link turning -0.05 rad per cm.
		Feed.measure(0.05f, RammsCurb::ToLib(FVector2D(-1.0 * k, 0.0)), k > 0 ? 1.0f : 0.0f, RammsCurb::ToLib(FVector2D(k > 0 ? -20.0 : 0.0, 0.0)));
		Feed.predict(RammsCurb::ToLib(FVector2D(-20.0, 0.0)));
	}
	const rammp::curb::WheelLegPart Sent = rammp::curb::wheel_leg_part(&Feed, 0, true, false);
	TestTrue(FString::Printf(TEXT("sent, the leg's rate and its link's turn are in the command (%.1f cm/s, %.2f rad/s)"), Sent.leg_x_rate, Sent.carrier_rate),
		FMath::IsNearlyEqual(Sent.leg_x_rate, -20.0f, 0.01f) && FMath::IsNearlyEqual(Sent.carrier_rate, 1.0f, 0.01f));
	const rammp::curb::WheelLegPart NoCarrier = rammp::curb::wheel_leg_part(&Feed, 0, false, false);
	TestTrue(TEXT("...the link's turn only where the carrier term is on"), FMath::IsNearlyEqual(NoCarrier.leg_x_rate, -20.0f, 0.01f) && NoCarrier.carrier_rate == 0.0f);
	const rammp::curb::WheelLegPart Followed = rammp::curb::wheel_leg_part(&Feed, 0, true, true);
	TestTrue(TEXT("followed, the command carries nothing for the leg: sent as well it would be counted twice"), Followed.leg_x_rate == 0.0f && Followed.carrier_rate == 0.0f);
	const rammp::curb::WheelLegPart None = rammp::curb::wheel_leg_part(nullptr, 1, true, false);
	TestTrue(TEXT("no feed, nothing"), None.leg_x_rate == 0.0f && None.carrier_rate == 0.0f);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbWheelFollowWalk, "Ramms.Curb.WheelFollow.Walk", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbWheelFollowWalk::RunTest(const FString& Parameters)
{
	using namespace RammsCurbWheelFollowTests;
	// Level ground, 30 cm/s; the two legs walk at different times, and one shakes for a while as a leg does under a
	// load that rocks. The controller ticks 16 and 30 times a second.
	for (const double Tick : { 0.0625, 1.0 / 30.0 })
	{
		double Yaw[3] = { 0.0, 0.0, 0.0 }, Apart[3] = { 0.0, 0.0, 0.0 };
		for (int32 Case = 0; Case < 3; ++Case)
		{
			// 0: the leg's part sent once a tick; 1: the loops follow their legs; 2: asked to, on a backend that cannot.
			FWalkerRig Rig;
			if (!TestTrue(TEXT("the rig stands"), Rig.IsReady()))
			{
				return false;
			}
			Rig.Robot->ShakeM[1] = -0.004;
			Rig.Robot->ShakeFrom = 1.8;
			Rig.Robot->ShakeTo = 2.55;
			Rig.Robot->bCanFollow = Case != 2;
			Rig.Run(Tick, 0.30, /*bFollow=*/Case != 0);
			Yaw[Case] = Rig.MostYawDeg;
			Apart[Case] = Rig.MostApartN;
			TestTrue(FString::Printf(TEXT("%.0f ticks/s, case %d: the legs made their walk (%.1f and %.1f cm at the end, the robot %.2f m on)"), 1.0 / Tick, Case, 100.0 * Rig.Robot->Leg[0],
						 100.0 * Rig.Robot->Leg[1], Rig.Robot->Travel),
				FMath::Abs(Rig.Robot->Leg[0]) < 0.005 && FMath::Abs(Rig.Robot->Leg[1]) < 0.005 && Rig.Robot->Travel > 1.2);
		}
		AddInfo(FString::Printf(TEXT("%.0f ticks/s: heading moved %.2f deg sent, %.3f followed, %.2f on a backend that cannot follow; the two tyres pushed %.0f / %.1f / %.0f N apart"), 1.0 / Tick, Yaw[0],
			Yaw[1], Yaw[2], Apart[0], Apart[1], Apart[2]));
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: told once a tick, the wheels push the ground as their legs start, stop and shake (%.0f N apart) and the robot turns (%.2f deg)"), 1.0 / Tick,
					 Apart[0], Yaw[0]),
			Apart[0] > 150.0 && Yaw[0] > 0.5);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: following their legs they do not (%.1f N apart, %.3f deg)"), 1.0 / Tick, Apart[1], Yaw[1]), Apart[1] < 0.35 * Apart[0] && Yaw[1] < 0.15 * Yaw[0]);
		TestTrue(FString::Printf(TEXT("%.0f ticks/s: a backend that cannot follow is commanded as before (%.4f deg against %.4f)"), 1.0 / Tick, Yaw[2], Yaw[0]),
			FMath::IsNearlyEqual(Yaw[2], Yaw[0], 1e-9) && FMath::IsNearlyEqual(Apart[2], Apart[0], 1e-6));
	}
	// Legs that stay where they are: following changes nothing.
	{
		double Yaw[2] = { 0.0, 0.0 }, Travel[2] = { 0.0, 0.0 };
		for (int32 Case = 0; Case < 2; ++Case)
		{
			FWalkerRig Rig;
			Rig.Run(0.0625, 0.30, Case == 1, 0, /*bWalk=*/false, 3.0);
			Yaw[Case] = Rig.MostYawDeg;
			Travel[Case] = Rig.Robot->Travel;
		}
		TestTrue(FString::Printf(TEXT("legs at rest: the robot goes the same way either way (%.6f m against %.6f)"), Travel[0], Travel[1]),
			FMath::IsNearlyEqual(Travel[0], Travel[1], 1e-9) && Yaw[0] < 1e-6 && Yaw[1] < 1e-6);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbWheelFollowBase, "Ramms.Curb.WheelFollow.Base", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbWheelFollowBase::RunTest(const FString& Parameters)
{
	using namespace RammsCurbWheelFollowTests;
	FWalkerRig Rig;
	if (!TestTrue(TEXT("the rig stands"), Rig.IsReady()))
	{
		return false;
	}
	URammsRobotBaseComponent* Base = Rig.Base;
	FWalker&				  R = *Rig.Robot;
	const float				  RollCm = static_cast<float>(100.0 * R.Radius);
	TestTrue(TEXT("a wheel's motor on a backend that follows legs can be followed"), Base->CanFollowMotorLeg(LeftMotor));
	TestFalse(TEXT("no motor, none"), Base->CanFollowMotorLeg(NAME_None));
	TestFalse(TEXT("a motor the backend has no wheel for cannot"), Base->CanFollowMotorLeg(FrontMotor));
	TestFalse(TEXT("nor a position servo"), Base->CanFollowMotorLeg(ServoMotor));
	R.bCanFollow = false;
	TestFalse(TEXT("nor any on a backend that cannot follow"), Base->CanFollowMotorLeg(LeftMotor));
	R.bCanFollow = true;

	// Asked before any velocity command: nothing to follow with.
	Base->SetMotorVelocityLegFollow(LeftMotor, RollCm);
	Base->TickComponent(0.05f, LEVELTICK_All, nullptr);
	TestFalse(TEXT("on a motor under no velocity command, asking does nothing"), R.Loop[0].bOn);
	// With a command: handed down with the radius; the other wheel's loop is left as it is asked.
	Base->SetMotorVelocityCommand(LeftMotor, 2.0f);
	Base->SetMotorVelocityLegFollow(LeftMotor, RollCm);
	Base->SetMotorVelocityCommand(RightMotor, 2.0f);
	Base->TickComponent(0.05f, LEVELTICK_All, nullptr);
	TestTrue(TEXT("with one, the loop follows its leg on the radius given"), R.Loop[0].bOn && R.Loop[0].bFollowLeg && FMath::IsNearlyEqual(R.Loop[0].RollRadius, R.Radius, 1e-6));
	TestTrue(TEXT("...at the gains of its motor's row, within its range"), R.Loop[0].Kp == 12.0 && R.Loop[0].Ki == 40.0 && R.Loop[0].Lo == -40.0 && R.Loop[0].Hi == 40.0);
	TestTrue(TEXT("a wheel not asked to runs its loop on the joint's own rate"), R.Loop[1].bOn && !R.Loop[1].bFollowLeg);
	// Held without a new command: it goes on following.
	Base->TickComponent(0.05f, LEVELTICK_All, nullptr);
	TestTrue(TEXT("until the next command it goes on"), R.Loop[0].bFollowLeg);
	// The next command clears it, as it clears a torque fed forward.
	Base->SetMotorVelocityCommand(LeftMotor, 2.0f);
	Base->TickComponent(0.05f, LEVELTICK_All, nullptr);
	TestTrue(TEXT("the next command without it ends it"), R.Loop[0].bOn && !R.Loop[0].bFollowLeg);
	// Together with a torque fed forward.
	Base->SetMotorVelocityCommand(LeftMotor, 2.0f);
	Base->SetMotorVelocityFeedForward(LeftMotor, 7.0f);
	Base->SetMotorVelocityLegFollow(LeftMotor, RollCm);
	Base->TickComponent(0.05f, LEVELTICK_All, nullptr);
	TestTrue(TEXT("a torque fed forward goes down with it"), R.Loop[0].bFollowLeg && R.Loop[0].FeedForward == 7.0);
	// The integral is not started over by the asking.
	R.Loop[0].Integral = 3.0;
	Base->SetMotorVelocityCommand(LeftMotor, 2.0f);
	Base->SetMotorVelocityLegFollow(LeftMotor, RollCm);
	Base->TickComponent(0.05f, LEVELTICK_All, nullptr);
	TestTrue(TEXT("the loop's integral is kept from tick to tick"), R.Loop[0].Integral == 3.0);

	// The loop itself, on a wheel in the air (no load): asked to stand still while its leg is carried aft and its
	// link turns, the joint turns as the leg's motion asks and the tyre's rim stays still over the ground.
	R.Friction = 0.0;
	Base->SetMotorVelocityCommand(LeftMotor, 0.0f);
	Base->SetMotorVelocityLegFollow(LeftMotor, RollCm);
	Base->TickComponent(0.05f, LEVELTICK_All, nullptr);
	R.LegMaxAccel = 1000.0;
	R.LegCommand[0] = -1.0;
	R.LegMaxRate = 0.3;
	for (int32 s = 0; s < 800; ++s)
	{
		R.Step(0.001);
	}
	const double Rim = R.Spin[0] * R.Radius - R.HubRate[0];
	TestTrue(FString::Printf(TEXT("a wheel asked to stand over the ground rolls with its leg: its rim moves %.4f m/s over the ground (the hub %.2f), the joint at %.2f rad/s"), Rim, R.HubRate[0],
				 R.JointRate[0]),
		FMath::Abs(Rim) < 0.005 && FMath::IsNearlyEqual(R.HubRate[0], -0.3, 1e-6) && FMath::IsNearlyEqual(R.JointRate[0], -0.3 / R.Radius - R.LinkTurnPerM[0] * -0.3, 0.05));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbWheelFollowAcrossSlope, "Ramms.Curb.WheelFollow.AcrossSlope", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbWheelFollowAcrossSlope::RunTest(const FString& Parameters)
{
	using namespace RammsCurbWheelFollowTests;
	// The same walk on ground that falls 6 deg to the side. The wheels hold the robot sideways where they stand; as
	// they walk aft the centre of mass is left further ahead of them, more of the weight comes onto the support
	// ahead, and the slope's push there turns the robot about the wheels: a moment the two wheels must hold between
	// them, which grows with the walk. The loops follow their legs throughout.
	const double Fall = FMath::Tan(FMath::DegreesToRadians(6.0));
	double		 Yaw[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }, Held[6] = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
	for (int32 Case = 0; Case < 6; ++Case)
	{
		// 0: left to the loops; 1: fed forward from the mass; 2: from the mass, level ground; 3: from the loads, the
		// moment alone; 4: left to the loops, the legs told once a tick (not followed); 5: level ground, nothing fed.
		FWalkerRig Rig;
		if (!TestTrue(TEXT("the rig stands"), Rig.IsReady()))
		{
			return false;
		}
		Rig.Robot->CrossFall = Case == 2 || Case == 5 ? 0.0 : Fall;
		// (From rest on the slope the loops need a moment to find what the first stance asks: measured after it.)
		Rig.MeasureFrom = 0.9;
		Rig.Run(0.0625, 0.30, /*bFollow=*/Case != 4, /*GravityFeed=*/Case == 1 || Case == 2 ? 3 : (Case == 3 ? 2 : 0));
		Yaw[Case] = Rig.MostYawDeg;
		Held[Case] = Rig.MostApartN;
	}
	AddInfo(FString::Printf(TEXT("heading moved %.2f deg left to the loops, %.3f fed forward from the mass (%.3f from the loads), %.4f on level ground, %.2f not followed; the tyres %.0f / %.0f / "
								 "%.0f / %.1f / %.0f N apart at most"),
		Yaw[0], Yaw[1], Yaw[3], Yaw[2], Yaw[4], Held[0], Held[1], Held[3], Held[2], Held[4]));
	TestTrue(FString::Printf(TEXT("the wheels hold a turning moment that the walk makes (%.0f N apart)"), Held[1]), Held[1] > 60.0);
	TestTrue(FString::Printf(TEXT("left to the loops the heading goes as the wheels walk (%.2f deg)"), Yaw[0]), Yaw[0] > 0.4);
	TestTrue(FString::Printf(TEXT("fed forward from the mass it holds (%.3f deg)"), Yaw[1]), Yaw[1] < 0.2 * Yaw[0]);
	TestTrue(FString::Printf(TEXT("...and from the loads, in a robot that does not rock, as well (%.3f deg)"), Yaw[3]), Yaw[3] < 0.2 * Yaw[0]);
	TestTrue(FString::Printf(TEXT("level ground asks nothing: the same with the feed as without (%.6f against %.6f deg, %.3f against %.3f N apart)"), Yaw[2], Yaw[5], Held[2], Held[5]),
		Yaw[2] == Yaw[5] && Held[2] == Held[5]);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsCurbWheelFollowTurnForces, "Ramms.Curb.WheelFollow.TurnForces", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsCurbWheelFollowTurnForces::RunTest(const FString& Parameters)
{
	// A 200 kg robot across a 6 deg slope (the ground rises to +Y), its two straight-rolling wheels 60 cm apart,
	// its centre of mass 20 cm ahead of them (and 50 cm up, which turns nothing).
	const double	Fall = FMath::Tan(FMath::DegreesToRadians(6.0));
	const FVector	Ahead = FVector::ForwardVector;
	const FVector	Left(0.0, 30.0, 0.0), Right(0.0, -30.0, 0.0);
	const FVector	Points[2] = { Left, Right };
	const FVector	Held = 0.5 * (Left + Right);
	const double	Mass = 200.0;
	const FVector2D Gradient(0.0, Fall);
	TArray<double>	Forces;
	RammsDrive::GravityTurnForces(Points, Held, FVector(20.0, 0.0, 50.0), Mass, Gradient, Ahead, Forces);
	// The pull across the way: the weight times sin cos of the slope, towards -Y; 0.2 m ahead of where it is held.
	const double Pull = Mass * 9.81 * Fall / (1.0 + Fall * Fall);
	const double Moment = Pull * 0.2;
	TestTrue(FString::Printf(TEXT("two forces that sum to nothing (%+.1f, %+.1f N)"), Forces[0], Forces[1]), Forces.Num() == 2 && FMath::IsNearlyZero(Forces[0] + Forces[1], 1e-9));
	TestTrue(FString::Printf(TEXT("their moment is the pull's about the wheels: %.1f N apart over 0.6 m for %.1f N*m"), FMath::Abs(Forces[0] - Forces[1]), Moment),
		FMath::IsNearlyEqual(FMath::Abs(Forces[0]) * 0.6, Moment, 1e-6));
	// Which way: the pull at the centre of mass, ahead of the wheels, swings the robot's nose downhill (towards -Y);
	// the wheel on the downhill side pushes ahead and the uphill one back to hold it.
	TestTrue(TEXT("the downhill wheel pushes ahead, the uphill one back"), Forces[1] > 0.0 && Forces[0] < 0.0);
	// The centre of mass behind the wheels: the other way. Over them: nothing.
	TArray<double> Behind, Over, Level, Line, NoMass;
	RammsDrive::GravityTurnForces(Points, Held, FVector(-20.0, 0.0, 50.0), Mass, Gradient, Ahead, Behind);
	RammsDrive::GravityTurnForces(Points, Held, FVector(0.0, 7.0, 50.0), Mass, Gradient, Ahead, Over);
	RammsDrive::GravityTurnForces(Points, Held, FVector(20.0, 0.0, 50.0), Mass, FVector2D::ZeroVector, Ahead, Level);
	TestTrue(TEXT("behind the wheels it turns the other way, as hard"), FMath::IsNearlyEqual(Behind[0], -Forces[0], 1e-9) && FMath::IsNearlyEqual(Behind[1], -Forces[1], 1e-9));
	TestTrue(TEXT("over them (to either side) it turns nothing"), FMath::IsNearlyZero(Over[0], 1e-9) && FMath::IsNearlyZero(Over[1], 1e-9));
	TestTrue(TEXT("level ground asks nothing"), Level[0] == 0.0 && Level[1] == 0.0);
	// A slope along the way alone pulls through the wheels' line: no moment (the pull along the way is not this function's).
	TArray<double> Grade;
	RammsDrive::GravityTurnForces(Points, Held, FVector(20.0, 0.0, 50.0), Mass, FVector2D(Fall, 0.0), Ahead, Grade);
	TestTrue(TEXT("a grade along the way turns nothing"), FMath::IsNearlyZero(Grade[0], 1e-9) && FMath::IsNearlyZero(Grade[1], 1e-9));
	// The wheels walked aft under the robot: the same centre of mass is further ahead of them, the moment more.
	const FVector  Walked[2] = { Left + FVector(-15.0, 0.0, 0.0), Right + FVector(-15.0, 0.0, 0.0) };
	TArray<double> Aft;
	RammsDrive::GravityTurnForces(Walked, 0.5 * (Walked[0] + Walked[1]), FVector(20.0, 0.0, 50.0), Mass, Gradient, Ahead, Aft);
	TestTrue(FString::Printf(TEXT("walked 15 cm aft, the moment is 35 / 20 of it (%.1f against %.1f N)"), Aft[1], Forces[1]), FMath::IsNearlyEqual(Aft[1], Forces[1] * 35.0 / 20.0, 1e-6));
	// One walked, the other not: still nothing along the way, the same moment about where they hold (their middle).
	const FVector  Uneven[2] = { Left + FVector(-20.0, 0.0, 0.0), Right };
	TArray<double> Apart;
	RammsDrive::GravityTurnForces(Uneven, 0.5 * (Uneven[0] + Uneven[1]), FVector(20.0, 0.0, 50.0), Mass, Gradient, Ahead, Apart);
	TestTrue(TEXT("one wheel walked: the forces still sum to nothing"), FMath::IsNearlyZero(Apart[0] + Apart[1], 1e-9) && Apart[1] > 0.0);
	// Held off the two wheels' middle (nearer one of them): the forces still sum to nothing, and still give the pull's moment about that place.
	const FVector  Off(0.0, 10.0, 0.0);
	TArray<double> Aside;
	RammsDrive::GravityTurnForces(Points, Off, FVector(20.0, 0.0, 50.0), Mass, Gradient, Ahead, Aside);
	TestTrue(FString::Printf(TEXT("held off the wheels' middle: still nothing along the way (%+.2f, %+.2f N), the same moment"), Aside[0], Aside[1]),
		FMath::IsNearlyZero(Aside[0] + Aside[1], 1e-9) && FMath::IsNearlyEqual(Aside[1], Forces[1], 1e-6));
	// Wheels in one line along the way hold no moment; a single wheel, or no mass, nothing.
	const FVector InLine[2] = { FVector(0.0, 0.0, 0.0), FVector(40.0, 0.0, 0.0) };
	RammsDrive::GravityTurnForces(InLine, FVector(20.0, 0.0, 0.0), FVector(30.0, 0.0, 50.0), Mass, Gradient, Ahead, Line);
	RammsDrive::GravityTurnForces(Points, Held, FVector(20.0, 0.0, 50.0), 0.0, Gradient, Ahead, NoMass);
	TArray<double> One;
	RammsDrive::GravityTurnForces(MakeArrayView(Points, 1), Held, FVector(20.0, 0.0, 50.0), Mass, Gradient, Ahead, One);
	TestTrue(TEXT("wheels in one line, one wheel, no mass: nothing"), Line[0] == 0.0 && Line[1] == 0.0 && NoMass[0] == 0.0 && NoMass[1] == 0.0 && One.Num() == 1 && One[0] == 0.0);

	// The loads' own reckoning, the moment alone: the same robot with a third support ahead that holds nothing
	// sideways, the weight shared as the centre of mass stands between them (a robot at rest).
	const double					  Weight = Mass * 9.81;
	const double					  FrontAt = 50.0;
	const double					  FrontLoad = Weight * 20.0 / FrontAt / (1.0 + Fall * Fall); // (the surface bears the weight's part along its normal)
	const double					  WheelLoad = 0.5 * (Weight / (1.0 + Fall * Fall) - FrontLoad);
	TArray<RammsDrive::FSupportWheel> Wheels;
	for (int32 k = 0; k < 3; ++k)
	{
		RammsDrive::FSupportWheel& W = Wheels.AddDefaulted_GetRef();
		W.Point = k == 0 ? Left : (k == 1 ? Right : FVector(FrontAt, 0.0, 0.0));
		W.NormalForceN = (k < 2 ? WheelLoad : FrontLoad) * FMath::Sqrt(1.0 + Fall * Fall);
		W.Gradient = Gradient;
		W.bDriven = k < 2;
		W.bHoldsSideways = k < 2;
	}
	TArray<double> ByLoads, WithAlong;
	RammsDrive::GravityWheelForces(Wheels, Ahead, ByLoads, /*bAlong=*/false);
	TestTrue(FString::Printf(TEXT("at rest the loads give the same moment as the mass (%+.2f / %+.2f against %+.2f / %+.2f N)"), ByLoads[0], ByLoads[1], Forces[0], Forces[1]),
		FMath::IsNearlyEqual(ByLoads[0], Forces[0], 0.02 * FMath::Abs(Forces[0])) && FMath::IsNearlyEqual(ByLoads[1], Forces[1], 0.02 * FMath::Abs(Forces[1])) && ByLoads[2] == 0.0);
	// On a slope that falls ahead as well, the moment alone leaves the pull along the way out; with it, the two wheels take all of it.
	for (RammsDrive::FSupportWheel& W : Wheels)
	{
		W.Gradient = FVector2D(-Fall, Fall);
	}
	RammsDrive::GravityWheelForces(Wheels, Ahead, ByLoads, /*bAlong=*/false);
	RammsDrive::GravityWheelForces(Wheels, Ahead, WithAlong);
	TestTrue(FString::Printf(TEXT("the moment alone asks nothing along the way (%+.2f N in all); with the pull along it, %+.1f N"), ByLoads[0] + ByLoads[1], WithAlong[0] + WithAlong[1]),
		FMath::IsNearlyZero(ByLoads[0] + ByLoads[1], 1e-6) && WithAlong[0] + WithAlong[1] < -100.0);
	TestTrue(TEXT("...and the same difference between the two wheels either way"), FMath::IsNearlyEqual(ByLoads[1] - ByLoads[0], WithAlong[1] - WithAlong[0], 1e-6));
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
