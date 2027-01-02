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
//
// The plant does not hand the controller its own answer. What it reports is
// what a physics engine would: where each thing bears, how hard and on what
// surface. What pulls it along is summed from those surfaces' pushes, not read
// off a slope; its loads are a rigid chassis on supports that give a little
// (so with supports either side of the drive wheels they are shared by
// stiffness, which no closed form of the controller's knows), and the rest of
// the robot can leave the ground. Driven straight over a profile (HeightAt),
// each support stands on its own piece of ground: a step, the foot of a ramp.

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
	constexpr double PlantGravity = 9.81;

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
		/** Its wheels' joints are simulated, so a torque can hold them (false: as a backend that only applies
		 *  a torque to a body, where the drive parks on the brakes instead). */
		bool bSimulatesJoints = true;
		/** It says what an engaged brake holds. */
		bool bReportsBrakeLoad = true;
		/** It keeps a robot's stop itself (IRammsActuationBackend::SetMotorStops); false: as a backend that cannot,
		 *  where the robot base carries the stop out with the calls it has. */
		bool bKeepsStops = true;
		// --- a stop in force (SetMotorStops): a motor switched off, a stop brake closed and what it holds ---
		bool   bStopOff[2] = { false, false };
		bool   bStopBrake[2] = { false, false };
		double StopBrakeTorque[2] = { 0.0, 0.0 };
		/** Counted: SetMotorStops calls, and commands refused because a stop had the motor. */
		int32 StopCalls = 0;
		int32 RefusedWhileStopped = 0;

		// --- the ground: a plane rising Slope along the world's X, or a profile of it along X ---
		double					  Slope = 0.0;
		TFunction<double(double)> SlopeAt;
		bool					  bAirborne[2] = { false, false };
		// --- or ground that is not one plane, driven straight over (heading 0): its height (m) and its
		// rise (rad) at a distance along the world's X. The drive wheels stand on it at Up, the rest of the
		// robot SupportBehind behind them, and a sprung front support FrontAhead ahead (0: none). ---
		TFunction<double(double)> HeightAt;
		TFunction<double(double)> GradeAt;
		double					  FrontAhead = 0.0;
		/** How stiffly the drive wheels and the rear support stand, and the front one (N/m), and how far the
		 *  front one's spring is pressed on level ground (m). */
		double Stiffness = 3.0e5;
		double FrontStiffness = 5.0e3;
		double FrontPreload = 0.03;
		/** What the last step found: the loads behind and ahead of the drive wheels (N), the rise of the
		 *  ground under each (rad), the chassis' pitch (rad), and the steps the rest of the robot bore nothing. */
		double RearLoad = 0.0;
		double FrontLoad = 0.0;
		double DriveGrade = 0.0;
		double RearGrade = 0.0;
		double FrontGrade = 0.0;
		double ChassisPitch = 0.0;
		double PullAheadNow = 0.0;
		int32  RearLiftedSteps = 0;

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

		double SlopeNow() const { return HeightAt ? (GradeAt ? GradeAt(Up) : 0.0) : (SlopeAt ? SlopeAt(Up) : Slope); }

		/** Over a profile: the loads of a rigid chassis on supports that give a little, each on its own
		 *  piece of ground; a support the ground does not reach bears nothing. Returns the drive wheels' load. */
		double ProfileLoads(double Weight)
		{
			const double Hd = HeightAt(Up), Hr = HeightAt(Up - SupportBehind);
			DriveGrade = GradeAt ? GradeAt(Up) : 0.0;
			RearGrade = GradeAt ? GradeAt(Up - SupportBehind) : 0.0;
			ChassisPitch = FMath::Asin(FMath::Clamp((Hd - Hr) / SupportBehind, -0.5, 0.5));
			// The centre of mass over the drive wheels' line with the chassis pitched, and the moment the loads hold
			// about that line: the weight's, less the drive force's at the centre of mass's height.
			const double C = CentreAhead * FMath::Cos(ChassisPitch) - CentreHeight * FMath::Sin(ChassisPitch);
			const double H = CentreHeight * FMath::Cos(ChassisPitch) + CentreAhead * FMath::Sin(ChassisPitch);
			const double Lr = SupportBehind * FMath::Cos(ChassisPitch);
			const double Moment = Weight * C - H * DriveForceLagged;
			double		 Nr = -Moment / Lr, Nf = 0.0;
			FrontGrade = 0.0;
			if (FrontAhead > 0.0)
			{
				FrontGrade = GradeAt ? GradeAt(Up + FrontAhead) : 0.0;
				const double Lf = FrontAhead * FMath::Cos(ChassisPitch);
				const double Q = Lf / Lr;
				// How far the front support's ground stands above the line of the other two, and its spring's own press.
				const double E = HeightAt(Up + FrontAhead) - (Hd + (Hd - Hr) * FrontAhead / SupportBehind) + FrontPreload;
				// Each support's give is its load over its stiffness, and the three lie on one line:
				//   Nf / kf = (Nd / k) (1 + Q) - (Nr / k) Q + E, with Nr + Nd + Nf = Weight and Lf Nf - Lr Nr = Moment.
				const double B = -Moment / Lr;
				Nf = (Weight * (1.0 + Q) / Stiffness - B * (1.0 + 2.0 * Q) / Stiffness + E)
					/ (1.0 / FrontStiffness + (1.0 + Q) / Stiffness + Q * (1.0 + 2.0 * Q) / Stiffness);
				Nf = FMath::Clamp(Nf, 0.0, Weight);
				Nr = (Lf * Nf - Moment) / Lr;
				if (Nr < 0.0)
				{
					// The rear off the ground: the drive wheels and the front alone.
					Nr = 0.0;
					Nf = FMath::Clamp(Moment / Lf, 0.0, Weight);
				}
			}
			Nr = FMath::Clamp(Nr, 0.0, Weight - Nf);
			RearLoad = Nr;
			FrontLoad = Nf;
			return Weight - Nr - Nf;
		}

		/** One physics step. */
		void Step(double Dt)
		{
			const double Theta = SlopeNow();
			const double Weight = Mass * PlantGravity;
			const double Normal = Weight * FMath::Cos(Theta);
			// Gravity along the ground: ahead, and to the right.
			double PullAhead = -Weight * FMath::Sin(Theta) * FMath::Cos(Heading);
			double PullRight = Weight * FMath::Sin(Theta) * FMath::Sin(Heading);
			// The loads: the weight moves along the robot with the force the drive wheels put on the
			// ground (lagged), and across it with gravity's pull to one side.
			DriveForceLagged += (TyreForce[0] + TyreForce[1] - DriveForceLagged) * FMath::Min(1.0, Dt / LoadLagSeconds);
			double OnDrive = 0.0;
			if (HeightAt)
			{
				// Each support on its own ground: what pulls the robot along the drive wheels' ground is gravity's
				// part along it and the part along it of the other grounds' push on what stands on them.
				OnDrive = ProfileLoads(Weight);
				PullAhead = -Weight * FMath::Sin(DriveGrade) + RearLoad * FMath::Sin(DriveGrade - RearGrade) + FrontLoad * FMath::Sin(DriveGrade - FrontGrade);
				PullRight = 0.0;
			}
			else
			{
				OnDrive = FMath::Clamp(((CentreAhead + SupportBehind) * Normal - CentreHeight * DriveForceLagged) / SupportBehind, 0.0, Normal);
				RearLoad = Normal - OnDrive;
				FrontLoad = 0.0;
			}
			PullAheadNow = PullAhead;
			RearLiftedSteps += (RearLoad <= 0.0 && FrontLoad <= 0.0) ? 1 : 0;
			const double RightShare = FMath::Clamp(0.5 + PullRight * CentreHeight / (Track * FMath::Max(OnDrive, 1.0)), 0.05, 0.95);
			Load[0] = bAirborne[0] ? 0.0 : OnDrive * (1.0 - RightShare);
			Load[1] = bAirborne[1] ? 0.0 : OnDrive * RightShare;
			// The motors: a loop at the physics rate where one was set, else the command.
			for (int32 i = 0; i < 2; ++i)
			{
				FLoop& L = Loop[i];
				double T = Command[i];
				if (bStopOff[i])
				{
					// Switched off by a stop: no loop, no command, no torque.
					Torque[i] = 0.0;
					continue;
				}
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
					if (L.Since > 0.5)
					{
						Target = 0.0; // a command not renewed for half a second: brought to rest, as a backend does
					}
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
					RateNew[i] = RateFree[i] + Dt * (((bBraked[i] || bStopBrake[i]) ? Brake[i] : 0.0) - Radius * Force[i]) / WheelInertia;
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
					if (bBraked[i] || bStopBrake[i])
					{
						// (A stop's brake is a request of its own: with a controller's too, the larger holds.)
						const double Holds = bStopBrake[i] ? FMath::Max(bBraked[i] ? BrakeTorque : 0.0, StopBrakeTorque[i]) : BrakeTorque;
						Apply();
						Brake[i] = FMath::Clamp(Brake[i] - WheelInertia * RateNew[i] / Dt, -Holds, Holds);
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
		FVector AxleOnGround() const
		{
			return HeightAt ? 100.0 * FVector(Up, Across, HeightAt(Up)) : 100.0 * (Up * UpSlope() + Across * FVector::RightVector);
		}
		FVector WheelOnGround(int32 i) const { return AxleOnGround() + (i == 0 ? -1.0 : 1.0) * 50.0 * Track * Right(); }
		/** The chassis' own ahead and up (over a profile it lies on its supports, not on the drive wheels' ground). */
		FVector ChassisAhead() const { return HeightAt ? FVector(FMath::Cos(ChassisPitch), 0.0, FMath::Sin(ChassisPitch)) : Ahead(); }
		FVector ChassisUp() const { return HeightAt ? FVector(-FMath::Sin(ChassisPitch), 0.0, FMath::Cos(ChassisPitch)) : NormalDir(); }
		/** The normal of ground rising Grade (rad) along the world's X. */
		static FVector GroundNormal(double Grade) { return FVector(-FMath::Sin(Grade), 0.0, FMath::Cos(Grade)); }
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
			if (i != INDEX_NONE && Robot->bStopOff[i])
			{
				++Robot->RefusedWhileStopped;
				return;
			}
			if (i != INDEX_NONE)
			{
				Robot->Loop[i].bOn = false;
				Robot->Command[i] = Value;
			}
		}
		virtual bool SetMotorStops(const FRammsStopRequest& Request, TArray<float>* OutHeldAt) override
		{
			if (OutHeldAt)
			{
				OutHeldAt->Init(NAN, Request.Motors.Num());
			}
			if (!Robot->bKeepsStops)
			{
				return false;
			}
			++Robot->StopCalls;
			for (int32 i = 0; i < 2; ++i)
			{
				Robot->bStopOff[i] = Robot->bStopBrake[i] = false;
			}
			for (const FRammsMotorStop& Entry : Request.Motors)
			{
				const int32 i = Index(Entry.MotorId);
				if (i == INDEX_NONE)
				{
					continue;
				}
				Robot->bStopOff[i] = Entry.Stop == ERammsMotorStop::Off;
				Robot->bStopBrake[i] = Entry.bBrake;
				// (0: as SetMotorBrake rates the motor -- here the robot's own brake figure.)
				Robot->StopBrakeTorque[i] = Entry.BrakeTorque > 0.0f ? Entry.BrakeTorque : Robot->BrakeTorque;
				if (Robot->bStopOff[i])
				{
					Robot->Loop[i] = FSlopeRobot::FLoop();
					Robot->Command[i] = 0.0;
				}
			}
			return true;
		}
		virtual bool GetMotorStopState(FName MotorId, FRammsMotorStopState& Out) const override
		{
			const int32 i = Index(MotorId);
			if (i == INDEX_NONE || !(Robot->bStopOff[i] || Robot->bStopBrake[i]))
			{
				return false;
			}
			Out.bInForce = true;
			Out.BrakeLoad = static_cast<float>(Robot->BrakeLoad[i]);
			return true;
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
			if (i != INDEX_NONE && Robot->bStopOff[i])
			{
				++Robot->RefusedWhileStopped;
				return false;
			}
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
			if (i == INDEX_NONE || !Robot->bBraked[i] || !Robot->bReportsBrakeLoad)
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
			Out.CentreOfMass = Robot->AxleOnGround() + 100.0 * (Robot->CentreAhead * Robot->ChassisAhead() + Robot->CentreHeight * Robot->ChassisUp());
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
					// (Over a profile: the ground the last step's loads were worked out on.)
					W.Normal = Robot->HeightAt ? FSlopeRobot::GroundNormal(Robot->DriveGrade) : Robot->NormalDir();
				}
			}
			// The rest of the robot, each support where it bears and on the ground it bears on.
			const auto Other = [&](double Load, double Ahead, double Grade) {
				if (Load > 0.0)
				{
					FRammsWheelGround& W = Out.Others.AddDefaulted_GetRef();
					W.bBearing = true;
					W.NormalForceN = static_cast<float>(Load);
					W.Point = Robot->AxleOnGround() + 100.0 * Ahead * Robot->ChassisAhead();
					if (Robot->HeightAt)
					{
						W.Point.Z = 100.0 * Robot->HeightAt(Robot->Up + Ahead);
					}
					W.Normal = Robot->HeightAt ? FSlopeRobot::GroundNormal(Grade) : Robot->NormalDir();
				}
			};
			Other(Robot->RearLoad, -Robot->SupportBehind, Robot->RearGrade);
			Other(Robot->FrontLoad, Robot->FrontAhead, Robot->FrontGrade);
			return true;
		}
		virtual bool SimulatesMotorJoint(FName) const override { return Robot->bSimulatesJoints; }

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

	/** The emergency-stop brake figure the next rig's motor rows are authored with (0: the rows' own brake torque). */
	float EStopBrakeTorqueForRig = 0.0f;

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
				if (EStopBrakeTorqueForRig > 0.0f)
				{
					Spec.EStopBrakeTorque = EStopBrakeTorqueForRig;
				}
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
			Robot->RearLiftedSteps = 0;
		}

		/** Called in every frame between the drive's tick and the physics over it, where set: what the tick put
		 *  on the wheels, before the physics has answered it. */
		TFunction<void()> AfterTick;
		/** The robot base ticked each frame too, after the drive (the stops' tests: its tick keeps a stop). */
		bool bTickBase = false;
		/** Called after every physics step of a frame, where set. */
		TFunction<void()> AfterPhysicsStep;

		/** One frame: the drive's tick with the stick at Stick (X turn, Y ahead), then the physics over it. */
		void Frame(double Dt, const FVector2D& Stick)
		{
			Drive->SetDriveInput(Stick);
			Drive->TickComponent(static_cast<float>(Dt), LEVELTICK_All, nullptr);
			if (bTickBase)
			{
				// (After its controllers, as on a robot: the base's own tick, which keeps a stop.)
				Base->TickComponent(static_cast<float>(Dt), LEVELTICK_All, nullptr);
			}
			if (AfterTick)
			{
				AfterTick();
			}
			double AtLimit[2] = { 0.0, 0.0 };
			bool   bAny = false;
			for (int32 Steps = FMath::Max(1, FMath::RoundToInt32(Dt / PhysicsStep)), k = 0; k < Steps; ++k)
			{
				Robot->Step(Dt / Steps);
				if (AfterPhysicsStep)
				{
					AfterPhysicsStep();
				}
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
		/** Physics steps the rest of the robot bore nothing (it stood on its drive wheels alone). */
		int32 RearLifted = 0;
	};

	/** A console variable set for a scope. */
	struct FScopedFloatVariable
	{
		IConsoleVariable* Variable = nullptr;
		float			  Was = 0.0f;
		FScopedFloatVariable(const TCHAR* Name, float Value)
			: Variable(IConsoleManager::Get().FindConsoleVariable(Name))
		{
			if (Variable)
			{
				Was = Variable->GetFloat();
				Variable->Set(Value, ECVF_SetByCode);
			}
		}
		~FScopedFloatVariable()
		{
			if (Variable)
			{
				Variable->Set(Was, ECVF_SetByCode);
			}
		}
	};

	/** Drive at Stick (ahead positive) for three seconds on level ground, let go, and watch the stop. Jitter:
	 *  the frames alternate between FrameDt (1 + Jitter) and FrameDt (1 - Jitter) long (0: all alike).
	 *  BlindFrames: how many of the stop's first frames the backend gives no ground reading on. */
	FSlopeStop StopFrom(int32 Fixes, double Stick, double FrameDt, bool bPhysicsRateLoops = true, double Jitter = 0.0, int32 BlindFrames = 0)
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
			// (BlindFrames: the backend has no ground reading for the stop's first frames.)
			Rig.Robot->bReportsGround = k >= BlindFrames;
			Rig.Frame(FrameDt * (1.0 + ((k % 2) == 0 ? Jitter : -Jitter)), FVector2D::ZeroVector);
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
		Out.RearLifted = Rig.Robot->RearLiftedSteps;
		return Out;
	}
} // namespace RammsDrivePlantTests

using namespace RammsDrivePlantTests;

namespace RammsDrivePlantTests
{
	/** A made-up reading of the made-up robot standing still, heading along the world's X: its drive wheels at
	 *  the origin's height on ground whose normal is DriveNormal, RearLoad (N) on a support 45 cm behind them and
	 *  FrontLoad (N) on one 40 cm ahead (each left out at 0), all on ground with that normal until a test says
	 *  otherwise; the drive wheels bear the rest of the weight. */
	FRammsGroundSupport MakeStanding(const FVector& DriveNormal, double RearLoad, double FrontLoad)
	{
		const FSlopeRobot	Robot;
		FRammsGroundSupport S;
		S.MassKg = static_cast<float>(Robot.Mass);
		const FVector Ahead = FVector::CrossProduct(FVector::RightVector, DriveNormal).GetSafeNormal();
		S.CentreOfMass = 100.0 * (Robot.CentreAhead * Ahead + Robot.CentreHeight * DriveNormal);
		const double OnDrive = Robot.Mass * PlantGravity * FVector::DotProduct(DriveNormal, FVector::UpVector) - RearLoad - FrontLoad;
		for (int32 i = 0; i < 2; ++i)
		{
			FRammsWheelGround& W = S.Wheels.AddDefaulted_GetRef();
			W.bBearing = true;
			W.NormalForceN = static_cast<float>(0.5 * OnDrive);
			W.Point = (i == 0 ? -1.0 : 1.0) * 50.0 * Robot.Track * FVector::RightVector;
			W.Friction = static_cast<float>(Robot.Friction);
			W.Normal = DriveNormal;
		}
		const auto Other = [&](double Load, double AheadCm) {
			if (Load > 0.0)
			{
				FRammsWheelGround& W = S.Others.AddDefaulted_GetRef();
				W.bBearing = true;
				W.NormalForceN = static_cast<float>(Load);
				W.Point = AheadCm * Ahead;
				W.Normal = DriveNormal;
			}
		};
		Other(RearLoad, -100.0 * Robot.SupportBehind);
		Other(FrontLoad, 40.0);
		return S;
	}
} // namespace RammsDrivePlantTests

// --- the gravity loads, on made-up numbers ----------------------------------------

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDriveGravityLoads, "Ramms.Drive.Gravity.Loads", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDriveGravityLoads::RunTest(const FString& Parameters)
{
	FSlopeRobot Robot;
	const auto	Ground = [](FSlopeRobot& R) {
		 TSharedRef<FSlopeRobot> Shared = MakeShared<FSlopeRobot>(R);
		 Shared->Load[0] = Shared->Load[1] = 0.5 * (Shared->CentreAhead + Shared->SupportBehind) / Shared->SupportBehind * Shared->Mass * PlantGravity * FMath::Cos(Shared->Slope);
		 Shared->RearLoad = Shared->Mass * PlantGravity * FMath::Cos(Shared->Slope) - Shared->Load[0] - Shared->Load[1];
		 FSlopeRobotBackend	 Reader(Shared);
		 FRammsGroundSupport Support;
		 const FName		 Wheels[] = { LeftMotor, RightMotor };
		 Reader.GetGroundSupport(Wheels, 0.1f, Support);
		 return RammsDrive::ReduceGround(Support);
	};
	const double Radius = 100.0 * Robot.Radius;
	const double Weight = Robot.Mass * PlantGravity;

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
	// Not known: a drive wheel off the ground, no backend reading, no surface given for the drive wheels.
	{
		FRammsGroundSupport Support;
		TestFalse(TEXT("no reading is not a ground"), RammsDrive::ReduceGround(Support).bValid);
		TestTrue(TEXT("and asks nothing"), RammsDrive::GravityWheelTorques(RammsDrive::ReduceGround(Support), Radius).IsZero());
		FRammsGroundSupport Standing = MakeStanding(FVector::UpVector, 700.0, 0.0);
		TestTrue(TEXT("standing on level ground is known"), RammsDrive::ReduceGround(Standing).bValid);
		Standing.Wheels[1].bBearing = false;
		TestFalse(TEXT("a drive wheel off the ground: not known"), RammsDrive::ReduceGround(Standing).bValid);
		Standing = MakeStanding(FVector::UpVector, 700.0, 0.0);
		Standing.Wheels[0].Normal = Standing.Wheels[1].Normal = FVector::ZeroVector;
		TestFalse(TEXT("no surface given for the drive wheels: not known"), RammsDrive::ReduceGround(Standing).bValid);
		// The rest of the robot off the ground for a moment (rocked onto its drive wheels): what gravity asks of
		// the two wheels is the same, and still known.
		Standing = MakeStanding(FSlopeRobot::GroundNormal(FMath::DegreesToRadians(6.0)), 700.0, 0.0);
		const FVector2D With = RammsDrive::GravityWheelTorques(RammsDrive::ReduceGround(Standing), Radius);
		Standing.Others.Reset();
		const RammsDrive::FDriveGround Alone = RammsDrive::ReduceGround(Standing);
		const FVector2D				   Without = RammsDrive::GravityWheelTorques(Alone, Radius);
		TestTrue(TEXT("on its drive wheels alone the ground is still known"), Alone.bValid);
		TestTrue(*FString::Printf(TEXT("and asks the same of them (%.2f against %.2f N.m)"), Without.X, With.X), FMath::IsNearlyEqual(Without.X, With.X, 1e-6) && With.X > 5.0);
	}
	// Ground that is not one plane. Nothing is fitted through the points the robot bears on: each thing that
	// bears is on its own surface.
	{
		const double Sin5 = FMath::Sin(FMath::DegreesToRadians(5.0));
		// A level step: the drive wheels a hand's breadth higher than the rest (a kerb's top, a threshold), every
		// surface level. Nothing pulls the robot, whatever the heights.
		for (const double StepCm : { 2.5, 5.0, 7.6, -5.0 })
		{
			FRammsGroundSupport Step = MakeStanding(FVector::UpVector, 400.0, 300.0);
			Step.Wheels[0].Point.Z = Step.Wheels[1].Point.Z = StepCm;
			Step.CentreOfMass.Z += StepCm;
			const RammsDrive::FDriveGround G = RammsDrive::ReduceGround(Step);
			const FVector2D				   T = RammsDrive::GravityWheelTorques(G, Radius);
			TestTrue(*FString::Printf(TEXT("a level step of %.1f cm asks nothing of the wheels (%.3f, %.3f N.m; read as %.2f deg)"), StepCm, T.X, T.Y, G.GradeDeg),
				G.bValid && FMath::Abs(T.X) < 1e-6 && FMath::Abs(T.Y) < 1e-6 && FMath::Abs(G.GradeDeg) < 1e-6);
		}
		// The front supports on the foot of a 5 deg ramp, the drive wheels and the rear still on the flat: the
		// ramp pushes back on what stands on it, by its load times the ramp's sine, and that is all the wheels
		// hold -- the same sign and in proportion however the load is shared between front and rear, and never
		// "not known".
		double Last = 0.0;
		for (const double FrontShare : { 0.0, 0.5, 0.6, 0.65, 0.7, 0.8, 1.0 })
		{
			FRammsGroundSupport Foot = MakeStanding(FVector::UpVector, 700.0 * (1.0 - FrontShare), 700.0 * FrontShare);
			if (FrontShare > 0.0)
			{
				Foot.Others.Last().Normal = FSlopeRobot::GroundNormal(FMath::DegreesToRadians(5.0));
				Foot.Others.Last().Point.Z = 1.5;
			}
			const RammsDrive::FDriveGround G = RammsDrive::ReduceGround(Foot);
			const FVector2D				   T = RammsDrive::GravityWheelTorques(G, Radius);
			const double				   Expected = 0.5 * 700.0 * FrontShare * Sin5 * Robot.Radius;
			TestTrue(*FString::Printf(TEXT("fronts on a ramp's foot with %.0f %% of the rest's load: each wheel holds the ramp's push on them (%.2f against %.2f N.m)"),
						 100.0 * FrontShare, T.X, Expected),
				G.bValid && FMath::IsNearlyEqual(T.X, Expected, 1e-3) && FMath::IsNearlyEqual(T.Y, Expected, 1e-3) && T.X >= Last - 1e-9);
			TestTrue(TEXT("and the ground under the drive wheels reads level"), FMath::Abs(G.GradeDeg) < 1e-6);
			Last = T.X;
		}
		// Supports ahead of and behind the drive wheels on ONE plane: the plane's pull and no more, however the
		// load is shared.
		{
			const FVector			  Plane = FSlopeRobot::GroundNormal(FMath::DegreesToRadians(5.0));
			const FRammsGroundSupport Rear = MakeStanding(Plane, 700.0, 0.0);
			const FRammsGroundSupport Both = MakeStanding(Plane, 300.0, 400.0);
			const FVector2D			  A = RammsDrive::GravityWheelTorques(RammsDrive::ReduceGround(Rear), Radius);
			const FVector2D			  B = RammsDrive::GravityWheelTorques(RammsDrive::ReduceGround(Both), Radius);
			const double			  Each = 0.5 * Weight * Sin5 * Robot.Radius;
			TestTrue(*FString::Printf(TEXT("straddling one plane asks the plane's pull (%.2f, %.2f against %.2f N.m)"), A.X, B.X, Each),
				FMath::IsNearlyEqual(A.X, Each, 1e-3) && FMath::IsNearlyEqual(B.X, Each, 1e-3) && FMath::IsNearlyEqual(B.Y, Each, 1e-3));
		}
		// A twist: the left drive wheel on ground that climbs 2 deg, the right on ground that falls 2 deg, the
		// rest on the flat. Each wheel holds its own ground's push: the left forward, the right back.
		{
			FRammsGroundSupport Twist = MakeStanding(FVector::UpVector, 700.0, 0.0);
			Twist.Wheels[0].Normal = FSlopeRobot::GroundNormal(FMath::DegreesToRadians(2.0));
			Twist.Wheels[1].Normal = FSlopeRobot::GroundNormal(FMath::DegreesToRadians(-2.0));
			const RammsDrive::FDriveGround G = RammsDrive::ReduceGround(Twist);
			const FVector2D				   T = RammsDrive::GravityWheelTorques(G, Radius);
			const double				   Each = Twist.Wheels[0].NormalForceN * FMath::Sin(FMath::DegreesToRadians(2.0)) * Robot.Radius;
			TestTrue(*FString::Printf(TEXT("on a twist each wheel holds its own ground (%.2f, %.2f against +-%.2f N.m)"), T.X, T.Y, Each),
				G.bValid && FMath::IsNearlyEqual(T.X, Each, 1e-3) && FMath::IsNearlyEqual(T.Y, -Each, 1e-3));
		}
		// Something that bears against an edge or a face (a caster against a kerb, the chassis on a lip): it is
		// pushed back as hard as the drive pushes it on, and that is not gravity's to hold.
		{
			FRammsGroundSupport Edge = MakeStanding(FVector::UpVector, 400.0, 300.0);
			Edge.Others.Last().Normal = FSlopeRobot::GroundNormal(FMath::DegreesToRadians(45.0));
			const RammsDrive::FDriveGround G = RammsDrive::ReduceGround(Edge);
			const FVector2D				   T = RammsDrive::GravityWheelTorques(G, Radius);
			TestTrue(*FString::Printf(TEXT("a support against an edge is not fed forward (%.3f N.m)"), T.X), G.bValid && FMath::Abs(T.X) < 1e-6 && FMath::Abs(T.Y) < 1e-6);
			TestTrue(TEXT("though it still bears ahead of the drive wheels"), FMath::IsNearlyEqual(G.OtherAheadN, 300.0, 1e-3) && FMath::IsNearlyEqual(G.OtherBehindN, 400.0, 1e-3));
		}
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
	G.NormalWeightN = 180.0 * PlantGravity;
	G.CentreAheadM = -0.10;
	G.CentreHeightM = 0.50;
	G.SupportBehindM = 0.45;
	G.OtherBehindM = 0.45;
	G.OtherBehindN = (0.10 / 0.45) * G.NormalWeightN;
	G.Friction = 0.9;
	G.LeftLoadN = G.RightLoadN = 0.5 * (0.35 / 0.45) * G.NormalWeightN;
	const double Back = RammsDrive::GripBrakingDecel(G, -1.0);
	const double Ahead = RammsDrive::GripBrakingDecel(G, 1.0);
	// By hand: N(F) = (0.35 W - 0.5 F) / 0.45; |F| <= 0.72 N.
	const double Mu = 0.8 * 0.9;
	const double ByHand = Mu * (0.35 / 0.45) * G.NormalWeightN / (1.0 + Mu * 0.5 / 0.45) / 180.0 * 100.0;
	TestTrue(*FString::Printf(TEXT("from reverse the tyres hold %.0f cm/s^2 (by hand %.0f)"), Back, ByHand), FMath::IsNearlyEqual(Back, ByHand, 0.5));
	TestTrue(TEXT("under a g of grip either way is no surprise"), Back < Mu * PlantGravity * 100.0);
	// From ahead the weight comes onto the drive wheels, off the support behind: that support bears nothing once
	// the braking force's moment at the centre of mass's height is the weight's about the drive wheels' line
	// (0.5 F = 0.10 W), and the braking is kept to a share of that. The tyres would hold far more.
	const double PitchByHand = RammsDrive::BrakingPitchShare * 0.10 / 0.50 * PlantGravity * 100.0;
	TestTrue(*FString::Printf(TEXT("from ahead the braking leaves the rest of the robot on the ground: %.0f cm/s^2 (by hand %.0f)"), Ahead, PitchByHand),
		FMath::IsNearlyEqual(Ahead, PitchByHand, 0.5));
	const double TyresAlone = RammsDrive::GripBrakingDecel(G, 1.0, RammsDrive::BrakingGripShare, 0.0);
	TestTrue(*FString::Printf(TEXT("the tyres alone would hold far more (%.0f)"), TyresAlone), TyresAlone > 2.0 * Back && TyresAlone > 4.0 * Ahead);
	// Supports on both sides of the drive wheels (front casters down): no lever arm follows from where the rest
	// bears as a whole, and the bound must not collapse as the load moves from the rear supports to the front
	// ones. From reverse the weight is thrown onto the rear ones, at worst all of it off the drive wheels as they
	// are measured to bear.
	{
		double Least = 1e9, Most = 0.0;
		for (const double FrontShare : { 0.0, 0.2, 0.4, 0.5, 0.6, 0.8 })
		{
			RammsDrive::FDriveGround Both = G;
			const double			 Rest = 0.3 * G.NormalWeightN;
			Both.LeftLoadN = Both.RightLoadN = 0.35 * G.NormalWeightN;
			Both.OtherBehindN = (1.0 - FrontShare) * Rest;
			Both.OtherAheadN = FrontShare * Rest;
			Both.OtherAheadM = 0.40;
			// (What the rest bears as a whole, as the drive had it before: its lever arm goes through nothing.)
			Both.SupportBehindM = ((1.0 - FrontShare) * 0.45 - FrontShare * 0.40);
			const double Bound = RammsDrive::GripBrakingDecel(Both, -1.0);
			Least = FMath::Min(Least, Bound);
			Most = FMath::Max(Most, Bound);
		}
		const double Measured = Mu * 0.7 * G.NormalWeightN / (1.0 + Mu * 0.5 / 0.45) / 180.0 * 100.0;
		TestTrue(*FString::Printf(TEXT("with supports both sides the bound from reverse stands at what the drive wheels bear (%.0f to %.0f cm/s^2, by hand %.0f)"), Least, Most, Measured),
			FMath::IsNearlyEqual(Least, Measured, 0.5) && FMath::IsNearlyEqual(Most, Measured, 0.5));
		// The centre of mass well behind the drive wheels with a front support carrying its share: where the
		// rest stood all on one side the drive wheels' load would follow from the centre of mass (a third of the
		// weight here); with supports both sides it does not, and they bear what they are measured to.
		{
			RammsDrive::FDriveGround Far = G;
			Far.CentreAheadM = -0.30;
			Far.LeftLoadN = Far.RightLoadN = 0.25 * G.NormalWeightN;
			Far.OtherBehindN = 0.3 * G.NormalWeightN;
			Far.OtherAheadN = 0.2 * G.NormalWeightN;
			Far.OtherAheadM = 0.40;
			const double Bound = RammsDrive::GripBrakingDecel(Far, -1.0);
			const double OnMeasured = Mu * 0.5 * G.NormalWeightN / (1.0 + Mu * 0.5 / 0.45) / 180.0 * 100.0;
			TestTrue(*FString::Printf(TEXT("supports both sides, the centre of mass far back: bounded on what the drive wheels are measured to bear (%.0f cm/s^2, by hand %.0f)"), Bound, OnMeasured),
				FMath::IsNearlyEqual(Bound, OnMeasured, 0.5));
		}
		// And from ahead the front supports take the weight: no pitching over the drive wheels to bound.
		RammsDrive::FDriveGround Both = G;
		Both.OtherAheadN = 0.1 * G.NormalWeightN;
		Both.OtherAheadM = 0.40;
		TestTrue(TEXT("with a support ahead, braking from ahead is bounded by the tyres, not by pitching over"), RammsDrive::GripBrakingDecel(Both, 1.0) > 1.5 * Ahead);
	}
	// Nothing else bears (rocked onto the drive wheels): nothing can be said.
	{
		RammsDrive::FDriveGround Alone = G;
		Alone.OtherBehindN = 0.0;
		Alone.OtherBehindM = 0.0;
		TestTrue(TEXT("on the drive wheels alone there is no bound to give"), RammsDrive::GripBrakingDecel(Alone, 1.0) < 0.0 && RammsDrive::GripBrakingDecel(Alone, -1.0) < 0.0);
	}
	// An uneven pair: the lighter wheel lets go first.
	RammsDrive::FDriveGround Uneven = G;
	Uneven.LeftLoadN = 0.4 * (G.LeftLoadN + G.RightLoadN);
	Uneven.RightLoadN = 0.6 * (G.LeftLoadN + G.RightLoadN);
	TestTrue(TEXT("an unevenly loaded pair brakes less"), RammsDrive::GripBrakingDecel(Uneven, -1.0) < Back - 1.0);
	// Facing down a slope and backing up it... rolling back down a slope (travelling back, facing up): gravity pulls
	// the robot on, and the braking has that to hold too.
	RammsDrive::FDriveGround Slope = G;
	Slope.AlongForceN = -180.0 * PlantGravity * FMath::Sin(FMath::DegreesToRadians(6.0));
	TestTrue(TEXT("rolling back down a slope there is less to brake with"), RammsDrive::GripBrakingDecel(Slope, -1.0) < Back - 50.0);
	TestTrue(TEXT("driving up it the slope helps"), RammsDrive::GripBrakingDecel(Slope, 1.0) > Ahead);
	// Heading down a slope the pull is braked too, and the rest of the robot leaves the ground sooner.
	RammsDrive::FDriveGround Down = G;
	Down.AlongForceN = 180.0 * PlantGravity * FMath::Sin(FMath::DegreesToRadians(6.0));
	TestTrue(TEXT("heading down a slope there is less braking before the robot pitches"), RammsDrive::GripBrakingDecel(Down, 1.0) < Ahead - 50.0);
	// Not known: no limit.
	RammsDrive::FDriveGround Unknown;
	TestTrue(TEXT("an unknown ground sets no limit"), RammsDrive::GripBrakingDecel(Unknown, -1.0) < 0.0);
	G.Friction = 0.0;
	TestTrue(TEXT("nor does an unknown friction, from reverse"), RammsDrive::GripBrakingDecel(G, -1.0) < 0.0);
	TestTrue(TEXT("from ahead the pitching bound needs none"), FMath::IsNearlyEqual(RammsDrive::GripBrakingDecel(G, 1.0), PitchByHand, 0.5));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePitchDriving, "Ramms.Drive.Gravity.PitchDriving", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePitchDriving::RunTest(const FString& Parameters)
{
	// The made-up robot, its other wheels behind the drive wheels: pushed back, its weight comes off them.
	RammsDrive::FDriveGround G;
	G.bValid = true;
	G.MassKg = 180.0;
	G.NormalWeightN = 180.0 * PlantGravity;
	G.CentreAheadM = -0.10;
	G.CentreHeightM = 0.50;
	G.OtherBehindM = 0.45;
	G.OtherBehindN = (0.10 / 0.45) * G.NormalWeightN;
	const double ByHand = 0.8 * 0.10 / 0.50 * G.NormalWeightN; // N
	TestTrue(TEXT("pushed back: a share of what has it pitch over its drive wheels"), FMath::IsNearlyEqual(RammsDrive::PitchDrivingForce(G, -1.0, 0.8), ByHand, 0.5));
	TestTrue(TEXT("as much as it may brake at from ahead"), FMath::IsNearlyEqual(RammsDrive::PitchDrivingForce(G, -1.0, 0.8) / G.MassKg * 100.0, RammsDrive::GripBrakingDecel(G, 1.0), 0.5));
	TestTrue(TEXT("pushed ahead its weight goes onto what is behind: no bound"), RammsDrive::PitchDrivingForce(G, 1.0, 0.8) < 0.0);
	TestTrue(TEXT("no share: no bound"), RammsDrive::PitchDrivingForce(G, -1.0, 0.0) < 0.0);
	TestTrue(TEXT("not known: no bound"), RammsDrive::PitchDrivingForce(RammsDrive::FDriveGround(), -1.0, 0.8) < 0.0);
	// Lifted off what it stood on behind: held to half of it, so that it comes down again; and nothing in steps between.
	RammsDrive::FDriveGround Lifted = G;
	Lifted.OtherBehindN = Lifted.OtherBehindM = 0.0;
	TestTrue(TEXT("with the rest of it off the ground: half as much"), FMath::IsNearlyEqual(RammsDrive::PitchDrivingForce(Lifted, -1.0, 0.8), 0.5 * ByHand, 0.5));
	Lifted.OtherBehindN = 0.025 * G.NormalWeightN;
	TestTrue(TEXT("...hardly on it: in between"), FMath::IsNearlyEqual(RammsDrive::PitchDrivingForce(Lifted, -1.0, 0.8), 0.75 * ByHand, 0.5));
	Lifted.OtherBehindN = 0.0;
	RammsDrive::FDriveGround Front = G;
	Front.OtherAheadN = 0.1 * G.NormalWeightN;
	Front.OtherAheadM = 0.40;
	TestTrue(TEXT("with a wheel down ahead: no bound back"), RammsDrive::PitchDrivingForce(Front, -1.0, 0.8) < 0.0);
	// Backing up a slope, the force is the same: the slope's pull takes its part of it, and what is left speeds the robot up.
	RammsDrive::FDriveGround Up = G;
	Up.AlongForceN = 180.0 * PlantGravity * FMath::Sin(FMath::DegreesToRadians(4.0));
	TestTrue(TEXT("backing up a slope: the same push"), FMath::IsNearlyEqual(RammsDrive::PitchDrivingForce(Up, -1.0, 0.8, 30.0), ByHand, 0.5));
	TestTrue(TEXT("...and braking on it going ahead, which that pulls on: as much as its stop has"),
		FMath::IsNearlyEqual((RammsDrive::PitchDrivingForce(Up, -1.0, 0.8) - Up.AlongForceN) / G.MassKg * 100.0, RammsDrive::GripBrakingDecel(Up, 1.0), 0.5));
	// Steeper than the share has it stand on, it is held and driven all the same.
	Up.AlongForceN = 180.0 * PlantGravity * FMath::Sin(FMath::DegreesToRadians(12.0));
	TestTrue(TEXT("...on a steep one, what holds it there and a little more"), FMath::IsNearlyEqual(RammsDrive::PitchDrivingForce(Up, -1.0, 0.8, 30.0), Up.AlongForceN + 180.0 * 0.3, 0.5));
	TestTrue(TEXT("never less than nothing"), RammsDrive::PitchDrivingForce(Up, 1.0, 0.8, 30.0) < 0.0 && RammsDrive::PitchDrivingForce(Lifted, 1.0, 0.8, 0.0) == 0.0);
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
	// A wheel let go of that bears again while it still turns (the robot rolling on with its drive wheels
	// unloaded for a moment) is held again from the rate it turns at. The target went on braking to rest while
	// the wheel was free; none of that is the wheel's to answer in the step that takes it up again -- taken
	// against it, the "braking" fed forward was the torque that speeds the wheel's share of the robot up from
	// rest to the wheel's rate within the tick: a push the way it rolls, to the actuator's limit.
	for (const double Tick : { 0.0625, 1.0 / 30.0, 1.0 / 60.0 })
	{
		const RammsDrive::FTorqueHoldGains Gains = RammsDrive::TorqueHoldGains(4.0, 100.0, 15.0, 600.0, 0.1, 0.1);
		RammsDrive::FTorqueHold			   Hold;
		Hold.Begin(0.0, 3.0);
		double Angle = 0.0;
		// Unloaded while its target brakes to rest: let go of after two ticks, coasting on at 3 rad/s.
		for (int32 k = 0; k < FMath::RoundToInt32(1.0 / Tick); ++k)
		{
			Hold.bBearing = false;
			Hold.Step(Angle, 3.0, Tick, Gains);
			Angle += 3.0 * Tick;
		}
		TestTrue(TEXT("unloaded, it is let go of and its target has braked to rest"), Hold.bFree && Hold.TargetRate == 0.0);
		// It bears again, still turning.
		Hold.bRearmBearing = true;
		const double First = Hold.Step(Angle, 3.0, Tick, Gains);
		TestTrue(*FString::Printf(TEXT("at a %.1f ms tick, held again while it turns, it is not pushed on (%.1f N.m; its target at %.2f rad/s, changing at %.1f rad/s^2)"), Tick * 1000.0,
					 First, Hold.ServoRate, Hold.ServoAcceleration),
			!Hold.bFree && First <= 1e-6 && First > -0.3 * Gains.MaxTorque && Hold.ServoStatic <= 1e-6 && Hold.ServoAcceleration <= 1e-9);
		TestTrue(TEXT("its target takes the wheel's rate, to brake from"), Hold.TargetRate > 2.0 && Hold.TargetRate <= 3.0 && FMath::IsNearlyEqual(Hold.ServoRate, 3.0, 1e-9));
		// And then it brakes.
		Angle += 3.0 * Tick;
		Hold.bRearmBearing = true;
		const double Second = Hold.Step(Angle, 3.0, Tick, Gains);
		TestTrue(*FString::Printf(TEXT("and the next tick it brakes (%.1f N.m)"), Second), Second < -1.0);
	}
	// The same let go of for turning far off its target (not for bearing nothing), slow again: held where it
	// is with no braking fed forward for a target that was still moving.
	{
		const RammsDrive::FTorqueHoldGains Gains = RammsDrive::TorqueHoldGains(4.0, 100.0, 15.0, 600.0);
		RammsDrive::FTorqueHold			   Hold;
		Hold.Begin(0.0, 6.0);
		Hold.bBearing = false;
		Hold.Step(0.0, 6.0, 0.05, Gains);
		Hold.bBearing = false;
		Hold.Step(0.3, 6.0, 0.05, Gains);
		TestTrue(TEXT("let go of with its target still moving"), Hold.bFree && Hold.TargetRate != 0.0);
		const double Torque = Hold.Step(0.6, 0.0, 0.05, Gains);
		TestTrue(*FString::Printf(TEXT("stopped and bearing again it is held where it is, with no kick (%.2f N.m)"), Torque), !Hold.bFree && FMath::Abs(Torque) < 1e-6);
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
	// A turn on the spot on a slope with motors that cannot hold the slope and turn at once: as the turn brings
	// the robot to face up or down the slope one motor is asked for more than it has. Taking the same off both
	// sides' speeds there would ask the robot to roll down the slope (no way was asked at all), the faster the
	// more: it is left to the clamps, and the robot stays about where it stood, as it did.
	{
		const auto Turn = [](int32 Fixes, double& OutTurned) {
			FScopedDriveFixes Scope(Fixes);
			FSlopeDriveRig	  Rig;
			Rig.Drive->LeftMotorParams.MaxTorque = Rig.Drive->RightMotorParams.MaxTorque = 19.0f;
			Rig.Drive->PID_IntegralMax = 16.0f / Rig.Drive->PID_Ki;
			Rig.Robot->Slope = FMath::DegreesToRadians(8.0);
			Rig.Robot->Heading = 0.5 * UE_PI;
			Rig.Run(3.0, 0.0625, FVector2D::ZeroVector);
			const double Up = Rig.Robot->Up, Across = Rig.Robot->Across, Heading = Rig.HeadingDeg();
			double		 Most = 0.0;
			for (int32 k = 0; k < 96; ++k)
			{
				Rig.Frame(0.0625, FVector2D(1.0, 0.0));
				Most = FMath::Max(Most, FMath::Sqrt(FMath::Square(Rig.Robot->Up - Up) + FMath::Square(Rig.Robot->Across - Across)));
			}
			OutTurned = Rig.HeadingDeg() - Heading;
			return Most;
		};
		double		 Turned = 0.0, TurnedWas = 0.0;
		const double Moved = Turn(AllFixes, Turned);
		const double MovedWas = Turn(0, TurnedWas);
		AddInfo(FString::Printf(TEXT("turned on the spot across an 8 deg slope with weak motors: %.0f deg in 6 s, the drive wheels' middle %.2f m from where it stood at most (as it was %.0f deg, %.2f m)"),
			Turned, Moved, TurnedWas, MovedWas));
		TestTrue(*FString::Printf(TEXT("the robot turns (%.0f deg)"), Turned), FMath::Abs(Turned) > 90.0);
		TestTrue(*FString::Printf(TEXT("and does not roll off down the slope (%.2f m from where it stood; as it was %.2f m)"), Moved, MovedWas), Moved < FMath::Min(0.25, MovedWas));
	}
	// Level ground: nothing is fed forward and the start is straight.
	{
		FString		 Note;
		const double Yaw = StartAcrossSlope(AllFixes, 0.0, 0.5, 0.0625, true, Note);
		TestTrue(*FString::Printf(TEXT("on level ground the start is straight (%.3f deg; %s)"), Yaw, *Note), Yaw < 0.05);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantNoGroundReading, "Ramms.Drive.Plant.NoGroundReading", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantNoGroundReading::RunTest(const FString& Parameters)
{
	// A course of driving on a slope: stand, start across it, turn, drive up it, stop, stand, back down, stop.
	struct FTrack
	{
		TArray<double> Up, Across, Heading;
		bool		   bKnown = false;
		FVector2D	   Fed = FVector2D::ZeroVector;
		bool		   bServo = false;
	};
	const auto Drive = [](int32 Fixes, bool bGround, bool bLoops, bool bJoints) {
		FScopedDriveFixes Scope(Fixes);
		FSlopeDriveRig	  Rig;
		FTrack			  Out;
		Rig.Robot->bReportsGround = bGround;
		Rig.Robot->bPhysicsRateLoops = bLoops;
		Rig.Robot->bSimulatesJoints = bJoints;
		Rig.Robot->bReportsBrakeLoad = false;
		Rig.Robot->Slope = FMath::DegreesToRadians(5.0);
		Rig.Robot->Heading = 0.5 * UE_PI;
		const TTuple<double, FVector2D> Legs[] = { MakeTuple(2.0, FVector2D(0.0, 0.0)), MakeTuple(2.0, FVector2D(0.0, 0.5)), MakeTuple(1.5, FVector2D(-0.5, 0.2)),
			MakeTuple(2.0, FVector2D(0.0, 1.0)), MakeTuple(2.5, FVector2D(0.0, 0.0)), MakeTuple(2.0, FVector2D(0.0, -0.6)), MakeTuple(2.5, FVector2D(0.0, 0.0)) };
		for (const TTuple<double, FVector2D>& Leg : Legs)
		{
			for (int32 k = 0; k < FMath::RoundToInt32(Leg.Get<0>() / 0.0625); ++k)
			{
				Rig.Frame(0.0625, Leg.Get<1>());
				Out.Up.Add(Rig.Robot->Up);
				Out.Across.Add(Rig.Robot->Across);
				Out.Heading.Add(Rig.Robot->Heading);
				Out.bKnown = Out.bKnown || Rig.Drive->IsGroundKnown();
				Out.bServo = Out.bServo || Rig.Drive->UsesPhysicsRateLoops();
				Out.Fed = Out.Fed.ComponentMax(Rig.Drive->GetGravityWheelTorques().GetAbs());
			}
		}
		return Out;
	};
	const auto Apart = [](const FTrack& A, const FTrack& B) {
		double Most = 0.0;
		for (int32 k = 0; k < FMath::Min(A.Up.Num(), B.Up.Num()); ++k)
		{
			Most = FMath::Max3(Most, FMath::Abs(A.Up[k] - B.Up[k]), FMath::Max(FMath::Abs(A.Across[k] - B.Across[k]), FMath::Abs(A.Heading[k] - B.Heading[k])));
		}
		return A.Up.Num() == B.Up.Num() ? Most : 1e9;
	};
	// A backend that says nothing of the ground or of what its brakes hold, runs no loop and simulates no wheel
	// joint (one that applies torques to bodies and resolves its contacts inside its engine): none of the
	// drive's later behaviours has anything to act on, and the robot drives the same course to the last digit
	// with them on and off.
	{
		const FTrack Now = Drive(AllFixes, false, false, false);
		const FTrack Was = Drive(0, false, false, false);
		const double Most = Apart(Now, Was);
		TestTrue(TEXT("with no ground reading the ground is not known and nothing is fed forward"), !Now.bKnown && Now.Fed.IsZero() && !Now.bServo);
		TestTrue(*FString::Printf(TEXT("the course is driven (%.2f m up the slope, %.2f m across)"), Now.Up.Last(), Now.Across.Last()), FMath::Abs(Now.Across.Last()) > 0.3);
		TestTrue(*FString::Printf(TEXT("and driven exactly as it was (the two runs %.3g apart at most)"), Most), Most == 0.0);
	}
	// The same backend with its wheel joints simulated (so the torque hold holds it, on brakes): still no
	// ground and no loop, so the loops at the physics rate and the grip bound have nothing to act on either.
	// (The hold's own timing and what a release hands the loops act on any backend that holds with torque.)
	{
		const FTrack Now = Drive(RammsDrive::FixPhysicsRate | RammsDrive::FixGrip, false, false, true);
		const FTrack Was = Drive(0, false, false, true);
		TestTrue(*FString::Printf(TEXT("with the wheels' joints simulated too, the same course (%.3g apart at most)"), Apart(Now, Was)), Apart(Now, Was) == 0.0);
	}
	// A backend that runs the loops but says nothing of the ground: when a hold lets go, the loops begin with
	// what held the robot along its way (nothing is known of the slope to feed forward), and the robot does
	// not roll back while their integrals find it. Held on torque alone, heading up a slope.
	{
		IConsoleVariable* Brakes = IConsoleManager::Get().FindConsoleVariable(TEXT("ramms.Drive.HoldBrakes"));
		const int32		  BrakesWas = Brakes ? Brakes->GetInt() : 1;
		if (Brakes)
		{
			Brakes->Set(0, ECVF_SetByCode);
		}
		// What the loops begin with: the integral and the torque fed forward that the drive's tick gives them on
		// the first tick they run, read before the physics has answered it (a frame later the loops' own
		// proportional and integral terms have found the slope whatever they began with, and say nothing).
		const auto RollBack = [](int32 Fixes, bool bGround, float Ki, double& OutBegins, bool bStillTick = false) {
			FScopedDriveFixes Scope(Fixes);
			FSlopeDriveRig	  Rig;
			Rig.Robot->bReportsGround = bGround;
			Rig.Robot->Slope = FMath::DegreesToRadians(6.0);
			if (Ki <= 0.0f)
			{
				Rig.Drive->PID_Ki = 0.0f;
				Rig.Drive->PID_Kp = 60.0f;
			}
			Rig.Run(5.0, 0.0625, FVector2D::ZeroVector);
			const double From = Rig.Robot->Up;
			double		 Least = From;
			bool		 bRead = false;
			OutBegins = 0.0;
			Rig.AfterTick = [&Rig, &bRead, &OutBegins]() {
				const FSlopeRobot::FLoop& L = Rig.Robot->Loop[0];
				const FSlopeRobot::FLoop& R = Rig.Robot->Loop[1];
				if (!bRead && L.bOn && R.bOn)
				{
					bRead = true;
					OutBegins = 0.5 * (L.Integral + L.FeedForward + R.Integral + R.FeedForward);
				}
			};
			if (bStillTick)
			{
				// The stick moves on a tick the physics has not stepped over since the last (two ticks of the
				// drive with no physics between them, the stick moved on the second): the hold lets go there,
				// the loops cannot run on it, and their first tick is the next the physics has stepped over.
				Rig.Drive->SetDriveInput(FVector2D::ZeroVector);
				Rig.Drive->TickComponent(0.0625f, LEVELTICK_All, nullptr);
				Rig.Drive->SetDriveInput(FVector2D(0.0, 0.25));
				Rig.Drive->TickComponent(0.0625f, LEVELTICK_All, nullptr);
			}
			for (int32 k = 0; k < 24; ++k)
			{
				Rig.Frame(0.0625, FVector2D(0.0, 0.25));
				Least = FMath::Min(Least, Rig.Robot->Up);
			}
			return From - Least;
		};
		const double Pull = 0.5 * 180.0 * PlantGravity * FMath::Sin(FMath::DegreesToRadians(6.0)) * 0.15;
		double		 Begins = 0.0, BeginsKnown = 0.0, BeginsWas = 0.0, BeginsNoKi = 0.0, BeginsStill = 0.0;
		const double Unknown = RollBack(AllFixes, false, 24.0f, Begins);
		const double Known = RollBack(AllFixes, true, 24.0f, BeginsKnown);
		const double Was = RollBack(AllFixes & ~RammsDrive::FixGravity, false, 24.0f, BeginsWas);
		const double NoKi = RollBack(AllFixes, false, 0.0f, BeginsNoKi);
		const double Still = RollBack(AllFixes, false, 24.0f, BeginsStill, true);
		if (Brakes)
		{
			Brakes->Set(BrakesWas, ECVF_SetByCode);
		}
		AddInfo(FString::Printf(TEXT("let go of a hold heading up 6 deg (each wheel holds %.1f N.m): the loops begin with %.1f N.m with no ground reading (rolled back %.2f cm), %.1f with one (%.2f cm), %.1f with nothing of the slope fed forward (%.2f cm), %.1f with no integral to hand them to (%.2f cm), %.1f let go on a tick with no physics step (%.2f cm)"),
			Pull, Begins, Unknown * 100.0, BeginsKnown, Known * 100.0, BeginsWas, Was * 100.0, BeginsNoKi, NoKi * 100.0, BeginsStill, Still * 100.0));
		TestTrue(*FString::Printf(TEXT("with no ground reading the loops begin with what held the robot (%.1f of %.1f N.m)"), Begins, Pull), FMath::Abs(Begins - Pull) < 0.3 * Pull);
		TestTrue(*FString::Printf(TEXT("and it does not roll back (%.2f cm)"), Unknown * 100.0), Unknown < 0.005);
		TestTrue(*FString::Printf(TEXT("with the ground known they begin with it too, fed forward (%.1f of %.1f N.m), and it does not roll back (%.2f cm)"), BeginsKnown, Pull, Known * 100.0),
			FMath::Abs(BeginsKnown - Pull) < 0.3 * Pull && Known < 0.005);
		TestTrue(*FString::Printf(TEXT("and with nothing of the slope fed forward at all they begin with it as well (%.1f of %.1f N.m)"), BeginsWas, Pull), FMath::Abs(BeginsWas - Pull) < 0.3 * Pull);
		// Loops with no integral: what held the robot fades out over half a second, as it always did, rather
		// than being dropped (there is nothing to begin with it).
		TestTrue(*FString::Printf(TEXT("loops with no integral are handed it as a torque that fades (%.1f of %.1f N.m on their first tick)"), BeginsNoKi, Pull), FMath::Abs(BeginsNoKi - Pull) < 0.3 * Pull);
		// Let go on a tick the physics had not stepped over: what the hold held waits for the loops' next tick
		// (dropped there, the loops began from nothing).
		TestTrue(*FString::Printf(TEXT("let go on a tick with no physics step, the loops still begin with what held the robot (%.1f of %.1f N.m, rolled back %.2f cm)"), BeginsStill, Pull, Still * 100.0),
			FMath::Abs(BeginsStill - Pull) < 0.3 * Pull && Still < 0.005);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantUnevenGround, "Ramms.Drive.Plant.UnevenGround", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantUnevenGround::RunTest(const FString& Parameters)
{
	// A level step: the drive wheels on a kerb's top 5 cm above the road the rest of the robot stands on.
	// Every surface is level and nothing pulls the robot: nothing may be fed forward, and a start from there
	// is the start it is on a level floor. (Read as one plane through the points the robot bears on, the
	// step was a 6 deg slope, and its pull was fed forward and held under the brakes.)
	{
		const auto Start = [](bool bStep, double& OutFed, double& OutMostSpeed, double& OutHeld) {
			FScopedDriveFixes Scope(AllFixes);
			FSlopeDriveRig	  Rig;
			Rig.Robot->HeightAt = [bStep](double X) { return (bStep && X > -0.2) ? 0.05 : 0.0; };
			Rig.Run(3.0, 0.0625, FVector2D::ZeroVector);
			OutFed = Rig.Drive->GetGravityWheelTorques().GetAbsMax();
			OutHeld = FMath::Max(FMath::Abs(Rig.Robot->Torque[0]), FMath::Abs(Rig.Robot->Torque[1]));
			OutMostSpeed = 0.0;
			for (int32 k = 0; k < 8; ++k)
			{
				Rig.Frame(0.0625, FVector2D(0.0, 0.3));
				OutMostSpeed = FMath::Max(OutMostSpeed, Rig.Robot->Speed);
			}
			return Rig.Drive->IsGroundKnown();
		};
		double	   Fed = 0.0, Most = 0.0, Held = 0.0, FlatFed = 0.0, FlatMost = 0.0, FlatHeld = 0.0;
		const bool bKnown = Start(true, Fed, Most, Held);
		Start(false, FlatFed, FlatMost, FlatHeld);
		AddInfo(FString::Printf(TEXT("on a level 5 cm step: %.3f N.m fed forward, %.3f N.m on the motors standing, the start reaches %.3f m/s in half a second (level floor: %.3f, %.3f, %.3f)"),
			Fed, Held, Most, FlatFed, FlatHeld, FlatMost));
		TestTrue(TEXT("standing on a level step the ground is known"), bKnown);
		TestTrue(*FString::Printf(TEXT("and nothing is fed forward (%.3f N.m)"), Fed), Fed < 0.05);
		TestTrue(*FString::Printf(TEXT("nor held on the motors under the brakes (%.3f N.m)"), Held), Held < 0.05);
		TestTrue(*FString::Printf(TEXT("the start is the level floor's (%.3f against %.3f m/s)"), Most, FlatMost), FMath::Abs(Most - FlatMost) < 0.005);
	}
	// The foot of an 8 deg ramp met with a sprung front support down: the front climbs it 40 cm before the
	// drive wheels reach it, the rear leaves the flat 45 cm after them, so for a metre the robot stands on two
	// or three surfaces at once, its load shared between front and rear by how stiffly each stands. What the
	// drive feeds forward is what the surfaces ask (the plant sums it from their pushes), and the speed is kept.
	{
		const auto Foot = [](int32 Fixes, double FrameDt, double& OutLeast, double& OutMost, double& OutWorstFeed, bool& bOutAlwaysKnown) {
			FScopedDriveFixes Scope(Fixes);
			FSlopeDriveRig	  Rig;
			const double	  Rise = FMath::DegreesToRadians(8.0);
			Rig.Robot->FrontAhead = 0.40;
			Rig.Robot->HeightAt = [Rise](double X) { return FMath::Max(0.0, (X - 1.0) * FMath::Tan(Rise)); };
			Rig.Robot->GradeAt = [Rise](double X) { return X > 1.0 ? Rise : 0.0; };
			Rig.Run(1.5, FrameDt, FVector2D::ZeroVector);
			OutLeast = 1e9;
			OutMost = OutWorstFeed = 0.0;
			bOutAlwaysKnown = true;
			for (int32 k = 0; k < FMath::RoundToInt32(12.0 / FrameDt) && Rig.Robot->Up < 2.2; ++k)
			{
				// What the drive wheels must hold where the robot stands as the drive reads it, each (N.m): the
				// plant's own sum of its surfaces' pushes in its last step.
				const double Asked = -0.5 * Rig.Robot->PullAheadNow * Rig.Robot->Radius;
				Rig.Frame(FrameDt, FVector2D(0.0, 0.5));
				if (Rig.Robot->Up > 0.5)
				{
					OutLeast = FMath::Min(OutLeast, Rig.Robot->Speed);
					OutMost = FMath::Max(OutMost, Rig.Robot->Speed);
					bOutAlwaysKnown = bOutAlwaysKnown && Rig.Drive->IsGroundKnown();
					const FVector2D Fed = Rig.Drive->GetGravityWheelTorques();
					OutWorstFeed = FMath::Max(OutWorstFeed, FMath::Abs(0.5 * (Fed.X + Fed.Y) - Asked));
				}
			}
			return Rig.Robot->Up;
		};
		for (const double FrameDt : { 0.0625, 1.0 / 30.0 })
		{
			double		 Least = 0.0, Most = 0.0, Worst = 0.0, WasLeast = 0.0, WasMost = 0.0, WasWorst = 0.0;
			bool		 bKnown = false, bWasKnown = false;
			const double Reached = Foot(AllFixes, FrameDt, Least, Most, Worst, bKnown);
			Foot(0, FrameDt, WasLeast, WasMost, WasWorst, bWasKnown);
			AddInfo(FString::Printf(TEXT("%.1f ms, a ramp's foot with the front support down: speed %.3f to %.3f m/s (asked 0.300), fed forward within %.2f N.m of what the surfaces ask; as it was %.3f to %.3f m/s"),
				FrameDt * 1000.0, Least, Most, Worst, WasLeast, WasMost));
			TestTrue(TEXT("the foot is driven over"), Reached >= 2.2);
			TestTrue(TEXT("the ground is known all the way over it"), bKnown);
			TestTrue(*FString::Printf(TEXT("what is fed forward is what the surfaces ask (within %.2f N.m)"), Worst), Worst < 0.5);
			// (The ramp begins at a fold, not over a length: its pull comes on within a physics step and the
			// drive reads it a tick later, so the speed dips for that tick.)
			TestTrue(*FString::Printf(TEXT("the speed is kept (%.3f to %.3f m/s)"), Least, Most), Least > 0.25 && Most < 0.33);
			TestTrue(*FString::Printf(TEXT("as it was the robot slowed at the foot (%.3f m/s): the fault is there to fix"), WasLeast), WasLeast < 0.20);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantGroundDropout, "Ramms.Drive.Plant.GroundDropout", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantGroundDropout::RunTest(const FString& Parameters)
{
	// Driving up a 6 deg grade, the ground reading drops out and comes back (a drive wheel bearing nothing for
	// a moment). The slope has not gone with the reading: over a short gap what is fed forward stands and the
	// speed holds; over a long one it fades out and, the reading back, in again -- the whole of gravity's
	// torque never steps off the wheels in one tick or back on in another.
	struct FGap
	{
		double Gravitys = 0.0, MostStep = 0.0, LeastFed = 1e9, LeastSpeed = 1e9, MostSpeed = 0.0, FedOnFirst = 0.0, FedAtEnd = 0.0;
		bool   bKnownOnFirst = true;
	};
	const auto Gap = [](double FrameDt, double GapSeconds) {
		FScopedDriveFixes Scope(AllFixes);
		FSlopeDriveRig	  Rig;
		FGap			  Out;
		Rig.Robot->Slope = FMath::DegreesToRadians(6.0);
		Rig.Run(1.5, FrameDt, FVector2D::ZeroVector);
		Rig.Run(4.0, FrameDt, FVector2D(0.0, 0.5));
		Out.Gravitys = Rig.Drive->GetGravityWheelTorques().X;
		double		Last = Out.Gravitys;
		const int32 Ticks = FMath::Max(1, FMath::RoundToInt32(GapSeconds / FrameDt));
		for (int32 k = 0; k < Ticks + FMath::RoundToInt32(2.0 / FrameDt); ++k)
		{
			Rig.Robot->bReportsGround = k >= Ticks;
			Rig.Frame(FrameDt, FVector2D(0.0, 0.5));
			const double Fed = Rig.Drive->GetGravityWheelTorques().X;
			if (k == 0)
			{
				Out.FedOnFirst = Fed;
				Out.bKnownOnFirst = Rig.Drive->IsGroundKnown();
			}
			Out.MostStep = FMath::Max(Out.MostStep, FMath::Abs(Fed - Last));
			Out.LeastFed = FMath::Min(Out.LeastFed, Fed);
			Last = Fed;
			Out.LeastSpeed = FMath::Min(Out.LeastSpeed, Rig.Robot->Speed);
			Out.MostSpeed = FMath::Max(Out.MostSpeed, Rig.Robot->Speed);
		}
		Out.FedAtEnd = Last;
		return Out;
	};
	for (const double FrameDt : { 0.0625, 1.0 / 30.0 })
	{
		// A wheel off the ground for a moment: three sixteenths of a second.
		const FGap Short = Gap(FrameDt, 0.1875);
		AddInfo(FString::Printf(TEXT("%.1f ms, no reading for 0.19 s: gravity asks %.1f N.m of each wheel, fed %.1f at least, speed %.3f to %.3f m/s"), FrameDt * 1000.0, Short.Gravitys,
			Short.LeastFed, Short.LeastSpeed, Short.MostSpeed));
		TestTrue(TEXT("on the grade the loads are fed forward"), Short.Gravitys > 10.0);
		TestTrue(TEXT("the first tick without a reading: not known, and still fed forward whole"), !Short.bKnownOnFirst && FMath::IsNearlyEqual(Short.FedOnFirst, Short.Gravitys, 1e-3));
		TestTrue(*FString::Printf(TEXT("over a short gap what is fed forward stands (%.1f of %.1f N.m at least)"), Short.LeastFed, Short.Gravitys), Short.LeastFed > 0.99 * Short.Gravitys);
		TestTrue(*FString::Printf(TEXT("and the speed holds (%.3f to %.3f m/s)"), Short.LeastSpeed, Short.MostSpeed), Short.LeastSpeed > 0.28 && Short.MostSpeed < 0.32);
		// No reading for a second: it fades out, and in again once it is back.
		const FGap Long = Gap(FrameDt, 1.0);
		AddInfo(FString::Printf(TEXT("%.1f ms, no reading for 1 s: fed %.1f N.m at least, changing by %.1f N.m a tick at most, speed %.3f to %.3f m/s, fed %.1f in the end"), FrameDt * 1000.0,
			Long.LeastFed, Long.MostStep, Long.LeastSpeed, Long.MostSpeed, Long.FedAtEnd));
		TestTrue(*FString::Printf(TEXT("over a long gap it fades out (%.2f N.m at least)"), Long.LeastFed), Long.LeastFed < 0.01);
		TestTrue(*FString::Printf(TEXT("never by more than the fade allows (%.1f of %.1f N.m in a tick)"), Long.MostStep, Long.Gravitys),
			Long.MostStep < 1.3 * Long.Gravitys * FrameDt / 0.2);
		TestTrue(*FString::Printf(TEXT("back, it is fed forward in full again (%.1f N.m)"), Long.FedAtEnd), FMath::IsNearlyEqual(Long.FedAtEnd, Long.Gravitys, 0.5));
		// What the fade takes off the feed the loops' integrals are handed, and give back as it returns: the
		// wheels' torque does not change by it, and nor does the speed.
		TestTrue(*FString::Printf(TEXT("and the speed holds through it (%.3f to %.3f m/s)"), Long.LeastSpeed, Long.MostSpeed), Long.LeastSpeed > 0.28 && Long.MostSpeed < 0.32);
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
	// Unequal ticks (a game thread that hitches): the same stop, as clean.
	for (const double Stick : { -0.5, -1.0 })
	{
		const FSlopeStop Even = StopFrom(AllFixes, Stick, 0.045);
		const FSlopeStop Uneven = StopFrom(AllFixes, Stick, 0.045, true, 0.6);
		AddInfo(FString::Printf(TEXT("stick %.1f at ticks of 72 and 18 ms: %d frames at the limit, slip %.1f cm/s, %.1f cm in %.2f s (even ticks of 45 ms: %.1f cm in %.2f s)"), Stick,
			Uneven.FramesAtLimit, Uneven.MostSlip * 100.0, Uneven.Distance * 100.0, Uneven.Seconds, Even.Distance * 100.0, Even.Seconds));
		TestTrue(*FString::Printf(TEXT("stick %.1f with unequal ticks: no frame at the torque limit (%d), the tyres hold (%.1f cm/s)"), Stick, Uneven.FramesAtLimit, Uneven.MostSlip * 100.0),
			Uneven.FramesAtLimit == 0 && Uneven.Flips == 0 && Uneven.MostSlip < 0.05);
		TestTrue(*FString::Printf(TEXT("and it stops where it does with equal ticks (%.1f against %.1f cm)"), Uneven.Distance * 100.0, Even.Distance * 100.0),
			Uneven.Seconds > 0.0 && FMath::Abs(Uneven.Distance - Even.Distance) < 0.03);
	}
	// The stick let go on a tick with no ground reading (a drive wheel off the ground for a moment): the bound
	// is read on the first tick that has one, while the targets still brake. Read only as the hold begins, such
	// a stop was not bounded at all.
	{
		const FSlopeStop Blind = StopFrom(AllFixes, -1.0, 0.0625, true, 0.0, 1);
		const FSlopeStop Seen = StopFrom(AllFixes, -1.0, 0.0625);
		AddInfo(FString::Printf(TEXT("stick -1.0, no reading on the stop's first tick: slip %.1f cm/s, %d frames at the limit, %.1f cm (with one: %.1f cm/s, %.1f cm)"), Blind.MostSlip * 100.0,
			Blind.FramesAtLimit, Blind.Distance * 100.0, Seen.MostSlip * 100.0, Seen.Distance * 100.0));
		TestTrue(*FString::Printf(TEXT("a stop begun without a ground reading is still kept within the tyres' grip (slid %.1f cm/s, %d frames at the limit)"), Blind.MostSlip * 100.0,
					 Blind.FramesAtLimit),
			Blind.FramesAtLimit == 0 && Blind.MostSlip < 0.05);
	}
	// Forward stops throw the weight onto the drive wheels, off the rest of the robot behind them: braked as
	// hard as the motors can, the rest left the ground and the robot stood on its two drive wheels. Now the
	// braking is kept within what leaves the rest down, and the stop is that much longer.
	for (const double Stick : { 0.5, 1.0 })
	{
		for (const double FrameDt : { 0.0625, 1.0 / 30.0 })
		{
			const FSlopeStop Now = StopFrom(AllFixes, Stick, FrameDt);
			const FSlopeStop Was = StopFrom(0, Stick, FrameDt);
			AddInfo(FString::Printf(TEXT("forward stick %.1f at %.1f ms: %.1f cm in %.2f s, peak %.0f N.m, the rest off the ground %d steps (was %.1f cm in %.2f s, peak %.0f, %d steps)"), Stick,
				FrameDt * 1000.0, Now.Distance * 100.0, Now.Seconds, Now.MostTorque, Now.RearLifted, Was.Distance * 100.0, Was.Seconds, Was.MostTorque, Was.RearLifted));
			TestTrue(TEXT("a forward stop is clean"), Now.FramesAtLimit == 0 && Now.MostSlip < 0.05);
			TestTrue(*FString::Printf(TEXT("and leaves the rest of the robot on the ground (%d steps off it)"), Now.RearLifted), Now.RearLifted == 0);
			TestTrue(*FString::Printf(TEXT("it stops (%.1f cm in %.2f s)"), Now.Distance * 100.0, Now.Seconds), Now.Seconds > 0.0 && Now.Seconds < 1.2 && Now.Distance < 0.25);
			if (Stick > 0.9)
			{
				TestTrue(*FString::Printf(TEXT("as it was the robot stood on its drive wheels alone (%d steps): the fault is there to fix"), Was.RearLifted), Was.RearLifted > 5);
			}
		}
	}
	// ...and it is that bound that does it: without it (the tyres' grip alone), the rest leaves the ground.
	{
		FScopedFloatVariable NoPitch(TEXT("ramms.Drive.BrakePitchShare"), 0.0f);
		const FSlopeStop	 Unbound = StopFrom(AllFixes, 1.0, 0.0625);
		TestTrue(*FString::Printf(TEXT("kept within the tyres' grip alone the rest leaves the ground (%d steps)"), Unbound.RearLifted), Unbound.RearLifted > 5);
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
	// Handed the wheels with a speed loop of whoever drove them last still on the motors (another mode's, holding
	// the slope with its integral): the drive's own loops begin from nothing, with the slope's loads fed forward
	// -- they do not carry on with that integral under them, which would hold the slope twice.
	{
		const auto FirstTorque = [](bool bLeftOver, double& OutIntegral) {
			FScopedDriveFixes Scope(AllFixes);
			FSlopeDriveRig	  Rig;
			Rig.Robot->Slope = FMath::DegreesToRadians(6.0);
			Rig.Run(1.5, 0.0625, FVector2D::ZeroVector);
			Rig.Run(3.0, 0.0625, FVector2D(0.0, 0.3));
			const float Speed = static_cast<float>(100.0 * Rig.Robot->Speed);
			Rig.Drive->SetDriveModeActive(false);
			if (bLeftOver)
			{
				for (FSlopeRobot::FLoop& L : Rig.Robot->Loop)
				{
					L = FSlopeRobot::FLoop();
					L.bOn = true;
					L.Target = Rig.Robot->Rate[0];
					L.Kp = 8.0;
					L.Ki = 24.0;
					L.Lo = -40.0;
					L.Hi = 40.0;
					L.Integral = 14.0;
				}
			}
			Rig.Drive->SetDriveModeActive(true);
			Rig.Drive->SeedMotion(FRammsDriveMotion(Speed, 0.0f, 0.0f), 1.5f);
			Rig.Frame(0.0625, FVector2D(0.0, 0.3));
			// (What the first tick set the loops' integrals to, less what the physics steps since then added: read
			// at the frame's end, so bounded rather than exact.)
			OutIntegral = 0.5 * (Rig.Robot->Loop[0].Integral + Rig.Robot->Loop[1].Integral);
			return 0.5 * (Rig.Robot->Torque[0] + Rig.Robot->Torque[1]);
		};
		double		 Clean = 0.0, LeftOver = 0.0;
		const double TorqueClean = FirstTorque(false, Clean);
		const double TorqueLeftOver = FirstTorque(true, LeftOver);
		AddInfo(FString::Printf(TEXT("taken over with the stick held on a 6 deg slope: integral %.1f N.m and torque %.1f N.m after the first tick; with a loop holding 14 N.m left on the motors %.1f and %.1f"),
			Clean, TorqueClean, LeftOver, TorqueLeftOver));
		TestTrue(*FString::Printf(TEXT("a loop left on the motors is not carried on with (integral %.1f against %.1f N.m)"), LeftOver, Clean), FMath::Abs(LeftOver - Clean) < 0.5);
		TestTrue(*FString::Printf(TEXT("nor is the slope held twice (%.1f against %.1f N.m)"), TorqueLeftOver, TorqueClean), FMath::Abs(TorqueLeftOver - TorqueClean) < 0.5);
	}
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
		TestTrue(*FString::Printf(TEXT("stopped on the ramp it does not sag back (%.2f cm)"), Now * 100.0), Now < 0.003);
		TestTrue(*FString::Printf(TEXT("as it was it sagged back (%.2f cm): the fault is there to fix"), Was * 100.0), Was > 0.008);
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
		double	   FirstTorque = 0.0, Pull = 0.0;
		const auto TurnedAcross = [](int32 Fixes) {
			FScopedDriveFixes Scope(Fixes);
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
			return Most;
		};
		const double Turned = TurnedAcross(AllFixes);
		// (The drive as it was but for the loads: the hold then finds the turning moment with its integral.)
		const double TurnedWithout = TurnedAcross(AllFixes & ~RammsDrive::FixGravity);
		const double TurnedWas = TurnedAcross(0);
		const auto	 HoldBegins = [&Pull](int32 Fixes) {
			  FScopedDriveFixes Scope(Fixes);
			  FSlopeDriveRig	Rig;
			  Rig.Robot->Slope = FMath::DegreesToRadians(8.0);
			Rig.Run(4.0, 0.0625, FVector2D::ZeroVector); // stood on the slope, held
			Pull = 0.5 * Rig.Robot->Mass * PlantGravity * FMath::Sin(Rig.Robot->Slope) * Rig.Robot->Radius;
			Rig.Run(2.0, 0.0625, FVector2D(0.0, 0.3));
			  // The first ticks of the hold: what it puts on the wheels while it brakes them (the slope's pull
			  // less the braking, which is still on two ticks in).
			  Rig.Frame(0.0625, FVector2D::ZeroVector);
			  Rig.Frame(0.0625, FVector2D::ZeroVector);
			  return 0.5 * (Rig.Drive->GetLeftWheelState().AppliedTorque + Rig.Drive->GetRightWheelState().AppliedTorque);
		};
		FirstTorque = HoldBegins(AllFixes);
		const double FirstWithout = HoldBegins(AllFixes & ~RammsDrive::FixGravity);
		if (Brakes)
		{
			Brakes->Set(BrakesWas, ECVF_SetByCode);
		}
		AddInfo(FString::Printf(TEXT("held on torque alone: turned %.2f deg at most let go across the slope (%.2f without the loads, %.2f as it was); two ticks into a hold heading up 8 deg its torque is %.1f N.m (the slope's pull %.1f, the braking less)"),
			Turned, TurnedWithout, TurnedWas, FirstTorque, Pull));
		TestTrue(*FString::Printf(TEXT("let go across a slope the hold does not let the robot turn (%.2f deg)"), Turned), Turned < 1.0);
		TestTrue(*FString::Printf(TEXT("without the loads it turned while the hold found them (%.2f deg): the fault is there to fix"), TurnedWithout), TurnedWithout > Turned + 0.2);
		TestTrue(*FString::Printf(TEXT("let go heading up a slope the hold pushes against it from the start (%.1f N.m of %.1f, the braking still on)"), FirstTorque, Pull), FirstTorque > 0.2 * Pull);
		TestTrue(*FString::Printf(TEXT("without the loads it begins with the braking alone (%.1f N.m): the fault is there to fix"), FirstWithout), FirstWithout < FirstTorque - 0.5 * Pull);
	}
	return true;
}

// --- the normal stop, authored per robot ---------------------------------------------------------------------
namespace RammsDrivePlantTests
{
	struct FStopCase
	{
		const TCHAR* Name;
		double		 Stick;
		double		 FrameDt;
		double		 SlopeDeg;
		/** 0: heading up the slope; pi: down it; pi / 2: across it. */
		double Heading;
		double Jitter;
	};

	/** The five stops the drive's braking is pinned by: on the level from ahead and from reverse, at another
	 *  frame rate, heading down a ramp, and across a slope with unequal frames. */
	const FStopCase StopCases[] = {
		{ TEXT("level, full stick ahead, 62.5 ms"), 1.0, 0.0625, 0.0, 0.0, 0.0 },
		{ TEXT("level, full stick reverse, 62.5 ms"), -1.0, 0.0625, 0.0, 0.0, 0.0 },
		{ TEXT("level, half stick ahead, 33 ms"), 0.5, 1.0 / 30.0, 0.0, 0.0, 0.0 },
		{ TEXT("heading down 8 deg, full stick, 62.5 ms"), 1.0, 0.0625, 8.0, UE_PI, 0.0 },
		{ TEXT("across 6 deg, full stick, unequal frames"), 1.0, 0.045, 6.0, 0.5 * UE_PI, 0.3 },
	};

	struct FStopTrace
	{
		/** Every frame's place, speed, heading and wheel torques, bit for bit (FNV-1a). */
		uint64	   Hash = 14695981039346656037ull;
		FSlopeStop Stop;
		bool	   bRan = false;
		void	   Add(double Value)
		{
			uint64 Bits = 0;
			FMemory::Memcpy(&Bits, &Value, sizeof(Bits));
			for (int32 i = 0; i < 8; ++i)
			{
				Hash = (Hash ^ ((Bits >> (8 * i)) & 0xff)) * 1099511628211ull;
			}
		}
	};

	/** Stand, drive Case's way for three seconds, let go and watch three more. Setup: the rig before anything
	 *  ticks; AfterStop: the rig at the end. */
	FStopTrace TraceStop(const FStopCase& Case, TFunctionRef<void(FSlopeDriveRig&)> Setup, TFunctionRef<void(FSlopeDriveRig&)> AfterStop)
	{
		FScopedDriveFixes Scope(AllFixes);
		FSlopeDriveRig	  Rig;
		FStopTrace		  Out;
		if (!Rig.IsReady())
		{
			return Out;
		}
		Out.bRan = true;
		Rig.Robot->Slope = FMath::DegreesToRadians(Case.SlopeDeg);
		Rig.Robot->Heading = Case.Heading;
		Setup(Rig);
		int32	   Frame = 0;
		const auto Run = [&](double Seconds, const FVector2D& Stick) {
			for (int32 Frames = FMath::RoundToInt32(Seconds / Case.FrameDt), k = 0; k < Frames; ++k, ++Frame)
			{
				Rig.Frame(Case.FrameDt * (1.0 + ((Frame % 2) == 0 ? Case.Jitter : -Case.Jitter)), Stick);
				Out.Add(Rig.Robot->Up);
				Out.Add(Rig.Robot->Across);
				Out.Add(Rig.Robot->Speed);
				Out.Add(Rig.Robot->Heading);
				Out.Add(Rig.Robot->Torque[0]);
				Out.Add(Rig.Robot->Torque[1]);
				Out.Stop.MostTorque = FMath::Max(Out.Stop.MostTorque, FMath::Max(FMath::Abs(Rig.Robot->Torque[0]), FMath::Abs(Rig.Robot->Torque[1])));
			}
		};
		Run(1.5, FVector2D::ZeroVector);
		Run(3.0, FVector2D(0.0, Case.Stick));
		Rig.ResetCounts();
		Out.Stop.MostTorque = 0.0;
		const double FromUp = Rig.Robot->Up, FromAcross = Rig.Robot->Across, Heading = Rig.HeadingDeg();
		Run(3.0, FVector2D::ZeroVector);
		Out.Stop.FramesAtLimit = Rig.FramesAtLimit;
		Out.Stop.Flips = Rig.LimitFlips;
		Out.Stop.MostSlip = Rig.MostSlip;
		Out.Stop.Distance = FMath::Sqrt(FMath::Square(Rig.Robot->Up - FromUp) + FMath::Square(Rig.Robot->Across - FromAcross));
		Out.Stop.Yaw = Rig.HeadingDeg() - Heading;
		Out.Stop.RearLifted = Rig.Robot->RearLiftedSteps;
		AfterStop(Rig);
		return Out;
	}

	/** What the five stops hashed to on the build before a robot's stop could be authored (dumped there by this
	 *  same code: the Dump lines of PreviousStopIsBitIdentical). */
	const uint64 PreviousStopHashes[] = { 0x2e336385b3e6eaecull, 0xc89f1b4727c9067cull, 0x1a25cfe5e00b5593ull, 0x2b71d80872669991ull, 0xfb91aec360dc460cull };
	/** The stop in which the motors' torque share is what binds, at its default (TheMotorTorqueShareBindsAsTheDoubleItWas):
	 *  its hash on the build that test was written on, where the share is the double 0.8 the constant was. */
	const uint64 ShareBindsStopHash = 0xfcac06d6a0154ddbull;
} // namespace RammsDrivePlantTests

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantPreviousStop, "Ramms.Drive.Plant.PreviousStopIsBitIdentical", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantPreviousStop::RunTest(const FString& Parameters)
{
	// A robot nobody re-authors stops exactly as it did: the authored shares at their defaults are the very
	// numbers the drive braked with when they were constants (doubles: a float 0.8 is not the double 0.8).
	// (Brought to speed as it was then too, at once: DrivePitchShare came later, and is not of the stop.)
	const auto Nothing = [](FSlopeDriveRig&) {};
	const auto AtOnce = [](FSlopeDriveRig& Rig) { Rig.Drive->DrivePitchShare = 0.0; };
	for (int32 i = 0; i < UE_ARRAY_COUNT(StopCases); ++i)
	{
		const FStopTrace Now = TraceStop(StopCases[i], AtOnce, Nothing);
		AddInfo(FString::Printf(TEXT("Dump %d: 0x%016llxull  (%s: %.3f cm, peak %.2f N.m, %d frames at the limit, the rest off the ground %d steps)"), i, Now.Hash, StopCases[i].Name,
			Now.Stop.Distance * 100.0, Now.Stop.MostTorque, Now.Stop.FramesAtLimit, Now.Stop.RearLifted));
		TestTrue(*FString::Printf(TEXT("%s: it ran"), StopCases[i].Name), Now.bRan);
		TestTrue(*FString::Printf(TEXT("%s: frame for frame as before (0x%016llx against 0x%016llx)"), StopCases[i].Name, Now.Hash, PreviousStopHashes[i]),
			Now.Hash == PreviousStopHashes[i]);
	}
	return true;
}

// Catches: the share of the motors' torque a stop may ask for kept as a float (0.8f is not the double 0.8 the drive
// braked with when it was a constant): in none of PreviousStopIsBitIdentical's five stops is that share what binds,
// so it cannot. Here it binds, at its default; the stop is pinned bit for bit; and the same stop with the share as
// a float would have it is shown to differ.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantShareIsADouble, "Ramms.Drive.Plant.TheMotorTorqueShareBindsAsTheDoubleItWas", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantShareIsADouble::RunTest(const FString& Parameters)
{
	static_assert(std::is_same_v<decltype(URammsDifferentialDriveController::BrakeMotorTorqueShare), double>, "the share of the motors' torque a stop asks for is a double, as the constant it was");
	static_assert(std::is_same_v<decltype(URammsDifferentialDriveController::BrakePitchShare), double>, "the share of the pitch limit a stop asks for is a double, as the constant it was");
	const URammsDifferentialDriveController* Defaults = GetDefault<URammsDifferentialDriveController>();
	TestTrue(TEXT("the two shares' defaults are the double 0.8, to the bit"), Defaults->BrakeMotorTorqueShare == 0.8 && Defaults->BrakePitchShare == 0.8);
	// From reverse (no pitching bound), on tyres that grip more than the motors can ask and with a programmed
	// deceleration no motor reaches: the motors' share binds.
	ERammsStopBound Bound = ERammsStopBound::None;
	const auto		Programmed = [](FSlopeDriveRig& Rig) {
		 Rig.Drive->BrakeDeceleration = 5000.0f;
		 Rig.Robot->Friction = 3.0;
		 Rig.Drive->DrivePitchShare = 0.0; // (brought to speed as it was when this was pinned)
	};
	const FStopTrace Now = TraceStop(StopCases[1], Programmed, [&](FSlopeDriveRig& Rig) { Bound = Rig.Drive->GetLastStopBound(); });
	const FStopTrace AsFloat = TraceStop(
		StopCases[1],
		[&](FSlopeDriveRig& Rig) {
			Programmed(Rig);
			Rig.Drive->BrakeMotorTorqueShare = static_cast<double>(0.8f);
		},
		[](FSlopeDriveRig&) {});
	AddInfo(FString::Printf(TEXT("Dump: 0x%016llxull  (%s, no programmed bound, tyres that grip: %.3f cm, peak %.2f N.m, bound %d); with the share a float would give: 0x%016llx"), Now.Hash, StopCases[1].Name, Now.Stop.Distance * 100.0,
		Now.Stop.MostTorque, static_cast<int32>(Bound), AsFloat.Hash));
	if (!TestTrue(TEXT("it ran, and the motors' torque share is what bound the stop"), Now.bRan && AsFloat.bRan && Bound == ERammsStopBound::MotorTorque))
	{
		return false;
	}
	TestTrue(FString::Printf(TEXT("the stop the share binds, frame for frame as pinned (0x%016llx against 0x%016llx)"), Now.Hash, ShareBindsStopHash), Now.Hash == ShareBindsStopHash);
	TestTrue(TEXT("...and a share kept as a float is another stop: this would see it"), AsFloat.Hash != Now.Hash);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantStopSetting, "Ramms.Drive.Plant.StopSetting", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantStopSetting::RunTest(const FString& Parameters)
{
	const auto		  Nothing = [](FSlopeDriveRig&) {};
	const FSlopeRobot Robot;
	const double	  Inertia = 0.5 * Robot.Mass * FMath::Square(Robot.Radius);
	// From reverse (the weight thrown off the drive wheels: no pitching bound), the motor torque share is what a
	// robot's stop is authored with: half the share, half the deceleration, about twice the way.
	float			Decel[2] = { 0.0f, 0.0f };
	ERammsStopBound Bound[2] = { ERammsStopBound::None, ERammsStopBound::None };
	double			Distance[2] = { 0.0, 0.0 };
	const double	Shares[2] = { 0.2, 0.4 };
	for (int32 i = 0; i < 2; ++i)
	{
		const FStopTrace T = TraceStop(
			StopCases[1], [&](FSlopeDriveRig& Rig) { Rig.Drive->BrakeMotorTorqueShare = Shares[i]; },
			[&](FSlopeDriveRig& Rig) {
				Decel[i] = Rig.Drive->GetLastStopDecelerationCmS2();
				Bound[i] = Rig.Drive->GetLastStopBound();
			});
		Distance[i] = T.Stop.Distance;
		const double Expected = Shares[i] * Robot.TorqueLimit / Inertia * Robot.Radius * 100.0;
		AddInfo(FString::Printf(TEXT("motor torque share %.2f: braked at %.1f cm/s^2 (expected %.1f), bound %d, %.1f cm, peak %.1f N.m"), Shares[i], Decel[i], Expected, static_cast<int32>(Bound[i]),
			T.Stop.Distance * 100.0, T.Stop.MostTorque));
		TestTrue(*FString::Printf(TEXT("share %.2f: the stop brakes at that share of the motors' torque (%.1f against %.1f cm/s^2)"), Shares[i], Decel[i], Expected),
			FMath::IsNearlyEqual(static_cast<double>(Decel[i]), Expected, 0.5));
		TestTrue(*FString::Printf(TEXT("share %.2f: and says the motor torque share bound it"), Shares[i]), Bound[i] == ERammsStopBound::MotorTorque);
		TestTrue(*FString::Printf(TEXT("share %.2f: no frame at the limit, the tyres hold"), Shares[i]), T.Stop.FramesAtLimit == 0 && T.Stop.MostSlip < 0.05);
	}
	TestTrue(*FString::Printf(TEXT("half the share stops in about twice the way (%.1f against %.1f cm)"), Distance[0] * 100.0, Distance[1] * 100.0),
		Distance[0] > 1.5 * Distance[1] && Distance[0] < 2.5 * Distance[1]);
	// The programmed deceleration, set under what the motors give, is what binds, and is said to.
	{
		float			 D = 0.0f;
		ERammsStopBound	 B = ERammsStopBound::None;
		const FStopTrace T = TraceStop(
			StopCases[1], [](FSlopeDriveRig& Rig) { Rig.Drive->BrakeDeceleration = 90.0f; },
			[&](FSlopeDriveRig& Rig) {
				D = Rig.Drive->GetLastStopDecelerationCmS2();
				B = Rig.Drive->GetLastStopBound();
			});
		TestTrue(*FString::Printf(TEXT("a programmed deceleration of 90 cm/s^2 is what the stop brakes at (%.1f, bound %d)"), D, static_cast<int32>(B)),
			FMath::IsNearlyEqual(D, 90.0f, 0.01f) && B == ERammsStopBound::Programmed);
		// From 60 cm/s at 90 cm/s^2: 20 cm, and the ramp-in's share.
		TestTrue(*FString::Printf(TEXT("and stops in the way that takes (%.1f cm)"), T.Stop.Distance * 100.0), T.Stop.Distance > 0.19 && T.Stop.Distance < 0.30);
	}
	// From ahead the pitching share binds, and is said to; before any stop nothing is said.
	{
		float			D = 0.0f;
		ERammsStopBound B = ERammsStopBound::None, Before = ERammsStopBound::Programmed;
		TraceStop(
			StopCases[0], [&](FSlopeDriveRig& Rig) { Before = Rig.Drive->GetLastStopBound(); },
			[&](FSlopeDriveRig& Rig) {
				D = Rig.Drive->GetLastStopDecelerationCmS2();
				B = Rig.Drive->GetLastStopBound();
			});
		TestTrue(TEXT("before any stop no bound is named"), Before == ERammsStopBound::None);
		TestTrue(*FString::Printf(TEXT("from ahead the pitching share is what binds (%.1f cm/s^2, bound %d)"), D, static_cast<int32>(B)), B == ERammsStopBound::Pitch && D > 10.0f && D < 700.0f);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantStopKeepsRearDown, "Ramms.Drive.Plant.StopKeepsRearDown", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantStopKeepsRearDown::RunTest(const FString& Parameters)
{
	const auto Nothing = [](FSlopeDriveRig&) {};
	// On the level and heading down a ramp, from ahead: at the default every wheel stays down; a robot authored
	// with the pitching share at 0 is not kept within it and the rest of it leaves the ground; a smaller share
	// stops in a longer way.
	for (const int32 Index : { 0, 3 })
	{
		const FStopTrace Default = TraceStop(StopCases[Index], Nothing, Nothing);
		const FStopTrace Off = TraceStop(StopCases[Index], [](FSlopeDriveRig& Rig) { Rig.Drive->BrakePitchShare = 0.0; }, Nothing);
		const FStopTrace Soft = TraceStop(StopCases[Index], [](FSlopeDriveRig& Rig) { Rig.Drive->BrakePitchShare = 0.4; }, Nothing);
		AddInfo(FString::Printf(TEXT("%s: pitch share 0.8: %.1f cm, %d steps off the ground; 0.4: %.1f cm, %d; 0: %.1f cm, %d"), StopCases[Index].Name, Default.Stop.Distance * 100.0,
			Default.Stop.RearLifted, Soft.Stop.Distance * 100.0, Soft.Stop.RearLifted, Off.Stop.Distance * 100.0, Off.Stop.RearLifted));
		TestTrue(*FString::Printf(TEXT("%s: at the default the rest of the robot stays down (%d steps off)"), StopCases[Index].Name, Default.Stop.RearLifted), Default.Stop.RearLifted == 0);
		TestTrue(*FString::Printf(TEXT("%s: authored at 0 it is not kept within it (%d steps off)"), StopCases[Index].Name, Off.Stop.RearLifted), Off.Stop.RearLifted > 5);
		// (Heading down the ramp the hold's gentlest braking already binds at the default: a smaller share cannot
		// brake more gently than that, and stops in the same way.)
		TestTrue(*FString::Printf(TEXT("%s: a smaller share stops in no shorter a way (%.1f against %.1f cm), still down"), StopCases[Index].Name, Soft.Stop.Distance * 100.0, Default.Stop.Distance * 100.0),
			Soft.Stop.Distance > Default.Stop.Distance + (Index == 0 ? 0.02 : -1e-9) && Soft.Stop.RearLifted == 0);
	}
	return true;
}

// Catches: a robot with nothing on the ground ahead of its drive wheels pitching over onto its front as it is thrown into
// reverse, from rest or from full speed ahead, and the more so up a slope; one held to less where its weight goes onto a wheel
// that is there, or as it turns; the way there given up where a reading of the ground drops out for a moment, or where nobody
// says what it stands on; the switch and the robot's own setting not read; and one that is driven on the way it went, or goes on
// further than it need to keep its wheels down, once the stick is put back or aside (a short push is what shows it: the robot has hardly
// set off, and asks for all of its speed).
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantSetsOff, "Ramms.Drive.Plant.SetsOffWithTheRestDown", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantSetsOff::RunTest(const FString& Parameters)
{
	struct FWent
	{
		int32  Lifted = 999;
		double Seconds = -1.0;
		double Speed = 0.0;
		double Yaw = 0.0;
	};
	// After From at the stick for a second and a half, To for two: how many steps the rest of it was off the ground, and how soon
	// it was within a tenth of full speed.
	const auto Went = [](const FVector2D& From, const FVector2D& To, double SlopeDeg, double FrameDt, TFunctionRef<void(FSlopeDriveRig&)> Author, int32 BlindEvery = 0) {
		FWent		   Out;
		FSlopeDriveRig Rig;
		if (!Rig.IsReady())
		{
			return Out;
		}
		Rig.Robot->Slope = FMath::DegreesToRadians(SlopeDeg);
		Author(Rig);
		const bool bReports = Rig.Robot->bReportsGround;
		Rig.Run(1.5, FrameDt, FVector2D::ZeroVector);
		if (!From.IsZero())
		{
			Rig.Run(1.5, FrameDt, From);
		}
		Rig.ResetCounts();
		const double T0 = Rig.Robot->Time, Yaw0 = Rig.HeadingDeg();
		for (int32 k = 0; k < FMath::RoundToInt32(2.0 / FrameDt); ++k)
		{
			Rig.Robot->bReportsGround = bReports && !(BlindEvery > 0 && k % BlindEvery == BlindEvery - 1);
			Rig.Frame(FrameDt, To);
			if (Out.Seconds < 0.0 && Rig.Robot->Speed * To.Y > 0.9 * 0.6 * To.Y * To.Y)
			{
				Out.Seconds = Rig.Robot->Time - T0;
			}
		}
		Out.Lifted = Rig.Robot->RearLiftedSteps;
		Out.Speed = Rig.Robot->Speed;
		Out.Yaw = Rig.HeadingDeg() - Yaw0;
		return Out;
	};
	const auto		AsItIs = [](FSlopeDriveRig&) {};
	const auto		Off = [](FSlopeDriveRig& Rig) { Rig.Drive->DrivePitchShare = 0.0; };
	const FVector2D Rest = FVector2D::ZeroVector, Back(0.0, -1.0), Ahead(0.0, 1.0);
	for (const double SlopeDeg : { 0.0, -4.0, 4.0 }) // (below 0: it backs up the slope)
	{
		for (const double FrameDt : { 0.0625, 1.0 / 60.0 })
		{
			const FWent Now = Went(Rest, Back, SlopeDeg, FrameDt, AsItIs);
			const FWent Was = Went(Rest, Back, SlopeDeg, FrameDt, Off);
			AddInfo(FString::Printf(TEXT("back from rest on %.0f deg at %.1f ms: %.2f s to speed, %d steps off the ground (not held to it %.2f s, %d)"), SlopeDeg, FrameDt * 1000.0, Now.Seconds, Now.Lifted, Was.Seconds, Was.Lifted));
			TestTrue(*FString::Printf(TEXT("back from rest on %.0f deg at %.1f ms: the rest of it stays down (%d steps off)"), SlopeDeg, FrameDt * 1000.0, Now.Lifted), Now.Lifted == 0);
			TestTrue(*FString::Printf(TEXT("...and it is at speed in %.2f s"), Now.Seconds), Now.Seconds > 0.0 && Now.Seconds < 1.0 && FMath::Abs(Now.Speed + 0.6) < 0.03);
			if (SlopeDeg <= 0.0)
			{
				TestTrue(*FString::Printf(TEXT("...authored at 0 it is thrown off the ground (%d steps): the fault is there to fix"), Was.Lifted), Was.Lifted > 5 && Was.Seconds < Now.Seconds);
			}
		}
	}
	{
		const FWent Now = Went(Ahead, Back, 0.0, 1.0 / 60.0, AsItIs), Was = Went(Ahead, Back, 0.0, 1.0 / 60.0, Off);
		TestTrue(*FString::Printf(TEXT("from full speed ahead into reverse: it stays down (%d steps off, against %d)"), Now.Lifted, Was.Lifted), Now.Lifted == 0 && Was.Lifted > 5 && FMath::Abs(Now.Speed + 0.6) < 0.03);
	}
	{
		// Ahead its weight goes onto what is behind: nothing is held.
		const FWent Now = Went(Rest, Ahead, 0.0, 1.0 / 60.0, AsItIs), Was = Went(Rest, Ahead, 0.0, 1.0 / 60.0, Off);
		TestTrue(*FString::Printf(TEXT("ahead from rest: as without it (%.3f s to speed against %.3f)"), Now.Seconds, Was.Seconds), Now.Seconds == Was.Seconds && Now.Speed == Was.Speed);
	}
	{
		// Turning on the spot there is nothing of it, and turning as it backs it turns as far.
		const FWent Spot = Went(Rest, FVector2D(0.7, 0.0), 0.0, 1.0 / 60.0, AsItIs), SpotWas = Went(Rest, FVector2D(0.7, 0.0), 0.0, 1.0 / 60.0, Off);
		TestTrue(*FString::Printf(TEXT("on the spot: as without it (%.2f deg against %.2f)"), Spot.Yaw, SpotWas.Yaw), FMath::Abs(Spot.Yaw - SpotWas.Yaw) < 0.5 && FMath::Abs(Spot.Yaw) > 30.0);
		const FWent Turn = Went(Rest, FVector2D(0.4, -0.6), 0.0, 1.0 / 60.0, AsItIs), TurnWas = Went(Rest, FVector2D(0.4, -0.6), 0.0, 1.0 / 60.0, Off);
		TestTrue(*FString::Printf(TEXT("backing and turning: it turns as far (%.1f deg against %.1f), and stays down (%d steps off)"), Turn.Yaw, TurnWas.Yaw, Turn.Lifted), FMath::Abs(Turn.Yaw - TurnWas.Yaw) < 3.0 && Turn.Lifted == 0);
	}
	{
		const FWent Blinks = Went(Rest, Back, -4.0, 1.0 / 60.0, AsItIs, 4);
		TestTrue(*FString::Printf(TEXT("a reading that drops out every fourth tick: it stays down (%d steps off)"), Blinks.Lifted), Blinks.Lifted == 0);
		const FWent Blind = Went(Rest, Back, 0.0, 1.0 / 60.0, [](FSlopeDriveRig& Rig) { Rig.Robot->bReportsGround = false; });
		const FWent BlindWas = Went(Rest, Back, 0.0, 1.0 / 60.0, [](FSlopeDriveRig& Rig) { Rig.Robot->bReportsGround = false; Rig.Drive->DrivePitchShare = 0.0; });
		TestTrue(TEXT("where nobody says what it stands on: as without it"), Blind.Seconds == BlindWas.Seconds && Blind.Lifted == BlindWas.Lifted);
	}
	for (const double SlopeDeg : { 0.0, -4.0, 4.0 })
	{
		// As fast as these robots go, and a push ahead of any length before: then back, or aside.
		for (const double Push : { 0.1, 0.2, 0.4, 1.5 })
		{
			double	   Bound = 0.0; // how far its stop's bound has it go from that speed (cm)
			const auto Goes = [&](const FVector2D& To, double& OutFastest, int32& OutLifted) {
				FSlopeDriveRig Rig;
				if (!Rig.IsReady())
				{
					return 1.0e6;
				}
				Rig.Drive->MaxVelocity = 120.0f;
				Rig.Robot->Slope = FMath::DegreesToRadians(SlopeDeg);
				Rig.Run(1.5, 1.0 / 60.0, FVector2D::ZeroVector);
				Rig.Run(Push, 1.0 / 60.0, FVector2D(0.0, 1.0));
				Rig.ResetCounts();
				const double From = Rig.Robot->Up, Speed = Rig.Robot->Speed;
				Bound = FMath::Square(100.0 * Speed) / (2.0 * FMath::Max(Rig.Drive->GetStopDecelerationNowCmS2(1.0f), 1.0f));
				double Most = 0.0;
				OutFastest = 0.0;
				for (int32 k = 0; k < 120; ++k)
				{
					Rig.Frame(1.0 / 60.0, To);
					Most = FMath::Max(Most, Rig.Robot->Up - From);
					OutFastest = FMath::Max(OutFastest, Rig.Robot->Speed - Speed);
				}
				OutLifted = Rig.Robot->RearLiftedSteps;
				return 100.0 * Most;
			};
			double		 Faster = 0.0, AsideFaster = 0.0;
			int32		 Lifted = 0, AsideLifted = 0;
			const double Aside = Goes(FVector2D(1.0, 0.0), AsideFaster, AsideLifted), Cm = Goes(FVector2D(0.0, -1.0), Faster, Lifted);
			AddInfo(FString::Printf(TEXT("%.1f s ahead on %.0f deg, then back: %.1f cm further (at its stop's bound %.1f); aside: %.1f cm"), Push, SlopeDeg, Cm, Bound, Aside));
			TestTrue(*FString::Printf(TEXT("%.1f s ahead on %.0f deg, then back: it stops as its stop may (%.1f cm on, %.1f at that bound)"), Push, SlopeDeg, Cm, Bound), Cm < 1.15 * Bound + 2.0);
			TestTrue(*FString::Printf(TEXT("...nor any faster the way it went (%.1f cm/s)"), 100.0 * FMath::Max(Faster, AsideFaster)), FMath::Max(Faster, AsideFaster) < 0.03);
			TestTrue(*FString::Printf(TEXT("...and the rest of it stays down (%d steps off, aside %d)"), Lifted, AsideLifted), Lifted == 0 && AsideLifted == 0);
		}
		// From rest as fast as that.
		FSlopeDriveRig Rig;
		if (TestTrue(TEXT("a robot"), Rig.IsReady()))
		{
			Rig.Drive->MaxVelocity = 120.0f;
			Rig.Robot->Slope = FMath::DegreesToRadians(SlopeDeg);
			Rig.Run(1.5, 1.0 / 60.0, FVector2D::ZeroVector);
			Rig.ResetCounts();
			Rig.Run(0.5, 1.0 / 60.0, Back);
			// Not told what it stands on for longer than that is taken to stand, it is driven as it was; told again, held to it again.
			const int32 First = Rig.Robot->RearLiftedSteps;
			Rig.Run(1.0, 1.0 / 60.0, FVector2D::ZeroVector);
			Rig.Robot->bReportsGround = false;
			Rig.Run(0.5, 1.0 / 60.0, FVector2D::ZeroVector);
			Rig.Run(0.1, 1.0 / 60.0, Back);
			Rig.Robot->bReportsGround = true;
			Rig.Run(0.2, 1.0 / 60.0, Back);
			Rig.ResetCounts();
			Rig.Run(0.6, 1.0 / 60.0, Back);
			TestTrue(*FString::Printf(TEXT("back at 120 cm/s on %.0f deg: it stays down (%d steps off), and after the reading was gone (%d)"), SlopeDeg, First, Rig.Robot->RearLiftedSteps), First == 0 && Rig.Robot->RearLiftedSteps == 0);
		}
	}
	{
		// Steeper than the share has it stand on (some 9 deg for this robot), it backs up all the same.
		const FWent Steep = Went(Rest, Back, -9.5, 1.0 / 60.0, AsItIs);
		TestTrue(*FString::Printf(TEXT("backing up 9.5 deg: it goes (%.2f m/s)"), Steep.Speed), Steep.Speed < -0.3);
		// Held to very little, it turns as far as it did: what is taken is the same off both sides.
		const auto	Little = [](FSlopeDriveRig& Rig) { Rig.Drive->DrivePitchShare = 0.2; };
		const FWent Turn = Went(Rest, FVector2D(1.0, -1.0), 0.0, 1.0 / 60.0, Little), TurnWas = Went(Rest, FVector2D(1.0, -1.0), 0.0, 1.0 / 60.0, Off);
		TestTrue(*FString::Printf(TEXT("a fifth of the share, full back and full turn: it turns as far (%.1f deg against %.1f)"), Turn.Yaw, TurnWas.Yaw), FMath::Abs(Turn.Yaw - TurnWas.Yaw) < 6.0 && FMath::Abs(Turn.Yaw) > 30.0);
		// A reading that is gone for good is not held to for ever.
		FSlopeDriveRig Rig;
		if (TestTrue(TEXT("a robot"), Rig.IsReady()))
		{
			Rig.Robot->Slope = FMath::DegreesToRadians(-4.0);
			Rig.Run(1.5, 1.0 / 60.0, FVector2D::ZeroVector);
			Rig.ResetCounts();
			Rig.Run(0.05, 1.0 / 60.0, Back);
			Rig.Robot->bReportsGround = false;
			Rig.Run(0.2, 1.0 / 60.0, Back);
			const int32 Stands = Rig.Robot->RearLiftedSteps;
			Rig.Run(1.0, 1.0 / 60.0, Back);
			TestTrue(*FString::Printf(TEXT("no reading any more as it sets off: the last one stands for a quarter of a second (%d steps off), and then none does (%d)"), Stands, Rig.Robot->RearLiftedSteps), Stands == 0 && Rig.Robot->RearLiftedSteps > 5);
			// Gone while it stood, it is as old when it is driven again.
			Rig.Robot->bReportsGround = true;
			Rig.Run(1.5, 1.0 / 60.0, FVector2D::ZeroVector);
			Rig.Run(0.3, 1.0 / 60.0, Back);
			Rig.Run(1.0, 1.0 / 60.0, FVector2D::ZeroVector);
			Rig.Robot->bReportsGround = false;
			Rig.Run(0.5, 1.0 / 60.0, FVector2D::ZeroVector);
			Rig.ResetCounts();
			Rig.Run(0.2, 1.0 / 60.0, Back);
			TestTrue(*FString::Printf(TEXT("...gone while it stood: none stands (%d steps off)"), Rig.Robot->RearLiftedSteps), Rig.Robot->RearLiftedSteps > 5);
		}
	}
	{
		// The loops closed once a tick: held to it as well, and nothing wound up in them that drives it on when the stick is aside.
		FScopedDriveFixes Scope(AllFixes & ~RammsDrive::FixPhysicsRate);
		const FWent		  Now = Went(Rest, Back, -4.0, 1.0 / 60.0, AsItIs), Was = Went(Rest, Back, -4.0, 1.0 / 60.0, Off);
		TestTrue(*FString::Printf(TEXT("loops once a tick: it stays down (%d steps off, against %d)"), Now.Lifted, Was.Lifted), Now.Lifted <= 3 && Was.Lifted > 5 && Now.Speed < -0.5);
		FSlopeDriveRig Rig;
		if (TestTrue(TEXT("a robot"), Rig.IsReady()))
		{
			Rig.Drive->MaxVelocity = 120.0f;
			Rig.Run(1.5, 1.0 / 60.0, FVector2D::ZeroVector);
			Rig.Run(1.5, 1.0 / 60.0, Ahead);
			Rig.Run(0.8, 1.0 / 60.0, Back);
			const double From = Rig.Robot->Speed;
			double		 Fastest = From;
			for (int32 k = 0; k < 60; ++k)
			{
				Rig.Frame(1.0 / 60.0, FVector2D(1.0, 0.0));
				Fastest = FMath::Min(Fastest, Rig.Robot->Speed);
			}
			TestTrue(*FString::Printf(TEXT("...ahead, back, and aside: it does not speed up that way (from %.2f to %.2f m/s)"), From, Fastest), Fastest > From - 0.1);
		}
	}
	{
		FScopedDriveFixes Scope(AllFixes & ~RammsDrive::FixGrip);
		const FWent		  Was = Went(Rest, Back, 0.0, 1.0 / 60.0, AsItIs);
		TestTrue(*FString::Printf(TEXT("switched off with ramms.Drive.Fixes: as it was (%d steps off)"), Was.Lifted), Was.Lifted > 5);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantStopCVar, "Ramms.Drive.Plant.CVarOverridesProperty", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantStopCVar::RunTest(const FString& Parameters)
{
	const auto Nothing = [](FSlopeDriveRig&) {};
	// The console variables take the authored values' place on any robot, for A/B runs.
	{
		const FStopTrace	 Authored = TraceStop(StopCases[1], [](FSlopeDriveRig& Rig) { Rig.Drive->BrakeMotorTorqueShare = 0.2; }, Nothing);
		const FStopTrace	 Wanted = TraceStop(StopCases[1], [](FSlopeDriveRig& Rig) { Rig.Drive->BrakeMotorTorqueShare = 0.5; }, Nothing);
		FScopedFloatVariable Share(TEXT("ramms.Drive.BrakeTorqueShare"), 0.5f);
		const FStopTrace	 Overridden = TraceStop(StopCases[1], [](FSlopeDriveRig& Rig) { Rig.Drive->BrakeMotorTorqueShare = 0.2; }, Nothing);
		TestTrue(*FString::Printf(TEXT("ramms.Drive.BrakeTorqueShare 0.5 over an authored 0.2 stops as an authored 0.5 does (%.2f against %.2f cm; authored alone %.2f)"),
					 Overridden.Stop.Distance * 100.0, Wanted.Stop.Distance * 100.0, Authored.Stop.Distance * 100.0),
			FMath::IsNearlyEqual(Overridden.Stop.Distance, Wanted.Stop.Distance, 1e-4) && Authored.Stop.Distance > Wanted.Stop.Distance + 0.05);
	}
	{
		FScopedFloatVariable NoPitch(TEXT("ramms.Drive.BrakePitchShare"), 0.0f);
		const FStopTrace	 Unbound = TraceStop(StopCases[0], Nothing, Nothing);
		TestTrue(*FString::Printf(TEXT("ramms.Drive.BrakePitchShare 0 over the authored 0.8: the rest leaves the ground (%d steps)"), Unbound.Stop.RearLifted), Unbound.Stop.RearLifted > 5);
	}
	{
		FScopedFloatVariable Pitch(TEXT("ramms.Drive.BrakePitchShare"), 0.8f);
		const FStopTrace	 Bound = TraceStop(StopCases[0], [](FSlopeDriveRig& Rig) { Rig.Drive->BrakePitchShare = 0.0; }, Nothing);
		TestTrue(*FString::Printf(TEXT("ramms.Drive.BrakePitchShare 0.8 over an authored 0: every wheel stays down (%d steps off)"), Bound.Stop.RearLifted), Bound.Stop.RearLifted == 0);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlantStopPerRobot, "Ramms.Drive.Plant.PerRobotSettingsDoNotLeak", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlantStopPerRobot::RunTest(const FString& Parameters)
{
	// Two robots in one process, one authored with a gentler stop: each stops as its own setting says, frame for
	// frame what it does alone.
	FScopedDriveFixes Scope(AllFixes);
	const auto		  Nothing = [](FSlopeDriveRig&) {};
	const FStopTrace  AloneDefault = TraceStop(StopCases[1], Nothing, Nothing);
	const FStopTrace  AloneGentle = TraceStop(StopCases[1], [](FSlopeDriveRig& Rig) { Rig.Drive->BrakeMotorTorqueShare = 0.25; Rig.Drive->BrakeRampInSeconds = 0.05f; }, Nothing);
	FSlopeDriveRig	  A;
	FSlopeDriveRig	  B;
	if (!A.IsReady() || !B.IsReady())
	{
		AddError(TEXT("the rigs did not come up"));
		return false;
	}
	B.Drive->BrakeMotorTorqueShare = 0.25;
	B.Drive->BrakeRampInSeconds = 0.05f;
	double	   FromA = 0.0, FromB = 0.0;
	const auto Run = [&](double Seconds, const FVector2D& Stick) {
		for (int32 Frames = FMath::RoundToInt32(Seconds / 0.0625), k = 0; k < Frames; ++k)
		{
			A.Frame(0.0625, Stick);
			B.Frame(0.0625, Stick);
		}
	};
	Run(1.5, FVector2D::ZeroVector);
	Run(3.0, FVector2D(0.0, -1.0));
	FromA = A.Robot->Up;
	FromB = B.Robot->Up;
	Run(3.0, FVector2D::ZeroVector);
	const double DistanceA = FMath::Abs(A.Robot->Up - FromA), DistanceB = FMath::Abs(B.Robot->Up - FromB);
	AddInfo(FString::Printf(TEXT("side by side: default %.3f cm (alone %.3f), gentler %.3f cm (alone %.3f)"), DistanceA * 100.0, AloneDefault.Stop.Distance * 100.0, DistanceB * 100.0,
		AloneGentle.Stop.Distance * 100.0));
	TestTrue(TEXT("the robot at the defaults stops exactly as it does alone"), DistanceA == AloneDefault.Stop.Distance);
	TestTrue(TEXT("the robot authored gentler stops exactly as it does alone"), DistanceB == AloneGentle.Stop.Distance);
	TestTrue(TEXT("and the two differ"), DistanceB > DistanceA + 0.02);
	return true;
}

// --- the emergency stop and a simulated power loss, on the made-up robot ---------------------------------------
//
// The real robot base and the real differential drive over the plant, the base ticking after the drive as on a
// robot. The plant keeps a stop itself (SetMotorStops) or, asked to be a backend that cannot, leaves it to the base.
namespace RammsDrivePlantTests
{
	/** What every physics step of a stop is checked for. */
	struct FStopWatch
	{
		double MostTorque = 0.0;
		bool   bBrakeOpen = false;
		bool   bLoopRan = false;
		/** A step on which no brake of any kind was closed and the motors held under four fifths of Pull (N.m a wheel). */
		bool   bFreeWithoutTorque = false;
		double Pull = 0.0;
		void   Watch(FSlopeDriveRig& Rig)
		{
			Rig.AfterPhysicsStep = [this, &Rig]() {
				const FSlopeRobot& R = *Rig.Robot;
				MostTorque = FMath::Max3(MostTorque, FMath::Abs(R.Torque[0]), FMath::Abs(R.Torque[1]));
				bBrakeOpen |= !R.bStopBrake[0] || !R.bStopBrake[1];
				bLoopRan |= R.Loop[0].bOn || R.Loop[1].bOn;
				for (int32 i = 0; i < 2; ++i)
				{
					if (!R.bStopBrake[i] && !R.bBraked[i] && FMath::Abs(R.Torque[i]) < 0.8 * FMath::Abs(Pull))
					{
						bFreeWithoutTorque = true;
					}
				}
			};
		}
	};

	bool ResetStop(FSlopeDriveRig& Rig, FString* OutWhy = nullptr)
	{
		FString	   Why;
		const bool bReset = Rig.Base->ResetEmergencyStop(Why);
		if (OutWhy)
		{
			*OutWhy = Why;
		}
		return bReset;
	}

	FVector2D PlaceOf(const FSlopeDriveRig& Rig)
	{
		return FVector2D(Rig.Robot->Up, Rig.Robot->Across);
	}
} // namespace RammsDrivePlantTests

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopDriveFullSpeed, "Ramms.Stop.Drive.EStopFromFullSpeed", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopDriveFullSpeed::RunTest(const FString& Parameters)
{
	FScopedDriveFixes Scope(AllFixes);
	const auto		  Nothing = [](FSlopeDriveRig&) {};
	const double	  NormalStop = TraceStop(StopCases[0], Nothing, Nothing).Stop.Distance;
	TArray<double>	  Distances;
	for (const double FrameDt : { 0.0625, 1.0 / 30.0, 1.0 / 60.0 })
	{
		FSlopeDriveRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.bTickBase = true;
		Rig.Run(1.5, FrameDt, FVector2D::ZeroVector);
		Rig.Run(3.0, FrameDt, FVector2D(0.0, 1.0));
		const double From = Rig.Robot->Up, Speed = Rig.Robot->Speed;
		Rig.Base->TriggerEmergencyStop();
		FStopWatch Watch;
		Watch.Watch(Rig);
		Rig.ResetCounts();
		// The stick held on throughout: it is not obeyed.
		Rig.Run(3.0, FrameDt, FVector2D(0.0, 1.0));
		const double Distance = Rig.Robot->Up - From;
		Distances.Add(Distance);
		AddInfo(FString::Printf(TEXT("%.1f ms frames: from %.0f cm/s stopped in %.1f cm (the normal stop: %.1f), slid %.0f cm/s at most"), FrameDt * 1000.0, Speed * 100.0, Distance * 100.0,
			NormalStop * 100.0, Rig.MostSlip * 100.0));
		TestEqual(*FString::Printf(TEXT("%.1f ms: no motor torque on any physics step of the stop, the stick held on"), FrameDt * 1000.0), Watch.MostTorque, 0.0);
		TestTrue(TEXT("...no loop ran, and both brakes were closed on every step"), !Watch.bLoopRan && !Watch.bBrakeOpen);
		TestTrue(*FString::Printf(TEXT("...it came to rest (%.4f m/s)"), Rig.Robot->Speed), FMath::Abs(Rig.Robot->Speed) < 1e-3);
		TestTrue(*FString::Printf(TEXT("...in a shorter way than the normal stop (%.1f against %.1f cm)"), Distance * 100.0, NormalStop * 100.0), Distance > 0.0 && Distance < NormalStop);
		TestTrue(TEXT("the drive says it is braking and applies nothing"), Rig.Drive->bIsBraking && Rig.Drive->GetLeftWheelState().AppliedTorque == 0.0f);
		// The reset is refused while the stick is held; taken once it has been let go and the robot is at rest.
		FString Why;
		TestFalse(TEXT("the reset is refused with the stick held"), ResetStop(Rig, &Why));
		TestTrue(*FString::Printf(TEXT("...saying what holds it (%s)"), *Why), Why.Contains(TEXT("drive input")) && Rig.Base->IsEmergencyStopped() && !Watch.bBrakeOpen);
		Rig.Run(1.0, FrameDt, FVector2D::ZeroVector);
		TestTrue(TEXT("let go, at rest: reset"), ResetStop(Rig, &Why) && !Rig.Base->IsStopActive());
	}
	TestTrue(*FString::Printf(TEXT("the stop is alike at 16, 30 and 60 frames a second (%.1f, %.1f, %.1f cm)"), Distances[0] * 100.0, Distances[1] * 100.0, Distances[2] * 100.0),
		FMath::Max3(Distances[0], Distances[1], Distances[2]) - FMath::Min3(Distances[0], Distances[1], Distances[2]) < 0.02);
	// The e-stop value is the wheels' own: a brake that asks more than the tyres grip locks and slides them; one
	// that asks less does not, and stops in a longer way.
	double	   SlidHard = 0.0, SlidSoft = 0.0, WayHard = 0.0, WaySoft = 0.0;
	const auto With = [&](float BrakeNm, double& OutSlid, double& OutWay) {
		TGuardValue<float> Figure(EStopBrakeTorqueForRig, BrakeNm);
		FSlopeDriveRig	   Rig;
		Rig.bTickBase = true;
		Rig.Run(1.5, 0.0625, FVector2D::ZeroVector);
		Rig.Run(3.0, 0.0625, FVector2D(0.0, -1.0)); // from reverse: the weight is thrown off the drive wheels
		const double From = Rig.Robot->Up;
		Rig.Base->TriggerEmergencyStop();
		Rig.ResetCounts();
		Rig.Run(3.0, 0.0625, FVector2D::ZeroVector);
		OutSlid = Rig.MostSlip;
		OutWay = FMath::Abs(Rig.Robot->Up - From);
	};
	With(300.0f, SlidHard, WayHard);
	With(30.0f, SlidSoft, WaySoft);
	AddInfo(FString::Printf(TEXT("e-stop brake 300 N.m: slid %.0f cm/s, %.1f cm; 30 N.m: slid %.1f cm/s, %.1f cm"), SlidHard * 100.0, WayHard * 100.0, SlidSoft * 100.0, WaySoft * 100.0));
	TestTrue(*FString::Printf(TEXT("a brake over what the tyres grip locks the wheels and slides (%.0f cm/s)"), SlidHard * 100.0), SlidHard > 0.2);
	TestTrue(*FString::Printf(TEXT("one under it does not (%.1f cm/s), and stops in a longer way (%.1f against %.1f cm)"), SlidSoft * 100.0, WaySoft * 100.0, WayHard * 100.0),
		SlidSoft < 0.03 && WaySoft > WayHard);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopDriveSlopes, "Ramms.Stop.Drive.NeverRollsAway", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopDriveSlopes::RunTest(const FString& Parameters)
{
	// Either stop, driving up, down and across 0, 6 and 12 deg: once at rest the robot stays put for a minute, and
	// through the reset or the restore and half a minute more -- never without a brake unless its motors hold it.
	FScopedDriveFixes Scope(AllFixes);
	for (const bool bPowerLoss : { false, true })
	{
		for (const double SlopeDeg : { 0.0, 6.0, 12.0 })
		{
			for (const double Heading : { 0.0, UE_DOUBLE_PI, 0.5 * UE_DOUBLE_PI })
			{
				if (SlopeDeg == 0.0 && Heading != 0.0)
				{
					continue;
				}
				FSlopeDriveRig Rig;
				if (!Rig.IsReady())
				{
					AddError(TEXT("the rig did not come up"));
					return false;
				}
				Rig.bTickBase = true;
				Rig.Robot->Slope = FMath::DegreesToRadians(SlopeDeg);
				Rig.Robot->Heading = Heading;
				const FString Case = FString::Printf(TEXT("%s, %.0f deg, heading %.0f deg"), bPowerLoss ? TEXT("power loss") : TEXT("e-stop"), SlopeDeg, FMath::RadiansToDegrees(Heading));
				Rig.Run(2.0, 0.0625, FVector2D::ZeroVector);
				Rig.Run(2.0, 0.0625, FVector2D(0.0, 1.0));
				FStopWatch Watch;
				if (bPowerLoss)
				{
					Rig.Base->SimulatePowerLoss();
				}
				else
				{
					Rig.Base->TriggerEmergencyStop();
				}
				Watch.Watch(Rig);
				Rig.Run(3.0, 0.0625, FVector2D::ZeroVector);
				const FVector2D Rest = PlaceOf(Rig);
				const double	Yaw = Rig.HeadingDeg();
				Rig.Run(60.0, 0.0625, FVector2D::ZeroVector);
				const double Crept = FVector2D::Distance(PlaceOf(Rig), Rest);
				TestTrue(*FString::Printf(TEXT("%s: at rest within 3 s (%.4f m/s then), and over the next minute it moves %.3f cm and turns %.3f deg"), *Case, Rig.Robot->Speed, Crept * 100.0,
							 Rig.HeadingDeg() - Yaw),
					Crept < 0.01 && FMath::Abs(Rig.HeadingDeg() - Yaw) < 0.5 && FMath::Abs(Rig.Robot->Speed) < 1e-3);
				TestTrue(*FString::Printf(TEXT("%s: no torque and both brakes closed on every step"), *Case), Watch.MostTorque == 0.0 && !Watch.bBrakeOpen && !Watch.bLoopRan);
				// Out of the stop: nothing rolls, and no wheel is ever without a brake unless its motor holds the slope's pull.
				FStopWatch After;
				After.Pull = Heading == 0.5 * UE_DOUBLE_PI ? 0.0 : 0.5 * Rig.Robot->Mass * PlantGravity * FMath::Sin(Rig.Robot->Slope) * Rig.Robot->Radius;
				After.Watch(Rig);
				if (bPowerLoss)
				{
					FString Note;
					Rig.Base->RestorePower(Note);
				}
				else
				{
					TestTrue(*FString::Printf(TEXT("%s: the reset is taken"), *Case), ResetStop(Rig));
				}
				Rig.Run(30.0, 0.0625, FVector2D::ZeroVector);
				const double Moved = FVector2D::Distance(PlaceOf(Rig), Rest);
				TestTrue(*FString::Printf(TEXT("%s: running again"), *Case), Rig.Base->GetStopState() == ERammsStopState::Running);
				TestTrue(*FString::Printf(TEXT("%s: through the %s and 30 s after it moved %.3f cm in all"), *Case, bPowerLoss ? TEXT("restore") : TEXT("reset"), Moved * 100.0), Moved < 0.015);
				TestFalse(*FString::Printf(TEXT("%s: no wheel was ever without a brake and without the torque that holds the slope"), *Case), After.bFreeWithoutTorque);
			}
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopDriveReset, "Ramms.Stop.Drive.ResetOnSlopeDoesNotRoll", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopDriveReset::RunTest(const FString& Parameters)
{
	// Stopped heading up 8 deg. The reset: the stop's brakes stay closed, the drive's own close with them, its hold
	// begins on them with the slope's pull on the motors beneath, and only that torque lifts the stop's. The robot
	// does not move; then it drives away as one that was never stopped.
	FScopedDriveFixes Scope(AllFixes);
	FSlopeDriveRig	  Rig;
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	Rig.bTickBase = true;
	Rig.Robot->Slope = FMath::DegreesToRadians(8.0);
	Rig.Run(2.0, 0.0625, FVector2D::ZeroVector);
	Rig.Run(2.0, 0.0625, FVector2D(0.0, 0.6));
	Rig.Base->TriggerEmergencyStop();
	Rig.Run(3.0, 0.0625, FVector2D::ZeroVector);
	const double Stood = Rig.Robot->Up;
	FStopWatch	 Watch;
	Watch.Pull = 0.5 * Rig.Robot->Mass * PlantGravity * FMath::Sin(Rig.Robot->Slope) * Rig.Robot->Radius;
	Watch.Watch(Rig);
	TestTrue(TEXT("reset"), ResetStop(Rig));
	TestTrue(TEXT("at the reset the stop's brakes are still closed and the drive's own are closed too"), Rig.Base->AreStopBrakesClosed() && Rig.Drive->IsParkingBrakeEngaged() && Rig.Robot->bStopBrake[0] && Rig.Robot->bStopBrake[1] && Rig.Robot->bBraked[0] && Rig.Robot->bBraked[1]);
	double Most = 0.0;
	for (int32 k = 0; k < 48; ++k)
	{
		Rig.Frame(0.0625, FVector2D::ZeroVector);
		Most = FMath::Max(Most, FMath::Abs(Rig.Robot->Up - Stood));
	}
	AddInfo(FString::Printf(TEXT("3 s after the reset on 8 deg: moved %.3f cm at most; the motors hold %.1f / %.1f N.m of the %.1f the slope asks; the stop's brakes %s"), Most * 100.0,
		Rig.Robot->Torque[0], Rig.Robot->Torque[1], Watch.Pull, Rig.Base->AreStopBrakesClosed() ? TEXT("still closed") : TEXT("lifted")));
	TestTrue(*FString::Printf(TEXT("the robot does not roll at the reset (%.3f cm)"), Most * 100.0), Most < 0.002);
	TestFalse(TEXT("no wheel was without a brake before its motor held the slope's pull"), Watch.bFreeWithoutTorque);
	TestTrue(TEXT("the drive's hold has the robot: its brakes closed, the slope's pull on the motors beneath"), Rig.Drive->IsParkingBrakeEngaged() && FMath::Abs(Rig.Robot->Torque[0] - Watch.Pull) < 0.3 * Watch.Pull);
	TestFalse(TEXT("...and with that torque the stop's own brakes have gone"), Rig.Base->AreStopBrakesClosed());
	// Away again, against one that was never stopped.
	Rig.Run(2.0, 0.0625, FVector2D(0.0, 0.6));
	FSlopeDriveRig Never;
	Never.bTickBase = true;
	Never.Robot->Slope = FMath::DegreesToRadians(8.0);
	Never.Run(4.0, 0.0625, FVector2D::ZeroVector);
	Never.Run(2.0, 0.0625, FVector2D(0.0, 0.6));
	TestTrue(*FString::Printf(TEXT("driven off, it goes as one never stopped (%.1f against %.1f cm/s after 2 s)"), Rig.Robot->Speed * 100.0, Never.Robot->Speed * 100.0),
		Rig.Robot->Speed > 0.9 * Never.Robot->Speed && !Rig.Robot->bStopBrake[0] && !Rig.Robot->bBraked[0]);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopDrivePowerLoss, "Ramms.Stop.Drive.PowerLossGivesNoTorque", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopDrivePowerLoss::RunTest(const FString& Parameters)
{
	// Held across a 6 deg slope the drive's motors carry gravity's turning moment beneath the brakes (what the
	// gravity feed would show). Power lost: nothing, on any step. Power back: cold, as at spawn.
	FScopedDriveFixes Scope(AllFixes);
	FSlopeDriveRig	  Rig;
	if (!Rig.IsReady())
	{
		AddError(TEXT("the rig did not come up"));
		return false;
	}
	Rig.bTickBase = true;
	Rig.Robot->Slope = FMath::DegreesToRadians(6.0);
	Rig.Robot->Heading = 0.5 * UE_DOUBLE_PI;
	Rig.Run(3.0, 0.0625, FVector2D::ZeroVector);
	Rig.Run(1.0, 0.0625, FVector2D(0.0, 0.5)); // driving across it: the loops carry the turning moment
	const double Before = FMath::Max(FMath::Abs(Rig.Robot->Torque[0]), FMath::Abs(Rig.Robot->Torque[1]));
	Rig.Base->SimulatePowerLoss();
	FStopWatch Watch;
	Watch.Watch(Rig);
	// (The stick held on through the power loss.)
	Rig.Run(5.0, 0.0625, FVector2D(0.0, 0.5));
	TestTrue(*FString::Printf(TEXT("the motors were working before (%.1f N.m)"), Before), Before > 2.0);
	TestEqual(TEXT("no power: no torque on any step, whatever the stick asks"), Watch.MostTorque, 0.0);
	TestTrue(TEXT("...no loop, the brakes closed"), !Watch.bLoopRan && !Watch.bBrakeOpen && Rig.Base->IsPowerLost());
	// A restore with the stick held is accepted and waits.
	FString Note;
	TestTrue(TEXT("a restore is accepted with the stick held"), Rig.Base->RestorePower(Note));
	Rig.Run(2.0, 0.0625, FVector2D(0.0, 0.5));
	TestTrue(*FString::Printf(TEXT("...and waits for it (%s)"), *Note), Rig.Base->IsPowerLost() && Rig.Base->IsPowerRestorePending() && Watch.MostTorque == 0.0);
	const FVector2D Rest = PlaceOf(Rig);
	// Let go: power comes back by itself, and the drive starts cold: its first second on the brakes with no torque,
	// as at spawn, then its hold.
	double FirstSecondTorque = 0.0;
	int32  Frames = 0, RestoredAt = -1;
	for (; Frames < 64; ++Frames)
	{
		Rig.Frame(0.0625, FVector2D::ZeroVector);
		if (RestoredAt < 0 && !Rig.Base->IsPowerLost())
		{
			RestoredAt = Frames;
			Watch.MostTorque = 0.0;
		}
		if (RestoredAt >= 0 && Frames - RestoredAt < 14)
		{
			FirstSecondTorque = FMath::Max(FirstSecondTorque, Watch.MostTorque);
		}
	}
	// (This input reaches the drive directly, not through the control surface: its quiet time is waited out all the
	// same -- the stick at centre for FRammsStopSettings::ResetQuietSeconds -- and the robot is at rest, which it has
	// been.)
	TestTrue(*FString::Printf(TEXT("power came back by itself %.2f s after the stick was let go, its quiet time waited out"), RestoredAt * 0.0625),
		RestoredAt >= 0 && (RestoredAt + 1) * 0.0625 >= Rig.Base->StopSettings.ResetQuietSeconds - 1e-6 && RestoredAt <= 7);
	TestTrue(*FString::Printf(TEXT("the drive's first second is the spawn's: braked, no torque (%.2f N.m)"), FirstSecondTorque), FirstSecondTorque == 0.0 && Rig.Drive->IsParkingBrakeEngaged());
	Rig.Run(30.0, 0.0625, FVector2D::ZeroVector);
	TestTrue(*FString::Printf(TEXT("and it stays put (%.3f cm in all)"), FVector2D::Distance(PlaceOf(Rig), Rest) * 100.0), FVector2D::Distance(PlaceOf(Rig), Rest) < 0.01);
	Rig.Run(2.0, 0.0625, FVector2D(0.0, 0.5));
	TestTrue(*FString::Printf(TEXT("driven, it goes (%.1f cm/s)"), Rig.Robot->Speed * 100.0), Rig.Robot->Speed > 0.2 && !Rig.Base->AreStopBrakesClosed());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopDriveStates, "Ramms.Stop.Drive.EStopInEveryDriveState", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopDriveStates::RunTest(const FString& Parameters)
{
	FScopedDriveFixes Scope(AllFixes);
	struct FState
	{
		const TCHAR*					 Name;
		TFunction<void(FSlopeDriveRig&)> Reach;
	};
	const double Dt = 0.0625;
	const FState States[] = {
		{ TEXT("the spawn's second"), [=](FSlopeDriveRig& Rig) { Rig.Run(0.3, Dt, FVector2D::ZeroVector); } },
		{ TEXT("held on its brakes"), [=](FSlopeDriveRig& Rig) { Rig.Run(4.0, Dt, FVector2D::ZeroVector); } },
		{ TEXT("accelerating"), [=](FSlopeDriveRig& Rig) {
			 Rig.Run(2.0, Dt, FVector2D::ZeroVector);
			 Rig.Run(0.25, Dt, FVector2D(0.0, 1.0));
		 } },
		{ TEXT("cruising"), [=](FSlopeDriveRig& Rig) {
			 Rig.Run(2.0, Dt, FVector2D::ZeroVector);
			 Rig.Run(3.0, Dt, FVector2D(0.0, 1.0));
		 } },
		{ TEXT("reversing"), [=](FSlopeDriveRig& Rig) {
			 Rig.Run(2.0, Dt, FVector2D::ZeroVector);
			 Rig.Run(3.0, Dt, FVector2D(0.0, -1.0));
		 } },
		{ TEXT("in the normal stop's ramp-in"), [=](FSlopeDriveRig& Rig) {
			 Rig.Run(2.0, Dt, FVector2D::ZeroVector);
			 Rig.Run(3.0, Dt, FVector2D(0.0, 1.0));
			 Rig.Frame(Dt, FVector2D::ZeroVector);
		 } },
		{ TEXT("braking to rest"), [=](FSlopeDriveRig& Rig) {
			 Rig.Run(2.0, Dt, FVector2D::ZeroVector);
			 Rig.Run(3.0, Dt, FVector2D(0.0, 1.0));
			 Rig.Run(0.25, Dt, FVector2D::ZeroVector);
		 } },
		{ TEXT("a standing turn"), [=](FSlopeDriveRig& Rig) {
			 Rig.Run(2.0, Dt, FVector2D::ZeroVector);
			 Rig.Run(2.0, Dt, FVector2D(1.0, 0.0));
		 } },
		{ TEXT("letting go of a hold"), [=](FSlopeDriveRig& Rig) {
			 Rig.Run(4.0, Dt, FVector2D::ZeroVector);
			 Rig.Frame(Dt, FVector2D(0.0, 0.5));
		 } },
		{ TEXT("held for a stance"), [=](FSlopeDriveRig& Rig) {
			 Rig.Run(4.0, Dt, FVector2D::ZeroVector);
			 Rig.Drive->HoldForStance(true);
			 Rig.Run(0.5, Dt, FVector2D::ZeroVector);
		 } },
	};
	for (const double SlopeDeg : { 0.0, 6.0 })
	{
		for (const FState& State : States)
		{
			FSlopeDriveRig Rig;
			if (!Rig.IsReady())
			{
				AddError(TEXT("the rig did not come up"));
				return false;
			}
			Rig.bTickBase = true;
			Rig.Robot->Slope = FMath::DegreesToRadians(SlopeDeg);
			State.Reach(Rig);
			Rig.Base->TriggerEmergencyStop();
			// Fired again, and a frame the clock does not advance over: nothing changes.
			Rig.Base->TriggerEmergencyStop();
			FStopWatch Watch;
			Watch.Watch(Rig);
			Rig.Drive->TickComponent(0.0f, LEVELTICK_All, nullptr);
			Rig.Run(3.0, Dt, FVector2D::ZeroVector);
			const FVector2D Rest = PlaceOf(Rig);
			Rig.Run(10.0, Dt, FVector2D::ZeroVector);
			const FString Case = FString::Printf(TEXT("%s on %.0f deg"), State.Name, SlopeDeg);
			TestTrue(*FString::Printf(TEXT("%s: no torque (%.2f), no loop, brakes closed on every step"), *Case, Watch.MostTorque), Watch.MostTorque == 0.0 && !Watch.bLoopRan && !Watch.bBrakeOpen);
			TestTrue(*FString::Printf(TEXT("%s: at rest in 3 s and still there 10 s on (%.3f cm)"), *Case, FVector2D::Distance(PlaceOf(Rig), Rest) * 100.0),
				FMath::Abs(Rig.Robot->Speed) < 1e-3 && FMath::Abs(Rig.Robot->YawRate) < 1e-3 && FVector2D::Distance(PlaceOf(Rig), Rest) < 0.005);
			Rig.Drive->HoldForStance(false);
			TestTrue(*FString::Printf(TEXT("%s: the reset is taken"), *Case), ResetStop(Rig));
			Rig.Run(5.0, Dt, FVector2D::ZeroVector);
			TestTrue(*FString::Printf(TEXT("%s: 5 s after the reset it has moved %.3f cm"), *Case, FVector2D::Distance(PlaceOf(Rig), Rest) * 100.0), FVector2D::Distance(PlaceOf(Rig), Rest) < 0.015);
			Rig.Run(2.0, Dt, FVector2D(0.0, 1.0));
			TestTrue(*FString::Printf(TEXT("%s: and drives away (%.1f cm/s)"), *Case, Rig.Robot->Speed * 100.0), Rig.Robot->Speed > 0.3 && !Rig.Base->AreStopBrakesClosed());
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsStopDriveChair, "Ramms.Stop.Drive.ChairLikeBackend", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsStopDriveChair::RunTest(const FString& Parameters)
{
	// A backend that keeps no stop and holds no wheel with torque (it parks on its brakes): the robot base carries
	// the stop out with the calls it has -- the wheels' motors at nothing, their one brake closed -- and a
	// controller releasing its own brake request does not open it.
	FScopedDriveFixes Scope(AllFixes);
	for (const bool bPowerLoss : { false, true })
	{
		FSlopeDriveRig Rig;
		if (!Rig.IsReady())
		{
			AddError(TEXT("the rig did not come up"));
			return false;
		}
		Rig.bTickBase = true;
		Rig.Robot->bKeepsStops = false;
		Rig.Robot->bSimulatesJoints = false;
		Rig.Robot->bReportsGround = false;
		Rig.Robot->Slope = FMath::DegreesToRadians(5.0);
		Rig.Run(2.0, 0.0625, FVector2D::ZeroVector);
		Rig.Run(3.0, 0.0625, FVector2D(0.0, 1.0));
		if (bPowerLoss)
		{
			Rig.Base->SimulatePowerLoss();
		}
		else
		{
			Rig.Base->TriggerEmergencyStop();
		}
		double Most = 0.0;
		bool   bOpen = false;
		Rig.AfterPhysicsStep = [&]() {
			Most = FMath::Max3(Most, FMath::Abs(Rig.Robot->Torque[0]), FMath::Abs(Rig.Robot->Torque[1]));
			bOpen |= !Rig.Robot->bBraked[0] || !Rig.Robot->bBraked[1];
		};
		Rig.Run(3.0, 0.0625, FVector2D(0.0, 1.0)); // the stick held on
		const FVector2D Rest = PlaceOf(Rig);
		Rig.Run(30.0, 0.0625, FVector2D::ZeroVector);
		const TCHAR* Kind = bPowerLoss ? TEXT("power loss") : TEXT("e-stop");
		TestTrue(*FString::Printf(TEXT("%s: the wheels' motors at nothing (%.2f N.m), their brakes closed throughout"), Kind, Most), Most == 0.0 && !bOpen && Rig.Robot->StopCalls == 0);
		TestTrue(*FString::Printf(TEXT("%s: it stays put on the slope (%.3f cm in 30 s)"), Kind, FVector2D::Distance(PlaceOf(Rig), Rest) * 100.0), FVector2D::Distance(PlaceOf(Rig), Rest) < 0.01);
		if (bPowerLoss)
		{
			FString Note;
			Rig.Base->RestorePower(Note);
			Rig.Run(1.5, 0.0625, FVector2D::ZeroVector);
		}
		else
		{
			TestTrue(TEXT("reset"), ResetStop(Rig));
		}
		TestTrue(*FString::Printf(TEXT("%s: running again, the brakes still closed"), Kind), Rig.Base->GetStopState() == ERammsStopState::Running && Rig.Base->AreStopBrakesClosed() && !bOpen);
		Rig.Run(10.0, 0.0625, FVector2D::ZeroVector);
		TestTrue(*FString::Printf(TEXT("%s: 10 s on, still braked and still there (%.3f cm)"), Kind, FVector2D::Distance(PlaceOf(Rig), Rest) * 100.0),
			!bOpen && FVector2D::Distance(PlaceOf(Rig), Rest) < 0.01);
		Rig.AfterPhysicsStep = nullptr;
		Rig.Run(2.0, 0.0625, FVector2D(0.0, 1.0));
		TestTrue(*FString::Printf(TEXT("%s: driven, the brakes open and it goes (%.1f cm/s)"), Kind, Rig.Robot->Speed * 100.0),
			Rig.Robot->Speed > 0.2 && !Rig.Robot->bBraked[0] && !Rig.Robot->bBraked[1] && !Rig.Base->AreStopBrakesClosed());
	}
	return true;
}

// Catches: a holonomic stop's bounds (RammsDrive::PlanarBrakingDecel) that do not follow from what the robot stands
// on: the supports behind the travel keeping their share of their load, the driven tyres their share of their grip, the
// turn the grip at the furthest wheel -- in whichever direction it travels -- and none on its edge already.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FRammsDrivePlanarStopBounds, "Ramms.Drive.Holonomic.StopBounds", EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FRammsDrivePlanarStopBounds::RunTest(const FString& Parameters)
{
	// 100 kg, its centre of mass 50 cm up over the middle of four wheels 60 cm apart along it and 50 across, each
	// bearing a quarter, their tyres' friction 1.
	FRammsGroundSupport G;
	G.MassKg = 100.0f;
	G.CentreOfMass = FVector(0.0, 0.0, 50.0);
	for (const FVector& At : { FVector(30.0, 25.0, 0.0), FVector(30.0, -25.0, 0.0), FVector(-30.0, 25.0, 0.0), FVector(-30.0, -25.0, 0.0) })
	{
		FRammsWheelGround& W = G.Wheels.AddDefaulted_GetRef();
		W.bBearing = true;
		W.NormalForceN = 245.25f;
		W.Point = At;
		W.Friction = 1.0f;
	}
	const RammsDrive::FPlanarBrakingBound Ahead = RammsDrive::PlanarBrakingDecel(G, FVector::ForwardVector, 0.8, 0.8);
	// 0.8 x 490.5 N behind x 60 cm / (100 kg x 50 cm) = 4.71 m/s^2; the grip 0.8 x 981 / 100 = 7.85.
	TestTrue(*FString::Printf(TEXT("braking ahead: the supports behind bind (%.1f cm/s^2, 470.9)"), Ahead.DecelCmS2), FMath::IsNearlyEqual(Ahead.DecelCmS2, 470.88, 0.5) && Ahead.bByPitch);
	const RammsDrive::FPlanarBrakingBound Side = RammsDrive::PlanarBrakingDecel(G, FVector::RightVector, 0.8, 0.8);
	TestTrue(*FString::Printf(TEXT("braking sideways: across the narrower track (%.1f cm/s^2, 392.4)"), Side.DecelCmS2), FMath::IsNearlyEqual(Side.DecelCmS2, 392.4, 0.5) && Side.bByPitch);
	TestTrue(*FString::Printf(TEXT("the turn: the grip at the furthest wheel (%.0f deg/s^2)"), Ahead.YawDecelDegS2), FMath::IsNearlyEqual(Ahead.YawDecelDegS2, FMath::RadiansToDegrees(0.8 * 9.81 * 100.0 / FMath::Sqrt(30.0 * 30.0 + 25.0 * 25.0)), 1.0));
	// A turn on the spot: no way over the ground, the same yaw bound all the same, and no linear one.
	{
		const RammsDrive::FPlanarBrakingBound Spot = RammsDrive::PlanarBrakingDecel(G, FVector::ZeroVector, 0.8, 0.8);
		TestTrue(*FString::Printf(TEXT("turning on the spot: the yaw bound as moving (%.0f deg/s^2 against %.0f)"), Spot.YawDecelDegS2, Ahead.YawDecelDegS2),
			FMath::IsNearlyEqual(Spot.YawDecelDegS2, Ahead.YawDecelDegS2, 1e-6) && Spot.YawDecelDegS2 > 0.0);
		TestTrue(TEXT("...and no linear bound"), Spot.DecelCmS2 < 0.0);
	}
	// Omni wheels push only along their roll directions: rollers at 45 deg to the chassis (an X), braking along a body
	// axis, each wheel's grip counts by cos 45 deg (0.71 of sum(mu N)); turning, by how its roll direction lies along its
	// contact's way about the centre of mass.
	{
		TArray<FVector> Rolls;
		for (const FRammsWheelGround& W : G.Wheels)
		{
			// (Each roll direction at 45 deg to forward, tangent-ish in an X: (1, -1) at front right and back left, (1, 1) else.)
			Rolls.Add(FVector(1.0, (W.Point.X > 0.0) == (W.Point.Y > 0.0) ? -1.0 : 1.0, 0.0).GetSafeNormal());
		}
		FRammsGroundSupport GLow = G;
		GLow.CentreOfMass.Z = 20.0; // the grip binds (784.8 cm/s^2 with grip alike every way)
		const RammsDrive::FPlanarBrakingBound Omni = RammsDrive::PlanarBrakingDecel(GLow, FVector::ForwardVector, 0.8, 0.8, FVector::UpVector, Rolls);
		TestTrue(*FString::Printf(TEXT("45 deg rollers, braking ahead: the grip x cos 45 (%.1f cm/s^2, 554.9)"), Omni.DecelCmS2),
			FMath::IsNearlyEqual(Omni.DecelCmS2, 784.8 * UE_INV_SQRT_2, 0.5) && !Omni.bByPitch);
		const RammsDrive::FPlanarBrakingBound Diagonal = RammsDrive::PlanarBrakingDecel(GLow, FVector(1.0, 1.0, 0.0), 0.8, 0.8, FVector::UpVector, Rolls);
		TestTrue(*FString::Printf(TEXT("...along a roll direction: half the wheels push fully, half not at all (%.1f cm/s^2, 392.4)"), Diagonal.DecelCmS2),
			FMath::IsNearlyEqual(Diagonal.DecelCmS2, 0.5 * 784.8, 0.5));
		// The turn: each wheel's contact goes about the centre of mass at right angles to its offset; its roll direction
		// lies along that by |roll . (up x offset)|.
		double Share = 0.0;
		for (int32 i = 0; i < G.Wheels.Num(); ++i)
		{
			const FVector Flat(G.Wheels[i].Point.X, G.Wheels[i].Point.Y, 0.0);
			Share += 0.25 * FMath::Abs(FVector::DotProduct(Rolls[i], FVector::CrossProduct(FVector::UpVector, Flat.GetSafeNormal())));
		}
		const RammsDrive::FPlanarBrakingBound OmniSpot = RammsDrive::PlanarBrakingDecel(GLow, FVector::ZeroVector, 0.8, 0.8, FVector::UpVector, Rolls);
		TestTrue(*FString::Printf(TEXT("...turning on the spot: the grip by each roll direction's share of the turn (%.0f deg/s^2, %.0f)"), OmniSpot.YawDecelDegS2,
					 Share * Ahead.YawDecelDegS2),
			FMath::IsNearlyEqual(OmniSpot.YawDecelDegS2, Share * Ahead.YawDecelDegS2, 0.5) && Share < 0.999);
		TestTrue(TEXT("roll directions not one per wheel: the grip alike every way"),
			FMath::IsNearlyEqual(RammsDrive::PlanarBrakingDecel(GLow, FVector::ForwardVector, 0.8, 0.8, FVector::UpVector, TArray<FVector>{ FVector::ForwardVector }).DecelCmS2, 784.8, 0.5));
	}
	// Lower down, the grip binds first.
	G.CentreOfMass.Z = 20.0;
	const RammsDrive::FPlanarBrakingBound Low = RammsDrive::PlanarBrakingDecel(G, FVector::ForwardVector, 0.8, 0.8);
	TestTrue(*FString::Printf(TEXT("a low centre of mass: the tyres bind (%.1f cm/s^2, 784.8)"), Low.DecelCmS2), FMath::IsNearlyEqual(Low.DecelCmS2, 784.8, 0.5) && !Low.bByPitch);
	// Already on its front wheels: nothing behind bears, no braking may throw it further.
	G.CentreOfMass.Z = 50.0;
	G.Wheels[2].NormalForceN = G.Wheels[3].NormalForceN = 0.0f;
	G.Wheels[2].bBearing = G.Wheels[3].bBearing = false;
	const RammsDrive::FPlanarBrakingBound Edge = RammsDrive::PlanarBrakingDecel(G, FVector::ForwardVector, 0.8, 0.8);
	TestTrue(*FString::Printf(TEXT("on its edge already: no braking that way (%.1f)"), Edge.DecelCmS2), Edge.DecelCmS2 == 0.0 && Edge.bByPitch);
	TestTrue(TEXT("nothing to say with no mass"), RammsDrive::PlanarBrakingDecel(FRammsGroundSupport(), FVector::ForwardVector).DecelCmS2 < 0.0);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
