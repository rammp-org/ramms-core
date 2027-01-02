// Copyright Epic Games, Inc. All Rights Reserved.

#include "RammsDriveHandOver.h"

#include "HAL/IConsoleManager.h"
#include "RammsRobotBaseComponent.h"

static TAutoConsoleVariable<int32> CVarRammsDriveHoldWhenIdle(
	TEXT("ramms.Drive.HoldWhenIdle"),
	1,
	TEXT("Drive modes: hold the robot still with no input where their bHoldWhenIdle is on (1, the default), or never (0:\n")
		TEXT("development A/B runs only; the modes then leave their wheels to the control mode as before the hold)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsDriveHoldBrakes(
	TEXT("ramms.Drive.HoldBrakes"),
	1,
	TEXT("Drive modes holding the robot still (the differential and holonomic drives, the curb crossing's holds): close\n")
		TEXT("the wheels' brakes once the hold has it at rest, where the backend has them (1, the default), or hold with\n")
			TEXT("torque alone (0: development A/B runs only)."),
	ECVF_Default);

static TAutoConsoleVariable<int32> CVarRammsDriveFixes(
	TEXT("ramms.Drive.Fixes"),
	15,
	TEXT("The differential drive's later behaviours, as bits (all on by default; development A/B runs only):\n")
		TEXT("1 the torque hold's error terms against its target where the wheel was read, its ramp-in over the tick;\n")
			TEXT("2 the hold's and the speed loop's rate terms run at the physics rate where the backend runs one;\n")
				TEXT("4 the slope's loads fed forward and carried across a hold's release;\n")
					TEXT("8 the hold's braking kept within what the drive wheels grip."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarRammsDriveBrakePitchShare(
	TEXT("ramms.Drive.BrakePitchShare"),
	-1.0f,
	TEXT("The differential drive's hold, braking the way that throws the weight onto the drive wheels themselves (development\n")
		TEXT("A/B runs only): the share of the load on the robot's other supports that the braking may take off them. Under 0\n")
			TEXT("(the default): the built-in share. 0: braking is not kept within it."),
	ECVF_Default);

static TAutoConsoleVariable<float> CVarRammsDriveBrakeTorqueShare(
	TEXT("ramms.Drive.BrakeTorqueShare"),
	0.0f,
	TEXT("The differential drive's hold (development A/B runs only): the share of the actuators' torque its target's braking\n")
		TEXT("may ask for at most, the rest left to the loop. 0 or less (the default): the built-in share; at most 1."),
	ECVF_Default);

namespace RammsDrive
{
	int32 DriveFixes()
	{
		return CVarRammsDriveFixes.GetValueOnGameThread();
	}

	FDriveGround ReduceGround(const FRammsGroundSupport& Support, const FVector& Up)
	{
		FDriveGround G;
		if (Support.Wheels.Num() < 2 || Support.MassKg <= 0.0f)
		{
			return G;
		}
		const FRammsWheelGround& Left = Support.Wheels[0];
		const FRammsWheelGround& Right = Support.Wheels[1];
		if (!Left.bBearing || !Right.bBearing)
		{
			return G;
		}
		const FVector Mid = 0.5 * (Left.Point + Right.Point);
		const FVector Across = Right.Point - Left.Point;
		const double  TrackCm = Across.Size();
		if (TrackCm < 1.0)
		{
			return G;
		}
		const FVector Lateral = Across / TrackCm;
		// The ground under the drive wheels: the surface the two of them bear on
		// (their contacts' normals, by load), taken square to the line between
		// their bearing points -- that line's own tilt is the ground's fall
		// across the robot. No plane is fitted through where the rest of the
		// robot bears: the rest need not stand on the drive wheels' plane.
		const FVector Bearing = FMath::Max(Left.NormalForceN, 0.0f) * Left.Normal.GetSafeNormal() + FMath::Max(Right.NormalForceN, 0.0f) * Right.Normal.GetSafeNormal();
		FVector		  Normal = Bearing - FVector::DotProduct(Bearing, Lateral) * Lateral;
		if (!Normal.Normalize())
		{
			return G; // the backend gives no surface for them
		}
		const FVector UpUnit = Up.GetSafeNormal();
		if (FVector::DotProduct(Normal, UpUnit) < FMath::Cos(FMath::DegreesToRadians(FDriveGround::MaxSlopeDeg)))
		{
			return G;
		}
		// Ahead: across the ground, square to the drive wheels' line (the engine's
		// axes: ahead is right cross up).
		const FVector	 Ahead = FVector::CrossProduct(Lateral, Normal).GetSafeNormal();
		constexpr double Gravity = 9.81;
		const double	 Weight = Support.MassKg * Gravity;
		const FVector	 Pull = -UpUnit * Weight; // N
		const FVector	 Arm = (Support.CentreOfMass - Mid) / 100.0;
		// The surfaces' push on the robot (each along its own normal) and its
		// moment about the drive wheels' midpoint: on one plane neither has a
		// part along the robot's way or about the ground's normal. A drive wheel
		// counts with the surface it stands on itself (the two on a twist, one
		// climbing and one falling, are pushed against each other); another body
		// only where its surface is ground like the drive wheels' (within
		// FDriveGround::MaxOtherSlopeDeg of it), not an edge or a face it is
		// pushed against.
		FVector		 Push = FVector::ZeroVector;
		FVector		 PushMoment = FVector::ZeroVector;
		const double OtherCos = FMath::Cos(FMath::DegreesToRadians(FDriveGround::MaxOtherSlopeDeg));
		const auto	 AddPush = [&](const FRammsWheelGround& Body, bool bDriveWheel) {
			  const FVector Surface = Body.Normal.GetSafeNormal();
			  if (!Body.bBearing || Body.NormalForceN <= 0.0f || Surface.IsNearlyZero())
			  {
				  return; // (no surface given: taken as the drive wheels')
			  }
			  if (!bDriveWheel && FVector::DotProduct(Surface, Normal) < OtherCos)
			  {
				  return;
			  }
			  const FVector Force = static_cast<double>(Body.NormalForceN) * Surface;
			  Push += Force;
			  PushMoment += FVector::CrossProduct((Body.Point - Mid) / 100.0, Force);
		};
		AddPush(Left, true);
		AddPush(Right, true);
		// The rest of the robot, each side of the drive wheels' line on its own.
		constexpr double MinArmCm = 5.0;
		double			 AheadMoment = 0.0, BehindMoment = 0.0, AllMoment = 0.0, AllLoad = 0.0;
		for (const FRammsWheelGround& Other : Support.Others)
		{
			if (!Other.bBearing || Other.NormalForceN <= 0.0f)
			{
				continue;
			}
			AddPush(Other, false);
			const double Along = FVector::DotProduct(Other.Point - Mid, Ahead); // cm ahead of the line
			AllLoad += Other.NormalForceN;
			AllMoment += Other.NormalForceN * Along;
			if (Along > MinArmCm)
			{
				G.OtherAheadN += Other.NormalForceN;
				AheadMoment += Other.NormalForceN * Along;
			}
			else if (Along < -MinArmCm)
			{
				G.OtherBehindN += Other.NormalForceN;
				BehindMoment -= Other.NormalForceN * Along;
			}
		}
		G.OtherAheadM = G.OtherAheadN > 0.0 ? AheadMoment / G.OtherAheadN / 100.0 : 0.0;
		G.OtherBehindM = G.OtherBehindN > 0.0 ? BehindMoment / G.OtherBehindN / 100.0 : 0.0;
		G.SupportBehindM = AllLoad > 0.0 ? -AllMoment / AllLoad / 100.0 : 0.0;
		G.MassKg = Support.MassKg;
		G.AlongForceN = FVector::DotProduct(Pull + Push, Ahead);
		G.NormalWeightN = -FVector::DotProduct(Pull, Normal);
		// The moment about the ground's normal through the drive wheels' midpoint,
		// held by the two wheels' forces half a track either side: a force F ahead
		// at the right wheel turns the robot by -F track / 2 about that normal
		// (right cross ahead is down), at the left by +F track / 2.
		const double Moment = FVector::DotProduct(Normal, FVector::CrossProduct(Arm, Pull) + PushMoment);
		G.TurnForceN = 2.0 * Moment / (TrackCm / 100.0);
		G.CentreAheadM = FVector::DotProduct(Arm, Ahead);
		G.CentreHeightM = FVector::DotProduct(Arm, Normal);
		G.CentreRightM = FVector::DotProduct(Arm, Lateral);
		G.TrackM = TrackCm / 100.0;
		G.LeftLoadN = Left.NormalForceN;
		G.RightLoadN = Right.NormalForceN;
		G.Friction = (Left.Friction > 0.0f && Right.Friction > 0.0f) ? FMath::Min(Left.Friction, Right.Friction) : 0.0;
		G.GradeDeg = FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(FVector::DotProduct(Ahead, UpUnit), -1.0, 1.0)));
		G.CrossFallDeg = -FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(FVector::DotProduct(Lateral, UpUnit), -1.0, 1.0)));
		G.bValid = true;
		return G;
	}

	FVector2D GravityWheelTorques(const FDriveGround& Ground, double RadiusCm)
	{
		if (!Ground.bValid || RadiusCm <= 0.0)
		{
			return FVector2D::ZeroVector;
		}
		const double Radius = RadiusCm / 100.0;
		double		 Left = Radius * 0.5 * (-Ground.AlongForceN - Ground.TurnForceN);
		double		 Right = Radius * 0.5 * (-Ground.AlongForceN + Ground.TurnForceN);
		if (Ground.Friction > 0.0)
		{
			// No more than each tyre grips: fed more, a wheel would only spin.
			const double MostLeft = Ground.Friction * FMath::Max(Ground.LeftLoadN, 0.0) * Radius;
			const double MostRight = Ground.Friction * FMath::Max(Ground.RightLoadN, 0.0) * Radius;
			Left = FMath::Clamp(Left, -MostLeft, MostLeft);
			Right = FMath::Clamp(Right, -MostRight, MostRight);
		}
		return FVector2D(Left, Right);
	}

	void GravityWheelForces(TConstArrayView<FSupportWheel> Wheels, const FVector& Ahead, TArray<double>& OutForces, bool bAlong)
	{
		OutForces.Init(0.0, Wheels.Num());
		const FVector Up = FVector::UpVector;
		const FVector F = FVector(Ahead.X, Ahead.Y, 0.0).GetSafeNormal();
		if (F.IsNearlyZero())
		{
			return;
		}
		// Each surface's push on its wheel, the level part: N times the normal's
		// level part, which points downhill; the wheels' traction is its opposite.
		auto Level = [](const FSupportWheel& W) {
			const double K = FMath::Sqrt(1.0 + W.Gradient.SizeSquared());
			return FVector(-W.Gradient.X, -W.Gradient.Y, 0.0) * (W.NormalForceN / K);
		};
		// Where the sideways part is held: the wheels that hold sideways, by their loads.
		FVector Centre = FVector::ZeroVector;
		double	Holding = 0.0, Driving = 0.0;
		FVector DrivenCentre = FVector::ZeroVector;
		for (const FSupportWheel& W : Wheels)
		{
			if (W.NormalForceN <= 0.0)
			{
				continue;
			}
			if (W.bHoldsSideways)
			{
				Centre += W.Point * W.NormalForceN;
				Holding += W.NormalForceN;
			}
			if (W.bDriven)
			{
				DrivenCentre += W.Point * W.NormalForceN;
				Driving += W.NormalForceN;
			}
		}
		if (Driving <= 0.0)
		{
			return;
		}
		Centre = Holding > 0.0 ? Centre / Holding : DrivenCentre / Driving;
		// What the driven wheels must give: the force along Ahead, and the moment
		// about the vertical through Centre (the sideways part acts there).
		double Along = 0.0, Moment = 0.0;
		for (const FSupportWheel& W : Wheels)
		{
			if (W.NormalForceN <= 0.0)
			{
				continue;
			}
			const FVector Push = Level(W);
			Along -= FVector::DotProduct(Push, F);
			Moment -= FVector::DotProduct(Up, FVector::CrossProduct((W.Point - Centre) / 100.0, Push));
		}
		if (!bAlong)
		{
			// (The moment alone: nothing asked along the way.)
			Along = 0.0;
		}
		// Least forces weighed by load: F_i = N_i (a + b m_i), m_i the moment a unit force ahead at wheel i gives.
		double								SN = 0.0, SNm = 0.0, SNmm = 0.0;
		TArray<double, TInlineAllocator<8>> Arm;
		Arm.Init(0.0, Wheels.Num());
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			const FSupportWheel& W = Wheels[i];
			if (!W.bDriven || W.NormalForceN <= 0.0)
			{
				continue;
			}
			Arm[i] = FVector::DotProduct(Up, FVector::CrossProduct((W.Point - Centre) / 100.0, F));
			SN += W.NormalForceN;
			SNm += W.NormalForceN * Arm[i];
			SNmm += W.NormalForceN * Arm[i] * Arm[i];
		}
		const double Det = SN * SNmm - SNm * SNm;
		// (Driven wheels all in one line along Ahead cannot hold a moment: the force alone.)
		const bool	 bTurn = Det > 1e-4 * SN * SN;
		const double A = bTurn ? (Along * SNmm - Moment * SNm) / Det : Along / SN;
		const double B = bTurn ? (Moment * SN - Along * SNm) / Det : 0.0;
		for (int32 i = 0; i < Wheels.Num(); ++i)
		{
			const FSupportWheel& W = Wheels[i];
			if (W.bDriven && W.NormalForceN > 0.0)
			{
				OutForces[i] = W.NormalForceN * (A + B * Arm[i]);
			}
		}
	}

	void GravityTurnForces(TConstArrayView<FVector> DrivenPoints, const FVector& HeldAt, const FVector& CentreOfMass, double MassKg, const FVector2D& Gradient,
		const FVector& Ahead, TArray<double>& OutForces)
	{
		OutForces.Init(0.0, DrivenPoints.Num());
		const FVector Up = FVector::UpVector;
		const FVector F = FVector(Ahead.X, Ahead.Y, 0.0).GetSafeNormal();
		if (F.IsNearlyZero() || MassKg <= 0.0 || DrivenPoints.Num() < 2)
		{
			return;
		}
		// Gravity's pull along the ground, its level part: the weight times the
		// surface's fall, downhill (the surface bears the rest).
		constexpr double Gravity = 9.81;
		const FVector	 Pull = FVector(-Gradient.X, -Gradient.Y, 0.0) * (MassKg * Gravity / (1.0 + Gradient.SizeSquared()));
		// What the wheels must give about the vertical through HeldAt: against the pull's own moment there.
		const double Moment = -FVector::DotProduct(Up, FVector::CrossProduct((CentreOfMass - HeldAt) / 100.0, Pull));
		// The least forces that sum to nothing and give it: F_i = b (m_i - mean m), m_i the moment of a unit force ahead at wheel i.
		TArray<double, TInlineAllocator<8>> Arm;
		double								Mean = 0.0;
		for (const FVector& Point : DrivenPoints)
		{
			Arm.Add(FVector::DotProduct(Up, FVector::CrossProduct((Point - HeldAt) / 100.0, F)));
			Mean += Arm.Last();
		}
		Mean /= DrivenPoints.Num();
		double Spread = 0.0;
		for (const double M : Arm)
		{
			Spread += FMath::Square(M - Mean);
		}
		// (All in one line along Ahead, within a centimetre: no moment to be had.)
		if (Spread < 1e-4)
		{
			return;
		}
		for (int32 i = 0; i < DrivenPoints.Num(); ++i)
		{
			OutForces[i] = Moment * (Arm[i] - Mean) / Spread;
		}
	}

	double AccelerationTurnForce(const FDriveGround& Ground, double NetForceN)
	{
		if (!Ground.bValid || Ground.TrackM <= 0.0)
		{
			return 0.0;
		}
		// F_left (y + track / 2) + F_right (y - track / 2) = 0 with F_left + F_right = Net.
		return 2.0 * Ground.CentreRightM * NetForceN / Ground.TrackM;
	}

	double BrakingPitchShareNow(double Authored)
	{
		const float Set = CVarRammsDriveBrakePitchShare.GetValueOnGameThread();
		return Set < 0.0f ? FMath::Clamp(Authored, 0.0, 2.0) : static_cast<double>(Set);
	}

	double TorqueDecelShareNow(double Authored)
	{
		const float Set = CVarRammsDriveBrakeTorqueShare.GetValueOnGameThread();
		return Set <= 0.0f ? FMath::Clamp(Authored, 0.05, 1.0) : FMath::Min(static_cast<double>(Set), 1.0);
	}

	double GripBrakingDecel(const FDriveGround& Ground, double TravelSign, double GripShare, double PitchShare)
	{
		if (!Ground.bValid || Ground.MassKg <= 0.0 || TravelSign == 0.0 || Ground.NormalWeightN <= 0.0)
		{
			return -1.0;
		}
		// Braking throws the weight the way the robot travels: the supports on
		// that side take it (Lee), those on the other give it up (Wind).
		const double Travel = TravelSign > 0.0 ? 1.0 : -1.0;
		const double LeeN = Travel > 0.0 ? Ground.OtherAheadN : Ground.OtherBehindN;
		const double LeeM = Travel > 0.0 ? Ground.OtherAheadM : Ground.OtherBehindM;
		const double WindN = Travel > 0.0 ? Ground.OtherBehindN : Ground.OtherAheadN;
		const double WindM = Travel > 0.0 ? Ground.OtherBehindM : Ground.OtherAheadM;
		const double Weight = Ground.NormalWeightN;
		const double Height = FMath::Max(Ground.CentreHeightM, 0.0);
		// (A support that carries less than this of the weight is as good as off the ground.)
		const double Bears = 0.02 * Weight;
		// The centre of mass from the drive wheels' line, towards the side the weight is thrown to.
		const double CentreLee = Travel * Ground.CentreAheadM;
		// Braked alike, the lighter wheel lets go first: its share of the load, as it stands.
		const double Loads = FMath::Max(Ground.LeftLoadN, 0.0) + FMath::Max(Ground.RightLoadN, 0.0);
		const double Lighter = Loads > 0.0 ? FMath::Clamp(FMath::Min(Ground.LeftLoadN, Ground.RightLoadN) / Loads, 0.3, 0.5) : 0.5;
		const double Mu = Ground.Friction > 0.0 ? GripShare * Ground.Friction * 2.0 * Lighter : 0.0;
		double		 MostForce = -1.0;
		if (LeeN > Bears && LeeM > 0.0)
		{
			// Something stands the way the weight is thrown: it takes it, at worst
			// all of it off the drive wheels.
			if (Mu <= 0.0)
			{
				return -1.0;
			}
			double Static = FMath::Min(Loads, Weight);
			if (WindN <= Bears)
			{
				// The rest of the robot all on this side: what the drive wheels bear follows from where the
				// centre of mass is (and is no more than they are measured to bear).
				Static = FMath::Min(Static, Weight * (LeeM - CentreLee) / LeeM);
			}
			if (Static <= 0.0)
			{
				return -1.0;
			}
			MostForce = Mu * Static / (1.0 + Mu * Height / LeeM);
		}
		else if (WindN > Bears && WindM > 0.0)
		{
			// Nothing stands that way: the weight comes onto the drive wheels, off the supports behind the
			// travel, which bear nothing once Height x F is their load's moment about the drive wheels' line
			// (the centre of mass's distance from the line towards them, times the weight). Within a share
			// of that the robot keeps them on the ground.
			const double CentreWind = -CentreLee;
			if (PitchShare > 0.0 && Height > 0.0)
			{
				MostForce = PitchShare * FMath::Max(CentreWind, 0.0) * Weight / Height;
			}
			if (Mu > 0.0)
			{
				// (The tyres: the weight comes on, so this seldom binds.)
				const double Static = FMath::Clamp(Weight * (WindM - CentreWind) / WindM, 0.0, Weight);
				const double Gives = 1.0 - Mu * Height / WindM;
				if (Gives > 0.05)
				{
					const double Grip = Mu * FMath::Min(Static, FMath::Max(Loads, 0.0)) / Gives;
					MostForce = MostForce < 0.0 ? Grip : FMath::Min(MostForce, Grip);
				}
			}
		}
		if (MostForce < 0.0)
		{
			return -1.0;
		}
		// The force brakes the robot and holds what pulls it along its way (or is helped by it).
		return FMath::Max(0.0, (MostForce - Travel * Ground.AlongForceN) / Ground.MassKg * 100.0);
	}

	double PitchDrivingForce(const FDriveGround& Ground, double Sign, double PitchShare, double LeastCmS2)
	{
		if (!Ground.bValid || !(Ground.MassKg > 0.0) || !(Ground.NormalWeightN > 0.0) || !(Ground.CentreHeightM > 0.0) || Sign == 0.0 || !(PitchShare > 0.0))
		{
			return -1.0;
		}
		const double Way = Sign > 0.0 ? 1.0 : -1.0;
		// (A support that carries less than this of the weight is as good as off the ground.)
		if ((Way > 0.0 ? Ground.OtherBehindN : Ground.OtherAheadN) > 0.02 * Ground.NormalWeightN)
		{
			return -1.0;
		}
		// What should bear on the other side bears nothing: it is off the ground, or about to be, as a robot that rocks on its
		// springs is when its stick goes from full ahead to full back. What is left of the load brings it down, and the rest of
		// the share would leave it hardly any to do that with.
		constexpr double Lifted = 0.5, DownShare = 0.05;
		const double	 Bears = Way > 0.0 ? Ground.OtherAheadN : Ground.OtherBehindN;
		const double	 Down = Lifted + (1.0 - Lifted) * FMath::Clamp(Bears / (DownShare * Ground.NormalWeightN), 0.0, 1.0);
		// The centre of mass from the drive wheels' line, towards the side the robot is pushed to.
		const double Most = Down * PitchShare * FMath::Max(Way * Ground.CentreAheadM, 0.0) * Ground.NormalWeightN / Ground.CentreHeightM;
		return FMath::Max3(Most, Ground.MassKg * LeastCmS2 / 100.0 - Way * Ground.AlongForceN, 0.0);
	}

	FPlanarBrakingBound PlanarBrakingDecel(const FRammsGroundSupport& Support, const FVector& Direction, double GripShare, double PitchShare, const FVector& Up,
		TConstArrayView<FVector> RollDirections)
	{
		FPlanarBrakingBound Out;
		if (Support.MassKg <= 0.0f)
		{
			return Out;
		}
		// (No way over the ground: a turn on the spot, which has its yaw bound all the same.)
		const FVector Way = FVector::VectorPlaneProject(Direction, Up).GetSafeNormal();
		const bool	  bTravels = !Way.IsNearlyZero();
		const bool	  bRolls = RollDirections.Num() == Support.Wheels.Num() && RollDirections.Num() > 0;
		const double  Mass = Support.MassKg;
		const double  G = 9.81;
		// Every body that bears, by load: where along the way from the centre of mass, and how high under it. A driven
		// wheel's grip is its friction times its load -- along its roll direction only, where that is given (an omni
		// wheel's rollers turn freely across it): along the way, the share of it that roll direction makes; turning,
		// the share the way its contact goes about the centre of mass makes.
		double	   Total = 0.0, Lee = 0.0, LeeAt = 0.0, Wind = 0.0, WindAt = 0.0, Under = 0.0, Grip = 0.0, TurnGrip = 0.0, Far = 0.0;
		bool	   bFriction = false;
		const auto Bear = [&](const FRammsWheelGround& Body, bool bDriven, const FVector* Roll) {
			if (!Body.bBearing || Body.NormalForceN <= 0.0f)
			{
				return;
			}
			const FVector Off = Body.Point - Support.CentreOfMass;
			const double  Along = bTravels ? FVector::DotProduct(Off, Way) : 0.0;
			const double  N = Body.NormalForceN;
			Total += N;
			Under += N * FVector::DotProduct(-Off, Up);
			if (Along > 0.0)
			{
				Lee += N;
				LeeAt += N * Along;
			}
			else
			{
				Wind += N;
				WindAt += N * Along;
			}
			if (bDriven && Body.Friction > 0.0f)
			{
				bFriction = true;
				const FVector Flat = FVector::VectorPlaneProject(Off, Up);
				const double  Radius = Flat.Size();
				const FVector RollFlat = Roll ? FVector::VectorPlaneProject(*Roll, Up).GetSafeNormal() : FVector::ZeroVector;
				const bool	  bOwnWay = Roll && !RollFlat.IsNearlyZero();
				const double  AlongShare = bOwnWay && bTravels ? FMath::Abs(FVector::DotProduct(RollFlat, Way)) : 1.0;
				const double  TurnShare = bOwnWay && Radius > 1e-6 ? FMath::Abs(FVector::DotProduct(RollFlat, FVector::CrossProduct(Up, Flat / Radius))) : 1.0;
				Grip += Body.Friction * N * AlongShare;
				TurnGrip += Body.Friction * N * TurnShare;
				Far = FMath::Max(Far, Radius);
			}
		};
		for (int32 i = 0; i < Support.Wheels.Num(); ++i)
		{
			Bear(Support.Wheels[i], /*bDriven=*/true, bRolls ? &RollDirections[i] : nullptr);
		}
		for (const FRammsWheelGround& O : Support.Others)
		{
			Bear(O, /*bDriven=*/false, nullptr);
		}
		if (Total <= 0.0)
		{
			return Out;
		}
		if (bFriction && GripShare > 0.0 && Far > 0.0)
		{
			// Turning, a wheel r from the centre of mass slows at alpha r: within GripShare of the friction its grip gives
			// about the centre of mass, times g. (With or without a way over the ground: a turn on the spot too.)
			Out.YawDecelDegS2 = FMath::RadiansToDegrees(GripShare * (TurnGrip / Total) * G * 100.0 / Far);
		}
		if (!bTravels)
		{
			return Out; // nothing to brake along: no linear bound
		}
		const double Height = Under / Total; // cm, the centre of mass over what it stands on
		double		 Most = -1.0;
		if (PitchShare > 0.0 && Height > 0.0)
		{
			if (Wind <= 0.0 || Lee <= 0.0)
			{
				// Nothing behind bears (on its edge already), or nothing ahead takes the weight (it comes off the whole
				// robot onto nothing): no harder than nothing.
				Most = Wind <= 0.0 ? 0.0 : -1.0;
				Out.bByPitch = Wind <= 0.0;
			}
			else
			{
				const double Span = LeeAt / Lee - WindAt / Wind; // cm
				Most = PitchShare * Wind * Span / (Mass * Height) * 100.0;
				Out.bByPitch = true;
			}
		}
		if (bFriction && GripShare > 0.0)
		{
			const double ByGrip = GripShare * Grip / Mass * 100.0;
			if (Most < 0.0 || ByGrip < Most)
			{
				Most = ByGrip;
				Out.bByPitch = false;
			}
		}
		Out.DecelCmS2 = Most;
		return Out;
	}

	FVector2D ReleaseLoads(const FVector2D& Held, const FVector2D& Model, bool bModelKnown)
	{
		if (bModelKnown)
		{
			return Model;
		}
		const double Along = 0.5 * (Held.X + Held.Y);
		return FVector2D(Along, Along);
	}

	bool HoldWhenIdleEnabled()
	{
		return CVarRammsDriveHoldWhenIdle.GetValueOnGameThread() != 0;
	}

	bool HoldBrakesEnabled()
	{
		return CVarRammsDriveHoldBrakes.GetValueOnGameThread() != 0;
	}

	bool EngageBrakes(URammsRobotBaseComponent& Base, TConstArrayView<FName> Motors, TArray<FName>& InOutBraked)
	{
		if (!HoldBrakesEnabled())
		{
			return InOutBraked.Num() > 0;
		}
		for (const FName Motor : Motors)
		{
			if (!Motor.IsNone() && !InOutBraked.Contains(Motor) && Base.HasMotorBrake(Motor) && Base.SetMotorBrake(Motor, true))
			{
				// SetMotorBrake dropped its speed loop; what the loop last applied
				// would otherwise go on beneath the brake.
				Base.SetMotorCommand(Motor, 0.0f);
				InOutBraked.Add(Motor);
			}
		}
		return InOutBraked.Num() > 0;
	}

	void ReleaseBrakes(URammsRobotBaseComponent& Base, TArray<FName>& InOutBraked)
	{
		for (const FName Motor : InOutBraked)
		{
			Base.SetMotorBrake(Motor, false);
		}
		InOutBraked.Reset();
	}

	double SmoothStep(double X)
	{
		const double T = FMath::Clamp(X, 0.0, 1.0);
		return T * T * (3.0 - 2.0 * T);
	}

	bool IsAtRest(const FRammsDriveMotion& Motion)
	{
		return Motion.IsNearlyZero(static_cast<float>(AtRestSpeedCmS), static_cast<float>(AtRestYawDegS));
	}

	// --- FChassisMotionWindow ----------------------------------------------------

	FChassisMotionWindow::FChassisMotionWindow(double InWindowSeconds, double InMinSpanSeconds)
		: WindowSeconds(FMath::Max(InWindowSeconds, 1e-3))
		, MinSpanSeconds(FMath::Clamp(InMinSpanSeconds, 1e-4, FMath::Max(InWindowSeconds, 1e-3)))
	{
	}

	void FChassisMotionWindow::Add(double Time, const FVector2D& Centre, const FVector2D& Forward)
	{
		if (Forward.IsNearlyZero() || !FMath::IsFinite(Time) || !FMath::IsFinite(Centre.X) || !FMath::IsFinite(Centre.Y))
		{
			return;
		}
		if (Poses.Num() > 0)
		{
			const double Last = Poses.Last().Time;
			if (Time < Last)
			{
				// Time went back: a reset. What was measured before it says
				// nothing about the robot now.
				Poses.Reset();
			}
			else if (Time == Last)
			{
				// The same physics step seen again (two game ticks per step).
				return;
			}
		}
		FPose Pose;
		Pose.Time = Time;
		Pose.Centre = Centre;
		Pose.Yaw = FMath::Atan2(Forward.Y, Forward.X);
		if (Poses.Num() > 0)
		{
			// Unwrapped, so a turn through +-180 deg reads as the turn it is.
			const double Previous = Poses.Last().Yaw;
			Pose.Yaw = Previous + FMath::FindDeltaAngleRadians(Previous, Pose.Yaw);
		}
		Poses.Add(Pose);
		int32 Drop = 0;
		while (Drop < Poses.Num() - 2 && Time - Poses[Drop + 1].Time >= WindowSeconds)
		{
			++Drop;
		}
		if (Drop > 0)
		{
			Poses.RemoveAt(0, Drop, EAllowShrinking::No);
		}
	}

	void FChassisMotionWindow::Reset()
	{
		Poses.Reset();
	}

	bool FChassisMotionWindow::IsValid() const
	{
		return Poses.Num() >= 2 && Poses.Last().Time - Poses[0].Time >= MinSpanSeconds;
	}

	double FChassisMotionWindow::GetLatestTime() const
	{
		return Poses.Num() > 0 ? Poses.Last().Time : -1.0;
	}

	FRammsDriveMotion FChassisMotionWindow::GetMotion() const
	{
		if (!IsValid())
		{
			return FRammsDriveMotion();
		}
		// The least-squares line through every pose in the window, not the
		// difference of its two ends: a pose read a little off its time stamp
		// (the physics clock and the joints are not always read at the same
		// instant) then moves the reading by a share of its error, not all of
		// it -- at the window's end, all of it was 20% of a 30 cm/s speed.
		double	  MeanT = 0.0, MeanYaw = 0.0;
		FVector2D MeanC = FVector2D::ZeroVector;
		for (const FPose& P : Poses)
		{
			MeanT += P.Time;
			MeanC += P.Centre;
			MeanYaw += P.Yaw;
		}
		const double N = static_cast<double>(Poses.Num());
		MeanT /= N;
		MeanC /= N;
		MeanYaw /= N;
		double	  Stt = 0.0, StYaw = 0.0;
		FVector2D StC = FVector2D::ZeroVector;
		for (const FPose& P : Poses)
		{
			const double D = P.Time - MeanT;
			Stt += D * D;
			StC += (P.Centre - MeanC) * D;
			StYaw += (P.Yaw - MeanYaw) * D;
		}
		if (Stt <= 0.0)
		{
			return FRammsDriveMotion();
		}
		const FVector2D V = StC / Stt;
		// The heading at the window's mean time: the velocity of a chassis
		// turning steadily lies along it.
		const FVector2D Forward(FMath::Cos(MeanYaw), FMath::Sin(MeanYaw));
		// Unreal's sense: +Y is to the right of +X.
		const FVector2D Right(-Forward.Y, Forward.X);
		return FRammsDriveMotion(static_cast<float>(FVector2D::DotProduct(V, Forward)), static_cast<float>(FVector2D::DotProduct(V, Right)),
			static_cast<float>(FMath::RadiansToDegrees(StYaw / Stt)));
	}

	// --- the hand-over gate ------------------------------------------------------

	FVector2D MotionExcess(const FRammsDriveMotion& Measured, const FRammsDriveMotion& Carriable)
	{
		return FVector2D(FMath::Abs(Measured.RightCmPerSecond - Carriable.RightCmPerSecond),
			FMath::Abs(Measured.YawRateDegPerSecond - Carriable.YawRateDegPerSecond));
	}

	bool NeedsHandOver(const FRammsDriveMotion& Measured, const FRammsDriveMotion& Carriable, const FHandOverLimits& Limits)
	{
		const FVector2D Excess = MotionExcess(Measured, Carriable);
		return Excess.X > Limits.MaxSidewaysCmS || Excess.Y > Limits.MaxYawExcessDegS;
	}

	bool NeedsHandOverBetween(const FRammsDriveMotion& Measured, const FRammsDriveMotion& OutgoingCarriable,
		const FRammsDriveMotion& IncomingCarriable, const FHandOverLimits& Limits)
	{
		return NeedsHandOver(Measured, IncomingCarriable, Limits) && !NeedsHandOver(Measured, OutgoingCarriable, Limits);
	}

	void FHandOverGate::Reset()
	{
		Elapsed = 0.0;
		Within = 0.0;
	}

	EHandOverGate FHandOverGate::Step(const FRammsDriveMotion& Measured, const FRammsDriveMotion& Carriable, const FHandOverLimits& Limits,
		double DeltaSeconds, bool bMeasured)
	{
		const double Dt = FMath::Max(DeltaSeconds, 0.0);
		Elapsed += Dt;
		if (!bMeasured || NeedsHandOver(Measured, Carriable, Limits))
		{
			Within = 0.0;
		}
		else
		{
			Within += Dt;
			// (A hair's allowance, so that ten 0.01 s ticks make 0.1 s.)
			if (Within >= Limits.SustainSeconds - 1e-9)
			{
				return EHandOverGate::Ready;
			}
		}
		return Elapsed >= Limits.TimeoutSeconds - 1e-9 ? EHandOverGate::TimedOut : EHandOverGate::Waiting;
	}

	// --- the stance ramp ---------------------------------------------------------

	double StanceRampSeconds(const TArray<FStanceChannel>& Channels, double MinSeconds, double MaxLinkageSpeed, double MaxMotorRate)
	{
		// The S-curve's steepest slope is 1.5 times its mean.
		constexpr double PeakOverMean = 1.5;
		double			 Seconds = FMath::Max(MinSeconds, 0.0);
		bool			 bMoves = false;
		for (const FStanceChannel& C : Channels)
		{
			const double Delta = FMath::Abs(C.To - C.From);
			if (Delta <= UE_KINDA_SMALL_NUMBER)
			{
				continue;
			}
			bMoves = true;
			double Limit = C.bMotor ? MaxMotorRate : MaxLinkageSpeed;
			// A channel's own limit, where it is slower (or the switch has none).
			if (C.MaxRate > 0.0)
			{
				Limit = Limit > 0.0 ? FMath::Min(Limit, C.MaxRate) : C.MaxRate;
			}
			if (Limit > 0.0)
			{
				Seconds = FMath::Max(Seconds, PeakOverMean * Delta / Limit);
			}
		}
		return bMoves ? Seconds : 0.0;
	}

	void SplitStanceStages(const TArray<FStanceChannel>& Channels, TArray<FStanceChannel>& OutFirst, TArray<FStanceChannel>& OutSecond)
	{
		OutFirst.Reset();
		OutSecond.Reset();
		double Fall = 0.0;
		bool   bHeights = false;
		for (const FStanceChannel& C : Channels)
		{
			if (!C.bMotor && C.bHeight && FMath::Abs(C.To - C.From) > UE_KINDA_SMALL_NUMBER)
			{
				Fall += C.From - C.To;
				bHeights = true;
			}
		}
		if (!bHeights)
		{
			OutFirst = Channels;
			return;
		}
		// Down: the main wheels reach the ground before the corner legs let go
		// of it. Up: the corner legs take the ground before the main wheels
		// leave it. A lead the incoming mode must not drive before (a seat
		// carrying the rider) goes with the first, before the hand-over.
		const bool bLinkageFirst = Fall > 0.0;
		for (const FStanceChannel& C : Channels)
		{
			(C.bBeforeHandOver || C.bMotor != bLinkageFirst ? OutFirst : OutSecond).Add(C);
		}
	}

	void SplitLeadStage(const TArray<FStanceChannel>& Channels, TArray<FStanceChannel>& OutFirst, TArray<FStanceChannel>& OutSecond)
	{
		OutFirst.Reset();
		OutSecond.Reset();
		bool bLeadMoves = false;
		for (const FStanceChannel& C : Channels)
		{
			bLeadMoves |= C.bLead && FMath::Abs(C.To - C.From) > LeadMoveTolerance;
		}
		if (!bLeadMoves)
		{
			OutFirst = Channels;
			return;
		}
		// The leads first, alone (everything else held where it is meanwhile:
		// a stage commands only its own channels), then the rest.
		for (const FStanceChannel& C : Channels)
		{
			(C.bLead ? OutFirst : OutSecond).Add(C);
		}
	}

	double StanceRampValue(const FStanceChannel& Channel, double Elapsed, double Duration)
	{
		if (Duration <= 0.0)
		{
			return Channel.To;
		}
		return FMath::Lerp(Channel.From, Channel.To, SmoothStep(Elapsed / Duration));
	}

	double StanceStartUnderOffset(double Baseline, double Effective, double Joint, double Tolerance)
	{
		return FMath::Abs(Effective - Joint) <= Tolerance ? Baseline : Joint - (Effective - Baseline);
	}

	double StanceMotorStart(const URammsRobotBaseComponent& Base, FName MotorId, const float* StanceCommanded, float Tolerance)
	{
		const float At = Base.GetMotorValue(MotorId);
		float		Baseline = 0.0f, Effective = 0.0f;
		if (Base.GetMotorCommandOffset(MotorId) != 0.0f && Base.GetMotorCommand(MotorId, Baseline) && Base.GetMotorEffectiveCommand(MotorId, Effective))
		{
			return StanceStartUnderOffset(Baseline, Effective, At, Tolerance);
		}
		return (StanceCommanded && FMath::Abs(*StanceCommanded - At) <= Tolerance) ? *StanceCommanded : At;
	}

	// --- carrying a motion -------------------------------------------------------

	FRammsDriveMotion RampMotion(const FRammsDriveMotion& From, const FRammsDriveMotion& To, double LinearAccel, double YawAccel,
		double DeltaSeconds)
	{
		const double	  Dt = FMath::Max(DeltaSeconds, 0.0);
		FRammsDriveMotion Out = To;
		const FVector2D	  Step(To.ForwardCmPerSecond - From.ForwardCmPerSecond, To.RightCmPerSecond - From.RightCmPerSecond);
		if (LinearAccel > 0.0)
		{
			const double Most = LinearAccel * Dt;
			const double Size = Step.Size();
			if (Size > Most)
			{
				const FVector2D Taken = Step * (Most / Size);
				Out.ForwardCmPerSecond = static_cast<float>(From.ForwardCmPerSecond + Taken.X);
				Out.RightCmPerSecond = static_cast<float>(From.RightCmPerSecond + Taken.Y);
			}
		}
		if (YawAccel > 0.0)
		{
			const double Most = YawAccel * Dt;
			const double Turn = To.YawRateDegPerSecond - From.YawRateDegPerSecond;
			if (FMath::Abs(Turn) > Most)
			{
				Out.YawRateDegPerSecond = static_cast<float>(From.YawRateDegPerSecond + FMath::Sign(Turn) * Most);
			}
		}
		return Out;
	}

	bool MotionsEqual(const FRammsDriveMotion& A, const FRammsDriveMotion& B, double Tolerance)
	{
		return FMath::Abs(A.ForwardCmPerSecond - B.ForwardCmPerSecond) <= Tolerance && FMath::Abs(A.RightCmPerSecond - B.RightCmPerSecond) <= Tolerance
			&& FMath::Abs(A.YawRateDegPerSecond - B.YawRateDegPerSecond) <= Tolerance;
	}

	FRammsDriveMotion DifferentialCarriable(const FRammsDriveMotion& Motion, double MaxYawDegS)
	{
		const float Yaw = MaxYawDegS > 0.0 ? FMath::Clamp(Motion.YawRateDegPerSecond, static_cast<float>(-MaxYawDegS), static_cast<float>(MaxYawDegS))
										   : Motion.YawRateDegPerSecond;
		return FRammsDriveMotion(Motion.ForwardCmPerSecond, 0.0f, Yaw);
	}

	FVector2D DifferentialWheelSpeeds(const FRammsDriveMotion& Motion, double TrackWidthCm)
	{
		// A right turn (positive yaw) carries the left wheel round the outside.
		const double Half = 0.5 * FMath::Max(TrackWidthCm, 0.0) * FMath::DegreesToRadians(static_cast<double>(Motion.YawRateDegPerSecond));
		return FVector2D(Motion.ForwardCmPerSecond + Half, Motion.ForwardCmPerSecond - Half);
	}

	double CarryBlend(double SinceHoldEnded, double BlendSeconds)
	{
		return BlendSeconds > 0.0 ? SmoothStep(SinceHoldEnded / BlendSeconds) : 1.0;
	}

	FVector HolonomicCommand(const FRammsDriveMotion& Motion, double MaxLinearCmS, double MaxYawDegS)
	{
		const auto Scale = [](double Value, double Full) { return Full > 0.0 ? FMath::Clamp(Value / Full, -1.0, 1.0) : 0.0; };
		return FVector(Scale(Motion.ForwardCmPerSecond, MaxLinearCmS), Scale(Motion.RightCmPerSecond, MaxLinearCmS),
			Scale(Motion.YawRateDegPerSecond, MaxYawDegS));
	}

	void FSpeedScaleRequests::Set(FName Requester, double Scale01, double HoldSeconds, double Now)
	{
		const int32 Found = Requests.IndexOfByPredicate([Requester](const FRequest& Request) { return Request.Requester == Requester; });
		// Nothing to ask (full speed, no time, not a number): its last request goes.
		if (!FMath::IsFinite(Scale01) || !FMath::IsFinite(HoldSeconds) || !FMath::IsFinite(Now) || Scale01 >= 1.0 || HoldSeconds <= 0.0)
		{
			if (Found != INDEX_NONE)
			{
				Requests.RemoveAtSwap(Found);
			}
			return;
		}
		FRequest& Request = Found != INDEX_NONE ? Requests[Found] : Requests.AddDefaulted_GetRef();
		Request.Requester = Requester;
		Request.Scale = FMath::Clamp(Scale01, MinDriveSpeedScale, 1.0);
		Request.SetAt = Now;
		Request.Until = Now + FMath::Min(HoldSeconds, MaxDriveSpeedScaleHoldSeconds);
	}

	double FSpeedScaleRequests::Get(double Now)
	{
		double Least = 1.0;
		for (int32 Index = Requests.Num() - 1; Index >= 0; --Index)
		{
			const FRequest& Request = Requests[Index];
			if (!(Now >= Request.SetAt && Now < Request.Until))
			{
				// Run out, or made before the clock was set back.
				Requests.RemoveAtSwap(Index);
				continue;
			}
			Least = FMath::Min(Least, Request.Scale);
		}
		return Least;
	}

	void FDriveHold::Set(FName Requester, ERammsDriveWays Ways, double HoldSeconds, double Now)
	{
		const int32 Found = Requests.IndexOfByPredicate([Requester](const FRequest& Request) { return Request.Requester == Requester; });
		if (Ways == ERammsDriveWays::None || !FMath::IsFinite(HoldSeconds) || !FMath::IsFinite(Now) || HoldSeconds <= 0.0)
		{
			if (Found != INDEX_NONE)
			{
				Requests.RemoveAtSwap(Found);
			}
			return;
		}
		FRequest& Request = Found != INDEX_NONE ? Requests[Found] : Requests.AddDefaulted_GetRef();
		Request.Requester = Requester;
		Request.Ways = Ways;
		Request.SetAt = Now;
		Request.Until = Now + FMath::Min(HoldSeconds, MaxDriveSpeedScaleHoldSeconds);
	}

	FVector FDriveHold::Step(const FVector& Asked, double ForwardCmS, double Now)
	{
		Held = ERammsDriveWays::None;
		for (int32 Index = Requests.Num() - 1; Index >= 0; --Index)
		{
			const FRequest& Request = Requests[Index];
			if (!(Now >= Request.SetAt && Now < Request.Until))
			{
				Requests.RemoveAtSwap(Index); // run out, or made before the clock was set back
				continue;
			}
			Held |= Request.Ways;
		}
		if (!IsHolding())
		{
			bStood = false;
			return Asked;
		}
		// Kept from going forward it is to stand first; from the sides alone it goes on ahead.
		const bool bFromForward = EnumHasAnyFlags(Held, ERammsDriveWays::Forward);
		bStood = bFromForward && (bStood || !(ForwardCmS > DriveHoldRestCmS));
		if (bFromForward && !bStood)
		{
			return FVector::ZeroVector;
		}
		const auto May = [this](double Value, ERammsDriveWays Below, ERammsDriveWays Above) {
			return EnumHasAnyFlags(Held, Value < 0.0 ? Below : Above) ? 0.0 : Value;
		};
		return FVector(May(Asked.X, ERammsDriveWays::None, ERammsDriveWays::Forward), May(Asked.Y, ERammsDriveWays::SlideLeft, ERammsDriveWays::SlideRight),
			May(Asked.Z, ERammsDriveWays::TurnLeft, ERammsDriveWays::TurnRight));
	}

	void FDriveHold::Reset()
	{
		Requests.Reset();
		Held = ERammsDriveWays::None;
		bStood = false;
	}

	FRammsDriveMotion ScaledMotion(const FRammsDriveMotion& Motion, double Scale)
	{
		if (!(Scale < 1.0))
		{
			return Motion;
		}
		const float Share = static_cast<float>(FMath::Max(Scale, MinDriveSpeedScale));
		return FRammsDriveMotion(Motion.ForwardCmPerSecond * Share, Motion.RightCmPerSecond * Share, Motion.YawRateDegPerSecond * Share);
	}

	void ScaleWheelSpeeds(float& InOutLeft, float& InOutRight, double Scale)
	{
		if (!(Scale < 1.0))
		{
			return;
		}
		const float Share = static_cast<float>(FMath::Max(Scale, MinDriveSpeedScale));
		InOutLeft *= Share;
		InOutRight *= Share;
	}

	FRammsDriveMotion HolonomicMotion(const FVector& Command, double MaxLinearCmS, double MaxYawDegS)
	{
		return FRammsDriveMotion(static_cast<float>(Command.X * MaxLinearCmS), static_cast<float>(Command.Y * MaxLinearCmS),
			static_cast<float>(Command.Z * MaxYawDegS));
	}

	void FCarry::Begin(const FRammsDriveMotion& InMotion, double HoldSeconds, bool bOperatorCommanding)
	{
		bActive = true;
		Motion = InMotion;
		HoldLeft = FMath::Max(HoldSeconds, 0.0);
		bHolding = bOperatorCommanding && HoldLeft > 0.0;
		SinceHold = 0.0;
	}

	void FCarry::Step(double DeltaSeconds, bool bOperatorCommanding)
	{
		if (!bActive)
		{
			return;
		}
		const double Dt = FMath::Max(DeltaSeconds, 0.0);
		if (bHolding)
		{
			HoldLeft -= Dt;
			if (HoldLeft > 0.0 && bOperatorCommanding)
			{
				return;
			}
			// The hold is over: its own time ran out, or nobody is driving.
			bHolding = false;
			SinceHold = 0.0;
			return;
		}
		SinceHold += Dt;
	}

	void FCarry::End()
	{
		bActive = false;
		bHolding = false;
		HoldLeft = 0.0;
		SinceHold = 0.0;
	}

	// --- holding still ------------------------------------------------------------

	double FWheelHold::Rate(double Angle) const
	{
		return bHeld ? FMath::Clamp(-Gain * (Angle - Anchor), -MaxRate, MaxRate) : 0.0;
	}

	FTorqueHoldGains TorqueHoldGains(double InertiaKgM2, double MaxTorqueNm, double RadiusCm, double DecelCmS2, double RampInSeconds, double TaperSeconds, double TorqueShare)
	{
		// A second-order loop on the wheel's angle: about 6 rad/s, damped 0.8, its
		// integral (what holds a slope's pull at no error) over half a second.
		// Slow enough for a loop closed once a game tick (a 62 ms tick is about a
		// third of a radian of it), stiff enough that a 6 deg slope's pull sags
		// the robot a centimetre or two before the integral takes it.
		constexpr double Omega = 6.0;
		constexpr double Zeta = 0.8;
		constexpr double IntegralSeconds = 0.5;
		const double	 J = FMath::Max(InertiaKgM2, 1e-3);
		FTorqueHoldGains G;
		G.Kp = J * Omega * Omega;
		G.Kd = 2.0 * Zeta * Omega * J;
		G.Ki = G.Kp / IntegralSeconds;
		G.MaxTorque = FMath::Max(MaxTorqueNm, 0.0);
		G.Decel = RadiusCm > 0.0 ? FMath::Max(DecelCmS2, 0.0) / RadiusCm : 0.0;
		// No harder than the motor can brake the wheel's share of the robot, a part of its
		// torque kept for the loop: a target braking past that leaves the wheel running on
		// behind it (taken for a slope pulling it on), and the loop then pulled the robot
		// back once the target had stopped.
		if (G.MaxTorque > 0.0)
		{
			G.Decel = FMath::Min(G.Decel, TorqueShare * G.MaxTorque / J);
		}
		G.Inertia = J;
		G.RampInSeconds = FMath::Max(RampInSeconds, 0.0);
		G.TaperSeconds = FMath::Max(TaperSeconds, 0.0);
		return G;
	}

	bool AdvanceHoldClock(double T, double& InOutFirst, double& InOutLast, double& OutDt)
	{
		if (InOutLast >= 0.0 && T < InOutLast)
		{
			InOutFirst = T;
			InOutLast = T;
			OutDt = 0.0;
			return true;
		}
		OutDt = InOutLast >= 0.0 ? T - InOutLast : 0.0;
		if (InOutFirst < 0.0)
		{
			InOutFirst = T;
		}
		InOutLast = T;
		return false;
	}

	double FWheelAngle::Update(double Reading, double Rate, double DeltaSeconds)
	{
		const double Dt = FMath::Max(DeltaSeconds, 0.0);
		if (!bStarted)
		{
			bStarted = true;
			Integrated = 0.0;
			ReadingAtStart = Reading;
			Value = Reading;
			return Value;
		}
		Integrated += Rate * Dt;
		if (!bDecided && FMath::Abs(Integrated) >= CheckRad)
		{
			bDecided = true;
			bReadingFollows = FMath::Abs(Reading - ReadingAtStart) >= FollowShare * FMath::Abs(Integrated);
			// From here the rate's travel from where the reading began: the
			// reading stood still meanwhile, the wheel did not.
			Offset = ReadingAtStart;
		}
		Value = bReadingFollows ? Reading : Integrated + Offset;
		return Value;
	}

	double GroundHoldTorque(double MassKg, double GradeDeg, double RadiusCm, int32 Wheels)
	{
		if (MassKg <= 0.0 || RadiusCm <= 0.0 || Wheels <= 0)
		{
			return 0.0;
		}
		return MassKg * 9.81 * FMath::Sin(FMath::DegreesToRadians(GradeDeg)) * (RadiusCm / 100.0) / Wheels;
	}

	void FTorqueHold::Begin(double Angle, double Rate, double InitialIntegral, bool bEase)
	{
		bActive = true;
		bFree = false;
		bFreeUnloaded = false;
		UnloadedTicks = 0;
		bBearing = true;
		ServoStatic = ServoDamping = ServoRate = ServoAcceleration = 0.0;
		OffTicks = 0;
		Target = Angle;
		TargetRate = Rate;
		Integral = InitialIntegral;
		LastTorque = 0.0;
		bEaseToRest = bEase;
		bPulledThisBraking = false;
		PulledTicks = 0;
		bCaughtUpThisBraking = false;
		BrakingSeconds = 0.0;
		SettleSign = bEase ? FMath::Sign(Rate) : 0.0;
		SettleElapsed = -1.0;
		SettledRad = 0.0;
		BeganIntegral = InitialIntegral;
		bStepped = false;
	}

	double FTorqueHold::Step(double Angle, double Rate, double DeltaSeconds, const FTorqueHoldGains& Gains)
	{
		const bool	 bBears = bBearing;
		const bool	 bRearm = bRearmBearing;
		const double Extra = FeedForward;
		bBearing = true;
		bRearmBearing = false;
		FeedForward = 0.0;
		if (!bActive)
		{
			LastTorque = 0.0;
			ServoStatic = ServoDamping = ServoRate = ServoAcceleration = 0.0;
			return 0.0;
		}
		if (DeltaSeconds <= 0.0 && bStepped)
		{
			// The clock has not moved since the last step: nothing new is read, and the torque
			// stays as it was. Stepped again, the braking fed forward (the target's change over
			// the tick) would drop out, and the wheel run on under the rest until the next.
			return LastTorque;
		}
		bStepped = true;
		const double Dt = FMath::Max(DeltaSeconds, 0.0);
		// Braking never asks a wheel for more than it has: one slowing faster
		// than its target (a slope's pull uphill, its own drag) takes the target
		// with it, so the hold neither drives it on nor, finding it far off a
		// target that ran ahead, lets go of it as if it were in the air.
		const bool	 bDecided = bPairDecided;
		const double Scale = bDecided ? DecelScale : 1.0;
		bPairDecided = false;
		DecelScale = 1.0;
		if (TargetRate != 0.0 && !bFree && !bDecided)
		{
			const double Along = FMath::Sign(TargetRate);
			if (Along * (TargetRate - Rate) > CatchUpRadS)
			{
				const double Speed = Along * Rate;
				TargetRate = Speed > 0.0 ? Along * (Speed + CatchUpRadS) : 0.0;
				Target = Angle;
				bCaughtUpThisBraking = true;
			}
		}
		double RateWas = TargetRate;
		// The target's move over the tick to come: how far it travels (rad), its rate brought on.
		const auto BrakeTarget = [&]() {
			double Lead = 0.0;
			// The target brakes from where the wheel was turning to rest, then stays;
			// twice as hard while the wheel runs on ahead of it (a slope pulling it
			// on), so that downhill the loop brakes it sooner and harder; begun
			// eased, eased to rest at the end unless a slope has pulled it on.
			if (TargetRate != 0.0)
			{
				const bool bPulledOn = !bDecided && !bFree && FMath::Sign(TargetRate) * (Rate - TargetRate) > CatchUpRadS;
				// Pulled on PulledOnTicks ticks running, and not after the target was caught up to a
				// wheel slowing faster than it: a hard braking's noisy reading ahead of the target for
				// a tick is not a slope, nor is a wheel braked into a skid spinning up again. A tick the
				// clock has not moved over (no new reading) does not count.
				if (Dt > 0.0)
				{
					PulledTicks = (bDecided ? Scale > 1.0 : bPulledOn) ? PulledTicks + 1 : 0;
				}
				bPulledThisBraking = bPulledThisBraking || (PulledTicks >= PulledOnTicks && !bCaughtUpThisBraking);
				// Eased in over the gains' RampInSeconds: braking from none, not all at once.
				const double BrakedWas = BrakingSeconds;
				BrakingSeconds += Dt;
				// (Its mean over the tick: the target slows over the tick by the braking's whole
				// rise through it, whatever the tick's length. Taken at the tick's end, as it was,
				// a coarse tick braked harder sooner.)
				const auto RampArea = [&Gains](double S) {
					return S <= Gains.RampInSeconds ? 0.5 * S * S / Gains.RampInSeconds : S - 0.5 * Gains.RampInSeconds;
				};
				const double RampIn = Gains.RampInSeconds <= 0.0 ? 1.0
					: (Gains.bLegacyTiming || Dt <= 0.0)		 ? FMath::Min(1.0, BrakingSeconds / Gains.RampInSeconds)
																 : (RampArea(BrakingSeconds) - RampArea(BrakedWas)) / Dt;
				double		 Full = RampIn * (bDecided ? Scale : (bPulledOn ? PulledOnDecelScale : 1.0)) * Gains.Decel;
				if (Gains.MaxDecel > 0.0)
				{
					// No harder than the wheels grip, a slope pulling the robot on or not.
					Full = FMath::Min(Full, Gains.MaxDecel);
				}
				const double Decel = (bEaseToRest && !bPulledThisBraking && Full > 0.0)
					? Full * FMath::Clamp(FMath::Abs(TargetRate) / (Full * (Gains.TaperSeconds > 0.0 ? Gains.TaperSeconds : BrakeTaperSeconds)), BrakeTaperFloor, 1.0)
					: Full;
				const double Slow = Decel * Dt;
				if (Decel <= 0.0 || FMath::Abs(TargetRate) <= Slow)
				{
					const double ToRest = Decel > 0.0 ? FMath::Abs(TargetRate) / Decel : 0.0;
					Lead = 0.5 * TargetRate * ToRest;
					Target += Lead;
					TargetRate = 0.0;
				}
				else
				{
					const double Next = TargetRate - FMath::Sign(TargetRate) * Slow;
					Lead = 0.5 * (TargetRate + Next) * Dt;
					Target += Lead;
					TargetRate = Next;
				}
			}
			return Lead;
		};
		double LeadThisStep = BrakeTarget();
		// A wheel that is not carrying (in the air) is let go of rather than
		// spun up by gains set for one that is; held again once it is slow.
		UnloadedTicks = bBears ? 0 : (Dt > 0.0 ? UnloadedTicks + 1 : UnloadedTicks);
		if (!bFree && UnloadedTicks >= UnloadedTicksToFree)
		{
			// Bearing nothing: let go of, what it held kept for when it bears again.
			bFree = true;
			bFreeUnloaded = true;
			OffTicks = 0;
		}
		if (bFree)
		{
			const bool bSlow = FMath::Abs(Rate) < RearmRadS;
			if ((!bSlow && !(bRearm && bBears)) || (bFreeUnloaded && !bBears))
			{
				LastTorque = 0.0;
				ServoStatic = ServoDamping = ServoRate = ServoAcceleration = 0.0;
				return 0.0;
			}
			bFree = false;
			Target = Angle;
			// (Slow: held where it is. Still turning but known to bear: braked from its rate.)
			TargetRate = bSlow ? 0.0 : Rate;
			BrakingSeconds = 0.0;
			if (!bFreeUnloaded)
			{
				Integral = 0.0;
			}
			bFreeUnloaded = false;
			// Held again from here, as a hold begins: the target went on braking while the wheel
			// was let go of, and nothing of that move is this wheel's to answer -- taken against
			// it, the braking fed forward would be the torque that takes the wheel's share of the
			// robot from where the target had got to (rest, mostly) to the rate the wheel turns at
			// within the tick: a push the way it rolls, to the actuator's limit. The target takes
			// its move over the tick to come from where the wheel is, a braking of its own.
			PulledTicks = 0;
			bPulledThisBraking = false;
			bCaughtUpThisBraking = false;
			RateWas = TargetRate;
			LeadThisStep = BrakeTarget();
		}
		// Off its target by FreeSpinRadS the way the loop's own last torque
		// drove it, FreeSpinTicks ticks running: a wheel carrying the robot that
		// runs off (a slope's pull the torque is fighting), or one jolted for a
		// tick, stays held.
		OffTicks = (FMath::Abs(Rate - TargetRate) > FreeSpinRadS && (Rate - TargetRate) * LastTorque > 0.0) ? OffTicks + 1 : 0;
		if (OffTicks >= FreeSpinTicks)
		{
			OffTicks = 0;
			bFree = true;
			bFreeUnloaded = false;
			Integral = 0.0;
			LastTorque = 0.0;
			ServoStatic = ServoDamping = ServoRate = ServoAcceleration = 0.0;
			return 0.0;
		}
		// Settling: a wheel running on past where its target stopped is held where it
		// comes to rest (SettleSeconds), not pulled back -- unless a slope pulled it
		// on, which the braking is to stop, not follow.
		if (SettleSign != 0.0 && TargetRate == 0.0)
		{
			SettleElapsed = SettleElapsed < 0.0 ? 0.0 : SettleElapsed + Dt;
			if (bPulledThisBraking || SettleElapsed > SettleSeconds)
			{
				SettleSign = 0.0;
			}
			else
			{
				const double Follow = FMath::Min(SettleSign * (Angle - Target), SettleMaxRad - SettledRad);
				if (Follow > 0.0)
				{
					Target += SettleSign * Follow;
					SettledRad += Follow;
				}
				// Nor pushed back by what the integral wound up behind the braking (the
				// wheel's lag, not a slope's pull: a slope pulling it on ends the settling).
				// What it began with stays (a slope's pull handed over), as does what it
				// wound up pushing on (uphill).
				if (SettleSign * (Integral - BeganIntegral) < 0.0)
				{
					Integral = BeganIntegral;
				}
			}
		}
		// The wheel was read where the target stood before this Step moved it on: the
		// error terms are taken against the target there (what the braking moved it by
		// this Step taken off again; a catch-up or a settling moves both alike), and
		// the move's braking is fed forward for the tick to come. (As it was: against
		// the target moved on, FTorqueHoldGains::bLegacyTiming.)
		const double Lead = Gains.bLegacyTiming ? 0.0 : LeadThisStep;
		const double RateRef = Gains.bLegacyTiming ? TargetRate : RateWas;
		const double Error = Target - Lead - Angle;
		const double Trial = Integral + Gains.Ki * Error * Dt;
		// The braking fed forward: what the wheel's share of the robot needs to
		// slow as the target does (a slope's pull is the integral's to find).
		const double RateSlope = Dt > 0.0 ? (TargetRate - RateWas) / Dt : 0.0;
		const double Braking = Gains.Inertia * RateSlope;
		double		 Torque = Gains.Kp * Error + Gains.Kd * (RateRef - Rate) + Trial + Braking + Extra;
		double		 Held = Trial;
		if (Gains.MaxTorque > 0.0 && FMath::Abs(Torque) > Gains.MaxTorque)
		{
			// At the limit: the integral held where it was, so it does not wind up.
			Torque = FMath::Clamp(Torque, -Gains.MaxTorque, Gains.MaxTorque);
			Held = Integral;
		}
		else
		{
			Integral = Gains.MaxTorque > 0.0 ? FMath::Clamp(Trial, -Gains.MaxTorque, Gains.MaxTorque) : Trial;
			Held = Integral;
		}
		// Taken apart for a loop at the physics rate: all but the rate term, and the
		// rate term's reference as it moves through the tick to come.
		ServoStatic = Gains.Kp * Error + Held + Braking + Extra;
		if (Gains.MaxTorque > 0.0)
		{
			ServoStatic = FMath::Clamp(ServoStatic, -Gains.MaxTorque, Gains.MaxTorque);
		}
		ServoDamping = Gains.Kd;
		ServoRate = RateRef;
		ServoAcceleration = Gains.bLegacyTiming ? 0.0 : RateSlope;
		LastTorque = Torque;
		return Torque;
	}

	void BoundTurnError(FTorqueHold& Left, double LeftAngle, FTorqueHold& Right, double RightAngle, double MaxDifferenceRad)
	{
		if (!Left.bActive || !Right.bActive || Left.bFree || Right.bFree || MaxDifferenceRad <= 0.0)
		{
			return;
		}
		const double Difference = (Left.Target - LeftAngle) - (Right.Target - RightAngle);
		const double Excess = Difference - FMath::Clamp(Difference, -MaxDifferenceRad, MaxDifferenceRad);
		Left.Target -= 0.5 * Excess;
		Right.Target += 0.5 * Excess;
	}

	void StepTorqueHoldPair(FTorqueHold& Left, double LeftAngle, double LeftRate, FTorqueHold& Right, double RightAngle, double RightRate,
		double DeltaSeconds, const FTorqueHoldGains& LeftGains, const FTorqueHoldGains& RightGains, double MaxTurnDifferenceRad,
		double& OutLeftTorque, double& OutRightTorque)
	{
		const bool bBoth = Left.bActive && Right.bActive && !Left.bFree && !Right.bFree;
		if (bBoth)
		{
			const double MeanTarget = 0.5 * (Left.TargetRate + Right.TargetRate);
			const double MeanRate = 0.5 * (LeftRate + RightRate);
			double		 Scale = 1.0;
			if (MeanTarget != 0.0)
			{
				const double Along = FMath::Sign(MeanTarget);
				if (Along * (MeanTarget - MeanRate) > FTorqueHold::CatchUpRadS)
				{
					// The robot slows faster than its targets: both follow it.
					const double Speed = Along * MeanRate;
					const double Rate = Speed > 0.0 ? Along * (Speed + FTorqueHold::CatchUpRadS) : 0.0;
					Left.TargetRate = Right.TargetRate = Rate;
					Left.Target = LeftAngle;
					Right.Target = RightAngle;
					Left.bCaughtUpThisBraking = Right.bCaughtUpThisBraking = true;
				}
				else if (Along * (MeanRate - MeanTarget) > FTorqueHold::CatchUpRadS)
				{
					Scale = FTorqueHold::PulledOnDecelScale;
				}
			}
			Left.bPairDecided = Right.bPairDecided = true;
			Left.DecelScale = Right.DecelScale = Scale;
		}
		BoundTurnError(Left, LeftAngle, Right, RightAngle, MaxTurnDifferenceRad);
		OutLeftTorque = Left.Step(LeftAngle, LeftRate, DeltaSeconds, LeftGains);
		OutRightTorque = Right.Step(RightAngle, RightRate, DeltaSeconds, RightGains);
	}

	double StanceTurnSeconds(double TurnDeg, double RateDegS, double AccelDegS2)
	{
		const double Turn = FMath::Abs(TurnDeg);
		if (Turn <= 0.0)
		{
			return 0.0;
		}
		// SmoothStep: 1.5 x the mean rate at its steepest, and 6 / T^2 of the turn
		// at its ends.
		const double ByRate = RateDegS > 0.0 ? 1.5 * Turn / RateDegS : 0.0;
		const double ByAccel = AccelDegS2 > 0.0 ? FMath::Sqrt(6.0 * Turn / AccelDegS2) : 0.0;
		return FMath::Max(ByRate, ByAccel);
	}

	// --- the switch itself -------------------------------------------------------

	namespace
	{
		FString MotionText(const FRammsDriveMotion& M)
		{
			return FString::Printf(TEXT("forward %+.1f cm/s, sideways %+.1f cm/s, yaw %+.1f deg/s"), M.ForwardCmPerSecond, M.RightCmPerSecond,
				M.YawRateDegPerSecond);
		}
	} // namespace

	void FModeSwitcher::Reset(int32 ActiveMode)
	{
		Phase = ESwitchPhase::Idle;
		Active = ActiveMode;
		Pending = INDEX_NONE;
		StanceMode = INDEX_NONE;
		bActiveHeld = false;
		bAwaiting = false;
		HeldOutgoing = INDEX_NONE;
		Gate.Reset();
		Paused = 0.0;
		SinceAsked = 0.0;
		ResetStages();
	}

	void FModeSwitcher::Abandon(ISwitchHost& Host, const FString& Why, const FSwitchConfig& Config)
	{
		if (Phase != ESwitchPhase::Idle)
		{
			Cancel(Host, Why, /*bRestore=*/false, Config);
		}
	}

	void FModeSwitcher::ResetStages()
	{
		Stages[0].Reset();
		Stages[1].Reset();
		StageSeconds[0] = StageSeconds[1] = 0.0;
		Stage = 2;
		Elapsed = 0.0;
	}

	bool FModeSwitcher::Request(ISwitchHost& Host, int32 Wanted, const FMotionSample& Measured, const FSwitchConfig& Config)
	{
		if (Wanted == INDEX_NONE || !Host.IsValidMode(Wanted))
		{
			return false;
		}
		if (Phase == ESwitchPhase::Constraining || Phase == ESwitchPhase::OutgoingStage)
		{
			if (Wanted == Pending)
			{
				return true;
			}
			Cancel(Host, TEXT("cancelled: another mode was asked for"), /*bRestore=*/true, Config);
		}
		SinceAsked = 0.0;
		const int32 Out = Active;
		const bool	bOutLive = Out != INDEX_NONE && Host.IsModeActive(Out);

		if (Wanted == Out && bOutLive)
		{
			// Already the one: its stance again (re-selecting is how a stance
			// knocked out by hand is put back), in one stage from where the
			// actuators are. A hold a stance change still running put on it
			// stays until this one is done.
			Status = FString::Printf(TEXT("%s again"), *Host.ModeName(Wanted));
			Host.ActivateMode(Wanted, nullptr, 0.0);
			if (PlanStance(Host, Wanted, /*bTwoStages=*/false, Config))
			{
				Phase = ESwitchPhase::IncomingStage;
			}
			else
			{
				Finish(Host);
			}
			return true;
		}

		// From one drive mode's stance to another's, wheels down before wheels
		// up, in two stages; from a pose no drive mode set (where a curb
		// crossing left the legs, the low-level mode) in one, every actuator
		// together: such poses stand on all their wheels.
		const bool bFromStance = bOutLive && Host.HasStance(Out);
		bool	   bStance = PlanStance(Host, Wanted, bFromStance, Config);
		const bool bMoving = Measured.IsMoving();
		const bool bConstrain = bMoving && bOutLive
			&& NeedsHandOverBetween(Measured.Motion, Host.GetCarriableMotion(Out, Measured.Motion), Host.GetCarriableMotion(Wanted, Measured.Motion),
				Config.Limits);
		const bool bFirstStage = bStance && Stage == 0;
		Status = FString::Printf(TEXT("%s -> %s"), *Host.ModeName(Out), *Host.ModeName(Wanted));

		// On the move, the outgoing mode drives on -- taking off what the
		// incoming one cannot carry -- until that is gone and the first stage
		// has put the incoming mode's wheels down.
		if (bMoving && bOutLive && (bConstrain || bFirstStage))
		{
			ReleaseActive(Host);
			if (Host.BeginHandOver(Out, Wanted))
			{
				bActiveHeld = true;
				Pending = Wanted;
				Phase = bConstrain ? ESwitchPhase::Constraining : ESwitchPhase::OutgoingStage;
				Gate.Reset();
				Paused = 0.0;
				Status += FString::Printf(TEXT(": %s, %s drives on%s"), *MotionText(Measured.Motion), *Host.ModeName(Out),
					bConstrain ? TEXT(" taking off what the other cannot carry") : TEXT(" while the other's wheels go down"));
				Host.Report(Status, false);
				return true;
			}
		}
		if (bConstrain)
		{
			Host.Report(FString::Printf(TEXT("%s cannot carry the robot's motion (%s) and %s cannot take it off first; handing over at once"),
							*Host.ModeName(Wanted), *MotionText(Measured.Motion), *Host.ModeName(Out)),
				true);
		}

		// At once: at rest (or not measurable), or an outgoing mode that cannot
		// keep driving. Carrying the motion the robot has, if it is moving.
		ReleaseActive(Host);
		const double  Hold = bStance ? StageSeconds[0] + StageSeconds[1] : 0.0;
		const FString Carried = Host.ActivateMode(Wanted, bMoving ? &Measured.Motion : nullptr, Hold);
		Active = Wanted;
		Status += FString::Printf(TEXT(" at once, %s"), *Carried);
		// Planned again now: activating the mode may have made actuators
		// available that were not (a low-level mode that withdrew the linkages
		// hands them back only as it stands down), and a stance planned
		// without them would jump them at the end.
		bStance = PlanStance(Host, Wanted, bFromStance, Config);
		if (!bStance)
		{
			Finish(Host);
			Host.Report(Status, false);
			return true;
		}
		Phase = ESwitchPhase::IncomingStage;
		// Held to what the outgoing mode carries until its wheels are up, and,
		// while the first stage of a change between two stances puts this
		// mode's own wheels down, held still.
		if (Out != INDEX_NONE && Out != Wanted && Host.IsValidMode(Out) && Host.BeginHandOver(Wanted, Out))
		{
			bActiveHeld = true;
		}
		if (bFromStance && Stage == 0)
		{
			bAwaiting = true;
			Host.HoldForStance(Wanted, true);
			// The outgoing mode's wheels still carry the robot until this mode's
			// are down: held where they are meanwhile (on a slope it would roll).
			if (Out != INDEX_NONE && Out != Wanted && Host.IsValidMode(Out))
			{
				HeldOutgoing = Out;
				Host.HoldOutgoingWheels(Out, true);
			}
		}
		Host.Report(Status, false);
		return true;
	}

	void FModeSwitcher::Tick(ISwitchHost& Host, double DeltaSeconds, const FMotionSample& Measured, const FSwitchConfig& Config)
	{
		if (Phase == ESwitchPhase::Idle)
		{
			return;
		}
		const double Dt = FMath::Max(DeltaSeconds, 0.0);
		SinceAsked += Dt;
		if (Phase == ESwitchPhase::Constraining || Phase == ESwitchPhase::OutgoingStage)
		{
			if (!Host.IsValidMode(Pending))
			{
				Cancel(Host, TEXT("cancelled: the mode asked for is gone"), /*bRestore=*/true, Config);
				return;
			}
			if (!Host.IsModeActive(Active))
			{
				// Something else stood the outgoing mode down: nothing is
				// driving to hand over from, and the legs are another's.
				Cancel(Host, TEXT("cancelled: the outgoing mode was stood down"), /*bRestore=*/false, Config);
				return;
			}
		}

		if (Phase == ESwitchPhase::Constraining)
		{
			const FRammsDriveMotion Carriable = Host.GetCarriableMotion(Pending, Measured.Motion);
			const EHandOverGate		G = Gate.Step(Measured.Motion, Carriable, Config.Limits, Dt, Measured.bValid);
			const FVector2D			Excess = MotionExcess(Measured.Motion, Carriable);
			if (G == EHandOverGate::TimedOut)
			{
				Cancel(Host,
					(Measured.bValid ? FString::Printf(TEXT("refused: still moving sideways %.1f cm/s (yaw %.1f deg/s past what it turns) after %.1f s"),
										   Excess.X, Excess.Y, Gate.Elapsed)
									 : FString::Printf(TEXT("refused: the motion could not be measured for %.1f s"), Gate.Elapsed))
						+ FString::Printf(TEXT("; %s stays"), *Host.ModeName(Active)),
					/*bRestore=*/true, Config);
				return;
			}
			if (G != EHandOverGate::Ready)
			{
				Status = FString::Printf(TEXT("%s -> %s: waiting for sideways %.1f cm/s < %.1f (yaw %.1f past), %.2f s of %.1f"), *Host.ModeName(Active),
					*Host.ModeName(Pending), Excess.X, Config.Limits.MaxSidewaysCmS, Excess.Y, Gate.Elapsed, Config.Limits.TimeoutSeconds);
				return;
			}
			Status = FString::Printf(TEXT("%s -> %s: sideways %.2f cm/s after %.2f s"), *Host.ModeName(Active), *Host.ModeName(Pending), Excess.X,
				Gate.Elapsed);
			Host.Report(Status, false);
			Phase = ESwitchPhase::OutgoingStage;
			// On into the first stage this same tick.
		}

		if (Phase == ESwitchPhase::OutgoingStage)
		{
			if (Stage == 0)
			{
				// The incoming mode's wheels are going down: the motion they
				// cannot carry stays off until they are down, or they wait.
				const FRammsDriveMotion Carriable = Host.GetCarriableMotion(Pending, Measured.Motion);
				if (!Measured.bValid || NeedsHandOver(Measured.Motion, Carriable, Config.Limits))
				{
					Paused += Dt;
					const FVector2D Excess = MotionExcess(Measured.Motion, Carriable);
					if (Paused >= Config.Limits.TimeoutSeconds - 1e-9)
					{
						Cancel(Host,
							FString::Printf(TEXT("refused: moving sideways %.1f cm/s (yaw %.1f deg/s past what it turns) while its wheels were going down, "
												 "for %.1f s; %s stays"),
								Excess.X, Excess.Y, Paused, *Host.ModeName(Active)),
							/*bRestore=*/true, Config);
						return;
					}
					Status = FString::Printf(TEXT("%s -> %s: wheels paused at %.0f%% of the way down, sideways %.1f cm/s (yaw %.1f past), %.2f s of %.1f"),
						*Host.ModeName(Active), *Host.ModeName(Pending), 100.0 * SmoothStep(Elapsed / FMath::Max(StageSeconds[0], 1e-6)), Excess.X,
						Excess.Y, Paused, Config.Limits.TimeoutSeconds);
					return;
				}
				StepStance(Host, Dt);
				if (Stage == 0)
				{
					return;
				}
			}
			HandOver(Host, Measured);
			return;
		}

		if (Phase == ESwitchPhase::IncomingStage)
		{
			if (StanceMode != Active || !Host.IsModeActive(Active))
			{
				// Another mode took over without asking here: the legs are its
				// now, and the mode that was held has been stood down.
				Phase = ESwitchPhase::Idle;
				StanceMode = INDEX_NONE;
				bActiveHeld = false;
				bAwaiting = false;
				ResetStages();
				return;
			}
			const bool bDone = StepStance(Host, Dt);
			if (bAwaiting && Stage > 0)
			{
				bAwaiting = false;
				Host.HoldForStance(Active, false);
				// Its wheels are down and hold the robot now: the outgoing mode's
				// go up in the second stage.
				ReleaseOutgoing(Host);
			}
			if (bDone)
			{
				Finish(Host);
			}
		}
	}

	void FModeSwitcher::HandOver(ISwitchHost& Host, const FMotionSample& Measured)
	{
		const int32 Out = Active;
		if (bActiveHeld)
		{
			Host.EndHandOver(Out);
			bActiveHeld = false;
		}
		const bool	  bMore = Stage < 2;
		const FString Carried = Host.ActivateMode(Pending, Measured.IsMoving() ? &Measured.Motion : nullptr, bMore ? StageSeconds[1] : 0.0);
		Active = Pending;
		Pending = INDEX_NONE;
		const FString Line = FString::Printf(TEXT("%s -> %s after %.2f s, %s"), *Host.ModeName(Out), *Host.ModeName(Active), SinceAsked, *Carried);
		Status += TEXT("; ") + Line;
		Host.Report(Line, false);
		if (!bMore)
		{
			Finish(Host);
			return;
		}
		// The outgoing mode's wheels are still coming up: held to what they
		// carry until they are.
		Phase = ESwitchPhase::IncomingStage;
		bActiveHeld = Host.BeginHandOver(Active, Out);
	}

	void FModeSwitcher::Finish(ISwitchHost& Host)
	{
		if (StanceMode != INDEX_NONE && StanceMode == Active)
		{
			// The end through the same command a stance taken at once uses.
			Host.ApplyStance(Active);
		}
		ReleaseActive(Host);
		if (StageSeconds[0] > 0.0 || StageSeconds[1] > 0.0)
		{
			Status += FString::Printf(TEXT("; stance in %.2f + %.2f s"), StageSeconds[0], StageSeconds[1]);
		}
		Phase = ESwitchPhase::Idle;
		StanceMode = INDEX_NONE;
		Pending = INDEX_NONE;
		ResetStages();
	}

	void FModeSwitcher::Cancel(ISwitchHost& Host, const FString& Why, bool bRestore, const FSwitchConfig& Config)
	{
		const int32 Was = Pending;
		Pending = INDEX_NONE;
		Status = FString::Printf(TEXT("%s -> %s %s"), *Host.ModeName(Active), *Host.ModeName(Was), *Why);
		Host.Report(Status, true);
		// Back to the active mode's stance from wherever the change had the
		// legs -- its first stage may have been part way, or a change before
		// this one still running -- the mode still held to what the abandoned
		// one carries until it is: those wheels may have gone part way down.
		if (bRestore && Active != INDEX_NONE && Host.IsModeActive(Active) && PlanStance(Host, Active, /*bTwoStages=*/true, Config))
		{
			Phase = ESwitchPhase::IncomingStage;
			Status += FString::Printf(TEXT("; back to its stance in %.2f + %.2f s"), StageSeconds[0], StageSeconds[1]);
			return;
		}
		ReleaseActive(Host);
		Phase = ESwitchPhase::Idle;
		StanceMode = INDEX_NONE;
		ResetStages();
	}

	void FModeSwitcher::ReleaseActive(ISwitchHost& Host)
	{
		const bool bLive = Active != INDEX_NONE && Host.IsValidMode(Active);
		if (bActiveHeld && bLive)
		{
			Host.EndHandOver(Active);
		}
		if (bAwaiting && bLive)
		{
			Host.HoldForStance(Active, false);
		}
		bActiveHeld = false;
		bAwaiting = false;
		ReleaseOutgoing(Host);
	}

	void FModeSwitcher::ReleaseOutgoing(ISwitchHost& Host)
	{
		if (HeldOutgoing != INDEX_NONE && Host.IsValidMode(HeldOutgoing))
		{
			Host.HoldOutgoingWheels(HeldOutgoing, false);
		}
		HeldOutgoing = INDEX_NONE;
	}

	bool FModeSwitcher::PlanStance(ISwitchHost& Host, int32 Mode, bool bTwoStages, const FSwitchConfig& Config)
	{
		StanceMode = Mode;
		ResetStages();
		TArray<FStanceChannel> Channels;
		if (Mode == INDEX_NONE || !Host.GetStanceChannels(Mode, Channels))
		{
			return false;
		}
		if (bTwoStages)
		{
			SplitStanceStages(Channels, Stages[0], Stages[1]);
		}
		else
		{
			// From a pose no drive mode set: every actuator together, but the
			// stance's leads (a seat carrying the rider) first when they move.
			SplitLeadStage(Channels, Stages[0], Stages[1]);
		}
		for (int32 S = 0; S < 2; ++S)
		{
			StageSeconds[S] = StanceRampSeconds(Stages[S], Config.MinStageSeconds, Config.MaxLinkageSpeed, Config.MaxMotorRate);
		}
		if (StageSeconds[0] <= 0.0 && StageSeconds[1] <= 0.0)
		{
			// A jump, as configured, or nothing to move.
			ResetStages();
			return false;
		}
		Stage = StageSeconds[0] > 0.0 ? 0 : 1;
		return true;
	}

	bool FModeSwitcher::StepStance(ISwitchHost& Host, double DeltaSeconds)
	{
		if (Stage >= 2)
		{
			return true;
		}
		const int32	 S = Stage;
		const double Duration = StageSeconds[S];
		Elapsed += FMath::Max(DeltaSeconds, 0.0);
		const bool bEnd = Elapsed >= Duration;
		Host.CommandStance(Stages[S], bEnd ? Duration : Elapsed, Duration);
		if (bEnd)
		{
			Stage = S + 1;
			Elapsed = 0.0;
			if (Stage == 1 && StageSeconds[1] <= 0.0)
			{
				Stage = 2;
			}
		}
		return Stage >= 2;
	}
} // namespace RammsDrive
