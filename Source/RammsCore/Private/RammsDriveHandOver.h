// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "RammsDriveMode.h"
#include "RammsDriveMotion.h"

class URammsRobotBaseComponent;

/**
 * Changing drive mode on the move, as plain C++ so that each piece can be
 * tested on made-up numbers. Not reflected, not exported.
 *
 * URammsDriveModeSelector measures how the chassis moves (FChassisMotionWindow)
 * and hands the switch itself to FModeSwitcher, which talks to the robot only
 * through ISwitchHost: it asks the incoming mode what of the motion it can
 * carry, has the outgoing mode bring the rest to zero and waits for the
 * measurement to show it (FHandOverGate), ramps the stance (FStanceChannel) and
 * hands over once the incoming mode's wheels are down. The modes carry the
 * motion they are handed across: the holonomic one from it to its operator's
 * command on a rate-limited twist (RampMotion), the differential one as a pull
 * towards its wheel speeds (DifferentialWheelSpeeds) while its operator holds
 * the stick (FCarry), faded out into its own command (CarryBlend).
 */
struct FRammsGroundSupport;

namespace RammsDrive
{
	/** 0 at or below 0, 1 at or above 1, and an S between: 3x^2 - 2x^3, whose
	 *  slope is 0 at both ends and 1.5 at its steepest. */
	double SmoothStep(double X);

	/** A chassis moving no faster than this (cm/s, forward and sideways each)
	 *  and turning no faster than AtRestYawDegS is at rest: a switch then
	 *  hands over at once with nothing to carry. */
	constexpr double AtRestSpeedCmS = 2.0;
	constexpr double AtRestYawDegS = 3.0;
	bool			 IsAtRest(const FRammsDriveMotion& Motion);

	/**
	 * The chassis' motion from its pose over a short window: the velocity of
	 * its centre and its rate of turn, each the least-squares slope through
	 * every pose in the window, the velocity along and across the heading at
	 * the window's mean time. Poses
	 * come once a tick; a pose older than the window is dropped, and one whose
	 * time goes back (a reset) starts the window again.
	 */
	class FChassisMotionWindow
	{
	public:
		explicit FChassisMotionWindow(double InWindowSeconds = 0.15, double InMinSpanSeconds = 0.04);

		/** A pose: the chassis centre (world cm) and its forward direction (any
		 *  length but 0), at Time (s). */
		void Add(double Time, const FVector2D& Centre, const FVector2D& Forward);

		void Reset();

		/** True once the poses held span at least the least span. */
		bool IsValid() const;

		/** The motion over the window; zero when not valid. */
		FRammsDriveMotion GetMotion() const;

		/** The time of the newest pose, or a negative number with none. */
		double GetLatestTime() const;

	private:
		struct FPose
		{
			double	  Time = 0.0;
			FVector2D Centre = FVector2D::ZeroVector;
			/** Heading (rad), unwrapped against the pose before it. */
			double Yaw = 0.0;
		};
		TArray<FPose> Poses;
		double		  WindowSeconds;
		double		  MinSpanSeconds;
	};

	/** What the selector holds a hand-over to. */
	struct FHandOverLimits
	{
		/** The sideways speed (cm/s) the incoming mode will take over. */
		double MaxSidewaysCmS = 2.0;
		/** The yaw rate (deg/s) past what the incoming mode can turn it will
		 *  take over. */
		double MaxYawExcessDegS = 3.0;
		/** How long (s) the measurement must stay within both. */
		double SustainSeconds = 0.1;
		/** How long (s) the outgoing mode has to get there before the switch is
		 *  refused. */
		double TimeoutSeconds = 3.0;
	};

	/** How far a measured motion is from what a mode can carry: X the sideways
	 *  speed (cm/s), Y the yaw rate (deg/s), each as a magnitude. */
	FVector2D MotionExcess(const FRammsDriveMotion& Measured, const FRammsDriveMotion& Carriable);

	/** True when the excess is past either limit: the outgoing mode has to take
	 *  it off before the incoming one can take the robot over. */
	bool NeedsHandOver(const FRammsDriveMotion& Measured, const FRammsDriveMotion& Carriable, const FHandOverLimits& Limits);

	/**
	 * True when the incoming mode cannot carry the measured motion (past the
	 * limits) and the outgoing one can: a motion the outgoing mode drives, which
	 * it can take off first. A motion neither carries -- a slide on a slope under
	 * a mode that cannot move sideways either -- is not the outgoing mode's
	 * doing, and asking it to take it off would only wait out the timeout.
	 */
	bool NeedsHandOverBetween(const FRammsDriveMotion& Measured, const FRammsDriveMotion& OutgoingCarriable,
		const FRammsDriveMotion& IncomingCarriable, const FHandOverLimits& Limits);

	enum class EHandOverGate : uint8
	{
		/** Not yet within the limits long enough. */
		Waiting,
		/** Within them for SustainSeconds: hand over. */
		Ready,
		/** TimeoutSeconds went by first: refuse. */
		TimedOut,
	};

	/** The wait for the outgoing mode to take off what the incoming one cannot
	 *  carry, tick by tick on measured motion. A tick with no measurement
	 *  (bMeasured false: the window restarting after a reset, say) is not
	 *  within the limits: the gate never opens on no data. */
	struct FHandOverGate
	{
		double Elapsed = 0.0;
		double Within = 0.0;

		void		  Reset();
		EHandOverGate Step(const FRammsDriveMotion& Measured, const FRammsDriveMotion& Carriable, const FHandOverLimits& Limits,
			double DeltaSeconds, bool bMeasured = true);
	};

	/** One actuator a stance change moves: a linkage axis (cm) or a motor
	 *  (its own units, radians for a hinge), from where it is to where the
	 *  stance wants it. */
	struct FStanceChannel
	{
		FName  Id;
		bool   bMotor = false;
		double From = 0.0;
		double To = 0.0;
		/** A linkage endpoint's height (the main wheel's, up positive), rather
		 *  than its fore/aft position. */
		bool bHeight = false;
		/** One of the stance's LeadMotorIds (FRammsDriveStance): moved first,
		 *  alone, when the stance is taken from a pose no drive mode set. */
		bool bLead = false;
		/** The fastest this channel may move (its units per second, at the
		 *  S-curve's peak), under the switch's own limit; 0: that limit
		 *  (FRammsDriveStance::LeadMaxMotorRate for a lead). */
		double MaxRate = 0.0;
		/** A lead of a stance whose leads move before the hand-over in a change
		 *  from another drive mode's stance too (FRammsDriveStance::
		 *  bLeadsBeforeHandOver): in that change's first stage. */
		bool bBeforeHandOver = false;
	};

	/** A lead moving less than this (its units: radians for a hinge) is as good
	 *  as there -- a crossing that finished in the stance leaves its seat that
	 *  near -- and goes with everything else rather than in a stage of its own. */
	constexpr double LeadMoveTolerance = 0.02;

	/**
	 * A stance taken from a pose no drive mode set, in one stage -- or, when
	 * some of its LeadMotorIds move (more than LeadMoveTolerance), in two:
	 * those first, everything else after. OutSecond is empty when no lead
	 * moves.
	 */
	void SplitLeadStage(const TArray<FStanceChannel>& Channels, TArray<FStanceChannel>& OutFirst, TArray<FStanceChannel>& OutSecond);

	/**
	 * A stance change in two stages, wheels down before wheels up: where the
	 * linkage endpoints (the main wheels) go down -- their heights falling, on
	 * the whole -- the linkage axes first and the motors (the corner legs)
	 * after; where they go up, the motors first and the linkage axes after.
	 * With no linkage height moving, all of it in the first stage. A channel
	 * bBeforeHandOver is in the first stage either way.
	 */
	void SplitStanceStages(const TArray<FStanceChannel>& Channels, TArray<FStanceChannel>& OutFirst, TArray<FStanceChannel>& OutSecond);

	/**
	 * How long a stance change takes: at least MinSeconds, and long enough
	 * that on the S-curve (SmoothStep) no linkage axis moves faster than
	 * MaxLinkageSpeed (cm/s) and no motor faster than MaxMotorRate (units/s)
	 * at the curve's steepest. A limit at or below 0 does not apply; 0 when
	 * none does or nothing moves -- the stance is then taken at once, a jump.
	 */
	double StanceRampSeconds(const TArray<FStanceChannel>& Channels, double MinSeconds, double MaxLinkageSpeed, double MaxMotorRate);

	/** Where a channel is Elapsed seconds into a change of Duration seconds:
	 *  every channel on the same S-curve, so they all arrive together. */
	double StanceRampValue(const FStanceChannel& Channel, double Elapsed, double Duration);

	/**
	 * Where a stance change starts a motor that carries a command offset
	 * (URammsRobotBaseComponent::SetMotorCommandOffset). A ramp commands
	 * baselines, and the offset rides on top of them: started from where the
	 * joint is, the ramp would take the offset into the baseline and the motor
	 * would jump by it. So in the baseline's terms: Baseline itself while the
	 * joint is where it was told to be (within Tolerance of Effective, the
	 * baseline plus the offset as told), else the joint less what the offset
	 * adds (Effective - Baseline: less than the offset where the sum is
	 * against the motor's range).
	 */
	double StanceStartUnderOffset(double Baseline, double Effective, double Joint, double Tolerance);

	/**
	 * Where a stance change starts a motor of Base, in the terms a ramp
	 * commands it in (baselines). With no command offset on it: what a stance
	 * last commanded it (StanceCommanded, null for none) while its joint is
	 * still within Tolerance of that -- its servo error is not a move to make
	 * -- else where its joint is. Under an offset that rule would always pick
	 * the joint, which stands off every baseline by the offset:
	 * StanceStartUnderOffset then, on the base's own record of the baseline
	 * and of what the motor was told.
	 */
	double StanceMotorStart(const URammsRobotBaseComponent& Base, FName MotorId, const float* StanceCommanded, float Tolerance);

	/**
	 * From moved towards To by at most LinearAccel * DeltaSeconds of
	 * velocity (forward and right together, along the straight way between
	 * them, cm/s^2) and YawAccel * DeltaSeconds of yaw rate (deg/s^2). A
	 * limit at or below 0 does not apply.
	 */
	FRammsDriveMotion RampMotion(const FRammsDriveMotion& From, const FRammsDriveMotion& To, double LinearAccel, double YawAccel,
		double DeltaSeconds);

	/** True when A and B are within Tolerance of each other in every term
	 *  (cm/s, and deg/s for the yaw rate). */
	bool MotionsEqual(const FRammsDriveMotion& A, const FRammsDriveMotion& B, double Tolerance = 1e-3);

	/** What a differential drive can carry of a motion: its forward speed, no
	 *  sideways speed, its yaw rate within MaxYawDegS (at or below 0: any). */
	FRammsDriveMotion DifferentialCarriable(const FRammsDriveMotion& Motion, double MaxYawDegS);

	/** A differential drive's left (X) and right (Y) wheel ground speeds
	 *  (cm/s) for a motion, wheels TrackWidthCm apart: the outer wheel of a
	 *  right turn is the left one. */
	FVector2D DifferentialWheelSpeeds(const FRammsDriveMotion& Motion, double TrackWidthCm);

	/** The weight of the operator's command, 0..1, SinceHoldEnded seconds into
	 *  a carried motion's blend of BlendSeconds (at or below 0: at once). */
	double CarryBlend(double SinceHoldEnded, double BlendSeconds);

	/** A holonomic drive's normalised command (X forward, Y right, Z yaw,
	 *  each -1..1) for a motion, at full stick MaxLinearCmS and MaxYawDegS. */
	FVector HolonomicCommand(const FRammsDriveMotion& Motion, double MaxLinearCmS, double MaxYawDegS);

	/** The motion a holonomic drive's normalised command asks for. */
	FRammsDriveMotion HolonomicMotion(const FVector& Command, double MaxLinearCmS, double MaxYawDegS);

	/** The least a drive mode's speed scale goes (IRammsDriveMode::
	 *  SetDriveSpeedScale): a request slows the robot, it never stops it. */
	constexpr double MinDriveSpeedScale = 0.1;
	/** The longest a request stands without being renewed (s), whatever its
	 *  requester asks: one that stops asking is gone within this. */
	constexpr double MaxDriveSpeedScaleHoldSeconds = 2.0;

	/**
	 * The requests to go slower a drive mode holds (IRammsDriveMode::
	 * SetDriveSpeedScale), on the mode's own clock (simulated time where
	 * there is one).
	 *
	 * Set: Requester's request becomes Scale01, held within
	 * [MinDriveSpeedScale, 1], until Now + HoldSeconds (no longer than
	 * MaxDriveSpeedScaleHoldSeconds). A scale of 1 or more, one that is not a
	 * number, or a HoldSeconds of 0 or less withdraws Requester's request.
	 * Get: the least of the requests still standing at Now, 1 with none. A
	 * request stands while its Set time <= Now < its end: one whose time has
	 * run out is dropped, and so is one made at a later time than Now (the
	 * clock was set back: a simulation reset, and nothing asked before it
	 * stands).
	 */
	struct FSpeedScaleRequests
	{
		void   Set(FName Requester, double Scale01, double HoldSeconds, double Now);
		double Get(double Now);
		/** Every request dropped: the mode stood down, or took over. */
		void  Reset() { Requests.Reset(); }
		int32 Num() const { return Requests.Num(); }

	private:
		struct FRequest
		{
			FName  Requester;
			double Scale = 1.0;
			double SetAt = 0.0;
			double Until = 0.0;
		};
		TArray<FRequest, TInlineAllocator<2>> Requests;
	};

	/**
	 * A drive mode held back (IRammsDriveMode::HoldBack), on the mode's own
	 * clock. Once a tick, Step gives what it is to drive of what its operator
	 * asks (X forward, Y to the right, Z turning right): all of it while
	 * nobody holds it; held, anything but the ways it is held from -- and
	 * held from going forward, nothing until the robot no longer does.
	 */
	struct FDriveHold
	{
		void	Set(FName Requester, ERammsDriveWays Ways, double HoldSeconds, double Now);
		FVector Step(const FVector& Asked, double ForwardCmS, double Now);
		bool	IsHolding() const { return Held != ERammsDriveWays::None; }
		void	Reset();

	private:
		struct FRequest
		{
			FName			Requester;
			ERammsDriveWays Ways = ERammsDriveWays::None;
			double			SetAt = 0.0;
			double			Until = 0.0;
		};
		TArray<FRequest, TInlineAllocator<2>> Requests;
		ERammsDriveWays						  Held = ERammsDriveWays::None;
		bool								  bStood = false;
	};
	/** Held back, the robot no longer goes forward under this (cm/s). */
	constexpr double DriveHoldRestCmS = 3.0;

	/** A motion at Scale of its pace: forward, sideways and turning alike, so
	 *  the path is the same one. The motion itself at a Scale of 1 or more. */
	FRammsDriveMotion ScaledMotion(const FRammsDriveMotion& Motion, double Scale);

	/** A differential drive's two wheel speeds at Scale of their pace: both
	 *  alike, so the curve driven is the same one. Untouched at a Scale of 1
	 *  or more. (After the stick's own mix and its limit, not before: a stick
	 *  held in a corner, whose mix is cut back to the top speed, would
	 *  otherwise not be slowed at all until the scale was under that cut.) */
	void ScaleWheelSpeeds(float& InOutLeft, float& InOutRight, double Scale);

	/**
	 * A motion handed to a mode as it takes over, and how far through
	 * carrying it the mode is: held while its operator keeps commanding what
	 * they were at the hand-over, for the hold handed with it, then given up to
	 * the operator's command over a blend; the hold ends early when they stop
	 * (the caller says which: bOperatorCommanding).
	 */
	struct FCarry
	{
		bool			  bActive = false;
		bool			  bHolding = false;
		FRammsDriveMotion Motion;
		double			  HoldLeft = 0.0;
		/** Seconds since the hold ended (the blend's clock). */
		double SinceHold = 0.0;

		void Begin(const FRammsDriveMotion& InMotion, double HoldSeconds, bool bOperatorCommanding);
		/** Advance by DeltaSeconds; the hold ends early once the operator stops
		 *  commanding motion. */
		void Step(double DeltaSeconds, bool bOperatorCommanding);
		void End();
	};

	// --- holding still ------------------------------------------------------------
	//
	// With no command from its operator a drive mode holds the robot where it
	// comes to rest, on a slope too, rather than letting its wheels roll free:
	// each wheel it drives is held at the angle it stopped at. A wheel under a
	// speed loop (the robot base's) is asked a rate back towards that angle
	// (FWheelHold); a torque-driven one is given the torque itself, by a stiff
	// loop on its angle whose target first brakes the wheel to rest
	// (FTorqueHold).

	/** How long (simulated seconds) after a drive mode's first tick it holds
	 *  nothing: the robot is being put down as it spawns and the selector
	 *  jumps its legs into the initial stance -- a leg carrying its
	 *  wheel fore/aft -- and a wheel held at its angle meanwhile would drag
	 *  the chassis back (and, one side before the other, turn it) instead of
	 *  rolling with its leg. */
	constexpr double SpawnSettleSeconds = 1.0;

	/** The development switch ramms.Drive.HoldWhenIdle (1 by default): 0 turns
	 *  every drive mode's hold off, for A/B runs. */
	bool HoldWhenIdleEnabled();

	/** The development switch ramms.Drive.HoldBrakes (1 by default): 0 holds
	 *  with torque alone where the backend has brakes too, for A/B runs. */
	bool HoldBrakesEnabled();

	/**
	 * The development switch ramms.Drive.Fixes (all on by default), for A/B
	 * runs: which of the differential drive's later behaviours are on, as
	 * bits. Off, each is as the drive was before it.
	 *   1 (FixHoldTiming)  the torque hold's error terms taken against its
	 *                      target at the moment the wheel was read, its
	 *                      ramp-in taken over the tick;
	 *   2 (FixPhysicsRate) the part of the hold and of the speed loop that
	 *                      answers a wheel's rate run at the physics rate
	 *                      where the backend runs one (SetMotorVelocityServo);
	 *   4 (FixGravity)     the slope's loads fed forward and carried across a
	 *                      hold's release (FDriveGround, ReleaseLoads);
	 *   8 (FixGrip)        the hold's braking kept within what the drive
	 *                      wheels grip (GripBrakingDecel), and the speed
	 *                      loops' push within what leaves the robot's other
	 *                      wheels down (PitchDrivingForce).
	 */
	int32			DriveFixes();
	constexpr int32 FixHoldTiming = 1;
	constexpr int32 FixPhysicsRate = 2;
	constexpr int32 FixGravity = 4;
	constexpr int32 FixGrip = 8;

	/** A drive mode holding the robot still closes its wheels' brakes once the
	 *  robot moves slower than this (cm/s), and opens them again for its own
	 *  hold to take the robot back if they let it move faster than
	 *  BrakeSlipCmS: the differential drive's HoldBrakeSpeedCmS and
	 *  HoldBrakeSlipCmS. */
	constexpr double BrakeAtRestCmS = 2.0;
	constexpr double BrakeSlipCmS = 4.0;

	/**
	 * Close the parking brake (URammsRobotBaseComponent::SetMotorBrake) of each
	 * of Motors that has one, unless ramms.Drive.HoldBrakes is 0, each added
	 * to InOutBraked; its motor applies nothing beneath it. A braked wheel is
	 * held by its brake alone: it must not be commanded a speed as well (the
	 * backend would open the brake for it). True if InOutBraked holds any.
	 */
	bool EngageBrakes(URammsRobotBaseComponent& Base, TConstArrayView<FName> Motors, TArray<FName>& InOutBraked);

	/** Open every brake in InOutBraked, and empty it. */
	void ReleaseBrakes(URammsRobotBaseComponent& Base, TArray<FName>& InOutBraked);

	/**
	 * A drive mode's clock from one tick to the next: OutDt, the seconds since
	 * the last tick (0 on the first); InOutFirst, the first tick's time (from
	 * which SpawnSettleSeconds runs); InOutLast, this tick's. Returns true when
	 * the clock went back -- the simulation was reset (the physics' clock
	 * restarted, the robot back at its start pose, every wheel's angle with
	 * it): nothing held before may stand, and the first second without a hold
	 * starts again from T, as at the spawn.
	 */
	bool AdvanceHoldClock(double T, double& InOutFirst, double& InOutLast, double& OutDt);

	/**
	 * A wheel's angle for holding it still: the backend's reading while it
	 * follows the wheel's rate, else the rate integrated. A reading that does
	 * not move while the rate turns the wheel through CheckRad (a backend that
	 * reports no angle for a continuous wheel reads 0 throughout) is not an
	 * angle: a hold on it would brake the wheel towards a target the reading
	 * never reaches and drive it on instead. Decided once, the first time the
	 * rate has turned the wheel through CheckRad.
	 */
	struct FWheelAngle
	{
		/** The rate's travel (rad) over which the reading is checked, and the
		 *  least share of it the reading must have moved. */
		static constexpr double CheckRad = 0.2;
		static constexpr double FollowShare = 0.25;

		bool   bStarted = false;
		bool   bDecided = false;
		bool   bReadingFollows = true;
		double Integrated = 0.0;
		double ReadingAtStart = 0.0;
		double Offset = 0.0;
		double Value = 0.0;

		/** The angle now (rad), from the reading and the rate (rad/s) over
		 *  DeltaSeconds since the last update. */
		double Update(double Reading, double Rate, double DeltaSeconds);
		/** Start again (the simulation reset). */
		void Reset() { *this = FWheelAngle(); }
	};

	/** The torque (N.m) on each of Wheels drive wheels of RadiusCm that holds
	 *  a robot of MassKg on ground rising GradeDeg ahead -- positive drives it
	 *  forward, uphill; a holding loop begun with it as its integral takes the
	 *  slope's pull at once rather than finding it as the robot sags back. */
	double GroundHoldTorque(double MassKg, double GradeDeg, double RadiusCm, int32 Wheels);

	/** A wheel under a speed loop held at an angle: the speed loop's own
	 *  integral carries the load (a slope's pull), this brings the wheel back
	 *  to where it was latched. */
	struct FWheelHold
	{
		/** The rate asked per rad off the angle held (1/s), and the most asked
		 *  either way (rad/s). */
		static constexpr double Gain = 4.0;
		static constexpr double MaxRate = 1.0;

		bool   bHeld = false;
		double Anchor = 0.0;

		/** Hold the wheel at Angle (rad), its angle now. */
		void Latch(double Angle)
		{
			bHeld = true;
			Anchor = Angle;
		}
		void Release() { bHeld = false; }
		/** The rate (rad/s) to ask the wheel's speed loop for, at Angle: back
		 *  towards the angle held, Gain per rad, at most MaxRate; 0 when not
		 *  held. */
		double Rate(double Angle) const;
	};

	/** How a torque-driven wheel is held: a loop on its angle, stiff enough to
	 *  stop a robot on a slope within a centimetre or two and settle in about
	 *  a second, braking it to rest first at no more than Decel. */
	struct FTorqueHoldGains
	{
		/** N.m per rad, N.m per rad/s, N.m per rad-second. */
		double Kp = 0.0;
		double Kd = 0.0;
		double Ki = 0.0;
		/** The most torque (N.m) either way. */
		double MaxTorque = 0.0;
		/** How fast (rad/s^2) the target brakes from the wheel's rate to rest. */
		double Decel = 0.0;
		/** The wheel's share of the robot (kg m^2): the target's braking is fed
		 *  forward as this times its deceleration. */
		double Inertia = 0.0;
		/** How long (s) the target's braking takes to reach Decel from none
		 *  once a hold begins (0: at once), as a power chair's controller
		 *  eases into braking when its stick is let go. */
		double RampInSeconds = 0.0;
		/** A hold begun eased (FTorqueHold::bEaseToRest): how long (s) from
		 *  rest at Decel its target starts easing off (0: BrakeTaperSeconds). */
		double TaperSeconds = 0.0;
		/** The most (rad/s^2) the target may brake at whatever it is asked
		 *  (twice Decel while a slope pulls the wheel on): what the wheels
		 *  grip (GripBrakingDecel). 0: no such limit. */
		double MaxDecel = 0.0;
		/**
		 * The loop as it was before ramms.Drive.Fixes' FixHoldTiming, for A/B
		 * runs. The target is kept one tick ahead of the wheel's reading: each
		 * Step moves it on over the tick that has passed, which stands for the
		 * tick to come, and feeds the braking of that move forward. As it was,
		 * the error terms were then taken against the target moved on -- the
		 * rate term charging the wheel for not yet having slowed as the target
		 * is about to (on top of the braking fed forward for the same slowing,
		 * and the more of it the coarser the tick), the angle term driving it
		 * on by the tick's travel -- and the ramp-in was taken at the end of
		 * the tick, so that a coarser tick braked harder sooner (a tick's
		 * length over RampInSeconds of the whole on the first tick). Now both error terms are
		 * taken against the target where it stood when the wheel was read, and
		 * the ramp-in is its mean over the tick.
		 */
		bool bLegacyTiming = false;
	};

	/** The share of a motor's torque the target's braking may take at most
	 *  (TorqueHoldGains): the rest is the loop's. */
	constexpr double TorqueDecelShare = 0.8;
	/** The share in force: a robot's authored one (URammsDifferentialDriveController::BrakeMotorTorqueShare;
	 *  kept within 0.05 and 1), or what the development switch ramms.Drive.BrakeTorqueShare is set to, for
	 *  A/B runs on any robot. */
	double TorqueDecelShareNow(double Authored = TorqueDecelShare);

	/** Gains for a wheel carrying InertiaKgM2 of the robot (its share of the
	 *  mass times the radius squared) with a motor of MaxTorqueNm: a loop of
	 *  about 6 rad/s, damped 0.8, its integral over half a second; the target
	 *  braking at DecelCmS2 over a wheel of RadiusCm -- at most what
	 *  TorqueShare of the motor's torque gives the wheel's share -- reaching
	 *  it over RampInSeconds, eased off (if eased) from TaperSeconds of rest. */
	FTorqueHoldGains TorqueHoldGains(
		double InertiaKgM2, double MaxTorqueNm, double RadiusCm, double DecelCmS2, double RampInSeconds = 0.0, double TaperSeconds = 0.0,
		double TorqueShare = TorqueDecelShare);

	/**
	 * A torque-driven wheel held still: Begin from its angle and rate now;
	 * the target then brakes to rest at the gains' Decel (reached over their
	 * RampInSeconds) -- twice that while
	 * the wheel runs on ahead of it, or as fast as the wheel slows if that is
	 * faster (CatchUpRadS) -- and stays there, and
	 * Step gives the torque that holds the wheel on it (proportional, rate and
	 * integral, the integral frozen while the torque is at its limit, and the
	 * target's braking fed forward through the wheel's inertia). The
	 * torque Step gave last is kept, for a release that fades it out rather
	 * than dropping it.
	 */
	struct FTorqueHold
	{
		/** A wheel the loop's own torque has driven this much (rad/s) off its
		 *  target -- off it the way the last torque pushed -- FreeSpinTicks
		 *  ticks running is not one the loop holds: it carries none of the
		 *  robot (in the air), against whose share of the robot the gains were
		 *  set, and the loop, closed once a tick, spins it up (tens of rad/s
		 *  within a second). The hold lets go of it (no torque) until it turns
		 *  slower than RearmRadS, then holds it again where it is. A loaded
		 *  wheel stays well inside it -- one the slope runs off against the
		 *  torque is held on, and one tick's reading of a jolted wheel (over
		 *  15 rad/s, seen once) is not enough to let go of it. */
		static constexpr double FreeSpinRadS = 8.0;
		static constexpr int32	FreeSpinTicks = 3;
		static constexpr double RearmRadS = 0.5;
		/** While braking, the most (rad/s) the target may run ahead of a wheel
		 *  slowing faster than it: beyond, the target is brought back to the
		 *  wheel (its angle, and its rate plus this). */
		static constexpr double CatchUpRadS = 0.5;
		/** While braking, a wheel running more than CatchUpRadS ahead of its
		 *  target (a slope pulling it on) has the target brake this many times
		 *  as hard as the gains' Decel. */
		static constexpr double PulledOnDecelScale = 2.0;
		/** A hold begun eased (bEaseToRest) has its target's braking eased
		 *  off as it comes to rest: once its rate is within this long (s; the
		 *  gains' TaperSeconds where they give one) of
		 *  rest at its deceleration, it slows in proportion to what is left
		 *  (a first-order approach), never below BrakeTaperFloor of the
		 *  deceleration. A target stopped in one step leaves a loop closed
		 *  once a game tick to carry the wheel past and back (the tests'
		 *  made-up wheel, on a 62.5 ms tick: about 2 cm/s of roll-back after
		 *  a stop from speed). */
		static constexpr double BrakeTaperSeconds = 0.3;
		static constexpr double BrakeTaperFloor = 0.15;
		/** A hold begun eased, its braking done without a slope pulling the
		 *  wheel on: a wheel that runs on past where its target stopped (the
		 *  robot braked harder than its tyres grip, its wheels' reading
		 *  swinging through rest for a tick and stopping the target there) is
		 *  held where it comes to rest rather than pulled back to the
		 *  target's stop: for SettleSeconds after the target stops, the
		 *  target follows the wheel on the way it was braked from (never
		 *  back), at most SettleMaxRad, the integral kept from pushing it back
		 *  (what it wound up behind the braking; what it began with stays).
		 *  Pulled back, a robot braked at
		 *  750 cm/s^2 on MuJoCo rolled back over a centimetre at 10 cm/s
		 *  after it stopped. */
		static constexpr double SettleSeconds = 0.5;
		static constexpr double SettleMaxRad = 0.4;

		bool bActive = false;
		/** Let go of: turning far off its target (FreeSpinRadS), and the ticks
		 *  running it has been so. */
		bool   bFree = false;
		int32  OffTicks = 0;
		double Target = 0.0;
		double TargetRate = 0.0;
		double Integral = 0.0;
		double LastTorque = 0.0;
		/** For the next Step only: the braking decided for the robot rather
		 *  than from this wheel alone (StepTorqueHoldPair) -- the target not
		 *  caught up to this wheel, and braking DecelScale times the gains'
		 *  Decel. */
		bool   bPairDecided = false;
		double DecelScale = 1.0;
		/** Ease the target to rest (BrakeTaperSeconds) -- except in a braking
		 *  a slope has pulled the wheel on ahead of its target in, where easing
		 *  off would only let it run further (bPulledThisBraking: held for the
		 *  rest of the braking, so a wheel read noisily either side of its
		 *  target does not ease the braking off and on; and only once pulled on
		 *  PulledOnTicks ticks running, PulledTicks the count: braked hard on
		 *  MuJoCo, a wheel's reading ran a tick ahead of its target on the flat;
		 *  and not once its target has been caught up to it (CatchUpRadS,
		 *  bCaughtUpThisBraking): a wheel braked harder than its tyre grips
		 *  skids, its target follows it down, and the robot's way spins it up
		 *  again ahead of the target -- the robot running on, not a slope). */
		static constexpr int32 PulledOnTicks = 3;
		bool				   bEaseToRest = false;
		bool				   bPulledThisBraking = false;
		int32				   PulledTicks = 0;
		bool				   bCaughtUpThisBraking = false;
		/** How long (s) the target has been braking since Begin (the gains'
		 *  RampInSeconds). */
		double BrakingSeconds = 0.0;
		/** Settling (SettleSeconds): the way (+1, -1) an eased hold braked the
		 *  wheel from (0: none, or settled); how long (s) its target has been at
		 *  rest (-1: not yet) and how far (rad) it has followed the wheel since. */
		double SettleSign = 0.0;
		double SettleElapsed = -1.0;
		double SettledRad = 0.0;
		/** The integral (N.m) Begin started the loop with. */
		double BeganIntegral = 0.0;
		/** Stepped since Begin: a step over no time keeps the torque it gave last. */
		bool bStepped = false;
		/**
		 * For the next Step: whether the ground bears this wheel (true where
		 * nobody says). One that bears nothing UnloadedTicks ticks running is
		 * let go of as one spun off its target is (bFree), what its integral
		 * held kept for when it bears again: it carries none of the robot, and
		 * the loop's torque would only spin it.
		 */
		static constexpr int32 UnloadedTicksToFree = 2;
		bool				   bBearing = true;
		int32				   UnloadedTicks = 0;
		bool				   bFreeUnloaded = false;
		/** For the next Step only: a torque (N.m) added to what the loop gives, within its limit and outside its
		 *  integral: what the caller knows this wheel needs beside the loop's own (its side's share of the
		 *  braking with the robot's centre of mass off the middle between two wheels braked as one). */
		double FeedForward = 0.0;
		/** For the next Step: a wheel let go of that the ground is known to bear again is held again at once,
		 *  braked from the rate it turns at, rather than left free until it is slow (RearmRadS): on a slope a
		 *  robot with one wheel let go swings round the other and that wheel never slows. Set by a caller that
		 *  knows the wheel bears and runs the rate term at the physics rate (a bearing wheel is then not spun). */
		bool bRearmBearing = false;
		/**
		 * The last Step's torque taken apart, for a caller that hands the part
		 * answering the wheel's rate to a loop run at the physics rate
		 * (URammsRobotBaseComponent::SetMotorVelocityServo): the torque is
		 * ServoStatic + ServoDamping x (reference - rate), the reference
		 * ServoRate (rad/s) at the Step and changing at ServoAcceleration
		 * (rad/s^2) until the next. Closed once a tick, the rate term's gain
		 * (sized for the wheel's share of the robot) times the tick over a
		 * free wheel's own inertia is in the tens, where over 2 grows: a wheel
		 * that let go of the ground was thrown from one torque limit to the
		 * other. At the physics rate it is a damper.
		 */
		double ServoStatic = 0.0;
		double ServoDamping = 0.0;
		double ServoRate = 0.0;
		double ServoAcceleration = 0.0;

		/** Hold from Angle (rad), braking from Rate (rad/s); Integral (N.m) is
		 *  what the loop starts holding with -- a slope's pull already known
		 *  (GroundHoldTorque), or what a hold just ended held -- 0 to find it;
		 *  bEase: the target eased to rest (bEaseToRest). */
		void Begin(double Angle, double Rate, double InitialIntegral = 0.0, bool bEase = false);
		void End() { bActive = false; }
		/** The torque (N.m) this tick, with the wheel at Angle (rad) turning
		 *  at Rate (rad/s), DeltaSeconds since the last; 0 when not active. */
		double Step(double Angle, double Rate, double DeltaSeconds, const FTorqueHoldGains& Gains);
		/** At rest on its target: braking done. */
		bool IsBraked() const { return bActive && TargetRate == 0.0; }
	};

	/**
	 * Two torque-held wheels of one robot, one each side (a differential
	 * drive): if their errors (target less angle, rad, each wheel in its own
	 * motor's sense, both turning the same way when the robot drives
	 * straight) differ by more than MaxDifferenceRad, move their targets
	 * towards each other's -- half the excess each, so what they hold the
	 * robot at along its way is unchanged -- until they differ by that much:
	 * the hold then never turns the robot back by more than that, whatever
	 * the wheels did since it began (one slipped while braking, a leg dragged
	 * one). Nothing unless both are held and neither is let go of.
	 */
	void BoundTurnError(FTorqueHold& Left, double LeftAngle, FTorqueHold& Right, double RightAngle, double MaxDifferenceRad);

	/**
	 * One tick of two torque-held wheels of one robot, one each side, braking
	 * as one: whether the robot slows faster than its targets (their targets
	 * then follow it, CatchUpRadS) or runs on ahead of them (a slope pulling
	 * it on: PulledOnDecelScale) is decided on the two wheels' mean rate
	 * against their targets' mean, and both targets are moved alike -- each
	 * wheel deciding for itself on its own reading (up to a rad/s off on a
	 * loaded wheel for a tick) would brake the two sides differently and turn
	 * the robot. Then BoundTurnError, then each wheel's Step; the torques
	 * (N.m) out.
	 */
	void StepTorqueHoldPair(FTorqueHold& Left, double LeftAngle, double LeftRate, FTorqueHold& Right, double RightAngle, double RightRate,
		double DeltaSeconds, const FTorqueHoldGains& LeftGains, const FTorqueHoldGains& RightGains, double MaxTurnDifferenceRad,
		double& OutLeftTorque, double& OutRightTorque);

	// --- the gravity loads a differential drive can know --------------------------
	//
	// Two drive wheels and whatever else the robot stands on (casters, omni
	// wheels: they roll and take no force along the ground). On a slope the
	// two drive wheels alone hold the robot against gravity's pull along the
	// ground: its part along the robot's way shared between them, and its
	// turning moment about them -- the centre of mass is seldom over the drive
	// axle -- as a difference between them. Both follow from where the robot's
	// mass is and what it stands on (FRammsGroundSupport), with no figure of
	// the robot's typed in.
	//
	// What it stands on need not be one plane: the foot or the crest of a
	// ramp, a threshold, a kerb's top with the road beside it, a twist between
	// two cross falls. So nothing is fitted through the points the robot bears
	// on. Each thing that bears is taken on its own surface (the normal its
	// contacts bear along): the ground under the drive wheels is the surface
	// those two bear on, and what the wheels must hold is gravity's pull along
	// it together with the part along it of every other surface's push on the
	// robot. On one plane that part is nothing and the pull is the plane's; on
	// a level step it is nothing at all, whatever heights the wheels stand at;
	// with the other wheels on a ramp the drive wheels have not reached, it is
	// the ramp's push back on them.
	//
	// The turning moment is worked out for drive wheels that bear on a point
	// and other wheels that hold nothing sideways. A tyre that bears on points
	// apart across its tread (a flat cylinder in a simulator) holds a turning
	// moment of its own by friction, so such a robot keeps its heading across
	// a slope with less between its two motors than is fed here, and the tyres
	// take the difference. That was tried the other way -- only what is beyond
	// the tyres' own hold fed forward -- and left out: it gave up the straight
	// start across a slope for nothing measurable elsewhere.

	/** What a differential drive stands on, reduced to what its wheels' loads follow from. */
	struct FDriveGround
	{
		/** Both drive wheels bear, on a surface within MaxSlopeDeg of level. */
		bool					bValid = false;
		static constexpr double MaxSlopeDeg = 30.0;
		/** A body other than the drive wheels bearing on a surface further than this from the drive wheels'
		 *  is against an edge or a face, not standing on ground: its push is not gravity's to hold (it is
		 *  as hard as the drive pushes the robot against it, and fed forward would feed itself). */
		static constexpr double MaxOtherSlopeDeg = 20.0;
		double					MassKg = 0.0;
		/** What pulls the robot along its way over the ground under the drive wheels (N; negative pulls it
		 *  back): gravity's part along it and the other surfaces' push along it. And the robot's weight
		 *  normal to that ground (N). */
		double AlongForceN = 0.0;
		double NormalWeightN = 0.0;
		/** What the right drive wheel must push forward more than the left to hold the turning moment about
		 *  the drive wheels of gravity and of the surfaces' push (N). */
		double TurnForceN = 0.0;
		/** The centre of mass: ahead of the drive wheels' contact line along the ground (m; negative behind),
		 *  and above the ground (m). */
		double CentreAheadM = 0.0;
		double CentreHeightM = 0.0;
		/** ...and to the right of the middle between the drive wheels (m): a base kept level on a slope across
		 *  the robot carries it uphill of the middle. */
		double CentreRightM = 0.0;
		/** The drive wheels' bearing points apart (m). */
		double TrackM = 0.0;
		/** Where the rest of the robot bears, behind the drive wheels' contact line (m; negative ahead): all
		 *  of it together, by load. For a log: with supports either side of the drive wheels it is no lever
		 *  arm. */
		double SupportBehindM = 0.0;
		/** The rest of the robot ahead of the drive wheels' line and behind it, each side on its own: what
		 *  it bears (N) and how far from the line (m, by load; 0 where that side bears nothing). */
		double OtherAheadN = 0.0;
		double OtherAheadM = 0.0;
		double OtherBehindN = 0.0;
		double OtherBehindM = 0.0;
		/** The drive wheels' loads (N: left, right) and the lesser of their contacts' friction coefficients (0: not known). */
		double LeftLoadN = 0.0;
		double RightLoadN = 0.0;
		double Friction = 0.0;
		/** The ground under the drive wheels: its rise ahead and its fall to the right (deg), for a log. */
		double GradeDeg = 0.0;
		double CrossFallDeg = 0.0;
	};

	/** Support (its wheels the left and the right drive wheel, in that order) reduced; not valid where the
	 *  robot does not stand on both, or the backend gives no surface for them. Up is the world's (gravity
	 *  straight down it). */
	FDriveGround ReduceGround(const FRammsGroundSupport& Support, const FVector& Up = FVector::UpVector);

	/** The torque (N.m: X left, Y right) the two drive wheels of RadiusCm need to hold the robot against
	 *  gravity where it stands, each kept within what its tyre grips (its load times the friction, where
	 *  known); zero where Ground is not valid. Zero on the flat. */
	FVector2D GravityWheelTorques(const FDriveGround& Ground, double RadiusCm);

	/**
	 * What the right drive wheel must push forward more than the left (N) for
	 * the robot to speed up or slow straight under a net force of NetForceN
	 * along its way (what the two wheels push with beyond gravity's pull): the
	 * two forces' moment about the centre of mass must be nothing, and a centre
	 * of mass off the middle between the wheels (FDriveGround::CentreRightM)
	 * wants the side it is nearer to push more. Zero where Ground is not valid.
	 */
	double AccelerationTurnForce(const FDriveGround& Ground, double NetForceN);

	/** The share of a tyre's grip braking may ask for (GripBrakingDecel): the rest is margin. */
	constexpr double BrakingGripShare = 0.8;
	/** The share of the load on the wheels the weight is thrown off that braking may take from them
	 *  (GripBrakingDecel): the rest keeps them on the ground. */
	constexpr double BrakingPitchShare = 0.8;
	/** The share in force: a robot's authored one (URammsDifferentialDriveController::BrakePitchShare; kept
	 *  within 0 and 2), or what the development switch ramms.Drive.BrakePitchShare is set to, for A/B runs
	 *  on any robot (0: braking is not kept within it). */
	double BrakingPitchShareNow(double Authored = BrakingPitchShare);

	/**
	 * The most (cm/s^2) the two drive wheels may slow the robot at, travelling
	 * the way of TravelSign (+1 ahead, -1 back). The braking force acts at the
	 * ground under a centre of mass h above it, so the weight is thrown the
	 * way the robot travels, by h F over the distance between what it comes
	 * off and what takes it. Two things bound the force F, by which of the
	 * robot's other supports lie that way:
	 *
	 *  - Something bears on that side (stopping from reverse with the other
	 *    wheels behind the drive wheels): the weight goes onto it, at worst
	 *    all of it off the drive wheels, N = N0 - h F / L for L its distance
	 *    from the drive wheels' line, and the tyres hold while
	 *    F <= GripShare x friction x N (the lighter wheel's share of N, braked
	 *    alike with the other). N0 is what the drive wheels bear: with the
	 *    rest of the robot all on that one side, what follows from the centre
	 *    of mass (and no more than they are measured to bear); with supports
	 *    on both sides, where no such figure follows (the load is shared by
	 *    how stiffly each stands), what they are measured to bear.
	 *  - Nothing bears on that side (stopping from ahead with the other
	 *    wheels behind): the weight comes onto the drive wheels themselves,
	 *    off the supports behind the travel, which bear nothing once
	 *    h F = c W (c the centre of mass's distance from the drive wheels'
	 *    line towards them, W the weight normal to the ground): the robot
	 *    then stands on its drive wheels alone and pitches over them. F is
	 *    kept within PitchShare of that (and within the tyres' grip, which
	 *    the weight coming on seldom binds).
	 *
	 * Gravity's pull along the way is braked too, or helps. Negative where
	 * nothing can be said (Ground not valid; nothing else bears; no friction
	 * known and nothing to pitch over): no limit then.
	 */
	double GripBrakingDecel(const FDriveGround& Ground, double TravelSign, double GripShare = BrakingGripShare, double PitchShare = BrakingPitchShare);

	/**
	 * The most (N) the drive wheels may push the robot with the way of Sign (+1 ahead, -1 back), the rest of it staying on the
	 * ground: GripBrakingDecel's second bound, as a force, for a robot that is driven. Pushed, its weight is thrown the other
	 * way; where nothing of it bears there it comes off what does on this side, and all of it once Height x F is the weight's
	 * moment about the drive wheels' line, when the robot pitches over them. PitchShare of that, and half as much while
	 * nothing bears there any more, so that it comes down again -- whatever the push is for: the robot's speeding up, or what
	 * pulls it along its way. But no less than holds that pull and gives the robot
	 * LeastCmS2: on a slope steeper than the share has it stand on, it is driven all the same. Negative where there is no such
	 * bound: something bears on the side the weight is thrown to, no PitchShare, or Ground is not valid.
	 */
	double PitchDrivingForce(const FDriveGround& Ground, double Sign, double PitchShare, double LeastCmS2 = 0.0);

	/** What bounds a stop that brakes the robot in any direction over the ground (a holonomic mode's): PlanarBrakingDecel. */
	struct FPlanarBrakingBound
	{
		/** The most it may slow at (cm/s^2) and what sets it: the supports behind the travel keeping PitchShare of their
		 *  load (Pitch), else the tyres' grip (Grip). Negative: nothing can be said (no limit). */
		double DecelCmS2 = -1.0;
		bool   bByPitch = false;
		/** The most its turning may slow at (deg/s^2), by the tyres' grip at the wheel furthest from the centre of mass.
		 *  Negative: nothing can be said. */
		double YawDecelDegS2 = -1.0;
	};

	/**
	 * The most a robot travelling along Direction (world, horizontal) may brake at, from what it stands on (Support:
	 * Wheels are its driven wheels, every one of which brakes; Others bear and do not). Braking throws the weight the
	 * way it travels: the load-weighted supports ahead of the centre of mass along Direction (lee) take h m a / L off
	 * those behind it (wind), L the distance between the two, h the centre of mass's height over them; the wind side
	 * keeps (1 - PitchShare) of its load while a <= PitchShare N_wind L / (m h). With nothing behind bearing it is
	 * already on its edge: a pitch bound of 0. And the driven wheels' tyres hold while m a <= GripShare sum(friction N)
	 * (where their friction is known). Turning, a wheel r from the centre of mass slows at alpha r: within GripShare of
	 * its friction times g -- with Direction zero too (a turn on the spot: no linear bound, DecelCmS2 negative).
	 * RollDirections (world, one per Support.Wheels entry, in its order; none: grip alike in every direction): the way
	 * each wheel can push, an omni wheel's rollers turning freely across it, so that its grip counts only by the share
	 * of it that way gives along Direction (|roll . way|; 45 deg rollers: 0.71) and, turning, along its contact's way
	 * about the centre of mass.
	 */
	FPlanarBrakingBound PlanarBrakingDecel(const FRammsGroundSupport& Support, const FVector& Direction, double GripShare = BrakingGripShare,
		double PitchShare = BrakingPitchShare, const FVector& Up = FVector::UpVector, TConstArrayView<FVector> RollDirections = TConstArrayView<FVector>());

	/** One wheel the robot stands on, for GravityWheelForces. */
	struct FSupportWheel
	{
		/** Where it bears (world, cm) and how hard (N; 0: it bears nothing). */
		FVector Point = FVector::ZeroVector;
		double	NormalForceN = 0.0;
		/** The surface under it: its rise per unit along the world's X and Y. */
		FVector2D Gradient = FVector2D::ZeroVector;
		/** It is driven (it can push the robot along its way). */
		bool bDriven = false;
		/** Its tread holds the robot sideways (not a wheel that rolls sideways freely). */
		bool bHoldsSideways = false;
	};

	/**
	 * The force (N) along Ahead (world, level) each driven wheel must push
	 * with to hold the robot where it stands on its wheels, each perhaps on
	 * its own surface (a wheel on the kerb, the rest on the road): the
	 * surfaces bear on the wheels along their normals, and the level part of
	 * those forces is what gravity pulls the robot along the ground with --
	 * together a force and, the loads being uneven and off the robot's
	 * middle, a turning moment. The wheels that hold the robot sideways take
	 * the part across Ahead where they stand; the driven wheels take the part
	 * along it and the turning moment about that place, shared in proportion
	 * to their loads (the least forces that do, each wheel weighed by its
	 * load). OutForces: one per wheel, in order, zero for one that is not
	 * driven or bears nothing. A wheel that leaves the ground hands its share
	 * to the others in the same tick: left to speed loops' integrals, a robot
	 * crossing a kerb on a slope across it turned as its rear wheels rose.
	 * The two-wheeled case is GravityWheelTorques.
	 *
	 * bAlong false: the turning moment alone, the forces along Ahead summing
	 * to nothing -- for driven wheels that share the pull along the way with
	 * others this function is not told of (wheels that roll at an angle, on
	 * loops of their own): fed the whole pull, the wheels here would push
	 * against those.
	 */
	void GravityWheelForces(TConstArrayView<FSupportWheel> Wheels, const FVector& Ahead, TArray<double>& OutForces, bool bAlong = true);

	/**
	 * The force (N) along Ahead (world, level) each of the wheels at
	 * DrivenPoints (world, cm) must push with to hold the turning moment
	 * gravity has on a robot standing across a slope, from the robot's mass
	 * alone: gravity's pull along the ground (MassKg on the surface whose
	 * rise per unit along the world's X and Y is Gradient) acts at
	 * CentreOfMass, the wheels that hold the robot sideways hold it at HeldAt
	 * (world, cm), and where the centre of mass stands ahead of or behind
	 * that place the pull across the way turns the robot about it -- by the
	 * pull times that distance, which changes as legs walk their wheels
	 * under the robot. The forces sum to nothing along Ahead (the pull along
	 * the way is left to whatever drives the robot) and are the least that
	 * give the moment. OutForces: one per point, zero where the points stand
	 * in one line along Ahead (they hold no moment).
	 *
	 * GravityWheelForces finds the same moment from the loads the wheels
	 * bear, which in a robot at rest the mass's place decides; in one that
	 * rocks from wheel to wheel the loads swing, and a feed worked out from
	 * them swings with them. This one does not.
	 */
	void GravityTurnForces(TConstArrayView<FVector> DrivenPoints, const FVector& HeldAt, const FVector& CentreOfMass, double MassKg, const FVector2D& Gradient,
		const FVector& Ahead, TArray<double>& OutForces);

	/**
	 * What two speed loops begin with when a hold of the robot lets go (N.m:
	 * X left, Y right): what gravity asks of each wheel where the robot stands
	 * (Model), where that is known; else what held the robot along its way --
	 * the two sides' mean of Held, each wheel's motor torque and brake load
	 * together -- with what the two sides held against each other dropped, as
	 * it always was.
	 *
	 * Not what each wheel was held with, though that is the wheel's load
	 * measured where the robot stands: standing, part of a slope's turning
	 * moment is held by the robot's other wheels (the static friction of
	 * their rollers and hubs), and that part lets go the moment they roll, so
	 * a start begun with what the brakes held is begun with too little
	 * between the two sides and turns downhill. The two sides' mean carries a
	 * residue on level ground too (the robot wound against its other wheels
	 * as it stopped).
	 */
	FVector2D ReleaseLoads(const FVector2D& Held, const FVector2D& Model, bool bModelKnown);

	/**
	 * The least time (s) a stance change on the selector's S-curve
	 * (SmoothStep, whose slope is 1.5 at its steepest and whose second
	 * derivative is 6 at its ends) must take so that a turn of the base of
	 * TurnDeg goes no faster than RateDegS nor changes its rate faster than
	 * AccelDegS2; 0 for no turn or no limits.
	 */
	double StanceTurnSeconds(double TurnDeg, double RateDegS, double AccelDegS2);

	// --- the switch itself -------------------------------------------------------

	/** The chassis' measured motion, or none (the window not yet full, or a
	 *  robot whose chassis cannot be located). */
	struct FMotionSample
	{
		bool			  bValid = false;
		FRammsDriveMotion Motion;

		FMotionSample() = default;
		FMotionSample(bool bInValid, const FRammsDriveMotion& InMotion)
			: bValid(bInValid)
			, Motion(InMotion)
		{
		}
		/** Measured, and not at rest. */
		bool IsMoving() const { return bValid && !IsAtRest(Motion); }
	};

	/** Where a switch is. */
	enum class ESwitchPhase : uint8
	{
		/** No switch: nothing to do. */
		Idle,
		/** The outgoing mode is taking off motion the incoming one cannot
		 *  carry; waiting for the measurement to show it gone. */
		Constraining,
		/** The stance's first stage (the incoming mode's wheels going down),
		 *  the outgoing mode still driving. */
		OutgoingStage,
		/** The active mode in charge; the rest of the stance change. */
		IncomingStage,
	};

	/** The switch's limits and rates (the selector's tuning). */
	struct FSwitchConfig
	{
		FHandOverLimits Limits;
		/** The least time of each stance stage (s), and the fastest a linkage
		 *  axis (cm/s) and a motor (units/s) may move at the S-curve's
		 *  steepest; all 0: the stance at once. */
		double MinStageSeconds = 1.0;
		double MaxLinkageSpeed = 15.0;
		double MaxMotorRate = 1.5;
	};

	/**
	 * What FModeSwitcher needs of the robot, modes named by index: the
	 * selector's drive modes, or a made-up robot in a test.
	 */
	class ISwitchHost
	{
	public:
		virtual ~ISwitchHost() = default;

		virtual bool IsValidMode(int32 Mode) const = 0;
		virtual bool IsModeActive(int32 Mode) const = 0;
		/** Whether the mode has a drive stance of its own. */
		virtual bool			  HasStance(int32 Mode) const = 0;
		virtual FRammsDriveMotion GetCarriableMotion(int32 Mode, const FRammsDriveMotion& Motion) const = 0;
		/** IRammsDriveMode::BeginHandOver on Mode, bounded by Other; false when
		 *  it cannot. */
		virtual bool BeginHandOver(int32 Mode, int32 Other) = 0;
		virtual void EndHandOver(int32 Mode) = 0;
		/** IRammsDriveMode::HoldForStance. */
		virtual void HoldForStance(int32 Mode, bool bHold) = 0;
		/** IRammsDriveMode::HoldWheelsWhileInactive, on a mode just stood down
		 *  whose wheels still carry the robot. The default does nothing. */
		virtual void HoldOutgoingWheels(int32 Mode, bool bHold) {}
		/** Stand every other mode down and activate Mode; with Seed, hand it
		 *  that motion to carry (HoldSeconds the stance change left). Returns a
		 *  line on what it carried, for the status. */
		virtual FString ActivateMode(int32 Mode, const FRammsDriveMotion* Seed, double HoldSeconds) = 0;
		/** The actuators Mode's stance moves, each from where it is; false when
		 *  the mode has no stance (or stances are not applied). */
		virtual bool GetStanceChannels(int32 Mode, TArray<FStanceChannel>& OutChannels) = 0;
		/** Command a stage's channels Elapsed seconds into its Duration. */
		virtual void CommandStance(const TArray<FStanceChannel>& Channels, double Elapsed, double Duration) = 0;
		/** Command Mode's stance outright (a ramp's end, or a jump). */
		virtual void	ApplyStance(int32 Mode) = 0;
		virtual FString ModeName(int32 Mode) const = 0;
		/** A line for the log. */
		virtual void Report(const FString& Line, bool bWarning) {}
	};

	/**
	 * A drive-mode switch, step by step (URammsDriveModeSelector's, as plain
	 * C++). Request asks for one; Tick advances it.
	 *
	 *  - On the move, when the incoming mode cannot carry what the outgoing one
	 *    drives (NeedsHandOverBetween), or when the stance has a first stage to
	 *    put the incoming mode's wheels down: the outgoing mode stays in charge
	 *    under BeginHandOver(Incoming). Constraining waits (FHandOverGate) for
	 *    the measured motion to come within what the incoming mode carries,
	 *    refusing at the timeout; then the first stage ramps, pausing while the
	 *    motion is past the limits again and refusing once it has paused for
	 *    the timeout; at its end the incoming mode is activated, handed the
	 *    measured motion, and held to what the outgoing one carries
	 *    (BeginHandOver(Outgoing)) through the second stage -- the outgoing
	 *    mode's wheels are still coming up.
	 *  - Otherwise -- at rest, not measurable, or an outgoing mode that cannot
	 *    keep driving -- the incoming mode is active at once (handed the motion
	 *    if moving), its stance planned against what activating it made
	 *    available, held to what the outgoing mode carries through the whole
	 *    change, and, while a two-stage change's first stage puts its own
	 *    wheels down, held still (HoldForStance) -- the outgoing mode, stood
	 *    down, keeping its wheels held where they are meanwhile
	 *    (HoldOutgoingWheels): they still carry the robot, which on a slope
	 *    would otherwise roll.
	 *  - A refusal or a cancel brings the stance back to the active mode's from
	 *    wherever the change had it, the mode held to what the abandoned one
	 *    carries until it is.
	 */
	class FModeSwitcher
	{
	public:
		/** A mode in place without a switch (the initial one). */
		void Reset(int32 ActiveMode);
		/** A switch in progress given up where it stands, nothing put back: every hold it had is let go and the
		 *  legs are left where they are (a switch frozen by the robot's stop: whoever selects a mode next plans
		 *  anew from there). Idle: nothing. */
		void Abandon(ISwitchHost& Host, const FString& Why, const FSwitchConfig& Config);

		/** Switch to Wanted (an index). False only for no mode. */
		bool Request(ISwitchHost& Host, int32 Wanted, const FMotionSample& Measured, const FSwitchConfig& Config);
		void Tick(ISwitchHost& Host, double DeltaSeconds, const FMotionSample& Measured, const FSwitchConfig& Config);

		ESwitchPhase GetPhase() const { return Phase; }
		int32		 GetActive() const { return Active; }
		int32		 GetPending() const { return Pending; }
		/** The active mode is under a BeginHandOver of this switch's. */
		bool IsActiveHeld() const { return bActiveHeld; }
		/** The active mode is held still for its wheels (HoldForStance). */
		bool IsAwaitingWheels() const { return bAwaiting; }
		/** The mode stood down whose wheels are held meanwhile
		 *  (HoldOutgoingWheels), or INDEX_NONE. */
		int32 GetHeldOutgoing() const { return HeldOutgoing; }
		/** The stage being ramped (2: none). */
		int32		   GetStage() const { return Stage; }
		double		   GetStageSeconds(int32 S) const { return (S == 0 || S == 1) ? StageSeconds[S] : 0.0; }
		const FString& GetStatus() const { return Status; }

	private:
		bool PlanStance(ISwitchHost& Host, int32 Mode, bool bTwoStages, const FSwitchConfig& Config);
		/** Ramp the current stage on; true once the last is done. */
		bool StepStance(ISwitchHost& Host, double DeltaSeconds);
		void HandOver(ISwitchHost& Host, const FMotionSample& Measured);
		void Finish(ISwitchHost& Host);
		void Cancel(ISwitchHost& Host, const FString& Why, bool bRestore, const FSwitchConfig& Config);
		/** End this switch's hold and wait on the active mode, if any, and the
		 *  hold on the outgoing mode's wheels. */
		void ReleaseActive(ISwitchHost& Host);
		/** End the hold on the outgoing mode's wheels, if any. */
		void ReleaseOutgoing(ISwitchHost& Host);
		void ResetStages();

		ESwitchPhase  Phase = ESwitchPhase::Idle;
		int32		  Active = INDEX_NONE;
		int32		  Pending = INDEX_NONE;
		int32		  StanceMode = INDEX_NONE;
		bool		  bActiveHeld = false;
		bool		  bAwaiting = false;
		int32		  HeldOutgoing = INDEX_NONE;
		FHandOverGate Gate;
		/** How long the first stage has waited for the motion (s). */
		double				   Paused = 0.0;
		double				   SinceAsked = 0.0;
		TArray<FStanceChannel> Stages[2];
		double				   StageSeconds[2] = { 0.0, 0.0 };
		int32				   Stage = 2;
		double				   Elapsed = 0.0;
		FString				   Status;
	};

	/**
	 * The mode a mode button steps to (URammsDriveModeSelector::CycleMode): the
	 * index in Offered (the robot's modes, in order) of the one after Active in
	 * CycleIds -- ids not offered skipped -- or, CycleIds empty, after Active in
	 * Offered (the first when Active is INDEX_NONE). Mid-switch, Pending (the
	 * mode being switched to) stands for Active: a press steps on from where
	 * the robot is going. INDEX_NONE when the cycle has fewer than two modes,
	 * or that mode is not in a CycleIds cycle -- so a switch into a mode left
	 * out is not cancelled by the button either.
	 */
	int32 NextInCycle(const TArray<FName>& Offered, const TArray<FName>& CycleIds, int32 Active, int32 Pending = INDEX_NONE);
} // namespace RammsDrive
