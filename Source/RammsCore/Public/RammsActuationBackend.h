// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "RammsMotorSpec.h"

class URammsRobotBaseComponent;

/**
 * What a motor's actuator put out over a trailing window of simulated time, in
 * its joint's own sense (N*m; N on a slide): IRammsActuationBackend::
 * GetMotorEffort. On a real robot, the drive's current times its torque
 * constant and gear.
 */
struct FRammsMotorEffort
{
	/** The time-weighted mean over the window, the sample of largest
	 *  magnitude (signed), and the last physics step's. */
	double MeanNm = 0.0;
	double PeakNm = 0.0;
	double LastNm = 0.0;
	/** The limits the last step ran under -- the actuator's own range within
	 *  any torque limit (SetMotorTorqueLimit) -- and the actuator's own
	 *  (authored) range; +-the largest double where there is none. */
	double LowerNm = 0.0;
	double UpperNm = 0.0;
	double RatedLowerNm = 0.0;
	double RatedUpperNm = 0.0;
	/** The simulated time the window covered (s), and of it how long the
	 *  force was at its lower and upper limits (within 0.5%) and at its own
	 *  rating on the side it pushed. */
	double Seconds = 0.0;
	double AtLowerSeconds = 0.0;
	double AtUpperSeconds = 0.0;
	double AtRatedSeconds = 0.0;
	/** The simulation time (s) of the last step recorded; -1 for none. */
	double LatestTime = -1.0;
};

/**
 * A speed loop's command beyond its target rate and gains
 * (IRammsActuationBackend::SetVelocityServo), in the joint's own sense: what
 * a controller that closes its own loop on a wheel hands down, so that the
 * part of it that answers the wheel's rate runs at the physics rate.
 */
struct FRammsVelocityServoExtras
{
	/** The target rate's own rate of change (rad/s^2) from the moment of the
	 *  command until the next: a target that brakes goes on braking between
	 *  two game ticks instead of standing for one and stepping at the next.
	 *  Never through rest: a target that reaches zero stays there. */
	float TargetAcceleration = 0.0f;
	/** A torque (N*m) added to the loop's output before it is clamped: what
	 *  the caller already knows the wheel needs (a slope's pull, the torque
	 *  that brakes it as its target brakes). */
	float FeedForwardTorque = 0.0f;
	/** Begin the loop's integral at Integral (N*m) with this command, rather
	 *  than carrying on with what it has. */
	bool  bSetIntegral = false;
	float Integral = 0.0f;
	/** Keep what the loop's integral holds through a change of its gains (a
	 *  torque is a torque under any gain); without it a retune starts the
	 *  integral over, as SetVelocityDrive's does. */
	bool bKeepIntegral = false;
	/**
	 * The wheel hangs from a leg that moves under the robot (a swing arm, a
	 * linkage that walks its wheel fore and aft): the target is then how fast
	 * the wheel is to roll the robot's body over the ground, as if its hub
	 * were fixed to the body, and the loop itself adds, every physics step,
	 * what the leg's own motion turns the wheel by (LegFollowRate): the turn
	 * of the link the wheel hangs from taken off -- the joint's rate is
	 * measured against that link -- and, with RollRadiusCm > 0, the spin
	 * that rolls the wheel as fast as its hub moves over the robot's root
	 * body, along the wheel's own rolling direction, added.
	 *
	 * A caller that works the leg's part out itself, once a game tick from
	 * what it measured over the tick before, is a tick late with it: while
	 * a leg starts, stops or shakes under its load, the wheel's loop pushes
	 * the ground with its gain times the error, and a robot whose two
	 * sides' legs move at different times is turned by it. Only a backend
	 * that says it can (IRammsActuationBackend::CanFollowLeg) takes this;
	 * another ignores it.
	 */
	bool  bFollowLeg = false;
	float RollRadiusCm = 0.0f;

	/**
	 * What a leg's motion turns its wheel by (rad/s, about Axis, the sense
	 * of the wheel joint's own rate): added to the target of a loop that
	 * follows its leg. CarrierTurn: how fast the body the wheel hangs from
	 * turns about Axis (rad/s, in the world). HubOverBody: the hub's
	 * velocity over the robot's root body -- the hub's own less that of the
	 * body's point where the hub is (any length unit per second). Axis: the
	 * wheel joint's axis; Up: the way up (unit vectors, one frame with
	 * HubOverBody). RollRadius: the wheel's rolling radius (HubOverBody's
	 * length unit; 0 or less: the carrier's turn alone).
	 *
	 * A wheel that spins by +w about Axis rolls its hub along Axis x Up at
	 * w times its radius, so a hub carried at v along that direction needs
	 * v / radius more spin to roll and not push; the joint reads the wheel's
	 * spin less its link's turn, so the link's turn comes off.
	 */
	static double LegFollowRate(double CarrierTurn, const FVector& HubOverBody, const FVector& Axis, const FVector& Up, double RollRadius)
	{
		double Rate = -CarrierTurn;
		if (RollRadius > 0.0)
		{
			const FVector Roll = FVector::CrossProduct(Axis, Up);
			const double  Length = Roll.Size();
			// (An axle that stands upright rolls nowhere.)
			if (Length > 1e-6)
			{
				Rate += FVector::DotProduct(HubOverBody, Roll) / Length / RollRadius;
			}
		}
		return Rate;
	}
};

/** How the ground bears one wheel, or one other body of the robot (FRammsGroundSupport). */
struct FRammsWheelGround
{
	/** It bore at all over the window. */
	bool bBearing = false;
	/** Its contacts' normal force together (N), its mean over the window. */
	float NormalForceN = 0.0f;
	/** Where it bears (world, cm), weighted by the normal force. */
	FVector Point = FVector::ZeroVector;
	/** Its contacts' sliding friction coefficient, weighted likewise (0: not known). */
	float Friction = 0.0f;
	/** The surface it bears on: its contacts' normals (out of the surface,
	 *  towards the robot), weighted likewise, a unit vector; zero where it
	 *  bears nothing or the backend cannot say. Each body has its own: a
	 *  robot's wheels need not stand on one plane (the foot of a ramp, a
	 *  threshold, a kerb's top and the road beside it). */
	FVector Normal = FVector::ZeroVector;
};

/**
 * What a robot stands on as its physics has it, and where its mass is
 * (IRammsActuationBackend::GetGroundSupport): for a controller that feeds a
 * slope's pull forward or keeps its braking within what the wheels grip.
 */
struct FRammsGroundSupport
{
	/** The whole robot's mass (kg) and centre of mass (world, cm). */
	float	MassKg = 0.0f;
	FVector CentreOfMass = FVector::ZeroVector;
	/** One per wheel motor asked about, in that order. */
	TArray<FRammsWheelGround, TInlineAllocator<4>> Wheels;
	/** Everything else of the robot that bears on the world (its other
	 *  wheels, a chassis on a kerb's lip), one entry per body, each with
	 *  the surface it bears on. */
	TArray<FRammsWheelGround, TInlineAllocator<8>> Others;
};

/**
 * The physics I/O of a robot's motors, abstracted away from the engine that
 * simulates them. `URammsRobotBaseComponent` owns one of these (Chaos skeletal
 * by default, MuJoCo/URLab supplied by RammsMujocoSupport) and routes every
 * controller's per-motor command/read/query through it — so RammsCore depends
 * on no specific physics engine, and controllers never touch one.
 *
 * Motors are addressed by their registry Id (see FRammsMotorSpec); the backend
 * resolves the Id to its engine handle (and honours the per-backend name
 * override) via the base component passed to Initialize.
 */
/** What a stop does to an actuator's motor (IRammsActuationBackend::SetMotorStops). */
enum class ERammsMotorStop : uint8
{
	/** Not stopped: commanded as ever. */
	None,
	/** Held under power where it is: a position actuator pinned at a command, deaf to every other. */
	Hold,
	/** Switched off: no torque, whatever it is commanded. With its brake closed, a position actuator's joint
	 *  stays WHERE IT STANDS as the brake closes -- not where it was commanded: a joint short of its command (in
	 *  the middle of a move, at its force limit, pressing on the ground) is not driven on to it. */
	Off
};

/** One actuator's stop. */
struct FRammsMotorStop
{
	/** The motor (unused in FRammsStopRequest::Others). */
	FName			MotorId;
	ERammsMotorStop Stop = ERammsMotorStop::None;
	/** Its brake closed. With None: a brake left closed after the stop (a wheel's, until the robot is driven). */
	bool bBrake = false;
	/** What the brake holds against, N.m about the joint (N on a slide). 0: as SetMotorBrake rates the motor
	 *  (its row's BrakeTorque, else what the motor can apply). NoSlip: it does not slip. */
	float BrakeTorque = 0.0f;
	/** The joint's sense, its units. Hold: pin here (NaN: where it is commanded now, whoever commanded it last
	 *  -- the robot base, a release's park, anything that writes the actuator's control past the base). None,
	 *  after an Off or a Hold: the command to begin with as the stop lifts (NaN: what it was pinned at, else
	 *  left alone). */
	float Command = NAN;
	/** Hold: pinned at its command only as far as the torque limit in force on the motor (SetMotorTorqueLimit)
	 *  lets it press where its joint stands as the hold begins -- no further from the joint than the limit over
	 *  the servo's stiffness. For a motor whose torque is limited as the stop latches (a crossing's cap on how
	 *  hard a landing leg presses): its command may be well past where the limit lets it be, and held there with
	 *  the limit gone it would press for it with all it has. A limit that is not binding changes nothing: the
	 *  motor is held at its command. The backend must still have the limit when it is told (the robot base
	 *  lifts its limits after the stop is set). */
	bool bWithinTorqueLimit = false;

	static constexpr float NoSlip = -1.0f;
};

/** A robot's whole stop: every motor of its registry that is stopped, and what to do with every other actuator
 *  the robot has (an arm's joints, a gripper: they have no registry row). */
struct FRammsStopRequest
{
	TArray<FRammsMotorStop> Motors;
	/** Every other actuator of the robot (MotorId unused; Command unused). */
	FRammsMotorStop Others;
	/** Of those, the ones a power loss leaves free: switched off and not braked (by the backend's own name for
	 *  the actuator). */
	TArray<FName> OthersWithoutBrake;
	/** Every actuator held, the others' included, pinned afresh where its joint stands as the stop is next applied:
	 *  each Command and whatever it was held at before is not where it is now (a simulation reset under a stop puts
	 *  the robot back at its start). Sent once; the requests after it name their places again as ever. */
	bool bWhereTheyStand = false;

	bool IsEmpty() const { return Motors.Num() == 0 && Others.Stop == ERammsMotorStop::None && !Others.bBrake; }
};

/** What a stop is doing on a motor (IRammsActuationBackend::GetMotorStopState). */
struct FRammsMotorStopState
{
	/** The motor is held or switched off by a stop, or its stop brake is closed. */
	bool bInForce = false;
	/** It is held under a pin now (a Hold, or a position actuator behind a brake that does not slip). */
	bool bHeld = false;
	/** ResumeCommand is the backend's own figure; false: it could not say (no step run since the stop began,
	 *  no position servo) and ResumeCommand is where the joint reads. */
	bool bResumeKnown = false;
	/** What its stop brake is carrying, N.m about the joint (N on a slide), the joint's sense; 0 where it has
	 *  none or nothing has been read yet. */
	float BrakeLoad = 0.0f;
	/** Position actuators: the command under which the actuator's own servo would carry what the brake carries
	 *  now, the joint's sense and units: the joint where it stands, led by the brake's load over the servo's
	 *  stiffness. Given that command as its power comes back, the joint does not sag. For one held under power:
	 *  what it is pinned at -- or, where its force was cut at a limit in force (a torque limit, its rating: the
	 *  joint short of its pin), the command under which it gives that same force where it stands, so that it
	 *  presses no harder as the hold and the limit let go. */
	float ResumeCommand = 0.0f;
};

class RAMMSCORE_API IRammsActuationBackend
{
public:
	virtual ~IRammsActuationBackend() = default;

	/** Resolve the simulated robot (skeletal mesh / articulation) and any
	 *  one-time setup. Returns false when it cannot drive this robot, in which
	 *  case the base component leaves this backend unused. */
	virtual bool Initialize(URammsRobotBaseComponent& Base) = 0;

	/** Command a motor. Interpretation follows the motor's ERammsActuatorType
	 *  (torque / target position / target velocity). */
	virtual void SetCommand(FName MotorId, float Value) = 0;

	/** The motor's current scalar value — joint position/angle for a Position
	 *  motor, otherwise the driven joint's coordinate. 0 when unavailable. */
	virtual float GetValue(FName MotorId) const = 0;

	/** The motor's current joint velocity (rad/s or cm/s). 0 when unavailable. */
	virtual float GetVelocity(FName MotorId) const = 0;

	/**
	 * Whether a motor's joint is simulated as a joint: GetValue reports its
	 * coordinate -- for a continuous wheel its angle, unwrapped -- and, for a
	 * Torque motor, SetCommand applies a physical torque (N.m) about it. A
	 * controller that closes its own loop on a wheel's angle, with gains from
	 * the robot's mass (a drive mode holding the robot still), needs both.
	 * Default true, as GetValue and SetCommand are documented above; the Chaos
	 * backend's skeletal wheels are not (GetValue reads 0, and their command
	 * is the legacy x100 acceleration change).
	 */
	virtual bool SimulatesMotorJoint(FName MotorId) const { return true; }

	/** The motor's joint is a slide: GetValue in cm (cm/s), not a hinge's rad. Default false (a hinge, or not
	 *  known). */
	virtual bool IsMotorLinear(FName MotorId) const { return false; }

	/** Stop actively driving a motor: a Position/Velocity servo lets go of its
	 *  joint (a Chaos constraint drive is disabled; a MuJoCo position actuator
	 *  is parked at the joint's current position). Torque motors have nothing
	 *  to release. Returns false when this backend cannot release the motor —
	 *  the caller must then treat it as still driven. Default: unsupported. */
	virtual bool ReleaseMotor(FName MotorId) { return false; }

	/** World transform of the motor's joint/body, for the base component's
	 *  geometry queries (e.g. drive-motor separation). Returns false when the
	 *  motor or its transform can't be resolved. */
	virtual bool GetMotorTransform(FName MotorId, FTransform& OutWorld) const = 0;

	/** Seconds of simulated time the physics has advanced, or negative when
	 *  this backend does not keep its own clock (it then runs on the game's).
	 *  A simulator that cannot keep up with real time falls behind the game
	 *  clock, so anything timing motion against physics must use this. */
	virtual double GetSimulationTime() const { return -1.0; }

	/**
	 * The simulated time (GetSimulationTime's clock) of the state that
	 * GetMotorTransform reports: when the poses it gives were taken. Not
	 * always the time GetSimulationTime gives at the same moment: a simulator
	 * stepping on its own thread publishes the bodies' poses for a frame when
	 * the frame asks, and goes on stepping, so that the poses a tick reads may
	 * be most of a frame older than the clock it reads, by a different amount
	 * each tick. Whoever takes a rate from poses (a speed, a turning rate)
	 * must divide by the time between the POSES. Negative: no such clock.
	 * Default: GetSimulationTime (the poses are of now).
	 */
	virtual double GetTransformTime() const { return GetSimulationTime(); }

	/**
	 * Hold a torque motor's joint at TargetRate (the joint's own sense: rad/s,
	 * or cm/s for a slide joint) with a PI loop the backend runs at the physics
	 * rate, its output clamped to [TorqueMin, TorqueMax] (no clamp when
	 * min >= max). The base calls this every tick a speed is commanded, with
	 * the latest target. False means the backend cannot, and the base closes
	 * the loop itself once per game tick.
	 *
	 * The physics rate is the point. A real hub-motor driver closes its speed
	 * loop at kilohertz; once per game frame, a loop stiff enough to push the
	 * robot rings on a light wheel -- an unloaded omni hub at a 20 ms frame
	 * sees Kp * dt / inertia near 10, five times past where a discrete loop
	 * goes unstable -- and the wheel chatters instead of driving.
	 */
	virtual bool SetVelocityDrive(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains,
		float TorqueMin, float TorqueMax)
	{
		return false;
	}

	/** Stop a loop SetVelocityDrive started, integral and all; a later
	 *  SetVelocityDrive starts a new one from zero. Like the base's own loop
	 *  (ClearMotorVelocityCommand), this leaves whatever the loop last wrote
	 *  until the motor is commanded again. */
	virtual void ClearVelocityDrive(FName MotorId) {}

	/**
	 * Ease a position actuator's command to Target (the joint's own sense)
	 * every physics step, no faster than MaxVelocity and MaxAcceleration
	 * (either 0: no limit of that kind), each new target reached along a line
	 * over the time since the one before (RammsMotion::FFollower). The base
	 * calls this with every command to a profiled motor. StartFrom, when
	 * finite, is where a profile this backend is not already running starts,
	 * at rest. False means the backend cannot, and the base steps the profile
	 * itself once per game tick.
	 *
	 * The physics rate is the point, as for SetVelocityDrive: stepped once per
	 * frame, the setpoint a position servo chases moves in a staircase at the
	 * frame rate -- at 16 Hz a crank's jumps a quarter radian at a time -- and
	 * whatever commands through it moves differently at every frame rate.
	 */
	virtual bool SetPositionProfile(FName MotorId, float Target, float MaxVelocity, float MaxAcceleration, float StartFrom)
	{
		return false;
	}

	/** Stop a profile SetPositionProfile started; the actuator keeps its last
	 *  setpoint until it is commanded again. */
	virtual void ClearPositionProfile(FName MotorId) {}

	/**
	 * Engage or release a Torque motor's parking brake: its joint held where it
	 * stands, as a power chair's electromagnetic brakes hold its wheels while the
	 * joystick is at centre. For backends whose wheels a drive cannot hold with
	 * torque (SimulatesMotorJoint false). Engaging an engaged brake keeps it where
	 * it was set. A backend whose brake can slip holds up to the motor's
	 * FRammsMotorSpec::BrakeTorque. False: this backend has no brake for the
	 * motor.
	 */
	virtual bool SetMotorBrake(FName MotorId, bool bEngaged) { return false; }

	/** Whether SetMotorBrake would engage a brake on this motor now. Default
	 *  false; a backend that brakes a motor whose joint it simulates
	 *  (SimulatesMotorJoint) says so here, for a drive mode holding the robot
	 *  still to close the brakes once its own hold has brought it to rest. */
	virtual bool HasMotorBrake(FName MotorId) const { return false; }

	/**
	 * What the motor's actuator put out over the last WindowSeconds of
	 * simulated time (FRammsMotorEffort), averaged on the physics clock: a
	 * single step's force scatters far wider than what the leg carries. The
	 * first call on a motor starts recording it and may return false, as may a
	 * motor with nothing recorded yet. False: this backend cannot say.
	 */
	virtual bool GetMotorEffort(FName MotorId, double WindowSeconds, FRammsMotorEffort& Out) const { return false; }

	/**
	 * Hold a motor's output within [MinTorque, MaxTorque] (its joint's sense,
	 * N*m; N on a slide), applied every physics step inside the actuator's own
	 * range -- a drive's per-direction torque limit. A limit bounds a push and
	 * never commands one: a range that leaves out zero is widened to it.
	 * MinTorque >= MaxTorque clears it; a side at +-the largest float keeps
	 * the actuator's own limit there. False: this backend cannot limit this
	 * motor.
	 */
	virtual bool SetMotorTorqueLimit(FName MotorId, float MinTorque, float MaxTorque) { return false; }

	/**
	 * SetVelocityDrive with the caller's own gains and what else it knows
	 * (FRammsVelocityServoExtras): the loop's output is
	 * Kp (target - rate) + integral + FeedForwardTorque, clamped to
	 * [TorqueMin, TorqueMax], every physics step, the target moving at
	 * TargetAcceleration between commands. For a controller that closes its
	 * own loop on a wheel (the differential drive's speed loop and its torque
	 * hold): closed once a game tick with gains sized for the robot's share on
	 * the wheel, such a loop is far past stable on a wheel that has let go of
	 * the ground. False (the default): this backend runs no loop at the
	 * physics rate, and the caller closes its own once a tick.
	 */
	virtual bool SetVelocityServo(FName MotorId, float TargetRate, const FRammsVelocityGains& Gains, float TorqueMin, float TorqueMax,
		const FRammsVelocityServoExtras& Extras)
	{
		return false;
	}

	/** The integral (N*m, the joint's sense) of the loop SetVelocityDrive or
	 *  SetVelocityServo runs on this motor now. False: none. */
	virtual bool GetVelocityDriveIntegral(FName MotorId, float& OutTorque) const { return false; }

	/**
	 * Whether SetVelocityServo would follow this motor's leg now
	 * (FRammsVelocityServoExtras::bFollowLeg): it runs the loop at the physics
	 * rate and reads there how the body the wheel hangs from turns and how
	 * the hub moves over the robot. False (the default): the caller works the
	 * leg's part into its command itself, as before.
	 */
	virtual bool CanFollowLeg(FName MotorId) const { return false; }

	/**
	 * The torque (N*m, the joint's sense) an engaged brake is holding on its
	 * joint now: on a slope, the wheel's share of the slope's pull less what
	 * the motor beneath the brake holds. What a drive opening the brakes
	 * begins its own torque with, rather than finding it as the robot moves.
	 * False: not braked, or this backend cannot say.
	 */
	virtual bool GetMotorBrakeLoad(FName MotorId, float& OutTorque) const { return false; }

	/**
	 * What the robot stands on (FRammsGroundSupport): its mass and centre of
	 * mass, how the ground bears each of WheelMotors' wheels, and what else of
	 * it bears, the forces their means over the last WindowSeconds of
	 * simulated time. False (the default): this backend cannot say (it
	 * resolves contact inside the engine, or has no robot yet).
	 */
	virtual bool GetGroundSupport(TConstArrayView<FName> WheelMotors, float WindowSeconds, FRammsGroundSupport& Out) const { return false; }

	/**
	 * GetGroundSupport for a reader that only looks (a debug view, a
	 * development trace): it never changes what any other reader of the same
	 * wheels is given, and it leaves no cost behind once it stops asking. A
	 * backend that records contacts over time reads the recording its
	 * consumers share where there is one, and otherwise keeps one of its own
	 * for the looker, which stops recording once it is not read for a while.
	 * By default GetGroundSupport's (a backend that keeps nothing over time).
	 */
	virtual bool PeekGroundSupport(TConstArrayView<FName> WheelMotors, float WindowSeconds, FRammsGroundSupport& Out) const
	{
		return GetGroundSupport(WheelMotors, WindowSeconds, Out);
	}

	/**
	 * Replace the robot's whole stop (FRammsStopRequest), in one physics step,
	 * and keep it in force every step after, whatever else is written to the
	 * actuators meanwhile: a stopped actuator cannot be moved by any writer on
	 * any thread. Idempotent: the same request again changes nothing (the
	 * robot base sends it every tick while a stop is latched, so a model
	 * compiled late is still stopped). An empty request lifts everything.
	 * OutHeldAt: per Request.Motors entry, where a Hold with no Command of its
	 * own holds the actuator (the joint's sense, its units): where it froze a
	 * profile this backend was easing, else the command in force; NaN where
	 * the backend cannot say, or the entry is no such Hold.
	 * False (the default): this backend cannot, and the robot base carries the
	 * stop out with the calls it has (SetCommand, SetMotorBrake, ReleaseMotor).
	 */
	virtual bool SetMotorStops(const FRammsStopRequest& Request, TArray<float>* OutHeldAt = nullptr) { return false; }

	/** What a stop is doing on one of the robot's motors (FRammsMotorStopState). False: not stopped, or this
	 *  backend cannot say. */
	virtual bool GetMotorStopState(FName MotorId, FRammsMotorStopState& Out) const { return false; }
};
