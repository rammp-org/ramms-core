// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Curb/RammsCurbLibrary.h"
#include "RammsControlTypes.h"

class IRammsDriveMode;
class URammsRobotControlSurfaceComponent;
struct FRammsCurbAssist;
struct FRammsCurbStick;

/**
 * Curb assist (FRammsCurbAssist), shared by the curb controllers (RAMMP Gen1's and Gen2's): the curb.assist switch
 * they put on the control surface, and when, with it on, a controller looks for a curb ahead to cross. Plain C++, so
 * that it can be tested on made-up input. Not reflected, not exported.
 */
namespace RammsCurb
{
	/** curb.assist: the Off/On switch. */
	FName AssistControlId();

	/** The switch as a control (group Curb, an Enum Off/On) showing bOn. */
	FRammsControlAxis MakeAssistControl(bool bOn, int32 Order);

	/** curb.override: drive on over the curb curb assist has stopped the robot short of. */
	FName OverrideControlId();

	/** That as a control (group Curb, an Action). */
	FRammsControlAxis MakeOverrideControl(int32 Order);

	/** curb.status: what a crossing is doing and why, in words -- Paused, Waiting or Faulted and the reason. */
	FName StatusControlId();

	/** The status as a control (group Curb, a read-only Text control). Its value is how much the words need the
	 *  rider (ERammsControlTextSeverity). */
	FRammsControlAxis MakeStatusControl(int32 Order);

	/**
	 * How far (cm) a robot driving forward at SpeedCmS goes on from where curb assist looks before a crossing begun
	 * there has it at rest, braked at DecelCmS2: on at its speed for RunOnSeconds -- until the next look
	 * (Assist.ScanIntervalSeconds), while the crossing takes the robot over and its first command reaches the wheels,
	 * and the chassis' run on behind that command -- then braked to rest, with MarginCm in hand. A speed at or under 0
	 * needs MarginCm alone; a deceleration at or under 0 is taken as 1 cm/s^2 (no real stop: as good as never).
	 */
	float AssistStopRoomCm(float SpeedCmS, float DecelCmS2, float RunOnSeconds, float MarginCm);

	/**
	 * Whether curb assist begins the crossing it found on this look: the curb's edge within Assist.TriggerDistanceCm of
	 * the front wheels' hubs (EdgeAheadCm), or -- sooner, the faster the robot goes -- the room from the robot's leading
	 * point to the crossing's first stop short of the curb (RoomCm) no more than it needs to stop there from the speed
	 * it has (NeedCm, AssistStopRoomCm): waiting for the next look, it would not.
	 */
	bool AssistStartsNow(const FRammsCurbAssist& Assist, float EdgeAheadCm, float RoomCm, float NeedCm);

	/** How far ahead of the front wheels' hubs (cm) curb assist looks for a curb to start a crossing of: its
	 *  Assist.TriggerDistanceCm, or further while the robot needs more room to stop (NeedCm, from its leading point to
	 *  the first stop short of the curb, HubsToStopCm behind the edge seen from the hubs). */
	float AssistReachCm(const FRammsCurbAssist& Assist, float NeedCm, float HubsToStopCm);

	/**
	 * The most a robot driving at a step ahead may go (cm/s) for curb assist to take it over at EntryCmS
	 * (Assist.EntrySpeedCmS): braked at DecelCmS2 to be at EntryCmS once the edge is TriggerCm ahead (EdgeAheadCm now),
	 * the chassis' run on behind its drive's command allowed for (SpeedCmS, its speed now, for LagSeconds). EntryCmS at
	 * and inside the trigger; a deceleration at or under 0 is taken as 1 cm/s^2.
	 */
	float AssistEntryCapCmS(float EdgeAheadCm, float TriggerCm, float EntryCmS, float SpeedCmS, float DecelCmS2, float LagSeconds);

	/**
	 * When curb assist looks ahead, read once a tick while another drive mode has the robot: with the switch on and
	 * the rider's stick forward past Stick.EngageFraction, every Assist.ScanIntervalSeconds. A crossing it started
	 * that did not finish (stopped, cancelled, refused) leaves it waiting until the stick has been let go (under
	 * Stick.ReleaseFraction), so that it does not start another at the same curb while the rider still holds forward;
	 * one that finished does not (the curb is behind the robot).
	 */
	class FAssistWatch
	{
	public:
		void Reset();

		/** One tick of Dt (s), Forward the rider's drive.forward (-1..1): true to look ahead now. */
		bool Step(const FRammsCurbAssist& Assist, const FRammsCurbStick& Stick, double Forward, double Dt);

		/** A crossing it started is over: bFinished (Done), or not. */
		void CrossingEnded(bool bFinished);

		/** Waiting for the stick to be let go before it looks again. */
		bool IsWaitingForLetGo() const { return !bArmed; }

	private:
		bool   bArmed = true;
		double ScanLeft = 0.0;
	};

	/** A step ahead in words: "a 24 cm step up 31 cm ahead". */
	FString StepWords(const rammp::curb::StepInWay& Step);

	/** The drive mode that has the robot, other than Self (a curb controller), on Owner: none while Self has it. */
	IRammsDriveMode* ActiveDriveMode(const AActor* Owner, const UObject* Self);

	/**
	 * Whether the rider's stick (Surface's drive controls), forward, is straight enough ahead to take a crossing on
	 * (Stick.ForwardSectorDeg). Further round to one side it pauses a crossing, or calls it off: curb assist begins none.
	 */
	bool HeldStraight(const URammsRobotControlSurfaceComponent* Surface, const FRammsCurbStick& Stick, FString& OutWhy);

	/** Who curb assist asks a drive mode to go slower, or not forward, as. */
	FName AssistRequester();

	/** What came of looking for a curb to cross. */
	enum class EAssistFound : uint8
	{
		/** None ahead, or one that it is too early to begin. */
		Clear,
		/** None that runs across the robot's way, as far ahead as FAssistStop::BeginLook says: there may be something on one
		 *  side of it. */
		NoneAcross,
		/** One that is not crossed: why, in words. */
		Refused,
		/** A crossing begun; or one asked for and refused, the robot stopped for it already. */
		Done,
		/** Not looked for: the stick is not far enough forward, or not let go since the last crossing. */
		NotAsked,
	};

	/** What a robot's room to stop short of a step is worked out from. */
	struct FAssistBrakes
	{
		/** How hard it brakes (cm/s^2), eased in over how long (s), and how long after it is asked to (s). */
		double DecelCmS2 = 100.0;
		double EaseInSeconds = 0.0;
		double LagSeconds = 0.1;
		/** The front wheels' radius (cm). */
		double RadiusCm = 10.0;
	};
	/** Those of the drive mode that has the robot, as it stands now: a differential drive's stop; where it does not say how
	 *  it brakes, ElseDecelCmS2, LagSeconds after it is asked to. TickSeconds: a tick's, before it is asked at all. */
	FAssistBrakes BrakesOf(const IRammsDriveMode* Mode, double ElseDecelCmS2, double LagSeconds, double TickSeconds, double RadiusCm);

	/**
	 * Curb assist's stop short of a curb that is not crossed (FRammsCurbAssist::bStopAtRefused), and the rider's way on
	 * over it, for either curb controller: rammp::curb::StopShort told each tick how the rider drives the drive mode that
	 * has the robot, and that mode held back from going forward (IRammsDriveMode::HoldBackForward), or asked to go slowly,
	 * as it says. The controller looks ahead when asked to (Step) and says what it found (Found, Refused).
	 */
	class FAssistStop
	{
	public:
		/** A tick, as the controller has it. */
		struct FTick
		{
			/** Since the last one, on the simulation's clock (s). */
			double Dt = 0.0;
			/** drive.forward, -1..1. */
			double Forward = 0.0;
			/** Where the robot is (cm) and which way it heads, world. */
			FVector2D At = FVector2D::ZeroVector;
			FVector2D Heading = FVector2D(1.0, 0.0);
			/** FAssistWatch looks on this tick. */
			bool bWatchLooks = false;
		};
		/** Nothing in the way, and nothing asked of Mode. */
		void Reset(IRammsDriveMode* Mode = nullptr);

		/**
		 * One tick while Mode, another drive mode, has the robot: the stop held or the slow way on kept, as the rider's
		 * stick has it. True: look ahead for what is in the way on this tick -- every ScanIntervalSeconds while the stick
		 * is forward at all (a robot creeps off a curb too), and whenever the watch looks.
		 */
		bool Step(const FRammsCurbAssist& Assist, const FRammsCurbStick& Stick, const FTick& Tick, IRammsDriveMode* Mode);

		/** The controller looks on this tick: how far ahead of the foremost wheel's centre (cm) a step matters before the next
		 *  look, to stop short of it as the robot goes and brakes now (Brakes); stopped already, as far as what it is stopped
		 *  for. */
		float BeginLook(const FRammsCurbAssist& Assist, const FAssistBrakes& Brakes);

		/**
		 * What that look found of a curb to cross, and why it is not crossed. Unless there is nothing to stop for, InTheWay()
		 * says what is in the wheels' way as far ahead as BeginLook said. Something there, the robot is stopped once it is no
		 * further off than it needs to stop short of it (here, or on a tick before the next look); nothing, it is let go.
		 * bWaiting: the watch waits for the stick to be let go.
		 */
		void Found(EAssistFound What, const FString& Why, bool bWaiting, const FRammsCurbAssist& Assist, TFunctionRef<rammp::curb::StepInWay()> InTheWay);

		/** A crossing was asked for and refused with the robot at rest, or about to begin: stopped here, if there is a
		 *  step ahead (Step, however far). The stick's hold to drive on, if that is what it is being held for, goes on. */
		void Refused(const rammp::curb::StepInWay& Step, const FString& Why);

		/** The rider's word by curb.override. False where the robot is not stopped. */
		bool DriveOn();

		bool IsStopped() const { return Core.is_stopped(); }
		bool IsDrivingOn() const { return Core.is_overridden(); }
		/** How fast the robot goes forward, from the way it came over the last tick (cm/s). */
		double GetSpeedCmS() const { return SpeedCmS; }
		/** What the status says of it: empty with nothing in the way. */
		FString Words(const FRammsCurbAssist& Assist) const;
		/** It stopped the robot, or lets it drive on, since this was last asked: in words, for the log. */
		bool TakeNews(FString& OutNews);

	private:
		rammp::curb::StopShort Core;
		FString				   Why;
		/** How far ahead of the foremost wheel's centre what it is stopped for was (cm). */
		float  StoppedAheadCm = 0.0f;
		double LookLeft = 0.0;
		double SpeedCmS = 0.0;
		/** That at the last look, and how fast it has picked up speed since the one before (cm/s^2). */
		double LookSpeedCmS = 0.0;
		double GainCmS2 = 0.0;
		/** What the stick asks for now (cm/s; below 0: the mode does not say). */
		double		  AskedCmS = -1.0;
		double		  TickSeconds = 0.0;
		FAssistBrakes Braked;
		/** What the last look saw that is not crossed, as far ahead as it is by now, and why not. */
		struct FSeen
		{
			bool				   bValid = false;
			rammp::curb::StepInWay Step;
			EAssistFound		   What = EAssistFound::Clear;
			FString				   Why;
		};
		FSeen	  Seen;
		bool	  bPlaced = false;
		FVector2D LastAt = FVector2D::ZeroVector;
		/** Mode is being held back, or slowed, at its word. */
		bool	bAsking = false;
		FString News;

		/** What the reason given is of, on this push of the stick. */
		EAssistFound Said = EAssistFound::Clear;
		bool		 bSaid = false;

		void Ask(const FRammsCurbAssist& Assist, IRammsDriveMode* Mode);
		/** How far ahead of the foremost wheel's centre (cm) a step is to be braked for, if not now, so many seconds on. */
		double RoomCm(const FRammsCurbAssist& Assist, double AfterSeconds) const;
		void   StopIfDue(const FRammsCurbAssist& Assist);
	};

	/** What a crossing's drive controls are paired with (FRammsControlAxis::
	 *  PairedAxis), so that a stick's X drives what it drives in the mode the
	 *  crossing took the robot from. */
	struct FStickPairs
	{
		FName Forward;
		FName Turn;
		FName Strafe;
	};
	/**
	 * The pairs for SideAxis, the control that mode pairs drive.forward with:
	 * drive.strafe (a holonomic drive) pairs drive.forward with drive.strafe and
	 * the other way round, drive.turn with none; anything else -- drive.turn (a
	 * differential drive), none -- pairs drive.forward with drive.turn and back,
	 * drive.strafe with none. A stick held to one side through the take-over
	 * and the hand-back then drives the same control throughout, and never
	 * waits for centre on a change of what its X drives.
	 */
	FStickPairs StickPairs(FName SideAxis);
} // namespace RammsCurb
