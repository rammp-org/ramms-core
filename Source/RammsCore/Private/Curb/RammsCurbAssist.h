// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "Curb/RammsCurbLibrary.h"
#include "RammsControlTypes.h"

class IRammsDriveMode;
enum class ERammsDriveWays : uint8;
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
	struct FAssistBrakes;
	struct FCurbEdge;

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

	/** A step ahead in words: "a 24 cm step up 31 cm ahead" (or "behind"), or without how far. */
	FString StepWords(const rammp::curb::StepInWay& Step, bool bHowFar = true, bool bBehind = false);

	/** The drive mode that has the robot, other than Self (a curb controller), on Owner: none while Self has it. */
	IRammsDriveMode* ActiveDriveMode(const AActor* Owner, const UObject* Self);

	/**
	 * Whether the rider's stick (Surface's drive controls), forward, is straight enough ahead to take a crossing on
	 * (Stick.ForwardSectorDeg). Further round to one side it pauses a crossing, or calls it off: curb assist begins none.
	 */
	bool HeldStraight(const URammsRobotControlSurfaceComponent* Surface, const FRammsCurbStick& Stick, FString& OutWhy);

	/** The rider's stick as the drive controls of Surface have it: forward, turning right and sliding right, -1..1. */
	FVector RiderStick(const URammsRobotControlSurfaceComponent* Surface);

	/** What Base's wheels stand in for to rammp::curb::step_in_way (In's origin and heading set): up to Before, where there
	 *  is one. Assist says what counts. */
	void SetWayInput(rammp::curb::StepInWayInput& In, const FRammsCurbAssist& Assist, float RangeCm, const FCurbEdge* Before);

	/** Brakes' RadiusCm and LengthCm, of the wheels of In. */
	void SetBrakesOfWheels(FAssistBrakes& Brakes, const rammp::curb::StepInWayInput& In);

	/** Who curb assist asks a drive mode to go slower, or not forward, as; and not back. */
	FName AssistRequester(bool bBehind = false);

	/** What came of looking for a curb to cross. */
	enum class EAssistFound : uint8
	{
		/** One to cross, which it is too early to begin: only what is in the way of it matters. */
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

	/** The edge of a curb that is to be crossed: a point of it and the way across it, in the ground plane. */
	struct FCurbEdge
	{
		FVector2D At = FVector2D::ZeroVector;
		FVector2D Across = FVector2D(1.0, 0.0);
	};

	/** What a robot's room to stop short of a step is worked out from. */
	struct FAssistBrakes
	{
		/** How hard it brakes (cm/s^2), eased in over how long (s), and how long after it is asked to (s). */
		double DecelCmS2 = 100.0;
		double EaseInSeconds = 0.0;
		double LagSeconds = 0.1;
		/** How fast it picks up speed, until it is seen how fast (cm/s^2). */
		double GainCmS2 = 150.0;
		/** The largest of its wheels' radii (cm). */
		double RadiusCm = 10.0;
		/** From its foremost wheel's centre to its rearmost one's (cm). */
		double LengthCm = 100.0;
	};
	/** Those of the drive mode that has the robot, as it stands now: a differential drive's stop; where it does not say how
	 *  it brakes, ElseDecelCmS2, LagSeconds after it is asked to. TickSeconds: a tick's. It may be asked only on the next one,
	 *  having ticked already on this. */
	FAssistBrakes BrakesOf(const IRammsDriveMode* Mode, double ElseDecelCmS2, double LagSeconds, double TickSeconds, bool bBehind = false);
	/** Those, and while Owner changes from one drive mode to another the weaker of what its modes, other than Self, brake at:
	 *  by the time it is to stop, the other may have it. bBehind: going back. */
	FAssistBrakes BrakesNow(const AActor* Owner, const UObject* Self, const IRammsDriveMode* Mode, double ElseDecelCmS2, double LagSeconds, double TickSeconds, bool bBehind = false);

	/**
	 * Curb assist's stop short of a curb that is not crossed (FRammsCurbAssist::bStopAtRefused), and the rider's way on
	 * over it, for either curb controller: rammp::curb::StopShort told each tick how the rider drives the drive mode that
	 * has the robot, and that mode held back from going forward (IRammsDriveMode::HoldBack), or asked to go slowly, as it
	 * says. The controller looks ahead when asked to (Step) and says what it found (Found, Refused); and, stopped, whether
	 * turning or sliding the way the rider asks takes a wheel over a step (LookBeside).
	 *
	 * A second one, made for it (bInBehind), does the same where the robot backs (StepBehind): no step is crossed going back.
	 * All it is told is as the robot has it, and all it says and asks is of going back.
	 */
	class FAssistStop
	{
	public:
		explicit FAssistStop(bool bInBehind = false)
			: bBehind(bInBehind)
		{
		}

		/** A tick, as the controller has it. */
		struct FTick
		{
			/** Since the last one, on the simulation's clock (s). */
			double Dt = 0.0;
			/** The simulation's clock (s; below 0: none), and the frame's step (s). */
			double Clock = -1.0;
			double Frame = 0.0;
			/** drive.forward, drive.turn and drive.strafe, -1..1. */
			double Forward = 0.0;
			double Turn = 0.0;
			double Slide = 0.0;
			/** Where the robot is (cm) and which way it heads, world. */
			FVector2D At = FVector2D::ZeroVector;
			FVector2D Heading = FVector2D(1.0, 0.0);
			/** FAssistWatch looks on this tick. */
			bool bWatchLooks = false;
			/** The stop for where the robot backs, stepped on this tick already: what is near that is not turned into either. */
			const FAssistStop* Behind = nullptr;
		};
		/** Nothing in the way, and nothing asked of Mode. */
		void Reset(IRammsDriveMode* Mode = nullptr);

		/**
		 * One tick while Mode, another drive mode, has the robot: the stop held or the slow way on kept, as the rider's
		 * stick has it. True: look ahead for what is in the way on this tick -- every ScanIntervalSeconds while the stick
		 * is forward at all (a robot creeps off a curb too), and whenever the watch looks. Nothing of it with a mode that
		 * cannot be held back.
		 */
		bool Step(const FRammsCurbAssist& Assist, const FRammsCurbStick& Stick, const FTick& Tick, IRammsDriveMode* Mode);

		/** It wants Step on this tick with a Mode: the robot is driven forward, turned or slid, something is held, or still
		 *  near, or it has not come to rest since it was driven. (At rest and left alone, nothing of it is of use.) */
		bool WantsTicks(const FTick& Tick) const;

		/** The controller looks on this tick: how far ahead of each wheel's centre (cm) a step matters before the next
		 *  look, to stop short of it as the robot goes and brakes now (Brakes); stopped already, as far as what it is stopped
		 *  for. */
		float BeginLook(const FRammsCurbAssist& Assist, const FAssistBrakes& Brakes);

		/**
		 * What that look found of a curb to cross, and why it is not crossed. InTheWay() says what is in the wheels' way as far
		 * ahead as BeginLook said, and no further than a curb that is to be crossed. Something there, the robot is stopped once
		 * it is no further off than it needs to stop short of it (here, or on a tick before the next look); nothing, it is let
		 * go. bWaiting: the watch waits for the stick to be let go.
		 */
		void Found(EAssistFound What, const FString& Why, bool bWaiting, const FRammsCurbAssist& Assist, TFunctionRef<rammp::curb::StepInWay()> InTheWay);

		/** It wants LookBeside on this tick: the robot is turned or slid, or was until now. */
		bool WantsLookBeside(const FTick& Tick) const;

		/**
		 * The rider turns or slides the robot where it is, stopped or not: every few ticks Beside(ReachCm, Turn, Slide,
		 * bDropsOnly) says
		 * what a wheel comes to within ReachCm that way (rammp::curb::step_beside; Turn or Slide 1 to the right, -1 to the left,
		 * the other 0), and the mode is held back from a way that takes one off an edge; near what the robot was stopped for,
		 * into a step too. Called after Step, every tick that wants it (WantsLookBeside).
		 */
		void LookBeside(const FRammsCurbAssist& Assist, const FTick& Tick, const FAssistBrakes& Brakes, IRammsDriveMode* Mode,
			TFunctionRef<rammp::curb::StepInWay(float, double, double, bool)> Beside);

		/** A crossing was asked for and refused with the robot at rest, or about to begin: stopped here, if there is a
		 *  step ahead (Step, however far). The stick's hold to drive on, if that is what it is being held for, goes on. */
		void Refused(const rammp::curb::StepInWay& Step, const FString& Why);

		/**
		 * The whole of a tick of the stop for where the robot backs (bInBehind): Step, and the looks it asks for. Brakes() says
		 * how the robot brakes going back, InTheWay(RangeCm) what is in the way of its wheels going back that far
		 * (rammp::curb::step_in_way, the heading the way it goes), and WayOver(RangeCm) how far until all of it is over
		 * that (rammp::curb::way_over).
		 */
		void StepBehind(const FRammsCurbAssist& Assist, const FRammsCurbStick& Stick, const FTick& Tick, IRammsDriveMode* Mode, TFunctionRef<FAssistBrakes()> Brakes,
			TFunctionRef<rammp::curb::StepInWay(float)> InTheWay, TFunctionRef<double(float)> WayOver);

		/** The rider's word by curb.override. False where the robot is not stopped. */
		bool DriveOn();
		/** Of a stop ahead and one behind, either of which may not be: the one that curb.override is for, the robot stopped for
		 *  both the one that the stick was last pushed towards. Null: stopped for neither. */
		static FAssistStop* Stopped(FAssistStop* Ahead, FAssistStop* Behind);

		/** Driving on has begun: SetWayOver is to say once how far the robot has to go until all of it is over what it was
		 *  stopped for (rammp::curb::way_over, as far as WayOverRangeCm; 0: not known). */
		bool				   WantsWayOver() const { return Core.is_overridden() && bWayOverDue; }
		void				   SetWayOver(double Cm);
		static constexpr float WayOverRangeCm = 300.0f;

		bool IsStopped() const { return Core.is_stopped(); }
		bool IsDrivingOn() const { return Core.is_overridden(); }
		/** How fast the robot goes forward, from the way it came over the last tick (cm/s). */
		double GetSpeedCmS() const { return SpeedCmS; }
		/** What the status says of it: empty with nothing in the way. bHeldTheOtherWay: that is no way out of it. */
		FString Words(const FRammsCurbAssist& Assist, bool bHeldTheOtherWay = false) const;
		/** And of both, one ahead and one behind, either of which may not be. */
		static FString Words(const FRammsCurbAssist& Assist, const FAssistStop* Ahead, const FAssistStop* Behind);
		/** It stopped the robot, or lets it drive on, since this was last asked: in words, for the log. */
		bool TakeNews(FString& OutNews);

	private:
		/** Where the robot backs. Everything else here is as if it went forward that way: a tick is turned round as it comes in. */
		bool				   bBehind = false;
		rammp::curb::StopShort Core;
		FString				   Why;
		/** What it is stopped for, and how far ahead of the centre of the wheel that comes to it first that is, and how much
		 *  less of its tyre (cm). */
		FString StoppedFor;
		bool	bMayTip = false;
		float	StoppedAheadCm = 0.0f;
		float	StoppedTyreCm = 0.0f;
		/** It was stopped as it drove (not where a crossing was refused it). */
		bool bStoppedDriving = false;
		/** Driven up to what it was stopped for, no faster than it can stop short of it again (CloserCmS): it stood further off
		 *  than it need, having braked harder than it was reckoned to, or the rider backed away from it. */
		bool   bCloser = false;
		double CloserCmS() const;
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
		FVector2D LastHeading = FVector2D(1.0, 0.0);
		double	  LastClock = -1.0;
		/** Its speed is known (it has been followed for a tick); and it is followed still, for so long at rest (s). */
		bool   bSpeedKnown = false;
		bool   bFollowing = false;
		double RestSeconds = 0.0;
		/** How fast its wheels go sideways (cm/s): the furthest from where it turns about, and with the robot. */
		double RimCmS = 0.0;
		double SlideCmS = 0.0;
		/** The ways to the side that the rider asks for, when they were last looked along (s, to the
		 *  next time), those of them that are free, and whether one asked for is not. */
		ERammsDriveWays BesideAsked{};
		ERammsDriveWays BesideFree{};
		double			BesideLeft = 0.0;
		/** How far off a wheel was held from, turning and sliding (cm). */
		double			TurnHeldCm = 0.0;
		double			SlideHeldCm = 0.0;
		bool			bBesideHeld = false;
		/** FRammsCurbAssist::StopShortCm. */
		float ShortCm = 15.0f;
		/** How long what the mode is asked stands (s). */
		float AskSeconds = 0.25f;
		/** What a wheel goes over that way. */
		FString BesideFor;
		/** Where the robot was last stopped. */
		bool	  bStoppedHere = false;
		FVector2D StoppedAt = FVector2D::ZeroVector;
		/** Which way it looked as it was stopped: on the first tick after, as it may be before the robot is followed. */
		TOptional<FVector2D> StoppedHeading;
		bool	  IsNearStop() const;
		/** Stopped, or on its way up to what it was stopped for. */
		bool IsAtStop() const { return Core.is_stopped() || bCloser; }
		/** As near to that as a robot that slides may drift. */
		bool IsTooNearToSlide(const FRammsCurbAssist& Assist) const { return IsAtStop() && StoppedAheadCm <= StoppedTyreCm + 0.5f * Assist.StopShortCm; }
		/** Mode is being held back, or slowed, at its word. */
		bool	bHolding = false;
		bool	bScaling = false;
		FString News;
		/** The stick is forward on this tick; and how long ago it last was (s). */
		bool   bDrivenNow = false;
		double SinceDriven = 1.0e9;
		/** The rider backs on over what is behind, at their word: no way to the side is held either, unless it is stopped for what
		 *  is ahead by now. */
		bool bBackingOn = false;
		bool IsBackingOn() const { return bBackingOn && !Core.is_stopped(); }
		/** How far it has to go from where driving on began (cm; 0: not known), and that it is still to be looked for. */
		double WayOverCm = 0.0;
		bool   bWayOverDue = false;
		/** Where it stood, and which way it looked, as the reason was last given. */
		FVector2D SaidAt = FVector2D::ZeroVector;
		FVector2D SaidHeading = FVector2D(1.0, 0.0);

		/** What the reason given is of, on this push of the stick. */
		EAssistFound Said = EAssistFound::Clear;
		bool		 bSaid = false;

		void Ask(const FRammsCurbAssist& Assist, IRammsDriveMode* Mode);
		/** How far ahead of a wheel's centre (cm), its tyre so far ahead of that, a step is to be braked for, if not now, so many
		 *  seconds on. */
		double RoomCm(const FRammsCurbAssist& Assist, double TyreCm, double AfterSeconds) const;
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
