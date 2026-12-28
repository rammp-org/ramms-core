// Copyright Epic Games, Inc. All Rights Reserved.

#pragma once

#include "CoreMinimal.h"
#include "RammsControlTypes.h"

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
